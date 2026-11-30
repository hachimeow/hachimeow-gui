use super::model::{ToolInfo, ToolKind};
use anyhow::Context;
use can_transport::CanBus;
use hex_arm::hardware::{
    ArmBus, Gr80Limits, Gr80Target, GripperLimits, GripperTarget, MeowMotorLogic, Servo,
    ToolEncoder,
};
use hex_arm::JointSpec;
use hex_motor::{
    canopen::sdo,
    meow_motor::{
        build_disable_sdo_write, MeowMotorManagerOptions, MeowMotorMode, MeowProfileLimits,
        SignedQ8_24,
    },
    types::MotorIdentity,
};
use serde::{Deserialize, Serialize};
use std::{sync::Arc, time::Duration};

pub(super) struct GripperSdo {
    bus: Arc<dyn CanBus>,
    identity: MotorIdentity,
}

impl GripperSdo {
    pub(super) fn from_session(bus: Arc<dyn CanBus>, arm: &ArmBus, node: u8) -> Option<Self> {
        let identity = arm
            .inventory()
            .into_iter()
            .find(|drive| drive.node_id == node)?
            .identity?;
        Some(Self { bus, identity })
    }

    /// Disable without servicing the arm's superseded trajectory while its brake
    /// is waiting for joint feedback. The caller continues to service that brake.
    pub(super) async fn disable_without_position(&self) -> anyhow::Result<()> {
        let expected = &self.identity;
        let node = expected.node_id;
        let bus = self.bus.as_ref();
        let options = MeowMotorManagerOptions::default();
        let timeout = Some(options.sdo_timeout);
        let write = build_disable_sdo_write();
        // Observe the driver's minimum interval between 0x4401 rewrites.
        tokio::time::sleep(Duration::from_millis(5)).await;
        let actual = crate::authenticity::read_identity(&self.bus, node)
            .await
            .map_err(anyhow::Error::msg)
            .with_context(|| format!("node 0x{node:02X}: read gripper identity"))?;
        anyhow::ensure!(
            actual.vendor_id == expected.vendor_id
                && actual.product_code == expected.product_code
                && actual.revision_number == expected.revision_number
                && actual.serial_number == expected.serial_number,
            "node 0x{node:02X}: gripper identity changed"
        );
        sdo::download(bus, node, write.index, write.subindex, &write.data, timeout)
            .await
            .with_context(|| format!("node 0x{node:02X}: send gripper disable"))?;
        tokio::time::timeout(options.mode_confirm_timeout, async {
            loop {
                let mode = sdo::upload_u8(bus, node, 0x4402, 0, timeout)
                    .await
                    .with_context(|| format!("node 0x{node:02X}: read gripper mode"))?;
                if mode == 0 {
                    return Ok(());
                }
                anyhow::ensure!(
                    !matches!(mode, 0xA1..=0xA6 | 0xAF),
                    "node 0x{node:02X}: gripper remains in fault mode 0x{mode:02X}"
                );
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        })
        .await
        .with_context(|| format!("node 0x{node:02X}: gripper disable was not confirmed"))?
    }
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
enum Opening {
    Open,
    Closed,
    Position(f64),
}

/// GP80 commands use full opening in metres. GR80 commands use its URDF input angle in radians.
#[derive(Deserialize)]
pub(crate) struct GripperProfile {
    pub(super) kind: ToolKind,
    speed: f64,
    acceleration: f64,
    max_torque_permille: u16,
}

impl GripperProfile {
    /// Check the whole tool command before allowing the arm trajectory to start.
    pub(super) fn park(
        self,
        measured: &ToolFeedback,
        joint: &JointSpec,
        encoder: ToolEncoder,
    ) -> anyhow::Result<GripperMotion> {
        anyhow::ensure!(
            measured.mode_display.is_some_and(
                |mode| mode == 0 || mode == MeowMotorMode::ProfilePosition.command_code()
            ),
            "Gripper must be disabled or in Profile Position before parking"
        );
        anyhow::ensure!(
            joint.lower <= 0. && 0. <= joint.upper,
            "Gripper zero is outside the model limits"
        );
        anyhow::ensure!(
            self.speed.is_finite()
                && self.speed > 0.
                && self.acceleration.is_finite()
                && self.acceleration > 0.
                && self.max_torque_permille <= 1000,
            "Gripper speed and acceleration must be positive and torque must be 0–1000‰"
        );
        SignedQ8_24::from_revolutions(-encoder.offset / encoder.units_per_rev)?;
        let units = if self.kind == ToolKind::Gp80 { 2. } else { 1. };
        let scale = encoder.units_per_rev.abs();
        let speed = self.speed / units;
        let acceleration = self.acceleration / units;
        MeowProfileLimits {
            velocity_rev_per_s: (speed.min(joint.velocity) / scale) as f32,
            acceleration_rev_per_s2: (acceleration.min(joint.acceleration) / scale) as f32,
            deceleration_rev_per_s2: (acceleration.min(joint.deceleration) / scale) as f32,
        }
        .validate()?;
        Ok(GripperMotion {
            profile: self,
            target: Opening::Position(0.),
        })
    }
}

#[derive(Deserialize)]
pub(crate) struct GripperMotion {
    #[serde(flatten)]
    profile: GripperProfile,
    target: Opening,
}

impl GripperMotion {
    pub(super) async fn execute(
        self,
        servo: &mut Servo<'_>,
        mounted: Option<&ToolInfo>,
        period: Duration,
    ) -> hex_arm::Result<()> {
        let profile = self.profile;
        match profile.kind {
            ToolKind::Gp80 => {
                let target = match self.target {
                    Opening::Open => GripperTarget::Open,
                    Opening::Closed => GripperTarget::Closed,
                    Opening::Position(width) => GripperTarget::Width(width),
                };
                let limits = GripperLimits {
                    width_speed_m_s: profile.speed,
                    width_acceleration_m_s2: profile.acceleration,
                    max_torque_permille: profile.max_torque_permille,
                };
                servo.command_gripper(target, limits, period).await?;
            }
            ToolKind::Gr80 => {
                let tool = mounted
                    .filter(|tool| tool.kind == ToolKind::Gr80)
                    .ok_or_else(|| {
                        hex_arm::Error::Invalid("GR80 command requires a mounted GR80".into())
                    })?;
                let angle = match self.target {
                    Opening::Open => tool.open,
                    Opening::Closed => tool.closed,
                    Opening::Position(angle) => angle,
                };
                let limits = Gr80Limits {
                    speed_rad_s: profile.speed,
                    acceleration_rad_s2: profile.acceleration,
                    max_torque_permille: profile.max_torque_permille,
                };
                servo
                    .command_gr80(Gr80Target::Angle(angle), limits, period)
                    .await?;
            }
        }
        Ok(())
    }
}

/// Position and velocity in independent URDF joint coordinates (m or rad).
#[derive(Clone, Serialize)]
pub(super) struct ToolFeedback {
    pub(super) position: f64,
    pub(super) model_position: f64,
    pub(super) velocity: Option<f64>,
    pub(super) torque_permille: Option<i16>,
    pub(super) mode_display: Option<u8>,
}

impl ToolFeedback {
    pub(super) fn read(servo: &Servo<'_>, kind: ToolKind) -> hex_arm::Result<Self> {
        let mode_display = |mode| {
            Some(match mode {
                MeowMotorLogic::Disabled => 0,
                MeowMotorLogic::Enabled(mode) => mode.command_code(),
                MeowMotorLogic::Error { mode_display, .. } => mode_display,
            })
        };
        Ok(match kind {
            ToolKind::Gp80 => {
                let s = servo.gripper_state()?;
                Self {
                    position: s.width_m / 2.,
                    model_position: s.width_m / 2.,
                    velocity: s.width_velocity_m_s.map(|v| v / 2.),
                    torque_permille: s.torque_permille,
                    mode_display: mode_display(s.mode),
                }
            }
            ToolKind::Gr80 => {
                let s = servo.gr80_state()?;
                Self {
                    position: s.angle_rad,
                    model_position: s.model_angle_rad,
                    velocity: s.velocity_rad_s,
                    torque_permille: s.torque_permille,
                    mode_display: mode_display(s.mode),
                }
            }
        })
    }
}
