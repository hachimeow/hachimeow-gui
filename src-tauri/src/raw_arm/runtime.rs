use super::commands::{Command, Inbox, Reply};
use super::gripper::{GripperSdo, ToolFeedback};
use super::model::{feedback_poses, Limits, Pose, PreviewSeed, ToolInfo, ToolKind, AXES, Q};
use anyhow::{anyhow, ensure, Context, Result};
use can_transport::CanBus;
use hex_arm::hardware::{
    ArmBus, AxisControl, BusConfig, CycleReport, Direction, GoalTolerance, MeowMotorLogic, Servo,
    ToolEncoder,
};
use hex_arm::{ArmModel, JointState};
use hex_motor::meow_motor::{MeowFactoryCalibration, MeowMotorMode};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::sync::watch;
use tokio::time::{interval, MissedTickBehavior};

const PERIOD: Duration = Duration::from_millis(4);
const DISPLAY_PERIOD: Duration = Duration::from_millis(40);
const TOOL: u8 = 0x0f;
// Allow one replan within eight configured TPDO periods, measured from the
// last verified GR80 sample. All actual servo frames still require fresh PDOs.
const GR80_REPLAN_WINDOW: Duration = Duration::from_millis(32);

fn stale_position(error: &hex_arm::Error) -> Option<u8> {
    match error {
        hex_arm::Error::Node { node, reason } if reason == "TPDO1 position feedback is stale" => {
            Some(*node)
        }
        _ => None,
    }
}

struct Gr80Move {
    goal: Vec<f64>,
    last_sample: Instant,
    tool_mode: MeowMotorLogic,
}

impl Gr80Move {
    fn sample(servo: &Servo<'_>) -> hex_arm::Result<Option<(Instant, MeowMotorLogic)>> {
        Ok(servo.tool_status()?.and_then(|state| {
            let mode = state.logic?;
            matches!(
                mode,
                MeowMotorLogic::Disabled | MeowMotorLogic::Enabled(MeowMotorMode::ProfilePosition)
            )
            .then_some((state.connection.last_tpdo1?, mode))
        }))
    }

    async fn replan(
        &self,
        servo: &mut Servo<'_>,
        limits: &[hex_arm::AxisLimits],
    ) -> hex_arm::Result<()> {
        let deadline = self.last_sample + GR80_REPLAN_WINDOW;
        let expired = || hex_arm::Error::Node {
            node: TOOL,
            reason: "TPDO1 position feedback is stale".into(),
        };
        loop {
            if Instant::now() >= deadline {
                return Err(expired());
            }
            match servo.tool_status() {
                Ok(Some(state))
                    if state.logic == Some(self.tool_mode)
                        && state
                            .connection
                            .last_tpdo1
                            .is_some_and(|t| t > self.last_sample) =>
                {
                    // move_joints checks the tool and all six axes afresh before
                    // fitting a limited trajectory from measured position and velocity.
                    servo.move_joints(&self.goal, limits)?;
                    if Instant::now() >= deadline {
                        return Err(expired());
                    }
                    return Ok(());
                }
                Err(e) if stale_position(&e) == Some(TOOL) => {}
                Err(e) => return Err(e),
                _ => {
                    return Err(hex_arm::Error::Node {
                        node: TOOL,
                        reason: "GR80 mode or feedback changed during trajectory recovery".into(),
                    })
                }
            }
            tokio::time::sleep_until((Instant::now() + PERIOD).min(deadline).into()).await;
        }
    }
}

#[derive(Clone, Deserialize, Serialize)]
pub(crate) struct Installation {
    direction: [i8; AXES],
    pub(super) offset: Q,
    pub(super) factor: [Option<f64>; AXES],
    #[serde(default)]
    max_torque_permille: [Option<u16>; AXES],
    finger_m_per_rev: f64,
    finger_offset_m: f64,
    jaw_rad_per_rev: f64,
    jaw_offset_rad: f64,
}

impl Installation {
    pub(super) fn torque_limits_by_node(&self) -> Result<Vec<(u8, u16)>> {
        let mut limits = Vec::new();
        for (node_id, limit) in (1..).zip(self.max_torque_permille) {
            if let Some(value) = limit {
                ensure!(value <= 1000, "J{node_id} torque limit must be 0–1000‰");
                limits.push((node_id, value));
            }
        }
        Ok(limits)
    }

    pub(super) fn bus_config(&self, kind: Option<ToolKind>) -> Result<BusConfig> {
        ensure!(
            self.direction.iter().all(|d| matches!(d, -1 | 1))
                && self.offset.iter().all(|v| v.is_finite())
                && self
                    .factor
                    .iter()
                    .flatten()
                    .all(|v| v.is_finite() && *v > 0.),
            "Invalid joint direction, offset or torque factor"
        );
        let mut config = BusConfig::firefly_y6(kind.map(|_| TOOL));
        if let (Some(kind), Some(tool)) = (kind, &mut config.tool) {
            tool.encoder = Some(self.tool_encoder(kind)?);
        }
        Ok(config)
    }

    pub(super) fn tool_encoder(&self, kind: ToolKind) -> Result<ToolEncoder> {
        let (units_per_rev, offset) = match kind {
            ToolKind::Gp80 => (self.finger_m_per_rev, self.finger_offset_m),
            ToolKind::Gr80 => (self.jaw_rad_per_rev, self.jaw_offset_rad),
        };
        ensure!(
            units_per_rev.is_finite() && units_per_rev != 0. && offset.is_finite(),
            "Invalid {kind:?} encoder scale or offset"
        );
        Ok(ToolEncoder {
            joint_index: 0,
            units_per_rev,
            offset,
        })
    }

    pub(super) fn axes(
        &self,
        bus: &ArmBus,
        model: &ArmModel,
    ) -> (Vec<AxisControl>, Vec<FactoryReading>) {
        let mut axes = Vec::with_capacity(AXES);
        let mut factors = Vec::with_capacity(AXES);
        for (i, joint) in model.joints().iter().enumerate() {
            let node_id = (i + 1) as u8;
            let factory =
                FactoryReading::from_calibration(bus.cached_factory_calibration(node_id), None);
            axes.push(AxisControl {
                joint: joint.name.clone(),
                node_id,
                direction: if self.direction[i] == 1 {
                    Direction::Positive
                } else {
                    Direction::Negative
                },
                zero_offset_rad: self.offset[i],
                raw_nm_per_nm: factory.effective(self.factor[i]).unwrap_or_default(),
                kp_nm_per_rad: 0.,
                kd_nm_s_per_rad: 0.,
            });
            factors.push(factory);
        }
        (axes, factors)
    }
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub(crate) enum FactoryReading {
    Valid {
        factor: f64,
    },
    Missing,
    Error {
        error: String,
        last_valid: Option<f64>,
    },
}

impl FactoryReading {
    fn last_valid(&self) -> Option<f64> {
        match self {
            Self::Valid { factor } => Some(*factor),
            Self::Error { last_valid, .. } => *last_valid,
            Self::Missing => None,
        }
    }

    fn effective(&self, manual: Option<f64>) -> Option<f64> {
        manual.or_else(|| match self {
            Self::Missing => Some(1.0),
            _ => self.last_valid(),
        })
    }

    fn from_calibration(
        result: hex_arm::Result<&MeowFactoryCalibration>,
        last_valid: Option<f64>,
    ) -> Self {
        match result {
            Ok(calibration) => match calibration.valid() {
                Some(v) => Self::Valid {
                    factor: v.torque.factor,
                },
                None => Self::Missing,
            },
            Err(error) => Self::Error {
                error: error.to_string(),
                last_valid,
            },
        }
    }
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum Control {
    Hold,
    Float,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum Mode {
    #[default]
    Monitor,
    Hold,
    Float,
    Recovery,
}

#[derive(Clone, Copy, Deserialize, Serialize)]
pub(crate) struct Gains {
    kp: Q,
    kd: Q,
    damping: f64,
}

impl Gains {
    pub(super) fn apply(&self, axes: &[AxisControl], mode: Control) -> Result<Vec<AxisControl>> {
        let map = BusConfig::firefly_y6(None).mapping;
        let mut tuned = axes.to_vec();
        for (i, a) in tuned.iter_mut().enumerate() {
            ensure!(
                a.raw_nm_per_nm > 0.,
                "J{} factory torque factor unavailable. Reread calibration in monitor mode or set an override.",
                i + 1
            );
            let (kp, kd) = match mode {
                Control::Hold => (self.kp[i], self.kd[i]),
                Control::Float => (0., self.damping),
            };
            let scale = TAU * a.raw_nm_per_nm;
            ensure!(
                (0.0..=f64::from(map.kp_max)).contains(&(kp * scale))
                    && (0.0..=f64::from(map.kd_max)).contains(&(kd * scale)),
                "{} gains exceed the MIT encoding range",
                a.joint
            );
            a.kp_nm_per_rad = kp;
            a.kd_nm_s_per_rad = kd;
        }
        Ok(tuned)
    }
}

// Use the driver's representation and defaults while validating IPC input at the boundary.
#[derive(Deserialize, Serialize)]
#[serde(remote = "GoalTolerance")]
struct GoalToleranceFields {
    #[serde(deserialize_with = "deserialize_tolerance")]
    position_rad: f64,
    #[serde(deserialize_with = "deserialize_tolerance")]
    velocity_rad_s: f64,
}

fn deserialize_tolerance<'de, D: serde::Deserializer<'de>>(data: D) -> Result<f64, D::Error> {
    let value = f64::deserialize(data)?;
    if value.is_finite() && value >= 0. {
        Ok(value)
    } else {
        Err(serde::de::Error::custom(
            "Arrival tolerances must be finite and nonnegative",
        ))
    }
}

#[derive(Clone, Copy, Default, Deserialize, Serialize)]
pub(crate) struct ArrivalTolerance(#[serde(with = "GoalToleranceFields")] GoalTolerance);

impl ArrivalTolerance {
    fn at_goal(self, mode: Mode, report: &CycleReport) -> bool {
        mode == Mode::Hold && report.at_goal(self.0)
    }
}

#[derive(Clone, Serialize)]
pub(crate) struct Feedback {
    q: Vec<f64>,
    velocity: Vec<f64>,
    #[serde(skip)]
    acceleration: Vec<f64>,
    pub(super) tool: Option<ToolFeedback>,
    tcp: Pose,
    preview_seed: PreviewSeed,
    gravity_nm: Option<Vec<f64>>,
    moving: bool,
    at_goal: bool,
}

impl Feedback {
    fn from_cycle(
        servo: &Servo<'_>,
        tool: Option<ToolKind>,
        report: &CycleReport,
        at_goal: bool,
    ) -> Result<Self> {
        let (tcp, preview_seed) = feedback_poses(servo.model(), &report.measured_q)?;
        Ok(Self {
            tcp,
            preview_seed,
            q: report.measured_q.clone(),
            velocity: report
                .measured_velocity_rad_s
                .iter()
                .map(|v| v.unwrap_or(0.))
                .collect(),
            acceleration: report.reference.acceleration.clone(),
            gravity_nm: Some(report.commanded_gravity_nm.clone()),
            moving: !report.at_trajectory_end,
            at_goal,
            tool: tool
                .map(|kind| ToolFeedback::read(servo, kind))
                .transpose()?,
        })
    }

    pub(super) fn start(&self) -> Result<JointState, String> {
        self.preview_seed.start(&self.velocity, &self.acceleration)
    }
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Serialize)]
#[serde(try_from = "Q")]
pub(crate) struct GravityScale(Q);

impl Default for GravityScale {
    fn default() -> Self {
        Self([1.; AXES])
    }
}

impl TryFrom<Q> for GravityScale {
    type Error = &'static str;

    fn try_from(scale: Q) -> Result<Self, Self::Error> {
        if scale.iter().all(|v| v.is_finite() && *v >= 0.) {
            Ok(Self(scale))
        } else {
            Err("Each gravity feedforward scale must be finite and nonnegative")
        }
    }
}

#[derive(Clone, Default, Serialize)]
pub(crate) struct Status {
    pub(super) mode: Mode,
    pub(super) feedback: Option<Feedback>,
    pub(super) error: Option<String>,
    pub(super) motion_interruption: Option<String>,
    pub(super) gravity_scale: GravityScale,
    pub(super) goal_tolerance: ArrivalTolerance,
    #[serde(skip)]
    pub(super) factory: Vec<FactoryReading>,
    #[serde(skip)]
    pub(super) offsets: Q,
    #[serde(skip)]
    pub(super) gains: Option<Gains>,
    #[serde(skip)]
    pub(super) limits: Option<Limits>,
}

impl Status {
    pub(super) fn new(
        goal_tolerance: ArrivalTolerance,
        gravity_scale: GravityScale,
        offsets: Q,
        factory: Vec<FactoryReading>,
        gains: Option<Gains>,
        limits: Option<Limits>,
    ) -> Self {
        Self {
            goal_tolerance,
            gravity_scale,
            offsets,
            factory,
            gains,
            limits,
            ..Self::default()
        }
    }
}

fn monitor(
    bus: &ArmBus,
    model: &mut ArmModel,
    axes: &[AxisControl],
    encoder: Option<ToolEncoder>,
) -> Result<Feedback> {
    let read = |id| -> Result<_> {
        let s = bus.node_status(id)?;
        ensure!(
            s.connection.online && s.lifecycle.is_ready(),
            "Node 0x{id:02x} has no live PDO feedback"
        );
        let rev = s
            .measurements
            .position
            .context("Missing output-shaft position")?;
        Ok((rev, s.measurements))
    };
    let mut q = Vec::with_capacity(AXES);
    let mut velocity = Vec::with_capacity(AXES);
    for a in axes {
        let (rev, measurements) = read(a.node_id)?;
        q.push(a.joint_position(rev.to_revolutions()));
        let sign = match a.direction {
            Direction::Positive => 1.,
            Direction::Negative => -1.,
        };
        velocity.push(measurements.velocity_rev_per_s.unwrap_or(0.) * TAU * sign);
    }
    let tool = if let (Some(encoder), Some(tool)) = (encoder, model.tool_mut()) {
        let (rev, measurements) = read(TOOL)?;
        let (position, model_position) = encoder.gripper_positions(rev, tool, TOOL)?;
        if tool.positions()[0] != model_position {
            tool.set_positions(&[model_position])?;
        }
        Some(ToolFeedback {
            position,
            model_position,
            velocity: measurements
                .velocity_rev_per_s
                .map(|v| v * encoder.units_per_rev),
            torque_permille: measurements.torque_permille,
            mode_display: measurements.mode_display,
        })
    } else {
        None
    };
    let (tcp, preview_seed) = feedback_poses(model, &q)?;
    Ok(Feedback {
        tcp,
        preview_seed,
        q,
        velocity,
        acceleration: vec![0.; AXES],
        gravity_nm: None,
        moving: false,
        at_goal: false,
        tool,
    })
}

fn publish(tx: &watch::Sender<Status>, mode: Mode, result: Result<Feedback>) {
    tx.send_modify(|s| {
        s.mode = mode;
        (s.feedback, s.error) = match result {
            Ok(feedback) => (Some(feedback), None),
            Err(e) => (None, Some(e.to_string())),
        };
    });
}

fn set_gravity_scale(
    tx: &watch::Sender<Status>,
    scale: GravityScale,
    servo: Option<&mut Servo<'_>>,
) -> Result<()> {
    if let Some(servo) = servo {
        servo.set_gravity_scale(&scale.0)?;
    }
    tx.send_modify(|s| s.gravity_scale = scale);
    Ok(())
}

fn set_goal_tolerance(tx: &watch::Sender<Status>, tolerance: ArrivalTolerance) {
    tx.send_modify(|s| {
        s.goal_tolerance = tolerance;
        if let Some(f) = &mut s.feedback {
            f.at_goal = false;
        }
    });
}

/// The servo stays on this task through preview, UI polling and operator pauses.
/// Only Release calls disable_arm. A failed tick never releases a loaded arm.
async fn serve(
    servo: &mut Servo<'_>,
    gripper_sdo: Option<&GripperSdo>,
    axes: &[AxisControl],
    tool: Option<&ToolInfo>,
    mode: Mode,
    rx: &mut Inbox,
    tx: &watch::Sender<Status>,
) -> Option<Command> {
    let mut timer = interval(PERIOD);
    timer.set_missed_tick_behavior(MissedTickBehavior::Skip);
    let mut previous_ui = Instant::now() - DISPLAY_PERIOD;
    let mut brake_after_gap = false;
    let mut limits: Option<[hex_arm::AxisLimits; AXES]> = None;
    let mut refresh_arrival = false;
    let mut interrupted_by = None;
    let mut gr80_move: Option<Gr80Move> = None;
    let mut gripper_tick_error = None;
    let mut pending_disable: Option<(_, Reply)> = None;
    loop {
        let cmd = if gripper_tick_error.is_some() {
            None
        } else if let Some(cmd) = interrupted_by.take() {
            Some(cmd)
        } else if let Some((mut disable, reply)) = pending_disable.take() {
            tokio::select! {
                biased;
                urgent = rx.priority() => {
                    let _ = reply.send(Err("Gripper disable interrupted. Check measured gripper state.".into()));
                    Some(urgent?)
                }
                result = &mut disable => {
                    let _ = reply.send(result);
                    continue;
                }
                _ = timer.tick() => {
                    pending_disable = Some((disable, reply));
                    None
                }
            }
        } else {
            tokio::select! {
                _ = timer.tick() => None,
                cmd = rx.recv() => Some(cmd?),
            }
        };
        let Some(cmd) = cmd else {
            let result = async {
                if let Some(e) = gripper_tick_error.take() {
                    return Err(e);
                }
                if brake_after_gap {
                    if let Some(l) = limits {
                        servo.stop(&l)?;
                    }
                    brake_after_gap = false;
                }
                servo.tick().await
            }
            .await;
            match result {
                Ok(report) => {
                    if report.at_trajectory_end {
                        limits = None;
                        gr80_move = None;
                    } else if let Some(motion) = &mut gr80_move {
                        match Gr80Move::sample(servo) {
                            Ok(Some((stamp, mode))) => {
                                motion.last_sample = stamp;
                                motion.tool_mode = mode;
                            }
                            Err(e) if stale_position(&e) == Some(TOOL) => {}
                            _ => gr80_move = None,
                        }
                    }
                    if refresh_arrival || previous_ui.elapsed() >= DISPLAY_PERIOD {
                        let status = tx.borrow();
                        let at_goal = status.motion_interruption.is_none()
                            && status.goal_tolerance.at_goal(mode, &report);
                        drop(status);
                        publish(
                            tx,
                            mode,
                            Feedback::from_cycle(servo, tool.map(|t| t.kind), &report, at_goal),
                        );
                        refresh_arrival = false;
                        previous_ui = Instant::now();
                    }
                }
                Err(mut e) => {
                    if let (Some(motion), Some(axes_limits)) = (gr80_move.take(), limits.as_ref()) {
                        if stale_position(&e) == Some(TOOL)
                            && motion.last_sample.elapsed() < GR80_REPLAN_WINDOW
                        {
                            publish(tx, mode, Err(anyhow!(e.to_string())));
                            let recovered = tokio::select! {
                                biased;
                                urgent = rx.priority() => {
                                    // A Stop issued while feedback is stale must still brake
                                    // once feedback returns, even if its immediate plan fails.
                                    brake_after_gap = true;
                                    interrupted_by = Some(urgent?);
                                    continue;
                                }
                                result = motion.replan(servo, axes_limits) => result,
                            };
                            match recovered {
                                Ok(()) => {
                                    refresh_arrival = true;
                                    timer.reset_immediately();
                                    continue;
                                }
                                Err(reason) => e = reason,
                            }
                        }
                    }
                    brake_after_gap = limits.is_some();
                    if brake_after_gap && tx.borrow().motion_interruption.is_none() {
                        let reason = e.to_string();
                        log::warn!("Raw CAN arm trajectory interrupted: {reason}");
                        // Keep the first cause through braking and subsequent healthy feedback.
                        tx.send_modify(|s| {
                            s.motion_interruption = Some(reason);
                            s.feedback = None;
                            s.error = None;
                        });
                        previous_ui = Instant::now();
                    } else if previous_ui.elapsed() >= DISPLAY_PERIOD
                        || (refresh_arrival && tx.borrow().feedback.is_some())
                    {
                        publish(tx, mode, Err(e.into()));
                        previous_ui = Instant::now();
                    }
                }
            }
            continue;
        };
        match cmd {
            Command::SetGoalTolerance(tolerance, reply) => {
                set_goal_tolerance(tx, tolerance);
                refresh_arrival = true;
                let _ = reply.send(Ok(()));
            }
            Command::SetGravityScale(scale, reply) => {
                let result = set_gravity_scale(tx, scale, Some(servo));
                let _ = reply.send(result.map_err(|e| e.to_string()));
            }
            cmd @ (Command::MoveGripper(..) | Command::DisableGripper(_)) => {
                let (motion, reply) = match cmd {
                    Command::MoveGripper(motion, reply) => (Some(motion), reply),
                    Command::DisableGripper(reply) => (None, reply),
                    _ => unreachable!(),
                };
                // Both SDK operations run nested servo ticks. Commit a pending
                // brake before either can service the previous reference.
                if brake_after_gap {
                    if let Some(l) = limits {
                        if let Err(e) = servo.stop(&l) {
                            if let (None, Some(gripper)) = (&motion, gripper_sdo) {
                                // The SDK's disable operation runs nested servo ticks.
                                // Keep using this loop's measured brake and service the
                                // tool's independent mode write on the same transport.
                                pending_disable = Some((
                                    Box::pin(async move {
                                        gripper
                                            .disable_without_position()
                                            .await
                                            .map_err(|e| format!("{e:#}"))
                                    }),
                                    reply,
                                ));
                                continue;
                            }
                            let _ = reply.send(Err(e.to_string()));
                            continue;
                        }
                    }
                    brake_after_gap = false;
                }
                let operation = async {
                    match motion {
                        Some(motion) => motion.execute(servo, tool, PERIOD).await,
                        None => servo.disable_gripper(PERIOD).await,
                    }
                };
                match rx.gripper(operation, reply).await {
                    Ok(cmd) => interrupted_by = cmd,
                    Err(error) if limits.is_some() && stale_position(&error).is_some() => {
                        gripper_tick_error = Some(error)
                    }
                    Err(_) => {} // The gripper caller already received its SDO error.
                }
            }
            Command::Move(goal, l, reply) => {
                let res = (|| -> Result<()> {
                    ensure!(
                        mode == Mode::Hold,
                        "Select position control before executing a trajectory"
                    );
                    let axes_limits = l.axes()?;
                    servo.move_joints(&goal, &axes_limits)?;
                    gr80_move = tool
                        .filter(|t| t.kind == ToolKind::Gr80)
                        .and_then(|_| Gr80Move::sample(servo).ok().flatten())
                        .map(|(last_sample, tool_mode)| Gr80Move {
                            goal,
                            last_sample,
                            tool_mode,
                        });
                    mark_motion_started(tx, Some(l), true);
                    limits = Some(axes_limits);
                    brake_after_gap = false;
                    Ok(())
                })();
                let _ = reply.send(res.map_err(|e| e.to_string()));
            }
            Command::Stop(l, reply) => {
                gr80_move = None;
                // Stop may beat the tick that first detects missing feedback.
                // Keep it pending until a measured brake replaces the active move.
                brake_after_gap = limits.is_some();
                let res = (|| -> Result<()> {
                    ensure!(
                        mode == Mode::Hold,
                        "Trajectory braking requires position control"
                    );
                    let edited = l.axes();
                    let valid = edited.is_ok();
                    let axes_limits = edited.or_else(|error| limits.ok_or(error))?;
                    servo.stop(&axes_limits)?;
                    mark_motion_started(tx, valid.then_some(l), false);
                    limits = Some(axes_limits);
                    brake_after_gap = false;
                    Ok(())
                })();
                rx.invalidate_motion();
                let _ = reply.send(res.map_err(|e| e.to_string()));
            }
            Command::Offsets(_, reply) => {
                let _ = reply.send(Err("Change offsets in monitor mode".into()));
            }
            Command::ReadFactory(_, reply) => {
                let _ = reply.send(Err("Reread factory calibration in monitor mode".into()));
            }
            Command::Activate(control, gains, reply) => {
                // Reject an unrepresentable gain without dropping the running servo.
                match gains.apply(axes, control) {
                    Ok(_) => return Some(Command::Activate(control, gains, reply)),
                    Err(e) => {
                        let _ = reply.send(Err(e.to_string()));
                    }
                }
            }
            next => return Some(next),
        }
    }
}

fn mark_motion_started(tx: &watch::Sender<Status>, limits: Option<Limits>, new_goal: bool) {
    tx.send_modify(|s| {
        if new_goal {
            s.motion_interruption = None;
        }
        if limits.is_some() {
            s.limits = limits;
        }
        if let Some(f) = &mut s.feedback {
            f.moving = true;
            f.at_goal = false;
        }
    });
}

pub(super) async fn run(
    (mut bus, transport): (ArmBus, Arc<dyn CanBus>),
    mut model: ArmModel,
    mut axes: Vec<AxisControl>,
    overrides: [Option<f64>; AXES],
    tool: Option<(ToolInfo, ToolEncoder)>,
    mut rx: Inbox,
    tx: watch::Sender<Status>,
) {
    let mut timer = interval(DISPLAY_PERIOD);
    timer.set_missed_tick_behavior(MissedTickBehavior::Skip);
    let mut next = None;
    let mut mode = Mode::Monitor;
    let gripper_sdo = tool
        .as_ref()
        .and_then(|_| GripperSdo::from_session(transport, &bus, TOOL));
    let encoder = tool.as_ref().map(|(_, e)| *e);
    let tool = tool.as_ref().map(|(info, _)| info);
    loop {
        let cmd = match next.take() {
            Some(cmd) => cmd,
            None => tokio::select! {
                _ = timer.tick() => {
                    if mode == Mode::Recovery && axes.iter().map(|a| a.node_id).chain(tool.map(|_| TOOL)).all(|id| bus.node_status(id)
                        .is_ok_and(|s| s.connection.online && s.lifecycle.is_ready() && s.logic == Some(MeowMotorLogic::Disabled))) {
                        mode = Mode::Monitor;
                    }
                    publish(&tx, mode, monitor(&bus, &mut model, &axes, encoder));
                    continue;
                }
                cmd = rx.recv() => match cmd { Some(cmd) => cmd, None => break }
            },
        };
        match cmd {
            Command::Activate(control, gains, reply) => {
                let tuned = match gains.apply(&axes, control) {
                    Ok(tuned) => tuned,
                    Err(e) => {
                        let _ = reply.send(Err(e.to_string()));
                        continue;
                    }
                };
                let scale = tx.borrow().gravity_scale;
                let enabled = match control {
                    Control::Hold => {
                        bus.enable_hold_with_gravity_scale(model.clone(), tuned, &scale.0)
                            .await
                    }
                    Control::Float => {
                        bus.enable_hand_guiding_with_gravity_scale(model.clone(), tuned, &scale.0)
                            .await
                    }
                };
                match enabled {
                    Ok(mut servo) => {
                        mode = match control {
                            Control::Hold => Mode::Hold,
                            Control::Float => Mode::Float,
                        };
                        tx.send_modify(|s| {
                            s.mode = mode;
                            s.error = None;
                            s.motion_interruption = None;
                            s.feedback = None;
                            s.gains = Some(gains);
                        });
                        let _ = reply.send(Ok(()));
                        next = serve(
                            &mut servo,
                            gripper_sdo.as_ref(),
                            &axes,
                            tool,
                            mode,
                            &mut rx,
                            &tx,
                        )
                        .await;
                        if next.is_none() {
                            break;
                        }
                    }
                    Err(error) => {
                        // Mode confirmation may have succeeded on a subset of the axes.
                        mode = Mode::Recovery;
                        publish(&tx, mode, Err(anyhow!(error.to_string())));
                        let _ = reply.send(Err(error.to_string()));
                    }
                }
            }
            Command::SetGravityScale(scale, reply) => {
                let result = set_gravity_scale(&tx, scale, None);
                let _ = reply.send(result.map_err(|e| e.to_string()));
            }
            Command::SetGoalTolerance(tolerance, reply) => {
                set_goal_tolerance(&tx, tolerance);
                let _ = reply.send(Ok(()));
            }
            Command::Release(reply) => {
                let arm_release = bus.disable_arm().await;
                let tool_release = if tool.is_some() {
                    bus.disable_tool().await
                } else {
                    Ok(())
                };
                let res = arm_release.and(tool_release).map_err(|e| e.to_string());
                if res.is_ok() {
                    mode = Mode::Monitor;
                } else {
                    mode = Mode::Recovery;
                }
                publish(&tx, mode, monitor(&bus, &mut model, &axes, encoder));
                rx.invalidate_motion();
                let _ = reply.send(res);
            }
            Command::DisableGripper(reply) => {
                let _ = reply.send(bus.disable_tool().await.map_err(|e| e.to_string()));
            }
            Command::MoveGripper(_, reply) => {
                let _ = reply.send(Err(
                    "Enable hold or hand-guiding before moving the gripper".into()
                ));
            }
            Command::Offsets(offsets, reply) if mode == Mode::Monitor => {
                for (a, offset) in axes.iter_mut().zip(offsets) {
                    a.zero_offset_rad = offset;
                }
                tx.send_modify(|s| s.offsets = offsets);
                publish(&tx, mode, monitor(&bus, &mut model, &axes, encoder));
                let _ = reply.send(Ok(()));
            }
            Command::Offsets(_, reply) => {
                let _ = reply.send(Err("Change offsets in monitor mode".into()));
            }
            Command::ReadFactory(node, reply) => {
                if mode != Mode::Monitor || !(1..=AXES as u8).contains(&node) {
                    let _ = reply.send(Err("Select an arm node J1–J6 in monitor mode".into()));
                    continue;
                }
                let i = usize::from(node - 1);
                let previous = tx.borrow().factory[i].last_valid();
                let calibration = bus.refresh_factory_calibration(node).await;
                let reading = FactoryReading::from_calibration(calibration, previous);
                axes[i].raw_nm_per_nm = reading.effective(overrides[i]).unwrap_or_default();
                tx.send_modify(|s| s.factory[i] = reading.clone());
                let _ = reply.send(Ok(reading));
            }
            // Dropping the bus stops the host heartbeat. The drives apply their
            // configured heartbeat timeout response even if CAN is already unplugged.
            Command::Close => break,
            Command::Move(_, _, reply) | Command::Stop(_, reply) => {
                let _ = reply.send(Err("Select position control first".into()));
            }
        }
    }
}

#[cfg(test)]
#[path = "runtime_integration.rs"]
mod integration;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calibration_read_errors_retain_only_verified_values_and_manual_overrides() {
        let valid = FactoryReading::Valid { factor: 1.2 };
        let failed = |last_valid| FactoryReading::Error {
            error: "SDO timeout".into(),
            last_valid,
        };
        assert_eq!(FactoryReading::Missing.effective(None), Some(1.0));
        assert_eq!(failed(None).effective(None), None);
        assert_eq!(failed(None).effective(Some(0.8)), Some(0.8));
        assert_eq!(failed(valid.last_valid()).effective(None), Some(1.2));
        assert_eq!(failed(valid.last_valid()).effective(Some(0.8)), Some(0.8));
    }

    #[test]
    fn arrival_requires_finished_profile_and_all_joint_feedback_within_thresholds() {
        let mut report = CycleReport {
            reference: JointState::at_rest(&[0.; AXES]),
            measured_q: vec![0.; AXES],
            measured_velocity_rad_s: vec![Some(0.); AXES],
            commanded_velocity_rad_s: vec![],
            requested_gravity_nm: vec![],
            commanded_gravity_nm: vec![],
            at_trajectory_end: true,
            has_endpoint_feedback: true,
        };
        report.measured_q[5] = -0.01;
        report.measured_velocity_rad_s[3] = Some(-0.03);
        let thresholds = |position: f64, velocity: f64| {
            ArrivalTolerance(GoalTolerance {
                position_rad: position,
                velocity_rad_s: velocity,
            })
        };
        assert!(!thresholds(0.005, 0.03).at_goal(Mode::Hold, &report));
        assert!(!thresholds(0.01, 0.02).at_goal(Mode::Hold, &report));
        let relaxed = thresholds(0.01, 0.03);
        assert!(relaxed.at_goal(Mode::Hold, &report));
        for mode in [Mode::Monitor, Mode::Float, Mode::Recovery] {
            assert!(!relaxed.at_goal(mode, &report));
        }
        report.at_trajectory_end = false;
        assert!(!relaxed.at_goal(Mode::Hold, &report));
        report.at_trajectory_end = true;
        report.has_endpoint_feedback = false;
        assert!(!relaxed.at_goal(Mode::Hold, &report));
        report.has_endpoint_feedback = true;
        report.measured_velocity_rad_s[4] = None;
        assert!(!relaxed.at_goal(Mode::Hold, &report));
    }

    #[test]
    fn session_accepts_nonnegative_thresholds_and_defaults_to_driver_values() {
        let (tx, status) = watch::channel(Status::default());
        assert_eq!(
            serde_json::to_value(status.borrow().goal_tolerance).unwrap(),
            serde_json::json!({"position_rad": 0.005, "velocity_rad_s": 0.02})
        );
        let values = serde_json::json!({"position_rad": 0, "velocity_rad_s": 0.7});
        let tolerance = serde_json::from_value(values).unwrap();
        set_goal_tolerance(&tx, tolerance);
        assert_eq!(status.borrow().goal_tolerance.0.position_rad, 0.);
        assert_eq!(status.borrow().goal_tolerance.0.velocity_rad_s, 0.7);
        for invalid in [
            serde_json::json!({"position_rad": -0.001, "velocity_rad_s": 0.}),
            serde_json::json!({"position_rad": 0., "velocity_rad_s": -0.01}),
            serde_json::json!({"position_rad": null, "velocity_rad_s": 0.}),
        ] {
            assert!(serde_json::from_value::<ArrivalTolerance>(invalid).is_err());
        }
    }

    #[test]
    fn changing_tolerance_clears_arrival_on_displayed_feedback() {
        let tcp = Pose::default();
        let q = vec![0.; AXES];
        let feedback = Feedback {
            preview_seed: PreviewSeed::Ready {
                q: q.clone(),
                tcp: tcp.clone(),
            },
            q,
            velocity: vec![0.; AXES],
            acceleration: vec![0.; AXES],
            tool: None,
            tcp,
            gravity_nm: None,
            moving: false,
            at_goal: true,
        };
        let (tx, status) = watch::channel(Status::default());
        publish(&tx, Mode::Hold, Ok(feedback));
        set_goal_tolerance(
            &tx,
            ArrivalTolerance(GoalTolerance {
                position_rad: 0.1,
                velocity_rad_s: 0.1,
            }),
        );
        let displayed = status.borrow();
        assert_eq!(displayed.goal_tolerance.0.position_rad, 0.1);
        assert!(!displayed.feedback.as_ref().unwrap().at_goal);
    }

    #[test]
    fn installation_only_sets_limits_for_selected_arm_nodes() {
        let mut installation: Installation = serde_json::from_value(serde_json::json!({
            "direction": [1, 1, 1, 1, 1, 1],
            "offset": [0, 0, 0, 0, 0, 0],
            "factor": [null, null, null, null, null, null],
            "finger_m_per_rev": 0.04, "finger_offset_m": 0.,
            "jaw_rad_per_rev": 2.4, "jaw_offset_rad": 0.
        }))
        .unwrap();
        assert!(installation.torque_limits_by_node().unwrap().is_empty());
        installation.max_torque_permille = [None, Some(0), None, Some(350), None, Some(1000)];
        assert_eq!(
            installation.torque_limits_by_node().unwrap(),
            [(2, 0), (4, 350), (6, 1000)]
        );
        installation.max_torque_permille[5] = Some(1001);
        assert!(installation.torque_limits_by_node().is_err());
    }

    #[test]
    fn session_keeps_gravity_scales_across_modes_feedback_and_rejected_edits() {
        let (tx, status) = watch::channel(Status::default());
        assert_eq!(status.borrow().gravity_scale.0, [1.; AXES]);
        let scales: GravityScale = serde_json::from_str("[0,0.85,1.1,1,0.95,1]").unwrap();
        set_gravity_scale(&tx, scales, None).unwrap();
        for mode in [Mode::Hold, Mode::Float, Mode::Monitor] {
            publish(&tx, mode, Err(anyhow!("waiting for feedback")));
            assert_eq!(status.borrow().gravity_scale, scales);
            assert_eq!(status.borrow().mode, mode);
        }
        for value in [-1., f64::NAN, f64::INFINITY] {
            let mut invalid = [2.; AXES];
            invalid[5] = value;
            assert!(GravityScale::try_from(invalid).is_err());
        }
        assert!(serde_json::from_str::<GravityScale>("[1,1,1,1,1]").is_err());
        assert!(serde_json::from_str::<GravityScale>("[1,1,1,1,1,-1]").is_err());
        assert_eq!(status.borrow().gravity_scale, scales);
    }

    #[test]
    fn selecting_a_tool_uses_only_its_signed_encoder_calibration() {
        let mut installation = Installation {
            direction: [1; AXES],
            offset: [0.; AXES],
            factor: [None; AXES],
            max_torque_permille: [None; AXES],
            finger_m_per_rev: 0.04,
            finger_offset_m: 0.01,
            jaw_rad_per_rev: -2.4,
            jaw_offset_rad: 0.6,
        };
        for (kind, scale, offset) in [(ToolKind::Gp80, 0.04, 0.01), (ToolKind::Gr80, -2.4, 0.6)] {
            let node = installation.bus_config(Some(kind)).unwrap().tool.unwrap();
            let encoder = node.encoder.unwrap();
            assert_eq!(node.node_id, TOOL);
            assert_eq!(
                (encoder.joint_index, encoder.units_per_rev, encoder.offset),
                (0, scale, offset)
            );
        }
        installation.jaw_rad_per_rev = 0.;
        assert!(installation.bus_config(Some(ToolKind::Gr80)).is_err());
        assert!(installation.bus_config(Some(ToolKind::Gp80)).is_ok());
        assert!(installation.bus_config(None).unwrap().tool.is_none());
    }

    #[test]
    fn hand_guiding_keeps_installation_and_has_only_velocity_feedback() {
        let axes: Vec<_> = (0..AXES)
            .map(|i| AxisControl {
                joint: format!("joint_{}", i + 1),
                node_id: (i + 1) as u8,
                direction: Direction::Negative,
                zero_offset_rad: 0.2,
                raw_nm_per_nm: 1.1,
                kp_nm_per_rad: 0.,
                kd_nm_s_per_rad: 0.,
            })
            .collect();
        let gains = Gains {
            kp: [50.; AXES],
            kd: [3.; AXES],
            damping: 0.75,
        };
        let hold = gains.apply(&axes, Control::Hold).unwrap();
        let float = gains.apply(&axes, Control::Float).unwrap();
        for (h, f) in hold.iter().zip(float) {
            assert_eq!((h.kp_nm_per_rad, h.kd_nm_s_per_rad), (50., 3.));
            assert_eq!((f.kp_nm_per_rad, f.kd_nm_s_per_rad), (0., 0.75));
            assert_eq!(f.joint_position(0.25), h.joint_position(0.25));
            assert_eq!(f.raw_nm_per_nm, h.raw_nm_per_nm);
        }
    }
}
