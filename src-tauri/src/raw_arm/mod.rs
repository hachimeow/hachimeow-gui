//! Hex-arm(Raw CAN) workspace. Planning never sends CAN frames. The session owns the
//! only drive command channel and lives independently of the WebView frame rate.
mod clear_errors;
mod commands;
mod gripper;
mod model;
mod runtime;

use crate::{
    backend,
    can_lease::{CanOwner, CanTransportGate},
};
use anyhow::Context;
use can_transport::CanBus;
use commands::{Command, Sender};
use gripper::{GripperMotion, GripperProfile};
use hex_arm::{
    hardware::{ArmBus, BusConfig},
    ArmModel, JointState,
};
use model::{Limits, ModelInfo, Preview, Target};
use runtime::{
    ArrivalTolerance, Control, FactoryReading, Gains, GravityScale, Installation, Status,
};
use serde::Serialize;
use std::{future::Future, sync::Arc};
use tauri::State;
use tokio::sync::{watch, Mutex};

struct Session {
    tx: Sender,
    status: watch::Receiver<Status>,
    task: tokio::task::JoinHandle<()>,
    connection: Connection,
}

impl Session {
    fn parking_gripper(
        &self,
        profile: Option<GripperProfile>,
        model: &ArmModel,
        feedback: &runtime::Feedback,
    ) -> anyhow::Result<Option<GripperMotion>> {
        let mounted = self.connection.model.tool.as_ref().map(|tool| tool.kind);
        anyhow::ensure!(
            profile.as_ref().map(|profile| profile.kind) == mounted,
            "Parking requires settings for the mounted gripper"
        );
        let Some(profile) = profile else {
            return Ok(None);
        };
        let measured = feedback
            .tool
            .as_ref()
            .context("Waiting for live gripper feedback")?;
        let joint = model
            .tool()
            .and_then(|tool| tool.joints().first())
            .context("Missing gripper model joint")?;
        let encoder = self.connection.installation.tool_encoder(profile.kind)?;
        Ok(Some(profile.park(measured, joint, encoder)?))
    }
}

#[derive(Clone, Serialize)]
pub(crate) struct Connection {
    iface: String,
    data_bitrate: u32,
    installation: Installation,
    goal_tolerance: ArrivalTolerance,
    gravity_scale: GravityScale,
    factory: Vec<FactoryReading>,
    gains: Option<Gains>,
    limits: Option<Limits>,
    arm_xml: String,
    tool_xml: Option<String>,
    model: ModelInfo,
}

#[derive(Default)]
struct Workspace {
    model: Option<(ArmModel, ModelInfo)>,
    xml: (String, Option<String>),
    session: Option<Session>,
    revision: u64,
    preview: Option<(Vec<f64>, Limits)>,
}

impl Workspace {
    fn disconnected_model(&self) -> Result<&(ArmModel, ModelInfo), String> {
        if self.session.is_some() {
            return Err("Arm session already open".into());
        }
        self.model
            .as_ref()
            .ok_or_else(|| "Open the arm URDF first".into())
    }

    fn invalidate(&mut self) {
        self.revision = self.revision.wrapping_add(1);
        self.preview = None;
    }
    fn session(&self) -> Result<&Session, String> {
        self.session
            .as_ref()
            .ok_or_else(|| "Initialize the CAN interface first".into())
    }
}

#[derive(Default)]
pub(crate) struct RawArm {
    inner: Mutex<Workspace>,
}

impl RawArm {
    /// Require disconnection before closing, including while initializing the bus.
    pub(crate) fn blocks_window_close(&self) -> bool {
        self.inner.try_lock().map_or(true, |w| w.session.is_some())
    }

    async fn change_motion(
        &self,
        make: impl FnOnce(commands::Reply) -> Command,
    ) -> Result<(), String> {
        let (tx, reply) = {
            let mut w = self.inner.lock().await;
            let tx = w.session()?.tx.clone();
            w.invalidate();
            let reply = tx.request(make);
            (tx, reply)
        };
        let result = reply.await;
        self.invalidate_after_motion(&tx).await;
        result
    }

    async fn invalidate_after_motion(&self, tx: &Sender) {
        // A concurrent planner may have used the feedback from before this command.
        let mut w = self.inner.lock().await;
        if w.session.as_ref().is_some_and(|s| s.tx.same_session(tx)) {
            w.invalidate();
        }
    }

    async fn park(
        &self,
        limits: Limits,
        gains: Gains,
        gripper: Option<GripperProfile>,
    ) -> Result<(), String> {
        let (tx, epoch, activate, model, start, gripper) = {
            let mut w = self.inner.lock().await;
            let session = w.session()?;
            let tx = session.tx.clone();
            let epoch = tx.epoch();
            let status = session.status.borrow();
            if !matches!(status.mode, runtime::Mode::Monitor | runtime::Mode::Hold) {
                return Err("Select monitor or position control before parking".into());
            }
            let feedback = status
                .feedback
                .as_ref()
                .ok_or("Waiting for live joint feedback")?;
            let start = feedback.start()?;
            let model = w.model.as_ref().ok_or("Open the arm URDF first")?.0.clone();
            let gripper = session
                .parking_gripper(gripper, &model, feedback)
                .map_err(|e| e.to_string())?;
            let activate = (status.mode == runtime::Mode::Monitor).then_some(gains);
            drop(status);
            w.invalidate();
            (tx, epoch, activate, model, start, gripper)
        };
        // Preflight the exact target before enabling a drive. The servo plans
        // again from current feedback when it accepts the trajectory.
        tokio::task::spawn_blocking(move || {
            model::check_parking_trajectory(&model, &start, limits)
        })
        .await
        .map_err(|e| e.to_string())?
        .map_err(|e| e.to_string())?;
        let result = async {
            move_to(
                tx.clone(),
                epoch,
                activate,
                model::PARK_POSITION.to_vec(),
                limits,
            )
            .await?;
            if let Some(gripper) = gripper {
                tx.request_at(epoch, |r| Command::MoveGripper(gripper, r))
                    .await
                    .map_err(|e| {
                        format!("Arm parking trajectory accepted. Check gripper state: {e}")
                    })?;
            }
            Ok(())
        }
        .await;
        self.invalidate_after_motion(&tx).await;
        result
    }
}

#[tauri::command]
pub(crate) async fn raw_arm_model(
    state: State<'_, RawArm>,
    arm_xml: String,
    tool_xml: Option<String>,
) -> Result<ModelInfo, String> {
    let mut w = state.inner.lock().await;
    if w.session.is_some() {
        return Err("Disconnect before changing the mounted model".into());
    }
    let (model, info) = model::load(&arm_xml, tool_xml.as_deref()).map_err(|e| e.to_string())?;
    w.model = Some((model, info.clone()));
    w.xml = (arm_xml, tool_xml);
    w.invalidate();
    Ok(info)
}

async fn open_arm_bus(
    gate: &CanTransportGate,
    iface: &str,
    data_bitrate: u32,
) -> Result<Arc<dyn CanBus>, String> {
    let lease = gate.try_acquire(CanOwner::RawArm)?;
    backend::open_bus(iface, data_bitrate, false, lease)
        .await
        .map(|(bus, _)| bus)
        .map_err(|e| format!("{e:#}"))
}

#[tauri::command]
pub(crate) async fn raw_arm_clear_errors(
    state: State<'_, RawArm>,
    gate: State<'_, CanTransportGate>,
    iface: String,
    data_bitrate: u32,
    installation: Installation,
) -> Result<Vec<u8>, String> {
    let w = state.inner.lock().await;
    let (_, model_info) = w.disconnected_model()?;
    let kind = model_info.tool.as_ref().map(|tool| tool.kind);
    let config = installation.bus_config(kind).map_err(|e| e.to_string())?;
    let bus = open_arm_bus(&gate, &iface, data_bitrate).await?;
    clear_errors::clear_errors(bus, &config)
        .await
        .map_err(|e| format!("{e:#}"))
}

// hex-arm's batch error retains the node ID but formats its per-node causes as text.
// Only the preflight mode/detail diagnostic is eligible for fault recovery.
fn preflight_fault_nodes(error: &hex_arm::Error) -> Option<Vec<u8>> {
    let hex_arm::Error::Batch(failures) = error else {
        return None;
    };
    if failures.is_empty() {
        return None;
    }
    failures
        .iter()
        .map(|&(node, ref reason)| {
            let prefix = format!(
                "CAN node 0x{node:02X}: configuration requires an idle drive, observed mode 0x"
            );
            let (mode, detail) = reason.strip_prefix(&prefix)?.split_once(", error 0x")?;
            if mode.len() != 2
                || detail.len() != 4
                || !mode
                    .bytes()
                    .chain(detail.bytes())
                    .all(|b| b.is_ascii_hexdigit())
            {
                return None;
            }
            let mode = u8::from_str_radix(mode, 16).ok()?;
            let detail = u16::from_str_radix(detail, 16).ok()?;
            clear_errors::is_clearable_fault(mode, detail).then_some(node)
        })
        .collect()
}

async fn initialize_arm(
    bus: Arc<dyn CanBus>,
    config: BusConfig,
    torque_limits: &[(u8, u16)],
) -> Result<(ArmBus, Arc<dyn CanBus>), String> {
    // A servo tick can suspend a gripper SDO while its gs_usb write owns the
    // OUT endpoint. Let one worker finish each write independently so the tick
    // and the host heartbeat can use the endpoint as soon as it is free.
    let bus = backend::protect_feature_bus(bus);
    let open_arm = || {
        ArmBus::new_with_arm_torque_limits(bus.clone(), config.clone(), torque_limits)
            .map_err(|e| e.to_string())
    };
    let mut arm = open_arm()?;
    if let Err(error) = arm.initialize().await {
        let nodes = preflight_fault_nodes(&error).ok_or_else(|| error.to_string())?;
        // Hand host heartbeat ownership to the recovery manager on this same CAN lease.
        drop(arm);
        clear_errors::clear_faulted_nodes(bus.clone(), &config, &nodes)
            .await
            .map_err(|e| format!("{e:#}"))?;
        arm = open_arm()?;
        arm.initialize().await.map_err(|e| e.to_string())?;
    }
    Ok((arm, bus))
}

#[tauri::command]
pub(crate) async fn raw_arm_connect(
    state: State<'_, RawArm>,
    gate: State<'_, CanTransportGate>,
    iface: String,
    data_bitrate: u32,
    installation: Installation,
    goal_tolerance: Option<ArrivalTolerance>,
    gains: Option<Gains>,
    limits: Option<Limits>,
    gravity_scale: Option<GravityScale>,
) -> Result<Vec<FactoryReading>, String> {
    let mut w = state.inner.lock().await;
    let (model, model_info) = w.disconnected_model()?.clone();
    let kind = model_info.tool.as_ref().map(|t| t.kind);
    let config = installation.bus_config(kind).map_err(|e| e.to_string())?;
    let torque_limits = installation
        .torque_limits_by_node()
        .map_err(|e| e.to_string())?;
    let tool = model_info
        .tool
        .clone()
        .zip(config.tool.and_then(|t| t.encoder));
    let bus = open_arm_bus(&gate, &iface, data_bitrate).await?;
    let timer_resolution = crate::timer_resolution::TimerResolution::acquire();
    let (arm, transport) = initialize_arm(bus, config, &torque_limits).await?;
    let (axes, factory) = installation.axes(&arm, &model);
    let (tx, rx) = commands::channel();
    let goal_tolerance = goal_tolerance.unwrap_or_default();
    let gravity_scale = gravity_scale.unwrap_or_default();
    let (publisher, status) = watch::channel(Status::new(
        goal_tolerance,
        gravity_scale,
        installation.offset,
        factory.clone(),
        gains,
        limits,
    ));
    let task = tokio::spawn(async move {
        let _timer_resolution = timer_resolution;
        runtime::run(
            (arm, transport),
            model,
            axes,
            installation.factor,
            tool,
            rx,
            publisher,
        )
        .await
    });
    let connection = Connection {
        iface,
        data_bitrate,
        installation,
        goal_tolerance,
        gravity_scale,
        gains,
        limits,
        factory: factory.clone(),
        arm_xml: w.xml.0.clone(),
        tool_xml: w.xml.1.clone(),
        model: model_info,
    };
    w.session = Some(Session {
        tx,
        status,
        task,
        connection,
    });
    w.invalidate();
    Ok(factory)
}

/// Recover the existing control panel after a WebView reload without touching the bus.
#[tauri::command]
pub(crate) async fn raw_arm_session(
    state: State<'_, RawArm>,
) -> Result<Option<Connection>, String> {
    Ok(state.inner.lock().await.session.as_ref().map(|s| {
        let status = s.status.borrow();
        let mut conn = s.connection.clone();
        conn.installation.offset = status.offsets;
        conn.goal_tolerance = status.goal_tolerance;
        conn.gravity_scale = status.gravity_scale;
        conn.gains = status.gains;
        conn.limits = status.limits;
        conn.factory.clone_from(&status.factory);
        conn
    }))
}

#[tauri::command]
pub(crate) async fn raw_arm_status(state: State<'_, RawArm>) -> Result<Status, String> {
    let w = state.inner.lock().await;
    let session = w.session()?;
    let status = session.status.borrow().clone();
    Ok(status)
}

#[tauri::command]
pub(crate) async fn raw_arm_preview(
    state: State<'_, RawArm>,
    target: Target,
    limits: Limits,
) -> Result<Preview, String> {
    let (model, start, id) = {
        let mut w = state.inner.lock().await;
        w.invalidate();
        let (model, info) = w.model.as_ref().ok_or("Open the arm URDF first")?;
        let mut model = model.clone();
        let start = if let Some(session) = &w.session {
            let status = session.status.borrow();
            let feedback = status
                .feedback
                .as_ref()
                .ok_or("Waiting for live joint feedback")?;
            if let (Some(measured), Some(tool)) = (&feedback.tool, model.tool_mut()) {
                tool.set_positions(&[measured.model_position])
                    .map_err(|e| e.to_string())?;
            }
            feedback.start()?
        } else {
            JointState::at_rest(&info.home)
        };
        (model, start, w.revision)
    };
    // IK can take several hundred iterations for an unreachable input. It must
    // never occupy the servo task or hold the session lock while it runs.
    let preview =
        tokio::task::spawn_blocking(move || model::plan(&model, start, target, limits, id))
            .await
            .map_err(|e| e.to_string())?
            .map_err(|e| e.to_string())?;
    let mut w = state.inner.lock().await;
    if w.revision != id {
        return Err("Preview superseded".into());
    }
    w.preview = Some((preview.goal.clone(), limits));
    Ok(preview)
}

#[tauri::command]
pub(crate) async fn raw_arm_control(
    state: State<'_, RawArm>,
    mode: Control,
    gains: Gains,
) -> Result<(), String> {
    state
        .change_motion(|r| Command::Activate(mode, gains, r))
        .await
}

#[tauri::command]
pub(crate) async fn raw_arm_set_goal_tolerance(
    state: State<'_, RawArm>,
    tolerance: ArrivalTolerance,
) -> Result<(), String> {
    let reply = state
        .inner
        .lock()
        .await
        .session()?
        .tx
        .request(move |r| Command::SetGoalTolerance(tolerance, r));
    reply.await
}

#[tauri::command]
pub(crate) async fn raw_arm_set_gravity_scale(
    state: State<'_, RawArm>,
    scale: GravityScale,
) -> Result<(), String> {
    let reply = state
        .inner
        .lock()
        .await
        .session()?
        .tx
        .request(move |r| Command::SetGravityScale(scale, r));
    reply.await
}

#[tauri::command]
pub(crate) async fn raw_arm_execute(
    state: State<'_, RawArm>,
    id: u64,
    gains: Gains,
) -> Result<(), String> {
    let motion = {
        let w = state.inner.lock().await;
        let (goal, limits) = w
            .preview
            .as_ref()
            .filter(|_| w.revision == id)
            .ok_or("Preview the current target first")?;
        let session = w.session()?;
        let epoch = session.tx.epoch();
        let activate = (session.status.borrow().mode == runtime::Mode::Monitor).then_some(gains);
        move_to(session.tx.clone(), epoch, activate, goal.clone(), *limits)
    };
    motion.await
}

fn move_to(
    tx: Sender,
    epoch: u64,
    activate: Option<Gains>,
    goal: Vec<f64>,
    limits: Limits,
) -> impl Future<Output = Result<(), String>> {
    let activate = activate
        .map(|gains| tx.request_at(epoch, move |r| Command::Activate(Control::Hold, gains, r)));
    async move {
        if let Some(reply) = activate {
            reply.await?;
        }
        // Replan to the chosen endpoint from the newest measured state.
        tx.request_at(epoch, move |r| Command::Move(goal, limits, r))
            .await
    }
}

#[tauri::command]
pub(crate) async fn raw_arm_park(
    state: State<'_, RawArm>,
    limits: Limits,
    gains: Gains,
    gripper: Option<GripperProfile>,
) -> Result<(), String> {
    state.park(limits, gains, gripper).await
}

#[tauri::command]
pub(crate) async fn raw_arm_offsets(
    state: State<'_, RawArm>,
    offsets: model::Q,
) -> Result<(), String> {
    if !offsets.iter().all(|v| v.is_finite()) {
        return Err("Invalid joint offsets".into());
    }
    state.change_motion(|r| Command::Offsets(offsets, r)).await
}

#[tauri::command]
pub(crate) async fn raw_arm_reread_factory_calibration(
    state: State<'_, RawArm>,
    node_id: u8,
) -> Result<FactoryReading, String> {
    let reply = state
        .inner
        .lock()
        .await
        .session()?
        .tx
        .request(move |r| Command::ReadFactory(node_id, r));
    reply.await
}

#[tauri::command]
pub(crate) async fn raw_arm_stop(state: State<'_, RawArm>, limits: Limits) -> Result<(), String> {
    state.change_motion(|r| Command::Stop(limits, r)).await
}

#[tauri::command]
pub(crate) async fn raw_arm_move_gripper(
    state: State<'_, RawArm>,
    motion: GripperMotion,
) -> Result<(), String> {
    state
        .change_motion(|r| Command::MoveGripper(motion, r))
        .await
}

#[tauri::command]
pub(crate) async fn raw_arm_disable_gripper(state: State<'_, RawArm>) -> Result<(), String> {
    let reply = state
        .inner
        .lock()
        .await
        .session()?
        .tx
        .request(Command::DisableGripper);
    reply.await
}

#[tauri::command]
pub(crate) async fn raw_arm_release(state: State<'_, RawArm>) -> Result<(), String> {
    state.change_motion(Command::Release).await
}

#[tauri::command]
pub(crate) async fn raw_arm_disconnect(state: State<'_, RawArm>) -> Result<(), String> {
    let mut w = state.inner.lock().await;
    if let Some(session) = w.session.as_mut() {
        session.tx.close();
        let result = (&mut session.task).await;
        w.session = None;
        w.invalidate();
        result.map_err(|e| e.to_string())?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_exact_preflight_faults_are_recoverable() {
        let fault =
            "CAN node 0x02: configuration requires an idle drive, observed mode 0xA1, error 0x0001";
        assert_eq!(
            preflight_fault_nodes(&hex_arm::Error::Batch(vec![(2, fault.into())])),
            Some(vec![2])
        );
        for reason in [
            fault.replace("node 0x02", "node 0x03"),
            fault.replace("0xA1", "0xFF"),
            fault.replace("0xA1", "0x+1"),
            format!("{fault} (during PDO configuration)"),
        ] {
            assert_eq!(
                preflight_fault_nodes(&hex_arm::Error::Batch(vec![(2, reason)])),
                None
            );
        }
    }

    #[tokio::test]
    async fn close_is_blocked_during_initialization_before_any_drive_is_active() {
        let arm = RawArm::default();
        assert!(!arm.blocks_window_close());
        let initializing = arm.inner.lock().await;
        assert!(arm.blocks_window_close());
        drop(initializing);
        assert!(!arm.blocks_window_close());
    }
}
