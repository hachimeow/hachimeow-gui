//! Wire-level regression tests for the Y6 and its grippers.
use super::*;
use crate::raw_arm::{clear_errors::clear_errors, commands, initialize_arm, model, GripperMotion};
use async_trait::async_trait;
use can_transport::{CanBus, CanCapabilities, CanFilter, CanFrame, CanIoError, CanRx};
use hex_motor::meow_motor::{SignedQ8_24, PRODUCT_CODE_4310, VENDOR_ID};
use std::{
    collections::HashMap,
    sync::{Arc, Mutex},
};
use tokio::sync::{mpsc, oneshot};

const NODES: [u8; 7] = [1, 2, 3, 4, 5, 6, TOOL];
const CAL_AXIS: u8 = 3;
// Published 0x4001 v1 test vector for a 4310 with this serial, factor 1.0,
// no friction calibration. The CRC also binds the vendor and product IDs.
const SERIAL: u32 = 0x0111_b49a;
const FACTORY_WORDS: [u32; 7] = [0x0106_61b2, 0x89ab_cdef, 0x0123_4567, 0x1ccd_3800, 0, 0, 0];

#[derive(Debug, PartialEq, Eq)]
enum Request {
    Nmt(u8),
    Sdo([u8; 8]),
    HostPdo(u32, Vec<u8>),
}

impl Request {
    fn j1_position_target(&self) -> Option<u16> {
        match self {
            Self::HostPdo(0x18a, data) => Some(u16::from_le_bytes([data[6], data[7]])),
            _ => None,
        }
    }
}

fn encode_j1_position(revolutions: f32) -> u16 {
    let target = hex_motor::meow_motor::CompressedMitTarget {
        position: revolutions,
        ..hex_motor::meow_motor::CompressedMitTarget::ZERO
    }
    .to_le_bytes(&BusConfig::firefly_y6(None).mapping);
    u16::from_le_bytes([target[6], target[7]])
}

const CLEAR_COMMAND: Request = Request::Sdo([0x2f, 0x01, 0x44, 0, 0xff, 0, 0, 0]);

#[derive(Default)]
struct Drives {
    nmt: [u8; 16],
    mode: [u8; 16],
    host_heartbeats: usize,
    watchdog_last_heartbeat: Option<std::time::Instant>,
    delayed_after_clear: [bool; 16],
    tool_position: i32,
    j1_position: i32,
    detail: [u16; 16],
    persistent_detail: Option<u8>,
    relatch_after_readback: Option<u8>,
    unsupported_product: Option<u8>,
    offline_node: Option<u8>,
    pause_tpdo1: Option<u8>,
    dictionary: HashMap<(u8, u16, u8), Vec<u8>>,
    requests: [Vec<Request>; 16],
    hold_clear_replies: Option<mpsc::UnboundedSender<CanFrame>>,
    calibration_reads: [u32; 16],
    fail_next_j3_read: bool,
    // Withhold the target readback after the gripper has already entered PP.
    delay_target: Option<oneshot::Sender<CanFrame>>,
}

impl Drives {
    fn assert_initialized(&self, node: u8, pdo_host: u32, slot: u8) {
        let check_entry = |index, sub, expected: &[u8]| {
            assert_eq!(
                self.dictionary.get(&(node, index, sub)).map(Vec::as_slice),
                Some(expected),
                "node {node:#04x} object {index:#06x}:{sub:02x}"
            );
        };
        assert_eq!(self.mode[usize::from(node)], 0, "node {node:#04x} mode");
        check_entry(0x1800, 5, &4u16.to_le_bytes());
        check_entry(0x1016, 1, &[250, 0, 10, 0]);
        check_entry(0x1400, 1, &(0x180 + pdo_host).to_le_bytes());
        check_entry(0x1401, 1, &(0x280 + pdo_host).to_le_bytes());
        // Each slot maps two 32-bit MIT words and one 8-bit mode command.
        check_entry(0x1600, 2 * slot + 1, &0x4103_0220u32.to_le_bytes());
        check_entry(0x1600, 2 * slot + 2, &0x4103_0320u32.to_le_bytes());
        check_entry(0x1601, slot + 1, &0x4401_0008u32.to_le_bytes());
    }

    fn sdo(&mut self, node: u8, data: &[u8]) -> Option<CanFrame> {
        let slot = usize::from(node);
        self.requests[slot].push(Request::Sdo(data.try_into().unwrap()));
        if self.offline_node == Some(node) {
            return None;
        }
        let index = u16::from_le_bytes([data[1], data[2]]);
        let sub = data[3];
        let mut reply = [0; 8];
        reply[1..4].copy_from_slice(&data[1..4]);
        if data[0] == 0x40 {
            let value = match (index, sub) {
                (0x1018, 0) => vec![4],
                (0x1018, 1) => VENDOR_ID.to_le_bytes().to_vec(),
                (0x1018, 2) if self.unsupported_product == Some(node) => vec![0; 4],
                (0x1018, 2) => PRODUCT_CODE_4310.to_le_bytes().to_vec(),
                (0x1018, 3) => 1u32.to_le_bytes().to_vec(),
                (0x1018, 4) => (if node == CAL_AXIS {
                    SERIAL
                } else {
                    u32::from(node)
                })
                .to_le_bytes()
                .to_vec(),
                (0x1008, 0) => b"test".to_vec(),
                (0x2001, 0) => vec![4],
                (0x2001, 1) => vec![node],
                (0x2001, 2) => 1_000_000u32.to_le_bytes().to_vec(),
                (0x2001, 3) => 5_000_000u32.to_le_bytes().to_vec(),
                (0x2001, 4) => vec![1],
                (0x4402, 0) => vec![self.mode[slot]],
                (0x453f, 0) => {
                    let observed = self.detail[slot];
                    // Reassert a fault just after confirming a successful clear.
                    if self.relatch_after_readback == Some(node) && self.mode[slot] == 0 {
                        self.mode[slot] = 0xa1;
                        self.detail[slot] = 0x80;
                    }
                    observed.to_le_bytes().to_vec()
                }
                (0x4572, 0) if !self.dictionary.contains_key(&(node, index, sub)) => {
                    vec![0; 2]
                }
                (0x4001, 0) => {
                    self.calibration_reads[slot] += 1;
                    if node == CAL_AXIS && std::mem::take(&mut self.fail_next_j3_read) {
                        reply[0] = 0x80;
                        reply[4..].copy_from_slice(&0x0800_0020u32.to_le_bytes());
                        return Some(CanFrame::new_data(0x580 + u16::from(node), &reply).unwrap());
                    }
                    vec![if node == CAL_AXIS { 7 } else { 0 }]
                }
                (0x4001, 1..=7) if node == CAL_AXIS => {
                    FACTORY_WORDS[usize::from(sub - 1)].to_le_bytes().to_vec()
                }
                _ => self
                    .dictionary
                    .get(&(node, index, sub))
                    .cloned()
                    .unwrap_or_else(|| vec![0; 4]),
            };
            reply[0] = 0x43 | ((4 - value.len()) as u8) << 2;
            reply[4..4 + value.len()].copy_from_slice(&value);
        } else {
            let len = 4 - usize::from((data[0] >> 2) & 3);
            self.dictionary
                .insert((node, index, sub), data[4..4 + len].to_vec());
            if (index, sub) == (0x4401, 0) {
                if data[4] == 0xff {
                    if self.watchdog_last_heartbeat.is_some() {
                        assert!(
                            self.host_heartbeats > 0,
                            "clear preceded the host heartbeat"
                        );
                    }
                    self.mode[slot] = 0;
                    if self.persistent_detail != Some(node) {
                        self.detail[slot] = 0;
                    }
                } else {
                    self.mode[slot] = data[4];
                }
            }
            reply[0] = 0x60;
        }
        let frame = CanFrame::new_data(0x580 + u16::from(node), &reply).unwrap();
        if self.requests[slot].last() == Some(&CLEAR_COMMAND) {
            if let Some(held) = &self.hold_clear_replies {
                held.send(frame).unwrap();
                return None;
            }
        }
        if node == TOOL && index == 0x457a && data[0] == 0x40 {
            if let Some(seen) = self.delay_target.take() {
                seen.send(frame).unwrap();
                return None;
            }
        }
        Some(frame)
    }
}

#[derive(Default)]
struct Network {
    drives: Mutex<Drives>,
    subscribers: Mutex<Vec<(CanFilter, mpsc::UnboundedSender<CanFrame>)>>,
    usb_out: Option<UsbOut>,
}

#[derive(Default)]
struct UsbOut {
    writer: tokio::sync::Mutex<()>,
    // The next gripper target read holds the USB endpoint until the test completes it.
    delay_target_read: Mutex<Option<oneshot::Sender<oneshot::Sender<()>>>>,
}

impl Network {
    fn emit(&self, frame: CanFrame) {
        self.subscribers.lock().unwrap().retain(|(filter, tx)| {
            !tx.is_closed() && (!filter.matches(&frame) || tx.send(frame).is_ok())
        });
    }

    async fn feedback(self: Arc<Self>) {
        // A physical drive samples independently of the host runtime. Aborting
        // the outer task drops the receiver so the simulated drive also stops.
        let (stop, lifetime) = oneshot::channel::<()>();
        tokio::task::spawn_blocking(move || {
            let _timer_resolution = crate::timer_resolution::TimerResolution::acquire();
            let mut stamp = 0u16;
            let mut cycle = 0u32;
            while !stop.is_closed() {
                let started = std::time::Instant::now();
                stamp = stamp.wrapping_add(4000);
                let mut drives = self.drives.lock().unwrap();
                if drives
                    .watchdog_last_heartbeat
                    .is_some_and(|last| last.elapsed() >= Duration::from_millis(250))
                {
                    for node in NODES.map(usize::from) {
                        drives.mode[node] = 0xa4;
                        drives.detail[node] = 0x8130;
                    }
                }
                for node in NODES {
                    if drives.offline_node == Some(node) {
                        continue;
                    }
                    let slot = usize::from(node);
                    let id = u16::from(node);
                    if cycle % 12 == 0 {
                        self.emit(CanFrame::new_data(0x700 + id, &[drives.nmt[slot]]).unwrap());
                    }
                    if drives.nmt[slot] == 5 {
                        let mut position = [0; 8];
                        if node == TOOL {
                            position[..4].copy_from_slice(&drives.tool_position.to_le_bytes());
                        } else if node == 1 {
                            position[..4].copy_from_slice(&drives.j1_position.to_le_bytes());
                        }
                        position[4..6].copy_from_slice(&stamp.to_le_bytes());
                        if drives.pause_tpdo1 != Some(node) {
                            self.emit(CanFrame::new_fd(0x180 + id, &position, true).unwrap());
                        }
                        // The commissioned status PDO has its own 20 ms timer.
                        if cycle % 5 == 0 {
                            self.emit(
                                CanFrame::new_fd(
                                    0x280 + id,
                                    &[drives.mode[slot], 0, 0, 30, 0, 30, 0],
                                    true,
                                )
                                .unwrap(),
                            );
                        }
                    }
                }
                drop(drives);
                cycle = cycle.wrapping_add(1);
                std::thread::sleep(PERIOD.saturating_sub(started.elapsed()));
            }
        })
        .await
        .unwrap();
        drop(lifetime);
    }
}

struct Receiver(mpsc::UnboundedReceiver<CanFrame>);

#[async_trait]
impl CanRx for Receiver {
    async fn recv(&mut self) -> Result<CanFrame, CanIoError> {
        self.0.recv().await.ok_or(CanIoError::Disconnected)
    }
    fn try_recv(&mut self) -> Result<Option<CanFrame>, CanIoError> {
        match self.0.try_recv() {
            Ok(frame) => Ok(Some(frame)),
            Err(mpsc::error::TryRecvError::Empty) => Ok(None),
            Err(mpsc::error::TryRecvError::Disconnected) => Err(CanIoError::Disconnected),
        }
    }
}

#[async_trait]
impl CanBus for Network {
    fn capabilities(&self) -> CanCapabilities {
        CanCapabilities {
            fd: true,
            max_dlen: 64,
        }
    }
    async fn subscribe(&self, filter: CanFilter) -> Result<Box<dyn CanRx>, CanIoError> {
        // Delay each drive's next SDO after its successful clear readback. Delaying
        // subscription precedes the SDO request/deadline and leaves CAN TX free.
        let delay = if (0x581..=0x58f).contains(&filter.id) {
            let slot = (filter.id - 0x580) as usize;
            let mut drives = self.drives.lock().unwrap();
            let read_detail = Request::Sdo([0x40, 0x3f, 0x45, 0, 0, 0, 0, 0]);
            let delay = drives.watchdog_last_heartbeat.is_some()
                && !drives.delayed_after_clear[slot]
                && drives.mode[slot] == 0
                && drives.requests[slot].last() == Some(&read_detail);
            if delay {
                drives.delayed_after_clear[slot] = true;
            }
            delay
        } else {
            false
        };
        if delay {
            tokio::time::sleep(Duration::from_millis(350)).await;
        }
        let (tx, rx) = mpsc::unbounded_channel();
        self.subscribers.lock().unwrap().push((filter, tx));
        Ok(Box::new(Receiver(rx)))
    }
    async fn send(&self, frame: CanFrame) -> Result<(), CanIoError> {
        let data = frame.data();
        let _endpoint = if let Some(out) = &self.usb_out {
            let guard = out.writer.lock().await;
            if frame.id().raw() == 0x600 + u32::from(TOOL)
                && data.starts_with(&[0x40, 0x7a, 0x45, 0])
            {
                let pending = out.delay_target_read.lock().unwrap().take();
                if let Some(pending) = pending {
                    let (complete, completion) = oneshot::channel();
                    pending.send(complete).unwrap();
                    completion.await.unwrap();
                }
            }
            Some(guard)
        } else {
            None
        };
        let mut drives = self.drives.lock().unwrap();
        match frame.id().raw() {
            0 => {
                drives.requests[usize::from(data[1])].push(Request::Nmt(data[0]));
                let state = match data[0] {
                    0x80 => 127,
                    1 => 5,
                    _ => panic!("unexpected NMT command"),
                };
                drives.nmt[usize::from(data[1])] = state;
                self.emit(CanFrame::new_data(0x700 + u16::from(data[1]), &[state]).unwrap());
            }
            id @ (0x18a | 0x28a) => {
                drives.requests[0].push(Request::HostPdo(id, data.to_vec()));
                if id == 0x28a {
                    drives.mode[1..=6].copy_from_slice(data);
                }
            }
            id @ 0x601..=0x67f => {
                if let Some(reply) = drives.sdo((id - 0x600) as u8, data) {
                    self.emit(reply);
                }
            }
            0x70a => {
                drives.host_heartbeats += 1;
                if let Some(last) = &mut drives.watchdog_last_heartbeat {
                    *last = std::time::Instant::now();
                }
            }
            id => panic!("unexpected CAN ID {id:#x}"),
        }
        Ok(())
    }
}

fn product(name: &str) -> String {
    let assets: serde_json::Value =
        serde_json::from_str(include_str!("../../../src/generated/urdf-assets.json")).unwrap();
    let path = assets["products"][name]["urdfUrl"]
        .as_str()
        .unwrap()
        .trim_start_matches('/');
    std::fs::read_to_string(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../public")
            .join(path),
    )
    .unwrap()
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn gr80_feedback_and_commands_follow_negative_motor_turns_when_opening() {
    let can = Arc::new(Network::default());
    let open = -0.266;
    let rad_per_rev = 2.4;
    let open_position = SignedQ8_24::from_revolutions(open / rad_per_rev).unwrap();
    {
        let mut drives = can.drives.lock().unwrap();
        drives.nmt.fill(127);
        drives.tool_position = open_position.raw();
    }
    let feedback_task = tokio::spawn(can.clone().feedback());
    let (model, info) = model::load(&product("firefly_y6"), Some(&product("gr80"))).unwrap();
    let installation = Installation {
        direction: [1; AXES],
        offset: info.home,
        factor: [Some(1.); AXES],
        max_torque_permille: [None; AXES],
        finger_m_per_rev: 0.04,
        finger_offset_m: 0.,
        jaw_rad_per_rev: rad_per_rev,
        jaw_offset_rad: 0.,
    };
    let mut arm = ArmBus::new(
        can.clone(),
        installation.bus_config(Some(ToolKind::Gr80)).unwrap(),
    )
    .unwrap();
    arm.initialize().await.unwrap();
    let (axes, _) = installation.axes(&arm, &model);
    let mut servo = arm.enable_hold(model, axes).await.unwrap();
    let measured = ToolFeedback::read(&servo, ToolKind::Gr80).unwrap().position;
    let encoder_count = rad_per_rev / f64::from(1 << SignedQ8_24::FRACTIONAL_BITS);
    assert!(
        (measured - open).abs() <= encoder_count,
        "measured {measured}"
    );
    let motion = |target| -> GripperMotion {
        serde_json::from_value(serde_json::json!({
            "kind": "gr80", "target": target, "speed": 0.3, "acceleration": 0.6, "max_torque_permille": 120
        })).unwrap()
    };
    for (target, angle) in [
        (serde_json::json!("closed"), 0.),
        (serde_json::json!({"position": -0.133}), -0.133),
        (serde_json::json!("open"), open),
    ] {
        motion(target)
            .execute(&mut servo, info.tool.as_ref(), PERIOD)
            .await
            .unwrap();
        let expected = SignedQ8_24::from_revolutions(angle / rad_per_rev)
            .unwrap()
            .raw()
            .to_le_bytes();
        assert_eq!(
            can.drives.lock().unwrap().dictionary[&(TOOL, 0x457a, 0)],
            expected
        );
    }
    let err = motion(serde_json::json!({"position": -0.270}))
        .execute(&mut servo, info.tool.as_ref(), PERIOD)
        .await
        .unwrap_err();
    assert!(
        err.to_string()
            .contains("jaw_joint1 position -0.27 outside"),
        "{err}"
    );
    assert_eq!(
        can.drives.lock().unwrap().dictionary[&(TOOL, 0x457a, 0)],
        open_position.to_le_bytes()
    );
    feedback_task.abort();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn gr80_float_accepts_feedback_at_both_tolerance_limits() {
    for (endpoint, direction) in [(-0.266, -1.), (0., 1.)] {
        let boundary = endpoint + direction * 0.005;
        let can = Arc::new(Network::default());
        can.drives.lock().unwrap().nmt.fill(127);
        let source = tokio::spawn(can.clone().feedback());
        let (mut model, info) =
            model::load(&product("firefly_y6"), Some(&product("gr80"))).unwrap();
        // Zero encoder counts gives the exact boundary without rounding it to Q8.24.
        let installation = Installation {
            direction: [1; AXES],
            offset: info.home,
            factor: [Some(1.); AXES],
            max_torque_permille: [None; AXES],
            finger_m_per_rev: 0.04,
            finger_offset_m: 0.,
            jaw_rad_per_rev: 1.,
            jaw_offset_rad: boundary,
        };
        let config = installation.bus_config(Some(ToolKind::Gr80)).unwrap();
        let encoder = config.tool.unwrap().encoder;
        let mut bus = ArmBus::new(can.clone(), config).unwrap();
        bus.initialize().await.unwrap();
        let (axes, _) = installation.axes(&bus, &model);
        let feedback = monitor(&bus, &mut model, &axes, encoder)
            .unwrap()
            .tool
            .unwrap();
        assert_eq!(
            (feedback.position, feedback.model_position),
            (boundary, endpoint)
        );
        for offset in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let invalid = ToolEncoder {
                offset,
                ..encoder.unwrap()
            };
            assert!(monitor(&bus, &mut model, &axes, Some(invalid)).is_err());
        }
        let gains = Gains {
            kp: [0.; AXES],
            kd: [0.; AXES],
            damping: 0.1,
        };
        let mut servo = bus
            .enable_hand_guiding_with_gravity_scale(
                model,
                gains.apply(&axes, Control::Float).unwrap(),
                &[1.; AXES],
            )
            .await
            .unwrap();
        servo.tick().await.unwrap();
        assert_eq!(servo.gr80_state().unwrap().angle_rad, boundary);
        assert_eq!(servo.model().tool().unwrap().positions(), &[endpoint]);

        let inward = SignedQ8_24::from_revolutions(-direction * 0.125).unwrap();
        can.drives.lock().unwrap().tool_position = inward.raw();
        tokio::time::sleep(PERIOD * 5).await;
        servo.tick().await.unwrap();
        assert_eq!(
            servo.model().tool().unwrap().positions(),
            &[boundary + inward.to_revolutions()]
        );
        can.drives.lock().unwrap().tool_position = direction as i32;
        tokio::time::sleep(PERIOD * 5).await;
        assert!(servo.gr80_state().is_err());
        assert!(servo.tick().await.is_err());
        source.abort();
    }
}

#[tokio::test]
async fn healthy_connect_uses_the_original_initialization_protocol() {
    let config = BusConfig::firefly_y6(Some(TOOL));
    let baseline = Arc::new(Network::default());
    let actual = Arc::new(Network::default());
    baseline.drives.lock().unwrap().nmt.fill(127);
    actual.drives.lock().unwrap().nmt.fill(127);
    let baseline_feedback = tokio::spawn(baseline.clone().feedback());
    let actual_feedback = tokio::spawn(actual.clone().feedback());
    let mut original = ArmBus::new(baseline.clone(), config.clone()).unwrap();
    original.initialize().await.unwrap();
    let _arm = initialize_arm(actual.clone(), config, &[]).await.unwrap();

    // Include all SDO reads and writes, NMT commands and any host PDO. Only
    // scheduling between independent nodes and periodic heartbeats may vary.
    let baseline = baseline.drives.lock().unwrap();
    let actual = actual.drives.lock().unwrap();
    for (node, (expected, observed)) in baseline.requests.iter().zip(&actual.requests).enumerate() {
        assert_eq!(
            observed.len(),
            expected.len(),
            "node {node:#04x} request count"
        );
        for (index, (got, want)) in observed.iter().zip(expected).enumerate() {
            assert_eq!(got, want, "node {node:#04x} request {index}");
        }
    }
    baseline_feedback.abort();
    actual_feedback.abort();
}

#[tokio::test]
async fn reconnect_clears_seven_heartbeat_faults_and_keeps_the_watchdogs_fed() {
    let can = Arc::new(Network::default());
    {
        let mut drives = can.drives.lock().unwrap();
        drives.nmt.fill(127);
        for node in NODES {
            let slot = usize::from(node);
            drives.mode[slot] = 0xa4;
            drives.detail[slot] = 0x8130;
            drives
                .dictionary
                .insert((node, 0x1016, 1), vec![250, 0, 10, 0]);
        }
        drives.watchdog_last_heartbeat = Some(std::time::Instant::now());
    }
    let feedback = tokio::spawn(can.clone().feedback());
    let (_arm, _) = initialize_arm(can.clone(), BusConfig::firefly_y6(Some(TOOL)), &[])
        .await
        .unwrap();
    let drives = can.drives.lock().unwrap();
    for node in NODES {
        let slot = usize::from(node);
        assert!(drives.delayed_after_clear[slot], "node {node:#04x}");
        assert_eq!(drives.detail[slot], 0);
        assert_eq!(
            drives.requests[slot]
                .iter()
                .filter(|cmd| **cmd == CLEAR_COMMAND)
                .count(),
            1,
            "node {node:#04x}"
        );
        if node == TOOL {
            drives.assert_initialized(node, 0x11, 0);
        } else {
            drives.assert_initialized(node, 0x0a, node - 1);
        }
    }
    feedback.abort();
}

#[tokio::test]
async fn foreign_heartbeat_consumer_blocks_startup_fault_recovery() {
    let can = Arc::new(Network::default());
    {
        let mut drives = can.drives.lock().unwrap();
        drives.nmt.fill(127);
        drives.mode[1] = 0xa4;
        drives.detail[1] = 0x8130;
        drives
            .dictionary
            .insert((TOOL, 0x1016, 1), vec![250, 0, 11, 0]);
    }
    let feedback = tokio::spawn(can.clone().feedback());
    let result = initialize_arm(can.clone(), BusConfig::firefly_y6(Some(TOOL)), &[]).await;
    let error = result
        .err()
        .expect("foreign heartbeat consumer must block reconnect");
    assert!(
        error.contains("0x0F") && error.contains("another host"),
        "{error}"
    );
    let drives = can.drives.lock().unwrap();
    assert_eq!(drives.host_heartbeats, 0);
    assert!(drives
        .requests
        .iter()
        .flatten()
        .all(|request| { matches!(request, Request::Sdo(data) if data[0] == 0x40) }));
    feedback.abort();
}

#[tokio::test]
async fn arm_and_tool_clear_requests_can_both_be_outstanding() {
    for automatic in [false, true] {
        let can = Arc::new(Network::default());
        let (hold, mut replies) = mpsc::unbounded_channel();
        {
            let mut drives = can.drives.lock().unwrap();
            drives.nmt.fill(127);
            drives.mode[2] = 0xa1;
            drives.detail[usize::from(TOOL)] = 0x80;
            drives.hold_clear_replies = Some(hold);
        }
        let feedback = tokio::spawn(can.clone().feedback());
        let config = BusConfig::firefly_y6(Some(TOOL));
        let action = async {
            if automatic {
                initialize_arm(can.clone(), config, &[]).await.unwrap();
            } else {
                assert_eq!(clear_errors(can.clone(), &config).await.unwrap(), [2, TOOL]);
            }
        };
        let acknowledge = async {
            let first = replies.recv().await.unwrap();
            let second = replies.recv().await.unwrap();
            let mut ids = [first.id().raw(), second.id().raw()];
            ids.sort_unstable();
            assert_eq!(ids, [0x582, 0x580 + u32::from(TOOL)]);
            can.emit(second);
            can.emit(first);
        };
        tokio::time::timeout(Duration::from_secs(3), async {
            tokio::join!(action, acknowledge);
        })
        .await
        .expect("both clear requests must be sent before either reply is delivered");
        feedback.abort();
    }
}

#[tokio::test]
async fn fault_reappearing_after_clear_stops_the_initialization_retry() {
    let can = Arc::new(Network::default());
    {
        let mut drives = can.drives.lock().unwrap();
        drives.nmt.fill(127);
        drives.mode[2] = 0xa1;
        drives.detail[2] = 0x80;
        drives.relatch_after_readback = Some(2);
    }
    let feedback = tokio::spawn(can.clone().feedback());
    let result = tokio::time::timeout(
        Duration::from_secs(3),
        initialize_arm(can.clone(), BusConfig::firefly_y6(None), &[]),
    )
    .await
    .expect("a recurring fault must terminate the retry");
    let error = result.err().expect("the retry must report the fault");
    assert!(
        error.contains("preflight after automatic fault clear failed")
            && error.contains("0x02")
            && error.contains("0x0080"),
        "{error}"
    );
    let heartbeats = can.drives.lock().unwrap().host_heartbeats;
    tokio::time::sleep(Duration::from_millis(150)).await;
    let drives = can.drives.lock().unwrap();
    assert_eq!(
        drives.host_heartbeats, heartbeats,
        "failed session kept sending"
    );
    let clears = drives.requests[2]
        .iter()
        .filter(|cmd| **cmd == CLEAR_COMMAND)
        .count();
    assert_eq!(clears, 1, "only one recovery pass is allowed");
    assert_eq!(drives.dictionary.len(), 1, "no PDO configuration may start");
    feedback.abort();
}

#[tokio::test]
async fn manual_clear_only_writes_faulted_mounted_nodes_without_configuring_drives() {
    let can = Arc::new(Network::default());
    {
        let mut drives = can.drives.lock().unwrap();
        drives.nmt.fill(127);
        drives.detail[2] = 0x80;
        drives.mode[usize::from(TOOL)] = 0xa1;
    }
    let feedback = tokio::spawn(can.clone().feedback());
    let bare = BusConfig::firefly_y6(None);
    assert_eq!(clear_errors(can.clone(), &bare).await.unwrap(), vec![2]);
    assert!(clear_errors(can.clone(), &bare).await.unwrap().is_empty());
    {
        let drives = can.drives.lock().unwrap();
        assert_eq!(drives.mode[usize::from(TOOL)], 0xa1);
        assert_eq!(drives.dictionary.len(), 1);
        assert_eq!(drives.dictionary[&(2, 0x4401, 0)], [0xff]);
        assert!(drives.nmt.iter().all(|&state| state == 127));
    }
    let mounted = BusConfig::firefly_y6(Some(TOOL));
    assert_eq!(
        clear_errors(can.clone(), &mounted).await.unwrap(),
        vec![TOOL]
    );
    feedback.abort();
}

// J1 is faulted while another configured node is active or unreachable. The
// original preflight reads J1 once; it must not be probed again for recovery.
async fn assert_mixed_failure_stops_after_preflight(can: &Arc<Network>, config: &BusConfig) {
    can.drives.lock().unwrap().requests[1].clear();
    assert!(initialize_arm(can.clone(), config.clone(), &[])
        .await
        .is_err());
    let drives = can.drives.lock().unwrap();
    let mode_read = Request::Sdo([0x40, 0x02, 0x44, 0, 0, 0, 0, 0]);
    assert_eq!(
        drives.requests[1]
            .iter()
            .filter(|cmd| **cmd == mode_read)
            .count(),
        1
    );
    assert!(drives.dictionary.is_empty());
}

#[tokio::test]
async fn missing_or_unrecognized_tool_blocks_all_writes_and_allows_retry() {
    let can = Arc::new(Network::default());
    {
        let mut drives = can.drives.lock().unwrap();
        drives.nmt.fill(127);
        drives.mode[1] = 0xa1;
        drives.offline_node = Some(TOOL);
    }
    let feedback = tokio::spawn(can.clone().feedback());
    let config = BusConfig::firefly_y6(Some(TOOL));
    assert_mixed_failure_stops_after_preflight(&can, &config).await;
    let error = clear_errors(can.clone(), &config).await.unwrap_err();
    assert!(format!("{error:#}").contains("0x0F"), "{error:#}");
    {
        let mut drives = can.drives.lock().unwrap();
        assert!(drives.dictionary.is_empty());
        drives.offline_node = None;
        drives.unsupported_product = Some(TOOL);
    }
    let error = clear_errors(can.clone(), &config).await.unwrap_err();
    assert!(format!("{error:#}").contains("0x0F"), "{error:#}");
    {
        let mut drives = can.drives.lock().unwrap();
        assert!(drives.dictionary.is_empty());
        drives.unsupported_product = None;
    }
    assert_eq!(clear_errors(can.clone(), &config).await.unwrap(), vec![1]);
    feedback.abort();
}

#[tokio::test]
async fn clear_rejects_active_drives_and_unconfirmed_detail() {
    let can = Arc::new(Network::default());
    {
        let mut drives = can.drives.lock().unwrap();
        drives.nmt.fill(127);
        drives.mode[1] = 0xa2;
        drives.mode[2] = 4;
        drives.detail[2] = 0x80;
    }
    let feedback = tokio::spawn(can.clone().feedback());
    let config = BusConfig::firefly_y6(None);
    assert_mixed_failure_stops_after_preflight(&can, &config).await;
    let error = clear_errors(can.clone(), &config).await.unwrap_err();
    assert!(format!("{error:#}").contains("0x02"), "{error:#}");
    {
        let mut drives = can.drives.lock().unwrap();
        assert!(drives.dictionary.is_empty());
        assert_eq!(drives.mode[1], 0xa2);
        assert_eq!(drives.mode[2], 4);
        drives.mode[1] = 0;
        drives.mode[2] = 0xa1;
        drives.persistent_detail = Some(2);
    }
    let error = initialize_arm(can.clone(), config, &[])
        .await
        .err()
        .unwrap();
    assert!(
        error.contains("automatic fault clear failed")
            && error.contains("0x02")
            && error.contains("0x0080"),
        "{error}"
    );
    {
        let drives = can.drives.lock().unwrap();
        assert_eq!(drives.dictionary.len(), 1);
        assert_eq!(drives.dictionary[&(2, 0x4401, 0)], [0xff]);
        assert_eq!(drives.mode[2], 0);
        assert_ne!(drives.detail[2], 0);
    }
    feedback.abort();
}

async fn start_gripper_session(
    can: &Arc<Network>,
    tool_product: &str,
) -> (
    Installation,
    commands::Sender,
    watch::Receiver<Status>,
    tokio::task::JoinHandle<()>,
) {
    let (model, info) = model::load(&product("firefly_y6"), Some(&product(tool_product))).unwrap();
    let installation = Installation {
        direction: [1; AXES],
        offset: info.home,
        factor: [None; AXES],
        max_torque_permille: [None; AXES],
        finger_m_per_rev: 0.04,
        finger_offset_m: 0.,
        jaw_rad_per_rev: 1.,
        jaw_offset_rad: 0.,
    };
    let tool = info.tool.unwrap();
    let config = installation.bus_config(Some(tool.kind)).unwrap();
    let tool = (tool, config.tool.unwrap().encoder.unwrap());
    let (arm, transport) = initialize_arm(can.clone(), config, &[]).await.unwrap();
    {
        let drives = can.drives.lock().unwrap();
        for node in 1..=6 {
            drives.assert_initialized(node, 0x0a, node - 1);
        }
        drives.assert_initialized(TOOL, 0x11, 0);
    }
    let (axes, factory) = installation.axes(&arm, &model);
    let (tx, rx) = commands::channel();
    let (publisher, status) = watch::channel(Status::new(
        Default::default(),
        Default::default(),
        installation.offset,
        factory,
        None,
        None,
    ));
    let task = tokio::spawn(run(
        (arm, transport),
        model,
        axes,
        installation.factor,
        Some(tool),
        rx,
        publisher,
    ));
    (installation, tx, status, task)
}

async fn parking_workspace(
    can: &Arc<Network>,
    tool_product: &str,
) -> (crate::raw_arm::RawArm, watch::Receiver<Status>) {
    use crate::raw_arm::{Connection, RawArm, Session, Workspace};

    let arm_xml = product("firefly_y6");
    let tool_xml = product(tool_product);
    let (model, info) = model::load(&arm_xml, Some(&tool_xml)).unwrap();
    let (installation, tx, mut status, task) = start_gripper_session(can, tool_product).await;
    let connection = Connection {
        iface: "mock".into(),
        data_bitrate: 5_000_000,
        installation,
        goal_tolerance: Default::default(),
        gravity_scale: Default::default(),
        factory: status.borrow().factory.clone(),
        gains: None,
        limits: None,
        arm_xml,
        tool_xml: Some(tool_xml),
        model: info.clone(),
    };
    let state = RawArm {
        inner: tokio::sync::Mutex::new(Workspace {
            model: Some((model, info)),
            session: Some(Session {
                tx,
                status: status.clone(),
                task,
                connection,
            }),
            ..Default::default()
        }),
    };
    tokio::time::timeout(
        Duration::from_secs(2),
        status.wait_for(|s| s.feedback.is_some()),
    )
    .await
    .unwrap()
    .unwrap();
    (state, status)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn park_from_monitor_commands_zero_gripper_and_holds_the_storage_pose() {
    let can = Arc::new(Network::default());
    {
        let mut drives = can.drives.lock().unwrap();
        drives.nmt.fill(127);
        drives.j1_position = SignedQ8_24::from_revolutions(0.005).unwrap().raw();
        drives.tool_position = SignedQ8_24::from_revolutions(0.25).unwrap().raw();
    }
    let feedback = tokio::spawn(can.clone().feedback());
    let (state, mut status) = parking_workspace(&can, "gp80").await;
    let limits = serde_json::from_str(r#"{"velocity":0.5,"acceleration":1,"jerk":4}"#).unwrap();
    let gains = Gains {
        kp: [1.; AXES],
        kd: [0.; AXES],
        damping: 0.1,
    };
    let profile = |speed: f64| {
        Some(
            serde_json::from_value(serde_json::json!({
                "kind": "gp80", "speed": speed, "acceleration": 0.02, "max_torque_permille": 120
            }))
            .unwrap(),
        )
    };

    assert!(state.park(limits, gains, profile(0.)).await.is_err());
    assert_eq!(status.borrow().mode, Mode::Monitor);
    {
        let drives = can.drives.lock().unwrap();
        assert_eq!(drives.mode, [0; 16]);
        assert!(!drives.dictionary.contains_key(&(TOOL, 0x457a, 0)));
    }
    state.park(limits, gains, profile(0.01)).await.unwrap();
    {
        let mut drives = can.drives.lock().unwrap();
        assert_eq!(drives.dictionary[&(TOOL, 0x457a, 0)], 0i32.to_le_bytes());
        // Report arrival only after the arm and gripper have received their targets.
        drives.j1_position = 0;
        drives.tool_position = 0;
    }
    let arrived = tokio::time::timeout(
        Duration::from_secs(2),
        status.wait_for(|s| {
            s.mode == Mode::Hold
                && s.feedback.as_ref().is_some_and(|f| {
                    f.at_goal
                        && f.q == [0., -1.57, 1.57, 0., 0., 0.]
                        && f.tool.as_ref().is_some_and(|t| t.position == 0.)
                })
        }),
    )
    .await
    .is_ok_and(|result| result.is_ok());
    let snapshot = status.borrow().clone();
    assert!(
        arrived,
        "Parking status: {}",
        serde_json::to_string(&snapshot).unwrap()
    );
    assert_eq!(can.drives.lock().unwrap().mode[1..=6], [4; AXES]);

    // An arm already at the storage pose must still receive the gripper command.
    // Simulate a mismatched target readback after the trajectory was accepted.
    let (seen, readback) = oneshot::channel();
    can.drives.lock().unwrap().delay_target = Some(seen);
    let (result, ()) = tokio::join!(state.park(limits, gains, profile(0.01)), async {
        let frame = tokio::time::timeout(Duration::from_secs(2), readback)
            .await
            .unwrap()
            .unwrap();
        let mut data = frame.data().to_vec();
        data[4] = 1;
        can.emit(CanFrame::new_data(0x580 + u16::from(TOOL), &data).unwrap());
    });
    let error = result.unwrap_err();
    assert!(
        error.contains("trajectory accepted") && error.contains("read-back mismatch"),
        "{error}"
    );
    assert_eq!(status.borrow().mode, Mode::Hold);
    let session = state.inner.into_inner().session.unwrap();
    session.tx.close();
    session.task.await.unwrap();
    feedback.abort();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn gr80_park_from_hold_keeps_sending_after_a_pending_usb_write() {
    let can = Arc::new(Network {
        usb_out: Some(UsbOut::default()),
        ..Network::default()
    });
    {
        let mut drives = can.drives.lock().unwrap();
        drives.nmt.fill(127);
        drives.j1_position = SignedQ8_24::from_revolutions(0.005).unwrap().raw();
    }
    let feedback = tokio::spawn(can.clone().feedback());
    let (state, mut status) = parking_workspace(&can, "gr80").await;
    let gains = Gains {
        kp: [1.; AXES],
        kd: [0.; AXES],
        damping: 0.1,
    };
    state
        .change_motion(|r| Command::Activate(Control::Hold, gains, r))
        .await
        .unwrap();
    tokio::time::timeout(
        Duration::from_secs(2),
        status.wait_for(|s| s.mode == Mode::Hold && s.feedback.is_some()),
    )
    .await
    .unwrap()
    .unwrap();

    let (pending, submitted) = oneshot::channel();
    *can.usb_out
        .as_ref()
        .unwrap()
        .delay_target_read
        .lock()
        .unwrap() = Some(pending);
    let limits = serde_json::from_str(r#"{"velocity":0.5,"acceleration":1,"jerk":4}"#).unwrap();
    let gripper = serde_json::from_str(
        r#"{"kind":"gr80","speed":0.3,"acceleration":0.6,"max_torque_permille":120}"#,
    )
    .unwrap();
    let park = state.park(limits, gains, Some(gripper));
    tokio::time::timeout(Duration::from_secs(2), async {
        let (result, ()) = tokio::join!(park, async {
            let complete = submitted.await.unwrap();
            let heartbeats = can.drives.lock().unwrap().host_heartbeats;
            tokio::time::timeout(Duration::from_millis(250), async {
                // A servo tick falls inside this USB transfer. The host must
                // resume sending before the motor's heartbeat watchdog expires.
                tokio::time::sleep(PERIOD * 5).await;
                complete.send(()).unwrap();
                while can.drives.lock().unwrap().host_heartbeats == heartbeats {
                    tokio::time::sleep(PERIOD).await;
                }
            })
            .await
            .expect("the gripper USB transfer blocked the host heartbeat");
        });
        result.unwrap();
    })
    .await
    .expect("a servo tick must not deadlock a pending gripper USB transfer");
    let session = state.inner.into_inner().session.unwrap();
    session.tx.close();
    session.task.await.unwrap();
    feedback.abort();
}

async fn park_gr80_partway(
    can: &Arc<Network>,
    limits: Limits,
    midway_rev: f64,
) -> (
    crate::raw_arm::RawArm,
    watch::Receiver<Status>,
    tokio::task::JoinHandle<()>,
) {
    {
        let mut drives = can.drives.lock().unwrap();
        drives.nmt.fill(127);
        drives.j1_position = SignedQ8_24::from_revolutions(0.08).unwrap().raw();
    }
    let source = tokio::spawn(can.clone().feedback());
    let (state, mut status) = parking_workspace(can, "gr80").await;
    let gains = Gains {
        kp: [1.; AXES],
        kd: [0.; AXES],
        damping: 0.1,
    };
    let gripper = serde_json::from_str(
        r#"{"kind":"gr80","speed":0.3,"acceleration":0.6,"max_torque_permille":120}"#,
    )
    .unwrap();
    state.park(limits, gains, Some(gripper)).await.unwrap();
    // The simulated J1 has travelled partway towards the storage position (zero).
    let midway = SignedQ8_24::from_revolutions(midway_rev).unwrap();
    let midway_q = TAU * midway.to_revolutions();
    can.drives.lock().unwrap().j1_position = midway.raw();
    let timeout = Duration::from_secs(2);
    tokio::time::timeout(
        timeout,
        status.wait_for(|s| {
            s.feedback
                .as_ref()
                .is_some_and(|f| f.moving && (f.q[0] - midway_q).abs() < 1e-8)
        }),
    )
    .await
    .unwrap()
    .unwrap();
    (state, status, source)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn gr80_park_latches_one_axis_feedback_loss_and_holds_until_a_new_move() {
    assert_parking_stops_after_feedback_loss(2).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn gr80_park_stays_stopped_after_prolonged_tool_feedback_loss() {
    assert_parking_stops_after_feedback_loss(TOOL).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn gripper_disable_succeeds_while_the_arm_brake_waits_for_position() {
    let can = Arc::new(Network::default());
    let limits = serde_json::from_str(r#"{"velocity":0.1,"acceleration":1,"jerk":4}"#).unwrap();
    let (state, mut status, source) = park_gr80_partway(&can, limits, 0.04).await;
    let midway_q = status.borrow().feedback.as_ref().unwrap().q[0];
    can.drives.lock().unwrap().pause_tpdo1 = Some(TOOL);
    let reason = tokio::time::timeout(
        Duration::from_secs(2),
        status.wait_for(|s| s.motion_interruption.is_some()),
    )
    .await
    .unwrap()
    .unwrap()
    .motion_interruption
    .clone()
    .unwrap();
    let (arm_requests, tool_requests) = {
        let mut drives = can.drives.lock().unwrap();
        drives.unsupported_product = Some(TOOL);
        assert_eq!(
            drives.mode[usize::from(TOOL)],
            MeowMotorMode::ProfilePosition.command_code()
        );
        (
            drives.requests[0].len(),
            drives.requests[usize::from(TOOL)].len(),
        )
    };
    let error = tokio::time::timeout(
        Duration::from_secs(2),
        state.change_motion(Command::DisableGripper),
    )
    .await
    .unwrap()
    .unwrap_err();
    assert!(error.contains("gripper identity changed"), "{error}");
    {
        let mut drives = can.drives.lock().unwrap();
        assert!(drives.requests[usize::from(TOOL)][tool_requests..]
            .iter()
            .all(|request| matches!(request, Request::Sdo([0x40, 0x18, 0x10, ..]))));
        drives.unsupported_product = None;
    }
    tokio::time::timeout(
        Duration::from_secs(2),
        state.change_motion(Command::DisableGripper),
    )
    .await
    .unwrap()
    .unwrap();
    {
        let mut drives = can.drives.lock().unwrap();
        assert_eq!(drives.mode[usize::from(TOOL)], 0);
        assert_eq!(drives.mode[1..=6], [MeowMotorMode::Mit.command_code(); 6]);
        assert_eq!(drives.requests[0].len(), arm_requests);
        assert!(
            drives.requests[usize::from(TOOL)][tool_requests..].ends_with(&[
                Request::Sdo([0x2f, 1, 0x44, 0, 0, 0, 0, 0]),
                Request::Sdo([0x40, 2, 0x44, 0, 0, 0, 0, 0]),
            ])
        );
        drives.pause_tpdo1 = None;
    }
    assert_holding_away_from_storage(&can, &mut status, midway_q, Some(&reason)).await;
    let session = state.inner.into_inner().session.unwrap();
    session.tx.close();
    session.task.await.unwrap();
    source.abort();
}

async fn assert_parking_stops_after_feedback_loss(node: u8) {
    let can = Arc::new(Network::default());
    let limits = serde_json::from_str(r#"{"velocity":0.1,"acceleration":1,"jerk":4}"#).unwrap();
    let (state, mut status, source) = park_gr80_partway(&can, limits, 0.04).await;
    let midway_q = status.borrow().feedback.as_ref().unwrap().q[0];
    let timeout = Duration::from_secs(2);
    // Isolate the position watchdog: the node still sends heartbeats and TPDO2.
    can.drives.lock().unwrap().pause_tpdo1 = Some(node);
    let interruption = tokio::time::timeout(
        timeout,
        status.wait_for(|s| s.motion_interruption.is_some()),
    )
    .await
    .unwrap()
    .unwrap()
    .motion_interruption
    .clone()
    .unwrap();
    assert!(
        interruption.contains(&format!("0x{node:02X}: TPDO1 position feedback is stale")),
        "{interruption}"
    );
    can.drives.lock().unwrap().pause_tpdo1 = None;

    assert_holding_away_from_storage(&can, &mut status, midway_q, Some(&interruption)).await;
    let goal = status.borrow().feedback.as_ref().unwrap().q.clone();
    state
        .change_motion(|r| Command::Move(goal, limits, r))
        .await
        .unwrap();
    assert!(status.borrow().motion_interruption.is_none());

    let session = state.inner.into_inner().session.unwrap();
    session.tx.close();
    session.task.await.unwrap();
    source.abort();
}

async fn assert_holding_away_from_storage(
    can: &Network,
    status: &mut watch::Receiver<Status>,
    midway_q: f64,
    interruption: Option<&str>,
) {
    let timeout = Duration::from_secs(2);
    tokio::time::timeout(
        timeout,
        status.wait_for(|s| s.mode == Mode::Hold && s.feedback.as_ref().is_some_and(|f| !f.moving)),
    )
    .await
    .unwrap()
    .unwrap();
    let j1_command = || {
        can.drives.lock().unwrap().requests[0]
            .iter()
            .rev()
            .find_map(Request::j1_position_target)
            .unwrap()
    };
    let stopped = j1_command();
    assert_ne!(stopped, encode_j1_position(0.));
    for _ in 0..3 {
        tokio::time::timeout(timeout, status.changed())
            .await
            .unwrap()
            .unwrap();
        let current = status.borrow_and_update();
        let measured = current.feedback.as_ref().unwrap();
        assert!(!measured.moving);
        assert!((measured.q[0] - midway_q).abs() < 1e-8);
        if let Some(reason) = interruption {
            assert!(!measured.at_goal);
            assert_eq!(current.motion_interruption.as_deref(), Some(reason));
        }
        assert_eq!(j1_command(), stopped, "original parking motion resumed");
    }
}

async fn pause_gr80_until_waiting(can: &Network, status: &mut watch::Receiver<Status>) {
    can.drives.lock().unwrap().pause_tpdo1 = Some(TOOL);
    // Synchronize on the servo detecting stale GR80 feedback so callers can
    // act inside the recovery window instead of racing a test-side sleep.
    tokio::time::timeout(
        Duration::from_secs(2),
        status.wait_for(|s| {
            s.feedback.is_none()
                && s.motion_interruption.is_none()
                && s.error
                    .as_deref()
                    .is_some_and(|e| e.contains("0x0F: TPDO1 position feedback is stale"))
        }),
    )
    .await
    .expect("servo never waited for the missing tool feedback")
    .unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn gr80_park_replans_from_measured_joints_after_a_short_tool_feedback_gap() {
    let can = Arc::new(Network::default());
    let limits = serde_json::from_str(r#"{"velocity":0.5,"acceleration":2,"jerk":20}"#).unwrap();
    let (state, mut status, source) = park_gr80_partway(&can, limits, 0.005).await;
    let measured = status.borrow().feedback.as_ref().unwrap().q[0];
    let measured_target = encode_j1_position((measured / TAU) as f32);
    let timeout = Duration::from_secs(3);
    pause_gr80_until_waiting(&can, &mut status).await;
    let resume_index = {
        let mut drives = can.drives.lock().unwrap();
        let previous = drives.requests[0]
            .iter()
            .rev()
            .find_map(Request::j1_position_target)
            .unwrap();
        drives.pause_tpdo1 = None;
        assert!(
            previous.abs_diff(measured_target) > 2,
            "fixture must distinguish the old reference from measured J1"
        );
        drives.requests[0].len()
    };
    // Wait for the original parking endpoint on the wire before simulating arrival.
    let parking_target = encode_j1_position(0.);
    tokio::time::timeout(timeout, async {
        let mut next = resume_index;
        let mut first = true;
        loop {
            {
                let drives = can.drives.lock().unwrap();
                for p in drives.requests[0][next..].iter().filter_map(Request::j1_position_target) {
                    if first {
                        assert!(p.abs_diff(measured_target) <= 2,
                            "first recovered J1 command {p} must start from measured {measured_target}");
                        first = false;
                    }
                    if p == parking_target { return; }
                }
                next = drives.requests[0].len();
            }
            if let Some(reason) = &status.borrow().motion_interruption {
                panic!("replanned parking interrupted before reaching its endpoint: {reason}");
            }
            tokio::time::sleep(PERIOD).await;
        }
    }).await.unwrap_or_else(|_| panic!("parking never resumed to its original endpoint: {}",
        serde_json::to_string(&*status.borrow()).unwrap()));
    can.drives.lock().unwrap().j1_position = 0;
    tokio::time::timeout(
        timeout,
        status.wait_for(|s| {
            s.mode == Mode::Hold
                && s.motion_interruption.is_none()
                && s.error.is_none()
                && s.feedback
                    .as_ref()
                    .is_some_and(|f| f.at_goal && f.q[0] == 0.)
        }),
    )
    .await
    .unwrap()
    .unwrap();
    let session = state.inner.into_inner().session.unwrap();
    session.tx.close();
    session.task.await.unwrap();
    source.abort();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn gr80_park_brakes_after_operator_stop_during_tool_feedback_gap() {
    let can = Arc::new(Network::default());
    let limits = serde_json::from_str(r#"{"velocity":0.1,"acceleration":1,"jerk":4}"#).unwrap();
    let (state, mut status, source) = park_gr80_partway(&can, limits, 0.04).await;
    let midway_q = status.borrow().feedback.as_ref().unwrap().q[0];
    pause_gr80_until_waiting(&can, &mut status).await;
    // The immediate brake plan cannot read the stalled tool. The pending
    // operator stop must still take effect when the encoder starts reporting.
    let error = state
        .change_motion(|r| Command::Stop(limits, r))
        .await
        .unwrap_err();
    assert!(
        error.contains("0x0F: TPDO1 position feedback is stale"),
        "{error}"
    );
    can.drives.lock().unwrap().pause_tpdo1 = None;
    assert_holding_away_from_storage(&can, &mut status, midway_q, None).await;
    let session = state.inner.into_inner().session.unwrap();
    session.tx.close();
    session.task.await.unwrap();
    source.abort();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn gr80_park_brakes_on_a_second_tool_feedback_gap_in_the_same_move() {
    let can = Arc::new(Network::default());
    let limits = serde_json::from_str(r#"{"velocity":0.1,"acceleration":1,"jerk":4}"#).unwrap();
    let (state, mut status, source) = park_gr80_partway(&can, limits, 0.04).await;
    let midway_q = status.borrow().feedback.as_ref().unwrap().q[0];
    pause_gr80_until_waiting(&can, &mut status).await;
    can.drives.lock().unwrap().pause_tpdo1 = None;
    let timeout = Duration::from_secs(2);
    tokio::time::timeout(
        timeout,
        status.wait_for(|s| {
            s.motion_interruption.is_none()
                && s.error.is_none()
                && s.feedback.as_ref().is_some_and(|f| f.moving)
        }),
    )
    .await
    .expect("first GR80 dropout must recover")
    .unwrap();
    can.drives.lock().unwrap().pause_tpdo1 = Some(TOOL);
    // Observe the first failure on this second dropout and restore feedback
    // immediately. A duplicate grace period must fail this assertion.
    let first_error = tokio::time::timeout(
        timeout,
        status.wait_for(|s| s.error.is_some() || s.motion_interruption.is_some()),
    )
    .await
    .unwrap()
    .unwrap();
    let reason = first_error
        .motion_interruption
        .clone()
        .expect("second dropout cannot replan again");
    drop(first_error);
    assert!(
        reason.contains("0x0F: TPDO1 position feedback is stale"),
        "{reason}"
    );
    can.drives.lock().unwrap().pause_tpdo1 = None;
    assert_holding_away_from_storage(&can, &mut status, midway_q, Some(&reason)).await;
    let session = state.inner.into_inner().session.unwrap();
    session.tx.close();
    session.task.await.unwrap();
    source.abort();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn disconnect_with_enabled_drives_stops_heartbeat_and_leaves_motor_modes_untouched() {
    for control in [Control::Hold, Control::Float] {
        let can = Arc::new(Network::default());
        can.drives.lock().unwrap().nmt.fill(127);
        let feedback = tokio::spawn(can.clone().feedback());
        let (_, tx, _status, task) = start_gripper_session(&can, "gp80").await;
        let gains = Gains {
            kp: [0.; AXES],
            kd: [0.; AXES],
            damping: 0.1,
        };
        tx.request(|r| Command::Activate(control, gains, r))
            .await
            .unwrap();
        let (seen, readback) = oneshot::channel();
        can.drives.lock().unwrap().delay_target = Some(seen);
        let motion = serde_json::from_str(r#"{"kind":"gp80","target":"open","speed":0.01,"acceleration":0.05,"max_torque_permille":120}"#).unwrap();
        let gripper = tx.request(|r| Command::MoveGripper(motion, r));
        tokio::time::timeout(Duration::from_secs(2), readback)
            .await
            .unwrap()
            .unwrap();

        tx.close();
        tokio::time::timeout(Duration::from_secs(2), task)
            .await
            .expect("disconnect must finish while the gripper readback is pending")
            .unwrap();
        assert!(gripper.await.unwrap_err().contains("interrupted"));
        let heartbeats = {
            let drives = can.drives.lock().unwrap();
            assert_eq!(&drives.mode[1..=6], &[4; AXES]);
            assert_ne!(drives.mode[usize::from(TOOL)], 0);
            assert!(drives.host_heartbeats > 0);
            drives.host_heartbeats
        };
        tokio::time::sleep(Duration::from_millis(250)).await;
        assert_eq!(can.drives.lock().unwrap().host_heartbeats, heartbeats);
        feedback.abort();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn switching_to_float_tracks_the_hand_guided_position_on_the_bus() {
    let can = Arc::new(Network::default());
    can.drives.lock().unwrap().nmt.fill(127);
    let feedback = tokio::spawn(can.clone().feedback());
    let (installation, tx, mut status, task) = start_gripper_session(&can, "gp80").await;
    let gains = Gains {
        kp: [1.; AXES],
        kd: [0.; AXES],
        damping: 0.1,
    };
    for mode in [Control::Hold, Control::Float] {
        tx.request(|r| Command::Activate(mode, gains, r))
            .await
            .unwrap();
    }

    let moved = SignedQ8_24::from_revolutions(0.005).unwrap();
    can.drives.lock().unwrap().j1_position = moved.raw();
    let expected_q = installation.offset[0] + TAU * moved.to_revolutions();
    tokio::time::timeout(
        Duration::from_secs(2),
        status.wait_for(|s| {
            s.mode == Mode::Float
                && s.feedback
                    .as_ref()
                    .is_some_and(|f| (f.q[0] - expected_q).abs() < 1e-8)
        }),
    )
    .await
    .unwrap()
    .unwrap();
    let expected = hex_motor::meow_motor::CompressedMitTarget {
        position: moved.to_revolutions() as f32,
        ..hex_motor::meow_motor::CompressedMitTarget::ZERO
    }
    .to_le_bytes(&BusConfig::firefly_y6(None).mapping);
    {
        let drives = can.drives.lock().unwrap();
        let commanded = drives.requests[0]
            .iter()
            .rev()
            .find_map(|request| match request {
                Request::HostPdo(0x18a, bytes) => Some(&bytes[6..8]),
                _ => None,
            })
            .unwrap();
        assert_eq!(
            commanded,
            &expected[6..8],
            "J1 MIT position follows the measured hand-guided pose"
        );
    }
    tx.close();
    task.await.unwrap();
    feedback.abort();
}

#[tokio::test]
async fn initial_factory_read_error_reports_the_axis_and_connect_can_be_retried() {
    let can = Arc::new(Network::default());
    {
        let mut drives = can.drives.lock().unwrap();
        drives.nmt.fill(127);
        drives.fail_next_j3_read = true;
    }
    let feedback = tokio::spawn(can.clone().feedback());
    let config = BusConfig::firefly_y6(Some(TOOL));
    let error = initialize_arm(can.clone(), config.clone(), &[])
        .await
        .err()
        .unwrap();
    assert!(
        error.contains("(3,") && error.contains("0x08000020"),
        "{error}"
    );
    let (arm, _) = initialize_arm(can.clone(), config, &[]).await.unwrap();
    assert_eq!(
        arm.cached_factory_calibration(CAL_AXIS)
            .unwrap()
            .valid()
            .unwrap()
            .torque
            .factor,
        1.
    );
    feedback.abort();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn reread_one_axis_then_brake_and_release_during_delayed_gripper_readback() {
    let can = Arc::new(Network::default());
    {
        let mut drives = can.drives.lock().unwrap();
        drives.nmt.fill(127);
        drives.mode[usize::from(CAL_AXIS)] = 0xa1;
        drives.detail[usize::from(TOOL)] = 0x80;
    }
    let feedback_task = tokio::spawn(can.clone().feedback());
    let (installation, tx, mut status, task) = start_gripper_session(&can, "gp80").await;
    assert_eq!(
        status.borrow().factory[2],
        FactoryReading::Valid { factor: 1. }
    );
    {
        let drives = can.drives.lock().unwrap();
        assert_eq!(&drives.calibration_reads[1..=6], &[1; AXES]);
        assert_eq!(drives.calibration_reads[usize::from(TOOL)], 0);
    }
    let gains = Gains {
        kp: [0.; AXES],
        kd: [0.; AXES],
        damping: 0.,
    };
    let limits: Limits =
        serde_json::from_str(r#"{"velocity":0.5,"acceleration":1,"jerk":4}"#).unwrap();

    can.drives.lock().unwrap().fail_next_j3_read = true;
    assert!(matches!(
        tx.request(|r| Command::ReadFactory(CAL_AXIS, r))
            .await
            .unwrap(),
        FactoryReading::Error {
            last_valid: Some(1.),
            ..
        }
    ));
    let mut expected_reads = can.drives.lock().unwrap().calibration_reads;
    expected_reads[usize::from(CAL_AXIS)] += 1;
    assert_eq!(
        tx.request(|r| Command::ReadFactory(CAL_AXIS, r))
            .await
            .unwrap(),
        FactoryReading::Valid { factor: 1. }
    );
    assert_eq!(can.drives.lock().unwrap().calibration_reads, expected_reads);
    tx.request(|r| Command::Activate(Control::Hold, gains, r))
        .await
        .unwrap();

    let mut goal = installation.offset;
    goal[0] += 0.2;
    tx.request(|r| Command::Move(goal.to_vec(), limits, r))
        .await
        .unwrap();
    for release in [false, true] {
        let (seen, readback) = oneshot::channel();
        can.drives.lock().unwrap().delay_target = Some(seen);
        let motion = serde_json::from_str(r#"{"kind":"gp80","target":"open","speed":0.01,"acceleration":0.05,"max_torque_permille":120}"#).unwrap();
        let gripper = tx.request(|r| Command::MoveGripper(motion, r));
        let pending_reply = tokio::time::timeout(Duration::from_secs(2), readback)
            .await
            .unwrap()
            .unwrap();
        let queued_move = tx.request(|r| Command::Move(goal.to_vec(), limits, r));
        if release {
            tx.request(Command::Release).await.unwrap();
        } else {
            tx.request(|r| Command::Stop(limits, r)).await.unwrap();
        }
        // "interrupted" proves priority processing beat the real SDO timeout.
        assert!(gripper.await.unwrap_err().contains("interrupted"));
        assert!(queued_move.await.unwrap_err().contains("superseded"));
        can.emit(pending_reply);
        if release {
            assert_eq!(status.borrow().mode, Mode::Monitor);
            for node in NODES {
                assert_eq!(can.drives.lock().unwrap().mode[usize::from(node)], 0);
            }
        } else {
            // The stationary encoders could never reach the original 0.2 rad goal.
            tokio::time::timeout(
                Duration::from_secs(1),
                status.wait_for(|s| {
                    s.mode == Mode::Hold && s.feedback.as_ref().is_some_and(|f| f.at_goal)
                }),
            )
            .await
            .unwrap()
            .unwrap();
            assert_eq!(&can.drives.lock().unwrap().mode[1..=6], &[4; AXES]);
        }
    }
    // Without telemetry the session remains in recovery until disconnected.
    feedback_task.abort();
    tokio::time::sleep(Duration::from_secs(3)).await;
    assert!(tx
        .request(|r| Command::Activate(Control::Hold, gains, r))
        .await
        .is_err());
    tokio::time::sleep(Duration::from_millis(120)).await;
    assert_eq!(status.borrow().mode, Mode::Recovery);
    tx.close();
    tokio::time::timeout(Duration::from_secs(2), task)
        .await
        .expect("disconnect must finish without telemetry")
        .unwrap();
}
