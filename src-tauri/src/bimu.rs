//! HPM bimu telemetry workspace. Exact live identity + runtime PDO configuration.
//! No firmware, OTP, NVS, motor-control or persistent configuration commands.
use anyhow::{bail, ensure, Context, Result};
use can_transport::{CanBus, CanFilter, CanFrame, CanId, FrameKind};
use hex_motor::canopen::sdo;
use serde::Serialize;
use std::{
    collections::VecDeque,
    ffi::c_void,
    ptr::NonNull,
    sync::{
        atomic::{AtomicU64, Ordering},
        Arc, Mutex,
    },
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
use tokio::{sync::oneshot, task::JoinHandle};
const FRESH: Duration = Duration::from_millis(250);
const TIMEOUT: Option<Duration> = Some(Duration::from_millis(500));
const RAW_MAP: [u32; 13] = [
    0x30020110, 0x30020210, 0x30020310, 0x30030110, 0x30030210, 0x30030310, 0x30050110, 0x30050210,
    0x30050310, 0x30040110, 0x30040220, 0x30040308, 0x30040420,
];
const CHIP_MAP: [u32; 13] = [
    0x30000110, 0x30000210, 0x30000310, 0x30000410, 0x30060110, 0x30060210, 0x30060310, 0x30060410,
    0x30060510, 0x30060610, 0x30080120, 0x30080220, 0x30080508,
];
fn diag_map() -> Vec<u32> {
    (1..=12)
        .map(|s| 0x30070020 | (s << 8))
        .chain((1..=4).map(|s| 0x30080020 | (s << 8)))
        .collect()
}
extern "C" {
    fn bimu_fusion_new(sample_rate_hz: f32) -> *mut c_void;
    fn bimu_fusion_free(p: *mut c_void);
    fn bimu_fusion_reset(p: *mut c_void, q: *const f32);
    fn bimu_fusion_update(p: *mut c_void, g: *const f32, a: *const f32, dt: f32, q: *mut f32);
}
struct Fusion(NonNull<c_void>);
// A context is owned by one Data, whose access is serialized by Mutex.
unsafe impl Send for Fusion {}
impl Fusion {
    fn new(sample_rate_hz: f32) -> Result<Self> {
        Ok(Self(
            NonNull::new(unsafe { bimu_fusion_new(sample_rate_hz) })
                .context("Fusion allocation failed")?,
        ))
    }
    fn reset(&mut self, q: [f32; 4]) {
        unsafe { bimu_fusion_reset(self.0.as_ptr(), q.as_ptr()) }
    }
    fn update(&mut self, g: [f32; 3], a: [f32; 3], dt: f32) -> [f32; 4] {
        let mut q = [0.; 4];
        unsafe { bimu_fusion_update(self.0.as_ptr(), g.as_ptr(), a.as_ptr(), dt, q.as_mut_ptr()) };
        normalize(q)
    }
}
impl Drop for Fusion {
    fn drop(&mut self) {
        unsafe { bimu_fusion_free(self.0.as_ptr()) }
    }
}
fn norm<const N: usize>(v: [f32; N]) -> f32 {
    v.iter().map(|x| x * x).sum::<f32>().sqrt()
}
fn normalize(q: [f32; 4]) -> [f32; 4] {
    let n = norm(q);
    if n.is_finite() && n > 0.0001 {
        q.map(|x| x / n)
    } else {
        [1., 0., 0., 0.]
    }
}
fn multiply(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    let [w, x, y, z] = a;
    let [v, i, j, k] = b;
    normalize([
        w * v - x * i - y * j - z * k,
        w * i + x * v + y * k - z * j,
        w * j - x * k + y * v + z * i,
        w * k + x * j - y * i + z * v,
    ])
}
fn relative(reference: [f32; 4], q: [f32; 4]) -> [f32; 4] {
    multiply(
        [reference[0], -reference[1], -reference[2], -reference[3]],
        q,
    )
}
fn angle(a: [f32; 4], b: [f32; 4]) -> f32 {
    let a = normalize(a);
    let b = normalize(b);
    (2. * a
        .iter()
        .zip(b)
        .map(|(x, y)| x * y)
        .sum::<f32>()
        .abs()
        .min(1.)
        .acos())
    .to_degrees()
}
fn euler(q: [f32; 4]) -> [f32; 3] {
    let [w, x, y, z] = normalize(q);
    [
        (2. * (w * x + y * z))
            .atan2(1. - 2. * (x * x + y * y))
            .to_degrees(),
        (2. * (w * y - z * x)).clamp(-1., 1.).asin().to_degrees(),
        (2. * (w * z + x * y))
            .atan2(1. - 2. * (y * y + z * z))
            .to_degrees(),
    ]
}
fn gravity_pose(a: [f32; 3]) -> [f32; 4] {
    let r = a[1].atan2(a[2]) / 2.;
    let p = (-a[0]).atan2(a[1].hypot(a[2])) / 2.;
    [
        r.cos() * p.cos(),
        r.sin() * p.cos(),
        r.cos() * p.sin(),
        -r.sin() * p.sin(),
    ]
}
#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
pub struct Identity {
    pub vendor: u32,
    pub product: u32,
    pub revision: u32,
    pub serial: u32,
    pub hardware: u32,
}
impl Identity {
    fn check(&self) -> Result<()> {
        ensure!(
            self.vendor == crate::hpm_can_profiles::VENDOR
                && self.product == crate::hpm_can_profiles::BIMU_PRODUCT,
            "Selected node is not HPM bimu"
        );
        ensure!(
            matches!(self.hardware, 0x10000 | 0x10001),
            "Unsupported bimu hardware: {:08X}",
            self.hardware
        );
        Ok(())
    }
}
#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
pub struct StreamSettings {
    odr_hz: u32,
    raw_period_ms: u32,
    chip_period_ms: u32,
}
impl StreamSettings {
    // The sensor ranges determine the payload units. Accept only known pairs.
    fn resolve(config: [u32; 4], requested_ms: u32) -> Result<Self> {
        let odr_hz = match config {
            [2, 6, 2, 6] => 120,
            [2, 9, 2, 9] => 960,
            _ => bail!("Unsupported bimu sensor configuration 0x3100: {config:?}"),
        };
        let raw_period_ms = match requested_ms {
            0 if odr_hz == 120 => 8,
            0 | 2 if odr_hz == 960 => 2,
            2 => bail!("2 ms PDO1 requires 960 Hz firmware. Select Auto, 8, 10 or 20 ms."),
            8 | 10 | 20 => requested_ms,
            _ => bail!("PDO period must be Auto, 2, 8, 10 or 20 ms"),
        };
        Ok(Self {
            odr_hz,
            raw_period_ms,
            chip_period_ms: raw_period_ms.max(8),
        })
    }

    fn fusion_hz(self) -> f32 {
        // Repeated samples are not integrated, even at 125 PDOs/s on the 120 Hz firmware.
        (1000. / self.raw_period_ms as f32).min(self.odr_hz as f32)
    }
}
#[derive(Clone, Copy, Debug, Serialize)]
pub struct Raw {
    pub accel_g: [f32; 3],
    pub gyro_dps: [f32; 3],
    pub mag_ut: [f32; 3],
    pub temperature_c: f32,
    pub counter: u32,
    pub status: u8,
    pub fault: u32,
}
#[derive(Clone, Copy, Debug, Serialize)]
pub struct Chip {
    pub quaternion: Option<[f32; 4]>,
    pub gravity_mg: [f32; 3],
    pub bias_dps: [f32; 3],
    pub counter: u32,
    pub device_age_ms: u32,
    pub status: u8,
}
#[derive(Clone, Copy, Debug, Serialize)]
pub struct Diagnostics {
    pub imu_count: u32,
    pub mag_count: u32,
    pub imu_age_ms: u32,
    pub mag_age_ms: u32,
    pub imu_errors: u32,
    pub mag_errors: u32,
    pub mag_overflows: u32,
    pub uptime_ms: u32,
    pub spi_error: u32,
    pub i2c_error: u32,
    pub uart_dropped: u32,
    pub sensor_status: u32,
    pub sflp_count: u32,
    pub sflp_age_ms: u32,
    pub sflp_errors: u32,
    pub fifo_overflows: u32,
}
fn i16_at(d: &[u8], o: usize) -> f32 {
    i16::from_le_bytes([d[o], d[o + 1]]) as f32
}
fn u32_at(d: &[u8], o: usize) -> u32 {
    u32::from_le_bytes(d[o..o + 4].try_into().unwrap())
}
fn raw(d: &[u8]) -> Result<Raw> {
    ensure!(
        d.len() == 32 && d[29..] == [0, 0, 0],
        "Invalid raw PDO length/padding"
    );
    let status = d[24];
    let fault = u32_at(d, 25);
    ensure!(status & !3 == 0 && fault & !3 == 0, "Unknown raw PDO flags");
    Ok(Raw {
        accel_g: [0, 2, 4].map(|o| i16_at(d, o) / 1000.),
        gyro_dps: [6, 8, 10].map(|o| i16_at(d, o) / 10.),
        mag_ut: [12, 14, 16].map(|o| i16_at(d, o) / 10.),
        temperature_c: i16_at(d, 18) / 100.,
        counter: u32_at(d, 20),
        status,
        fault,
    })
}
fn chip(d: &[u8]) -> Result<Chip> {
    ensure!(
        d.len() == 32 && d[29..] == [0, 0, 0],
        "Invalid SFLP PDO length/padding"
    );
    let status = d[28];
    ensure!(status & !0xc7 == 0, "Unknown SFLP PDO flags");
    let age = u32_at(d, 24);
    let q = [0, 2, 4, 6].map(|o| i16_at(d, o) / 10000.);
    let valid = status & 1 != 0 && age < 250;
    ensure!(
        !valid || (0.98..1.02).contains(&norm(q)),
        "Invalid SFLP quaternion"
    );
    Ok(Chip {
        quaternion: valid.then(|| normalize(q)),
        gravity_mg: [8, 10, 12].map(|o| i16_at(d, o)),
        bias_dps: [14, 16, 18].map(|o| i16_at(d, o) / 10.),
        counter: u32_at(d, 20),
        device_age_ms: age,
        status,
    })
}
fn diagnostics(d: &[u8]) -> Result<Diagnostics> {
    ensure!(d.len() == 64, "Invalid diagnostic PDO length");
    let v: Vec<_> = (0..16).map(|i| u32_at(d, i * 4)).collect();
    Ok(Diagnostics {
        imu_count: v[0],
        mag_count: v[1],
        imu_age_ms: v[2],
        mag_age_ms: v[3],
        imu_errors: v[4],
        mag_errors: v[5],
        mag_overflows: v[6],
        uptime_ms: v[7],
        spi_error: v[8],
        i2c_error: v[9],
        uart_dropped: v[10],
        sensor_status: v[11],
        sflp_count: v[12],
        sflp_age_ms: v[13],
        sflp_errors: v[14],
        fifo_overflows: v[15],
    })
}
#[derive(Clone, Serialize)]
pub struct Pose {
    pub quaternion: [f32; 4],
    pub euler_deg: [f32; 3],
}
impl Pose {
    fn new(q: [f32; 4]) -> Self {
        Self {
            quaternion: q,
            euler_deg: euler(q),
        }
    }
}
#[derive(Clone, Serialize)]
pub struct View {
    pub session_id: u64,
    pub node_id: u8,
    pub identity: Identity,
    pub raw: Option<Raw>,
    pub chip: Option<Chip>,
    pub diagnostics: Option<Diagnostics>,
    pub host_pose: Pose,
    pub chip_pose: Option<Pose>,
    pub host_valid: bool,
    pub chip_valid: bool,
    pub diagnostic_valid: bool,
    pub age_ms: Option<f64>,
    pub chip_age_ms: Option<f64>,
    pub diagnostic_age_ms: Option<f64>,
    pub stream: StreamSettings,
    pub pdo_rate_hz: f64,
    pub sensor_rate_hz: f64,
    pub rate_hz: f64,
    pub chip_rate_hz: f64,
    pub bias_dps: [f32; 3],
    pub aligned: bool,
    pub difference_deg: Option<f32>,
    pub calibrating: bool,
    pub calibration_remaining_ms: u64,
    pub invalid_frames: u64,
    pub duplicate_frames: u64,
    pub reconnect_required: bool,
    pub message: String,
    pub buffered_samples: usize,
}
struct Calibration {
    start: Instant,
    gyro: Vec<[f32; 3]>,
    accel: Vec<f32>,
}
#[derive(Clone)]
struct Row {
    time_ms: u128,
    elapsed_ms: f64,
    raw: Raw,
    host: [f32; 4],
    chip: Option<Chip>,
    chip_pose: Option<[f32; 4]>,
    difference: Option<f32>,
    diag: Option<Diagnostics>,
    bias: [f32; 3],
    host_valid: bool,
    chip_valid: bool,
    diag_valid: bool,
    chip_rx_age: Option<f64>,
    diag_rx_age: Option<f64>,
    aligned: bool,
}
struct Data {
    session_id: u64,
    node: u8,
    identity: Identity,
    started: Instant,
    stream: StreamSettings,
    fusion: Fusion,
    raw: Option<Raw>,
    chip: Option<Chip>,
    chip_q: Option<[f32; 4]>,
    diag: Option<Diagnostics>,
    raw_at: Option<Instant>,
    chip_at: Option<Instant>,
    diag_at: Option<Instant>,
    q: [f32; 4],
    reference: [f32; 4],
    chip_reference: [f32; 4],
    bias: [f32; 3],
    aligned: bool,
    invalid: u64,
    duplicates: u64,
    reconnect: bool,
    message: String,
    calibration: Option<Calibration>,
    raw_times: RateWindow,
    chip_times: RateWindow,
    pdo_times: RateWindow,
    rows: VecDeque<Row>,
}
fn age(at: Option<Instant>, now: Instant) -> Option<f64> {
    at.map(|t| now.saturating_duration_since(t).as_secs_f64() * 1000.)
}
fn recent(at: Option<Instant>, now: Instant, limit: Duration) -> bool {
    at.is_some_and(|t| now.saturating_duration_since(t) < limit)
}
// Two seconds at 500 Hz, with room for jitter. No per-frame vector allocation.
#[derive(Default)]
struct RateWindow(VecDeque<(Instant, u32)>);
impl RateWindow {
    fn record(&mut self, now: Instant, counter: u32) {
        // Do not include a stale interval in the rate after data resumes.
        if self
            .0
            .back()
            .is_some_and(|(t, _)| now.saturating_duration_since(*t) >= FRESH)
        {
            self.0.clear();
        }
        if self.0.len() == 1024 {
            self.0.pop_front();
        }
        self.0.push_back((now, counter));
    }

    // Receive frequency and the device's independent sample counter frequency.
    fn rates(&self, now: Instant) -> (f64, f64) {
        let Some(&(last, counter)) = self.0.back() else {
            return (0., 0.);
        };
        if now.saturating_duration_since(last) >= FRESH {
            return (0., 0.);
        }
        let first = self
            .0
            .partition_point(|(t, _)| now.saturating_duration_since(*t) > Duration::from_secs(2));
        let (start, initial) = self.0[first];
        let dt = last.duration_since(start).as_secs_f64();
        if dt == 0. {
            return (0., 0.);
        }
        (
            (self.0.len() - first - 1) as f64 / dt,
            counter.wrapping_sub(initial) as f64 / dt,
        )
    }
}
impl Data {
    fn new(session_id: u64, node: u8, identity: Identity, stream: StreamSettings) -> Result<Self> {
        Ok(Self {
            session_id,
            node,
            identity,
            started: Instant::now(),
            stream,
            fusion: Fusion::new(stream.fusion_hz())?,
            raw: None,
            chip: None,
            chip_q: None,
            diag: None,
            raw_at: None,
            chip_at: None,
            diag_at: None,
            q: [1., 0., 0., 0.],
            reference: [1., 0., 0., 0.],
            chip_reference: [1., 0., 0., 0.],
            bias: [0.; 3],
            aligned: false,
            invalid: 0,
            duplicates: 0,
            reconnect: false,
            message: "Waiting for PDO1 / PDO2 / PDO3".into(),
            calibration: None,
            raw_times: RateWindow::default(),
            chip_times: RateWindow::default(),
            pdo_times: RateWindow::default(),
            rows: VecDeque::new(),
        })
    }
    fn view(&self, now: Instant) -> View {
        let host_valid = !self.reconnect
            && recent(self.raw_at, now, FRESH)
            && self.raw.is_some_and(|r| r.fault & 1 == 0);
        let chip_valid = !self.reconnect
            && recent(self.chip_at, now, FRESH)
            && self.chip.is_some_and(|c| {
                c.quaternion.is_some()
                    && c.device_age_ms as f64 + age(self.chip_at, now).unwrap_or(f64::INFINITY)
                        < 250.
                    && c.status & 1 != 0
            });
        let h = relative(self.reference, self.q);
        let c = self.chip_q.map(|q| relative(self.chip_reference, q));
        let (rate_hz, sensor_rate_hz) = self.raw_times.rates(now);
        View {
            session_id: self.session_id,
            node_id: self.node,
            identity: self.identity.clone(),
            raw: self.raw,
            chip: self.chip,
            diagnostics: self.diag,
            host_pose: Pose::new(h),
            chip_pose: c.map(Pose::new),
            host_valid,
            chip_valid,
            diagnostic_valid: recent(self.diag_at, now, Duration::from_millis(500))
                && !self.reconnect,
            age_ms: age(self.raw_at, now),
            chip_age_ms: age(self.chip_at, now),
            diagnostic_age_ms: age(self.diag_at, now),
            stream: self.stream,
            pdo_rate_hz: self.pdo_times.rates(now).0,
            sensor_rate_hz,
            rate_hz,
            chip_rate_hz: self.chip_times.rates(now).0,
            bias_dps: self.bias,
            aligned: self.aligned,
            difference_deg: if self.aligned && host_valid && chip_valid {
                c.map(|q| angle(h, q))
            } else {
                None
            },
            calibrating: self.calibration.is_some(),
            calibration_remaining_ms: self
                .calibration
                .as_ref()
                .map(|c| 2000_u64.saturating_sub(now.duration_since(c.start).as_millis() as u64))
                .unwrap_or(0),
            invalid_frames: self.invalid,
            duplicate_frames: self.duplicates,
            reconnect_required: self.reconnect,
            message: self.message.clone(),
            buffered_samples: self.rows.len(),
        }
    }
    fn reset_reference(&mut self, a: [f32; 3]) {
        self.q = gravity_pose(a);
        self.fusion.reset(self.q);
        self.reference = [1., 0., 0., 0.];
        self.chip_reference = [1., 0., 0., 0.];
        self.aligned = false;
        self.calibration = None;
    }
    fn receive(&mut self, f: CanFrame, now: Instant) {
        let id = f.id().raw();
        if ![
            0x180 + self.node as u32,
            0x280 + self.node as u32,
            0x380 + self.node as u32,
        ]
        .contains(&id)
        {
            return;
        }
        if !matches!(f.id(), CanId::Standard(_)) || !matches!(f.kind(), FrameKind::Fd { .. }) {
            self.invalid += 1;
            return;
        }
        let result: Result<()> = (|| {
            match id - (self.node as u32) {
                0x180 => {
                    let r = raw(f.data())?;
                    if r.fault & 1 == 0 {
                        ensure!(
                            (0.05..16.).contains(&norm(r.accel_g)),
                            "Invalid acceleration"
                        );
                    }
                    // Count valid frames even if the device repeats a sensor sample.
                    self.pdo_times.record(now, r.counter);
                    if let Some(old) = self.raw {
                        let delta = r.counter.wrapping_sub(old.counter);
                        if delta == 0 {
                            self.duplicates += 1;
                            return Ok(());
                        }
                        if delta > 1000 {
                            self.reconnect = true;
                            self.aligned = false;
                            self.calibration = None;
                            self.message =
                                "Device restarted; stop and configure the live identity again"
                                    .into();
                            return Ok(());
                        }
                    }
                    if self.reconnect {
                        return Ok(());
                    }
                    let gap = self.raw_at.map(|t| now.saturating_duration_since(t));
                    if self.raw_at.is_none() || gap.is_some_and(|d| d > FRESH) {
                        self.reset_reference(r.accel_g);
                        self.message="Host fusion initialized; still calibration and common zero are local only".into();
                    }
                    let dt = gap
                        .filter(|d| *d <= FRESH)
                        .map(|d| d.as_secs_f32())
                        .unwrap_or_else(|| self.stream.fusion_hz().recip())
                        .clamp(0.0001, 0.1);
                    self.raw = Some(r);
                    self.raw_at = Some(now);
                    self.raw_times.record(now, r.counter);
                    if r.fault & 1 == 0 {
                        let gyro = std::array::from_fn(|i| r.gyro_dps[i] - self.bias[i]);
                        self.q = self.fusion.update(gyro, r.accel_g, dt);
                    }
                    if let Some(c) = self.calibration.as_mut() {
                        if r.fault & 1 == 0 {
                            c.gyro.push(r.gyro_dps);
                            c.accel.push(norm(r.accel_g));
                        }
                        if now.duration_since(c.start) >= Duration::from_secs(2) {
                            let c = self.calibration.take().unwrap();
                            if let Some(b) = calibration_bias(&c.gyro, &c.accel) {
                                self.bias = b;
                                self.reset_reference(r.accel_g);
                                self.message =
                                    "Still calibration complete; use common zero before comparing"
                                        .into()
                            } else {
                                self.message =
                                    "Calibration rejected: motion or too few fresh samples".into()
                            }
                        }
                    }
                    let v = self.view(now);
                    self.rows.push_back(Row {
                        time_ms: SystemTime::now()
                            .duration_since(UNIX_EPOCH)
                            .unwrap_or_default()
                            .as_millis(),
                        elapsed_ms: now.duration_since(self.started).as_secs_f64() * 1000.,
                        raw: r,
                        host: v.host_pose.quaternion,
                        chip: self.chip,
                        chip_pose: if v.chip_valid {
                            v.chip_pose.map(|p| p.quaternion)
                        } else {
                            None
                        },
                        difference: v.difference_deg,
                        diag: if v.diagnostic_valid { self.diag } else { None },
                        bias: self.bias,
                        host_valid: v.host_valid,
                        chip_valid: v.chip_valid,
                        diag_valid: v.diagnostic_valid,
                        chip_rx_age: v.chip_age_ms,
                        diag_rx_age: v.diagnostic_age_ms,
                        aligned: v.aligned,
                    });
                    // 60 s at 500 Hz plus scheduling margin.
                    while self.rows.len() > 32_000
                        || self.rows.front().is_some_and(|r| {
                            now.duration_since(self.started).as_secs_f64() * 1000. - r.elapsed_ms
                                > 60_000.
                        })
                    {
                        self.rows.pop_front();
                    }
                }
                0x280 => {
                    let c = chip(f.data())?;
                    if self.chip.is_some_and(|old| old.counter == c.counter) {
                        self.duplicates += 1;
                        return Ok(());
                    }
                    if let Some(q) = c.quaternion {
                        self.chip_q = Some(q);
                    }
                    self.chip = Some(c);
                    self.chip_at = Some(now);
                    self.chip_times.record(now, c.counter);
                }
                0x380 => {
                    self.diag = Some(diagnostics(f.data())?);
                    self.diag_at = Some(now);
                }
                _ => {}
            }
            Ok(())
        })();
        if let Err(e) = result {
            self.invalid += 1;
            self.message = e.to_string();
        }
    }
    fn calibrate(&mut self) -> Result<()> {
        ensure!(self.view(Instant::now()).host_valid, "No fresh IMU data");
        self.calibration = Some(Calibration {
            start: Instant::now(),
            gyro: Vec::new(),
            accel: Vec::new(),
        });
        self.message = "Keep still for two seconds".into();
        Ok(())
    }
    fn zero(&mut self) -> Result<()> {
        let v = self.view(Instant::now());
        ensure!(
            v.host_valid && v.chip_valid,
            "Both poses must be fresh before common zero"
        );
        self.reference = self.q;
        self.chip_reference = self.chip.unwrap().quaternion.unwrap();
        self.aligned = true;
        self.message = "Both poses zeroed; yaw remains relative".into();
        Ok(())
    }
    fn snapshot(&self) -> CsvSnapshot {
        CsvSnapshot {
            node: self.node,
            identity: self.identity.clone(),
            rows: self.rows.clone(),
        }
    }
}

struct CsvSnapshot {
    node: u8,
    identity: Identity,
    rows: VecDeque<Row>,
}
impl CsvSnapshot {
    fn csv(&self) -> Result<String> {
        ensure!(!self.rows.is_empty(), "No samples to export");
        let mut out=String::from("unix_ms,elapsed_ms,counter,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,mx_uT,my_uT,mz_uT,temp_C,status,fault,host_qw,host_qx,host_qy,host_qz,host_roll,host_pitch,host_yaw,host_bias_x,host_bias_y,host_bias_z,chip_counter,chip_age_ms,chip_status,chip_qw,chip_qx,chip_qy,chip_qz,chip_roll,chip_pitch,chip_yaw,gravity_x_mg,gravity_y_mg,gravity_z_mg,chip_bias_x,chip_bias_y,chip_bias_z,difference_deg,imu_count,mag_count,imu_age_ms,mag_age_ms,imu_errors,mag_errors,mag_overflows,uptime_ms,spi_error,i2c_error,uart_dropped,sensor_status,sflp_count,sflp_age_ms,sflp_errors,fifo_overflows,host_valid,chip_valid,diagnostic_valid,chip_rx_age_ms,diagnostic_rx_age_ms,aligned,chip_raw_qw,chip_raw_qx,chip_raw_qy,chip_raw_qz,node_id,serial,hardware,firmware_revision\n");
        for r in &self.rows {
            let mut v = vec![
                r.time_ms.to_string(),
                r.elapsed_ms.to_string(),
                r.raw.counter.to_string(),
            ];
            v.extend(
                r.raw
                    .accel_g
                    .into_iter()
                    .chain(r.raw.gyro_dps)
                    .chain(r.raw.mag_ut)
                    .map(|x| x.to_string()),
            );
            v.extend([
                r.raw.temperature_c.to_string(),
                r.raw.status.to_string(),
                r.raw.fault.to_string(),
            ]);
            v.extend(
                r.host
                    .into_iter()
                    .chain(euler(r.host))
                    .chain(r.bias)
                    .map(|x| x.to_string()),
            );
            if let Some(c) = r.chip {
                v.extend([
                    c.counter.to_string(),
                    c.device_age_ms.to_string(),
                    c.status.to_string(),
                ]);
                if let Some(q) = r.chip_pose {
                    v.extend(q.into_iter().chain(euler(q)).map(|x| x.to_string()))
                } else {
                    v.extend(vec![String::new(); 7])
                }
                v.extend(
                    c.gravity_mg
                        .into_iter()
                        .chain(c.bias_dps)
                        .map(|x| x.to_string()),
                );
            } else {
                v.extend(vec![String::new(); 16])
            }
            v.push(r.difference.map(|x| x.to_string()).unwrap_or_default());
            if let Some(d) = r.diag {
                v.extend(
                    [
                        d.imu_count,
                        d.mag_count,
                        d.imu_age_ms,
                        d.mag_age_ms,
                        d.imu_errors,
                        d.mag_errors,
                        d.mag_overflows,
                        d.uptime_ms,
                        d.spi_error,
                        d.i2c_error,
                        d.uart_dropped,
                        d.sensor_status,
                        d.sflp_count,
                        d.sflp_age_ms,
                        d.sflp_errors,
                        d.fifo_overflows,
                    ]
                    .map(|x| x.to_string()),
                )
            } else {
                v.extend(vec![String::new(); 16])
            }
            v.extend([r.host_valid, r.chip_valid, r.diag_valid].map(|v| (v as u8).to_string()));
            v.extend(
                [r.chip_rx_age, r.diag_rx_age]
                    .map(|v| v.map(|x| x.to_string()).unwrap_or_default()),
            );
            v.push((r.aligned as u8).to_string());
            if let Some(q) = r.chip.and_then(|c| c.quaternion) {
                v.extend(q.map(|x| x.to_string()));
            } else {
                v.extend(vec![String::new(); 4]);
            }
            v.extend(
                [
                    self.node as u32,
                    self.identity.serial,
                    self.identity.hardware,
                    self.identity.revision,
                ]
                .map(|x| x.to_string()),
            );
            out.push_str(&v.join(","));
            out.push('\n');
        }
        Ok(out)
    }
}
fn calibration_bias(gyro: &[[f32; 3]], accel: &[f32]) -> Option<[f32; 3]> {
    if gyro.len() < 60 || gyro.len() != accel.len() {
        return None;
    }
    let n = gyro.len() as f32;
    let b = std::array::from_fn(|i| gyro.iter().map(|g| g[i]).sum::<f32>() / n);
    let a = accel.iter().sum::<f32>() / n;
    if !(0.8..1.2).contains(&a)
        || norm(b) > 3.
        || accel.iter().map(|v| (v - a).powi(2)).sum::<f32>() / n > 0.03_f32.powi(2)
        || (0..3)
            .any(|i| gyro.iter().map(|g| (g[i] - b[i]).powi(2)).sum::<f32>() / n > 0.3_f32.powi(2))
    {
        None
    } else {
        Some(b)
    }
}
async fn identity(bus: &dyn CanBus, n: u8) -> Result<Identity> {
    let mut v = [0; 4];
    for s in 1..=4 {
        v[s - 1] = sdo::upload_u32(bus, n, 0x1018, s as u8, TIMEOUT).await?
    }
    ensure!(
        v[0] == crate::hpm_can_profiles::VENDOR && v[1] == crate::hpm_can_profiles::BIMU_PRODUCT,
        "Selected node is not HPM bimu"
    );
    let i = Identity {
        vendor: v[0],
        product: v[1],
        revision: v[2],
        serial: v[3],
        hardware: sdo::upload_u32(bus, n, 0x2102, 0, TIMEOUT).await?,
    };
    i.check()?;
    Ok(i)
}
async fn read(bus: &dyn CanBus, n: u8, i: u16, s: u8) -> Result<u32> {
    let bytes = sdo::upload(bus, n, i, s, TIMEOUT).await?;
    ensure!(
        matches!(bytes.len(), 1 | 2 | 4),
        "Invalid numeric SDO width at {i:04X}:{s}"
    );
    let mut value = [0; 4];
    value[..bytes.len()].copy_from_slice(&bytes);
    Ok(u32::from_le_bytes(value))
}
async fn write(bus: &dyn CanBus, n: u8, i: u16, s: u8, v: u32, len: usize) -> Result<()> {
    sdo::download(bus, n, i, s, &v.to_le_bytes()[..len], TIMEOUT).await?;
    Ok(())
}
async fn nmt(bus: &dyn CanBus, n: u8, command: u8) -> Result<()> {
    bus.send(CanFrame::new_data(0_u16, &[command, n])?).await?;
    Ok(())
}
#[derive(Clone)]
struct PdoConfig {
    comm: [u32; 4],
    count: u32,
    map: [u32; 24],
}
async fn saved(bus: &dyn CanBus, n: u8, p: u16) -> Result<PdoConfig> {
    let mut comm = [0; 4];
    for (i, s) in [1, 2, 3, 5].iter().enumerate() {
        comm[i] = read(bus, n, 0x1800 + p, *s).await?
    }
    let count = read(bus, n, 0x1a00 + p, 0).await?;
    let mut map = [0; 24];
    for s in 1..=24 {
        map[s - 1] = read(bus, n, 0x1a00 + p, s as u8).await?
    }
    Ok(PdoConfig { comm, count, map })
}
async fn configure(bus: &dyn CanBus, n: u8, p: u16, map: &[u32], period: u32) -> Result<()> {
    let cob = (0x180 + 0x100 * p + n as u16) as u32;
    write(bus, n, 0x1800 + p, 1, cob | 0x80000000, 4).await?;
    write(bus, n, 0x1a00 + p, 0, 0, 1).await?;
    for (s, v) in map.iter().enumerate() {
        write(bus, n, 0x1a00 + p, s as u8 + 1, *v, 4).await?
    }
    write(bus, n, 0x1a00 + p, 0, map.len() as u32, 1).await?;
    write(bus, n, 0x1800 + p, 2, 255, 1).await?;
    write(bus, n, 0x1800 + p, 3, 0, 2).await?;
    write(bus, n, 0x1800 + p, 5, period, 2).await?;
    write(bus, n, 0x1800 + p, 1, cob, 4).await?;
    ensure!(
        read(bus, n, 0x1a00 + p, 0).await? == map.len() as u32
            && read(bus, n, 0x1800 + p, 1).await? == cob
            && read(bus, n, 0x1800 + p, 5).await? == period,
        "PDO readback failed"
    );
    for (s, v) in map.iter().enumerate() {
        ensure!(
            read(bus, n, 0x1a00 + p, s as u8 + 1).await? == *v,
            "PDO mapping readback failed"
        )
    }
    Ok(())
}
async fn restore(bus: &dyn CanBus, n: u8, configs: &[PdoConfig]) -> Result<()> {
    for (p, c) in configs.iter().enumerate() {
        let p = p as u16;
        write(bus, n, 0x1800 + p, 1, c.comm[0] | 0x80000000, 4).await?;
        write(bus, n, 0x1a00 + p, 0, 0, 1).await?;
        for (s, v) in c.map.iter().enumerate() {
            write(bus, n, 0x1a00 + p, s as u8 + 1, *v, 4).await?
        }
        write(bus, n, 0x1a00 + p, 0, c.count, 1).await?;
        for (s, v, len) in [(2, c.comm[1], 1), (3, c.comm[2], 2), (5, c.comm[3], 2)] {
            write(bus, n, 0x1800 + p, s, v, len).await?
        }
        write(bus, n, 0x1800 + p, 1, c.comm[0], 4).await?;
    }
    Ok(())
}
static NEXT: AtomicU64 = AtomicU64::new(1);
pub struct Session {
    pub id: u64,
    data: Arc<Mutex<Data>>,
    stop: oneshot::Sender<()>,
    task: JoinHandle<()>,
}
impl Session {
    pub async fn start(bus: Arc<dyn CanBus>, node: u8, serial: u32, period: u32) -> Result<Self> {
        ensure!(
            (1..=127).contains(&node) && !matches!(node, 100 | 101),
            "Node-ID 100/101 or out of range"
        );
        ensure!(
            bus.capabilities().fd && bus.capabilities().max_dlen >= 64,
            "A CAN-FD adapter supporting 64-byte frames is required"
        );
        let expected = identity(&*bus, node).await?;
        ensure!(
            expected.serial == serial,
            "Live identity changed; select the device again"
        );
        let mut config = [0; 4];
        for (i, value) in config.iter_mut().enumerate() {
            *value = read(&*bus, node, 0x3100, i as u8 + 1).await?;
        }
        let stream = StreamSettings::resolve(config, period)?;
        read(&*bus, node, 0x3008, 5).await?;
        let mut configs = Vec::new();
        for p in 0..3 {
            configs.push(saved(&*bus, node, p).await?)
        }
        ensure!(
            identity(&*bus, node).await? == expected,
            "Identity changed before configuration"
        );
        let id = NEXT.fetch_add(1, Ordering::Relaxed);
        let data = Arc::new(Mutex::new(Data::new(id, node, expected.clone(), stream)?));
        let mut rx = bus
            .subscribe(CanFilter::standard(node as u16, 0x7f))
            .await?;
        nmt(&*bus, node, 0x80).await?;
        let result: Result<()> = async {
            configure(&*bus, node, 0, &RAW_MAP, stream.raw_period_ms).await?;
            configure(&*bus, node, 1, &CHIP_MAP, stream.chip_period_ms).await?;
            configure(&*bus, node, 2, &diag_map(), 100).await?;
            ensure!(
                identity(&*bus, node).await? == expected,
                "Identity changed during configuration"
            );
            for i in 0..4096 {
                if rx.try_recv()?.is_none() {
                    break;
                }
                ensure!(i < 4095, "RX backlog did not drain before acquisition");
            }
            nmt(&*bus, node, 1).await?;
            Ok(())
        }
        .await;
        if let Err(error) = result {
            if identity(&*bus, node).await.ok().as_ref() == Some(&expected) {
                if let Err(e) = async {
                    nmt(&*bus, node, 0x80).await?;
                    restore(&*bus, node, &configs).await
                }
                .await
                {
                    bail!("{error}; restoration failed: {e}; reset the node")
                }
            }
            return Err(error.context("PDO setup stopped; node remains PRE-OPERATIONAL"));
        }
        let (stop, mut stop_rx) = oneshot::channel();
        let target = data.clone();
        let task = tokio::spawn(async move {
            loop {
                tokio::select! {_=&mut stop_rx=>break,f=rx.recv()=>match f{Ok(f)=>target.lock().unwrap().receive(f,Instant::now()),Err(e)=>{target.lock().unwrap().message=format!("CAN receive stopped: {e}");break}}}
            }
        });
        Ok(Self {
            id,
            data,
            stop,
            task,
        })
    }
    pub fn view(&self) -> View {
        self.data.lock().unwrap().view(Instant::now())
    }
    pub fn calibrate(&self) -> Result<()> {
        self.data.lock().unwrap().calibrate()
    }
    pub fn zero(&self) -> Result<()> {
        self.data.lock().unwrap().zero()
    }
    pub fn csv(&self) -> Result<String> {
        let snapshot = self.data.lock().unwrap().snapshot();
        snapshot.csv()
    }
    pub async fn stop(self) {
        let _ = self.stop.send(());
        let _ = self.task.await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn test_identity() -> Identity {
        Identity {
            vendor: crate::hpm_can_profiles::VENDOR,
            product: crate::hpm_can_profiles::BIMU_PRODUCT,
            revision: 0,
            serial: 0x13a9cdfe,
            hardware: 0x10001,
        }
    }
    fn test_data(config: [u32; 4]) -> Data {
        Data::new(
            1,
            31,
            test_identity(),
            StreamSettings::resolve(config, 0).unwrap(),
        )
        .unwrap()
    }
    fn payload(hex: &str) -> Vec<u8> {
        (0..hex.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
            .collect()
    }
    fn raw_frame(counter: u32) -> CanFrame {
        let mut d = payload("aaff8500cf03feff0000ffffdc0182fdd2ff590b501800000300000000000000");
        d[20..24].copy_from_slice(&counter.to_le_bytes());
        CanFrame::new_fd(0x19fu16, &d, true).unwrap()
    }
    fn chip_frame(counter: u32) -> CanFrame {
        let mut d = payload("e726b502960177feaaff8700da03ffff0000ffff5b1800000000000087000000");
        d[20..24].copy_from_slice(&counter.to_le_bytes());
        CanFrame::new_fd(0x29fu16, &d, true).unwrap()
    }
    #[test]
    fn real_codecs_preserve_units_and_reject_bad_payloads() {
        let r = raw(raw_frame(6230).data()).unwrap();
        assert!((r.accel_g[0] + 0.086).abs() < 0.0001);
        assert_eq!(r.gyro_dps, [-0.2, 0., -0.1]);
        assert!((r.mag_ut[0] - 47.6).abs() < 0.001);
        assert_eq!(r.counter, 6230);
        assert_eq!(r.fault, 0);
        let c = chip(chip_frame(123).data()).unwrap();
        assert!((norm(c.quaternion.unwrap()) - 1.).abs() < 0.0001);
        assert_eq!(c.counter, 123);
        assert_eq!(c.status, 0x87);
        assert!(raw(&[0; 26]).is_err());
        let mut d = raw_frame(1).data().to_vec();
        d[29] = 1;
        assert!(raw(&d).is_err());
        d[29] = 0;
        d[24] = 0xff;
        assert!(raw(&d).is_err());
        let mut d = chip_frame(1).data().to_vec();
        d[..8].fill(0);
        assert!(chip(&d).is_err());
    }
    #[test]
    fn diagnostic_mapping_is_16_objects_and_exactly_64_bytes() {
        let m = diag_map();
        assert_eq!(m.len(), 16);
        assert_eq!(m.iter().map(|x| x & 0xff).sum::<u32>(), 512);
        assert_eq!(m[0], 0x30070120);
        assert_eq!(m[15], 0x30080420);
        let d = diagnostics(&(0u32..16).flat_map(u32::to_le_bytes).collect::<Vec<_>>()).unwrap();
        assert_eq!(d.imu_errors, 4);
        assert_eq!(d.spi_error, 8);
        assert_eq!(d.fifo_overflows, 15);
        assert!(diagnostics(&[0; 63]).is_err());
    }
    #[test]
    fn replay_real_pcb11_frames_into_both_fusions() {
        let frames: serde_json::Value =
            serde_json::from_str(include_str!("../test-data/bimu-pcb11-frames.json")).unwrap();
        let mut data = test_data([2, 6, 2, 6]);
        let start = data.started;
        let mut snapshots = Vec::new();
        for f in frames.as_array().unwrap() {
            let now = start + Duration::from_secs_f64(f["dt_ms"].as_f64().unwrap() / 1000.);
            data.receive(
                CanFrame::new_fd(
                    f["id"].as_u64().unwrap() as u16,
                    &payload(f["data"].as_str().unwrap()),
                    true,
                )
                .unwrap(),
                now,
            );
            snapshots.push(data.view(now));
        }
        if let Ok(path) = std::env::var("BIMU_REPLAY_OUTPUT") {
            std::fs::write(path, serde_json::to_vec(&snapshots).unwrap()).unwrap();
        }
        let v = data.view(data.raw_at.unwrap());
        assert_eq!(v.invalid_frames, 0);
        assert!(v.host_valid && v.chip_valid);
        assert!(v.rate_hz > 100. && v.rate_hz < 130.);
        assert!((norm(v.host_pose.quaternion) - 1.).abs() < 0.0001);
        assert!(v.difference_deg.is_none());
        assert!(data.rows.len() > 40);
    }
    #[test]
    fn duplicates_do_not_keep_fresh_and_restart_requires_reconnect() {
        let mut d = test_data([2, 6, 2, 6]);
        let t = d.started;
        d.receive(raw_frame(123), t);
        d.receive(chip_frame(123), t);
        d.receive(raw_frame(123), t + Duration::from_millis(200));
        assert_eq!(d.rows.len(), 1);
        assert_eq!(d.duplicates, 1);
        assert!(!d.view(t + Duration::from_millis(300)).host_valid);
        assert!(d.zero().is_ok());
        d.receive(raw_frame(0), t + Duration::from_millis(301));
        assert!(d.view(t + Duration::from_millis(301)).reconnect_required);
        assert!(d.zero().is_err());
    }
    #[test]
    fn wrapping_counter_is_not_a_restart_and_invalid_accel_does_not_refresh() {
        let mut d = test_data([2, 6, 2, 6]);
        let t = d.started;
        d.receive(raw_frame(u32::MAX), t);
        d.receive(raw_frame(0), t + Duration::from_millis(8));
        assert!(!d.reconnect);
        let mut p = raw_frame(1).data().to_vec();
        p[..6].fill(0);
        d.receive(
            CanFrame::new_fd(0x19fu16, &p, true).unwrap(),
            t + Duration::from_millis(200),
        );
        assert_eq!(d.raw.unwrap().counter, 0);
        assert_eq!(d.invalid, 1);
        assert!(!d.view(t + Duration::from_millis(300)).host_valid);
    }
    #[test]
    fn stale_chip_never_produces_a_comparison_and_zero_needs_both() {
        let mut d = test_data([2, 6, 2, 6]);
        let t = d.started;
        d.receive(raw_frame(1), t);
        assert!(d.zero().is_err());
        d.receive(chip_frame(1), t);
        d.zero().unwrap();
        let v = d.view(t);
        assert!(v.difference_deg.unwrap() < 0.1);
        assert!(d
            .view(t + Duration::from_millis(251))
            .difference_deg
            .is_none());
        assert!(angle([1., 0., 0., 0.], [-1., 0., 0., 0.]) < 0.001);
        let last_pose = d.view(t).chip_pose.unwrap().quaternion;
        let mut invalid = chip_frame(2).data().to_vec();
        invalid[28] = 0;
        d.receive(
            CanFrame::new_fd(0x29fu16, &invalid, true).unwrap(),
            t + Duration::from_millis(8),
        );
        let view = d.view(t + Duration::from_millis(8));
        assert!(!view.chip_valid);
        assert_eq!(view.chip_pose.unwrap().quaternion, last_pose);
    }
    #[test]
    fn calibration_rejects_motion_and_csv_has_consistent_columns_and_validity() {
        let bias = calibration_bias(&vec![[0.1, -0.2, 0.3]; 100], &vec![1.; 100]).unwrap();
        for (got, expected) in bias.into_iter().zip([0.1, -0.2, 0.3]) {
            assert!((got - expected).abs() < 1e-5);
        }
        assert!(calibration_bias(&vec![[4., 0., 0.]; 100], &vec![1.; 100]).is_none());
        assert!(calibration_bias(&vec![[0.; 3]; 30], &vec![1.; 30]).is_none());
        let moving: Vec<_> = (0..100)
            .map(|i| [if i % 2 == 0 { 1. } else { -1. }, 0., 0.])
            .collect();
        assert!(calibration_bias(&moving, &vec![1.; 100]).is_none());
        let mut d = test_data([2, 6, 2, 6]);
        let t = d.started;
        d.receive(raw_frame(1), t);
        d.receive(chip_frame(1), t);
        d.receive(CanFrame::new_fd(0x39fu16, &[0; 64], true).unwrap(), t);
        d.receive(raw_frame(2), t + Duration::from_millis(8));
        let csv = d.snapshot().csv().unwrap();
        let rows: Vec<_> = csv.lines().collect();
        assert_eq!(rows.len(), 3);
        let width = rows[0].split(',').count();
        assert_eq!(width, 72);
        assert!(rows.iter().all(|r| r.split(',').count() == width));
        assert!(rows[0].contains("chip_raw_qw"));
    }
    #[test]
    fn full_rate_buffer_is_bounded_to_60_seconds() {
        let mut d = test_data([2, 6, 2, 6]);
        let t = d.started;
        for i in 0..8000 {
            d.receive(raw_frame(i), t + Duration::from_millis(i as u64 * 8));
        }
        assert!(d.rows.len() <= 7501);
        assert_eq!(d.rows.back().unwrap().raw.counter, 7999);
    }
    #[test]
    fn high_rate_stream_separates_sensor_pdo_and_sflp_and_exports_a_minute() {
        let mut data = test_data([2, 9, 2, 9]);
        let t = data.started;
        for i in 0..=31_000u32 {
            let now = t + Duration::from_millis(i as u64 * 2);
            if i % 4 == 0 {
                data.receive(chip_frame(i * 120 / 500), now);
            }
            if i % 50 == 0 {
                data.receive(CanFrame::new_fd(0x39fu16, &[0; 64], true).unwrap(), now);
            }
            // 960 Hz sensor sampled asynchronously at 500 Hz, including u32 rollover.
            let counter = (u32::MAX - 59_000).wrapping_add(i * 960 / 500);
            data.receive(raw_frame(counter), now);
        }
        let v = data.view(t + Duration::from_secs(62));
        assert!(v.host_valid && v.chip_valid && v.diagnostic_valid);
        assert!(!v.reconnect_required);
        assert_eq!(v.invalid_frames, 0);
        assert_eq!(v.sensor_rate_hz, 960.);
        assert_eq!(v.pdo_rate_hz, 500.);
        assert_eq!(v.rate_hz, 500.);
        assert!((v.chip_rate_hz - 120.).abs() < 1.);
        assert!((norm(v.host_pose.quaternion) - 1.).abs() < 1e-5);
        assert_eq!(v.buffered_samples, 30_001);
        assert_eq!(data.rows.front().unwrap().elapsed_ms, 2000.);
        let csv = data.snapshot().csv().unwrap();
        assert_eq!(csv.lines().count(), 30_002);
        let stale = data.view(t + Duration::from_secs(63));
        assert_eq!(
            (stale.sensor_rate_hz, stale.pdo_rate_hz, stale.rate_hz),
            (0., 0., 0.)
        );
    }

    #[test]
    fn repeated_raw_samples_count_toward_bus_rate_only() {
        let mut data = test_data([2, 6, 2, 6]);
        let t = data.started;
        for i in 0..=250u32 {
            data.receive(
                raw_frame(i * 120 / 125),
                t + Duration::from_millis(i as u64 * 8),
            );
        }
        let v = data.view(t + Duration::from_secs(2));
        assert_eq!(v.pdo_rate_hz, 125.);
        assert_eq!(v.sensor_rate_hz, 120.);
        assert_eq!(v.rate_hz, 120.);
        assert_eq!(v.duplicate_frames, 10);
        assert_eq!(v.buffered_samples, 241);
        data.receive(raw_frame(360), t + Duration::from_secs(3));
        data.receive(raw_frame(361), t + Duration::from_millis(3008));
        let resumed = data.view(t + Duration::from_millis(3008));
        assert_eq!(resumed.pdo_rate_hz, 125.);
        assert_eq!(resumed.rate_hz, 125.);
    }

    // An expedited-SDO device fixture exercises actual canopen-sdo requests,
    // numeric widths, all 24 mapping slots and PRE-OP rollback, without a bus.
    use async_trait::async_trait;
    use can_transport::{CanCapabilities, CanIoError, CanRx};
    use std::collections::BTreeMap;
    use tokio::sync::mpsc::{unbounded_channel, UnboundedReceiver, UnboundedSender};
    struct Fixture {
        objects: BTreeMap<(u16, u8), Vec<u8>>,
        subscribers: Vec<(CanFilter, UnboundedSender<CanFrame>)>,
        sent: Vec<CanFrame>,
        fail_once: bool,
    }
    struct Bus(Mutex<Fixture>);
    impl Bus {
        fn new() -> Self {
            let mut o = BTreeMap::new();
            let i = test_identity();
            for (s, v) in [i.vendor, i.product, i.revision, i.serial]
                .into_iter()
                .enumerate()
            {
                o.insert((0x1018, s as u8 + 1), v.to_le_bytes().to_vec());
            }
            o.insert((0x2102, 0), i.hardware.to_le_bytes().to_vec());
            for (s, v) in [2u8, 6, 2, 6].into_iter().enumerate() {
                o.insert((0x3100, s as u8 + 1), vec![v]);
            }
            o.insert((0x3008, 5), vec![7]);
            for p in 0..3 {
                o.insert(
                    (0x1800 + p, 1),
                    (0x180u32 + 0x100 * p as u32 + 31).to_le_bytes().to_vec(),
                );
                o.insert((0x1800 + p, 2), vec![255]);
                o.insert((0x1800 + p, 3), vec![0; 2]);
                o.insert((0x1800 + p, 5), vec![8, 0]);
                o.insert((0x1a00 + p, 0), vec![0]);
                for sub in 1..=24 {
                    o.insert((0x1a00 + p, sub), vec![0; 4]);
                }
            }
            Self(Mutex::new(Fixture {
                objects: o,
                subscribers: Vec::new(),
                sent: Vec::new(),
                fail_once: false,
            }))
        }
    }
    struct Rx(UnboundedReceiver<CanFrame>);
    #[async_trait]
    impl CanRx for Rx {
        async fn recv(&mut self) -> std::result::Result<CanFrame, CanIoError> {
            self.0.recv().await.ok_or(CanIoError::Disconnected)
        }
        fn try_recv(&mut self) -> std::result::Result<Option<CanFrame>, CanIoError> {
            match self.0.try_recv() {
                Ok(f) => Ok(Some(f)),
                Err(tokio::sync::mpsc::error::TryRecvError::Empty) => Ok(None),
                Err(_) => Err(CanIoError::Disconnected),
            }
        }
    }
    #[async_trait]
    impl CanBus for Bus {
        fn capabilities(&self) -> CanCapabilities {
            CanCapabilities {
                fd: true,
                max_dlen: 64,
            }
        }
        async fn subscribe(&self, f: CanFilter) -> std::result::Result<Box<dyn CanRx>, CanIoError> {
            let (tx, rx) = unbounded_channel();
            self.0.lock().unwrap().subscribers.push((f, tx));
            Ok(Box::new(Rx(rx)))
        }
        async fn send(&self, f: CanFrame) -> std::result::Result<(), CanIoError> {
            let mut s = self.0.lock().unwrap();
            s.sent.push(f);
            if f.id().raw() == 0 {
                return Ok(());
            }
            assert_eq!(f.id().raw(), 0x61f);
            assert_eq!(f.kind(), FrameKind::Data);
            let d = f.data();
            let key = (u16::from_le_bytes([d[1], d[2]]), d[3]);
            let mut r = [0u8; 8];
            r[1..4].copy_from_slice(&d[1..4]);
            if d[0] == 0x40 {
                let value = s.objects.get(&key).unwrap();
                r[0] = 0x43 | ((4 - value.len()) as u8) << 2;
                r[4..4 + value.len()].copy_from_slice(value);
            } else {
                let len = 4 - ((d[0] >> 2) & 3) as usize;
                if s.fail_once && key == (0x1a01, 1) {
                    s.fail_once = false;
                    r[0] = 0x80;
                    r[4..].copy_from_slice(&0x08000000u32.to_le_bytes());
                } else {
                    s.objects.insert(key, d[4..4 + len].to_vec());
                    r[0] = 0x60;
                }
            }
            let r = CanFrame::new_data(0x59fu16, &r).unwrap();
            s.subscribers.retain(|(_, tx)| !tx.is_closed());
            for (f, tx) in &s.subscribers {
                if f.matches(&r) {
                    tx.send(r).unwrap();
                }
            }
            Ok(())
        }
    }
    #[tokio::test]
    async fn auto_and_manual_periods_configure_raw_and_chip_independently() {
        for (odr, requested, raw, chip, fusion) in [
            (6, 0, 8, 8, 120.),
            (9, 0, 2, 8, 500.),
            (9, 2, 2, 8, 500.),
            (9, 8, 8, 8, 125.),
            (6, 10, 10, 10, 100.),
            (9, 20, 20, 20, 50.),
        ] {
            let bus = Arc::new(Bus::new());
            for sub in [2, 4] {
                bus.0
                    .lock()
                    .unwrap()
                    .objects
                    .insert((0x3100, sub), vec![odr]);
            }
            let session = Session::start(bus.clone(), 31, test_identity().serial, requested)
                .await
                .unwrap();
            let stream = session.view().stream;
            assert_eq!(stream.odr_hz, if odr == 6 { 120 } else { 960 });
            assert_eq!(stream.fusion_hz(), fusion);
            assert_eq!((stream.raw_period_ms, stream.chip_period_ms), (raw, chip));
            {
                let s = bus.0.lock().unwrap();
                for (p, period) in [raw, chip, 100].into_iter().enumerate() {
                    assert_eq!(
                        s.objects[&(0x1800 + p as u16, 5)],
                        (period as u16).to_le_bytes()
                    );
                }
            }
            session.stop().await;
        }
    }

    #[tokio::test]
    async fn unsupported_profile_or_period_stops_before_nmt_or_writes() {
        for (config, requested) in [
            ([2, 6, 2, 6], 2),
            ([2, 6, 2, 9], 0),
            ([2, 9, 2, 6], 8),
            ([1, 9, 2, 9], 0),
            ([2, 9, 2, 9], 1),
        ] {
            let bus = Arc::new(Bus::new());
            for (i, val) in config.into_iter().enumerate() {
                bus.0
                    .lock()
                    .unwrap()
                    .objects
                    .insert((0x3100, i as u8 + 1), vec![val]);
            }
            assert!(
                Session::start(bus.clone(), 31, test_identity().serial, requested)
                    .await
                    .is_err()
            );
            assert!(bus
                .0
                .lock()
                .unwrap()
                .sent
                .iter()
                .all(|f| f.id().raw() == 0x61f && f.data()[0] == 0x40));
        }
    }

    #[tokio::test]
    async fn runtime_setup_reads_u8_u16_u32_and_stop_sends_nothing() {
        let bus = Arc::new(Bus::new());
        let session = Session::start(bus.clone(), 31, test_identity().serial, 8)
            .await
            .unwrap();
        {
            let s = bus.0.lock().unwrap();
            assert_eq!(s.objects[&(0x1a02, 0)], vec![16]);
            assert_eq!(s.objects[&(0x1a02, 16)], 0x30080420u32.to_le_bytes());
            assert_eq!(s.objects[&(0x1802, 5)], vec![100, 0]);
        }
        let count = bus.0.lock().unwrap().sent.len();
        session.stop().await;
        assert_eq!(bus.0.lock().unwrap().sent.len(), count);
    }
    #[tokio::test]
    async fn failed_mapping_restores_all_slots_and_leaves_preop() {
        let bus = Arc::new(Bus::new());
        let before = bus.0.lock().unwrap().objects.clone();
        bus.0.lock().unwrap().fail_once = true;
        assert!(Session::start(bus.clone(), 31, test_identity().serial, 8)
            .await
            .is_err());
        let s = bus.0.lock().unwrap();
        assert_eq!(s.objects, before);
        assert!(s
            .sent
            .iter()
            .any(|f| f.id().raw() == 0 && f.data() == [0x80, 31]));
        assert!(!s
            .sent
            .iter()
            .any(|f| f.id().raw() == 0 && f.data() == [1, 31]));
    }
    #[tokio::test]
    async fn unknown_or_changed_identity_never_receives_a_write() {
        for wrong_vendor in [true, false] {
            let bus = Arc::new(Bus::new());
            if wrong_vendor {
                bus.0
                    .lock()
                    .unwrap()
                    .objects
                    .insert((0x1018, 1), 0u32.to_le_bytes().to_vec());
            }
            assert!(Session::start(
                bus.clone(),
                31,
                if wrong_vendor {
                    test_identity().serial
                } else {
                    0
                },
                8
            )
            .await
            .is_err());
            let s = bus.0.lock().unwrap();
            assert!(s
                .sent
                .iter()
                .all(|f| f.id().raw() == 0x61f && f.data()[0] == 0x40));
            if wrong_vendor {
                assert!(s.sent.iter().all(|f| f.data()[1..3] == [0x18, 0x10]));
            }
        }
    }
}
