import type { MotorInfo } from "./types";
export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number];
export interface BimuIdentity {
  vendor: number;
  product: number;
  revision: number;
  serial: number;
  hardware: number;
}
export interface BimuRaw {
  accel_g: Vec3;
  gyro_dps: Vec3;
  mag_ut: Vec3;
  temperature_c: number;
  counter: number;
  status: number;
  fault: number;
}
export interface BimuChip {
  quaternion: Quat | null;
  gravity_mg: Vec3;
  bias_dps: Vec3;
  counter: number;
  device_age_ms: number;
  status: number;
}
export interface BimuDiagnostics {
  imu_count: number;
  mag_count: number;
  imu_age_ms: number;
  mag_age_ms: number;
  imu_errors: number;
  mag_errors: number;
  mag_overflows: number;
  uptime_ms: number;
  spi_error: number;
  i2c_error: number;
  uart_dropped: number;
  sensor_status: number;
  sflp_count: number;
  sflp_age_ms: number;
  sflp_errors: number;
  fifo_overflows: number;
}
export interface BimuPose {
  quaternion: Quat;
  euler_deg: Vec3;
}
export interface BimuState {
  session_id: number;
  node_id: number;
  identity: BimuIdentity;
  raw: BimuRaw | null;
  chip: BimuChip | null;
  diagnostics: BimuDiagnostics | null;
  host_pose: BimuPose;
  chip_pose: BimuPose | null;
  host_valid: boolean;
  chip_valid: boolean;
  diagnostic_valid: boolean;
  age_ms: number | null;
  chip_age_ms: number | null;
  diagnostic_age_ms: number | null;
  stream: {
    odr_hz: number;
    raw_period_ms: number;
    chip_period_ms: number;
  };
  pdo_rate_hz: number;
  sensor_rate_hz: number;
  rate_hz: number;
  chip_rate_hz: number;
  bias_dps: Vec3;
  aligned: boolean;
  difference_deg: number | null;
  calibrating: boolean;
  calibration_remaining_ms: number;
  invalid_frames: number;
  duplicate_frames: number;
  reconnect_required: boolean;
  message: string;
  buffered_samples: number;
}
export function isBimu(info: Pick<MotorInfo, "identity">): boolean {
  return (
    info.identity?.vendor_id === 0x6865786d &&
    info.identity.product_code === 0x62696d75
  );
}
export function isImuCandidate(info: MotorInfo): boolean {
  return (
    info.node_id >= 1 &&
    info.node_id <= 127 &&
    ![100, 101].includes(info.node_id) &&
    (isBimu(info) || info.device_type === "imu")
  );
}
export function hex32(value: number): string {
  return (value >>> 0).toString(16).toUpperCase().padStart(8, "0");
}
export interface BimuPoint {
  t: number;
  state: BimuState;
}
/** UI history is sampled for plotting. Full-rate export is owned by Rust RX. */
export function appendBimuPoint(
  history: BimuPoint[],
  state: BimuState,
  now: number,
): BimuPoint[] {
  const last = history[history.length - 1];
  if (
    !state.raw ||
    (last &&
      last.state.raw?.counter === state.raw.counter &&
      last.state.session_id === state.session_id &&
      last.state.host_valid === state.host_valid)
  )
    return history;
  return [
    ...history.filter(
      (p) => p.state.session_id === state.session_id && now - p.t <= 60_000,
    ),
    { t: now, state },
  ].slice(-1500);
}
