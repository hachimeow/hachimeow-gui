import { useEffect, useMemo, useRef, useState } from "react";
import {
  Alert,
  App,
  Button,
  Card,
  Col,
  Descriptions,
  Progress,
  Row,
  Segmented,
  Select,
  Space,
  Statistic,
  Switch,
  Tabs,
  Tag,
  Typography,
} from "antd";
import ReactECharts from "echarts-for-react";
import { errMsg } from "../api";
import { bimuApi } from "../bimuApi";
import {
  appendBimuPoint,
  hex32,
  type BimuPoint,
  type BimuPose,
  type BimuState,
  type Vec3,
} from "../bimuModel";
import { useI18n } from "../i18n";
import type { MotorInfo } from "../types";
import { ImuViewer } from "./ImuViewer";

const IDENTITY: BimuPose = { quaternion: [1, 0, 0, 0], euler_deg: [0, 0, 0] };
const fmt = (v: number | null | undefined, digits = 2) =>
  v == null ? "—" : v.toFixed(digits);
const vec = (v: Vec3 | undefined, digits = 3) =>
  v ? v.map((n) => n.toFixed(digits)).join(" / ") : "—";
const COLORS = [
  "#ff6b6b",
  "#2ecc71",
  "#4f8cff",
  "#ffcc66",
  "#b89bff",
  "#58d5d5",
];

function Plot({
  points,
  names,
  pick,
  unit,
  seconds,
}: {
  points: BimuPoint[];
  names: string[];
  pick: (s: BimuState) => (number | null)[];
  unit: string;
  seconds: number;
}) {
  const option = useMemo(() => {
    const now = points[points.length - 1]?.t ?? performance.now();
    const data = points.filter((p) => now - p.t <= seconds * 1000);
    return {
      animation: false,
      color: COLORS,
      grid: { left: 58, right: 16, top: 32, bottom: 30 },
      legend: { data: names, textStyle: { color: "#aaa" }, top: 0 },
      tooltip: { trigger: "axis" },
      xAxis: {
        type: "value",
        min: -seconds,
        max: 0,
        name: "s",
        axisLabel: { color: "#999" },
        splitLine: { lineStyle: { color: "#292f3a" } },
      },
      yAxis: {
        type: "value",
        scale: true,
        name: unit,
        axisLabel: { color: "#999" },
        splitLine: { lineStyle: { color: "#292f3a" } },
      },
      series: names.map((name, i) => ({
        name,
        type: "line",
        showSymbol: false,
        connectNulls: false,
        lineStyle: { width: 1.5 },
        data: data.map((p) => [(p.t - now) / 1000, pick(p.state)[i] ?? null]),
      })),
    };
  }, [points, names, pick, unit, seconds]);
  return <ReactECharts option={option} notMerge style={{ height: 220 }} />;
}
function PoseCard({
  title,
  pose,
  valid,
  rate,
  age,
  rawQuaternion,
  L,
}: {
  title: string;
  pose: BimuPose | null;
  valid: boolean;
  rate?: number;
  age?: number | null;
  rawQuaternion?: number[] | null;
  L: (zh: string, en: string) => string;
}) {
  return (
    <Card
      size="small"
      title={title}
      extra={
        <Tag color={valid ? "success" : "warning"}>
          {valid ? L("实时", "Live") : L("等待 / 过期", "Waiting / stale")}
        </Tag>
      }
    >
      <div style={{ opacity: valid ? 1 : 0.4 }}>
        <ImuViewer quaternion={(pose ?? IDENTITY).quaternion} />
      </div>
      <Row gutter={12} style={{ marginTop: 12 }}>
        {["Roll", "Pitch", "Yaw"].map((a, i) => (
          <Col span={8} key={a}>
            <Statistic
              title={a}
              value={pose ? pose.euler_deg[i].toFixed(2) : "—"}
              suffix="°"
              valueStyle={{ fontSize: 23, opacity: valid ? 1 : 0.5 }}
            />
          </Col>
        ))}
      </Row>
      <Typography.Paragraph
        style={{ fontFamily: "monospace", marginTop: 12, marginBottom: 6 }}
      >
        w/x/y/z:{" "}
        {pose ? pose.quaternion.map((v) => v.toFixed(5)).join(" / ") : "—"}
      </Typography.Paragraph>
      {rawQuaternion && (
        <Typography.Paragraph
          type="secondary"
          style={{ fontFamily: "monospace", fontSize: 12 }}
        >
          {L("原始片上 q", "Raw chip q")}:{" "}
          {rawQuaternion.map((v) => v.toFixed(5)).join(" / ")}
        </Typography.Paragraph>
      )}
      <Typography.Text type="secondary">
        {L("有效更新", "Fresh samples")} {fmt(rate, 1)} Hz · {L("接收年龄", "RX age")} {fmt(age, 0)} ms · X/Y/Z =
        R/G/B
      </Typography.Text>
    </Card>
  );
}

export function BimuPanel({
  info,
  connected,
  onBusyChange,
  onActiveChange,
}: {
  info: MotorInfo;
  connected: boolean;
  onBusyChange: (busy: boolean) => void;
  onActiveChange: (active: boolean) => void;
}) {
  const { lang } = useI18n();
  const L = (zh: string, en: string) => (lang === "zh" ? zh : en);
  const { message } = App.useApp();
  const [state, setState] = useState<BimuState | null>(null);
  const [sessionId, setSessionId] = useState<number | null>(null);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState("");
  const [period, setPeriod] = useState(0);
  const [history, setHistory] = useState<BimuPoint[]>([]);
  const [paused, setPaused] = useState(false);
  const [seconds, setSeconds] = useState(20);
  const [csvPath, setCsvPath] = useState("");
  const alive = useRef(true);
  const current = useRef<number | null>(null);
  const working = useRef(false);
  const chartPaused = useRef(false);
  chartPaused.current = paused;
  useEffect(() => {
    alive.current = true;
    return () => {
      alive.current = false;
      const id = current.current;
      current.current = null;
      if (id != null) void bimuApi.stop(id).catch(() => {});
    };
  }, []);
  useEffect(() => {
    onBusyChange(busy);
    return () => onBusyChange(false);
  }, [busy, onBusyChange]);
  useEffect(() => {
    onActiveChange(busy || sessionId != null);
    return () => onActiveChange(false);
  }, [busy, sessionId, onActiveChange]);
  useEffect(() => {
    if (sessionId == null) return;
    let cancelled = false;
    let timer: ReturnType<typeof setTimeout>;
    const poll = async () => {
      try {
        const next = await bimuApi.state(sessionId);
        if (!cancelled) {
          setState(next);
          setError("");
          if (!chartPaused.current)
            setHistory((h) => appendBimuPoint(h, next, performance.now()));
        }
      } catch (e) {
        if (!cancelled) setError(errMsg(e));
      } finally {
        if (!cancelled) timer = setTimeout(poll, 40);
      }
    };
    void poll();
    return () => {
      cancelled = true;
      clearTimeout(timer);
    };
  }, [sessionId]);
  async function action(fn: () => Promise<void>) {
    if (working.current) return;
    working.current = true;
    setBusy(true);
    setError("");
    try {
      await fn();
    } catch (e) {
      if (alive.current) setError(errMsg(e));
    } finally {
      working.current = false;
      if (alive.current) setBusy(false);
    }
  }
  const start = () =>
    action(async () => {
      if (!connected || !info.identity) return;
      const next = await bimuApi.start(
        info.node_id,
        info.identity.serial_number,
        period,
      );
      if (!alive.current) {
        await bimuApi.stop(next.session_id);
        return;
      }
      current.current = next.session_id;
      setState(next);
      setSessionId(next.session_id);
      setHistory([]);
      setCsvPath("");
    });
  const stop = () =>
    action(async () => {
      const id = current.current;
      if (id != null) await bimuApi.stop(id);
      current.current = null;
      setSessionId(null);
    });
  const active = sessionId != null;
  const hostValid = active && !error && !!state?.host_valid;
  const chipValid = active && !error && !!state?.chip_valid;
  const s = state,
    raw = s?.raw,
    chip = s?.chip,
    d = s?.diagnostics;
  const diagValid = active && !error && !!s?.diagnostic_valid;
  const plots = (
    title: string,
    names: string[],
    pick: (s: BimuState) => (number | null)[],
    unit: string,
  ) => (
    <Col xs={24} xl={12} key={title}>
      <Card size="small" title={title}>
        <Plot
          points={history}
          names={names}
          pick={pick}
          unit={unit}
          seconds={seconds}
        />
      </Card>
    </Col>
  );
  return (
    <Space direction="vertical" size={16} style={{ width: "100%" }}>
      <Card size="small">
        <Space wrap size={[12, 12]}>
          <Typography.Title level={4} style={{ margin: 0 }}>
            HPM bimu
          </Typography.Title>
          {s && (
            <Tag>
              {L("硬件", "HW")} {s.identity.hardware >>> 16}.
              {s.identity.hardware & 0xffff} · SN {hex32(s.identity.serial)}
            </Tag>
          )}
          <Select
            aria-label="PDO period"
            value={period}
            onChange={setPeriod}
            disabled={active || busy}
            style={{ width: 238 }}
            options={[
              { value: 0, label: L("自动 · 按传感器配置", "Auto · sensor settings") },
              { value: 2, label: L("2 / 8 ms · 仅 960 Hz 固件", "2 / 8 ms · 960 Hz only") },
              ...[8, 10, 20].map((value) => ({
                value,
                label: "PDO1/2 · " + value + " ms",
              })),
            ]}
          />
          {!active ? (
            <Button
              type="primary"
              loading={busy}
              disabled={
                !connected ||
                !info.online ||
                info.can_config.status === "pending"
              }
              onClick={start}
            >
              {L("配置并开始采集", "Configure & acquire")}
            </Button>
          ) : (
            <Button loading={busy} onClick={stop}>
              {L("停止采集", "Stop acquisition")}
            </Button>
          )}
          <Button
            disabled={!hostValid || busy || s?.calibrating}
            onClick={() => action(() => bimuApi.calibrate(sessionId!))}
          >
            {L("静止校准 2 秒", "Still calibration · 2 s")}
          </Button>
          <Button
            disabled={!hostValid || !chipValid || busy || s?.calibrating}
            onClick={() => action(() => bimuApi.zero(sessionId!))}
          >
            {L("两套姿态同时归零", "Zero both poses")}
          </Button>
          <Button
            disabled={busy || !s?.buffered_samples}
            onClick={() =>
              action(async () => {
                const path = await bimuApi.exportCsv(s!.session_id);
                setCsvPath(path);
                message.success(L("CSV 已保存", "CSV saved"));
              })
            }
          >
            {L("导出最近 60 秒 CSV", "Export last 60 s · CSV")}
          </Button>
        </Space>
      </Card>
      <Alert
        type="info"
        showIcon
        message={L(
          "PDO1 原始九轴 / PDO2 片上 SFLP / PDO3 64 字节诊断",
          "PDO1 raw 9-axis / PDO2 chip SFLP / PDO3 64-byte diagnostics",
        )}
        description={L(
          "自动模式下，960 Hz 固件以 500 Hz 发送 PDO1，120 Hz 固件沿用 8 ms 周期。两套姿态均使用六轴相对航向，地磁仅供显示。校准和归零仅影响本次电脑会话。",
          "Auto selects 500 Hz PDO1 for 960 Hz firmware and 8 ms for 120 Hz firmware. Both poses use six-axis relative heading. Magnetometer data is for display only. Calibration and zero affect this host session only.",
        )}
      />
      {active && s && (
        <Space wrap size={[16, 4]}>
          <Tag color="blue">
            {L("六轴配置", "IMU ODR")} {s.stream.odr_hz} Hz
          </Tag>
          <Typography.Text>
            PDO1 / PDO2 · {s.stream.raw_period_ms} / {s.stream.chip_period_ms} ms
          </Typography.Text>
          <Typography.Text>
            {L("六轴实测（计数器）", "IMU sample counter")} {fmt(s.sensor_rate_hz, 1)} Hz
          </Typography.Text>
          <Typography.Text>
            {L("PDO1 接收", "PDO1 RX")} {fmt(s.pdo_rate_hz, 1)} Hz
          </Typography.Text>
        </Space>
      )}
      {error && <Alert type="error" showIcon message={error} />}
      {active &&
      ((chip?.status ?? 0) & 0xc0 ||
        (d &&
          (d.imu_errors ||
            d.mag_errors ||
            d.sflp_errors ||
            d.fifo_overflows ||
            d.mag_overflows ||
            d.spi_error ||
            d.i2c_error))) ? (
        <Alert
          type="warning"
          showIcon
          message={L(
            "传感器诊断存在错误或溢出，请查看诊断页；计数可能为本次上电累计。",
            "Sensor errors or overflows reported. Inspect diagnostics; counters may be cumulative since boot.",
          )}
        />
      ) : null}
      {s?.reconnect_required && (
        <Alert
          type="warning"
          showIcon
          message={L(
            "检测到设备复位，请停止后重新配置采集。",
            "Device restart detected. Stop, then configure acquisition again.",
          )}
        />
      )}
      {s?.calibrating && (
        <Progress
          percent={Math.round((2000 - s.calibration_remaining_ms) / 20)}
          status="active"
        />
      )}
      {s?.message && (
        <Typography.Text type="secondary">{s.message}</Typography.Text>
      )}
      {csvPath && (
        <Typography.Paragraph
          copyable={{ text: csvPath }}
          style={{ margin: 0 }}
        >
          {csvPath}
        </Typography.Paragraph>
      )}
      <Row gutter={[16, 16]}>
        <Col xs={24} xl={12}>
          <PoseCard
            title="x-io Fusion · Host"
            pose={s?.host_pose ?? null}
            valid={hostValid}
            rate={s?.rate_hz}
            age={s?.age_ms}
            L={L}
          />
        </Col>
        <Col xs={24} xl={12}>
          <PoseCard
            title="SFLP · Chip"
            pose={s?.chip_pose ?? null}
            rawQuaternion={chip?.quaternion}
            valid={chipValid}
            rate={s?.chip_rate_hz}
            age={s?.chip_age_ms}
            L={L}
          />
        </Col>
      </Row>
      <Row gutter={[16, 16]}>
        <Col xs={12} lg={6}>
          <Card size="small">
            <Statistic
              title={L("归零后姿态角差", "Angular difference after zero")}
              value={hostValid && chipValid ? fmt(s?.difference_deg, 3) : "—"}
              suffix="°"
            />
            <Typography.Text type="secondary">
              {s?.aligned
                ? L("已使用共同参考", "Common reference set")
                : L("请先同时归零", "Zero both poses first")}
            </Typography.Text>
          </Card>
        </Col>
        <Col xs={12} lg={6}>
          <Card size="small">
            <Statistic
              title={L("温度", "Temperature")}
              value={raw && hostValid ? fmt(raw.temperature_c) : "—"}
              suffix="°C"
            />
            <Typography.Text type="secondary">
              {L("采样计数", "Sample")} {raw?.counter ?? "—"} /{" "}
              {chip?.counter ?? "—"}
            </Typography.Text>
          </Card>
        </Col>
        <Col xs={12} lg={6}>
          <Card size="small">
            <Statistic
              title={L("无效 / 重复帧", "Invalid / duplicate frames")}
              value={`${s?.invalid_frames ?? 0} / ${s?.duplicate_frames ?? 0}`}
            />
            <Typography.Text type="secondary">
              {L("完整采样缓冲", "Full-rate buffer")} {s?.buffered_samples ?? 0}
            </Typography.Text>
          </Card>
        </Col>
        <Col xs={12} lg={6}>
          <Card size="small">
            <Statistic
              title={L("传感器故障位", "Sensor fault bits")}
              value={raw ? `0x${hex32(raw.fault)}` : "—"}
              valueStyle={{ color: raw?.fault ? "#ff7875" : undefined }}
            />
            <Typography.Text type="secondary">
              {L("bit0 IMU / bit1 地磁", "bit0 IMU / bit1 magnetometer")}
            </Typography.Text>
          </Card>
        </Col>
      </Row>
      <Card
        size="small"
        title={L("实时数值 · X / Y / Z", "Live vectors · X / Y / Z")}
      >
        <Descriptions
          size="small"
          column={{ xs: 1, md: 2 }}
          items={[
            {
              key: "a",
              label: "Accel · g",
              children: (
                <span style={{ opacity: hostValid ? 1 : 0.4 }}>
                  {vec(raw?.accel_g)}
                </span>
              ),
            },
            {
              key: "g",
              label: "Gyro · °/s",
              children: (
                <span style={{ opacity: hostValid ? 1 : 0.4 }}>
                  {vec(raw?.gyro_dps)}
                </span>
              ),
            },
            {
              key: "m",
              label: "Mag · µT",
              children: (
                <span
                  style={{ opacity: raw?.fault && raw.fault & 2 ? 0.4 : 1 }}
                >
                  {vec(raw?.mag_ut)}
                  {raw && raw.fault & 2 ? L("（过期）", " (stale)") : ""}
                </span>
              ),
            },
            { key: "h", label: "Host bias · °/s", children: vec(s?.bias_dps) },
            {
              key: "c",
              label: "SFLP gravity · mg",
              children: (
                <span
                  style={{
                    opacity: chipValid && chip && chip.status & 2 ? 1 : 0.4,
                  }}
                >
                  {vec(chip?.gravity_mg)}
                </span>
              ),
            },
            {
              key: "b",
              label: "SFLP bias · °/s",
              children: (
                <span
                  style={{
                    opacity: chipValid && chip && chip.status & 4 ? 1 : 0.4,
                  }}
                >
                  {vec(chip?.bias_dps)}
                </span>
              ),
            },
          ]}
        />
      </Card>
      <Space wrap>
        <Typography.Text>{L("曲线窗口", "Chart window")}</Typography.Text>
        <Segmented
          value={seconds}
          onChange={(v) => setSeconds(Number(v))}
          options={[5, 20, 60].map((value) => ({ value, label: `${value} s` }))}
        />
        <Switch checked={paused} onChange={setPaused} />
        <Typography.Text>
          {L(
            "暂停曲线（采集和 CSV 继续）",
            "Pause charts (acquisition / CSV continue)",
          )}
        </Typography.Text>
      </Space>
      <Tabs
        items={[
          {
            key: "pose",
            label: L("姿态对比", "Pose comparison"),
            children: (
              <Row gutter={[16, 16]}>
                {plots(
                  "Euler · Host / Chip",
                  ["H Roll", "H Pitch", "H Yaw", "C Roll", "C Pitch", "C Yaw"],
                  (v) => [
                    ...(v.host_valid
                      ? v.host_pose.euler_deg
                      : [null, null, null]),
                    ...(v.chip_valid && v.chip_pose
                      ? v.chip_pose.euler_deg
                      : [null, null, null]),
                  ],
                  "°",
                )}
                {plots(
                  L("姿态角差", "Angular difference"),
                  ["Δ"],
                  (v) => [v.difference_deg],
                  "°",
                )}
                {plots(
                  "Quaternion · Host",
                  ["w", "x", "y", "z"],
                  (v) =>
                    v.host_valid
                      ? v.host_pose.quaternion
                      : [null, null, null, null],
                  "",
                )}
                {plots(
                  "Quaternion · Chip",
                  ["w", "x", "y", "z"],
                  (v) =>
                    v.chip_valid && v.chip_pose
                      ? v.chip_pose.quaternion
                      : [null, null, null, null],
                  "",
                )}
              </Row>
            ),
          },
          {
            key: "raw",
            label: L("原始九轴", "Raw 9-axis"),
            children: (
              <Row gutter={[16, 16]}>
                {plots(
                  "Accel",
                  ["X", "Y", "Z"],
                  (v) =>
                    v.host_valid && v.raw ? v.raw.accel_g : [null, null, null],
                  "g",
                )}
                {plots(
                  "Gyro",
                  ["X", "Y", "Z"],
                  (v) =>
                    v.host_valid && v.raw ? v.raw.gyro_dps : [null, null, null],
                  "°/s",
                )}
                {plots(
                  "Mag",
                  ["X", "Y", "Z"],
                  (v) =>
                    v.host_valid && v.raw && !(v.raw.fault & 2)
                      ? v.raw.mag_ut
                      : [null, null, null],
                  "µT",
                )}
                {plots(
                  L("温度", "Temperature"),
                  ["T"],
                  (v) => [v.host_valid && v.raw ? v.raw.temperature_c : null],
                  "°C",
                )}
              </Row>
            ),
          },
          {
            key: "chip",
            label: "SFLP",
            children: (
              <Row gutter={[16, 16]}>
                {plots(
                  "SFLP gravity",
                  ["X", "Y", "Z"],
                  (v) =>
                    v.chip_valid && v.chip && v.chip.status & 2
                      ? v.chip.gravity_mg
                      : [null, null, null],
                  "mg",
                )}
                {plots(
                  "SFLP bias",
                  ["X", "Y", "Z"],
                  (v) =>
                    v.chip_valid && v.chip && v.chip.status & 4
                      ? v.chip.bias_dps
                      : [null, null, null],
                  "°/s",
                )}
              </Row>
            ),
          },
          {
            key: "diag",
            label: L("PDO3 诊断", "PDO3 diagnostics"),
            children: (
              <Card
                size="small"
                title={
                  <Space>
                    {L(
                      "64 字节 · 16 个映射对象 · 100 ms",
                      "64 bytes · 16 mapped objects · 100 ms",
                    )}
                    <Tag color={diagValid ? "success" : "warning"}>
                      {diagValid
                        ? L("实时", "Live")
                        : L("过期 / 等待", "Stale / waiting")}
                    </Tag>
                  </Space>
                }
              >
                <Descriptions
                  column={{ xs: 1, md: 2, xl: 4 }}
                  size="small"
                  items={(
                    [
                      ["imu_count", "IMU samples"],
                      ["mag_count", "Mag samples"],
                      ["sflp_count", "SFLP samples"],
                      ["uptime_ms", "Uptime · ms"],
                      ["imu_age_ms", "IMU age · ms"],
                      ["mag_age_ms", "Mag age · ms"],
                      ["sflp_age_ms", "SFLP age · ms"],
                      ["sensor_status", "Sensor status"],
                      ["imu_errors", "IMU errors"],
                      ["mag_errors", "Mag errors"],
                      ["sflp_errors", "SFLP errors"],
                      ["fifo_overflows", "FIFO overflow"],
                      ["spi_error", "SPI error"],
                      ["i2c_error", "I²C error"],
                      ["mag_overflows", "Mag overflow"],
                      ["uart_dropped", "UART dropped"],
                    ] as const
                  ).map(([key, label]) => ({
                    key,
                    label,
                    children: (
                      <span style={{ opacity: diagValid ? 1 : 0.4 }}>
                        {d
                          ? [
                              "spi_error",
                              "i2c_error",
                              "sensor_status",
                            ].includes(key)
                            ? `0x${hex32(d[key])}`
                            : d[key]
                          : "—"}
                      </span>
                    ),
                  }))}
                />
                <Typography.Text type="secondary">
                  {L("诊断接收年龄", "Diagnostic RX age")}{" "}
                  {fmt(s?.diagnostic_age_ms, 0)} ms · SFLP status{" "}
                  {chip ? `0x${chip.status.toString(16).toUpperCase()}` : "—"}
                </Typography.Text>
              </Card>
            ),
          },
        ]}
      />
    </Space>
  );
}
