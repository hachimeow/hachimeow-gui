import { useEffect, useState } from "react";
import { Alert, Empty, Select, Space, Tag, Typography } from "antd";
import { isBimu, isImuCandidate, hex32 } from "../bimuModel";
import { useI18n } from "../i18n";
import type { MotorInfo } from "../types";
import { BimuPanel } from "./BimuPanel";
import { ImuPanel } from "./ImuPanel";

export function ImuWorkspace({
  connected,
  devices,
  onBusyChange,
}: {
  connected: boolean;
  devices: MotorInfo[];
  onBusyChange: (busy: boolean) => void;
}) {
  const { lang } = useI18n();
  const L = (zh: string, en: string) => (lang === "zh" ? zh : en);
  const candidates = devices.filter(isImuCandidate);
  const [node, setNode] = useState<number>();
  const [locked, setLocked] = useState(false);
  useEffect(() => {
    if (node == null && candidates.length) setNode(candidates[0].node_id);
  }, [candidates, node]);
  useEffect(() => {
    if (!connected) {
      setNode(undefined);
      setLocked(false);
    }
  }, [connected]);
  const selected = candidates.find((d) => d.node_id === node);
  // Retain a mounted session if discovery temporarily loses the heartbeat.
  const [retained, setRetained] = useState<MotorInfo>();
  useEffect(() => {
    if (selected && !locked) setRetained(selected);
  }, [selected, locked]);
  const device = locked
    ? retained
    : (selected ??
      (retained && retained.node_id === node
        ? { ...retained, online: false }
        : undefined));
  return (
    <Space
      direction="vertical"
      size={16}
      style={{ width: "100%", padding: 20 }}
    >
      <Space wrap>
        <Typography.Text strong>{L("选择 IMU", "Select IMU")}</Typography.Text>
        <Select
          aria-label={L("选择 IMU", "Select IMU")}
          style={{ minWidth: 340 }}
          value={node}
          onChange={setNode}
          disabled={!connected || locked}
          placeholder={L(
            "等待心跳和 1018 身份识别",
            "Waiting for heartbeat and 1018 identity",
          )}
          options={candidates.map((d) => ({
            value: d.node_id,
            label: `${d.node_id} / 0x${d.node_id.toString(16).toUpperCase()} · ${isBimu(d) ? "HPM bimu" : d.friendly_name} · ${d.identity ? hex32(d.identity.serial_number) : "—"}${d.online ? "" : L(" · 离线", " · offline")}`,
          }))}
        />
        <Tag>CAN-FD · 1M / 4M</Tag>
        <Typography.Text type="secondary">
          {L("IMU 独立工作区", "Independent IMU workspace")}
        </Typography.Text>
      </Space>
      {!connected ? (
        <Empty
          description={L(
            "先连接 CAN 接口，再选择 IMU。",
            "Connect a CAN interface, then select an IMU.",
          )}
        />
      ) : device ? (
        isBimu(device) ? (
          <BimuPanel
            key={`${device.node_id}-${device.identity?.serial_number}`}
            info={device}
            connected={connected}
            onBusyChange={onBusyChange}
            onActiveChange={setLocked}
          />
        ) : (
          <ImuPanel key={device.node_id} info={device} connected={connected} />
        )
      ) : (
        <>
          <Alert
            type="info"
            showIcon
            message={L("等待已知 IMU", "Waiting for a known IMU")}
            description={L(
              "HPM bimu 通过 1018 身份识别。未知设备和电机不会进入 IMU 配置。",
              "HPM bimu is identified through object 1018. Unknown devices and motors cannot be configured here.",
            )}
          />
          <Empty description={L("尚未发现 IMU", "No IMU discovered")} />
        </>
      )}
    </Space>
  );
}
