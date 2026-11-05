import { Alert } from "antd";
import { firmwareSourceCopy, isOfficialFirmwareSource } from "../firmwareSource";
export function FirmwareSourceWarning({ source, lang }: { source?: string; lang: "zh" | "en" }) {
  if (isOfficialFirmwareSource(source)) return null;
  const copy = firmwareSourceCopy(lang);
  return <Alert type="warning" showIcon message={copy.title} description={copy.detail} />;
}
