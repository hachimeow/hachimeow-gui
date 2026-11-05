/** Source is assigned by the Rust download/prepare path, not by package metadata. */
export function isOfficialFirmwareSource(source: string | undefined): boolean {
  return source === "r2";
}
export function firmwareSourceCopy(lang: "zh" | "en") {
  return lang === "zh" ? {
    title: "非 Cloudflare 官方下载镜像",
    detail: "此镜像未通过本程序的 Cloudflare 官方下载渠道取得。请自行确认来源、适用设备和功能；继续升级可能导致设备无法正常运行。",
    proceed: "我了解风险，仍然升级",
  } : {
    title: "Firmware is not from the official Cloudflare download",
    detail: "This image was not obtained through this application's official Cloudflare download. Verify its origin, target and behavior yourself; continuing may leave the device unable to operate.",
    proceed: "I accept the risk — upgrade anyway",
  };
}
