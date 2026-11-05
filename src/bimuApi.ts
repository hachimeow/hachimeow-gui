import { invoke } from "@tauri-apps/api/core";
import type { BimuState } from "./bimuModel";
export const bimuApi = {
  start: (nid: number, serial: number, periodMs: number) =>
    invoke<BimuState>("bimu_start", { nid, serial, periodMs }),
  stop: (sessionId: number) => invoke<void>("bimu_stop", { sessionId }),
  state: (sessionId: number) =>
    invoke<BimuState>("bimu_get_state", { sessionId }),
  calibrate: (sessionId: number) =>
    invoke<void>("bimu_calibrate", { sessionId }),
  zero: (sessionId: number) => invoke<void>("bimu_zero", { sessionId }),
  exportCsv: (sessionId: number) =>
    invoke<string>("bimu_export_csv", { sessionId }),
};
