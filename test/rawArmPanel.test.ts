import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createRequire } from "node:module";
import test, { type TestContext } from "node:test";
import ts from "typescript";
import type { FactoryReading, RawArmPreferences } from "../src/rawArm.ts";

const require = createRequire(import.meta.url);
const React = require("react");
const { act, create } = require("react-test-renderer");

function load(path: string, mocks: Record<string, unknown>, fallback: (id: string) => unknown = require) {
  const url = new URL(path, import.meta.url);
  const js = ts.transpileModule(readFileSync(url, "utf8"), {
    fileName: url.pathname,
    compilerOptions: { module: ts.ModuleKind.CommonJS, jsx: ts.JsxEmit.ReactJSX, target: ts.ScriptTarget.ES2022 },
  }).outputText;
  const exports: Record<string, any> = {};
  new Function("require", "exports", js)((id: string) => Object.hasOwn(mocks, id) ? mocks[id] : fallback(id), exports);
  return exports;
}

test("the launcher resumes an active Rust session unless the user has selected a tool", async t => {
  let lookup = deferred<object | null>();
  const translate = (key: string) => key;
  const message = {};
  const Layout = Object.assign(({ children }: any) => children, { Content: "main" });
  const { default: App } = load("../src/App.tsx", {
    "./rawArm": { rawArm: { session: () => lookup.promise } },
    "./api": { api: { disconnect: async () => {} } },
    "./i18n": { useI18n: () => ({ t: translate, lang: "en" }) },
    "./components/RawArmPanel": { RawArmPanel: "RawArmPanel" },
    "./components/ZenohPanel": { ZenohPanel: "ZenohPanel" },
    "./components/Tutorial": { TUTORIALS: {}, TutorialModal: "TutorialModal" },
    "@tauri-apps/api/event": { listen: async () => () => {} },
    antd: { App: { useApp: () => ({ message }) }, Button: "Button", Tooltip: "Tooltip",
      Collapse: "Collapse", Layout, Typography: { Title: "h2", Text: "span" } },
  }, id => id.startsWith("./") ? {} : require(id));
  let node: any;
  t.after(() => { if (node) act(() => node.unmount()); });
  const mount = () => act(() => { node = create(React.createElement(App)); });
  mount();
  await act(async () => { lookup.resolve({ iface: "can0" }); });
  assert.equal(node.root.findAllByType("RawArmPanel").length, 1);
  act(() => node.unmount());
  lookup = deferred<object | null>();
  mount();
  const pickZenoh = node.root.findAllByType("button").find((button: any) =>
    button.findAllByType("span").some((span: any) => span.props.children === "toolBaseZenoh"));
  act(() => pickZenoh.props.onClick());
  assert.equal(node.root.findAllByType("ZenohPanel").length, 1);
  await act(async () => { await node.root.findByProps({ className: "app-chrome__back" }).props.onClick(); });
  await act(async () => { lookup.resolve({ iface: "can0" }); });
  assert.equal(node.root.findAllByType("RawArmPanel").length, 0);
  assert.equal(node.root.findAllByProps({ className: "tool-picker" }).length, 1);
});

function deferred<T>() {
  let resolve!: (value: T) => void;
  let reject!: (error: Error) => void;
  const promise = new Promise<T>((ok, fail) => { resolve = ok; reject = fail; });
  return { promise, resolve, reject };
}

function panel(t: TestContext, lang = "en") {
  let node: any;
  t.after(() => { if (node) act(() => node.unmount()); });
  function installGlobal(key: string, value: unknown) {
    const previous = Object.getOwnPropertyDescriptor(globalThis, key);
    Object.defineProperty(globalThis, key, { value, configurable: true });
    t.after(() => {
      if (previous) Object.defineProperty(globalThis, key, previous);
      else Reflect.deleteProperty(globalThis, key);
    });
  }
  const storageCalls: string[] = [];
  installGlobal("localStorage", {
    getItem(key: string) {
      storageCalls.push(key);
      return JSON.stringify({ installation: { offset: Array(6).fill(0.42) } });
    },
    setItem(key: string) { storageCalls.push(key); },
  });
  installGlobal("window", { setTimeout() { return 1; }, clearTimeout() {} });
  installGlobal("navigator", { userAgent: "Linux" });
  installGlobal("fetch", async () => ({ ok: true, text: async () => "<robot />" }));
  const calls: { command: string; args: any }[] = [];
  const ipc: Record<string, (args: any) => unknown> = {};
  const api = load("../src/rawArm.ts", { "@tauri-apps/api/core": {
    invoke: async (command: string, args: any) => {
      calls.push({ command, args });
      assert.ok(ipc[command], `unexpected IPC: ${command}`);
      return ipc[command](args);
    },
  } });
  const defaults: RawArmPreferences = api.defaultRawArmPreferences();
  const pose = { xyz: [0, 0, 0.2], rpy: [0, 0, 0] };
  const q = Array(6).fill(0);
  const model = { joints: q.map((_, i) => ({ name: `joint_${i + 1}`, lower: -3, upper: 3 })), home: q, folded: [0, -1.57, 1.57, 0, 0, 0], tcp: pose,
    tool: { kind: "gp80", joint: { name: "finger_joint1", lower: 0, upper: 0.04 }, closed: 0, open: 0.04 } };
  const gr80 = { kind: "gr80", joint: { name: "jaw_joint1", lower: -0.266, upper: 0 }, closed: 0, open: -0.266 };
  const factory: FactoryReading[] = q.map(() => ({ state: "valid", factor: 1 }));
  const session = { iface: "can0", data_bitrate: 5000000, arm_xml: "<robot />", tool_xml: "<tool />", model, factory, gravity_scale: q.map(() => 1),
    installation: defaults.installation, gains: defaults.gains, limits: defaults.limits, goal_tolerance: defaults.goalTolerance };
  const status = { mode: "monitor", gravity_scale: q.map(() => 1), goal_tolerance: defaults.goalTolerance, error: null, motion_interruption: null,
    feedback: { tcp: pose, q, preview_seed: { q, tcp: pose }, tool: { position: 0, model_position: 0 }, gravity_nm: null } };
  Object.assign(ipc, {
    raw_arm_session: () => null, raw_arm_model: () => ({ ...model, tool: gr80 }),
    raw_arm_connect: () => factory, raw_arm_disconnect: () => undefined,
    raw_arm_status: () => status,
  });
  const hosts: any = Object.fromEntries(["Alert", "Button", "Card", "Checkbox", "Input", "InputNumber", "Segmented", "Select", "Slider", "Space", "Tag"]
    .map(k => [k, k]));
  const successes: string[] = [];
  hosts.App = { useApp: () => ({ message: { success: (text: string) => successes.push(text) } }) };
  hosts.Collapse = ({ items }: any) => items.map((item: any) => React.createElement("section", { key: item.key }, item.children));
  const mocks = { antd: hosts, "../i18n": { useI18n: () => ({ lang }) }, "../rawArm": { ...api, assembledUrdf: () => "assembled" } };
  const settings = load("../src/components/RawArmSettings.tsx", mocks);
  const gripper = load("../src/components/RawArmGripper.tsx", { ...mocks, "../meowMotorUi": {} });
  const preview = load("../src/components/RawArmPreview.tsx", {
    ...mocks, "./ArmViewer": { ArmViewer: "ArmViewer" }, "./rawArmViewGuides": {},
  });
  const motionPreview = { joints: [q], path: [pose.xyz], tcp: pose, duration: 0 };
  const { RawArmPanel } = load("../src/components/RawArmPanel.tsx", {
    ...mocks, "../api": { errMsg: String }, "../canProfile": { isGsUsbSpec: () => false },
    "../urdfModelLoader": { URDF_ASSET_PRODUCTS: { firefly_y6: { urdfUrl: "arm.urdf" }, gp80: { urdfUrl: "gp80.urdf" }, gr80: { urdfUrl: "gr80.urdf" } } },
    "./RawArmSettings": settings, "./RawArmPanel.css": {}, "./RawArmGripper": gripper,
    "../useRawArmPreview": { useRawArmPreview: () => ({ preview: motionPreview }) }, "./RawArmPreview": preview,
  });
  return {
    calls, ipc, session, status, storageCalls, defaults, successes, gr80,
    async open() {
      if (node) act(() => node.unmount());
      await act(async () => { node = create(React.createElement(RawArmPanel)); });
    },
    button: (label: string) => node.root.findAllByType("Button").find((item: any) =>
      item.props.children === label || item.props["aria-label"] === label),
    input: (label: string) => node.root.findAllByType("InputNumber").find((item: any) => item.props["aria-label"] === label),
    get entry() { return node.root.findByType("Segmented").props; },
    get jointTargets() {
      return node.root.findAllByType("InputNumber").filter((input: any) => input.props.id?.startsWith("raw-joint-"))
        .map((input: any) => input.props.value);
    },
    get settings() { return node.root.findByType(settings.RawArmSettings).props; },
    get gripper() { return node.root.findByType(gripper.RawArmGripper).props; },
    get gripperSlider() { return node.root.findByType(gripper.RawArmGripper).findByType("Slider").props; },
    get gripperTargetInput() { return node.root.findByType(gripper.RawArmGripper).findAllByType("InputNumber")[0].props; },
    get gripperReadout() { return node.root.findByType(gripper.RawArmGripper).findByProps({ className: "raw-arm__detail" }).children; },
    get viewer() { return node.root.findByType("ArmViewer").props; },
    get paragraphs() { return node.root.findAllByType("p").map((item: any) => item.props.children); },
    get modeText() { return node.root.findByType("Tag").props.children; },
    alertDescription: (title: string) => node.root.findAllByType("Alert").find((item: any) => item.props.message === title)?.props.description,
    get alerts() { return node.root.findAllByType("Alert").map((item: any) => item.props.message); },
  };
}

for (const { tool, entry, mode } of [
  { tool: "gp80", entry: "joints", mode: "hold" },
  { tool: "gr80", entry: "tcp", mode: "monitor" },
  { tool: "bare", entry: "tcp", mode: "hold" },
]) {
  test(`parking the ${tool} assembly from ${entry} displays its exact FK targets and submits one move`, async t => {
    const label = tool === "bare" ? "回到默认摆放" : "Return to storage pose";
    const p = panel(t, tool === "bare" ? "zh" : "en");
    const mounted = tool === "bare" ? null : tool === "gr80" ? p.gr80 : p.session.model.tool;
    p.session.model.folded[2] = 3.14;
    p.session.gains.damping = 0.05;
    p.session.limits.jerk = 3;
    p.ipc.raw_arm_session = () => ({ ...p.session, model: { ...p.session.model, tool: mounted } });
    p.status.mode = mode;
    p.status.feedback.q = Array(6).fill(0.2);
    p.status.feedback.preview_seed.q = p.status.feedback.q;
    p.ipc.raw_arm_status = () => ({ ...p.status, feedback: { ...p.status.feedback, tool: mounted ? p.status.feedback.tool : null } });
    const pending = deferred<void>();
    p.ipc.raw_arm_park = () => pending.promise;
    await p.open();
    act(() => {
      p.viewer.onModelReady(true);
      p.entry.onChange(entry);
      if (mounted) {
        p.gripper.setTarget(mounted.open);
        p.gripper.setSettings({ speed: null, acceleration: 3, torque: 140 });
      }
    });
    if (mounted) {
      assert.equal(p.button(label).props.disabled, true);
      act(() => p.gripper.setSettings({ speed: 2, acceleration: 3, torque: 140 }));
    }
    const park = p.button(label);
    assert.equal(park.props.disabled, false);
    act(() => { park.props.onClick(); park.props.onClick(); });
    assert.equal(p.button(label).props.disabled, true);
    await act(async () => { pending.resolve(); });
    assert.equal(p.entry.value, "joints");
    assert.deepEqual(p.jointTargets, [0, -1.57, 1.57, 0, 0, 0]);
    if (mounted) assert.equal(p.gripperTargetInput.value, 0);
    const expectedGripper = mounted && {
      kind: tool, speed: tool === "gp80" ? 0.002 : 2, acceleration: tool === "gp80" ? 0.003 : 3, max_torque_permille: 140,
    };
    assert.deepEqual(p.calls.filter(c => c.command === "raw_arm_park"), [{
      command: "raw_arm_park", args: { gains: p.session.gains, limits: p.session.limits, gripper: expectedGripper },
    }]);
    assert.deepEqual(p.alerts, []);
  });
}

for (const [lang, interrupted, cause, arrived] of [
  ["zh", "轨迹已中断", "轨迹中断原因", "位置保持 · 已到位"],
  ["en", "Trajectory interrupted", "Cause of trajectory interruption", "Position hold · at goal"],
]) {
  test(`a trajectory interruption stays visible through a failed status poll (${lang})`, async t => {
    const p = panel(t, lang);
    let poll!: () => Promise<void>;
    t.mock.method(window, "setTimeout", (callback: () => Promise<void>, delay: number) => {
      if (delay === 50) poll = callback;
      return 1;
    });
    const reason = "CAN node 0x03: TPDO1 position feedback is stale";
    const stationary = { ...p.status, mode: "hold", feedback: { ...p.status.feedback, moving: false, at_goal: true } };
    p.ipc.raw_arm_session = () => p.session;
    p.ipc.raw_arm_status = () => ({ ...stationary, motion_interruption: reason, error: reason });
    await p.open();
    assert.equal(p.modeText, interrupted);
    assert.deepEqual(p.alerts, [cause]);
    assert.equal(p.alertDescription(cause), reason);

    p.ipc.raw_arm_status = () => { throw new Error("status unavailable"); };
    await act(poll);
    assert.equal(p.modeText, interrupted);
    assert.equal(p.alertDescription(cause), reason);
    assert.ok(p.alerts.some((text: string) => text.includes("status unavailable")));

    p.ipc.raw_arm_status = () => stationary;
    await act(poll);
    assert.equal(p.modeText, arrived);
    assert.deepEqual(p.alerts, []);
  });
}

test("parking is unavailable offline, in hand-guiding or recovery, or without measured gripper feedback", async t => {
  const p = panel(t);
  const park = () => p.button("Return to storage pose");
  await p.open();
  act(() => p.viewer.onModelReady(true));
  assert.equal(park().props.disabled, true);
  p.ipc.raw_arm_session = () => p.session;
  for (const mode of ["float", "recovery", "monitor"]) {
    p.status.mode = mode;
    if (mode === "monitor") p.ipc.raw_arm_status = () => ({ ...p.status, feedback: { ...p.status.feedback, tool: null } });
    await p.open();
    act(() => p.viewer.onModelReady(true));
    assert.equal(park().props.disabled, true, mode);
  }
});

test("release can interrupt a park initiated from monitor mode", async t => {
  const p = panel(t);
  const parking = deferred<void>();
  p.ipc.raw_arm_session = () => p.session;
  p.ipc.raw_arm_park = () => parking.promise;
  p.ipc.raw_arm_release = () => undefined;
  await p.open();
  act(() => p.viewer.onModelReady(true));
  await act(async () => { p.button("Return to storage pose").props.onClick(); });
  const release = p.button("Release arm and gripper");
  assert.equal(release.props.disabled, false);
  await act(async () => { release.props.onClick(); });
  await act(async () => { parking.reject(new Error("park interrupted")); });
  assert.deepEqual(p.calls.map(c => c.command).filter(c => !["raw_arm_status", "raw_arm_session"].includes(c)),
    ["raw_arm_park", "raw_arm_release"]);
  assert.deepEqual(p.alerts, []);
});

for (const { name, kind, open, displayPerJoint, commandPerJoint } of [
  { name: "GR80", kind: "gr80", open: -0.266, displayPerJoint: 1, commandPerJoint: 1 },
  { name: "legacy GR80", kind: "gr80", open: 0.6, displayPerJoint: 1, commandPerJoint: 1 },
  { name: "GP80", kind: "gp80", open: 0.04, displayPerJoint: 2000, commandPerJoint: 2 },
]) {
  test(`${name} previews and commands its model's gripper endpoints and midpoint`, async t => {
    const p = panel(t);
    p.session.model.tool = { kind, closed: 0, open, joint: {
      name: kind === "gr80" ? "jaw_joint1" : "finger_joint1", lower: Math.min(0, open), upper: Math.max(0, open),
    } };
    p.ipc.raw_arm_session = () => p.session;
    p.ipc.raw_arm_move_gripper = () => undefined;
    p.status.mode = "hold";
    await p.open();
    const execute = () => act(async () => { p.button("Execute gripper target").props.onClick(); });
    for (const [label, position] of [["Open", open], ["Closed", 0]] as const) {
      act(() => p.button(label).props.onClick());
      assert.equal(p.viewer.previewQ.at(-1), position);
      assert.equal(p.gripperSlider.value, position * displayPerJoint);
      await execute();
    }
    act(() => p.gripperTargetInput.onChange(open * displayPerJoint / 2));
    assert.equal(p.viewer.previewQ.at(-1), open / 2);
    await execute();
    assert.deepEqual(p.calls.filter(c => c.command === "raw_arm_move_gripper").map(c => c.args.motion.target),
      ["open", "closed", { position: open * commandPerJoint / 2 }]);
  });
}

test("GR80 shows the measured overshoot and renders the clamped position", async t => {
  const p = panel(t);
  p.session.model.tool = p.gr80;
  p.ipc.raw_arm_session = () => p.session;
  p.status.feedback.tool = { position: -0.27, model_position: p.gr80.open };
  await p.open();
  assert.ok(p.gripperReadout.includes("-0.270 rad"));
  assert.equal(p.gripperSlider.value, p.gr80.open);
  assert.equal(p.viewer.q.at(-1), p.gr80.open);
  assert.equal(p.viewer.previewQ.at(-1), p.gr80.open);
});

test("manual fault clearing locks the bus controls, reports nodes and leaves the arm offline", async t => {
  const p = panel(t);
  const pending = deferred<number[]>();
  p.ipc.raw_arm_clear_errors = () => pending.promise;
  await p.open();
  const clear = () => p.button("Clear motor errors");
  const connect = () => p.button("Connect and initialize");
  assert.equal(clear().props.disabled, false);
  const before = p.calls.length;
  act(() => { clear().props.onClick(); clear().props.onClick(); connect().props.onClick(); });
  assert.equal(clear().props.loading, true);
  assert.equal(connect().props.disabled, true);
  assert.deepEqual(p.calls.slice(before), [{ command: "raw_arm_clear_errors",
    args: { iface: "can0", dataBitrate: 5000000, installation: p.defaults.installation } }]);
  await act(async () => { pending.resolve([3, 15]); });
  assert.deepEqual(p.successes, ["Cleared motor errors on nodes 0x03, 0x0F"]);
  assert.equal(connect().props.disabled, false);
  p.ipc.raw_arm_clear_errors = () => { throw new Error("node 0x03 is active"); };
  await act(async () => { clear().props.onClick(); });
  assert.ok(p.alerts.some((alert: string) => alert.includes("node 0x03 is active")));
  p.ipc.raw_arm_clear_errors = () => [];
  await act(async () => { clear().props.onClick(); });
  assert.equal(p.successes.at(-1), "No motor errors detected");
  assert.deepEqual(p.alerts, []);
  await act(async () => { connect().props.onClick(); });
  assert.equal(clear().props.disabled, true);
});

for (const { version, foldedJ3, lang } of [
  { version: "current", foldedJ3: 1.57, lang: "zh" },
  { version: "legacy", foldedJ3: 3.14, lang: "en" },
]) {
  test(`folded calibration displays the ${version} model pose and sends its offsets`, async t => {
    const p = panel(t, lang);
    p.session.model.joints[2] = { name: "joint_3", lower: version === "legacy" ? 0 : -1.57, upper: foldedJ3 };
    p.session.model.folded[2] = foldedJ3;
    p.status.feedback.q = [0.125, 0, 0.5, 0, 0, 0];
    const offset = [0.25, 0, 0.25, 0, 0, 0];
    p.ipc.raw_arm_offsets = () => undefined;
    if (version === "legacy") {
      p.session.installation.offset = offset;
      p.ipc.raw_arm_session = () => p.session;
      await p.open();
    } else {
      await p.open();
      act(() => p.settings.change({ ...p.defaults, installation: { ...p.defaults.installation, offset } }));
      await act(async () => { p.button("连接并初始化").props.onClick(); });
    }
    const target = `[0, -1.57, ${foldedJ3}, 0, 0, 0] rad`;
    assert.ok(p.paragraphs.some((text: unknown) => typeof text === "string" && text.includes(target)));
    const button = p.button(lang === "zh" ? "以当前折叠姿态计算六轴零偏" : "Set joint offsets from the current folded pose");
    assert.equal(button.props.disabled, false);
    await act(async () => { button.props.onClick(); });
    assert.deepEqual(p.calls.filter(c => c.command === "raw_arm_offsets").map(c => c.args),
      [{ offsets: [0.125, -1.57, foldedJ3 - 0.25, 0, 0, 0] }]);
  });
}

test("opening starts with source defaults, reconnect keeps edits, and a live session restores its effective settings", async t => {
  const p = panel(t);
  await p.open();
  assert.equal(p.settings.toolKind, "gr80");
  const expected = p.settings.prefs;
  assert.deepEqual(expected.installation.direction, [-1, -1, 1, 1, 1, 1]);
  assert.deepEqual(expected.installation.offset, Array(6).fill(0));
  assert.deepEqual(expected.installation.factor, Array(6).fill(null));
  assert.deepEqual(expected.installation.max_torque_permille, Array(6).fill(null));
  assert.deepEqual(expected.gains, { kp: Array(6).fill(80), kd: Array(6).fill(15), damping: 0.01 });
  assert.equal(expected.installation.finger_m_per_rev, 0.0439822971502571);
  assert.equal(expected.installation.jaw_rad_per_rev, 2.4);
  const edited = { ...expected, gains: { ...expected.gains, damping: 0.2 }, installation: { ...expected.installation, offset: [0.42, 0, 0, 0, 0, 0] } };
  act(() => { p.settings.change(edited); });
  for (const label of ["Connect and initialize", "Disconnect", "Connect and initialize", "Disconnect"]) {
    await act(async () => { p.button(label).props.onClick(); });
  }
  for (const call of p.calls.filter(c => c.command === "raw_arm_connect")) {
    assert.deepEqual(call.args.installation, edited.installation);
    assert.deepEqual(call.args.gains, edited.gains);
  }
  await p.open();
  assert.deepEqual(p.settings.prefs, expected);
  p.ipc.raw_arm_session = () => ({ ...p.session, gains: edited.gains, installation: edited.installation });
  const before = p.calls.length;
  await p.open();
  assert.deepEqual(p.settings.prefs, edited);
  assert.equal(p.settings.toolKind, "gp80");
  assert.deepEqual(p.calls.slice(before).map(c => c.command), ["raw_arm_session", "raw_arm_status"]);
  assert.deepEqual(p.storageCalls, []);
});

test("reconnect retains gripper settings and keeps gravity drafts separate from applied scales", async t => {
  const p = panel(t);
  p.ipc.raw_arm_set_gravity_scale = ({ scale }) => { p.status.gravity_scale = [...scale]; };
  await p.open();
  const applied = [1, 0.8, 1, 1, 1, 1];
  const editedGripper = { speed: 18, acceleration: 24, torque: 150 };
  const gravity = () => p.input("J2 gravity feedforward scale");
  const click = async (label: string) => {
    await act(async () => { p.button(label).props.onClick(); });
  };
  await click("Connect and initialize");
  act(() => { gravity().props.onChange(0.8); p.gripper.setSettings(editedGripper); });
  await click("Apply scales");
  act(() => gravity().props.onChange(1.2));
  await click("Disconnect");
  assert.equal(gravity().props.value, 1.2);
  assert.deepEqual(p.gripper.settings, editedGripper);
  const beforeReconnect = p.calls.length;
  await click("Connect and initialize");
  assert.deepEqual(p.calls.slice(beforeReconnect).map(c => c.command), ["raw_arm_connect", "raw_arm_status"]);
  assert.deepEqual(p.calls[beforeReconnect].args.gravityScale, applied);
  assert.equal(gravity().props.value, 1.2);
  assert.equal(p.button("Apply scales").props.disabled, false);
  assert.deepEqual(p.gripper.settings, editedGripper);
  await click("Disconnect");
  await p.open();
  assert.deepEqual(p.gripper.settings, { speed: 0.3, acceleration: 0.6, torque: 120 });
  assert.equal(gravity().props.value, 1);
});

test("J3 reread updates only its row and a failed retry retains the last valid factor", async t => {
  const p = panel(t);
  p.session.factory[2] = { state: "error", error: "timeout", last_valid: null };
  p.ipc.raw_arm_session = () => p.session;
  await p.open();
  assert.equal(p.button("Hold current pose").props.disabled, true);
  const started = deferred<FactoryReading>();
  p.ipc.raw_arm_reread_factory_calibration = () => started.promise;
  await act(async () => { p.button("J3 reread calibration").props.onClick(); });
  assert.equal(p.button("J3 reread calibration").props.loading, true);
  assert.equal(p.button("J4 reread calibration").props.loading, false);
  await act(async () => { started.resolve({ state: "valid", factor: 0.85 }); });
  assert.deepEqual(p.settings.factory[2], { state: "valid", factor: 0.85 });
  assert.deepEqual(p.settings.factory[3], { state: "valid", factor: 1 });
  assert.equal(p.button("Hold current pose").props.disabled, false);
  p.ipc.raw_arm_reread_factory_calibration = () => ({ state: "error", error: "timeout", last_valid: 0.85 });
  await act(async () => { p.button("J3 reread calibration").props.onClick(); });
  assert.equal(p.button("Hold current pose").props.disabled, false);
  assert.deepEqual(p.calls.filter(c => c.command === "raw_arm_reread_factory_calibration").map(c => c.args), [{ nodeId: 3 }, { nodeId: 3 }]);
});

test("an outstanding gripper request allows braking and release, including while brake is pending", async t => {
  const p = panel(t);
  p.ipc.raw_arm_session = () => p.session;
  p.status.mode = "hold";
  const gripper = deferred<void>(), brake = deferred<void>();
  p.ipc.raw_arm_move_gripper = () => gripper.promise;
  p.ipc.raw_arm_stop = () => brake.promise;
  p.ipc.raw_arm_release = () => { p.status.mode = "monitor"; };
  await p.open();
  await act(async () => { p.gripper.move({}); });
  assert.equal(p.button("Brake and hold").props.disabled, false);
  await act(async () => { p.button("Brake and hold").props.onClick(); });
  const release = p.button("Release arm and gripper");
  assert.equal(release.props.disabled, false);
  await act(async () => { release.props.onClick(); release.props.onClick(); });
  await act(async () => { brake.reject(new Error("obsolete brake")); gripper.reject(new Error("obsolete gripper")); });
  assert.deepEqual(p.calls.filter(c => ["raw_arm_move_gripper", "raw_arm_stop", "raw_arm_release"].includes(c.command)).map(c => c.command),
    ["raw_arm_move_gripper", "raw_arm_stop", "raw_arm_release"]);
  assert.deepEqual(p.alerts, []);
  assert.equal(p.button("Release arm and gripper").props.disabled, true);
});
