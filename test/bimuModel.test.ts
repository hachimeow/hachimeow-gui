import assert from "node:assert/strict";
import test from "node:test";
import {
  appendBimuPoint,
  hex32,
  isBimu,
  isImuCandidate,
} from "../src/bimuModel.ts";
import type { BimuState } from "../src/bimuModel.ts";
import type { MotorInfo } from "../src/types.ts";
function device(
  node = 31,
  vendor = 0x6865786d,
  product = 0x62696d75,
): MotorInfo {
  return {
    node_id: node,
    device_type: "unknown",
    identity: {
      node_id: node,
      vendor_id: vendor,
      product_code: product,
      revision_number: 0,
      serial_number: 1,
      product_name: null,
    },
  } as MotorInfo;
}
function state(counter = 1, session_id = 1, host_valid = true): BimuState {
  return { session_id, raw: { counter }, host_valid } as BimuState;
}
test("HPM bimu uses exact 1018 identity, including hardware 1.1 classified as unknown by old registry", () => {
  assert.equal(isBimu(device()), true);
  assert.equal(isImuCandidate(device()), true);
  assert.equal(isBimu(device(31, 0x6865786d, 0x67736361)), false);
  assert.equal(isImuCandidate(device(31, 0, 0)), false);
  assert.equal(isBimu({ identity: null }), false);
});
test("IMU list keeps old IMU routing and rejects reserved / invalid nodes", () => {
  for (const node of [0, 100, 101, 128])
    assert.equal(isImuCandidate(device(node)), false);
  assert.equal(
    isImuCandidate({ ...device(20, 0, 0), device_type: "imu" }),
    true,
  );
  assert.equal(
    isImuCandidate({ ...device(20, 0, 0), device_type: "cia402_motor" }),
    false,
  );
});
test("chart deduplicates samples but records freshness transitions", () => {
  let h = appendBimuPoint([], state(), 0);
  assert.equal(appendBimuPoint(h, state(), 10), h);
  h = appendBimuPoint(h, state(1, 1, false), 300);
  assert.equal(h.length, 2);
  h = appendBimuPoint(h, state(2), 310);
  assert.equal(h.length, 3);
});
test("new session clears history, chart stays bounded, hex preserves unsigned serial", () => {
  let h = appendBimuPoint([], state(), 0);
  h = appendBimuPoint(h, state(2), 61_000);
  assert.equal(h.length, 1);
  h = appendBimuPoint(h, state(1, 2), 61_001);
  assert.equal(h.length, 1);
  for (let i = 0; i < 2000; i++)
    h = appendBimuPoint(h, state(i, 2), 62_000 + i);
  assert.equal(h.length, 1500);
  assert.equal(hex32(0xffffffff), "FFFFFFFF");
  assert.equal(hex32(0x13a9cdfe), "13A9CDFE");
});
