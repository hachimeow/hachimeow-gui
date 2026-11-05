import assert from "node:assert/strict";
import test from "node:test";
import { isOfficialFirmwareSource, firmwareSourceCopy } from "../src/firmwareSource.ts";
test("only the backend R2 origin bypasses the non-Cloudflare warning", () => {
  assert.equal(isOfficialFirmwareSource("r2"), true);
  for (const source of ["local", "cloudflare", "R2", "https://example.com", undefined]) assert.equal(isOfficialFirmwareSource(source), false);
});
test("source warning provides an explicit proceed action in both languages", () => {
  for (const language of ["zh", "en"] as const) {
    const copy=firmwareSourceCopy(language);
    assert.ok(copy.title.includes("Cloudflare"));assert.ok(copy.detail.length>30);assert.ok(copy.proceed.length>5);
  }
});
