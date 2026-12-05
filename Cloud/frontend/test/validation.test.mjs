import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
test("monitor exposes only subscribe on the browser socket", () => {
  const src = readFileSync(new URL("../src/link.ts", import.meta.url), "utf8");
  assert.doesNotMatch(src, /["'](?:move|stop|acquire|release|renew)["']/);
  assert.match(src, /type:\s*"subscribe"/);
});
