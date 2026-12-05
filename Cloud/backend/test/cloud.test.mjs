import test from "node:test";
import assert from "node:assert/strict";
import { randomUUID } from "node:crypto";
import { readFileSync } from "node:fs";
import { once } from "node:events";
import { setTimeout as sleep } from "node:timers/promises";
import WebSocket from "ws";
import { Simulator } from "../tools/simulator.mjs";
import { jpeg, readFrame, parse } from "../dist/protocol.js";
import { config } from "../dist/config.js";
import { start, wait, env, origin, key, password } from "./support.mjs";
async function setup(t, opts) {
  const a = await start(opts);
  t.after(() => a.close());
  return a;
}
async function rejected(url, protocol, headers) {
  const ws = new WebSocket(url, protocol, { headers });
  ws.on("error", () => {});
  const [, res] = await once(ws, "unexpected-response");
  res.resume();
  res.destroy();
  assert.equal(res.statusCode, 403);
}
test("video must authenticate, bind to the live control epoch and cannot carry commands", async (t) => {
  const a = await setup(t);
  const headers = { "X-Device-ID": env.DEVICE_ID, Authorization: "Bearer " + key };
  await rejected(a.url + "/ws/device/video", undefined, { ...headers, "X-Device-Session": randomUUID() });
  const ctl = new WebSocket(a.url + "/ws/device", { headers: { ...headers, "X-V01-Video": "separate" } });
  t.after(() => ctl.terminate());
  const [welcome] = await once(ctl, "message"),
    id = JSON.parse(welcome).device;
  ctl.send(JSON.stringify({ v: 1, type: "hello", device: id }));
  await wait(() => a.relay.acceptsMedia(id));
  await rejected(a.url + "/ws/device/video", undefined, {
    ...headers,
    Authorization: "Bearer wrong",
    "X-Device-Session": id,
  });
  const media = new WebSocket(a.url + "/ws/device/video", {
    headers: { ...headers, "X-Device-Session": id },
  });
  await once(media, "open");
  await rejected(a.url + "/ws/device/video", undefined, { ...headers, "X-Device-Session": id });
  media.send(JSON.stringify({ v: 1, type: "hello", device: id }));
  const [code] = await once(media, "close");
  assert.equal(code, 1008);
  assert.equal(ctl.readyState, WebSocket.OPEN);
  assert.equal(a.relay.device.id, id);
});

test("required configuration, secure origin, distinct roles and bounded timings", () => {
  for (const patch of [
    { DEVICE_TOKEN: "" },
    { FRONTEND_ORIGIN: "*" },
    { NODE_ENV: "production" },
    { VIEWER_USER: "operator" },
    { VIDEO_FPS: "200" },
  ])
    assert.throws(() => config({ ...env, ...patch }));
});
test("offline health and ready, CORS, CSRF, invalid login and production session flags", async (t) => {
  const a = await setup(t, { production: true });
  for (const path of ["/health", "/ready"])
    assert.deepEqual(await (await fetch(a.base + path)).json(), { ok: true });
  assert.equal(
    (await a.post("login", { username: "operator", password }, {}, { Origin: "https://wrong.example" }))
      .status,
    403,
  );
  assert.equal((await a.post("login", { username: "operator", password: "bad" })).status, 401);
  assert.equal((await a.post("login", { username: "invalid", password })).status, 401);
  assert.equal((await a.post("login", { password })).status, 400);
  const r = await a.post("login", { username: "viewer", password });
  assert.equal(r.status, 200);
  assert.equal((await r.json()).role, "viewer");
  assert.equal(r.headers.get("access-control-allow-origin"), origin);
  assert.match(r.headers.get("set-cookie"), /__Host-v01=.+HttpOnly; SameSite=Strict; Max-Age=\d+; Secure/);
  assert.equal((await a.post("ws-ticket")).status, 401);
  assert.equal((await a.post("logout", {}, "", { "Content-Type": "text/plain" })).status, 415);
});
test("login attempts rate limited", async (t) => {
  const a = await setup(t);
  for (let i = 0; i < 20; i++) await a.post("login", { username: "invalid", password: "bad" });
  assert.equal((await a.post("login", { username: "operator", password })).status, 429);
});
test("session expiry and logout invalidate access", async (t) => {
  const a = await setup(t, { sessionMs: 150 }),
    c = await a.viewer();
  await wait(() => c.ws.readyState === 3);
  assert.equal((await a.post("ws-ticket", {}, c.cookie)).status, 401);
  const cookie = await a.login();
  assert.equal((await a.post("logout", {}, cookie)).status, 200);
  assert.equal((await a.post("ws-ticket", {}, cookie)).status, 401);
});
test("reused ticket, wrong origin, missing cookie and invalid device credentials", async (t) => {
  const a = await setup(t),
    c = await a.viewer(),
    url = a.url + "/ws/browser",
    proto = "v01." + c.ticket;
  await rejected(url, proto, { Cookie: c.cookie, Origin: origin });
  const { ticket } = await (await a.post("ws-ticket", {}, c.cookie)).json();
  await rejected(url, "v01." + ticket, { Cookie: c.cookie, Origin: "https://invalid.example" });
  await rejected(url, "v01." + ticket, { Origin: origin });
  await rejected(a.url + "/ws/device", [], { "X-Device-ID": env.DEVICE_ID, Authorization: "Bearer bad" });
});
test("ticket expires unused", async (t) => {
  const a = await setup(t),
    cookie = await a.login();
  const { ticket } = await (await a.post("ws-ticket", {}, cookie)).json();
  await sleep(10025);
  await rejected(a.url + "/ws/browser", "v01." + ticket, { Cookie: cookie, Origin: origin });
});
test("binary JPEG dimensions, header, bounds and malformed protocol", () => {
  const f = readFileSync(new URL("../tools/frame.jpg", import.meta.url)),
    hdr = Buffer.alloc(28),
    id = randomUUID();
  hdr.writeUInt32BE(0x564a0100);
  Buffer.from(id.replaceAll("-", ""), "hex").copy(hdr, 4);
  hdr.writeUInt32BE(1, 20);
  assert.ok(jpeg(f));
  assert.ok(readFrame(Buffer.concat([hdr, f]), id, f.length));
  assert.ok(!readFrame(Buffer.concat([hdr, f]), randomUUID(), f.length));
  assert.ok(!readFrame(Buffer.concat([hdr, f]), id, f.length - 1));
  assert.ok(!jpeg(f.subarray(0, -2)));
  assert.ok(!jpeg(Buffer.alloc(32)));
  assert.throws(() => parse(Buffer.from('{"v":2,"type":"move"}')));
  assert.throws(() => parse(Buffer.alloc(2049)));
});
test("oversized or malformed HTTP request has no side effects", async (t) => {
  const a = await setup(t);
  assert.equal((await a.post("login", { username: "viewer", password: "x".repeat(2000) })).status, 413);
  const bad = await fetch(a.base + "/api/auth/login", {
    method: "POST",
    headers: { Origin: origin, "Content-Type": "application/json" },
    body: "{",
  });
  assert.equal(bad.status, 400);
  assert.equal((await a.post("ws-ticket")).status, 401);
});
test("both accounts receive fresh frames without Central; pressure, loss, reconnect and logout", async (t) => {
  const a = await setup(t),
    sim = new Simulator(a.url + "/ws/device", env.DEVICE_ID, key);
  t.after(() => sim.close());
  await wait(() => sim.device);
  assert.equal(sim.demand, false);
  const first = await a.viewer("viewer"),
    second = await a.viewer("operator");
  await wait(() => first.frames > 1 && second.frames > 1);
  const slow = [...a.relay.viewers].find((v) => v.auth !== undefined);
  Object.defineProperty(slow.ws, "bufferedAmount", { configurable: true, value: 2000 });
  const before = first.frames,
    other = second.frames;
  await wait(() => second.frames > other + 2);
  assert.equal(first.frames, before);
  delete slow.ws.bufferedAmount;
  const old = sim.device;
  sim.close();
  await wait(() => !a.relay.device);
  sim.connect();
  await wait(() => sim.device && sim.device !== old && first.frames > before);
  for (const client of [first, second]) await a.post("logout", {}, client.cookie);
  await wait(() => !sim.demand);
  assert.equal(a.relay.viewers.size, 0);
});
test("both account types reject retired requests; the camera receives only monitoring messages", async (t) => {
  const a = await setup(t),
    sim = new Simulator(a.url + "/ws/device", env.DEVICE_ID, key);
  t.after(() => sim.close());
  for (const role of ["viewer", "operator"]) {
    const cookie = await a.login(role);
    for (const type of ["acquire", "release", "renew", "move", "stop", "control_open"]) {
      const c = await a.viewer(role, cookie);
      const closed = once(c.ws, "close");
      c.send(type, { x: 0, y: 0 });
      assert.equal((await closed)[0], 1008);
    }
  }
  assert.ok(sim.types.every((t) => ["welcome", "challenge", "demand"].includes(t)));
});
test("invalid nonce and duplicate sequence do not publish", async (t) => {
  const a = await setup(t),
    s = new Simulator(a.url + "/ws/device", env.DEVICE_ID, key);
  t.after(() => s.close());
  const c = await a.viewer();
  await wait(() => c.frames > 0);
  clearInterval(s.timer);
  const count = c.frames;
  s.ws.send(s.frame(s.seq, s.nonce));
  s.ws.send(s.frame(s.seq + 1, 0));
  await sleep(250);
  assert.equal(c.frames, count);
});
