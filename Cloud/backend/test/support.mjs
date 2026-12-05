import { scryptSync, randomBytes } from "node:crypto";
import { once } from "node:events";
import { setTimeout as sleep } from "node:timers/promises";
import WebSocket from "ws";
import { application } from "../dist/server.js";
import { config } from "../dist/config.js";
export const origin = "http://localhost:5173";
export const password = randomBytes(18).toString("hex"),
  key = randomBytes(32).toString("base64url"),
  salt = randomBytes(16);
const hash = "s1:" + salt.toString("hex") + ":" + scryptSync(password, salt, 64).toString("hex");
export const env = {
  NODE_ENV: "test",
  FRONTEND_ORIGIN: origin,
  DEVICE_ID: "test-camera",
  DEVICE_TOKEN: key,
  VIEWER_USER: "viewer",
  OPERATOR_USER: "operator",
  VIEWER_HASH: hash,
  OPERATOR_HASH: hash,
  LOG_LEVEL: "error",
};
export async function wait(check, ms = 4000) {
  const end = performance.now() + ms;
  while (performance.now() < end) {
    const v = check();
    if (v) return v;
    await sleep(10);
  }
  throw Error("Timeout: " + String(check));
}
export async function start(opts = {}) {
  const cfg = { ...config(env), ...opts },
    app = application(cfg);
  app.server.listen(0, "127.0.0.1");
  await once(app.server, "listening");
  return { ...app, cfg, ...clients("http://127.0.0.1:" + app.server.address().port) };
}
export function clients(base, allowedOrigin = origin) {
  const url = base.replace("http", "ws");
  const post = (route, data = {}, cookie = "", extra = {}) =>
    fetch(base + "/api/auth/" + route, {
      method: "POST",
      headers: { Origin: allowedOrigin, Cookie: cookie, "Content-Type": "application/json", ...extra },
      body: JSON.stringify(data),
    });
  const login = async (role = "operator") => {
    const res = await post("login", { username: role, password });
    if (res.status !== 200) throw Error("Login " + res.status);
    return res.headers.get("set-cookie").split(";")[0];
  };
  const viewer = async (role = "operator", existingCookie) => {
    const cookie = existingCookie ?? (await login(role)),
      { ticket } = await (await post("ws-ticket", {}, cookie)).json();
    const ws = new WebSocket(url + "/ws/browser", "v01." + ticket, {
      headers: { Origin: allowedOrigin, Cookie: cookie },
    });
    const client = {
      ws,
      cookie,
      ticket,
      history: [],
      frame: 0,
      frames: 0,
      state: {},
      send(type, data = {}) {
        ws.send(JSON.stringify({ v: 1, type, ...data }));
      },
    };
    ws.on("error", () => {});
    ws.on("message", (data, binary) => {
      if (binary) {
        client.frames++;
        client.frame = data.readUInt32BE(20);
        return;
      }
      const m = JSON.parse(data);
      if (m.type === "camera") client.state = m;
      else client.history.push(m);
    });
    await once(ws, "open");
    client.send("subscribe", { enabled: true });
    return client;
  };
  return { base, url, post, login, viewer };
}
