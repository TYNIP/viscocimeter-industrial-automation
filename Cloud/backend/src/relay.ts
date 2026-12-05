import { randomInt } from "node:crypto";
import WebSocket from "ws";
import type { Config } from "./config.js";
import { fields, integer, parse, readFrame, uuid } from "./protocol.js";

type Viewer = { ws: WebSocket; auth: string; subscribed: boolean; pong: number; slow: number };
type Camera = {
  ws: WebSocket;
  id: string;
  hello: boolean;
  heartbeat: number;
  seq: number;
  separate: boolean;
  media?: WebSocket;
};
const now = () => performance.now();

function send(ws: WebSocket, type: string, data: object) {
  if (ws.readyState !== WebSocket.OPEN) return;
  if (ws.bufferedAmount > 65536) {
    ws.terminate();
    return;
  }
  ws.send(JSON.stringify({ v: 1, type, ...data }));
}
function listen(ws: WebSocket, limit: number, accept: (data: Buffer, binary: boolean) => void) {
  let start = now(),
    count = 0;
  ws.on("error", () => {
    if (ws.readyState === WebSocket.OPEN) ws.terminate();
  });
  ws.on("message", (raw, binary) => {
    if (ws.readyState !== WebSocket.OPEN) return;
    if (now() - start >= 1000) {
      start = now();
      count = 0;
    }
    try {
      if (++count > limit) throw Error();
      accept(raw as Buffer, binary);
    } catch {
      ws.close(1008, "invalid_message");
    }
  });
}

export class Relay {
  readonly viewers = new Set<Viewer>();
  device?: Camera;
  private nonces = new Map<number, number>();
  private timer: NodeJS.Timeout;
  private demanded = false;
  private nextFrame = 0;
  private since = now();
  private frames = 0;
  private bytes = 0;
  private ages = 0;
  constructor(
    readonly cfg: Config,
    readonly alive: (id: string) => boolean,
  ) {
    this.timer = setInterval(() => this.tick(), 150);
  }
  log(event: string, detail?: string) {
    if (this.cfg.log === "info") console.info(JSON.stringify({ event, detail }));
  }
  private demand() {
    const enabled = [...this.viewers].some((v) => v.subscribed && this.alive(v.auth));
    if (enabled === this.demanded) return;
    this.demanded = enabled;
    if (this.device?.hello) send(this.device.ws, "demand", { enabled, fps: this.cfg.fps });
  }
  private session(ws: WebSocket) {
    send(ws, "camera", { device: this.device?.hello ? this.device.id : null, videoMs: this.cfg.videoMs });
  }
  private announce() {
    for (const v of this.viewers) this.session(v.ws);
  }
  private tick() {
    const t = now(),
      d = this.device;
    for (const [nonce, at] of this.nonces) if (t - at >= this.cfg.heartbeatMs) this.nonces.delete(nonce);
    if (d && t - d.heartbeat > this.cfg.heartbeatMs) d.ws.terminate();
    else if (d?.hello) {
      const challenge = randomInt(1, 0x100000000);
      this.nonces.set(challenge, t);
      send(d.ws, "challenge", { challenge });
    }
    for (const v of this.viewers) {
      if (!this.alive(v.auth) || t - v.pong > 15000) this.remove(v);
      else if (t - v.pong > 5000 && v.ws.readyState === WebSocket.OPEN) v.ws.ping();
    }
    if (t - this.since >= 30000) {
      this.log(
        "video_metrics",
        `ms=${Math.round(t - this.since)} frames=${this.frames} bytes=${this.bytes} meanAgeMs=${this.frames ? Math.round(this.ages / this.frames) : 0}`,
      );
      this.frames = this.bytes = this.ages = 0;
      this.since = t;
    }
  }
  private frame(d: Camera, data: Buffer) {
    if (this.device !== d || !d.hello) throw Error();
    const f = readFrame(data, d.id, this.cfg.frameLimit);
    if (!f) throw Error();
    const t = now(),
      age = t - (this.nonces.get(f.challenge) ?? -Infinity);
    if (!this.demanded || f.seq <= d.seq || age >= this.cfg.videoMs) return;
    d.seq = f.seq;
    const period = 1000 / this.cfg.fps;
    if (t < this.nextFrame - period / 2) return;
    this.nextFrame = Math.max(t, this.nextFrame) + period;
    ++this.frames;
    this.bytes += data.length - 28;
    this.ages += age;
    for (const v of this.viewers) {
      if (!v.subscribed || !this.alive(v.auth) || v.ws.readyState !== WebSocket.OPEN) continue;
      if (v.ws.bufferedAmount) {
        if (!v.slow) v.slow = t;
        else if (t - v.slow > 2000) this.remove(v);
      } else {
        v.slow = 0;
        v.ws.send(data);
      }
    }
  }
  // Already-installed cameras can publish their JPEG stream on a session-bound media socket.
  acceptsMedia(id: unknown) {
    const d = this.device;
    return !!d?.separate && d.hello && !d.media && id === d.id;
  }
  attachMedia(ws: WebSocket, id: string) {
    const d = this.device;
    if (!d || !this.acceptsMedia(id)) {
      ws.close(1008);
      return;
    }
    d.media = ws;
    listen(ws, 32, (b, binary) => {
      if (!binary || d.media !== ws) throw Error();
      this.frame(d, b);
    });
    ws.on("close", () => {
      if (d.media === ws) d.media = undefined;
    });
  }
  attachDevice(ws: WebSocket, separate = false) {
    this.device?.media?.terminate();
    this.device?.ws.terminate();
    const d: Camera = { ws, id: uuid(), hello: false, heartbeat: now(), seq: 0, separate };
    this.device = d;
    this.nonces.clear();
    this.nextFrame = 0;
    this.announce();
    send(ws, "welcome", { device: d.id });
    listen(ws, 60, (b, binary) => {
      if (this.device !== d) return;
      if (binary) {
        if (separate) throw Error();
        this.frame(d, b);
        return;
      }
      const m = parse(b);
      if (m.device !== d.id) throw Error();
      if (!d.hello) {
        if (m.type !== "hello" || !fields(m, "device")) throw Error();
        d.hello = true;
        this.announce();
        send(ws, "demand", { enabled: this.demanded, fps: this.cfg.fps });
        return;
      }
      if (
        m.type === "heartbeat" &&
        fields(m, "device", "challenge") &&
        integer(m.challenge, 1) &&
        now() - (this.nonces.get(m.challenge) ?? -Infinity) < this.cfg.heartbeatMs
      ) {
        d.heartbeat = now();
        return;
      }
      // Older authenticated cameras also emit unsolicited instrument status. Discard it.
      if (separate && m.type === "status") return;
      throw Error();
    });
    ws.on("close", () => {
      if (this.device === d) {
        this.device = undefined;
        d.media?.terminate();
        this.nonces.clear();
        this.announce();
      }
    });
  }
  attachViewer(ws: WebSocket, auth: string) {
    const v: Viewer = { ws, auth, subscribed: false, pong: now(), slow: 0 };
    this.viewers.add(v);
    this.session(ws);
    ws.on("pong", () => {
      v.pong = now();
    });
    listen(ws, 12, (b, binary) => {
      if (binary || !this.alive(auth)) throw Error();
      const m = parse(b);
      if (m.type !== "subscribe" || !fields(m, "enabled") || typeof m.enabled !== "boolean") throw Error();
      v.subscribed = m.enabled;
      this.demand();
    });
    ws.on("close", () => {
      this.viewers.delete(v);
      this.demand();
    });
  }
  private remove(v: Viewer) {
    this.viewers.delete(v);
    v.ws.terminate();
    this.demand();
  }
  logout(auth: string) {
    for (const v of this.viewers) if (v.auth === auth) this.remove(v);
  }
  close() {
    clearInterval(this.timer);
    for (const v of this.viewers) this.remove(v);
    this.device?.media?.terminate();
    this.device?.ws.terminate();
  }
}
