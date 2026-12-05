import { pathToFileURL } from "node:url";
import { readFileSync } from "node:fs";
import WebSocket from "ws";
const picture = readFileSync(new URL("./frame.jpg", import.meta.url));
export class Simulator {
  constructor(url, id, key) {
    if (!["127.0.0.1", "localhost", "[::1]"].includes(new URL(url).hostname))
      throw Error("Local simulator only");
    this.url = url;
    this.id = id;
    this.key = key;
    this.types = [];
    this.connect();
  }
  connect() {
    this.device = "";
    this.demand = false;
    this.nonce = 0;
    this.seq = 0;
    this.next = 0;
    this.ws = new WebSocket(this.url, {
      headers: { "X-Device-ID": this.id, Authorization: "Bearer " + this.key },
    });
    this.ws.on("error", () => {});
    this.ws.on("message", (b) => {
      const m = JSON.parse(b);
      this.types.push(m.type);
      if (this.types.length > 100) this.types.shift();
      if (m.type === "welcome") {
        this.device = m.device;
        this.send("hello");
      }
      if (m.type === "demand") {
        this.demand = m.enabled;
        this.fps = m.fps;
      }
      if (m.type === "challenge") {
        this.nonce = m.challenge;
        this.send("heartbeat", { challenge: m.challenge });
      }
    });
    this.timer = setInterval(() => {
      if (this.demand && this.nonce && this.ws.readyState === WebSocket.OPEN && Date.now() >= this.next) {
        this.ws.send(this.frame(++this.seq, this.nonce));
        this.next = Date.now() + 1000 / this.fps;
      }
    }, 10);
  }
  send(type, body = {}) {
    this.ws.send(JSON.stringify({ v: 1, type, device: this.device, ...body }));
  }
  frame(seq, nonce) {
    const h = Buffer.alloc(28);
    h.writeUInt32BE(0x564a0100);
    Buffer.from(this.device.replaceAll("-", ""), "hex").copy(h, 4);
    h.writeUInt32BE(seq, 20);
    h.writeUInt32BE(nonce, 24);
    return Buffer.concat([h, picture]);
  }
  close() {
    clearInterval(this.timer);
    this.ws.terminate();
  }
}
if (process.argv[1] && pathToFileURL(process.argv[1]).href === import.meta.url) {
  if (process.env.NODE_ENV === "production") throw Error("Local development only");
  const s = new Simulator(
    process.env.SIM_URL ?? "ws://localhost:3000/ws/device",
    process.env.DEVICE_ID,
    process.env.DEVICE_TOKEN,
  );
  process.once("SIGINT", () => s.close());
}
