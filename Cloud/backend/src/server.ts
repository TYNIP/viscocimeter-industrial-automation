import { createServer, type IncomingMessage } from "node:http";
import { createHash, timingSafeEqual } from "node:crypto";
import { WebSocketServer } from "ws";
import { passwordMatches, token, type Config, type Role } from "./config.js";
import { Relay } from "./relay.js";
type Session = { role: Role; name: string; expires: number };
const same = (a: string, b: string) =>
  timingSafeEqual(createHash("sha256").update(a).digest(), createHash("sha256").update(b).digest());
export function application(cfg: Config) {
  const sessions = new Map<string, Session>(),
    tickets = new Map<string, { auth: string; expires: number }>();
  const attempts = new Map<string, { count: number; until: number }>();
  const cookieName = cfg.production ? "__Host-v01" : "v01";
  const cookie = (r: IncomingMessage) =>
    r.headers.cookie
      ?.split(";")
      .map((s) => s.trim())
      .find((s) => s.startsWith(cookieName + "="))
      ?.slice(cookieName.length + 1) ?? "";
  const live = (id: string) => (sessions.get(id)?.expires ?? 0) > performance.now();
  const relay = new Relay(cfg, live);
  const ws = new WebSocketServer({
    noServer: true,
    perMessageDeflate: false,
    maxPayload: cfg.frameLimit + 28,
  });
  const prune = () => {
    const t = performance.now();
    for (const [id, s] of sessions)
      if (s.expires <= t) {
        sessions.delete(id);
        relay.logout(id);
      }
    for (const [key, x] of tickets) if (x.expires <= t || !live(x.auth)) tickets.delete(key);
    for (const [key, x] of attempts) if (x.until <= t) attempts.delete(key);
  };
  const sweep = setInterval(prune, 1000);
  let hashing = 0,
    closing = false;
  const server = createServer(
    { maxHeaderSize: 8192, requestTimeout: 5000, headersTimeout: 5000 },
    async (req, res) => {
      const reply = (code: number, body: object) => {
        res.writeHead(code);
        res.end(JSON.stringify(body));
      };
      res.setHeader("Content-Type", "application/json");
      res.setHeader("Cache-Control", "no-store");
      res.setHeader("X-Content-Type-Options", "nosniff");
      res.setHeader("Vary", "Origin");
      try {
        if (req.method === "GET" && (req.url === "/health" || req.url === "/ready"))
          return reply(closing ? 503 : 200, { ok: !closing });
        if (req.headers.origin !== cfg.origin) return reply(403, { error: "origin" });
        res.setHeader("Access-Control-Allow-Origin", cfg.origin);
        res.setHeader("Access-Control-Allow-Credentials", "true");
        if (req.method === "OPTIONS") {
          res.setHeader("Access-Control-Allow-Methods", "GET, POST");
          res.setHeader("Access-Control-Allow-Headers", "Content-Type");
          res.writeHead(204);
          res.end();
          return;
        }
        const id = cookie(req),
          s = live(id) ? sessions.get(id) : undefined;
        if (req.method === "GET" && req.url === "/api/auth/session")
          return s ? reply(200, { name: s.name, role: s.role }) : reply(401, { error: "sign_in" });
        if (
          req.method !== "POST" ||
          !["/api/auth/login", "/api/auth/logout", "/api/auth/ws-ticket"].includes(req.url ?? "")
        )
          return reply(404, { error: "route" });
        if (req.headers["content-type"]?.split(";")[0] !== "application/json")
          return reply(415, { error: "content_type" });
        const chunks: Buffer[] = [];
        let size = 0;
        for await (const chunk of req) {
          size += chunk.length;
          if (size > 1024) return reply(413, { error: "size" });
          chunks.push(chunk);
        }
        const body = JSON.parse(Buffer.concat(chunks).toString("utf8"));
        if (!body || typeof body !== "object" || Array.isArray(body)) return reply(400, { error: "body" });
        const setCookie = (value: string, age: number) =>
          res.setHeader(
            "Set-Cookie",
            cookieName +
              "=" +
              value +
              "; Path=/; HttpOnly; SameSite=Strict; Max-Age=" +
              age +
              (cfg.production ? "; Secure" : ""),
          );
        if (req.url === "/api/auth/login") {
          if (
            Object.keys(body).length !== 2 ||
            typeof body.username !== "string" ||
            body.username.length > 64 ||
            typeof body.password !== "string" ||
            Buffer.byteLength(body.password) > 256
          )
            return reply(400, { error: "credentials" });
          const t = performance.now(),
            key = req.socket.remoteAddress ?? "local";
          let bucket = attempts.get(key);
          if (!bucket || bucket.until <= t) {
            if (attempts.size >= 256 && !bucket) return reply(429, { error: "busy" });
            bucket = { until: t + 60000, count: 0 };
            attempts.set(key, bucket);
          }
          if (hashing >= 4 || ++bucket.count > 20) return reply(429, { error: "try_later" });
          const acc = cfg.accounts.find((x) => x.name === body.username);
          hashing++;
          let valid = false;
          try {
            valid = await passwordMatches(body.password, (acc ?? cfg.accounts[0]).hash);
          } finally {
            hashing--;
          }
          if (!valid || !acc) return reply(401, { error: "invalid_credentials" });
          if (sessions.size >= 128) return reply(503, { error: "busy" });
          if (s) {
            sessions.delete(id);
            relay.logout(id);
          }
          const auth = token();
          sessions.set(auth, { name: acc.name, role: acc.role, expires: t + cfg.sessionMs });
          setCookie(auth, Math.floor(cfg.sessionMs / 1000));
          return reply(200, { name: acc.name, role: acc.role });
        }
        if (Object.keys(body).length) return reply(400, { error: "body" });
        if (!s) return reply(401, { error: "sign_in" });
        if (req.url === "/api/auth/logout") {
          sessions.delete(id);
          relay.logout(id);
          setCookie("", 0);
          return reply(200, { ok: true });
        }
        if (tickets.size >= 256) return reply(429, { error: "busy" });
        const ticket = token();
        tickets.set(ticket, { auth: id, expires: performance.now() + 10000 });
        return reply(200, { ticket });
      } catch {
        if (!res.headersSent) reply(400, { error: "invalid_request" });
        else res.end();
      }
    },
  );
  server.maxConnections = 160;
  server.keepAliveTimeout = 5000;
  server.setTimeout(10000, (s) => s.destroy());
  server.on("upgrade", (req, socket, head) => {
    const reject = () => {
      socket.end("HTTP/1.1 403 Forbidden\r\nConnection: close\r\nContent-Length: 0\r\n\r\n");
    };
    if (closing || req.method !== "GET") return reject();
    if (
      (req.url === "/ws/device" || req.url === "/ws/device/video") &&
      !req.headers.origin &&
      req.headers["x-device-id"] === cfg.deviceId &&
      same(req.headers.authorization ?? "", "Bearer " + cfg.deviceKey)
    ) {
      if (req.url === "/ws/device/video") {
        const id = req.headers["x-device-session"];
        if (typeof id !== "string" || !relay.acceptsMedia(id)) return reject();
        ws.handleUpgrade(req, socket, head, client => relay.attachMedia(client, id));
      } else ws.handleUpgrade(req, socket, head, client => relay.attachDevice(client, req.headers["x-v01-video"] === "separate"));
      return;
    }
    if (req.url !== "/ws/browser" || req.headers.origin !== cfg.origin || relay.viewers.size >= 32)
      return reject();
    const id = cookie(req),
      protocol = req.headers["sec-websocket-protocol"] ?? "";
    if (!/^v01\.[\w-]{32}$/.test(protocol)) return reject();
    const key = protocol.slice(4),
      t = tickets.get(key);
    const session = sessions.get(id);
    if (!session || !t || t.auth !== id || !live(id) || t.expires <= performance.now()) return reject();
    tickets.delete(key);
    ws.handleUpgrade(req, socket, head, (client) => relay.attachViewer(client, id));
  });
  return {
    server,
    relay,
    close: () => {
      closing = true;
      clearInterval(sweep);
      relay.close();
      server.close();
      server.closeIdleConnections();
      const timer = setTimeout(() => {
        for (const c of ws.clients) c.terminate();
        server.closeAllConnections();
      }, 500);
      timer.unref();
    },
  };
}
