import { createServer } from "node:https";
import { request } from "node:http";
import { connect } from "node:net";
import { spawnSync } from "node:child_process";
import { readFileSync, mkdirSync } from "node:fs";
import { join } from "node:path";
import { once } from "node:events";
import { start, env, key, password } from "../../backend/test/support.mjs";
import { Simulator } from "../../backend/tools/simulator.mjs";
const origin = "https://visco.artmoram.com",
  api = "vision.artmoram.com";
export { password };
export async function local() {
  const dir = ".artifacts/tls";
  mkdirSync(dir, { recursive: true });
  const cert = join(dir, "cert.pem"),
    priv = join(dir, "key.pem");
  const ssl = spawnSync(
    "openssl",
    [
      "req",
      "-config",
      "e2e/openssl.cnf",
      "-x509",
      "-newkey",
      "rsa:2048",
      "-nodes",
      "-subj",
      "/CN=localhost",
      "-days",
      "1",
      "-keyout",
      priv,
      "-out",
      cert,
    ],
    { stdio: "pipe" },
  );
  if (ssl.status !== 0) throw Error("Local TLS setup failed: " + ssl.stderr);
  const app = await start({ production: true, origin }),
    port = app.server.address().port;
  const sim = new Simulator(app.url + "/ws/device", env.DEVICE_ID, key);
  const headers = JSON.parse(readFileSync("vercel.json", "utf8")).headers[0].headers;
  const tls = createServer({ key: readFileSync(priv), cert: readFileSync(cert) }, (req, res) => {
    if (req.headers.host === api) {
      const proxy = request(
        { hostname: "127.0.0.1", port, path: req.url, method: req.method, headers: req.headers },
        (r) => {
          res.writeHead(r.statusCode, r.headers);
          r.pipe(res);
        },
      );
      proxy.on("error", () => {
        res.writeHead(503);
        res.end();
      });
      req.pipe(proxy);
      return;
    }
    if (req.headers.host !== "visco.artmoram.com") {
      res.writeHead(400);
      res.end();
      return;
    }
    const name = req.url === "/" ? "index.html" : req.url.slice(1);
    if (name !== "index.html" && !/^assets\/[A-Za-z0-9_.-]+$/.test(name)) {
      res.writeHead(404);
      res.end();
      return;
    }
    try {
      for (const h of headers) res.setHeader(h.key, h.value);
      res.setHeader(
        "Content-Type",
        name.endsWith(".css") ? "text/css" : name.endsWith(".js") ? "text/javascript" : "text/html",
      );
      res.end(readFileSync(join("dist", name)));
    } catch {
      res.writeHead(404);
      res.end();
    }
  });
  const sockets = new Set();
  tls.on("connection", (s) => {
    sockets.add(s);
    s.once("close", () => sockets.delete(s));
  });
  tls.on("upgrade", (req, socket, head) => {
    if (req.headers.host !== api) {
      socket.destroy();
      return;
    }
    const upstream = connect(port, "127.0.0.1", () => {
      upstream.write(
        req.method +
          " " +
          req.url +
          " HTTP/1.1\r\n" +
          Object.entries(req.headers)
            .map(([k, v]) => k + ": " + v)
            .join("\r\n") +
          "\r\n\r\n",
      );
      if (head.length) upstream.write(head);
      socket.pipe(upstream).pipe(socket);
    });
    upstream.on("error", () => socket.destroy());
    socket.on("error", () => upstream.destroy());
    socket.once("close", () => upstream.destroy());
  });
  tls.listen(28443, "127.0.0.1");
  await once(tls, "listening");
  return {
    app,
    sim,
    close() {
      sim.close();
      app.close();
      tls.close();
      for (const s of sockets) s.destroy();
    },
  };
}
