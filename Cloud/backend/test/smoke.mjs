import { promisify } from "node:util";
// Launch the actual npm production lifecycle with one-use credentials and an ephemeral port.
import assert from "node:assert/strict";
import { spawn, execFile } from "node:child_process";
import { once } from "node:events";
import { createInterface } from "node:readline";
import { readFileSync } from "node:fs";
import { randomUUID } from "node:crypto";
import { setTimeout as sleep } from "node:timers/promises";
import { Simulator } from "../tools/simulator.mjs";
import { env, password, key, clients, wait } from "./support.mjs";
const origin = "https://visco.artmoram.com";
const child = spawn(process.execPath, [process.env.npm_execpath, "start"], {
  env: {
    ...process.env,
    ...env,
    NODE_ENV: "production",
    PORT: "0",
    FRONTEND_ORIGIN: origin,
    LOG_LEVEL: "info",
  },
  stdio: ["ignore", "pipe", "inherit"],
});
const ended = once(child, "exit");
const timeout = setTimeout(() => child.kill(), 30000);
let pid;
try {
  for await (const line of createInterface({ input: child.stdout })) {
    if (!line.startsWith("{")) continue;
    const m = JSON.parse(line);
    if (m.event !== "server_listening") continue;
    const [port, serverPid] = m.detail.split("/").map(Number);
    assert.ok(port > 0 && port <= 65535 && serverPid > 1);
    pid = serverPid;
    const base = "http://127.0.0.1:" + port;
    assert.deepEqual(await (await fetch(base + "/ready")).json(), { ok: true });
    const login = await fetch(base + "/api/auth/login", {
      method: "POST",
      headers: { Origin: origin, "Content-Type": "application/json" },
      body: JSON.stringify({ username: "viewer", password }),
    });
    assert.equal(login.status, 200);
    assert.match(login.headers.get("set-cookie"), /Secure/);
    console.info("Production npm start, /ready, login and secure cookie passed");
    const connections = clients(base, origin),
      sim = new Simulator(connections.url + "/ws/device", env.DEVICE_ID, key),
      browsers = [];
    async function residentMiB() {
      const run = promisify(execFile);
      const windows = process.platform === "win32";
      const { stdout } = windows
        ? await run("powershell.exe", [
            "-NoProfile",
            "-Command",
            "(Get-Process -Id " + pid + ").WorkingSet64",
          ])
        : await run("ps", ["-o", "rss=", "-p", String(pid)]);
      const bytes = Number(stdout.trim()) * (windows ? 1 : 1024);
      assert.ok(bytes > 0);
      return bytes / 1048576;
    }
    try {
      const owner = await connections.viewer();
      browsers.push(owner);
      await wait(() => owner.frames > 1);
      const initial = await residentMiB(),
        cookie = login.headers.get("set-cookie").split(";")[0];
      for (let i = 0; i < 7; i++) browsers.push(await connections.viewer("viewer", cookie));
      await wait(() => browsers.every((x) => x.frames > 1));
      const start = performance.now(),
        first = owner.frames;
      await sleep(2000);
      const fps = ((owner.frames - first) * 1000) / (performance.now() - start),
        loaded = await residentMiB();
      console.info(
        JSON.stringify({
          process: "production relay",
          viewers: browsers.length,
          oneViewerMiB: initial,
          eightViewerMiB: loaded,
          incrementalMiBPerViewer: (loaded - initial) / 7,
          fps,
          jpegBytes: readFileSync(new URL("../tools/frame.jpg", import.meta.url)).length,
        }),
      );
    } finally {
      sim.close();
      for (const b of browsers) b.ws.terminate();
    }
    break;
  }
  assert.ok(pid, "production process did not listen");
} finally {
  clearTimeout(timeout);
  if (pid) process.kill(pid, "SIGTERM");
  else child.kill();
  await ended;
}
