import { useEffect, useState } from "react";

const address = new URL(
  import.meta.env.VITE_BACKEND_URL ||
    (import.meta.env.DEV ? "http://localhost:3000" : "https://vision.artmoram.com"),
);
if (
  address.href !== address.origin + "/" ||
  !(
    address.protocol === "https:" ||
    (address.protocol === "http:" && ["localhost", "127.0.0.1"].includes(address.hostname))
  )
)
  throw Error("Invalid backend URL");
export async function api(path: string, body?: object) {
  const res = await fetch(new URL("/api/auth/" + path, address), {
    credentials: "include",
    method: body ? "POST" : "GET",
    headers: body ? { "Content-Type": "application/json" } : undefined,
    body: body ? JSON.stringify(body) : undefined,
    signal: AbortSignal.timeout(8000),
  });
  if (!res.ok) throw Error(String(res.status));
  return res.json();
}
export function useVideo(expired: () => void) {
  const [frame, setFrame] = useState("");
  useEffect(() => {
    let ended = false,
      ws: WebSocket | undefined,
      retry = 300,
      reconnect = 0;
    let device = "",
      seq = 0,
      epoch = 0,
      shown = "",
      arrived = 0,
      freshness = 1500;
    let latest: ArrayBuffer | undefined,
      decoding = false,
      received = 0,
      displayed = 0;
    let statsAt = performance.now();
    function clear() {
      ++epoch;
      latest = undefined;
      seq = 0;
      arrived = 0;
      if (shown) URL.revokeObjectURL(shown);
      shown = "";
      setFrame("");
    }
    async function present() {
      if (decoding || !latest) return;
      decoding = true;
      const data = latest,
        generation = epoch,
        at = performance.now();
      latest = undefined;
      const url = URL.createObjectURL(new Blob([data.slice(28)], { type: "image/jpeg" }));
      let used = false;
      try {
        const image = new Image();
        image.src = url;
        await image.decode();
        if (!ended && generation === epoch && !document.hidden && performance.now() - at < freshness) {
          if (shown) URL.revokeObjectURL(shown);
          shown = url;
          used = true;
          arrived = at;
          setFrame(url);
        }
      } catch {
        /* Discard this JPEG; a newer capture can replace it. */
      } finally {
        if (!used) URL.revokeObjectURL(url);
        decoding = false;
        if (!ended && latest) void present();
      }
    }
    function subscribe() {
      if (document.hidden) clear();
      if (ws?.readyState === WebSocket.OPEN)
        ws.send(JSON.stringify({ v: 1, type: "subscribe", enabled: !document.hidden }));
    }
    async function connect() {
      try {
        const { ticket } = await api("ws-ticket", {});
        if (ended) return;
        const url = new URL("/ws/browser", address);
        url.protocol = address.protocol === "https:" ? "wss:" : "ws:";
        const socket = new WebSocket(url, "v01." + ticket);
        ws = socket;
        socket.binaryType = "arraybuffer";
        socket.onopen = subscribe;
        socket.onmessage = ({ data }) => {
          if (ended || socket !== ws) return;
          if (typeof data === "string") {
            try {
              const m = JSON.parse(data);
              if (
                m.v !== 1 ||
                m.type !== "camera" ||
                !(m.device === null || (typeof m.device === "string" && /^[0-9a-f-]{36}$/.test(m.device))) ||
                !Number.isInteger(m.videoMs) ||
                m.videoMs < 500 ||
                m.videoMs > 3000
              )
                throw Error();
              clear();
              device = (m.device ?? "").replaceAll("-", "");
              freshness = m.videoMs;
              retry = 300;
            } catch {
              socket.close(1008);
            }
          } else if (
            !document.hidden &&
            device &&
            data instanceof ArrayBuffer &&
            data.byteLength > 28 &&
            data.byteLength <= 196636
          ) {
            const view = new DataView(data);
            const source = Array.from(new Uint8Array(data, 4, 16), (b) =>
              b.toString(16).padStart(2, "0"),
            ).join("");
            if (view.getUint32(0) !== 0x564a0100 || source !== device || view.getUint32(20) <= seq) return;
            seq = view.getUint32(20);
            ++received;
            latest = data;
            void present();
          }
        };
        socket.onclose = () => {
          if (!ended && socket === ws) {
            clear();
            device = "";
            schedule();
          }
        };
      } catch (err) {
        if (ended) return;
        if ((err as Error).message === "401") expired();
        else schedule();
      }
    }
    function schedule() {
      reconnect = window.setTimeout(connect, retry);
      retry = Math.min(8000, retry * 2);
    }
    const loaded = () => {
      ++displayed;
    };
    window.addEventListener("v01-presented", loaded);
    document.addEventListener("visibilitychange", subscribe);
    const interval = window.setInterval(() => {
      const t = performance.now();
      if (arrived && t - arrived >= freshness) clear();
      if (t - statsAt >= 30000) {
        console.info("Video samples", { ms: Math.round(t - statsAt), received, displayed });
        received = displayed = 0;
        statsAt = t;
      }
    }, 200);
    void connect();
    return () => {
      ended = true;
      clearInterval(interval);
      clearTimeout(reconnect);
      ws?.close();
      clear();
      window.removeEventListener("v01-presented", loaded);
      document.removeEventListener("visibilitychange", subscribe);
    };
  }, [expired]);
  return frame;
}
