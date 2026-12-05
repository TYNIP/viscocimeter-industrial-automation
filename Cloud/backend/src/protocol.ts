import { randomUUID } from "node:crypto";
export const uuid = randomUUID;
export const isId = (x: unknown): x is string =>
  typeof x === "string" && /^[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}$/.test(x);
export const integer = (x: unknown, min: number, max = 0xffffffff): x is number =>
  typeof x === "number" && Number.isSafeInteger(x) && x >= min && x <= max;
export type Msg = Record<string, unknown>;
export function parse(data: Buffer): Msg {
  if (data.length > 2048) throw Error("text_size");
  const msg = JSON.parse(new TextDecoder("utf-8", { fatal: true }).decode(data));
  if (!msg || typeof msg !== "object" || Array.isArray(msg) || msg.v !== 1 || typeof msg.type !== "string")
    throw Error("incompatible_protocol");
  return msg;
}
export function fields(m: Msg, ...names: string[]) {
  return Object.keys(m).length === names.length + 2 && names.every((n) => Object.hasOwn(m, n));
}
// Baseline single-scan JPEG. Bounds-check each segment and the entropy-coded scan.
export function jpeg(b: Buffer) {
  if (b.length < 32 || b.readUInt16BE(0) !== 0xffd8) return false;
  let at = 2,
    dimensions = false;
  while (at + 4 <= b.length && b[at++] === 255) {
    const marker = b[at++],
      len = b.readUInt16BE(at);
    if (len < 2 || at + len > b.length) return false;
    if (marker === 192) {
      if (
        dimensions ||
        len < 11 ||
        b[at + 2] !== 8 ||
        b.readUInt16BE(at + 3) !== 240 ||
        b.readUInt16BE(at + 5) !== 320 ||
        len !== 8 + 3 * b[at + 7]
      )
        return false;
      dimensions = true;
    }
    if (marker === 218) {
      if (!dimensions || len < 8 || len !== 6 + 2 * b[at + 2]) return false;
      at += len;
      const start = at;
      while (at < b.length) {
        if (b[at++] !== 255) continue;
        while (b[at] === 255) at++;
        const code = b[at++];
        if (code === 0 || (code >= 208 && code <= 215)) continue;
        return code === 217 && at === b.length && at > start + 2;
      }
      return false;
    }
    if (marker < 192 || marker === 216 || marker === 217) return false;
    at += len;
  }
  return false;
}
export const idBytes = (id: string) => Buffer.from(id.replaceAll("-", ""), "hex");
// VJ, version, zero flags, session UUID, uint32 sequence, uint32 server challenge.
export function readFrame(b: Buffer, session: string, limit: number) {
  if (
    b.length < 29 ||
    b.length > 28 + limit ||
    b.readUInt32BE(0) !== 0x564a0100 ||
    !b.subarray(4, 20).equals(idBytes(session)) ||
    !jpeg(b.subarray(28))
  )
    return;
  return { seq: b.readUInt32BE(20), challenge: b.readUInt32BE(24) };
}
