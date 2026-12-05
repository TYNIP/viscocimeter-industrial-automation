import { timingSafeEqual, randomBytes, scrypt as derive } from "node:crypto";
import { promisify } from "node:util";
export const hashPassword = promisify(derive);
export const token = () => randomBytes(24).toString("base64url");
export type Role = "viewer" | "operator";
export function config(env = process.env) {
  const required = (name: string) => {
    const value = env[name];
    if (!value) throw new Error("Missing " + name);
    return value;
  };
  const integer = (name: string, fallback: number, min: number, max: number) => {
    const value = Number(env[name] ?? fallback);
    if (!Number.isSafeInteger(value) || value < min || value > max) throw new Error("Invalid " + name);
    return value;
  };
  const production = env.NODE_ENV === "production";
  if (!["development", "test", "production"].includes(required("NODE_ENV")))
    throw new Error("Invalid NODE_ENV");
  const origin = required("FRONTEND_ORIGIN"),
    url = new URL(origin);
  if (
    url.origin !== origin ||
    (production ? url.protocol !== "https:" : !["http:", "https:"].includes(url.protocol))
  )
    throw new Error("Invalid FRONTEND_ORIGIN");
  const deviceKey = required("DEVICE_TOKEN");
  if (!/^[A-Za-z0-9_-]{43,128}$/.test(deviceKey)) throw new Error("Invalid DEVICE_TOKEN");
  const accounts = (["viewer", "operator"] as const).map((role) => {
    const name = required(role.toUpperCase() + "_USER"),
      hash = required(role.toUpperCase() + "_HASH");
    if (!/^[a-zA-Z0-9_.-]{1,64}$/.test(name) || !/^s1:[a-f0-9]{32}:[a-f0-9]{128}$/.test(hash))
      throw new Error("Invalid account " + role);
    return { name, hash, role };
  });
  if (accounts[0].name === accounts[1].name) throw new Error("Each role requires a distinct user");
  const deviceId = required("DEVICE_ID");
  if (!/^[\w-]{1,48}$/.test(deviceId)) throw new Error("Invalid DEVICE_ID");
  const log = env.LOG_LEVEL ?? "info";
  if (!["info", "error"].includes(log)) throw new Error("Invalid LOG_LEVEL");
  return {
    production,
    origin,
    deviceKey,
    deviceId,
    accounts,
    log,
    port: integer("PORT", 3000, 0, 65535),
    sessionMs: integer("SESSION_SECONDS", 3600, 60, 28800) * 1000,
    frameLimit: integer("MAX_JPEG_BYTES", 98304, 8192, 196608),
    fps: integer("VIDEO_FPS", 5, 1, 15),
    videoMs: integer("VIDEO_FRESH_MS", 1500, 500, 3000),
    heartbeatMs: integer("HEARTBEAT_MS", 5000, 2000, 10000),
  };
}
export type Config = ReturnType<typeof config>;
export async function passwordMatches(password: string, encoded: string) {
  const [, salt, hex] = encoded.split(":");
  const output = (await hashPassword(password, Buffer.from(salt, "hex"), 64)) as Buffer;
  return timingSafeEqual(output, Buffer.from(hex, "hex"));
}
