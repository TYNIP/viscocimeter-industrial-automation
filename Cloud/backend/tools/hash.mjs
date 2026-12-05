import { randomBytes, scryptSync } from "node:crypto";
const chunks = [];
if (process.stdin.isTTY) {
  console.error("Pipe the password through stdin.");
  process.exit(1);
}
for await (const chunk of process.stdin) chunks.push(chunk);
const p = Buffer.concat(chunks)
  .toString()
  .replace(/\r?\n$/, "");
if (p.length < 12 || Buffer.byteLength(p) > 256) throw Error("Use 12–256 bytes");
const salt = randomBytes(16);
console.log(["s1", salt.toString("hex"), scryptSync(p, salt, 64).toString("hex")].join(":"));
