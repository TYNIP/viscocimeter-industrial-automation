import { defineConfig } from "@playwright/test";
import { existsSync } from "node:fs";
const chrome = "C:/Program Files/Google/Chrome/Application/chrome.exe";
export default defineConfig({
  testDir: "./e2e",
  workers: 1,
  timeout: 60000,
  retries: 0,
  use: {
    baseURL: "https://visco.artmoram.com",
    ignoreHTTPSErrors: true,
    launchOptions: {
      executablePath: process.platform === "win32" && existsSync(chrome) ? chrome : undefined,
      args: [
        "--no-proxy-server",
        "--host-resolver-rules=MAP *.artmoram.com 127.0.0.1:28443, EXCLUDE localhost",
      ],
    },
    screenshot: "only-on-failure",
  },
});
