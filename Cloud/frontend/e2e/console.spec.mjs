import { test, expect } from "@playwright/test";
import { local, password } from "./local.mjs";
let lab;
test.beforeAll(async () => {
  lab = await local();
});
test.afterAll(() => lab?.close());
for (const name of ["viewer", "operator"])
  test(name + " can monitor, reconnect and log out", async ({ page }) => {
    await page.goto("/");
    await page.getByLabel("Username").fill(name);
    await page.getByLabel("Password").fill("incorrect");
    await page.getByRole("button", { name: "Sign in" }).click();
    await expect(page.getByRole("alert")).toContainText("Incorrect");
    await page.getByLabel("Password").fill(password);
    await page.getByRole("button", { name: "Sign in" }).click();
    const image = page.getByAltText("Live machine camera");
    await expect(image).toBeVisible();
    await expect(page.getByRole("button")).toHaveCount(1);
    await page.reload();
    await expect(image).toBeVisible();
    lab.sim.close();
    await expect(image).toHaveCount(0);
    lab.sim.connect();
    await expect(image).toBeVisible();
    await page.setViewportSize({ width: 390, height: 844 });
    expect(
      await image.evaluate(
        (img) => img.naturalWidth === 320 && getComputedStyle(img).objectFit === "contain",
      ),
    ).toBe(true);
    await page.getByRole("button", { name: "Logout" }).click();
    await expect(page.getByLabel("Username")).toBeVisible();
    await page.reload();
    await expect(image).toHaveCount(0);
  });
