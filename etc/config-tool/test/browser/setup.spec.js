// setup.html loads in Chromium without script errors, fetches fugu-link.js, and does not load mqtt.js.
const { test, expect } = require('@playwright/test');

test('setup wizard loads on its own, without mqtt.js', async ({ page }) => {
  const errors = [], urls = [];
  page.on('pageerror', e => errors.push(e.message));
  page.on('request', r => urls.push(r.url()));
  await page.goto('/setup.html');
  await expect(page.locator('section[data-step=connect]')).toBeVisible();
  await expect(page.locator('#steps li.on')).toHaveText('1. Connect');
  expect(await page.evaluate(() => typeof window.FuguLink.create)).toBe('function');
  expect(urls.some(u => /mqtt/.test(u))).toBe(false);
  expect(errors).toEqual([]);
});
