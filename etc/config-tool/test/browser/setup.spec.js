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

// The fake firmware of the jsdom suite, run in the page: Wi-Fi, broker and topic picker in a real layout.
const fs = require('node:fs'), path = require('node:path');
const FAKES = fs.readFileSync(path.join(__dirname, '..', '_fakes.js'), 'utf8');
const CONF = {
  'converter.conf': { topo: 'buck' }, 'limits.conf': { lv_max: '60', lv_i_max: '32' },
  'charger.conf': { vout_max: '29', cv_eoc: '3.57' }, 'mqtt.conf': { broker_uri: 'mqtt://old:1883' },
};
for (const [w, h] of [[390, 844], [1280, 900]]) {
  test(`setup wizard: Wi-Fi, broker and topic picker at ${w}px`, async ({ page }) => {
    const errors = [];
    page.on('pageerror', e => errors.push(e.message));
    await page.setViewportSize({ width: w, height: h });
    await page.addInitScript(src => {
      window.WIZ_T = { cmd: 500, cfg: 500, settle: 50, restart: 100, reconnect: 2000, verify: 400, poll: 50, mq: 500 };
      const module = { exports: {} };
      new Function('module', 'require', src)(module, () => ({}));
      window.__fakes = module.exports;
    }, FAKES);
    await page.goto('/setup.html');
    await page.evaluate(async conf => {
      const F = window.__fakes;
      await window.wizConnect('ble', { device: F.bleDevice(window, { fw: F.setupFirmware('fugu-bench', conf) }) });
    }, CONF);
    await page.click('#next');
    await page.fill('#b-n', '8'); await page.check('#b-n-ok'); await page.fill('#b-c', '280');
    await page.click('#next');
    await expect(page.locator('#steps li.on')).toContainText('Wi-Fi');
    await page.fill('#n-ssid', 'van'); await page.click('#n-go');
    await expect(page.locator('#n-st')).toHaveText(/Connected, IP/);
    await page.click('#next');
    await page.check('input[name=bms][value=mqtt]');
    await page.fill('#m-uri', 'mqtt://broker:1883'); await page.click('#m-go');
    await expect(page.locator('#m-st')).toHaveText(/topics found/);
    await expect(page.locator('#m-cell-s')).toHaveValue('bat_caravan/cell_voltages/max');
    await expect(page.locator('#m-dev')).toBeVisible();
    const over = await page.evaluate(() => [...document.querySelectorAll('section:not([hidden]) select, section:not([hidden]) input')]
      .filter(e => e.offsetParent && e.getBoundingClientRect().right > document.documentElement.clientWidth).map(e => e.id));
    expect(over).toEqual([]);
    await page.click('#next');
    await expect(page.locator('#steps li.on')).toContainText('Temp');
    await page.check('input[name=temp][value=mqtt]');
    await expect(page.locator('#t-pick input:checked')).toHaveCount(2);
    expect(errors).toEqual([]);
  });
}
