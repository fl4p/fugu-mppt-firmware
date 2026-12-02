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
    await page.fill('#b-n', '8'); await page.fill('#b-c', '280');
    await page.click('#next');
    await expect(page.locator('#steps li.on')).toContainText('Wi-Fi');
    await expect(page.locator('#n-nets .net')).toHaveCount(4);
    const fit = await page.evaluate(() => {
      const cw = document.documentElement.clientWidth, list = document.getElementById('n-nets');
      return { page: document.documentElement.scrollWidth <= cw, list: list.scrollWidth <= list.clientWidth,
        out: [...list.querySelectorAll('.net, .net > *')].filter(e => e.getBoundingClientRect().right > list.getBoundingClientRect().right + 0.5).length,
        clipped: (e => e.scrollWidth > e.clientWidth)(list.querySelectorAll('.net .s')[3]) };
    });
    expect(fit).toEqual({ page: true, list: true, out: 0, clipped: w < 600 });
    await page.click('#n-nets .net >> nth=0');
    await expect(page.locator('#n-ssid')).toHaveValue('van');
    await expect(page.locator('#n-psk')).toBeFocused();
    await page.click('#n-go');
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
