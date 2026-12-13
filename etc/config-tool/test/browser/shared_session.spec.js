const { test, expect } = require('@playwright/test');
const { startHandoffBroker } = require('./_handoff_broker');

async function dashboardLogin(page, broker, password) {
  await page.goto(broker.origin + '/dashboard.html?mqtt=' + encodeURIComponent(broker.url));
  await page.locator('#broker').click();
  await page.locator('#mqtt-user').fill('pv');
  await page.locator('#mqtt-remember').uncheck();
  await page.locator('#mqtt-pass').fill(password);
  await page.locator('#mqtt-connect').click();
}

test('dashboard and editor exchange one authenticated MQTT connection and survive either tab closing', async ({ page, context, baseURL }) => {
  const broker = await startHandoffBroker(baseURL);
  try {
    await context.addInitScript(() => { window.initialHandoff = location.hash; });
    await dashboardLogin(page, broker, broker.password);
    const card = '.card[data-host="devA"]';
    const [editor] = await Promise.all([
      context.waitForEvent('page'), page.locator(card + ' button.cfg').click(),
    ]);
    await expect(editor.locator('#conn')).toHaveText('Connected to devA over MQTT');
    expect(broker.commands).toContain('get-config board.conf');
    const handoff = await editor.evaluate(() => window.initialHandoff);
    expect(handoff).toMatch(/[&#]session=[^&]+/);
    expect(decodeURIComponent(handoff)).not.toContain(broker.password);
    expect(broker.connects).toBe(1);
    expect(await editor.evaluate(() => JSON.stringify([localStorage, sessionStorage]))).not.toContain(broker.password);
    const link = editor.locator('#live-dash');
    await expect(link).toHaveAttribute('href', /[&#]session=[^&]+/);
    expect(await link.getAttribute('href')).not.toContain(broker.password);

    await page.close();
    await expect.poll(async () => {
      broker.status('121.5');
      return editor.locator('#live .lv-p').textContent();
    }).toBe('121.5 W');

    const [dashboard] = await Promise.all([context.waitForEvent('page'), link.click()]);
    await expect(dashboard.locator('#broker')).toHaveAttribute('data-st', 'up');
    await editor.close();
    await dashboard.locator(card + ' button[data-tab="console"]').click();
    const input = dashboard.locator(card + ' form.console input');
    await input.fill('uptime');
    const before = broker.commands.length;
    await input.press('Enter');
    await expect.poll(() => broker.commands.slice(before)).toContain('uptime');
    await expect(dashboard.locator(card + ' .log')).toContainText('OK: uptime');
    expect(broker.connects).toBe(1);
    expect(broker.sockets).toBe(1);
    expect(broker.active).toBe(1);
    await dashboard.locator('#broker-off').click();
    await expect.poll(() => broker.active).toBe(0);
    const expired = await context.newPage();
    await expired.goto(broker.origin + '/conf-editor.html' + handoff);
    await expect(expired.locator('#mqtt-modal')).toBeVisible();
    await expect(expired.locator('#mqtt-pass')).toHaveValue('');
    expect(broker.connects).toBe(1);
  } finally {
    await broker.close();
  }
});

test('a different password for the same broker and user gets a separate authentication result', async ({ page, context, baseURL }) => {
  const broker = await startHandoffBroker(baseURL);
  try {
    await dashboardLogin(page, broker, broker.password);
    await expect(page.locator('#broker')).toHaveAttribute('data-st', 'up');
    const other = await context.newPage();
    await dashboardLogin(other, broker, 'incorrect-password');
    await expect(other.locator('#mqtt-status')).toContainText('refused the login');
    expect(broker.active).toBe(1);
    expect(broker.connects).toBe(2);

    const card = page.locator('.card[data-host="devA"]');
    await card.locator('button[data-tab="console"]').click();
    const input = card.locator('form.console input');
    await input.fill('uptime');
    await input.press('Enter');
    await expect(card.locator('.log')).toContainText('OK: uptime');
    expect(broker.connects).toBe(2);
  } finally {
    await broker.close();
  }
});
