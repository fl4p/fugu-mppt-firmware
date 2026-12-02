// Playwright wraps the smoke suite under test/browser/. The jsdom suite under
// test/*.test.js is run separately by node:test (different glob, no overlap).
// Static-file server: Python's built-in http.server, no extra npm dep.
const { defineConfig, devices } = require('@playwright/test');

// One port per checkout (PW_PORT overrides): a reused server on a shared port serves another worktree's files.
const PORT = +process.env.PW_PORT || 8800 + [...__dirname].reduce((h, c) => (h * 31 + c.charCodeAt(0)) >>> 0, 7) % 1000;
process.env.PW_PORT = String(PORT);

module.exports = defineConfig({
  testDir: 'test/browser',
  testMatch: '*.spec.js',
  timeout: 30_000,
  expect: { timeout: 10_000 },
  fullyParallel: false,                 // tests share one server; serial is fine
  retries: 0,
  reporter: 'list',
  use: {
    baseURL: `http://localhost:${PORT}`,
    headless: true,
  },
  projects: [
    { name: 'chromium', use: { ...devices['Desktop Chrome'] } },
    { name: 'firefox', testMatch: 'dashboard.spec.js', use: { ...devices['Desktop Firefox'] } },
    { name: 'webkit', testMatch: 'dashboard.spec.js', use: { ...devices['Desktop Safari'] } },
  ],
  webServer: {
    command: `python3 -m http.server ${PORT}`,
    url: `http://localhost:${PORT}/conf-editor.html`,
    reuseExistingServer: !process.env.CI,
    timeout: 15_000,
  },
});
