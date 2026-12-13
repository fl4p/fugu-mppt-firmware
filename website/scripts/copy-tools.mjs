import { copyFileSync, existsSync, mkdirSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { execFileSync } from 'node:child_process';
import { dirname, join } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';

const site = join(dirname(fileURLToPath(import.meta.url)), '..');
const src = join(site, '..', 'etc', 'config-tool');
const dst = join(site, 'static', 'tools');

const files = ['dashboard.html', 'shared-mqtt.js', 'mqtt-worker.js', 'teledec.js', 'pmini.js', 'fugu-link.js', 'conf-editor.html', 'setup.html'];
const missing = files.filter((f) => !existsSync(join(src, f)));
if (missing.length) {
  console.error(`copy-tools: missing ${missing.map((f) => join(src, f)).join(', ')}`);
  process.exit(1);
}
mkdirSync(dst, { recursive: true });
for (const f of files) copyFileSync(join(src, f), join(dst, f));

// The wizard's footer shows the commit and date of the deployed copy.
let ver = 'dev';
try { ver = execFileSync('git', ['log', '-1', '--format=%h %cs'], { cwd: src, encoding: 'utf8' }).trim() || ver; } catch {}
const setup = join(dst, 'setup.html');
writeFileSync(setup, readFileSync(setup, 'utf8').replace('__WIZ_VERSION__', ver));

// Board presets for "Load preset", regenerated from config/ so the copy can't drift.
const presetsDst = join(dst, 'presets');
rmSync(presetsDst, { recursive: true, force: true });
const { generatePresets } = await import(pathToFileURL(join(src, 'gen_presets.mjs')).href);
const presets = generatePresets(presetsDst);
console.log(`copy-tools: ${files.join(', ')} + ${presets.length} presets -> static/tools/`);
