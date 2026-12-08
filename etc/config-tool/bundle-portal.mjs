// Builds the AP portal page: setup.html with fugu-link.js inlined into one script, the older-firmware paths dropped
// (COMPAT=false), JS minified by terser, CSS by esbuild, gzipped by zopfli.
// Usage: node bundle-portal.mjs [out dir] [version]. The default writes portal/setup.html.gz, which the firmware
// embeds (CONFIG_FUGU_WITH_PORTAL), with the hash of its sources in setup.html.gz.src (main/CMakeLists.txt checks it).
import { createHash } from 'node:crypto';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { transformSync } from 'esbuild';
import { minify } from 'terser';
import zopfli from '@gfx/zopfli';

const src = dirname(fileURLToPath(import.meta.url));

function one(s, a, b) {
  const n = s.split(a).length - 1;
  if (n !== 1) throw new Error(`bundle-portal: expected one "${a}", found ${n}`);
  return s.replace(a, typeof b === 'function' ? b : () => b);
}

// expose: functions the page keeps on window (the script is wrapped, so its top-level names are renamed)
export async function bundlePortal({ version = 'dev', expose = ['wizConnect', 'wizNext'] } = {}) {
  let html = readFileSync(join(src, 'setup.html'), 'utf8');
  const css = html.match(/<style>([\s\S]*?)<\/style>/);
  const main = html.match(/<script>\n([\s\S]*?)<\/script>/);
  if (!css || !main) throw new Error('bundle-portal: no <style> or main <script> in setup.html');
  const app = one(one(main[1], 'const COMPAT = true;', 'const COMPAT = false;'), 'const PORTAL = false;', 'const PORTAL = true;');
  const link = readFileSync(join(src, 'fugu-link.js'), 'utf8');
  const js = (await minify(`(()=>{${link}\n${app}\n;Object.assign(window,{${expose.join(',')}})})()`,
    { ecma: 2020, compress: { passes: 3 }, mangle: true })).code;
  // indentation only (the page has no <pre>/<textarea>), before the script goes in: its strings keep theirs
  html = one(one(one(html, css[0], '\0S'), main[0], ''), '<script src="fugu-link.js"></script>', '\0M').replace(/\n\s+/g, '\n');
  html = one(html, '\0S', () => `<style>${transformSync(css[1], { loader: 'css', minify: true }).code.trim()}</style>`);
  html = one(html, '\0M', () => `<script>${js.replace(/<\/script/gi, '<\\/script')}</script>`);
  return one(html, '__WIZ_VERSION__', version);
}

const sha = b => createHash('sha256').update(b).digest('hex');
export const SOURCES = ['setup.html', 'fugu-link.js', 'bundle-portal.mjs'];
export const srcHash = () => sha(SOURCES.map(f => sha(readFileSync(join(src, f)))).join(''));

export const gzip = async html => Buffer.from(await zopfli.gzipAsync(Buffer.from(html), { numiterations: 30 }));

if (process.argv[1] === fileURLToPath(import.meta.url)) {
  const out = process.argv[2] || join(src, 'portal'), h = srcHash();
  const html = await bundlePortal({ version: process.argv[3] || 'portal-' + h.slice(0, 8) });
  const gz = await gzip(html);
  mkdirSync(out, { recursive: true });
  if (process.argv[2]) writeFileSync(join(out, 'setup.html'), html);
  writeFileSync(join(out, 'setup.html.gz'), gz);
  writeFileSync(join(out, 'setup.html.gz.src'), h + '\n');
  console.log(`bundle-portal: ${join(out, 'setup.html.gz')} ${(html.length / 1024).toFixed(1)} KB, ${(gz.length / 1024).toFixed(1)} KB gz`);
}
