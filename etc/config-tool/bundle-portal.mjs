// Builds the AP portal page: setup.html with fugu-link.js inlined, the older-firmware paths dropped (COMPAT=false),
// JS and CSS minified, gzipped. Usage: node bundle-portal.mjs [out dir] [version]
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { gzipSync } from 'node:zlib';
import { transformSync } from 'esbuild';

const src = dirname(fileURLToPath(import.meta.url));

function one(s, a, b) {
  const n = s.split(a).length - 1;
  if (n !== 1) throw new Error(`bundle-portal: expected one "${a}" in setup.html, found ${n}`);
  return s.replace(a, typeof b === 'function' ? b : () => b);
}

export function bundlePortal(version = 'dev') {
  let html = readFileSync(join(src, 'setup.html'), 'utf8');
  const js = (code, name) => transformSync(code, { loader: 'js', minify: true, target: 'es2020', sourcefile: name }).code.trim();
  const css = html.match(/<style>([\s\S]*?)<\/style>/);
  const main = html.match(/<script>\n([\s\S]*?)<\/script>/);
  if (!css || !main) throw new Error('bundle-portal: no <style> or main <script> in setup.html');
  const app = one(main[1], 'const COMPAT = true;', 'const COMPAT = false;');
  // indentation only (the page has no <pre>/<textarea>), before the scripts go in: their strings keep theirs
  html = one(one(html, css[0], '\0S'), main[0], '\0M').replace(/\n\s+/g, '\n');
  html = one(html, '\0S', () => `<style>${transformSync(css[1], { loader: 'css', minify: true }).code.trim()}</style>`);
  html = one(html, '\0M', () => `<script>${js(app, 'setup.html').replace(/<\/script/gi, '<\\/script')}</script>`);
  const link = readFileSync(join(src, 'fugu-link.js'), 'utf8');
  html = one(html, '<script src="fugu-link.js"></script>', () => `<script>${js(link, 'fugu-link.js')}</script>`);
  return one(html, '__WIZ_VERSION__', version);
}

if (process.argv[1] === fileURLToPath(import.meta.url)) {
  const out = process.argv[2] || join(src, 'build');
  const html = bundlePortal(process.argv[3]);
  const gz = gzipSync(html, { level: 9 });
  mkdirSync(out, { recursive: true });
  writeFileSync(join(out, 'setup.html'), html);
  writeFileSync(join(out, 'setup.html.gz'), gz);
  console.log(`bundle-portal: ${join(out, 'setup.html.gz')} ${(html.length / 1024).toFixed(1)} KB, ${(gz.length / 1024).toFixed(1)} KB gz`);
}
