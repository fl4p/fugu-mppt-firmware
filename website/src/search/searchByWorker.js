// Replaces the search plugin's searchByWorker module: one result per page, the best-ranked.
// A config-key or console-command keyword hit shows its table row from the same page as its snippet.
import {
  fetchIndexesByWorker,
  searchByWorker as searchAll,
} from '@easyops-cn/docusaurus-search-local/dist/client/client/theme/searchByWorker.js';

export {fetchIndexesByWorker};

const KEYWORDS = 3;
const CONTENT = 4;

const esc = (s) => s.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');

function keyOf(kw) {
  const terms = Object.keys(kw.metadata);
  return kw.document.t
    .split(', ')
    .filter((k) => terms.every((t) => k.split(/[\s_-]/).some((w) => w.startsWith(t)) || k.startsWith(t)))
    .sort((a, b) => a.length - b.length)[0];
}

function keyRowHit(kw, results) {
  const key = keyOf(kw);
  if (!key) return kw;
  const isConsole = kw.document.u.includes('/reference/console/');
  const k = esc(key);
  // config row: key, unit?, type; console row: command, its arguments, then the capitalised description
  const row = isConsole
    ? new RegExp(`(^|\\s)${k}(\\s+([<[(…|]\\S*|\\S*[)\\]>]))*\\s+[A-Z]`)
    : new RegExp(`(^|\\s)${k}\\s+((?!${k}\\s)\\S+\\s+){0,2}(float|int|string|bool|enum|long|byte)\\b`);
  const id = isConsole ? `cmd-${key.replace(/ /g, '-')}` : key;
  // the match with the longest argument list wins (a row over a bare mention), the first on a tie
  let best;
  for (const r of results) {
    if (r.type !== CONTENT || r.document.p !== kw.document.i) continue;
    for (const m of r.document.t.matchAll(new RegExp(row, 'g'))) {
      if (!best || m[0].length - key.length > best.len) best = {r, m, len: m[0].length - key.length};
    }
  }
  if (!best) return kw;
  const {r, m} = best;
  return {
    ...r,
    document: {...r.document, t: r.document.t.slice(m.index + m[1].length), h: `#${id}`},
    metadata: {[key]: {t: {position: [[0, key.length]]}}},
  };
}

export async function searchByWorker(baseUrl, searchContext, input, limit) {
  const results = await searchAll(baseUrl, searchContext, input, Math.max(limit * 4, 100));
  // a key or command that starts with the typed text goes first, before heading and description hits
  const q = input.trim().toLowerCase();
  const exact = results.filter((r) => r.type === KEYWORDS && keyOf(r)?.startsWith(q));
  const seen = new Set();
  const out = [];
  for (const r of [...exact, ...results.filter((r) => !exact.includes(r))]) {
    const pageId = r.page ? r.page.i : r.document.i;
    if (seen.has(pageId)) continue;
    seen.add(pageId);
    const hit = r.type === KEYWORDS ? keyRowHit(r, results) : r;
    out.push({...hit, isInterOfTree: false, isLastOfTree: false});
    if (out.length >= limit) break;
  }
  return out;
}
