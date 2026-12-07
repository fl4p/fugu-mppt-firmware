// Replaces the search plugin's searchByWorker module: one result per page, the best-ranked.
// A config-key keyword hit shows the key's table row from the same page as its snippet.
import {
  fetchIndexesByWorker,
  searchByWorker as searchAll,
} from '@easyops-cn/docusaurus-search-local/dist/client/client/theme/searchByWorker.js';

export {fetchIndexesByWorker};

const KEYWORDS = 3;
const CONTENT = 4;

function keyRowHit(kw, results) {
  const terms = Object.keys(kw.metadata);
  const key = kw.document.t
    .split(', ')
    .filter((k) => terms.some((t) => k.startsWith(t)))
    .sort((a, b) => a.length - b.length)[0];
  if (!key) return kw;
  const row = new RegExp(`(^|\\s)${key}\\s+((?!${key}\\s)\\S+\\s+){0,2}(float|int|string|bool|enum|long|byte)\\b`);
  for (const r of results) {
    if (r.type !== CONTENT || r.document.p !== kw.document.i) continue;
    const m = row.exec(r.document.t);
    if (!m) continue;
    const t = r.document.t.slice(m.index + m[1].length);
    return {
      ...r,
      document: {...r.document, t, h: `#${key}`},
      metadata: {[key]: {t: {position: [[0, key.length]]}}},
    };
  }
  return kw;
}

export async function searchByWorker(baseUrl, searchContext, input, limit) {
  const results = await searchAll(baseUrl, searchContext, input, limit * 4);
  const seen = new Set();
  const out = [];
  for (const r of results) {
    const pageId = r.page ? r.page.i : r.document.i;
    if (seen.has(pageId)) continue;
    seen.add(pageId);
    const hit = r.type === KEYWORDS ? keyRowHit(r, results) : r;
    out.push({...hit, isInterOfTree: false, isLastOfTree: false});
    if (out.length >= limit) break;
  }
  return out;
}
