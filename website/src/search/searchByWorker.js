// Replaces the search plugin's searchByWorker module: one result per page, the best-ranked.
import {
  fetchIndexesByWorker,
  searchByWorker as searchAll,
} from '@easyops-cn/docusaurus-search-local/dist/client/client/theme/searchByWorker.js';

export {fetchIndexesByWorker};

export async function searchByWorker(baseUrl, searchContext, input, limit) {
  const results = await searchAll(baseUrl, searchContext, input, limit * 4);
  const seen = new Set();
  const out = [];
  for (const r of results) {
    const pageId = r.page ? r.page.i : r.document.i;
    if (seen.has(pageId)) continue;
    seen.add(pageId);
    out.push({...r, isInterOfTree: false, isLastOfTree: false});
    if (out.length >= limit) break;
  }
  return out;
}
