- **Config key tables** (`docs/reference/config/*.md`): first header cell exactly `key`, first column a
  backticked key. Rows get `#key` anchors (`src/rehype/conf-key-anchors.mjs`; a heading with the same id
  keeps it) and the keys become search keywords (`src/search/conf-keywords.mjs`), so link a key as
  `charger.md#vout_offset_max`. `docs-lint.mjs` fails the production build on a page that breaks this
  (`index.md` and `examples.md` are exempt). Search shows one result per page (`src/search/searchByWorker.js`).
- **Local search is empty under `npm start`.** Test search with `npm run build && npx docusaurus serve`.
