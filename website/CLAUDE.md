*this document is an LLM generated placeholder*

# website/

Rules in the root CLAUDE.md ("Documentation site") apply; this file adds the traps.

- **A running dev server may serve another checkout.** Before pointing Fab at localhost:3000,
  check what it serves: `lsof -a -p $(lsof -tiTCP:3000 -sTCP:LISTEN) -d cwd`. If it is another
  worktree, start your own (`npx docusaurus start --no-open --port 3001`, run in the background
  with a long timeout) and leave theirs alone.
- **The dev server does not check anchors; only `npm run build` does.** Run the build after
  renaming a heading or moving a section to another page.
- **Moving a section to another page:** search `docs/` for the bare `#anchor`, not the page
  path. Links from the same folder (`](termination.md#x)`) miss a path search. Keep a guide
  page's anchors when you shorten its headings (`## Tail current {#the-tail_c_rate-parameter}`).
- **Splitting a long page** (charger, protection, peak-scan): move whole sections to new pages next
  to it (`sidebar_position` 5.31, 5.32 after 5.3), each with the config line and a one-line intro
  linking the parent; leave a short summary under the old heading so its anchor resolves; repoint
  incoming links to the new page; add each new page to `TOPICS` and to `ALSO` in both directions
  (parent and new page), then `npm run xlink`. Code-check the summaries and the moved text: every
  split so far found errors in both.
- **Internals pages open with a config line** under the H1, linking the `.conf` reference
  pages for that topic: ``*Configuration: [`x.conf`](../reference/config/x.md), …*``.
  Add one to a new internals page.
- **Guide vs internals vs reference:** a guide page says what to set and what the user sees (keys,
  console commands, status lines) and links the mechanism; the mechanism (loops, timings, edge
  cases, formulas) goes on an internals page, every key with its default on its
  `reference/config/` page. A guide page stays under about 1000 prose words and ends with a
  "Further reading" list; explain a key once, on its owner page, and link it elsewhere. Audit with
  the doc-polish overlap script before restructuring (it also flags defaults that drift between pages):
  `python3 ~/.claude/skills/doc-polish/scripts/doc_overlap.py docs --role guide=guide/
  --role reference=reference/ --role internals=internals/ --budget guide=1000
  --require 'guide=further reading|next steps'`. A merged page keeps the removed page's anchors
  (`{#old-id}`); publish the deletion with `etc/docs-publish.sh --rm PATH`.
- **Removing or renaming a page:** besides `docs/`, links to it sit in `src/` comments
  (`charger.h` cited the termination page), `README.md`, `plans/`, `CLAUDE.md` files and the
  `TOPICS`/`ALSO` tables of `src/remark/docs-xlink.mjs`: `git grep -n <page-stem>` from the repo root.
- **Publish from a checkout at origin/main.** The pre-push hook runs `etc/pre-push-tests.sh` from
  the pushing checkout; an older worktree lacks it and the push fails without saying why.
- **Mac too busy to build** (the load guard blocks `docs-publish.sh`): add `--build-host pgx93`; the
  site build then runs there over ssh and the guard lets it through.
- **Config reference pages follow `docs/reference/config/converter.md`:** keys grouped by function
  under short headings, each table next to its explanation, enum values in the unit column, and
  examples whose values come from the code or a profile under `config/`. A table cell that grows
  into a paragraph moves to a subsection the row links (see `status` in `reference/console.md`).
- **Anchor on a table row:** `<a id="cmd-psu"></a>` in the first cell of a `.md` page. The build's
  broken-anchor check ignores `<span id>`, so a link to one fails `npm run build`. On an MDX page
  (front matter `mdx: format: mdx`) register the id with `useBrokenLinks().collectAnchor()`, as
  `internals/lfp-longevity.md` does.
- **Renaming a key or a mode value:** grep all of `docs/` for the old name, including backticked
  forms in other pages' tables (`` `mode=pv` `` in `tracker.md` was missed once), not only the
  page that documents the key.
- **A behaviour change fans out the same way.** Grep `docs/` for the conf key, the log or status
  strings and the concept ("stale", "fallback"): guide, internals and reference pages each restate
  it (the stale-BMS target touched seven pages plus the conf-editor `META` text).
- **State the direction of an offset, error or margin** ("reads low by up to …", "X below the
  fallback") and check it against the sign in the code (`fallback - vout_offset_max`), not the
  key's name. A flipped direction leaves every number intact.
- **The shared checkout is often behind origin/main.** For a multi-page change, work in a
  worktree of origin/main, copy `node_modules` (`cp -c -R`), and copy edited pages in; a page that
  changed upstream meanwhile needs `git merge-file <yours> <HEAD version> <origin version>`.
  Build there, then publish with `etc/docs-publish.sh --from <worktree file>=<path>`.
- **A background dev server stops at the Bash tool's 2 h limit.** Restart it before pointing Fab
  at it again.
- **Config key tables** (`docs/reference/config/*.md`): first header cell exactly `key`, first column a
  backticked key. The build puts an `<a id="<key>">` in each key cell (`src/rehype/conf-key-anchors.mjs`;
  a heading with the same id keeps it), so link a key as `charger.md#vout_offset_max` and the anchor check
  covers it. The keys also become search keywords (`src/search/conf-keywords.mjs`); search shows one result
  per page (`src/search/searchByWorker.js`). `docs-lint.mjs` fails the production build on a config page
  that breaks the table format (`index.md`, `examples.md` exempt).
- **Key mentions link themselves** (`src/remark/conf-key-links.mjs`): the first `` `key` `` or
  `` `key=value` `` per section is linked to its row when the key has an underscore and lives in one
  `.conf`; `` `x.conf::key` `` always. Write keys in backticks and don't hand-link them; write
  `x.conf::key` for a short or shared key (`enabled`, `mode`, `topo`).
- **Console commands link the same way** to `reference/console.md#cmd-<name>` (`#cmd-wifi-scan`): rows of its
  `| Command | Description |` tables get the anchors and search keywords. A mention links when it is hyphenated
  (`` `rect-cal` ``), carries arguments (`` `dc 0` ``, `` `svc rs mqtt` ``; after a bare base command the next word
  must be an argument or a word of that command's documented forms, so quoted log lines stay plain), or is one
  of the bare words in `SINGLE` in `conf-key-links.mjs`.
- **Table code wraps at joints.** `src/rehype/table-code-wbr.mjs` puts `<wbr>` after `_ . / | , ::` in inline
  code of table cells (13+ characters), so keys and command forms wrap on a phone; copied text is unchanged.
  The theme would render such code as a code block, so `src/theme/MDXComponents/Code.js` keeps it inline.
  Check a table layout change at phone width (412 px) in both themes.
- **Config tables are cards on phones.** `conf-key-anchors.mjs` gives `| key |` and `| suffix |` tables (columns
  key/suffix, unit, type, default, description) the class `conf-table`; below 700 px `custom.css` shows each row
  as a card and relies on that column order, so keep it.
- **Local search is empty under `npm start`.** Test it with `npm run build && npx docusaurus serve`.
- **Plugin edits need a cold build cache.** After changing a remark/rehype plugin, `rm -rf
  node_modules/.cache` before building: the cache is not keyed on plugin code, so pages build with the
  old plugin and nothing fails (also in a worktree with a copied `node_modules`).
  `~/dev/kb/tooling/docusaurus-build-cache-ignores-plugin-edits.md`
