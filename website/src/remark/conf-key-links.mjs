// Links the first mention per section of a config key in inline code to its row on the
// key's reference/config page: `x.conf::key` always, `key` / `key=value` only for keys with an
// underscore that exist in one .conf file. Skips headings, existing links and the key's own page.
import fs from 'node:fs';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {visitParents} from 'unist-util-visit-parents';
import {confKeys} from '../search/conf-keywords.mjs';

const confDir = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../../docs/reference/config');

function loadOwners() {
  const owners = new Map();
  for (const f of fs.readdirSync(confDir).filter((f) => f.endsWith('.md')))
    for (const k of confKeys(fs.readFileSync(path.join(confDir, f), 'utf8')))
      owners.set(k, [...(owners.get(k) ?? []), f]);
  return owners;
}

function target(value, owners) {
  const q = value.match(/^([a-z0-9_]+)\.conf::([A-Za-z0-9_]+)$/);
  if (q) return owners.get(q[2])?.includes(`${q[1]}.md`) ? [`${q[1]}.md`, q[2]] : null;
  const m = value.match(/^([A-Za-z0-9]+_[A-Za-z0-9_]+)(=.*)?$/);
  const pages = m && owners.get(m[1]);
  return pages?.length === 1 ? [pages[0], m[1]] : null;
}

export default function confKeyLinks() {
  return (tree, file) => {
    const owners = loadOwners();
    const linked = new Set();
    const edits = [];
    for (const node of tree.children) {
      if (node.type === 'heading') {
        linked.clear();
        continue;
      }
      visitParents(node, 'inlineCode', (code, ancestors) => {
        if (ancestors.some((a) => a.type === 'link' || a.type === 'linkReference')) return;
        const t = target(code.value, owners);
        if (!t) return;
        const [page, key] = t;
        const abs = path.join(confDir, page);
        if (abs === file.path || linked.has(key)) return;
        linked.add(key);
        edits.push([code, ancestors.at(-1), `${path.relative(path.dirname(file.path), abs)}#${key}`]);
      });
    }
    for (const [code, parent, url] of edits) {
      const i = parent.children.indexOf(code);
      parent.children[i] = {type: 'link', url, children: [code]};
    }
  };
}
