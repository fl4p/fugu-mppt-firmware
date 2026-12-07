// Gives each row of a `| key | ... |` table on a config reference page the id of its key,
// so `charger.conf#vout_offset_max` links the row. An element that already has that id keeps it.
import path from 'node:path';
import {visit} from 'unist-util-visit';

const confDir = path.join('docs', 'reference', 'config') + path.sep;

const text = (n) => (n.type === 'text' ? n.value : (n.children ?? []).map(text).join(''));
const kids = (n, tag) => (n?.children ?? []).filter((c) => c.tagName === tag);

export default function confKeyAnchors() {
  return (tree, file) => {
    if (!file.path?.includes(confDir)) return;
    const taken = new Set();
    visit(tree, 'element', (n) => {
      if (n.properties?.id) taken.add(n.properties.id);
    });
    visit(tree, 'element', (table) => {
      if (table.tagName !== 'table') return;
      const th = kids(kids(kids(table, 'thead')[0], 'tr')[0], 'th')[0];
      if (!th || text(th).trim() !== 'key') return;
      for (const tr of kids(kids(table, 'tbody')[0], 'tr')) {
        const code = kids(kids(tr, 'td')[0], 'code')[0];
        const key = code && text(code);
        if (key && /^[A-Za-z0-9_]+$/.test(key) && !taken.has(key)) {
          tr.properties = {...tr.properties, id: key};
          taken.add(key);
        }
      }
    });
  };
}
