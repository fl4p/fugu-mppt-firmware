// Puts an `<a id>` (the form the broken-anchor check sees) into the first cell of each
// `| key | ... |` row on a config reference page (`charger.md#vout_offset_max`) and of each
// `| Command | Description |` row on the console page (`console.md#cmd-wifi-scan`; a base command
// without its own row gets its first row). An element that already has that id keeps it. Config key
// tables also get the class `conf-table` (card layout on phones, src/css/custom.css).
import path from 'node:path';
import {visit} from 'unist-util-visit';
import {cmdId, cmdOf} from '../search/console-cmds.mjs';

const confDir = path.join('docs', 'reference', 'config') + path.sep;
const consolePage = path.join('docs', 'reference', 'console.md');

const text = (n) => (n.type === 'text' ? n.value : (n.children ?? []).map(text).join(''));
const kids = (n, tag) => (n?.children ?? []).filter((c) => c.tagName === tag);
const anchor = (id) => ({type: 'element', tagName: 'a', properties: {id}, children: []});

function tables(tree, header, cls) {
  const out = [];
  visit(tree, 'element', (table) => {
    if (table.tagName !== 'table') return;
    const ths = kids(kids(kids(table, 'thead')[0], 'tr')[0], 'th').map((th) => text(th).trim());
    if (!header.every((h, i) => ths[i] === h)) return;
    if (cls) table.properties = {...table.properties, className: [...(table.properties?.className ?? []), cls]};
    out.push(...kids(kids(table, 'tbody')[0], 'tr').map((tr) => kids(tr, 'td')[0]));
  });
  return out.filter(Boolean);
}

export default function confKeyAnchors() {
  return (tree, file) => {
    const isConsole = file.path?.endsWith(consolePage);
    if (!isConsole && !file.path?.includes(confDir)) return;
    const taken = new Set();
    visit(tree, 'element', (n) => {
      if (n.properties?.id) taken.add(n.properties.id);
    });
    const claim = (td, id) => {
      if (taken.has(id)) return;
      td.children.unshift(anchor(id));
      taken.add(id);
    };
    if (!isConsole) {
      tables(tree, ['suffix', 'unit', 'type', 'default', 'description'], 'conf-table');
      for (const td of tables(tree, ['key'], 'conf-table')) {
        const key = kids(td, 'code').map(text)[0];
        if (key && /^[A-Za-z0-9_]+$/.test(key)) claim(td, key);
      }
      return;
    }
    const cells = tables(tree, ['Command', 'Description']);
    const rowCmds = cells.map((td) => kids(td, 'code').map((c) => cmdOf(text(c))).filter(Boolean));
    cells.forEach((td, i) => rowCmds[i].forEach((c) => claim(td, cmdId(c))));
    cells.forEach((td, i) => rowCmds[i].forEach((c) => claim(td, cmdId(c.split(' ')[0]))));
  };
}
