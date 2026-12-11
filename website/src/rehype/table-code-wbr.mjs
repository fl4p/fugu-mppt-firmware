// Adds `<wbr>` break opportunities to inline code in table cells, after `_ . / | ,` and `::`,
// so a long key (`reverse_current_paranoid`) or command form wraps at a joint on a narrow screen
// instead of widening the table. Text content is unchanged.
import {visit} from 'unist-util-visit';

const MIN = 13; // shorter code stays as is
const BREAK = /(::|[_./|,])(?=[^\s])/g;

function split(value) {
  const out = [];
  let last = 0;
  for (const m of value.matchAll(BREAK)) {
    const at = m.index + m[0].length;
    if (at >= value.length) continue;
    out.push({type: 'text', value: value.slice(last, at)}, {type: 'element', tagName: 'wbr', properties: {}, children: []});
    last = at;
  }
  if (!out.length) return null;
  out.push({type: 'text', value: value.slice(last)});
  return out;
}

export default function tableCodeWbr() {
  return (tree) => {
    visit(tree, 'element', (cell) => {
      if (cell.tagName !== 'td' && cell.tagName !== 'th') return;
      visit(cell, 'element', (code) => {
        if (code.tagName !== 'code') return;
        code.children = code.children.flatMap((c) => {
          if (c.type !== 'text' || c.value.length < MIN) return [c];
          return split(c.value) ?? [c];
        });
      });
    });
  };
}
