// Links the first mention per section of a config key or console command in inline code to its
// reference row. Keys: `x.conf::key` always, `key` / `key=value` only for keys with an underscore
// that exist in one .conf file. Commands: the longest documented command the code starts with,
// when it has a hyphen or arguments (after a bare base command: an argument or a word of its
// documented forms), or is one of SINGLE. Skips headings, existing links and the
// target's own page.
import fs from 'node:fs';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {visitParents} from 'unist-util-visit-parents';
import {confKeys} from '../search/conf-keywords.mjs';
import {cmdId, cmdOf, consoleCmdsVocab} from '../search/console-cmds.mjs';

const refDir = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../../docs/reference');
const confDir = path.join(refDir, 'config');
const consolePage = path.join(refDir, 'console.md');

// Bare single-word commands that are not also a service, mode, file or plain word.
const SINGLE = new Set(['status', 'bootinfo', 'mppt', 'sweep', 'restart', 'tasks', 'uptime', 'iset', 'vset',
  'ovset', 'hostname', 'wsync', 'peek', 'dc', 'heap']);

function load() {
  const owners = new Map();
  for (const f of fs.readdirSync(confDir).filter((f) => f.endsWith('.md')))
    for (const k of confKeys(fs.readFileSync(path.join(confDir, f), 'utf8')))
      owners.set(k, [...(owners.get(k) ?? []), f]);
  const {cmds, vocab} = consoleCmdsVocab(fs.readFileSync(consolePage, 'utf8'));
  return {owners, cmds: new Set(cmds), vocab};
}

function keyTarget(value, owners) {
  const q = value.match(/^([a-z0-9_]+)\.conf::([A-Za-z0-9_]+)$/);
  if (q) return owners.get(q[2])?.includes(`${q[1]}.md`) ? [path.join(confDir, `${q[1]}.md`), q[2]] : null;
  const m = value.match(/^([A-Za-z0-9]+_[A-Za-z0-9_]+)(=.*)?$/);
  const pages = m && owners.get(m[1]);
  return pages?.length === 1 ? [path.join(confDir, pages[0]), m[1]] : null;
}

const ARG = /^(<.*|\[.*|[-+]?\d.*|0x.*|N|…|\.\.\.)$/;

function cmdTarget(value, cmds, vocab) {
  const words = cmdOf(value).split(' ');
  while (words.length && !cmds.has(words.join(' '))) words.pop();
  const cmd = words.join(' ');
  if (!cmd) return null;
  const rest = value.trim().split(/\s+/).slice(words.length);
  if (!rest.length && !cmd.includes('-') && !SINGLE.has(cmd)) return null;
  // after a bare base command, the next word must be an argument or a word of its documented forms
  const next = rest[0]?.split(/[|/]/)[0];
  if (words.length === 1 && next !== undefined && !ARG.test(next) && !vocab.get(cmd)?.has(next)) return null;
  return [consolePage, cmdId(cmd)];
}

export default function confKeyLinks() {
  return (tree, file) => {
    const {owners, cmds, vocab} = load();
    const linked = new Set();
    const edits = [];
    for (const node of tree.children) {
      if (node.type === 'heading') {
        linked.clear();
        continue;
      }
      visitParents(node, 'inlineCode', (code, ancestors) => {
        if (ancestors.some((a) => a.type === 'link' || a.type === 'linkReference')) return;
        const t = keyTarget(code.value, owners) ?? cmdTarget(code.value, cmds, vocab);
        if (!t) return;
        const [abs, id] = t;
        if (abs === file.path || linked.has(id)) return;
        linked.add(id);
        edits.push([code, ancestors.at(-1), `${path.relative(path.dirname(file.path), abs)}#${id}`]);
      });
    }
    for (const [code, parent, url] of edits) {
      const i = parent.children.indexOf(code);
      parent.children[i] = {type: 'link', url, children: [code]};
    }
  };
}
