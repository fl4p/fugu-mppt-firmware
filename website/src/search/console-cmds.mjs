// Console commands of reference/console.md: the leading lowercase words of each backticked form in
// the first cell of its `| Command | Description |` tables (`svc on <name>` -> `svc on`).
export const cmdOf = (code) => {
  const words = [];
  for (const w of code.trim().split(/\s+/)) {
    if (!/^[a-z][a-z0-9-]*$/.test(w)) break;
    words.push(w);
  }
  return words.join(' ');
};

export const cmdId = (cmd) => `cmd-${cmd.replace(/ /g, '-')}`;

// Commands, and per base command the literal words its documented forms use (`sync [on|off]` -> on, off).
export function consoleCmdsVocab(md) {
  const cmds = new Set();
  const vocab = new Map();
  let inTable = false;
  for (const line of md.split('\n')) {
    if (!line.startsWith('|')) {
      inTable = false;
      continue;
    }
    const cells = line.split(/(?<!\\)\|/).map((c) => c.trim());
    if (cells[1] === 'Command' && cells[2] === 'Description') {
      inTable = true;
      continue;
    }
    if (!inTable) continue;
    for (const m of cells[1].matchAll(/`([^`]+)`/g)) {
      const c = cmdOf(m[1]);
      if (!c) continue;
      cmds.add(c);
      const base = c.split(' ')[0];
      const v = vocab.get(base) ?? new Set();
      for (const w of m[1].replace(/\\\|/g, '|').match(/[a-z][a-z0-9_-]*/g) ?? []) v.add(w);
      vocab.set(base, v);
    }
  }
  for (const c of [...cmds]) cmds.add(c.split(' ')[0]);
  return {cmds: [...cmds], vocab};
}

export const consoleCmds = (md) => consoleCmdsVocab(md).cmds;
