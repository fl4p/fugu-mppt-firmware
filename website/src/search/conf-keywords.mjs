// Adds the keys of a config reference page's `| key | ...` tables (and the console page's commands)
// to its front-matter keywords, so the local search ranks the defining page above pages that mention one.
import path from 'node:path';
import {consoleCmds} from './console-cmds.mjs';

const confDir = path.join('docs', 'reference', 'config') + path.sep;

export function confKeys(md) {
  const keys = new Set();
  let inKeyTable = false;
  for (const line of md.split('\n')) {
    if (!line.startsWith('|')) {
      inKeyTable = false;
      continue;
    }
    const first = line.split('|')[1].trim();
    if (first === 'key') inKeyTable = true;
    else if (inKeyTable) for (const m of first.matchAll(/`([A-Za-z0-9_]+)`/g)) keys.add(m[1]);
  }
  return [...keys];
}

const consolePage = path.join('docs', 'reference', 'console.md');

export async function parseFrontMatter(params) {
  const result = await params.defaultParseFrontMatter(params);
  const isConsole = params.filePath.endsWith(consolePage);
  if (!isConsole && !params.filePath.includes(confDir)) return result;
  const keys = isConsole ? consoleCmds(result.content) : confKeys(result.content);
  if (keys.length) {
    const fm = result.frontMatter;
    fm.keywords = [...new Set([...(fm.keywords ?? []), ...keys])];
  }
  return result;
}
