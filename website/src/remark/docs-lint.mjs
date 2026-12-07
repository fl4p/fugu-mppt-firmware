// Fails the build when a published page reads like a research scratchpad or an agent transcript.
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {visit} from 'unist-util-visit';
import {toString} from 'mdast-util-to-string';

const docsDir = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../../docs');

const SCRATCH_HEADING = /^\s*(\d+[a-z]?\.?\s*)?(bottom line|tl;?\s*dr|provenance|search record|independent review|(source )?access log|review notes?)\b/i;
const TRANSCRIPT_LINE = /^\s*(LLM|User|Assistant|Human|AI)\s*>/m;
const AI_NAME = /\b(codex|claude|chatgpt|gpt-\d)\b/i;
const PLACEHOLDER = /LLM generated placeholder/i;
const MAX_HEADING_WORDS = 6;

function headingProblem(text) {
  const label = text.replace(/^\s*\d+(\.\d+)*[a-z]?\.?\s+/i, '').trim();
  if (label.endsWith('?')) return `question heading "${text}"`;
  const words = label.split(/\s+/).filter((w) => /[\p{L}\p{N}]/u.test(w)).length;
  if (words > MAX_HEADING_WORDS) return `heading "${text}" has ${words} words (max ${MAX_HEADING_WORDS}; use a short label)`;
}

const CONF_DIR = path.join('reference', 'config') + path.sep;
const CONF_NO_KEYS = new Set(['index.md', 'examples.md']);

// Config reference key tables feed the #key row anchors and search keywords (website/CLAUDE.md).
function confTableProblems(tree, rel) {
  if (!rel.startsWith(CONF_DIR) || CONF_NO_KEYS.has(path.basename(rel))) return [];
  const problems = [];
  let keyTables = 0;
  visit(tree, 'table', (table) => {
    const [head, ...rows] = table.children;
    const first = toString(head.children[0] ?? '').trim();
    if (first.toLowerCase() === 'key' && first !== 'key') problems.push(`key table header "${first}" (must be "key")`);
    if (first !== 'key') return;
    keyTables++;
    for (const row of rows) {
      const cell = row.children[0];
      if (!cell?.children.some((n) => n.type === 'inlineCode'))
        problems.push(`key table row "${toString(cell ?? '').trim().slice(0, 40)}" without a \`key\``);
    }
  });
  if (!keyTables) problems.push('no table with first header cell "key"');
  return problems;
}

export default function docsLint({allowAiNames = []} = {}) {
  return (tree, file) => {
    const rel = path.relative(docsDir, file.path);
    const problems = [];
    visit(tree, 'heading', (node) => {
      const text = toString(node);
      if (SCRATCH_HEADING.test(text)) problems.push(`heading "${text}"`);
      const p = headingProblem(text);
      if (p) problems.push(p);
    });
    visit(tree, 'text', (node) => {
      if (TRANSCRIPT_LINE.test(node.value)) problems.push(`transcript line "${node.value.trim().slice(0, 60)}"`);
      if (PLACEHOLDER.test(node.value)) problems.push('LLM-placeholder line (not shown on published pages)');
      const m = !allowAiNames.includes(rel) && node.value.match(AI_NAME);
      if (m) problems.push(`"${m[0]}" in prose`);
    });
    const conf = confTableProblems(tree, rel);
    if (!problems.length && !conf.length) return;
    const msg = [
      problems.length && `${rel}: reads like a scratchpad, not documentation (CLAUDE.md "Documentation site"): ${problems.join('; ')}`,
      conf.length && `${rel}: config key table (website/CLAUDE.md): ${conf.join('; ')}`,
    ].filter(Boolean).join('\n');
    // Production builds fail; the dev server only warns so one page can't take the whole site down mid-edit.
    if (process.env.NODE_ENV === 'production') throw new Error(msg);
    console.warn(`[docs-lint] ${msg}`);
  };
}
