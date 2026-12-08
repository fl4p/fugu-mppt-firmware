#!/usr/bin/env python3
"""Check website/docs/reference/console.md against the firmware's console commands.

- every name registered in src/console/cli.cpp (aliases included) appears in the first cell of a
  `| Command | Description |` row, and every command named there is registered (rows marked host-only aside);
- every kRoCmds entry (src/console/con_guard.h) names a registered command, and the read-only table
  (`| Command | Allowed arguments |`) lists the same commands with the same arguments.

Exit 1 on any mismatch.
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CLI = 'src/console/cli.cpp'
GUARD = 'src/console/con_guard.h'
DOC = 'website/docs/reference/console.md'

REG_RE = re.compile(r'\bcli\.add(?:Command|BoundlessCmd|SingleArgCmd)\("([^"]+)"')
CMD_RE = re.compile(r'[a-z?][a-z0-9-]*')


_TOKEN_RE = re.compile(r'"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'|//[^\n]*|/\*.*?\*/', re.S)


def code_only(src):
    """`src` without comments and without `#if 0` blocks; string and char literals kept."""
    src = _TOKEN_RE.sub(lambda m: m.group() if m.group()[0] in '"\'' else ' ', src)
    out, skip = [], 0
    for line in src.splitlines():
        d = line.strip()
        if skip:
            skip += d.startswith('#if') - d.startswith('#endif')
            if skip == 1 and re.match(r'#(else|elif)\b', d):
                skip = 0
        elif re.match(r'#if\s+0\b', d):
            skip = 1
        else:
            out.append(line)
    return '\n'.join(out)


def registered(cli_src):
    """{name: registration string} for every registered command name and alias ("dt,deadtime")."""
    out = {}
    for m in REG_RE.finditer(code_only(cli_src)):
        out.update((n, m.group(1)) for n in m.group(1).split(','))
    return out


def ro_entries(guard_src):
    """{names part: set of allowed values, '' = no argument, '*' = any}; a `v *` value stays as is."""
    m = re.search(r'kRoCmds\[\]\s*=\s*\{(.*?)\};', code_only(guard_src), re.S)
    if not m:
        raise SystemExit(f'{GUARD}: kRoCmds not found')
    out = {}
    for e in re.findall(r'"([^"]*)"', m.group(1)):
        names, sep, args = e.partition('|')
        out[names] = {'*'} if args == '*' else set(args.split(',')) if sep else {''}
    return out


def _rows(md, header):
    """First and second cell of each row of every table whose header row matches `header`."""
    on = False
    for line in md.splitlines():
        if re.match(header, line):
            on = True
            continue
        if not line.startswith('|'):
            on = False
            continue
        if on and not re.match(r'\|\s*-', line):
            cells = re.split(r'(?<!\\)\|', line)
            yield cells[1], cells[2] if len(cells) > 2 else ''


LEAD_RE = re.compile(r'\s*`[^`]+`(?:\s*(?:,|/)\s*`[^`]+`)*')
ALIAS_RE = re.compile(r'\(alias(?:es)?\s+([^)]*)\)')


def first_cell_names(cell):
    """Command names a row's first cell documents: the leading list of `a`, `b` / `c` spans and the
    "(alias `x`)" / "(aliases `x`, `y`)" spans; other backticked words there are mentions only."""
    spans = re.findall(r'`([^`]+)`', ''.join(ALIAS_RE.findall(cell)))
    lead = LEAD_RE.match(ALIAS_RE.sub('', cell))
    spans += re.findall(r'`([^`]+)`', lead.group()) if lead else []
    return {m.group() for c in spans for m in [CMD_RE.match(c)] if m}


def doc_commands(md):
    """(documented command names, host-only names) from the Command | Description tables."""
    doc, host = set(), set()
    for cell, _ in _rows(md, r'\|\s*Command\s*\|\s*Description\s*\|'):
        (host if 'host-only' in cell else doc).update(first_cell_names(cell))
    return doc, host


def doc_ro(md, reg):
    """{registration string: allowed values} from the read-only table: `None` = '', `Any` = '*', backticked
    values (prose such as "with or without a time" is not compared). A command in more than one row maps to
    None."""
    out = {}
    for cmds, args in _rows(md, r'\|\s*Command\s*\|\s*Allowed arguments\s*\|'):
        vals = set(re.findall(r'`([^`]+)`', args))
        if re.search(r'\bNone\b', args):
            vals.add('')
        if re.search(r'\bAny\b', args):
            vals.add('*')
        for c in re.findall(r'`([^`]+)`', cmds):
            c = reg.get(c, c)
            out[c] = None if c in out else vals
    return out


def problems(cli_src, guard_src, md):
    reg = registered(cli_src)
    doc, host = doc_commands(md)
    out = [f'{CLI}: `{n}` is registered but not in a command table of {DOC}' for n in sorted(set(reg) - doc)]
    out += [f'{DOC}: `{n}` is documented but not registered in {CLI}' for n in sorted(doc - set(reg))]
    out += [f'{DOC}: host-only `{n}` is also registered in {CLI}' for n in sorted(host & set(reg))]
    ro = ro_entries(guard_src)
    for n in sorted(ro):
        first = n.split(',')[0]
        if first not in reg:
            out.append(f'{GUARD}: kRoCmds entry `{n}` is not a registered command')
        elif reg[first] != n:  # roCmdAllowed compares the whole registration string
            out.append(f'{GUARD}: kRoCmds entry `{n}` must name the command as registered, `{reg[first]}`')
    dro = doc_ro(md, reg)
    if not dro:
        out.append(f'{DOC}: read-only table (| Command | Allowed arguments |) not found')
        return out
    out += [f'{DOC}: read-only table names `{n}`, which kRoCmds does not' for n in sorted(set(dro) - set(ro))]
    out += [f'{DOC}: read-only table misses kRoCmds entry `{n}`' for n in sorted(set(ro) - set(dro))]
    for n in sorted(set(ro) & set(dro)):
        want = {v.removesuffix(' *') for v in ro[n]}
        if dro[n] is None:
            out.append(f'{DOC}: read-only table lists `{n}` in more than one row')
        elif dro[n] != want:
            out.append(f'{DOC}: read-only `{n}` allows {sorted(dro[n])}, kRoCmds {sorted(want)}')
    return out


def main():
    read = lambda p: (ROOT / p).read_text()
    probs = problems(read(CLI), read(GUARD), read(DOC))
    for p in probs:
        print(p)
    return 1 if probs else 0


if __name__ == '__main__':
    sys.exit(main())
