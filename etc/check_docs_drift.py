#!/usr/bin/env python3
"""Docs drift checks: website/docs against the code.

1. paths     every repo path a page names in a code span or a GitHub link into this repo is tracked in git
             (submodule insides and the LOCAL_PATHS allowlist count; placeholders, globs and example paths are skipped)
2. kconfig   the build-options table lists every bool CONFIG_FUGU_* option of main/Kconfig.projbuild (no others),
             with its default (sdkconfig.defaults and sdkconfig.defaults.esp32s3 over the Kconfig default)
3. services  the services table of reference/services.md names every Service("name") in src/
4. renamed   a conf key or mode the firmware rejects with "X was renamed to Y" does not appear on a page as if current

Not covered: keys rejected as "moved to" or "no longer read" (role keys, sync keys), paths relative to src/ or to
a subproject, paths in plain text.
Exit 0 clean, 1 findings, 2 when an input could not be parsed (an empty or partial parse never passes).
Run: .venv/bin/python3 etc/check_docs_drift.py [--root DIR]
"""
import argparse
import re
import subprocess
import sys
from pathlib import Path

DOCS = "website/docs"
PATH_ROOTS = ("src", "etc", "test", "main", "config", "components", "doc", ".github", "sdkconfig.d", "website")
PATH_RE = re.compile(r"^(?:%s)/[\w.@+-]+(?:/[\w.@+-]*)*" % "|".join(re.escape(r) for r in PATH_ROOTS))
TOP_LEVEL_RE = re.compile(r"^(?:partitions\.csv|idf-export\.sh|flash\.sh|ota\.sh|provision\.py|idf_ext\.py"
                          r"|sdkconfig\.defaults(?:\.\w+)?)$")
SKIP_CHARS = set("<>*{}$…%[]")
HISTORY_RE = re.compile(r"\brenam(?:ed|es|ing)\b|old name|older firmware|earlier firmware|formerly|was named"
                        r"|were named|since removed|was removed|previously named", re.I)
EXAMPLE_PATHS = {"config/myboard"}  # placeholders the pages use as examples
LOCAL_PATHS = {"etc/mqtt.env", "etc/nat.env", "etc/config-tool/dl", "config/dl"}  # gitignored local files the pages document
GH = "https://github.com/fl4p/fugu-mppt-firmware/"


class ParseError(Exception):
    pass


def code_spans(md):
    """(line_no, text) of inline code spans and GitHub links into this repo, outside fenced blocks and outside
    tables whose header names an old value (migration tables). Relative links are the docs build's job."""
    out, fence, old_table, prev_table = [], False, False, False
    for i, line in enumerate(md.splitlines(), 1):
        if line.lstrip().startswith(("```", "~~~")):
            fence = not fence
            continue
        if fence:
            continue
        is_table = line.startswith("|")
        if is_table and not prev_table:  # the header row
            old_table = bool(re.search(r"\bold\b", line.split("|")[1] if "|" in line[1:] else "", re.I))
        prev_table = is_table
        if is_table and old_table:
            continue
        out += [(i, m) for m in re.findall(r"`([^`]+)`", line)]
        out += [(i, m) for m in re.findall(r"\]\((%s[^)\s]+)\)" % re.escape(GH), line)]
    return out


def history_lines(md):
    """line numbers inside a paragraph or list that tells a name's history (HISTORY_RE)"""
    out, block = set(), []
    for i, line in enumerate(md.splitlines() + [""], 1):
        if line.strip():
            block.append((i, line))
            continue
        if any(HISTORY_RE.search(t) for _, t in block):
            out |= {n for n, _ in block}
        block = []
    return out


def span_paths(span):
    """repo paths named in one span; a token with a placeholder or glob is skipped, the others still count"""
    span = re.sub(r"^%s(?:blob|tree)/[^/]+/" % re.escape(GH), "", span)
    out = []
    for tok in re.split(r"[\s,;()'\"]+", span):
        tok = re.sub(r"^(?:--?[\w-]+=)?(?:\.\.?/)+", "", re.sub(r"^--?[\w-]+=", "", tok))
        if not tok or SKIP_CHARS & set(tok):
            continue
        m = PATH_RE.match(tok)
        p = m.group(0) if m else (tok if TOP_LEVEL_RE.match(tok) else "")
        p = p.rstrip(".:")
        if p and p.rstrip("/") not in EXAMPLE_PATHS:
            out.append(p)
    return out


def path_findings(pages, exists):
    """pages: {rel: text}; exists(path) -> bool"""
    bad = []
    for rel, md in pages.items():
        hist = history_lines(md)
        for ln, span in code_spans(md):
            if ln in hist:
                continue
            bad += [f"{rel}:{ln}: path {p} does not exist" for p in span_paths(span) if not exists(p)]
    return bad


def make_exists(root):
    """exists(path) over the files git tracks under root, their directories, submodules and LOCAL_PATHS"""
    ls = subprocess.run(["git", "-C", str(root), "ls-files", "-s", "-z"], capture_output=True, text=True)
    if ls.returncode or not ls.stdout:
        raise ParseError(f"git ls-files failed under {root}: {ls.stderr.strip() or 'no files'}")
    files, gitlinks = set(), set()
    for ent in ls.stdout.split("\0"):
        if not ent:
            continue
        mode, path = ent.split(" ", 1)[0], ent.split("\t", 1)[1]
        (gitlinks if mode == "160000" else files).add(path)
    dirs = {str(Path(f).parent.joinpath("")) for f in files} | {p for f in files for p in
                                                                   ("/".join(f.split("/")[:k]) for k in range(1, f.count("/") + 1))}

    def exists(p):
        p = p.rstrip("/")
        return (p in files or p in dirs or p in LOCAL_PATHS
                or any(p == g or p.startswith(g + "/") for g in gitlinks))
    return exists


KCONFIG_KW = re.compile(r"^(?:config|menuconfig|menu|endmenu|choice|endchoice|if|endif|comment|source|mainmenu)\b")


def kconfig_options(kconfig, *defaults):
    """{NAME: 'on'|'off'|'cond'} for bool FUGU_* options outside a choice; each defaults text overrides the last.
    A default that is an expression, conditional or symbol is 'cond' (not compared)."""
    opts, cur, in_choice, in_help = {}, None, False, False
    for line in kconfig.splitlines():
        s = line.strip()
        if in_help:
            if not KCONFIG_KW.match(s):
                continue
            in_help = False
        if s in ("help", "---help---"):
            in_help = True
            continue
        if s.startswith("choice"):
            in_choice = True
        elif s.startswith("endchoice"):
            in_choice = False
        m = re.match(r"(?:menu)?config (FUGU_\w+)$", s)
        if m:
            cur = None if in_choice else m.group(1)
            continue
        if not cur:
            continue
        t = re.match(r"(bool|def_bool|int|hex|string|tristate)\b\s*(.*)", s)
        if t and t.group(1) == "bool":
            opts.setdefault(cur, "off")
        elif t and t.group(1) == "def_bool":
            opts[cur] = _default_value(t.group(2))
        elif t:
            opts.pop(cur, None)
            cur = None
        elif s.startswith("default ") and cur in opts:
            opts[cur] = _default_value(s[8:])
    for text in defaults:
        for m in re.finditer(r"^CONFIG_(FUGU_\w+)=(y|n)$", text, re.M):
            if m.group(1) in opts:
                opts[m.group(1)] = "on" if m.group(2) == "y" else "off"
        for m in re.finditer(r"^# CONFIG_(FUGU_\w+) is not set$", text, re.M):
            if m.group(1) in opts:
                opts[m.group(1)] = "off"
    if not opts:
        raise ParseError("no bool FUGU_* options parsed from main/Kconfig.projbuild")
    return opts


def _default_value(expr):
    expr = expr.strip()
    return {"y": "on", "n": "off"}.get(expr, "cond")


def kconfig_findings(opts, md, rel="guide/getting-started/build-options.md"):
    rows, in_tab, header = {}, False, False
    for line in md.splitlines():
        if not line.startswith("|"):
            in_tab = header = False
            continue
        if not in_tab:
            in_tab, header = True, bool(re.search(r"\|\s*Default\s*\|", line))
            continue
        m = re.match(r"\|\s*`CONFIG_(FUGU_\w+)`\s*\|([^|]*)\|", line)
        if header and m:
            rows[m.group(1)] = m.group(2).replace("\\*", "").strip().lower()
    if not rows:
        raise ParseError(f"{rel}: no `CONFIG_FUGU_*` rows in a table with a Default column")
    bad = [f"{rel}: CONFIG_{n} (Kconfig) has no table row" for n in sorted(set(opts) - set(rows))]
    bad += [f"{rel}: CONFIG_{n} is not a bool option in Kconfig" for n in sorted(set(rows) - set(opts))]
    for n in sorted(set(opts) & set(rows)):
        want, got = opts[n], (rows[n].split() or [""])[0]
        if want != "cond" and got != want:
            bad.append(f"{rel}: CONFIG_{n} default is {want}, the table says {rows[n]!r}")
    return bad


def service_names(sources):
    names = {m for txt in sources for m in re.findall(r'\bService\("([a-z][\w-]*)"', txt)}
    if not names:
        raise ParseError('no Service("name") found in src/')
    return names


def service_findings(names, md, rel="reference/services.md"):
    tab = re.search(r"^\| Name \| Conf \|.*?(?=^\s*$)", md, re.M | re.S)
    if not tab:
        raise ParseError(f"{rel}: no '| Name | Conf |' services table")
    rows = set(re.findall(r"^\| `([\w-]+)` \|", tab.group(0), re.M))
    if not rows:
        raise ParseError(f"{rel}: services table has no rows")
    bad = [f"{rel}: service {n!r} (src/) has no row in the services table" for n in sorted(names - rows)]
    bad += [f"{rel}: service {n!r} in the table is not registered in src/" for n in sorted(rows - names)]
    return bad


def renames(sources):
    """[(conf or None, old, new)] from the firmware's 'X was renamed to Y' rejections. Every string literal that
    contains 'was renamed to' must be parsed, or this raises."""
    out, sites, parsed = [], 0, 0
    for txt in sources:
        sites += len(re.findall(r'"[^"\n]*was renamed to', txt))
        for m in re.finditer(r'"(?:(\w+\.conf): )?([\w=*]+) was renamed to ([\w=*]+)', txt):
            out.append((m.group(1), m.group(2), m.group(3)))
            parsed += 1
        for m in re.finditer(r'"(\w+\.conf): (?:"\)?\s*\+\s*\w+\s*\+\s*"|%s) was renamed to ', txt):
            # the old/new names come from a loop just above the message
            head = txt[max(0, m.start() - 1200):m.start()]
            loop = head[head.rfind("for (auto"):] if "for (auto" in head else ""
            pairs = re.findall(r'\{\s*(?:std::pair\s*\{)?\s*"(\w+)",\s*"(\w+)"\s*\}', loop) if "std::pair" in loop else []
            pre = re.search(r'for \(auto (\w+)\s*:\s*\{([^}]*)\}\).*?std::string\("(\w+)"\)\s*\+\s*\1\b.*?'
                            r'std::string\("(\w+)"\)\s*\+\s*\1\b', loop, re.S)
            if pre:
                pairs = [(pre.group(3) + k, pre.group(4) + k) for k in re.findall(r'"(\w+)"', pre.group(2))]
            if not pairs:
                raise ParseError(f"{m.group(1)}: a 'was renamed to' rejection whose names could not be parsed")
            out += [(m.group(1), o, n) for o, n in pairs]
            parsed += 1
    if not out:
        raise ParseError("no 'was renamed to' rejections found in src/")
    if parsed < sites:
        raise ParseError(f"{sites - parsed} of {sites} 'was renamed to' messages in src/ could not be parsed")
    return out


def current_keys(pages):
    """first-column keys of the reference/config tables: the documented current keys"""
    keys = set()
    for rel, md in pages.items():
        if rel.startswith("reference/config/"):
            keys |= set(re.findall(r"^\| `(\w+)`", md, re.M))
    return keys


def renamed_findings(rens, pages):
    """A key that is still current in another conf file (or has no underscore) is checked only on its own conf
    page; a span that names a different conf file is skipped."""
    keys, bad = current_keys(pages), []
    for conf, old, new in rens:
        if "=" in old or old in keys or "_" in old.replace("*", "_"):
            where = pages if "=" in old or old not in keys and "_" in old.replace("*", "_") else \
                {r: t for r, t in pages.items() if conf and r == f"reference/config/{conf[:-5]}.md"}
        else:
            where = {r: t for r, t in pages.items() if conf and r == f"reference/config/{conf[:-5]}.md"}
        stem = re.compile(re.escape(old).replace(r"\*", r"\w*"))
        for rel, md in where.items():
            hist = history_lines(md)
            for ln, span in code_spans(md):
                other = {c for c in re.findall(r"\b(\w+\.conf)\b", span) if c != conf}
                if conf and other:
                    continue  # names another conf file
                for tok in re.split(r"[\s,;()]+", span):
                    tok = re.sub(r"^\w+\.conf::", "", tok)
                    name = tok if "=" in old else tok.split("=", 1)[0]
                    if stem.fullmatch(name) and ln not in hist:
                        bad.append(f"{rel}:{ln}: `{span}` was renamed to {new}" + (f" ({conf})" if conf else ""))
                        break
    return bad


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--root", default=str(Path(__file__).resolve().parents[1]))
    a = ap.parse_args(argv)
    root = Path(a.root)
    docs = root / DOCS
    try:
        pages = {str(p.relative_to(docs)): p.read_text() for p in sorted(docs.rglob("*.md*"))}
        sources = [p.read_text(errors="replace") for p in sorted((root / "src").rglob("*"))
                   if p.suffix in (".h", ".cpp", ".c")]
        if not pages or not sources:
            raise ParseError("no docs pages or no sources found under " + str(root))
        bad = path_findings(pages, make_exists(root))
        dflt = [(root / f).read_text() for f in ("sdkconfig.defaults", "sdkconfig.defaults.esp32s3") if (root / f).exists()]
        bad += kconfig_findings(kconfig_options((root / "main/Kconfig.projbuild").read_text(), *dflt),
                                pages["guide/getting-started/build-options.md"])
        bad += service_findings(service_names(sources), pages["reference/services.md"])
        bad += renamed_findings(renames(sources), pages)
    except (ParseError, KeyError, OSError) as e:
        print(f"check_docs_drift: cannot evaluate: {e}", file=sys.stderr)
        return 2
    for b in bad:
        print(b)
    print(f"check_docs_drift: {len(bad)} finding(s) in {len(pages)} pages", file=sys.stderr)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
