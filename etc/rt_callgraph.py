#!/usr/bin/env python3
"""Static call graph of an esp32s3 ELF: which blocking or other-CPU-stopping functions are reachable from given roots.

  etc/rt_callgraph.py rt <elf>      # from loopRT + RT-core ISRs to locks, waits, heap, IPC, flash
  etc/rt_callgraph.py confirm <elf> # from the OTA-confirm calls to cache-disable / other-CPU stall / IPC
  etc/rt_callgraph.py path <elf> --root RE --sink RE
  etc/rt_callgraph.py flash <elf>   # flash functions reachable from the rt roots (direct edges only by default)
  etc/rt_callgraph.py check <elf> [--baseline main/rt_reach.baseline] [--update]
                                    # CI guard: flash calls and blocking sinks of the IRAM RT path vs a baseline

Each function is decoded from its symbol for its symbol size (literal pools sit between functions), so the decode
cannot lose sync the way objdump does on this toolchain. Edges, by kind:
  call   callN / l32r+callx to a known function
  ptr    callx through a word loaded from a constant address (e.g. a const ops table)
  virt   callx through vptr slot k: every vtable's slot k (over-approximates: no type information)
  ref    a function address loaded with l32r but not called here (callbacks, task entries)
  edge   from --edges FILE (lines "caller_regex -> callee_regex")
Shortest paths prefer call/ptr edges; a sink reached only through virt/ref edges is reported as such.
Not seen: callx through a pointer stored in RAM at runtime (unresolved sites are counted per function).
"""
import argparse, bisect, collections, glob, heapq, os, re, shutil, subprocess, sys

from elftools.elf.elffile import ELFFile

ap = argparse.ArgumentParser()
ap.add_argument('mode', choices=['rt', 'confirm', 'path', 'flash', 'check'])
ap.add_argument('elf')
ap.add_argument('--root', action='append', default=[], help='regex on demangled function names (adds to defaults)')
ap.add_argument('--sink', action='append', default=[], help='regex on demangled function names (adds to defaults)')
ap.add_argument('--no-defaults', action='store_true', help='use only --root/--sink')
ap.add_argument('--kinds', default='call,ptr,virt,ref,edge', help='edge kinds to follow')
ap.add_argument('--edges', help='extra edges file')
ap.add_argument('--iram-only', action='store_true', help='walk only through IRAM/ROM functions (what can run while flash is busy)')
ap.add_argument('--sites', action='store_true', help='list every reachable call site into each sink, with source lines')
ap.add_argument('--all-paths', action='store_true', help='print every reached sink, not only the first per name')
ap.add_argument('--baseline', default=os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'main', 'rt_reach.baseline')),
                help='check: baseline file (default: main/rt_reach.baseline of this checkout)')
ap.add_argument('--update', action='store_true', help='check: rewrite the baseline from this ELF')
ap.add_argument('--nm', default='xtensa-esp32s3-elf-nm')
a = ap.parse_args()

if not shutil.which(a.nm):
    c = sorted(glob.glob(os.path.expanduser(f'~/.espressif/tools/xtensa-esp-elf/*/xtensa-esp-elf/bin/{a.nm}')))
    if not c:
        sys.exit(f'{a.nm} not found: source idf-export.sh or pass --nm')
    a.nm = c[-1]
filt = a.nm[:-2] + 'c++filt'

DEF = {
    'rt': (
        [r'^loopRT\(', r'^adc_dma_intr$', r'^gpio_intr_service$', r'^__onPinInterrupt$',
         r'^i2c_master_isr_handler_default$', r'^SysTickIsrHandler$'],
        [r'^(__wrap_)?xQueueSemaphoreTake$', r'^xQueueTakeMutexRecursive$', r'^xQueueReceive$', r'^xQueueGenericSend$',
         r'^xEventGroupWaitBits$', r'^vTaskDelay$', r'^vTaskDelayUntil$', r'^xTaskDelayUntil$',
         r'^xPortEnterCriticalTimeout$', r'^multi_heap_malloc$', r'^multi_heap_free$', r'^heap_caps_malloc',
         r'^_lock_acquire', r'^esp_ipc_call', r'^esp_ipc_isr_', r'^spi_flash_', r'^esp_flash_', r'^esp_log_write',
         r'^esp_log_writev$', r'^esp_log$', r'^vprintf$', r'^printf$', r'^i2c_master_cmd_begin$',
         r'^ulTaskGenericNotifyTake$', r'^xTaskGenericNotifyWait$', r'^esp_cpu_stall$', r'^__cxa_throw$',
         r'^operator new', r'^malloc$', r'^free$']),
    'confirm': (
        [r'^esp_ota_mark_app_valid_cancel_rollback$', r'^bootguard_mark_healthy$', r'^esp_ota_get_state_partition$',
         r'^esp_ota_get_running_partition$'],
        [r'^spi_flash_disable_interrupts_caches_and_other_cpu', r'^spi_flash_disable_cache', r'^esp_ipc_isr_',
         r'^esp_ipc_call', r'^esp_cpu_stall$', r'^cache_hal_disable$', r'^cache_hal_suspend$', r'^Cache_Disable_',
         r'^Cache_Suspend_', r'^spi_flash_mmap', r'^spi_flash_munmap$', r'^esp_partition_mmap$',
         r'^cache_hal_invalidate_addr$', r'^Cache_Invalidate_', r'^esp_flash_erase_region$', r'^esp_flash_write$',
         r'^spi_flash_hal_.*suspend', r'^spi_flash_chip_generic_erase_sector$', r'^xPortEnterCriticalTimeout$',
         r'^xQueueSemaphoreTake$', r'^xQueueTakeMutexRecursive$']),
}
if a.mode == 'flash':
    roots_re, sinks_re = ([] if a.no_defaults else DEF['rt'][0]) + a.root, []
    if a.kinds == ap.get_default('kinds'):
        a.kinds = 'call,ptr'
elif a.mode == 'check':
    roots_re, sinks_re = DEF['rt']
    a.kinds, a.iram_only = 'call,ptr', True
elif a.mode == 'path':
    roots_re, sinks_re = a.root, a.sink
else:
    roots_re = ([] if a.no_defaults else DEF[a.mode][0]) + a.root
    sinks_re = ([] if a.no_defaults else DEF[a.mode][1]) + a.sink
if not roots_re or (a.mode != 'flash' and not sinks_re):
    sys.exit('need roots and sinks')
kinds = set(a.kinds.split(','))

# --- symbols
raw = []
for l in subprocess.run([a.nm, '-S', a.elf], capture_output=True, text=True, check=True).stdout.splitlines():
    p = l.split()
    if len(p) == 4:
        raw.append((int(p[0], 16), int(p[1], 16), p[2], p[3]))
    elif len(p) == 3 and len(p[0]) == 8:
        raw.append((int(p[0], 16), 0, p[1], p[2]))
names = sorted({r[3] for r in raw})
dem = dict(zip(names, subprocess.run([filt], input='\n'.join(names), capture_output=True, text=True,
                                     check=True).stdout.splitlines()))
CODE = lambda ad: 0x40000000 <= ad < 0x40060000 or 0x40370000 <= ad < 0x403e0000 or 0x42000000 <= ad < 0x44000000
FLASH = lambda ad: 0x42000000 <= ad < 0x44000000
fn = {}      # addr -> (size, name)
for ad, sz, t, n in raw:
    if t in 'tTwWA' and CODE(ad) and not n.startswith('$') and not n.startswith('.') \
            and not (not sz and re.fullmatch(r'_\w*(start|end|stext)', n)):  # section markers
        if ad not in fn or (fn[ad][0] == 0 and sz) or (sz == fn[ad][0] and len(dem[n]) < len(fn[ad][1])):
            fn[ad] = (sz, dem[n])
fstarts = sorted(fn)
for k, ad in enumerate(fstarts):  # sizeless (asm/ROM): up to the next symbol, capped
    sz, n = fn[ad]
    if not sz:
        nxt = fstarts[k + 1] if k + 1 < len(fstarts) else ad + 4
        fn[ad] = (min(nxt - ad, 4096), n)
data = {}    # addr -> (size, name) for data objects
for ad, sz, t, n in raw:
    if t in 'dDrRbBvV' and sz:
        data[ad] = (sz, dem[n])
dstarts = sorted(data)

# --- memory
ef = ELFFile(open(a.elf, 'rb'))
mem = []
for s in ef.iter_sections():
    if s['sh_type'] == 'SHT_PROGBITS' and s['sh_addr'] and s['sh_size']:
        mem.append((s['sh_addr'], s['sh_addr'] + s['sh_size'], s.data()))
mem.sort()
mstarts = [m[0] for m in mem]


def word(ad):
    k = bisect.bisect_right(mstarts, ad) - 1
    if k < 0 or ad + 4 > mem[k][1]:
        return None
    o = ad - mem[k][0]
    return int.from_bytes(mem[k][2][o:o + 4], 'little')


def blob(ad, n):
    k = bisect.bisect_right(mstarts, ad) - 1
    if k < 0 or ad + n > mem[k][1]:
        return None
    o = ad - mem[k][0]
    return mem[k][2][o:o + n]


def dsym(ad):
    k = bisect.bisect_right(dstarts, ad) - 1
    if k >= 0 and ad < dstarts[k] + data[dstarts[k]][0]:
        return data[dstarts[k]][1] + (f'+{ad - dstarts[k]}' if ad != dstarts[k] else '')
    return f'0x{ad:08x}'


# vtables: slot k (byte offset from the vptr) -> functions
vslot = collections.defaultdict(set)
for ad, (sz, n) in data.items():
    if n.startswith('vtable for '):
        for o in range(8, sz, 4):
            w = word(ad + o)
            if w in fn:
                vslot[o - 8].add(w)

# --- decode
E = collections.defaultdict(dict)    # caller -> {callee: kind}
unres = collections.Counter()
badcall = [0, 0]   # callN to a non-symbol / all callN: decode sanity
lockarg = collections.defaultdict(set)   # (caller, callee) -> lock object names passed in the first argument
ARG = {0: 2, 1: 6, 2: 10, 3: 14}
STRONG = {'call': 1, 'ptr': 1, 'edge': 1, 'ref': 6, 'virt': 12}


SITE = collections.defaultdict(list)   # (caller, callee) -> call-site pcs


def add(src, dst, k, pc=None):
    if pc is not None and pc not in SITE[(src, dst)]:
        SITE[(src, dst)].append(pc)
    old = E[src].get(dst)
    if old is None or STRONG[k] < STRONG[old]:
        E[src][dst] = k


def sx(v, bits):
    return v - (1 << bits) if v & (1 << (bits - 1)) else v


def flow(b, o, pc):
    """(length, branch target or None, falls through)"""
    op0 = b[o] & 0xf
    if 8 <= op0 <= 13:
        ins = b[o] | b[o + 1] << 8
        t, s, r = ins >> 4 & 0xf, ins >> 8 & 0xf, ins >> 12 & 0xf
        if op0 == 12 and t & 8:  # beqz.n / bnez.n
            return 2, pc + 4 + ((t & 3) << 4 | r), True
        if op0 == 13 and r == 15 and s == 0 and t in (0, 1):  # ret.n / retw.n
            return 2, None, False
        return 2, None, True
    if o + 3 > len(b):
        return 0, None, False
    ins = b[o] | b[o + 1] << 8 | b[o + 2] << 16
    t, s, r = ins >> 4 & 0xf, ins >> 8 & 0xf, ins >> 12 & 0xf
    op1, op2 = ins >> 16 & 0xf, ins >> 20 & 0xf
    if op0 == 6:
        n, m = t & 3, t >> 2
        if n == 0:
            return 3, pc + 4 + sx(ins >> 6, 18), False  # j
        if n == 1:
            return 3, pc + 4 + sx(ins >> 12, 12), True
        if n == 2 or (n == 3 and m >= 2) or (n == 3 and m == 1 and r in (0, 1)):
            return 3, pc + 4 + sx(ins >> 16, 8), True
        if n == 3 and m == 1 and r in (8, 9, 10):  # loop*: target is the loop end
            return 3, pc + 4 + (ins >> 16), True
        return 3, None, True
    if op0 == 7:
        return 3, pc + 4 + sx(ins >> 16, 8), True
    if op0 == 0 and op1 == 0 and op2 == 0 and r == 0:
        if (t in (8, 9) and s == 0) or t == 10:  # ret / retw / jx
            return 3, None, False
        if t == 0 and s == 0:  # ill
            return 3, None, False
    return 3, None, True


# code addresses stored in data (switch tables, callbacks): extra decode entry points
dseeds = collections.defaultdict(set)
lpads = [0, 0]   # landing pads seeded, eh_frame entries that failed to parse
for lo, hi, d in mem:
    if CODE(lo):
        continue
    for k in range(0, len(d) - 3, 4):
        w = int.from_bytes(d[k:k + 4], 'little')
        if CODE(w):
            j = bisect.bisect_right(fstarts, w) - 1
            if j >= 0 and w > fstarts[j]:
                dseeds[fstarts[j]].add(w)

def uleb(d, o):
    v = sh = 0
    while True:
        c = d[o]
        o += 1
        v |= (c & 0x7f) << sh
        sh += 7
        if not c & 0x80:
            return v, o


def enc_read(d, o, enc, base):
    """DWARF EH pointer encoding; base = address of d[0]. Returns (value, offset), value None if unsupported."""
    fmt = enc & 0x0f
    if fmt == 0x01:
        v, o2 = uleb(d, o)
    elif fmt in (0x00, 0x03, 0x0b):
        v, o2 = int.from_bytes(d[o:o + 4], 'little', signed=fmt == 0x0b), o + 4
    elif fmt == 0x09:
        v, o2 = uleb(d, o)
        v -= (1 << (7 * ((o2 - o)))) if d[o2 - 1] & 0x40 else 0
    else:
        return None, o
    if enc & 0x70 == 0x10:
        v += base + o
    return (v & 0xffffffff), o2


# landing pads (C++ catch/cleanup) are entered by the unwinder, never by a branch: seed them from .eh_frame LSDAs
eh = ef.get_section_by_name('.eh_frame')
if eh is not None:
    d, ebase = eh.data(), eh['sh_addr']
    cies, o = {}, 0
    while o + 8 <= len(d):
        ln = int.from_bytes(d[o:o + 4], 'little')
        if not ln or ln == 0xffffffff:
            break
        st, end = o + 4, o + 4 + ln
        cid = int.from_bytes(d[st:st + 4], 'little')
        try:
            if cid == 0:
                q = st + 5
                aug = d[q:d.index(0, q)].decode()
                q += len(aug) + 1
                _, q = uleb(d, q)
                _, q = uleb(d, q)
                q += 1
                info = {'R': 0, 'L': None}
                if aug.startswith('z'):
                    _, q = uleb(d, q)
                    for ch in aug[1:]:
                        if ch == 'L':
                            info['L'] = d[q]
                            q += 1
                        elif ch == 'R':
                            info['R'] = d[q]
                            q += 1
                        elif ch == 'P':
                            _, q = enc_read(d, q + 1, d[q], ebase)
                info['z'] = aug.startswith('z')
                cies[o] = info
            else:
                ci = cies.get(st - cid)
                if ci and ci['L'] is not None and ci['L'] != 0xff:
                    q = st + 4
                    pc0, q = enc_read(d, q, ci['R'], ebase)
                    _, q = enc_read(d, q, ci['R'] & 0x0f, ebase)
                    _, q = uleb(d, q)
                    lsda, q = enc_read(d, q, ci['L'], ebase)
                    j = bisect.bisect_right(fstarts, pc0 or 0) - 1
                    L = blob(lsda, 64) if lsda else None
                    if L and j >= 0:
                        # header: lpstart, ttype, call-site encoding and table length
                        k = bisect.bisect_right(mstarts, lsda) - 1
                        Ld = mem[k][2][lsda - mem[k][0]:]
                        q = 0
                        lpenc = Ld[q]
                        q += 1
                        lpstart = pc0
                        if lpenc != 0xff:
                            lpstart, q = enc_read(Ld, q, lpenc, lsda)
                        tenc = Ld[q]
                        q += 1
                        if tenc != 0xff:
                            _, q = uleb(Ld, q)
                        csenc = Ld[q]
                        q += 1
                        cslen, q = uleb(Ld, q)
                        cend = q + cslen
                        while q < cend:
                            _, q = enc_read(Ld, q, csenc & 0x0f, lsda)
                            _, q = enc_read(Ld, q, csenc & 0x0f, lsda)
                            lp, q = enc_read(Ld, q, csenc & 0x0f, lsda)
                            _, q = uleb(Ld, q)
                            if lp:
                                dseeds[fstarts[j]].add(lpstart + lp)
                                lpads[0] += 1
        except (IndexError, ValueError):
            lpads[1] += 1
        o = end

for f in fstarts:
    sz, _ = fn[f]
    b = blob(f, sz)
    if b is None or not (0x40370000 <= f < 0x403e0000 or FLASH(f)):
        continue  # ROM: no bytes in the ELF
    # recursive descent: instruction starts reachable from the entry, branch targets and data-stored addresses
    starts = {}
    work = [f] + [w for w in dseeds.get(f, ()) if w < f + sz]
    while work:
        pc = work.pop()
        while f <= pc < f + sz - 1 and pc not in starts:
            n, tgt, ft = flow(b, pc - f, pc)
            if not n:
                break
            starts[pc] = n
            if tgt is not None and f <= tgt < f + sz:
                work.append(tgt)
            if not ft:
                break
            pc += n
    st = {}       # reg -> ('lit', v) | ('mem', addr) | ('vptr',) | ('slot', off)
    called = set()
    lits = set()
    nxt = None
    for pc in sorted(starts):
        if pc != nxt:
            st = {}
        nxt = pc + starts[pc]
        o = pc - f
        op0 = b[o] & 0xf
        if starts[pc] == 2:
            ins = b[o] | b[o + 1] << 8
            t, s, r = ins >> 4 & 0xf, ins >> 8 & 0xf, ins >> 12 & 0xf
            if op0 == 8:      # l32i.n
                sv = st.get(s)
                st[t] = ('mem', sv[1] + r * 4) if sv and sv[0] == 'lit' else ('slot', r * 4) if sv == ('vptr',) \
                    else ('vptr',) if r == 0 else None
            elif op0 == 13 and r == 0:  # mov.n
                st[t] = st.get(s)
            elif op0 in (10, 11):  # add.n / addi.n
                st.pop(r, None)
            elif op0 == 12 and not t & 8:  # movi.n
                st.pop(s, None)
            continue
        ins = b[o] | b[o + 1] << 8 | b[o + 2] << 16
        t, s, r = ins >> 4 & 0xf, ins >> 8 & 0xf, ins >> 12 & 0xf
        op1, op2 = ins >> 16 & 0xf, ins >> 20 & 0xf
        if op0 == 5:          # callN
            n = t & 3
            tgt = (pc & ~3) + (sx(ins >> 6, 18) << 2) + 4
            badcall[1] += 1
            badcall[0] += tgt not in fn
            if tgt not in fn and os.environ.get('RTCG_BAD'):
                print(f'bad {pc:08x} -> {tgt:08x} in {fn[f][1]}', file=sys.stderr)
            if tgt in fn:
                add(f, tgt, 'call', pc)
                called.add(tgt)
                v = st.get(ARG[n])
                if v and v[0] == 'lit':
                    lockarg[(f, tgt)].add(dsym(v[1]))
                elif v and v[0] == 'mem':
                    lockarg[(f, tgt)].add('*' + dsym(v[1]))
            for x in range(4 * n if n else 0, 16):
                st.pop(x, None)
        elif op0 == 0 and op1 == 0 and op2 == 0 and r == 0 and t >> 2 == 3:  # callxN
            n = t & 3
            v = st.get(s)
            if v and v[0] == 'lit' and v[1] in fn:
                add(f, v[1], 'call', pc)
                called.add(v[1])
                a_ = st.get(ARG[n])
                if a_ and a_[0] in ('lit', 'mem'):
                    lockarg[(f, v[1])].add(('*' if a_[0] == 'mem' else '') + dsym(a_[1]))
            elif v and v[0] == 'mem' and word(v[1]) in fn:
                add(f, word(v[1]), 'ptr', pc)
                called.add(word(v[1]))
            elif v and v[0] == 'slot' and vslot.get(v[1]):
                for g in vslot[v[1]]:
                    add(f, g, 'virt', pc)
            else:
                unres[f] += 1
            for x in range(4 * n if n else 0, 16):
                st.pop(x, None)
        elif op0 == 1:        # l32r
            lit = ((pc + 3) & ~3) + (((ins >> 8) & 0xffff) - 0x10000) * 4
            v = word(lit)
            st[t] = ('lit', v) if v is not None else None
            if v in fn:
                lits.add(v)
        elif op0 == 2 and r == 2:  # l32i
            sv = st.get(s)
            off = (ins >> 16 & 0xff) * 4
            st[t] = ('mem', sv[1] + off) if sv and sv[0] == 'lit' else ('slot', off) if sv == ('vptr',) \
                else ('vptr',) if off == 0 else None
        elif op0 == 0 and op1 == 0 and op2 == 2 and s == t:  # mov (or)
            st[r] = st.get(s)
        elif op0 == 0:
            st.pop(r, None)
        elif op0 in (2, 3, 4):
            st.pop(t, None)
    for v in lits - called:
        add(f, v, 'ref')

if a.edges:
    for l in open(a.edges):
        l = l.split('#')[0].strip()
        if '->' not in l:
            continue
        x, y = (re.compile(p.strip()) for p in l.split('->'))
        xs = [ad for ad in fn if x.search(fn[ad][1])]
        ys = [ad for ad in fn if y.search(fn[ad][1])]
        for p in xs:
            for q in ys:
                add(p, q, 'edge')


def match(res):
    rx = [re.compile(p) for p in res]
    return {ad for ad in fn if any(r.search(fn[ad][1]) for r in rx)}


roots = match(roots_re)
if not roots:
    sys.exit(f'no function matches the roots {roots_re}')
missing = [p for p in roots_re if not match([p])]

sinks_pre = match(sinks_re) if sinks_re else set()
# Dijkstra from all roots
dist, prev = {}, {}
pq = [(0, r) for r in roots]
for r in roots:
    dist[r] = 0
heapq.heapify(pq)
while pq:
    d, u = heapq.heappop(pq)
    if d > dist[u] or (a.iram_only and FLASH(u) and u not in roots):
        continue  # --iram-only: a flash function is reached but not walked through
    for v, k in E.get(u, {}).items():
        if k not in kinds:
            continue
        nd = d + STRONG[k]
        if nd < dist.get(v, 1 << 30):
            dist[v], prev[v] = nd, (u, k)
            heapq.heappush(pq, (nd, v))


def path(v):
    out = []
    while v in prev:
        u, k = prev[v]
        out.append((v, k))
        v = u
    out.append((v, 'root'))
    return out[::-1]


def fmt(p):
    s = []
    for i, (ad, k) in enumerate(p):
        tag = '' if k in ('root', 'call') else f'[{k}] '
        loc = ' (flash)' if FLASH(ad) else ''
        site = SITE.get((p[i - 1][0], ad)) if i else None
        s.append(f'{tag}{fn[ad][1]}{loc}' + (f'  @{site[0]:08x}' if site else ''))
    return '\n      -> '.join(s)


def weak(p):
    return sorted({k for _, k in p if k not in ('root', 'call', 'ptr', 'edge')})


print(f'decode: {badcall[0]} of {badcall[1]} callN targets are not a function start; {lpads[0]} landing pads' + (f', {lpads[1]} unparsed eh_frame entries' if lpads[1] else ''))
print(f'{len(fn)} functions, {sum(len(v) for v in E.values())} edges; roots: {len(roots)}; '
      f'reachable: {len(dist)} (kinds {",".join(sorted(kinds))})')
if missing:
    print(f'roots not in this ELF: {missing}')

if a.mode == 'check':
    def norm(n):
        return re.sub(r'[$.](isra|part|constprop|cold|lto_priv)[$.]\d+', '', n)

    bad = []
    if missing:
        bad.append(f'roots not in this ELF: {missing}')
    if len(dist) < 50:
        bad.append(f'only {len(dist)} functions reached')
    if badcall[0] > 0.02 * badcall[1]:
        bad.append(f'decode: {badcall[0]} of {badcall[1]} call targets missed')
    if bad:
        print('cannot evaluate: ' + '; '.join(bad))
        sys.exit(2)
    cur = {}
    for u in dist:
        if FLASH(u) and u not in roots:
            continue
        for v, k in E.get(u, {}).items():
            if k not in kinds:
                continue
            if FLASH(v):
                cur.setdefault(f'flash {norm(fn[v][1])} <- {norm(fn[u][1])}', (u, v))
            if v in sinks_pre:
                cur.setdefault(f'sink {norm(fn[v][1])} <- {norm(fn[u][1])}', (u, v))
    if a.update:
        with open(a.baseline, 'w') as w:
            w.write('# etc/rt_callgraph.py check <fleet elf> --baseline <this> --update\n'
                    '# flash: flash functions called from IRAM code the RT loop and RT-core ISRs reach, as callee <- caller\n'
                    '# sink: blocking or CPU-stopping calls from that IRAM code, as sink <- caller\n')
            w.writelines(k + '\n' for k in sorted(cur))
        print(f'wrote {a.baseline}: {len(cur)} entries')
        sys.exit(0)
    if not os.path.exists(a.baseline):
        print(f'{a.baseline} missing (--update writes it)')
        sys.exit(2)
    base = {l.strip() for l in open(a.baseline) if l.strip() and not l.startswith('#')}
    new, gone = sorted(set(cur) - base), sorted(base - set(cur))
    for k in new:
        u, v = cur[k]
        print(f'NEW {k}\n      {fmt(path(u) + [(v, E[u][v])])}')
    for k in gone:
        print(f'GONE {k}')
    if new or gone:
        print(f'{len(new)} new, {len(gone)} gone vs {a.baseline}. A new flash call from the RT path runs from flash on '
              f'every call (move it to IRAM: main/rt_iram*.lf); a new sink can block the RT loop. If intended, '
              f'rerun with --update and commit the baseline.')
        sys.exit(1)
    print(f'{len(cur)} entries match {a.baseline}')
    sys.exit(0)

if a.mode == 'flash':
    fl = sorted((d, ad) for ad, d in dist.items() if FLASH(ad))
    for d, ad in fl:
        print(f'{fn[ad][1]}\n      via {fmt(path(ad))}')
    print(f'{len(fl)} flash functions reachable', file=sys.stderr)
    sys.exit(0)

sinks = match(sinks_re)
nosink = [p for p in sinks_re if not match([p])]
if nosink:
    print(f'sinks not in this ELF: {nosink}')
hit = sorted((dist[s], s) for s in sinks if s in dist)
seen = set()
for d, s in hit:
    n = fn[s][1]
    if n in seen and not a.all_paths:
        continue
    seen.add(n)
    p = path(s)
    w = weak(p)
    args = set()
    if len(p) > 1:
        args = lockarg.get((p[-2][0], s), set())
    print(f'\n== {n}  ({"only via " + ",".join(w) if w else "direct"}, cost {d})'
          + (f'  arg: {", ".join(sorted(args))}' if args else ''))
    print('      ' + fmt(p))
    # unresolved indirect calls along the path
    u = [(fn[ad][1], unres[ad]) for ad, _ in p if unres[ad]]
    if u:
        print('      unresolved callx on path: ' + ', '.join(f'{x} ({c})' for x, c in u))
if a.sites:
    a2l = a.nm[:-2] + 'addr2line'
    rows = [(fn[s][1], u, pc) for _, s in hit for u in dist
            if s in E.get(u, {}) and E[u][s] in kinds for pc in SITE.get((u, s), ())]
    print('\n== call sites into sinks (caller, site, source innermost first)')
    for name, u, pc in sorted(rows):
        loc = subprocess.run([a2l, '-i', '-e', a.elf, f'0x{pc:x}'], capture_output=True, text=True).stdout.split()
        loc = [re.sub(r'^.*?/((managed_)?components|src|cores|libraries)/', r'\1/', x) for x in loc if '/' in x]
        print(f'  {name:28s} <- {fn[u][1][:48]:48s} @{pc:08x}  {" < ".join(loc[:3])}')
print(f'\n{len(seen)} sink functions reachable; {sum(1 for ad in dist if unres[ad])} reachable functions have '
      f'{sum(unres[ad] for ad in dist)} unresolved callx sites', file=sys.stderr)
