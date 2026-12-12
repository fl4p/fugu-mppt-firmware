import sys
tree, var = sys.argv[1], sys.argv[2]
p = tree + '/src/control/peak_scan.h'
s = open(p).read()
if 'a' in var.replace('f1', ''):
    old = '''        for (int m = 1; m <= n; ++m) {
            const float v = m > m0 ? probeHigh * (float) m * shUp : probeLow * (float) m * sh;
            // unreachable, at our own peak, or a lower peak that cannot beat us even at the best current seen
            s[m - 1] = m == m0 ? 'o' : v < vMin ? 'f' : v > 0.95f * voc ? 'v'
                       : m < m0 && !rise && iEnv > 0 && (float) m * sh * iEnv < pw * (1 + margin) ? 'i' : '+';
            if (s[m - 1] == '+') vc[nc++] = v;
        }'''
    new = '''        for (int m = 1; m <= n; ++m) {
            float v = m > m0 ? probeHigh * (float) m * shUp : probeLow * (float) m * sh;
            // below the floor: at the floor while a maximum of m substrings can lie above it (up to m + 0.5 shares)
            const bool lo = v < vMin && vMin < ((float) m + 0.5f) * sh;
            if (lo) v = vMin;
            // unreachable, at our own peak, or a lower peak that cannot beat us even at the best current seen
            s[m - 1] = m == m0 ? 'o' : v < vMin ? 'f' : v > 0.95f * voc ? 'v'
                       : m < m0 && !rise && iEnv > 0 && std::max(v, (float) m * sh) * iEnv < pw * (1 + margin) ? 'i'
                       : lo ? 'F' : '+';
            if (s[m - 1] == '+' || s[m - 1] == 'F') vc[nc++] = v;
        }'''
    assert old in s
    s = s.replace(old, new)
if 'f1' in var:
    old = '''            const bool rise = pw > riseK * pLo;'''
    new = '''            const bool rise = pw > riseK * pLo || (per && pw < pMin && pw >= pLo);'''
    assert old in s
    s = s.replace(old, new)
open(p, 'w').write(s)
