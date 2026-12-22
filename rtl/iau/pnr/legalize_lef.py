"""legalize_lef.py <src_dir> <dst_dir> <bank>...: legalize SRAM bank LEFs for OpenROAD.

Writes <dst_dir>/<bank>.lef from <src_dir>/<bank>.lef:
- every RECT coordinate on the 0.001 um grid; PIN rects shrink, OBS rects grow; a PIN side whose size is already a
  whole number of grid steps keeps its size (lower edge rounded to nearest, so the rect moves <= 0.5 nm);
- SITE removed, PIN VSS USE GROUND (asserted), SIZE asserted on the 0.054 x 0.270 site grid;
- min width checked for pin rects on M3/M4/M5 only (other layers, V3/V4 cuts: no rule in the contract).
Pin names, directions and count are untouched (edits are per line)."""
import math
import os
import re
import sys
from decimal import Decimal, ROUND_HALF_UP

MINW = {'M3': 1800, 'M4': 2400, 'M5': 2400}  # tech LEF minimum widths, 1e-5 um units
RECT = re.compile(r'^(\s*RECT\s+)(\S+)\s+(\S+)\s+(\S+)\s+(\S+)(\s*;.*)$')


def snap(v, up):  # v in um (Decimal) -> um string on the 0.001 grid; up = round toward +inf
    t = v * 1000
    return '%.3f' % ((math.ceil(t) if up else math.floor(t)) / 1000)


def legalize(text, name='bank'):
    out, sec, layer, pin, snapped, pins, lef_only = [], None, None, None, 0, [], []
    for ln in text.split('\n'):
        s = ln.strip()
        if s.startswith('PIN '):
            sec, pin = 'PIN', s.split()[1]
            pins.append(pin)
            if re.match(r'sdel\b', pin):
                lef_only.append(pin)
        elif s == 'OBS':
            sec = 'OBS'
        elif s.startswith('LAYER '):
            layer = s.split()[1]
        elif s.startswith('SITE '):
            continue
        elif s == 'USE POWER ;' and pin == 'VSS':
            ln = ln.replace('POWER', 'GROUND')
        m = RECT.match(ln)
        if m:
            x1, y1, x2, y2 = (Decimal(g) for g in m.groups()[1:5])
            lo = sec == 'PIN'  # pin: lower edges up, upper down; OBS the opposite
            n = [snap(x1, lo), snap(y1, lo), snap(x2, not lo), snap(y2, not lo)]
            if lo:  # a pin side of whole grid steps keeps its size, lower edge to nearest (<= 0.5 nm shift)
                for i in (0, 1):
                    d = (x2 - x1, y2 - y1)[i]
                    if (d * 1000) % 1 == 0:
                        lo_e = ((x1, y1)[i] * 1000).quantize(1, ROUND_HALF_UP) / 1000
                        n[i], n[i + 2] = '%.3f' % lo_e, '%.3f' % (lo_e + d)
            if n != ['%.3f' % v for v in (x1, y1, x2, y2)]:
                snapped += 1
            if sec == 'PIN' and layer in MINW:
                w = min(Decimal(n[2]) - Decimal(n[0]), Decimal(n[3]) - Decimal(n[1])) * 100000
                if w < MINW[layer]:
                    raise SystemExit('%s pin %s %s rect %s below min width' % (name, pin, layer, n))
            ln = m.group(1) + ' '.join(n) + m.group(6)
        out.append(ln)
    sz = re.search(r'SIZE\s+(\S+)\s+BY\s+(\S+)', text)
    assert sz, '%s: no SIZE statement' % name
    w, h = Decimal(sz.group(1)), Decimal(sz.group(2))
    assert (w / Decimal('0.054')) % 1 == 0 and (h / Decimal('0.270')) % 1 == 0, '%s size %sx%s off site grid' % (name, w, h)
    return '\n'.join(out), snapped, '%sx%s' % (w, h), pins, lef_only


def main(a):
    src, dst, banks = a[1], a[2], a[3:]
    os.makedirs(dst, exist_ok=True)
    for b in banks:
        t = open(os.path.join(src, b + '.lef')).read()
        new, n, size, pins, lo = legalize(t, b)
        assert [p for p in re.findall(r'^\s*PIN (\S+)', new, re.M)] == pins
        assert re.findall(r'DIRECTION (\w+)', new) == re.findall(r'DIRECTION (\w+)', t)
        vss = re.search(r'PIN VSS\b.*?END VSS', new, re.S).group(0)
        assert 'USE GROUND' in vss and 'USE POWER' not in vss, b + ': VSS is not USE GROUND'
        open(os.path.join(dst, b + '.lef'), 'w').write(new)
        print('LEGAL %s snapped=%d site_removed=%d vss_ground=1 size=%s pins=%d lef_only=%s'
              % (b, n, int('SITE ' not in new), size, len(pins), ','.join(lo) or '-'))
    print('LEGAL DONE banks=%d' % len(banks))


if __name__ == '__main__':
    main(sys.argv)
