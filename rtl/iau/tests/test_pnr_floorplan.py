import math
import os
import re
import subprocess
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
FP = os.path.join(ROOT, 'rtl/iau/pnr/floorplan.py')
W, HA, HB, HALO, STD, UTIL, GROWTH = 30.348, 45.36, 25.92, 2.0, 10000.0, 0.60, 0.15
# 3 groups: u_st.u_cmd 5 x tall, u_sl.u_fl 2 x short, u_xx (any other prefix) 1 x short
BANKS = [('srambank_ta', 'u_st.u_cmd', 5), ('srambank_tb', 'u_sl.u_fl', 2), ('srambank_tb', 'u_xx', 1)]
PORTS = [('input', 'clk', 1), ('input', 'rst_n', 1), ('output', 'mr_a', 4), ('input', 'dq_b', 8), ('output', 'x', 1)]


def toy(d):
    lines = ['module toy(%s);' % ', '.join(p for _, p, _ in PORTS)]
    lines += ['  %s %s%s;' % (k, '[%d:0] ' % (n - 1) if n > 1 else '', p) for k, p, n in PORTS]
    for m, g, n in BANKS:
        for i in range(n):
            lines += ['  %s \\%s.g_banked.g_row[%d].g_col[0].g_bank.u_bank  (' % (m, g, i), '    .clk(clk)', '  );']
    lines.append('endmodule')
    open(os.path.join(d, 'n.v'), 'w').write('\n'.join(lines) + '\n')
    for m, h in (('srambank_ta', HA), ('srambank_tb', HB)):
        open(os.path.join(d, m + '.lef'), 'w').write('MACRO %s\n  CLASS BLOCK ;\n  SIZE %.3f BY %.2f ;\nEND %s\n' % (m, W, h, m))
    mac = 5 * W * HA + 3 * W * HB
    open(os.path.join(d, 'area.rpt'), 'w').write("   Chip area for module '\\toy': %.6f\n" % (STD + mac))


def on(v, g):
    return abs(v / g - round(v / g)) < 1e-6


def run_fp(d, *extra):
    out = os.path.join(d, 'pnr_toy')
    r = subprocess.run(['python3', '-I', FP, '--netlist', os.path.join(d, 'n.v'), '--lef-dir', d, '--area',
                        os.path.join(d, 'area.rpt'), '--util', str(UTIL), '--growth', str(GROWTH), '--halo',
                        str(HALO), '--out', out] + list(extra), capture_output=True, text=True)
    return out, r


class T(unittest.TestCase):
    def test_channel(self):
        # lever (Task 6): a std-cell channel beside every macro column that does not touch the logic band
        with tempfile.TemporaryDirectory() as d:
            toy(d)
            out, r = run_fp(d, '--channel', '8.6')
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            cols = int(re.search(r' cols=(\d+) ', r.stdout).group(1))
            mk = open(os.path.join(out, 'fp.mk')).read()
            cx0, cy0, cx1, cy1 = map(float, re.search(r'CORE_AREA *= *(\S+) (\S+) (\S+) (\S+)', mk).groups())
            bx0, bx1 = map(float, re.search(r'IAU2_LOGIC_BAND *= *(\S+) (\S+)', mk).groups())
            xs = sorted({float(x) for x in re.findall(r'-location \{(\S+) ', open(os.path.join(out, 'mpl.tcl')).read())})
            self.assertEqual(len(xs), cols)
            pitch = math.ceil((W + 2 * HALO) / 0.432 - 1e-9) * 0.432
            ch = math.ceil(8.6 / 0.432 - 1e-9) * 0.432
            # free std-cell width left and right of each column (neighbour column, band or core edge), halo excluded
            left, right = sorted(x for x in xs if x < bx0), sorted(x for x in xs if x > bx0)
            for x in xs:
                lo = max([cx0] + [e + W + HALO for e in xs if e < x] + ([bx1] if x > bx0 else []))
                hi = min([cx1] + [e - HALO for e in xs if e > x] + ([bx0] if x < bx0 else []))
                touches_band = 0 <= bx0 - (x + W) <= pitch - W + 1e-6 or 0 <= x - bx1 <= pitch - W + 1e-6
                self.assertTrue(touches_band or (x - HALO) - lo >= ch - 1e-6 or hi - (x + W + HALO) >= ch - 1e-6, (x, lo, hi))
            nch = len(left) // 2 + len(right) // 2
            self.assertGreater(nch, 0)
            self.assertAlmostEqual(cx1 - cx0, cols * pitch + (bx1 - bx0) + nch * ch, places=3)

    def test_toy(self):
        with tempfile.TemporaryDirectory() as d:
            toy(d)
            out, r = run_fp(d)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            fpl = re.search(r'^FP pnr_toy core_um=([\d.]+)x([\d.]+) core_mm2=[\d.]+ die_mm2=[\d.]+ cols=(\d+) macros=8 '
                            r'logic_band_um=([\d.]+)$', r.stdout, re.M)
            self.assertIsNotNone(fpl, r.stdout)
            # H rule (PR-4.5): the squarest core within 10 % of the least area; the least alone is 662.688 x 49.680
            self.assertEqual(fpl.group(1, 2), ('515.376', '70.200'))
            mk = open(os.path.join(out, 'fp.mk')).read()
            cx0, cy0, cx1, cy1 = map(float, re.search(r'CORE_AREA *= *(\S+) (\S+) (\S+) (\S+)', mk).groups())
            bx0, bx1 = map(float, re.search(r'IAU2_LOGIC_BAND *= *(\S+) (\S+)', mk).groups())
            self.assertAlmostEqual(bx1 - bx0, float(fpl.group(4)), places=3)
            # macros: escaped odb names, snapped, inside the core, outside the band, no overlap, one group per column
            ht = {'srambank_ta': HA, 'srambank_tb': HB}
            mtype = {}
            for m, g, n in BANKS:
                for i in range(n):
                    mtype['%s.g_banked.g_row\\[%d\\].g_col\\[0\\].g_bank.u_bank' % (g, i)] = (m, g)
            rects, colgrp = [], {}
            for name, x, y in re.findall(r'^place_macro -macro_name \{(\S+)\} -location \{(\S+) (\S+)\} -orientation R0 -exact$',
                                         open(os.path.join(out, 'mpl.tcl')).read(), re.M):
                x, y = float(x), float(y)
                m, g = mtype.pop(name)
                self.assertTrue(on(x, 0.432) and on(y, 1.08), (name, x, y))
                self.assertTrue(cx0 <= x and x + W <= cx1 and cy0 <= y and y + ht[m] <= cy1, (name, x, y))
                self.assertTrue(x + W <= bx0 or x >= bx1, (name, x, bx0, bx1))
                self.assertEqual(colgrp.setdefault(x, g), g)
                rects.append((x, y, x + W, y + ht[m]))
            self.assertEqual(mtype, {})
            for i, a in enumerate(rects):
                for b in rects[i + 1:]:
                    self.assertTrue(a[2] <= b[0] or b[2] <= a[0] or a[3] <= b[1] or b[3] <= a[1], (a, b))
            # core area against the formula: macro columns + std area x (1 + growth) / util spread over the core height
            h = cy1 - cy0
            pitch = math.ceil((W + 2 * HALO) / 0.432 - 1e-9) * 0.432
            formula = (int(fpl.group(3)) * pitch + STD * (1 + GROWTH) / UTIL / h) * h
            self.assertLess(abs((cx1 - cx0) * h - formula) / formula, 0.01)
            # IO: every port bit in one region, inside the band; memory face bottom, the rest top
            io = open(os.path.join(out, 'io.tcl')).read()
            seen = {}
            for names, edge, a, b in re.findall(r'^set_io_pin_constraint -pin_names \{([^}]*)\} -region (top|bottom):(\S+)-(\S+)$',
                                                io, re.M):
                self.assertTrue(bx0 <= float(a) < float(b) <= bx1, (a, b, bx0, bx1))
                for n in names.split():
                    self.assertNotIn(n, seen)
                    seen[n] = edge
            self.assertEqual(len(seen), 15)
            self.assertEqual({n for n, e in seen.items() if e == 'bottom'}, {'mr_a[%d]' % i for i in range(4)})
            self.assertEqual(seen['clk'], 'top')
            self.assertEqual(seen['rst_n'], 'top')


if __name__ == '__main__':
    unittest.main()
