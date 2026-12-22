"""pre_grt.tcl (PRE_GLOBAL_ROUTE_TCL, Task 7 r2 lever) in tclsh with odb stubbed: a routing obstruction on the named
layer over every bank (block master) except windows around its signal pin shapes (halo in um); std cells, power pins
and non-R0 banks handled as stated; no silent default for the two variables."""
import os
import subprocess
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
HOOK = os.path.join(ROOT, 'rtl/iau/pnr/pre_grt.tcl')
# DBU 1000/um; bank master 10 x 6 um, signal pin d (M3 box at x 4.0-4.2, y 2.0-2.5 and an M4 box at x 3.5-4.2),
# power pin VDD across the whole bank (no window); std cell s1 (not a block) gets nothing
STUB = r'''
set ::log {}
proc rec {args} { lappend ::log $args }
proc mkobj {n body} { proc $n {cmd args} "switch \$cmd { $body default { error \"$n: \$cmd\" } }" }
mkobj blk { getDbUnitsPerMicron { return 1000 } getInsts { return $::insts } }
mkobj tech { findLayer { if {[lindex $args 0] eq "M3"} { return m3 }; return NULL } }
mkobj m3 { getName { return M3 } }
namespace eval ord { proc get_db_block {} { return blk }; proc get_db_tech {} { return tech } }
namespace eval odb { proc dbObstruction_create {b l x0 y0 x1 y1} { rec obs [$l getName] $x0 $y0 $x1 $y1 } }
proc env_var_exists_and_non_empty {v} { expr {[info exists ::env($v)] && $::env($v) ne ""} }
mkobj bankm { isBlock { return 1 } getMTerms { return {td tv} } getName { return bank } }
mkobj cellm { isBlock { return 0 } getName { return INV } }
mkobj td { getSigType { return SIGNAL } getMPins { return {pd} } getName { return d } }
mkobj tv { getSigType { return POWER } getMPins { return {pv} } getName { return VDD } }
mkobj pd { getGeometry { return {b1 b2} } }
mkobj pv { getGeometry { return {b3} } }
mkobj b1 { xMin { return 4000 } yMin { return 2000 } xMax { return 4200 } yMax { return 2500 } }
mkobj b2 { xMin { return 3500 } yMin { return 2400 } xMax { return 4200 } yMax { return 2450 } }
mkobj b3 { xMin { return 0 } yMin { return 0 } xMax { return 10000 } yMax { return 6000 } }
mkobj ibank { getMaster { return bankm } getOrient { return $::orient } getLocation { return {100000 200000} }
  getName { return u_bank } getBBox { return bbank } }
mkobj bbank { xMin { return 100000 } yMin { return 200000 } xMax { return 110000 } yMax { return 206000 } }
mkobj icell { getMaster { return cellm } getName { return s1 } }
set ::insts {icell ibank}
set ::orient R0
%s
set rc [catch {source %s} e]
foreach c $::log { puts "CALL $c" }
if {$rc} { puts stderr $e; exit 1 }
%s
'''


def run(pre='', post='', **over):
    env = dict(os.environ)
    env.update({'IAU2_BANK_RT_OBS_LAYER': 'M3', 'IAU2_BANK_RT_OBS_HALO': '0.1'})
    for k, v in over.items():
        if v is None:
            env.pop(k, None)
        else:
            env[k] = v
    r = subprocess.run(['tclsh'], input=STUB % (pre, HOOK, post), capture_output=True, text=True, env=env)
    lines = r.stdout.split('\n')
    return (r.returncode, r.stderr, [ln[5:] for ln in lines if ln.startswith('CALL ')],
            [ln for ln in lines if ln.startswith('IAU2_BANK_OBS') or ln.startswith('FREE')])


class T(unittest.TestCase):
    def test_bank_minus_pin_window(self):
        # window = bounding box of the pin's boxes (one per MPin) + 0.1 um: x 3.4-4.3, y 1.9-2.6 (bank-local), bank at (100, 200) um
        rc, err, calls, out = run()
        self.assertEqual(rc, 0, err)
        self.assertEqual(calls, [
            'obs M3 100000 200000 110000 201900',
            'obs M3 100000 201900 103400 202600', 'obs M3 104300 201900 110000 202600',
            'obs M3 100000 202600 110000 206000'])
        self.assertEqual(out, ['IAU2_BANK_OBS layer=M3 halo_um=0.1 banks=1 rects=4'])

    def test_free_rects_merge(self):
        # two windows in one slab, a window touching the box edge, and vertical merging of equal intervals
        post = '''puts "FREE [iau2_free_rects 0 0 100 100 {{10 10 20 30} {50 20 60 40} {90 50 120 60}}]"'''
        rc, err, _, out = run(post=post, pre='set ::insts {}')
        self.assertEqual(rc, 0, err)
        rects = eval(out[1][5:].replace('} {', '),(').replace('{', '((').replace('}', '))').replace(' ', ','))
        # every free rect avoids every window and the free area = box - windows
        wins = [(10, 10, 20, 30), (50, 20, 60, 40), (90, 50, 100, 60)]
        for a in rects:
            for w in wins:
                self.assertFalse(a[0] < w[2] and w[0] < a[2] and a[1] < w[3] and w[1] < a[3], (a, w))
        area = sum((a[2] - a[0]) * (a[3] - a[1]) for a in rects)
        self.assertEqual(area, 100 * 100 - 200 - 200 - 100)
        # x 60-100 is free in slabs y 20-30 and 30-40: one rect; 9 rects in all
        self.assertIn((60, 20, 100, 40), rects)
        self.assertEqual(len(rects), 9)

    def test_orientation_and_vars(self):
        rc, err, calls, _ = run(pre='set ::orient MX')
        self.assertNotEqual(rc, 0)
        self.assertIn('R0', err)
        self.assertEqual(calls, [])
        for k in ('IAU2_BANK_RT_OBS_LAYER', 'IAU2_BANK_RT_OBS_HALO'):
            rc, _, calls, _ = run(**{k: None})
            self.assertNotEqual(rc, 0, k)
            self.assertEqual(calls, [], k)
        rc, err, calls, _ = run(IAU2_BANK_RT_OBS_LAYER='M9')
        self.assertNotEqual(rc, 0)
        self.assertEqual(calls, [])


if __name__ == '__main__':
    unittest.main()
