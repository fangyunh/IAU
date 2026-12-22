"""post_resize.tcl (POST_RESIZE_TCL, Task 6 r4 lever) in tclsh with the OpenROAD commands stubbed: repair_design_helper
repeats until no max-slew and no max-cap violator is left, at most 3 extra passes, one IAU2_POST_RESIZE line per count."""
import os
import subprocess
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
HOOK = os.path.join(ROOT, 'rtl/iau/pnr/post_resize.tcl')
# counts: (slew, cap) after 0, 1, 2, ... repair passes (the last entry repeats); estimate_parasitics must precede a count
STUB = r'''
set ::seq {%s}; set ::calls 0; set ::est 0
proc estimate_parasitics {args} { if {$args ne "-placement"} { error "args $args" }; set ::est 1 }
proc cur {} { if {!$::est} { error "count before estimate_parasitics" }; lindex $::seq [expr {min($::calls, [llength $::seq] - 1)}] }
namespace eval sta {
  proc max_slew_violation_count {} { lindex [::cur] 0 }
  proc max_capacitance_violation_count {} { lindex [::cur] 1 }
}
proc repair_design_helper {} { incr ::calls; set ::est 0 }
source %s
puts "CALLS $::calls"
'''


def run(seq):
    tcl = STUB % (' '.join('{%d %d}' % c for c in seq), HOOK)
    r = subprocess.run(['tclsh'], input=tcl, capture_output=True, text=True)
    if r.returncode:
        raise AssertionError(r.stderr)
    lines = r.stdout.split('\n')
    return [ln for ln in lines if ln.startswith('IAU2_POST_RESIZE')], int(next(ln for ln in lines if ln.startswith('CALLS')).split()[1])


class T(unittest.TestCase):
    def test_second_pass_clears(self):
        # round 3 3_4: 40,554 max-slew pins after the ORFS pass, 0 after one more (t6r4an/d2.log)
        out, calls = run([(40554, 0), (0, 0)])
        self.assertEqual(calls, 1)
        self.assertEqual(out, ['IAU2_POST_RESIZE pass 0 max_slew=40554 max_cap=0', 'IAU2_POST_RESIZE pass 1 max_slew=0 max_cap=0'])

    def test_clean_no_pass(self):
        self.assertEqual(run([(0, 0)]), (['IAU2_POST_RESIZE pass 0 max_slew=0 max_cap=0'], 0))

    def test_cap_only(self):
        out, calls = run([(0, 3), (0, 0)])
        self.assertEqual(calls, 1)

    def test_bounded(self):
        # never converges: 3 extra passes, then stop with the count left (the run goes on; the metrics show it)
        out, calls = run([(100, 2), (50, 1), (20, 1), (10, 1), (5, 1)])
        self.assertEqual(calls, 3)
        self.assertEqual(out[-1], 'IAU2_POST_RESIZE pass 3 max_slew=10 max_cap=1')
        self.assertEqual(len(out), 4)


if __name__ == '__main__':
    unittest.main()
