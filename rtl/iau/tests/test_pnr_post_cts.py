"""post_cts.tcl (POST_CTS_TCL) in tclsh with the OpenROAD and ORFS commands stubbed: the Task 6 r6 lever block runs one
more setup repair with the phases in IAU2_CTS_SETUP_PHASES (LEC of that step when LEC_CHECK is on), legalizes, prints
IAU2_POST_CTS_SETUP before/after and rewrites the cts final report; unset, the hook does nothing more than before."""
import os
import subprocess
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
HOOK = os.path.join(ROOT, 'rtl/iau/pnr/post_cts.tcl')
# clock port net without a bank clk pin (the first block of the hook stays off); slack values in seconds as OpenSTA returns
STUB = r'''
set ::log {}; set ::lec %d; set ::wns -16.32e-12
proc rec {args} { lappend ::log $args }
proc env_var_exists_and_non_empty {v} { expr {[info exists ::env($v)] && $::env($v) ne ""} }
namespace eval ord { proc get_db_block {} { return blk } }
proc blk {cmd args} { if {$cmd ne "findBTerm"} { error "blk $cmd" }; return bt }
proc bt {cmd} { return net }
proc net {cmd} { return {} }
proc lec_check_enabled {} { return $::lec }
proc write_lec_verilog {f} { rec write_lec_verilog $f }
proc run_lec_test {s a b} { rec run_lec_test $s $a $b }
proc repair_timing_helper {args} { rec repair_timing_helper {*}$args; set ::wns 1.49e-12 }
proc detailed_placement_helper {args} { rec detailed_placement_helper {*}$args }
proc check_placement {args} { rec check_placement {*}$args }
proc estimate_parasitics {args} { rec estimate_parasitics {*}$args }
proc report_metrics {args} { rec report_metrics {*}$args }
proc repair_clock_nets {args} { rec repair_clock_nets {*}$args }
namespace eval sta {
  proc worst_slack_cmd {m} { if {$m eq "max"} { return $::wns }; return 37.64e-12 }
  proc total_negative_slack_cmd {m} { return [expr {min($::wns, 0)}] }
  proc max_slew_violation_count {} { return 768 }
  proc max_capacitance_violation_count {} { return 0 }
}
source %s
foreach c $::log { puts "CALL $c" }
'''


def run(phases, lec=1):
    env = dict(os.environ)
    env.pop('IAU2_CTS_SETUP_PHASES', None)
    if phases is not None:
        env['IAU2_CTS_SETUP_PHASES'] = phases
    r = subprocess.run(['tclsh'], input=STUB % (lec, HOOK), capture_output=True, text=True, env=env)
    if r.returncode:
        raise AssertionError(r.stderr)
    lines = r.stdout.split('\n')
    return ([ln[5:] for ln in lines if ln.startswith('CALL ')], [ln for ln in lines if ln.startswith('IAU2_POST_CTS_SETUP')])


AFTER = ['detailed_placement_helper', 'check_placement -verbose', 'estimate_parasitics -placement', 'report_metrics 4 {cts final}']


class T(unittest.TestCase):
    def test_off(self):
        # rounds 0-5: no lever variable, the hook adds no repair and no report
        self.assertEqual(run(None), ([], []))
        self.assertEqual(run(''), ([], []))

    def test_wns_path_with_lec(self):
        calls, out = run('WNS_PATH')
        self.assertEqual(calls, ['write_lec_verilog 4_setup_before_lec.v', 'repair_timing_helper -setup -phases WNS_PATH',
                                 'write_lec_verilog 4_setup_after_lec.v',
                                 'run_lec_test 4_setup 4_setup_before_lec.v 4_setup_after_lec.v'] + AFTER)
        # round 5 4_cts.odb in memory (t6r6tr/wnspath.log): -16.32 -> +1.49 ps, hold 37.64, slew 768, cap 0
        self.assertEqual(out, ['IAU2_POST_CTS_SETUP before phases={WNS_PATH} wns_ps=-16.32 tns_ps=-16.32 hold_ws_ps=37.64 max_slew=768 max_cap=0',
                               'IAU2_POST_CTS_SETUP after phases={WNS_PATH} wns_ps=1.49 tns_ps=0.00 hold_ws_ps=37.64 max_slew=768 max_cap=0'])

    def test_no_lec(self):
        calls, out = run('WNS_PATH WNS_CONE', lec=0)
        self.assertEqual(calls, ['repair_timing_helper -setup -phases {WNS_PATH WNS_CONE}'] + AFTER)
        self.assertEqual(len(out), 2)


if __name__ == '__main__':
    unittest.main()
