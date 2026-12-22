"""post_grt.tcl (POST_GLOBAL_ROUTE_TCL, Task 7 r1 lever, r2 second repair) in tclsh with the OpenROAD and ORFS commands
stubbed: detailed route in the GRT session, RCX as final_outputs.tcl, incremental global route started before the repair,
IAU2_ECO_DONT_USE cells excluded, repair_design and repair_timing -setup on the extracted parasitics with the IAU2_ECO_*
margins, legalize, incremental global route ended; then GRT parasitics on every net and repair_design with the
IAU2_ECO_GRT_* margins and repair_timing -setup in the GRT stage's order; LEC of both repairs (5_eco), every signal wire
removed (special nets kept), GRT estimate again, IAU2_ECO lines."""
import os
import subprocess
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
HOOK = os.path.join(ROOT, 'rtl/iau/pnr/post_grt.tcl')
# global_route.tcl does not source formal_check.tcl (gcd smoke: "invalid command name write_lec_verilog"): the hook does;
# here SCRIPTS_DIR holds a formal_check.tcl with the two LEC procs stubbed
FORMAL = '''proc write_lec_verilog {f} { rec write_lec_verilog $f $::env(LEC_AUX_VERILOG_FILES) }
proc run_lec_test {s a b} { rec run_lec_test $s $a $b }
'''
# slack values in seconds as OpenSTA returns; nets n1 n3 routed, n2 without wire, vdd special
STUB = r'''
set ::log {}; set ::wns 0.91e-12; set ::slew 28
proc rec {args} { lappend ::log $args }
proc env_var_exists_and_non_empty {v} { expr {[info exists ::env($v)] && $::env($v) ne ""} }
proc env_var_equals {v x} { expr {[info exists ::env($v)] && $::env($v) eq $x} }
proc append_env_var {l v p h} { upvar $l x
  if {(!$h && [env_var_equals $v 1]) || ($h && [env_var_exists_and_non_empty $v])} { lappend x $p; if {$h} { lappend x $::env($v) } } }
proc log_cmd {cmd args} { $cmd {*}$args }
proc detailed_route {args} { rec detailed_route {*}$args }
namespace eval drt { proc detailed_route_num_drvs {} { return 2 } }
proc define_process_corner {args} { rec define_process_corner {*}$args }
proc set_extraction_rules_file {f} { rec set_extraction_rules_file $f }
proc extract_parasitics {} { rec extract_parasitics }
proc write_spef {f} { rec write_spef $f }
proc read_spef {f} { rec read_spef $f; set ::wns -10.71e-12; set ::slew 25390 }
namespace eval est { proc set_parasitics_src {s} { rec est::set_parasitics_src $s } }
proc global_route {args} { rec global_route {*}$args }
proc repair_design {args} { rec repair_design {*}$args; set ::slew 1993 }
proc repair_timing {args} { rec repair_timing {*}$args; set ::wns 27.70e-12 }
proc detailed_placement_helper {args} { rec detailed_placement_helper {*}$args }
proc check_placement {args} { rec check_placement {*}$args }
proc set_dont_use {args} { rec set_dont_use {*}$args }
proc estimate_parasitics {args} { rec estimate_parasitics {*}$args; set ::wns 30.00e-12; set ::slew 0 }
namespace eval ord { proc get_db_block {} { return blk } }
proc blk {cmd} { switch $cmd { getNets { return {n1 n2 n3 vdd} } getInsts { return {i1 i2 i3} } } }
proc mknet {n sp w} { proc $n {cmd} "switch \$cmd { isSpecial { return $sp } getWire { return $w } }" }
mknet n1 0 w1; mknet n2 0 NULL; mknet n3 0 w3; mknet vdd 1 wv
namespace eval odb { proc dbWire_destroy {w} { rec odb::dbWire_destroy $w } }
namespace eval sta {
  proc worst_slack_cmd {m} { if {$m eq "max"} { return $::wns }; return 30.50e-12 }
  proc total_negative_slack_cmd {m} { return [expr {min($::wns, 0)}] }
  proc max_slew_violation_count {} { return $::slew }
  proc max_capacitance_violation_count {} { return 0 }
}
set rc [catch {source %s} e]
foreach c $::log { puts "CALL $c" }
if {$rc} { puts stderr $e; exit 1 }
'''
ENV = {'REPORTS_DIR': '/rep', 'RESULTS_DIR': '/res', 'RCX_RULES': '/rcx.rules', 'ENABLE_RESISTANCE_AWARE': '1',
       'GLOBAL_ROUTE_ARGS': '-congestion_report_iter_step 5 -verbose', 'IAU2_ECO_SLEW_MARGIN': '25',
       'IAU2_ECO_CAP_MARGIN': '25', 'IAU2_ECO_SETUP_MARGIN': '20', 'IAU2_ECO_LEC_AUX': '/pnr/lec_stubs.v',
       'IAU2_ECO_DONT_USE': 'HB*_ASAP7*', 'IAU2_ECO_GRT_SLEW_MARGIN': '40', 'IAU2_ECO_GRT_CAP_MARGIN': '30'}


def run(**over):
    env = dict(os.environ)
    env.update(ENV)
    for k, v in over.items():
        if v is None:
            env.pop(k, None)
        else:
            env[k] = v
    with tempfile.TemporaryDirectory() as sd:
        with open(os.path.join(sd, 'formal_check.tcl'), 'w') as f:
            f.write(FORMAL)
        env['SCRIPTS_DIR'] = sd
        r = subprocess.run(['tclsh'], input=STUB % HOOK, capture_output=True, text=True, env=env)
    lines = r.stdout.split('\n')
    return (r.returncode, r.stderr, [ln[5:] for ln in lines if ln.startswith('CALL ')],
            [ln for ln in lines if ln.startswith('IAU2_ECO')])


class T(unittest.TestCase):
    def test_order_and_lines(self):
        rc, err, calls, out = run()
        self.assertEqual(rc, 0, err)
        self.assertEqual(calls, [
            'detailed_route -output_drc /rep/5_1_eco_drc.rpt -droute_end_iter 64 -verbose 1',
            'define_process_corner -ext_model_index 0 X', 'set_extraction_rules_file /rcx.rules', 'extract_parasitics',
            'write_spef /res/5_1_eco.spef', 'read_spef /res/5_1_eco.spef',
            'write_lec_verilog 5_eco_before_lec.v /pnr/lec_stubs.v',
            'global_route -start_incremental', 'set_dont_use HB*_ASAP7*', 'est::set_parasitics_src detailed_routing',
            'repair_design -slew_margin 25 -cap_margin 25 -verbose',
            'repair_timing -setup -setup_margin 20 -repair_tns 100 -verbose',
            'detailed_placement_helper', 'check_placement -verbose',
            'global_route -end_incremental -resistance_aware -congestion_report_file /rep/congestion_post_eco.rpt',
            'estimate_parasitics -global_routing', 'repair_design -slew_margin 40 -cap_margin 30 -verbose',
            'global_route -start_incremental', 'detailed_placement_helper',
            'global_route -end_incremental -resistance_aware -congestion_report_file /rep/congestion_post_eco_grt.rpt',
            'estimate_parasitics -global_routing', 'repair_timing -setup -setup_margin 20 -repair_tns 100 -verbose',
            'global_route -start_incremental', 'detailed_placement_helper', 'check_placement -verbose',
            'global_route -end_incremental -resistance_aware -congestion_report_file /rep/congestion_post_eco_grt_timing.rpt',
            'write_lec_verilog 5_eco_after_lec.v /pnr/lec_stubs.v', 'run_lec_test 5_eco 5_eco_before_lec.v 5_eco_after_lec.v',
            'odb::dbWire_destroy w1', 'odb::dbWire_destroy w3', 'estimate_parasitics -global_routing'])
        self.assertEqual(out, [
            'IAU2_ECO grt_estimate wns_ps=0.91 tns_ps=0.00 hold_ws_ps=30.50 max_slew=28 max_cap=0 insts=3',
            'IAU2_ECO drt_drvs=2',
            'IAU2_ECO routed wns_ps=-10.71 tns_ps=-10.71 hold_ws_ps=30.50 max_slew=25390 max_cap=0 insts=3',
            'IAU2_ECO repaired wns_ps=27.70 tns_ps=0.00 hold_ws_ps=30.50 max_slew=1993 max_cap=0 insts=3',
            'IAU2_ECO routed_repair_grt wns_ps=30.00 tns_ps=0.00 hold_ws_ps=30.50 max_slew=0 max_cap=0 insts=3',
            'IAU2_ECO grt_repaired wns_ps=27.70 tns_ps=0.00 hold_ws_ps=30.50 max_slew=0 max_cap=0 insts=3',
            'IAU2_ECO wires_removed=2',
            'IAU2_ECO after_grt_estimate wns_ps=30.00 tns_ps=0.00 hold_ws_ps=30.50 max_slew=0 max_cap=0 insts=3'])

    def test_flow_route_options(self):
        # the GRT stage's own incremental routes take -allow_congestion from GLOBAL_ROUTE_ARGS and -resistance_aware
        # from ENABLE_RESISTANCE_AWARE: the hook's calls follow them
        rc, err, calls, _ = run(GLOBAL_ROUTE_ARGS='-allow_congestion -verbose', ENABLE_RESISTANCE_AWARE='0')
        self.assertEqual(rc, 0, err)
        self.assertIn('global_route -start_incremental -allow_congestion', calls)
        for r in ('', '_grt', '_grt_timing'):
            self.assertIn('global_route -end_incremental -allow_congestion -congestion_report_file '
                          f'/rep/congestion_post_eco{r}.rpt', calls)

    def test_margin_required(self):
        # no silent default: a levers file that names the hook without a margin stops the stage before any route
        for k in ('IAU2_ECO_SLEW_MARGIN', 'IAU2_ECO_CAP_MARGIN', 'IAU2_ECO_SETUP_MARGIN', 'IAU2_ECO_LEC_AUX',
                  'IAU2_ECO_DONT_USE', 'IAU2_ECO_GRT_SLEW_MARGIN', 'IAU2_ECO_GRT_CAP_MARGIN'):
            rc, _, calls, _ = run(**{k: None})
            self.assertNotEqual(rc, 0, k)
            self.assertEqual(calls, [], k)


if __name__ == '__main__':
    unittest.main()
