# POST_CTS_TCL: TritonCTS skips a clock net with one sink (CTS-0041), so a block whose clock port drives a bank clk pin
# directly gets no tree, and the port wire alone broke the pin's 46.08 ps max_transition (trial80 before this hook).
# Only then (a bank clk pin on the clock port's own net): buffer that wire at 40 um, legalize (trial80 4_1_cts.log
# RSZ-0065: below 163 um wire delay grows; the pin's slew limit decides here).
set net [[[ord::get_db_block] findBTerm clk] getNet]
set direct 0
foreach it [$net getITerms] { if {[[[$it getInst] getMaster] isBlock]} { set direct 1 } }
if {$direct} {
  puts "IAU2_POST_CTS bank clk pin on the clock port net (no clock tree): repair_clock_nets -max_wire_length 40"
  repair_clock_nets -max_wire_length 40
  detailed_placement_helper
  check_placement -verbose
  estimate_parasitics -placement
}
# Task 6 r6 lever (a levers file sets IAU2_CTS_SETUP_PHASES): one more setup repair after the ORFS CTS repair with these
# repair_timing phases, LEC of that step like 4_rsz, legalize, then the cts final report and metrics again (cts.tcl
# writes them before this hook). Round 5: the ORFS repair (phases LEGACY LAST_GASP) stalled at -16.39 ps from iteration
# 287 on _1274170_ -> _1274167_; WNS_PATH on its 4_cts.odb in memory: 2 upsizes, WNS +1.49 ps, hold, slew, cap unchanged.
if {[env_var_exists_and_non_empty IAU2_CTS_SETUP_PHASES]} {
  proc iau2_setup_line {when} {
    puts [format "IAU2_POST_CTS_SETUP %s phases={%s} wns_ps=%.2f tns_ps=%.2f hold_ws_ps=%.2f max_slew=%d max_cap=%d" $when \
      $::env(IAU2_CTS_SETUP_PHASES) [expr {1e12 * [sta::worst_slack_cmd max]}] [expr {1e12 * [sta::total_negative_slack_cmd max]}] \
      [expr {1e12 * [sta::worst_slack_cmd min]}] [sta::max_slew_violation_count] [sta::max_capacitance_violation_count]] }
  iau2_setup_line before
  set lec [lec_check_enabled]
  if {$lec} { write_lec_verilog 4_setup_before_lec.v }
  repair_timing_helper -setup -phases $::env(IAU2_CTS_SETUP_PHASES)
  if {$lec} {
    write_lec_verilog 4_setup_after_lec.v
    run_lec_test 4_setup 4_setup_before_lec.v 4_setup_after_lec.v
  }
  detailed_placement_helper
  check_placement -verbose
  estimate_parasitics -placement
  iau2_setup_line after
  report_metrics 4 "cts final"
}
