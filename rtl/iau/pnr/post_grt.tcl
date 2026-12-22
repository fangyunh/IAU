# POST_GLOBAL_ROUTE_TCL (Task 7 r1 lever, named by a levers file): repair on routed parasitics before the route stage.
# Route r0 (t7r0 diagnostic): GRT-estimated TT setup +0.91 ps and 28 max-slew pins became -10.71 ps and 25,390 pins with
# the routed SPEF (routed/GRT slew ratio median ~1.2, 175 pins >= 2x: no GRT-stage margin reaches 0); a repair on the
# extracted parasitics took setup to +27.70 ps and fixed the slew nets in memory, but detailed_route on that routed odb in
# a new session ran 34 h serially (106,359 nets "pin not visited": the guides of a loaded GRT state did not follow the
# legalizer). So here, where the GRT stage's own incremental route state lives: detailed route as the route stage runs
# it, RCX as final_outputs.tcl, incremental global route started, repair_design and repair_timing -setup on the
# extracted parasitics with margins (IAU2_ECO_SLEW_MARGIN, IAU2_ECO_CAP_MARGIN in %, IAU2_ECO_SETUP_MARGIN in ps), LEC
# of that step (5_eco), legalize and end the incremental route as the GRT stage does after its repairs, then every
# signal wire removed: the route stage routes the repaired netlist from these guides in a fresh session, as in r0.
# LEC_CHECK and LEC_AUX_VERILOG_FILES are not GRT-stage variables (erased here): LEC always runs, the levers file passes
# the stubs as IAU2_ECO_LEC_AUX.
# Second repair (Task 7 r2): in route r1 the repair on routed parasitics left 2,325 max-slew and 1,070 max-cap pins in the
# same session (GRT estimate after legalizing 2,196 / 1,033, routed 3,884 / 996), 3,829 of the 3,884 routed slew pins on
# nets its own buffers drive: the nets it splits have no routed parasitics while it sizes their drivers (2,594 HB1xp67
# hold buffers among its 8,552). So: IAU2_ECO_DONT_USE cells are not used by these repairs, and after the first repair
# every net goes on GRT parasitics and is repaired again as the GRT stage does it, with IAU2_ECO_GRT_SLEW_MARGIN and
# IAU2_ECO_GRT_CAP_MARGIN (%) sized for the routed/GRT gap of new nets.
foreach v {IAU2_ECO_SLEW_MARGIN IAU2_ECO_CAP_MARGIN IAU2_ECO_SETUP_MARGIN IAU2_ECO_LEC_AUX IAU2_ECO_DONT_USE
           IAU2_ECO_GRT_SLEW_MARGIN IAU2_ECO_GRT_CAP_MARGIN} {
  if {![env_var_exists_and_non_empty $v]} { error "post_grt.tcl: $v not set (levers file)" }
}
proc iau2_eco_line {when} {
  puts [format "IAU2_ECO %s wns_ps=%.2f tns_ps=%.2f hold_ws_ps=%.2f max_slew=%d max_cap=%d insts=%d" $when \
    [expr {1e12 * [sta::worst_slack_cmd max]}] [expr {1e12 * [sta::total_negative_slack_cmd max]}] \
    [expr {1e12 * [sta::worst_slack_cmd min]}] [sta::max_slew_violation_count] [sta::max_capacitance_violation_count] \
    [llength [[ord::get_db_block] getInsts]]] }
# the GRT stage's incremental route options (global_route.tcl)
set iau2_ac {}
if {[lsearch -exact $::env(GLOBAL_ROUTE_ARGS) -allow_congestion] >= 0} { set iau2_ac -allow_congestion }
set iau2_ra {}
append_env_var iau2_ra ENABLE_RESISTANCE_AWARE -resistance_aware 0

iau2_eco_line grt_estimate
# detail_route.tcl's defaults (its variables are route-stage only)
log_cmd detailed_route -output_drc $::env(REPORTS_DIR)/5_1_eco_drc.rpt -droute_end_iter 64 -verbose 1
puts "IAU2_ECO drt_drvs=[drt::detailed_route_num_drvs]"
log_cmd define_process_corner -ext_model_index 0 X
log_cmd set_extraction_rules_file $::env(RCX_RULES)
log_cmd extract_parasitics
log_cmd write_spef $::env(RESULTS_DIR)/5_1_eco.spef
log_cmd read_spef $::env(RESULTS_DIR)/5_1_eco.spef
iau2_eco_line routed

# formal_check.tcl is sourced by the stages with a LEC (cts.tcl, final_outputs.tcl), not by global_route.tcl
source $::env(SCRIPTS_DIR)/formal_check.tcl
set ::env(LEC_AUX_VERILOG_FILES) $::env(IAU2_ECO_LEC_AUX)
write_lec_verilog 5_eco_before_lec.v
# started before the repair so the incremental route follows every net the repair and the legalizer change
log_cmd global_route -start_incremental {*}$iau2_ac
set_dont_use $::env(IAU2_ECO_DONT_USE)
est::set_parasitics_src detailed_routing
log_cmd repair_design -slew_margin $::env(IAU2_ECO_SLEW_MARGIN) -cap_margin $::env(IAU2_ECO_CAP_MARGIN) -verbose
log_cmd repair_timing -setup -setup_margin $::env(IAU2_ECO_SETUP_MARGIN) -repair_tns 100 -verbose
# split nets keep stale parasitics until the route stage: these counts are not a verdict
iau2_eco_line repaired
detailed_placement_helper
log_cmd check_placement -verbose
log_cmd global_route -end_incremental {*}$iau2_ra {*}$iau2_ac -congestion_report_file $::env(REPORTS_DIR)/congestion_post_eco.rpt
# second repair on GRT parasitics, the GRT stage's order (global_route.tcl)
log_cmd estimate_parasitics -global_routing
iau2_eco_line routed_repair_grt
log_cmd repair_design -slew_margin $::env(IAU2_ECO_GRT_SLEW_MARGIN) -cap_margin $::env(IAU2_ECO_GRT_CAP_MARGIN) -verbose
log_cmd global_route -start_incremental {*}$iau2_ac
detailed_placement_helper
log_cmd global_route -end_incremental {*}$iau2_ra {*}$iau2_ac -congestion_report_file $::env(REPORTS_DIR)/congestion_post_eco_grt.rpt
log_cmd estimate_parasitics -global_routing
log_cmd repair_timing -setup -setup_margin $::env(IAU2_ECO_SETUP_MARGIN) -repair_tns 100 -verbose
iau2_eco_line grt_repaired
log_cmd global_route -start_incremental {*}$iau2_ac
detailed_placement_helper
log_cmd check_placement -verbose
log_cmd global_route -end_incremental {*}$iau2_ra {*}$iau2_ac -congestion_report_file $::env(REPORTS_DIR)/congestion_post_eco_grt_timing.rpt
write_lec_verilog 5_eco_after_lec.v
run_lec_test 5_eco 5_eco_before_lec.v 5_eco_after_lec.v

set iau2_n 0
foreach net [[ord::get_db_block] getNets] {
  if {[$net isSpecial]} { continue }
  set w [$net getWire]
  if {$w ne "NULL"} { odb::dbWire_destroy $w; incr iau2_n }
}
puts "IAU2_ECO wires_removed=$iau2_n"
log_cmd estimate_parasitics -global_routing
iau2_eco_line after_grt_estimate
