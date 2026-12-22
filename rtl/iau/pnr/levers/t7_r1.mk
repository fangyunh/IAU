# Task 7 fix round 1 (D-051 addendum 2, 2026-12-05) on pnr_must_3333: the t6_r6.mk levers unchanged (reasons there;
# floorplan to GRT repeat route r0, which closed Checkpoint T6 at +1.49 ps) plus a repair on routed parasitics.
export IAU2_FP_CHANNEL = 8.64
export CTS_ARGS = -sink_clustering_enable -repair_clock_nets -macro_clustering_size 2 -macro_clustering_max_diameter 20
export IAU2_FP_GROWTH = 0.50
export GPL_KEEP_OVERFLOW = 0
export POST_RESIZE_TCL = $(IAU2_PNR)/post_resize.tcl
override export DONT_USE_CELLS = *x1p*_ASAP7* SDF* ICG*
export CTS_BUF_LIST = BUFx24_ASAP7_75t_R
export IAU2_CTS_SETUP_PHASES = WNS_PATH
#
# Route r0 (reports/pr7_route.md): drc 2, routed TT setup -10.71 ps (7 endpoints; GRT estimate +0.91), max slew 25,390
# pins (GRT 28), max cap 24 (GRT 0). The misses come from routed RC the GRT estimate does not see: on the r0 violators
# routed/GRT slew ratio median ~1.2, 175 pins >= 2x, GRT slew p50 292 ps vs the 320 ps limit, so a pre-route
# SLEW_MARGIN cannot reach 0 and would rebuild the placement that closed T6. The r0 trial t7_diag_tr_eco_r0 repaired on
# the extracted parasitics (setup -10.71 -> +27.70, 4,378 buffers in 3,491 nets) but its reroute in a new session
# stalled. post_grt.tcl does that repair inside the GRT stage (detailed route, RCX, repair, LEC 5_eco, incremental GRT)
# and hands the route stage a netlist without wires (gcd smoke in the image: route stage 0 violations).
# Margins for the reroute after the repair (new and split nets have no routed parasitics while the repair sizes them):
#   slew 25 %: 240 ps target covers a routed/GRT ratio up to 1.33 (84 % of the r0 violators are under 1.3);
#   cap 25 %: r0's worst cap miss was 5.38 fF on 23.04 fF (23 %);
#   setup 20 ps: r0's worst path lost 11.62 ps from the GRT estimate to the routed SPEF.
export POST_GLOBAL_ROUTE_TCL = $(IAU2_PNR)/post_grt.tcl
export IAU2_ECO_SLEW_MARGIN = 25
export IAU2_ECO_CAP_MARGIN = 25
export IAU2_ECO_SETUP_MARGIN = 20
export IAU2_ECO_LEC_AUX = $(LEC_AUX_VERILOG_FILES)
#
# Not in this round: DRC lever for r0's one V3 Cut Short (bank u_cmd row5 col3, a bdo[24] via inside the bank's V3 OBS
#   15.467-30.353 x 35.383-36.203 um, 1.2 um above the dataout[24] pin): the route stage reroutes every net, so first see
#   whether it returns; hold repair (r0 routed TT hold +30.50, FF +10.60).
