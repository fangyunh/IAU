# Task 6 fix round 5 (second of the user's 3 more, D-051 addendum 2026-12-04) on pnr_must_3333, from the round-4 levers.
# Round 4 (t6_r4.mk) post-CTS: TT setup WS -47.93 ps, TNS -2306.78 ps, 274 violators from 2 startpoints (_1233161_ 172,
# _1274170_ 102); hold +40.00 met; bank clk 0 of 161 over 46.08 ps met; 4_rsz LEC pass; max slew 39,213 -> 1,373.
#
# Round-4 levers kept: macro grid channel, CTS macro clusters, growth 0.50, GPL keep overflow 0, post-resize repair_design.
export IAU2_FP_CHANNEL = 8.64
export CTS_ARGS = -sink_clustering_enable -repair_clock_nets -macro_clustering_size 2 -macro_clustering_max_diameter 20
export IAU2_FP_GROWTH = 0.50
export GPL_KEEP_OVERFLOW = 0
export POST_RESIZE_TCL = $(IAU2_PNR)/post_resize.tcl
#
# TT setup -> repair settings: let the resizer use the xp drive sizes. Round-4 paths (rounds/pnr_must_3333_r4/an/): 77-96
#   stages each, logic 1659-2687 ps; CTS repair_timing reached WNS -61.08 at iteration 338 and ended at -45.48 (RSZ-0062)
#   with 248 resizes. On the 274 violating paths 74.2 % of the logic stages (75.7 % of the logic delay) have their next
#   larger size in the platform dont-use list (`*xp*_ASAP7*`): NOR2xp33 -> NOR2xp67 2,440, INVxp33 -> INVxp67 2,279,
#   NAND2xp33 -> NAND2xp5 2,213, OAI21xp33 -> OAI21xp5 1,093, ...; 7.9 % have no allowed larger size at all (an/upsz.log).
#   The imported Yosys netlist is already 82 % xp cells (525,365 of 640,460), so this adds no new cell class; `*x1p*`
#   (none in the netlist) stays dont-use. Override: the platform config.mk, read after this file, sets DONT_USE_CELLS.
override export DONT_USE_CELLS = *x1p*_ASAP7* SDF* ICG*
# keeps the round-4 clock tree buffer (CTS-0052: BUFx24 only) now that more buffers are allowed
export CTS_BUF_LIST = BUFx24_ASAP7_75t_R
#
# Not chosen (no reason in the round-4 paths): SETUP_SLACK_MARGIN (repair stalls on the worst path, a margin adds no
#   move), IO regions (no port on a violating path), RTLMP (flop-to-flop paths in the logic band, no macro pin), PLACE_DENSITY
#   0.70 (round 3: _1274170_ -> _1274167_ buffer/wire delay 749 ps vs 624 ps at 0.60 in round 4, slack -160.85 vs -40.65).
