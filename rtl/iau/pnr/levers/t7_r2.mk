# Task 7 fix round 2 (D-051 addendum 2) on pnr_must_3333: the t6_r6.mk levers unchanged (floorplan to CTS repeat routes
# r0 and r1, Checkpoint T6 closed at +1.49 ps), the r1 repair hook with a second repair, and a bank M3 obstruction.
export IAU2_FP_CHANNEL = 8.64
export CTS_ARGS = -sink_clustering_enable -repair_clock_nets -macro_clustering_size 2 -macro_clustering_max_diameter 20
export IAU2_FP_GROWTH = 0.50
export GPL_KEEP_OVERFLOW = 0
export POST_RESIZE_TCL = $(IAU2_PNR)/post_resize.tcl
override export DONT_USE_CELLS = *x1p*_ASAP7* SDF* ICG*
export CTS_BUF_LIST = BUFx24_ASAP7_75t_R
export IAU2_CTS_SETUP_PHASES = WNS_PATH
#
# Route r1 (t7_r1.mk, reports/pr7_route.md): drc 2 (the r0 site again), ORFS routed TT setup +24.77 ps and hold +33.30
# met, max slew 3,884 and max cap 996 at finish (GRT 28 / 0).
#
# DRC: the same V3 Cut Short (bank u_cmd row5 col3, net bdo[24]) in all three detailed routes so far (r0, r1's in the
#   GRT session and r1's route stage). The r1 GRT guide of the net runs M3 over the bank (x 106.02-106.59 um, y
#   245.67-255.36) and the router drops a V3 inside the bank's V3 OBS there. The bank LEFs block V3 on 98-99.5 % of
#   their area but M3 only on 39-54 %, and GRT does not see cut-layer OBS. pre_grt.tcl (PRE_GLOBAL_ROUTE_TCL) puts an M3
#   obstruction over each bank except 0.2 um windows around its signal pins. In-memory GRT on the r1 4_cts.odb
#   (scratch trial, not a flow run): 161 banks, 29,527 rects, M3 capacity -0.6 %, overflow 0, the bdo[24] guide now
#   runs M5 over the bank.
export PRE_GLOBAL_ROUTE_TCL = $(IAU2_PNR)/pre_grt.tcl
export IAU2_BANK_RT_OBS_LAYER = M3
export IAU2_BANK_RT_OBS_HALO = 0.2
#
# Max slew / max cap: 3,829 of r1's 3,884 finish slew pins and most cap pins sit on nets driven by buffers the r1 hook
#   inserted (2,200 on its 2,594 HB1xp67 hold buffers): its repair on routed parasitics sizes the drivers of the nets it
#   splits, which have no routed parasitics yet (in session after it: slew 2,325, cap 1,070; GRT estimate 2,196 / 1,033).
#   post_grt.tcl now keeps HB* out of these repairs and repairs every net again on GRT parasitics (GRT stage order).
#   Margins of that second repair from the routed/GRT ratio (r0: median about 1.2, 84 % of violators under 1.3, 0.7 %
#   at 2 or more): slew 40 % (192 ps, covers a ratio up to 1.67); cap 30 % (r1 cap GRT 1,033 vs routed 996, r0 worst
#   routed miss 23 %). The first repair keeps the r1 margins (it closed setup: r1 routed +24.77 ps).
export POST_GLOBAL_ROUTE_TCL = $(IAU2_PNR)/post_grt.tcl
export IAU2_ECO_SLEW_MARGIN = 25
export IAU2_ECO_CAP_MARGIN = 25
export IAU2_ECO_SETUP_MARGIN = 20
export IAU2_ECO_LEC_AUX = $(LEC_AUX_VERILOG_FILES)
export IAU2_ECO_DONT_USE = HB*_ASAP7*
export IAU2_ECO_GRT_SLEW_MARGIN = 40
export IAU2_ECO_GRT_CAP_MARGIN = 30
