# Task 7 round r4 (D-051 addendum 3, step B) on pnr_must_3333: the t7_r3.mk levers with a larger setup margin for both
# post_grt.tcl repair_timing calls (routed parasitics in the GRT session, then GRT parasitics). Fresh from floorplan.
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
export IAU2_ECO_SETUP_MARGIN = 140
export IAU2_ECO_LEC_AUX = $(LEC_AUX_VERILOG_FILES)
export IAU2_ECO_DONT_USE = HB*_ASAP7*
export IAU2_ECO_GRT_SLEW_MARGIN = 60
export IAU2_ECO_GRT_CAP_MARGIN = 30
#
# Route r2 (t7_r2.mk, reports/pr7_route.md): drc 0, antenna 0, overflow 0, LECs pass, ORFS routed TT setup +53.53 ps
# (TNS 0) and hold +32.23 met, max cap 0; max slew GRT 36 -> finish 121 (320.13-407.59 ps); PG check: export.tcl now
# removes the 29,527 bank obstructions in memory first (r2 re-export: VDD 0, VSS 0 unconnected).
# Max slew: 113 of the 121 pins sit on nets of buffers the r2 hook's routed repair inserted (wire<N> above r0's
#   219,969; 7 on earlier BUFx8 wire buffers, 1 port net): 100 single-load nets (wire segments 160-192 um) and 21 loads
#   of one 36-load net (wire227100, loads at 88-92 um). Gap trial on the r2 5_1_grt.odb with the r2 routed SPEF (rounds/
#   pnr_must_3333_t7r2/an/gap/, every pin both ways): the 121 had GRT slew 143.7-192.0 ps (median 184.9; routed/GRT
#   1.7-2.5), i.e. under the 40 % threshold of 192 ps. Pins routed over 320 with GRT slew at or under the threshold of
#   margin m: 40 % 121, 45 % 19, 50 % 6, 55 % 1, 60 % 0. Routed/GRT ratio max per GRT bucket: 2.22 at 120-140 ps, 2.49
#   at 160-180 ps, so a net repaired to 128 ps reaches about 319 ps routed. 140,222 pins sit over 128 ps on GRT
#   parasitics (104,035 over 144): the repair grows (r2's 40 % repair: 4,898 buffers in 3,296 nets).
#
# Route r3 (t7_r3.mk, reports/pr7_route.md): drc 0, antenna 0, overflow 0, pg 0, LECs pass, max slew 0, max cap 0,
# hold +35.95; ORFS routed TT setup -21.02 ps at 1 endpoint (_1274170_ -> _1274167_/D, a long xp33 reg2reg path).
# Step A (sizing-only post-route fix of r3) was not run: detailed_route re-routes every net from its guides in each call
#   (gcd test in the image: 406 of 411 nets byte-identical after a new-session reroute; nets with their guides removed
#   were re-routed too), so any post-route resize needs a full detailed route, 3:45:50 in r3 (> the 3 h step-A cap).
# Setup margin: per-endpoint slack on the GRT estimate the GRT stage ends with vs the routed SPEF (rounds/
#   pnr_must_3333_t7r{2,3}/an/gap_setup/ep.tsv, 113,695 endpoints; both reproduce the flow, r3 GRT +61.55 routed -21.02,
#   r2 +21.03 / +53.53). The margin 20 did not bind in r3 (GRT WNS +61.55 after the slew repair). Routed minus GRT
#   shift on endpoints with GRT slack < 300 ps: r3 min -112.12 (p0.1 % -107.63), r2 min -54.88; the r3 failing bundle
#   (_1274162/3/6/7_) -98.8..-101.0 (r2 -10.61 on _1274167_). Raising every endpoint under M to M with its own shift:
#   projected routed worst r3 / r2 at M 120 +19.03 / +77.65, 140 +39.03 / +92.56, 160 +57.24 / +112.56; endpoints
#   under M on the GRT state r3 / r2: 183 / 1,536 at 120, 520 / 1,911 at 140, 863 / 2,227 at 160. M = 140: 28 ps over
#   r3's worst near-critical shift, a few hundred to 2,000 endpoints to repair. The hook repairs no hold: routed hold
#   was +32.23 / +35.95 (r2 / r3) after the GRT stage's hold repair (margin 40); upsizing on the setup paths can take
#   some of it. Risk: the last repair_timing has no slew margin (repair_design at 60 % runs before it), so buffers it
#   inserts can exceed 320 ps routed (r2 routed/GRT slew ratio up to 2.5).
