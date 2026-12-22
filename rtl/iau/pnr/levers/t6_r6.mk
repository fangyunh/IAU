# Task 6 fix round 6 (last of the user's 3 more, D-051 addendum 2026-12-04) on pnr_must_3333, from the round-5 levers.
# Round 5 (t6_r5.mk) post-CTS: TT setup WS -16.32 ps, TNS -16.32 ps, 1 violator (_1274170_ -> _1274167_); hold +37.64 met;
# bank clk 0 of 161 over 46.08 ps met; 4_rsz LEC pass; max slew 768, max cap 0.
#
# Round-5 levers kept (all set before CTS, so floorplan to placement repeat round 5: the 3_3 odb of rounds 2 and 4 was
# byte-identical): macro grid channel, CTS macro clusters, growth 0.50, GPL keep overflow 0, post-resize repair_design,
# xp drive sizes for the resizer, CTS buffer BUFx24.
export IAU2_FP_CHANNEL = 8.64
export CTS_ARGS = -sink_clustering_enable -repair_clock_nets -macro_clustering_size 2 -macro_clustering_max_diameter 20
export IAU2_FP_GROWTH = 0.50
export GPL_KEEP_OVERFLOW = 0
export POST_RESIZE_TCL = $(IAU2_PNR)/post_resize.tcl
override export DONT_USE_CELLS = *x1p*_ASAP7* SDF* ICG*
export CTS_BUF_LIST = BUFx24_ASAP7_75t_R
#
# TT setup -> repair settings: one more setup repair after the ORFS CTS repair with the WNS_PATH phase (post_cts.tcl).
#   Round-5 path (rounds/pnr_must_3333_r5/an/): the ORFS repair (phases LEGACY LAST_GASP) reached -16.39 ps at iteration
#   287 and stalled there to iteration 1,284 on _1274170_ -> _1274167_ (85 stages, logic 2,635 ps, buffer/wire 645 ps,
#   launch - capture clock latency +38.13 ps, CRPR 6.54). In memory on its 4_cts.odb (.build/iau2_pnr/jobs/t6r6_tr.tcl):
#   WNS_PATH 2 upsizes, WNS -16.32 -> +1.49 ps after legalization, TNS 0, hold 37.64, max slew 768 and cap 0 unchanged;
#   setup margin 10 and WNS_PATH WNS_CONE gave the same +1.49.
export IAU2_CTS_SETUP_PHASES = WNS_PATH
#
# Not chosen: CTS tree settings (the violator's skew comes from the tree, but a new tree moves all 8,850 pre-repair
#   violators; 40 endpoints sit within 10 ps after round 5), SETUP_SLACK_MARGIN (also used by the floorplan-stage repair,
#   so it changes the placement; margin 10 in the trial added nothing), IO regions (no port on the path), RTLMP (no
#   macro pin on the path).
