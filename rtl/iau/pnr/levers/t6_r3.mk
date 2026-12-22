# Task 6 fix round 3 (last) on pnr_must_3333. Round 2 (t6_r2.mk) post-CTS: TT setup WS -45.96 ps, TNS -4221.05 ps,
# 343 violators (all flop D); hold +40.00 met; bank clk 0 of 161 over 46.08 ps (worst 32.41) met; 4_rsz LEC pass.
# CTS repair_timing stalled at WS -44.04 (iterations 1381-1400 unchanged, RSZ-0062).
#
# Round-2 levers kept: macro grid channel, CTS macro clusters (bank clk met), growth 0.50, GPL keep overflow 0.
export IAU2_FP_CHANNEL = 8.64
export CTS_ARGS = -sink_clustering_enable -repair_clock_nets -macro_clustering_size 2 -macro_clustering_max_diameter 20
export IAU2_FP_GROWTH = 0.50
export GPL_KEEP_OVERFLOW = 0
#
# TT setup -> logic density (PLACE_DENSITY, from fp.mk 0.60): the 343 violators (rounds/pnr_must_3333_r2/an/viol.py on
#   viol_paths.rpt) start at 4 flops only and are wire-dominated: buffer/wire delay median 1519 ps per path (logic
#   1763 ps; Gate 6 reg2reg slack was +1186.18 ps unplaced). Their cones span the band height: _1274170_ (134 endpoints,
#   worst -45.96) runs through _0684393_ (1023 leaves, x 438-571 y 33-341 um); _1233161_ (y 361) reaches 189 endpoints
#   at y 21-87. At 0.60 the std cells (about 0.46 of the band, 0.53 with the +15 % routability inflation) fill nearly
#   all of the density allowance, so GPL spreads them over the whole band; 0.70 lets connected cells pack closer.
#   Routability-driven GPL stays on (round 2: 0.41 % overflowed tiles). Not chosen: SETUP_SLACK_MARGIN (repair stalled
#   at margin 0), IO regions (no port on a violating path), CTS clusters (adverse skew 23-41 ps less CRPR about 19 ps
#   is under |WS|, and the bank clk result would move), RTLMP (flat netlist).
export PLACE_DENSITY = 0.70
