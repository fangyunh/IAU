# Task 6 fix round 2 on pnr_must_3333. Round 1 (t6_r1.mk) failed: CTS -macro_clustering_size 1 left the macro clock net
# 0 sinks after clustering (CTS-0204 size 0 diameter 0) and removed the clk net with its BTerm (post_cts.tcl findBTerm
# clk = NULL, rc 2); placement TT setup got worse than round 0 (3_detailed_place WS -2066.54 TNS -5905287 vs -1741.41 /
# -271121); 202,050 std cells (22,196 um2) sat outside the logic band, in the channels, and 56 of 177 pins of the worst
# path (x 471-645, y 43-343 um).
#
# macro grid (kept): the 8.64 um channel beside every column off the band holds the bank leaf buffers (trial below).
export IAU2_FP_CHANNEL = 8.64
# bank clk slew -> CTS settings: macro clusters of at most 2 within 20 um. Trial on round-1 3_place.odb (t6ct/A2.log,
#   in memory): 161 macro sinks after clustering, one bank per leaf net, clk BTerm kept, 0 of 161 bank clk pins over
#   46.08 ps, worst 16.64 ps (before detailed placement).
export CTS_ARGS = -sink_clustering_enable -repair_clock_nets -macro_clustering_size 2 -macro_clustering_max_diameter 20
# TT setup -> logic density and growth: the band holds 0.60 x 128.1e3 um2 = 76.9e3 um2 against 76.3e3 um2 of std cells at
#   3_3 plus 29.85 % routability inflation, so 22.2e3 um2 spilled into the channels (round 1) or the band overflowed
#   (round 0: 48 % of band tiles, target density 0.622). Growth 0.50: band 276.048 um, 0.60 x 167.3e3 = 100.4e3 um2;
#   core 932.688 x 605.880 = 0.5651 mm2.
export IAU2_FP_GROWTH = 0.50
# TT setup -> GPL_TIMING_DRIVEN back on (ORFS default 1; off made 3_5 TNS 22x worse in round 1), but no resizer changes
#   kept from its iterations: the round-0 worst path (4_cts_final.rpt, arrival 5721.39 ps, slack -1651.31) carried 82
#   place* BUFx3 (2287 ps) from timing-driven repair_design at overflow 0.632 and 0.195, on a chain now within
#   86 x 31 um; repair_design at 3_4 buffers the final placement instead.
export GPL_KEEP_OVERFLOW = 0
