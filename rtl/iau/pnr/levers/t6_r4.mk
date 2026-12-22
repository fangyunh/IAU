# Task 6 fix round 4 (first of the user's 3 more, D-051 addendum 2026-12-04) on pnr_must_3333, from the round-2 levers.
# Round 2 (t6_r2.mk): TT setup WS -45.96 ps, 343 violators, wire-dominated (buffer/wire delay median 1519 ps per path,
# worst through _0684393_, 1023 loads); round 3 (+ PLACE_DENSITY 0.70): WS -163.28, worst = bank read pins behind
# fanout207192 (50 bank loads, 353 fF, 1869-2001 ps wire, 6.3 ns slew); max-slew violators 37,408 / 39,213 (Gate 7 (4)).
#
# Round-2 levers kept: macro grid channel, CTS macro clusters (bank clk met), growth 0.50, GPL keep overflow 0.
export IAU2_FP_CHANNEL = 8.64
export CTS_ARGS = -sink_clustering_enable -repair_clock_nets -macro_clustering_size 2 -macro_clustering_max_diameter 20
export IAU2_FP_GROWTH = 0.50
export GPL_KEEP_OVERFLOW = 0
#
# max slew and TT setup -> repair settings: repair_design again after the ORFS pass (post_resize.tcl, at most 3 extra
#   passes). Diagnosis on round 3 (rounds/pnr_must_3333_r3/an/r4diag/, in memory): 3_4 already had 40,554 max-slew pins
#   after its one pass (12,484 nets, 55,285 buffers); 36,500 of the 39,213 CTS violators sit on 1,188 nets driven by
#   fanout* buffers that pass inserted (fanout 17-50, bbox 200-800 um, driver slew 44-90 ps: wire RC at the loads), the
#   bank read/write enables among them (brd: wire207194-198 then fanout207192 to 50 banks over 233 x 546 um). A second
#   repair_design on round-3 3_4_place_resized.odb repaired 1,262 nets with 3,025 buffers: max slew 40,554 -> 0, max cap
#   0, bank read/write worst 259.0 ps (limit 320), ideal-clock WNS -974.84 -> -954.56, TNS -4.22e6 -> -4.07e6 ps (d3.log).
export POST_RESIZE_TCL = $(IAU2_PNR)/post_resize.tcl
