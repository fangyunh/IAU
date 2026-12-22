# POST_RESIZE_TCL (Task 6 r4 lever, named by a levers file): repair_design again until no max-slew or max-cap violator is
# left, at most 3 extra passes. One pass leaves the nets of the fanout buffers it inserts unrepaired (round 3 3_4:
# 40,554 max-slew pins, 93 % on 1,188 fanout* nets of 17-50 loads over 200-800 um with driver slew under 90 ps, among
# them the bank read/write enables at 6.3 ns vs 320 ps); a second pass in memory left 0 (t6r4an/d2.log). Runs before
# 3_4_place_resized.odb is written; the 3_4 metrics are taken before it, the 3_5 metrics after.
set iau2_pass 0
while 1 {
  estimate_parasitics -placement
  set iau2_s [sta::max_slew_violation_count]; set iau2_c [sta::max_capacitance_violation_count]
  puts "IAU2_POST_RESIZE pass $iau2_pass max_slew=$iau2_s max_cap=$iau2_c"
  if {($iau2_s == 0 && $iau2_c == 0) || $iau2_pass == 3} { break }
  repair_design_helper
  incr iau2_pass
}
