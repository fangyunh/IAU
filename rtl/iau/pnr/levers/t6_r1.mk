# Task 6 fix round 1 on pnr_must_3333 (round 0 post-CTS, no levers: TT setup WS -1651.31 ps, TNS -184088 ps, 935
# violators, all flop D pins; bank clk slew 158 of 161 pins over 46.08 ps, worst 1107.72 ps; hold +12.42 ps met).
# Per failing must item, the first lever in the plan order (Task 6) that the failing paths give a reason for:
#
# bank clk slew -> macro grid: the 4.212 um column gaps are all halo, so no clock leaf buffer or repeater can sit next
#   to a bank; the slew grows with leaf-to-pin distance (200-400 um: 1107.7 ps) up to 17 columns from the logic band.
#   floorplan.py --channel 8.64: a std-cell channel beside every column that does not touch the logic band.
export IAU2_FP_CHANNEL = 8.64
# bank clk slew -> CTS settings as well: every leaf buffer drives 4 banks (default macro clustering, 152 of 161 nets);
#   even within 25 um of the leaf 6 of 8 pins fail (76.2 ps), so the channel alone cannot meet 46.08: one bank per leaf.
export CTS_ARGS = -sink_clustering_enable -repair_clock_nets -macro_clustering_size 1
# TT setup -> GPL_TIMING_DRIVEN: the worst path (_1233362_ -> _1233418_) lies in 86 x 31 um of the logic band (no macro,
#   port or IO cause, about 5.6 um per hop); 84 of the 184 cells on it are place* buffers that timing-driven global placement
#   inserted at overflow 0.3-0.5 and kept (keep resizer changes at 1); repair_timing removed 82 buffers design-wide.
#   Off: no remove_buffers (the Yosys buffering Gate 6 timed stays), repair_design at 3_4 on the final placement.
export GPL_TIMING_DRIVEN = 0
