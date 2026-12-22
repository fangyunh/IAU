# read_lef of tech, std-cell and legal bank LEFs; LEF_DIR env = dir of the 5 legal LEFs; fails unless masters=217 libs=6
read_lef /OpenROAD-flow-scripts/flow/platforms/asap7/lef/asap7_tech_1x_201209.lef
read_lef /OpenROAD-flow-scripts/flow/platforms/asap7/lef/asap7sc7p5t_28_R_1x_220121a.lef
foreach b {16 32 34 40 80} { read_lef $::env(LEF_DIR)/srambank_256x4x${b}_6t122.lef }
set n 0; foreach m [[ord::get_db] getLibs] { foreach x [$m getMasters] { incr n } }
set l [llength [[ord::get_db] getLibs]]
puts "LEFCHECK libs=$l masters=$n"
if {$n != 217 || $l != 6} { puts "LEFCHECK FAIL"; exit 1 }
exit
