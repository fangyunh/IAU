# OpenROAD link check of the prepped netlist. Env: PNR_IN TOP LEF_DIR ASAP7_DIR. Prints LINK insts= macros= unresolved=
read_lef /OpenROAD-flow-scripts/flow/platforms/asap7/lef/asap7_tech_1x_201209.lef
read_lef /OpenROAD-flow-scripts/flow/platforms/asap7/lef/asap7sc7p5t_28_R_1x_220121a.lef
set banks {16 32 34 40 80}
foreach b $banks { read_lef $::env(LEF_DIR)/srambank_256x4x${b}_6t122.lef }
foreach f [lsort [glob $::env(ASAP7_DIR)/tt/*.lib]] { read_liberty $f }
foreach b $banks { read_liberty $::env(ASAP7_DIR)/sram/lib/srambank_256x4x${b}_6t122.lib }
read_verilog $::env(PNR_IN)
set rc [catch {link_design $::env(TOP)} msg]
if {$rc} { puts "LINK FAIL $msg"; exit 1 }
set insts [[ord::get_db_block] getInsts]
set n 0; set m 0; set unres 0
foreach i $insts {
  incr n
  set mt [$i getMaster]
  if {[$mt isBlock]} { incr m }
  if {![$mt isCore] && ![$mt isBlock]} { incr unres }
}
puts "LINK insts=$n macros=$m unresolved=$unres"
exit
