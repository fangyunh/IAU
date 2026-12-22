# Export from the routed database (plan 2026-12-02 section 5.7). Env: ODB (6_final.odb), OUT (results dir).
# Writes OUT/netlist.v (sign-off netlist: no fillers, taps, decaps; tie cells kept) and OUT/pg_<net>.rpt; prints EXPORT lines.
read_db $::env(ODB)
set block [ord::get_db_block]
# physical-only masters: no signal pin (fill, decap, tap); TIEHI/TIELO keep their H/L pin
set phys {}
foreach lib [[ord::get_db] getLibs] {
  foreach m [$lib getMasters] {
    set sig 0
    foreach mt [$m getMTerms] { if {[$mt getSigType] ni {POWER GROUND}} { set sig 1; break } }
    if {!$sig} { lappend phys [$m getName] }
  }
}
write_verilog -remove_cells $phys $::env(OUT)/netlist.v
puts "EXPORT antenna_violations=[check_antennas]"
# routing obstructions (pre_grt.tcl, Task 7 r2) are route-only blockages, no shape of any net; check_power_grid reports
# every PG shape under one as a short and stops (route r2: PSM-0069 on VDD), so they go in memory before the PG check
set nobs 0
foreach o [$block getObstructions] { odb::dbObstruction_destroy $o; incr nobs }
puts "EXPORT obstructions_removed=$nobs"
foreach net {VDD VSS} {
  set f $::env(OUT)/pg_$net.rpt
  file delete $f
  check_power_grid -net $net -error_file $f
  # non-empty lines of the error file: 0 (no file or empty) when the grid is connected; otherwise a line count, not an item count
  set n 0
  if {[file exists $f]} { set fh [open $f]; foreach ln [split [read $fh] \n] { if {[string trim $ln] ne ""} { incr n } }; close $fh }
  puts "EXPORT pg net=$net unconnected=$n"
}
report_design_area
# std cells by origin (resizer and CTS name their insertions), area in um2
set dbu [$block getDbUnitsPerMicron]
set cnt {}; set area {}
foreach inst [$block getInsts] {
  set m [$inst getMaster]
  set n [$inst getName]
  if {[$m isBlock]} { set c macro } elseif {[$m getName] in $phys} { set c physical } \
  elseif {[string match TIE* [$m getName]]} { set c tie } elseif {[regexp {^(clkbuf|clkload|cts)} $n]} { set c cts } \
  elseif {[regexp {^hold[0-9]} $n]} { set c hold } \
  elseif {[regexp {^(wire|max_cap|max_length|split|rebuffer|place|input|output|fanout|load_slew|gate)[0-9]} $n]} { set c repair } \
  else { set c original }
  dict incr cnt $c
  dict set area $c [expr {([dict exists $area $c] ? [dict get $area $c] : 0) + double([$m getWidth]) * [$m getHeight] / $dbu / $dbu}]
}
foreach c [lsort [dict keys $cnt]] { puts [format "EXPORT class=%s count=%d area_um2=%.2f" $c [dict get $cnt $c] [dict get $area $c]] }
