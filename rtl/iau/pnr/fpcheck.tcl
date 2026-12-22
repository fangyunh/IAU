# Floorplan checks on 2_4_floorplan_pdn.odb (plan 2026-12-02 Task 5), run by fpcheck.sh; every change below is in memory
# only, nothing is written to the odb. Env: ODB, IO (io.tcl of the run), OUT (dir for pg_<net>_fp<0|1>.rpt,
# placement.rpt). Prints FPCHECK lines, last "FPCHECK verdict=pass" or "FPCHECK verdict=fail (<failed checks>)".
set bad {}
read_db $::env(ODB)
set block [ord::get_db_block]
set dbu [$block getDbUnitsPerMicron]
proc um {v} { global dbu; return [expr {double($v) / $dbu}] }
set die [$block getDieArea]; set core [$block getCoreArea]
set dlx [$die xMin]; set dly [$die yMin]; set dux [$die xMax]; set duy [$die yMax]
set clx [$core xMin]; set cly [$core yMin]; set cux [$core xMax]; set cuy [$core yMax]
puts [format "FPCHECK area die_um=%.3fx%.3f die_mm2=%.4f core_um=%.3fx%.3f core_mm2=%.4f core_ll=%.3f,%.3f" \
  [um [expr {$dux-$dlx}]] [um [expr {$duy-$dly}]] [expr {[um [expr {$dux-$dlx}]]*[um [expr {$duy-$dly}]]/1e6}] \
  [um [expr {$cux-$clx}]] [um [expr {$cuy-$cly}]] [expr {[um [expr {$cux-$clx}]]*[um [expr {$cuy-$cly}]]/1e6}] [um $clx] [um $cly]]

# macros: count by master, placement status, inside the core, pairwise bbox overlap
set macros {}; set bym {}; set notfixed 0; set outside 0; set marea 0.0
foreach inst [$block getInsts] {
  set m [$inst getMaster]
  if {![$m isBlock]} continue
  set b [$inst getBBox]
  lappend macros [list [$inst getName] [$b xMin] [$b yMin] [$b xMax] [$b yMax]]
  dict incr bym [$m getName]
  if {[$inst getPlacementStatus] ni {FIRM LOCKED COVER}} { incr notfixed; puts "FPCHECK macro_status [$inst getName] [$inst getPlacementStatus]" }
  if {[$b xMin] < $clx || [$b yMin] < $cly || [$b xMax] > $cux || [$b yMax] > $cuy} { incr outside; puts "FPCHECK macro_outside [$inst getName]" }
  set marea [expr {$marea + [um [$b getDX]] * [um [$b getDY]]}]
}
set ov 0; set n [llength $macros]
for {set i 0} {$i < $n} {incr i} { lassign [lindex $macros $i] ni ax0 ay0 ax1 ay1
  for {set j [expr {$i+1}]} {$j < $n} {incr j} { lassign [lindex $macros $j] nj bx0 by0 bx1 by1
    if {$ax0 < $bx1 && $bx0 < $ax1 && $ay0 < $by1 && $by0 < $ay1} { incr ov; puts "FPCHECK macro_overlap $ni $nj" } } }
# smallest spacing between macro edges (halo 2 um each side gives >= 4 um between columns), x and y separately
set minx 1e18; set miny 1e18
for {set i 0} {$i < $n} {incr i} { lassign [lindex $macros $i] ni ax0 ay0 ax1 ay1
  for {set j 0} {$j < $n} {incr j} { if {$i == $j} continue; lassign [lindex $macros $j] nj bx0 by0 bx1 by1
    if {$ay0 < $by1 && $by0 < $ay1 && $bx0 >= $ax1} { set minx [expr {min($minx, $bx0 - $ax1)}] }
    if {$ax0 < $bx1 && $bx0 < $ax1 && $by0 >= $ay1} { set miny [expr {min($miny, $by0 - $ay1)}] } } }
puts [format "FPCHECK macros count=%d not_fixed=%d outside_core=%d overlaps=%d area_um2=%.2f min_gap_x_um=%s min_gap_y_um=%s" $n $notfixed $outside $ov $marea \
  [expr {$minx < 1e18 ? [format %.3f [um $minx]] : "NA"}] [expr {$miny < 1e18 ? [format %.3f [um $miny]] : "NA"}]]
foreach k [lsort [dict keys $bym]] { puts "FPCHECK macro_type $k [dict get $bym $k]" }
if {$n == 0 || $notfixed || $outside || $ov} { lappend bad macros }
# instance classes (std cells are unplaced at this stage; taps/endcaps placed)
set cls {}
foreach inst [$block getInsts] { set m [$inst getMaster]
  if {[$m isBlock]} continue
  dict incr cls "[expr {[string match TAPCELL* [$m getName]] ? {tap} : {std}}]_[string tolower [$inst getPlacementStatus]]" }
puts "FPCHECK insts [join [lmap k [lsort [dict keys $cls]] {format %s=%d $k [dict get $cls $k]}] { }]"

# PDN connectivity (export.tcl call and count: non-empty lines of the error file), then with -floorplanning (ignores
# unplaced instances)
foreach fl {0 1} { foreach net {VDD VSS} {
  set f $::env(OUT)/pg_${net}_fp$fl.rpt; file delete $f
  set opt [expr {$fl ? {-floorplanning} : {}}]
  if {[catch {check_power_grid -net $net {*}$opt -error_file $f} e]} { puts "FPCHECK pg_error net=$net floorplanning=$fl $e"; lappend bad pg_error }
  set c 0
  if {[file exists $f]} { set fh [open $f]; foreach ln [split [read $fh] \n] { if {[string trim $ln] ne ""} { incr c } }; close $fh }
  puts "FPCHECK pg net=$net floorplanning=$fl unconnected_lines=$c"
  if {$c} { lappend bad pg_$net }
} }

# IO pins: status now; then the 3_2 place_pins call (platform layers, constraints stored in the odb) in memory, checked
# against the io.tcl regions (pin on the named die edge, bbox inside the region's x span)
set sig {}; foreach bt [$block getBTerms] { if {[$bt getSigType] ni {POWER GROUND}} { lappend sig $bt } }
set st {}; foreach bt $sig { set s NONE; foreach bp [$bt getBPins] { set s [$bp getPlacementStatus] }; dict incr st $s }
puts "FPCHECK pins_before count=[llength $sig] [join [lmap k [lsort [dict keys $st]] {format %s=%d $k [dict get $st $k]}] { }]"
set reg {}
set fh [open $::env(IO)]
foreach ln [split [read $fh] \n] {
  if {[regexp {\-pin_names \{([^\}]*)\} -region (\w+):([0-9.]+)-([0-9.]+)} $ln -> names edge lo hi]} {
    foreach p $names { dict set reg $p [list $edge $lo $hi] } } }
close $fh
if {[catch {place_pins -hor_layers M4 -ver_layers M5} e]} { puts "FPCHECK place_pins fail: $e"; lappend bad place_pins }
set in 0; set out 0; set nocon 0; set unpl 0
foreach bt $sig {
  set nm [$bt getName]
  set bp [lindex [$bt getBPins] 0]
  if {$bp eq "" || [$bp getPlacementStatus] eq "NONE"} { incr unpl; continue }
  set b [$bp getBBox]
  if {![dict exists $reg $nm]} { incr nocon; puts "FPCHECK pin_no_constraint $nm"; continue }
  lassign [dict get $reg $nm] edge lo hi
  set ok [expr {[um [$b xMin]] >= $lo - 1e-6 && [um [$b xMax]] <= $hi + 1e-6}]
  if {$edge eq "top"} { set ok [expr {$ok && [$b yMax] == $duy}] } elseif {$edge eq "bottom"} { set ok [expr {$ok && [$b yMin] == $dly}] } else { set ok 0 }
  if {$ok} { incr in } else { incr out; if {$out <= 10} { puts [format "FPCHECK pin_outside %s %s %s-%s at %.3f,%.3f" $nm $edge $lo $hi [um [$b xMin]] [um [$b yMin]]] } }
}
puts "FPCHECK pins count=[llength $sig] constrained=[dict size $reg] in_region=$in outside=$out no_constraint=$nocon unplaced=$unpl"
if {[llength $sig] == 0 || $out || $nocon || $unpl} { lappend bad pins }

# DPL legality of the placed instances (macros, taps): std cells not yet placed (status NONE, and UNPLACED: the
# repair_tie_fanout ties of 2_1, which carry a load-pin location but are placed by 3_3) would each fail site alignment,
# so they are removed from the in-memory db first (never written); the UNPLACED ones are listed by master
set rm 0; set un {}
foreach inst [$block getInsts] { set s [$inst getPlacementStatus]
  if {$s eq "UNPLACED"} { dict incr un [[$inst getMaster] getName] }
  if {$s in {NONE UNPLACED} && ![[$inst getMaster] isBlock]} { odb::dbInst_destroy $inst; incr rm } }
puts "FPCHECK unplaced_by_master [join [lmap k [lsort [dict keys $un]] {format %s=%d $k [dict get $un $k]}] { }]"
set f $::env(OUT)/placement.rpt; file delete $f
if {[catch {check_placement -verbose -report_file_name $f} e]} { puts "FPCHECK check_placement fail: $e (unplaced removed $rm)"; lappend bad check_placement } else { puts "FPCHECK check_placement pass (unplaced removed $rm)" }
puts "FPCHECK verdict=[expr {[llength $bad] ? "fail ([join [lsort -unique $bad] {, }])" : "pass"}]"
