# PRE_GLOBAL_ROUTE_TCL (Task 7 r2 lever, named by a levers file): a routing obstruction on IAU2_BANK_RT_OBS_LAYER over
# every bank except windows around its signal pin shapes (each pin's boxes on any layer + IAU2_BANK_RT_OBS_HALO um).
# Routes r0 and r1 (three detailed routes) ended on the same V3 Cut Short at bank u_cmd row5 col3, net bdo[24]: GRT had
# guided the net on M3 over the bank (GCell x 106.02-106.59 um, r1 5_1_grt.odb), where the bank LEFs block V3 on
# 98-99.5 % of the area but M3 only on 39-54 %. GRT does not see cut-layer OBS, so an M3 segment over a bank reaches M4
# only through a V3 the LEF forbids; M3 over a bank stays usable only at the pins, whose V3 is part of the pin.
# Runs before pin_access and global_route; the obstructions stay in the odb for the route stage.
foreach v {IAU2_BANK_RT_OBS_LAYER IAU2_BANK_RT_OBS_HALO} {
  if {![env_var_exists_and_non_empty $v]} { error "pre_grt.tcl: $v not set (levers file)" }
}

# box {x0 y0 x1 y1} minus the union of windows, as rects; equal x intervals of adjacent y slabs merged
proc iau2_free_rects {x0 y0 x1 y1 wins} {
  set cw {}
  set ys [list $y0 $y1]
  foreach w $wins {
    lassign $w a b c d
    set a [expr {max($a, $x0)}]; set c [expr {min($c, $x1)}]
    set b [expr {max($b, $y0)}]; set d [expr {min($d, $y1)}]
    if {$a >= $c || $b >= $d} { continue }
    lappend cw [list $a $b $c $d]; lappend ys $b $d
  }
  set ys [lsort -integer -unique $ys]
  set out {}; set open [dict create]
  foreach ya [lrange $ys 0 end-1] yb [lrange $ys 1 end] {
    set iv {}
    foreach w $cw { lassign $w a b c d; if {$b < $yb && $d > $ya} { lappend iv [list $a $c] } }
    set free {}; set x $x0
    foreach i [lsort -integer -index 0 $iv] {
      lassign $i a c
      if {$a > $x} { lappend free "$x $a" }
      set x [expr {max($x, $c)}]
    }
    if {$x < $x1} { lappend free "$x $x1" }
    dict for {k ys0} $open {
      if {$k ni $free} { lassign $k a c; lappend out [list $a $ys0 $c $ya]; dict unset open $k }
    }
    foreach k $free { if {![dict exists $open $k]} { dict set open $k $ya } }
  }
  dict for {k ys0} $open { lassign $k a c; lappend out [list $a $ys0 $c $y1] }
  return $out
}

set iau2_blk [ord::get_db_block]
set iau2_lay [[ord::get_db_tech] findLayer $::env(IAU2_BANK_RT_OBS_LAYER)]
if {$iau2_lay eq "NULL"} { error "pre_grt.tcl: no layer $::env(IAU2_BANK_RT_OBS_LAYER)" }
set iau2_h [expr {round($::env(IAU2_BANK_RT_OBS_HALO) * [$iau2_blk getDbUnitsPerMicron])}]
set iau2_rects {}; set iau2_nb 0
foreach inst [$iau2_blk getInsts] {
  set m [$inst getMaster]
  if {![$m isBlock]} { continue }
  # pin boxes are master coordinates: only the unrotated placement mpl.tcl makes is handled
  if {[$inst getOrient] ne "R0"} { error "pre_grt.tcl: bank [$inst getName] orientation [$inst getOrient], not R0" }
  lassign [$inst getLocation] ox oy
  set wins {}
  foreach mt [$m getMTerms] {
    if {[$mt getSigType] in {POWER GROUND}} { continue }
    foreach mp [$mt getMPins] {
      set a {}; set b {}; set c {}; set d {}
      foreach g [$mp getGeometry] { lappend a [$g xMin]; lappend b [$g yMin]; lappend c [$g xMax]; lappend d [$g yMax] }
      if {$a eq {}} { continue }
      lappend wins [list [expr {$ox + [tcl::mathfunc::min {*}$a] - $iau2_h}] [expr {$oy + [tcl::mathfunc::min {*}$b] - $iau2_h}] \
        [expr {$ox + [tcl::mathfunc::max {*}$c] + $iau2_h}] [expr {$oy + [tcl::mathfunc::max {*}$d] + $iau2_h}]]
    }
  }
  set bb [$inst getBBox]
  lappend iau2_rects {*}[iau2_free_rects [$bb xMin] [$bb yMin] [$bb xMax] [$bb yMax] $wins]
  incr iau2_nb
}
foreach r $iau2_rects { odb::dbObstruction_create $iau2_blk $iau2_lay {*}$r }
puts "IAU2_BANK_OBS layer=[$iau2_lay getName] halo_um=$::env(IAU2_BANK_RT_OBS_HALO) banks=$iau2_nb rects=[llength $iau2_rects]"
