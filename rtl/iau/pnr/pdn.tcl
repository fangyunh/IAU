# PDN (plan 2026-12-02 section 5.5): the platform BLOCKS std-cell grid (M1/M2 follow-pins, M5/M6 straps, M5/M6 ring)
# plus one macro grid per bank type. The banks' PG pins are M4 rails only, so each bank grid adds M5 straps over the
# bank (V4 down to the rails, V5 up to the M6 core straps), left and right of the bank's signal pin column, which is
# read from the legal LEF (every signal pin shape on M3-M5, plus PIN_KEEPOUT).
add_global_connection -net {VDD} -inst_pattern {.*} -pin_pattern {^VDD$} -power
add_global_connection -net {VSS} -inst_pattern {.*} -pin_pattern {^VSS$} -ground
set_voltage_domain -name {CORE} -power {VDD} -ground {VSS}

define_pdn_grid -name {top} -voltage_domains {CORE} -pins {M6}
add_pdn_stripe -grid {top} -layer {M1} -width {0.018} -pitch {0.54} -offset {0} -followpins
add_pdn_stripe -grid {top} -layer {M2} -width {0.018} -pitch {0.54} -offset {0} -followpins
add_pdn_ring -grid {top} -layers {M5 M6} -widths {0.504 0.544} -spacings {0.096} -core_offset {0.504}
add_pdn_stripe -grid {top} -layer {M5} -width {0.12} -spacing {0.072} -pitch {2.16} -offset {1.50} -extend_to_core_ring
add_pdn_stripe -grid {top} -layer {M6} -width {0.288} -spacing {0.096} -pitch {4.32} -offset {1.504} -extend_to_core_ring
add_pdn_connect -grid {top} -layers {M1 M2}
add_pdn_connect -grid {top} -layers {M2 M5}
add_pdn_connect -grid {top} -layers {M5 M6}

# bank straps: same width/spacing/pitch as the core M5 straps; a pair spans W + S + W
set W 0.12; set S 0.072; set P 2.16; set PAIR [expr {2 * $W + $S}]
# -offset places a strap's centreline: copper clearance is EDGE - W/2 = 0.24 um to the bank's left edge and
# PIN_KEEPOUT - W/2 = 0.44 um from the pin column to the right group; the far sides of each group keep at least + W/2 more
set EDGE 0.3          ;# bank left edge to the first strap's centreline
set PIN_KEEPOUT 0.5   ;# signal pin column to the right group's first centreline
set halo "$::env(MACRO_ROWS_HALO_X) $::env(MACRO_ROWS_HALO_Y) $::env(MACRO_ROWS_HALO_X) $::env(MACRO_ROWS_HALO_Y)"
set masters {}
foreach inst [[ord::get_db_block] getInsts] {
  set m [$inst getMaster]
  if {[$m isBlock]} { dict set masters [$m getName] $m }
}
dict for {name m} $masters {
  set x0 1e9; set x1 -1e9
  foreach mt [$m getMTerms] {
    if {[$mt getSigType] in {POWER GROUND}} { continue }
    foreach mp [$mt getMPins] {
      foreach box [$mp getGeometry] {
        set l [$box getTechLayer]
        if {$l eq "NULL" || [$l getName] ni {M3 M4 M5}} { continue }
        set x0 [expr {min($x0, [ord::dbu_to_microns [$box xMin]])}]
        set x1 [expr {max($x1, [ord::dbu_to_microns [$box xMax]])}]
      }
    }
  }
  set w [ord::dbu_to_microns [$m getWidth]]
  set lo [expr {$x0 - $PIN_KEEPOUT}]; set hi [expr {$x1 + $PIN_KEEPOUT}]
  set nl [expr {int(floor(($lo - $EDGE - $PAIR) / $P)) + 1}]
  set nr [expr {int(floor(($w - $EDGE - $hi - $PAIR) / $P)) + 1}]
  if {$nl < 1 || $nr < 1} { error "IAU2_PDN bank $name: no room for M5 straps beside the pin column $x0-$x1 um" }
  puts [format "IAU2_PDN bank %s pin_column_um %.3f-%.3f straps_left %d at %.3f straps_right %d at %.3f" \
    $name $x0 $x1 $nl $EDGE $nr $hi]
  define_pdn_grid -macro -cells $name -name bank_$name -voltage_domains {CORE} -halo $halo -grid_over_boundary
  add_pdn_stripe -grid bank_$name -layer {M5} -width $W -spacing $S -pitch $P -offset $EDGE -number_of_straps $nl
  add_pdn_stripe -grid bank_$name -layer {M5} -width $W -spacing $S -pitch $P -offset $hi -number_of_straps $nr
  add_pdn_connect -grid bank_$name -layers {M4 M5}
  add_pdn_connect -grid bank_$name -layers {M5 M6}
}
