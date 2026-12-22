# OpenSTA (plan Task 5). Env: TAG CORNER PERIOD_PS OUT ASAP7_DIR DERATE_SS [VCD SCOPE] [SDC] [SPEF DERATE_FF].
proc env_or {n d} { if {[info exists ::env($n)]} { return $::env($n) } else { return $d } }
set asap7 [env_or ASAP7_DIR .build/asap7]
set out   $::env(OUT)
set corner $::env(CORNER)
# standard cells first (the SDC unit follows the first library), then the SRAM banks the netlist uses
foreach f [lsort [glob $asap7/$corner/*.lib]] { read_liberty $f }
set fh [open $out/netlist.v]; set txt [read $fh]; close $fh
foreach b [lsort -unique [regexp -all -inline {srambank_[0-9]+x4x[0-9]+_6t122} $txt]] { read_liberty $asap7/sram/lib/$b.lib }
read_verilog $out/netlist.v
link_design $::env(TOP)
read_sdc [env_or SDC rtl/iau/syn/iau2.sdc]
# hierarchical-safe (T25: a non-flat netlist has instances without a liberty cell)
set srams [get_cells -hierarchical -quiet -filter {ref_name =~ srambank_*} *]
puts "sram_cells [llength $srams]"
if {$corner eq "ss"} {
    # SRAM banks have one (TT) corner: scale their delays by the SS/TT clock-to-Q ratio of DFFHQNx1 (an estimate)
    foreach c $srams { set_timing_derate -late -cell_delay $::env(DERATE_SS) $c }
}
if {[info exists ::env(SPEF)]} {
    # routed sign-off (plan 2026-12-02): built clock tree, extracted wires; FF bank timing = TT x DERATE_FF (D4)
    if {$corner eq "ff"} { foreach c $srams { set_timing_derate -early -cell_delay $::env(DERATE_FF) $c } }
    set_propagated_clock [all_clocks]
    read_spef $::env(SPEF)
    puts "== spef"
    report_parasitic_annotation
    puts "== end spef"
    puts "== skew"
    report_clock_skew
    puts "== end skew"
    # bank clk pins: liberty max_transition 46.08 ps (checked by report_check_types too); the worst one by name
    set ws 0.0; set wp none
    foreach c $srams {
        set p [get_pins [get_full_name $c]/clk]
        if {[get_property $p slew_max] > $ws} { set ws [get_property $p slew_max]; set wp [get_full_name $p] }
    }
    puts [format "bank_clk_slew_max_ps %s pins %d worst %s" [expr {[llength $srams] ? [format %.2f $ws] : "NA"}] [llength $srams] $wp]
}
puts "== check_setup"
check_setup -verbose
puts "== end check_setup"
report_checks -path_delay max -group_path_count 20
report_checks -path_delay min -group_path_count 20
puts "== ports"
report_checks -path_delay max -from [all_inputs]
report_checks -path_delay max -to [all_outputs]
puts "== sram"
# worst path launched by a macro clock (clock to dataout, row mux, capture): the SRAM read path
if {[llength $srams] > 0} {
    set ck {}
    foreach c $srams { lappend ck [get_pins [get_full_name $c]/clk] }
    report_checks -path_delay max -from $ck -group_path_count 1
}
puts "== slack"
report_wns
report_tns
report_worst_slack -max
report_worst_slack -min
report_check_types -max_slew -max_capacitance -max_fanout -violators
# setup slack per path class (T6 decision): the 0.6 x period port delays hold for the tile's registered ports only,
# so a block's pure input-to-output path is judged by its combinational delay in the tile synthesis (Task 16)
puts "== groups"
set seq [concat [all_registers] $srams]
set ins [all_inputs -no_clocks]
proc worst {from to} {
    if {[llength $from] == 0 || [llength $to] == 0} { return {} }
    return [lindex [find_timing_paths -path_delay max -from $from -to $to -group_path_count 1] 0]
}
foreach {g from to} [list reg2reg $seq $seq in2reg $ins $seq reg2out $seq [all_outputs] in2out $ins [all_outputs]] {
    set pe [worst $from $to]
    if {$pe eq ""} { puts "group $g NA"; continue }
    puts [format "group %s %.2f" $g [get_property $pe slack]]
    if {$g eq "in2out"} {
        set pts [get_property $pe points]
        puts [format "group in2out_delay_ps %.2f" [expr {[get_property [lindex $pts end] arrival] - [get_property [lindex $pts 0] arrival]}]]
    }
}
puts "== end groups"
# reset paths apart (T5 carry): the tile's one reset flop is found by structure (its D pin is on the rst_n port), because
# synthesis flattens and renames nets, so the SDC name patterns (*rst_q*) may match nothing; the count says whether they did
puts "== reset"
puts "sdc_pattern_nets_matched [llength [get_nets -quiet {*rst_q* *rst_sync*}]]"
set rstpins [get_pins -quiet -of_objects [get_nets rst_n] -filter "direction==input"]
foreach rp $rstpins {
    set rc [get_cells -of_objects $rp]
    # a block top's rst_n also feeds logic: only flop loads have a reset path to report
    set rck [get_pins -quiet [get_full_name $rc]/CLK]
    if {[llength $rck] == 0} { puts "reset_load_not_flop [get_full_name $rp]"; continue }
    puts "reset_flop [get_full_name $rc] D pin [get_full_name $rp]"
    foreach op [get_pins -of_objects $rc -filter "direction==output"] {
        puts "reset_flop_fanout_pins [llength [get_pins -quiet -of_objects [get_nets -of_objects $op] -filter {direction==input}]]"
    }
    report_checks -path_delay max -from $rck -group_path_count 3 -format full
    report_checks -path_delay max -through $rp -group_path_count 1
}
puts "== end reset"
if {[info exists ::env(VCD)]} { source rtl/iau/syn/power.tcl }
