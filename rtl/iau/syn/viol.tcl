# T25: for each violating pin (file VPINS, one per line) print its net, the net's driver, fanout and every load kind.
# Env TOP CORNER PERIOD_PS OUT VPINS [ASAP7_DIR], as sta.tcl; run from the repo root. Last line: VIOL_DONE listed=<n> skipped=<m> (pins not found).
proc env_or {n d} { if {[info exists ::env($n)]} { return $::env($n) } else { return $d } }
set asap7 [env_or ASAP7_DIR .build/asap7]
set out $::env(OUT)
foreach f [lsort [glob $asap7/$::env(CORNER)/*.lib]] { read_liberty $f }
set fh [open $out/netlist.v]; set txt [read $fh]; close $fh
foreach b [lsort -unique [regexp -all -inline {srambank_[0-9]+x4x[0-9]+_6t122} $txt]] { read_liberty $asap7/sram/lib/$b.lib }
read_verilog $out/netlist.v
link_design $::env(TOP)
read_sdc rtl/iau/syn/iau2.sdc
proc kind {p} { return [get_property [get_property [get_cells -of_objects $p] liberty_cell] name]/[get_property $p lib_pin_name] }
set listed 0; set skipped 0
set fh [open $::env(VPINS)]
while {[gets $fh pn] >= 0} {
    set p [get_pins -quiet $pn]
    if {[llength $p] == 0} { incr skipped; puts "VIOL_SKIP $pn (not found)"; continue }
    set n [get_nets -of_objects $p]
    # the driver is the output pin on the net, or the top input port when no cell drives it
    set drv {}
    foreach d [get_pins -quiet -of_objects $n -filter "direction==output"] { lappend drv "[get_full_name $d]=[kind $d]" }
    foreach d [get_ports -quiet -of_objects $n -filter "direction==input"] { lappend drv "port:[get_full_name $d]" }
    set loads [get_pins -quiet -of_objects $n -filter "direction==input"]
    set cnt [dict create]
    foreach l $loads { dict incr cnt [kind $l] }
    set po [llength [get_ports -quiet -of_objects $n -filter "direction==output"]]
    if {$po > 0} { dict set cnt port $po }
    puts "VIOL $pn net=[get_full_name $n] driver=[join $drv ,] fanout=[expr {[llength $loads] + $po}] loads=$cnt"
    incr listed
}
close $fh
puts "VIOL_DONE listed=$listed skipped=$skipped"
