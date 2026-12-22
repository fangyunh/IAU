# Yosys synthesis (plan Task 5). Env: TOP BUILD PARAMS ("K=V K=V") PERIOD_PS TAG OUT ASAP7_DIR [IAU2_SYN_HIER=1: non-flat netlist].
# Run from the repo root: yosys -c rtl/iau/syn/synth.tcl
proc env_or {n d} { if {[info exists ::env($n)]} { return $::env($n) } else { return $d } }
set top    $::env(TOP)
set period $::env(PERIOD_PS)
set out    $::env(OUT)
set asap7  [env_or ASAP7_DIR .build/asap7]
set hier   [env_or IAU2_SYN_HIER 0]
file mkdir $out

set tt [lsort [glob $asap7/tt/*.lib]]
# the 128-deep bank libs carry an upstream ADDRESS width defect: Yosys reads the patched copies (lib_yosys)
set sram [lsort [glob $asap7/sram/lib/*.lib]]
set sram_y {}
foreach f $sram { lappend sram_y [expr {[file exists $asap7/sram/lib_yosys/[file tail $f]] && [string match *128x4x* $f] ? "$asap7/sram/lib_yosys/[file tail $f]" : $f}] }

set files {}
foreach l [split [read [open rtl/iau/filelist.f]] "\n"] {
    set l [string trim $l]
    if {$l ne "" && ![string match //* $l]} { lappend files $l }
}
yosys read_verilog -I rtl/iau/src {*}$files
# std cells too, so Yosys knows the port directions of the mapped cells (check -assert)
foreach f [concat $tt $sram_y] { yosys read_liberty -lib $f }

# parameters: PARAMS (explicit) must all be declared by the top; BPARAMS (build set) are applied where declared
yosys design -save pre
yosys hierarchy -top $top
yosys tee -q -o $out/top_dump.txt dump $top
yosys design -load pre
set declared {}
foreach l [split [read [open $out/top_dump.txt]] "\n"] { if {[regexp {^  parameter \\(\w+)} $l -> n]} { lappend declared $n } }
set cp {}; set applied {}
foreach kv [env_or BPARAMS ""] { lassign [split $kv =] k v; if {$k in $declared} { lappend cp -chparam $k $v; lappend applied $kv } }
foreach kv [env_or PARAMS ""] {
    lassign [split $kv =] k v
    if {$k ni $declared} { puts stderr "ERROR: $top does not declare parameter $k (declared: $declared)"; exit 1 }
    lappend cp -chparam $k $v; lappend applied $kv
}
yosys log "APPLIED_PARAMS $top mode=[expr {$hier ? "hier" : "flat"}]: $applied"
yosys hierarchy -check -top $top {*}$cp
# T25 carry: keep the registered reset net name through flatten and ABC so the SDC *rst_q* patterns bind
yosys setattr -set keep 1 w:rst_q_n
if {$top eq "iau2_tile"} { yosys select -assert-count 1 w:rst_q_n }
yosys synth -top $top {*}[expr {$hier ? {} : {-flatten}}] -noabc
yosys select -assert-none t:\$mem t:\$mem_v2

yosys script rtl/iau/syn/dfflegalize.ys
set seq [glob $asap7/tt/*SEQ*.lib]
yosys dfflibmap -liberty $seq
set abc_l {}
foreach f $tt { lappend abc_l -liberty $f }
# abc.script adds buffering and sizing after the mapper (plain `abc -D` leaves 1000-fanout nets unbuffered)
# Yosys does not substitute {D} in a script file: write the period in
set fh [open rtl/iau/syn/abc.script]; set sc [string map [list \{D\} $period] [read $fh]]; close $fh
set fh [open $out/abc.script w]; puts $fh $sc; close $fh
yosys abc -D $period -script $out/abc.script -constr rtl/iau/syn/abc.constr {*}$abc_l
yosys opt_clean
yosys check -assert
yosys write_verilog -noattr $out/netlist.v
# non-flat: stat a flattened copy, so area.rpt is one module whose rows run_syn.sh sums
if {$hier} { yosys flatten }
set st {}
foreach f [concat $tt $sram_y] { lappend st -liberty $f }
yosys tee -o $out/area.rpt stat {*}$st
