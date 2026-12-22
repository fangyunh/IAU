# Yosys synthesis (plan Task 5). Env: TOP BUILD PARAMS ("K=V K=V") PERIOD_PS TAG OUT ASAP7_DIR.
# Run from the repo root: yosys -c rtl/iau/syn/synth.tcl
proc env_or {n d} { if {[info exists ::env($n)]} { return $::env($n) } else { return $d } }
set top    $::env(TOP)
set period $::env(PERIOD_PS)
set out    $::env(OUT)
set asap7  [env_or ASAP7_DIR .build/asap7]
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
yosys log "APPLIED_PARAMS $top: $applied"
yosys hierarchy -check -top $top {*}$cp
yosys synth -top $top -noabc
yosys script rtl/iau/syn/dfflegalize.ys
yosys dfflibmap -liberty [glob $asap7/tt/*SEQ*.lib]
yosys tee -q -o $out/hier_stat.txt stat -top $top
yosys write_verilog -noattr $out/hier.v
