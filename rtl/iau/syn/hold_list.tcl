# T25: list every hold endpoint with slack <= 0 of a netlist. Env TOP CORNER PERIOD_PS OUT [ASAP7_DIR]; run from the repo root:
#   env TOP=iau2_tile CORNER=ff PERIOD_PS=<ps> OUT=results/iau_rtl/syn/<tag> sta -no_init -no_splash -exit rtl/iau/syn/hold_list.tcl > <out>/hold_<corner>.log
# Last line: HOLDLIST <top> <corner> rows=<n> violated=<v> cap=<c> complete (a caller checks it); a list that reaches the cap exits 1.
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
read_sdc rtl/iau/syn/iau2.sdc
# -group_path_count is per path group: a list as long as the cap may be cut
set cap 1000000
puts "== holdlist"
sta::redirect_string_begin
report_checks -path_delay min -group_path_count $cap -slack_max 0 -format end
set rpt [sta::redirect_string_end]
puts -nonewline $rpt
puts "== end holdlist"
set rows [regexp -all -line {\((VIOLATED|MET)\)$} $rpt]
set viol [regexp -all -line {\(VIOLATED\)$} $rpt]
if {$rows >= $cap} { puts "HOLDLIST TRUNCATED $::env(TOP) $corner rows=$rows cap=$cap"; exit 1 }
puts "HOLDLIST $::env(TOP) $corner rows=$rows violated=$viol cap=$cap complete"
