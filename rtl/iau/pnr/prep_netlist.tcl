# Structural prep of a Yosys netlist for ORFS import. Run: yosys -c prep_netlist.tcl ; env IN OUT TOP ASAP7_DIR.
# No re-synthesis: constants get a tie cell (one shared), `assign` aliases get a BUFx2, nothing else changes.
set in $::env(IN); set out $::env(OUT); set top $::env(TOP); set asap7 $::env(ASAP7_DIR)
foreach f [lsort [glob $asap7/tt/*.lib]] { yosys read_liberty -lib $f }
# only the bank libs the netlist instantiates (the file is 78 MB: grep, not a Tcl read)
set banks [exec sh -c "grep -o '^  srambank_\[0-9x\]*_6t122' $in | sort -u | tr -d ' ' || true"]
foreach b $banks { yosys read_liberty -lib $asap7/sram/lib/$b.lib }
yosys read_verilog $in
yosys hierarchy -top $top
yosys hilomap -singleton -hicell TIEHIx1_ASAP7_75t_R H -locell TIELOx1_ASAP7_75t_R L
yosys insbuf -buf BUFx2_ASAP7_75t_R A Y
yosys opt_clean -purge
yosys check -assert
yosys write_verilog -noattr -noexpr -nohex -nodec $out
set n_assign [exec sh -c "grep -c '^ *assign ' $out || true"]
set n_x [exec sh -c "grep -c \"1'bx\" $out || true"]
if {$n_assign != 0 || $n_x != 0} { puts stderr "ERROR: prep output has assign=$n_assign 1'bx=$n_x"; exit 1 }
