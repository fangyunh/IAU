foreach f [lsort [glob .build/asap7/tt/*.lib]] { read_liberty $f }
set fh [open results/iau2_rtl/pnr/pnr_must_3333/netlist.v]; set txt [read $fh]; close $fh
foreach b [lsort -unique [regexp -all -inline {srambank_[0-9]+x4x[0-9]+_6t122} $txt]] { read_liberty .build/asap7/sram/lib/$b.lib }
read_verilog results/iau2_rtl/pnr/pnr_must_3333/netlist.v
link_design iau2_tile
read_sdc rtl/iau2/pnr/iau2_pnr.sdc
read_spef results/iau2_rtl/pnr/pnr_must_3333/routed.spef
report_parasitic_annotation -report_unannotated
