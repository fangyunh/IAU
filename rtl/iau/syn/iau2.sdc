# Constraints (ps; the std-cell libraries are read first so the SDC time unit is ps). Env: PERIOD_PS.
set period $::env(PERIOD_PS)
# the one clock, period set by the run
create_clock -name clk -period $period [get_ports clk]
# pre-CTS estimate of jitter, skew and margin
set_clock_uncertainty 50 [get_clocks clk]
# input slew at the clock pins, estimate
set_clock_transition 20 [get_clocks clk]
# ports are registered inside the tile (plan section 6): 40 % of the period is left for port to flop;
# report_checks -from [all_inputs] / -to [all_outputs] confirm it
foreach p [get_ports *] {
    set n [get_property $p name]
    if {$n eq "clk"} { continue }
    if {[get_property $p direction] eq "input"} { set_input_delay [expr {0.6 * $period}] -clock clk $p } \
    else { set_output_delay [expr {0.6 * $period}] -clock clk $p }
}
# boundary assumptions: a BUFx2 drives every input, 1 fF on every output
set_driving_cell -lib_cell BUFx2_ASAP7_75t_R [all_inputs]
set_load 1.0 [all_outputs]
# the registered reset net is ideal: a distribution tree is built in place and route, the reset is held at least
# 16 cycles; its paths are reported apart (sta.tcl)
set rst_nets [get_nets -quiet {*rst_q* *rst_sync*}]
if {[llength $rst_nets] > 0} { set_ideal_network [get_pins -quiet -of_objects $rst_nets] }
