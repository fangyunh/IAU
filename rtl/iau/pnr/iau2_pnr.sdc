# P&R and sign-off constraints (ps; std-cell libs read first). Env: PERIOD_PS, IAU2_UNC_SETUP (default 20). Pre-route iau2.sdc is unchanged.
set period $::env(PERIOD_PS)
create_clock -name clk -period $period [get_ports clk]
# post-CTS: skew comes from the built tree (propagated after CTS); uncertainty = jitter + margin only (D3); 50 = sensitivity
set unc [expr {[info exists ::env(IAU2_UNC_SETUP)] ? $::env(IAU2_UNC_SETUP) : 20}]
set_clock_uncertainty -setup $unc [get_clocks clk]
set_clock_uncertainty -hold 10 [get_clocks clk]
# ideal-clock slew before CTS only; ignored once the clock is propagated
set_clock_transition 20 [get_clocks clk]
# ports are registered inside the tile: 40 % of the period for port to flop (unchanged from iau2.sdc)
foreach p [get_ports *] {
    set n [get_property $p name]
    if {$n eq "clk"} { continue }
    if {[get_property $p direction] eq "input"} { set_input_delay [expr {0.6 * $period}] -clock clk $p } \
    else { set_output_delay [expr {0.6 * $period}] -clock clk $p }
}
set_driving_cell -lib_cell BUFx2_ASAP7_75t_R [all_inputs]
set_load 1.0 [all_outputs]
# reset: the registered reset is an ordinary synchronous data net here (buffered by repair_design), timed as one cycle (D3)
