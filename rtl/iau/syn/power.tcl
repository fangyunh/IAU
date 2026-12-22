# Power from activity (plan Task 26), sourced by sta.tcl after link and SDC when VCD is set. Env: VCD SCOPE.
# report_power groups: Sequential, Combinational, Macro (SRAM banks), Clock (empty: the clock network is ideal), Pad.
# Caveats (the report repeats them): no clock tree, so no clock-network power; the SRAM bank libraries have leakage 0 and
# internal_power on input pins only, so the Macro row is a placeholder, not an SRAM power figure.
read_vcd -scope $::env(SCOPE) $::env(VCD)
puts "== activity"
report_activity_annotation
puts "== power"
report_power
puts "== end power"
