# PLATFORM_TCL of the IAU2 P&R (config.mk): the platform's own file, then no Fmax (plan section 2: never
# report_clock_min_period, never an Fmax). ORFS report_metrics calls both at every stage; load_design sources this
# after report_metrics.tcl, so the no-ops win. The other metrics (setup/hold ws, tns, skew) are kept.
source $::env(PLATFORM_DIR)/liberty_suppressions.tcl
proc report_clock_min_period {args} {}
proc report_fmax_metric {args} {}
