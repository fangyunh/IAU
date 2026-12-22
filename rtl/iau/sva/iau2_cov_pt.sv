// One cover point per generate index (plan Task 20b review): Verilator writes the covers of one label inside a generate loop
// as one point (every coverage key but the hierarchy is equal, so verilated_cov.cpp combines them), which hides a per-index
// hole. A per-core, per-drive or per-kind point is therefore an instance of this module with SITE = the point's label and IDX =
// the loop index: each parameter set is a module of its own (its own coverage page), so every (label, index) is a point of its
// own (h = ...g_<loop>[<i>].<label>.c_pt; with IDX alone, the same index of two labels would be one module and one point).
`default_nettype none
/* verilator coverage_off */   // a bind-side helper, not RTL code coverage; its cover point still counts

module iau2_cov_pt #(
    parameter string  SITE = "",  // the point's label and
    parameter integer IDX  = 0    // the generate index: together they make each instance a module of its own
) (
    input wire clk,
    input wire rst_n,
    input wire ev
);
    c_pt: cover property (@(posedge clk) disable iff (!rst_n) ev);
endmodule

/* verilator coverage_on */
`default_nettype wire
