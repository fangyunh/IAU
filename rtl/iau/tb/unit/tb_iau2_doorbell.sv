// Unit tb of iau2_doorbell (plan Task 8): one doorbell covers every append, CQ report thresholds at POS 512, 64 and 4
// and on idle, a down drive announces nothing (CQ reports only with gate RUN), round robin over every queue and over
// SQ and CQ requests, abort_hold, then random traffic with db_ready back-pressure and a final drain. iau2_regs,
// iau2_qtable and iau2_doorbell run together in qd_world (qd_world.svh) with tb models of the other neighbours and a
// per-cycle reference model; three worlds run side by side: must (64 queues x 512), POS 64 (8 queues, 4 drives) and
// the small build (2 queues x 4, 1 drive).
`timescale 1ns/1ps
`default_nettype none

`include "tb_common.svh"
`include "qd_world.svh"

module tb_iau2_doorbell;
    logic clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, checks;

    qd_world #(.NQ(64), .QPD(2), .POS(512), .MODE(1), .NRAND(20000), .NWRAP(0))     u_must (.clk(clk));
    qd_world #(.NQ(8),  .QPD(2), .POS(64),  .MODE(1), .NRAND(20000), .NWRAP(0)) u_p64 (.clk(clk));
    qd_world #(.NQ(2),  .QPD(2), .POS(4),   .MODE(1), .NRAND(20000), .NWRAP(0)) u_small (.clk(clk));

    initial begin
        `TB_BEGIN
        #1 wait (u_must.done && u_p64.done && u_small.done);
        checks = u_must.checks + u_p64.checks + u_small.checks;
        `CHECK(u_must.nrand == u_must.NRAND && u_p64.nrand == u_p64.NRAND && u_small.nrand == u_small.NRAND,
               "a world stopped before its random cycles")
        `TB_END("iau2_doorbell")
    end
endmodule

`default_nettype wire
