// Unit tb of iau2_store: SUP pipeline (S0-S3, forwarding, squash), arb_sup, arb_st_w, arb_ord_r, CMD/RET/ST/ORDER schedule and data, normal-path accesses per IO (plan Task 7).
// iau2_store and iau2_slots run together in st_world (st_world.svh, programs in st_prog.svh) with tb models of every
// client and a per-cycle reference model; three worlds run side by side: the must build (16,384 slots, 64 queues x 512,
// 16 cores, SRAM bank models), a mid one (16 slots, 2 queues x 4, 2 cores, GUAR 4, generic memories) and design.md's
// small build (4 slots, 2 queues x 4, 2 cores, 1 drive, GUAR 1, SWEEP_K 2 from iau2_sweep_k).
`timescale 1ns/1ps
`default_nettype none

`include "tb_common.svh"
`include "st_world.svh"

module tb_iau2_store;
    logic clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, checks;

    st_world #(.SLOTS(16384), .NQ(64), .POS(512), .CORES(16), .NDRIVE(32), .GUAR(256), .MODE(1),
               .NRAND(100000)) u_must (.clk(clk));
    st_world #(.SLOTS(16), .NQ(2), .POS(4), .CORES(2), .NDRIVE(1), .GUAR(4), .MODE(1),
               .NRAND(100000)) u_mid (.clk(clk));
    st_world #(.SLOTS(4), .NQ(2), .POS(4), .CORES(2), .NDRIVE(1), .GUAR(1), .MODE(1),
               .NRAND(100000)) u_small (.clk(clk));

    initial begin
        `TB_BEGIN
        #1 wait (u_must.done && u_mid.done && u_small.done);
        checks = u_must.checks + u_mid.checks + u_small.checks;
        `CHECK(u_must.nops >= u_must.NRAND && u_mid.nops >= u_mid.NRAND && u_small.nops >= u_small.NRAND,
               "a world stopped before its random ops")
        `TB_END("iau2_store")
    end
endmodule

`default_nettype wire
