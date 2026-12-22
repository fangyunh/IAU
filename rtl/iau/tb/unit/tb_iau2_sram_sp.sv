// Unit tb of iau2_sram_sp: five configurations (banked 16384x167 on 1024x80, 16384x128 on 1024x34, 32768x16 on
// 1024x16, 64x512 generic and 64x512 on 1024x32) against a reference array. Random write and read (reads only of
// written words), back-to-back alternating write and read, read right after a write of the same word, writes
// over the word last read, idle cycles with random inputs; rdata is checked every cycle, which also checks that
// a read value holds until the next read.
`timescale 1ns/1ps
`default_nettype none

`include "tb_common.svh"

module sram_chk #(
    parameter integer DEPTH  = 64,
    parameter integer WIDTH  = 8,
    parameter integer BANK_D = 0,
    parameter integer BANK_W = 0,
    parameter integer OPS    = 20000
) (
    input  logic clk
);
    logic        done;
    int unsigned ops;   // ops run; the top checks ops == OPS, so a run cut short fails
    integer checks;
    localparam integer AW = (DEPTH > 1) ? $clog2(DEPTH) : 1;

    logic             en, we;
    logic [AW-1:0]    addr;
    logic [WIDTH-1:0] wdata, rdata;

    iau2_sram_sp #(.DEPTH(DEPTH), .WIDTH(WIDTH), .BANK_D(BANK_D), .BANK_W(BANK_W)) dut (
        .clk(clk), .en(en), .we(we), .addr(addr), .wdata(wdata), .rdata(rdata));

    logic [WIDTH-1:0] refm [DEPTH];
    bit               written [DEPTH];
    int               wlist [$];
    logic [WIDTH-1:0] exp_rd;
    bit               have_rd;
    logic [AW-1:0]    last_w, last_r;

    function automatic logic [WIDTH-1:0] rnd_data();
        logic [WIDTH+31:0] t;
        for (int i = 0; i < WIDTH; i += 32) t[i +: 32] = $urandom;
        return t[WIDTH-1:0];
    endfunction

    function automatic logic [AW-1:0] rnd_addr();
        int unsigned k = $urandom % 8;
        int unsigned bd = (BANK_D == 0) ? 256 : BANK_D;
        int unsigned rows = (DEPTH + bd - 1) / bd;
        int unsigned r = $urandom % rows;
        int unsigned a;
        case (k)
            0: a = 0;
            1: a = DEPTH - 1;
            2: a = r * bd;                       // first word of a bank row
            3: a = (r + 1) * bd - 1;             // last word of a bank row
            default: a = $urandom % DEPTH;
        endcase
        if (a >= DEPTH) a = DEPTH - 1;
        return a[AW-1:0];
    endfunction

    // one clock: drive after a falling edge, the DUT acts at the rising edge, check at the next falling edge
    task automatic cyc(input bit e, input bit w, input logic [AW-1:0] a, input logic [WIDTH-1:0] d);
        en = e;
        we = w;
        addr = a;
        wdata = d;
        @(negedge clk);
        if (e && w) begin
            refm[a] = d;
            if (!written[a]) begin
                written[a] = 1'b1;
                wlist.push_back(int'(a));
            end
            last_w = a;
        end
        if (e && !w) begin
            exp_rd = refm[a];
            have_rd = 1'b1;
            last_r = a;
        end
        if (have_rd)
            `CHECK(rdata === exp_rd, $sformatf("%0dx%0d bank %0dx%0d: rdata %h, want %h (last read %0d)",
                   DEPTH, WIDTH, BANK_D, BANK_W, rdata, exp_rd, last_r))
    endtask

    task automatic wr(input logic [AW-1:0] a); cyc(1'b1, 1'b1, a, rnd_data()); endtask
    task automatic rd(input logic [AW-1:0] a); cyc(1'b1, 1'b0, a, rnd_data()); endtask
    function automatic logic [AW-1:0] any_written();
        return wlist[$urandom % wlist.size()][AW-1:0];
    endfunction

    initial begin
        int unsigned k;
        checks = 0;
        done = 1'b0;
        have_rd = 1'b0;
        en = 1'b0;
        @(negedge clk);
        // edges first: every row's first and last word, strictly alternating write and read of that word
        for (int r = 0; r * ((BANK_D == 0) ? 256 : BANK_D) < DEPTH; r++) begin
            int unsigned bd = (BANK_D == 0) ? 256 : BANK_D;
            int unsigned lo = r * bd, hi = (r + 1) * bd - 1;
            if (hi >= DEPTH) hi = DEPTH - 1;
            wr(lo[AW-1:0]); rd(lo[AW-1:0]);
            wr(hi[AW-1:0]); rd(hi[AW-1:0]);
        end
        for (ops = 0; ops < OPS; ops++) begin
            k = $urandom % 16;
            if (k < 8) begin                     // back-to-back alternating: write, then read
                wr(rnd_addr());
                rd((k < 2) ? last_w : any_written());
            end else if (k < 10) begin           // idle, random inputs must do nothing
                cyc(1'b0, 1'($urandom), rnd_addr(), rnd_data());
            end else if (k < 12) begin           // write over the word last read: rdata holds
                wr(last_r);
            end else if (k < 14) begin           // read, read
                rd(any_written());
                rd(any_written());
            end else begin                       // write, write
                wr(rnd_addr());
                wr(rnd_addr());
            end
        end
        done = 1'b1;
    end
endmodule

module tb_iau2_sram_sp;
    logic   clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, checks;

    sram_chk #(.DEPTH(16384), .WIDTH(167), .BANK_D(1024), .BANK_W(80)) u_c0 (.clk(clk));
    sram_chk #(.DEPTH(16384), .WIDTH(128), .BANK_D(1024), .BANK_W(34)) u_c1 (.clk(clk));
    sram_chk #(.DEPTH(32768), .WIDTH(16),  .BANK_D(1024), .BANK_W(16)) u_c2 (.clk(clk));
    sram_chk #(.DEPTH(64),    .WIDTH(512), .BANK_D(0),    .BANK_W(0))  u_c3 (.clk(clk));
    sram_chk #(.DEPTH(64),    .WIDTH(512), .BANK_D(1024), .BANK_W(32)) u_c4 (.clk(clk));

    initial begin
        `TB_BEGIN
        #1 wait (u_c0.done && u_c1.done && u_c2.done && u_c3.done && u_c4.done);
        checks = u_c0.checks + u_c1.checks + u_c2.checks + u_c3.checks + u_c4.checks;
        `CHECK(u_c0.ops == u_c0.OPS && u_c1.ops == u_c1.OPS && u_c2.ops == u_c2.OPS && u_c3.ops == u_c3.OPS && u_c4.ops == u_c4.OPS, "a checker stopped before all its ops")
        `TB_END("iau2_sram_sp")
    end
endmodule

`default_nettype wire
