// Unit tb of iau2_rf: two configurations (4x128 with 2 read ports, 6x13 with 3) against a reference array.
// Every read port is checked combinationally within the cycle (old word before the rising edge, also when it
// reads the word being written), and again after the edge, when a write must be visible.
`timescale 1ns/1ps
`default_nettype none

`include "tb_common.svh"

module rf_chk #(
    parameter integer DEPTH = 4,
    parameter integer WIDTH = 8,
    parameter integer NR    = 1,
    parameter integer OPS   = 20000
) (
    input  logic clk
);
    logic        done;
    int unsigned ops;   // ops run; the top checks ops == OPS, so a run cut short fails
    integer checks;
    localparam integer AW = (DEPTH > 1) ? $clog2(DEPTH) : 1;

    logic                we;
    logic [AW-1:0]       waddr;
    logic [WIDTH-1:0]    wdata;
    logic [NR*AW-1:0]    raddr;
    logic [NR*WIDTH-1:0] rdata;

    iau2_rf #(.DEPTH(DEPTH), .WIDTH(WIDTH), .NR(NR)) dut (
        .clk(clk), .we(we), .waddr(waddr), .wdata(wdata), .raddr(raddr), .rdata(rdata));

    logic [WIDTH-1:0] refm [DEPTH];
    bit               written [DEPTH];

    function automatic logic [WIDTH-1:0] rnd_data();
        logic [WIDTH+31:0] t;
        for (int i = 0; i < WIDTH; i += 32) t[i +: 32] = $urandom;
        return t[WIDTH-1:0];
    endfunction

    function automatic logic [AW-1:0] rnd_addr();
        int unsigned a = $urandom % DEPTH;
        return a[AW-1:0];
    endfunction

    task automatic check_reads(input string when);
        for (int i = 0; i < NR; i++) begin
            int unsigned a = int'(raddr[i*AW +: AW]);
            if (written[a])
                `CHECK(rdata[i*WIDTH +: WIDTH] === refm[a], $sformatf("%0dx%0d port %0d %s: word %0d = %h, want %h",
                       DEPTH, WIDTH, i, when, a, rdata[i*WIDTH +: WIDTH], refm[a]))
        end
    endtask

    initial begin
        checks = 0;
        done = 1'b0;
        we = 1'b0;
        // fill every word once, so most reads below are checked
        for (int a = 0; a < DEPTH; a++) begin
            @(negedge clk);
            we = 1'b1;
            waddr = a[AW-1:0];
            wdata = rnd_data();
            @(posedge clk);
            #1 refm[a] = wdata;
            written[a] = 1'b1;
        end
        for (ops = 0; ops < OPS; ops++) begin
            @(negedge clk);
            we = 1'($urandom);
            waddr = rnd_addr();
            wdata = rnd_data();
            for (int i = 0; i < NR; i++) raddr[i*AW +: AW] = ($urandom % 4 == 0) ? waddr : rnd_addr();
            #1 check_reads("before the edge");
            @(posedge clk);
            #1 if (we) refm[waddr] = wdata;
            check_reads("after the edge");
        end
        done = 1'b1;
    end
endmodule

module tb_iau2_rf;
    logic   clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, checks;

    rf_chk #(.DEPTH(4), .WIDTH(128), .NR(2)) u_c0 (.clk(clk));
    rf_chk #(.DEPTH(6), .WIDTH(13),  .NR(3)) u_c1 (.clk(clk));

    initial begin
        `TB_BEGIN
        #1 wait (u_c0.done && u_c1.done);
        checks = u_c0.checks + u_c1.checks;
        `CHECK(u_c0.ops == u_c0.OPS && u_c1.ops == u_c1.OPS, "a checker stopped before all its ops")
        `TB_END("iau2_rf")
    end
endmodule

`default_nettype wire
