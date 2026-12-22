// Unit tb of iau2_fifo: three configurations (4x8, 3x20 not a power of two, 1x4) against a reference queue under
// random push and pop in fill, drain and balanced phases. Every cycle checks full, empty, count and the head.
// Push on full and pop on empty are ignored. The run must reach full, empty after full, simultaneous push and
// pop at partial fill (not possible at depth 1), pointer wrap, both ignored cases, and a reset in mid run.
`timescale 1ns/1ps
`default_nettype none

`include "tb_common.svh"

module fifo_chk #(
    parameter integer DEPTH = 4,
    parameter integer WIDTH = 8,
    parameter integer OPS   = 20000
) (
    input  logic clk
);
    logic        done;
    int unsigned ops;   // ops run; the top checks ops == OPS, so a run cut short fails
    integer checks;
    localparam integer CW = $clog2(DEPTH + 1);

    logic             rst_n, push, pop, full, empty;
    logic [WIDTH-1:0] wdata, rdata;
    logic [CW-1:0]    count;

    iau2_fifo #(.DEPTH(DEPTH), .WIDTH(WIDTH)) dut (
        .clk(clk), .rst_n(rst_n), .push(push), .wdata(wdata), .pop(pop), .rdata(rdata),
        .full(full), .empty(empty), .count(count));

    logic [WIDTH-1:0] q [$];
    int unsigned      n_full, n_empty_after_full, n_both, n_push_full, n_pop_empty, n_pushed;
    bit               was_full;

    task automatic check_state();
        `CHECK(full === (q.size() == DEPTH) && empty === (q.size() == 0) && int'(count) == q.size(),
               $sformatf("depth %0d: full %b empty %b count %0d, model holds %0d", DEPTH, full, empty, count, q.size()))
        if (q.size() != 0)
            `CHECK(rdata === q[0], $sformatf("depth %0d: head %h, want %h", DEPTH, rdata, q[0]))
    endtask

    // one clock with the given push and pop requests; the model takes what the FIFO must take
    task automatic cyc(input bit pu, input bit po);
        bit tpu, tpo;
        @(negedge clk);
        push = pu;
        pop = po;
        wdata = WIDTH'($urandom);
        #1 check_state();
        tpu = pu && q.size() < DEPTH;
        tpo = po && q.size() > 0;
        if (pu && !tpu) n_push_full++;
        if (po && !tpo) n_pop_empty++;
        if (tpu && tpo) n_both++;
        @(posedge clk);
        #1 if (tpo) void'(q.pop_front());
        if (tpu) begin
            q.push_back(wdata);
            n_pushed++;
        end
        if (q.size() == DEPTH) begin
            n_full++;
            was_full = 1'b1;
        end
        if (q.size() == 0 && was_full) begin
            n_empty_after_full++;
            was_full = 1'b0;
        end
        check_state();
    endtask

    initial begin
        int unsigned pp, pq;
        checks = 0;
        done = 1'b0;
        rst_n = 1'b0;
        push = 1'b0;
        pop = 1'b0;
        repeat (2) @(posedge clk);
        #1 rst_n = 1'b1;
        for (ops = 0; ops < OPS; ops++) begin
            if (ops % 64 == 0) begin               // a new phase: fill-biased, drain-biased or balanced
                case ($urandom % 3)
                    0: begin pp = 12; pq = 4; end
                    1: begin pp = 4; pq = 12; end
                    default: begin pp = 8; pq = 8; end
                endcase
            end
            cyc($urandom % 16 < pp, $urandom % 16 < pq);
            if (ops == OPS / 2) begin              // reset in mid run empties the FIFO
                @(negedge clk);
                rst_n = 1'b0;
                push = 1'b1;
                @(posedge clk);
                #1 rst_n = 1'b1;
                q.delete();
                was_full = 1'b0;
                check_state();
            end
        end
        `CHECK(n_full > 0 && n_empty_after_full > 0 && (n_both > 0 || DEPTH == 1) && n_push_full > 0 && n_pop_empty > 0 &&
               n_pushed > 2 * DEPTH, $sformatf("depth %0d coverage: full %0d empty-after-full %0d both %0d push-on-full %0d pop-on-empty %0d pushed %0d",
               DEPTH, n_full, n_empty_after_full, n_both, n_push_full, n_pop_empty, n_pushed))
        done = 1'b1;
    end
endmodule

module tb_iau2_fifo;
    logic   clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, checks;

    fifo_chk #(.DEPTH(4), .WIDTH(8))  u_c0 (.clk(clk));
    fifo_chk #(.DEPTH(3), .WIDTH(20)) u_c1 (.clk(clk));
    fifo_chk #(.DEPTH(1), .WIDTH(4))  u_c2 (.clk(clk));

    initial begin
        `TB_BEGIN
        #1 wait (u_c0.done && u_c1.done && u_c2.done);
        checks = u_c0.checks + u_c1.checks + u_c2.checks;
        `CHECK(u_c0.ops == u_c0.OPS && u_c1.ops == u_c1.OPS && u_c2.ops == u_c2.OPS, "a checker stopped before all its ops")
        `TB_END("iau2_fifo")
    end
endmodule

`default_nettype wire
