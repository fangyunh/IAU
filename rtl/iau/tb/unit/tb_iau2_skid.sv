// Unit tb of iau2_skid: a numbered stream under random valid and ready. Checks: every accepted beat comes out
// once and in order (no loss, no duplication), the output payload holds while valid && !ready, the outputs
// (out_valid, out_data, in_ready) do not move when the inputs change within a cycle (no combinational path),
// one beat per cycle when both sides are always ready, and the reset state.
`timescale 1ns/1ps
`default_nettype none

`include "tb_common.svh"

module tb_iau2_skid;
    localparam integer WIDTH = 16;
    localparam integer OPS = 40000;

    logic clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, checks;

    logic             rst_n, in_valid, in_ready, out_valid, out_ready;
    logic [WIDTH-1:0] in_data, out_data;

    iau2_skid #(.WIDTH(WIDTH)) dut (
        .clk(clk), .rst_n(rst_n), .in_valid(in_valid), .in_ready(in_ready), .in_data(in_data),
        .out_valid(out_valid), .out_ready(out_ready), .out_data(out_data));

    logic [WIDTH-1:0] q [$];
    logic [WIDTH-1:0] next_beat, held;
    bit               stalled, pend_in;
    int unsigned      n_in, n_out, n_stall;

    // one clock: pv / pr are the chances (of 16) of offering a new beat and of taking one
    task automatic cyc(input int unsigned pv, input int unsigned pr);
        logic             ov, ir, ti, to;
        logic [WIDTH-1:0] od;
        @(negedge clk);
        if (!pend_in) begin                      // an offer not yet taken is held unchanged
            in_valid = $urandom % 16 < pv;
            in_data = next_beat;
        end
        out_ready = $urandom % 16 < pr;
        #1 ov = out_valid;
        od = out_data;
        ir = in_ready;
        if (stalled)
            `CHECK(out_valid && out_data === held, $sformatf("stalled payload moved: valid %b data %h, held %h",
                   out_valid, out_data, held))
        begin                                    // inputs wiggle within the cycle: outputs stay
            logic sv = in_valid, sr = out_ready;
            logic [WIDTH-1:0] sd = in_data;
            in_valid = ~sv;
            out_ready = ~sr;
            in_data = ~sd;
            #1 `CHECK(out_valid === ov && out_data === od && in_ready === ir, "output moved with an input")
            in_valid = sv;
            out_ready = sr;
            in_data = sd;
        end
        #1 ti = in_valid && in_ready;           // the transfers of this clock, sampled before its edge
        to = out_valid && out_ready;
        stalled = out_valid && !out_ready;
        pend_in = in_valid && !ti;
        @(posedge clk);
        if (ti) begin
            q.push_back(in_data);
            next_beat = next_beat + 1'b1;
            n_in++;
        end
        if (to) begin
            `CHECK(q.size() != 0 && od === q[0], $sformatf("out %h, want %h (%0d queued)", od,
                   (q.size() != 0) ? q[0] : 'x, q.size()))
            void'(q.pop_front());
            n_out++;
        end
        if (stalled) begin
            held = od;
            n_stall++;
        end
    endtask

    initial begin
        int unsigned pv, pr, n0;
        `TB_BEGIN
        rst_n = 1'b0;
        in_valid = 1'b1;
        out_ready = 1'b0;
        in_data = '0;
        next_beat = '0;
        stalled = 1'b0;
        pend_in = 1'b0;
        repeat (2) @(posedge clk);
        #1 `CHECK(!out_valid && in_ready, "reset state: out_valid 0, in_ready 1")
        rst_n = 1'b1;
        in_valid = 1'b0;
        for (int n = 0; n < OPS; n++) begin
            if (n % 128 == 0) begin
                pv = 1 + $urandom % 16;
                pr = 1 + $urandom % 16;
            end
            cyc(pv, pr);
        end
        // full rate: both sides always ready, one beat per cycle after the first
        n0 = n_out;
        repeat (4) cyc(16, 16);
        n0 = n_out;
        repeat (200) cyc(16, 16);
        `CHECK(n_out - n0 == 200, $sformatf("full rate: %0d beats in 200 cycles", n_out - n0))
        // drain
        repeat (4) cyc(0, 16);
        `CHECK(q.size() == 0 && !out_valid && n_in == n_out, $sformatf("drain: %0d queued, in %0d out %0d",
               q.size(), n_in, n_out))
        `CHECK(n_stall > 1000, $sformatf("only %0d stalled cycles", n_stall))
        `TB_END("iau2_skid")
    end
endmodule

`default_nettype wire
