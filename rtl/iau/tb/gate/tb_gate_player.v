// Gate-level port replay (plan Task 26, Icarus, 4-state). rtl/iau/syn/gate_models.py writes tb_gate_ports.vh: the port regs
// and wires, the dut instance, the per-cycle unpack of the recorded words (inputs and the RTL outputs) and the per-signal
// compare. Plusargs: +hex=FILE (packed words), +run=NAME, +ws=A +we=B (VCD cycles A to B), +vcd=FILE.
// Cycle i: clk low, inputs of word i applied, outputs compared 4 ns later (zero-delay cells), rising edge at 5 ns.
// Payload outputs (data, tag, line, be, last, err) are compared while the recorded valid is 1 (a valid/ready contract leaves them free otherwise); X on them while invalid is counted in the INFO line.
// Compared from the first cycle with rst_n high (the RTL recording's outputs in reset are 2-state zeros); any difference or X
// from then on is an error. Output: GATE PASS|FAIL <run> cycles=<n> mismatches=<cycles with a difference> x_outputs=<signals X>.
`timescale 1ns/1ps
module tb;
    reg clk = 0;
    integer xinv = 0, ncyc = 0, cyc = 0, nbad = 0, xs = 0, badcyc = 0, first = -1, ws = -1, we = -1, started = 0, start_cyc = -1;
    reg [8191:0] hexf, run, vcdf;  // plusarg strings up to 1,023 characters: a longer one would be cut, so the top byte must stay 0
    reg [255:0] winstr;
    `include "tb_gate_ports.vh"
    integer pre;
    initial begin
        if (!$value$plusargs("hex=%s", hexf)) begin $display("GATE FAIL no +hex"); $finish; end
        if (!$value$plusargs("run=%s", run)) run = "run";
        if ($value$plusargs("vcd=%s", vcdf) && vcdf[8191:8184] != 0 || hexf[8191:8184] != 0 || run[8191:8184] != 0) begin
            $display("GATE FAIL plusarg path longer than 1,023 characters"); $finish;
        end
        if (!$value$plusargs("ncyc=%d", ncyc) || ncyc > NMAX) begin $display("GATE FAIL bad +ncyc"); $finish; end
        $readmemh(hexf, pm);
        if ($value$plusargs("ws=%d", ws) && $value$plusargs("we=%d", we)) begin
            if (!$value$plusargs("vcd=%s", vcdf)) begin $display("GATE FAIL +ws needs +vcd"); $finish; end
            $dumpfile(vcdf);
            $dumpvars(0, dut);
            $dumpoff;
        end
        for (cyc = 0; cyc < ncyc; cyc = cyc + 1) begin
            clk = 0;
            drive;
            if (cyc == ws) $dumpon;
            if (cyc == we) $dumpoff;
            #4;
            if (start_cyc < 0 && rst_n === 1'b1) start_cyc = cyc;
            if (start_cyc >= 0) begin
                pre = nbad;
                cmp;
                if (nbad != pre) begin badcyc = badcyc + 1; if (first < 0) first = cyc; end
            end
            #1 clk = 1;
            #5;
        end
        if (we >= 0 && we >= ncyc) $dumpoff;
        if (badcyc == 0 && xs == 0 && start_cyc >= 0) $display("GATE PASS %0s cycles=%0d mismatches=0 x_outputs=0", run, ncyc);
        else $display("GATE FAIL %0s cycles=%0d mismatches=%0d x_outputs=%0d first_bad_cycle=%0d (compared from cycle %0d)", run, ncyc, badcyc, xs, first, start_cyc);
        $display("GATE INFO %0s payload_x_while_invalid=%0d (signal-cycles, not an error)", run, xinv);
        $finish;
    end
endmodule
