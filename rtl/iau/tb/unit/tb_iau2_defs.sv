// Unit tb of iau2_defs.vh: the Verilog iau2_win_decode against the C iau2_win_decode vectors written by
// check_layout (+vectors=<file>, default results/iau_rtl/layout/win_vectors.hex), and iau2_status.
`timescale 1ns/1ps
`default_nettype none

`include "tb_common.svh"

module tb_iau2_defs;
`include "iau2_defs.vh"

    localparam integer VEC_N = 4096;

    integer             seed, checks, n, fd, rc;
    string              path;
    logic [63:0]        a;
    logic [31:0]        r, ix, en;
    logic [IAU2_WD_BITS-1:0] d, want;

    initial begin
        `TB_BEGIN
        n = 0;
        if (!$value$plusargs("vectors=%s", path)) path = "results/iau_rtl/layout/win_vectors.hex";
        fd = $fopen(path, "r");
        if (fd == 0) $fatal(1, "cannot open %s (run check_layout first)", path);
        while (!$feof(fd)) begin
            rc = $fscanf(fd, "%h %h %h %h\n", a, r, ix, en);
            if (rc == 4) begin
                d = iau2_win_decode(a);
                want = {en[IAU2_WD_ENTRY_W-1:0], ix[IAU2_WD_INDEX_W-1:0], r[IAU2_WD_REGION_W-1:0]};
                `CHECK(d == want && r < 4 && ix >> IAU2_WD_INDEX_W == 0 && en >> IAU2_WD_ENTRY_W == 0,
                       $sformatf("win_decode(%h) = %h, C gives region %0d index %0d entry %0d", a, d, r, ix, en))
                n = n + 1;
            end
        end
        $fclose(fd);
        `CHECK(n == VEC_N, $sformatf("%0d vectors read, %0d expected", n, VEC_N))
        `CHECK(iau2_status(IAU2_SC_INVALID_OPCODE, 1'b1) == IAU2_STATUS_INVALID_OPCODE, "status INVALID_OPCODE")
        `CHECK(iau2_status(IAU2_SC_INVALID_FIELD, 1'b1) == IAU2_STATUS_INVALID_FIELD, "status INVALID_FIELD")
        `CHECK(iau2_status(IAU2_SC_INVALID_NAMESPACE_OR_FORMAT, 1'b1) == IAU2_STATUS_INVALID_NAMESPACE_OR_FORMAT,
               "status INVALID_NAMESPACE_OR_FORMAT")
        `CHECK(iau2_status(IAU2_SC_NAMESPACE_NOT_READY, 1'b0) == IAU2_STATUS_NAMESPACE_NOT_READY,
               "status NAMESPACE_NOT_READY")
        `CHECK(iau2_status(IAU2_SC_COMMAND_SEQUENCE_ERROR, 1'b1) == IAU2_STATUS_COMMAND_SEQUENCE_ERROR,
               "status COMMAND_SEQUENCE_ERROR")
        `CHECK(iau2_status(IAU2_SC_ABORTED_BY_REQUEST, 1'b1) == IAU2_STATUS_ABORTED_BY_REQUEST,
               "status ABORTED_BY_REQUEST")
        `TB_END("defs")
    end
endmodule

`default_nettype wire
