`default_nettype none
// Memory type 1: single-port SRAM (plan Task 4, bank semantics of plan section 3). A write (en & we) stores wdata at
// the rising edge; a read (en & ~we) puts the word on rdata from the next cycle and holds it until the next read.
// BANK_D > 0 tiles ceil(DEPTH / BANK_D) rows x ceil(WIDTH / BANK_W) columns of srambank_<BANK_D/4>x4x<BANK_W>_6t122
// (the bank types of iau2_sram_banks.vh); a registered row index selects the read row. BANK_D = 0 is a plain
// register array with the same timing, allowed only for DEPTH < 256 (small build, small unit configurations).
// Contents are not reset; no word may be read before it was written.
module iau2_sram_sp #(
    parameter integer DEPTH  = 2048,
    parameter integer WIDTH  = 40,
    parameter integer BANK_D = 1024,
    parameter integer BANK_W = 32,
    parameter integer AW     = (DEPTH > 1) ? $clog2(DEPTH) : 1   // derived, never set
) (
    input  wire             clk,
    input  wire             en,
    input  wire             we,
    input  wire [AW-1:0]    addr,
    input  wire [WIDTH-1:0] wdata,
    output wire [WIDTH-1:0] rdata
);
    genvar r, c;
    generate
    if (BANK_D == 0) begin : g_generic
        if (DEPTH >= 256) begin : g_err
            iau2_sram_sp_error_generic_needs_depth_below_256 u_err ();  // elaboration fails on purpose
        end
        reg [WIDTH-1:0] mem [0:DEPTH-1];
        reg [WIDTH-1:0] rdata_q;
        always @(posedge clk)
            if (en) begin
                if (we) mem[addr] <= wdata;
                else    rdata_q <= mem[addr];
            end
        assign rdata = rdata_q;
    end else begin : g_banked
        localparam integer ROWS = (DEPTH + BANK_D - 1) / BANK_D;
        localparam integer COLS = (WIDTH + BANK_W - 1) / BANK_W;
        localparam integer TW   = COLS * BANK_W;                    // row width with the padding columns
        localparam integer BAW  = $clog2(BANK_D);
        localparam integer RW   = (ROWS > 1) ? $clog2(ROWS) : 1;
        wire              brd = en & ~we;
        wire              bwr = en & we;
        wire [BAW-1:0]    baddr;
        wire [RW-1:0]     row;
        wire [TW-1:0]     wd_pad;
        wire [ROWS*TW-1:0] do_all;

        if (AW > BAW) begin : g_rows
            assign baddr = addr[BAW-1:0];
            assign row   = addr[AW-1:BAW];
        end else if (AW == BAW) begin : g_one_row
            assign baddr = addr;
            assign row   = 1'b0;
        end else begin : g_short
            assign baddr = {{(BAW - AW){1'b0}}, addr};
            assign row   = 1'b0;
        end

        assign wd_pad[WIDTH-1:0] = wdata;
        if (TW > WIDTH) begin : g_pad
            assign wd_pad[TW-1:WIDTH] = {(TW - WIDTH){1'b0}};
        end

        for (r = 0; r < ROWS; r = r + 1) begin : g_row
            localparam integer RI = r;
            for (c = 0; c < COLS; c = c + 1) begin : g_col
                wire              bsel = en & (row == RI[RW-1:0]);
                wire [BANK_W-1:0] bwd  = wd_pad[c*BANK_W +: BANK_W];
                wire [BANK_W-1:0] bdo;
`define IAU2_SRAM_BANK_CASE
`include "iau2_sram_banks.vh"
`undef IAU2_SRAM_BANK_CASE
                assign do_all[(r*COLS + c)*BANK_W +: BANK_W] = bdo;
            end
        end

        if (ROWS > 1) begin : g_rsel
            reg [RW-1:0] row_q;   // row of the last read
            always @(posedge clk)
                if (brd) row_q <= row;
            assign rdata = do_all[row_q*TW +: WIDTH];
        end else begin : g_rsel1
            assign rdata = do_all[WIDTH-1:0];
            if (TW > WIDTH) begin : g_unused
                wire unused_pad = ^do_all[TW-1:WIDTH];  // padding columns are never read
            end
        end
    end
    endgenerate
endmodule
`default_nettype wire
