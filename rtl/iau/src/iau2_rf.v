`default_nettype none
// Memory type 2: flop register file (plan Task 4, design.md 4.2). One write port (stored at the rising edge) and NR
// combinational read ports; a read of the word being written gives the old word until the edge. Contents are not
// reset; no word may be read before it was written.
module iau2_rf #(
    parameter integer DEPTH = 4,
    parameter integer WIDTH = 8,
    parameter integer NR    = 1,
    parameter integer AW    = (DEPTH > 1) ? $clog2(DEPTH) : 1   // derived, never set
) (
    input  wire                clk,
    input  wire                we,
    input  wire [AW-1:0]       waddr,
    input  wire [WIDTH-1:0]    wdata,
    input  wire [NR*AW-1:0]    raddr,
    output wire [NR*WIDTH-1:0] rdata
);
    reg [WIDTH-1:0] mem [0:DEPTH-1];

    always @(posedge clk)
        if (we) mem[waddr] <= wdata;

    genvar i;
    generate
    for (i = 0; i < NR; i = i + 1) begin : g_rd
        assign rdata[i*WIDTH +: WIDTH] = mem[raddr[i*AW +: AW]];
    end
    endgenerate
endmodule
`default_nettype wire
