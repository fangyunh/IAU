`default_nettype none
// Synchronous FIFO on iau2_rf (plan Task 4). push is taken only when !full, pop only when !empty (a push on full or
// a pop on empty is ignored); rdata is the head, valid while !empty. full, empty and count come from flops only.
module iau2_fifo #(
    parameter integer DEPTH = 4,
    parameter integer WIDTH = 8,
    parameter integer AW    = (DEPTH > 1) ? $clog2(DEPTH) : 1,   // derived, never set
    parameter integer CW    = $clog2(DEPTH + 1)                  // derived, never set
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire             push,
    input  wire [WIDTH-1:0] wdata,
    input  wire             pop,
    output wire [WIDTH-1:0] rdata,
    output wire             full,
    output wire             empty,
    output wire [CW-1:0]    count
);
    localparam integer LAST = DEPTH - 1;

    reg  [AW-1:0] wp_q, rp_q;
    reg  [CW-1:0] cnt_q;
    wire          do_push = push & ~full;
    wire          do_pop  = pop & ~empty;

    always @(posedge clk) begin
        if (!rst_n) begin
            wp_q  <= {AW{1'b0}};
            rp_q  <= {AW{1'b0}};
            cnt_q <= {CW{1'b0}};
        end else begin
            if (do_push) wp_q <= (wp_q == LAST[AW-1:0]) ? {AW{1'b0}} : wp_q + 1'b1;
            if (do_pop)  rp_q <= (rp_q == LAST[AW-1:0]) ? {AW{1'b0}} : rp_q + 1'b1;
            if (do_push & ~do_pop)      cnt_q <= cnt_q + 1'b1;
            else if (do_pop & ~do_push) cnt_q <= cnt_q - 1'b1;
        end
    end

    assign full  = cnt_q == DEPTH[CW-1:0];
    assign empty = cnt_q == {CW{1'b0}};
    assign count = cnt_q;

    iau2_rf #(.DEPTH(DEPTH), .WIDTH(WIDTH), .NR(1)) u_rf (
        .clk(clk), .we(do_push), .waddr(wp_q), .wdata(wdata), .raddr(rp_q), .rdata(rdata));
endmodule
`default_nettype wire
