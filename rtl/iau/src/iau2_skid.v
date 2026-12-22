`default_nettype none
// Two-entry registered valid/ready buffer (plan Task 4; the face crossing buffer of spec 3f). out_valid, out_data
// and in_ready come from flops only, so no combinational path runs from an input to an output. Full rate when the
// output is ready; a stalled output keeps its payload, and one more input beat waits in the skid entry.
module iau2_skid #(
    parameter integer WIDTH = 8
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire             in_valid,
    output wire             in_ready,
    input  wire [WIDTH-1:0] in_data,
    output wire             out_valid,
    input  wire             out_ready,
    output wire [WIDTH-1:0] out_data
);
    reg             o_v_q, s_v_q;   // output entry, skid entry valid
    reg [WIDTH-1:0] o_d_q, s_d_q;

    always @(posedge clk) begin
        if (!rst_n) begin
            o_v_q <= 1'b0;
            s_v_q <= 1'b0;
        end else if (out_ready | ~o_v_q) begin   // the output entry moves on or is empty
            o_v_q <= s_v_q | in_valid;
            s_v_q <= 1'b0;
        end else if (in_valid & ~s_v_q) begin    // output stalled: the input beat waits in the skid entry
            s_v_q <= 1'b1;
        end
    end

    always @(posedge clk) begin
        if (out_ready | ~o_v_q)       o_d_q <= s_v_q ? s_d_q : in_data;
        else if (in_valid & ~s_v_q)   s_d_q <= in_data;
    end

    assign in_ready  = ~s_v_q;
    assign out_valid = o_v_q;
    assign out_data  = o_d_q;
endmodule
`default_nettype wire
