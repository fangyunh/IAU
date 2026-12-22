// Bound assertions and cover points of iau2_doorbell (plan Task 8; design.md B-076, B-078). The grant is a pending
// request; a pending request waits for at most 2 x NQ - 1 pushes of other requests (round robin, B-076); the value is
// a position of the queue (B-078); push events only with db_ready.
`default_nettype none
/* verilator coverage_off */   // bind-module wires and shadows are not RTL code coverage; its cover points still count

module iau2_doorbell_sva #(
    parameter integer NQ  = 64,
    parameter integer POS = 512,
    parameter integer QW  = 6,
    parameter integer PW  = 9
) (
    input wire          clk,
    input wire          rst_n,
    input wire [NQ-1:0] sq_pend,
    input wire [NQ-1:0] cq_pend,
    input wire [QW-1:0] db_q,
    input wire [QW-1:0] dba_q,
    input wire          is_cq,
    input wire          ann_v,
    input wire [QW-1:0] ann_q,
    input wire          ring_v,
    input wire [QW-1:0] ring_q,
    input wire          db_valid,
    input wire [31:0]   db_data,
    input wire          db_ready
);
    localparam integer N = 2 * NQ;
    wire [N-1:0] req  = {cq_pend, sq_pend};
    wire         push = db_valid && db_ready;
    int          wt [N];   // pushes of other requests while this one is pending
    always @(posedge clk)
        for (int i = 0; i < N; i++)
            if (!rst_n || !req[i] || (push && int'({is_cq, db_q}) == i)) wt[i] <= 0;
            else if (push) wt[i] <= wt[i] + 1;

    a_valid: assert property (@(posedge clk) disable iff (!rst_n) db_valid == |req);
    a_grant: assert property (@(posedge clk) disable iff (!rst_n) db_valid |-> req[{is_cq, db_q}] && dba_q == db_q);
    a_value: assert property (@(posedge clk) disable iff (!rst_n) db_valid |-> db_data < POS);   // B-078
    a_events: assert property (@(posedge clk) disable iff (!rst_n)
        ann_v == (push && !is_cq) && ring_v == (push && is_cq) && (!push || (ann_q == db_q && ring_q == db_q)));
    a_known: assert property (@(posedge clk) disable iff (!rst_n) !$isunknown({db_valid, ann_v, ring_v}));
    a_known_g: assert property (@(posedge clk) disable iff (!rst_n) db_valid |-> !$isunknown({db_q, is_cq, db_data}));
    genvar k;
    generate for (k = 0; k < N; k = k + 1) begin : g_w
        a_fair: assert property (@(posedge clk) disable iff (!rst_n) wt[k] < N);   // B-076
    end endgenerate

    c_sq: cover property (@(posedge clk) disable iff (!rst_n) push && !is_cq);
    c_cq: cover property (@(posedge clk) disable iff (!rst_n) push && is_cq);
    c_stall: cover property (@(posedge clk) disable iff (!rst_n) $past(db_valid && !db_ready) && push);
    c_all: cover property (@(posedge clk) disable iff (!rst_n) &req);
endmodule

bind iau2_doorbell iau2_doorbell_sva #(.NQ(NQ), .POS(POS), .QW(QW), .PW(PW)) u_doorbell_sva (.*);

/* verilator coverage_on */
`default_nettype wire
