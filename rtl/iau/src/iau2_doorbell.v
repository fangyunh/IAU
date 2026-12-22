`default_nettype none
// Doorbell unit of spec 3c (plan Task 8; design.md sections 1.2, 6; B-074..B-078; D-038). Round robin over the 2 x NQ
// requests {cq_pend, sq_pend} (index q: SQ tail of queue q, NQ + q: CQ head of queue q) from qtable's registered
// pends; the grant looks up the value (qtable: appended or completed mod POS) and the address (regs: SQ_DB_ADDR or
// CQ_DB_ADDR) and goes to the db skid in the same cycle (pend to db skid 1). The push is db_valid & db_ready: at its
// edge qtable takes ann_v (announced := appended) or ring_v (cq_rung := completed, cq_reported := completed - strays),
// and the round-robin pointer moves past the grant. The request is chosen again every cycle, so while db_ready = 0 the
// offered value follows the live counters and the push carries the value qtable records: back-pressure loses
// nothing and one doorbell covers every append before its push. Only the pointer is a flop.
module iau2_doorbell #(
    parameter integer NQ  = 64,
    parameter integer POS = 512,
    parameter integer QW  = (NQ > 1) ? $clog2(NQ) : 1,    // derived, never set
    parameter integer PW  = (POS > 1) ? $clog2(POS) : 1   // derived, never set
) (
    clk,
    rst_n,
    sq_pend,
    cq_pend,
    db_q,
    db_tail,
    db_head,
    dba_q,
    dba_sq,
    dba_cq,
    ann_v,
    ann_q,
    ring_v,
    ring_q,
    db_valid,
    db_addr,
    db_data,
    db_ready
);
    `include "iau2_defs.vh"
    localparam integer DBW = IAU2_DB_DATA_W;
    localparam integer N   = 2 * NQ, NW = QW + 1;           // requests and their index width
    localparam integer M   = 2 * N, LM = NW + 1;            // the doubled vector {req, req above the pointer}

    input  wire            clk;
    input  wire            rst_n;
    input  wire [NQ-1:0]   sq_pend;
    input  wire [NQ-1:0]   cq_pend;
    output wire [QW-1:0]   db_q;
    input  wire [PW-1:0]   db_tail;
    input  wire [PW-1:0]   db_head;
    output wire [QW-1:0]   dba_q;
    input  wire [63:0]     dba_sq;
    input  wire [63:0]     dba_cq;
    output wire            ann_v;
    output wire [QW-1:0]   ann_q;
    output wire            ring_v;
    output wire [QW-1:0]   ring_q;
    output wire            db_valid;
    output wire [63:0]     db_addr;
    output wire [DBW-1:0]  db_data;
    input  wire            db_ready;

    generate
    if ((1 << QW) != NQ || NQ < 2 || PW > DBW) begin : g_err
        iau2_doorbell_error_params u_err ();  // elaboration fails on purpose: NQ a power of two, value fits db_data
    end
    endgenerate

    reg  [NW-1:0] ptr_q;                                      // highest priority request index
    wire [N-1:0]  req = {cq_pend, sq_pend};
    reg  [N-1:0]  above;                                      // requests at or above the pointer
    integer k;
    always @* for (k = 0; k < N; k = k + 1) above[k] = req[k] & (k >= {{(32-NW){1'b0}}, ptr_q});

    // lowest set bit of {req, above}: a binary tree, level l has M >> l nodes with an l-bit index
    wire [M-1:0] dv = {req, above};
    genvar l, j;
    generate
    for (l = 1; l <= LM; l = l + 1) begin : lv
        wire [(M>>l)-1:0]   v;
        wire [(M>>l)*l-1:0] ix;
        for (j = 0; j < (M >> l); j = j + 1) begin : nd
            if (l == 1) begin : b
                assign v[j]  = dv[2*j] | dv[2*j+1];
                assign ix[j] = ~dv[2*j];
            end else begin : b
                wire vl = lv[l-1].v[2*j];
                assign v[j] = vl | lv[l-1].v[2*j+1];
                assign ix[j*l +: l] = vl ? {1'b0, lv[l-1].ix[2*j*(l-1) +: l-1]}
                                         : {1'b1, lv[l-1].ix[(2*j+1)*(l-1) +: l-1]};
            end
        end
    end
    endgenerate
    wire [LM-1:0] fi    = lv[LM].ix;
    wire [NW-1:0] g     = fi[NW-1:0];                         // the grant (index mod N)
    wire          is_cq = g[NW-1];
    wire          push  = db_valid & db_ready;
    wire          unused = &{1'b0, fi[LM-1], lv[LM].v};       // found = |req = db_valid

    assign db_valid = |req;
    assign db_q     = g[QW-1:0];
    assign dba_q    = g[QW-1:0];
    assign db_addr  = is_cq ? dba_cq : dba_sq;
    assign db_data  = {{(DBW-PW){1'b0}}, is_cq ? db_head : db_tail};
    assign ann_v    = push & ~is_cq;
    assign ann_q    = g[QW-1:0];
    assign ring_v   = push & is_cq;
    assign ring_q   = g[QW-1:0];

    always @(posedge clk)
        if (!rst_n) ptr_q <= {NW{1'b0}};
        else if (push) ptr_q <= g + 1'b1;
endmodule
`default_nettype wire
