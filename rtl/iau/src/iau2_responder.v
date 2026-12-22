`default_nettype none
// Command responder of spec 3c (plan Task 11; design.md 1.2, 4.2, 5.1, 6; B-079..B-093, B-154; D-036, D-037, D-039).
// Drive face in (dq, from the tile's dq skid): a write is routed in the same cycle (CQ region of q < NQ, q's drive
// attached and equal to dq_src, 16 bytes) to cpl on cw, else dropped and counted; dq_ready falls only when cpl's input
// is full (B-083, B-154). A read goes into the request buffer RQB (iau2_fifo RQB_N x {addr, len, src, tag}), bypassed
// when it is empty; dq_ready falls only when RQB is full (B-079).
// Requests are served in arrival order, one at a time in the request register Q, decoded (iau2_win_decode, bounds of
// B-081, B-082) as Q takes them (any cycle Q is empty):
//  - SQ read of n entries from position p: entry j is built iff (p + j - read_upto) mod POS < announced - read_upto,
//    both sampled at the decode (B-084). Entries issue in read cycles in order; a built entry reads ORDER (arb_ord_r)
//    at its issue, its slot is captured in the write cycle after (A), the next read cycle reads CMD (A -> B) and the
//    write cycle after presents the command, built from cr_data in that cycle, to the dp skid (B). One entry per
//    2 cycles (B-085); entries never read stay zero. read_upto := read_upto + 1 + the largest built offset when the
//    last entry issues (ru_v, only if one was built), so the next request, decoded no earlier than the next cycle,
//    sees it. A requeue RESET (rst2) of the request's drive from its take cycle on drops that write (A-17: the reset
//    form zeroed read_upto; a RESET in the last issue's own cycle wins in qtable).
//  - page-list read: waits until A and B are empty (beats in request order, and the CMD read keeps cr_data for it),
//    then one PLR SUP op on the slot; in its S2 read cycle the slot must be in use at the requester's drive
//    (s2_inuse, ST.drive = dq_src): CMD read (validated slot only) and the beat stream in B, one beat of 8 entries per
//    cycle (B-092); else one error beat.
//  - refused request: one error beat in order through A and B (dp_err = dp_last = 1, data 0), counted.
// SRAM addresses and enables (orr_v/orr_addr, cr_v/cr_slot, plr_req/plr_slot) come from flops; dp_data is built in
// the cycle cr_data is valid (design.md 0: the command-build exception). inc_bad_req counts every refused read and
// dropped write through a pending count (a dropped write and a refused read may meet in one cycle).
module iau2_responder #(
    parameter integer NQ     = 64,
    parameter integer QPD    = 2,
    parameter integer POS    = 512,
    parameter integer SLOTS  = 16384,
    parameter integer PT_N   = 16,
    parameter integer NDRIVE = NQ / QPD,                           // derived, never set
    parameter integer SW     = (SLOTS > 1) ? $clog2(SLOTS) : 1,    // derived, never set
    parameter integer DW     = (NDRIVE > 1) ? $clog2(NDRIVE) : 1,  // derived, never set
    parameter integer QW     = (NQ > 1) ? $clog2(NQ) : 1,          // derived, never set
    parameter integer PW     = (POS > 1) ? $clog2(POS) : 1,        // derived, never set
    parameter integer PTW    = (PT_N > 1) ? $clog2(PT_N) : 1       // derived, never set
) (
    clk, rst_n, ph_rd,
    dq_valid, dq_write, dq_addr, dq_len, dq_src, dq_tag, dq_wdata, dq_ready,
    dp_valid, dp_data, dp_tag, dp_last, dp_err, dp_ready,
    cw_valid, cw_q, cw_cqe, cw_ready,
    drv_att, drv_nsid, drv_shift,
    sqr_q, sqr_ann, sqr_upto, ru_v, ru_q, ru_val, rst2_v, rst2_d,
    orr_v, orr_addr, orr_gnt, or_rdata,
    cr_v, cr_slot, cr_data,
    pt_ridx, pt_rdata,
    plr_req, plr_slot, plr_gnt, s2_inuse, s2_st, plr_s2_wr, plr_s2_free,
    inc_bad_req
);
    `include "iau2_defs.vh"
    localparam integer DQL  = IAU2_DQ_LEN_W, DQS = IAU2_DQ_SRC_W, DQT = IAU2_DQ_TAG_W, XW = IAU2_LINE_W;
    localparam integer CQW  = IAU2_CQE_BITS, C = IAU2_QCW, NSW = IAU2_NVC_NSID_W, SHW = IAU2_DCFG_LBA_SHIFT_W;
    localparam integer CMDW = IAU2_CMD_BITS, STW = IAU2_ST_BITS + DW + IAU2_STX_BITS, OAW = QW + PW;
    localparam integer RQBW = 64 + DQL + DQS + DQT;              // request buffer entry {addr, len, src, tag}
    localparam integer RQB_N = (SLOTS < 256) ? 2 : 16;          // design.md section 0 (small build 2)
    localparam integer QSH  = (QPD > 1) ? $clog2(QPD) : 0;       // queue -> drive shift (QPD a power of two)
    localparam integer SQE  = IAU2_WIN_SQ_ESZ_LOG2;              // SQ entry 64 B
    localparam integer LEL  = IAU2_WIN_LENT_LOG2;                // list entry 8 B
    localparam integer LPE  = IAU2_WIN_PAGE_LOG2 - LEL;          // log2 entries per list page (512)
    localparam integer NLW  = DQL - LEL;                         // entries of one read (up to 512 list entries)
    localparam integer EW   = LPE + 1;                           // list entry number first + i + 1 (<= 512 + 7)
    localparam integer EB   = 8 << LEL;                          // list entry bits
    localparam integer EPB  = XW / EB;                           // list entries per beat
    localparam integer PG   = IAU2_PRP_PAGE_LOG2;
    localparam integer PGW  = 64 - PG;                           // page number bits
    localparam integer DSL  = $clog2(IAU2_DSM_RANGE_BYTES);      // DSM data length = ranges << DSL
    localparam integer SGL  = $clog2(IAU2_SGL_DESC_BYTES);       // SGL segment length = entries << SGL
    localparam integer OPW  = IAU2_CMD_OP_W, FLW = IAU2_CMD_FLAGS_W;
    localparam integer FUAB = IAU2_FB_FUA, LRB = IAU2_FB_LIMITED_RETRY, LSTB = IAU2_FB_LIST;
    localparam integer BPW  = $clog2(RQB_N + 3);                 // pending bad count (at most RQB_N + 2)
    localparam [1:0]   K_SQ = 2'd0, K_LIST = 2'd1, K_ERR = 2'd2; // request kinds in Q
    localparam integer CQB  = CQW / 8, LPN = 1 << LPE;
    localparam integer EIW  = IAU2_WD_ENTRY_W, IXW = IAU2_WD_INDEX_W;
    localparam integer BDW  = NLW + 1;                           // entry + count (NLW >= EIW)
    localparam [BDW-1:0] POSV = POS[BDW-1:0], LPEV = LPN[BDW-1:0];
    localparam [IXW:0] NQV = NQ[IXW:0], SLV = SLOTS[IXW:0];      // index bounds (SLOTS up to 2^IXW)
    localparam integer NBW  = IAU2_CMD_NLB_W, NTW = IAU2_CMD_NENT_W, ODW = IAU2_DESC_OP_W, OCW = IAU2_NVC_OPC_W;
    localparam integer LMW  = NBW + IAU2_LBA_SHIFT_MAX;          // len - 1 = (nlb << s) | (2^s - 1), s <= 16
    localparam integer D10 = IAU2_NVC_CDW10_W, D11 = IAU2_NVC_CDW11_W, D12 = IAU2_NVC_CDW12_W;
    localparam [DQS:0] NDV = NDRIVE[DQS:0];
    localparam [DQL-1:0] CQLEN = CQB[DQL-1:0];
    localparam [NLW-1:0] EPBN = EPB[NLW-1:0];

    input  wire                   clk;
    input  wire                   rst_n;
    input  wire                   ph_rd;
    input  wire                   dq_valid;
    input  wire                   dq_write;
    input  wire [63:0]            dq_addr;
    input  wire [DQL-1:0]         dq_len;
    input  wire [DQS-1:0]         dq_src;
    input  wire [DQT-1:0]         dq_tag;
    input  wire [CQW-1:0]         dq_wdata;
    output wire                   dq_ready;
    output wire                   dp_valid;
    output wire [XW-1:0]          dp_data;
    output wire [DQT-1:0]         dp_tag;
    output wire                   dp_last;
    output wire                   dp_err;
    input  wire                   dp_ready;
    output wire                   cw_valid;
    output wire [QW-1:0]          cw_q;
    output wire [CQW-1:0]         cw_cqe;
    input  wire                   cw_ready;
    input  wire [NDRIVE-1:0]      drv_att;
    input  wire [NDRIVE*NSW-1:0]  drv_nsid;
    input  wire [NDRIVE*SHW-1:0]  drv_shift;
    output wire [QW-1:0]          sqr_q;
    input  wire [C-1:0]           sqr_ann;
    input  wire [C-1:0]           sqr_upto;
    output wire                   ru_v;
    output wire [QW-1:0]          ru_q;
    output wire [C-1:0]           ru_val;
    input  wire                   rst2_v;
    input  wire [DW-1:0]          rst2_d;
    output wire                   orr_v;
    output wire [OAW-1:0]         orr_addr;
    input  wire                   orr_gnt;
    input  wire [SW-1:0]          or_rdata;
    output wire                   cr_v;
    output wire [SW-1:0]          cr_slot;
    input  wire [CMDW-1:0]        cr_data;
    output wire [PTW-1:0]         pt_ridx;
    input  wire [XW-1:0]          pt_rdata;
    output wire                   plr_req;
    output wire [SW-1:0]          plr_slot;
    input  wire                   plr_gnt;
    input  wire                   s2_inuse;
    input  wire [STW-1:0]         s2_st;
    output wire                   plr_s2_wr;
    output wire                   plr_s2_free;
    output wire                   inc_bad_req;

    // log-depth x + 1 (prefix ANDs for the carries)
    function [63:0] inc64;
        input [63:0] x;
        reg   [63:0] p;
        integer s, k;
        begin
            p = x;
            for (s = 1; s < 64; s = s * 2)
                for (k = 63; k >= s; k = k - 1) p[k] = p[k] & p[k-s];
            inc64 = x ^ {p[62:0], 1'b1};
        end
    endfunction

    // ---- writes: CQ entries routed to cpl in the cycle they arrive (B-083, B-154) -------------------------------
    wire [IAU2_WD_BITS-1:0]    wwd   = iau2_win_decode(dq_addr);
    wire [IAU2_WD_INDEX_W-1:0] w_idx = wwd[IAU2_WD_INDEX_LSB +: IAU2_WD_INDEX_W];
    wire [QW-1:0]              w_q   = w_idx[QW-1:0];
    wire [QW-1:0]              w_qs  = w_q >> QSH;
    wire [DW-1:0]              w_drv = w_qs[DW-1:0];
    wire w_ok = (wwd[IAU2_WD_REGION_LSB +: IAU2_WD_REGION_W] == IAU2_WR_CQ) & ({1'b0, w_idx} < NQV) & drv_att[w_drv] &
                (dq_src == {{(DQS-DW){1'b0}}, w_drv}) & (dq_len == CQLEN);
    assign cw_valid = dq_valid & dq_write & w_ok;
    assign cw_q     = w_q;
    assign cw_cqe   = dq_wdata;
    wire   ev_w     = dq_valid & dq_write & ~w_ok;               // dropped (dq_ready = 1)

    // ---- request buffer and decode ------------------------------------------------------------------------------
    wire              rqb_full, rqb_empty;
    wire [RQBW-1:0]   rqb_head;
    wire [$clog2(RQB_N+1)-1:0] rqb_n;
    reg               q_v_q;
    wire              rd_in = dq_valid & ~dq_write;
    wire              take  = ~q_v_q & (~rqb_empty | rd_in);
    wire              rqb_push = rd_in & ~rqb_full & ~(rqb_empty & take);
    wire              rqb_pop  = take & ~rqb_empty;
    assign dq_ready = (dq_valid & dq_write) ? (~w_ok | cw_ready) : ~rqb_full;
    iau2_fifo #(.DEPTH(RQB_N), .WIDTH(RQBW)) u_rqb (
        .clk(clk), .rst_n(rst_n), .push(rqb_push), .wdata({dq_addr, dq_len, dq_src, dq_tag}), .pop(rqb_pop),
        .rdata(rqb_head), .full(rqb_full), .empty(rqb_empty), .count(rqb_n));

    wire [RQBW-1:0]  d_req = rqb_empty ? {dq_addr, dq_len, dq_src, dq_tag} : rqb_head;
    wire [63:0]      d_addr = d_req[RQBW-1 -: 64];
    wire [DQL-1:0]   d_len  = d_req[DQS+DQT +: DQL];
    wire [DQS-1:0]   d_src  = d_req[DQT +: DQS];
    wire [DQT-1:0]   d_tag  = d_req[DQT-1:0];
    wire [IAU2_WD_BITS-1:0]    rwd   = iau2_win_decode(d_addr);
    wire [1:0]                 r_rg  = rwd[IAU2_WD_REGION_LSB +: IAU2_WD_REGION_W];
    wire [IAU2_WD_INDEX_W-1:0] r_idx = rwd[IAU2_WD_INDEX_LSB +: IAU2_WD_INDEX_W];
    wire [IAU2_WD_ENTRY_W-1:0] r_ent = rwd[IAU2_WD_ENTRY_LSB +: IAU2_WD_ENTRY_W];
    wire [QW-1:0]    r_q   = r_idx[QW-1:0];
    wire [QW-1:0]    r_qs  = r_q >> QSH;
    wire [DW-1:0]    r_drv = r_qs[DW-1:0];
    wire             len_nz = |d_len;
    // SQ read (B-081): q < NQ, drive attached and = dq_src, 64-byte aligned, whole entries, pos + n <= POS
    wire [NLW-1:0]   n_sq = {{SQE-LEL{1'b0}}, d_len[DQL-1:SQE]};
    wire [BDW-1:0]   sq_end = {{(BDW-EIW){1'b0}}, r_ent} + {1'b0, n_sq};
    wire sq_ok = (r_rg == IAU2_WR_SQ) & ({1'b0, r_idx} < NQV) & drv_att[r_drv] & (d_src == {{(DQS-DW){1'b0}}, r_drv}) &
                 ~(|d_addr[SQE-1:0]) & ~(|d_len[SQE-1:0]) & len_nz & (sq_end <= POSV);
    // page-list read (B-082, static part): slot < SLOTS, 8-byte aligned, whole entries, first + n <= 512, a drive
    wire [NLW-1:0]   n_l   = d_len[DQL-1:LEL];
    wire [BDW-1:0]   l_end = {{(BDW-EIW){1'b0}}, r_ent} + {1'b0, n_l};
    wire l_ok = (r_rg == IAU2_WR_LIST) & ({1'b0, r_idx} < SLV) & ~(|d_addr[LEL-1:0]) & ~(|d_len[LEL-1:0]) & len_nz &
                (l_end <= LPEV) & ({1'b0, d_src} < NDV);
    // B-084 sample: k0 = (pos - read_upto) mod POS, ready = announced - read_upto
    assign sqr_q = r_q;
    wire [PW-1:0]    k0  = r_ent[PW-1:0] - sqr_upto[PW-1:0];
    wire [C-1:0]     rdy = sqr_ann - sqr_upto;
    wire             b0  = {{(C-PW){1'b0}}, k0} < rdy;

    // ---- Q: the request being served ----------------------------------------------------------------------------
    reg  [1:0]     q_kd_q;
    reg  [QW-1:0]  q_q_q;
    reg  [PW-1:0]  q_pos_q, q_k_q;
    reg  [NLW-1:0] q_n_q;
    reg  [C-1:0]   q_rdy_q, q_upto_q;
    reg  [PW:0]    q_endc_q;                                     // 1 + the largest built offset, current entry included
    reg            q_blt_q;
    reg            q_rs_q;                                       // rst2 hit the request's drive since its take
    reg  [DW-1:0]  q_drv_q;
    reg  [DQT-1:0] q_tag_q;
    reg  [SW-1:0]  q_slot_q;
    reg  [EW-1:0]  q_eb_q;
    wire           k_sq = q_kd_q == K_SQ, k_list = q_kd_q == K_LIST;

    // A: entry issued (slot captured in the write cycle after); B: beat at dp
    reg            a_v_q, a_cap_q, a_err_q, a_blt_q, a_last_q;
    reg  [DQT-1:0] a_tag_q;
    reg  [DW-1:0]  a_drv_q;
    reg  [SW-1:0]  a_slot_q;
    reg            b_v_q, b_err_q, b_lst_q, b_blt_q, b_last_q;
    reg  [DQT-1:0] b_tag_q;
    reg  [SHW-1:0] b_shf_q;                                      // the drive's LBA shift and NSID, looked up at A -> B
    reg  [NSW-1:0] b_nsid_q;
    reg  [SW-1:0]  b_slot_q;
    reg  [EW-1:0]  b_eb_q;
    reg  [NLW-1:0] b_n_q;
    // page-list SUP op: request, in flight, S1, S2
    reg            plr_req_q, plr_inf_q, pl_s1_q, pl_s2_q;

    // issue (read cycles): A is free or moves to B now
    wire           a_free = ~a_v_q | ~b_v_q;
    wire           try    = ph_rd & q_v_q & ~k_list & a_free;
    assign orr_v    = try & k_sq & q_blt_q;
    assign orr_addr = {q_q_q, q_pos_q};
    wire           iss    = try & (~(k_sq & q_blt_q) | orr_gnt);
    // q_n counts 8-byte entries; an SQ entry is 64 bytes, its count the bits above SQE - LEL
    wire           last   = ~k_sq | (q_n_q[NLW-1:SQE-LEL] == {{(NLW-SQE+LEL-1){1'b0}}, 1'b1});
    wire [PW-1:0]  k1     = q_k_q + 1'b1;
    wire [PW:0]    e2     = {1'b0, k1} + 1'b1;
    wire           b1     = {{(C-PW){1'b0}}, k1} < q_rdy_q;      // the next entry is built
    assign ru_v   = iss & k_sq & last & (|q_endc_q) & ~q_rs_q;
    assign ru_q   = q_q_q;
    assign ru_val = q_upto_q + {{(C-PW-1){1'b0}}, q_endc_q};
    // the PLR op is requested with A and B empty: at the decode (design.md 6: SA in the cycle after it), else later
    wire           ab_e   = take & ~a_v_q & ~b_v_q;              // A and B empty at a decode
    wire           l_now  = ab_e & l_ok;
    wire           l_go   = q_v_q & k_list & ~plr_req_q & ~plr_inf_q & ~a_v_q & ~b_v_q;
    // S2 of the page-list op: in use at the requester's drive
    wire           l_ok2  = s2_inuse & (s2_st[IAU2_ST_BITS +: DW] == q_drv_q);
    wire           mv     = ph_rd & a_v_q & ~b_v_q;              // A -> B (CMD read of a built entry)
    assign cr_v     = (mv & a_blt_q) | (pl_s2_q & l_ok2);
    assign cr_slot  = a_slot_q;
    assign plr_req  = plr_req_q;
    assign plr_slot = a_slot_q;
    assign plr_s2_wr   = 1'b0;
    assign plr_s2_free = 1'b0;

    always @(posedge clk) begin
        if (!rst_n) begin
            q_v_q <= 1'b0;
            plr_req_q <= 1'b0;
            plr_inf_q <= 1'b0;
            pl_s1_q <= 1'b0;
            pl_s2_q <= 1'b0;
        end else begin
            if (take) q_v_q <= 1'b1;
            else if ((iss & last) | pl_s2_q) q_v_q <= 1'b0;
            if (l_now | l_go) plr_req_q <= 1'b1;
            else if (plr_gnt) plr_req_q <= 1'b0;
            if (plr_req_q & plr_gnt) plr_inf_q <= 1'b1;
            else if (pl_s2_q) plr_inf_q <= 1'b0;
            pl_s1_q <= plr_req_q & plr_gnt;
            pl_s2_q <= pl_s1_q;
        end
        if (take) begin
            q_kd_q   <= sq_ok ? K_SQ : l_ok ? K_LIST : K_ERR;
            q_q_q    <= r_q;
            q_pos_q  <= r_ent[PW-1:0];
            q_n_q    <= n_l;
            q_k_q    <= k0;
            q_rdy_q  <= rdy;
            q_upto_q <= sqr_upto;
            q_endc_q <= b0 ? {1'b0, k0} + 1'b1 : {(PW+1){1'b0}};
            q_blt_q  <= b0;
            q_drv_q  <= d_src[DW-1:0];                            // = drive(q) for an SQ read (B-081)
            q_rs_q   <= rst2_v & (rst2_d == d_src[DW-1:0]);       // A-17: the take cycle counts
            q_tag_q  <= d_tag;
            q_slot_q <= r_idx[SW-1:0];
            q_eb_q   <= {{(EW-IAU2_WD_ENTRY_W){1'b0}}, r_ent} + 1'b1;
        end else if (iss) begin
            q_n_q   <= {q_n_q[NLW-1:SQE-LEL] - 1'b1, q_n_q[SQE-LEL-1:0]};
            q_pos_q <= q_pos_q + 1'b1;
            q_k_q   <= k1;
            q_blt_q <= b1;
            if (b1 & (e2 > q_endc_q)) q_endc_q <= e2;
        end
        if (~take & rst2_v & (rst2_d == q_drv_q)) q_rs_q <= 1'b1;
    end

    // ---- A and B --------------------------------------------------------------------------------------------------
    wire acc      = b_v_q & dp_ready;
    wire lst_last = b_n_q <= EPBN;
    always @(posedge clk) begin
        if (!rst_n) begin
            a_v_q   <= 1'b0;
            a_cap_q <= 1'b0;
            b_v_q   <= 1'b0;
        end else begin
            if (iss) a_v_q <= 1'b1;
            else if (mv) a_v_q <= 1'b0;
            a_cap_q <= iss & k_sq & q_blt_q;
            if (mv | pl_s2_q) b_v_q <= 1'b1;
            else if (acc & (~b_lst_q | lst_last)) b_v_q <= 1'b0;
        end
        if (iss) begin
            a_err_q  <= ~k_sq;
            a_blt_q  <= k_sq & q_blt_q;
            a_last_q <= last;
            a_tag_q  <= q_tag_q;
            a_drv_q  <= q_drv_q;
        end
        if (a_cap_q) a_slot_q <= or_rdata;                       // the write cycle after the ORDER read
        else if (ab_e) a_slot_q <= r_idx[SW-1:0];                // A is empty: it holds the page-list slot
        else if (l_go) a_slot_q <= q_slot_q;
        if (mv) begin
            b_err_q  <= a_err_q;
            b_lst_q  <= 1'b0;
            b_blt_q  <= a_blt_q;
            b_last_q <= a_last_q;
            b_tag_q  <= a_tag_q;
            b_shf_q  <= drv_shift[a_drv_q*SHW +: SHW];
            b_nsid_q <= drv_nsid[a_drv_q*NSW +: NSW];
            b_slot_q <= a_slot_q;
        end else if (pl_s2_q) begin
            b_err_q  <= ~l_ok2;
            b_lst_q  <= l_ok2;
            b_blt_q  <= 1'b0;
            b_last_q <= 1'b1;
            b_tag_q  <= q_tag_q;
            b_eb_q   <= q_eb_q;
            b_n_q    <= q_n_q;
        end else if (acc & b_lst_q) begin
            b_eb_q <= b_eb_q + EPB[EW-1:0];
            b_n_q  <= b_n_q - EPB[NLW-1:0];
        end
    end

    // ---- dp: the beat of B ------------------------------------------------------------------------------------------
    wire [OPW-1:0]  c_op   = cr_data[IAU2_CMD_OP_LSB +: OPW];
    wire [ODW-1:0]  c_op8  = {{(ODW-OPW){1'b0}}, c_op};
    wire [FLW-1:0]  c_fl   = cr_data[IAU2_CMD_FLAGS_LSB +: FLW];
    wire [63:0]     c_slba = cr_data[IAU2_CMD_SLBA_LSB +: IAU2_CMD_SLBA_W];
    wire [63:0]     c_buf  = cr_data[IAU2_CMD_BUF_LSB +: IAU2_CMD_BUF_W];
    wire [NBW-1:0]  c_nlb  = cr_data[IAU2_CMD_NLB_LSB +: NBW];
    wire [NTW-1:0]  c_nent = cr_data[IAU2_CMD_NENT_LSB +: NTW];
    wire            is_f   = c_op8 == IAU2_OP_FLUSH;
    wire            is_d   = c_op8 == IAU2_OP_DSM;
    wire            no_dp  = (c_op8 == IAU2_OP_WRITE_ZEROES) | (c_op8 == IAU2_OP_VERIFY);
    wire            is_pt  = c_op8 == IAU2_OP_PASSTHRU;
    reg  [OCW-1:0]  opc;
    always @* begin
        case (c_op8)
            IAU2_OP_READ:         opc = IAU2_NVM_OPC_READ;
            IAU2_OP_WRITE:        opc = IAU2_NVM_OPC_WRITE;
            IAU2_OP_WRITE_ZEROES: opc = IAU2_NVM_OPC_WRITE_ZEROES;
            IAU2_OP_COMPARE:      opc = IAU2_NVM_OPC_COMPARE;
            IAU2_OP_VERIFY:       opc = IAU2_NVM_OPC_VERIFY;
            IAU2_OP_DSM:          opc = IAU2_NVM_OPC_DSM;
            default:              opc = IAU2_NVM_OPC_FLUSH;      // FLUSH (no other op reaches CMD)
        endcase
    end
    // PRP (B-090): len - 1 = (nlb << s) | (2^s - 1); pages - 1 = (buf % 4096 + len - 1) >> 12, from A's high part and
    // the carry out of the page offset
    wire [SHW-1:0]  shf    = is_d ? DSL[SHW-1:0] : b_shf_q;
    wire [LMW-1:0]  lm1    = ({{(LMW-NBW){1'b0}}, c_nlb} << shf) | ~({LMW{1'b1}} << shf);
    wire [PG:0]     lo_sum = {1'b0, c_buf[PG-1:0]} + {1'b0, lm1[PG-1:0]};
    wire            hi0    = ~(|lm1[LMW-1:PG]);
    wire            hi1    = lm1[LMW-1:PG] == {{(LMW-1-PG){1'b0}}, 1'b1};
    wire            pg1    = hi0 & ~lo_sum[PG];
    wire            pg2    = (hi0 & lo_sum[PG]) | (hi1 & ~lo_sum[PG]);
    wire [63:0]     bp1    = inc64({{PG{1'b0}}, c_buf[63:PG]});
    wire [63:0]     nxt_pg = {bp1[PGW-1:0], {PG{1'b0}}};              // (buf | 4095) + 1
    wire [63:0]     l_addr = IAU2_WIN_LIST + ({{(64-SW){1'b0}}, b_slot_q} << IAU2_WIN_PAGE_LOG2);
    wire [NTW:0]    nent1  = {1'b0, c_nent} + 1'b1;
    reg  [XW-1:0]   cmd;
    always @* begin
        cmd = {XW{1'b0}};
        cmd[IAU2_NVC_OPC_LSB +: IAU2_NVC_OPC_W]   = opc;
        cmd[IAU2_NVC_CID_LSB +: IAU2_NVC_CID_W]   = {{(IAU2_NVC_CID_W-SW){1'b0}}, b_slot_q};
        cmd[IAU2_NVC_NSID_LSB +: IAU2_NVC_NSID_W] = b_nsid_q;
        if (!is_f) begin
            if (is_d) begin                                                       // D-036
                cmd[IAU2_NVC_CDW10_LSB +: D10] = {{(D10-NBW){1'b0}}, c_nlb};
                cmd[IAU2_NVC_CDW11_LSB +: D11] = c_slba[D11-1:0] & (IAU2_DSMA_IDR | IAU2_DSMA_IDW | IAU2_DSMA_AD);
            end else begin
                cmd[IAU2_NVC_CDW10_LSB +: D10] = c_slba[D10-1:0];
                cmd[IAU2_NVC_CDW11_LSB +: D11] = c_slba[D10 +: D11];
                cmd[IAU2_NVC_CDW12_LSB +: D12] = {{(D12-NBW){1'b0}}, c_nlb} | ({D12{c_fl[FUAB]}} & IAU2_IOF_FUA) |
                                                 ({D12{c_fl[LRB]}} & IAU2_IOF_LR);
            end
            if (!no_dp) begin
                cmd[IAU2_NVC_PRP1_LSB +: IAU2_NVC_PRP1_W] = c_buf;
                if (c_fl[LSTB] & ~is_d) begin                                     // D-036 SGL Last Segment
                    cmd[IAU2_NVC_PSDT_LSB +: IAU2_NVC_PSDT_W]         = IAU2_PSDT_SGL_MPTR_CONTIG;
                    cmd[IAU2_NVC_SGL_LEN_LSB +: IAU2_NVC_SGL_LEN_W]   = {{(IAU2_NVC_SGL_LEN_W-NTW-1-SGL){1'b0}},
                                                                         nent1, {SGL{1'b0}}};
                    cmd[IAU2_NVC_SGL_TYPE_LSB +: IAU2_NVC_SGL_TYPE_W] = IAU2_SGLT_LAST_SEGMENT;
                end else
                    cmd[IAU2_NVC_PRP2_LSB +: IAU2_NVC_PRP2_W] = pg1 ? 64'd0 : pg2 ? nxt_pg : l_addr;
            end
        end
    end
    // pass-through: the stored command with cid = slot (B-091)
    assign pt_ridx = c_slba[PTW-1:0];
    wire [XW-1:0] ptc = (pt_rdata & ~({{(XW-IAU2_NVC_CID_W){1'b0}}, {IAU2_NVC_CID_W{1'b1}}} << IAU2_NVC_CID_LSB)) |
                        ({{(XW-SW){1'b0}}, b_slot_q} << IAU2_NVC_CID_LSB);
    // page list (B-092): entry = (page(buf) + first + i + 1) << 12, the add split at EW bits (one shared increment)
    wire [PGW-1:0]  bpg  = c_buf[63:PG];
    wire [63:0]     hi1v = inc64({{(64-PGW+EW){1'b0}}, bpg[PGW-1:EW]});
    wire [XW-1:0]   lst;
    genvar g;
    generate for (g = 0; g < EPB; g = g + 1) begin : g_le
        localparam [EW-1:0]  GE = g;
        localparam [NLW-1:0] GN = g;
        wire [EW:0] ls = {1'b0, bpg[EW-1:0]} + {1'b0, b_eb_q + GE};
        assign lst[g*EB +: EB] = {EB{b_n_q > GN}} & {(ls[EW] ? hi1v[PGW-EW-1:0] : bpg[PGW-1:EW]), ls[EW-1:0],
                                                      {PG{1'b0}}};
    end endgenerate
    assign dp_valid = b_v_q;
    assign dp_tag   = b_tag_q;
    assign dp_err   = b_err_q;
    assign dp_last  = b_lst_q ? lst_last : b_last_q;
    assign dp_data  = b_lst_q ? lst : b_blt_q ? (is_pt ? ptc : cmd) : {XW{1'b0}};

    // ---- bad_drive_req: refused reads and dropped writes, registered, then one pulse per cycle ---------------------
    wire          ev_r = (take & ~sq_ok & ~l_ok) | (pl_s2_q & ~l_ok2);
    reg           ev_w_q, ev_r_q, inc_q;
    reg  [BPW-1:0] bp_q;
    wire [BPW-1:0] bp_t = bp_q + {{(BPW-1){1'b0}}, ev_w_q} + {{(BPW-1){1'b0}}, ev_r_q};
    always @(posedge clk)
        if (!rst_n) begin
            ev_w_q <= 1'b0;
            ev_r_q <= 1'b0;
            bp_q   <= {BPW{1'b0}};
            inc_q  <= 1'b0;
        end else begin
            ev_w_q <= ev_w;
            ev_r_q <= ev_r;
            inc_q  <= |bp_t;
            bp_q   <= bp_t - {{(BPW-1){1'b0}}, |bp_t};
        end
    assign inc_bad_req = inc_q;

    wire unused = &{1'b0, s2_st, hi1v[63:PGW-EW], bp1[63:PGW], rqb_n, wwd[IAU2_WD_ENTRY_LSB +: IAU2_WD_ENTRY_W],
                    w_qs, r_qs};
endmodule
`default_nettype wire
