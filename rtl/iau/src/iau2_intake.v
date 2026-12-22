`default_nettype none
// Intake of spec 3a steps 5-6 and the intake part of 3e control (plan Task 10; design.md 1.2, 3, 4.2, 5, 6;
// B-022..B-050, B-156; D-034..D-039, D-042; A-03, A-05, A-07, A-13, A-15, A-21).
// One descriptor at a time in the input register I; ds_ready needs I empty, so a line's next half waits for every
// effect of the one before (B-050). The job of I:
//  - op 0: answered at once (B-022).
//  - IO op: the BAD checks at once and in parallel (Invalid Opcode, Invalid NS or Format, Invalid Field; B-023..B-027);
//    a pass-through first reads the 1 or 2 lines holding its command (ptr/ptp; a read error is Invalid Field, B-046);
//    then, in a read cycle with the allocation register A empty: BUSY Namespace Not Ready, BUSY 0 (queue room, slot,
//    PT buffer), else into A (B-028, B-029). A allocates in a write cycle with al_ready: CMD, RET, ST (al_slot =
//    slot_next, POOL and noticed from slots in that cycle), the take, the ORDER write and appended++ at the same edge
//    (B-031, B-032). One check per 2 cycles, each seeing the allocation before it (B-034).
//  - rejection: presented on rj from I's registers until rj_ready (B-030, B-050).
//  - control (0x80-0x87): taken only when the control path is free (ce_ready, no entry pending, CANCEL empty for an
//    ABORT), else ds_defer (B-036). RETRY / GIVEUP: one INT op (B-037..B-039); ABORT: abort_hold, then per position
//    an ORDER read and an INT peek, keep (ORDER write) or cancel (CANCEL push), then appended := new tail (B-040);
//    DRIVE_DOWN, RETRY_ALL / GIVEUP_ALL, DETACH, SHUTDOWN (B-041..B-044). The entry is presented on ce until
//    ce_ready. A DRIVE_DOWN entry's n is 1 iff the drive was attached here (A-21: ctl does not read attached again).
// fetched[c] counts the lines whose half 1 was answered (one cycle after); a DETACH zeroes it (B-033, B-043). drop_req
// injects a DETACH ahead of descriptors (B-045). The requeue FIFO is served beside the descriptor path; a SLOT entry
// takes a read cycle the check does not use (alternating when both want one) for its pick (B-048). The read cycle
// that decides an append owns pick_d and the ORDER write of the write cycle after it. INT keeps one op in flight, so
// there is never a younger op to squash (B-156); a compaction peek that finds CANCEL's output busy peeks again.
module iau2_intake #(
    parameter integer SLOTS  = 16384,
    parameter integer NQ     = 64,
    parameter integer QPD    = 2,
    parameter integer CORES  = 16,
    parameter integer POS    = 512,
    parameter integer PT_N   = 16,
    parameter integer NDRIVE = NQ / QPD,                           // derived, never set
    parameter integer SW     = (SLOTS > 1) ? $clog2(SLOTS) : 1,    // derived, never set
    parameter integer CW     = (CORES > 1) ? $clog2(CORES) : 1,    // derived, never set
    parameter integer DW     = (NDRIVE > 1) ? $clog2(NDRIVE) : 1,  // derived, never set
    parameter integer QW     = (NQ > 1) ? $clog2(NQ) : 1,          // derived, never set
    parameter integer PW     = (POS > 1) ? $clog2(POS) : 1,        // derived, never set
    parameter integer PTW    = (PT_N > 1) ? $clog2(PT_N) : 1       // derived, never set
) (
    clk, rst_n, ph_rd, tick,
    ds_valid, ds_core, ds_line, ds_half, ds_desc, ds_ready, ds_defer, ctl_open,
    core_act, drop_req, det_taken_v, det_taken_core, fetched,
    drv_att, drv_up, drv_gate, drv_fresh, drv_maxb, drv_shift,
    pick_d, pick_ok, pick_q, pick_pos, app_v, app_q,
    cmp_d, cmp_ann, cmp_app, cmpset_v, cmpset_q, cmpset_val, abort_hold,
    dn_v, dn_d, rst2_v, rst2_d, rst2_set, upq_v, upq_d, shut_v, shut,
    slot_ok, slot_next, slot_noticed, guar_ok, pool_ok, take_v, take_core, take_pool,
    al_v, al_slot, al_cmd, al_ret, al_st, al_ready,
    ow_v, ow_addr, ow_slot, ori_v, ori_addr, ori_gnt, or_rdata,
    int_req, int_slot, int_gnt, s2_v, s2_cl, s2_slot, s2_inuse, s2_ret, s2_st, int_s2_wr, int_s2_st, int_s2_free,
    rj_valid, rj_core, rj_rec, rj_ready,
    ce_valid, ce_data, ce_ready,
    cn_valid, cn_slot, cn_ready, cn_empty,
    rq_valid, rq_data, rq_ready,
    ptr_valid, ptr_line, ptr_idx, ptr_ready, ptp_valid, ptp_idx, ptp_data, ptp_err,
    pt_ridx, pt_rdata, free_v, free_slot,
    inc_busy, inc_bad, inc_stale
);
    `include "iau2_defs.vh"
    localparam integer LW   = IAU2_LINE_ADDR_W, XW = IAU2_LINE_W, DB = IAU2_DESC_BITS, LNW = IAU2_EXC_LINE_W;
    localparam integer C    = IAU2_QCW, UPW = IAU2_DATT_UP_W, GTW = IAU2_DATT_GATE_W;
    localparam integer SHW  = IAU2_DCFG_LBA_SHIFT_W, MBW = IAU2_DMAXB_MAX_BLOCKS_W, NTW = IAU2_STX_NOTICED_W;
    localparam integer TKW  = IAU2_ST_TICK_W, CMDW = IAU2_CMD_BITS, RETW = IAU2_RET_BITS + CW;
    localparam integer STX  = IAU2_ST_BITS + DW, STW = STX + IAU2_STX_BITS;   // state word: byte, drive, STX
    localparam integer CEW  = IAU2_CE_BITS + CW, RQW = IAU2_RQ_BITS + DW + SW;
    localparam integer OAW  = QW + PW, RB = 2 * IAU2_REC_BITS, EB = IAU2_REC_BITS;
    localparam integer QL   = (QPD > 1) ? $clog2(QPD) : 1;   // queue index inside its drive
    localparam integer LL   = 29;                            // low part of the pass-through line increment
    localparam integer APP_N = 4;                            // requeue FIFO (design.md section 0)
    localparam [UPW-1:0] UP1 = 1;
    localparam integer   KL = QPD - 1;
    localparam [QL-1:0]  KLAST = KL[QL-1:0];                    // last queue index of a drive
    localparam [3:0] J_NEW = 4'd0, J_PT = 4'd1, J_CHK = 4'd2, J_INT = 4'd3, J_HOLD = 4'd4, J_LOAD = 4'd5,
                     J_RUN = 4'd6, J_SET = 4'd7, J_END = 4'd8, J_REJ = 4'd9, J_CE = 4'd10;

    input  wire                   clk;
    input  wire                   rst_n;
    input  wire                   ph_rd;
    input  wire [TKW-1:0]         tick;
    input  wire                   ds_valid;
    input  wire [CW-1:0]          ds_core;
    input  wire [LNW-1:0]         ds_line;
    input  wire                   ds_half;
    input  wire [DB-1:0]          ds_desc;
    output wire                   ds_ready;
    output wire                   ds_defer;
    output wire                   ctl_open;
    input  wire [CORES-1:0]       core_act;
    input  wire [CORES-1:0]       drop_req;
    output wire                   det_taken_v;
    output wire [CW-1:0]          det_taken_core;
    output wire [CORES*LNW-1:0]   fetched;
    input  wire [NDRIVE-1:0]      drv_att;
    input  wire [NDRIVE*UPW-1:0]  drv_up;
    input  wire [NDRIVE*GTW-1:0]  drv_gate;
    input  wire [NDRIVE*C-1:0]    drv_fresh;
    input  wire [NDRIVE*MBW-1:0]  drv_maxb;
    input  wire [NDRIVE*SHW-1:0]  drv_shift;
    output wire [DW-1:0]          pick_d;
    input  wire                   pick_ok;
    input  wire [QW-1:0]          pick_q;
    input  wire [PW-1:0]          pick_pos;
    output wire                   app_v;
    output wire [QW-1:0]          app_q;
    output wire [DW-1:0]          cmp_d;
    input  wire [QPD*C-1:0]       cmp_ann;
    input  wire [QPD*C-1:0]       cmp_app;
    output wire                   cmpset_v;
    output wire [QW-1:0]          cmpset_q;
    output wire [C-1:0]           cmpset_val;
    output wire [NDRIVE-1:0]      abort_hold;
    output wire                   dn_v;
    output wire [DW-1:0]          dn_d;
    output wire                   rst2_v;
    output wire [DW-1:0]          rst2_d;
    output wire [C-1:0]           rst2_set;
    output wire                   upq_v;
    output wire [DW-1:0]          upq_d;
    output wire                   shut_v;
    output wire                   shut;
    input  wire                   slot_ok;
    input  wire [SW-1:0]          slot_next;
    input  wire [NTW-1:0]         slot_noticed;
    input  wire [CORES-1:0]       guar_ok;
    input  wire                   pool_ok;
    output wire                   take_v;
    output wire [CW-1:0]          take_core;
    output wire                   take_pool;
    output wire                   al_v;
    output wire [SW-1:0]          al_slot;
    output wire [CMDW-1:0]        al_cmd;
    output wire [RETW-1:0]        al_ret;
    output wire [STW-1:0]         al_st;
    input  wire                   al_ready;
    output wire                   ow_v;
    output wire [OAW-1:0]         ow_addr;
    output wire [SW-1:0]          ow_slot;
    output wire                   ori_v;
    output wire [OAW-1:0]         ori_addr;
    input  wire                   ori_gnt;
    input  wire [SW-1:0]          or_rdata;
    output wire                   int_req;
    output wire [SW-1:0]          int_slot;
    input  wire                   int_gnt;
    input  wire                   s2_v;
    input  wire [2:0]             s2_cl;
    input  wire [SW-1:0]          s2_slot;
    input  wire                   s2_inuse;
    input  wire [RETW-1:0]        s2_ret;
    input  wire [STW-1:0]         s2_st;
    output wire                   int_s2_wr;
    output wire [STW-1:0]         int_s2_st;
    output wire                   int_s2_free;
    output wire                   rj_valid;
    output wire [CW-1:0]          rj_core;
    output wire [RB-1:0]          rj_rec;
    input  wire                   rj_ready;
    output wire                   ce_valid;
    output wire [CEW-1:0]         ce_data;
    input  wire                   ce_ready;
    output wire                   cn_valid;
    output wire [SW-1:0]          cn_slot;
    input  wire                   cn_ready;
    input  wire                   cn_empty;
    input  wire                   rq_valid;
    input  wire [RQW-1:0]         rq_data;
    output wire                   rq_ready;
    output wire                   ptr_valid;
    output wire [LW-1:0]          ptr_line;
    output wire                   ptr_idx;
    input  wire                   ptr_ready;
    input  wire                   ptp_valid;
    input  wire                   ptp_idx;
    input  wire [XW-1:0]          ptp_data;
    input  wire                   ptp_err;
    input  wire [PTW-1:0]         pt_ridx;
    output wire [XW-1:0]          pt_rdata;
    input  wire                   free_v;
    input  wire [SW-1:0]          free_slot;
    output wire                   inc_busy;
    output wire                   inc_bad;
    output wire                   inc_stale;

    generate
    if ((1 << $clog2(QPD)) != QPD || NDRIVE * QPD != NQ || (1 << PW) != POS || NDRIVE > (1 << IAU2_DESC_DRIVE_W) ||
        SW > IAU2_CE_N_W || PT_N < 1 || LL >= LW) begin : g_err
        iau2_intake_error_params u_err ();  // elaboration fails on purpose: QPD, POS powers of two, field widths
    end
    endgenerate

    genvar g;

    // index of the lowest set bit of v (0 when none)
    function [CW-1:0] low_c;
        input [CORES-1:0] v;
        integer k;
        begin
            low_c = {CW{1'b0}};
            for (k = CORES - 1; k >= 0; k = k - 1) if (v[k]) low_c = k[CW-1:0];
        end
    endfunction
    // x + 1 with log-depth prefix ANDs for the carries (a + maps as a ripple, and ABC turns a late select into its
    // carry-in; T7, T9): callers select between x and inc64(x) with the late signal last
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
    function [PTW-1:0] low_p;
        input [PT_N-1:0] v;
        integer k;
        begin
            low_p = {PTW{1'b0}};
            for (k = PT_N - 1; k >= 0; k = k - 1) if (v[k]) low_p = k[PTW-1:0];
        end
    endfunction

    // ---- I: the descriptor being served ------------------------------------------------------------------------
    reg              i_v_q;
    reg  [3:0]       js_q;
    reg  [CW-1:0]    i_c_q;
    reg  [LNW-1:0]   i_l_q;
    reg              i_h_q;
    reg  [DB-1:0]    i_d_q;
    wire [IAU2_DESC_OP_W-1:0]    op   = i_d_q[IAU2_DESC_OP_LSB +: IAU2_DESC_OP_W];
    wire [IAU2_DESC_FLAGS_W-1:0] fl   = i_d_q[IAU2_DESC_FLAGS_LSB +: IAU2_DESC_FLAGS_W];
    wire [IAU2_DESC_DRIVE_W-1:0] dr7  = i_d_q[IAU2_DESC_DRIVE_LSB +: IAU2_DESC_DRIVE_W];
    wire [IAU2_DESC_COUNT_W-1:0] cnt  = i_d_q[IAU2_DESC_COUNT_LSB +: IAU2_DESC_COUNT_W];
    wire [IAU2_DESC_CB_IDX_W-1:0] cbi  = i_d_q[IAU2_DESC_CB_IDX_LSB +: IAU2_DESC_CB_IDX_W];
    wire [IAU2_DESC_NENT_W-1:0] nent = i_d_q[IAU2_DESC_NENT_LSB +: IAU2_DESC_NENT_W];
    wire [63:0]      lba  = i_d_q[IAU2_DESC_LBA_LSB +: IAU2_DESC_LBA_W];
    wire [63:0]      bufa = i_d_q[IAU2_DESC_BUF_LSB +: IAU2_DESC_BUF_W];
    wire [63:0]      cba  = i_d_q[IAU2_DESC_CB_ARG_LSB +: IAU2_DESC_CB_ARG_W];
    wire             dv   = {{(32-IAU2_DESC_DRIVE_W){1'b0}}, dr7} < NDRIVE;           // drive >= NDRIVE is never attached
    wire [DW-1:0]    di   = (NDRIVE > 1) ? dr7[DW-1:0] : {DW{1'b0}};
    wire [UPW-1:0]   up_i = drv_up[di*UPW +: UPW];
    wire             att_i = dv & drv_att[di];
    wire [MBW-1:0]   maxb_i = drv_maxb[di*MBW +: MBW];
    wire [SHW-1:0]   sh_i = drv_shift[di*SHW +: SHW];

    wire is_ctl = (op >= IAU2_OP_RETRY) & (op <= IAU2_OP_SHUTDOWN);
    wire is_io  = (op != IAU2_OP_NONE) & (op <= IAU2_OP_PASSTHRU);
    wire bad_op = (op != IAU2_OP_NONE) & ~is_io & ~is_ctl;                        // B-024
    wire is_pt  = op == IAU2_OP_PASSTHRU;
    wire dmov   = (op == IAU2_OP_READ) | (op == IAU2_OP_WRITE) | (op == IAU2_OP_COMPARE);
    // count << shift > 2^XFER  <=>  (count >> (XFER - shift)) != 0 for a zero-based count (shift 9..16 by ATTACH validation)
    wire [SHW-1:0] xs = IAU2_XFER_MAX_LOG2[SHW-1:0] - sh_i;
    wire big    = (cnt >> xs) != {IAU2_DESC_COUNT_W{1'b0}};
    wire bad_maxb = {1'b0, cnt} >= maxb_i;                                       // B-026: count over the drive's maximum
    wire bad_2mib = ((fl & IAU2_F_LIST) == 8'd0) & big;                           // B-026: over 2 MiB without LIST
    wire bad_cnt = dmov & (bad_maxb | bad_2mib);                                  // B-026
    wire bad_dsm = (op == IAU2_OP_DSM) & ({{(32-IAU2_DESC_COUNT_W){1'b0}}, cnt} >= IAU2_DSM_RANGES_MAX);              // B-027
    wire bad_al  = is_pt & (bufa[2:0] != 3'd0);
    wire bad_io  = is_io & (~att_i | bad_cnt | bad_dsm | bad_al);                  // B-025..B-027
    wire [IAU2_REC_STATUS_W-1:0] st_bad = bad_op ? IAU2_STATUS_INVALID_OPCODE :
                         ~att_i ? IAU2_STATUS_INVALID_NAMESPACE_OR_FORMAT : IAU2_STATUS_INVALID_FIELD;
    reg  shut_q;
    wire nnr    = (up_i != UP1) | shut_q;                                         // B-028
    reg  [PT_N-1:0] ptv_q;
    wire pt_full = &ptv_q;
    wire busy0  = ~pick_ok | ~(slot_ok & (guar_ok[i_c_q] | pool_ok)) | (is_pt & pt_full);   // B-029, B-049
    wire slot_big = lba[63:SW] != {(64-SW){1'b0}};
    wire unused_i = &{1'b0, fl[7:IAU2_CMD_FLAGS_W], i_d_q[IAU2_DESC_DRIVE_LSB + IAU2_DESC_DRIVE_W],
                      s2_ret[IAU2_RET_CB_IDX_LSB +: IAU2_RET_CB_IDX_W]};

    // ---- A: the allocation register (B-031, B-032) -------------------------------------------------------------
    reg              a_v_q, a_pt_q;
    reg  [CW-1:0]    a_c_q;
    reg  [DW-1:0]    a_d_q;
    reg  [QW-1:0]    a_q_q;
    reg  [PW-1:0]    a_pos_q;
    reg  [PTW-1:0]   a_pti_q;
    reg  [CMDW-1:0]  a_cmd_q;
    reg  [IAU2_RET_BITS-1:0] a_rt_q;
    wire             a_fire = a_v_q & al_ready;
    reg  [CMDW-1:0]  cmd_w;                              // command memory word (design.md 1.3)
    wire [PTW-1:0]   pt_fi = low_p(~ptv_q);

    always @* begin
        cmd_w = {CMDW{1'b0}};
        cmd_w[IAU2_CMD_OP_LSB +: IAU2_CMD_OP_W]       = op[IAU2_CMD_OP_W-1:0];
        cmd_w[IAU2_CMD_FLAGS_LSB +: IAU2_CMD_FLAGS_W] = fl[IAU2_CMD_FLAGS_W-1:0];
        cmd_w[IAU2_CMD_SLBA_LSB +: IAU2_CMD_SLBA_W]   = is_pt ? {{(64-PTW){1'b0}}, pt_fi} : lba;   // PT: entry index
        cmd_w[IAU2_CMD_BUF_LSB +: IAU2_CMD_BUF_W]     = bufa;
        cmd_w[IAU2_CMD_NLB_LSB +: IAU2_CMD_NLB_W]     = cnt;
        cmd_w[IAU2_CMD_NENT_LSB +: IAU2_CMD_NENT_W]   = nent;
    end

    // ---- read-cycle owner: the check, the RETRY / GIVEUP decision (S2) or a requeue SLOT -------------------------
    wire s2_int  = s2_v & (s2_cl == IAU2_CL_INT);
    wire rg_s2   = s2_int & i_v_q & (js_q == J_INT);                     // RETRY / GIVEUP decision cycle
    wire cm_s2   = s2_int & i_v_q & (js_q == J_RUN);                     // compaction peek decision cycle
    wire cm_busy = i_v_q & (js_q >= J_HOLD) & (js_q <= J_END);
    // an IO is checked in J_NEW already when its first cycle is a read cycle (rate, B-034). A requeue SLOT owns every
    // other read cycle while it waits (rq_own_q, decided in the write cycle before), so pick_d selects from flops
    reg  rq_turn_q, rq_own_q;
    wire rq_slot;                                                        // a requeue SLOT wants a read cycle
    wire chk_try = i_v_q & ~a_v_q & ((js_q == J_CHK) | ((js_q == J_NEW) & is_io & ~is_pt));
    wire chk_go  = ph_rd & chk_try & ~rq_own_q & ~((js_q == J_NEW) & bad_io);
    wire rq_go   = ph_rd & rq_own_q & rq_slot & ~a_v_q & ~rg_s2;
    wire [DW-1:0] s2_drv = (NDRIVE > 1) ? s2_st[IAU2_ST_BITS +: DW] : {DW{1'b0}};
    wire [DW-1:0] rq_d;
    assign pick_d = rg_s2 ? s2_drv : rq_own_q ? rq_d : di;
    wire v_adm   = chk_go & ~nnr & ~busy0;

    // ---- RETRY / GIVEUP at S2 (B-037..B-039) ------------------------------------------------------------------
    wire [CW-1:0]  s2_core = s2_ret[IAU2_RET_BITS +: CW];
    wire [NTW-1:0] s2_ntc  = s2_st[STX + IAU2_STX_NOTICED_LSB +: NTW];
    wire s2_cb  = s2_st[IAU2_ST_CB_LSB], s2_out = s2_st[IAU2_ST_OUT_LSB];
    wire is_rt  = op == IAU2_OP_RETRY;
    wire g_ok   = s2_inuse & (s2_core == i_c_q) & s2_st[IAU2_ST_NOTICE_LSB] & s2_st[STX + IAU2_STX_PEND_LSB];
    wire r_nnr  = is_rt & ~s2_cb & ((drv_up[s2_drv*UPW +: UPW] != UP1) | shut_q);
    wire r_b0   = is_rt & ~s2_cb & ~r_nnr & ~s2_out & ~pick_ok;
    wire r_acc  = g_ok & ~r_nnr & ~r_b0;
    wire r_app  = rg_s2 & r_acc & is_rt & ~s2_cb & ~s2_out;
    assign int_s2_wr   = rg_s2 & r_acc;                                  // pend := 0 (decision taken)
    assign int_s2_st   = s2_st & ~({{(STW-1){1'b0}}, 1'b1} << (STX + IAU2_STX_PEND_LSB));
    assign int_s2_free = 1'b0;

    // ---- ABORT compaction (B-040): ORDER reads ahead into pf, one INT peek at a time ---------------------------
    reg              ori_v_q, cap_q, pop_q, kp_q, cnc_q;
    reg  [OAW-1:0]   ori_a_q;
    reg  [C-1:0]     rd_q, dec_q, jw_q, ncan_q;
    reg  [QL-1:0]    k_q;
    reg  [QPD*C-1:0] annv_q, appv_q;
    reg              cn_v_q;
    reg  [SW-1:0]    cn_s_q;
    wire [C-1:0]     end_k = appv_q[k_q*C +: C];
    wire [QL-1:0]    k1    = k_q + 1'b1;
    wire [31:0]      q32   = {{(32-DW){1'b0}}, di} * QPD + {{(32-QL){1'b0}}, k_q};
    wire [QW-1:0]    q_k   = q32[QW-1:0];
    wire             unused_q = &{1'b0, q32[31:QW]};
    wire [SW-1:0]    pf_h;
    wire             pf_empty, pf_full;
    wire [1:0]       pf_n;
    wire [63:0]      rd_p1 = inc64({{(64-C){1'b0}}, rd_q});
    wire [63:0]      dec_p1 = inc64({{(64-C){1'b0}}, dec_q});
    wire [63:0]      jw_p1 = inc64({{(64-C){1'b0}}, jw_q});
    wire [63:0]      nc_p1 = inc64({{(64-C){1'b0}}, ncan_q});
    wire             unused_p1 = &{1'b0, rd_p1[63:C], dec_p1[63:C], jw_p1[63:C], nc_p1[63:C]};
    wire cm_m   = s2_inuse & (s2_core == i_c_q) & (s2_ret[IAU2_RET_CB_ARG_LSB +: IAU2_RET_CB_ARG_W] == cba);
    wire cm_rt  = cm_m & cn_v_q;                       // CANCEL output still busy: peek this position again
    wire cm_cn  = cm_s2 & cm_m & ~cn_v_q;
    wire cm_kp  = cm_s2 & ~cm_m;
    wire cm_pop = cm_s2 & ~cm_rt;
    wire rd_want = i_v_q & (js_q == J_RUN) & ~ori_v_q & ~cap_q & (rd_q != end_k) & ({1'b0, pf_n} + {2'b00, cap_q} < 3'd2);
    iau2_fifo #(.DEPTH(2), .WIDTH(SW)) u_pf (
        .clk(clk), .rst_n(rst_n), .push(cap_q), .wdata(or_rdata), .pop(cm_pop), .rdata(pf_h),
        .full(pf_full), .empty(pf_empty), .count(pf_n));
    wire unused_pf = pf_full;
    assign ori_v    = ori_v_q;
    assign ori_addr = ori_a_q;
    assign cmp_d    = di;
    reg  [NDRIVE-1:0] ahv_q;                             // abort_hold, one-hot, a flop per drive
    assign abort_hold = ahv_q;
    assign cn_valid = cn_v_q;
    assign cn_slot  = cn_s_q;

    // ---- INT client: one op in flight ----------------------------------------------------------------------------
    reg  int_req_q, infl_q;
    wire go_int  = i_v_q & (js_q == J_NEW) & ~a_v_q & ((op == IAU2_OP_RETRY) | (op == IAU2_OP_GIVEUP)) & ~slot_big;
    wire want_cm = i_v_q & (js_q == J_RUN) & (cm_s2 ? (cm_rt | (pf_n == 2'd2)) : ~pf_empty);
    assign int_req  = int_req_q;
    assign int_slot = (js_q == J_RUN) ? pf_h : lba[SW-1:0];

    // ---- pass-through command read (B-046) ---------------------------------------------------------------------
    reg              ptr_v_q, ptr_ix_q, pt_err_q;
    reg  [1:0]       pt_got_q;
    reg  [XW-1:0]    asm_q;
    // the second line bufa[63:6] + 1 in two registered steps from I's flops, loaded every cycle (no select merges
    // into the carries): the low LL bits with their carry, then the high part; valid 2 cycles after I is loaded,
    // before the second request can go out (go_pt, the first request, then the second)
    reg  [LL:0]      pll_q;
    reg  [LW-LL-1:0] plh_q;
    wire [63:0]      pl_p1 = inc64({{(64-LL){1'b0}}, bufa[6 +: LL]});
    wire [63:0]      ph_p1 = inc64({{(64-LW+LL){1'b0}}, bufa[6+LL +: LW-LL]});
    wire             unused_pl = &{1'b0, pl_p1[63:LL+1], ph_p1[63:LW-LL]};
    wire             pt2 = bufa[5:3] != 3'd0;            // the command spans two lines
    wire             go_pt = i_v_q & (js_q == J_NEW) & is_pt & ~bad_io & ~a_v_q;
    wire             pt_done = i_v_q & (js_q == J_PT) & ~ptr_v_q & (pt_got_q == {pt2, 1'b1});
    assign ptr_valid = ptr_v_q;
    assign ptr_line  = ptr_ix_q ? {plh_q, pll_q[LL-1:0]} : bufa[63:6];
    assign ptr_idx   = ptr_ix_q;

    // ---- control path, injection, accept --------------------------------------------------------------------------
    reg              inj_v_q;
    reg  [CW-1:0]    inj_c_q;
    wire [7:0]       ds_op  = ds_desc[IAU2_DESC_OP_LSB +: IAU2_DESC_OP_W];
    wire             ds_ctl = ds_valid & (ds_op >= IAU2_OP_RETRY) & (ds_op <= IAU2_OP_SHUTDOWN);
    wire             ce_busy = inj_v_q | (i_v_q & (js_q == J_CE));
    wire             ctl_free = ce_ready & ~ce_busy;
    wire             ctl_ok  = ctl_free & ((ds_op != IAU2_OP_ABORT) | cn_empty);
    reg  [CORES-1:0] dreq_q;                             // drops to inject, registered (the core taken now masked)
    reg  [CW-1:0]    injc_q;
    wire             inj_blk = (|dreq_q) & ctl_free;     // a drop waits for the control path, then goes first
    wire             inj_now = inj_blk & ~i_v_q & ~a_v_q;
    wire             acc_ok  = ~i_v_q & ~inj_blk;
    assign ds_ready = acc_ok & ~(ds_ctl & ~ctl_ok);
    assign ds_defer = acc_ok & ds_ctl & ~ctl_ok;
    assign ctl_open = ctl_free & cn_empty;
    wire   take     = ds_valid & ds_ready;
    assign det_taken_v    = (take & (ds_op == IAU2_OP_DETACH)) | inj_now;
    assign det_taken_core = inj_now ? injc_q : ds_core;
    wire [CORES-1:0] tkn;
    generate
    for (g = 0; g < CORES; g = g + 1) begin : g_tk
        localparam [CW-1:0] CI = g;
        assign tkn[g] = det_taken_v & (det_taken_core == CI);
    end
    endgenerate
    wire [CORES-1:0] dreq_n = drop_req & core_act & ~tkn;
    wire [CW-1:0]    injc_n = low_c(dreq_n);

    wire j_new  = i_v_q & (js_q == J_NEW);
    wire j_nctl = j_new & is_ctl & ~a_v_q;               // a control job starts with A empty
    wire dd_one = j_nctl & (op == IAU2_OP_DRIVE_DOWN) & att_i;
    wire dd_all = j_nctl & (op == IAU2_OP_SHUTDOWN);

    // ---- downs_i (B-041, B-044): DRIVE_DOWN of an attached drive, SHUTDOWN of every attached drive --------------
    wire [NDRIVE*8-1:0] downs;
    generate
    for (g = 0; g < NDRIVE; g = g + 1) begin : g_dn
        localparam [DW-1:0] DI = g;
        reg [7:0] c_q;
        always @(posedge clk)
            if (!rst_n) c_q <= 8'd0;
            else if ((dd_one & (di == DI)) | (dd_all & drv_att[g])) c_q <= c_q + 1'b1;
        assign downs[g*8 +: 8] = c_q;
    end
    endgenerate

    // ---- requeue FIFO and server (B-048) ------------------------------------------------------------------------
    wire [RQW-1:0] rq_h;
    wire           rq_full, rq_empty;
    wire [2:0]     rq_n;
    wire [1:0]     rk  = rq_h[IAU2_RQ_KIND_LSB +: IAU2_RQ_KIND_W];
    assign         rq_d  = (NDRIVE > 1) ? rq_h[IAU2_RQ_BITS +: DW] : {DW{1'b0}};
    wire [SW-1:0]  rq_sl = rq_h[IAU2_RQ_BITS + DW +: SW];
    wire           rgen_ok = rq_h[IAU2_RQ_GEN_LSB +: IAU2_RQ_GEN_W] == downs[rq_d*8 +: 8];
    wire           rrun = drv_gate[rq_d*GTW +: GTW] == IAU2_GATE_RUN;
    wire           rq_hv = ~rq_empty;
    wire           rq_drop = rq_hv & (~rgen_ok | ((rk == IAU2_RQK_SLOT) & ~rrun) |
                                      ((rk != IAU2_RQK_SLOT) & (rk != IAU2_RQK_RESET) & (rk != IAU2_RQK_UP)));
    wire           rq_rst = rq_hv & rgen_ok & (rk == IAU2_RQK_RESET);
    wire           rq_up  = rq_hv & rgen_ok & (rk == IAU2_RQK_UP);
    assign         rq_slot = rq_hv & rgen_ok & (rk == IAU2_RQK_SLOT) & rrun & ~cm_busy;
    wire           rq_app  = rq_go & pick_ok;
    wire           rq_pop  = rq_drop | rq_rst | rq_up | rq_app;
    iau2_fifo #(.DEPTH(APP_N), .WIDTH(RQW)) u_rq (
        .clk(clk), .rst_n(rst_n), .push(rq_valid & ~rq_full), .wdata(rq_data), .pop(rq_pop), .rdata(rq_h),
        .full(rq_full), .empty(rq_empty), .count(rq_n));
    wire unused_rq = &{1'b0, rq_n};
    assign rq_ready = ~rq_full;

    // ---- job outcomes -------------------------------------------------------------------------------------------
    wire v_emp  = j_new & (op == IAU2_OP_NONE);
    wire v_st0  = j_nctl & ((op == IAU2_OP_RETRY) | (op == IAU2_OP_GIVEUP)) & slot_big;
    wire v_rej  = i_v_q & (js_q == J_REJ) & rj_ready;
    wire v_ce   = i_v_q & (js_q == J_CE) & ce_ready;
    wire v_st2  = rg_s2 & ~g_ok;
    wire vac    = v_emp | v_st0 | v_adm | v_rej | v_ce | v_st2;
    wire ab_live = att_i & (up_i == UP1);
    wire [NDRIVE-1:0] ah_set;
    generate
    for (g = 0; g < NDRIVE; g = g + 1) begin : g_ah
        localparam [DW-1:0] DI = g;
        assign ah_set[g] = di == DI;
    end
    endgenerate

    reg  [3:0]  js_d;
    reg         rk_d, rsv_d;
    reg  [15:0] rs_d;
    always @* begin
        js_d  = js_q;
        rk_d  = 1'b0;                                    // rejection kind: 1 BUSY, 0 BAD
        rs_d  = st_bad;
        rsv_d = 1'b0;                                    // exc.slot = the RETRY slot (else none)
        case (js_q)
            J_NEW:
                if (bad_op | bad_io) js_d = J_REJ;
                else if (is_io & is_pt) js_d = a_v_q ? J_NEW : J_PT;
                else if (is_io) begin
                    js_d = ~chk_go ? J_CHK : (nnr | busy0) ? J_REJ : J_NEW;
                    rk_d = 1'b1;
                    rs_d = nnr ? IAU2_STATUS_NAMESPACE_NOT_READY : 16'd0;
                end
                else if (is_ctl & ~a_v_q)
                    js_d = ((op == IAU2_OP_RETRY) | (op == IAU2_OP_GIVEUP)) ? J_INT :
                           ((op == IAU2_OP_ABORT) & ab_live) ? J_HOLD : J_CE;
            J_PT:   if (pt_done) begin
                        js_d = pt_err_q ? J_REJ : J_CHK;
                        rs_d = IAU2_STATUS_INVALID_FIELD;
                    end
            J_CHK:  begin
                        js_d = (chk_go & (nnr | busy0)) ? J_REJ : J_CHK;
                        rk_d = 1'b1;
                        rs_d = nnr ? IAU2_STATUS_NAMESPACE_NOT_READY : 16'd0;
                    end
            J_INT:  begin
                        if (rg_s2 & g_ok) js_d = (r_nnr | r_b0) ? J_REJ : J_CE;
                        rk_d  = 1'b1;
                        rsv_d = 1'b1;
                        rs_d  = r_nnr ? IAU2_STATUS_NAMESPACE_NOT_READY : 16'd0;
                    end
            J_HOLD: js_d = J_LOAD;
            J_LOAD: js_d = J_RUN;
            J_RUN:  if ((dec_q == end_k) & ~pop_q) js_d = J_SET;
            J_SET:  js_d = (k_q == KLAST) ? J_END : J_RUN;
            J_END:  if (~cn_v_q) js_d = J_CE;
            J_REJ:  ;
            J_CE:   ;
            default: js_d = J_NEW;
        endcase
    end

    reg         rk_q, rsv_q, inc_v_q, ib_q, id_q, is_q, ow_v_q, ow_app_q;
    reg  [IAU2_REC_STATUS_W-1:0] rs_q;
    reg  [IAU2_CE_N_W-1:0] n_q;
    reg  [NTW-1:0] ep_q;
    reg  [CW-1:0]  inc_c_q;
    reg  [OAW-1:0] ow_a_q;
    reg  [SW-1:0]  ow_s_q;
    reg         cs_v_q, dn_v_q, sv_q, r2_v_q, uq_v_q;
    reg  [QW-1:0]  cs_q_q;
    reg  [C-1:0]   cs_val_q, r2_set_q;
    reg  [DW-1:0]  dn_d_q, r2_d_q, uq_d_q;

    always @(posedge clk) begin
        if (!rst_n) begin
            i_v_q     <= 1'b0;
            js_q      <= J_NEW;
            a_v_q     <= 1'b0;
            int_req_q <= 1'b0;
            infl_q    <= 1'b0;
            ori_v_q   <= 1'b0;
            cap_q     <= 1'b0;
            ahv_q     <= {NDRIVE{1'b0}};
            cn_v_q    <= 1'b0;
            ptr_v_q   <= 1'b0;
            inj_v_q   <= 1'b0;
            dreq_q    <= {CORES{1'b0}};
            shut_q    <= 1'b0;
            rq_turn_q <= 1'b0;
            rq_own_q  <= 1'b0;
            begin inc_v_q <= 1'b0; ib_q <= 1'b0; id_q <= 1'b0; is_q <= 1'b0; ow_v_q <= 1'b0; cs_v_q <= 1'b0;
                  dn_v_q <= 1'b0; sv_q <= 1'b0; r2_v_q <= 1'b0; uq_v_q <= 1'b0; end
        end else begin
            i_v_q     <= take | (i_v_q & ~vac);
            js_q      <= take ? J_NEW : js_d;
            a_v_q     <= v_adm | (a_v_q & ~al_ready);
            int_req_q <= int_req_q ? ~int_gnt : (go_int | (want_cm & (~infl_q | s2_int)));
            infl_q    <= int_gnt | (infl_q & ~s2_int);
            ori_v_q   <= ori_v_q ? ~ori_gnt : rd_want;
            cap_q     <= ori_v_q & ori_gnt;
            ahv_q     <= (ahv_q & {NDRIVE{~(i_v_q & (js_q == J_END) & ~cn_v_q)}}) |
                         ({NDRIVE{j_nctl & (op == IAU2_OP_ABORT) & ab_live}} & ah_set);
            cn_v_q    <= cm_cn | (cn_v_q & ~cn_ready);
            ptr_v_q   <= go_pt | (ptr_v_q & ~(ptr_ready & (ptr_ix_q | ~pt2)));
            inj_v_q   <= inj_now | (inj_v_q & ~ce_ready);
            dreq_q    <= dreq_n;
            shut_q    <= shut_q | dd_all;
            rq_own_q  <= ~ph_rd & rq_slot & rq_turn_q;
            rq_turn_q <= (ph_rd & rq_slot) ? ~rq_own_q : rq_turn_q;
            inc_v_q   <= vac & i_h_q & (op != IAU2_OP_DETACH);
            ib_q      <= v_rej & rk_q;
            id_q      <= v_rej & ~rk_q;
            is_q      <= v_st0 | v_st2;
            ow_v_q    <= cm_kp | r_app | rq_app;
            cs_v_q    <= i_v_q & (js_q == J_SET);
            dn_v_q    <= dd_one;
            sv_q      <= dd_all;
            r2_v_q    <= rq_rst;
            uq_v_q    <= rq_up;
        end
        if (take) begin
            i_c_q <= ds_core;
            i_l_q <= ds_line;
            i_h_q <= ds_half;
            i_d_q <= ds_desc;
        end
        if (js_q != J_REJ) begin
            rk_q  <= rk_d;
            rs_q  <= rs_d;
            rsv_q <= rsv_d;
        end
        if (j_new) n_q <= ((op == IAU2_OP_DRIVE_RETRY_ALL) | (op == IAU2_OP_DRIVE_GIVEUP_ALL)) ?
                          ((dv & (drv_gate[di*GTW +: GTW] == IAU2_GATE_FRESH)) ? drv_fresh[di*C +: C] : IAU2_NONE_SET) :
                          (op == IAU2_OP_ABORT) ? {IAU2_CE_N_W{1'b0}} :
                          (op == IAU2_OP_DRIVE_DOWN) ? ({{(IAU2_CE_N_W-1){1'b0}}, att_i} << IAU2_CE_N_DD_ATT_LSB) :   // A-21: ctl's attached
                          lba[0 +: IAU2_CE_N_W];
        if (js_q == J_END) n_q <= ncan_q;
        ep_q <= j_new ? {NTW{1'b0}} : rg_s2 ? s2_ntc : ep_q;
        inc_c_q <= i_c_q;
        injc_q <= injc_n;
        if (inj_now) inj_c_q <= injc_q;
        // A data loaded while A is empty; a_v_q decides whether it is an allocation
        if (!a_v_q) begin
            a_c_q   <= i_c_q;
            a_d_q   <= di;
            a_q_q   <= pick_q;
            a_pos_q <= pick_pos;
            a_pt_q  <= is_pt;
            a_pti_q <= pt_fi;
            a_rt_q  <= {cbi, cba};
            a_cmd_q <= cmd_w;
        end
        // ORDER writes of the write cycle after a read-cycle decision (re-append, requeue SLOT, compaction keep)
        ow_app_q <= ~cm_kp;
        ow_a_q   <= cm_kp ? {q_k, jw_q[PW-1:0]} : {pick_q, pick_pos};
        ow_s_q   <= (cm_kp | r_app) ? s2_slot : rq_sl;
        // compaction registers
        rd_q   <= cap_q ? rd_p1[C-1:0] : rd_q;      // each counter moves the cycle after its event (from a flop)
        dec_q  <= pop_q ? dec_p1[C-1:0] : dec_q;
        jw_q   <= kp_q ? jw_p1[C-1:0] : jw_q;
        ncan_q <= cnc_q ? nc_p1[C-1:0] : ncan_q;
        pop_q  <= cm_pop;
        kp_q   <= cm_kp;
        cnc_q  <= cm_cn;
        if (rd_want) ori_a_q <= {q_k, rd_q[PW-1:0]};
        if (cm_cn) cn_s_q <= s2_slot;
        if (i_v_q & (js_q == J_LOAD)) begin
            annv_q <= cmp_ann;
            appv_q <= cmp_app;
            k_q    <= {QL{1'b0}};
            rd_q   <= cmp_ann[0 +: C];
            dec_q  <= cmp_ann[0 +: C];
            jw_q   <= cmp_ann[0 +: C];
            ncan_q <= {C{1'b0}};
        end
        if (i_v_q & (js_q == J_SET)) begin
            cs_q_q   <= q_k;
            cs_val_q <= jw_q;
            if (k_q != KLAST) begin
                k_q   <= k_q + 1'b1;
                rd_q  <= annv_q[k1*C +: C];
                dec_q <= annv_q[k1*C +: C];
                jw_q  <= annv_q[k1*C +: C];
            end
        end
        // pass-through reads and assembly: word w of the command is word (w + o) mod 8 of line (w + o) / 8
        pll_q <= pl_p1[LL:0];
        plh_q <= pll_q[LL] ? ph_p1[LW-LL-1:0] : bufa[6+LL +: LW-LL];
        if (go_pt) begin
            ptr_ix_q <= 1'b0;
            pt_got_q <= 2'b00;
            pt_err_q <= 1'b0;
        end else begin
            if (ptr_v_q & ptr_ready & ~ptr_ix_q & pt2) ptr_ix_q <= 1'b1;
            if (ptp_valid) begin
                pt_got_q <= pt_got_q | {ptp_idx, ~ptp_idx};
                pt_err_q <= pt_err_q | ptp_err;
            end
        end
        dn_d_q   <= di;
        r2_d_q   <= rq_d;
        r2_set_q <= rq_h[IAU2_RQ_SET_LSB +: IAU2_RQ_SET_W];
        uq_d_q   <= rq_d;
    end
    generate
    for (g = 0; g < 8; g = g + 1) begin : g_asm
        localparam [3:0] GW = g;
        wire [3:0] s = GW + {1'b0, bufa[5:3]};
        always @(posedge clk)
            if (ptp_valid & (ptp_idx == s[3])) asm_q[g*64 +: 64] <= ptp_data[s[2:0]*64 +: 64];
    end
    endgenerate

    // ---- outputs of A, ORDER, events ------------------------------------------------------------------------------
    assign al_v      = a_v_q;
    assign al_slot   = slot_next;
    assign al_cmd    = a_cmd_q;
    assign al_ret    = {a_c_q, a_rt_q};
    reg [STW-1:0] st_w;
    always @* begin
        st_w = {STW{1'b0}};
        st_w[IAU2_ST_TICK_LSB +: TKW] = tick;
        st_w[IAU2_ST_POOL_LSB]        = ~guar_ok[a_c_q];
        st_w[IAU2_ST_BITS +: DW]      = a_d_q;
        st_w[STX + IAU2_STX_NOTICED_LSB +: NTW] = slot_noticed;
    end
    assign al_st     = st_w;
    assign take_v    = a_fire;
    assign take_core = a_c_q;
    assign take_pool = ~guar_ok[a_c_q];
    assign ow_v      = a_fire | ow_v_q;
    assign ow_addr   = a_v_q ? {a_q_q, a_pos_q} : ow_a_q;
    assign ow_slot   = a_v_q ? slot_next : ow_s_q;
    assign app_v     = a_fire | (ow_v_q & ow_app_q);
    assign app_q     = a_v_q ? a_q_q : ow_a_q[OAW-1:PW];
    assign cmpset_v  = cs_v_q;
    assign cmpset_q  = cs_q_q;
    assign cmpset_val = cs_val_q;
    assign dn_v      = dn_v_q;
    assign dn_d      = dn_d_q;
    assign shut_v    = sv_q;
    assign shut      = shut_q;
    assign rst2_v    = r2_v_q;
    assign rst2_d    = r2_d_q;
    assign rst2_set  = r2_set_q;
    assign upq_v     = uq_v_q;
    assign upq_d     = uq_d_q;
    assign inc_busy  = ib_q;
    assign inc_bad   = id_q;
    assign inc_stale = is_q;

    // ---- rejection record (B-030) and control entry, both from I's registers ------------------------------------
    reg [RB-1:0]  rj_w;
    reg [CEW-1:0] ce_j;
    always @* begin
        rj_w = {RB{1'b0}};
        rj_w[IAU2_REC_CB_ARG_LSB +: IAU2_REC_CB_ARG_W] = cba;
        rj_w[IAU2_REC_STATUS_LSB +: IAU2_REC_STATUS_W] = rs_q;
        rj_w[IAU2_REC_CB_IDX_LSB +: IAU2_REC_CB_IDX_W] = cbi;
        rj_w[IAU2_REC_FLAGS_LSB +: IAU2_REC_FLAGS_W]   = IAU2_RF_VALID | IAU2_RF_EXC;
        rj_w[EB + IAU2_EXC_SLOT_LSB +: IAU2_EXC_SLOT_W] = rsv_q ? lba[0 +: IAU2_EXC_SLOT_W] : IAU2_EXC_SLOT_NONE;
        rj_w[EB + IAU2_EXC_KIND_LSB +: IAU2_EXC_KIND_W] = rk_q ? IAU2_X_BUSY : IAU2_X_BAD_DESC;
        rj_w[EB + IAU2_EXC_DRIVE_LSB +: IAU2_EXC_DRIVE_W] = {{(IAU2_EXC_DRIVE_W-IAU2_DESC_DRIVE_W){1'b0}}, dr7};
        rj_w[EB + IAU2_EXC_HALF_LSB +: IAU2_EXC_HALF_W] = {{(IAU2_EXC_HALF_W-1){1'b0}}, rk_q & i_h_q};
        rj_w[EB + IAU2_EXC_LINE_LSB +: IAU2_EXC_LINE_W] = i_l_q & {LNW{rk_q}};
        ce_j = {CEW{1'b0}};
        ce_j[IAU2_CE_OP_LSB +: IAU2_CE_OP_W]         = inj_v_q ? IAU2_OP_DETACH[2:0] : op[2:0];
        ce_j[IAU2_CE_BITS +: CW]                     = inj_v_q ? inj_c_q : i_c_q;
        if (!inj_v_q) begin
            ce_j[IAU2_CE_DRIVE_LSB +: IAU2_CE_DRIVE_W]   = dr7;
            ce_j[IAU2_CE_CB_IDX_LSB +: IAU2_CE_CB_IDX_W] = cbi;
            ce_j[IAU2_CE_ARG_LSB +: IAU2_CE_ARG_W]       = bufa;
            ce_j[IAU2_CE_N_LSB +: IAU2_CE_N_W]           = n_q;
            ce_j[IAU2_CE_STATUS_LSB +: IAU2_CE_STATUS_W] = cnt;
            ce_j[IAU2_CE_EP_LSB +: IAU2_CE_EP_W]         = ep_q;
        end
    end
    assign rj_valid = i_v_q & (js_q == J_REJ);
    assign rj_core  = i_c_q;
    assign rj_rec   = rj_w;
    assign ce_valid = inj_v_q | (i_v_q & (js_q == J_CE));
    assign ce_data  = ce_j;

    // ---- fetched (B-033): +1 one cycle after a half 1 is answered; DETACH zeroes it -----------------------------
    generate
    for (g = 0; g < CORES; g = g + 1) begin : g_fet
        localparam [CW-1:0] CI = g;
        reg  [LNW-1:0] f_q;
        wire [63:0]    f_p1 = inc64({{(64-LNW){1'b0}}, f_q});
        wire           unused_f = &{1'b0, f_p1[63:LNW]};
        always @(posedge clk)
            if (!rst_n | tkn[g]) f_q <= {LNW{1'b0}};
            else f_q <= (inc_v_q & (inc_c_q == CI)) ? f_p1[LNW-1:0] : f_q;
        assign fetched[g*LNW +: LNW] = f_q;
    end
    endgenerate

    // ---- PT buffer (B-046, B-047): entry := command at the allocation, released when its slot is freed ----------
    wire pt_we = a_fire & a_pt_q;
    generate
    for (g = 0; g < PT_N; g = g + 1) begin : g_pt
        localparam [PTW-1:0] PI = g;
        reg [SW-1:0] s_q;
        always @(posedge clk) begin
            if (!rst_n) ptv_q[g] <= 1'b0;
            else if (pt_we & (a_pti_q == PI)) ptv_q[g] <= 1'b1;
            else if (free_v & (s_q == free_slot)) ptv_q[g] <= 1'b0;
            if (pt_we & (a_pti_q == PI)) s_q <= slot_next;
        end
    end
    endgenerate
    iau2_rf #(.DEPTH(PT_N), .WIDTH(XW), .NR(1)) u_pt (
        .clk(clk), .we(pt_we), .waddr(a_pti_q), .wdata(asm_q), .raddr(pt_ridx), .rdata(pt_rdata));
endmodule
`default_nettype wire
