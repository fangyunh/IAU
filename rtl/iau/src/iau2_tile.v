`default_nettype none
// IAU2 tile top (plan Task 16; spec 3f; design.md 1.1, 1.2, 8): the blocks of spec 3a-3e wired by the port names of
// design.md 1.2, one clock, the reset registered once (rst_q_n: syn/iau2.sdc takes *rst_q* as an ideal network).
// Faces (design.md 8): an iau2_skid on every valid/ready channel (rg and dq in; mr, mw, dp and db out), so every face
// output and every face ready is a flop and no combinational path runs from an input port to an output port; rgr
// (out) and mrr (in) have no ready and pass one register each. Counters: the blocks' pulses into regs' cnt_inc;
// quarantined is the gauge q_inc (ctl) / q_dec (a free of a CB slot without NOTICE); cores_dropped and bad_cfg are
// counted inside regs. The PLR field of s2_stn is 0 (the responder writes no state, T11 carry c).
// det_done (T13 carry b, design.md 11 T16): ctl's rw_busy[c] is recw's rw_busy[c] or mwh[c] != 0, where mwh[c] is
// set to 2 while recw holds a line of core c and counts face writes down (cleared when the mw skid is empty): a write
// that entered the 2-entry skid by the last cycle of recw's rw_busy[c] has left after 2 more face writes, so
// det_done goes out only after core c's last record write has left the tile.
module iau2_tile #(
    parameter integer SLOTS      = 16384,
    parameter integer NQ         = 64,
    parameter integer QPD        = 2,
    parameter integer CORES      = 16,
    parameter integer POS        = 512,
    parameter integer GUAR       = 256,
    parameter integer DESC_LINES = 256,
    parameter integer REC_LINES  = 4096,
    parameter integer FETCH_TILE = 16,
    parameter integer FETCH_CORE = 4,
    parameter integer PT_N       = 16
) (
    clk, rst_n,
    rg_valid, rg_write, rg_addr, rg_be, rg_wdata, rg_ready, rg_rvalid, rg_rdata,
    mr_valid, mr_line, mr_tag, mr_ready, mrr_valid, mrr_tag, mrr_data, mrr_err,
    mw_valid, mw_line, mw_data, mw_be, mw_ready,
    dq_valid, dq_write, dq_addr, dq_len, dq_src, dq_tag, dq_wdata, dq_ready,
    dp_valid, dp_data, dp_tag, dp_last, dp_err, dp_ready,
    db_valid, db_addr, db_data, db_ready
);
    `include "iau2_defs.vh"
    // derived from the primary parameters, never set (run_lint.sh / run_syn.sh pass the primaries only)
    localparam integer NDRIVE = NQ / QPD;
    localparam integer MW_DEPTH = IAU2_SKID_N;                  // the depth of iau2_skid (output entry + skid entry)
    localparam integer MHW = $clog2(MW_DEPTH + 1);
    localparam [MHW-1:0] MW_DEPTH_W = MW_DEPTH[MHW-1:0];
    localparam integer SW  = (SLOTS > 1) ? $clog2(SLOTS) : 1;
    localparam integer CW  = (CORES > 1) ? $clog2(CORES) : 1;
    localparam integer DW  = (NDRIVE > 1) ? $clog2(NDRIVE) : 1;
    localparam integer QW  = (NQ > 1) ? $clog2(NQ) : 1;
    localparam integer PW  = (POS > 1) ? $clog2(POS) : 1;
    localparam integer PTW = (PT_N > 1) ? $clog2(PT_N) : 1;
    localparam integer RGW  = 64, RBW = RGW / 8;                // register word and its byte enables (design.md 1.1)
    localparam integer RAW  = IAU2_REG_ADDR_W, LW = IAU2_LINE_ADDR_W, TW = IAU2_MTAG_W, XW = IAU2_LINE_W;
    localparam integer BEW  = XW / 8, AW = IAU2_ADDR_W, DBW = IAU2_DB_DATA_W, CQW = IAU2_CQE_BITS;
    localparam integer DQL  = IAU2_DQ_LEN_W, DQS = IAU2_DQ_SRC_W, DQT = IAU2_DQ_TAG_W;
    localparam integer DB   = IAU2_DESC_BITS, LNW = IAU2_LNW, C = IAU2_QCW, RB = 2 * IAU2_REC_BITS;
    localparam integer CMDW = IAU2_CMD_BITS, RETW = IAU2_RET_BITS + CW, STW = IAU2_ST_BITS + DW + IAU2_STX_BITS;
    localparam integer CEW  = IAU2_CE_BITS + CW, RQW = IAU2_RQ_BITS + DW + SW, OAW = QW + PW;
    localparam integer NTW  = IAU2_STX_NOTICED_W, TKW = IAU2_ST_TICK_W, UPW = IAU2_DATT_UP_W, GTW = IAU2_DATT_GATE_W;
    localparam integer NSW  = IAU2_NVC_NSID_W, SHW = IAU2_DCFG_LBA_SHIFT_W, MBW = IAU2_DMAXB_MAX_BLOCKS_W;
    localparam integer QNW  = IAU2_DCFG_QUEUES_W, CLW = 3;      // CLW: SUP client code width (IAU2_CL_*, design.md 1.2)

    input  wire             clk;
    input  wire             rst_n;
    // core face: register access
    input  wire             rg_valid;
    input  wire             rg_write;
    input  wire [RAW-1:0]   rg_addr;
    input  wire [RBW-1:0]   rg_be;
    input  wire [RGW-1:0]   rg_wdata;
    output wire             rg_ready;
    output wire             rg_rvalid;
    output wire [RGW-1:0]   rg_rdata;
    // memory face: line reads
    output wire             mr_valid;
    output wire [LW-1:0]    mr_line;
    output wire [TW-1:0]    mr_tag;
    input  wire             mr_ready;
    input  wire             mrr_valid;
    input  wire [TW-1:0]    mrr_tag;
    input  wire [XW-1:0]    mrr_data;
    input  wire             mrr_err;
    // memory face: record line writes
    output wire             mw_valid;
    output wire [LW-1:0]    mw_line;
    output wire [XW-1:0]    mw_data;
    output wire [BEW-1:0]   mw_be;
    input  wire             mw_ready;
    // drive face in: SQ and page-list reads, CQ writes
    input  wire             dq_valid;
    input  wire             dq_write;
    input  wire [AW-1:0]    dq_addr;
    input  wire [DQL-1:0]   dq_len;
    input  wire [DQS-1:0]   dq_src;
    input  wire [DQT-1:0]   dq_tag;
    input  wire [CQW-1:0]   dq_wdata;
    output wire             dq_ready;
    // drive face out: read data beats, doorbell writes
    output wire             dp_valid;
    output wire [XW-1:0]    dp_data;
    output wire [DQT-1:0]   dp_tag;
    output wire             dp_last;
    output wire             dp_err;
    input  wire             dp_ready;
    output wire             db_valid;
    output wire [AW-1:0]    db_addr;
    output wire [DBW-1:0]   db_data;
    input  wire             db_ready;

    // ---- reset, registered once (design.md 8) -----------------------------------------------------------------------
    reg rst_q_n;
    always @(posedge clk) rst_q_n <= rst_n;

    // input faces take no beat while the tile is in reset (the skid drops what it takes then; design.md 8, B-142):
    // the ready is the skid's flop gated by the reset flop, one AND at the port
    wire rg_rdy_s, dq_rdy_s;
    assign rg_ready = rg_rdy_s & rst_q_n;
    assign dq_ready = dq_rdy_s & rst_q_n;

    // ---- internal channels (names of design.md 1.2) -----------------------------------------------------------------
    // faces, block side
    wire                   rgi_valid, rgi_ready, rgi_write, rgr_valid;
    wire [RAW-1:0]         rgi_addr;
    wire [RBW-1:0]         rgi_be;
    wire [RGW-1:0]         rgi_wdata, rgr_data;
    wire                   f_mr_valid, f_mr_ready;
    wire [LW-1:0]          f_mr_line;
    wire [TW-1:0]          f_mr_tag;
    wire                   rw_mw_valid, rw_mw_ready;
    wire [LW-1:0]          rw_mw_line;
    wire [XW-1:0]          rw_mw_data;
    wire [BEW-1:0]         rw_mw_be;
    wire                   dqi_valid, dqi_ready, dqi_write;
    wire [AW-1:0]          dqi_addr;
    wire [DQL-1:0]         dqi_len;
    wire [DQS-1:0]         dqi_src;
    wire [DQT-1:0]         dqi_tag;
    wire [CQW-1:0]         dqi_wdata;
    wire                   rs_dp_valid, rs_dp_ready, rs_dp_last, rs_dp_err;
    wire [XW-1:0]          rs_dp_data;
    wire [DQT-1:0]         rs_dp_tag;
    wire                   d_db_valid, d_db_ready;
    wire [AW-1:0]          d_db_addr;
    wire [DBW-1:0]         d_db_data;
    // regs
    wire [CORES-1:0]       core_act, drop_req;
    wire [CORES*LW-1:0]    core_desc_line, core_rec_line;
    wire                   reg_evt_v, db_evt_v, att_v, qst_v, qst_create, q_dec;
    wire [CW-1:0]          reg_evt_core, db_evt_core;
    wire [RGW-1:0]         db_evt_cnt;
    wire [NDRIVE*NSW-1:0]  drv_nsid;
    wire [NDRIVE*SHW-1:0]  drv_shift;
    wire [NDRIVE*MBW-1:0]  drv_maxb;
    wire [NDRIVE*QNW-1:0]  drv_queues;
    wire [DW-1:0]          att_drive;
    wire [QW-1:0]          qst_q, dba_q;
    wire [AW-1:0]          dba_sq, dba_cq;
    wire [IAU2_TICK_W-1:0] tick_cyc;
    wire [IAU2_HOLD_W-1:0] hold_cyc;
    wire [IAU2_CNT_N-1:0]  cnt_inc;
    // qtable, doorbell
    wire [NQ-1:0]          q_state, sq_pend, cq_pend, cpl_busy;
    wire [NDRIVE-1:0]      drv_att, abort_hold;
    wire [NDRIVE*UPW-1:0]  drv_up;
    wire [NDRIVE*GTW-1:0]  drv_gate;
    wire [NDRIVE*C-1:0]    drv_fresh;
    wire [DW-1:0]          pick_d, cmp_d, dn_d, rst2_d, upq_d, qr_d, mk_d;
    wire                   pick_ok, app_v, cmpset_v, dn_v, rst2_v, upq_v, shut_v, shut, qr_v;
    wire [QW-1:0]          pick_q, app_q, cmpset_q, sqr_q, ru_q, cu_q, db_q, ann_q, ring_q, cw_q;
    wire [PW-1:0]          pick_pos, cu_sqhd, db_tail, db_head;
    wire [QPD*C-1:0]       cmp_ann, cmp_app, mk_ann, mk_app;
    wire [C-1:0]           cmpset_val, rst2_set, sqr_ann, sqr_upto, ru_val;
    wire                   ru_v, cu_v, cu_ok, cu_stray, ann_v, ring_v;
    // fetch, intake
    wire                   det_taken_v, rd_err_v, bad_db_inc, ds_valid, ds_half, ds_ready, ds_defer, ctl_open;
    wire [CW-1:0]          det_taken_core, rd_err_core, ds_core;
    wire [LNW-1:0]         ds_line;
    wire [DB-1:0]          ds_desc;
    wire                   ptr_valid, ptr_idx, ptr_ready, ptp_valid, ptp_idx, ptp_err;
    wire [LW-1:0]          ptr_line;
    wire [XW-1:0]          ptp_data, pt_rdata;
    wire [PTW-1:0]         pt_ridx;
    wire [CORES*LNW-1:0]   fetched;
    wire [TKW-1:0]         tick;
    wire                   inc_busy, inc_bad, inc_stale;
    // slots, store
    wire                   slot_ok, pool_ok, take_v, take_pool;
    wire [SW-1:0]          slot_next;
    wire [NTW-1:0]         slot_noticed, free_noticed;
    wire [CORES-1:0]       guar_ok;
    wire [CW-1:0]          take_core, free_core;
    wire                   ph_rd, al_v, al_ready, ow_v, ori_v, ori_gnt, orr_v, orr_gnt, orc_v, orc_gnt, cr_v;
    wire [SW-1:0]          al_slot, ow_slot, or_rdata, cr_slot, s2_slot, free_slot;
    wire [CMDW-1:0]        al_cmd, cr_data;
    wire [RETW-1:0]        al_ret, s2_ret;
    wire [STW-1:0]         al_st, s2_st;
    wire [OAW-1:0]         ow_addr, ori_addr, orr_addr, orc_addr;
    wire [IAU2_CL_PLR:0]   sup_req, sup_gnt, s2_wr, s2_free;           // SUP clients, codes IAU2_CL_* (PLR last)
    wire [IAU2_CL_PLR*SW+SW-1:0]   sup_slot;
    wire [IAU2_CL_PLR*STW+STW-1:0] s2_stn;
    wire                   swp_due, s2_v, s2_inuse, free_v, free_pool, free_qrel;
    wire [CLW-1:0]         s2_cl;
    // SUP clients
    wire                   int_req, int_s2_wr, int_s2_free, ctl_req, ctl_s2_wr, ctl_s2_free;
    wire                   swp_req, swp_s2_wr, swp_s2_free, fin_req, fin_s2_wr, fin_s2_free;
    wire                   plr_req, plr_s2_wr, plr_s2_free;
    wire [SW-1:0]          int_slot, ctl_slot, swp_slot, fin_slot, plr_slot;
    wire [STW-1:0]         int_s2_st, ctl_s2_st, swp_s2_st, fin_s2_st;
    // records and control
    wire                   rj_valid, rj_ready, ce_valid, ce_ready, cn_valid, cn_ready, cn_empty, rq_valid, rq_ready;
    wire [CW-1:0]          rj_core, fn_core, lo_core, rw_reset_core, det_done_core;
    wire [RB-1:0]          rj_rec, fn_rec, lo_rec;
    wire [CEW-1:0]         ce_data;
    wire [SW-1:0]          cn_slot;
    wire [RQW-1:0]         rq_data;
    wire                   cw_valid, cw_ready, inc_bad_req, fn_valid, fn_two, fn_ready, inc_dropped, inc_late;
    wire [CQW-1:0]         cw_cqe;
    wire                   lo_valid, lo_s2, lo_two, lo_ready, rw_reset_v, det_done_v, inc_timeouts, q_inc, inc_overrun;
    wire [CORES-1:0]       det, rw_busy, rw_busy_rw;

    // ---- faces ------------------------------------------------------------------------------------------------------
    iau2_skid #(.WIDTH(1 + RAW + RBW + RGW)) u_rg_skid (
        .clk(clk), .rst_n(rst_q_n), .in_valid(rg_valid), .in_ready(rg_rdy_s),
        .in_data({rg_write, rg_addr, rg_be, rg_wdata}), .out_valid(rgi_valid), .out_ready(rgi_ready),
        .out_data({rgi_write, rgi_addr, rgi_be, rgi_wdata}));
    reg             rgr_v_q;
    reg [RGW-1:0]   rgr_d_q;
    always @(posedge clk) begin
        rgr_v_q <= rst_q_n & rgr_valid;
        if (rgr_valid) rgr_d_q <= rgr_data;
    end
    assign rg_rvalid = rgr_v_q;
    assign rg_rdata  = rgr_d_q;

    iau2_skid #(.WIDTH(LW + TW)) u_mr_skid (
        .clk(clk), .rst_n(rst_q_n), .in_valid(f_mr_valid), .in_ready(f_mr_ready), .in_data({f_mr_line, f_mr_tag}),
        .out_valid(mr_valid), .out_ready(mr_ready), .out_data({mr_line, mr_tag}));
    reg             mrr_v_q, mrr_e_q;
    reg [TW-1:0]    mrr_t_q;
    reg [XW-1:0]    mrr_d_q;
    always @(posedge clk) begin
        mrr_v_q <= rst_q_n & mrr_valid;
        if (mrr_valid) begin
            mrr_t_q <= mrr_tag;
            mrr_d_q <= mrr_data;
            mrr_e_q <= mrr_err;
        end
    end

    iau2_skid #(.WIDTH(LW + XW + BEW)) u_mw_skid (
        .clk(clk), .rst_n(rst_q_n), .in_valid(rw_mw_valid), .in_ready(rw_mw_ready),
        .in_data({rw_mw_line, rw_mw_data, rw_mw_be}), .out_valid(mw_valid), .out_ready(mw_ready),
        .out_data({mw_line, mw_data, mw_be}));
    iau2_skid #(.WIDTH(1 + AW + DQL + DQS + DQT + CQW)) u_dq_skid (
        .clk(clk), .rst_n(rst_q_n), .in_valid(dq_valid), .in_ready(dq_rdy_s),
        .in_data({dq_write, dq_addr, dq_len, dq_src, dq_tag, dq_wdata}), .out_valid(dqi_valid), .out_ready(dqi_ready),
        .out_data({dqi_write, dqi_addr, dqi_len, dqi_src, dqi_tag, dqi_wdata}));
    iau2_skid #(.WIDTH(XW + DQT + 2)) u_dp_skid (
        .clk(clk), .rst_n(rst_q_n), .in_valid(rs_dp_valid), .in_ready(rs_dp_ready),
        .in_data({rs_dp_data, rs_dp_tag, rs_dp_last, rs_dp_err}), .out_valid(dp_valid), .out_ready(dp_ready),
        .out_data({dp_data, dp_tag, dp_last, dp_err}));
    iau2_skid #(.WIDTH(AW + DBW)) u_db_skid (
        .clk(clk), .rst_n(rst_q_n), .in_valid(d_db_valid), .in_ready(d_db_ready), .in_data({d_db_addr, d_db_data}),
        .out_valid(db_valid), .out_ready(db_ready), .out_data({db_addr, db_data}));

    // ---- det_done waits for the mw skid (T13 carry b) ---------------------------------------------------------------
    wire mw_empty = ~mw_valid;                                   // the skid's entry valid implies its output valid
    wire mw_pop   = mw_valid & mw_ready;
    genvar g;
    generate for (g = 0; g < CORES; g = g + 1) begin : g_mwh
        reg [MHW-1:0] mwh_q;                                        // face writes until core g's writes have left
        always @(posedge clk)
            if (!rst_q_n)               mwh_q <= {MHW{1'b0}};
            else if (rw_busy_rw[g])     mwh_q <= MW_DEPTH_W;         // a write of g may enter the skid at this edge
            else if (mw_empty)          mwh_q <= {MHW{1'b0}};
            else if (mw_pop & |mwh_q)   mwh_q <= mwh_q - 1'b1;
        assign rw_busy[g] = rw_busy_rw[g] | (|mwh_q);
    end endgenerate

    // ---- counters and SUP buses -------------------------------------------------------------------------------------
    assign q_dec = free_v & free_qrel;
    assign cnt_inc[IAU2_CNT_DROPPED]       = inc_dropped;
    assign cnt_inc[IAU2_CNT_BUSY]          = inc_busy;
    assign cnt_inc[IAU2_CNT_BAD]           = inc_bad;
    assign cnt_inc[IAU2_CNT_TIMEOUTS]      = inc_timeouts;
    assign cnt_inc[IAU2_CNT_LATE]          = inc_late;
    assign cnt_inc[IAU2_CNT_QUARANTINED]   = 1'b0;               // gauge: q_inc, q_dec
    assign cnt_inc[IAU2_CNT_STALE]         = inc_stale;
    assign cnt_inc[IAU2_CNT_CORES_DROPPED] = 1'b0;               // counted inside regs
    assign cnt_inc[IAU2_CNT_BAD_DOORBELL]  = bad_db_inc;
    assign cnt_inc[IAU2_CNT_SWEEP_OVERRUN] = inc_overrun;
    assign cnt_inc[IAU2_CNT_BAD_DRIVE_REQ] = inc_bad_req;
    assign cnt_inc[IAU2_CNT_BAD_CFG]       = 1'b0;               // counted inside regs

    assign sup_req[IAU2_CL_FIN] = fin_req;
    assign sup_req[IAU2_CL_INT] = int_req;
    assign sup_req[IAU2_CL_CTL] = ctl_req;
    assign sup_req[IAU2_CL_SWP] = swp_req;
    assign sup_req[IAU2_CL_PLR] = plr_req;
    assign sup_slot[IAU2_CL_FIN*SW +: SW] = fin_slot;
    assign sup_slot[IAU2_CL_INT*SW +: SW] = int_slot;
    assign sup_slot[IAU2_CL_CTL*SW +: SW] = ctl_slot;
    assign sup_slot[IAU2_CL_SWP*SW +: SW] = swp_slot;
    assign sup_slot[IAU2_CL_PLR*SW +: SW] = plr_slot;
    assign s2_wr[IAU2_CL_FIN]   = fin_s2_wr;
    assign s2_wr[IAU2_CL_INT]   = int_s2_wr;
    assign s2_wr[IAU2_CL_CTL]   = ctl_s2_wr;
    assign s2_wr[IAU2_CL_SWP]   = swp_s2_wr;
    assign s2_wr[IAU2_CL_PLR]   = plr_s2_wr;
    assign s2_free[IAU2_CL_FIN] = fin_s2_free;
    assign s2_free[IAU2_CL_INT] = int_s2_free;
    assign s2_free[IAU2_CL_CTL] = ctl_s2_free;
    assign s2_free[IAU2_CL_SWP] = swp_s2_free;
    assign s2_free[IAU2_CL_PLR] = plr_s2_free;
    assign s2_stn[IAU2_CL_FIN*STW +: STW] = fin_s2_st;
    assign s2_stn[IAU2_CL_INT*STW +: STW] = int_s2_st;
    assign s2_stn[IAU2_CL_CTL*STW +: STW] = ctl_s2_st;
    assign s2_stn[IAU2_CL_SWP*STW +: STW] = swp_s2_st;
    assign s2_stn[IAU2_CL_PLR*STW +: STW] = {STW{1'b0}};                  // PLR writes no state (T11 carry c)

    // ---- blocks -----------------------------------------------------------------------------------------------------
    iau2_regs #(.CORES(CORES), .NQ(NQ), .QPD(QPD), .DESC_LINES(DESC_LINES), .REC_LINES(REC_LINES)) u_rg (
        .clk(clk), .rst_n(rst_q_n), .rg_valid(rgi_valid), .rg_write(rgi_write), .rg_addr(rgi_addr), .rg_be(rgi_be),
        .rg_wdata(rgi_wdata), .rg_ready(rgi_ready), .rgr_valid(rgr_valid), .rgr_data(rgr_data), .core_act(core_act),
        .core_desc_line(core_desc_line), .core_rec_line(core_rec_line), .reg_evt_v(reg_evt_v),
        .reg_evt_core(reg_evt_core), .db_evt_v(db_evt_v), .db_evt_core(db_evt_core), .db_evt_cnt(db_evt_cnt),
        .drop_req(drop_req), .det_taken_v(det_taken_v), .det_taken_core(det_taken_core), .det_done_v(det_done_v),
        .det_done_core(det_done_core), .rd_err_v(rd_err_v), .rd_err_core(rd_err_core), .drv_nsid(drv_nsid),
        .drv_shift(drv_shift), .drv_maxb(drv_maxb), .drv_queues(drv_queues), .att_v(att_v), .att_drive(att_drive),
        .qst_v(qst_v), .qst_q(qst_q), .qst_create(qst_create), .q_state(q_state), .drv_att(drv_att),
        .drv_up(drv_up), .drv_gate(drv_gate), .dba_q(dba_q), .dba_sq(dba_sq), .dba_cq(dba_cq), .tick_cyc(tick_cyc),
        .hold_cyc(hold_cyc), .cnt_inc(cnt_inc), .q_inc(q_inc), .q_dec(q_dec), .shut(shut));

    iau2_fetch #(.CORES(CORES), .DESC_LINES(DESC_LINES), .FETCH_TILE(FETCH_TILE), .FETCH_CORE(FETCH_CORE)) u_fe (
        .clk(clk), .rst_n(rst_q_n), .core_act(core_act), .core_desc_line(core_desc_line), .reg_evt_v(reg_evt_v),
        .reg_evt_core(reg_evt_core), .db_evt_v(db_evt_v), .db_evt_core(db_evt_core), .db_evt_cnt(db_evt_cnt),
        .det_taken_v(det_taken_v), .det_taken_core(det_taken_core), .mr_valid(f_mr_valid), .mr_line(f_mr_line),
        .mr_tag(f_mr_tag), .mr_ready(f_mr_ready), .mrr_valid(mrr_v_q), .mrr_tag(mrr_t_q), .mrr_data(mrr_d_q),
        .mrr_err(mrr_e_q), .rd_err_v(rd_err_v), .rd_err_core(rd_err_core), .bad_db_inc(bad_db_inc),
        .ds_valid(ds_valid), .ds_core(ds_core), .ds_line(ds_line), .ds_half(ds_half), .ds_desc(ds_desc),
        .ds_ready(ds_ready), .ds_defer(ds_defer), .ctl_open(ctl_open), .ptr_valid(ptr_valid), .ptr_line(ptr_line),
        .ptr_idx(ptr_idx), .ptr_ready(ptr_ready), .ptp_valid(ptp_valid), .ptp_idx(ptp_idx), .ptp_data(ptp_data),
        .ptp_err(ptp_err));

    iau2_intake #(.SLOTS(SLOTS), .NQ(NQ), .QPD(QPD), .CORES(CORES), .POS(POS), .PT_N(PT_N)) u_in (
        .clk(clk), .rst_n(rst_q_n), .ph_rd(ph_rd), .tick(tick), .ds_valid(ds_valid), .ds_core(ds_core),
        .ds_line(ds_line), .ds_half(ds_half), .ds_desc(ds_desc), .ds_ready(ds_ready), .ds_defer(ds_defer),
        .ctl_open(ctl_open), .core_act(core_act), .drop_req(drop_req), .det_taken_v(det_taken_v),
        .det_taken_core(det_taken_core), .fetched(fetched), .drv_att(drv_att), .drv_up(drv_up), .drv_gate(drv_gate),
        .drv_fresh(drv_fresh), .drv_maxb(drv_maxb), .drv_shift(drv_shift), .pick_d(pick_d), .pick_ok(pick_ok),
        .pick_q(pick_q), .pick_pos(pick_pos), .app_v(app_v), .app_q(app_q), .cmp_d(cmp_d), .cmp_ann(cmp_ann),
        .cmp_app(cmp_app), .cmpset_v(cmpset_v), .cmpset_q(cmpset_q), .cmpset_val(cmpset_val),
        .abort_hold(abort_hold), .dn_v(dn_v), .dn_d(dn_d), .rst2_v(rst2_v), .rst2_d(rst2_d), .rst2_set(rst2_set),
        .upq_v(upq_v), .upq_d(upq_d), .shut_v(shut_v), .shut(shut), .slot_ok(slot_ok), .slot_next(slot_next),
        .slot_noticed(slot_noticed), .guar_ok(guar_ok), .pool_ok(pool_ok), .take_v(take_v), .take_core(take_core),
        .take_pool(take_pool), .al_v(al_v), .al_slot(al_slot), .al_cmd(al_cmd), .al_ret(al_ret), .al_st(al_st),
        .al_ready(al_ready), .ow_v(ow_v), .ow_addr(ow_addr), .ow_slot(ow_slot), .ori_v(ori_v), .ori_addr(ori_addr),
        .ori_gnt(ori_gnt), .or_rdata(or_rdata), .int_req(int_req), .int_slot(int_slot),
        .int_gnt(sup_gnt[IAU2_CL_INT]),
        .s2_v(s2_v), .s2_cl(s2_cl), .s2_slot(s2_slot), .s2_inuse(s2_inuse), .s2_ret(s2_ret), .s2_st(s2_st),
        .int_s2_wr(int_s2_wr), .int_s2_st(int_s2_st), .int_s2_free(int_s2_free), .rj_valid(rj_valid),
        .rj_core(rj_core), .rj_rec(rj_rec), .rj_ready(rj_ready), .ce_valid(ce_valid), .ce_data(ce_data),
        .ce_ready(ce_ready), .cn_valid(cn_valid), .cn_slot(cn_slot), .cn_ready(cn_ready), .cn_empty(cn_empty),
        .rq_valid(rq_valid), .rq_data(rq_data), .rq_ready(rq_ready), .ptr_valid(ptr_valid), .ptr_line(ptr_line),
        .ptr_idx(ptr_idx), .ptr_ready(ptr_ready), .ptp_valid(ptp_valid), .ptp_idx(ptp_idx), .ptp_data(ptp_data),
        .ptp_err(ptp_err), .pt_ridx(pt_ridx), .pt_rdata(pt_rdata), .free_v(free_v), .free_slot(free_slot),
        .inc_busy(inc_busy), .inc_bad(inc_bad), .inc_stale(inc_stale));

    iau2_slots #(.SLOTS(SLOTS), .CORES(CORES), .GUAR(GUAR)) u_sl (
        .clk(clk), .rst_n(rst_q_n), .ph_rd(ph_rd), .take_v(take_v), .take_core(take_core), .take_pool(take_pool),
        .slot_ok(slot_ok), .slot_next(slot_next), .slot_noticed(slot_noticed), .guar_ok(guar_ok), .pool_ok(pool_ok),
        .free_v(free_v), .free_slot(free_slot), .free_noticed(free_noticed), .free_core(free_core),
        .free_pool(free_pool));

    iau2_store #(.SLOTS(SLOTS), .NQ(NQ), .POS(POS), .CORES(CORES), .NDRIVE(NDRIVE)) u_st (
        .clk(clk), .rst_n(rst_q_n), .ph_rd(ph_rd), .al_v(al_v), .al_slot(al_slot), .al_cmd(al_cmd), .al_ret(al_ret),
        .al_st(al_st), .al_ready(al_ready), .ow_v(ow_v), .ow_addr(ow_addr), .ow_slot(ow_slot), .orr_v(orr_v),
        .orr_addr(orr_addr), .ori_v(ori_v), .ori_addr(ori_addr), .orc_v(orc_v), .orc_addr(orc_addr),
        .orr_gnt(orr_gnt), .ori_gnt(ori_gnt), .orc_gnt(orc_gnt), .or_rdata(or_rdata), .cr_v(cr_v),
        .cr_slot(cr_slot), .cr_data(cr_data), .sup_req(sup_req), .sup_slot(sup_slot), .swp_due(swp_due),
        .sup_gnt(sup_gnt), .s2_v(s2_v), .s2_cl(s2_cl), .s2_slot(s2_slot), .s2_inuse(s2_inuse), .s2_ret(s2_ret),
        .s2_st(s2_st), .s2_wr(s2_wr), .s2_stn(s2_stn), .s2_free(s2_free), .free_v(free_v), .free_slot(free_slot),
        .free_noticed(free_noticed), .free_core(free_core), .free_pool(free_pool), .free_qrel(free_qrel));

    iau2_qtable #(.NQ(NQ), .QPD(QPD), .POS(POS)) u_qt (
        .clk(clk), .rst_n(rst_q_n), .drv_queues(drv_queues), .att_v(att_v), .att_drive(att_drive), .qst_v(qst_v),
        .qst_q(qst_q), .qst_create(qst_create), .q_state(q_state), .drv_att(drv_att), .drv_up(drv_up),
        .drv_gate(drv_gate), .drv_fresh(drv_fresh), .pick_d(pick_d), .pick_ok(pick_ok), .pick_q(pick_q),
        .pick_pos(pick_pos), .app_v(app_v), .app_q(app_q), .cmp_d(cmp_d), .cmp_ann(cmp_ann), .cmp_app(cmp_app),
        .cmpset_v(cmpset_v), .cmpset_q(cmpset_q), .cmpset_val(cmpset_val), .abort_hold(abort_hold), .dn_v(dn_v),
        .dn_d(dn_d), .rst2_v(rst2_v), .rst2_d(rst2_d), .rst2_set(rst2_set), .upq_v(upq_v), .upq_d(upq_d),
        .shut_v(shut_v), .sqr_q(sqr_q), .sqr_ann(sqr_ann), .sqr_upto(sqr_upto), .ru_v(ru_v), .ru_q(ru_q),
        .ru_val(ru_val), .cu_v(cu_v), .cu_q(cu_q), .cu_ok(cu_ok), .cu_sqhd(cu_sqhd), .cu_stray(cu_stray),
        .qr_v(qr_v), .qr_d(qr_d), .cpl_busy(cpl_busy), .sq_pend(sq_pend), .cq_pend(cq_pend), .db_q(db_q),
        .db_tail(db_tail), .db_head(db_head), .ann_v(ann_v), .ann_q(ann_q), .ring_v(ring_v), .ring_q(ring_q),
        .mk_d(mk_d), .mk_ann(mk_ann), .mk_app(mk_app));

    iau2_doorbell #(.NQ(NQ), .POS(POS)) u_db (
        .clk(clk), .rst_n(rst_q_n), .sq_pend(sq_pend), .cq_pend(cq_pend), .db_q(db_q), .db_tail(db_tail),
        .db_head(db_head), .dba_q(dba_q), .dba_sq(dba_sq), .dba_cq(dba_cq), .ann_v(ann_v), .ann_q(ann_q),
        .ring_v(ring_v), .ring_q(ring_q), .db_valid(d_db_valid), .db_addr(d_db_addr), .db_data(d_db_data),
        .db_ready(d_db_ready));

    iau2_responder #(.NQ(NQ), .QPD(QPD), .POS(POS), .SLOTS(SLOTS), .PT_N(PT_N)) u_rs (
        .clk(clk), .rst_n(rst_q_n), .ph_rd(ph_rd), .dq_valid(dqi_valid), .dq_write(dqi_write), .dq_addr(dqi_addr),
        .dq_len(dqi_len), .dq_src(dqi_src), .dq_tag(dqi_tag), .dq_wdata(dqi_wdata), .dq_ready(dqi_ready),
        .dp_valid(rs_dp_valid), .dp_data(rs_dp_data), .dp_tag(rs_dp_tag), .dp_last(rs_dp_last), .dp_err(rs_dp_err),
        .dp_ready(rs_dp_ready), .cw_valid(cw_valid), .cw_q(cw_q), .cw_cqe(cw_cqe), .cw_ready(cw_ready),
        .drv_att(drv_att), .drv_nsid(drv_nsid), .drv_shift(drv_shift), .sqr_q(sqr_q), .sqr_ann(sqr_ann),
        .sqr_upto(sqr_upto), .ru_v(ru_v), .ru_q(ru_q), .ru_val(ru_val), .rst2_v(rst2_v), .rst2_d(rst2_d),
        .orr_v(orr_v), .orr_addr(orr_addr), .orr_gnt(orr_gnt), .or_rdata(or_rdata), .cr_v(cr_v),
        .cr_slot(cr_slot), .cr_data(cr_data), .pt_ridx(pt_ridx), .pt_rdata(pt_rdata), .plr_req(plr_req),
        .plr_slot(plr_slot), .plr_gnt(sup_gnt[IAU2_CL_PLR]), .s2_inuse(s2_inuse), .s2_st(s2_st),
        .plr_s2_wr(plr_s2_wr),
        .plr_s2_free(plr_s2_free), .inc_bad_req(inc_bad_req));

    iau2_cpl #(.NQ(NQ), .QPD(QPD), .POS(POS), .SLOTS(SLOTS), .CORES(CORES)) u_cp (
        .clk(clk), .rst_n(rst_q_n), .ph_rd(ph_rd), .cw_valid(cw_valid), .cw_q(cw_q), .cw_cqe(cw_cqe),
        .cw_ready(cw_ready), .cu_v(cu_v), .cu_q(cu_q), .cu_ok(cu_ok), .cu_sqhd(cu_sqhd), .cu_stray(cu_stray),
        .cpl_busy(cpl_busy), .fin_req(fin_req), .fin_slot(fin_slot), .fin_gnt(sup_gnt[IAU2_CL_FIN]),
        .s2_slot(s2_slot),
        .s2_inuse(s2_inuse), .s2_ret(s2_ret), .s2_st(s2_st), .fin_s2_wr(fin_s2_wr), .fin_s2_st(fin_s2_st),
        .fin_s2_free(fin_s2_free), .det(det), .fn_valid(fn_valid), .fn_core(fn_core), .fn_two(fn_two),
        .fn_rec(fn_rec), .fn_ready(fn_ready), .inc_dropped(inc_dropped), .inc_late(inc_late));

    iau2_recw #(.CORES(CORES), .REC_LINES(REC_LINES)) u_rw (
        .clk(clk), .rst_n(rst_q_n), .ph_rd(ph_rd), .core_act(core_act), .det(det), .core_rec_line(core_rec_line),
        .fetched(fetched), .hold_cyc(hold_cyc), .fn_valid(fn_valid), .fn_core(fn_core), .fn_two(fn_two),
        .fn_rec(fn_rec), .fn_ready(fn_ready), .rj_valid(rj_valid), .rj_core(rj_core), .rj_rec(rj_rec),
        .rj_ready(rj_ready), .lo_valid(lo_valid), .lo_s2(lo_s2), .lo_core(lo_core), .lo_two(lo_two),
        .lo_rec(lo_rec), .lo_ready(lo_ready), .rw_reset_v(rw_reset_v), .rw_reset_core(rw_reset_core),
        .mw_valid(rw_mw_valid), .mw_line(rw_mw_line), .mw_data(rw_mw_data), .mw_be(rw_mw_be),
        .mw_ready(rw_mw_ready), .rw_busy(rw_busy_rw));

    iau2_ctl #(.SLOTS(SLOTS), .CORES(CORES), .NDRIVE(NDRIVE), .QPD(QPD), .POS(POS)) u_ct (
        .clk(clk), .rst_n(rst_q_n), .ph_rd(ph_rd), .tick_cyc(tick_cyc), .tick(tick), .swp_due(swp_due),
        .ce_valid(ce_valid), .ce_data(ce_data), .ce_ready(ce_ready), .cn_valid(cn_valid), .cn_slot(cn_slot),
        .cn_ready(cn_ready), .cn_empty(cn_empty), .rq_valid(rq_valid), .rq_data(rq_data), .rq_ready(rq_ready),
        .ctl_req(ctl_req), .ctl_slot(ctl_slot), .ctl_gnt(sup_gnt[IAU2_CL_CTL]), .swp_req(swp_req),
        .swp_slot(swp_slot),
        .swp_gnt(sup_gnt[IAU2_CL_SWP]), .s2_slot(s2_slot), .s2_inuse(s2_inuse), .s2_ret(s2_ret), .s2_st(s2_st),
        .ctl_s2_wr(ctl_s2_wr), .ctl_s2_st(ctl_s2_st), .ctl_s2_free(ctl_s2_free), .swp_s2_wr(swp_s2_wr),
        .swp_s2_st(swp_s2_st), .swp_s2_free(swp_s2_free), .lo_valid(lo_valid), .lo_s2(lo_s2), .lo_core(lo_core),
        .lo_two(lo_two), .lo_rec(lo_rec), .lo_ready(lo_ready), .det(det), .rw_busy(rw_busy),
        .rw_reset_v(rw_reset_v), .rw_reset_core(rw_reset_core), .det_done_v(det_done_v),
        .det_done_core(det_done_core), .qr_v(qr_v), .qr_d(qr_d), .orc_v(orc_v), .orc_addr(orc_addr),
        .orc_gnt(orc_gnt), .or_rdata(or_rdata), .mk_d(mk_d), .mk_ann(mk_ann), .mk_app(mk_app), .drv_att(drv_att),
        .shut(shut), .inc_timeouts(inc_timeouts), .q_inc(q_inc), .inc_overrun(inc_overrun));
endmodule
`default_nettype wire
