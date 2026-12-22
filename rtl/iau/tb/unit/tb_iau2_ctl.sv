// Unit tb of iau2_ctl (plan Tasks 14, 15): iau2_ctl with the real iau2_intake (control descriptors, the INT
// decision, re-append, ABORT compaction into CANCEL, the stale count), iau2_store and iau2_slots (SUP, free list),
// iau2_qtable and iau2_doorbell (queue room, announce, SQ tail doorbells), iau2_responder (the drive's SQ reads and
// CQ writes), iau2_cpl (error notices, late completions) and iau2_recw (the lo channel, record lines), wired as in the
// tile. tb models: fetch (the ds offer, held, deferral against ctl_open), regs (settings, ring bases, drive
// configuration, doorbell addresses), the drive (SQ tail doorbells, SQ reads, CQ writes), the memory face (record
// lines decoded per core), a FIN load (a SUP client asking every arbitration cycle, zero answers), core_act (falls at
// det_taken, rises at a re-registration), the drive's queue creates and deletes, and a requeue stall (rq_stall: ctl
// sees rq_ready = 0, intake sees no rq_valid).
// Expected values come from spec 3b/3e, D-038, D-039, D-042, D-043, design.md (B-117..B-138, B-155, 5.4, R7, R8)
// and the layout constants; never from the RTL or the C model. A reference checker recomputes every SWP and CTL S2
// answer and record (walks and mark-waiting included, with the B-155 squash rule) from the S2 bus, the tick, det, the
// executing entry (tb copy of the control queue), the walk form the program expects, a shadow of the ORDER memory
// (intake's writes; every mark-waiting read must return it) and the tb's own allocation record (cb_arg, cb_idx, core,
// drive). Walk tests: ct_walk.svh.
// Worlds: must (control paths at must sizes, ABORT before and after announce, stale decisions at intake and at exec,
// the full-load pass at TICK_CYC_MIN), mid (64 slots: timeout window, RETRY / GIVEUP of timed-out slots, late
// completions before GIVEUP and RETRY decisions, ABORTED exceptions that do not fit, notices and timeouts fields,
// TICK_CYC changes, overrun, full-load pass) and small (4 slots: count saturation over NMAX + 5 timeouts, an orphan's
// silent quarantine, full-load pass). Every client's frees are checked by iau2_store_sva (bound to the real store).
// Timing: models act at the posedge on the values before it (NBA); the program acts at the negedge.
`timescale 1ns/1ps
`default_nettype none
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */
/* verilator lint_off SELRANGE */

`include "tb_common.svh"

module ct_world #(
    parameter integer SLOTS     = 16384,
    parameter integer NQ        = 64,
    parameter integer QPD       = 2,
    parameter integer CORES     = 16,
    parameter integer POS       = 512,
    parameter integer GUAR      = 256,
    parameter integer REC_LINES = 4096,
    parameter integer PROG      = 0          // 0 must program, 1 mid program, 2 small program
) (
    input logic clk
);
    `include "iau2_defs.vh"
    localparam integer ND = NQ / QPD, SW = $clog2(SLOTS), CW = (CORES > 1) ? $clog2(CORES) : 1;
    localparam integer DW = (ND > 1) ? $clog2(ND) : 1, QW = (NQ > 1) ? $clog2(NQ) : 1, PW = $clog2(POS);
    localparam integer QSH = (QPD > 1) ? $clog2(QPD) : 0, PT_N = 2, PTW = 1;
    localparam integer RETW = IAU2_RET_BITS + CW, STX = IAU2_ST_BITS + DW, STW = STX + IAU2_STX_BITS;
    localparam integer CEW = IAU2_CE_BITS + CW, RQW = IAU2_RQ_BITS + DW + SW, OAW = QW + PW;
    localparam integer DBW = IAU2_DESC_BITS, RW = IAU2_REC_BITS, XW = IAU2_LINE_W, LAW = IAU2_LINE_ADDR_W;
    localparam integer LNW = IAU2_LNW, QCW = IAU2_QCW, CQB = IAU2_CQE_BITS, CMDW = IAU2_CMD_BITS;
    localparam integer NTW = IAU2_STX_NOTICED_W, NCW = IAU2_STX_NOTICES_W, TOW = IAU2_STX_TIMEOUTS_W;
    localparam integer SBW = IAU2_ST_BITS, TKW = IAU2_ST_TICK_W, FLW = IAU2_REC_FLAGS_W;
    localparam integer FIN = IAU2_CL_FIN, INT = IAU2_CL_INT, CTL = IAU2_CL_CTL, SWP = IAU2_CL_SWP, PLR = IAU2_CL_PLR;
    localparam integer NCL = PLR + 1;
    localparam integer SWK = iau2_sweep_k(SLOTS);
    localparam int     TMIN = 2 * SWK * SLOTS * 5 / 4;           // design.md 5.4 TICK_CYC_MIN
    localparam int     NMAX = (1 << NCW) - 1;
    localparam logic [SBW-1:0] PK = 1 << IAU2_ST_PARKED_LSB, PL = 1 << IAU2_ST_POOL_LSB, NT = 1 << IAU2_ST_NOTICE_LSB;
    localparam logic [SBW-1:0] OT = 1 << IAU2_ST_OUT_LSB, CB = 1 << IAU2_ST_CB_LSB, WT = 1 << IAU2_ST_WAIT_LSB;
    localparam logic [SBW-1:0] TK = ((1 << TKW) - 1) << IAU2_ST_TICK_LSB;
    localparam logic [7:0] SC_DTE = 8'h04;                         // test data: NVMe Data Transfer Error (an error)
    localparam logic [63:0] DBA = 64'hD000_0000;                   // test data: queue q's SQ doorbell at DBA + 16q
    localparam int REC_SH = 20;                                    // test data: core c's ring at line (c + 1) << 20

    integer checks = 0;
    logic   done = 1'b0;
    longint cyc_n = 0;
    always @(posedge clk) cyc_n <= cyc_n + 1;
    function automatic bit rnd(int p); return ($urandom % 100) < p; endfunction

    // ---- wires ---------------------------------------------------------------------------------------------------
    logic rst_n = 1'b0, ph_rd;
    logic [31:0] tick_cyc = '0;
    logic [TKW-1:0] tick;
    logic swp_due;
    // fetch -> intake
    logic ds_v = 1'b0, ds_h = 1'b0, ds_ready, ds_defer, ctl_open;
    logic [CW-1:0] ds_c = '0;
    logic [31:0] ds_l = '0;
    logic [DBW-1:0] ds_d = '0;
    logic [CORES-1:0] core_act = '1, rereg = '0;
    always @(posedge clk)                 // regs model: DETACH taken -> not ACTIVE; a re-registration -> ACTIVE
        if (!rst_n) core_act <= '1;
        else core_act <= (core_act & ~({CORES{det_taken_v}} & (CORES'(1) << det_taken_core))) | rereg;
    logic det_taken_v;
    logic [CW-1:0] det_taken_core;
    logic [CORES*LNW-1:0] fetched;
    // drives
    logic [ND-1:0] drv_att, abort_hold;
    logic [ND*2-1:0] drv_up, drv_gate, drv_queues;
    logic [ND*QCW-1:0] drv_fresh;
    logic [ND*17-1:0] drv_maxb;
    logic [ND*5-1:0] drv_shift;
    logic [ND*IAU2_NVC_NSID_W-1:0] drv_nsid;
    always_comb for (int d = 0; d < ND; d++) begin
        drv_maxb[d*17 +: 17] = 17'd65536; drv_shift[d*5 +: 5] = 5'd9; drv_queues[d*2 +: 2] = QPD;
        drv_nsid[d*IAU2_NVC_NSID_W +: IAU2_NVC_NSID_W] = d + 1;
    end
    logic att_v = 1'b0, qst_v = 1'b0, qst_c = 1'b1;
    logic [DW-1:0] att_drive = '0;
    logic [QW-1:0] qst_q = '0;
    // intake <-> qtable
    logic [DW-1:0] pick_d, cmp_d, dn_d, rst2_d, upq_d, qr_d, mk_d;
    logic pick_ok, app_v, cmpset_v, dn_v, rst2_v, upq_v, shut_v, shut, qr_v;
    logic [QW-1:0] pick_q, app_q, cmpset_q, cu_q, db_q, ann_q, ring_q, sqr_q, ru_q, dba_q;
    logic [PW-1:0] pick_pos, cu_sqhd, db_tail, db_head;
    logic [QPD*QCW-1:0] cmp_ann, cmp_app, mk_ann, mk_app;
    logic [15:0] cmpset_val, rst2_set, sqr_ann, sqr_upto, ru_val;
    logic ru_v, cu_v, cu_ok, cu_stray, ann_v, ring_v;
    logic [NQ-1:0] sq_pend, cq_pend, cpl_busy;
    // slots
    logic slot_ok, pool_ok, take_v, take_pool;
    logic [SW-1:0] slot_next;
    logic [NTW-1:0] slot_noticed, free_noticed;
    logic [CORES-1:0] guar_ok;
    logic [CW-1:0] take_core, free_core;
    // store
    logic al_v, al_ready, ow_v, ori_v, ori_gnt, orr_v, orr_gnt, orc_v, orc_gnt, cr_v;
    logic [SW-1:0] al_slot, ow_slot, or_rdata, cr_slot, free_slot, s2_slot;
    logic [CMDW-1:0] al_cmd, cr_data;
    logic [RETW-1:0] al_ret, s2_ret;
    logic [STW-1:0] al_st, s2_st;
    logic [OAW-1:0] ow_addr, ori_addr, orr_addr, orc_addr;
    logic [NCL-1:0] sup_req, sup_gnt, s2_wr, s2_free;
    logic [NCL*SW-1:0] sup_slot;
    logic [NCL*STW-1:0] s2_stn;
    logic s2_v, s2_inuse, free_v, free_pool, free_qrel;
    logic [2:0] s2_cl;
    // SUP clients
    logic int_req, int_s2_wr, int_s2_free, ctl_req, ctl_s2_wr, ctl_s2_free, swp_req, swp_s2_wr, swp_s2_free;
    logic fin_req, fin_s2_wr, fin_s2_free, plr_req, plr_s2_wr, plr_s2_free;
    logic [SW-1:0] int_slot, ctl_slot, swp_slot, fin_slot, plr_slot;
    logic [STW-1:0] int_s2_st, ctl_s2_st, swp_s2_st, fin_s2_st;
    // intake <-> recw, ctl
    logic rj_valid, rj_ready, ce_valid, ce_ready, cn_valid, cn_ready, cn_empty, rq_valid, rq_ready, rq_ready_i;
    logic rq_stall = 1'b0;           // the requeue path refuses: ctl sees rq_ready = 0, intake no rq_valid
    assign rq_ready = rq_ready_i & ~rq_stall;
    logic [CW-1:0] rj_core;
    logic [2*RW-1:0] rj_rec;
    logic [CEW-1:0] ce_data;
    logic [SW-1:0] cn_slot;
    logic [RQW-1:0] rq_data;
    logic ptr_valid, ptr_idx;
    logic [LAW-1:0] ptr_line;
    logic [XW-1:0] pt_rdata;
    logic [PTW-1:0] pt_ridx;
    logic inc_busy, inc_bad, inc_stale;
    // drive face
    logic dq_valid = 1'b0, dq_write = 1'b0, dq_ready;
    logic [IAU2_ADDR_W-1:0] dq_addr = '0;
    logic [IAU2_DQ_LEN_W-1:0] dq_len = '0;
    logic [IAU2_DQ_SRC_W-1:0] dq_src = '0;
    logic [IAU2_DQ_TAG_W-1:0] dq_tag = '0, dp_tag;
    logic [CQB-1:0] dq_wdata = '0;
    logic dp_valid, dp_last, dp_err, inc_bad_req;
    logic [XW-1:0] dp_data;
    logic cw_valid, cw_ready;
    logic [QW-1:0] cw_q;
    logic [CQB-1:0] cw_cqe;
    logic db_valid, db_ready = 1'b1;
    logic [63:0] db_addr;
    logic [IAU2_DB_DATA_W-1:0] db_data;
    // cpl -> recw
    logic fn_valid, fn_two, fn_ready, inc_dropped, inc_late;
    logic [CW-1:0] fn_core;
    logic [2*RW-1:0] fn_rec;
    // ctl -> recw
    logic lo_valid, lo_s2, lo_two, lo_ready, rw_reset_v, det_done_v;
    logic [CW-1:0] lo_core, rw_reset_core, det_done_core;
    logic [2*RW-1:0] lo_rec;
    logic [CORES-1:0] det, rw_busy;
    logic inc_timeouts, q_inc, inc_overrun;
    // recw -> memory face
    logic mw_valid, mw_ready = 1'b1;
    logic [LAW-1:0] mw_line;
    logic [XW-1:0] mw_data;
    logic [XW/8-1:0] mw_be;
    logic [CORES*LAW-1:0] core_rec_line;
    always_comb for (int c = 0; c < CORES; c++) core_rec_line[c*LAW +: LAW] = LAW'(c + 1) << REC_SH;

    // ---- the blocks --------------------------------------------------------------------------------------------
    iau2_ctl #(.SLOTS(SLOTS), .CORES(CORES), .NDRIVE(ND), .QPD(QPD), .POS(POS)) u_ct (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .tick_cyc(tick_cyc), .tick(tick), .swp_due(swp_due),
        .ce_valid(ce_valid), .ce_data(ce_data), .ce_ready(ce_ready), .cn_valid(cn_valid), .cn_slot(cn_slot),
        .cn_ready(cn_ready), .cn_empty(cn_empty), .rq_valid(rq_valid), .rq_data(rq_data), .rq_ready(rq_ready),
        .ctl_req(ctl_req), .ctl_slot(ctl_slot), .ctl_gnt(sup_gnt[CTL]), .swp_req(swp_req), .swp_slot(swp_slot),
        .swp_gnt(sup_gnt[SWP]), .s2_slot(s2_slot), .s2_inuse(s2_inuse), .s2_ret(s2_ret), .s2_st(s2_st),
        .ctl_s2_wr(ctl_s2_wr), .ctl_s2_st(ctl_s2_st), .ctl_s2_free(ctl_s2_free), .swp_s2_wr(swp_s2_wr),
        .swp_s2_st(swp_s2_st), .swp_s2_free(swp_s2_free), .lo_valid(lo_valid), .lo_s2(lo_s2), .lo_core(lo_core),
        .lo_two(lo_two), .lo_rec(lo_rec), .lo_ready(lo_ready), .det(det), .rw_busy(rw_busy), .rw_reset_v(rw_reset_v),
        .rw_reset_core(rw_reset_core), .det_done_v(det_done_v), .det_done_core(det_done_core), .qr_v(qr_v),
        .qr_d(qr_d), .orc_v(orc_v), .orc_addr(orc_addr), .orc_gnt(orc_gnt), .or_rdata(or_rdata), .mk_d(mk_d),
        .mk_ann(mk_ann), .mk_app(mk_app), .drv_att(drv_att), .shut(shut), .inc_timeouts(inc_timeouts),
        .q_inc(q_inc), .inc_overrun(inc_overrun));
    iau2_intake #(.SLOTS(SLOTS), .NQ(NQ), .QPD(QPD), .CORES(CORES), .POS(POS), .PT_N(PT_N)) u_in (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .tick(tick), .ds_valid(ds_v), .ds_core(ds_c), .ds_line(ds_l),
        .ds_half(ds_h), .ds_desc(ds_d), .ds_ready(ds_ready), .ds_defer(ds_defer), .ctl_open(ctl_open),
        .core_act(core_act), .drop_req({CORES{1'b0}}), .det_taken_v(det_taken_v), .det_taken_core(det_taken_core),
        .fetched(fetched), .drv_att(drv_att), .drv_up(drv_up), .drv_gate(drv_gate), .drv_fresh(drv_fresh),
        .drv_maxb(drv_maxb), .drv_shift(drv_shift), .pick_d(pick_d), .pick_ok(pick_ok), .pick_q(pick_q),
        .pick_pos(pick_pos), .app_v(app_v), .app_q(app_q), .cmp_d(cmp_d), .cmp_ann(cmp_ann), .cmp_app(cmp_app),
        .cmpset_v(cmpset_v), .cmpset_q(cmpset_q), .cmpset_val(cmpset_val), .abort_hold(abort_hold), .dn_v(dn_v),
        .dn_d(dn_d), .rst2_v(rst2_v), .rst2_d(rst2_d), .rst2_set(rst2_set), .upq_v(upq_v), .upq_d(upq_d),
        .shut_v(shut_v), .shut(shut), .slot_ok(slot_ok), .slot_next(slot_next), .slot_noticed(slot_noticed),
        .guar_ok(guar_ok), .pool_ok(pool_ok), .take_v(take_v), .take_core(take_core), .take_pool(take_pool),
        .al_v(al_v), .al_slot(al_slot), .al_cmd(al_cmd), .al_ret(al_ret), .al_st(al_st), .al_ready(al_ready),
        .ow_v(ow_v), .ow_addr(ow_addr), .ow_slot(ow_slot), .ori_v(ori_v), .ori_addr(ori_addr), .ori_gnt(ori_gnt),
        .or_rdata(or_rdata), .int_req(int_req), .int_slot(int_slot), .int_gnt(sup_gnt[INT]), .s2_v(s2_v),
        .s2_cl(s2_cl), .s2_slot(s2_slot), .s2_inuse(s2_inuse), .s2_ret(s2_ret), .s2_st(s2_st),
        .int_s2_wr(int_s2_wr), .int_s2_st(int_s2_st), .int_s2_free(int_s2_free), .rj_valid(rj_valid),
        .rj_core(rj_core), .rj_rec(rj_rec), .rj_ready(rj_ready), .ce_valid(ce_valid), .ce_data(ce_data),
        .ce_ready(ce_ready), .cn_valid(cn_valid), .cn_slot(cn_slot), .cn_ready(cn_ready), .cn_empty(cn_empty),
        .rq_valid(rq_valid & ~rq_stall), .rq_data(rq_data), .rq_ready(rq_ready_i), .ptr_valid(ptr_valid),
        .ptr_line(ptr_line),
        .ptr_idx(ptr_idx), .ptr_ready(1'b1), .ptp_valid(1'b0), .ptp_idx(1'b0), .ptp_data('0), .ptp_err(1'b0),
        .pt_ridx(pt_ridx), .pt_rdata(pt_rdata), .free_v(free_v), .free_slot(free_slot), .inc_busy(inc_busy),
        .inc_bad(inc_bad), .inc_stale(inc_stale));
    iau2_store #(.SLOTS(SLOTS), .NQ(NQ), .POS(POS), .CORES(CORES), .NDRIVE(ND)) u_st (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .al_v(al_v), .al_slot(al_slot), .al_cmd(al_cmd), .al_ret(al_ret),
        .al_st(al_st), .al_ready(al_ready), .ow_v(ow_v), .ow_addr(ow_addr), .ow_slot(ow_slot), .orr_v(orr_v),
        .orr_addr(orr_addr), .ori_v(ori_v), .ori_addr(ori_addr), .orc_v(orc_v), .orc_addr(orc_addr),
        .orr_gnt(orr_gnt), .ori_gnt(ori_gnt), .orc_gnt(orc_gnt), .or_rdata(or_rdata), .cr_v(cr_v),
        .cr_slot(cr_slot), .cr_data(cr_data), .sup_req(sup_req), .sup_slot(sup_slot), .swp_due(swp_due),
        .sup_gnt(sup_gnt), .s2_v(s2_v), .s2_cl(s2_cl), .s2_slot(s2_slot), .s2_inuse(s2_inuse), .s2_ret(s2_ret),
        .s2_st(s2_st), .s2_wr(s2_wr), .s2_stn(s2_stn), .s2_free(s2_free), .free_v(free_v), .free_slot(free_slot),
        .free_noticed(free_noticed), .free_core(free_core), .free_pool(free_pool), .free_qrel(free_qrel));
    iau2_slots #(.SLOTS(SLOTS), .CORES(CORES), .GUAR(GUAR)) u_sl (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .take_v(take_v), .take_core(take_core), .take_pool(take_pool),
        .slot_ok(slot_ok), .slot_next(slot_next), .slot_noticed(slot_noticed), .guar_ok(guar_ok), .pool_ok(pool_ok),
        .free_v(free_v), .free_slot(free_slot), .free_noticed(free_noticed), .free_core(free_core),
        .free_pool(free_pool));
    iau2_qtable #(.NQ(NQ), .QPD(QPD), .POS(POS)) u_qt (
        .clk(clk), .rst_n(rst_n), .drv_queues(drv_queues), .att_v(att_v), .att_drive(att_drive), .qst_v(qst_v),
        .qst_q(qst_q), .qst_create(qst_c), .q_state(), .drv_att(drv_att), .drv_up(drv_up), .drv_gate(drv_gate),
        .drv_fresh(drv_fresh), .pick_d(pick_d), .pick_ok(pick_ok), .pick_q(pick_q), .pick_pos(pick_pos),
        .app_v(app_v), .app_q(app_q), .cmp_d(cmp_d), .cmp_ann(cmp_ann), .cmp_app(cmp_app), .cmpset_v(cmpset_v),
        .cmpset_q(cmpset_q), .cmpset_val(cmpset_val), .abort_hold(abort_hold), .dn_v(dn_v), .dn_d(dn_d),
        .rst2_v(rst2_v), .rst2_d(rst2_d), .rst2_set(rst2_set), .upq_v(upq_v), .upq_d(upq_d), .shut_v(shut_v),
        .sqr_q(sqr_q), .sqr_ann(sqr_ann), .sqr_upto(sqr_upto), .ru_v(ru_v), .ru_q(ru_q), .ru_val(ru_val),
        .cu_v(cu_v), .cu_q(cu_q), .cu_ok(cu_ok), .cu_sqhd(cu_sqhd), .cu_stray(cu_stray), .qr_v(qr_v), .qr_d(qr_d),
        .cpl_busy(cpl_busy), .sq_pend(sq_pend), .cq_pend(cq_pend), .db_q(db_q), .db_tail(db_tail),
        .db_head(db_head), .ann_v(ann_v), .ann_q(ann_q), .ring_v(ring_v), .ring_q(ring_q), .mk_d(mk_d),
        .mk_ann(mk_ann), .mk_app(mk_app));
    iau2_doorbell #(.NQ(NQ), .POS(POS)) u_db (
        .clk(clk), .rst_n(rst_n), .sq_pend(sq_pend), .cq_pend(cq_pend), .db_q(db_q), .db_tail(db_tail),
        .db_head(db_head), .dba_q(dba_q), .dba_sq(DBA + 64'(dba_q) * 16), .dba_cq(DBA + 64'(dba_q) * 16 + 8),
        .ann_v(ann_v), .ann_q(ann_q), .ring_v(ring_v), .ring_q(ring_q), .db_valid(db_valid), .db_addr(db_addr),
        .db_data(db_data), .db_ready(db_ready));
    iau2_responder #(.NQ(NQ), .QPD(QPD), .POS(POS), .SLOTS(SLOTS), .PT_N(PT_N)) u_rs (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .dq_valid(dq_valid), .dq_write(dq_write), .dq_addr(dq_addr),
        .dq_len(dq_len), .dq_src(dq_src), .dq_tag(dq_tag), .dq_wdata(dq_wdata), .dq_ready(dq_ready),
        .dp_valid(dp_valid), .dp_data(dp_data), .dp_tag(dp_tag), .dp_last(dp_last), .dp_err(dp_err),
        .dp_ready(1'b1), .cw_valid(cw_valid), .cw_q(cw_q), .cw_cqe(cw_cqe), .cw_ready(cw_ready),
        .drv_att(drv_att), .drv_nsid(drv_nsid), .drv_shift(drv_shift), .sqr_q(sqr_q), .sqr_ann(sqr_ann),
        .sqr_upto(sqr_upto), .ru_v(ru_v), .ru_q(ru_q), .ru_val(ru_val), .rst2_v(rst2_v), .rst2_d(rst2_d),
        .orr_v(orr_v), .orr_addr(orr_addr), .orr_gnt(orr_gnt), .or_rdata(or_rdata), .cr_v(cr_v),
        .cr_slot(cr_slot), .cr_data(cr_data), .pt_ridx(pt_ridx), .pt_rdata(pt_rdata), .plr_req(plr_req),
        .plr_slot(plr_slot), .plr_gnt(sup_gnt[PLR]), .s2_inuse(s2_inuse), .s2_st(s2_st), .plr_s2_wr(plr_s2_wr),
        .plr_s2_free(plr_s2_free), .inc_bad_req(inc_bad_req));
    logic ld_q = 1'b0, ld_d = 1'b0;      // FIN load: asks in every arbitration cycle while cpl is idle
    always @(posedge clk) ld_d <= ld_q;
    iau2_cpl #(.NQ(NQ), .QPD(QPD), .POS(POS), .SLOTS(SLOTS), .CORES(CORES)) u_cp (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .cw_valid(cw_valid), .cw_q(cw_q), .cw_cqe(cw_cqe),
        .cw_ready(cw_ready), .cu_v(cu_v), .cu_q(cu_q), .cu_ok(cu_ok), .cu_sqhd(cu_sqhd), .cu_stray(cu_stray),
        .cpl_busy(cpl_busy), .fin_req(fin_req), .fin_slot(fin_slot), .fin_gnt(sup_gnt[FIN] & ~ld_d),
        .s2_slot(s2_slot), .s2_inuse(s2_inuse), .s2_ret(s2_ret), .s2_st(s2_st), .fin_s2_wr(fin_s2_wr),
        .fin_s2_st(fin_s2_st), .fin_s2_free(fin_s2_free), .det(det), .fn_valid(fn_valid), .fn_core(fn_core),
        .fn_two(fn_two), .fn_rec(fn_rec), .fn_ready(fn_ready), .inc_dropped(inc_dropped), .inc_late(inc_late));
    iau2_recw #(.CORES(CORES), .REC_LINES(REC_LINES)) u_rw (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .core_act(core_act), .det(det), .core_rec_line(core_rec_line),
        .fetched(fetched), .hold_cyc({IAU2_HOLD_W{1'b0}}), .fn_valid(fn_valid), .fn_core(fn_core), .fn_two(fn_two),
        .fn_rec(fn_rec), .fn_ready(fn_ready), .rj_valid(rj_valid), .rj_core(rj_core), .rj_rec(rj_rec),
        .rj_ready(rj_ready), .lo_valid(lo_valid), .lo_s2(lo_s2), .lo_core(lo_core), .lo_two(lo_two),
        .lo_rec(lo_rec), .lo_ready(lo_ready), .rw_reset_v(rw_reset_v), .rw_reset_core(rw_reset_core),
        .mw_valid(mw_valid), .mw_line(mw_line), .mw_data(mw_data), .mw_be(mw_be), .mw_ready(mw_ready),
        .rw_busy(rw_busy));

    // ---- SUP wiring (client codes IAU2_CL_*) ---------------------------------------------------------------------
    logic [SW-1:0] ld_slot = '0;
    always_comb begin
        sup_req = '0; sup_slot = '0; s2_wr = '0; s2_free = '0; s2_stn = '0;
        sup_req[FIN] = fin_req | ld_q; sup_slot[FIN*SW +: SW] = ld_q ? ld_slot : fin_slot;
        sup_req[INT] = int_req;        sup_slot[INT*SW +: SW] = int_slot;
        sup_req[CTL] = ctl_req;        sup_slot[CTL*SW +: SW] = ctl_slot;
        sup_req[SWP] = swp_req;        sup_slot[SWP*SW +: SW] = swp_slot;
        sup_req[PLR] = plr_req;        sup_slot[PLR*SW +: SW] = plr_slot;
        s2_wr[FIN] = fin_s2_wr; s2_free[FIN] = fin_s2_free; s2_stn[FIN*STW +: STW] = fin_s2_st;
        s2_wr[INT] = int_s2_wr; s2_free[INT] = int_s2_free; s2_stn[INT*STW +: STW] = int_s2_st;
        s2_wr[CTL] = ctl_s2_wr; s2_free[CTL] = ctl_s2_free; s2_stn[CTL*STW +: STW] = ctl_s2_st;
        s2_wr[SWP] = swp_s2_wr; s2_free[SWP] = swp_s2_free; s2_stn[SWP*STW +: STW] = swp_s2_st;
        s2_wr[PLR] = plr_s2_wr; s2_free[PLR] = plr_s2_free;
    end

    // ---- fetch model: per core descriptor queue, one offer held until taken or deferred --------------------------
    typedef struct packed { logic [31:0] line; logic half; logic [DBW-1:0] d; } fd_t;
    fd_t fq [CORES][$];
    int  fnum [CORES];
    bit  fdef [CORES];
    int  frr = 0;
    always @(posedge clk)
        if (!rst_n) ds_v <= 1'b0;
        else begin
            bit off, got;
            off = ds_v;
            if (ds_v && ds_ready) begin void'(fq[ds_c].pop_front()); off = 1'b0; end
            else if (ds_v && ds_defer) begin fdef[ds_c] = 1'b1; off = 1'b0; end
            if (!off) begin
                got = 1'b0;
                for (int k = 0; k < CORES && !got; k++) begin
                    int c;
                    c = (frr + k) % CORES;
                    if (fq[c].size() != 0 && (!fdef[c] || ctl_open)) begin
                        got = 1'b1; fdef[c] = 1'b0; frr = (c + 1) % CORES;
                        ds_c <= c; ds_l <= fq[c][0].line; ds_h <= fq[c][0].half; ds_d <= fq[c][0].d;
                    end
                end
                ds_v <= got;
                if (!got) ds_d <= {8{$urandom}};   // payload is garbage while ds_valid is 0
            end
        end
    function automatic logic [DBW-1:0] dsc(int op, int drive, int count, logic [63:0] lba = 0, logic [63:0] bufa = 0,
                                         logic [63:0] arg = 0, int cbi = 7);
        logic [DBW-1:0] d;
        d = '0;
        d[IAU2_DESC_OP_LSB +: IAU2_DESC_OP_W] = op;
        d[IAU2_DESC_DRIVE_LSB +: IAU2_DESC_DRIVE_W] = drive;
        d[IAU2_DESC_COUNT_LSB +: IAU2_DESC_COUNT_W] = count - 1;
        d[IAU2_DESC_CB_IDX_LSB +: IAU2_DESC_CB_IDX_W] = cbi;
        d[IAU2_DESC_LBA_LSB +: IAU2_DESC_LBA_W] = lba;
        d[IAU2_DESC_BUF_LSB +: IAU2_DESC_BUF_W] = bufa;
        d[IAU2_DESC_CB_ARG_LSB +: IAU2_DESC_CB_ARG_W] = arg;
        return d;
    endfunction
    task automatic push(int c, logic [DBW-1:0] d);
        fq[c].push_back('{fnum[c] / 2, fnum[c] % 2, d});
        fnum[c]++;
    endtask

    // ---- the drive: SQ tail doorbells, SQ reads (beats), CQ writes ------------------------------------------------
    int sq_tail [NQ], sq_head [NQ];
    typedef struct { bit w; logic [IAU2_ADDR_W-1:0] a; int l; int s; logic [CQB-1:0] d; } dq_t;
    dq_t dqq[$];
    logic [XW-1:0] dpl[$];           // command beats received
    int nerr_beat = 0;
    always @(posedge clk)
        if (!rst_n) begin
            dq_valid <= 1'b0;
            dpl.delete();
        end else begin
            if (db_valid && db_ready && db_addr[3] == 1'b0) sq_tail[(db_addr - DBA) >> 4] = db_data;
            if (dp_valid) begin dpl.push_back(dp_data); if (dp_err) nerr_beat++; end
            if (dq_valid && dq_ready) void'(dqq.pop_front());
            if (dqq.size() != 0 && !(dq_valid && dq_ready && dqq.size() == 0)) begin
                dq_valid <= 1'b1; dq_write <= dqq[0].w; dq_addr <= dqq[0].a; dq_len <= dqq[0].l;
                dq_src <= dqq[0].s; dq_wdata <= dqq[0].d;
            end else dq_valid <= 1'b0;
        end

    // ---- memory face: record lines (write A, then write B), decoded per core ----------------------------------------
    typedef struct { logic [2*RW-1:0] r; bit two; longint t; logic [LAW-1:0] ln; } rc_t;
    rc_t recs [CORES][$];
    logic [XW-1:0] ln_a;
    int  mw_p = 100, nlines = 0;
    bit  ln_seen [CORES];            // the first record line of a core after its det_done (B-113)
    logic [LAW-1:0] ln_first [CORES];
    always @(posedge clk)
        if (!rst_n) mw_ready <= 1'b1;
        else begin
            if (mw_valid && mw_ready) begin
                if (!mw_be[IAU2_REC_CDW0_LSB / 8]) ln_a = mw_data;          // write A: all but position 0's bytes 8-15
                else begin                                                   // write B: the line is present
                    int c;
                    logic [XW-1:0] ln;
                    ln = ln_a;
                    for (int b = 0; b < XW / 8; b++) if (mw_be[b]) ln[b*8 +: 8] = mw_data[b*8 +: 8];
                    c = (mw_line >> REC_SH) - 1;
                    nlines++;
                    if (!ln_seen[c]) begin ln_first[c] = mw_line; ln_seen[c] = 1'b1; end
                    for (int j = 0; j < XW / RW; j++) begin
                        logic [FLW-1:0] f;
                        f = ln[j*RW + IAU2_REC_FLAGS_LSB +: FLW] & ~IAU2_RF_LAP;
                        if (!(f & IAU2_RF_VALID)) continue;
                        if (f & IAU2_RF_EXC) begin
                            recs[c].push_back('{{ln[(j+1)*RW +: RW], ln[j*RW +: RW]}, 1'b1, cyc_n, mw_line}); j++;
                        end else if (!(f & IAU2_RF_FETCHED)) recs[c].push_back('{{RW'(0), ln[j*RW +: RW]}, 1'b0, cyc_n, mw_line});
                    end
                end
            end
            mw_ready <= rnd(mw_p);
        end

    // ---- observation: allocations, appends, frees, control entries, CANCEL, ticks, counters ------------------------
    typedef struct { int s; int c; int q; logic [IAU2_RET_CB_ARG_W-1:0] arg; logic [IAU2_RET_CB_IDX_W-1:0] cbi; int d; longint t;
                     logic [TKW-1:0] stamp; } al_t;
    al_t  amap [SLOTS];
    bit   iu [SLOTS];
    int   appc [NQ];
    al_t  alog[$];
    logic [CEW-1:0] cel[$];          // control entries pushed and not yet popped by ctl
    logic [SW-1:0]  cnl[$];          // CANCEL pushes not yet ended by an ABORT op
    longint tke[$];                  // cycle of every tick edge
    int  nto = 0, nqi = 0, novr = 0, nstale = 0, nbusy = 0, nlate = 0, nqrel = 0, nfree = 0, nceq = 0, nxstale = 0;
    int  nop_rt = 0, nop_gu = 0, nop_ab = 0, nans = 0, nabx = 0;   // checker class counts (ctl_check_counts)
    int  nwans = 0, nwrec = 0, wk_next = 0, wk_cnt = 0;            // walk answers, walk records; the running walk
    int  wk_form[$];                 // per walk command the program sent: 0 reset form, 1 dead GIVEUP_ALL, 2 other
    longint kill_t = -1;             // the S2 cycle of a squashed op (B-155)
    int  nswp = 0, nsw_tmo = 0, ntmo_rec = 0, napp_slot [SLOTS];
    longint swp_g[$];                // cycles of SWP grants (shown in S0)
    longint ctl_g = -10;             // cycle of the last CTL grant
    logic [SW-1:0] ord_sh [NQ*POS];  // ORDER memory shadow (intake's writes)
    int  annc [NQ];                  // announced per queue (doorbell pushes)
    int  nrq [4] = '{0, 0, 0, 0}, nqr = 0, ndd [CORES], nddt = 0, nmk = 0, nkill = 0, nwko = 0, norph = 0;
    int  nint_wk = 0, nswp_wk = 0;   // INT and SWP grants while a walk runs (interleaving)
    int  nrqf = 0;                   // walk requeue SLOT offers not taken (the op retries)
    int  nfl_last = 0;               // walk ops of the last slot that retried
    int  nrst_w = 0, nup_w = 0;      // cycles a requeue RESET / UP was offered and not taken (B-128: held)
    typedef struct { int q; int p; } qp_t;
    qp_t qpos [SLOTS];               // queue and cumulative position of the slot's last append
    int  mkd_t = -1;                 // the drive of the last mark-waiting ORDER read
    logic [SW-1:0] mks_t;            // and the slot it read
    logic [OAW-1:0] orc_a;
    bit  orc_rd = 1'b0;
    always @(posedge clk)
        if (rst_n) begin
            if (take_v) begin
                `CHECK(!iu[al_slot], "a slot is never allocated twice")
                iu[al_slot] = 1'b1;
                amap[al_slot] = '{al_slot, take_core, app_q, al_ret[IAU2_RET_CB_ARG_LSB +: IAU2_RET_CB_ARG_W],
                                  al_ret[IAU2_RET_CB_IDX_LSB +: IAU2_RET_CB_IDX_W],
                                  al_st[SBW +: DW], cyc_n, al_st[IAU2_ST_TICK_LSB +: TKW]};
                alog.push_back(amap[al_slot]);
                `CHECK(al_st[IAU2_ST_TICK_LSB +: TKW] == tick, "B-120 an admitted slot is stamped with the current tick")
            end
            if (app_v) begin qpos[ow_slot] = '{app_q, appc[app_q]}; appc[app_q]++; napp_slot[ow_slot]++; end
            if (cmpset_v) appc[cmpset_q] = cmpset_val;
            if (rst2_v) for (int k = 0; k < QPD; k++) begin appc[rst2_d * QPD + k] = 0; annc[rst2_d * QPD + k] = 0; end
            if (ann_v) annc[ann_q] = appc[ann_q];
            if (ow_v && !ph_rd) ord_sh[ow_addr] = ow_slot;
            if (orc_rd) begin
                `CHECK(or_rdata == ord_sh[orc_a], "B-130 a mark-waiting read returns the slot intake wrote at that position")
                mks_t = or_rdata; orc_rd = 1'b0;
            end
            if (orc_v && orc_gnt) begin orc_a = orc_addr; mkd_t = (orc_addr >> PW) / QPD; orc_rd = 1'b1;
                `CHECK((int'(orc_addr[PW-1:0]) - annc[orc_addr >> PW] % POS + POS) % POS < appc[orc_addr >> PW] - annc[orc_addr >> PW],
                       "B-064, B-130 mark-waiting reads only unannounced positions") end
            if (rq_valid && rq_ready) nrq[rq_data[IAU2_RQ_KIND_LSB +: IAU2_RQ_KIND_W]]++;
            if (qr_v) nqr++;
            if (det_done_v) begin ndd[det_done_core]++; nddt++; ln_seen[det_done_core] = 1'b0; end
            if (u_ct.xs_q == u_ct.X_WK && sup_gnt[INT]) nint_wk++;
            if (u_ct.xs_q == u_ct.X_WK && sup_gnt[SWP]) nswp_wk++;
            if (u_ct.xs_q == u_ct.X_WK && rq_valid && !rq_ready) nrqf++;
            if (u_ct.xs_q == u_ct.X_RST && rq_valid && !rq_ready) nrst_w++;
            if (u_ct.xs_q == u_ct.X_UP && rq_valid && !rq_ready) nup_w++;
            if (free_v) begin iu[free_slot] = 1'b0; nfree++; if (free_qrel) nqrel++; end
            if (ce_valid && ce_ready) begin cel.push_back(ce_data); nceq++; end
            if (cn_valid && cn_ready) cnl.push_back(cn_slot);
            if (inc_timeouts) nto++;
            if (q_inc) nqi++;
            if (inc_overrun) novr++;
            if (inc_stale) nstale++;
            if (inc_busy) nbusy++;
            if (inc_late) nlate++;
            if (sup_gnt[SWP]) begin
                `CHECK(swp_g.size() == 0 || cyc_n - swp_g[swp_g.size() - 1] >= 4,
                       "B-155 one SWP op in flight: no younger op to squash")
                swp_g.push_back(cyc_n);
            end
            if (sup_gnt[CTL]) begin
                `CHECK(cyc_n - ctl_g >= 4 || u_ct.xs_q == u_ct.X_WK, "B-155 one CTL op in flight outside a walk")
                ctl_g = cyc_n;
            end
        end
    logic [TKW-1:0] tick_p = '0;
    longint wk_t0 = 0, wk_len = 0;   // cycles the last walk took (X_WK)
    logic [3:0] xs_p = '0;
    always @(posedge clk) begin
        if (rst_n && u_ct.xs_q == u_ct.X_WK && xs_p != u_ct.X_WK) wk_t0 = cyc_n;
        if (rst_n && u_ct.xs_q != u_ct.X_WK && xs_p == u_ct.X_WK) wk_len = cyc_n - wk_t0;
        xs_p <= u_ct.xs_q;
        if (rst_n && tick != tick_p) tke.push_back(cyc_n);
        tick_p <= tick;
    end

    // ---- reference checker: every SWP and CTL S2 answer and record (B-119, B-123..B-125, B-135, B-136) -----------
    function automatic logic [2*RW-1:0] xrec(int s, logic [IAU2_EXC_KIND_W-1:0] kind, logic [IAU2_REC_STATUS_W-1:0] sts,
                                           logic [IAU2_REC_CDW0_W-1:0] cdw0, int ncs, int tos);
        logic [2*RW-1:0] r;
        r = '0;
        r[IAU2_REC_CB_ARG_LSB +: IAU2_REC_CB_ARG_W] = amap[s].arg;
        r[IAU2_REC_CDW0_LSB +: IAU2_REC_CDW0_W] = cdw0;
        r[IAU2_REC_STATUS_LSB +: IAU2_REC_STATUS_W] = sts;
        r[IAU2_REC_CB_IDX_LSB +: IAU2_REC_CB_IDX_W] = amap[s].cbi;
        r[IAU2_REC_FLAGS_LSB +: FLW] = IAU2_RF_VALID | (kind != 0 ? IAU2_RF_EXC : FLW'(0));
        if (kind != 0) begin
            r[RW + IAU2_EXC_SLOT_LSB +: IAU2_EXC_SLOT_W] = s;
            r[RW + IAU2_EXC_KIND_LSB +: IAU2_EXC_KIND_W] = kind;
            r[RW + IAU2_EXC_DRIVE_LSB +: IAU2_EXC_DRIVE_W] = amap[s].d;
            r[RW + IAU2_EXC_NOTICES_LSB +: IAU2_EXC_NOTICES_W] = ncs;
            r[RW + IAU2_EXC_TIMEOUTS_LSB +: IAU2_EXC_TIMEOUTS_W] = tos;
        end
        return r;
    endfunction
    function automatic int sat1(int v); return v + (v != NMAX); endfunction
    always @(posedge clk) begin
        if (rst_n && s2_v && (s2_cl == SWP || s2_cl == CTL)) begin
            int s, core;
            logic [SBW-1:0] sb, nb;
            logic [STW-1:0] stn;
            bit tmo, dt, wr, fr, rec, two;
            logic [2*RW-1:0] r;
            s = s2_slot;
            sb = s2_st[SBW-1:0];
            core = amap[s].c;
            dt = det[core];
            stn = s2_st; wr = 0; fr = 0; rec = 0; two = 0; r = '0;
            if (s2_inuse) `CHECK(s2_ret[IAU2_RET_BITS +: CW] == core && s2_ret[IAU2_RET_CB_ARG_LSB +: IAU2_RET_CB_ARG_W] == amap[s].arg,
                                 "the S2 return word is the slot's allocation")
            if (s2_cl == SWP) begin
                nswp++;
                tmo = s2_inuse && !(sb & (PK | CB)) && TKW'(tick - sb[IAU2_ST_TICK_LSB +: TKW]) >= 2;   // B-119
                if (tmo && dt) begin wr = 1; stn[SBW-1:0] = sb | CB; norph++; end
                else if (tmo) begin
                    rec = 1; two = 1; wr = lo_ready; nsw_tmo++;
                    stn[SBW-1:0] = sb | PK | NT | OT;
                    stn[STX + IAU2_STX_PEND_LSB] = 1'b1;
                    stn[STX + IAU2_STX_NOTICED_LSB +: NTW] = s2_st[STX + IAU2_STX_NOTICED_LSB +: NTW] + 1'b1;
                    stn[STX + IAU2_STX_NOTICES_LSB +: NCW] = sat1(s2_st[STX + IAU2_STX_NOTICES_LSB +: NCW]);
                    stn[STX + IAU2_STX_TIMEOUTS_LSB +: TOW] = sat1(s2_st[STX + IAU2_STX_TIMEOUTS_LSB +: TOW]);
                    r = xrec(s, IAU2_X_TIMEOUT, '0, '0, stn[STX + IAU2_STX_NOTICES_LSB +: NCW],
                             stn[STX + IAU2_STX_TIMEOUTS_LSB +: TOW]);
                end
                `CHECK(!swp_s2_free, "B-119 the sweep never frees")
                `CHECK(swp_s2_wr == wr && (!wr || swp_s2_st == stn),
                       $sformatf("B-119 SWP answer slot %0d st %h tick %0d det %0d: wr %0d st %h, expected %0d %h",
                                 s, sb, tick, dt, swp_s2_wr, swp_s2_st, wr, stn))
            end else begin
                logic [CEW-1:0] e;
                logic [IAU2_CE_OP_W-1:0] op;
                bit g, rt, gu, ab, dd, ra, ga, dtc, sd, ntc, cbb, out, prk, wt, wk, mk, kl, tg, rf, df, rq, cnt, fl;
                logic [15:0] ests;
                `CHECK(cel.size() != 0, "B-122 a CTL op runs only for an entry in the control queue")
                e = cel[0];
                op = e[IAU2_CE_OP_LSB +: IAU2_CE_OP_W];
                rt = op == IAU2_OP_RETRY[IAU2_CE_OP_W-1:0]; gu = op == IAU2_OP_GIVEUP[IAU2_CE_OP_W-1:0]; ab = op == IAU2_OP_ABORT[IAU2_CE_OP_W-1:0];
                dd = op == IAU2_OP_DRIVE_DOWN[IAU2_CE_OP_W-1:0]; ra = op == IAU2_OP_DRIVE_RETRY_ALL[IAU2_CE_OP_W-1:0];
                ga = op == IAU2_OP_DRIVE_GIVEUP_ALL[IAU2_CE_OP_W-1:0]; dtc = op == IAU2_OP_DETACH[IAU2_CE_OP_W-1:0];
                sd = op == IAU2_OP_SHUTDOWN[IAU2_CE_OP_W-1:0];
                ntc = sb[IAU2_ST_NOTICE_LSB]; cbb = sb[IAU2_ST_CB_LSB]; out = sb[IAU2_ST_OUT_LSB];
                prk = sb[IAU2_ST_PARKED_LSB]; wt = sb[IAU2_ST_WAIT_LSB];
                ests = e[IAU2_CE_STATUS_LSB +: IAU2_CE_STATUS_W];
                wk = dd | ra | ga | dtc | sd;
                mk = wk && u_ct.xs_q != u_ct.X_WK;      // a mark-waiting op (before the walk of GIVEUP_ALL dead, SHUTDOWN)
                kl = cyc_n == kill_t;                    // B-155: the younger op of a retried walk op
                rq = 0; cnt = 0;
                if (kl) begin
                    nkill++;
                    `CHECK(wk && !mk, "B-155 only a walk squashes")
                end else if (rt || gu) begin
                    `CHECK(s == e[IAU2_CE_N_LSB +: SW], "B-122 the RETRY / GIVEUP op names the entry's slot")
                    g = s2_inuse && ntc && s2_st[STX + IAU2_STX_NOTICED_LSB +: NTW] == e[IAU2_CE_EP_LSB +: NTW];
                    if (!g) nxstale++;
                    if (g && cbb && out) begin wr = 1; stn[SBW-1:0] = (sb & (TK | PL)) | CB; end
                    else if (g && cbb) fr = 1;
                    else if (g && rt) begin wr = 1; stn[SBW-1:0] = (sb & PL) | (SBW'(tick) << IAU2_ST_TICK_LSB); end
                    else if (g) begin
                        rec = !dt;
                        r = xrec(s, '0, ests, e[IAU2_CE_ARG_LSB +: IAU2_REC_CDW0_W], 0, 0);
                        if (out) begin wr = 1; stn[SBW-1:0] = (sb & (TK | PL)) | CB; end else fr = 1;
                    end
                end else if (ab) begin
                    `CHECK(cnl.size() != 0 && s == cnl[0], "B-125, B-138 the ABORT op names the next CANCEL entry")
                    if (s2_inuse) begin
                        rec = !cbb && !dt; two = 1;
                        r = xrec(s, IAU2_X_ABORTED, IAU2_STATUS_ABORTED_BY_REQUEST, '0, 0, 0);
                        if (ntc) begin wr = 1; stn[SBW-1:0] = (sb & ~(OT | WT)) | CB; end else fr = 1;
                    end
                end else if (mk) begin                   // B-130, B-132 mark-waiting: WAIT on an in-use slot of the drive
                    nmk++;
                    `CHECK(s == mks_t && mkd_t >= 0, "B-130 the mark op names the slot read from the ORDER position")
                    if (s2_inuse && amap[s].d == mkd_t && !cbb) begin wr = 1; stn[SBW-1:0] = sb | WT; end
                end else begin                           // a walk op (B-126, B-128..B-133)
                    nwko++;
                    `CHECK(s == wk_next, $sformatf("B-133 the walk visits slots ascending: %0d, expected %0d", s, wk_next))
                    tg = s2_inuse && (dtc ? core == e[IAU2_CE_BITS +: CW] : sd || amap[s].d == e[IAU2_CE_DRIVE_LSB +: IAU2_CE_DRIVE_W]);
                    `CHECK(wk_form.size() != 0, "the program named the walk's form")
                    rf = (ra || ga) && wk_form[0] == 0;
                    df = (ga && wk_form[0] == 1) || sd;
                    if (tg && dd && !prk && !cbb) begin wr = 1; stn[SBW-1:0] = sb | PK; cnt = 1; end
                    if (tg && dtc) begin
                        if (ntc && !out) fr = 1;
                        else if (!(cbb && !ntc)) begin wr = 1; stn[SBW-1:0] = (sb & ~(NT | OT)) | CB; end
                    end
                    if (tg && rf && cbb) begin if (ntc) begin wr = 1; stn[SBW-1:0] = (sb & ~(OT | WT)) | CB; end else fr = 1; end
                    else if (tg && rf && ra) begin
                        rq = 1; cnt = 1; wr = 1;
                        stn[SBW-1:0] = ntc ? sb | OT : (sb & PL) | (SBW'(tick) << IAU2_ST_TICK_LSB);
                    end else if (tg && rf && ga) begin
                        rec = !dt; two = 1; cnt = 1;
                        r = xrec(s, IAU2_X_ABORTED, ests, '0, 0, 0);
                        if (ntc) begin wr = 1; stn[SBW-1:0] = (sb & ~(OT | WT)) | CB; end else fr = 1;
                    end
                    if (tg && df && !cbb) begin
                        rec = !dt; two = sd; cnt = 1;
                        r = xrec(s, sd ? IAU2_X_ABORTED : 8'(0), ests, '0, 0, 0);
                        if (wt && ntc) begin wr = 1; stn[SBW-1:0] = (sb & ~(OT | WT)) | CB; end
                        else if (wt) fr = 1;
                        else if (ntc) begin wr = 1; stn[SBW-1:0] = sb | CB; end
                        else begin wr = 1; stn[SBW-1:0] = (sb & (TK | PL)) | CB; end
                    end
                    `CHECK(rq_valid == rq && (!rq || (rq_data[IAU2_RQ_KIND_LSB +: IAU2_RQ_KIND_W] == IAU2_RQK_SLOT &&
                           rq_data[IAU2_RQ_BITS + DW +: SW] == s && rq_data[IAU2_RQ_BITS +: DW] == amap[s].d)),
                           "B-129 a RETRY_ALL walk op offers one requeue SLOT for its slot")
                end
                fl = (rec && !lo_ready) || (rq && !rq_ready);
                if (fl) begin wr = 0; fr = 0; end                        // not taken: the op again
                else if (!kl) begin
                    if (rt) nop_rt++;
                    if (gu) nop_gu++;
                    if (ab) nop_ab++;
                    if (ab && rec) nabx++;
                    if (wk && !mk) begin
                        wk_cnt += cnt;
                        if (rec) nwrec++;
                        wk_next = s + 1;
                    end
                end
                if (fl && sup_gnt[CTL]) kill_t = cyc_n + 2;
                if (fl && wk && !mk && !kl && s == SLOTS - 1) nfl_last++;
                if (ab && !fl && cnl.size() != 0) void'(cnl.pop_front());
                if (kl) `CHECK(!ctl_s2_wr && !ctl_s2_free && !lo_s2 && !rq_valid, "B-155 a squashed op has no effect")
                else `CHECK(ctl_s2_wr == wr && ctl_s2_free == fr && (!wr || ctl_s2_st == stn),
                       $sformatf("B-123..B-133 CTL answer op %0d slot %0d st %h: wr %0d fr %0d st %h, expected %0d %0d %h",
                                 op, s, sb, ctl_s2_wr, ctl_s2_free, ctl_s2_st, wr, fr, stn))
            end
            `CHECK((lo_valid && lo_s2) == rec, $sformatf("B-137 an S2 record in the S2 cycle (cl %0d slot %0d)", s2_cl, s))
            if (rec) begin
                `CHECK(lo_core == core && lo_two == two && lo_rec[RW-1:0] == r[RW-1:0] && (!two || lo_rec == r),
                       $sformatf("B-119, B-124, B-125 record: %h, expected %h", lo_rec, r))
                if (s2_cl == SWP && lo_ready) ntmo_rec++;
            end
        end
        if (rst_n && lo_valid && !lo_s2 && lo_ready) begin
            logic [IAU2_CE_OP_W-1:0] op;
            nans++;
            op = cel[0][IAU2_CE_OP_LSB +: IAU2_CE_OP_W];
            if (op != IAU2_OP_ABORT[IAU2_CE_OP_W-1:0]) begin
                nwans++;
                `CHECK(lo_rec[IAU2_REC_CDW0_LSB +: IAU2_REC_CDW0_W] == wk_cnt, $sformatf(
                       "B-126..B-132 answer cdw0 %0d = the IOs the walk counted %0d", lo_rec[IAU2_REC_CDW0_LSB +: IAU2_REC_CDW0_W], wk_cnt))
            end
        end
        if (rst_n && u_ct.x_pop) begin
            `CHECK(cel.size() != 0, "B-122 ctl pops an entry intake pushed")
            if (cel[0][IAU2_CE_OP_LSB +: IAU2_CE_OP_W] >= IAU2_OP_DRIVE_DOWN[IAU2_CE_OP_W-1:0]) begin
                `CHECK(wk_form.size() != 0, "a walk command ends")
                void'(wk_form.pop_front());
            end
            void'(cel.pop_front());
            wk_next = 0; wk_cnt = 0;
        end
    end
    // every client's free (B-135, B-136) is checked by iau2_store_sva (a_ntc_free, a_q_free)
    // ---- program helpers ---------------------------------------------------------------------------------------
    task automatic cyc(int n = 1); repeat (n) @(negedge clk); endtask
    `define WAIT(cond, max, what) begin int w_; w_ = 0; while (!(cond)) begin cyc(); w_++; if (w_ > (max)) $fatal(1, "TIMEOUT %s (%m) cyc=%0d", what, cyc_n); end end
    task automatic do_reset();
        cyc();
        rst_n = 1'b0;
        tick_cyc = '0; db_ready = 1'b1; mw_p = 100; ld_q = 1'b0; rq_stall = 1'b0;
        for (int c = 0; c < CORES; c++) begin fq[c].delete(); fnum[c] = 0; fdef[c] = 1'b0; recs[c].delete(); end
        for (int s = 0; s < SLOTS; s++) begin iu[s] = 1'b0; napp_slot[s] = 0; rd_cnt[s] = 0; end
        for (int q = 0; q < NQ; q++) begin appc[q] = 0; sq_tail[q] = 0; sq_head[q] = 0; end
        alog.delete(); cel.delete(); cnl.delete(); dqq.delete(); tke.delete(); swp_g.delete(); wk_form.delete();
        for (int q = 0; q < NQ; q++) annc[q] = 0;
        kill_t = -1; wk_next = 0; wk_cnt = 0; mkd_t = -1; orc_rd = 1'b0; rereg = '0; qst_c = 1'b1;
        cyc(8);
        rst_n = 1'b1;
        cyc(2);
    endtask
    task automatic attach(int d);
        att_drive = d; att_v = 1'b1;
        cyc();
        att_v = 1'b0;
        cyc();
        for (int k = 0; k < QPD; k++) begin
            qst_q = d * QPD + k; qst_v = 1'b1;
            cyc();
            qst_v = 1'b0;
            cyc();
        end
    endtask
    // an IO descriptor of core c to drive d; returns its slot once allocated
    task automatic submit(int c, int d, logic [63:0] arg, output int s);
        int n0;
        n0 = alog.size();
        push(c, dsc(IAU2_OP_READ, d, 1, 64'(arg) << 3, 64'h4000_0000 + (64'(arg) << 12), arg, arg % 200));
        `WAIT(alog.size() > n0, 2000, "admission")
        s = alog[n0].s;
        `CHECK(alog.size() == n0 + 1 && alog[n0].arg == arg && alog[n0].c == c, "the IO was admitted")
    endtask
    // the drive reads every entry announced to queue q since its last read (SQ tail doorbell), one beat per entry
    int fq_of [SLOTS];               // queue the drive last read the slot's command from
    int rd_cnt [SLOTS];              // reads of the slot's command not yet consumed by fetch_s
    logic [XW-1:0] rcmd [SLOTS];     // the last command beat read for the slot
    task automatic read_q(int q, output logic [XW-1:0] beats[$]);
        int n, p;
        beats.delete();
        n = (sq_tail[q] - sq_head[q] + POS) % POS;
        p = sq_head[q];
        for (int i = 0; i < n; i++) begin
            dpl.delete();
            dqq.push_back('{1'b0, IAU2_WIN_SQ + ((64'(q) << IAU2_WIN_POS_LOG2 | 64'((p + i) % POS)) << IAU2_WIN_SQ_ESZ_LOG2),
                           1 << IAU2_WIN_SQ_ESZ_LOG2, q >> QSH, '0});
            `WAIT(dpl.size() == 1, 400, "SQ read beat")
            beats.push_back(dpl[0]);
            fq_of[dpl[0][IAU2_NVC_CID_LSB +: IAU2_NVC_CID_W]] = q;
            rd_cnt[dpl[0][IAU2_NVC_CID_LSB +: IAU2_NVC_CID_W]]++;
            rcmd[dpl[0][IAU2_NVC_CID_LSB +: IAU2_NVC_CID_W]] = dpl[0];
        end
        sq_head[q] = (p + n) % POS;
    endtask
    // wait until slot s is announced on a queue of its drive; the drive reads it (and every entry before it)
    task automatic fetch_s(int s, output logic [XW-1:0] cmd);
        logic [XW-1:0] bt[$];
        for (int w = 0; w < 800 && rd_cnt[s] == 0; w++) begin
            for (int k = 0; k < QPD; k++)
                if (sq_tail[amap[s].d * QPD + k] != sq_head[amap[s].d * QPD + k]) read_q(amap[s].d * QPD + k, bt);
            if (rd_cnt[s] == 0) cyc();
        end
        `CHECK(rd_cnt[s] != 0, $sformatf("slot %0d was announced to its drive and read", s))
        rd_cnt[s]--;
        cmd = rcmd[s];
    endtask
    task automatic complete(int s, logic [7:0] sc = 8'h0, logic [31:0] cdw0 = 32'h0);
        logic [CQB-1:0] e;
        int q;
        q = fq_of[s];                // the drive completes on the queue it read the command from
        e = '0;
        e[IAU2_CQE_CDW0_LSB +: IAU2_CQE_CDW0_W] = cdw0;
        e[IAU2_CQE_SQHD_LSB +: IAU2_CQE_SQHD_W] = sq_head[q];
        e[IAU2_CQE_SQID_LSB +: IAU2_CQE_SQID_W] = q + 1;
        e[IAU2_CQE_CID_LSB +: IAU2_CQE_CID_W] = s;
        e[IAU2_CQE_SC_LSB +: IAU2_CQE_SC_W] = sc;
        e[IAU2_CQE_P_LSB] = 1'b1;
        dqq.push_back('{1'b1, IAU2_WIN_CQ + ((64'(q) << IAU2_WIN_POS_LOG2) << IAU2_WIN_CQ_ESZ_LOG2), CQB / 8, q >> QSH, e});
        `WAIT(dqq.size() == 0 && !dq_valid, 200, "CQ write")
    endtask
    function automatic logic [IAU2_REC_STATUS_W-1:0] cqst(logic [IAU2_CQE_SC_W-1:0] sc); return iau2_status(sc, 1'b0); endfunction
    task automatic ctl_desc(int c, logic [7:0] op, int d, logic [63:0] lba, logic [15:0] sts = 0,
                            logic [63:0] bufa = 0, logic [63:0] arg = 0, int cbi = 9);
        logic [DBW-1:0] x;
        x = dsc(op, d, 1, lba, bufa, arg, cbi);
        x[IAU2_DESC_COUNT_LSB +: IAU2_DESC_COUNT_W] = sts;            // GIVEUP: the record's status (w0 24-39)
        push(c, x);
    endtask
    task automatic get_rec(int c, output rc_t r, input int max = 4000);
        `WAIT(recs[c].size() != 0, max, $sformatf("a record of core %0d", c))
        r = recs[c].pop_front();
    endtask
    function automatic logic [7:0] fl(rc_t r); return r.r[IAU2_REC_FLAGS_LSB +: FLW] & ~IAU2_RF_LAP; endfunction
    function automatic int fld(rc_t r, int lsb, int w); return int'((r.r >> lsb) & ({(2*RW){1'b1}} >> (2*RW - w))); endfunction
    task automatic exp_exc(int c, int s, logic [IAU2_EXC_KIND_W-1:0] kind, int ncs, int tos,
                           logic [IAU2_REC_STATUS_W-1:0] sts, output rc_t r);
        get_rec(c, r);
        `CHECK(r.two && fl(r) == (IAU2_RF_VALID | IAU2_RF_EXC) && fld(r, RW + IAU2_EXC_KIND_LSB, IAU2_EXC_KIND_W) == kind &&
               fld(r, RW + IAU2_EXC_SLOT_LSB, IAU2_EXC_SLOT_W) == s &&
               fld(r, RW + IAU2_EXC_NOTICES_LSB, IAU2_EXC_NOTICES_W) == ncs &&
               fld(r, RW + IAU2_EXC_TIMEOUTS_LSB, IAU2_EXC_TIMEOUTS_W) == tos &&
               fld(r, RW + IAU2_EXC_DRIVE_LSB, IAU2_EXC_DRIVE_W) == amap[s].d &&
               fld(r, IAU2_REC_STATUS_LSB, IAU2_REC_STATUS_W) == sts &&
               r.r[IAU2_REC_CB_ARG_LSB +: IAU2_REC_CB_ARG_W] == amap[s].arg &&
               fld(r, IAU2_REC_CB_IDX_LSB, IAU2_REC_CB_IDX_W) == amap[s].cbi,
               $sformatf("exception record: kind %0d slot %0d notices %0d timeouts %0d status %h (got %h)",
                         kind, s, ncs, tos, sts, r.r))
    endtask
    task automatic exp_plain(int c, logic [IAU2_REC_CB_ARG_W-1:0] arg, logic [IAU2_REC_CB_IDX_W-1:0] cbi,
                             logic [IAU2_REC_CDW0_W-1:0] cdw0, logic [IAU2_REC_STATUS_W-1:0] sts, string m);
        rc_t r;
        get_rec(c, r);
        `CHECK(!r.two && fl(r) == IAU2_RF_VALID && r.r[IAU2_REC_CB_ARG_LSB +: IAU2_REC_CB_ARG_W] == arg &&
               fld(r, IAU2_REC_CB_IDX_LSB, IAU2_REC_CB_IDX_W) == cbi && r.r[IAU2_REC_CDW0_LSB +: IAU2_REC_CDW0_W] == cdw0 &&
               fld(r, IAU2_REC_STATUS_LSB, IAU2_REC_STATUS_W) == sts, $sformatf("%s: plain record arg %h cdw0 %h status %h (got %h)",
                                                                 m, arg, cdw0, sts, r.r))
    endtask
    task automatic idle(int n = 40); cyc(n); endtask
    function automatic bit fq_empty();
        for (int c = 0; c < CORES; c++) if (fq[c].size() != 0) return 1'b0;
        return 1'b1;
    endfunction
    task automatic quiet();         // nothing in flight: fetch queues empty, control queue empty, no op pending
        `WAIT(cel.size() == 0 && !u_ct.ans_q && u_ct.xs_q == 0 && !ds_v && fq_empty() && !u_in.i_v_q && !u_in.a_v_q &&
              !fn_valid && !u_cp.fin_req && dqq.size() == 0, 20000, "quiet")
        cyc(30);
    endtask
    function automatic int slot_of(int c, logic [63:0] arg);
        for (int k = 0; k < SLOTS; k++) if (iu[k] && amap[k].c == c && amap[k].arg == arg) return k;
        return -1;
    endfunction

    `include "ct_prog.svh"
endmodule

module tb_iau2_ctl;
    logic clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, checks;

    ct_world #(.SLOTS(16384), .NQ(64), .QPD(2), .CORES(16), .POS(512), .GUAR(256), .REC_LINES(4096), .PROG(0))
        u_must (.clk(clk));
    ct_world #(.SLOTS(64), .NQ(4), .QPD(2), .CORES(2), .POS(8), .GUAR(8), .REC_LINES(64), .PROG(1)) u_mid (.clk(clk));
    ct_world #(.SLOTS(4), .NQ(2), .QPD(2), .CORES(2), .POS(4), .GUAR(1), .REC_LINES(8), .PROG(2)) u_small (.clk(clk));

    initial begin
        `TB_BEGIN
        #1 wait (u_must.done && u_mid.done && u_small.done);
        checks = u_must.checks + u_mid.checks + u_small.checks;
        `TB_END("iau2_ctl")
    end
endmodule
