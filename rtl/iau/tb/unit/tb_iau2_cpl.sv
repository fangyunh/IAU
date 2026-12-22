// Unit tb of iau2_cpl (plan Task 12): iau2_cpl with the real iau2_store (SUP: FIN is cpl; RET, ST, in-use, S3 free
// events), iau2_slots (free list, per-core and pool counts), iau2_qtable (completed, sq_head, strays, cpl_busy into
// the CQ head rule) and iau2_responder (the drive face's CQ-write routing into cw, foreign requesters dropped); tb
// models of intake (allocation with any state word, appends and announces), recw (fn_ready back-pressure; records
// checked), ctl (det levels), INT / CTL / SWP SUP contention, the SSD (CQ writes held under back-pressure like the
// dq skid output) and regs (dropped, late, bad_drive_req, quarantine-release counts).
// Expected values come from spec 3d steps 1-7, D-035, D-038, D-039, D-042, design.md B-094..B-103 and section 6
// (cw accept to S2 4 (+a) cycles, one completion per 2 cycles) and the layout constants; never from the RTL or the C
// model. Each processed entry (cu_v) is checked against the model's slot state at that cycle: cu fields, record,
// state write and free (the store's S3 one cycle later), counters; a refused record must be the oldest entry's.
// Worlds: must (directed tests, rate, pool, concurrent random with contention) and small (random batches naming any
// slot, allocations quiesced while completions run).
// Timing: models act at the posedge on the values before it (NBA); the program acts at the negedge.
`timescale 1ns/1ps
`default_nettype none
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */
/* verilator lint_off SELRANGE */

`include "tb_common.svh"

module cp_world #(
    parameter integer SLOTS = 16384,
    parameter integer NQ    = 64,
    parameter integer QPD   = 2,
    parameter integer POS   = 512,
    parameter integer CORES = 16,
    parameter integer GUAR  = 256,
    parameter integer PROG  = 0,       // 0 must program, 1 small program
    parameter integer NRAND = 0        // random iterations (must) or batches (small)
) (
    input logic clk
);
    `include "iau2_defs.vh"
    localparam integer ND = NQ / QPD, SW = $clog2(SLOTS), CW = (CORES > 1) ? $clog2(CORES) : 1;
    localparam integer DW = (ND > 1) ? $clog2(ND) : 1, QW = (NQ > 1) ? $clog2(NQ) : 1, PW = $clog2(POS);
    localparam integer QSH = (QPD > 1) ? $clog2(QPD) : 0;
    localparam integer RETW = IAU2_RET_BITS + CW, STX = IAU2_ST_BITS + DW, STW = STX + IAU2_STX_BITS;
    localparam integer CMDW = IAU2_CMD_BITS, XW = IAU2_LINE_W, C = IAU2_QCW, CQB = IAU2_CQE_BITS;
    localparam integer RW = IAU2_REC_BITS, OAW = QW + PW, STSW = IAU2_CQE_STATUS_W, SB = IAU2_CQE_STATUS_LSB;
    localparam int     CM = (1 << C) - 1;
    localparam integer NCL = IAU2_CL_PLR + 1;                              // SUP clients (codes IAU2_CL_*)
    localparam integer FIN = IAU2_CL_FIN, INT = IAU2_CL_INT, CTL = IAU2_CL_CTL, SWP = IAU2_CL_SWP, PLR = IAU2_CL_PLR;
    localparam integer CQE = IAU2_WIN_CQ_ESZ_LOG2, WPL = IAU2_WIN_POS_LOG2;
    localparam integer NTW = IAU2_STX_NOTICED_W, NCW = IAU2_STX_NOTICES_W, TOW = IAU2_STX_TIMEOUTS_W;
    localparam int     NMAX = (1 << NCW) - 1, TMAX = (1 << TOW) - 1;       // notice and timeout count saturation
    localparam integer SBW = IAU2_ST_BITS;
    localparam logic [SBW-1:0] PK = 1 << IAU2_ST_PARKED_LSB, PL = 1 << IAU2_ST_POOL_LSB, NT = 1 << IAU2_ST_NOTICE_LSB;
    localparam logic [SBW-1:0] OT = 1 << IAU2_ST_OUT_LSB, CB = 1 << IAU2_ST_CB_LSB, WT = 1 << IAU2_ST_WAIT_LSB;
    localparam logic [SBW-1:0] TK = ((1 << IAU2_ST_TICK_W) - 1) << IAU2_ST_TICK_LSB;

    integer checks = 0;
    logic   done = 1'b0;
    longint cyc_n = 0;
    always @(posedge clk) cyc_n <= cyc_n + 1;
    // random bits for a field of any width up to 512, built 32 bits at a time (assign to a slice: the high bits truncate)
    function automatic logic [511:0] rfill();
        for (int i = 0; i < 16; i++) rfill[i*32 +: 32] = $urandom;
    endfunction
    function automatic bit rnd(int p); return ($urandom % 100) < p; endfunction

    // ---- wires -----------------------------------------------------------------------------------------------------
    localparam integer NPH = 24;            // allocations in t_basic: more than any phase pattern period (both acceptance phases)
    localparam integer DRAIN_MAX = 400000;  // drain timeout in cycles: a stuck pipeline fails instead of hanging
    logic rst_n = 1'b0, ph_rd;
    // drive face (responder)
    logic dq_valid = 1'b0, dq_write = 1'b1, dq_ready;
    logic [IAU2_ADDR_W-1:0] dq_addr = '0;
    logic [IAU2_DQ_LEN_W-1:0] dq_len = '0;
    logic [IAU2_DQ_SRC_W-1:0] dq_src = '0;
    logic [IAU2_DQ_TAG_W-1:0] dq_tag = '0;
    logic [CQB-1:0] dq_wdata = '0;
    logic dp_valid, dp_last, dp_err;
    logic [XW-1:0] dp_data;
    logic [IAU2_DQ_TAG_W-1:0] dp_tag;
    logic [ND*IAU2_NVC_NSID_W-1:0] drv_nsid = '0;
    logic [ND*IAU2_DCFG_LBA_SHIFT_W-1:0] drv_shift = '0;
    logic [ND-1:0] drv_att;
    logic [QW-1:0] sqr_q, ru_q;
    logic [C-1:0] sqr_ann, sqr_upto, ru_val;
    logic ru_v, orr_v, orr_gnt, cr_v, plr_req, plr_s2_wr, plr_s2_free, inc_bad_req;
    logic [OAW-1:0] orr_addr;
    logic [SW-1:0] or_rdata, cr_slot, plr_slot;
    logic [CMDW-1:0] cr_data;
    // cpl
    logic cw_valid, cw_ready;
    logic [QW-1:0] cw_q;
    logic [CQB-1:0] cw_cqe;
    logic cu_v, cu_ok, cu_stray, fin_req, fin_s2_wr, fin_s2_free, fn_valid, fn_two, inc_dropped, inc_late;
    logic [QW-1:0] cu_q;
    logic [PW-1:0] cu_sqhd;
    logic [NQ-1:0] cpl_busy;
    logic [SW-1:0] fin_slot;
    logic [STW-1:0] fin_s2_st;
    logic [CORES-1:0] det = '0;
    logic [CW-1:0] fn_core;
    logic [2*RW-1:0] fn_rec;
    logic fn_ready;
    // store
    logic al_v = 1'b0, al_ready;
    logic [SW-1:0] al_slot = '0, s2_slot;
    logic [CMDW-1:0] al_cmd = '0;
    logic [RETW-1:0] al_ret = '0, s2_ret;
    logic [STW-1:0] al_st = '0, s2_st;
    logic [NCL-1:0] sup_req, sup_gnt, s2_wr, s2_free;
    logic [NCL*SW-1:0] sup_slot;
    logic [NCL*STW-1:0] s2_stn;
    logic s2_v, s2_inuse;
    logic [$bits(IAU2_CL_FIN)-1:0] s2_cl;
    logic free_v, free_pool, free_qrel;
    logic [SW-1:0] free_slot;
    logic [NTW-1:0] free_noticed;
    logic [CW-1:0] free_core;
    // slots
    logic take_v = 1'b0, take_pool = 1'b0, slot_ok, pool_ok;
    logic [CW-1:0] take_core = '0;
    logic [SW-1:0] slot_next;
    logic [NTW-1:0] slot_noticed;
    logic [CORES-1:0] guar_ok;
    // qtable
    logic [ND*IAU2_DCFG_QUEUES_W-1:0] drv_queues;
    always_comb for (int d = 0; d < ND; d++) drv_queues[d*IAU2_DCFG_QUEUES_W +: IAU2_DCFG_QUEUES_W] = QPD;
    logic att_v = 1'b0, qst_v = 1'b0, app_v = 1'b0, ann_v = 1'b0;
    logic [DW-1:0] att_drive = '0;
    logic [QW-1:0] qst_q = '0, app_q = '0, ann_q = '0;

    iau2_cpl #(.NQ(NQ), .QPD(QPD), .POS(POS), .SLOTS(SLOTS), .CORES(CORES)) u_cp (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .cw_valid(cw_valid), .cw_q(cw_q), .cw_cqe(cw_cqe),
        .cw_ready(cw_ready), .cu_v(cu_v), .cu_q(cu_q), .cu_ok(cu_ok), .cu_sqhd(cu_sqhd), .cu_stray(cu_stray),
        .cpl_busy(cpl_busy), .fin_req(fin_req), .fin_slot(fin_slot), .fin_gnt(sup_gnt[FIN]), .s2_slot(s2_slot),
        .s2_inuse(s2_inuse), .s2_ret(s2_ret), .s2_st(s2_st), .fin_s2_wr(fin_s2_wr), .fin_s2_st(fin_s2_st),
        .fin_s2_free(fin_s2_free), .det(det), .fn_valid(fn_valid), .fn_core(fn_core), .fn_two(fn_two),
        .fn_rec(fn_rec), .fn_ready(fn_ready), .inc_dropped(inc_dropped), .inc_late(inc_late));
    iau2_responder #(.NQ(NQ), .QPD(QPD), .POS(POS), .SLOTS(SLOTS), .PT_N(1)) u_rs (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .dq_valid(dq_valid), .dq_write(dq_write), .dq_addr(dq_addr),
        .dq_len(dq_len), .dq_src(dq_src), .dq_tag(dq_tag), .dq_wdata(dq_wdata), .dq_ready(dq_ready),
        .dp_valid(dp_valid), .dp_data(dp_data), .dp_tag(dp_tag), .dp_last(dp_last), .dp_err(dp_err),
        .dp_ready(1'b1), .cw_valid(cw_valid), .cw_q(cw_q), .cw_cqe(cw_cqe), .cw_ready(cw_ready),
        .drv_att(drv_att), .drv_nsid(drv_nsid), .drv_shift(drv_shift), .sqr_q(sqr_q), .sqr_ann(sqr_ann),
        .sqr_upto(sqr_upto), .ru_v(ru_v), .ru_q(ru_q), .ru_val(ru_val), .rst2_v(1'b0), .rst2_d('0),
        .orr_v(orr_v), .orr_addr(orr_addr), .orr_gnt(orr_gnt), .or_rdata(or_rdata), .cr_v(cr_v),
        .cr_slot(cr_slot), .cr_data(cr_data), .pt_ridx(), .pt_rdata('0), .plr_req(plr_req), .plr_slot(plr_slot),
        .plr_gnt(sup_gnt[PLR]), .s2_inuse(s2_inuse), .s2_st(s2_st), .plr_s2_wr(plr_s2_wr),
        .plr_s2_free(plr_s2_free), .inc_bad_req(inc_bad_req));
    iau2_store #(.SLOTS(SLOTS), .NQ(NQ), .POS(POS), .CORES(CORES), .NDRIVE(ND)) u_st (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .al_v(al_v), .al_slot(al_slot), .al_cmd(al_cmd), .al_ret(al_ret),
        .al_st(al_st), .al_ready(al_ready), .ow_v(1'b0), .ow_addr('0), .ow_slot('0), .orr_v(orr_v),
        .orr_addr(orr_addr), .ori_v(1'b0), .ori_addr('0), .orc_v(1'b0), .orc_addr('0), .orr_gnt(orr_gnt),
        .ori_gnt(), .orc_gnt(), .or_rdata(or_rdata), .cr_v(cr_v), .cr_slot(cr_slot), .cr_data(cr_data),
        .sup_req(sup_req), .sup_slot(sup_slot), .swp_due(1'b0), .sup_gnt(sup_gnt), .s2_v(s2_v), .s2_cl(s2_cl),
        .s2_slot(s2_slot), .s2_inuse(s2_inuse), .s2_ret(s2_ret), .s2_st(s2_st), .s2_wr(s2_wr), .s2_stn(s2_stn),
        .s2_free(s2_free), .free_v(free_v), .free_slot(free_slot), .free_noticed(free_noticed),
        .free_core(free_core), .free_pool(free_pool), .free_qrel(free_qrel));
    iau2_slots #(.SLOTS(SLOTS), .CORES(CORES), .GUAR(GUAR)) u_sl (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .take_v(take_v), .take_core(take_core), .take_pool(take_pool),
        .slot_ok(slot_ok), .slot_next(slot_next), .slot_noticed(slot_noticed), .guar_ok(guar_ok), .pool_ok(pool_ok),
        .free_v(free_v), .free_slot(free_slot), .free_noticed(free_noticed), .free_core(free_core),
        .free_pool(free_pool));
    iau2_qtable #(.NQ(NQ), .QPD(QPD), .POS(POS)) u_qt (
        .clk(clk), .rst_n(rst_n), .drv_queues(drv_queues), .att_v(att_v), .att_drive(att_drive), .qst_v(qst_v),
        .qst_q(qst_q), .qst_create(1'b1), .q_state(), .drv_att(drv_att), .drv_up(), .drv_gate(), .drv_fresh(),
        .pick_d('0), .pick_ok(), .pick_q(), .pick_pos(), .app_v(app_v), .app_q(app_q), .cmp_d('0), .cmp_ann(),
        .cmp_app(), .cmpset_v(1'b0), .cmpset_q('0), .cmpset_val('0), .abort_hold('0), .dn_v(1'b0), .dn_d('0),
        .rst2_v(1'b0), .rst2_d('0), .rst2_set('0), .upq_v(1'b0), .upq_d('0), .shut_v(1'b0),
        .sqr_q(sqr_q), .sqr_ann(sqr_ann), .sqr_upto(sqr_upto), .ru_v(ru_v), .ru_q(ru_q), .ru_val(ru_val),
        .cu_v(cu_v), .cu_q(cu_q), .cu_ok(cu_ok), .cu_sqhd(cu_sqhd), .cu_stray(cu_stray), .qr_v(1'b0), .qr_d('0),
        .cpl_busy(cpl_busy), .sq_pend(), .cq_pend(), .db_q('0), .db_tail(), .db_head(), .ann_v(ann_v),
        .ann_q(ann_q), .ring_v(1'b0), .ring_q('0), .mk_d('0), .mk_ann(), .mk_app());

    // ---- SUP clients: FIN is cpl, PLR the responder; INT, CTL, SWP contend with zero answers ------------------------
    logic i_req = 1'b0, c_req = 1'b0, w_req = 1'b0;
    logic [SW-1:0] i_slot = '0, c_slot = '0, w_slot = '0;
    int sup_load = 0;                // percent: INT / CTL / SWP raise a request
    always_comb begin
        sup_req = '0; sup_slot = '0; s2_wr = '0; s2_free = '0; s2_stn = '0;
        sup_req[FIN] = fin_req; sup_slot[FIN*SW +: SW] = fin_slot;
        sup_req[INT] = i_req;   sup_slot[INT*SW +: SW] = i_slot;
        sup_req[CTL] = c_req;   sup_slot[CTL*SW +: SW] = c_slot;
        sup_req[SWP] = w_req;   sup_slot[SWP*SW +: SW] = w_slot;
        sup_req[PLR] = plr_req; sup_slot[PLR*SW +: SW] = plr_slot;
        s2_wr[FIN] = fin_s2_wr; s2_free[FIN] = fin_s2_free; s2_stn[FIN*STW +: STW] = fin_s2_st;
        s2_wr[PLR] = plr_s2_wr; s2_free[PLR] = plr_s2_free;
    end
    always @(posedge clk)
        if (!rst_n) begin
            i_req <= 1'b0; c_req <= 1'b0; w_req <= 1'b0;
        end else begin
            // a request seen in a write cycle is held through its grant (A-15)
            if (i_req && sup_gnt[INT]) i_req <= 1'b0;
            else if (!i_req && rnd(sup_load)) begin i_req <= 1'b1; i_slot <= $urandom % SLOTS; end
            if (c_req && sup_gnt[CTL]) c_req <= 1'b0;
            else if (!c_req && rnd(sup_load)) begin c_req <= 1'b1; c_slot <= $urandom % SLOTS; end
            if (w_req && sup_gnt[SWP]) w_req <= 1'b0;
            else if (!w_req && rnd(sup_load)) begin w_req <= 1'b1; w_slot <= $urandom % SLOTS; end
        end

    // ---- model: slots, queues ---------------------------------------------------------------------------------------
    bit              miu  [SLOTS];
    logic [STW-1:0]  mst  [SLOTS];
    logic [RETW-1:0] mret [SLOTS];
    int              infl [SLOTS];   // completions naming the slot accepted for sending and not processed
    int              app [NQ], ann [NQ], sqh [NQ], cmpn [NQ], ccm [NQ];
    // counts: seen (pulses) and expected
    int ndrop = 0, ndrop_x = 0, nlate = 0, nlate_x = 0, nbad = 0, nbad_x = 0, nqrel = 0, nqrel_x = 0;
    int cum_exc = 0, cum_late = 0, cum_ref = 0, cum_drop = 0, cum_free = 0;   // never reset: all batches
    int nrec = 0, nexc = 0, nref = 0, nsq_r = 0, nsq_p = 0, ncu = 0, npool = 0, nfree = 0, nlat [8];
    bit lat_chk = 1'b0;
    longint ref_t = -10;
    longint cu_t[$];
    logic [2*RW-1:0] lrec;           // the last record taken by recw
    logic [STW-1:0]  lstn;           // the last state word written

    typedef struct { int q; logic [CQB-1:0] d; longint t; } en_t;
    en_t ent[$];                     // CQ writes accepted by cpl, not yet processed (arrival order)
    typedef struct { bit ok, stray, rec, two, wr, fr, late; int s, core; logic [STW-1:0] st, stn;
                     logic [2*RW-1:0] r; } ex_t;

    function automatic int fld(logic [CQB-1:0] d, int lsb, int w); return (d >> lsb) & ((1 << w) - 1); endfunction
    // spec 3d steps 3-7 with D-038, D-039, D-042: the outcome of a processed CQ entry from the model's state now
    function automatic ex_t exp_of(en_t e);
        ex_t x;
        int s, drv;
        logic [STSW-1:0] stt;
        logic [STW-1:0] st;
        bit cb, ntc, out, prk, pnd, dt, err;
        x = '{default: '0};
        s = fld(e.d, IAU2_CQE_CID_LSB, IAU2_CQE_CID_W);
        drv = e.q >> QSH;
        x.s = s;
        stt = e.d[SB +: STSW];
        err = stt[IAU2_CQE_SC_LSB - SB +: IAU2_CQE_SC_W] != IAU2_SC_SUCCESS ||
              stt[IAU2_CQE_SCT_LSB - SB +: IAU2_CQE_SCT_W] != IAU2_SCT_GENERIC;     // spdk_nvme_cpl_is_error
        stt[IAU2_CQE_P_LSB - SB] = 1'b0;
        if (s >= SLOTS || !miu[s] || mst[s][SBW +: DW] != drv) begin             // B-094: validation
            x.stray = 1'b1;
            return x;
        end
        x.ok = 1'b1;
        st = mst[s];
        x.st = st;
        x.stn = st;
        x.core = mret[s][IAU2_RET_BITS +: CW];
        cb = st[IAU2_ST_CB_LSB]; ntc = st[IAU2_ST_NOTICE_LSB]; out = st[IAU2_ST_OUT_LSB];
        prk = st[IAU2_ST_PARKED_LSB]; pnd = st[STX + IAU2_STX_PEND_LSB];
        dt = det[x.core];
        x.r[IAU2_REC_CB_ARG_LSB +: IAU2_REC_CB_ARG_W] = mret[s][IAU2_RET_CB_ARG_LSB +: IAU2_RET_CB_ARG_W];
        x.r[IAU2_REC_CDW0_LSB +: IAU2_REC_CDW0_W] = e.d[IAU2_CQE_CDW0_LSB +: IAU2_CQE_CDW0_W];
        x.r[IAU2_REC_STATUS_LSB +: IAU2_REC_STATUS_W] = stt;
        x.r[IAU2_REC_CB_IDX_LSB +: IAU2_REC_CB_IDX_W] = mret[s][IAU2_RET_CB_IDX_LSB +: IAU2_RET_CB_IDX_W];
        x.r[IAU2_REC_FLAGS_LSB +: IAU2_REC_FLAGS_W] = IAU2_RF_VALID;
        if (cb) begin                                                           // B-096
            if (ntc && out) begin x.wr = 1'b1; x.stn[IAU2_ST_OUT_LSB] = 1'b0; x.late = 1'b1; end
            else if (ntc) x.stray = 1'b1;
            else begin x.fr = 1'b1; x.late = 1'b1; end
        end else if (prk && !(ntc && !pnd)) begin                               // B-097
            if (!(ntc && out)) x.stray = 1'b1;
            else begin
                x.rec = !dt; x.wr = 1'b1; x.late = 1'b1;
                x.stn[IAU2_ST_OUT_LSB] = 1'b0; x.stn[IAU2_ST_CB_LSB] = 1'b1;
            end
        end else if (dt) x.fr = 1'b1;                                           // B-098: detached
        else if (err) begin                                                     // B-098: ERROR notice, held
            int nc;
            nc = st[STX + IAU2_STX_NOTICES_LSB +: NCW];
            nc = nc + (nc != NMAX);
            x.rec = 1'b1; x.two = 1'b1; x.wr = 1'b1;
            x.stn[SBW-1:0] = (st[SBW-1:0] & (TK | PL)) | PK | NT;
            x.stn[STX + IAU2_STX_PEND_LSB] = 1'b1;
            x.stn[STX + IAU2_STX_NOTICED_LSB +: NTW] = st[STX + IAU2_STX_NOTICED_LSB +: NTW] + 1'b1;
            x.stn[STX + IAU2_STX_NOTICES_LSB +: NCW] = nc;
            x.r[IAU2_REC_FLAGS_LSB +: IAU2_REC_FLAGS_W] = IAU2_RF_VALID | IAU2_RF_EXC;
            x.r[RW + IAU2_EXC_SLOT_LSB +: IAU2_EXC_SLOT_W] = s;
            x.r[RW + IAU2_EXC_KIND_LSB +: IAU2_EXC_KIND_W] = IAU2_X_ERROR;
            x.r[RW + IAU2_EXC_DRIVE_LSB +: IAU2_EXC_DRIVE_W] = drv;
            x.r[RW + IAU2_EXC_NOTICES_LSB +: IAU2_EXC_NOTICES_W] = nc;
            x.r[RW + IAU2_EXC_TIMEOUTS_LSB +: IAU2_EXC_TIMEOUTS_W] = st[STX + IAU2_STX_TIMEOUTS_LSB +: TOW];
        end else begin x.rec = 1'b1; x.fr = 1'b1; end                           // B-098: success
        return x;
    endfunction
    function automatic bit rec_eq(logic [2*RW-1:0] r, ex_t x);
        return r[RW-1:0] == x.r[RW-1:0] && (!x.two || r[2*RW-1:RW] == x.r[2*RW-1:RW]);
    endfunction

    // ---- SSD: CQ writes held under back-pressure (dq skid output); recw: fn_ready ----------------------------------
    typedef struct { logic [IAU2_ADDR_W-1:0] a; logic [IAU2_DQ_LEN_W-1:0] l; logic [IAU2_DQ_SRC_W-1:0] s; logic [CQB-1:0] d; } dq_t;
    dq_t dqq[$];
    int  dq_gap = 0, fn_p = 100;
    bit  fn_force = 1'b0, fn_val = 1'b1;
    function automatic int wr_q(logic [IAU2_ADDR_W-1:0] a); return ((a - IAU2_WIN_CQ) >> CQE) >> WPL; endfunction
    function automatic bit wr_ok(logic [IAU2_ADDR_W-1:0] a, int len, int src);
        int q;
        q = wr_q(a);
        return a >= IAU2_WIN_CQ && a < IAU2_WIN_LIST && q < NQ && drv_att[q >> QSH] && src == (q >> QSH) &&
               len == CQB / 8;
    endfunction

    // ---- checker ----------------------------------------------------------------------------------------------------
    bit nx_fr = 1'b0, nx_wr = 1'b0, nx_pool, nx_qrel;
    int nx_s, nx_core;
    logic [NTW-1:0] nx_ntd;
    logic [STW-1:0] nx_stn;
    always @(posedge clk)
        if (!rst_n) begin
            dq_valid <= 1'b0;
            fn_ready <= 1'b1;
            nx_fr = 1'b0; nx_wr = 1'b0;
        end else begin
            logic [NQ-1:0] expb;
            // the FIN S2 flag of cpl is the store's S2 bus (design.md 5.2)
            `CHECK(u_cp.f2_r_q == (s2_v && s2_cl == FIN), "FIN S2 of cpl equals the store's S2 bus")
            // S3 of the entry processed in the last cycle: the only state writes and frees (other clients answer 0)
            `CHECK(free_v == nx_fr && u_st.s3_wr_q == nx_wr,
                   $sformatf("B-099, B-100 S3 free %b write %b, expected %b %b", free_v, u_st.s3_wr_q, nx_fr, nx_wr))
            if (nx_fr) begin
                `CHECK(free_slot == nx_s && free_noticed == nx_ntd && free_core == nx_core && free_pool == nx_pool &&
                       free_qrel == nx_qrel, "B-099 free: slot, noticed of the final state word, core, POOL, CB release")
                nfree++; cum_free++;
                if (free_pool) npool++;
            end
            if (nx_wr) `CHECK(u_st.s3_slot_q == nx_s && u_st.s3_st_q == nx_stn, "B-096..B-098 state word written")
            if (free_v && free_qrel) nqrel++;
            if (inc_dropped) begin ndrop++; cum_drop++; end
            if (inc_late) begin nlate++; cum_late++; end
            if (inc_bad_req) nbad++;
            // the op behind a refused record is squashed: nothing processed two cycles later (B-100)
            if (cyc_n == ref_t + 2) `CHECK(!cu_v && !fn_valid, "B-100 the op behind a refused record is squashed")
            expb = '0;
            foreach (ent[i]) expb[ent[i].q] = 1'b1;
            `CHECK(cpl_busy == expb, "cpl_busy: queues with an entry inside cpl, through its cu_v cycle")
            // appends and announces of this cycle (qtable applies a cu one cycle later, after this cycle's announce)
            if (ann_v) ann[ann_q] = app[ann_q];
            if (app_v) app[app_q] = (app[app_q] + 1) & CM;
            nx_fr = 1'b0; nx_wr = 1'b0;
            if (fn_valid && !fn_ready) begin
                ex_t x;
                `CHECK(ent.size() != 0 && !cu_v && !fin_s2_wr && !fin_s2_free,
                       "B-100 fn_ready low: nothing written, no entry processed")
                x = exp_of(ent[0]);
                `CHECK(x.rec && fn_core == x.core && fn_two == x.two && rec_eq(fn_rec, x),
                       "B-100 the refused record is the oldest entry's")
                ref_t = cyc_n;
                nref++; cum_ref++;
                if (sup_gnt[FIN]) nsq_r++;
                if (u_cp.pg_q) nsq_p++;
            end
            if (cu_v) begin
                en_t e;
                ex_t x;
                int q, hd, d, s;
                `CHECK(ent.size() != 0, "B-094 a processed entry was accepted")
                e = ent.pop_front();
                x = exp_of(e);
                q = e.q; s = x.s;
                hd = fld(e.d, IAU2_CQE_SQHD_LSB, IAU2_CQE_SQHD_W);
                `CHECK(cu_q == q && cu_ok == x.ok && cu_stray == x.stray && (!x.ok || cu_sqhd == hd % POS),
                       $sformatf("B-094, B-095 processed entry of queue %0d cid %0d: q %0d ok %b stray %b; expected %b %b",
                                 q, s, cu_q, cu_ok, cu_stray, x.ok, x.stray))
                `CHECK(fn_valid == x.rec && (!x.rec || fn_ready && fn_core == x.core && fn_two == x.two &&
                       rec_eq(fn_rec, x)), $sformatf("B-096..B-098 record of slot %0d (expected %b two %b)", s, x.rec, x.two))
                `CHECK(fin_s2_wr == x.wr && fin_s2_free == x.fr && (!x.wr || fin_s2_st == x.stn),
                       $sformatf("B-096..B-099 slot %0d: write %b free %b; expected %b %b", s, fin_s2_wr, fin_s2_free, x.wr, x.fr))
                if (lat_chk) begin
                    longint l;
                    l = cyc_n - e.t;
                    `CHECK(l == 4 || l == 5, $sformatf("design.md 6: cw accept to S2 staging 4 (+a), took %0d", l))
                    nlat[l % 8]++;
                end
                if (x.rec) begin nrec++; lrec = fn_rec; if (x.two) begin nexc++; cum_exc++; end end
                if (x.ok) begin
                    nx_wr = x.wr; nx_stn = x.stn; nx_s = s;
                    if (x.wr) begin mst[s] = x.stn; lstn = x.stn; end
                    if (x.fr) begin
                        miu[s] = 1'b0;
                        nx_fr = 1'b1; nx_core = x.core;
                        nx_ntd = x.st[STX + IAU2_STX_NOTICED_LSB +: NTW];
                        nx_pool = x.st[IAU2_ST_POOL_LSB];
                        nx_qrel = x.st[IAU2_ST_CB_LSB] && !x.st[IAU2_ST_NOTICE_LSB];
                        if (nx_qrel) nqrel_x++;
                    end
                    // B-069 (D-039): sq_head += d, d = (sqhd - sq_head) mod POS, if d != 0 and within announced
                    d = (hd - sqh[q]) & (POS - 1);
                    if (d != 0 && ((ann[q] - sqh[q] - d) & CM) < (1 << (C - 1))) sqh[q] = (sqh[q] + d) & CM;
                end
                cmpn[q] = (cmpn[q] + 1) & CM;
                if (!x.stray) ccm[q] = (ccm[q] + 1) & CM;
                ndrop_x += x.stray;
                nlate_x += x.late;
                if (s < SLOTS) infl[s]--;
                ncu++;
                cu_t.push_back(cyc_n);
            end else
                `CHECK(!fin_s2_wr && !fin_s2_free && !(fn_valid && fn_ready),
                       "B-100 answers and records go only with a processed entry")
            if (cw_valid && cw_ready) ent.push_back('{cw_q, cw_cqe, cyc_n});
            // drive face: the next CQ write when the last was taken (held while dq_ready = 0)
            if (dq_valid && dq_ready) begin
                dq_t x;
                x = dqq.pop_front();
                if (wr_ok(x.a, x.l, x.s))
                    `CHECK(cw_valid && cw_ready && cw_q == wr_q(x.a) && cw_cqe == x.d,
                           "B-154 a CQ write of the requester's own attached queue goes to cpl in its cycle")
                else begin
                    `CHECK(!cw_valid, "B-083, B-154 a foreign or malformed CQ write never reaches cpl")
                    nbad_x++;
                end
            end
            if (!(dq_valid && !dq_ready)) begin
                if (dqq.size() != 0 && !rnd(dq_gap)) begin
                    dq_valid <= 1'b1;
                    dq_addr <= dqq[0].a; dq_len <= dqq[0].l; dq_src <= dqq[0].s; dq_wdata <= dqq[0].d;
                end else begin
                    dq_valid <= 1'b0;
                    dq_addr <= {$urandom, $urandom}; dq_wdata <= {4{$urandom}};
                end
            end
            fn_ready <= fn_force ? fn_val : rnd(fn_p);
        end
    `include "cp_prog.svh"
endmodule

module tb_iau2_cpl;
    logic clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, checks;

    cp_world #(.SLOTS(16384), .NQ(64), .QPD(2), .POS(512), .CORES(16), .GUAR(256), .PROG(0), .NRAND(6000)) u_must (.clk(clk));
    cp_world #(.SLOTS(4), .NQ(2), .QPD(2), .POS(4), .CORES(2), .GUAR(1), .PROG(1), .NRAND(3000)) u_small (.clk(clk));

    initial begin
        `TB_BEGIN
        #1 wait (u_must.done && u_small.done);
        checks = u_must.checks + u_small.checks;
        `TB_END("iau2_cpl")
    end
endmodule

`default_nettype wire
