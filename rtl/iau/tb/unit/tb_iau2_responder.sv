// Unit tb of iau2_responder (plan Task 11): iau2_responder with the real iau2_store (CMD, ORDER, SUP with the PLR
// client) and iau2_qtable (announced, read_upto); tb models of intake (allocation: CMD, ST drive, ORDER write and
// appended++; the PT buffer read port), the doorbell (announce), cpl (FIN frees, CQ entries processed and rung so
// the queue keeps room), INT / CTL SUP and ORDER-read contention, regs (drive NSID and LBA shift) and the drive face
// (dq requests held under back-pressure like the tile's dq skid output; dp and cw back-pressure).
// Expected values come from spec 3c / 3e, D-036, D-037, D-039 and design.md B-079..B-093, B-154 (the build, PRP,
// SGL, DSM, page-list and bounds formulas are written here again from the spec, never taken from the RTL or the C
// model), the native SPDK golden commands of tests/realcore/test_iau2_core.c:128-150 and the layout constants.
// Two worlds: the must build (golden, PRP, SGL/DSM, pass-through, announce rule, bounds, page lists, 64-entry
// streams, request buffer, contention, the reset form against an SQ read in flight (A-17), random) and design.md's
// small build (random, positions and the 16-bit read_upto wrapping).
// Timing: models act at the posedge on the values before it (NBA); the program acts at the negedge.
`timescale 1ns/1ps
`default_nettype none
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */
/* verilator lint_off SELRANGE */   // the must program indexes queues the small build does not have

`include "tb_common.svh"

module rs_world #(
    parameter integer SLOTS = 16384,
    parameter integer NQ    = 64,
    parameter integer QPD   = 2,
    parameter integer POS   = 512,
    parameter integer PT_N  = 16,
    parameter integer PROG  = 0,       // 0 must program, 1 small program
    parameter integer NRAND = 0        // random batches
) (
    input logic clk
);
    `include "iau2_defs.vh"
    localparam integer ND = NQ / QPD, SW = $clog2(SLOTS), DW = (ND > 1) ? $clog2(ND) : 1, CW = 1;
    localparam integer QW = (NQ > 1) ? $clog2(NQ) : 1, PW = $clog2(POS), PTW = (PT_N > 1) ? $clog2(PT_N) : 1;
    localparam integer QSH = (QPD > 1) ? $clog2(QPD) : 0;
    localparam integer RETW = IAU2_RET_BITS + CW, STW = IAU2_ST_BITS + DW + IAU2_STX_BITS, OAW = QW + PW;
    localparam integer CMDW = IAU2_CMD_BITS, XW = IAU2_LINE_W, C = IAU2_QCW, CQB = IAU2_CQE_BITS;
    localparam int     CM = (1 << C) - 1;                                // queue counter mask (16-bit modular)
    localparam integer NCL = IAU2_CL_PLR + 1;                           // SUP clients (codes IAU2_CL_*)
    localparam integer SQE = IAU2_WIN_SQ_ESZ_LOG2, CQE = IAU2_WIN_CQ_ESZ_LOG2, PGL = IAU2_WIN_PAGE_LOG2;
    localparam integer LEL = IAU2_WIN_LENT_LOG2, WPL = IAU2_WIN_POS_LOG2, LPN = 1 << (PGL - LEL);
    localparam integer EB = 8 << LEL, EPB = XW / EB, SQB = 1 << SQE, LEB = 1 << LEL;
    localparam longint PGB = 64'd1 << IAU2_PRP_PAGE_LOG2;
    localparam integer FIN = IAU2_CL_FIN, INT = IAU2_CL_INT, CTL = IAU2_CL_CTL, PLR = IAU2_CL_PLR;

    integer checks = 0;
    logic   done = 1'b0;
    longint cyc_n = 0;
    always @(posedge clk) cyc_n <= cyc_n + 1;
    function automatic bit rnd(int p); return ($urandom % 100) < p; endfunction

    // ---- wires ---------------------------------------------------------------------------------------------------
    logic rst_n = 1'b0, ph_rd;
    logic dq_valid = 1'b0, dq_write = 1'b0, dq_ready;
    logic [63:0] dq_addr = '0;
    logic [IAU2_DQ_LEN_W-1:0] dq_len = '0;
    logic [IAU2_DQ_SRC_W-1:0] dq_src = '0;
    logic [IAU2_DQ_TAG_W-1:0] dq_tag = '0;
    logic [CQB-1:0] dq_wdata = '0;
    logic dp_valid, dp_last, dp_err, dp_ready = 1'b1;
    logic [XW-1:0] dp_data;
    logic [IAU2_DQ_TAG_W-1:0] dp_tag;
    logic cw_valid, cw_ready = 1'b1;
    logic [QW-1:0] cw_q;
    logic [CQB-1:0] cw_cqe;
    logic [ND-1:0] drv_att;
    logic [ND*IAU2_NVC_NSID_W-1:0] drv_nsid;
    logic [ND*IAU2_DCFG_LBA_SHIFT_W-1:0] drv_shift;
    logic [IAU2_NVC_NSID_W-1:0]       nsid [ND];
    logic [IAU2_DCFG_LBA_SHIFT_W-1:0] shf [ND];
    always_comb for (int d = 0; d < ND; d++) begin
        drv_nsid[d*IAU2_NVC_NSID_W +: IAU2_NVC_NSID_W] = nsid[d];
        drv_shift[d*IAU2_DCFG_LBA_SHIFT_W +: IAU2_DCFG_LBA_SHIFT_W] = shf[d];
    end
    logic [QW-1:0] sqr_q, ru_q;
    logic [C-1:0] sqr_ann, sqr_upto, ru_val;
    logic ru_v, orr_v, orr_gnt, cr_v, plr_req, plr_s2_wr, plr_s2_free, inc_bad_req;
    logic dn_v = 1'b0, qr_v = 1'b0, rst2_v = 1'b0, upq_v = 1'b0;     // ctl: DRIVE_DOWN, reset form, requeue UP
    logic [DW-1:0] dn_d = '0, qr_d = '0, rst2_d = '0, upq_d = '0;
    logic [OAW-1:0] orr_addr;
    logic [SW-1:0] or_rdata, cr_slot, plr_slot;
    logic [CMDW-1:0] cr_data;
    logic [PTW-1:0] pt_ridx;
    logic [XW-1:0] pt_rdata;
    logic [XW-1:0] ptm [PT_N];
    assign pt_rdata = ptm[pt_ridx];
    // store side
    logic al_v = 1'b0, al_ready, ow_v = 1'b0, ori_v = 1'b0, orc_v = 1'b0, ori_gnt, orc_gnt;
    logic [SW-1:0] al_slot = '0, ow_slot = '0, s2_slot;
    logic [CMDW-1:0] al_cmd = '0;
    logic [RETW-1:0] al_ret = '0, s2_ret;
    logic [STW-1:0] al_st = '0, s2_st;
    logic [OAW-1:0] ow_addr = '0, ori_addr = '0, orc_addr = '0;
    logic [NCL-1:0] sup_req, sup_gnt, s2_wr, s2_free;
    logic [NCL*SW-1:0] sup_slot;
    logic [NCL*STW-1:0] s2_stn;
    logic s2_v, s2_inuse;
    logic [$bits(IAU2_CL_FIN)-1:0] s2_cl;
    // qtable side
    logic [ND*IAU2_DCFG_QUEUES_W-1:0] drv_queues;
    always_comb for (int d = 0; d < ND; d++) drv_queues[d*IAU2_DCFG_QUEUES_W +: IAU2_DCFG_QUEUES_W] = QPD;
    logic att_v = 1'b0, qst_v = 1'b0, app_v = 1'b0, ann_v = 1'b0, cu_v = 1'b0, ring_v = 1'b0;
    logic [DW-1:0] att_drive = '0;
    logic [QW-1:0] qst_q = '0, app_q = '0, ann_q = '0, cu_q = '0, ring_q = '0;
    logic [PW-1:0] cu_sqhd = '0;

    iau2_responder #(.NQ(NQ), .QPD(QPD), .POS(POS), .SLOTS(SLOTS), .PT_N(PT_N)) u_rs (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .dq_valid(dq_valid), .dq_write(dq_write), .dq_addr(dq_addr),
        .dq_len(dq_len), .dq_src(dq_src), .dq_tag(dq_tag), .dq_wdata(dq_wdata), .dq_ready(dq_ready),
        .dp_valid(dp_valid), .dp_data(dp_data), .dp_tag(dp_tag), .dp_last(dp_last), .dp_err(dp_err),
        .dp_ready(dp_ready), .cw_valid(cw_valid), .cw_q(cw_q), .cw_cqe(cw_cqe), .cw_ready(cw_ready),
        .drv_att(drv_att), .drv_nsid(drv_nsid), .drv_shift(drv_shift), .sqr_q(sqr_q), .sqr_ann(sqr_ann),
        .sqr_upto(sqr_upto), .ru_v(ru_v), .ru_q(ru_q), .ru_val(ru_val), .rst2_v(rst2_v), .rst2_d(rst2_d),
        .orr_v(orr_v), .orr_addr(orr_addr),
        .orr_gnt(orr_gnt), .or_rdata(or_rdata), .cr_v(cr_v), .cr_slot(cr_slot), .cr_data(cr_data),
        .pt_ridx(pt_ridx), .pt_rdata(pt_rdata), .plr_req(plr_req), .plr_slot(plr_slot), .plr_gnt(sup_gnt[PLR]),
        .s2_inuse(s2_inuse), .s2_st(s2_st), .plr_s2_wr(plr_s2_wr), .plr_s2_free(plr_s2_free),
        .inc_bad_req(inc_bad_req));
    iau2_store #(.SLOTS(SLOTS), .NQ(NQ), .POS(POS), .CORES(2), .NDRIVE(ND)) u_st (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .al_v(al_v), .al_slot(al_slot), .al_cmd(al_cmd), .al_ret(al_ret),
        .al_st(al_st), .al_ready(al_ready), .ow_v(ow_v), .ow_addr(ow_addr), .ow_slot(ow_slot), .orr_v(orr_v),
        .orr_addr(orr_addr), .ori_v(ori_v), .ori_addr(ori_addr), .orc_v(orc_v), .orc_addr(orc_addr),
        .orr_gnt(orr_gnt), .ori_gnt(ori_gnt), .orc_gnt(orc_gnt), .or_rdata(or_rdata), .cr_v(cr_v),
        .cr_slot(cr_slot), .cr_data(cr_data), .sup_req(sup_req), .sup_slot(sup_slot), .swp_due(1'b0),
        .sup_gnt(sup_gnt), .s2_v(s2_v), .s2_cl(s2_cl), .s2_slot(s2_slot), .s2_inuse(s2_inuse), .s2_ret(s2_ret),
        .s2_st(s2_st), .s2_wr(s2_wr), .s2_stn(s2_stn), .s2_free(s2_free), .free_v(), .free_slot(),
        .free_noticed(), .free_core(), .free_pool(), .free_qrel());
    iau2_qtable #(.NQ(NQ), .QPD(QPD), .POS(POS)) u_qt (
        .clk(clk), .rst_n(rst_n), .drv_queues(drv_queues), .att_v(att_v), .att_drive(att_drive), .qst_v(qst_v),
        .qst_q(qst_q), .qst_create(1'b1), .q_state(), .drv_att(drv_att), .drv_up(), .drv_gate(), .drv_fresh(),
        .pick_d('0), .pick_ok(), .pick_q(), .pick_pos(), .app_v(app_v), .app_q(app_q), .cmp_d('0), .cmp_ann(),
        .cmp_app(), .cmpset_v(1'b0), .cmpset_q('0), .cmpset_val('0), .abort_hold('0), .dn_v(dn_v), .dn_d(dn_d),
        .rst2_v(rst2_v), .rst2_d(rst2_d), .rst2_set('0), .upq_v(upq_v), .upq_d(upq_d), .shut_v(1'b0),
        .sqr_q(sqr_q), .sqr_ann(sqr_ann), .sqr_upto(sqr_upto), .ru_v(ru_v), .ru_q(ru_q), .ru_val(ru_val),
        .cu_v(cu_v), .cu_q(cu_q), .cu_ok(1'b1), .cu_sqhd(cu_sqhd), .cu_stray(1'b0), .qr_v(qr_v), .qr_d(qr_d),
        .cpl_busy('0),
        .sq_pend(), .cq_pend(), .db_q('0), .db_tail(), .db_head(), .ann_v(ann_v), .ann_q(ann_q), .ring_v(ring_v),
        .ring_q(ring_q), .mk_d('0), .mk_ann(), .mk_app());

    // ---- SUP clients: FIN frees (cpl); INT and CTL contention; PLR is the responder ------------------------------
    int fsl[$];
    logic f_req = 1'b0, f_inf = 1'b0, i_req = 1'b0, c_req = 1'b0;
    logic [SW-1:0] f_slot = '0, i_slot = '0, c_slot = '0;
    int sup_load = 0;                // percent: INT / CTL raise a request
    assign sup_req  = {plr_req, 1'b0, c_req, i_req, f_req};
    assign sup_slot = {plr_slot, {SW{1'b0}}, c_slot, i_slot, f_slot};
    assign s2_wr    = {plr_s2_wr, {(NCL-1){1'b0}}};
    assign s2_free  = {plr_s2_free, {(NCL-2){1'b0}}, s2_v && s2_inuse && s2_cl == FIN};
    assign s2_stn   = '0;
    int npl_s2 = 0;
    always @(posedge clk)
        if (!rst_n) begin
            f_req <= 1'b0; f_inf <= 1'b0; i_req <= 1'b0; c_req <= 1'b0;
        end else begin
            if (f_req && sup_gnt[FIN]) begin f_req <= 1'b0; f_inf <= 1'b1; end
            else if (!f_req && !f_inf && fsl.size() != 0) begin f_req <= 1'b1; f_slot <= fsl[0]; end
            if (f_inf && s2_v && s2_cl == FIN) begin
                f_inf <= 1'b0;
                `CHECK(s2_inuse, "tb FIN frees a slot in use")
                void'(fsl.pop_front());
            end
            // a request seen in a write cycle is held through its grant (A-15)
            if (i_req && sup_gnt[INT]) i_req <= 1'b0;
            else if (!i_req && rnd(sup_load)) begin i_req <= 1'b1; i_slot <= $urandom % SLOTS; end
            if (c_req && sup_gnt[CTL]) c_req <= 1'b0;
            else if (!c_req && rnd(sup_load)) begin c_req <= 1'b1; c_slot <= $urandom % SLOTS; end
            // the PLR op reaches S2 exactly where the responder's own S2 flop says (design.md 5.2)
            `CHECK(u_rs.pl_s2_q == (s2_v && s2_cl == PLR), "PLR S2 flop matches the store's S2 bus")
            if (u_rs.pl_s2_q) begin
                npl_s2++;
                `CHECK(s2_slot == plr_slot, "PLR S2 is the requested slot")
            end
        end
    // ORDER read contention from the rare group (intake, ctl) at written addresses only
    int ord_load = 0;
    logic [OAW-1:0] ordw [$];
    always @(posedge clk)
        if (!rst_n) begin ori_v <= 1'b0; orc_v <= 1'b0; end
        else begin
            // a rare-group ORDER read is held until granted (arb_ord_r wait bounds count from its first offer)
            if (ori_v && ori_gnt || !ori_v) begin
                ori_v <= ordw.size() != 0 && rnd(ord_load);
                if (ordw.size() != 0) ori_addr <= ordw[$urandom % ordw.size()];
            end
            if (orc_v && orc_gnt || !orc_v) begin
                orc_v <= ordw.size() != 0 && rnd(ord_load);
                if (ordw.size() != 0) orc_addr <= ordw[$urandom % ordw.size()];
            end
        end

    // ---- model: slots, queues, drives, PT buffer -----------------------------------------------------------------
    typedef struct { logic [IAU2_DESC_OP_W-1:0] op; logic [IAU2_DESC_FLAGS_W-1:0] fl; logic [IAU2_CMD_SLBA_W-1:0] slba, bf;
                     logic [IAU2_CMD_NLB_W-1:0] nlb; logic [IAU2_CMD_NENT_W-1:0] nent; int drv; } cm_t;
    cm_t mc [SLOTS];
    bit  miu [SLOTS];
    int  app [NQ], ann [NQ], upto [NQ], sqh [NQ], cmpn [NQ], rep [NQ];
    int  ord [NQ*POS];
    bit  att [ND];
    int  nid = 0, nbad_x = 0, nbad = 0, ncw = 0, ncw_x = 0;
    int  nbeat = 0, nerr = 0, nlbeat = 0, nbuilt = 0, nstall = 0, nowait = 0, nplwait = 0, nfull = 0, nru = 0;
    longint napp = 0;

    // drive face queues: dq requests (held under back-pressure like the dq skid output), expected beats
    typedef struct { bit w; logic [63:0] a; logic [IAU2_DQ_LEN_W-1:0] l; logic [IAU2_DQ_SRC_W-1:0] s;
                     logic [IAU2_DQ_TAG_W-1:0] t; logic [CQB-1:0] d; int id; } dq_t;
    dq_t dqq[$];
    typedef struct { logic [XW-1:0] d; logic [IAU2_DQ_TAG_W-1:0] t; bit last, err; int id, bi; } eb_t;
    eb_t exq[$];

    // ---- expected values (spec 3c, D-036, D-037, B-086..B-092) ---------------------------------------------------
    function automatic logic [XW-1:0] exp_cmd(int s);
        cm_t m;
        logic [XW-1:0] c;
        logic [IAU2_NVC_OPC_W-1:0] opc;
        longint unsigned len, pages, bf;
        m = mc[s];
        c = '0;
        if (m.op == IAU2_OP_PASSTHRU) begin                             // B-091
            c = ptm[m.slba % PT_N];
            c[IAU2_NVC_CID_LSB +: IAU2_NVC_CID_W] = s;
            return c;
        end
        case (m.op)
            IAU2_OP_READ: opc = IAU2_NVM_OPC_READ;
            IAU2_OP_WRITE: opc = IAU2_NVM_OPC_WRITE;
            IAU2_OP_FLUSH: opc = IAU2_NVM_OPC_FLUSH;
            IAU2_OP_WRITE_ZEROES: opc = IAU2_NVM_OPC_WRITE_ZEROES;
            IAU2_OP_COMPARE: opc = IAU2_NVM_OPC_COMPARE;
            IAU2_OP_VERIFY: opc = IAU2_NVM_OPC_VERIFY;
            default: opc = IAU2_NVM_OPC_DSM;
        endcase
        c[IAU2_NVC_OPC_LSB +: IAU2_NVC_OPC_W] = opc;
        c[IAU2_NVC_CID_LSB +: IAU2_NVC_CID_W] = s;
        c[IAU2_NVC_NSID_LSB +: IAU2_NVC_NSID_W] = nsid[m.drv];
        if (m.op == IAU2_OP_FLUSH) return c;                            // B-087
        if (m.op == IAU2_OP_DSM) begin                                  // B-088
            c[IAU2_NVC_CDW10_LSB +: IAU2_NVC_CDW10_W] = m.nlb;
            c[IAU2_NVC_CDW11_LSB +: IAU2_NVC_CDW11_W] = m.slba & (IAU2_DSMA_IDR | IAU2_DSMA_IDW | IAU2_DSMA_AD);
            len = longint'(m.nlb + 1) * IAU2_DSM_RANGE_BYTES;
        end else begin                                                  // B-086
            {c[IAU2_NVC_CDW11_LSB +: IAU2_NVC_CDW11_W], c[IAU2_NVC_CDW10_LSB +: IAU2_NVC_CDW10_W]} = m.slba;
            c[IAU2_NVC_CDW12_LSB +: IAU2_NVC_CDW12_W] = m.nlb | ((m.fl & IAU2_F_FUA) ? IAU2_IOF_FUA : 0) |
                                                        ((m.fl & IAU2_F_LIMITED_RETRY) ? IAU2_IOF_LR : 0);
            if (m.op == IAU2_OP_WRITE_ZEROES || m.op == IAU2_OP_VERIFY) return c;   // B-087
            if (m.fl & IAU2_F_LIST) begin                               // B-089
                c[IAU2_NVC_PSDT_LSB +: IAU2_NVC_PSDT_W] = IAU2_PSDT_SGL_MPTR_CONTIG;
                c[IAU2_NVC_PRP1_LSB +: IAU2_NVC_PRP1_W] = m.bf;
                c[IAU2_NVC_SGL_LEN_LSB +: IAU2_NVC_SGL_LEN_W] = (m.nent + 1) * IAU2_SGL_DESC_BYTES;
                c[IAU2_NVC_SGL_TYPE_LSB +: IAU2_NVC_SGL_TYPE_W] = IAU2_SGLT_LAST_SEGMENT;
                return c;
            end
            len = longint'(m.nlb + 1) << shf[m.drv];
        end
        bf = m.bf;                                                      // B-090
        pages = (bf % PGB + len + PGB - 1) / PGB;
        c[IAU2_NVC_PRP1_LSB +: IAU2_NVC_PRP1_W] = bf;
        c[IAU2_NVC_PRP2_LSB +: IAU2_NVC_PRP2_W] = pages == 1 ? 64'd0 : pages == 2 ? (bf / PGB + 1) * PGB :
                                                  IAU2_WIN_LIST + longint'(s) * PGB;
        return c;
    endfunction

    task automatic exp_err(int id, int tag);
        exq.push_back('{'0, tag, 1'b1, 1'b1, id, 0});
        nbad_x++;
    endtask
    // a read request: the spec's decode and rules (window of iau2_abi.h), expected beats queued in request order;
    // valid while the model state does not change before the responder decodes it
    task automatic rd(logic [63:0] a, int len, int src, int tag, output int id);
        bit ok;
        id = nid++;
        ok = 1'b0;
        if (a >= IAU2_WIN_SQ && a < IAU2_WIN_CQ) begin
            longint o;
            int q, pos, n, e, rdy;
            o = (a - IAU2_WIN_SQ) >> SQE;
            q = o >> WPL; pos = o % (1 << WPL); n = len / SQB;
            ok = a % SQB == 0 && len % SQB == 0 && len != 0 && q < NQ && att[q >> QSH] && src == (q >> QSH) &&
                 pos + n <= POS;                                        // B-081
            if (ok) begin                                               // B-084
                rdy = (ann[q] - upto[q]) & CM;
                e = 0;
                for (int j = 0; j < n; j++) begin
                    int k;
                    k = (pos + j - upto[q] % POS + POS) % POS;
                    exq.push_back('{k < rdy ? exp_cmd(ord[q*POS + pos + j]) : '0, tag, j == n - 1, 1'b0, id, j});
                    if (k < rdy && k + 1 > e) e = k + 1;
                end
                upto[q] = (upto[q] + e) & CM;
            end
        end else if (a >= IAU2_WIN_LIST && a < IAU2_WIN_END) begin
            longint o;
            int s, first, n;
            o = a - IAU2_WIN_LIST;
            s = o >> PGL; first = (o % (1 << PGL)) >> LEL; n = len / LEB;
            ok = a % LEB == 0 && len % LEB == 0 && len != 0 && s < SLOTS && first + n <= LPN && src < ND;
            ok = ok && miu[s] && mc[s].drv == src;                      // B-082
            if (ok)                                                     // B-092
                for (int b = 0; b < (n + EPB - 1) / EPB; b++) begin
                    logic [XW-1:0] x;
                    x = '0;
                    for (int i = 0; i < EPB; i++)
                        if (b * EPB + i < n)
                            x[i*EB +: EB] = (mc[s].bf / PGB) * PGB + longint'(first + b * EPB + i + 1) * PGB;
                    exq.push_back('{x, tag, b == (n + EPB - 1) / EPB - 1, 1'b0, id, b});
                end
        end
        if (!ok) exp_err(id, tag);
        dqq.push_back('{1'b0, a, len, src, tag, '0, id});
    endtask
    function automatic logic [63:0] sq_a(int q, int pos); return IAU2_WIN_SQ + (longint'((q << WPL) + pos) << SQE); endfunction
    function automatic logic [63:0] cq_a(int q, int pos); return IAU2_WIN_CQ + (longint'((q << WPL) + pos) << CQE); endfunction
    function automatic logic [63:0] ls_a(int s, int f); return IAU2_WIN_LIST + (longint'(s) << PGL) + (f << LEL); endfunction
    task automatic rd_sq(int q, int pos, int n, int tag = 0, int src = -1);
        int id;
        rd(sq_a(q, pos), n * SQB, src < 0 ? q >> QSH : src, tag, id);
    endtask
    task automatic rd_ls(int s, int first, int n, int tag = 0, int src = -1);
        int id;
        rd(ls_a(s, first), n * LEB, src < 0 ? mc[s].drv : src, tag, id);
    endtask
    // a drive write: B-083 / B-154 decide route or drop at the handshake
    task automatic wr(logic [63:0] a, int len, int src, logic [CQB-1:0] d);
        dqq.push_back('{1'b1, a, len, src, 8'd0, d, nid++});
    endtask
    function automatic int wr_q(logic [63:0] a); return ((a - IAU2_WIN_CQ) >> CQE) >> WPL; endfunction
    function automatic bit wr_ok(logic [63:0] a, int len, int src);
        int q;
        q = wr_q(a);
        return a >= IAU2_WIN_CQ && a < IAU2_WIN_LIST && q < NQ && att[q >> QSH] && src == (q >> QSH) &&
               len == CQB / 8;
    endfunction

    // ---- drive face: dq requests (held under back-pressure), dp and cw back-pressure, observation -----------------
    int dq_gap = 0, dp_p = 100, cw_p = 100;
    bit dp_force = 1'b0, dp_val = 1'b1;
    longint hs [int], fb [int];
    typedef struct { int id, bi; longint t; } bt_t;
    bt_t btl[$];
    logic [XW-1:0] rcv[$];           // beat data in arrival order (directed field checks)
    always @(posedge clk)
        if (!rst_n) begin
            dq_valid <= 1'b0;
            dp_ready <= 1'b1;
            cw_ready <= 1'b1;
        end else begin
            bit hold;
            hold = dq_valid && !dq_ready;
            if (dq_valid && dq_ready) begin
                dq_t x;
                x = dqq.pop_front();
                hs[x.id] = cyc_n;
                if (x.w) begin
                    if (wr_ok(x.a, x.l, x.s)) begin
                        `CHECK(cw_valid && cw_ready && cw_q == wr_q(x.a) && cw_cqe == x.d,
                               "B-154 a CQ write of the requester's own attached queue goes to cpl in its cycle")
                        ncw_x++;
                    end else begin
                        `CHECK(!cw_valid, "B-083 a write outside the requester's CQ, or not 16 bytes, is dropped")
                        nbad_x++;
                    end
                end
            end
            if (dq_valid && !dq_write)
                `CHECK(dq_ready == !u_rs.rqb_full, "B-079 a read waits only while the 16-entry buffer is full")
            if (dq_valid && dq_write && wr_ok(dq_addr, dq_len, dq_src))
                `CHECK(dq_ready == cw_ready, "B-079 a CQ write waits only while cpl's input is full")
            if (!hold) begin
                if (dqq.size() != 0 && !rnd(dq_gap)) begin
                    dq_valid <= 1'b1;
                    dq_write <= dqq[0].w; dq_addr <= dqq[0].a; dq_len <= dqq[0].l; dq_src <= dqq[0].s;
                    dq_tag <= dqq[0].t; dq_wdata <= dqq[0].d;
                end else begin
                    dq_valid <= 1'b0;
                    dq_addr <= {$urandom, $urandom}; dq_len <= $urandom; dq_wdata <= {4{$urandom}};
                end
            end
            if (cw_valid && cw_ready) ncw++;
            if (ru_v) nru++;
            if (dp_valid && dp_ready) begin
                `CHECK(exq.size() != 0, "B-085 a beat was expected")
                if (exq.size() != 0) begin
                    eb_t e;
                    e = exq.pop_front();
                    `CHECK(dp_data == e.d && dp_tag == e.t && dp_last == e.last && dp_err == e.err,
                           $sformatf("beat of request %0d, %0d: data %h tag %0d last %b err %b; expected %h %0d %b %b",
                                     e.id, e.bi, dp_data, dp_tag, dp_last, dp_err, e.d, e.t, e.last, e.err))
                    btl.push_back('{e.id, e.bi, cyc_n});
                    if (e.bi == 0) fb[e.id] = cyc_n;
                    rcv.push_back(dp_data);
                end
            end
            if (inc_bad_req) nbad++;
            if (dp_valid && dp_ready) begin
                nbeat++;
                if (dp_err) nerr++;
                if (u_rs.b_lst_q) nlbeat++;
                if (u_rs.b_blt_q) nbuilt++;
            end
            if (dp_valid && !dp_ready) nstall++;
            if (orr_v && !orr_gnt) nowait++;
            if (plr_req && !ph_rd && $past(plr_req, 2)) nplwait++;
            if (u_rs.rqb_full) nfull++;
            dp_ready <= dp_force ? dp_val : rnd(dp_p);
            cw_ready <= rnd(cw_p);
        end
    `include "rs_prog.svh"
endmodule

module tb_iau2_responder;
    logic clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, checks;

    rs_world #(.SLOTS(16384), .NQ(64), .QPD(2), .POS(512), .PT_N(16), .PROG(0), .NRAND(500)) u_must (.clk(clk));
    rs_world #(.SLOTS(4), .NQ(2), .QPD(2), .POS(4), .PT_N(1), .PROG(1), .NRAND(24000)) u_small (.clk(clk));

    initial begin
        `TB_BEGIN
        #1 wait (u_must.done && u_small.done);
        checks = u_must.checks + u_small.checks;
        `TB_END("iau2_responder")
    end
endmodule

`default_nettype wire
