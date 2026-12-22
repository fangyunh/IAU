// Unit tb of iau2_intake (plan Task 10): iau2_intake with the real iau2_store, iau2_slots, iau2_qtable and
// iau2_doorbell wired as in the tile; tb models of fetch (the ds offer: held under back-pressure, deferral against
// ctl_open, discard and withdraw at det_taken; pass-through line reads with random latency, order and errors), recw
// (rj back-pressure), ctl (control queue of 4 with ce_ready falling only after a push, CANCEL with its count, the
// requeue source), cpl and ctl as SUP clients (FIN frees, CTL state writes that raise notices), regs (core_act,
// drop_req) and the drive side (ATTACH, queue STATE, processed CQ entries, db_ready). Expected values come from
// spec 3a/3e, decisions D-034..D-042 and design.md (B-022..B-050, section 6 budget) with the layout constants of
// iau2_defs.vh: the status words, record and entry fields. Fetch is a model (not iau2_fetch) so directed tests
// choose each descriptor; its contract is iau2_fetch's (T9). Three worlds side by side: the must build (rate over
// 1,000 descriptors, every BAD and BUSY NNR row, precedence, pass-through assembly, control descriptors, deferral,
// DETACH and drop, SHUTDOWN), a mid build (16 slots, 2 drives x 2 queues of 4, 2 cores, GUAR 4: queue room, ABORT,
// RETRY / GIVEUP, requeue, random) and design.md's small build (4 slots, GUAR 1, PT_N 1: guarantee against pool,
// no slot, PT buffer full and release, random).
// Timing: models act at the posedge on the values before it (NBA); the program acts at the negedge.
`timescale 1ns/1ps
`default_nettype none
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */
/* verilator lint_off SELRANGE */   // programs of the other worlds index tables of the must build

`include "tb_common.svh"

module in_world #(
    parameter integer SLOTS = 16384,
    parameter integer NQ    = 64,
    parameter integer QPD   = 2,
    parameter integer CORES = 16,
    parameter integer POS   = 512,
    parameter integer GUAR  = 256,
    parameter integer PT_N  = 16,
    parameter integer PROG  = 0,       // 0 must program, 1 mid program, 2 small program
    parameter integer NRAND = 0        // random descriptors (PROG 1, 2)
) (
    input logic clk
);
    `include "iau2_defs.vh"
    localparam integer ND = NQ / QPD, SW = $clog2(SLOTS), CW = (CORES > 1) ? $clog2(CORES) : 1;
    localparam integer DW = (ND > 1) ? $clog2(ND) : 1, QW = (NQ > 1) ? $clog2(NQ) : 1, PW = $clog2(POS);
    localparam integer PTW = (PT_N > 1) ? $clog2(PT_N) : 1, QL = (QPD > 1) ? $clog2(QPD) : 0;
    localparam integer RETW = IAU2_RET_BITS + CW, STX = IAU2_ST_BITS + DW, STW = STX + IAU2_STX_BITS;
    localparam integer CEW = IAU2_CE_BITS + CW, RQW = IAU2_RQ_BITS + DW + SW, OAW = QW + PW, EB = IAU2_REC_BITS;
    localparam integer DBW = IAU2_DESC_BITS, RBW = 2 * IAU2_REC_BITS, LNW = IAU2_EXC_LINE_W, QCW = IAU2_QCW;
    localparam integer LAW = IAU2_LINE_ADDR_W;
    localparam logic [31:0] NONE = IAU2_EXC_SLOT_NONE;
    localparam int J_HOLD = 4, J_LOAD = 5, J_CE = 10;
    localparam int J_REJ = 9;            // intake job state presenting a rejection (stall test)

    integer checks = 0;
    logic   done = 1'b0;
    longint cyc_n = 0;
    always @(posedge clk) cyc_n <= cyc_n + 1;

    // ---- wires ---------------------------------------------------------------------------------------------------
    logic rst_n = 1'b0, ph_rd;
    logic [1:0] tick = 2'd1;
    logic ds_v = 1'b0, ds_h = 1'b0, ds_ready, ds_defer, ctl_open;
    logic [CW-1:0] ds_c = '0;
    logic [31:0] ds_l = '0;
    logic [DBW-1:0] ds_d = '0;
    logic [CORES-1:0] core_act = '1, drop_req = '0, act_on = '0, drop_on = '0;
    logic det_taken_v;
    logic [CW-1:0] det_taken_core;
    logic [CORES*LNW-1:0] fetched;
    logic [ND-1:0] drv_att, abort_hold;
    logic [ND*2-1:0] drv_up, drv_gate, drv_queues = '0;
    logic [ND*QCW-1:0] drv_fresh;
    logic [ND*17-1:0] drv_maxb;
    logic [ND*5-1:0] drv_shift;
    logic [16:0] maxb [ND];
    logic [4:0]  shf [ND];
    always_comb for (int d = 0; d < ND; d++) begin drv_maxb[d*17 +: 17] = maxb[d]; drv_shift[d*5 +: 5] = shf[d]; end
    logic [DW-1:0] pick_d, cmp_d, dn_d, rst2_d, upq_d, att_drive = '0, mk_d = '0;
    logic pick_ok, app_v, cmpset_v, dn_v, rst2_v, upq_v, shut_v, shut;
    logic [QW-1:0] pick_q, app_q, cmpset_q, qst_q = '0, cu_q = '0, db_q, ann_q, ring_q;
    logic [PW-1:0] pick_pos, cu_sqhd = '0, db_tail, db_head;
    logic [QPD*QCW-1:0] cmp_ann, cmp_app, mk_ann, mk_app;
    logic [15:0] cmpset_val, rst2_set;
    logic slot_ok, pool_ok, take_v, take_pool;
    logic [SW-1:0] slot_next, al_slot, ow_slot, or_rdata, int_slot, s2_slot, free_slot, cn_slot;
    logic [7:0] slot_noticed, free_noticed;
    logic [CORES-1:0] guar_ok;
    logic [CW-1:0] take_core, free_core, rj_core;
    logic al_v, al_ready, ow_v, ori_v, ori_gnt, orr_gnt, int_req, int_s2_wr, int_s2_free;
    logic [IAU2_CMD_BITS-1:0] al_cmd;
    logic [RETW-1:0] al_ret, s2_ret;
    logic [STW-1:0] al_st, int_s2_st, s2_st;
    logic [OAW-1:0] ow_addr, ori_addr;
    logic [4:0] sup_req, sup_gnt, s2_wr, s2_free;
    logic [5*SW-1:0] sup_slot;
    logic [5*STW-1:0] s2_stn;
    logic s2_v, s2_inuse, free_v, free_pool;
    logic [2:0] s2_cl;
    logic rj_valid, rj_ready = 1'b1, ce_valid, ce_ready = 1'b1, cn_valid, cn_ready = 1'b1, cn_empty = 1'b1;
    logic [RBW-1:0] rj_rec;
    logic [CEW-1:0] ce_data;
    logic rq_valid = 1'b0, rq_ready;
    logic [RQW-1:0] rq_data = '0;
    logic ptr_valid, ptr_idx, ptr_ready = 1'b1, ptp_valid = 1'b0, ptp_idx = 1'b0, ptp_err = 1'b0;
    logic [LAW-1:0] ptr_line;
    logic [511:0] ptp_data = '0, pt_rdata;
    logic [PTW-1:0] pt_ridx = '0;
    logic inc_busy, inc_bad, inc_stale;
    logic att_v = 1'b0, qst_v = 1'b0, qst_create = 1'b0, cu_v = 1'b0, db_ready = 1'b1;
    logic [NQ-1:0] sq_pend, cq_pend;
    logic ann_v, ring_v, db_valid;

    iau2_intake #(.SLOTS(SLOTS), .NQ(NQ), .QPD(QPD), .CORES(CORES), .POS(POS), .PT_N(PT_N)) u_in (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .tick(tick), .ds_valid(ds_v), .ds_core(ds_c), .ds_line(ds_l),
        .ds_half(ds_h), .ds_desc(ds_d), .ds_ready(ds_ready), .ds_defer(ds_defer), .ctl_open(ctl_open),
        .core_act(core_act), .drop_req(drop_req), .det_taken_v(det_taken_v), .det_taken_core(det_taken_core),
        .fetched(fetched), .drv_att(drv_att), .drv_up(drv_up), .drv_gate(drv_gate), .drv_fresh(drv_fresh),
        .drv_maxb(drv_maxb), .drv_shift(drv_shift), .pick_d(pick_d), .pick_ok(pick_ok), .pick_q(pick_q),
        .pick_pos(pick_pos), .app_v(app_v), .app_q(app_q), .cmp_d(cmp_d), .cmp_ann(cmp_ann), .cmp_app(cmp_app),
        .cmpset_v(cmpset_v), .cmpset_q(cmpset_q), .cmpset_val(cmpset_val), .abort_hold(abort_hold), .dn_v(dn_v),
        .dn_d(dn_d), .rst2_v(rst2_v), .rst2_d(rst2_d), .rst2_set(rst2_set), .upq_v(upq_v), .upq_d(upq_d),
        .shut_v(shut_v), .shut(shut), .slot_ok(slot_ok), .slot_next(slot_next), .slot_noticed(slot_noticed),
        .guar_ok(guar_ok), .pool_ok(pool_ok), .take_v(take_v), .take_core(take_core), .take_pool(take_pool),
        .al_v(al_v), .al_slot(al_slot), .al_cmd(al_cmd), .al_ret(al_ret), .al_st(al_st), .al_ready(al_ready),
        .ow_v(ow_v), .ow_addr(ow_addr), .ow_slot(ow_slot), .ori_v(ori_v), .ori_addr(ori_addr), .ori_gnt(ori_gnt),
        .or_rdata(or_rdata), .int_req(int_req), .int_slot(int_slot), .int_gnt(sup_gnt[IAU2_CL_INT]), .s2_v(s2_v),
        .s2_cl(s2_cl), .s2_slot(s2_slot), .s2_inuse(s2_inuse), .s2_ret(s2_ret), .s2_st(s2_st),
        .int_s2_wr(int_s2_wr), .int_s2_st(int_s2_st), .int_s2_free(int_s2_free), .rj_valid(rj_valid),
        .rj_core(rj_core), .rj_rec(rj_rec), .rj_ready(rj_ready), .ce_valid(ce_valid), .ce_data(ce_data),
        .ce_ready(ce_ready), .cn_valid(cn_valid), .cn_slot(cn_slot), .cn_ready(cn_ready), .cn_empty(cn_empty),
        .rq_valid(rq_valid), .rq_data(rq_data), .rq_ready(rq_ready), .ptr_valid(ptr_valid), .ptr_line(ptr_line),
        .ptr_idx(ptr_idx), .ptr_ready(ptr_ready), .ptp_valid(ptp_valid), .ptp_idx(ptp_idx), .ptp_data(ptp_data),
        .ptp_err(ptp_err), .pt_ridx(pt_ridx), .pt_rdata(pt_rdata), .free_v(free_v), .free_slot(free_slot),
        .inc_busy(inc_busy), .inc_bad(inc_bad), .inc_stale(inc_stale));
    iau2_store #(.SLOTS(SLOTS), .NQ(NQ), .POS(POS), .CORES(CORES), .NDRIVE(ND)) u_st (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .al_v(al_v), .al_slot(al_slot), .al_cmd(al_cmd), .al_ret(al_ret),
        .al_st(al_st), .al_ready(al_ready), .ow_v(ow_v), .ow_addr(ow_addr), .ow_slot(ow_slot), .orr_v(1'b0),
        .orr_addr('0), .ori_v(ori_v), .ori_addr(ori_addr), .orc_v(1'b0), .orc_addr('0), .orr_gnt(orr_gnt),
        .ori_gnt(ori_gnt), .orc_gnt(), .or_rdata(or_rdata), .cr_v(1'b0), .cr_slot('0), .cr_data(),
        .sup_req(sup_req), .sup_slot(sup_slot), .swp_due(1'b0), .sup_gnt(sup_gnt), .s2_v(s2_v), .s2_cl(s2_cl),
        .s2_slot(s2_slot), .s2_inuse(s2_inuse), .s2_ret(s2_ret), .s2_st(s2_st), .s2_wr(s2_wr), .s2_stn(s2_stn),
        .s2_free(s2_free), .free_v(free_v), .free_slot(free_slot), .free_noticed(free_noticed),
        .free_core(free_core), .free_pool(free_pool), .free_qrel());
    iau2_slots #(.SLOTS(SLOTS), .CORES(CORES), .GUAR(GUAR)) u_sl (
        .clk(clk), .rst_n(rst_n), .ph_rd(ph_rd), .take_v(take_v), .take_core(take_core), .take_pool(take_pool),
        .slot_ok(slot_ok), .slot_next(slot_next), .slot_noticed(slot_noticed), .guar_ok(guar_ok), .pool_ok(pool_ok),
        .free_v(free_v), .free_slot(free_slot), .free_noticed(free_noticed), .free_core(free_core),
        .free_pool(free_pool));
    iau2_qtable #(.NQ(NQ), .QPD(QPD), .POS(POS)) u_qt (
        .clk(clk), .rst_n(rst_n), .drv_queues(drv_queues), .att_v(att_v), .att_drive(att_drive), .qst_v(qst_v),
        .qst_q(qst_q), .qst_create(qst_create), .q_state(), .drv_att(drv_att), .drv_up(drv_up),
        .drv_gate(drv_gate), .drv_fresh(drv_fresh), .pick_d(pick_d), .pick_ok(pick_ok), .pick_q(pick_q),
        .pick_pos(pick_pos), .app_v(app_v), .app_q(app_q), .cmp_d(cmp_d), .cmp_ann(cmp_ann), .cmp_app(cmp_app),
        .cmpset_v(cmpset_v), .cmpset_q(cmpset_q), .cmpset_val(cmpset_val), .abort_hold(abort_hold), .dn_v(dn_v),
        .dn_d(dn_d), .rst2_v(rst2_v), .rst2_d(rst2_d), .rst2_set(rst2_set), .upq_v(upq_v), .upq_d(upq_d),
        .shut_v(shut_v), .sqr_q('0), .sqr_ann(), .sqr_upto(), .ru_v(1'b0), .ru_q('0), .ru_val('0), .cu_v(cu_v),
        .cu_q(cu_q), .cu_ok(1'b1), .cu_sqhd(cu_sqhd), .cu_stray(1'b0), .qr_v(1'b0), .qr_d('0), .cpl_busy('0),
        .sq_pend(sq_pend), .cq_pend(cq_pend), .db_q(db_q), .db_tail(db_tail), .db_head(db_head), .ann_v(ann_v),
        .ann_q(ann_q), .ring_v(ring_v), .ring_q(ring_q), .mk_d(mk_d), .mk_ann(mk_ann), .mk_app(mk_app));
    iau2_doorbell #(.NQ(NQ), .POS(POS)) u_db (
        .clk(clk), .rst_n(rst_n), .sq_pend(sq_pend), .cq_pend(cq_pend), .db_q(db_q), .db_tail(db_tail),
        .db_head(db_head), .dba_q(), .dba_sq(64'd0), .dba_cq(64'd0), .ann_v(ann_v), .ann_q(ann_q), .ring_v(ring_v),
        .ring_q(ring_q), .db_valid(db_valid), .db_addr(), .db_data(), .db_ready(db_ready));

    function automatic bit rnd(int p); return ($urandom % 100) < p; endfunction

    // ---- SUP clients: FIN frees (cpl), CTL state writes raising notices (ctl) --------------------------------------
    int fsl[$];
    bit fpend [SLOTS];               // a free queued and not yet done
    logic f_req = 1'b0, f_inf = 1'b0, c_req = 1'b0, c_inf = 1'b0;
    logic [SW-1:0] f_slot = '0, c_slot = '0;
    typedef struct { int slot; logic [7:0] orb; bit pend; bit fr; } cop_t;   // fr: the decision frees the slot
    cop_t cops[$];
    logic [7:0] c_orb = '0;
    logic c_pend = 1'b0, c_fr = 1'b0;
    logic [7:0] nt [SLOTS];          // noticed of each slot, carried through its lives (B-158)
    logic [STW-1:0] c_stn;
    always_comb begin
        c_stn = s2_st;
        c_stn[7:0] = s2_st[7:0] | c_orb;
        if (c_pend) begin
            c_stn[STX + IAU2_STX_PEND_LSB] = 1'b1;
            c_stn[STX + IAU2_STX_NOTICED_LSB +: 8] = s2_st[STX + IAU2_STX_NOTICED_LSB +: 8] + 8'd1;
        end
    end
    assign sup_req  = {2'b00, c_req, int_req, f_req};
    assign sup_slot = {{(2*SW){1'b0}}, c_slot, int_slot, f_slot};
    assign s2_wr    = {2'b00, s2_v && s2_inuse && s2_cl == IAU2_CL_CTL && !c_fr, int_s2_wr, 1'b0};   // answers only in use
    // a slot whose notice waits for its decision is freed by that decision (CTL), never by FIN (iau2_store_sva a_ntc_free)
    wire   f_dec = s2_st[IAU2_ST_NOTICE_LSB] && s2_st[STX + IAU2_STX_PEND_LSB];
    assign s2_free  = {2'b00, s2_v && s2_inuse && s2_cl == IAU2_CL_CTL && c_fr, int_s2_free,
                       s2_v && s2_inuse && s2_cl == IAU2_CL_FIN && !f_dec};
    assign s2_stn   = {{(2*STW){1'b0}}, c_stn, int_s2_st, {STW{1'b0}}};
    always @(posedge clk)
        if (!rst_n) begin
            f_req <= 1'b0; f_inf <= 1'b0; c_req <= 1'b0; c_inf <= 1'b0;
        end else begin
            if (f_req && sup_gnt[IAU2_CL_FIN]) begin f_req <= 1'b0; f_inf <= 1'b1; end
            else if (!f_req && !f_inf && fsl.size() != 0) begin f_req <= 1'b1; f_slot <= fsl[0]; end
            if (f_inf && s2_v && s2_cl == IAU2_CL_FIN) begin
                f_inf <= 1'b0;
                `CHECK(s2_inuse, "tb FIN frees a slot in use")
                if (s2_inuse && f_dec) cops.push_back('{s2_slot, 8'h0, 1'b0, 1'b1});   // its decision frees it
                void'(fsl.pop_front());
            end
            if (c_req && sup_gnt[IAU2_CL_CTL]) begin c_req <= 1'b0; c_inf <= 1'b1; end
            else if (!c_req && !c_inf && cops.size() != 0) begin
                c_req <= 1'b1; c_slot <= cops[0].slot; c_orb <= cops[0].orb; c_pend <= cops[0].pend; c_fr <= cops[0].fr;
            end
            if (c_inf && s2_v && s2_cl == IAU2_CL_CTL) begin
                c_inf <= 1'b0;
                if (s2_inuse) nt[s2_slot] = c_stn[STX + IAU2_STX_NOTICED_LSB +: 8];
                void'(cops.pop_front());
            end
        end

    // ---- fetch model (ds offer) --------------------------------------------------------------------------------
    typedef struct packed { logic [31:0] line; logic half; logic [DBW-1:0] d; } fd_t;
    fd_t fq [CORES][$];
    int  fn [CORES];                 // descriptors pushed since the core registered (line / half numbering)
    bit  fdef [CORES];
    int  frr = 0, ds_gap = 0, ntake = 0, ndefer = 0, nh1 [CORES];
    longint ttk[$];                  // cycle of every take
    always @(posedge clk)
        if (!rst_n) ds_v <= 1'b0;
        else begin
            bit off, got;
            off = ds_v;
            if (ds_v && ds_ready) begin
                void'(fq[ds_c].pop_front());
                ntake++;
                ttk.push_back(cyc_n);
                if (ds_h && ds_d[7:0] != IAU2_OP_DETACH) nh1[ds_c]++;
                off = 1'b0;
            end else if (ds_v && ds_defer) begin
                fdef[ds_c] = 1'b1;
                ndefer++;
                off = 1'b0;
            end
            if (det_taken_v) begin
                fq[det_taken_core].delete();
                fdef[det_taken_core] = 1'b0;
                if (off && ds_c == det_taken_core) off = 1'b0;
            end
            if (!off) begin
                got = 1'b0;
                if (!rnd(ds_gap))
                    for (int k = 0; k < CORES && !got; k++) begin
                        int c;
                        c = (frr + k) % CORES;
                        if (fq[c].size() != 0 && (!fdef[c] || ctl_open)) begin
                            got = 1'b1;
                            fdef[c] = 1'b0;
                            frr = (c + 1) % CORES;
                            ds_c <= c;
                            ds_l <= fq[c][0].line;
                            ds_h <= fq[c][0].half;
                            ds_d <= fq[c][0].d;
                        end
                    end
                ds_v <= got;
                if (!got) ds_d <= {8{$urandom}};   // payload is garbage while ds_valid is 0
            end
        end

    // ---- pass-through line memory (ptr / ptp): random latency, any return order, error lines ---------------------
    typedef struct { longint due; logic idx; logic [LAW-1:0] line; } pr_t;
    pr_t prq[$];
    logic [LAW-1:0] perr[$];
    int ptr_p = 100, pt_lat = 4, nptr = 0;
    function automatic logic [511:0] mline(logic [LAW-1:0] l);
        for (int w = 0; w < 8; w++) mline[w*64 +: 64] = {l[39:0] ^ 40'hC0DE5A5A00, 16'hA5A5, 5'(w), l[42:40]};
    endfunction
    function automatic logic [511:0] masm(logic [LAW-1:0] l, int o);   // the 64-byte command at line l + 8o bytes
        logic [1023:0] two;
        two = {mline(l + 1), mline(l)};
        return two[o*64 +: 512];
    endfunction
    function automatic bit is_err(logic [LAW-1:0] l);
        foreach (perr[i]) if (perr[i] == l) return 1'b1;
        return 1'b0;
    endfunction
    always @(posedge clk)
        if (!rst_n) begin
            ptp_valid <= 1'b0;
            prq.delete();
        end else begin
            int k;
            if (ptr_valid && ptr_ready) begin
                prq.push_back('{cyc_n + 1 + ($urandom % pt_lat), ptr_idx, ptr_line});
                nptr++;
            end
            ptp_valid <= 1'b0;
            ptp_data  <= {16{$urandom}};
            for (k = 0; k < prq.size(); k++)
                if (prq[k].due <= cyc_n) break;
            if (k < prq.size()) begin
                ptp_valid <= 1'b1;
                ptp_idx   <= prq[k].idx;
                ptp_data  <= mline(prq[k].line);
                ptp_err   <= is_err(prq[k].line);
                prq.delete(k);
            end
            ptr_ready <= rnd(ptr_p);
        end

    // ---- recw (rj), ctl (ce, cn, rq) and regs (core_act, drop_req) models -------------------------------------------
    typedef struct { logic [CW-1:0] c; logic [RBW-1:0] r; } rj_t;
    rj_t rjl[$];
    logic [CEW-1:0] cel[$];
    longint cet[$];                  // cycle of every control entry taken
    logic [SW-1:0] cnl[$];
    logic [RQW-1:0] rqq[$];
    int rj_p = 100, ce_pop_p = 100, ce_n = 0, cn_p = 100, cn_n = 0, ndet = 0;
    bit cn_drain = 1'b1;
    always @(posedge clk)
        if (!rst_n) begin
            ce_n = 0; cn_n = 0;
            ce_ready <= 1'b1; cn_empty <= 1'b1; rq_valid <= 1'b0; rj_ready <= 1'b1; cn_ready <= 1'b1;
            core_act <= '1; drop_req <= '0;
        end else begin
            if (rj_valid && rj_ready) begin
                rjl.push_back('{rj_core, rj_rec});
                if (rj_rec[EB + IAU2_EXC_KIND_LSB +: 8] == IAU2_X_BUSY)
                    `CHECK(fetched[rj_core*LNW +: LNW] <= rj_rec[EB + IAU2_EXC_LINE_LSB +: 32],
                           "B-050 no FETCHED count covers a BUSY line before the BUSY is staged")
            end
            rj_ready <= rnd(rj_p);
            if (ce_valid && ce_ready) begin cel.push_back(ce_data); cet.push_back(cyc_n); ce_n++; end
            if (ce_n > 0 && rnd(ce_pop_p)) ce_n--;
            ce_ready <= ce_n < 4;
            if (cn_valid && cn_ready) begin cnl.push_back(cn_slot); cn_n++; end
            else if (cn_drain && cn_n > 0) cn_n--;
            cn_empty <= cn_n == 0;
            cn_ready <= rnd(cn_p);
            if (rq_valid && rq_ready) void'(rqq.pop_front());
            rq_valid <= rqq.size() != 0;
            if (rqq.size() != 0) rq_data <= rqq[0];
            for (int c = 0; c < CORES; c++)
                if (det_taken_v && det_taken_core == c) begin
                    core_act[c] <= 1'b0;
                    drop_req[c] <= 1'b0;
                end else begin
                    if (act_on[c]) core_act[c] <= 1'b1;
                    if (drop_on[c]) drop_req[c] <= 1'b1;
                end
            if (det_taken_v) ndet++;
        end

    // ---- observation: allocations, appends, ORDER shadow, frees, events ------------------------------------------
    typedef struct { logic [SW-1:0] s; logic [IAU2_CMD_BITS-1:0] cmd; logic [RETW-1:0] ret; logic [STW-1:0] st;
                     logic [QW-1:0] q; logic [PW-1:0] pos; longint t; } al_t;
    al_t all[$];
    typedef struct { logic [QW-1:0] q; logic [PW-1:0] pos; logic [SW-1:0] s; } ap_t;
    ap_t rel[$];                     // appends that are not allocations (RETRY re-append, requeue SLOT)
    typedef struct { int d; logic [15:0] set; bit up; } r2_t;
    r2_t r2l[$];
    bit  iu [SLOTS];
    int  niu [CORES], appc [NQ], own [SLOTS];   // niu: the core's slots in use not charged to the pool (A-24)
    bit  opl [SLOTS];                          // POOL bit of the slot's take
    logic [SW-1:0] ordm [NQ*POS];
    int  nbusy = 0, nbad = 0, nstale = 0, nvac = 0, ndn = 0, nshv = 0, ncs = 0, npeek = 0, nptadm = 0, nwait = 0;
    always @(posedge clk)
        if (rst_n) begin
            if (take_v) begin
                `CHECK(!iu[al_slot], "a slot is never allocated twice (B-030, B-056)")
                `CHECK(al_st[IAU2_ST_POOL_LSB] == (niu[take_core] >= GUAR) && take_pool == al_st[IAU2_ST_POOL_LSB],
                       "B-049 A-24 POOL bit: the core already holds its guaranteed slots")
                `CHECK(app_v && ow_v && ow_slot == al_slot && ow_addr[OAW-1:PW] == app_q &&
                       ow_addr[PW-1:0] == PW'(appc[app_q]), "B-031 ORDER[q][appended mod POS] := slot, appended++")
                `CHECK((app_q >> QL) == al_st[IAU2_ST_BITS +: DW], "B-031 append to a queue of the slot's drive")
                `CHECK(al_st[STX + IAU2_STX_NOTICED_LSB +: 8] == nt[al_slot],
                       "B-032, B-158 noticed carried from the slot's last life (0 in the first pass)")
                iu[al_slot] = 1'b1;
                own[al_slot] = take_core;
                opl[al_slot] = al_st[IAU2_ST_POOL_LSB];
                niu[take_core] += !take_pool;
                all.push_back('{al_slot, al_cmd, al_ret, al_st, app_q, ow_addr[PW-1:0], cyc_n});
            end else if (app_v) begin
                `CHECK(ow_v && ow_addr[OAW-1:PW] == app_q && ow_addr[PW-1:0] == PW'(appc[app_q]),
                       "re-append: ORDER[q][appended mod POS] at the edge of appended++")
                rel.push_back('{app_q, ow_addr[PW-1:0], ow_slot});
            end
            if (app_v) appc[app_q]++;
            if (ow_v) ordm[ow_addr] = ow_slot;
            if (cmpset_v) begin appc[cmpset_q] = cmpset_val; ncs++; end
            if (rst2_v) begin
                for (int k = 0; k < QPD; k++) appc[rst2_d * QPD + k] = 0;
                r2l.push_back('{rst2_d, rst2_set, 1'b0});
            end
            if (upq_v) r2l.push_back('{upq_d, 16'd0, 1'b1});
            if (free_v) begin   // niu from the take-time record, so a wrong POOL bit or core at the free fails here
                `CHECK(free_core == CW'(own[free_slot]) && free_pool == opl[free_slot],
                       "B-049 B-099 A-24 a free carries the core and POOL bit of its slot's take")
                iu[free_slot] = 1'b0; niu[own[free_slot]] -= !opl[free_slot]; fpend[free_slot] = 1'b0;
            end
            if (inc_busy) nbusy++;
            if (inc_bad) nbad++;
            if (inc_stale) nstale++;
            if (u_in.vac) nvac++;
            if (u_in.cm_s2 && u_in.cm_rt) npeek++;
            if (take_v && u_in.a_pt_q) nptadm++;
            if (al_v && !ph_rd && !al_ready) nwait++;
            if (dn_v) ndn++;
            if (shut_v) nshv++;
        end


    // ---- B-040 model: at J_LOAD (abort_hold stable) split every queue's unannounced tail into CANCEL and keep by
    // (core, cb_arg) of the slot's allocation; at J_CE compare CANCEL order, the kept ORDER entries and their
    // order, the new tail and n with it (every ABORT of every program, directed and random)
    logic [SW-1:0] sl_arg_c [SLOTS];
    logic [63:0]   sl_arg [SLOTS];
    logic [SW-1:0] mn_keep [QPD][$];
    logic [SW-1:0] mn_can [$];
    logic [15:0]   mn_ann [QPD], mn_set [QPD];
    int  mn_c0, nab_amb = 0, nabchk = 0, nab_k2 = 0, nab_can = 0;
    bit  mn_on = 1'b0, mn_amb = 1'b0;
    logic [SW-1:0] mn_all [$];
    always @(posedge clk)
        if (!rst_n) mn_on = 1'b0;
        else begin
            if (take_v) begin sl_arg[al_slot] = al_ret[IAU2_RET_CB_ARG_LSB +: 64]; sl_arg_c[al_slot] = al_ret[IAU2_RET_BITS +: CW]; end
            if (u_in.i_v_q && u_in.js_q == J_LOAD) begin
                mn_on = 1'b1; mn_amb = 1'b0; mn_all.delete(); mn_c0 = cnl.size(); mn_can.delete();
                for (int k = 0; k < QPD; k++) begin
                    int q, n;
                    logic [15:0] ann, app;
                    q = int'(u_in.di) * QPD + k;
                    ann = cmp_ann[k*QCW +: QCW]; app = cmp_app[k*QCW +: QCW];
                    n = int'(16'(app - ann));
                    mn_ann[k] = ann; mn_keep[k].delete();
                    for (int i = 0; i < n; i++) begin
                        logic [SW-1:0] sx;
                        sx = ordm[q * POS + (int'(ann) + i) % POS];
                        mn_all.push_back(sx);
                        if (iu[sx] && sl_arg_c[sx] == u_in.i_c_q && sl_arg[sx] == u_in.i_d_q[IAU2_DESC_CB_ARG_LSB +: 64]) mn_can.push_back(sx);
                        else mn_keep[k].push_back(sx);
                    end
                end
            end
            if (mn_on && free_v)   // the tb frees slots of any state; a slot freed during compaction is not predictable
                foreach (mn_all[i]) if (mn_all[i] == free_slot) mn_amb = 1'b1;
            if (mn_on && cmpset_v) mn_set[cmpset_q % QPD] = cmpset_val;
            if (mn_on && u_in.i_v_q && u_in.js_q == J_CE) begin
                bit k2;
                mn_on = 1'b0; k2 = 1'b0;
                if (mn_amb) nab_amb++; else begin nabchk++;
                `CHECK(cnl.size() - mn_c0 == mn_can.size(), "B-040 the CANCEL slots are the unannounced (core, cb_arg) matches")
                for (int i = 0; i < mn_can.size(); i++) `CHECK(cnl[mn_c0 + i] == mn_can[i], "B-040 CANCEL in queue, then position order")
                `CHECK(u_in.n_q == 16'(mn_can.size()), "B-040 the entry's n is the number cancelled")
                for (int k = 0; k < QPD; k++) begin
                    int q;
                    q = int'(u_in.di) * QPD + k;
                    `CHECK(mn_set[k] == 16'(mn_ann[k] + mn_keep[k].size()), "B-040 appended := announced + kept")
                    for (int i = 0; i < mn_keep[k].size(); i++)
                        `CHECK(ordm[q * POS + (int'(mn_ann[k]) + i) % POS] == mn_keep[k][i],
                               "B-040 the kept slots keep their order, packed behind announced")
                    if (mn_keep[k].size() >= 2) k2 = 1'b1;
                end
                if (k2 && mn_can.size() > 0) nab_k2++;
                nab_can += mn_can.size();
                end
            end
        end

    // ---- program helpers ---------------------------------------------------------------------------------------
    typedef struct { int c; logic [31:0] line; bit half; logic [DBW-1:0] d; } sd_t;
    task automatic cyc(int n = 1); repeat (n) @(negedge clk); endtask
    function automatic logic [DBW-1:0] dsc(int op, int drive, int count, logic [63:0] lba = 0, logic [63:0] bufa = 0,
                                         logic [63:0] arg = 0, int fl = 0, int cbi = 7, int nent = 0);
        logic [DBW-1:0] d;
        d = '0;
        d[IAU2_DESC_OP_LSB +: 8] = op;
        d[IAU2_DESC_FLAGS_LSB +: 8] = fl;
        d[IAU2_DESC_DRIVE_LSB +: 7] = drive;
        d[IAU2_DESC_COUNT_LSB +: 16] = count - 1;
        d[IAU2_DESC_CB_IDX_LSB +: 8] = cbi;
        d[IAU2_DESC_NENT_LSB +: 16] = nent;
        d[IAU2_DESC_LBA_LSB +: 64] = lba;
        d[IAU2_DESC_BUF_LSB +: 64] = bufa;
        d[IAU2_DESC_CB_ARG_LSB +: 64] = arg;
        return d;
    endfunction
    function automatic sd_t push(int c, logic [DBW-1:0] d);
        sd_t s;
        s.c = c; s.line = fn[c] / 2; s.half = fn[c] % 2; s.d = d;
        fn[c]++;
        fq[c].push_back('{s.line, s.half, d});
        return s;
    endfunction
    function automatic bit busy();
        busy = ds_v || u_in.i_v_q || u_in.a_v_q || u_in.inj_v_q || u_in.ow_v_q || u_in.cn_v_q || prq.size() != 0 ||
               u_in.ptr_v_q || int_req || u_in.infl_q || f_req || f_inf || fsl.size() != 0 || c_req || c_inf ||
               cops.size() != 0 || ptp_valid || u_in.cs_v_q;
        for (int c = 0; c < CORES; c++) if (fq[c].size() != 0 && !fdef[c]) busy = 1'b1;
    endfunction
    task automatic idle(int max = 40000);
        int q, t;
        q = 0; t = 0;
        while (q < 12) begin
            cyc();
            t++;
            if (t > max) $fatal(1, "TIMEOUT idle (%m) t=%0d", cyc_n);
            q = busy() ? 0 : q + 1;
        end
    endtask
    task automatic do_reset();
        cyc();
        rst_n = 1'b0;
        rj_p = 100; ce_pop_p = 100; cn_p = 100; cn_drain = 1'b1; ptr_p = 100; ds_gap = 0; db_ready = 1'b1;
        tick = 2'd1; drv_queues = '0; act_on = '0; drop_on = '0;
        for (int c = 0; c < CORES; c++) begin fq[c].delete(); fn[c] = 0; fdef[c] = 1'b0; nh1[c] = 0; niu[c] = 0; end
        for (int s = 0; s < SLOTS; s++) begin iu[s] = 1'b0; nt[s] = 8'd0; fpend[s] = 1'b0; end
        for (int q = 0; q < NQ; q++) appc[q] = 0;
        for (int d = 0; d < ND; d++) begin maxb[d] = 17'd65536; shf[d] = 5'd9; end
        all.delete(); rel.delete(); r2l.delete(); rjl.delete(); cel.delete(); cnl.delete(); rqq.delete(); perr.delete();
        fsl.delete(); cops.delete(); ttk.delete(); cet.delete();
        cyc(8);
        rst_n = 1'b1;
        cyc(2);
    endtask
    task automatic qstate(int q, bit cr);
        qst_q = q; qst_create = cr; qst_v = 1'b1;
        cyc();
        qst_v = 1'b0;
        cyc();
    endtask
    task automatic attach(int d, int mb = 65536, int sh = 9, int ncreate = QPD);
        maxb[d] = mb; shf[d] = sh;
        drv_queues[d*2 +: 2] = QPD;
        att_drive = d; att_v = 1'b1;
        cyc();
        att_v = 1'b0;
        cyc();
        for (int k = 0; k < ncreate; k++) qstate(d * QPD + k, 1'b1);
    endtask
    task automatic complete(int q, int sqhd);     // one processed CQ entry (cu at most every other cycle)
        cu_q = q; cu_sqhd = sqhd; cu_v = 1'b1;
        cyc();
        cu_v = 1'b0;
        cyc(3);
    endtask
    task automatic free_slot_q(int s);
        if (!fpend[s]) begin fpend[s] = 1'b1; fsl.push_back(s); end
    endtask
    function automatic logic [RBW-1:0] xrej(sd_t s, bit busy, logic [15:0] st, logic [31:0] slot = NONE);
        logic [RBW-1:0] r;
        r = '0;
        r[IAU2_REC_CB_ARG_LSB +: 64] = s.d[IAU2_DESC_CB_ARG_LSB +: 64];
        r[IAU2_REC_STATUS_LSB +: 16] = st;
        r[IAU2_REC_CB_IDX_LSB +: 8]  = s.d[IAU2_DESC_CB_IDX_LSB +: 8];
        r[IAU2_REC_FLAGS_LSB +: 8]   = IAU2_RF_VALID | IAU2_RF_EXC;
        r[EB + IAU2_EXC_SLOT_LSB +: 32] = slot;
        r[EB + IAU2_EXC_KIND_LSB +: 8]  = busy ? IAU2_X_BUSY : IAU2_X_BAD_DESC;
        r[EB + IAU2_EXC_DRIVE_LSB +: 8] = {1'b0, s.d[IAU2_DESC_DRIVE_LSB +: 7]};
        if (busy) begin
            r[EB + IAU2_EXC_HALF_LSB +: 8]  = s.half;
            r[EB + IAU2_EXC_LINE_LSB +: 32] = s.line;
        end
        return r;
    endfunction
    task automatic exp_rej(sd_t s, bit busy, logic [15:0] st, logic [31:0] slot = NONE);
        `CHECK(rjl.size() != 0, $sformatf("B-030 a rejection staged for core %0d line %0d half %0d", s.c, s.line, s.half))
        `CHECK(rjl[0].c == s.c && rjl[0].r == xrej(s, busy, st, slot),
               $sformatf("B-023..B-030 rejection record (exp status %h busy %0d): got %h", st, busy, rjl[0].r))
        void'(rjl.pop_front());
    endtask
    task automatic exp_adm(sd_t s, int pti = -1, output logic [SW-1:0] slot);
        al_t a;
        logic [DBW-1:0] d;
        `CHECK(all.size() != 0, "B-031 an allocation for the admitted descriptor")
        a = all.pop_front();
        d = s.d;
        slot = a.s;
        `CHECK(a.cmd[IAU2_CMD_OP_LSB +: 4] == d[3:0] && a.cmd[IAU2_CMD_FLAGS_LSB +: 3] == d[IAU2_DESC_FLAGS_LSB +: 3] &&
               a.cmd[IAU2_CMD_SLBA_LSB +: 64] == (pti >= 0 ? 64'(pti) : d[IAU2_DESC_LBA_LSB +: 64]) &&
               a.cmd[IAU2_CMD_BUF_LSB +: 64] == d[IAU2_DESC_BUF_LSB +: 64] &&
               a.cmd[IAU2_CMD_NLB_LSB +: 16] == d[IAU2_DESC_COUNT_LSB +: 16] &&
               a.cmd[IAU2_CMD_NENT_LSB +: 16] == d[IAU2_DESC_NENT_LSB +: 16], "B-032 command memory word")
        `CHECK(a.ret[IAU2_RET_CB_ARG_LSB +: 64] == d[IAU2_DESC_CB_ARG_LSB +: 64] &&
               a.ret[IAU2_RET_CB_IDX_LSB +: 8] == d[IAU2_DESC_CB_IDX_LSB +: 8] && a.ret[IAU2_RET_BITS +: CW] == s.c,
               "B-032 return memory word")
        `CHECK(a.st[IAU2_ST_TICK_LSB +: 2] == tick && a.st[IAU2_ST_BITS +: DW] == d[IAU2_DESC_DRIVE_LSB +: DW] &&
               (a.st[7:0] & ~8'((1 << IAU2_ST_POOL_LSB) | 3)) == 8'd0 && a.st[STX + IAU2_STX_PEND_LSB] == 1'b0 &&
               a.st[STX + IAU2_STX_NOTICES_LSB +: 16] == 16'd0,
               "B-032 state word: tick, drive, flags 0, pend 0, notices and timeouts 0")
    endtask
    function automatic logic [CEW-1:0] xce(sd_t s, int n, int ep);
        logic [CEW-1:0] e;
        e = '0;
        e[IAU2_CE_OP_LSB +: 3]     = s.d[2:0];
        e[IAU2_CE_DRIVE_LSB +: 7]  = s.d[IAU2_DESC_DRIVE_LSB +: 7];
        e[IAU2_CE_CB_IDX_LSB +: 8] = s.d[IAU2_DESC_CB_IDX_LSB +: 8];
        e[IAU2_CE_ARG_LSB +: 64]   = s.d[IAU2_DESC_BUF_LSB +: 64];
        e[IAU2_CE_N_LSB +: 16]     = n;
        e[IAU2_CE_STATUS_LSB +: 16] = s.d[IAU2_DESC_COUNT_LSB +: 16];
        e[IAU2_CE_EP_LSB +: 8]     = ep;
        e[IAU2_CE_BITS +: CW]      = s.c;
        return e;
    endfunction
    task automatic exp_ce(sd_t s, int n, int ep = 0);
        `CHECK(cel.size() != 0 && cel[0] == xce(s, n, ep),
               $sformatf("control entry op %h n %0d ep %0d: got %h", s.d[7:0], n, ep, cel.size() ? cel[0] : '0))
        void'(cel.pop_front());
    endtask
    task automatic exp_inj(int c);
        logic [CEW-1:0] e;
        e = '0;
        e[IAU2_CE_OP_LSB +: 3] = IAU2_OP_DETACH[2:0];
        e[IAU2_CE_BITS +: CW]  = c;
        `CHECK(cel.size() != 0 && cel[0] == e, "B-045 injected DETACH entry for the dropped core")
        void'(cel.pop_front());
    endtask
    function automatic int fet(int c); return fetched[c*LNW +: LNW]; endfunction
    task automatic logs_empty(string m);
        `CHECK(all.size() == 0 && rjl.size() == 0 && cel.size() == 0 && rel.size() == 0,
               $sformatf("%s: no further outcome (all %0d rj %0d ce %0d rel %0d)", m, all.size(), rjl.size(),
                         cel.size(), rel.size()))
    endtask
    `include "in_prog.svh"
endmodule

module tb_iau2_intake;
    logic clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, checks;

    in_world #(.SLOTS(16384), .NQ(64), .QPD(2), .CORES(16), .POS(512), .GUAR(256), .PT_N(16), .PROG(0)) u_must (.clk(clk));
    in_world #(.SLOTS(16), .NQ(4), .QPD(2), .CORES(2), .POS(4), .GUAR(4), .PT_N(2), .PROG(1), .NRAND(4000))
        u_mid (.clk(clk));
    in_world #(.SLOTS(4), .NQ(2), .QPD(2), .CORES(2), .POS(4), .GUAR(1), .PT_N(1), .PROG(2), .NRAND(4000))
        u_small (.clk(clk));

    initial begin
        `TB_BEGIN
        #1 wait (u_must.done && u_mid.done && u_small.done);
        checks = u_must.checks + u_mid.checks + u_small.checks;
        `TB_END("iau2_intake")
    end
endmodule

`default_nettype wire
