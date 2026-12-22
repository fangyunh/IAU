// Bound assertions and cover points of iau2_ctl (plan Tasks 14, 15; design.md B-117..B-138, B-155, 5.3, 5.4, A-07,
// A-15). Shadows written from the rules, not from the RTL: a tick counter (B-117), the sweep's next slot (B-118), the
// reserved share (5.4), the CANCEL order (B-138), the walk's next slot (B-133). Decision rules in S2: SWP (B-119),
// RETRY / GIVEUP guard (B-123, B-124), B-135 (ctl frees a NOTICE slot only as its decision or in a DETACH walk),
// B-136 (ctl never frees an OUT slot; a quarantined slot only by an ABORT or a reset-form walk), walk targets (B-133),
// mark-waiting (B-130, B-132), squash (B-155: the younger op of a retried walk op has no effect), one op in flight
// outside walks, requests held to their grant except at a walk rewind (A-15), arb_lo (B-137), answers once per entry
// with the entry's payload (B-134), det / rw_reset / det_done (B-131), qr and requeue entries (B-128, B-129), ORDER
// reads only at unannounced positions of the marked drive and CANCEL reads below the count (B-064); a DRIVE_DOWN's
// attached bit from intake (A-21). T19 (V5.11): written bits of the CANCEL words (at the macro port) check that no
// CANCEL word is read before it was written.
`default_nettype none
/* verilator coverage_off */   // bind-module wires and shadows are not RTL code coverage; its cover points still count
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */

module iau2_ctl_sva #(
    // every width comes from the bind (the block's layout-derived localparams), none has a default
    parameter integer SLOTS,
    parameter integer CORES,
    parameter integer SW,
    parameter integer CW,
    parameter integer STW,
    parameter integer STX,
    parameter integer RETW,
    parameter integer RW,
    parameter integer TCW,
    parameter integer TKW,
    parameter integer NW,
    parameter integer OPW,
    parameter integer CNW,
    parameter integer CEW,
    parameter integer NTW,
    parameter integer EAW,         // control entry arg and cb_idx fields (IAU2_CE_ARG_W, IAU2_CE_CB_IDX_W)
    parameter integer EIW,
    parameter integer XSW,
    parameter integer X_IDLE,      // control engine state codes (the block's localparams)
    parameter integer X_CRD,
    parameter integer X_RD,
    parameter integer X_LD,
    parameter integer X_OP,
    parameter integer X_ANS,
    parameter integer X_RST,
    parameter integer X_MK,
    parameter integer X_MRD,
    parameter integer X_WK,
    parameter integer X_UP,
    parameter integer X_DET,
    parameter integer DW,
    parameter integer GNW,
    parameter integer WNW,
    parameter integer OAW,
    parameter integer RQW,
    parameter integer QCW,
    parameter integer PW,
    parameter integer NDRIVE,
    parameter integer QPD,
    parameter integer CND,         // CANCEL depth and address bits (QPD x POS)
    parameter integer CAW
) (
    input wire              clk,
    input wire              rst_n,
    input wire              ph_rd,
    input wire [TCW-1:0]    tick_cyc,
    input wire [TKW-1:0]    tick,
    input wire              swp_due,
    input wire              ce_valid,
    input wire [CEW-1:0]    ce_data,
    input wire              ce_ready,
    input wire              cn_valid,
    input wire [SW-1:0]     cn_slot,
    input wire              cn_ready,
    input wire              cn_empty,
    input wire              ctl_req,
    input wire [SW-1:0]     ctl_slot,
    input wire              ctl_gnt,
    input wire              swp_req,
    input wire [SW-1:0]     swp_slot,
    input wire              swp_gnt,
    input wire [SW-1:0]     s2_slot,
    input wire              s2_inuse,
    input wire [RETW-1:0]   s2_ret,
    input wire [STW-1:0]    s2_st,
    input wire              ctl_s2_wr,
    input wire [STW-1:0]    ctl_s2_st,
    input wire              ctl_s2_free,
    input wire              swp_s2_wr,
    input wire [STW-1:0]    swp_s2_st,
    input wire              swp_s2_free,
    input wire              lo_valid,
    input wire              lo_s2,
    input wire [CW-1:0]     lo_core,
    input wire              lo_two,
    input wire [2*RW-1:0]   lo_rec,
    input wire              lo_ready,
    input wire [CORES-1:0]  det,
    input wire [CORES-1:0]  rw_busy,
    input wire              rw_reset_v,
    input wire [CW-1:0]     rw_reset_core,
    input wire              det_done_v,
    input wire [CW-1:0]     det_done_core,
    input wire              qr_v,
    input wire [DW-1:0]     qr_d,
    input wire              rq_valid,
    input wire [RQW-1:0]    rq_data,
    input wire              rq_ready,
    input wire              orc_v,
    input wire [OAW-1:0]    orc_addr,
    input wire              orc_gnt,
    input wire              inc_timeouts,
    input wire              q_inc,
    input wire              inc_overrun,
    // internals
    input wire              sw_run_q,
    input wire              start,
    input wire              w1_q,
    input wire              w2_q,
    input wire              c1_q,
    input wire              c2_q,
    input wire              ans_q,
    input wire              crd_q,
    input wire              x_pop,
    input wire              ce_full,
    input wire              ce_empty,
    input wire [XSW-1:0]    xs_q,
    input wire [OPW-1:0]    e_op,
    input wire [NW-1:0]     e_n,
    input wire [NTW-1:0]    e_ep,
    input wire [CW-1:0]     e_core,
    input wire [EAW-1:0]    e_arg,
    input wire [EIW-1:0]    e_cbi,
    input wire [CNW-1:0]    ccnt_q,
    input wire              k2_q,
    input wire              c_fail,
    input wire              c_rty,
    input wire              dead_q,
    input wire [DW-1:0]     e_d,
    input wire [DW-1:0]     md_q,
    input wire [WNW-1:0]    wn_q,
    input wire [QCW-1:0]    mp_q,
    input wire [QCW-1:0]    m_ann,
    input wire [QCW-1:0]    m_app,
    input wire [NDRIVE*GNW-1:0] dsx_q,
    input wire [NDRIVE-1:0] dx_q,
    input wire              cn_me,         // the CANCEL macro port (u_cn): enable, write, address
    input wire              cn_mw,
    input wire [CAW-1:0]    cn_ma
);
    `include "iau2_defs.vh"
    localparam int SWEEP_K = iau2_sweep_k(SLOTS);
    localparam int SBW = IAU2_ST_BITS;
    localparam logic [OPW-1:0] O_RETRY = IAU2_OP_RETRY[OPW-1:0], O_GIVEUP = IAU2_OP_GIVEUP[OPW-1:0];
    localparam logic [OPW-1:0] O_ABORT = IAU2_OP_ABORT[OPW-1:0], O_DD = IAU2_OP_DRIVE_DOWN[OPW-1:0];
    localparam logic [OPW-1:0] O_RA = IAU2_OP_DRIVE_RETRY_ALL[OPW-1:0], O_GA = IAU2_OP_DRIVE_GIVEUP_ALL[OPW-1:0];
    localparam logic [OPW-1:0] O_DT = IAU2_OP_DETACH[OPW-1:0], O_SD = IAU2_OP_SHUTDOWN[OPW-1:0];
    wire wcyc = !ph_rd;
    wire [SBW-1:0] sb = s2_st[SBW-1:0];
    wire s_cb = sb[IAU2_ST_CB_LSB], s_ntc = sb[IAU2_ST_NOTICE_LSB], s_prk = sb[IAU2_ST_PARKED_LSB];
    wire s_out = sb[IAU2_ST_OUT_LSB];
    wire [CW-1:0] s_core = s2_ret[IAU2_RET_BITS +: CW];
    wire [NTW-1:0] s_ntd = s2_st[STX + IAU2_STX_NOTICED_LSB +: NTW];
    wire dec = (e_op == O_RETRY) || (e_op == O_GIVEUP);
    wire e_wk = e_op == O_DD || e_op == O_RA || e_op == O_GA || e_op == O_DT || e_op == O_SD;
    wire [DW-1:0] s_drv = s2_st[SBW +: DW];
    wire w_op = c2_q && xs_q == X_WK;                       // a walk op's S2 (squashed ones included)
    wire m_op = c2_q && xs_q == X_OP && e_wk;               // a mark-waiting op's S2

    // ---- B-117: an independent tick counter --------------------------------------------------------------------
    logic [TCW-1:0] sh_tc;
    logic [TKW-1:0] sh_tk;
    always @(posedge clk)
        if (!rst_n) begin sh_tc <= '0; sh_tk <= '0; end
        else if (tick_cyc == 0) sh_tc <= '0;
        else if (sh_tc + 1 >= tick_cyc) begin sh_tc <= '0; sh_tk <= sh_tk + 1'b1; end
        else sh_tc <= sh_tc + 1'b1;
    a_tick: assert property (@(posedge clk) disable iff (!rst_n) tick == sh_tk);

    // ---- B-118: the sweep visits slots ascending from 0, a retried slot again -----------------------------------
    logic [SW:0] sh_nx;              // the slot the next SWP op must name
    always @(posedge clk)
        if (!rst_n) sh_nx <= '0;
        else if (start) sh_nx <= '0;
        else if (w2_q) sh_nx <= (lo_valid && lo_s2 && !lo_ready) ? s2_slot : s2_slot + 1'b1;
    a_asc:  assert property (@(posedge clk) disable iff (!rst_n) swp_req |-> swp_slot == sh_nx[SW-1:0] && sh_nx < SLOTS);
    // a pass ends only after the answer of slot SLOTS-1 that is not a retry (unless TICK_CYC = 0 stops the sweep)
    a_pend: assert property (@(posedge clk) disable iff (!rst_n)
        ($fell(sw_run_q) && $past(tick_cyc != 0)) |-> $past(w2_q) && $past(s2_slot) == SLOTS - 1 &&
                                                       !$past(lo_valid && lo_s2 && !lo_ready));
    c_pass: cover property (@(posedge clk) disable iff (!rst_n) $fell(sw_run_q) && $past(tick_cyc != 0));
    a_soff: assert property (@(posedge clk) disable iff (!rst_n) $rose(swp_req) |-> $past(tick_cyc != 0));
    // design.md 5.4: swp_due in the SWEEP_K-th arbitration (write) cycle after SWP's last grant, while a pass runs
    int unsigned sh_nd;
    always @(posedge clk)
        if (!rst_n || !sw_run_q) sh_nd <= 0;
        else if (ph_rd) sh_nd <= swp_gnt ? 0 : sh_nd + 1;
    a_due:  assert property (@(posedge clk) disable iff (!rst_n) wcyc && $past(sw_run_q) && sw_run_q |->
        swp_due == (sh_nd >= SWEEP_K - 1));
    a_due0: assert property (@(posedge clk) disable iff (!rst_n) !sw_run_q && !$past(sw_run_q) |-> !swp_due);

    // ---- B-119: SWP decision in S2 -------------------------------------------------------------------------------
    wire [TKW-1:0] age = tick - sb[IAU2_ST_TICK_LSB +: TKW];
    wire tmo = s2_inuse && !s_prk && !s_cb && age[TKW-1];   // (tick - stamp) mod 4 >= 2
    a_sw_no:   assert property (@(posedge clk) disable iff (!rst_n) w2_q && !tmo |-> !swp_s2_wr && !(lo_valid && lo_s2));
    a_sw_orph: assert property (@(posedge clk) disable iff (!rst_n) w2_q && tmo && det[s_core] |->
        swp_s2_wr && swp_s2_st == (s2_st | (1 << IAU2_ST_CB_LSB)) && !(lo_valid && lo_s2));
    // quarantined++ (q_inc, one cycle later) exactly for a slot that becomes CB without NOTICE from a live slot
    a_qinc: assert property (@(posedge clk) disable iff (!rst_n) q_inc == $past(
        (w2_q && swp_s2_wr && swp_s2_st[IAU2_ST_CB_LSB] && !s_cb) ||
        (c2_q && ctl_s2_wr && ctl_s2_st[IAU2_ST_CB_LSB] && !ctl_s2_st[IAU2_ST_NOTICE_LSB])));
    a_sw_tmo:  assert property (@(posedge clk) disable iff (!rst_n) w2_q && tmo && !det[s_core] |->
        lo_valid && lo_s2 && lo_two && lo_core == s_core && swp_s2_wr == lo_ready &&
        lo_rec[RW + IAU2_EXC_KIND_LSB +: IAU2_EXC_KIND_W] == IAU2_X_TIMEOUT &&
        lo_rec[RW + IAU2_EXC_SLOT_LSB +: IAU2_EXC_SLOT_W] == s2_slot &&
        swp_s2_st[SBW-1:0] == (sb | (1 << IAU2_ST_PARKED_LSB) | (1 << IAU2_ST_NOTICE_LSB) | (1 << IAU2_ST_OUT_LSB)) &&
        swp_s2_st[STX + IAU2_STX_PEND_LSB] && swp_s2_st[STX + IAU2_STX_NOTICED_LSB +: NTW] == NTW'(s_ntd + 1'b1));
    a_sw_cnt:  assert property (@(posedge clk) disable iff (!rst_n) inc_timeouts == $past(w2_q && tmo && !det[s_core] && lo_ready));
    a_sw_free: assert property (@(posedge clk) disable iff (!rst_n) !swp_s2_free);

    // ---- B-123, B-124: a decision exec changes nothing unless in use, NOTICE and noticed = ep -------------------
    a_guard: assert property (@(posedge clk) disable iff (!rst_n) c2_q && dec && !(s2_inuse && s_ntc && s_ntd == e_ep) |->
        !ctl_s2_wr && !ctl_s2_free && !(lo_valid && lo_s2));
    // B-135: ctl frees a NOTICE slot only as the decision of that notice
    a_ntc_free: assert property (@(posedge clk) disable iff (!rst_n) c2_q && ctl_s2_free && s2_inuse && s_ntc |->
        (dec && s_ntd == e_ep) || (w_op && e_op == O_DT));
    // B-136, 3e exactly-once: ctl never frees a slot that may still be at a drive (OUT); a quarantined slot (CB, no
    // NOTICE) leaves by FIN or CTL only (iau2_store_sva a_q_free). No ctl rule "a quarantined slot is freed only by an
    // ABORT": RETRY and GIVEUP act only on NOTICE slots (a_guard), so it could not fail
    a_out_free: assert property (@(posedge clk) disable iff (!rst_n) c2_q && ctl_s2_free && s2_inuse |-> !s_out);
    a_q_free:   assert property (@(posedge clk) disable iff (!rst_n) c2_q && ctl_s2_free && s2_inuse && s_cb && !s_ntc |->
        e_op == O_ABORT || (w_op && (e_op == O_RA || e_op == O_GA) && !dead_q));
    // ctl answers only its own S2 (the store takes the client named by s2_cl)
    a_own: assert property (@(posedge clk) disable iff (!rst_n) !c2_q |-> !ctl_s2_wr && !ctl_s2_free);
    a_wown: assert property (@(posedge clk) disable iff (!rst_n) !w2_q |-> !swp_s2_wr);

    // ---- B-155, A-15: one op in flight per client; a request held to its grant -------------------------------
    // CTL: one op in flight outside walks; a walk keeps two (the store grants at most one per write cycle)
    a_xs_legal: assert property (@(posedge clk) disable iff (!rst_n) xs_q <= X_DET);   // X_DET is the last state code (X_NST - 1)
    // B-122, B-131 (T24): a core's det flag is set only while its DETACH entry executes (one entry at a time, so one flag):
    // nonzero det means the executor is out of IDLE on a DETACH head entry whose core has the flag (the premise that makes a
    // GIVEUP op never see a detached core's flag; T24 equivalence of the dropped ~s_dt term of the GIVEUP final record)
    a_det: assert property (@(posedge clk) disable iff (!rst_n) (|det) |-> $onehot(det) && xs_q != X_IDLE && e_op == O_DT && det[e_core]);
    a_c1: assert property (@(posedge clk) disable iff (!rst_n) xs_q != X_WK && ($past(ctl_gnt) || $past(ctl_gnt, 2)) |->
        !ctl_req);
    a_w1: assert property (@(posedge clk) disable iff (!rst_n) $past(swp_gnt) || $past(swp_gnt, 2) |-> !swp_req);
    a_ch: assert property (@(posedge clk) disable iff (!rst_n) ctl_req && !ctl_gnt && !c_rty |=> ctl_req && $stable(ctl_slot));
    a_wh: assert property (@(posedge clk) disable iff (!rst_n) swp_req && !swp_gnt |=> swp_req && $stable(swp_slot));
    a_cg: assert property (@(posedge clk) disable iff (!rst_n) ctl_gnt |-> $past(ctl_req) && ph_rd);
    a_wg: assert property (@(posedge clk) disable iff (!rst_n) swp_gnt |-> $past(swp_req) && ph_rd);

    // ---- B-122, B-134, B-138: entries in order one at a time; ABORT ops name the CANCEL entries in order --------
    logic [SW-1:0] sh_cn [$];
    always @(posedge clk)
        if (!rst_n) sh_cn.delete();
        else begin
            if (cn_valid && cn_ready) sh_cn.push_back(cn_slot);
            if (c2_q && e_op == O_ABORT && !(lo_valid && lo_s2 && !lo_ready)) begin
                a_cn_ord: assert (sh_cn.size() != 0 && s2_slot == sh_cn[0]);
                if (sh_cn.size() != 0) void'(sh_cn.pop_front());
            end
        end
    // A-07: cn_empty is exact (an ABORT compaction starts only on an empty CANCEL): shadow count of pushes and reads
    int unsigned sh_cn_n;
    always @(posedge clk)
        if (!rst_n) sh_cn_n <= 0;
        else sh_cn_n <= sh_cn_n + (cn_valid && cn_ready) - crd_q;
    a_cn_e:   assert property (@(posedge clk) disable iff (!rst_n) cn_empty == (sh_cn_n == 0));
    a_cn_rd:  assert property (@(posedge clk) disable iff (!rst_n) crd_q |-> ph_rd && ccnt_q != 0);
    a_cn_wr:  assert property (@(posedge clk) disable iff (!rst_n) cn_ready |-> wcyc);
    // T19 (V5.11, B-064): no CANCEL word is read before it was written (the shadow is not reset: neither is the SRAM)
    bit [CND-1:0] cn_wr;
    initial cn_wr = CND'(0);
    always @(posedge clk) if (cn_me && cn_mw) cn_wr[cn_ma] <= 1'b1;
    a_cn_wrb: assert property (@(posedge clk) disable iff (!rst_n) cn_me && !cn_mw |-> cn_wr[cn_ma]);
    a_ce_fall: assert property (@(posedge clk) disable iff (!rst_n) $fell(ce_ready) |-> $past(ce_valid && ce_ready));
    a_pop:    assert property (@(posedge clk) disable iff (!rst_n) x_pop |-> !ce_empty);
    a_rt_slot: assert property (@(posedge clk) disable iff (!rst_n) ctl_req && dec |-> ctl_slot == e_n[SW-1:0]);
    a_ops:    assert property (@(posedge clk) disable iff (!rst_n) ctl_req |-> !ce_empty &&
        (xs_q == X_OP || xs_q == X_WK) && (xs_q == X_WK) == (e_wk && xs_q != X_OP));
    // answers: offered only without an S2 record, held with the payload while not taken; once per entry
    a_s2rd:   assert property (@(posedge clk) disable iff (!rst_n) lo_valid && lo_s2 |-> ph_rd && (w2_q || c2_q));
    // an S2 record comes only from a slot in use (its RET / ST written: a known payload, A-15)
    a_lo_iu:  assert property (@(posedge clk) disable iff (!rst_n) lo_valid && lo_s2 |-> s2_inuse);
    // plan 6: a waiting answer stays offered with its payload unchanged until taken; S2 records (lo_s2 = 1) use the
    // port only in their S2 cycle and are re-offered by their op's retry (B-119, B-124, B-125, B-137)
    logic [CW+2*RW:0] ans_sh;
    bit               ans_w;
    always @(posedge clk)
        if (!rst_n) ans_w <= 1'b0;
        else if (lo_valid && !lo_s2) begin ans_w <= !lo_ready; ans_sh <= {lo_core, lo_two, lo_rec}; end
    a_lo_hold: assert property (@(posedge clk) disable iff (!rst_n) ans_w |->
        lo_valid && (lo_s2 || {lo_core, lo_two, lo_rec} == ans_sh));
    a_ans_1:  assert property (@(posedge clk) disable iff (!rst_n) lo_valid && !lo_s2 && lo_ready |-> x_pop);
    a_ans_2:  assert property (@(posedge clk) disable iff (!rst_n) $past(lo_valid && !lo_s2 && lo_ready) |-> !ans_q);
    // B-125, B-134: an answer is the head entry's (ABORT or a drive command, never DETACH): its core, buf, cb_idx;
    // cdw0 = ABORT: bit 0 nothing cancelled; drive commands: IOs parked, resent or ended
    a_ans_ab: assert property (@(posedge clk) disable iff (!rst_n) lo_valid && !lo_s2 |->
        (e_op == O_ABORT || (e_wk && e_op != O_DT)) &&
        lo_core == e_core && lo_rec[IAU2_REC_CB_ARG_LSB +: IAU2_REC_CB_ARG_W] == e_arg &&
        lo_rec[IAU2_REC_CB_IDX_LSB +: IAU2_REC_CB_IDX_W] == e_cbi && !lo_two &&
        lo_rec[IAU2_REC_CDW0_LSB +: IAU2_REC_CDW0_W] == ((e_op == O_ABORT) ? IAU2_REC_CDW0_W'(e_n == 0) : IAU2_REC_CDW0_W'(wn_q)));

    // ---- walks (B-126..B-133, B-155) -------------------------------------------------------------------------
    // B-133: a walk changes, records or requeues only an in-use slot of its target (DETACH: core; SHUTDOWN: any)
    wire w_tgt = s2_inuse && ((e_op == O_DT) ? s_core == e_core : (e_op == O_SD) || s_drv == e_d);
    a_wk_tgt: assert property (@(posedge clk) disable iff (!rst_n)
        w_op && (ctl_s2_wr || ctl_s2_free || (lo_valid && lo_s2) || rq_valid) |-> w_tgt && !k2_q);
    // B-133: live walk ops visit slots 0..SLOTS-1 ascending, a retried one again; the walk ends after slot SLOTS-1
    logic [SW:0] sh_w;
    always @(posedge clk)
        if (!rst_n || xs_q != X_WK) sh_w <= '0;
        else if (c2_q && !k2_q) sh_w <= c_fail ? s2_slot : s2_slot + 1'b1;
    a_wk_asc: assert property (@(posedge clk) disable iff (!rst_n) w_op && !k2_q |-> s2_slot == sh_w[SW-1:0] && sh_w < SLOTS);
    a_wk_end: assert property (@(posedge clk) disable iff (!rst_n) $past(xs_q == X_WK) && xs_q != X_WK |->
        $past(w_op && !k2_q && !c_fail) && $past(s2_slot) == SLOTS - 1);
    // B-155: only a walk squashes; the squashed op was granted in the S2 cycle of an older op that retried, and has
    // no effect (no write, free, record, requeue entry, count or quarantine)
    a_kill:   assert property (@(posedge clk) disable iff (!rst_n) c2_q && k2_q |->
        xs_q == X_WK && $past(c_rty && ctl_gnt, 2) && !ctl_s2_wr && !ctl_s2_free && !lo_s2 && !rq_valid);
    a_kill_n: assert property (@(posedge clk) disable iff (!rst_n) $past(c2_q && k2_q) |-> !q_inc && wn_q == $past(wn_q));
    // mark-waiting (B-130, B-132): WAIT only on an in-use slot of the marked drive, not CB; nothing else
    a_mk:     assert property (@(posedge clk) disable iff (!rst_n) m_op |-> !ctl_s2_free && !lo_s2 &&
        ctl_s2_wr == (s2_inuse && s_drv == md_q && !s_cb) &&
        (!ctl_s2_wr || ctl_s2_st == (s2_st | (1 << IAU2_ST_WAIT_LSB))));
    // B-064, B-130: ORDER reads only at an unannounced position of the marked drive's queue, held to the grant
    a_orc:    assert property (@(posedge clk) disable iff (!rst_n) orc_v |-> xs_q == X_MRD &&
        QCW'(mp_q - m_ann) < QCW'(m_app - m_ann) && orc_addr[PW-1:0] == mp_q[PW-1:0] &&
        orc_addr[OAW-1:PW] / QPD == md_q);
    a_orch:   assert property (@(posedge clk) disable iff (!rst_n) orc_v && !orc_gnt |=> orc_v && $stable(orc_addr));
    // B-131: det rises only at a DETACH start, falls only with det_done; det_done = rw_reset, one cycle after
    // rw_busy of the core was 0, once per DETACH (it pops the entry)
    a_det_up: assert property (@(posedge clk) disable iff (!rst_n) (det & ~$past(det)) != 0 |->
        $past(xs_q == X_IDLE && !ce_empty && e_op == O_DT) && (det & ~$past(det)) == (CORES'(1) << $past(e_core)));
    a_det_dn: assert property (@(posedge clk) disable iff (!rst_n) ($past(det) & ~det) != 0 |->
        $past(xs_q == X_DET && x_pop) && ($past(det) & ~det) == (CORES'(1) << $past(e_core)));
    a_ddone:  assert property (@(posedge clk) disable iff (!rst_n) det_done_v |-> rw_reset_v &&
        rw_reset_core == det_done_core && !(($past(rw_busy) >> det_done_core) & 1) && $past(x_pop && e_op == O_DT) &&
        (($past(det) >> det_done_core) & 1) && !det[det_done_core]);
    a_rwr:    assert property (@(posedge clk) disable iff (!rst_n) rw_reset_v |-> det_done_v);
    // B-128: qr once per reset form, at its start, for the named drive
    a_qr:     assert property (@(posedge clk) disable iff (!rst_n) qr_v |-> xs_q == X_RST && $past(xs_q == X_IDLE) &&
        (e_op == O_RA || e_op == O_GA) && qr_d == e_d);
    // B-128, B-129: requeue entries only from a reset form: RESET(n) at the start, a SLOT per RETRY_ALL IO, UP at the
    // end; the drive named and gen = downs_x of the drive
    a_rq:     assert property (@(posedge clk) disable iff (!rst_n) rq_valid |-> (e_op == O_RA || e_op == O_GA) && !dead_q &&
        rq_data[IAU2_RQ_BITS +: DW] == e_d && rq_data[IAU2_RQ_GEN_LSB +: GNW] == dsx_q[e_d*GNW +: GNW] &&
        rq_data[IAU2_RQ_KIND_LSB +: IAU2_RQ_KIND_W] == ((xs_q == X_RST) ? IAU2_RQK_RESET : (xs_q == X_UP) ? IAU2_RQK_UP :
                                                        IAU2_RQK_SLOT) &&
        (xs_q != X_RST || rq_data[IAU2_RQ_SET_LSB +: NW] == e_n) &&
        (xs_q == X_RST || xs_q == X_UP || (w_op && e_op == O_RA && rq_data[IAU2_RQ_BITS + DW +: SW] == s2_slot)));
    a_rqh:    assert property (@(posedge clk) disable iff (!rst_n) rq_valid && !rq_ready && xs_q != X_WK |=>
        rq_valid && $stable(rq_data));
    // A-21: a DRIVE_DOWN taken for a drive not attached at intake (entry n bit 0 = 0) changes no per-drive state and
    // is answered Invalid NS or Format, whatever the drive's attached bit at exec; one taken for an attached drive is not
    a_dd_inv: assert property (@(posedge clk) disable iff (!rst_n) xs_q == X_IDLE && !ce_empty && e_op == O_DD && !e_n[IAU2_CE_N_DD_ATT_LSB]
        |=> dx_q == $past(dx_q) && dsx_q == $past(dsx_q) && xs_q == X_ANS && ans_q);
    a_dd_sts: assert property (@(posedge clk) disable iff (!rst_n) lo_valid && !lo_s2 && e_op == O_DD |->
        (lo_rec[IAU2_REC_STATUS_LSB +: IAU2_REC_STATUS_W] == IAU2_STATUS_INVALID_NAMESPACE_OR_FORMAT) == !e_n[IAU2_CE_N_DD_ATT_LSB]);

    // ---- X ----------------------------------------------------------------------------------------------------
    a_known: assert property (@(posedge clk) disable iff (!rst_n)
        !$isunknown({tick, swp_due, ce_ready, cn_ready, cn_empty, ctl_req, swp_req, lo_valid, det, inc_timeouts,
                     q_inc, inc_overrun, ctl_s2_wr, ctl_s2_free, swp_s2_wr, rq_valid, qr_v, rw_reset_v, det_done_v,
                     orc_v}));
    a_known_pl: assert property (@(posedge clk) disable iff (!rst_n)
        (!ctl_req || !$isunknown(ctl_slot)) && (!swp_req || !$isunknown(swp_slot)) &&
        (!lo_valid || !$isunknown({lo_s2, lo_core, lo_two, lo_rec})) && (!rq_valid || !$isunknown(rq_data)) &&
        (!qr_v || !$isunknown(qr_d)) && (!det_done_v || !$isunknown(det_done_core)) && (!orc_v || !$isunknown(orc_addr)));

    // ---- cover points: control states under a stall, every decision outcome (states: iau2_cover.sv c_fsm_ctl_*) --
    c_x0: cover property (@(posedge clk) disable iff (!rst_n) xs_q == X_IDLE && !ce_empty);
    c_x5: cover property (@(posedge clk) disable iff (!rst_n) xs_q == X_ANS && !lo_ready);
    c_x6: cover property (@(posedge clk) disable iff (!rst_n) xs_q == X_RST && !rq_ready);
    c_x8: cover property (@(posedge clk) disable iff (!rst_n) xs_q == X_MRD && !orc_gnt);
    c_x11: cover property (@(posedge clk) disable iff (!rst_n) xs_q == X_DET && rw_busy[e_core]);
    c_kill:  cover property (@(posedge clk) disable iff (!rst_n) c2_q && k2_q);
    c_rqf:   cover property (@(posedge clk) disable iff (!rst_n) w_op && rq_valid && !rq_ready);
    c_mkw:   cover property (@(posedge clk) disable iff (!rst_n) m_op && ctl_s2_wr);
    c_wkrf:  cover property (@(posedge clk) disable iff (!rst_n) w_op && lo_s2 && !lo_ready);
    c_tmo:   cover property (@(posedge clk) disable iff (!rst_n) w2_q && tmo && !det[s_core] && lo_ready);
    c_tfail: cover property (@(posedge clk) disable iff (!rst_n) w2_q && tmo && !det[s_core] && !lo_ready);
    c_orph:  cover property (@(posedge clk) disable iff (!rst_n) w2_q && tmo && det[s_core]);
    c_due:   cover property (@(posedge clk) disable iff (!rst_n) swp_due && swp_req && wcyc);
    c_ovr:   cover property (@(posedge clk) disable iff (!rst_n) inc_overrun);
    c_stale: cover property (@(posedge clk) disable iff (!rst_n) c2_q && dec && !(s2_inuse && s_ntc && s_ntd == e_ep));
    c_rtw:   cover property (@(posedge clk) disable iff (!rst_n) c2_q && e_op == O_RETRY && ctl_s2_wr && !s_cb);
    c_qr:    cover property (@(posedge clk) disable iff (!rst_n) c2_q && dec && ctl_s2_wr && s_cb);
    c_gur:   cover property (@(posedge clk) disable iff (!rst_n) c2_q && e_op == O_GIVEUP && lo_valid && lo_s2 && lo_ready);
    c_gfail: cover property (@(posedge clk) disable iff (!rst_n) c2_q && lo_valid && lo_s2 && !lo_ready);
    c_cbf:   cover property (@(posedge clk) disable iff (!rst_n) c2_q && dec && ctl_s2_free && s_cb);
    c_abr:   cover property (@(posedge clk) disable iff (!rst_n) c2_q && e_op == O_ABORT && lo_valid && lo_s2 && lo_ready);
    c_abw:   cover property (@(posedge clk) disable iff (!rst_n) c2_q && e_op == O_ABORT && ctl_s2_wr);
    c_abq:   cover property (@(posedge clk) disable iff (!rst_n) c2_q && e_op == O_ABORT && ctl_s2_free && s_cb);
    c_ans:   cover property (@(posedge clk) disable iff (!rst_n) lo_valid && !lo_s2 && lo_ready);
endmodule

bind iau2_ctl iau2_ctl_sva #(.SLOTS(SLOTS), .CORES(CORES), .SW(SW), .CW(CW), .STW(STW), .STX(STX), .RETW(RETW),
    .RW(RW), .TCW(TCW), .TKW(TKW), .NW(NW), .OPW(OPW), .CNW(CNW), .CEW(CEW), .NTW(NTW),
    .EAW(IAU2_CE_ARG_W), .EIW(IAU2_CE_CB_IDX_W),
    .XSW(XSW), .X_IDLE(X_IDLE), .X_CRD(X_CRD), .X_RD(X_RD), .X_LD(X_LD), .X_OP(X_OP), .X_ANS(X_ANS),
    .X_RST(X_RST), .X_MK(X_MK), .X_MRD(X_MRD), .X_WK(X_WK), .X_UP(X_UP), .X_DET(X_DET), .DW(DW), .GNW(GNW),
    .WNW(WNW), .OAW(OAW), .RQW(RQW), .QCW(QCW), .PW(PW), .NDRIVE(NDRIVE), .QPD(QPD), .CND(CND), .CAW(CAW))
    u_ctl_sva (.*, .cn_me(u_cn.en), .cn_mw(u_cn.we), .cn_ma(u_cn.addr));

/* verilator coverage_on */
`default_nettype wire
