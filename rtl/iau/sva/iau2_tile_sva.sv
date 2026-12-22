// Bound assertions and cover points of iau2_tile (plan Task 16; design.md 8 face handshakes, B-139, B-140; T9, T12,
// T13 carries). Faces: on every valid/ready channel an offer is held with a stable payload until ready (the tile's
// mr (T9), mw (T13 a), dp and db; the environment's rg and dq), valids and readys are known, payloads known under
// valid; rgr gives one response per accepted read. T12: cpl's own S2 flag equals the store's S2 bus
// (s2_v && s2_cl == FIN) every cycle, likewise the responder's, ctl's S2 flags. T13 b: while core c is detached (from
// its det_done until it registers again, reg_evt) no write tagged with c at its recw push is offered on the mw face (a
// shadow FIFO of the mw skid carries the tag; rings of two cores may overlap, iau2_abi.h lets the host free a detached
// core's rings, so no address test). Reset: a face ready is 0 while the tile is in reset, and no output face offers
// valid from the second reset cycle on (B-142). T19 tile invariants (V5.11): the free list of iau2_slots plus the
// store's in-use bits is SLOTS every cycle; the quarantined gauge never exceeds the slots in use; every SRAM access
// comes from a reader of its design.md 5.1 row in a read cycle and from a writer in a write cycle of the tile phase,
// and the store's phase source agrees with the tile phase the other blocks use.
`default_nettype none
/* verilator coverage_off */   // bind-module wires and shadows are not RTL code coverage; its cover points still count
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */

module iau2_tile_sva #(
    // every width comes from the bind (the tile's layout-derived localparams), none has a default
    parameter integer CORES,
    parameter integer CW,
    parameter integer LW,
    parameter integer TW,
    parameter integer XW,
    parameter integer BEW,
    parameter integer AW,
    parameter integer DQL,
    parameter integer DQS,
    parameter integer DQT,
    parameter integer CQW,
    parameter integer DBW,
    parameter integer RAW,
    parameter integer RBW,
    parameter integer RGW,
    parameter integer CLW,
    parameter integer MW_DEPTH,          // the mw skid's depth (iau2_skid)
    parameter integer SLOTS,
    parameter integer NMEM               // SRAM rows of the bind's table (counted there, never written)
) (
    input wire               clk,
    input wire               rst_q_n,
    input wire               rg_valid,
    input wire               rg_write,
    input wire [RAW-1:0]     rg_addr,
    input wire [RBW-1:0]     rg_be,
    input wire [RGW-1:0]     rg_wdata,
    input wire               rg_ready,
    input wire               rg_rvalid,
    input wire [RGW-1:0]     rg_rdata,
    input wire               mr_valid,
    input wire [LW-1:0]      mr_line,
    input wire [TW-1:0]      mr_tag,
    input wire               mr_ready,
    input wire               mrr_valid,
    input wire [TW-1:0]      mrr_tag,
    input wire [XW-1:0]      mrr_data,
    input wire               mrr_err,
    input wire               mw_valid,
    input wire [LW-1:0]      mw_line,
    input wire [XW-1:0]      mw_data,
    input wire [BEW-1:0]     mw_be,
    input wire               mw_ready,
    input wire               dq_valid,
    input wire               dq_write,
    input wire [AW-1:0]      dq_addr,
    input wire [DQL-1:0]     dq_len,
    input wire [DQS-1:0]     dq_src,
    input wire [DQT-1:0]     dq_tag,
    input wire [CQW-1:0]     dq_wdata,
    input wire               dq_ready,
    input wire               dp_valid,
    input wire [XW-1:0]      dp_data,
    input wire [DQT-1:0]     dp_tag,
    input wire               dp_last,
    input wire               dp_err,
    input wire               dp_ready,
    input wire               db_valid,
    input wire [AW-1:0]      db_addr,
    input wire [DBW-1:0]     db_data,
    input wire               db_ready,
    input wire               f2_r,           // cpl's flag: its FIN op is in S2 (u_cp.f2_r_q)
    input wire               s2_v,
    input wire [CLW-1:0]     s2_cl,
    input wire               det_done_v,
    input wire [CW-1:0]      det_done_core,
    input wire               reg_evt_v,
    input wire [CW-1:0]      reg_evt_core,
    input wire               rw_mw_valid,
    input wire               rw_mw_ready,
    input wire [CW-1:0]      rw_mw_core,     // the core of the write recw offers (write B's, else write A's)
    input wire               pl_s2,          // responder's, ctl's S2 flags (flops of the blocks)
    input wire               c2,
    input wire               w2,
    input wire [CORES-1:0]   rw_busy,
    input wire [CORES-1:0]   rw_busy_rw,
    input wire               ph_rd,          // the tile phase (store's ph_q): 1 = read cycle
    input wire               st_wcyc,        // the store's own phase source for its SRAMs' we (u_st.wcyc)
    input wire [SLOTS-1:0]   inuse,          // store's in-use bits
    input int                sl_fresh,       // slots: next fresh slot, FL entries, FL read in flight, prefetch entries
    input int                sl_lcnt,
    input int                sl_rd,
    input int                sl_pqn,
    input longint            q_gauge,        // regs' quarantined gauge (2 cycles behind q_inc / q_dec)
    input wire [NMEM-1:0]    mem_en,         // every iau2_sram_sp: enable and write
    input wire [NMEM-1:0]    mem_we,
    input wire [NMEM-1:0]    mem_rd,         // per SRAM: one of its listed readers accesses (request or grant)
    input wire [NMEM-1:0]    mem_wr          // per SRAM: one of its listed writers accesses
);
    `include "iau2_defs.vh"

    // ---- face handshakes (B-140): an offer stays, payload stable, until taken ---------------------------------------
    a_rg_hold: assert property (@(posedge clk) disable iff (!rst_q_n)
        rg_valid && !rg_ready |=> rg_valid && $stable({rg_write, rg_addr, rg_be, rg_wdata}));
    a_dq_hold: assert property (@(posedge clk) disable iff (!rst_q_n)
        dq_valid && !dq_ready |=> dq_valid && $stable({dq_write, dq_addr, dq_len, dq_src, dq_tag, dq_wdata}));
    a_mr_hold: assert property (@(posedge clk) disable iff (!rst_q_n)
        mr_valid && !mr_ready |=> mr_valid && $stable({mr_line, mr_tag}));
    a_mw_hold: assert property (@(posedge clk) disable iff (!rst_q_n)
        mw_valid && !mw_ready |=> mw_valid && $stable({mw_line, mw_data, mw_be}));
    a_dp_hold: assert property (@(posedge clk) disable iff (!rst_q_n)
        dp_valid && !dp_ready |=> dp_valid && $stable({dp_data, dp_tag, dp_last, dp_err}));
    a_db_hold: assert property (@(posedge clk) disable iff (!rst_q_n)
        db_valid && !db_ready |=> db_valid && $stable({db_addr, db_data}));

    // ---- X (design.md 8): valids and readys known, payloads known under valid ---------------------------------------
    a_known: assert property (@(posedge clk) disable iff (!rst_q_n)
        !$isunknown({rg_valid, rg_ready, rg_rvalid, mr_valid, mr_ready, mrr_valid, mw_valid, mw_ready, dq_valid,
                     dq_ready, dp_valid, dp_ready, db_valid, db_ready}));
    a_known_rg: assert property (@(posedge clk) disable iff (!rst_q_n)
        rg_valid |-> !$isunknown({rg_write, rg_addr}) && (!rg_write || !$isunknown({rg_be, rg_wdata})));
    a_known_rgr: assert property (@(posedge clk) disable iff (!rst_q_n) rg_rvalid |-> !$isunknown(rg_rdata));
    a_known_mr: assert property (@(posedge clk) disable iff (!rst_q_n) mr_valid |-> !$isunknown({mr_line, mr_tag}));
    a_known_mrr: assert property (@(posedge clk) disable iff (!rst_q_n)
        mrr_valid |-> !$isunknown({mrr_tag, mrr_err}) && (mrr_err || !$isunknown(mrr_data)));
    a_known_mw: assert property (@(posedge clk) disable iff (!rst_q_n)
        mw_valid |-> !$isunknown({mw_line, mw_data, mw_be}));
    a_known_dq: assert property (@(posedge clk) disable iff (!rst_q_n)
        dq_valid |-> !$isunknown({dq_write, dq_addr, dq_len, dq_src, dq_tag}) && (!dq_write || !$isunknown(dq_wdata)));
    a_known_dp: assert property (@(posedge clk) disable iff (!rst_q_n)
        dp_valid |-> !$isunknown({dp_data, dp_tag, dp_last, dp_err}));
    a_known_db: assert property (@(posedge clk) disable iff (!rst_q_n) db_valid |-> !$isunknown({db_addr, db_data}));

    // ---- rgr: one response per accepted read (B-012 at the face) ---------------------------------------------------
    int rd_out;
    always @(posedge clk)
        if (!rst_q_n) rd_out <= 0;
        else rd_out <= rd_out + int'(rg_valid && rg_ready && !rg_write) - int'(rg_rvalid);
    a_rgr_one: assert property (@(posedge clk) disable iff (!rst_q_n) rg_rvalid |-> rd_out > 0);

    // ---- T12: cpl's S2 flag is the store's S2 bus -------------------------------------------------------------------
    a_f2_fin: assert property (@(posedge clk) disable iff (!rst_q_n) f2_r == (s2_v && s2_cl == IAU2_CL_FIN));

    // S2 flags of the other blocks equal the store's S2 bus (same rule as a_f2_fin)
    a_pl_s2: assert property (@(posedge clk) disable iff (!rst_q_n) pl_s2 == (s2_v && s2_cl == IAU2_CL_PLR));
    a_c2:    assert property (@(posedge clk) disable iff (!rst_q_n) c2 == (s2_v && s2_cl == IAU2_CL_CTL));
    a_w2:    assert property (@(posedge clk) disable iff (!rst_q_n) w2 == (s2_v && s2_cl == IAU2_CL_SWP));

    // ---- reset (design.md 8, B-142): no beat taken, no offer, while the tile is in reset ----------------------------
    a_rst_ready: assert property (@(posedge clk) !rst_q_n |-> !rg_ready && !dq_ready);
    // the first reset cycle still shows the flops' old offers (the skid reset takes effect at its edge)
    logic started = 1'b0;                        // the very first edge sees random flops (--x-initial)
    always @(posedge clk) started <= 1'b1;
    a_rst_valid: assert property (@(posedge clk) started && !rst_q_n && !$past(rst_q_n) |->
        !rg_rvalid && !mr_valid && !mw_valid && !dp_valid && !db_valid);

    // ---- T13 b: no record write of a detached core leaves the tile --------------------------------------------------
    logic [CORES-1:0] dead;
    logic [CW-1:0]    sh0, sh1;                       // the cores of the mw skid's entries, head first
    localparam integer SHW = $clog2(MW_DEPTH + 1);
    logic [SHW-1:0]   shn;
    wire              sh_push = rw_mw_valid && rw_mw_ready, sh_pop = mw_valid && mw_ready;
    always @(posedge clk) begin
        for (int c = 0; c < CORES; c++)
            if (!rst_q_n) dead[c] <= 1'b0;
            else if (det_done_v && det_done_core == c) dead[c] <= 1'b1;
            else if (reg_evt_v && reg_evt_core == c) dead[c] <= 1'b0;
        if (!rst_q_n) shn <= '0;
        else begin
            if (sh_pop) sh0 <= (shn == 1) ? rw_mw_core : sh1;
            else if (sh_push && shn == 0) sh0 <= rw_mw_core;
            if (sh_push && !sh_pop && shn == 1) sh1 <= rw_mw_core;     // a push with a pop at shn 2 cannot happen (full)
            shn <= shn + SHW'(sh_push) - SHW'(sh_pop);
        end
    end
    a_sh_depth: assert property (@(posedge clk) disable iff (!rst_q_n) (shn == 0) == !mw_valid && shn <= MW_DEPTH &&
        ((shn == MW_DEPTH) == !rw_mw_ready));
    genvar k;
    generate for (k = 0; k < CORES; k = k + 1) begin : g_det
        a_det_quiet: assert property (@(posedge clk) disable iff (!rst_q_n)
            mw_valid && sh0 == k |-> !(dead[k] || (det_done_v && det_done_core == k)));
    end endgenerate

    // ---- T19: slots conserved across slots and store, quarantine inside the slots in use ----------------------------
    // free (SLOTS - fresh + FL entries + the FL read in flight + the prefetch queue) + store's in-use bits = SLOTS: the
    // two blocks keep separate state (counters, bitmap), so a lost or doubled slot in either shows here every cycle
    int iu_n;
    always_comb iu_n = $countones(inuse);
    a_slot_cons: assert property (@(posedge clk) disable iff (!rst_q_n)
        SLOTS - sl_fresh + sl_lcnt + sl_rd + sl_pqn + iu_n == SLOTS);
    // a quarantined slot stays in use until the free that also takes it off the gauge (q_dec), and the gauge shows a
    // pulse of cycle t from cycle t + 2 on: the gauge never exceeds the slots in use one cycle earlier
    a_quar_iu: assert property (@(posedge clk) disable iff (!rst_q_n) q_gauge <= longint'($past(iu_n)));

    // ---- T19, design.md 5.1: per SRAM, a read cycle's access is a read by one of its listed readers and a write
    // cycle's a write by one of its listed writers; every listed access of the cycle's phase reaches the SRAM, and no
    // listed client accesses in the other phase (the phase-gated enable would drop it)
    wire [NMEM-1:0] acc = ph_rd ? mem_rd : mem_wr, off = ph_rd ? mem_wr : mem_rd;
    a_mem_phase: assert property (@(posedge clk) disable iff (!rst_q_n)
        mem_en == acc && off == '0 && (mem_en & (mem_we ^ {NMEM{!ph_rd}})) == '0);
    // the store writes its SRAMs on its own wcyc, slots and ctl on the tile's ph_rd
    // today wcyc = ~ph_q (iau2_store.v), so this repeats store a_wcyc: it guards a later rewiring of either phase source
    a_ph_agree: assert property (@(posedge clk) disable iff (!rst_q_n) st_wcyc == !ph_rd);

    // ---- covers -----------------------------------------------------------------------------------------------------
    c_rg_stall: cover property (@(posedge clk) disable iff (!rst_q_n)
        $past(rg_valid && !rg_ready) && rg_valid && rg_ready);
    c_dq_stall: cover property (@(posedge clk) disable iff (!rst_q_n)
        $past(dq_valid && !dq_ready) && dq_valid && dq_ready);
    c_mr_stall: cover property (@(posedge clk) disable iff (!rst_q_n)
        $past(mr_valid && !mr_ready) && mr_valid && mr_ready);
    c_mw_stall: cover property (@(posedge clk) disable iff (!rst_q_n)
        $past(mw_valid && !mw_ready) && mw_valid && mw_ready);
    c_dp_stall: cover property (@(posedge clk) disable iff (!rst_q_n)
        $past(dp_valid && !dp_ready) && dp_valid && dp_ready);
    c_db_stall: cover property (@(posedge clk) disable iff (!rst_q_n)
        $past(db_valid && !db_ready) && db_valid && db_ready);
    c_mwh: cover property (@(posedge clk) disable iff (!rst_q_n) rw_busy != rw_busy_rw);   // held by the skid only
    c_det_done: cover property (@(posedge clk) disable iff (!rst_q_n) det_done_v);
endmodule

// design.md 5.1 rows, one per SRAM of 4.1: instance, its readers' accesses (R), its writers' accesses (W), as the
// blocks' request or grant signals. NMEM counts the rows, so the lists cannot disagree in length.
`define IAU2_TSVA_MEMS(m) { \
    `m(u_st.u_cmd, cr_v,                           al_v && al_ready), \
    `m(u_st.u_ret, |sup_gnt,                       al_v && al_ready), \
    `m(u_st.u_st,  |sup_gnt,                       al_v && al_ready || u_st.s3_wr_q), \
    `m(u_st.u_ord, orr_gnt || ori_gnt || orc_gnt,  ow_v), \
    `m(u_sl.u_fl,  u_sl.fl_rd,                     free_v), \
    `m(u_ct.u_cn,  u_ct.crd_q,                     cn_valid && cn_ready)}
`define IAU2_TSVA_ONE(i, r, w) 1'b1
`define IAU2_TSVA_EN(i, r, w)  i.en
`define IAU2_TSVA_WE(i, r, w)  i.we
`define IAU2_TSVA_RD(i, r, w)  (r)
`define IAU2_TSVA_WR(i, r, w)  (w)
bind iau2_tile iau2_tile_sva #(.CORES(CORES), .CW(CW), .LW(LW), .TW(TW), .XW(XW), .BEW(BEW),
    .AW(AW), .DQL(DQL), .DQS(DQS), .DQT(DQT), .CQW(CQW), .DBW(DBW), .RAW(RAW), .RBW(RBW), .RGW(RGW), .CLW(CLW), .MW_DEPTH(MW_DEPTH),
    .SLOTS(SLOTS), .NMEM($bits(`IAU2_TSVA_MEMS(IAU2_TSVA_ONE))))
    u_tile_sva (.*, .f2_r(u_cp.f2_r_q), .rw_mw_core(u_rw.b_q ? u_rw.bc_q : u_rw.ac_q),
    .pl_s2(u_rs.pl_s2_q), .c2(u_ct.c2_q), .w2(u_ct.w2_q),
    .inuse(u_st.inuse_q), .sl_fresh(u_sl.fresh_q), .sl_lcnt(u_sl.lcnt_q), .sl_rd(u_sl.rd_q), .sl_pqn(u_sl.pqn_q),
    .q_gauge({u_rg.g_cnt[IAU2_CNT_QUARANTINED].c_hi, u_rg.g_cnt[IAU2_CNT_QUARANTINED].c_lo}), .st_wcyc(u_st.wcyc),
    .mem_en(`IAU2_TSVA_MEMS(IAU2_TSVA_EN)), .mem_we(`IAU2_TSVA_MEMS(IAU2_TSVA_WE)),
    .mem_rd(`IAU2_TSVA_MEMS(IAU2_TSVA_RD)), .mem_wr(`IAU2_TSVA_MEMS(IAU2_TSVA_WR)));
`undef IAU2_TSVA_MEMS
`undef IAU2_TSVA_ONE
`undef IAU2_TSVA_EN
`undef IAU2_TSVA_WE
`undef IAU2_TSVA_RD
`undef IAU2_TSVA_WR

/* verilator coverage_on */
`default_nettype wire
