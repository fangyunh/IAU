// Functional cover points of the tile (plan Task 19 part b, V5.8; design.md 7 B-lines named per group). Bound into
// iau2_tile through filelist_sva.f, so every tile tb build carries them; never read by lint or synthesis (sva/). The
// points name block-internal events by upward hierarchical references from the bind scope (u_in.take, ...), and the
// RTL's own named terms (u_in.bad_maxb, u_rw.g_core[k].hrun, u_qt.g_d[k].g_run, ...) rather than copies of its logic.
// Every code comes from iau2_defs.vh or from the block's own localparam (u_in.J_RUN, u_rw.NPV, u_qt.UP1, ...), never
// a literal. A point is an event (an accept, a decision, a send, a state entered), or for the c_fsm_* levels every
// cycle spent in the state; states held from reset (ctl IDLE, regs FREE, up NO) and the round-robin codes count only
// as re-entered. Labels are grouped by prefix: c_op_, c_exc_, c_bad_, c_cmd_, c_alloc_, c_busy_, c_rec_, c_cpl_,
// c_ctl_, c_t18_, c_ring_, c_fe_, c_fsm_<block>_. One label per point: in this file per-core, per-queue and per-drive terms
// are ORed into one point (the event of any index), never a loop of covers (Verilator would merge one label's covers inside a
// generate loop); a point needed per index is an iau2_cov_pt instance in a block's *_sva.sv (c_kind, c_core_full, c_run, c_frr,
// c_resv2; iau2_cov_pt.sv). Hits are counted per point from
// coverage.dat (`build.sh --cov`); the module is out of code coverage (coverage_off), so only its covers count.
// Not a point: kind LATE (B-103: never sent, so a cover of it would be unreachable by construction).
`default_nettype none
/* verilator coverage_off */

module iau2_cover #(
    parameter integer CORES,
    parameter integer NQ,
    parameter integer QPD,
    parameter integer POS,
    parameter integer DESC_LINES
) (
    input wire clk,
    input wire rst_q_n
);
    `include "iau2_defs.vh"
    localparam integer NDRIVE = NQ / QPD;
    localparam integer PW  = (POS > 1) ? $clog2(POS) : 1;
    localparam integer DLW = (DESC_LINES > 1) ? $clog2(DESC_LINES) : 1;
    localparam integer KL  = IAU2_REC_BITS + IAU2_EXC_KIND_LSB;          // kind field of a two-position record
    localparam [PW-1:0] PLAST = PW'(POS - 1);
    default clocking @(posedge clk); endclocking
    default disable iff (!rst_q_n);

    // ---- each op, taken by intake (B-022..B-046) ------------------------------------------------------------------
    wire tk = u_in.take;
    wire [IAU2_DESC_OP_W-1:0] op = u_in.ds_op;
    c_op_none:       cover property (tk && op == IAU2_OP_NONE);
    c_op_read:       cover property (tk && op == IAU2_OP_READ);
    c_op_write:      cover property (tk && op == IAU2_OP_WRITE);
    c_op_flush:      cover property (tk && op == IAU2_OP_FLUSH);
    c_op_wzeroes:    cover property (tk && op == IAU2_OP_WRITE_ZEROES);
    c_op_compare:    cover property (tk && op == IAU2_OP_COMPARE);
    c_op_verify:     cover property (tk && op == IAU2_OP_VERIFY);
    c_op_dsm:        cover property (tk && op == IAU2_OP_DSM);
    c_op_passthru:   cover property (tk && op == IAU2_OP_PASSTHRU);
    c_op_retry:      cover property (tk && op == IAU2_OP_RETRY);
    c_op_giveup:     cover property (tk && op == IAU2_OP_GIVEUP);
    c_op_abort:      cover property (tk && op == IAU2_OP_ABORT);
    c_op_ddown:      cover property (tk && op == IAU2_OP_DRIVE_DOWN);
    c_op_retry_all:  cover property (tk && op == IAU2_OP_DRIVE_RETRY_ALL);
    c_op_giveup_all: cover property (tk && op == IAU2_OP_DRIVE_GIVEUP_ALL);
    c_op_detach:     cover property (tk && op == IAU2_OP_DETACH);
    c_op_shutdown:   cover property (tk && op == IAU2_OP_SHUTDOWN);
    c_op_drop:       cover property (u_in.inj_now);                                   // B-045 injected DETACH

    // ---- each exception kind, as its record is taken by recw (rj, fn, lo ports; B-030, B-098, B-119, B-125) -------
    c_exc_busy:    cover property (iau2_tile.rj_valid && iau2_tile.rj_ready &&
                                   iau2_tile.rj_rec[KL +: IAU2_EXC_KIND_W] == IAU2_X_BUSY);
    c_exc_bad:     cover property (iau2_tile.rj_valid && iau2_tile.rj_ready &&
                                   iau2_tile.rj_rec[KL +: IAU2_EXC_KIND_W] == IAU2_X_BAD_DESC);
    c_exc_error:   cover property (iau2_tile.fn_valid && iau2_tile.fn_ready && iau2_tile.fn_two &&
                                   iau2_tile.fn_rec[KL +: IAU2_EXC_KIND_W] == IAU2_X_ERROR);
    c_exc_timeout: cover property (iau2_tile.lo_valid && iau2_tile.lo_ready && iau2_tile.lo_two &&
                                   iau2_tile.lo_rec[KL +: IAU2_EXC_KIND_W] == IAU2_X_TIMEOUT);
    c_exc_aborted: cover property (iau2_tile.lo_valid && iau2_tile.lo_ready && iau2_tile.lo_two &&
                                   iau2_tile.lo_rec[KL +: IAU2_EXC_KIND_W] == IAU2_X_ABORTED);

    // ---- each BAD cause, in the descriptor's first intake cycle (B-024..B-027, B-046) -------------------------------
    wire jn = u_in.j_new, ioa = u_in.j_new & u_in.is_io & u_in.att_i;
    c_bad_opcode: cover property (jn && u_in.bad_op);
    c_bad_ns:     cover property (jn && u_in.is_io && !u_in.att_i);
    c_bad_maxb:   cover property (ioa && u_in.dmov && u_in.bad_maxb);
    c_bad_2mib:   cover property (ioa && u_in.dmov && !u_in.bad_maxb && u_in.bad_2mib);
    c_bad_dsm:    cover property (ioa && u_in.bad_dsm);
    c_bad_pt_al:  cover property (ioa && u_in.bad_al);
    c_bad_pt_rd:  cover property (u_in.i_v_q && u_in.js_q == u_in.J_PT && u_in.pt_done && u_in.pt_err_q);

    // ---- command build, as the command beat is taken (B-086..B-092) ------------------------------------------------
    wire cg  = u_rs.acc & u_rs.b_blt_q;                                       // a built command leaves on dp
    wire dc  = cg & ~u_rs.is_f & ~u_rs.no_dp & ~u_rs.is_pt & ~u_rs.is_d;     // an IO with a data pointer
    wire sgl = u_rs.c_fl[IAU2_FB_LIST];
    c_cmd_prp1:     cover property (dc && !sgl && u_rs.pg1);
    c_cmd_prp2:     cover property (dc && !sgl && !u_rs.pg1 && u_rs.pg2);
    c_cmd_prp_list: cover property (dc && !sgl && !u_rs.pg1 && !u_rs.pg2);
    c_cmd_sgl:      cover property (dc && sgl);
    c_cmd_dsm:      cover property (cg && u_rs.is_d);
    c_cmd_pt:       cover property (cg && u_rs.is_pt);
    c_cmd_plr_beat: cover property (u_rs.acc && u_rs.b_lst_q);

    // ---- allocation and BUSY (B-028, B-029, B-038, B-049) -----------------------------------------------------------
    c_alloc_guar: cover property (u_in.a_fire && u_in.guar_ok[u_in.a_c_q]);
    c_alloc_pool: cover property (u_in.a_fire && !u_in.guar_ok[u_in.a_c_q]);
    wire ck = u_in.chk_go & ~u_in.nnr;
    c_busy_nnr:   cover property (u_in.chk_go && u_in.nnr);
    c_busy_qfull: cover property (ck && !u_in.pick_ok);
    c_busy_slot:  cover property (ck && !(u_in.slot_ok && (u_in.guar_ok[u_in.i_c_q] || u_in.pool_ok)));
    c_busy_pt:    cover property (ck && u_in.is_pt && u_in.pt_full);
    c_busy_retry: cover property (u_in.rg_s2 && u_in.g_ok && (u_in.r_nnr || u_in.r_b0));

    // ---- record lines (B-106..B-112, D-042): per core, ORed ---------------------------------------------------------
    wire [CORES-1:0] l_full, l_cls, l_hold, l_once, l_fet, l_resv, w_rec;
    genvar k;
    generate for (k = 0; k < CORES; k = k + 1) begin : g_rw
        assign l_full[k] = u_rw.g_core[k].snd & (u_rw.g_core[k].ns_q == u_rw.NPV);
        assign l_cls[k]  = u_rw.g_core[k].snd & u_rw.g_core[k].cl_q & (u_rw.g_core[k].ns_q != u_rw.NPV);
        assign l_hold[k] = u_rw.g_core[k].hrun & ~u_rw.g_core[k].due_q;        // the hold makes a line due (B-108)
        // a record makes its line due at once: its core's previous record is older than HOLD_CYC (or none)
        assign l_once[k] = u_rw.g_core[k].stg & u_rw.g_core[k].old & (u_rw.g_core[k].snd | ~u_rw.g_core[k].due_q);
        assign l_fet[k]  = u_rw.g_core[k].snd & (u_rw.g_core[k].ns_q == u_rw.N1) & (u_rw.g_core[k].fp_q == u_rw.N1);
        assign l_resv[k] = u_rw.g_core[k].stg & u_rw.st_lo & (u_rw.g_core[k].rv_q != 0);   // A-20 reservation used
        assign w_rec[k]  = u_rw.g_core[k].snd & (u_rw.g_core[k].ix_q == u_rw.ILAST);       // record ring wrap
    end endgenerate
    c_rec_full:         cover property (|l_full);
    c_rec_closed:       cover property (|l_cls);
    c_rec_hold:         cover property (|l_hold);
    c_rec_once:         cover property (|l_once);
    c_rec_fetched_only: cover property (|l_fet);
    c_rec_resv:         cover property (|l_resv);
    c_rec_fetched_cap:  cover property (u_rw.pk && u_rw.cap != u_rw.cnt);

    // ---- completions (B-094..B-098) -----------------------------------------------------------------------------------
    wire ca = u_cp.acc;
    c_cpl_stray:     cover property (ca && !u_cp.f2_r_q);                                 // cid >= SLOTS
    c_cpl_dup:       cover property (ca && u_cp.f2_r_q && !u_cp.s2_inuse);                // slot ended
    c_cpl_foreign:   cover property (ca && u_cp.f2_r_q && u_cp.s2_inuse && !u_cp.valid);
    c_cpl_dropdec:   cover property (ca && u_cp.valid && u_cp.d_drop);
    c_cpl_quar_late: cover property (ca && u_cp.valid && u_cp.d_qrel);
    c_cpl_late_rec:  cover property (ca && u_cp.valid && u_cp.d_lrec && !u_cp.dt);

    // ---- control engine (B-123..B-132; A-21) -----------------------------------------------------------------------
    wire xg = u_ct.x_go, cd = u_ct.c_done;
    c_ctl_quar_reset:  cover property (cd && u_ct.w_rcb && !u_ct.s_ntc);
    c_ctl_giveup_dead: cover property (xg && u_ct.g_dead);
    c_ctl_retry_all:   cover property (xg && u_ct.e_ra && u_ct.g_rst);
    c_ctl_giveup_all:  cover property (xg && u_ct.e_ga && u_ct.g_rst);
    c_ctl_cse:         cover property (xg && u_ct.s_cse);
    c_ctl_abort_hit:   cover property (xg && u_ct.e_ab && u_ct.e_n != 0);
    c_ctl_abort_miss:  cover property (xg && u_ct.e_ab && u_ct.e_n == 0);
    c_ctl_det_orphan:  cover property (cd && u_ct.w_dtq);
    c_ctl_shutdown:    cover property (xg && u_ct.e_sd);
    // Task 18 carries: f8 cancel (an ABORT compaction moves a slot to CANCEL), A-21 (an ATTACH written while a
    // DRIVE_DOWN taken for the unattached drive waited: exec answers by intake's bit), A-17 (a requeue RESET of the
    // drive lands during an SQ read: its read_upto write is dropped), the SHUTDOWN WAIT path (a never-announced slot
    // marked WAIT is ended by the SHUTDOWN walk)
    c_t18_f8_cancel: cover property (u_in.cm_cn);
    c_t18_a21_att:   cover property (xg && u_ct.e_dd && !u_ct.e_dda && u_ct.e_att);
    c_t18_a17_stale: cover property (u_rs.iss && u_rs.k_sq && u_rs.last && (u_rs.q_endc_q != 0) && u_rs.q_rs_q);
    c_t18_sd_wait:   cover property (cd && u_ct.e_sd && u_ct.w_df && u_ct.s_wt);

    // ---- ring wraps, fetch depth (B-014, B-016, B-104) --------------------------------------------------------------
    wire [CORES-1:0] w_desc, rob4, rob_ooo;
    generate for (k = 0; k < CORES; k = k + 1) begin : g_fe
        assign w_desc[k]  = u_fe.g_core[k].is & (&u_fe.g_core[k].iss_q[DLW-1:0]);          // last ring line issued
        assign rob4[k]    = u_fe.g_core[k].is & ~u_fe.g_core[k].tk1 & (u_fe.g_core[k].robn_q + 1 == u_fe.RN3);   // 4th line
        // a line returns while the next line to unpack is still out: reordered (the rob index as fetch reads it)
        assign rob_ooo[k] = u_fe.g_core[k].rw & (u_fe.ridx != u_fe.g_core[k].ld_q[1:0]) &
                            ~u_fe.g_core[k].rv_q[u_fe.g_core[k].ld_q[1:0]];
    end endgenerate
    wire [NQ-1:0] w_sq, w_cq;
    generate for (k = 0; k < NQ; k = k + 1) begin : g_q
        assign w_sq[k] = u_qt.g_q[k].h_app & (u_qt.g_q[k].app_r[PW-1:0] == PLAST);   // ORDER position wraps
        assign w_cq[k] = u_qt.g_q[k].h_cu & (u_qt.g_q[k].cmp_r[PW-1:0] == PLAST);    // CQ position wraps
    end endgenerate
    c_ring_desc:  cover property (|w_desc);
    c_ring_rec:   cover property (|w_rec);
    c_ring_sq:    cover property (|w_sq);
    c_ring_cq:    cover property (|w_cq);
    c_fe_full:    cover property (&u_fe.tbusy_q && !$past(&u_fe.tbusy_q));            // FETCH_TILE reads out
    c_fe_rob4:    cover property (|rob4);
    c_fe_rob_ooo: cover property (|rob_ooo);

    // ---- every FSM state (C4.5) -------------------------------------------------------------------------------------
    // intake job (js_q, while a descriptor is served)
    wire iv = u_in.i_v_q;
    c_fsm_in_new:  cover property (iv && u_in.js_q == u_in.J_NEW);
    c_fsm_in_pt:   cover property (iv && u_in.js_q == u_in.J_PT);
    c_fsm_in_chk:  cover property (iv && u_in.js_q == u_in.J_CHK);
    c_fsm_in_int:  cover property (iv && u_in.js_q == u_in.J_INT);
    c_fsm_in_hold: cover property (iv && u_in.js_q == u_in.J_HOLD);
    c_fsm_in_load: cover property (iv && u_in.js_q == u_in.J_LOAD);
    c_fsm_in_run:  cover property (iv && u_in.js_q == u_in.J_RUN);
    c_fsm_in_set:  cover property (iv && u_in.js_q == u_in.J_SET);
    c_fsm_in_end:  cover property (iv && u_in.js_q == u_in.J_END);
    c_fsm_in_rej:  cover property (iv && u_in.js_q == u_in.J_REJ);
    c_fsm_in_ce:   cover property (iv && u_in.js_q == u_in.J_CE);
    // control engine (xs_q); IDLE as re-entered after a command
    wire [$bits(u_ct.xs_q)-1:0] xs = u_ct.xs_q;
    c_fsm_ctl_idle: cover property (xs == u_ct.X_IDLE && $past(xs) != u_ct.X_IDLE);
    c_fsm_ctl_crd:  cover property (xs == u_ct.X_CRD);
    c_fsm_ctl_rd:   cover property (xs == u_ct.X_RD);
    c_fsm_ctl_ld:   cover property (xs == u_ct.X_LD);
    c_fsm_ctl_op:   cover property (xs == u_ct.X_OP);
    c_fsm_ctl_ans:  cover property (xs == u_ct.X_ANS);
    c_fsm_ctl_rst:  cover property (xs == u_ct.X_RST);
    c_fsm_ctl_mk:   cover property (xs == u_ct.X_MK);
    c_fsm_ctl_mrd:  cover property (xs == u_ct.X_MRD);
    c_fsm_ctl_wk:   cover property (xs == u_ct.X_WK);
    c_fsm_ctl_up:   cover property (xs == u_ct.X_UP);
    c_fsm_ctl_det:  cover property (xs == u_ct.X_DET);
    // core registration blocks (regs st_q per core); FREE as re-entered (from REFUSED or DETACHING)
    wire [CORES-1:0] r_free, r_ref, r_act, r_det;
    generate for (k = 0; k < CORES; k = k + 1) begin : g_rg
        wire [$bits(u_rg.g_core[k].st_q)-1:0] s = u_rg.g_core[k].st_q;
        logic [$bits(u_rg.g_core[k].st_q)-1:0] sp;
        always @(posedge clk) sp <= s;
        assign r_free[k] = (s == u_rg.ST_FREE) & (sp != u_rg.ST_FREE);
        assign r_ref[k]  = s == u_rg.ST_REFUSED;
        assign r_act[k]  = s == u_rg.ST_ACTIVE;
        assign r_det[k]  = s == u_rg.ST_DETACHING;
    end endgenerate
    c_fsm_rg_free:      cover property (|r_free);
    c_fsm_rg_refused:   cover property (|r_ref);
    c_fsm_rg_active:    cover property (|r_act);
    c_fsm_rg_detaching: cover property (|r_det);
    // drive gate and up (qtable per drive, its own decodes and codes); NEW counted while attached, up NO as entered
    wire [NDRIVE-1:0] g_new, g_run, g_down, g_fresh, u_no, u_on, u_req;
    generate for (k = 0; k < NDRIVE; k = k + 1) begin : g_dv
        wire [$bits(u_qt.g_d[k].up_r)-1:0]   up = u_qt.g_d[k].up_r;
        logic [$bits(u_qt.g_d[k].up_r)-1:0]  upp;
        always @(posedge clk) upp <= up;
        assign g_new[k]   = u_qt.g_d[k].att_r & u_qt.g_d[k].g_new;
        assign g_run[k]   = u_qt.g_d[k].g_run;
        assign g_down[k]  = u_qt.g_d[k].g_down;
        assign g_fresh[k] = u_qt.g_d[k].g_fresh;
        assign u_no[k]    = (up == u_qt.UP0) & (upp != u_qt.UP0);
        assign u_on[k]    = up == u_qt.UP1;
        assign u_req[k]   = up == u_qt.UP2;
    end endgenerate
    c_fsm_qt_gate_new:   cover property (|g_new);
    c_fsm_qt_gate_run:   cover property (|g_run);
    c_fsm_qt_gate_down:  cover property (|g_down);
    c_fsm_qt_gate_fresh: cover property (|g_fresh);
    c_fsm_qt_up_no:      cover property (|u_no);
    c_fsm_qt_up_on:      cover property (|u_on);
    c_fsm_qt_up_req:     cover property (|u_req);
    // round-robin pointers with state codes: recw write-cycle staging (rr_q), store arb_sup group (rr_q); as entered
    c_fsm_rw_rr_rj:  cover property (u_rw.rr_q == u_rw.G_RJ && $past(u_rw.rr_q) != u_rw.G_RJ);
    c_fsm_rw_rr_lo:  cover property (u_rw.rr_q == u_rw.G_LO && $past(u_rw.rr_q) != u_rw.G_LO);
    c_fsm_rw_rr_f:   cover property (u_rw.rr_q == u_rw.G_F && $past(u_rw.rr_q) != u_rw.G_F);
    c_fsm_st_rr_int: cover property (u_st.rr_q == u_st.RR_INT && $past(u_st.rr_q) != u_st.RR_INT);
    c_fsm_st_rr_plr: cover property (u_st.rr_q == u_st.RR_PLR && $past(u_st.rr_q) != u_st.RR_PLR);
    c_fsm_st_rr_ctl: cover property (u_st.rr_q == u_st.RR_CTL && $past(u_st.rr_q) != u_st.RR_CTL);
endmodule

bind iau2_tile iau2_cover #(.CORES(CORES), .NQ(NQ), .QPD(QPD), .POS(POS), .DESC_LINES(DESC_LINES))
    u_cov (.clk(clk), .rst_q_n(rst_q_n));

/* verilator coverage_on */
`default_nettype wire
