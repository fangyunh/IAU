#!/usr/bin/env python3
"""IAU2 RTL mutation test (plan Task 24): qualifies the test benches by one-line edits of real rules (design.md B-rows).

  mutants.py --work DIR [--ids all|1,3,5-9|<block>] [--jobs N] [--keep] [--out DIR] [--skip-unit]   run mutants
      (work DIR default .build/iau_rtl/mut; --out default results/iau_rtl/mut: a check run elsewhere passes another --out
      and never touches the published results; --skip-unit is informational: it shows which tile stage alone kills a mutant)
  mutants.py --work DIR --control [--out DIR]   the unmutated copy through every check but the build stage: run_unit.sh all
      (every tb, seeds 1-3), then scen, rand and replay (must pass)
  mutants.py --list

Never edits rtl/iau/src: each mutant gets DIR/m<id> = a copy of rtl/iau (edits applied to its src) with symlinks to spdk/.
Check order, cheapest first, stop at the first kill (the existing scripts and their verdict lines, not re-implemented):
  build   verilator --lint-only (errors only, -Wno-fatal) of iau2_tile at the must parameters; a failure is INVALID
  unit    run_unit.sh <the mutated block's tb> --seeds 1-3 (every seed must print TB PASS)
  scen    run_regress.sh --quick --scen-only (every registered scenario, then smoke)
  rand    run_regress.sh --quick --rand-only (seeds 1-10 at 20,000 IOs)
  replay  run_regress.sh --quick --replay (generated traces against the C model)
A kill is a nonzero rc or a missing pass line of a check (the stage's own output, not the last log line); a harness timeout is
recorded as TIMEOUT(stage) and is no kill (the next stage runs); a timeout of a check's own (REGRESS FAIL ... timed out) is a
kill. A survivor passed every check. An edit that does not apply exactly once is INVALID(edit: n matches), never an abort.
Results: <out>/results.txt (mutant order; id, block, file:line, B-row, killed_by | EQUIV[edit text] | SURVIVED | INVALID, log),
<out>/logs/<id>.log. An EQUIV label is written only for a survivor listed in equiv.txt, keyed "block | what | reason"
(an unknown key is an error); the reasoning is in equiv.txt and reports/t24_mut.md.
"""
import argparse, concurrent.futures as cf, glob, os, re, shutil, signal, subprocess, sys, threading, time

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../.."))
OUT = os.path.join(REPO, "results/iau_rtl/mut")
S = "rtl/iau/src/iau2_%s.v"
TB = {"tile": "tile_smoke"}      # block -> run_unit.sh name when it differs

M = []   # (id, block, file, edits [(old, new)], B-row, what)
def mut(block, brow, what, old, new, f=None):
    mut2(block, brow, what, [(old, new)], f)

def mut2(block, brow, what, edits, f=None):
    for (old, new) in edits:
        assert old != new, "m%d: edit does not change anything" % (len(M) + 1)
    assert not any(m[1] == block and m[5] == what for m in M), "duplicate mutant text: %s | %s" % (block, what)
    M.append((len(M) + 1, block, S % (f or block), list(edits), brow, what))

# ---- doorbell (the arbiter; the pends come from qtable) --------------------------------------------------------------
mut("doorbell", "B-076", "round robin stuck (pointer not advanced past the grant)",
    "else if (push) ptr_q <= g + 1'b1;", "else if (push) ptr_q <= g;")
mut("doorbell", "B-074", "SQ and CQ doorbell addresses swapped",
    "assign db_addr  = is_cq ? dba_cq : dba_sq;", "assign db_addr  = is_cq ? dba_sq : dba_cq;")
mut("doorbell", "B-074", "SQ tail and CQ head values swapped",
    "is_cq ? db_head : db_tail};", "is_cq ? db_tail : db_head};")
mut("doorbell", "B-076", "announce pulse without the push (db_ready ignored)",
    "assign ann_v    = push & ~is_cq;", "assign ann_v    = db_valid & ~is_cq;")
mut("doorbell", "B-076", "ring pulse without the push (db_ready ignored)",
    "assign ring_v   = push & is_cq;", "assign ring_v   = db_valid & is_cq;")
mut("doorbell", "B-076", "pointer position itself ranks last (k > ptr)",
    "(k >= {{(32-NW){1'b0}}, ptr_q})", "(k > {{(32-NW){1'b0}}, ptr_q})")
# ---- qtable ----------------------------------------------------------------------------------------------------------
mut("qtable", "B-067", "room drops the CQ-reported term",
    "& ((ra < rb) ? ra : rb);", "& ra;")
mut("qtable", "B-067", "full ignores the reported difference",
    "wire          full = (|ua[C-1:PW]) | (|ub[C-1:PW]);", "wire          full = (|ua[C-1:PW]);")
mut("qtable", "B-068", "pick ties go to the highest queue",
    "prm[j*PW +: PW] > best", "prm[j*PW +: PW] >= best")
mut("qtable", "B-069", "sq_head moves past the announced count (no signed check)",
    "(dd != {PW{1'b0}}) & ~kd[C-1];", "(dd != {PW{1'b0}});")
mut("qtable", "B-069", "sq_head high part misses the position wrap",
    "+ {{(C-PW-1){1'b0}}, cu_sqhd_r < sqh_r[PW-1:0]}", "+ {{(C-PW){1'b0}}}")
mut("qtable", "B-075", "CQ head reported only above the threshold (> instead of >=)",
    "((cd >= THRC) |", "((cd > THRC) |")
mut("qtable", "B-075", "CQ head reported while the cpl block still holds an entry of the queue",
    "((cd != {C{1'b0}}) & ~cpl_busy[q]));", "(cd != {C{1'b0}}));")
mut("qtable", "B-074", "SQ tail announced during abort_hold",
    "& ~abort_hold[DI] & (app_n != ann_n);", "& (app_n != ann_n);")
mut("qtable", "B-071", "gate RUN once any queue of the drive is created",
    "cre & (&(qs_c | ~used));", "cre & (|(qs_c | ~used));")
mut("qtable", "B-070", "DRIVE_DOWN does not bring up to 0",
    "wire           down   = h_att | del | h_dn | shut_v;", "wire           down   = h_att | del | shut_v;")
mut("qtable", "B-072", "completion-side reset leaves announced untouched",
    "({C{~h_rst2 & ~h_ann}} & ann_r)", "({C{~h_ann}} & ann_r)")
mut("qtable", "B-066", "a stray CQ entry counts as a completed command",
    "wire          cinc   = h_cu & ~cu_stray_r;", "wire          cinc   = h_cu;")
# ---- slots -----------------------------------------------------------------------------------------------------------
mut("slots", "B-054", "A-24 guarantee: a POOL take is charged to the core",
    "wire tk = take_v & (take_core == C) & ~take_pool;", "wire tk = take_v & (take_core == C);")
mut("slots", "B-054", "A-24 guarantee: a POOL free is charged to the core (pool bit ignored at free)",
    "wire fr = free_v & (free_core == C) & ~free_pool;", "wire fr = free_v & (free_core == C);")
mut("slots", "B-054", "guarantee granted up to GUAR + 1 (<= at inc)",
    "(inc & ({1'b0, cnt_q} + 1'b1 < N_GUAR))", "(inc & ({1'b0, cnt_q} + 1'b1 <= N_GUAR))")
mut("slots", "B-053", "FL prefetch read without the 2-entry bound",
    "wire fl_rd = ph_rd & (lcnt_q != {NW{1'b0}}) & ~pqn_q[1];", "wire fl_rd = ph_rd & (lcnt_q != {NW{1'b0}});")
mut("slots", "B-055", "last fresh slot never handed out",
    "(fresh_q != N_SLOTS);\n", "(fresh_q != N_SLOTS - 1'b1);\n")
mut("slots", "B-158", "noticed count not carried through the free list",
    ".wdata({free_noticed, free_slot})", ".wdata({{NTW{1'b0}}, free_slot})")
mut("slots", "B-054", "pool admits POOLN + 1 (<= at hold)",
    "(phold & ({1'b0, pool_q} < N_POOL));", "(phold & ({1'b0, pool_q} <= N_POOL));")
# ---- store -----------------------------------------------------------------------------------------------------------
mut("store", "B-060", "S1 does not see the previous op's free (in-use not forwarded)",
    "wire           inuse1  = s1_inuse_q & ~fwd_fr;", "wire           inuse1  = s1_inuse_q;")
mut("store", "B-060", "S1 does not see the previous op's ST write",
    "wire           fwd_st  = fwd & s3_wr_q;", "wire           fwd_st  = 1'b0;")
mut("store", "B-061", "no reserved SWP grant",
    "wire       g_res = can & swp_due & r_swp;", "wire       g_res = 1'b0;")
mut("store", "B-061", "FIN does not alternate with the rare group",
    "(~r_grp | ~last_fin_q);", "(~r_grp | 1'b1);")
mut("store", "B-063", "responder always wins the ORDER read",
    "assign orr_gnt = ph_q & orr_v & (~o_grp | ~olast_r_q);", "assign orr_gnt = ph_q & orr_v;")
mut("store", "B-062", "allocation not held off by a SUP S3 ST write",
    "assign al_ready = wcyc & ~s3_wr_q;", "assign al_ready = wcyc;")
mut("store", "B-099", "pool bit of the freed ST word ignored (A-24)",
    "assign free_pool    = s3_st_q[IAU2_ST_POOL_LSB];", "assign free_pool    = 1'b0;")
mut("store", "B-158", "free pushes noticed 0",
    "assign free_noticed = s3_st_q[STX + IAU2_STX_NOTICED_LSB +: NTW];", "assign free_noticed = {NTW{1'b0}};")
mut("store", "B-064", "S3 writes a slot that is not in use",
    "s3_wr_q   <= rst_n & live & a_wr;", "s3_wr_q   <= rst_n & a_wr;")
# ---- cpl -------------------------------------------------------------------------------------------------------------
mut("cpl", "B-094", "a CQE of another drive's slot is accepted",
    "s2_inuse & (s2_st[IAU2_ST_BITS +: DW] == q2d[DW-1:0])", "s2_inuse")
mut("cpl", "B-097", "PARKED with a taken decision treated as parked-undecided",
    "wire lt    = ~cb & prk & ~(ntc & ~pend);", "wire lt    = ~cb & prk;")
mut("cpl", "B-098", "error test ignores the status code type",
    "| (stt[SCTL +: IAU2_CQE_SCT_W] != IAU2_SCT_GENERIC);", ";")
mut("cpl", "B-097", "late record does not hold the slot (CB not set)",
    "stn[IAU2_ST_CB_LSB]  = cb | d_lrec;", "stn[IAU2_ST_CB_LSB]  = cb;")
mut("cpl", "B-098", "noticed count not advanced at an ERROR notice",
    "stn[STX + IAU2_STX_NOTICED_LSB +: NTW] = ntd1;", "stn[STX + IAU2_STX_NOTICED_LSB +: NTW] = ntd;")
mut("cpl", "B-150", "record status keeps the phase bit",
    "stt & ~({{(STSW-1){1'b0}}, 1'b1} << PL);", "stt;")
mut("cpl", "B-098", "a detached core's slot is not freed silently",
    "(d_qrel | (nrm & dt) | d_ok);", "(d_qrel | d_ok);")
mut("cpl", "B-094", "cid >= SLOTS not dropped",
    "wire nos_i = ea[SW];", "wire nos_i = 1'b0;")
# ---- recw ------------------------------------------------------------------------------------------------------------
mut("recw", "B-104", "LAP not toggled at the wrap",
    "if (ix_q == ILAST) lap_q <= ~lap_q;", "if (1'b0) lap_q <= ~lap_q;")
mut("recw", "B-109", "FETCHED cap removed (count not held at a BUSY line)",
    "cap = (bv & (d1[LNW-1:0] != {LNW{1'b0}}) & ~d1[LNW-1] & ~d2[LNW-1]) ? bl : cnt;", "cap = cnt;")
mut("recw", "B-111", "write A and B byte enables swapped",
    "assign mw_be    = b_q ? be_b : ~be_b;", "assign mw_be    = b_q ? ~be_b : be_b;")
mut("recw", "B-112", "line pick pointer stuck on the sent core",
    "if (pk) ptr_q <= sel + 1'b1;", "if (pk) ptr_q <= sel;")
mut("recw", "B-108", "a first record after a quiet time is not sent at once",
    "if (old) begin due_d = 1'b1;", "if (1'b0) begin due_d = 1'b1;")
mut("recw", "B-108", "a full line is not sent at once",
    "if (ns_d == NPV) due_d = 1'b1;", "if (1'b0) due_d = 1'b1;")
mut("recw", "B-113", "a det core's line can still be picked",
    "wire [CORES-1:0] cand  = due_a & ~det_q;", "wire [CORES-1:0] cand  = due_a;")
mut("recw", "B-105", "write-cycle arbitration sticks to the rejection record",
    "rr_q <= (gr == G_RJ) ? G_LO :", "rr_q <= (gr == G_RJ) ? G_RJ :")
mut("recw", "B-107", "a record fits without the reserved positions",
    "occ} + 32'd1 + {{(32-RVW){1'b0}}, rv_d} <= NP;", "occ} + 32'd1 <= NP;")
# ---- responder -------------------------------------------------------------------------------------------------------
mut("responder", "B-090", "PRP2 for exactly 2 pages is the buffer address",
    "pg1 ? 64'd0 : pg2 ? nxt_pg : l_addr", "pg1 ? 64'd0 : pg2 ? c_buf : l_addr")
mut("responder", "B-086", "cid = slot + 1 (off by one)",
    "(IAU2_NVC_CID_W-SW){1'b0}}, b_slot_q};", "(IAU2_NVC_CID_W-SW){1'b0}}, b_slot_q} + 1'b1;")
mut("responder", "B-081", "SQ read address alignment not checked",
    "~(|d_addr[SQE-1:0]) & ~(|d_len[SQE-1:0])", "~(|d_len[SQE-1:0])")
mut("responder", "B-081", "SQ read may end one entry past the ring (< instead of <=)",
    "(sq_end <= POSV)", "(sq_end <= POSV + 1)")
mut("responder", "B-083", "CQ write length not checked",
    " & (dq_len == CQLEN);", ";")
mut("responder", "B-088", "DSM cdw11 keeps all slba bits",
    "c_slba[D11-1:0] & (IAU2_DSMA_IDR | IAU2_DSMA_IDW | IAU2_DSMA_AD)", "c_slba[D11-1:0]")
mut("responder", "B-086", "FUA taken from the LR flag",
    "({D12{c_fl[FUAB]}} & IAU2_IOF_FUA)", "({D12{c_fl[LRB]}} & IAU2_IOF_FUA)")
mut("responder", "B-092", "page list: one entry more than dq_len in the last beat",
    "{EB{b_n_q > GN}}", "{EB{b_n_q + 1'b1 > GN}}")
mut("responder", "B-084", "SQ entry built one position past the announced tail",
    "{{(C-PW){1'b0}}, k0} < rdy;", "{{(C-PW){1'b0}}, k0} <= rdy;")
mut("responder", "B-084", "read_upto advanced after a requeue RESET of the drive",
    "(|q_endc_q) & ~q_rs_q;", "(|q_endc_q);")
# ---- ctl -------------------------------------------------------------------------------------------------------------
mut("ctl", "B-120", "sweep times out at 1 tick",
    "~s_cb & age[TKW-1];", "~s_cb & (age != {TKW{1'b0}});")
mut("ctl", "B-119", "sweep times out a PARKED slot",
    "s2_inuse & ~s_prk & ~s_cb & age[TKW-1];", "s2_inuse & ~s_cb & age[TKW-1];")
mut("ctl", "B-123", "RETRY / GIVEUP decision without the noticed guard",
    "s_ntc & (s_ntd == e_ep);", "s_ntc;")
mut("ctl", "B-124", "GIVEUP cdw0 not taken from the descriptor argument",
    "= e_arg[IAU2_REC_CDW0_W-1:0];", "= {IAU2_REC_CDW0_W{1'b0}};")
mut("ctl", "B-117", "tick one cycle late (carry-in 0)",
    "ks_add(tc_q, ~tick_cyc, 1'b1);", "ks_add(tc_q, ~tick_cyc, 1'b0);")
mut("ctl", "B-125", "ABORT answer bit 0 inverted",
    "= e_n == {NW{1'b0}};", "= e_n != {NW{1'b0}};")
mut("ctl", "B-131", "DETACH frees a slot with a command at the drive",
    "wire w_dtf  = tgt & e_dt & s_ntc & ~s_out;", "wire w_dtf  = tgt & e_dt & s_ntc;")
mut("ctl", "B-124", "GIVEUP final record also for a detached core",
    "wire c_gur  = c_g & e_gu & ~s_cb & ~s_dt;", "wire c_gur  = c_g & e_gu & ~s_cb;")
mut("ctl", "B-136", "quarantine keeps no fresh tick stamp",
    "t_q ? (M_TICK | M_POOL)", "t_q ? M_POOL")
mut("ctl", "B-118", "sweep pass ends one slot early",
    "(sw_ptr_q == SLAST);", "(sw_ptr_q == SLAST - 1'b1);")
mut("ctl", "B-127", "RETRY_ALL on a dead drive takes the reset form",
    "wire rf     = e_rg & ~dead_q;", "wire rf     = e_rg;")
# ---- fetch -----------------------------------------------------------------------------------------------------------
mut("fetch", "B-013", "a backward doorbell not ignored",
    "wire           db_bad = db_far | (~(|db_a[LNW-1:PDW]) & ~db_ge[PDW]);", "wire           db_bad = db_far;")
mut("fetch", "B-014", "issue round robin stuck",
    "if (dfire) irr_q <= ip + 1'b1;", "if (dfire) irr_q <= ip;")
mut("fetch", "B-017", "unpack round robin stuck",
    "if (load)  urr_q <= up + 1'b1;", "if (load)  urr_q <= up;")
mut("fetch", "B-020", "descriptor fetch not held off by a pass-through read",
    "wire           dfire  = dsc_v & ~ptr_valid & mr_ready;", "wire           dfire  = dsc_v & mr_ready;")
mut("fetch", "B-019", "a request issued in its core's clear cycle stays live",
    "l_q <= ~clr_c[ip];", "l_q <= 1'b1;")
mut("fetch", "B-016", "reorder line not released when its half 1 is taken",
    " & ~({{(RN-1){1'b0}}, tk1} << ds_l_q[1:0]);", ";")
mut("fetch", "B-015", "next line address not advanced",
    "wire [KW-1:0]  nxa_s = ks_add({{(KW-LW){1'b0}}, nxa_q}, {KW{1'b0}}, 1'b1);",
    "wire [KW-1:0]  nxa_s = ks_add({{(KW-LW){1'b0}}, nxa_q}, {KW{1'b0}}, 1'b0);")
mut("fetch", "B-017", "line advances after half 0",
    "ks_add({{(KW-LNW){1'b0}}, ld_q}, {KW{1'b0}}, lh_q);", "ks_add({{(KW-LNW){1'b0}}, ld_q}, {KW{1'b0}}, 1'b1);")
mut("fetch", "B-013", "doorbell W = count, not count / 2",
    "db_w_q <= db_evt_cnt[LNW:1];", "db_w_q <= db_evt_cnt[LNW-1:0];")
# ---- intake ----------------------------------------------------------------------------------------------------------
mut("intake", "B-023", "Invalid NS or Format ranks above Invalid Opcode",
    "st_bad = bad_op ? IAU2_STATUS_INVALID_OPCODE :",
    "st_bad = ~att_i ? IAU2_STATUS_INVALID_NAMESPACE_OR_FORMAT : bad_op ? IAU2_STATUS_INVALID_OPCODE :")
mut("intake", "B-026", "count == MAX_BLOCKS + 1 accepted",
    "wire bad_maxb = {1'b0, cnt} >= maxb_i;", "wire bad_maxb = {1'b0, cnt} > maxb_i;")
mut("intake", "B-026", "the 2 MiB limit applies with LIST too",
    "((fl & IAU2_F_LIST) == 8'd0) & big;", "big;")
mut("intake", "B-027", "DSM with 256 ranges accepted",
    "cnt} >= IAU2_DSM_RANGES_MAX);", "cnt} > IAU2_DSM_RANGES_MAX);")
mut("intake", "B-028", "a shut tile does not answer BUSY NNR",
    "wire nnr    = (up_i != UP1) | shut_q;", "wire nnr    = (up_i != UP1);")
mut("intake", "B-049", "A-24: no guaranteed slot (pool only)",
    "~(slot_ok & (guar_ok[i_c_q] | pool_ok))", "~(slot_ok & pool_ok)")
mut("intake", "B-029", "pass-through with a full PT buffer admitted",
    " | (is_pt & pt_full);", ";")
mut("intake", "B-037", "RETRY / GIVEUP of another core's slot accepted",
    "s2_inuse & (s2_core == i_c_q) & s2_st[IAU2_ST_NOTICE_LSB]", "s2_inuse & s2_st[IAU2_ST_NOTICE_LSB]")
mut("intake", "B-025", "drive == NDRIVE counts as attached",
    "dr7} < NDRIVE;", "dr7} <= NDRIVE;")
mut("intake", "B-027", "pass-through address alignment checked at 4 bytes",
    "(bufa[2:0] != 3'd0);", "(bufa[1:0] != 2'd0);")
mut("intake", "B-038", "RETRY of an OUT slot may answer BUSY 0",
    "~r_nnr & ~s2_out & ~pick_ok;", "~r_nnr & ~pick_ok;")
# ---- regs ------------------------------------------------------------------------------------------------------------
mut("regs", "B-003", "REC_ADDR alignment not validated",
    " & (rec_q[LB-1:0] == {LB{1'b0}});", ";")
mut("regs", "B-002", "core block fields writable while ACTIVE",
    "| (st_q == ST_REFUSED);", "| (st_q == ST_REFUSED) | act;")
mut("regs", "B-008", "QUEUES == QPD + 1 accepted",
    "(qcfg32 <= QPD)", "(qcfg32 <= QPD + 1)")
mut("regs", "B-008", "LBA_SHIFT 9 refused",
    "(sh32 >= IAU2_LBA_SHIFT_MIN)", "(sh32 > IAU2_LBA_SHIFT_MIN)")
mut("regs", "B-009", "a STATE event of queue index == QUEUES accepted",
    "(qx < {{(32 - QNW){1'b0}}, drv_queues[QNW*qdi +: QNW]})", "(qx <= {{(32 - QNW){1'b0}}, drv_queues[QNW*qdi +: QNW]})")
mut("regs", "B-004", "a REFUSED block frees on a nonzero write",
    "ST_REFUSED:   if (regw & ~reg_nz) st_d = ST_FREE;", "ST_REFUSED:   if (regw) st_d = ST_FREE;")
mut("regs", "B-003", "the doorbell does not restart from 0 at a registration",
    "if (acc_all[i])      db_q <= 64'd0;", "if (1'b0)      db_q <= 64'd0;")
mut("regs", "B-005", "a nonzero write in DETACHING not counted as bad_cfg",
    "(st_q != ST_FREE);", "(st_q == ST_ACTIVE) | (st_q == ST_REFUSED);")
# ---- tile (top-level wiring) -----------------------------------------------------------------------------------------
mut("tile", "B-141", "rg_ready not gated by the reset flop",
    "assign rg_ready = rg_rdy_s & rst_q_n;", "assign rg_ready = rg_rdy_s;")
mut("tile", "B-011", "quarantined gauge decremented at every free",
    "assign q_dec = free_v & free_qrel;", "assign q_dec = free_v;")
mut("tile", "B-011", "late counter wired to the dropped pulse",
    "assign cnt_inc[IAU2_CNT_LATE]          = inc_late;", "assign cnt_inc[IAU2_CNT_LATE]          = inc_dropped;")
mut("tile", "B-011", "bad_drive_req counter wired to the BAD pulse",
    "= inc_bad_req;", "= inc_bad;")
mut("tile", "B-113", "det_done does not wait for the mw skid",
    "assign rw_busy[g] = rw_busy_rw[g] | (|mwh_q);", "assign rw_busy[g] = rw_busy_rw[g];")
mut("tile", "B-133", "CTL SUP requests carry the sweep slot",
    "assign sup_slot[IAU2_CL_CTL*SW +: SW] = ctl_slot;", "assign sup_slot[IAU2_CL_CTL*SW +: SW] = swp_slot;")
# ---- primitives (rule cited: the B-row of the first user) ------------------------------------------------------------
mut("fifo", "B-079", "push accepted while full",
    "wire          do_push = push & ~full;", "wire          do_push = push;")
mut("fifo", "B-138", "pop accepted while empty",
    "wire          do_pop  = pop & ~empty;", "wire          do_pop  = pop;")
mut("fifo", "B-079", "full one entry early",
    "assign full  = cnt_q == DEPTH[CW-1:0];", "assign full  = cnt_q == LAST[CW-1:0];")
mut("rf", "B-016", "write enable ignored",
    "if (we) mem[waddr] <= wdata;", "mem[waddr] <= wdata;")
mut("rf", "B-104", "every read port reads at port 0's address",
    "mem[raddr[i*AW +: AW]];", "mem[raddr[0 +: AW]];")
mut("skid", "B-140", "in_ready always 1 (skid entry overrun)",
    "assign in_ready  = ~s_v_q;", "assign in_ready  = 1'b1;")
mut("skid", "B-140", "the skid entry is not drained first",
    "o_v_q <= s_v_q | in_valid;", "o_v_q <= in_valid;")
mut("skid", "B-140", "the output takes the input before the skid entry",
    "o_d_q <= s_v_q ? s_d_q : in_data;", "o_d_q <= in_data;")
mut("sram_sp", "B-058", "banked: row of the last read follows writes too",
    "if (brd) row_q <= row;", "if (en) row_q <= row;")
mut("sram_sp", "B-058", "generic: read data changes at a write",
    "else    rdata_q <= mem[addr];", "rdata_q <= mem[addr];")
mut("sram_sp", "B-058", "banked: read data selects the row of the current address",
    "assign rdata = do_all[row_q*TW +: WIDTH];", "assign rdata = do_all[row*TW +: WIDTH];")

# ---- the plan's example rules added after the T24 spec review (appended: the ids above stay) ------------------------
mut("intake", "B-040", "ABORT compaction also cancels the neighbour of a matching slot",
    "wire cm_cn  = cm_s2 & cm_m & ~cn_v_q;", "wire cm_cn  = cm_s2 & (cm_m | cnc_q) & ~cn_v_q;")
mut("ctl", "B-123", "RETRY of a timed-out slot leaves it as it was (no fresh stamp, PARKED and NOTICE kept)",
    "wire t_tk = c_rtw | (w_ra & ~s_ntc);", "wire t_tk = (w_ra & ~s_ntc);")
mut("ctl", "B-124", "GIVEUP final record takes its status from the argument bits",
    "= e_arg[IAU2_REC_CDW0_W-1:0];\n            lo_rec[IAU2_REC_STATUS_LSB +: IAU2_REC_STATUS_W] = e_sts;",
    "= e_arg[IAU2_REC_CDW0_W-1:0];\n            lo_rec[IAU2_REC_STATUS_LSB +: IAU2_REC_STATUS_W] = e_arg[IAU2_REC_STATUS_W-1:0];")
mut("ctl", "B-123", "quarantine skipped: RETRY or GIVEUP decision of a CB slot at the drive (c_cbo) leaves it as it was",
    "wire t_q  = c_cbo | c_guq | w_dq;", "wire t_q  = c_guq | w_dq;")
mut("ctl", "B-124", "quarantine skipped: GIVEUP of a slot that may be at the drive (c_guq) leaves it as it was",
    "wire t_q  = c_cbo | c_guq | w_dq;", "wire t_q  = c_cbo | w_dq;")
mut2("intake", "B-029", "bad-before-busy swapped: a BAD descriptor that also finds no room is answered BUSY",
     [("& ~((js_q == J_NEW) & bad_io);", "& ~((js_q == J_NEW) & bad_io & ~busy0);"),
      ("if (bad_op | bad_io) js_d = J_REJ;", "if (bad_op | (bad_io & ~(chk_go & busy0))) js_d = J_REJ;")])
mut("intake", "B-040", "ABORT compaction drops a kept neighbour peeked while a matching slot's CANCEL still waits",
    "wire cm_kp  = cm_s2 & ~cm_m;", "wire cm_kp  = cm_s2 & ~cm_m & ~cn_v_q;")

EQUIV = {}   # (block, what) -> one-line argument; equiv.txt lines "block | what | reason"
EQUIV_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "equiv.txt")
if os.path.exists(EQUIV_FILE):
    for ln in open(EQUIV_FILE):
        if ln.strip() and not ln.startswith("#"):
            blk, what, why = [x.strip() for x in ln.split("|", 2)]
            if not any(m[1] == blk and m[5] == what for m in M):
                sys.exit("equiv.txt: no mutant '%s | %s'" % (blk, what))
            EQUIV[(blk, what)] = why
MI = {m[0]: m for m in M}
BLOCKS = []
for m in M:
    if m[1] not in BLOCKS:
        BLOCKS.append(m[1])


def run(cmd, cwd, log, timeout):
    """Run cmd in its own process group and append its output to log; returns rc, None on a harness timeout."""
    with open(log, "a") as f:
        f.write("$ %s\n" % cmd)
        f.flush()
        p = subprocess.Popen(cmd, shell=True, cwd=cwd, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            rc = p.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()
            f.write("\nHARNESS TIMEOUT after %d s\n" % timeout)
            return None
    return rc


class EditError(Exception):
    pass


def mkcopy(d, edits):
    shutil.rmtree(d, ignore_errors=True)
    os.makedirs(d)
    shutil.copytree(os.path.join(REPO, "rtl/iau"), os.path.join(d, "rtl/iau"), ignore=shutil.ignore_patterns("__pycache__", "mut"))
    os.symlink(os.path.join(REPO, "spdk"), os.path.join(d, "spdk"))
    where = None
    for (f, old, new) in edits:
        p = os.path.join(d, f)
        s = open(p).read()
        if s.count(old) != 1:
            raise EditError("edit: %d matches" % s.count(old))
        where = "%s:%d" % (os.path.basename(f), s[:s.index(old)].count("\n") + 1)
        open(p, "w").write(s.replace(old, new))
    return where


MUST = "SLOTS=16384 NQ=64 QPD=2 CORES=16 POS=512 GUAR=256 DESC_LINES=256 REC_LINES=4096 FETCH_TILE=16 FETCH_CORE=4 PT_N=16"


UNIT_SEEDS = "1-3"
NSEEDS = int(UNIT_SEEDS.split("-")[1]) - int(UNIT_SEEDS.split("-")[0]) + 1
N_TBS = len(glob.glob(os.path.join(REPO, "rtl/iau/tb/unit/tb_*.sv")))     # what run_unit.sh all runs
REGRESS = (("scen", "bash rtl/iau/run_regress.sh --quick --scen-only", 7200),
           ("rand", "bash rtl/iau/run_regress.sh --quick --rand-only", 5400),
           ("replay", "bash rtl/iau/run_regress.sh --quick --replay", 9000))


def stage(cmd, d, log, tmo):
    """Runs one check; returns (rc, its own output): the verdict never reads another stage's lines."""
    off = os.path.getsize(log)
    rc = run(cmd, d, log, tmo)
    with open(log, "rb") as f:
        f.seek(off)
        return rc, f.read().decode(errors="replace")


def passed(kind, rc, out):
    if rc != 0:
        return False
    if kind == "unit":
        return len(re.findall(r"^TB PASS ", out, re.M)) >= NSEEDS
    return bool(re.search(r"^REGRESS PASS", out, re.M)) and not re.search(r"^REGRESS FAIL", out, re.M)


def checks(d, tbs, log, asap7, skip_unit=False):
    """Returns (verdict, stage, note). verdict: KILLED | INVALID | SURVIVED."""
    env = "ASAP7_DIR=%s " % asap7
    gp = " ".join("-G" + kv for kv in MUST.split())
    files = " ".join(l.strip() for l in open(os.path.join(d, "rtl/iau/filelist.f")) if l.strip() and not l.lstrip().startswith("//"))
    sva = " ".join(l.strip() for l in open(os.path.join(d, "rtl/iau/sva/filelist_sva.f")) if l.strip() and not l.lstrip().startswith("//"))
    rc = run("verilator --lint-only -Wno-fatal --assert -Irtl/iau/src -y %s/sram/v --top-module iau2_tile %s %s %s"
             % (asap7, gp, files, sva), d, log, 900)
    if rc != 0:
        return "INVALID", "build", "verilator did not elaborate"
    touts = []
    stages = [] if skip_unit else [("unit", env + "bash rtl/iau/run_unit.sh %s --seeds %s" % (tb, UNIT_SEEDS), 3600) for tb in tbs]
    stages += [(st, env + cmd, tmo) for (st, cmd, tmo) in REGRESS]
    for (st, cmd, tmo) in stages:
        rc, out = stage(cmd, d, log, tmo)
        if rc is None:
            touts.append(st)
            continue
        if not passed(st, rc, out):
            return "KILLED", st, " ".join(out.splitlines()[-2:])[:160]
    return "SURVIVED", "", ("TIMEOUT(%s) " % ",".join(touts)) if touts else ""


def edit_text(m):
    return "; ".join("%s => %s" % (re.sub(r"\s+", " ", o).strip()[:70], re.sub(r"\s+", " ", n).strip()[:70]) for (o, n) in m[3])


def write_results(out):
    """results.txt in mutant order from the per-mutant lines, atomically."""
    fs = sorted(glob.glob(out + "/res/m*.txt"), key=lambda f: int(re.search(r"m(\d+)\.txt$", f).group(1)))
    tmp = out + "/results.txt.tmp"
    with open(tmp, "w") as f:
        for p in fs:
            f.write(open(p).read())
    os.replace(tmp, out + "/results.txt")
    return [int(re.search(r"m(\d+)\.txt$", p).group(1)) for p in fs]


LOCK = threading.Lock()


def one(args, k):
    m = MI[k]
    log = args.out + "/logs/m%02d.log" % k
    open(log, "w").close()
    d = os.path.join(args.work, "m%02d" % k)
    t0 = time.time()
    try:
        where = mkcopy(d, [(m[2], o, n) for (o, n) in m[3]])
        v, st, note = checks(d, [TB.get(m[1], m[1])], log, os.path.abspath(args.asap7), args.skip_unit)
    except EditError as e:
        where, v, st, note = os.path.basename(m[2]), "INVALID", str(e), ""
    if v == "SURVIVED":
        if (m[1], m[5]) in EQUIV:
            res = "EQUIV [%s]" % edit_text(m)
        else:
            res = "SURVIVED" + (" (unit skipped)" if args.skip_unit else "")
        res += (" " + note.strip()) if note.strip() else ""
    elif v == "INVALID":
        res = "INVALID(" + st + ")"
    else:
        res = "killed_by %s" % st
    line = "m%02d %s %s %s %s %s [%d s] // %s" % (k, m[1], where, m[4], res, os.path.relpath(log, REPO), time.time() - t0, m[5])
    with LOCK:
        open(args.out + "/res/m%02d.txt" % k, "w").write(line + "\n")
        write_results(args.out)
    if not args.keep and v == "KILLED":
        shutil.rmtree(d, ignore_errors=True)
    print(line, flush=True)
    return line


def control(args):
    os.makedirs(args.out + "/logs", exist_ok=True)
    log = args.out + "/logs/control.log"
    open(log, "w").close()
    d = os.path.join(args.work, "control")
    mkcopy(d, [])
    env = "ASAP7_DIR=%s " % os.path.abspath(args.asap7)
    t0 = time.time()
    res = []
    for st, cmd, tmo in (("unit", "bash rtl/iau/run_unit.sh all --seeds %s" % UNIT_SEEDS, 7200),) + REGRESS:
        rc, out = stage(env + cmd, d, log, tmo)
        n = len(re.findall(r"^TB PASS ", out, re.M))
        if st == "unit":
            ok = passed(st, rc, out) and n == N_TBS * NSEEDS     # one line per tb and seed; a run that stops early fails
            res.append("unit rc=%s TB PASS lines=%d (expected %d tbs x %d seeds)" % (rc, n, N_TBS, NSEEDS))
        else:
            ok = passed(st, rc, out)
            res.append("%s rc=%s %s" % (st, rc, "REGRESS PASS" if ok else "no pass line"))
        print("control", res[-1], flush=True)
        if not ok:
            line = "control FAIL at %s: %s" % (st, "; ".join(res))
            open(args.out + "/control.txt", "w").write(line + "\n")
            print(line)
            return 1
    line = "control PASS wall=%d s: %s" % (time.time() - t0, "; ".join(res))
    open(args.out + "/control.txt", "w").write(line + "\n")
    print(line)
    return 0


def pick_ids(spec):
    """all | comma list of ids, a-b ranges and block names; unknown ids, bad ranges are errors; duplicates dropped."""
    if spec == "all":
        return sorted(MI)
    ids = []
    for part in spec.split(","):
        part = part.strip()
        try:
            if part in BLOCKS:
                new = [m[0] for m in M if m[1] == part]
            elif "-" in part:
                a, b = (int(x) for x in part.split("-"))
                if a > b:
                    raise ValueError("range %s runs backwards" % part)
                new = list(range(a, b + 1))
            else:
                new = [int(part)]
        except ValueError as e:
            raise SystemExit("--ids: bad item '%s' (%s)" % (part, e))
        bad = [i for i in new if i not in MI]
        if bad:
            raise SystemExit("--ids: unknown mutant id %s (1..%d)" % (bad[0], len(M)))
        ids += new
    return list(dict.fromkeys(ids))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--work", default=os.path.join(REPO, ".build/iau_rtl/mut"))
    ap.add_argument("--out", default=OUT, help="results directory (default results/iau_rtl/mut)")
    ap.add_argument("--ids", default="all")
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--control", action="store_true")
    ap.add_argument("--keep", action="store_true")
    ap.add_argument("--skip-unit", action="store_true", help="informational: skip the unit stage")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--asap7", default=os.path.join(REPO, ".build/asap7"))
    a = ap.parse_args()
    if a.jobs < 1:
        ap.error("--jobs must be >= 1")
    a.work = os.path.abspath(a.work)
    a.out = os.path.abspath(a.out)
    if a.list:
        for m in M:
            print("m%02d %-9s %-5s %s" % (m[0], m[1], m[4], m[5]))
        print(len(M), "mutants")
        return 0
    os.makedirs(a.out + "/logs", exist_ok=True)
    os.makedirs(a.out + "/res", exist_ok=True)
    if a.control:
        return control(a)
    os.makedirs(a.work, exist_ok=True)
    ids = pick_ids(a.ids)
    for k in ids:      # only the selected ids are cleared: other results of this --out stay
        if os.path.exists(a.out + "/res/m%02d.txt" % k):
            os.remove(a.out + "/res/m%02d.txt" % k)
    with cf.ThreadPoolExecutor(max_workers=a.jobs) as ex:
        list(ex.map(lambda k: one(a, k), ids))
    have = write_results(a.out)
    lines = open(a.out + "/results.txt").read().splitlines()
    sur = [l for l in lines if " SURVIVED" in l]
    print("%d result lines, %d survivors" % (len(lines), len(sur)))
    if a.ids == "all" and have != sorted(MI):
        print("MISSING ids: %s" % sorted(set(MI) - set(have)))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
