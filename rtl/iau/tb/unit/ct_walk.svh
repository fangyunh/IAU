// Walk tests of tb_iau2_ctl (plan Task 15; included in ct_world after ct_prog.svh). Each test starts from reset.
// IOs are spread over NC cores and the drives DA, DB; per test the first part is announced and read by the drive,
// the rest is never announced (doorbells held by db_ready = 0). Expected counts come from the program: the IOs it
// made, split by drive, core and announce state (the tb's own appended / announced counts), never from the DUT.
    localparam int NC  = (CORES >= 3) ? 3 : CORES;                  // cores of the walk tests
    localparam int DA  = 0, DB = (ND > 1) ? 1 : 0;
    localparam int DNA = (ND > 5) ? 5 : ND;                          // a drive not attached (>= ND: never attached)
    localparam int NWK = (SLOTS >= 16384) ? 1000 : 24;             // IOs of a walk test (mid: 4 queues of 7)
    localparam int NSD = (SLOTS >= 16384) ? 500 : (SLOTS >= 64) ? 20 : 4;   // IOs in flight at SHUTDOWN
    localparam logic [15:0] ST_G = 16'h8A06, ST_D = 16'h8B08, ST_R = 16'h800E, ST_S = 16'h8C0A;   // test data statuses
    localparam int WMAX = 40 * SLOTS + 20000;                       // cycles a walk may take (loaded, records stalled)
    int xp_rt = 0, xp_gu = 0, xp_ab = 0, xp_wans = 0, xp_qi = 0, xp_qr = 0, xp_wrec = 0, xp_qrv = 0, xp_rqs = 0;
    int xp_mk = 0, xp_dd = 0, xp_aans = 0;

    task automatic wcmd(int c, logic [7:0] op, int d, int form, logic [15:0] sts, logic [63:0] bufa, int cbi);
        wk_form.push_back(form);
        ctl_desc(c, op, d, 0, sts, bufa, 0, cbi);
    endtask
    // B-134: the answer of a drive command (plain, to the sender, cb_arg = buf, cb_idx from w0), once
    task automatic exp_ans(int c, logic [63:0] bufa, int cbi, int cdw0, logic [15:0] sts, string m);
        `WAIT(recs[c].size() != 0, WMAX, m)
        exp_plain(c, bufa, cbi, cdw0, sts, m);
        xp_wans++;
    endtask
    task automatic read_drive(int d);
        logic [XW-1:0] bt[$];
        cyc(10);                                                     // doorbells of the last admissions land
        for (int k = 0; k < QPD; k++) if (sq_tail[d * QPD + k] != sq_head[d * QPD + k]) read_q(d * QPD + k, bt);
    endtask
    // the SSD reset (R7, D-039): STATE := 0 (the drive's queues deleted), the SSD's queues from 0, STATE := 1 for each
    task automatic drive_reset(int d);
        qst_q = d * QPD; qst_c = 1'b0; qst_v = 1'b1;
        cyc();
        qst_v = 1'b0; qst_c = 1'b1;
        cyc();
        for (int k = 0; k < QPD; k++) begin sq_tail[d * QPD + k] = 0; sq_head[d * QPD + k] = 0; end
        for (int k = 0; k < QPD; k++) begin
            qst_q = d * QPD + k; qst_v = 1'b1;
            cyc();
            qst_v = 1'b0;
            cyc();
        end
    endtask
    function automatic bit unann(int s); return qpos[s].p >= annc[qpos[s].q]; endfunction
    // n IOs, IO i of core i % NC to drive drv(i); the first nrd are announced and read by the drive
    task automatic make_ios(int n, int nrd, int dsel, logic [63:0] base, output int sl[$]);
        int x;
        sl.delete();
        for (int i = 0; i < n; i++) begin
            if (i == nrd) begin read_drive(DA); if (DB != DA) read_drive(DB); db_ready = 1'b0; end
            submit(i % NC, (dsel == 2) ? (((i / NC) % 2) ? DB : DA) : dsel ? DB : DA, base + i, x);
            sl.push_back(x);
        end
        if (n == nrd) begin read_drive(DA); if (DB != DA) read_drive(DB); end
    endtask
    function automatic void split(int sl[$], int d, output int on[$]);
        on.delete();
        foreach (sl[i]) if (d < 0 || amap[sl[i]].d == d) on.push_back(sl[i]);
    endfunction
    // records: plain (sts, cdw0) or exceptions (kind, sts), one per slot of sl, matched per core by cb_arg / slot
    task automatic exp_pset(int sl[$], logic [15:0] sts, logic [31:0] cdw0, string m);
        int per [CORES][$];
        foreach (sl[i]) per[amap[sl[i]].c].push_back(sl[i]);
        for (int c = 0; c < CORES; c++)
            while (per[c].size() != 0) begin
                rc_t r;
                int hit;
                get_rec(c, r, WMAX);
                hit = -1;
                foreach (per[c][j]) if (amap[per[c][j]].arg == r.r[IAU2_REC_CB_ARG_LSB +: IAU2_REC_CB_ARG_W]) hit = j;
                `CHECK(hit >= 0 && !r.two && fl(r) == IAU2_RF_VALID && fld(r, IAU2_REC_STATUS_LSB, IAU2_REC_STATUS_W) == sts &&
                       r.r[IAU2_REC_CDW0_LSB +: IAU2_REC_CDW0_W] == cdw0 &&
                       fld(r, IAU2_REC_CB_IDX_LSB, IAU2_REC_CB_IDX_W) == amap[per[c][hit]].cbi,
                       $sformatf("%s: one plain record per IO (core %0d, got %h)", m, c, r.r))
                if (hit >= 0) per[c].delete(hit);
            end
    endtask
    task automatic exp_xset(int sl[$], logic [15:0] sts);
        int per [CORES][$];
        foreach (sl[i]) per[amap[sl[i]].c].push_back(sl[i]);
        for (int c = 0; c < CORES; c++) if (per[c].size() != 0) exp_set(c, per[c], IAU2_X_ABORTED, 0, 0, sts);
    endtask
    task automatic no_recs(string m);
        for (int c = 0; c < CORES; c++) `CHECK(recs[c].size() == 0, $sformatf("%s: no record for core %0d", m, c))
    endtask
    task automatic done_all(int sl[$]);
        foreach (sl[i]) done_s(sl[i]);
    endtask
    function automatic int n_iu(int sl[$]);
        int n = 0;
        foreach (sl[i]) n += iu[sl[i]];
        return n;
    endfunction
    // the requeue path refuses for n cycles once ctl is in state st (its RESET or UP is offered: held, B-128)
    task automatic rq_hold(int st, int n);
        `WAIT(u_ct.xs_q == st, WMAX, $sformatf("engine state %0d (a requeue entry offered)", st))
        rq_stall = 1'b1;
        cyc(n);
        rq_stall = 1'b0;
    endtask
    task automatic exp_busy(int c, int d, logic [15:0] sts, string m);
        rc_t r;
        push(c, dsc(IAU2_OP_READ, d, 1, 64'h0, 64'h4000_0000, 64'hB5B5));
        get_rec(c, r);
        `CHECK(r.two && fld(r, RW + IAU2_EXC_KIND_LSB, IAU2_EXC_KIND_W) == IAU2_X_BUSY &&
               fld(r, IAU2_REC_STATUS_LSB, IAU2_REC_STATUS_W) == sts, m)
    endtask

    // ---- DRIVE_DOWN and DRIVE_RETRY_ALL (B-126, B-128, B-129); RETRY, GIVEUP, ABORT of the other drive and a sweep
    // pass during the walk ------------------------------------------------------------------------------------------
    task automatic t_dd_ra();
        int sl [$], sa [$], sb [$], ea, eb1, eb2, ab, ta, ni0, ns0, q0, s0, rd0 [SLOTS];
        logic [XW-1:0] c0 [SLOTS];
        rc_t r;
        do_reset(); attach(DA); attach(DB);
        tick_cyc = 0;
        submit(0, DA, 64'h1_8000, ta);                         // times out alone (the others one tick younger)
        read_drive(DA);
        tick_cyc = 1; cyc(); tick_cyc = 0; cyc();
        make_ios(NWK, NWK / 2, 2, 64'h1_0000, sl);
        pass_at(TKW'(amap[ta].stamp + 2), 32'h7FFF_FFFF);
        exp_exc(0, ta, IAU2_X_TIMEOUT, 1, 1, 16'h0, r);
        tick_cyc = 0;
        done_s(ta);                                            // its late completion: the final record, held (CB)
        exp_plain(0, amap[ta].arg, amap[ta].cbi, 32'h0, 16'h0, "D-038 a late completion before the decision");
        sl.push_front(ta);
        split(sl, DA, sa); split(sl, DB, sb);
        foreach (sa[i]) c0[sa[i]] = rcmd[sa[i]];
        ea = sa[1]; eb1 = sb[0]; eb2 = sb[1]; ab = sb[sb.size() - 1];
        `CHECK(!unann(ea) && !unann(eb1) && !unann(eb2) && unann(ab), "test setup: three IOs read, the last one of B not announced")
        done_s(ea, SC_DTE); exp_exc(amap[ea].c, ea, IAU2_X_ERROR, 1, 0, cqst(SC_DTE), r);
        done_s(eb1, SC_DTE); exp_exc(amap[eb1].c, eb1, IAU2_X_ERROR, 1, 0, cqst(SC_DTE), r);
        done_s(eb2, SC_DTE); exp_exc(amap[eb2].c, eb2, IAU2_X_ERROR, 1, 0, cqst(SC_DTE), r);
        // B-126: every IO of A neither PARKED nor CB is parked (ea is parked, ta called back); B untouched
        wcmd(0, IAU2_OP_DRIVE_DOWN, DA, 2, 0, 64'hDD01, 50);
        exp_ans(0, 64'hDD01, 50, sa.size() - 2, 0, "B-126 DRIVE_DOWN answer: IOs parked");
        quiet();
        no_recs("B-126 parking is silent");
        `CHECK(n_iu(sl) == sl.size(), "DRIVE_DOWN frees nothing")
        drive_reset(DA);
        // B-128, B-129: the reset form, with a sweep pass running (one tick: nothing due) and RETRY, GIVEUP and ABORT
        // of drive B taken by intake while the walk runs (their INT ops interleave with the walk's CTL ops)
        pass_at(TKW'(amap[ta].stamp + 5), 32'h7FFF_FFFF);        // the others' age 0: a pass, nothing due
        ni0 = nint_wk; ns0 = nswp_wk; q0 = nqr; s0 = nrq[IAU2_RQK_SLOT];
        wcmd(1, IAU2_OP_DRIVE_RETRY_ALL, DA, 0, 0, 64'hDA01, 51);
        `WAIT(u_ct.xs_q == u_ct.X_WK, 4000, "the RETRY_ALL walk starts")
        decide(amap[eb1].c, IAU2_OP_GIVEUP, eb1, cqst(SC_DTE), 64'h4E1);
        decide(amap[eb2].c, IAU2_OP_RETRY, eb2);
        ctl_desc(amap[ab].c, IAU2_OP_ABORT, DB, 0, 0, 64'hAB10, amap[ab].arg, 52);
        exp_ans(1, 64'hDA01, 51, sa.size() - 1, 0, "B-128, B-129 RETRY_ALL answer: IOs resent (ta called back: ended)");
        `CHECK(SLOTS < 16384 || (nint_wk > ni0 && nswp_wk > ns0 && nrqf > 0),
               "INT ops, the sweep pass and requeue retries (ABORT compaction holds the requeue server) during the walk")
        `CHECK(nqr == q0 + 1 && nrq[IAU2_RQK_SLOT] == s0 + sa.size() - 1, "B-128 one qr, B-129 one requeue SLOT per IO of A")
        xp_qrv++; xp_rqs += sa.size() - 1;
        exp_plain(amap[eb1].c, amap[eb1].arg, amap[eb1].cbi, 32'h4E1, cqst(SC_DTE), "the GIVEUP queued behind the walk");
        exp_exc(amap[ab].c, ab, IAU2_X_ABORTED, 0, 0, IAU2_STATUS_ABORTED_BY_REQUEST, r);
        exp_plain(amap[ab].c, 64'hAB10, 52, 32'h0, 16'h0, "the ABORT behind the walk: one cancelled");
        xp_gu++; xp_rt++; xp_ab++; xp_aans++;
        quiet();
        tick_cyc = 0;
        // the called-back IO is held for its decision, which frees it
        `CHECK(iu[ta], "B-129 a called-back IO is held through the reset form")
        decide(0, IAU2_OP_GIVEUP, ta, IAU2_STATUS_ABORTED_BY_REQUEST);
        xp_gu++;
        `WAIT(!iu[ta], 400, "the decision frees it")
        sa.delete(0);
        // every IO of A is read again once (the resent commands equal the first ones), then completes once
        db_ready = 1'b1;
        foreach (sa[i]) rd0[sa[i]] = rd_cnt[sa[i]];
        read_drive(DA);
        foreach (sa[i]) `CHECK(rd_cnt[sa[i]] == rd0[sa[i]] + 1 && (rd0[sa[i]] == 0 || rcmd[sa[i]] == c0[sa[i]]),
                               "B-129 every IO of A is resent once after the reset")
        done_all(sa);
        exp_pset(sa, 16'h0, 32'h0, "the resent IOs complete");
        decide(amap[ea].c, IAU2_OP_GIVEUP, ea, cqst(SC_DTE));   // resent with its notice: the late record came, now freed
        xp_gu++;
        `WAIT(!iu[ea], 400, "D-038 the decision frees the resent noticed IO")
        read_drive(DB);
        sb.delete(sb.size() - 1);                                // ab was cancelled
        sb.delete(0);                                            // eb1 was given up
        done_all(sb);
        exp_pset(sb, 16'h0, 32'h0, "drive B's IOs (eb2 resent by its RETRY) complete");
        quiet();
        `CHECK(n_iu(sl) == 0, "every IO ended once")
        no_recs("no extra record");
        submit(NC - 1, DA, 64'h1_FFFF, ea); read_drive(DA); done_s(ea);
        exp_plain(NC - 1, amap[ea].arg, amap[ea].cbi, 32'h0, 16'h0, "B-128 the drive is up after UP");
    endtask

    // ---- Command Sequence Error, Invalid NS (B-127), the dead drive and its late completions (B-130), the reset form
    // of GIVEUP_ALL freeing quarantined slots (D-043) -------------------------------------------------------------
    task automatic t_dead();
        int sl [$], sb [$], sw [$], sq [$], sr [$], eb, tb_, x, q0, r0, m0, nb, nq0, nr0, nl0;
        logic [XW-1:0] cmd;
        rc_t r;
        do_reset(); attach(DA); attach(DB);
        tick_cyc = 0;
        submit(0, DB, 64'h2_0000, tb_);
        read_drive(DB);
        tick_cyc = 1; cyc(); tick_cyc = 0; cyc();                 // the others one tick younger: only tb_ times out
        make_ios(NWK / 2, NWK / 4, 1, 64'h2_0001, sl);
        sb = sl; sb.push_front(tb_);
        eb = sl[0];
        done_s(eb, SC_DTE); exp_exc(amap[eb].c, eb, IAU2_X_ERROR, 1, 0, cqst(SC_DTE), r);
        pass_at(TKW'(amap[tb_].stamp + 2), 32'h7FFF_FFFF);
        exp_exc(0, tb_, IAU2_X_TIMEOUT, 1, 1, 16'h0, r);
        tick_cyc = 0;
        quiet();
        // B-126, B-127: not attached -> Invalid NS or Format; not down -> Command Sequence Error; nothing reset
        q0 = nqr; r0 = nrq[0] + nrq[1] + nrq[2];
        wcmd(0, IAU2_OP_DRIVE_DOWN, DNA, 2, 0, 64'hD1, 60);
        exp_ans(0, 64'hD1, 60, 0, IAU2_STATUS_INVALID_NAMESPACE_OR_FORMAT, "B-126 DRIVE_DOWN of a drive not attached");
        wcmd(0, IAU2_OP_DRIVE_RETRY_ALL, DNA, 2, 0, 64'hD2, 61);
        exp_ans(0, 64'hD2, 61, 0, IAU2_STATUS_INVALID_NAMESPACE_OR_FORMAT, "B-127 RETRY_ALL of a drive not attached");
        wcmd(0, IAU2_OP_DRIVE_GIVEUP_ALL, DNA, 2, ST_G, 64'hD3, 62);
        exp_ans(0, 64'hD3, 62, 0, IAU2_STATUS_INVALID_NAMESPACE_OR_FORMAT, "B-127 GIVEUP_ALL of a drive not attached");
        wcmd(0, IAU2_OP_DRIVE_RETRY_ALL, DB, 2, 0, 64'hD4, 63);
        exp_ans(0, 64'hD4, 63, 0, IAU2_STATUS_COMMAND_SEQUENCE_ERROR, "B-127 RETRY_ALL without DRIVE_DOWN");
        wcmd(0, IAU2_OP_DRIVE_GIVEUP_ALL, DB, 2, ST_G, 64'hD5, 64);
        exp_ans(0, 64'hD5, 64, 0, IAU2_STATUS_COMMAND_SEQUENCE_ERROR, "B-127 GIVEUP_ALL without DRIVE_DOWN");
        wcmd(0, IAU2_OP_DRIVE_DOWN, DB, 2, 0, 64'hD6, 65);
        exp_ans(0, 64'hD6, 65, sb.size() - 2, 0, "B-126 DRIVE_DOWN: the two noticed IOs are parked already");
        wcmd(0, IAU2_OP_DRIVE_RETRY_ALL, DB, 2, 0, 64'hD7, 66);
        exp_ans(0, 64'hD7, 66, 0, IAU2_STATUS_COMMAND_SEQUENCE_ERROR, "B-127 RETRY_ALL of a dead drive (no fresh set)");
        quiet();
        `CHECK(nqr == q0 && nrq[0] + nrq[1] + nrq[2] == r0 && n_iu(sb) == sb.size(), "B-127 nothing reset, nothing ended")
        no_recs("B-127 answers only");
        // B-130: the dead drive's GIVEUP_ALL: mark-waiting, then one plain record per IO (status from the
        // descriptor); never announced -> freed; noticed -> held (CB); else quarantined; the drive stays down
        sw.delete(); sq.delete();
        foreach (sb[i]) if (unann(sb[i])) sw.push_back(sb[i]); else if (sb[i] != eb && sb[i] != tb_) sq.push_back(sb[i]);
        `CHECK(sw.size() > 0 && sq.size() > 2, "test setup: IOs never announced and IOs at the drive")
        m0 = nmk; nq0 = nqi;
        wcmd(NC - 1, IAU2_OP_DRIVE_GIVEUP_ALL, DB, 1, ST_D, 64'hD8, 67);
        exp_pset(sb, ST_D, 32'h0, "B-130 dead drive: a final plain record per IO");
        exp_ans(NC - 1, 64'hD8, 67, sb.size(), 0, "B-130 dead GIVEUP_ALL answer: IOs given up");
        xp_wrec += sb.size(); xp_mk += sw.size(); xp_qi += sq.size();
        quiet();
        `CHECK(nmk == m0 + sw.size(), "B-130 one mark-waiting op per position never announced")
        `CHECK(n_iu(sw) == 0 && n_iu(sq) == sq.size() && iu[eb] && iu[tb_] && nqi == nq0 + sq.size(),
               "B-130 never announced freed, at the drive quarantined, noticed held for the decision")
        exp_busy(1, DB, IAU2_STATUS_NAMESPACE_NOT_READY, "B-130 the dead drive stays down");
        // again: DRIVE_DOWN finds every IO of B called back (CB): nothing parked
        wcmd(0, IAU2_OP_DRIVE_DOWN, DB, 2, 0, 64'hDA, 69);
        exp_ans(0, 64'hDA, 69, 0, 0, "B-126 DRIVE_DOWN skips called-back IOs");
        `CHECK(wk_len <= 2 * SLOTS + 4, $sformatf("design.md 6: an uncontended walk takes 2 cycles per slot (%0d cycles)", wk_len))
        // the freed slots of B's never-announced IOs are reused by drive A (free list first, B-052); a second dead
        // GIVEUP_ALL marks only in-use slots of B at B's unannounced positions: none
        sr.delete();
        db_ready = 1'b1;
        foreach (sw[i]) begin submit(i % NC, DA, 64'h2_8000 + i, x); sr.push_back(x); end
        `CHECK(sr == sw, "test setup: drive A reuses the freed slots")
        m0 = nmk;
        wcmd(1, IAU2_OP_DRIVE_GIVEUP_ALL, DB, 1, ST_D, 64'hDB, 70);
        exp_ans(1, 64'hDB, 70, 0, 0, "B-130 a second dead GIVEUP_ALL: every IO called back already");
        xp_mk += sw.size();
        `CHECK(nmk == m0 + sw.size(), "B-130 mark-waiting visits the positions again; the reused slots are not marked")
        read_drive(DA);
        done_all(sr);
        exp_pset(sr, 16'h0, 32'h0, "drive A's IOs in the reused slots run on");
        // the decisions: the error one frees, the timed-out one (OUT: may be at the drive) is quarantined
        decide(amap[eb].c, IAU2_OP_GIVEUP, eb, cqst(SC_DTE));
        decide(0, IAU2_OP_GIVEUP, tb_, IAU2_STATUS_ABORTED_BY_REQUEST);
        xp_gu += 2; xp_qi++;
        quiet();
        `CHECK(!iu[eb] && iu[tb_] && nqi == nq0 + sq.size() + 1, "D-038, D-039 the decision after a dead drive's give-up")
        no_recs("the decisions of called-back IOs");
        // the dead drive's late completions free the quarantined slots silently (all but two)
        sq.push_back(tb_);
        read_drive(DB);
        nr0 = nqrel; nl0 = nlate;
        for (int i = 0; i < sq.size() - 2; i++) done_s(sq[i]);
        quiet();
        `CHECK(nqrel == nr0 + sq.size() - 2 && nlate == nl0 + sq.size() - 2 && n_iu(sq) == 2,
               "B-096 late completions of a dead drive free its quarantined slots")
        xp_qr += sq.size() - 2;
        no_recs("late completions of a dead drive");
        // D-043: the reset form of GIVEUP_ALL frees the remaining quarantined slots silently (not counted)
        drive_reset(DB);
        wcmd(0, IAU2_OP_DRIVE_GIVEUP_ALL, DB, 0, ST_R, 64'hD9, 68);
        exp_ans(0, 64'hD9, 68, 0, 0, "D-043 GIVEUP_ALL of a reset drive: quarantined slots freed, not counted");
        xp_qrv++; xp_qr += 2;
        quiet();
        `CHECK(n_iu(sb) == 0 && nqrel == nr0 + sq.size(), "D-043 the quarantined slots of a reset drive are freed")
        no_recs("quarantined slots freed silently");
        submit(1, DB, 64'h2_FFFF, x); read_drive(DB); done_s(x);
        exp_plain(1, amap[x].arg, amap[x].cbi, 32'h0, 16'h0, "the drive is up after the reset form");
    endtask

    // ---- GIVEUP_ALL of a reset drive with IOs in flight: an ABORTED exception per IO (D-043, B-129), records that do
    // not fit (memory face stalled part of the time) retry the walk op and squash the younger one (B-155) ----------
    task automatic t_ga_reset();
        int sl [$], sa [$], sb [$], sf [$], ea, k0, x;
        logic [XW-1:0] cmd;
        rc_t r;
        do_reset(); attach(DA); attach(DB);
        make_ios(NWK, NWK / 2, 2, 64'h3_0000, sl);
        split(sl, DA, sa); split(sl, DB, sb);
        ea = sa[0];
        done_s(ea, SC_DTE); exp_exc(amap[ea].c, ea, IAU2_X_ERROR, 1, 0, cqst(SC_DTE), r);
        wcmd(0, IAU2_OP_DRIVE_DOWN, DA, 2, 0, 64'hE1, 70);
        exp_ans(0, 64'hE1, 70, sa.size() - 1, 0, "DRIVE_DOWN answer");
        quiet();
        drive_reset(DA);
        k0 = nkill;
        mw_p = 0;                                              // stalled until a walk record is refused, then 60 %
        wcmd(1, IAU2_OP_DRIVE_GIVEUP_ALL, DA, 0, ST_G, 64'hE2, 71);
        `WAIT(nkill > k0 || u_ct.xs_q == u_ct.X_ANS, WMAX, "a walk record refused")
        cyc(20);
        mw_p = 40;
        `CHECK(nkill > k0, "B-155 a refused walk record retries its op and squashes the younger one")
        exp_xset(sa, ST_G);
        exp_ans(1, 64'hE2, 71, sa.size(), 0, "D-043 GIVEUP_ALL of a reset drive: IOs ended");
        mw_p = 100;
        xp_wrec += sa.size(); xp_qrv++;
        quiet();
        $display("ct_world SLOTS=%0d: GIVEUP_ALL walk with the face stalled: %0d squashed ops", SLOTS, nkill - k0);
        sf = sa; sf.delete(0);
        `CHECK(n_iu(sf) == 0 && iu[ea], "B-129 ended: freed, the noticed IO held for its decision")
        decide(amap[ea].c, IAU2_OP_GIVEUP, ea, cqst(SC_DTE));
        xp_gu++;
        `WAIT(!iu[ea], 400, "the decision frees it")
        db_ready = 1'b1;
        read_drive(DB);
        done_all(sb);
        exp_pset(sb, 16'h0, 32'h0, "the other drive's IOs run on");
        quiet();
        no_recs("one record per IO");
        submit(NC - 1, DA, 64'h3_FFFF, x); read_drive(DA); done_s(x);
        exp_plain(NC - 1, amap[x].arg, amap[x].cbi, 32'h0, 16'h0, "the drive is up after the reset form");
        wcmd(0, IAU2_OP_DRIVE_GIVEUP_ALL, DA, 2, ST_G, 64'hE3, 72);
        exp_ans(0, 64'hE3, 72, 0, IAU2_STATUS_COMMAND_SEQUENCE_ERROR, "B-128 down_x := 0 after the reset form");
    endtask

    // ---- DETACH with IOs at the drives and in the queues (B-131): orphans, no record, rw_reset, det_done after the
    // core's last record line left recw, the core registers again ----------------------------------------------------
    task automatic t_detach();
        int sl [$], s1 [$], so [$], sq [$], tt [$], e1, x1, t1, t2, x, nq0, nr0;
        logic [XW-1:0] cmd;
        rc_t r;
        do_reset(); attach(DA); attach(DB);
        tick_cyc = 0;
        submit(1, DB, 64'h5_8000, t1);
        submit(1, DB, 64'h5_8001, t2);
        read_drive(DB);
        tick_cyc = 1; cyc(); tick_cyc = 0; cyc();
        make_ios(NWK, NWK / 2, 2, 64'h5_0000, sl);
        pass_at(TKW'(amap[t1].stamp + 2), 32'h7FFF_FFFF);
        tt = {t1, t2};
        exp_set(1, tt, IAU2_X_TIMEOUT, 1, 1, 16'h0);
        tick_cyc = 0;
        nq0 = nqi;
        decide(1, IAU2_OP_GIVEUP, t2, IAU2_STATUS_ABORTED_BY_REQUEST, 64'h52);
        exp_plain(1, amap[t2].arg, amap[t2].cbi, 32'h52, IAU2_STATUS_ABORTED_BY_REQUEST, "t2 given up");
        quiet();
        `CHECK(nqi == nq0 + 1 && iu[t2], "t2 quarantined before the DETACH")
        xp_gu++; xp_qi++;
        sl.push_back(t1);
        foreach (sl[i]) if (amap[sl[i]].c == 1) s1.push_back(sl[i]); else so.push_back(sl[i]);
        e1 = s1[0]; x1 = s1[1];
        `CHECK(!unann(e1) && !unann(x1) && unann(s1[s1.size() - 2]), "test setup: core 1's IOs at the drive and in the queue")
        done_s(e1, SC_DTE); exp_exc(1, e1, IAU2_X_ERROR, 1, 0, cqst(SC_DTE), r);
        `CHECK(u_rw.g_core[1].ix_q != 0, "core 1's ring index moved before the DETACH")
        // a line of core 1 held in write A by the stalled memory face when the walk ends
        mw_p = 0;
        cyc(4);
        done_s(x1);
        `WAIT(rw_busy[1], 400, "a line of core 1 in write A")
        nq0 = nqi;
        wcmd(1, IAU2_OP_DETACH, 0, 2, 0, 0, 0);
        `WAIT(u_ct.xs_q == u_ct.X_DET, WMAX, "the DETACH walk ends")
        cyc(60);
        `CHECK(ndd[1] == 0 && rw_busy[1] && det[1], "B-131 det_done waits for the core's line to leave recw")
        mw_p = 100;
        `WAIT(ndd[1] == 1, 400, "B-131 det_done")
        xp_dd++;
        get_rec(1, r);
        `CHECK(r.r[IAU2_REC_CB_ARG_LSB +: IAU2_REC_CB_ARG_W] == amap[x1].arg, "the line picked before det goes out whole")
        `CHECK(!det[1] && !core_act[1] && u_rw.g_core[1].ix_q == 0 && !u_rw.g_core[1].lap_q && u_rw.g_core[1].ns_q == 0 &&
               u_rw.g_core[1].fs_q == 0, "B-131, B-113 det cleared, core not ACTIVE (REGISTERED reads 0), recw state reset")
        foreach (s1[i]) if (s1[i] != e1 && s1[i] != x1) sq.push_back(s1[i]);
        `CHECK(!iu[e1] && n_iu(sq) == sq.size() && nqi == nq0 + sq.size(),
               "B-131 the noticed IO without OUT freed, the others (the timed-out one included) orphans (quarantined)")
        xp_qi += sq.size();
        quiet();
        // the orphans' completions free them silently: those at the drive and those announced only now
        db_ready = 1'b1;
        read_drive(DA); read_drive(DB);
        nr0 = nqrel;
        sq.push_back(t2);
        done_all(sq);
        done_all(so);
        exp_pset(so, 16'h0, 32'h0, "the other cores' IOs run on");
        quiet();
        `CHECK(n_iu(sq) == 0 && nqrel == nr0 + sq.size(), "D-038 orphans freed at their completion")
        xp_qr += sq.size();
        no_recs("no record for a detached core's IOs");
        // core 1 registers again: its first record goes to ring line 0
        rereg[1] = 1'b1; cyc(); rereg[1] = 1'b0;
        submit(1, DA, 64'h5_FFFF, x); read_drive(DA); done_s(x);
        get_rec(1, r);
        `CHECK(r.r[IAU2_REC_CB_ARG_LSB +: IAU2_REC_CB_ARG_W] == amap[x].arg && ln_seen[1] && ln_first[1] == core_rec_line[LAW +: LAW],
               "B-113 after rw_reset the core's record lines start at ring line 0")
    endtask

    // ---- DETACH while a sweep pass runs (small build, FIN load: the sweep's reserved share outpaces the walk): a
    // det core's due slot is quarantined by the sweep silently (B-119), the rest by the walk; no record ---------------
    task automatic t_det_sweep();
        int o1, o2, f0, f1, nq0, no0, nr0;
        logic [XW-1:0] cmd;
        do_reset(); attach(DA);
        tick_cyc = 0;
        submit(0, DA, 64'h6_0000, f0); submit(0, DA, 64'h6_0001, f1);
        submit(1, DA, 64'h6_0002, o1); submit(1, DA, 64'h6_0003, o2);
        read_drive(DA);
        done_s(f0); done_s(f1);
        exp_plain(0, amap[f0].arg, amap[f0].cbi, 32'h0, 16'h0, "a lower slot freed");
        exp_plain(0, amap[f1].arg, amap[f1].cbi, 32'h0, 16'h0, "a lower slot freed");
        quiet();
        tick_cyc = 1; cyc(); tick_cyc = 0; cyc();               // one tick: o1 and o2 due at the next
        nq0 = nqi; no0 = norph;
        ld_q = 1'b1;
        wcmd(1, IAU2_OP_DETACH, 0, 2, 0, 0, 0);
        `WAIT(u_ct.xs_q == u_ct.X_WK, 400, "the DETACH walk starts")
        tick_cyc = 1; cyc(); tick_cyc = 32'h7FFF_FFFF;
        `WAIT(ndd[1] == 1, 2000, "det_done")
        ld_q = 1'b0;
        tick_cyc = 0;
        xp_dd++; xp_qi += 2;
        quiet();
        `CHECK(nqi == nq0 + 2 && norph > no0 && iu[o1] && iu[o2], "B-119, B-131 both orphans quarantined, one by the sweep")
        nr0 = nqrel;
        done_s(o1); done_s(o2);
        quiet();
        `CHECK(!iu[o1] && !iu[o2] && nqrel == nr0 + 2, "freed at their completion")
        xp_qr += 2;
        no_recs("no record of a detached core");
        rereg[1] = 1'b1; cyc(); rereg[1] = 1'b0;
    endtask

    // ---- a DRIVE_DOWN taken at intake before a queued RETRY_ALL executes: the RETRY_ALL's RESET, SLOT and UP entries
    // carry the old downs and are dropped at intake (B-048); the set counts as reset (B-127: n = reset_set: dead) --
    task automatic t_race();
        int sl [$], sw [$], sq [$], x, m0, nq0, nr0, k;
        logic [XW-1:0] cmd;
        do_reset(); attach(DA); attach(DB);
        make_ios(NWK / 2, NWK / 4, 0, 64'h8_0000, sl);
        foreach (sl[i]) if (unann(sl[i])) sw.push_back(sl[i]); else sq.push_back(sl[i]);
        wcmd(0, IAU2_OP_DRIVE_DOWN, DA, 2, 0, 64'hF1, 90);
        exp_ans(0, 64'hF1, 90, sl.size(), 0, "DRIVE_DOWN answer");
        quiet();
        drive_reset(DA);
        // ABORT answers of core NC - 1 (nothing to cancel) with the memory face stalled until one waits, the engine with it
        mw_p = 0;
        cyc(4);
        k = 0;
        do begin
            ctl_desc(NC - 1, IAU2_OP_ABORT, DB, 0, 0, 64'hF100 + k, 64'h7FFF, 100 + k);
            k++;
            cyc(60);
        end while (!(u_ct.ans_q && cel.size() == 1) && k < 12);
        `CHECK(k < 12, "test setup: an answer waits for the stalled memory face")
        wcmd(1, IAU2_OP_DRIVE_RETRY_ALL, DA, 0, 0, 64'hF2, 91);
        wcmd(1, IAU2_OP_DRIVE_DOWN, DA, 2, 0, 64'hF3, 92);
        `WAIT(cel.size() == 3, 4000, "RETRY_ALL and DRIVE_DOWN taken by intake behind the held answer")
        mw_p = 100;
        for (int i = 0; i < k; i++) exp_plain(NC - 1, 64'hF100 + i, 100 + i, 32'h1, 16'h0, "ABORT answers");
        xp_aans += k;
        exp_ans(1, 64'hF2, 91, sl.size(), 0, "the RETRY_ALL ran (its requeue entries dropped at intake)");
        exp_ans(1, 64'hF3, 92, sl.size(), 0, "the DRIVE_DOWN parks them again");
        xp_qrv++; xp_rqs += sl.size();
        quiet();
        `CHECK(drv_gate[DA*2 +: 2] == IAU2_GATE_FRESH && drv_up[DA*2 +: 2] == 2'd0, "B-048 the dropped RESET left the drive FRESH and down")
        wcmd(1, IAU2_OP_DRIVE_RETRY_ALL, DA, 2, 0, 64'hF4, 93);
        exp_ans(1, 64'hF4, 93, 0, IAU2_STATUS_COMMAND_SEQUENCE_ERROR, "B-127 the fresh set was reset already: dead");
        m0 = nmk; nq0 = nqi;
        wcmd(1, IAU2_OP_DRIVE_GIVEUP_ALL, DA, 1, ST_D, 64'hF5, 94);
        exp_pset(sl, ST_D, 32'h0, "B-130 the dead form: a plain record per IO");
        exp_ans(1, 64'hF5, 94, sl.size(), 0, "dead GIVEUP_ALL answer");
        xp_wrec += sl.size(); xp_mk += sw.size(); xp_qi += sq.size();
        quiet();
        `CHECK(nmk == m0 + sw.size() && n_iu(sw) == 0 && n_iu(sq) == sq.size() && nqi == nq0 + sq.size(),
               "B-130 the queues were not reset: the old unannounced positions are marked")
        // the SSD reset again (a new set): the reset form frees the quarantined slots
        drive_reset(DA);
        nr0 = nqrel;
        wcmd(1, IAU2_OP_DRIVE_GIVEUP_ALL, DA, 0, ST_R, 64'hF6, 95);
        exp_ans(1, 64'hF6, 95, 0, 0, "the reset form after the dead form");
        xp_qrv++; xp_qr += sq.size();
        quiet();
        `CHECK(n_iu(sq) == 0 && nqrel == nr0 + sq.size(), "D-043 quarantined slots of a reset drive freed")
        no_recs("nothing else");
        db_ready = 1'b1;
        submit(0, DA, 64'h8_FFFF, x); read_drive(DA); done_s(x);
        exp_plain(0, amap[x].arg, amap[x].cbi, 32'h0, 16'h0, "the drive is up again");
    endtask

    // ---- SHUTDOWN with IOs in flight (B-132, R8): one ABORTED exception each, then BUSY Namespace Not Ready. A timed-out
    // IO that was never announced is marked WAIT and ended (held for its decision, WAIT and OUT cleared) ------------
    task automatic t_shutdown();
        int sl [$], s2 [$], sw [$], sq [$], e, tw, x, m0, nq0, nr0, na;
        logic [TKW-1:0] ta;
        rc_t r;
        do_reset(); attach(DA); if (DB != DA) attach(DB);
        tick_cyc = 0;
        make_ios(NSD / 2, NSD / 2, 2, 64'h7_0000, sl);              // announced and read, stamp ta
        ta = amap[sl[0]].stamp;
        db_ready = 1'b0;
        pass_at(TKW'(ta + 3), 0);                                   // tw stamped ta + 3, the rest ta + 4
        submit(1, DA, 64'h7_8000, tw);
        tick_cyc = 1; cyc(); tick_cyc = 0; cyc();
        make_ios(NSD / 2 - 1, 0, 2, 64'h7_4000, s2);
        pass_at(TKW'(ta + 5), 32'h7FFF_FFFF);                       // tw due (age 2), the others age 1
        exp_exc(1, tw, IAU2_X_TIMEOUT, 1, 1, 16'h0, r);
        tick_cyc = 0;
        sl = {sl, s2};
        sl.push_back(tw);
        e = sl[0];
        done_s(e, SC_DTE); exp_exc(amap[e].c, e, IAU2_X_ERROR, 1, 0, cqst(SC_DTE), r);
        foreach (sl[i]) if (unann(sl[i])) begin if (sl[i] != tw) sw.push_back(sl[i]); end
                        else if (sl[i] != e) sq.push_back(sl[i]);
        `CHECK(sw.size() > 0 && sq.size() > 0 && unann(tw), "test setup: IOs never announced and IOs at the drives")
        m0 = nmk; nq0 = nqi;
        wcmd(0, IAU2_OP_SHUTDOWN, 1, 2, ST_S, 64'h5D, 80);     // drive field 1: ignored, every drive from 0 (R8)
        exp_xset(sl, ST_S);
        exp_ans(0, 64'h5D, 80, sl.size(), 0, "B-132 SHUTDOWN answer: IOs ended");
        xp_wrec += sl.size(); xp_mk += sw.size() + 1; xp_qi += sq.size();
        quiet();
        `CHECK(nmk == m0 + sw.size() + 1 && n_iu(sw) == 0 && n_iu(sq) == sq.size() && iu[e] && iu[tw] &&
               nqi == nq0 + sq.size() && shut, "B-132 never announced freed, at a drive quarantined, noticed held; shut")
        no_recs("one ABORTED exception per IO");
        // while shut: IO descriptors BUSY Namespace Not Ready, RETRY_ALL Command Sequence Error, GIVEUP_ALL dead
        exp_busy(1, DA, IAU2_STATUS_NAMESPACE_NOT_READY, "B-132 after SHUTDOWN an IO is BUSY Namespace Not Ready");
        drive_reset(DA);                                        // a fresh set: only shut makes the drive dead now
        wcmd(0, IAU2_OP_DRIVE_RETRY_ALL, DA, 2, 0, 64'h5E, 81);
        exp_ans(0, 64'h5E, 81, 0, IAU2_STATUS_COMMAND_SEQUENCE_ERROR, "B-132 RETRY_ALL while shut");
        na = 1;                                                     // tw's position: called back, not marked
        foreach (sw[i]) if (amap[sw[i]].d == DA) na++;
        wcmd(0, IAU2_OP_DRIVE_GIVEUP_ALL, DA, 1, ST_D, 64'h5F, 82);
        exp_ans(0, 64'h5F, 82, 0, 0, "B-132 GIVEUP_ALL while shut: the dead form, nothing left to give up");
        xp_mk += na;
        decide(amap[e].c, IAU2_OP_GIVEUP, e, cqst(SC_DTE));
        decide(1, IAU2_OP_GIVEUP, tw, IAU2_STATUS_ABORTED_BY_REQUEST);
        xp_gu += 2;
        quiet();
        `CHECK(!iu[e] && !iu[tw], "the decisions free the held IOs (never at a drive: no OUT)")
        nr0 = nqrel;
        done_all(sq);
        quiet();
        `CHECK(n_iu(sq) == 0 && nqrel == nr0 + sq.size(), "late completions free the quarantined slots")
        xp_qr += sq.size();
        no_recs("no record after SHUTDOWN's");
    endtask

    // ---- small build: the reset-form GIVEUP_ALL of every slot with the memory face stalled and core 1's line nearly
    // full: the last slot's ABORTED exception is refused and its op retried until the face resumes (the walk ends
    // only after the last slot's op is done, B-133) -------------------------------------------------------------------
    task automatic t_last_small();
        int sl [$], f0;
        do_reset(); attach(DA);
        make_ios(SLOTS, SLOTS, 0, 64'h9_0000, sl);
        wcmd(1, IAU2_OP_DRIVE_DOWN, DA, 2, 0, 64'h91, 110);
        exp_ans(1, 64'h91, 110, SLOTS, 0, "DRIVE_DOWN of every slot");
        quiet();
        drive_reset(DA);
        mw_p = 0;
        cyc(4);
        ctl_desc(1, IAU2_OP_ABORT, DA, 0, 0, 64'h93, 64'h7FFF, 111);   // drive down: nothing to cancel, answers only
        cyc(40);
        ctl_desc(1, IAU2_OP_ABORT, DA, 0, 0, 64'h94, 64'h7FFF, 112);
        cyc(40);
        f0 = nfl_last;
        wcmd(0, IAU2_OP_DRIVE_GIVEUP_ALL, DA, 0, ST_G, 64'h95, 113);
        `WAIT(nfl_last > f0, 2000, "the last slot's record refused")
        cyc(100);
        `CHECK(u_ct.xs_q == u_ct.X_WK && nfl_last > f0 + 10, "B-133 the walk waits on its last slot's op")
        mw_p = 100;
        exp_plain(1, 64'h93, 111, 32'h1, 16'h0, "ABORT answer");
        exp_plain(1, 64'h94, 112, 32'h1, 16'h0, "ABORT answer");
        xp_aans += 2;
        exp_xset(sl, ST_G);
        exp_ans(0, 64'h95, 113, SLOTS, 0, "GIVEUP_ALL of every slot");
        xp_wrec += SLOTS; xp_qrv++;
        quiet();
        `CHECK(n_iu(sl) == 0, "every slot ended")
        no_recs("one record each");
    endtask

    // ---- A-21: a DRIVE_DOWN taken at intake for a drive not attached, the drive attached before the exec: Invalid NS
    // or Format and nothing changes (down_x 0, downs_x = intake's downs_i); a later DRIVE_DOWN and RETRY_ALL reset the
    // drive and resend its IOs ---------------------------------------------------------------------------------------
    task automatic t_a21();
        int sl [$], k, rd0 [SLOTS];
        do_reset(); attach(DA);
        mw_p = 0;                                              // the engine held: an ABORT answer waits for the face
        cyc(4);
        k = 0;
        do begin
            ctl_desc(NC - 1, IAU2_OP_ABORT, DA, 0, 0, 64'hC100 + k, 64'h7FFF, 130 + k);
            k++;
            cyc(60);
        end while (!(u_ct.ans_q && cel.size() == 1) && k < 12);
        `CHECK(k < 12, "test setup: an answer waits for the stalled memory face")
        wcmd(0, IAU2_OP_DRIVE_DOWN, DB, 2, 0, 64'hC1, 140);
        `WAIT(cel.size() == 2, 4000, "the DRIVE_DOWN taken behind the held answer")
        `CHECK(cel[1][IAU2_CE_N_LSB +: IAU2_CE_N_W] == 0, "A-21 a DRIVE_DOWN entry of a drive not attached carries 0")
        attach(DB);
        mw_p = 100;
        for (int i = 0; i < k; i++) exp_plain(NC - 1, 64'hC100 + i, 130 + i, 32'h1, 16'h0, "ABORT answers");
        xp_aans += k;
        exp_ans(0, 64'hC1, 140, 0, IAU2_STATUS_INVALID_NAMESPACE_OR_FORMAT,
                "A-21 not attached when intake took it: Invalid NS though attached at the exec");
        quiet();
        `CHECK(!u_ct.dx_q[DB] && u_ct.dsx_q[DB*IAU2_RQ_GEN_W +: IAU2_RQ_GEN_W] == u_in.downs[DB*IAU2_RQ_GEN_W +: IAU2_RQ_GEN_W],
               "A-21 nothing changed: down_x 0, downs_x = intake's downs_i")
        make_ios(2 * NC, NC, 1, 64'hC_0000, sl);
        wcmd(1, IAU2_OP_DRIVE_DOWN, DB, 2, 0, 64'hC2, 141);
        exp_ans(1, 64'hC2, 141, sl.size(), 0, "DRIVE_DOWN of the attached drive");
        quiet();
        drive_reset(DB);
        wcmd(1, IAU2_OP_DRIVE_RETRY_ALL, DB, 0, 0, 64'hC3, 142);
        exp_ans(1, 64'hC3, 142, sl.size(), 0, "RETRY_ALL after the Invalid NS DRIVE_DOWN");
        xp_qrv++; xp_rqs += sl.size();
        quiet();
        `CHECK(drv_gate[DB*2 +: 2] == IAU2_GATE_RUN, "A-21 the requeue RESET was taken (gen matched): the gate runs")
        db_ready = 1'b1;
        foreach (sl[i]) rd0[sl[i]] = rd_cnt[sl[i]];
        read_drive(DB);
        foreach (sl[i]) `CHECK(rd_cnt[sl[i]] == rd0[sl[i]] + 1, "A-21 every IO is resent once after the reset")
        done_all(sl);
        exp_pset(sl, 16'h0, 32'h0, "the resent IOs complete");
        quiet();
        `CHECK(n_iu(sl) == 0, "every IO ended once")
        no_recs("no extra record");
    endtask

    // ---- two drives down and re-created with equal fresh sets, RETRY_ALL of A, then of B: down_x and reset_set are
    // per drive (B-127, B-128); the requeue path refuses while ctl offers RESET and UP: both held until taken ------
    task automatic t_two_rst();
        int sl [$], sa [$], sb [$], rw0, uw0, rd0 [SLOTS];
        do_reset(); attach(DA); attach(DB);
        make_ios(4 * NC, 2 * NC, 2, 64'hA_0000, sl);
        split(sl, DA, sa); split(sl, DB, sb);
        wcmd(0, IAU2_OP_DRIVE_DOWN, DA, 2, 0, 64'hA1, 120);
        exp_ans(0, 64'hA1, 120, sa.size(), 0, "DRIVE_DOWN of A");
        wcmd(1, IAU2_OP_DRIVE_DOWN, DB, 2, 0, 64'hA2, 121);
        exp_ans(1, 64'hA2, 121, sb.size(), 0, "DRIVE_DOWN of B");
        quiet();
        drive_reset(DA); drive_reset(DB);
        `CHECK(drv_gate[DA*2 +: 2] == IAU2_GATE_FRESH && drv_gate[DB*2 +: 2] == IAU2_GATE_FRESH &&
               drv_fresh[DA*QCW +: QCW] == drv_fresh[DB*QCW +: QCW], "test setup: both drives FRESH with equal sets")
        rw0 = nrst_w; uw0 = nup_w;
        wcmd(0, IAU2_OP_DRIVE_RETRY_ALL, DA, 0, 0, 64'hA3, 122);
        rq_hold(u_ct.X_RST, 6);
        rq_hold(u_ct.X_UP, 6);
        exp_ans(0, 64'hA3, 122, sa.size(), 0, "RETRY_ALL of A");
        `CHECK(nrst_w >= rw0 + 6 && nup_w >= uw0 + 6, "B-128 RESET and UP offered and held while the requeue path refuses")
        xp_qrv++; xp_rqs += sa.size();
        wcmd(1, IAU2_OP_DRIVE_RETRY_ALL, DB, 0, 0, 64'hA4, 123);
        exp_ans(1, 64'hA4, 123, sb.size(), 0, "B-127, B-128 RETRY_ALL of B after A's: B still down_x, its set not reset");
        xp_qrv++; xp_rqs += sb.size();
        quiet();
        db_ready = 1'b1;
        foreach (sl[i]) rd0[sl[i]] = rd_cnt[sl[i]];
        read_drive(DA); read_drive(DB);
        foreach (sl[i]) `CHECK(rd_cnt[sl[i]] == rd0[sl[i]] + 1, "B-129 every IO of both drives is resent once")
        done_all(sl);
        exp_pset(sl, 16'h0, 32'h0, "the resent IOs complete");
        quiet();
        `CHECK(n_iu(sl) == 0, "every IO ended once")
        no_recs("no extra record");
    endtask

    // ---- dead GIVEUP_ALL over NWK IOs on both drives and NC cores (B-130): the walk acts on drive B only, drive A's
    // IOs are untouched and complete afterwards; counts from the program's split by drive and announce state --------
    task automatic t_dead_wide();
        int sl [$], sa [$], sb [$], sw [$], sq [$], m0, nq0, nr0;
        do_reset(); attach(DA); attach(DB);
        make_ios(NWK, NWK / 2, 2, 64'hB_0000, sl);
        split(sl, DA, sa); split(sl, DB, sb);
        foreach (sb[i]) if (unann(sb[i])) sw.push_back(sb[i]); else sq.push_back(sb[i]);
        `CHECK(sw.size() > 0 && sq.size() > 0 && sa.size() > 0, "test setup: B's IOs never announced and at the drive, A's IOs")
        wcmd(0, IAU2_OP_DRIVE_DOWN, DB, 2, 0, 64'hB1, 150);
        exp_ans(0, 64'hB1, 150, sb.size(), 0, "DRIVE_DOWN of B");
        quiet();
        m0 = nmk; nq0 = nqi;
        wcmd(NC - 1, IAU2_OP_DRIVE_GIVEUP_ALL, DB, 1, ST_D, 64'hB2, 151);
        exp_pset(sb, ST_D, 32'h0, "B-130 dead drive: a final plain record per IO of B");
        exp_ans(NC - 1, 64'hB2, 151, sb.size(), 0, "B-130 dead GIVEUP_ALL answer: B's IOs given up");
        xp_wrec += sb.size(); xp_mk += sw.size(); xp_qi += sq.size();
        quiet();
        no_recs("B-130 no record for drive A's IOs");
        `CHECK(nmk == m0 + sw.size() && n_iu(sw) == 0 && n_iu(sq) == sq.size() && n_iu(sa) == sa.size() &&
               nqi == nq0 + sq.size(), "B-130 B's never announced freed, B's at the drive quarantined, A's untouched")
        db_ready = 1'b1;
        read_drive(DA);
        done_all(sa);
        exp_pset(sa, 16'h0, 32'h0, "drive A's IOs run on");
        nr0 = nqrel;
        done_all(sq);
        quiet();
        `CHECK(n_iu(sl) == 0 && nqrel == nr0 + sq.size(), "B-096 B's late completions free its quarantined slots")
        xp_qr += sq.size();
        no_recs("late completions of a dead drive");
    endtask

    task automatic prog_walk();
        if (ND > 1) begin
            t_dd_ra();
            t_dead();
            t_dead_wide();
            t_a21();
            t_two_rst();
            t_ga_reset();
            t_detach();
            t_race();
        end else begin
            t_det_sweep();
            t_last_small();
        end
        t_shutdown();
    endtask
