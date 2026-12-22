// Programs of tb_iau2_ctl (included in ct_world). PROG 0 must, 1 mid, 2 small.
    longint tmo_t [SLOTS];           // cycle of a slot's last TIMEOUT notice taken by recw (SWP S2)
    longint rt_t [SLOTS];            // cycle of a slot's last RETRY exec that refreshed its stamp (CTL S2)
    longint pass_t0 = 0, pass_len = 0, end_t = 0;
    bit     ovr_seen = 1'b0;
    int     npass = 0, nswf = 0, ncf = 0, nawt = 0, swf_slot = -1, nfull = 0, nfull0, nabf = 0, abf_slot = -1, abf_n = -1;
    always @(posedge clk)
        if (rst_n) begin
            if (s2_v && s2_cl == SWP && lo_valid && lo_s2 && lo_ready) tmo_t[s2_slot] = cyc_n;
            // the op from the DUT's queue head (the tb's copy may already be popped in this time step)
            if (s2_v && s2_cl == CTL && ctl_s2_wr && u_ct.e_rt && !s2_st[IAU2_ST_CB_LSB]) rt_t[s2_slot] = cyc_n;
            if (u_ct.sw_fail) begin nswf++; swf_slot = s2_slot; end
            if (!ce_ready) nfull++;
            if (u_ct.c2_q && u_ct.c_fail) ncf++;
            if (u_ct.c2_q && u_ct.c_fail && u_ct.e_ab) begin                 // ABORT ops of core 1 (mid test)
                if (abf_n < 0) abf_n = u_rw.g_core[1].ns_q;
                nabf++; abf_slot = s2_slot;
            end
            if (u_ct.ans_q && !lo_ready && !ph_rd) nawt++;
            if (inc_overrun) ovr_seen = 1'b1;
            if (u_ct.start) begin
                if (ovr_seen) `CHECK(cyc_n - end_t <= 2, "B-118 a pass unfinished at a tick completes first, the next starts at once")
                ovr_seen = 1'b0;
                pass_t0 = cyc_n;
            end
            if (u_ct.sw_end) begin pass_len = cyc_n - pass_t0; npass++; end_t = cyc_n; end
            if (tick_cyc == 0) ovr_seen = 1'b0;
        end

    task automatic done_s(int s, logic [7:0] sc = 8'h0, logic [31:0] cdw0 = 32'h0); complete(s, sc, cdw0); endtask
    // n exception records of core c naming the slots of sl (any order: the sweep goes by slot number)
    task automatic exp_set(int c, int sl[$], logic [7:0] kind, int ncs, int tos, logic [15:0] sts);
        rc_t r;
        int x, left[$];
        left = sl;
        for (int i = 0; i < sl.size(); i++) begin
            get_rec(c, r);
            x = fld(r, RW + IAU2_EXC_SLOT_LSB, IAU2_EXC_SLOT_W);
            `CHECK(x < SLOTS && x inside {left}, $sformatf("an exception for one of the expected slots (got slot %0d)", x))
            foreach (left[k]) if (left[k] == x) begin left.delete(k); break; end
            recs[c].push_front(r);
            exp_exc(c, x, kind, ncs, tos, sts, r);
        end
    endtask
    task automatic no_rec(int c, int n, string m);
        cyc(n);
        `CHECK(recs[c].size() == 0, $sformatf("%s: no record for core %0d (%0d)", m, c, recs[c].size()))
    endtask
    task automatic decide(int c, logic [7:0] op, int s, logic [15:0] sts = 0, logic [63:0] bufa = 0);
        ctl_desc(c, op, amap[s].d, s, sts, bufa);
    endtask
    // advance the tick to t with one-cycle TICK_CYC pulses (no pass starts), then one more tick that starts a pass
    // under TICK_CYC = tc (TICK_CYC changes between events, B-117)
    task automatic pass_at(int t, int tc);
        while (tick != TKW'(t - 1)) begin tick_cyc = 1; cyc(); tick_cyc = 0; cyc(); end
        tick_cyc = 1;
        cyc();
        tick_cyc = tc;
    endtask
    // B-121: a pass under full FIN load (a FIN request in every arbitration cycle) at TICK_CYC_MIN; SWP gets exactly
    // one grant per SWEEP_K arbitration cycles, the pass ends before the next tick, the due slots time out
    task automatic t_load(int c, int d, int n);
        int s [$], si, np0, nt0, ng0, nv0;
        logic [XW-1:0] cmd;
        longint t_tk;
        tick_cyc = 0;
        for (int i = 0; i < n; i++) begin submit(c, d, 64'hF000 + i, si); s.push_back(si); fetch_s(si, cmd); end
        quiet();
        np0 = npass; nt0 = nto; nv0 = novr;
        pass_at(TKW'(tick + 2), TMIN);
        ld_q = 1'b1;
        ng0 = swp_g.size();
        `WAIT(npass > np0, 4 * TMIN, "B-121 the loaded pass ends")
        t_tk = tke.size() ? tke[tke.size() - 1] : 0;
        ld_q = 1'b0;
        tick_cyc = 0;
        $display("t_load SLOTS=%0d: pass %0d cycles (bound 2 x %0d x %0d = %0d), TICK_CYC_MIN %0d", SLOTS, pass_len,
                 SWK, SLOTS, 2 * SWK * SLOTS, TMIN);
        `CHECK(pass_len <= 2 * SWK * SLOTS + 2 * SWK && pass_len >= 2 * SWK * (SLOTS - 1),
               "B-121 a pass under full FIN load takes 2 x SWEEP_K x SLOTS cycles (one reserved grant per SWEEP_K)")
        `CHECK(pass_len < TMIN && novr == nv0 && t_tk <= pass_t0, "B-121 the loaded pass ends within TICK_CYC: no tick and no overrun during it")
        for (int i = ng0 + 1; i < swp_g.size(); i++)
            if (swp_g[i] <= pass_t0 + pass_len)
                `CHECK(swp_g[i] - swp_g[i-1] == 2 * SWK, $sformatf("5.4 reserved share: SWP grants %0d cycles apart (want %0d)",
                                                                  swp_g[i] - swp_g[i-1], 2 * SWK))
        `CHECK(swp_g.size() - ng0 >= SLOTS, "every slot of the pass had its SWP op")
        exp_set(c, s, IAU2_X_TIMEOUT, 1, 1, 16'h0);
        `CHECK(nto - nt0 == n, "B-119 timeouts counter: one per TIMEOUT notice")
        quiet();
    endtask

    // ---- must: control paths at must sizes ---------------------------------------------------------------------
    task automatic prog_must();
        int sa, sb, sx, s3 [$], sk, sl, n0, q0, c0;
        logic [XW-1:0] cmd0, cmd1;
        rc_t r;
        attach(0); attach(1); attach(2);
        // B-123, D-038: RETRY of an error-parked slot resends: the drive reads the same command again
        submit(0, 0, 64'hA001, sa);
        fetch_s(sa, cmd0);
        done_s(sa, SC_DTE, 32'h55);
        exp_exc(0, sa, IAU2_X_ERROR, 1, 0, cqst(SC_DTE), r);
        n0 = napp_slot[sa];
        decide(0, IAU2_OP_RETRY, sa);
        fetch_s(sa, cmd1);
        `CHECK(napp_slot[sa] == n0 + 1 && cmd1 == cmd0, "B-123 RETRY of an error-parked slot: the drive reads the same command again")
        quiet();
        `CHECK(iu[sa] && recs[0].size() == 0, "the resent IO is still in flight")
        done_s(sa, 8'h0, 32'h66);
        exp_plain(0, amap[sa].arg, amap[sa].cbi, 32'h66, 16'h0, "the resent IO completes");
        `WAIT(!iu[sa], 200, "the resent IO is freed")
        // B-124: GIVEUP of an error slot: the final record with the descriptor's status and cdw0, then free
        submit(0, 0, 64'hA002, sb);
        fetch_s(sb, cmd0);
        done_s(sb, SC_DTE);
        exp_exc(0, sb, IAU2_X_ERROR, 1, 0, cqst(SC_DTE), r);
        decide(0, IAU2_OP_GIVEUP, sb, cqst(SC_DTE), 64'hFFFF_0000_0000_0077);
        exp_plain(0, amap[sb].arg, amap[sb].cbi, 32'h77, cqst(SC_DTE), "B-124 GIVEUP final record");
        `WAIT(!iu[sb], 200, "B-124 GIVEUP of an error slot frees it")
        // a stale decision is counted (intake: the notice was decided, the slot is not in use)
        n0 = nstale;
        decide(0, IAU2_OP_GIVEUP, sb, cqst(SC_DTE));
        decide(0, IAU2_OP_RETRY, sb);
        quiet();
        `CHECK(nstale == n0 + 2 && recs[0].size() == 0, "B-037 stale decisions are counted, nothing else happens")

        // B-125: ABORT before announce (cancelled: ABORTED exceptions, answer cdw0 bit 0 = 0), after announce (bit 0 = 1),
        // and of a drive not attached (Invalid NS or Format)
        db_ready = 1'b0;
        for (int i = 0; i < 3; i++) begin submit(1, 1, 64'hB000, sx); s3.push_back(sx); end
        submit(1, 1, 64'hB001, sk);
        submit(2, 1, 64'hB000, sl);
        ctl_desc(1, IAU2_OP_ABORT, 1, 0, 0, 64'hAB00_0001, 64'hB000, 9);
        exp_set(1, s3, IAU2_X_ABORTED, 0, 0, IAU2_STATUS_ABORTED_BY_REQUEST);   // B-125 one per cancelled IO
        exp_plain(1, 64'hAB00_0001, 9, 32'h0, 16'h0, "B-125 ABORT answer: an IO was cancelled (bit 0 = 0)");
        `WAIT(!iu[s3[0]] && !iu[s3[1]] && !iu[s3[2]], 200, "B-125 the cancelled IOs are freed")
        `CHECK(iu[sk] && iu[sl] && recs[2].size() == 0, "ABORT cancels only this core's IOs with the argument")
        db_ready = 1'b1;
        fetch_s(sk, cmd0);
        fetch_s(sl, cmd0);
        ctl_desc(1, IAU2_OP_ABORT, 1, 0, 0, 64'hAB00_0002, 64'hB001, 10);
        exp_plain(1, 64'hAB00_0002, 10, 32'h1, 16'h0, "B-125 ABORT after announce: nothing cancelled (bit 0 = 1)");
        ctl_desc(1, IAU2_OP_ABORT, 5, 0, 0, 64'hAB00_0003, 64'hB001, 11);
        exp_plain(1, 64'hAB00_0003, 11, 32'h1, IAU2_STATUS_INVALID_NAMESPACE_OR_FORMAT, "B-125 ABORT of a drive not attached");
        done_s(sk); exp_plain(1, amap[sk].arg, amap[sk].cbi, 32'h0, 16'h0, "an announced IO runs on");
        done_s(sl); exp_plain(2, amap[sl].arg, amap[sl].cbi, 32'h0, 16'h0, "another core's IO runs on");
        quiet();

        // a stale decision at exec: RETRY taken at intake while ctl runs a long ABORT; the resent command fails again
        // before the exec, so the exec finds noticed != ep and changes nothing (B-123); the new notice is then decided
        submit(0, 0, 64'hA003, sa);
        fetch_s(sa, cmd0);
        done_s(sa, SC_DTE);
        exp_exc(0, sa, IAU2_X_ERROR, 1, 0, cqst(SC_DTE), r);
        db_ready = 1'b0;
        for (int i = 0; i < 40; i++) submit(1, 1, 64'hC000, sx);
        c0 = nceq;
        ctl_desc(1, IAU2_OP_ABORT, 1, 0, 0, 64'hAB00_0004, 64'hC000, 12);
        `WAIT(nceq == c0 + 1, 4000, "the ABORT entry")
        n0 = nxstale;
        decide(0, IAU2_OP_RETRY, sa);
        `WAIT(nceq == c0 + 2, 400, "the RETRY entry behind the ABORT")
        db_ready = 1'b1;
        fetch_s(sa, cmd1);
        `CHECK(cmd1 == cmd0, "the RETRY resent the command")
        done_s(sa, SC_DTE);
        exp_exc(0, sa, IAU2_X_ERROR, 2, 0, cqst(SC_DTE), r);
        `CHECK(cel.size() == 2, "the second notice came before the RETRY's exec (the ABORT still runs)")
        quiet();
        `CHECK(nxstale == n0 + 1 && iu[sa], "B-123 a decision exec with noticed != ep changes nothing")
        for (int i = 0; i < 40; i++) begin get_rec(1, r); `CHECK(fld(r, RW + IAU2_EXC_KIND_LSB, IAU2_EXC_KIND_W) == IAU2_X_ABORTED, "ABORTED") end
        exp_plain(1, 64'hAB00_0004, 12, 32'h0, 16'h0, "the long ABORT's answer");
        decide(0, IAU2_OP_GIVEUP, sa, cqst(SC_DTE), 64'h88);
        exp_plain(0, amap[sa].arg, amap[sa].cbi, 32'h88, cqst(SC_DTE), "the second notice decided");
        `WAIT(!iu[sa], 200, "freed")
        quiet();

        // B-121 at must sizes: the loaded pass at TICK_CYC_MIN
        t_load(3, 2, 20);
    endtask

    // ---- mid: the watchdog (64 slots) ----------------------------------------------------------------------------
    localparam int T = 400;
    task automatic prog_mid();
        int s [$], al [$], si, a, b, c, d, x, n0, q0, nq0, nl0, nr0, e0, p, u, v, qq [9];
        logic [XW-1:0] cmd;
        rc_t r;
        longint dt0, ta;
        attach(0); attach(1);
        // B-120: an IO times out 1 to 3 ticks after admission, never earlier (admissions spread over two ticks)
        tick_cyc = T;
        for (int i = 0; i < 6; i++) begin
            cyc(130 + 7 * i);
            submit(0, 0, 64'hD000 + i, si);
            s.push_back(si);
            fetch_s(si, cmd);
        end
        foreach (s[i]) begin
            exp_exc(0, s[i], IAU2_X_TIMEOUT, 1, 1, 16'h0, r);
            dt0 = tmo_t[s[i]] - amap[s[i]].t;
            `CHECK(dt0 > T && dt0 <= 3 * T, $sformatf("B-120 timeout %0d cycles after admission (tick %0d): 1 to 3 ticks", dt0, T))
        end
        `CHECK(nto == 6 && novr == 0, "B-119 timeouts counted; no overrun at TICK_CYC above the pass time")
        a = s[0]; b = s[1]; c = s[2]; d = s[3];
        // D-038: RETRY of a timed-out slot restarts its timer and does not resend
        n0 = napp_slot[a]; q0 = sq_tail[fq_of[a]];
        decide(0, IAU2_OP_RETRY, a);
        exp_exc(0, a, IAU2_X_TIMEOUT, 2, 2, 16'h0, r);
        dt0 = tmo_t[a] - rt_t[a];
        `CHECK(rt_t[a] > amap[a].t && dt0 > T && dt0 <= 3 * T, "D-038 RETRY of a timed-out slot restarts its timer (1 to 3 ticks)")
        `CHECK(napp_slot[a] == n0 && sq_tail[fq_of[a]] == q0, "D-038 RETRY of a timed-out slot does not resend")
        // notices and timeouts fields (D-042): TIMEOUT 1 / 1, RETRY, TIMEOUT 2 / 2 (above), RETRY, late error: ERROR 3 / 2
        decide(0, IAU2_OP_RETRY, a);
        `WAIT(rt_t[a] > tmo_t[a], 2000, "the second RETRY exec")
        done_s(a, SC_DTE);
        exp_exc(0, a, IAU2_X_ERROR, 3, 2, cqst(SC_DTE), r);
        decide(0, IAU2_OP_GIVEUP, a, cqst(SC_DTE), 64'h9);
        exp_plain(0, amap[a].arg, amap[a].cbi, 32'h9, cqst(SC_DTE), "D-042 the IO given up after 3 notices");
        `WAIT(!iu[a], 200, "freed")
        // GIVEUP of a timed-out slot: final record at once, quarantined; its late completion frees it, no record
        n0 = nqi; nq0 = nqrel; nl0 = nlate;
        decide(0, IAU2_OP_GIVEUP, b, IAU2_STATUS_ABORTED_BY_REQUEST, 64'h1234);
        exp_plain(0, amap[b].arg, amap[b].cbi, 32'h1234, IAU2_STATUS_ABORTED_BY_REQUEST, "B-124 GIVEUP of a timed-out slot");
        quiet();
        `CHECK(iu[b] && nqi == n0 + 1, "B-124, B-136 a timed-out slot given up is quarantined, not freed")
        done_s(b);
        `WAIT(!iu[b], 400, "B-136 its late completion frees it")
        no_rec(0, 40, "a quarantined slot's late completion");
        `CHECK(nqrel == nq0 + 1 && nlate == nl0 + 1, "quarantine released and late counted")
        // a late completion before the decision is the final record; the decision then only frees (CB without OUT)
        done_s(c, SC_DTE);
        exp_plain(0, amap[c].arg, amap[c].cbi, 32'h0, cqst(SC_DTE), "D-038 a late completion before the decision");
        `CHECK(iu[c], "held for the decision")
        decide(0, IAU2_OP_GIVEUP, c, IAU2_STATUS_ABORTED_BY_REQUEST);
        `WAIT(!iu[c], 400, "B-124 GIVEUP of a called-back slot frees it")
        no_rec(0, 40, "the decision of a called-back slot");
        decide(0, IAU2_OP_RETRY, d, 0);          // RETRY of a timed-out slot whose late completion then succeeds
        `WAIT(rt_t[d] > amap[d].t, 2000, "the RETRY exec")
        done_s(d);
        exp_plain(0, amap[d].arg, amap[d].cbi, 32'h0, 16'h0, "the retried IO completes");
        `WAIT(!iu[d], 200, "freed")
        // B-123, D-038: a late completion before a RETRY decision is the final record; the RETRY then only frees the
        // slot (CB without OUT), with no resend and no record
        n0 = napp_slot[s[4]];
        done_s(s[4]);
        exp_plain(0, amap[s[4]].arg, amap[s[4]].cbi, 32'h0, 16'h0, "D-038 a late completion before the RETRY decision");
        `CHECK(iu[s[4]], "held for the decision")
        decide(0, IAU2_OP_RETRY, s[4]);
        `WAIT(!iu[s[4]], 400, "B-123 RETRY of a called-back slot frees it")
        no_rec(0, 40, "the RETRY of a called-back slot");
        `CHECK(napp_slot[s[4]] == n0, "B-123 RETRY of a called-back slot does not resend")
        // the last one: given up (quarantined), its late completion frees it
        decide(0, IAU2_OP_GIVEUP, s[5], IAU2_STATUS_ABORTED_BY_REQUEST);
        exp_plain(0, amap[s[5]].arg, amap[s[5]].cbi, 32'h0, IAU2_STATUS_ABORTED_BY_REQUEST, "given up");
        done_s(s[5]);
        `WAIT(!iu[s[5]], 400, "freed by the late completion")
        // ABORT of a timed-out IO never announced: ABORTED, then held (NOTICE -> CB, OUT cleared); the decision frees
        db_ready = 1'b0;
        submit(1, 1, 64'hE000, x);
        exp_exc(1, x, IAU2_X_TIMEOUT, 1, 1, 16'h0, r);
        ctl_desc(1, IAU2_OP_ABORT, 1, 0, 0, 64'hAB, 64'hE000, 13);
        exp_exc(1, x, IAU2_X_ABORTED, 0, 0, IAU2_STATUS_ABORTED_BY_REQUEST, r);
        exp_plain(1, 64'hAB, 13, 32'h0, 16'h0, "ABORT answer");
        quiet();
        `CHECK(iu[x], "B-125 an aborted slot with a notice is held for its decision")
        decide(1, IAU2_OP_GIVEUP, x, IAU2_STATUS_ABORTED_BY_REQUEST);
        `WAIT(!iu[x], 400, "the decision frees it")
        no_rec(1, 40, "the decision after ABORT");
        db_ready = 1'b1;
        quiet();

        // B-119: a notice that does not fit its core's line (memory face stalled: one line in write A, three records
        // staged) keeps the sweep on that slot; the lo reservation gives it the next line once lines go out
        tick_cyc = 0;
        submit(1, 1, 64'h7000, p);
        fetch_s(p, cmd);
        tick_cyc = 1; cyc(); tick_cyc = 0; cyc();           // the other IOs one tick younger: not due with p
        for (int i = 0; i < 9; i++) begin submit(1, 1, 64'h7100 + i, qq[i]); fetch_s(qq[i], cmd); end
        mw_p = 0;
        cyc(4);
        for (int i = 0; i < 4; i++) done_s(qq[i]);
        cyc(20);
        n0 = nswf;
        pass_at(TKW'(amap[p].stamp + 2), 10 * T);          // no further tick in this phase
        `WAIT(nswf >= n0 + 4, 3000, "B-119 a notice that does not fit is retried")
        `CHECK(recs[1].size() == 0 && u_ct.sw_ptr_q == p && swf_slot == p,
               "B-119 the sweep stays on the slot whose notice does not fit")
        mw_p = 100;
        for (int i = 0; i < 4; i++) exp_plain(1, amap[qq[i]].arg, amap[qq[i]].cbi, 32'h0, 16'h0, "completions staged first");
        exp_exc(1, p, IAU2_X_TIMEOUT, 1, 1, 16'h0, r);
        tick_cyc = 0;
        quiet();
        // a CTL record that does not fit (line full): the op is retried until it fits (B-124, nothing written meanwhile)
        mw_p = 0;
        cyc(4);
        for (int i = 4; i < 9; i++) done_s(qq[i]);
        cyc(20);
        n0 = ncf; nq0 = nqi;
        decide(1, IAU2_OP_GIVEUP, p, IAU2_STATUS_ABORTED_BY_REQUEST, 64'h3);
        `WAIT(ncf >= n0 + 3, 3000, "B-124 a GIVEUP record that does not fit retries its op")
        `CHECK(nqi == nq0 && recs[1].size() == 0, "nothing written while the record does not fit")
        mw_p = 100;
        for (int i = 4; i < 9; i++) exp_plain(1, amap[qq[i]].arg, amap[qq[i]].cbi, 32'h0, 16'h0, "completions staged first");
        exp_plain(1, amap[p].arg, amap[p].cbi, 32'h3, IAU2_STATUS_ABORTED_BY_REQUEST, "B-124 the GIVEUP record once it fits");
        quiet();
        `CHECK(nqi == nq0 + 1 && iu[p], "B-124 then quarantined")
        done_s(p);
        `WAIT(!iu[p], 400, "its late completion frees it")
        // B-125: ABORTED exceptions that do not fit (face stalled: one line in write A, then core 1's staging line at 3
        // positions: an answer and one exception): the ABORT op is retried with nothing written, its slot is not freed
        // early, no record is lost
        db_ready = 1'b0;
        al.delete();
        for (int i = 0; i < 3; i++) begin submit(1, 1, 64'h7500, x); al.push_back(x); end
        mw_p = 0;
        cyc(4);
        n0 = nabf; abf_n = -1;
        ctl_desc(1, IAU2_OP_ABORT, 1, 0, 0, 64'hAB8A, 64'h7FFF, 34);     // nothing to cancel: one answer first
        ctl_desc(1, IAU2_OP_ABORT, 1, 0, 0, 64'hAB9, 64'h7500, 33);
        `WAIT(nabf >= n0 + 3, 3000, "B-125 an ABORTED exception that does not fit retries its op")
        `CHECK(iu[abf_slot] && abf_n == XW / RW - 1,
               "B-125 an ABORTED exception refused at a line of 3 positions: its slot is not ended")
        $display("ct_world SLOTS=%0d: ABORT retried %0d times, core 1 line at %0d positions at the first refusal", SLOTS,
                 nabf - n0, abf_n);
        mw_p = 100;
        exp_plain(1, 64'hAB8A, 34, 32'h1, 16'h0, "the answer of the ABORT that cancelled nothing");
        exp_set(1, al, IAU2_X_ABORTED, 0, 0, IAU2_STATUS_ABORTED_BY_REQUEST);
        exp_plain(1, 64'hAB9, 33, 32'h0, 16'h0, "B-125 the ABORT answer after records that did not fit");
        `WAIT(!iu[al[0]] && !iu[al[1]] && !iu[al[2]], 400, "B-125 the cancelled IOs are freed after their records")
        db_ready = 1'b1;
        quiet();
        // B-137: answers that do not fit wait (held offer); six ABORT answers with the face stalled, in order after;
        // meanwhile an S2 record of another core (a TIMEOUT notice that fits) takes the port and the held answer stays
        submit(0, 0, 64'h7300, v);
        fetch_s(v, cmd);
        n0 = nawt;
        mw_p = 0;
        cyc(4);
        nfull0 = nfull;
        for (int i = 0; i < 10; i++) ctl_desc(1, IAU2_OP_ABORT, 1, 0, 0, 64'hAA00 + i, 64'h7FFF, 20 + i);
        `WAIT(nawt >= n0 + 20 && nfull > nfull0, 3000, "B-137 an answer that does not fit waits; the control queue fills")
        n0 = nto;
        pass_at(TKW'(amap[v].stamp + 2), 10 * T);
        `WAIT(nto == n0 + 1, 2000, "B-137 a TIMEOUT notice of another core while the answer waits")
        `CHECK(u_ct.ans_q, "the answer is still held")
        tick_cyc = 0;
        mw_p = 100;
        for (int i = 0; i < 10; i++) exp_plain(1, 64'hAA00 + i, 20 + i, 32'h1, 16'h0, "B-122, B-134 answers in entry order, none lost at a full queue");
        exp_exc(0, v, IAU2_X_TIMEOUT, 1, 1, 16'h0, r);
        decide(0, IAU2_OP_GIVEUP, v, IAU2_STATUS_ABORTED_BY_REQUEST);
        exp_plain(0, amap[v].arg, amap[v].cbi, 32'h0, IAU2_STATUS_ABORTED_BY_REQUEST, "given up");
        done_s(v);
        `WAIT(!iu[v], 400, "freed by its late completion")
        quiet();
        // B-125, B-136: ABORT of a quarantined IO never announced (timed out, given up) frees it without a record
        db_ready = 1'b0;
        tick_cyc = T;
        submit(1, 1, 64'h7200, u);
        exp_exc(1, u, IAU2_X_TIMEOUT, 1, 1, 16'h0, r);
        decide(1, IAU2_OP_GIVEUP, u, IAU2_STATUS_ABORTED_BY_REQUEST, 64'h4);
        exp_plain(1, amap[u].arg, amap[u].cbi, 32'h4, IAU2_STATUS_ABORTED_BY_REQUEST, "given up");
        quiet();
        nq0 = nqrel;
        `CHECK(iu[u], "quarantined")
        ctl_desc(1, IAU2_OP_ABORT, 1, 0, 0, 64'hAB8, 64'h7200, 30);
        exp_plain(1, 64'hAB8, 30, 32'h0, 16'h0, "B-125 the ABORT answer (one cancelled)");
        `WAIT(!iu[u], 400, "B-136 the never-announced quarantined slot leaves by the ABORT")
        `CHECK(nqrel == nq0 + 1 && recs[1].size() == 0, "B-125 no ABORTED record for a called-back slot; quarantine released")
        db_ready = 1'b1;
        quiet();

        // B-117: TICK_CYC changes between two ticks: raised (the next tick at the new period from the last tick),
        // lowered below the cycles already counted (a tick at once), 0 (no tick, no sweep), on again
        `WAIT(tke.size() > 0 && cyc_n == tke[tke.size() - 1] + 100, 2 * T, "100 cycles after a tick")
        e0 = tke.size();
        tick_cyc = 1000;
        `WAIT(tke.size() > e0, 2000, "a tick at the new period")
        `CHECK(tke[e0] - tke[e0 - 1] == 1000, $sformatf("B-117 TICK_CYC raised: next tick %0d cycles after the last", tke[e0] - tke[e0 - 1]))
        `WAIT(cyc_n == tke[e0] + 300, 400, "300 cycles after it")
        tick_cyc = 50;
        cyc(2);
        `CHECK(tke.size() == e0 + 2 && tke[e0 + 1] - tke[e0] == 301, "B-117 TICK_CYC lowered below the count: a tick at once")
        tick_cyc = 0;
        cyc(4);
        e0 = tke.size();
        n0 = swp_g.size();
        cyc(2000);
        `CHECK(tke.size() == e0 && swp_g.size() <= n0 + 1, "B-117 TICK_CYC 0: no tick, no sweep")
        ta = cyc_n;
        tick_cyc = T;
        `WAIT(tke.size() > e0, 2 * T, "a tick after TICK_CYC is on again")
        `CHECK(tke[e0] - ta == T, $sformatf("B-117 the first tick %0d cycles after TICK_CYC = %0d", tke[e0] - ta, T))
        // B-118: a TICK_CYC below the pass time: every tick during a pass counts an overrun; passes still complete
        n0 = npass;
        tick_cyc = 100;
        `WAIT(npass >= n0 + 3, 20 * T, "passes at TICK_CYC 100")
        `CHECK(novr >= 2, $sformatf("B-118 sweep_overrun counted (%0d)", novr))
        tick_cyc = 0;
        quiet();
        t_load(0, 0, 4);
    endtask

    // ---- small: count saturation, an orphan, the loaded pass ----------------------------------------------------
    // the small build's ST memory is a plain array (SLOTS below 256): a slot's state byte can be set directly, to give
    // ctl a state only Task 15's dead-drive DRIVE_GIVEUP_ALL makes (NOTICE, OUT and CB)
    bit poke_req = 1'b0;
    int poke_s;
    if (SLOTS < 256) begin : g_poke
        always @(negedge clk)
            if (poke_req) begin u_st.u_st.g_generic.mem[poke_s][IAU2_ST_CB_LSB] = 1'b1; poke_req = 1'b0; end
    end
    int nfill = 0, fill[$];
    task automatic prog_small();
        int s, nq0, nqr0;
        logic [XW-1:0] cmd;
        rc_t r;
        attach(0);
        // D-042: notices and timeouts saturate at NMAX (255) over NMAX + 5 timeouts (RETRY restarts the timer each time)
        tick_cyc = 30;
        submit(0, 0, 64'h51, s);
        fetch_s(s, cmd);
        for (int i = 1; i <= NMAX + 5; i++) begin
            exp_exc(0, s, IAU2_X_TIMEOUT, (i > NMAX) ? NMAX : i, (i > NMAX) ? NMAX : i, 16'h0, r);
            decide(0, IAU2_OP_RETRY, s);
        end
        `WAIT(rt_t[s] > tmo_t[s], 400, "the last RETRY exec")
        done_s(s);
        exp_plain(0, amap[s].arg, amap[s].cbi, 32'h0, 16'h0, "the IO completes after NMAX + 5 timeouts");
        `WAIT(!iu[s], 200, "freed")
        // det paths (an orphan's timeout, records of a det core): t_det_sweep and t_detach (ct_walk.svh) with a real
        // DETACH; ctl's own decisions never meet det = 1 (a DETACH runs alone in the control engine)
        // B-123, B-124: a slot with NOTICE, OUT and CB (a dead drive gave it up and may still hold it; state injected):
        // its RETRY or GIVEUP quarantines it (no record, quarantined++); its late completion frees it
        for (int k = 0; k < 2; k++) begin
            submit(0, 0, 64'h56 + k, s);
            fetch_s(s, cmd);
            exp_exc(0, s, IAU2_X_TIMEOUT, 1, 1, 16'h0, r);
            poke_s = s; poke_req = 1'b1;
            `WAIT(!poke_req, 10, "the state byte set")
            nq0 = nqi; nqr0 = nqrel;
            decide(0, k ? IAU2_OP_GIVEUP : IAU2_OP_RETRY, s, IAU2_STATUS_ABORTED_BY_REQUEST);
            `WAIT(nqi == nq0 + 1, 400, "B-123, B-124 CB and OUT: quarantined")
            no_rec(0, 60, "the decision for a slot a dead drive gave up");
            `CHECK(iu[s], "held while the drive may answer")
            done_s(s);
            `WAIT(!iu[s], 400, "its late completion frees it")
            `CHECK(nqrel == nqr0 + 1, "quarantine released")
        end
        tick_cyc = 0;
        quiet();
        // B-123: a decision taken at intake whose exec finds the slot freed (round 0) or freed and reused by a new IO of
        // the same core (round 1: noticed carried, so noticed = ep, but no NOTICE): the exec changes nothing. The exec
        // waits behind six ABORT answers held by a stalled memory face
        for (int k = 0; k < 2; k++) begin
            int tmp, n0x, c0;
            logic [63:0] oarg;
            logic [7:0] ocbi;
            submit(0, 0, 64'h60 + k, s);
            oarg = amap[s].arg; ocbi = amap[s].cbi;
            fetch_s(s, cmd);
            done_s(s, SC_DTE);
            exp_exc(0, s, IAU2_X_ERROR, 1, 0, cqst(SC_DTE), r);
            mw_p = 0;
            cyc(4);
            c0 = nceq;
            for (int i = 0; i < 6; i++) ctl_desc(1, IAU2_OP_ABORT, 0, 0, 0, 64'hAC00 + i, 64'h7FFF, 40 + i);
            n0x = nawt;
            `WAIT(nceq == c0 + 6 && nawt >= n0x + 10, 3000, "an answer held (it does not fit)")
            n0x = nxstale;
            decide(0, IAU2_OP_RETRY, s);
            fetch_s(s, cmd);                                 // resent at intake, read by the drive
            done_s(s);                                       // and completed: final record, freed before the exec
            `WAIT(!iu[s], 400, "the resent IO completes before the RETRY's exec")
            if (k) begin                                     // the slot reused by the same core before the exec
                cyc(8);                                      // the freed slot reaches the free-list prefetch (B-053)
                for (int f = 0; f < SLOTS && u_sl.slot_next != s; f++) begin
                    submit(1, 0, 64'h70 + nfill, tmp); fill.push_back(tmp); nfill++;
                    cyc(8);
                end
                submit(0, 0, 64'h68, tmp);
                `CHECK(tmp == s && iu[s], "the slot is in use again (a new IO) when the stale RETRY executes")
            end
            `CHECK(cel.size() >= 2 && u_ct.ans_q, "the RETRY waits behind the held answer")
            mw_p = 100;
            for (int i = 0; i < 6; i++) exp_plain(1, 64'hAC00 + i, 40 + i, 32'h1, 16'h0, "answers");
            exp_plain(0, oarg, ocbi, 32'h0, 16'h0, "the resent IO's final record");
            quiet();
            `CHECK(nxstale == n0x + 1 && (k == 0 || iu[s]), "B-123 a decision exec on a freed or reused slot changes nothing")
            if (k) begin
                foreach (fill[i]) begin fetch_s(fill[i], cmd); done_s(fill[i]); end
                fetch_s(s, cmd); done_s(s);
                `WAIT(!iu[s], 400, "freed")
                quiet();
                cyc(20);                                     // their records reach the face
                for (int c = 0; c < CORES; c++) recs[c].delete();
            end
        end
        quiet();
        t_load(0, 0, 2);
    endtask

    // class counts of the reference checker against the program (a short run or a checker that stopped matching fails)
    // expected counts per world, from the programs (directed ops: exact; sweep-driven RETRY and TIMEOUT: a minimum)
    //                          PROG:     must mid small
    localparam int EXP_RT [3] = '{2, 4, 263};       // minimum (small: one RETRY per TIMEOUT of the sweep load test)
    localparam int EXP_GU [3] = '{2, 8, 1};
    localparam int EXP_AB [3] = '{43, 5, 0};        // ABORT ops: one per CANCEL entry
    localparam int EXP_ANS[3] = '{4, 14, 12};       // ABORT answers: one per ABORT entry
    localparam int EXP_TO [3] = '{20, 15, 264};     // minimum
    localparam int EXP_ABX[3] = '{43, 4, 0};        // ABORTED exceptions
    localparam int EXP_QI [3] = '{0, 5, 2};
    localparam int EXP_QR [3] = '{0, 5, 2};
    localparam int EXP_XS [3] = '{1, 0, 2};
    task automatic ctl_check_counts();
        `CHECK(nswp > 0 && checks > 0, "the program ran")
        `CHECK(npass >= 1, "B-118 a sweep pass completed (cover c_pass of iau2_ctl_sva)")
        `CHECK(nop_rt >= EXP_RT[PROG] + xp_rt && nop_gu == EXP_GU[PROG] + xp_gu && nop_ab == EXP_AB[PROG] + xp_ab,
               $sformatf("CTL ops executed: RETRY %0d GIVEUP %0d ABORT %0d", nop_rt, nop_gu, nop_ab))
        `CHECK(nans == EXP_ANS[PROG] + xp_wans + xp_aans && nwans == xp_wans, $sformatf("answers %0d, of drive commands %0d", nans, nwans))
        `CHECK(nto >= EXP_TO[PROG] && nsw_tmo >= nto, $sformatf("TIMEOUT records %0d", nto))
        `CHECK(nabx == EXP_ABX[PROG] + xp_ab, $sformatf("ABORTED exceptions %0d", nabx))
        `CHECK(nqi == EXP_QI[PROG] + xp_qi && nqrel == EXP_QR[PROG] + xp_qr, $sformatf("quarantines %0d releases %0d", nqi, nqrel))
        `CHECK(nwrec == xp_wrec && nqr == xp_qrv && nrq[IAU2_RQK_RESET] == xp_qrv && nrq[IAU2_RQK_UP] == xp_qrv &&
               nrq[IAU2_RQK_SLOT] == xp_rqs && nmk == xp_mk && nddt == xp_dd,
               $sformatf("walk records %0d, qr %0d, requeue RESET %0d SLOT %0d UP %0d, mark ops %0d, det_done %0d",
                         nwrec, nqr, nrq[IAU2_RQK_RESET], nrq[IAU2_RQK_SLOT], nrq[IAU2_RQK_UP], nmk, nddt))
        `CHECK(PROG != 0 || (nkill > 0 && nwko >= 5 * SLOTS), $sformatf("B-155 squashed walk ops %0d, walk ops %0d", nkill, nwko))
        `CHECK(nxstale == EXP_XS[PROG], $sformatf("stale at exec %0d", nxstale))
    endtask

    `include "ct_walk.svh"
    initial begin
        do_reset();
        case (PROG)
            0: prog_must();
            1: prog_mid();
            default: prog_small();
        endcase
        prog_walk();
        ctl_check_counts();
        $display("ct_world SLOTS=%0d: checks %0d, SWP ops %0d, timeouts %0d, exec-stale %0d, overruns %0d", SLOTS, checks,
                 nswp, nto, nxstale, novr);
        done = 1'b1;
    end
