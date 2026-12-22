// Program of rw_world (tb_iau2_recw.sv): directed tests (PROG 0 must, 1 small), then the random phase. Expected
// cycles and contents come from spec 3d (send rule, record ring), D-038, D-042, design.md B-104..B-116, B-157 and
// section 6 (staging to write A 1 cycle when due, write B the next); the monitor checks every line.
    task automatic reset_all();
        rst_n = 1'b0;
        core_act = '1; det = '0; fetched = '0; mw_ready = 1'b1; set_hold(0);
        for (int c = 0; c < CORES; c++) begin
            base[c] = mk_base(c, 0); gen[c] = 0; st_c[c] = 1; il[c] = 0; ih[c] = 0;
            r_reset(c); last_a[c] = -1; last_pk[c] = -1; last_st[c] = -1; fw_t[c] = 0; la_line[c] = '0; ln_last[c] = '0;
        end
        if (PROG == 0) begin core_act[9] = 1'b0; st_c[9] = 0; end   // core 9 registers in t_probe
        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);
    endtask
    task automatic idle(int n); repeat (n) @(negedge clk); endtask
    function automatic logic [RW-1:0] pos(logic [XW-1:0] l, int j); return l[j*RW +: RW]; endfunction

    // B-108 quiet core, design.md 6 budget; a close follower held HOLD_CYC
    task automatic t_quiet(int c);
        bit ok; longint t0, t1;
        set_hold(40); idle(50);
        fn_put(c, mk_plain(), 0, ok, t0);
        `CHECK(ok, "B-105 an S2 record that fits is taken in its cycle")
        wait_sent(c, t0);
        `CHECK(last_pk[c] == t0 + 1 && last_a[c] == t0 + 2,
               "B-108, section 6 (A-18): a quiet core's record goes at once (send the next cycle, write A to the skid after it)")
        fn_put(c, mk_plain(), 0, ok, t1);
        `CHECK(ok && t1 - t0 < 40, "follower taken")
        wait_sent(c, t1);
        `CHECK(last_pk[c] == t1 + 40, "B-108 a close follower is held HOLD_CYC after the line's first record")
    endtask
    // B-108 HOLD_CYC lowered from 5 to 1 between a quiet record and the core's next one 2 cycles later (first record
    // of an empty line, the previous record within the old hold): due at once, the pick is the cycle after staging.
    // (Kills M29: hold_cyc <= H1 timed like 2.)
    task automatic t_hold1(int c);
        bit ok; longint t0, t1;
        set_hold(5); idle(20);
        fn_put(c, mk_plain(), 0, ok, t0);
        set_hold(1);
        fn_put(c, mk_plain(), 0, ok, t1);
        `CHECK(ok && t1 == t0 + 2, "B-108 the two records are two cycles apart")
        wait_sent(c, t1);
        `CHECK(last_pk[c] == t1 + 1, "B-108 HOLD_CYC 1: a first record of an empty line is due at once (pick the next cycle)")
        nhold1++;
        drain("t_hold1 drains");
    endtask
    // B-108 a full line goes at once (plain records, then two exceptions)
    task automatic t_full(int c);
        bit ok; longint t0, t [4];
        set_hold(60); idle(70);
        fn_put(c, mk_plain(), 0, ok, t0);
        wait_sent(c, t0);
        for (int i = 0; i < 4; i++) begin fn_put(c, mk_plain(), 0, ok, t[i]); `CHECK(ok, "plain taken") end
        wait_sent(c, t[0]);
        `CHECK(last_pk[c] == t[3] + 1 && t[3] + 1 < t[0] + 60, "B-108 a full line is sent at once")
        fn_put(c, mk_exc(IAU2_X_ERROR, 0, 0), 1, ok, t[0]);
        fn_put(c, mk_exc(IAU2_X_ERROR, 0, 0), 1, ok, t[1]);
        `CHECK(ok, "exception taken")
        wait_sent(c, t[0]);
        `CHECK(last_pk[c] == t[1] + 1, "B-108 two exceptions fill a line, sent at once")
    endtask
    // B-106 an exception at position 3 closes the line (padded, due at once); it opens the next line
    task automatic t_close(int c);
        bit ok; longint t0, tx;
        set_hold(80); idle(90);
        fn_put(c, mk_plain(), 0, ok, t0);
        wait_sent(c, t0);
        repeat (NP - 1) fn_put(c, mk_plain(), 0, ok, t0);
        fn_put(c, mk_exc(IAU2_X_ERROR, 0, 0), 1, ok, tx);
        `CHECK(!ok, "B-106 an exception does not fit the last position")
        wait_sent(c, tx);
        `CHECK(last_pk[c] == tx + 1, "B-106 the closed line is due at once")
        `CHECK(pos(ln_last[c], NP - 1) == '0 && (pos(ln_last[c], NP - 2)[FL +: FW] & IAU2_RF_VALID),
               "B-106, B-111 the closed line is padded with zero")
        fn_put(c, mk_exc(IAU2_X_ERROR, 0, 0), 1, ok, tx);
        `CHECK(ok, "B-106 the exception goes to the next line")
        drain("t_close drains");
    endtask
    // B-106 a lo record that does not fit reserves its positions in the next line, for that one line; B-107
    task automatic t_resv(int c);
        bit ok; longint t0, tl, t2;
        set_hold(200); idle(210);
        fn_put(c, mk_plain(), 0, ok, t0);
        wait_sent(c, t0);
        repeat (NP - 1) fn_put(c, mk_plain(), 0, ok, t0);
        lo_put(c, mk_exc(IAU2_X_TIMEOUT, 0, 0), 1, ok, tl);
        `CHECK(!ok, "B-106 a watchdog exception does not fit the last position")
        wait_sent(c, tl);
        `CHECK(last_pk[c] == tl + 1, "B-106 the line it did not fit is closed and sent")
        for (int i = 0; i < NP - 2; i++) begin
            fn_put(c, mk_plain(), 0, ok, t0);
            `CHECK(ok, "B-106 the finisher fills the unreserved positions")
        end
        fn_put(c, mk_plain(), 0, ok, t0);
        `CHECK(!ok, "B-107 a finisher record that fits only into reserved positions waits")
        `CHECK(last_pk[c] == tl + 1, "B-107 the line stays open")
        wait_sent(c, t0);                                      // the hold sends it without the watchdog record
        fn_put(c, mk_plain(), 0, ok, t0);                      // the previous record is old: due at once, sent alone
        `CHECK(ok, "A-20 a finisher record fits beside the reservation")
        wait_sent(c, t0);
        for (int i = 0; i < NP - 2; i++) begin
            fn_put(c, mk_plain(), 0, ok, t0);
            `CHECK(ok, "A-20 the next line: the finisher fills the unreserved positions")
        end
        fn_put(c, mk_plain(), 0, ok, t0);
        `CHECK(!ok, "A-20 the reservation is held across lines sent without the lo record")
        lo_put(c, mk_exc(IAU2_X_TIMEOUT, 0, 0), 1, ok, t2);
        `CHECK(ok, "B-106 the watchdog record takes the reserved positions (a saturating finisher does not starve it)")
        wait_sent(c, t2);
        `CHECK(last_pk[c] == t2 + 1 && (pos(ln_last[c], NP - 2)[FL +: FW] & IAU2_RF_EXC),
               "B-106 the reserved line carries the watchdog record, full, sent at once")
        for (int i = 0; i < NP; i++) begin
            fn_put(c, mk_plain(), 0, ok, t0);
            `CHECK(ok, "A-20 the reservation ends with the lo record: the next line takes NP finisher records")
        end
        drain("t_resv drains");
    endtask
    // B-109 the FETCHED cap: a count staged before a BUSY reports at most the BUSY's line (D-042)
    task automatic t_cap(int c);
        bit ok; longint t0, tr;
        logic [LNW-1:0] f0;
        int nc;
        set_hold(100); idle(110);
        f0 = fet(c);
        `CHECK(f0 == r_fs[c], "count reported before t_cap")
        fn_put(c, mk_plain(), 0, ok, t0);
        wait_sent(c, t0);
        set_fet(c, f0 + 10);
        idle(4);
        `CHECK(r_fp[c] == 1, "B-109 the moved count is staged as a FETCHED record at position 0")
        rj_put(c, mk_exc(IAU2_X_BUSY, f0 + 10, 0), tr);
        idle(2);
        set_fet(c, f0 + 13);                    // half 1 of line f0+10 and lines f0+11, f0+12 answered after it
        nc = ncap;
        wait_sent(c, tr);
        `CHECK(pos(ln_last[c], 0)[FL +: FW] & IAU2_RF_FETCHED && pos(ln_last[c], 0)[C0 +: LNW] == f0 + 10 && ncap == nc + 1,
               "B-109 the count is capped at the line of the BUSY staged after it")
        drain("t_cap drains");
        `CHECK(r_fs[c] == f0 + 13, "B-109, B-110 the next line reports the full count")
    endtask
    // B-104 LAP 0 on the first pass, toggling at each wrap of REC_LINES (every line's address and LAP: monitor, SVA)
    task automatic t_lap(int c, int n);
        bit ok; longint t0;
        int ix0 = r_ix[c];
        bit lp0 = r_lap[c];
        set_hold(0); idle(2);
        for (int i = 0; i < n; i++) begin
            fn_put(c, mk_plain(), 0, ok, t0);
            `CHECK(ok, "plain taken")
            wait_sent(c, t0);
        end
        `CHECK(LW'(la_line[c] - base[c]) == (ix0 + n - 1) % REC_LINES &&
               ((pos(ln_last[c], 0)[FL +: FW] & IAU2_RF_LAP) != 0) == (lp0 ^ (((ix0 + n - 1) / REC_LINES) % 2)),
               "B-104 ring index mod REC_LINES, LAP toggling at each wrap")
    endtask
    // B-116 a new core announcing one line of two empty descriptors gets FETCHED 1 at position 0 of line 0
    task automatic t_probe(int c);
        longint t0;
        set_hold(40); idle(2);
        base[c] = mk_base(c, 0); core_act[c] = 1; st_c[c] = 1;
        idle(3);
        set_fet(c, 1); t0 = cyc;
        wait_sent(c, t0);
        `CHECK(la_line[c] == base[c] && pos(ln_last[c], 0)[FL +: FW] == (IAU2_RF_VALID | IAU2_RF_FETCHED) &&
               pos(ln_last[c], 0)[C0 +: LNW] == 1 && pos(ln_last[c], 0)[IAU2_REC_CB_ARG_LSB +: IAU2_REC_CB_ARG_W] == '0 &&
               ln_last[c][XW-1:RW] == '0, "B-116 probe: FETCHED 1 at position 0 of record line 0, LAP 0")
    endtask
    // B-112 a record arriving in its core's send cycle goes to position 0 of the next line
    task automatic t_snd(int c);
        bit ok; longint t0, tf;
        int n0;
        set_hold(41); idle(50);
        fn_put(c, mk_plain(), 0, ok, t0);
        wait_sent(c, t0);
        fn_put(c, mk_plain(), 0, ok, tf);       // held: due at tf + 41, a write cycle
        while (cyc < tf + 41) @(negedge clk);
        `CHECK(!ph_rd, "the due cycle is a write cycle")
        rj_valid = 1; rj_core = c; rj_rec = mk_exc(IAU2_X_BAD_DESC, 0, 0);
        #1 `CHECK(rj_ready && dut.pk && dut.sel == c, "the line is picked in the cycle its core's rejection is taken")
        n0 = nsndst;
        @(negedge clk) rj_valid = 0;
        `CHECK(nsndst == n0 + 1 && last_pk[c] == tf + 41, "B-112 the rejection opens the next line (send cycle)")
        drain("t_snd drains");
    endtask
    // B-113 DETACH: a DETACHING core's FETCHED reports fetched_sent; det drops records and holds lines; rw_reset
    task automatic t_det(int c);
        bit ok; longint t0, t1, la0;
        logic [LNW-1:0] fs0;
        int nd;
        set_hold(100); idle(110);
        fn_put(c, mk_plain(), 0, ok, t0);
        wait_sent(c, t0);
        fn_put(c, mk_plain(), 0, ok, t1);
        fs0 = r_fs[c];
        set_fet(c, fs0 + 3);
        idle(4);
        `CHECK(r_fp[c] == 2, "FETCHED staged behind the record")
        core_act[c] = 0; set_fet(c, 0); st_c[c] = 2;          // DETACH taken at intake
        wait_sent(c, t1);
        `CHECK(pos(ln_last[c], 1)[C0 +: LNW] == fs0, "B-109, B-115 a core no longer ACTIVE reports fetched_sent")
        fn_put(c, mk_plain(), 0, ok, t1);
        fn_put(c, mk_plain(), 0, ok, t1);       // held (the one before may have gone at once)
        `CHECK(ok, "a DETACHING core's records are still written")
        det[c] = 1; st_c[c] = 3;
        la0 = last_pk[c];
        nd = ndrop;
        fn_put(c, mk_plain(), 0, ok, t0);
        `CHECK(ok, "B-113 a det core's record is taken")
        to_wr(); lo_valid = 1; lo_s2 = 0; lo_core = c; lo_rec = mk_plain(); lo_two = 0;
        #1 `CHECK(lo_ready, "B-113 a det core's answer is taken")
        @(negedge clk) lo_valid = 0;
        to_wr(); rj_valid = 1; rj_core = c; rj_rec = mk_exc(IAU2_X_BAD_DESC, 0, 0);
        #1 `CHECK(rj_ready, "B-113 a det core's rejection is taken")
        @(negedge clk) rj_valid = 0;
        `CHECK(ndrop == nd + 3, "B-113 and dropped")
        idle(150);
        `CHECK(last_pk[c] == la0 && r_n[c] != 0, "B-113 a det core's staged line is not sent")
        rw_reset_v = 1; rw_reset_core = c;
        @(negedge clk) rw_reset_v = 0;
        det[c] = 0; st_c[c] = 0; gen[c]++; base[c] = mk_base(c, gen[c]);
        idle(3);
        core_act[c] = 1; st_c[c] = 1;
        fn_put(c, mk_plain(), 0, ok, t0);
        wait_sent(c, t0);
        `CHECK(la_line[c] == base[c] && !(pos(ln_last[c], 0)[FL +: FW] & IAU2_RF_LAP),
               "B-113 after rw_reset the core starts at line 0 with LAP 0")
    endtask
    // B-112 round robin over due cores, one line per 2 cycles
    task automatic t_rr();
        bit ok; longint t0; int n = 0;
        set_hold(0); idle(2);
        mw_ready = 0;
        for (int c = 0; c < CORES; c++) fn_put(c, mk_plain(), 0, ok, t0);
        rr_c.delete(); rr_t.delete();
        rr_on = 1;
        @(negedge clk) mw_ready = 1;
        while (rr_c.size() < CORES) begin @(negedge clk); n++; `CHECK(n < TMO, "t_rr wait for the lines") end
        rr_on = 0;
        for (int i = 1; i < CORES; i++)
            `CHECK(rr_t[i] == rr_t[i-1] + 2 && rr_c[i] == (rr_c[i-1] + 1) % CORES,
                   "B-112 due lines go round robin over the cores, one line per 2 cycles")
        nrr++;
        drain("t_rr drains");
    endtask
    // B-112 round robin: a core that stays due (a record every read cycle, HOLD_CYC 0) does not starve the others
    task automatic t_starve();
        bit ok; longint t0;
        int no = (CORES < 4) ? CORES - 1 : 3, ix;
        set_hold(0); idle(2);
        mw_ready = 0;
        for (int i = 1; i <= no; i++) fn_put(i, mk_plain(), 0, ok, t0);
        rr_c.delete(); rr_t.delete();
        rr_on = 1;
        for (int i = 0; i < 16 * (no + 1); i++) begin
            to_rd();
            fn_valid = 1; fn_core = 0; fn_two = 0; fn_rec = mk_plain();
            mw_ready = 1;
            @(negedge clk) fn_valid = 0;
        end
        rr_on = 0;
        for (int i = 1; i <= no; i++) begin
            ix = -1;
            foreach (rr_c[k]) if (ix < 0 && rr_c[k] == i) ix = k;
            `CHECK(ix >= 0 && ix < 2 * (no + 1), "B-112 round robin: a core that stays due does not starve the others")
        end
        drain("t_starve drains");
    endtask
    // B-112 (T24): core 0 stays due at every pick (a record every read cycle); rejection records of the other cores arrive
    // later, with the pick pointer sitting at core 0: each is sent within 2 x (late cores + 1) lines of its arrival (a pointer stuck on the sent core starves them)
    task automatic t_starve2();
        longint tr; int no = (CORES < 4) ? CORES - 1 : 3, ix, k0 [4];
        set_hold(0); idle(2);
        mw_ready = 1;
        rr_c.delete(); rr_t.delete();
        rr_on = 1;
        fork
            for (int i = 0; i < 32 * (no + 1); i++) begin
                to_rd();
                fn_valid = 1; fn_core = 0; fn_two = 0; fn_rec = mk_plain();
                @(negedge clk) fn_valid = 0;
            end
            begin
                repeat (24) @(negedge clk);
                for (int i = 1; i <= no; i++) begin rj_put(i, mk_exc(IAU2_X_BUSY, 10, 0), tr); k0[i-1] = rr_c.size(); end
            end
        join
        rr_on = 0;
        for (int i = 1; i <= no; i++) begin
            ix = -1;
            foreach (rr_c[k]) if (ix < 0 && k >= k0[i-1] && rr_c[k] == i) ix = k;
            `CHECK(ix >= 0 && ix < k0[i-1] + 2 * (no + 1), "B-112 round robin: a late core is sent within a round although core 0 is always due")
        end
        nrr++;
        drain("t_starve2 drains");
    endtask
    // B-157 at full rate (one completion per 2 cycles) with every core quiet the record path keeps up
    task automatic t_rate(int n);
        int nref = 0, l0 = nlines, o0 = nout;
        longint t0;
        set_hold(20); mw_ready = 1; idle(30);
        t0 = cyc;
        for (int i = 0; i < n; i++) begin
            int c = i % CORES;
            to_rd();
            fn_valid = 1; fn_core = c; fn_two = 0; fn_rec = mk_plain();
            if ((i / CORES) % 2) set_fet(c, fet(c) + 1);       // one descriptor line per two IOs of the core
            #1 nref += !fn_ready;
            @(negedge clk) fn_valid = 0;
        end
        drain("t_rate drains");
        `CHECK(nref == 0 && nout - o0 == n, "B-157 the record path keeps up: no finisher record refused, all written")
        `CHECK(2 * (nlines - l0) <= cyc - t0, "the mw port takes at most one write per cycle")
    endtask

    // B-143, A-20 (T14 review): a lo S2 record of core c refused while the face stalls, then re-offered every per
    // cycles (the SWP retry period under full FIN load, about 2 x SWEEP_K) at HOLD_CYC = 0 while core c takes a
    // finisher exception in every other read cycle, a rejection whenever one fits and a FETCHED count that moves every 4
    // cycles. With the one-line reservation (before A-20) the lo record was refused for ever at some phases (per 36,
    // must: 554 refusals in 20,000 cycles). Returns the refusals after the face resumed and the wait from the resume.
    task automatic t_lolive(int c, int per, int off, int stall, output int nref, output longint wt);
        longint t0 = -1;
        bit pend = 1, rjt = 0;
        int i = 0;
        logic [2*RW-1:0] lr = mk_exc(IAU2_X_TIMEOUT, 0, 0);
        set_hold(0); idle(4);
        nref = 0;
        mw_ready = 0;
        while (pend) begin
            @(negedge clk);
            fn_valid = 0; lo_valid = 0; lo_s2 = 0;
            mw_ready = i >= stall;
            if (rjt || !rj_valid) begin rj_valid = 1; rj_core = c; rj_rec = mk_exc(IAU2_X_BAD_DESC, 0, 0); end
            if (i % 4 == 0) set_fet(c, fet(c) + 1);
            if (ph_rd) begin
                if (i >= off && (i - off) % per < 2) begin
                    lo_valid = 1; lo_s2 = 1; lo_core = c; lo_two = 1; lo_rec = lr;
                end else begin
                    fn_valid = 1; fn_core = c; fn_two = 1; fn_rec = mk_exc(IAU2_X_ERROR, 0, 0);
                end
            end
            #1;
            rjt = rj_valid && rj_ready;
            if (i == stall) t0 = cyc;
            if (lo_valid) begin
                if (lo_ready) pend = 0; else if (i >= stall) nref++;
            end
            i++;
            `CHECK(i < 100000, "t_lolive runs")
            if (i > 20000) break;
        end
        wt = cyc - t0;
        @(negedge clk) begin fn_valid = 0; lo_valid = 0; lo_s2 = 0; rj_valid = 0; end
        drain("t_lolive drains");
    endtask

    // A-20 bound: once the face takes writes, the refused record's core sends its closed line within 2 x CORES + 2
    // cycles (round robin over due cores, one line per 2 cycles); from then on its lines keep the reserved positions,
    // so the next offer fits: wait <= 2 x CORES + 2 + per
    task automatic t_lolive_all(int c, int k);
        int nr, mx = 0;
        longint w, wmx = 0;
        for (int per = 2 * k - 2; per <= 2 * k + 6; per += 2)
            for (int off = 0; off < 12; off++) begin
                t_lolive(c, per, 20 + off, 30, nr, w);
                `CHECK(w <= 2 * CORES + 2 + per, $sformatf("B-143, A-20 a refused lo record is taken within 2 x CORES + 2 + %0d cycles of the face resuming (per %0d off %0d: %0d cycles, %0d refusals)",
                                                          per, per, off, w, nr))
                if (nr > mx) mx = nr;
                if (w > wmx) wmx = w;
            end
        $display("t_lolive CORES=%0d SWEEP_K=%0d: max refusals after the stall %0d, max wait %0d cycles", CORES, k, mx, wmx);
    endtask

    initial begin
        reset_all();
        if (PROG == 0) begin
            t_quiet(3); t_hold1(2); t_full(4); t_close(5); t_resv(6); t_cap(7); t_probe(9); t_snd(10); t_det(8);
            t_lap(1, REC_LINES + 3); t_rr(); t_starve(); t_starve2(); t_rate(4000); t_lolive_all(11, IAU2_SWEEP_K);
        end else begin
            t_quiet(0); t_hold1(1); t_full(1); t_close(0); t_resv(1); t_cap(0); t_snd(1); t_det(0); t_lap(1, 3 * REC_LINES + 2); t_starve(); t_starve2();
            t_lolive_all(1, IAU2_SWEEP_K_SMALL);
        end
        drain("directed tests drain");
        random_phase(NRAND);
        `CHECK(ncl > 0 && nlcl > 0 && nwres > 0 && ncap > 0 && nsndst > 0 && ndrop > 0 && nfst > 0 && nfn_ref > 0,
               "coverage: closes, lo closes, reserved waits, caps, send-cycle records, drops, FETCHED, refusals")
        `CHECK(nhold1 == 1 && nbusy > 0 && (PROG != 0 || nrr > 0), "the HOLD_CYC 1 check and the rw_busy check ran")
        `CHECK(nlines > (PROG == 0 ? 6000 : 1500) && nst > nlines, "enough lines and records")
        `CHECK(dut.u_recw_sva.frr_hit, "B-110 cover c_frr: several cores' FETCHED counts wanted at once (round robin exercised)")
        $display("rw_world PROG=%0d lines=%0d staged=%0d out=%0d dropped=%0d fetched=%0d caps=%0d closes=%0d/%0d resv_waits=%0d send_cycle=%0d",
                 PROG, nlines, nst, nout, ndrop, nfst, ncap, ncl, nlcl, nwres, nsndst);
        done = 1'b1;
    end
