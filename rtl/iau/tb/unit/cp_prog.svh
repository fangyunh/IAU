// Programs of the iau2_cpl unit tb (included into cp_world). Expected values: spec 3d steps 1-7, D-035, D-038,
// D-039, D-042, design.md B-094..B-103 and section 6, the layout constants of iau2_defs.vh.

    task automatic attach(int d);
        att_v = 1'b1; att_drive = d;
        @(negedge clk);
        att_v = 1'b0;
        for (int k = 0; k < QPD; k++) begin
            qst_v = 1'b1; qst_q = d * QPD + k;
            @(negedge clk);
        end
        qst_v = 1'b0;
    endtask
    task automatic reset_all();
        rst_n = 1'b0;
        al_v = 1'b0; take_v = 1'b0; app_v = 1'b0; ann_v = 1'b0; att_v = 1'b0; qst_v = 1'b0; det = '0;
        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        for (int s = 0; s < SLOTS; s++) begin miu[s] = 1'b0; infl[s] = 0; end
        for (int q = 0; q < NQ; q++) begin app[q] = 0; ann[q] = 0; sqh[q] = 0; cmpn[q] = 0; ccm[q] = 0; end
        ent.delete(); dqq.delete();
        ndrop = 0; ndrop_x = 0; nlate = 0; nlate_x = 0; nbad = 0; nbad_x = 0; nqrel = 0; nqrel_x = 0;
        @(negedge clk);
        for (int d = 0; d < ND; d++) attach(d);
        @(negedge clk);
    endtask

    // intake's allocation (B-031, B-032): slot from slots (guarantee first, then the pool), RET {core, cb_idx,
    // cb_arg}, ST {state byte fl with a random tick and the POOL bit, drive of q, pend, noticed (carried, or ntd),
    // notices, timeouts}; appended[q]++ in the same write cycle, announced the cycle after. core < 0: any core
    // that can take a slot
    task automatic alloc(output int s, input int core, input int q, input logic [SBW-1:0] fl = '0,
                         input bit pend = 1'b0, input int nc = 0, input int to = 0, input int ntd = -1);
        logic [STW-1:0] st;
        logic [RETW-1:0] rt;
        bit pool;
        int c;
        forever begin
            c = core;
            if (c < 0) begin
                c = $urandom % CORES;
                for (int k = 0; k < CORES && !(guar_ok[c] || pool_ok); k++) c = (c + 1) % CORES;
            end
            if (!ph_rd && al_ready && slot_ok && u_qt.room_all[q*PW +: PW] != 0 && (guar_ok[c] || pool_ok)) break;
            @(negedge clk);
        end
        s = slot_next;
        pool = !guar_ok[c];
        `CHECK(!miu[s], "tb allocates a slot not in use")
        st = '0;
        st[SBW-1:0] = (fl & ~(TK | PL)) | ($urandom & TK) | (pool ? PL : '0);
        st[SBW +: DW] = q >> QSH;
        st[STX + IAU2_STX_PEND_LSB] = pend;
        st[STX + IAU2_STX_NOTICED_LSB +: NTW] = ntd < 0 ? slot_noticed : ntd;
        st[STX + IAU2_STX_NOTICES_LSB +: NCW] = nc;
        st[STX + IAU2_STX_TIMEOUTS_LSB +: TOW] = to;
        rt = '0;
        rt[IAU2_RET_CB_ARG_LSB +: IAU2_RET_CB_ARG_W] = rfill();
        rt[IAU2_RET_CB_IDX_LSB +: IAU2_RET_CB_IDX_W] = $urandom;
        rt[IAU2_RET_BITS +: CW] = c;
        al_v = 1'b1; al_slot = s; al_cmd = rfill(); al_ret = rt; al_st = st;
        take_v = 1'b1; take_core = c; take_pool = pool;
        app_v = 1'b1; app_q = q;
        @(negedge clk);
        al_v = 1'b0; take_v = 1'b0; app_v = 1'b0;
        miu[s] = 1'b1; mst[s] = st; mret[s] = rt;
        ann_v = 1'b1; ann_q = q;
        @(negedge clk);
        ann_v = 1'b0;
    endtask

    function automatic logic [STSW-1:0] stat(int sct, int sc);
        logic [STSW-1:0] t;
        t = $urandom;                // phase, retry delay, more, DNR random: only SC and SCT decide (B-098)
        t[IAU2_CQE_SC_LSB - SB +: IAU2_CQE_SC_W] = sc;
        t[IAU2_CQE_SCT_LSB - SB +: IAU2_CQE_SCT_W] = sct;
        return t;
    endfunction
    function automatic logic [STSW-1:0] serr();     // an error: SC or SCT nonzero
        case ($urandom % 3)
            0: return stat(0, 1 + $urandom % ((1 << IAU2_CQE_SC_W) - 1));
            1: return stat(1 + $urandom % ((1 << IAU2_CQE_SCT_W) - 1), 0);
            default: return stat(1 + $urandom % ((1 << IAU2_CQE_SCT_W) - 1), $urandom);
        endcase
    endfunction
    function automatic logic [IAU2_ADDR_W-1:0] cq_a(int q, int pos); return IAU2_WIN_CQ + (longint'((q << WPL) + pos) << CQE); endfunction
    // the SSD writes a CQ entry of queue q (position not checked, D-RS-13); src < 0: the queue's drive
    task automatic send(int q, int cid, logic [STSW-1:0] stt, int hd = -1, int src = -1, int len = -1);
        logic [CQB-1:0] d;
        dq_t x;
        d = rfill();                 // sqid and the reserved dword are not looked at
        d[IAU2_CQE_CDW0_LSB +: IAU2_CQE_CDW0_W] = $urandom;
        d[IAU2_CQE_SQHD_LSB +: IAU2_CQE_SQHD_W] = hd < 0 ? (sqh[q] + $urandom % 3) % POS : hd;
        d[IAU2_CQE_CID_LSB +: IAU2_CQE_CID_W] = cid;
        d[SB +: STSW] = stt;
        x = '{cq_a(q, $urandom % POS), len < 0 ? CQB / 8 : len, src < 0 ? q >> QSH : src, d};
        if (wr_ok(x.a, x.l, x.s) && cid < SLOTS) infl[cid]++;
        dqq.push_back(x);
    endtask
    task automatic drain(string m, bit detr = 1'b0);
        longint t0;
        t0 = cyc_n;
        while (dqq.size() != 0 || ent.size() != 0 || dq_valid) begin
            if (detr && rnd(10)) det[$urandom % CORES] = $urandom;
            @(negedge clk);
            `CHECK(cyc_n - t0 < DRAIN_MAX, $sformatf("%s: every CQ write processed (%0d left)", m, ent.size() + dqq.size()))
        end
        repeat (8) @(negedge clk);
        `CHECK(ndrop == ndrop_x && nlate == nlate_x,
               $sformatf("%s: B-094..B-097 dropped %0d (expected %0d), late %0d (expected %0d)", m, ndrop, ndrop_x,
                         nlate, nlate_x))
        `CHECK(nbad == nbad_x, $sformatf("%s: B-154 foreign CQ writes counted %0d of %0d", m, nbad, nbad_x))
        `CHECK(nqrel == nqrel_x, $sformatf("%s: B-099 quarantine releases %0d of %0d", m, nqrel, nqrel_x))
        for (int q = 0; q < NQ; q++)
            `CHECK(u_qt.cmp_all[q*C +: C] == C'(cmpn[q]) && u_qt.sqh_all[q*C +: C] == C'(sqh[q]) &&
                   u_qt.ccmd_all[q*C +: C] == C'(ccm[q]),
                   $sformatf("%s: B-069, B-095 queue %0d completed %0d sq_head %0d non-stray %0d; expected %0d %0d %0d",
                             m, q, u_qt.cmp_all[q*C +: C], u_qt.sqh_all[q*C +: C], u_qt.ccmd_all[q*C +: C], cmpn[q],
                             sqh[q], ccm[q]))
        for (int s = 0; s < SLOTS; s++)
            `CHECK(u_st.inuse_q[s] == miu[s], $sformatf("%s: in-use bit of slot %0d", m, s))
    endtask
    function automatic int fx(logic [2*RW-1:0] r, int lsb, int w); return (r >> lsb) & ((1 << w) - 1); endfunction

    // ---- must program ---------------------------------------------------------------------------------------------
    task automatic t_basic();
        int s, q;
        lat_chk = 1'b1;
        alloc(s, 3, 5);
        send(5, s, stat(0, 0), 1);
        drain("basic");
        `CHECK(!miu[s] && sqh[5] == 1 && nrec == 1 && fx(lrec, IAU2_REC_FLAGS_LSB, IAU2_REC_FLAGS_W) == IAU2_RF_VALID,
               "B-098 success: one plain record, slot freed, sqhd 1 taken")
        for (int i = 0; i < NPH; i++) begin      // both acceptance phases
            q = (7 * i) % NQ;
            alloc(s, i % CORES, q);
            repeat ($urandom % 3) @(negedge clk);
            send(q, s, stat(0, 0));
            drain("basic phases");
        end
        `CHECK(nlat[4] != 0 && nlat[5] != 0, $sformatf("section 6: cw accept to S2 4 and 5 cycles seen (%0d, %0d)",
                                                       nlat[4], nlat[5]))
        lat_chk = 1'b0;
    endtask

    task automatic t_err();
        int s, s2, n0;
        n0 = nexc;
        alloc(s, 1, 2, '0, 1'b0, 0, 7);
        send(2, s, serr());
        drain("error");
        `CHECK(miu[s] && fx(lrec, RW + IAU2_EXC_NOTICES_LSB, IAU2_EXC_NOTICES_W) == 1 &&
               fx(lrec, RW + IAU2_EXC_TIMEOUTS_LSB, IAU2_EXC_TIMEOUTS_W) == 7 && mst[s][STX + IAU2_STX_PEND_LSB],
               "B-098 error: ERROR exception (notices 1, timeouts kept), slot held, pend set")
        send(2, s, stat(0, 0));                  // a duplicate of the noticed slot: dropped, its sqhd taken
        drain("error duplicate");
        `CHECK(miu[s], "B-097 a duplicate of a noticed slot is dropped, the slot stays held")
        // saturation at the field maximum (255), the noticed count wrapping
        alloc(s, 2, 3, '0, 1'b0, NMAX - 1, 3);
        send(3, s, serr());
        drain("notices 254");
        `CHECK(fx(lrec, RW + IAU2_EXC_NOTICES_LSB, IAU2_EXC_NOTICES_W) == NMAX &&
               mst[s][STX + IAU2_STX_NOTICES_LSB +: NCW] == NMAX, "B-098 notices 254 + 1 = 255")
        alloc(s, 2, 3, '0, 1'b0, NMAX, TMAX, (1 << NTW) - 1);
        send(3, s, serr());
        drain("notices 255");
        `CHECK(fx(lrec, RW + IAU2_EXC_NOTICES_LSB, IAU2_EXC_NOTICES_W) == NMAX &&
               fx(lrec, RW + IAU2_EXC_TIMEOUTS_LSB, IAU2_EXC_TIMEOUTS_W) == TMAX &&
               mst[s][STX + IAU2_STX_NOTICES_LSB +: NCW] == NMAX && mst[s][STX + IAU2_STX_NOTICED_LSB +: NTW] == 0,
               "B-098 the notice count saturates at 255, timeouts kept, noticed wraps")
        // a decided slot (NOTICE, pend 0: its resent command answered) errs again; WAIT is cleared
        alloc(s, 2, 4, PK | NT | WT, 1'b0, 1, 0);
        send(4, s, serr());
        drain("error after a decision");
        `CHECK(fx(lrec, RW + IAU2_EXC_NOTICES_LSB, IAU2_EXC_NOTICES_W) == 2 && !mst[s][IAU2_ST_WAIT_LSB],
               "B-098 a decided slot's second error is a new notice")
        // error then a duplicate back to back (the second reads the first's state write through forwarding)
        alloc(s2, 2, 4);
        send(4, s2, serr());
        send(4, s2, stat(0, 0));
        drain("error and duplicate in flight");
        `CHECK(miu[s2] && nexc == n0 + 5, "B-097, B-098 the duplicate behind an error is dropped")
        // each SC and SCT bit alone is an error (spdk_nvme_cpl_is_error)
        for (int b = 0; b < IAU2_CQE_SC_W + IAU2_CQE_SCT_W; b++) begin
            alloc(s, 3, 6);
            send(6, s, b < IAU2_CQE_SC_W ? stat(0, 1 << b) : stat(1 << (b - IAU2_CQE_SC_W), 0));
        end
        drain("status bits");
        `CHECK(nexc == n0 + 5 + IAU2_CQE_SC_W + IAU2_CQE_SCT_W, "B-098 each SC and SCT bit alone is an error")
    endtask

    task automatic t_stray();
        int s, s2, h0, nfree;
        alloc(s, 0, 9);                          // an announced command: sq_head could move by 1
        h0 = sqh[9];
        send(9, SLOTS, stat(0, 0), h0 + 1);
        send(9, (1 << IAU2_CQE_CID_W) - 1, stat(0, 0), h0 + 1);
        nfree = s + 1;
        while (miu[nfree % SLOTS] || nfree % SLOTS == slot_next) nfree++;
        send(9, nfree % SLOTS, stat(0, 0), h0 + 1);       // not in use (no allocation runs meanwhile)
        alloc(s2, 0, 11);                        // in use at drive 5, completed on queue 9 (drive 4)
        send(9, s2, stat(0, 0), h0 + 1);
        drain("strays");
        `CHECK(sqh[9] == h0 && u_qt.sqh_all[9*C +: C] == C'(h0) && miu[s2] && miu[s],
               "B-094 strays (cid >= SLOTS, not in use, other drive) dropped, sqhd not taken")
        send(9, s, stat(0, 0), h0 + 1);
        send(11, s2, stat(0, 0));
        drain("strays then valid");
        `CHECK(sqh[9] == ((h0 + 1) & CM), "B-069 the valid entry's sqhd is taken")
    endtask

    task automatic t_late();
        int s, n0, l0;
        // timed out, notice sent, no decision: the late completion is the IO's final record (even an error)
        n0 = nrec; l0 = nlate_x;
        alloc(s, 4, 8, PK | NT | OT, 1'b1, 1, 1);
        send(8, s, serr());
        drain("late");
        `CHECK(nrec == n0 + 1 && fx(lrec, IAU2_REC_FLAGS_LSB, IAU2_REC_FLAGS_W) == IAU2_RF_VALID && miu[s] &&
               mst[s][IAU2_ST_CB_LSB] && !mst[s][IAU2_ST_OUT_LSB] && nlate_x == l0 + 1,
               "B-097 a late completion after a timeout is delivered as final; slot held for the decision")
        send(8, s, stat(0, 0));
        drain("late duplicate");
        `CHECK(miu[s] && nlate_x == l0 + 1, "B-096 a later duplicate is dropped")
        // the same for a detached core: no record
        det[4] = 1'b1;
        alloc(s, 4, 8, PK | NT | OT, 1'b1);
        send(8, s, stat(0, 0));
        drain("late detached");
        det[4] = 1'b0;
        `CHECK(nrec == n0 + 1 && miu[s] && mst[s][IAU2_ST_CB_LSB] && nlate_x == l0 + 2,
               "B-097 a detached core's late completion: no record, held")
        // a decision taken (RETRY of the timed-out IO, pend 0): the normal path
        alloc(s, 4, 8, PK | NT | OT, 1'b0);
        send(8, s, stat(0, 0));
        drain("late decided");
        `CHECK(!miu[s] && nrec == n0 + 2, "B-098 after the decision the completion is final: record, free")
        // parked by a walk (no notice) or an error notice awaiting its decision: dropped
        alloc(s, 4, 8, PK);
        send(8, s, stat(0, 0));
        alloc(s, 4, 8, PK | NT, 1'b1);
        send(8, s, stat(0, 0));
        // CB set: NOTICE and OUT -> OUT cleared, late; NOTICE only -> dropped
        alloc(s, 5, 8, CB | NT | OT, 1'b1);
        send(8, s, stat(0, 0));
        drain("parked and called back");
        `CHECK(!mst[s][IAU2_ST_OUT_LSB] && miu[s] && nlate_x == l0 + 3 && nrec == n0 + 2,
               "B-096 CB with NOTICE and OUT: OUT cleared, late; B-097 parked without a decision: dropped")
        send(8, s, stat(0, 0));
        drain("called back duplicate");
        `CHECK(miu[s] && nlate_x == l0 + 3, "B-096 CB with NOTICE only: dropped")
    endtask

    task automatic t_quar();
        int s, q0, l0;
        q0 = nqrel_x; l0 = nlate_x;
        alloc(s, 6, 12, CB);
        send(12, s, stat(0, 0));
        alloc(s, 6, 12, CB | OT);
        send(12, s, serr());
        drain("quarantine");
        `CHECK(!miu[s] && nqrel_x == q0 + 2 && nqrel == nqrel_x && nlate_x == l0 + 2,
               "B-096 a quarantined slot is freed by its late completion (quarantined--, late++)")
    endtask

    task automatic t_det();
        int s, n0, l0;
        n0 = nrec; l0 = nlate_x;
        det[CORES - 2] = 1'b1;
        alloc(s, CORES - 2, 13);
        send(13, s, stat(0, 0));
        alloc(s, CORES - 2, 13);
        send(13, s, serr());
        drain("detached");
        det[CORES - 2] = 1'b0;
        `CHECK(!miu[s] && nrec == n0 && nlate_x == l0, "B-098 a detached core's slots are freed silently")
    endtask

    task automatic t_foreign();
        int s, b0;
        b0 = nbad_x;
        alloc(s, 7, 14);
        send(14, s, stat(0, 0), -1, ((14 >> QSH) + 1) % ND);     // requester is another drive
        send(14, s, stat(0, 0), -1, -1, CQB / 4);                // not 16 bytes
        send(14, s, stat(0, 0));
        drain("foreign");
        `CHECK(nbad_x == b0 + 2 && !miu[s], "B-154 foreign and malformed CQ writes dropped and counted")
    endtask

    task automatic t_retry();
        int s0, s1, s2, r0, l0;
        // a refused record retries in order; the op behind it (real, then a stray without a SUP op) is squashed
        r0 = nref; l0 = nlate_x;
        alloc(s0, 8, 16);
        alloc(s1, 9, 16, CB);                    // a quarantined slot: free, late pulse (must come once)
        alloc(s2, 9, 18);
        fn_force = 1'b1; fn_val = 1'b0;
        send(16, s0, stat(0, 0));
        send(16, s1, stat(0, 0));
        send(18, SLOTS + 1, stat(0, 0));
        send(18, s2, serr());
        while (nref < r0 + 3) @(negedge clk);
        fn_val = 1'b1;
        repeat (40) @(negedge clk);
        fn_force = 1'b0;
        drain("retry");
        `CHECK(!miu[s0] && !miu[s1] && miu[s2] && nlate_x == l0 + 1 && nsq_r != 0,
               "B-100 refused records retried in order, the younger op squashed (its late pulse once)")
        // a stray without a SUP op directly behind a refused record
        alloc(s0, 8, 16);
        fn_force = 1'b1; fn_val = 1'b0;
        send(16, s0, stat(0, 0));
        send(16, SLOTS, stat(0, 0));
        while (nref < r0 + 6) @(negedge clk);
        fn_force = 1'b0;
        drain("retry stray");
        `CHECK(!miu[s0] && nsq_p != 0, "B-100 a stray behind a refused record is squashed and processed after it")
    endtask

    task automatic t_rate(int n);
        int sl[$], s, c0;
        // B-101: one completion per 2 cycles sustained, recw always ready, no contention
        for (int i = 0; i < n; i++) begin alloc(s, i % CORES, i % NQ); sl.push_back(s); end
        fn_p = 100; sup_load = 0; dq_gap = 0;
        cu_t.delete();
        for (int i = 0; i < n; i++) send(i % NQ, sl[i], stat(0, 0));
        drain("rate");
        `CHECK(cu_t.size() == n && cu_t[$] - cu_t[0] == 2 * (n - 1),
               $sformatf("B-101 %0d completions in %0d cycles (2 per completion)", n, cu_t[$] - cu_t[0]))
        // strays without a SUP op at the same rate, then a mix
        cu_t.delete();
        for (int i = 0; i < n / 2; i++) send(i % NQ, SLOTS + i % 3, stat(0, 0));
        drain("rate strays");
        `CHECK(cu_t.size() == n / 2 && cu_t[$] - cu_t[0] == 2 * (n / 2 - 1),
               "B-101 strays without a SUP op: one per 2 cycles")
        sl.delete();
        for (int i = 0; i < n / 2; i++) begin alloc(s, i % CORES, (i + 3) % NQ); sl.push_back(s); end
        cu_t.delete();
        for (int i = 0; i < n / 2; i++) begin
            send((i + 3) % NQ, sl[i], stat(0, 0));
            if (i % 3 == 0) send(i % NQ, SLOTS, stat(0, 0));
        end
        c0 = n / 2 + (n / 2 + 2) / 3;
        drain("rate mix");
        `CHECK(cu_t.size() == c0 && cu_t[$] - cu_t[0] == 2 * (c0 - 1), "B-101 a mixed stream: one per 2 cycles")
    endtask

    task automatic t_pool();
        int sl[$], s, p0, f0;
        // the last core holds GUAR slots, the next 4 are pool slots (D-034); frees count back (B-099)
        `CHECK(u_sl.g_core[CORES-1].cnt_q == 0 && u_sl.pool_q == 0, "tb pool test starts empty")
        p0 = npool; f0 = nfree;
        for (int i = 0; i < GUAR + 4; i++) begin alloc(s, CORES - 1, i % NQ); sl.push_back(s); end
        `CHECK(u_sl.pool_q == 4 && !guar_ok[CORES-1], "D-034 slots above the guarantee come from the pool")
        for (int i = 0; i < GUAR + 4; i++) send(i % NQ, sl[i], stat(0, 0));
        drain("pool");
        `CHECK(npool == p0 + 4 && nfree == f0 + GUAR + 4 && u_sl.pool_q == 0 && u_sl.g_core[CORES-1].cnt_q == 0 &&
               guar_ok[CORES-1], "B-099 frees return pool and guaranteed counts (POOL from the state word)")
    endtask

    // concurrent random: allocations, completions (own queue, other drive, cid >= SLOTS), det levels, back-pressure,
    // SUP contention; a completion names an in-use slot with nothing in flight for it (no allocation race)
    localparam logic [SBW-1:0] RST [11] = '{'0, '0, '0, PK | NT | OT, PK | NT, PK | NT | OT, CB | NT | OT,
                                            CB | NT, CB, CB | OT, PK};
    localparam bit RPD [11] = '{0, 0, 0, 1, 1, 0, 1, 1, 0, 0, 0};
    task automatic t_rand(int n);
        int hl[$], s, q, k;
        sup_load = 20; fn_p = 75; dq_gap = 30;
        for (int it = 0; it < n; it++) begin
            int r;
            r = $urandom % 100;
            if (r < 30 && hl.size() < SLOTS / 2) begin
                k = $urandom % $size(RST);
                q = $urandom % NQ;
                if (u_qt.room_all[q*PW +: PW] > 1) begin
                    alloc(s, -1, q, RST[k], RPD[k], rnd(10) ? NMAX - $urandom % 2 : $urandom % 4, $urandom % 4);
                    hl.push_back(s);
                end
            end else if (r < 80 && hl.size() != 0) begin
                k = $urandom % hl.size();
                s = hl[k];
                if (!miu[s]) hl.delete(k);
                else if (infl[s] == 0) begin
                    q = (mst[s][SBW +: DW] << QSH) + $urandom % QPD;
                    if (rnd(5)) q = (q + QPD) % NQ;              // another drive's queue: a stray
                    send(q, s, rnd(25) ? serr() : stat(0, 0));
                end
            end else if (r < 84) send($urandom % NQ, SLOTS + $urandom % SLOTS, stat(0, 0));
            else if (r < 88) det[$urandom % CORES] = rnd(30);
            else if (r < 90) fn_p = 40 + $urandom % 61;
            else repeat ($urandom % 4) @(negedge clk);
            @(negedge clk);
        end
        det = '0;
        drain("random");
        sup_load = 0; fn_p = 100; dq_gap = 0;
    endtask

    // ---- small program: batches; allocations first, then completions naming any slot (no allocation races) --------
    task automatic small_batch();
        int s, n, m;
        reset_all();
        sup_load = $urandom % 40; fn_p = 30 + $urandom % 71; dq_gap = $urandom % 50;
        n = 1 + $urandom % SLOTS;
        for (int i = 0; i < n; i++) begin
            int k, q;
            k = $urandom % $size(RST);
            q = $urandom % NQ;
            if (u_qt.room_all[q*PW +: PW] == 0) q = (q + 1) % NQ;
            if (u_qt.room_all[q*PW +: PW] != 0)
                alloc(s, -1, q, RST[k], RPD[k], rnd(20) ? NMAX - $urandom % 2 : $urandom % 3, $urandom % 3);
        end
        m = 1 + $urandom % 10;
        for (int i = 0; i < m; i++)
            send($urandom % NQ, $urandom % (SLOTS + 2), rnd(30) ? serr() : stat(0, 0), -1,
                 rnd(5) ? ND : -1);                      // now and then a requester that is no drive
        drain("small batch", 1'b1);
    endtask

    initial begin
        int s;
        @(negedge clk);
        if (PROG == 0) begin
            reset_all();
            t_basic();
            t_err();
            t_stray();
            t_late();
            t_quar();
            t_det();
            t_foreign();
            t_retry();
            t_rate(2000);
            t_pool();
            t_rand(NRAND);
            `CHECK(nref != 0 && nsq_r != 0 && nsq_p != 0, "B-100 refusals with a squashed real op and pseudo op seen")
        end else begin
            for (int b = 0; b < NRAND; b++) small_batch();
        end
        // cumulative over all batches (reset_all clears only the per-drain counters): the small world sees each class
        `CHECK(cum_exc != 0 && cum_late != 0 && cum_ref != 0 && cum_drop != 0 && cum_free != 0,
               $sformatf("minimum counts, cumulative: exceptions %0d late %0d refusals %0d drops %0d frees %0d",
                         cum_exc, cum_late, cum_ref, cum_drop, cum_free))
        $display("cp_world SLOTS=%0d: cumulative exc %0d late %0d refused %0d dropped %0d freed %0d; processed %0d records %0d exceptions %0d refused %0d squashed real %0d pseudo %0d frees %0d pool %0d dropped %0d late %0d lat4 %0d lat5 %0d",
                 SLOTS, cum_exc, cum_late, cum_ref, cum_drop, cum_free, ncu, nrec, nexc, nref, nsq_r, nsq_p, nfree, npool, ndrop, nlate, nlat[4], nlat[5]);
        done = 1'b1;
    end
