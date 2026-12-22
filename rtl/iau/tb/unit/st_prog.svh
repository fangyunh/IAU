// Test programs of st_world (included inside the module): prog_slots for tb_iau2_slots, prog_store for tb_iau2_store.
// Expected values come from design.md and the plan's Task 7 test list; the per-cycle reference of st_world checks
// every output during all of them.

    // mixed load: every client works, allocation and frees; fill raises in-use, drain lowers it
    task automatic random_mix(bit fill, int retry);
        for (int c = 0; c < NCL; c++) begin
            p_req[c] = (c == FIN) ? 100 : 30; p_wr[c] = 50; p_retry[c] = retry;
            p_free[c] = (c == FIN) ? (fill ? 25 : 100) : (c == SWP ? 0 : 5);
        end
        p_alloc = fill ? 100 : 30; core_sel = -1; core_bias = 50;
        p_same = 20; p_stale = 10; p_ow = 30; p_cr = 40; p_or = '{60, 30, 30};
    endtask

    task automatic prog_slots();
        int t, k, n0, s;
        int pick [$];
        // P1 first pass to exhaustion: only intake allocates, random cores (B-051, B-055)
        do_reset(); knobs_off(); p_alloc = 100;
        for (t = 0; fresh_ref < SLOTS && t < 8 * SLOTS + 64; t++) cyc();
        run(8);
        `CHECK(fresh_ref == SLOTS && n_take_list == 0, "B-051 the first pass handed out every slot")
        `CHECK(acc_w[MFL] == 0 && acc_r[MFL] == 0, "B-051 the first pass never accesses the free list memory")
        `CHECK(!slot_ok && !pool_ok && guar_ok == '0, "B-055 every slot in use: none")
        n0 = n_busy; run(16);
        `CHECK(n_busy > n0 && !al_v, "B-055 exhausted: BUSY at once, never a wait")
        // P2 FIFO order and noticed carry: FIN frees k random POOL slots with a random final ST word, then they are
        // retaken in free order with their noticed counts (B-051, B-052, B-158). Pool slots, so that every core (all
        // at GUAR when exhausted) may retake them; a freed guaranteed slot goes only to its own core (A-24, P3).
        k = (POOLN < 512) ? POOLN : 512;
        pick = iu_list.find(x) with (st_ref[x][POOLB] == 1'b1);
        pick.shuffle();
        for (int i = 0; i < k; i++) tq_pb(FIN, pick[i]);
        freed_order = {}; taken_order = {}; p_alloc = 0; p_wr[FIN] = 100; p_free[FIN] = 100;
        for (t = 0; n_frees < k && t < 8 * k + 64; t++) cyc();
        `CHECK(n_frees == k, "B-099 every FIN free of an in-use slot took effect")
        p_wr[FIN] = 0; p_free[FIN] = 0; p_alloc = 100; core_sel = -2;
        for (t = 0; taken_order.size() < k && t < 8 * k + 64; t++) cyc();
        `CHECK(taken_order == freed_order, "B-051 free order equals reuse order (FIFO)")
        `CHECK(t <= 2 * k + 8, "B-052 one take per 2 cycles from the free list (design.md 6 slots rate)")
        run(8);
        `CHECK(!slot_ok, "B-055 exhausted again after the reuse")
        // P3 guarantee first, then the pool (B-054, D-034)
        do_reset(); knobs_off(); p_alloc = 100; core_sel = 1;
        for (t = 0; (pool_ok || guar_ok[1]) && t < 4 * SLOTS; t++) cyc();
        run(4);
        `CHECK(core_cnt[1] == GUAR + POOLN && pool_cnt == POOLN && !pool_ok && !guar_ok[1] && guar_ok[0] && slot_ok,
               "B-054 core 1 holds its guarantee and the whole pool")
        n0 = n_busy; run(8);
        `CHECK(n_busy > n0 && core_cnt[1] == GUAR + POOLN, "B-054 a core at GUAR with the pool empty gets none")
        // A-24 effect (D-050): core 1 frees a guaranteed slot while it holds the whole pool; its next IO takes a
        // guaranteed slot again (D-034's all-slots count refused it); the guarantee stays GUAR and the pool full
        s = -1;
        foreach (iu_list[i]) if (s < 0 && ret_ref[iu_list[i]][COREL +: CW] == 1 && !st_ref[iu_list[i]][POOLB]) s = iu_list[i];
        `CHECK(s >= 0, "A-24 core 1 holds guaranteed slots")
        p_alloc = 0; tq_pb(FIN, s); p_free[FIN] = 100;
        for (t = 0; guar_cnt[1] == GUAR && t < 64; t++) cyc();
        p_free[FIN] = 0; run(2);
        `CHECK(guar_ok[1] && !pool_ok && pool_cnt == POOLN && core_cnt[1] == GUAR + POOLN - 1,
               "A-24 a guaranteed free raises guar_ok while the core holds the whole pool")
        p_alloc = 100;
        for (t = 0; guar_cnt[1] < GUAR && t < 64; t++) cyc();
        run(2);
        `CHECK(core_cnt[1] == GUAR + POOLN && guar_cnt[1] == GUAR && st_ref[last_al_slot][POOLB] == 0 &&
               pool_cnt == POOLN && !pool_ok && !guar_ok[1], "A-24 the core's next IO takes a guaranteed slot, pool still full")
        n0 = n_busy; run(8);
        `CHECK(n_busy > n0 && core_cnt[1] == GUAR + POOLN, "A-24 guarantee still GUAR: a core at GUAR with the pool empty gets none")
        core_sel = 0;
        for (t = 0; core_cnt[0] == 0 && t < 64; t++) cyc();
        `CHECK(core_cnt[0] == 1 && st_ref[last_al_slot][POOLB] == 0,
               "B-054 a core under GUAR gets a guaranteed slot while another core has emptied the pool")
        for (t = 0; guar_ok[0] && t < 4 * GUAR + 64; t++) cyc();
        run(4);
        `CHECK(core_cnt[0] == GUAR && !guar_ok[0], "B-054 guar_ok falls at GUAR")
        n0 = n_busy; run(8);
        `CHECK(n_busy > n0 && core_cnt[0] == GUAR, "B-054 a core at GUAR gets none while the pool is empty")
        s = -1;
        foreach (iu_list[i]) if (s < 0 && ret_ref[iu_list[i]][COREL +: CW] == 1 && st_ref[iu_list[i]][POOLB]) s = iu_list[i];
        `CHECK(s >= 0, "B-054 core 1 holds pool slots")
        p_alloc = 0; tq_pb(FIN, s); p_free[FIN] = 100;
        for (t = 0; pool_cnt == POOLN && t < 64; t++) cyc();
        p_free[FIN] = 0; run(2);
        `CHECK(pool_ok && core_cnt[1] == GUAR + POOLN - 1, "B-054 a pool free lowers the pool count")
        p_alloc = 100;
        for (t = 0; core_cnt[0] == GUAR && t < 64; t++) cyc();
        run(2);
        `CHECK(core_cnt[0] == GUAR + 1 && st_ref[last_al_slot][POOLB] == 1 && pool_cnt == POOLN && !pool_ok,
               "B-054 a core at GUAR gets a pool slot (POOL bit set)")
        // P4 random takes and frees with every client (B-051..B-056, B-158), NRAND operations
        do_reset(); knobs_off(); nops = 0;
        for (int seg = 0; nops < NRAND; seg++) begin
            random_mix(seg % 3 != 2, 10);
            run(2000);
        end
        `CHECK(n_take_list > 0 && n_take_fresh > 0 && n_frees > 0 && n_busy > 0, "B-052 B-055 list, fresh and none all seen")
    endtask

    task automatic prog_store();
        int t, n, m, g0, s;
        // S1 normal path: allocation, responder ORDER and CMD reads, FIN free; each memory 1 W + 1 R per IO (B-065)
        do_reset(); knobs_off(); normal = 1; p_alloc = 100; core_sel = -2; p_free[FIN] = 100; nops = 0;
        n = (SLOTS < 1024) ? 4 * SLOTS : 2000;
        for (t = 0; nops < n && t < 16 * n; t++) begin
            if (n_take_list + n_take_fresh >= n) p_alloc = 0;
            cyc();
        end
        run(16);
        `CHECK(nops == n && n_take_list + n_take_fresh == n, "B-065 every IO allocated and freed")
        `CHECK(acc_w[MCMD] == n && acc_r[MCMD] == n, "B-065 CMD 1 write + 1 read per IO")
        `CHECK(acc_w[MRET] == n && acc_r[MRET] == n, "B-065 RET 1 write + 1 read per IO")
        `CHECK(acc_w[MST] == n && acc_r[MST] == n, "B-065 ST 1 write + 1 read per IO")
        `CHECK(acc_w[MORD] == n && acc_r[MORD] == n, "B-065 ORDER 1 write + 1 read per IO")
        `CHECK(acc_w[MFL] == n && acc_r[MFL] == n - int'(u_sl.lcnt_q), "B-065 FL 1 write + 1 read per IO")
        `CHECK(n_take_list > 0, "B-065 the normal path reused freed slots")
        normal = 0;
        // S2 rate: FIN alone gets one op per 2 cycles (B-060)
        knobs_off(); m = 64; g0 = ngnt[FIN];
        for (int i = 0; i < m; i++) tq_pb(FIN, int'($urandom % SLOTS));
        run(2 * m + 1);
        `CHECK(ngnt[FIN] - g0 == m, "B-060 one SUP op per 2 cycles")
        // S3 read after write: an op or a CMD read of a slot in the read cycle after its allocation (B-058)
        raw_int = 1; raw_cmd = 1; p_alloc = 100; core_sel = -2;
        run(40);
        knobs_off(); run(8);
        `CHECK(n_raw_alloc > 0 && n_raw_cmd > 0, "B-058 RET/ST and CMD read right after the allocation write")
        // S4 forwarding: FIN and INT on the same slot back to back, first with ST writes, then with frees (B-060)
        for (int i = 0; i < 8; i++) begin s = iu_list[$urandom % iu_list.size()]; tq_pb(FIN, s); tq_pb(INT, s); end
        p_wr[FIN] = 100; p_wr[INT] = 100;
        run(80);
        `CHECK(n_fwd_st > 0, "B-060 S1 forwards the S3 ST write of the same slot")
        knobs_off();
        for (int i = 0; i < 8; i++) begin s = iu_list[$urandom % iu_list.size()]; tq_pb(FIN, s); tq_pb(INT, s); end
        p_free[FIN] = 100; p_free[INT] = 100;
        run(80);
        `CHECK(n_fwd_fr > 0, "B-060 S1 forwards the S3 free of the same slot")
        // S4b squash: a client alone gets back-to-back grants, retries the older op, squashes the younger one
        for (int c = 0; c < NCL; c++) begin
            knobs_off(); n = n_squash;
            p_req[c] = 100; p_retry[c] = 30; p_wr[c] = 50; p_free[c] = (c == SWP) ? 0 : 10;
            run(400);
            `CHECK(n_squash > n, $sformatf("B-100 B-155 B-156 client %0d squashes its younger op and re-issues both", c))
        end
        // S5 arbitration stress: every client and ORDER reader always requesting, S3 writes against allocation
        knobs_off();
        for (int c = 0; c < NCL; c++) begin p_req[c] = 100; p_wr[c] = 60; p_free[c] = (c == FIN) ? 40 : 3; end
        p_free[SWP] = 0; p_alloc = 100; core_sel = -2; p_or = '{100, 100, 100}; p_cr = 50; p_ow = 50;
        run(4000);
        `CHECK(n_blank > 0 && n_res > 0 && n_lost > 0 && n_ocont > 0, "B-061 B-062 B-063 blank, reserved SWP, allocation loss, ORDER contention")
        for (int c = 0; c < NCL; c++) `CHECK(ngnt[c] > 0, "B-061 every client granted")
        // S6 random with retries and squashes (B-060, B-100, B-155, B-156 store side), NRAND SUP ops
        knobs_off(); nops = 0;
        for (int seg = 0; nops < NRAND; seg++) begin
            random_mix(seg % 3 != 2, 15);
            run(2000);
        end
        `CHECK(n_squash > 0, "B-100 B-155 B-156 a younger op squashed after its client retried the older one")
        `CHECK(n_fwd_st > 0 && n_fwd_fr > 0 && n_raw_alloc > 0, "B-060 forwarding and read after write under random load")
    endtask
