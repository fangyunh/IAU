// Programs of the iau2_responder unit tb (included into rs_world). Expected values: spec 3c / 3e, D-036, D-037,
// D-039, design.md B-079..B-093, B-154 and section 6, the golden commands of tests/realcore/test_iau2_core.c:128-150
// and the layout constants of iau2_defs.vh.

    // native SPDK commands (test_iau2_core.c:131-146): nsid 5, lba 0x123456789a, 512 B blocks; cid, psdt, dptr 0
    localparam integer DWB = IAU2_NVC_CDW10_W;                         // one command dword
    localparam integer DPW = IAU2_NVC_PRP1_W + IAU2_NVC_PRP2_W;         // the data pointer (bytes 24-39)
    localparam logic [DWB-1:0] GOLD [7][XW/DWB] = '{
        '{32'h00000002, 32'h00000005, 0, 0, 0, 0, 0, 0, 0, 0, 32'h3456789a, 32'h00000012, 32'hc0000007, 0, 0, 0},
        '{32'h00000001, 32'h00000005, 0, 0, 0, 0, 0, 0, 0, 0, 32'h3456789a, 32'h00000012, 32'h400000ff, 0, 0, 0},
        '{32'h00000005, 32'h00000005, 0, 0, 0, 0, 0, 0, 0, 0, 32'h3456789a, 32'h00000012, 32'h80000000, 0, 0, 0},
        '{32'h00000008, 32'h00000005, 0, 0, 0, 0, 0, 0, 0, 0, 32'h3456789a, 32'h00000012, 32'hc000ffff, 0, 0, 0},
        '{32'h0000000c, 32'h00000005, 0, 0, 0, 0, 0, 0, 0, 0, 32'h3456789a, 32'h00000012, 32'h0000012b, 0, 0, 0},
        '{32'h00000000, 32'h00000005, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        '{32'h00000009, 32'h00000005, 0, 0, 0, 0, 0, 0, 0, 0, 32'h00000002, 32'h00000005, 0, 0, 0, 0}};
    // their descriptors (test_iau2_core.c:1719-1728): op, flags, count, lba, buf
    localparam logic [IAU2_DESC_OP_W-1:0] G_OP [7] = '{IAU2_OP_READ, IAU2_OP_WRITE, IAU2_OP_COMPARE, IAU2_OP_WRITE_ZEROES,
                                          IAU2_OP_VERIFY, IAU2_OP_FLUSH, IAU2_OP_DSM};
    localparam logic [IAU2_DESC_FLAGS_W-1:0] G_FL [7] = '{IAU2_F_FUA | IAU2_F_LIMITED_RETRY, IAU2_F_FUA, IAU2_F_LIMITED_RETRY,
                                          IAU2_F_FUA | IAU2_F_LIMITED_RETRY, 8'd0, IAU2_F_FUA, 8'd0};
    localparam int          G_CNT [7] = '{8, 256, 1, 65536, 300, 9, 3};
    localparam logic [63:0] G_BUF [7] = '{64'h40000200, 64'h40100000, 64'h40200E00, 64'h40300000, 64'h40400000,
                                          64'h40500000, 64'h40600FF0};

    int fpool[$];
    task automatic reset_all();
        rst_n = 1'b0;
        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        fpool.delete();
        for (int s = 0; s < SLOTS; s++) begin fpool.push_back(s); miu[s] = 1'b0; end
        for (int q = 0; q < NQ; q++) begin app[q] = 0; ann[q] = 0; upto[q] = 0; sqh[q] = 0; cmpn[q] = 0; rep[q] = 0; end
        for (int d = 0; d < ND; d++) begin att[d] = 1'b0; nsid[d] = 32'hFFFF_0000 | d; shf[d] = 9; end
        for (int i = 0; i < PT_N; i++) ptm[i] = {16{$urandom}};
        nbad = 0; nbad_x = 0; ncw = 0; ncw_x = 0;
        @(negedge clk);
    endtask
    task automatic attach(int d, logic [IAU2_NVC_NSID_W-1:0] ns, int sh);
        nsid[d] = ns; shf[d] = sh;
        att_v = 1'b1; att_drive = d;
        @(negedge clk);
        att_v = 1'b0;
        for (int k = 0; k < QPD; k++) begin
            qst_v = 1'b1; qst_q = d * QPD + k;
            @(negedge clk);
        end
        qst_v = 1'b0;
        att[d] = 1'b1;
        @(negedge clk);
    endtask
    // intake's allocation of slot s to queue q (CMD, ST drive, ORDER[q][appended mod POS], appended++), write cycle
    task automatic alloc(output int s, input int q, input logic [IAU2_DESC_OP_W-1:0] op,
                         input logic [IAU2_DESC_FLAGS_W-1:0] fl, input logic [IAU2_CMD_SLBA_W-1:0] slba,
                         input logic [IAU2_CMD_BUF_W-1:0] bf, input int cnt, input int nent = 1,
                         input int want = -1);
        int d, pos;
        logic [CMDW-1:0] cm;
        d = q >> QSH; pos = app[q] % POS;
        s = fpool[0];
        foreach (fpool[i]) if (fpool[i] == want) s = want;
        foreach (fpool[i]) if (fpool[i] == s) begin fpool.delete(i); break; end
        cm = '0;
        cm[IAU2_CMD_OP_LSB +: IAU2_CMD_OP_W] = op;
        cm[IAU2_CMD_FLAGS_LSB +: IAU2_CMD_FLAGS_W] = fl;
        cm[IAU2_CMD_SLBA_LSB +: IAU2_CMD_SLBA_W] = slba;
        cm[IAU2_CMD_BUF_LSB +: IAU2_CMD_BUF_W] = bf;
        cm[IAU2_CMD_NLB_LSB +: IAU2_CMD_NLB_W] = cnt - 1;
        cm[IAU2_CMD_NENT_LSB +: IAU2_CMD_NENT_W] = nent - 1;
        `CHECK(C'(app[q] - sqh[q]) < POS - 1 && C'(app[q] - rep[q]) < POS - 1, "tb appends only with queue room")
        while (ph_rd || !al_ready) @(negedge clk);
        al_v = 1'b1; al_slot = s; al_cmd = cm; al_ret = {RETW{1'b0}};
        al_st = {STW{1'b0}}; al_st[IAU2_ST_BITS +: DW] = d;
        ow_v = 1'b1; ow_addr = {q[QW-1:0], pos[PW-1:0]}; ow_slot = s;
        app_v = 1'b1; app_q = q;
        @(negedge clk);
        al_v = 1'b0; ow_v = 1'b0; app_v = 1'b0;
        mc[s] = '{op, fl, slba, bf, IAU2_CMD_NLB_W'(cnt - 1), IAU2_CMD_NENT_W'(nent - 1), d};
        miu[s] = 1'b1;
        ord[q*POS + pos] = s;
        ordw.push_back({q[QW-1:0], pos[PW-1:0]});
        if (ordw.size() > 256) void'(ordw.pop_front());
        app[q] = (app[q] + 1) & CM;
        napp++;
    endtask
    task automatic announce(int q);
        ann_v = 1'b1; ann_q = q;
        @(negedge clk);
        ann_v = 1'b0;
        ann[q] = app[q];
    endtask
    // the SSD completes k announced entries in order (processed CQ entries, then a CQ head report); frees their slots
    task automatic complete(int q, int k, bit fr = 1'b1);
        for (int i = 0; i < k; i++) begin
            `CHECK(C'(ann[q] - sqh[q]) > 0, "tb completes announced entries only")
            cu_v = 1'b1; cu_q = q; cu_sqhd = (sqh[q] + 1) % POS;
            @(negedge clk);
            cu_v = 1'b0;
            @(negedge clk);
            if (fr && miu[ord[q*POS + sqh[q] % POS]]) free(ord[q*POS + sqh[q] % POS]);
            sqh[q] = (sqh[q] + 1) & CM; cmpn[q] = (cmpn[q] + 1) & CM;
        end
        ring_v = 1'b1; ring_q = q;
        @(negedge clk);
        ring_v = 1'b0;
        rep[q] = cmpn[q];
        repeat (3) @(negedge clk);
    endtask
    task automatic free(int s);
        fsl.push_back(s);
        while (fsl.size() != 0 || f_req || f_inf) @(negedge clk);
        repeat (2) @(negedge clk);
        miu[s] = 1'b0;
        fpool.push_back(s);
    endtask
    task automatic drain(string m);
        longint t0;
        t0 = cyc_n;
        while (dqq.size() != 0 || exq.size() != 0 || u_rs.q_v_q || u_rs.a_v_q || u_rs.b_v_q || !u_rs.rqb_empty) begin
            @(negedge clk);
            `CHECK(cyc_n - t0 < 20000, $sformatf("%s: every request answered (%0d beats outstanding)", m, exq.size()))
        end
        repeat (8) @(negedge clk);
        `CHECK(nbad == nbad_x, $sformatf("%s: B-081..B-083 bad_drive_req counts every refusal and drop (%0d of %0d)",
                                         m, nbad, nbad_x))
        `CHECK(ncw == ncw_x, $sformatf("%s: every routed CQ write reached cpl once (%0d of %0d)", m, ncw, ncw_x))
        for (int q = 0; q < NQ; q++)
            `CHECK(u_qt.upto_all[q*C +: C] == C'(upto[q]),
                   $sformatf("%s: B-084 read_upto of queue %0d = %0d, expected %0d", m, q,
                             u_qt.upto_all[q*C +: C], upto[q]))
    endtask
    function automatic logic [IAU2_NVC_PRP2_W-1:0] prp2(logic [XW-1:0] c); return c[IAU2_NVC_PRP2_LSB +: IAU2_NVC_PRP2_W]; endfunction
    function automatic logic [IAU2_NVC_PRP1_W-1:0] prp1(logic [XW-1:0] c); return c[IAU2_NVC_PRP1_LSB +: IAU2_NVC_PRP1_W]; endfunction
    function automatic logic [63:0] la(int s); return IAU2_WIN_LIST + longint'(s) * PGB; endfunction
    // beat cycles of request id: first beat, spacing of all beats
    function automatic longint bt(int id, int bi);
        foreach (btl[i]) if (btl[i].id == id && btl[i].bi == bi) return btl[i].t;
        return -1;
    endfunction

    // ---- must program ---------------------------------------------------------------------------------------------
    task automatic t_golden();     // B-086, B-087, B-088, B-090: the 7 golden commands, cid = slot
        int s [7];
        logic [XW-1:0] mask, g;
        for (int i = 0; i < 7; i++)
            alloc(s[i], 0, G_OP[i], G_FL[i], i == 6 ? 64'hABCDEF05 : 64'h123456789A, G_BUF[i], G_CNT[i]);
        announce(0);
        rcv.delete();
        rd_sq(0, 0, 7, 8'h11);
        drain("golden");
        mask = '1;
        mask[IAU2_NVC_CID_LSB +: IAU2_NVC_CID_W] = '0;
        mask[IAU2_NVC_PRP1_LSB +: DPW] = '0;                            // bytes 24-39: the data pointer
        for (int i = 0; i < 7; i++) begin
            for (int k = 0; k < XW / DWB; k++) g[k*DWB +: DWB] = GOLD[i][k];
            `CHECK(rcv.size() == 7 && (rcv[i] & mask) == g && rcv[i][IAU2_NVC_CID_LSB +: IAU2_NVC_CID_W] == s[i],
                   $sformatf("B-086 golden command %0d (cid = slot %0d): %h", i, s[i], rcv[i]))
        end
        `CHECK(prp1(rcv[0]) == G_BUF[0] && prp2(rcv[0]) == 64'h40001000, "B-090 golden read: two pages")
        `CHECK(prp1(rcv[1]) == G_BUF[1] && prp2(rcv[1]) == la(s[1]), "B-090 golden write: the slot's page list")
        `CHECK(prp1(rcv[2]) == G_BUF[2] && prp2(rcv[2]) == 64'd0, "B-090 golden compare: one page")
        for (int i = 3; i < 6; i++)
            `CHECK(rcv[i][IAU2_NVC_PRP1_LSB +: DPW] == '0, "B-087 write zeroes, verify, flush: no data pointer")
        `CHECK(prp1(rcv[6]) == G_BUF[6] && prp2(rcv[6]) == 64'h40601000, "B-088 golden DSM: ranges over two pages")
    endtask

    int s_3p, s_128, s_128o, s_2m, s_2mo;
    task automatic t_prp();        // B-090, B-092: 4 KiB, 8 KiB, 128 KiB with and without offset, 2 MiB
        int s, id, a0;
        logic [63:0] bf [10] = '{64'h7000_0000, 64'h7000_1200, 64'h7010_0000, 64'h7010_3200, 64'h7020_0000,
                                 64'h7030_0800, 64'h7040_0000, 64'h7060_0100, 64'h7080_0000, 64'h7081_0000};
        int cnt [10] = '{8, 8, 16, 16, 256, 256, 4096, 4096, 1, 2};      // 512 B blocks (drive 0), 4 KiB (drive 1)
        int pg [10] = '{1, 2, 2, 3, 32, 33, 512, 513, 1, 2};
        int sl [10];
        for (int i = 0; i < 10; i++) alloc(sl[i], i < 8 ? 1 : 2, IAU2_OP_READ, 8'd0, 64'h55 + i, bf[i], cnt[i]);
        announce(1); announce(2);
        rcv.delete();
        rd_sq(1, 0, 8, 8'h21);
        rd_sq(2, 0, 2, 8'h22);
        drain("prp");
        for (int i = 0; i < 10; i++)
            `CHECK(prp1(rcv[i]) == bf[i] && prp2(rcv[i]) == (pg[i] == 1 ? 64'd0 : pg[i] == 2 ?
                   (bf[i] / PGB + 1) * PGB : la(sl[i])), $sformatf("B-090 PRP case %0d (%0d pages)", i, pg[i]))
        s_3p = sl[3]; s_128 = sl[4]; s_128o = sl[5]; s_2m = sl[6]; s_2mo = sl[7];
        // the page lists: entries = page(buf) + (first + i + 1) x 4 KiB, one beat (8 entries) per cycle
        dp_force = 1'b1; dp_val = 1'b1;
        @(negedge clk);
        rcv.delete(); btl.delete();
        rd_ls(s_3p, 0, 2, 8'h31);
        drain("list 3p");
        `CHECK(rcv[0][EB-1:0] == 64'h7010_4000 && rcv[0][2*EB-1:EB] == 64'h7010_5000 && rcv[0][XW-1:2*EB] == '0,
               "B-092 3-page list: page(buf) + 1, + 2 pages, bytes past dq_len 0")
        id = nid;
        rd_ls(s_2m, 0, 511, 8'h32);                                     // 2 MiB aligned: 511 entries, 64 beats
        rd_ls(s_2mo, 0, 512, 8'h33);                                    // 2 MiB at an offset: 512 entries
        rd_ls(s_128o, 30, 2, 8'h34);
        rd_ls(s_128, 0, 31, 8'h35);
        drain("list 2m");
        a0 = bt(id, 0);
        for (int b = 1; b < 64; b++)
            `CHECK(bt(id, b) == a0 + b, "B-092 page-list beats one per cycle")
        `CHECK(hs.exists(id) && a0 - hs[id] >= 5 && a0 - hs[id] <= 6,
               $sformatf("section 6 page-list read: dq to first beat 5 (+a) cycles, got %0d", a0 - hs[id]))
        dp_force = 1'b0;
    endtask

    task automatic t_sgl_dsm();    // B-087, B-088, B-089
        int s [8];
        alloc(s[0], 3, IAU2_OP_READ, IAU2_F_LIST | IAU2_F_FUA, 64'h99, 64'h5000_0040, 8, 6);
        alloc(s[1], 3, IAU2_OP_WRITE, IAU2_F_LIST, 64'h98, 64'h5000_0080, 8, 1);
        alloc(s[2], 3, IAU2_OP_COMPARE, IAU2_F_LIST | IAU2_F_LIMITED_RETRY, 64'h97, 64'h5000_00C0, 1, 65536);
        alloc(s[3], 3, IAU2_OP_DSM, IAU2_F_LIST, 64'hFFFF_FFFF_FFFF_FFF2, 64'h5100_0000, 256);   // 4 KiB: one page
        alloc(s[4], 3, IAU2_OP_DSM, 8'd0, 64'h7, 64'h5100_0010, 256);                           // two pages
        alloc(s[5], 3, IAU2_OP_WRITE_ZEROES, IAU2_F_LIST, 64'h96, 64'h5200_0000, 9, 3);
        alloc(s[6], 3, IAU2_OP_VERIFY, IAU2_F_LIST, 64'h95, 64'h5300_0000, 9, 3);
        alloc(s[7], 3, IAU2_OP_FLUSH, IAU2_F_LIST | IAU2_F_FUA | IAU2_F_LIMITED_RETRY, 64'h94, 64'h5400_0000, 9, 3);
        announce(3);
        rcv.delete();
        rd_sq(3, 0, 8, 8'h41);
        drain("sgl dsm");
        for (int i = 0; i < 3; i++)
            `CHECK(rcv[i][IAU2_NVC_PSDT_LSB +: IAU2_NVC_PSDT_W] == IAU2_PSDT_SGL_MPTR_CONTIG &&
                   prp1(rcv[i]) == mc[s[i]].bf &&
                   rcv[i][IAU2_NVC_SGL_LEN_LSB +: IAU2_NVC_SGL_LEN_W] == (mc[s[i]].nent + 1) * IAU2_SGL_DESC_BYTES &&
                   rcv[i][IAU2_NVC_SGL_TYPE_LSB +: IAU2_NVC_SGL_TYPE_W] == IAU2_SGLT_LAST_SEGMENT &&
                   rcv[i][IAU2_NVC_SGL_SUBTYPE_LSB +: IAU2_NVC_SGL_SUBTYPE_W] == '0,
                   "B-089 LIST: psdt 1, SGL Last Segment at buf, length 16 x (nent + 1)")
        `CHECK(rcv[3][IAU2_NVC_PSDT_LSB +: IAU2_NVC_PSDT_W] == IAU2_PSDT_PRP &&
               rcv[3][IAU2_NVC_CDW10_LSB +: IAU2_NVC_CDW10_W] == 255 && rcv[3][IAU2_NVC_CDW11_LSB +: IAU2_NVC_CDW11_W] == 2 &&
               rcv[3][IAU2_NVC_CDW12_LSB +: IAU2_NVC_CDW12_W] == 0 && prp2(rcv[3]) == 0,
               "B-088 DSM: cdw10 = ranges - 1, cdw11 = slba & 7, 4 KiB of ranges in one page (LIST ignored)")
        `CHECK(rcv[4][IAU2_NVC_CDW11_LSB +: IAU2_NVC_CDW11_W] == 7 && prp2(rcv[4]) == 64'h5100_1000, "B-088 DSM over two pages")
        for (int i = 5; i < 8; i++)
            `CHECK(rcv[i][IAU2_NVC_PSDT_LSB +: IAU2_NVC_PSDT_W] == IAU2_PSDT_PRP && rcv[i][IAU2_NVC_PRP1_LSB +: DPW] == '0,
                   "B-087 write zeroes, verify, flush: no data pointer, LIST not used")
        `CHECK(rcv[7][IAU2_NVC_CDW10_LSB +: IAU2_NVC_CDW10_W + IAU2_NVC_CDW11_W + IAU2_NVC_CDW12_W] == '0,
               "B-087 flush: opcode, cid, nsid only")
    endtask

    task automatic t_pt();         // B-091: the stored 64 bytes with cid replaced, also for a reused slot
        int s [3], f;
        for (int i = 0; i < 3; i++) begin
            ptm[i][IAU2_NVC_CID_LSB +: IAU2_NVC_CID_W] = 16'hBEEF;
            alloc(s[i], 0, IAU2_OP_PASSTHRU, 8'd0, i, 64'h6000_0000 + 64 * i, 1);
        end
        announce(0);
        f = s[1];
        rcv.delete();
        rd_sq(0, app[0] - 3, 3, 8'h51);
        drain("pt");
        complete(0, ann[0] - sqh[0]);                                   // frees every slot of queue 0 so far
        alloc(s[0], 0, IAU2_OP_PASSTHRU, 8'd0, 2, 64'h6000_1000, 1, 1, f);
        `CHECK(s[0] == f, "tb reuses the freed slot")
        announce(0);
        rd_sq(0, app[0] - 1, 1, 8'h52);
        drain("pt reuse");
        `CHECK(rcv[3][IAU2_NVC_CID_LSB +: IAU2_NVC_CID_W] == s[0], "B-091 a reused slot's pass-through has its cid")
    endtask

    task automatic t_announce();   // B-084, B-093: entries beyond announced come back zero; read_upto advances
        int s, p;
        p = app[2];
        for (int i = 0; i < 5; i++) alloc(s, 2, IAU2_OP_WRITE, 8'd0, i, 64'h4000 * i, 1);
        announce(2);
        for (int i = 0; i < 3; i++) alloc(s, 2, IAU2_OP_READ, 8'd0, i, 64'h8000 * i, 1);
        rcv.delete();
        rd_sq(2, p, 8, 8'h61);                                          // 5 built, 3 zero
        rd_sq(2, p + 5, 3, 8'h62);                                      // nothing announced: zero, read_upto stays
        rd_sq(2, p, 2, 8'h63);                                          // already read: zero
        drain("announce");
        for (int i = 0; i < 8; i++) `CHECK((rcv[i] != '0) == (i < 5), "B-084 only announced positions are built")
        `CHECK(upto[2] == p + 5, "B-084 read_upto += 1 + the largest built offset")
        announce(2);
        rd_sq(2, p + 6, 2, 8'h64);                                      // offsets 1, 2 built: read_upto + 3
        rd_sq(2, p + 5, 1, 8'h65);                                      // behind the new mark: zero
        drain("announce 2");
        for (int i = 8; i < 13; i++) `CHECK(rcv[i] == '0, "B-084 unannounced or already read: zero")
        `CHECK(upto[2] == p + 8 && rcv[13] != '0 && rcv[14] != '0 && rcv[15] == '0, "B-084 a gap read moves past it")
        complete(2, ann[2] - sqh[2]);
    endtask

    task automatic t_end();        // B-081: never past the queue end; a read at the end
        rd_sq(2, POS - 2, 2, 8'h71);
        rd_sq(2, POS - 1, 1, 8'h72);
        rd_sq(2, POS - 1, 2, 8'h73);                                    // refused
        rd_sq(2, POS - 13, 14, 8'h74);                                  // refused
        drain("end");
    endtask

    task automatic t_bounds();     // B-080..B-083, B-154 (refused reads one error beat each, writes dropped)
        int id;
        rd_sq(NQ, 0, 1, 8'h81, NQ >> QSH);                              // q >= NQ (inside the window)
        rd_sq(NQ, 0, 1, 8'h8C, 0);                                      // q >= NQ whose low bits name queue 0, src 0
        rd_sq(4, 0, 1, 8'h82);                                          // drive 2 not attached
        rd_sq(0, 0, 1, 8'h83, 1);                                       // dq_src != drive(q)
        rd(sq_a(0, 0) + 8, 64, 0, 8'h84, id);                           // not 64-byte aligned
        rd(sq_a(0, 0), 100, 0, 8'h85, id);                              // len not a multiple of 64
        rd(sq_a(0, 0), 0, 0, 8'h86, id);                                // len 0 (outside the face contract)
        rd(cq_a(0, 0), 64, 0, 8'h87, id);                               // a CQ-region read
        rd(64'd0, 64, 0, 8'h88, id);                                    // no region
        rd(IAU2_WIN_SQ - 64, 64, 0, 8'h89, id);
        rd(IAU2_WIN_END, 64, 0, 8'h8A, id);
        rd(IAU2_WIN_END - 8, 8, 0, 8'h8B, id);                          // slot 32,767 >= SLOTS
        wr(sq_a(0, 0), 16, 0, {4{$urandom}});                           // SQ, LIST, none-region writes
        wr(ls_a(0, 0), 16, 0, {4{$urandom}});
        wr(IAU2_WIN_END, 16, 0, {4{$urandom}});
        wr(cq_a(0, 3), 8, 0, {4{$urandom}});                            // len != 16
        wr(cq_a(0, 3), 16, 1, {4{$urandom}});                           // dq_src != drive(q)
        wr(cq_a(NQ, 3), 16, NQ >> QSH, {4{$urandom}});                  // q >= NQ
        wr(cq_a(NQ, 3), 16, 0, {4{$urandom}});                          // q >= NQ whose low bits name queue 0
        wr(cq_a(5, 3), 16, 2, {4{$urandom}});                           // drive not attached
        for (int i = 0; i < 6; i++) wr(cq_a(i % 4, i), 16, (i % 4) >> QSH, {4{$urandom}});   // routed
        cw_p = 50;
        drain("bounds");
        cw_p = 100;
    endtask

    task automatic t_list();       // B-082: page-list refusals
        int s, f, id;
        alloc(s, 1, IAU2_OP_READ, 8'd0, 1, 64'h7100_0000, 64);
        alloc(f, 1, IAU2_OP_READ, 8'd0, 2, 64'h7200_0000, 64);
        free(f);                                                        // not in use any more
        rd_ls(f, 0, 1, 8'h91);
        rd_ls(s, 0, 1, 8'h92, 1);                                       // ST.drive != dq_src
        rd_ls(s, 0, 1, 8'h93, ND);                                      // dq_src >= NDRIVE
        rd_ls(SLOTS, 0, 1, 8'h94, 0);                                   // slot >= SLOTS
        rd_ls(s, LPN - 1, 2, 8'h95);                                    // first + n > 512
        rd(ls_a(s, 0) + 4, 8, 0, 8'h96, id);                            // not 8-byte aligned
        rd(ls_a(s, 0), 12, 0, 8'h97, id);                               // len not a multiple of 8
        rd_ls(s, LPN - 1, 1, 8'h98);                                    // the last entry: fine
        rd_ls(s, 3, 17, 8'h99);                                         // 3 beats, the last with one entry
        drain("list bounds");
    endtask

    task automatic t_stream();     // B-085, section 6: 64 entries at one per 2 cycles, latency 4 (+a)
        int s, id0, id1, p;
        dp_force = 1'b1; dp_val = 1'b1;
        p = app[0];
        for (int i = 0; i < 64; i++) alloc(s, 0, IAU2_OP_READ, IAU2_F_FUA, 1000 + i, 64'h9000_0000 + 4096 * i, 8);
        announce(0);
        btl.delete();
        id0 = nid;
        rd_sq(0, p % POS, 64, 8'hA1);                                   // one read of 4 KiB
        drain("stream 64");
        for (int b = 1; b < 64; b++) `CHECK(bt(id0, b) == bt(id0, b - 1) + 2, "B-085 one command per 2 cycles")
        `CHECK(bt(id0, 0) - hs[id0] >= 4 && bt(id0, 0) - hs[id0] <= 5,
               $sformatf("section 6 drive fetch: dq to first beat 4 (+a) cycles, got %0d", bt(id0, 0) - hs[id0]))
        complete(0, ann[0] - sqh[0]);
        p = app[0];
        for (int i = 0; i < 64; i++) alloc(s, 0, IAU2_OP_WRITE, 8'd0, 2000 + i, 64'hA000_0000 + 4096 * i, 8);
        announce(0);
        btl.delete();
        id1 = nid;
        for (int i = 0; i < 64; i++) rd_sq(0, (p + i) % POS, 1, i);  // 64 one-entry reads back to back
        drain("stream 64 x 1");
        for (int i = 1; i < 64; i++)
            `CHECK(bt(id1 + i, 0) == bt(id1 + i - 1, 0) + 2, "B-085 one-entry reads at one command per 2 cycles")
        complete(0, ann[0] - sqh[0]);
        dp_force = 1'b0;
    endtask

    task automatic t_buffer();     // B-079: 16-entry buffer, arrival order; CQ writes pass it
        int n0, s;
        dp_force = 1'b1; dp_val = 1'b0;                                 // the drive takes no beat
        for (int i = 0; i < 5; i++) rd_sq(1, 100 + i, 1, 8'hB0 + i);
        repeat (12) @(negedge clk);
        n0 = ncw;
        wr(cq_a(1, 7), 16, 0, {4{$urandom}});
        repeat (4) @(negedge clk);
        `CHECK(ncw == n0 + 1 && !u_rs.rqb_empty, "B-079 a CQ write passes the buffered reads")
        for (int i = 0; i < 20; i++) rd_sq(1, 120 + i, 1, 8'hC0 + i);
        repeat (40) @(negedge clk);
        `CHECK(u_rs.rqb_full && u_rs.u_rqb.count == u_rs.RQB_N && dq_valid && !dq_write && !dq_ready,
               "B-079 reads wait once the 16-entry buffer is full")
        dp_val = 1'b1;
        drain("buffer");
        dp_force = 1'b0;
    endtask

    task automatic t_contend();    // arb_sup (PLR against INT / CTL) and arb_ord_r under load, back-pressure
        int s;
        sup_load = 60; ord_load = 60; dp_p = 70; dq_gap = 20;
        for (int r = 0; r < 4; r++) begin
            int p;
            p = app[3];
            for (int i = 0; i < 6; i++) alloc(s, 3, IAU2_OP_READ, 8'd0, i, 64'h3000_0000 + 64'h1_0000 * i + 512 * r, 64);
            announce(3);
            rd_sq(3, p % POS, 3, 8'hD0);
            rd_ls(s, 0, 9, 8'hD1);
            rd_sq(3, (p + 3) % POS, 3, 8'hD2);
            rd_ls(ord[3*POS + p % POS], 2, 4, 8'hD3);
            drain("contend");
            complete(3, ann[3] - sqh[3]);
        end
        sup_load = 0; ord_load = 0; dp_p = 100; dq_gap = 0;
    endtask

    // A-17: the reset form (DRIVE_DOWN, completion-side reset, requeue RESET, UP) of drive 0 lands at cycle o after the
    // take cycle of an SQ read of queue 0 (take = cycle 0; o < 0: no reset, measures the last-issue cycle lst, where
    // ru_v is sent). A reset in cycles 0 .. lst-1 drops the read_upto write; in the last-issue cycle ru_v is sent and
    // the qtable's rst2 priority zeroes read_upto; later it zeroes the written value. read_upto ends 0 in every case.
    task automatic t_rst2_one(input int o, inout int lst);
        int s, p, n0, c, nE, seen;
        reset_all();
        if (PROG == 0) begin attach(0, 32'd5, 9); attach(1, 32'd3, 12); end
        else attach(0, 32'hA5A5_0001, 12);
        dp_force = 1'b1; dp_val = 1'b1;
        nE = (POS - 1 < 16) ? POS - 1 : 16;
        p = app[0];
        for (int i = 0; i < nE; i++) alloc(s, 0, IAU2_OP_READ, 8'd0, 3000 + i, 64'hB000_0000 + 4096 * i, 8);
        announce(0);
        n0 = nru;
        rd_sq(0, p % POS, nE, 8'hE1);                                   // beats from the values sampled at the decode
        c = 0;
        while (!u_rs.take && c < 200) begin @(negedge clk); c++; end
        `CHECK(u_rs.take, "tb: the SQ read was taken (bounded wait)")
        seen = -1;
        for (c = 0; c < 200 && (c <= o + 1 || u_rs.q_v_q || c == 0); c++) begin
            if (u_rs.ru_v) seen = c;
            if (o >= 0) begin
                dn_v  = (c == ((o >= 2) ? o - 2 : 0)); dn_d = 0;
                qr_v  = (c == ((o >= 1) ? o - 1 : 0)); qr_d = 0;
                rst2_v = (c == o); rst2_d = 0;
                upq_v = (c == o + 1); upq_d = 0;
                if (c == o) `CHECK(u_rs.q_v_q == (o >= 1 && o <= lst), "tb: rst2 lands inside or outside the read as swept")
            end
            @(negedge clk);
        end
        dn_v = 1'b0; qr_v = 1'b0; rst2_v = 1'b0; upq_v = 1'b0;
        `CHECK(!u_rs.q_v_q, "tb: the read finished issuing (bounded)")
        if (o < 0) begin
            lst = seen;
            `CHECK(lst >= 1, "tb: the read issued in a cycle after its take")
        end else begin
            for (int q = 0; q < NQ; q++) begin app[q] = 0; ann[q] = 0; upto[q] = 0; sqh[q] = 0; cmpn[q] = 0; rep[q] = 0; end
        end
        drain("reset sweep");
        if (o >= 0) begin
            `CHECK(u_qt.upto_all[0 +: C] == 0 && u_qt.upto_all[C +: C] == 0, "A-17 read_upto of drive 0 is 0 after the reset form")
            `CHECK(nru == n0 + ((o >= lst) ? 1 : 0),
                   $sformatf("A-17 read_upto write count: rst2 at +%0d, last issue at +%0d, writes %0d", o, lst, nru - n0))
        end else
            `CHECK(nru == n0 + 1, "tb: the unreset read writes read_upto once")
        dp_force = 1'b0;
    endtask
    task automatic t_rst2();
        int lst, nsw;
        lst = -1; nsw = 0;
        t_rst2_one(-1, lst);
        `CHECK(lst >= ((PROG == 0) ? 8 : 2), "tb: the swept read issues over several cycles")
        for (int o = 0; o <= lst + 2; o++) begin t_rst2_one(o, lst); nsw++; end
        `CHECK(nsw == lst + 3, "A-17 every offset from the take cycle to last issue + 2 swept")
        reset_all();
        if (PROG == 0) begin attach(0, 32'd5, 9); attach(1, 32'd3, 12); end
        else attach(0, 32'hA5A5_0001, 12);
    endtask

    // ---- random (both builds): allocations, announces, reads of every kind, writes, back-pressure ----------------
    function automatic int rq_pick();           // mostly a queue of an attached drive
        int q;
        for (int t = 0; t < 8; t++) begin
            q = $urandom % NQ;
            if (att[q >> QSH]) return q;
        end
        return rnd(80) ? 0 : q;
    endfunction
    task automatic t_random(int nb);
        for (int b = 0; b < nb; b++) begin
            int k, s, id;
            rcv.delete(); btl.delete(); hs.delete(); fb.delete();
            dp_p = rnd(30) ? 40 + $urandom % 60 : 100;
            cw_p = rnd(30) ? 50 : 100;
            dq_gap = rnd(30) ? $urandom % 50 : 0;
            sup_load = rnd(20) ? 40 : 0;
            ord_load = rnd(20) ? 40 : 0;
            k = $urandom % 9;
            for (int i = 0; i < k; i++) begin
                int q;
                logic [IAU2_DESC_OP_W-1:0] op;
                logic [IAU2_CMD_BUF_W-1:0] bf;
                q = rq_pick();
                if (!att[q >> QSH]) continue;
                if (C'(app[q] - sqh[q]) >= POS - 1 || C'(app[q] - rep[q]) >= POS - 1) begin
                    if (ann[q] == sqh[q]) announce(q);
                    complete(q, C'(ann[q] - sqh[q]));
                end
                if (fpool.size() == 0) continue;
                op = rnd(10) ? IAU2_OP_PASSTHRU : 1 + $urandom % 7;
                bf = rnd(50) ? {$urandom, $urandom} : {$urandom, $urandom} & ~64'hFFF;
                alloc(s, q, op, $urandom % 8, op == IAU2_OP_PASSTHRU ? $urandom % PT_N : {$urandom, $urandom}, bf,
                      rnd(50) ? 1 + $urandom % 16 : 1 + $urandom % 65536, 1 + $urandom % 65536);
            end
            for (int q = 0; q < NQ; q++) if (att[q >> QSH] && rnd(60)) announce(q);
            k = 1 + $urandom % 6;
            for (int i = 0; i < k; i++) begin
                int q, pos, r;
                q = rnd(90) ? rq_pick() : $urandom % NQ;
                r = $urandom % 100;
                if (r < 45) begin                                       // around read_upto
                    pos = (upto[q] + int'($urandom % 6) - 2 + POS) % POS;
                    rd_sq(q, pos, 1 + $urandom % (POS - pos < 8 ? POS - pos : 8), $urandom, rnd(90) ? -1 : $urandom % ND);
                end else if (r < 55) rd_sq(q, $urandom % POS, 1 + $urandom % 8, $urandom);
                else if (r < 75) begin
                    s = rnd(80) ? ord[q*POS + $urandom % POS] : $urandom % SLOTS;
                    if (s >= 0 && s < SLOTS)
                        rd_ls(s, $urandom % LPN, 1 + $urandom % 24, $urandom, rnd(90) ? -1 : $urandom % (ND + 1));
                end else if (r < 85) begin
                    logic [63:0] a;
                    case ($urandom % 4)
                        0: a = {$urandom, $urandom};
                        1: a = IAU2_WIN_SQ - 64'h800 + $urandom % 64'h1000;
                        2: a = IAU2_WIN_SQ + {$urandom, $urandom} % (IAU2_WIN_END - IAU2_WIN_SQ);
                        default: a = IAU2_WIN_END - 64'h800 + $urandom % 64'h1000;
                    endcase
                    if (rnd(50)) a = a & ~64'h3F;
                    rd(a, rnd(50) ? 64 * (1 + $urandom % 4) : 8 * (1 + $urandom % 16), $urandom % ND, $urandom, id);
                end
                else wr(cq_a(q, $urandom % POS), rnd(90) ? 16 : 8 * ($urandom % 4), rnd(90) ? q >> QSH : $urandom % ND,
                        {4{$urandom}});
            end
            drain($sformatf("random batch %0d", b));
            for (int q = 0; q < NQ; q++)
                if (att[q >> QSH] && C'(ann[q] - sqh[q]) != 0 && rnd(40)) complete(q, 1 + $urandom % C'(ann[q] - sqh[q]));
        end
        dp_p = 100; cw_p = 100; dq_gap = 0; sup_load = 0; ord_load = 0;
    endtask

    // small build: positions and the 16-bit counters wrap (more than 65,536 entries through queue 0)
    task automatic t_wrap(int n);
        int s, p;
        for (int i = 0; i < n; i++) begin
            p = app[0];
            for (int j = 0; j < POS - 1; j++) alloc(s, 0, 1 + $urandom % 7, $urandom % 8, {$urandom, $urandom},
                                                   {$urandom, $urandom}, 1 + $urandom % 64, 1 + $urandom % 8);
            announce(0);
            rcv.delete(); btl.delete(); hs.delete(); fb.delete();
            rd_sq(0, p % POS, POS - p % POS, $urandom);
            if (p % POS > 1) rd_sq(0, 0, p % POS - 1, $urandom);
            drain("wrap");
            complete(0, POS - 1);
        end
    endtask

    initial begin
        reset_all();
        if (PROG == 0) begin
            attach(0, 32'd5, 9);
            attach(1, 32'd3, 12);
            t_golden();
            t_prp();
            t_sgl_dsm();
            t_pt();
            t_announce();
            t_end();
            t_bounds();
            t_list();
            t_stream();
            t_buffer();
            t_contend();
            t_rst2();
            t_random(NRAND);
            `CHECK(npl_s2 > 20, "the page-list path ran")
        end else begin
            attach(0, 32'hA5A5_0001, 12);
            t_rst2();
            t_random(NRAND);
            for (int q = 0; q < NQ; q++) begin
                if (ann[q] != app[q]) announce(q);
                if (ann[q] != sqh[q]) complete(q, C'(ann[q] - sqh[q]));
            end
            t_wrap(70000 / (POS - 1));
            `CHECK(napp > 65536 + POS, "the 16-bit queue counters and read_upto wrapped")
        end
        $display("rs_world PROG %0d: beats %0d (built %0d, list %0d, error %0d), CQ writes routed %0d, refusals and drops %0d, PLR ops %0d, appends %0d; waits: dp %0d, ORDER %0d, PLR %0d, buffer full %0d cycles",
                 PROG, nbeat, nbuilt, nlbeat, nerr, ncw, nbad, npl_s2, napp, nstall, nowait, nplwait, nfull);
        // a short run fails: every kind of beat, wait and refusal was seen in volume
        `CHECK(nbuilt > 1000 && nerr > 50 && nstall > 100 && nbad > 50 && (PROG == 1 || nlbeat > 140 && ncw > 50 &&
               nowait > 5 && nplwait > 5 && nfull > 10), "the tb exercised every path")
        done = 1'b1;
    end
