// Programs of the iau2_intake unit tb (included into in_world). Expected values: spec 3a/3e, D-034..D-042,
// design.md B-022..B-050 and section 6, with the layout constants of iau2_defs.vh.
    localparam logic [7:0] F_NOTICE = 8'(1 << IAU2_ST_NOTICE_LSB), F_PARKED = 8'(1 << IAU2_ST_PARKED_LSB);
    localparam logic [7:0] F_OUT = 8'(1 << IAU2_ST_OUT_LSB), F_CB = 8'(1 << IAU2_ST_CB_LSB);
    localparam logic [15:0] S_OPC = IAU2_STATUS_INVALID_OPCODE, S_NS = IAU2_STATUS_INVALID_NAMESPACE_OR_FORMAT;
    localparam logic [15:0] S_FLD = IAU2_STATUS_INVALID_FIELD, S_NNR = IAU2_STATUS_NAMESPACE_NOT_READY;

    function automatic logic [7:0] dns(int d); return u_in.downs[d*8 +: 8]; endfunction   // downs_i[d]
    sd_t es[$];
    int  ek[$];                       // expected outcome: 0 admitted, 1 BAD, 2 BUSY, 3 empty
    logic [15:0] est[$];
    task automatic e(int c, logic [DBW-1:0] d, int k, logic [15:0] st = 16'd0);
        es.push_back(push(c, d)); ek.push_back(k); est.push_back(st);
    endtask
    task automatic e_check(string m);
        logic [SW-1:0] sl;
        for (int i = 0; i < es.size(); i++)
            case (ek[i])
                0: exp_adm(es[i], -1, sl);
                1: exp_rej(es[i], 1'b0, est[i]);
                2: exp_rej(es[i], 1'b1, est[i]);
                default: ;
            endcase
        logs_empty(m);
        es.delete(); ek.delete(); est.delete();
    endtask
    task automatic ann_of(int q, output logic [15:0] v);   // announced of q through the ctl lookup port
        mk_d = q >> QL;
        #1 v = mk_ann[(q % QPD)*QCW +: QCW];
    endtask
    task automatic app_of(int q, output logic [15:0] v);
        mk_d = q >> QL;
        #1 v = mk_app[(q % QPD)*QCW +: QCW];
    endtask
    function automatic logic [RQW-1:0] rqe(int kind, int d, int gen, int slot, int set);
        logic [RQW-1:0] x;
        x = '0;
        x[IAU2_RQ_KIND_LSB +: 2] = kind;
        x[IAU2_RQ_GEN_LSB +: 8]  = gen;
        x[IAU2_RQ_SET_LSB +: 16] = set;
        x[IAU2_RQ_BITS +: DW]    = d;
        x[IAU2_RQ_BITS + DW +: SW] = slot;
        return x;
    endfunction

    // ---- must world --------------------------------------------------------------------------------------------
    task automatic t_rate();                            // B-034, section 6 intake budget, B-033
        sd_t s[1000];
        logic [SW-1:0] sl;
        for (int d = 0; d < 30; d++) attach(d);
        for (int i = 0; i < 1000; i++)
            s[i] = push(0, dsc(IAU2_OP_READ, i % 30, 8, 64'(i) << 3, 64'h1000_0000 + 64'(i) * 4096, 64'h5100_0000 + i));
        idle();
        `CHECK(all.size() == 1000, "B-034 every descriptor of the stream admitted")
        `CHECK(all[999].t - all[0].t == 2 * 999,
               $sformatf("B-034 one admission per 2 cycles sustained over 1,000 descriptors (%0d cycles for 999)",
                         all[999].t - all[0].t))
        `CHECK(all[0].t - ttk[0] >= 2 && all[0].t - ttk[0] <= 3,
               $sformatf("budget: ds accept to allocation write 2 (+a), got %0d", all[0].t - ttk[0]))
        for (int i = 0; i < 1000; i++) exp_adm(s[i], -1, sl);
        `CHECK(fet(0) == 500, "B-033 fetched counts the lines with both halves answered")
    endtask

    task automatic t_rows();                            // B-023..B-029 rows and precedence
        int np0, nb0, nu0, kb, ku;
        maxb[2] = 256;
        shf[3]  = 12;
        attach(31, 256, 9, 1);                          // one of two queues created: gate NEW, up 0
        perr.push_back(58'h777);
        np0 = nptr; nb0 = nbad; nu0 = nbusy;
        e(1, dsc(9, 0, 1), 1, S_OPC);
        e(1, dsc(8'h7F, 0, 1), 1, S_OPC);
        e(1, dsc(8'h88, 0, 1), 1, S_OPC);
        e(1, dsc(8'hFF, 30, 1), 1, S_OPC);                                   // opcode before an unattached drive
        e(1, dsc(IAU2_OP_READ, 30, 1), 1, S_NS);
        e(1, dsc(IAU2_OP_READ, 7'h7F, 65536), 1, S_NS);                      // drive >= NDRIVE, before the count
        e(1, dsc(IAU2_OP_READ, 2, 257), 1, S_FLD);                           // above MAX_BLOCKS
        e(1, dsc(IAU2_OP_READ, 2, 256), 0);
        e(1, dsc(IAU2_OP_WRITE, 3, 513), 1, S_FLD);                          // 513 x 4 KiB above 2 MiB
        e(1, dsc(IAU2_OP_WRITE, 3, 512), 0);
        e(1, dsc(IAU2_OP_WRITE, 3, 4096, 0, 0, 0, IAU2_F_LIST), 0);          // a list is not bound by 2 MiB
        e(1, dsc(IAU2_OP_COMPARE, 2, 300), 1, S_FLD);
        e(1, dsc(IAU2_OP_VERIFY, 2, 60000), 0);                              // not data moving: not checked
        e(1, dsc(IAU2_OP_WRITE_ZEROES, 2, 60000), 0);
        e(1, dsc(IAU2_OP_FLUSH, 2, 1), 0);
        e(1, dsc(IAU2_OP_DSM, 0, 257), 1, S_FLD);                            // more than 256 ranges
        e(1, dsc(IAU2_OP_DSM, 0, 256), 0);
        e(1, dsc(IAU2_OP_PASSTHRU, 0, 1, 0, 64'h1004), 1, S_FLD);            // not 8-byte aligned: no read
        e(1, dsc(IAU2_OP_PASSTHRU, 0, 1, 0, 64'h777 << 6), 1, S_FLD);        // command read fails
        e(1, dsc(IAU2_OP_READ, 31, 1), 2, S_NNR);                            // drive not up
        e(1, dsc(IAU2_OP_READ, 31, 300), 1, S_FLD);                          // field before not ready
        e(1, dsc(IAU2_OP_PASSTHRU, 31, 1, 0, 64'h2002), 1, S_FLD);
        e(1, dsc(IAU2_OP_PASSTHRU, 31, 1, 0, 64'h888 << 6), 2, S_NNR);       // read, then busy
        e(1, dsc(IAU2_OP_NONE, 0, 1), 3);
        e(1, dsc(IAU2_OP_READ, 0, 1), 0);
        kb = 0; ku = 0;
        foreach (ek[i]) begin kb += ek[i] == 1; ku += ek[i] == 2; end
        idle();
        e_check("rows");
        `CHECK(nptr - np0 == 2, "B-046 pass-through lines read only after the BAD checks before them pass")
        `CHECK(nbad - nb0 == kb && nbusy - nu0 == ku, "inc_bad, inc_busy once per rejection")
    endtask

    task automatic t_pt();                              // B-046, B-047 (PT_N 16)
        sd_t a, b, c, f;
        logic [SW-1:0] sa, sb, sf;
        int np0;
        perr.push_back(58'd3001);
        np0 = nptr;
        ptr_p = 60; pt_lat = 6;                         // back-pressure and returns out of order
        a = push(2, dsc(IAU2_OP_PASSTHRU, 0, 1, 64'h99, 64'd1000 << 6, 64'hA1));
        b = push(2, dsc(IAU2_OP_PASSTHRU, 0, 1, 64'h98, (64'd2000 << 6) + 24, 64'hA2));
        c = push(2, dsc(IAU2_OP_PASSTHRU, 0, 1, 64'h97, (64'd3000 << 6) + 56, 64'hA3));   // second line errors
        idle();
        exp_adm(a, 0, sa);
        exp_adm(b, 1, sb);
        exp_rej(c, 1'b0, S_FLD);
        `CHECK(nptr - np0 == 5, "B-046 one line, or two lines when the command crosses a line")
        pt_ridx = 0;
        #1 `CHECK(pt_rdata == mline(1000), "B-046 PT entry := the command, one line")
        pt_ridx = 1;
        #1 `CHECK(pt_rdata == masm(2000, 3), "B-046 PT entry := the command assembled from two lines")
        free_slot_q(sa);
        idle();
        `CHECK(u_in.ptv_q[1:0] == 2'b10, "B-047 a PT entry is released when its slot is freed")
        f = push(2, dsc(IAU2_OP_PASSTHRU, 0, 1, 0, (64'd4000 << 6) + 40, 64'hA4));
        idle();
        exp_adm(f, 0, sf);
        pt_ridx = 0;
        #1 `CHECK(pt_rdata == masm(4000, 5), "B-046 a released entry takes the next command")
        f = push(2, dsc(IAU2_OP_PASSTHRU, 0, 1, 0, (((64'd1 << 29) - 1) << 6) + 16, 64'hA5));   // line + 1 carries
        idle();
        exp_adm(f, 2, sf);
        pt_ridx = 2;
        #1 `CHECK(pt_rdata == masm((58'd1 << 29) - 1, 2), "B-046 the second line address carries into the high bits")
        logs_empty("pt");
        ptr_p = 100; pt_lat = 4;
    endtask

    task automatic t_ctl();                             // B-036, B-041..B-045, B-022, A-13
        sd_t s[$], r, r2, x;
        logic [SW-1:0] sl, sh_sl;
        int nd0, ndn0, nf0;
        // deferral: a full control queue holds only the sending core
        ce_pop_p = 0;
        nf0 = ndefer;
        for (int i = 0; i < 4; i++) s.push_back(push(2, dsc(IAU2_OP_DRIVE_RETRY_ALL, 0, 1, 0, 64'hB0 + i)));
        s.push_back(push(2, dsc(IAU2_OP_DRIVE_GIVEUP_ALL, 0, 1, 0, 64'hB4)));
        cyc(40);
        r = push(3, dsc(IAU2_OP_READ, 1, 1, 0, 0, 64'hC3));
        cyc(40);
        `CHECK(ndefer > nf0 && cel.size() == 4, "B-036 a control descriptor finding the control queue full is deferred")
        `CHECK(all.size() == 1, "A-13 the other cores are served while one is deferred")
        exp_adm(r, -1, sl);
        ce_pop_p = 100;
        idle();
        foreach (s[i]) exp_ce(s[i], IAU2_NONE_SET);
        s.delete();
        // RETRY_ALL, GIVEUP_ALL: n = the fresh set when FRESH, else NONE_SET (B-042)
        qstate(8, 1'b0); qstate(8, 1'b1); qstate(9, 1'b1);             // drive 4 deleted and re-created: FRESH 1
        s.push_back(push(2, dsc(IAU2_OP_DRIVE_RETRY_ALL, 4, 1)));
        s.push_back(push(2, dsc(IAU2_OP_DRIVE_GIVEUP_ALL, 4, 1)));
        s.push_back(push(2, dsc(IAU2_OP_DRIVE_RETRY_ALL, 30, 1)));
        s.push_back(push(2, dsc(IAU2_OP_DRIVE_GIVEUP_ALL, 7'h7F, 1)));
        idle();
        exp_ce(s[0], 1); exp_ce(s[1], 1); exp_ce(s[2], IAU2_NONE_SET); exp_ce(s[3], IAU2_NONE_SET);
        s.delete();
        // DRIVE_DOWN (B-041)
        ndn0 = ndn;
        s.push_back(push(2, dsc(IAU2_OP_DRIVE_DOWN, 6, 1, 64'h1234, 64'hD6)));
        s.push_back(push(2, dsc(IAU2_OP_DRIVE_DOWN, 30, 1, 64'h5678, 64'hD7)));
        idle();
        r = push(3, dsc(IAU2_OP_READ, 6, 1, 0, 0, 64'hC6));
        idle();
        exp_ce(s[0], 1); exp_ce(s[1], 0);              // A-21: n = attached here (6 is, 30 is not), not the lba
        exp_rej(r, 1'b1, S_NNR);
        `CHECK(ndn - ndn0 == 1 && dns(6) == 8'd1 && dns(7) == 8'd0,
               "B-041 DRIVE_DOWN of an attached drive: up := 0 at once, downs_i++, entry pushed")
        s.delete();
        // DETACH (B-033, B-043)
        s.push_back(push(4, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'hE0)));
        s.push_back(push(4, dsc(IAU2_OP_READ, 1, 1, 0, 0, 64'hE1)));
        idle();
        `CHECK(fet(4) == 1, "B-033 a line counts once both halves are answered")
        nd0 = ndet;
        x = push(4, dsc(IAU2_OP_DETACH, 0, 1, 0, 64'hEE));
        void'(push(4, dsc(IAU2_OP_READ, 0, 1)));
        void'(push(4, dsc(IAU2_OP_READ, 1, 1)));
        idle();
        exp_adm(s[0], -1, sl); exp_adm(s[1], -1, sl); exp_ce(x, 0);
        `CHECK(ndet - nd0 == 1 && fet(4) == 0 && !core_act[4],
               "B-043 DETACH: det_taken, fetched := 0, the rest of the line and later descriptors discarded")
        logs_empty("detach");
        act_on[4] = 1'b1; cyc(); act_on[4] = 1'b0; fn[4] = 0; cyc(2);           // registers again
        r = push(4, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'hE5));
        r2 = push(4, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'hE6));
        idle();
        exp_adm(r, -1, sl); exp_adm(r2, -1, sl);
        `CHECK(fet(4) == 1, "B-043 a core registered again is served and counts from 0")
        r = push(4, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'hE7));
        x = push(4, dsc(IAU2_OP_DETACH, 0, 1, 0, 64'hEF));                  // DETACH at half 1
        idle();
        exp_adm(r, -1, sl); exp_ce(x, 0);
        `CHECK(fet(4) == 0, "B-033 a DETACH's line is not counted, also at half 1")
        s.delete();
        // drop_req: a DETACH injected ahead of descriptors (B-045)
        s.push_back(push(5, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'hF0)));
        s.push_back(push(5, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'hF1)));
        idle();
        exp_adm(s[0], -1, sl); exp_adm(s[1], -1, sl);
        nd0 = ndet;
        drop_on[5] = 1'b1; cyc(); drop_on[5] = 1'b0;
        idle();
        exp_inj(5);
        `CHECK(ndet - nd0 == 1 && fet(5) == 0 && !core_act[5] && !drop_req[5],
               "B-045 drop_req: a DETACH entry injected, det_taken, fetched := 0")
        s.delete();
        cet.delete();
        for (int i = 0; i < 60; i++) s.push_back(push(6, dsc(IAU2_OP_READ, i % 2, 1, 0, 0, 64'hF100 + i)));
        cyc(12);
        drop_on[7] = 1'b1; cyc(); drop_on[7] = 1'b0;
        idle();
        `CHECK(cet.size() == 1 && all.size() == 60 && cet[0] < all[59].t,
               "B-045 the injected DETACH goes ahead of a full-rate stream of another core")
        exp_inj(7);
        foreach (s[i]) exp_adm(s[i], -1, sl);
        s.delete();
        // op 0 (B-022): no record, the half counts as answered
        r = push(6, dsc(IAU2_OP_NONE, 0, 1));
        r2 = push(6, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'hF6));
        idle();
        exp_adm(r2, -1, sl);
        sh_sl = sl;
        cops.push_back('{sl, F_NOTICE | F_PARKED, 1'b1, 1'b0});       // a slot with an open notice, for RETRY after SHUTDOWN
        idle();
        logs_empty("op 0");
        `CHECK(fet(6) == 31, "B-022 op 0 is skipped; its half counts as answered")
        // SHUTDOWN (B-044), last: the tile stays shut
        x = push(8, dsc(IAU2_OP_SHUTDOWN, 0, 1, 0, 64'hF8));
        idle();
        exp_ce(x, 0);
        `CHECK(shut && nshv == 1 && dns(0) == 8'd1 && dns(6) == 8'd2 &&
               dns(30) == 8'd0 && dns(31) == 8'd1,
               "B-044 SHUTDOWN: shut := 1, every attached drive up := 0 and downs_i++, entry pushed")
        r = push(9, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'hF9));
        idle();
        exp_rej(r, 1'b1, S_NNR);
        attach(30);                                     // a drive that comes up after SHUTDOWN (gate RUN, up 1)
        r = push(9, dsc(IAU2_OP_READ, 30, 1, 0, 0, 64'hFA));
        idle();
        exp_rej(r, 1'b1, S_NNR);                        // B-028 the tile is shut: BUSY NNR until reset
        attach(0);                                      // drive 0 comes up again after SHUTDOWN (gate RUN, up 1)
        r = push(6, dsc(IAU2_OP_RETRY, 0, 1, sh_sl, 64'hFC));
        idle();
        exp_rej(r, 1'b1, S_NNR, 32'(sh_sl));            // B-038 the tile is shut: RETRY of a slot of an up drive is BUSY NNR
        logs_empty("shutdown");
    endtask

    // ---- mid world -----------------------------------------------------------------------------------------------
    task automatic t_room();                            // B-029 queue room, pick
        sd_t s[6], b, r;
        logic [SW-1:0] sl;
        do_reset(); attach(0); attach(1);
        for (int i = 0; i < 6; i++) s[i] = push(0, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'h100 + i));
        b = push(0, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'h106));
        idle();
        for (int i = 0; i < 6; i++) begin
            `CHECK(all[0].q == i % 2 && all[0].pos == i / 2, "pick: the queue with the most room, ties to the lowest")
            exp_adm(s[i], -1, sl);
        end
        exp_rej(b, 1'b1, 16'd0);                        // B-029: no queue room, a slot is free
        complete(0, 1);
        cyc(10);
        r = push(1, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'h107));
        idle();
        `CHECK(all.size() == 1 && all[0].q == 0 && all[0].pos == 3, "room returns: the IO goes to queue 0, position 3")
        exp_adm(r, -1, sl);
        logs_empty("room");
    endtask

    task automatic t_abort();                           // B-040, B-036 (CANCEL not empty), A-07
        sd_t a0, a1, b1, b2, b3, b4, b5, ab, ab2, ab3, rd, dd;
        logic [SW-1:0] s0, s1, x1, x2, x3, x4, sl;
        logic [15:0] v2, v3, w2, w3;
        logic [63:0] X, Y;
        int ncs0, nf0, np0;
        X = 64'hAB00_0000_0000_000A; Y = 64'h5555;
        do_reset(); attach(0); attach(1);
        a0 = push(0, dsc(IAU2_OP_READ, 1, 1, 0, 0, X));
        a1 = push(0, dsc(IAU2_OP_READ, 1, 1, 0, 0, Y));
        idle(); cyc(10);
        ann_of(2, v2); ann_of(3, v3);
        `CHECK(v2 == 1 && v3 == 1, "setup: one announced entry in each queue of drive 1")
        db_ready = 1'b0;                                // nothing more is announced
        b1 = push(0, dsc(IAU2_OP_READ, 1, 1, 0, 0, X)); idle();
        b2 = push(0, dsc(IAU2_OP_READ, 1, 1, 0, 0, Y)); idle();
        b3 = push(1, dsc(IAU2_OP_READ, 1, 1, 0, 0, X)); idle();
        b4 = push(0, dsc(IAU2_OP_READ, 1, 1, 0, 0, X)); idle();
        exp_adm(a0, -1, s0); exp_adm(a1, -1, s1);
        exp_adm(b1, -1, x1); exp_adm(b2, -1, x2); exp_adm(b3, -1, x3); exp_adm(b4, -1, x4);
        cn_drain = 1'b0; cn_p = 0;                      // CANCEL keeps its entries; its input busy for a while
        ncs0 = ncs; np0 = npeek;
        ab = push(0, dsc(IAU2_OP_ABORT, 1, 1, 0, 64'hAB01, X));
        cyc(150);
        `CHECK(npeek > np0 && u_in.i_v_q, "a matching peek while CANCEL's input is busy peeks the same position again")
        cn_p = 50;
        idle();
        exp_ce(ab, 2);
        `CHECK(cnl.size() == 2 && cnl[0] == x1 && cnl[1] == x4,
               "B-040 (core, cb_arg) slots of the unannounced tails to CANCEL in queue, then position order")
        app_of(2, w2); app_of(3, w3); ann_of(2, v2); ann_of(3, v3);
        `CHECK(w2 == 2 && w3 == 2 && ordm[2*POS + 1] == x3 && ordm[3*POS + 1] == x2 && ncs - ncs0 == QPD,
               "B-040 the other slots keep their order, appended := the new tail")
        `CHECK(v2 == 1 && v3 == 1, "B-040 announced entries are not touched")
        nf0 = ndefer;
        ab2 = push(1, dsc(IAU2_OP_ABORT, 1, 1, 0, 64'hAB02, X));
        cyc(20);
        rd = push(0, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'h777));
        cyc(30);
        `CHECK(ndefer > nf0 && cel.size() == 0 && all.size() == 1,
               "B-036 an ABORT finding CANCEL not empty is deferred; the other core is served")
        exp_adm(rd, -1, sl);
        db_ready = 1'b1; cyc(30);                       // the tails go out first
        cn_drain = 1'b1; cn_p = 100;
        idle();
        exp_ce(ab2, 0);                                 // nothing left unannounced
        `CHECK(cnl.size() == 2, "B-040 an ABORT of announced IOs cancels nothing")
        ab3 = push(0, dsc(IAU2_OP_ABORT, 5, 1, 0, 64'hAB03, X));
        idle();
        exp_ce(ab3, 0);                                 // drive not attached: n = 0, no compaction
        db_ready = 1'b0;                                // drive 1 down with an unannounced IO of (core 0, X)
        b5 = push(0, dsc(IAU2_OP_READ, 1, 1, 0, 0, X)); idle();
        exp_adm(b5, -1, sl);
        dd = push(0, dsc(IAU2_OP_DRIVE_DOWN, 1, 1, 0, 64'hDD1)); idle();
        exp_ce(dd, 1);                                  // A-21: attached
        ab3 = push(0, dsc(IAU2_OP_ABORT, 1, 1, 0, 64'hAB04, X));
        idle();
        exp_ce(ab3, 0);
        `CHECK(cnl.size() == 2, "B-040 an ABORT for a drive that is not up cancels nothing")
        db_ready = 1'b1;
        logs_empty("abort");
    endtask

    task automatic t_abort2();                          // B-040 order of the kept slots, announced read from the next cycle on
        sd_t io[6], ab;
        logic [SW-1:0] sl;
        logic [63:0] X;
        int nk0, nc0;
        X = 64'hAB00_0000_0000_000B;
        nk0 = nab_k2; nc0 = nabchk;
        do_reset(); attach(0); attach(1);
        db_ready = 1'b0;                                // six unannounced IOs of drive 1, three per queue
        for (int i = 0; i < 6; i++) io[i] = push(0, dsc(IAU2_OP_READ, 1, 1, 0, 0, (i == 0 || i == 3) ? X : 64'h6000 + i));
        idle();
        for (int i = 0; i < 6; i++) exp_adm(io[i], -1, sl);
        ab = push(0, dsc(IAU2_OP_ABORT, 1, 1, 0, 0, X));
        idle();
        exp_ce(ab, 2);
        `CHECK(nab_k2 == nk0 + 1 && nabchk == nc0 + 1, "B-040 two or more kept slots per queue: order checked after compaction")
        // a doorbell push landing around the cycle abort_hold rises: announced is read from the next cycle on
        for (int off = 0; off < 4; off++) begin
            do_reset(); attach(0); attach(1);
            db_ready = 1'b0;
            for (int i = 0; i < 6; i++) io[i] = push(0, dsc(IAU2_OP_READ, 1, 1, 0, 0, (i % 3 == 0) ? X : 64'h6100 + i));
            idle();
            for (int i = 0; i < 6; i++) exp_adm(io[i], -1, sl);
            nc0 = nabchk;
            ab = push(0, dsc(IAU2_OP_ABORT, 1, 1, 0, 0, X));
            for (int w = 0; w < 400 && !(u_in.i_v_q && u_in.js_q == 4'd0 && u_in.op == IAU2_OP_ABORT); w++) cyc();
            `CHECK(u_in.i_v_q && u_in.js_q == 4'd0, "setup: the ABORT is in intake")
            cyc(off);
            db_ready = 1'b1;
            idle();
            cel.delete();
            `CHECK(nabchk == nc0 + 1, "B-040 the ABORT compacted once")
        end
        logs_empty("abort2");
    endtask

    task automatic t_retry();                           // B-037..B-039, D-038
        sd_t io[7], r0, r1, r2, r3, r9, r10, r11, dd;
        logic [SW-1:0] sl[7];
        int n0, b0;
        do_reset(); attach(0); attach(1);
        for (int i = 0; i < 6; i++) io[i] = push(0, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'h200 + i));
        io[6] = push(0, dsc(IAU2_OP_READ, 1, 1, 0, 0, 64'h206));
        idle();
        for (int i = 0; i < 7; i++) exp_adm(io[i], -1, sl[i]);
        cops.push_back('{sl[0], F_NOTICE | F_PARKED, 1'b1, 1'b0});    // ERROR notice
        cops.push_back('{sl[1], F_NOTICE | F_PARKED | F_OUT, 1'b1, 1'b0});   // TIMEOUT notice (still at the drive)
        cops.push_back('{sl[2], F_NOTICE | F_CB, 1'b1, 1'b0});        // called back, notice open
        cops.push_back('{sl[3], F_NOTICE | F_PARKED, 1'b1, 1'b0});
        cops.push_back('{sl[4], F_NOTICE | F_PARKED, 1'b1, 1'b0});
        cops.push_back('{sl[6], F_NOTICE | F_PARKED, 1'b1, 1'b0});
        idle();
        n0 = nstale; b0 = nbusy;
        r0 = push(0, dsc(IAU2_OP_RETRY, 0, 1, sl[0], 64'hF0));              // drive 0 full
        r1 = push(0, dsc(IAU2_OP_RETRY, 0, 1, sl[1], 64'hF1));
        r2 = push(0, dsc(IAU2_OP_RETRY, 0, 1, sl[2], 64'hF2));
        r3 = push(0, dsc(IAU2_OP_GIVEUP, 0, 16'h4322, sl[3], 64'hF3));     // status 0x4321
        void'(push(1, dsc(IAU2_OP_RETRY, 0, 1, sl[4])));                   // another core: stale
        void'(push(0, dsc(IAU2_OP_RETRY, 0, 1, sl[5])));                   // no notice: stale
        void'(push(0, dsc(IAU2_OP_RETRY, 0, 1, SLOTS)));                   // slot >= SLOTS: stale
        void'(push(0, dsc(IAU2_OP_RETRY, 0, 1, 12)));                      // not in use: stale
        void'(push(0, dsc(IAU2_OP_GIVEUP, 0, 1, sl[1])));                  // decision taken: stale
        idle();
        exp_rej(r0, 1'b1, 16'd0, 32'(sl[0]));           // B-038 BUSY 0 naming the slot
        exp_ce(r1, sl[1], 1); exp_ce(r2, sl[2], 1); exp_ce(r3, sl[3], 1);
        `CHECK(rel.size() == 0, "B-038, B-039, D-038 no re-append for a timed-out, called-back or given-up slot")
        `CHECK(nstale - n0 == 5 && nbusy - b0 == 1, "B-037 RETRY / GIVEUP of a slot without an open notice: stale++")
        complete(0, 1);
        cyc(10);
        r9 = push(0, dsc(IAU2_OP_RETRY, 0, 1, sl[0], 64'hF9));
        idle();
        exp_ce(r9, sl[0], 1);
        `CHECK(rel.size() == 1 && rel[0].s == sl[0] && rel[0].q == 0 && rel[0].pos == 3,
               "B-038 RETRY of an error-parked slot re-appends it to pick(drive)")
        rel.delete();
        dd = push(1, dsc(IAU2_OP_DRIVE_DOWN, 1, 1, 0, 64'hDD));
        idle();
        exp_ce(dd, 1);
        r10 = push(0, dsc(IAU2_OP_RETRY, 1, 1, sl[6], 64'hFA));
        idle();
        exp_rej(r10, 1'b1, S_NNR, 32'(sl[6]));          // B-038 drive not up: BUSY NNR naming the slot
        cops.push_back('{sl[6], F_CB, 1'b0, 1'b0});
        idle();
        r11 = push(0, dsc(IAU2_OP_RETRY, 1, 1, sl[6], 64'hFB));
        idle();
        exp_ce(r11, sl[6], 1);                          // B-039 a CB slot: accepted whatever the drive
        logs_empty("retry");
    endtask

    task automatic t_rq();                              // B-048
        sd_t io[6], o, bad;
        logic [SW-1:0] sl[6], x;
        do_reset(); attach(0); attach(1);
        for (int i = 0; i < 6; i++) io[i] = push(0, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'h300 + i));
        idle();
        for (int i = 0; i < 6; i++) exp_adm(io[i], -1, sl[i]);
        rqq.push_back(rqe(IAU2_RQK_SLOT, 0, 0, sl[0], 0));
        cyc(30);
        `CHECK(rel.size() == 0 && !u_in.rq_empty, "B-048 a requeue SLOT waits for queue room")
        o = push(1, dsc(IAU2_OP_READ, 1, 1, 0, 0, 64'h306));
        idle();
        exp_adm(o, -1, x);                              // descriptors go on meanwhile
        complete(0, 1);
        cyc(10);
        `CHECK(rel.size() == 1 && rel[0].s == sl[0] && rel[0].q == 0 && rel[0].pos == 3 && u_in.rq_empty,
               "B-048 the SLOT is re-appended once room returns")
        rel.delete();
        rqq.push_back(rqe(IAU2_RQK_SLOT, 0, 5, sl[1], 0));         // gen 5 != downs_i: dropped
        rqq.push_back(rqe(IAU2_RQK_RESET, 1, 0, 0, 16'h0007));
        rqq.push_back(rqe(IAU2_RQK_UP, 1, 0, 0, 0));
        cyc(20);
        `CHECK(rel.size() == 0 && r2l.size() == 2 && r2l[0].d == 1 && r2l[0].set == 16'h0007 && !r2l[0].up &&
               r2l[1].d == 1 && r2l[1].up, "B-048 an old generation is dropped; RESET and UP reach the queue table")
        r2l.delete();
        rj_p = 0;
        bad = push(1, dsc(9, 0, 1));
        cyc(10);
        `CHECK(u_in.i_v_q && u_in.js_q == J_REJ, "setup: intake holds a rejection")
        rqq.push_back(rqe(IAU2_RQK_UP, 0, 0, 0, 0));
        cyc(10);
        `CHECK(r2l.size() == 1 && r2l[0].up && r2l[0].d == 0, "B-048 requeue entries are served while descriptors stall")
        r2l.delete();
        rj_p = 100;
        idle();
        exp_rej(bad, 1'b0, S_OPC);
        qstate(2, 1'b0);                                // drive 1 loses a queue: gate DOWN
        rqq.push_back(rqe(IAU2_RQK_SLOT, 1, 0, sl[2], 0));
        cyc(20);
        `CHECK(rel.size() == 0 && u_in.rq_empty, "B-048 a SLOT is dropped unless its drive's gate is RUN")
        logs_empty("rq");
    endtask

    task automatic t_rqfull();                          // the requeue FIFO fills while SLOT entries wait for queue room
        sd_t io[6];
        logic [SW-1:0] sl[6];
        do_reset(); attach(0); attach(1);
        for (int i = 0; i < 6; i++) io[i] = push(0, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'h400 + i));
        idle();
        for (int i = 0; i < 6; i++) exp_adm(io[i], -1, sl[i]);
        for (int i = 0; i < 6; i++) rqq.push_back(rqe(IAU2_RQK_SLOT, 0, 0, sl[i], 0));
        cyc(30);
        `CHECK(u_in.rq_full && !rq_ready && rqq.size() == 6 - u_in.APP_N && rel.size() == 0,
               "B-048 the requeue FIFO fills (4 entries) and refuses further offers")
        logs_empty("rqfull");
    endtask

    // ---- small world --------------------------------------------------------------------------------------------
    task automatic t_pool();                            // CP-6, B-049, B-029 no slot, A-24 retake
        sd_t a[3], b, c, d2, f;
        logic [SW-1:0] sa[3], sl;
        do_reset(); attach(0);
        for (int i = 0; i < 3; i++) a[i] = push(0, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'h400 + i));
        b = push(0, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'h403));
        idle();
        for (int i = 0; i < 3; i++) exp_adm(a[i], -1, sa[i]);    // POOL 0, 1, 1 checked at the take
        exp_rej(b, 1'b1, 16'd0);                        // at GUAR, the pool used up
        // A-24 (D-050, B-049): core 0 frees its guaranteed slot and keeps both pool slots (the pool stays full); its next IO
        // is admitted with POOL 0 (D-034 counted all 2 slots in use against GUAR 1 and answered BUSY 0)
        free_slot_q(sa[0]);
        idle();
        `CHECK(!pool_ok && guar_ok[0], "A-24 B-054 core 0 below GUAR on non-POOL slots while the pool is full")
        b = push(0, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'h409));
        idle();
        `CHECK(all.size() == 1 && all[0].st[IAU2_ST_POOL_LSB] == 1'b0,
               "A-24 B-049 a core holding pool slots retakes its freed guarantee (admitted, POOL 0)")
        exp_adm(b, -1, sa[0]);
        c = push(1, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'h404));
        idle();
        exp_adm(c, -1, sl);                             // B-049 below GUAR: a guaranteed slot, pool empty
        d2 = push(1, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'h405));
        idle();
        exp_rej(d2, 1'b1, 16'd0);                       // B-029 no slot at all
        free_slot_q(sa[1]);
        idle();
        f = push(1, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'h406));
        idle();
        exp_adm(f, -1, sl);                             // a pool slot returned: core 1 takes it with POOL
        d2 = push(1, dsc(IAU2_OP_DRIVE_DOWN, 0, 1, 0, 64'h407));
        idle();
        exp_ce(d2, 1);
        d2 = push(1, dsc(IAU2_OP_READ, 0, 1, 0, 0, 64'h408));
        idle();
        exp_rej(d2, 1'b1, S_NNR);                       // B-023 order: drive not up (NNR) before no slot (BUSY 0)
        logs_empty("pool");
    endtask

    task automatic t_ptfull();                          // B-029 PT full, B-047 (PT_N 1)
        sd_t p1, p2, p3;
        logic [SW-1:0] s1, s3;
        do_reset(); attach(0);
        p1 = push(0, dsc(IAU2_OP_PASSTHRU, 0, 1, 0, 64'd10 << 6, 64'h501));
        p2 = push(0, dsc(IAU2_OP_PASSTHRU, 0, 1, 0, 64'd20 << 6, 64'h502));
        idle();
        exp_adm(p1, 0, s1);
        exp_rej(p2, 1'b1, 16'd0);                       // B-029 the PT buffer is full
        free_slot_q(s1);
        idle();
        `CHECK(u_in.ptv_q == '0, "B-047 the PT entry is released with its slot")
        p3 = push(0, dsc(IAU2_OP_PASSTHRU, 0, 1, 0, (64'd30 << 6) + 8, 64'h503));
        idle();
        exp_adm(p3, 0, s3);
        pt_ridx = 0;
        #1 `CHECK(pt_rdata == masm(30, 1), "B-046 the command of the new pass-through")
        p1 = push(0, dsc(IAU2_OP_DRIVE_DOWN, 0, 1, 0, 64'h504));
        idle();
        exp_ce(p1, 1);
        p2 = push(0, dsc(IAU2_OP_PASSTHRU, 0, 1, 0, 64'd40 << 6, 64'h505));
        idle();
        exp_rej(p2, 1'b1, S_NNR);                       // B-023 order: drive not up (NNR) before the PT buffer full (BUSY 0)
        logs_empty("ptfull");
    endtask

    // ---- random (mid, small): every outcome checked against the descriptor that caused it -----------------------
    function automatic logic [15:0] bad_of(sd_t s);    // spec precedence for a statically bad descriptor, else 0
        logic [7:0] op;
        int drv, cnt, o;
        logic [63:0] b;
        op = s.d[7:0]; drv = s.d[IAU2_DESC_DRIVE_LSB +: 7]; cnt = s.d[IAU2_DESC_COUNT_LSB +: 16] + 1;
        b = s.d[IAU2_DESC_BUF_LSB +: 64];
        if (op == IAU2_OP_NONE || (op >= IAU2_OP_RETRY && op <= IAU2_OP_SHUTDOWN)) return 16'd0;
        if (op > IAU2_OP_PASSTHRU) return S_OPC;
        if (drv >= ND) return S_NS;                     // every drive below ND is attached here
        if ((op == IAU2_OP_READ || op == IAU2_OP_WRITE || op == IAU2_OP_COMPARE) &&
            (cnt > 65536 || ((s.d[IAU2_DESC_FLAGS_LSB +: 8] & IAU2_F_LIST) == 0 && cnt * 512 > (1 << 21))))
            return S_FLD;
        if (op == IAU2_OP_DSM && cnt > 256) return S_FLD;
        if (op == IAU2_OP_PASSTHRU) begin
            o = b[5:3];
            if (b[2:0] != 0 || is_err(b[63:6]) || (o != 0 && is_err(b[63:6] + 1))) return S_FLD;
        end
        return 16'd0;
    endfunction
    task automatic t_rand(int n);
        sd_t byarg[logic [63:0]];
        logic [63:0] args[$];
        int nab0, nk20, ns0, nempty, nbadx, nrej_bad, nt0, nv0, np0, nd0, nw0, nb0, nu0, npa0;
        logic [15:0] v;
        int ncomp[NQ], ntcs[$], dbh;
        do_reset();
        for (int d = 0; d < ND; d++) attach(d);
        for (int l = 0; l < 64; l++) if (l % 5 == 0) perr.push_back(58'(1000 + l));
        rj_p = 70; ce_pop_p = 15; cn_p = 70; ptr_p = 70; ds_gap = 20; pt_lat = 6;
        foreach (ncomp[q]) ncomp[q] = 0;
        dbh = 0;
        ns0 = nstale; nempty = 0; nbadx = 0; nt0 = ntake; nv0 = nvac; np0 = npeek; nd0 = ndefer; nw0 = nwait;
        nb0 = nbad; nu0 = nbusy; npa0 = nptadm; nab0 = nabchk; nk20 = nab_k2;
        for (int i = 0; i < n; i++) begin
            int c, r, drv, q;
            logic [63:0] arg;
            logic [DBW-1:0] d;
            sd_t s;
            c = $urandom % CORES; r = $urandom % 100; drv = rnd(8) ? ND : $urandom % ND;
            arg = {32'(i), 32'h0BAD0000 + c};
            if (r < 50)
                d = dsc(1 + $urandom % 7, drv, rnd(10) ? 1 + $urandom % 65536 : 1 + $urandom % 16, {$urandom, $urandom},
                        {$urandom, 12'h0}, arg, $urandom % 8, $urandom % 256, $urandom % 65536);
            else if (r < 58)
                d = dsc(IAU2_OP_PASSTHRU, drv, 1, 0, (64'(1000 + $urandom % 64) << 6) + (rnd(15) ? 4 : 8 * ($urandom % 8)), arg);
            else if (r < 63) d = dsc(IAU2_OP_NONE, 0, 1);
            else if (r < 68) begin
                logic [7:0] bo [6] = '{8'h09, 8'h10, 8'h7F, 8'h88, 8'hC0, 8'hFF};
                d = dsc(bo[$urandom % 6], drv, 1, 0, 0, arg);
            end else if (r < 85) begin                  // RETRY / GIVEUP, half of them of a slot given a notice
                int k;
                k = $urandom % (SLOTS + 2);
                if (ntcs.size() != 0 && rnd(50)) begin
                    k = ntcs[$urandom % ntcs.size()];
                    c = own[k];
                end
                d = dsc(rnd(70) ? IAU2_OP_RETRY : IAU2_OP_GIVEUP, drv, 1 + $urandom % 32768, k, $urandom, arg);
            end
            else if (r < 89) begin                      // ABORT of a recent IO's (core, cb_arg)
                logic [63:0] t;
                t = args.size() != 0 ? args[args.size() - 1 - $urandom % (args.size() < 8 ? args.size() : 8)] : arg;
                if (all.size() != 0 && rnd(70)) t = all[all.size() - 1].ret[IAU2_RET_CB_ARG_LSB +: 64];   // newest IO
                c = t[15:0] % CORES;
                d = dsc(IAU2_OP_ABORT, rnd(80) ? byarg[t].d[IAU2_DESC_DRIVE_LSB +: 7] : drv, 1, 0, $urandom, t);
            end
            else if (r < 92) d = dsc(rnd(50) ? IAU2_OP_DRIVE_RETRY_ALL : IAU2_OP_DRIVE_GIVEUP_ALL, drv, 1);
            else d = dsc(IAU2_OP_DSM, drv, 1 + $urandom % 300, 0, 0, arg);
            s = push(c, d);
            if (d[7:0] == IAU2_OP_NONE) nempty++;
            if (bad_of(s) != 0) nbadx++;
            byarg[arg] = s;
            if (r < 50) args.push_back(arg);
            if (rnd(dbh > 0 ? 10 : 45)) begin           // cpl: a free of a slot in use
                int k = $urandom % SLOTS;
                if (iu[k]) free_slot_q(k);
            end
            if (rnd(8)) begin                           // ctl: a notice on a slot in use
                int k = $urandom % SLOTS;
                logic [7:0] o3 [3] = '{F_NOTICE | F_PARKED, F_NOTICE | F_PARKED | F_OUT, F_NOTICE | F_CB};
                if (iu[k]) begin
                    cops.push_back('{k, o3[$urandom % 3], 1'b1, 1'b0});
                    ntcs.push_back(k);
                    if (ntcs.size() > 8) void'(ntcs.pop_front());
                end
            end
            if (rnd(60)) begin                          // a processed CQ entry, never more than announced
                q = $urandom % NQ;
                ann_of(q, v);
                if (16'(ncomp[q]) != v) begin ncomp[q]++; complete(q, v % POS); end
            end
            if (dbh > 0) begin db_ready = 1'b0; dbh--; end   // stretches without announcements (ABORT finds tails)
            else begin db_ready = rnd(80); if (rnd(4)) dbh = 10 + $urandom % 30; end
            cn_drain = rnd(70);
            ce_pop_p = rnd(10) ? 0 : 5;
            cyc($urandom % 3);
        end
        rj_p = 100; ce_pop_p = 100; cn_p = 100; ptr_p = 100; ds_gap = 0; db_ready = 1'b1; cn_drain = 1'b1;
        idle(400000);
        `CHECK(ntake - nt0 == n && nvac - nv0 == n,
               $sformatf("every descriptor taken once and given one outcome (%0d %0d %0d)", ntake - nt0, nvac - nv0, n))
        for (int c = 0; c < CORES; c++) `CHECK(fet(c) == nh1[c], "B-033 fetched = lines with half 1 answered")
        nrej_bad = 0;
        foreach (rjl[i]) begin
            sd_t s;
            logic [63:0] a;
            logic [15:0] bs;
            bit rg;
            a = rjl[i].r[IAU2_REC_CB_ARG_LSB +: 64];
            `CHECK(byarg.exists(a), "a rejection names a descriptor that was sent")
            s = byarg[a];
            bs = bad_of(s);
            rg = s.d[7:0] == IAU2_OP_RETRY;
            if (bs != 0) nrej_bad++;
            `CHECK(rjl[i].c == s.c && rjl[i].r == (bs != 0 ? xrej(s, 1'b0, bs) :
                   xrej(s, 1'b1, 16'd0, rg ? 32'(s.d[IAU2_DESC_LBA_LSB +: 32]) : NONE)),
                   $sformatf("B-023..B-030 rejection of op %h: %h", s.d[7:0], rjl[i].r))
        end
        `CHECK(nrej_bad == nbadx, "B-023 every statically bad descriptor is rejected BAD")
        foreach (all[i]) begin
            sd_t s;
            logic [DBW-1:0] d;
            `CHECK(byarg.exists(all[i].ret[IAU2_RET_CB_ARG_LSB +: 64]), "an allocation names a descriptor that was sent")
            s = byarg[all[i].ret[IAU2_RET_CB_ARG_LSB +: 64]];
            d = s.d;
            `CHECK(bad_of(s) == 0 && d[7:0] >= IAU2_OP_READ && d[7:0] <= IAU2_OP_PASSTHRU &&
                   all[i].cmd[IAU2_CMD_OP_LSB +: 4] == d[3:0] &&
                   all[i].cmd[IAU2_CMD_SLBA_LSB +: 64] == (d[7:0] == IAU2_OP_PASSTHRU ?
                       all[i].cmd[IAU2_CMD_SLBA_LSB +: 64] : d[IAU2_DESC_LBA_LSB +: 64]) &&
                   (d[7:0] != IAU2_OP_PASSTHRU || all[i].cmd[IAU2_CMD_SLBA_LSB +: 64] < PT_N) &&
                   all[i].cmd[IAU2_CMD_BUF_LSB +: 64] == d[IAU2_DESC_BUF_LSB +: 64] &&
                   all[i].cmd[IAU2_CMD_NLB_LSB +: 16] == d[IAU2_DESC_COUNT_LSB +: 16] &&
                   all[i].ret[IAU2_RET_BITS +: CW] == s.c, "B-031, B-032 the allocation of an admitted descriptor")
        end
        `CHECK(all.size() + rjl.size() + cel.size() + (nstale - ns0) + nempty == n,
               "one outcome each: admitted, rejected, control entry, stale or empty")
        $display("t_rand SLOTS=%0d: adm %0d rej %0d (bad %0d busy %0d) ce %0d stale %0d empty %0d cancel %0d reapp %0d pt %0d defer %0d peek-again %0d alloc-wait %0d",
                 SLOTS, all.size(), rjl.size(), nbad - nb0, nbusy - nu0, cel.size(), nstale - ns0, nempty, cnl.size(),
                 rel.size(), nptadm - npa0, ndefer - nd0, npeek - np0, nwait - nw0);
        `CHECK(all.size() > n / 20 && nbad - nb0 > 0 && nbusy - nu0 > 0 && cel.size() > 0 && nstale - ns0 > 0 &&
               nptadm - npa0 > 0 && nwait - nw0 > 0,
               "the random run reached admission, BAD, BUSY, control, stale, PT and allocation waits")
        $display("t_rand SLOTS=%0d: aborts compacted %0d, with 2+ kept and a cancel %0d", SLOTS, nabchk - nab0, nab_k2 - nk20);
        `CHECK(nabchk - nab0 > 0, "B-040 the random run compacted queues (CANCEL, order and tail checked per ABORT)")
        $display("t_rand SLOTS=%0d: ABORT model checked %0d skipped-ambiguous %0d", SLOTS, nabchk, nab_amb);
        `CHECK(nabchk > 4 * nab_amb, "B-040 checked ABORTs dominate the model's ambiguous skips")
        all.delete(); rjl.delete(); cel.delete(); rel.delete(); cnl.delete();
    endtask

    initial begin
        do_reset();
        case (PROG)
            0: begin t_rate(); t_rows(); t_pt(); t_ctl(); end
            1: begin t_room(); t_abort(); t_abort2(); t_retry(); t_rq(); t_rqfull(); t_rand(NRAND); end
            default: begin t_pool(); t_ptfull(); t_rand(NRAND); end
        endcase
        `CHECK(checks > 0, "program ran")
        done = 1'b1;
    end
