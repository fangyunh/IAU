// Shared world of the iau2_qtable and iau2_doorbell unit tbs (plan Task 8): iau2_regs (real: drive configuration,
// ATTACH and queue STATE events, doorbell addresses), iau2_qtable and iau2_doorbell wired as in the tile; tb models
// of intake (pick and appends, ABORT compaction with abort_hold, DRIVE_DOWN, requeue RESET and UP, SHUTDOWN),
// responder (read_upto, sqr lookups), cpl (processed CQ entries, cpl_busy), ctl (completion-side reset, mk lookups)
// and the db face (db_ready). A reference model written from design.md (sections 3, 6; B-066..B-078), D-035, D-038
// and D-039 predicts every output each cycle: before the edge pick, every lookup, the doorbell grant, address, value
// and push events (inputs as presented); after the edge every counter, room, pend, STATE bit and drive word.
// Register addresses are design.md section 2 literals. A cycle: at the negedge check the registered outputs; the
// program drives the inputs (pick read at +1); at +3 predict and check the combinational outputs and compute the
// next reference state; commit it at the posedge.
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */
`define QCHK(c, m, i) begin checks = checks + 1; if (!(c)) $fatal(1, "CHECK FAIL %s [%0d] (%m)", m, i); end
module qd_world #(
    parameter integer NQ    = 64,
    parameter integer QPD   = 2,
    parameter integer POS   = 512,
    parameter integer MODE  = 0,        // 0: qtable program, 1: doorbell program
    parameter integer NRAND = 20000,    // random cycles
    parameter integer NWRAP = 0         // IOs streamed through one queue (16-bit counter wrap)
) (
    input logic clk
);
    `include "iau2_defs.vh"
    localparam integer C = IAU2_QCW, RAW = IAU2_REG_ADDR_W;       // queue counter width, register address width
    localparam integer ND = NQ / QPD;
    localparam integer QW = (NQ > 1) ? $clog2(NQ) : 1, DW = (ND > 1) ? $clog2(ND) : 1, PW = $clog2(POS);
    localparam integer THR = (POS / 2 < 64) ? POS / 2 : 64;         // D-038
    localparam int NEW = 0, RUN = 1, DOWN = 2, FRESH = 3;           // design.md section 3 gate encoding
    localparam int A_DRV = 'h0800, A_Q = 'h1000;                    // design.md section 2

    integer checks;
    logic   done;
    int unsigned nrand;

    // ---- DUT ports --------------------------------------------------------------------------------------------
    logic rst_n = 1'b0;
    logic rg_valid = 1'b0, rg_write = 1'b0, rg_ready, rgr_valid;
    logic [RAW-1:0] rg_addr = '0;
    logic [7:0]  rg_be = 8'd0;
    logic [63:0] rg_wdata = 64'd0, rgr_data, db_evt_cnt, dba_sq, dba_cq, db_addr;
    logic [1:0]  core_act, drop_req;
    logic [2*58-1:0] core_desc_line, core_rec_line;
    logic        reg_evt_v, db_evt_v, att_v, qst_v, qst_create;
    logic [0:0]  reg_evt_core, db_evt_core;
    logic        det_taken_v = 1'b0, det_done_v = 1'b0, rd_err_v = 1'b0;
    logic [0:0]  det_taken_core = 1'b0, det_done_core = 1'b0, rd_err_core = 1'b0;
    logic [ND*32-1:0] drv_nsid;
    logic [ND*5-1:0]  drv_shift;
    logic [ND*17-1:0] drv_maxb;
    logic [ND*2-1:0]  drv_queues, drv_up, drv_gate;
    logic [ND*C-1:0] drv_fresh;
    logic [DW-1:0] att_drive;
    logic [QW-1:0] qst_q, dba_q, db_q, ann_q, ring_q, pick_q;
    logic [NQ-1:0] q_state, sq_pend, cq_pend;
    logic [NQ-1:0] cpl_busy = '0;
    logic [ND-1:0] drv_att;
    logic [ND-1:0] abort_hold = '0;
    logic [31:0] tick_cyc, db_data;
    logic [C-1:0] hold_cyc, sqr_ann, sqr_upto;
    logic [11:0] cnt_inc = 12'd0;
    logic q_inc = 1'b0, q_dec = 1'b0, shut = 1'b0;
    logic [DW-1:0] pick_d = '0, cmp_d = '0, dn_d = '0, rst2_d = '0, upq_d = '0, qr_d = '0, mk_d = '0;
    logic pick_ok, ann_v, ring_v, db_valid;
    logic db_ready = 1'b0;
    logic app_v = 1'b0, cmpset_v = 1'b0, dn_v = 1'b0, rst2_v = 1'b0, upq_v = 1'b0, shut_v = 1'b0;
    logic ru_v = 1'b0, cu_v = 1'b0, cu_ok = 1'b0, cu_stray = 1'b0, qr_v = 1'b0;
    logic [QW-1:0] app_q = '0, cmpset_q = '0, sqr_q = '0, ru_q = '0, cu_q = '0;
    logic [C-1:0] cmpset_val = '0, rst2_set = '0, ru_val = '0;
    logic [PW-1:0] pick_pos, db_tail, db_head;
    logic [PW-1:0] cu_sqhd = '0;
    logic [QPD*C-1:0] cmp_ann, cmp_app, mk_ann, mk_app;

    iau2_regs #(.CORES(2), .NQ(NQ), .QPD(QPD), .DESC_LINES(2), .REC_LINES(8)) u_rg (.*);
    iau2_qtable #(.NQ(NQ), .QPD(QPD), .POS(POS)) u_qt (.*);
    iau2_doorbell #(.NQ(NQ), .POS(POS)) u_db (.*);

    // ---- reference state --------------------------------------------------------------------------------------
    logic [C-1:0] r_app [NQ], r_ann [NQ], r_upto [NQ], r_sqh [NQ], r_cmp [NQ], r_rung [NQ], r_str [NQ], r_rep [NQ];
    bit          r_sqp [NQ], r_cqp [NQ], r_qs [NQ], r_att [ND];
    int          r_up [ND], r_gate [ND], r_nq [ND], r_ptr;
    logic [C-1:0] r_fresh [ND];
    logic [63:0] r_sqa [NQ], r_cqa [NQ];
    // staged next state (computed before the edge, committed at it)
    logic [C-1:0] s_app [NQ], s_ann [NQ], s_upto [NQ], s_sqh [NQ], s_cmp [NQ], s_rung [NQ], s_str [NQ], s_rep [NQ];
    bit          s_sqp [NQ], s_cqp [NQ], s_qs [NQ], s_att [ND];
    int          s_up [ND], s_gate [ND], s_ptr;
    logic [C-1:0] s_fresh [ND];
    bit          mon_on = 1'b0, rg_acc = 1'b0;
    bit          pc_v = 1'b0, pc_ok, pc_st, sc_v, sc_ok, sc_st;       // the processed CQ entry of the last cycle
    int          pc_q, pc_hd, sc_q, sc_hd;                            // (applied one cycle later), and this one's
    longint      cyc_n = 0;
    int          pl_g [$], pl_d [$];                              // push log: request index (q or NQ + q), value
    logic [RAW-1:0] rgq_a [$];
    logic [63:0] rgq_v [$];

    function automatic int room(int q);                           // B-067
        logic [RAW-1:0] a, b;
        a = r_app[q] - r_sqh[q];
        b = r_app[q] - r_rep[q];
        if (a >= POS - 1 || b >= POS - 1) return 0;
        return POS - 1 - int'((a > b) ? a : b);
    endfunction
    function automatic int pick_ref(int d);                       // B-068
        int best = 0, bq = -1;
        for (int i = 0; i < r_nq[d] && i < QPD; i++)
            if (room(d * QPD + i) > best) begin best = room(d * QPD + i); bq = d * QPD + i; end
        return bq;
    endfunction
    function automatic bit reqb(int i);
        return (i < NQ) ? r_sqp[i] : r_cqp[i - NQ];
    endfunction
    function automatic int grant_ref();                            // B-076: first pending at or after the pointer
        for (int k = 0; k < 2 * NQ; k++) if (reqb((r_ptr + k) % (2 * NQ))) return (r_ptr + k) % (2 * NQ);
        return -1;
    endfunction
    function automatic int outst(int q);                           // commands at the drive: announced - non-stray
        return int'(C'(r_ann[q] - (r_cmp[q] - r_str[q])));
    endfunction

    // registered outputs and internal words after the edge
    task automatic check_regs();
        for (int q = 0; q < NQ; q++) begin
            `QCHK(u_qt.app_all[C*q +: C] == r_app[q] && u_qt.ann_all[C*q +: C] == r_ann[q] &&
                  u_qt.upto_all[C*q +: C] == r_upto[q] && u_qt.sqh_all[C*q +: C] == r_sqh[q] &&
                  u_qt.cmp_all[C*q +: C] == r_cmp[q] && u_qt.rung_all[C*q +: C] == r_rung[q] &&
                  u_qt.ccmd_all[C*q +: C] == C'(r_cmp[q] - r_str[q]) && u_qt.rep_all[C*q +: C] == r_rep[q],
                  "B-066/B-069/B-072 queue counters", q)
            `QCHK(u_qt.room_all[PW*q +: PW] == room(q), "B-067 room", q)
            `QCHK(sq_pend[q] == r_sqp[q] && cq_pend[q] == r_cqp[q], "B-074/B-075/B-077 pends", q)
            `QCHK(q_state[q] == r_qs[q], "B-070 queue STATE", q)
        end
        for (int d = 0; d < ND; d++)
            `QCHK(drv_att[d] == r_att[d] && drv_up[2*d +: 2] == r_up[d] && drv_gate[2*d +: 2] == r_gate[d] &&
                  drv_fresh[C*d +: C] == r_fresh[d], "B-070 drive attached, up, gate, fresh", d)
    endtask

    // combinational outputs (inputs as presented) and the next state of this edge
    task automatic check_comb_and_stage();
        int p, g, q;
        bit cq, push;
        p = pick_ref(pick_d);
        `CHECK(pick_ok == (p >= 0), "B-068 pick_ok")
        if (p >= 0) `CHECK(pick_q == p && pick_pos == r_app[p] % POS, "B-068 pick_q, pick_pos")
        `CHECK(sqr_ann == r_ann[sqr_q] && sqr_upto == r_upto[sqr_q], "sqr lookup")
        for (int i = 0; i < QPD; i++) begin
            `CHECK(cmp_ann[C*i +: C] == r_ann[cmp_d*QPD + i] && cmp_app[C*i +: C] == r_app[cmp_d*QPD + i], "cmp lookup")
            `CHECK(mk_ann[C*i +: C] == r_ann[mk_d*QPD + i] && mk_app[C*i +: C] == r_app[mk_d*QPD + i], "mk lookup")
        end
        g = grant_ref();
        `CHECK(db_valid == (g >= 0), "B-076 db_valid")
        q = (g >= 0) ? g % NQ : 0;
        cq = g >= NQ;
        push = g >= 0 && db_ready;
        if (g >= 0) begin
            `CHECK(db_q == q && dba_q == q, "B-076 round-robin grant")
            `CHECK(db_addr == (cq ? r_cqa[q] : r_sqa[q]), "B-074/B-075 doorbell address")
            `CHECK(db_data == (cq ? r_cmp[q] % POS : r_app[q] % POS), "B-074/B-075 doorbell value")
        end
        `CHECK(ann_v == (push && !cq) && ring_v == (push && cq) && (!push || (ann_q == q && ring_q == q)), "push events")
        if (push) begin pl_g.push_back(g); pl_d.push_back(db_data); end
        rg_acc = rg_valid && rg_ready;

        // ---- next state: queues (B-066, B-069, B-072, B-074, B-075) ----
        for (int i = 0; i < NQ; i++) begin
            int d = i / QPD, dd;
            s_app[i] = r_app[i]; s_ann[i] = r_ann[i]; s_upto[i] = r_upto[i]; s_sqh[i] = r_sqh[i];
            s_cmp[i] = r_cmp[i]; s_rung[i] = r_rung[i]; s_str[i] = r_str[i]; s_rep[i] = r_rep[i];
            if (rst2_v && rst2_d == d) begin s_app[i] = 0; s_ann[i] = 0; end
            else begin
                if (cmpset_v && cmpset_q == i) s_app[i] = cmpset_val;
                else if (app_v && app_q == i) s_app[i] = r_app[i] + 1;
                if (push && !cq && q == i) s_ann[i] = r_app[i];
            end
            if (qr_v && qr_d == d) begin
                s_upto[i] = 0; s_sqh[i] = 0; s_cmp[i] = 0; s_rung[i] = 0; s_str[i] = 0; s_rep[i] = 0;
            end else begin
                if (ru_v && ru_q == i) s_upto[i] = ru_val;
                if (pc_v && pc_q == i) begin
                    s_cmp[i] = r_cmp[i] + 1;
                    if (pc_st) s_str[i] = r_str[i] + 1;
                    dd = (pc_hd - int'(r_sqh[i])) & (POS - 1);
                    if (pc_ok && dd != 0 && $signed(C'(r_ann[i] - r_sqh[i] - dd)) >= 0) s_sqh[i] = r_sqh[i] + dd;
                end
                if (push && cq && q == i) begin s_rung[i] = r_cmp[i]; s_rep[i] = r_cmp[i] - r_str[i]; end
            end
            if (rst2_v && rst2_d == d) s_upto[i] = 0;   // A-17: the RESET zeroes read_upto too, over a same-cycle write
        end
        // ---- next state: drives (design.md section 3; down events win) ----
        for (int d = 0; d < ND; d++) begin
            bit att = att_v && att_drive == d, cre = 0, del = 0, all = 1;
            s_att[d] = r_att[d] || att; s_up[d] = r_up[d]; s_gate[d] = r_gate[d]; s_fresh[d] = r_fresh[d];
            for (int i = 0; i < QPD; i++) s_qs[d*QPD + i] = r_qs[d*QPD + i];
            if (qst_v && qst_q / QPD == d) begin cre = qst_create; del = !qst_create; end
            if (att) begin s_up[d] = 0; s_gate[d] = NEW; s_fresh[d] = 0; end
            if (del) begin
                for (int i = 0; i < QPD; i++) s_qs[d*QPD + i] = 0;
                if (r_gate[d] != NEW) s_gate[d] = DOWN;
            end else if (cre) begin
                s_qs[qst_q] = 1;
                for (int i = 0; i < r_nq[d]; i++) all = all && s_qs[d*QPD + i];
                if (all && r_gate[d] == NEW) begin s_gate[d] = RUN; s_up[d] = 1; end
                if (all && r_gate[d] == DOWN) begin s_gate[d] = FRESH; s_fresh[d] = r_fresh[d] + 1; end
            end
            if (rst2_v && rst2_d == d) begin
                if (r_gate[d] == FRESH && r_fresh[d] == rst2_set && !del && !(cre && all)) s_gate[d] = RUN;
                if (s_gate[d] == RUN) s_up[d] = 2;
            end
            if (upq_v && upq_d == d && r_gate[d] == RUN) s_up[d] = 1;
            if (att || del || (dn_v && dn_d == d) || shut_v) s_up[d] = 0;
        end
        for (int i = 0; i < NQ; i++) begin
            int d = i / QPD;
            logic [C-1:0] cd = s_cmp[i] - s_rung[i];
            s_sqp[i] = (s_up[d] == 1 || s_up[d] == 2) && !abort_hold[d] && s_app[i] != s_ann[i];
            s_cqp[i] = s_gate[d] == RUN && (cd >= THR || (cd != 0 && !cpl_busy[i]));
        end
        s_ptr = push ? (g + 1) % (2 * NQ) : r_ptr;
        sc_v = cu_v; sc_q = cu_q; sc_ok = cu_ok; sc_st = cu_stray; sc_hd = cu_sqhd;
    endtask

    task automatic commit();
        r_app = s_app; r_ann = s_ann; r_upto = s_upto; r_sqh = s_sqh; r_cmp = s_cmp; r_rung = s_rung;
        r_str = s_str; r_rep = s_rep; r_sqp = s_sqp; r_cqp = s_cqp; r_qs = s_qs; r_att = s_att;
        r_up = s_up; r_gate = s_gate; r_fresh = s_fresh; r_ptr = s_ptr;
        pc_v = sc_v; pc_q = sc_q; pc_ok = sc_ok; pc_st = sc_st; pc_hd = sc_hd;
    endtask

    always @(negedge clk) begin
        if (mon_on) check_regs();
        #3;
        if (mon_on) check_comb_and_stage();
        else rg_acc = rg_valid && rg_ready;
        @(posedge clk);
        if (mon_on) commit();
        cyc_n++;
    end

    // ---- program helpers ----------------------------------------------------------------------------------------
    task automatic cyc();   // end the cycle: the inputs set since the last negedge are taken at this posedge
        @(negedge clk);
        if (rg_acc) begin void'(rgq_a.pop_front()); void'(rgq_v.pop_front()); end
        {app_v, cmpset_v, dn_v, rst2_v, upq_v, shut_v, ru_v, cu_v, qr_v} = '0;
        rg_valid = rgq_a.size() != 0;
        rg_write = 1'b1;
        rg_be    = 8'hFF;
        if (rg_valid) begin rg_addr = rgq_a[0]; rg_wdata = rgq_v[0]; end
        sqr_q = $urandom_range(0, NQ - 1);
        cmp_d = $urandom_range(0, ND - 1);
        mk_d  = $urandom_range(0, ND - 1);
        pick_d = $urandom_range(0, ND - 1);
    endtask
    task automatic idle(int n);
        repeat (n) cyc();
    endtask
    task automatic rgw(int a, logic [63:0] v);
        rgq_a.push_back(RAW'(a)); rgq_v.push_back(v);
    endtask
    task automatic rg_drain();   // every queued write accepted and its event applied
        while (rgq_a.size() != 0) cyc();
        idle(2);
    endtask
    task automatic qstate(int q, bit c);
        rgw(A_Q + 32*q + 16, {63'd0, c});
        rg_drain();
    endtask
    task automatic bring_up(int d);   // ATTACH, then STATE = 1 for each queue: NEW -> RUN, up 1
        rgw(A_DRV + 32*d + 24, 64'd1);
        rg_drain();
        for (int i = 0; i < r_nq[d]; i++) qstate(d*QPD + i, 1'b1);
    endtask
    task automatic app(int q);
        app_v = 1'b1; app_q = q;
        cyc();
    endtask
    task automatic app_pick(int d, output int q);   // intake: append to pick(d) when it has one
        pick_d = d;
        #1 q = pick_ok ? int'(pick_q) : -1;
        if (q >= 0) begin app_v = 1'b1; app_q = pick_q; end
        cyc();
    endtask
    task automatic cpl(int q, bit ok, bit stray, int sqhd);   // one entry per 2 cycles (cpl's rate, the contract)
        cu_v = 1'b1; cu_q = q; cu_ok = ok; cu_stray = stray; cu_sqhd = sqhd;
        idle(2);
    endtask
    task automatic db_drain();
        db_ready = 1'b1;
        for (int i = 0; i < 4 * NQ + 8 && db_valid; i++) cyc();
        `CHECK(!db_valid, "B-076 doorbells drain under db_ready")
    endtask
    function automatic int pushes(int g0, int from);   // pushes of request g0 in the log from index from on
        int n = 0;
        for (int i = from; i < pl_g.size(); i++) n += (pl_g[i] == g0);
        return n;
    endfunction
    task automatic lit_drive(int d, int gate, int up, string m);
        `CHECK(drv_gate[2*d +: 2] == gate && drv_up[2*d +: 2] == up, m)
    endtask

    // ---- directed programs ------------------------------------------------------------------------------------
    task automatic setup();   // monitor off: drive configuration (QUEUES 1 for drive 1) and every queue address
        for (int d = 0; d < ND; d++) begin
            r_nq[d] = (ND > 1 && d == 1) ? 1 : QPD;
            rgw(A_DRV + 32*d, {32'd0, $urandom});
            rgw(A_DRV + 32*d + 8, 64'($urandom_range(1, 65536)));
            rgw(A_DRV + 32*d + 16, 64'((r_nq[d] << 8) | 9));
        end
        for (int q = 0; q < NQ; q++) begin
            r_sqa[q] = {$urandom, $urandom};
            r_cqa[q] = {$urandom, $urandom};
            rgw(A_Q + 32*q, r_sqa[q]);
            rgw(A_Q + 32*q + 8, r_cqa[q]);
        end
        rg_drain();
        for (int q = 0; q < NQ; q++) begin
            r_app[q] = 0; r_ann[q] = 0; r_upto[q] = 0; r_sqh[q] = 0; r_cmp[q] = 0; r_rung[q] = 0; r_str[q] = 0;
            r_rep[q] = 0; r_sqp[q] = 0; r_cqp[q] = 0; r_qs[q] = 0;
        end
        for (int d = 0; d < ND; d++) begin r_att[d] = 0; r_up[d] = 0; r_gate[d] = NEW; r_fresh[d] = 0; end
        r_ptr = 0;
        mon_on = 1'b1;
        cyc();
    endtask

    task automatic prog_qtable();
        int q, n, k, last;
        // B-070, B-071: attach gives NEW, up 0; a delete in NEW keeps NEW; RUN with up 1 only once all queues exist
        rgw(A_DRV + 24, 64'd1);
        rg_drain();
        lit_drive(0, NEW, 0, "B-070 attach: NEW, up 0");
        `CHECK(drv_att[0] && drv_fresh[C-1:0] == C'(0), "B-070 attach: attached, fresh 0")
        qstate(0, 1'b1);
        lit_drive(0, NEW, 0, "B-071 one of two queues created: NEW, up 0");
        qstate(0, 1'b0);
        lit_drive(0, NEW, 0, "B-070 delete in NEW stays NEW");
        `CHECK(q_state[QPD-1:0] == '0, "B-070 delete clears the drive's STATE bits")
        for (int d = 0; d < ND - (ND > 2); d++) begin
            bring_up(d);
            lit_drive(d, RUN, 1, "B-071 all queues created: RUN, up 1");
        end
        // B-067, B-068: ties to the lowest; most room; none when full
        pick_d = 0;
        #1 `CHECK(pick_ok && pick_q == 0 && pick_pos == 0 && u_qt.room_all[PW-1:0] == POS - 1, "B-068 tie: lowest, room POS-1")
        for (int i = 0; i < 4; i++) begin
            app_pick(0, q);
            `CHECK(q == i % 2, "B-068 most room, ties to the lowest")
        end
        n = 4;
        do begin app_pick(0, q); n += (q >= 0); end while (q >= 0);
        `CHECK(n == 2 * (POS - 1) && u_qt.room_all[2*PW-1:0] == '0, "B-067 a queue holds POS-1 commands")
        if (ND > 1) begin   // drive 1 has QUEUES = 1: its second queue is never picked
            n = 0;
            do begin app_pick(1, q); n += (q >= 0); `CHECK(q < 0 || q == QPD, "B-068 only queues below QUEUES") end
            while (q >= 0);
            q = QPD + 1;
            `CHECK(n == POS - 1 && u_qt.room_all[PW*q +: PW] == POS - 1, "B-068 none although queue 1 of drive 1 has room")
        end
        last = pl_g.size();
        db_drain();
        `CHECK(pushes(0, last) == 1 && pushes(1, last) == 1 && pl_d[last] == POS - 1, "B-074 one doorbell covers all appends")
        // B-067 with a lagging CQ head (D-035 correction): sq_head moves, cq_reported does not until the report
        k = THR - 1;
        cpl_busy[0] = 1'b1;
        for (int i = 1; i <= k; i++) cpl(0, 1'b1, 1'b0, i);
        idle(2);
        `CHECK(u_qt.sqh_all[C-1:0] == k && u_qt.room_all[PW-1:0] == 0 && !cq_pend[0], "B-067 room held by the lagging CQ head")
        cpl_busy[0] = 1'b0;
        idle(3);
        `CHECK(u_qt.rep_all[C-1:0] == k && u_qt.room_all[PW-1:0] == k && pl_d[pl_d.size()-1] == k % POS,
               "B-075 idle report; B-067 room = k after it")
        // B-069 on queue 1 (announced POS-1, head 0); valid entries dropped by a decision (cu_ok, counted as strays)
        // so the small build's 3 commands are not exceeded
        cpl(1, 1'b1, 1'b1, 0);      idle(1); `CHECK(u_qt.sqh_all[2*C-1:C] == 0, "B-069 d = 0: no move")
        cpl(1, 1'b1, 1'b1, 2);      idle(1); `CHECK(u_qt.sqh_all[2*C-1:C] == 2, "B-069 move by d")
        cpl(1, 1'b1, 1'b1, 1);      idle(1); `CHECK(u_qt.sqh_all[2*C-1:C] == 2, "B-069 stale sqhd (behind): no move")
        cpl(1, 1'b0, 1'b1, 3);      idle(1); `CHECK(u_qt.sqh_all[2*C-1:C] == 2, "B-069 stray: sqhd not taken")
        cpl(1, 1'b1, 1'b1, POS-1);  idle(1); `CHECK(u_qt.sqh_all[2*C-1:C] == POS - 1, "B-069 move up to announced")
        cpl(1, 1'b1, 1'b1, 0);      idle(1); `CHECK(u_qt.sqh_all[2*C-1:C] == POS - 1, "B-069 beyond announced: no move")
        // B-067 a CQ head ahead of appended gives no room (only an SSD completing more than it was given; drive down)
        dn_v = 1'b1; dn_d = 0; cyc();
        lit_drive(0, RUN, 0, "B-070 DRIVE_DOWN: up 0, gate stays RUN");
        n = int'(C'(r_app[0] - (r_cmp[0] - r_str[0]))) + 2;
        for (int i = 0; i < n; i++) cpl(0, 1'b1, 1'b0, int'(r_sqh[0]));
        idle(3);
        `CHECK(u_qt.rep_all[C-1:0] == C'(r_app[0] + 2) && u_qt.room_all[PW-1:0] == 0, "B-067 head ahead of appended: no room")
        // B-072: completion-side reset (ctl), then the requeue RESET of a RUN drive: up 2, then UP: up 1
        qr_v = 1'b1; qr_d = 0; cyc();
        idle(1);
        for (int i = 0; i < QPD; i++)
            `CHECK(u_qt.upto_all[C*i +: C] == 0 && u_qt.sqh_all[C*i +: C] == 0 && u_qt.cmp_all[C*i +: C] == 0 &&
                   u_qt.rung_all[C*i +: C] == 0 && u_qt.ccmd_all[C*i +: C] == 0 && u_qt.rep_all[C*i +: C] == 0 &&
                   u_qt.app_all[C*i +: C] == POS - 1, "B-072 completion-side reset keeps appended")
        // A-17: a read issued before the completion-side reset writes read_upto after it; the RESET zeroes it again,
        // also over a read_upto write in its own cycle
        ru_v = 1'b1; ru_q = 0; ru_val = C'(5); cyc();
        `CHECK(u_qt.upto_all[C-1:0] == C'(5), "tb: a stale read_upto write lands between the two resets")
        rst2_v = 1'b1; rst2_d = 0; rst2_set = C'(7); ru_v = 1'b1; ru_q = 1; ru_val = C'(9); cyc();
        `CHECK(u_qt.app_all[31:0] == 0 && u_qt.ann_all[31:0] == 0, "B-072 requeue RESET: appended = announced = 0")
        `CHECK(u_qt.upto_all[31:0] == 0, "B-072, A-17 requeue RESET: read_upto = 0, also over a same-cycle write")
        lit_drive(0, RUN, 2, "B-070 RESET of a RUN drive: up 2");
        upq_v = 1'b1; upq_d = 0; cyc();
        lit_drive(0, RUN, 1, "B-070 requeue UP: up 1");
        // B-070 delete, re-create (DOWN, FRESH, fresh++), RESET with a wrong and the right set, UP
        qstate(0, 1'b0);
        lit_drive(0, DOWN, 0, "B-070 delete: DOWN, up 0 at once");
        `CHECK(q_state[QPD-1:0] == '0, "B-070 delete clears every STATE bit of the drive")
        upq_v = 1'b1; upq_d = 0; cyc();
        lit_drive(0, DOWN, 0, "B-070 UP of a DOWN drive: nothing");
        qstate(0, 1'b1);
        lit_drive(0, DOWN, 0, "B-070 partial re-create stays DOWN");
        qstate(1, 1'b1);
        lit_drive(0, FRESH, 0, "B-070 every queue re-created: FRESH");
        upq_v = 1'b1; upq_d = 0; cyc();
        lit_drive(0, FRESH, 0, "B-070 UP of a FRESH drive: nothing");
        `CHECK(drv_fresh[C-1:0] == C'(1), "B-070 fresh++")
        rst2_v = 1'b1; rst2_d = 0; rst2_set = C'(0); cyc();
        lit_drive(0, FRESH, 0, "B-070 RESET of another set: stays FRESH, up 0");
        rst2_v = 1'b1; rst2_d = 0; rst2_set = C'(1); cyc();
        lit_drive(0, RUN, 2, "B-070 RESET of the fresh set: RUN, up 2");
        upq_v = 1'b1; upq_d = 0; cyc();
        lit_drive(0, RUN, 1, "B-070 UP: up 1");
        // same-cycle events: down wins
        upq_v = 1'b1; upq_d = 0; dn_v = 1'b1; dn_d = 0; cyc();
        lit_drive(0, RUN, 0, "B-070 UP and DRIVE_DOWN in one cycle: up 0");
        rst2_v = 1'b1; rst2_d = 0; dn_v = 1'b1; dn_d = 0; cyc();
        lit_drive(0, RUN, 0, "B-070 RESET and DRIVE_DOWN in one cycle: up 0");
        upq_v = 1'b1; upq_d = 0; cyc();
        if (ND > 2) begin   // the last drive (left unattached): its last create in the cycle of a SHUTDOWN
            rgw(A_DRV + 32*(ND-1) + 24, 64'd1);
            rg_drain();
            qstate((ND-1)*QPD, 1'b1);
            rgw(A_Q + 32*((ND-1)*QPD + 1) + 16, 64'd1);
            while (!qst_v) cyc();
            shut_v = 1'b1; cyc();
            lit_drive(ND-1, RUN, 0, "B-070 last create and SHUTDOWN in one cycle: RUN, up 0");
            rg_drain();
        end
        shut_v = 1'b1; cyc();
        for (int d = 0; d < ND; d++) `CHECK(drv_up[2*d +: 2] == 0, "B-070 SHUTDOWN: every drive up 0")
        for (int d = 0; d < ND; d++) begin upq_v = 1'b1; upq_d = d; cyc(); end
        for (int d = 0; d < ND; d++) lit_drive(d, RUN, 1, "B-070 UP after SHUTDOWN");
    endtask

    task automatic prog_doorbell();
        int q, n, last, a, start;
        for (int d = 0; d < ND; d++) bring_up(d);
        // B-074: one doorbell covers all appends since the last
        db_ready = 1'b0;
        for (int i = 0; i < 3; i++) app(0);
        last = pl_g.size();
        db_drain();
        `CHECK(pushes(0, last) == 1 && pl_d[last] == 3 && pl_g.size() == last + 1, "B-074 one SQ doorbell, value 3")
        // B-075: the CQ head report after min(64, POS/2) consumed, then on idle
        a = (THR + 3 < POS - 1) ? THR + 3 : POS - 1;
        while (r_app[0] < a) app(0);
        db_drain();
        cpl_busy[0] = 1'b1;
        last = pl_g.size();
        for (int i = 1; i <= THR; i++) begin   // the report of the THR-th shows in the next cycle
            cpl(0, 1'b1, 1'b0, i % POS);
            `CHECK(pushes(NQ, last) == 0, "B-075 no CQ report below the threshold")
        end
        idle(2);
        `CHECK(pushes(NQ, last) == 1 && pl_d[pl_d.size()-1] == THR % POS, "B-075 report at min(64, POS/2)")
        for (int i = THR + 1; i <= a; i++) cpl(0, 1'b1, 1'b0, i % POS);
        idle(3);
        `CHECK(pushes(NQ, last) == 1, "B-075 busy queue below the threshold: no report")
        cpl_busy[0] = 1'b0;
        idle(3);
        `CHECK(pl_g[pl_g.size()-1] == NQ && pl_d[pl_d.size()-1] == a % POS && u_qt.rep_all[C-1:0] == a,
               "B-075 idle report of every consumed entry")
        // B-077: a down drive announces nothing; CQ reports go on while the gate is RUN, stop when DOWN
        db_ready = 1'b0;
        app(0); app(1);
        dn_v = 1'b1; dn_d = 0; cyc();
        last = pl_g.size();
        db_ready = 1'b1;
        idle(2 * NQ + 4);
        `CHECK(pushes(0, last) == 0 && pushes(1, last) == 0 && !sq_pend[0] && !sq_pend[1], "B-077 down drive: no SQ doorbell")
        cpl(0, 1'b0, 1'b1, 0);
        idle(3);
        `CHECK(pushes(NQ, last) == 1, "B-075 CQ report of a down drive with gate RUN")
        qstate(0, 1'b0);
        cpl(1, 1'b0, 1'b1, 0);
        idle(4);
        `CHECK(pushes(NQ + 1, last) == 0 && !cq_pend[1], "B-075 no CQ report with gate DOWN")
        qstate(0, 1'b1); qstate(1, 1'b1);
        qr_v = 1'b1; qr_d = 0; cyc();
        rst2_v = 1'b1; rst2_d = 0; rst2_set = r_fresh[0]; cyc();
        lit_drive(0, RUN, 2, "B-070 reset form brings the drive to up 2");
        last = pl_g.size();
        app(0);
        idle(3);
        `CHECK(pushes(0, last) == 1 && pl_d[pl_d.size()-1] == 1, "B-074 SQ doorbell while up 2 (requeue)")
        upq_v = 1'b1; upq_d = 0; cyc();
        // B-076 round robin over every created queue's SQ, then SQ and CQ requests together
        db_ready = 1'b0;
        for (int i = 0; i < NQ; i++) if (i % QPD < r_nq[i / QPD]) app(i);
        idle(1);
        last = pl_g.size();
        start = r_ptr;
        db_drain();
        n = 0;
        for (int k = 0; k < 2 * NQ; k++) begin
            int g = (start + k) % (2 * NQ);
            if (g < NQ && g % QPD < r_nq[g / QPD]) begin
                `CHECK(pl_g[last + n] == g, "B-076 SQ doorbells in round-robin order")
                n++;
            end
        end
        `CHECK(n == pl_g.size() - last, "B-076 one SQ doorbell per queue")
        db_ready = 1'b0;
        for (int i = 0; i < NQ; i++) if (i % QPD < r_nq[i / QPD]) begin app(i); cpl(i, 1'b1, 1'b0, r_ann[i] % POS); end
        idle(1);
        last = pl_g.size();
        start = r_ptr;
        db_drain();
        n = 0;
        for (int k = 0; k < 2 * NQ; k++) begin
            int g = (start + k) % (2 * NQ);
            if (g % NQ % QPD < r_nq[g % NQ / QPD]) begin
                `CHECK(pl_g[last + n] == g, "B-076 SQ and CQ doorbells in round-robin order")
                n++;
            end
        end
        `CHECK(n == pl_g.size() - last, "B-076 every request once")
        // B-040 / B-074: abort_hold stops the drive's SQ doorbells from the next cycle; compaction, then release
        while (outst(0) > 0) cpl(0, 1'b1, 1'b0, r_ann[0] % POS);   // the SSD finishes queue 0 (room for 2)
        idle(3);
        db_ready = 1'b0;
        app(0); app(0);
        abort_hold[0] = 1'b1;
        cyc();
        last = pl_g.size();
        db_ready = 1'b1;
        cmp_d = 0;
        #1 `CHECK(cmp_app[C-1:0] == C'(r_ann[0] + 2) && cmp_ann[C-1:0] == r_ann[0], "cmp lookup during ABORT")
        idle(4);
        `CHECK(pushes(0, last) == 0 && !sq_pend[0], "B-074 no SQ doorbell under abort_hold")
        cmpset_v = 1'b1; cmpset_q = 0; cmpset_val = r_ann[0]; cyc();
        abort_hold[0] = 1'b0;
        idle(4);
        `CHECK(pushes(0, last) == 0 && !sq_pend[0] && u_qt.app_all[C-1:0] == u_qt.ann_all[C-1:0],
               "B-040 compaction to announced: nothing left to announce")
    endtask

    // ---- random phase: intake, responder, cpl, ctl and db models under the neighbour contracts ----------------
    task automatic prog_random(int ncyc);
        int lc_st = 0, lc_d = 0, lc_w = 0, ab_st = 0, ab_d = 0, ab_i = 0, q, d, x;
        bit cu_last = 1'b0;
        for (int c = 0; c < ncyc; c++) begin
            db_ready = (MODE == 1) ? (($urandom_range(0, 99) < 50) ^ ((c / 64) % 4 == 3)) : ($urandom_range(0, 99) < 85);
            for (int i = 0; i < NQ; i++) if ($urandom_range(0, 99) < 3) cpl_busy[i] = ~cpl_busy[i];
            // intake: one action per cycle (abort compaction, lifecycle step, or an append)
            if (ab_st == 1) begin   // compaction of queue ab_i: appended := a value between announced and appended
                int qi = ab_d * QPD + ab_i;
                cmpset_v = 1'b1; cmpset_q = qi;
                cmpset_val = r_ann[qi] + $urandom_range(0, int'(C'(r_app[qi] - r_ann[qi])));
                if (++ab_i == QPD) ab_st = 2;
            end else if (ab_st == 2) begin abort_hold[ab_d] = 1'b0; ab_st = 0; end
            else if (lc_st == 1) begin dn_v = 1'b1; dn_d = lc_d; lc_st = 2; lc_w = $urandom_range(5, 60); end
            else if (lc_st == 4 && r_gate[lc_d] == FRESH && rgq_a.size() == 0) begin qr_v = 1'b1; qr_d = lc_d; lc_st = 5; end
            else if (lc_st == 5) begin rst2_v = 1'b1; rst2_d = lc_d; rst2_set = r_fresh[lc_d]; lc_st = 6; lc_w = $urandom_range(5, 60); end
            else if (lc_st == 6 && lc_w == 0) begin upq_v = 1'b1; upq_d = lc_d; lc_st = 0; end
            else if (ab_st == 0 && lc_st == 0 && $urandom_range(0, 999) < 2) begin
                d = $urandom_range(0, ND - 1);
                if (r_up[d] == 1) begin abort_hold[d] = 1'b1; ab_d = d; ab_i = 0; ab_st = 1; end
            end else if (lc_st == 0 && ab_st == 0 && $urandom_range(0, 1999) < 3) begin
                lc_d = $urandom_range(0, ND - 1);
                if (r_up[lc_d] == 1) lc_st = 1;
            end else if ($urandom_range(0, 99) < 60) begin
                d = $urandom_range(0, ND - 1);
                if (r_up[d] == 1 || (r_up[d] == 2 && lc_st == 6 && lc_d == d)) begin
                    pick_d = d;
                    #1 if (pick_ok) begin app_v = 1'b1; app_q = pick_q; end
                end
            end
            // lifecycle rg steps: delete one queue after the down wait, then re-create all
            if (lc_st == 2 && lc_w == 0) begin rgw(A_Q + 32*(lc_d*QPD + $urandom_range(0, r_nq[lc_d] - 1)) + 16, 64'd0); lc_st = 3; end
            else if (lc_st == 3 && rgq_a.size() == 0 && r_gate[lc_d] == DOWN) begin
                for (int i = 0; i < r_nq[lc_d]; i++) rgw(A_Q + 32*(lc_d*QPD + i) + 16, 64'd1);
                lc_st = 4;
            end
            if (lc_w > 0) lc_w--;
            // responder: read_upto moves within announced
            q = $urandom_range(0, NQ - 1);
            if ($urandom_range(0, 99) < 20 && r_ann[q] != r_upto[q]) begin
                ru_v = 1'b1; ru_q = q; ru_val = r_upto[q] + $urandom_range(1, int'(C'(r_ann[q] - r_upto[q])));
            end
            // cpl: entries of running queues (gate RUN, not in the lifecycle's reset); a legal sqhd mostly
            q = $urandom_range(0, NQ - 1);
            d = q / QPD;
            if (!cu_last && $urandom_range(0, 99) < 70 && r_gate[d] == RUN && !(lc_st >= 3 && lc_d == d) &&
                q % QPD < r_nq[d]) begin
                x = $urandom_range(0, 99);
                if (x < 5) begin cu_v = 1'b1; cu_q = q; cu_ok = 1'b0; cu_stray = 1'b1; cu_sqhd = $urandom; end
                else if (outst(q) > 0) begin
                    cu_v = 1'b1; cu_q = q; cu_stray = x < 8; cu_ok = 1'b1;
                    cu_sqhd = (x < 12) ? $urandom : int'(r_sqh[q]) + $urandom_range(0, int'(C'(r_ann[q] - r_sqh[q])));
                end
            end
            cu_last = cu_v;
            cyc();
            nrand++;
        end
        while (lc_st != 0 || ab_st != 0 || rgq_a.size() != 0) begin   // finish an open lifecycle or abort
            if (ab_st == 2) begin abort_hold[ab_d] = 1'b0; ab_st = 0; end
            else if (ab_st == 1) begin
                int qi = ab_d * QPD + ab_i;
                cmpset_v = 1'b1; cmpset_q = qi; cmpset_val = r_app[qi];
                if (++ab_i == QPD) ab_st = 2;
            end
            else if (lc_st == 1) begin dn_v = 1'b1; dn_d = lc_d; lc_st = 2; lc_w = 0; end
            else if (lc_st == 2) begin rgw(A_Q + 32*lc_d*QPD + 16, 64'd0); lc_st = 3; end
            else if (lc_st == 3 && rgq_a.size() == 0 && r_gate[lc_d] == DOWN) begin
                for (int i = 0; i < r_nq[lc_d]; i++) rgw(A_Q + 32*(lc_d*QPD + i) + 16, 64'd1);
                lc_st = 4;
            end
            else if (lc_st == 4 && r_gate[lc_d] == FRESH && rgq_a.size() == 0) begin qr_v = 1'b1; qr_d = lc_d; lc_st = 5; end
            else if (lc_st == 5) begin rst2_v = 1'b1; rst2_d = lc_d; rst2_set = r_fresh[lc_d]; lc_st = 6; end
            else if (lc_st == 6) begin upq_v = 1'b1; upq_d = lc_d; lc_st = 0; end
            cyc();
        end
        // B-076: back-pressure lost nothing: with the port free and cpl idle every request drains
        db_ready = 1'b1;
        cpl_busy = '0;
        idle(2);
        db_drain();
        for (int i = 0; i < NQ; i++) begin
            d = i / QPD;
            if (r_up[d] != 0) `QCHK(u_qt.ann_all[C*i +: C] == u_qt.app_all[C*i +: C], "B-076 every append announced", i)
            if (r_gate[d] == RUN) `QCHK(u_qt.rung_all[C*i +: C] == u_qt.cmp_all[C*i +: C], "B-076 every completion reported", i)
        end
    endtask

    // 16-bit wrap (B-066, B-067): stream IOs through drive 0 past 65,536 appends per queue
    task automatic prog_wrap(int nios);
        int q, n = 0;
        logic [C-1:0] s0 = r_app[0] + r_app[1];
        cpl_busy = '0;
        db_ready = 1'b1;
        for (int c = 0; n < nios; c++) begin
            q = (outst(0) > 0) ? 0 : (outst(1) > 0) ? 1 : -1;
            if (q >= 0 && c % 2 == 0) begin cu_v = 1'b1; cu_q = q; cu_ok = 1'b1; cu_stray = 1'b0; cu_sqhd = int'(r_sqh[q]) + 1; end
            pick_d = 0;
            #1 if (pick_ok) begin app_v = 1'b1; app_q = pick_q; n++; end
            cyc();
        end
        db_drain();
        `CHECK(C'(r_app[0] + r_app[1]) == C'(s0 + nios) && n > 65536, "B-066 counters wrapped modulo 2^16")
    endtask

    initial begin
        checks = 0; done = 1'b0; nrand = 0;
        rst_n = 1'b0;
        idle(20);
        rst_n = 1'b1;
        setup();
        if (MODE == 0) prog_qtable(); else prog_doorbell();
        if (NWRAP > 0) prog_wrap(NWRAP);
        prog_random(NRAND);
        done = 1'b1;
    end
endmodule
`undef QCHK
