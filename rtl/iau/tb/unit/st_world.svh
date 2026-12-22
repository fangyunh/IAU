// Shared world of the iau2_store and iau2_slots unit tbs (plan Task 7): both blocks wired as in the tile (store S3
// free events into slots, intake taking slot_next at its allocation), tb models of every client (intake: allocation,
// ORDER writes, compaction reads, INT ops; responder: CMD and ORDER reads, PLR ops; cpl: FIN ops; ctl: CTL and SWP
// ops, swp_due, mark-waiting reads) and a reference model written from design.md (sections 1.2, 1.3, 5.1-5.3, 6;
// B-051..B-065, B-099, B-158) that predicts every output each cycle: grants of arb_sup, arb_st_w and arb_ord_r, the
// S2 bus, the S3 free event, CMD and ORDER read data (and that they hold), slot_next / slot_ok / slot_noticed,
// guar_ok, pool_ok, and every SRAM enable. Field positions are design.md 1.3 literals (not the layout source).
// Clients answer at S2 like the real ones: a client may retry its older op (answers 0) and then squashes its
// younger op (granted in that cycle), re-issuing both in order (design.md 5.2, B-100, B-155, B-156). arb_sup
// arbitrates in write cycles; its registered grant shows in the next read cycle (S0), so a request seen in a write
// cycle is held through that read cycle (requests change only after read cycles).
// A cycle: after a negedge check the registered outputs, drive the inputs; #1 predict arb_sup (write cycles) or
// check its registered grant (read cycles), read the combinational ORDER grants and al_ready, drive take_v and the
// ORDER write; #1 check the SRAM enables; posedge; update the reference.
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */
module st_world #(
    parameter integer SLOTS   = 16384,
    parameter integer NQ      = 64,
    parameter integer POS     = 512,
    parameter integer CORES   = 16,
    parameter integer NDRIVE  = 32,
    parameter integer GUAR    = 256,
    parameter integer MODE    = 0,        // 0: slots program, 1: store program (st_prog.svh)
    parameter integer NRAND   = 100000    // random take + free (MODE 0) or SUP ops (MODE 1)
) (
    input logic clk
);
    `include "iau2_defs.vh"
    localparam integer SWEEP_K = iau2_sweep_k(SLOTS);   // ctl's reserved sweep share (layout rule, design.md 0)
    localparam integer SW = $clog2(SLOTS), CW = (CORES > 1) ? $clog2(CORES) : 1;
    localparam integer DW = (NDRIVE > 1) ? $clog2(NDRIVE) : 1, QW = (NQ > 1) ? $clog2(NQ) : 1;
    localparam integer PW = (POS > 1) ? $clog2(POS) : 1, OAW = QW + PW, NPOS = NQ * POS;
    localparam integer CMDW = 167, RETW = 72 + CW, STW = 33 + DW;          // design.md 0 and 1.3
    localparam integer NLSB = 9 + DW, PNDB = 8 + DW, POOLB = 3, NOTB = 4, CBB = 6, COREL = 72;
    localparam integer POOLN = SLOTS - CORES * GUAR;
    localparam int FIN = 0, INT = 1, CTL = 2, SWP = 3, PLR = 4, NCL = 5;   // design.md 1.2 client codes
    localparam int MCMD = 0, MRET = 1, MST = 2, MORD = 3, MFL = 4;
    localparam int BOUND [NCL] = '{4, 9, 9, SWEEP_K + 1, 9};               // design.md 5.3 (SWP: due + 1 blank)

    integer checks;
    logic   done;
    int unsigned nops;   // random ops run (MODE 0: takes + frees, MODE 1: SUP ops); the top checks nops >= NRAND

    // ---- DUT ports ----------------------------------------------------------------------------------------------
    logic                rst_n, ph_rd, al_v, al_ready, ow_v, orr_v, ori_v, orc_v, orr_gnt, ori_gnt, orc_gnt, cr_v;
    logic [SW-1:0]       al_slot, ow_slot, or_rdata, cr_slot, s2_slot, free_slot, slot_next;
    logic [CMDW-1:0]     al_cmd, cr_data;
    logic [RETW-1:0]     al_ret, s2_ret;
    logic [STW-1:0]      al_st, s2_st;
    logic [OAW-1:0]      ow_addr, orr_addr, ori_addr, orc_addr;
    logic [NCL-1:0]      sup_req, sup_gnt, s2_wr, s2_free;
    logic [NCL*SW-1:0]   sup_slot;
    logic [NCL*STW-1:0]  s2_stn;
    logic                swp_due, s2_v, s2_inuse, free_v, free_pool, free_qrel, take_v, take_pool, slot_ok, pool_ok;
    logic [2:0]          s2_cl;
    logic [7:0]          free_noticed, slot_noticed;
    logic [CW-1:0]       free_core, take_core;
    logic [CORES-1:0]    guar_ok;

    iau2_store #(.SLOTS(SLOTS), .NQ(NQ), .POS(POS), .CORES(CORES), .NDRIVE(NDRIVE)) u_st (.*);
    iau2_slots #(.SLOTS(SLOTS), .CORES(CORES), .GUAR(GUAR)) u_sl (.*);

    // ---- reference state ----------------------------------------------------------------------------------------
    typedef struct { int slot; int nt; longint fc; } fle_t;               // FL entry and the cycle of its free
    typedef struct { int cl; int slot; bit iu0; bit sq; longint gc; } op_t;
    logic [CMDW-1:0] cmd_ref [SLOTS];
    logic [RETW-1:0] ret_ref [SLOTS];
    logic [STW-1:0]  st_ref [SLOTS];
    logic [SW-1:0]   ord_ref [NPOS];
    bit              cmd_w [SLOTS], ord_w [NPOS], iu_ref [SLOTS];
    int              iu_pos [SLOTS];
    int              iu_list [$], cw_list [$], ow_list [$];
    int              core_cnt [CORES], guar_cnt [CORES], pool_cnt, fresh_ref;   // guar_cnt: not POOL (A-24)
    fle_t            flq [$];
    op_t             pipe [$];
    longint          cyc_n;
    // S3: p3 is the op in S3 this cycle, p3n the one decided at S2 this cycle
    bit              p3_v, p3n_v;
    int              p3_slot, p3n_slot, p3_core, p3n_core;
    bit              p3_wr, p3_fr, p3n_wr, p3n_fr;
    logic [STW-1:0]  p3_st, p3n_st;

    // ---- client models and knobs ----------------------------------------------------------------------------------
    // per-client work queues (an unpacked array of queues pops wrong values in Verilator 5.041: separate queues)
    int  tq0 [$], tq1 [$], tq2 [$], tq3 [$], tq4 [$];
    bit  req_on [NCL], squash_now [NCL];
    int  req_slot [NCL], retry_slot [NCL], wait_c [NCL], wait_a [NCL], ngnt [NCL];
    int  p_req [NCL], p_wr [NCL], p_free [NCL], p_retry [NCL];
    int  p_same, p_stale, p_alloc, core_sel, core_bias, p_ow, p_cr, p_or [3];
    int  since_swp, swp_next, last_gslot;
    bit  have_last;
    // arbiter reference state
    bit  blank_r, last_fin_r, olast_r, olast_c;   // blank_r: the last arbitration (write) cycle was a blank
    int  rr_r, gq_exp;                            // gq_exp: client granted in the last write cycle (-1 none)
    // intake allocation
    bit             al_pend;
    int             al_core, lost_c;
    logic [CMDW-1:0] al_cmd_r;
    logic [71:0]    al_ret_r;
    logic [7+DW:0]  al_stb;       // tick, drive (state byte and drive of the B-032 word)
    // ORDER readers: 0 responder, 1 intake, 2 ctl
    bit             o_on [3];
    int             o_addr [3], o_wait [3];
    logic [SW-1:0]  or_exp, cr_exp;
    bit             or_have, cr_have;
    // directed hooks (st_prog.svh): normal-path pairing and read-after-write
    bit             normal, raw_int, raw_cmd;
    int             resp_q [$], cmd_q [$];
    int             cr_force, last_al_slot;
    longint         last_al_cyc;
    // event counters
    int  n_take_list, n_take_fresh, n_frees, n_busy, n_squash, n_blank, n_res, n_lost, n_raw_alloc, n_raw_cmd;
    int  n_fwd_st, n_fwd_fr, n_ocont;
    int  acc_w [5], acc_r [5], fl_unread;
    int  freed_order [$], taken_order [$];

    function automatic int tq_n(int c);
        case (c) 0: return tq0.size(); 1: return tq1.size(); 2: return tq2.size(); 3: return tq3.size(); default: return tq4.size(); endcase
    endfunction
    function automatic void tq_pb(int c, int v);
        case (c) 0: tq0.push_back(v); 1: tq1.push_back(v); 2: tq2.push_back(v); 3: tq3.push_back(v); default: tq4.push_back(v); endcase
    endfunction
    function automatic void tq_pf(int c, int v);
        case (c) 0: tq0.push_front(v); 1: tq1.push_front(v); 2: tq2.push_front(v); 3: tq3.push_front(v); default: tq4.push_front(v); endcase
    endfunction
    function automatic int tq_pop(int c);
        case (c) 0: return tq0.pop_front(); 1: return tq1.pop_front(); 2: return tq2.pop_front(); 3: return tq3.pop_front(); default: return tq4.pop_front(); endcase
    endfunction
    function automatic void tq_clr(int c);
        case (c) 0: tq0 = {}; 1: tq1 = {}; 2: tq2 = {}; 3: tq3 = {}; default: tq4 = {}; endcase
    endfunction
    function automatic bit rnd(int p); return ($urandom % 100) < p; endfunction
    function automatic logic [255:0] r256();
        for (int i = 0; i < 8; i++) r256[i*32 +: 32] = $urandom;
    endfunction
    function automatic int noticed_of(logic [STW-1:0] st); return int'(st[NLSB +: 8]); endfunction

    function automatic void iu_add(int s);
        iu_pos[s] = iu_list.size();
        iu_list.push_back(s);
    endfunction
    function automatic void iu_del(int s);
        int p = iu_pos[s], last = iu_list[iu_list.size() - 1];
        iu_list[p] = last;
        iu_pos[last] = p;
        void'(iu_list.pop_back());
    endfunction

    function automatic void knobs_off();
        for (int c = 0; c < NCL; c++) begin
            p_req[c] = 0; p_wr[c] = 0; p_free[c] = 0; p_retry[c] = 0;
        end
        p_same = 0; p_stale = 0; p_alloc = 0; core_sel = -1; core_bias = 0; p_ow = 0; p_cr = 0;
        p_or = '{0, 0, 0};
        normal = 0; raw_int = 0; raw_cmd = 0; cr_force = -1;
    endfunction

    // the B-032 state word: tick and drive from the descriptor, POOL, noticed carried from the slot's last life
    function automatic logic [STW-1:0] build_st(bit pool, logic [7:0] nt);
        logic [STW-1:0] s = '0;
        s[1:0] = al_stb[1:0];
        s[POOLB] = pool;
        s[8 +: DW] = al_stb[8 +: DW];
        s[NLSB +: 8] = nt;
        return s;
    endfunction

    function automatic int pick_slot(int cl);
        int s;
        if (cl == SWP) begin
            s = swp_next;
            swp_next = (swp_next + 1) % SLOTS;
            return s;
        end
        if (have_last && rnd(p_same)) return last_gslot;
        if (iu_list.size() == 0 || rnd(p_stale)) return int'($urandom % SLOTS);
        return iu_list[$urandom % iu_list.size()];
    endfunction

    task automatic quiesce();      // reset held, inputs idle (also after the program, while the other world runs)
        rst_n = 1'b0;
        al_v = 0; ow_v = 0; orr_v = 0; ori_v = 0; orc_v = 0; cr_v = 0; sup_req = '0; swp_due = 0;
        s2_wr = '0; s2_free = '0; s2_stn = '0; take_v = 0; take_pool = 0; take_core = '0;
    endtask

    task automatic do_reset();
        quiesce();
        repeat (4) @(negedge clk);
        for (int s = 0; s < SLOTS; s++) iu_ref[s] = 0;
        iu_list = {}; flq = {}; pipe = {}; resp_q = {}; cmd_q = {};
        for (int c = 0; c < CORES; c++) begin core_cnt[c] = 0; guar_cnt[c] = 0; end
        pool_cnt = 0; fresh_ref = 0; p3_v = 0; p3n_v = 0; fl_unread = 0;
        for (int c = 0; c < NCL; c++) begin
            tq_clr(c); req_on[c] = 0; wait_c[c] = 0; wait_a[c] = 0;
        end
        blank_r = 0; last_fin_r = 0; rr_r = 2; olast_r = 0; olast_c = 0; gq_exp = -1;
        al_pend = 0; lost_c = 0; o_on = '{0, 0, 0}; o_wait = '{0, 0, 0}; or_have = 0; cr_have = 0;
        since_swp = 0; swp_next = 0; have_last = 0; last_al_cyc = -10;
        for (int m = 0; m < 5; m++) begin acc_w[m] = 0; acc_r[m] = 0; end
        cyc_n = 0;
        rst_n = 1'b1;
    endtask

    // ---- 1. registered outputs -------------------------------------------------------------------------------------
    task automatic check_outputs();
        bit rdc = cyc_n % 2 == 1;
        bit vis;
        `CHECK(ph_rd === rdc, "B-057 phase from reset: write cycle first, then alternating")
        if (s2_v) begin
            op_t op;
            bit eiu;
            `CHECK(pipe.size() > 0 && pipe[0].gc == cyc_n - 2, "B-060 S2 two cycles after the S0 grant")
            op = pipe[0];
            eiu = op.iu0 && iu_ref[op.slot];
            `CHECK(s2_cl == op.cl && s2_slot == op.slot, "B-060 S2 bus names the granted client and slot")
            `CHECK(s2_inuse === eiu, $sformatf("B-060 S2 in-use (slot %0d) with the S3 free forwarded", op.slot))
            if (eiu) begin
                `CHECK(s2_ret === ret_ref[op.slot], $sformatf("B-058 RET read of slot %0d", op.slot))
                `CHECK(s2_st === st_ref[op.slot], $sformatf("B-060 ST read of slot %0d with the S3 write forwarded", op.slot))
            end
        end else begin
            `CHECK(pipe.size() == 0 || pipe[0].gc > cyc_n - 2, "B-060 an op granted two cycles ago reaches S2")
        end
        `CHECK(free_v === (p3_v && p3_fr), "B-099 free event exactly in the S3 of a freeing op")
        if (p3_v && p3_fr)
            `CHECK(free_slot == p3_slot && free_noticed == p3_st[NLSB +: 8] && free_core == p3_core &&
                   free_pool == p3_st[POOLB] && free_qrel == (p3_st[CBB] && !p3_st[NOTB]),
                   "B-099 free slot, noticed of the final ST word, core, POOL, CB-without-NOTICE release")
        if (cr_have) `CHECK(cr_data[SW-1:0] === cr_exp, "B-058 CMD read data valid next cycle and held")
        if (or_have) `CHECK(or_rdata === or_exp, "B-058 ORDER read data valid next cycle and held")
        for (int c = 0; c < CORES; c++)
            `CHECK(guar_ok[c] === (guar_cnt[c] < GUAR) && guar_cnt[c] <= GUAR,
                   $sformatf("A-24 B-054 guar_ok[%0d] (not POOL in use %0d of %0d)", c, guar_cnt[c], core_cnt[c]))
        `CHECK(pool_ok === (pool_cnt < POOLN) && pool_cnt <= POOLN, $sformatf("B-054 pool_ok (pool in use %0d)", pool_cnt))
        vis = flq.size() > 0 && slot_ok && slot_next == flq[0].slot;
        if (vis) begin
            `CHECK(slot_noticed == flq[0].nt, "B-158 a reused slot carries the noticed count of its last life")
        end else begin
            `CHECK(flq.size() == 0 || cyc_n - flq[0].fc < 4, "B-053 a freed slot is visible at most 4 cycles after its free")
            `CHECK(slot_ok === (fresh_ref < SLOTS), "B-052 B-055 fresh counter below SLOTS, else none")
            if (fresh_ref < SLOTS)
                `CHECK(slot_next == fresh_ref && slot_noticed == 0, "B-051 first pass hands out 0, 1, 2, ... noticed 0")
        end
    endtask

    // the client contract of every free (iau2_store_sva a_ntc_free, a_q_free; B-135, B-136): a noticed slot only by
    // CTL or with pend 0, a quarantined one (CB, no NOTICE) only by FIN or CTL
    function automatic bit free_ok(int c, logic [STW-1:0] st);
        if (st[NOTB] && c != CTL && st[PNDB]) return 0;
        if (st[CBB] && !st[NOTB] && c != FIN && c != CTL) return 0;
        return 1;
    endfunction
    // ---- 2. inputs from registered state ---------------------------------------------------------------------------
    task automatic drive_inputs();
        bit rdc = cyc_n % 2 == 1;
        s2_wr = '0; s2_free = '0; s2_stn = '0; cr_v = 0; ow_v = 0; take_v = 0;
        for (int c = 0; c < NCL; c++) squash_now[c] = 0;
        p3n_v = 0;
        // client requests (independent of this cycle's S2 decisions)
        for (int c = 0; c < NCL; c++) begin
            if (!req_on[c]) begin
                if (tq_n(c) == 0 && rnd(p_req[c])) tq_pb(c, pick_slot(c));
                if (tq_n(c) > 0) begin
                    req_on[c] = 1;
                    req_slot[c] = tq_pop(c);
                end
            end
            sup_req[c] = req_on[c];
            sup_slot[c*SW +: SW] = req_slot[c];
        end
        swp_due = req_on[SWP] && since_swp >= SWEEP_K;
        // S2 answers
        if (s2_v) begin
            op_t op = pipe.pop_front();
            int c = op.cl;
            logic [STW-1:0] stn = st_ref[op.slot];
            bit wr = 0, fr = 0;
            if (op.sq) begin
                n_squash++;
            end else if (rnd(p_retry[c])) begin
                squash_now[c] = 1;
                retry_slot[c] = op.slot;
            end else if (s2_inuse) begin
                wr = rnd(p_wr[c]);
                fr = rnd(p_free[c]) && free_ok(c, st_ref[op.slot]);
                if (wr) begin
                    stn = r256();
                    stn[POOLB] = st_ref[op.slot][POOLB];   // the pool bit stays for the slot's life (D-034)
                end
            end
            s2_wr[c] = wr; s2_free[c] = fr; s2_stn[c*STW +: STW] = stn;
            p3n_v = 1; p3n_slot = op.slot; p3n_wr = wr; p3n_fr = fr; p3n_st = stn;
            p3n_core = int'(ret_ref[op.slot][COREL +: CW]);
            if (fr) begin
                if (c == FIN && normal) nops++;
                if (MODE == 0) nops++;
            end
        end
        // intake allocation: checks at offer, slot_next and the pool bit taken in the accepting cycle
        if (!rdc && !al_pend && rnd(p_alloc)) begin
            int c = core_sel >= 0 ? core_sel : rnd(core_bias) ? 0 : int'($urandom % CORES);
            if (core_sel == -2)          // a core that can take, if any (from a random start)
                for (int k = 0, c0 = int'($urandom % CORES); k < CORES; k++)
                    if (guar_ok[(c0 + k) % CORES] || pool_ok) begin c = (c0 + k) % CORES; break; end
            if (slot_ok && (guar_ok[c] || pool_ok)) begin
                al_pend = 1; al_core = c; al_cmd_r = r256(); al_ret_r = r256(); al_stb = r256();
            end else begin
                n_busy++;
            end
        end
        if (al_pend)
            `CHECK(slot_ok && (guar_ok[al_core] || pool_ok), "B-055 an offered allocation stays possible (only intake takes)")
        // B-058 hook: INT asks for the slot being allocated, so its S0 (next read cycle) reads the words just written
        if (raw_int && !rdc && al_pend && !req_on[INT]) begin
            req_on[INT] = 1; req_slot[INT] = int'(slot_next);
            sup_req[INT] = 1'b1; sup_slot[INT*SW +: SW] = slot_next;
        end
        al_v = al_pend;
        al_slot = slot_next;
        al_cmd = al_cmd_r;
        al_ret = {al_core[CW-1:0], al_ret_r};
        al_st = build_st(!guar_ok[al_core], slot_noticed);
        // CMD read (read cycles), responder
        if (rdc) begin
            if (cr_force >= 0) begin
                cr_v = 1; cr_slot = cr_force; cr_force = -1;
            end else if (normal && cmd_q.size() > 0) begin
                cr_v = 1; cr_slot = cmd_q.pop_front();
                tq_pb(FIN, int'(cr_slot));
            end else if (!normal && cw_list.size() > 0 && rnd(p_cr)) begin
                cr_v = 1; cr_slot = cw_list[$urandom % cw_list.size()];
            end
        end
        // ORDER read requests, held until granted
        for (int k = 0; k < 3; k++)
            if (!o_on[k]) begin
                if (k == 0 && normal) begin
                    if (resp_q.size() > 0) begin o_on[0] = 1; o_addr[0] = resp_q.pop_front(); end
                end else if (ow_list.size() > 0 && rnd(p_or[k])) begin
                    o_on[k] = 1; o_addr[k] = ow_list[$urandom % ow_list.size()];
                end
            end
        orr_v = o_on[0]; orr_addr = o_addr[0]; ori_v = o_on[1]; ori_addr = o_addr[1]; orc_v = o_on[2]; orc_addr = o_addr[2];
    endtask

    // ---- 3. combinational answers of the DUT ----------------------------------------------------------------------
    int g_exp, o_exp;
    bit res_exp, blank_now, al_fire_t, ow_t;
    int ow_addr_t, ow_slot_t, al_slot_t;
    task automatic grants();
        bit rdc = cyc_n % 2 == 1;
        bit grp = req_on[INT] || req_on[PLR] || req_on[CTL];
        bit ogrp = o_on[1] || o_on[2];
        int seq [3] = '{INT, PLR, CTL};
        // arb_sup reference (design.md 5.3): arbitration in write cycles after arb_st_w's loss (blank rule); the grant
        // is registered and shows in the next read cycle, the op's S0
        g_exp = -1; res_exp = 0; blank_now = 0;
        if (!rdc) begin
            blank_now = al_v && p3_v && p3_wr && !blank_r;
            `CHECK(sup_gnt == 5'd0, "B-061 sup_gnt is a flop, high only in read cycles")
            if (!blank_now) begin
                if (swp_due && req_on[SWP]) begin g_exp = SWP; res_exp = 1; end
                else if (req_on[FIN] && (!grp || !last_fin_r)) g_exp = FIN;
                else if (grp) begin
                    for (int k = 1; k <= 3 && g_exp < 0; k++)
                        if (req_on[seq[(rr_r + k) % 3]]) g_exp = seq[(rr_r + k) % 3];
                end else if (req_on[SWP]) g_exp = SWP;
            end else if (sup_req != 0) n_blank++;
            if (res_exp) n_res++;
            // waits in arbitration (write) cycles, blanks included, reserved SWP grants apart (design.md 5.3); the
            // stated 9 for the rare group needs SWEEP_K >= 6, below it (small build) 5 others' grants + 1 blank per
            // 3 arbitration cycles (section 11)
            for (int c = 0; c < NCL; c++)
                if (req_on[c]) begin
                    if (c == g_exp) begin
                        int bnd = (c == FIN || c == SWP || SWEEP_K >= 6) ? BOUND[c] : 5 + (wait_a[c] + 2) / 3;
                        `CHECK(wait_c[c] <= bnd, $sformatf("B-061 client %0d waited %0d write cycles (%0d with reserved)", c, wait_c[c], wait_a[c]))
                        wait_c[c] = 0; wait_a[c] = 0;
                    end else begin
                        wait_a[c]++;
                        if (!res_exp || c == SWP) wait_c[c]++;
                    end
                end
            if (g_exp == SWP) since_swp = 0;
            else if (req_on[SWP]) since_swp++;
            gq_exp = g_exp;
        end else begin
            `CHECK(sup_gnt == (gq_exp < 0 ? 5'd0 : 5'd1 << gq_exp),
                   $sformatf("B-061 registered arb_sup grant %b, want client %0d (req %b, due %0d)", sup_gnt, gq_exp, sup_req, swp_due))
            if (gq_exp >= 0) begin
                op_t op;
                op.cl = gq_exp; op.slot = req_slot[gq_exp]; op.iu0 = iu_ref[op.slot]; op.gc = cyc_n;
                op.sq = squash_now[gq_exp];
                pipe.push_back(op);
                req_on[gq_exp] = 0; ngnt[gq_exp]++;
                last_gslot = op.slot; have_last = 1;
                if (last_al_cyc == cyc_n - 1 && op.slot == last_al_slot) n_raw_alloc++;
                if (MODE == 1 && !normal) nops++;
            end
            // retry: re-issue the older op first, then the younger (granted now) or the pending request
            for (int c = 0; c < NCL; c++)
                if (squash_now[c]) begin
                    if (gq_exp == c) tq_pf(c, req_slot[c]);
                    else if (req_on[c]) begin tq_pf(c, req_slot[c]); req_on[c] = 0; end
                    tq_pf(c, retry_slot[c]);
                end
        end
        // arb_ord_r reference
        o_exp = -1;
        if (rdc) begin
            if (o_on[0] && (!ogrp || !olast_r)) o_exp = 0;
            else if (ogrp) o_exp = (o_on[1] && (!o_on[2] || olast_c)) ? 1 : 2;
        end
        if (rdc && o_on[0] && ogrp) n_ocont++;
        `CHECK({orc_gnt, ori_gnt, orr_gnt} == (o_exp < 0 ? 3'd0 : 3'd1 << o_exp), "B-063 arb_ord_r grant")
        for (int k = 0; k < 3; k++)
            if (rdc && o_on[k]) begin
                if (k == o_exp) begin
                    `CHECK(o_wait[k] <= (k == 0 ? 1 : 4), $sformatf("B-063 ORDER reader %0d waited %0d", k, o_wait[k]))
                    o_wait[k] = 0; o_on[k] = 0;
                    `CHECK(ord_w[o_addr[k]], "B-064 ORDER read only of a written position")
                    or_exp = ord_ref[o_addr[k]]; or_have = 1;
                    if (k == 0 && normal) cmd_q.push_back(int'(ord_ref[o_addr[k]]));
                end else begin
                    o_wait[k]++;
                end
            end
        // arb_st_w and the allocation
        `CHECK(al_ready === (!rdc && !(p3_v && p3_wr)), "B-062 arb_st_w: S3 ST write first, allocation in the other write cycles")
        al_fire_t = al_v && al_ready;
        if (al_v && !rdc && !al_ready) begin
            lost_c++; n_lost++;
            `CHECK(lost_c <= 2, "B-062 allocation waits at most 2 write cycles")
        end
        take_v = al_fire_t; take_core = al_core; take_pool = !guar_ok[al_core];
        al_slot_t = slot_next;
        ow_t = 0;
        if (al_fire_t) begin
            ow_t = 1; ow_slot_t = slot_next;
            ow_addr_t = normal ? (n_take_list + n_take_fresh) % NPOS : int'($urandom % NPOS);
        end else if (!rdc && rnd(p_ow)) begin
            ow_t = 1; ow_slot_t = int'($urandom % SLOTS); ow_addr_t = int'($urandom % NPOS);
        end
        ow_v = ow_t; ow_addr = ow_addr_t; ow_slot = ow_slot_t;
        if (cr_v) begin
            `CHECK(cmd_w[cr_slot], "B-064 CMD read only of a written slot")
            cr_exp = cmd_ref[cr_slot][SW-1:0]; cr_have = 1;
            if (last_al_cyc == cyc_n - 1 && cr_slot == last_al_slot) n_raw_cmd++;
        end
    endtask

    // ---- 3b. SRAM enables: one access per memory per cycle, writes only in write cycles, reads only in read cycles
    task automatic check_mems();
        bit rdc = cyc_n % 2 == 1;
        bit s0 = rdc && gq_exp >= 0;      // S0 reads RET and ST for every op (A-15)
        bit e [5] = '{u_st.cmd_en, u_st.ret_en, u_st.st_en, u_st.ord_en, u_sl.fl_en};
        bit w [5] = '{u_st.wcyc, u_st.wcyc, u_st.wcyc, u_st.wcyc, !u_sl.ph_rd};
        `CHECK(e[MCMD] == (rdc ? cr_v : al_fire_t), "B-057 CMD enable only for an allocation or a responder read")
        `CHECK(e[MRET] == (rdc ? s0 : al_fire_t), "B-057 RET enable: allocation, or the S0 of an op")
        `CHECK(e[MST] == (rdc ? s0 : al_fire_t || (p3_v && p3_wr)), "B-057 ST enable: allocation or S3 write, or the S0 of an op")
        `CHECK(e[MORD] == (rdc ? o_exp >= 0 : ow_t), "B-057 ORDER enable only for a granted read or a write")
        `CHECK(rdc || e[MFL] == free_v, "B-057 FL written only by a free")
        if (rdc && e[MFL]) begin
            `CHECK(fl_unread > 0, "B-064 FL read only below the returned count")
            fl_unread--;
        end
        for (int m = 0; m < 5; m++) begin
            `CHECK(w[m] == !rdc, "B-057 every SRAM writes only in write cycles and reads only in read cycles")
            if (e[m]) begin
                if (rdc) acc_r[m]++;
                else acc_w[m]++;
            end
        end
        if (u_st.s1_v_q && u_st.fwd_st) n_fwd_st++;
        if (u_st.s1_v_q && u_st.fwd_fr) n_fwd_fr++;
    endtask

    // ---- 4. the edge ------------------------------------------------------------------------------------------------
    task automatic apply_edge();
        bit rdc = cyc_n % 2 == 1;
        if (al_fire_t) begin
            int s = al_slot_t;
            `CHECK(!iu_ref[s], "B-056 allocation of a slot not in use")
            cmd_ref[s] = al_cmd; ret_ref[s] = al_ret; st_ref[s] = al_st;
            if (!cmd_w[s]) begin cmd_w[s] = 1; cw_list.push_back(s); end
            iu_ref[s] = 1; iu_add(s);
            core_cnt[al_core]++; guar_cnt[al_core] += !take_pool; pool_cnt += take_pool;
            if (flq.size() > 0 && flq[0].slot == s) begin
                void'(flq.pop_front()); n_take_list++; taken_order.push_back(s);
            end else begin
                `CHECK(s == fresh_ref, "B-052 a take not from the list is the fresh counter");
                fresh_ref++; n_take_fresh++;
            end
            if (MODE == 0) nops++;
            al_pend = 0; lost_c = 0; last_al_slot = s; last_al_cyc = cyc_n;
            if (normal) resp_q.push_back(ow_addr_t);
            if (raw_cmd) cr_force = s;
        end
        if (ow_t) begin
            ord_ref[ow_addr_t] = ow_slot_t;
            if (!ord_w[ow_addr_t]) begin ord_w[ow_addr_t] = 1; ow_list.push_back(ow_addr_t); end
        end
        if (p3_v) begin
            if (p3_wr) st_ref[p3_slot] = p3_st;
            if (p3_fr) begin
                iu_ref[p3_slot] = 0; iu_del(p3_slot);
                flq.push_back('{p3_slot, int'(p3_st[NLSB +: 8]), cyc_n});
                freed_order.push_back(p3_slot);
                core_cnt[p3_core]--; guar_cnt[p3_core] -= !p3_st[POOLB]; pool_cnt -= p3_st[POOLB]; n_frees++; fl_unread++;
            end
        end
        p3_v = p3n_v; p3_slot = p3n_slot; p3_wr = p3n_wr; p3_fr = p3n_fr; p3_st = p3n_st; p3_core = p3n_core;
        if (!rdc) blank_r = blank_now;
        if (g_exp == FIN || g_exp == INT || g_exp == PLR || g_exp == CTL) last_fin_r = g_exp == FIN;
        if (g_exp == INT) rr_r = 0;
        if (g_exp == PLR) rr_r = 1;
        if (g_exp == CTL) rr_r = 2;
        if (o_exp >= 0) olast_r = o_exp == 0;
        if (o_exp > 0) olast_c = o_exp == 2;
    endtask

    task automatic cyc();
        check_outputs();
        drive_inputs();
        #1;
        grants();
        #1;
        check_mems();
        @(posedge clk);
        apply_edge();
        cyc_n++;
        @(negedge clk);
    endtask

    task automatic run(int n);
        repeat (n) cyc();
    endtask

    `include "st_prog.svh"

    initial begin
        rst_n = 1'b0; checks = 0; done = 1'b0; nops = 0;
        for (int c = 0; c < NCL; c++) ngnt[c] = 0;
        n_take_list = 0; n_take_fresh = 0; n_frees = 0; n_busy = 0; n_squash = 0; n_blank = 0; n_res = 0;
        n_lost = 0; n_raw_alloc = 0; n_raw_cmd = 0; n_fwd_st = 0; n_fwd_fr = 0; n_ocont = 0;
        knobs_off();
        @(negedge clk);
        if (MODE == 0) prog_slots();
        else prog_store();
        quiesce();
        done = 1'b1;
    end
endmodule
/* verilator lint_on WIDTHTRUNC */
/* verilator lint_on WIDTHEXPAND */
