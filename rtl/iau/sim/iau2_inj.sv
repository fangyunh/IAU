// Forced-violation injector of the tile testbench (plan Task 19: each new or never-fired tile invariant fires once).
// Simulation only: compiled into the C++ tile tb by `sim/build.sh --inj`, never into src/, lint or synthesis. One case
// per run, chosen with +inj=<case> (+inj_at=<cycle>, default 3000; +inj_win=<cycles> for the window cases). From
// cycle inj_at on the case waits for its precondition, forces one signal (or one group), waits for the event that
// makes the bound assertion look at the forced value, and releases one edge later. A case that is neither "none" nor
// listed below ends the run with $fatal at time 0. sim/run_inj.sh lists the cases with the assertion each one
// must fire. Values sampled here at a rising edge are those of the cycle before it.
`default_nettype none
/* verilator coverage_off */   // the injector is not RTL code coverage
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */

module iau2_inj #(
    parameter integer SLOTS,
    parameter integer POS,
    parameter integer QPD
) (
    input wire clk
);
    `include "iau2_defs.vh"
    localparam integer SW  = $clog2(SLOTS);
    localparam integer CND = QPD * POS, CAW = $clog2(CND);
    localparam integer C   = IAU2_QCW;

    string  cs = "";
    longint at = 3000, win = 4000, n = 0, t0 = 0;
    initial begin
        if (!$value$plusargs("inj=%s", cs)) cs = "";
        void'($value$plusargs("inj_at=%d", at));
        void'($value$plusargs("inj_win=%d", win));
        if (cs != "") $display("INJ case=%s at=%0d win=%0d", cs, at, win);
        // the case name is checked at time 0, not only when the case statement below reaches it at inj_at; a name added
        // to only one of this list and the case statement fails too (here, or at inj_at in its default branch)
        if (cs != "" && !(cs inside {"none", "slot_cons", "count", "quar", "take_inuse", "free_unused", "sq_bound",
                "cq_bound", "rg_hold", "dq_hold", "mr_hold", "dp_hold", "db_hold", "fl_wrb", "cn_wrb", "cmd_rd", "ord_rd",
                "rs_use", "js_legal", "rr_legal", "xs_legal", "up_run", "mem_phase", "mem_client", "ph_agree",
                "st_rr_legal", "fetch_tile", "rd_pq", "gcnt", "free_pc", "det_exec"}))
            $fatal(1, "INJ unknown case %s", cs);
    end

    // st: 0 wait for the precondition, 1 forced (wait for the event), 2 event seen (release at this edge), 3 done
    int                 st = 0;
    reg [SLOTS-1:0]     v_iu;
    reg [SW-1:0]        v_slot;
    reg [SW:0]          v_f;
    reg [$bits(u_sl.g_core[0].cnt_q)-1:0] v_g;
    reg [C-1:0]         v_c;
    reg [IAU2_MTAG_W-1:0]    v_mr;
    reg [IAU2_DQ_TAG_W-1:0]  v_dp;
    reg [IAU2_DB_DATA_W-1:0] v_db;
    reg [IAU2_REG_ADDR_W-1:0] v_ra;
    reg [IAU2_DQ_TAG_W-1:0]  v_dq;
    bit                 ev, go, hit = 1'b0;
    always @(posedge clk) begin
        n <= n + 1;
        if (cs != "" && n >= at && st < 3) begin
            ev = 1'b0;
            go = 1'b0;
            case (cs)
                "slot_cons":   if (st == 0) begin           // a free slot's in-use bit set: free + in use = SLOTS + 1
                                   v_iu = u_st.inuse_q; v_iu[SLOTS-1] = 1'b1;
                                   go = !u_st.inuse_q[SLOTS-1];
                                   if (go) force u_st.inuse_q = v_iu;
                               end else ev = 1'b1;
                "count":       if (st == 0) begin           // slots' fresh counter one back: a slot both free and in use
                                   v_f = u_sl.fresh_q - 1'b1; go = u_sl.fresh_q != 0; if (go) force u_sl.fresh_q = v_f;
                               end else ev = 1'b1;
                "quar":        if (st == 0) begin go = 1'b1; force u_rg.g_cnt[IAU2_CNT_QUARANTINED].c_lo = '1; end
                               else ev = 1'b1;
                "take_inuse":  if (st == 0) begin           // the next take names a slot in use
                                   for (int i = 0; i < SLOTS; i++) if (u_st.inuse_q[i]) begin v_slot = SW'(i); go = 1'b1; end
                                   if (go) force u_sl.slot_next = v_slot;
                               end else ev = u_sl.take_v;
                "free_unused": if (st == 0) begin           // the next S3 free names a slot not in use
                                   go = !u_st.inuse_q[SLOTS-1];
                                   if (go) force u_st.s3_slot_q = SW'(SLOTS - 1);
                               end else ev = u_st.s3_free_q;
                "sq_bound":    if (st == 0) begin           // queue 0's sq_head POS behind appended
                                   v_c = u_qt.g_q[0].app_r - C'(POS); go = 1'b1; force u_qt.g_q[0].sqh_r = v_c;
                               end else ev = 1'b1;
                "cq_bound":    if (st == 0) begin           // queue 0's cq_reported POS behind appended
                                   v_c = u_qt.g_q[0].app_r - C'(POS); go = 1'b1; force u_qt.g_q[0].rep_r = v_c;
                               end else ev = 1'b1;
                // input faces: ready forced to 0 (the tb model then holds its offer), and the held offer's payload
                // changed for a cycle (rg_addr bit 0 lies below the register word, so regs decode the same word)
                "rg_hold":     if (st == 0) begin go = 1'b1; force iau2_tile.rg_ready = 1'b0; end
                               else if (!hit && iau2_tile.rg_valid) begin
                                   hit = 1'b1; v_ra = iau2_tile.rg_addr ^ IAU2_REG_ADDR_W'(1); force iau2_tile.rg_addr = v_ra;
                               end else ev = hit;
                "dq_hold":     if (st == 0) begin go = 1'b1; force iau2_tile.dq_ready = 1'b0; end
                               else if (!hit && iau2_tile.dq_valid) begin
                                   hit = 1'b1; v_dq = iau2_tile.dq_tag ^ IAU2_DQ_TAG_W'(1); force iau2_tile.dq_tag = v_dq;
                               end else ev = hit;
                "mr_hold":     if (st == 0) begin           // a held mr offer changes its tag
                                   go = iau2_tile.mr_valid && !iau2_tile.mr_ready;
                                   v_mr = iau2_tile.mr_tag ^ IAU2_MTAG_W'(1);
                                   if (go) force iau2_tile.mr_tag = v_mr;
                               end else ev = 1'b1;
                "dp_hold":     if (st == 0) begin
                                   go = iau2_tile.dp_valid && !iau2_tile.dp_ready;
                                   v_dp = iau2_tile.dp_tag ^ IAU2_DQ_TAG_W'(1);
                                   if (go) force iau2_tile.dp_tag = v_dp;
                               end else ev = 1'b1;
                "db_hold":     if (st == 0) begin
                                   go = iau2_tile.db_valid && !iau2_tile.db_ready;
                                   v_db = iau2_tile.db_data ^ IAU2_DB_DATA_W'(1);
                                   if (go) force iau2_tile.db_data = v_db;
                               end else ev = 1'b1;
                "fl_wrb":      if (st == 0) begin           // the FL head moves to the never-written last word
                                   go = u_sl.lcnt_q != 0 && !u_sl.fl_rd;
                                   if (go) force u_sl.head_q = SW'(SLOTS - 1);
                               end else ev = u_sl.fl_rd;
                "cn_wrb":      if (st == 0) begin           // the CANCEL read pointer moves to the never-written last word
                                   go = u_ct.ccnt_q != 0 && !u_ct.crd_q;
                                   if (go) force u_ct.crp_q = CAW'(CND - 1);
                               end else ev = u_ct.crd_q && iau2_tile.ph_rd;
                "cmd_rd":      if (st == 0) begin go = 1'b1; force iau2_tile.cr_slot = SW'(SLOTS - 1); end
                               else ev = iau2_tile.cr_v && iau2_tile.ph_rd;
                "ord_rd":      if (st == 0) begin go = 1'b1; force iau2_tile.orr_addr = '1; end      // last position, queue NQ-1
                               else ev = iau2_tile.orr_gnt;
                "rs_use":      if (st == 0) begin go = 1'b1; force u_st.s2_slot_q = SW'(SLOTS - 1); end
                               else ev = u_st.s2_v_q && u_st.s2_inuse_q;
                "js_legal":    if (st == 0) begin go = 1'b1; force u_in.js_q = '1; end else ev = 1'b1;
                "rr_legal":    if (st == 0) begin go = 1'b1; force u_rw.rr_q = '1; end else ev = 1'b1;
                "xs_legal":    if (st == 0) begin go = 1'b1; force u_ct.xs_q = '1; end else ev = 1'b1;
                "up_run":      if (st == 0) begin go = 1'b1; force u_qt.g_d[0].up_r = '1; end else ev = 1'b1;
                "mem_phase":   if (st == 0) begin           // CANCEL's listed reader (ctl crd_q) in a write cycle
                                   go = iau2_tile.ph_rd; if (go) force u_ct.crd_q = 1'b1;
                               end else ev = 1'b1;
                "mem_client":  if (st == 0) begin           // a CANCEL read cycle access by no listed reader
                                   go = !iau2_tile.ph_rd && !u_ct.crd_q; if (go) force u_ct.u_cn.en = 1'b1;
                               end else ev = 1'b1;
                "ph_agree":    if (st == 0) begin go = 1'b1; force u_st.wcyc = 1'b1; end else ev = 1'b1;   // wrong in read cycles
                "st_rr_legal": if (st == 0) begin go = 1'b1; force u_st.rr_q = '1; end else ev = 1'b1;
                "fetch_tile":  if (st == 0) begin           // from the first descriptor fetch on every tag looks free
                                   go = iau2_tile.f_mr_valid;
                                   if (go) force u_fe.tbusy_q = '0;
                               end else ev = n >= t0 + win;
                "rd_pq":       if (st == 0) begin           // an FL read returning (rd_q) while the prefetch queue holds 2
                                   go = u_sl.pqn_q == 2; if (go) force u_sl.rd_q = 1'b1;
                               end else ev = 1'b1;
                "gcnt":        if (st == 0) begin           // A-24: core 0's guaranteed count one up (the shadow count disagrees)
                                   v_g = u_sl.g_core[0].cnt_q + 1'b1; go = 1'b1; force u_sl.g_core[0].cnt_q = v_g;
                               end else ev = 1'b1;
                "free_pc":     if (st == 0) begin           // A-24: the store's free carries POOL 1 while no POOL slot is in use
                                   go = u_sl.pool_q == 0; if (go) force iau2_tile.free_pool = 1'b1;
                               end else ev = u_sl.free_v;
                "det_exec":    if (st == 0) begin           // T24: core 0's det flag up while the executor is IDLE
                                   go = u_ct.xs_q == u_ct.X_IDLE && u_ct.det_q == 0; if (go) force u_ct.det_q = 1;
                               end else ev = 1'b1;
                "none":        st = 3;                      // the clean run of run_inj.sh
                default:       $fatal(1, "INJ unknown case %s", cs);
            endcase
            if (st == 0 && go) begin st = 1; t0 = n; $display("INJ forced %s at cycle %0d", cs, n); end
            else if (st == 1 && ev) st = 2;
            else if (st == 2) begin
                release u_st.inuse_q; release u_sl.fresh_q; release u_rg.g_cnt[IAU2_CNT_QUARANTINED].c_lo;
                release u_sl.slot_next; release u_st.s3_slot_q; release u_qt.g_q[0].sqh_r; release u_qt.g_q[0].rep_r;
                release iau2_tile.rg_ready; release iau2_tile.dq_ready; release iau2_tile.rg_addr;
                release iau2_tile.dq_tag; release iau2_tile.mr_tag; release iau2_tile.dp_tag; release iau2_tile.db_data;
                release u_sl.head_q; release u_ct.crp_q; release iau2_tile.cr_slot; release iau2_tile.orr_addr;
                release u_st.s2_slot_q; release u_in.js_q; release u_rw.rr_q; release u_ct.xs_q;
                release u_qt.g_d[0].up_r; release u_ct.u_cn.en; release u_ct.crd_q; release u_st.wcyc; release u_st.rr_q;
                release u_fe.tbusy_q; release u_ct.det_q; release u_sl.rd_q; release u_sl.g_core[0].cnt_q;
                release iau2_tile.free_pool;
                st = 3;
                $display("INJ released %s at cycle %0d", cs, n);
            end
        end
    end
endmodule

bind iau2_tile iau2_inj #(.SLOTS(SLOTS), .POS(POS), .QPD(QPD)) u_inj (.clk(clk));

/* verilator coverage_on */
`default_nettype wire
