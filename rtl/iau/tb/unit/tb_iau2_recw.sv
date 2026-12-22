// Unit tb of iau2_recw (plan Task 13): models of the finisher (fn: S2 records in read cycles, a refused record is
// offered again later), intake (rj: one rejection at a time, held until taken; fetched[c] counts lines answered and
// passes a BUSY line only after its record was taken, B-050), ctl (lo: S2 records in read cycles, answers held in the
// other cycles; det, rw_reset, the DETACH life cycle), regs (core_act, ring bases, HOLD_CYC) and the mw face
// (back-pressure). A reference of every core's staging line (spec 3d, D-038, D-042, design.md B-104..B-116; the fit,
// close and reservation rule of C iau2_stage) predicts every ready and the content, address and earliest cycle of
// every line; the monitor checks each write A / write B against it, so every accepted record of a live core must
// appear exactly once, in order, at its position. Worlds: must (16 cores, 4,096 lines: directed tests, LAP wrap,
// fairness, rate, lo liveness (A-20), random) and small (2 cores, 8 lines: directed, lo liveness, random).
// Timing: the monitor acts at the posedge on the values before it; the program drives at the negedge.
`timescale 1ns/1ps
`default_nettype none
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */
/* verilator lint_off SELRANGE */

`include "tb_common.svh"

module rw_world #(
    parameter integer CORES     = 16,
    parameter integer REC_LINES = 4096,
    parameter integer PROG      = 0,      // 0 must program, 1 small program
    parameter integer NRAND     = 0       // random cycles
) (
    input logic clk
);
    `include "iau2_defs.vh"
    localparam integer CW = $clog2(CORES), RW = IAU2_REC_BITS, XW = IAU2_LINE_W, NP = XW / RW, IW = $clog2(REC_LINES);
    localparam integer NMXT = (IAU2_REC_BITS + IAU2_EXC_BITS) / IAU2_REC_BITS;   // positions of an exception record
    localparam integer LW = IAU2_LINE_ADDR_W, LNW = IAU2_LNW, HW = IAU2_HOLD_W, BEW = XW / 8;
    localparam integer FL = IAU2_REC_FLAGS_LSB, FW = IAU2_REC_FLAGS_W, C0 = IAU2_REC_CDW0_LSB;
    localparam integer BLO = IAU2_REC_CDW0_LSB / 8, BHI = RW / 8;
    localparam integer KL = IAU2_EXC_KIND_LSB, KWD = IAU2_EXC_KIND_W, LL = IAU2_EXC_LINE_LSB;
    localparam longint NEVER = 64'h3fff_ffff_ffff_ffff;
    localparam int     LIVE  = 32 * CORES + 64;       // a due line or a wanted FETCHED waits less (random phases)
    localparam int     TMO   = 200000;                // drain and wait timeout in cycles

    integer checks = 0;
    logic   done = 1'b0;
    longint cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;
    function automatic bit rnd(int p); return ($urandom % 100) < p; endfunction

    // ---- DUT -------------------------------------------------------------------------------------------------------
    logic rst_n = 1'b0, ph_q = 1'b0;
    always @(posedge clk) ph_q <= rst_n ? ~ph_q : 1'b0;   // the store's phase: write cycle first after reset
    wire  ph_rd = ph_q;
    logic [CORES-1:0] core_act = '0, det = '0;
    logic [LW-1:0]    base [CORES];
    logic [CORES*LW-1:0]  core_rec_line;
    always_comb for (int c = 0; c < CORES; c++) core_rec_line[c*LW +: LW] = base[c];
    logic [CORES*LNW-1:0] fetched = '0;
    logic [HW-1:0]    hold_cyc = '0;
    logic             fn_valid = 1'b0, fn_two = 1'b0, rj_valid = 1'b0, lo_valid = 1'b0, lo_s2 = 1'b0, lo_two = 1'b0;
    logic [CW-1:0]    fn_core = '0, rj_core = '0, lo_core = '0, rw_reset_core = '0;
    logic [2*RW-1:0]  fn_rec = '0, rj_rec = '0, lo_rec = '0;
    logic             rw_reset_v = 1'b0, mw_ready = 1'b1;
    wire              fn_ready, rj_ready, lo_ready, mw_valid;
    wire [CORES-1:0]  rw_busy;
    wire [LW-1:0]     mw_line;
    wire [XW-1:0]     mw_data;
    wire [BEW-1:0]    mw_be;
    iau2_recw #(.CORES(CORES), .REC_LINES(REC_LINES)) dut (.*);

    logic [BEW-1:0] be_b;
    always_comb for (int k = 0; k < BEW; k++) be_b[k] = (k >= BLO) && (k < BHI);
    function automatic logic [XW-1:0] bmask(logic [BEW-1:0] be);
        for (int k = 0; k < BEW; k++) bmask[k*8 +: 8] = {8{be[k]}};
    endfunction
    function automatic logic [LNW-1:0] fet(int c); return fetched[c*LNW +: LNW]; endfunction
    logic [LNW-1:0] fq_m [CORES] = '{default: '0};   // model of the DUT's registered count: fetched one cycle old, 0 after rw_reset
    function automatic logic [LNW-1:0] fqm(int c); return fq_m[c]; endfunction
    function automatic bit gt(logic [LNW-1:0] a, logic [LNW-1:0] b);   // a > b as cumulative counts
        logic [LNW-1:0] d = a - b;
        return d != '0 && !d[LNW-1];
    endfunction

    // ---- reference: one staging line per core ----------------------------------------------------------------------
    int             r_n [CORES], r_rv [CORES], r_fp [CORES], r_ix [CORES];
    bit             r_cl [CORES], r_lap [CORES];
    bit             r_sec [CORES][NP];
    logic [RW-1:0]  r_pos [CORES][NP];
    longint         r_last [CORES], r_due [CORES], r_lh [CORES];
    logic [LNW-1:0] r_fs [CORES];
    int             hold = 0;                          // HOLD_CYC as the program set it
    longint         last_a [CORES], last_st [CORES];   // cycle of the core's last write A, last staging
    logic [XW-1:0]  ln_last [CORES];                   // the core's last line as the host sees it
    longint         fw_t [CORES];                      // FETCHED wanted since (for the liveness check)
    int nst = 0, nout = 0, ndrop = 0, nlines = 0, nsndst = 0, ncap = 0, ncl = 0, nlcl = 0, nwres = 0, nfst = 0;
    int nrr = 0, nfn_ref = 0, nhold1 = 0, nbusy = 0;
    int bzr [CORES];                                   // lines of the core between its pick and its write B handshake
    logic [LW-1:0] la_line [CORES];                    // the core's last write A address
    bit  rr_on = 1'b0;
    int  pq_c [$];                                     // the picked line waiting for write A
    logic [LW-1:0] pq_a [$];
    logic [XW-1:0] pq_d [$];
    longint last_pk [CORES];                           // cycle of the core's last pick (send)
    logic [CORES-1:0] det_p = '0;                      // det in the cycle before
    int  rr_c [$];
    longint rr_t [$];
    bit live_on = 1'b0;
    bit bpend = 1'b0;
    logic [XW-1:0] bexp;
    logic [LW-1:0] bline;
    int  bcore;

    function automatic int occ(int c); return r_cl[c] ? NP : r_n[c]; endfunction
    function automatic bit fitn(int c, int k); return occ(c) + k + r_rv[c] <= NP; endfunction
    function automatic bit fitl(int c, int k); return occ(c) + k <= NP; endfunction
    function automatic bit fwant(int c);
        return core_act[c] && !det[c] && r_fp[c] == 0 && fqm(c) != r_fs[c] && fitn(c, 1);
    endfunction
    task automatic r_clear(int c);
        r_n[c] = 0; r_cl[c] = 0; r_fp[c] = 0; r_rv[c] = 0; r_due[c] = NEVER;
        for (int j = 0; j < NP; j++) begin r_sec[c][j] = 0; r_pos[c][j] = '0; end
    endtask
    task automatic r_reset(int c);
        r_clear(c);
        r_ix[c] = 0; r_lap[c] = 0; r_fs[c] = '0; r_last[c] = -1; r_lh[c] = 0;
    endtask
    // C iau2_fetch_cap: the first BUSY exception after the FETCHED position caps the count
    function automatic logic [LNW-1:0] r_cap(int c, output bit capped);
        logic [LNW-1:0] cnt = core_act[c] ? fqm(c) : r_fs[c], l;
        bit bz = 0;
        capped = 0;
        for (int e = r_fp[c]; e + 1 < NP && !bz; e++)
            if (r_sec[c][e+1]) begin
                if (r_pos[c][e+1][KL +: KWD] == IAU2_X_BUSY) begin bz = 1; l = r_pos[c][e+1][LL +: LNW]; end
            end
        if (bz && gt(cnt, l) && !gt(r_fs[c], l)) begin capped = 1; return l; end
        return cnt;
    endfunction
    function automatic logic [XW-1:0] r_line(int c, logic [LNW-1:0] cap);
        logic [RW-1:0] p;
        for (int j = 0; j < NP; j++) begin
            p = '0;
            if (j < r_n[c]) begin
                p = r_pos[c][j];
                if (r_fp[c] == j + 1) begin
                    p = '0;
                    p[C0 +: LNW] = cap;
                    p[FL +: FW] = IAU2_RF_VALID | IAU2_RF_FETCHED;
                end
                if (!r_sec[c][j]) p[FL +: FW] = (p[FL +: FW] & ~IAU2_RF_LAP) | (r_lap[c] ? IAU2_RF_LAP : {FW{1'b0}});
            end
            r_line[j*RW +: RW] = p;
        end
    endfunction
    task automatic r_stage(int c, logic [2*RW-1:0] rec, int k, bit lo, bit isf);
        int  p = r_n[c];
        bit  old = r_last[c] < 0 || cyc - r_last[c] > r_lh[c];
        if (isf) begin r_pos[c][p] = '0; r_fp[c] = p + 1; nfst++; end
        else begin
            r_pos[c][p] = rec[RW-1:0];
            if (k == 2) begin r_pos[c][p+1] = rec[2*RW-1:RW]; r_sec[c][p+1] = 1; end
        end
        if (lo) r_rv[c] = 0;
        if (old) r_due[c] = (cyc + 1 < r_due[c]) ? cyc + 1 : r_due[c];
        else if (p == 0) r_due[c] = cyc + (hold > 1 ? hold : 1);
        r_n[c] = p + k;
        if (r_n[c] == NP && cyc + 1 < r_due[c]) r_due[c] = cyc + 1;
        r_last[c] = cyc; r_lh[c] = hold;
        last_st[c] = cyc;
        nst++;
    endtask

    // ---- monitor ----------------------------------------------------------------------------------------------------
    always @(posedge clk)
        if (rst_n) begin
            bit af, bf, fst, t_fn, t_lo, t_rj, want;
            int sc, fc, kf, kl, rn;
            bit cl_fn, cl_lo, cl_rj, cl_la;
            af = mw_valid && mw_ready && mw_be == ~be_b;
            bf = mw_valid && mw_ready && mw_be == be_b;
            fst = dut.st_v && dut.st_f;
            fc  = dut.st_c;
            kf = fn_two ? 2 : 1;
            kl = lo_two ? 2 : 1;
            sc = -1;
            for (int c = 0; c < CORES; c++) begin
                `CHECK(dut.rw_busy[c] === (bzr[c] != 0), "A-18 rw_busy[c] = 1 from the pick of a line of c to the handshake of its write B")
                nbusy += bzr[c] != 0;
            end
            if (bf) bzr[bcore]--;
            // 1. readies against the lines at the start of the cycle (B-105..B-107, B-113)
            if (fn_valid)
                `CHECK(fn_ready == (det[fn_core] || fitn(fn_core, kf)),
                       "B-105..B-107 fn_ready = det or the record fits (resv kept free), from the core's line")
            if (fn_valid && !fn_ready && !fitl(fn_core, kf)) nfn_ref++;
            if (fn_valid && !fn_ready && fitl(fn_core, kf)) nwres++;
            if (lo_valid && lo_s2)
                `CHECK(lo_ready == (ph_rd && (det[lo_core] || fitl(lo_core, kl))),
                       "B-105, B-106 a lo S2 record is taken in its read cycle when it fits (reserved positions too)")
            if (lo_valid && !lo_s2) begin
                if (ph_rd) `CHECK(!lo_ready, "B-105 an answer is taken only in a write cycle")
                else if (det[lo_core]) `CHECK(lo_ready, "B-113 a det core's answer is taken and dropped")
                else if (lo_ready) `CHECK(fitl(lo_core, kl), "B-105 an answer is taken only when it fits")
            end
            if (rj_valid) begin
                if (ph_rd) `CHECK(!rj_ready, "B-105 a rejection is taken only in a write cycle")
                else if (det[rj_core]) `CHECK(rj_ready, "B-113 a det core's rejection is taken and dropped")
                else if (rj_ready) `CHECK(fitn(rj_core, 2), "B-105, B-107 a rejection is taken only when it fits")
            end
            if (fst) `CHECK(!ph_rd && fwant(fc),
                            "B-109 a FETCHED record is staged only in a write cycle, for an ACTIVE core whose count moved and whose line has none and room")
            t_fn = fn_valid && fn_ready && !det[fn_core];
            t_lo = lo_valid && lo_ready && !det[lo_core];
            t_rj = rj_valid && rj_ready && !det[rj_core];
            `CHECK(t_fn + t_lo + t_rj + fst <= 1, "B-105 one record staged per cycle")
            if (!ph_rd) begin
                want = (rj_valid && !det[rj_core] && fitn(rj_core, 2)) || (lo_valid && !lo_s2 && !det[lo_core] && fitl(lo_core, kl));
                for (int c = 0; c < CORES; c++) want |= fwant(c);
                if (want) `CHECK(t_rj + t_lo + fst == 1, "B-105 a write cycle stages one of rj, answer, FETCHED that fit")
            end
            // closes (start of cycle): a record that does not fit its line (B-106)
            cl_fn = fn_valid && !det[fn_core] && !fitl(fn_core, kf);
            cl_lo = lo_valid && lo_s2 && ph_rd && !det[lo_core] && !fitl(lo_core, kl);
            cl_rj = !ph_rd && rj_valid && !det[rj_core] && !fitl(rj_core, 2);
            cl_la = !ph_rd && lo_valid && !lo_s2 && !det[lo_core] && !fitl(lo_core, kl);
            // liveness (random phases): due lines and wanted FETCHED records move
            for (int c = 0; c < CORES; c++) begin
                if (live_on && !det[c] && r_due[c] != NEVER)
                    `CHECK(cyc - r_due[c] < LIVE, "B-112 a due line is sent (round robin, bounded)")
                if (!fwant(c)) fw_t[c] = cyc;
                else if (live_on) `CHECK(cyc - fw_t[c] < LIVE, "B-110 a moved count is staged (bounded)")
            end
            // 2. write B, write A of the line picked before, then the pick of this cycle (the send cycle of sc)
            if (bf) begin
                `CHECK(bpend && mw_line == bline && (mw_data & bmask(be_b)) == (bexp & bmask(be_b)),
                       "B-111 write B: position 0 bytes 8-15 of the line just written, same address")
                ln_last[bcore] = bexp;
                bpend = 0;
            end
            if (af) begin
                `CHECK(!bpend && pq_c.size() == 1, "B-111 write A of the picked line; its write B came before")
                `CHECK(mw_line == pq_a[0], "B-104, B-111, B-115 address rec_base + idx (of the ring at the pick), lines in order")
                `CHECK((mw_data & ~bmask(be_b)) == (pq_d[0] & ~bmask(be_b)),
                       "B-104, B-109, B-111, B-114 write A: every staged record (none lost), LAP, FETCHED count, zero padding")
                bpend = 1; bexp = pq_d[0]; bline = mw_line; bcore = pq_c[0];
                last_a[bcore] = cyc;
                la_line[bcore] = mw_line;
                if (rr_on) begin rr_c.push_back(bcore); rr_t.push_back(cyc); end
                pq_c.delete(); pq_a.delete(); pq_d.delete();
            end
            if (dut.pk) begin
                bit capd;
                logic [LNW-1:0] cap;
                sc = dut.sel;
                `CHECK(pq_c.size() == 0, "B-112 one picked line waits for write A")
                `CHECK(!det_p[sc], "B-113 no line of a det core is picked (det registered: from the cycle after it rises)")
                `CHECK(r_n[sc] > 0, "B-111 a sent line has a record")
                `CHECK(cyc >= r_due[sc], "B-108 a line is not sent before it is due")
                cap = r_cap(sc, capd);
                ncap += capd;
                bzr[sc]++;
                pq_c.push_back(sc); pq_a.push_back(base[sc] + LW'(r_ix[sc])); pq_d.push_back(r_line(sc, cap));
                for (int j = 0; j < r_n[sc]; j++) nout += !r_sec[sc][j] && r_fp[sc] != j + 1;
                if (r_fp[sc] != 0) r_fs[sc] = cap;
                rn = r_rv[sc];
                r_clear(sc);
                r_rv[sc] = rn;         // A-20: the reservation is held across lines until a lo record is staged
                r_ix[sc] = (r_ix[sc] + 1) % REC_LINES;
                if (r_ix[sc] == 0) r_lap[sc] = !r_lap[sc];
                last_pk[sc] = cyc;
                nlines++;
            end
            // 3. the record staged in this cycle; a record arriving in its core's send cycle opens the next line
            if (fn_valid && fn_ready) begin
                if (det[fn_core]) ndrop++; else r_stage(fn_core, fn_rec, kf, 0, 0);
                nsndst += !det[fn_core] && fn_core == sc;
            end
            if (lo_valid && lo_ready) begin
                if (det[lo_core]) ndrop++; else r_stage(lo_core, lo_rec, kl, 1, 0);
                nsndst += !det[lo_core] && lo_core == sc;
            end
            if (rj_valid && rj_ready) begin
                if (det[rj_core]) ndrop++; else r_stage(rj_core, rj_rec, 2, 0, 0);
                nsndst += !det[rj_core] && rj_core == sc;
            end
            if (fst) begin r_stage(fc, '0, 1, 0, 1); nsndst += fc == sc; end
            // 4. closes: not the core sent this cycle; the closed flag not on a core that staged (lo reserves anyway)
            if (cl_fn && fn_core != sc && last_st[fn_core] != cyc) begin
                r_cl[fn_core] = 1; if (cyc + 1 < r_due[fn_core]) r_due[fn_core] = cyc + 1; ncl++;
            end
            if (cl_rj && rj_core != sc && last_st[rj_core] != cyc) begin
                r_cl[rj_core] = 1; if (cyc + 1 < r_due[rj_core]) r_due[rj_core] = cyc + 1; ncl++;
            end
            if ((cl_lo || cl_la) && lo_core != sc) begin
                if (last_st[lo_core] != cyc) begin
                    r_cl[lo_core] = 1; if (cyc + 1 < r_due[lo_core]) r_due[lo_core] = cyc + 1;
                end
                nlcl++;
            end
            if (cl_lo || cl_la) r_rv[lo_core] = NMXT;   // A-20: a lo refusal reserves two positions (also in the send cycle)
            // 5. rw_reset clears the core's record writer state (B-113)
            if (rw_reset_v) r_reset(rw_reset_core);
            det_p = det;
            for (int c = 0; c < CORES; c++) fq_m[c] = (rw_reset_v && rw_reset_core == c) ? '0 : fet(c);
        end

    // ---- record makers ----------------------------------------------------------------------------------------------
    function automatic logic [RW-1:0] mk_pos(logic [FW-1:0] fl);
        logic [RW-1:0] p;
        p = {$urandom, $urandom, $urandom, $urandom};
        p[FL +: FW] = fl | (rnd(20) ? IAU2_RF_LAP : {FW{1'b0}});   // a stray LAP from the producer is overwritten
        return p;
    endfunction
    function automatic logic [2*RW-1:0] mk_plain();
        return {{RW{1'b0}}, mk_pos(IAU2_RF_VALID)};
    endfunction
    function automatic logic [2*RW-1:0] mk_exc(logic [KWD-1:0] kind, logic [LNW-1:0] line, bit half);
        logic [RW-1:0] x = '0;
        x[IAU2_EXC_SLOT_LSB +: IAU2_EXC_SLOT_W]     = $urandom;
        x[KL +: KWD]                                = kind;
        x[IAU2_EXC_DRIVE_LSB +: IAU2_EXC_DRIVE_W]   = $urandom;
        x[IAU2_EXC_NOTICES_LSB +: IAU2_EXC_NOTICES_W] = $urandom;
        x[IAU2_EXC_HALF_LSB +: IAU2_EXC_HALF_W]     = half;
        x[LL +: LNW]                                = line;
        x[IAU2_EXC_TIMEOUTS_LSB +: IAU2_EXC_TIMEOUTS_W] = $urandom;
        return {x, mk_pos(IAU2_RF_VALID | IAU2_RF_EXC)};
    endfunction
    function automatic logic [LW-1:0] mk_base(int c, int gen);   // rings apart, each straddling a carry
        logic [LW-1:0] b0 = {$urandom, $urandom};
        b0 = b0 & ~((LW'(1) << (CW + IW + 4)) - 1);
        return b0 + LW'(((gen % 2) * CORES + c) * 2 * REC_LINES + REC_LINES / 2);
    endfunction

    // ---- program helpers (at the negedge) ---------------------------------------------------------------------------
    task automatic set_hold(int h); hold = h; hold_cyc = h; endtask
    task automatic to_rd(); @(negedge clk); while (!ph_rd) @(negedge clk); endtask
    task automatic to_wr(); @(negedge clk); while (ph_rd) @(negedge clk); endtask
    task automatic set_fet(int c, int v); fetched[c*LNW +: LNW] = v; endtask
    // offer an S2 record in the next read cycle; ok = taken
    task automatic fn_put(int c, logic [2*RW-1:0] rec, bit two, output bit ok, output longint t);
        to_rd();
        fn_valid = 1; fn_core = c; fn_rec = rec; fn_two = two;
        #1 ok = fn_ready; t = cyc;
        @(negedge clk) fn_valid = 0;
    endtask
    task automatic lo_put(int c, logic [2*RW-1:0] rec, bit two, output bit ok, output longint t);
        to_rd();
        lo_valid = 1; lo_s2 = 1; lo_core = c; lo_rec = rec; lo_two = two;
        #1 ok = lo_ready; t = cyc;
        @(negedge clk) begin lo_valid = 0; lo_s2 = 0; end
    endtask
    // present a rejection until taken
    task automatic rj_put(int c, logic [2*RW-1:0] rec, output longint t);
        int n = 0;
        @(negedge clk);
        rj_valid = 1; rj_core = c; rj_rec = rec;
        #1 while (!rj_ready) begin @(negedge clk); #1 n++; `CHECK(n < TMO, "rj taken") end
        t = cyc;
        @(negedge clk) rj_valid = 0;
    endtask
    task automatic wait_sent(int c, longint since);
        int n = 0;
        while (last_a[c] <= since) begin @(negedge clk); n++; `CHECK(n < TMO, "wait for a line") end
        @(negedge clk);   // write B
    endtask
    task automatic drain(string m);
        int n = 0;
        bit busy;
        fn_valid = 0; lo_valid = 0; lo_s2 = 0; rj_valid = 0;
        do begin
            @(negedge clk);
            mw_ready = 1;
            busy = bpend;
            for (int c = 0; c < CORES; c++) busy |= (r_n[c] != 0 && !det[c]) || fwant(c);
            n++;
            `CHECK(n < TMO, m)
        end while (busy);
        repeat (2) @(negedge clk);
    endtask

    // ---- models for the random phases (called at each negedge) ------------------------------------------------------
    int  st_c [CORES];                 // 0 FREE, 1 ACTIVE, 2 DETACHING (DETACH taken), 3 det
    int  gen  [CORES];
    int  il [CORES], ih [CORES];       // intake: line and half of the core's next descriptor
    int  j_c = -1, j_left = 0;         // intake job: core, cycles left (rejection: until taken)
    bit  j_rej = 0;
    bit  ans_v = 0;                    // ctl: an answer waits
    logic [2*RW-1:0] ans_rec;
    logic [CW-1:0]   ans_c;
    int  d_c = -1, d_ph = 0, d_left = 0;   // DETACH in progress: core, phase, cycles left
    int  p_fn = 40, p_lo = 10, p_ans = 5, p_in = 50, p_rej = 30, p_mw = 70, p_det = 1;
    task automatic m_step();
        // the last cycle's handshakes
        if (rj_valid && rj_ready) begin rj_valid = 0; j_left = 0; end
        if (lo_valid && !lo_s2 && lo_ready) ans_v = 0;
        fn_valid = 0; lo_valid = 0; lo_s2 = 0;
        mw_ready = rnd(p_mw);
        // intake: one descriptor at a time; a line counts once both halves are answered (B-050)
        if (j_c >= 0 && !rj_valid && j_left == 0) begin
            if (ih[j_c] == 1) begin il[j_c]++; ih[j_c] = 0; set_fet(j_c, il[j_c]); end
            else ih[j_c] = 1;
            j_c = -1;
        end
        if (j_c >= 0 && !rj_valid && j_left > 0) j_left--;
        if (j_c < 0 && rnd(p_in)) begin
            int c = $urandom % CORES;
            if (st_c[c] == 1) begin
                j_c = c;
                if (rnd(p_rej)) begin
                    rj_valid = 1; rj_core = c;
                    rj_rec = rnd(70) ? mk_exc(IAU2_X_BUSY, il[c], ih[c]) : mk_exc(IAU2_X_BAD_DESC, 0, 0);
                end else j_left = $urandom % 3;
            end
        end
        // ctl: an answer (held until taken), S2 records in read cycles without a finisher record
        if (!ans_v && rnd(p_ans)) begin
            int c = $urandom % CORES;
            if (st_c[c] != 0) begin ans_v = 1; ans_c = c; ans_rec = mk_plain(); end
        end
        if (ph_rd && rnd(p_fn)) begin
            int c = $urandom % CORES;
            if (st_c[c] != 0) begin
                fn_valid = 1; fn_core = c; fn_two = rnd(25);
                fn_rec = fn_two ? mk_exc(IAU2_X_ERROR, 0, 0) : mk_plain();
            end
        end
        if (ph_rd && !fn_valid && rnd(p_lo)) begin
            int c = $urandom % CORES;
            if (st_c[c] != 0) begin
                lo_valid = 1; lo_s2 = 1; lo_core = c; lo_two = rnd(60);
                lo_rec = lo_two ? mk_exc(rnd(50) ? IAU2_X_TIMEOUT : IAU2_X_ABORTED, 0, 0) : mk_plain();
            end
        end
        if (!lo_valid && ans_v) begin lo_valid = 1; lo_s2 = 0; lo_core = ans_c; lo_rec = ans_rec; lo_two = 0; end
        // DETACH life cycle: taken at intake (ACTIVE -> DETACHING, fetched 0), ctl exec (det), rw_reset, FREE, again
        rw_reset_v = 0;
        if (d_c < 0 && rnd(p_det)) begin
            int c = $urandom % CORES;
            if (st_c[c] == 1 && j_c != c) begin
                d_c = c; d_ph = 0; st_c[c] = 2; core_act[c] = 0; set_fet(c, 0); il[c] = 0; ih[c] = 0;
                d_left = $urandom % 60;
            end
        end else if (d_c >= 0) begin
            if (d_left > 0) d_left--;
            else case (d_ph)
                0: begin det[d_c] = 1; st_c[d_c] = 3; d_ph = 1; d_left = $urandom % 60; end
                1: if (!(ans_v && ans_c == d_c)) begin rw_reset_v = 1; rw_reset_core = d_c; d_ph = 2; end
                2: begin det[d_c] = 0; st_c[d_c] = 0; gen[d_c]++; base[d_c] = mk_base(d_c, gen[d_c]); d_ph = 3;
                         d_left = $urandom % 8; end
                default: begin st_c[d_c] = 1; core_act[d_c] = 1; d_c = -1; end
            endcase
        end
    endtask
    task automatic random_phase(int n);
        for (int c = 0; c < CORES; c++) begin il[c] = fet(c); ih[c] = 0; end   // intake continues the counts
        live_on = 1;
        for (int i = 0; i < n; i++) begin
            @(negedge clk);
            if (i % 1500 == 0) set_hold($urandom % 4 == 0 ? 0 : $urandom % 40);
            m_step();
        end
        live_on = 0;
        // finish: the intake job, a DETACH in progress, the answer
        while (j_c >= 0 || d_c >= 0 || ans_v) begin
            @(negedge clk);
            p_in = 0; p_det = 0; p_fn = 0; p_lo = 0; p_ans = 0;
            m_step();
        end
        drain("random phase drains");
    endtask

    `include "rw_prog.svh"
endmodule

module tb_iau2_recw;
    logic clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, checks;

    rw_world #(.CORES(16), .REC_LINES(4096), .PROG(0), .NRAND(30000)) u_must (.clk(clk));
    rw_world #(.CORES(2), .REC_LINES(8), .PROG(1), .NRAND(20000)) u_small (.clk(clk));

    initial begin
        `TB_BEGIN
        #1 wait (u_must.done && u_small.done);
        checks = u_must.checks + u_small.checks;
        `TB_END("iau2_recw")
    end
endmodule

`default_nettype wire
