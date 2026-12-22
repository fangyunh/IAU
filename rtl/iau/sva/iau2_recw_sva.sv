// Bound assertions and cover points of iau2_recw (plan Task 13; design.md B-104..B-116, 5.3, 6; D-042, A-10, A-11).
// Neighbour contract: an S2 record (fn, or lo with lo_s2) only in a read cycle, never two at once.
// Staging port (B-105): at most one record staged per cycle; FETCHED only in write cycles; nothing staged for a det
// core; rj, the lo answer and the FETCHED class each wait at most 5 cycles (taken within 6) while they fit.
// Face (B-111, B-114, B-115), checked on an independent shadow built from the writes: after write A of a line comes
// write B of the same line (no other write between), B held stable under back-pressure; each core's lines go to
// rec_base + idx with idx 0, 1, .. REC_LINES-1, 0, .. (once per lap, in order, inside the ring); on the line as the
// host sees it (A bytes, then B bytes): LAP = the lap in every record's flags, an exception's second position has a
// zero flags byte, positions after the last record are zero; FETCHED never decreases and no FETCHED covers the line
// of a BUSY exception before it (earlier lines, earlier in its line) or of a BUSY waiting on rj at the send.
// No line of a det core is picked (det registered: from the cycle after it rises); a due line has a record.
// Write A and write B are held stable under back-pressure; at most one picked line waits for write A.
`default_nettype none
/* verilator coverage_off */   // bind-module wires and shadows are not RTL code coverage; its cover points still count
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */

module iau2_recw_sva #(
    // every width comes from the bind (the block's layout-derived localparams), none has a default
    parameter integer CORES,
    parameter integer REC_LINES,
    parameter integer CW,
    parameter integer RW,
    parameter integer XW,
    parameter integer NP,
    parameter integer NB,
    parameter integer LW,
    parameter integer LNW,
    parameter integer BEW,
    parameter integer NMX,          // positions of the largest record (A-20 reservation)
    parameter integer G_LAST        // the last write-cycle round robin code (G_RJ, G_LO, G_F: the block's localparams)
) (
    input wire                 clk,
    input wire                 rst_n,
    input wire                 ph_rd,
    input wire [CORES-1:0]     det,
    input wire [CORES*LW-1:0]  core_rec_line,
    input wire                 fn_valid,
    input wire [CW-1:0]        fn_core,
    input wire                 fn_ready,
    input wire                 rj_valid,
    input wire [CW-1:0]        rj_core,
    input wire [2*RW-1:0]      rj_rec,
    input wire                 rj_ready,
    input wire                 lo_valid,
    input wire                 lo_s2,
    input wire [CW-1:0]        lo_core,
    input wire                 lo_ready,
    input wire                 rw_reset_v,
    input wire [CW-1:0]        rw_reset_core,
    input wire                 mw_valid,
    input wire [LW-1:0]        mw_line,
    input wire [XW-1:0]        mw_data,
    input wire [BEW-1:0]       mw_be,
    input wire                 mw_ready,
    input wire [CORES-1:0]     rw_busy,
    // internal
    input wire                 pk,
    input wire                 a_q,
    input wire                 b_q,
    input wire [CW-1:0]        ac_q,
    input wire [CW-1:0]        bc_q,
    input wire [CW-1:0]        sel,
    input wire                 st_v,
    input wire                 st_f,
    input wire                 st_lo,
    input wire [CW-1:0]        st_c,
    input wire                 s2_st,
    input wire                 gr_rj,
    input wire                 gr_lo,
    input wire                 gr_f,
    input wire [CORES-1:0]     fw,
    input wire [CORES-1:0]     due_a,
    input wire [CORES*NB-1:0]  ns_a,
    input wire [CORES-1:0]     f2_a,
    input wire                 lo_fit,
    input wire                 ncl_v,
    input wire                 lcl_v,
    input wire [CORES*NB-1:0]  fp_a,
    input int                  rr_q            // int: no RTL state width can be truncated here
);
    `include "iau2_defs.vh"
    localparam integer FL = IAU2_REC_FLAGS_LSB, FW = IAU2_REC_FLAGS_W;
    localparam integer BLO = IAU2_REC_CDW0_LSB / 8, BHI = RW / 8;
    localparam integer KL = IAU2_EXC_KIND_LSB, KWD = IAU2_EXC_KIND_W, LL = IAU2_EXC_LINE_LSB;
    localparam int     WMAX = 5;                         // B-105: at most 5 cycles not taken while fitting
    logic [BEW-1:0] be_b;
    always_comb for (int k = 0; k < BEW; k++) be_b[k] = (k >= BLO) && (k < BHI);

    // ---- T19 (V5.11, C4.5): the write-cycle round robin state is one of its codes --------------------------------
    a_rr_legal: assert property (@(posedge clk) disable iff (!rst_n) rr_q <= G_LAST);

    // ---- neighbour contract ---------------------------------------------------------------------------------------
    a_fn_rd:  assert property (@(posedge clk) disable iff (!rst_n) fn_valid |-> ph_rd);
    a_lo_rd:  assert property (@(posedge clk) disable iff (!rst_n) (lo_valid && lo_s2) |-> ph_rd);
    a_s2_one: assert property (@(posedge clk) disable iff (!rst_n) !(fn_valid && lo_valid && lo_s2));

    // ---- staging port (B-105, B-113) ------------------------------------------------------------------------------
    a_stage1: assert property (@(posedge clk) disable iff (!rst_n) !(s2_st && (gr_rj || gr_lo || gr_f)));
    a_f_wr:   assert property (@(posedge clk) disable iff (!rst_n) (st_v && st_f) |-> !ph_rd);
    a_st_det: assert property (@(posedge clk) disable iff (!rst_n) st_v |-> !det[st_c]);
    logic [CORES-1:0] det_pv;                         // det in the cycle before (an independent copy)
    always @(posedge clk) det_pv <= rst_n ? det : '0;
    a_pk_det: assert property (@(posedge clk) disable iff (!rst_n) pk |-> !det_pv[sel]);   // det registered for the pick
    int w_rj, w_lo, w_f;
    always @(posedge clk)
        if (!rst_n) begin w_rj <= 0; w_lo <= 0; w_f <= 0; end
        else begin
            w_rj <= (rj_valid && !det[rj_core] && f2_a[rj_core] && !rj_ready) ? w_rj + 1 : 0;
            w_lo <= (lo_valid && !lo_s2 && !det[lo_core] && lo_fit && !lo_ready) ? w_lo + 1 : 0;
            w_f  <= ((|fw) && !(st_v && st_f)) ? w_f + 1 : 0;
        end
    a_w_rj: assert property (@(posedge clk) disable iff (!rst_n) w_rj <= WMAX);
    a_w_lo: assert property (@(posedge clk) disable iff (!rst_n) w_lo <= WMAX);
    a_w_f:  assert property (@(posedge clk) disable iff (!rst_n) w_f <= WMAX);
    // B-110: the FETCHED class is a per-core round robin: while core c wants a FETCHED grant, at most CORES-1 grants
    // go to other cores before c gets one (the count restarts when c stops wanting)
    logic [CORES-1:0] frr_nz;
    for (genvar g = 0; g < CORES; g++) begin : g_frr
        int nf;
        assign frr_nz[g] = nf != 0;
        always @(posedge clk)
            if (!rst_n || !fw[g] || (st_v && st_f && st_c == g)) nf <= 0;
            else if (st_v && st_f) nf <= nf + 1;
        a_frr: assert property (@(posedge clk) disable iff (!rst_n) nf <= CORES - 1);
        iau2_cov_pt #(.SITE("c_frr"), .IDX(g)) c_frr (.clk(clk), .rst_n(rst_n), .ev(nf != 0));   // one point per core
    end
    bit frr_hit;                                      // c_frr seen; tb_iau2_recw CHECKs it at its end (the runner lists no covers)
    always @(posedge clk) if (|frr_nz) frr_hit <= 1'b1;
    // A-20: a refused lo record reserves NMX positions until a lo record of its core is staged; from the core's next
    // send on, its line holds at most NP - NMX positions, so the refused record fits at its next offer (B-143)
    logic [CORES-1:0] w_resv2;                        // c_resv2's event per core, also read by the tile tb (resv2's window)
    for (genvar g = 0; g < CORES; g++) begin : g_resv
        bit rf, rs;                                   // refused and no lo record staged since; and a send since
        always @(posedge clk)
            if (!rst_n || (rw_reset_v && rw_reset_core == g) || (st_v && st_lo && st_c == g)) begin rf <= 0; rs <= 0; end
            else begin
                if (lcl_v && lo_core == g) rf <= 1'b1;
                if (rf && pk && sel == g) rs <= 1'b1;
            end
        a_resv: assert property (@(posedge clk) disable iff (!rst_n) rs |-> ns_a[g*NB +: NB] <= NP - NMX);
        assign w_resv2[g] = rs && fn_valid && fn_core == g && !fn_ready;
        iau2_cov_pt #(.SITE("c_resv2"), .IDX(g)) c_resv2 (.clk(clk), .rst_n(rst_n), .ev(w_resv2[g]));   // per core
    end
    for (genvar g = 0; g < CORES; g++) begin : g_due
        a_due_nz: assert property (@(posedge clk) disable iff (!rst_n) due_a[g] |-> ns_a[g*NB +: NB] != '0);
    end

    // ---- face: write A then write B of the same line (B-111, B-114) -----------------------------------------------
    wire wa = mw_valid && mw_ready && mw_be == ~be_b;
    wire wb = mw_valid && mw_ready && mw_be == be_b;
    a_be:    assert property (@(posedge clk) disable iff (!rst_n) mw_valid |-> (mw_be == be_b || mw_be == ~be_b));
    a_a_b:   assert property (@(posedge clk) disable iff (!rst_n) wa |=> (mw_valid && mw_be == be_b && mw_line == $past(mw_line)));
    a_b_hold: assert property (@(posedge clk) disable iff (!rst_n)
        (mw_valid && mw_be == be_b && !mw_ready) |=> (mw_valid && mw_be == be_b && $stable(mw_line) && $stable(mw_data)));
    a_a_hold: assert property (@(posedge clk) disable iff (!rst_n)
        (mw_valid && mw_be == ~be_b && !mw_ready) |=> (mw_valid && mw_be == ~be_b && $stable(mw_line) && $stable(mw_data)));
    a_rate:  assert property (@(posedge clk) disable iff (!rst_n) wa |=> !wa);
    a_xv:    assert property (@(posedge clk) disable iff (!rst_n) !$isunknown({mw_valid, fn_ready, rj_ready, lo_ready}));
    a_xd:    assert property (@(posedge clk) disable iff (!rst_n) mw_valid |-> !$isunknown({mw_line, mw_be, mw_data}));

    // ---- shadow per core, advanced at the pick (the send cycle): ring position and lap; FETCHED at write B -------
    int unsigned       sh_ix [CORES];
    bit                sh_lap[CORES];
    logic [LNW-1:0]    sh_fs [CORES];
    bit                pk_v, pk_rst, pk_pbz;    // a picked line waits for write A; its core's rw_reset since the pick
    int                pk_c;
    logic [LW-1:0]     pk_line;
    bit                pk_lap;
    logic [LNW-1:0]    pk_pl;                   // a BUSY waited on rj for the picked core at the pick: its line
    logic [XW-1:0]     ln;                      // the line of the pending B: A bytes now, B bytes at write B
    int                ln_c;
    bit                ln_lap, ln_rst, ln_pbz;
    logic [LNW-1:0]    ln_pl;
    function automatic bit gt(logic [LNW-1:0] a, logic [LNW-1:0] b);   // a > b as cumulative counts (mod 2^LNW)
        logic [LNW-1:0] d = a - b;
        return d != '0 && !d[LNW-1];
    endfunction
    always @(posedge clk)
        if (!rst_n) begin
            for (int c = 0; c < CORES; c++) begin sh_ix[c] = 0; sh_lap[c] = 0; sh_fs[c] = '0; end
            pk_v = 0;
        end else begin
            if (wb) begin
                bit sec, fseen, done;
                logic [RW-1:0] p;
                logic [LNW-1:0] fc, fs0;
                fs0 = sh_fs[ln_c];                  // the FETCHED of the core's earlier lines (0 after a rw_reset)
                for (int k = 0; k < BEW; k++) if (mw_be[k]) ln[k*8 +: 8] = mw_data[k*8 +: 8];
                sec = 0; fseen = 0; done = 0; fc = '0;
                for (int j = 0; j < NP; j++) begin
                    p = ln[j*RW +: RW];
                    if (sec) begin
                        a_sec0: assert (p[FL +: FW] == '0) else $error("B-111 exception second position with flags");
                        if (ln[(j-1)*RW + FL +: FW] & IAU2_RF_EXC && p[KL +: KWD] == IAU2_X_BUSY) begin
                            a_cap_prev: assert (!gt(fs0, p[LL +: LNW]))
                                else $error("B-115 FETCHED %0d reported before the BUSY of line %0d", fs0, p[LL +: LNW]);
                            a_cap_line: assert (!fseen || !gt(fc, p[LL +: LNW]))
                                else $error("B-109 FETCHED %0d ahead of the BUSY of line %0d in its line", fc, p[LL +: LNW]);
                        end
                        sec = 0;
                    end else if (done || !(p[FL +: FW] & IAU2_RF_VALID)) begin
                        a_pad: assert (p == '0) else $error("B-111 position %0d after the last record not zero", j);
                        done = 1;
                    end else begin
                        a_lap: assert (((p[FL +: FW] & IAU2_RF_LAP) != 0) == ln_lap)
                            else $error("B-104 core %0d LAP %0d expected", ln_c, ln_lap);
                        if (p[FL +: FW] & IAU2_RF_FETCHED) begin
                            a_fone: assert (!fseen) else $error("B-109 two FETCHED records in a line");
                            fseen = 1;
                            fc = p[IAU2_REC_CDW0_LSB +: LNW];
                        end
                        sec = (p[FL +: FW] & IAU2_RF_EXC) != 0;
                    end
                end
                a_nostr: assert (!sec) else $error("B-106 an exception straddles the line end");
                a_first: assert ((ln[FL +: FW] & IAU2_RF_VALID) != 0) else $error("B-111 a line without a record");
                if (fseen) begin
                    a_fmono: assert (!gt(fs0, fc))
                        else $error("B-115 core %0d FETCHED decreased %0d -> %0d", ln_c, fs0, fc);
                    a_fpend: assert (!ln_pbz || !gt(fc, ln_pl))
                        else $error("B-109 FETCHED %0d covers a waiting BUSY of line %0d", fc, ln_pl);
                    if (!ln_rst) sh_fs[ln_c] = fc;
                end
            end
            if (wa) begin
                a_pkd: assert (pk_v) else $error("B-115 a write A without a picked line");
                a_ring: assert (mw_line == pk_line)
                    else $error("B-115 core %0d line %0h, expected rec_base + idx %0h", pk_c, mw_line, pk_line);
                for (int k = 0; k < BEW; k++) ln[k*8 +: 8] = mw_be[k] ? mw_data[k*8 +: 8] : 8'h00;
                ln_c = pk_c; ln_lap = pk_lap; ln_rst = pk_rst; ln_pbz = pk_pbz; ln_pl = pk_pl;
                pk_v = 0;
            end
            if (pk) begin
                a_pk1: assert (!pk_v) else $error("B-112 a pick while a picked line waits");
                pk_c = sel;
                pk_line = core_rec_line[sel*LW +: LW] + LW'(sh_ix[sel]);
                pk_lap = sh_lap[sel];
                pk_rst = 0;
                pk_pbz = rj_valid && rj_core == sel && rj_rec[RW + KL +: KWD] == IAU2_X_BUSY;
                pk_pl  = rj_rec[RW + LL +: LNW];
                if (sh_ix[sel] == REC_LINES - 1) begin sh_ix[sel] = 0; sh_lap[sel] = !sh_lap[sel]; end
                else sh_ix[sel] = sh_ix[sel] + 1;
                pk_v = 1;
            end
            if (rw_reset_v) begin
                sh_ix[rw_reset_core] = 0; sh_lap[rw_reset_core] = 0; sh_fs[rw_reset_core] = '0;
                if (rw_reset_core == pk_c) pk_rst = 1;
                if (rw_reset_core == ln_c) ln_rst = 1;
            end
        end

    // ---- A-18 (Task 16 carry): rw_busy = the registers, and = a shadow (set at the pick, cleared at write B's handshake)
    for (genvar g = 0; g < CORES; g++) begin : g_busy
        // wiring check only: rw_busy is the registers by construction; a_busy_sh below is the independent check
        a_busy_reg: assert property (@(posedge clk) disable iff (!rst_n)
            rw_busy[g] == ((a_q && ac_q == g) || (b_q && bc_q == g)));
    end
    int bz_n [CORES];
    always @(posedge clk)
        if (!rst_n) for (int c = 0; c < CORES; c++) bz_n[c] <= 0;
        else for (int c = 0; c < CORES; c++) bz_n[c] <= bz_n[c] + ((pk && sel == c) ? 1 : 0) - ((wb && ln_c == c) ? 1 : 0);
    for (genvar g = 0; g < CORES; g++) begin : g_busy_sh
        a_busy_sh: assert property (@(posedge clk) disable iff (!rst_n) rw_busy[g] == (bz_n[g] != 0));
        a_busy_le2: assert property (@(posedge clk) disable iff (!rst_n) bz_n[g] <= 2);
    end

    // ---- cover points ---------------------------------------------------------------------------------------------
    c_close:  cover property (@(posedge clk) disable iff (!rst_n) ncl_v);
    c_lclose: cover property (@(posedge clk) disable iff (!rst_n) lcl_v);
    c_resv:   cover property (@(posedge clk) disable iff (!rst_n) fn_valid && !fn_ready && !ncl_v && !det[fn_core]);
    c_fstage: cover property (@(posedge clk) disable iff (!rst_n) st_v && st_f);
    c_wrap:   cover property (@(posedge clk) disable iff (!rst_n) wb && ln_lap);
    c_drop:   cover property (@(posedge clk) disable iff (!rst_n) fn_valid && det[fn_core]);
    c_reset:  cover property (@(posedge clk) disable iff (!rst_n) rw_reset_v);
    c_bwait:  cover property (@(posedge clk) disable iff (!rst_n) b_q && !mw_ready);
    c_snd_st: cover property (@(posedge clk) disable iff (!rst_n) pk && st_v && st_c == sel);
    c_fpos:   cover property (@(posedge clk) disable iff (!rst_n) pk && fp_a[sel*NB +: NB] > 1);
    c_await:  cover property (@(posedge clk) disable iff (!rst_n) a_q && !b_q && !mw_ready);
endmodule

bind iau2_recw iau2_recw_sva #(.CORES(CORES), .REC_LINES(REC_LINES), .CW(CW), .RW(RW), .XW(XW), .NP(NP), .NB(NB),
    .LW(LW), .LNW(LNW), .BEW(BEW), .NMX(NMX), .G_LAST(G_F))
    u_recw_sva (.*, .rr_q(rr_q));

/* verilator coverage_on */
`default_nettype wire
