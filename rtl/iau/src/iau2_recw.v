`default_nettype none
// Record writer of spec 3d (plan Task 13; design.md 1.2, 4.2, 5.3, 6; B-104..B-116, B-157; D-017, D-029, D-038,
// D-040, D-042, A-10, A-11).
// Staging: per core one line of NP record positions (one iau2_rf per position, CORES deep) with its count, closed
// flag, exception second positions, FETCHED position, reservation (resv, held across lines: A-20)
// and two send-rule timers. A FETCHED record is not stored: its position is kept and the line build inserts it.
// Staging port (B-105, design.md 5.3): one record per cycle. A read cycle carrying an S2 record (fn, or lo with
// lo_s2) stages it if it fits; a write cycle stages one of rj, the lo answer and a FETCHED record, round robin among
// those that fit (read cycles without an S2 record stay unused, so no write-cycle grant depends on fn_valid).
// fn_ready and the S2 lo_ready are a mux of per-core fit flops and det selected by the record's core and size; they
// never depend on fn_valid (T12 carry: the S2 -> cpl -> recw -> cpl -> store chain).
// Fit (C iau2_stage): a record of need k fits when n + k + resv <= NP (lo: n + k <= NP). A record with n + k > NP
// closes the line (padded, due at once); a lo record that does not fit also sets resv = NMX (B-106, A-20: from the
// next line, or from the line starting in this cycle when it is the core's send cycle, and held across lines until
// a lo record of the core is staged, so non-lo records never fill or close a line the refused lo record needs). A
// non-lo record that fits only into reserved positions waits; the line stays open (B-107). A staged lo record clears
// resv. Fits are judged on the line at the start of the cycle; a record staged in its core's send
// cycle goes to position 0 of the next line (B-112).
// Send rule (B-108): a record staged when the core's previous record is more than HOLD_CYC cycles old (or none, or
// HOLD_CYC = 0) makes the line due at once; else the first record of a line makes it due HOLD_CYC cycles after it
// (at least the next cycle); a full or closed line is due at once. Timers: lt (cycles until the previous record is
// old) and hc (the line's hold), per core.
// FETCHED (B-109, B-110): in a write cycle, a core that is ACTIVE, not det, has no FETCHED in its line, and
// fetched_q != fetched_sent (fetched registered: one cycle old) stages a FETCHED record (round robin over cores) if it fits; a count-only line follows the
// same send rule. At send its cdw0 = fetched capped at the line of the first BUSY exception after it in the line
// (cap if fetched > line >= fetched_sent, D-042); a core no longer ACTIVE reports fetched_sent; fetched_sent := cdw0.
// Line send (B-111, B-112, A-18): while the write A register is empty, a pick (round robin over due cores) builds
// the chosen core's line into it; the pick is that core's send cycle: its line state resets, idx moves (LAP toggles
// at the wrap of REC_LINES), fetched_sent takes the reported count. Write A (all bytes but position 0's cdw0, status,
// cb_idx, flags) leaves from that register, write B (those 8 bytes) from a register filled at write A; the next pick
// can fall in the write B cycle, so one line per 2 cycles. Address = rec_base + idx; LAP in each record's flags,
// never in an exception's second position; positions not staged are zero. The pick and enable are flops only.
// det[c]: c's records are taken and dropped, no FETCHED is staged, its lines are not picked from the cycle after
// det rises (det is registered for the pick; a picked line goes out). rw_reset clears c's staging, idx, LAP,
// reservations, timers and fetched_sent (B-113).
module iau2_recw #(
    parameter integer CORES     = 16,
    parameter integer REC_LINES = 4096,
    parameter integer CW        = (CORES > 1) ? $clog2(CORES) : 1   // derived, never set
) (
    clk, rst_n, ph_rd,
    core_act, det, core_rec_line, fetched, hold_cyc,
    fn_valid, fn_core, fn_two, fn_rec, fn_ready,
    rj_valid, rj_core, rj_rec, rj_ready,
    lo_valid, lo_s2, lo_core, lo_two, lo_rec, lo_ready,
    rw_reset_v, rw_reset_core,
    mw_valid, mw_line, mw_data, mw_be, mw_ready, rw_busy
);
    `include "iau2_defs.vh"
    localparam integer RW  = IAU2_REC_BITS;                      // one record position
    localparam integer XW  = IAU2_LINE_W;
    localparam integer NP  = XW / RW;                            // positions per line
    localparam integer NB  = $clog2(NP + 1);                     // a position count 0..NP
    localparam integer NMX = (IAU2_REC_BITS + IAU2_EXC_BITS) / IAU2_REC_BITS;  // a record takes 1 or 2 positions (two-position bus)
    localparam integer RVW = $clog2(NMX + 1);                    // a reservation 0..NMX
    localparam integer LW  = IAU2_LINE_ADDR_W;
    localparam integer LNW = IAU2_LNW;
    localparam integer HW  = IAU2_HOLD_W;
    localparam integer IW  = (REC_LINES > 1) ? $clog2(REC_LINES) : 1;
    localparam integer FL  = IAU2_REC_FLAGS_LSB, FW = IAU2_REC_FLAGS_W;
    localparam integer BEW = XW / 8;
    localparam integer BLO = IAU2_REC_CDW0_LSB / 8, BHI = RW / 8;   // write B: position 0 bytes BLO..BHI-1
    localparam integer BBW = RW - IAU2_REC_CDW0_LSB;
    localparam integer M   = 2 * CORES, LM = CW + 1;            // round robin: the doubled request vector
    localparam integer KW  = 64;                                 // ks_add width (operands zero-extended)
    localparam [NB-1:0]  NPV = NP[NB-1:0], N1 = 1, N2 = 2;
    localparam [RVW-1:0] RMX = NMX[RVW-1:0];                     // A-20: a lo refusal reserves NMX positions
    localparam [HW-1:0]  H1 = 1, H2 = 2;
    localparam integer   IL = REC_LINES - 1;
    localparam [IW-1:0]  ILAST = IL[IW-1:0];
    localparam [1:0]     G_RJ = 2'd0, G_LO = 2'd1, G_F = 2'd2;   // write-cycle round robin order

    input  wire                 clk;
    input  wire                 rst_n;
    input  wire                 ph_rd;
    input  wire [CORES-1:0]     core_act;
    input  wire [CORES-1:0]     det;
    input  wire [CORES*LW-1:0]  core_rec_line;
    input  wire [CORES*LNW-1:0] fetched;
    input  wire [HW-1:0]        hold_cyc;
    input  wire                 fn_valid;
    input  wire [CW-1:0]        fn_core;
    input  wire                 fn_two;
    input  wire [2*RW-1:0]      fn_rec;
    output wire                 fn_ready;
    input  wire                 rj_valid;
    input  wire [CW-1:0]        rj_core;
    input  wire [2*RW-1:0]      rj_rec;
    output wire                 rj_ready;
    input  wire                 lo_valid;
    input  wire                 lo_s2;
    input  wire [CW-1:0]        lo_core;
    input  wire                 lo_two;
    input  wire [2*RW-1:0]      lo_rec;
    output wire                 lo_ready;
    input  wire                 rw_reset_v;
    input  wire [CW-1:0]        rw_reset_core;
    output wire                 mw_valid;          // a flop
    output wire [LW-1:0]        mw_line;           // mw_line, mw_data, mw_be are X while mw_valid = 0 (unreset
    output wire [XW-1:0]        mw_data;           // staging registers): the consumer gates on mw_valid
    output wire [BEW-1:0]       mw_be;
    input  wire                 mw_ready;
    output wire [CORES-1:0]     rw_busy;           // bit c: a line of core c sits in write A or write B (A-18)

    generate
    if ((1 << CW) != CORES || CORES < 2 || REC_LINES < 2 || NP * RW != XW || IAU2_EXC_LINE_W != LNW ||
        IAU2_REC_CDW0_W != LNW || LW > KW || IW > KW) begin : g_err
        iau2_recw_error_params u_err ();  // elaboration fails on purpose: CORES a power of two, field widths
    end
    endgenerate

    // index of the lowest set bit of v (0 when none): a binary tree, one 2:1 select per level (as iau2_fetch)
    function [LM-1:0] lowest;
        input [M-1:0] v;
        reg   [M-1:0]    a;
        reg   [M*LM-1:0] x;
        integer l, j;
        begin
            a = v;
            x = {(M*LM){1'b0}};
            for (l = 0; l < LM; l = l + 1)
                for (j = 0; j < (M >> (l + 1)); j = j + 1) begin
                    x[j*LM +: LM] = a[2*j] ? x[2*j*LM +: LM] : (x[(2*j+1)*LM +: LM] | ({{(LM-1){1'b0}}, 1'b1} << l));
                    a[j] = a[2*j] | a[2*j+1];
                end
            lowest = x[LM-1:0];
        end
    endfunction
    // round robin: the first request at or above the pointer, else the first one (index = the low CW bits)
    function [LM-1:0] rr_pick;
        input [CORES-1:0] req;
        input [CW-1:0]    ptr;
        reg   [CORES-1:0] above;
        integer k;
        begin
            for (k = 0; k < CORES; k = k + 1) above[k] = req[k] & (k >= {{(32-CW){1'b0}}, ptr});
            rr_pick = lowest({req, above});
        end
    endfunction
    // a + b + ci in log depth (Kogge-Stone prefix): the generic $alu mapping is a ripple chain (T9 timing)
    function [KW-1:0] ks_add;
        input [KW-1:0] a, b;
        input          ci;
        reg   [KW-1:0] p, gp, pp;
        integer d, i;
        begin
            p  = a ^ b;
            gp = a & b;
            pp = p;
            for (d = 1; d < KW; d = d * 2)
                for (i = KW - 1; i >= d; i = i - 1) begin   // descending: [i - d] still holds the previous level
                    gp[i] = gp[i] | (pp[i] & gp[i-d]);
                    pp[i] = pp[i] & pp[i-d];
                end
            ks_add[0] = p[0] ^ ci;
            for (i = 1; i < KW; i = i + 1) ks_add[i] = p[i] ^ (gp[i-1] | (pp[i-1] & ci));
        end
    endfunction

    // ---- per-core state, flat (written in g_core below) ---------------------------------------------------------
    wire [CORES*NB-1:0]  ns_a;         // positions staged
    wire [CORES*NP-1:0]  sec_a;        // position is an exception's second position
    wire [CORES*NB-1:0]  fp_a;         // 1 + position of the FETCHED record, 0 = none
    wire [CORES*IW-1:0]  ix_a;         // ring line written next
    wire [CORES-1:0]     lap_a;
    wire [CORES*LNW-1:0] fs_a;         // fetched_sent
    wire [CORES-1:0]     due_a;
    wire [CORES-1:0]     f1_a, f2_a;   // a non-lo record of 1 / 2 positions fits (resv kept free)
    wire [CORES-1:0]     g1_a, g2_a;   // a lo record of 1 / 2 positions fits

    // ---- line send: pick (round robin over due cores) into the write A register, write B register -------------
    reg              a_q, b_q;         // write A, write B wait
    reg  [LW-1:0]    al_q, bl_q;
    reg  [XW-1:0]    ad_q;
    integer          ci;
    reg  [BBW-1:0]   bw_q;
    reg              mv_q;             // a_q | b_q as one flop
    reg  [CORES*LNW-1:0] fq;           // fetched, registered: one cycle old (the count only rises, so the cap stays safe)
    reg  [CORES-1:0] det_q;            // det for the pick (registered: no input in front of the line build)
    reg  [CW-1:0]    ptr_q, fptr_q;
    reg  [CW-1:0]    ac_q, bc_q;       // the core of the line in write A / write B
    reg  [1:0]       rr_q;
    wire [CORES-1:0] cand  = due_a & ~det_q;
    wire [LM-1:0]    sel_x = rr_pick(cand, ptr_q);
    wire [CW-1:0]    sel   = sel_x[CW-1:0];
    wire             pk    = ~a_q & (|cand);                // the send cycle of core sel (flops only)
    wire             a_fire = a_q & ~b_q & mw_ready;
    wire             b_fire = b_q & mw_ready;

    wire [NB-1:0]    ns_s  = ns_a[sel*NB +: NB];
    wire [NB-1:0]    fp_s  = fp_a[sel*NB +: NB];
    wire [NP-1:0]    sec_s = sec_a[sel*NP +: NP];
    wire [LNW-1:0]   fs_s  = fs_a[sel*LNW +: LNW];
    wire [LNW-1:0]   cnt   = core_act[sel] ? fq[sel*LNW +: LNW] : fs_s;
    wire             lap_s = lap_a[sel];
    wire [KW-1:0]    asum  = ks_add({{(KW-LW){1'b0}}, core_rec_line[sel*LW +: LW]},
                                    {{(KW-IW){1'b0}}, ix_a[sel*IW +: IW]}, 1'b0);
    wire [LW-1:0]    a_line = asum[LW-1:0];
    wire [NP*RW-1:0] rd;               // the staging rf read at sel

    // FETCHED cap (D-042, C iau2_fetch_cap): the first BUSY exception after the FETCHED position
    reg              bv;
    reg  [LNW-1:0]   bl, cap;
    reg  [KW-1:0]    d1, d2;           // cnt - bl, bl - fetched_sent (log depth)
    reg  [XW-1:0]    a_data;
    reg  [RW-1:0]    r;
    integer e, j;
    always @* begin
        bv = 1'b0;
        bl = {LNW{1'b0}};
        for (e = NP - NMX; e >= 1; e = e - 1)                // descending: the lowest position wins
            if (fp_s != {NB{1'b0}} && e >= fp_s && sec_s[e+1] &&
                rd[(e+1)*RW + IAU2_EXC_KIND_LSB +: IAU2_EXC_KIND_W] == IAU2_X_BUSY) begin
                bv = 1'b1;
                bl = rd[(e+1)*RW + IAU2_EXC_LINE_LSB +: LNW];
            end
        d1  = ks_add({{(KW-LNW){1'b0}}, cnt}, {{(KW-LNW){1'b0}}, ~bl}, 1'b1);
        d2  = ks_add({{(KW-LNW){1'b0}}, bl}, {{(KW-LNW){1'b0}}, ~fs_s}, 1'b1);
        cap = (bv & (d1[LNW-1:0] != {LNW{1'b0}}) & ~d1[LNW-1] & ~d2[LNW-1]) ? bl : cnt;
        for (j = 0; j < NP; j = j + 1) begin
            r = rd[j*RW +: RW];
            if ({{(32-NB){1'b0}}, fp_s} == j + 1) begin
                r = {RW{1'b0}};
                r[IAU2_REC_CDW0_LSB +: LNW] = cap;
                r[FL +: FW] = IAU2_RF_VALID | IAU2_RF_FETCHED;
            end
            if (!sec_s[j]) r[FL +: FW] = (r[FL +: FW] & ~IAU2_RF_LAP) | (IAU2_RF_LAP & {FW{lap_s}});
            a_data[j*RW +: RW] = (j < ns_s) ? r : {RW{1'b0}};
        end
    end

    wire [BEW-1:0] be_b;
    genvar k;
    generate
    for (k = 0; k < BEW; k = k + 1) begin : g_be
        assign be_b[k] = (k >= BLO) && (k < BHI);
    end
    endgenerate
    assign mw_valid = mv_q;                                 // write B of a line before the next write A
    assign mw_line  = b_q ? bl_q : al_q;
    assign mw_data  = b_q ? ({{(XW-RW){1'b0}}, bw_q, {IAU2_REC_CDW0_LSB{1'b0}}}) : ad_q;
    assign mw_be    = b_q ? be_b : ~be_b;
    generate
    for (k = 0; k < CORES; k = k + 1) begin : g_busy
        localparam [CW-1:0] KC = k;
        assign rw_busy[k] = (a_q & (ac_q == KC)) | (b_q & (bc_q == KC));   // flops only
    end
    endgenerate

    always @(posedge clk) begin
        if (!rst_n) begin
            a_q   <= 1'b0;
            b_q   <= 1'b0;
            mv_q  <= 1'b0;
            det_q <= {CORES{1'b0}};
            ptr_q <= {CW{1'b0}};
        end else begin
            a_q   <= pk | (a_q & ~a_fire);
            b_q   <= a_fire | (b_q & ~b_fire);
            mv_q  <= pk | (a_q & ~a_fire) | a_fire | (b_q & ~b_fire);
            det_q <= det;
            if (pk) ptr_q <= sel + 1'b1;
        end
        for (ci = 0; ci < CORES; ci = ci + 1)       // a core's rw_reset also clears its registered count
            fq[ci*LNW +: LNW] <= (!rst_n || (rw_reset_v && {{(32-CW){1'b0}}, rw_reset_core} == ci)) ? {LNW{1'b0}} : fetched[ci*LNW +: LNW];
        if (pk) begin
            ac_q <= sel;
            al_q <= a_line;
            ad_q <= a_data;
        end
        if (a_fire) begin
            bc_q <= ac_q;
            bl_q <= al_q;
            bw_q <= ad_q[IAU2_REC_CDW0_LSB +: BBW];
        end
    end

    // ---- staging port --------------------------------------------------------------------------------------------
    // read cycle: the S2 record (fn and lo_s2 never together, both only in read cycles: SVA)
    wire          s2_v   = fn_valid | (lo_valid & lo_s2 & ph_rd);
    wire [CW-1:0] s2_c   = fn_valid ? fn_core : lo_core;
    wire          s2_two = fn_valid ? fn_two : lo_two;
    wire          s2_fit = fn_valid ? (s2_two ? f2_a[s2_c] : f1_a[s2_c]) : (s2_two ? g2_a[s2_c] : g1_a[s2_c]);
    wire          s2_st  = s2_v & ~det[s2_c] & s2_fit;
    wire          lo_fit = lo_two ? g2_a[lo_core] : g1_a[lo_core];
    assign fn_ready = det[fn_core] | (fn_two ? f2_a[fn_core] : f1_a[fn_core]);

    // write cycle: round robin among rj, the lo answer and FETCHED that fit
    wire [CORES-1:0] fw;               // FETCHED wanted (g_core)
    wire          rq_rj = ~ph_rd & rj_valid & ~det[rj_core] & f2_a[rj_core];
    wire          rq_lo = ~ph_rd & lo_valid & ~lo_s2 & ~det[lo_core] & lo_fit;
    wire          rq_f  = ~ph_rd & (|fw);
    reg  [1:0]    gr;                  // grant: G_RJ, G_LO, G_F, or 3 = none
    always @* begin
        gr = 2'd3;
        case (rr_q)
            G_LO:    gr = rq_lo ? G_LO : rq_f ? G_F : rq_rj ? G_RJ : 2'd3;
            G_F:     gr = rq_f ? G_F : rq_rj ? G_RJ : rq_lo ? G_LO : 2'd3;
            default: gr = rq_rj ? G_RJ : rq_lo ? G_LO : rq_f ? G_F : 2'd3;
        endcase
    end
    wire          gr_rj = gr == G_RJ, gr_lo = gr == G_LO, gr_f = gr == G_F;
    wire [LM-1:0] f_x   = rr_pick(fw, fptr_q);
    wire [CW-1:0] f_c   = f_x[CW-1:0];
    wire          unused = &{1'b0, f_x[CW], sel_x[CW], asum[KW-1:LW], d1[KW-1:LNW], d2[KW-1:LNW]};   // index bit CW: mod CORES
    assign rj_ready = ~ph_rd & (det[rj_core] | gr_rj);
    assign lo_ready = lo_s2 ? (ph_rd & (det[lo_core] | lo_fit)) : (~ph_rd & (det[lo_core] | gr_lo));

    always @(posedge clk)
        if (!rst_n) begin
            rr_q   <= G_RJ;
            fptr_q <= {CW{1'b0}};
        end else if (gr != 2'd3) begin
            rr_q <= (gr == G_RJ) ? G_LO : (gr == G_LO) ? G_F : G_RJ;   // the order RJ -> LO -> F -> RJ
            if (gr_f) fptr_q <= f_c + 1'b1;
        end

    // the one record staged in this cycle
    wire           st_v   = s2_st | gr_rj | gr_lo | gr_f;
    wire           st_f   = ~s2_st & gr_f;                  // a FETCHED record: position only
    wire           st_lo  = s2_st ? ~fn_valid : gr_lo;
    wire [CW-1:0]  st_c   = s2_st ? s2_c : gr_rj ? rj_core : gr_lo ? lo_core : f_c;
    wire           st_k2  = s2_st ? s2_two : gr_rj ? 1'b1 : gr_lo & lo_two;
    wire [2*RW-1:0] st_rec = fn_valid ? fn_rec : gr_rj ? rj_rec : lo_rec;
    wire [NB-1:0]  p_st   = (pk & (sel == st_c)) ? {NB{1'b0}} : ns_a[st_c*NB +: NB];

    // records that do not fit their line close it: non-lo (fn in read cycles, rj in write cycles) and lo
    wire           ncl_v = fn_valid ? ~det[fn_core] & ~(fn_two ? g2_a[fn_core] : g1_a[fn_core])
                                    : ~ph_rd & rj_valid & ~det[rj_core] & ~g2_a[rj_core];
    wire [CW-1:0]  ncl_c = fn_valid ? fn_core : rj_core;
    wire           lcl_v = ~fn_valid & lo_valid & ~det[lo_core] & ~lo_fit & (lo_s2 ? ph_rd : ~ph_rd);

    // ---- staging memory: one rf per position, written with the record (and its second position) -----------------
    generate
    for (k = 0; k < NP; k = k + 1) begin : g_pos
        localparam [NB-1:0] KK = k;
        wire h0 = p_st == KK;
        wire h1 = st_k2 & (p_st + N1 == KK);
        iau2_rf #(.DEPTH(CORES), .WIDTH(RW), .NR(1)) u_rf (
            .clk(clk), .we(st_v & ~st_f & (h0 | h1)), .waddr(st_c), .wdata(h0 ? st_rec[RW-1:0] : st_rec[2*RW-1:RW]),
            .raddr(sel), .rdata(rd[k*RW +: RW]));
    end
    endgenerate

    // ---- per core ------------------------------------------------------------------------------------------------
    generate
    for (k = 0; k < CORES; k = k + 1) begin : g_core
        localparam [CW-1:0] CI = k;
        reg  [NB-1:0]  ns_q, fp_q;
        reg            cl_q, due_q, hon_q, lap_q;
        reg  [NP-1:0]  sec_q;
        reg  [RVW-1:0] rv_q;
        reg  [HW-1:0]  hc_q, lt_q;
        reg  [IW-1:0]  ix_q;
        reg  [LNW-1:0] fs_q;
        reg            f1_q, f2_q, g1_q, g2_q;
        wire snd = pk & (sel == CI);
        wire stg = st_v & (st_c == CI);
        wire cls = ((ncl_v & (ncl_c == CI)) | (lcl_v & (lo_core == CI))) & ~snd & ~stg;
        wire lrf = lcl_v & (lo_core == CI);                   // a lo record of this core refused
        wire rs  = rw_reset_v & (rw_reset_core == CI);
        wire old = lt_q == {HW{1'b0}};
        wire hrun = hon_q & ~snd & (hc_q <= H2);             // the line's hold runs out this cycle (B-108)
        reg  [NB-1:0]  n0, ns_d, fp_d, occ;
        reg            cl_d, due_d, hon_d;
        reg  [NP-1:0]  sec_d;
        reg  [RVW-1:0] rv_d;
        reg  [HW-1:0]  hc_d, lt_d;
        reg  [IW-1:0]  ix_d;
        integer q;
        always @* begin
            // the send: the line leaves, the reservation stays (A-20)
            n0    = snd ? {NB{1'b0}} : ns_q;
            cl_d  = cl_q & ~snd;
            sec_d = snd ? {NP{1'b0}} : sec_q;
            fp_d  = snd ? {NB{1'b0}} : fp_q;
            rv_d  = rv_q;
            due_d = due_q & ~snd;
            hon_d = hon_q & ~snd;
            hc_d  = hc_q;
            lt_d  = old ? lt_q : lt_q - H1;
            if (hon_d) begin                                   // the line's hold: due HOLD_CYC after its first record
                if (hrun) begin due_d = 1'b1; hon_d = 1'b0; end
                else hc_d = hc_q - H1;
            end
            ns_d = n0;
            if (stg) begin
                ns_d = n0 + (st_k2 ? N2 : N1);
                for (q = 1; q < NP; q = q + 1)
                    if (st_k2 && {{(32-NB){1'b0}}, n0 + N1} == q) sec_d[q] = 1'b1;
                if (st_f) fp_d = n0 + N1;
                if (st_lo) rv_d = {RVW{1'b0}};
                if (old) begin due_d = 1'b1; hon_d = 1'b0; end
                else if (n0 == {NB{1'b0}}) begin
                    if (hold_cyc <= H1) due_d = 1'b1;
                    else begin hc_d = hold_cyc; hon_d = 1'b1; end
                end
                lt_d = hold_cyc;
            end
            if (cls) begin cl_d = 1'b1; due_d = 1'b1; end
            if (lrf) rv_d = RMX;                                // A-20: held until a lo record of the core is staged
            if (ns_d == NPV) due_d = 1'b1;
            occ   = cl_d ? NPV : ns_d;
            ix_d  = (ix_q == ILAST) ? {IW{1'b0}} : ix_q + 1'b1;
        end
        always @(posedge clk) begin
            if (!rst_n | rs) begin
                ns_q <= {NB{1'b0}}; fp_q <= {NB{1'b0}}; cl_q <= 1'b0; due_q <= 1'b0; hon_q <= 1'b0;
                sec_q <= {NP{1'b0}}; rv_q <= {RVW{1'b0}}; lt_q <= {HW{1'b0}};
                ix_q <= {IW{1'b0}}; lap_q <= 1'b0; fs_q <= {LNW{1'b0}};
                f1_q <= 1'b1; f2_q <= 1'b1; g1_q <= 1'b1; g2_q <= 1'b1;
            end else begin
                ns_q <= ns_d; fp_q <= fp_d; cl_q <= cl_d; due_q <= due_d; hon_q <= hon_d;
                sec_q <= sec_d; rv_q <= rv_d; lt_q <= lt_d;
                f1_q <= {{(32-NB){1'b0}}, occ} + 32'd1 + {{(32-RVW){1'b0}}, rv_d} <= NP;   // 32 bits: no wrap
                f2_q <= {{(32-NB){1'b0}}, occ} + 32'd2 + {{(32-RVW){1'b0}}, rv_d} <= NP;
                g1_q <= {{(32-NB){1'b0}}, occ} + 32'd1 <= NP;
                g2_q <= {{(32-NB){1'b0}}, occ} + 32'd2 <= NP;
                if (snd) begin
                    ix_q <= ix_d;
                    if (ix_q == ILAST) lap_q <= ~lap_q;
                    if (fp_q != {NB{1'b0}}) fs_q <= cap;
                end
            end
            hc_q <= hc_d;
        end
        assign ns_a[k*NB +: NB]    = ns_q;
        assign fp_a[k*NB +: NB]    = fp_q;
        assign sec_a[k*NP +: NP]   = sec_q;
        assign ix_a[k*IW +: IW]    = ix_q;
        assign fs_a[k*LNW +: LNW]  = fs_q;
        assign lap_a[k] = lap_q;
        assign due_a[k] = due_q;
        assign f1_a[k]  = f1_q;
        assign f2_a[k]  = f2_q;
        assign g1_a[k]  = g1_q;
        assign g2_a[k]  = g2_q;
        assign fw[k]    = core_act[k] & ~det[k] & (fp_q == {NB{1'b0}}) & (fq[k*LNW +: LNW] != fs_q) & f1_q;
    end
    endgenerate
endmodule
`default_nettype wire
