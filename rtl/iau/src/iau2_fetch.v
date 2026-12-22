`default_nettype none
// Fetch of spec 3a steps 1-4 (plan Task 9; D-026; design.md sections 1.2, 6; B-013..B-021).
// Step 1 doorbell: the cumulative descriptor count gives W = count / 2 written lines; per core pend = W - issued
// (0..DESC_LINES). The event is registered here and applied one cycle later (T9 timing: its subtract stays off the
// input port path); an event of a core cleared in its cycle is dropped. A doorbell is ignored and counted
// (bad_db_inc) when it does not move W forward or reaches past the ring: a = (W_new - issued) mod 2^32, bad when
// a > DESC_LINES or a < pend (design.md section 11, T9).
// Step 2 fetch: round robin over ACTIVE cores with unfetched lines, a free tag (FETCH_TILE per tile), fewer than
// FETCH_CORE outstanding and a free reorder line (reserved at issue); address = desc_base + (line mod DESC_LINES),
// tag = the lowest free one. The address is a per-core register (loaded with desc_base at registration and at the
// ring wrap, else + 1), so mr_line is a select of flops. arb_mr: an intake pass-through line read (ptr) goes first with tag IAU2_MTAG_PT + idx.
// mr_* are combinational from flops (and ptr) into the tile's mr skid; the offer may change while mr_ready = 0.
// Step 3 reorder: a return (mrr, a tile register) is written into its core's 4-line buffer at that edge; a read
// error stops the core (no further requests, its line never becomes ready, so it and later lines are discarded) and
// reports rd_err to regs (A-08). Returns of a core cleared since their issue (DETACH taken, registration) are dropped
// and the tag freed. Pass-through returns (tags >= IAU2_MTAG_PT) go to intake as ptp_* in the same cycle.
// Step 4 unpack: round robin over cores whose next line is in the buffer, one descriptor per cycle into the ds
// output register (half 0, then half 1, with core and cumulative line). A core's load pointer advances when its
// descriptor is loaded; its buffer line is freed when half 1 is taken. ds_defer (intake declines a control descriptor)
// rewinds that core's pointer to the offered descriptor and holds the core until ctl_open; the round-robin pointer
// is not reset. A DETACH taken (det_taken) or a registration (reg_evt) clears the core; an offer of a core whose
// DETACH is taken is withdrawn. No load in a cycle with a deferral or a det_taken (one bubble on rare events).
module iau2_fetch #(
    parameter integer CORES      = 16,
    parameter integer DESC_LINES = 256,
    parameter integer FETCH_TILE = 16,
    parameter integer FETCH_CORE = 4,
    parameter integer CW         = (CORES > 1) ? $clog2(CORES) : 1    // derived, never set
) (
    clk,
    rst_n,
    core_act,
    core_desc_line,
    reg_evt_v,
    reg_evt_core,
    db_evt_v,
    db_evt_core,
    db_evt_cnt,
    det_taken_v,
    det_taken_core,
    mr_valid,
    mr_line,
    mr_tag,
    mr_ready,
    mrr_valid,
    mrr_tag,
    mrr_data,
    mrr_err,
    rd_err_v,
    rd_err_core,
    bad_db_inc,
    ds_valid,
    ds_core,
    ds_line,
    ds_half,
    ds_desc,
    ds_ready,
    ds_defer,
    ctl_open,
    ptr_valid,
    ptr_line,
    ptr_idx,
    ptr_ready,
    ptp_valid,
    ptp_idx,
    ptp_data,
    ptp_err
);
    `include "iau2_defs.vh"
    localparam integer LW  = IAU2_LINE_ADDR_W, TW = IAU2_MTAG_W, XW = IAU2_LINE_W, DB = IAU2_DESC_BITS;
    localparam integer LNW = IAU2_EXC_LINE_W;                   // cumulative line counts (as FETCHED and exc.line)
    localparam integer FT  = FETCH_TILE;
    localparam integer GW  = (FT > 1) ? $clog2(FT) : 1;         // descriptor tag index
    localparam integer RN  = 4;                                 // reorder lines per core (spec 3a)
    localparam integer DLW = (DESC_LINES > 1) ? $clog2(DESC_LINES) : 1;
    localparam integer PDW = $clog2(DESC_LINES + 1);            // pend 0..DESC_LINES
    localparam integer OW  = $clog2(FETCH_CORE + 1);            // outstanding 0..FETCH_CORE
    localparam integer M   = (2 * CORES >= FT) ? 2 * CORES : FT;  // width of the lowest-set-bit tree
    localparam integer LM  = $clog2(M);
    localparam integer KW  = 64;                                // ks_add width (operands zero-extended)
    localparam [OW-1:0] O1 = 1, FCO = FETCH_CORE[OW-1:0];
    localparam [2:0]    RN3 = RN[2:0];
    localparam [TW-1:0] FTT = FT[TW-1:0], PTT = IAU2_MTAG_PT[TW-1:0];

    input  wire                 clk;
    input  wire                 rst_n;
    input  wire [CORES-1:0]     core_act;
    input  wire [CORES*LW-1:0]  core_desc_line;
    input  wire                 reg_evt_v;
    input  wire [CW-1:0]        reg_evt_core;
    input  wire                 db_evt_v;
    input  wire [CW-1:0]        db_evt_core;
    input  wire [63:0]          db_evt_cnt;
    input  wire                 det_taken_v;
    input  wire [CW-1:0]        det_taken_core;
    output wire                 mr_valid;
    output wire [LW-1:0]        mr_line;
    output wire [TW-1:0]        mr_tag;
    input  wire                 mr_ready;
    input  wire                 mrr_valid;
    input  wire [TW-1:0]        mrr_tag;
    input  wire [XW-1:0]        mrr_data;
    input  wire                 mrr_err;
    output wire                 rd_err_v;
    output wire [CW-1:0]        rd_err_core;
    output wire                 bad_db_inc;
    output wire                 ds_valid;
    output wire [CW-1:0]        ds_core;
    output wire [LNW-1:0]       ds_line;
    output wire                 ds_half;
    output wire [DB-1:0]        ds_desc;
    input  wire                 ds_ready;
    input  wire                 ds_defer;
    input  wire                 ctl_open;
    input  wire                 ptr_valid;
    input  wire [LW-1:0]        ptr_line;
    input  wire                 ptr_idx;
    output wire                 ptr_ready;
    output wire                 ptp_valid;
    output wire                 ptp_idx;
    output wire [XW-1:0]        ptp_data;
    output wire                 ptp_err;

    generate
    if ((1 << CW) != CORES || CORES < 2 || (1 << GW) != FT || FT > IAU2_MTAG_PT || (1 << DLW) != DESC_LINES ||
        FETCH_CORE < 1 || FETCH_CORE > RN) begin : g_err
        iau2_fetch_error_params u_err ();  // elaboration fails on purpose: powers of two, tags below the PT tags
    end
    endgenerate

    // index of the lowest set bit of v (0 when none): a binary tree, one 2:1 select per level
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
    // round robin: the first request at or above the pointer, else the first one
    function [LM-1:0] rr_pick;          // the index is the low CW bits (the doubled vector: mod CORES)
        input [CORES-1:0] req;
        input [CW-1:0]    ptr;
        reg   [CORES-1:0] above;
        reg   [M-1:0]     dv;
        integer k;
        begin
            for (k = 0; k < CORES; k = k + 1) above[k] = req[k] & (k >= {{(32-CW){1'b0}}, ptr});
            dv = {M{1'b0}};
            dv[2*CORES-1:0] = {req, above};
            rr_pick = lowest(dv);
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

    // ---- per-core state, flat for the shared selects ----
    wire [CORES*LNW-1:0] iss_all, ld_all;
    wire [CORES*PDW-1:0] pend_all;
    wire [CORES*DB-1:0]  head_all;
    wire [CORES-1:0]     lh_all, err_all, elig, rdy;

    // ---- step 1: doorbell (one event per cycle, shared check) ----
    reg            db_v_q;
    reg  [CW-1:0]  db_c_q;
    reg  [LNW-1:0] db_w_q;
    wire [LNW-1:0] db_ix  = iss_all[db_c_q*LNW +: LNW];
    wire [KW-1:0]  db_s   = ks_add({{(KW-LNW){1'b0}}, db_w_q}, {{(KW-LNW){1'b1}}, ~db_ix}, 1'b1);   // a
    wire [KW-1:0]  db_s1  = ks_add({{(KW-LNW){1'b0}}, db_w_q}, {{(KW-LNW){1'b1}}, ~db_ix}, 1'b0);   // a - 1
    wire [LNW-1:0] db_a   = db_s[LNW-1:0];                      // (W_new - issued) mod 2^32
    wire [PDW-1:0] db_p   = pend_all[db_c_q*PDW +: PDW];
    wire [KW-1:0]  db_ge  = ks_add({{(KW-PDW){1'b0}}, db_a[PDW-1:0]}, {{(KW-PDW){1'b0}}, ~db_p}, 1'b1);
    // a > DESC_LINES (a power of two) and a < pend as bit tests (db_ge[PDW]: low bits of a >= pend)
    wire           db_far = (|db_a[LNW-1:DLW+1]) | (db_a[DLW] & (|db_a[DLW-1:0]));
    wire           db_bad = db_far | (~(|db_a[LNW-1:PDW]) & ~db_ge[PDW]);
    wire           db_ok  = db_v_q & ~db_bad;

    // cores cleared this cycle (registration accepted, DETACH taken)
    wire [CORES-1:0] clr_c;
    genvar n;
    generate for (n = 0; n < CORES; n = n + 1) begin : g_clr
        assign clr_c[n] = (reg_evt_v & (reg_evt_core == n)) | (det_taken_v & (det_taken_core == n));
    end endgenerate

    always @(posedge clk) begin
        if (!rst_n) db_v_q <= 1'b0;
        else        db_v_q <= db_evt_v & ~clr_c[db_evt_core];
        db_c_q <= db_evt_core;
        db_w_q <= db_evt_cnt[LNW:1];
    end

    // ---- step 2: request pick, tags, arb_mr ----
    reg  [CW-1:0]  irr_q, urr_q;
    wire [FT-1:0]  tbusy_q, tlive_q;
    reg  [M-1:0]   tfree_v;
    wire [FT*CW-1:0] tcore_all;
    wire [FT*2-1:0]  tidx_all;
    wire [CORES*LW-1:0] nxa_all;
    wire [LM-1:0]  ip_f   = rr_pick(elig, irr_q);
    wire [CW-1:0]  ip     = ip_f[CW-1:0];
    wire [LNW-1:0] ip_iss = iss_all[ip*LNW +: LNW];
    always @* begin
        tfree_v = {M{1'b0}};
        tfree_v[FT-1:0] = ~tbusy_q;
    end
    wire [LM-1:0]  ft_f   = lowest(tfree_v);
    wire [GW-1:0]  ftag   = ft_f[GW-1:0];
    wire           dsc_v  = (|elig) & ~(&tbusy_q);
    wire           dfire  = dsc_v & ~ptr_valid & mr_ready;

    assign mr_valid  = ptr_valid | dsc_v;
    assign mr_line   = ptr_valid ? ptr_line : nxa_all[ip*LW +: LW];
    assign mr_tag    = ptr_valid ? (PTT | {{(TW-1){1'b0}}, ptr_idx}) : {{(TW-GW){1'b0}}, ftag};
    assign ptr_ready = mr_ready;

    // ---- step 3: returns ----
    wire           dret  = mrr_valid & (mrr_tag < FTT);
    wire [GW-1:0]  rt    = mrr_tag[GW-1:0];
    wire           rlive = dret & tlive_q[rt];
    wire [CW-1:0]  rcore = tcore_all[rt*CW +: CW];
    wire [1:0]     ridx  = tidx_all[rt*2 +: 2];
    assign ptp_valid = mrr_valid & (mrr_tag >= PTT);
    assign ptp_idx   = mrr_tag[0];
    assign ptp_data  = mrr_data;
    assign ptp_err   = mrr_err;

    genvar t;
    generate for (t = 0; t < FT; t = t + 1) begin : g_tag
        reg          b_q, l_q;
        reg [CW-1:0] tc_q;
        reg [1:0]    ti_q;
        wire         get = dfire & (ftag == t);
        always @(posedge clk) begin
            if (!rst_n) begin
                b_q <= 1'b0;
                l_q <= 1'b0;
            end else if (get) begin
                b_q <= 1'b1;
                l_q <= ~clr_c[ip];                               // issued in the cycle its core is cleared: dead
            end else begin
                if (dret & (rt == t)) b_q <= 1'b0;
                if ((det_taken_v & (det_taken_core == tc_q)) | (reg_evt_v & (reg_evt_core == tc_q))) l_q <= 1'b0;
            end
        end
        assign tbusy_q[t] = b_q;
        assign tlive_q[t] = l_q;
        always @(posedge clk)
            if (get) begin
                tc_q <= ip;
                ti_q <= ip_iss[1:0];
            end
        assign tcore_all[t*CW +: CW] = tc_q;
        assign tidx_all[t*2 +: 2]    = ti_q;
    end endgenerate

    // ---- step 4: unpack pick and the ds output register ----
    reg             ds_v_q, ds_h_q;
    reg  [CW-1:0]   ds_c_q;
    reg  [LNW-1:0]  ds_l_q;
    reg  [DB-1:0]   ds_d_q;
    wire [LM-1:0]   up_f   = rr_pick(rdy, urr_q);
    wire [CW-1:0]   up     = up_f[CW-1:0];
    wire [LNW-1:0]  up_ld  = ld_all[up*LNW +: LNW];
    wire            up_lh  = lh_all[up];
    wire            take   = ds_v_q & ds_ready;
    wire            dfr    = ds_v_q & ds_defer;
    wire            wd     = ds_v_q & det_taken_v & (det_taken_core == ds_c_q);
    wire            room   = ~ds_v_q | take;
    wire            load   = room & (|rdy) & ~det_taken_v;

    always @(posedge clk) begin
        if (!rst_n) begin
            ds_v_q <= 1'b0;
            irr_q  <= {CW{1'b0}};
            urr_q  <= {CW{1'b0}};
        end else begin
            if (load) ds_v_q <= 1'b1;
            else if (room | dfr | wd) ds_v_q <= 1'b0;
            if (dfire) irr_q <= ip + 1'b1;
            if (load)  urr_q <= up + 1'b1;
        end
    end
    always @(posedge clk)
        if (load) begin
            ds_c_q <= up;
            ds_l_q <= up_ld;
            ds_h_q <= up_lh;
            ds_d_q <= head_all[up*DB +: DB];
        end
    assign ds_valid = ds_v_q;
    assign ds_core  = ds_c_q;
    assign ds_line  = ds_l_q;
    assign ds_half  = ds_h_q;
    assign ds_desc  = ds_d_q;

    // ---- per core ----
    genvar c;
    generate for (c = 0; c < CORES; c = c + 1) begin : g_core
        reg  [LNW-1:0] iss_q, ld_q;        // lines issued; next descriptor to load: line ld_q, half lh_q
        reg            lh_q, err_q, def_q;
        reg  [PDW-1:0] pend_q;             // W - issued
        reg  [2:0]     robn_q;             // reorder lines reserved (issued, half 1 not yet taken)
        reg  [OW-1:0]  out_q;              // live requests outstanding
        reg  [RN-1:0]  rv_q;               // reorder line holds its returned line
        wire [XW-1:0]  hl;
        // next values from this core's own flops; the picks (is, ld) only select (late input last)
        wire [KW-1:0]  iss_s = ks_add({{(KW-LNW){1'b0}}, iss_q}, {KW{1'b0}}, 1'b1);
        wire [KW-1:0]  ld_s  = ks_add({{(KW-LNW){1'b0}}, ld_q}, {KW{1'b0}}, lh_q);
        reg  [LW-1:0]  nxa_q;              // address of line iss_q (data flop, loaded at registration)
        wire [KW-1:0]  nxa_s = ks_add({{(KW-LW){1'b0}}, nxa_q}, {KW{1'b0}}, 1'b1);
        wire dbv = db_ok & (db_c_q == c);
        wire [PDW-1:0] pend_b = dbv ? db_a[PDW-1:0] : pend_q;
        wire [PDW-1:0] pend_1 = dbv ? db_s1[PDW-1:0] : pend_q - 1'b1;
        wire           unused_c = &{1'b0, iss_s[KW-1:LNW], ld_s[KW-1:LNW], nxa_s[KW-1:LW]};
        wire is  = dfire & (ip == c);
        wire rr  = rlive & (rcore == c);
        wire rw  = rr & ~mrr_err;
        wire ld  = load & (up == c);
        wire tk1 = take & ds_h_q & (ds_c_q == c);
        wire df  = dfr & (ds_c_q == c);
        always @(posedge clk) begin
            if (!rst_n | clr_c[c]) begin
                iss_q  <= {LNW{1'b0}};
                ld_q   <= {LNW{1'b0}};
                lh_q   <= 1'b0;
                err_q  <= 1'b0;
                def_q  <= 1'b0;
                pend_q <= {PDW{1'b0}};
                robn_q <= 3'd0;
                out_q  <= {OW{1'b0}};
                rv_q   <= {RN{1'b0}};
            end else begin
                if (is) iss_q <= iss_s[LNW-1:0];
                pend_q <= is ? pend_1 : pend_b;
                robn_q <= robn_q + {2'd0, is} - {2'd0, tk1};
                out_q  <= out_q + (is ? O1 : {OW{1'b0}}) - (rr ? O1 : {OW{1'b0}});
                rv_q   <= (rv_q | ({{(RN-1){1'b0}}, rw} << ridx)) & ~({{(RN-1){1'b0}}, tk1} << ds_l_q[1:0]);
                err_q  <= err_q | (rr & mrr_err);
                if (df) begin
                    ld_q  <= ds_l_q;
                    lh_q  <= ds_h_q;
                    def_q <= 1'b1;
                end else if (ld) begin
                    ld_q  <= ld_s[LNW-1:0];
                    lh_q  <= ~lh_q;
                    def_q <= 1'b0;
                end
            end
        end
        always @(posedge clk)
            if (reg_evt_v & (reg_evt_core == c)) nxa_q <= core_desc_line[c*LW +: LW];
            else if (is) nxa_q <= (&iss_q[DLW-1:0]) ? core_desc_line[c*LW +: LW] : nxa_s[LW-1:0];   // ring wrap
        assign nxa_all[c*LW +: LW] = nxa_q;
        iau2_rf #(.DEPTH(RN), .WIDTH(XW), .NR(1)) u_rob (
            .clk(clk), .we(rw), .waddr(ridx), .wdata(mrr_data), .raddr(ld_q[1:0]), .rdata(hl));
        assign elig[c] = core_act[c] & ~err_q & (|pend_q) & (robn_q != RN3) & (out_q != FCO);
        assign rdy[c]  = rv_q[ld_q[1:0]] & (~def_q | ctl_open);
        assign iss_all[c*LNW +: LNW]  = iss_q;
        assign ld_all[c*LNW +: LNW]   = ld_q;
        assign pend_all[c*PDW +: PDW] = pend_q;
        assign lh_all[c]  = lh_q;
        assign err_all[c] = err_q;
        assign head_all[c*DB +: DB] = lh_q ? hl[XW-1:DB] : hl[DB-1:0];
    end endgenerate

    // ---- registered events to regs ----
    reg          rde_v_q, bad_q;
    reg [CW-1:0] rde_c_q;
    always @(posedge clk) begin
        if (!rst_n) begin
            rde_v_q <= 1'b0;
            bad_q   <= 1'b0;
        end else begin
            rde_v_q <= rlive & mrr_err & ~err_all[rcore] & ~clr_c[rcore];   // first error of a live core only
            bad_q   <= db_v_q & db_bad;
        end
    end
    always @(posedge clk) rde_c_q <= rcore;
    assign rd_err_v    = rde_v_q;
    assign rd_err_core = rde_c_q;
    assign bad_db_inc  = bad_q;
    wire   unused = &{1'b0, db_evt_cnt[63:LNW+1], db_evt_cnt[0], ip_f, up_f, ft_f, db_s[KW-1:LNW], db_s1[KW-1:PDW], db_ge, ip_iss};
endmodule
`default_nettype wire
