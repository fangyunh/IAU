`default_nettype none
// Watchdog and control engine of spec 3e (plan Tasks 14, 15; design.md 1.2, 4.2, 5.2-5.4, 6; B-117..B-138, B-155;
// D-038, D-039, D-042, D-043; A-07, A-15, A-17, A-19, A-20, A-21; R7, R8).
// Tick (B-117): TICK_CYC > 0 advances the 2-bit tick when the cycles since the last tick reach TICK_CYC (a lower
// TICK_CYC takes effect at once); TICK_CYC = 0 stops the tick and the sweep.
// Sweep (SWP SUP client, one op in flight, B-118..B-121): a tick starts a pass over slots 0..SLOTS-1 ascending; a tick
// during a pass counts sweep_overrun and starts the next pass when this one ends. swp_due (a flop) asks for the
// reserved grant in the SWEEP_K-th arbitration (write) cycle after SWP's last grant. In S2 an in-use slot, neither
// PARKED nor CB, with (tick - stamp) mod 4 >= 2 has timed out: a det core's slot is quarantined (CB, no record); else
// a TIMEOUT exception (S2 record) and PARKED, NOTICE, OUT, noticed + 1, pend, notices + 1, timeouts + 1 (saturating).
// Control queue (iau2_fifo CTL_N x CEW, ce_ready = not full): entries execute in order from the head, popped at the
// end (B-122). RETRY, GIVEUP: one CTL op on the slot (guard in use, NOTICE, noticed = ep). ABORT: one CTL op per
// CANCEL entry, then the answer. Walks (B-126..B-133): DRIVE_DOWN, DRIVE_RETRY_ALL, DRIVE_GIVEUP_ALL (reset form, or
// dead: mark-waiting first), DETACH, SHUTDOWN (mark-waiting of every drive first). Mark-waiting reads each
// unannounced ORDER position of the drive's queues (orc) and runs one CTL op per position (WAIT on an in-use slot of
// the drive, not CB). The walk requests slots 0..SLOTS-1 ascending, one per arbitration cycle, so two CTL ops are in
// flight; an op whose record (lo) or requeue entry (rq) is not taken retries: the request rewinds to its slot and the
// younger op, granted in that S2 cycle, is squashed in its S2 (k2_q: no effect at all, B-155). The reset form
// pulses qr, pushes requeue RESET(n), walks (RETRY_ALL: a requeue SLOT per IO), then pushes UP. DETACH sets det[c],
// walks, then waits for rw_busy[c] = 0 and pulses rw_reset and det_done with det[c] cleared (no answer).
// Answers (lo_s2 = 0) are offered while no S2 record uses the port and held until taken (B-134, B-137); S2 records
// and walk requeue SLOT entries are offered in their S2 read cycle only and re-offered by their op's retry.
// CANCEL (iau2_sram_sp QPD x POS x SW): intake pushes in write cycles, ABORT exec reads it in order (A-07, B-138).
module iau2_ctl #(
    parameter integer SLOTS  = 16384,
    parameter integer CORES  = 16,
    parameter integer NDRIVE = 32,
    parameter integer QPD    = 2,
    parameter integer POS    = 512,
    parameter integer NQ     = NDRIVE * QPD,                       // derived, never set
    parameter integer SW     = (SLOTS > 1) ? $clog2(SLOTS) : 1,    // derived, never set
    parameter integer CW     = (CORES > 1) ? $clog2(CORES) : 1,    // derived, never set
    parameter integer DW     = (NDRIVE > 1) ? $clog2(NDRIVE) : 1,  // derived, never set
    parameter integer QW     = (NQ > 1) ? $clog2(NQ) : 1,          // derived, never set
    parameter integer PW     = (POS > 1) ? $clog2(POS) : 1         // derived, never set
) (
    clk, rst_n, ph_rd, tick_cyc, tick, swp_due,
    ce_valid, ce_data, ce_ready,
    cn_valid, cn_slot, cn_ready, cn_empty,
    rq_valid, rq_data, rq_ready,
    ctl_req, ctl_slot, ctl_gnt, swp_req, swp_slot, swp_gnt, s2_slot, s2_inuse, s2_ret, s2_st,
    ctl_s2_wr, ctl_s2_st, ctl_s2_free, swp_s2_wr, swp_s2_st, swp_s2_free,
    lo_valid, lo_s2, lo_core, lo_two, lo_rec, lo_ready,
    det, rw_busy, rw_reset_v, rw_reset_core, det_done_v, det_done_core,
    qr_v, qr_d, orc_v, orc_addr, orc_gnt, or_rdata, mk_d, mk_ann, mk_app,
    drv_att, shut, inc_timeouts, q_inc, inc_overrun
);
    `include "iau2_defs.vh"
    `include "iau2_sram_banks.vh"
    localparam integer CEW  = IAU2_CE_BITS + CW;                  // control entry, core above CE_BITS
    localparam integer RQW  = IAU2_RQ_BITS + DW + SW;             // requeue entry (Task 15)
    localparam integer RETW = IAU2_RET_BITS + CW;                 // return word: cb_arg, cb_idx, core
    localparam integer STX  = IAU2_ST_BITS + DW;                  // state word: byte, drive, then the STX fields
    localparam integer STW  = STX + IAU2_STX_BITS;
    localparam integer RW   = IAU2_REC_BITS;                      // one record position
    localparam integer OAW  = QW + PW;
    localparam integer QCW  = IAU2_QCW;
    localparam integer TKW  = IAU2_ST_TICK_W;
    localparam integer SBW  = IAU2_ST_BITS;
    localparam integer TCW  = IAU2_TICK_W;                        // TICK_CYC register field (design.md section 2)
    localparam integer NTW  = IAU2_STX_NOTICED_W, NCW = IAU2_STX_NOTICES_W, TOW = IAU2_STX_TIMEOUTS_W;
    localparam integer OPW  = IAU2_CE_OP_W, NW = IAU2_CE_N_W;
    localparam integer SWEEP_K = iau2_sweep_k(SLOTS);
    localparam integer KW   = (SWEEP_K > 2) ? $clog2(SWEEP_K) : 1;  // arbitration cycles since SWP's grant, 0..K-1
    localparam integer CTL_N = IAU2_CTL_N;
    localparam integer CND  = QPD * POS;                          // CANCEL entries (A-07)
    localparam integer CAW  = $clog2(CND);
    localparam integer CNW  = $clog2(CND + 1);
    localparam integer CN_BD = (CND < 256) ? 0 : (SLOTS > 16384) ? IAU2_BANK_D_CANCEL_GOAL : IAU2_BANK_D_CANCEL_MUST;
    localparam integer CN_BW = (CND < 256) ? 0 : (SLOTS > 16384) ? IAU2_BANK_W_CANCEL_GOAL : IAU2_BANK_W_CANCEL_MUST;
    localparam integer   SL1 = SLOTS - 1, KL1 = SWEEP_K - 1;
    localparam [SW-1:0]  SLAST = SL1[SW-1:0];
    localparam [KW-1:0]  KLAST = KL1[KW-1:0];
    localparam [CNW-1:0] CFULL = CND[CNW-1:0];
    localparam [NW-1:0]  N1 = 1;
    localparam [OPW-1:0] O_RETRY = IAU2_OP_RETRY[OPW-1:0], O_GIVEUP = IAU2_OP_GIVEUP[OPW-1:0];
    localparam [OPW-1:0] O_ABORT = IAU2_OP_ABORT[OPW-1:0], O_DD = IAU2_OP_DRIVE_DOWN[OPW-1:0];
    localparam [OPW-1:0] O_RA = IAU2_OP_DRIVE_RETRY_ALL[OPW-1:0], O_GA = IAU2_OP_DRIVE_GIVEUP_ALL[OPW-1:0];
    localparam [OPW-1:0] O_DT = IAU2_OP_DETACH[OPW-1:0], O_SD = IAU2_OP_SHUTDOWN[OPW-1:0];
    localparam [SBW-1:0] M_TICK = ((1 << TKW) - 1) << IAU2_ST_TICK_LSB, M_POOL = 1 << IAU2_ST_POOL_LSB;
    localparam [SBW-1:0] M_CB = 1 << IAU2_ST_CB_LSB, M_OUT = 1 << IAU2_ST_OUT_LSB, M_NTC = 1 << IAU2_ST_NOTICE_LSB;
    localparam [SBW-1:0] M_PRK = 1 << IAU2_ST_PARKED_LSB, M_WT = 1 << IAU2_ST_WAIT_LSB;
    localparam [SBW-1:0] M_TMO = M_PRK | M_NTC | M_OUT;
    localparam integer GNW = IAU2_RQ_GEN_W;                       // downs_x per drive (the requeue gen)
    localparam integer MQW = (QPD > 1) ? $clog2(QPD) : 1;          // queue of a drive in mark-waiting
    localparam integer WNW = SW + 1;                               // walk count 0..SLOTS
    localparam integer QL1 = QPD - 1, DL1 = NDRIVE - 1;
    localparam [MQW-1:0] MQLAST = QL1[MQW-1:0];
    localparam [DW-1:0]  DLAST = DL1[DW-1:0];
    // control engine states (one at a time; codes from iau2_defs.vh, which the tile tb reads too)
    localparam integer XI_IDLE = IAU2_XS_IDLE, XI_CRD = IAU2_XS_CRD, XI_RD = IAU2_XS_RD, XI_LD = IAU2_XS_LD, XI_OP = IAU2_XS_OP;
    localparam integer XI_ANS = IAU2_XS_ANS, XI_RST = IAU2_XS_RST, XI_MK = IAU2_XS_MK, XI_MRD = IAU2_XS_MRD, XI_WK = IAU2_XS_WK;
    localparam integer XI_UP = IAU2_XS_UP, XI_DET = IAU2_XS_DET;
    localparam integer X_NST = XI_DET + 1;                 // number of states
    localparam integer XSW = $clog2(X_NST);
    localparam [XSW-1:0] X_IDLE = XI_IDLE[XSW-1:0], X_CRD = XI_CRD[XSW-1:0], X_RD = XI_RD[XSW-1:0], X_LD = XI_LD[XSW-1:0];
    localparam [XSW-1:0] X_OP = XI_OP[XSW-1:0], X_ANS = XI_ANS[XSW-1:0], X_RST = XI_RST[XSW-1:0], X_MK = XI_MK[XSW-1:0];
    localparam [XSW-1:0] X_MRD = XI_MRD[XSW-1:0], X_WK = XI_WK[XSW-1:0], X_UP = XI_UP[XSW-1:0], X_DET = XI_DET[XSW-1:0];

    input  wire                 clk;
    input  wire                 rst_n;
    input  wire                 ph_rd;
    input  wire [TCW-1:0]       tick_cyc;
    output wire [TKW-1:0]       tick;
    output wire                 swp_due;
    input  wire                 ce_valid;
    input  wire [CEW-1:0]       ce_data;
    output wire                 ce_ready;
    input  wire                 cn_valid;
    input  wire [SW-1:0]        cn_slot;
    output wire                 cn_ready;
    output wire                 cn_empty;
    output wire                 rq_valid;
    output wire [RQW-1:0]       rq_data;
    input  wire                 rq_ready;
    output wire                 ctl_req;
    output wire [SW-1:0]        ctl_slot;
    input  wire                 ctl_gnt;
    output wire                 swp_req;
    output wire [SW-1:0]        swp_slot;
    input  wire                 swp_gnt;
    input  wire [SW-1:0]        s2_slot;
    input  wire                 s2_inuse;
    input  wire [RETW-1:0]      s2_ret;
    input  wire [STW-1:0]       s2_st;
    output wire                 ctl_s2_wr;
    output wire [STW-1:0]       ctl_s2_st;
    output wire                 ctl_s2_free;
    output wire                 swp_s2_wr;
    output wire [STW-1:0]       swp_s2_st;
    output wire                 swp_s2_free;
    output wire                 lo_valid;
    output wire                 lo_s2;
    output wire [CW-1:0]        lo_core;
    output wire                 lo_two;
    output reg  [2*RW-1:0]      lo_rec;
    input  wire                 lo_ready;
    output wire [CORES-1:0]     det;
    input  wire [CORES-1:0]     rw_busy;
    output wire                 rw_reset_v;
    output wire [CW-1:0]        rw_reset_core;
    output wire                 det_done_v;
    output wire [CW-1:0]        det_done_core;
    output wire                 qr_v;
    output wire [DW-1:0]        qr_d;
    output wire                 orc_v;
    output wire [OAW-1:0]       orc_addr;
    input  wire                 orc_gnt;
    input  wire [SW-1:0]        or_rdata;
    output wire [DW-1:0]        mk_d;
    input  wire [QPD*QCW-1:0]   mk_ann;
    input  wire [QPD*QCW-1:0]   mk_app;
    input  wire [NDRIVE-1:0]    drv_att;
    input  wire                 shut;
    output reg                  inc_timeouts;
    output reg                  q_inc;
    output reg                  inc_overrun;

    generate
    if ((1 << SW) != SLOTS || (1 << CAW) != CND || SWEEP_K < 2 || NTW != NCW || TOW != NCW ||
        IAU2_CE_EP_W != NTW || (QPD > 1 && (1 << MQW) != QPD) || IAU2_RQ_SET_W != NW) begin : g_err
        iau2_ctl_error_params u_err ();  // elaboration fails on purpose: powers of two, one count width
    end
    endgenerate

    // count + 1 as XOR / AND gates (no generic adder, as iau2_cpl): wraps, or saturates at the maximum when sat
    function [NCW-1:0] inc_n;
        input [NCW-1:0] v;
        input           sat;
        reg             c;
        integer         k;
        begin
            c = ~(sat & (&v));
            for (k = 0; k < NCW; k = k + 1) begin
                inc_n[k] = v[k] ^ c;
                c = c & v[k];
            end
        end
    endfunction

    // {carry, a + b + ci} in log depth (Kogge-Stone prefix): the generic mapping is a ripple chain (T9 timing)
    function [TCW:0] ks_add;
        input [TCW-1:0] a, b;
        input           ci;
        reg   [TCW-1:0] p, gp, pp;
        integer d, i;
        begin
            p  = a ^ b;
            gp = a & b;
            pp = p;
            for (d = 1; d < TCW; d = d * 2)
                for (i = TCW - 1; i >= d; i = i - 1) begin   // descending: [i - d] still holds the previous level
                    gp[i] = gp[i] | (pp[i] & gp[i-d]);
                    pp[i] = pp[i] & pp[i-d];
                end
            ks_add[0] = p[0] ^ ci;
            for (i = 1; i < TCW; i = i + 1) ks_add[i] = p[i] ^ (gp[i-1] | (pp[i-1] & ci));
            ks_add[TCW] = gp[TCW-1] | (pp[TCW-1] & ci);
        end
    endfunction

    // ---- tick (B-117) ------------------------------------------------------------------------------------------
    reg  [TCW-1:0] tc_q;                                   // cycles since the last tick, plus 1
    reg  [TKW-1:0] tick_q;
    wire [TCW:0]   tc_p1 = ks_add(tc_q, {TCW{1'b0}}, 1'b1);
    wire [TCW:0]   tc_ge = ks_add(tc_q, ~tick_cyc, 1'b1);   // carry: tc_q >= TICK_CYC
    wire           ton = |tick_cyc;
    wire           tk  = ton & tc_ge[TCW];
    wire           tc0 = tk | ~ton;
    always @(posedge clk)
        if (!rst_n) begin
            tc_q   <= {{(TCW-1){1'b0}}, 1'b1};
            tick_q <= {TKW{1'b0}};
        end else begin
            tc_q <= ({TCW{tc0}} & {{(TCW-1){1'b0}}, 1'b1}) | ({TCW{~tc0}} & tc_p1[TCW-1:0]);
            if (tk) tick_q <= tick_q + 1'b1;
        end
    assign tick = tick_q;

    reg  [CORES-1:0] det_q;                              // set at a DETACH start, cleared at its det_done (B-131)
    assign det = det_q;

    // ---- the S2 bus fields (store flops) ------------------------------------------------------------------------
    wire [SBW-1:0] sb    = s2_st[SBW-1:0];
    wire           s_cb  = s2_st[IAU2_ST_CB_LSB], s_ntc = s2_st[IAU2_ST_NOTICE_LSB], s_out = s2_st[IAU2_ST_OUT_LSB];
    wire           s_prk = s2_st[IAU2_ST_PARKED_LSB];
    wire [CW-1:0]  s_core = s2_ret[IAU2_RET_BITS +: CW];
    wire [NTW-1:0] s_ntd = s2_st[STX + IAU2_STX_NOTICED_LSB +: NTW];
    wire [NCW-1:0] s_ncs = s2_st[STX + IAU2_STX_NOTICES_LSB +: NCW];
    wire [TOW-1:0] s_tos = s2_st[STX + IAU2_STX_TIMEOUTS_LSB +: TOW];
    wire           s_wt  = s2_st[IAU2_ST_WAIT_LSB];
    wire [DW-1:0]  s_drv = s2_st[SBW +: DW];
    wire [TKW-1:0] age   = tick_q - s2_st[IAU2_ST_TICK_LSB +: TKW];
    wire           s_dt  = det_q[s_core];

    // ---- sweep (B-118..B-120) --------------------------------------------------------------------------------
    reg            sw_run_q, sw_pend_q, sw_req_q, w1_q, w2_q, due_q;
    reg  [SW-1:0]  sw_ptr_q;
    reg  [KW-1:0]  nd_q;
    wire sw_busy = sw_req_q | swp_gnt | w1_q | w2_q;      // one op in flight
    wire sw_tmo  = w2_q & s2_inuse & ~s_prk & ~s_cb & age[TKW-1];   // (tick - stamp) mod 4 >= 2
    wire sw_orph = sw_tmo & s_dt;                         // a det core's slot: quarantined, no record
    wire sw_rec  = sw_tmo & ~s_dt;                        // TIMEOUT exception (S2 record)
    wire sw_fail = sw_rec & ~lo_ready;                    // the notice does not fit: the same slot again
    wire sw_adv  = w2_q & ~sw_fail;
    wire sw_end  = sw_adv & (sw_ptr_q == SLAST);
    wire start   = sw_pend_q & ~sw_run_q & ~sw_busy & ton;
    wire sw_go   = start | (w2_q & sw_run_q & ~sw_end & ton);
    wire overrun = tk & (sw_run_q | sw_pend_q) & ~sw_end;
    wire [SW-1:0] ptr_p1 = sw_ptr_q + 1'b1;              // from flops; the late sw_adv is the last select
    wire [KW-1:0] nd_n = swp_gnt ? {KW{1'b0}} : (nd_q == KLAST) ? nd_q : nd_q + 1'b1;
    always @(posedge clk)
        if (!rst_n) begin
            sw_run_q  <= 1'b0;
            sw_pend_q <= 1'b0;
            sw_req_q  <= 1'b0;
            w1_q      <= 1'b0;
            w2_q      <= 1'b0;
            nd_q      <= {KW{1'b0}};
            due_q     <= 1'b0;
            sw_ptr_q  <= {SW{1'b0}};
        end else begin
            sw_run_q  <= ton & (start | (sw_run_q & ~sw_end));
            sw_pend_q <= ton & ((sw_pend_q & ~start) | tk);
            sw_req_q  <= (sw_req_q & ~swp_gnt) | sw_go;   // held until its grant (A-15)
            w1_q      <= swp_gnt;
            w2_q      <= w1_q;
            sw_ptr_q  <= {SW{~start}} & (({SW{sw_adv}} & ptr_p1) | ({SW{~sw_adv}} & sw_ptr_q));
            // the grant of a write cycle shows in the read cycle after it: count there, due for the next write cycle
            if (!sw_run_q) begin
                nd_q  <= {KW{1'b0}};
                due_q <= 1'b0;
            end else if (ph_rd) begin
                nd_q  <= nd_n;
                due_q <= nd_n == KLAST;
            end
        end
    assign swp_req  = sw_req_q;
    assign swp_slot = sw_ptr_q;
    assign swp_due  = due_q;

    reg [STW-1:0] sw_stn;
    always @* begin
        sw_stn = s2_st;
        sw_stn[SBW-1:0] = sb | (s_dt ? M_CB : M_TMO);
        if (!s_dt) begin
            sw_stn[STX + IAU2_STX_PEND_LSB] = 1'b1;
            sw_stn[STX + IAU2_STX_NOTICED_LSB +: NTW] = inc_n(s_ntd, 1'b0);
            sw_stn[STX + IAU2_STX_NOTICES_LSB +: NCW] = inc_n(s_ncs, 1'b1);
            sw_stn[STX + IAU2_STX_TIMEOUTS_LSB +: TOW] = inc_n(s_tos, 1'b1);
        end
    end
    assign swp_s2_wr   = sw_orph | (sw_rec & lo_ready);
    assign swp_s2_st   = {STW{w2_q}} & sw_stn;            // the store uses it only with swp_s2_wr
    assign swp_s2_free = 1'b0;

    // ---- control queue (B-122) ---------------------------------------------------------------------------------
    wire [CEW-1:0] eh;
    wire           ce_full, ce_empty, x_pop;
    wire [$clog2(CTL_N+1)-1:0] ce_n;
    iau2_fifo #(.DEPTH(CTL_N), .WIDTH(CEW)) u_cq (
        .clk(clk), .rst_n(rst_n), .push(ce_valid & ~ce_full), .wdata(ce_data), .pop(x_pop), .rdata(eh),
        .full(ce_full), .empty(ce_empty), .count(ce_n));
    assign ce_ready = ~ce_full;
    wire [OPW-1:0] e_op   = eh[IAU2_CE_OP_LSB +: OPW];
    wire [IAU2_CE_DRIVE_W-1:0] e_drv = eh[IAU2_CE_DRIVE_LSB +: IAU2_CE_DRIVE_W];
    wire [IAU2_CE_CB_IDX_W-1:0] e_cbi = eh[IAU2_CE_CB_IDX_LSB +: IAU2_CE_CB_IDX_W];
    wire [IAU2_CE_ARG_W-1:0] e_arg = eh[IAU2_CE_ARG_LSB +: IAU2_CE_ARG_W];
    wire [NW-1:0]  e_n    = eh[IAU2_CE_N_LSB +: NW];
    wire [IAU2_CE_STATUS_W-1:0] e_sts = eh[IAU2_CE_STATUS_LSB +: IAU2_CE_STATUS_W];
    wire [NTW-1:0] e_ep   = eh[IAU2_CE_EP_LSB +: IAU2_CE_EP_W];
    wire [CW-1:0]  e_core = eh[IAU2_CE_BITS +: CW];
    wire           e_rt = e_op == O_RETRY, e_gu = e_op == O_GIVEUP, e_ab = e_op == O_ABORT;
    wire           e_dd = e_op == O_DD, e_ra = e_op == O_RA, e_ga = e_op == O_GA, e_dt = e_op == O_DT;
    wire           e_sd = e_op == O_SD, e_rg = e_ra | e_ga;
    wire           e_wk = e_dd | e_rg | e_dt | e_sd;     // the walk commands (op codes 3..7: every code is defined)
    localparam [IAU2_CE_DRIVE_W:0] NDRV = NDRIVE[IAU2_CE_DRIVE_W:0];
    wire           e_att = ({1'b0, e_drv} < NDRV) && drv_att[e_drv[DW-1:0]];
    wire           e_dda = e_n[IAU2_CE_N_DD_ATT_LSB];                        // A-21: DRIVE_DOWN: attached when intake took it
    wire [DW-1:0]  e_d = (NDRIVE > 1) ? e_drv[DW-1:0] : {DW{1'b0}};

    // ---- CANCEL (A-07, B-138) ----------------------------------------------------------------------------------
    reg  [CAW-1:0] cwp_q, crp_q;
    reg  [CNW-1:0] ccnt_q;
    reg            cempty_q, cfull_q, crd_q;
    wire [SW-1:0]  cn_rdata;
    assign cn_ready = ~ph_rd & ~cfull_q;
    wire           cpush = cn_valid & ~ph_rd & ~cfull_q;
    wire [CNW-1:0] ccnt_n = ccnt_q + {{(CNW-1){1'b0}}, cpush} - {{(CNW-1){1'b0}}, crd_q};
    always @(posedge clk)
        if (!rst_n) begin
            cwp_q    <= {CAW{1'b0}};
            crp_q    <= {CAW{1'b0}};
            ccnt_q   <= {CNW{1'b0}};
            cempty_q <= 1'b1;
            cfull_q  <= 1'b0;
        end else begin
            if (cpush) cwp_q <= cwp_q + 1'b1;
            if (crd_q) crp_q <= crp_q + 1'b1;
            ccnt_q   <= ccnt_n;
            cempty_q <= ccnt_n == {CNW{1'b0}};
            cfull_q  <= ccnt_n == CFULL;
        end
    assign cn_empty = cempty_q;
    iau2_sram_sp #(.DEPTH(CND), .WIDTH(SW), .BANK_D(CN_BD), .BANK_W(CN_BW)) u_cn (
        .clk(clk), .en(cpush | crd_q), .we(~ph_rd), .addr(ph_rd ? crp_q : cwp_q), .wdata(cn_slot), .rdata(cn_rdata));

    // ---- per drive (ctl owns down_x, downs_x, reset_set; design.md 5.5) -------------------------------------------
    reg  [XSW-1:0]      xs_q;                            // an X_* state
    reg  [NDRIVE-1:0]   dx_q;                            // down_x: DRIVE_DOWN executed, no reset since
    reg  [NDRIVE*GNW-1:0] dsx_q;                         // downs_x: DRIVE_DOWN (and SHUTDOWN) execs, the requeue gen
    reg  [NDRIVE*NW-1:0]  rset_q;                        // reset_set: the fresh set the last reset form reset
    wire x_go   = (xs_q == X_IDLE) & ~ce_empty;
    wire dx_d   = dx_q[e_d];
    wire dead   = (e_n == IAU2_NONE_SET) | (e_n == rset_q[e_d*NW +: NW]) | shut;   // B-127
    wire s_inv  = ~e_dt & ~e_sd & ~(e_dd ? e_dda : e_att);   // Invalid NS or Format (drive commands)
    wire s_cse  = e_rg & e_att & (~dx_d | (e_ra & dead)); // Command Sequence Error, nothing reset
    wire g_dead = e_ga & e_att & dx_d & dead;            // dead drive: mark-waiting, then the dead walk
    wire g_rst  = e_rg & e_att & dx_d & ~dead;           // reset form: qr, RESET, walk, UP
    wire up_go  = (xs_q == X_UP) & rq_ready;
    genvar g;
    generate
    for (g = 0; g < NDRIVE; g = g + 1) begin : g_dv
        localparam [DW-1:0] DI = g;
        wire hit = e_d == DI;
        wire dn  = x_go & ((e_dd & e_dda & hit) | (e_sd & drv_att[g]));
        always @(posedge clk)
            if (!rst_n) begin
                dx_q[g]                <= 1'b0;
                dsx_q[g*GNW +: GNW]    <= {GNW{1'b0}};
                rset_q[g*NW +: NW]     <= {NW{1'b0}};
            end else begin
                if (dn) begin
                    dx_q[g]             <= 1'b1;
                    dsx_q[g*GNW +: GNW] <= dsx_q[g*GNW +: GNW] + 1'b1;
                end else if (up_go & hit) dx_q[g] <= 1'b0;
                if (x_go & e_wk & g_rst & hit) rset_q[g*NW +: NW] <= e_n;
            end
    end
    endgenerate

    // ---- control engine: CTL S2 decisions (B-123..B-133) -----------------------------------------------------------
    reg            creq_q, c1_q, c2_q, k1_q, k2_q, ans_q, dead_q;
    reg  [1:0]     ast_q;                                 // answer status: bit 0 Invalid NS or Format, bit 1 CSE
    reg  [SW-1:0]  op_slot_q;                             // the op's slot; the next slot to request in a walk
    reg  [NW-1:0]  rem_q;                                 // CANCEL entries of this ABORT still to end
    reg  [WNW-1:0] wn_q;                                  // IOs parked, resent or ended by this walk
    reg  [DW-1:0]  md_q;                                  // mark-waiting: drive, queue of it, position, load flag
    reg  [MQW-1:0] mq_q;
    reg  [QCW-1:0] mp_q;
    reg            mld_q;
    wire m_wk   = xs_q == X_WK;
    wire m_mk   = (xs_q == X_OP) & e_wk;                  // a mark-waiting op
    wire c_live = c2_q & ~k2_q & s2_inuse;                // k2_q: squashed behind an older op's retry (B-155)
    wire c_g    = c_live & (e_rt | e_gu) & s_ntc & (s_ntd == e_ep);   // decision guard (B-123, B-124)
    wire c_cbo  = c_g & s_cb & s_out;                     // a dead drive gave it up and may hold it: quarantine
    wire c_cbf  = c_g & s_cb & ~s_out;                    // its final record went out: free
    wire c_rtw  = c_g & e_rt & ~s_cb;                     // RETRY: fresh stamp, PARKED, NOTICE, OUT cleared
    wire c_gur  = c_g & e_gu & ~s_cb & ~s_dt;             // GIVEUP: the final record
    wire c_guq  = c_g & e_gu & ~s_cb & s_out;             // ... then quarantined (may still be at the drive)
    wire c_guf  = c_g & e_gu & ~s_cb & ~s_out;            // ... or freed
    wire c_abr  = c_live & e_ab & ~s_cb & ~s_dt;          // ABORT: ABORTED exception
    wire c_abw  = c_live & e_ab & s_ntc;                  // ... ended: NOTICE -> CB, OUT cleared (held)
    wire c_abf  = c_live & e_ab & ~s_ntc;                 // ... ended: free
    // walks (B-126, B-128..B-133): only an in-use slot of the target drive (DETACH: core; SHUTDOWN: any)
    wire rf     = e_rg & ~dead_q;                         // reset form
    wire tgt    = c_live & m_wk & (e_dt ? (s_core == e_core) : (e_sd | (s_drv == e_d)));
    wire w_dd   = tgt & e_dd & ~s_prk & ~s_cb;            // DRIVE_DOWN: PARKED
    wire w_dtf  = tgt & e_dt & s_ntc & ~s_out;            // DETACH: no command at the drive: free
    wire w_dtq  = tgt & e_dt & ~(s_ntc & ~s_out) & ~(s_cb & ~s_ntc);   // ... an orphan: quarantined
    wire w_rcb  = tgt & rf & s_cb;                        // reset form: called back: ended, not counted
    wire w_ra   = tgt & rf & e_ra & ~s_cb;                // RETRY_ALL: requeue SLOT, OUT if noticed, else a fresh stamp
    wire w_ga   = tgt & rf & e_ga & ~s_cb;                // GIVEUP_ALL: ABORTED exception, ended
    wire w_df   = tgt & ~rf & (e_ga | e_sd) & ~s_cb;      // dead GIVEUP_ALL (plain record), SHUTDOWN (ABORTED)
    wire w_end  = w_rcb | w_ga | (w_df & s_wt);           // ended: NOTICE -> held (CB, OUT and WAIT cleared), else free
    wire w_dq   = w_df & ~s_wt & ~s_ntc;                  // may be at the drive: quarantined
    wire w_dn   = w_df & ~s_wt & s_ntc;                   // held for the decision: CB (OUT kept)
    wire w_rec  = (w_ga | w_df) & ~s_dt;
    wire w_cnt  = w_dd | w_ra | w_ga | w_df;
    wire mk_w   = c2_q & m_mk & s2_inuse & (s_drv == md_q) & ~s_cb;    // mark-waiting: WAIT (never announced)
    wire c_rec  = c_gur | c_abr | w_rec;
    wire c_fail = (c_rec & ~lo_ready) | (w_ra & ~rq_ready);   // the record or the requeue entry not taken
    wire c_rty  = c2_q & ~k2_q & c_fail;                  // the op again (a walk rewinds, the younger op squashed)
    wire c_done = c2_q & ~k2_q & ~c_fail;
    wire wk_end = m_wk & c_done & (s2_slot == SLAST);
    // ST byte = (sb & keep) | set; one transform per op
    wire t_q  = c_cbo | c_guq | w_dq;                     // quarantined: tick, POOL kept, CB
    wire t_tk = c_rtw | (w_ra & ~s_ntc);                  // a fresh stamp, POOL kept
    wire t_e  = c_abw | (w_end & s_ntc);                  // ended, held: OUT and WAIT cleared, CB
    wire t_d  = w_dtq;                                    // orphan: NOTICE and OUT cleared, CB
    wire t_o  = w_ra & s_ntc, t_p = w_dd, t_c = w_dn, t_w = mk_w;
    wire [SBW-1:0] keep = t_q ? (M_TICK | M_POOL) : t_tk ? M_POOL : t_e ? ~(M_OUT | M_WT) : t_d ? ~(M_NTC | M_OUT) :
                          {SBW{1'b1}};
    wire [SBW-1:0] set  = ({SBW{t_q | t_e | t_d | t_c}} & M_CB) | ({SBW{t_o}} & M_OUT) | ({SBW{t_p}} & M_PRK) |
                          ({SBW{t_w}} & M_WT) | ({SBW{t_tk}} & ({{(SBW-TKW){1'b0}}, tick_q} << IAU2_ST_TICK_LSB));
    reg [STW-1:0] c_stn;
    always @* begin
        c_stn = s2_st;
        c_stn[SBW-1:0] = (sb & keep) | set;
    end
    assign ctl_s2_wr   = ~c_fail & (t_q | t_tk | t_e | t_d | t_o | t_p | t_c | t_w);
    assign ctl_s2_free = ~c_fail & (c_cbf | c_guf | c_abf | w_dtf | (w_end & ~s_ntc));
    assign ctl_s2_st   = {STW{c2_q}} & c_stn;             // the store uses it only with ctl_s2_wr
    assign ctl_req     = creq_q;
    assign ctl_slot    = op_slot_q;

    // ---- requeue (B-128, B-129): RESET(n) and UP held until taken; a walk's SLOT offered in its S2 cycle ----------
    wire rq_x = (xs_q == X_RST) | (xs_q == X_UP);
    assign rq_valid = rq_x | w_ra;
    reg  [RQW-1:0] rq_w;
    always @* begin
        rq_w = {RQW{1'b0}};
        rq_w[IAU2_RQ_KIND_LSB +: IAU2_RQ_KIND_W] = (xs_q == X_RST) ? IAU2_RQK_RESET : (xs_q == X_UP) ? IAU2_RQK_UP :
                                                   IAU2_RQK_SLOT;
        rq_w[IAU2_RQ_GEN_LSB +: GNW]             = dsx_q[e_d*GNW +: GNW];
        rq_w[IAU2_RQ_SET_LSB +: NW]              = e_n & {NW{xs_q == X_RST}};
        rq_w[IAU2_RQ_BITS +: DW]                 = e_d;
        rq_w[IAU2_RQ_BITS + DW +: SW]            = s2_slot & {SW{~rq_x}};
    end
    assign rq_data = rq_w;

    // ---- engine state ----------------------------------------------------------------------------------------------
    wire ans_take = ans_q & ~lo_s2 & lo_ready;
    wire det_fin  = (xs_q == X_DET) & ~rw_busy[e_core];   // B-131: the core's last line has left recw
    wire [CORES-1:0] e_oh = {{(CORES-1){1'b0}}, 1'b1} << e_core;
    wire [QCW-1:0] m_ann = mk_ann[mq_q*QCW +: QCW], m_app = mk_app[mq_q*QCW +: QCW];
    reg            orv_q, qrv_q, rwr_q;
    reg  [OAW-1:0] ora_q;
    reg  [DW-1:0]  qrd_q;
    reg  [CW-1:0]  dcore_q;
    wire [DW+MQW:0] mqw = {1'b0, md_q, mq_q};              // the ORDER queue of mark-waiting (QPD is a power of two)
    wire [QW-1:0]  mqn = mqw[QW-1:0];
    assign x_pop  = (c_done & (e_rt | e_gu)) | ans_take | det_fin;
    always @(posedge clk)
        if (!rst_n) begin
            xs_q   <= X_IDLE;
            creq_q <= 1'b0;
            c1_q   <= 1'b0;
            c2_q   <= 1'b0;
            k1_q   <= 1'b0;
            k2_q   <= 1'b0;
            ans_q  <= 1'b0;
            crd_q  <= 1'b0;
            ast_q  <= 2'b00;
            dead_q <= 1'b0;
            det_q  <= {CORES{1'b0}};
            orv_q  <= 1'b0;
            qrv_q  <= 1'b0;
            rwr_q  <= 1'b0;
            mld_q  <= 1'b0;
        end else begin
            // a walk keeps requesting after a grant until its last slot; a retry raises the request again
            creq_q <= (creq_q & ~(ctl_gnt & ~(m_wk & (op_slot_q != SLAST)))) | c_rty;
            c1_q   <= ctl_gnt;
            c2_q   <= c1_q;
            k1_q   <= ctl_gnt & c_rty;                    // the younger op, granted in the retried op's S2 cycle
            k2_q   <= k1_q;
            crd_q  <= (xs_q == X_CRD) & ~ph_rd;           // CANCEL read in the read cycle after
            qrv_q  <= x_go & e_wk & g_rst;                // completion-side reset at the reset form's start
            rwr_q  <= det_fin;
            mld_q  <= 1'b0;
            det_q  <= (det_q | ({CORES{x_go & e_dt}} & e_oh)) & ~({CORES{det_fin}} & e_oh);
            case (xs_q)
                X_IDLE:
                    if (!ce_empty) begin
                        dead_q <= 1'b0;
                        if (e_rt | e_gu) begin
                            creq_q <= 1'b1;
                            xs_q   <= X_OP;
                        end else if (e_ab) begin
                            if (e_n == {NW{1'b0}}) begin
                                ans_q <= 1'b1;
                                ast_q <= {1'b0, ~e_att};
                                xs_q  <= X_ANS;
                            end else xs_q <= X_CRD;
                        end else if (s_inv | s_cse) begin          // answer only, nothing reset (B-126, B-127)
                            ans_q <= 1'b1;
                            ast_q <= {s_cse, s_inv};
                            xs_q  <= X_ANS;
                        end else if (e_sd | g_dead) begin           // mark-waiting first (B-130, B-132)
                            dead_q <= 1'b1;
                            mld_q  <= 1'b1;
                            xs_q   <= X_MK;
                        end else if (g_rst) xs_q <= X_RST;
                        else begin                                  // DRIVE_DOWN, DETACH: the walk
                            creq_q <= 1'b1;
                            xs_q   <= X_WK;
                        end
                    end
                X_CRD: if (!ph_rd) xs_q <= X_RD;
                X_RD:  xs_q <= X_LD;
                X_LD: begin
                    creq_q <= 1'b1;
                    xs_q   <= X_OP;
                end
                X_OP:
                    if (c_done) begin
                        if (e_wk) xs_q <= X_MK;
                        else if (!e_ab) xs_q <= X_IDLE;
                        else if (rem_q == N1) begin
                            ans_q <= 1'b1;
                            ast_q <= {1'b0, ~e_att};
                            xs_q  <= X_ANS;
                        end else xs_q <= X_CRD;
                    end
                X_RST: if (rq_ready) begin
                    creq_q <= 1'b1;
                    xs_q   <= X_WK;
                end
                X_MK:
                    if (!mld_q) begin
                        if (mp_q != m_app) begin
                            orv_q <= 1'b1;
                            xs_q  <= X_MRD;
                        end else if (mq_q != MQLAST || (e_sd && md_q != DLAST)) mld_q <= 1'b1;
                        else begin
                            creq_q <= 1'b1;
                            xs_q   <= X_WK;
                        end
                    end
                X_MRD: if (orc_gnt) begin
                    orv_q <= 1'b0;
                    xs_q  <= X_LD;
                end
                X_WK: if (wk_end) begin
                    if (e_dt) xs_q <= X_DET;
                    else if (rf) xs_q <= X_UP;
                    else begin
                        ans_q <= 1'b1;
                        ast_q <= 2'b00;
                        xs_q  <= X_ANS;
                    end
                end
                X_UP: if (rq_ready) begin
                    ans_q <= 1'b1;
                    ast_q <= 2'b00;
                    xs_q  <= X_ANS;
                end
                X_DET: if (det_fin) xs_q <= X_IDLE;
                X_ANS:
                    if (ans_take) begin
                        ans_q <= 1'b0;
                        xs_q  <= X_IDLE;
                    end
                default: xs_q <= X_IDLE;
            endcase
        end
    wire [NW-1:0]  rem_m1 = rem_q - N1;                  // from flops; the late c_done is the last select
    wire           rdec   = c_done & e_ab;
    wire [SW-1:0]  slot_p1 = op_slot_q + 1'b1;
    wire           wadv   = m_wk & ctl_gnt & (op_slot_q != SLAST);
    wire           mnext  = (xs_q == X_MK) & ~mld_q & (mp_q == m_app);   // this queue is done: the next one
    always @(posedge clk) begin
        if (!rst_n) begin
            op_slot_q <= {SW{1'b0}};
            rem_q     <= {NW{1'b0}};
            wn_q      <= {WNW{1'b0}};
            md_q      <= {DW{1'b0}};
            mq_q      <= {MQW{1'b0}};
            mp_q      <= {QCW{1'b0}};
        end else begin
            if (xs_q == X_IDLE) begin
                op_slot_q <= e_n[SW-1:0] & {SW{~e_wk}};   // a walk starts at slot 0
                rem_q     <= e_n;
                wn_q      <= {WNW{1'b0}};
                md_q      <= e_sd ? {DW{1'b0}} : e_d;
                mq_q      <= {MQW{1'b0}};
            end else rem_q <= ({NW{rdec}} & rem_m1) | ({NW{~rdec}} & rem_q);
            if (xs_q == X_LD) op_slot_q <= e_wk ? or_rdata : cn_rdata;
            else if (xs_q == X_MK) op_slot_q <= {SW{1'b0}};
            else if (c_rty & m_wk) op_slot_q <= s2_slot;  // rewind to the retried op
            else if (wadv) op_slot_q <= slot_p1;
            if (c_done & w_cnt) wn_q <= wn_q + 1'b1;
            if (mld_q) mp_q <= m_ann;                     // a queue's unannounced tail starts at announced
            if ((xs_q == X_MRD) & orc_gnt) mp_q <= mp_q + 1'b1;
            if (xs_q == X_MK) ora_q <= {mqn, mp_q[PW-1:0]};
            if (mnext) begin                              // the next queue of the drive, else the next drive
                mq_q <= (mq_q == MQLAST) ? {MQW{1'b0}} : mq_q + 1'b1;
                if (mq_q == MQLAST) md_q <= md_q + 1'b1;
            end
            if (x_go) qrd_q <= e_d;
            if (det_fin) dcore_q <= e_core;
        end
    end
    assign orc_v         = orv_q;
    assign orc_addr      = ora_q;
    assign mk_d          = md_q;
    assign qr_v          = qrv_q;
    assign qr_d          = qrd_q;
    assign rw_reset_v    = rwr_q;
    assign rw_reset_core = dcore_q;
    assign det_done_v    = rwr_q;
    assign det_done_core = dcore_q;

    // ---- lo port (arb_lo, B-137): the S2 record in its S2 cycle, else the held answer ---------------------------
    // The answer's payload is held while it waits (plan 6): the control queue head (flops, popped only when the answer
    // is taken), ast_q and wn_q. The S2 payload is shown only with an S2 record or while no answer waits (lo_valid = 0
    // then); an S2 record only from a slot in use, so its RET / ST were written (no X under lo_valid, A-15)
    wire s2r  = sw_rec | c_rec;
    wire ps2  = s2r | ~ans_q;                              // the S2 payload, else the held answer
    wire xc   = ps2 & (w2_q | (c2_q & (e_ab | e_sd | (e_ga & ~dead_q))));   // an exception (TIMEOUT, ABORTED)
    assign lo_valid = s2r | ans_q;
    assign lo_s2    = s2r;
    assign lo_two   = xc;
    assign lo_core  = ps2 ? s_core : e_core;
    always @* begin
        lo_rec = {2*RW{1'b0}};
        lo_rec[IAU2_REC_CB_ARG_LSB +: IAU2_REC_CB_ARG_W] = ps2 ? s2_ret[IAU2_RET_CB_ARG_LSB +: IAU2_RET_CB_ARG_W] : e_arg;
        lo_rec[IAU2_REC_CB_IDX_LSB +: IAU2_REC_CB_IDX_W] = ps2 ? s2_ret[IAU2_RET_CB_IDX_LSB +: IAU2_RET_CB_IDX_W] : e_cbi;
        lo_rec[IAU2_REC_FLAGS_LSB +: IAU2_REC_FLAGS_W]   = IAU2_RF_VALID | (IAU2_RF_EXC & {IAU2_REC_FLAGS_W{xc}});
        if (!ps2) begin                                    // answer: ABORT cdw0 bit 0 = nothing cancelled, else wn
            if (e_ab) lo_rec[IAU2_REC_CDW0_LSB]            = e_n == {NW{1'b0}};
            else lo_rec[IAU2_REC_CDW0_LSB +: WNW]          = wn_q;
            lo_rec[IAU2_REC_STATUS_LSB +: IAU2_REC_STATUS_W] = ast_q[0] ? IAU2_STATUS_INVALID_NAMESPACE_OR_FORMAT :
                                                               ast_q[1] ? IAU2_STATUS_COMMAND_SEQUENCE_ERROR :
                                                               {IAU2_REC_STATUS_W{1'b0}};
        end else if (c2_q & e_gu) begin                    // GIVEUP: status and cdw0 named by the descriptor
            lo_rec[IAU2_REC_CDW0_LSB +: IAU2_REC_CDW0_W]     = e_arg[IAU2_REC_CDW0_W-1:0];
            lo_rec[IAU2_REC_STATUS_LSB +: IAU2_REC_STATUS_W] = e_sts;
        end else if (c2_q & e_wk)                          // GIVEUP_ALL, SHUTDOWN: the descriptor's status
            lo_rec[IAU2_REC_STATUS_LSB +: IAU2_REC_STATUS_W] = e_sts;
        else if (c2_q)
            lo_rec[IAU2_REC_STATUS_LSB +: IAU2_REC_STATUS_W] = IAU2_STATUS_ABORTED_BY_REQUEST;
        if (xc) begin
            lo_rec[RW + IAU2_EXC_SLOT_LSB +: SW]              = s2_slot;
            lo_rec[RW + IAU2_EXC_KIND_LSB +: IAU2_EXC_KIND_W] = w2_q ? IAU2_X_TIMEOUT : IAU2_X_ABORTED;
            lo_rec[RW + IAU2_EXC_DRIVE_LSB +: DW]             = s_drv;
        end
        if (ps2 & w2_q) begin
            lo_rec[RW + IAU2_EXC_NOTICES_LSB +: NCW]        = inc_n(s_ncs, 1'b1);
            lo_rec[RW + IAU2_EXC_TIMEOUTS_LSB +: TOW]       = inc_n(s_tos, 1'b1);
        end
    end

    // ---- counters: registered pulses ---------------------------------------------------------------------------
    always @(posedge clk)
        if (!rst_n) begin
            inc_timeouts <= 1'b0;
            q_inc        <= 1'b0;
            inc_overrun  <= 1'b0;
        end else begin
            inc_timeouts <= sw_rec & lo_ready;
            q_inc        <= sw_orph | (~c_fail & (t_q | t_d));
            inc_overrun  <= overrun;
        end
    wire unused = &{1'b0, ce_n, tc_p1[TCW], tc_ge[TCW-1:0], mqw[DW+MQW:QW]};
endmodule
`default_nettype wire
