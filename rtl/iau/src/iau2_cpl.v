`default_nettype none
// Completion receiver and finisher of spec 3d steps 1-7 (plan Task 12; design.md 1.2, 4.2, 5.2, 6; B-094..B-103;
// D-035, D-038, D-039, D-042, A-15).
// Input buffer: the CQ writes the responder routes here (cw: CQ region of q, requester = drive(q), 16 bytes) enter a
// CPLIN_N-entry buffer in arrival order: queue (flops, read in parallel for cpl_busy), {cid >= SLOTS, slot} and
// {status, sqhd, cdw0} (iau2_rf). Pointers wr (push), iss (next to issue), ret (oldest not processed); cw_ready is a
// flop (room after this cycle's push and processing).
// Issue, at most one per write cycle, in order: the entry at iss requests a FIN SUP op on its slot (fin_req and
// fin_slot from flops, held until the grant, A-15); an entry with cid >= SLOTS passes its write cycle without one
// (pseudo grant pg_q), so every entry has an S2 read cycle and processed entries (cu_v) come at most one per 2 cycles,
// in arrival order (B-094, B-101).
// S2 (read cycle, the store's S2 bus): validate (slot in use at the queue's drive, B-094), decide (B-096..B-098: CB
// set; parked without a decision; detached core; error notice; success), answer the store (fin_s2_wr, fin_s2_st,
// fin_s2_free), offer the record to recw (fn_valid; fn_ready combinational) and report the entry to qtable (cu_v:
// cu_ok = valid, its sqhd goes to the B-069 rule; cu_stray = dropped by validation or by the decision).
// A record recw does not take (fn_ready = 0) leaves its entry unprocessed: nothing is written, iss rewinds to it and
// the op in S0 (the younger one) is squashed in its S2 (kill flag): both re-issue in order (design.md 5.2, B-100).
// cpl_busy[q]: an entry of q is in the buffer (through its cu_v cycle). inc_dropped, inc_late: registered pulses.
module iau2_cpl #(
    parameter integer NQ     = 64,
    parameter integer QPD    = 2,
    parameter integer POS    = 512,
    parameter integer SLOTS  = 16384,
    parameter integer CORES  = 16,
    parameter integer NDRIVE = NQ / QPD,                           // derived, never set
    parameter integer SW     = (SLOTS > 1) ? $clog2(SLOTS) : 1,    // derived, never set
    parameter integer CW     = (CORES > 1) ? $clog2(CORES) : 1,    // derived, never set
    parameter integer DW     = (NDRIVE > 1) ? $clog2(NDRIVE) : 1,  // derived, never set
    parameter integer QW     = (NQ > 1) ? $clog2(NQ) : 1,          // derived, never set
    parameter integer PW     = (POS > 1) ? $clog2(POS) : 1         // derived, never set
) (
    clk, rst_n, ph_rd,
    cw_valid, cw_q, cw_cqe, cw_ready,
    cu_v, cu_q, cu_ok, cu_sqhd, cu_stray, cpl_busy,
    fin_req, fin_slot, fin_gnt, s2_slot, s2_inuse, s2_ret, s2_st, fin_s2_wr, fin_s2_st, fin_s2_free,
    det,
    fn_valid, fn_core, fn_two, fn_rec, fn_ready,
    inc_dropped, inc_late
);
    `include "iau2_defs.vh"
    localparam integer CQW  = IAU2_CQE_BITS;
    localparam integer RETW = IAU2_RET_BITS + CW;                 // return word: cb_arg, cb_idx, core
    localparam integer STX  = IAU2_ST_BITS + DW;                  // state word: byte, drive, then the STX fields
    localparam integer STW  = STX + IAU2_STX_BITS;
    localparam integer RW   = IAU2_REC_BITS;                      // one record position
    localparam integer QSH  = (QPD > 1) ? $clog2(QPD) : 0;        // queue -> drive shift (QPD a power of two)
    localparam integer N    = IAU2_CPLIN_N;                       // 3 keep one completion per 2 cycles with a registered
                                                                  // cw_ready; 4 for the wrap
    localparam integer AW   = $clog2(N);
    localparam integer N1   = N - 1;
    localparam [AW:0]  NV   = N[AW:0], NV1 = N1[AW:0];
    localparam integer CIW  = IAU2_CQE_CID_W;
    localparam integer DPW  = IAU2_CQE_CDW0_W;
    localparam integer STSW = IAU2_CQE_STATUS_W;
    localparam integer SCL  = IAU2_CQE_SC_LSB - IAU2_CQE_STATUS_LSB;
    localparam integer SCTL = IAU2_CQE_SCT_LSB - IAU2_CQE_STATUS_LSB;
    localparam integer PL   = IAU2_CQE_P_LSB - IAU2_CQE_STATUS_LSB;
    localparam integer NTW  = IAU2_STX_NOTICED_W, NCW = IAU2_STX_NOTICES_W, TOW = IAU2_STX_TIMEOUTS_W;
    localparam integer EA   = SW + 1;                             // issue fields {cid >= SLOTS, slot}
    localparam integer EB   = STSW + PW + DPW;                    // S2 fields {status, sqhd, cdw0}

    input  wire                 clk;
    input  wire                 rst_n;
    input  wire                 ph_rd;
    input  wire                 cw_valid;
    input  wire [QW-1:0]        cw_q;
    input  wire [CQW-1:0]       cw_cqe;
    output wire                 cw_ready;
    output wire                 cu_v;
    output wire [QW-1:0]        cu_q;
    output wire                 cu_ok;
    output wire [PW-1:0]        cu_sqhd;
    output wire                 cu_stray;
    output reg  [NQ-1:0]        cpl_busy;
    output wire                 fin_req;
    output wire [SW-1:0]        fin_slot;
    input  wire                 fin_gnt;
    input  wire [SW-1:0]        s2_slot;
    input  wire                 s2_inuse;
    input  wire [RETW-1:0]      s2_ret;
    input  wire [STW-1:0]       s2_st;
    output wire                 fin_s2_wr;
    output wire [STW-1:0]       fin_s2_st;
    output wire                 fin_s2_free;
    input  wire [CORES-1:0]     det;
    output wire                 fn_valid;
    output wire [CW-1:0]        fn_core;
    output wire                 fn_two;
    output reg  [2*RW-1:0]      fn_rec;
    input  wire                 fn_ready;
    output reg                  inc_dropped;
    output reg                  inc_late;

    integer i, j;

    // ---- input buffer --------------------------------------------------------------------------------------------
    reg  [AW:0]    wr_q, iss_q, ret_q;      // pointers with a wrap bit
    reg            rdy_q;
    reg  [N-1:0]   v_q;                     // entry holds an unprocessed completion
    reg  [QW-1:0]  qf_q [0:N-1];
    wire [AW-1:0]  wi = wr_q[AW-1:0], ii = iss_q[AW-1:0], ri = ret_q[AW-1:0];
    wire           push = cw_valid & rdy_q;
    wire [CIW-1:0] cid  = cw_cqe[IAU2_CQE_CID_LSB +: CIW];
    wire [EA-1:0]  ea;
    wire [EB-1:0]  eb;
    iau2_rf #(.DEPTH(N), .WIDTH(EA), .NR(1)) u_rfa (
        .clk(clk), .we(push), .waddr(wi), .wdata({|cid[CIW-1:SW], cid[SW-1:0]}), .raddr(ii), .rdata(ea));
    iau2_rf #(.DEPTH(N), .WIDTH(EB), .NR(1)) u_rfb (
        .clk(clk), .we(push), .waddr(wi), .raddr(ri), .rdata(eb),
        .wdata({cw_cqe[IAU2_CQE_STATUS_LSB +: STSW], cw_cqe[IAU2_CQE_SQHD_LSB +: PW], cw_cqe[IAU2_CQE_CDW0_LSB +: DPW]}));
    always @(posedge clk)
        if (push) qf_q[wi] <= cw_q;
    assign cw_ready = rdy_q;

    always @* begin
        cpl_busy = {NQ{1'b0}};
        for (i = 0; i < N; i = i + 1)
            for (j = 0; j < NQ; j = j + 1)
                if (v_q[i] && qf_q[i] == j[QW-1:0]) cpl_busy[j] = 1'b1;
    end

    // ---- issue (write cycles; the grant shows in the read cycle after) -------------------------------------------
    reg  pg_q;                              // pseudo grant: a cid >= SLOTS entry passed its write cycle
    wire has   = iss_q != wr_q;
    wire nos_i = ea[SW];
    assign fin_req  = has & ~nos_i;
    assign fin_slot = ea[SW-1:0];
    wire is0 = fin_gnt | pg_q;              // an op enters S0 (read cycle)

    // op flags: S1 (write cycle), S2 (read cycle): valid, real SUP op, killed (squashed behind a retry)
    reg  f1_v_q, f1_r_q, f1_k_q, f2_v_q, f2_r_q, f2_k_q;

    // ---- S2: validate and decide (the entry at ret) --------------------------------------------------------------
    // In the S1 write cycle of a live op the entry at ret is that op's (an older op was processed in the read cycle
    // before, or this op is killed), so its queue and error test are registered there (timing: no ret mux and status
    // decode in front of the S2 decision); during S2 ret still points at it (cdw0, sqhd, status from eb).
    wire [STSW-1:0] stt  = eb[PW+DPW +: STSW];
    wire [STSW-1:0] sts  = stt & ~({{(STSW-1){1'b0}}, 1'b1} << PL);     // the record's status: phase cleared
    reg  [QW-1:0]   q2_q;
    reg             err_q;
    always @(posedge clk) begin
        q2_q  <= qf_q[ri];
        err_q <= (stt[SCL +: IAU2_CQE_SC_W] != IAU2_SC_SUCCESS) | (stt[SCTL +: IAU2_CQE_SCT_W] != IAU2_SCT_GENERIC);
    end
    wire [QW-1:0]   q2d  = q2_q >> QSH;
    wire [CW-1:0]   core = s2_ret[IAU2_RET_BITS +: CW];
    wire live  = f2_v_q & ~f2_k_q;
    wire valid = f2_r_q & s2_inuse & (s2_st[IAU2_ST_BITS +: DW] == q2d[DW-1:0]);   // B-094
    wire cb    = s2_st[IAU2_ST_CB_LSB], ntc = s2_st[IAU2_ST_NOTICE_LSB], out = s2_st[IAU2_ST_OUT_LSB];
    wire prk   = s2_st[IAU2_ST_PARKED_LSB], pend = s2_st[STX + IAU2_STX_PEND_LSB];
    wire dt    = det[core];
    wire no    = ntc & out;
    wire lt    = ~cb & prk & ~(ntc & ~pend);   // parked, no decision taken (B-097)
    wire nrm   = ~cb & ~lt;
    wire d_out  = cb & no;                     // B-096: no longer at the drive, the decision frees; late
    wire d_qrel = cb & ~ntc;                   // B-096: quarantine released: free; late
    wire d_lrec = lt & no;                     // B-097: final record unless detached, then held (CB); late
    wire d_drop = (cb & ntc & ~out) | (lt & ~no);    // duplicate or a drive being reset: dropped (stray)
    wire d_err  = nrm & ~dt & err_q;             // B-098: ERROR exception, slot held
    wire d_ok   = nrm & ~dt & ~err_q;            // B-098: record, then free
    wire need  = valid & ((d_lrec & ~dt) | d_err | d_ok);
    wire stray = ~valid | d_drop;
    wire late  = valid & (d_out | d_qrel | d_lrec);
    wire wr_c  = valid & (d_out | d_lrec | d_err);
    wire fr_c  = valid & (d_qrel | (nrm & dt) | d_ok);
    assign fn_valid = live & need;
    wire fail = fn_valid & ~fn_ready;          // the record does not fit: retry in order
    wire acc  = live & ~fail;                  // the entry is processed in this cycle

    // count increments with log-depth carries (bit k toggles when every bit below is 1; an 8-bit ripple carry was the
    // 1,000 ps reg2out path): noticed + 1 wraps, notices + 1 saturates at the field maximum (255)
    wire [NCW-1:0] ncs  = s2_st[STX + IAU2_STX_NOTICES_LSB +: NCW];
    wire [NTW-1:0] ntd  = s2_st[STX + IAU2_STX_NOTICED_LSB +: NTW];
    wire [NCW-1:0] ncs1;
    wire [NTW-1:0] ntd1;
    wire           nsat = &ncs;
    assign ncs1[0] = ncs[0] ^ ~nsat;
    assign ntd1[0] = ~ntd[0];
    genvar k;
    generate
    for (k = 1; k < NCW; k = k + 1) begin : g_ncs
        assign ncs1[k] = ncs[k] ^ (&ncs[k-1:0] & ~nsat);
    end
    for (k = 1; k < NTW; k = k + 1) begin : g_ntd
        assign ntd1[k] = ntd[k] ^ (&ntd[k-1:0]);
    end
    endgenerate
    reg  [STW-1:0] stn;
    always @* begin
        stn = s2_st;
        stn[IAU2_ST_OUT_LSB] = 1'b0;                       // every write clears OUT
        stn[IAU2_ST_CB_LSB]  = cb | d_lrec;                // the late record ended the IO: held for the decision
        if (nrm & err_q) begin                               // notice (written only without det): tick, POOL kept
            stn[IAU2_ST_PARKED_LSB] = 1'b1;
            stn[IAU2_ST_NOTICE_LSB] = 1'b1;
            stn[IAU2_ST_WAIT_LSB]   = 1'b0;
            stn[STX + IAU2_STX_PEND_LSB] = 1'b1;
            stn[STX + IAU2_STX_NOTICED_LSB +: NTW] = ntd1;
            stn[STX + IAU2_STX_NOTICES_LSB +: NCW] = ncs1;
        end
    end
    always @* begin                                        // plain record, or an ERROR exception (two positions)
        fn_rec = {2*RW{1'b0}};
        fn_rec[IAU2_REC_CB_ARG_LSB +: IAU2_REC_CB_ARG_W] = s2_ret[IAU2_RET_CB_ARG_LSB +: IAU2_RET_CB_ARG_W];
        fn_rec[IAU2_REC_CDW0_LSB +: IAU2_REC_CDW0_W]     = eb[0 +: DPW];
        fn_rec[IAU2_REC_STATUS_LSB +: IAU2_REC_STATUS_W] = sts;
        fn_rec[IAU2_REC_CB_IDX_LSB +: IAU2_REC_CB_IDX_W] = s2_ret[IAU2_RET_CB_IDX_LSB +: IAU2_RET_CB_IDX_W];
        fn_rec[IAU2_REC_FLAGS_LSB +: IAU2_REC_FLAGS_W]   = IAU2_RF_VALID | (IAU2_RF_EXC & {IAU2_REC_FLAGS_W{d_err}});
        fn_rec[RW + IAU2_EXC_SLOT_LSB +: SW]             = s2_slot;
        fn_rec[RW + IAU2_EXC_KIND_LSB +: IAU2_EXC_KIND_W] = IAU2_X_ERROR;
        fn_rec[RW + IAU2_EXC_DRIVE_LSB +: DW]            = s2_st[IAU2_ST_BITS +: DW];
        fn_rec[RW + IAU2_EXC_NOTICES_LSB +: NCW]         = ncs1;
        fn_rec[RW + IAU2_EXC_TIMEOUTS_LSB +: TOW]        = s2_st[STX + IAU2_STX_TIMEOUTS_LSB +: TOW];
    end
    assign fn_core     = core;
    assign fn_two      = d_err;
    assign fin_s2_wr   = acc & wr_c;
    assign fin_s2_free = acc & fr_c;
    assign fin_s2_st   = {STW{live & f2_r_q & s2_inuse}} & stn;     // the store uses it only with fin_s2_wr
    assign cu_v        = acc;
    assign cu_q        = q2_q;
    assign cu_ok       = valid;
    assign cu_sqhd     = eb[DPW +: PW];
    assign cu_stray    = stray;

    // ---- state: pointers and flags; the late selects (acc, fail) are the last AND-OR terms ----------------------
    wire [AW:0] used   = wr_q - ret_q;
    wire [AW:0] wr_p1  = wr_q + 1'b1, ret_p1 = ret_q + 1'b1, iss_p1 = iss_q + 1'b1;
    wire [AW:0] iss_k  = ({(AW+1){is0}} & iss_p1) | ({(AW+1){~is0}} & iss_q);
    wire        rdy_k  = (used != NV) & ~((used == NV1) & push);
    always @(posedge clk)
        if (!rst_n) begin
            wr_q        <= {(AW+1){1'b0}};
            iss_q       <= {(AW+1){1'b0}};
            ret_q       <= {(AW+1){1'b0}};
            rdy_q       <= 1'b1;
            pg_q        <= 1'b0;
            f1_v_q      <= 1'b0;
            f1_r_q      <= 1'b0;
            f1_k_q      <= 1'b0;
            f2_v_q      <= 1'b0;
            f2_r_q      <= 1'b0;
            f2_k_q      <= 1'b0;
            inc_dropped <= 1'b0;
            inc_late    <= 1'b0;
        end else begin
            wr_q   <= ({(AW+1){push}} & wr_p1) | ({(AW+1){~push}} & wr_q);
            ret_q  <= ({(AW+1){acc}} & ret_p1) | ({(AW+1){~acc}} & ret_q);
            iss_q  <= ({(AW+1){fail}} & ret_q) | ({(AW+1){~fail}} & iss_k);
            rdy_q  <= acc | rdy_k;
            pg_q   <= ~ph_rd & has & nos_i;
            f1_v_q <= is0;
            f1_r_q <= fin_gnt;
            f1_k_q <= fail;
            f2_v_q <= f1_v_q;
            f2_r_q <= f1_r_q;
            f2_k_q <= f1_k_q;
            inc_dropped <= live & stray;                   // a stray needs no record, so it is never refused
            inc_late    <= acc & late;
        end

    genvar g;
    generate
    for (g = 0; g < N; g = g + 1) begin : g_v
        localparam [AW-1:0] E = g;
        always @(posedge clk)
            if (!rst_n) v_q[g] <= 1'b0;
            else        v_q[g] <= (v_q[g] | (push & (wi == E))) & ~(acc & (ri == E));
    end
    endgenerate

    // really unused: CQE bits between CDW0 and SQHD (reserved), SQHD above PW, SQID; queue bits above the drive index
    localparam integer CQ_RSV = IAU2_CQE_SQHD_LSB - IAU2_CQE_CDW0_LSB - DPW;
    localparam integer CQ_HI  = IAU2_CQE_CID_LSB - IAU2_CQE_SQHD_LSB - PW;
    wire [QW-1:0] q2d_hi = q2d >> DW;
    wire unused = &{1'b0, cw_cqe[IAU2_CQE_CDW0_LSB + DPW +: CQ_RSV], cw_cqe[IAU2_CQE_SQHD_LSB + PW +: CQ_HI], q2d_hi};
    generate
    if ((1 << AW) != N || (1 << QSH) != QPD) begin : g_err
        iau2_cpl_error_cplin_n_or_qpd_not_a_power_of_two u_err ();  // elaboration fails on purpose (pointer wrap, queue -> drive shift)
    end
    endgenerate
endmodule
`default_nettype wire
