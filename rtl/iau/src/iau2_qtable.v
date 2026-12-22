`default_nettype none
// Queue table of spec 3c (plan Task 8; design.md sections 1.2, 3, 4.2, 5.5, 6; B-066..B-073; D-035, D-038, D-039,
// A-04). Per queue, 16-bit modular counters (D-RC-11): appended, announced, read_upto, sq_head, completed, cq_rung,
// ccmd and cq_reported. ccmd = completed - strays (the strays count kept as its complement, so a CQ head report copies
// a word instead of subtracting); the report is taken when the doorbell write leaves the doorbell unit (its push into
// the db skid), so rung_cmds and cq_reported are one word (design.md 11, T8). Per drive: attached, up (0, 1, 2), gate
// (NEW, RUN, DOWN, FRESH), fresh (re-created sets); per queue STATE (section 3 table). Every event is applied at its
// edge; this block is the only writer. read_upto is zeroed by the completion-side reset and again by the requeue
// RESET (A-17), which also wins over a same-cycle read_upto write. room, sq_pend and cq_pend are flops loaded from
// next-state values (an event is reflected from the next cycle; abort_hold and cpl_busy enter the pends that way
// too), except a processed CQ entry (cu), which is registered first and applied one cycle later: cpl sends at most
// one per 2 cycles (one FIN op per 2 cycles), so the next entry of a queue sees the updated counters, and room grows
// one cycle later (conservative).
// pick and the lookups are combinational muxes of flops. Next-state selects are AND-OR (Yosys opt_share would merge
// ?: chains of adders).
module iau2_qtable #(
    parameter integer NQ     = 64,
    parameter integer QPD    = 2,
    parameter integer POS    = 512,
    parameter integer NDRIVE = NQ / QPD,                          // derived, never set
    parameter integer DW     = (NDRIVE > 1) ? $clog2(NDRIVE) : 1, // derived, never set
    parameter integer QW     = (NQ > 1) ? $clog2(NQ) : 1,         // derived, never set
    parameter integer PW     = (POS > 1) ? $clog2(POS) : 1        // derived, never set
) (
    clk,
    rst_n,
    drv_queues,
    att_v,
    att_drive,
    qst_v,
    qst_q,
    qst_create,
    q_state,
    drv_att,
    drv_up,
    drv_gate,
    drv_fresh,
    pick_d,
    pick_ok,
    pick_q,
    pick_pos,
    app_v,
    app_q,
    cmp_d,
    cmp_ann,
    cmp_app,
    cmpset_v,
    cmpset_q,
    cmpset_val,
    abort_hold,
    dn_v,
    dn_d,
    rst2_v,
    rst2_d,
    rst2_set,
    upq_v,
    upq_d,
    shut_v,
    sqr_q,
    sqr_ann,
    sqr_upto,
    ru_v,
    ru_q,
    ru_val,
    cu_v,
    cu_q,
    cu_ok,
    cu_sqhd,
    cu_stray,
    qr_v,
    qr_d,
    cpl_busy,
    sq_pend,
    cq_pend,
    db_q,
    db_tail,
    db_head,
    ann_v,
    ann_q,
    ring_v,
    ring_q,
    mk_d,
    mk_ann,
    mk_app
);
    `include "iau2_defs.vh"
    localparam integer C   = IAU2_QCW;
    localparam integer QNW = IAU2_DCFG_QUEUES_W, UPW = IAU2_DATT_UP_W, GTW = IAU2_DATT_GATE_W;
    localparam integer QL  = $clog2(QPD);                     // queue -> drive is a shift, index a mask
    localparam integer IW  = (QPD > 1) ? QL : 1;
    localparam integer THR = (POS / 2 < 64) ? POS / 2 : 64;   // D-038: CQ head report after min(64, POS / 2)
    localparam [UPW-1:0] UP0 = 0, UP1 = 1, UP2 = 2;
    localparam [C-1:0]   THRC = THR[C-1:0];

    input  wire                   clk;
    input  wire                   rst_n;
    input  wire [NDRIVE*QNW-1:0]  drv_queues;
    input  wire                   att_v;
    input  wire [DW-1:0]          att_drive;
    input  wire                   qst_v;
    input  wire [QW-1:0]          qst_q;
    input  wire                   qst_create;
    output wire [NQ-1:0]          q_state;
    output wire [NDRIVE-1:0]      drv_att;
    output wire [NDRIVE*UPW-1:0]  drv_up;
    output wire [NDRIVE*GTW-1:0]  drv_gate;
    output wire [NDRIVE*C-1:0]    drv_fresh;
    input  wire [DW-1:0]          pick_d;
    output wire                   pick_ok;
    output wire [QW-1:0]          pick_q;
    output wire [PW-1:0]          pick_pos;
    input  wire                   app_v;
    input  wire [QW-1:0]          app_q;
    input  wire [DW-1:0]          cmp_d;
    output wire [QPD*C-1:0]       cmp_ann;
    output wire [QPD*C-1:0]       cmp_app;
    input  wire                   cmpset_v;
    input  wire [QW-1:0]          cmpset_q;
    input  wire [C-1:0]           cmpset_val;
    input  wire [NDRIVE-1:0]      abort_hold;
    input  wire                   dn_v;
    input  wire [DW-1:0]          dn_d;
    input  wire                   rst2_v;
    input  wire [DW-1:0]          rst2_d;
    input  wire [C-1:0]           rst2_set;
    input  wire                   upq_v;
    input  wire [DW-1:0]          upq_d;
    input  wire                   shut_v;
    input  wire [QW-1:0]          sqr_q;
    output wire [C-1:0]           sqr_ann;
    output wire [C-1:0]           sqr_upto;
    input  wire                   ru_v;
    input  wire [QW-1:0]          ru_q;
    input  wire [C-1:0]           ru_val;
    input  wire                   cu_v;
    input  wire [QW-1:0]          cu_q;
    input  wire                   cu_ok;
    input  wire [PW-1:0]          cu_sqhd;
    input  wire                   cu_stray;
    input  wire                   qr_v;
    input  wire [DW-1:0]          qr_d;
    input  wire [NQ-1:0]          cpl_busy;
    output wire [NQ-1:0]          sq_pend;
    output wire [NQ-1:0]          cq_pend;
    input  wire [QW-1:0]          db_q;
    output wire [PW-1:0]          db_tail;
    output wire [PW-1:0]          db_head;
    input  wire                   ann_v;
    input  wire [QW-1:0]          ann_q;
    input  wire                   ring_v;
    input  wire [QW-1:0]          ring_q;
    input  wire [DW-1:0]          mk_d;
    output wire [QPD*C-1:0]       mk_ann;
    output wire [QPD*C-1:0]       mk_app;

    generate
    if ((1 << PW) != POS || POS < 4 || (1 << QL) != QPD || NDRIVE * QPD != NQ || QPD >= (1 << QNW) || C <= PW + 1) begin : g_err
        iau2_qtable_error_params u_err ();  // elaboration fails on purpose: POS, QPD powers of two, QUEUES field, C > PW + 1 (hup)
    end
    endgenerate

    wire [NQ*C-1:0]       app_all, ann_all, upto_all, sqh_all, cmp_all, rung_all, ccmd_all, rep_all;
    wire [NQ*PW-1:0]      room_all, applo_all, cmplo_all;
    wire [NQ-1:0]         qst_oh;      // the STATE event's queue, one-hot
    wire [NDRIVE*UPW-1:0] upn_all;     // next-state up and gate, for the pends
    wire [NDRIVE*GTW-1:0] gaten_all;

    // the processed CQ entry, registered (timing: cu_sqhd fans out to every queue's sq_head rule)
    reg           cu_v_r, cu_ok_r, cu_stray_r;
    reg  [QW-1:0] cu_q_r;
    reg  [PW-1:0] cu_sqhd_r;
    always @(posedge clk) begin
        if (!rst_n) cu_v_r <= 1'b0;
        else        cu_v_r <= cu_v;
        cu_q_r     <= cu_q;
        cu_ok_r    <= cu_ok;
        cu_stray_r <= cu_stray;
        cu_sqhd_r  <= cu_sqhd;
    end

    genvar q, d;
    // ---- per queue: counters, room, pends -------------------------------------------------------------------
    generate
    for (q = 0; q < NQ; q = q + 1) begin : g_q
        localparam [QW-1:0] QI = q;
        localparam integer  DQ = q / QPD;
        localparam [DW-1:0] DI = DQ[DW-1:0];
        reg  [C-1:0]  app_r, ann_r, upto_r, sqh_r, cmp_r, rung_r, ccmd_r, rep_r;
        reg  [PW-1:0] room_r;
        reg           sqp_r, cqp_r;
        wire h_app  = app_v & (app_q == QI);
        wire h_cset = cmpset_v & (cmpset_q == QI);
        wire h_rst2 = rst2_v & (rst2_d == DI);
        wire h_ann  = ann_v & (ann_q == QI);
        wire h_ru   = ru_v & (ru_q == QI);
        wire h_cu   = cu_v_r & (cu_q_r == QI);
        wire h_ring = ring_v & (ring_q == QI);
        wire h_qr   = qr_v & (qr_d == DI);
        assign qst_oh[q] = qst_v & (qst_q == QI);

        // B-069: sq_head += d, d = (sqhd - sq_head) mod POS, if d != 0 and announced - sq_head - d >= 0 (signed);
        // head + d keeps sqhd as its low bits and carries into the upper bits when sqhd is below the head's low bits
        wire [C-1:0]  kh   = ann_r - sqh_r;                    // announced not yet read, from flops
        wire [PW-1:0] dd   = cu_sqhd_r - sqh_r[PW-1:0];
        wire [C-1:0]  kd   = kh - {{(C-PW){1'b0}}, dd};
        wire [C-PW-1:0] hup = sqh_r[C-1:PW] + {{(C-PW-1){1'b0}}, cu_sqhd_r < sqh_r[PW-1:0]};
        wire          take = h_cu & cu_ok_r & (dd != {PW{1'b0}}) & ~kd[C-1];

        wire          k_app = ~h_rst2 & ~h_cset & ~h_app;
        wire [C-1:0]  app_n  = ({C{~h_rst2 & h_cset}} & cmpset_val) |
                               ({C{~h_rst2 & ~h_cset & h_app}} & (app_r + 1'b1)) | ({C{k_app}} & app_r);
        wire [C-1:0]  ann_n  = ({C{~h_rst2 & h_ann}} & app_r) | ({C{~h_rst2 & ~h_ann}} & ann_r);
        // read_upto is zeroed by both resets (A-17: a read issued before the completion-side reset may still write it)
        wire          k_up   = ~h_qr & ~h_rst2;
        wire [C-1:0]  upto_n = ({C{k_up & h_ru}} & ru_val) | ({C{k_up & ~h_ru}} & upto_r);
        wire [C-1:0]  sqh_n  = ({C{~h_qr & take}} & {hup, cu_sqhd_r}) | ({C{~h_qr & ~take}} & sqh_r);
        wire [C-1:0]  cmp_n  = ({C{~h_qr & h_cu}} & (cmp_r + 1'b1)) | ({C{~h_qr & ~h_cu}} & cmp_r);
        wire          cinc   = h_cu & ~cu_stray_r;
        wire [C-1:0]  ccmd_n = ({C{~h_qr & cinc}} & (ccmd_r + 1'b1)) | ({C{~h_qr & ~cinc}} & ccmd_r);
        wire [C-1:0]  rung_n = ({C{~h_qr & h_ring}} & cmp_r) | ({C{~h_qr & ~h_ring}} & rung_r);
        wire [C-1:0]  rep_n  = ({C{~h_qr & h_ring}} & ccmd_r) | ({C{~h_qr & ~h_ring}} & rep_r);

        // B-067: room = POS-1 - max(appended - sq_head, appended - cq_reported), 0 when either is POS-1 or more
        // (a head ahead of appended reads as a large difference); POS-1 - x is ~x on PW bits (0 at x = POS-1)
        wire [C-1:0]  ua = app_n - sqh_n, ub = app_n - rep_n;
        wire          full = (|ua[C-1:PW]) | (|ub[C-1:PW]);
        wire [PW-1:0] ra = ~ua[PW-1:0], rb = ~ub[PW-1:0];
        wire [PW-1:0] room_n = {PW{~full}} & ((ra < rb) ? ra : rb);

        // B-074, B-075 requests: SQ tail while announced != appended, up in {1, 2}, no abort_hold; CQ head while
        // gate RUN and min(64, POS/2) consumed, or any unreported and no entry of the queue inside cpl
        wire [UPW-1:0] upn = upn_all[DI*UPW +: UPW];
        wire [C-1:0]  cd  = cmp_n - rung_n;
        wire sqp_n = ((upn == UP1) | (upn == UP2)) & ~abort_hold[DI] & (app_n != ann_n);
        wire cqp_n = (gaten_all[DI*GTW +: GTW] == IAU2_GATE_RUN) &
                     ((cd >= THRC) | ((cd != {C{1'b0}}) & ~cpl_busy[q]));

        always @(posedge clk)
            if (!rst_n) begin
                {app_r, ann_r, upto_r, sqh_r, cmp_r, rung_r, ccmd_r, rep_r} <= {8*C{1'b0}};
                room_r <= {PW{1'b1}};
                sqp_r  <= 1'b0;
                cqp_r  <= 1'b0;
            end else begin
                app_r  <= app_n;
                ann_r  <= ann_n;
                upto_r <= upto_n;
                sqh_r  <= sqh_n;
                cmp_r  <= cmp_n;
                ccmd_r <= ccmd_n;
                rung_r <= rung_n;
                rep_r  <= rep_n;
                room_r <= room_n;
                sqp_r  <= sqp_n;
                cqp_r  <= cqp_n;
            end
        assign app_all[q*C +: C]   = app_r;
        assign ann_all[q*C +: C]   = ann_r;
        assign upto_all[q*C +: C]  = upto_r;
        assign sqh_all[q*C +: C]   = sqh_r;
        assign cmp_all[q*C +: C]   = cmp_r;
        assign rung_all[q*C +: C]  = rung_r;
        assign ccmd_all[q*C +: C]  = ccmd_r;
        assign rep_all[q*C +: C]   = rep_r;
        assign room_all[q*PW +: PW]  = room_r;
        assign applo_all[q*PW +: PW] = app_r[PW-1:0];
        assign cmplo_all[q*PW +: PW] = cmp_r[PW-1:0];
        assign sq_pend[q] = sqp_r;
        assign cq_pend[q] = cqp_r;
    end
    endgenerate

    // ---- per drive: attached, up, gate, fresh, queue STATE (design.md section 3; down events win) --------------
    generate
    for (d = 0; d < NDRIVE; d = d + 1) begin : g_d
        localparam [DW-1:0] DI = d;
        reg            att_r;
        reg  [UPW-1:0] up_r;
        reg  [GTW-1:0] gate_r;
        reg  [C-1:0]   fresh_r;
        reg  [QPD-1:0] qs_r;
        wire [QNW-1:0] nq   = drv_queues[d*QNW +: QNW];
        wire [QPD-1:0] qoh  = qst_oh[d*QPD +: QPD];
        wire           h_att = att_v & (att_drive == DI);
        wire           cre  = (|qoh) & qst_create;
        wire           del  = (|qoh) & ~qst_create;
        wire [QPD-1:0] qs_c = qs_r | ({QPD{qst_create}} & qoh);
        reg  [QPD-1:0] used;                                  // the drive's queues: index < QUEUES
        integer i;
        always @* for (i = 0; i < QPD; i = i + 1) used[i] = i < {{(32-QNW){1'b0}}, nq};
        wire           cre_all = cre & (&(qs_c | ~used));
        wire           h_dn   = dn_v & (dn_d == DI);
        wire           h_rst2 = rst2_v & (rst2_d == DI);
        wire           h_upq  = upq_v & (upq_d == DI);
        wire           g_new  = gate_r == IAU2_GATE_NEW, g_run = gate_r == IAU2_GATE_RUN;
        wire           g_down = gate_r == IAU2_GATE_DOWN, g_fresh = gate_r == IAU2_GATE_FRESH;
        wire           rmatch = h_rst2 & g_fresh & (fresh_r == rst2_set);
        wire           down   = h_att | del | h_dn | shut_v;
        // gate: attach, then delete, then create of the last queue, then a matching RESET
        wire [GTW-1:0] gate_n = h_att ? IAU2_GATE_NEW :
                                del ? (g_new ? IAU2_GATE_NEW : IAU2_GATE_DOWN) :
                                cre_all ? (g_new ? IAU2_GATE_RUN : g_down ? IAU2_GATE_FRESH : gate_r) :
                                rmatch ? IAU2_GATE_RUN : gate_r;
        wire [UPW-1:0] up_n   = down ? UP0 :
                                (cre_all & g_new) ? UP1 :
                                h_rst2 ? ((rmatch | g_run) ? UP2 : up_r) :
                                (h_upq & g_run) ? UP1 : up_r;
        always @(posedge clk)
            if (!rst_n) begin
                att_r   <= 1'b0;
                up_r    <= UP0;
                gate_r  <= IAU2_GATE_NEW;
                fresh_r <= {C{1'b0}};
                qs_r    <= {QPD{1'b0}};
            end else begin
                att_r   <= att_r | h_att;
                up_r    <= up_n;
                gate_r  <= gate_n;
                if (h_att) fresh_r <= {C{1'b0}};
                else if (cre_all & g_down) fresh_r <= fresh_r + 1'b1;
                qs_r    <= {QPD{~del}} & qs_c;
            end
        assign upn_all[d*UPW +: UPW]   = up_n;
        assign gaten_all[d*GTW +: GTW] = gate_n;
        assign drv_att[d]              = att_r;
        assign drv_up[d*UPW +: UPW]    = up_r;
        assign drv_gate[d*GTW +: GTW]  = gate_r;
        assign drv_fresh[d*C +: C]     = fresh_r;
        assign q_state[d*QPD +: QPD]   = qs_r;
    end
    endgenerate

    // ---- pick (B-068): the drive's queue with the most room among index < QUEUES, ties to the lowest -----------
    wire [QPD*PW-1:0] prm = room_all[pick_d*QPD*PW +: QPD*PW];
    wire [QPD*PW-1:0] ppo = applo_all[pick_d*QPD*PW +: QPD*PW];
    wire [QNW-1:0]    pnq = drv_queues[pick_d*QNW +: QNW];
    reg  [PW-1:0]     best;
    reg  [IW-1:0]     bi;
    integer j;
    always @* begin
        best = {PW{1'b0}};
        bi   = {IW{1'b0}};
        for (j = 0; j < QPD; j = j + 1)
            if (j < {{(32-QNW){1'b0}}, pnq} && prm[j*PW +: PW] > best) begin
                best = prm[j*PW +: PW];
                bi   = j[IW-1:0];
            end
    end
    wire [31:0] pq32 = {{(32-DW){1'b0}}, pick_d} * QPD + {{(32-IW){1'b0}}, bi};
    assign pick_ok  = best != {PW{1'b0}};
    assign pick_q   = pq32[QW-1:0];
    assign pick_pos = ppo[bi*PW +: PW];
    wire   unused   = &{1'b0, pq32[31:QW], sqh_all, cmp_all, rung_all, ccmd_all, rep_all};  // SVA and tbs read them

    // ---- lookups ----------------------------------------------------------------------------------------------
    assign cmp_ann  = ann_all[cmp_d*QPD*C +: QPD*C];
    assign cmp_app  = app_all[cmp_d*QPD*C +: QPD*C];
    assign mk_ann   = ann_all[mk_d*QPD*C +: QPD*C];
    assign mk_app   = app_all[mk_d*QPD*C +: QPD*C];
    assign sqr_ann  = ann_all[sqr_q*C +: C];
    assign sqr_upto = upto_all[sqr_q*C +: C];
    assign db_tail  = applo_all[db_q*PW +: PW];
    assign db_head  = cmplo_all[db_q*PW +: PW];
endmodule
`default_nettype wire
