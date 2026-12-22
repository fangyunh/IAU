// Bound assertions and cover points of iau2_responder (plan Task 11; design.md B-079, B-081..B-085, B-092, B-093,
// B-154, A-17). dp beats come in request order: per read request (dq handshake) ceil(len / beat bytes) beats with
// dp_last on the last, or one error beat (data 0, dp_last); cid of every built SQ entry equals the slot its ORDER read
// returned; an SQ beat is nonzero only at a position announced when the request was decoded (B-084 rule on the
// sampled announced / read_upto), and read_upto moves by 1 + the largest built offset, unless a requeue RESET of the
// drive landed from the take on (A-17). The shadows decode each request themselves (the layout's window formulas and
// B-081 on the face values), so the RTL's decode, k0 and lookup queue are checked, not trusted. dq_ready falls only
// when the target is full; cw carries only CQ writes of the requester's own attached queue; SRAM requests come from
// read cycles, the PLR request is held through its grant; RQB is never pushed full or popped empty; dp holds under
// back-pressure.
`default_nettype none
/* verilator coverage_off */   // bind-module wires and shadows are not RTL code coverage; its cover points still count
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */

module iau2_responder_sva #(
    // every width comes from the bind (the responder's layout-derived localparams), none has a default
    parameter integer NQ,
    parameter integer QPD,
    parameter integer POS,
    parameter integer NDRIVE,
    parameter integer SW,
    parameter integer DW,
    parameter integer QW,
    parameter integer C,
    parameter integer XW,
    parameter integer DQL,
    parameter integer DQS,
    parameter integer DQT,
    parameter integer CQW,
    parameter integer BPMAX,     // largest legal pending bad count
    parameter integer NK,        // request kinds in Q
    parameter [1:0]   KSQ,       // the SQ-read kind
    parameter integer STB        // state byte bits (the ST drive field sits above it)
) (
    input wire              clk,
    input wire              rst_n,
    input wire              ph_rd,
    input wire              dq_valid,
    input wire              dq_write,
    input wire [63:0]       dq_addr,
    input wire [DQL-1:0]    dq_len,
    input wire [DQS-1:0]    dq_src,
    input wire [DQT-1:0]    dq_tag,
    input wire [CQW-1:0]    dq_wdata,
    input wire              dq_ready,
    input wire              dp_valid,
    input wire [XW-1:0]     dp_data,
    input wire [DQT-1:0]    dp_tag,
    input wire              dp_last,
    input wire              dp_err,
    input wire              dp_ready,
    input wire              cw_valid,
    input wire [QW-1:0]     cw_q,
    input wire [CQW-1:0]    cw_cqe,
    input wire              cw_ready,
    input wire [NDRIVE-1:0] drv_att,
    input wire [QW-1:0]     sqr_q,
    input wire [C-1:0]      sqr_ann,
    input wire [C-1:0]      sqr_upto,
    input wire              ru_v,
    input wire [QW-1:0]     ru_q,
    input wire [C-1:0]      ru_val,
    input wire              rst2_v,
    input wire [DW-1:0]     rst2_d,
    input wire              orr_v,
    input wire              orr_gnt,
    input wire [SW-1:0]     or_rdata,
    input wire              cr_v,
    input wire              plr_req,
    input wire [SW-1:0]     plr_slot,
    input wire              plr_gnt,
    input wire              take,
    input wire              q_v_q,
    input wire [1:0]        q_kd_q,
    input wire              a_v_q,
    input wire              b_v_q,
    input wire              b_lst_q,
    input wire              b_blt_q,
    input wire              b_err_q,
    input wire              mv,
    input wire              a_blt_q,
    input wire              pl_s2_q,
    input wire              plr_inf_q,
    input wire              s2_inuse,
    input wire [STB+DW-1:0] s2_st,
    input wire [DW-1:0]     q_drv_q,
    input wire              rqb_push,
    input wire              rqb_pop,
    input wire              rqb_full,
    input wire              rqb_empty,
    input wire [$clog2(BPMAX+1)-1:0] bp_q
);
    `include "iau2_defs.vh"
    localparam integer QSH = (QPD > 1) ? $clog2(QPD) : 0;
    localparam integer CIDL = IAU2_NVC_CID_LSB, CIDW = IAU2_NVC_CID_W;
    localparam integer BB = XW / 8;                                  // bytes per dp beat
    localparam integer SQE = IAU2_WIN_SQ_ESZ_LOG2, SQB = 1 << SQE, WPL = IAU2_WIN_POS_LOG2;

    // ---- shadows: requests (dq order), decode records (take order = request order), ORDER slots, ru values ----------
    typedef struct { logic [DQT-1:0] tag; int nb; } rq_t;
    typedef struct { logic [63:0] a; int len; int src; } pd_t;    // accepted reads not yet taken
    typedef struct { bit sqr; bit sq; int k0; int rdy; int seq; bit ru; } dc_t;
    typedef struct { int q; int val; int seq; } ru_t;
    rq_t rq[$];
    pd_t pd[$];
    dc_t dc[$];
    ru_t ruq[$];
    int  sl[$];
    int  bi, seq_n;               // beat index inside the head request, decode sequence number
    bit  ocap;
    always @(posedge clk)
        if (!rst_n) begin
            rq.delete(); pd.delete(); dc.delete(); ruq.delete(); sl.delete();
            bi = 0; seq_n = 0; ocap = 1'b0;
        end else begin
            if (ocap) sl.push_back(or_rdata);                        // the write cycle after the granted read
            ocap = orr_v && orr_gnt;
            if (dq_valid && dq_ready && !dq_write) begin
                rq.push_back('{dq_tag, (dq_len + BB - 1) / BB});
                pd.push_back('{dq_addr, dq_len, dq_src});
            end
            if (take) begin
                dc_t d;
                pd_t r;
                longint unsigned o;
                int e, q, pos, n;
                a_take: assert (pd.size() != 0) else $error("B-079 a decode takes an accepted read");
                r = '{64'd0, 0, 0};
                if (pd.size() != 0) r = pd.pop_front();
                // the SQ window of the layout (iau2_abi.h), and B-081 on the request's own fields
                d.sqr = r.a >= IAU2_WIN_SQ && r.a < IAU2_WIN_CQ;
                o = (r.a - IAU2_WIN_SQ) >> SQE;
                q = int'(o >> WPL); pos = int'(o % (1 << WPL)); n = r.len / SQB;
                d.sq = d.sqr && r.a % SQB == 0 && r.len % SQB == 0 && r.len != 0 && q < NQ && drv_att[q >> QSH] &&
                       r.src == (q >> QSH) && pos + n <= POS;
                if (d.sq)
                    a_sqr: assert (sqr_q == q) else $error("B-084 announced and read_upto of the request's queue");
                d.k0 = (pos + POS - int'(sqr_upto) % POS) % POS; d.rdy = int'(C'(sqr_ann - sqr_upto));
                d.seq = seq_n++; d.ru = 1'b0;
                e = 0;
                if (d.sq)
                    for (int j = 0; j < n; j++)
                        if ((d.k0 + j) % POS < d.rdy && (d.k0 + j) % POS + 1 > e) e = (d.k0 + j) % POS + 1;
                if (e != 0) begin ruq.push_back('{q, int'(C'(sqr_upto + e)), d.seq}); d.ru = 1'b1; end
                dc.push_back(d);
            end
            if (ru_v) begin
                a_ru: assert (ruq.size() != 0 && ru_q == ruq[0].q && ru_val == ruq[0].val)
                    else $error("B-084 read_upto := read_upto + 1 + the largest built offset, once per request");
                if (ruq.size() != 0) void'(ruq.pop_front());
            end
            // A-17: a requeue RESET of the drive from the take on drops the request's read_upto write (one in the
            // last issue's own cycle is still sent; qtable lets the RESET win)
            if (rst2_v)
                for (int i = ruq.size() - 1; i >= 0; i--)
                    if ((ruq[i].q >> QSH) == int'(rst2_d)) ruq.delete(i);
            if (dp_valid && dp_ready) begin
                a_rq: assert (rq.size() != 0 && dc.size() != 0 && dp_tag == rq[0].tag)
                    else $error("B-085 dp beats in request order");
                if (rq.size() != 0 && dc.size() != 0) begin
                    if (dp_err) begin
                        a_err: assert (bi == 0 && dp_last && dp_data == {XW{1'b0}} && !dc[0].sq)
                            else $error("B-081/B-082 a refused request (an SQ read only past a bound) is one error beat with data 0");
                    end else begin
                        a_sq_ok: assert (!dc[0].sqr || dc[0].sq) else $error("B-081 an SQ read past a bound is refused");
                        a_last: assert (dp_last == (bi + 1 == rq[0].nb))
                            else $error("B-085 ceil(len/64) beats, dp_last on the last");
                        if (dc[0].sq) begin
                            bit blt;
                            blt = (dc[0].k0 + bi) % POS < dc[0].rdy;
                            // B-093: only announced positions return nonzero; built entries carry the ORDER slot
                            a_ann: assert (blt == b_blt_q && (blt || dp_data == {XW{1'b0}}))
                                else $error("B-084/B-093 entry built iff (pos + j - read_upto) mod POS < announced - read_upto");
                            if (blt) begin
                                a_cid: assert (sl.size() != 0 && dp_data[CIDL +: CIDW] == CIDW'(sl[0]))
                                    else $error("B-093 cid equals the order-list slot");
                                if (sl.size() != 0) void'(sl.pop_front());
                            end
                        end
                    end
                    if (dp_last) begin
                        a_ru_done: assert (!dc[0].ru || ruq.size() == 0 || ruq[0].seq > dc[0].seq)
                            else $error("B-084 read_upto moved before the request's last beat");
                        void'(rq.pop_front());
                        void'(dc.pop_front());
                        bi = 0;
                    end else bi++;
                end
            end
        end

    // ---- write routing and ready (B-079, B-083, B-154) -----------------------------------------------------------------
    wire [IAU2_WD_BITS-1:0] wd = iau2_win_decode(dq_addr);
    wire [IAU2_WD_INDEX_W-1:0] wix = wd[IAU2_WD_INDEX_LSB +: IAU2_WD_INDEX_W];
    wire [IAU2_WD_INDEX_W-1:0] wdr = wix >> QSH;
    wire w_own = wd[IAU2_WD_REGION_LSB +: IAU2_WD_REGION_W] == IAU2_WR_CQ && wix < NQ && drv_att[wdr] &&
                 dq_src == wdr && dq_len == CQW / 8;
    a_cw: assert property (@(posedge clk) disable iff (!rst_n)
        cw_valid == (dq_valid && dq_write && w_own) && (!cw_valid || cw_q == wix && cw_cqe == dq_wdata));
    a_dq_ready: assert property (@(posedge clk) disable iff (!rst_n)
        dq_valid && !dq_ready |-> (dq_write ? cw_valid && !cw_ready : rqb_full));
    // ---- schedule: SRAM requests in read cycles, CMD read only for a built entry or a validated page-list slot ------
    a_orr_rd: assert property (@(posedge clk) disable iff (!rst_n) orr_v |-> ph_rd && q_v_q && q_kd_q == KSQ);
    a_cr: assert property (@(posedge clk) disable iff (!rst_n) cr_v |-> ph_rd && (mv && a_blt_q || pl_s2_q));
    // section 8 X rule: the page-list CMD read only for a slot in use at the requester's drive
    a_cr_list: assert property (@(posedge clk) disable iff (!rst_n)
        cr_v && pl_s2_q |-> s2_inuse && s2_st[STB +: DW] == q_drv_q);
    a_pl_s2: assert property (@(posedge clk) disable iff (!rst_n)
        pl_s2_q |-> ph_rd && plr_inf_q && !a_v_q && !b_v_q && !mv);
    a_plr_hold: assert property (@(posedge clk) disable iff (!rst_n)
        !ph_rd && plr_req |=> plr_req && plr_slot == $past(plr_slot));
    a_plr_one: assert property (@(posedge clk) disable iff (!rst_n) !(plr_req && plr_inf_q));
    a_plr_gnt: assert property (@(posedge clk) disable iff (!rst_n) plr_gnt |-> plr_req);
    // ---- dp holds under back-pressure (valid/ready) ----------------------------------------------------------------
    a_dp_hold: assert property (@(posedge clk) disable iff (!rst_n)
        dp_valid && !dp_ready |=> dp_valid && $stable(dp_data) && $stable(dp_tag) && $stable(dp_last) && $stable(dp_err));
    // ---- request buffer and the pending bad count ------------------------------------------------------------------
    a_rqb: assert property (@(posedge clk) disable iff (!rst_n) !(rqb_push && rqb_full) && !(rqb_pop && rqb_empty));
    a_bp: assert property (@(posedge clk) disable iff (!rst_n) bp_q <= BPMAX);
    a_known: assert property (@(posedge clk) disable iff (!rst_n)
        !$isunknown({dq_ready, dp_valid, cw_valid, ru_v, orr_v, cr_v, plr_req}));
    a_known_pl: assert property (@(posedge clk) disable iff (!rst_n)
        (!dp_valid || !$isunknown({dp_data, dp_tag, dp_last, dp_err})) && (!ru_v || !$isunknown({ru_q, ru_val})) &&
        (!cw_valid || !$isunknown(cw_q)));

    // one cover point per request kind (C4.5) and the rare paths
    for (genvar k = 0; k < NK; k++) begin : g_ck
        iau2_cov_pt #(.SITE("c_kind"), .IDX(k)) c_kind (.clk(clk), .rst_n(rst_n), .ev(q_v_q && q_kd_q == k));   // one point per kind
    end
    c_plr_wait: cover property (@(posedge clk) disable iff (!rst_n) plr_req && !ph_rd && $past(plr_req, 2));
    c_orr_wait: cover property (@(posedge clk) disable iff (!rst_n) orr_v && !orr_gnt);
    c_dp_stall: cover property (@(posedge clk) disable iff (!rst_n) dp_valid && !dp_ready);
    c_rqb_full: cover property (@(posedge clk) disable iff (!rst_n) rqb_full);
    c_bp2: cover property (@(posedge clk) disable iff (!rst_n) bp_q >= 2);
    c_list_err: cover property (@(posedge clk) disable iff (!rst_n) pl_s2_q && !cr_v);
endmodule

bind iau2_responder iau2_responder_sva #(.NQ(NQ), .QPD(QPD), .POS(POS), .NDRIVE(NDRIVE), .SW(SW), .DW(DW), .QW(QW),
    .C(C), .XW(XW), .DQL(DQL), .DQS(DQS), .DQT(DQT), .CQW(CQW), .BPMAX(RQB_N + 2), .NK(K_ERR + 1), .KSQ(K_SQ),
    .STB(IAU2_ST_BITS))
    u_responder_sva (.*, .s2_st(s2_st[IAU2_ST_BITS+DW-1:0]), .rqb_push(u_rqb.push), .rqb_pop(u_rqb.pop),
                     .rqb_full(u_rqb.full), .rqb_empty(u_rqb.empty));

/* verilator coverage_on */
`default_nettype wire
