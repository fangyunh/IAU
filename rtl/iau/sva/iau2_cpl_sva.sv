// Bound assertions and cover points of iau2_cpl (plan Task 12; design.md B-094..B-103, 5.2, A-15).
// An independent shadow of the input buffer (queue, cid and sqhd per accepted CQ write, in arrival order) checks
// that processed entries (cu_v) come in arrival order with their own queue and sqhd, that a cid >= SLOTS entry is a
// stray without a SUP op, that the S2 op is the oldest entry's slot, and cpl_busy. B-102: a slot is freed only after
// its record was taken by recw, or silently (detached core, quarantine released); never a record or an answer for a
// slot not in use. B-103: the only exception kind sent is ERROR (never LATE). B-100, B-101: cu_v at most every other
// cycle, in S2 read cycles; a refused record writes nothing, and the op behind it is squashed in its S2. The FIN
// request is held from a write cycle through the read cycle after (A-15). The buffer is never pushed full.
`default_nettype none
/* verilator coverage_off */   // bind-module wires and shadows are not RTL code coverage; its cover points still count
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */

module iau2_cpl_sva #(
    // every width comes from the bind (the block's layout-derived localparams), none has a default
    parameter integer NQ,
    parameter integer SLOTS,
    parameter integer CORES,
    parameter integer SW,
    parameter integer CW,
    parameter integer QW,
    parameter integer PW,
    parameter integer STW,
    parameter integer RETW,
    parameter integer RW,
    parameter integer CQW,
    parameter integer N,
    parameter integer AW
) (
    input wire              clk,
    input wire              rst_n,
    input wire              ph_rd,
    input wire              cw_valid,
    input wire [QW-1:0]     cw_q,
    input wire [CQW-1:0]    cw_cqe,
    input wire              cw_ready,
    input wire              cu_v,
    input wire [QW-1:0]     cu_q,
    input wire              cu_ok,
    input wire [PW-1:0]     cu_sqhd,
    input wire              cu_stray,
    input wire [NQ-1:0]     cpl_busy,
    input wire              fin_req,
    input wire [SW-1:0]     fin_slot,
    input wire              fin_gnt,
    input wire [SW-1:0]     s2_slot,
    input wire              s2_inuse,
    input wire [RETW-1:0]   s2_ret,
    input wire [STW-1:0]    s2_st,
    input wire              fin_s2_wr,
    input wire              fin_s2_free,
    input wire [CORES-1:0]  det,
    input wire              fn_valid,
    input wire              fn_two,
    input wire [2*RW-1:0]   fn_rec,
    input wire              fn_ready,
    input wire              inc_dropped,
    input wire              inc_late,
    input wire [AW:0]       wr_q,
    input wire [AW:0]       iss_q,
    input wire [AW:0]       ret_q,
    input wire              pg_q,
    input wire              f1_v_q,
    input wire              f2_v_q,
    input wire              f2_r_q,
    input wire              f2_k_q,
    // decision terms (cover points only)
    input wire              d_out,
    input wire              d_lrec,
    input wire              d_err,
    input wire              d_ok,
    input wire              dt,
    input wire              valid
);
    `include "iau2_defs.vh"
    localparam integer CIW = IAU2_CQE_CID_W;

    // ---- shadow of the accepted entries (arrival order) -----------------------------------------------------------
    logic [QW-1:0]  sh_q   [N];
    logic [CIW-1:0] sh_cid [N];
    logic [PW-1:0]  sh_hd  [N];
    int             sh_wr, sh_rd;              // free-running counts of accepted and processed entries
    wire            push = cw_valid && cw_ready;
    always @(posedge clk)
        if (!rst_n) begin
            sh_wr <= 0;
            sh_rd <= 0;
        end else begin
            if (push) begin
                sh_q[sh_wr % N]   <= cw_q;
                sh_cid[sh_wr % N] <= cw_cqe[IAU2_CQE_CID_LSB +: CIW];
                sh_hd[sh_wr % N]  <= cw_cqe[IAU2_CQE_SQHD_LSB +: PW];
                sh_wr <= sh_wr + 1;
            end
            if (cu_v) sh_rd <= sh_rd + 1;
        end
    wire [QW-1:0]  o_q   = sh_q[sh_rd % N];
    wire [CIW-1:0] o_cid = sh_cid[sh_rd % N];
    logic [NQ-1:0] busy_x;
    always_comb begin
        busy_x = '0;
        for (int k = sh_rd; k < sh_wr; k++) busy_x[sh_q[k % N]] = 1'b1;
    end

    // B-094, B-095: arrival order, the entry's own queue and sqhd; a cid >= SLOTS is a stray; not ok -> stray
    a_order: assert property (@(posedge clk) disable iff (!rst_n)
        cu_v |-> sh_rd < sh_wr && cu_q == o_q && cu_sqhd == sh_hd[sh_rd % N]);
    a_nos: assert property (@(posedge clk) disable iff (!rst_n) cu_v && o_cid >= SLOTS |-> !cu_ok && cu_stray);
    a_ok: assert property (@(posedge clk) disable iff (!rst_n) cu_v && !cu_ok |-> cu_stray);
    a_s2_slot: assert property (@(posedge clk) disable iff (!rst_n)
        f2_r_q && !f2_k_q |-> sh_rd < sh_wr && o_cid < SLOTS && s2_slot == o_cid[SW-1:0]);
    a_busy: assert property (@(posedge clk) disable iff (!rst_n) cpl_busy == busy_x);
    a_cu_busy: assert property (@(posedge clk) disable iff (!rst_n) cu_v |-> cpl_busy[cu_q]);
    // the buffer: never pushed full, never more processed than accepted; iss between ret and wr
    a_push: assert property (@(posedge clk) disable iff (!rst_n) push |-> sh_wr - sh_rd < N);
    a_ptr: assert property (@(posedge clk) disable iff (!rst_n)
        (AW+1)'(wr_q - ret_q) == (AW+1)'(sh_wr - sh_rd) && (AW+1)'(iss_q - ret_q) <= (AW+1)'(wr_q - ret_q));

    // B-100, B-101: cu_v at most every other cycle, only in S2 read cycles; a refused record writes nothing, the op
    // behind it is squashed in its S2 (two cycles later nothing is processed), and no counter pulse follows
    a_cu_rate: assert property (@(posedge clk) disable iff (!rst_n) cu_v |=> !cu_v);
    a_cu_rd: assert property (@(posedge clk) disable iff (!rst_n) cu_v |-> ph_rd && f2_v_q && !f2_k_q);
    a_refuse: assert property (@(posedge clk) disable iff (!rst_n)
        fn_valid && !fn_ready |-> !cu_v && !fin_s2_wr && !fin_s2_free);
    a_refuse1: assert property (@(posedge clk) disable iff (!rst_n)
        $past(fn_valid && !fn_ready) |-> !inc_dropped && !inc_late);
    a_refuse2: assert property (@(posedge clk) disable iff (!rst_n)
        $past(fn_valid && !fn_ready, 2) |-> !cu_v && !fn_valid && !fin_s2_wr && !fin_s2_free);
    a_squash: assert property (@(posedge clk) disable iff (!rst_n)
        $past(fn_valid && !fn_ready && (fin_gnt || pg_q), 2) |-> f2_v_q && f2_k_q);
    a_drop_p: assert property (@(posedge clk) disable iff (!rst_n) inc_dropped |-> $past(cu_v && cu_stray));
    a_late_p: assert property (@(posedge clk) disable iff (!rst_n) inc_late |-> $past(cu_v && cu_ok && !cu_stray));

    // B-102: never a record or an answer for a slot not in use; a free only after recw took the record, or silently
    // for a detached core or a released quarantine (CB without NOTICE)
    wire [CW-1:0] s2_core = s2_ret[IAU2_RET_BITS +: CW];
    a_rec_iu: assert property (@(posedge clk) disable iff (!rst_n) fn_valid |-> s2_inuse && f2_r_q && !f2_k_q);
    a_ans_iu: assert property (@(posedge clk) disable iff (!rst_n) fin_s2_wr || fin_s2_free |-> s2_inuse && f2_r_q);
    a_ans_one: assert property (@(posedge clk) disable iff (!rst_n) !(fin_s2_wr && fin_s2_free));
    a_free: assert property (@(posedge clk) disable iff (!rst_n)
        fin_s2_free |-> (fn_valid && fn_ready && !fn_two) || det[s2_core] ||
                        (s2_st[IAU2_ST_CB_LSB] && !s2_st[IAU2_ST_NOTICE_LSB]));
    a_hold: assert property (@(posedge clk) disable iff (!rst_n) fn_valid && fn_two |-> !fin_s2_free);
    // B-103: the only exception kind is ERROR, never LATE
    a_kind: assert property (@(posedge clk) disable iff (!rst_n)
        fn_valid && fn_two |-> fn_rec[RW + IAU2_EXC_KIND_LSB +: IAU2_EXC_KIND_W] == IAU2_X_ERROR &&
                               fn_rec[IAU2_REC_FLAGS_LSB +: IAU2_REC_FLAGS_W] == (IAU2_RF_VALID | IAU2_RF_EXC));
    a_flags: assert property (@(posedge clk) disable iff (!rst_n)
        fn_valid && !fn_two |-> fn_rec[IAU2_REC_FLAGS_LSB +: IAU2_REC_FLAGS_W] == IAU2_RF_VALID);

    // A-15 client contract: a request seen in a write cycle is held through the next read cycle
    a_req_hold: assert property (@(posedge clk) disable iff (!rst_n)
        !ph_rd && fin_req |=> fin_req && fin_slot == $past(fin_slot));
    a_pg: assert property (@(posedge clk) disable iff (!rst_n) pg_q |-> ph_rd && !fin_gnt);
    a_known: assert property (@(posedge clk) disable iff (!rst_n)
        !$isunknown({cw_ready, cu_v, fin_req, fn_valid, fin_s2_wr, fin_s2_free, inc_dropped, inc_late, cpl_busy}));
    a_known_pl: assert property (@(posedge clk) disable iff (!rst_n)
        (!cu_v || !$isunknown({cu_q, cu_ok, cu_stray, cu_sqhd})) && (!fin_req || !$isunknown(fin_slot)) &&
        (!fn_valid || !$isunknown({fn_two, fn_rec})));

    // decision outcomes and the rare paths (stray, duplicate, foreign, drop, late: iau2_cover.sv c_cpl_*)
    c_out:   cover property (@(posedge clk) disable iff (!rst_n) cu_v && d_out);
    c_ldet:  cover property (@(posedge clk) disable iff (!rst_n) cu_v && d_lrec && dt);
    c_det:   cover property (@(posedge clk) disable iff (!rst_n) cu_v && valid && fin_s2_free && dt);
    c_err:   cover property (@(posedge clk) disable iff (!rst_n) cu_v && d_err);
    c_ok:    cover property (@(posedge clk) disable iff (!rst_n) cu_v && d_ok);
    c_fail:  cover property (@(posedge clk) disable iff (!rst_n) fn_valid && !fn_ready);
    c_kill:  cover property (@(posedge clk) disable iff (!rst_n) f2_v_q && f2_k_q);
    c_full:  cover property (@(posedge clk) disable iff (!rst_n) !cw_ready);
    c_wait:  cover property (@(posedge clk) disable iff (!rst_n) fin_req && !ph_rd && $past(fin_req, 2) && !$past(fin_gnt));
endmodule

bind iau2_cpl iau2_cpl_sva #(.NQ(NQ), .SLOTS(SLOTS), .CORES(CORES), .SW(SW), .CW(CW), .QW(QW), .PW(PW),
    .STW(STW), .RETW(RETW), .RW(RW), .CQW(CQW), .N(N), .AW(AW))
    u_cpl_sva (.*);

/* verilator coverage_on */
`default_nettype wire
