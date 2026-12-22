// Bound assertions and cover points of iau2_store (plan Task 7; design.md B-056, B-057, B-059..B-064). Shadow
// written bits per slot and per ORDER position check B-064 (as amended by A-15 for RET and ST). Every client's frees
// (T14 review): a noticed slot only by its CTL decision or after it (pend 0), a quarantined one by FIN or CTL only
// (B-135, B-136).
`default_nettype none
/* verilator coverage_off */   // bind-module wires and shadows are not RTL code coverage; its cover points still count

module iau2_store_sva #(
    parameter integer SLOTS = 16384,
    parameter integer NQ    = 64,
    parameter integer POS   = 512,
    parameter integer SW    = 14,
    parameter integer QW    = 6,
    parameter integer PW    = 9,
    parameter integer STX,           // state word: STX fields above the state byte and drive (the block's localparams)
    parameter integer STW,
    parameter integer RR_LAST        // arb_sup's last group round robin code (the block's RR_CTL)
) (
    input wire              clk,
    input wire              rst_n,
    input wire              ph_q,
    input wire              wcyc,
    input wire              cmd_en,
    input wire              ret_en,
    input wire              st_en,
    input wire              ord_en,
    input wire [SW-1:0]     cmd_addr,
    input wire [SW-1:0]     ret_addr,
    input wire [SW-1:0]     st_addr,
    input wire [QW+PW-1:0]  ord_addr,
    input wire              al_v,
    input wire              al_ready,
    input wire              al_fire,
    input wire              al_lost,
    input wire [SW-1:0]     al_slot,
    input wire              blank,
    input wire              blank_q,
    input wire              s3_wr_q,
    input wire              s3_free_q,
    input wire [SW-1:0]     s3_slot_q,
    input wire [4:0]        sup_req,
    input wire [5*SW-1:0]   sup_slot,
    input wire [4:0]        arb_gnt,
    input wire [4:0]        sup_gnt,
    input wire              gv_q,
    input wire [SW-1:0]     gslot_q,
    input wire              swp_due,
    input wire              s1_v_q,
    input wire              fwd_st,
    input wire              fwd_fr,
    input wire              s2_v,
    input wire              s2_inuse,
    input wire [2:0]        s2_cl,
    input wire [SW-1:0]     s2_slot,
    input wire [STW-1:0]    s2_st,
    input wire [4:0]        s2_wr,
    input wire [4:0]        s2_free,
    input wire              free_v,
    input wire              ow_v,
    input wire [QW+PW-1:0]  ow_addr,
    input wire              cr_v,
    input wire [SW-1:0]     cr_slot,
    input wire              orr_v,
    input wire              ori_v,
    input wire              orc_v,
    input wire [QW+PW-1:0]  orr_addr,
    input wire [QW+PW-1:0]  ori_addr,
    input wire [QW+PW-1:0]  orc_addr,
    input wire              orr_gnt,
    input wire              ori_gnt,
    input wire              orc_gnt,
    input wire [SLOTS-1:0]  inuse_q,
    input int               rr_q            // int: no RTL state width can be truncated here
);
    `include "iau2_defs.vh"
    localparam int FIN = int'(IAU2_CL_FIN), SWP = int'(IAU2_CL_SWP);   // design.md 1.2 client codes
    localparam int SWEEP_K = iau2_sweep_k(SLOTS);   // ctl's reserved sweep share (layout rule, design.md 0)

    // B-064 shadows: CMD, RET and ST are written together by allocation; ORDER by intake (SRAM is not reset)
    bit [SLOTS-1:0]  wr_slot;
    bit [NQ*POS-1:0] wr_ord;
    initial begin wr_slot = SLOTS'(0); wr_ord = (NQ*POS)'(0); end   // casts: Verilator warns WIDTHCONCAT on '0 above 8k bits
    always @(posedge clk) begin
        if (al_fire) wr_slot[al_slot] <= 1'b1;
        if (wcyc && ow_v) wr_ord[ow_addr] <= 1'b1;
    end

    // arb_sup waits per client in arbitration (write) cycles while requesting, blanks included: wc without reserved
    // SWP grants, wa with them (design.md 5.3); ORDER waits in read cycles
    int wc [5], wa [5];
    int lost_w, or_w, oi_w, oc_w;
    wire res = arb_gnt[SWP] && swp_due;
    always @(posedge clk)
        if (!rst_n) begin
            for (int c = 0; c < 5; c++) begin wc[c] <= 0; wa[c] <= 0; end
            lost_w <= 0; or_w <= 0; oi_w <= 0; oc_w <= 0;
        end else begin
            if (wcyc)
                for (int c = 0; c < 5; c++) begin
                    wc[c] <= (!sup_req[c] || arb_gnt[c]) ? 0 : (res && c != SWP) ? wc[c] : wc[c] + 1;
                    wa[c] <= (!sup_req[c] || arb_gnt[c]) ? 0 : wa[c] + 1;
                end
            if (al_fire || !al_v) lost_w <= 0;
            else if (al_lost) lost_w <= lost_w + 1;
            if (ph_q && orr_v) or_w <= orr_gnt ? 0 : or_w + 1;
            if (ph_q && ori_v) oi_w <= ori_gnt ? 0 : oi_w + 1;
            if (ph_q && orc_v) oc_w <= orc_gnt ? 0 : oc_w + 1;
        end

    // B-057: global phase; every SRAM written only in write cycles and read only in read cycles (we = wcyc)
    a_phase: assert property (@(posedge clk) disable iff (!rst_n) $past(rst_n) |-> ph_q == !$past(ph_q));
    a_wcyc: assert property (@(posedge clk) disable iff (!rst_n) wcyc == !ph_q);
    // T19 (C4.5): the group round robin pointer holds only its codes RR_INT..RR_CTL
    a_rr_legal: assert property (@(posedge clk) disable iff (!rst_n) rr_q <= RR_LAST);
    // B-057 per memory: each enable only for its owner's access in its phase, and every owner access reaches it
    a_cmd_w: assert property (@(posedge clk) disable iff (!rst_n) cmd_en && wcyc |-> al_fire && cmd_addr == al_slot);
    a_cmd_r: assert property (@(posedge clk) disable iff (!rst_n) cmd_en && ph_q |-> cr_v && cmd_addr == cr_slot);
    a_ret_w: assert property (@(posedge clk) disable iff (!rst_n) ret_en && wcyc |-> al_fire && ret_addr == al_slot);
    a_ret_r: assert property (@(posedge clk) disable iff (!rst_n) ret_en && ph_q |-> gv_q && ret_addr == gslot_q);
    a_st_w: assert property (@(posedge clk) disable iff (!rst_n)
        st_en && wcyc |-> s3_wr_q ? !al_fire && st_addr == s3_slot_q : al_fire && st_addr == al_slot);
    a_st_r: assert property (@(posedge clk) disable iff (!rst_n) st_en && ph_q |-> gv_q && st_addr == gslot_q);
    a_ord_w: assert property (@(posedge clk) disable iff (!rst_n) ord_en && wcyc |-> ow_v && ord_addr == ow_addr);
    a_ord_r: assert property (@(posedge clk) disable iff (!rst_n) ord_en && ph_q |->
        orr_gnt && ord_addr == orr_addr || ori_gnt && ord_addr == ori_addr || orc_gnt && ord_addr == orc_addr);
    a_own: assert property (@(posedge clk) disable iff (!rst_n)
        (!al_fire || cmd_en && ret_en && st_en) && (!gv_q || ret_en && st_en) && (!s3_wr_q || st_en) &&
        (!(cr_v && ph_q) || cmd_en) && (!(ow_v && wcyc) || ord_en));
    // B-064: no SRAM word read before it was written (CMD, ORDER); RET and ST are read in every S0 and their data
    // are used only for a slot in use, which allocation wrote (A-15)
    a_cmd_rd: assert property (@(posedge clk) disable iff (!rst_n) cmd_en && ph_q |-> wr_slot[cmd_addr]);
    a_ord_rd: assert property (@(posedge clk) disable iff (!rst_n) ord_en && ph_q |-> wr_ord[ord_addr]);
    a_rs_use: assert property (@(posedge clk) disable iff (!rst_n) s2_v && s2_inuse |-> wr_slot[s2_slot]);
    // B-059: never set and clear the same slot in one cycle; B-056: set only a slot not in use, clear only one in use
    a_set_clr: assert property (@(posedge clk) disable iff (!rst_n) !(al_fire && s3_free_q && al_slot == s3_slot_q));
    a_set_free: assert property (@(posedge clk) disable iff (!rst_n) al_fire |-> !inuse_q[al_slot]);
    a_clr_used: assert property (@(posedge clk) disable iff (!rst_n) s3_free_q |-> inuse_q[s3_slot_q]);
    // B-060: grant registered from the arbitration write cycle (S0 in the read cycle), S2 two cycles after S0 in a
    // read cycle, S3 (free) the cycle after S2
    a_s0: assert property (@(posedge clk) disable iff (!rst_n)
        $past(rst_n) |-> sup_gnt == $past(arb_gnt) && gv_q == |sup_gnt && (!gv_q || ph_q));
    a_s2: assert property (@(posedge clk) disable iff (!rst_n) $past(rst_n, 2) |-> s2_v == $past(|sup_gnt, 2));
    a_s2_rd: assert property (@(posedge clk) disable iff (!rst_n) s2_v |-> ph_q);
    a_s3: assert property (@(posedge clk) disable iff (!rst_n) free_v || s3_wr_q |-> $past(s2_v && s2_inuse) && wcyc);
    // B-061: one grant per write cycle to a requester, none in read cycles or blanks, reserved SWP, work conserving;
    // FIN waits at most 4, INT, PLR, CTL at most 9 for SWEEP_K >= 6, else 5 + ceil(n/3) (n = waits with reserved)
    a_gnt1: assert property (@(posedge clk) disable iff (!rst_n) $onehot0(arb_gnt) && (arb_gnt & ~sup_req) == 5'd0);
    a_gnt_w: assert property (@(posedge clk) disable iff (!rst_n) |arb_gnt |-> wcyc && !blank);
    a_res: assert property (@(posedge clk) disable iff (!rst_n) wcyc && !blank && swp_due && sup_req[SWP] |-> arb_gnt[SWP]);
    a_work: assert property (@(posedge clk) disable iff (!rst_n) wcyc && !blank && |sup_req |-> |arb_gnt);
    a_fin_w: assert property (@(posedge clk) disable iff (!rst_n) wc[FIN] <= 4);
    for (genvar c = 1; c < 5; c++) begin : g_rare
        if (c != SWP) begin : g_w
            a_rare_w: assert property (@(posedge clk) disable iff (!rst_n)
                wc[c] <= ((SWEEP_K >= 6) ? 9 : 5 + (wa[c] + 2) / 3));
        end
    end
    // B-062: arb_st_w, the blank in the write cycle of an allocation loss (never two blanks in a row), allocation
    // waits <= 2 write cycles
    a_ready: assert property (@(posedge clk) disable iff (!rst_n) al_ready == (wcyc && !s3_wr_q));
    a_blank: assert property (@(posedge clk) disable iff (!rst_n) blank == (al_lost && !blank_q));
    a_blank_q: assert property (@(posedge clk) disable iff (!rst_n)
        $past(rst_n) |-> blank_q == ($past(wcyc) ? $past(blank) : $past(blank_q)));
    a_lost_w: assert property (@(posedge clk) disable iff (!rst_n) lost_w <= 2);
    // B-063: arb_ord_r one grant to a requester in read cycles, work conserving, waits responder 1, intake and ctl 4
    a_ogrant: assert property (@(posedge clk) disable iff (!rst_n)
        $onehot0({orr_gnt, ori_gnt, orc_gnt}) && (!orr_gnt || orr_v) && (!ori_gnt || ori_v) && (!orc_gnt || orc_v));
    a_ogrant_rd: assert property (@(posedge clk) disable iff (!rst_n) orr_gnt || ori_gnt || orc_gnt |-> ph_q);
    a_owork: assert property (@(posedge clk) disable iff (!rst_n) ph_q && (orr_v || ori_v || orc_v) |-> orr_gnt || ori_gnt || orc_gnt);
    a_owait: assert property (@(posedge clk) disable iff (!rst_n) or_w <= 1 && oi_w <= 4 && oc_w <= 4);
    // input contracts: a SUP request seen in a write cycle is held through the next read cycle (its grant shows
    // there); ORDER writes in write cycles, CMD reads in read cycles; only the named client answers, and only for a
    // slot in use
    for (genvar c = 0; c < 5; c++) begin : g_hold
        a_req_hold: assert property (@(posedge clk) disable iff (!rst_n)
            wcyc && sup_req[c] |=> sup_req[c] && sup_slot[c*SW +: SW] == $past(sup_slot[c*SW +: SW]));
    end
    a_ow_ph: assert property (@(posedge clk) disable iff (!rst_n) ow_v |-> wcyc);
    a_cr_ph: assert property (@(posedge clk) disable iff (!rst_n) cr_v |-> ph_q);
    a_ans_idle: assert property (@(posedge clk) disable iff (!rst_n) !s2_v |-> s2_wr == 5'd0 && s2_free == 5'd0);
    a_ans_own: assert property (@(posedge clk) disable iff (!rst_n) s2_v |-> ((s2_wr | s2_free) & ~(5'd1 << s2_cl)) == 5'd0);
    a_ans_iu: assert property (@(posedge clk) disable iff (!rst_n) s2_v && !s2_inuse |-> s2_wr == 5'd0 && s2_free == 5'd0);
    // B-135: a noticed slot is freed only by its decision (CTL) or after it was decided (pend 0); B-136: a
    // quarantined slot (CB, no NOTICE) only by its late completion (FIN) or a ctl walk / ABORT exec (CTL)
    wire fr_any = s2_v && s2_inuse && s2_free[s2_cl];
    a_ntc_free: assert property (@(posedge clk) disable iff (!rst_n) fr_any && s2_st[IAU2_ST_NOTICE_LSB] |->
        s2_cl == IAU2_CL_CTL || !s2_st[STX + IAU2_STX_PEND_LSB]);
    a_q_free:   assert property (@(posedge clk) disable iff (!rst_n) fr_any && s2_st[IAU2_ST_CB_LSB] &&
        !s2_st[IAU2_ST_NOTICE_LSB] |-> s2_cl == IAU2_CL_FIN || s2_cl == IAU2_CL_CTL);
    // X on control outputs and enables
    a_known: assert property (@(posedge clk) disable iff (!rst_n)
        !$isunknown({ph_q, al_ready, sup_gnt, orr_gnt, ori_gnt, orc_gnt, s2_v, free_v, s3_wr_q, cmd_en, ret_en, st_en, ord_en}));
    a_known_s2: assert property (@(posedge clk) disable iff (!rst_n) s2_v |-> !$isunknown({s2_cl, s2_inuse}));

    c_blank: cover property (@(posedge clk) disable iff (!rst_n) wcyc && blank && |sup_req);
    c_res: cover property (@(posedge clk) disable iff (!rst_n) res && sup_req[FIN]);
    c_lost2: cover property (@(posedge clk) disable iff (!rst_n) al_lost && $past(al_lost, 2));
    c_fwd_st: cover property (@(posedge clk) disable iff (!rst_n) s1_v_q && fwd_st);
    c_fwd_fr: cover property (@(posedge clk) disable iff (!rst_n) s1_v_q && fwd_fr);
    c_contend: cover property (@(posedge clk) disable iff (!rst_n) wcyc && sup_req[FIN] && |sup_req[2:1] && sup_req[4]);
    wire w_ocontend = ph_q && orr_v && ori_v && orc_v;  // also read by the tile tb (ocontend's window, tile_tb.vlt)
    c_ocontend: cover property (@(posedge clk) disable iff (!rst_n) w_ocontend);
    c_alloc_free: cover property (@(posedge clk) disable iff (!rst_n) al_fire && s3_free_q);
endmodule

bind iau2_store iau2_store_sva #(.SLOTS(SLOTS), .NQ(NQ), .POS(POS), .SW(SW), .QW(QW), .PW(PW), .STX(STX), .STW(STW),
    .RR_LAST(int'(RR_CTL))) u_store_sva (.*, .rr_q(int'(rr_q)));

/* verilator coverage_on */
`default_nettype wire
