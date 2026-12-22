// Bound assertions and cover points of iau2_intake (plan Task 10; design.md B-022..B-050, B-156). Every taken
// descriptor leaves I with exactly one outcome (empty, stale, admitted, rejected, control entry; B-022, B-034);
// a slot is taken only by an admitted descriptor (B-030); the ORDER write of an append happens at the edge where
// appended moves, in a write cycle (B-031, B-035), compaction writes and appended := new tail only under abort_hold
// (B-040); det_taken is raised in the cycle a DETACH is taken and no descriptor of that core is taken afterwards
// until it registers again (core_act rises; B-043, T9 carry); INT keeps one op in flight (B-156) and holds its
// request through its grant (A-15); channels hold under back-pressure; the two FIFOs are never pushed full or popped
// empty; a requeue RESET never meets an append to its drive.
`default_nettype none
/* verilator coverage_off */   // bind-module wires and shadows are not RTL code coverage; its cover points still count
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */

module iau2_intake_sva #(
    // every width and code comes from the bind (the intake's layout-derived localparams), none has a default
    parameter integer CORES,
    parameter integer NDRIVE,
    parameter integer QPD,
    parameter integer CW,
    parameter integer DW,
    parameter integer QW,
    parameter integer PW,
    parameter integer SW,
    parameter integer CEW,
    parameter integer DB,        // descriptor bits
    parameter integer RB,        // rejection record bits (record + exception)
    parameter integer LW,        // line address bits
    parameter integer C,         // queue counter bits (announced, appended)
    parameter integer OPL,       // descriptor op field LSB and width
    parameter integer OPW,
    parameter integer NJS,       // number of job states
    parameter [OPW-1:0] OP_DETACH
) (
    input wire              clk,
    input wire              rst_n,
    input wire              ph_rd,
    input wire              ds_valid,
    input wire [CW-1:0]     ds_core,
    input wire [DB-1:0]       ds_desc,
    input wire              ds_ready,
    input wire              ds_defer,
    input wire              ctl_open,
    input wire [CORES-1:0]  core_act,
    input wire              det_taken_v,
    input wire [CW-1:0]     det_taken_core,
    input wire              take,
    input wire              vac,
    input wire              v_emp,
    input wire              v_st0,
    input wire              v_adm,
    input wire              chk_go,
    input wire              v_rej,
    input wire              v_ce,
    input wire              v_st2,
    input wire              i_v_q,
    input int               js_q,         // int: no RTL state width can be truncated here
    input wire              a_v_q,
    input wire [DW-1:0]     a_d_q,
    input wire              al_ready,
    input wire              take_v,
    input wire              app_v,
    input wire [QW-1:0]     app_q,
    input wire              ow_v,
    input wire [QW+PW-1:0]  ow_addr,
    input wire [SW-1:0]     ow_slot,
    input wire [SW-1:0]     al_slot,
    input wire              ow_v_q,
    input wire              cmpset_v,
    input wire [QW-1:0]     cmpset_q,
    input wire [C-1:0]        cmpset_val,
    input wire [QPD*C-1:0]   cmp_ann,
    input wire [NDRIVE-1:0] abort_hold,
    input wire              rst2_v,
    input wire [DW-1:0]     rst2_d,
    input wire              int_req,
    input wire [SW-1:0]     int_slot,
    input wire              int_gnt,
    input wire              s2_int,
    input wire              infl_q,
    input wire              ori_v,
    input wire [QW+PW-1:0]  ori_addr,
    input wire              ori_gnt,
    input wire              ptr_valid,
    input wire              ptr_ready,
    input wire [LW-1:0]      ptr_line,
    input wire              ptr_idx,
    input wire              rj_valid,
    input wire              rj_ready,
    input wire [CW-1:0]     rj_core,
    input wire [RB-1:0]       rj_rec,
    input wire              ce_valid,
    input wire              ce_ready,
    input wire [CEW-1:0]    ce_data,
    input wire              cn_valid,
    input wire              cn_ready,
    input wire [SW-1:0]     cn_slot,
    input wire              rq_valid,
    input wire              rq_ready,
    input wire              rq_push,     // u_rq's push port
    input wire              rq_full,      // u_rq's full flag
    input wire              rq_pop,
    input wire              rq_empty,
    input wire              cap_q,
    input wire              pf_full,
    input wire              cm_pop,
    input wire              pf_empty,
    input wire              cm_s2,
    input wire              cm_rt,
    input wire              rq_app,
    input wire              rq_drop,
    input wire              inj_now,
    input wire              pt2
);
    localparam int QL = (QPD > 1) ? $clog2(QPD) : 0;
    wire [OPW-1:0] ds_op = ds_desc[OPL +: OPW];

    // T19 (V5.11, C4.5): the job state is one of the NJS state codes (J_NEW .. J_CE)
    a_js_legal: assert property (@(posedge clk) disable iff (!rst_n) js_q < NJS);
    // B-022, B-034: one outcome per descriptor, taken only into an empty I
    a_outcome: assert property (@(posedge clk) disable iff (!rst_n)
        vac |-> i_v_q && $onehot({v_emp, v_st0, v_adm, v_rej, v_ce, v_st2}));
    a_take_empty: assert property (@(posedge clk) disable iff (!rst_n) take |-> !i_v_q);
    a_ready_defer: assert property (@(posedge clk) disable iff (!rst_n)
        !(ds_ready && ds_defer) && (!ds_defer || ds_valid));
    // B-030: only an admitted descriptor loads A; a take is A's allocation
    a_adm_only: assert property (@(posedge clk) disable iff (!rst_n) $rose(a_v_q) |-> $past(v_adm));
    a_take_a: assert property (@(posedge clk) disable iff (!rst_n) take_v |-> a_v_q && al_ready);
    // section 6 budget: a rejection is on rj the cycle after its check
    a_rj_lat: assert property (@(posedge clk) disable iff (!rst_n) chk_go && !v_adm |=> rj_valid);
    // B-047: a rejected descriptor never allocates: A stays empty and no take (slot in-use set) follows its check
    a_rej_noslot: assert property (@(posedge clk) disable iff (!rst_n) chk_go && !v_adm |=> !a_v_q && !take_v);
    // B-031, B-035: the ORDER write of an append is at the edge of appended++, in a write cycle
    a_app_ow: assert property (@(posedge clk) disable iff (!rst_n)
        app_v |-> ow_v && !ph_rd && ow_addr[QW+PW-1:PW] == app_q);
    a_take_ow: assert property (@(posedge clk) disable iff (!rst_n) take_v |-> app_v && ow_slot == al_slot);
    a_ow_wcyc: assert property (@(posedge clk) disable iff (!rst_n) ow_v |-> !ph_rd);
    a_ow_one: assert property (@(posedge clk) disable iff (!rst_n) !(a_v_q && ow_v_q));
    // B-040: compaction writes and the new tail only under abort_hold of the queue's drive
    a_cmp_hold: assert property (@(posedge clk) disable iff (!rst_n)
        (!(ow_v && !app_v) || abort_hold[ow_addr[QW+PW-1:PW] >> QL]) && (!cmpset_v || abort_hold[cmpset_q >> QL]));
    // B-040: announced was read from the next cycle on of abort_hold's rise: compaction never drops an entry at or
    // below announced (the new tail is not below the live announced of its queue; the live value is stable under hold)
    a_cmp_ann: assert property (@(posedge clk) disable iff (!rst_n)
        cmpset_v |-> !(C'(cmpset_val - cmp_ann[(cmpset_q % QPD)*C +: C]) & (C'(1) << (C - 1))));
    a_ori_hold: assert property (@(posedge clk) disable iff (!rst_n)
        ori_v && !ori_gnt |=> ori_v && $stable(ori_addr));
    // requeue RESET of a drive never meets an append or a pending allocation to it
    a_rst2_app: assert property (@(posedge clk) disable iff (!rst_n)
        rst2_v |-> !(app_v && (app_q >> QL) == rst2_d) && !(a_v_q && a_d_q == rst2_d));
    // B-043: det_taken in the cycle the DETACH is taken; none of that core's descriptors taken until it registers again
    logic [CORES-1:0] blk_q, act_q;
    always @(posedge clk)
        if (!rst_n) begin
            blk_q <= '0;
            act_q <= '0;
        end else begin
            act_q <= core_act;
            for (int c = 0; c < CORES; c++)
                if (det_taken_v && det_taken_core == c) blk_q[c] <= 1'b1;
                else if (core_act[c] && !act_q[c]) blk_q[c] <= 1'b0;
        end
    a_det_take: assert property (@(posedge clk) disable iff (!rst_n)
        take && ds_op == OP_DETACH |-> det_taken_v && det_taken_core == ds_core);
    a_det_block: assert property (@(posedge clk) disable iff (!rst_n) take |-> !blk_q[ds_core]);
    a_det_src: assert property (@(posedge clk) disable iff (!rst_n)
        det_taken_v |-> inj_now || (take && ds_op == OP_DETACH));
    // B-156 (one INT op in flight, so no younger op exists), A-15 request held through its grant
    a_int_one: assert property (@(posedge clk) disable iff (!rst_n) (!int_req || !infl_q) && (!s2_int || infl_q));
    a_int_hold: assert property (@(posedge clk) disable iff (!rst_n)
        int_req && !int_gnt |=> int_req && $stable(int_slot));
    // channels hold under back-pressure
    a_rj_hold: assert property (@(posedge clk) disable iff (!rst_n)
        rj_valid && !rj_ready |=> rj_valid && $stable({rj_core, rj_rec}));
    a_ce_hold: assert property (@(posedge clk) disable iff (!rst_n)
        ce_valid && !ce_ready |=> ce_valid && $stable(ce_data));
    a_cn_hold: assert property (@(posedge clk) disable iff (!rst_n)
        cn_valid && !cn_ready |=> cn_valid && $stable(cn_slot));
    a_ptr_hold: assert property (@(posedge clk) disable iff (!rst_n)
        ptr_valid && !ptr_ready |=> ptr_valid && $stable({ptr_line, ptr_idx}));
    // FIFOs (the push is the one at u_rq's port, not the offer): never pushed while full, never popped while empty
    a_rq_fifo: assert property (@(posedge clk) disable iff (!rst_n)
        !(rq_push && rq_full) && !(rq_pop && rq_empty));
    a_pf_fifo: assert property (@(posedge clk) disable iff (!rst_n) !(cap_q && pf_full) && !(cm_pop && pf_empty));
    a_known: assert property (@(posedge clk) disable iff (!rst_n)
        !$isunknown({ds_ready, ds_defer, ctl_open, det_taken_v, rj_valid, ce_valid, cn_valid, ptr_valid, int_req,
                     ori_v, a_v_q, ow_v, app_v, take_v, cmpset_v, rst2_v, rq_ready, abort_hold}));
    a_known_pl: assert property (@(posedge clk) disable iff (!rst_n)
        (!rj_valid || !$isunknown({rj_core, rj_rec})) && (!ce_valid || !$isunknown(ce_data)) &&
        (!ow_v || !$isunknown({ow_addr, ow_slot})) && (!int_req || !$isunknown(int_slot)) &&
        (!det_taken_v || !$isunknown(det_taken_core)));

    // the rare paths (job states and the injected drop: iau2_cover.sv c_fsm_in_*, c_op_drop)
    c_defer: cover property (@(posedge clk) disable iff (!rst_n) ds_defer);
    c_open: cover property (@(posedge clk) disable iff (!rst_n) $rose(ctl_open));
    c_peek_again: cover property (@(posedge clk) disable iff (!rst_n) cm_s2 && cm_rt);
    c_rq_app: cover property (@(posedge clk) disable iff (!rst_n) rq_app);
    c_rq_drop: cover property (@(posedge clk) disable iff (!rst_n) rq_drop);
    c_pt2: cover property (@(posedge clk) disable iff (!rst_n) ptr_valid && ptr_ready && ptr_idx && pt2);
    c_alloc_wait: cover property (@(posedge clk) disable iff (!rst_n) a_v_q && !ph_rd && !al_ready);
endmodule

bind iau2_intake iau2_intake_sva #(.CORES(CORES), .NDRIVE(NDRIVE), .QPD(QPD), .CW(CW), .DW(DW), .QW(QW), .PW(PW),
    .SW(SW), .CEW(CEW), .DB(DB), .RB(RB), .LW(LW), .C(C), .OPL(IAU2_DESC_OP_LSB), .OPW(IAU2_DESC_OP_W),
    .NJS(J_CE + 1), .OP_DETACH(IAU2_OP_DETACH)) u_intake_sva (.*, .js_q(js_q), .rq_push(u_rq.push), .rq_full(u_rq.full), .rq_empty(u_rq.empty));

/* verilator coverage_on */
`default_nettype wire
