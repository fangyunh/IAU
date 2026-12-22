// Bound assertions and cover points of iau2_qtable (plan Task 8; design.md B-071..B-073, B-075, B-077, B-078, A-17).
// While a drive is up (1 or 2) its queue counters keep the D-035 bounds: the SSD never holds more than POS-1
// commands of a queue nor finds its CQ full (appended - sq_head, appended - cq_reported, appended - announced and
// announced - sq_head all within POS-1, 16-bit modular). A drive that is down (0) may sit between the completion-side
// reset and the requeue RESET, where the bounds do not hold yet. A-17: while up, announced - read_upto < POS (a stale
// read_upto write between the two resets would wrap it), for an SSD that reports only heads it fetched: once a queue's
// sq_head moves past its read_upto (B-069 takes any head up to announced) room lets announced run ahead of read_upto
// on that SSD's own queue, so the bound is off for that queue until its drive's next requeue RESET.
`default_nettype none
/* verilator coverage_off */   // bind-module wires and shadows are not RTL code coverage; its cover points still count

module iau2_qtable_sva #(
    parameter integer NQ     = 64,
    parameter integer QPD    = 2,
    parameter integer POS    = 512,
    parameter integer NDRIVE = 32,
    parameter integer QW     = 6,
    parameter integer PW     = 9,
    parameter integer DW     = 5,
    parameter integer C      = 16,     // queue counter bits (IAU2_QCW, from the bind)
    parameter integer UW     = 2,      // drive up field bits (IAU2_DATT_UP_W)
    parameter integer GW     = 2       // drive gate field bits (IAU2_DATT_GATE_W)
) (
    input wire                clk,
    input wire                rst_n,
    input wire [NQ*C-1:0]     app_all,
    input wire [NQ*C-1:0]     ann_all,
    input wire [NQ*C-1:0]     upto_all,
    input wire [NQ*C-1:0]     sqh_all,
    input wire [NQ*C-1:0]     rep_all,
    input wire [NQ*PW-1:0]    room_all,
    input wire [NDRIVE*UW-1:0] drv_up,
    input wire [NDRIVE*GW-1:0] drv_gate,
    input wire [NDRIVE-1:0]   drv_att,
    input wire [NQ-1:0]       q_state,
    input wire [NQ-1:0]       sq_pend,
    input wire [NQ-1:0]       cq_pend,
    input wire [NDRIVE-1:0]   abort_hold,
    input wire                app_v,
    input wire [QW-1:0]       app_q,
    input wire                ann_v,
    input wire [QW-1:0]       ann_q,
    input wire                ring_v,
    input wire [QW-1:0]       ring_q,
    input wire                pick_ok,
    input wire                cu_v,
    input wire                rst2_v,
    input wire [DW-1:0]       rst2_d
);
    `include "iau2_defs.vh"
    localparam [C-1:0] PM1 = C'(POS - 1);

    genvar q, d;
    generate
    for (q = 0; q < NQ; q = q + 1) begin : g_q
        localparam integer D = q / QPD;
        wire [C-1:0] app = app_all[C*q +: C], ann = ann_all[C*q +: C], upto = upto_all[C*q +: C];
        wire [C-1:0] sqh = sqh_all[C*q +: C], rep = rep_all[C*q +: C];
        wire        up  = drv_up[UW*D +: UW] != IAU2_UP_NO;
        wire        nf  = drv_gate[GW*D +: GW] == IAU2_GATE_NEW || drv_gate[GW*D +: GW] == IAU2_GATE_DOWN || up;  // gate NEW, DOWN or up: the unchecked gap qr .. rst2 is gate RUN with up 0 (DRIVE_DOWN) and FRESH; rep passes app there
        // B-073: the SSD never finds its SQ over-full or its CQ full; B-078: announced <= appended, head <= announced
        a_sq_bound: assert property (@(posedge clk) disable iff (!rst_n) nf |-> C'(app - sqh) <= PM1);
        a_cq_bound: assert property (@(posedge clk) disable iff (!rst_n) nf |-> C'(app - rep) <= PM1);
        a_ann_le:   assert property (@(posedge clk) disable iff (!rst_n) up |-> C'(app - ann) <= PM1);
        a_head_le:  assert property (@(posedge clk) disable iff (!rst_n) up |-> C'(ann - sqh) <= PM1);
        // A-17, B-084: the responder never sees announced - read_upto wrapped (read_upto zeroed by the RESET);
        // rogue: sq_head moved past read_upto (upto - sqh wraps) since the drive's last requeue RESET
        logic [C-1:0] sqh_q;
        logic         rogue;
        always @(posedge clk) begin
            sqh_q <= sqh;
            if (!rst_n || rst2_v && rst2_d == DW'(D)) rogue <= 1'b0;
            else if (sqh != sqh_q && C'(upto - sqh) > PM1) rogue <= 1'b1;
        end
        a_upto:     assert property (@(posedge clk) disable iff (!rst_n) up && !rogue |-> C'(ann - upto) <= PM1);
        // B-077: an SQ tail only while up and abort_hold was low (the pend is registered from it); B-075: CQ head
        // only while gate RUN
        a_ann_up: assert property (@(posedge clk) disable iff (!rst_n)
            ann_v && ann_q == q |-> up && !$past(abort_hold[D]));
        a_ring_run: assert property (@(posedge clk) disable iff (!rst_n)
            ring_v && ring_q == q |-> drv_gate[GW*D +: GW] == IAU2_GATE_RUN);
        // B-071 input contract: intake appends only to a queue with room of a running drive (up 1, or 2 for requeues)
        a_app: assert property (@(posedge clk) disable iff (!rst_n)
            app_v && app_q == q |-> room_all[PW*q +: PW] != {PW{1'b0}} && up && drv_gate[GW*D +: GW] == IAU2_GATE_RUN);
        // the STATE bit of a queue is set only on an attached drive
        a_state: assert property (@(posedge clk) disable iff (!rst_n) q_state[q] |-> drv_att[D]);
    end
    for (d = 0; d < NDRIVE; d = d + 1) begin : g_d
        wire [GW-1:0] gt = drv_gate[GW*d +: GW] ; wire [UW-1:0] u = drv_up[UW*d +: UW];
        // up 1 or 2 only with gate RUN (B-070, B-071); up never 3
        a_up_run: assert property (@(posedge clk) disable iff (!rst_n) u != IAU2_UP_NO |-> gt == IAU2_GATE_RUN && (u == IAU2_UP_ON || u == IAU2_UP_REQ));
        a_unatt: assert property (@(posedge clk) disable iff (!rst_n) !drv_att[d] |-> u == IAU2_UP_NO && gt == IAU2_GATE_NEW);
        // RUN with up ON (the gate and up states: iau2_cover.sv c_fsm_qt_*)
        iau2_cov_pt #(.SITE("c_run"), .IDX(d)) c_run (.clk(clk), .rst_n(rst_n), .ev(gt == IAU2_GATE_RUN && u == IAU2_UP_ON));   // per drive
    end
    endgenerate
    a_known: assert property (@(posedge clk) disable iff (!rst_n)
        !$isunknown({sq_pend, cq_pend, q_state, drv_up, drv_gate, drv_att}));
    // input contract: cpl sends at most one processed CQ entry per 2 cycles (the block applies it one cycle later)
    a_cu_rate: assert property (@(posedge clk) disable iff (!rst_n) cu_v |=> !cu_v);
    c_pick_none: cover property (@(posedge clk) disable iff (!rst_n) !pick_ok);
endmodule

bind iau2_qtable iau2_qtable_sva #(.NQ(NQ), .QPD(QPD), .POS(POS), .NDRIVE(NDRIVE), .QW(QW), .PW(PW), .DW(DW), .C(C), .UW(IAU2_DATT_UP_W), .GW(IAU2_DATT_GATE_W))
    u_qtable_sva (.*);

/* verilator coverage_on */
`default_nettype wire
