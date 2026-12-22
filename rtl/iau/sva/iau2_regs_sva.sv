// Bound assertions and cover points of iau2_regs (plan Task 6; design.md B-004, B-005, B-012). Decodes the doorbell
// address from the ports itself, so the "no write lost" check does not reuse the block's own decode.
`default_nettype none
/* verilator coverage_off */   // bind-module wires and shadows are not RTL code coverage; its cover points still count

module iau2_regs_sva #(
    parameter integer CORES = 16,
    parameter integer CW    = 4
) (
    input wire             clk,
    input wire             rst_n,
    input wire             rg_valid,
    input wire             rg_ready,
    input wire             rg_write,
    input wire [15:0]      rg_addr,
    input wire [7:0]       rg_be,
    input wire [63:0]      rg_wdata,
    input wire             rgr_valid,
    input wire             reg_evt_v,
    input wire [CW-1:0]    reg_evt_core,
    input wire             db_evt_v,
    input wire [CW-1:0]    db_evt_core,
    input wire             att_v,
    input wire             qst_v,
    input wire [CORES-1:0] core_act,
    input wire [CORES-1:0] drop_req,
    input wire [2*CORES-1:0] st_all,
    input wire             det_taken_v,
    input wire [CW-1:0]    det_taken_core,
    input wire             det_done_v,
    input wire [CW-1:0]    det_done_core
);
    `include "iau2_defs.vh"
    localparam [1:0] FREE = 2'd0, REFUSED = 2'd1, ACTIVE = 2'd2, DETACHING = 2'd3;   // iau2_regs state codes

    function automatic [1:0] st_of(input [2*CORES-1:0] s, input integer c);
        st_of = s[2*c +: 2];
    endfunction

    wire        acc   = rg_valid & rg_ready;
    wire [15:0] wa    = {rg_addr[15:3], 3'b000};
    wire [31:0] dbn   = {16'd0, wa - IAU2_REG_CORE_BASE} / 32'(IAU2_REG_STRIDE);
    wire        db_wr = acc & rg_write & (|rg_be) & (wa - IAU2_REG_CORE_BASE < IAU2_REG_DRV_BASE - IAU2_REG_CORE_BASE) &
                        (dbn < CORES) & ((wa - IAU2_REG_CORE_BASE) % IAU2_REG_STRIDE == IAU2_REG_DOORBELL);

    // B-012: payload held while valid and not ready (the producer's side, kept by the tile's rg skid)
    a_rg_hold: assert property (@(posedge clk) disable iff (!rst_n)
        rg_valid && !rg_ready |=> rg_valid && $stable(rg_write) && $stable(rg_addr) && $stable(rg_be) && $stable(rg_wdata));
    // B-012: one response per read, in order, one cycle later
    a_rgr: assert property (@(posedge clk) disable iff (!rst_n)
        $past(rst_n) |-> rgr_valid == $past(rg_valid && rg_ready && !rg_write));
    // B-012: ready drops only in the cycle an ATTACH or STATE event is presented (one cycle), so a held write lands
    a_rdy: assert property (@(posedge clk) disable iff (!rst_n)
        $past(rst_n) |-> rg_ready == !(att_v || qst_v));
    // B-012, B-007: an accepted DOORBELL write of an ACTIVE core that is not leaving reaches fetch the next cycle
    a_db_lands: assert property (@(posedge clk) disable iff (!rst_n)
        db_wr && core_act[dbn[CW-1:0]] && !(det_taken_v && det_taken_core == dbn[CW-1:0])
        |=> db_evt_v && db_evt_core == $past(dbn[CW-1:0]));
    // B-004: no fetch and no record work for a core that is not ACTIVE
    a_db_act: assert property (@(posedge clk) disable iff (!rst_n) db_evt_v |-> core_act[db_evt_core]);
    // B-003, B-004: a "registered" event only from FREE (never from REFUSED)
    a_reg_free: assert property (@(posedge clk) disable iff (!rst_n)
        reg_evt_v |-> core_act[reg_evt_core] && st_of($past(st_all), integer'(reg_evt_core)) == FREE);
    // input contract: intake takes a DETACH only of an ACTIVE core, ctl finishes only a DETACHING one
    a_taken_in: assert property (@(posedge clk) disable iff (!rst_n) det_taken_v |-> core_act[det_taken_core]);
    a_done_in: assert property (@(posedge clk) disable iff (!rst_n)
        det_done_v |-> st_of(st_all, integer'(det_done_core)) == DETACHING);
    // X on control outputs (meaningful in 4-state simulators)
    a_known: assert property (@(posedge clk) disable iff (!rst_n)
        !$isunknown({rg_ready, rgr_valid, reg_evt_v, db_evt_v, att_v, qst_v, core_act, drop_req}));

    genvar i;
    generate
    for (i = 0; i < CORES; i = i + 1) begin : g_core
        wire [1:0] st = st_all[2*i +: 2];
        // B-004: a REFUSED block is never served and leaves only to FREE (store 0)
        a_ref_stay: assert property (@(posedge clk) disable iff (!rst_n) st == REFUSED |=> st == REFUSED || st == FREE);
        a_ref_idle: assert property (@(posedge clk) disable iff (!rst_n) st == REFUSED |-> !core_act[i]);
        // B-003: a core becomes ACTIVE only from FREE, with its "registered" event
        a_act_rise: assert property (@(posedge clk) disable iff (!rst_n)
            $past(rst_n) && $rose(core_act[i]) |-> $past(st) == FREE && reg_evt_v && reg_evt_core == i);
        a_act_st: assert property (@(posedge clk) disable iff (!rst_n) core_act[i] == (st == ACTIVE));
        // B-005: a drop request exists only while ACTIVE
        a_drop: assert property (@(posedge clk) disable iff (!rst_n) drop_req[i] |-> core_act[i]);
    end
    endgenerate

    // the back-pressure case (the FSM states of every core: iau2_cover.sv c_fsm_rg_*)
    c_stall: cover property (@(posedge clk) disable iff (!rst_n) rg_valid && !rg_ready);
endmodule

bind iau2_regs iau2_regs_sva #(.CORES(CORES), .CW(CW)) u_regs_sva (.*);

/* verilator coverage_on */
`default_nettype wire
