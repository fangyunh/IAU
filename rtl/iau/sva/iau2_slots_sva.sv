// Bound assertions and cover points of iau2_slots (plan Task 7; design.md B-051..B-056, B-064). A shadow bitmap of
// the slots in use and of the slots in the free list (memory or prefetch queue) checks that no slot is in both and
// that free count + in use = SLOTS. T19 (V5.11): written bits of the FL words (at the macro port) check that no FL
// word is read before it was written. A-24: a shadow of each slot's core and POOL bit at its take checks every free
// against it, and a shadow per core of its slots in use not charged to the pool checks the core's guaranteed count.
`default_nettype none
/* verilator coverage_off */   // bind-module wires and shadows are not RTL code coverage; its cover points still count

module iau2_slots_sva #(
    parameter integer SLOTS = 16384,
    parameter integer CORES = 16,
    parameter integer GUAR  = 256,
    parameter integer SW    = 14,
    parameter integer CW    = 4
) (
    input wire             clk,
    input wire             rst_n,
    input wire             ph_rd,
    input wire             take_v,
    input wire [CW-1:0]    take_core,
    input wire             take_pool,
    input wire             slot_ok,
    input wire [SW-1:0]    slot_next,
    input wire [CORES-1:0] guar_ok,
    input wire             pool_ok,
    input wire             free_v,
    input wire [SW-1:0]    free_slot,
    input wire [CW-1:0]    free_core,
    input wire             free_pool,
    input wire             fl_en,
    input wire             fl_rd,
    input wire [SW:0]      fresh_q,
    input wire [SW:0]      lcnt_q,
    input wire             rd_q,
    input wire [1:0]       pqn_q,
    input wire             from_list,
    input wire [SW-1:0]    tail_q,
    input wire [SW:0]      pool_q,
    input wire             fl_me,          // the FL macro port (u_fl): enable, write, address
    input wire             fl_mw,
    input wire [SW-1:0]    fl_ma
);
    bit [SLOTS-1:0] iu_sh;   // taken and not freed (packed: Verilator copies an unpacked array to __Vsampled each eval)
    bit [SLOTS-1:0] ls_sh;   // freed and not taken again
    int iu_n;
    bit clr_done = 1'b0;  // the shadows are cleared once per reset
    always @(posedge clk)
        if (!rst_n) begin
            if (!clr_done) begin iu_sh <= SLOTS'(0); ls_sh <= SLOTS'(0); end
            clr_done <= 1'b1;
            iu_n <= 0;
        end else begin
            clr_done <= 1'b0;
            if (take_v) begin iu_sh[slot_next] <= 1'b1; ls_sh[slot_next] <= 1'b0; end
            if (free_v) begin iu_sh[free_slot] <= 1'b0; ls_sh[free_slot] <= 1'b1; end
            iu_n <= iu_n + int'(take_v) - int'(free_v);
        end

    // T19 (V5.11, B-064): no FL word is read before it was written (the shadow is not reset: neither is the SRAM)
    bit [SLOTS-1:0] fl_wr;
    initial fl_wr = SLOTS'(0);   // a cast: Verilator warns WIDTHCONCAT on '0 above 8k bits
    always @(posedge clk) if (fl_me && fl_mw) fl_wr[fl_ma] <= 1'b1;
    a_fl_wrb: assert property (@(posedge clk) disable iff (!rst_n) fl_me && !fl_mw |-> fl_wr[fl_ma]);

    // A-24 (B-054): a free carries the core and POOL bit of its slot's take; per core, the guaranteed count is the shadow
    // count of the core's slots in use without POOL, at most GUAR, and guar_ok is that count below GUAR
    bit [SLOTS-1:0]    pl_sh;   // POOL bit at the take
    bit [SLOTS*CW-1:0] co_sh;   // core at the take
    wire pc_bad = free_v && (free_pool != pl_sh[free_slot] || free_core != co_sh[CW*free_slot +: CW]);   // one sampled bit
    always @(posedge clk) if (take_v) begin pl_sh[slot_next] <= take_pool; co_sh[CW*slot_next +: CW] <= take_core; end
    a_free_pc: assert property (@(posedge clk) disable iff (!rst_n) !pc_bad);
    wire [CORES-1:0] hp;   // the core holds pool slots
    genvar k;
    generate
    for (k = 0; k < CORES; k = k + 1) begin : g_gc
        int gs, ps;   // slots of core k in use not charged to the pool, and charged to it
        wire tk = take_v && take_core == CW'(k), fr = free_v && free_core == CW'(k);
        always @(posedge clk)
            if (!rst_n) begin gs <= 0; ps <= 0; end
            else begin
                gs <= gs + int'(tk && !take_pool) - int'(fr && !free_pool);
                ps <= ps + int'(tk && take_pool) - int'(fr && free_pool);
            end
        assign hp[k] = ps != 0;
        a_gcnt: assert property (@(posedge clk) disable iff (!rst_n)
            int'(g_core[k].cnt_q) == gs && gs <= GUAR && guar_ok[k] == (gs < GUAR));
    end
    endgenerate

    // B-056: a slot is never both in the free list and in use; free count + in use = SLOTS
    a_take_free: assert property (@(posedge clk) disable iff (!rst_n)
        take_v |-> !iu_sh[slot_next] && (from_list ? ls_sh[slot_next] : !ls_sh[slot_next] && slot_next == fresh_q[SW-1:0]));
    a_free_used: assert property (@(posedge clk) disable iff (!rst_n) free_v |-> iu_sh[free_slot] && !ls_sh[free_slot]);
    a_count: assert property (@(posedge clk) disable iff (!rst_n)
        SLOTS - int'(fresh_q) + int'(lcnt_q) + int'(rd_q) + int'(pqn_q) + iu_n == SLOTS);
    // B-054, B-055 input contract: takes in write cycles, only when possible, guarantee first then the pool
    a_take: assert property (@(posedge clk) disable iff (!rst_n)
        take_v |-> !ph_rd && slot_ok && (take_pool ? !guar_ok[take_core] && pool_ok : guar_ok[take_core]));
    a_free_ph: assert property (@(posedge clk) disable iff (!rst_n) free_v |-> !ph_rd);
    // B-064 and the prefetch queue: FL read only below the returned count, the queue never overflows
    a_fl_rd: assert property (@(posedge clk) disable iff (!rst_n) fl_rd |-> lcnt_q != 0 && ph_rd);
    a_pq: assert property (@(posedge clk) disable iff (!rst_n)
        pqn_q <= 2'd2 && !(rd_q && pqn_q - {1'b0, take_v && from_list} == 2'd2));
    // T20b: an FL read returns only into a queue of at most one entry (fl_rd needs ~pqn_q[1]; rd_q never twice in a row), so the
    // prefetch push never meets a full queue (the pq1_t FL-read arm was removed on this argument, design.md s11)
    a_rd_pq: assert property (@(posedge clk) disable iff (!rst_n) rd_q |-> pqn_q <= 1);
    // free_* payloads are used only with free_v: without it no FL write, and the tail, pool count and guar_ok stay
    a_free_wr: assert property (@(posedge clk) disable iff (!rst_n) fl_en && !ph_rd |-> free_v);
    a_free_unused: assert property (@(posedge clk) disable iff (!rst_n)
        !free_v && !take_v |=> tail_q == $past(tail_q) && pool_q == $past(pool_q) && guar_ok == $past(guar_ok));
    a_known: assert property (@(posedge clk) disable iff (!rst_n) !$isunknown({slot_ok, guar_ok, pool_ok, fl_en, pqn_q}));
    a_known_next: assert property (@(posedge clk) disable iff (!rst_n) slot_ok |-> !$isunknown(slot_next));

    c_list: cover property (@(posedge clk) disable iff (!rst_n) take_v && from_list);
    c_fresh: cover property (@(posedge clk) disable iff (!rst_n) take_v && !from_list);
    c_none: cover property (@(posedge clk) disable iff (!rst_n) !slot_ok);
    c_pool_empty: cover property (@(posedge clk) disable iff (!rst_n) slot_ok && !pool_ok);
    c_pq2: cover property (@(posedge clk) disable iff (!rst_n) pqn_q == 2'd2);
    c_take_free: cover property (@(posedge clk) disable iff (!rst_n) take_v && free_v);
    // A-24: a guaranteed take by a core that holds pool slots (D-034 charged it to the pool or refused it)
    c_guar_retake: cover property (@(posedge clk) disable iff (!rst_n) take_v && !take_pool && hp[take_core]);
endmodule

bind iau2_slots iau2_slots_sva #(.SLOTS(SLOTS), .CORES(CORES), .GUAR(GUAR), .SW(SW), .CW(CW)) u_slots_sva (.*,
    .fl_me(u_fl.en), .fl_mw(u_fl.we), .fl_ma(u_fl.addr));

/* verilator coverage_on */
`default_nettype wire
