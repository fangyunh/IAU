// Bound assertions and cover points of iau2_fetch (plan Task 9; design.md B-013..B-021). An independent model of the
// per-core written-up-to count W (the doorbell rule of B-013 as amended in design.md section 11 T9, applied one cycle
// after db_evt as fetch registers the event), the lines issued
// and answered, and the tag table: requests stay inside the registered ring and never pass W (B-015); each tag is
// used by one request at a time and returns once (B-021); per-core and tile limits and the 4-line reorder room hold
// (B-014, B-016); each line's two descriptors are taken once, in ring order (B-016, B-017, B-021); the ds offer holds
// still under back-pressure except when deferred or its core's DETACH is taken (B-017, B-019); a pass-through line
// read goes first (B-020).
`default_nettype none
/* verilator coverage_off */   // bind-module wires and shadows are not RTL code coverage; its cover points still count

module iau2_fetch_sva #(
    parameter integer CORES      = 16,
    parameter integer DESC_LINES = 256,
    parameter integer FETCH_TILE = 16,
    parameter integer FETCH_CORE = 4,
    parameter integer CW         = 4
) (
    clk,
    rst_n,
    core_desc_line,
    reg_evt_v,
    reg_evt_core,
    db_evt_v,
    db_evt_core,
    db_evt_cnt,
    det_taken_v,
    det_taken_core,
    mr_valid,
    mr_line,
    mr_tag,
    mr_ready,
    mrr_valid,
    mrr_tag,
    ds_valid,
    ds_core,
    ds_line,
    ds_half,
    ds_desc,
    ds_ready,
    ds_defer,
    bad_db_inc,
    ptr_valid,
    ptr_line,
    ptr_idx,
    ptr_ready,
    dfire,
    ip
);
    `include "iau2_defs.vh"
    input wire clk;
    input wire rst_n;
    input wire [CORES*IAU2_LINE_ADDR_W-1:0] core_desc_line;
    input wire reg_evt_v;
    input wire [CW-1:0] reg_evt_core;
    input wire db_evt_v;
    input wire [CW-1:0] db_evt_core;
    input wire [63:0] db_evt_cnt;
    input wire det_taken_v;
    input wire [CW-1:0] det_taken_core;
    input wire mr_valid;
    input wire [IAU2_LINE_ADDR_W-1:0] mr_line;
    input wire [IAU2_MTAG_W-1:0] mr_tag;
    input wire mr_ready;
    input wire mrr_valid;
    input wire [IAU2_MTAG_W-1:0] mrr_tag;
    input wire ds_valid;
    input wire [CW-1:0] ds_core;
    input wire [IAU2_EXC_LINE_W-1:0] ds_line;
    input wire ds_half;
    input wire [IAU2_DESC_BITS-1:0] ds_desc;
    input wire ds_ready;
    input wire ds_defer;
    input wire bad_db_inc;
    input wire ptr_valid;
    input wire [IAU2_LINE_ADDR_W-1:0] ptr_line;
    input wire ptr_idx;
    input wire ptr_ready;
    input wire dfire;
    input wire [CW-1:0] ip;
    localparam int RN = 4;   // reorder-buffer lines per core (spec 3a)
    wire mfire = mr_valid && mr_ready;
    wire take  = ds_valid && ds_ready;

    // ---- independent model ----
    logic [31:0] w_s [CORES], i_s [CORES], a_s [CORES], e_line [CORES];
    logic        e_half [CORES];
    int          o_s [CORES];
    logic [31:0] tout;                 // tags 0..31 outstanding
    logic        tlive [32];
    int          tcore [32], tdesc;
    // the doorbell event applies one cycle after db_evt (registered in fetch, T9); dropped if its core is cleared
    logic        dq_v;
    int          dq_c;
    logic [31:0] dq_w;
    always @(posedge clk) begin
        dq_v <= rst_n && db_evt_v && !((reg_evt_v && reg_evt_core == db_evt_core) ||
                                       (det_taken_v && det_taken_core == db_evt_core));
        dq_c <= int'(db_evt_core);
        dq_w <= db_evt_cnt[32:1];
    end
    // bad doorbell oracle: the event of dq_* is bad when it does not move W forward or reaches past the ring
    wire [31:0] dq_a   = dq_w - i_s[dq_c];
    wire [31:0] dq_b   = w_s[dq_c] - i_s[dq_c];
    wire        dq_acc = dq_a <= DESC_LINES && dq_a >= dq_b;
    // a core is detached from the cycle after its DETACH is taken until the cycle after its next registration event
    bit detd [CORES];
    always @(posedge clk) begin
        for (int c = 0; c < CORES; c++) begin
            automatic bit clr = (reg_evt_v && int'(reg_evt_core) == c) || (det_taken_v && int'(det_taken_core) == c);
            automatic logic [31:0] a = dq_w - i_s[c], b = w_s[c] - i_s[c];
            if (!rst_n || (reg_evt_v && int'(reg_evt_core) == c)) detd[c] <= 1'b0;
            else if (det_taken_v && int'(det_taken_core) == c) detd[c] <= 1'b1;
            if (!rst_n || clr) begin
                w_s[c] <= '0; i_s[c] <= '0; a_s[c] <= '0; e_line[c] <= '0; e_half[c] <= 1'b0; o_s[c] <= 0;
            end else begin
                if (dq_v && dq_c == c && a <= DESC_LINES && a >= b) w_s[c] <= dq_w;
                if (dfire && int'(ip) == c) i_s[c] <= i_s[c] + 1;
                if (take && int'(ds_core) == c) begin
                    e_half[c] <= !ds_half;
                    if (ds_half) begin e_line[c] <= ds_line + 1; a_s[c] <= a_s[c] + 1; end
                end
                o_s[c] <= o_s[c] + int'(dfire && int'(ip) == c)
                          - int'(mrr_valid && int'(mrr_tag) < FETCH_TILE && tlive[mrr_tag] && tcore[mrr_tag] == c);
            end
        end
        if (!rst_n) begin
            tout <= '0; tdesc <= 0;
            for (int t = 0; t < 32; t++) tlive[t] <= 1'b0;
        end else begin
            automatic logic [31:0] nt = tout;
            if (mrr_valid) nt[mrr_tag] = 1'b0;
            if (mfire) nt[mr_tag] = 1'b1;
            tout  <= nt;
            tdesc <= tdesc + int'(dfire) - int'(mrr_valid && int'(mrr_tag) < FETCH_TILE);
            for (int t = 0; t < 32; t++)
                if ((det_taken_v && tcore[t] == int'(det_taken_core)) || (reg_evt_v && tcore[t] == int'(reg_evt_core)))
                    tlive[t] <= 1'b0;
            if (dfire) begin
                tlive[mr_tag] <= !(det_taken_v && det_taken_core == ip) && !(reg_evt_v && reg_evt_core == ip);
                tcore[mr_tag] <= int'(ip);
            end
        end
    end

    // B-013: bad_db_inc is the registered "not accepted" verdict of the event applied in the previous cycle
    a_bad_db: assert property (@(posedge clk) disable iff (!rst_n) bad_db_inc == $past(dq_v && !dq_acc));
    // nxa_q reloads desc_base only at registration: a detached core must issue nothing before its next registration
    // (core_act falls with the DETACH and pend is cleared, so the stale address is never used)
    a_det_noissue: assert property (@(posedge clk) disable iff (!rst_n) dfire |-> !detd[ip]);
    // B-015: inside the registered ring at the issue position, never past W
    a_ring: assert property (@(posedge clk) disable iff (!rst_n)
        dfire |-> mr_line == core_desc_line[IAU2_LINE_ADDR_W*ip +: IAU2_LINE_ADDR_W] + IAU2_LINE_ADDR_W'(i_s[ip] % DESC_LINES));
    a_w: assert property (@(posedge clk) disable iff (!rst_n)
        dfire |-> (w_s[ip] - i_s[ip]) != 0 && (w_s[ip] - i_s[ip]) <= DESC_LINES);
    // B-014: limits; B-016: reorder room reserved at issue
    a_tile: assert property (@(posedge clk) disable iff (!rst_n) tdesc <= FETCH_TILE);
    a_dtag: assert property (@(posedge clk) disable iff (!rst_n) dfire |-> int'(mr_tag) < FETCH_TILE);
    // B-021: one request per tag at a time, a return only for an outstanding tag
    a_tag_once: assert property (@(posedge clk) disable iff (!rst_n) mfire |-> !tout[mr_tag]);
    a_tag_ret:  assert property (@(posedge clk) disable iff (!rst_n) mrr_valid |-> tout[mrr_tag]);
    genvar g;
    generate for (g = 0; g < CORES; g = g + 1) begin : g_c
        a_core: assert property (@(posedge clk) disable iff (!rst_n) o_s[g] <= FETCH_CORE && o_s[g] >= 0);
        a_rob:  assert property (@(posedge clk) disable iff (!rst_n) (i_s[g] - a_s[g]) <= RN);
        iau2_cov_pt #(.SITE("c_core_full"), .IDX(g)) c_core_full (.clk(clk), .rst_n(rst_n), .ev(o_s[g] == FETCH_CORE));   // one point per core
    end endgenerate
    // B-016, B-017, B-021: each descriptor once, in ring order, half 0 then 1
    a_order: assert property (@(posedge clk) disable iff (!rst_n)
        take |-> ds_line == e_line[ds_core] && ds_half == e_half[ds_core] && ds_line < i_s[ds_core]);
    // B-017: the offer holds under back-pressure; withdrawn only by a deferral or its core's DETACH (B-019)
    a_ds_hold: assert property (@(posedge clk) disable iff (!rst_n)
        ds_valid && !ds_ready && !ds_defer && !(det_taken_v && det_taken_core == ds_core)
        |=> ds_valid && $stable({ds_core, ds_line, ds_half, ds_desc}));
    a_defer_only: assert property (@(posedge clk) disable iff (!rst_n) ds_defer |-> ds_valid && !ds_ready);
    // B-020: pass-through first, tags IAU2_MTAG_PT + idx; intake's request holds until taken (input contract)
    a_pt_first: assert property (@(posedge clk) disable iff (!rst_n)
        ptr_valid |-> mr_valid && mr_tag == IAU2_MTAG_W'(IAU2_MTAG_PT) + IAU2_MTAG_W'(ptr_idx) && mr_line == ptr_line && ptr_ready == mr_ready);
    a_ptr_hold: assert property (@(posedge clk) disable iff (!rst_n)
        ptr_valid && !ptr_ready |=> ptr_valid && $stable({ptr_line, ptr_idx}));
    a_known: assert property (@(posedge clk) disable iff (!rst_n) !$isunknown({mr_valid, ds_valid}));
    a_known_mr: assert property (@(posedge clk) disable iff (!rst_n) mr_valid |-> !$isunknown({mr_line, mr_tag}));
    a_known_ds: assert property (@(posedge clk) disable iff (!rst_n)
        ds_valid |-> !$isunknown({ds_core, ds_line, ds_half, ds_desc}));

    c_defer: cover property (@(posedge clk) disable iff (!rst_n) ds_defer);
    c_withdraw: cover property (@(posedge clk) disable iff (!rst_n)
        ds_valid && !ds_ready && det_taken_v && det_taken_core == ds_core);
    c_pt: cover property (@(posedge clk) disable iff (!rst_n) ptr_valid && ptr_ready);
    c_pt_over: cover property (@(posedge clk) disable iff (!rst_n) ptr_valid && dfire == 1'b0 && mr_ready && tdesc < FETCH_TILE);
    c_b2b: cover property (@(posedge clk) disable iff (!rst_n) take && $past(take));
endmodule

bind iau2_fetch iau2_fetch_sva #(.CORES(CORES), .DESC_LINES(DESC_LINES), .FETCH_TILE(FETCH_TILE),
    .FETCH_CORE(FETCH_CORE), .CW(CW)) u_fetch_sva (.*);

/* verilator coverage_on */
`default_nettype wire
