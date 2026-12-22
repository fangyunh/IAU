`default_nettype none
// Slot allocation of spec 3b (plan Task 7; design.md sections 1.2, 4.1, 5.1; B-051..B-056, B-158; D-034, A-06, A-24 / D-050).
// First pass: a fresh counter hands out 0, 1, 2, ... (noticed 0) without reading the free list. Then the free list FL
// (iau2_sram_sp, SLOTS x {noticed 8, slot}): a free (store S3, write cycle) writes at the tail; the head is read in
// read cycles into a 2-entry prefetch queue whenever it has room. Allocation (take_v, write cycles) takes the
// prefetch head when one is visible, else the fresh counter below SLOTS, else none (slot_ok = 0). A freed slot is
// visible at most 4 cycles after its free (3 when the queue had room). Per-core guaranteed counts (A-24, D-050: the
// core's slots in use not charged to the pool, one up/down count per core, at most GUAR) and the pool count (POOL
// slots only) give guar_ok[c] = guaranteed in use < GUAR and pool_ok = pool in use < SLOTS - CORES x GUAR, so a freed
// guaranteed slot is its core's again while the core holds pool slots. Outputs are flops loaded from next-state
// values, so a take or a free is reflected from the next cycle; they change only at the end of write cycles. The
// caller decides the pool bit (take_pool = !guar_ok[take_core], guarantee first) and takes only when slot_ok and
// guar_ok or pool_ok.
module iau2_slots #(
    parameter integer SLOTS = 16384,
    parameter integer CORES = 16,
    parameter integer GUAR  = 256,
    parameter integer SW    = (SLOTS > 1) ? $clog2(SLOTS) : 1,   // derived, never set
    parameter integer CW    = (CORES > 1) ? $clog2(CORES) : 1    // derived, never set
) (
    clk,
    rst_n,
    ph_rd,
    take_v,
    take_core,
    take_pool,
    slot_ok,
    slot_next,
    slot_noticed,
    guar_ok,
    pool_ok,
    free_v,
    free_slot,
    free_noticed,
    free_core,
    free_pool
);
    `include "iau2_defs.vh"
    `include "iau2_sram_banks.vh"
    localparam integer NTW   = IAU2_STX_NOTICED_W;
    localparam integer FLW   = SW + NTW;                     // FL entry {noticed, slot}
    localparam integer NW    = SW + 1;                       // counts 0..SLOTS
    localparam integer GW    = (GUAR > 0) ? $clog2(GUAR + 1) : 1;   // guaranteed counts 0..GUAR (A-24)
    localparam integer POOLN = SLOTS - CORES * GUAR;
    localparam integer FL_BD = (SLOTS < 256) ? 0 : (SLOTS > 16384) ? IAU2_BANK_D_FL_GOAL : IAU2_BANK_D_FL_MUST;
    localparam integer FL_BW = (SLOTS < 256) ? 0 : (SLOTS > 16384) ? IAU2_BANK_W_FL_GOAL : IAU2_BANK_W_FL_MUST;
    localparam [NW-1:0] N_SLOTS = SLOTS[NW-1:0];
    localparam [NW:0]   N_POOL = POOLN[NW:0];
    localparam [GW:0]   N_GUAR = GUAR[GW:0];

    input  wire             clk;
    input  wire             rst_n;
    input  wire             ph_rd;
    input  wire             take_v;
    input  wire [CW-1:0]    take_core;
    input  wire             take_pool;
    output reg              slot_ok;
    output reg  [SW-1:0]    slot_next;
    output reg  [NTW-1:0]   slot_noticed;
    output reg  [CORES-1:0] guar_ok;
    output reg              pool_ok;
    input  wire             free_v;
    input  wire [SW-1:0]    free_slot;
    input  wire [NTW-1:0]   free_noticed;
    input  wire [CW-1:0]    free_core;
    input  wire             free_pool;

    generate
    if ((1 << SW) != SLOTS || SLOTS < 4) begin : g_err
        iau2_slots_error_slots_not_a_power_of_two u_err ();  // elaboration fails on purpose (head/tail wrap)
    end
    endgenerate

    // ---- free list and prefetch queue ------------------------------------------------------------------------
    reg  [NW-1:0]  fresh_q;      // next fresh slot; SLOTS when the first pass is over
    reg  [NW-1:0]  lcnt_q;       // FL entries not yet read
    reg  [SW-1:0]  head_q, tail_q;
    reg            rd_q;         // FL read in the last cycle: fl_rdata is the entry
    reg  [1:0]     pqn_q;        // prefetch queue entries (0..2)
    reg  [FLW-1:0] pq0_q, pq1_q;
    wire [FLW-1:0] fl_rdata;

    wire fl_rd = ph_rd & (lcnt_q != {NW{1'b0}}) & ~pqn_q[1];
    wire fl_en = fl_rd | free_v;
    iau2_sram_sp #(.DEPTH(SLOTS), .WIDTH(FLW), .BANK_D(FL_BD), .BANK_W(FL_BW)) u_fl (
        .clk(clk), .en(fl_en), .we(~ph_rd), .addr(ph_rd ? head_q : tail_q), .wdata({free_noticed, free_slot}),
        .rdata(fl_rdata));

    // next states without a take (_n) and with one (_t), from flops and fl_rdata only; take_v is the last 2:1 select,
    // written AND-OR (short in2reg paths; see the counts below); a take pops the prefetch head when one is visible,
    // else takes the fresh counter
    wire           from_list = pqn_q != 2'd0;
    wire [1:0]     n1_t      = pqn_q - {1'b0, from_list};    // after the pop of a take
    wire [1:0]     pqn_n     = pqn_q + {1'b0, rd_q};
    wire [1:0]     pqn_t     = n1_t + {1'b0, rd_q};
    wire [FLW-1:0] pq0_n     = (rd_q && pqn_q == 2'd0) ? fl_rdata : pq0_q;
    wire [FLW-1:0] pq0_t     = (rd_q && n1_t == 2'd0) ? fl_rdata : from_list ? pq1_q : pq0_q;
    wire [FLW-1:0] pq1_n     = (rd_q && pqn_q == 2'd1) ? fl_rdata : pq1_q;
    wire [FLW-1:0] pq1_t     = pq1_q;   // T20b: rd_q implies pqn_q <= 1 (fl_rd needs ~pqn_q[1], rd_q is never set two cycles in a row), so n1_t = 0
    wire [NW-1:0]  fresh_t   = from_list ? fresh_q : fresh_q + 1'b1;
    wire [NW-1:0]  lcnt_p1   = lcnt_q + 1'b1, lcnt_m1 = lcnt_q - 1'b1;
    wire           ok_n      = (pqn_n != 2'd0) | (fresh_q != N_SLOTS);
    wire           ok_t      = (pqn_t != 2'd0) | (fresh_t != N_SLOTS);
    wire [FLW-1:0] nx_n      = (pqn_n != 2'd0) ? pq0_n : {{NTW{1'b0}}, fresh_q[SW-1:0]};
    wire [FLW-1:0] nx_t      = (pqn_t != 2'd0) ? pq0_t : {{NTW{1'b0}}, fresh_t[SW-1:0]};

    always @(posedge clk)
        if (!rst_n) begin
            fresh_q      <= {NW{1'b0}};
            lcnt_q       <= {NW{1'b0}};
            head_q       <= {SW{1'b0}};
            tail_q       <= {SW{1'b0}};
            rd_q         <= 1'b0;
            pqn_q        <= 2'd0;
            slot_ok      <= 1'b1;
            slot_next    <= {SW{1'b0}};
            slot_noticed <= {NTW{1'b0}};
        end else begin
            if (take_v) fresh_q <= fresh_t;
            // free_v only in write cycles, fl_rd only in read cycles
            lcnt_q  <= ({NW{free_v}} & lcnt_p1) | ({NW{fl_rd}} & lcnt_m1) | ({NW{~free_v & ~fl_rd}} & lcnt_q);
            if (fl_rd)  head_q <= head_q + 1'b1;
            if (free_v) tail_q <= tail_q + 1'b1;
            rd_q    <= fl_rd;
            pqn_q   <= ({2{take_v}} & pqn_t) | ({2{~take_v}} & pqn_n);
            slot_ok <= (take_v & ok_t) | (~take_v & ok_n);
            {slot_noticed, slot_next} <= ({FLW{take_v}} & nx_t) | ({FLW{~take_v}} & nx_n);
        end
    always @(posedge clk) begin
        pq0_q <= ({FLW{take_v}} & pq0_t) | ({FLW{~take_v}} & pq0_n);
        pq1_q <= ({FLW{take_v}} & pq1_t) | ({FLW{~take_v}} & pq1_n);
    end

    // ---- per-core guaranteed and pool counts: compares on the held count, the take/free pulses only select -------
    // The selects are AND-OR, not ?: chains: Yosys opt_share would merge the +1/-1 adders and the compares of a ?:
    // chain into one cell behind the select, putting take_v / free_v in front of a carry chain.
    reg [NW-1:0] pool_q;
    genvar c;
    generate
    for (c = 0; c < CORES; c = c + 1) begin : g_core
        localparam [CW-1:0] C = c;
        reg  [GW-1:0] cnt_q;     // slots of core c in use not charged to the pool (A-24)
        wire tk = take_v & (take_core == C) & ~take_pool;
        wire fr = free_v & (free_core == C) & ~free_pool;
        wire inc = tk & ~fr;
        wire dec = fr & ~tk;
        wire hold = ~inc & ~dec;
        wire [GW-1:0] cnt_p1 = cnt_q + 1'b1, cnt_m1 = cnt_q - 1'b1;
        always @(posedge clk)
            if (!rst_n) begin
                cnt_q   <= {GW{1'b0}};
                guar_ok[c] <= GUAR > 0;
            end else begin
                cnt_q   <= ({GW{inc}} & cnt_p1) | ({GW{dec}} & cnt_m1) | ({GW{hold}} & cnt_q);
                // a dec leaves cnt_q - 1 < GUAR (cnt_q <= GUAR: only a guaranteed take raises it, SVA a_gcnt)
                guar_ok[c] <= (inc & ({1'b0, cnt_q} + 1'b1 < N_GUAR)) | dec | (hold & ({1'b0, cnt_q} < N_GUAR));
            end
    end
    endgenerate
    wire pinc = take_v & take_pool & ~(free_v & free_pool);
    wire pdec = free_v & free_pool & ~(take_v & take_pool);
    wire phold = ~pinc & ~pdec;
    wire [NW-1:0] pool_p1 = pool_q + 1'b1, pool_m1 = pool_q - 1'b1;
    always @(posedge clk)
        if (!rst_n) begin
            pool_q  <= {NW{1'b0}};
            pool_ok <= POOLN > 0;
        end else begin
            pool_q  <= ({NW{pinc}} & pool_p1) | ({NW{pdec}} & pool_m1) | ({NW{phold}} & pool_q);
            pool_ok <= (pinc & ({1'b0, pool_q} + 1'b1 < N_POOL)) | (pdec & ({1'b0, pool_q} <= N_POOL)) |
                       (phold & ({1'b0, pool_q} < N_POOL));
        end
endmodule
`default_nettype wire
