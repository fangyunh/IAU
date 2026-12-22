`default_nettype none
// In-flight state of spec 3b (plan Task 7; design.md sections 1.2, 4.1, 5.1-5.3; B-057..B-065, store part of B-099).
// Memories (iau2_sram_sp): CMD (allocation W, responder R), RET (allocation W, SUP S0 R), ST (allocation or SUP S3 W,
// SUP S0 R), ORDER (intake W, arb_ord_r R); in-use flops (set by allocation, cleared by SUP S3).
// Global phase ph_q from reset: 0 = write cycle, 1 = read cycle. Every SRAM is written only in write cycles and read
// only in read cycles; read data are valid from the next cycle and held until the next read of that memory.
// Slot update pipeline (SUP), one op per 2 cycles, two in flight (design.md 5.2):
//   SA (write) arb_sup grants one requester; grant, slot and client are registered (sup_gnt is the flop gnt_q);
//   S0 (read)  RET and ST read at the registered slot for every op (A-15); in-use[slot] sampled into s1;
//   S1 (write) capture; forwarding of the op in S3 this cycle (same slot: its new ST word and its free);
//   S2 (read)  S2 bus to the clients; the client named by s2_cl answers wr, stn, free (taken only if in use);
//   S3 (write) ST write if wr; if free: in-use clear and the free event (slots, intake PT release, regs gauge).
// Registers: g*_q hold the op in S0, s1_*_q in S1, s2_*_q in S2, s3_*_q in S3; each set is loaded at the end of the
// stage before it (g*_q at the end of SA).
// Client contract: a request (sup_req[c], sup_slot[c]) seen in a write cycle is held through the next read cycle,
// where its grant shows; s2_ret and s2_st are valid only with s2_inuse, the free_* payloads only with free_v.
// arb_st_w: an S3 ST write takes the write cycle; allocation (all of its writes) waits, and arb_sup grants nothing in
// that write cycle (blank: its op's S3 would meet the retried allocation), unless the write cycle before was already a
// blank (a blank never follows a blank), so allocation waits at most 2 write cycles. arb_sup per write cycle:
// 0) blank, 1) SWP when swp_due, 2) FIN and the rare group alternate when both request, round robin INT, PLR, CTL
// inside the group, 3) otherwise whoever requests, SWP only when nobody else does. arb_ord_r: responder alternates
// with the group (intake, ctl round robin) when both request.
module iau2_store #(
    parameter integer SLOTS  = 16384,
    parameter integer NQ     = 64,
    parameter integer POS    = 512,
    parameter integer CORES  = 16,
    parameter integer NDRIVE = 32,
    parameter integer SW     = (SLOTS > 1) ? $clog2(SLOTS) : 1,     // derived, never set
    parameter integer CW     = (CORES > 1) ? $clog2(CORES) : 1,     // derived, never set
    parameter integer DW     = (NDRIVE > 1) ? $clog2(NDRIVE) : 1,   // derived, never set
    parameter integer QW     = (NQ > 1) ? $clog2(NQ) : 1,           // derived, never set
    parameter integer PW     = (POS > 1) ? $clog2(POS) : 1          // derived, never set
) (
    clk,
    rst_n,
    ph_rd,
    al_v,
    al_slot,
    al_cmd,
    al_ret,
    al_st,
    al_ready,
    ow_v,
    ow_addr,
    ow_slot,
    orr_v,
    orr_addr,
    ori_v,
    ori_addr,
    orc_v,
    orc_addr,
    orr_gnt,
    ori_gnt,
    orc_gnt,
    or_rdata,
    cr_v,
    cr_slot,
    cr_data,
    sup_req,
    sup_slot,
    swp_due,
    sup_gnt,
    s2_v,
    s2_cl,
    s2_slot,
    s2_inuse,
    s2_ret,
    s2_st,
    s2_wr,
    s2_stn,
    s2_free,
    free_v,
    free_slot,
    free_noticed,
    free_core,
    free_pool,
    free_qrel
);
    `include "iau2_defs.vh"
    `include "iau2_sram_banks.vh"
    localparam integer CMDW = IAU2_CMD_BITS;
    localparam integer RETW = IAU2_RET_BITS + CW;            // return word: cb_arg, cb_idx, core
    localparam integer STX  = IAU2_ST_BITS + DW;             // state word: byte, drive, then the STX fields
    localparam integer STW  = STX + IAU2_STX_BITS;
    localparam integer OAW  = QW + PW;                       // ORDER address {queue, position}
    localparam integer NTW  = IAU2_STX_NOTICED_W;
    localparam integer NCL  = 5;                             // SUP clients, codes IAU2_CL_*
    localparam [1:0]   RR_INT = 2'd0, RR_PLR = 2'd1, RR_CTL = 2'd2;   // arb_sup group round robin (rr_q)
    localparam integer LO   = SW / 2, HI = SW - LO;          // in-use set/clear predecode (SLOTS >= 4)
    // bank choice (iau2_sram_banks.vh): generic below 256 words (small build), goal plan above the must size
    // (SLOTS 16,384, NQ 64)
    localparam integer CMD_BD = (SLOTS < 256) ? 0 : (SLOTS > 16384) ? IAU2_BANK_D_CMD_GOAL : IAU2_BANK_D_CMD_MUST;
    localparam integer CMD_BW = (SLOTS < 256) ? 0 : (SLOTS > 16384) ? IAU2_BANK_W_CMD_GOAL : IAU2_BANK_W_CMD_MUST;
    localparam integer RET_BD = (SLOTS < 256) ? 0 : (SLOTS > 16384) ? IAU2_BANK_D_RET_GOAL : IAU2_BANK_D_RET_MUST;
    localparam integer RET_BW = (SLOTS < 256) ? 0 : (SLOTS > 16384) ? IAU2_BANK_W_RET_GOAL : IAU2_BANK_W_RET_MUST;
    localparam integer ST_BD  = (SLOTS < 256) ? 0 : (SLOTS > 16384) ? IAU2_BANK_D_ST_GOAL : IAU2_BANK_D_ST_MUST;
    localparam integer ST_BW  = (SLOTS < 256) ? 0 : (SLOTS > 16384) ? IAU2_BANK_W_ST_GOAL : IAU2_BANK_W_ST_MUST;
    localparam integer ORD_BD = (NQ * POS < 256) ? 0 : (NQ > 64) ? IAU2_BANK_D_ORDER_GOAL : IAU2_BANK_D_ORDER_MUST;
    localparam integer ORD_BW = (NQ * POS < 256) ? 0 : (NQ > 64) ? IAU2_BANK_W_ORDER_GOAL : IAU2_BANK_W_ORDER_MUST;

    input  wire                 clk;
    input  wire                 rst_n;
    output wire                 ph_rd;
    input  wire                 al_v;
    input  wire [SW-1:0]        al_slot;
    input  wire [CMDW-1:0]      al_cmd;
    input  wire [RETW-1:0]      al_ret;
    input  wire [STW-1:0]       al_st;
    output wire                 al_ready;
    input  wire                 ow_v;
    input  wire [OAW-1:0]       ow_addr;
    input  wire [SW-1:0]        ow_slot;
    input  wire                 orr_v;
    input  wire [OAW-1:0]       orr_addr;
    input  wire                 ori_v;
    input  wire [OAW-1:0]       ori_addr;
    input  wire                 orc_v;
    input  wire [OAW-1:0]       orc_addr;
    output wire                 orr_gnt;
    output wire                 ori_gnt;
    output wire                 orc_gnt;
    output wire [SW-1:0]        or_rdata;
    input  wire                 cr_v;
    input  wire [SW-1:0]        cr_slot;
    output wire [CMDW-1:0]      cr_data;
    input  wire [NCL-1:0]       sup_req;
    input  wire [NCL*SW-1:0]    sup_slot;
    input  wire                 swp_due;
    output wire [NCL-1:0]       sup_gnt;
    output wire                 s2_v;
    output wire [2:0]           s2_cl;
    output wire [SW-1:0]        s2_slot;
    output wire                 s2_inuse;
    output wire [RETW-1:0]      s2_ret;
    output wire [STW-1:0]       s2_st;
    input  wire [NCL-1:0]       s2_wr;
    input  wire [NCL*STW-1:0]   s2_stn;
    input  wire [NCL-1:0]       s2_free;
    output wire                 free_v;
    output wire [SW-1:0]        free_slot;
    output wire [NTW-1:0]       free_noticed;
    output wire [CW-1:0]        free_core;
    output wire                 free_pool;
    output wire                 free_qrel;

    integer i, j;
    genvar  g;

    // ---- phase -----------------------------------------------------------------------------------------------
    reg ph_q;
    always @(posedge clk) ph_q <= rst_n & ~ph_q;
    assign ph_rd = ph_q;
    wire wcyc = ~ph_q;

    // ---- S3 registers (loaded at the end of the S2 read cycle; the flags live only in the S3 write cycle) -------
    reg            s3_wr_q, s3_free_q;
    reg [SW-1:0]   s3_slot_q;
    reg [STW-1:0]  s3_st_q;      // the op's final state word
    reg [CW-1:0]   s3_core_q;

    // ---- arb_st_w --------------------------------------------------------------------------------------------
    assign al_ready = wcyc & ~s3_wr_q;
    wire al_fire = al_v & al_ready;
    wire al_lost = al_v & wcyc & s3_wr_q;
    reg  blank_q;                // the last arbitration (write) cycle was a blank
    wire blank = al_lost & ~blank_q;
    always @(posedge clk)
        if (!rst_n)    blank_q <= 1'b0;
        else if (wcyc) blank_q <= blank;

    // ---- arb_sup (SA, write cycles) --------------------------------------------------------------------------
    wire       r_fin = sup_req[IAU2_CL_FIN], r_int = sup_req[IAU2_CL_INT], r_ctl = sup_req[IAU2_CL_CTL];
    wire       r_swp = sup_req[IAU2_CL_SWP], r_plr = sup_req[IAU2_CL_PLR];
    wire       r_grp = r_int | r_plr | r_ctl;
    reg        last_fin_q;       // the last FIN-or-group grant went to FIN
    reg  [1:0] rr_q;             // last granted group member: RR_INT, RR_PLR, RR_CTL
    wire       can   = wcyc & ~blank;
    wire       g_res = can & swp_due & r_swp;
    wire       g_fin = can & ~g_res & r_fin & (~r_grp | ~last_fin_q);
    wire       g_grp = can & ~g_res & r_grp & (~r_fin | last_fin_q);
    wire       g_swp = g_res | (can & r_swp & ~r_fin & ~r_grp);
    reg  [2:0] pick;             // one hot {CTL, PLR, INT}: the first requester after rr_q in the order INT, PLR, CTL
    always @* begin
        case (rr_q)
            RR_INT:  pick = r_plr ? 3'b010 : r_ctl ? 3'b100 : {2'b00, r_int};
            RR_PLR:  pick = r_ctl ? 3'b100 : r_int ? 3'b001 : {1'b0, r_plr, 1'b0};
            default: pick = r_int ? 3'b001 : r_plr ? 3'b010 : {r_ctl, 2'b00};   // RR_CTL (3 illegal, a_rr_legal)
        endcase
    end
    wire [NCL-1:0] arb_gnt;
    assign arb_gnt[IAU2_CL_FIN] = g_fin;
    assign arb_gnt[IAU2_CL_INT] = g_grp & pick[0];
    assign arb_gnt[IAU2_CL_PLR] = g_grp & pick[1];
    assign arb_gnt[IAU2_CL_CTL] = g_grp & pick[2];
    assign arb_gnt[IAU2_CL_SWP] = g_swp;
    always @(posedge clk)
        if (!rst_n) begin
            last_fin_q <= 1'b0;
            rr_q       <= RR_CTL;
        end else begin
            if (g_fin | g_grp) last_fin_q <= g_fin;
            if (g_grp)         rr_q <= pick[0] ? RR_INT : pick[1] ? RR_PLR : RR_CTL;
        end

    reg [SW-1:0] g_slot;         // granted slot and client code (and-or over the one-hot grant)
    reg [2:0]    g_cl;
    always @* begin
        g_slot = {SW{1'b0}};
        g_cl   = 3'd0;
        for (i = 0; i < NCL; i = i + 1) begin
            g_slot = g_slot | (sup_slot[i*SW +: SW] & {SW{arb_gnt[i]}});
            g_cl   = g_cl | (i[2:0] & {3{arb_gnt[i]}});
        end
    end
    // S0 registers (arb_gnt only in write cycles, so they hold an op only in read cycles)
    reg [NCL-1:0] gnt_q;
    reg           gv_q;
    reg [SW-1:0]  gslot_q;
    reg [2:0]     gcl_q;
    always @(posedge clk) begin
        gnt_q   <= rst_n ? arb_gnt : {NCL{1'b0}};
        gv_q    <= rst_n & (|arb_gnt);
        gslot_q <= g_slot;
        gcl_q   <= g_cl;
    end
    assign sup_gnt = gnt_q;

    // ---- in-use flops: set by allocation, cleared by S3 (two-level predecode of each slot number) --------------
    reg  [SLOTS-1:0] inuse_q;
    wire             g_inuse = inuse_q[gslot_q];
    wire [(1<<LO)-1:0] set_lo, clr_lo;
    wire [(1<<HI)-1:0] set_hi, clr_hi;
    generate
    for (g = 0; g < (1 << LO); g = g + 1) begin : g_dlo
        localparam [LO-1:0] V = g;
        assign set_lo[g] = al_slot[LO-1:0] == V;
        assign clr_lo[g] = s3_slot_q[LO-1:0] == V;
    end
    for (g = 0; g < (1 << HI); g = g + 1) begin : g_dhi
        localparam [HI-1:0] V = g;
        assign set_hi[g] = al_fire & (al_slot[SW-1:LO] == V);
        assign clr_hi[g] = s3_free_q & (s3_slot_q[SW-1:LO] == V);
    end
    endgenerate
    wire [SLOTS-1:0] set_v, clr_v;   // one-hot set and clear vectors: row hi x column lo
    generate
    for (g = 0; g < (1 << HI); g = g + 1) begin : g_iu
        assign set_v[g*(1<<LO) +: (1<<LO)] = set_lo & {(1<<LO){set_hi[g]}};
        assign clr_v[g*(1<<LO) +: (1<<LO)] = clr_lo & {(1<<LO){clr_hi[g]}};
        always @(posedge clk)
            inuse_q[g*(1<<LO) +: (1<<LO)] <= rst_n ? set_v[g*(1<<LO) +: (1<<LO)] |
                (inuse_q[g*(1<<LO) +: (1<<LO)] & ~clr_v[g*(1<<LO) +: (1<<LO)]) : {(1<<LO){1'b0}};
    end
    endgenerate

    // ---- memories ----------------------------------------------------------------------------------------------
    wire             cmd_en  = (ph_q & cr_v) | al_fire;
    wire [SW-1:0]    cmd_addr = ph_q ? cr_slot : al_slot;
    wire             ret_en  = gv_q | al_fire;            // S0 reads RET and ST for every op; s1 in-use gates the use
    wire [SW-1:0]    ret_addr = ph_q ? gslot_q : al_slot;
    wire             st_en   = gv_q | s3_wr_q | al_fire;
    wire [SW-1:0]    st_addr = ph_q ? gslot_q : s3_wr_q ? s3_slot_q : al_slot;
    wire [STW-1:0]   st_wd   = s3_wr_q ? s3_st_q : al_st;
    wire [RETW-1:0]  ret_rdata;
    wire [STW-1:0]   st_rdata;

    iau2_sram_sp #(.DEPTH(SLOTS), .WIDTH(CMDW), .BANK_D(CMD_BD), .BANK_W(CMD_BW)) u_cmd (
        .clk(clk), .en(cmd_en), .we(wcyc), .addr(cmd_addr), .wdata(al_cmd), .rdata(cr_data));
    iau2_sram_sp #(.DEPTH(SLOTS), .WIDTH(RETW), .BANK_D(RET_BD), .BANK_W(RET_BW)) u_ret (
        .clk(clk), .en(ret_en), .we(wcyc), .addr(ret_addr), .wdata(al_ret), .rdata(ret_rdata));
    iau2_sram_sp #(.DEPTH(SLOTS), .WIDTH(STW), .BANK_D(ST_BD), .BANK_W(ST_BW)) u_st (
        .clk(clk), .en(st_en), .we(wcyc), .addr(st_addr), .wdata(st_wd), .rdata(st_rdata));

    // ---- arb_ord_r and ORDER -----------------------------------------------------------------------------------
    reg            olast_r_q;    // the last ORDER read grant went to the responder (else to the group)
    reg            olast_c_q;    // the last group grant went to ctl
    wire           o_grp = ori_v | orc_v;
    assign orr_gnt = ph_q & orr_v & (~o_grp | ~olast_r_q);
    wire           o_g   = ph_q & o_grp & (~orr_v | olast_r_q);
    assign ori_gnt = o_g & ori_v & (~orc_v | olast_c_q);
    assign orc_gnt = o_g & orc_v & (~ori_v | ~olast_c_q);
    always @(posedge clk)
        if (!rst_n) begin
            olast_r_q <= 1'b0;
            olast_c_q <= 1'b0;
        end else begin
            if (orr_gnt | o_g) olast_r_q <= orr_gnt;
            if (o_g)           olast_c_q <= orc_gnt;
        end
    wire           ord_en   = orr_gnt | o_g | (wcyc & ow_v);
    wire [OAW-1:0] ord_addr = ph_q ? ((orr_addr & {OAW{orr_gnt}}) | (ori_addr & {OAW{ori_gnt}}) |
                                      (orc_addr & {OAW{orc_gnt}})) : ow_addr;
    iau2_sram_sp #(.DEPTH(NQ * POS), .WIDTH(SW), .BANK_D(ORD_BD), .BANK_W(ORD_BW)) u_ord (
        .clk(clk), .en(ord_en), .we(wcyc), .addr(ord_addr), .wdata(ow_slot), .rdata(or_rdata));

    // ---- S1: captured at the end of the S0 read cycle ----------------------------------------------------------
    reg            s1_v_q, s1_inuse_q;
    reg [2:0]      s1_cl_q;
    reg [SW-1:0]   s1_slot_q;
    always @(posedge clk) begin
        s1_v_q     <= rst_n & gv_q;          // gv_q only in read cycles: s1_v_q lives in the write cycle
        s1_cl_q    <= gcl_q;
        s1_slot_q  <= gslot_q;
        s1_inuse_q <= g_inuse;
    end
    // forwarding: the op in S3 this cycle (granted one arbitration cycle earlier) wrote or freed the same slot
    wire           fwd     = s3_slot_q == s1_slot_q;
    wire           fwd_st  = fwd & s3_wr_q;
    wire           fwd_fr  = fwd & s3_free_q;
    wire [STW-1:0] st1     = fwd_st ? s3_st_q : st_rdata;
    wire           inuse1  = s1_inuse_q & ~fwd_fr;

    // ---- S2: captured at the end of the S1 write cycle; the bus lives in the next read cycle -------------------
    reg            s2_v_q, s2_inuse_q;
    reg [2:0]      s2_cl_q;
    reg [SW-1:0]   s2_slot_q;
    reg [RETW-1:0] s2_ret_q;
    reg [STW-1:0]  s2_st_q;
    always @(posedge clk) begin
        s2_v_q     <= rst_n & s1_v_q;
        s2_cl_q    <= s1_cl_q;
        s2_slot_q  <= s1_slot_q;
        s2_inuse_q <= inuse1;
        s2_ret_q   <= ret_rdata;
        s2_st_q    <= st1;
    end
    assign s2_v     = s2_v_q;
    assign s2_cl    = s2_cl_q;
    assign s2_slot  = s2_slot_q;
    assign s2_inuse = s2_inuse_q;
    assign s2_ret   = s2_ret_q;
    assign s2_st    = s2_st_q;

    // the answer of the client named by s2_cl; taken only for a slot in use
    reg           a_wr, a_free;
    reg [STW-1:0] a_stn;
    always @* begin
        a_wr   = 1'b0;
        a_free = 1'b0;
        a_stn  = {STW{1'b0}};
        for (j = 0; j < NCL; j = j + 1)
            if (s2_cl_q == j[2:0]) begin
                a_wr   = s2_wr[j];
                a_free = s2_free[j];
                a_stn  = s2_stn[j*STW +: STW];
            end
    end
    wire live = s2_v_q & s2_inuse_q;
    always @(posedge clk) begin
        s3_wr_q   <= rst_n & live & a_wr;
        s3_free_q <= rst_n & live & a_free;
        s3_slot_q <= s2_slot_q;
        s3_st_q   <= a_wr ? a_stn : s2_st_q;
        s3_core_q <= s2_ret_q[IAU2_RET_BITS +: CW];
    end

    // ---- S3 free event (write cycle) ---------------------------------------------------------------------------
    assign free_v       = s3_free_q;
    assign free_slot    = s3_slot_q;
    assign free_noticed = s3_st_q[STX + IAU2_STX_NOTICED_LSB +: NTW];
    assign free_core    = s3_core_q;
    assign free_pool    = s3_st_q[IAU2_ST_POOL_LSB];
    assign free_qrel    = s3_st_q[IAU2_ST_CB_LSB] & ~s3_st_q[IAU2_ST_NOTICE_LSB];
endmodule
`default_nettype wire
