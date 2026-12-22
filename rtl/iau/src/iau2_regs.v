`default_nettype none
// Core face registers (plan Task 6; spec 3a step 1, 3e registers; design.md sections 1.2, 2, 3; B-001..B-012).
// One access per cycle from the rg crossing buffer: a read answers on rgr one cycle later, a write acts at its edge
// and its event (reg_evt, db_evt, att_v, qst_v) is a registered pulse one cycle later. Value words take the write
// by bytes (rg_be merged into the current value); command words (REGISTERED, ATTACH, STATE, CTRL) act on the written
// bytes; a write with no byte enabled does nothing. rg_ready drops for the one cycle an ATTACH or STATE event is
// presented, so the next access sees qtable's updated drv_att and q_state. Core block FSM per core: FREE, REFUSED,
// ACTIVE, DETACHING (design.md section 2 table). Configuration words are data flops (not reset); a word read before
// it was written is undefined, as a memory word. Each word merges a write with its own stored value (no read mux on
// the write path). A counter registers its pulses first (in2reg ends at a flop), then adds one 0..3 delta (the
// quarantined gauge -1..2): a counter lags its events by one more cycle (design.md section 11, T6 counters).
module iau2_regs #(
    parameter integer CORES      = 16,
    parameter integer NQ         = 64,
    parameter integer QPD        = 2,
    parameter integer DESC_LINES = 256,
    parameter integer REC_LINES  = 4096,
    parameter integer NDRIVE     = NQ / QPD,                          // derived, never set
    parameter integer CW         = (CORES > 1) ? $clog2(CORES) : 1,   // derived, never set
    parameter integer DW         = (NDRIVE > 1) ? $clog2(NDRIVE) : 1, // derived, never set
    parameter integer QW         = (NQ > 1) ? $clog2(NQ) : 1          // derived, never set
) (
    clk,
    rst_n,
    rg_valid,
    rg_write,
    rg_addr,
    rg_be,
    rg_wdata,
    rg_ready,
    rgr_valid,
    rgr_data,
    core_act,
    core_desc_line,
    core_rec_line,
    reg_evt_v,
    reg_evt_core,
    db_evt_v,
    db_evt_core,
    db_evt_cnt,
    drop_req,
    det_taken_v,
    det_taken_core,
    det_done_v,
    det_done_core,
    rd_err_v,
    rd_err_core,
    drv_nsid,
    drv_shift,
    drv_maxb,
    drv_queues,
    att_v,
    att_drive,
    qst_v,
    qst_q,
    qst_create,
    q_state,
    drv_att,
    drv_up,
    drv_gate,
    dba_q,
    dba_sq,
    dba_cq,
    tick_cyc,
    hold_cyc,
    cnt_inc,
    q_inc,
    q_dec,
    shut
);
    `include "iau2_defs.vh"
    localparam integer LW  = IAU2_LINE_ADDR_W, SHW = IAU2_DCFG_LBA_SHIFT_W, MBW = IAU2_DMAXB_MAX_BLOCKS_W;
    localparam integer QNW = IAU2_DCFG_QUEUES_W, NSW = IAU2_NVC_NSID_W, UPW = IAU2_DATT_UP_W, GTW = IAU2_DATT_GATE_W;
    input  wire                 clk;
    input  wire                 rst_n;
    input  wire                 rg_valid;
    input  wire                 rg_write;
    input  wire [15:0]          rg_addr;
    input  wire [7:0]           rg_be;
    input  wire [63:0]          rg_wdata;
    output wire                 rg_ready;
    output wire                 rgr_valid;
    output wire [63:0]          rgr_data;
    output wire [CORES-1:0]     core_act;
    output wire [CORES*LW-1:0]  core_desc_line;
    output wire [CORES*LW-1:0]  core_rec_line;
    output wire                 reg_evt_v;
    output wire [CW-1:0]        reg_evt_core;
    output wire                 db_evt_v;
    output wire [CW-1:0]        db_evt_core;
    output wire [63:0]          db_evt_cnt;
    output wire [CORES-1:0]     drop_req;
    input  wire                 det_taken_v;
    input  wire [CW-1:0]        det_taken_core;
    input  wire                 det_done_v;
    input  wire [CW-1:0]        det_done_core;
    input  wire                 rd_err_v;
    input  wire [CW-1:0]        rd_err_core;
    output wire [NDRIVE*NSW-1:0] drv_nsid;
    output wire [NDRIVE*SHW-1:0] drv_shift;
    output wire [NDRIVE*MBW-1:0] drv_maxb;
    output wire [NDRIVE*QNW-1:0] drv_queues;
    output wire                 att_v;
    output wire [DW-1:0]        att_drive;
    output wire                 qst_v;
    output wire [QW-1:0]        qst_q;
    output wire                 qst_create;
    input  wire [NQ-1:0]        q_state;
    input  wire [NDRIVE-1:0]    drv_att;
    input  wire [NDRIVE*UPW-1:0] drv_up;
    input  wire [NDRIVE*GTW-1:0] drv_gate;
    input  wire [QW-1:0]        dba_q;
    output wire [63:0]          dba_sq;
    output wire [63:0]          dba_cq;
    output wire [IAU2_TICK_W-1:0] tick_cyc;
    output wire [IAU2_HOLD_W-1:0] hold_cyc;
    input  wire [IAU2_CNT_N-1:0]  cnt_inc;   // IAU2_CNT_N pulses, bit i = counter i
    input  wire                 q_inc;
    input  wire                 q_dec;
    input  wire                 shut;

    localparam [1:0] ST_FREE = 2'd0, ST_REFUSED = 2'd1, ST_ACTIVE = 2'd2, ST_DETACHING = 2'd3;
    localparam integer LB  = 64 - LW;           // byte-offset bits of a line address
    localparam integer CSH = $clog2(IAU2_REG_STRIDE);
    localparam integer DSH = $clog2(IAU2_REG_DRV_STRIDE);
    localparam integer QSH = $clog2(IAU2_REG_Q_STRIDE);
    localparam integer KSH = $clog2(IAU2_REG_CNT_STRIDE);
    localparam [15:0]  C_SPAN = IAU2_REG_DRV_BASE - IAU2_REG_CORE_BASE;
    localparam [15:0]  D_SPAN = IAU2_REG_Q_BASE - IAU2_REG_DRV_BASE;
    localparam [15:0]  Q_SPAN = IAU2_REG_TILE_BASE - IAU2_REG_Q_BASE;
    localparam integer SHL = IAU2_DCFG_LBA_SHIFT_LSB, QNL = IAU2_DCFG_QUEUES_LSB;
    localparam integer QPL = $clog2(QPD);                     // QPD is a power of two: queue -> drive is a shift, index a mask

    // ---- access decode (bits 2:0 of the byte address ignored) ----
    reg         rdy_q;
    wire        acc = rg_valid & rdy_q;
    wire        wr  = acc & rg_write & (|rg_be);
    wire [15:0] a   = {rg_addr[15:3], 3'b000};
    wire [15:0] co  = a - IAU2_REG_CORE_BASE;
    wire [15:0] dof = a - IAU2_REG_DRV_BASE;
    wire [15:0] qo  = a - IAU2_REG_Q_BASE;
    wire [15:0] ko  = a - IAU2_REG_CNT_BASE;
    wire [31:0] cn  = {16'd0, co >> CSH};
    wire [31:0] dn  = {16'd0, dof >> DSH};
    wire [31:0] qidx = {16'd0, qo >> QSH};
    wire [31:0] kn  = {16'd0, ko >> KSH};
    wire [15:0] coff = co & (IAU2_REG_STRIDE - 16'd1);
    wire [15:0] doff = dof & (IAU2_REG_DRV_STRIDE - 16'd1);
    wire [15:0] qoff = qo & (IAU2_REG_Q_STRIDE - 16'd1);
    wire        c_hit = (co < C_SPAN) & (cn < CORES);
    wire        d_hit = (dof < D_SPAN) & (dn < NDRIVE);
    wire        q_hit = (qo < Q_SPAN) & (qidx < NQ);
    wire        k_hit = kn < IAU2_CNT_N;
    wire [CW-1:0] ci = cn[CW-1:0];
    wire [DW-1:0] di = dn[DW-1:0];
    wire [QW-1:0] qi = qidx[QW-1:0];
    wire [63:0] bem;
    genvar g;
    generate for (g = 0; g < 8; g = g + 1) begin : g_bem
        assign bem[8*g +: 8] = {8{rg_be[g]}};
    end endgenerate
    reg  [63:0] rd_word;                                      // current value of the addressed word (rgr only)
    wire [63:0] wdm = rg_wdata & bem;                         // a value word x after the write: x & ~bem | wdm
    wire        reg_nz = |wdm;                                // REGISTERED: a nonzero value written
    wire        bit0 = rg_be[0] & rg_wdata[0];                // ATTACH, CTRL: bit 0 written as 1

    // ---- per-core blocks ----
    wire [CORES*64-1:0] desc_all, rec_all, db_all;
    wire [CORES*32-1:0] dl_all, rl_all, id_all;
    wire [2*CORES-1:0]  st_all;
    wire [CORES-1:0]    acc_all, rbad_all, dbw_all, wdrop_all, edrop_all;
    genvar i;
    generate for (i = 0; i < CORES; i = i + 1) begin : g_core
        reg  [63:0] desc_q, rec_q, db_q;
        reg  [31:0] dl_q, rl_q, id_q;
        reg  [1:0]  st_q, st_d;
        reg         drop_q;
        reg  [63:0] lw;                                       // LINES word in its IAU2_RGL layout
        wire [63:0] lwm = (lw & ~bem | wdm);
        wire [63:0] idm = ({32'd0, id_q} & ~bem | wdm);
        wire        unused_c = &{1'b0, idm[63:32]};           // merged words wider than their fields
        wire        wsel  = wr & c_hit & (ci == i);
        wire        regw  = wsel & (coff == IAU2_REG_REGISTERED);
        wire        taken = det_taken_v & (det_taken_core == i);
        wire        fin   = det_done_v & (det_done_core == i);
        wire        act   = st_q == ST_ACTIVE;
        wire        open_ = (st_q == ST_FREE) | (st_q == ST_REFUSED);
        // validation of section 2 (block i < CORES, so id = i also refuses an id at or above CORES)
        wire        ok = (id_q == i) & (dl_q == DESC_LINES) & (rl_q == REC_LINES) & (|desc_q) & (|rec_q) &
                         (desc_q[LB-1:0] == {LB{1'b0}}) & (rec_q[LB-1:0] == {LB{1'b0}});
        assign acc_all[i]   = regw & reg_nz & (st_q == ST_FREE) & ok;
        assign rbad_all[i]  = regw & reg_nz & (st_q != ST_FREE);
        assign dbw_all[i]   = wsel & (coff == IAU2_REG_DOORBELL) & act & ~taken;
        assign wdrop_all[i] = regw & ~reg_nz & act & ~drop_q;
        assign edrop_all[i] = rd_err_v & (rd_err_core == i) & act & ~drop_q & ~wdrop_all[i];

        always @* begin
            lw = 64'd0;
            lw[IAU2_RGL_DESC_LINES_LSB +: IAU2_RGL_DESC_LINES_W] = dl_q;
            lw[IAU2_RGL_REC_LINES_LSB +: IAU2_RGL_REC_LINES_W]   = rl_q;
        end
        always @* begin
            st_d = st_q;
            case (st_q)
                ST_FREE:      if (regw & reg_nz) st_d = ok ? ST_ACTIVE : ST_REFUSED;
                ST_REFUSED:   if (regw & ~reg_nz) st_d = ST_FREE;
                ST_ACTIVE:    if (taken) st_d = ST_DETACHING;
                ST_DETACHING: if (fin) st_d = ST_FREE;
                default:      st_d = ST_FREE;
            endcase
        end
        always @(posedge clk) begin
            if (!rst_n) begin
                st_q   <= ST_FREE;
                drop_q <= 1'b0;
            end else begin
                st_q   <= st_d;
                drop_q <= act & ~taken & (drop_q | wdrop_all[i] | edrop_all[i]);
            end
        end
        always @(posedge clk) begin
            if (wsel & open_) begin
                if (coff == IAU2_REG_DESC_ADDR)  desc_q <= (desc_q & ~bem | wdm);
                if (coff == IAU2_REG_REC_ADDR)   rec_q  <= (rec_q & ~bem | wdm);
                if (coff == IAU2_REG_DESC_LINES) begin
                    dl_q <= lwm[IAU2_RGL_DESC_LINES_LSB +: IAU2_RGL_DESC_LINES_W];
                    rl_q <= lwm[IAU2_RGL_REC_LINES_LSB +: IAU2_RGL_REC_LINES_W];
                end
                if (coff == IAU2_REG_CORE_ID)    id_q <= idm[31:0];
            end
            if (acc_all[i])      db_q <= 64'd0;   // the doorbell counts from 0 at each registration
            else if (dbw_all[i]) db_q <= (db_q & ~bem | wdm);
        end
        assign desc_all[64*i +: 64] = desc_q;
        assign rec_all[64*i +: 64]  = rec_q;
        assign db_all[64*i +: 64]   = db_q;
        assign dl_all[32*i +: 32]   = dl_q;
        assign rl_all[32*i +: 32]   = rl_q;
        assign id_all[32*i +: 32]   = id_q;
        assign st_all[2*i +: 2]     = st_q;
        assign core_act[i]          = act;
        assign drop_req[i]          = drop_q;
        assign core_desc_line[LW*i +: LW] = desc_q[63:LB];
        assign core_rec_line[LW*i +: LW]  = rec_q[63:LB];
    end endgenerate

    // ---- drives: configuration writable while not attached; ATTACH validates (B-008) ----
    wire [NDRIVE-1:0] dok_all;
    generate for (i = 0; i < NDRIVE; i = i + 1) begin : g_drv
        reg [NSW-1:0]  nsid_q;
        reg [MBW-1:0] maxb_q;
        reg [SHW-1:0] shift_q;
        reg [QNW-1:0] qcfg_q;
        wire wsel = wr & d_hit & (di == i) & ~drv_att[i];
        wire [31:0] qcfg32 = {{(32 - QNW){1'b0}}, qcfg_q};
        wire [31:0] mb32 = {{(32 - MBW){1'b0}}, maxb_q};
        wire [31:0] sh32 = {{(32 - SHW){1'b0}}, shift_q};
        reg  [63:0] mbw, cfw;                                 // MAX_BLOCKS and CFG words in their layouts
        always @* begin
            mbw = 64'd0;
            mbw[IAU2_DMAXB_MAX_BLOCKS_LSB +: MBW] = maxb_q;
            cfw = 64'd0;
            cfw[SHL +: SHW] = shift_q;
            cfw[QNL +: QNW] = qcfg_q;
        end
        wire [63:0] nm = ({{(64 - NSW){1'b0}}, nsid_q} & ~bem | wdm);
        wire [63:0] mm = (mbw & ~bem | wdm);
        wire [63:0] cm = (cfw & ~bem | wdm);
        wire        unused_d = &{1'b0, nm[63:NSW], mm, cm};
        always @(posedge clk) begin
            if (wsel & (doff == IAU2_REG_DRV_NSID))       nsid_q <= nm[NSW-1:0];
            if (wsel & (doff == IAU2_REG_DRV_MAX_BLOCKS)) maxb_q <= mm[IAU2_DMAXB_MAX_BLOCKS_LSB +: MBW];
            if (wsel & (doff == IAU2_REG_DRV_CFG)) begin
                shift_q <= cm[SHL +: SHW];
                qcfg_q    <= cm[QNL +: QNW];
            end
        end
        assign dok_all[i] = (qcfg32 != 32'd0) & (qcfg32 <= QPD) & (mb32 != 32'd0) & (mb32 <= IAU2_MAX_BLOCKS_MAX) &
                            (sh32 >= IAU2_LBA_SHIFT_MIN) & (sh32 <= IAU2_LBA_SHIFT_MAX);
        assign drv_nsid[NSW*i +: NSW]   = nsid_q;
        assign drv_maxb[MBW*i +: MBW]   = maxb_q;
        assign drv_shift[SHW*i +: SHW]  = shift_q;
        assign drv_queues[QNW*i +: QNW] = qcfg_q;
    end endgenerate
    wire attw  = wr & d_hit & (doff == IAU2_REG_DRV_ATTACH) & bit0;
    wire att_d = attw & ~drv_att[di] & dok_all[di];

    // ---- queues: doorbell addresses writable while STATE = 0; STATE changes are events (B-009) ----
    wire [127:0] qa_r0, qa_r1;                                // {CQ, SQ} of the addressed queue, of dba_q
    wire         qa_sq = q_hit & (qoff == IAU2_REG_Q_SQ_DB_ADDR);
    wire         qa_cq = q_hit & (qoff == IAU2_REG_Q_CQ_DB_ADDR);
    iau2_rf #(.DEPTH(NQ), .WIDTH(128), .NR(2)) u_qaddr (
        .clk(clk), .we(wr & (qa_sq | qa_cq) & ~q_state[qi]), .waddr(qi),
        .wdata(qa_sq ? {qa_r0[127:64], (qa_r0[63:0] & ~bem | wdm)} : {(qa_r0[127:64] & ~bem | wdm), qa_r0[63:0]}),
        .raddr({dba_q, qi}), .rdata({qa_r1, qa_r0}));
    assign dba_sq = qa_r1[63:0];
    assign dba_cq = qa_r1[127:64];
    wire [31:0]  qd   = qidx >> QPL;                          // the queue's drive and its index in the drive
    wire [31:0]  qx   = qidx & (QPD - 1);
    wire [DW-1:0] qdi = qd[DW-1:0];
    wire          unused = &{1'b0, rg_addr[2:0], qd[31:DW]};   // byte bits of a word address; drive index fits DW
    wire         stw  = wr & q_hit & (qoff == IAU2_REG_Q_STATE) & rg_be[0] & (rg_wdata[0] != q_state[qi]);
    wire         q_ok = drv_att[qdi] & (qx < {{(32 - QNW){1'b0}}, drv_queues[QNW*qdi +: QNW]});
    wire         qst_d = stw & q_ok;

    // ---- tile settings, CTRL, counters (B-010, B-011) ----
    reg  [IAU2_TICK_W-1:0] tick_q;
    reg  [IAU2_HOLD_W-1:0] hold_q;
    wire        clr   = wr & (a == IAU2_REG_CTRL) & bit0;
    wire        bad   = (|rbad_all) | (attw & ~att_d) | (stw & ~q_ok);
    wire [1:0]  ndrop = {1'b0, |wdrop_all} + {1'b0, |edrop_all};
    wire [63:0] tkm = ({{(64-IAU2_TICK_W){1'b0}}, tick_q} & ~bem | wdm);
    wire [63:0] hdm = ({{(64-IAU2_HOLD_W){1'b0}}, hold_q} & ~bem | wdm);
    wire        unused_t = &{1'b0, tkm[63:IAU2_TICK_W], hdm[63:IAU2_HOLD_W]};
    always @(posedge clk) begin
        if (!rst_n) begin
            tick_q <= {IAU2_TICK_W{1'b0}};
            hold_q <= {IAU2_HOLD_W{1'b0}};
        end else begin
            if (wr & (a == IAU2_REG_TICK_CYC)) tick_q <= tkm[IAU2_TICK_W-1:0];
            if (wr & (a == IAU2_REG_HOLD_CYC)) hold_q <= hdm[IAU2_HOLD_W-1:0];
        end
    end
    wire [IAU2_CNT_N*32-1:0] cnt_all;
    reg p_clr, p_clr_d;                                       // pulses are registered first: in2reg ends at a flop
    always @(posedge clk) begin
        p_clr   <= rst_n & clr;
        p_clr_d <= rst_n & p_clr;                             // the clear, one cycle later, for the high halves
    end
    generate for (i = 0; i < IAU2_CNT_N; i = i + 1) begin : g_cnt
        localparam GAUGE = (i == IAU2_CNT_QUARANTINED);       // gauge: never cleared, delta -1..2
        // 32-bit counter as two 16-bit halves: the low half adds the delta, its carry (-1, 0, +1) is registered and
        // added to the high half one cycle later (a read in that cycle after a 16-bit wrap sees the old high half)
        reg  [15:0] c_lo, c_hi;
        reg  [1:0]  p_inc;                                    // count: 0..3 events; gauge: 0..2 increments
        reg         p_dec;                                    // gauge only
        reg  [1:0]  p_adj;                                    // carry into the high half: 00, 01 = +1, 11 = -1
        wire [1:0]  own = (i == IAU2_CNT_CORES_DROPPED) ? ndrop : (i == IAU2_CNT_BAD_CFG) ? {1'b0, bad} : 2'd0;
        wire [1:0]  inc = GAUGE ? ({1'b0, cnt_inc[i]} + {1'b0, q_inc}) : ({1'b0, cnt_inc[i]} + own);
        wire [2:0]  dl  = {1'b0, p_inc} - {2'b00, p_dec};
        wire [16:0] d17 = GAUGE ? {{14{dl[2]}}, dl} : {15'd0, p_inc};
        wire [16:0] sum = {1'b0, (GAUGE || !p_clr) ? c_lo : 16'd0} + d17;
        wire        neg = GAUGE & dl[2];
        wire [1:0]  adj = neg ? (sum[16] ? 2'b11 : 2'b00) : {1'b0, sum[16]};
        always @(posedge clk) begin
            if (!rst_n) begin
                c_lo  <= 16'd0;
                c_hi  <= 16'd0;
                p_inc <= 2'd0;
                p_dec <= 1'b0;
                p_adj <= 2'd0;
            end else begin
                p_inc <= inc;
                p_dec <= GAUGE & q_dec;
                c_lo  <= sum[15:0];
                p_adj <= adj;
                c_hi  <= ((GAUGE || !p_clr_d) ? c_hi : 16'd0) + {{14{p_adj[1]}}, p_adj};
            end
        end
        assign cnt_all[32*i +: 32] = {c_hi, c_lo};
    end endgenerate

    // ---- read mux ----
    always @* begin
        rd_word = 64'd0;
        if (c_hit) begin
            case (coff)
                IAU2_REG_DESC_ADDR:  rd_word = desc_all[64*ci +: 64];
                IAU2_REG_REC_ADDR:   rd_word = rec_all[64*ci +: 64];
                IAU2_REG_DESC_LINES: begin
                    rd_word[IAU2_RGL_DESC_LINES_LSB +: IAU2_RGL_DESC_LINES_W] = dl_all[32*ci +: 32];
                    rd_word[IAU2_RGL_REC_LINES_LSB +: IAU2_RGL_REC_LINES_W]   = rl_all[32*ci +: 32];
                end
                IAU2_REG_CORE_ID:    rd_word[31:0] = id_all[32*ci +: 32];
                IAU2_REG_DOORBELL:   rd_word = db_all[64*ci +: 64];
                IAU2_REG_REGISTERED: rd_word[0] = st_all[2*ci +: 2] != ST_FREE;
                default: ;
            endcase
        end else if (d_hit) begin
            case (doff)
                IAU2_REG_DRV_NSID:       rd_word[NSW-1:0] = drv_nsid[NSW*di +: NSW];
                IAU2_REG_DRV_MAX_BLOCKS: rd_word[IAU2_DMAXB_MAX_BLOCKS_LSB +: MBW] = drv_maxb[MBW*di +: MBW];
                IAU2_REG_DRV_CFG: begin
                    rd_word[SHL +: SHW] = drv_shift[SHW*di +: SHW];
                    rd_word[QNL +: QNW] = drv_queues[QNW*di +: QNW];
                end
                default: begin                                // ATTACH
                    rd_word[IAU2_DATT_ATTACHED_LSB] = drv_att[di];
                    rd_word[IAU2_DATT_UP_LSB +: UPW]     = drv_up[UPW*di +: UPW];
                    rd_word[IAU2_DATT_GATE_LSB +: GTW] = drv_gate[GTW*di +: GTW];
                end
            endcase
        end else if (q_hit) begin
            if (qa_sq)                            rd_word = qa_r0[63:0];
            else if (qa_cq)                       rd_word = qa_r0[127:64];
            else if (qoff == IAU2_REG_Q_STATE)    rd_word[0] = q_state[qi];
        end else if (a == IAU2_REG_TICK_CYC)      rd_word[IAU2_TICK_W-1:0] = tick_q;
        else if (a == IAU2_REG_HOLD_CYC)          rd_word[IAU2_HOLD_W-1:0] = hold_q;
        else if (a == IAU2_REG_CTRL)              rd_word[IAU2_CTRL_SHUT_LSB] = shut;
        else if (k_hit)                           rd_word[31:0] = cnt_all[32*kn[$clog2(IAU2_CNT_N)-1:0] +: 32];
    end

    // ---- registered outputs: events, read response, ready ----
    reg            rgr_v_q, reg_v_q, db_v_q, att_v_q, qst_v_q, qst_c_q;
    reg [63:0]     rgr_d_q, db_cnt_q;
    reg [CW-1:0]   reg_c_q, db_c_q;
    reg [DW-1:0]   att_d_q;
    reg [QW-1:0]   qst_q_q;
    always @(posedge clk) begin
        if (!rst_n) begin
            rdy_q   <= 1'b0;
            rgr_v_q <= 1'b0;
            reg_v_q <= 1'b0;
            db_v_q  <= 1'b0;
            att_v_q <= 1'b0;
            qst_v_q <= 1'b0;
        end else begin
            rdy_q   <= ~(att_d | qst_d);
            rgr_v_q <= acc & ~rg_write;
            reg_v_q <= |acc_all;
            db_v_q  <= |dbw_all;
            att_v_q <= att_d;
            qst_v_q <= qst_d;
        end
    end
    always @(posedge clk) begin
        if (acc & ~rg_write) rgr_d_q <= rd_word;
        reg_c_q  <= ci;
        db_c_q   <= ci;
        db_cnt_q <= (db_all[64*ci +: 64] & ~bem | wdm);
        att_d_q  <= di;
        qst_q_q  <= qi;
        qst_c_q  <= rg_wdata[0];
    end

    assign rg_ready     = rdy_q;
    assign rgr_valid    = rgr_v_q;
    assign rgr_data     = rgr_d_q;
    assign reg_evt_v    = reg_v_q;
    assign reg_evt_core = reg_c_q;
    assign db_evt_v     = db_v_q;
    assign db_evt_core  = db_c_q;
    assign db_evt_cnt   = db_cnt_q;
    assign att_v        = att_v_q;
    assign att_drive    = att_d_q;
    assign qst_v        = qst_v_q;
    assign qst_q        = qst_q_q;
    assign qst_create   = qst_c_q;
    assign tick_cyc     = tick_q;
    assign hold_cyc     = hold_q;
endmodule
`default_nettype wire
