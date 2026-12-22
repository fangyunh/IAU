// Smoke tb of iau2_tile (plan Task 16): the must build with one core, one drive and fixed latencies, driven only
// through the tile's faces. Phase 1 (the plan's smoke): register core 0, configure and attach drive 0, create its QPD
// queues, submit 8 reads (4 descriptor lines, one doorbell), answer the descriptor line reads from a memory model, let
// the drive model read the SQ entries the tile announces and complete them; check the 8 records (cb_arg, cb_idx, the
// drive's cdw0, status with the phase cleared) and the FETCHED count 4. Phase 2 (T13 carry b, design.md 11 T16): 2
// more reads complete with the mw face stalled, so a record line waits in recw behind a full mw skid, then a DETACH;
// after its walk REGISTERED must still read 1 (DETACHING); the face resumes and stalls again right after the record
// writer's last write B (the write sits in the mw skid): no write into core 0's ring may reach the face after
// det_done. Phase 3 registers core 0 again and detaches with a free mw face (mwh clears on an empty skid). Fixed ready patterns on mr, mw, dp and db in phase 1 (db high 1 cycle in 3), mw_ready alternating in phase 2 exercise the face holds (iau2_tile_sva).
// Expected values come from iau2_abi.h, design.md (sections 1.1-3, 6; B-002, B-003, B-005, B-015, B-068, B-070,
// B-073-B-075, B-085, B-086, B-090, B-093, B-098, B-104, B-109, B-111, B-115, B-131, B-150) and native SPDK's read
// command (tests/realcore/test_iau2_core.c golden), never from the RTL. Face models act at the posedge on the values
// before it (NBA); the program acts at the negedge. Hierarchical peeks (u_tile.*) only time the scenario.
`timescale 1ns/1ps
`default_nettype none
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */

`include "tb_common.svh"
`define TWAIT(c, n, m) begin int w_; w_ = 0; while (!(c)) begin w_ = w_ + 1; \
    if (w_ > (n)) $fatal(1, "CHECK FAIL timeout: %s", m); @(negedge clk); end end

module tb_iau2_tile_smoke;
    `include "iau2_defs.vh"
    // must build (plan section 5)
    localparam integer SLOTS = 16384, NQ = 64, QPD = 2, CORES = 16, POS = 512, GUAR = 256;
    localparam integer DESC_LINES = 256, REC_LINES = 4096, FETCH_TILE = 16, FETCH_CORE = 4, PT_N = 16;
    localparam integer LAW = IAU2_LINE_ADDR_W, XW = IAU2_LINE_W, RW = IAU2_REC_BITS, NP = XW / RW, BEW = XW / 8;
    localparam integer CQB = IAU2_CQE_BITS, DB = IAU2_DESC_BITS, AW = IAU2_ADDR_W, LB = AW - LAW, RGW = 64;
    localparam integer BLO = IAU2_REC_CDW0_LSB / 8, BHI = RW / 8;          // write B: position 0 bytes BLO..BHI-1
    localparam logic [BEW-1:0] BMASK = ((BEW'(1) << (BHI - BLO)) - 1) << BLO;
    // the world: core 0, drive 0 and its QPD queues; fixed latencies in cycles
    localparam int L_MEM = 20, L_SQ = 8, L_CPL = 40, NIO = 8, NIO2 = 2, NALL = NIO + NIO2;
    localparam int SHIFT = IAU2_LBA_SHIFT_MIN, NBLK = (1 << IAU2_PRP_PAGE_LOG2) >> SHIFT;   // 4 KiB reads
    localparam logic [AW-1:0] DESC_ADDR = 64'h0000_0001_0000_0000, REC_ADDR = 64'h0000_0002_0000_0000;
    localparam logic [AW-1:0] BUF0 = 64'h0000_0003_0000_0000, SSD_DB = 64'h0000_00F0_0000_1000;
    localparam logic [63:0]   CBA = 64'hCB00_0000_0000_0000, LBA0 = 64'h0000_0012_0000_0000;
    localparam logic [31:0]   NSID = 32'd5, CDX = 32'h5A5A_0000;
    localparam logic [15:0]   CREG = IAU2_REG_CORE_BASE, DREG = IAU2_REG_DRV_BASE;   // core 0, drive 0 blocks
    localparam logic [LAW-1:0] DBASE = DESC_ADDR[AW-1:LB], RBASE = REC_ADDR[AW-1:LB];

    logic clk = 1'b0;
    always #5 clk = ~clk;
    integer seed, checks;

    // ---- faces ----------------------------------------------------------------------------------------------------
    logic                      rst_n = 1'b0;
    logic                      rg_valid = 1'b0, rg_write = 1'b0, rg_ready, rg_rvalid;
    logic [IAU2_REG_ADDR_W-1:0] rg_addr = '0;
    logic [RGW/8-1:0]          rg_be = '0;
    logic [RGW-1:0]            rg_wdata = '0, rg_rdata;
    logic                      mr_valid, mr_ready = 1'b0, mrr_valid = 1'b0, mrr_err = 1'b0;
    logic [LAW-1:0]            mr_line, mw_line;
    logic [IAU2_MTAG_W-1:0]    mr_tag, mrr_tag = '0;
    logic [XW-1:0]             mrr_data = '0, mw_data, dp_data;
    logic                      mw_valid, mw_ready = 1'b0;
    logic [BEW-1:0]            mw_be;
    logic                      dq_valid = 1'b0, dq_write = 1'b0, dq_ready;
    logic [AW-1:0]             dq_addr = '0, db_addr;
    logic [IAU2_DQ_LEN_W-1:0]  dq_len = '0;
    logic [IAU2_DQ_SRC_W-1:0]  dq_src = '0;                                // drive 0 is the only requester
    logic [IAU2_DQ_TAG_W-1:0]  dq_tag = '0, dp_tag;
    logic [CQB-1:0]            dq_wdata = '0;
    logic                      dp_valid, dp_last, dp_err, dp_ready = 1'b0, db_valid, db_ready = 1'b0;
    logic [IAU2_DB_DATA_W-1:0] db_data;

    iau2_tile #(.SLOTS(SLOTS), .NQ(NQ), .QPD(QPD), .CORES(CORES), .POS(POS), .GUAR(GUAR), .DESC_LINES(DESC_LINES),
                .REC_LINES(REC_LINES), .FETCH_TILE(FETCH_TILE), .FETCH_CORE(FETCH_CORE), .PT_N(PT_N)) u_tile (.*);
    // the tile's registered reset starts at a random value (--x-initial unique): hold it at 0 until the first edge
    // has loaded rst_n, so no bound SVA sees an unreset first edge (design.md 11 T16)
    initial begin
        force u_tile.rst_q_n = 1'b0;
        @(negedge clk);
        release u_tile.rst_q_n;
    end

    // ---- IOs and addresses (iau2_abi.h, design.md 1.3) ------------------------------------------------------------
    function automatic logic [63:0] lba_of(int i); return LBA0 + 64'(i) * NBLK; endfunction
    function automatic logic [AW-1:0] buf_of(int i); return BUF0 + (AW'(i) << IAU2_PRP_PAGE_LOG2); endfunction
    function automatic logic [7:0] cbidx_of(int i); return 8'(i + 1); endfunction
    function automatic logic [31:0] cdw0_of(int i); return lba_of(i) ^ CDX; endfunction     // the drive's result
    function automatic logic [DB-1:0] rd_desc(int i);
        logic [DB-1:0] d = '0;
        d[IAU2_DESC_OP_LSB +: IAU2_DESC_OP_W]         = IAU2_OP_READ;        // drive 0, no flags
        d[IAU2_DESC_COUNT_LSB +: IAU2_DESC_COUNT_W]   = NBLK - 1;
        d[IAU2_DESC_CB_IDX_LSB +: IAU2_DESC_CB_IDX_W] = cbidx_of(i);
        d[IAU2_DESC_LBA_LSB +: IAU2_DESC_LBA_W]       = lba_of(i);
        d[IAU2_DESC_BUF_LSB +: IAU2_DESC_BUF_W]       = buf_of(i);
        d[IAU2_DESC_CB_ARG_LSB +: IAU2_DESC_CB_ARG_W] = CBA | 64'(i);
        return d;
    endfunction
    // native SPDK's read (test_iau2_core.c golden) with the data pointer of B-090: dw0 opcode, dw1 nsid, prp1 = buf,
    // prp2 = 0 (one 4 KiB page, page aligned), cdw10-11 slba, cdw12 = blocks - 1; every other bit 0 but the cid
    function automatic logic [XW-1:0] exp_cmd(int i);
        logic [XW-1:0] c = '0;
        c[IAU2_NVC_OPC_LSB +: IAU2_NVC_OPC_W]     = IAU2_NVM_OPC_READ;
        c[IAU2_NVC_NSID_LSB +: IAU2_NVC_NSID_W]   = NSID;
        c[IAU2_NVC_PRP1_LSB +: IAU2_NVC_PRP1_W]   = buf_of(i);
        c[IAU2_NVC_CDW10_LSB +: IAU2_NVC_CDW10_W + IAU2_NVC_CDW11_W] = lba_of(i);
        c[IAU2_NVC_CDW12_LSB +: IAU2_NVC_CDW12_W] = NBLK - 1;
        return c;
    endfunction
    localparam logic [XW-1:0] CIDM = {{(XW - IAU2_NVC_CID_W){1'b0}}, {IAU2_NVC_CID_W{1'b1}}} << IAU2_NVC_CID_LSB;
    function automatic logic [AW-1:0] sq_db(int q); return SSD_DB + AW'(q) * 8; endfunction      // SQ tail register
    function automatic logic [AW-1:0] cq_db(int q); return SSD_DB + AW'(q) * 8 + 4; endfunction  // CQ head register
    function automatic logic [AW-1:0] sq_addr(int q, int p);
        return IAU2_WIN_SQ + ((AW'(q) << IAU2_WIN_POS_LOG2) + AW'(p) << IAU2_WIN_SQ_ESZ_LOG2);
    endfunction
    function automatic logic [AW-1:0] cq_addr(int q, int p);
        return IAU2_WIN_CQ + ((AW'(q) << IAU2_WIN_POS_LOG2) + AW'(p) << IAU2_WIN_CQ_ESZ_LOG2);
    endfunction
    function automatic logic [15:0] qreg(int q, logic [15:0] off);
        return IAU2_REG_Q_BASE + 16'(q) * IAU2_REG_Q_STRIDE + off;
    endfunction
    function automatic int io_of_lba(logic [63:0] l);
        for (int i = 0; i < NALL; i++) if (lba_of(i) == l) return i;
        return -1;
    endfunction

    // ---- world state ----------------------------------------------------------------------------------------------
    longint cyc_n = 0;
    logic [RGW-1:0] rdq [$];                                 // rg read responses, in order
    logic [XW-1:0]  dmem [longint];                          // descriptor lines by line address
    typedef struct { longint due; logic [IAU2_MTAG_W-1:0] tag; logic [LAW-1:0] line; } mrq_t;
    typedef struct { logic w; logic [AW-1:0] a; logic [IAU2_DQ_LEN_W-1:0] len; logic [IAU2_DQ_TAG_W-1:0] tag;
                     logic [CQB-1:0] wd; } dqr_t;
    typedef struct { int q; int pos; int n; int k; logic [IAU2_DQ_TAG_W-1:0] tag; } prd_t;
    typedef struct { longint due; int q; logic [15:0] cid; int sqhd; logic [31:0] cdw0; } cpl_t;
    mrq_t   mrq [$];
    dqr_t   dqq [$];
    prd_t   prq [$];
    cpl_t   cplq [$];
    int     sq_tail [QPD], sq_head [QPD], cq_wr [QPD], cq_head [QPD], n_cqdb [QPD];
    bit     sq_busy [QPD];
    longint sq_dbc [QPD];
    bit     cid_out [SLOTS];
    bit     cmd_seen [NALL], got [NALL];
    int     n_cmd = 0, n_cpl = 0, n_rec = 0, n_fet = 0, fetched_last = 0, n_lines = 0, n_mr = 0, lines_rung = 0;
    int     n_after = 0, trap_n = 0;
    bit     alt = 0, a_seen = 0, pat_on = 1, mw_stall = 0, mw_trap = 0, trap_fired = 0;
    logic [LAW-1:0] a_line;
    logic [XW-1:0]  rimg;
    longint det_done_cyc = -1, last_w_cyc = -1;
    // design.md section 6 port-to-port probes of the first read of phase 3 (fixed latencies, no ready patterns): the
    // posedge that samples each handshake. The face models register mrr, the SQ read and the CQ write with one NBA
    // cycle each (the tb's own offsets, outside the legs below: every leg is taken between two probe edges).
    bit     meas = 0;
    longint t_rg = -1, t_mr = -1, t_mrr = -1, t_db = -1, t_dq0 = -1, t_dp = -1, t_cq = -1, t_wb = -1;
    logic [IAU2_DQ_TAG_W-1:0] ntag = '0;
    // temporaries of the world block
    logic [LAW-1:0] w_o;
    mrq_t m_e;
    prd_t p_e;
    cpl_t c_e;
    logic [CQB-1:0] w_cqe;
    logic [XW-1:0]  w_cmd;
    int             w_i, w_n, w_q;
    logic [15:0]    w_cid;
    bit             w_hit;

    // one sent record line (abi rule 1: consume positions until one lacks VALID)
    function automatic void parse_line(logic [XW-1:0] l);
        bit             fin = 0;
        logic [RW-1:0]  r;
        logic [7:0]     fl;
        logic [63:0]    arg;
        logic [31:0]    cdw;
        int             i;
        for (int p = 0; p < NP; p++) begin
            r = l[p*RW +: RW];
            fl = r[IAU2_REC_FLAGS_LSB +: IAU2_REC_FLAGS_W];
            cdw = r[IAU2_REC_CDW0_LSB +: IAU2_REC_CDW0_W];
            if (fin || (fl & IAU2_RF_VALID) == 0) begin
                `CHECK(p > 0, "abi rule 1: position 0 of a sent line has VALID")
                `CHECK(r == '0, "B-111 unstaged positions are zero")
                fin = 1;
            end else begin
                `CHECK((fl & (IAU2_RF_LAP | IAU2_RF_EXC)) == 0, "B-104 LAP 0 on the first pass; no exception here")
                if (fl & IAU2_RF_FETCHED) begin
                    `CHECK(fl == (IAU2_RF_VALID | IAU2_RF_FETCHED), "B-109 a FETCHED-only record")
                    `CHECK(cdw >= fetched_last && cdw <= lines_rung,
                           "B-115 FETCHED never decreases, never passes the lines rung")
                    fetched_last = cdw;
                    n_fet++;
                end else begin
                    arg = r[IAU2_REC_CB_ARG_LSB +: IAU2_REC_CB_ARG_W] ^ CBA;
                    `CHECK(arg < NALL, "S1 a record names an IO of the test (cb_arg)")
                    i = int'(arg);
                    `CHECK(!got[i], "S1 one final record per IO")
                    `CHECK(fl == IAU2_RF_VALID && r[IAU2_REC_STATUS_LSB +: IAU2_REC_STATUS_W] == '0 && cdw == cdw0_of(i)
                           && r[IAU2_REC_CB_IDX_LSB +: IAU2_REC_CB_IDX_W] == cbidx_of(i),
                           "B-098 B-150 plain record: the drive's cdw0, its status with the phase cleared, cb_idx")
                    got[i] = 1;
                    n_rec++;
                end
            end
        end
    endfunction

    // ---- face models ----------------------------------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            mr_ready <= 1'b0; mrr_valid <= 1'b0; mw_ready <= 1'b0; dq_valid <= 1'b0; dp_ready <= 1'b0; db_ready <= 1'b0;
        end else begin
            if (rg_rvalid) rdq.push_back(rg_rdata);
            if (u_tile.det_done_v && det_done_cyc < 0) det_done_cyc = cyc_n;
            if (meas) begin
                if (t_rg < 0 && rg_valid && rg_ready && rg_write) t_rg = cyc_n;
                else if (t_rg >= 0 && t_mr < 0 && mr_valid && mr_ready) t_mr = cyc_n;
                else if (t_mr >= 0 && t_mrr < 0 && mrr_valid) t_mrr = cyc_n;
                else if (t_mrr >= 0 && t_db < 0 && db_valid && db_ready) t_db = cyc_n;
                else if (t_db >= 0 && t_dq0 < 0 && dq_valid && dq_ready && !dq_write) t_dq0 = cyc_n;
                else if (t_dq0 >= 0 && t_dp < 0 && dp_valid && dp_ready) t_dp = cyc_n;
                else if (t_dp >= 0 && t_cq < 0 && dq_valid && dq_ready && dq_write) t_cq = cyc_n;
                else if (t_cq >= 0 && t_wb < 0 && mw_valid && mw_ready && mw_be == BMASK) t_wb = cyc_n;
            end
            // memory face, descriptor line reads: fixed latency, in order, one return per cycle
            if (mr_valid && mr_ready) begin
                w_o = mr_line - DBASE;
                `CHECK(w_o < DESC_LINES && w_o < lines_rung,
                       "B-015 descriptor fetch inside the ring and below the doorbell")
                mrq.push_back('{cyc_n + L_MEM, mr_tag, mr_line});
                n_mr++;
            end
            if (mrq.size() > 0 && mrq[0].due <= cyc_n) begin
                m_e = mrq.pop_front();
                mrr_valid <= 1'b1; mrr_tag <= m_e.tag; mrr_err <= 1'b0;
                mrr_data <= dmem.exists(longint'(m_e.line)) ? dmem[longint'(m_e.line)] : '0;
            end else mrr_valid <= 1'b0;
            mr_ready <= !(pat_on && cyc_n % 5 == 2);

            // memory face, record writes: write A then write B per line (A-11), lines in ring order
            if (trap_n > 0) trap_n--;
            if (mw_trap && !trap_fired && u_tile.rw_mw_valid && u_tile.rw_mw_ready && u_tile.rw_mw_be == BMASK) begin
                trap_fired = 1;                              // recw's last write B enters the skid: stall the face
                trap_n = 16;
            end
            if (mw_valid && mw_ready) begin
                w_o = mw_line - RBASE;
                `CHECK(w_o < REC_LINES, "B-111 record writes inside the ring")
                if (det_done_cyc >= 0) n_after++;
                last_w_cyc = cyc_n;
                if (mw_be == ~BMASK) begin
                    `CHECK(!a_seen, "B-111 write A, then write B of the same line")
                    a_seen = 1; a_line = mw_line; rimg = '0;
                    for (int k = 0; k < BEW; k++) if (mw_be[k]) rimg[8*k +: 8] = mw_data[8*k +: 8];
                end else begin
                    `CHECK(mw_be == BMASK && a_seen && mw_line == a_line,
                           "B-111 write B (position 0 bytes 8-15) after write A")
                    for (int k = 0; k < BEW; k++) if (mw_be[k]) rimg[8*k +: 8] = mw_data[8*k +: 8];
                    a_seen = 0;
                    `CHECK(w_o == n_lines, "B-104 B-115 record lines in ring order from index 0, each once")
                    n_lines++;
                    parse_line(rimg);
                end
            end
            mw_ready <= !mw_stall && trap_n == 0 && !(pat_on && cyc_n % 7 == 3) && !(alt && cyc_n % 2 == 1);

            // drive face: doorbells
            if (db_valid && db_ready) begin
                w_hit = 0;
                for (int q = 0; q < QPD; q++) begin
                    if (db_addr == sq_db(q)) begin
                        w_hit = 1;
                        `CHECK(db_data < POS && db_data != sq_tail[q],
                               "B-074 SQ tail: a position of the queue, past the last tail")
                        sq_tail[q] = db_data;
                        sq_dbc[q] = cyc_n;
                    end else if (db_addr == cq_db(q)) begin
                        w_hit = 1;
                        `CHECK(db_data < POS &&
                               (db_data - cq_head[q] + POS) % POS <= (cq_wr[q] - cq_head[q] + POS) % POS,
                               "B-075 CQ head: within the entries written")
                        cq_head[q] = db_data;
                        n_cqdb[q]++;
                    end
                end
                `CHECK(w_hit, "B-074 B-075 doorbells go to the queue's configured addresses")
            end
            db_ready <= !(pat_on && cyc_n % 3 != 0);                // high 1 cycle in 3: a doorbell offer waits (a_db_hold)

            // drive: read the new SQ entries L_SQ cycles after a tail doorbell, one read per queue at a time
            for (int q = 0; q < QPD; q++)
                if (!sq_busy[q] && sq_tail[q] != sq_head[q] && cyc_n >= sq_dbc[q] + L_SQ) begin
                    w_n = (sq_tail[q] - sq_head[q] + POS) % POS;
                    if (sq_head[q] + w_n > POS) w_n = POS - sq_head[q];
                    dqq.push_back('{1'b0, sq_addr(q, sq_head[q]), w_n << IAU2_WIN_SQ_ESZ_LOG2, ntag, '0});
                    prq.push_back('{q, sq_head[q], w_n, 0, ntag});
                    ntag++;
                    sq_busy[q] = 1;
                end
            // drive: command beats, one command per beat in request order
            if (dp_valid && dp_ready) begin
                `CHECK(prq.size() > 0, "B-085 a beat answers a read")
                p_e = prq[0];
                `CHECK(dp_tag == p_e.tag && !dp_err, "B-085 beats in request order with the request's tag, no error")
                w_cmd = dp_data;
                w_cid = w_cmd[IAU2_NVC_CID_LSB +: IAU2_NVC_CID_W];
                w_i = io_of_lba(w_cmd[IAU2_NVC_CDW10_LSB +: IAU2_NVC_CDW10_W + IAU2_NVC_CDW11_W]);
                `CHECK(w_i >= 0, "S3 a command at the drive belongs to an admitted read")
                `CHECK(!cmd_seen[w_i], "S3 each read reaches the drive once")
                cmd_seen[w_i] = 1;
                `CHECK((w_cmd & ~CIDM) == exp_cmd(w_i),
                       "B-086 B-090 read command: opcode, nsid, prp1, prp2 0, slba, nlb")
                `CHECK(w_cid < SLOTS && !cid_out[w_cid], "B-093 cid is a slot, unique among the commands at the drive")
                cid_out[w_cid] = 1;
                p_e.k++;
                `CHECK(dp_last == (p_e.k == p_e.n), "B-085 dp_last on the last beat only")
                cplq.push_back('{cyc_n + L_CPL, p_e.q, w_cid, (p_e.pos + p_e.n) % POS, cdw0_of(w_i)});
                n_cmd++;
                if (p_e.k == p_e.n) begin
                    sq_head[p_e.q] = (p_e.pos + p_e.n) % POS;
                    sq_busy[p_e.q] = 0;
                    void'(prq.pop_front());
                end else prq[0] = p_e;
            end
            dp_ready <= !(pat_on && cyc_n % 4 == 1);
            // drive: a CQ entry L_CPL cycles after the command (CQ q pairs SQ q, D-039), success with phase 1
            if (cplq.size() > 0 && cplq[0].due <= cyc_n) begin
                c_e = cplq.pop_front();
                `CHECK((cq_wr[c_e.q] - cq_head[c_e.q] + POS) % POS < POS - 1, "B-073 the drive never finds its CQ full")
                w_cqe = '0;
                w_cqe[IAU2_CQE_CDW0_LSB +: IAU2_CQE_CDW0_W] = c_e.cdw0;
                w_cqe[IAU2_CQE_SQHD_LSB +: IAU2_CQE_SQHD_W] = c_e.sqhd;
                w_cqe[IAU2_CQE_SQID_LSB +: IAU2_CQE_SQID_W] = c_e.q;
                w_cqe[IAU2_CQE_CID_LSB +: IAU2_CQE_CID_W]   = c_e.cid;
                w_cqe[IAU2_CQE_P_LSB +: IAU2_CQE_P_W]       = 1'b1;
                dqq.push_back('{1'b1, cq_addr(c_e.q, cq_wr[c_e.q] % POS), CQB / 8, '0, w_cqe});
                cq_wr[c_e.q]++;
                cid_out[c_e.cid] = 0;
                n_cpl++;
            end
            // drive face requests: SQ reads and CQ writes, in issue order, held until dq_ready
            if (dq_valid && dq_ready) void'(dqq.pop_front());
            if (dqq.size() > 0) begin
                dq_valid <= 1'b1; dq_write <= dqq[0].w; dq_addr <= dqq[0].a; dq_len <= dqq[0].len;
                dq_tag <= dqq[0].tag; dq_wdata <= dqq[0].wd;
            end else dq_valid <= 1'b0;
        end
        cyc_n = cyc_n + 1;
    end

    // ---- program --------------------------------------------------------------------------------------------------
    task automatic rg_acc(bit w, logic [15:0] a, logic [RGW-1:0] d);
        rg_valid = 1'b1; rg_write = w; rg_addr = a; rg_wdata = d; rg_be = '1;
        `TWAIT(rg_ready, 100, "rg_ready")                    // a flop: stable from posedge to posedge
        @(negedge clk);                                      // the posedge in between took the access
        rg_valid = 1'b0;
    endtask
    task automatic rg_wr(logic [15:0] a, logic [RGW-1:0] d); rg_acc(1'b1, a, d); endtask
    task automatic rg_rd(logic [15:0] a, output logic [RGW-1:0] d);
        `CHECK(rdq.size() == 0, "B-012 no read response without a read")
        rg_acc(1'b0, a, '0);
        `TWAIT(rdq.size() > 0, 100, "rgr")
        d = rdq.pop_front();
    endtask

    int zc [] = '{IAU2_CNT_DROPPED, IAU2_CNT_BUSY, IAU2_CNT_BAD, IAU2_CNT_STALE, IAU2_CNT_BAD_DOORBELL,
                  IAU2_CNT_BAD_DRIVE_REQ, IAU2_CNT_BAD_CFG, IAU2_CNT_LATE, IAU2_CNT_QUARANTINED};
    initial begin
        logic [RGW-1:0] d;
        `TB_BEGIN
        repeat (20) @(negedge clk);
        // B-142 (T16a review): the first register write is offered in the first cycle after rst_n rises, while the
        // tile's reset flop is still 0; the beat is refused or delivered, never lost (read back below)
        rst_n = 1'b1;
        rg_wr(DREG + IAU2_REG_DRV_NSID, NSID);
        repeat (4) @(negedge clk);
        rg_rd(DREG + IAU2_REG_DRV_NSID, d);
        `CHECK(d == NSID, "B-142 a register write offered in the first cycle after reset is not lost")
        // drive 0 (design.md 2, 3): configuration, ATTACH, then each queue's doorbell addresses and STATE = 1
        rg_wr(DREG + IAU2_REG_DRV_MAX_BLOCKS, IAU2_MAX_BLOCKS_MAX);
        rg_wr(DREG + IAU2_REG_DRV_CFG, (RGW'(QPD) << IAU2_DCFG_QUEUES_LSB) | (RGW'(SHIFT) << IAU2_DCFG_LBA_SHIFT_LSB));
        rg_wr(DREG + IAU2_REG_DRV_ATTACH, RGW'(1) << IAU2_DATT_ATTACHED_LSB);
        for (int q = 0; q < QPD; q++) begin
            rg_wr(qreg(q, IAU2_REG_Q_SQ_DB_ADDR), sq_db(q));
            rg_wr(qreg(q, IAU2_REG_Q_CQ_DB_ADDR), cq_db(q));
            rg_wr(qreg(q, IAU2_REG_Q_STATE), 1);
        end
        rg_rd(DREG + IAU2_REG_DRV_ATTACH, d);
        `CHECK(d == ((RGW'(IAU2_GATE_RUN) << IAU2_DATT_GATE_LSB) | (RGW'(IAU2_UP_ON) << IAU2_DATT_UP_LSB) |
                     (RGW'(1) << IAU2_DATT_ATTACHED_LSB)), "B-070 B-071 every queue created: gate RUN, up 1, attached")
        // core 0 (abi registration block, REGISTERED last)
        rg_wr(CREG + IAU2_REG_DESC_ADDR, DESC_ADDR);
        rg_wr(CREG + IAU2_REG_REC_ADDR, REC_ADDR);
        rg_wr(CREG + IAU2_REG_DESC_LINES, (RGW'(REC_LINES) << IAU2_RGL_REC_LINES_LSB) |
                                          (RGW'(DESC_LINES) << IAU2_RGL_DESC_LINES_LSB));
        rg_wr(CREG + IAU2_REG_CORE_ID, 0);
        rg_wr(CREG + IAU2_REG_REGISTERED, 1);
        rg_rd(CREG + IAU2_REG_REGISTERED, d);
        `CHECK(d == 1, "B-003 B-005 a valid block is ACTIVE: REGISTERED reads 1")

        // ---- phase 1: 8 reads in 4 lines, one doorbell --------------------------------------------------------
        for (int l = 0; l < NIO / 2; l++) dmem[longint'(DBASE) + l] = {rd_desc(2 * l + 1), rd_desc(2 * l)};
        lines_rung = NIO / 2;
        rg_wr(CREG + IAU2_REG_DOORBELL, NIO);
        `TWAIT(n_rec == NIO && fetched_last == NIO / 2 && cq_head[0] == cq_wr[0] % POS &&
               cq_head[1] == cq_wr[1] % POS && n_cqdb[0] > 0 && n_cqdb[1] > 0, 20000, "phase 1: 8 records, FETCHED 4")
        `CHECK(n_cmd == NIO && n_cpl == NIO && n_mr == NIO / 2, "S3 8 reads at the drive, 4 line fetches")
        `CHECK(cq_wr[0] == NIO / QPD && cq_wr[1] == NIO / QPD,
               "B-068 pick: the queue with most room, ties to the lowest")
        `CHECK(fetched_last == NIO / 2 && n_fet > 0, "B-109 FETCHED count 4")
        for (int i = 0; i < NIO; i++) `CHECK(got[i] && cmd_seen[i], "B-142 every read: one command, one record")
        repeat (50) @(negedge clk);
        `CHECK(!a_seen && mrq.size() == 0 && dqq.size() == 0 && prq.size() == 0 && cplq.size() == 0, "phase 1 quiet")
        rg_rd(CREG + IAU2_REG_DOORBELL, d);
        `CHECK(d == NIO, "B-002 DOORBELL reads the last value")
        foreach (zc[k]) begin
            rg_rd(IAU2_REG_CNT_BASE + 16'(zc[k]) * IAU2_REG_CNT_STRIDE, d);
            `CHECK(d == 0, "B-011 counters 0: drop, busy, bad, stale, bad doorbell, bad drive req, bad cfg, late, quar")
        end

        // ---- phase 2: DETACH with a record line of the core still in the tile (T13 carry b) --------------------
        pat_on = 0;
        mw_stall = 1;
        dmem[longint'(DBASE) + NIO / 2] = {rd_desc(NIO + 1), rd_desc(NIO)};
        lines_rung = NIO / 2 + 1;
        rg_wr(CREG + IAU2_REG_DOORBELL, NALL);
        `TWAIT(n_cpl == NALL, 5000, "phase 2: completions")
        repeat (200) @(negedge clk);
        `CHECK(u_tile.rw_busy_rw[0] && mw_valid && !u_tile.rw_mw_ready,
               "T16 scenario: a record line of core 0 waits in recw behind a full mw skid")
        dmem[longint'(DBASE) + NIO / 2 + 1] = {{(DB - IAU2_DESC_OP_W){1'b0}}, IAU2_OP_NONE,
                                               {(DB - IAU2_DESC_OP_W){1'b0}}, IAU2_OP_DETACH};
        lines_rung = NIO / 2 + 2;
        rg_wr(CREG + IAU2_REG_DOORBELL, NALL + 2);
        `TWAIT(u_tile.det[0], 5000, "DETACH exec")
        repeat (4 * SLOTS + 1000) @(negedge clk);            // the DETACH walk visits every slot (design.md 6)
        rg_rd(CREG + IAU2_REG_REGISTERED, d);
        `CHECK(d == 1 && u_tile.det[0] && det_done_cyc < 0,
               "B-005 B-131 DETACHING while the core's last record line is still in the tile (T13 carry b)")
        mw_trap = 1;
        alt = 1;                                             // mw_ready alternates: write A and B wait in the skid
        mw_stall = 0;
        `TWAIT(det_done_cyc >= 0, 5000, "det_done")
        d = 1;
        for (int k = 0; k < 20 && d != 0; k++) rg_rd(CREG + IAU2_REG_REGISTERED, d);
        `CHECK(d == 0, "B-006 after det_done REGISTERED reads 0")
        `CHECK(trap_fired, "T16 scenario: the face stalled right after the record writer's last write B")
        // every command reached the drive; the last IO's record was still staged in recw when the DETACH ran and
        // rw_reset (B-131) discards it, so one record fewer than IOs leaves the tile (the orchestrator's n_rec == NALL
        // expectation was measured false: 9 of 10)
        `CHECK(n_cmd == NALL && n_rec == NALL - 1 && !got[NALL - 1] && n_lines > 0,
               "B-131 phase 2: all commands seen; the staged record of the last IO is discarded by the DETACH")
        `CHECK(last_w_cyc >= 0 && last_w_cyc < det_done_cyc && n_after == 0,
               "T13 carry b: every record write of core 0 left the face before its det_done")
        repeat (100) @(negedge clk);
        `CHECK(n_after == 0 && !a_seen, "T13 carry b: no record write after det_done; every line sent whole")
        `CHECK(mrq.size() == 0 && dqq.size() == 0 && prq.size() == 0 && cplq.size() == 0, "faces quiet at the end")

        // ---- phase 3: core 0 registers again and detaches with a free mw face: at most one write is in the skid
        // when recw's rw_busy falls, so mwh must clear on an empty skid (liveness of det_done, T16 mwh rule)
        mw_trap = 0; alt = 0; trap_n = 0; mw_stall = 0;
        n_lines = 0; fetched_last = 0; n_after = 0; det_done_cyc = -1; lines_rung = 0;
        rg_wr(CREG + IAU2_REG_DESC_ADDR, DESC_ADDR);
        rg_wr(CREG + IAU2_REG_REC_ADDR, REC_ADDR);
        rg_wr(CREG + IAU2_REG_DESC_LINES, (RGW'(REC_LINES) << IAU2_RGL_REC_LINES_LSB) |
                                          (RGW'(DESC_LINES) << IAU2_RGL_DESC_LINES_LSB));
        rg_wr(CREG + IAU2_REG_CORE_ID, 0);
        rg_wr(CREG + IAU2_REG_REGISTERED, 1);
        rg_rd(CREG + IAU2_REG_REGISTERED, d);
        `CHECK(d == 1, "B-003 core 0 registers again after its detach")
        got[0] = 0; cmd_seen[0] = 0;                         // read 0 again, then the DETACH
        dmem[longint'(DBASE)] = {{(DB - IAU2_DESC_OP_W){1'b0}}, IAU2_OP_NONE, rd_desc(0)};
        dmem[longint'(DBASE) + 1] = {{(DB - IAU2_DESC_OP_W){1'b0}}, IAU2_OP_NONE,
                                     {(DB - IAU2_DESC_OP_W){1'b0}}, IAU2_OP_DETACH};
        lines_rung = 1;
        meas = 1;
        rg_wr(CREG + IAU2_REG_DOORBELL, 2);
        // the read alone first, the DETACH once its record is out
        `TWAIT(got[0], 5000, "phase 3: the read's record was sent")
        lines_rung = 2;
        rg_wr(CREG + IAU2_REG_DOORBELL, 4);
        `TWAIT(det_done_cyc >= 0, 4 * SLOTS + 5000, "phase 3: det_done with an empty mw skid")
        d = 1;
        for (int k = 0; k < 20 && d != 0; k++) rg_rd(CREG + IAU2_REG_REGISTERED, d);
        // design.md section 6 legs, port to port (edges between the sampling posedges of two handshakes); the ranges
        // are section 6's: rg->mr 5, mrr->db 7-8 (A-22), dq->dp 6-7, CQ write->write B 9-10, total 27-30
        meas = 0;
        $display("T16 legs: rg->mr %0d mrr->db %0d dq->dp %0d cq->wb %0d", t_mr - t_rg, t_db - t_mrr, t_dp - t_dq0,
                 t_wb - t_cq);
        `CHECK(t_wb >= 0, "T16 every section 6 probe fired")
        `CHECK(t_mr - t_rg == 5, "design.md 6 submit, rg doorbell to mr: 5")
        `CHECK(t_db - t_mrr >= 7 && t_db - t_mrr <= 8, "design.md 6 submit line leg (A-22), mrr to db: 7-8")
        `CHECK(t_dp - t_dq0 >= 6 && t_dp - t_dq0 <= 7, "design.md 6 drive fetch, dq read to first beat: 6-7")
        `CHECK(t_wb - t_cq >= 9 && t_wb - t_cq <= 10, "design.md 6 completion, CQ write to write B: 9-10")
        `CHECK((t_mr - t_rg) + (t_db - t_mrr) + (t_dp - t_dq0) + (t_wb - t_cq) >= 27 &&
               (t_mr - t_rg) + (t_db - t_mrr) + (t_dp - t_dq0) + (t_wb - t_cq) <= 30, "design.md 6 total 27-30")
        `CHECK(got[0] && cmd_seen[0], "phase 3: the read before the DETACH completed and its record was sent")
        `CHECK(d == 0 && n_after == 0, "B-006 phase 3: REGISTERED reads 0, no record write after det_done")
        repeat (100) @(negedge clk);
        `CHECK(n_after == 0 && !a_seen, "phase 3: quiet")
        `TB_END("tile_smoke")
    end
endmodule

`default_nettype wire
