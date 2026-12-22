// Unit tb of iau2_regs (plan Task 6): must (16 cores, 64 queues) and small (2 cores, 2 queues) builds side by side.
// A reference model of design.md sections 2 and 3, written from the text (literal map addresses), predicts every
// output each cycle: rgr data one cycle after a read, events one cycle after a write, core_act, drop_req, the
// configuration outputs, rg_ready and the doorbell address lookup. Neighbours are tb models: qtable (attached and
// queue STATE from att_v / qst_v, applied at the edge), intake (takes a drop request or a DETACH: det_taken),
// ctl (det_done some cycles later), fetch (descriptor-line read errors) and the counter pulse sources.
// Directed phases cover the task's test list with literal expectations; a random phase follows.
`timescale 1ns/1ps
`default_nettype none
// The reference model mixes map addresses, ints and port widths freely (tb code only).
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */

`include "tb_common.svh"

module regs_chk #(
    parameter integer CORES = 16,
    parameter integer NQ    = 64,
    parameter integer QPD   = 2,
    parameter integer DL    = 256,
    parameter integer RL    = 4096,
    parameter integer NRAND = 4000
) (
    input logic clk
);
    `include "iau2_defs.vh"
    localparam integer ND = NQ / QPD;
    localparam integer CW = (CORES > 1) ? $clog2(CORES) : 1;
    localparam integer DW = (ND > 1) ? $clog2(ND) : 1;
    localparam integer QW = (NQ > 1) ? $clog2(NQ) : 1;
    localparam int FREE = 0, REFUSED = 1, ACTIVE = 2, DETACHING = 3;
    localparam int C_BUSY = 1, C_QUAR = 5, C_DROP = 7, C_CFG = 11;   // counter indexes (design.md section 2)

    logic done;
    integer checks;
    int unsigned nrand;   // random ops run; the top checks nrand == NRAND

    // DUT ports
    logic             rst_n, rg_valid, rg_write, rg_ready, rgr_valid;
    logic [15:0]      rg_addr;
    logic [7:0]       rg_be;
    logic [63:0]      rg_wdata, rgr_data, db_evt_cnt, dba_sq, dba_cq;
    logic [CORES-1:0] core_act, drop_req;
    logic [CORES*58-1:0] core_desc_line, core_rec_line;
    logic             reg_evt_v, db_evt_v, det_taken_v, det_done_v, rd_err_v, att_v, qst_v, qst_create;
    logic [CW-1:0]    reg_evt_core, db_evt_core, det_taken_core, det_done_core, rd_err_core;
    logic [ND*32-1:0] drv_nsid;
    logic [ND*5-1:0]  drv_shift;
    logic [ND*17-1:0] drv_maxb;
    logic [ND*2-1:0]  drv_queues, drv_up, drv_gate;
    logic [DW-1:0]    att_drive;
    logic [QW-1:0]    qst_q, dba_q;
    logic [NQ-1:0]    q_state;
    logic [ND-1:0]    drv_att;
    logic [IAU2_TICK_W-1:0] tick_cyc;
    logic [IAU2_HOLD_W-1:0] hold_cyc;
    logic [11:0]      cnt_inc;
    logic             q_inc, q_dec, shut;

    iau2_regs #(.CORES(CORES), .NQ(NQ), .QPD(QPD), .DESC_LINES(DL), .REC_LINES(RL)) dut (.*);

    // ---- reference model (state during the current cycle) ----
    typedef struct {
        bit        w;
        bit [15:0] a;
        bit [7:0]  be;
        bit [63:0] d;
        int        gap;
    } req_t;
    req_t reqq[$], cur;
    bit   pres;

    bit [63:0] m_desc[CORES], m_rec[CORES], m_db[CORES];
    bit [31:0] m_dl[CORES], m_rl[CORES], m_id[CORES];
    bit        m_db_def[CORES], m_drop[CORES];
    int        m_st[CORES], dn_cnt[CORES];
    bit [31:0] m_nsid[ND];
    bit [16:0] m_maxb[ND];
    bit [4:0]  m_shift[ND];
    bit [1:0]  m_qn[ND], m_up[ND], m_gate[ND];
    bit        m_att[ND];
    bit        m_qs[NQ];
    bit [63:0] m_sq[NQ], m_cq[NQ];
    bit [IAU2_TICK_W-1:0] m_tick;
    bit [31:0] m_cnt[12];
    // counters lag their events: the DUT registers the pulses, then adds (design.md section 11, T6 counters); an event
    // of cycle t is in a read answered from cycle t+2 on. p_* hold the previous cycle's pulses, m_cnt applies them.
    bit        p_clr;
    int        p_inc[12], p_dec;
    int        sim_dw = -1;   // directed: a DETACH of this core is taken in the cycle its REGISTERED := 0 write is accepted
    bit [IAU2_HOLD_W-1:0] m_hold;
    bit        m_shut, fields_def;

    // expected outputs of the current cycle (computed in the previous one)
    bit        x_rdy, x_rgr, x_rgr_known, x_reg, x_db, x_att, x_qst, x_qst_c;
    bit [63:0] x_rgr_d, x_db_cnt;
    int        x_reg_c, x_db_c, x_att_d, x_qst_q;
    string     x_rgr_tag;

    // neighbour models and knobs
    int        det_req[$], done_req[$], err_req[$];
    bit        int_auto, ctl_auto, rnd_nb, cnt_rnd;
    bit [11:0] cnt_force;
    bit        qinc_force, qdec_force;

    // observations (directed checks and coverage)
    bit [63:0] last_rgr, last_db_cnt;
    int        n_reg_ev, n_db_ev, n_att_ev, n_qst_ev, n_stall, n_b2b, n_partial, n_skip, last_qst_q;
    bit        last_qst_c, prev_acc;
    int        n_cause[5], n_wdrop, n_edrop, n_done;

    function automatic bit [63:0] bemask(input bit [7:0] be);
        for (int k = 0; k < 8; k++) bemask[8*k +: 8] = {8{be[k]}};
    endfunction
    function automatic bit [63:0] merge(input bit [63:0] o, input bit [63:0] d, input bit [7:0] be);
        return (o & ~bemask(be)) | (d & bemask(be));
    endfunction
    function automatic bit [63:0] cfg_word(input int d);
        return {54'd0, m_qn[d], 3'd0, m_shift[d]};
    endfunction
    function automatic bit core_valid(input int c);
        return m_id[c] == c && m_id[c] < CORES && m_dl[c] == DL && m_rl[c] == RL && m_desc[c] != 0 &&
               m_desc[c][5:0] == 0 && m_rec[c] != 0 && m_rec[c][5:0] == 0;
    endfunction
    function automatic bit drv_valid(input int d);
        return m_qn[d] >= 1 && m_qn[d] <= QPD && m_maxb[d] >= 1 && m_maxb[d] <= 65536 && m_shift[d] >= 9 &&
               m_shift[d] <= 16;
    endfunction

    // expected read value (design.md section 2), B-line tag for the message
    function automatic bit [63:0] exp_read(input bit [15:0] a0, output bit known, output string tag);
        bit [15:0] a = {a0[15:3], 3'd0};
        int n, o;
        known = 1;
        tag = "B-001 unmapped";
        exp_read = 0;
        if (a < 16'h0800) begin
            n = a / 64; o = a % 64;
            if (n < CORES) begin
                tag = "B-002 core field";
                case (o)
                    0: exp_read = m_desc[n];
                    8: exp_read = m_rec[n];
                    16: exp_read = {m_rl[n], m_dl[n]};
                    24: exp_read = {32'd0, m_id[n]};
                    32: begin exp_read = m_db[n]; known = m_db_def[n]; tag = "B-007 DOORBELL"; end
                    40: begin exp_read = (m_st[n] != FREE); tag = "B-005 REGISTERED"; end
                    default: tag = "B-001 unmapped";
                endcase
                if (o < 40 && o != 32) known = fields_def;
            end
        end else if (a < 16'h1000) begin
            n = (a - 16'h0800) / 32; o = (a - 16'h0800) % 32;
            if (n < ND) begin
                tag = "B-008 drive";
                case (o)
                    0: exp_read = {32'd0, m_nsid[n]};
                    8: exp_read = {47'd0, m_maxb[n]};
                    16: exp_read = cfg_word(n);
                    default: exp_read = {46'd0, m_gate[n], 6'd0, m_up[n], 7'd0, m_att[n]};
                endcase
                if (o < 24) known = fields_def;
            end
        end else if (a < 16'h2000) begin
            n = (a - 16'h1000) / 32; o = (a - 16'h1000) % 32;
            if (n < NQ) begin
                tag = "B-009 queue";
                case (o)
                    0: exp_read = m_sq[n];
                    8: exp_read = m_cq[n];
                    16: exp_read = m_qs[n];
                    default: tag = "B-001 unmapped";
                endcase
                if (o < 16) known = fields_def;
            end
        end else if (a == 16'h2000) begin exp_read = m_tick; tag = "B-010 TICK_CYC"; end
        else if (a == 16'h2008) begin exp_read = m_hold; tag = "B-010 HOLD_CYC"; end
        else if (a == 16'h2010) begin exp_read = {62'd0, m_shut, 1'b0}; tag = "B-010 CTRL"; end
        else if (a >= 16'h2040 && a < 16'h2040 + 8 * 12) begin
            exp_read = m_cnt[(a - 16'h2040) / 8];
            tag = "B-011 counter";
        end
    endfunction

    // ---- one cycle: check outputs, drive inputs, predict the next cycle ----
    task automatic check_outputs();
        `CHECK(rg_ready === x_rdy, $sformatf("B-012 rg_ready %b, want %b", rg_ready, x_rdy))
        `CHECK(rgr_valid === x_rgr, $sformatf("B-012 rgr_valid %b, want %b (one response per read, 1 cycle)", rgr_valid, x_rgr))
        if (x_rgr) begin
            last_rgr = rgr_data;
            if (x_rgr_known) `CHECK(rgr_data === x_rgr_d, $sformatf("%s read: %h, want %h", x_rgr_tag, rgr_data, x_rgr_d))
            else n_skip++;
        end
        `CHECK(reg_evt_v === x_reg && (!x_reg || reg_evt_core == x_reg_c),
               $sformatf("B-003 reg_evt %b core %0d, want %b core %0d", reg_evt_v, reg_evt_core, x_reg, x_reg_c))
        `CHECK(db_evt_v === x_db && (!x_db || (db_evt_core == x_db_c && db_evt_cnt === x_db_cnt)),
               $sformatf("B-007 db_evt %b core %0d cnt %h, want %b %0d %h", db_evt_v, db_evt_core, db_evt_cnt, x_db, x_db_c, x_db_cnt))
        `CHECK(att_v === x_att && (!x_att || att_drive == x_att_d), $sformatf("B-008 att_v %b drive %0d, want %b %0d", att_v, att_drive, x_att, x_att_d))
        `CHECK(qst_v === x_qst && (!x_qst || (qst_q == x_qst_q && qst_create == x_qst_c)),
               $sformatf("B-009 qst_v %b q %0d create %b, want %b %0d %b", qst_v, qst_q, qst_create, x_qst, x_qst_q, x_qst_c))
        if (reg_evt_v) n_reg_ev++;
        if (db_evt_v) begin n_db_ev++; last_db_cnt = db_evt_cnt; end
        if (att_v) n_att_ev++;
        if (qst_v) begin n_qst_ev++; last_qst_q = qst_q; last_qst_c = qst_create; end
        for (int c = 0; c < CORES; c++) begin
            `CHECK(core_act[c] === (m_st[c] == ACTIVE) && drop_req[c] === m_drop[c],
                   $sformatf("B-005 core %0d act %b drop %b, model state %0d drop %b", c, core_act[c], drop_req[c], m_st[c], m_drop[c]))
            if (m_st[c] == ACTIVE)
                `CHECK(core_desc_line[c*58 +: 58] === m_desc[c][63:6] && core_rec_line[c*58 +: 58] === m_rec[c][63:6],
                       $sformatf("B-003 core %0d ring lines", c))
        end
        if (fields_def)
            for (int d = 0; d < ND; d++)
                `CHECK(drv_nsid[d*32 +: 32] === m_nsid[d] && drv_maxb[d*17 +: 17] === m_maxb[d] &&
                       drv_shift[d*5 +: 5] === m_shift[d] && drv_queues[d*2 +: 2] === m_qn[d], $sformatf("B-008 drive %0d outputs", d))
        `CHECK(tick_cyc === m_tick && hold_cyc === m_hold, "B-010 tick_cyc / hold_cyc outputs")
    endtask

    task automatic drive_inputs();
        int c, cand[$];
        // the access channel: a request waits out its gap, then is held until accepted
        if (!pres && reqq.size() != 0) begin
            if (reqq[0].gap != 0) reqq[0].gap--;
            else begin cur = reqq.pop_front(); pres = 1; end
        end
        rg_valid = pres;
        if (pres) begin
            rg_write = cur.w; rg_addr = cur.a; rg_be = cur.be; rg_wdata = cur.d;
        end else begin   // idle: random payload must have no effect
            rg_write = 1'($urandom); rg_addr = 16'($urandom); rg_be = 8'($urandom); rg_wdata = {$urandom, $urandom};
        end
        // intake: a directed DETACH, else (auto) a pending drop request, else (random) a DETACH of an ACTIVE core
        det_taken_v = 0; det_taken_core = 0;
        if (det_req.size() != 0) begin
            c = det_req.pop_front();
            if (m_st[c] == ACTIVE) begin det_taken_v = 1; det_taken_core = CW'(c); end
        end else if (sim_dw >= 0 && pres && x_rdy && cur.w && cur.a == ca(sim_dw, 40)) begin
            det_taken_v = 1; det_taken_core = CW'(sim_dw);
        end else begin
            cand = {};
            for (int k = 0; k < CORES; k++) if (m_drop[k] && m_st[k] == ACTIVE) cand.push_back(k);
            if (int_auto && cand.size() != 0 && $urandom % 2 == 0) begin
                det_taken_v = 1; det_taken_core = CW'(cand[$urandom % cand.size()]);
            end else if (rnd_nb && $urandom % 64 == 0) begin
                cand = {};
                for (int k = 0; k < CORES; k++) if (m_st[k] == ACTIVE) cand.push_back(k);
                if (cand.size() != 0) begin det_taken_v = 1; det_taken_core = CW'(cand[$urandom % cand.size()]); end
            end
        end
        // ctl: a DETACHING core finishes once its countdown ran out (auto) or on a directed request
        det_done_v = 0; det_done_core = 0;
        if (done_req.size() != 0) begin
            c = done_req.pop_front();
            if (m_st[c] == DETACHING) begin det_done_v = 1; det_done_core = CW'(c); end
        end else if (ctl_auto) begin
            for (int k = 0; k < CORES; k++)
                if (!det_done_v && m_st[k] == DETACHING && dn_cnt[k] == 0) begin det_done_v = 1; det_done_core = CW'(k); end
        end
        // fetch: descriptor-line read errors (directed, or random on any core: a core not ACTIVE ignores it)
        rd_err_v = 0; rd_err_core = 0;
        if (err_req.size() != 0) begin rd_err_v = 1; rd_err_core = CW'(err_req.pop_front()); end
        else if (rnd_nb && $urandom % 128 == 0) begin rd_err_v = 1; rd_err_core = CW'($urandom % CORES); end
        // counter sources
        if (cnt_rnd) begin
            for (int k = 0; k < 12; k++) cnt_inc[k] = ($urandom % 4 == 0);
            q_inc = ($urandom % 4 == 0);
            q_dec = ($urandom % 4 == 0) && m_cnt[C_QUAR] + 32'(p_inc[C_QUAR]) > 32'(p_dec);   // never below 0 (the high half lags a borrow)
        end else begin
            cnt_inc = cnt_force; q_inc = qinc_force; q_dec = qdec_force;
        end
        // qtable: attached and STATE as modelled; up and gate are only read back, so random
        if (rnd_nb && $urandom % 32 == 0) begin
            for (int d = 0; d < ND; d++) begin m_up[d] = 2'($urandom); m_gate[d] = 2'($urandom); end
            m_shut = 1'($urandom);
        end
        for (int d = 0; d < ND; d++) begin
            drv_att[d] = m_att[d]; drv_up[d*2 +: 2] = m_up[d]; drv_gate[d*2 +: 2] = m_gate[d];
        end
        for (int q = 0; q < NQ; q++) q_state[q] = m_qs[q];
        shut = m_shut;
        dba_q = QW'($urandom % NQ);
    endtask

    task automatic predict();
        bit        acc, nz, tk, wdrop, edrop, bad, clr;
        bit [63:0] mw, mask;
        bit [15:0] a;
        int        n, o, wc, ec, tc;
        int        n_st[CORES];
        bit        n_drop[CORES];
        bit        e_reg, e_db, e_att, e_qst, e_qst_c, e_rgr, e_known;
        int        e_reg_c, e_db_c, e_att_d, e_qst_q;
        bit [63:0] e_db_cnt, e_rgr_d;
        string     e_tag;
        bit [1:0]  inc;

        acc = rg_valid && rg_ready;
        if (rg_valid && !rg_ready) n_stall++;
        if (acc && prev_acc) n_b2b++;
        prev_acc = acc;
        {e_reg, e_db, e_att, e_qst, e_qst_c, e_rgr, e_known} = 0;
        e_reg_c = 0; e_db_c = 0; e_att_d = 0; e_qst_q = 0;
        e_db_cnt = 0; e_rgr_d = 0; e_tag = "";
        wdrop = 0; edrop = 0; bad = 0; clr = 0; wc = -1; ec = -1;
        tc = det_taken_v ? int'(det_taken_core) : -1;
        for (int c = 0; c < CORES; c++) begin n_st[c] = m_st[c]; n_drop[c] = m_drop[c]; end
        a = {rg_addr[15:3], 3'd0};
        mask = bemask(rg_be);
        if (acc && !rg_write) begin
            e_rgr = 1;
            e_rgr_d = exp_read(rg_addr, e_known, e_tag);
        end else if (acc && rg_be != 0) begin
            if (rg_be != 8'hFF) n_partial++;
            nz = (rg_wdata & mask) != 0;
            if (a < 16'h0800 && a / 64 < CORES) begin
                n = a / 64; o = a % 64; wc = n;
                tk = (tc == n);
                if (m_st[n] == FREE || m_st[n] == REFUSED) begin
                    case (o)
                        0: m_desc[n] = merge(m_desc[n], rg_wdata, rg_be);
                        8: m_rec[n] = merge(m_rec[n], rg_wdata, rg_be);
                        16: {m_rl[n], m_dl[n]} = merge({m_rl[n], m_dl[n]}, rg_wdata, rg_be);
                        24: m_id[n] = 32'(merge({32'd0, m_id[n]}, rg_wdata, rg_be));
                        default: ;
                    endcase
                end
                if (o == 32 && m_st[n] == ACTIVE && !tk) begin
                    m_db[n] = merge(m_db[n], rg_wdata, rg_be);
                    e_db = 1; e_db_c = n; e_db_cnt = m_db[n];
                end
                if (o == 40) begin
                    case (m_st[n])
                        FREE: if (nz) begin
                            if (core_valid(n)) begin
                                n_st[n] = ACTIVE; e_reg = 1; e_reg_c = n; m_db[n] = 0; m_db_def[n] = 1;
                            end else begin
                                n_st[n] = REFUSED;
                                if (m_id[n] != n && m_id[n] < CORES) n_cause[0]++;
                                else if (m_id[n] >= CORES) n_cause[1]++;
                                else if (m_dl[n] != DL || m_rl[n] != RL) n_cause[2]++;
                                else n_cause[3]++;
                            end
                        end
                        REFUSED: if (nz) bad = 1; else n_st[n] = FREE;
                        ACTIVE: if (nz) begin bad = 1; n_cause[4]++; end else if (!m_drop[n]) wdrop = 1;
                        default: if (nz) bad = 1;   // DETACHING: 0 ignored
                    endcase
                end
            end else if (a >= 16'h0800 && a < 16'h1000 && (a - 16'h0800) / 32 < ND) begin
                n = (a - 16'h0800) / 32; o = (a - 16'h0800) % 32;
                if (!m_att[n]) begin
                    case (o)
                        0: m_nsid[n] = 32'(merge({32'd0, m_nsid[n]}, rg_wdata, rg_be));
                        8: m_maxb[n] = 17'(merge({47'd0, m_maxb[n]}, rg_wdata, rg_be));
                        16: begin mw = merge(cfg_word(n), rg_wdata, rg_be); m_shift[n] = mw[4:0]; m_qn[n] = mw[9:8]; end
                        default: ;
                    endcase
                end
                if (o == 24 && rg_be[0] && rg_wdata[0]) begin
                    if (!m_att[n] && drv_valid(n)) begin e_att = 1; e_att_d = n; end
                    else bad = 1;
                end
            end else if (a >= 16'h1000 && a < 16'h2000 && (a - 16'h1000) / 32 < NQ) begin
                n = (a - 16'h1000) / 32; o = (a - 16'h1000) % 32;
                if (o == 0 && !m_qs[n]) m_sq[n] = merge(m_sq[n], rg_wdata, rg_be);
                if (o == 8 && !m_qs[n]) m_cq[n] = merge(m_cq[n], rg_wdata, rg_be);
                if (o == 16 && rg_be[0] && rg_wdata[0] != m_qs[n]) begin
                    if (m_att[n / QPD] && n % QPD < m_qn[n / QPD]) begin e_qst = 1; e_qst_q = n; e_qst_c = rg_wdata[0]; end
                    else bad = 1;
                end
            end else if (a == 16'h2000) m_tick = IAU2_TICK_W'(merge({{(64-IAU2_TICK_W){1'b0}}, m_tick}, rg_wdata, rg_be));
            else if (a == 16'h2008) m_hold = IAU2_HOLD_W'(merge({{(64-IAU2_HOLD_W){1'b0}}, m_hold}, rg_wdata, rg_be));
            else if (a == 16'h2010) clr = rg_be[0] && rg_wdata[0];
        end
        // neighbours: DETACH taken, DETACH done, read error
        if (tc >= 0) begin n_st[tc] = DETACHING; dn_cnt[tc] = 1 + $urandom % 6; end
        if (det_done_v) begin n_st[det_done_core] = FREE; n_done++; end
        if (rd_err_v) begin
            ec = rd_err_core;
            edrop = m_st[ec] == ACTIVE && !m_drop[ec] && !(wdrop && wc == ec);
        end
        for (int c = 0; c < CORES; c++) begin
            n_drop[c] = m_st[c] == ACTIVE && tc != c && (m_drop[c] || (wdrop && wc == c) || (edrop && ec == c));
            if (m_st[c] == DETACHING && dn_cnt[c] != 0) dn_cnt[c]--;
        end
        if (wdrop) n_wdrop++;
        if (edrop) n_edrop++;
        // counters: count every pulse; CTRL clear zeroes all but the quarantined gauge
        for (int k = 0; k < 12; k++) begin
            if (k == C_QUAR) m_cnt[k] = m_cnt[k] + 32'(p_inc[k]) - 32'(p_dec);
            else m_cnt[k] = (p_clr ? 32'd0 : m_cnt[k]) + 32'(p_inc[k]);
            inc = 2'(cnt_inc[k]) + (k == C_DROP ? 2'(wdrop) + 2'(edrop) : 2'd0) + (k == C_CFG ? 2'(bad) : 2'd0);
            p_inc[k] = (k == C_QUAR) ? int'(cnt_inc[k]) + int'(q_inc) : int'(inc);
        end
        p_dec = int'(q_dec);
        p_clr = clr;
        for (int c = 0; c < CORES; c++) begin m_st[c] = n_st[c]; m_drop[c] = n_drop[c]; end
        // qtable applies the events presented this cycle at this edge (design.md section 3, attached and STATE)
        if (x_att) begin m_att[x_att_d] = 1; m_up[x_att_d] = 0; m_gate[x_att_d] = 0; end
        if (x_qst) begin
            if (x_qst_c) m_qs[x_qst_q] = 1;
            else for (int k = 0; k < QPD; k++) m_qs[(x_qst_q / QPD) * QPD + k] = 0;
        end
        if (acc) pres = 0;
        x_rdy = !(e_att || e_qst);
        x_rgr = e_rgr; x_rgr_d = e_rgr_d; x_rgr_known = e_known; x_rgr_tag = e_tag;
        x_reg = e_reg; x_reg_c = e_reg_c; x_db = e_db; x_db_c = e_db_c; x_db_cnt = e_db_cnt;
        x_att = e_att; x_att_d = e_att_d; x_qst = e_qst; x_qst_q = e_qst_q; x_qst_c = e_qst_c;
    endtask

    task automatic cyc();
        @(negedge clk);
        check_outputs();
        drive_inputs();
        #1;
        if (fields_def)
            `CHECK(dba_sq === m_sq[dba_q] && dba_cq === m_cq[dba_q], $sformatf("B-009 doorbell address lookup q %0d", dba_q))
        predict();
    endtask

    // ---- request helpers ----
    task automatic wr(input bit [15:0] a, input bit [63:0] d, input bit [7:0] be = 8'hFF, input int gap = 0);
        reqq.push_back('{w: 1, a: a, be: be, d: d, gap: gap});
    endtask
    task automatic rdq(input bit [15:0] a, input int gap = 0);
        reqq.push_back('{w: 0, a: a, be: 8'($urandom), d: {$urandom, $urandom}, gap: gap});
    endtask
    task automatic flush();
        while (reqq.size() != 0 || pres) cyc();
        cyc();
    endtask
    task automatic rd(input bit [15:0] a, output bit [63:0] v);
        flush();
        if (a >= 16'h2040) run(2);   // a counter lags its events (the model checks the exact lag in rdq reads)
        rdq(a);
        flush();
        v = last_rgr;
    endtask
    task automatic run(input int n);
        repeat (n) cyc();
    endtask

    function automatic bit [15:0] ca(input int c, input int off); return 16'(c * 64 + off); endfunction
    function automatic bit [15:0] da(input int d, input int off); return 16'(16'h0800 + d * 32 + off); endfunction
    function automatic bit [15:0] qa(input int q, input int off); return 16'(16'h1000 + q * 32 + off); endfunction
    function automatic bit [15:0] ka(input int k); return 16'(16'h2040 + 8 * k); endfunction
    function automatic bit [63:0] rnd64(); return {$urandom, $urandom}; endfunction
    function automatic bit [63:0] line_addr(); return {$urandom, $urandom} & ~64'h3F | 64'h40; endfunction

    task automatic set_valid(input int c);
        wr(ca(c, 0), line_addr());
        wr(ca(c, 8), line_addr());
        wr(ca(c, 16), {32'(RL), 32'(DL)});
        wr(ca(c, 24), 64'(c));
    endtask
    task automatic register(input int c);
        set_valid(c);
        wr(ca(c, 40), 64'd1);
        flush();
    endtask
    // ACTIVE -> FREE through a drop (REGISTERED := 0), intake and ctl in auto mode
    task automatic unregister(input int c);
        wr(ca(c, 40), 64'd0);
        flush();
        while (m_st[c] != FREE) cyc();
    endtask

    // ---- directed phases ----
    task automatic ph_reset_values();
        bit [63:0] v;
        for (int c = 0; c < CORES; c++) begin rd(ca(c, 40), v); `CHECK(v == 0, "B-005 REGISTERED reads 0 after reset") end
        for (int k = 0; k < 12; k++) begin rd(ka(k), v); `CHECK(v == 0, "B-011 counter 0 after reset") end
        rd(16'h2000, v); `CHECK(v == 0, "B-010 TICK_CYC 0 after reset")
        rd(16'h2008, v); `CHECK(v == 0, "B-010 HOLD_CYC 0 after reset")
    endtask

    // every field written (full, then a random partial write) and read back; unmapped and read-only ignored
    task automatic ph_fields();
        bit [63:0] v, d;
        bit [15:0] ul[8] = '{16'h0030, 16'h0038, 16'h1018, 16'h2018, 16'h2038, 16'h20A0, 16'h3000, 16'hFFF8};
        for (int c = 0; c < CORES; c++) for (int o = 0; o < 32; o += 8) wr(ca(c, o), rnd64());
        for (int d0 = 0; d0 < ND; d0++) for (int o = 0; o < 24; o += 8) wr(da(d0, o), rnd64());
        for (int q = 0; q < NQ; q++) begin wr(qa(q, 0), rnd64()); wr(qa(q, 8), rnd64()); end
        flush();
        fields_def = 1;
        for (int c = 0; c < CORES; c++) for (int o = 0; o < 32; o += 8) begin wr(ca(c, o), rnd64(), 8'($urandom)); rdq(ca(c, o)); end
        for (int d0 = 0; d0 < ND; d0++) for (int o = 0; o < 24; o += 8) begin wr(da(d0, o), rnd64(), 8'($urandom)); rdq(da(d0, o)); end
        for (int q = 0; q < NQ; q++) for (int o = 0; o < 16; o += 8) begin wr(qa(q, o), rnd64(), 8'($urandom)); rdq(qa(q, o)); end
        wr(16'h2000, rnd64()); rdq(16'h2000);
        wr(16'h2008, rnd64(), 8'h01); rdq(16'h2008);
        flush();
        // a literal read-back of one field: DESC_ADDR of core 0, low 4 bytes then the rest
        d = rnd64();
        wr(ca(0, 0), d);
        wr(ca(0, 0), ~d, 8'h0F);
        rd(ca(0, 0), v);
        `CHECK(v == {d[63:32], ~d[31:0]}, "B-001 rg_be byte merge of DESC_ADDR")
        // unmapped words read 0 and take no write; counters are read-only; a write with no byte enabled is nothing
        foreach (ul[i]) begin
            bit [15:0] ua = ul[i];
            wr(ua, rnd64());
            rd(ua, v);
            `CHECK(v == 0, $sformatf("B-001 unmapped %h reads 0", ua))
        end
        if (CORES < 32) begin
            wr(ca(CORES, 0), rnd64()); rd(ca(CORES, 0), v); `CHECK(v == 0, "B-001 block n >= CORES unmapped")
        end
        wr(da(ND, 0), rnd64()); rd(da(ND, 0), v); `CHECK(ND * 32 + 16'h0800 >= 16'h1000 || v == 0, "B-001 drive d >= NDRIVE unmapped")
        wr(qa(NQ, 0), rnd64()); rd(qa(NQ, 0), v); `CHECK(NQ * 32 + 16'h1000 >= 16'h2000 || v == 0, "B-001 queue q >= NQ unmapped")
        wr(ka(C_BUSY), 64'd77); rd(ka(C_BUSY), v); `CHECK(v == 0, "B-001 counters are read-only")
        wr(16'h2000, 64'd5); wr(16'h2000, 64'd9, 8'h00); rd(16'h2000, v); `CHECK(v == 5, "B-001 a write with no byte enabled is nothing")
        flush();
    endtask

    task automatic ph_register_doorbell();
        bit [63:0] v, d;
        int c0;
        for (int c = 0; c < CORES; c++) begin
            int ev = n_reg_ev;
            register(c);
            `CHECK(n_reg_ev == ev + 1 && m_st[c] == ACTIVE, "B-003 a valid block registers")
            rd(ca(c, 40), v); `CHECK(v == 1, "B-005 REGISTERED reads 1 when ACTIVE")
            rd(ca(c, 32), v); `CHECK(v == 0, "B-003 DOORBELL from 0 at registration")
        end
        c0 = $urandom % CORES;
        // fields are not writable while ACTIVE
        rd(ca(c0, 0), d);
        wr(ca(c0, 0), ~d);
        rd(ca(c0, 0), v);
        `CHECK(v == d, "B-002 DESC_ADDR not writable while ACTIVE")
        // doorbells: back to back, full and partial, the 64-bit count reaches fetch one cycle later
        for (int k = 0; k < 64; k++) wr(ca($urandom % CORES, 32), rnd64(), (k % 4 == 0) ? 8'($urandom) : 8'hFF);
        d = 64'h1234_5678_9ABC_DEF0;
        wr(ca(c0, 32), d);
        flush();
        `CHECK(last_db_cnt == d, "B-007 doorbell count, all 64 bits")
        rd(ca(c0, 32), v); `CHECK(v == d, "B-002 DOORBELL reads the last value")
        for (int c = 0; c < CORES; c++) unregister(c);
    endtask

    task automatic ph_refusals();
        bit [63:0] v, cfg0, drop0;
        int c = $urandom % CORES, ev;
        for (int cause = 0; cause < 9; cause++) begin
            set_valid(c);
            case (cause)
                0: wr(ca(c, 24), 64'((c + 1) % CORES));                  // core id differs from the block
                1: wr(ca(c, 24), 64'(CORES + c));                        // core id at or above CORES
                2: wr(ca(c, 16), {32'(RL), 32'(DL + 1)});                // DESC_LINES
                3: wr(ca(c, 16), {32'(RL * 2), 32'(DL)});                // REC_LINES
                4: wr(ca(c, 0), 64'd0);                                  // DESC_ADDR 0
                5: wr(ca(c, 8), 64'd0);                                  // REC_ADDR 0
                6: wr(ca(c, 0), line_addr() | 64'h20);                   // DESC_ADDR not 64-byte aligned
                7: wr(ca(c, 8), line_addr() | 64'h08);                   // REC_ADDR not 64-byte aligned
                default: ;                                               // 8: already registered
            endcase
            rd(ka(C_CFG), cfg0);
            ev = n_reg_ev;
            wr(ca(c, 40), 64'd1);
            if (cause == 8) wr(ca(c, 40), 64'd1 << 40);                  // registered, then nonzero again
            flush();
            `CHECK(cause == 8 ? (m_st[c] == ACTIVE && n_reg_ev == ev + 1) : (m_st[c] == REFUSED && n_reg_ev == ev),
                   $sformatf("B-003 refusal cause %0d", cause))
            rd(ca(c, 40), v); `CHECK(v == 1, "B-005 REGISTERED reads 1 when REFUSED or ACTIVE")
            if (cause != 8) begin
                ev = n_db_ev;
                wr(ca(c, 32), 64'd2);
                wr(ca(c, 40), 64'd1);                                    // nonzero again: ignored, bad_cfg++
                flush();
                `CHECK(n_db_ev == ev && !core_act[c], "B-004 a REFUSED block is not served")
                rd(ka(C_CFG), v); `CHECK(v == cfg0 + 1, "B-005 nonzero REGISTERED in REFUSED: bad_cfg++")
                wr(ca(c, 40), 64'd0, 8'h01);
                flush();
                rd(ca(c, 40), v); `CHECK(v == 0 && m_st[c] == FREE, "B-005 storing 0 frees a REFUSED block")
                register(c);
                `CHECK(m_st[c] == ACTIVE, "B-003 registers again after 0")
            end else begin
                rd(ka(C_CFG), v); `CHECK(v == cfg0 + 1, "B-005 nonzero REGISTERED in ACTIVE: bad_cfg++")
            end
            rd(ka(C_DROP), drop0);
            unregister(c);
            rd(ka(C_DROP), v); `CHECK(v == drop0 + 1, "B-005 REGISTERED := 0 in ACTIVE: cores_dropped++")
            rd(ca(c, 40), v); `CHECK(v == 0, "B-006 REGISTERED reads 0 after the drop's DETACH is done")
        end
        if (CORES < 32) begin   // block CORES is unmapped: its REGISTERED takes nothing
            ev = n_reg_ev;
            wr(ca(CORES, 24), 64'(CORES)); wr(ca(CORES, 40), 64'd1);
            rd(ca(CORES, 40), v);
            `CHECK(v == 0 && n_reg_ev == ev, "B-003 no block at or above CORES")
        end
    endtask

    task automatic ph_detach();
        bit [63:0] v, cfg0, drop0, d;
        int c = $urandom % CORES, ev;
        ctl_auto = 0;
        register(c);
        // a DETACH descriptor taken at intake: DETACHING
        det_req.push_back(c);
        run(2);
        `CHECK(m_st[c] == DETACHING, "B-006 DETACH taken: DETACHING")
        rd(ca(c, 40), v); `CHECK(v == 1, "B-005 REGISTERED reads 1 while DETACHING")
        rd(ka(C_CFG), cfg0); rd(ka(C_DROP), drop0); rd(ca(c, 0), d);
        ev = n_db_ev;
        wr(ca(c, 40), 64'd1); wr(ca(c, 40), 64'd0); wr(ca(c, 32), 64'd6); wr(ca(c, 0), ~d);
        flush();
        rd(ka(C_CFG), v); `CHECK(v == cfg0 + 1, "B-005 nonzero REGISTERED in DETACHING: bad_cfg++")
        rd(ka(C_DROP), v); `CHECK(v == drop0, "B-005 0 in DETACHING ignored")
        rd(ca(c, 0), v); `CHECK(v == d && n_db_ev == ev && m_st[c] == DETACHING, "B-002 DETACHING takes no field or doorbell")
        done_req.push_back(c);
        run(2);
        rd(ca(c, 40), v); `CHECK(v == 0 && m_st[c] == FREE, "B-006 det_done: REGISTERED reads 0, FREE")
        register(c);
        `CHECK(m_st[c] == ACTIVE, "B-006 registers again after det_done")
        // a REGISTERED := 0 write accepted in the cycle intake takes that core's DETACH: cores_dropped +1, no drop_req
        rd(ka(C_DROP), drop0);
        sim_dw = c; wr(ca(c, 40), 64'd0); flush(); sim_dw = -1; run(1);
        `CHECK(m_st[c] == DETACHING && !drop_req[c], "B-005 drop in the DETACH cycle: DETACHING, no drop_req")
        rd(ka(C_DROP), v); `CHECK(v == drop0 + 1, "B-005 drop in the DETACH cycle counts cores_dropped +1")
        done_req.push_back(c); run(2);
        register(c);
        // a descriptor-line read error drops the core once (a second error while pending is not counted again)
        rd(ka(C_DROP), drop0);
        int_auto = 0;
        err_req.push_back(c); err_req.push_back(c);
        run(4);
        `CHECK(m_drop[c] && drop_req[c], "B-005 read error: drop_req")
        rd(ka(C_DROP), v); `CHECK(v == drop0 + 1, "B-005 read error: cores_dropped++ once")
        int_auto = 1; ctl_auto = 1;
        while (m_st[c] != FREE) cyc();
    endtask

    task automatic ph_drives_queues();
        bit [63:0] v, cfg0, a0;
        int ev;
        // invalid configurations of drive 0: each ATTACH refused with bad_cfg++
        for (int k = 0; k < 6; k++) begin
            wr(da(0, 0), 64'd1); wr(da(0, 8), 64'd8); wr(da(0, 16), {54'd0, 2'd1, 3'd0, 5'd12});
            case (k)
                0: wr(da(0, 16), {54'd0, 2'd0, 3'd0, 5'd12});
                1: wr(da(0, 16), {54'd0, 2'(QPD + 1), 3'd0, 5'd12});
                2: wr(da(0, 8), 64'd0);
                3: wr(da(0, 8), 64'd65537);
                4: wr(da(0, 16), {54'd0, 2'd1, 3'd0, 5'd8});
                default: wr(da(0, 16), {54'd0, 2'd1, 3'd0, 5'd17});
            endcase
            rd(ka(C_CFG), cfg0);
            ev = n_att_ev;
            wr(da(0, 24), 64'd1);
            flush();
            rd(ka(C_CFG), v);
            `CHECK(v == cfg0 + 1 && n_att_ev == ev && !m_att[0], $sformatf("B-008 invalid drive config %0d refused", k))
        end
        // valid boundaries: drive 0 QUEUES 1 (or QPD in the one-drive build), MAX_BLOCKS 1, LBA_SHIFT 9; drive 1 the tops
        for (int d = 0; d < ((ND > 1) ? 2 : 1); d++) begin
            bit top = (d == 1) || (ND == 1);
            wr(da(d, 0), 64'(d + 1));
            wr(da(d, 8), top ? 64'd65536 : 64'd1);
            wr(da(d, 16), {54'd0, top ? 2'(QPD) : 2'd1, 3'd0, top ? 5'd16 : 5'd9});
            ev = n_att_ev;
            wr(da(d, 24), 64'd0);                                        // ATTACH 0: ignored
            wr(da(d, 24), 64'd1);
            wr(da(d, 0), 64'd99, 8'h01);                                 // held by the ready drop, lands after the attach: ignored
            flush();
            `CHECK(n_att_ev == ev + 1 && m_att[d], "B-008 ATTACH with a valid configuration")
            rd(da(d, 0), v); `CHECK(v == d + 1, "B-008 configuration not writable while attached")
            rd(da(d, 24), v); `CHECK(v[0] == 1, "B-008 ATTACH reads attached")
            rd(ka(C_CFG), cfg0);
            wr(da(d, 24), 64'd1);
            rd(ka(C_CFG), v); `CHECK(v == cfg0 + 1, "B-008 ATTACH of an attached drive: bad_cfg++")
        end
        // queues: STATE of an unattached drive's queue, of an index at or above QUEUES, create, delete
        rd(ka(C_CFG), cfg0);
        if (ND > 2) begin
            wr(qa(2 * QPD, 16), 64'd1);
            rd(ka(C_CFG), v); `CHECK(v == cfg0 + 1 && !m_qs[2 * QPD], "B-009 STATE of an unattached drive's queue refused")
            cfg0 = v;
        end
        if (ND > 1) begin
            wr(qa(1, 16), 64'd1);                                        // drive 0 has QUEUES 1: index 1 is beyond
            rd(ka(C_CFG), v); `CHECK(v == cfg0 + 1 && !m_qs[1], "B-009 STATE of a queue index >= QUEUES refused")
            cfg0 = v;
        end
        ev = n_qst_ev;
        rd(qa(0, 0), a0);
        wr(qa(0, 16), 64'd1);
        wr(qa(0, 0), ~a0);                                               // stalled one cycle, then ignored (created)
        flush();
        `CHECK(n_qst_ev == ev + 1 && last_qst_q == 0 && last_qst_c && m_qs[0], "B-009 STATE 0->1: create event")
        rd(qa(0, 0), v); `CHECK(v == a0, "B-009 doorbell address not writable while STATE = 1")
        rd(qa(0, 16), v); `CHECK(v == 1, "B-009 STATE reads 1")
        wr(qa(0, 16), 64'd1);                                            // no change: nothing
        rd(ka(C_CFG), v); `CHECK(v == cfg0 && n_qst_ev == ev + 1, "B-009 STATE 1 again: no event, no count")
        if (ND > 1) begin                                                // drive 1 (QUEUES = QPD): create both, delete one
            for (int k = 0; k < QPD; k++) wr(qa(QPD + k, 16), 64'd1);
            wr(qa(QPD, 16), 64'd0);
            flush();
            `CHECK(n_qst_ev == ev + 2 + QPD && last_qst_q == QPD && !last_qst_c, "B-009 STATE 1->0: delete event")
            rd(qa(QPD + 1, 16), v); `CHECK(v == 0, "B-009 a delete clears the drive's STATE bits")
            wr(qa(QPD + 1, 16), 64'd0);
            rd(ka(C_CFG), v); `CHECK(v == cfg0 && n_qst_ev == ev + 2 + QPD, "B-009 STATE 0 again: nothing")
        end
    endtask

    task automatic ph_tile_counters();
        bit [63:0] v, b0;
        wr(16'h2000, 64'hFFFF_FFFF_8765_4321); wr(16'h2008, 64'h0000_0000_00AB_0080);
        rd(16'h2000, v); `CHECK(v == 64'h8765_4321 && tick_cyc == IAU2_TICK_W'(64'h8765_4321), "B-010 TICK_CYC (IAU2_TICK_W bits)")
        rd(16'h2008, v); `CHECK(v == 64'h0080 && hold_cyc == IAU2_HOLD_W'(64'h0080), "B-010 HOLD_CYC (IAU2_HOLD_W bits)")
        // exact pulse counts: busy 37, gauge +10 -3
        rd(ka(C_BUSY), b0);
        cnt_force = 12'd1 << C_BUSY; run(37); cnt_force = 0; run(2);   // the counter lags its pulses
        rd(ka(C_BUSY), v); `CHECK(v == b0 + 37, "B-011 busy counts every pulse")
        rd(ka(C_QUAR), b0);
        qinc_force = 1; run(10); qinc_force = 0;
        qdec_force = 1; run(3); qdec_force = 0; run(2);
        rd(ka(C_QUAR), v); `CHECK(v == b0 + 7, "B-011 quarantined gauge: +q_inc -q_dec")
        cnt_rnd = 1; run(300); cnt_rnd = 0; run(2);
        for (int k = 0; k < 12; k++) rdq(ka(k));
        flush();
        rd(ka(C_QUAR), b0);
        wr(16'h2010, 64'd1);
        for (int k = 0; k < 12; k++) rdq(ka(k));
        flush();
        rd(ka(C_BUSY), v); `CHECK(v == 0, "B-010 CTRL clear zeroes the counters")
        rd(ka(C_QUAR), v); `CHECK(v == b0, "B-010 CTRL clear keeps the quarantined gauge")
        m_shut = 1; run(1);
        rd(16'h2010, v); `CHECK(v == 2, "B-010 CTRL reads shut at bit 1")
        m_shut = 0;
    endtask

    // random accesses over the whole map with random neighbours; every read and output checked against the model
    task automatic ph_random();
        int c, d, q, r;
        rnd_nb = 1; cnt_rnd = 1; int_auto = 1; ctl_auto = 1;
        for (nrand = 0; nrand < NRAND; nrand++) begin
            r = $urandom % 100;
            c = $urandom % (CORES + 1);
            d = $urandom % (ND + 1);
            q = $urandom % (NQ + 1);
            if (r < 25) wr(ca(c % CORES, 32), rnd64(), ($urandom % 5 == 0) ? 8'($urandom) : 8'hFF, ($urandom % 4 == 0) ? $urandom % 3 : 0);
            else if (r < 35) wr(ca(c, 40), ($urandom % 3 == 0) ? 64'd0 : rnd64(), ($urandom % 8 == 0) ? 8'($urandom) : 8'hFF);
            else if (r < 40) set_valid(c % CORES);
            else if (r < 48) wr(ca(c, 8 * ($urandom % 8)), ($urandom % 2) ? line_addr() : rnd64(), 8'($urandom));
            else if (r < 53) wr(da(d, 8 * ($urandom % 3)), ($urandom % 2) ? {54'd0, 2'($urandom), 3'd0, 5'(9 + $urandom % 8)} : 64'($urandom % 70000), ($urandom % 4 == 0) ? 8'($urandom) : 8'hFF);
            else if (r < 56) wr(da(d, 24), 64'($urandom % 2), 8'hFF, $urandom % 2);
            else if (r < 61) wr(qa(q, 8 * ($urandom % 2)), rnd64(), 8'($urandom));
            else if (r < 68) wr(qa(q, 16), 64'($urandom % 2), ($urandom % 8 == 0) ? 8'hFE : 8'hFF);
            else if (r < 70) wr(16'h2000 + 8 * ($urandom % 3), ($urandom % 4 == 0) ? 64'd1 : rnd64(), 8'($urandom));
            else if (r < 75) rdq(16'($urandom), $urandom % 2);
            else if (r < 85) rdq(ca(c, 8 * ($urandom % 8)), ($urandom % 4 == 0) ? 1 : 0);
            else if (r < 90) rdq(da(d, 8 * ($urandom % 4)));
            else if (r < 95) rdq(qa(q, 8 * ($urandom % 4)));
            else rdq(16'h2000 + 8 * ($urandom % 20));
            while (reqq.size() > 4) cyc();
        end
        flush();
        rnd_nb = 0; cnt_rnd = 0;
        // B-001, B-012: no write is lost. Every word of every block, drive and queue is read back against the model
        // (the random phase wrote any of them), so a dropped or misplaced write shows as a mismatch.
        for (int c = 0; c < CORES; c++) for (int o = 0; o < 48; o += 8) rdq(ca(c, o));
        for (int d = 0; d < ND; d++) for (int o = 0; o < 32; o += 8) rdq(da(d, o));
        for (int q = 0; q < NQ; q++) for (int o = 0; o < 24; o += 8) rdq(qa(q, o));
        flush();
    endtask

    initial begin
        checks = 0;
        done = 0;
        nrand = 0;
        pres = 0;
        int_auto = 1; ctl_auto = 1; rnd_nb = 0; cnt_rnd = 0; cnt_force = 0; qinc_force = 0; qdec_force = 0;
        x_rdy = 1;   // the first cycle after the reset edge
        rst_n = 0;
        rg_valid = 0; det_taken_v = 0; det_done_v = 0; rd_err_v = 0; cnt_inc = 0; q_inc = 0; q_dec = 0;
        rg_write = 0; rg_addr = 0; rg_be = 0; rg_wdata = 0; det_taken_core = 0; det_done_core = 0; rd_err_core = 0;
        drv_att = 0; drv_up = 0; drv_gate = 0; q_state = 0; shut = 0; dba_q = 0;
        repeat (4) @(posedge clk);
        @(negedge clk);
        rst_n = 1;
        ph_reset_values();
        ph_fields();
        ph_register_doorbell();
        ph_refusals();
        ph_detach();
        ph_drives_queues();
        ph_tile_counters();
        ph_random();
        `CHECK(n_cause[0] > 0 && n_cause[1] > 0 && n_cause[2] > 0 && n_cause[3] > 0 && n_cause[4] > 0 && n_stall > 0 &&
               n_b2b > 0 && n_partial > 0 && n_wdrop > 0 && n_edrop > 0 && n_done > 0,
               $sformatf("coverage (%0d cores): causes %0d %0d %0d %0d %0d stall %0d b2b %0d partial %0d wdrop %0d edrop %0d done %0d",
                         CORES, n_cause[0], n_cause[1], n_cause[2], n_cause[3], n_cause[4], n_stall, n_b2b, n_partial,
                         n_wdrop, n_edrop, n_done))
        done = 1;
    end
endmodule

module tb_iau2_regs;
    logic clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, checks;

    regs_chk #(.CORES(16), .NQ(64), .QPD(2), .DL(256), .RL(4096)) u_must (.clk(clk));
    regs_chk #(.CORES(2), .NQ(2), .QPD(2), .DL(2), .RL(8)) u_small (.clk(clk));

    initial begin
        `TB_BEGIN
        #1 wait (u_must.done && u_small.done);
        checks = u_must.checks + u_small.checks;
        `CHECK(u_must.nrand == u_must.NRAND && u_small.nrand == u_small.NRAND, "a checker stopped before all its ops")
        `TB_END("iau2_regs")
    end
endmodule

`default_nettype wire
