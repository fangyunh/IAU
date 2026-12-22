// Unit tb of iau2_fetch (plan Task 9): iau2_regs (real: registration, doorbells, the bad_doorbell counter, drop
// requests on a read error) and iau2_fetch wired as in the tile; tb models of the memory face (mr/mrr, latency
// and return order random or fixed, read errors), intake (ds back-pressure, deferral of control descriptors
// against ctl_open, DETACH taken, pass-through line reads) and ctl (det_done). Expected values come from design.md
// (B-013..B-021, section 6 budgets) and spec 3a: the descriptor at (core, line, half) is half `half` of the line at
// desc_base + (line mod DESC_LINES) of a memory whose content is a fixed function of the address; W = count / 2.
// A cycle: the program acts at the negedge; the models drive the inputs at +1 and at +3 check the outputs, take
// the handshakes and update the model state (what the DUT takes at the next posedge). Two worlds side by side: the
// must build (16 cores, 256-line rings, 16 tags, 4 per core) and the small build (2 cores, 2 lines, 2 tags, 1).
`timescale 1ns/1ps
`default_nettype none
/* verilator lint_off WIDTHEXPAND */
/* verilator lint_off WIDTHTRUNC */

`include "tb_common.svh"
`define WAITC(c, n, m) begin for (int w_ = 0; !(c); w_++) begin if (w_ > (n)) $fatal(1, "TIMEOUT %s (%m)", m); cyc(); end end

module fe_world #(
    parameter integer CORES = 16,
    parameter integer DL    = 256,
    parameter integer RL    = 4096,
    parameter integer FT    = 16,
    parameter integer FC    = 4,
    parameter integer MUST  = 1,
    parameter integer NRAND = 20000
) (
    input logic clk
);
    localparam integer CW = $clog2(CORES);
    localparam int A_DOORBELL = 32, A_REGISTERED = 40, A_CNT_BAD_DB = 'h2040 + 8 * 8;   // design.md section 2

    integer checks;
    logic   done = 1'b0;
    int unsigned nrand;

    // ---- DUT ports ----------------------------------------------------------------------------------------------
    logic rst_n = 1'b0;
    logic rg_valid = 1'b0, rg_write = 1'b0, rg_ready, rgr_valid;
    logic [15:0] rg_addr = '0;
    logic [7:0]  rg_be = '0;
    logic [63:0] rg_wdata = '0, rgr_data, db_evt_cnt, dba_sq, dba_cq;
    logic [CORES-1:0] core_act, drop_req;
    logic [CORES*58-1:0] core_desc_line, core_rec_line;
    logic reg_evt_v, db_evt_v, att_v, qst_v, qst_create, rd_err_v, bad_db_inc;
    logic [CW-1:0] reg_evt_core, db_evt_core, rd_err_core;
    logic det_taken_v = 1'b0, det_done_v = 1'b0;
    logic [CW-1:0] det_taken_core = '0, det_done_core = '0;
    logic [31:0] drv_nsid, tick_cyc;
    logic [4:0]  drv_shift;
    logic [16:0] drv_maxb;
    logic [1:0]  drv_queues, drv_up = '0, drv_gate = '0, q_state = '0;
    logic [0:0]  att_drive, qst_q, dba_q = '0, drv_att = '0;
    logic [15:0] hold_cyc;
    logic [11:0] cnt_inc;
    logic q_inc = 1'b0, q_dec = 1'b0, shut = 1'b0;
    logic mr_valid, mr_ready = 1'b0, mrr_valid = 1'b0, mrr_err = 1'b0;
    logic [57:0] mr_line, ptr_line = '0;
    logic [4:0]  mr_tag, mrr_tag = '0;
    logic [511:0] mrr_data = '0, ptp_data;
    logic ds_valid, ds_half, ds_ready = 1'b0, ds_defer = 1'b0, ctl_open = 1'b1;
    logic [CW-1:0] ds_core;
    logic [31:0]  ds_line;
    logic [255:0] ds_desc;
    logic ptr_valid = 1'b0, ptr_idx = 1'b0, ptr_ready, ptp_valid, ptp_idx, ptp_err;

    assign cnt_inc = {3'b000, bad_db_inc, 8'h00};   // counter 8 = bad_doorbell
    iau2_regs #(.CORES(CORES), .NQ(2), .QPD(2), .DESC_LINES(DL), .REC_LINES(RL)) u_rg (.*);
    iau2_fetch #(.CORES(CORES), .DESC_LINES(DL), .FETCH_TILE(FT), .FETCH_CORE(FC)) u_fe (.*);

    // ---- memory content: a fixed function of the line address ------------------------------------------------
    function automatic logic [511:0] linedata(input logic [57:0] l);
        logic [63:0] x;
        for (int k = 0; k < 8; k++) begin
            x = {l, 6'(k)} * 64'h9E3779B97F4A7C15;
            x = x ^ (x >> 31) ^ (64'(k + 1) * 64'hBF58476D1CE4E5B9);
            linedata[64*k +: 64] = x;
        end
    endfunction
    function automatic logic [255:0] descdata(input logic [57:0] l, input bit h);
        logic [511:0] d = linedata(l);
        return h ? d[511:256] : d[255:0];
    endfunction
    function automatic logic [57:0] mkbase(input int c, input int gen);
        return (58'(c + 1) << 32) | (58'(gen) << 16) | 58'(37 * c + 5);
    endfunction

    // ---- model state ------------------------------------------------------------------------------------------
    logic [57:0] base_m [CORES];
    bit          act_m [CORES], errd_m [CORES], held_m [CORES], rel_m [CORES], drop_pend [CORES], done_seen [CORES];
    int unsigned W_m [CORES], iss_m [CORES], accl_m [CORES], e_line [CORES], hcnt [CORES];
    bit          e_half [CORES];
    int          out_m [CORES], ep_m [CORES], gen_m [CORES], err_line [CORES], det_eline [CORES];
    int unsigned n_req [CORES], n_take [CORES], n_ret [CORES], n_fair [CORES];
    int          tile_out, cyc_n, fair_total;
    bit          fair_on;
    // memory model, per tag 0..31
    bit          m_busy [32], m_err [32];
    logic [57:0] m_line [32];
    int          m_due [32], m_core [32], m_ep [32];
    int unsigned m_lnum [32];
    // knobs
    bit          mon_on, mem_hold, defer_en, ctl_rand, auto_drop = 1'b1, auto_done = 1'b1, in_order;
    int          lat_min = 1, lat_max = 1, mr_pct = 100, ds_pct = 100, ctl_on = 1, ctl_off = 1, ctl_run, drop_dly = 3;
    int          err_core = -1, hold_core = -1, hold_ep;
    int unsigned err_at, hold_from;
    bit [CORES-1:0] defer_mask;
    // intake / ctl event queues (separate queues: bug 2)
    int          detq_c [$], detq_t [$], doneq_c [$], doneq_t [$];
    // pass-through request of the intake model
    bit          pt_pend, pt_err_in;
    bit          pt_idx_m;
    logic [57:0] pt_line_m;
    int          n_pt, n_ptret;
    // rg queue
    bit          rgq_w [$];
    logic [15:0] rgq_a [$];
    logic [63:0] rgq_v [$];
    int          rd_pend, rd_n;
    logic [63:0] rd_val;
    // expectations of the registered outputs for the next cycle
    bit          x_bad, x_rde, dq_v;
    int          dq_c;
    logic [31:0] dq_w;
    int          x_rde_c;
    // observations
    int          n_eret, n_bad, n_rde, n_defer, n_oth_held, n_stale, n_ooo, n_wd, n_dfire_pt_wait;
    int          lf_cyc [CORES], lr_cyc [CORES], last_db_cyc [CORES], last_lnum_ret [CORES];
    int          tk_core [$], tk_cyc [$];
    int          rr_c = -1, n_off, rgdb_cyc;   // RR test: the core watched, its offers at ds; cycle of the last doorbell write at the regs port

    function automatic int core_of(input logic [57:0] l);
        int c = int'(l[57:32]) - 1;
        if (c < 0 || c >= CORES) return -1;
        if (l - base_m[c] >= DL) return -1;
        return c;
    endfunction
    function automatic void clear_core(input int c);
        W_m[c] = 0; iss_m[c] = 0; accl_m[c] = 0; e_line[c] = 0; e_half[c] = 0; out_m[c] = 0; ep_m[c]++;
        errd_m[c] = 0; err_line[c] = -1; held_m[c] = 0; rel_m[c] = 0; hcnt[c] = 0;
    endfunction

    // ---- drive (cycle + 1) ----------------------------------------------------------------------------------------
    task automatic drive();
        int due [$];
        rg_valid = rgq_a.size() != 0;
        rg_be = 8'hFF;
        if (rg_valid) begin rg_write = rgq_w[0]; rg_addr = rgq_a[0]; rg_wdata = rgq_v[0]; end
        mr_ready = $urandom_range(1, 100) <= mr_pct;
        mrr_valid = 1'b0; mrr_err = 1'b0;
        if (!mem_hold) begin
            for (int t = 0; t < 32; t++)
                if (m_busy[t] && m_due[t] <= cyc_n &&
                    !(hold_core >= 0 && m_core[t] == hold_core && m_ep[t] == hold_ep && m_lnum[t] >= hold_from))
                    due.push_back(t);
            if (due.size() != 0) begin
                int t = due[0];
                if (!in_order) t = due[$urandom_range(0, due.size() - 1)];
                else foreach (due[i]) if (m_due[due[i]] < m_due[t]) t = due[i];
                mrr_valid = 1'b1; mrr_tag = 5'(t); mrr_data = linedata(m_line[t]); mrr_err = m_err[t];
            end
        end
        det_taken_v = detq_t.size() != 0 && detq_t[0] <= cyc_n;
        if (det_taken_v) det_taken_core = CW'(detq_c[0]);
        det_done_v = doneq_t.size() != 0 && doneq_t[0] <= cyc_n;
        if (det_done_v) det_done_core = CW'(doneq_c[0]);
        if (ctl_rand) begin   // the control queue opens and closes in runs of cycles
            if (ctl_run <= 0) begin
                ctl_open = !ctl_open;
                ctl_run = ctl_open ? $urandom_range(1, ctl_on) : $urandom_range(1, ctl_off);
            end
            ctl_run--;
        end
        // the "control descriptor" mark varies with the cumulative line (a 2-line ring has fixed contents);
        // fetch never looks at the op
        ds_defer = defer_en && ds_valid && defer_mask[ds_core] && (ds_desc[7] ^ ds_line[1]) && !ctl_open;
        ds_ready = !ds_defer && $urandom_range(1, 100) <= ds_pct;
        ptr_valid = pt_pend; ptr_line = pt_line_m; ptr_idx = pt_idx_m;
    endtask

    // ---- check and model update (cycle + 3) -----------------------------------------------------------------------
    task automatic sample();
        bit mfire = mr_valid && mr_ready, take = ds_valid && ds_ready, dbad = 1'b0, n_bad_x = 1'b0, n_rde_x = 1'b0;
        int dc = -1, n_rde_c = 0;
        logic [31:0] nw = 0;
        // registered outputs against last cycle's expectation
        `CHECK(bad_db_inc == x_bad, "B-013 bad doorbell counted, one cycle after its event")
        `CHECK(rd_err_v == x_rde && (!x_rde || rd_err_core == x_rde_c), "B-018 rd_err to regs one cycle after the return")
        n_bad += bad_db_inc; n_rde += rd_err_v;
        // register access
        if (rg_valid && rg_ready) begin
            if (!rgq_w[0]) rd_pend++;
            else if (rgq_a[0][5:0] == A_DOORBELL) rgdb_cyc = cyc_n;
            void'(rgq_w.pop_front()); void'(rgq_a.pop_front()); void'(rgq_v.pop_front());
        end
        if (rgr_valid) begin rd_val = rgr_data; rd_n++; rd_pend--; end
        // ds offer and take (B-016, B-017, B-019)
        if (ds_valid && ds_core == rr_c) n_off++;
        if (ds_valid) begin
            `CHECK(act_m[ds_core], "B-019 no descriptor of a core whose DETACH was taken or that is not active")
            if (held_m[ds_core]) begin
                `CHECK(rel_m[ds_core], "B-017 a deferred core is held until ctl_open")
                held_m[ds_core] = 0;
            end
        end
        if (take) begin
            int c = ds_core;
            `CHECK(ds_line == e_line[c] && ds_half == e_half[c], "B-016 B-017 ring order, half 0 then 1, each once")
            `CHECK(ds_desc == descdata(base_m[c] + 58'(ds_line % DL), ds_half), "B-017 descriptor of (core, line, half)")
            `CHECK(err_line[c] < 0 || ds_line < err_line[c], "B-018 the error line and later lines are discarded")
            for (int k = 0; k < CORES; k++) if (k != c && held_m[k]) n_oth_held++;
            e_half[c] = !ds_half;
            if (ds_half) begin e_line[c]++; accl_m[c]++; end
            n_take[c]++; tk_core.push_back(c); tk_cyc.push_back(cyc_n);
        end
        if (ds_valid && ds_defer) begin held_m[ds_core] = 1; rel_m[ds_core] = 0; n_defer++; end
        // doorbell event (B-013): fetch registers db_evt and applies it one cycle later (T9), decided with that
        // cycle's issued count and W; an event of a core cleared in its own cycle is dropped
        if (dq_v) begin
            logic [31:0] a, b;
            dc = dq_c; nw = dq_w;
            a = nw - iss_m[dc]; b = W_m[dc] - iss_m[dc];
            dbad = a > DL || a < b;
            n_bad_x = dbad;
        end
        dq_v = db_evt_v && !(det_taken_v && det_taken_core == db_evt_core) && !(reg_evt_v && reg_evt_core == db_evt_core);
        dq_c = db_evt_core; dq_w = db_evt_cnt[32:1];
        if (db_evt_v) last_db_cyc[db_evt_core] = cyc_n;
        // requests (B-014, B-015, B-016, B-020, B-021)
        if (mfire) begin
            int t = mr_tag;
            `CHECK(!m_busy[t], "B-021 each tag used by one request at a time")
            if (t >= 16) begin
                `CHECK(pt_pend && t == 16 + pt_idx_m && mr_line == pt_line_m, "B-020 pass-through read, tag 16 + idx")
                pt_pend = 0; m_core[t] = -1; m_err[t] = pt_err_in; n_pt++;
            end else begin
                int c = core_of(mr_line);
                `CHECK(t < FT, "B-014 descriptor tags 0..FETCH_TILE-1")
                `CHECK(!ptr_valid, "B-020 a pass-through read goes before the next descriptor fetch")
                `CHECK(c >= 0 && act_m[c] && core_act[c], "B-019 requests only for an ACTIVE core, inside its ring")
                if (c >= 0) `CHECK(!errd_m[c], "B-018 no request after the core's read error")
                if (c >= 0) begin
                    `CHECK(mr_line == base_m[c] + 58'(iss_m[c] % DL), "B-015 address = desc_base + (line mod DESC_LINES)")
                    `CHECK(W_m[c] - iss_m[c] >= 1 && W_m[c] - iss_m[c] <= DL, "B-015 never past the doorbell")
                    `CHECK(iss_m[c] - accl_m[c] < 4, "B-016 reorder line reserved at issue")
                    m_core[t] = c; m_ep[t] = ep_m[c]; m_lnum[t] = iss_m[c];
                    m_err[t] = c == err_core && iss_m[c] >= err_at;   // every line from err_at on fails
                    iss_m[c]++; out_m[c]++; tile_out++; n_req[c]++; lf_cyc[c] = cyc_n;
                    if (fair_on && fair_total < 10000) begin n_fair[c]++; fair_total++; end
                    `CHECK(out_m[c] <= FC, "B-014 at most FETCH_CORE outstanding per core")
                    `CHECK(tile_out <= FT, "B-014 at most FETCH_TILE outstanding per tile")
                end
            end
            m_busy[t] = 1; m_line[t] = mr_line; m_due[t] = cyc_n + $urandom_range(lat_min, lat_max);
        end
        if (dc >= 0 && !dbad) W_m[dc] = nw;
        // returns (B-018, B-019, B-020)
        `CHECK(ptp_valid == (mrr_valid && mrr_tag >= 16), "B-020 only pass-through returns go to intake")
        if (mrr_valid) begin
            int t = mrr_tag;
            `CHECK(m_busy[t], "B-021 a return only for an outstanding tag")
            m_busy[t] = 0;
            if (t >= 16) begin
                `CHECK(ptp_idx == t[0] && ptp_data == linedata(m_line[t]) && ptp_err == mrr_err, "B-020 data, error to intake")
                n_ptret++;
            end else begin
                int c = m_core[t];
                tile_out--;
                if (m_ep[t] == ep_m[c] && act_m[c]) begin
                    out_m[c]--; n_ret[c]++; lr_cyc[c] = cyc_n;
                    if (int'(m_lnum[t]) < last_lnum_ret[c]) n_ooo++;
                    last_lnum_ret[c] = m_lnum[t];
                    n_eret += mrr_err;
                    if (mrr_err && !errd_m[c]) begin
                        errd_m[c] = 1; err_line[c] = m_lnum[t];
                        if (!(det_taken_v && det_taken_core == c)) begin n_rde_x = 1; n_rde_c = c; end
                    end
                end else n_stale++;
            end
        end
        // DETACH taken (after this cycle's requests, returns and takes: a request now is dead, B-019)
        if (det_taken_v) begin
            int c = det_taken_core;
            if (ds_valid && ds_core == c && !take) n_wd++;
            act_m[c] = 0; det_eline[c] = e_line[c]; clear_core(c);
            void'(detq_c.pop_front()); void'(detq_t.pop_front());
            if (auto_done) begin doneq_c.push_back(c); doneq_t.push_back(cyc_n + 10); end
        end
        if (det_done_v) begin
            done_seen[det_done_core] = 1;
            void'(doneq_c.pop_front()); void'(doneq_t.pop_front());
        end
        if (reg_evt_v) begin act_m[reg_evt_core] = 1; clear_core(reg_evt_core); drop_pend[reg_evt_core] = 0; end
        for (int c = 0; c < CORES; c++) begin
            if (drop_req[c] && auto_drop && !drop_pend[c]) begin
                drop_pend[c] = 1; detq_c.push_back(c); detq_t.push_back(cyc_n + drop_dly);
            end
            if (held_m[c] && !(ds_valid && ds_defer && ds_core == c) && ctl_open) rel_m[c] = 1;
        end
        x_bad = n_bad_x; x_rde = n_rde_x; x_rde_c = n_rde_c;
        cyc_n++;
    endtask

    always begin
        @(negedge clk);
        #1;
        if (mon_on) drive();
        #2;
        if (mon_on) sample();
    end

    // ---- program helpers --------------------------------------------------------------------------------------
    task automatic cyc();
        @(negedge clk);
    endtask
    task automatic idle(int n);
        repeat (n) cyc();
    endtask
    task automatic rgw(int a, logic [63:0] v);
        rgq_w.push_back(1'b1); rgq_a.push_back(16'(a)); rgq_v.push_back(v);
    endtask
    task automatic rgr(int a, output logic [63:0] v);
        int n0 = rd_n;
        rgq_w.push_back(1'b0); rgq_a.push_back(16'(a)); rgq_v.push_back('0);
        `WAITC(rd_n > n0 && rgq_a.size() == 0 && rd_pend == 0, 200, "register read")
        v = rd_val;
    endtask
    task automatic rg_drain();
        `WAITC(rgq_a.size() == 0, 2000, "rg drain")
        idle(3);
    endtask
    task automatic reg_core(int c, int gen);   // block fields, then REGISTERED (design.md section 2)
        base_m[c] = mkbase(c, gen); gen_m[c] = gen;
        rgw(64 * c + 0, {base_m[c], 6'd0});
        rgw(64 * c + 8, {58'(c + 7), 6'd0});
        rgw(64 * c + 16, {32'(RL), 32'(DL)});
        rgw(64 * c + 24, 64'(c));
        rgw(64 * c + A_REGISTERED, 64'd1);
        rg_drain();
        `WAITC(act_m[c], 20, "registration")
    endtask
    task automatic dbell(int c, longint cnt);
        hcnt[c] = cnt; rgw(64 * c + A_DOORBELL, 64'(cnt));
    endtask
    task automatic topup(int c);   // the host writes W = issued + DESC_LINES when less than half a ring is ahead
        if (act_m[c] && !errd_m[c] && hcnt[c] / 2 - iss_m[c] < DL / 2 + 1) dbell(c, 2 * longint'(iss_m[c] + DL));
    endtask
    function automatic bit quiet();
        for (int t = 0; t < 32; t++) if (m_busy[t]) return 0;
        for (int c = 0; c < CORES; c++)
            if (act_m[c] && !errd_m[c] && !(e_line[c] == W_m[c] && !e_half[c])) return 0;
        return rgq_a.size() == 0 && !ds_valid && !pt_pend;
    endfunction
    task automatic wait_quiet(string m);
        rg_drain();
        `WAITC(quiet(), 200000, m)
        idle(2);
        `CHECK(quiet() && u_fe.tbusy_q == '0, "B-019 every tag free once all returns are in")
    endtask
    task automatic set_traffic(int lmin, int lmax, int mp, int dp);
        lat_min = lmin; lat_max = lmax; mr_pct = mp; ds_pct = dp;
    endtask
    task automatic pt_read(logic [57:0] l, bit idx, bit e);
        pt_line_m = l; pt_idx_m = idx; pt_err_in = e; pt_pend = 1;
    endtask

    // ---- directed phases --------------------------------------------------------------------------------------
    task automatic ph_latency();   // section 6: regs input to mr_valid 3, db_evt to mr_valid 2, mrr to ds_valid 2; 1 per cycle; RR unpack
        int t0, r0, k0, ca, cb;
        set_traffic(3, 3, 100, 100);
        dbell(0, 2);                                                   // W = 1
        `WAITC(n_req[0] == 1, 50, "first request")
        `CHECK(lf_cyc[0] == last_db_cyc[0] + 2, "budget: db_evt to mr_valid 2 cycles (event registered, T9)")
        // design.md section 6 submit leg: write at the regs input p, db_evt p+1, db_v_q p+2, mr_valid p+3 (this tb has no
        // tile skids); the tile adds the rg skid before (+1) and the mr skid after (+1): rg at port 0 to mr at port 5
        `CHECK(lf_cyc[0] == rgdb_cyc + 3, "budget: doorbell write at the regs input to mr_valid 3 cycles (5 at the tile ports with the rg and mr skids)")
        `WAITC(n_take[0] == 2, 50, "first line")
        `CHECK(tk_cyc[$-1] == lr_cyc[0] + 2 && tk_cyc[$] == lr_cyc[0] + 3, "budget: mrr to ds_valid 2, halves back to back")
        k0 = tk_cyc.size();
        dbell(0, 6);                                                   // two more lines
        `WAITC(n_take[0] == 6, 60, "two lines")
        if (FC > 1) begin   // two requests at once (FETCH_CORE 1 waits for the first return)
            `CHECK(tk_cyc[k0 + 3] == tk_cyc[k0] + 3, "budget: one descriptor per cycle from one core")
            `CHECK(lf_cyc[0] == last_db_cyc[0] + 3, "budget: one request per cycle")
        end
        // half-line doorbells: W = count / 2
        dbell(0, 7); rg_drain(); idle(8);
        `CHECK(n_req[0] == 3 && iss_m[0] == 3, "B-013 W = count / 2: a half line is not fetched")
        dbell(0, 8);
        `WAITC(n_take[0] == 8, 60, "the completed line")
        // unpack round robin: two cores with a line each in the buffer
        ca = 0; cb = CORES - 1;
        ds_pct = 0;
        dbell(ca, hcnt[ca] + 2); dbell(cb, hcnt[cb] + 2);
        `WAITC(n_ret[ca] == 5 && n_ret[cb] == 1, 60, "two lines in the buffers")
        idle(2);
        k0 = tk_core.size(); ds_pct = 100;
        `WAITC(tk_core.size() == k0 + 4, 20, "four descriptors")
        `CHECK(tk_core[k0] != tk_core[k0 + 1] && tk_core[k0] == tk_core[k0 + 2] && tk_core[k0 + 1] == tk_core[k0 + 3],
               "B-017 round robin over cores with a ready line")
        `CHECK(tk_cyc[k0 + 3] == tk_cyc[k0] + 3, "budget: ds 1 per cycle over two cores")
        wait_quiet("latency phase");
    endtask

    task automatic ph_bad_db();   // B-013: backwards, past the ring, behind W; equal and exactly a ring accepted
        logic [63:0] v0, v1;
        int b0, i0;
        set_traffic(2, 4, 100, 100);
        rgr(A_CNT_BAD_DB, v0);
        b0 = n_bad; i0 = iss_m[0];
        dbell(0, 2 * longint'(i0) - 2);                                // below issued
        dbell(0, 2 * longint'(i0 + DL + 1));                           // past the ring
        rg_drain(); idle(4);
        `CHECK(n_bad == b0 + 2 && iss_m[0] == i0 && W_m[0] == i0, "B-013 backward and past-ring doorbells ignored")
        mr_pct = 0;                                                    // hold the requests: issued stays at i0
        dbell(0, 2 * longint'(i0 + DL));                               // exactly one ring ahead: taken
        dbell(0, 2 * longint'(i0 + DL - 1));                           // behind W, ahead of issued: ignored
        dbell(0, 2 * longint'(i0 + DL) + 1);                           // same W: taken, not counted
        rg_drain(); idle(4);
        `CHECK(n_bad == b0 + 3 && W_m[0] == i0 + DL && iss_m[0] == i0, "B-013 a doorbell that does not move W forward")
        mr_pct = 100;
        wait_quiet("bad doorbells");
        `CHECK(iss_m[0] == i0 + DL, "B-015 exactly one ring fetched")
        idle(3);
        rgr(A_CNT_BAD_DB, v1);
        `CHECK(v1 == v0 + 3, "B-013 the bad_doorbell counter (regs counter 8) counts every ignored doorbell")
    endtask

    task automatic ph_limits();   // B-014 per core and per tile; B-016 reorder room reserved at issue
        int c0 = CORES / 2, k0;
        set_traffic(2, 2, 100, 100);
        mem_hold = 1;
        topup(c0);
        idle(30);
        k0 = n_req[c0]; idle(10);
        `CHECK(out_m[c0] == FC && n_req[c0] == k0, "B-014 one core stops at FETCH_CORE outstanding")
        for (int c = 0; c < CORES; c++) topup(c);
        rg_drain(); idle(40);
        `CHECK(tile_out == FT, "B-014 the tile stops at FETCH_TILE outstanding")
        for (int c = 0; c < CORES; c++) `CHECK(out_m[c] <= FC, "B-014 per core under the tile limit")
        mem_hold = 0;
        wait_quiet("limits");
        // reorder room: intake stopped, fast memory: a core stops at 4 lines not yet answered
        ds_pct = 0;
        repeat (4) begin
            dbell(c0, 2 * longint'(iss_m[c0] + DL));
            rg_drain(); idle(10);
        end
        `CHECK(iss_m[c0] - accl_m[c0] == 4 && out_m[c0] == 0, "B-016 at most 4 lines per core in flight or buffered")
        ds_pct = 100;
        wait_quiet("reorder room");
    endtask

    task automatic ph_pt();   // B-020: a pass-through read goes first, tags 16 and 17, data and error to intake
        int p0 = n_pt, r0 = n_rde;
        set_traffic(8, 8, 0, 100);
        for (int c = 0; c < CORES; c++) topup(c);
        rg_drain(); idle(3);
        `CHECK(mr_valid, "descriptor requests waiting")
        pt_read(58'h3_0000_0040, 1'b0, 1'b0);
        cyc(); mr_pct = 100;
        `WAITC(n_pt == p0 + 1, 20, "PT read 0")
        `WAITC(n_ptret == p0 + 1, 40, "PT return 0")
        pt_read(58'h3_0000_0041, 1'b1, 1'b1);
        `WAITC(n_ptret == p0 + 2, 60, "PT return 1")
        idle(3);
        `CHECK(n_rde == r0, "B-020 a pass-through read error goes to intake, not to regs")
        wait_quiet("pass-through");
    endtask

    task automatic ph_fair();   // B-014: 16 saturated cores, each 1/16 of 10,000 fetches +-1
        set_traffic(40, 60, 100, 100);
        for (int c = 0; c < CORES; c++) begin n_fair[c] = 0; topup(c); end
        rg_drain();
        fair_total = 0; fair_on = 1;
        while (fair_total < 10000) begin
            for (int c = 0; c < CORES; c++) topup(c);
            cyc();
        end
        fair_on = 0;
        for (int c = 0; c < CORES; c++)
            `CHECK(n_fair[c] >= 10000 / CORES - 1 && n_fair[c] <= 10000 / CORES + 1, "B-014 fairness: 1/16 of fetches +-1")
        wait_quiet("fairness");
    endtask

    task automatic ph_order(int nl);   // B-016 in order under random return order; ring wrap
        int ns = (CORES < 8) ? CORES : 8, a0 [CORES];
        int o0 = n_ooo;
        set_traffic(1, 40, 80, 60);
        for (int c = 0; c < ns; c++) a0[c] = accl_m[c];
        for (bit run = 1; run; ) begin
            run = 0;
            for (int c = 0; c < ns; c++) if (accl_m[c] - a0[c] < nl) begin run = 1; topup(c); end
            cyc();
        end
        wait_quiet("order");
        if (FC > 1) `CHECK(n_ooo > o0 + 50, "returns came out of order")
        for (int c = 0; c < ns; c++) `CHECK(e_line[c] > 3 * DL, "ring wrapped (cumulative line beyond 3 rings)")
    endtask

    task automatic ph_defer();   // B-017: a deferred control descriptor holds only its core, resumes at the same half
        int c0 = (CORES > 3) ? 3 : 1, d0 = n_defer, h0 = n_oth_held, t0 = n_take[c0];
        set_traffic(1, 10, 100, 100);
        defer_mask = '0; defer_mask[c0] = 1'b1; defer_en = 1; ctl_rand = 1; ctl_on = 12; ctl_off = 80;
        for (int i = 0; n_defer < d0 + 20 || n_take[c0] < t0 + 40; i++) begin
            if (i > 200000) $fatal(1, "TIMEOUT defer phase defers=%0d takes=%0d (%m)", n_defer - d0, n_take[c0] - t0);
            for (int c = 0; c < CORES; c++) topup(c);
            cyc();
        end
        ctl_rand = 0; ctl_open = 1;
        wait_quiet("defer");
        defer_en = 0; ctl_rand = 0; ctl_open = 1;
        `CHECK(n_oth_held > h0 + 100, "B-017 other cores are served while a core is held")
    endtask

    // design.md 1.2: the unpack round-robin pointer is not reset on ctl_open. One core is held (deferred control
    // descriptor), all others stay ready, and ctl_open opens for one cycle at a time. Every cycle loads one ready
    // core and moves the pointer past it; a reopening finds the pointer at a position unrelated to the last one, and
    // the held core wins when the pointer is on it, 1 in CORES (random gaps; a fixed even gap would only visit the
    // pointer values of one parity). A pointer reset to 0 on each opening finds it at 1 + the gap, never at the
    // last core, which is starved. 200 reopenings miss a 1/16 event with probability 2.5e-6 (1/2: 6e-61). The
    // fetch-side pointer (irr_q) is not looked at by ctl_open at all (elig has no ctl_open term): no gap there.
    task automatic ph_rr_open();
        int c0 = CORES - 1, o0;
        set_traffic(2, 4, 100, 100);
        ctl_rand = 0; ctl_open = 0;
        defer_mask = '0; defer_mask[c0] = 1'b1; defer_en = 1;
        for (int c = 0; c < CORES; c++) topup(c);
        `WAITC(held_m[c0], 5000, "held core deferred")
        rr_c = c0; o0 = n_off;
        for (int i = 0; i < 200; i++) begin
            for (int c = 0; c < CORES; c++) topup(c);
            ctl_open = 1; cyc();
            ctl_open = 0; repeat ($urandom_range(1, 4)) cyc();
        end
        rr_c = -1;
        `CHECK(n_off > o0, "design.md 1.2 the unpack round-robin pointer is not reset on ctl_open: the held core is served")
        defer_en = 0; ctl_open = 1;
        wait_quiet("rr open");
    endtask

    task automatic ph_err();   // B-018 / A-08: read error -> rd_err, drop, DETACH; earlier lines delivered
        int c0 = (CORES > 5) ? 5 : 1, r0 = n_rde, nl = (DL < 3) ? DL : 3, e0 = n_eret;
        set_traffic(10, 20, 100, 100);
        drop_dly = 60;
        err_core = c0; err_at = iss_m[c0] + 6;
        for (int i = 0; act_m[c0]; i++) begin
            if (i > 20000) $fatal(1, "TIMEOUT error phase (%m)");
            topup(c0);
            cyc();
        end
        err_core = -1; drop_dly = 3;
        `CHECK(n_rde == r0 + 1, "B-018 one rd_err per dropped core, also for several failed lines")
        if (FC > 1) `CHECK(n_eret > e0 + 1, "several failed lines of the core returned")
        `CHECK(det_eline[c0] == err_at, "B-018 every line before the error line delivered")
        `WAITC(done_seen[c0], 100, "det_done")
        wait_quiet("error");
        done_seen[c0] = 0;
        begin
            logic [63:0] v;
            idle(2);
            rgr(64 * c0 + A_REGISTERED, v);
            `CHECK(v == 0 && !core_act[c0], "B-018 the core was dropped (REGISTERED reads 0)")
        end
        reg_core(c0, gen_m[c0] + 1);                                   // a new ring
        dbell(c0, 2 * nl);
        wait_quiet("error, registered again");
        `CHECK(e_line[c0] == nl, "B-019 a new registration fetches from line 0")
    endtask

    task automatic ph_detach();   // B-019: DETACH with buffered lines, an offer and outstanding requests
        int c0 = (CORES > 6) ? 6 : 0, s0 = n_stale, w0 = n_wd, nb = (FC > 1) ? 2 : 1, r0 = n_ret[c0];
        set_traffic(2, 2, 100, 0);
        hold_core = c0; hold_ep = ep_m[c0]; hold_from = iss_m[c0] + nb;
        topup(c0); rg_drain();
        `WAITC(n_ret[c0] == r0 + nb && out_m[c0] == nb, 100, "lines buffered, lines out")
        idle(2);
        `CHECK(ds_valid && ds_core == c0, "an offer of the core is waiting")
        detq_c.push_back(c0); detq_t.push_back(cyc_n);
        `WAITC(!act_m[c0], 10, "DETACH taken")
        idle(5);
        `CHECK(n_wd == w0 + 1 && !(ds_valid && ds_core == c0), "B-019 the waiting offer is withdrawn")
        `WAITC(done_seen[c0], 100, "det_done")
        done_seen[c0] = 0; idle(2);
        reg_core(c0, gen_m[c0] + 1);
        dbell(c0, 4);
        ds_pct = 100;
        idle(30);
        hold_core = -1;                                                // the old requests return after the new ones
        wait_quiet("detach");
        `CHECK(n_stale == s0 + nb, "B-019 returns of the old registration discarded")
        `CHECK(e_line[c0] == 2, "B-019 the new registration delivers its own lines")
    endtask

    task automatic ph_det_fire();   // B-019: a request leaving in its core's DETACH cycle is dead; a doorbell event too
        int c0 = (CORES > 7) ? 7 : 1, c1 = (CORES > 8) ? 8 : 0, s0 = n_stale, td;
        logic [63:0] v;
        set_traffic(6, 6, 100, 100);
        while (iss_m[c0] % 4 != 0) begin                              // the dead request will name reorder line 0
            dbell(c0, 2 * longint'(iss_m[c0] + 1));
            wait_quiet("align");
        end
        mr_pct = 0;
        topup(c0); rg_drain(); idle(2);
        `CHECK(mr_valid && core_of(mr_line) == c0 && iss_m[c0] % 4 == 0, "the core's request is waiting")
        td = cyc_n; detq_c.push_back(c0); detq_t.push_back(td); mr_pct = 100;
        cyc();
        `CHECK(lf_cyc[c0] == td && !act_m[c0], "a request left in the cycle the DETACH was taken")
        `WAITC(n_stale == s0 + 1, 50, "the dead request returns while the core is DETACHING")
        idle(4);                                                       // a live return would offer line 0 (B-019 check)
        `WAITC(done_seen[c0], 100, "det_done")
        done_seen[c0] = 0; idle(2);
        reg_core(c0, gen_m[c0] + 1);
        repeat (3) begin
            dbell(c0, 2 * longint'(iss_m[c0] + DL));
            wait_quiet("lines after a dead request");
        end
        `CHECK(e_line[c0] == 3 * DL, "B-019 the new registration delivers its own lines")
        // a doorbell event in the cycle its core's DETACH is taken is dropped (not judged against the cleared core)
        while (iss_m[c1] <= DL) begin                                  // more than a ring fetched: W_new > DESC_LINES
            dbell(c1, 2 * longint'(iss_m[c1] + DL));
            wait_quiet("past one ring");
        end
        `CHECK(act_m[c1], "the core is active")
        rgw(64 * c1 + A_DOORBELL, 64'(2 * longint'(iss_m[c1] + 1)));
        do cyc(); while (rgq_a.size() != 0);
        `CHECK(db_evt_v && db_evt_core == c1, "the doorbell event is in this cycle")
        detq_c.push_back(c1); detq_t.push_back(cyc_n);
        `WAITC(done_seen[c1], 100, "det_done")
        done_seen[c1] = 0; idle(2);
        rgr(64 * c1 + A_REGISTERED, v);
        `CHECK(v == 0, "B-019 the core was detached")
        reg_core(c1, gen_m[c1] + 1);
        wait_quiet("detach with a doorbell");
    endtask

    task automatic ph_random(int n);
        int c;
        for (int i = 0; i < n; i++) begin
            if (i % 500 == 0) begin
                lat_min = $urandom_range(1, 10); lat_max = lat_min + $urandom_range(0, 60);
                mr_pct = $urandom_range(20, 100); ds_pct = $urandom_range(20, 100);
                in_order = $urandom_range(0, 3) == 0;
                defer_en = $urandom_range(0, 1); ctl_rand = 1; ctl_on = $urandom_range(1, 40); ctl_off = $urandom_range(1, 40);
                defer_mask = CORES'($urandom());
            end
            c = $urandom_range(0, CORES - 1);
            if ($urandom_range(1, 100) <= 6) topup(c);
            else if ($urandom_range(1, 1000) <= 4 && act_m[c] && !errd_m[c])
                dbell(c, hcnt[c] + 1);                                 // half lines
            else if ($urandom_range(1, 1000) <= 2 && act_m[c] && iss_m[c] > 0)
                rgw(64 * c + A_DOORBELL, 64'(2 * longint'(iss_m[c]) - 2));   // a backward doorbell (counted)
            if (!pt_pend && $urandom_range(1, 1000) <= 5) begin   // intake reissues a PT tag only after its return
                bit ix = 1'($urandom());
                if (!m_busy[16 + ix]) pt_read({16'h3, 42'($urandom())}, ix, $urandom_range(0, 9) == 0);
            end
            if (err_core < 0 && $urandom_range(1, 4000) == 1 && act_m[c] && !errd_m[c]) begin
                err_core = c; err_at = iss_m[c] + $urandom_range(0, 8);
            end
            if ($urandom_range(1, 6000) == 1 && act_m[c] && !drop_pend[c]) begin
                drop_pend[c] = 1; detq_c.push_back(c); detq_t.push_back(cyc_n + 1);   // a host DETACH
            end
            for (int k = 0; k < CORES; k++)
                if (done_seen[k]) begin
                    done_seen[k] = 0; if (err_core == k) err_core = -1;
                    gen_m[k]++; base_m[k] = mkbase(k, gen_m[k]);
                    rgw(64 * k + 0, {base_m[k], 6'd0}); rgw(64 * k + A_REGISTERED, 64'd1);
                end
            nrand++;
            cyc();
        end
        defer_en = 0; ctl_rand = 0; ctl_open = 1; in_order = 0; err_core = -1;
        set_traffic(1, 20, 100, 100);
        wait_quiet("random");
        for (int k = 0; k < CORES; k++) if (done_seen[k]) begin
            done_seen[k] = 0; gen_m[k]++; reg_core(k, gen_m[k]);
        end
        wait_quiet("random end");
    endtask

    initial begin
        checks = 0; nrand = 0;
        for (int c = 0; c < CORES; c++) begin
            err_line[c] = -1; last_lnum_ret[c] = -1; gen_m[c] = 0; base_m[c] = mkbase(c, 0);
        end
        repeat (20) @(negedge clk);
        rst_n = 1'b1;
        mon_on = 1;
        idle(2);
        for (int c = 0; c < CORES; c++) reg_core(c, 0);
        ph_latency();
        ph_bad_db();
        ph_limits();
        ph_pt();
        if (MUST) ph_fair();
        ph_order(MUST ? 3 * DL + 50 : 60);
        ph_defer();
        ph_rr_open();
        ph_err();
        ph_detach();
        ph_det_fire();
        ph_random(NRAND);
        begin   // a short run must fail: floors from ph_order (3 rings of lines, 2 descriptors per line) and the random phase
            int unsigned tk = 0, rq = 0;
            for (int c = 0; c < CORES; c++) begin tk += n_take[c]; rq += n_req[c]; end
            `CHECK(tk >= 2 * 3 * DL + NRAND / 100, "minimum descriptor takes in this world")
            `CHECK(rq >= 3 * DL + NRAND / 200, "minimum descriptor requests in this world")
        end
        `CHECK(n_defer > 0 && n_pt > 0 && n_stale > 0 && n_bad > 0 && n_rde >= 1 && n_wd > 0, "coverage of the phases")
        $display("fe_world CORES=%0d: checks=%0d cycles=%0d defers=%0d pt=%0d stale=%0d bad_db=%0d rd_err=%0d ooo=%0d",
                 CORES, checks, cyc_n, n_defer, n_pt, n_stale, n_bad, n_rde, n_ooo);
        done = 1'b1;
    end
endmodule

module tb_iau2_fetch;
    logic clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, checks;

    fe_world #(.CORES(16), .DL(256), .RL(4096), .FT(16), .FC(4), .MUST(1), .NRAND(30000)) u_must (.clk(clk));
    fe_world #(.CORES(2), .DL(2), .RL(8), .FT(2), .FC(1), .MUST(0), .NRAND(30000)) u_small (.clk(clk));

    initial begin
        `TB_BEGIN
        #1 wait (u_must.done && u_small.done);
        checks = u_must.checks + u_small.checks;
        `CHECK(u_must.nrand == u_must.NRAND && u_small.nrand == u_small.NRAND, "a world stopped before its random cycles")
        `TB_END("iau2_fetch")
    end
endmodule

`default_nettype wire
