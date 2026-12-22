// env.cpp: see tbenv.h.
#include "tbenv.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "Viau2_tile.h"
#include "Viau2_tile___024root.h"
#include "verilated.h"
#if defined(VM_COVERAGE) && VM_COVERAGE
#include "verilated_cov.h"
#endif

namespace iau2 {

// Port recording (Task 26): one text line per cycle, hex fields in the order of the two X lists, after the clk-low eval (inputs
// as the tile saw them, outputs as sampled); the header lines "# in ..." / "# out ..." name the fields. dump_full() is true once
// dump_max cycles are written (the perf recording ends there). dump_close() writes the footer "# end <cycles>" (gate_models.py
// refuses a file without it, so a truncated recording cannot replay) and returns false on a write error.
#define DUMP_IN(X) X(rst_n) X(rg_valid) X(rg_write) X(rg_addr) X(rg_be) X(rg_wdata) X(mr_ready) X(mrr_valid) X(mrr_tag) X(mrr_data) \
	X(mrr_err) X(mw_ready) X(dq_valid) X(dq_write) X(dq_addr) X(dq_len) X(dq_src) X(dq_tag) X(dq_wdata) X(dp_ready) X(db_ready)
#define DUMP_OUT(X) X(rg_ready) X(rg_rvalid) X(rg_rdata) X(mr_valid) X(mr_line) X(mr_tag) X(mw_valid) X(mw_line) X(mw_data) X(mw_be) \
	X(dq_ready) X(dp_valid) X(dp_data) X(dp_tag) X(dp_last) X(dp_err) X(db_valid) X(db_addr) X(db_data)
static FILE *g_dump = nullptr;
static uint64_t g_dump_n = 0, g_dump_max = ~0ull;
template <class T> static void dput(const T &v) { fprintf(g_dump, " %llx", (unsigned long long)v); }
template <size_t N> static void dput(const VlWide<N> &v)
{
	fputc(' ', g_dump);
	for (int i = (int)N - 1; i >= 0; i--) {
		fprintf(g_dump, i == (int)N - 1 ? "%x" : "%08x", (unsigned)v[i]);
	}
}
void dump_open(const char *path, uint64_t max)
{
	g_dump = fopen(path, "w");
	if (!g_dump) {
		perror(path);
		exit(2);
	}
	g_dump_max = max;
#define H(n) fprintf(g_dump, " " #n);
	fprintf(g_dump, "# in");
	DUMP_IN(H)
	fprintf(g_dump, "\n# out");
	DUMP_OUT(H)
	fprintf(g_dump, "\n");
#undef H
}
bool dump_full() { return g_dump && g_dump_n >= g_dump_max; }
uint64_t dump_cycles() { return g_dump_n; }
bool dump_close()
{
	if (!g_dump) {
		return false;
	}
	fprintf(g_dump, "# end %llu\n", (unsigned long long)g_dump_n);
	bool ok = !ferror(g_dump);
	ok = fclose(g_dump) == 0 && ok;
	g_dump = nullptr;
	return ok;
}
static void dump_cycle(Viau2_tile *top)
{
	if (!g_dump || g_dump_n >= g_dump_max) {
		return;
	}
#define P(n) dput(top->n);
	DUMP_IN(P)
	fputc('|', g_dump);
	DUMP_OUT(P)
	fputc('\n', g_dump);
#undef P
	g_dump_n++;
}

Env::Env(const TbCfg &c)
	: cfg(c), dr(c.b.ndrive()), mem(c.seed * 7 + 1), ssd(c.b, dr, rep, c.seed * 7 + 2), sb(c.b, rep, dr, &mem),
	  top(new Viau2_tile)
{
	mem.cfg = c.mem;
	mem.sb = &sb;
	ssd.cfg = c.ssd;
	ssd.sb = &sb;
	ssd.mem = &mem;
	bus.rep = &rep;
	for (uint32_t i = 0; i < c.ncores; i++) {
		cores.emplace_back(new Core((int)i, c.b, dr, mem, bus, rep, &sb));
		cores[i]->cfg = c.core;
		cores[i]->wl = c.wl;
		cores[i]->rng = Rng(c.seed * 131 + i);
	}
}

Env::~Env() { top->final(); }

// Inputs are all low and the clock runs in reset: rst_n is 0 before the first eval and for 20 cycles (T16 carry), and the
// tile's registered reset follows one edge later; rg_valid and dq_valid stay low until 2 edges after rst_n rises.
void Env::reset()
{
	top->rst_n = 0;
	top->clk = 0;
	top->rg_valid = 0;
	top->mr_ready = 0;
	top->mrr_valid = 0;
	top->mw_ready = 0;
	top->dq_valid = 0;
	top->dp_ready = 0;
	top->db_ready = 0;
	for (int i = 0; i < 20; i++) {
		top->clk = 0;
		top->eval();
		dump_cycle(top.get());
		top->clk = 1;
		top->eval();
	}
	top->rst_n = 1;
	for (int i = 0; i < 3; i++) {
		top->clk = 0;
		top->eval();
		dump_cycle(top.get());
		top->clk = 1;
		top->eval();
	}
}

void Env::tile_reset()
{
	if (!quiet()) {
		rep.fail("P", "tile reset while a face is busy");
	}
	sb.tile_reset();
	for (auto &c : cores) {
		c->st = Core::OFF;  // the registrations are gone (core blocks FREE)
	}
	for (DriveCfg &d : dr) {
		d.attached = false;  // drives unattached (design.md Reset)
	}
	reset();
	drives_ready = 0;
}

static_assert(sizeof(Viau2_tile::mrr_data) == 64 && sizeof(Viau2_tile::mw_data) == 64 && sizeof(Viau2_tile::dp_data) == 64 &&
		      sizeof(Viau2_tile::dq_wdata) == 16, "Verilated wide port sizes differ from the memcpy sizes in Env::step");
static_assert(sizeof(Ports::mrr_data) == 64 && sizeof(Ports::mw_data) == 64 && sizeof(Ports::dp_data) == 64 &&
		      sizeof(Ports::dq_wdata) == 16, "Ports buffer sizes differ from the memcpy sizes in Env::step");

void Env::config_drive(uint32_t d, bool attach, bool create, const DriveCfg *want)
{
	const Build &b = cfg.b;
	DriveCfg &dc = dr[d];
	dc.nsid = want ? want->nsid : d + 1;
	dc.lba_shift = want ? want->lba_shift : TB_LBA_SHIFT;
	dc.max_blocks = want ? want->max_blocks : cfg.max_blocks;
	dc.queues = want ? want->queues : cfg.queues ? cfg.queues : b.qpd;
	dc.attached = attach;
	uint32_t base = RTL_REG_DRV_BASE + d * RTL_REG_DRV_STRIDE;
	bus.write(base + RTL_REG_DRV_NSID, dc.nsid);
	bus.write(base + RTL_REG_DRV_MAX_BLOCKS, dc.max_blocks);
	bus.write(base + RTL_REG_DRV_CFG, (uint64_t)dc.queues << RTL_DCFG_QUEUES_LSB | dc.lba_shift << RTL_DCFG_LBA_SHIFT_LSB);
	if (attach) {
		bus.write(base + RTL_REG_DRV_ATTACH, 1ull << RTL_DATT_ATTACHED_LSB);
	}
	for (uint32_t y = 0; y < b.qpd; y++) {
		uint32_t q = d * b.qpd + y, qb = RTL_REG_Q_BASE + q * RTL_REG_Q_STRIDE;
		bus.write(qb + RTL_REG_Q_SQ_DB_ADDR, ssd_sq_db(b, q));
		bus.write(qb + RTL_REG_Q_CQ_DB_ADDR, ssd_cq_db(b, q));
		if (create && y < dc.queues) {
			bus.write(qb + RTL_REG_Q_STATE, 1);
			ssd.create((int)q);
			sb.queue_created((int)q);
		}
	}
}

void Env::bring_up()
{
	const Build &b = cfg.b;
	bus.write(RTL_REG_TICK_CYC, cfg.tick_cyc);  // before the cores start: the watchdog and the sweep run from here
	uint32_t nd = std::min(cfg.ndrives, b.ndrive());
	for (uint32_t d = 0; d < nd; d++) {
		config_drive(d, true, d != cfg.noq_drive);  // noq_drive: attached, no queue created, so the drive stays down (up 0)
		bus.read(RTL_REG_DRV_BASE + d * RTL_REG_DRV_STRIDE + RTL_REG_DRV_ATTACH, [this, d](uint64_t v) {
			bool noq = d == cfg.noq_drive;
			uint64_t want = (uint64_t)(noq ? RTL_GATE_NEW : RTL_GATE_RUN) << RTL_DATT_GATE_LSB |
					(uint64_t)(noq ? RTL_UP_NO : RTL_UP_ON) << RTL_DATT_UP_LSB | (1ull << RTL_DATT_ATTACHED_LSB);
			if (v != want) {
				rep.fail("P", "drive %u attach register reads 0x%llx, expected 0x%llx", d, (unsigned long long)v,
					 (unsigned long long)want);
			}
			drives_ready++;
		});
	}
	run_until([&] { return drives_ready == nd; }, 100000);
	started = true;
	for (uint32_t i = 0; i < cores.size() && i < cfg.cores_started; i++) {
		cores[i]->start(now);
	}
}

void Env::step()
{
	top->rg_valid = p.rg_valid;
	top->rg_write = p.rg_write;
	top->rg_addr = p.rg_addr;
	top->rg_be = p.rg_be;
	top->rg_wdata = p.rg_wdata;
	top->mr_ready = p.mr_ready;
	top->mrr_valid = p.mrr_valid;
	top->mrr_tag = p.mrr_tag;
	if (p.mrr_valid) {
		memcpy(top->mrr_data.data(), p.mrr_data.data(), 64);
	}
	top->mrr_err = p.mrr_err;
	top->mw_ready = p.mw_ready;
	top->dq_valid = p.dq_valid;
	top->dq_write = p.dq_write;
	top->dq_addr = p.dq_addr;
	top->dq_len = p.dq_len;
	top->dq_src = p.dq_src;
	top->dq_tag = p.dq_tag;
	memcpy(top->dq_wdata.data(), p.dq_wdata.data(), 16);
	top->dp_ready = p.dp_ready;
	top->db_ready = p.db_ready;
	top->clk = 0;
	top->eval();
	p.rg_ready = top->rg_ready;
	p.rg_rvalid = top->rg_rvalid;
	p.rg_rdata = top->rg_rdata;
	p.mr_valid = top->mr_valid;
	p.mr_line = top->mr_line;
	p.mr_tag = top->mr_tag;
	p.mw_valid = top->mw_valid;
	p.mw_line = top->mw_line;
	if (p.mw_valid) {
		memcpy(p.mw_data.data(), top->mw_data.data(), 64);
	}
	p.mw_be = top->mw_be;
	p.dq_ready = top->dq_ready;
	p.dp_valid = top->dp_valid;
	if (p.dp_valid) {
		memcpy(p.dp_data.data(), top->dp_data.data(), 64);
	}
	p.dp_tag = top->dp_tag;
	p.dp_last = top->dp_last;
	p.dp_err = top->dp_err;
	p.db_valid = top->db_valid;
	p.db_addr = top->db_addr;
	p.db_data = top->db_data;
	dump_cycle(top.get());
	rep.now = now;
	// ctl's det[c] (a DETACH executed, B-131), a public signal reached through the hierarchy (tile_tb.vlt)
	uint64_t det = top->rootp->iau2_tile__DOT__u_ct__DOT__det_q;
	for (uint32_t c = 0; c < cfg.b.cores; c++) {
		if ((det >> c & 1) && !(det_prev >> c & 1)) {
			sb.detach_exec((int)c);
			det_n[c]++;
		}
	}
	det_prev = det;
	// gotError is tested every 64 cycles (a stop is still reported within 64 cycles)
	if ((now & 63) == 0 && Verilated::gotError() && !sva_seen) {  // an SVA $error / $stop (fatalOnError is off): a failure of the run
		sva_seen = true;
		rep.fail("SVA", "SVA assertion or $stop fired (see the %%Error line above)");
	}
	st_rg += p.rg_valid && !p.rg_ready;
	st_mr += p.mr_valid && !p.mr_ready;
	st_mw += p.mw_valid && !p.mw_ready;
	st_dq += p.dq_valid && !p.dq_ready;
	st_dp += p.dp_valid && !p.dp_ready;
	st_db += p.db_valid && !p.db_ready;
	if (on_step) {
		on_step();
	}
	top->clk = 1;
	top->eval();
	bus.tick(p, now);
	mem.tick(p, now);
	ssd.tick(p, now);
	if (started) {
		for (auto &c : cores) {
			c->tick(now);
		}
	}
	now++;
}

bool Env::run_until(const std::function<bool()> &done, uint64_t max_cycles)
{
	for (uint64_t i = 0; i < max_cycles; i++) {
		if (done()) {
			return true;
		}
		if ((i & 63) == 0 && Verilated::gotFinish()) {  // every 64 cycles: a stop ends the run within 64 cycles
			return false;
		}
		step();
	}
	return done();
}

bool Env::cores_done() const
{
	for (auto &c : cores) {
		if (!c->done() || c->st == Core::PROBE) {
			return false;
		}
	}
	return true;
}

uint32_t Probe::downs_x(uint32_t d) const { return dsx[d]; }

template <class T> static uint64_t lo64(const T &x)
{
	uint64_t v = 0;
	memcpy(&v, &x, std::min(sizeof(T), sizeof(v)));
	return v;
}

// Intentionally RTL-internal: A-17 / A-21 evidence that no face shows (and the perf bench's port use, perf.cpp). Every signal below has a reader in scen_c.cpp (f9_reset), scen_f/g/h.cpp (ctl
// state of a window) or scen_h.cpp (sweep timing; bp2, ocontend, resv2 windows: bp_q and two SVA-side event wires). The
// queue 0 / 1 generate names (g_q__BRA__n__KET__) tie this to the must build's qtable; a rename or a missing signal is a compile error.
Probe Env::probe() const
{
	Probe r;
	auto *p = top->rootp;
	r.ct_xs = (uint32_t)lo64(p->iau2_tile__DOT__u_ct__DOT__xs_q);
	r.ct_dx = lo64(p->iau2_tile__DOT__u_ct__DOT__dx_q);
	memcpy(r.dsx, &p->iau2_tile__DOT__u_ct__DOT__dsx_q, std::min(sizeof(r.dsx), sizeof(p->iau2_tile__DOT__u_ct__DOT__dsx_q)));
	r.rs_qv = p->iau2_tile__DOT__u_rs__DOT__q_v_q;
	r.rs_qrs = p->iau2_tile__DOT__u_rs__DOT__q_rs_q;
	r.rs_rst2 = p->iau2_tile__DOT__u_rs__DOT__rst2_v;
	r.rs_ruv = p->iau2_tile__DOT__u_rs__DOT__ru_v;
	r.upto[0] = lo64(p->iau2_tile__DOT__u_qt__DOT__g_q__BRA__0__KET____DOT__upto_r);
	r.upto[1] = lo64(p->iau2_tile__DOT__u_qt__DOT__g_q__BRA__1__KET____DOT__upto_r);
	r.sw_ptr = (uint32_t)lo64(p->iau2_tile__DOT__u_ct__DOT__sw_ptr_q);
	r.sw_w2 = p->iau2_tile__DOT__u_ct__DOT__w2_q;
	r.sw_run = p->iau2_tile__DOT__u_ct__DOT__sw_run_q;
	r.sw_pend = p->iau2_tile__DOT__u_ct__DOT__sw_pend_q;
	r.tick = (uint32_t)lo64(p->iau2_tile__DOT__u_ct__DOT__tick_q);
	r.wk_slot = (uint32_t)lo64(p->iau2_tile__DOT__u_ct__DOT__op_slot_q);
	r.rs_bp = (uint32_t)lo64(p->iau2_tile__DOT__u_rs__DOT__bp_q);
	r.ocontend = p->iau2_tile__DOT__u_st__DOT__u_store_sva__DOT__w_ocontend;
	r.resv2 = (uint32_t)lo64(p->iau2_tile__DOT__u_rw__DOT__u_recw_sva__DOT__w_resv2);
	r.ph_rd = p->iau2_tile__DOT__u_st__DOT__ph_q;
	r.cmd_en = p->iau2_tile__DOT__u_st__DOT__cmd_en;
	r.ret_en = p->iau2_tile__DOT__u_st__DOT__ret_en;
	r.st_en = p->iau2_tile__DOT__u_st__DOT__st_en;
	r.ord_en = p->iau2_tile__DOT__u_st__DOT__ord_en;
	r.fl_en = p->iau2_tile__DOT__u_sl__DOT__fl_en;
	r.take = p->iau2_tile__DOT__u_sl__DOT__take_v;
	r.free = p->iau2_tile__DOT__u_sl__DOT__free_v;
	r.rqb_n = (uint32_t)lo64(p->iau2_tile__DOT__u_rs__DOT__rqb_n);
	return r;
}

bool Env::quiet(bool face) const
{
	return bus.idle() && (face ? ssd.face_idle() : ssd.idle()) && mem.outstanding() == 0 && !p.mw_valid && !p.mr_valid && !p.db_valid &&
	       !p.dq_valid;
}

void Env::finish_cov(const char *path)
{
#if defined(VM_COVERAGE) && VM_COVERAGE
	Verilated::threadContextp()->coveragep()->write(path);
#else
	fprintf(stderr, "COV ERROR --cov-file %s: this tile_tb is not a --cov build (sim/build.sh --cov), no coverage data\n", path);
	exit(2);
#endif
}

S8End s8_end(Env &e, bool claim_idle, bool finish)
{
	S8End r;
	const uint64_t t0 = e.now, bound = e.cfg.ssd.lat_hi + 3 * e.cfg.tick_cyc + DRAIN_SLACK;
	uint64_t quiet = 0;
	while (quiet < DRAIN_QUIET && e.now - t0 < bound + DRAIN_QUIET && !Verilated::gotFinish()) {
		e.step();
		quiet = e.quiet() ? quiet + 1 : 0;
	}
	r.idle = quiet >= DRAIN_QUIET;
	const uint64_t drained_at = e.now - t0 - quiet;
	std::vector<uint32_t> ks(std::begin(S8_CNTS), std::end(S8_CNTS));
	ks.insert(ks.end(), std::begin(S8_EXTRA), std::end(S8_EXTRA));
	auto rd = std::make_shared<std::pair<size_t, std::map<uint32_t, uint64_t>>>();  // outlives a read that never answers
	for (uint32_t k : ks) {
		e.bus.read(RTL_REG_CNT_BASE + k * RTL_REG_CNT_STRIDE, [rd, k](uint64_t v) {
			rd->second[k] = v;
			rd->first++;
		});
	}
	e.run_until([&] { return rd->first == ks.size(); }, e.cfg.max_cycles);
	r.got = rd->first == ks.size();
	r.cv = rd->second;
	e.sb.drain(claim_idle && r.idle, drained_at, bound, (uint32_t)r.cv[RTL_CNT_QUARANTINED]);
	if (finish) {
		e.sb.finish();
	}
	return r;
}

}  // namespace iau2
