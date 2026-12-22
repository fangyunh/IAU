// scen_e.cpp: directed scenarios of the coverage closure (plan Task 20 part b): reg_read, sd_wait. V5.5: every expected value is
// written from design.md (section 2 register map, B-lines named per scenario), never copied from a run. Hang bounds: each config()
// sets c.max_cycles.
#include "scen_tk.h"

namespace iau2 {
namespace {

constexpr uint32_t REG_W = 8;  // a register word (design.md section 2): the offset past a block's last register is unmapped

// ---------------------------------------------------------------------------------------------------------- reg_read
// B-001..B-003, B-008..B-010, B-013, B-037, B-126 at the tile: every register reads back as design.md section 2 says, every
// unmapped address reads 0, the writes the map ignores leave the word unchanged. Each FREE core block takes valid fields (they read
// back) and then a wrong CORE_ID, staying FREE (REGISTERED 0); then core 0 registers. Core 0 ACTIVE (fields as registered,
// DOORBELL = the last count rung, REGISTERED 1; a nonzero REGISTERED write is ignored and counted, CTRL bit 0 clears the counters);
// core 1 FREE; attached drive 0 (NSID, MAX_BLOCKS, CFG as written, ATTACH {RUN, up 1, attached}, config and ATTACH := 0 writes
// ignored); on the must build drive 1 unattached (config RW, ATTACH 0; DRIVE_RETRY_ALL of it answered Invalid Namespace or
// Format), then attached with QUEUES 2 (gate NEW, up 0): one queue created and deleted again leaves it NEW, up 0 (section 3);
// queue 0 created (addresses as written, STATE 1, address writes ignored), a queue of drive 1 STATE 0 with RW addresses; TICK_CYC
// [31:0] (0 reads back 0: watchdog off), HOLD_CYC [15:0], CTRL bit 1 shut = 0; a counter write is ignored; a doorbell that moves
// back is ignored and counted (bad_doorbell 1); RETRY of slot SLOTS and of a slot not in use count stale 2 and nothing else; the
// blocks, drives, queues and counters above the build's counts read 0. Then IOs still complete.
static void rr2_cfg(TbCfg &c)
{
	c.max_cycles = 500000;  // hang bound per wait, about 10 to 40 times the cycles a pass takes
	c.ncores = 2;
	c.cores_started = 0;
	c.ndrives = 1;
}
static void rr2_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const Build &b = e.cfg.b;
	Core &k0 = *e.cores[0];
	auto rd = [&](uint32_t a, uint64_t want, const char *what) {
		uint64_t v = rdreg(e, a);
		t.ck(v == want, "%s (0x%x) reads 0x%llx, want 0x%llx", what, a, (unsigned long long)v, (unsigned long long)want);
	};
	// FREE core blocks: valid fields, then a wrong CORE_ID (validation fails, nothing registers: B-002, B-003)
	for (uint32_t n = 0; n < b.cores; n++) {
		const uint32_t blk = RTL_REG_CORE_BASE + n * RTL_REG_STRIDE;
		const uint64_t D = 0x100000000ull + (uint64_t)n * 0x1000000, R = D + 0x800000;
		e.bus.write(blk + RTL_REG_DESC_ADDR, D);
		e.bus.write(blk + RTL_REG_REC_ADDR, R);
		e.bus.write32(blk + RTL_REG_DESC_LINES, b.desc_lines);
		e.bus.write32(blk + RTL_REG_REC_LINES, b.rec_lines);
		e.bus.write32(blk + RTL_REG_CORE_ID, n);
		rd(blk + RTL_REG_DESC_ADDR, D, "FREE block DESC_ADDR");
		rd(blk + RTL_REG_REC_ADDR, R, "FREE block REC_ADDR");
		rd(blk + RTL_REG_DESC_LINES, (uint64_t)b.rec_lines << 32 | b.desc_lines, "FREE block DESC_LINES / REC_LINES");
		e.bus.write32(blk + RTL_REG_CORE_ID, n + 1);
		rd(blk + RTL_REG_CORE_ID, n + 1, "FREE block CORE_ID");
		rd(blk + RTL_REG_REGISTERED, 0, "FREE block REGISTERED");
	}
	k0.start(e.now);
	h.wait([&] { return k0.st == Core::ACTIVE; }, "core 0 to register");
	// core blocks
	rd(k0.blk + RTL_REG_DESC_ADDR, k0.desc_base, "core 0 DESC_ADDR");
	rd(k0.blk + RTL_REG_REC_ADDR, k0.rec_base, "core 0 REC_ADDR");
	rd(k0.blk + RTL_REG_DESC_LINES, (uint64_t)b.rec_lines << 32 | b.desc_lines, "core 0 DESC_LINES / REC_LINES");
	rd(k0.blk + RTL_REG_CORE_ID, 0, "core 0 CORE_ID");
	rd(k0.blk + RTL_REG_DOORBELL, k0.rung, "core 0 DOORBELL");
	rd(k0.blk + RTL_REG_REGISTERED, 1, "core 0 REGISTERED");
	rd(e.cores[1]->blk + RTL_REG_REGISTERED, 0, "core 1 REGISTERED (FREE)");
	rd(k0.blk + RTL_REG_REGISTERED + REG_W, 0, "core 0 block word after REGISTERED (unmapped)");
	if (b.cores < RTL_CORES_MAX) {
		rd(RTL_REG_CORE_BASE + b.cores * RTL_REG_STRIDE + RTL_REG_DESC_ADDR, 0, "core block above CORES");
	}
	// counters: an ignored nonzero REGISTERED write counts bad_cfg, CTRL bit 0 clears, a counter write is ignored
	e.bus.write(k0.blk + RTL_REG_REGISTERED, 1);  // counters may read a few cycles late (B-011)
	h.wait([&] { return h.cnt(RTL_CNT_BAD_CFG) == 1; }, "bad_cfg to count the nonzero REGISTERED write on ACTIVE core 0");
	e.bus.write(RTL_REG_CTRL, 1ull << RTL_CTRL_CLEAR_LSB);
	h.wait([&] { return h.cnt(RTL_CNT_BAD_CFG) == 0; }, "CTRL clear to zero bad_cfg");
	e.bus.write(RTL_REG_CNT_BASE + RTL_CNT_BAD_CFG * RTL_REG_CNT_STRIDE, 5);  // read-only
	t.ck(h.cnt(RTL_CNT_BAD_CFG) == 0, "a write changed the read-only bad_cfg counter");
	rd(RTL_REG_CNT_BASE + RTL_CNT_N * RTL_REG_CNT_STRIDE, 0, "counter above CNT_N");
	// drives
	const uint32_t d0 = RTL_REG_DRV_BASE;
	const DriveCfg &dc = e.dr[0];
	const uint64_t cfg0 = (uint64_t)dc.queues << RTL_DCFG_QUEUES_LSB | (uint64_t)dc.lba_shift << RTL_DCFG_LBA_SHIFT_LSB;
	rd(d0 + RTL_REG_DRV_NSID, dc.nsid, "drive 0 NSID");
	rd(d0 + RTL_REG_DRV_MAX_BLOCKS, dc.max_blocks, "drive 0 MAX_BLOCKS");
	rd(d0 + RTL_REG_DRV_CFG, cfg0, "drive 0 CFG");
	rd(d0 + RTL_REG_DRV_ATTACH, H::att_want(RTL_GATE_RUN, RTL_UP_ON), "drive 0 ATTACH");
	e.bus.write(d0 + RTL_REG_DRV_NSID, dc.nsid + 7);  // ignored while attached
	e.bus.write(d0 + RTL_REG_DRV_ATTACH, 0);          // ignored (no detach before reset)
	rd(d0 + RTL_REG_DRV_NSID, dc.nsid, "drive 0 NSID after a write while attached");
	rd(d0 + RTL_REG_DRV_ATTACH, H::att_want(RTL_GATE_RUN, RTL_UP_ON), "drive 0 ATTACH after ATTACH := 0");
	if (b.ndrive() > 1) {
		const uint32_t du = RTL_REG_DRV_BASE + 1 * RTL_REG_DRV_STRIDE, qu = h.qreg(1 * b.qpd);
		const uint64_t cfgu = (uint64_t)b.qpd << RTL_DCFG_QUEUES_LSB | 12ull << RTL_DCFG_LBA_SHIFT_LSB;
		e.bus.write(du + RTL_REG_DRV_NSID, 0x89ABCDEFull);
		e.bus.write(du + RTL_REG_DRV_MAX_BLOCKS, 77);
		e.bus.write(du + RTL_REG_DRV_CFG, cfgu);
		rd(du + RTL_REG_DRV_NSID, 0x89ABCDEFull, "unattached drive 1 NSID");
		rd(du + RTL_REG_DRV_MAX_BLOCKS, 77, "unattached drive 1 MAX_BLOCKS");
		rd(du + RTL_REG_DRV_CFG, cfgu, "unattached drive 1 CFG");
		rd(du + RTL_REG_DRV_ATTACH, 0, "unattached drive 1 ATTACH");
		h.ans(h.ctl(0, RTL_OP_DRIVE_RETRY_ALL, 1), NVME_ST_INVALID_NS_FORMAT, "DRIVE_RETRY_ALL of an unattached drive");
		e.bus.write(qu + RTL_REG_Q_SQ_DB_ADDR, 0x1122334455667700ull);  // its first queue: STATE 0, addresses RW
		e.bus.write(qu + RTL_REG_Q_CQ_DB_ADDR, 0x0123456789ABCD08ull);
		rd(qu + RTL_REG_Q_SQ_DB_ADDR, 0x1122334455667700ull, "queue of drive 1 SQ_DB_ADDR");
		rd(qu + RTL_REG_Q_CQ_DB_ADDR, 0x0123456789ABCD08ull, "queue of drive 1 CQ_DB_ADDR");
		rd(qu + RTL_REG_Q_STATE, 0, "queue of drive 1 STATE");
		// attach (gate NEW, up 0), create one of its two queues (still NEW), delete it again: NEW stays (section 3)
		e.bus.write(du + RTL_REG_DRV_ATTACH, 1ull << RTL_DATT_ATTACHED_LSB);
		h.att_is(1, RTL_GATE_NEW, RTL_UP_NO, "drive 1 attached");
		e.bus.write(qu + RTL_REG_Q_STATE, 1);
		rd(qu + RTL_REG_Q_STATE, 1, "queue of drive 1 STATE after create");
		h.att_is(1, RTL_GATE_NEW, RTL_UP_NO, "drive 1 with one of two queues created");
		e.bus.write(qu + RTL_REG_Q_STATE, 0);
		rd(qu + RTL_REG_Q_STATE, 0, "queue of drive 1 STATE after delete");
		h.att_is(1, RTL_GATE_NEW, RTL_UP_NO, "drive 1 after a delete while NEW");
	}
	if (RTL_REG_DRV_BASE + b.ndrive() * RTL_REG_DRV_STRIDE < RTL_REG_Q_BASE) {
		rd(RTL_REG_DRV_BASE + b.ndrive() * RTL_REG_DRV_STRIDE + RTL_REG_DRV_NSID, 0, "drive above NDRIVE");
	}
	// queues
	const uint32_t q0 = h.qreg(0);
	rd(q0 + RTL_REG_Q_SQ_DB_ADDR, ssd_sq_db(b, 0), "queue 0 SQ_DB_ADDR");
	rd(q0 + RTL_REG_Q_CQ_DB_ADDR, ssd_cq_db(b, 0), "queue 0 CQ_DB_ADDR");
	rd(q0 + RTL_REG_Q_STATE, 1, "queue 0 STATE");
	e.bus.write(q0 + RTL_REG_Q_SQ_DB_ADDR, 0x40);  // ignored while STATE = 1
	rd(q0 + RTL_REG_Q_SQ_DB_ADDR, ssd_sq_db(b, 0), "queue 0 SQ_DB_ADDR after a write while created");
	rd(q0 + RTL_REG_Q_STATE + REG_W, 0, "queue 0 word after STATE (unmapped)");
	if (RTL_REG_Q_BASE + b.nq * RTL_REG_Q_STRIDE < RTL_REG_TILE_BASE) {
		rd(h.qreg(b.nq) + RTL_REG_Q_SQ_DB_ADDR, 0, "queue above NQ");
	}
	// tile settings
	rd(RTL_REG_TICK_CYC, e.cfg.tick_cyc, "TICK_CYC");
	e.bus.write(RTL_REG_TICK_CYC, 0);
	rd(RTL_REG_TICK_CYC, 0, "TICK_CYC 0 (watchdog off)");
	e.bus.write(RTL_REG_TICK_CYC, (1ull << 40) | e.cfg.tick_cyc);
	rd(RTL_REG_TICK_CYC, e.cfg.tick_cyc & ((1ull << RTL_TICK_W) - 1), "TICK_CYC after a write with bit 40 set");
	e.bus.write(RTL_REG_HOLD_CYC, 0x12345);
	rd(RTL_REG_HOLD_CYC, 0x12345 & ((1u << RTL_HOLD_W) - 1), "HOLD_CYC [15:0]");
	e.bus.write(RTL_REG_HOLD_CYC, 0);
	rd(RTL_REG_HOLD_CYC, 0, "HOLD_CYC after 0");
	rd(RTL_REG_CTRL, 0, "CTRL (not shut)");
	rd(RTL_REG_CTRL + REG_W, 0, "tile word after CTRL (unmapped)");
	// a doorbell that moves back (B-013): ignored and counted; stale decisions (B-037): counted, nothing queued
	e.bus.write(k0.blk + RTL_REG_DOORBELL, 0);
	h.wait([&] { return h.cnt(RTL_CNT_BAD_DOORBELL) == 1; }, "bad_doorbell to count the doorbell that moves back");
	h.put(0, mk_desc(RTL_OP_RETRY, 0, 0, 0, 0, 0, b.slots, 0, 0));      // slot SLOTS: no slot
	h.put(0, mk_desc(RTL_OP_GIVEUP, 0, 0, 0, 0, 0, b.slots - 1, 0, 0));  // a slot not in use
	k0.ring(e.now);
	h.wait([&] { return h.cnt(RTL_CNT_STALE) == 2; }, "stale to count both decisions");
	// the tile still serves IOs
	std::vector<H::Io> v = h.burst(0, 0, 8);
	h.wait_ok(v, "IOs after the register reads");
	t.cmds_done("reg_read");
	sc.exact[RTL_CNT_BAD_DOORBELL] = 1;
	sc.exact[RTL_CNT_STALE] = 2;
	t.min_events("S1", v.size());
	t.min_events("S3", v.size());
}

// ----------------------------------------------------------------------------------------------------------- sd_wait
// B-132 / A-05 (SHUTDOWN mark-waiting), B-076 (a doorbell announces appended only at its push): N IOs are read by their drives
// (long latency keeps them in flight), then the SSD stops taking doorbells (db_ready 0) and M more IOs are taken. Only the doorbells
// that enter the 2-entry db crossing buffer announce, one per new IO here (pushes follow each append): the rest stay never announced.
// SHUTDOWN then ends all N + M (answer cdw0 = N + M, one ABORTED exception with the descriptor's status each); the never-announced
// ones (WAIT) are freed, every announced one is quarantined (gauge G = N + A). With doorbells flowing again the drive reads only
// the A announced commands, completes them late (LATE = N + A) and the gauge falls to 0; the W = M - A others are never read.
// Small build (4 slots; core 0 holds GUAR + the pool = 3): N = 0, M = 3, so one IO past the 2 announced ones is marked WAIT.
static void sw_cfg(TbCfg &c)
{
	const bool full = c.b.is_must_size();
	cfg_cores(c, 1, 1);
	c.max_cycles = 3000000;  // hang bound per wait: the drive's late completions come 200 K cycles after the reads
	c.ssd.lat_lo = c.ssd.lat_hi = full ? 200000 : 30000;
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
}
static void sw_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	Core &k = *e.cores[0];
	const bool full = e.cfg.b.is_must_size();
	const uint32_t N = full ? 8 : 0, M = full ? 16 : 3;
	std::vector<H::Io> v;
	for (uint32_t i = 0; i < N; i++) {
		v.push_back(h.mk(0, 0));
		h.put(0, v.back().d);
	}
	k.ring(e.now);
	h.wait([&] { return t.n_cmds >= N; }, "the drive to read the first IOs");
	e.ssd.cfg.db_bp_pct = 100;
	for (uint32_t i = 0; i < M; i++) {
		v.push_back(h.mk(0, 0));
		h.put(0, v.back().d);
	}
	k.ring(e.now);
	settle(e, 20000);  // fetch and intake of M descriptors take well under 2,000 cycles at a 150-cycle line fetch
	Obs o = h.ans(h.ctl(0, RTL_OP_SHUTDOWN, 0, 0, ST_ABORT_REQ), 0, "SHUTDOWN");
	t.ck(o.cdw0 == N + M, "SHUTDOWN: cdw0 %u, want %u IOs ended", o.cdw0, N + M);
	h.wait_done(v, "an ABORTED record per IO");
	for (const H::Io &i : v) {
		const Obs &x = t.obs[i.cb];
		t.ck(x.kind == RTL_X_ABORTED && x.st == ST_ABORT_REQ, "IO 0x%llx: kind %d status 0x%x, want ABORTED with status 0x%x",
		     (unsigned long long)i.cb, x.kind, x.st, (unsigned)ST_ABORT_REQ);
	}
	const uint64_t g = h.cnt(RTL_CNT_QUARANTINED), a = RTL_SKID_N, w = M - a;  // the db crossing buffer's entries announce (B-076)
	t.ck(g == N + a, "quarantined gauge %llu, want N = %u plus the %llu announced of M = %u", (unsigned long long)g, N, (unsigned long long)a, M);
	e.ssd.cfg.db_bp_pct = 0;
	h.gauge_zero("late completions of the announced IOs");
	uint64_t unseen = 0;
	for (auto &kv : t.want) {
		unseen += kv.second.size();
	}
	t.ck(unseen == w && t.n_cmds == t.n_want - w, "the drive read %llu commands with %llu never read, want %llu read and %llu (WAIT) not",
	     (unsigned long long)t.n_cmds, (unsigned long long)unseen, (unsigned long long)(N + a), (unsigned long long)w);
	printf("sd_wait: N %u, M %u: quarantined %llu (announced %llu of M), WAIT %llu, commands read %llu\n", N, M, (unsigned long long)g,
	       (unsigned long long)a, (unsigned long long)w, (unsigned long long)t.n_cmds);
	sc.exact[RTL_CNT_LATE] = N + a;
	t.min_events("S1", N + M);
	t.min_events("S2", N + M);
	t.min_events("S3", N + a);
}

static const Scen TABLE[] = {
	{"reg_read", false, rr2_cfg, rr2_run, nullptr},
	{"sd_wait", false, sw_cfg, sw_run, nullptr},
};
static const ScenReg reg(TABLE);

}  // namespace
}  // namespace iau2
