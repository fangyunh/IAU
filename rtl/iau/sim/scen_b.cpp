// scen_b.cpp: directed scenarios, part a, refusals and environment (plan Task 18): bad_desc, reg_refuse, wrap, backpressure.
// V5.5: every expected value below is written from the spec and the decisions named in the comment above each scenario (NVMe
// base 1.4 and NVM Command Set 1.0 for command words and PRP/SGL rules, review/decisions.md D-0xx and design.md B-0xx for the
// IAU's own rules), never copied from a run of the RTL or the C model. The scoreboard (sb.cpp) checks every IO on top of this;
// the asserts here are the scenario's own outcomes (statuses, whole command words, counts) and "SCEN" failures in the report.
// Seeds: a scenario that is "randomized" in its table row runs seeds 1-3; its comment says what the seed varies. Hang bounds:
// each config() sets c.max_cycles (the bound of every wait in the run, --max-cycles overrides it).
#include "scen_tk.h"

namespace iau2 {
namespace {

// --------------------------------------------------------------------------------------------------------- bad_desc
// D-035 / D-037 / B-023..B-030: each refusal cause answers a bad-descriptor exception (kind BAD_DESC) with its status and DNR set
// (bit 15), echoing cb_idx and the drive, and the drive never sees a command. Precedence: Invalid Opcode (SC 01h, op 9..7Fh and
// above 87h) > Invalid Namespace or Format (SC 0Bh, drive not attached or >= NDRIVE) > Invalid Field (SC 02h: read, write,
// compare above MAX_BLOCKS blocks (LIST or not); dataset management above 256 ranges; pass-through at a non-8-byte-aligned
// address) > BUSY Namespace Not Ready (260 = SC 82h, a drive not up: no queue created) > BUSY 0. Write zeroes, verify and a
// 256-range deallocate are not checked against MAX_BLOCKS and pass. The two BUSY IOs are resent by the driver model each
// time (D-042) and complete once the drive's queues are created and it is up (D-039: a drive takes IOs only once all its
// queues exist).
static void bd_cfg(TbCfg &c)
{
	c.max_cycles = 1000000;  // hang bound per wait, about 10 to 40 times the cycles a pass takes
	c.ncores = 1;
	c.max_blocks = 1024;
	c.ndrives = c.b.ndrive() >= 3 ? 3 : 1;
	c.noq_drive = c.b.ndrive() >= 3 ? 2 : ~0u;
}
static void bd_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	const bool noq = e.cfg.noq_drive != ~0u;
	const uint32_t U = e.cfg.ndrives, A = 0;  // U: the first drive that is not attached
	const uint16_t ST_OP = NVME_ST_INVALID_OPCODE, ST_NS = NVME_ST_INVALID_NS_FORMAT, ST_FLD = NVME_ST_INVALID_FIELD;
	std::vector<std::deque<Desc>> q(1);
	struct C {
		uint64_t cb;
		uint16_t st;
		uint32_t drive;
		bool busy;
	};
	std::vector<C> bads;
	std::vector<uint64_t> goods;
	auto bad = [&](uint32_t op, uint32_t flags, uint32_t drive, uint32_t blocks, uint16_t st, bool busy = false) {
		uint64_t cb;
		uint64_t s = t.seq + 1;
		q[0].push_back(t.io(0, op, flags, drive, blocks, (uint64_t)s << 12, t.dbuf(0, s), 0, cb, op == RTL_OP_DSM ? blocks - 1 : ~0u));
		bads.push_back({cb, st, drive, busy});
	};
	for (uint32_t op : {9u, 0x10u, 0x7Fu, 0x88u, 0xFFu}) {
		bad(op, 0, A, 8, ST_OP);
	}
	bad(RTL_OP_READ, 0, U, 8, ST_NS);
	bad(RTL_OP_WRITE, 0, U, 8, ST_NS);
	bad(RTL_OP_READ, 0, 100, 8, ST_NS);
	bad(0x10, 0, U, 8, ST_OP);               // opcode before namespace
	bad(RTL_OP_READ, 0, U, 1025, ST_NS);     // namespace before field
	bad(RTL_OP_READ, 0, A, 1025, ST_FLD);
	bad(RTL_OP_WRITE, 0, A, 1025, ST_FLD);
	bad(RTL_OP_COMPARE, 0, A, 1025, ST_FLD);
	bad(RTL_OP_READ, RTL_F_LIST, A, 1025, ST_FLD);
	bad(RTL_OP_DSM, 0, A, 257, ST_FLD);      // 257 ranges: count field 256
	{  // pass-through at a 4-byte aligned address (the command itself is valid)
		uint64_t cb, s = t.seq + 1, buf = t.scr(0, s) + 4;
		uint8_t c[64] = {};
		pb(c, FLD(NVC_OPC), 0xC1);
		pb(c, FLD(NVC_NSID), 1);
		e.mem.wr(buf, c, 64);
		q[0].push_back(t.io(0, RTL_OP_PASSTHRU, 0, A, 1, 0, buf, 0, cb, 0));
		bads.push_back({cb, ST_FLD, A, false});
	}
	if (noq) {
		bad(0x10, 0, 2, 8, ST_OP);               // bad before busy
		bad(RTL_OP_READ, 0, 2, 1025, ST_FLD);    // bad before busy
		bad(RTL_OP_DSM, 0, 2, 257, ST_FLD);
	}
	// the ones that pass: a 1,024-block read (exactly MAX_BLOCKS), write zeroes and verify of 2,000 blocks, a 256-range deallocate
	{
		uint64_t cb, s = t.seq + 1, lba = (uint64_t)s << 12, buf = t.dbuf(0, s);
		q[0].push_back(t.io(0, RTL_OP_READ, 0, A, 1024, lba, buf, 0, cb));
		goods.push_back(cb);
		bool l;
		F rf = rw_exp(NOPC_READ, A, lba, 1024, 0, buf, l);
		t.expect_cmd(mkexp(rf, A, l));
		for (uint32_t op : {RTL_OP_WRITE_ZEROES, RTL_OP_VERIFY}) {
			s = t.seq + 1;
			lba = (uint64_t)s << 12;
			q[0].push_back(t.io(0, op, 0, A, 2000, lba, 0, 0, cb));
			goods.push_back(cb);
			F f;
			f.opc = op == RTL_OP_VERIFY ? NOPC_VERIFY : NOPC_WZ;
			f.nsid = A + 1;
			f.cdw10 = lba;
			f.cdw12 = 1999;
			t.expect_cmd(mkexp(f, A));
		}
		s = t.seq + 1;
		buf = t.scr(0, s);
		q[0].push_back(t.io(0, RTL_OP_DSM, 0, A, 256, 4, buf, 0, cb));
		goods.push_back(cb);
		F f;
		f.opc = NOPC_DSM;
		f.nsid = A + 1;
		f.cdw10 = 255;
		f.cdw11 = 4;
		f.prp1 = buf;
		t.expect_cmd(mkexp(f, A));
	}
	t.run(q, 8);
	if (noq) {  // a read and a write zeroes for the drive that is not up: BUSY Namespace Not Ready until its queues exist
		uint64_t cb1, cb2, s = t.seq + 1, lba = (uint64_t)s << 12, buf = t.dbuf(0, s);
		std::vector<std::deque<Desc>> q2(1);
		Desc d1 = t.io(0, RTL_OP_READ, 0, 2, 8, lba, buf, 0, cb1);
		bool l;
		F rf = rw_exp(NOPC_READ, 2, lba, 8, 0, buf, l);
		t.expect_cmd(mkexp(rf, 2));
		Desc d2 = t.io(0, RTL_OP_WRITE_ZEROES, 0, 2, 8, lba + 64, 0, 0, cb2);
		F wf;
		wf.opc = NOPC_WZ;
		wf.nsid = 3;
		wf.cdw10 = lba + 64;
		wf.cdw12 = 7;
		t.expect_cmd(mkexp(wf, 2));
		e.cores[0]->put(d1, e.now);
		e.cores[0]->put(d2, e.now);
		t.outst[0] += 2;
		bool seen = e.run_until([&] { return t.obs[cb1].busy >= 3 && t.obs[cb2].busy >= 3; }, e.cfg.max_cycles);
		t.ck(seen, "the IOs for a drive that is not up got fewer than 3 BUSY (%d, %d)", t.obs[cb1].busy, t.obs[cb2].busy);
		for (uint64_t cb : {cb1, cb2}) {
			t.ck(t.obs[cb].bst == NVME_ST_NS_NOT_READY && !t.obs[cb].done, "IO 0x%llx: BUSY status 0x%x done %d, want status 0x%x",
			     (unsigned long long)cb, t.obs[cb].bst, t.obs[cb].done, (unsigned)NVME_ST_NS_NOT_READY);
			t.ck(t.obs[cb].idx == (cb & 0xFF) && t.obs[cb].xdrive == 2, "IO 0x%llx: BUSY echoes cb_idx %u drive %u", (unsigned long long)cb,
			     t.obs[cb].idx, t.obs[cb].xdrive);
		}
		for (uint32_t y = 0; y < e.cfg.b.qpd; y++) {  // the drive's queues are created at the SSD: it comes up
			uint32_t qq = 2 * e.cfg.b.qpd + y, qb = RTL_REG_Q_BASE + qq * RTL_REG_Q_STRIDE;
			e.bus.write(qb + RTL_REG_Q_STATE, 1);
			e.ssd.create((int)qq);
			e.sb.queue_created((int)qq);
		}
		t.ck(e.run_until([&] { return t.obs[cb1].done && t.obs[cb2].done; }, e.cfg.max_cycles), "the IOs for the drive that came up did not end");
		t.ok(cb1);
		t.ok(cb2);
		goods.push_back(cb1);
	}
	uint64_t nbad = 0, nbusy = t.busies();
	for (const C &c : bads) {
		nbad++;
		t.bad(c.cb, c.st, c.drive);
	}
	for (uint64_t cb : goods) {
		t.ok(cb);
	}
	t.cmds_done("bad_desc");
	sc.exact[RTL_CNT_BAD] = nbad;
	sc.exact[RTL_CNT_BUSY] = nbusy;
	t.min_events("S1", goods.size());
	t.min_events("S3", goods.size());
}

// ------------------------------------------------------------------------------------------------------- reg_refuse
// R2 / D-040 / design.md section 2 (state table) and B-003..B-005: a nonzero REGISTERED write on a FREE block validates (CORE_ID
// = the block index, DESC_LINES = 256, REC_LINES = 4,096 (the build's sizes), DESC_ADDR and REC_ADDR nonzero and 64-byte
// aligned). Each of the 5 failing causes (seven cases: id, desc lines, rec lines, desc addr zero / unaligned, rec addr zero /
// unaligned) leaves the block REFUSED: REGISTERED reads 1, the fields read back, the doorbell is ignored, no descriptor fetch and
// no record write happens, a second nonzero write is ignored and counted (bad_cfg), and storing 0 returns it to FREE (reads 0).
// A nonzero write on an ACTIVE block is ignored and counted too. After a refusal and the 0, a valid registration works and
// serves IOs. A 0 write on a FREE block is ignored. bad_cfg = 7 + 1.
static void rr_cfg(TbCfg &c)
{
	c.max_cycles = 500000;  // hang bound per wait, about 10 to 40 times the cycles a pass takes
	c.ncores = 2;  // both fit the small build
	c.ndrives = 1;
	c.cores_started = 1;
}
static void rr_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	Core &k1 = *e.cores[1];
	const Build &b = e.cfg.b;
	const uint32_t blk = k1.blk;
	const uint64_t D = k1.desc_base, R = k1.rec_base;
	e.mem.zero(D, (size_t)b.desc_lines * 64);
	e.mem.zero(R, (size_t)b.rec_lines * 64);
	t.ck(rdreg(e, blk + RTL_REG_REGISTERED) == 0, "a never registered block does not read 0");
	e.bus.write(blk + RTL_REG_REGISTERED, 0);  // 0 on FREE: ignored
	t.ck(rdreg(e, blk + RTL_REG_REGISTERED) == 0, "0 written to a FREE block changed it");
	settle(e, 500);
	struct Case {
		const char *what;
		uint64_t d, r;
		uint32_t dl, rl, id;
	};
	const Case cases[7] = {{"core id", D, R, b.desc_lines, b.rec_lines, 0},
			       {"desc lines", D, R, b.desc_lines / 2, b.rec_lines, 1},
			       {"rec lines", D, R, b.desc_lines, b.rec_lines / 2, 1},
			       {"desc addr 0", 0, R, b.desc_lines, b.rec_lines, 1},
			       {"desc addr unaligned", D + 8, R, b.desc_lines, b.rec_lines, 1},
			       {"rec addr 0", D, 0, b.desc_lines, b.rec_lines, 1},
			       {"rec addr unaligned", D, R + 32, b.desc_lines, b.rec_lines, 1}};
	uint64_t rd0 = e.mem.n_reads, wr0 = e.mem.n_writes;
	for (const Case &c : cases) {
		e.bus.write(blk + RTL_REG_DESC_ADDR, c.d);
		e.bus.write(blk + RTL_REG_REC_ADDR, c.r);
		e.bus.write32(blk + RTL_REG_DESC_LINES, c.dl);
		e.bus.write32(blk + RTL_REG_REC_LINES, c.rl);
		e.bus.write32(blk + RTL_REG_CORE_ID, c.id);
		e.bus.write(blk + RTL_REG_REGISTERED, 1);
		t.ck(rdreg(e, blk + RTL_REG_REGISTERED) == 1, "%s: REGISTERED does not read 1 (REFUSED)", c.what);
		t.ck(rdreg(e, blk + RTL_REG_DESC_ADDR) == c.d && rdreg(e, blk + RTL_REG_REC_ADDR) == c.r, "%s: address fields do not read back", c.what);
		t.ck(rdreg(e, blk + RTL_REG_DESC_LINES) == ((uint64_t)c.rl << 32 | c.dl), "%s: line counts do not read back", c.what);
		e.bus.write(blk + RTL_REG_DOORBELL, 2);  // ignored: only ACTIVE takes a doorbell
		settle(e, 2000);
		t.ck(e.mem.n_reads == rd0 && e.mem.n_writes == wr0, "%s: a refused block touched memory (%llu reads, %llu writes)", c.what,
		     (unsigned long long)(e.mem.n_reads - rd0), (unsigned long long)(e.mem.n_writes - wr0));
		e.bus.write(blk + RTL_REG_REGISTERED, 1);  // ignored in REFUSED, bad_cfg++
		t.ck(rdreg(e, blk + RTL_REG_REGISTERED) == 1, "%s: a second nonzero write left REFUSED", c.what);
		e.bus.write(blk + RTL_REG_REGISTERED, 0);
		t.ck(rdreg(e, blk + RTL_REG_REGISTERED) == 0, "%s: storing 0 did not free the block", c.what);
	}
	// a nonzero write on ACTIVE core 0: ignored, bad_cfg++
	e.bus.write(e.cores[0]->blk + RTL_REG_REGISTERED, 1);
	t.ck(rdreg(e, e.cores[0]->blk + RTL_REG_REGISTERED) == 1, "ACTIVE core 0 stopped reading 1");
	// registration after the refusals: it must serve IOs on both cores
	t.ck(rd0 == e.mem.n_reads, "memory reads moved before the valid registration");
	k1.start(e.now);
	t.ck(e.run_until([&] { return k1.st != Core::PROBE; }, e.cfg.max_cycles), "core 1 stayed in the probe state");
	t.ck(k1.st == Core::ACTIVE, "core 1 did not become ACTIVE after the valid registration");
	std::vector<std::deque<Desc>> q(2);
	std::vector<uint64_t> cbs;
	for (uint32_t c = 0; c < 2; c++) {
		for (uint32_t i = 0; i < 20; i++) {
			uint64_t lba = ((uint64_t)(c + 1) << 33) + (t.seq + 1) * 8, buf = t.dbuf((int)c, t.seq + 1), cb;
			q[c].push_back(t.io((int)c, RTL_OP_READ, 0, 0, 8, lba, buf, 0, cb));
			cbs.push_back(cb);
			bool l;
			t.expect_cmd(mkexp(rw_exp(NOPC_READ, 0, lba, 8, 0, buf, l), 0));
		}
	}
	t.run(q, 8);
	for (uint64_t cb : cbs) {
		t.ok(cb);
	}
	t.cmds_done("reg_refuse");
	sc.exact[RTL_CNT_BAD_CFG] = 8;
	t.min_events("S1", t.total_ios);
	t.min_events("S3", t.total_ios);
}

// ------------------------------------------------------------------------------------------------------------- wrap
// ABI rings (abi.h, design.md B-013..B-017, recw LAP): the descriptor ring (DESC_LINES lines of two descriptors, positions mod
// 2 x DESC_LINES) and the record ring (REC_LINES lines, the LAP flag toggling each lap) both wrap three times on every core while
// IOs run at a fixed depth with random latencies: no IO is lost or doubled (the core polls strictly by LAP, so a wrong lap stalls
// it and the run fails), every IO ends, and the scoreboard's ring rules (S5) hold across the wraps.
static void wr_cfg(TbCfg &c)
{
	c.max_cycles = 5000000;  // hang bound per wait, about 10 to 40 times the cycles a pass takes
	cfg_cores(c, 2, 2);
	c.wl.ios = 100000000ull;
	c.wl.depth = 256;
	c.wl.blocks = {8, 16};
	c.wl.offset_pct = 20;
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 200;
	c.ssd.lat_lo = 200;
	c.ssd.lat_hi = 800;
}
static void wr_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc, false);
	const uint64_t L = e.cfg.b.rec_lines, goal = 3 * L + 4, pgoal = 3 * 2 * (uint64_t)e.cfg.b.desc_lines + 4;
	bool stop = false;
	for (uint64_t i = 0; i < e.cfg.max_cycles && !stop && !Verilated::gotFinish(); i++) {
		e.step();
		stop = true;
		for (auto &c : e.cores) {
			stop &= c->rhead >= goal && c->pos >= pgoal;
		}
	}
	t.ck(stop, "the rings did not wrap three times");
	for (auto &c : e.cores) {
		c->wl.ios = c->n.submitted;
	}
	t.ck(e.run_until([&] { return e.cores_done(); }, e.cfg.max_cycles), "cores not done after the wraps");
	for (auto &c : e.cores) {
		t.ck(c->n.finals == c->n.submitted, "core %d: %llu finals of %llu IOs", c->id, (unsigned long long)c->n.finals,
		     (unsigned long long)c->n.submitted);
		t.ck(c->rhead / L >= 3 && c->pos / (2 * e.cfg.b.desc_lines) >= 3, "core %d: record laps %llu, descriptor laps %llu", c->id,
		     (unsigned long long)(c->rhead / L), (unsigned long long)(c->pos / (2 * e.cfg.b.desc_lines)));
	}
	uint64_t fin = 0;
	for (auto &c : e.cores) {
		fin += c->n.finals;
	}
	t.min_events("S1", fin);
	t.min_events("S3", fin);
	t.min_events("S5", 3 * L);
}

// ------------------------------------------------------------------------------------------------------- backpressure
// Plan section 6 / design.md "Face handshakes": every ready the tb drives is high 30 % of the cycles (memory read and write, drive
// data and doorbell faces, with random latencies). rg_ready and dq_ready are tile outputs, so the tb cannot force them to 30 %;
// they stall on their own (dq_valid with dq_ready low is asserted below, rg is not demanded): a mixed workload (all ops, offsets, lists, FUA, pass-through) loses nothing:
// every IO ends exactly once, no counter moves, the scoreboard stays clean, and each back-pressured channel was observed
// stalled (valid with ready low) so the run did exercise it.
static void bp_cfg(TbCfg &c)
{
	c.max_cycles = 2000000;  // hang bound per wait, about 10 to 40 times the cycles a pass takes
	cfg_cores(c, c.b.cores, 4);
	c.wl.ios = 600;
	c.wl.depth = 64;
	c.wl.blocks = {8, 16, 64, 256};
	c.wl.offset_pct = 30;
	c.wl.list_pct = 20;
	c.wl.fua_pct = 10;
	c.wl.lr_pct = 10;
	uint32_t w[RTL_OP_PASSTHRU + 1] = {0, 40, 25, 3, 5, 5, 4, 6, 5};
	memcpy(c.wl.w, w, sizeof(w));
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 200;
	c.mem.mr_bp_pct = c.mem.mw_bp_pct = 70;
	c.ssd.lat_lo = 100;
	c.ssd.lat_hi = 400;  // short drive latency: completions arrive in bursts, so cw backs up
	c.ssd.dp_bp_pct = c.ssd.db_bp_pct = 70;
}
static void bp_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc, false);
	bool ok = e.run_until([&] { return e.cores_done(); }, e.cfg.max_cycles);
	t.ck(ok, "cores not done under back-pressure");
	uint64_t fin = 0, tot = 0;
	for (auto &c : e.cores) {
		fin += c->n.finals;
		tot += c->wl.ios;
	}
	t.ck(fin == tot, "%llu finals of %llu IOs", (unsigned long long)fin, (unsigned long long)tot);
	t.ck(e.st_mr > 0 && e.st_mw > 0 && e.st_dp > 0 && e.st_db > 0, "stalled cycles mr %llu mw %llu dp %llu db %llu: a face was never back-pressured",
	     (unsigned long long)e.st_mr, (unsigned long long)e.st_mw, (unsigned long long)e.st_dp, (unsigned long long)e.st_db);
	// dq stalls need several cores and drives contending for the drive face and slots (the must build; the 2-core small build has too
	// few); likewise the small build's 4 slots give BUSY under this load while CP-6 rules it out on the must build.
	const bool full = e.cfg.b.is_must_size();
	t.ck(!full || e.st_dq > 0, "dq_ready never stalled dq_valid (tile output back-pressure not observed)");
	// No counter moves: every counter must read 0 (tile_tb reads the end-of-run values and fails the run otherwise); BUSY and BAD
	// are not in its default zero list, so pin them here.
	if (full) {
		sc.exact[RTL_CNT_BUSY] = 0;
	}
	sc.exact[RTL_CNT_BAD] = 0;
	t.min_events("S1", tot);
	t.min_events("S3", tot);
}

static const Scen TABLE[] = {
	{"bad_desc", false, bd_cfg, bd_run, nullptr},
	{"reg_refuse", false, rr_cfg, rr_run, nullptr},
	{"wrap", true, wr_cfg, wr_run, nullptr},
	{"backpressure", true, bp_cfg, bp_run, nullptr},
};
static const ScenReg reg(TABLE);

}  // namespace
}  // namespace iau2
