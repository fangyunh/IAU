// test_models_core.cpp: core driver self-tests and the rand flood shape.
#include "test_models.h"

// ---------------------------------------------------------------- core driver
struct FakeRegs {  // the tile's register face: takes every access, answers reads from regs the next cycle
	std::vector<std::tuple<uint16_t, uint64_t, uint8_t>> wr;
	std::map<uint16_t, uint64_t> regs;
	std::deque<uint64_t> rdq;
	void step(Ports &p, RegBus &bus, Core &c, uint64_t t)
	{
		p.rg_ready = true;
		p.rg_rvalid = !rdq.empty();
		if (p.rg_rvalid) {
			p.rg_rdata = rdq.front();
			rdq.pop_front();
		}
		if (p.rg_valid && p.rg_ready) {
			if (p.rg_write) {
				wr.push_back({p.rg_addr, p.rg_wdata, p.rg_be});
			} else {
				rdq.push_back(regs[p.rg_addr]);
			}
		}
		bus.tick(p, t);
		c.tick(t);
	}
	uint64_t last_db() const
	{
		for (auto it = wr.rbegin(); it != wr.rend(); ++it) {
			if (std::get<0>(*it) % RTL_REG_STRIDE == RTL_REG_DOORBELL) {
				return std::get<1>(*it);
			}
		}
		return ~0ull;
	}
};

void t_core_pad_busy()
{
	Build b = build_small();
	std::vector<DriveCfg> dr(1);
	dr[0].attached = true;
	CoreMem m;
	RegBus bus;
	Report rep;
	Ports p;
	Core c(0, b, dr, m, bus, rep);
	c.cfg.max_inflight = 8;  // the small build's ring bound is 2
	c.cfg.t_db = 10;
	c.cfg.busy_backoff = 20;
	c.wl.ios = 3;
	c.wl.depth = 8;
	FakeRegs fr;
	c.start(0);
	uint64_t t = 0;
	for (; t < 20; t++) {
		fr.step(p, bus, c, t);
	}
	// registration (iau2_abi.h): fields, REGISTERED last, then the probe doorbell 2
	const uint16_t blk = RTL_REG_CORE_BASE;
	std::vector<std::tuple<uint16_t, uint64_t, uint8_t>> want = {
		{blk + RTL_REG_DESC_ADDR, c.desc_base, 0xFF},
		{blk + RTL_REG_REC_ADDR, c.rec_base, 0xFF},
		{blk + (RTL_REG_DESC_LINES & ~7), b.desc_lines, 0x0F},
		{blk + (RTL_REG_REC_LINES & ~7), (uint64_t)b.rec_lines << 32, 0xF0},
		{blk + RTL_REG_CORE_ID, 0, 0x0F},
		{blk + RTL_REG_DOORBELL, 0, 0xFF},
		{blk + RTL_REG_REGISTERED, 1, 0xFF},
		{blk + RTL_REG_DOORBELL, 2, 0xFF},
	};
	CHECK(fr.wr == want);
	CHECK(c.st == Core::PROBE && c.pos == 0);
	put_line(m, c.rec_base, b.rec_lines, 0, {rec(0, 1, 0, 0, RTL_RF_VALID | RTL_RF_FETCHED)});
	for (; t < 60; t++) {
		fr.step(p, bus, c, t);
	}
	// 3 IOs at positions 2-4, then the half line padded with op 0 and the doorbell at 6 (t_db after the first)
	CHECK(c.st == Core::ACTIVE && c.fetched == 1 && c.rhead == 1 && c.n.submitted == 3);
	CHECK(op_of(c.at(2)) != 0 && op_of(c.at(4)) != 0 && op_of(c.at(5)) == 0 && c.n.pads == 1 && c.pos == 6);
	CHECK(fr.last_db() == 6);
	// BUSY of position 3 (line 1, half 1): held; no ring room until FETCHED 3 (two lines past FETCHED 1)
	Desc d3 = c.at(3);
	uint64_t cb3 = gb(d3.data(), FLD(DESC_CB_ARG));
	put_line(m, c.rec_base, b.rec_lines, 1,
		 {rec(cb3, 0, 0, (uint8_t)gb(d3.data(), FLD(DESC_CB_IDX)), RTL_RF_VALID | RTL_RF_EXC),
		  exc(RTL_EXC_SLOT_NONE, RTL_X_BUSY, 0, 0, 1, 1, 0)});
	for (; t < 120; t++) {
		fr.step(p, bus, c, t);
	}
	CHECK(c.n.busy == 1 && c.pos == 6 && c.n.resent == 0);
	put_line(m, c.rec_base, b.rec_lines, 2, {rec(0, 3, 0, 0, RTL_RF_VALID | RTL_RF_FETCHED)});
	for (; t < 200; t++) {
		fr.step(p, bus, c, t);
	}
	CHECK(c.fetched == 3 && c.n.resent == 1 && c.at(6) == d3 && op_of(c.at(7)) == 0 && c.pos == 8);
	CHECK(fr.last_db() == 8 && c.n.pads == 2 && rep.total == 0);
}

void t_core_policy()
{
	Build b = build_must();
	std::vector<DriveCfg> dr(b.ndrive());
	dr[3].attached = true;
	CoreMem m;
	RegBus bus;
	Report rep;
	Ports p;
	Core c(2, b, dr, m, bus, rep);
	c.cfg.t_db = 1000;
	c.wl.ios = 1;
	c.wl.drives = {3};
	FakeRegs fr;
	c.start(0);
	uint64_t t = 0, h = 0;
	for (; t < 20; t++) {
		fr.step(p, bus, c, t);
	}
	put_line(m, c.rec_base, b.rec_lines, h++, {rec(0, 1, 0, 0, RTL_RF_VALID | RTL_RF_FETCHED)});
	for (; t < 40; t++) {
		fr.step(p, bus, c, t);
	}
	CHECK(c.n.submitted == 1 && c.inflight == 1);
	Desc io = c.at(2);
	uint64_t cb = gb(io.data(), FLD(DESC_CB_ARG));
	uint8_t ix = (uint8_t)gb(io.data(), FLD(DESC_CB_IDX));
	const uint16_t dnr_err = RTL_STATUS_INVALID_FIELD;  // DNR set: never retryable
	struct N {
		uint8_t kind, notices, timeouts;
		uint16_t st;
		uint8_t op;      // the answer the policy must send
		uint16_t gu_st;  // GIVEUP status
		uint32_t gu_cdw0;
	} ns[] = {
		{RTL_X_ERROR, 1, 0, RTL_STATUS_NAMESPACE_NOT_READY, RTL_OP_RETRY, 0, 0},  // retryable, 0 retries so far
		{RTL_X_ERROR, 5, 0, RTL_STATUS_NAMESPACE_NOT_READY, RTL_OP_GIVEUP, RTL_STATUS_NAMESPACE_NOT_READY, 0x77},  // 4 done
		{RTL_X_ERROR, 1, 0, dnr_err, RTL_OP_GIVEUP, dnr_err, 0x77},                 // DNR: never retried
		{RTL_X_TIMEOUT, 1, 1, 0, RTL_OP_RETRY, 0, 0},
		{RTL_X_TIMEOUT, 6, 5, 0, RTL_OP_GIVEUP, RTL_STATUS_ABORTED_BY_REQUEST, 0},  // beyond retry_count timeouts
	};
	for (const N &n : ns) {
		put_line(m, c.rec_base, b.rec_lines, h++,
			 {rec(cb, 0x77, n.st, ix, RTL_RF_VALID | RTL_RF_EXC), exc(5, n.kind, 3, n.notices, 0, 0, n.timeouts)});
		uint64_t before = c.pos;
		for (uint64_t e = t + 10; t < e; t++) {
			fr.step(p, bus, c, t);
		}
		CHECK(c.pos == before + 1);
		Desc a = c.at(before);
		CHECK(op_of(a) == n.op && gb(a.data(), FLD(DESC_DRIVE)) == 3 && gb(a.data(), FLD(DESC_LBA)) == 5);
		CHECK(gb(a.data(), FLD(DESC_COUNT)) == n.gu_st && gb(a.data(), FLD(DESC_BUF)) == n.gu_cdw0);
	}
	CHECK(c.n.retries == 2 && c.n.giveups == 3 && c.inflight == 1);
	put_line(m, c.rec_base, b.rec_lines, h++, {rec(cb, 0x77, RTL_STATUS_ABORTED_BY_REQUEST, ix, RTL_RF_VALID)});
	// a scheduled ABORT: the descriptor, its doorbell (padded), then its answer record
	c.ctl.push_back({t + 5, RTL_OP_ABORT, 3, 0x99, 0});
	for (uint64_t e = t + 20; t < e; t++) {
		fr.step(p, bus, c, t);
	}
	CHECK(c.n.finals == 1 && c.inflight == 1);
	Desc ab = c.at(c.pos - 2);
	CHECK(op_of(ab) == RTL_OP_ABORT && gb(ab.data(), FLD(DESC_CB_ARG)) == 0x99 && gb(ab.data(), FLD(DESC_DRIVE)) == 3);
	CHECK(fr.last_db() == c.pos && c.pos % 2 == 0 && !c.done());
	put_line(m, c.rec_base, b.rec_lines, h++, {rec(gb(ab.data(), FLD(DESC_BUF)), 1, 0, 0, RTL_RF_VALID)});
	for (uint64_t e = t + 10; t < e; t++) {
		fr.step(p, bus, c, t);
	}
	CHECK(c.n.answers == 1 && c.inflight == 0 && c.done() && rep.total == 0);
}

void t_core_lap()
{
	Build b = build_small();  // 8 record lines: line 8 is the second lap
	std::vector<DriveCfg> dr(1);
	dr[0].attached = true;
	CoreMem m;
	RegBus bus;
	Report rep;
	Ports p;
	Core c(1, b, dr, m, bus, rep);
	FakeRegs fr;
	c.start(0);
	uint64_t t = 0;
	put_line(m, c.rec_base, b.rec_lines, 0, {rec(0, 1, 0, 0, RTL_RF_VALID | RTL_RF_FETCHED)});
	for (; t < 20; t++) {
		fr.step(p, bus, c, t);
	}
	for (uint64_t h = 1; h <= 8; h++) {  // line 8 is ring line 0 again, LAP 1
		put_line(m, c.rec_base, b.rec_lines, h, {rec(0, 1, 0, 0, RTL_RF_VALID | RTL_RF_FETCHED)});
	}
	for (; t < 30; t++) {
		fr.step(p, bus, c, t);
	}
	CHECK(c.rhead == 9);
	put_line(m, c.rec_base, b.rec_lines, 1, {rec(0, 1, 0, 0, RTL_RF_VALID | RTL_RF_FETCHED)});  // lap 0: stale for 9
	for (; t < 40; t++) {
		fr.step(p, bus, c, t);
	}
	CHECK(c.rhead == 9);
	put_line(m, c.rec_base, b.rec_lines, 9, {rec(0, 1, 0, 0, RTL_RF_VALID | RTL_RF_FETCHED)});
	for (; t < 50; t++) {
		fr.step(p, bus, c, t);
	}
	CHECK(c.rhead == 10 && rep.total == 0);
}

// rand mode's SLOTS-limited flood shape from the build (env.h): must floods with 17 drives and 9 cores, goal reaches SLOTS too
void t_flood_shape()
{
	const Build m = build_must(), g = build_goal();
	const uint32_t inf = CoreCfg{}.max_inflight;
	CHECK(flood_drives(m) == 17 && flood_cores(m, inf) == 9);
	CHECK(flood_drives(g) == 33 && flood_drives(g) <= g.ndrive() && flood_cores(g, inf) == 18 && flood_cores(g, inf) <= g.cores);
	for (const Build &x : {m, g}) {  // above SLOTS in queue room and in flight, one drive or core fewer is not
		uint32_t d = flood_drives(x), c = flood_cores(x, inf);
		CHECK((uint64_t)d * x.qpd * (x.pos - 1) > x.slots && (uint64_t)(d - 1) * x.qpd * (x.pos - 1) <= x.slots);
		CHECK((uint64_t)c * inf > x.slots && (uint64_t)(c - 1) * inf <= x.slots);
	}
}
