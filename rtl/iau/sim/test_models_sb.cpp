// test_models_sb.cpp: scoreboard self-tests: one stream per rule, CP-6, S2, DETACH, orphan erase.
#include "test_models.h"

// ---------------------------------------------------------------- scoreboard: one hand-made stream per rule
// The stream: core 0 registers (probe answered FETCHED 1), writes a read (A) and a write (B) at positions 2 and 3,
// the drive reads both as cids 0 and 1 and completes them, record line 1 holds both final records and FETCHED 2.
// rule = 0 runs it clean; rule k corrupts one item so that exactly rule Sk fires.
static Report sb_stream(int rule)
{
	Build b = build_small();
	std::vector<DriveCfg> dr(1);
	dr[0].attached = true;
	CoreMem mem;
	Report rep;
	rep.print_max = 0;
	Sb sb(b, rep, dr, &mem);
	const uint64_t D = amap::CORE_BASE, R = D + amap::REC_OFF, DL = D >> 6, RL = R >> 6;
	sb.reg(0, D, R);
	sb.queue_created(0);
	sb.queue_created(1);
	sb.doorbell(0, 2);  // the probe
	sb.mem_read(DL, 0);
	sb.mem_answer(DL, 0, false);
	emit(sb, RL, b.rec_lines, 0, {rec(0, 1, 0, 0, RTL_RF_VALID | RTL_RF_FETCHED)});
	const Desc a = mk_desc(RTL_OP_READ, 0, 0, 7, 1, 0, 0x1000, amap::DATA_BASE, 0xA1);
	const Desc bb = mk_desc(RTL_OP_WRITE, RTL_F_FUA, 0, 15, 2, 0, 0x2000, amap::DATA_BASE + 0x10200, 0xB1);
	sb.desc(0, 2, a);
	sb.desc(0, 3, bb);
	sb.doorbell(0, 4);
	sb.mem_read(DL + 1, 1);
	sb.mem_answer(DL + 1, 1, false);
	if (rule == 5) {  // FETCHED 2 covers line 1 before the BUSY of its half 1 (D-042)
		emit(sb, RL, b.rec_lines, 1,
		     {rec(0, 2, 0, 0, RTL_RF_VALID | RTL_RF_FETCHED), rec(0xB1, 0, RTL_STATUS_NAMESPACE_NOT_READY, 2, RTL_RF_VALID | RTL_RF_EXC),
		      exc(RTL_EXC_SLOT_NONE, RTL_X_BUSY, 0, 0, 1, 1, 0)});
		return rep;
	}
	sb.sq_db(0, 2);
	if (rule == 6) {  // the SQ tail moves back: 5 commands outstanding on a 4-position queue
		sb.sq_db(0, 1);
		return rep;
	}
	uint8_t ca[64], cb[64];
	encode_cmd(a, dr[0], 0, nullptr, ca);
	encode_cmd(bb, dr[0], 1, nullptr, cb);
	if (rule == 3) {  // the drive reads A with another starting block
		pb(ca, FLD(NVC_CDW10), 0x1001);
		sb.cmd(0, 0, ca);
		return rep;
	}
	sb.cmd(0, 0, ca);
	sb.cmd(0, 1, cb);
	if (rule == 4) {  // A times out and is given up; its slot stays quarantined; C reuses cid 0 before A's late CQE
		emit(sb, RL, b.rec_lines, 1,
		     {rec(0xA1, 0, 0, 1, RTL_RF_VALID | RTL_RF_EXC), exc(0, RTL_X_TIMEOUT, 0, 1, 0, 0, 1)});
		sb.desc(0, 4, mk_desc(RTL_OP_GIVEUP, 0, 0, RTL_STATUS_ABORTED_BY_REQUEST, 0, 0, 0, 0, 0));
		const Desc cc = mk_desc(RTL_OP_READ, 0, 0, 0, 3, 0, 0x3000, amap::DATA_BASE, 0xC1);
		sb.desc(0, 5, cc);
		sb.doorbell(0, 6);
		sb.mem_read(DL, 2);
		sb.mem_answer(DL, 2, false);
		emit(sb, RL, b.rec_lines, 2, {rec(0xA1, 0, RTL_STATUS_ABORTED_BY_REQUEST, 1, RTL_RF_VALID)});
		sb.sq_db(0, 3);
		encode_cmd(cc, dr[0], 0, nullptr, ca);
		sb.cmd(0, 2, ca);
		return rep;
	}
	sb.cqe(0, 0, 0, 0x11, 0);
	sb.cqe(0, 1, 0, 0x22, 0);
	sb.cq_db(0, 2);
	emit(sb, RL, b.rec_lines, 1,
	     {rec(0xA1, rule == 2 ? 0x12 : 0x11, 0, 1, RTL_RF_VALID), rec(0xB1, 0x22, 0, 2, RTL_RF_VALID),
	      rec(0, 2, 0, 0, RTL_RF_VALID | RTL_RF_FETCHED)});
	if (rule == 1) {  // a record for a cb_arg no descriptor carried
		sb.record(0, 1, 3, rec(0xD1, 0, 0, 0, RTL_RF_VALID), nullptr);
	}
	if (rule == 7) {  // a line write outside every record ring
		sb.mem_write(DL + 0x40, Line{}, ~0ull);
	}
	sb.drain(rule != 8, 50, 100, 0);
	sb.finish();
	if (rule == 0) {
		CHECK(sb.live() == 0 && sb.finals == 2 && sb.cmds == 2);
	}
	return rep;
}

void t_sb()
{
	Report r0 = sb_stream(0);
	CHECK(r0.total == 0);
	for (int k = 1; k <= 8; k++) {
		char rule[4];
		snprintf(rule, sizeof(rule), "S%d", k);
		Report r = sb_stream(k);
		CHECK(r.count(rule) >= 1 && r.count(rule) == r.total);
		if (r.count(rule) == 0 || r.count(rule) != r.total) {
			for (auto &e : r.n) {
				printf("  sbtest %s: %s fired %llu\n", rule, e.first.c_str(), (unsigned long long)e.second);
			}
		}
	}
}

// ---------------------------------------------------------------- hand-made scoreboard streams (review fixes 2-4)
// The small build: 2 cores, 1 drive of 2 queues of 4 positions, 4 slots, GUAR 1, 2 descriptor lines, 8 record lines.

// CP-6 (S4): a status-0 BUSY is flagged only when the core was surely below GUAR and its drive surely had room
void t_sb_cp6()
{
	Rig g;
	g.at(10);
	g.start(0);
	g.start(1);
	// core 1 holds three slots, core 0 one (A): the tile is full, so B's status-0 BUSY is correct
	const Desc c1 = rd(0x11, 0x100), c2 = rd(0x12, 0x200), c3 = rd(0x13, 0x300), a = rd(0xA1, 0x400), bb = rd(0xB1, 0x500);
	g.at(20);
	g.put(1, c1);
	g.put(1, c2);
	g.put(1, c3);
	g.ring(1);
	g.at(30);
	g.put(0, a);
	uint64_t pb_ = g.put(0, bb);
	g.ring(0);  // B's line answered at 30: the decision is later
	g.at(40);
	g.drive_reads(0, 0, c1, 1);
	g.drive_reads(0, 1, c2, 2);
	g.drive_reads(1, 0, c3, 3);
	g.drive_reads(1, 1, a, 0);
	g.at(50);
	for (int q = 0; q < 2; q++) {
		g.sb.cqe(q, (uint16_t)(q ? 3 : 1), 0, 0x51, 0);
		g.sb.cqe(q, (uint16_t)(q ? 0 : 2), 0, 0x52, 0);
		g.sb.cq_db(q, 2);
	}
	g.at(60);  // A's final is read before B's BUSY: the scoreboard frees A, the tile may not have at the decision
	g.recs(1, {fin(c1, 0, 0x51), fin(c2, 0, 0x52), fin(c3, 0, 0x51), fetched(3)});
	g.recs(0, {fin(a, 0, 0x52), xrec(bb, 0, 0), exc(RTL_EXC_SLOT_NONE, RTL_X_BUSY, 0, 0, pb_ & 1, (uint32_t)(pb_ / 2), 0),
		   fetched(2)});
	CHECK(g.rep.total == 0);
	// B again, its line answered long after every free: nothing in use, room on both queues -> the BUSY breaks CP-6
	g.at(1000);
	pb_ = g.put(0, bb);
	g.ring(0);
	g.at(1010);
	g.recs(0, {xrec(bb, 0, 0), exc(RTL_EXC_SLOT_NONE, RTL_X_BUSY, 0, 0, pb_ & 1, (uint32_t)(pb_ / 2), 0), fetched(3)});
	CHECK(g.rep.count("S4") == 1 && g.rep.total == 1);
	// an orphan at the drive still holds core 0's guaranteed slot after the core registers again
	g.at(1100);
	const Desc e = rd(0xE1, 0x600), f = rd(0xF1, 0x700);
	g.put(0, e);
	g.ring(0);
	g.drive_reads(0, 2, e, 0);
	g.sb.detached(0);
	g.at(1200);
	g.start(0);
	g.at(2000);
	pb_ = g.put(0, f);
	g.ring(0);
	g.at(2010);
	g.recs(0, {xrec(f, 0, 0), exc(RTL_EXC_SLOT_NONE, RTL_X_BUSY, 0, 0, pb_ & 1, (uint32_t)(pb_ / 2), 0)});
	CHECK(g.rep.count("S4") == 1 && g.rep.total == 1);
	// T23 (exh E6): that orphan completes after the next line's answer and before its BUSY is read: it held the slot at the
	// decision, so its release counts like any release without free evidence
	g.at(2100);
	const Desc h = rd(0x91, 0x800);
	pb_ = g.put(0, h);
	g.ring(0);
	g.at(2110);
	g.sb.cqe(0, 0, 0, 0x53, 0);
	g.recs(0, {xrec(h, 0, 0), exc(RTL_EXC_SLOT_NONE, RTL_X_BUSY, 0, 0, pb_ & 1, (uint32_t)(pb_ / 2), 0)});
	CHECK(g.rep.count("S4") == 1 && g.rep.total == 1);
}

// S2: the final plain record is the last completion's; an error needs its notice; ABORT spares announced IOs; BAD
// carries line and half 0; the ABORT answer's bit 0; DRIVE_GIVEUP_ALL in its form, for IOs in flight at its walk
void t_sb_s2()
{
	const Desc a = rd(0xA1, 0x100), a2 = rd(0xA2, 0x200), x = rd(0xC1, 0x300);
	auto base = [&](Rig &g) {
		g.start(0);
		g.put(0, a);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
	};
	auto expect = [&](Rig &g, uint64_t n) {
		CHECK(g.rep.count("S2") == n && g.rep.total == n);
		if (g.rep.count("S2") != n || g.rep.total != n) {
			for (auto &e : g.rep.n) {
				printf("  s2 case: %s fired %llu (expected S2 %llu)\n", e.first.c_str(), (unsigned long long)e.second,
				       (unsigned long long)n);
			}
		}
	};
	const uint16_t nnr = RTL_STATUS_NAMESPACE_NOT_READY;
	{  // error, ERROR notice, RETRY, success: a final equal to the first completion is wrong, the last one right
		for (int good = 0; good < 2; good++) {
			Rig g;
			base(g);
			g.sb.cqe(0, 0, nnr, 0x11, 0);
			g.recs(0, {xrec(a, nnr, 0x11), exc(0, RTL_X_ERROR, 0, 1, 0, 0, 0), fetched(2)});
			g.put(0, mk_desc(RTL_OP_RETRY, 0, 0, 0, 0, 0, 0, 0, 0));
			g.ring(0);
			g.drive_reads(0, 1, a, 0);
			g.sb.cqe(0, 0, 0, 0x22, 0);
			g.recs(0, {good ? fin(a, 0, 0x22) : fin(a, nnr, 0x11), fetched(3)});
			expect(g, good ? 0 : 1);
		}
	}
	{  // an error completion ended by a plain record without its ERROR notice (B-098)
		Rig g;
		base(g);
		g.sb.cqe(0, 0, nnr, 0x11, 0);
		g.recs(0, {fin(a, nnr, 0x11), fetched(2)});
		expect(g, 1);
	}
	{  // ABORT cancels only IOs not yet announced: A was read by the drive
		Rig g;
		base(g);
		g.ctl(0, RTL_OP_ABORT, 0xA1);
		g.ring(0);
		g.recs(0, {xrec(a, RTL_STATUS_ABORTED_BY_REQUEST, 0), exc(0, RTL_X_ABORTED, 0, 0, 0, 0, 0), fetched(2)});
		expect(g, 1);
	}
	{  // BAD_DESC: line and half 0 (B-030)
		Rig g;
		g.start(0);
		const Desc bad = mk_desc(RTL_OP_READ, 0, 5, 7, 4, 0, 0, amap::DATA_BASE, 0xBD);
		g.put(0, a);
		uint64_t p = g.put(0, bad);
		g.ring(0);
		g.recs(0, {xrec(bad, RTL_STATUS_INVALID_NAMESPACE_OR_FORMAT, 0),
			   exc(RTL_EXC_SLOT_NONE, RTL_X_BAD_DESC, 5, 0, p & 1, (uint32_t)(p / 2), 0)});
		expect(g, 1);
	}
	{  // ABORT that matched nothing: answer cdw0 bit 0 = 1; one that cancelled B: bit 0 = 0
		for (int good = 0; good < 2; good++) {
			Rig g;
			g.start(0);
			uint64_t k = g.ctl(0, RTL_OP_ABORT, 0xDEAD);
			g.ring(0);
			g.recs(0, {rec(k, good ? 1 : 0, 0, 9, RTL_RF_VALID), fetched(2)});
			expect(g, good ? 0 : 1);
		}
		Rig g;
		g.start(0);
		g.put(0, x);
		uint64_t k = g.ctl(0, RTL_OP_ABORT, 0xC1);
		g.ring(0);
		g.recs(0, {xrec(x, RTL_STATUS_ABORTED_BY_REQUEST, 0), exc(0, RTL_X_ABORTED, 0, 0, 0, 0, 0), rec(k, 1, 0, 9, RTL_RF_VALID),
			   fetched(2)});
		expect(g, 1);
	}
	{  // DRIVE_GIVEUP_ALL after the queues were deleted and created again (reset form): ABORTED with its status for IOs
	   // in flight at the walk; a plain final with that status, or an IO written after its answer, is wrong
		const uint16_t gs = 0x8010;  // Aborted - SQ Deletion, DNR
		Rig g;
		g.start(0);
		g.put(0, a);
		g.put(0, a2);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.drive_reads(0, 1, a2, 1);
		uint64_t k1 = g.ctl(0, RTL_OP_DRIVE_DOWN, 0);
		g.ring(0);
		g.recs(0, {rec(k1, 2, 0, 9, RTL_RF_VALID), fetched(2)});
		g.sb.queue_deleted(0);
		g.sb.queue_deleted(1);
		g.sb.queue_created(0);
		g.sb.queue_created(1);
		uint64_t k2 = g.ctl(0, RTL_OP_DRIVE_GIVEUP_ALL, 0, gs);
		g.ring(0);
		g.recs(0, {xrec(a, gs, 0), exc(0, RTL_X_ABORTED, 0, 0, 0, 0, 0), fin(a2, gs, 0)});
		expect(g, 1);  // a2: the dead form's record after a reset-form walk
		g.recs(0, {rec(k2, 2, 0, 9, RTL_RF_VALID), fetched(3)});
		g.put(0, x);
		g.ring(0);
		g.drive_reads(0, 0, x, 0);
		g.recs(0, {xrec(x, gs, 0), exc(0, RTL_X_ABORTED, 0, 0, 0, 0, 0), fetched(4)});
		expect(g, 2);  // x was written after the walk's answer
	}
}

// DETACH: no record line for the core picked after the tile executed its DETACH (at most Sb::DET_WRITES writes of lines picked
// before still leave the tile); orphans get no record, also after the core registers again
void t_sb_detach()
{
	const Desc a = rd(0xA1, 0x100), a2 = rd(0xA2, 0x200);
	{
		Rig g;
		g.start(0);
		g.put(0, a);
		g.put(0, a2);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.drive_reads(0, 1, a2, 1);
		g.sb.cqe(0, 0, 0, 0x11, 0);
		g.put(0, mk_desc(RTL_OP_DETACH, 0, 0, 0, 0, 0, 0, 0, 0));
		g.ring(0);
		uint64_t ln = ((Rig::base(0) + amap::REC_OFF) >> 6) + 1;
		Line l = rec_line({fin(a, 0, 0x11)}, 1, g.b.rec_lines);
		g.sb.mem_write(ln, l, BE_A);  // write A before the DETACH executed: its write B may still finish the line
		g.sb.detach_exec(0);
		g.sb.mem_write(ln, l, BE_B);
		CHECK(g.rep.total == 0);
		g.sb.cqe(0, 1, 0, 0x22, 0);
		g.h[0] = 2;
		g.recs(0, {fin(a2, 0, 0x22)});  // a line recw picked before det, still in the tile's write path (writes 2, 3 after det)
		CHECK(g.rep.total == 0);
		g.sb.mem_write(ln + 2, l, BE_A);  // write 4: the most the tile can still hold (recw's line and the 2-entry mw skid)
		CHECK(g.rep.total == 0);
		g.sb.mem_write(ln + 2, l, BE_B);  // write 5: a line picked after det
		CHECK(g.rep.count("S1") == 1 && g.rep.total == 1);
	}
	{
		Rig g;
		g.start(0);
		g.put(0, a);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.sb.detached(0);
		g.start(0);
		g.recs(0, {xrec(a, 0, 0), exc(0, RTL_X_TIMEOUT, 0, 1, 0, 0, 1)});  // an orphan's notice on the new ring
		CHECK(g.rep.count("S1") == 1 && g.rep.total == 1);
	}
}

// PEND orphans (descriptor written, command never read, core detached) leave with the drive's queue delete and reset pass
void t_sb_orphan_erase()
{
	const Desc a = rd(0xA1, 0x100);
	{  // queue delete
		Rig g;
		g.start(0);
		g.sb.queue_created(0);
		g.put(0, a);
		g.ring(0);
		g.sb.detached(0);
		CHECK(g.sb.live() == 1);
		g.sb.queue_deleted(0);
		CHECK(g.sb.live() == 0);
	}
	{  // reset pass: the orphan appears after the queues were deleted and created again
		const uint16_t gs = 0x8010;
		Rig g;
		g.start(0);
		g.sb.queue_created(0);
		g.sb.queue_created(1);
		uint64_t k1 = g.ctl(0, RTL_OP_DRIVE_DOWN, 0);
		g.ring(0);
		g.recs(0, {rec(k1, 2, 0, 9, RTL_RF_VALID), fetched(1)});
		g.sb.queue_deleted(0);
		g.sb.queue_deleted(1);
		g.sb.queue_created(0);
		g.sb.queue_created(1);
		g.put(0, a);
		g.ring(0);
		g.sb.detached(0);
		g.start(0);
		CHECK(g.sb.live() == 1);
		g.ctl(0, RTL_OP_DRIVE_GIVEUP_ALL, 0, gs);
		g.ring(0);
		CHECK(g.sb.live() == 0);
	}
}
