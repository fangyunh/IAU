// test_models_sbshare.cpp: scoreboard self-tests of the T20b spec fixes: IOs named by (core, cb_arg, cb_idx) with a shared cb_arg,
// a late notice answer around a reset walk (ra), A-19 ABORT answers (tq), the tile reset (wrong behaviour fires, legal twin passes).
#include "test_models.h"

static void expect_n(Rig &g, const char *rule, uint64_t n, const char *what)
{
	CHECK(g.rep.count(rule) == n && g.rep.total == n);
	if (g.rep.count(rule) != n || g.rep.total != n) {
		printf("  %s: %s fired %llu of %llu reports (expected %llu)\n", what, rule, (unsigned long long)g.rep.count(rule),
		       (unsigned long long)g.rep.total, (unsigned long long)n);
	}
}

// iau2_abi.h ABORT / B-040: several IOs of a core may share a cb_arg; a record names its IO by cb_arg and cb_idx, an ABORT matches
// (core, drive, cb_arg)
void t_sb_share()
{
	const uint64_t S = 0xAB;
	const Desc s1 = mk_desc(RTL_OP_READ, 0, 0, 7, 1, 0, 0x100, amap::DATA_BASE, S);
	const Desc s2 = mk_desc(RTL_OP_READ, 0, 0, 7, 2, 0, 0x200, amap::DATA_BASE, S);
	const uint16_t ar = RTL_STATUS_ABORTED_BY_REQUEST;
	auto two = [&](Rig &g, int abort_core) {  // s1, s2 of core 0, never read; an ABORT of S from abort_core; its cookie
		g.start(0);
		g.start(1);
		g.put(0, s1);
		g.put(0, s2);
		g.ring(0);
		uint64_t k = g.ctl(abort_core, RTL_OP_ABORT, S);
		g.ring(abort_core);
		return k;
	};
	const std::vector<Rec> both = {xrec(s1, ar, 0), exc(0, RTL_X_ABORTED, 0, 0, 0, 0, 0), xrec(s2, ar, 0), exc(1, RTL_X_ABORTED, 0, 0, 0, 0, 0)};
	{  // legal: one ABORT ends both, each record named by its cb_idx; answer bit 0 = 0
		Rig g;
		uint64_t k = two(g, 0);
		g.recs(0, both);
		g.recs(0, {rec(k, 0, 0, 9, RTL_RF_VALID)});
		expect_n(g, "S1", 0, "share: one ABORT of a shared cb_arg");
		CHECK(g.sb.live() == 0);
	}
	{  // one of them ABORTED twice: no IO of that name is left
		Rig g;
		two(g, 0);
		g.recs(0, both);
		g.recs(0, {xrec(s1, ar, 0), exc(0, RTL_X_ABORTED, 0, 0, 0, 0, 0)});
		expect_n(g, "S1", 1, "share: a second ABORTED of one IO");
	}
	{  // a record of the shared cb_arg with a cb_idx of neither IO names none of them
		Rig g;
		two(g, 0);
		g.recs(0, {rec(S, 0, 0, 7, RTL_RF_VALID)});
		expect_n(g, "S1", 1, "share: an unknown cb_idx");
	}
	{  // core 1's ABORT of the same value: core 0's IOs are not "this core's IOs"
		Rig g;
		two(g, 1);
		g.recs(0, {xrec(s1, ar, 0), exc(0, RTL_X_ABORTED, 0, 0, 0, 0, 0)});
		expect_n(g, "S2", 1, "share: another core's ABORT ends an IO");
	}
	{  // the answer bit 0 = 1 after two ABORTED records
		Rig g;
		uint64_t k = two(g, 0);
		g.recs(0, both);
		g.recs(0, {rec(k, 1, 0, 9, RTL_RF_VALID)});
		expect_n(g, "S2", 1, "share: answer bit 0 after two cancelled");
	}
	{  // the same cb_arg with another cb_idx is a new IO; the name of an IO in flight again is a duplicate
		Rig g;
		g.start(0);
		g.put(0, s1);
		g.put(0, s2);
		expect_n(g, "S1", 0, "share: two IOs, one cb_arg");
		g.put(0, s1);
		expect_n(g, "S1", 1, "share: the name of an IO in flight");
	}
}

// iau2_abi.h (no deadline for a notice's answer), B-129 (a reset walk re-appends a noticed slot with OUT, NOTICE kept), B-124
// (GIVEUP of an OUT slot quarantines it), B-125 / A-19 (an ABORT ends a never-announced CANCEL entry, called back or not)
void t_sb_late()
{
	const Desc a = rd(0xA1, 0x100);
	const uint16_t dxe = 0x04 << 1, ar = RTL_STATUS_ABORTED_BY_REQUEST;  // Data Transfer Error (not retryable)
	auto parked = [&](Rig &g) {  // read as cid 0, fails, the ERROR notice not answered (PARKED)
		g.start(0);
		g.put(0, a);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.sb.cqe(0, 0, dxe, 0x11, 0);
		g.recs(0, {xrec(a, dxe, 0x11), exc(0, RTL_X_ERROR, 0, 1, 0, 0, 0)});
	};
	auto walk = [&](Rig &g) {  // DRIVE_DOWN, the queues deleted and created, reset-form DRIVE_RETRY_ALL
		g.ctl(0, RTL_OP_DRIVE_DOWN, 0);
		g.ring(0);
		g.sb.queue_deleted(0);
		g.sb.queue_deleted(1);
		g.sb.queue_created(0);
		g.sb.queue_created(1);
		g.ctl(0, RTL_OP_DRIVE_RETRY_ALL, 0);
		g.ring(0);
	};
	auto giveup = [&](Rig &g) {  // the late answer and its final record
		g.put(0, mk_desc(RTL_OP_GIVEUP, 0, 0, dxe, 0, 0, 0, 0x11, 0));
		g.ring(0);
		g.recs(0, {fin(a, dxe, 0x11)});
	};
	for (int w = 0; w < 2; w++) {  // ABORT of a parked IO with its notice unanswered: legal only once a reset walk re-appended it
		Rig g;
		parked(g);
		if (w) {
			walk(g);
		}
		g.ctl(0, RTL_OP_ABORT, 0xA1);
		g.ring(0);
		g.recs(0, {xrec(a, ar, 0), exc(0, RTL_X_ABORTED, 0, 0, 0, 0, 0)});
		expect_n(g, "S2", w ? 0 : 1, w ? "late: ABORT of a re-appended noticed IO" : "late: ABORT of an ERROR-parked IO");
	}
	for (int w = 0; w < 2; w++) {  // GIVEUP, then an ABORT answered bit 0 = 0 with no record: its CANCEL entry was called back
		Rig g;
		parked(g);
		if (w) {
			walk(g);
		}
		giveup(g);
		uint64_t k = g.ctl(0, RTL_OP_ABORT, 0xA1);
		g.ring(0);
		g.recs(0, {rec(k, 0, 0, 9, RTL_RF_VALID)});
		expect_n(g, "S2", w ? 0 : 1, w ? "late: ABORT of a given-up re-appended IO" : "late: ABORT bit 0 with nothing to cancel");
	}
	for (int w = 0; w < 2; w++) {  // GIVEUP, then the drive reads the IO's command: only a re-appended one may still be announced
		Rig g;
		parked(g);
		if (w) {
			walk(g);
		}
		giveup(g);
		g.drive_reads(0, w ? 0 : 1, a, 0);
		expect_n(g, "S3", w ? 0 : 1, w ? "late: the re-append's resend after the GIVEUP" : "late: a read after the final record");
	}
	// A-19: an ABORT of (core, drive, cb_arg) ends a timed-out, given-up IO never read (quarantined) without a record, bit 0 = 0;
	// not for another drive, nor once the timed-out IO was read and completed
	const Desc t = rd(0xB1, 0x300), u = rd(0xC1, 0x400);
	for (int w = 0; w < 2; w++) {  // T23 (exh E3): timed out while announced and not yet read, GIVEUP quarantines it (B-124), then the
		Rig g;                     // drive reads it and completes it late (legal, B-136); w 1: read a second time while at the drive
		g.start(0);
		g.put(0, t);
		g.ring(0);
		g.sb.sq_db(0, 1);
		g.recs(0, {xrec(t, 0, 0), exc(0, RTL_X_TIMEOUT, 0, 1, 0, 0, 1)});
		g.put(0, mk_desc(RTL_OP_GIVEUP, 0, 0, ar, 0, 0, 0, 0x22, 0));
		g.ring(0);
		g.recs(0, {fin(t, ar, 0x22)});
		g.drive_reads(0, 0, t, 0);
		if (w) {
			g.drive_reads(0, 1, t, 0);
		}
		g.sb.cqe(0, 0, 0, 0x33, 0);
		expect_n(g, "S3", w, w ? "late: a second read of the given-up timed-out IO" : "late: the given-up timed-out IO read after its final");
	}
	for (int k = 0; k < 4; k++) {  // k 0: legal; 1: the ABORT names drive 1; 2: t read and completed late; 3: legal, then cid 0 reused
		Rig g(2);
		g.start(0);
		g.put(0, t);
		g.ring(0);
		if (k == 2) {
			g.drive_reads(0, 0, t, 0);
		}
		g.recs(0, {xrec(t, 0, 0), exc(0, RTL_X_TIMEOUT, 0, 1, 0, 0, 1)});
		if (k == 2) {
			g.sb.cqe(0, 0, 0, 0x11, 0);
			g.recs(0, {fin(t, 0, 0x11)});
		} else {
			g.put(0, mk_desc(RTL_OP_GIVEUP, 0, 0, ar, 0, 0, 0, 0x22, 0));
			g.ring(0);
			g.recs(0, {fin(t, ar, 0x22)});
		}
		uint64_t ck = g.ctl(0, RTL_OP_ABORT, 0xB1, 0, k == 1 ? 1 : 0);
		g.ring(0);
		g.recs(0, {rec(ck, 0, 0, 9, RTL_RF_VALID)});
		if (k == 3) {  // the ABORT freed cid 0 (A-19): a new IO takes it, and the given-up IO is released
			g.put(0, u);
			g.ring(0);
			g.drive_reads(0, 0, u, 0);
			g.sb.cqe(0, 0, 0, 0x33, 0);
			g.recs(0, {fin(u, 0, 0x33)});
			CHECK(g.sb.live() == 0);
		}
		expect_n(g, "S2", k == 1 || k == 2 ? 1 : 0, k == 1 ? "A-19: ABORT bit 0 on another drive" : k == 2 ? "A-19: ABORT bit 0 after a "
			 "completed timed-out IO" : "A-19: ABORT of a given-up never-read IO");
	}
}

// Sb::tile_reset (B-132: SHUTDOWN lasts until reset): an IO in flight at the reset is lost; after it, registration and IOs start over
void t_sb_reset()
{
	const Desc a = rd(0xA1, 0x100);
	{
		Rig g;
		g.start(0);
		g.put(0, a);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.sb.tile_reset();
		expect_n(g, "S1", 1, "reset: an IO in flight");
	}
	{
		Rig g;
		for (int life = 0; life < 2; life++) {
			if (life) {
				g.sb.tile_reset();
				g.sb.queue_created(0);
				g.sb.queue_created(1);
			}
			g.start(0);
			g.put(0, a);
			g.ring(0);
			g.drive_reads(0, 0, a, 0);
			g.sb.cqe(0, 0, 0, 0x11, 0);
			g.recs(0, {fin(a, 0, 0x11)});
		}
		expect_n(g, "S1", 0, "reset: the same IO before and after a reset");
		CHECK(g.sb.live() == 0);
	}
}
