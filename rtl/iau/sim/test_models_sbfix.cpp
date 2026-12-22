// test_models_sbfix.cpp: scoreboard self-tests of the T20a spec and quality fixes (wrong behaviour fires, legal twin passes).
#include "test_models.h"

// T20a spec fixes: each narrowed relaxation fires on the wrong behaviour it used to accept, and passes the legal one
void t_sb_narrow()
{
	const Desc a = rd(0xA1, 0x100), b2 = rd(0xB1, 0x200);
	const uint16_t nnr = RTL_STATUS_NAMESPACE_NOT_READY, gs = 0x8010;
	const Desc retry0 = mk_desc(RTL_OP_RETRY, 0, 0, 0, 0, 0, 0, 0, 0);
	auto expect = [&](Rig &g, const char *rule, uint64_t n, const char *what) {
		CHECK(g.rep.count(rule) == n && g.rep.total == n);
		if (g.rep.count(rule) != n || g.rep.total != n) {
			printf("  narrow %s: %s fired %llu of %llu reports (expected %llu)\n", what, rule, (unsigned long long)g.rep.count(rule),
			       (unsigned long long)g.rep.total, (unsigned long long)n);
		}
	};
	auto error0 = [&](Rig &g) {  // a read as cid 0, completes with an error, ERROR notice
		g.put(0, a);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.sb.cqe(0, 0, nnr, 0x11, 0);
		g.recs(0, {xrec(a, nnr, 0x11), exc(0, RTL_X_ERROR, 0, 1, 0, 0, 0)});
	};
	auto busy = [&](Rig &g, uint64_t p) {  // the RETRY at position p refused (B-038)
		g.recs(0, {rec(0, 0, nnr, 0, RTL_RF_VALID | RTL_RF_EXC), exc(0, RTL_X_BUSY, 0, 0, p & 1, (uint32_t)(p / 2), 0)});
	};
	// 1. a late error final (B-097) only after a TIMEOUT or a reset-form RETRY_ALL resend of an ERROR-parked slot
	for (int good = 0; good < 2; good++) {  // ERROR, accepted RETRY, the resend fails: a new ERROR notice (B-098), not a final
		Rig g;
		g.start(0);
		error0(g);
		g.put(0, retry0);
		g.ring(0);
		g.drive_reads(0, 1, a, 0);
		g.sb.cqe(0, 0, nnr, 0x22, 0);
		g.recs(0, good ? std::vector<Rec>{xrec(a, nnr, 0x22), exc(0, RTL_X_ERROR, 0, 2, 0, 0, 0)} : std::vector<Rec>{fin(a, nnr, 0x22)});
		expect(g, "S2", good ? 0 : 1, "error final after an accepted RETRY");
	}
	{  // TIMEOUT, RETRY, late error with its ERROR notice, RETRY, the resend fails: no final (o.tmo is not sticky)
		Rig g;
		g.start(0);
		g.put(0, a);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.recs(0, {xrec(a, 0, 0), exc(0, RTL_X_TIMEOUT, 0, 1, 0, 0, 1)});
		g.put(0, retry0);
		g.ring(0);
		g.sb.cqe(0, 0, nnr, 0x11, 0);
		g.recs(0, {xrec(a, nnr, 0x11), exc(0, RTL_X_ERROR, 0, 2, 0, 0, 1)});
		g.put(0, retry0);
		g.ring(0);
		g.drive_reads(0, 1, a, 0);
		g.sb.cqe(0, 0, nnr, 0x22, 0);
		g.recs(0, {fin(a, nnr, 0x22)});
		expect(g, "S2", 1, "error final after TIMEOUT then ERROR");
	}
	{  // legal: TIMEOUT, late error completion, plain final (B-097)
		Rig g;
		g.start(0);
		g.put(0, a);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.recs(0, {xrec(a, 0, 0), exc(0, RTL_X_TIMEOUT, 0, 1, 0, 0, 1)});
		g.sb.cqe(0, 0, nnr, 0x11, 0);
		g.recs(0, {fin(a, nnr, 0x11)});
		expect(g, "S2", 0, "late error after TIMEOUT");
	}
	{  // legal: ERROR-parked, reset-form RETRY_ALL resends it (B-129: NOTICE kept, OUT set), the resend fails: plain final (B-097)
		Rig g;
		g.start(0);
		error0(g);
		g.ctl(0, RTL_OP_DRIVE_DOWN, 0);
		g.ring(0);
		g.sb.queue_deleted(0);
		g.sb.queue_deleted(1);
		g.sb.queue_created(0);
		g.sb.queue_created(1);
		g.ctl(0, RTL_OP_DRIVE_RETRY_ALL, 0);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.sb.cqe(0, 0, nnr, 0x33, 0);
		g.recs(0, {fin(a, nnr, 0x33)});
		expect(g, "S2", 0, "late error after a reset walk");
	}
	// 2. from DETACH exec on, a slot not at a drive is freed only as ERROR-parked with no accepted RETRY or after a completion
	// (B-131, B-098, B-096); also once REGISTERED reads 0 (orphans)
	auto reuse = [&](Rig &g) {  // core 1's IO takes cid 0
		g.put(1, b2);
		g.ring(1);
		g.drive_reads(1, 0, b2, 0);
	};
	for (int orphan = 0; orphan < 2; orphan++) {  // a TIMEOUT-noticed command the drive never read: quarantined
		Rig g;
		g.start(0);
		g.start(1);
		g.put(0, a);
		g.ring(0);
		g.recs(0, {xrec(a, 0, 0), exc(0, RTL_X_TIMEOUT, 0, 1, 0, 0, 1)});
		g.sb.detach_exec(0);
		if (orphan) {
			g.sb.detached(0);
		}
		reuse(g);
		expect(g, "S4", 1, orphan ? "orphan TIMEOUT never read" : "detach TIMEOUT never read");
	}
	{  // legal: the detaching core's IO at its drive, the queues deleted, a reset-form RETRY_ALL: B-129 ends the CB slot (rand seed 122)
		Rig g;
		g.start(0);
		g.start(1);
		g.put(0, a);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.sb.detach_exec(0);
		g.ctl(1, RTL_OP_DRIVE_DOWN, 0);
		g.ring(1);
		g.sb.queue_deleted(0);
		g.sb.queue_deleted(1);
		g.sb.queue_created(0);
		g.sb.queue_created(1);
		g.ctl(1, RTL_OP_DRIVE_RETRY_ALL, 0);
		g.ring(1);
		g.sb.detached(0);
		reuse(g);
		expect(g, "S4", 0, "orphan ended by a reset walk");
	}
	// ERROR-parked: a RETRY accepted (FETCHED covers its line with no BUSY, D-042) leaves its resend quarantined (k 0); no RETRY (1),
	// a refused one (2), or one whose BUSY may have been dropped at det (3, B-113: no FETCHED past it) is freed by the walk
	for (int k = 0; k < 4; k++) {
		Rig g;
		g.start(0);
		g.start(1);
		error0(g);
		if (k != 1) {
			uint64_t p = g.put(0, retry0);
			g.ring(0);
			if (k == 0) {
				g.recs(0, {fetched((uint32_t)(p / 2 + 1))});
			} else if (k == 2) {
				busy(g, p);
			}
		}
		g.sb.detach_exec(0);
		reuse(g);
		expect(g, "S4", k == 0 ? 1 : 0, k == 0 ? "detach accepted RETRY" : k == 1 ? "detach parked" : k == 2 ? "detach refused RETRY"
										  : "detach RETRY outcome unknown");
	}
	// 3. a refused RETRY (BUSY, B-038) leaves no resend to read after a dead-form final (B-130)
	for (int good = 0; good < 2; good++) {
		Rig g;
		g.start(0);
		error0(g);
		if (good) {  // the RETRY is taken before the drive goes down: its resend may still be read
			g.put(0, retry0);
			g.ctl(0, RTL_OP_DRIVE_DOWN, 0);
			g.ring(0);
		} else {
			g.ctl(0, RTL_OP_DRIVE_DOWN, 0);
			uint64_t p = g.put(0, retry0);
			g.ring(0);
			busy(g, p);
		}
		g.ctl(0, RTL_OP_DRIVE_GIVEUP_ALL, 0, gs);
		g.ring(0);
		g.recs(0, {fin(a, gs, 0)});
		g.drive_reads(0, 1, a, 0);
		expect(g, "S3", good ? 0 : 1, good ? "resend after an accepted RETRY" : "resend after a refused RETRY");
	}
	// 4. a SHUTDOWN ghost is read only with the slot its ABORTED named (B-132)
	for (int good = 0; good < 2; good++) {
		Rig g;
		g.start(0);
		g.put(0, a);
		g.ring(0);
		g.ctl(0, RTL_OP_SHUTDOWN, 0, gs);
		g.ring(0);
		g.recs(0, {xrec(a, gs, 0), exc(2, RTL_X_ABORTED, 0, 0, 0, 0, 0)});
		g.drive_reads(0, 0, a, good ? 2 : 3);
		expect(g, "S3", good ? 0 : 1, good ? "ghost with its cid" : "ghost with another cid");
	}
}


// T20a quality round: each wrong behaviour the earlier sb accepted (fires now), beside its legal twin (passes)
void t_sb_quality()
{
	const Desc a = rd(0xA1, 0x100), b2 = rd(0xB1, 0x200);
	const uint16_t nnr = RTL_STATUS_NAMESPACE_NOT_READY;
	const Desc retry0 = mk_desc(RTL_OP_RETRY, 0, 0, 0, 0, 0, 0, 0, 0);
	auto expect = [&](Rig &g, const char *rule, uint64_t n, const char *what) {
		CHECK(g.rep.count(rule) == n && g.rep.total == n);
		if (g.rep.count(rule) != n || g.rep.total != n) {
			printf("  quality %s: %s fired %llu of %llu reports (expected %llu)\n", what, rule, (unsigned long long)g.rep.count(rule),
			       (unsigned long long)g.rep.total, (unsigned long long)n);
		}
	};
	auto reuse = [&](Rig &g) {  // core 1's IO takes cid 0
		g.put(1, b2);
		g.ring(1);
		g.drive_reads(1, 0, b2, 0);
	};
	auto requeue = [&](Rig &g) {  // the drive sequence of core 0 up to a reset-form RETRY_ALL (B-129)
		g.ctl(0, RTL_OP_DRIVE_DOWN, 0);
		g.ring(0);
		g.sb.queue_deleted(0);
		g.sb.queue_deleted(1);
		g.sb.queue_created(0);
		g.sb.queue_created(1);
		g.ctl(0, RTL_OP_DRIVE_RETRY_ALL, 0);
		g.ring(0);
	};
	auto tmo = [&](Rig &g) {  // a read as cid 0, read by the drive, TIMEOUT notice
		g.put(0, a);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.recs(0, {xrec(a, 0, 0), exc(0, RTL_X_TIMEOUT, 0, 1, 0, 0, 1)});
	};
	auto retry = [&](Rig &g, bool taken) {  // RETRY of slot 0; taken: FETCHED passes its line (no BUSY, D-042)
		uint64_t p = g.put(0, retry0);
		g.ring(0);
		if (taken) {
			g.recs(0, {fetched((uint32_t)(p / 2 + 1))});
		}
	};
	// 1. a BUSY-refused IO resent with the same cb_arg starts afresh: a queue delete before the resend is not the resend's (fix 1)
	for (int k = 0; k < 3; k++) {  // k 0: no delete, 1: delete before the resend (fired nothing before the fix), 2: legal, completed
		Rig g;
		g.start(0);
		g.start(1);
		uint64_t p = g.put(0, a);
		g.ring(0);
		g.recs(0, {xrec(a, nnr, 0), exc(RTL_EXC_SLOT_NONE, RTL_X_BUSY, 0, 0, p & 1, (uint32_t)(p / 2), 0)});
		if (k) {
			g.sb.queue_deleted(0);
			g.sb.queue_deleted(1);
			g.sb.queue_created(0);
			g.sb.queue_created(1);
		}
		g.put(0, a);
		g.ring(0);
		g.recs(0, {xrec(a, 0, 0), exc(0, RTL_X_TIMEOUT, 0, 1, 0, 0, 1)});
		if (k == 2) {  // the drive reads the resend and completes it: a DETACH walk may free the slot (B-096)
			g.drive_reads(0, 0, a, 0);
			g.sb.cqe(0, 0, 0, 0, 0);
		}
		g.sb.detach_exec(0);
		reuse(g);
		expect(g, "S4", k < 2 ? 1 : 0, k == 0 ? "refused resend" : k == 1 ? "refused resend after a queue delete" : "refused resend completed");
	}
	// 2. after a TIMEOUT a late error is a final plain record only while no decision was taken (B-097); a RETRY FETCHED passed
	// before the completion was taken, so the error is an ERROR notice (B-098); an unanswered TIMEOUT never gives one
	for (int k = 0; k < 4; k++) {  // k 0: RETRY taken, plain final; 1: taken, ERROR notice; 2: RETRY in the window, plain final; 3: notice
		Rig g;
		g.start(0);
		tmo(g);
		retry(g, k < 2);
		g.sb.cqe(0, 0, nnr, 0x11, 0);
		g.recs(0, k & 1 ? std::vector<Rec>{xrec(a, nnr, 0x11), exc(0, RTL_X_ERROR, 0, 2, 0, 0, 1)} : std::vector<Rec>{fin(a, nnr, 0x11)});
		expect(g, "S2", k == 0 ? 1 : 0, k == 0 ? "plain error after a taken RETRY" : k == 1 ? "ERROR after a taken RETRY"
							   : k == 2 ? "plain error, RETRY outcome unknown" : "ERROR, RETRY outcome unknown");
	}
	for (int k = 0; k < 3; k++) {  // k 0: no decision, ERROR notice; 1: the RETRY refused, ERROR notice; 2: legal, no decision, plain
		Rig g;
		g.start(0);
		tmo(g);
		if (k == 1) {
			uint64_t p = g.put(0, retry0);
			g.ring(0);
			g.recs(0, {rec(0, 0, nnr, 0, RTL_RF_VALID | RTL_RF_EXC), exc(0, RTL_X_BUSY, 0, 0, p & 1, (uint32_t)(p / 2), 0)});
		}
		g.sb.cqe(0, 0, nnr, 0x11, 0);
		g.recs(0, k < 2 ? std::vector<Rec>{xrec(a, nnr, 0x11), exc(0, RTL_X_ERROR, 0, 2, 0, 0, 1)} : std::vector<Rec>{fin(a, nnr, 0x11)});
		expect(g, "S2", k < 2 ? 1 : 0, k == 0 ? "ERROR on an unanswered TIMEOUT" : k == 1 ? "ERROR on a TIMEOUT whose RETRY was refused"
							 : "plain error on an unanswered TIMEOUT");
	}
	// 2b. the slot of a late error after a taken RETRY is parked by its ERROR notice: no reuse before it (staged_ok, late())
	for (int taken = 0; taken < 2; taken++) {
		Rig g;
		g.start(0);
		g.start(1);
		tmo(g);
		retry(g, taken);
		g.sb.cqe(0, 0, nnr, 0x11, 0);
		reuse(g);
		expect(g, "S4", taken ? 1 : 0, taken ? "reuse after a late error, RETRY taken" : "reuse after a late error, RETRY outcome unknown");
	}
	// 3. a reset walk keeps an ERROR-parked slot's NOTICE (wo, B-129) only while its RETRY is not known taken; a taken one cleared
	// NOTICE (B-123, run in intake order B-122), so the resend's error is an ERROR notice
	for (int good = 0; good < 2; good++) {
		Rig g;
		g.start(0);
		g.put(0, a);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.sb.cqe(0, 0, nnr, 0x11, 0);
		g.recs(0, {xrec(a, nnr, 0x11), exc(0, RTL_X_ERROR, 0, 1, 0, 0, 0)});
		retry(g, true);
		requeue(g);
		g.drive_reads(0, 0, a, 0);
		g.sb.cqe(0, 0, nnr, 0x22, 0);
		g.recs(0, good ? std::vector<Rec>{xrec(a, nnr, 0x22), exc(0, RTL_X_ERROR, 0, 2, 0, 0, 0)} : std::vector<Rec>{fin(a, nnr, 0x22)});
		expect(g, "S2", good ? 0 : 1, good ? "reset walk after a taken RETRY, ERROR" : "reset walk after a taken RETRY, plain error");
	}
	// 4a. wo only for the reset form: a dead-form RETRY_ALL (down, no queue set created again) resends nothing (B-127..B-130)
	{
		Rig g;
		g.start(0);
		g.put(0, a);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.sb.cqe(0, 0, nnr, 0x11, 0);
		g.recs(0, {xrec(a, nnr, 0x11), exc(0, RTL_X_ERROR, 0, 1, 0, 0, 0)});
		g.ctl(0, RTL_OP_DRIVE_DOWN, 0);
		g.ring(0);
		g.ctl(0, RTL_OP_DRIVE_RETRY_ALL, 0);
		g.ring(0);
		g.drive_reads(0, 1, a, 0);
		g.sb.cqe(0, 0, nnr, 0x22, 0);
		g.recs(0, {fin(a, nnr, 0x22)});
		expect(g, "S2", 1, "plain error after a dead-form RETRY_ALL");
	}
	// 4b. wo ends at the next notice: reset walk, a RETRY, its resend's ERROR notice, a RETRY, the resend's plain error is wrong
	{
		Rig g;
		g.start(0);
		g.put(0, a);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.sb.cqe(0, 0, nnr, 0x11, 0);
		g.recs(0, {xrec(a, nnr, 0x11), exc(0, RTL_X_ERROR, 0, 1, 0, 0, 0)});
		requeue(g);
		retry(g, false);
		g.drive_reads(0, 0, a, 0);
		g.sb.cqe(0, 0, nnr, 0x22, 0);
		g.recs(0, {xrec(a, nnr, 0x22), exc(0, RTL_X_ERROR, 0, 2, 0, 0, 0)});
		retry(g, false);
		g.drive_reads(0, 1, a, 0);
		g.sb.cqe(0, 0, nnr, 0x33, 0);
		g.recs(0, {fin(a, nnr, 0x33)});
		expect(g, "S2", 1, "plain error after the reset walk's notice was answered");
	}
	// 4c. t_sb_narrow's detach k 0 / 3 as orphans: the RETRY's acceptance is frozen at detached() (no records after det)
	for (int taken = 0; taken < 2; taken++) {
		Rig g;
		g.start(0);
		g.start(1);
		g.put(0, a);
		g.ring(0);
		g.drive_reads(0, 0, a, 0);
		g.sb.cqe(0, 0, nnr, 0x11, 0);
		g.recs(0, {xrec(a, nnr, 0x11), exc(0, RTL_X_ERROR, 0, 1, 0, 0, 0)});
		retry(g, taken);
		g.sb.detach_exec(0);
		g.sb.detached(0);
		reuse(g);
		expect(g, "S4", taken ? 1 : 0, taken ? "orphan accepted RETRY" : "orphan RETRY outcome unknown");
	}
}