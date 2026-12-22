// scen_c.cpp: directed scenarios, part b1, exceptions and drive control (plan Task 18): f6_error, f7_timeout, f8_abort, f9_reset,
// f9_queue_delete, shutdown. V5.5: every expected value is written from the spec and decisions cited above each scenario (NVMe base
// 1.4 for status codes, review/decisions.md D-0xx, design.md B-0xx for the IAU's own rules), never copied from a run. The scoreboard
// (sb.cpp) checks every IO on top; the asserts here are the scenario's own outcomes. Control answers are read through the Tk
// observation of their cookie (Core::send_ctl). Hang bounds: config() sets c.max_cycles (--max-cycles overrides).
#include "scen_tk.h"

namespace iau2 {
namespace {

// -------------------------------------------------------------------------------------------------------- f6_error
// FN-6 / F6 / D-042 (driver policy) / B-098: a drive error completion makes an ERROR notice (notices = error and timeout notices
// so far, this one included, timeouts 0), no record yet. Policy: RETRY while the status is retryable (SPDK: Namespace Not Ready
// without DNR) and the retries so far are below transport_retry_count (4), else GIVEUP with the notice's status and cdw0 (D-042:
// GIVEUP's buffer field is the final record's cdw0). RETRY of an error-parked slot resends (D-038): the drive reads the command
// again (page list too). A: one error, RETRY, success. B: a non-retryable error: ERROR, GIVEUP, final status and cdw0 = the drive's.
// C: always retryable: 5 notices, 4 RETRY, then GIVEUP (5 reads of the command). D: as A for a 64 KiB read (page list read twice).
// The seed varies the drive latency (and so the order of the 24 plain IOs).
static void f6_cfg(TbCfg &c)
{
	c.max_cycles = 3000000;  // hang bound per wait, 20 times a pass
	cfg_cores(c, 1, 1);
	c.ssd.lat_lo = 1000;
	c.ssd.lat_hi = 3000;
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 200;
}
static void f6_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	std::vector<std::deque<Desc>> q(1);
	auto add = [&](uint32_t op, uint32_t blocks, int ncmd, uint32_t nerr, uint16_t st) {
		H::Io io = h.mk(0, 0, false, ncmd, blocks, op);
		if (nerr) {
			Fault f;
			f.nerr = nerr;
			f.errst = st;
			e.ssd.plan[io.key] = f;
		}
		q[0].push_back(io.d);
		return io;
	};
	H::Io A = add(RTL_OP_READ, 8, 2, 1, NVME_ST_NS_NOT_READY), B = add(RTL_OP_WRITE, 8, 1, 1000, ST_DATA_XFER);
	H::Io C = add(RTL_OP_READ, 8, 5, 1000, NVME_ST_NS_NOT_READY), D = add(RTL_OP_READ, 128, 2, 1, NVME_ST_NS_NOT_READY);
	for (int i = 0; i < 24; i++) {
		add(i % 2 ? RTL_OP_WRITE : RTL_OP_READ, 8, 1, 0, 0);
	}
	t.run(q, 8);
	for (const H::Io &x : {A, D}) {  // one ERROR notice, then success
		const Obs &o = t.obs[x.cb];
		t.ok(x.cb);
		t.ck(o.nots.size() == 1 && o.nots[0].kind == RTL_X_ERROR && o.nots[0].notices == 1 && o.nots[0].touts == 0 &&
			     o.nots[0].st == NVME_ST_NS_NOT_READY && t.cqes[x.key].size() == 2 && o.nots[0].cdw0 == t.cqes[x.key][0].second,
		     "IO 0x%llx: %zu notices, the first kind %d notices %d status 0x%x; %zu CQEs", (unsigned long long)x.cb, o.nots.size(),
		     o.nots.empty() ? 0 : o.nots[0].kind, o.nots.empty() ? 0 : o.nots[0].notices, o.nots.empty() ? 0 : o.nots[0].st,
		     t.cqes[x.key].size());
	}
	{  // B: GIVEUP at once, with the notice's status and cdw0
		const Obs &o = t.obs[B.cb];
		t.ck(o.done && o.kind == 0 && t.cqes[B.key].size() == 1 && o.st == ST_DATA_XFER && o.cdw0 == t.cqes[B.key][0].second &&
			     o.nots.size() == 1 && o.nots[0].st == ST_DATA_XFER,
		     "B: final kind %d status 0x%x cdw0 0x%x, %zu notices, %zu CQEs", o.kind, o.st, o.cdw0, o.nots.size(), t.cqes[B.key].size());
	}
	{  // C: notices 1..5, final = GIVEUP of the fifth
		const Obs &o = t.obs[C.cb];
		bool seq = o.nots.size() == 5;
		for (size_t i = 0; i < o.nots.size(); i++) {
			seq &= o.nots[i].notices == i + 1 && o.nots[i].touts == 0 && o.nots[i].kind == RTL_X_ERROR;
		}
		t.ck(seq && t.cqes[C.key].size() == 5, "C: %zu notices (want 1..5 in order), %zu CQEs", o.nots.size(), t.cqes[C.key].size());
		t.ck(o.done && o.kind == 0 && o.st == NVME_ST_NS_NOT_READY && !t.cqes[C.key].empty() && o.cdw0 == t.cqes[C.key].back().second, "C: final status 0x%x cdw0 0x%x", o.st, o.cdw0);
	}
	uint64_t plain = 0;
	for (auto &kv : t.obs) {
		plain += kv.second.done && kv.second.kind == 0 && (kv.first >> 56) != 0xC0;
	}
	t.ck(plain == t.total_ios, "%llu IOs of %llu ended with a plain record", (unsigned long long)plain, (unsigned long long)t.total_ios);
	t.cmds_done("f6_error");
	t.min_events("S1", t.total_ios);
	t.min_events("S2", t.total_ios + 8);  // plus the 8 ERROR notices (1 + 1 + 5 + 1)
	t.min_events("S3", t.n_want);
}

// ----------------------------------------------------------------------------------------------------- f7_timeout
// FN-6 / F7 / D-038 / D-039 / B-119, B-120 (an IO times out 1 to 3 ticks after admission or restart, never earlier), B-096, B-097,
// B-124. The tick is a register (design 5.4, TICK_CYC_MIN = 655,360 cycles on the must build, so one timeout would take 1.3-2 M
// cycles). This scenario runs the tick at 100,000 cycles (small build 20,000): an idle pass visits 16,384 slots in about 33,000
// cycles, below the tick (no sweep overrun), a timeout takes 100-300 K cycles, and the IOs of the run (drive latency 1,000 cycles,
// far below one tick) never time out except the withheld ones. Cases (core 0 follows the driver policy, retry_count 4; core 1
// has retry_count 0, so its first TIMEOUT notice gets GIVEUP, status Command Abort Requested with DNR, D-042):
//  a) withheld, TIMEOUT notice, RETRY (the slot restarts its timer, no resend: the drive reads the command once, D-038), the drive
//     completes 3,000 cycles later (after the decision): a normal final record, no LATE;
//  b) withheld, TIMEOUT notice, the drive completes at once (before the RETRY executes): B-097 delivers the final record at once,
//     LATE 1; the RETRY then only frees the slot;
//  c) withheld through two timeouts (notices 1, 2; timeouts 1, 2; the second comes 1-3 ticks after the restart), then completes;
//  d) core 1: withheld, TIMEOUT, GIVEUP: the final record (status 32782, cdw0 0), the slot is quarantined (gauge 1) and only the
//     late completion frees it (B-096): LATE 1, gauge 0.
// Counters: TIMEOUTS = notices sent (1 + 1 + 2 + 1), LATE = 2. The seed varies the drive latency.
static void f7_cfg(TbCfg &c)
{
	const bool full = c.b.is_must_size();
	cfg_cores(c, 2, 1);
	c.tick_cyc = full ? 100000 : 20000;
	c.max_cycles = full ? 3000000 : 1000000;  // hang bound per wait: 6 ticks of case c) are 600 K cycles
	c.ssd.lat_lo = 500;
	c.ssd.lat_hi = 1500;
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
}
static void f7_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const bool c_on = e.cfg.b.is_must_size();  // case c) needs 3 held IOs on core 0; the small build bounds a core to 2 in flight
	const uint64_t T = e.cfg.tick_cyc;
	e.cores[1]->cfg.retry_count = 0;
	{  // plain IOs first
		std::vector<std::deque<Desc>> q(2);
		for (int c = 0; c < 2; c++) {
			for (int i = 0; i < 6; i++) {
				q[c].push_back(h.mk(c, 0).d);
			}
		}
		t.run(q, 4);
	}
	H::Io a = h.mk(0, 0, true), b = h.mk(0, 0, true), d = h.mk(1, 0, true);
	H::Io c = c_on ? h.mk(0, 0, true) : a;
	std::map<uint64_t, uint64_t> rel_at;  // command key -> cycle the drive completes it
	for (int core = 0; core < 2; core++) {
		auto base = e.cores[core]->on_rec;
		e.cores[core]->on_rec = [&, base](const Rec &r, const Rec *x) {
			base(r, x);
			if (!x || gb(x->data(), FLD(EXC_KIND)) != RTL_X_TIMEOUT) {
				return;
			}
			uint64_t cb = gb(r.data(), FLD(REC_CB_ARG));
			if (cb == a.cb) {
				rel_at[a.key] = e.now + 3000;
			} else if (cb == b.cb) {
				e.ssd.release(b.key);
			} else if (c_on && cb == c.cb && t.obs[cb].nots.size() == 2) {
				rel_at[c.key] = e.now + 3000;
			}
		};
	}
	std::vector<H::Io> all{a, b, d};
	if (c_on) {
		all.push_back(c);
	}
	for (const H::Io &x : all) {
		h.put((int)(x.cb >> 48) - 1, x.d);
	}
	// admission window (B-119): admission lies between the doorbell ring and the drive's read of the command (the drive is told after
	// the stamp), so notice - ring >= 1 tick and notice - read <= 3 ticks are both implied by "1 to 3 ticks after admission"
	std::map<uint64_t, uint64_t> rd_at;
	{
		auto base = e.ssd.on_cmd;
		e.ssd.on_cmd = [&, base](int q, uint32_t pos, const uint8_t *cm) {
			rd_at.emplace(gb(cm, FLD(NVC_CDW10)) | gb(cm, FLD(NVC_CDW11)) << 32, e.now);
			base(q, pos, cm);
		};
	}
	const uint64_t ring_at = e.now;
	e.cores[0]->ring(e.now);
	e.cores[1]->ring(e.now);
	h.wait(
		[&] {
			for (auto it = rel_at.begin(); it != rel_at.end();) {
				if (e.now >= it->second) {
					e.ssd.release(it->first);
					it = rel_at.erase(it);
				} else {
					++it;
				}
			}
			return h.all_done(all);
		},
		"the four withheld IOs");
	// d) quarantined until the late completion
	t.ck(t.obs[d.cb].kind == 0 && t.obs[d.cb].st == ST_ABORT_REQ && t.obs[d.cb].cdw0 == 0,
	     "d) GIVEUP final: kind %d status 0x%x cdw0 0x%x, want a plain record, status 0x%x, cdw0 0", t.obs[d.cb].kind, t.obs[d.cb].st, t.obs[d.cb].cdw0,
	     (unsigned)ST_ABORT_REQ);
	t.ck(t.obs[d.cb].nots.size() == 1 && t.obs[d.cb].nots[0].kind == RTL_X_TIMEOUT && t.obs[d.cb].nots[0].notices == 1 && t.obs[d.cb].nots[0].touts == 1,
	     "d) notices %zu", t.obs[d.cb].nots.size());
	uint64_t qg = h.cnt(RTL_CNT_QUARANTINED);
	t.ck(qg == 1, "d) quarantined gauge %llu after the GIVEUP of a slot that may be at the drive, want 1", (unsigned long long)qg);
	e.ssd.release(d.key);
	h.gauge_zero("d) late completion");
	// a), b), c)
	for (const H::Io &x : {a, b}) {
		const Obs &o = t.obs[x.cb];
		t.ok(x.cb);
		t.ck(o.nots.size() == 1 && o.nots[0].kind == RTL_X_TIMEOUT && o.nots[0].notices == 1 && o.nots[0].touts == 1,
		     "IO 0x%llx: %zu notices, want one TIMEOUT (notices 1, timeouts 1)", (unsigned long long)x.cb, o.nots.size());
		t.ck(!o.nots.empty() && o.cyc > o.nots[0].cyc, "IO 0x%llx: final record before the notice", (unsigned long long)x.cb);
	}
	for (const H::Io &x : all) {  // first TIMEOUT notice of each withheld IO; kRecordReadSlack for the core's record read (as in c)
		const Obs &o = t.obs[x.cb];
		if (o.nots.empty() || !rd_at.count(x.key)) {
			t.ck(false, "IO 0x%llx: no notice or no command read recorded", (unsigned long long)x.cb);
			continue;
		}
		uint64_t n = o.nots[0].cyc, lo = n - ring_at, hi = n - rd_at[x.key];
		t.ck(lo >= T && hi <= 3 * T + kRecordReadSlack, "IO 0x%llx: first TIMEOUT %llu cycles after the ring and %llu after the command read, tick %llu: want 1 to 3 ticks",
		     (unsigned long long)x.cb, (unsigned long long)lo, (unsigned long long)hi, (unsigned long long)T);
		printf("f7_timeout: IO 0x%llx first TIMEOUT %.2f ticks after the ring, %.2f after the command read\n", (unsigned long long)x.cb, (double)lo / T, (double)hi / T);
	}
	uint32_t nto = 3;  // TIMEOUT notices of a, b, d
	if (c_on) {
		const Obs &o = t.obs[c.cb];
		t.ok(c.cb);
		bool two = o.nots.size() == 2 && o.nots[1].kind == RTL_X_TIMEOUT && o.nots[1].notices == 2 && o.nots[1].touts == 2;
		t.ck(two, "c) %zu notices, want two TIMEOUTs (notices 1, 2; timeouts 1, 2)", o.nots.size());
		if (two) {  // the restart: the second timeout comes 1 to 3 ticks after the RETRY (B-120), the RETRY about 300 cycles after the first
			uint64_t gap = o.nots[1].cyc - o.nots[0].cyc;
			t.ck(gap + kRecordReadSlack >= T && gap <= 3 * T + kRecordReadSlack, "c) second TIMEOUT %llu cycles after the first, tick %llu: want 1 to 3 ticks", (unsigned long long)gap,
			     (unsigned long long)T);
			printf("f7_timeout: tick %llu, case c) TIMEOUT notices at cycles %llu and %llu (gap %llu)\n", (unsigned long long)T,
			       (unsigned long long)o.nots[0].cyc, (unsigned long long)o.nots[1].cyc, (unsigned long long)gap);
		}
		nto = 5;
	}
	t.ok(a.cb);
	t.cmds_done("f7_timeout");  // no resend after a RETRY of a timed-out slot: each command read once
	sc.exact[RTL_CNT_TIMEOUTS] = nto;  // a, b, (c twice), d
	sc.exact[RTL_CNT_LATE] = 2;            // b (B-097) and d (B-096)
	t.min_events("S1", t.total_ios);
	t.min_events("S2", t.total_ios + nto);
	t.min_events("S3", t.n_want);
}

// ----------------------------------------------------------------------------------------------------------- f8_abort
// FN-6 / D-038 / D-042 / B-040, B-125: ABORT names a cb_arg and a drive (only that drive's queues, only this core's slots). IOs
// not yet announced to the drive (the unannounced tail of a queue) are cancelled: an ABORTED exception (Command Abort Requested,
// DNR, status 32782) each, the IO never reaches the drive, and the answer's cdw0 bit 0 = 0. An IO already announced, a cb_arg of
// no IO, an IO of the other drive: nothing cancelled, answer bit 0 = 1, the IO runs on and completes. To hold IOs unannounced the
// drive's doorbell face is stalled (db_ready 0): the first doorbells fill the doorbell skid and the later IOs of the burst stay
// unannounced. IOs X1..X8 on drive 0: ABORT(X8) cancels; ABORT(X1) (announced), ABORT(X7 on drive 1) (other drive; must build)
// and ABORT(no such cb) cancel nothing and X1..X7 complete; then Y is read by the drive (withheld) and ABORT(Y) cancels nothing,
// Y completes; ABORT(Y) of a finished IO also answers bit 0 = 1. The small build cannot guarantee an unannounced IO (2 doorbell
// skid entries cover its whole burst), so it runs only the announced and unknown cases.
static void f8_cfg(TbCfg &c)
{
	c.max_cycles = 1000000;  // hang bound per wait, about 20 times a pass
	cfg_cores(c, 1, 2);
	c.ssd.lat_lo = 1000;
	c.ssd.lat_hi = 3000;
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
}
static void f8_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const bool full = e.cfg.b.is_must_size();
	const uint32_t N = full ? 8 : 2;
	e.ssd.cfg.db_bp_pct = 100;
	std::vector<H::Io> x;
	for (uint32_t i = 0; i < N; i++) {
		x.push_back(h.mk(0, 0, false, full && i == N - 1 ? 0 : 1));  // X8 must never be read by the drive
		h.put(0, x.back().d);
	}
	e.cores[0]->ring(e.now);
	settle(e, 4000);  // every IO admitted; the doorbells are stuck behind the stalled face
	t.ck(e.ssd.n_cmds == 0, "a command reached the drive through the stalled doorbell face");
	const H::Io &last = x[N - 1];
	uint64_t ab_last = full ? h.ctl(0, RTL_OP_ABORT, 0, last.cb) : 0;
	uint64_t ab_other = full ? h.ctl(0, RTL_OP_ABORT, 1, x[N - 2].cb) : 0;
	uint64_t ab_first = h.ctl(0, RTL_OP_ABORT, 0, x[0].cb);
	uint64_t ab_none = h.ctl(0, RTL_OP_ABORT, 0, 0xDEADBEEF0000ull);
	if (full) {
		Obs o = h.ans(ab_last, 0, "ABORT of the last unannounced IO");
		t.ck((o.cdw0 & 1) == 0, "ABORT of X8: cdw0 0x%x, bit 0 must be 0 (one IO cancelled)", o.cdw0);
		o = h.ans(ab_other, 0, "ABORT of an IO on the other drive");
		t.ck((o.cdw0 & 1) == 1, "ABORT of X7 on drive 1: cdw0 0x%x, bit 0 must be 1 (nothing cancelled)", o.cdw0);
	}
	Obs o1 = h.ans(ab_first, 0, "ABORT of an announced IO"), o2 = h.ans(ab_none, 0, "ABORT of no IO");
	t.ck((o1.cdw0 & 1) == 1, "ABORT of X1: cdw0 0x%x, bit 0 must be 1", o1.cdw0);
	t.ck((o2.cdw0 & 1) == 1, "ABORT of no IO: cdw0 0x%x, bit 0 must be 1", o2.cdw0);
	if (full) {
		h.wait([&] { return t.obs[last.cb].done; }, "the ABORTED exception of X8");
		const Obs &o = t.obs[last.cb];
		t.ck(o.kind == RTL_X_ABORTED && o.st == ST_ABORT_REQ && o.idx == (last.cb & 0xFF),
		     "X8: kind %d status 0x%x cb_idx %u, want ABORTED, status 0x%x, cb_idx %u", o.kind, o.st, o.idx, (unsigned)ST_ABORT_REQ, (unsigned)(last.cb & 0xFF));
	}
	e.ssd.cfg.db_bp_pct = 0;
	std::vector<H::Io> rest(x.begin(), x.end() - (full ? 1 : 0));
	h.wait_done(rest, "the IOs that were not cancelled");
	for (const H::Io &i : rest) {
		t.ok(i.cb);
	}
	// after: Y is at the drive
	H::Io y = h.mk(0, 0, true, 1);
	h.put(0, y.d);
	e.cores[0]->ring(e.now);
	uint64_t n0 = t.n_cmds;
	h.wait([&] { return t.n_cmds > n0; }, "the drive to read Y");
	uint64_t ab_y = h.ctl(0, RTL_OP_ABORT, 0, y.cb);
	Obs oy = h.ans(ab_y, 0, "ABORT of an IO at the drive");
	t.ck((oy.cdw0 & 1) == 1, "ABORT of Y at the drive: cdw0 0x%x, bit 0 must be 1", oy.cdw0);
	e.ssd.release(y.key);
	h.wait_done({y}, "Y");
	t.ok(y.cb);
	uint64_t ab_y2 = h.ctl(0, RTL_OP_ABORT, 0, y.cb);
	Obs oy2 = h.ans(ab_y2, 0, "ABORT of a finished IO");
	t.ck((oy2.cdw0 & 1) == 1, "ABORT of a finished IO: cdw0 0x%x, bit 0 must be 1", oy2.cdw0);
	t.cmds_done("f8_abort");
	t.min_events("S1", N);
	t.min_events("S3", t.n_want);
}

// ------------------------------------------------------------------------------------------------------- f9_reset
// FN-7 / F9 / D-039 / D-043 / B-126..B-130 / A-17 / A-21. One core (core 1 only probes the BUSY of the dead drive), drives 0, 1, 2;
// drive 3 is not attached at the start.
// P1 (drive 0) RETRY_ALL resend and A-17. IOs are announced to the drive, whose SSD model has not fetched them (manual). DRIVE_DOWN
//    (answer cdw0 = IOs parked = N, B-126), STATE := 0, the SSD deletes then creates the queues (gate FRESH, up 0: design 3), then
//    RETRY_ALL (reset form; answer cdw0 = N, B-129): every IO completes and its command is read once, after the reset. A-17
//    (design.md 138, 187, 211, B-072, B-084): a fetch of the deleted queue life (the SSD's stale_sq_read, a nonconforming SSD) is
//    timed to be in service at the responder when the requeue RESET lands: afterwards read_upto of that queue must be 0 (the
//    read's write is dropped) and no ru_v may be sent while the RESET overlaps; a surviving write makes announced - read_upto wrap
//    and the next fetch builds phantom commands (scoreboard and command expectations fail). Trigger: the RETRY_ALL descriptor line
//    request (mem latency 100, the RESET lands about 115 cycles later); the 64-entry stale fetch (about 130 cycles at 2 per entry)
//    is injected 50 / 77 / 104 cycles after it (seed 1-3: before the completion-side reset, and between it and the RESET). The
//    scenario asserts the overlap (rst2 offered while the responder serves a request). The seed only moves that injection offset
//    (the other stimulus and the cycle budget are the same for every seed).
// P2 (drive 1) GIVEUP_ALL after re-creation: IOs withheld at the drive, DRIVE_DOWN, re-create, DRIVE_GIVEUP_ALL with status Aborted
//    due to SQ Deletion + DNR: an ABORTED exception per IO with the descriptor's status (D-038, D-043), answer cdw0 = N, the drive
//    is up again and serves an IO.
// P4 (must build: it needs an unattached drive) A-21 (design.md 270, 743; B-041, B-126): drive A = 1 gets a DRIVE_DOWN whose walk
//    runs 2 cycles per slot (33,000 cycles); behind it in the control queue waits the DRIVE_DOWN of drive X = 3, taken at intake
//    while X was not attached; ATTACH of X is written meanwhile. X's DRIVE_DOWN is answered Invalid Namespace or Format and
//    changes nothing (down_x 0, downs_x unchanged), A's raises down_x and downs_x. Then X comes up, serves IOs, goes through
//    DRIVE_DOWN, queue delete and create, RETRY_ALL: every IO is resent and completes (a stuck downs_x would drop the requeue
//    entries and the IOs would hang). Evidence is printed with the cycles.
// P3 (drive 2) CSE and dead drive: RETRY_ALL of a drive not down gives Command Sequence Error (B-127); after DRIVE_DOWN, RETRY_ALL
//    without re-created queues again (D-039); DRIVE_GIVEUP_ALL (status Command Abort Requested + DNR) gives a plain final record
//    per IO (B-130), answer cdw0 = N, the IOs possibly at the drive stay quarantined (gauge N), the drive stays down (a new IO is
//    BUSY Namespace Not Ready) and the late completions free the slots (LATE N).
static void f9r_cfg(TbCfg &c)
{
	c.max_cycles = 2000000;  // hang bound per wait: a walk takes 33,000 cycles on the must build, a phase waits for about 4
	cfg_cores(c, 2, 3);  // core 1 only probes the BUSY of the dead drive and detaches
	c.tick_cyc = 100000000;  // no watchdog timeout in this scenario: IOs are withheld for tens of thousands of cycles
	c.mem.lat_lo = c.mem.lat_hi = 100;  // fixed: the A-17 trigger counts cycles from the descriptor line request
	c.ssd.lat_lo = c.ssd.lat_hi = 1000;
}
static void f9r_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	Core &k = *e.cores[0];
	const bool full = e.cfg.b.is_must_size();
	const uint32_t nd = e.cfg.ndrives, D0 = 0, D1 = nd > 1 ? 1 : 0, D2 = nd > 2 ? 2 : 0;
	const uint32_t NI = h.cap(16);
	uint64_t plain = 0;
	auto finish_ok = [&](const std::vector<H::Io> &v, const char *w) {
		h.wait_done(v, w);
		for (const H::Io &i : v) {
			t.ok(i.cb);
		}
		plain += v.size();
	};
	// ---- P1
	e.ssd.cfg.autorun = false;
	std::vector<H::Io> io = h.burst(0, D0, NI, false, 1);
	h.wait([&] { return e.ssd.tail(0) + e.ssd.tail(1) == NI; }, "P1: the drive's SQ doorbells");
	const int qa = e.ssd.tail(0) ? 0 : 1;  // a queue with announced IOs the drive has not fetched
	Obs o = h.ans(h.ctl(0, RTL_OP_DRIVE_DOWN, D0), 0, "P1 DRIVE_DOWN");
	t.ck(o.cdw0 == NI, "P1 DRIVE_DOWN: cdw0 %u IOs parked, want %u", o.cdw0, NI);
	h.qdel(D0);
	h.ssd_del(D0);
	h.qcre(D0);
	h.att_is(D0, RTL_GATE_FRESH, RTL_UP_NO, "P1 after the queues are created again");
	e.ssd.cfg.autorun = true;
	{
		const uint64_t line = (k.desc_base + ((k.pos / 2) % e.cfg.b.desc_lines) * 64) >> 6, dly = 50 + 27 * ((e.cfg.seed + 2) % 3);
		const uint64_t ck = h.ctl(0, RTL_OP_DRIVE_RETRY_ALL, D0);
		uint64_t T0 = 0, inj = 0, take = 0, rst2c = 0, endc = 0, upto_end = ~0ull;
		bool ov = false, ru_bad = false, qrs = false, legit_qv = false;
		h.wait(
			[&] {
				if (!T0 && e.p.mr_valid && e.p.mr_ready && e.p.mr_line == line) {
					T0 = e.now;
				}
				if (T0 && !inj && e.now >= T0 + dly) {
					e.ssd.stale_sq_read(qa, 0, std::min<uint32_t>(64, e.cfg.b.pos));
					inj = e.now;
				}
				Probe p = e.probe();
				if (!inj) {
					legit_qv |= p.rs_qv;  // a conforming SSD's read of the new life: none can exist before the resend (see below)
				}
				take = take || !(inj && p.rs_qv) ? take : e.now;
				if (p.rs_rst2 && !rst2c) {
					rst2c = e.now;
					ov = p.rs_qv;
				}
				if (ov && !endc) {
					ru_bad |= p.rs_ruv;
					qrs |= p.rs_qrs;
					if (!p.rs_qv) {
						endc = e.now;
						upto_end = p.upto[qa];
					}
				}
				return t.obs[ck].done;
			},
			"P1 RETRY_ALL");
		o = t.obs[ck];
		t.ck(o.st == 0 && o.cdw0 == NI, "P1 RETRY_ALL: status 0x%x cdw0 %u, want 0 and %u resent", o.st, o.cdw0, NI);
		printf("f9_reset A-17: queue %d, RETRY_ALL line requested @%llu, stale fetch injected @%llu (+%llu), served from @%llu, RESET offered @%llu (read in service %d), "
		       "read ended @%llu, guard flop %d, ru_v during overlap %d, read_upto after %llu\n",
		       qa, (unsigned long long)T0, (unsigned long long)inj, (unsigned long long)dly, (unsigned long long)take, (unsigned long long)rst2c, ov,
		       (unsigned long long)endc, qrs, ru_bad, (unsigned long long)upto_end);
		// Why the overlap is forced with a stale fetch (robustness case, a nonconforming SSD; design.md 738): a conforming SSD has no read
		// to serve when the requeue RESET lands. RETRY_ALL needs re-created queues (B-127, D-039), whose rings start empty, and the
		// gate (FRESH, up 0) refuses new IOs until the RESET, so nothing is announced; the resends are announced only after the
		// RESET, and a delete of the old life completes only after its reads (NVMe base: Delete SQ). So no responder service before the
		// injection: asserted below (legit_qv).
		t.ck(!legit_qv, "A-17: the responder served an SQ read before the stale fetch, a conforming read now overlaps the RESET: add a conforming variant");
		// The overlap is required on the must build. The 16-entry-deep small queues leave no window the trigger can aim at, so on the small
		// build the A-17 case is not reachable and is carried to the Task 19 cover points (the two checks below then are not made).
		if (full) {
			t.ck(ov, "A-17: the requeue RESET did not land while the responder served the stale fetch (RESET @%llu, fetch from @%llu): the scenario missed its window",
			     (unsigned long long)rst2c, (unsigned long long)take);
			t.ck(qrs && !ru_bad, "A-17: guard flop %d, read_upto write during the overlap %d", qrs, ru_bad);
		}
		t.ck(!ov || upto_end == 0, "A-17: read_upto of queue %d is %llu after the RESET, want 0", qa, (unsigned long long)upto_end);
	}
	finish_ok(io, "P1: the IOs resent after the reset");
	// ---- P2
	{
		const uint32_t N = h.cap(24);
		uint64_t n0 = t.n_cmds;
		std::vector<H::Io> v = h.burst(0, D1, N, true, 1);
		h.wait([&] { return t.n_cmds >= n0 + N; }, "P2: the drive to read the IOs");
		o = h.ans(h.ctl(0, RTL_OP_DRIVE_DOWN, D1), 0, "P2 DRIVE_DOWN");
		t.ck(o.cdw0 == N, "P2 DRIVE_DOWN: cdw0 %u, want %u", o.cdw0, N);
		h.qdel(D1);
		h.ssd_del(D1);
		h.qcre(D1);
		h.att_is(D1, RTL_GATE_FRESH, RTL_UP_NO, "P2 after the queues are created again");
		o = h.ans(h.ctl(0, RTL_OP_DRIVE_GIVEUP_ALL, D1, 0, ST_SQ_DEL), 0, "P2 GIVEUP_ALL");
		t.ck(o.cdw0 == N, "P2 GIVEUP_ALL: cdw0 %u, want %u IOs ended", o.cdw0, N);
		h.wait_done(v, "P2: the ABORTED exceptions");
		for (const H::Io &i : v) {
			const Obs &x = t.obs[i.cb];
			t.ck(x.kind == RTL_X_ABORTED && x.st == ST_SQ_DEL, "P2 IO 0x%llx: kind %d status 0x%x, want ABORTED with status 0x%x", (unsigned long long)i.cb,
			     x.kind, x.st, (unsigned)ST_SQ_DEL);
		}
		h.att_is(D1, RTL_GATE_RUN, RTL_UP_ON, "P2 after the reset form");
		finish_ok(h.burst(0, D1, 1, false, 1), "P2: an IO after the reset");
	}
	// ---- P4 (A-21)
	if (full && nd < e.cfg.b.ndrive()) {
		const uint32_t A = D1, X = nd;
		DriveCfg &dc = e.dr[X];
		dc.nsid = X + 1;
		dc.lba_shift = 9;
		dc.max_blocks = e.cfg.max_blocks;
		dc.queues = h.qpd();
		const uint32_t base = RTL_REG_DRV_BASE + X * RTL_REG_DRV_STRIDE;
		e.bus.write(base + RTL_REG_DRV_NSID, dc.nsid);
		e.bus.write(base + RTL_REG_DRV_MAX_BLOCKS, dc.max_blocks);
		e.bus.write(base + RTL_REG_DRV_CFG, (uint64_t)dc.queues << RTL_DCFG_QUEUES_LSB | dc.lba_shift << RTL_DCFG_LBA_SHIFT_LSB);
		for (uint32_t y = 0; y < h.qpd(); y++) {
			e.bus.write(h.qreg(X * h.qpd() + y) + RTL_REG_Q_SQ_DB_ADDR, ssd_sq_db(e.cfg.b, X * h.qpd() + y));
			e.bus.write(h.qreg(X * h.qpd() + y) + RTL_REG_Q_CQ_DB_ADDR, ssd_cq_db(e.cfg.b, X * h.qpd() + y));
		}
		const uint32_t dsA0 = e.probe().downs_x(A);  // A already went through P2's DRIVE_DOWN
		const uint64_t c1 = h.ctl(0, RTL_OP_DRIVE_DOWN, A), c2 = h.ctl(0, RTL_OP_DRIVE_DOWN, X);  // X is not attached when intake takes it
		settle(e, 3000);  // both descriptors taken at intake (a fetch is about 150 cycles), the walk of A's DRIVE_DOWN running
		Probe p0 = e.probe();
		const uint64_t attach_cyc = e.now;
		t.ck(p0.ct_xs != RTL_XS_IDLE && !t.obs[c1].done, "A-21: ctl idle (state %u) or the first DRIVE_DOWN answered at cycle %llu: no entry waited", p0.ct_xs,
		     (unsigned long long)e.now);
		e.bus.write(base + RTL_REG_DRV_ATTACH, 1ull << RTL_DATT_ATTACHED_LSB);
		dc.attached = true;
		Obs o1 = h.ans(c1, 0, "P4 DRIVE_DOWN of drive A"), o2 = h.ans(c2, NVME_ST_INVALID_NS_FORMAT, "P4 DRIVE_DOWN of drive X");
		Probe p1 = e.probe();
		printf("f9_reset A-21: DRIVE_DOWN(A=%u) and (X=%u, unattached) rung @%llu, ctl state %u at ATTACH @%llu, answers read @%llu and @%llu, "
		       "down_x A %llu X %llu, downs_x A %u X %u\n",
		       A, X, (unsigned long long)(attach_cyc - 3000), p0.ct_xs, (unsigned long long)attach_cyc, (unsigned long long)o1.cyc, (unsigned long long)o2.cyc,
		       (unsigned long long)(p1.ct_dx >> A & 1), (unsigned long long)(p1.ct_dx >> X & 1), p1.downs_x(A), p1.downs_x(X));
		t.ck(o1.cdw0 == 0 && o2.cdw0 == 0, "A-21: answers cdw0 %u and %u, want 0 (no IO of either drive)", o1.cdw0, o2.cdw0);
		t.ck(attach_cyc + 1000 < o1.cyc, "A-21: ATTACH @%llu came after the first answer @%llu, the second DRIVE_DOWN did not wait", (unsigned long long)attach_cyc,
		     (unsigned long long)o1.cyc);
		t.ck((p1.ct_dx >> X & 1) == 0 && p1.downs_x(X) == 0, "A-21: drive X down_x %llu downs_x %u after an Invalid NS DRIVE_DOWN, want 0 and 0",
		     (unsigned long long)(p1.ct_dx >> X & 1), p1.downs_x(X));
		t.ck((p1.ct_dx >> A & 1) == 1 && p1.downs_x(A) == ((dsA0 + 1) & 0xFF), "A-21: drive A down_x %llu downs_x %u, want 1 and %u", (unsigned long long)(p1.ct_dx >> A & 1),
		     p1.downs_x(A), (dsA0 + 1) & 0xFF);
		h.qcre(X);  // X comes up: STATE of every queue
		h.att_is(X, RTL_GATE_RUN, RTL_UP_ON, "P4 drive X after its queues are created");
		finish_ok(h.burst(0, X, 1, false, 1), "P4: an IO on drive X");
		const uint32_t NX = h.cap(10);
		uint64_t n0 = t.n_cmds;
		std::vector<H::Io> v = h.burst(0, X, NX, true, 2);  // read twice: before and after the reset
		h.wait([&] { return t.n_cmds >= n0 + NX; }, "P4: the drive to read the IOs of X");
		o = h.ans(h.ctl(0, RTL_OP_DRIVE_DOWN, X), 0, "P4 DRIVE_DOWN of the attached X");
		Probe p2 = e.probe();
		t.ck(o.cdw0 == NX && (p2.ct_dx >> X & 1) == 1 && p2.downs_x(X) == 1, "A-21: DRIVE_DOWN of X: cdw0 %u (want %u), down_x %llu downs_x %u (want 1, 1)", o.cdw0, NX,
		     (unsigned long long)(p2.ct_dx >> X & 1), p2.downs_x(X));
		h.qdel(X);
		h.ssd_del(X);
		h.qcre(X);
		for (const H::Io &i : v) {
			e.ssd.release(i.key);  // the resent commands complete
		}
		o = h.ans(h.ctl(0, RTL_OP_DRIVE_RETRY_ALL, X), 0, "P4 RETRY_ALL of X");
		t.ck(o.cdw0 == NX, "P4 RETRY_ALL of X: cdw0 %u, want %u resent", o.cdw0, NX);
		finish_ok(v, "P4: the IOs of X resent after the reset (a stuck downs_x drops the requeue entries)");
		Probe p3 = e.probe();
		t.ck((p3.ct_dx >> X & 1) == 0, "P4: down_x of X still set after the reset form");
	}
	// ---- P3
	const uint32_t N3 = h.cap(12);
	{
		uint64_t n0 = t.n_cmds;
		std::vector<H::Io> v = h.burst(0, D2, N3, true, 1);
		h.wait([&] { return t.n_cmds >= n0 + N3; }, "P3: the drive to read the IOs");
		h.ans(h.ctl(0, RTL_OP_DRIVE_RETRY_ALL, D2), ST_SEQ_ERR, "P3 RETRY_ALL of a drive that is not down");
		for (const H::Io &i : v) {
			t.ck(!t.obs[i.cb].done, "P3: an IO ended after a refused RETRY_ALL");
		}
		o = h.ans(h.ctl(0, RTL_OP_DRIVE_DOWN, D2), 0, "P3 DRIVE_DOWN");
		t.ck(o.cdw0 == N3, "P3 DRIVE_DOWN: cdw0 %u, want %u", o.cdw0, N3);
		h.ans(h.ctl(0, RTL_OP_DRIVE_RETRY_ALL, D2), ST_SEQ_ERR, "P3 RETRY_ALL without re-created queues");
		o = h.ans(h.ctl(0, RTL_OP_DRIVE_GIVEUP_ALL, D2, 0, ST_ABORT_REQ), 0, "P3 dead GIVEUP_ALL");
		t.ck(o.cdw0 == N3, "P3 dead GIVEUP_ALL: cdw0 %u, want %u", o.cdw0, N3);
		h.wait_done(v, "P3: the final records of the dead drive's IOs");
		for (const H::Io &i : v) {
			const Obs &x = t.obs[i.cb];
			t.ck(x.kind == 0 && x.st == ST_ABORT_REQ, "P3 IO 0x%llx: kind %d status 0x%x, want a plain record with status 0x%x", (unsigned long long)i.cb, x.kind,
			     x.st, (unsigned)ST_ABORT_REQ);
		}
		plain += v.size();
		uint64_t qg = h.cnt(RTL_CNT_QUARANTINED);
		t.ck(qg == N3, "P3: quarantined gauge %llu, want %u (every IO may be at the dead drive)", (unsigned long long)qg, N3);
		h.busy_probe(1, D2, 3, "P3: an IO on the dead drive");  // the drive stays down: BUSY Namespace Not Ready
		for (const H::Io &i : v) {
			e.ssd.release(i.key);  // the drive answers late: each completion frees its quarantined slot
		}
		h.gauge_zero("P3 late completions");
	}
	t.cmds_done("f9_reset");
	sc.exact[RTL_CNT_LATE] = N3;
	t.ck(h.cnt(RTL_CNT_BUSY) >= 3, "BUSY counter below the 3 answers seen");
	t.min_events("S1", plain);
	t.min_events("S3", t.n_want);
}

// ---------------------------------------------------------------------------------------------------- f9_queue_delete
// D-043 RTL requirement, design.md 3: the driver writes STATE := 0 of a queue before the SSD deletes it. From that write on the
// drive is down (gate DOWN, up 0, every STATE bit of the drive cleared): intake answers BUSY Namespace Not Ready (status 260,
// DNR 0) and announces nothing to that drive (a doorbell to a deleted queue is a scoreboard failure S6); the other drive is
// unaffected. Creating the queues again does not bring the drive up (gate FRESH, up 0, still BUSY): only DRIVE_DOWN and a reset
// form do, after which (gate RUN, up 1) IOs run again. Registers read back as design.md 2 says ({gate, up, attached}).
static void f9q_cfg(TbCfg &c)
{
	c.max_cycles = 1000000;  // hang bound per wait, about 20 times a pass
	cfg_cores(c, 1, 2);
	c.tick_cyc = 100000000;  // no watchdog in this scenario
	c.ssd.lat_lo = 1000;
	c.ssd.lat_hi = 3000;
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
}
static void f9q_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	Core &k = *e.cores[0];
	const uint32_t nd = e.cfg.ndrives, D0 = 0, D1 = 1;
	const uint32_t NB = h.cap(6);
	std::vector<H::Io> good, held;
	auto round = [&](uint32_t n) {  // n IOs on each running drive, run to their end
		std::vector<std::deque<Desc>> q(1);
		for (uint32_t i = 0; i < n; i++) {
			for (uint32_t d = 0; d < nd; d++) {
				if (d == D1 || !h.down) {
					good.push_back(h.mk(0, d, false, 1));
					q[0].push_back(good.back().d);
				}
			}
		}
		t.run(q, 8);
	};
	auto busies = [&](uint32_t n, const char *w) {  // every held IO answered BUSY n more times (the core resends them, D-042)
		std::vector<int> b0;
		for (const H::Io &x : held) {
			b0.push_back(t.obs[x.cb].busy);
		}
		h.wait([&] {
			for (size_t i = 0; i < held.size(); i++) {
				if (t.obs[held[i].cb].busy < b0[i] + (int)n) {
					return false;
				}
			}
			return true;
		}, w);
		for (const H::Io &x : held) {
			const Obs &o = t.obs[x.cb];
			t.ck(!o.done && o.bst == NVME_ST_NS_NOT_READY && o.idx == (x.cb & 0xFF) && o.xdrive == D0, "%s: IO 0x%llx BUSY status 0x%x (want 0x%x), cb_idx %u drive %u, done %d", w,
			     (unsigned long long)x.cb, o.bst, (unsigned)NVME_ST_NS_NOT_READY, o.idx, o.xdrive, o.done);
		}
	};
	round(NB);  // both drives running
	h.qdel(D0);  // STATE := 0
	h.att_is(D0, RTL_GATE_DOWN, RTL_UP_NO, "after STATE := 0");
	h.ssd_del(D0);  // the SSD deletes the queues after the write
	h.down = true;
	for (uint32_t i = 0; i < NB; i++) {  // IOs for the down drive: BUSY, nothing announced to it (a doorbell to a deleted queue is S6)
		held.push_back(h.mk(0, D0, false, 1));
		h.put(0, held.back().d);
	}
	k.ring(e.now);
	round(NB);  // the other drive is unaffected meanwhile
	busies(3, "drive down by STATE := 0");
	h.qcre(D0);
	h.att_is(D0, RTL_GATE_FRESH, RTL_UP_NO, "after the queues are created again");
	busies(3, "queues created again, drive not up");  // created is not up
	Obs o = h.ans(h.ctl(0, RTL_OP_DRIVE_DOWN, D0), 0, "DRIVE_DOWN");
	t.ck(o.cdw0 == 0, "DRIVE_DOWN: cdw0 %u, want 0 (no IO of the drive in the IAU)", o.cdw0);
	o = h.ans(h.ctl(0, RTL_OP_DRIVE_RETRY_ALL, D0), 0, "RETRY_ALL");
	t.ck(o.cdw0 == 0, "RETRY_ALL: cdw0 %u, want 0", o.cdw0);
	h.att_is(D0, RTL_GATE_RUN, RTL_UP_ON, "after the reset form");
	h.wait_done(held, "the held IOs after the reset form");  // resent after their BUSY, now accepted
	h.down = false;
	round(NB);
	for (const H::Io &x : good) {
		t.ok(x.cb);
	}
	for (const H::Io &x : held) {
		t.ok(x.cb);
	}
	// busies(3, ...) ran twice above and waits for 3 more answers per held IO each time, so every held IO saw at least 6
	uint64_t nb = 0;  // BUSY answers the cores saw (some IOs may have been answered more often after the last count)
	for (const H::Io &x : held) {
		nb += t.obs[x.cb].busy;
	}
	t.ck(h.cnt(RTL_CNT_BUSY) >= nb && nb >= 6 * held.size(), "BUSY counter %llu below the %llu answers seen", (unsigned long long)h.cnt(RTL_CNT_BUSY),
	     (unsigned long long)nb);
	t.cmds_done("f9_queue_delete");
	t.min_events("S1", good.size() + held.size());
	t.min_events("S3", t.n_want);
}

// ----------------------------------------------------------------------------------------------------------- shutdown
// R8 / D-022 / B-044 / B-132: SHUTDOWN (descriptor status Command Abort Requested + DNR) ends every IO in flight: one ABORTED
// exception per IO carrying that status, then the answer to the sender (status 0, cdw0 = IOs ended). The slots that may be at a
// drive are quarantined (gauge N; the drive's late completions free them: LATE N). While shut, an IO descriptor is answered BUSY
// Namespace Not Ready (it never ends: its core detaches after 3 answers) and RETRY_ALL gives Command Sequence Error (B-132). The drive's latency (200,000 cycles) keeps all IOs in
// flight while the walk (33,000 cycles) runs.
static void sd_cfg(TbCfg &c)
{
	const bool full = c.b.is_must_size();
	cfg_cores(c, 2, 2);  // core 1 only probes the BUSY while shut and detaches
	c.max_cycles = 3000000;  // hang bound per wait: the drive's late completions come 200 K cycles after the reads
	c.ssd.lat_lo = c.ssd.lat_hi = full ? 200000 : 30000;
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
}
static void sd_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	Core &k = *e.cores[0];
	const uint32_t nd = e.cfg.ndrives, N = h.cap(20);
	std::vector<H::Io> v;
	for (uint32_t i = 0; i < N; i++) {
		v.push_back(h.mk(0, i % nd));
		h.put(0, v.back().d);
	}
	k.ring(e.now);
	h.wait([&] { return t.n_cmds >= N; }, "the drives to read every IO");
	Obs o = h.ans(h.ctl(0, RTL_OP_SHUTDOWN, 0, 0, ST_ABORT_REQ), 0, "SHUTDOWN");
	t.ck(o.cdw0 == N, "SHUTDOWN: cdw0 %u, want %u IOs ended", o.cdw0, N);
	h.wait_done(v, "an ABORTED record per IO");
	for (const H::Io &i : v) {
		const Obs &x = t.obs[i.cb];
		t.ck(x.kind == RTL_X_ABORTED && x.st == ST_ABORT_REQ, "IO 0x%llx: kind %d status 0x%x, want ABORTED with status 0x%x", (unsigned long long)i.cb, x.kind, x.st,
		     (unsigned)ST_ABORT_REQ);
	}
	uint64_t qg = h.cnt(RTL_CNT_QUARANTINED);
	t.ck(qg == N, "quarantined gauge %llu, want %u", (unsigned long long)qg, N);
	h.busy_probe(1, 0, 3, "an IO while shut");
	h.ans(h.ctl(0, RTL_OP_DRIVE_RETRY_ALL, 0), ST_SEQ_ERR, "RETRY_ALL while shut");
	h.gauge_zero("late completions");  // the drives complete the withheld commands: each frees its slot
	t.cmds_done("shutdown");
	sc.exact[RTL_CNT_LATE] = N;
	t.ck(h.cnt(RTL_CNT_BUSY) >= 3, "BUSY counter below the 3 answers seen");
	t.min_events("S1", 1);
	t.min_events("S2", N);
	t.min_events("S3", t.n_want);
}

static const Scen TABLE[] = {
	{"f6_error", true, f6_cfg, f6_run, nullptr},
	{"f7_timeout", true, f7_cfg, f7_run, nullptr},
	{"f8_abort", true, f8_cfg, f8_run, nullptr},
	{"f9_reset", true, f9r_cfg, f9r_run, nullptr},
	{"f9_queue_delete", false, f9q_cfg, f9q_run, nullptr},
	{"shutdown", false, sd_cfg, sd_run, nullptr},
};
static const ScenReg reg(TABLE);

}  // namespace
}  // namespace iau2
