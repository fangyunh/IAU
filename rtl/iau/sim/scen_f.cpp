// scen_f.cpp: directed scenarios of the coverage closure, part 2 (plan Task 20 part b): drv_all, q_full, cores_cycle, nsat,
// abort_wait, pt_carry, dead_notice, det_wait, db_all. V5.5: every expected value is written from the spec and the decisions cited above each scenario (iau2_abi.h rule
// text, design.md B-lines), never copied from a run. The scoreboard checks every IO on top. Hang bounds: each config() sets
// c.max_cycles.
#include "scen_tk.h"

namespace iau2 {
namespace {

// ----------------------------------------------------------------------------------------------------------- drv_all
// D-039 / D-043 / B-040 / B-128 / B-129 / section 3 on every drive in turn (the per-drive and per-queue state of qtable, ctl's
// down_x): QPD x POS + 64 IOs complete first (each queue's appended count passes POS, so the completion-side reset that precedes
// the RESET sees appended - sq_head >= POS), an ABORT that matches nothing (answer bit 0 = 1), then NI IOs announced and not
// fetched (the SSD holds its reads), DRIVE_DOWN parks them (cdw0 NI), the driver writes STATE 0, the SSD deletes and creates the
// queues, STATE 1 (gate FRESH, up 0), the SSD reads again and DRIVE_RETRY_ALL (reset form) resends them (cdw0 NI): each
// completes with status 0 and its command is read once; the drive is RUN and up again.
static void da_cfg(TbCfg &c)
{
	c.max_cycles = 2000000;  // hang bound per wait: a walk takes about 33,000 cycles on the must build
	cfg_cores(c, 1, c.b.ndrive());
	c.tick_cyc = 100000000;  // no watchdog timeout: IOs are parked for two walks
	c.mem.lat_lo = c.mem.lat_hi = 100;
	c.ssd.lat_lo = c.ssd.lat_hi = 1000;
}
static void da_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const uint32_t nd = e.cfg.ndrives, NI = 2, Q = h.qpd();
	uint64_t n = 0;
	for (uint32_t d = 0; d < nd && !Verilated::gotFinish(); d++) {
		std::vector<H::Io> pre = h.burst(0, d, Q * e.cfg.b.pos + 64);
		h.wait_ok(pre, "the IOs before the drive sequence");
		n += pre.size();
		Obs ab = h.ans(h.ctl(0, RTL_OP_ABORT, d, 0x5EED), 0, "an ABORT that matches nothing");
		t.ck((ab.cdw0 & 1) == 1, "drive %u ABORT of no IO: answer bit 0 clear", d);
		e.ssd.cfg.autorun = false;
		const std::vector<uint32_t> tl0 = h.tails(d);
		std::vector<H::Io> v = h.burst(0, d, NI, false, 1);
		h.wait([&] { return h.appended_since(d, tl0) == NI; }, "the drive's SQ doorbells");
		Obs o = h.down_recreate(0, d, "DRIVE_DOWN");
		t.ck(o.cdw0 == NI, "drive %u DRIVE_DOWN: cdw0 %u IOs parked, want %u", d, o.cdw0, NI);
		h.att_is(d, RTL_GATE_FRESH, RTL_UP_NO, "after the queues are created again");
		e.ssd.cfg.autorun = true;
		o = h.ans(h.ctl(0, RTL_OP_DRIVE_RETRY_ALL, d), 0, "DRIVE_RETRY_ALL");
		t.ck(o.cdw0 == NI, "drive %u DRIVE_RETRY_ALL: cdw0 %u IOs resent, want %u", d, o.cdw0, NI);
		h.wait_ok(v, "the resent IOs");
		h.att_is(d, RTL_GATE_RUN, RTL_UP_ON, "after the RETRY_ALL");
		n += v.size();
	}
	t.cmds_done("drv_all");
	t.min_events("S1", n);
	t.min_events("S3", n);
}

// ------------------------------------------------------------------------------------------------------------ q_full
// B-068 / D-042: with the drives slow, both queues of every drive fill (QPD x (POS - 1) commands in flight), and an IO the drive
// has no room for is answered BUSY status 0 (the core resends it after its back-off) until completions make room. Drives go in
// groups of G, the largest power of two (so the groups split the drives evenly) with G x per below SLOTS: the IOs in flight stay
// below SLOTS. The first IO of each group completes once with a retryable error, and its
// RETRY meets the full queues too (BUSY status 0 again, resent). Asserted: every IO ends with status 0, every drive answered at
// least one BUSY status 0, the error IO got one ERROR notice.
static void qf_cfg(TbCfg &c)
{
	const bool full = c.b.is_must_size();
	cfg_cores(c, 16, c.b.ndrive());
	c.max_cycles = 3000000;  // hang bound per wait: a group waits for about one drive latency
	c.tick_cyc = 100000000;  // no watchdog timeout
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
	c.ssd.lat_lo = c.ssd.lat_hi = full ? 150000 : 20000;
}
static void qf_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const Build &b = e.cfg.b;
	const uint32_t nd = e.cfg.ndrives, nc = (uint32_t)e.cores.size();
	const uint32_t per = h.qpd() * b.pos + 16;  // more than both queues hold
	uint32_t G = 1;
	while (2 * G * per < b.slots && 2 * G <= nd) {
		G *= 2;
	}
	uint64_t n = 0;
	for (uint32_t g0 = 0; g0 < nd && !Verilated::gotFinish(); g0 += G) {
		std::vector<H::Io> v;
		H::Io E = h.err_io(0, g0, 2);
		v.push_back(E);
		for (uint32_t i = 0; i < per; i++) {
			for (uint32_t d = g0; d < std::min(nd, g0 + G); d++) {
				const int c = (int)((i * G + d) % nc);
				v.push_back(h.mk(c, d));
				h.put(c, v.back().d);
			}
		}
		for (auto &k : e.cores) {
			k->ring(e.now);
		}
		h.wait_ok(v, "every IO of the group");
		for (uint32_t d = g0; d < std::min(nd, g0 + G); d++) {
			bool busy0 = false;
			for (const H::Io &x : v) {
				busy0 |= x.drive == d && t.obs[x.cb].busy > 0 && t.obs[x.cb].bst == 0;
			}
			t.ck(busy0, "drive %u: no IO was answered BUSY status 0 (both queues full)", d);
		}
		t.ck(t.obs[E.cb].nots.size() == 1, "group %u: the error IO saw %zu notices, want 1", g0, t.obs[E.cb].nots.size());
		n += v.size();
	}
	t.cmds_done("q_full");
	t.min_events("S1", n);
	t.min_events("S3", n);
}

// ------------------------------------------------------------------------------------------------------- cores_cycle
// B-005 / B-018 / B-111 on every core: the last core's record ring wraps twice (LAP flips to 1 and back to 0, the core reads every
// line in order); then every core is dropped twice, by REGISTERED := 0 while ACTIVE and by mrr_err on its next descriptor line (A-08:
// that line's IO is lost with the core), each a drop (the injected DETACH, cores_dropped + 1); REGISTERED reads 0 once the detach
// is done, the core registers again and serves IOs.
static void cc_cfg(TbCfg &c)
{
	cfg_cores(c, 16, 2);
	c.max_cycles = 4000000;  // hang bound per wait
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 100;
	c.ssd.lat_lo = 300;
	c.ssd.lat_hi = 600;
}
static void cc_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const Build &b = e.cfg.b;
	const int last = (int)e.cores.size() - 1;
	Core &kl = *e.cores[last];
	uint64_t n = 0;
	while (kl.rhead <= 2ull * b.rec_lines && !Verilated::gotFinish()) {
		std::vector<H::Io> v = h.burst(last, 0, h.cap(256));
		h.wait_ok(v, "the last core's IOs");
		n += v.size();
	}
	t.ck(kl.rhead > 2ull * b.rec_lines, "core %d read %llu record lines, want more than %u", last, (unsigned long long)kl.rhead, 2 * b.rec_lines);
	for (int c = 0; c <= last && !Verilated::gotFinish(); c++) {
		Core &k = *e.cores[c];
		for (int form = 0; form < 2; form++) {
			if (form == 0) {
				e.bus.write(k.blk + RTL_REG_REGISTERED, 0);
			} else {
				const uint64_t line = (k.desc_base >> 6) + (k.pos / 2) % b.desc_lines, n0 = e.mem.n_errs;
				uint64_t cb, s = t.seq + 1;
				e.mem.err_lines.insert(line);
				h.put(c, t.io(c, RTL_OP_READ, 0, (uint32_t)c % e.cfg.ndrives, 8, s << 12, t.dbuf(c, s), 0, cb));  // lost with the line
				k.ring(e.now);
				h.wait([&] { return e.mem.n_errs > n0; }, "the descriptor line read error");
				e.mem.err_lines.erase(line);
			}
			k.st = Core::DETACHING;
			h.wait([&] { return k.st == Core::DETACHED; }, "the dropped core's REGISTERED to read 0");
			k.start(e.now);
			h.wait([&] { return k.st == Core::ACTIVE; }, "the dropped core to register again");
			std::vector<H::Io> v = h.burst(c, (uint32_t)c % e.cfg.ndrives, 2);
			h.wait_ok(v, "IOs after the registration");
			n += v.size();
		}
	}
	t.cmds_done("cores_cycle");
	sc.exact[RTL_CNT_CORES_DROPPED] = 2 * ((uint64_t)last + 1);
	t.min_events("S1", n);
	t.min_events("S3", n);
}

// -------------------------------------------------------------------------------------------------------------- nsat
// iau2_abi.h (exception notices: error and timeout notices so far, saturating at 255; B-097 / D-038): one IO completes NE times with
// a retryable error (Namespace Not Ready, DNR clear) and the core retries each time (retry_count above NE); the k-th ERROR notice
// carries notices = min(k, 255); the next attempt succeeds. A second IO afterwards runs on a fresh slot count.
static void ns_cfg(TbCfg &c)
{
	cfg_cores(c, 1, 1);
	c.core.retry_count = 400;
	c.max_cycles = 2000000;  // hang bound per wait
	c.tick_cyc = 100000000;  // no watchdog timeout
	c.mem.lat_lo = c.mem.lat_hi = 50;
	c.ssd.lat_lo = c.ssd.lat_hi = 200;
}
static void ns_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const uint32_t NE = 300;
	H::Io x = h.err_io(0, 0, (int)NE + 1, NVME_ST_NS_NOT_READY, NE);
	e.cores[0]->ring(e.now);
	h.wait_ok({x}, "the IO after its errors");
	const Obs &o = t.obs[x.cb];
	bool seq = o.nots.size() == NE;
	for (size_t i = 0; i < o.nots.size(); i++) {
		seq &= o.nots[i].kind == RTL_X_ERROR && o.nots[i].notices == std::min<size_t>(i + 1, 255);
	}
	t.ck(seq, "%zu notices (want %u), notices fields not min(k, 255)", o.nots.size(), NE);
	std::vector<H::Io> v = h.burst(0, 0, 4);
	h.wait_done(v, "the IOs after");
	for (const H::Io &y : v) {
		t.ok(y.cb);
		t.ck(t.obs[y.cb].nots.empty(), "a later IO saw a notice");
	}
	t.cmds_done("nsat");
	t.min_events("S1", 5);
	t.min_events("S3", NE + 5);
}

// ------------------------------------------------------------------------------------------------------- abort_wait
// B-040 / B-125 / A-07 (ABORT of IOs never announced) with the SSD taking no doorbell (db_ready 0): two fillers take the 2 entries of
// the db crossing buffer (announced, read once the doorbells flow again). IO E, read before, completes with a retryable error; the
// core's RETRY resend is never announced, and ABORT(E) ends it: ABORTED (Command Abort Requested + DNR), then freed, as the RETRY's
// exec cleared NOTICE (B-123; ctl.v t_tk keeps only POOL); answer cdw0 bit 0 = 0. Then twice M never-announced IOs are aborted one by one, latest first (each is the tail end), M x 2 + 1
// CANCEL entries in all (more than QPD x POS: the CANCEL ring wraps): each ABORTED, each answer bit 0 = 0. Only E's first command
// and the fillers are ever read. The small build runs only the E part (its 4 slots hold E and the fillers).
static void aw_cfg(TbCfg &c)
{
	const bool full = c.b.is_must_size();
	cfg_cores(c, 1, 1);
	c.max_cycles = 3000000;  // hang bound per wait
	c.tick_cyc = 100000000;  // no watchdog timeout: IOs wait for the doorbells for long
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
	c.ssd.lat_lo = c.ssd.lat_hi = full ? 20000 : 5000;
}
static void aw_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	Core &k = *e.cores[0];
	const Build &b = e.cfg.b;
	const uint32_t M = h.qpd() * b.pos / 2 + 8;
	H::Io E = h.err_io(0, 0, 1);
	k.ring(e.now);
	h.wait([&] { return t.n_cmds >= 1; }, "the drive to read E");
	e.ssd.cfg.db_bp_pct = 100;
	std::vector<H::Io> fill = h.burst(0, 0, RTL_SKID_N);  // one per db crossing buffer entry
	h.wait([&] { return t.obs[E.cb].nots.size() == 1; }, "E's ERROR notice");
	settle(e, 5000);  // the core's RETRY is fetched and its resend appended
	Obs a = h.ans(h.ctl(0, RTL_OP_ABORT, 0, E.cb), 0, "ABORT of E");
	t.ck((a.cdw0 & 1) == 0, "ABORT of E: answer bit 0 set (none cancelled)");
	h.wait_done({E}, "E's ABORTED");
	t.ck(t.obs[E.cb].kind == RTL_X_ABORTED && t.obs[E.cb].st == ST_ABORT_REQ, "E: kind %d status 0x%x, want ABORTED 0x%x", t.obs[E.cb].kind,
	     t.obs[E.cb].st, (unsigned)ST_ABORT_REQ);
	uint64_t nab = 1;
	for (int r = 0; r < (b.is_must_size() ? 2 : 0) && !Verilated::gotFinish(); r++) {  // the small build has no slot left for them
		std::vector<uint64_t> cbs;
		for (uint32_t i = 0; i < M; i++) {
			uint64_t cb, s = t.seq + 1;
			h.put(0, t.io(0, RTL_OP_READ, 0, 0, 8, s << 12, t.dbuf(0, s), 0, cb));
			cbs.push_back(cb);
		}
		k.ring(e.now);
		settle(e, 4 * M + 2000);  // fetch and intake of M descriptors
		std::vector<uint64_t> cks;
		for (uint32_t i = M; i-- > 0;) {
			cks.push_back(h.ctl(0, RTL_OP_ABORT, 0, cbs[i]));
		}
		for (uint64_t ck : cks) {
			Obs o = h.ans(ck, 0, "an ABORT of a never-announced IO");
			t.ck((o.cdw0 & 1) == 0, "an ABORT answered bit 0 set (none cancelled)");
		}
		for (uint64_t cb : cbs) {
			h.wait([&] { return t.obs[cb].done; }, "an ABORTED record");
			t.ck(t.obs[cb].kind == RTL_X_ABORTED && t.obs[cb].st == ST_ABORT_REQ, "IO 0x%llx: kind %d status 0x%x, want ABORTED",
			     (unsigned long long)cb, t.obs[cb].kind, t.obs[cb].st);
		}
		nab += M;
	}
	e.ssd.cfg.db_bp_pct = 0;
	h.wait_ok(fill, "the fillers once the doorbells flow");
	printf("abort_wait: %llu IOs aborted, CANCEL entries %llu (ring %u)\n", (unsigned long long)nab, (unsigned long long)nab, h.qpd() * b.pos);
	t.cmds_done("abort_wait");
	t.min_events("S1", nab + 2);
	t.min_events("S2", nab);
}

// ------------------------------------------------------------------------------------------------------------ pt_carry
// FN-5 / D-036 (pass-through: the 64 bytes at buf, 8-byte aligned, may straddle two lines): a command at 2^35 - 32 straddles the
// line 2^29 - 1 and the line 2^29 (the second line's address carries out of the low 29 bits), another at 2^40 - 8; the drive
// reads each back with only the command id replaced.
static void pc_cfg(TbCfg &c)
{
	c.max_cycles = 500000;  // hang bound per wait
	cfg_cores(c, 1, 1);
}
static void pc_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	std::vector<uint64_t> cbs;
	for (uint64_t buf : {(1ull << 35) - 32, (1ull << 40) - 8}) {
		uint8_t c[64] = {};
		pb(c, FLD(NVC_OPC), 0xC1);
		pb(c, FLD(NVC_NSID), 1);
		pb(c, FLD(NVC_CDW10), buf >> 3);
		pb(c, FLD(NVC_CDW15), 0x5A5A5A5Aull);
		e.mem.wr(buf, c, 64);
		uint64_t cb;
		h.put(0, t.io(0, RTL_OP_PASSTHRU, 0, 0, 1, 0, buf, 0, cb, 0));
		cbs.push_back(cb);
		Exp x;
		memcpy(x.b, c, 64);
		x.drive = 0;
		t.expect_cmd(x);
	}
	e.cores[0]->ring(e.now);
	h.wait([&] { return t.obs[cbs[0]].done && t.obs[cbs[1]].done; }, "both pass-through commands");
	for (uint64_t cb : cbs) {
		t.ok(cb);
	}
	t.cmds_done("pt_carry");
	t.min_events("S1", 2);
	t.min_events("S3", 2);
}

// ------------------------------------------------------------------------------------------------------ dead_notice
// iau2_abi.h DRIVE_GIVEUP_ALL dead form ("a slot that may still be at the drive stays out of use (quarantined; one whose notice
// awaits the answer: the answer quarantines it)") / B-119 / B-130 / B-123 / B-129: drive 1 withholds IO E, the watchdog sends a
// TIMEOUT notice (E is still at the drive). Core 0 rings its RETRY 20,000 cycles later (t_db); as the notice is read core 1 sends
// DRIVE_DOWN and DRIVE_GIVEUP_ALL of drive 1 (queues not created again: the dead form). The RETRY meets the drive down (BUSY
// Namespace Not Ready, resent). The dead walk ends E with a final plain record (the GIVEUP_ALL's status; answer cdw0 1) and keeps
// its slot for the pending decision (CB, OUT kept); the next RETRY passes intake and quarantines it (gauge 1). The driver deletes
// and creates drive 1's queues (E's withheld command goes with them); DRIVE_RETRY_ALL (reset form) frees the quarantined slot
// silently (gauge 0, cdw0 0: a called-back slot is not counted) and the drive serves IOs again.
static void dn_cfg(TbCfg &c)
{
	cfg_cores(c, 2, 2);
	c.tick_cyc = c.b.is_must_size() ? tick_cyc_min(c.b) : 100000000;  // small: the plain IOs of must_only()
	c.max_cycles = 6 * c.tick_cyc + 2000000;  // hang bound per wait: the notice comes 2 to 3 ticks after the read
	c.mem.lat_lo = c.mem.lat_hi = 100;
	c.ssd.lat_lo = c.ssd.lat_hi = 2000;
}
static void dn_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	if (must_only(e, t, h, "dead_notice", "the timeout must outlive two walks")) {
		return;
	}
	const uint32_t D = 1;
	e.cores[0]->cfg.t_db = 20000;
	H::Io E = h.mk(0, D, true, 1);
	h.put(0, E.d);
	e.cores[0]->ring(e.now);
	h.wait([&] { return t.obs[E.cb].nots.size() == 1; }, "E's TIMEOUT notice");
	t.ck(t.obs[E.cb].nots[0].kind == RTL_X_TIMEOUT, "E's notice is kind %d, want TIMEOUT", t.obs[E.cb].nots[0].kind);
	const uint64_t cdn = h.ctl(1, RTL_OP_DRIVE_DOWN, D), cga = h.ctl(1, RTL_OP_DRIVE_GIVEUP_ALL, D, 0, ST_ABORT_REQ);
	h.ans(cdn, 0, "DRIVE_DOWN");
	Obs g = h.ans(cga, 0, "dead DRIVE_GIVEUP_ALL");
	t.ck(g.cdw0 == 1, "dead GIVEUP_ALL: cdw0 %u IOs given up, want 1", g.cdw0);
	h.wait_done({E}, "E's final record");
	t.ck(t.obs[E.cb].kind == 0 && t.obs[E.cb].st == ST_ABORT_REQ, "E: kind %d status 0x%x, want a plain final record 0x%x",
	     t.obs[E.cb].kind, t.obs[E.cb].st, (unsigned)ST_ABORT_REQ);
	h.wait([&] { return h.cnt(RTL_CNT_QUARANTINED) == 1; }, "E's RETRY to quarantine its slot");
	h.recreate(D);
	Obs r = h.ans(h.ctl(1, RTL_OP_DRIVE_RETRY_ALL, D), 0, "DRIVE_RETRY_ALL after the re-creation");
	t.ck(r.cdw0 == 0, "DRIVE_RETRY_ALL: cdw0 %u, want 0 (the quarantined slot is not counted)", r.cdw0);
	h.gauge_zero("the reset form frees the quarantined slot");
	e.cores[0]->cfg.t_db = 256;
	std::vector<H::Io> v = h.burst(0, D, 2);
	h.wait_ok(v, "IOs on the drive after the reset");
	t.ck(h.cnt(RTL_CNT_BUSY) >= 1, "the RETRY while drive %u was down saw no BUSY", D);
	t.cmds_done("dead_notice");
	sc.exact[RTL_CNT_TIMEOUTS] = 1;
	t.min_events("S1", 3);
	t.min_events("S3", 3);
}

// --------------------------------------------------------------------------------------------------------- det_wait
// B-131 / B-113 (DET_WRITES): core 1's IOs complete while the memory takes no write (mw_ready 0), so a record line of core 1 waits
// in the write registers; DETACH of core 1 then walks and waits in its last step until those writes leave (the record writes of a
// detached core still go out, at most DET_WRITES lines). Behind it in the control queue waits core 0's ABORT of its IO X, never
// announced (the SSD takes no doorbell; two fillers hold the db crossing buffer): it runs once the detach is done, X gets ABORTED
// (answer bit 0 = 0). With mw_ready back the detach finishes, REGISTERED reads 0, core 1 registers again; the fillers complete
// once the doorbells flow. Seeds 1-3 move the write release by one cycle each (the phase the queued ABORT starts in).
static void dw_cfg(TbCfg &c)
{
	cfg_cores(c, 2, 1);
	c.tick_cyc = 100000000;  // no watchdog timeout: IOs wait for the doorbells for long
	c.max_cycles = 2000000;  // hang bound per wait
	c.mem.lat_lo = c.mem.lat_hi = 100;
	c.ssd.lat_lo = c.ssd.lat_hi = 500;
}
static void dw_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	Core &k1 = *e.cores[1];
	std::vector<H::Io> v = h.burst(1, 0, 4);
	h.wait([&] { return t.n_cmds >= 4; }, "the drive to read core 1's IOs");
	e.mem.cfg.mw_bp_pct = 100;
	settle(e, 3000);  // the completions are taken, a record line of core 1 waits in the write registers
	e.ssd.cfg.db_bp_pct = 100;
	std::vector<H::Io> fill = h.burst(0, 0, RTL_SKID_N);  // announced: their doorbells fill the db crossing buffer
	uint64_t xcb, s = t.seq + 1;
	h.put(0, t.io(0, RTL_OP_READ, 0, 0, 8, s << 12, t.dbuf(0, s), 0, xcb));  // X: never announced, never read
	e.cores[0]->ring(e.now);
	settle(e, 3000);  // X is appended
	h.ctl(1, RTL_OP_DETACH, 0);
	settle(e, 1000);  // the DETACH is in the control queue before the ABORT
	const uint64_t ck = h.ctl(0, RTL_OP_ABORT, 0, xcb);
	uint64_t t0 = e.now;
	settle(e, 2 * e.cfg.b.slots + 5000 + e.cfg.seed);  // the walk (2 cycles per slot) ends, the exec waits for the writes
	t.ck(e.probe().ct_xs == RTL_XS_DET, "det_wait window missed: ctl state %u, want X_DET (the DETACH exec waits for the writes)", e.probe().ct_xs);
	t.ck(k1.st == Core::DETACHING && rdreg(e, k1.blk + RTL_REG_REGISTERED) == 1, "core 1 left DETACHING while its record writes could not leave");
	e.mem.cfg.mw_bp_pct = 0;
	h.wait([&] { return k1.st == Core::DETACHED; }, "core 1's detach to finish");
	printf("det_wait: DETACH @%llu, detached @%llu\n", (unsigned long long)t0, (unsigned long long)e.now);
	Obs a = h.ans(ck, 0, "the ABORT queued behind the DETACH");
	t.ck((a.cdw0 & 1) == 0, "the queued ABORT cancelled nothing");
	h.wait([&] { return t.obs[xcb].done; }, "X's ABORTED");
	t.ck(t.obs[xcb].kind == RTL_X_ABORTED && t.obs[xcb].st == ST_ABORT_REQ, "X: kind %d status 0x%x, want ABORTED", t.obs[xcb].kind, t.obs[xcb].st);
	e.ssd.cfg.db_bp_pct = 0;
	k1.start(e.now);
	h.wait([&] { return k1.st == Core::ACTIVE; }, "core 1 to register again");
	std::vector<H::Io> w = h.burst(1, 0, 2), w0 = h.burst(0, 0, 2);
	for (const std::vector<H::Io> *x : {&fill, &w, &w0}) {
		h.wait_ok(*x, "the IOs after");
	}
	t.cmds_done("det_wait");
	t.min_events("S1", 7);
	t.min_events("S3", 10);
}

// ------------------------------------------------------------------------------------------------------------ db_all
// B-074 / B-075 / D-038 (the doorbell unit's 2 x NQ requests all pending at once): with the drives slow, 2 IOs per drive are read
// (the pick puts one in each queue), then the SSD takes no doorbell; 2 fillers take the 2 crossing-buffer entries, 4 more IOs per
// drive are taken (every queue has an unannounced append) and the first IOs complete (every queue has an unreported completion).
// With the doorbells flowing again every IO completes with status 0 and each command is read once.
static void db_cfg(TbCfg &c)
{
	cfg_cores(c, 1, c.b.ndrive());
	c.max_cycles = 2000000;  // hang bound per wait
	c.tick_cyc = 100000000;  // no watchdog timeout
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 100;
	c.ssd.lat_lo = c.ssd.lat_hi = 40000;
}
static void db_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const uint32_t nd = e.cfg.ndrives, Q = h.qpd();
	std::vector<H::Io> first, more;
	for (uint32_t d = 0; d < nd; d++) {
		for (uint32_t y = 0; y < Q; y++) {
			first.push_back(h.mk(0, d));
			h.put(0, first.back().d);
		}
	}
	e.cores[0]->ring(e.now);
	h.wait([&] { return t.n_cmds >= first.size(); }, "the drives to read the first IOs");
	e.ssd.cfg.db_bp_pct = 100;
	std::vector<H::Io> fill = h.burst(0, 0, RTL_SKID_N);  // one per db crossing buffer entry
	for (uint32_t d = 0; d < nd; d++) {
		for (uint32_t i = 0; i < 2 * Q; i++) {
			more.push_back(h.mk(0, d));
			h.put(0, more.back().d);
		}
	}
	e.cores[0]->ring(e.now);
	h.wait_done(first, "the first IOs to complete while no doorbell is taken");
	settle(e, 2000);
	e.ssd.cfg.db_bp_pct = 0;
	for (const std::vector<H::Io> *x : {&first, &fill, &more}) {
		h.wait_ok(*x, "every IO");
	}
	t.cmds_done("db_all");
	t.min_events("S1", first.size() + fill.size() + more.size());
	t.min_events("S3", first.size() + fill.size() + more.size());
}

static const Scen TABLE[] = {
	{"db_all", false, db_cfg, db_run, nullptr},
	{"dead_notice", false, dn_cfg, dn_run, nullptr},
	{"det_wait", true, dw_cfg, dw_run, nullptr},
	{"pt_carry", false, pc_cfg, pc_run, nullptr},
	{"drv_all", false, da_cfg, da_run, nullptr},
	{"q_full", false, qf_cfg, qf_run, nullptr},
	{"cores_cycle", false, cc_cfg, cc_run, nullptr},
	{"nsat", false, ns_cfg, ns_run, nullptr},
	{"abort_wait", false, aw_cfg, aw_run, nullptr},
};
static const ScenReg reg(TABLE);

}  // namespace
}  // namespace iau2
