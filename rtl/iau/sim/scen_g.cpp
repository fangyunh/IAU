// scen_g.cpp: directed scenarios of the coverage closure, part 3 (plan Task 20 part b, spec-review fixes): abort_share, late_notice,
// rst_window, sd_reset. V5.5: every expected value is written from the spec and the decisions cited above each scenario (iau2_abi.h
// rule text, design.md B-lines and sections 3 and Reset), never copied from a run. The scoreboard checks every IO on top. Hang bounds:
// each config() sets c.max_cycles.
#include "scen_tk.h"

namespace iau2 {
namespace {

// a read of core c on drive d with the cb_arg cb (shared by several IOs) and its own cb_idx; never read by the drive here
static Desc shared_io(Tk &t, int c, uint32_t d, uint64_t cb)
{
	uint64_t own, s = t.seq + 1;
	Desc x = t.io(c, RTL_OP_READ, 0, d, 8, s << 12, t.dbuf(c, s), 0, own);
	pb(x.data(), FLD(DESC_CB_ARG), cb);
	return x;
}

// ------------------------------------------------------------------------------------------------------------ abort_share
// iau2_abi.h ABORT ("this core's IOs to that drive not yet announced to it get an ABORTED exception") / B-040 / B-125: several IOs
// of one core share a cb_arg. With the SSD taking no doorbell (db_ready 0) two fillers (one per core: the small build's core 0 has
// GUAR + the pool = 3 slots) take the 2 entries of the db crossing buffer;
// then NS IOs with the shared cb_arg (cb_idx their own) and, on must, one IO of its own between them are appended and never
// announced. One ABORT of the shared cb_arg ends all NS (one ABORTED exception each, Command Abort Requested + DNR, each cb_idx once;
// answer cdw0 bit 0 = 0); the IO of its own runs on (B-040: others keep their order). A second ABORT matches nothing (bit 0 = 1).
static void as_cfg(TbCfg &c)
{
	const bool full = c.b.is_must_size();
	cfg_cores(c, 2, 1);
	c.max_cycles = 2000000;  // hang bound per wait
	c.tick_cyc = 100000000;  // no watchdog timeout: IOs wait for the doorbells
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
	c.ssd.lat_lo = c.ssd.lat_hi = full ? 20000 : 5000;
}
static void as_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	Core &k = *e.cores[0];
	const bool full = e.cfg.b.is_must_size();
	const uint32_t NS = full ? 6 : 2;  // small: 4 slots, 2 of them the fillers'
	const uint64_t S = 1ull << 48 | 1ull << 47 | 0x5A;  // core 0's tag with the bench's shared-cb_arg bit (core.cpp gen())
	e.ssd.cfg.db_bp_pct = 100;
	std::vector<H::Io> fill = h.burst(0, 0, 1), f1 = h.burst(1, 0, 1);
	fill.insert(fill.end(), f1.begin(), f1.end());
	settle(e, 2000);  // their doorbells are in the crossing buffer
	std::vector<H::Io> own;
	for (uint32_t i = 0; i < NS; i++) {
		h.put(0, shared_io(t, 0, 0, S));
		if (full && i == NS / 2) {
			own.push_back(h.mk(0, 0));
			h.put(0, own.back().d);
		}
	}
	k.ring(e.now);
	settle(e, 4 * NS + 3000);  // fetch and intake of every descriptor
	uint32_t nab = 0, other = 0;
	std::set<uint32_t> idxs;
	auto tk = k.on_rec;
	k.on_rec = [&](const Rec &r, const Rec *x) {
		tk(r, x);
		if (gb(r.data(), FLD(REC_CB_ARG)) != S) {
			return;
		}
		bool ab = x && gb(x->data(), FLD(EXC_KIND)) == RTL_X_ABORTED && gb(r.data(), FLD(REC_STATUS)) == ST_ABORT_REQ;
		(ab ? nab : other)++;
		idxs.insert((uint32_t)gb(r.data(), FLD(REC_CB_IDX)));
	};
	Obs a = h.ans(h.ctl(0, RTL_OP_ABORT, 0, S), 0, "the ABORT of the shared cb_arg");
	t.ck((a.cdw0 & 1) == 0, "ABORT of %u IOs: answer bit 0 set (none cancelled)", NS);
	h.wait([&] { return nab + other >= NS; }, "an ABORTED record per IO of the shared cb_arg");
	settle(e, 2000);
	t.ck(nab == NS && other == 0 && idxs.size() == NS, "shared cb_arg: %u ABORTED records, %u others, %zu cb_idx values; want %u, 0, %u", nab,
	     other, idxs.size(), NS, NS);
	Obs a2 = h.ans(h.ctl(0, RTL_OP_ABORT, 0, S), 0, "a second ABORT of the shared cb_arg");
	t.ck((a2.cdw0 & 1) == 1, "the second ABORT: answer bit 0 clear, but nothing was left to cancel");
	k.on_rec = tk;
	e.ssd.cfg.db_bp_pct = 0;
	for (const std::vector<H::Io> *v : {&fill, &own}) {
		h.wait_ok(*v, "the IOs of their own once the doorbells flow");
	}
	printf("abort_share: %u IOs of one cb_arg aborted by one ABORT, %zu of their own ran on\n", nab, own.size());
	t.cmds_done("abort_share");
	t.min_events("S1", NS + fill.size() + own.size());
	t.min_events("S2", NS);
}

// ------------------------------------------------------------------------------------------------------------ late_notice
// iau2_abi.h (a notice's answer has no deadline: "the slot stays in use until that answer, also when the IO's final record goes out
// first (... ABORT ...)"), B-098 (an error parks the slot: PARKED, NOTICE), B-126, B-128, B-129 (the reset walk re-appends a noticed
// slot with OUT set, NOTICE kept), B-124, B-125, A-19: core 0 holds its answers. E1 (Namespace Not Ready, retryable) and E2 (Data
// Transfer Error, not retryable) each complete once with an error; their notices stay unanswered. DRIVE_DOWN finds both PARKED
// (cdw0 0); the queues are deleted and created; with db_ready 0 (two fillers of drive 1 in the db crossing buffer) the reset-form
// DRIVE_RETRY_ALL re-appends both, never announced (cdw0 2). (A) ABORT(E1): ABORTED, the slot held for the answer (c_abw). The answers
// go out: E1's RETRY only frees its slot; E2's GIVEUP ends E2 with its notice's status and cdw0 and quarantines the slot (OUT, gauge
// 1). (B) ABORT(E2): the never-announced quarantined slot is freed without a record (A-19, c_abq), answer bit 0 = 0, gauge 0. Then
// drive 0 serves IOs again. The small build has one drive (the fillers need a second): 2 plain IOs there.
static void ln_cfg(TbCfg &c)
{
	cfg_cores(c, 1, 2);
	c.max_cycles = 2000000;  // hang bound per wait: walks take about 33,000 cycles
	c.tick_cyc = 100000000;  // no watchdog timeout: the notices are held
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
	c.ssd.lat_lo = c.ssd.lat_hi = 2000;
}
static void ln_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	if (must_only(e, t, h, "late_notice", "the db crossing buffer is filled from a second drive")) {
		return;
	}
	Core &k = *e.cores[0];
	k.cfg.ans_hold = ~0ull >> 1;  // until answer_now()
	H::Io E1 = h.err_io(0, 0, 1), E2 = h.err_io(0, 0, 1, ST_DATA_XFER);  // each read once: the resends are never announced
	k.ring(e.now);
	h.wait([&] { return t.obs[E1.cb].nots.size() == 1 && t.obs[E2.cb].nots.size() == 1; }, "both ERROR notices");
	t.ck(t.obs[E1.cb].nots[0].kind == RTL_X_ERROR && t.obs[E2.cb].nots[0].kind == RTL_X_ERROR, "E1 / E2 notices not ERROR");
	Obs o = h.down_recreate(0, 0, "DRIVE_DOWN");
	t.ck(o.cdw0 == 0, "DRIVE_DOWN: cdw0 %u, want 0 (both slots PARKED by their errors, B-098, B-126)", o.cdw0);
	h.att_is(0, RTL_GATE_FRESH, RTL_UP_NO, "after the queues are created again");
	e.ssd.cfg.db_bp_pct = 100;
	std::vector<H::Io> fill = h.burst(0, 1, RTL_SKID_N);  // one per db crossing buffer entry
	settle(e, 3000);  // their doorbells are in the crossing buffer
	o = h.ans(h.ctl(0, RTL_OP_DRIVE_RETRY_ALL, 0), 0, "DRIVE_RETRY_ALL");
	t.ck(o.cdw0 == 2, "DRIVE_RETRY_ALL: cdw0 %u, want 2 re-appended (B-129)", o.cdw0);
	settle(e, 3000);  // both re-appended, never announced
	Obs a1 = h.ans(h.ctl(0, RTL_OP_ABORT, 0, E1.cb), 0, "ABORT of E1 while its notice is unanswered");
	t.ck((a1.cdw0 & 1) == 0, "ABORT of E1: answer bit 0 set (none cancelled)");
	h.wait([&] { return t.obs[E1.cb].done; }, "E1's ABORTED");
	t.ck(t.obs[E1.cb].kind == RTL_X_ABORTED && t.obs[E1.cb].st == ST_ABORT_REQ, "E1: kind %d status 0x%x, want ABORTED 0x%x", t.obs[E1.cb].kind,
	     t.obs[E1.cb].st, (unsigned)ST_ABORT_REQ);
	t.ck(h.cnt(RTL_CNT_QUARANTINED) == 0, "E1's ended slot is held for its answer, not quarantined");
	k.answer_now();
	k.cfg.ans_hold = 0;
	h.wait([&] { return t.obs[E2.cb].done; }, "E2's final record (its GIVEUP)");
	const Not &n2 = t.obs[E2.cb].nots[0];
	t.ck(t.obs[E2.cb].kind == 0 && t.obs[E2.cb].st == ST_DATA_XFER && t.obs[E2.cb].cdw0 == n2.cdw0,
	     "E2: kind %d status 0x%x cdw0 0x%x, want the GIVEUP's plain record 0x%x 0x%x (B-124)", t.obs[E2.cb].kind, t.obs[E2.cb].st,
	     t.obs[E2.cb].cdw0, (unsigned)ST_DATA_XFER, n2.cdw0);
	h.wait([&] { return h.cnt(RTL_CNT_QUARANTINED) == 1; }, "E2's GIVEUP to quarantine its re-appended slot (OUT)");
	Obs a2 = h.ans(h.ctl(0, RTL_OP_ABORT, 0, E2.cb), 0, "ABORT of E2 after its GIVEUP");
	t.ck((a2.cdw0 & 1) == 0, "ABORT of E2: answer bit 0 set, but its CANCEL entry was ended (B-125, A-19)");
	h.gauge_zero("the ABORT frees E2's never-announced quarantined slot");
	e.ssd.cfg.db_bp_pct = 0;
	std::vector<H::Io> v = h.burst(0, 0, 4);
	for (const std::vector<H::Io> *x : {&fill, &v}) {
		h.wait_ok(*x, "the IOs once the doorbells flow");
	}
	h.att_is(0, RTL_GATE_RUN, RTL_UP_ON, "drive 0 after the RETRY_ALL");
	t.cmds_done("late_notice");
	t.min_events("S1", 2 + fill.size() + v.size());
	t.min_events("S2", 4);
}

// ------------------------------------------------------------------------------------------------------------ rst_window
// D-043 (a second failure during recovery), design.md section 3, B-048 (requeue: SLOT waits for room; RESET with FRESH and its set ->
// RUN, else gate unchanged; SLOT dropped unless RUN), B-126..B-129, B-097. Drive 0: IO E completes with an error and core 0 holds the
// answer (PARKED); with the SSD reading nothing (autorun off) QPD x (POS - 1) more IOs fill both queues (B-067: no room left).
// Drive 1: 4 IOs read and withheld. DRIVE_DOWN 0 (cdw0 QPD x (POS - 1): E is PARKED already), DRIVE_DOWN 1 (cdw0 4), both deleted
// and created (FRESH). DRIVE_RETRY_ALL 0 re-appends QPD x (POS - 1) + 1 slots (cdw0): the last finds no room and waits at the head of
// the requeue FIFO, UP(0) behind it. DRIVE_RETRY_ALL 1 starts in reset form: its RESET(1) waits behind them (drive 1 still FRESH, the
// answer not sent). Now the driver writes STATE 0 of drive 1's queues (gate DOWN). The SSD reads again: room returns, RESET(1)
// reaches intake with the gate DOWN and changes nothing (qtable.v RESET arm), the walk's SLOTs of drive 1 are dropped (B-048), the
// answer is status 0 with cdw0 4, drive 1 stays DOWN with up 0. Drive 0's IOs complete (E's resend: a late plain record, LATE 1); E's
// answer only frees it. Recovery of drive 1: DRIVE_DOWN (cdw0 4: B-129 cleared PARKED), delete, create, DRIVE_RETRY_ALL (reset
// form, a new set, cdw0 4); its IOs complete with status 0, each read twice. Small build (one drive): 2 plain IOs.
static void rw_cfg(TbCfg &c)
{
	cfg_cores(c, 2, 2);  // core 0 IOs, core 1 the drive commands
	c.max_cycles = 3000000;  // hang bound per wait
	c.tick_cyc = 100000000;  // no watchdog timeout: IOs are withheld and parked for long
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
	c.ssd.lat_lo = c.ssd.lat_hi = 2000;
}
static void rw_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	if (must_only(e, t, h, "rst_window", "two drives, QPD x (POS - 1) IOs")) {
		return;
	}
	const Build &b = e.cfg.b;
	const uint32_t Q = h.qpd(), FULL = Q * (b.pos - 1);
	Core &k0 = *e.cores[0];
	k0.cfg.ans_hold = ~0ull >> 1;  // until answer_now()
	std::vector<H::Io> d1 = h.burst(0, 1, 4, true, 2);  // withheld; read again after the recovery
	h.wait([&] { return t.n_cmds >= 4; }, "drive 1 to read its IOs");
	H::Io E = h.err_io(0, 0, 2);  // the error, then the reset walk's resend
	k0.ring(e.now);
	h.wait([&] { return t.obs[E.cb].nots.size() == 1; }, "E's ERROR notice");
	e.ssd.cfg.autorun = false;
	const std::vector<uint32_t> tl0 = h.tails(0);
	std::vector<H::Io> v0 = {E};
	for (uint32_t i = 0; i < FULL; i++) {
		v0.push_back(h.mk(0, 0));
		h.put(0, v0.back().d);
	}
	k0.ring(e.now);
	h.wait([&] { return h.appended_since(0, tl0) == FULL; }, "drive 0's queues full (SQ tails)");
	t.ck(t.busies() == 0, "an IO was refused BUSY before the queues were full");
	Obs o = h.down_recreate(1, 0, "DRIVE_DOWN 0");
	t.ck(o.cdw0 == FULL, "DRIVE_DOWN 0: cdw0 %u, want %u (E PARKED by its error, B-098, B-126)", o.cdw0, FULL);
	o = h.down_recreate(1, 1, "DRIVE_DOWN 1");
	t.ck(o.cdw0 == 4, "DRIVE_DOWN 1: cdw0 %u, want 4", o.cdw0);
	h.att_is(1, RTL_GATE_FRESH, RTL_UP_NO, "drive 1 after the queues are created again");
	o = h.ans(h.ctl(1, RTL_OP_DRIVE_RETRY_ALL, 0), 0, "DRIVE_RETRY_ALL 0");
	t.ck(o.cdw0 == FULL + 1, "DRIVE_RETRY_ALL 0: cdw0 %u, want %u re-appended (B-129)", o.cdw0, FULL + 1);
	const uint64_t ck1 = h.ctl(1, RTL_OP_DRIVE_RETRY_ALL, 1);
	settle(e, 5000);  // its exec starts, RESET(1) waits in the requeue FIFO behind drive 0's last SLOT and UP(0)
	const uint32_t xs = e.probe().ct_xs;  // RESET(1) pushed (APP_N = 4 entries hold SLOT, UP(0) and it): its walk or UP(1) waits
	t.ck(xs == RTL_XS_WK || xs == RTL_XS_UP, "rst_window missed: ctl state %u, want the RETRY_ALL 1 walk or its UP waiting", xs);
	t.ck(!t.obs[ck1].done, "DRIVE_RETRY_ALL 1 answered while its requeue entries could not move");
	h.att_is(1, RTL_GATE_FRESH, RTL_UP_NO, "drive 1 while its RESET waits (a matching RESET makes it RUN, B-048)");
	h.qdel(1);  // the second failure: STATE 0 of drive 1 before its RESET reaches intake
	h.att_is(1, RTL_GATE_DOWN, RTL_UP_NO, "drive 1 after the STATE 0 writes (section 3)");
	e.ssd.resume();
	o = h.ans(ck1, 0, "DRIVE_RETRY_ALL 1");
	t.ck(o.cdw0 == 4, "DRIVE_RETRY_ALL 1: cdw0 %u, want 4 (the walk's re-appends, B-129)", o.cdw0);
	h.att_is(1, RTL_GATE_DOWN, RTL_UP_NO, "drive 1 after a RESET met the gate DOWN (B-048: no RUN, no up 2)");
	h.wait_ok(v0, "drive 0's resent IOs");
	t.ck(t.obs[E.cb].nots.size() == 1, "E: %zu notices, want 1 (its resend's completion is a late plain record, B-097)", t.obs[E.cb].nots.size());
	k0.answer_now();
	k0.cfg.ans_hold = 0;
	o = h.ans(h.ctl(1, RTL_OP_DRIVE_DOWN, 1), 0, "DRIVE_DOWN 1 again");
	t.ck(o.cdw0 == 4, "DRIVE_DOWN 1 again: cdw0 %u, want 4 (B-129 cleared PARKED, B-126)", o.cdw0);
	h.ssd_del(1);
	h.qcre(1);
	for (const H::Io &x : d1) {
		e.ssd.plan[x.key].hold = false;
	}
	o = h.ans(h.ctl(1, RTL_OP_DRIVE_RETRY_ALL, 1), 0, "DRIVE_RETRY_ALL 1 again");
	t.ck(o.cdw0 == 4, "DRIVE_RETRY_ALL 1 again: cdw0 %u, want 4", o.cdw0);
	h.wait_ok(d1, "drive 1's IOs after the recovery");
	h.att_is(1, RTL_GATE_RUN, RTL_UP_ON, "drive 1 after the recovery");
	h.gauge_zero("every slot freed");
	t.cmds_done("rst_window");
	sc.exact[RTL_CNT_LATE] = 1;
	t.min_events("S1", v0.size() + d1.size());
	t.min_events("S3", t.n_want);
}

// ------------------------------------------------------------------------------------------------------------ sd_reset
// B-132 (a SHUTDOWN lasts until reset) / design.md Reset (core blocks FREE, drives unattached, counters and settings 0, shut 0;
// rst_n low at least 16 cycles) / B-005, B-010: IOs run on every drive; N more are read (long latency) when core 1 sends SHUTDOWN
// (cdw0 N, one ABORTED exception each, CTRL shut reads 1); the drives complete them late (LATE N, gauge 0). The driver deletes every
// queue, the tile is reset (rst_n low 20 cycles); REGISTERED, ATTACH, LATE, TICK_CYC and CTRL shut read 0. Drives are attached and
// queues created again, both cores register again and IOs on every drive complete with status 0.
static void sr_cfg(TbCfg &c)
{
	const bool full = c.b.is_must_size();
	cfg_cores(c, 2, c.b.ndrive());  // every drive: each att_r rises at attach and falls at the reset
	c.max_cycles = 2000000;  // hang bound per wait
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
	c.ssd.lat_lo = c.ssd.lat_hi = full ? 20000 : 5000;
}
static void sr_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const uint32_t nd = e.cfg.ndrives, nc = (uint32_t)e.cores.size(), N = h.cap(8);
	auto every = [&]() {
		std::vector<H::Io> v;
		for (uint32_t d = 0; d < nd; d++) {
			v.push_back(h.mk((int)(d % nc), d));
			h.put((int)(d % nc), v.back().d);
		}
		for (auto &k : e.cores) {
			k->ring(e.now);
		}
		h.wait_ok(v, "IOs on every drive");
		return v.size();
	};
	uint64_t n = every();
	std::vector<H::Io> v;
	for (uint32_t i = 0; i < N; i++) {
		v.push_back(h.mk(0, i % nd));
		h.put(0, v.back().d);
	}
	e.cores[0]->ring(e.now);
	h.wait([&] { return t.n_cmds >= n + N; }, "the drives to read the IOs");
	Obs o = h.ans(h.ctl(1, RTL_OP_SHUTDOWN, 0, 0, ST_ABORT_REQ), 0, "SHUTDOWN");
	t.ck(o.cdw0 == N, "SHUTDOWN: cdw0 %u, want %u IOs ended", o.cdw0, N);
	h.wait_done(v, "an ABORTED record per IO");
	for (const H::Io &x : v) {
		t.ck(t.obs[x.cb].kind == RTL_X_ABORTED && t.obs[x.cb].st == ST_ABORT_REQ, "IO 0x%llx: kind %d status 0x%x, want ABORTED",
		     (unsigned long long)x.cb, t.obs[x.cb].kind, t.obs[x.cb].st);
	}
	t.ck((rdreg(e, RTL_REG_CTRL) >> RTL_CTRL_SHUT_LSB & 1) == 1, "CTRL shut reads 0 after SHUTDOWN (B-010)");
	h.gauge_zero("the late completions of the SHUTDOWN's IOs");
	t.ck(h.cnt(RTL_CNT_LATE) == N, "LATE %llu before the reset, want %u", (unsigned long long)h.cnt(RTL_CNT_LATE), N);
	for (uint32_t d = 0; d < nd; d++) {
		h.qdel(d);
		h.ssd_del(d);
	}
	h.wait([&] { return e.quiet(); }, "quiet faces before the reset");
	e.tile_reset();
	t.ck(rdreg(e, e.cores[0]->blk + RTL_REG_REGISTERED) == 0 && rdreg(e, e.cores[1]->blk + RTL_REG_REGISTERED) == 0,
	     "REGISTERED reads nonzero after the reset (core blocks FREE, B-005)");
	t.ck(h.att(0) == 0 && h.att(nd - 1) == 0, "a drive is attached after the reset");
	t.ck(h.cnt(RTL_CNT_LATE) == 0 && rdreg(e, RTL_REG_TICK_CYC) == 0, "LATE or TICK_CYC nonzero after the reset");
	t.ck((rdreg(e, RTL_REG_CTRL) >> RTL_CTRL_SHUT_LSB & 1) == 0, "CTRL shut reads 1 after the reset (B-132: shut lasts until reset)");
	e.bring_up();
	h.wait([&] { return e.cores[0]->st == Core::ACTIVE && e.cores[1]->st == Core::ACTIVE; }, "both cores to register again");
	n += every();
	printf("sd_reset: %u IOs ended by SHUTDOWN, tile reset at cycle %llu, %llu IOs completed\n", N, (unsigned long long)e.now,
	       (unsigned long long)n);
	t.cmds_done("sd_reset");
	t.min_events("S1", n + N);
	t.min_events("S2", N);
	t.min_events("S3", n + N);
}

static const Scen TABLE[] = {
	{"abort_share", false, as_cfg, as_run, nullptr},
	{"late_notice", false, ln_cfg, ln_run, nullptr},
	{"rst_window", false, rw_cfg, rw_run, nullptr},
	{"sd_reset", false, sr_cfg, sr_run, nullptr},
};
static const ScenReg reg(TABLE);

}  // namespace
}  // namespace iau2
