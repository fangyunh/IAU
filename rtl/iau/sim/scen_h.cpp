// scen_h.cpp: directed scenarios of the coverage closure, part 4 (plan Task 20 part b, review fixes: the reachable windows no seed
// hit): bp2, rq_full, orph_ldet, ocontend, resv2, a21_att. V5.5: every expected value is written from the spec and the decisions
// cited above each scenario (iau2_abi.h rule text, design.md B-lines and sections 0, 3, 5), never copied from a run; the scoreboard
// checks every IO on top. Timing comes from the RTL probes of Env::probe() (sweep pointer, its S2 cycle, the tick), so a step lands
// in its window on every seed, and each scenario asserts it reached its window (a ctl state, or an OnStep count of the cover's
// event: bp_q, w_ocontend, w_resv2), so a drift fails --quick. Hang bounds: each config() sets c.max_cycles.
#include "scen_tk.h"

namespace iau2 {
namespace {

// the slot (= cid, B-093) of each command key as the drive reads it
struct Cids {
	std::unordered_map<uint64_t, uint32_t> m;
	explicit Cids(Env &e)
	{
		auto base = e.ssd.on_cmd;
		e.ssd.on_cmd = [this, base](int q, uint32_t pos, const uint8_t *cm) {
			m[gb(cm, FLD(NVC_CDW10)) | gb(cm, FLD(NVC_CDW11)) << 32] = (uint32_t)gb(cm, FLD(NVC_CID));
			base(q, pos, cm);
		};
	}
};

// the next tick (B-117: the 2-bit tick moves every TICK_CYC cycles); returns its value
static uint32_t next_tick(Env &e, H &h)
{
	const uint32_t t0 = e.probe().tick;
	h.wait([&] { return e.probe().tick != t0; }, "the next tick", 2 * e.cfg.tick_cyc + 1000);
	return e.probe().tick;
}
static void tick_is(Env &e, H &h, uint32_t want)
{
	h.wait([&] { return e.probe().tick == (want & RTL_ST_TICK_MASK); }, "the tick to reach its value", 4 * e.cfg.tick_cyc + 1000);
}

// ---------------------------------------------------------------------------------------------------------------- bp2
// B-079, B-081 (a read of another drive's queue is refused: one error beat), B-083, B-154 (a CQ write of another drive is dropped,
// dq_ready stays 1), B-085 (one request decoded per 2 cycles), design.md 1.2 inc_bad_req (each refused read and dropped write
// counted once, a pending count when both meet in one cycle): drive 1 issues R refused SQ reads of queue 0 back to back, then W CQ
// writes to queue 0 (dropped). The reads arrive one per cycle and are decoded one per 2, so RQB still holds some when the writes
// start: each of those is decoded in a cycle that also drops a write and the pending count rises past 1. bad_drive_req = R + W,
// the drive sees R error beats; then IOs on both drives complete.
static void bp_cfg(TbCfg &c)
{
	cfg_cores(c, 1, 2);
	c.max_cycles = 500000;
	c.tick_cyc = 100000000;
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
	c.ssd.lat_lo = c.ssd.lat_hi = 1000;
}
static void bp_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const bool full = e.cfg.b.is_must_size();
	const uint32_t R = full ? 12 : 6, W = full ? 64 : 16, src = 1;  // drive 1 (the small build: a source with no drive)
	uint32_t bp_max = 0;
	OnStep w(e, [&](const Probe &p) { bp_max = std::max(bp_max, p.rs_bp); });
	for (uint32_t i = 0; i < R; i++) {
		e.ssd.foreign_sq_read((int)src, 0);
	}
	for (uint32_t i = 0; i < W; i++) {
		e.ssd.foreign_cqe((int)src, 0, (uint16_t)i);
	}
	settle(e, 4 * (R + W) + 2000);
	t.ck(bp_max >= 2, "bp2 window missed: the pending bad-request count reached %u, want 2 (c_bp2)", bp_max);
	t.ck(h.cnt(RTL_CNT_BAD_DRIVE_REQ) == R + W, "bad_drive_req %llu, want %u refused reads + %u dropped writes",
	     (unsigned long long)h.cnt(RTL_CNT_BAD_DRIVE_REQ), R, W);
	t.ck(e.ssd.n_refused == R, "the drive saw %llu error beats, want %u", (unsigned long long)e.ssd.n_refused, R);
	std::vector<H::Io> v = h.burst(0, 0, 4);
	if (e.cfg.ndrives > 1) {
		std::vector<H::Io> v1 = h.burst(0, 1, 4);
		v.insert(v.end(), v1.begin(), v1.end());
	}
	h.wait_ok(v, "IOs after the bad requests");
	t.cmds_done("bp2");
	sc.exact[RTL_CNT_BAD_DRIVE_REQ] = R + W;
	t.min_events("S1", v.size());
	t.min_events("S3", v.size());
}

// ------------------------------------------------------------------------------------------------------------ rq_full
// D-043 / B-048 (requeue: a SLOT waits at the FIFO head for queue room; RESET and UP are pushed by ctl, which waits while the FIFO
// is full) / design.md 0 (APP_N = 4 entries) / B-098, B-126, B-129 / B-097. Per round on drive 0: NE IOs complete with a retryable
// error and core 0 holds the answers (PARKED); with the SSD reading nothing (autorun off) QPD x (POS - 1) = FULL more IOs fill
// both queues. DRIVE_DOWN 0 (cdw0 FULL: the errors are PARKED already), delete, create (FRESH). DRIVE_RETRY_ALL 0 re-appends
// FULL + NE slots (cdw0): FULL fit the new queues, the other NE wait in the requeue FIFO behind a head with no room.
//  round 1, NE = 3: UP(0) fills the FIFO; DRIVE_RETRY_ALL 1 (drive 1 down and created again: reset form) waits in X_RST to push
//    RESET(1) (c_x6); not answered until the SSD reads again (then cdw0 0, drive 1 RUN and up);
//  round 2, NE = 4: the FIFO is full when the walk ends: UP(0) waits in X_UP, not answered until the SSD reads again.
// Each error IO's resend completes after its notice (a late plain record, LATE 1 each, B-097); answer_now() then frees it.
// Small build (one drive): 2 plain IOs.
static void rf_cfg(TbCfg &c)
{
	cfg_cores(c, 2, 2);  // core 0 IOs, core 1 the drive commands
	c.max_cycles = 3000000;
	c.tick_cyc = 100000000;  // no watchdog timeout: IOs stay parked for long
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
	c.ssd.lat_lo = c.ssd.lat_hi = 2000;
}
static void rf_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	if (must_only(e, t, h, "rq_full", "two drives, QPD x (POS - 1) IOs")) {
		return;
	}
	const Build &b = e.cfg.b;
	const uint32_t Q = h.qpd(), FULL = Q * (b.pos - 1);
	Core &k0 = *e.cores[0];
	k0.cfg.ans_hold = ~0ull >> 1;  // until answer_now()
	uint64_t nios = 0, late = 0;
	for (uint32_t ne : {3u, 4u}) {
		const bool r1 = ne == 3;
		std::vector<H::Io> v;
		for (uint32_t i = 0; i < ne; i++) {  // read twice: the error, then the reset walk's resend
			v.push_back(h.err_io(0, 0, 2));
		}
		k0.ring(e.now);
		h.wait([&] {
			for (uint32_t i = 0; i < ne; i++) {
				if (t.obs[v[i].cb].nots.size() != 1) {
					return false;
				}
			}
			return true;
		}, "the ERROR notices");
		e.ssd.cfg.autorun = false;
		const std::vector<uint32_t> tl0 = h.tails(0);
		for (uint32_t i = 0; i < FULL; i++) {
			v.push_back(h.mk(0, 0));
			h.put(0, v.back().d);
		}
		k0.ring(e.now);
		h.wait([&] { return h.appended_since(0, tl0) == FULL; }, "drive 0's queues full (SQ tails)");
		Obs o = h.down_recreate(1, 0, "DRIVE_DOWN 0");
		t.ck(o.cdw0 == FULL, "DRIVE_DOWN 0: cdw0 %u, want %u (the error IOs PARKED already, B-098, B-126)", o.cdw0, FULL);
		if (r1) {
			o = h.down_recreate(1, 1, "DRIVE_DOWN 1");
			t.ck(o.cdw0 == 0, "DRIVE_DOWN 1: cdw0 %u, want 0", o.cdw0);
			h.att_is(1, RTL_GATE_FRESH, RTL_UP_NO, "drive 1 after its queues are created again");
		}
		const uint64_t ck0 = h.ctl(1, RTL_OP_DRIVE_RETRY_ALL, 0), ck1 = r1 ? h.ctl(1, RTL_OP_DRIVE_RETRY_ALL, 1) : 0;
		if (r1) {
			o = h.ans(ck0, 0, "DRIVE_RETRY_ALL 0 (round 1)");
			t.ck(o.cdw0 == FULL + ne, "DRIVE_RETRY_ALL 0: cdw0 %u, want %u re-appended (B-129)", o.cdw0, FULL + ne);
			settle(e, 20000);  // RETRY_ALL 1 starts and cannot push RESET(1)
			t.ck(!t.obs[ck1].done && e.probe().ct_xs == RTL_XS_RST, "rq_full round 1 missed: RETRY_ALL 1 answered or ctl in state %u, "
			     "want X_RST (RESET(1) waits for the full requeue FIFO)", e.probe().ct_xs);
			h.att_is(1, RTL_GATE_FRESH, RTL_UP_NO, "drive 1 while its RESET waits");
		} else {
			settle(e, 3 * b.slots + 20000);  // the walk ends; UP(0) finds the FIFO full
			t.ck(!t.obs[ck0].done && e.probe().ct_xs == RTL_XS_UP, "rq_full round 2 missed: RETRY_ALL 0 answered or ctl in state %u, "
			     "want X_UP (UP(0) waits for the full requeue FIFO)", e.probe().ct_xs);
		}
		printf("rq_full round %d: ctl state %u with the FIFO full at cycle %llu\n", r1 ? 1 : 2, e.probe().ct_xs, (unsigned long long)e.now);
		e.ssd.resume();
		if (r1) {
			o = h.ans(ck1, 0, "DRIVE_RETRY_ALL 1");
			t.ck(o.cdw0 == 0, "DRIVE_RETRY_ALL 1: cdw0 %u, want 0 (no IO of drive 1)", o.cdw0);
		} else {
			o = h.ans(ck0, 0, "DRIVE_RETRY_ALL 0 (round 2)");
			t.ck(o.cdw0 == FULL + ne, "DRIVE_RETRY_ALL 0: cdw0 %u, want %u re-appended (B-129)", o.cdw0, FULL + ne);
		}
		h.wait_ok(v, "drive 0's resent IOs");
		for (uint32_t i = 0; i < ne; i++) {
			t.ck(t.obs[v[i].cb].nots.size() == 1, "error IO %u: %zu notices, want 1 (its resend's completion is a late plain record, B-097)", i,
			     t.obs[v[i].cb].nots.size());
		}
		k0.answer_now();
		h.gauge_zero("the answers free the error slots");
		nios += v.size();
		late += ne;
	}
	k0.cfg.ans_hold = 0;
	h.att_is(0, RTL_GATE_RUN, RTL_UP_ON, "drive 0 after the second round");
	h.att_is(1, RTL_GATE_RUN, RTL_UP_ON, "drive 1 after its reset form");
	std::vector<H::Io> w = h.burst(0, 1, 2);
	h.wait_ok(w, "IOs on drive 1");
	t.cmds_done("rq_full");
	sc.exact[RTL_CNT_LATE] = late;
	t.min_events("S1", nios + w.size());
	t.min_events("S3", t.n_want);
}

// ---------------------------------------------------------------------------------------------------------- orph_ldet
// B-119, B-120 (a sweep timeout of a det core's slot quarantines it: CB, no record), B-131 (DETACH: det, then the walk ascending,
// one slot per arbitration cycle; the sweep keeps only its reserved share meanwhile), B-097 (a late completion of a parked,
// noticed slot of a det core ends the IO without a record: CB), B-096 (a completion of a quarantined slot frees it, LATE).
// SLOTS / 2 withheld fillers (cores 2 and up, 16 drives; 8,192 on must) take slots 0..SLOTS / 2 - 1; A0 (core 0) and A1 (core 1)
// take the next two (the fresh counter, B-051), all in one tick T; the fillers complete. In the pass of tick T+2 both have timed out (B-119: age 2):
//  c_orph: core 0 sends DETACH when the sweep is D slots below A0: det rises before the sweep reaches A0 and the walk (from slot
//    0, 2 cycles per slot) is far behind, so the sweep quarantines A0 (no TIMEOUT notice);
//  c_ldet: A1 gets its TIMEOUT notice, core 1 holds the answer, then sends DETACH; at det A1's command completes: no record (CB),
//    LATE; the walk then frees the slot (NOTICE set, OUT clear).
// Then A0's command completes: the quarantined slot is freed (LATE). TIMEOUTS 1, LATE 2. Small build: 2 plain IOs.
static void ol_cfg(TbCfg &c)
{
	cfg_cores(c, 10, 16);
	c.max_cycles = 4000000;
	c.tick_cyc = 300000;  // a pass with a DETACH walk takes well under one tick (no sweep overrun)
	c.mem.lat_lo = c.mem.lat_hi = 100;
	c.ssd.lat_lo = c.ssd.lat_hi = 1000;
}
static void ol_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	if (must_only(e, t, h, "orph_ldet", "SLOTS / 2 fillers below the two slots")) {
		return;
	}
	const uint32_t FC0 = 2, FC1 = (uint32_t)e.cores.size(), NF = e.cfg.b.slots / 2 / (FC1 - FC0), D = 300;  // NF per filler core
	Cids cid(e);
	e.cores[1]->cfg.ans_hold = ~0ull >> 1;  // the TIMEOUT answer is never sent
	const uint32_t T = next_tick(e, h);
	std::vector<H::Io> fill;
	for (uint32_t i = 0; i < NF && !Verilated::gotFinish(); i++) {
		for (uint32_t c = FC0; c < FC1; c++) {
			fill.push_back(h.mk((int)c, (i + c) % e.cfg.ndrives, true));
			h.put((int)c, fill.back().d);
		}
	}
	for (uint32_t c = FC0; c < FC1; c++) {
		e.cores[c]->ring(e.now);
	}
	h.wait([&] { return t.n_cmds >= fill.size(); }, "the drives to read the fillers");
	H::Io a0 = h.mk(0, 0, true), a1 = h.mk(1, 1, true);
	h.put(0, a0.d);
	e.cores[0]->ring(e.now);
	h.wait([&] { return cid.m.count(a0.key); }, "A0 read");
	h.put(1, a1.d);
	e.cores[1]->ring(e.now);
	h.wait([&] { return cid.m.count(a1.key); }, "A1 read");
	const uint32_t s0 = cid.m[a0.key], s1 = cid.m[a1.key];
	t.ck(s0 == fill.size() && s1 == s0 + 1, "A0 / A1 slots %u / %u, want %zu / %zu (the fresh counter after the fillers)", s0, s1,
	     fill.size(), fill.size() + 1);
	t.ck(e.probe().tick == T, "the fill crossed a tick (T %u, now %u)", T, e.probe().tick);
	for (const H::Io &x : fill) {
		e.ssd.release(x.key);
	}
	h.wait_ok(fill, "the fillers");
	// c_orph: DETACH of core 0 placed D slots below A0 in the pass of tick T+2
	tick_is(e, h, T + 2);
	h.wait([&] { return e.probe().sw_ptr + D >= s0; }, "the sweep D slots below A0");
	const uint64_t d0 = e.det_n[0];
	h.ctl(0, RTL_OP_DETACH, 0);
	h.wait([&] { return e.det_n[0] > d0; }, "det of core 0");
	const Probe pd = e.probe();
	bool seen = false, det_at = false;
	uint32_t wk_at = 0;
	h.wait([&] {
		Probe p = e.probe();
		if (!seen && p.sw_w2 && p.sw_ptr == s0) {
			seen = true;
			det_at = e.det_n[0] > d0;
			wk_at = p.wk_slot;
		}
		return seen && e.cores[0]->st == Core::DETACHED;
	}, "the sweep at A0 and core 0 detached");
	printf("orph_ldet: det of core 0 with the sweep at slot %u (A0 %u), at the sweep's S2 of A0 the walk asks for slot %u\n", pd.sw_ptr, s0, wk_at);
	t.ck(pd.sw_ptr < s0 && det_at && wk_at < s0, "c_orph window missed: sweep %u at det, det %d and walk %u at the sweep's visit of A0 %u", pd.sw_ptr,
	     det_at, wk_at, s0);
	t.ck(t.obs[a0.cb].nots.empty(), "A0 got a notice: the sweep reached it before det");
	// c_ldet: A1's notice, DETACH of core 1, the completion at det
	h.wait([&] { return t.obs[a1.cb].nots.size() == 1; }, "A1's TIMEOUT notice");
	t.ck(t.obs[a1.cb].nots[0].kind == RTL_X_TIMEOUT, "A1's notice is kind %d, want TIMEOUT", t.obs[a1.cb].nots[0].kind);
	const uint64_t d1 = e.det_n[1];
	h.ctl(1, RTL_OP_DETACH, 0);
	h.wait([&] { return e.det_n[1] > d1; }, "det of core 1");
	const uint32_t wk1 = e.probe().wk_slot;
	e.ssd.release(a1.key);
	h.wait([&] { return e.cores[1]->st == Core::DETACHED; }, "core 1 detached");
	printf("orph_ldet: A1 (slot %u) completed at det of core 1 with the walk at slot %u\n", s1, wk1);
	t.ck(wk1 < s1, "c_ldet window missed: the walk at %u passed A1 %u", wk1, s1);
	t.ck(!t.obs[a0.cb].done && !t.obs[a1.cb].done, "A0 or A1 got a record after det (B-097, B-131: none)");
	e.ssd.release(a0.key);
	h.gauge_zero("A0's late completion frees its quarantined slot");
	t.cmds_done("orph_ldet");
	sc.exact[RTL_CNT_TIMEOUTS] = 1;
	sc.exact[RTL_CNT_LATE] = 2;
	t.min_events("S1", fill.size());
	t.min_events("S3", fill.size() + 2);
}

// ----------------------------------------------------------------------------------------------------------- ocontend
// design.md 5.1 arb_ord_r (the responder alternates with the group, intake and ctl round robin inside it) with all three asking:
// B-130 (dead DRIVE_GIVEUP_ALL: mark-waiting reads each never-announced ORDER position of the drive, WAIT), B-040 (ABORT: per
// never-announced position an ORDER read and a peek, keep or cancel), B-084 (an SQ read reads ORDER per built entry). Drive 3:
// N3 IOs announced while the SSD reads nothing. Then no doorbell is taken (db_ready 0; 4 fillers of drive 0: 2 fill the db
// crossing buffer); N1 IOs on drive 1 and N2 on drive 2 are appended, never announced. DRIVE_DOWN 1 (cdw0 N1), then the dead
// DRIVE_GIVEUP_ALL 1 starts its mark-waiting, ABORT(drive 2, its first IO) its compaction, and the SSD reads drive 3: the three
// ORDER readers overlap. Answers: GIVEUP_ALL cdw0 N1 (each IO a plain final record with the descriptor's status, all WAIT: freed),
// ABORT bit 0 = 0 (one ABORTED). With doorbells flowing the fillers and drive 2's other IOs complete; drive 1 is deleted, created
// and reset (RETRY_ALL cdw0 0) and serves IOs. Small build: 2 plain IOs.
static void oc_cfg(TbCfg &c)
{
	cfg_cores(c, 4, 4);
	c.max_cycles = 2000000;
	c.tick_cyc = 100000000;
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
	c.ssd.lat_lo = c.ssd.lat_hi = 2000;
}
static void oc_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	if (must_only(e, t, h, "ocontend", "four drives")) {
		return;
	}
	const uint32_t N1 = 900, N2 = 900, N3 = 600, D1 = 1, D2 = 2, D3 = 3;
	const uint32_t Q = h.qpd();
	e.ssd.cfg.autorun = false;
	std::vector<H::Io> v3;
	for (uint32_t i = 0; i < N3; i++) {
		v3.push_back(h.mk(2, D3));
		h.put(2, v3.back().d);
	}
	e.cores[2]->ring(e.now);
	h.wait([&] {
		uint32_t s = 0;
		for (uint32_t y = 0; y < Q; y++) {
			s += e.ssd.tail((int)(D3 * Q + y));
		}
		return s == N3;
	}, "drive 3's IOs announced");
	e.ssd.cfg.db_bp_pct = 100;
	std::vector<H::Io> fill;
	for (int i = 0; i < 4; i++) {  // one at a time: each append its own doorbell push
		std::vector<H::Io> f = h.burst(3, 0, 1);
		fill.insert(fill.end(), f.begin(), f.end());
		settle(e, 1000);
	}
	std::vector<H::Io> v1, v2;
	for (uint32_t i = 0; i < N1 || i < N2; i++) {
		if (i < N1) {
			v1.push_back(h.mk(0, D1, false, 0));
			h.put(0, v1.back().d);
		}
		if (i < N2) {
			v2.push_back(h.mk(1, D2, false, i == 0 ? 0 : 1));  // the first is aborted, the others read once doorbells flow
			h.put(1, v2.back().d);
		}
	}
	e.cores[0]->ring(e.now);
	e.cores[1]->ring(e.now);
	settle(e, 8 * (N1 + N2) + 5000);  // fetch and intake of every descriptor
	t.ck(t.busies() == 0, "an IO was refused BUSY");
	Obs o = h.ans(h.ctl(3, RTL_OP_DRIVE_DOWN, D1), 0, "DRIVE_DOWN 1");
	t.ck(o.cdw0 == N1, "DRIVE_DOWN 1: cdw0 %u, want %u", o.cdw0, N1);
	uint64_t n3 = 0;  // read cycles with the three ORDER readers asking (c_ocontend)
	OnStep w3(e, [&](const Probe &p) { n3 += p.ocontend; });
	const uint64_t cga = h.ctl(3, RTL_OP_DRIVE_GIVEUP_ALL, D1, 0, ST_ABORT_REQ);
	h.wait([&] { return e.probe().ct_xs != RTL_XS_IDLE; }, "the dead GIVEUP_ALL to start");
	settle(e, 200);
	const uint64_t cab = h.ctl(1, RTL_OP_ABORT, D2, v2[0].cb);
	settle(e, 400);  // fetched and taken: the compaction runs
	e.ssd.resume();
	Obs g = h.ans(cga, 0, "dead DRIVE_GIVEUP_ALL 1");
	t.ck(g.cdw0 == N1, "dead GIVEUP_ALL: cdw0 %u, want %u", g.cdw0, N1);
	Obs a = h.ans(cab, 0, "ABORT of drive 2's first IO");
	t.ck(n3 > 0, "ocontend window missed: the three ORDER readers never asked in one read cycle");
	t.ck((a.cdw0 & 1) == 0, "ABORT: answer bit 0 set (none cancelled)");
	h.wait_done(v1, "drive 1's IOs given up");
	for (const H::Io &x : v1) {
		t.ck(t.obs[x.cb].kind == 0 && t.obs[x.cb].st == ST_ABORT_REQ, "IO 0x%llx: kind %d status 0x%x, want a plain final record 0x%x",
		     (unsigned long long)x.cb, t.obs[x.cb].kind, t.obs[x.cb].st, (unsigned)ST_ABORT_REQ);
	}
	h.wait_done({v2[0]}, "the aborted IO");
	t.ck(t.obs[v2[0].cb].kind == RTL_X_ABORTED && t.obs[v2[0].cb].st == ST_ABORT_REQ, "the aborted IO: kind %d status 0x%x, want ABORTED",
	     t.obs[v2[0].cb].kind, t.obs[v2[0].cb].st);
	h.wait_done(v3, "drive 3's IOs");
	t.ck(h.cnt(RTL_CNT_QUARANTINED) == 0, "a never-announced IO of the dead drive was quarantined");
	e.ssd.cfg.db_bp_pct = 0;
	std::vector<H::Io> rest(v2.begin() + 1, v2.end());
	for (const std::vector<H::Io> *x : {&v3, &fill, &rest}) {
		h.wait_ok(*x, "the IOs once the doorbells flow");
	}
	h.recreate(D1);
	o = h.ans(h.ctl(3, RTL_OP_DRIVE_RETRY_ALL, D1), 0, "DRIVE_RETRY_ALL 1");
	t.ck(o.cdw0 == 0, "DRIVE_RETRY_ALL 1: cdw0 %u, want 0 (every IO ended)", o.cdw0);
	std::vector<H::Io> w = h.burst(0, D1, 2);
	h.wait_ok(w, "IOs on drive 1 after the reset");
	t.cmds_done("ocontend");
	t.min_events("S1", N1 + N2 + N3 + fill.size() + w.size());
	t.min_events("S3", N2 - 1 + N3 + fill.size() + w.size());
}

// ------------------------------------------------------------------------------------------------------------- resv2
// A-20 (a refused lo record reserves NMX positions until a lo record of its core is staged; from the core's next send on the line
// holds at most NP - NMX positions for other records, so a finisher record that would need a reserved position waits), B-105,
// B-106, B-108 (HOLD_CYC), design.md 5.1 arb_sup (FIN before the sweep, which keeps its reserved grant every SWEEP_K arbitration
// cycles). Per core g (each on its own drive): 32 withheld fillers, then 8 IOs A withheld, all in one tick T (consecutive fresh
// slots, B-051; the fillers are released at once), then 200 IOs B withheld in tick T+1. In the pass of tick T+2 every A has timed out (B-119)
// and the B of core g are released as the sweep nears core g's A: their completions keep FIN busy, so the sweep visits one A per
// reserved grant while core g's line fills with B records. The A that meets a line of 3 positions does not fit (two-position
// TIMEOUT): it closes the line (sent) and reserves; the next B records fill the 2 free positions and the following one waits
// (c_resv2 of core g) until the sweep's retry stages the TIMEOUT. Each A ends with one TIMEOUT notice, RETRY (no resend, D-038) and
// a final record once released: TIMEOUTS = 8 per core. Small build: 2 plain IOs.
static void rv_cfg(TbCfg &c)
{
	cfg_cores(c, c.b.cores, c.b.cores);
	c.max_cycles = 2000000;
	c.tick_cyc = 200000;  // a pass with 16 streams takes well under one tick
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
	c.ssd.lat_lo = c.ssd.lat_hi = 1000;
}
static void rv_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	if (must_only(e, t, h, "resv2", "one drive per core, 240 IOs each")) {
		return;
	}
	// LEAD: the B stream starts a few slots before the sweep reaches the A IOs (it then slows the sweep to its reserved share)
	const uint32_t NC = (uint32_t)e.cores.size(), NA = 8, NG = 32, NB = 200, LEAD = 2;
	Cids cid(e);
	e.bus.write(RTL_REG_HOLD_CYC, 2000);  // a line is due 2,000 cycles after its first record unless full (B-108)
	const uint32_t T = next_tick(e, h);
	std::vector<std::vector<H::Io>> A(NC), B(NC);
	std::vector<H::Io> gap;
	std::vector<uint32_t> s0(NC, ~0u);
	for (uint32_t g = 0; g < NC; g++) {  // a gap below each core's A IOs: the B stream is running when the sweep reaches them
		for (uint32_t i = 0; i < NG; i++) {
			gap.push_back(h.mk((int)g, g, true));
			h.put((int)g, gap.back().d);
		}
		e.cores[g]->ring(e.now);
		h.wait([&] { return t.n_cmds >= (uint64_t)g * NA + gap.size(); }, "the gap IOs read");
		for (uint32_t i = 0; i < NA; i++) {
			A[g].push_back(h.mk((int)g, g, true));
			h.put((int)g, A[g].back().d);
		}
		e.cores[g]->ring(e.now);
		h.wait([&] { return t.n_cmds >= (uint64_t)(g + 1) * NA + gap.size(); }, "the A IOs read");
		for (const H::Io &x : A[g]) {
			s0[g] = std::min(s0[g], cid.m[x.key]);
		}
	}
	t.ck(e.probe().tick == T, "the A IOs crossed a tick (T %u, now %u)", T, e.probe().tick);
	for (const H::Io &x : gap) {
		e.ssd.release(x.key);
	}
	h.wait_done(gap, "the gap IOs");
	tick_is(e, h, T + 1);
	for (uint32_t g = 0; g < NC; g++) {
		for (uint32_t i = 0; i < NB; i++) {
			B[g].push_back(h.mk((int)g, g, true));
			h.put((int)g, B[g].back().d);
		}
		e.cores[g]->ring(e.now);
	}
	h.wait([&] { return t.n_cmds >= (uint64_t)NC * (NA + NB) + gap.size(); }, "the B IOs read");
	t.ck(e.probe().tick == ((T + 1) & RTL_ST_TICK_MASK), "the B IOs crossed a tick");
	tick_is(e, h, T + 2);
	std::vector<uint32_t> ord(NC);
	for (uint32_t g = 0; g < NC; g++) {
		ord[g] = g;
	}
	std::sort(ord.begin(), ord.end(), [&](uint32_t x, uint32_t y) { return s0[x] < s0[y]; });
	uint32_t seen = 0;  // cores whose finisher record waited behind a held reservation after a send (c_resv2)
	OnStep wv(e, [&](const Probe &p) { seen |= p.resv2; });
	for (uint32_t g : ord) {
		h.wait([&] { return e.probe().sw_ptr + LEAD >= s0[g]; }, "the sweep near a core's A IOs");
		for (const H::Io &x : B[g]) {
			e.ssd.release(x.key);
		}
	}
	for (uint32_t g = 0; g < NC; g++) {
		h.wait_done(B[g], "the B IOs");
		h.wait([&] {
			for (const H::Io &x : A[g]) {
				if (t.obs[x.cb].nots.size() != 1) {
					return false;
				}
			}
			return true;
		}, "a TIMEOUT notice per A IO");
	}
	const uint32_t all = NC >= 32 ? ~0u : (1u << NC) - 1;
	t.ck(seen == all, "resv2 window missed: cores 0x%x saw a finisher record wait behind a reservation, want 0x%x", seen, all);
	settle(e, 10000);  // every RETRY executed (the slot restarts its timer)
	for (uint32_t g = 0; g < NC; g++) {
		for (const H::Io &x : A[g]) {
			t.ck(t.obs[x.cb].nots[0].kind == RTL_X_TIMEOUT, "an A IO's notice is kind %d, want TIMEOUT", t.obs[x.cb].nots[0].kind);
			e.ssd.release(x.key);
		}
	}
	for (uint32_t g = 0; g < NC; g++) {
		for (const std::vector<H::Io> *v : {&A[g], &B[g]}) {
			h.wait_ok(*v, "the A and B IOs");
		}
	}
	printf("resv2: %u cores, A slots of core 0 from %u, the sweep's pass of tick %u\n", NC, s0[0], (T + 2) & RTL_ST_TICK_MASK);
	t.cmds_done("resv2");
	sc.exact[RTL_CNT_TIMEOUTS] = (uint64_t)NC * NA;
	t.min_events("S1", (uint64_t)NC * (NA + NB) + gap.size());
	t.min_events("S3", (uint64_t)NC * (NA + NB) + gap.size());
}

// ----------------------------------------------------------------------------------------------------------- a21_att
// A-21 (design.md: a DRIVE_DOWN entry carries the drive's attached bit as intake saw it; exec answers by that bit), B-041, B-126,
// B-131 (DETACH waits until the core's last record line has left recw), B-008 (ATTACH). No drive is attached at bring-up. With
// the memory taking no write (mw_ready 0) core 1's ABORT answer waits in recw's write registers; core 1's DETACH then waits in
// its last step. Core 0's DRIVE_DOWN of drive 0, taken while drive 0 is not attached, waits behind it; drive 0 is attached
// meanwhile. With mw_ready back the DETACH finishes and the DRIVE_DOWN answers Invalid Namespace or Format (cdw0 0); the ABORT's
// answer was Invalid Namespace or Format too (bit 0 = 1: nothing to cancel). Then drive 0's queues are created and it serves IOs.
// The same on both builds (the small build's one drive is never attached before).
static void aa_cfg(TbCfg &c)
{
	cfg_cores(c, 2, 0);
	c.max_cycles = 1000000;
	c.tick_cyc = 100000000;
	c.mem.lat_lo = c.mem.lat_hi = 100;
	c.ssd.lat_lo = c.ssd.lat_hi = 500;
}
static void aa_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const uint32_t X = 0;
	Core &k1 = *e.cores[1];
	DriveCfg &dc = e.dr[X];
	const uint32_t base = RTL_REG_DRV_BASE + X * RTL_REG_DRV_STRIDE;
	e.config_drive(X, false, false);  // configured, not attached, no queue created
	e.mem.cfg.mw_bp_pct = 100;
	const uint64_t cab = h.ctl(1, RTL_OP_ABORT, X, 0x5A);
	settle(e, 3000);  // answered: its line waits for the memory
	h.ctl(1, RTL_OP_DETACH, 0);
	settle(e, 2 * e.cfg.b.slots + 5000);  // the walk ends, the exec waits for the line
	t.ck(k1.st == Core::DETACHING, "core 1 detached while its record line could not leave");
	const uint64_t cdd = h.ctl(0, RTL_OP_DRIVE_DOWN, X);
	settle(e, 3000);  // taken at intake while drive 0 is not attached
	t.ck(!t.obs[cdd].done && e.probe().ct_xs == RTL_XS_DET, "the DRIVE_DOWN did not wait behind the DETACH (ctl state %u, want X_DET)",
	     e.probe().ct_xs);
	e.bus.write(base + RTL_REG_DRV_ATTACH, 1ull << RTL_DATT_ATTACHED_LSB);
	dc.attached = true;
	settle(e, 200);
	e.mem.cfg.mw_bp_pct = 0;
	Obs a = h.ans(cab, NVME_ST_INVALID_NS_FORMAT, "the ABORT of the unattached drive");
	t.ck((a.cdw0 & 1) == 1, "the ABORT answer bit 0 clear, but nothing could be cancelled");
	h.wait([&] { return k1.st == Core::DETACHED; }, "core 1 detached");
	Obs d = h.ans(cdd, NVME_ST_INVALID_NS_FORMAT, "the DRIVE_DOWN taken while unattached (A-21)");
	t.ck(d.cdw0 == 0, "DRIVE_DOWN: cdw0 %u, want 0", d.cdw0);
	h.qcre(X);
	h.att_is(X, RTL_GATE_RUN, RTL_UP_ON, "drive 0 after its queues are created");
	std::vector<H::Io> v = h.burst(0, X, 2);
	h.wait_ok(v, "IOs on drive 0");
	t.cmds_done("a21_att");
	t.min_events("S1", 2);
	t.min_events("S3", 2);
}

static const Scen TABLE[] = {
	{"bp2", false, bp_cfg, bp_run, nullptr},
	{"rq_full", false, rf_cfg, rf_run, nullptr},
	{"orph_ldet", false, ol_cfg, ol_run, nullptr},
	{"ocontend", false, oc_cfg, oc_run, nullptr},
	{"resv2", false, rv_cfg, rv_run, nullptr},
	{"a21_att", false, aa_cfg, aa_run, nullptr},
};
static const ScenReg reg(TABLE);

}  // namespace
}  // namespace iau2
