// scen_d.cpp: directed scenarios, part b2, sharing and limits (plan Task 18): f10_exhaust, f11_share_detach, ssd_misbehave, cp3_cp5,
// cp4_full. V5.5: every expected value is written from the spec and decisions cited above each scenario (requirements.md CP-3..CP-6,
// review/decisions.md D-0xx, design.md B-0xx for the IAU's own rules, NVMe base 1.4 for the drive side), never copied from a run.
// The scoreboard (sb.cpp) checks every IO on top; the asserts here are the scenario's own outcomes. Hang bounds: each config() sets
// c.max_cycles (the bound of every wait, --max-cycles overrides). Put-driven scenarios (no Workload): every wait is a finish-aware H
// helper, and the S1 / S3 minimums are set from the IOs the scenario issued.
#include "scen_tk.h"

namespace iau2 {
namespace {

// Round robin over `cores`: per IO of each core one read to drive (i + core) % nd, put into its ring, then ring them all. Interleaving
// the cores lets their descriptor fetches run in parallel (one core at a time would wait for ring room 1,792 times).
static std::vector<H::Io> fill(H &h, Env &e, const std::vector<int> &cores, uint32_t per, uint32_t nd)
{
	std::vector<H::Io> v;
	for (uint32_t i = 0; i < per && !Verilated::gotFinish(); i++) {
		for (int c : cores) {
			v.push_back(h.mk(c, (i + (uint32_t)c) % nd));
			h.put(c, v.back().d);
		}
	}
	for (int c : cores) {
		e.cores[c]->ring(e.now);
	}
	return v;
}
static std::vector<int> core_range(int lo, int hi)
{
	std::vector<int> v;
	for (int c = lo; c < hi; c++) {
		v.push_back(c);
	}
	return v;
}

// ------------------------------------------------------------------------------------------------------- f10_exhaust
// CP-6 (requirements.md: 256 guaranteed slots per connected core, the rest first come first served; no free slot returns "try
// again", never blocks, no IO lost), B-029 / B-049 (a core below GUAR gets a guaranteed slot even with the pool empty; at or above
// GUAR a pool slot or BUSY status 0; BUSY 0 also when the drive has no queue room) and B-142 (nothing lost). Pool = SLOTS - CORES x
// GUAR (B-054; must 16,384 - 16 x 256 = 12,288). A core holds at most 1,856 IOs (record ring, D-043), so half the cores (A) hold
// GUAR + pool / nA each (must 8 cores x 1,792): the pool is empty and exactly nB x GUAR slots remain, one guarantee per other core
// (B). The drive's room is not the limit (448 of 1,022 per drive). Drive latency is longer than the whole fill, so nothing frees.
//  1. A fill: no BUSY at all (each IO finds its guarantee or a pool slot).
//  2. probe: an A core sends one more: BUSY status 0 (pool empty, over GUAR), not lost, resent by the driver model.
//  3. CP-6 directly: every B core sends GUAR IOs (255 below GUAR when the last is taken, the 256th at 255 in use) while the pool is
//     empty and the A probe is still being refused: every one is admitted, none gets BUSY, the drive reads each command.
//  4. slots exhausted: a B core (now at GUAR) sends one more: BUSY status 0.
//  5. the drive completes: both probes are admitted on a resend, every IO ends with a status 0 record, each command was read once.
//  6. queue room (must): cores 0 and 1 put QPD x (POS - 1) = 1,022 IOs on drive 0 (B-067: room = POS - 1 per queue), slots are plenty:
//     a third core's IO for drive 0 gets BUSY status 0 although it is below GUAR, its IO for drive 1 (room) is admitted without BUSY;
//     the first completions give room and the refused IO is admitted on a resend (not lost).
// The small build (4 slots, GUAR 1, pool 2, one drive of 6 positions) runs 1 to 5 with A = core 0 and B = core 1; step 6 needs more
// queue positions than it has slots.
static void f10_cfg(TbCfg &c)
{
	const bool full = c.b.is_must_size();
	cfg_cores(c, c.b.cores, 32);
	c.max_cycles = full ? 4000000 : 1000000;  // hang bound per wait; a pass takes about 1 M cycles
	c.ssd.lat_lo = c.ssd.lat_hi = full ? 400000 : 3000;  // longer than the fill of the slots (step 1 to 4)
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
}
static void f10_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const Build &b = e.cfg.b;
	const bool full = b.is_must_size();
	const uint32_t nd = e.cfg.ndrives, nA = b.cores / 2, pool = b.slots - b.cores * b.guar, perA = b.guar + pool / nA;
	t.ck(pool % nA == 0, "pool %u does not split over %u cores", pool, nA);
	const std::vector<int> A = core_range(0, (int)nA), B = core_range((int)nA, (int)b.cores);
	for (int c = 0; c < (int)b.cores; c++) {
		e.cores[c]->cfg.busy_backoff = 20000;  // a refused IO goes again after 20,000 cycles: bounded BUSY traffic during the long hold
	}
	// 1. the A cores hold GUAR + pool / nA each: the pool is empty
	const uint64_t n0 = t.n_cmds;  // commands read so far (the fill runs while the drives read)
	std::vector<H::Io> a_ios = fill(h, e, A, perA, nd);
	const uint64_t n1 = n0 + a_ios.size();
	h.wait([&] { return t.n_cmds >= n1; }, "the A cores' IOs at the drives", 0);
	t.ck(t.n_cmds == n1 && t.busies() == 0, "step 1: %llu IOs read of %zu and %llu BUSY, want all read and none refused (guarantee or pool slot)",
	     (unsigned long long)t.n_cmds, a_ios.size(), (unsigned long long)t.busies());
	// 2. the pool is empty: one more IO of an A core is refused with BUSY status 0
	H::Io pa = h.mk(0, 0);
	h.put(0, pa.d);
	e.cores[0]->ring(e.now);
	h.wait([&] { return t.obs[pa.cb].busy >= 1; }, "BUSY of the A probe (pool empty)");
	t.ck(t.obs[pa.cb].bst == 0 && !t.obs[pa.cb].done && t.obs[pa.cb].idx == (pa.cb & 0xFF) && t.obs[pa.cb].xdrive == 0,
	     "step 2: BUSY status 0x%x cb_idx %u drive %u done %d, want status 0 (no slot) for an IO over GUAR with the pool empty", t.obs[pa.cb].bst, t.obs[pa.cb].idx,
	     t.obs[pa.cb].xdrive, t.obs[pa.cb].done);
	// 3. CP-6: cores under GUAR are still admitted while the pool is empty and the probe is still refused
	const int pa_busy3 = t.obs[pa.cb].busy;
	std::vector<H::Io> b_ios = fill(h, e, B, b.guar, nd);
	const uint64_t n3 = n1 + b_ios.size();
	h.wait([&] { return t.n_cmds >= n3; }, "the B cores' IOs at the drives (CP-6)");
	uint64_t b_busy = 0;
	for (const H::Io &x : b_ios) {
		b_busy += t.obs[x.cb].busy;
	}
	t.ck(b_busy == 0 && t.n_cmds == n3, "step 3 (CP-6): the B cores got %llu BUSY and %llu of %llu commands were read, want 0 BUSY (below GUAR, drives with room) and all read",
	     (unsigned long long)b_busy, (unsigned long long)(t.n_cmds - n1), (unsigned long long)b_ios.size());
	t.ck(!t.obs[pa.cb].done && t.obs[pa.cb].busy >= pa_busy3, "step 3: the A probe ended (%d) while the pool was empty", t.obs[pa.cb].done);
	// 4. no slot left: a B core at GUAR is refused too
	H::Io pb = h.mk((int)nA, 0);
	h.put((int)nA, pb.d);
	e.cores[nA]->ring(e.now);
	h.wait([&] { return t.obs[pb.cb].busy >= 1; }, "BUSY of the B probe (no slot)");
	t.ck(t.obs[pb.cb].bst == 0 && !t.obs[pb.cb].done, "step 4: BUSY status 0x%x done %d, want status 0 (all %u slots in use)", t.obs[pb.cb].bst, t.obs[pb.cb].done, b.slots);
	t.ck(t.n_cmds == n3, "steps 2 and 4: a refused IO reached a drive (%llu commands, want %llu)", (unsigned long long)t.n_cmds, (unsigned long long)n3);
	// 5. the drives complete: nothing lost, the refused IOs go in on a resend
	std::vector<H::Io> all = a_ios;
	all.insert(all.end(), b_ios.begin(), b_ios.end());
	all.push_back(pa);
	all.push_back(pb);
	h.wait_done(all, "every IO of steps 1 to 4 to end");
	for (const H::Io &x : all) {
		t.ok(x.cb);
	}
	t.ck(t.obs[pa.cb].busy >= 1 && t.obs[pb.cb].busy >= 1, "step 5: the probes' BUSY counts %d %d", t.obs[pa.cb].busy, t.obs[pb.cb].busy);
	// 6. queue room
	uint64_t n_room = 0;
	if (full) {
		e.ssd.cfg.lat_lo = e.ssd.cfg.lat_hi = 60000;  // longer than this fill, much shorter than the first part
		const uint64_t room = (uint64_t)b.qpd * (b.pos - 1), base = t.n_cmds;
		std::vector<H::Io> r;
		for (uint64_t i = 0; i < room / 2 && !Verilated::gotFinish(); i++) {
			for (int c : {0, 1}) {
				r.push_back(h.mk(c, 0));
				h.put(c, r.back().d);
			}
		}
		e.cores[0]->ring(e.now);
		e.cores[1]->ring(e.now);
		h.wait([&] { return t.n_cmds >= base + room; }, "the drive's queues to fill");
		uint64_t rb = 0;
		for (const H::Io &x : r) {
			rb += t.obs[x.cb].busy;
		}
		t.ck(rb == 0 && t.n_cmds == base + room, "step 6: %llu BUSY and %llu commands while filling the %llu positions of drive 0, want 0 BUSY and all read", (unsigned long long)rb,
		     (unsigned long long)(t.n_cmds - base), (unsigned long long)room);
		H::Io p0 = h.mk(2, 0), p1 = h.mk(2, 1);
		h.put(2, p0.d);
		h.put(2, p1.d);
		e.cores[2]->ring(e.now);
		h.wait([&] { return t.obs[p0.cb].busy >= 1 && t.obs[p1.cb].cyc > 0 && t.obs[p1.cb].done; }, "BUSY of the no-room IO and the end of the IO for drive 1");
		t.ck(t.obs[p0.cb].bst == 0 && t.obs[p1.cb].busy == 0 && t.obs[p0.cb].xdrive == 0,
		     "step 6: no-room IO BUSY status 0x%x drive %u, IO for the drive with room got %d BUSY; want status 0 (queue room, B-029) and no BUSY", t.obs[p0.cb].bst, t.obs[p0.cb].xdrive,
		     t.obs[p1.cb].busy);
		r.push_back(p0);
		r.push_back(p1);
		h.wait_done(r, "the queue-room IOs to end");
		for (const H::Io &x : r) {
			t.ok(x.cb);
		}
		t.ck(t.obs[p0.cb].busy >= 1, "step 6: the no-room IO was never refused");
		n_room = r.size();
	}
	t.cmds_done("f10_exhaust");  // every IO read once: nothing lost, none doubled
	sc.exact[RTL_CNT_BUSY] = t.busies();  // the BUSY exceptions the cores saw are the ones the tile counted
	t.min_events("S1", all.size() + n_room);
	t.min_events("S3", t.n_want);
}

// -------------------------------------------------------------------------------------------------------- f11_share_detach
// Quarantine / LATE / TIMEOUTS expectations follow B-131 and A-23 (D-022 / D-038 say orphans are quarantined only at their timeout; the walk quarantines them at once, as the C model).
// FN-7 / F11 / D-022 (a detached core's slots are orphans, freed at completion with no record) / D-038 (an orphan that times out is
// quarantined, not freed) / B-019, B-043, B-113, B-119 (a swept IO of a detached core: CB set, quarantined++, no record, no TIMEOUTS
// count), B-096 (a late completion of a quarantined slot frees it, late++) / B-131 (DETACH exec: det[c], walk over the core's slots:
// each in-use slot gets CB and quarantined++, then rw_reset, det_done, no answer). So the quarantine of the orphans comes at the DETACH
// walk (a withheld orphan's later timeout then finds CB set: no notice, no second count) and every completion of one is a late one.
// Two cores share drive 0. Core 0 has nY IOs withheld at the drive and nQ IOs queued behind a stalled doorbell face (appended, not
// announced: never read before the DETACH); core 1 the same numbers. Core 0 then DETACHes (control descriptor, behind its IOs in ring
// order): REGISTERED reads 0, ctl det[0] rose exactly once (the scoreboard's detach_exec, wired in env.cpp), the quarantined gauge reads
// nY + nQ. After the walk no record of core 0 is ever written (its record ring is unchanged from DETACHED to the end; the scoreboard
// reports a record to a detached core under B-113) and no final record or notice reaches its observer. The doorbell face is then
// released and the queued IOs of both cores are read by the drive (a detached core's queued IOs are not cancelled, D-022: they run to
// their completion): core 0's complete (quarantined, LATE counted), core 1's end with plain records. Core 1's withheld IOs are released
// right after the DETACH (well before their first timeout) and end normally; core 1 then runs another burst. After 3 ticks (+ slack)
// the gauge reads exactly nY (the withheld orphans stay quarantined) and TIMEOUTS is 0. The release of the withheld ones frees them:
// LATE = nY + nQ, gauge 0. The seed varies the drive latency. The small build (4 slots, 2 in flight per core) runs one withheld IO per
// core and no queued ones.
static void f11_cfg(TbCfg &c)
{
	const bool full = c.b.is_must_size();
	cfg_cores(c, 2, 1);
	c.tick_cyc = full ? 100000 : 20000;
	c.max_cycles = full ? 3000000 : 1000000;  // hang bound per wait: the quarantine check waits 3 ticks (300 K cycles)
	c.ssd.lat_lo = 500;
	c.ssd.lat_hi = 1500;
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
}
static void f11_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const bool full = e.cfg.b.is_must_size();
	const uint64_t T = e.cfg.tick_cyc;
	const uint32_t nY = full ? 6 : 1, nQ = full ? 4 : 0, nB2 = full ? 4 : 1;
	const uint64_t ring_at = e.now;
	std::vector<H::Io> Y = h.burst(0, 0, nY, true), B = h.burst(1, 0, nY, true);
	h.wait([&] { return t.n_cmds >= 2 * nY; }, "the withheld IOs at the drive");
	std::vector<H::Io> Q0, Q1;
	if (nQ) {
		e.ssd.cfg.db_bp_pct = 100;  // no doorbell reaches the drive: the next IOs are appended, not announced
		Q0 = h.burst(0, 0, nQ);
		Q1 = h.burst(1, 0, nQ);
		settle(e, 5000);
		t.ck(t.n_cmds == 2 * nY, "the queued IOs reached the drive (%llu commands read, want %u) although its doorbell face was stalled", (unsigned long long)t.n_cmds, 2 * nY);
	}
	// DETACH of core 0 with IOs queued and at the drive
	const Core &k0 = *e.cores[0];
	h.ctl(0, RTL_OP_DETACH, 0);
	h.wait([&] { return k0.st == Core::DETACHED; }, "core 0 to detach (REGISTERED reads 0)");
	t.ck(e.det_n[0] == 1 && e.det_n[1] == 0, "ctl det rose %llu times for core 0 and %llu for core 1, want 1 and 0", (unsigned long long)e.det_n[0], (unsigned long long)e.det_n[1]);
	uint64_t g0 = 0;  // B-131: the walk sets CB and counts quarantined for every in-use slot of the core, at the drive or queued
	// the walk visits one slot per few cycles over at most 2 x 64 slots; 200 polls x 50 cycles = 10,000 cycles is far above that and still ends a hang
	const int WALK_POLLS = 200;
	for (int i = 0; i < WALK_POLLS && g0 != nY + nQ && !Verilated::gotFinish(); i++) {
		g0 = h.cnt(RTL_CNT_QUARANTINED);
		if (g0 != nY + nQ) {
			settle(e, 50);
		}
	}
	t.ck(g0 == nY + nQ, "quarantined gauge %llu after the DETACH walk, want %u (every in-use slot of the core, B-131)", (unsigned long long)g0, nY + nQ);
	std::vector<Line> rec0;
	const uint64_t rl0 = k0.rec_base >> 6;
	for (uint32_t l = 0; l < e.cfg.b.rec_lines; l++) {
		rec0.push_back(e.mem.line(rl0 + l));
	}
	// release the face and core 1's withheld IOs (well before the first timeout, one tick after admission)
	e.ssd.cfg.db_bp_pct = 0;
	for (const H::Io &x : B) {
		e.ssd.release(x.key);
	}
	h.wait([&] { return h.all_done(B) && h.all_done(Q1); }, "core 1's IOs to end after core 0's DETACH");
	std::vector<H::Io> B2 = h.burst(1, 0, nB2);  // the other core goes on
	h.wait([&] { return h.all_done(B2) && t.n_cmds == t.n_want; }, "core 1's new burst and every expected command to be read");
	// timeouts of the orphans at the drive: quarantined once 1 to 3 ticks have passed
	const uint64_t deadline = ring_at + 3 * T + kRecordReadSlack;
	h.wait([&] { return e.now >= deadline; }, "3 ticks after admission");
	uint64_t g = h.cnt(RTL_CNT_QUARANTINED);
	t.ck(g == nY, "quarantined gauge %llu 3 ticks after admission, want %u (the withheld orphans stay quarantined, D-038; the queued ones were freed by their completions)", (unsigned long long)g, nY);
	uint64_t to = h.cnt(RTL_CNT_TIMEOUTS);
	t.ck(to == 0, "TIMEOUTS counter %llu, want 0 (a detached core's IO is quarantined, never noticed, B-119 / B-131)", (unsigned long long)to);
	for (const H::Io &x : Y) {
		e.ssd.release(x.key);  // the late completions
	}
	h.gauge_zero("late completions of the orphans");
	// core 0 got nothing, core 1 everything
	for (const std::vector<H::Io> *v : {&Y, &Q0}) {
		for (const H::Io &x : *v) {
			t.ck(!t.obs[x.cb].done && t.obs[x.cb].nots.empty(), "core 0's IO 0x%llx got a record or notice after its DETACH", (unsigned long long)x.cb);
		}
	}
	uint32_t moved = 0;
	for (uint32_t l = 0; l < e.cfg.b.rec_lines; l++) {
		moved += e.mem.line(rl0 + l) != rec0[l];
	}
	t.ck(moved == 0, "%u lines of core 0's record ring were written after its walk (B-113)", moved);
	for (const std::vector<H::Io> *v : {&B, &Q1, &B2}) {
		for (const H::Io &x : *v) {
			t.ok(x.cb);
		}
	}
	t.cmds_done("f11_share_detach");  // core 0's queued orphans were read and completed too
	sc.exact[RTL_CNT_LATE] = nY + nQ;  // the quarantined orphans' completions (B-096: CB, no notice: free, late++), withheld and queued
	t.min_events("S1", B.size() + Q1.size() + B2.size());
	t.min_events("S3", t.n_want);
}

// -------------------------------------------------------------------------------------------------------- ssd_misbehave
// D-039 / 3e bounds / B-081, B-082, B-083, B-094, B-154: an SSD that misbehaves is contained. A CQE whose cid is no command's (free
// slot, cid >= SLOTS), whose slot is held for another drive, or the duplicate CQE of a command (written twice) is dropped and counted
// in `dropped` (B-094: slot not in use or ST.drive != drive(q)); a CQE written by another drive than the queue's (B-083, B-154), an
// SQ read of another drive's queue (B-081) and a page-list read of a slot not at that drive (a slot at another drive, or a free slot:
// B-082) are refused (writes dropped, reads answered by one error beat without data) and counted in `bad_drive_req`. An IO withheld
// at drive 0 is the target of the foreign and wrong-drive CQEs: none of them completes it (it ends only on its release, status 0),
// and the genuine IO with a duplicated CQE ends once. The drive model reports an S7 error if a refused read is served.
// dropped = 2 + (drives >= 2) + 1; bad_drive_req = 1 (foreign CQE) + 1 (foreign SQ read) + 2 (lists); the drive saw 3 error beats.
static void sm_cfg(TbCfg &c)
{
	cfg_cores(c, 1, 2);
	c.max_cycles = 500000;  // hang bound per wait, about 20 times a pass
	c.ssd.lat_lo = 1000;
	c.ssd.lat_hi = 3000;
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
}
static void sm_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const Build &b = e.cfg.b;
	H::Io hold = h.mk(0, 0, true), dup = h.mk(0, 0);
	Fault f;
	f.dup = true;
	e.ssd.plan[dup.key] = f;
	int hq = -1, dq = -1;
	uint32_t hcid = ~0u, dcid = ~0u, dup_cqes = 0;
	auto base = e.ssd.on_cmd;
	e.ssd.on_cmd = [&, base](int q, uint32_t pos, const uint8_t *cm) {
		uint64_t key = gb(cm, FLD(NVC_CDW10)) | gb(cm, FLD(NVC_CDW11)) << 32;
		if (key == hold.key) {
			hq = q;
			hcid = (uint32_t)gb(cm, FLD(NVC_CID));
		} else if (key == dup.key) {
			dq = q;
			dcid = (uint32_t)gb(cm, FLD(NVC_CID));
		}
		base(q, pos, cm);
	};
	auto base_cqe = e.ssd.on_cqe;  // Tk keeps only genuine CQEs (inj 0): count the duplicate's too
	e.ssd.on_cqe = [&, base_cqe](int q, uint16_t cid, uint16_t st, uint32_t cdw0, int inj) {
		dup_cqes += q == dq && cid == dcid && inj != 2;
		base_cqe(q, cid, st, cdw0, inj);
	};
	h.put(0, hold.d);
	e.cores[0]->ring(e.now);
	h.wait([&] { return hq >= 0; }, "the withheld command to be read");
	t.ck(hq >= 0 && hq / (int)b.qpd == 0 && hcid < b.slots, "withheld command: queue %d cid %u", hq, hcid);
	if (hq < 0 || hcid >= b.slots) {
		return;
	}
	// strays and foreign accesses while the IO is at the drive
	const uint16_t free_cid = (uint16_t)(b.slots - 1), big_cid = (uint16_t)(b.slots + 7);
	t.ck(free_cid != hcid, "cid %u of the free slot is the withheld one", free_cid);
	e.ssd.stray(hq, free_cid, 0);  // a slot not in use
	e.ssd.stray(hq, big_cid, 0);   // cid >= SLOTS
	uint32_t dropped = 2, bad_req = 0;
	if (b.ndrive() >= 2) {
		e.ssd.stray((int)b.qpd, (uint16_t)hcid, 0);  // the withheld slot, completed by drive 1's own queue: ST.drive != drive(q)
		dropped++;
	}
	e.ssd.foreign_cqe(1, hq, (uint16_t)hcid);  // drive 1 writes drive 0's CQ
	e.ssd.foreign_sq_read(1, hq);              // drive 1 reads drive 0's SQ
	e.ssd.foreign_list(1, hcid);               // page list of a slot at drive 0, read by drive 1
	e.ssd.foreign_list(0, free_cid);           // page list of a slot in use nowhere
	bad_req = 4;
	// a real IO whose CQE is written twice
	h.put(0, dup.d);
	e.cores[0]->ring(e.now);
	h.wait([&] { return t.obs[dup.cb].done; }, "the IO with the duplicated CQE");
	dropped++;
	settle(e, 3000);
	t.ck(h.cnt(RTL_CNT_DROPPED) == dropped, "dropped counter %llu, want %u", (unsigned long long)h.cnt(RTL_CNT_DROPPED), dropped);
	t.ck(h.cnt(RTL_CNT_BAD_DRIVE_REQ) == bad_req, "bad_drive_req counter %llu, want %u", (unsigned long long)h.cnt(RTL_CNT_BAD_DRIVE_REQ), bad_req);
	t.ck(e.ssd.n_refused == 3, "the drives saw %llu refused reads (error beats), want 3", (unsigned long long)e.ssd.n_refused);
	t.ck(!t.obs[hold.cb].done, "the withheld IO ended before its release (a stray or foreign CQE completed it)");
	t.ok(dup.cb);
	t.ck(dup_cqes == 2, "the duplicated command has %u CQEs on the face, want 2", dup_cqes);
	e.ssd.release(hold.key);
	h.wait([&] { return t.obs[hold.cb].done; }, "the withheld IO to end after its release");
	t.ok(hold.cb);
	t.cmds_done("ssd_misbehave");
	sc.exact[RTL_CNT_DROPPED] = dropped;
	sc.exact[RTL_CNT_BAD_DRIVE_REQ] = bad_req;
	t.min_events("S1", 2);
	t.min_events("S3", 2);
}

// ---------------------------------------------------------------------------------------------------------- cp3_cp5
// CP-3 (16 connected cores, rings and doorbells) and CP-5 (64 SSD queue pairs = 32 drives x QPD 2): every core is registered and
// active (REGISTERED reads 1), every drive attached (ATTACH reads attached), and each core sends 2 IOs to every drive so each of
// the 64 queues carries commands (B-068: pick = the drive's queue with the most room; 16 cores x 2 IOs per drive keep both queues busy).
// Asserted per queue: at least one command read from it; per core: all its IOs end with a status 0 record. The build's own cores and
// queues count on the small build (2 cores, 1 drive of 2 queues).
static void c35_cfg(TbCfg &c)
{
	cfg_cores(c, c.b.cores, 32);
	c.max_cycles = 2000000;  // hang bound per wait, about 20 times a pass
	c.ssd.lat_lo = 1000;
	c.ssd.lat_hi = 3000;
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
}
static void c35_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const Build &b = e.cfg.b;
	const uint32_t nd = e.cfg.ndrives, nq = nd * b.qpd;
	t.ck(nq == b.nq, "the scenario drives %u queues, the build has %u", nq, b.nq);
	for (size_t c = 0; c < e.cores.size(); c++) {
		t.ck(e.cores[c]->st == Core::ACTIVE && rdreg(e, e.cores[c]->blk + RTL_REG_REGISTERED) == 1, "core %zu is not registered and active", c);
	}
	for (uint32_t d = 0; d < nd; d++) {
		t.ck((h.att(d) & 1) == 1, "drive %u is not attached", d);
	}
	std::vector<uint64_t> per_q(nq, 0);
	auto base = e.ssd.on_cmd;
	e.ssd.on_cmd = [&, base](int q, uint32_t pos, const uint8_t *cm) {
		per_q[q]++;
		base(q, pos, cm);
	};
	std::vector<H::Io> all;
	for (uint32_t i = 0; i < 2 && !Verilated::gotFinish(); i++) {
		for (uint32_t d = 0; d < nd; d++) {
			for (size_t c = 0; c < e.cores.size(); c++) {
				all.push_back(h.mk((int)c, d));
				h.put((int)c, all.back().d);
			}
		}
	}
	for (auto &c : e.cores) {
		c->ring(e.now);
	}
	h.wait_done(all, "every core's IOs on every drive");
	for (const H::Io &x : all) {
		t.ok(x.cb);
	}
	for (uint32_t q = 0; q < nq; q++) {
		t.ck(per_q[q] > 0, "queue %u (drive %u) carried no command", q, q / b.qpd);
	}
	std::vector<uint64_t> per_core(e.cores.size(), 0);
	for (const H::Io &x : all) {
		per_core[(x.cb >> 48) - 1]++;
	}
	for (size_t c = 0; c < e.cores.size(); c++) {
		t.ck(per_core[c] == 2ull * nd, "core %zu issued %llu IOs, want %u", c, (unsigned long long)per_core[c], 2 * nd);
	}
	t.cmds_done("cp3_cp5");
	t.min_events("S1", all.size());
	t.min_events("S3", all.size());
}

// ---------------------------------------------------------------------------------------------------------- cp4_full
// CP-4 (16,384 IOs in flight) and CP-6 (256 guaranteed slots per core): every core puts SLOTS / CORES = 1,024 IOs (must: 16 x 1,024 =
// 16,384 = every slot, 12,288 of them pool slots, 768 per core over GUAR), spread over the 32 drives (512 per drive, below the 1,022
// positions). The drive answers after a latency far longer than the fill, so every command is read before the first completes: the
// peak of (commands read - completions posted) must equal SLOTS, every cid (slot) read exactly once (B-093: cid = slot), no BUSY. Then
// every IO ends with a status 0 record (drained). The small build has 4 slots: 2 cores x 2 IOs.
static void c4_cfg(TbCfg &c)
{
	const bool full = c.b.is_must_size();
	cfg_cores(c, c.b.cores, 32);
	c.max_cycles = full ? 4000000 : 500000;  // hang bound per wait
	c.ssd.lat_lo = c.ssd.lat_hi = full ? 400000 : 3000;
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 150;
}
static void c4_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	H h(e, t);
	const Build &b = e.cfg.b;
	const uint32_t per = b.slots / b.cores;
	std::vector<bool> cid_seen(b.slots, false);
	uint64_t dup_cid = 0;
	auto base = e.ssd.on_cmd;
	e.ssd.on_cmd = [&, base](int q, uint32_t pos, const uint8_t *cm) {
		uint32_t cid = (uint32_t)gb(cm, FLD(NVC_CID));
		if (cid < cid_seen.size()) {
			dup_cid += cid_seen[cid];
			cid_seen[cid] = true;
		}
		base(q, pos, cm);
	};
	std::vector<H::Io> all = fill(h, e, core_range(0, (int)b.cores), per, e.cfg.ndrives);
	uint64_t peak = 0;
	h.wait(
		[&] {
			peak = std::max<uint64_t>(peak, e.ssd.n_cmds - e.ssd.n_cqes);
			return e.ssd.n_cqes > 0 || peak >= b.slots;
		},
		"every command to be read or the first completion");
	uint64_t seen = 0;
	for (bool s : cid_seen) {
		seen += s;
	}
	t.ck(all.size() == b.slots, "the scenario issued %zu IOs, want %u", all.size(), b.slots);
	t.ck(peak == b.slots && e.ssd.n_cqes <= 1, "peak in flight %llu of %u slots (%llu completions at the stop), want every slot in use at once", (unsigned long long)peak, b.slots,
	     (unsigned long long)e.ssd.n_cqes);
	t.ck(seen == b.slots && dup_cid == 0, "%llu distinct cids read (%llu repeats), want all %u slots", (unsigned long long)seen, (unsigned long long)dup_cid, b.slots);
	t.ck(t.busies() == 0, "%llu BUSY with every core within its guarantee and the pool", (unsigned long long)t.busies());
	h.wait_done(all, "all IOs to drain");
	for (const H::Io &x : all) {
		t.ok(x.cb);
	}
	t.cmds_done("cp4_full");
	sc.exact[RTL_CNT_BUSY] = 0;
	t.min_events("S1", all.size());
	t.min_events("S3", all.size());
}

static const Scen TABLE[] = {
	{"f10_exhaust", false, f10_cfg, f10_run, nullptr},
	{"f11_share_detach", true, f11_cfg, f11_run, nullptr},
	{"ssd_misbehave", true, sm_cfg, sm_run, nullptr},
	{"cp3_cp5", false, c35_cfg, c35_run, nullptr},
	{"cp4_full", false, c4_cfg, c4_run, nullptr},
};
static const ScenReg reg(TABLE);

}  // namespace
}  // namespace iau2
