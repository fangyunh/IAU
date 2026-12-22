// sb_ctl.cpp: the scoreboard's control side: CP-6, drive command forms, DRIVE_GIVEUP_ALL walks, control answers (see sb.h).
#include "sb.h"

#include <algorithm>

namespace iau2 {

Sb::Snap Sb::snapshot(int core)
{
	while (!young.empty() && young.front().first + FREE_MARGIN <= rep.now) {
		mat_n[young.front().second]++;
		mat_all++;
		young.pop_front();
	}
	Snap s{rep.now, mat_n[core], mat_all, std::vector<uint64_t>(dr.size())};
	for (uint32_t q = 0; q < b.nq && q / b.qpd < dr.size(); q++) {
		s.cqh[q / b.qpd] += qs[q].cqh;
	}
	return s;
}

// CP-6 (S4): a core below GUAR never gets a status-0 BUSY while its drive has queue room. The tile's frees and queue
// counters are not on its faces, so every bound leans to "the BUSY was allowed" and the check never fires against a
// correct tile; Task 18's f10_exhaust asserts CP-6 directly. A-24: the guarantee counts the core's non-POOL slots, never
// more than all its slots in use, so a core with fewer than GUAR slots in use is below it; the POOL bit is not on the faces,
// so the A-24 retake (GUAR or more in use, fewer than GUAR not POOL) is checked by tb_iau2_slots and the slots SVA.
//  - The decision fell after the snapshot taken when the descriptor's line was answered (in order, B-016).
//  - In use then (slots, B-054): this core's IOs at earlier ring positions (intake took them in order) and every other
//    IO not refused, orphans included; plus every IO released since, except one released by its final record at least
//    FREE_MARGIN before the snapshot (freed at staging, visible to allocation 4 cycles later, B-053). A release by a
//    late completion, a decision, a DETACH or after a TIMEOUT has no face evidence and counts to the end of the test.
//    The tile-wide count below SLOTS keeps a visible free slot.
//  - Room (B-067): IO and RETRY descriptors of the drive not refused, minus its CQ entries that CQ head doorbells
//    had reported by the snapshot, minus every stray CQE, leave some queue below POS - 1 (sq_head >= cq_reported: the
//    SSD model reports its read position as sqhd).
//  - Off after any queue delete or drive command (life): parked slots and queue resets break both bounds.
void Sb::cp6(int core, uint64_t key, uint64_t p, uint32_t line, uint32_t d)
{
	auto sn = cs[core].snap.find(line);
	if (sn == cs[core].snap.end()) {
		return;
	}
	const Snap &s = sn->second;
	if (app[d] - ((int64_t)s.cqh[d] - strays[d]) >= (int64_t)std::min(dr[d].queues, b.qpd) * (b.pos - 1)) {
		return;
	}
	uint64_t uc = rel_n[core] - s.mat_c, ua = rel_all - s.mat_all;
	for (const auto &kv : io) {
		const Io &o = kv.second;
		bool mine = o.core == core;
		bool hold = kv.first != key && o.st != Io::REFUSED && (o.orphan || !mine || o.st != Io::PEND || o.pos < p);
		uc += mine && hold;
		ua += hold;
		if (uc >= b.guar || ua >= b.slots) {
			return;  // the counts only grow: the BUSY is allowed, no need to scan the rest
		}
	}
	if (uc < b.guar && ua < b.slots) {
		rep.fail("S4", "core %d with at most %llu of its %u guaranteed slots in use got BUSY status 0 at position %llu while "
			 "drive %u had queue room (CP-6)", core, (unsigned long long)uc, b.guar, (unsigned long long)p, d);
	}
}

// Drop settled DRIVE_GIVEUP_ALL entries no IO can match any more (o.seq < g.end needs a live or future IO older than
// the answer); amortized: the scan of io runs only when the list has grown past 64.
void Sb::prune_gall(uint32_t d)
{
	if (gall[d].size() <= 64) {
		return;
	}
	uint64_t lo = dseq;
	for (const auto &kv : io) {
		lo = std::min(lo, kv.second.seq);
	}
	while (!gall[d].empty() && gall[d].front().end != ~0ull && gall[d].front().end <= lo) {
		gall[d].pop_front();
		gbase[d]++;
	}
}

// The form of a DRIVE_RETRY_ALL / GIVEUP_ALL at intake (section 3, B-127..B-130): F_RESET with a queue set created
// again since the drive went down (gate FRESH), F_DEAD without one, 0 refused (not attached, no DRIVE_DOWN before).
// A DRIVE_DOWN or SHUTDOWN of another core is not ordered with it: any form, and the drive's state is unknown from then.
uint8_t Sb::form_of(int core, uint32_t d)
{
	if (d >= dr.size() || !dr[d].attached) {
		return 0;
	}
	DrSt &s = ds[d];
	if (s.amb || !shut_st.empty() || (s.down && !(s.down >> core & 1))) {
		s.amb = true;
		return F_RESET | F_DEAD;
	}
	bool fresh = s.del;
	for (uint32_t q = d * b.qpd; q < d * b.qpd + std::min(dr[d].queues, b.qpd); q++) {
		fresh &= qs[q].on;
	}
	if (!s.down || !fresh) {
		return s.down ? F_DEAD : 0;
	}
	s = DrSt{};  // the reset brings the drive up: down_x cleared, the set used
	drop_pend_orphans(d);
	return F_RESET;
}

// a DRIVE_GIVEUP_ALL of drive d in form `form` with status st, whose answer was read after o's descriptor was written
bool Sb::gall_ok(uint32_t d, const Io &o, uint16_t st, uint8_t form) const
{
	if (d >= gall.size()) {
		return false;
	}
	for (const Gall &g : gall[d]) {
		if ((g.form & form) && g.st == st && o.seq < g.end) {
			return true;
		}
	}
	return false;
}

// plain(): the answer of ABORT or a drive command (abi: status 0, Invalid NS, Command Sequence Error); false: not a control answer
bool Sb::answer(int core, const Rec &r)
{
	uint64_t cb = gb(r.data(), FLD(REC_CB_ARG));
	uint32_t cdw0 = (uint32_t)gb(r.data(), FLD(REC_CDW0));
	uint16_t st = (uint16_t)gb(r.data(), FLD(REC_STATUS));
	uint32_t ix = (uint32_t)gb(r.data(), FLD(REC_CB_IDX));
	auto a = ans.find(cb);
	if (a == ans.end()) {
		return false;
	}
	Ans &A = a->second;
	if (A.core != core || A.got) {
		rep.fail("S1", "answer 0x%llx of core %d's op 0x%x on core %d%s", (unsigned long long)cb, A.core, A.op, core,
			 A.got ? ", a second time" : "");
	}
	// status 0; Invalid NS or Format iff the drive is not attached (drives attach once, never detach); Command
	// Sequence Error only for RETRY_ALL and GIVEUP_ALL (B-125..B-127, abi)
	bool inv = st == RTL_STATUS_INVALID_NAMESPACE_OR_FORMAT, named = A.op != RTL_OP_SHUTDOWN;
	bool st_ok = st == 0 || (inv && named) ||
		     (st == RTL_STATUS_COMMAND_SEQUENCE_ERROR && (A.op == RTL_OP_DRIVE_RETRY_ALL || A.op == RTL_OP_DRIVE_GIVEUP_ALL));
	st_ok &= !named || (inv ? !A.att : A.drive < dr.size() && dr[A.drive].attached);
	if (ix != A.cb_idx || !st_ok) {
		rep.fail("S2", "answer to op 0x%x: cb_idx %u (sent %u), status 0x%x", A.op, ix, A.cb_idx, st);
	}
	if (A.op == RTL_OP_ABORT) {  // cdw0 bit 0 = 1 iff nothing cancelled (B-125)
		auto ak = aborts.find(std::make_tuple(A.core, A.drive, A.cb));
		if (ak != aborts.end()) {
			auto &q = ak->second;
			q.erase(std::remove(q.begin(), q.end(), cb), q.end());
			if (q.empty()) {
				aborts.erase(ak);
			}
		}
		// A-19: a CANCEL entry already called back is cancelled without a record: a final, never-announced, still quarantined IO of
		// this (core, drive, cb_arg): timed out and ended never read (tq), or re-appended by a reset walk with OUT (ra)
		// shortcut: such an IO stays a candidate until its read, its cid taken again or its drive's queues gone, so a second ABORT of
		// the name before then is not checked; upgrade if a face ever shows which CANCEL entries an ABORT ended.
		bool cbk = false;
		for (const auto &kv : io) {  // ABORT answers are rare: a scan (a kept IO may have lost its name in rk to a newer one)
			const Io &o = kv.second;
			cbk |= o.core == A.core && cba(o) == A.cb && o.st == Io::FINAL && (o.ra || o.tq) &&
			       gb(o.d.data(), FLD(DESC_DRIVE)) == A.drive;
		}
		bool none = A.cut == 0 && !cbk;
		if (!A.amb && (A.cut || none) && (cdw0 & 1) != (uint32_t)none) {
			rep.fail("S2", "ABORT answer cdw0 0x%x after %u ABORTED records for cb_arg 0x%llx", cdw0, A.cut,
				 (unsigned long long)A.cb);
		}
	}
	if (A.gi >= 0) {  // the walk is over; refused: there was none
		Gall &g = gall[A.drive][A.gi - gbase[A.drive]];
		g.end = dseq;
		g.form = st ? 0 : g.form;
	}
	answers++;
	ans.erase(a);  // settled; a second answer of the cookie is then an unknown record (S1 in plain())
	return true;
}

}  // namespace iau2
