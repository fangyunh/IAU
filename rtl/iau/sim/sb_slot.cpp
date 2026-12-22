// sb_slot.cpp: the scoreboard's IO and slot life: release, reuse, registration and queue life (see sb.h).
#include "sb.h"

#include <algorithm>
#include <cstring>

#include "coremem.h"

namespace iau2 {

// ---------------------------------------------------------------- bookkeeping
// The IO a record names: its (core, cb_arg, cb_idx); failing that the one IO of the core with that cb_arg, so a wrong cb_idx still
// fails S2 against it (with several, the record names none of them: S1). 0: none.
uint64_t Sb::find_io(int core, uint64_t cb, uint32_t ix) const
{
	auto e = rk.find({core, cb, ix});
	if (e != rk.end()) {
		return e->second;
	}
	auto it = rk.lower_bound({core, cb, 0});
	if (it == rk.end() || std::get<0>(it->first) != core || std::get<1>(it->first) != cb) {
		return 0;
	}
	uint64_t k = it->second;
	++it;
	return it != rk.end() && std::get<0>(it->first) == core && std::get<1>(it->first) == cb ? 0 : k;
}

bool Sb::expect(const Io &o, uint16_t cid, uint8_t out[64]) const
{
	uint32_t drive = (uint32_t)gb(o.d.data(), FLD(DESC_DRIVE));
	uint8_t pt[64];
	bool pass = gb(o.d.data(), FLD(DESC_OP)) == RTL_OP_PASSTHRU;
	if (drive >= dr.size() || (pass && mem == nullptr)) {
		return false;
	}
	if (pass) {
		mem->rd(gb(o.d.data(), FLD(DESC_BUF)), pt, 64);
	}
	return encode_cmd(o.d, dr[drive], cid, pass ? pt : nullptr, out);
}

Sb::Key Sb::key_of(uint32_t drive, const uint8_t c[64]) const
{
	return Key{drive, gb(c, FLD(NVC_OPC)) | gb(c, FLD(NVC_NSID)) << 32, gb(c, FLD(NVC_CDW10)) | gb(c, FLD(NVC_CDW11)) << 32,
		   gb(c, FLD(NVC_PRP1))};
}

void Sb::index(uint64_t cb, const Io &o)
{
	uint8_t e[64];
	if (expect(o, 0, e)) {
		idx[key_of((uint32_t)gb(o.d.data(), FLD(DESC_DRIVE)), e)].push_back(cb);
	}
}

void Sb::pt_lines(Io &o, bool on)
{
	if (o.ptl == on || (on && gb(o.d.data(), FLD(DESC_OP)) != RTL_OP_PASSTHRU)) {
		return;
	}
	o.ptl = on;
	uint64_t a = gb(o.d.data(), FLD(DESC_BUF));
	for (uint64_t l : {a >> 6, (a + 63) >> 6}) {
		if (on) {
			ptl[l]++;
		} else if (--ptl[l] <= 0) {
			ptl.erase(l);
		}
		if ((a >> 6) == ((a + 63) >> 6)) {
			break;
		}
	}
}

// B-098: the IO's last completion was a success and nothing else is pending for it, so its staged record may still wait for the
// memory face (write back-pressure, or HOLD_CYC) while the slot carries a new command. After a notice: every notice answered, and
// a GIVEUP sent (its final record staged, then the free) or a completion since the last notice (after an ERROR the slot is parked
// until its RETRY resends, so that completion is the resend's; an error one only as B-097's late final record, the slot freed by
// the decision).
bool Sb::staged_ok(const Io &o) const
{
	if (o.st != Io::ADMIT || o.at || o.pend != 0 || o.orphan || o.cpl.empty()) {
		return false;
	}
	return o.notices == 0 ? !is_err(o.cpl.back().first) : o.gave_up || (o.cpl.size() > o.nc && !is_err(o.cpl.back().first)) || late(o);
}

// B-097: a completion after the last notice while the slot was NOTICE and OUT with no decision taken ends in a plain final record
// of any status: after a TIMEOUT, or after an ERROR whose parked slot a reset-form RETRY_ALL re-appended (B-129). With the RETRY
// taken before the completion (dec), or after an ERROR and an accepted RETRY, the error is a new ERROR notice (B-123, B-098).
// shortcut: from the RETRY's write until FETCHED passes its line, whether intake took it before the completion is not on the faces,
// so both a plain final and an ERROR notice pass; upgrade if a face ever shows the decision's intake.
bool Sb::late(const Io &o) const { return o.notices > 0 && o.cpl.size() > o.nc && (!o.last_err || o.wo) && !o.dec; }

// The RETRY answering its last notice was accepted: written, no BUSY, FETCHED past its line (D-042); an orphan's view is frozen
// at detached() (no record after det, B-113)
bool Sb::retry_taken(const Io &o) const { return o.rt && (o.orphan ? o.rs_acc : cs[o.core].fetched > o.rs_ln); }

// B-131 / B-098 / B-096: a slot of a detaching core leaves without a record only as NOTICE without OUT at the walk (ERROR-parked,
// no accepted RETRY) or at a completion; a reset walk ends a quarantined one after its drive's queues were deleted (B-129). Never
// with a command announced and not read, or an accepted RETRY's resend pending: accepted only once FETCHED passed the RETRY's
// line with no BUSY (D-042), as its BUSY may be dropped at det (B-113).
bool Sb::freeable(const Io &o) const
{
	bool acc = o.rs && (o.rs_acc || retry_taken(o));
	return !o.at && !acc && !o.ra && (o.cdone || o.qdel);
}

bool Sb::released(const Io &o) const
{
	return (o.st == Io::FINAL || (o.orphan && (o.st != Io::ADMIT || freeable(o)))) && !o.at && (o.pend == 0 || o.orphan) &&
	       !o.ghost && !o.rs && !o.ra && !o.tq;
}

// evid: released by the final record just read, so the tile freed the slot when it staged it (B-098, B-124, B-125)
void Sb::try_release(uint64_t cb, bool evid)
{
	auto it = io.find(cb);
	if (it == io.end() || !released(it->second)) {
		return;
	}
	Io &o = it->second;
	if (o.cid >= 0 && slot[o.cid] == cb) {
		slot[o.cid] = 0;
	}
	// it held, or may have held, a slot (an orphan the drive read holds one to its completion: T23, exh E6)
	if (o.adm || (o.orphan && (o.st == Io::PEND || o.st == Io::ADMIT))) {
		rel_n[o.core]++;
		rel_all++;
		if (evid && !o.tmo && !o.orphan) {  // a timed-out slot may stay out of use (OUT) past its final record
			young.push_back({rep.now, o.core});
		}
	}
	pt_lines(o, false);
	auto r = rk.find(rkey(o));
	if (r != rk.end() && r->second == cb) {
		rk.erase(r);
	}
	io.erase(it);
}

// A PEND orphan of drive d (its core detached, its command never read) leaves with the drive's queue delete or reset: the SSD never
// reads it, so it would hold forever (S4 scan), never count a release, and its idx entry could take a later identical command.
void Sb::drop_pend_orphans(uint32_t d)
{
	std::vector<uint64_t> v;
	for (auto &kv : io) {
		if (kv.second.orphan && kv.second.st == Io::PEND && gb(kv.second.d.data(), FLD(DESC_DRIVE)) == d) {
			v.push_back(kv.first);
		}
	}
	std::sort(v.begin(), v.end());
	for (uint64_t cb : v) {
		try_release(cb);
	}
}

void Sb::bind(uint64_t cb, Io &o, uint32_t cid)
{
	uint64_t prev = slot[cid];
	auto it = prev && prev != cb ? io.find(prev) : io.end();
	// B-098 (spec 3d steps 4-7): a successful completion stages its record in the record writer and frees the slot at once, so the
	// slot may carry a new command while that record still waits for the memory face (write back-pressure). Only a slot whose last
	// completion was a success, with no exception or decision pending, may be reused before its record is seen (S1 and S8 still
	// require the record to come); an error completion parks the slot, so its reuse stays a failure.
	// B-098 / B-131: from its core's DETACH execution on, a slot may be freed without a record (freeable()); the IO becomes an
	// orphan only once REGISTERED reads 0 (detached())
	// B-130 / B-132: after a dead-form final or a SHUTDOWN ABORTED, an IO kept for a read that may follow (ghost, rs) is not at a drive:
	// whether its command or resend was announced is not on the faces, so the tile may free its slot by the decision; one re-appended
	// with OUT (ra) and given up is quarantined, and an ABORT frees it while unannounced (A-19)
	const Io *q = it != io.end() ? &it->second : nullptr;
	bool staged = q && (staged_ok(*q) || (q->dex && freeable(*q)) || (q->st == Io::FINAL && (q->ghost || q->rs || q->ra || q->tq) && !q->at));
	if (it != io.end() && !released(it->second) && !staged) {
		const Io &p = it->second;
		if (p.at && p.st != Io::FINAL && !p.orphan) {
			rep.fail("S3", "cid %u given to IO 0x%llx while IO 0x%llx's command with it is at the drive", cid,
				 (unsigned long long)cba(o), (unsigned long long)cba(p));
		} else {
			rep.fail("S4", "slot %u reused for IO 0x%llx before IO 0x%llx was released (%s; state %d, notices %u, timeouts %u, "
				 "completions %zu, last status 0x%x, resend %d, ghost %d, gave up %d, detach %d, done %d, qdel %d, orphan %d)", cid,
				 (unsigned long long)cba(o), (unsigned long long)cba(p),
				 p.at ? "quarantined: may still be at its drive" : p.pend ? "decision pending" : p.st == Io::FINAL ? "a read may follow" : "no final record",
				 (int)p.st, p.notices, p.timeouts, p.cpl.size(), p.cpl.empty() ? 0 : p.cpl.back().first, p.rs, p.ghost, p.gave_up,
				 p.dex, p.cdone, p.qdel, p.orphan);
		}
	}
	if (it != io.end() && ((it->second.orphan && it->second.st == Io::PEND && !it->second.at) || it->second.tq)) {
		it->second.tq = false;  // its slot is taken again (tq: an A-19 ABORT or a reset walk ended the quarantine)
		try_release(prev);
	}
	slot[cid] = cb;
	o.cid = (int)cid;
}

// the drive read the IO's command: nothing announced of it is left, its completion is still to come
void Sb::on_read(Io &o) { o.ghost = o.rs = o.ra = o.tq = o.cdone = o.qdel = false; }

// its final record (plain or ABORTED); keep: a dead-form final or a SHUTDOWN ABORTED, after which an announced command (ghost, never
// read) or resend (rs) may still be read (B-130, B-132)
void Sb::on_final(Io &o, bool keep)
{
	o.ghost = keep && o.st == Io::PEND;
	o.rs = o.rs && keep;
	o.adm = true;
	o.st = Io::FINAL;
	finals++;
}

// ---------------------------------------------------------------- registration, queues
void Sb::reg(int core, uint64_t desc_base, uint64_t rec_base)
{
	CoreSt &s = cs[core];
	s = CoreSt{};
	s.on = true;
	s.desc_line = desc_base >> 6;
	s.rec_line = rec_base >> 6;
	s.ring.assign(2 * b.desc_lines, {~0ull, Desc{}});
	for (QSt &q : qs) {
		q.last.erase(core);  // ring positions start again with a new registration (S6 order is per registration)
	}
}

void Sb::detached(int core)
{
	cs[core].on = false;
	cs[core].gone = true;
	std::vector<uint64_t> mine;
	for (auto &kv : io) {
		if (kv.second.core == core) {
			kv.second.rs_acc = kv.second.rs_acc || retry_taken(kv.second);  // its records are over: frozen
			kv.second.orphan = true;
			// A PEND orphan (descriptor written, command not read yet) may be an appended IO the drive still reads (D-022: orphans run to
			// their completion; B-131 quarantines them): it stays until its command is matched and completed. One whose descriptor the
			// DETACH discarded is never read and stays, which finish() ignores for orphans.
			if (kv.second.st != Io::PEND) {
				mine.push_back(kv.first);
			}
		}
	}
	std::sort(mine.begin(), mine.end());  // hash order is not portable
	for (uint64_t cb : mine) {
		try_release(cb);
	}
}

void Sb::tile_reset()
{
	for (const auto &kv : io) {  // an IO left now has no record to come (the faces are quiet before a reset)
		const Io &o = kv.second;
		if (!o.orphan && o.st != Io::FINAL) {
			rep.fail("S1", "IO 0x%llx of core %d still in flight at the tile reset", (unsigned long long)cba(o), o.core);
		}
	}
	for (const auto &kv : ans) {
		rep.fail("S1", "op 0x%x of core %d (cookie 0x%llx) not answered before the tile reset", kv.second.op, kv.second.core,
			 (unsigned long long)kv.first);
	}
	io.clear();
	rk.clear();
	ans.clear();
	idx.clear();
	std::fill(slot.begin(), slot.end(), 0);
	cs.assign(cs.size(), CoreSt{});
	qs.assign(qs.size(), QSt{});
	tags.clear();
	ptl.clear();
	aborts.clear();
	for (size_t d = 0; d < gall.size(); d++) {
		gall[d].clear();
		gbase[d] = 0;
	}
	ds.assign(ds.size(), DrSt{});
	shut_st.clear();
	young.clear();
	std::fill(rel_n.begin(), rel_n.end(), 0);
	std::fill(mat_n.begin(), mat_n.end(), 0);
	rel_all = mat_all = 0;
	std::fill(app.begin(), app.end(), 0);
	std::fill(strays.begin(), strays.end(), 0);
	life = false;
}

void Sb::detach_exec(int core)
{
	cs[core].det = true;
	cs[core].det_w = DET_WRITES;
	for (auto &kv : io) {
		kv.second.dex |= kv.second.core == core;
	}
}

void Sb::queue_created(int q)
{
	qs[q] = QSt{};
	qs[q].on = true;
}

void Sb::queue_deleted(int q)
{
	life = true;
	qs[q].on = false;
	if (q / b.qpd < ds.size()) {
		ds[q / b.qpd].del = true;
	}
	uint32_t d = (uint32_t)q / b.qpd;
	std::vector<uint64_t> lost;
	for (auto &kv : io) {
		Io &o = kv.second;
		if (o.at && o.q == q) {
			o.at = false;
		}
		if (!o.at && gb(o.d.data(), FLD(DESC_DRIVE)) == d) {
			o.qdel = true;  // its command at the drive or announced is gone (a quarantined orphan's slot is ended by a reset walk)
			lost.push_back(kv.first);
		}
	}
	qs[q].at = 0;
	std::sort(lost.begin(), lost.end());
	for (uint64_t cb : lost) {
		try_release(cb);
	}
	if (q / b.qpd < ds.size()) {
		drop_pend_orphans(q / b.qpd);
	}
	bool any = false;
	for (uint32_t y = d * b.qpd; y < (d + 1) * b.qpd && y < b.nq; y++) {
		any |= qs[y].on;
	}
	if (!any) {  // the drive's queues are gone: its ghosts and pending resends are never read now
		std::vector<uint64_t> g;
		for (auto &kv : io) {
			if ((kv.second.ghost || kv.second.rs || kv.second.ra || kv.second.tq) && gb(kv.second.d.data(), FLD(DESC_DRIVE)) == d) {
				kv.second.ghost = kv.second.rs = kv.second.ra = kv.second.tq = false;
				g.push_back(kv.first);
			}
		}
		std::sort(g.begin(), g.end());
		for (uint64_t cb : g) {
			try_release(cb);
		}
	}
}

}  // namespace iau2
