// sb.cpp: the scoreboard's faces: what the cores, the memory face and the drive face carried (see sb.h; sb_cmd.cpp, sb_slot.cpp,
// sb_ctl.cpp hold the rest).
#include "sb.h"

#include <algorithm>
#include <cstring>

#include "coremem.h"

namespace iau2 {

static const uint64_t BE_B = ((1ull << (RTL_REC_BITS / 8 - RTL_REC_OFF_CDW0)) - 1) << RTL_REC_OFF_CDW0;  // A-11
static const uint64_t BE_A = ~BE_B;

// ---------------------------------------------------------------- construction, ring lookup
Sb::Sb(const Build &b_, Report &rep_, const std::vector<DriveCfg> &dr_, const CoreMem *mem_)
	: b(b_), rep(rep_), dr(dr_), mem(mem_), slot(b_.slots, 0), cs(b_.cores), qs(b_.nq), gall(dr_.size()), gbase(dr_.size()), ds(dr_.size()),
	  rel_n(b_.cores), mat_n(b_.cores), app(dr_.size()), strays(dr_.size())
{
}

int Sb::desc_core(uint64_t line) const
{
	for (size_t c = 0; c < cs.size(); c++) {
		if (cs[c].on && line >= cs[c].desc_line && line < cs[c].desc_line + b.desc_lines) {
			return (int)c;
		}
	}
	return -1;
}

int Sb::rec_core(uint64_t line) const
{
	for (size_t c = 0; c < cs.size(); c++) {
		if (cs[c].on && line >= cs[c].rec_line && line < cs[c].rec_line + b.rec_lines) {
			return (int)c;
		}
	}
	return -1;
}

// ---------------------------------------------------------------- core side
void Sb::desc(int core, uint64_t pos, const Desc &d)
{
	CoreSt &s = cs[core];
	s.ring[pos % (2 * b.desc_lines)] = {pos, d};
	const uint8_t *x = d.data();
	uint32_t op = (uint32_t)gb(x, FLD(DESC_OP)), drive = (uint32_t)gb(x, FLD(DESC_DRIVE));
	uint16_t status = (uint16_t)gb(x, FLD(DESC_COUNT));
	uint64_t cb = gb(x, FLD(DESC_CB_ARG)), buf = gb(x, FLD(DESC_BUF));
	dseq++;
	if (op == RTL_OP_NONE) {
		return;
	}
	if (op == RTL_OP_RETRY || op == RTL_OP_GIVEUP) {  // the core's decision on its notice of the slot in lba
		uint64_t sl = gb(x, FLD(DESC_LBA)), ow = sl < b.slots ? slot[sl] : 0;
		auto it = ow ? io.find(ow) : io.end();
		if (it != io.end() && it->second.core == core && it->second.pend > 0) {
			Io &o = it->second;
			o.pend--;
			uint32_t od = (uint32_t)gb(o.d.data(), FLD(DESC_DRIVE));
			if (op == RTL_OP_RETRY && od < app.size()) {
				app[od]++;  // may be appended again
			}
			// RETRY of a slot still parked by its ERROR notice resends (of a timed-out one never, D-038; a reset walk's resend
			// that completed since, or a final record, leaves nothing to resend)
			if (op == RTL_OP_RETRY) {
				o.rt = true;
				o.rs_ln = pos / (RTL_LINE_W / RTL_DESC_BITS);
			}
			if (op == RTL_OP_RETRY && o.last_err && o.st != Io::FINAL && o.cpl.size() == o.nc) {
				o.rs = true;
				o.rs_acc = false;
			}
			if (op == RTL_OP_GIVEUP) {
				o.gave_up = true;
				o.gu_st = status;
				o.gu_cdw0 = (uint32_t)buf;
			}
			try_release(ow);
		}
		return;
	}
	if (op > RTL_OP_GIVEUP && op <= RTL_OP_SHUTDOWN) {
		Ans A{core, (uint8_t)op, (uint8_t)gb(x, FLD(DESC_CB_IDX)), drive, false};
		A.cb = cb;
		A.att = drive < dr.size() && dr[drive].attached;
		life |= op != RTL_OP_ABORT && op != RTL_OP_DETACH;
		if (op == RTL_OP_ABORT) {
			aborts[std::make_tuple(core, drive, cb)].push_back(buf);
		} else if (op == RTL_OP_DRIVE_DOWN && A.att) {
			ds[drive].down |= 1ull << core;
		} else if (op == RTL_OP_DRIVE_GIVEUP_ALL) {
			uint8_t f = form_of(core, drive);
			if (f) {
				A.gi = (int)(gbase[drive] + gall[drive].size());
				gall[drive].push_back({status, f, ~0ull});
				prune_gall(drive);
			}
		} else if (op == RTL_OP_SHUTDOWN) {
			shut_st.insert(status);
		} else if (op == RTL_OP_DRIVE_RETRY_ALL) {
			uint8_t f = form_of(core, drive);
			for (auto &kv : io) {  // a reset walk re-appends in slot order (B-129)
				Io &o = kv.second;
				if (f && gb(o.d.data(), FLD(DESC_DRIVE)) == drive) {
					o.reapp = true;
					// NOTICE kept, OUT set: the resend's completion takes B-097's path; a RETRY taken before ran first (B-122, B-123)
					o.wo |= (f & F_RESET) && o.last_err && !retry_taken(o);
					// its notice unanswered (or a GIVEUP not yet final): NOTICE kept, OUT set, so the resend may be read after the
					// decision too (c_guq), or an ABORT ends it unannounced (c_abw, c_abq; A-19)
					o.ra |= (f & F_RESET) && o.st != Io::FINAL && !o.orphan && (o.pend > 0 || o.gave_up) && !retry_taken(o);
					// cdone / qdel stay: the walk ends a CB slot (B-129), and its order with a DETACH walk is not on the faces
				}
			}
		}
		if (op != RTL_OP_DETACH) {
			ans[buf] = A;
		}
		return;
	}
	// an IO descriptor, or an invalid op that intake must refuse; (core, cb_arg, cb_idx) names it in its records. An IO whose final
	// record was read (or an orphan) gets none any more: a new IO may take its name, it keeps its key until released
	const uint32_t ix = (uint32_t)gb(x, FLD(DESC_CB_IDX));
	auto r = rk.find({core, cb, ix});
	auto it = r != rk.end() ? io.find(r->second) : io.end();
	if (it != io.end() && it->second.st != Io::REFUSED && it->second.st != Io::FINAL && !it->second.orphan) {
		rep.fail("S1", "core %d position %llu: a descriptor of IO 0x%llx cb_idx %u, which is already in flight", core,
			 (unsigned long long)pos, (unsigned long long)cb, ix);
		return;
	}
	const uint64_t key = it != io.end() && it->second.st == Io::REFUSED ? it->first : ++nio;
	rk[{core, cb, ix}] = key;
	Io &o = io[key];
	o = Io{};  // a BUSY-refused IO sent again starts afresh (nothing of the refused try carries over)
	o.d = d;
	o.core = core;
	o.pos = pos;
	o.seq = dseq;
	o.st = Io::PEND;
	if (op >= RTL_OP_READ && op <= RTL_OP_PASSTHRU && drive < app.size()) {
		app[drive]++;
	}
	index(key, o);
	pt_lines(o, true);
}

void Sb::doorbell(int core, uint64_t value) { cs[core].db = value; }

void Sb::record(int core, uint64_t line, int i, const Rec &r, const Rec *x)
{
	CoreSt &s = cs[core];
	uint32_t f = (uint32_t)gb(r.data(), FLD(REC_FLAGS));
	if (f & RTL_RF_FETCHED) {
		uint32_t n = (uint32_t)gb(r.data(), FLD(REC_CDW0));
		if (n < s.fetched) {
			rep.fail("S5", "core %d record line %llu.%d: FETCHED %u after %u", core, (unsigned long long)line, i, n,
				 s.fetched);
		}
		if (n > s.answered) {
			rep.fail("S5", "core %d record line %llu.%d: FETCHED %u ahead of the %llu descriptor lines answered", core,
				 (unsigned long long)line, i, n, (unsigned long long)s.answered);
		}
		s.fetched = std::max(s.fetched, n);
		s.snap.erase(s.snap.begin(), s.snap.lower_bound(s.fetched));  // no BUSY of a line below it comes (D-042)
	} else if (!(f & RTL_RF_EXC)) {
		plain(core, r);
		if (sbtest == 1) {  // --sbtest S1: the first real final record seen twice
			sbtest = 0;
			plain(core, r);
		}
	} else if (x == nullptr) {
		rep.fail("S5", "core %d record line %llu: an exception in its last position", core, (unsigned long long)line);
	} else {
		exc(core, r, *x);
	}
}

void Sb::plain(int core, const Rec &r)
{
	rep.checked("S1");
	rep.checked("S2");
	uint64_t cb = gb(r.data(), FLD(REC_CB_ARG));
	uint32_t cdw0 = (uint32_t)gb(r.data(), FLD(REC_CDW0));
	uint16_t st = (uint16_t)gb(r.data(), FLD(REC_STATUS));
	uint32_t ix = (uint32_t)gb(r.data(), FLD(REC_CB_IDX));
	if (answer(core, r)) {
		return;
	}
	const uint64_t key = find_io(core, cb, ix);
	auto it = key ? io.find(key) : io.end();
	if (it == io.end()) {
		rep.fail("S1", "core %d: a record for cb_arg 0x%llx cb_idx %u, which no IO of the core in flight carries", core,
			 (unsigned long long)cb, ix);
		return;
	}
	if (sbtest == 2) {  // the drive's cdw0 as the core saw it, with a bit flipped
		cdw0 ^= 0x5A5A;
		sbtest = 0;
	}
	Io &o = it->second;
	if (o.core != core || o.st == Io::FINAL || o.st == Io::REFUSED || o.orphan) {
		rep.fail("S1", "IO 0x%llx of core %d: a final record on core %d %s", (unsigned long long)cb, o.core, core,
			 o.orphan ? "after its core detached (an orphan gets no record)" : o.st == Io::FINAL ? "after its final record"
			 : o.st == Io::REFUSED ? "while refused (BUSY)" : "");
		return;
	}
	uint32_t drive = (uint32_t)gb(o.d.data(), FLD(DESC_DRIVE));
	uint16_t bc = bad_cause(o.d, dr, mem);
	// the drive's last completion (an error one only as a late completion, never after its own ERROR notice, B-097, B-098); or
	// GIVEUP's; or a dead-form DRIVE_GIVEUP_ALL's status with cdw0 0 (B-130, D-039)
	bool last = !o.cpl.empty() && o.cpl.back().first == st && o.cpl.back().second == cdw0;
	bool err_ok = !is_err(st) || late(o);
	bool ok = (last && err_ok) || (o.gave_up && o.gu_st == st && o.gu_cdw0 == cdw0) || (cdw0 == 0 && gall_ok(drive, o, st, F_DEAD));
	if (bc || !ok || (st & 1) || ix != gb(o.d.data(), FLD(DESC_CB_IDX))) {
		rep.fail("S2", "IO 0x%llx: final status 0x%x cdw0 0x%x cb_idx %u; drive gave %s 0x%x 0x%x%s%s (notices %u, timeouts %u, "
			 "pending %d, completions %zu, at the last notice %u, re-appended %d)", (unsigned long long)cb,
			 st, cdw0, ix, o.cpl.empty() ? "none" : "last", o.cpl.empty() ? 0 : o.cpl.back().first,
			 o.cpl.empty() ? 0 : o.cpl.back().second, bc ? ", and the descriptor is bad" : "",
			 last && !err_ok ? ", an error without its ERROR notice (B-098)" : "", o.notices, o.timeouts, o.pend, o.cpl.size(),
			 o.nc, o.reapp);
	}
	// B-130: after a dead-form final record the drive (dead to the IAU, its queues not deleted yet) may still read an announced
	// command of the IO, its slot quarantined meanwhile: the first one if it was never read (ghost), a pending resend (rs)
	on_final(o, cdw0 == 0 && gall_ok(drive, o, st, F_DEAD));
	o.tq = o.tmo && o.ncmd == 0;  // A-19: its slot stays quarantined in a never-announced CANCEL entry
	try_release(key, true);
}

void Sb::exc(int core, const Rec &r, const Rec &x)
{
	rep.checked("S1");
	rep.checked("S2");
	uint64_t cb = gb(r.data(), FLD(REC_CB_ARG));
	uint32_t cdw0 = (uint32_t)gb(r.data(), FLD(REC_CDW0)), ix = (uint32_t)gb(r.data(), FLD(REC_CB_IDX));
	uint16_t st = (uint16_t)gb(r.data(), FLD(REC_STATUS));
	uint32_t kind = (uint32_t)gb(x.data(), FLD(EXC_KIND)), xs = (uint32_t)gb(x.data(), FLD(EXC_SLOT));
	uint32_t xd = (uint32_t)gb(x.data(), FLD(EXC_DRIVE)), xn = (uint32_t)gb(x.data(), FLD(EXC_NOTICES));
	uint32_t xh = (uint32_t)gb(x.data(), FLD(EXC_HALF)), xl = (uint32_t)gb(x.data(), FLD(EXC_LINE));
	uint32_t xt = (uint32_t)gb(x.data(), FLD(EXC_TIMEOUTS));
	if (st & 1) {
		rep.fail("S2", "core %d: exception kind %u with the phase bit set in status 0x%x", core, kind, st);
	}
	if (kind == RTL_X_BUSY) {
		CoreSt &s = cs[core];
		uint64_t p = (uint64_t)xl * 2 + xh;
		if (s.fetched > xl) {
			rep.fail("S5", "core %d: BUSY of line %u after FETCHED %u covered it (D-042)", core, xl, s.fetched);
		}
		const auto &e = s.ring[p % (2 * b.desc_lines)];
		if (xh > 1 || e.first != p) {
			rep.fail("S2", "core %d: BUSY names line %u half %u, a position with no descriptor", core, xl, xh);
			return;
		}
		const uint8_t *d = e.second.data();
		uint32_t op = (uint32_t)gb(d, FLD(DESC_OP));
		if (cb != gb(d, FLD(DESC_CB_ARG)) || ix != gb(d, FLD(DESC_CB_IDX)) || xd != gb(d, FLD(DESC_DRIVE)) ||
		    (st != 0 && st != RTL_STATUS_NAMESPACE_NOT_READY) ||
		    xs != (op == RTL_OP_RETRY ? gb(d, FLD(DESC_LBA)) : RTL_EXC_SLOT_NONE)) {
			rep.fail("S2", "core %d: BUSY of position %llu (op 0x%x): cb_arg 0x%llx cb_idx %u drive %u status 0x%x slot 0x%x",
				 core, (unsigned long long)p, op, (unsigned long long)cb, ix, xd, st, xs);
		}
		busy++;
		if (op == RTL_OP_RETRY) {  // the RETRY goes again: the notice is unanswered until then
			auto it = xs < b.slots && slot[xs] ? io.find(slot[xs]) : io.end();
			if (it != io.end()) {
				it->second.pend++;
				it->second.rs = it->second.rt = false;  // refused (B-038): nothing resent, no decision taken
			}
			return;
		}
		const uint64_t key = find_io(core, cb, ix);
		auto it = key ? io.find(key) : io.end();
		if (it == io.end() || it->second.pos != p || it->second.st != Io::PEND) {
			rep.fail("S1", "core %d: BUSY for IO 0x%llx at position %llu, not its pending descriptor", core,
				 (unsigned long long)cb, (unsigned long long)p);
			return;
		}
		uint32_t dd = (uint32_t)gb(d, FLD(DESC_DRIVE));
		if (st == 0 && op >= RTL_OP_READ && op <= RTL_OP_DSM && !life && dd < dr.size() && dr[dd].attached) {
			cp6(core, key, p, xl, dd);
		}
		if (op >= RTL_OP_READ && op <= RTL_OP_PASSTHRU && dd < app.size()) {
			app[dd]--;
		}
		it->second.st = Io::REFUSED;
		pt_lines(it->second, false);
		return;
	}
	const uint64_t key = find_io(core, cb, ix);
	auto it = key ? io.find(key) : io.end();
	if (kind != RTL_X_BAD_DESC && kind != RTL_X_ERROR && kind != RTL_X_TIMEOUT && kind != RTL_X_ABORTED) {
		rep.fail("S2", "core %d: exception kind %u is never sent (LATE included, D-038)", core, kind);
		return;
	}
	if (it == io.end() || it->second.core != core || it->second.st == Io::FINAL || it->second.st == Io::REFUSED ||
	    it->second.orphan) {
		rep.fail("S1", "core %d: exception kind %u for cb_arg 0x%llx, %s", core, kind, (unsigned long long)cb,
			 it != io.end() && it->second.orphan ? "an orphan of its DETACH (no record)" : "no IO of it in flight");
		return;
	}
	Io &o = it->second;
	const uint8_t *d = o.d.data();
	if (kind == RTL_X_BAD_DESC) {
		uint16_t bc = bad_cause(o.d, dr, mem);
		if (o.st != Io::PEND || bc == 0 || st != bc || xs != RTL_EXC_SLOT_NONE || xd != gb(d, FLD(DESC_DRIVE)) ||
		    ix != gb(d, FLD(DESC_CB_IDX)) || xl != 0 || xh != 0) {  // line and half 0 (B-030)
			rep.fail("S2", "IO 0x%llx: BAD_DESC status 0x%x slot 0x%x line %u half %u, expected status 0x%x", (unsigned long long)cb,
				 st, xs, xl, xh, bc);
		}
		uint32_t op = (uint32_t)gb(d, FLD(DESC_OP)), dd = (uint32_t)gb(d, FLD(DESC_DRIVE));
		if (op >= RTL_OP_READ && op <= RTL_OP_PASSTHRU && dd < app.size()) {
			app[dd]--;
		}
		bad++;
		o.st = Io::FINAL;
		try_release(key);
		return;
	}
	if (o.cid < 0 && xs < b.slots) {
		bind(key, o, xs);
	} else if (o.cid < 0 || (uint32_t)o.cid != xs) {
		rep.fail("S2", "IO 0x%llx: exception kind %u names slot 0x%x, its command used cid %d", (unsigned long long)cb, kind,
			 xs, o.cid);
	}
	uint32_t drive = (uint32_t)gb(d, FLD(DESC_DRIVE));
	if (xd != drive || ix != gb(d, FLD(DESC_CB_IDX))) {
		rep.fail("S2", "IO 0x%llx: exception kind %u drive %u cb_idx %u", (unsigned long long)cb, kind, xd, ix);
	}
	if (kind == RTL_X_ABORTED) {
		// ABORT ends only this core's IOs with that cb_arg in the drive's unannounced tail (B-040): not one the drive read and has
		// not completed, nor one parked by its ERROR notice with no RETRY sent unless a reset walk re-appended it (ra, B-129);
		// SHUTDOWN and a reset-form DRIVE_GIVEUP_ALL end announced IOs too, the latter only those in flight at its walk (B-129, B-132)
		auto k = aborts.find(std::make_tuple(o.core, drive, cb));
		bool by_abort = k != aborts.end() && !k->second.empty() && st == RTL_STATUS_ABORTED_BY_REQUEST && !o.at &&
				!(o.pend && o.last_err && !o.ra);
		bool by_other = shut_st.count(st) || gall_ok(drive, o, st, F_RESET);
		if (!by_abort && !by_other) {
			rep.fail("S2", "IO 0x%llx: ABORTED status 0x%x matches no pending ABORT (of an unannounced IO), DRIVE_GIVEUP_ALL "
				 "walk or SHUTDOWN%s", (unsigned long long)cb, st, o.at ? "; the drive holds its command" : "");
		}
		if (by_abort) {
			Ans &A = ans[k->second.front()];
			A.cut++;
			A.amb |= by_other;
		}
		on_final(o, shut_st.count(st) && !by_abort);  // B-132: as a dead-form final (plain()): an announced command may still be read
		o.ra = o.ra && !by_abort;                      // B-040: the compaction took it out of its queue
		pt_lines(o, false);
		try_release(key, true);
		return;
	}
	uint32_t wn = std::min(o.notices + 1, 255u), wt = std::min(o.timeouts + (kind == RTL_X_TIMEOUT), 255u);
	if (kind == RTL_X_ERROR && o.notices > 0 && !o.last_err && o.pend > 0) {  // B-097: NOTICE and OUT, no decision written
		rep.fail("S2", "IO 0x%llx: an ERROR notice for a completion while its TIMEOUT notice is unanswered (B-097: a final plain record)",
			 (unsigned long long)cb);
	}
	bool cpl_ok = kind != RTL_X_ERROR || (!o.cpl.empty() && o.cpl.back().first == st && o.cpl.back().second == cdw0 &&
					    is_err(st) && o.en != o.cpl.size());  // one notice per error completion
	if (xn != wn || xt != wt || !cpl_ok) {
		rep.fail("S2", "IO 0x%llx: notice kind %u notices %u timeouts %u status 0x%x cdw0 0x%x; expected %u %u%s",
			 (unsigned long long)cb, kind, xn, xt, st, cdw0, wn, wt, cpl_ok ? "" : " and the drive's status");
	}
	o.notices++;
	o.timeouts += kind == RTL_X_TIMEOUT;
	o.en = kind == RTL_X_ERROR ? (uint32_t)o.cpl.size() : o.en;
	o.nc = (uint32_t)o.cpl.size();
	o.last_err = kind == RTL_X_ERROR;
	o.rs_acc |= o.rs;  // a notice with its resend pending: that RETRY ran (B-122, B-119 needs PARKED cleared), so it was accepted
	o.rt = o.wo = false;
	o.tmo |= kind == RTL_X_TIMEOUT;
	o.adm = true;
	o.pend++;
	o.st = Io::ADMIT;
	notices++;
	pt_lines(o, false);
}

// ---------------------------------------------------------------- memory face
void Sb::mem_read(uint64_t line, int tag)
{
	if (tag >= RTL_MTAG_PT) {
		if (!ptl.count(line)) {
			rep.fail("S7", "pass-through read (tag %d) of line 0x%llx, which no pending pass-through descriptor names", tag,
				 (unsigned long long)line);
		}
		return;
	}
	int c = desc_core(line);
	if (c < 0) {
		rep.fail("S7", "descriptor fetch (tag %d) of line 0x%llx outside every descriptor ring", tag, (unsigned long long)line);
		return;
	}
	CoreSt &s = cs[c];
	if (line - s.desc_line != s.fetch_next % b.desc_lines || s.fetch_next >= s.db / 2) {
		rep.fail("S5", "core %d: fetch of ring line %llu; next in order is line %llu (ring %llu), doorbell %llu", c,
			 (unsigned long long)(line - s.desc_line), (unsigned long long)s.fetch_next,
			 (unsigned long long)(s.fetch_next % b.desc_lines), (unsigned long long)s.db);
	}
	tags[tag] = {c, s.fetch_next++};
}

void Sb::mem_answer(uint64_t, int tag, bool err)
{
	auto t = tags.find(tag);
	if (tag >= RTL_MTAG_PT || t == tags.end()) {
		return;
	}
	int c = t->second.first;
	CoreSt &s = cs[c];
	uint64_t n = t->second.second;
	tags.erase(t);
	if (err) {  // the line never counts as fetched (the core is dropped, A-08)
		return;
	}
	s.ans_ahead.insert(n);
	while (s.ans_ahead.erase(s.answered)) {
		s.snap[s.answered++] = snapshot(c);
	}
}

void Sb::mem_write(uint64_t line, const Line &d, uint64_t be)
{
	rep.checked("S7");
	int c = rec_core(line);
	if ((sbtest == 5 || sbtest == 7) && c >= 0) {  // the first real record line write, corrupted, then as it was
		int k = sbtest;
		sbtest = 0;
		mem_write(k == 7 ? 1 : line, d, k == 5 ? ~be : be);
	}
	if (c < 0) {
		rep.fail("S7", "line write 0x%llx (mask 0x%llx) outside every registered record ring", (unsigned long long)line,
			 (unsigned long long)be);
		return;
	}
	rep.checked("S5");
	CoreSt &s = cs[c];
	if (s.det && s.det_w == 0) {  // B-113: no line picked after det; the ones picked before still leave (at most DET_WRITES)
		rep.fail("S1", "core %d: record line %llu written after its DETACH executed (its IOs are orphans: no record)", c,
			 (unsigned long long)s.rec_next);
		return;
	}
	s.det_w -= s.det ? 1 : 0;
	if (line - s.rec_line != s.rec_next % b.rec_lines) {
		rep.fail("S5", "core %d: record ring line %llu written; next in order is %llu", c,
			 (unsigned long long)(line - s.rec_line), (unsigned long long)(s.rec_next % b.rec_lines));
		return;
	}
	if (be != (s.rec_b ? BE_B : BE_A)) {
		rep.fail("S5", "core %d record line %llu: mask 0x%llx where write %c belongs (A-11)", c, (unsigned long long)s.rec_next,
			 (unsigned long long)be, s.rec_b ? 'B' : 'A');
		return;
	}
	if (!s.rec_b) {
		s.rec_a = d;
		s.rec_b = true;
		return;
	}
	Line l = s.rec_a;
	for (int k = 0; k < 64; k++) {
		if (BE_B >> k & 1) {
			l[k] = d[k];
		}
	}
	uint32_t lap = (s.rec_next / b.rec_lines) & 1;
	for (int i = 0; i < 4; i++) {
		const uint8_t *p = l.data() + 16 * i;
		uint32_t f = (uint32_t)gb(p, FLD(REC_FLAGS));
		if (!(f & RTL_RF_VALID)) {
			for (int k = 0; k < 16; k++) {
				if (p[k]) {
					rep.fail("S5", "core %d record line %llu: position %d not staged but not zero", c,
						 (unsigned long long)s.rec_next, i);
					break;
				}
			}
			continue;
		}
		if (((f & RTL_RF_LAP) != 0) != (lap != 0)) {
			rep.fail("S5", "core %d record line %llu position %d: LAP %u on lap parity %u", c, (unsigned long long)s.rec_next, i,
				 (f & RTL_RF_LAP) != 0, lap);
		}
		if ((f & RTL_RF_EXC) && i++ == 3) {
			rep.fail("S5", "core %d record line %llu: an exception straddles the line", c, (unsigned long long)s.rec_next);
		}
	}
	s.rec_next++;
	s.rec_b = false;
}

// ---------------------------------------------------------------- drive face
void Sb::cmd(int q, uint32_t pos, const uint8_t c[64])
{
	if (sbtest == 3 || sbtest == 4) {  // the first real command with its opcode (S3) or cid (S4) corrupted, then as it was
		uint8_t x[64];
		memcpy(x, c, 64);
		if (sbtest == 3) {
			pb(x, FLD(NVC_OPC), gb(c, FLD(NVC_OPC)) ^ 0x80);
		} else {
			pb(x, FLD(NVC_CID), 0xFFFF);
		}
		sbtest = 0;
		cmd(q, pos, x);
		cmds--;
		qs[q].rd--;
	}
	cmds++;
	QSt &s = qs[q];
	s.rd++;
	bool zero = true;
	for (int k = 0; k < 64; k++) {
		zero &= c[k] == 0;
	}
	if (zero) {
		rep.fail("S6", "queue %d position %u: read below the tail, no command there", q, pos);
		return;
	}
	uint32_t cid = (uint32_t)gb(c, FLD(NVC_CID)), d = (uint32_t)q / b.qpd;
	rep.checked("S3");
	rep.checked("S4");
	if (cid >= b.slots) {
		rep.fail("S4", "queue %d position %u: cid %u beyond %u slots", q, pos, cid, b.slots);
		return;
	}
	uint8_t e[64];
	auto ow = slot[cid] ? io.find(slot[cid]) : io.end();
	if (ow != io.end() && expect(ow->second, (uint16_t)cid, e) && memcmp(e, c, 64) == 0) {  // a resend of the holder
		Io &o = ow->second;
		// tq (T23, exh E3): timed out before the drive read it, given up: quarantined with OUT (B-124), its announced command may
		// still be read, and its late completion frees it (B-136)
		if (o.at || (o.st == Io::FINAL && !o.ghost && !o.rs && !o.ra && !o.tq)) {
			rep.fail("S3", "queue %d: cid %u sent again while IO 0x%llx %s", q, cid, (unsigned long long)cba(o),
				 o.at ? "is still at the drive" : "has ended");
		}
		on_read(o);  // a ghost's, a RETRY's, a reset walk's or a tq announced command: read now, its completion releases it
		if (!o.at) {
			o.at = true;
			s.at++;
		}
		o.q = q;
		o.ncmd++;
		return;
	}
	uint64_t cb = 0;
	auto ix = idx.find(key_of(d, c));
	if (ix != idx.end()) {
		auto &dq = ix->second;
		for (auto it = dq.begin(); it != dq.end();) {
			auto o = io.find(*it);
			if (o == io.end() || (o->second.st != Io::PEND && !o->second.ghost)) {
				it = dq.erase(it);
			} else if ((o->second.cid < 0 || o->second.cid == (int)cid) && expect(o->second, (uint16_t)cid, e) &&
				   memcmp(e, c, 64) == 0) {  // a SHUTDOWN ghost is bound to the slot its ABORTED named (B-132)
				cb = *it;
				dq.erase(it);
				break;
			} else {
				++it;
			}
		}
		if (dq.empty()) {
			idx.erase(ix);
		}
	}
	if (cb == 0) {
		char why[160] = "";  // an IO that would match in another state (diagnosis only: one scan per failure)
		for (const auto &kv : io) {
			if (expect(kv.second, (uint16_t)cid, e) && memcmp(e, c, 64) == 0) {
				const Io &o = kv.second;
				snprintf(why, sizeof why, "; IO 0x%llx matches in state %d (orphan %d ghost %d at %d cid %d commands %u)",
					 (unsigned long long)cba(o), (int)o.st, o.orphan, o.ghost, o.at, o.cid, o.ncmd);
				break;
			}
		}
		rep.fail("S3", "queue %d position %u: command opc 0x%llx cid %u matches no pending descriptor of drive %u%s", q, pos,
			 (unsigned long long)gb(c, FLD(NVC_OPC)), cid, d, why);
		return;
	}
	Io &o = io[cb];
	bind(cb, o, cid);
	o.st = o.ghost ? Io::FINAL : Io::ADMIT;  // a ghost keeps its final record; its completion releases it
	on_read(o);
	o.at = true;
	o.q = q;
	o.ncmd = 1;
	s.at++;
	pt_lines(o, false);
	if (o.reapp || o.orphan) {  // re-appended in slot order; or an orphan of an ended registration (positions of that life)
		return;
	}
	auto lp = s.last.find(o.core);
	if (lp != s.last.end() && o.pos <= lp->second) {
		rep.fail("S6", "queue %d: core %d's descriptor at position %llu reached the drive after its position %llu", q, o.core,
			 (unsigned long long)o.pos, (unsigned long long)lp->second);
	}
	s.last[o.core] = o.pos;
}

void Sb::cqe(int q, uint16_t cid, uint16_t status, uint32_t cdw0, int inj)
{
	QSt &s = qs[q];
	if (inj != 2) {
		s.cqw++;
	}
	if (inj == 1 && (uint32_t)q / b.qpd < strays.size()) {
		strays[q / b.qpd]++;
	}
	if (inj || cid >= b.slots || !slot[cid]) {
		return;
	}
	uint64_t cb = slot[cid];
	auto it = io.find(cb);
	if (it == io.end() || !it->second.at) {
		return;  // the SSD model completes only what it read
	}
	it->second.at = false;
	it->second.rs = false;  // the resend's completion
	it->second.dec = retry_taken(it->second);  // its RETRY taken before this completion (late())
	it->second.cdone = true;
	s.at--;
	it->second.cpl.push_back({(uint16_t)(status & ~1u), cdw0});
	try_release(cb);
}

void Sb::sq_db(int q, uint32_t tail)
{
	rep.checked("S6");
	if (sbtest == 6 && tail < b.pos) {  // the first real SQ tail, outside the queue, then as it was
		sbtest = 0;
		sq_db(q, b.pos);
	}
	QSt &s = qs[q];
	if (tail >= b.pos) {
		rep.fail("S6", "queue %d: SQ tail %u outside %u positions", q, tail, b.pos);
		return;
	}
	s.ann += (tail + b.pos - s.tail) % b.pos;
	s.tail = tail;
	if (s.ann - s.rd > b.pos - 1) {
		rep.fail("S6", "queue %d: SQ tail %u leaves %llu commands outstanding (at most %u)", q, tail,
			 (unsigned long long)(s.ann - s.rd), b.pos - 1);
	}
}

void Sb::cq_db(int q, uint32_t head)
{
	QSt &s = qs[q];
	if (head >= b.pos) {
		rep.fail("S6", "queue %d: CQ head %u outside %u positions", q, head, b.pos);
		return;
	}
	s.cqh += (head + b.pos - s.head) % b.pos;
	s.head = head;
	if (s.cqh > s.cqw) {
		rep.fail("S6", "queue %d: CQ head %u beyond the %llu entries written", q, head, (unsigned long long)s.cqw);
	}
}

// ---------------------------------------------------------------- end of test
void Sb::drain(bool idle, uint64_t waited, uint64_t bound, uint32_t quarantined)
{
	rep.checked("S8");
	drained = 0;
	if (!idle || waited > bound) {
		rep.fail("S8", "no drain to idle: %s after %llu cycles (bound %llu)", idle ? "idle too late" : "not idle",
			 (unsigned long long)waited, (unsigned long long)bound);
	} else if (quarantined) {
		rep.fail("S8", "idle with %u slots quarantined", quarantined);
	} else {
		drained = 1;
	}
}

void Sb::finish()
{
	if (drained == 0) {
		return;  // S8 already says why
	}
	for (const auto &kv : io) {
		const Io &o = kv.second;
		if (!o.orphan && o.st != Io::FINAL) {
			rep.fail("S1", "IO 0x%llx of core %d has no final record (%s)", (unsigned long long)cba(o), o.core,
				 o.st == Io::REFUSED ? "refused, never sent again" : o.st == Io::PEND ? "never answered" : "admitted");
		}
	}
	for (const auto &kv : ans) {
		if (!kv.second.got && !cs[kv.second.core].gone) {
			rep.fail("S1", "op 0x%x of core %d (cookie 0x%llx) never answered", kv.second.op, kv.second.core,
				 (unsigned long long)kv.first);
		}
	}
}

}  // namespace iau2
