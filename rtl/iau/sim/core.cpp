// core.cpp: see core.h.
#include "core.h"

#include <cstring>

#include "coremem.h"
#include "sb.h"

namespace iau2 {

// NVMe status field (base 4.6.1): phase bit 0, SC bits 8:1, SCT bits 11:9, DNR bit 15.
// SPDK nvme_completion_is_retry(): generic Namespace Not Ready or Format In Progress (SC 84h), path Internal Path
// Error (SCT 3, SC 0), each only without DNR; nothing else.
static const uint32_t NO_PAGE = 0xFFFF;  // an IO without a scratch page (ios value bits 31:16)
// an IO's name in ios: its cb_arg and cb_idx (bench cb_args use bits 0-53: (id + 1) << 48 with id < 32, a seq or a shared tag)
static uint64_t ikey(uint64_t cb, uint32_t ix) { return cb | (uint64_t)ix << 56; }

static bool retryable(uint16_t s)
{
	uint32_t sc = s >> 1 & 0xFF, sct = s >> 9 & 7;
	if (s >> 15 & 1) {
		return false;
	}
	return sct == 0 ? (sc == RTL_SC_NAMESPACE_NOT_READY || sc == 0x84) : (sct == 3 && sc == 0);
}

Core::Core(int id_, const Build &b_, std::vector<DriveCfg> &dr_, CoreMem &m, RegBus &bus_, Report &rep_, Sb *sb_)
	: id(id_), rng(0x1000 + (uint64_t)id_), desc_base(amap::CORE_BASE + (uint64_t)id_ * amap::CORE_STRIDE),
	  rec_base(desc_base + amap::REC_OFF), scr_base(desc_base + amap::SCR_OFF),
	  blk(RTL_REG_CORE_BASE + (uint32_t)id_ * RTL_REG_STRIDE), b(b_), dr(dr_), mem(m), bus(bus_), rep(rep_), sb(sb_)
{
	if (b.rec_lines < RTL_REC_LINES) {  // the driver's bound for a small ring: (lines - fetched-count lines - 2 x drives) / 2
		cfg.max_inflight = (uint32_t)std::max(1, ((int)b.rec_lines - (int)b.desc_lines - 2 * (int)b.ndrive()) / 2);
	}
}

void Core::start(uint64_t now)
{
	mem.zero(desc_base, (size_t)b.desc_lines * 64);  // fresh zeroed rings, as the driver's spdk_zmalloc()
	mem.zero(rec_base, (size_t)b.rec_lines * 64);
	bus.write(blk + RTL_REG_DESC_ADDR, desc_base);
	bus.write(blk + RTL_REG_REC_ADDR, rec_base);
	bus.write32(blk + RTL_REG_DESC_LINES, b.desc_lines);
	bus.write32(blk + RTL_REG_REC_LINES, b.rec_lines);
	bus.write32(blk + RTL_REG_CORE_ID, (uint32_t)id);
	bus.write(blk + RTL_REG_DOORBELL, 0);
	bus.write(blk + RTL_REG_REGISTERED, 1);
	bus.write(blk + RTL_REG_DOORBELL, 2);  // the probe: line 0 of the zeroed ring, two empty descriptors
	if (sb) {
		sb->reg(id, desc_base, rec_base);
		sb->doorbell(id, 2);
	}
	st = PROBE;
	pos = rung = rhead = 0;
	fetched = inflight = 0;
	ios.clear();
	std::fill(pg_busy.begin(), pg_busy.end(), 0);  // an ended registration's IOs were read by now (orphans: rand waits 2 latencies)
	cookies.clear();
	wq.clear();
	rq.clear();
	ah.clear();
	next_sub = now;
}

Desc Core::at(uint64_t p) const
{
	Desc d;
	mem.rd(desc_base + (p % (2 * b.desc_lines)) * 32, d.data(), 32);
	return d;
}

bool Core::put(const Desc &d, uint64_t now)
{
	if (!room()) {
		return false;
	}
	mem.wr(desc_base + (pos % (2 * b.desc_lines)) * 32, d.data(), 32);
	if (sb) {
		sb->desc(id, pos, d);
	}
	if (pos == rung) {
		pend_since = now;
	}
	pos++;
	return true;
}

void Core::ring(uint64_t)
{
	if (pos == rung) {
		return;
	}
	if (pos & 1) {  // the open half line gets an empty descriptor (w0 only, as the driver): lines are fetched whole
		mem.wr64(desc_base + (pos % (2 * b.desc_lines)) * 32 + RTL_DESC_OFF_W0, RTL_OP_NONE);
		if (sb) {
			sb->desc(id, pos, at(pos));
		}
		pos++;
		n.pads++;
	}
	bus.write(blk + RTL_REG_DOORBELL, pos);
	if (sb) {
		sb->doorbell(id, pos);
	}
	rung = pos;
	n.doorbells++;
}

Desc Core::gen()
{
	uint64_t s = ++seq, cb = (uint64_t)(id + 1) << 48 | s;
	if (wl.share_pct && rng.pct(wl.share_pct)) {  // a shared cb_arg (bit 47 set), unless an IO in flight has it with this cb_idx
		uint64_t sh = (uint64_t)(id + 1) << 48 | 1ull << 47 | rng.range(0, std::max(1u, wl.share_n) - 1);
		cb = ios.count(ikey(sh, (uint32_t)(s & 0xFF))) ? cb : sh;
	}
	uint32_t tot = 0, op = RTL_OP_READ;
	for (uint32_t w : wl.w) {
		tot += w;
	}
	uint64_t x = rng.range(0, tot - 1);
	for (uint32_t o = 0; o <= RTL_OP_PASSTHRU; x -= wl.w[o], o++) {
		if (x < wl.w[o]) {
			op = o;
			break;
		}
	}
	uint32_t drive = wl.drives[rng.range(0, wl.drives.size() - 1)];
	DriveCfg &dc = dr[drive];
	if (op == RTL_OP_FLUSH && dc.flushes) {  // one FLUSH per drive at a time: the scoreboard tells IOs apart by content
		op = RTL_OP_READ;
	}
	dc.flushes += op == RTL_OP_FLUSH;
	uint32_t blocks = wl.blocks[rng.range(0, wl.blocks.size() - 1)], flags = 0, count = blocks - 1, nent = 0;
	uint32_t page = NO_PAGE;
	auto scratch = [&]() {  // the first page from s on that no tracked IO of this core holds (at most max_inflight are held)
		for (uint64_t i = 0; i < amap::SCR_PAGES && page == NO_PAGE; i++) {
			uint32_t p = (uint32_t)((s + i) % amap::SCR_PAGES);
			if (!pg_busy[p]) {
				pg_busy[p] = 1;
				page = p;
			}
		}
		if (page == NO_PAGE) {
			rep.fail("P", "core %d: all %llu scratch pages held by IOs in flight", id, (unsigned long long)amap::SCR_PAGES);
			page = 0;
		}
		return scr_base + (uint64_t)page * 4096;
	};
	uint64_t lba = (uint64_t)id << 40 | s << 8, scr = 0;
	uint64_t buf = amap::DATA_BASE + ((uint64_t)id << 36) + ((s % 1024) << 22) +
		       (rng.pct(wl.offset_pct) ? 512 * rng.range(1, 7) : 0);
	bool data = op == RTL_OP_READ || op == RTL_OP_WRITE || op == RTL_OP_COMPARE;
	if (data || op == RTL_OP_WRITE_ZEROES || op == RTL_OP_VERIFY) {
		flags |= (rng.pct(wl.fua_pct) ? RTL_F_FUA : 0) | (rng.pct(wl.lr_pct) ? RTL_F_LIMITED_RETRY : 0);
	}
	if (data && rng.pct(wl.list_pct)) {  // SGL Data Block descriptors over the transfer (D-036), in scratch
		uint64_t len = (uint64_t)blocks << dc.lba_shift;
		scr = scratch();
		uint32_t ne = (uint32_t)rng.range(1, std::min<uint64_t>(wl.list_max, std::max<uint64_t>(1, len / 512)));
		for (uint32_t i = 0; i < ne; i++) {
			uint8_t e[16] = {};
			uint64_t chunk = len / ne + (i + 1 == ne ? len % ne : 0);
			pb(e, 0, 64, buf + (len / ne) * i);
			pb(e, SGLD_LEN_LSB, RTL_NVC_SGL_LEN_W, chunk);
			pb(e, SGLD_TYPE_LSB, RTL_NVC_SGL_TYPE_W, RTL_SGLT_DATA_BLOCK);
			mem.wr(scr + 16 * i, e, 16);
		}
		flags |= RTL_F_LIST;
		nent = ne - 1;
		buf = scr;
	}
	if (op == RTL_OP_FLUSH) {
		lba = buf = count = 0;
	} else if (op == RTL_OP_WRITE_ZEROES || op == RTL_OP_VERIFY) {
		buf = 0;
	} else if (op == RTL_OP_DSM) {  // ranges in scratch (the drive's business, not the tile's); attributes in lba
		count = (uint32_t)rng.range(1, wl.dsm_max) - 1;
		lba = rng.range(0, 7);
		buf = scratch();
	} else if (op == RTL_OP_PASSTHRU) {  // a vendor-specific I/O command (opcode 80h-FFh), its tag in cdw10-11
		uint8_t c[64] = {};
		pb(c, FLD(NVC_OPC), 0xC1);
		pb(c, FLD(NVC_NSID), dc.nsid);
		pb(c, FLD(NVC_CID), 0xFFFF);
		pb(c, FLD(NVC_CDW10), s);
		pb(c, FLD(NVC_CDW11), (uint64_t)id);
		pb(c, FLD(NVC_CDW12), rng.next());
		buf = scratch() + 8 * rng.range(0, 7);  // 8-byte aligned, may straddle two lines
		mem.wr(buf, c, 64);
		lba = count = 0;
	}
	ios[ikey(cb, (uint32_t)(s & 0xFF))] = op | drive << 8 | page << 16;
	return mk_desc(op, flags, drive, count, (uint32_t)(s & 0xFF), nent, lba, buf, cb);
}

void Core::final_rec(const Rec &r)
{
	uint64_t cb = gb(r.data(), FLD(REC_CB_ARG));
	auto c = cookies.find(cb);
	if (c != cookies.end()) {
		cookies.erase(c);
		n.answers++;
		inflight--;
		return;
	}
	auto it = ios.find(ikey(cb, (uint32_t)gb(r.data(), FLD(REC_CB_IDX))));
	if (it == ios.end()) {
		return;  // the scoreboard reports a record of no IO
	}
	if ((it->second & 0xFF) == RTL_OP_FLUSH) {
		dr[it->second >> 8 & 0xFF].flushes--;
	}
	// an IO ended by Command Abort Requested with cdw0 0 (a dead-form GIVEUP_ALL, a SHUTDOWN or ABORT, a GIVEUP after a TIMEOUT)
	// may still be read by its drive (its slot is quarantined, B-130, B-132): its SGL / pass-through page stays until registration
	bool keep = gb(r.data(), FLD(REC_STATUS)) == RTL_STATUS_ABORTED_BY_REQUEST && gb(r.data(), FLD(REC_CDW0)) == 0;
	if ((it->second >> 16) != NO_PAGE && !keep) {
		pg_busy[it->second >> 16] = 0;
	}
	ios.erase(it);
	inflight--;
	n.finals++;
}

void Core::notice(const Rec &r, const Rec &x, uint64_t now)
{
	uint32_t notices = (uint32_t)gb(x.data(), FLD(EXC_NOTICES)), touts = (uint32_t)gb(x.data(), FLD(EXC_TIMEOUTS));
	uint16_t st = (uint16_t)gb(r.data(), FLD(REC_STATUS));
	uint32_t cdw0 = (uint32_t)gb(r.data(), FLD(REC_CDW0));
	bool retry;
	if (gb(x.data(), FLD(EXC_KIND)) == RTL_X_ERROR) {
		uint32_t done = notices > touts + 1 ? notices - touts - 1 : 0;  // error retries so far
		retry = retryable(st) && done < cfg.retry_count;
	} else {
		retry = touts <= cfg.retry_count;  // timeouts - 1 retried so far
		st = RTL_STATUS_ABORTED_BY_REQUEST;
		cdw0 = 0;
	}
	Desc d = mk_desc(retry ? RTL_OP_RETRY : RTL_OP_GIVEUP, 0, (uint32_t)gb(x.data(), FLD(EXC_DRIVE)), retry ? 0 : st, 0, 0,
			 gb(x.data(), FLD(EXC_SLOT)), retry ? 0 : cdw0, 0);
	(retry ? n.retries : n.giveups)++;
	if (cfg.ans_hold) {
		ah.push_back({now + cfg.ans_hold, d});
	} else if (!rq.empty() || !put(d, now)) {
		rq.push_back(d);
	}
}

void Core::answer_now()
{
	for (Held &h : ah) {
		h.at = 0;
	}
}

void Core::exc_rec(const Rec &r, const Rec &x, uint64_t now)
{
	switch (gb(x.data(), FLD(EXC_KIND))) {
	case RTL_X_BUSY:
		n.busy++;
		if (cfg.react) {  // the descriptor at the named position goes again after the back-off (D-042)
			wq.push_back({now + cfg.busy_backoff, at(gb(x.data(), FLD(EXC_LINE)) * 2 + (gb(x.data(), FLD(EXC_HALF)) & 1))});
		}
		return;
	case RTL_X_ERROR:
	case RTL_X_TIMEOUT:
		(gb(x.data(), FLD(EXC_KIND)) == RTL_X_ERROR ? n.errors : n.timeouts)++;
		if (cfg.react) {
			notice(r, x, now);
		}
		return;
	case RTL_X_BAD_DESC:
		n.bad++;
		final_rec(r);
		return;
	default:
		n.aborted++;
		final_rec(r);
	}
}

void Core::poll(uint64_t now)
{
	for (;;) {
		Line l = mem.line((rec_base >> 6) + rhead % b.rec_lines);
		Rec r[4];
		for (int i = 0; i < 4; i++) {
			memcpy(r[i].data(), l.data() + 16 * i, 16);
		}
		uint32_t f0 = (uint32_t)gb(r[0].data(), FLD(REC_FLAGS));
		if ((f0 & (RTL_RF_VALID | RTL_RF_LAP)) != (RTL_RF_VALID | ((rhead / b.rec_lines) & 1 ? RTL_RF_LAP : 0))) {
			return;
		}
		for (int i = 0; i < 4;) {
			uint32_t f = (uint32_t)gb(r[i].data(), FLD(REC_FLAGS));
			if (!(f & RTL_RF_VALID)) {
				break;
			}
			if (f & RTL_RF_FETCHED) {
				if (sb) {
					sb->record(id, rhead, i, r[i], nullptr);
				}
				fetched = (uint32_t)gb(r[i].data(), FLD(REC_CDW0));
				i++;
			} else if (f & RTL_RF_EXC) {
				if (i == 3) {
					rep.fail("S5", "core %d record line %llu: an exception in its last position", id,
						 (unsigned long long)rhead);
					break;
				}
				if (sb) {
					sb->record(id, rhead, i, r[i], &r[i + 1]);
				}
				if (on_rec) {
					on_rec(r[i], &r[i + 1]);
				}
				exc_rec(r[i], r[i + 1], now);
				i += 2;
			} else {
				if (sb) {
					sb->record(id, rhead, i, r[i], nullptr);
				}
				if (on_rec) {
					on_rec(r[i], nullptr);
				}
				final_rec(r[i]);
				i++;
			}
		}
		rhead++;
	}
}

void Core::send_ctl(uint64_t now)
{
	while (ci < ctl.size() && ctl[ci].at <= now) {
		const CtlEv &e = ctl[ci];
		bool answered = e.op != RTL_OP_DETACH;
		uint64_t cookie = answered ? (0xC0ull << 56 | (uint64_t)id << 32 | ci) : 0;
		if (!put(mk_desc(e.op, 0, e.drive, e.status, (uint32_t)(ci & 0xFF), 0, 0, cookie, e.arg), now)) {
			return;
		}
		ci++;
		if (answered) {
			cookies[cookie] = e.op;
			inflight++;
		}
		ring(now);
		if (e.op == RTL_OP_DETACH) {
			st = DETACHING;
			next_reg = now;
			return;
		}
	}
}

void Core::tick(uint64_t now)
{
	if (st == OFF || st == DETACHED) {
		return;
	}
	if (st == PROBE) {  // the answer to the registration: FETCHED 1 at position 0 of record line 0
		Rec r;
		memcpy(r.data(), mem.line(rec_base >> 6).data(), 16);
		uint32_t f = (uint32_t)gb(r.data(), FLD(REC_FLAGS));
		if ((f & (RTL_RF_VALID | RTL_RF_LAP)) != RTL_RF_VALID) {
			return;
		}
		if (!(f & RTL_RF_FETCHED) || gb(r.data(), FLD(REC_CDW0)) != 1) {
			rep.fail("S5", "core %d: the probe's answer is not FETCHED 1 (flags 0x%x)", id, f);
		}
		if (sb) {
			sb->record(id, 0, 0, r, nullptr);
		}
		fetched = (uint32_t)gb(r.data(), FLD(REC_CDW0));
		pos = rung = 2;
		rhead = 1;
		st = ACTIVE;
		next_sub = now;
		return;
	}
	poll(now);
	if (st == DETACHING) {  // the rings stay until REGISTERED reads 0
		if (!reg_rd && now >= next_reg) {
			reg_rd = true;
			bus.read(blk + RTL_REG_REGISTERED, [this, now](uint64_t v) {
				reg_rd = false;
				next_reg = now + cfg.reg_poll;
				if (v == 0 && st == DETACHING) {
					st = DETACHED;
					if (sb) {
						sb->detached(id);
					}
				}
			});
		}
		return;
	}
	send_ctl(now);
	if (st != ACTIVE) {
		return;
	}
	if (cfg.react) {
		while (!wq.empty() && wq.front().at <= now && put(wq.front().d, now)) {
			wq.pop_front();
			n.resent++;
		}
		for (; !ah.empty() && ah.front().at <= now; ah.pop_front()) {
			if (!rq.empty() || !put(ah.front().d, now)) {
				rq.push_back(ah.front().d);
			}
		}
		while (!rq.empty() && put(rq.front(), now)) {
			rq.pop_front();
		}
	}
	while (n.submitted < wl.ios && inflight < std::min(wl.depth, cfg.max_inflight) && now >= next_sub && room()) {
		put(gen(), now);
		inflight++;
		n.submitted++;
		next_sub += wl.interval;
	}
	if (pos != rung && (pos - rung >= cfg.db_batch || now - pend_since >= cfg.t_db || !room())) {
		ring(now);
	}
}

bool Core::done() const
{
	return n.submitted >= wl.ios && ios.empty() && cookies.empty() && wq.empty() && rq.empty() && ah.empty() && ci >= ctl.size();
}

}  // namespace iau2
