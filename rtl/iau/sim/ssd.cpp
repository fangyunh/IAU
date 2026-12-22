// ssd.cpp: see ssd.h.
#include "ssd.h"

#include <cstring>

#include "coremem.h"
#include "sb.h"

namespace iau2 {

// NVM Command Set specification 1.0, figure 18: opcodes of the data-moving commands, and their size fields (read,
// write, compare: cdw12 bits 15:0 = blocks - 1; dataset management: cdw10 bits 7:0 = ranges - 1, 16-byte ranges).
static const uint8_t NVM_WRITE = 0x01, NVM_READ = 0x02, NVM_COMPARE = 0x05, NVM_DSM = 0x09;
static const uint64_t PAGE = 1ull << RTL_WIN_PAGE_LOG2;
static const uint32_t LIST_MAX = (uint32_t)(PAGE >> RTL_WIN_LENT_LOG2);  // entries of one slot's page list (D-037)

static uint64_t win_sq(uint32_t q, uint32_t p) { return RTL_WIN_SQ + ((((uint64_t)q << RTL_WIN_POS_LOG2) + p) << RTL_WIN_SQ_ESZ_LOG2); }
static uint64_t win_cq(uint32_t q, uint32_t p) { return RTL_WIN_CQ + ((((uint64_t)q << RTL_WIN_POS_LOG2) + p) << RTL_WIN_CQ_ESZ_LOG2); }
static uint64_t win_list(uint32_t s) { return RTL_WIN_LIST + ((uint64_t)s << RTL_WIN_PAGE_LOG2); }

Ssd::Ssd(const Build &b_, const std::vector<DriveCfg> &dr_, Report &rep_, uint64_t seed)
	: rng(seed), b(b_), dr(dr_), rep(rep_), qs(b_.nq)
{
}

void Ssd::create(int q)
{
	Q n;
	n.gen = qs[q].gen + 1;
	n.k = qs[q].k;  // k counts on over the lives: a completion still due from an earlier life finds no command
	n.on = true;
	qs[q] = n;
	if (sb) {
		sb->queue_created(q);
	}
}

void Ssd::destroy(int q)
{
	qs[q].on = false;
	qs[q].act.clear();
	for (auto it = out.begin(); it != out.end();) {
		it = (it->q == q && !it->foreign) ? out.erase(it) : it + 1;
	}
	if (sb) {
		sb->queue_deleted(q);
	}
}

void Ssd::release(uint64_t key)
{
	plan[key].hold = false;
	for (int q = 0; q < (int)qs.size(); q++) {
		for (auto &kv : qs[q].act) {
			if (kv.second.held && kv.second.key == key) {
				kv.second.held = false;
				due.insert({now_, {q, kv.first}});
			}
		}
	}
}

void Ssd::resume()
{
	cfg.autorun = true;
	for (int q = 0; q < (int)qs.size(); q++) {
		while (qs[q].on && qs[q].rd_req != qs[q].tail) {
			read_sq(q, (uint32_t)rng.range(1, cfg.rd_max));
		}
	}
}

const SsdCmd *Ssd::cmd(int q, uint64_t k) const
{
	auto it = qs[q].act.find(k);
	return it == qs[q].act.end() ? nullptr : &it->second;
}

bool Ssd::idle() const
{
	if (!out.empty() || cur_v || !rds.empty() || !due.empty()) {
		return false;
	}
	for (const Q &x : qs) {
		if (!x.act.empty() || (x.on && x.rd_req != x.tail)) {
			return false;
		}
	}
	return true;
}

uint64_t Ssd::xfer_len(const SsdCmd &c) const
{
	uint32_t opc = (uint32_t)gb(c.b, FLD(NVC_OPC));
	if (opc == NVM_READ || opc == NVM_WRITE || opc == NVM_COMPARE) {
		return ((gb(c.b, FLD(NVC_CDW12)) & 0xFFFF) + 1) << dr[c.q / b.qpd].lba_shift;
	}
	return opc == NVM_DSM ? 16 * ((gb(c.b, FLD(NVC_CDW10)) & 0xFF) + 1) : 0;
}

void Ssd::doorbell(uint64_t a, uint32_t v)
{
	int q = -1;
	bool cq = false;
	if (a >= amap::SSD_BAR) {
		uint64_t d = (a - amap::SSD_BAR) / amap::SSD_BAR_STRIDE, r = (a - amap::SSD_BAR) % amap::SSD_BAR_STRIDE;
		uint64_t y2 = r >= 0x1000 ? (r - 0x1000) / 4 : 0;
		if (d < b.ndrive() && y2 >= 2 && y2 / 2 <= b.qpd) {
			q = (int)(d * b.qpd + y2 / 2 - 1);
			cq = y2 & 1;
		}
		if (q >= 0 && (cq ? ssd_cq_db(b, q) : ssd_sq_db(b, q)) != a) {
			q = -1;
		}
	}
	if (q < 0 || !qs[q].on) {
		rep.fail("S6", "doorbell 0x%llx = %u: no created queue has that register", (unsigned long long)a, v);
		return;
	}
	if (v >= b.pos) {
		rep.fail("S6", "queue %d %s doorbell %u outside its %u positions", q, cq ? "CQ head" : "SQ tail", v, b.pos);
		return;
	}
	if (cq) {
		qs[q].cq_head = v;
		n_cqdb++;
		if (sb) {
			sb->cq_db(q, v);
		}
		return;
	}
	qs[q].tail = v;
	n_sqdb++;
	if (sb) {
		sb->sq_db(q, v);
	}
	while (cfg.autorun && qs[q].rd_req != qs[q].tail) {
		read_sq(q, (uint32_t)rng.range(1, cfg.rd_max));
	}
}

void Ssd::read_sq(int q, uint32_t n)
{
	Q &x = qs[q];
	n = std::min({n, (x.tail + b.pos - x.rd_req) % b.pos, b.pos - x.rd_req});  // never past the queue end
	if (n == 0) {
		return;
	}
	Req r;
	r.kind = K_SQ;
	r.addr = win_sq(q, x.rd_req);
	r.len = 64 * n;
	r.src = (uint8_t)(q / b.qpd);
	r.q = q;
	r.first = x.rd_req;
	r.n = r.beats = n;
	r.gen = x.gen;
	out.push_back(r);
	x.rd_req = (x.rd_req + n) % b.pos;
}

void Ssd::read_list(int q, uint64_t k, uint32_t first, uint32_t n)
{
	const SsdCmd *c = cmd(q, k);
	if (c == nullptr || n == 0) {
		return;
	}
	Req r;
	r.kind = K_LIST;
	r.addr = gb(c->b, FLD(NVC_PRP2)) + 8ull * first;
	r.len = 8 * n;
	r.src = (uint8_t)(q / b.qpd);
	r.q = q;
	r.k = k;
	r.first = first;
	r.n = n;
	r.beats = (r.len + 63) / 64;
	r.gen = qs[q].gen;
	out.push_back(r);
}

void Ssd::got_cmd(int q, uint32_t pos, const uint8_t *c)
{
	Q &x = qs[q];
	SsdCmd m;
	m.q = q;
	m.k = x.k++;
	m.pos = pos;
	memcpy(m.b, c, 64);
	m.cid = (uint16_t)gb(c, FLD(NVC_CID));
	m.key = gb(c, FLD(NVC_CDW10)) | gb(c, FLD(NVC_CDW11)) << 32;
	x.rd_pos = (pos + 1) % b.pos;
	n_cmds++;
	if (sb) {
		sb->cmd(q, pos, c);
	}
	if (on_cmd) {
		on_cmd(q, pos, c);
	}
	uint64_t len = xfer_len(m), p1 = gb(c, FLD(NVC_PRP1));
	if (len && gb(c, FLD(NVC_PSDT)) == RTL_PSDT_PRP) {
		uint64_t pages = ((p1 & (PAGE - 1)) + len + PAGE - 1) / PAGE, p2 = gb(c, FLD(NVC_PRP2));
		if (pages == 2 && p2 != (p1 | (PAGE - 1)) + 1) {
			rep.fail("S3", "queue %d k %llu cid %u: PRP2 0x%llx does not continue PRP1 0x%llx", q, (unsigned long long)m.k,
				 m.cid, (unsigned long long)p2, (unsigned long long)p1);
		}
		if (pages > 2) {
			m.list_n = (uint32_t)std::min<uint64_t>(pages - 1, LIST_MAX);
			if (pages - 1 > LIST_MAX) {
				rep.fail("S3", "queue %d k %llu cid %u: %llu bytes need %llu page-list entries, a slot's page holds %u", q,
					 (unsigned long long)m.k, m.cid, (unsigned long long)len, (unsigned long long)(pages - 1), LIST_MAX);
			}
		}
	} else if (len && mem) {  // SGL (D-036): the drive reads the Last Segment from host memory itself
		uint64_t sl = gb(c, FLD(NVC_SGL_LEN)), sum = 0;
		if (gb(c, FLD(NVC_SGL_TYPE)) != RTL_SGLT_LAST_SEGMENT || sl % 16 != 0) {
			rep.fail("S3", "queue %d k %llu cid %u: SGL1 is not a Last Segment of 16-byte descriptors", q,
				 (unsigned long long)m.k, m.cid);
		}
		for (uint64_t i = 0; i < sl / 16; i++) {
			uint8_t e[16];
			mem->rd(p1 + 16 * i, e, 16);
			sum += gb(e, SGLD_LEN_LSB, RTL_NVC_SGL_LEN_W);
			if (gb(e, SGLD_TYPE_LSB, RTL_NVC_SGL_TYPE_W) != RTL_SGLT_DATA_BLOCK) {
				rep.fail("S3", "queue %d k %llu cid %u: SGL entry %llu is not a Data Block", q, (unsigned long long)m.k, m.cid,
					 (unsigned long long)i);
			}
		}
		if (sum != len) {
			rep.fail("S3", "queue %d k %llu cid %u: the SGL covers %llu bytes of %llu", q, (unsigned long long)m.k, m.cid,
				 (unsigned long long)sum, (unsigned long long)len);
		}
	}
	x.act[m.k] = m;
	if (cfg.autorun) {
		if (m.list_n) {
			read_list(q, m.k, 0, m.list_n);
		} else {
			schedule(q, m.k);
		}
	}
}

// PRP list rule (NVMe base 4.3, the testbed's drive check): entry i of a contiguous buffer is the start of its page i+1
void Ssd::list_entry(const Req &r, uint32_t i, uint64_t e)
{
	if (on_list) {
		on_list(r.q, r.k, r.first + i, e);
	}
	const SsdCmd *c = cmd(r.q, r.k);
	if (c == nullptr) {
		return;
	}
	uint64_t want = (gb(c->b, FLD(NVC_PRP1)) & ~(PAGE - 1)) + (uint64_t)(r.first + i + 1) * PAGE;
	if (e != want) {
		rep.fail("S3", "queue %d cid %u: page-list entry %u = 0x%llx, the transfer needs 0x%llx", r.q, c->cid, r.first + i,
			 (unsigned long long)e, (unsigned long long)want);
	}
}

void Ssd::beat(const Ports &p)
{
	if (rds.empty()) {
		rep.fail("P", "dp beat with no read outstanding");
		return;
	}
	Req &r = rds.front();
	const char *what = r.kind == K_SQ ? "SQ read" : "page-list read";
	if (p.dp_tag != r.tag) {
		rep.fail("P", "dp tag %u, the oldest read has tag %u", p.dp_tag, r.tag);
	}
	bool live = !r.foreign && qs[r.q].on && qs[r.q].gen == r.gen;
	if (p.dp_err) {
		if (!p.dp_last || r.got != 0) {
			rep.fail("P", "a refused %s is one beat with dp_last", what);
		}
		if (live) {  // a read of an ended queue life may be refused (its slot freed meanwhile)
			rep.fail("S7", "drive %u's own %s at 0x%llx refused", r.src, what, (unsigned long long)r.addr);
		}
		n_refused++;
		rds.pop_front();
		return;
	}
	if (r.foreign && r.got == 0) {
		rep.fail("S7", "drive %u's %s at 0x%llx of another drive was served", r.src, what, (unsigned long long)r.addr);
	}
	if (live && r.kind == K_SQ) {
		got_cmd(r.q, (r.first + r.got) % b.pos, p.dp_data.data());
	} else if (live) {
		for (uint32_t j = 0; j < 8 && r.got * 8 + j < r.n; j++) {
			list_entry(r, r.got * 8 + j, gb(p.dp_data.data(), 64 * j, 64));
		}
	}
	if (p.dp_last != (r.got + 1 == r.beats)) {
		rep.fail("P", "dp_last %d on beat %u of %u", p.dp_last, r.got + 1, r.beats);
	}
	if (++r.got < r.beats && !p.dp_last) {
		return;
	}
	if (live && r.kind == K_LIST) {
		auto it = qs[r.q].act.find(r.k);
		n_lists++;
		if (it != qs[r.q].act.end() && (it->second.list_got += r.n) >= it->second.list_n && cfg.autorun) {
			schedule(r.q, r.k);
		}
	}
	rds.pop_front();
}

void Ssd::post(int q, uint16_t cid, uint16_t st, uint32_t cdw0, int inj)
{
	Q &x = qs[q];
	if ((x.cq_tail + 1) % b.pos == x.cq_head) {
		rep.fail("S6", "queue %d: CQ full (tail %u, head %u): more completions than the CQ head doorbells allow", q,
			 x.cq_tail, x.cq_head);
	}
	Req r;
	r.write = true;
	r.kind = K_CQE;
	r.q = q;
	r.inj = inj;
	r.cid = cid;
	r.st = (uint16_t)(st & ~1u);
	r.cdw0 = cdw0;
	r.addr = win_cq(q, x.cq_tail);
	r.len = RTL_CQE_BITS / 8;
	r.src = (uint8_t)(q / b.qpd);
	pb(r.wd.data(), FLD(CQE_CDW0), cdw0);
	pb(r.wd.data(), FLD(CQE_SQHD), x.rd_pos);
	pb(r.wd.data(), FLD(CQE_SQID), q % b.qpd + 1);
	pb(r.wd.data(), FLD(CQE_CID), cid);
	pb(r.wd.data(), FLD(CQE_STATUS), r.st | (x.phase ? 1 : 0));
	out.push_back(r);
	n_cqes++;
	if (++x.cq_tail == b.pos) {
		x.cq_tail = 0;
		x.phase = !x.phase;
	}
}

void Ssd::complete(int q, uint64_t k, uint16_t status, uint32_t cdw0)
{
	auto it = qs[q].act.find(k);
	if (it == qs[q].act.end()) {
		return;
	}
	post(q, it->second.cid, status, cdw0, 0);
	qs[q].act.erase(it);
}

void Ssd::stray(int q, uint16_t cid, uint16_t status) { post(q, cid, status, 0, 1); }

void Ssd::foreign_cqe(int src, int q, uint16_t cid)
{
	Req r;
	r.write = r.foreign = true;
	r.kind = K_CQE;
	r.q = q;
	r.inj = 2;
	r.cid = cid;
	r.addr = win_cq(q, qs[q].cq_tail);
	r.len = RTL_CQE_BITS / 8;
	r.src = (uint8_t)src;
	pb(r.wd.data(), FLD(CQE_CID), cid);
	pb(r.wd.data(), FLD(CQE_STATUS), qs[q].phase ? 1 : 0);
	out.push_back(r);
}

void Ssd::foreign_sq_read(int src, int q)
{
	Req r;
	r.foreign = true;
	r.kind = K_SQ;
	r.q = q;
	r.addr = win_sq(q, 0);
	r.len = 64;
	r.beats = 1;
	r.src = (uint8_t)src;
	out.push_back(r);
}

void Ssd::foreign_list(int src, uint32_t slot)
{
	Req r;
	r.foreign = true;
	r.kind = K_LIST;
	r.addr = win_list(slot);
	r.len = 8;
	r.beats = 1;
	r.src = (uint8_t)src;
	out.push_back(r);
}

void Ssd::stale_sq_read(int q, uint32_t first, uint32_t n)
{
	Req r;
	r.kind = K_SQ;
	r.addr = win_sq(q, first);
	r.len = 64 * n;
	r.src = (uint8_t)(q / b.qpd);
	r.q = q;
	r.first = first;
	r.n = r.beats = n;
	r.gen = ~0u;  // no queue life has this generation: the beats are drained, no command is decoded
	out.push_back(r);
}

static uint32_t cdw0_of(const SsdCmd &c)  // a result word fixed by the command's content (cid excluded)
{
	uint32_t h = 2166136261u;
	for (int i = 0; i < 64; i++) {
		if (i < RTL_NVC_OFF_CID || i >= RTL_NVC_OFF_CID + 2) {
			h = (h ^ c.b[i]) * 16777619u;
		}
	}
	return h;
}

void Ssd::tick(Ports &p, uint64_t now)
{
	now_ = now;
	if (p.db_valid && p.db_ready) {
		doorbell(p.db_addr, p.db_data);
	}
	if (cur_v && p.dq_valid && p.dq_ready) {
		if (!cur.write) {
			rds.push_back(cur);
		} else if (sb) {
			sb->cqe(cur.q, cur.cid, cur.st, cur.cdw0, cur.inj);
		}
		if (cur.write && on_cqe) {
			on_cqe(cur.q, cur.cid, cur.st, cur.cdw0, cur.inj);
		}
		cur_v = false;
	}
	if (p.dp_valid && p.dp_ready) {
		beat(p);
	}
	while (!due.empty() && due.begin()->first <= now) {
		int q = due.begin()->second.first;
		uint64_t k = due.begin()->second.second;
		due.erase(due.begin());
		auto it = qs[q].act.find(k);
		if (it == qs[q].act.end()) {
			continue;
		}
		SsdCmd &c = it->second;
		uint16_t st = 0, cid = c.cid;
		uint32_t cdw0 = cdw0_of(c);
		bool dup = false;
		auto f = plan.find(c.key);
		if (f != plan.end()) {
			if (f->second.hold) {
				c.held = true;
				continue;
			}
			st = ++f->second.tries <= f->second.nerr ? f->second.errst : 0;
			dup = f->second.dup;
		} else if (rng.pct(cfg.err_pct)) {
			st = cfg.err_status;
		}
		complete(q, k, st, cdw0);
		if (dup) {
			post(q, cid, st, cdw0, 1);
		}
	}
	if (!cur_v && !out.empty()) {
		cur = out.front();
		out.pop_front();
		cur.tag = next_tag++;
		cur_v = true;
	}
	p.dq_valid = cur_v;
	if (cur_v) {
		p.dq_write = cur.write;
		p.dq_addr = cur.addr;
		p.dq_len = (uint16_t)cur.len;
		p.dq_src = cur.src;
		p.dq_tag = cur.tag;
		p.dq_wdata = cur.wd;
	}
	p.dp_ready = !rng.pct(cfg.dp_bp_pct);
	p.db_ready = !rng.pct(cfg.db_bp_pct);
}

}  // namespace iau2
