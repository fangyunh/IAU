// test_models_ssd.cpp: SSD model self-tests (decode, reads, page list, CQEs, injections, queue lives).
#include "test_models.h"

// ---------------------------------------------------------------- SSD: decode, reads, page list, CQEs, injections
struct FakeFace {  // the tile's drive face: takes every request, answers reads, rings doorbells, logs CQ writes
	Ports p;
	std::map<uint64_t, Line> win;        // SQ window entries by address
	std::map<uint32_t, uint64_t> slot_buf;  // page lists: slot -> data buffer (entries = its following pages)
	std::map<uint32_t, int> slot_drive;
	uint64_t bad_entry = ~0ull;          // a page-list entry index answered wrong
	struct Beat {
		Line d;
		uint8_t tag;
		bool last, err;
	};
	std::deque<Beat> beats;
	std::deque<std::pair<uint64_t, uint32_t>> dbs;
	std::vector<Ports> reads, writes;
	uint32_t cq_auto_pos = 0;  // > 0: ring a CQ head doorbell after every CQ write (queue size)
	std::map<int, uint32_t> cq_n;
	void out()
	{
		p.dq_ready = true;
		p.dp_valid = !beats.empty();
		if (p.dp_valid) {
			p.dp_data = beats.front().d;
			p.dp_tag = beats.front().tag;
			p.dp_last = beats.front().last;
			p.dp_err = beats.front().err;
		}
		p.db_valid = !dbs.empty();
		if (p.db_valid) {
			p.db_addr = dbs.front().first;
			p.db_data = dbs.front().second;
		}
	}
	void take(const Build &b)
	{
		if (p.dp_valid && p.dp_ready) {
			beats.pop_front();
		}
		if (p.db_valid && p.db_ready) {
			dbs.pop_front();
		}
		if (!(p.dq_valid && p.dq_ready)) {
			return;
		}
		uint32_t index = 0, entry = 0;
		enum iau2_win_region rg = iau2_win_decode(p.dq_addr, &index, &entry);
		if (p.dq_write) {
			writes.push_back(p);
			if (cq_auto_pos && rg == IAU2_WR_CQ) {
				dbs.push_back({ssd_cq_db(b, index), ++cq_n[index] % cq_auto_pos});
			}
			return;
		}
		reads.push_back(p);
		bool refuse = (rg == IAU2_WR_SQ && index / b.qpd != p.dq_src) ||
			      (rg == IAU2_WR_LIST && slot_drive[index] != p.dq_src) || rg == IAU2_WR_NONE || rg == IAU2_WR_CQ;
		if (refuse) {
			beats.push_back({Line{}, p.dq_tag, true, true});
			return;
		}
		uint32_t nb = (p.dq_len + 63) / 64;
		for (uint32_t k = 0; k < nb; k++) {
			Line d{};
			if (rg == IAU2_WR_SQ) {
				d = win[p.dq_addr + 64 * k];
			} else {
				for (uint32_t j = 0; j < 8 && 8 * (8 * k + j) < p.dq_len; j++) {
					uint64_t i = entry + 8 * k + j;
					uint64_t e = (slot_buf[index] & ~4095ull) + (i + 1) * 4096 + (i == bad_entry ? 4096 : 0);
					memcpy(d.data() + 8 * j, &e, 8);
				}
			}
			beats.push_back({d, p.dq_tag, k + 1 == nb, false});
		}
	}
	void run(Ssd &s, const Build &b, uint64_t from, uint64_t to)
	{
		for (uint64_t t = from; t < to; t++) {
			out();
			take(b);
			s.tick(p, t);
		}
	}
	Line sq_entry(int q, uint32_t pos, const Desc &d, const DriveCfg &dc, uint16_t cid)
	{
		Line l{};
		encode_cmd(d, dc, cid, nullptr, l.data());
		win[IAU2_SQ_ADDR(q, pos)] = l;
		return l;
	}
};
static uint16_t cqe_cid(const Ports &w) { return (uint16_t)gb(w.dq_wdata.data(), FLD(CQE_CID)); }
static uint16_t cqe_st(const Ports &w) { return (uint16_t)gb(w.dq_wdata.data(), FLD(CQE_STATUS)); }

void t_ssd()
{
	Build b = build_must();
	std::vector<DriveCfg> dr(b.ndrive());
	dr[0].attached = dr[1].attached = true;
	dr[0].nsid = 5;
	Report rep;
	CoreMem mem;
	{  // decode six commands, read in chunks of at most rd_max, one page list, one SGL segment, an error, CQEs
		Ssd s(b, dr, rep);
		s.mem = &mem;
		s.cfg.lat_lo = s.cfg.lat_hi = 20;
		s.cfg.rd_max = 4;
		s.create(0);
		FakeFace f;
		const Desc ds[6] = {
			mk_desc(RTL_OP_READ, 0, 0, 7, 0, 0, 0x100, 0x10000, 1),                // one page
			mk_desc(RTL_OP_READ, 0, 0, 7, 0, 0, 0x200, 0x10200, 2),                // two pages
			mk_desc(RTL_OP_READ, 0, 0, 15, 0, 0, 0x300, 0x10200, 3),               // three pages: list of 2
			mk_desc(RTL_OP_WRITE, RTL_F_LIST, 0, 7, 0, 1, 0x400, 0x5000, 4),       // SGL, 2 entries
			mk_desc(RTL_OP_FLUSH, 0, 0, 0, 0, 0, 0, 0, 5),
			mk_desc(RTL_OP_DSM, 0, 0, 1, 0, 0, 4, 0x6000, 6),
		};
		for (int i = 0; i < 6; i++) {
			f.sq_entry(0, i, ds[i], dr[0], (uint16_t)(10 + i));
		}
		f.slot_buf[12] = 0x10200;
		f.slot_drive[12] = 0;
		uint64_t sgl[4] = {0x20000, 2048ull, 0x30000, 2048ull};  // two Data Block descriptors, 4 KiB in all
		mem.wr(0x5000, sgl, sizeof(sgl));
		s.plan[0x100].nerr = 1;
		s.plan[0x100].errst = RTL_STATUS_NAMESPACE_NOT_READY;
		f.dbs.push_back({ssd_sq_db(b, 0), 6});
		f.run(s, b, 0, 300);
		uint32_t next = 0, lists = 0;
		for (const Ports &r : f.reads) {
			uint32_t qi = 0, e = 0;
			if (iau2_win_decode(r.dq_addr, &qi, &e) == IAU2_WR_SQ) {
				CHECK(qi == 0 && e == next && r.dq_len % 64 == 0 && r.dq_len / 64 >= 1 && r.dq_len / 64 <= 4);
				next += r.dq_len / 64;
			} else {
				CHECK(r.dq_addr == IAU2_LIST_ADDR(12) && r.dq_len == 16);
				lists++;
			}
			CHECK(r.dq_src == 0);
		}
		CHECK(next == 6 && lists == 1 && s.n_cmds == 6 && s.n_lists == 1);
		CHECK(f.writes.size() == 6);
		std::set<uint16_t> cids;
		for (size_t i = 0; i < f.writes.size(); i++) {
			const Ports &w = f.writes[i];
			CHECK(w.dq_addr == IAU2_CQ_ADDR(0, i) && w.dq_len == 16 && w.dq_src == 0);
			CHECK(gb(w.dq_wdata.data(), FLD(CQE_P)) == 1 && gb(w.dq_wdata.data(), FLD(CQE_SQID)) == 1);
			CHECK(gb(w.dq_wdata.data(), FLD(CQE_SQHD)) <= 6);
			cids.insert(cqe_cid(w));
			CHECK(cqe_st(w) == (cqe_cid(w) == 10 ? (RTL_STATUS_NAMESPACE_NOT_READY | 1) : 1));
		}
		CHECK(cids.size() == 6 && *cids.begin() == 10 && *cids.rbegin() == 15);
		CHECK(s.idle() && rep.total == 0);
	}
	{  // the queue end: 508 entries, then a wrapped tail; no read crosses position 512; CQ heads rung as entries come
		Ssd s(b, dr, rep);
		s.cfg.lat_lo = 5;
		s.cfg.lat_hi = 40;
		s.create(1);
		FakeFace f;
		f.cq_auto_pos = b.pos;
		for (uint32_t i = 0; i < b.pos; i++) {
			f.sq_entry(1, i, mk_desc(RTL_OP_WRITE_ZEROES, 0, 0, 0, 0, 0, 0x1000 + i, 0, 1), dr[0], (uint16_t)i);
		}
		f.dbs.push_back({ssd_sq_db(b, 1), 508});
		f.run(s, b, 0, 3000);
		f.dbs.push_back({ssd_sq_db(b, 1), 4});
		f.run(s, b, 3000, 6000);
		uint32_t n = 0;
		for (const Ports &r : f.reads) {
			uint32_t qi = 0, e = 0;
			CHECK(iau2_win_decode(r.dq_addr, &qi, &e) == IAU2_WR_SQ && qi == 1);
			CHECK(e + r.dq_len / 64 <= b.pos && r.dq_len / 64 <= 64);
			n += r.dq_len / 64;
		}
		CHECK(n == 516 && f.writes.size() == 516 && s.idle() && rep.total == 0);  // 508, then 8 across the wrap
		CHECK(f.writes.back().dq_addr == IAU2_CQ_ADDR(1, 3) && gb(f.writes.back().dq_wdata.data(), FLD(CQE_P)) == 0);
	}
	{  // a wrong page-list entry is an S3 error; a CQ with no head doorbell overflows (S6, small build)
		Report r2;
		r2.print_max = 0;
		Ssd s(b, dr, r2);
		s.cfg.lat_lo = s.cfg.lat_hi = 3;
		s.create(0);
		FakeFace f;
		f.sq_entry(0, 0, mk_desc(RTL_OP_READ, 0, 0, 15, 0, 0, 0x300, 0x10200, 3), dr[0], 12);
		f.slot_buf[12] = 0x10200;
		f.slot_drive[12] = 0;
		f.bad_entry = 1;
		f.dbs.push_back({ssd_sq_db(b, 0), 1});
		f.run(s, b, 0, 100);
		CHECK(r2.count("S3") == 1 && r2.total == 1);
		Build sm = build_small();
		std::vector<DriveCfg> d1(1);
		d1[0].attached = true;
		Report r3;
		r3.print_max = 0;
		Ssd s2(sm, d1, r3);
		s2.cfg.lat_lo = s2.cfg.lat_hi = 3;
		s2.create(0);
		FakeFace g;
		for (uint32_t i = 0; i < sm.pos; i++) {
			g.sq_entry(0, i, mk_desc(RTL_OP_FLUSH, 0, 0, 0, 0, 0, 0, 0, 1), d1[0], (uint16_t)(i & 3));
		}
		g.dbs.push_back({ssd_sq_db(sm, 0), 3});
		g.run(s2, sm, 0, 100);
		CHECK(r3.total == 0 && g.writes.size() == 3);
		g.dbs.push_back({ssd_sq_db(sm, 0), 0});  // one more entry: its CQE finds the CQ full
		g.run(s2, sm, 100, 200);
		CHECK(r3.count("S6") == 1 && r3.total == 1);
	}
	{  // injections: foreign SQ read refused, foreign list read refused, stray CQE, duplicate CQE, withhold + release
		Report r4;
		Ssd s(b, dr, r4);
		s.cfg.lat_lo = s.cfg.lat_hi = 4;
		s.create(0);
		FakeFace f;
		f.slot_drive[40] = 0;
		s.foreign_sq_read(1, 0);
		s.foreign_list(1, 40);
		s.stray(0, 9999, 0);
		f.sq_entry(0, 0, mk_desc(RTL_OP_VERIFY, 0, 0, 0, 0, 0, 0x777, 0, 1), dr[0], 21);
		f.sq_entry(0, 1, mk_desc(RTL_OP_VERIFY, 0, 0, 0, 0, 0, 0x778, 0, 1), dr[0], 22);
		s.plan[0x777].dup = true;
		s.plan[0x778].hold = true;
		f.dbs.push_back({ssd_sq_db(b, 0), 2});
		f.run(s, b, 0, 200);
		CHECK(s.n_refused == 2 && f.writes.size() == 3 && !s.idle());
		CHECK(cqe_cid(f.writes[0]) == 9999 && cqe_cid(f.writes[1]) == 21 && cqe_cid(f.writes[2]) == 21);
		s.release(0x778);
		f.run(s, b, 200, 300);
		CHECK(f.writes.size() == 4 && cqe_cid(f.writes[3]) == 22 && s.idle() && r4.total == 0);
		s.foreign_cqe(1, 0, 22);
		f.run(s, b, 300, 320);
		CHECK(f.writes.size() == 5 && f.writes[4].dq_src == 1 && f.writes[4].dq_addr == IAU2_CQ_ADDR(0, 4));
	}
}

// ---------------------------------------------------------------- SSD queue lives (review fix 1)
void t_ssd_lives()
{
	Build b = build_must();
	std::vector<DriveCfg> dr(b.ndrive());
	dr[0].attached = true;
	{  // a completion still due from a destroyed queue's life never completes the new life's command early
		Report rep;
		Ssd s(b, dr, rep);
		s.cfg.lat_lo = s.cfg.lat_hi = 50;
		s.create(0);
		FakeFace f;
		f.sq_entry(0, 0, mk_desc(RTL_OP_VERIFY, 0, 0, 0, 0, 0, 0x501, 0, 1), dr[0], 30);
		f.dbs.push_back({ssd_sq_db(b, 0), 1});
		f.run(s, b, 0, 10);
		CHECK(s.n_cmds == 1 && f.writes.empty());
		s.destroy(0);
		s.create(0);
		s.cfg.lat_lo = s.cfg.lat_hi = 1000;
		f.sq_entry(0, 0, mk_desc(RTL_OP_VERIFY, 0, 0, 0, 0, 0, 0x502, 0, 1), dr[0], 31);
		f.dbs.push_back({ssd_sq_db(b, 0), 1});
		f.run(s, b, 10, 500);
		CHECK(s.n_cmds == 2 && f.writes.empty());  // the old life's entry was due at about 52
		f.run(s, b, 500, 1100);
		CHECK(f.writes.size() == 1 && cqe_cid(f.writes[0]) == 31 && s.idle() && rep.total == 0);
	}
	{  // a refused page-list read whose queue was destroyed meanwhile is no S7
		Report rep;
		rep.print_max = 0;
		Ssd s(b, dr, rep);
		s.cfg.lat_lo = s.cfg.lat_hi = 5;
		s.create(0);
		FakeFace f;
		f.sq_entry(0, 0, mk_desc(RTL_OP_READ, 0, 0, 15, 0, 0, 0x300, 0x10200, 3), dr[0], 12);
		f.slot_drive[12] = 1;  // the tile refuses it (slot freed)
		f.dbs.push_back({ssd_sq_db(b, 0), 1});
		uint64_t t = 0;
		for (; t < 50 && f.reads.size() < 2; t++) {
			f.run(s, b, t, t + 1);
		}
		CHECK(f.reads.size() == 2 && s.n_refused == 0);
		s.destroy(0);
		f.run(s, b, t, t + 20);
		CHECK(s.n_refused == 1 && rep.total == 0);
	}
}
