// test_models.h: shared helpers of the model self-tests (plan Task 17 part a): test_models.cpp (main, encoder, core
// memory), test_models_ssd.cpp, test_models_core.cpp, test_models_sb.cpp, test_models_sbfix.cpp, test_models_sbshare.cpp. sim/build.sh builds
// them all; the fake tile faces are hand-written stand-ins, not a model of the RTL.
#pragma once
#include <cstring>
#include <set>
#define _Static_assert static_assert  // iau2_abi.h is C11; here only for the window macros as an independent decode
#include "spdk_internal/iau2_abi.h"
#undef _Static_assert

#include "coremem.h"
#include "core.h"
#include "sb.h"
#include "ssd.h"

using namespace iau2;

extern int checks, fails;
#define CHECK(c)                                                                \
	do {                                                                    \
		checks++;                                                       \
		if (!(c)) {                                                     \
			fails++;                                                \
			printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);   \
		}                                                               \
	} while (0)

inline Rec rec(uint64_t cb_arg, uint32_t cdw0, uint16_t status, uint8_t cb_idx, uint8_t flags)
{
	Rec r{};
	pb(r.data(), FLD(REC_CB_ARG), cb_arg);
	pb(r.data(), FLD(REC_CDW0), cdw0);
	pb(r.data(), FLD(REC_STATUS), status);
	pb(r.data(), FLD(REC_CB_IDX), cb_idx);
	pb(r.data(), FLD(REC_FLAGS), flags);
	return r;
}
inline Rec exc(uint32_t slot, uint8_t kind, uint8_t drive, uint8_t notices, uint8_t half, uint32_t line, uint8_t timeouts)
{
	Rec r{};
	pb(r.data(), FLD(EXC_SLOT), slot);
	pb(r.data(), FLD(EXC_KIND), kind);
	pb(r.data(), FLD(EXC_DRIVE), drive);
	pb(r.data(), FLD(EXC_NOTICES), notices);
	pb(r.data(), FLD(EXC_HALF), half);
	pb(r.data(), FLD(EXC_LINE), line);
	pb(r.data(), FLD(EXC_TIMEOUTS), timeouts);
	return r;
}
// record line h of a ring as the tile builds it: LAP in each record's flags (not in an exception's second half)
inline Line rec_line(std::vector<Rec> v, uint64_t h, uint32_t rec_lines)
{
	Line l{};
	for (size_t i = 0; i < v.size(); i++) {
		uint8_t f = (uint8_t)gb(v[i].data(), FLD(REC_FLAGS));
		if ((h / rec_lines) & 1) {
			pb(v[i].data(), FLD(REC_FLAGS), f | RTL_RF_LAP);
		}
		memcpy(l.data() + 16 * i, v[i].data(), 16);
		if ((f & RTL_RF_EXC) && i + 1 < v.size()) {
			i++;
			memcpy(l.data() + 16 * i, v[i].data(), 16);
		}
	}
	return l;
}
static const uint64_t BE_A = ~0xFF00ull, BE_B = 0xFF00ull;  // A-11: write A, then bytes 8-15
inline void put_line(CoreMem &m, uint64_t rec_base, uint32_t rec_lines, uint64_t h, std::vector<Rec> v)
{
	Line l = rec_line(v, h, rec_lines);
	uint64_t ln = (rec_base >> 6) + h % rec_lines;
	m.write_be(ln, l, BE_A);
	m.write_be(ln, l, BE_B);
}
inline uint8_t op_of(const Desc &d) { return (uint8_t)gb(d.data(), FLD(DESC_OP)); }

inline void emit(Sb &sb, uint64_t rec_line0, uint32_t rec_lines, uint64_t h, std::vector<Rec> v, bool write = true,
		 int core = 0)
{
	Line l = rec_line(v, h, rec_lines);
	if (write) {
		sb.mem_write(rec_line0 + h % rec_lines, l, BE_A);
		sb.mem_write(rec_line0 + h % rec_lines, l, BE_B);
	}
	for (int i = 0; i < 4;) {
		Rec r, x;
		memcpy(r.data(), l.data() + 16 * i, 16);
		uint8_t f = (uint8_t)gb(r.data(), FLD(REC_FLAGS));
		if (!(f & RTL_RF_VALID)) {
			break;
		}
		if (f & RTL_RF_EXC) {
			memcpy(x.data(), l.data() + 16 * (i + 1), 16);
			sb.record(core, h, i, r, &x);
			i += 2;
		} else {
			sb.record(core, h, i, r, nullptr);
			i++;
		}
	}
}

struct Rig {
	Build b;
	std::vector<DriveCfg> dr;
	CoreMem mem;
	Report rep;
	Sb sb;
	uint64_t h[2] = {0, 0}, fl[2] = {0, 0}, pos[2] = {0, 0}, cookie = 0xC000;
	static Build small_n(uint32_t nd)  // the small build with nd attached drives
	{
		Build x = build_small();
		x.nq = nd * x.qpd;
		return x;
	}
	explicit Rig(uint32_t nd = 1) : b(small_n(nd)), dr(nd), sb(b, rep, dr, &mem)
	{
		rep.print_max = 0;
		for (DriveCfg &c : dr) {
			c.attached = true;
		}
		for (uint32_t q = 0; q < b.nq; q++) {
			sb.queue_created((int)q);
		}
	}
	static uint64_t base(int c) { return amap::CORE_BASE + (uint64_t)c * amap::CORE_STRIDE; }
	void at(uint64_t t) { rep.now = t; }
	void start(int c)  // registration and the probe: line 0 answered, FETCHED 1
	{
		sb.reg(c, base(c), base(c) + amap::REC_OFF);
		h[c] = fl[c] = 0;
		pos[c] = 2;
		sb.doorbell(c, 2);
		fetch(c);
		recs(c, {rec(0, 1, 0, 0, RTL_RF_VALID | RTL_RF_FETCHED)});
	}
	uint64_t put(int c, const Desc &d)  // at the core's next position; returns it
	{
		sb.desc(c, pos[c], d);
		return pos[c]++;
	}
	uint64_t ctl(int c, uint8_t op, uint64_t arg, uint16_t st = 0, uint32_t drive = 0)  // a control descriptor; returns its cookie
	{
		put(c, mk_desc(op, 0, drive, st, 9, 0, 0, ++cookie, arg));
		return cookie;
	}
	void ring(int c)  // pad a half line, doorbell, fetch every new line
	{
		if (pos[c] & 1) {
			put(c, Desc{});
		}
		sb.doorbell(c, pos[c]);
		while (fl[c] < pos[c] / 2) {
			fetch(c);
		}
	}
	void fetch(int c)
	{
		uint64_t l = (base(c) >> 6) + fl[c]++ % b.desc_lines;
		sb.mem_read(l, 0);
		sb.mem_answer(l, 0, false);
	}
	void recs(int c, std::vector<Rec> v) { emit(sb, (base(c) + amap::REC_OFF) >> 6, b.rec_lines, h[c]++, v, true, c); }
	void drive_reads(int q, uint32_t p, const Desc &d, uint16_t cid)  // SQ tail p + 1, the SSD reads position p
	{
		uint8_t c[64];
		encode_cmd(d, dr[0], cid, nullptr, c);
		sb.sq_db(q, (p + 1) % b.pos);
		sb.cmd(q, p, c);
	}
};
inline Rec fin(const Desc &d, uint16_t st, uint32_t cdw0)
{
	return rec(gb(d.data(), FLD(DESC_CB_ARG)), cdw0, st, (uint8_t)gb(d.data(), FLD(DESC_CB_IDX)), RTL_RF_VALID);
}
inline Rec xrec(const Desc &d, uint16_t st, uint32_t cdw0)
{
	return rec(gb(d.data(), FLD(DESC_CB_ARG)), cdw0, st, (uint8_t)gb(d.data(), FLD(DESC_CB_IDX)), RTL_RF_VALID | RTL_RF_EXC);
}
inline Rec fetched(uint32_t n) { return rec(0, n, 0, 0, RTL_RF_VALID | RTL_RF_FETCHED); }
inline Desc rd(uint64_t cb, uint64_t lba) { return mk_desc(RTL_OP_READ, 0, 0, 7, (uint32_t)(cb & 0xFF), 0, lba, amap::DATA_BASE, cb); }

void t_encode();
void t_coremem();
void t_ssd();
void t_ssd_lives();
void t_core_pad_busy();
void t_core_policy();
void t_core_lap();
void t_sb();
void t_sb_cp6();
void t_sb_s2();
void t_sb_detach();
void t_sb_orphan_erase();
void t_sb_narrow();
void t_sb_quality();
void t_sb_share();
void t_sb_late();
void t_sb_reset();
void t_flood_shape();
