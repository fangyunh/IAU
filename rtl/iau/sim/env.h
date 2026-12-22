// env.h: what every IAU2 tile testbench model shares (plan Task 17). The port struct mirrors the tile ports of
// design.md section 1.1, so models never see Verilator types; env.cpp (part b) copies it to and from the RTL.
//
// Cycle contract. Every model has tick(Ports &p, uint64_t now), called once per cycle after the rising edge that ends
// cycle `now`. p then holds the values of that cycle: the tile's outputs as sampled before the edge and the inputs the
// testbench drove. A channel transferred at that edge iff valid && ready in p. tick() takes those transfers and writes
// the testbench inputs it owns for cycle now + 1 into p (a held request keeps its payload while valid && !ready).
// Owners of the input fields: RegBus rg_*, CoreMem mr_ready mrr_* mw_ready, Ssd dq_* dp_ready db_ready.
// Field positions and codes come from the generated rtl/iau/layout/iau2_layout_gen.h (RTL_*), never from literals.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "iau2_layout_gen.h"

namespace iau2 {

using Line = std::array<uint8_t, RTL_LINE_W / 8>;    // one 64-byte line, byte k = bits [8k+7:8k]
using W128 = std::array<uint8_t, RTL_CQE_BITS / 8>;  // dq_wdata, laid out as a CQ entry
using Desc = std::array<uint8_t, RTL_DESC_BITS / 8>;
using Rec = std::array<uint8_t, RTL_REC_BITS / 8>;    // one record position (a record or an exception's second half)

// Little-endian bit fields over byte arrays (w <= 64): gb(d.data(), FLD(DESC_OP)) reads RTL_DESC_OP_LSB, _W.
#define FLD(n) RTL_##n##_LSB, RTL_##n##_W
inline uint64_t gb(const uint8_t *b, unsigned lsb, unsigned w)
{
	uint64_t v = 0;
	for (unsigned i = 0; i < w;) {
		unsigned bit = lsb + i, sh = bit & 7, n = std::min(8 - sh, w - i);
		v |= (uint64_t)((b[bit >> 3] >> sh) & ((1u << n) - 1)) << i;
		i += n;
	}
	return v;
}
inline void pb(uint8_t *b, unsigned lsb, unsigned w, uint64_t v)
{
	for (unsigned i = 0; i < w;) {
		unsigned bit = lsb + i, sh = bit & 7, n = std::min(8 - sh, w - i);
		uint8_t m = (uint8_t)(((1u << n) - 1) << sh);
		b[bit >> 3] = (uint8_t)((b[bit >> 3] & ~m) | (((v >> i) << sh) & m));
		i += n;
	}
}

// An SGL descriptor in memory has the layout of SGL1 inside the command (NVMe base 4.4): offsets from the layout.
constexpr unsigned SGLD_LEN_LSB = RTL_NVC_SGL_LEN_LSB - RTL_NVC_PRP1_LSB, SGLD_TYPE_LSB = RTL_NVC_SGL_TYPE_LSB - RTL_NVC_PRP1_LSB;

inline Desc mk_desc(uint32_t op, uint32_t flags, uint32_t drive, uint32_t count, uint32_t cb_idx, uint32_t nent,
		    uint64_t lba, uint64_t buf, uint64_t cb_arg)
{
	Desc d{};
	pb(d.data(), FLD(DESC_OP), op);
	pb(d.data(), FLD(DESC_FLAGS), flags);
	pb(d.data(), FLD(DESC_DRIVE), drive);
	pb(d.data(), FLD(DESC_COUNT), count);
	pb(d.data(), FLD(DESC_CB_IDX), cb_idx);
	pb(d.data(), FLD(DESC_NENT), nent);
	pb(d.data(), FLD(DESC_LBA), lba);
	pb(d.data(), FLD(DESC_BUF), buf);
	pb(d.data(), FLD(DESC_CB_ARG), cb_arg);
	return d;
}

struct Rng {  // xorshift64*, one stream per model so a seed reproduces a run
	uint64_t s;
	explicit Rng(uint64_t seed = 1) : s(seed * 0x9E3779B97F4A7C15ull + 0x2545F4914F6CDD1Dull) { next(); }
	uint64_t next() { s ^= s >> 12; s ^= s << 25; s ^= s >> 27; return s * 0x2545F4914F6CDD1Dull; }
	uint64_t range(uint64_t lo, uint64_t hi) { return hi <= lo ? lo : lo + next() % (hi - lo + 1); }
	bool pct(int p) { return p > 0 && (int)(next() % 100) < p; }
};

// Build parameters (plan section 5). Must and goal take the ABI sizes from the layout.
struct Build {
	uint32_t slots, nq, qpd, cores, pos, guar, desc_lines, rec_lines, fetch_tile, fetch_core, pt_n;
	uint32_t ndrive() const { return nq / qpd; }
	bool is_must_size() const { return slots >= 16384; }  // the must/goal builds (CP-4 slot count), not the small one
};
inline Build build_must()
{
	return {RTL_MUST_SLOTS, RTL_MUST_DRIVES * RTL_QPD, RTL_QPD, RTL_MUST_CORES, RTL_POS, RTL_GUAR, RTL_DESC_LINES, RTL_REC_LINES, 16, 4,
		RTL_MUST_PT_N};
}
inline Build build_goal() { return {32768, 128, RTL_QPD, 32, RTL_POS, RTL_GUAR, RTL_DESC_LINES, RTL_REC_LINES, 16, 4, 16}; }
inline Build build_small() { return {4, 2, 2, 2, 4, 1, 2, 8, 2, 1, 1}; }
// A SLOTS-limited flood (rand mode) needs more drives than SLOTS fill at QPD x (POS - 1) commands each, and more cores than SLOTS
// fill at the driver's in-flight bound: 17 drives and 9 cores on must, 33 and 18 on goal
inline uint32_t flood_drives(const Build &b) { return b.slots / (b.qpd * (b.pos - 1)) + 1; }
inline uint32_t flood_cores(const Build &b, uint32_t inflight) { return b.slots / inflight + 1; }
// TICK_CYC_MIN = 2 x SWEEP_K x SLOTS x 5/4 (design 5.4): one full sweep at full load, with margin
inline uint64_t tick_cyc_min(const Build &b)
{
	return 2ull * (b.slots < RTL_SWEEP_K_SMALL_BELOW ? RTL_SWEEP_K_SMALL : RTL_SWEEP_K) * b.slots * 5 / 4;
}

struct Clock {  // ns settings to cycles at the run's clock
	double mhz = 1000;
	uint64_t cyc(double ns) const { return (uint64_t)std::llround(ns * mhz / 1000.0); }
};

constexpr uint32_t TB_LBA_SHIFT = 9;  // the bench drives' LBA size: 512 bytes

// A drive as the testbench configured it in the tile (drive registers) and in the SSD model.
struct DriveCfg {
	uint32_t nsid = 1, lba_shift = TB_LBA_SHIFT, max_blocks = 65536, queues = RTL_QPD;
	bool attached = false;
	uint32_t flushes = 0;  // FLUSHes of the core models in flight: one at a time, they carry no field to tell them apart
};

// The bench memory map (core memory and SSD registers); the tile sees only what the registers name.
namespace amap {
constexpr uint64_t CORE_BASE = 0x100000000ull;  // core n's area: CORE_BASE + n * CORE_STRIDE
constexpr uint64_t CORE_STRIDE = 0x1000000ull;  // descriptor ring at +0, record ring at +REC_OFF, scratch at +SCR_OFF
constexpr uint64_t REC_OFF = 0x100000ull;
constexpr uint64_t SCR_OFF = 0x800000ull;       // one 4 KiB page per IO: SGL lists, DSM ranges, pass-through commands
// A core's area holds its own scratch pages and Core::max_inflight is at most 1,856 per core (RTL_REC_LINES bound, core.cpp
// ctor); Core::gen takes the first page from s % SCR_PAGES on that none of the core's tracked IOs holds (one IO may outlive
// SCR_PAGES newer ones: withheld, or resent after a drive reset), so no two tracked IOs of a core share a page; the 16,384 in
// flight of Tasks 21-24 are spread over cores, each with its own area. Scratch content is per IO (SGL/DSM/pass-through lines
// the scoreboard and the drive read back).
constexpr uint64_t SCR_PAGES = 2048;
constexpr uint64_t DATA_BASE = 0x400000000000ull;  // data buffers: addresses only, the tile has no data port
constexpr uint64_t SSD_BAR = 0x700000000000ull, SSD_BAR_STRIDE = 0x10000ull;
}  // namespace amap
// NVMe doorbells of drive d (base spec 3.1.x: SQyTDBL at 0x1000 + 2y * 4, CQyHDBL at 0x1000 + (2y + 1) * 4 with
// CAP.DSTRD = 0); queue q of the tile is drive q / QPD's I/O queue y = q % QPD + 1.
inline uint64_t ssd_sq_db(const Build &b, uint32_t q)
{
	return amap::SSD_BAR + (uint64_t)(q / b.qpd) * amap::SSD_BAR_STRIDE + 0x1000 + 8 * (q % b.qpd + 1);
}
inline uint64_t ssd_cq_db(const Build &b, uint32_t q) { return ssd_sq_db(b, q) + 4; }

// Error sink of every check: "SB <rule> @<cycle>: <what>", counted per rule. Rules S1..S8 (plan Task 17), P for a
// face protocol error a model saw.
struct Report {
	std::map<std::string, uint64_t> n, first;  // per rule: count, cycle of the first failure
	uint64_t total = 0, now = 0;
	int print_max = 20;  // per rule
	void fail(const char *rule, const char *fmt, ...) __attribute__((format(printf, 3, 4)))
	{
		uint64_t k = ++n[rule];
		if (k == 1) {
			first[rule] = now;
		}
		total++;
		if ((int)k > print_max) {
			return;
		}
		va_list ap;
		va_start(ap, fmt);
		printf("SB %s @%llu: ", rule, (unsigned long long)now);
		vprintf(fmt, ap);
		printf("\n");
		va_end(ap);
	}
	// per rule: EVENTS the rule looked at, not IOs (S1/S2 records, S3/S4 commands, S5/S7 record line writes, S6 SQ tails and
	// reads, S8 drains); a clean run must have seen real traffic
	std::map<std::string, uint64_t> chk;
	void checked(const char *rule) { chk[rule]++; }
	uint64_t checks(const char *rule) const
	{
		auto it = chk.find(rule);
		return it == chk.end() ? 0 : it->second;
	}
	void summary() const  // per rule: events checked, then failures and the first failure's cycle
	{
		printf("SB events checked:");
		for (const auto &kv : chk) {
			printf(" %s=%llu", kv.first.c_str(), (unsigned long long)kv.second);
		}
		printf("\n");
		for (const auto &kv : n) {
			printf("SB %s: %llu failures, first @%llu\n", kv.first.c_str(), (unsigned long long)kv.second,
			       (unsigned long long)first.at(kv.first));
		}
	}
	uint64_t count(const char *rule) const
	{
		auto it = n.find(rule);
		return it == n.end() ? 0 : it->second;
	}
};

struct Ports {
	// core face: register access (testbench drives rg_*, the tile answers rg_ready and one rgr per read)
	bool rg_valid = false, rg_write = false;
	uint16_t rg_addr = 0;
	uint8_t rg_be = 0;
	uint64_t rg_wdata = 0;
	bool rg_ready = false, rg_rvalid = false;
	uint64_t rg_rdata = 0;
	// memory face: line reads (tile drives mr_*, the testbench answers on mrr_*, no ready)
	bool mr_valid = false;
	uint64_t mr_line = 0;
	uint8_t mr_tag = 0;
	bool mr_ready = false;
	bool mrr_valid = false;
	uint8_t mrr_tag = 0;
	Line mrr_data{};
	bool mrr_err = false;
	// memory face: line writes, two per record line (write A, then write B = bytes 8-15)
	bool mw_valid = false;
	uint64_t mw_line = 0;
	Line mw_data{};
	uint64_t mw_be = 0;
	bool mw_ready = false;
	// drive face in: SQ and page-list reads, CQ writes (testbench drives)
	bool dq_valid = false, dq_write = false;
	uint64_t dq_addr = 0;
	uint16_t dq_len = 0;
	uint8_t dq_src = 0, dq_tag = 0;
	W128 dq_wdata{};
	bool dq_ready = false;
	// drive face out: read data beats, in request order
	bool dp_valid = false;
	Line dp_data{};
	uint8_t dp_tag = 0;
	bool dp_last = false, dp_err = false, dp_ready = false;
	// drive face out: SSD doorbell writes
	bool db_valid = false;
	uint64_t db_addr = 0;
	uint32_t db_data = 0;
	bool db_ready = false;
};

// The rg channel: register writes and reads in issue order; read data comes back by callback, one rgr per read.
struct RegBus {
	struct Op {
		bool write;
		uint16_t addr;
		uint8_t be;
		uint64_t data;
		std::function<void(uint64_t)> cb;
	};
	std::deque<Op> q;
	std::deque<std::function<void(uint64_t)>> rd;  // reads taken by the tile, waiting for rgr
	Report *rep = nullptr;
	uint64_t writes = 0, reads = 0;

	void write(uint32_t addr, uint64_t data, uint8_t be = 0xFF) { q.push_back({true, (uint16_t)addr, be, data, nullptr}); }
	void write32(uint32_t addr, uint32_t v)  // a u32 field: its half of the 8-byte word
	{
		write(addr & ~7u, (uint64_t)v << (8 * (addr & 4)), (uint8_t)(0x0F << (addr & 4)));
	}
	void read(uint32_t addr, std::function<void(uint64_t)> cb) { q.push_back({false, (uint16_t)addr, 0, 0, std::move(cb)}); }
	bool idle() const { return q.empty() && rd.empty(); }
	void tick(Ports &p, uint64_t)
	{
		if (p.rg_valid && p.rg_ready) {
			if (!q.front().write) {
				rd.push_back(std::move(q.front().cb));
				reads++;
			} else {
				writes++;
			}
			q.pop_front();
		}
		if (p.rg_rvalid) {
			if (rd.empty()) {
				if (rep) {
					rep->fail("P", "rgr with no register read outstanding");
				}
			} else {
				auto cb = std::move(rd.front());
				rd.pop_front();
				if (cb) {
					cb(p.rg_rdata);
				}
			}
		}
		p.rg_valid = !q.empty();
		if (p.rg_valid) {
			p.rg_write = q.front().write;
			p.rg_addr = q.front().addr;
			p.rg_be = q.front().be;
			p.rg_wdata = q.front().data;
		}
	}
};

}  // namespace iau2
