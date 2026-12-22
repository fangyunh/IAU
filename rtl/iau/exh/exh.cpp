// exh.cpp: the exhaustive small-build checker (plan Task 23): deadlock freedom and no lost or duplicated slot.
//   exh --config E1|E1b|E2..E6 [--max-depth D] [--out DIR] [--max-sec S] [--fault slot_cons|lose_cqe] [--path "ACT ACT ..."]
//   exh --seed e1_resend|e5_reset|e6_cp6 [--max-depth D] [--out DIR] [--max-sec S]   (a directed prefix, then the bounded search)
//   exh --spike   (save to memory, restore, step: the restore reproduces every output and model, plan Task 23 step 1)
// E1b is E1 on a drive of one queue (STATE 1 on queue 0 only): 4 slots fill its 3 entries of room (POS 4, B-068). E4 adds a
// doorbell stall (the drive takes no doorbell, db_ready 0, once per run) so an ABORT can land between an append and its announce.
// The small build (SLOTS 4, NQ 2 = one drive of two queues, CORES 2, POS 4, GUAR 1, DESC_LINES 2, REC_LINES 8, FETCH_TILE 2,
// FETCH_CORE 1, PT_N 1) with every bound SVA, inside the tile tb's models (Env: Core, CoreMem, Ssd, Sb) in manual mode: a core
// writes a descriptor or rings only when an action says so (react off, no workload, no doorbell timer; it rings by itself only
// with a full ring, as the driver), the memory answers a line read only when an action names its tag, the SSD reads one SQ entry
// or completes one command only when an action says so. Records are read by the cores as they arrive (Core::poll).
// Search: depth first over the actions of the configuration (plan Task 23 table). Each action is applied, then the tile is
// clocked until quiet: no face carries anything and the serialized RTL state repeats with period 2 (the store phase), at most
// QUIET_MAX cycles (no quiet: a deadlock or livelock finding). A pair applies two actions of different faces in the same cycle.
// A state is the 64-bit hash of (the Verilator --savable state of the tile and its SVA with the input payloads zeroed, the
// environment state: the core memory lines that can still be read, outstanding line reads, core ring counters and state, SSD
// queues and commands, records not yet answered, control answers outstanding, budgets used). Iterative deepening: round d
// searches every path of at most d actions with a fresh visited set (the smallest depth per state, a state reached shallower is
// searched again); a round that cuts no state at its bound is a fixpoint (closed), else the result is the last complete round.
// In every visited state: no scoreboard failure (Sb rules as they apply online, among them S1, S4, S5, S6), no SVA firing (among
// them a_slot_cons, checked every cycle). From every new state a deterministic drain (no new submits; the memory answers and the
// SSD reads and completes everything; every notice is answered GIVEUP, every BUSY resent; a down drive is reset; ticks run) must
// reach idle within DRAIN_MAX cycles with every slot free and none quarantined, then Sb::drain (S8) and Sb::finish (S1) pass.
// Restore: the RTL from its --savable bytes, the models by copy (they keep their addresses, so the references between them hold).
// Purpose reach (plan table column Purpose): every configuration names the events and state predicates its purpose needs; one
// not reached in the run fails it. Reach is tracked per path and not hashed (a state reached by two paths keeps the first one's
// marks), so "reached" is exact and "not reached" may miss a merged path.
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <new>
#include <string>
#include <unordered_map>
#include <vector>

#include "Viau2_tile.h"
#include "Viau2_tile___024root.h"
#include "scen_tk.h"
#include "verilated.h"
#include "verilated_save.h"

namespace iau2 {
namespace {

constexpr uint64_t QUIET_MAX = 200, DRAIN_MAX = 2000, DRAIN_QUIET = 4, NEVER = 1ull << 50;  // DRAIN_QUIET: then the settle's fixpoint check
constexpr uint64_t QUIET_FIRST = 6;  // settle: quiet face cycles before the state bytes are first compared
constexpr uint32_t IO_MAX = 3;       // IOs per core (plan)
constexpr uint32_t RES_MAX = 2;      // BUSY resends per core
constexpr uint32_t ERR_MAX = 2;      // error completions per run (E2)
constexpr uint32_t TIME_MAX = 4;     // ticks per run (E3)
constexpr uint64_t HOLD = 8;         // HOLD_CYC: records of one core within 8 cycles share a line
constexpr uint64_t T_TIME = 64;      // TICK_CYC while a TIME action runs: one tick, then 0 (watchdog off between actions)
constexpr uint64_t T_DRAIN = 200;    // TICK_CYC in the drain
const uint64_t CBS[2] = {0x0123456789ABCDEFull, 0x7EDCBA9876543210ull};  // the cb_arg set, shared by both cores (SUB)
constexpr uint32_t D0 = 0;           // the small build's one drive

// Memory streams for the --savable state, kept for the whole run (each Verilated stream allocates a 256 KiB buffer). The whole
// state (about 9 KiB) fits one buffer, so the load stream never refills.
struct MemSave : VerilatedSerialize {
	std::vector<uint8_t> v;
	void begin() { v.clear(); m_isOpen = true; m_cp = m_bufp; header(); }
	void flush() override { v.insert(v.end(), m_bufp, m_cp); m_cp = m_bufp; }
	void done() { trailer(); flush(); }
};
struct MemLoad : VerilatedDeserialize {
	bool begin(const std::vector<uint8_t> &v)
	{
		if (v.size() + bufferInsertSize() > bufferSize()) {
			return false;
		}
		m_isOpen = true;
		memcpy(m_bufp, v.data(), v.size());
		m_cp = m_bufp;
		m_endp = m_bufp + bufferSize();
		header();
		return true;
	}
	void fill() override {}
	void done() { trailer(); }
};

struct Ser {  // environment state bytes for the hash
	std::vector<uint8_t> b;
	void raw(const void *p, size_t n) { b.insert(b.end(), (const uint8_t *)p, (const uint8_t *)p + n); }
	template <class T> void put(T v) { raw(&v, sizeof v); }
};
uint64_t h64(const std::vector<uint8_t> &v, uint64_t h)
{
	size_t i = 0;
	for (; i + 8 <= v.size(); i += 8) {
		uint64_t w;
		memcpy(&w, v.data() + i, 8);
		h = (h ^ w) * 0x9E3779B97F4A7C15ull;
		h ^= h >> 29;
	}
	for (; i < v.size(); i++) {
		h = (h ^ v[i]) * 0x100000001B3ull;
	}
	h ^= h >> 33;
	h *= 0xFF51AFD7ED558CCDull;
	return h ^ (h >> 33);
}

}  // namespace

// Private state of the models (friend of Env, Core, CoreMem, Ssd).
struct ExhPeek {
	static Viau2_tile &top(Env &e) { return *e.top; }
	static uint64_t &det_prev(Env &e) { return e.det_prev; }
	static bool &sva_seen(Env &e) { return e.sva_seen; }
	static std::vector<uint8_t> tags(const CoreMem &m)
	{
		std::vector<uint8_t> t;
		for (const auto &r : m.rds) {
			t.push_back(r.tag);
		}
		std::sort(t.begin(), t.end());
		return t;
	}
	static void answer(CoreMem &m, int tag)  // one outstanding read answered in the next cycle; tag < 0: all
	{
		for (auto &r : m.rds) {
			if (tag < 0 || r.tag == tag) {
				r.due = 0;
			}
		}
	}
	// Core memory as far as it can still be read: per core the descriptor lines from its FETCHED count to its write position
	// (lines below were fetched and are read again by nothing; the cores' records are read as they arrive, and S5 checks that every
	// record line is written once per lap, in order, whole: so the record rings hold no state at quiet), and every line with a read
	// outstanding, with its tag.
	static void ser(Ser &s, const CoreMem &m, const std::vector<std::unique_ptr<Core>> &cores, uint32_t desc_lines)
	{
		for (const auto &c : cores) {
			for (uint64_t l = c->fetched; l < (c->pos + 1) / 2; l++) {
				s.raw(m.line((c->desc_base >> 6) + l % desc_lines).data(), 64);
			}
		}
		std::vector<std::pair<uint8_t, uint64_t>> r;
		for (const auto &x : m.rds) {
			r.push_back({x.tag, x.line});
		}
		std::sort(r.begin(), r.end());
		s.put((uint32_t)r.size());
		for (const auto &x : r) {
			s.put(x.first);
			s.put(x.second);
			s.raw(m.line(x.second).data(), 64);
		}
	}
	static void ser(Ser &s, const Ssd &d)
	{
		for (const Ssd::Q &q : d.qs) {
			s.put(q.on);
			s.put(q.phase);
			s.put(q.gen);
			s.put(q.tail);
			s.put(q.rd_req);
			s.put(q.rd_pos);
			s.put(q.cq_tail);
			s.put(q.cq_head);
			s.put(q.k);
			s.put((uint32_t)q.act.size());
			for (const auto &kv : q.act) {
				s.put(kv.first);
				s.put(kv.second.pos);
				s.raw(kv.second.b, 64);
				s.put(kv.second.list_n);
				s.put(kv.second.list_got);
				s.put(kv.second.held);
			}
		}
		s.put(d.next_tag);
		s.put((uint32_t)(d.out.size() + d.rds.size() + d.due.size() + d.cur_v));  // 0 at quiet
	}
	static std::vector<std::pair<int, uint64_t>> cmds(const Ssd &d)  // (queue, k) of the commands read and not completed
	{
		std::vector<std::pair<int, uint64_t>> v;
		for (int q = 0; q < (int)d.qs.size(); q++) {
			for (const auto &kv : d.qs[q].act) {
				if (!kv.second.held) {
					v.push_back({q, kv.first});
				}
			}
		}
		return v;
	}
	static bool unread(const Ssd &d, int q) { return d.qs[q].on && d.qs[q].rd_req != d.qs[q].tail; }
	static bool read_io(const Ssd &d, uint64_t lba, uint64_t buf)  // a command of this IO (by SLBA or data pointer) read, not completed
	{
		for (const Ssd::Q &q : d.qs) {
			for (const auto &kv : q.act) {
				if (kv.second.key == lba) {
					return true;
				}
				for (int o = 0; o < 64; o += 8) {
					uint64_t w;
					memcpy(&w, kv.second.b + o, 8);
					if (w == buf) {
						return true;
					}
				}
			}
		}
		return false;
	}
	static void drop(Ssd &d, int q, uint64_t k) { d.qs[q].act.erase(k); }  // fault lose_cqe: completed, no CQE written
	static void ser(Ser &s, const Core &c)
	{
		s.put((int)c.st);
		s.put(c.pos);
		s.put(c.rung);
		s.put(c.rhead);
		s.put(c.fetched);
		s.put(c.reg_rd);
		s.put((uint32_t)(c.cookies.size() + c.wq.size() + c.rq.size() + c.ah.size() + c.ios.size()));  // 0 in the search
	}
	static void exc(Core &c, const Rec &r, const Rec &x, uint64_t now) { c.exc_rec(r, x, now); }
	static void resend(Core &c, const Desc &d, uint64_t at) { c.wq.push_back({at, d}); }  // as exc_rec's BUSY, with the copy taken at the read
	static void poll_at(Core &c, uint64_t t) { c.next_reg = t; }
	static bool idle(const Core &c) { return c.wq.empty() && c.rq.empty() && c.ah.empty() && c.pos == c.rung && !c.reg_rd; }
};

namespace {

enum K : uint8_t { SUB, DB, FET, SQRD, CPL, CPLE, RES, RETRY, GIVEUP, TIME, ABORT, DOWN, QDEL, QCRE, RALL, GALL, DETACH, REG, STALL,
		  UNSTALL, NK };
const char *const KN[NK] = {"SUB", "DB", "FET", "SQRD", "CPL", "CPLE", "RES", "RETRY", "GIVEUP", "TIME", "ABORT", "DOWN", "QDEL",
			   "QCRE", "RALL", "GALL", "DETACH", "REG", "STALL", "UNSTALL"};
struct Act {
	uint8_t k = NK, a = 0;  // a: core, queue, tag or record index
	uint32_t b = 0;         // b: cb_arg index or command k
};
struct Step {
	Act x, y;
	bool pair = false;
};
std::string str(const Act &a) { return std::string(KN[a.k]) + std::to_string(a.a) + "." + std::to_string(a.b); }
std::string str(const Step &s) { return s.pair ? str(s.x) + "+" + str(s.y) : str(s.x); }
bool parse(const std::string &t, Act &a)
{
	for (int k = 0; k < NK; k++) {
		size_t n = strlen(KN[k]);
		unsigned x, y;
		if (t.compare(0, n, KN[k]) == 0 && sscanf(t.c_str() + n, "%u.%u", &x, &y) == 2) {
			a = {(uint8_t)k, (uint8_t)x, y};
			return true;
		}
	}
	return false;
}

struct Pend {  // a BUSY, ERROR or TIMEOUT record a core read and has not reacted to (BUSY: the descriptor at its position)
	uint8_t core, kind;
	Rec r, x;
	Desc d;
};
struct X {  // the checker's own environment state
	uint8_t nsub[2] = {}, nres[2] = {}, nab[2] = {}, ndet[2] = {}, nreg[2] = {}, nerr = 0, ntime = 0, ncookie = 0;
	bool down = false, down_ans = false, qdel = false, qcre = false, rall = false, gall = false;
	uint8_t nstall = 0;
	bool stalled = false;  // E4: the drive takes no doorbell (db_ready 0)
	std::vector<Pend> pend;
	std::vector<uint64_t> wait_ans;  // cookies of control descriptors whose answer was not read
	// purpose reach only, never hashed (per path): per core, bit i = IO i
	uint8_t busied[2] = {}, resq[2] = {}, resref[2] = {}, ended[2] = {}, rtq[2] = {}, rrq[2] = {}, rdany[2] = {};
	uint64_t respos[2][IO_MAX] = {};
	int8_t abb[2] = {-1, -1};  // the cb_arg index of the core's ABORT
	void ser(Ser &s) const
	{
		s.raw(nsub, 2);
		s.raw(nres, 2);
		s.raw(nab, 2);
		s.raw(ndet, 2);
		s.raw(nreg, 2);
		s.put(nerr);
		s.put(ntime);
		s.put(ncookie);
		uint8_t f = down | down_ans << 1 | qdel << 2 | qcre << 3 | rall << 4 | gall << 5 | stalled << 6;
		s.put(f);
		s.put(nstall);
		s.put((uint32_t)pend.size());
		s.put((uint32_t)wait_ans.size());
		for (const Pend &p : pend) {
			s.put(p.core);
			s.put(p.kind);
			s.raw(p.r.data(), p.r.size());
			s.raw(p.x.data(), p.x.size());
			s.raw(p.d.data(), p.d.size());
		}
		for (uint64_t c : wait_ans) {
			s.put(c);
		}
	}
};

struct Cfg {
	std::string name;
	bool oneq = false, err = false, time = false, abort = false, reset = false, detach = false;
};
bool config(const std::string &n, Cfg &c)
{
	c.name = n;
	c.oneq = n == "E1b";
	c.err = n == "E2";
	c.time = n == "E3";
	c.abort = n == "E4";
	c.reset = n == "E5";
	c.detach = n == "E6";
	return n == "E1" || c.oneq || c.err || c.time || c.abort || c.reset || c.detach;
}

// ---- purpose reach: events of a transition (E_) and predicates of a new state (P_)
enum R : uint8_t { E_FINAL, E_BUSY, E_BUSY_FULL, E_BUSY_ROOM, E_RES_ADM, E_RES_READ, E_RES_FIN, E_ERR, E_RETRY_ERR, E_GIVEUP_ERR,
		   E_RETRY_READ, E_TMO, E_RETRY_TMO, E_GIVEUP_TMO, E_LATE, E_QUAR_DOWN, E_ABORTED, E_ABORT_CANCEL, E_ABORT_AFTER_ANN,
		   E_DOWN_INFLIGHT, E_QDEL_INFLIGHT, E_RALL_RESET, E_GALL_RESET, E_GALL_DEAD, E_RESET_BOTH, E_RALL_RESEND_READ,
		   E_DETACH_INFLIGHT, E_REG_ORPH, E_LATE_AFTER_REG, E_BUSY_REREG_ORPH, P_FULL, P_ROOM0, P_SQWRAP, P_QUAR, P_ORPHAN, R_N };
const char *const RN[R_N] = {
	"final record", "BUSY", "BUSY with every slot in use", "BUSY with a slot free (queue room 0)", "BUSY resend admitted",
	"BUSY resend read by the drive", "BUSY resend final record", "ERROR notice", "RETRY of an ERROR", "GIVEUP of an ERROR",
	"RETRY resend read by the drive", "TIMEOUT notice", "RETRY of a TIMEOUT", "GIVEUP of a TIMEOUT", "late completion (LATE)",
	"quarantine released", "ABORTED record", "ABORT cancels (answer bit 0 = 0)", "ABORT of an announced IO (runs on)",
	"DRIVE_DOWN answered with slots in use", "queues deleted with slots in use", "reset-form RETRY_ALL answered",
	"reset-form GIVEUP_ALL answered", "dead-form GIVEUP_ALL answered", "reset-form walk with IOs of both cores",
	"RETRY_ALL resend read by the drive", "DETACH with slots in use", "register again with orphans quarantined",
	"orphan's late completion after the re-registration", "BUSY to a re-registered core with orphans (CP-6 window)",
	"every slot in use", "queue room 0", "SQ wrap (more than POS appends)", "a slot quarantined", "an orphan quarantined"};
// the plan table's Purpose column per configuration (queue room: E1b, as 2 queues of 3 room need 5 slots, B-068)
std::vector<R> purposes(const std::string &n)
{
	if (n == "E1") return {E_FINAL, P_FULL, E_BUSY_FULL, E_RES_ADM};
	if (n == "E1b") return {E_FINAL, P_ROOM0, E_BUSY_ROOM, P_SQWRAP};
	if (n == "E2") return {E_ERR, E_RETRY_ERR, E_GIVEUP_ERR, E_RETRY_READ};
	if (n == "E3") return {E_TMO, E_RETRY_TMO, E_GIVEUP_TMO, E_LATE, P_QUAR, E_QUAR_DOWN};
	if (n == "E4") return {E_ABORT_CANCEL, E_ABORTED, E_ABORT_AFTER_ANN};
	if (n == "E5") return {E_DOWN_INFLIGHT, E_QDEL_INFLIGHT, E_RALL_RESET, E_GALL_RESET, E_GALL_DEAD};
	if (n == "E6") return {E_DETACH_INFLIGHT, P_ORPHAN, E_REG_ORPH, E_LATE_AFTER_REG};
	return {};
}
// seeded searches: a directed prefix into a case thin at the bound, then the full bounded search from there
struct Seed {
	const char *name, *cfg, *prefix;
	std::vector<R> want;
};
const Seed SEEDS[] = {
	{"e1_resend", "E1", "SUB0.0 DB0.0 SUB0.0 SUB0.0 FET0.0 SUB1.0 SUB1.0 DB1.0+FET0.0 FET0.0", {E_RES_ADM, E_RES_READ, E_RES_FIN}},
	{"e5_reset", "E5", "SUB0.0 SUB1.0 DB0.0 DB1.0+FET0.0 FET0.0 SQRD0.0 SQRD1.0 DOWN0.0 DB0.0 FET0.0", {E_RESET_BOTH, E_RALL_RESEND_READ}},
	{"e6_cp6", "E6", "SUB0.0 SUB0.0 SUB1.0 DETACH1.0 FET0.0 REG1.0", {E_BUSY_REREG_ORPH}},
};

template <class T> void put_back(T &d, const T &s)  // copy in place: the object keeps its address (C++20 transparent replacement)
{
	d.~T();
	::new ((void *)&d) T(s);
}

struct Snap {
	std::vector<uint8_t> rtl;
	Report rep;
	std::vector<DriveCfg> dr;
	CoreMem mem;
	Ssd ssd;
	Sb sb;
	RegBus bus;
	std::vector<Core> cores;
	Ports p;
	uint64_t now, det_prev, det_n[RTL_CORES_MAX];
	bool sva_seen;
	X x;
	Snap(Env &e, const X &x_, std::vector<uint8_t> r)
		: rtl(std::move(r)), rep(e.rep), dr(e.dr), mem(e.mem), ssd(e.ssd), sb(e.sb), bus(e.bus), p(e.p), now(e.now),
		  det_prev(ExhPeek::det_prev(e)), sva_seen(ExhPeek::sva_seen(e)), x(x_)
	{
		for (auto &c : e.cores) {
			cores.push_back(*c);
		}
		memcpy(det_n, e.det_n, sizeof det_n);
	}
};

struct Exh {
	Env &e;
	Cfg cfg;
	X x;
	std::string fault;
	bool fault_done = false;
	uint32_t max_depth = 40, lim = 40;  // lim: this deepening round's bound
	double max_sec = 7200;
	std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
	// 64-bit state keys: at about 2e6 states per round a collision has odds of about n^2 / 2^65 = 1e-7 (it could only prune a state)
	std::unordered_map<uint64_t, uint8_t> vis;  // state hash -> smallest depth reached
	uint64_t states = 0, transitions = 0, cut = 0, drains = 0, revisits = 0, drain_max = 0, settle_max = 0;
	uint32_t depth_max = 0;
	bool timed_out = false;
	std::vector<std::string> path;
	uint64_t nviol = 0, ndead = 0, nfound = 0;
	bool verbose = false;
	FILE *ff = nullptr;  // findings, written as found (a killed run keeps them)
	// purpose reach: bits of this transition; per item the transitions (events) or new states (predicates) showing it, first
	// depth (-1: never) and first path, over all rounds
	uint64_t ev = 0, rn[R_N] = {};
	int rf[R_N];
	std::string rp[R_N];
	bool in_drain = false, pre_full = false, pre_room0 = false, pre_ro[2] = {};
	uint32_t pre_late = 0, pre_quar = 0;

	Exh(Env &e_, const Cfg &c) : e(e_), cfg(c)
	{
		for (int k = 0; k < R_N; k++) {
			rf[k] = -1;
		}
		for (uint32_t i = 0; i < e.cores.size(); i++) {
			e.cores[i]->on_rec = [this, i](const Rec &r, const Rec *x2) { rec(i, r, x2); };
		}
	}

	Core &core(uint32_t c) const { return *e.cores[c]; }
	MemSave sv;
	MemLoad ld;
	std::vector<uint8_t> rtl()
	{
		sv.begin();
		sv << ExhPeek::top(e);
		sv.done();
		return sv.v;
	}
	// The state bytes with the input payloads zeroed: at quiet every valid is low, the payloads are the last transfer's (the
	// models drive them again before the tile can take any), so they are not state
	std::vector<uint8_t> rtl_canon()
	{
		Viau2_tile &t = ExhPeek::top(e);
		auto keep = std::make_tuple(t.rg_write, t.rg_addr, t.rg_be, t.rg_wdata, t.mrr_tag, t.mrr_err, t.dq_write, t.dq_addr, t.dq_len,
					    t.dq_src, t.dq_tag);
		VlWide<16> md = t.mrr_data;
		VlWide<4> dw = t.dq_wdata;
		t.rg_write = t.rg_be = t.mrr_tag = t.mrr_err = t.dq_write = t.dq_src = t.dq_tag = 0;
		t.rg_addr = t.dq_len = 0;
		t.rg_wdata = t.dq_addr = 0;
		for (int i = 0; i < 16; i++) {
			t.mrr_data[i] = 0;
		}
		for (int i = 0; i < 4; i++) {
			t.dq_wdata[i] = 0;
		}
		std::vector<uint8_t> v = rtl();
		std::tie(t.rg_write, t.rg_addr, t.rg_be, t.rg_wdata, t.mrr_tag, t.mrr_err, t.dq_write, t.dq_addr, t.dq_len, t.dq_src, t.dq_tag) = keep;
		t.mrr_data = md;
		t.dq_wdata = dw;
		return v;
	}
	void load(const std::vector<uint8_t> &v)
	{
		if (!ld.begin(v)) {
			fprintf(stderr, "EXH FAIL the tile state (%zu bytes) does not fit the load buffer\n", v.size());
			exit(2);
		}
		ld >> ExhPeek::top(e);
		ld.done();
	}
	Snap snap() { return Snap(e, x, rtl()); }
	void restore(const Snap &s)
	{
		load(s.rtl);
		e.rep = s.rep;
		e.dr = s.dr;
		e.mem = s.mem;
		put_back(e.ssd, s.ssd);
		put_back(e.sb, s.sb);
		e.bus = s.bus;
		for (size_t i = 0; i < e.cores.size(); i++) {
			put_back(*e.cores[i], s.cores[i]);
		}
		e.p = s.p;
		e.now = s.now;
		ExhPeek::det_prev(e) = s.det_prev;
		ExhPeek::sva_seen(e) = s.sva_seen;  // Verilated::gotError() needs no reset: the context (gotError, errorCount) is part of the
		                                    // --savable bytes (the root's deserializer reads vlSymsp->_vm_contextp__)
		memcpy(e.det_n, s.det_n, sizeof s.det_n);
		x = s.x;
	}
	std::vector<uint8_t> quiet_rtl;  // the canonical state bytes of the last settle's fixpoint
	uint64_t hash(bool fresh_rtl = true)
	{
		Ser s;
		ExhPeek::ser(s, e.mem, e.cores, e.cfg.b.desc_lines);
		ExhPeek::ser(s, e.ssd);
		for (auto &c : e.cores) {
			ExhPeek::ser(s, *c);
		}
		for (const DriveCfg &d : e.dr) {
			s.put(d.attached);
		}
		x.ser(s);
		// the scoreboard's counts: a path merging into an earlier state with other scoreboard state gets its own drain and Sb::finish
		const Sb &b = e.sb;
		for (uint64_t v : {b.finals, b.busy, b.bad, b.notices, b.cmds, b.answers, (uint64_t)b.live()}) {
			s.put(v);
		}
		return h64(s.b, h64(fresh_rtl ? rtl_canon() : quiet_rtl, 0x243F6A8885A308D3ull));
	}
	bool bad() const { return e.rep.total != 0 || Verilated::gotError(); }
	std::string why() const
	{
		std::string w = Verilated::gotError() ? "SVA" : "";
		for (const auto &kv : e.rep.n) {
			if (kv.first != "SVA" || w.empty()) {
				w += (w.empty() ? "" : ",") + kv.first;
			}
		}
		return w;
	}
	uint8_t inuse() const { return ExhPeek::top(e).rootp->iau2_tile__DOT__u_st__DOT__inuse_q; }
	// tile internals the purpose predicates read (exh.vlt makes them public): counters, queue room, SQ appends of the small build
#define EXH_CNT(n) ((uint32_t)r->iau2_tile__DOT__u_rg__DOT__g_cnt__BRA__##n##__KET____DOT__c_hi << 16 | r->iau2_tile__DOT__u_rg__DOT__g_cnt__BRA__##n##__KET____DOT__c_lo)
	static_assert(RTL_CNT_LATE == 4 && RTL_CNT_QUARANTINED == 5, "exh reads counters 4 and 5 by name");
	uint32_t late() const { auto *r = ExhPeek::top(e).rootp; return EXH_CNT(4); }
	uint32_t quar() const { auto *r = ExhPeek::top(e).rootp; return EXH_CNT(5); }
#undef EXH_CNT
	uint32_t room(int q) const
	{
		auto *r = ExhPeek::top(e).rootp;
		return q ? r->iau2_tile__DOT__u_qt__DOT__g_q__BRA__1__KET____DOT__room_r : r->iau2_tile__DOT__u_qt__DOT__g_q__BRA__0__KET____DOT__room_r;
	}
	uint32_t appended(int q) const
	{
		auto *r = ExhPeek::top(e).rootp;
		return q ? r->iau2_tile__DOT__u_qt__DOT__g_q__BRA__1__KET____DOT__app_r : r->iau2_tile__DOT__u_qt__DOT__g_q__BRA__0__KET____DOT__app_r;
	}

	// ---- purpose reach
	static uint64_t io_lba(int c, int i) { return 0x1000ull * (c * 8 + i + 1); }  // as SUB writes them
	static uint64_t io_buf(int c, int i) { return amap::DATA_BASE + ((uint64_t)c << 24) + ((uint64_t)i << 12); }
	bool busy_pending(int c, uint32_t i) const
	{
		for (const Pend &p : x.pend) {
			if (p.core == c && p.kind == RTL_X_BUSY && gb(p.r.data(), FLD(REC_CB_IDX)) == i) {
				return true;
			}
		}
		return false;
	}
	bool room0() const  // a created queue (E1b: queue 0 only) with room 0
	{
		bool z = false;
		for (int q = 0; q < (int)e.dr[D0].queues; q++) {
			z |= room(q) == 0;
		}
		return z;
	}
	uint8_t live_ios(int c) const { return (uint8_t)(((1u << x.nsub[c]) - 1) & ~x.ended[c]); }
	bool rereg_orph(uint32_t c) const { return x.nreg[c] && core(c).st == Core::ACTIVE && quar() > 0 && !x.ndet[1 - c]; }
	void evset(R k) { ev |= 1ull << k; }
	void note(uint32_t c, const Rec &r, const Rec *xr)  // a record the core read (not in a drain)
	{
		uint64_t cb = gb(r.data(), FLD(REC_CB_ARG));
		uint32_t i = (uint32_t)gb(r.data(), FLD(REC_CB_IDX));
		bool io = (cb == CBS[0] || cb == CBS[1]) && i < IO_MAX;
		if (!xr) {
			if ((cb >> 56) == 0xC0) {  // a control answer of ours
				if (std::find(x.wait_ans.begin(), x.wait_ans.end(), cb) == x.wait_ans.end()) {
					return;
				}
				uint8_t op = (uint8_t)(cb >> 40);
				uint32_t cd = (uint32_t)gb(r.data(), FLD(REC_CDW0));
				uint16_t st = (uint16_t)gb(r.data(), FLD(REC_STATUS));
				if (op == RTL_OP_ABORT) {
					bool match = false;  // an IO of this core and cb_arg, not ended, not waiting as a BUSY: at the drive or announced
					for (uint32_t j = 0; j < x.nsub[c]; j++) {
						match |= x.abb[c] >= 0 && (int)((c + j) % 2) == x.abb[c] && !(x.ended[c] >> j & 1) && !busy_pending((int)c, j);
					}
					if (!(cd & 1)) {
						evset(E_ABORT_CANCEL);
					} else if (match) {
						evset(E_ABORT_AFTER_ANN);
					}
				} else if (op == RTL_OP_DRIVE_DOWN && inuse()) {
					evset(E_DOWN_INFLIGHT);
				} else if (op == RTL_OP_DRIVE_RETRY_ALL || op == RTL_OP_DRIVE_GIVEUP_ALL) {
					bool rall = op == RTL_OP_DRIVE_RETRY_ALL;
					if (x.qcre && (!rall || (st & 0x7FFE) == 0)) {
						evset(rall ? E_RALL_RESET : E_GALL_RESET);
						bool both = true;
						for (int k = 0; k < 2; k++) {
							bool any = false;
							for (uint32_t j = 0; j < x.nsub[k]; j++) {
								any |= (live_ios(k) >> j & 1) && !busy_pending(k, j);
							}
							both &= any;
						}
						if (both) {
							evset(E_RESET_BOTH);
						}
						for (int k = 0; rall && k < 2; k++) {
							x.rrq[k] = live_ios(k);
						}
					} else if (!x.qcre && !rall) {
						evset(E_GALL_DEAD);
					}
				}
			} else if (io) {
				evset(E_FINAL);
				x.ended[c] |= (uint8_t)(1u << i);
				if (x.busied[c] >> i & 1) {
					evset(E_RES_FIN);
				}
			}
			return;
		}
		uint8_t kind = (uint8_t)gb(xr->data(), FLD(EXC_KIND));
		if (kind == RTL_X_BUSY) {
			evset(E_BUSY);
			bool full = pre_full || inuse() == (1u << e.cfg.b.slots) - 1;  // before the transition or at the record
			if (full) {
				evset(E_BUSY_FULL);
			} else if (pre_room0 || room0()) {
				evset(E_BUSY_ROOM);
			}
			if (pre_ro[c]) {
				evset(E_BUSY_REREG_ORPH);
			}
			if (io) {
				x.busied[c] |= (uint8_t)(1u << i);
				if (x.resq[c] >> i & 1) {
					x.resref[c] |= (uint8_t)(1u << i);
				}
			}
		} else if (kind == RTL_X_ERROR) {
			evset(E_ERR);
		} else if (kind == RTL_X_TIMEOUT) {
			evset(E_TMO);
		} else if (kind == RTL_X_ABORTED) {
			evset(E_ABORTED);
			if (io) {
				x.ended[c] |= (uint8_t)(1u << i);
			}
		}
	}
	void pre()
	{
		ev = 0;
		pre_full = inuse() == (1u << e.cfg.b.slots) - 1;
		pre_room0 = room0();
		pre_late = late();
		pre_quar = quar();
		for (uint32_t c = 0; c < 2; c++) {
			pre_ro[c] = rereg_orph(c);
		}
	}
	void post()  // after a clean transition: the events read from counters and the drive's commands
	{
		if (late() > pre_late) {
			evset(E_LATE);
			if (x.nreg[0] || x.nreg[1]) {
				evset(E_LATE_AFTER_REG);
			}
		}
		if (quar() < pre_quar) {
			evset(E_QUAR_DOWN);
		}
		for (int c = 0; c < 2; c++) {
			for (int i = 0; i < (int)IO_MAX; i++) {
				uint8_t b = (uint8_t)(1u << i);
				if ((x.resq[c] & b) && core(c).fetched > (x.respos[c][i] >> 1)) {  // the resend's line fetched: admitted unless BUSY again
					x.resq[c] &= (uint8_t)~b;
					if (!(x.resref[c] & b)) {
						evset(E_RES_ADM);
					}
				}
				bool rd = ExhPeek::read_io(e.ssd, io_lba(c, i), io_buf(c, i));
				if ((x.busied[c] & b) && !(x.rdany[c] & b) && rd) {
					x.rdany[c] |= b;
					evset(E_RES_READ);
				}
				if ((x.rtq[c] & b) && rd) {
					x.rtq[c] &= (uint8_t)~b;
					evset(E_RETRY_READ);
				}
				if ((x.rrq[c] & b) && rd) {
					x.rrq[c] &= (uint8_t)~b;
					evset(E_RALL_RESEND_READ);
				}
			}
		}
	}
	uint64_t preds() const  // the predicates of a state
	{
		uint64_t pr = 0;
		auto set = [&](R k, bool v) { pr |= (uint64_t)v << k; };
		set(P_FULL, inuse() == (1u << e.cfg.b.slots) - 1);
		set(P_QUAR, quar() > 0);
		set(P_ROOM0, room0());
		for (int q = 0; q < (int)e.dr[D0].queues; q++) {
			set(P_SQWRAP, appended(q) > e.cfg.b.pos);
		}
		for (uint32_t c = 0; c < 2; c++) {
			set(P_ORPHAN, x.ndet[c] && (core(c).st == Core::DETACHED || x.nreg[c]) && quar() > 0);
		}
		return pr;
	}
	std::string spath(const std::string &last) const
	{
		std::string p;
		for (const auto &s : path) {
			p += s + " ";
		}
		return p + last;
	}
	void hit(uint64_t bits, uint32_t d, const std::string &last)
	{
		for (int k = 0; k < R_N; k++) {
			if (bits >> k & 1) {
				rn[k]++;
				if (rf[k] < 0 || (int)d < rf[k]) {
					rf[k] = (int)d;
					rp[k] = spath(last);
				}
			}
		}
	}
	std::string names(uint64_t bits) const
	{
		std::string s;
		for (int k = 0; k < R_N; k++) {
			if (bits >> k & 1) {
				s += (s.empty() ? "" : "; ") + std::string(RN[k]);
			}
		}
		return s;
	}

	// ---- the cores' records: BUSY and notices wait for an action (the drain answers them), control answers are noted
	void rec(uint32_t c, const Rec &r, const Rec *xr)
	{
		if (!in_drain) {
			note(c, r, xr);  // first: it reads wait_ans before the answer is struck off
		}
		uint64_t cb = gb(r.data(), FLD(REC_CB_ARG));
		if (!xr) {
			for (size_t i = 0; i < x.wait_ans.size(); i++) {
				if (x.wait_ans[i] == cb) {
					x.wait_ans.erase(x.wait_ans.begin() + i);
					uint8_t op = (uint8_t)(cb >> 40);
					if (op == RTL_OP_DRIVE_DOWN) {
						x.down_ans = true;
					}
					return;
				}
			}
			return;
		}
		uint8_t kind = (uint8_t)gb(xr->data(), FLD(EXC_KIND));
		if (kind != RTL_X_BUSY && kind != RTL_X_ERROR && kind != RTL_X_TIMEOUT) {
			return;
		}
		Pend p{(uint8_t)c, kind, r, *xr, Desc{}};
		if (kind == RTL_X_BUSY) {
			p.d = core(c).at(gb(xr->data(), FLD(EXC_LINE)) * 2 + (gb(xr->data(), FLD(EXC_HALF)) & 1));
		}
		x.pend.push_back(p);
	}

	// ---- quiet: faces idle and the RTL state repeating with period 2; a DETACHING core reads REGISTERED once per settle
	bool face_quiet() const
	{
		const Ports &p = e.p;
		return e.bus.idle() && e.ssd.face_idle() && !p.rg_valid && !p.rg_rvalid && !p.mr_valid && !p.mrr_valid && !p.mw_valid &&
		       !p.dq_valid && !p.dp_valid && (!p.db_valid || x.stalled);  // stalled: a doorbell waits at the face
	}
	bool settle(uint64_t max = QUIET_MAX)
	{
		const uint64_t t0 = e.now;
		uint64_t fq = 0;
		bool polled[2] = {};
		std::vector<uint8_t> a;
		while (e.now - t0 < max) {
			e.step();
			if (verbose && !face_quiet()) {
				const Ports &p = e.p;
				printf("  settle @%llu rg %d 0x%x mr %d %llx mrr %d mw %d dq %d/%d dp %d db %d inuse 0x%x\n", (unsigned long long)e.now,
				       p.rg_valid, p.rg_addr, p.mr_valid, (unsigned long long)p.mr_line, p.mrr_valid, p.mw_valid, p.dq_valid, p.dq_write,
				       p.dp_valid, p.db_valid, inuse());
			}
			if (!face_quiet()) {
				fq = 0;
				a.clear();
				continue;
			}
			if (++fq < QUIET_FIRST || fq % 2) {  // the first comparison after QUIET_FIRST quiet face cycles (fewer serializations)
				continue;
			}
			std::vector<uint8_t> s = rtl_canon();
			if (a.empty() || s != a) {
				a = std::move(s);
				continue;
			}
			bool more = false;
			for (uint32_t c = 0; c < e.cores.size(); c++) {
				if (core(c).st == Core::DETACHING && !polled[c]) {
					polled[c] = more = true;
					ExhPeek::poll_at(core(c), e.now);
				}
			}
			if (!more) {
				settle_max = std::max(settle_max, e.now - t0);
				quiet_rtl = std::move(a);
				return true;
			}
			fq = 0;
			a.clear();
		}
		return false;
	}

	// ---- actions
	bool active(uint32_t c) { return core(c).st == Core::ACTIVE; }
	bool can_put(uint32_t c) { return active(c) && core(c).room(); }
	uint64_t cookie(uint32_t c, uint8_t op) { return 0xC0ull << 56 | (uint64_t)op << 40 | (uint64_t)c << 32 | x.ncookie++; }
	void ctl(uint32_t c, uint8_t op, uint16_t status, uint64_t arg)
	{
		uint64_t ck = cookie(c, op);
		core(c).put(mk_desc(op, 0, D0, status, (uint32_t)(ck & 0xFF), 0, 0, ck, arg), e.now);
		x.wait_ans.push_back(ck);
	}
	static uint32_t cdw0(int q, uint64_t k) { return 0xC0DE0000u | (uint32_t)q << 12 | (uint32_t)(k & 0xFFF); }
	std::vector<Step> actions()
	{
		std::vector<Act> rg, mr, dq, other;
		const uint32_t nc = (uint32_t)e.cores.size();
		for (uint32_t c = 0; c < nc; c++) {
			if (can_put(c) && x.nsub[c] < IO_MAX) {
				other.push_back({SUB, (uint8_t)c, 0});
			}
			if (active(c) && core(c).pos != core(c).rung) {
				rg.push_back({DB, (uint8_t)c, 0});
			}
		}
		for (uint8_t t : ExhPeek::tags(e.mem)) {
			mr.push_back({FET, t, 0});
		}
		for (int q = 0; q < (int)e.cfg.b.nq; q++) {
			if (ExhPeek::unread(e.ssd, q)) {
				dq.push_back({SQRD, (uint8_t)q, 0});
			}
		}
		for (const auto &qk : ExhPeek::cmds(e.ssd)) {
			dq.push_back({CPL, (uint8_t)qk.first, (uint32_t)qk.second});
			if (cfg.err && x.nerr < ERR_MAX) {
				other.push_back({CPLE, (uint8_t)qk.first, (uint32_t)qk.second});
			}
		}
		for (size_t j = 0; j < x.pend.size(); j++) {
			const Pend &p = x.pend[j];
			if (!can_put(p.core)) {
				continue;
			}
			if (p.kind == RTL_X_BUSY && x.nres[p.core] < RES_MAX) {
				other.push_back({RES, (uint8_t)j, 0});
			} else if (p.kind != RTL_X_BUSY) {
				other.push_back({RETRY, (uint8_t)j, 0});
				other.push_back({GIVEUP, (uint8_t)j, 0});
			}
		}
		if (cfg.time && x.ntime < TIME_MAX) {
			other.push_back({TIME, 0, 0});
		}
		if (cfg.abort && !x.stalled && x.nstall < 1) {  // one doorbell stall per run
			other.push_back({STALL, 0, 0});
		}
		if (x.stalled) {
			other.push_back({UNSTALL, 0, 0});
		}
		for (uint32_t c = 0; c < nc; c++) {
			for (uint32_t a = 0; a < 2 && cfg.abort && can_put(c) && x.nab[c] < 1; a++) {
				other.push_back({ABORT, (uint8_t)c, a});
			}
			if (cfg.reset && can_put(c) && !x.down) {
				other.push_back({DOWN, (uint8_t)c, 0});
			}
			if (cfg.reset && can_put(c) && x.down_ans && !x.rall && !x.gall) {
				other.push_back({RALL, (uint8_t)c, 0});
				other.push_back({GALL, (uint8_t)c, 0});
			}
			if (cfg.detach && can_put(c) && x.ndet[c] < 1) {
				other.push_back({DETACH, (uint8_t)c, 0});
			}
			if (cfg.detach && core(c).st == Core::DETACHED && x.nreg[c] < 1) {
				other.push_back({REG, (uint8_t)c, 0});
			}
		}
		// the driver's order (D-043): no queue delete or create while a DRIVE_RETRY_ALL / GIVEUP_ALL waits for its answer (its form
		// is the queues' state when it is written: the scoreboard's rule, Sb::form_of)
		bool drv_cmd = false;
		for (uint64_t ck : x.wait_ans) {
			uint8_t op = (uint8_t)(ck >> 40);
			drv_cmd |= op == RTL_OP_DRIVE_RETRY_ALL || op == RTL_OP_DRIVE_GIVEUP_ALL;
		}
		if (cfg.reset && x.down_ans && !x.qdel && !drv_cmd) {
			other.push_back({QDEL, 0, 0});
		}
		if (cfg.reset && x.qdel && !x.qcre && !drv_cmd) {
			other.push_back({QCRE, 0, 0});
		}
		std::vector<Step> v;
		for (auto *g : {&rg, &mr, &dq, &other}) {
			for (const Act &a : *g) {
				v.push_back({a, {}, false});
			}
		}
		auto pairs = [&](const std::vector<Act> &p, const std::vector<Act> &q) {
			for (const Act &a : p) {
				for (const Act &b : q) {
					v.push_back({a, b, true});
				}
			}
		};
		pairs(rg, mr);
		pairs(rg, dq);
		pairs(mr, dq);
		return v;
	}
	bool apply(const Act &a)  // false: a multi-step action (TIME, QDEL) found no quiet inside
	{
		switch (a.k) {
		case SUB: {
			uint32_t c = a.a, i = x.nsub[c]++;  // IO i of core c takes CBS[(c + i) % 2]: each core has two IOs with one cb_arg,
			                                     // and the cores share both values (ABORT matches 0, 1 or 2 of a core's IOs)
			uint64_t lba = 0x1000ull * (c * 8 + i + 1), buf = amap::DATA_BASE + ((uint64_t)c << 24) + ((uint64_t)i << 12);
			core(c).put(mk_desc(RTL_OP_READ, 0, D0, 0, i, 0, lba, buf, CBS[(c + i) % 2]), e.now);
			break;
		}
		case DB:
			core(a.a).ring(e.now);
			break;
		case FET:
			ExhPeek::answer(e.mem, a.a);
			break;
		case SQRD:
			e.ssd.read_sq(a.a, 1);
			break;
		case CPL:
			if (fault == "lose_cqe" && !fault_done) {  // the drive completes it and its CQE never reaches the tile
				fault_done = true;
				ExhPeek::drop(e.ssd, a.a, a.b);
				break;
			}
			e.ssd.complete(a.a, a.b, 0, cdw0(a.a, a.b));
			break;
		case CPLE:
			x.nerr++;
			e.ssd.complete(a.a, a.b, RTL_STATUS_NAMESPACE_NOT_READY, cdw0(a.a, a.b));
			break;
		case RES: {
			Pend p = x.pend[a.a];
			x.pend.erase(x.pend.begin() + a.a);
			x.nres[p.core]++;
			uint32_t i = (uint32_t)gb(p.r.data(), FLD(REC_CB_IDX));
			if (i < IO_MAX) {  // reach: admitted once its line is fetched without a new BUSY
				x.resq[p.core] |= (uint8_t)(1u << i);
				x.resref[p.core] &= (uint8_t)~(1u << i);
				x.respos[p.core][i] = core(p.core).pos;
			}
			core(p.core).put(p.d, e.now);
			break;
		}
		case RETRY:
		case GIVEUP: {  // the answer Core::notice writes, with the choice made by the action
			Pend p = x.pend[a.a];
			x.pend.erase(x.pend.begin() + a.a);
			bool to = p.kind == RTL_X_TIMEOUT;
			uint16_t st = to ? RTL_STATUS_ABORTED_BY_REQUEST : (uint16_t)gb(p.r.data(), FLD(REC_STATUS));
			uint32_t cd = to ? 0 : (uint32_t)gb(p.r.data(), FLD(REC_CDW0));
			bool rt = a.k == RETRY;
			evset(to ? (rt ? E_RETRY_TMO : E_GIVEUP_TMO) : (rt ? E_RETRY_ERR : E_GIVEUP_ERR));
			uint32_t i = (uint32_t)gb(p.r.data(), FLD(REC_CB_IDX));
			if (rt && !to && i < IO_MAX) {
				x.rtq[p.core] |= (uint8_t)(1u << i);
			}
			core(p.core).put(mk_desc(rt ? RTL_OP_RETRY : RTL_OP_GIVEUP, 0, (uint32_t)gb(p.x.data(), FLD(EXC_DRIVE)), rt ? 0 : st, 0, 0,
						 gb(p.x.data(), FLD(EXC_SLOT)), rt ? 0 : cd, 0),
					 e.now);
			break;
		}
		case TIME: {  // one tick: TICK_CYC := T_TIME until the tick and its sweep pass, then 0 (the watchdog is off between actions)
			x.ntime++;
			const uint32_t tk = e.probe().tick;
			e.bus.write(RTL_REG_TICK_CYC, T_TIME);
			bool ok = e.run_until([&] { return e.probe().tick != tk; }, 4 * T_TIME);
			ok = ok && e.run_until([&] { Probe p = e.probe(); return !p.sw_run && !p.sw_pend; }, 4 * T_TIME);
			e.bus.write(RTL_REG_TICK_CYC, 0);
			ok = ok && e.run_until([&] { return e.bus.idle(); }, QUIET_MAX);
			if (ok && e.probe().tick != ((tk + 1) & 3)) {
				e.rep.fail("EXH", "TIME: the tick moved from %u to %u, not by one", tk, e.probe().tick);
			}
			return ok;
		}
		case ABORT:
			x.nab[a.a]++;
			x.abb[a.a] = (int8_t)a.b;
			ctl(a.a, RTL_OP_ABORT, 0, CBS[a.b]);
			break;
		case DOWN:
			x.down = true;
			ctl(a.a, RTL_OP_DRIVE_DOWN, 0, 0);
			break;
		case RALL:
		case GALL:
			(a.k == RALL ? x.rall : x.gall) = true;
			ctl(a.a, a.k == RALL ? RTL_OP_DRIVE_RETRY_ALL : RTL_OP_DRIVE_GIVEUP_ALL, a.k == RALL ? 0 : RTL_STATUS_ABORTED_BY_REQUEST, 0);
			break;
		case QDEL:  // D-043: STATE := 0 of every queue of the drive reaches the tile before the SSD deletes them
			x.qdel = true;
			if (inuse()) {
				evset(E_QDEL_INFLIGHT);
			}
			H::qdel(e, D0);
			if (!settle()) {
				return false;
			}
			H::ssd_del(e, D0);
			break;
		case QCRE:
			x.qcre = true;
			H::qcre(e, D0);
			break;
		case DETACH: {  // as Core::send_ctl: no answer; the core reads REGISTERED until 0 (once per settle here)
			x.ndet[a.a]++;
			if (inuse()) {
				evset(E_DETACH_INFLIGHT);
			}
			Core &k = core(a.a);
			k.put(mk_desc(RTL_OP_DETACH, 0, D0, 0, x.ncookie++, 0, 0, 0, 0), e.now);
			k.ring(e.now);
			k.st = Core::DETACHING;
			ExhPeek::poll_at(k, NEVER);
			break;
		}
		case STALL:
		case UNSTALL:
			x.nstall += a.k == STALL;
			x.stalled = a.k == STALL;
			e.ssd.cfg.db_bp_pct = x.stalled ? 100 : 0;
			break;
		case REG: {
			x.nreg[a.a]++;
			if (quar() > 0) {
				evset(E_REG_ORPH);
			}
			for (size_t j = x.pend.size(); j-- > 0;) {  // the old life's records are gone with it
				if (x.pend[j].core == a.a) {
					x.pend.erase(x.pend.begin() + j);
				}
			}
			core(a.a).start(e.now);
			break;
		}
		default:
			break;
		}
		return true;
	}
	bool run(const Step &s)  // apply, then clock until quiet
	{
		bool ok = apply(s.x) && (!s.pair || apply(s.y));
		if (fault == "slot_cons" && !fault_done && inuse() != (1u << e.cfg.b.slots) - 1) {  // a free slot's in-use bit set
			fault_done = true;
			auto &iu = ExhPeek::top(e).rootp->iau2_tile__DOT__u_st__DOT__inuse_q;
			for (uint32_t i = 0; i < e.cfg.b.slots; i++) {
				if (!(iu >> i & 1)) {
					iu |= (uint8_t)(1u << i);
					break;
				}
			}
		}
		return ok && settle();
	}

	// ---- the drain from the live state: true idle, else why
	bool drain(std::string &w, uint64_t &cyc)
	{
		const uint64_t t0 = e.now;
		x.stalled = false;
		e.ssd.cfg.db_bp_pct = 0;
		e.mem.cfg.lat_lo = e.mem.cfg.lat_hi = 1;
		ExhPeek::answer(e.mem, -1);
		e.ssd.cfg.autorun = true;
		e.ssd.cfg.lat_lo = e.ssd.cfg.lat_hi = 1;
		e.ssd.resume();
		for (const auto &qk : ExhPeek::cmds(e.ssd)) {
			e.ssd.complete(qk.first, qk.second, 0, cdw0(qk.first, qk.second));
		}
		for (auto &c : e.cores) {
			c->cfg.react = true;
			c->cfg.retry_count = 0;  // every notice gets GIVEUP
			c->cfg.busy_backoff = 32;  // a BUSY of a down drive comes back at once: leave ring room for the reset commands
			c->cfg.ans_hold = 0;
			c->cfg.t_db = 0;
			c->cfg.reg_poll = 16;
			if (c->st == Core::DETACHING) {
				ExhPeek::poll_at(*c, e.now);
			}
		}
		for (const Pend &p : x.pend) {  // a BUSY's descriptor was copied when its record was read (its ring position may be reused)
			if (active(p.core) && p.kind == RTL_X_BUSY) {
				ExhPeek::resend(core(p.core), p.d, e.now);
			} else if (active(p.core)) {
				ExhPeek::exc(core(p.core), p.r, p.x, e.now);
			}
		}
		x.pend.clear();
		e.bus.write(RTL_REG_TICK_CYC, T_DRAIN);
		uint64_t q = 0, idle_at = 0;
		// E5, a drive DOWN sent: once its answer and every other control answer is read, read ATTACH; not up and RUN: delete and
		// create the queues where the search did not, DRIVE_GIVEUP_ALL (reset form), and read ATTACH again after its answer
		enum { R_WAIT, R_READ, R_GALL, R_UP } phase = x.down ? R_WAIT : R_UP;
		uint32_t resets = 0;
		bool need_del = false;
		auto has_work = [&]() {
			bool w = !face_quiet() || inuse() || !e.ssd.idle() || e.mem.outstanding() || !x.wait_ans.empty() || phase != R_UP;
			for (auto &c : e.cores) {
				w = w || (c->st != Core::OFF && c->st != Core::DETACHED && !ExhPeek::idle(*c)) || c->st == Core::PROBE ||
				    c->st == Core::DETACHING;
			}
			return w;
		};
		while (e.now - t0 < DRAIN_MAX + DRAIN_QUIET) {
			e.step();
			if (phase == R_WAIT && x.down_ans && x.wait_ans.empty() && e.bus.idle()) {
				phase = R_READ;
				e.bus.read(RTL_REG_DRV_BASE + D0 * RTL_REG_DRV_STRIDE + RTL_REG_DRV_ATTACH, [&](uint64_t v) {
					if (v == H::att_want(RTL_GATE_RUN, RTL_UP_ON)) {
						phase = R_UP;
						return;
					}
					if (!x.qdel) {  // STATE := 0 now, the SSD deletes once the faces are idle
						x.qdel = need_del = true;
						H::qdel(e, D0);
					}
					phase = R_GALL;
				});
			}
			if (phase == R_GALL && need_del && e.bus.idle()) {
				uint64_t n = 0;  // STATE := 0 taken and the faces idle for 16 cycles before the SSD deletes (ticks run here)
				e.run_until([&] { n = face_quiet() ? n + 1 : 0; return n >= 16; }, QUIET_MAX);
				H::ssd_del(e, D0);
				need_del = false;
			}
			if (phase == R_GALL && !need_del && !x.qcre) {
				x.qcre = true;
				H::qcre(e, D0);
			}
			for (uint32_t c = 0; c < e.cores.size() && phase == R_GALL && x.qcre && resets < 2; c++) {
				if (can_put(c)) {
					resets++;
					ctl(c, RTL_OP_DRIVE_GIVEUP_ALL, RTL_STATUS_ABORTED_BY_REQUEST, 0);
					phase = R_WAIT;
				}
			}
			if (verbose) {
				const Ports &p = e.p;
				printf("  drain @%llu rg %d/%d 0x%x mr %d mrr %d mw %d dq %d/%d dp %d db %d inuse 0x%x pos %llu/%llu rung %llu/%llu\n",
				       (unsigned long long)e.now, p.rg_valid, p.rg_ready, p.rg_addr, p.mr_valid, p.mrr_valid, p.mw_valid, p.dq_valid,
				       p.dq_write, p.dp_valid, p.db_valid, inuse(), (unsigned long long)core(0).pos, (unsigned long long)core(1).pos,
				       (unsigned long long)core(0).rung, (unsigned long long)core(1).rung);
			}
			if (has_work()) {
				q = 0;
				continue;
			}
			if (q++ == 0) {
				idle_at = e.now;
			}
			if (q < DRAIN_QUIET) {
				continue;
			}
			e.bus.write(RTL_REG_TICK_CYC, 0);
			if (!settle()) {
				w = "drain: no quiet with the watchdog off";
				return false;
			}
			if (has_work()) {  // the settle brought work (a held record, a BUSY resend waiting in its core): go on
				e.bus.write(RTL_REG_TICK_CYC, T_DRAIN);
				q = 0;
				continue;
			}
			cyc = idle_at - t0;
			uint64_t quar = ~0ull;
			e.bus.read(RTL_REG_CNT_BASE + RTL_CNT_QUARANTINED * RTL_REG_CNT_STRIDE, [&](uint64_t v) { quar = v; });
			e.run_until([&] { return quar != ~0ull; }, QUIET_MAX);
			e.sb.drain(cyc <= DRAIN_MAX, cyc, DRAIN_MAX, (uint32_t)quar);
			e.sb.finish();
			if (bad()) {
				w = "drain: " + why();
				return false;
			}
			if (cyc > DRAIN_MAX) {
				w = "drain: idle after " + std::to_string(cyc) + " cycles";
				return false;
			}
			return true;
		}
		char b[400];
		snprintf(b, sizeof b, "drain: not idle after %u cycles (slots in use 0x%x, ssd idle %d, mem reads %zu, answers %zu, cores %d %d, "
			 "core idle %d %d, drive down %d answered %d, reset phase %d after %d GIVEUP_ALL)",
			 (unsigned)(e.now - t0), inuse(), e.ssd.idle(), e.mem.outstanding(), x.wait_ans.size(), (int)core(0).st, (int)core(1).st,
			 ExhPeek::idle(core(0)), ExhPeek::idle(core(1)), x.down, x.down_ans, (int)phase, (int)resets);
		w = b;
		return false;
	}

	uint64_t cur = 0;  // the state the finding's action starts from
	std::unordered_map<uint64_t, uint8_t> fkeys;
	void finding(const char *kind, const std::string &what, const std::string &last)
	{
		std::vector<uint8_t> kb(last.begin(), last.end());
		kb.insert(kb.end(), kind, kind + strlen(kind));
		if (!fkeys.emplace(h64(kb, cur), 1).second) {
			return;  // found again in a deeper round
		}
		(kind[0] == 'v' ? nviol : ndead)++;
		std::string p = spath(last);
		if (ff && ++nfound <= 200) {
			fprintf(ff, "%s | %s | %s\n", kind, what.c_str(), p.c_str());
			fflush(ff);
		}
		if (nviol + ndead <= 5) {
			printf("EXH %s %s: %s | path: %s\n", cfg.name.c_str(), kind, what.c_str(), p.c_str());
			fflush(stdout);
		}
	}
	bool over()
	{
		if (!timed_out && (transitions & 255) == 0) {
			timed_out = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() > max_sec;
		}
		return timed_out;
	}
	void check_drain(const Snap &s)
	{
		drains++;
		std::string w;
		uint64_t cyc = 0;
		in_drain = true;
		bool ok = drain(w, cyc);
		in_drain = false;
		drain_max = std::max(drain_max, cyc);
		if (!ok) {
			finding(!bad() && (w.find("not idle") != std::string::npos || w.find("no quiet") != std::string::npos ||
					   w.find("idle after") != std::string::npos)
					? "deadlock"
					: "violation",
				bad() ? "drain: " + why() : w, "(drain)");
		}
		restore(s);
	}
	std::unordered_map<uint64_t, uint8_t> drained;  // states whose drain ran (over every deepening round)
	void dfs(uint32_t depth, uint64_t self)
	{
		depth_max = std::max(depth_max, depth);
		Snap s = snap();
		if (drained.emplace(self, 1).second) {
			cur = self;
			check_drain(s);
		}
		std::vector<Step> acts = actions();
		if (depth >= lim) {
			cut += !acts.empty();
			return;
		}
		for (const Step &a : acts) {
			if (over()) {
				return;
			}
			transitions++;
			cur = self;
			pre();
			bool ok = run(a);
			if (bad()) {  // first: a firing SVA counts errors every cycle, so the state never repeats
				finding("violation", why(), str(a));
			} else if (!ok) {
				finding("deadlock", "no quiet within " + std::to_string(QUIET_MAX) + " cycles of the action", str(a));
			} else {
				post();
				hit(ev, depth + 1, str(a));
				uint64_t h = hash(false);
				auto it = vis.find(h);
				if (it == vis.end() || it->second > depth + 1) {
					bool nw = it == vis.end();
					vis[h] = (uint8_t)(depth + 1);
					states += nw;
					revisits += !nw;
					if (nw) {
						hit(preds(), depth + 1, str(a));
					}
					path.push_back(str(a));
					dfs(depth + 1, h);
					path.pop_back();
				}
			}
			restore(s);
		}
	}
};

void usage()
{
	fprintf(stderr, "usage: exh --config E1|E1b|E2..E6 | --seed e1_resend|e5_reset|e6_cp6 [--max-depth 1..250] [--out DIR] [--max-sec S] "
			"[--fault slot_cons|lose_cqe] [--path \"A ...\"] | exh --spike\n");
	exit(2);
}

TbCfg tb_cfg(const Cfg &k)
{
	TbCfg c;
	c.b = build_small();
	c.ncores = 2;
	c.ndrives = 1;
	c.queues = k.oneq ? 1 : 0;  // E1b: a drive of one queue
	c.mem.lat_lo = c.mem.lat_hi = NEVER;
	c.ssd.autorun = false;
	c.ssd.rd_max = 1;
	c.core.react = false;
	c.core.db_batch = ~0u;
	c.core.t_db = NEVER;
	c.core.reg_poll = NEVER;
	c.wl.ios = 0;
	c.tick_cyc = 0;  // watchdog off between actions; TIME and the drain turn it on
	c.max_cycles = 100000;
	return c;
}

// The start state: drive 0 up with its queues, both cores registered (probes answered), HOLD_CYC set, quiet.
bool start(Exh &x)
{
	Env &e = x.e;
	e.reset();
	e.bring_up();
	e.bus.write(RTL_REG_HOLD_CYC, HOLD);
	bool ok = e.run_until(
		[&] {
			ExhPeek::answer(e.mem, -1);
			return x.core(0).st == Core::ACTIVE && x.core(1).st == Core::ACTIVE && e.bus.idle();
		},
		100000);
	return ok && x.settle() && !x.bad();
}

// Spike (plan Task 23 step 1): save at the quiet start, run a fixed action list recording every face output and the models' state
// hash per cycle, with a save-load-save round trip of the tile in every cycle an SVA queue holds an entry (the run goes on from
// the loaded state; savable.h's serializers must reproduce the bytes); restore the start, run the list again without round trips:
// both runs, and a save after the restore, must be identical.
int spike(Exh &x)
{
	Env &e = x.e;
	auto *r = ExhPeek::top(e).rootp;
	auto outs = [&]() {
		Ser s;
		const Ports &p = e.p;
		s.put(p.rg_ready); s.put(p.rg_rvalid); s.put(p.rg_rdata); s.put(p.mr_valid); s.put(p.mr_line); s.put(p.mr_tag);
		s.put(p.mw_valid); s.put(p.mw_line); s.raw(p.mw_data.data(), 64); s.put(p.mw_be); s.put(p.dq_ready); s.put(p.dp_valid);
		s.raw(p.dp_data.data(), 64); s.put(p.dp_tag); s.put(p.dp_last); s.put(p.db_valid); s.put(p.db_addr); s.put(p.db_data);
		return h64(s.b, x.hash());
	};
	const char *const QN[6] = {"rq", "pd", "dc", "ruq", "sl", "sh_cn"};
	auto qs = [&]() -> std::array<int, 6> {
		return {r->iau2_tile__DOT__u_rs__DOT__u_responder_sva__DOT__rq.size(), r->iau2_tile__DOT__u_rs__DOT__u_responder_sva__DOT__pd.size(),
			r->iau2_tile__DOT__u_rs__DOT__u_responder_sva__DOT__dc.size(), r->iau2_tile__DOT__u_rs__DOT__u_responder_sva__DOT__ruq.size(),
			r->iau2_tile__DOT__u_rs__DOT__u_responder_sva__DOT__sl.size(), r->iau2_tile__DOT__u_ct__DOT__u_ctl_sva__DOT__sh_cn.size()};
	};
	std::array<int, 6> qmax{};
	uint64_t trips = 0;
	bool trip_eq = true;
	auto script = [&](std::vector<uint64_t> &v, bool trip) {
		for (int k : {SUB, SUB, DB, FET, SQRD, CPL, CPL, SUB, DB, FET, SQRD, CPL}) {
			for (const Step &s : x.actions()) {
				if (!s.pair && s.x.k == k) {
					x.apply(s.x);
					if (k != SQRD) {  // SQRD: every queue at once, so a second read is accepted while the first decodes (pd)
						break;
					}
				}
			}
			for (int i = 0; i < 60; i++) {
				e.step();
				std::array<int, 6> n = qs();
				if (trip && std::any_of(n.begin(), n.end(), [](int m) { return m > 0; })) {
					std::vector<uint8_t> s1 = x.rtl();
					x.load(s1);
					trip_eq &= x.rtl() == s1;
					trips++;
					for (int j = 0; j < 6; j++) {
						qmax[j] = std::max(qmax[j], n[j]);
					}
				}
				v.push_back(outs());
			}
		}
	};
	Snap s = x.snap();
	std::vector<uint64_t> a, b;
	script(a, true);
	x.restore(s);
	std::vector<uint8_t> r0 = x.rtl();
	script(b, false);
	uint64_t ch = 0;
	for (size_t i = 1; i < a.size(); i++) {
		ch += a[i] != a[i - 1];
	}
	bool held = qmax[0] && qmax[1] && qmax[2] && qmax[4];  // rq, pd, dc (struct elements) and sl held entries at a round trip
	bool ok = a == b && r0 == s.rtl && ch > 10 && !x.bad() && e.ssd.n_cmds >= 2 && trips > 0 && trip_eq && held;
	std::string qm;
	for (int j = 0; j < 6; j++) {
		qm += std::string(" ") + QN[j] + "=" + std::to_string(qmax[j]);
	}
	printf("SPIKE %s savable_bytes=%zu cycles=%zu output_changes=%llu replay_equal=%d resave_equal=%d cmds=%llu round_trips=%llu "
	       "round_trip_equal=%d queue_max%s\n",
	       ok ? "PASS" : "FAIL", s.rtl.size(), a.size(), (unsigned long long)ch, a == b, r0 == s.rtl, (unsigned long long)e.ssd.n_cmds,
	       (unsigned long long)trips, trip_eq, qm.c_str());
	return ok ? 0 : 1;
}

bool parse_step(const std::string &tok, Step &s)
{
	size_t plus = tok.find('+');
	s.pair = plus != std::string::npos;
	return s.pair ? parse(tok.substr(0, plus), s.x) && parse(tok.substr(plus + 1), s.y) : parse(tok, s.x);
}
std::vector<std::string> tokens(const std::string &s)
{
	std::vector<std::string> v;
	size_t i = 0;
	while ((i = s.find_first_not_of(' ', i)) != std::string::npos) {
		size_t j = s.find(' ', i);
		v.push_back(s.substr(i, j - i));
		i = j;
	}
	return v;
}

}  // namespace
}  // namespace iau2

using namespace iau2;

int main(int argc, char **argv)
{
	std::string conf, out, fault, patharg, seedn;
	uint32_t depth = 40;
	double sec = 7200;
	bool spk = false;
	for (int i = 1; i < argc; i++) {
		std::string f = argv[i];
		if (f == "--spike") {
			spk = true;
			continue;
		}
		if (f[0] == '+') {
			continue;
		}
		if (i + 1 >= argc) {
			usage();
		}
		std::string v = argv[++i];
		char *end = nullptr;
		if (f == "--config") conf = v;
		else if (f == "--seed") seedn = v;
		else if (f == "--max-depth") {
			unsigned long d = strtoul(v.c_str(), &end, 10);
			if (v.empty() || *end || d < 1 || d > 250) usage();  // depths are kept in a byte
			depth = (uint32_t)d;
		} else if (f == "--max-sec") {
			sec = strtod(v.c_str(), &end);
			if (v.empty() || *end || !(sec > 0)) usage();
		} else if (f == "--out") out = v;
		else if (f == "--fault") fault = v;
		else if (f == "--path") patharg = v;
		else usage();
	}
	const Seed *seed = nullptr;
	for (const Seed &s : SEEDS) {
		seed = seedn == s.name ? &s : seed;
	}
	if (!seedn.empty() && (!seed || (!conf.empty() && conf != seed->cfg))) {
		usage();
	}
	if (seed) {
		conf = seed->cfg;
	}
	Cfg cfg;
	if (!spk && !config(conf, cfg)) {
		usage();
	}
	if (!spk && !fault.empty() && fault != "slot_cons" && fault != "lose_cqe") {
		usage();
	}
	Verilated::commandArgs(argc, argv);
	Verilated::randReset(0);
	Verilated::fatalOnError(false);
	Env e(tb_cfg(cfg));
	Exh x(e, cfg);
	x.fault = fault;
	x.max_depth = depth;
	x.max_sec = sec;
	if (!start(x)) {
		printf("EXH FAIL %s: the start state is not reached (%s)\n", conf.c_str(), x.why().c_str());
		return 1;
	}
	if (spk) {
		return spike(x);
	}
	if (!patharg.empty()) {  // replay one path with every message printed (a finding as a directed case), with its reach marks
		e.rep.print_max = 100;
		x.verbose = getenv("EXH_TRACE") != nullptr;
		for (const std::string &tok : tokens(patharg)) {
			if (tok == "(drain)") {
				std::string w;
				uint64_t cyc = 0;
				bool d = x.drain(w, cyc);
				printf("EXH PATH drain %s %s cycles=%llu\n", d ? "idle" : "FAIL", w.c_str(), (unsigned long long)cyc);
				continue;
			}
			Step s;
			if (!parse_step(tok, s)) {
				printf("EXH PATH bad token %s\n", tok.c_str());
				return 2;
			}
			x.pre();
			bool q = x.run(s);
			x.post();
			std::string acts;
			for (const Step &a : x.actions()) {
				acts += a.pair ? "" : " " + str(a);
			}
			printf("EXH PATH %s quiet=%d cycle=%llu inuse=0x%x bad=%d %s | %s | %s | next:%s\n", tok.c_str(), q, (unsigned long long)e.now,
			       x.inuse(), x.bad(), x.why().c_str(), x.names(x.ev).c_str(), x.names(x.preds()).c_str(), acts.c_str());
		}
		e.rep.summary();
		return x.bad() ? 1 : 0;
	}
	e.rep.print_max = 0;  // findings are reported with their paths (--path replays one with every message)
	const std::string label = conf + (seed ? std::string(" seed=") + seed->name : "");
	const std::vector<R> want = seed ? seed->want : purposes(conf);
	FILE *fs = nullptr;
	if (!out.empty()) {
		std::error_code ec;
		std::filesystem::create_directories(out, ec);
		fs = fopen((out + "/summary.txt").c_str(), "w");
		x.ff = fopen((out + "/findings.txt").c_str(), "w");
		if (ec || !fs || !x.ff) {
			fprintf(stderr, "EXH FAIL cannot write to %s\n", out.c_str());
			return 2;
		}
	}
	auto emit = [&](const std::string &l) {  // stdout and summary.txt, flushed (a killed run keeps its finished rounds)
		printf("%s\n", l.c_str());
		fflush(stdout);
		if (fs) {
			fprintf(fs, "%s\n", l.c_str());
			fflush(fs);
		}
	};
	if (seed) {  // the directed prefix: every step must settle cleanly; the search starts from its end
		for (const std::string &tok : tokens(seed->prefix)) {
			Step s;
			x.pre();
			bool q = parse_step(tok, s) && x.run(s);
			if (!q || x.bad()) {
				emit("EXH FAIL " + label + ": prefix step " + tok + " (quiet " + std::to_string(q) + ", " + x.why() + ")");
				return 1;
			}
			x.post();
			x.path.push_back(tok);
		}
	}
	// Iterative deepening: round d searches every path of at most d actions (visited set cleared, drains not repeated); the run
	// ends closed at the first round that cuts no state at its bound, or at --max-depth, or at --max-sec (that round incomplete:
	// the result is the last complete round).
	const uint64_t h0 = x.hash();
	uint32_t done_d = 0;
	uint64_t done_states = 0, done_cut = 0;
	bool closed = false;
	char b[600];
	for (uint32_t d = 1; d <= x.max_depth && !x.timed_out; d++) {
		x.vis.clear();
		x.vis[h0] = 0;
		x.states = 1;
		x.cut = 0;
		x.lim = d;
		x.dfs(0, h0);
		if (x.timed_out) {
			break;
		}
		done_d = d;
		done_states = x.states;
		done_cut = x.cut;
		snprintf(b, sizeof b, "EXH %s round depth=%u states=%llu cut=%llu transitions=%llu drains=%llu wall_s=%.0f", label.c_str(), d,
			 (unsigned long long)x.states, (unsigned long long)x.cut, (unsigned long long)x.transitions, (unsigned long long)x.drains,
			 std::chrono::duration<double>(std::chrono::steady_clock::now() - x.t0).count());
		emit(b);
		if (x.cut == 0) {
			closed = true;
			break;
		}
	}
	double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - x.t0).count();
	const char *stop = closed ? "closed" : x.timed_out ? "time" : "depth";
	size_t nreach = 0;
	for (R k : want) {  // reach over every round, the unfinished one too (a reached path is a real one)
		bool ev = k < P_FULL;
		nreach += x.rf[k] >= 0;
		snprintf(b, sizeof b, "EXH PURPOSE %s \"%s\" reached=%s first_depth=%d %s=%llu | %s", label.c_str(), RN[k], x.rf[k] >= 0 ? "yes" : "no",
			 x.rf[k], ev ? "transitions" : "states", (unsigned long long)x.rn[k], x.rp[k].c_str());
		emit(b);
	}
	bool pass = x.nviol == 0 && x.ndead == 0 && done_d > 0 && nreach == want.size();
	snprintf(b, sizeof b,
		 "EXH %s complete_depth=%u cut_at_bound=%llu drained_states=%llu transitions=%llu revisits=%llu drain_max_cyc=%llu "
		 "settle_max_cyc=%llu max_depth=%u stopped_by_time=%d wall_s=%.0f fault=%s",
		 label.c_str(), done_d, (unsigned long long)done_cut, (unsigned long long)x.drains, (unsigned long long)x.transitions,
		 (unsigned long long)x.revisits, (unsigned long long)x.drain_max, (unsigned long long)x.settle_max, x.max_depth, x.timed_out, wall,
		 fault.empty() ? "none" : fault.c_str());
	emit(b);
	snprintf(b, sizeof b, "EXH %s %s states=%llu closed=%s depth=%u stop=%s violations=%llu deadlocks=%llu purposes=%zu/%zu", pass ? "PASS" : "FAIL",
		 label.c_str(), (unsigned long long)done_states, closed ? "yes" : "no", done_d, stop, (unsigned long long)x.nviol,
		 (unsigned long long)x.ndead, nreach, want.size());
	emit(b);
	if (fs) {
		fclose(fs);
		fclose(x.ff);
	}
	return pass ? 0 : 1;
}
