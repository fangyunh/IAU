// perf.cpp: the performance bench of the tile (plan Task 21; spec 3f; design.md 5.4, 6):
//   tile_tb --mode perf --perf cp1|cp2|cp4|pf6|lat [--clock-mhz F,..] [--demand D,..] [--cores K,..] [--hold-ns H,..]
//           [--t-db-ns T] [--jobs N] [--out-dir DIR]
// Runs only from the repository root under taskset -c 8-15 (rtl/iau/scripts/guard.sh decides before any point is forked).
// Must build, abundant models: memory always ready with a fixed line latency (100 ns), the SSD with no rate limit, one fixed
// latency L and faces always ready. Every latency is given in ns and taken in cycles at the point's clock f. The scoreboard
// and every bound assertion stay on. One point = one Env in a forked child (--jobs at a time, default 8, under the caller's
// taskset), its log DIR/<perf>/<point>.log ending in one PERF line; the parent prints the PERF lines in point order and exits 1
// if a point crashed or saw a scoreboard error; only the logs of the points it runs are replaced. rtl/iau/perf/summarize.py
// turns the logs into tables. Every point prints per-half window rates and the per-core window IOs (B-147) beside the totals.
//  cp1  CORES saturated cores (depth = the driver's in-flight bound, doorbell at 64 pending, at a full ring, or t_db after the
//       first pending descriptor: max(256 ns, 65 issue intervals), so paced cores ring every 64 and resends stay live; --t-db-ns
//       T sets t_db, a poll-pass model that pads more half lines), 4 KiB reads over every drive, L = 10 us, HOLD 128 ns, TICK
//       2 s (testbed default); variants w50 (50 % writes), err1 (1 % retryable error completions: notice, RETRY), tmin
//       (TICK_CYC_MIN, so the sweep runs: the window is one tick period), p4 (16 KiB reads: a page-list read per IO, B-144),
//       h0 (HOLD 0: every core quiet, a completion line per IO plus FETCHED, B-157).
//  cp4  cp1 reads at L = 100 us: rate and slots in use (peak over the run); k active cores can use min(SLOTS, pool + k x GUAR)
//       slots (A-24: the guarantee counts non-POOL slots only), so every slot with k = CORES; pool, SLOTS and GUAR are printed.
//  cp2  k = 1..CORES cores, each issuing at d MIOPS (an interval of f / d cycles, fractional), cp1 otherwise; pass = delivered
//       >= 0.99 k d with no status-0 BUSY.
//  pf6  1 core, depth 1, doorbell per IO, L = 10 us (a quiet core at every completion); per IO, from port handshakes:
//       doorbell in -> fetch request out, line in -> SQ doorbell out, SQ read in -> first beat out, CQE in -> write B out.
//  lat  (timing stand-in table, plan 2026-12-02 Task 2) per hold: one depth-1 point (d 0: pf6's set-up) and cp2 points for
//       every demand and every k of --cores (default 1..CORES); per IO whose write B falls in the window (depth 1: every IO
//       after pf6's warm-up) the four pf6 stages, IOs told apart by content (Lat below); prints per stage nearest-rank p1, p5,
//       p10, .., p95, p99, max, n and the 32 quantiles at rank floor((2i + 1) n / 64) that rtl/iau/perf/lat_table.py takes.
// Warm-up rule: max(20,000 cycles, 3 x (L + line fetch), cp2 also 2 doorbell batches + L) after every core is ACTIVE (tmin:
// up to the first tick). Window: cp1 / cp4 200,000 cycles, cp2 max(200,000 cycles, 2,000 issue intervals) rounded up to whole
// doorbell batches (64 intervals: the cores issue in step, so a batch's completions never straddle an edge), tmin one tick
// period. Then the cores stop issuing and ring what is pending, every IO drains, and the run ends as tile_tb's does (s8_end:
// S8 drain, counters, S1 finish); S8_CNTS and BAD must read 0, the BUSY counter must equal the BUSY records seen.
#include <sys/wait.h>
#include <unistd.h>

#include <cfloat>
#include <csignal>
#include <filesystem>
#include <unordered_map>

#include "scen_tk.h"

namespace iau2 {
namespace {

constexpr double LINE_NS = 100, L_NS = 10000, L_CP4_NS = 100000, HOLD_NS = 128, TICK_NS = 2e9, TDB_NS = 256;
constexpr uint64_t WARM_MIN = 20000, WIN_MIN = 200000, CP2_INTERVALS = 2000;
constexpr int PF6_WARM = 4, PF6_N = 64;
constexpr double CP2_SHARE = 0.99;
constexpr uint32_t BLOCKS_4K = 4096 >> TB_LBA_SHIFT;
const uint64_t BE_B = ((1ull << (RTL_REC_BITS / 8 - RTL_REC_OFF_CDW0)) - 1) << RTL_REC_OFF_CDW0;  // write B (A-11)
enum { M_CMD, M_RET, M_ST, M_ORD, M_FL, M_N };
const char *const M_NAME[M_N] = {"cmd", "ret", "st", "ord", "fl"};

struct Pt {
	std::string kind, var = "read";
	double f = 0, d = 0, hold_ns = HOLD_NS, lat_ns = L_NS, tdb_ns = 0;  // tdb_ns 0: the default t_db
	uint32_t k = 0, blocks = BLOCKS_4K;  // k: perf_main sets the build's CORES
	int wr_pct = 0, err_pct = 0;
	bool tmin = false;
	std::string tag() const
	{
		char b[128];
		snprintf(b, sizeof b, "%s_%s_f%g_d%g_k%u_h%g", kind.c_str(), var.c_str(), f, d, k, hold_ns);
		return b;
	}
};

// A CQ head doorbell (ssd_cq_db): the SQ tail doorbells of a drive sit at a stride of twice that offset (NVMe base 3.1.x)
bool is_cq_db(const Build &b, uint64_t a)
{
	const uint64_t off = ssd_cq_db(b, 0) - ssd_sq_db(b, 0);
	return (a - ssd_sq_db(b, 0)) % (2 * off) == off;
}

// Port and memory use over the window: handshakes per channel, stalls (valid && !ready), fetch tags out (the memory model's
// reads plus this cycle's answer), the drive request buffer count, and per memory the write / read cycles it was enabled in.
struct Use {
	uint64_t cyc = 0, ph[2] = {}, men[M_N][2] = {}, mr = 0, tags = 0, tags_max = 0, tags_full = 0, mw = 0, mw_st = 0, mr_st = 0,
		 dqr = 0, dqw = 0, dq_st = 0, rqb = 0, rqb_max = 0, dp = 0, dbs = 0, dbc = 0, db_st = 0, rg = 0, slots = 0;
	std::vector<uint64_t> fetch;  // lines fetched per core (B-014)
	void add(const Env &e, const Probe &q, int64_t inuse)
	{
		const Ports &p = e.p;
		cyc++;
		ph[q.ph_rd]++;
		const bool en[M_N] = {q.cmd_en, q.ret_en, q.st_en, q.ord_en, q.fl_en};
		for (int m = 0; m < M_N; m++) {
			men[m][q.ph_rd] += en[m];
		}
		if (p.mr_valid && p.mr_ready) {
			mr++;
			uint64_t c = ((p.mr_line << 6) - amap::CORE_BASE) / amap::CORE_STRIDE;
			if (c < fetch.size()) {
				fetch[c]++;
			}
		}
		mr_st += p.mr_valid && !p.mr_ready;
		uint64_t t = e.mem.outstanding() + p.mrr_valid;
		tags += t;
		tags_max = std::max(tags_max, t);
		tags_full += t >= e.cfg.b.fetch_tile;
		mw += p.mw_valid && p.mw_ready;
		mw_st += p.mw_valid && !p.mw_ready;
		dqr += p.dq_valid && p.dq_ready && !p.dq_write;
		dqw += p.dq_valid && p.dq_ready && p.dq_write;
		dq_st += p.dq_valid && !p.dq_ready;
		rqb += q.rqb_n;
		rqb_max = std::max<uint64_t>(rqb_max, q.rqb_n);
		dp += p.dp_valid && p.dp_ready;
		bool db = p.db_valid && p.db_ready, cq = is_cq_db(e.cfg.b, p.db_addr);
		dbs += db && !cq;
		dbc += db && cq;
		db_st += p.db_valid && !p.db_ready;
		rg += p.rg_valid && p.rg_ready && p.rg_write;
		slots += (uint64_t)inuse;  // run_point fails the point on inuse < 0
	}
	void print(uint64_t ios) const
	{
		auto r = [&](uint64_t n) { return cyc ? (double)n / (double)cyc : 0.0; };
		printf(" ph_w=%llu ph_r=%llu", (unsigned long long)ph[0], (unsigned long long)ph[1]);
		for (int m = 0; m < M_N; m++) {
			printf(" %s_w=%.4f %s_r=%.4f", M_NAME[m], ph[0] ? (double)men[m][0] / ph[0] : 0.0, M_NAME[m],
			       ph[1] ? (double)men[m][1] / ph[1] : 0.0);
		}
		uint64_t fmin = fetch.empty() ? 0 : *std::min_element(fetch.begin(), fetch.end());
		uint64_t fmax = fetch.empty() ? 0 : *std::max_element(fetch.begin(), fetch.end());
		printf(" mr=%.4f mr_st=%.4f tags=%.2f tags_max=%llu tags_full=%.4f fetch_min=%llu fetch_max=%llu mw=%.4f mw_st=%.4f dqr=%.4f "
		       "dqw=%.4f dq_st=%.4f rqb=%.3f rqb_max=%llu dp=%.4f dbs=%.4f dbc=%.4f db_st=%.4f rg=%.4f mean_slots=%.1f "
		       "desc_lines_per_io=%.4f mw_per_io=%.4f",
		       r(mr), r(mr_st), r(tags), (unsigned long long)tags_max, r(tags_full), (unsigned long long)fmin, (unsigned long long)fmax,
		       r(mw), r(mw_st), r(dqr), r(dqw), r(dq_st), r(rqb), (unsigned long long)rqb_max, r(dp), r(dbs), r(dbc), r(db_st), r(rg),
		       r(slots), ios ? (double)mr / ios : 0.0, ios ? (double)mw / ios : 0.0);
	}
};

// PF-6: one IO at a time; the handshake cycle of each port event, in the order one IO passes them
enum Ev { DB_IN, FETCH_OUT, LINE_IN, SQDB_OUT, SQRD_IN, BEAT_OUT, CQE_IN, RECB_OUT, EV_N };
struct Pf6 {
	Build b;
	uint32_t blk = 0;  // the core's register block
	int s = 0, seen = 0;
	uint64_t t[EV_N] = {};
	std::vector<std::array<uint64_t, EV_N>> io;
	void step(const Ports &p, uint64_t now)
	{
		bool ev[EV_N];
		ev[DB_IN] = p.rg_valid && p.rg_ready && p.rg_write && p.rg_addr == blk + RTL_REG_DOORBELL;
		ev[FETCH_OUT] = p.mr_valid && p.mr_ready;
		ev[LINE_IN] = p.mrr_valid;
		ev[SQDB_OUT] = p.db_valid && p.db_ready && !is_cq_db(b, p.db_addr);
		ev[SQRD_IN] = p.dq_valid && p.dq_ready && !p.dq_write;
		ev[BEAT_OUT] = p.dp_valid && p.dp_ready;
		ev[CQE_IN] = p.dq_valid && p.dq_ready && p.dq_write;
		ev[RECB_OUT] = p.mw_valid && p.mw_ready && p.mw_be == BE_B;
		if (!ev[s]) {
			return;
		}
		t[s] = now;
		if (++s < EV_N) {
			return;
		}
		s = 0;
		if (++seen > PF6_WARM) {
			std::array<uint64_t, EV_N> a;
			std::copy(std::begin(t), std::end(t), a.begin());
			io.push_back(a);
		}
	}
	void print() const
	{
		// stages s1..s4 (inside the tile) and hops (outside: line fetch, SQ doorbell to SQ read, first beat to CQE)
		static const int from[] = {DB_IN, LINE_IN, SQRD_IN, CQE_IN, FETCH_OUT, SQDB_OUT, BEAT_OUT},
				 to[] = {FETCH_OUT, SQDB_OUT, BEAT_OUT, RECB_OUT, LINE_IN, SQRD_IN, CQE_IN};
		static const char *nm[] = {"s1", "s2", "s3", "s4", "hop_fetch", "hop_sqrd", "hop_ssd"};
		constexpr int STAGES = 4;
		printf(" n=%zu", io.size());
		std::vector<uint64_t> sum;
		for (auto &a : io) {
			uint64_t n = 0;
			for (int i = 0; i < STAGES; i++) {
				n += a[to[i]] - a[from[i]];
			}
			sum.push_back(n);
		}
		auto mm = [&](const char *name, std::vector<uint64_t> v) {
			std::sort(v.begin(), v.end());
			printf(" %s_min=%llu %s_med=%llu %s_max=%llu", name, v.empty() ? 0ull : (unsigned long long)v.front(), name,
			       v.empty() ? 0ull : (unsigned long long)v[v.size() / 2], name, v.empty() ? 0ull : (unsigned long long)v.back());
		};
		for (int i = 0; i < (int)std::size(nm); i++) {
			std::vector<uint64_t> v;
			for (auto &a : io) {
				v.push_back(a[to[i]] - a[from[i]]);
			}
			mm(nm[i], v);
		}
		mm("sum", sum);
	}
};

// lat: per-IO stage cycles with many IOs in flight. pf6's events, matched by content instead of order: a descriptor line's
// IO descriptors (cb_arg, LBA) at its answer, the command beat's SLBA, the CQE's cid (= slot, one IO at a time), a record's
// cb_arg (cp2 gives every IO its own cb_arg and LBA, Core::gen). Stage 1 starts at the core's doorbell that covered the
// descriptor: the first whose cumulative count exceeds its ring position. bad counts events the matcher could not place.
struct Lat {
	struct Tm {
		uint64_t t[EV_N] = {};
		uint32_t got = 0;  // events seen, bit per Ev
	};
	struct Sq {
		uint32_t tail = 0;
		uint64_t cum = 0, rd = 0;                      // cumulative: entries rung, commands read
		std::deque<std::pair<uint64_t, uint64_t>> db;  // SQ doorbells not yet passed by the reads: (cumulative tail, cycle)
	};
	static constexpr uint32_t ALL = (1u << RECB_OUT) - 1;
	static constexpr int STAGES = 4, NQ = 32;
	Build b;
	std::vector<uint32_t> blk;                                    // register block per core
	uint64_t skip = 0;                                            // counted completions to drop first (depth 1: pf6's warm-up)
	std::vector<std::vector<std::pair<uint64_t, uint64_t>>> db;   // per core: doorbells (cumulative descriptors, cycle)
	std::map<uint8_t, std::array<uint64_t, 3>> tag;               // fetch tag out -> (core, cumulative line, cycle)
	std::vector<Sq> sq;
	std::deque<uint64_t> rd;                                      // dq reads taken, oldest first (their beats come in order)
	uint64_t rd_t = 0;                                            // the read of this cycle's beat
	std::unordered_map<uint64_t, Tm> io;                          // by cb_arg
	std::unordered_map<uint64_t, uint64_t> by_lba, by_cid;        // SLBA -> cb_arg until the beat, cid -> cb_arg until the CQE
	std::unordered_map<uint64_t, std::pair<Line, uint64_t>> wa;   // record line -> write A data and byte enables
	std::vector<uint64_t> v[STAGES];
	uint64_t bad = 0;

	Lat(const Build &b_, const Env &e, uint64_t skip_) : b(b_), skip(skip_), db(e.cores.size()), sq(b_.nq)
	{
		for (auto &k : e.cores) {
			blk.push_back(k->blk);
		}
	}
	void step(const Ports &p, uint64_t now, bool count)
	{
		if (p.rg_valid && p.rg_ready && p.rg_write) {
			for (size_t c = 0; c < blk.size(); c++) {
				if (p.rg_addr == blk[c] + RTL_REG_DOORBELL) {
					db[c].push_back({p.rg_wdata, now});
				}
			}
		}
		if (p.mrr_valid) {  // before mr: a tag answered this cycle may go out again this cycle
			line_in(p, now);
		}
		if (p.mr_valid && p.mr_ready) {
			const uint64_t a = (p.mr_line << 6) - amap::CORE_BASE, c = a / amap::CORE_STRIDE, off = a % amap::CORE_STRIDE;
			if (c < db.size() && off < 64ull * b.desc_lines && !db[c].empty()) {  // a descriptor line: its cumulative number
				const int64_t n = b.desc_lines, base = (int64_t)(db[c].back().first / 2) - n, li = (int64_t)(off / 64);
				tag[p.mr_tag] = {c, (uint64_t)(base + ((li - base) % n + n) % n), now};  // rung, at most DESC_LINES unfetched
			}
		}
		if (p.db_valid && p.db_ready && !is_cq_db(b, p.db_addr)) {
			const uint64_t off = p.db_addr - amap::SSD_BAR, q = off / amap::SSD_BAR_STRIDE * b.qpd + (off % amap::SSD_BAR_STRIDE - 0x1000) / 8 - 1;
			if (q < sq.size()) {
				Sq &x = sq[q];
				x.cum += (p.db_data + b.pos - x.tail) % b.pos;
				x.tail = p.db_data;
				x.db.push_back({x.cum, now});
			} else {
				bad++;
			}
		}
		if (p.dp_valid && p.dp_ready) {  // before the dq read of this cycle: a beat answers an older read
			if (rd.empty()) {
				bad++;
			} else {
				rd_t = rd.front();
				if (p.dp_last) {
					rd.pop_front();
				}
			}
		}
		if (p.dq_valid && p.dq_ready && !p.dq_write) {
			rd.push_back(now);
		}
		if (p.dq_valid && p.dq_ready && p.dq_write) {
			auto it = by_cid.find(gb(p.dq_wdata.data(), FLD(CQE_CID)));
			auto m = it == by_cid.end() ? io.end() : io.find(it->second);
			if (m == io.end()) {
				bad++;
			} else {
				m->second.t[CQE_IN] = now;
				m->second.got |= 1u << CQE_IN;
				by_cid.erase(it);
			}
		}
		if (p.mw_valid && p.mw_ready && p.mw_be != BE_B) {
			wa[p.mw_line] = {p.mw_data, p.mw_be};
		} else if (p.mw_valid && p.mw_ready) {
			rec_line(p, now, count);
		}
	}
	void line_in(const Ports &p, uint64_t now)
	{
		auto it = tag.find(p.mrr_tag);
		if (it == tag.end()) {
			return;  // not a descriptor line
		}
		const uint64_t c = it->second[0], cl = it->second[1], tf = it->second[2];
		tag.erase(it);
		for (uint64_t j = 0; j < 2; j++) {
			const uint8_t *d = p.mrr_data.data() + j * RTL_DESC_BITS / 8;
			const uint64_t op = gb(d, FLD(DESC_OP)), pos = 2 * cl + j;
			if (op != RTL_OP_READ && op != RTL_OP_WRITE) {
				continue;  // a pad or the probe
			}
			auto w = std::upper_bound(db[c].begin(), db[c].end(), pos,
						  [](uint64_t x, const std::pair<uint64_t, uint64_t> &e) { return x < e.first; });
			if (w == db[c].end()) {
				bad++;
				continue;
			}
			const uint64_t cb = gb(d, FLD(DESC_CB_ARG));
			Tm &m = io[cb];
			m.t[DB_IN] = w->second;
			m.t[FETCH_OUT] = tf;
			m.t[LINE_IN] = now;
			m.got = 1u << DB_IN | 1u << FETCH_OUT | 1u << LINE_IN;
			by_lba[gb(d, FLD(DESC_LBA))] = cb;
		}
	}
	void cmd(int q, uint32_t pos, const uint8_t *c, uint64_t now)  // Ssd::on_cmd: in the cycle of its beat, after step()
	{
		Sq &x = sq[q];
		const uint64_t k = x.rd++;
		while (!x.db.empty() && x.db.front().first <= k) {
			x.db.pop_front();
		}
		auto it = by_lba.find(gb(c, FLD(NVC_CDW10)) | gb(c, FLD(NVC_CDW11)) << 32);
		auto m = it == by_lba.end() ? io.end() : io.find(it->second);
		if (k % b.pos != pos || x.db.empty() || m == io.end()) {
			bad++;
			return;
		}
		m->second.t[SQDB_OUT] = x.db.front().second;
		m->second.t[SQRD_IN] = rd_t;
		m->second.t[BEAT_OUT] = now;
		m->second.got |= 1u << SQDB_OUT | 1u << SQRD_IN | 1u << BEAT_OUT;
		by_cid[gb(c, FLD(NVC_CID))] = it->second;
		by_lba.erase(it);
	}
	void rec_line(const Ports &p, uint64_t now, bool count)  // write B: the line's records are visible
	{
		auto it = wa.find(p.mw_line);
		if (it == wa.end()) {
			bad++;
			return;
		}
		Line l = it->second.first;
		const uint64_t be = it->second.second;
		wa.erase(it);
		std::copy(p.mw_data.begin() + 8, p.mw_data.begin() + 16, l.begin() + 8);
		constexpr int RB = RTL_REC_BITS / 8;
		for (int i = 0; i < (int)l.size() / RB; i++) {
			const uint64_t need = i ? ((1ull << RB) - 1) << (RB * i) : 0xFF;  // position 0: bytes 0-7 in write A
			if ((be & need) != need) {
				continue;
			}
			const uint8_t *r = l.data() + RB * i;
			const uint64_t fl = gb(r, FLD(REC_FLAGS));
			if (!(fl & RTL_RF_VALID) || (fl & RTL_RF_FETCHED)) {
				continue;
			}
			if (fl & RTL_RF_EXC) {  // an exception (not in a passing cp2 point): its second half is the next position
				i++;
				continue;
			}
			auto m = io.find(gb(r, FLD(REC_CB_ARG)));
			if (m == io.end() || m->second.got != ALL) {
				bad++;
			} else if (count && skip) {
				skip--;
			} else if (count) {
				static const int from[STAGES] = {DB_IN, LINE_IN, SQRD_IN, CQE_IN}, to[STAGES] = {FETCH_OUT, SQDB_OUT, BEAT_OUT, RECB_OUT};
				m->second.t[RECB_OUT] = now;
				for (int s = 0; s < STAGES; s++) {
					const uint64_t a = m->second.t[from[s]], z = m->second.t[to[s]];
					bad += z < a;
					v[s].push_back(z - a);
				}
			}
			if (m != io.end()) {
				io.erase(m);
			}
		}
	}
	uint64_t n() const { return v[0].size(); }
	void print()
	{
		static const int pct[] = {1, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80, 85, 90, 95, 99};
		printf(" lat_bad=%llu", (unsigned long long)bad);
		for (int s = 0; s < STAGES; s++) {
			std::vector<uint64_t> &x = v[s];
			std::sort(x.begin(), x.end());
			const uint64_t k = x.size();
			auto at = [&](uint64_t i) { return k ? (unsigned long long)x[i] : 0ull; };
			printf(" s%d_n=%llu", s + 1, (unsigned long long)k);
			for (int c : pct) {
				printf(" s%d_p%d=%llu", s + 1, c, at(k ? (c * k + 99) / 100 - 1 : 0));  // nearest rank
			}
			printf(" s%d_max=%llu s%d_q=", s + 1, at(k ? k - 1 : 0), s + 1);
			for (uint64_t i = 0; i < NQ; i++) {
				printf("%s%llu", i ? "," : "", at((2 * i + 1) * k / (2 * NQ)));
			}
		}
	}
};

uint64_t finals(const Env &e)
{
	uint64_t n = 0;
	for (auto &k : e.cores) {
		n += k->n.finals;
	}
	return n;
}

std::vector<uint64_t> core_finals(const Env &e)
{
	std::vector<uint64_t> v;
	for (auto &k : e.cores) {
		v.push_back(k->n.finals);
	}
	return v;
}

int run_point(const Build &b, const Pt &pt)
{
	const bool pf6 = pt.kind == "pf6", cp2 = pt.kind == "cp2", lat = pt.kind == "lat";
	const bool d1 = lat && pt.d == 0, one = pf6 || d1, paced = cp2 || (lat && !d1);  // lat d 0: pf6's depth-1 set-up
	TbCfg c;
	c.b = b;
	c.clk.mhz = pt.f;
	c.ncores = pt.k;
	c.ndrives = one ? 1 : b.ndrive();
	c.mem.lat_lo = c.mem.lat_hi = c.clk.cyc(LINE_NS);
	c.ssd.lat_lo = c.ssd.lat_hi = c.clk.cyc(pt.lat_ns);
	c.ssd.err_pct = pt.err_pct;
	c.core.db_batch = one ? 1 : c.core.db_batch;  // SPDK_IAU2_DB_BATCH 64, PF-6 a doorbell per IO
	const double tdb_ns = pt.tdb_ns > 0 ? pt.tdb_ns : pt.d > 0 ? std::max(TDB_NS, (c.core.db_batch + 1) * 1000.0 / pt.d) : TDB_NS;
	c.core.t_db = c.clk.cyc(tdb_ns);
	c.wl.depth = one ? 1 : c.core.max_inflight;
	c.wl.interval = pt.d > 0 ? pt.f / pt.d : 0;
	c.wl.ios = one ? PF6_WARM + PF6_N : ~0ull >> 1;  // cp1 / cp2 / cp4 stop after the window
	std::fill(std::begin(c.wl.w), std::end(c.wl.w), 0u);
	c.wl.w[RTL_OP_READ] = (uint32_t)(100 - pt.wr_pct);
	c.wl.w[RTL_OP_WRITE] = (uint32_t)pt.wr_pct;
	c.wl.blocks = {pt.blocks};
	c.wl.drives.clear();
	for (uint32_t d = 0; d < c.ndrives; d++) {
		c.wl.drives.push_back(d);
	}
	c.tick_cyc = pt.tmin ? tick_cyc_min(b) : c.clk.cyc(TICK_NS);
	const uint64_t hold = c.clk.cyc(pt.hold_ns);
	Env e(c);
	uint64_t busy = 0, busy0 = 0;
	for (auto &k : e.cores) {
		k->on_rec = [&](const Rec &r, const Rec *x) {
			if (x && gb(x->data(), FLD(EXC_KIND)) == RTL_X_BUSY) {
				busy++;
				busy0 += gb(r.data(), FLD(REC_STATUS)) == 0;
			}
		};
	}
	Use u;
	u.fetch.assign(c.ncores, 0);
	Pf6 p6{b, e.cores[0]->blk};
	Lat lt(b, e, d1 ? PF6_WARM : 0);
	if (lat) {
		e.ssd.on_cmd = [&](int q, uint32_t pos, const uint8_t *cm) { lt.cmd(q, pos, cm, e.now); };
	}
	int64_t inuse = 0, peak = 0;
	bool win = false, neg = false;
	e.on_step = [&] {
		Probe q = e.probe();
		inuse += (int64_t)q.take - (int64_t)q.free;
		if (inuse < 0 && !neg) {
			neg = true;
			e.rep.fail("P", "slots in use below 0 at cycle %llu: a free without its take", (unsigned long long)e.now);
		}
		peak = std::max(peak, inuse);
		if (win) {
			u.add(e, q, inuse);
		}
		if (pf6 && e.cores[0]->st == Core::ACTIVE) {  // after the registration's doorbells and probe
			p6.step(e.p, e.now);
		}
		if (lat) {
			lt.step(e.p, e.now, win || d1);
		}
	};
	e.reset();
	e.bus.write(RTL_REG_HOLD_CYC, hold);
	e.bring_up();
	auto active = [&] {
		for (auto &k : e.cores) {
			if (k->st != Core::ACTIVE) {
				return false;
			}
		}
		return true;
	};
	bool ok = e.run_until(active, c.max_cycles);
	const uint64_t t_act = e.now;
	uint64_t warm = 0, w = 0, f0 = 0, fm = 0, f1 = 0;
	std::vector<uint64_t> c0(e.cores.size()), c1(e.cores.size());  // per-core finals at the window edges
	if (!one && ok) {
		uint32_t tk = e.probe().tick;
		if (pt.tmin) {
			ok = e.run_until([&] { return e.probe().tick != tk; }, c.max_cycles);
		} else {
			// paced cores: also two doorbell batches plus L, so the first batches have completed
			const uint64_t b2 = (uint64_t)std::ceil(2 * c.core.db_batch * c.wl.interval) + c.ssd.lat_hi;
			e.run_until([] { return false; }, std::max({WARM_MIN, 3 * (c.ssd.lat_hi + c.mem.lat_hi), b2}));
		}
		warm = e.now - t_act;
		if (paced) {
			const double batch = c.core.db_batch * c.wl.interval;
			w = (uint64_t)std::llround(std::ceil(std::max<double>(WIN_MIN, CP2_INTERVALS * c.wl.interval) / batch) * batch);
		} else {
			w = WIN_MIN;
		}
		f0 = finals(e);
		c0 = core_finals(e);
		win = true;
		const uint64_t ws = e.now;
		tk = e.probe().tick;
		if (pt.tmin) {  // one tick period: the sweep pass of that tick runs inside the window
			ok = e.run_until([&] { return e.probe().tick != tk; }, c.max_cycles);
			w = e.now - ws;
			fm = f0;
		} else {
			e.run_until([] { return false; }, w / 2);
			fm = finals(e);
			e.run_until([] { return false; }, w - w / 2);
		}
		f1 = finals(e);
		c1 = core_finals(e);
		win = false;
		for (auto &k : e.cores) {
			k->wl.ios = k->n.submitted;  // stop issuing, ring what is pending; every IO drains
			k->ring(e.now);
		}
	}
	ok = ok && e.run_until([&] { return e.cores_done(); }, c.max_cycles);
	if (!ok) {
		e.rep.fail("S8", "perf point %s: cores not done after %llu cycles", pt.tag().c_str(), (unsigned long long)c.max_cycles);
	}
	// every IO is complete, so only the CQ head reports and the last record lines are left; a failed point skips the drain
	// (with TICK 2 s its bound of 3 ticks is hours of simulation)
	S8End s8;
	if (ok) {
		s8 = s8_end(e);
		if (!s8.got) {
			e.rep.fail("P", "counter reads not answered after a perf run");
		}
		std::vector<uint32_t> zero(std::begin(S8_CNTS), std::end(S8_CNTS));
		zero.push_back(RTL_CNT_BAD);
		for (uint32_t k : zero) {
			if (s8.cv[k]) {
				e.rep.fail("P", "counter %u reads %llu after a perf run", k, (unsigned long long)s8.cv[k]);
			}
		}
	}
	const uint64_t busy_cnt = s8.cv[RTL_CNT_BUSY];
	if (ok && busy != busy_cnt) {
		e.rep.fail("P", "%llu BUSY records seen, the BUSY counter reads %llu", (unsigned long long)busy, (unsigned long long)busy_cnt);
	}
	e.rep.summary();
	uint64_t errs = 0, retries = 0;
	for (auto &k : e.cores) {
		errs += k->n.errors;
		retries += k->n.retries;
	}
	const uint64_t ios = f1 - f0;
	printf("PERF kind=%s var=%s f=%g k=%u d=%g hold_ns=%g lat_ns=%g tdb_ns=%g tick_cyc=%llu hold_cyc=%llu fetch_tile=%u pool=%u "
	       "slots=%u guar=%u cycles=%llu sb_errors=%llu busy=%llu busy0=%llu busy_cnt=%llu errs=%llu retries=%llu peak_slots=%lld",
	       pt.kind.c_str(), pt.var.c_str(), pt.f, pt.k, pt.d, pt.hold_ns, pt.lat_ns, tdb_ns, (unsigned long long)c.tick_cyc,
	       (unsigned long long)hold, b.fetch_tile, b.slots - b.cores * b.guar, b.slots, b.guar, (unsigned long long)e.now, (unsigned long long)e.rep.total,
	       (unsigned long long)busy, (unsigned long long)busy0, (unsigned long long)busy_cnt, (unsigned long long)errs,
	       (unsigned long long)retries, (long long)peak);
	if (pf6) {
		p6.print();
		printf(" ok=%d\n", ok && (int)p6.io.size() == PF6_N);
		return ok && e.rep.total == 0 && (int)p6.io.size() == PF6_N ? 0 : 1;
	}
	if (d1) {
		lt.print();
		ok = ok && lt.n() == PF6_N && lt.bad == 0;
		printf(" ok=%d\n", ok);
		return ok && e.rep.total == 0 ? 0 : 1;
	}
	auto cpio = [](uint64_t cyc, uint64_t n) { return n ? (double)cyc / (double)n : 0.0; };
	auto rate = [&](uint64_t cyc, uint64_t n) { return cyc ? pt.f * (double)n / (double)cyc : 0.0; };
	const double miops = rate(w, ios);
	const uint64_t h1 = pt.tmin ? 0 : w / 2, h2 = pt.tmin ? 0 : w - w / 2;  // tmin: one tick period, no halves
	uint64_t cmin = ~0ull, cmax = 0;
	for (size_t i = 0; i < c0.size(); i++) {
		cmin = std::min(cmin, c1[i] - c0[i]);
		cmax = std::max(cmax, c1[i] - c0[i]);
	}
	printf(" warm=%llu win=%llu ios=%llu cpio=%.4f miops=%.3f cpio_h1=%.4f cpio_h2=%.4f miops_h1=%.3f miops_h2=%.3f core_min=%llu "
	       "core_max=%llu",
	       (unsigned long long)warm, (unsigned long long)w, (unsigned long long)ios, cpio(w, ios), miops, cpio(h1, fm - f0),
	       cpio(h2, f1 - fm), rate(h1, fm - f0), rate(h2, f1 - fm), (unsigned long long)(c0.empty() ? 0 : cmin),
	       (unsigned long long)cmax);
	u.print(ios);
	if (paced) {
		const double offered = pt.k * pt.d;
		printf(" offered=%.3f delivered=%.3f pass=%d", offered, miops, miops >= CP2_SHARE * offered && busy0 == 0 && e.rep.total == 0);
	}
	if (lat) {
		lt.print();
		ok = ok && lt.n() > 0 && lt.bad == 0;
	}
	printf(" ok=%d\n", ok);
	return ok && e.rep.total == 0 ? 0 : 1;
}

// One number of a flag: the whole string, at least min; else exit 2
double num(const char *flag, const char *s, double min)
{
	char *end;
	double x = strtod(s, &end);
	if (end == s || *end || !(x >= min)) {
		const bool pos = min == DBL_MIN;
		fprintf(stderr, "perf: bad %s '%s' (want a number %s %g)\n", flag, s, pos ? ">" : ">=", pos ? 0.0 : min);
		exit(2);
	}
	return x;
}

// A comma list of numbers, each at least min (DBL_MIN: positive)
std::vector<double> list(const char *flag, const char *s, double min)
{
	std::vector<double> v;
	const std::string all(s);
	for (size_t i = 0, j; i <= all.size(); i = j + 1) {
		j = std::min(all.find(',', i), all.size());
		v.push_back(num(flag, all.substr(i, j - i).c_str(), min));
	}
	return v;
}

void usage()
{
	fprintf(stderr, "usage: tile_tb --mode perf --perf cp1|cp2|cp4|pf6|lat [--clock-mhz F,..] [--demand D,..] [--cores K,..] "
			"[--hold-ns H,..] [--t-db-ns T] [--jobs N] [--out-dir DIR]\n");
	exit(2);
}

}  // namespace

int perf_main(const Build &b, int argc, char **argv)
{
	std::string kind, out = "results/iau_rtl/sim/perf";
	std::vector<double> fs = {300, 500, 1000}, ds = {4.73, 15.0, 17.7, 32.2}, hs = {0, HOLD_NS}, ks;  // ks: lat only
	int jobs = 8;
	double tdb = 0;
	for (int i = 1; i < argc; i += 2) {
		if (i + 1 >= argc) {
			usage();
		}
		const char *f = argv[i], *v = argv[i + 1];
		if (!strcmp(f, "--mode")) continue;
		else if (!strcmp(f, "--perf")) kind = v;
		else if (!strcmp(f, "--clock-mhz")) fs = list(f, v, DBL_MIN);
		else if (!strcmp(f, "--demand")) ds = list(f, v, DBL_MIN);
		else if (!strcmp(f, "--hold-ns")) hs = list(f, v, 0);  // 0 is a legal hold
		else if (!strcmp(f, "--cores")) {
			ks = list(f, v, 1);
			for (double k : ks) {
				if (k != std::floor(k) || k > b.cores) usage();
			}
		}
		else if (!strcmp(f, "--t-db-ns")) tdb = num(f, v, 0);
		else if (!strcmp(f, "--jobs")) {
			double j = num(f, v, 1);
			if (j != std::floor(j)) usage();
			jobs = (int)j;
		}
		else if (!strcmp(f, "--out-dir")) out = v;
		else usage();
	}
	// the forked points run under the plan's guard: from the repository root, CPUs 8-15, no realcore campaign running
	int g = system("bash -c 'source rtl/iau/scripts/guard.sh'");
	if (g != 0) {
		fprintf(stderr, "perf: refused by rtl/iau/scripts/guard.sh (exit %d): run from the repository root under taskset -c 8-15\n",
			WIFEXITED(g) ? WEXITSTATUS(g) : -1);
		return WIFEXITED(g) && WEXITSTATUS(g) ? WEXITSTATUS(g) : 2;  // 75 campaign, 64 affinity, as guard.sh
	}
	if (!b.is_must_size()) {
		fprintf(stderr, "perf: the bench runs on the must build\n");
		return 2;
	}
	if (ks.empty()) {
		for (uint32_t k = 1; k <= b.cores; k++) {
			ks.push_back(k);
		}
	}
	std::vector<Pt> pts;
	for (double f : fs) {
		Pt p;
		p.kind = kind;
		p.f = f;
		p.k = b.cores;
		p.tdb_ns = tdb;
		if (kind == "cp1") {
			pts.push_back(p);
			p.var = "w50", p.wr_pct = 50, pts.push_back(p);
			p.var = "err1", p.wr_pct = 0, p.err_pct = 1, pts.push_back(p);
			p.var = "tmin", p.err_pct = 0, p.tmin = true, pts.push_back(p);
			p.var = "p4", p.tmin = false, p.blocks = 4 * BLOCKS_4K, pts.push_back(p);
			p.var = "h0", p.blocks = BLOCKS_4K, p.hold_ns = 0, pts.push_back(p);
		} else if (kind == "cp4") {
			p.lat_ns = L_CP4_NS;
			pts.push_back(p);
		} else if (kind == "cp2") {
			for (double d : ds) {
				for (uint32_t k = 1; k <= b.cores; k++) {
					p.d = d, p.k = k, pts.push_back(p);
				}
			}
		} else if (kind == "pf6") {
			for (double h : hs) {
				p.k = 1, p.hold_ns = h, pts.push_back(p);
			}
		} else if (kind == "lat") {
			for (double h : hs) {
				p.hold_ns = h, p.k = 1, p.d = 0, pts.push_back(p);  // depth 1
				for (double d : ds) {
					for (double k : ks) {
						p.d = d, p.k = (uint32_t)k, pts.push_back(p);
					}
				}
			}
		} else {
			fprintf(stderr, "perf: --perf cp1|cp2|cp4|pf6|lat\n");
			return 2;
		}
	}
	namespace fsys = std::filesystem;
	const fsys::path dir = fsys::path(out) / kind;
	fsys::create_directories(dir);
	for (auto &pt : pts) {  // only the old logs of the points this run replaces
		fsys::remove(dir / (pt.tag() + ".log"));
	}
	Verilated::commandArgs(argc, argv);
	Verilated::randReset(0);
	Verilated::fatalOnError(false);  // an SVA $error counts as a failure of the point (Env::step), it does not abort
	std::vector<int> rc(pts.size(), -1);
	std::map<pid_t, size_t> run;
	auto stop = [&](const char *what) {  // a failed fork or wait: end the children this run started
		perror(what);
		for (auto &kv : run) {
			kill(kv.first, SIGTERM);
		}
		for (auto &kv : run) {
			waitpid(kv.first, nullptr, 0);
		}
		return 1;
	};
	size_t next = 0;
	fflush(stdout);
	while (next < pts.size() || !run.empty()) {
		while ((int)run.size() < jobs && next < pts.size()) {
			pid_t pid = fork();
			if (pid == 0) {
				if (!freopen((dir / (pts[next].tag() + ".log")).c_str(), "w", stdout)) {
					_exit(3);
				}
				int r = run_point(b, pts[next]);
				fflush(stdout);
				_exit(r);
			}
			if (pid < 0) {
				return stop("fork");
			}
			run[pid] = next++;
		}
		int st = 0;
		pid_t pid = wait(&st);
		if (pid < 0) {
			return stop("wait");
		}
		rc[run[pid]] = WIFEXITED(st) ? WEXITSTATUS(st) : 128 + WTERMSIG(st);
		run.erase(pid);
	}
	int bad = 0;
	for (size_t i = 0; i < pts.size(); i++) {
		std::string line, path = (dir / (pts[i].tag() + ".log")).string();
		FILE *fp = fopen(path.c_str(), "r");
		char buf[8192];
		while (fp && fgets(buf, sizeof buf, fp)) {
			if (!strncmp(buf, "PERF ", 5)) {
				line = buf;
			}
		}
		if (fp) {
			fclose(fp);
		}
		if (rc[i] != 0 || line.empty()) {
			printf("PERF FAIL %s rc=%d (%s)\n", pts[i].tag().c_str(), rc[i], path.c_str());
			bad++;
		} else {
			fputs(line.c_str(), stdout);
		}
	}
	printf("PERF %s %s points=%zu failed=%d logs=%s\n", bad ? "FAIL" : "DONE", kind.c_str(), pts.size(), bad, dir.c_str());
	return bad ? 1 : 0;
}

// Port recording for the gate replay (Task 26): tile_tb --mode ports --perf cp1 --clock-mhz F --ssd-ns L --cycles N --dump FILE
// One cp1 point (read variant, every core saturated, the point's latencies) run until N cycles are recorded, reset included.
int ports_main(const Build &b, int argc, char **argv)
{
	double f = 1000, lat = L_NS;
	uint64_t cycles = 20000;
	const char *dump = nullptr;
	for (int i = 1; i + 1 < argc; i += 2) {
		const char *k = argv[i], *v = argv[i + 1];
		if (!strcmp(k, "--clock-mhz")) f = atof(v);
		else if (!strcmp(k, "--ssd-ns")) lat = atof(v);
		else if (!strcmp(k, "--cycles")) cycles = strtoull(v, nullptr, 0);
		else if (!strcmp(k, "--dump")) dump = v;
		else if (!strcmp(k, "--perf")) {
			if (strcmp(v, "cp1")) usage();  // the only recorded point
		}
		else if (strcmp(k, "--mode")) usage();
	}
	if (!dump || !b.is_must_size()) {
		fprintf(stderr, "ports: needs --dump FILE and the must build\n");
		return 2;
	}
	TbCfg c;
	c.b = b;
	c.clk.mhz = f;
	c.ncores = b.cores;
	c.ndrives = b.ndrive();
	c.mem.lat_lo = c.mem.lat_hi = c.clk.cyc(LINE_NS);
	c.ssd.lat_lo = c.ssd.lat_hi = c.clk.cyc(lat);
	c.wl.depth = c.core.max_inflight;
	c.wl.ios = ~0ull >> 1;
	std::fill(std::begin(c.wl.w), std::end(c.wl.w), 0u);
	c.wl.w[RTL_OP_READ] = 100;
	c.wl.blocks = {BLOCKS_4K};
	c.wl.drives.clear();
	for (uint32_t d = 0; d < c.ndrives; d++) c.wl.drives.push_back(d);
	c.core.t_db = c.clk.cyc(TDB_NS);
	c.tick_cyc = c.clk.cyc(TICK_NS);
	Verilated::commandArgs(argc, argv);
	Verilated::randReset(0);
	Verilated::fatalOnError(false);
	dump_open(dump, cycles);
	Env e(c);
	e.reset();
	e.bus.write(RTL_REG_HOLD_CYC, c.clk.cyc(HOLD_NS));
	e.bring_up();
	bool full = e.run_until([] { return dump_full(); }, cycles);
	uint64_t fin = finals(e), n = dump_cycles();
	bool closed = dump_close();
	printf("PORTS cycles=%llu finals=%llu sb_errors=%llu\n", (unsigned long long)n, (unsigned long long)fin,
	       (unsigned long long)e.rep.total);
	if (!full || n != cycles || !closed) {
		printf("PORTS FAIL recorded %llu of %llu cycles%s\n", (unsigned long long)n, (unsigned long long)cycles,
		       closed ? "" : ", write error");
		return 1;
	}
	return e.rep.total == 0 ? 0 : 1;
}

}  // namespace iau2
