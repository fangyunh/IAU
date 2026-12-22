// rand.cpp: constrained-random mode of the tile testbench (plan Task 20a): tile_tb --mode rand --seed N [--ios N] [flags].
// rand_config() draws every knob from the seed alone, so the seed reproduces the run; flags after it override single knobs
// (the F12 soak's --err-pct 1). rand_run() lets the cores run their own workload (Core::gen, D-042 policy) and fires the drawn
// events; the scoreboard (S1-S8) and every bound assertion check the run; rand_end() reads the counters and prints
// RAND PASS|FAIL seed=<s> ios=<n> errors=<e>. The knobs are printed as one RAND KNOBS line, the events as they fire.
// Every draw is legal driver, drive and platform behaviour (driver misbehaviour is the directed scenarios' business):
//  - driver: one drive command sequence at a time by one core, DRIVE_DOWN, its answer, STATE := 0, the SSD deletes, creates,
//    STATE := 1, then DRIVE_RETRY_ALL or GIVEUP_ALL (D-043, design.md 3); a dead GIVEUP_ALL is always followed by that reset;
//    DETACH or a drop (REGISTERED := 0) only with no control answer outstanding, re-registration once REGISTERED reads 0;
//    SHUTDOWN only after the last IO is submitted, then every core detaches; TICK_CYC at least twice the longest drive latency.
//  - drive: error completions and withheld commands (released later: a late completion) on ops whose command key (cdw10-11) is
//    unique; foreign CQ writes and SQ reads (refused at the face, B-081, B-083) at any time; strays (cid >= SLOTS) and duplicate
//    CQEs (posted right behind the genuine one, so B-094 / B-096 / B-097 drop them before the slot can be reused) only in light
//    seeds: their sum of depths keeps every CQ far from full (an injected CQE takes a CQ entry that queue room does not count,
//    B-067), and a success's duplicate finds thousands of slots ahead of its own in the FIFO free list (B-051).
//  - platform: a read error on a descriptor line (A-08 drop).
#include <unordered_set>

#include "scen_tk.h"

namespace iau2 {
namespace {

enum { EV_ABORT, EV_DRIVE, EV_DETACH, EV_DROP, EV_CHANGE, EV_FLOOD, EV_N };
const char *const EV_NAME[EV_N] = {"abort", "drive", "detach", "drop", "change", "flood"};
struct Ev {
	double at;  // fires once this share of the seed's IOs is submitted and its precondition holds
	int k, arg;
	bool done;
};

// light seed: sum of depths (+ about 100 unreported CQ entries) far below POS - 1 (320 at POS 512)
uint32_t light_depth(const Build &b) { return b.pos * 5 / 8; }
// a stray goes to a queue only below this many CQ entries plus commands it still owes (128 at POS 512)
uint32_t inj_load(const Build &b) { return b.pos / 4; }

struct Knobs {
	uint64_t ios = 0, flood_lat = 0, tick_lo = 0, hold_cyc = 0;
	std::vector<uint32_t> depth, interval, retry;  // per core (drawn for every core of the build)
	int nr_pct = 0, hold_bp = 0, dup_bp = 0, stray_bp = 0, foreign_bp = 0;  // _bp: per 10,000 commands read
	bool flood = false, light = false, shutdown = false;
	bool tick_min = false, tick_chg = false;  // TICK_CYC drawn >= TICK_CYC_MIN; a change event wrote TICK_CYC
	std::vector<Ev> ev;
};
Knobs K;

struct Res {  // what rand_run did, for rand_end
	uint64_t drops = 0, inj1 = 0, fcqe = 0, fsq = 0, strays = 0, holds = 0, errs = 0, fired[EV_N] = {};
	bool hang = false, shut = false;
} RS;

int bpd(Rng &r) { return r.pct(40) ? 0 : r.pct(20) ? 70 : (int)r.range(1, 40); }  // a ready low with this % per cycle
bool bp(Rng &r, int n) { return n > 0 && (int)(r.next() % 10000) < n; }
uint64_t hold_draw(Rng &r) { return r.pct(25) ? 0 : r.pct(33) ? r.range(1, 16) : r.range(64, 256); }  // HOLD_CYC (testbed 128 ns)

// The run: the per-core life (RUN, DETACH sent or dropped, waiting to register again, gone), the drive command sequence, the
// drop by a descriptor-line read error, the SHUTDOWN, the withheld commands' releases and the drive-side injections.
struct R {
	Env &e;
	H &h;
	Rng rg;
	const Build &b;
	enum { RUN, DET, DOWN, GONE };
	std::vector<int> cs;
	std::vector<uint64_t> pushed, back;  // per core: answered control ops pushed, cycle to register again
	std::unordered_set<uint64_t> got, heldk;
	std::multimap<uint64_t, uint64_t> rel;  // release cycle -> withheld command key
	uint64_t tick, ck = 0, sdck = 0, until = 0, dropl = 0, nerr0 = 0, quiet = 0, ndb = 0, lat0_lo = 0, lat0_hi = 0;
	bool flood_on = false;
	int ds = 0, form = 0, adm = -1, dropc = -1, sd = 0;
	uint32_t dd = 0;

	R(Env &e_, H &h_)
		: e(e_), h(h_), rg(e_.cfg.seed * 0x2545F4914F6CDD1Dull + 3), b(e_.cfg.b), cs(e_.cores.size(), RUN),
		  pushed(e_.cores.size()), back(e_.cores.size()), tick(e_.cfg.tick_cyc)
	{
	}

	uint64_t ctl(int c, uint8_t op, uint32_t d, uint16_t st = 0, uint64_t arg = 0)
	{
		pushed[c] += op != RTL_OP_DETACH;
		return h.ctl(c, op, d, arg, st);
	}

	void setup()
	{
		const size_t n = e.cores.size();
		uint64_t sum = 0, left = K.ios;
		for (size_t c = 0; c < n; c++) {
			sum += K.flood ? 1 : K.depth[c];
		}
		for (size_t c = 0; c < n; c++) {
			Core &k = *e.cores[c];
			// IOs in proportion to the depth, so the cores end together (a flood runs every core at the in-flight bound);
			// shortcut: per-seed cost bound, not a demand model (Task 21's bench sets demands)
			k.wl.ios = c + 1 == n ? left : K.ios * (K.flood ? 1 : K.depth[c]) / sum;
			left -= k.wl.ios;
			k.wl.depth = K.depth[c];
			K.interval[c] = (uint32_t)std::min<uint64_t>(K.interval[c], 600000 / std::max<uint64_t>(1, k.wl.ios));
			k.wl.interval = K.interval[c];
			k.cfg.retry_count = K.retry[c];
			k.on_rec = [this](const Rec &r, const Rec *x) {
				uint64_t cb = gb(r.data(), FLD(REC_CB_ARG));
				if (!x && cb >> 56 == 0xC0) {
					got.insert(cb);  // a control answer (Core::send_ctl cookie)
				}
			};
		}
		K.light = !K.flood && sum <= light_depth(b);  // again for the cores of this run (a --cores flag may differ from the draw)
		e.ssd.on_cmd = [this](int q, uint32_t, const uint8_t *c) { cmd(q, c); };
		e.ssd.on_cqe = [](int, uint16_t, uint16_t, uint32_t, int inj) {
			RS.inj1 += inj == 1;
			RS.fcqe += inj == 2;
		};
		e.bus.write(RTL_REG_HOLD_CYC, K.hold_cyc);
	}

	// a command the drive read: errors, withholding and duplicates on unique command keys; strays and foreign accesses
	void cmd(int, const uint8_t *c)
	{
		uint32_t opc = (uint32_t)gb(c, FLD(NVC_OPC));
		if (opc == NOPC_READ || opc == NOPC_WRITE || opc == NOPC_COMPARE || opc == NOPC_WZ || opc == NOPC_VERIFY) {
			uint64_t key = gb(c, FLD(NVC_CDW10)) | gb(c, FLD(NVC_CDW11)) << 32;
			Fault &f = e.ssd.plan[key];  // an entry for every such command: the SSD's own err_pct then applies to the others only
			if (rg.pct(e.ssd.cfg.err_pct)) {
				f.nerr = f.tries + 1;  // this attempt completes with an error
				f.errst = rg.pct(K.nr_pct) ? (rg.pct(50) ? ST_DATA_XFER : NVME_ST_INVALID_FIELD) : NVME_ST_NS_NOT_READY;
				RS.errs++;
			}
			if (bp(rg, K.hold_bp) && heldk.insert(key).second) {
				f.hold = true;
				rel.insert({e.now + rg.range(tick / 5, tick * 5 / 2), key});  // 0 to 2 timeouts (1 to 3 ticks each, B-119)
				RS.holds++;
			}
			f.dup |= K.light && bp(rg, K.dup_bp);
		}
		if (K.light && bp(rg, K.stray_bp)) {
			uint32_t q = (uint32_t)rg.range(0, e.cfg.ndrives * b.qpd - 1);
			if (e.ssd.on((int)q) && !(ds && q / b.qpd == dd) && e.ssd.load((int)q) < inj_load(b)) {
				e.ssd.stray((int)q, (uint16_t)rg.range(b.slots, 0xFFFF), 0);
				RS.strays++;
			}
		}
		if (bp(rg, K.foreign_bp) && e.cfg.ndrives >= 2) {
			uint32_t q = (uint32_t)rg.range(0, e.cfg.ndrives * b.qpd - 1), src = (uint32_t)rg.range(0, e.cfg.ndrives - 2);
			src += src >= q / b.qpd;  // any other attached drive
			if (rg.pct(50)) {
				e.ssd.foreign_cqe((int)src, (int)q, (uint16_t)rg.range(0, 0xFFFF));
			} else {
				e.ssd.foreign_sq_read((int)src, (int)q);
				RS.fsq++;
			}
		}
	}

	// a core for an event: running and active, not drop-armed; strict: also not the drive sequence's core, no answer outstanding
	int pick(bool strict)
	{
		const int n = (int)cs.size(), s = (int)rg.range(0, n - 1);
		for (int i = 0; i < n; i++) {
			int c = (s + i) % n;
			const Core &k = *e.cores[c];
			if (cs[c] == RUN && k.st == Core::ACTIVE && c != dropc && (!strict || (c != adm && pushed[c] == k.n.answers))) {
				return c;
			}
		}
		return -1;
	}

	void abort(int c, int arg)
	{
		Core &k = *e.cores[c];
		uint32_t d = 0;
		uint64_t cb = 0xDEADBEEF0000ull;  // no IO's cb_arg: each is at least 1 << 48 ((core + 1) << 48 | seq, or a shared tag with bit 47)
		for (uint64_t j = 1; j <= 8 && j <= k.pos; j++) {  // one of the core's last descriptors: maybe not yet announced
			Desc x = k.at(k.pos - j);
			uint32_t op = (uint32_t)gb(x.data(), FLD(DESC_OP));
			if (op >= RTL_OP_READ && op <= RTL_OP_PASSTHRU) {
				d = (uint32_t)gb(x.data(), FLD(DESC_DRIVE));
				cb = gb(x.data(), FLD(DESC_CB_ARG));
				break;
			}
		}
		if (arg < 15) {
			d = (d + 1) % e.cfg.ndrives;  // the IO named on another drive: nothing cancelled
		} else if (arg < 25) {
			cb = 0xDEADBEEF0000ull;
		}
		ctl(c, RTL_OP_ABORT, d, 0, cb);
	}

	bool fire(const Ev &v)
	{
		switch (v.k) {
		case EV_ABORT: {
			int c = pick(false);
			if (c < 0) {
				return false;
			}
			abort(c, v.arg);
			break;
		}
		case EV_DRIVE: {
			int c = ds ? -1 : pick(false);
			if (c < 0) {
				return false;
			}
			adm = c;
			form = v.arg;  // 0 reset RETRY_ALL, 1 reset GIVEUP_ALL, 2 dead GIVEUP_ALL then reset RETRY_ALL
			dd = (uint32_t)rg.range(0, e.cfg.ndrives - 1);
			ck = ctl(c, RTL_OP_DRIVE_DOWN, dd);
			ds = 1;
			printf("RAND EVENT @%llu drive %u form %d by core %d\n", (unsigned long long)e.now, dd, form, c);
			return true;  // counted when the sequence ends
		}
		case EV_DETACH:
		case EV_DROP: {
			int c = pick(true);
			if (c < 0) {
				return false;
			}
			Core &k = *e.cores[c];
			if (v.k == EV_DETACH) {
				ctl(c, RTL_OP_DETACH, 0);
				cs[c] = DET;
			} else if (v.arg == 0 || dropc >= 0 || k.n.submitted + 64 > k.wl.ios) {  // the driver writes REGISTERED := 0
				e.bus.write(k.blk + RTL_REG_REGISTERED, 0);
				k.st = Core::DETACHING;
				cs[c] = DET;
				RS.drops++;
			} else {  // the next descriptor line the core fills answers mrr_err
				dropl = k.desc_base / (RTL_LINE_W / 8) + (k.pos / (RTL_LINE_W / RTL_DESC_BITS)) % b.desc_lines;
				e.mem.err_lines.insert(dropl);
				nerr0 = e.mem.n_errs;
				dropc = c;
			}
			printf("RAND EVENT @%llu %s form %d core %d\n", (unsigned long long)e.now, EV_NAME[v.k], v.k == EV_DROP ? v.arg : 0, c);
			break;
		}
		case EV_CHANGE: {
			uint64_t hv = hold_draw(rg);
			if (v.arg & 1) {
				e.bus.write(RTL_REG_HOLD_CYC, hv);
			}
			if (v.arg & 2) {
				tick = rg.range(K.tick_lo, K.tick_lo + 100000);
				e.bus.write(RTL_REG_TICK_CYC, tick);
				K.tick_chg = true;
				e.cfg.tick_cyc = std::max(e.cfg.tick_cyc, tick);  // the S8 drain bound
			}
			printf("RAND EVENT @%llu change%s%llu%s%llu\n", (unsigned long long)e.now, v.arg & 1 ? " HOLD_CYC=" : "",
			       (unsigned long long)(v.arg & 1 ? hv : 0), v.arg & 2 ? " TICK_CYC=" : "", (unsigned long long)(v.arg & 2 ? tick : 0));
			break;
		}
		default:  // EV_FLOOD: every core at its in-flight bound, the drive slow: admissions run into SLOTS (and BUSY)
			for (auto &k : e.cores) {
				k->wl.depth = k->cfg.max_inflight;
				k->wl.interval = 0;
			}
			lat0_lo = e.ssd.cfg.lat_lo;
			lat0_hi = e.ssd.cfg.lat_hi;
			flood_on = true;
			e.ssd.cfg.lat_lo = K.flood_lat;
			e.ssd.cfg.lat_hi = K.flood_lat + 10000;
			e.cfg.ssd.lat_hi = std::max(e.cfg.ssd.lat_hi, e.ssd.cfg.lat_hi);
			printf("RAND EVENT @%llu flood latency %llu\n", (unsigned long long)e.now, (unsigned long long)K.flood_lat);
		}
		RS.fired[v.k]++;
		return true;
	}

	// the drive command sequence of form `form` on drive dd by core adm
	void drive(uint64_t now)
	{
		switch (ds) {
		case 1:  // DRIVE_DOWN answered: the dead form gives up first, the drive stays down
			if (!got.count(ck)) {
				return;
			}
			if (form == 2) {
				ck = ctl(adm, RTL_OP_DRIVE_GIVEUP_ALL, dd, ST_ABORT_REQ);
				ds = 2;
				return;
			}
			until = now;
			ds = 3;
			return;
		case 2:  // dead GIVEUP_ALL answered: late completions free its quarantined slots for a while
			if (!got.count(ck)) {
				return;
			}
			until = now + rg.range(0, 3 * e.ssd.cfg.lat_hi + 20000);
			ds = 3;
			return;
		case 3:  // the driver deletes the queues: STATE := 0 first (D-043)
			if (now < until) {
				return;
			}
			h.qdel(dd);
			quiet = ndb = 0;
			ds = 4;
			return;
		case 4:  // the STATE writes taken (bus idle, 8 cycles for the gate), then the 2-entry db skid empty or drained twice
			if (quiet < 8) {
				quiet = e.bus.idle() ? quiet + 1 : 0;
				return;
			}
			ndb += e.p.db_valid && e.p.db_ready;
			if (e.p.db_valid && ndb < 2) {
				return;
			}
			h.ssd_del(dd);
			until = now + rg.range(0, 3000);
			ds = 5;
			return;
		case 5:  // created again at the SSD, STATE := 1 (D-039), then the reset form
			if (now < until) {
				return;
			}
			h.qcre(dd);
			ck = form == 1 ? ctl(adm, RTL_OP_DRIVE_GIVEUP_ALL, dd, ST_SQ_DEL) : ctl(adm, RTL_OP_DRIVE_RETRY_ALL, dd);
			ds = 6;
			return;
		default:
			if (got.count(ck)) {
				RS.fired[EV_DRIVE]++;
				ds = 0;
				adm = -1;
			}
		}
	}

	// SHUTDOWN once every IO is submitted (no other sequence running, every core active or gone), then every core detaches
	void shut(double prog)
	{
		if (sd == 0) {
			if (prog < 1 || ds || dropc >= 0) {
				return;
			}
			int a = -1;
			for (size_t c = 0; c < cs.size(); c++) {
				if (cs[c] == RUN && e.cores[c]->st == Core::ACTIVE) {
					a = a < 0 ? (int)c : a;
				} else if (cs[c] != GONE) {
					return;
				}
			}
			if (a < 0) {
				sd = 3;
				return;
			}
			sdck = ctl(a, RTL_OP_SHUTDOWN, 0, ST_ABORT_REQ);
			sd = 1;
			RS.shut = true;
			printf("RAND EVENT @%llu shutdown by core %d\n", (unsigned long long)e.now, a);
			return;
		}
		if (sd == 1 && got.count(sdck)) {
			sd = 2;
		}
		if (sd == 2) {
			bool all = true;
			for (size_t c = 0; c < cs.size(); c++) {
				Core &k = *e.cores[c];
				if (cs[c] == RUN && k.st == Core::ACTIVE && pushed[c] == k.n.answers) {
					ctl((int)c, RTL_OP_DETACH, 0);
					cs[c] = DET;
				}
				all &= cs[c] == GONE;
			}
			sd = all ? 3 : 2;
		}
	}

	void cycle()
	{
		const uint64_t now = e.now;
		while (!rel.empty() && rel.begin()->first <= now) {
			e.ssd.release(rel.begin()->second);
			rel.erase(rel.begin());
		}
		uint64_t sub = 0;
		for (size_t c = 0; c < cs.size(); c++) {
			Core &k = *e.cores[c];
			sub += k.n.submitted;
			if (cs[c] == DET && k.st == Core::DETACHED) {  // REGISTERED reads 0: register again after the orphans' completions
				cs[c] = sd == 0 && k.n.submitted < k.wl.ios ? DOWN : GONE;
				back[c] = now + 2 * e.ssd.cfg.lat_hi + rg.range(0, 5000);
			} else if (cs[c] == DOWN && now >= back[c]) {
				k.start(now);
				cs[c] = RUN;
			}
		}
		if (dropc >= 0) {
			Core &k = *e.cores[dropc];
			if (e.mem.n_errs > nerr0 || k.done()) {  // the line was read (the core is dropped, A-08), or never filled
				e.mem.err_lines.erase(dropl);
				if (e.mem.n_errs > nerr0) {
					k.st = Core::DETACHING;
					cs[dropc] = DET;
					RS.drops++;
				}
				dropc = -1;
			}
		}
		if (ds) {
			drive(now);
		}
		const double prog = K.ios ? (double)sub / (double)K.ios : 1.0;
		if (flood_on && prog >= 1) {  // the flood phase ends with the last submission (pass-through IOs hold one of the PT_N
			flood_on = false;          // entries until their slot is freed, A-03: at the flood latency the tail would crawl)
			e.ssd.cfg.lat_lo = lat0_lo;
			e.ssd.cfg.lat_hi = lat0_hi;
			printf("RAND EVENT @%llu flood end\n", (unsigned long long)now);
		}
		if (K.shutdown) {
			shut(prog);
		}
		for (Ev &v : K.ev) {
			if (!v.done && v.at <= prog && sd == 0) {
				v.done = fire(v);
			}
		}
	}

	bool finished() const
	{
		if (!rel.empty() || ds || dropc >= 0 || (K.shutdown && sd != 3)) {
			return false;
		}
		for (size_t c = 0; c < cs.size(); c++) {
			const Core &k = *e.cores[c];
			if (cs[c] != GONE && !(cs[c] == RUN && k.st == Core::ACTIVE && k.done())) {
				return false;
			}
		}
		return true;
	}

	void run()
	{
		const uint64_t t0 = e.now;
		while (!finished() && !Verilated::gotFinish()) {
			if (e.now - t0 > e.cfg.max_cycles) {
				RS.hang = true;
				std::string st;
				for (size_t c = 0; c < cs.size(); c++) {
					const Core &k = *e.cores[c];
					st += " " + std::to_string(cs[c]) + "/" + std::to_string(k.st) + "/" + std::to_string(k.n.submitted) + "/" +
					      std::to_string(k.n.finals) + "/" + std::to_string(k.done());
				}
				e.rep.fail("RAND", "not finished after %llu cycles: drive seq %d, drop core %d, shutdown %d, releases %zu; "
					   "cores (life/state/submitted/finals/done):%s", (unsigned long long)e.cfg.max_cycles, ds, dropc, sd,
					   rel.size(), st.c_str());
				return;
			}
			cycle();
			e.step();
		}
	}
};

}  // namespace

void rand_config(TbCfg &c, uint64_t ios)
{
	setvbuf(stdout, nullptr, _IOLBF, 0);  // a seed killed by the regression's timeout keeps its log lines
	// one stream per knob group, seeded from the seed and the group alone (the models keep their scenario streams): a change to the
	// draws of one group leaves the draws of every other group as they were
	enum { G_SHAPE, G_MIX, G_CORE, G_DRV, G_FAULT, G_LAT, G_TICK, G_HOLD, G_EV, G_SHARE };
	auto stream = [&](uint64_t g) { return Rng(c.seed * 0x9E3779B97F4A7C15ull ^ (0x7A3Dull + (g << 40))); };
	Rng r = stream(G_SHAPE);
	const Build &b = c.b;
	K = Knobs{};
	RS = Res{};
	K.ios = ios;
	c.ncores = (uint32_t)r.range(1, b.cores);
	c.ndrives = (uint32_t)r.range(1, b.ndrive());
	// SLOTS-limited flood: admitted IOs above SLOTS need queue room (flood_drives) and in flight (flood_cores), fast descriptor
	// fetch, and a drive latency longer than the fill of SLOTS slots (about 0.3 IOs per cycle: 5 to 7.5 cycles per slot below)
	const uint32_t fd = flood_drives(b), fc = flood_cores(b, CoreCfg{}.max_inflight);  // the cores' bound at the ABI ring sizes
	K.flood = b.is_must_size() && fd <= b.ndrive() && fc <= b.cores && c.ncores >= fc && r.pct(30);
	if (K.flood) {
		c.ndrives = (uint32_t)r.range(fd, b.ndrive());
	}
	r = stream(G_MIX);
	Workload &w = c.wl;
	w.ios = 0;  // rand_run sets each core's share once the cores are up
	w.w[RTL_OP_NONE] = 0;
	w.w[RTL_OP_READ] = (uint32_t)r.range(10, 60);
	w.w[RTL_OP_WRITE] = (uint32_t)r.range(5, 40);
	for (uint32_t o = RTL_OP_FLUSH; o <= RTL_OP_PASSTHRU; o++) {  // flush, write zeroes, compare, verify, DSM, pass-through
		w.w[o] = r.pct(55) ? (uint32_t)r.range(1, 6) : 0;
	}
	w.blocks.clear();  // 4 KiB << 0..9 (4 KiB to 2 MiB) in blocks of the bench drives' LBA size
	for (uint64_t i = 0, n = r.range(1, 4); i < n; i++) {
		w.blocks.push_back((uint32_t)((4096ull << (r.pct(70) ? r.range(0, 3) : r.range(0, 9))) >> TB_LBA_SHIFT));
	}
	w.offset_pct = (int)r.range(0, 30);
	w.list_pct = r.pct(50) ? (int)r.range(1, 30) : 0;
	w.fua_pct = (int)r.range(0, 10);
	w.lr_pct = (int)r.range(0, 10);
	w.list_max = (uint32_t)r.range(1, 16);
	w.dsm_max = (uint32_t)r.range(1, 8);
	r = stream(G_CORE);
	uint64_t sum = 0;
	for (uint32_t i = 0; i < b.cores; i++) {
		int cls = (int)r.range(0, 2);
		K.depth.push_back((uint32_t)(cls == 0 ? r.range(1, 8) : cls == 1 ? r.range(16, 64) : r.range(128, 256)));
		K.interval.push_back(r.pct(70) || K.flood ? 0 : (uint32_t)r.range(10, 400));
		K.retry.push_back(r.pct(60) ? 4 : (uint32_t)r.range(0, 3));
		sum += i < c.ncores ? K.depth[i] : 0;
	}
	// per-seed cost (a seed takes about ios x latency / sum of depths cycles): at least 40 in flight in all, drive latency at most
	// 40 cycles per IO in flight (cap 5,000); shortcut: bounds the --full wall time, depth-1 cores still occur beside others
	if (sum < 40) {
		K.depth[0] += (uint32_t)(40 - sum);
		sum = 40;
	}
	const uint64_t lat_cap = std::min<uint64_t>(5000, std::max<uint64_t>(200, 40 * sum));
	r = stream(G_DRV);
	c.core.db_batch = (uint32_t)r.range(1, 64);
	c.core.t_db = r.range(16, 512);
	c.core.busy_backoff = r.range(16, 256);
	r = stream(G_FAULT);
	c.ssd.err_pct = (int)r.range(0, 5);
	K.nr_pct = (int)r.range(0, 50);  // share of non-retryable errors (Data Transfer Error, Invalid Field + DNR)
	K.hold_bp = r.pct(40) ? 0 : (int)r.range(1, 100);
	K.dup_bp = r.pct(40) ? 0 : (int)r.range(1, 100);  // used only if the run is light (setup)
	K.stray_bp = r.pct(40) ? 0 : (int)r.range(1, 100);
	K.foreign_bp = r.pct(40) ? 0 : (int)r.range(1, 50);
	auto fb = [&](int v) { return K.flood ? std::min(v, 10) : v; };  // a flood needs the faces fast to outrun the drive
	r = stream(G_LAT);
	c.mem.lat_lo = K.flood ? r.range(20, 60) : r.range(20, 200);
	c.mem.lat_hi = c.mem.lat_lo + (K.flood ? r.range(0, 40) : r.range(0, 300));
	c.mem.mr_bp_pct = fb(bpd(r));
	c.mem.mw_bp_pct = fb(bpd(r));
	c.ssd.lat_lo = r.range(100, lat_cap * 2 / 5);
	c.ssd.lat_hi = c.ssd.lat_lo + r.range(0, lat_cap - c.ssd.lat_lo);
	c.ssd.rd_max = (uint32_t)r.range(1, 64);
	c.ssd.dp_bp_pct = fb(bpd(r));
	c.ssd.db_bp_pct = fb(bpd(r));
	K.flood_lat = K.flood ? r.range(5ull * b.slots, 15ull * b.slots / 2) : 0;
	// timeouts come from withheld commands: TICK_CYC (1 to 3 ticks to a timeout) at least twice the longest drive latency
	K.tick_lo = std::max<uint64_t>(100000, 2 * std::max(c.ssd.lat_hi, K.flood_lat + 10000) + 20000);
	r = stream(G_TICK);
	c.tick_cyc = r.range(K.tick_lo, K.tick_lo + 100000);
	// B-121: about 15 % of seeds (flood seeds too) run at TICK_CYC_MIN or above, from a stream of their own so the other knobs keep
	// their draws; rand_end pins sweep_overrun to 0 on them unless a change event rewrote TICK_CYC
	Rng rt(c.seed * 0xD1B54A32D192ED03ull ^ 0x71C4ull);
	if (rt.pct(15)) {
		uint64_t tmin = tick_cyc_min(b);
		c.tick_cyc = rt.range(std::max(tmin, K.tick_lo), std::max(tmin, K.tick_lo) + 100000);
	}
	r = stream(G_HOLD);
	K.hold_cyc = hold_draw(r);
	r = stream(G_EV);
	auto at = [&](double lo, double hi) { return lo + (hi - lo) * (double)r.range(0, 1000) / 1000.0; };
	auto add = [&](int k, int arg, double a) { K.ev.push_back({a, k, arg, false}); };
	if (r.pct(60)) {
		for (uint64_t i = 0, n = r.range(1, 12); i < n; i++) {
			add(EV_ABORT, (int)r.range(0, 99), at(0.02, 0.95));
		}
	}
	if (r.pct(50)) {
		for (uint64_t i = 0, n = r.range(1, 3); i < n; i++) {
			add(EV_DRIVE, (int)r.range(0, 2), at(0.05, 0.85));
		}
	}
	if (r.pct(40)) {
		for (uint64_t i = 0, n = r.range(1, 3); i < n; i++) {
			add(EV_DETACH, 0, at(0.05, 0.8));
		}
	}
	if (r.pct(30)) {
		add(EV_DROP, (int)r.range(0, 1), at(0.05, 0.8));
	}
	if (r.pct(60)) {
		add(EV_CHANGE, (int)r.range(1, 3), at(0.1, 0.9));
	}
	if (K.flood) {
		add(EV_FLOOD, 0, at(0.0, 0.05));
	}
	K.shutdown = r.pct(12);
	r = stream(G_SHARE);  // shared cb_args (abi ABORT, B-040) on about a quarter of the seeds: an ABORT of one may match several IOs
	w.share_pct = r.pct(25) ? (int)r.range(5, 50) : 0;
	w.share_n = (uint32_t)r.range(1, 4);
	c.max_cycles = 20000000ull * std::max<uint64_t>(1, ios / 20000);  // hang bound of the run (a seed takes well below 2 M cycles)
}

void rand_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc, false);  // waits for every core to leave its probe
	H h(e, t);
	R r(e, h);
	r.setup();
	const TbCfg &c = e.cfg;
	std::string dep, ivl, ret, blk, ev;
	for (size_t i = 0; i < e.cores.size(); i++) {
		dep += (i ? "," : "") + std::to_string(K.depth[i]);
		ivl += (i ? "," : "") + std::to_string(K.interval[i]);
		ret += (i ? "," : "") + std::to_string(K.retry[i]);
	}
	for (size_t i = 0; i < c.wl.blocks.size(); i++) {
		blk += (i ? "," : "") + std::to_string(c.wl.blocks[i]);
	}
	for (const Ev &v : K.ev) {
		char x[48];
		snprintf(x, sizeof x, " %s%d@%.3f", EV_NAME[v.k], v.arg, v.at);
		ev += x;
	}
	K.tick_min = c.tick_cyc >= tick_cyc_min(c.b);  // after the flags (a --tick-cyc may override the draw)
	const uint32_t *w = c.wl.w;
	printf("RAND KNOBS seed=%llu cores=%u drives=%u ios=%llu w=%u/%u/%u/%u/%u/%u/%u/%u blocks=%s off=%d list=%d/%u fua=%d lr=%d dsm_max=%u "
	       "depth=%s interval=%s retry=%s db_batch=%u t_db=%llu backoff=%llu err=%d%% nr=%d%% hold=%d dup=%d stray=%d foreign=%d "
	       "light=%d mem=%llu-%llu mr_bp=%d mw_bp=%d ssd=%llu-%llu rd_max=%u dp_bp=%d db_bp=%d tick=%llu hold_cyc=%llu flood=%llu "
	       "shutdown=%d tick_min=%d share=%d/%u events:%s\n",
	       (unsigned long long)c.seed, c.ncores, c.ndrives, (unsigned long long)K.ios, w[1], w[2], w[3], w[4], w[5], w[6], w[7], w[8],
	       blk.c_str(), c.wl.offset_pct, c.wl.list_pct, c.wl.list_max, c.wl.fua_pct, c.wl.lr_pct, c.wl.dsm_max, dep.c_str(), ivl.c_str(),
	       ret.c_str(), c.core.db_batch, (unsigned long long)c.core.t_db, (unsigned long long)c.core.busy_backoff, e.ssd.cfg.err_pct,
	       K.nr_pct, K.hold_bp, K.light ? K.dup_bp : 0, K.light ? K.stray_bp : 0, c.ndrives >= 2 ? K.foreign_bp : 0, K.light,
	       (unsigned long long)c.mem.lat_lo, (unsigned long long)c.mem.lat_hi, c.mem.mr_bp_pct, c.mem.mw_bp_pct,
	       (unsigned long long)c.ssd.lat_lo, (unsigned long long)c.ssd.lat_hi, c.ssd.rd_max, c.ssd.dp_bp_pct, c.ssd.db_bp_pct,
	       (unsigned long long)c.tick_cyc, (unsigned long long)K.hold_cyc, (unsigned long long)K.flood_lat, K.shutdown, K.tick_min, c.wl.share_pct,
	       c.wl.share_pct ? c.wl.share_n : 0, ev.c_str());
	fflush(stdout);
	r.run();
}

bool rand_end(Env &e, const std::map<uint32_t, uint64_t> &cv, bool read)
{
	uint64_t sub = 0, fin = 0;
	for (auto &k : e.cores) {
		sub += k->n.submitted;
		fin += k->n.finals;
	}
	auto cnt = [&](uint32_t k) {
		auto it = cv.find(k);
		return it == cv.end() ? 0 : it->second;
	};
	bool ok = read && !RS.hang;
	auto need = [&](bool c, const char *what) {
		if (!c) {
			printf("RAND check failed: %s\n", what);
			ok = false;
		}
	};
	for (const char *r : {"S1", "S2", "S3", "S4", "S5", "S6", "S7"}) {
		need(e.rep.checks(r) > 0, r);  // every rule looked at real traffic
	}
	need(sub == K.ios, "every IO of the seed submitted");
	need(fin == e.sb.finals + e.sb.bad, "the cores' end records equal the scoreboard's (final, ABORTED, BAD)");
	need(cnt(RTL_CNT_QUARANTINED) == 0 && cnt(RTL_CNT_BAD_DOORBELL) == 0 && cnt(RTL_CNT_BAD_CFG) == 0,
	     "quarantined, bad_doorbell and bad_cfg read 0 (legal driver, every withheld command released)");
	need(!K.tick_min || K.tick_chg || cnt(RTL_CNT_SWEEP_OVERRUN) == 0, "sweep_overrun reads 0 at TICK_CYC >= TICK_CYC_MIN (B-121)");
	need(cnt(RTL_CNT_CORES_DROPPED) == RS.drops, "cores_dropped equals the drops fired (A-08, REGISTERED := 0)");
	need(cnt(RTL_CNT_BAD_DRIVE_REQ) >= RS.fcqe + RS.fsq, "bad_drive_req counts every foreign CQ write and SQ read (B-081, B-083)");
	need(cnt(RTL_CNT_DROPPED) >= RS.inj1, "dropped counts every stray and duplicate CQE (B-094)");
	printf("RAND counters:");
	for (auto &kv : cv) {
		printf(" %u=%llu", kv.first, (unsigned long long)kv.second);
	}
	printf("\nRAND events: errors %llu holds %llu strays %llu dup+stray CQEs %llu foreign %llu+%llu drops %llu shutdown %d fired",
	       (unsigned long long)RS.errs, (unsigned long long)RS.holds, (unsigned long long)RS.strays, (unsigned long long)RS.inj1,
	       (unsigned long long)RS.fcqe, (unsigned long long)RS.fsq, (unsigned long long)RS.drops, RS.shut);
	for (int k = 0; k < EV_N; k++) {
		printf(" %s=%llu", EV_NAME[k], (unsigned long long)RS.fired[k]);
	}
	printf("\n");
	ok &= e.rep.total == 0;
	printf("RAND %s seed=%llu ios=%llu errors=%llu finals=%llu orphans=%llu cycles=%llu\n", ok ? "PASS" : "FAIL",
	       (unsigned long long)e.cfg.seed, (unsigned long long)sub, (unsigned long long)e.rep.total, (unsigned long long)fin,
	       (unsigned long long)(sub - fin), (unsigned long long)e.now);
	return ok;
}

}  // namespace iau2
