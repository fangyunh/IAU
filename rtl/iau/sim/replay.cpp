// replay.cpp: tile_tb --mode replay --trace F --out F [--quiet N] [--mem-lat CYC] [--max-cycles N] [--sb-tolerate S2,S3] (plan
// Task 22). One trace of format v1 (rtl/iau/replay/cmp_replay.py) driven into the must tile through the models of every other
// mode: the cores only write descriptors and doorbells (Core react = false, no workload, no doorbell timer; a doorbell outside a
// DB event is an ERR), the SSD only reads and completes when the trace says so (Ssd autorun = false). The clock is 1 GHz, so a
// trace ns is one cycle (TICK_CYC = tick_ns, HOLD_CYC stays 0).
// After every event but DESC, MEM and CTL (memory writes only) the tile is clocked until it is quiet: Env::quiet(face) (the SSD
// may hold commands), the control engine idle and no sweep pass running or due, for --quiet cycles in a row. TIME advances the
// trace clock (at most --max-cycles per event); the tile is clocked up to it. With a tick, the tile's tick count must equal the
// trace's after every event, 1,000 cycles before the next boundary at the latest (drift: the events used more cycles than the
// generator kept from a boundary). After the last event the S8 drain (s8_end) runs, its counters are the CNT lines, and a record,
// FETCHED or doorbell value it shows is printed under event lines + 1 (no trace event: a mismatch). Every number is checked
// against cmp_replay.py's WIDTH. Outputs as cmp_replay.py lists them; the scoreboard and every bound assertion stay on, and a
// failure of either is an ERR line, except the classes --sb-tolerate names (S2, S3 only; run_replay.sh names the traces), each of
// which must fire (then every scoreboard line is printed, S3 naming the command by queue and k). A malformed event, no quiet, a
// TIME above the cap and drift write ERR and END and exit 1.
//   ATTACH: drive registers, ATTACH, the drive's queues created (STATE 1): gate RUN, the RTL form of the C model's gate NONE
//           (D-RC-3); a DRIVE_RETRY_ALL / GIVEUP_ALL after a DRIVE_DOWN of its drive first deletes and creates the drive's
//           queues (H::qdel, SSD reset, H::qcre; D-039, D-043), the drive reset the C model's precondition names.
//   DESC of a PASSTHRU whose 64 bytes no MEM event gave: its lines answer mrr_err (the C replay's host_ptr gives NULL).
//   CPL / LIST of a command the SSD does not hold, and an empty or oversized LIST: NOOP (the C replay's rule).
#include <cstring>
#include <set>

#include "scen_tk.h"
#include "verilated.h"

namespace iau2 {
namespace {

constexpr uint64_t SQRD_MAX = (1u << (RTL_DQ_LEN_W - 1)) / (RTL_NVC_BITS / 8);  // dq_len carries at most 4,096 bytes: 64 commands (design.md 1.1)
constexpr uint64_t LIST_MAX = 1u << (RTL_WIN_PAGE_LOG2 - RTL_WIN_LENT_LOG2);   // entries of one slot's page list (D-037)
constexpr uint64_t DRIFT_MARGIN = 1000;                                         // cycles kept before a tick boundary
constexpr unsigned LINE = RTL_LINE_W / 8;
const char *const CNT_NAME[RTL_CNT_N] = {"dropped", "busy", "bad", "timeouts", "late", "quarantined", "stale", "cores_dropped",
					 "bad_doorbell", "sweep_overrun", "bad_drive_req", "bad_cfg"};
static_assert(RTL_CNT_DROPPED == 0 && RTL_CNT_STALE == 6 && RTL_CNT_BAD_CFG == 11 && RTL_CNT_N == 12, "CNT_NAME order");

// field widths in bits per event: cmp_replay.py WIDTH (0 = MEM's 64-byte payload; CTL's fourth field may be '-')
const std::map<std::string, std::vector<unsigned>> WIDTH = {
	{"CFG", {32, 32, 32, 32, 32, 32, 32}}, {"ATTACH", {RTL_DESC_DRIVE_W, 32, 5, 17, 2}}, {"REG", {8}}, {"MEM", {64, 0}},
	{"DESC", {8, 64, 64, 64, 64}}, {"DB", {8}}, {"CTL", {8, 8, 64, 64, 64, 64}}, {"SQRD", {8, 16}}, {"LIST", {8, 64, 16, 16}},
	{"CPL", {8, 64, 16, 32}}, {"TIME", {32}}};

bool num(const std::string &s, unsigned w, uint64_t &v)  // 1-16 hex digits whose value fits w bits
{
	if (s.empty() || s.size() > 16 || s.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos) {
		return false;
	}
	v = strtoull(s.c_str(), nullptr, 16);
	return w >= 64 || v >> w == 0;
}

struct Rp {
	Env &e;
	FILE *out;
	uint64_t ev = 0, nev = 0, nerr = 0, base = 0, t = 0, quiet_n = 64, max_cyc = 5000000;
	std::vector<uint64_t> kq;                    // commands read per queue (k)
	std::vector<uint32_t> fet_out;               // FETCHED count last printed per core
	std::vector<uint64_t> db_ok;                 // the core's doorbell count after its last DB event
	std::map<std::pair<uint32_t, int>, uint32_t> dbv;  // this event's last doorbell value per (queue, 0 sq / 1 cq)
	std::map<uint64_t, std::pair<uint32_t, int>> dbq;  // doorbell address -> (queue, kind)
	std::unordered_map<uint64_t, uint32_t> notice;    // cb_arg -> slot of its last ERROR / TIMEOUT notice
	std::set<uint64_t> memd;                         // MEM addresses (a pass-through command readable there)
	std::vector<bool> down, det;                      // DRIVE_DOWN seen per drive; DETACH put per core (applied at its DB)
	std::map<std::string, uint64_t> sb_seen, tol;     // scoreboard failures per class seen; tolerated classes and their count

	Rp(Env &e_, FILE *o)
		: e(e_), out(o), kq(e_.cfg.b.nq), fet_out(e_.cfg.b.cores), db_ok(e_.cfg.b.cores), down(e_.cfg.b.ndrive()),
		  det(e_.cfg.b.cores)
	{
		const Build &b = e.cfg.b;
		for (uint32_t q = 0; q < b.nq; q++) {
			dbq[ssd_sq_db(b, q)] = {q, 0};
			dbq[ssd_cq_db(b, q)] = {q, 1};
		}
		for (uint32_t c = 0; c < e.cores.size(); c++) {
			e.cores[c]->on_rec = [this, c](const Rec &r, const Rec *x) { rec(c, r, x); };
		}
		e.ssd.on_cmd = [this](int q, uint32_t, const uint8_t *cm) {
			fprintf(out, "CMD %d %llu ", q, (unsigned long long)kq[q]++);
			hex(cm, 64);
			fputc('\n', out);
		};
		e.ssd.on_list = [this](int q, uint64_t k, uint32_t i, uint64_t x) {
			fprintf(out, "LST %d %llu %llu %u %llx\n", q, (unsigned long long)k, (unsigned long long)ev, i, (unsigned long long)x);
		};
		e.on_step = [this] {
			if (e.p.db_valid && e.p.db_ready) {
				auto it = dbq.find(e.p.db_addr);
				if (it == dbq.end()) {
					err("doorbell at 0x%llx is no queue's", (unsigned long long)e.p.db_addr);
				} else {
					dbv[it->second] = e.p.db_data;
				}
			}
		};
	}
	~Rp()
	{
		for (auto &c : e.cores) {
			c->on_rec = nullptr;
		}
		e.ssd.on_cmd = nullptr;
		e.ssd.on_list = nullptr;
		e.on_step = nullptr;
	}
	void hex(const uint8_t *b, size_t n)
	{
		for (size_t i = 0; i < n; i++) {
			fprintf(out, "%02x", b[i]);
		}
	}
	void verr(const char *fmt, va_list ap)
	{
		fprintf(out, "ERR %llu ", (unsigned long long)ev);
		vfprintf(out, fmt, ap);
		fputc('\n', out);
		nerr++;
	}
	void err(const char *fmt, ...) __attribute__((format(printf, 2, 3)))
	{
		va_list ap;
		va_start(ap, fmt);
		verr(fmt, ap);
		va_end(ap);
	}
	[[noreturn]] void stop(const char *fmt, ...) __attribute__((format(printf, 2, 3)))  // ERR, END, exit 1
	{
		va_list ap;
		va_start(ap, fmt);
		verr(fmt, ap);
		va_end(ap);
		fprintf(out, "END events=%llu\n", (unsigned long long)nev);
		fclose(out);
		printf("REPLAY_RTL stopped at event %llu cycles=%llu errors=%llu\n", (unsigned long long)ev, (unsigned long long)e.now,
		       (unsigned long long)nerr);
		e.rep.summary();
		exit(1);
	}
	void rec(uint32_t c, const Rec &r, const Rec *x)
	{
		Rec m = r;
		pb(m.data(), FLD(REC_FLAGS), gb(m.data(), FLD(REC_FLAGS)) & ~(uint64_t)RTL_RF_LAP);
		fprintf(out, "REC %u %llu ", c, (unsigned long long)ev);
		hex(m.data(), m.size());
		if (x) {
			hex(x->data(), x->size());
			uint32_t kind = (uint32_t)gb(x->data(), FLD(EXC_KIND));
			if (kind == RTL_X_ERROR || kind == RTL_X_TIMEOUT) {
				notice[gb(r.data(), FLD(REC_CB_ARG))] = (uint32_t)gb(x->data(), FLD(EXC_SLOT));
			}
		}
		fputc('\n', out);
	}
	void sb_check()  // new scoreboard / SVA failures: an ERR per class, or counted for a tolerated class
	{
		for (const auto &kv : e.rep.n) {
			uint64_t d = kv.second - sb_seen[kv.first];
			if (d == 0) {
				continue;
			}
			sb_seen[kv.first] = kv.second;
			auto it = tol.find(kv.first);
			if (it != tol.end()) {
				it->second += d;
			} else {
				err("scoreboard or SVA %s: %llu new failures (SB lines in the log)", kv.first.c_str(), (unsigned long long)d);
			}
		}
	}
	void step()
	{
		uint64_t t0 = e.rep.total;
		e.step();
		if (e.rep.total != t0) {
			sb_check();
		}
		for (uint32_t c = 0; c < e.cores.size(); c++) {
			if (e.cores[c]->n.doorbells != db_ok[c]) {  // Core::tick rings by itself only when its ring is full
				err("core %u rang its doorbell outside a DB event (descriptor ring full)", c);
				db_ok[c] = e.cores[c]->n.doorbells;
			}
		}
	}
	bool quiet() const
	{
		Probe pr = e.probe();
		return e.quiet(true) && pr.ct_xs == RTL_XS_IDLE && !pr.sw_run && !pr.sw_pend;
	}
	void quiesce()
	{
		uint64_t q = 0, t0 = e.now;
		while (q < quiet_n) {
			if (e.now - t0 > max_cyc || Verilated::gotFinish()) {
				stop("no quiet after %llu cycles", (unsigned long long)(e.now - t0));
			}
			step();
			q = quiet() ? q + 1 : 0;
		}
	}
	void drift()  // the tile's tick count equals the trace's, DRIFT_MARGIN cycles before the next boundary at the latest
	{
		uint64_t tk = e.cfg.tick_cyc;
		if (tk && (e.now - base + DRIFT_MARGIN) / tk != t / tk) {
			stop("drift: cycle %llu after the base is in tick %llu, the trace time %llu in tick %llu", (unsigned long long)(e.now - base),
			     (unsigned long long)((e.now - base + DRIFT_MARGIN) / tk), (unsigned long long)t, (unsigned long long)(t / tk));
		}
	}
	void put(uint32_t c, uint64_t w0, uint64_t lba, uint64_t buf, uint64_t cb)
	{
		Desc d{};
		memcpy(d.data() + RTL_DESC_OFF_W0, &w0, 8);
		pb(d.data(), FLD(DESC_LBA), lba);
		pb(d.data(), FLD(DESC_BUF), buf);
		pb(d.data(), FLD(DESC_CB_ARG), cb);
		if ((uint32_t)gb(d.data(), FLD(DESC_OP)) == RTL_OP_PASSTHRU && !memd.count(buf)) {
			e.mem.err_lines.insert(buf >> 6);  // unmapped: the read answers mrr_err (shortcut: a later MEM there does not clear it)
			e.mem.err_lines.insert((buf + 63) >> 6);
		}
		if (!e.cores[c]->put(d, e.now)) {
			stop("core %u: no descriptor ring room", c);
		}
	}
	void recreate(uint32_t d)  // D-043: STATE := 0 before the SSD resets the queues, created again, STATE := 1 (D-039)
	{
		H::qdel(e, d);
		quiesce();
		H::ssd_del(e, d);
		H::qcre(e, d);
		quiesce();
	}
	void attach(uint32_t d, const DriveCfg &w)
	{
		e.config_drive(d, true, true, &w);
		bool got = false;
		e.bus.read(RTL_REG_DRV_BASE + d * RTL_REG_DRV_STRIDE + RTL_REG_DRV_ATTACH, [&, d](uint64_t v) {
			got = true;
			uint64_t want = H::att_want(RTL_GATE_RUN, RTL_UP_ON);
			if (v != want) {
				err("drive %u ATTACH register 0x%llx, want 0x%llx", d, (unsigned long long)v, (unsigned long long)want);
			}
		});
		quiesce();
		if (!got) {
			err("drive %u ATTACH register not read", d);
		}
	}
	void print_event()  // FETCHED counts that changed, the event's last doorbell values
	{
		for (uint32_t i = 0; i < e.cores.size(); i++) {
			if (e.cores[i]->fetched != fet_out[i]) {
				fet_out[i] = e.cores[i]->fetched;
				fprintf(out, "FET %u %llu %u\n", i, (unsigned long long)ev, fet_out[i]);
			}
		}
		for (auto &kv : dbv) {
			fprintf(out, "DBV %u %s %llu %u\n", kv.first.first, kv.first.second ? "cq" : "sq", (unsigned long long)ev, kv.second);
		}
		dbv.clear();
	}
};

void usage()
{
	fprintf(stderr, "usage: tile_tb --mode replay --trace FILE --out FILE [--quiet CYC] [--mem-lat CYC] [--max-cycles N] [--sb-tolerate S2,S3]\n");
	exit(2);
}

}  // namespace

int replay_main(const Build &b, int argc, char **argv)
{
	const char *tf = nullptr, *of = nullptr;
	uint64_t quiet_n = 64, mem_lat = 20, max_cyc = 5000000;
	std::vector<std::string> tol;
	for (int i = 1; i < argc; i += 2) {
		if (i + 1 >= argc) {
			usage();
		}
		const char *f = argv[i], *v = argv[i + 1];
		if (!strcmp(f, "--mode")) continue;
		else if (!strcmp(f, "--trace")) tf = v;
		else if (!strcmp(f, "--out")) of = v;
		else if (!strcmp(f, "--quiet")) quiet_n = strtoull(v, nullptr, 0);
		else if (!strcmp(f, "--mem-lat")) mem_lat = strtoull(v, nullptr, 0);
		else if (!strcmp(f, "--max-cycles")) max_cyc = strtoull(v, nullptr, 0);
		else if (!strcmp(f, "--sb-tolerate")) {
			for (const char *p = v; *p; p += *p == ',') {
				std::string c(p, strcspn(p, ","));
				if (c != "S2" && c != "S3") {
					usage();  // only the bench scoreboard classes the probe traces trip
				}
				tol.push_back(c);
				p += c.size();
			}
		} else usage();
	}
	if (!tf || !of || quiet_n == 0 || mem_lat == 0) {
		usage();
	}
	FILE *in = fopen(tf, "r"), *out = fopen(of, "w");
	if (!in || !out) {
		fprintf(stderr, "replay: cannot open %s or %s\n", tf, of);
		return 2;
	}
	std::vector<std::vector<std::string>> lines;
	char buf[512];
	bool long_line = false;
	while (fgets(buf, sizeof buf, in)) {
		long_line |= !strchr(buf, '\n') && !feof(in);
		if (char *h = strchr(buf, '#')) {
			*h = 0;
		}
		std::vector<std::string> t;
		for (char *p = strtok(buf, " \t\r\n"); p; p = strtok(nullptr, " \t\r\n")) {
			t.push_back(p);
		}
		lines.push_back(t);
	}
	fclose(in);
	// CFG: the must build exactly (the C replay builds the model from the same line)
	size_t first = 0;
	while (first < lines.size() && lines[first].empty()) {
		first++;
	}
	bool ok = !long_line && first < lines.size() && lines[first].size() == 8 && lines[first][0] == "CFG";
	uint64_t cf[7] = {};
	for (int i = 0; ok && i < 7; i++) {
		ok = num(lines[first][i + 1], 32, cf[i]);
	}
	if (!ok || cf[0] != b.slots || cf[1] != b.cores || cf[2] != b.guar || cf[3] != b.ndrive() || cf[4] != b.qpd || cf[5] != b.pos) {
		fprintf(out, "ERR %zu CFG is not the build's (slots cores guar drives qpd pos), or a line is too long\nEND events=%d\n",
			first + 1, first < lines.size() ? 1 : 0);
		fclose(out);
		return 1;
	}
	TbCfg c;
	c.b = b;
	c.clk.mhz = 1000;
	c.ncores = b.cores;
	c.ndrives = 0;
	c.cores_started = 0;
	c.mem.lat_lo = c.mem.lat_hi = mem_lat;
	c.ssd.autorun = false;
	c.core.react = false;
	c.core.db_batch = ~0u;
	c.core.t_db = ~0ull >> 1;
	c.wl.ios = 0;
	c.tick_cyc = cf[6];
	c.max_cycles = max_cyc;
	Verilated::commandArgs(argc, argv);
	Verilated::randReset(0);
	Verilated::fatalOnError(false);
	Env e(c);
	e.reset();
	Rp r(e, out);
	for (const std::string &x : tol) {
		r.tol[x] = 0;
	}
	if (!tol.empty()) {
		e.rep.print_max = 1 << 30;  // every tolerated failure printed: run_replay.sh checks which commands (queue, k) they name
	}
	r.quiet_n = quiet_n;
	r.max_cyc = max_cyc;
	r.base = e.now;  // TICK_CYC is the first register write of bring_up: the tick counts from about here
	e.bring_up();
	r.nev = 1;
	for (size_t li = first + 1; li < lines.size(); li++) {
		const std::vector<std::string> &t = lines[li];
		if (t.empty()) {
			continue;
		}
		r.ev = li + 1;
		r.nev++;
		const std::string &k = t[0];
		auto wi = WIDTH.find(k);
		if (wi == WIDTH.end() || t.size() != wi->second.size() + 1 || k == "CFG") {
			r.stop("unknown event, wrong field count or a second CFG: %s (%zu fields)", k.c_str(), t.size() - 1);
		}
		uint64_t f[7] = {};
		for (size_t i = 0; i < wi->second.size(); i++) {
			const std::string &x = t[i + 1];
			if (wi->second[i] == 0) {
				uint64_t v;
				bool good = x.size() == 2 * LINE;
				for (size_t j = 0; good && j < LINE; j++) {
					good = num(x.substr(2 * j, 2), 8, v);
				}
				if (!good) {
					r.stop("MEM needs 64 bytes of hex");
				}
			} else if (!(k == "CTL" && i == 3 && x == "-") && !num(x, wi->second[i], f[i])) {
				r.stop("%s field %zu '%s' is not a %u-bit hex number", k.c_str(), i + 1, x.c_str(), wi->second[i]);
			}
		}
		auto in_cores = [&](uint64_t x) { return x < e.cores.size(); };
		if (k == "ATTACH" && f[0] < b.ndrive() && f[4] >= 1 && f[4] <= b.qpd) {
			DriveCfg w;
			w.nsid = (uint32_t)f[1];
			w.lba_shift = (uint32_t)f[2];
			w.max_blocks = (uint32_t)f[3];
			w.queues = (uint32_t)f[4];
			r.attach((uint32_t)f[0], w);
		} else if (k == "REG" && in_cores(f[0])) {
			e.cores[f[0]]->start(e.now);
			r.det[f[0]] = false;
		} else if (k == "MEM") {
			uint8_t m[LINE];
			for (unsigned i = 0; i < LINE; i++) {
				m[i] = (uint8_t)strtoul(t[2].substr(2 * i, 2).c_str(), nullptr, 16);
			}
			e.mem.wr(f[0], m, LINE);
			r.memd.insert(f[0]);
			continue;
		} else if (k == "DESC" && in_cores(f[0])) {
			r.put((uint32_t)f[0], f[1], f[2], f[3], f[4]);
			continue;
		} else if (k == "CTL" && in_cores(f[0])) {
			uint32_t op = (uint32_t)f[1], d = (uint32_t)(f[2] >> RTL_DESC_DRIVE_LSB & ((1u << RTL_DESC_DRIVE_W) - 1));
			uint64_t slot = 0;
			if (t[4] != "-") {
				auto it = r.notice.find(f[3]);
				slot = it == r.notice.end() ? 0xFFFFFFFFull : it->second;  // no notice of that IO: a slot no build has
			}
			if (op == RTL_OP_DRIVE_DOWN && d < b.ndrive()) {
				r.down[d] = true;
			} else if ((op == RTL_OP_DRIVE_RETRY_ALL || op == RTL_OP_DRIVE_GIVEUP_ALL) && d < b.ndrive() && r.down[d]) {
				r.down[d] = false;
				r.recreate(d);
			} else if (op == RTL_OP_DETACH) {
				r.det[f[0]] = true;
			}
			r.put((uint32_t)f[0], f[2], slot, f[4], f[5]);
			continue;
		} else if (k == "DB" && in_cores(f[0])) {
			Core &co = *e.cores[f[0]];
			co.ring(e.now);
			r.db_ok[f[0]] = co.n.doorbells;
			if (r.det[f[0]]) {  // as Core::send_ctl after a DETACH: the rings stay until REGISTERED reads 0
				co.st = Core::DETACHING;
				r.det[f[0]] = false;
			}
		} else if (k == "SQRD" && f[0] < b.nq && f[1] <= SQRD_MAX) {
			e.ssd.read_sq((int)f[0], (uint32_t)f[1]);
		} else if (k == "LIST" && f[0] < b.nq) {
			if (!e.ssd.cmd((int)f[0], f[1]) || f[3] == 0 || f[2] > LIST_MAX || f[3] > LIST_MAX - f[2]) {
				fprintf(out, "NOOP %llu LIST %llu %llu %llu %llu\n", (unsigned long long)r.ev, (unsigned long long)f[0],
					(unsigned long long)f[1], (unsigned long long)f[2], (unsigned long long)f[3]);
			} else {
				e.ssd.read_list((int)f[0], f[1], (uint32_t)f[2], (uint32_t)f[3]);
			}
		} else if (k == "CPL" && f[0] < b.nq) {
			if (!e.ssd.cmd((int)f[0], f[1])) {
				fprintf(out, "NOOP %llu CPL %llu %llu\n", (unsigned long long)r.ev, (unsigned long long)f[0], (unsigned long long)f[1]);
			} else {
				e.ssd.complete((int)f[0], f[1], (uint16_t)f[2], (uint32_t)f[3]);
			}
		} else if (k == "TIME") {
			if (f[0] > max_cyc) {
				r.stop("TIME %llu ns above the cap of %llu cycles (--max-cycles)", (unsigned long long)f[0], (unsigned long long)max_cyc);
			}
			r.t += f[0];
			while (e.now < r.base + r.t && !Verilated::gotFinish()) {
				r.step();
			}
		} else {
			r.stop("%s names no core, drive or queue of the build, or an SQ read above %llu", k.c_str(), (unsigned long long)SQRD_MAX);
		}
		r.quiesce();
		r.drift();
		r.print_event();
	}
	// the S8 drain: a record, FETCHED or doorbell value it shows has no trace event (a mismatch); its counters are the CNT lines
	r.ev = lines.size() + 1;
	S8End s8 = s8_end(e, true, false);
	r.sb_check();
	r.print_event();
	if (!s8.got) {
		r.err("counters not read");
	}
	for (uint32_t i = 0; i < RTL_CNT_N; i++) {
		auto it = s8.cv.find(i);
		if (it != s8.cv.end()) {
			fprintf(out, "CNT %s %llu\n", CNT_NAME[i], (unsigned long long)it->second);
		}
	}
	std::string tl;
	for (const auto &kv : r.tol) {
		tl += " " + kv.first + "=" + std::to_string(kv.second);
		if (kv.second == 0) {
			r.err("--sb-tolerate %s: no %s failure (the probe no longer probes)", kv.first.c_str(), kv.first.c_str());
		}
	}
	fprintf(out, "END events=%llu\n", (unsigned long long)r.nev);
	fclose(out);
	printf("REPLAY_RTL %s events=%llu cycles=%llu errors=%llu sb_errors=%llu cmds=%llu cqes=%llu tolerated:%s\n", tf,
	       (unsigned long long)r.nev, (unsigned long long)e.now, (unsigned long long)r.nerr, (unsigned long long)e.rep.total,
	       (unsigned long long)e.ssd.n_cmds, (unsigned long long)e.ssd.n_cqes, tl.empty() ? " none" : tl.c_str());
	e.rep.summary();
	return r.nerr ? 1 : 0;
}

}  // namespace iau2
