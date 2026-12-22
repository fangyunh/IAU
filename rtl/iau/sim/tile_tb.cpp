// tile_tb.cpp: the C++ testbench top of the IAU2 tile (plan Task 17 part b). Flags: every model parameter (ns values are
// converted to cycles at --clk-mhz), --mode scen --scen smoke, --mode rand --seed N --ios N (rand.cpp, Task 20; the knobs come
// from the seed, flags after it override them), --mode perf --perf cp1|cp2|cp4|pf6 (perf.cpp, Task 21),
// --mode replay --trace F --out F (replay.cpp, Task 22), --sbtest S1..S8, --seed;
// +plusargs go to the SV side (+inj=<case> of the `build.sh --inj` build, Task 19). Every run ends with Report::summary().
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <unistd.h>
#include <cstring>

#include "scen.h"
#include "tbenv.h"
#include "verilated.h"

using namespace iau2;

#ifdef TB_BUILD_SMALL
static const char *BUILD = "small";
static Build the_build() { return build_small(); }
#else
static const char *BUILD = "must";
static Build the_build() { return build_must(); }
#endif

// A $fatal / vl_fatal in the RTL or SVA exits through Verilated's exit callbacks: end in a SCEN FAIL line with the cycle and summary.
static Env *g_env = nullptr;
static const char *g_name = "smoke";
static void on_verilated_exit(void *)
{
	if (g_env) {
		printf("SCEN FAIL %s: Verilated fatal at cycle %llu\n", g_name, (unsigned long long)g_env->now);
		g_env->rep.summary();
		fflush(stdout);
	}
}

// A crash in a scenario (e.g. an index into a result of a failed wait) still ends in a SCEN FAIL line and a nonzero exit.
static unsigned long long g_seed = 0;
static void on_signal(int sig)
{
	char b[200];
	int n = snprintf(b, sizeof b, "SCEN FAIL %s seed=%llu signal=%d\n", g_name, g_seed, sig);
	if (n > 0 && write(1, b, (size_t)n) < 0) {
	}
	_exit(128 + sig);
}

static void usage()
{
	printf("usage: tile_tb --mode scen --scen smoke|<scenario> | --mode perf --perf cp1|cp2|cp4|pf6 (perf.cpp) | --mode replay --trace F --out F (replay.cpp) | --mode rand [--seed N] [--sbtest S1..S8] [--clk-mhz F] [--ios N] [--cores N] [--drives N]\n"
	       "  [--depth N] [--db-batch N] [--t-db CYC] [--mem-lat-ns LO[,HI]] [--mr-bp PCT] [--mw-bp PCT] [--ssd-lat-ns LO[,HI]]\n"
	       "  [--rd-max N] [--dp-bp PCT] [--db-bp PCT] [--err-pct PCT] [--tick-cyc CYC (default max(TICK_CYC_MIN, 50 SSD latencies))] [--max-cycles N] [--cov-file PATH]\n");
	exit(2);
}

static void range_ns(const char *s, const Clock &clk, uint64_t &lo, uint64_t &hi)
{
	double a, b;
	int n = sscanf(s, "%lf,%lf", &a, &b);
	if (n < 1) {
		usage();
	}
	if (n == 2 && a > b) {
		usage();
	}
	lo = clk.cyc(a);
	hi = clk.cyc(n == 2 ? b : a);
}

int main(int argc, char **argv)
{
	if (argc == 2 && !strcmp(argv[1], "--list")) {  // "<name> <randomized 0|1>" per registered scenario (run_regress.sh)
		for (const Scen *k : all_scens()) {
			printf("%s %d\n", k->name, k->randomized ? 1 : 0);
		}
		return 0;
	}
	for (int i = 1; i + 1 < argc; i++) {  // the perf bench (Task 21) has flags of its own
		if (!strcmp(argv[i], "--mode") && !strcmp(argv[i + 1], "perf")) {
			return perf_main(the_build(), argc, argv);
		}
		if (!strcmp(argv[i], "--mode") && !strcmp(argv[i + 1], "ports")) {  // port recording (Task 26)
			for (int j = 1; j < argc; j++) {
				if (!strcmp(argv[j], "--perf")) {
					return ports_main(the_build(), argc, argv);
				}
			}
		}
		if (!strcmp(argv[i], "--mode") && !strcmp(argv[i + 1], "replay")) {  // trace replay (Task 22)
			return replay_main(the_build(), argc, argv);
		}
	}
	TbCfg c;
	c.b = the_build();
	c.ncores = std::min<uint32_t>(2, c.b.cores);
	c.ndrives = std::min<uint32_t>(2, c.b.ndrive());
	const char *mode = "scen", *scen = "smoke", *cov = nullptr;
	int sbtest = 0;
	bool dumping = false;
	uint64_t total_ios = 0;  // default after pass 1: 1,000 (smoke), 20,000 (rand, plan Task 20)
	// pass 1: the clock, which the ns flags need; pass 2: the rest
	for (int i = 1; i + 1 < argc; i++) {
		if (!strcmp(argv[i], "--clk-mhz")) {
			c.clk.mhz = atof(argv[i + 1]);
		}
		if (!strcmp(argv[i], "--scen")) {
			scen = argv[i + 1];
		}
		if (!strcmp(argv[i], "--mode")) {  // rand draws its knobs from the seed and the IO count before the other flags
			mode = argv[i + 1];
		}
		if (!strcmp(argv[i], "--seed")) {
			c.seed = strtoull(argv[i + 1], nullptr, 0);
		}
		if (!strcmp(argv[i], "--ios")) {
			total_ios = strtoull(argv[i + 1], nullptr, 0);
		}
	}
	const bool rnd = !strcmp(mode, "rand");
	if (total_ios == 0) {
		total_ios = rnd ? 20000 : 1000;
	}
	if (rnd) {
		scen = "rand";
	}
	const Scen *S = rnd ? nullptr : find_scen(scen);
	if (!S && !rnd && strcmp(scen, "smoke")) {
		printf("SCEN FAIL %s: unknown scenario\n", scen);
		return 2;
	}
	g_name = scen;
	c.mem.lat_lo = c.mem.lat_hi = c.clk.cyc(100);
	c.ssd.lat_lo = c.ssd.lat_hi = c.clk.cyc(2000);
	if (S) {
		S->config(c);  // the scenario's environment; command-line flags below override it
	} else if (rnd) {
		rand_config(c, total_ios);
	}
	for (int i = 1; i < argc; i++) {
		const char *flag = argv[i];
		auto is = [&](const char *f) { return !strcmp(flag, f); };
		if (flag[0] == '+') {  // a plusarg for the SV side (Verilated::commandArgs): +inj=<case> of the --inj build
			continue;
		}
		if (i + 1 >= argc) {
			usage();
		}
		const char *v = argv[++i];
		if (is("--mode")) mode = !strcmp(v, "ports") ? "scen" : v;  // ports + --scen: the scenario run, recorded
		else if (is("--dump")) {
			dump_open(v, ~0ull);
			dumping = true;
		}
		else if (is("--scen")) scen = rnd ? scen : v;
		else if (is("--sbtest")) {
			sbtest = (v[0] == 'S' || v[0] == 's') ? atoi(v + 1) : atoi(v);
			if (sbtest < 1 || sbtest > 8) usage();
		}
		else if (is("--seed")) c.seed = strtoull(v, nullptr, 0);
		else if (is("--clk-mhz")) {}
		else if (is("--ios")) total_ios = strtoull(v, nullptr, 0);
		else if (is("--cores")) c.ncores = (uint32_t)atoi(v);
		else if (is("--drives")) c.ndrives = (uint32_t)atoi(v);
		else if (is("--depth")) c.wl.depth = (uint32_t)atoi(v);
		else if (is("--db-batch")) c.core.db_batch = (uint32_t)atoi(v);
		else if (is("--t-db")) c.core.t_db = strtoull(v, nullptr, 0);
		else if (is("--mem-lat-ns")) range_ns(v, c.clk, c.mem.lat_lo, c.mem.lat_hi);
		else if (is("--mr-bp")) c.mem.mr_bp_pct = atoi(v);
		else if (is("--mw-bp")) c.mem.mw_bp_pct = atoi(v);
		else if (is("--ssd-lat-ns")) range_ns(v, c.clk, c.ssd.lat_lo, c.ssd.lat_hi);
		else if (is("--rd-max")) c.ssd.rd_max = (uint32_t)atoi(v);
		else if (is("--dp-bp")) c.ssd.dp_bp_pct = atoi(v);
		else if (is("--db-bp")) c.ssd.db_bp_pct = atoi(v);
		else if (is("--err-pct")) c.ssd.err_pct = atoi(v);
		else if (is("--tick-cyc")) c.tick_cyc = strtoull(v, nullptr, 0);
		else if (is("--max-cycles")) c.max_cycles = strtoull(v, nullptr, 0);
		else if (is("--cov-file")) cov = v;
		else usage();
	}
	if ((strcmp(mode, "scen") && !rnd) || total_ios == 0) {
		usage();
	}
	// a directed scenario may start with no drive attached (a21_att attaches its drive itself); the workload modes need one
	if (c.ncores > c.b.cores || c.ndrives > c.b.ndrive() || c.ncores == 0 || (c.ndrives == 0 && !S)) {
		printf("SCEN FAIL %s: %u cores and %u drives do not fit the %s build\n", scen, c.ncores, c.ndrives, BUILD);
		return 1;
	}
	// a --tick-cyc below TICK_CYC_MIN is allowed but warned
	uint64_t tmin = tick_cyc_min(c.b);
	if (c.tick_cyc == 0) {
		// the small build's TICK_CYC_MIN (20) is shorter than one IO, so its timeout window (1-3 ticks) would expire on
		// every IO: the default is at least 50 SSD latencies (the must build's minimum is already above that)
		c.tick_cyc = std::max(tmin, 50 * c.ssd.lat_hi);
	} else if (c.tick_cyc < tmin) {
		printf("WARN --tick-cyc %llu is below TICK_CYC_MIN %llu of the %s build\n", (unsigned long long)c.tick_cyc,
		       (unsigned long long)tmin, BUILD);
	}
	// smoke: mixed 4 KiB reads and writes (8 blocks of 512 B) over the drives, no injection
	if (!S && !rnd) {
		c.wl.ios = (total_ios + c.ncores - 1) / c.ncores;
	}
	c.wl.drives.clear();
	for (uint32_t d = 0; d < c.ndrives; d++) {
		c.wl.drives.push_back(d);
	}
	g_seed = c.seed;
	signal(SIGSEGV, on_signal);
	signal(SIGABRT, on_signal);
	Verilated::commandArgs(argc, argv);
	Verilated::randReset(0);
	// an SVA $error or $stop must not abort: count it (Env::step reports it as rule SVA) and let the run end in SCEN FAIL
	Verilated::fatalOnError(false);

	Env env(c);
	g_env = &env;
	Verilated::addExitCb(on_verilated_exit, nullptr);
	env.sb.sbtest = sbtest;
	env.reset();
	env.bring_up();
	ScenCtx sc;
	bool ok = true;
	if (S) {
		S->run(env, sc);
	} else if (rnd) {
		rand_run(env, sc);
	} else {
		ok = env.run_until([&] { return env.cores_done(); }, c.max_cycles);
	}
	if (!ok) {
		uint64_t done_ios = 0;
		for (auto &k : env.cores) {
			done_ios += k->n.finals;
		}
		env.rep.fail("S8", "cores not done after %llu cycles (%llu IOs of %llu done)", (unsigned long long)c.max_cycles,
			     (unsigned long long)done_ios, (unsigned long long)(c.wl.ios * c.ncores));
	}
	// S8: drain to idle within SSD latency + 3 ticks + DRAIN_SLACK, read the counters through the register face (s8_end, tbenv.h)
	S8End s8 = s8_end(env, sbtest != 8);
	std::map<uint32_t, uint64_t> &cv = s8.cv;
	uint64_t fin = 0, busy = 0, ios = 0;
	for (auto &k : env.cores) {
		fin += k->n.finals;
		busy += k->n.busy;
		ios += k->wl.ios;
	}
	bool cnt_ok = s8.got;
	for (uint32_t k : S8_CNTS) {
		cnt_ok &= sc.exact.count(k) ? cv[k] == sc.exact[k] : cv[k] == 0;
	}
	for (auto &kv : sc.exact) {  // a scenario may pin BUSY and BAD too
		cnt_ok &= cv[kv.first] == kv.second;
	}
	if (S && S->post) {
		S->post(env, sc, cv);
	}
	printf("run: build=%s seed=%llu cycles=%llu finals=%llu busy=%llu cmds=%llu cqes=%llu sb_finals=%llu sb_cmds=%llu\n", BUILD,
	       (unsigned long long)c.seed, (unsigned long long)env.now, (unsigned long long)fin, (unsigned long long)busy,
	       (unsigned long long)env.ssd.n_cmds, (unsigned long long)env.ssd.n_cqes, (unsigned long long)env.sb.finals,
	       (unsigned long long)env.sb.cmds);
	env.rep.summary();
	if (cov) {
		env.finish_cov(cov);
	}
	if (dumping) {  // the recording ends here (nothing below steps the tile)
		uint64_t n = dump_cycles();
		bool closed = dump_close();
		printf("PORTS cycles=%llu%s\n", (unsigned long long)n, closed ? "" : " FAIL write error");
		if (!closed) {
			return 1;
		}
	}
	if (rnd) {
		return rand_end(env, cv, s8.got) ? 0 : 1;
	}
	if (sbtest) {
		char rule[12];  // "S" and an int (the format-truncation warning)
		snprintf(rule, sizeof(rule), "S%d", sbtest);
		bool only = env.rep.count(rule) >= 1 && env.rep.count(rule) == env.rep.total;
		printf("SBTEST %s %s: reported", only ? "PASS" : "FAIL", rule);
		for (auto &kv : env.rep.n) {
			printf(" %s", kv.first.c_str());
		}
		printf("\n");
		return only ? 0 : 1;
	}
	if (!cnt_ok) {
		printf("SCEN counters: unexpected or unread (");
		for (auto &kv : cv) {
			printf(" %u=%llu", kv.first, (unsigned long long)kv.second);
		}
		printf(" ), pinned:");
		for (auto &kv : sc.exact) {
			printf(" %u=%llu", kv.first, (unsigned long long)kv.second);
		}
		printf("\n");
	}
	bool seen = true;  // every rule S1-S7 looked at real traffic; the counts are events (records, commands, line writes), not IOs
	for (const char *r : {"S1", "S2", "S3", "S4", "S5", "S6", "S7"}) {
		if (env.rep.checks(r) == 0) {
			printf("SCEN rule %s checked 0 events\n", r);
			seen = false;
		}
	}
	// exact minimums: every IO yields one final record (S1) and at least one command (S3)
	for (const char *r : {"S1", "S3"}) {
		if (!S && env.rep.checks(r) < ios) {
			printf("SCEN rule %s checked %llu events, below the %llu IOs\n", r, (unsigned long long)env.rep.checks(r),
			       (unsigned long long)ios);
			seen = false;
		}
	}
	for (auto &kv : sc.mins) {  // the scenario's own minimum event counts for the rules it exercises
		if (env.rep.checks(kv.first.c_str()) < kv.second) {
			printf("SCEN rule %s checked %llu events, below the scenario's minimum %llu\n", kv.first.c_str(),
			       (unsigned long long)env.rep.checks(kv.first.c_str()), (unsigned long long)kv.second);
			seen = false;
		}
	}
	// A scenario must have asserted a nonzero S1 minimum (Tk::min_events), and the scoreboard must have seen at least that many final
	// records: put-driven scenarios have no workload (ios = 0), so fin == ios alone would pass them without a single IO.
	if (S) {
		uint64_t m1 = sc.mins.count("S1") ? sc.mins["S1"] : 0;
		if (m1 == 0 || env.sb.finals < m1) {
			printf("SCEN scoreboard saw %llu final records, scenario minimum %llu\n", (unsigned long long)env.sb.finals, (unsigned long long)m1);
			seen = false;
		}
	} else if (ios == 0) {
		printf("SCEN smoke issued no IO\n");
		seen = false;
	}
	bool pass = env.rep.total == 0 && cnt_ok && seen && fin == ios;
	printf("SCEN %s %s seed=%llu cycles=%llu sb_errors=%llu\n", pass ? "PASS" : "FAIL", scen, (unsigned long long)c.seed,
	       (unsigned long long)env.now, (unsigned long long)env.rep.total);
	return pass ? 0 : 1;
}
