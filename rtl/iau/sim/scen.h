// scen.h: directed scenarios of the tile testbench (plan Task 18). tile_tb --mode scen --scen <name> looks the name up here:
// config() sets the environment before the command-line flags are applied, run() drives the stimulus and asserts its own
// expected outcomes (statuses, command words, counts), post() runs after the drain with the tile's counters read.
#pragma once
#include "tbenv.h"

namespace iau2 {

struct ScenCtx {
	std::map<std::string, uint64_t> mins;  // per rule: minimum scoreboard events (Report::checked) the scenario must have produced
	std::map<uint32_t, uint64_t> exact;    // counters that must read exactly this; the rest of tile_tb's zero list must read 0
};

struct Scen {
	const char *name;
	bool randomized;  // seeds change the stimulus or timing, run_regress runs seeds 1-3; a deterministic scenario is run once
	void (*config)(TbCfg &);
	void (*run)(Env &, ScenCtx &);
	void (*post)(Env &, ScenCtx &, const std::map<uint32_t, uint64_t> &cnt);  // may be null
};

const Scen *find_scen(const char *name);
std::vector<const Scen *> all_scens();

// --mode rand (rand.cpp, plan Task 20): knobs from c.seed (before the flags), the run, the verdict (prints RAND PASS|FAIL)
void rand_config(TbCfg &c, uint64_t ios);
void rand_run(Env &e, ScenCtx &sc);
bool rand_end(Env &e, const std::map<uint32_t, uint64_t> &cnt, bool counters_read);

// --mode perf (perf.cpp, plan Task 21): the performance bench; parses its own flags, runs its points, prints PERF lines
int perf_main(const Build &b, int argc, char **argv);
int ports_main(const Build &b, int argc, char **argv);

// --mode replay (replay.cpp, plan Task 22): one trace of format v1 (rtl/iau/replay/cmp_replay.py) driven into the tile, its
// REC / FET / CMD / DBV lines written to --out
int replay_main(const Build &b, int argc, char **argv);

// Each scenario file registers its table: static const ScenReg reg(TABLE);
void register_scens(const Scen *t, size_t n);
struct ScenReg {
	template <size_t N> explicit ScenReg(const Scen (&t)[N]) { register_scens(t, N); }
};

}  // namespace iau2
