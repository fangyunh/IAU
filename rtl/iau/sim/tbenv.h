// tbenv.h: the Verilated tile with every model around it (plan Task 17 part b). Env owns the clock, the reset, the register
// bring-up of drives and queues and the per-cycle loop of the cycle contract in env.h: inputs from Ports to the tile, eval
// with clk 0, sample the tile's outputs into Ports (the values of cycle `now`), the clock edge, then every model's tick.
#pragma once
#include <map>
#include <memory>

#include "core.h"
#include "coremem.h"
#include "sb.h"
#include "ssd.h"

class Viau2_tile;

namespace iau2 {

void dump_open(const char *path, uint64_t max);  // port recording (env.cpp, Task 26)
bool dump_full();
uint64_t dump_cycles();
bool dump_close();  // footer "# end <cycles>"; false on a write error or when no dump is open

struct TbCfg {
	Build b;
	Clock clk;
	uint64_t seed = 1;
	uint32_t ncores = 2, ndrives = 2;
	CoreMemCfg mem;
	SsdCfg ssd;
	CoreCfg core;
	Workload wl;
	// the tile's TICK_CYC register, programmed in bring_up (also the S8 drain bound). 0 here = "use the default", which tile_tb
	// resolves to max(TICK_CYC_MIN, 50 x SSD lat_hi): TICK_CYC_MIN (design 5.4) is below one IO on the small build, and the
	// 1-3 tick timeout window must not expire on every IO. --tick-cyc below TICK_CYC_MIN is allowed but warned.
	uint64_t tick_cyc = 0;
	// scenario setup (Task 18): how many cores bring_up starts (the rest stay OFF for the scenario to register by hand), the
	// MAX_BLOCKS every drive is configured with, and one drive that is attached but gets no queues (up stays 0, gate NEW)
	uint32_t cores_started = ~0u;
	uint32_t max_blocks = RTL_MAX_BLOCKS_MAX;
	uint32_t noq_drive = ~0u;
	uint32_t queues = 0;  // queues per drive, 0: the build's QPD (exh E1b: 1)
	uint64_t max_cycles = 20000000;  // hang bound of every wait in the run; a scenario's config() sets its own default, --max-cycles overrides
};

// Internal signals read through the Verilator hierarchy (tile_tb.vlt) as evidence for scenarios; values after the last clock edge.
struct Probe {
	uint32_t ct_xs = 0;         // ctl engine state (RTL_XS_*, from iau2_defs.vh)
	uint64_t ct_dx = 0;         // ctl down_x per drive (bit d)
	bool rs_qv = false;         // responder: a request is being served
	bool rs_qrs = false;        // responder: a requeue RESET hit the request's drive since its take (A-17)
	bool rs_rst2 = false, rs_ruv = false;  // requeue RESET offered to the responder, its read_upto write
	uint64_t upto[2] = {0, 0};  // qtable read_upto of queues 0 and 1
	uint32_t sw_ptr = 0;        // ctl sweep pointer (the slot the sweep asks for or holds in S2)
	bool sw_w2 = false;         // ctl: the sweep's op is in its S2 read cycle
	bool sw_run = false, sw_pend = false;  // ctl: a sweep pass running, one due (replay quiesce, Task 22)
	uint32_t tick = 0;          // ctl tick (2 bits)
	uint32_t wk_slot = 0;       // ctl op_slot_q: the next slot a walk requests
	uint32_t rs_bp = 0;         // responder bp_q: bad drive requests counted but not yet added (c_bp2)
	bool ocontend = false;      // store SVA w_ocontend: the three ORDER readers ask in one read cycle (c_ocontend)
	uint32_t resv2 = 0;         // recw SVA w_resv2: per core, a finisher record waits behind a held reservation (c_resv2)
	// perf bench (Task 21): this cycle's store phase (1 = read cycle), memory enables, slot take / free, request buffer count
	bool ph_rd = false, cmd_en = false, ret_en = false, st_en = false, ord_en = false, fl_en = false, take = false, free = false;
	uint32_t rqb_n = 0;
	uint32_t downs_x(uint32_t d) const;     // ctl downs_x of drive d (8 bits)
	uint8_t dsx[64] = {};
};

class Env {
public:
	explicit Env(const TbCfg &c);
	~Env();
	TbCfg cfg;
	Report rep;
	std::vector<DriveCfg> dr;
	CoreMem mem;
	Ssd ssd;
	Sb sb;
	RegBus bus;
	std::vector<std::unique_ptr<Core>> cores;
	Ports p;
	uint64_t now = 0;
	std::function<void()> on_step;  // called every cycle with the cycle's inputs applied, before the clock edge (scenario windows)

	uint64_t det_n[RTL_CORES_MAX] = {};  // ctl det[c] rises seen (DETACH executed, B-131), per core
	uint64_t st_mr = 0, st_mw = 0, st_dp = 0, st_db = 0, st_dq = 0, st_rg = 0;  // cycles with valid && !ready per channel
	void reset();                       // rst_n low for 20 cycles, then 3 cycles with every input low
	void tile_reset();                  // mid-run (the exit from SHUTDOWN, B-132): quiet faces; scoreboard, cores and drives
	                                    // start again, then reset(); bring_up() configures and registers again
	void config_drive(uint32_t d, bool attach, bool create, const DriveCfg *want = nullptr);  // drive d's fields and registers
	                                    // (ATTACH if attach), its queues' doorbell addresses, the queues created (STATE 1, SSD,
	                                    // scoreboard) if create; want: nsid, lba_shift, max_blocks, queues (replay), else the bench's
	void bring_up();                    // drive and queue registers, wait for the drives, then start the cores
	void step();                        // one cycle
	bool run_until(const std::function<bool()> &done, uint64_t max_cycles);
	bool cores_done() const;
	bool quiet(bool face = false) const;  // no model has anything in flight (face: the SSD may hold commands it has not
	                                    // completed, only its face must be idle: the replay's quiesce)
	void finish_cov(const char *path);  // coverage data (--cov builds only)
	Probe probe() const;

	friend struct ExhPeek;  // the exhaustive checker (exh/exh.cpp, Task 23) hashes and restores the private state
private:
	std::unique_ptr<Viau2_tile> top;
	uint64_t det_prev = 0;
	unsigned drives_ready = 0;
	bool started = false;
	bool sva_seen = false;
};

// S8 end of a run (tile_tb, perf.cpp): step until no model has anything in flight for DRAIN_QUIET cycles, at most the bound
// SSD latency + 3 ticks + DRAIN_SLACK (cfg as the run left it: a rand run raises both); read S8_CNTS and S8_EXTRA through the
// register face; Sb::drain (idle claimed only if claim_idle: --sbtest 8 claims a stuck drain) and, if finish, Sb::finish (the replay
// leaves it out: a trace's BUSY IO need not be sent again).
constexpr uint64_t DRAIN_QUIET = 256, DRAIN_SLACK = 10000;
constexpr uint32_t S8_CNTS[] = {RTL_CNT_TIMEOUTS, RTL_CNT_SWEEP_OVERRUN, RTL_CNT_DROPPED, RTL_CNT_QUARANTINED, RTL_CNT_STALE,
				RTL_CNT_LATE, RTL_CNT_CORES_DROPPED, RTL_CNT_BAD_DOORBELL, RTL_CNT_BAD_DRIVE_REQ, RTL_CNT_BAD_CFG};  // 0 unless pinned
constexpr uint32_t S8_EXTRA[] = {RTL_CNT_BUSY, RTL_CNT_BAD};  // read, constrained only by a scenario (or the perf bench)
struct S8End {
	bool idle = false, got = false;  // drained to quiet; every counter read answered
	std::map<uint32_t, uint64_t> cv;
};
S8End s8_end(Env &e, bool claim_idle = true, bool finish = true);

}  // namespace iau2
