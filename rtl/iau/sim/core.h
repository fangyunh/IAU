// core.h: one connected core running the IAU2 driver (plan Task 17; spdk/lib/nvme/nvme_iau2.c is the reference).
// It registers its rings (REGISTERED last, then the probe: doorbell 2, answer FETCHED 1 in record line 0), submits a
// workload (op mix, sizes, LIST, DSM, pass-through; cb_arg unique per IO, or one of a few shared by several of the core's IOs, which
// (cb_arg, cb_idx) tells apart), pads a half line with op 0 before a
// doorbell, rings at db_batch pending descriptors or t_db cycles after the first, keeps ring room from FETCHED and the
// in-flight bound, polls record lines in order by LAP, and applies the D-042 policy: BUSY resends the descriptor at the
// ring position the exception names after a back-off; ERROR gets RETRY while retryable and below retry_count, else
// GIVEUP with the notice's status and cdw0; TIMEOUT gets RETRY up to retry_count, then GIVEUP with Command Abort
// Requested (DNR); a notice's answer may wait ans_hold cycles (abi: the slot is held until the answer, which has no deadline). Control
// descriptors go out on a schedule. react = false and an empty workload leave only put() and
// ring() (trace-driven replay, Task 22).
#pragma once
#include <unordered_map>

#include "env.h"

namespace iau2 {

class Sb;
class CoreMem;

struct CoreCfg {
	uint32_t db_batch = 64;       // SPDK_IAU2_DB_BATCH
	uint64_t t_db = 256;          // cycles from the first pending descriptor to its doorbell
	uint32_t max_inflight = (RTL_REC_LINES - RTL_DESC_LINES - 2 * RTL_DRIVES_MAX) / 2;  // 1,856 (D-043)
	uint64_t busy_backoff = 64;   // cycles before a BUSY descriptor goes again (the driver's next stock pass)
	uint32_t retry_count = 4;     // transport_retry_count (SPDK default)
	uint64_t reg_poll = 64;       // REGISTERED read interval after a DETACH
	uint64_t ans_hold = 0;        // cycles a notice's answer (RETRY / GIVEUP) waits before it is written; answer_now() ends the wait
	bool react = true;            // driver policy on records
};

struct Workload {
	uint64_t ios = 0;                       // IOs to submit
	uint32_t depth = 64;                    // IOs in flight at most
	double interval = 0;                    // cycles between submits (a per-core demand, fractional at a clock), 0 = as fast as room allows
	std::vector<uint32_t> drives{0};
	uint32_t w[RTL_OP_PASSTHRU + 1] = {0, 70, 30, 0, 0, 0, 0, 0, 0};  // op weights by IAU2 op code
	std::vector<uint32_t> blocks{8};       // transfer sizes in blocks, one drawn per IO
	int offset_pct = 0, list_pct = 0, fua_pct = 0, lr_pct = 0;
	uint32_t list_max = 8, dsm_max = 4;
	int share_pct = 0;                      // IOs that take one of share_n cb_args shared by this core's IOs (abi ABORT: "this core's
	uint32_t share_n = 4;                   // IOs ... with that cb_arg"; B-040), the rest a cb_arg of their own
};

struct CtlEv {  // a control descriptor sent at cycle at (ABORT arg = the cb_arg to match; status for GIVEUP_ALL)
	uint64_t at;
	uint8_t op;
	uint32_t drive;
	uint64_t arg;
	uint16_t status;
};

class Core {
public:
	Core(int id, const Build &b, std::vector<DriveCfg> &dr, CoreMem &mem, RegBus &bus, Report &rep, Sb *sb = nullptr);
	const int id;
	CoreCfg cfg;
	Workload wl;
	Rng rng;
	std::function<void(const Rec &, const Rec *)> on_rec;  // scenario tap: every record but FETCHED, with its exception half
	std::vector<CtlEv> ctl;  // sorted by at
	const uint64_t desc_base, rec_base, scr_base;
	const uint32_t blk;  // register block address
	enum St { OFF, PROBE, ACTIVE, DETACHING, DETACHED } st = OFF;
	uint64_t pos = 0, rung = 0, rhead = 0;  // cumulative: descriptors written, rung, record lines consumed
	uint32_t fetched = 0, inflight = 0;
	struct {
		uint64_t submitted, finals, busy, bad, errors, timeouts, retries, giveups, aborted, answers, resent, doorbells,
			pads;
	} n{};

	void start(uint64_t now);                  // registration writes, REGISTERED last, the probe doorbell
	bool put(const Desc &d, uint64_t now);     // one descriptor at pos, false without ring room
	void ring(uint64_t now);                   // doorbell: pad a half line, the cumulative count
	bool room() const { return (uint32_t)((uint32_t)(pos >> 1) - fetched) < b.desc_lines; }
	Desc at(uint64_t p) const;                 // the descriptor at ring position p, as in memory
	void tick(uint64_t now);
	bool done() const;
	void answer_now();  // the held notice answers go out now

	friend struct ExhPeek;  // the exhaustive checker (exh/exh.cpp, Task 23) hashes and restores the private state
private:
	struct Held {
		uint64_t at;
		Desc d;
	};
	const Build b;
	std::vector<DriveCfg> &dr;
	CoreMem &mem;
	RegBus &bus;
	Report &rep;
	Sb *sb;
	std::unordered_map<uint64_t, uint32_t> ios;      // ikey(cb_arg, cb_idx) -> op | drive << 8 | scratch page << 16 of IOs without their final record
	std::vector<uint8_t> pg_busy = std::vector<uint8_t>(amap::SCR_PAGES);  // scratch pages held by tracked IOs
	std::unordered_map<uint64_t, uint8_t> cookies;   // control answers outstanding, by cookie
	std::deque<Held> wq;                              // BUSY descriptors waiting for the back-off
	std::deque<Desc> rq;                              // answers without ring room
	std::deque<Held> ah;                              // notice answers waiting for ans_hold
	uint64_t pend_since = 0, next_reg = 0, seq = 0;
	double next_sub = 0;  // issue time of the next IO (wl.interval steps; a late core catches up)
	size_t ci = 0;
	bool reg_rd = false;  // a REGISTERED read outstanding

	Desc gen();
	void poll(uint64_t now);
	void final_rec(const Rec &r);
	void exc_rec(const Rec &r, const Rec &x, uint64_t now);
	void notice(const Rec &r, const Rec &x, uint64_t now);
	void send_ctl(uint64_t now);
};

}  // namespace iau2
