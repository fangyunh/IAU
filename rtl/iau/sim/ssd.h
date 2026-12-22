// ssd.h: the drives behind the tile's drive face (plan Task 17), one object for every queue of every drive. Per queue:
// on an SQ tail doorbell it reads the new entries from the IAU window in reads of 1 to rd_max entries, never past the
// queue end; it decodes each entry as a standard NVMe command, reads the page list of a PRP transfer of more than two
// pages (and the SGL segment of a list command from core memory) and checks that they cover the transfer; it posts a
// 16-byte CQE (cid, sqhd = its read position, phase) after a latency drawn from [lat_lo, lat_hi]; it checks that its CQ
// never overflows given the CQ head doorbells it got. Faults per command (keyed by cdw10-11) and stray, duplicate and
// foreign-drive accesses are injectable. autorun = false leaves only the explicit actions read_sq, read_list and
// complete (trace-driven replay, Task 22).
#pragma once
#include <unordered_map>

#include "env.h"

namespace iau2 {

class Sb;
class CoreMem;

struct SsdCfg {
	uint64_t lat_lo = 2000, lat_hi = 2000;  // completion latency in cycles (2 us at 1 GHz)
	uint32_t rd_max = 64;                   // entries per SQ read, drawn from [1, rd_max]
	int dp_bp_pct = 0, db_bp_pct = 0;       // dp_ready / db_ready low with this probability per cycle
	int err_pct = 0;                        // random error completions, status err_status
	uint16_t err_status = RTL_STATUS_NAMESPACE_NOT_READY;
	bool autorun = true;
};

struct Fault {               // one command (by its cdw10-11 value), over its attempts
	uint32_t nerr = 0;       // the first nerr attempts complete with errst
	uint16_t errst = 0;
	bool hold = false;       // withheld (a timeout) until release()
	bool dup = false;        // its CQE is written twice
	uint32_t tries = 0;
};

struct SsdCmd {
	int q = 0;
	uint64_t k = 0;  // the k-th command read from the queue, counted over all its lives
	uint32_t pos = 0;
	uint8_t b[64];
	uint16_t cid = 0;
	uint64_t key = 0;               // cdw10 | cdw11 << 32
	uint32_t list_n = 0, list_got = 0;  // page-list entries the transfer needs, entries read
	bool held = false;
};

class Ssd {
public:
	Ssd(const Build &b, const std::vector<DriveCfg> &dr, Report &rep, uint64_t seed = 2);
	SsdCfg cfg;
	Rng rng;
	Sb *sb = nullptr;
	const CoreMem *mem = nullptr;  // SGL segments (the drive reads them itself, D-024)
	std::function<void(int, uint32_t, const uint8_t *)> on_cmd;  // scenario tap: a command read from queue q at position pos
	std::function<void(int, uint16_t, uint16_t, uint32_t, int)> on_cqe;  // scenario tap: a CQE the tile took (q, cid, status, cdw0, inj)
	std::function<void(int, uint64_t, uint32_t, uint64_t)> on_list;  // replay tap: page-list entry i of the k-th command of q read (q, k, i, entry)
	std::unordered_map<uint64_t, Fault> plan;
	uint64_t n_cmds = 0, n_cqes = 0, n_lists = 0, n_refused = 0, n_sqdb = 0, n_cqdb = 0;

	void create(int q);  // the SSD side of a queue create (positions 0, phase 1)
	void destroy(int q);  // controller reset: its commands are dropped
	void release(uint64_t key);  // withheld commands complete now (late completion)
	void resume();               // autorun again: every queue reads what SQ tail doorbells announced while it was off
	// explicit actions (also used by autorun)
	void read_sq(int q, uint32_t n);
	void read_list(int q, uint64_t k, uint32_t first, uint32_t n);
	void complete(int q, uint64_t k, uint16_t status, uint32_t cdw0);
	// injections
	void stray(int q, uint16_t cid, uint16_t status);         // a CQE whose cid is no command's
	void foreign_cqe(int src, int q, uint16_t cid);          // drive src writes queue q's CQ (q not src's)
	void foreign_sq_read(int src, int q);                    // drive src reads queue q's SQ
	void foreign_list(int src, uint32_t slot);               // drive src reads the page list of a slot not at it
	void stale_sq_read(int q, uint32_t first, uint32_t n);   // a fetch of an ended queue life (nonconforming SSD): served, never decoded
	uint32_t tail(int q) const { return qs[q].tail; }        // the last SQ tail doorbell the queue got
	bool on(int q) const { return qs[q].on; }                // created (rand: injections go to live queues only)
	uint32_t load(int q) const                                // CQ entries not head-reported + commands it still owes a CQE
	{
		const Q &x = qs[q];
		return (x.cq_tail + b.pos - x.cq_head) % b.pos + (uint32_t)x.act.size() + (x.tail + b.pos - x.rd_pos) % b.pos;
	}
	void tick(Ports &p, uint64_t now);
	bool idle() const;
	bool face_idle() const { return out.empty() && !cur_v && rds.empty() && due.empty(); }  // no face traffic due (replay: commands may wait)
	const SsdCmd *cmd(int q, uint64_t k) const;

	friend struct ExhPeek;  // the exhaustive checker (exh/exh.cpp, Task 23) hashes and restores the private state
private:
	struct Q {
		bool on = false, phase = true;
		uint32_t gen = 0;  // moves at every create: reads of an earlier life are dropped (k runs on, so its CQEs too)
		uint32_t tail = 0, rd_req = 0, rd_pos = 0, cq_tail = 0, cq_head = 0;
		uint64_t k = 0;
		std::map<uint64_t, SsdCmd> act;  // read, not completed, by k
	};
	enum Kind { K_SQ, K_LIST, K_CQE };
	struct Req {
		bool write = false, foreign = false;
		uint64_t addr = 0;
		uint32_t len = 0;
		uint8_t src = 0, tag = 0;
		W128 wd{};
		Kind kind = K_SQ;
		int q = 0, inj = 0;
		uint64_t k = 0;
		uint32_t first = 0, n = 0, beats = 0, got = 0, gen = 0;
		uint16_t cid = 0, st = 0;
		uint32_t cdw0 = 0;
	};
	const Build b;
	const std::vector<DriveCfg> &dr;
	Report &rep;
	std::vector<Q> qs;
	std::deque<Req> out;  // waiting for the dq port
	Req cur;
	bool cur_v = false;
	uint8_t next_tag = 0;
	std::deque<Req> rds;  // reads taken by the tile, waiting for their beats
	std::multimap<uint64_t, std::pair<int, uint64_t>> due;  // completion time -> (q, k)
	uint64_t now_ = 0;

	void doorbell(uint64_t a, uint32_t v);
	void beat(const Ports &p);
	void got_cmd(int q, uint32_t pos, const uint8_t *c);
	void list_entry(const Req &r, uint32_t i, uint64_t e);
	void schedule(int q, uint64_t k) { due.insert({now_ + rng.range(cfg.lat_lo, cfg.lat_hi), {q, k}}); }
	void post(int q, uint16_t cid, uint16_t st, uint32_t cdw0, int inj);
	uint64_t xfer_len(const SsdCmd &c) const;
};

}  // namespace iau2
