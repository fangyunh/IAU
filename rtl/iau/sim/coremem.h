// coremem.h: the cores' memory as the tile's memory face sees it (plan Task 17). A sparse byte memory holding every
// core's descriptor ring, record ring and scratch (SGL lists, DSM ranges, pass-through commands). Line reads answer
// after a latency drawn from [lat_lo, lat_hi] cycles, so tags come back in random order; several due in one cycle go
// out in random order. Line writes apply their byte mask in arrival order.
#pragma once
#include <set>
#include <unordered_map>

#include "env.h"

namespace iau2 {

class Sb;

struct CoreMemCfg {
	uint64_t lat_lo = 100, lat_hi = 100;  // cycles (100 ns at 1 GHz; env converts from ns at the run's clock)
	int mr_bp_pct = 0, mw_bp_pct = 0;     // mr_ready / mw_ready low with this probability per cycle
};

class CoreMem {
public:
	explicit CoreMem(uint64_t seed = 1) : rng(seed) {}
	CoreMemCfg cfg;
	Rng rng;
	Sb *sb = nullptr;
	std::set<uint64_t> err_lines;  // injection: a read of one of these lines answers mrr_err (data 0)
	uint64_t n_reads = 0, n_writes = 0, n_errs = 0;

	void rd(uint64_t a, void *d, size_t n) const;
	void wr(uint64_t a, const void *s, size_t n);
	uint64_t rd64(uint64_t a) const { uint64_t v; rd(a, &v, 8); return v; }
	void wr64(uint64_t a, uint64_t v) { wr(a, &v, 8); }
	void zero(uint64_t a, size_t n);  // a and n multiples of 64
	Line line(uint64_t l) const;
	void write_be(uint64_t l, const Line &d, uint64_t be);
	void tick(Ports &p, uint64_t now);
	size_t outstanding() const { return rds.size(); }

	friend struct ExhPeek;  // the exhaustive checker (exh/exh.cpp, Task 23) hashes and restores the private state
private:
	std::unordered_map<uint64_t, Line> m;  // by line number (byte address >> 6)
	struct Rd {
		uint64_t due, line;
		uint8_t tag;
	};
	std::vector<Rd> rds;
};

}  // namespace iau2
