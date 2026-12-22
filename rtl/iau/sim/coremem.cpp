// coremem.cpp: see coremem.h.
#include "coremem.h"

#include <cstring>

#include "sb.h"

namespace iau2 {

Line CoreMem::line(uint64_t l) const
{
	auto it = m.find(l);
	return it == m.end() ? Line{} : it->second;
}

void CoreMem::rd(uint64_t a, void *d, size_t n) const
{
	uint8_t *o = (uint8_t *)d;
	for (size_t i = 0; i < n;) {
		uint64_t off = (a + i) & 63;
		size_t k = std::min(n - i, (size_t)(64 - off));
		auto it = m.find((a + i) >> 6);
		if (it == m.end()) {
			memset(o + i, 0, k);
		} else {
			memcpy(o + i, it->second.data() + off, k);
		}
		i += k;
	}
}

void CoreMem::wr(uint64_t a, const void *s, size_t n)
{
	const uint8_t *in = (const uint8_t *)s;
	for (size_t i = 0; i < n;) {
		uint64_t off = (a + i) & 63;
		size_t k = std::min(n - i, (size_t)(64 - off));
		memcpy(m[(a + i) >> 6].data() + off, in + i, k);  // a new line starts zeroed
		i += k;
	}
}

void CoreMem::zero(uint64_t a, size_t n)
{
	for (uint64_t l = a >> 6; l < (a + n) >> 6; l++) {
		m.erase(l);
	}
}

void CoreMem::write_be(uint64_t l, const Line &d, uint64_t be)
{
	Line &x = m[l];
	for (int k = 0; k < 64; k++) {
		if (be >> k & 1) {
			x[k] = d[k];
		}
	}
}

void CoreMem::tick(Ports &p, uint64_t now)
{
	if (p.mr_valid && p.mr_ready) {
		rds.push_back({now + rng.range(cfg.lat_lo, cfg.lat_hi), p.mr_line, p.mr_tag});
		n_reads++;
		if (sb) {
			sb->mem_read(p.mr_line, p.mr_tag);
		}
	}
	if (p.mw_valid && p.mw_ready) {
		write_be(p.mw_line, p.mw_data, p.mw_be);
		n_writes++;
		if (sb) {
			sb->mem_write(p.mw_line, p.mw_data, p.mw_be);
		}
	}
	// rds holds at most the tile's outstanding read tags (16 plus pass-through), so this scan is O(tags), not O(IOs)
	// one answer per cycle (mrr has no ready): a random one of those due by the next cycle
	size_t due = 0, pick = 0;
	for (size_t i = 0; i < rds.size(); i++) {
		if (rds[i].due <= now + 1 && rng.range(0, due++) == 0) {
			pick = i;
		}
	}
	p.mrr_valid = due != 0;
	if (due) {
		Rd r = rds[pick];
		rds[pick] = rds.back();
		rds.pop_back();
		p.mrr_tag = r.tag;
		p.mrr_err = err_lines.count(r.line) != 0;
		p.mrr_data = p.mrr_err ? Line{} : line(r.line);
		n_errs += p.mrr_err;
		if (sb) {
			sb->mem_answer(r.line, r.tag, p.mrr_err);
		}
	}
	p.mr_ready = !rng.pct(cfg.mr_bp_pct);
	p.mw_ready = !rng.pct(cfg.mw_bp_pct);
}

}  // namespace iau2
