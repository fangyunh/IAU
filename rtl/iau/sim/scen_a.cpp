// scen_a.cpp: directed scenarios, part a, normal path (plan Task 18): f1_rw, f2_sizes, f2_bound, f3_list, f4_ops, fn5_pt.
// V5.5: every expected value below is written from the spec and the decisions named in the comment above each scenario (NVMe
// base 1.4 and NVM Command Set 1.0 for command words and PRP/SGL rules, review/decisions.md D-0xx and design.md B-0xx for the
// IAU's own rules), never copied from a run of the RTL or the C model. The scoreboard (sb.cpp) checks every IO on top of this;
// the asserts here are the scenario's own outcomes (statuses, whole command words, counts) and "SCEN" failures in the report.
// Seeds: a scenario that is "randomized" in its table row runs seeds 1-3; its comment says what the seed varies. Hang bounds:
// each config() sets c.max_cycles (the bound of every wait in the run, --max-cycles overrides it).
#include "scen_tk.h"

namespace iau2 {
namespace {

// ------------------------------------------------------------------------------------------------------------- f1_rw
// FN-1 / F1: read, write and a 70/30 mix of 4 KiB at depth 1, 32 and 128 on 4 drives (1 on the small build): every IO ends in
// a final record with status 0, never a BUSY on the must build (CP-6: a core under GUAR = 256 slots always finds a slot, and a
// queue holds POS - 1 = 511), and the drive reads exactly one NVM command per IO: opcode 02h read / 01h write, NSID = drive + 1,
// SLBA in cdw10-11, cdw12 = NLB 7 (4 KiB of 512 B blocks, 0-based) | FUA bit 30 | LR bit 31, PRP1 = buffer, PRP2 = 0 (one page);
// the queue is one of its drive's (q / QPD = drive).
// Seeds 1-3: the seed draws the op mix and the memory and drive latencies (the ranges below); every expectation is timing independent.
static void f1_cfg(TbCfg &c)
{
	c.max_cycles = 3000000;  // hang bound per wait, about 10 to 40 times the cycles a pass takes
	cfg_cores(c, 2, 4);
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 200;
	c.ssd.lat_lo = 1000;
	c.ssd.lat_hi = 3000;
}
static void f1_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	Rng r(e.cfg.seed * 977 + 5);
	const uint32_t nd = e.cfg.ndrives, nc = e.cfg.ncores;
	static const uint32_t depths[3] = {1, 32, 128};
	for (int mix = 0; mix < 3; mix++) {
		for (int di = 0; di < 3; di++) {
			uint32_t depth = depths[di], per = depth == 1 ? 12 : depth == 32 ? 100 : 300;
			std::vector<std::deque<Desc>> q(nc);
			std::vector<uint64_t> cbs;
			for (uint32_t c = 0; c < nc; c++) {
				for (uint32_t i = 0; i < per; i++) {
					uint32_t op = mix == 0 ? RTL_OP_READ : mix == 1 ? RTL_OP_WRITE : r.pct(70) ? RTL_OP_READ : RTL_OP_WRITE;
					uint32_t drive = (i + c) % nd, flags = (i % 7 == 3 ? RTL_F_FUA : 0) | (i % 11 == 5 ? RTL_F_LIMITED_RETRY : 0);
					uint64_t lba = ((uint64_t)(c + 1) << 34) + (t.seq + 1) * 8, buf = t.dbuf((int)c, t.seq + 1), cb;
					q[c].push_back(t.io((int)c, op, flags, drive, 8, lba, buf, 0, cb));
					cbs.push_back(cb);
					bool l;
					t.expect_cmd(mkexp(rw_exp(op == RTL_OP_READ ? NOPC_READ : NOPC_WRITE, drive, lba, 8, flags, buf, l), drive));
				}
			}
			t.run(q, depth);
			for (uint64_t cb : cbs) {
				t.ok(cb);
				if (e.cfg.b.is_must_size()) {
					t.ck(t.obs[cb].busy == 0, "IO 0x%llx got a BUSY at depth %u on the must build", (unsigned long long)cb, depth);
				}
			}
		}
	}
	t.cmds_done("f1_rw");
	t.min_events("S1", t.total_ios);
	t.min_events("S3", t.total_ios);
}

// ---------------------------------------------------------------------------------------------------------- f2_sizes
// FN-2 / F2: 8, 16, 64 and 128 KiB (plus 4 KiB), with and without a buffer offset (512 B multiples), read and write. NVMe base
// 4.1.1 PRP rule: one page -> PRP2 0; two pages -> PRP2 = the next page's address; more -> PRP2 points at a page list, which the
// drive reads through the tile (D-037: the IAU window serves it); the list holds the pointers of pages 2.. of the buffer
// (checked entry by entry by the SSD model, rule S3). So the page-list reads equal the IOs that touch more than two pages.
// Seeds 1-3: the seed draws the op, the offsets and the memory and drive latencies (the ranges below); expectations are timing independent.
static void f2s_cfg(TbCfg &c)
{
	c.max_cycles = 500000;  // hang bound per wait, about 10 to 40 times the cycles a pass takes
	cfg_cores(c, 2, 2);
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 200;
	c.ssd.lat_lo = 1000;
	c.ssd.lat_hi = 3000;
}
static void f2s_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	Rng r(e.cfg.seed * 31 + 7);
	const uint32_t nd = e.cfg.ndrives, nc = e.cfg.ncores;
	static const uint32_t sizes[5] = {8, 16, 32, 128, 256};  // blocks of 512 B: 4, 8, 16, 64, 128 KiB
	static const uint32_t offs[3] = {0, 512, 3584};
	uint64_t listed = 0;
	for (int phase = 0; phase < 2; phase++) {  // phase 0: up to two pages, no list read may happen; phase 1: everything
		std::vector<std::deque<Desc>> q(nc);
		std::vector<uint64_t> cbs;
		for (uint32_t si = 0; si < 5; si++) {
			for (uint32_t oi = 0; oi < 3 + (phase ? 3u : 0u); oi++) {
				uint32_t off = oi < 3 ? offs[oi] : 512 * (uint32_t)r.range(1, 7);
				uint32_t blocks = sizes[si];
				if (phase == 0 && pages_of(off, (uint64_t)blocks << 9) > 2) {
					continue;
				}
				uint32_t c = (si + oi) % nc, drive = (si + oi) % nd, op = r.pct(50) ? RTL_OP_READ : RTL_OP_WRITE;
				uint64_t lba = ((uint64_t)(c + 1) << 33) + (t.seq + 1) * 512, buf = t.dbuf((int)c, t.seq + 1) + off, cb;
				bool l;
				q[c].push_back(t.io((int)c, op, 0, drive, blocks, lba, buf, 0, cb));
				cbs.push_back(cb);
				F f = rw_exp(op == RTL_OP_READ ? NOPC_READ : NOPC_WRITE, drive, lba, blocks, 0, buf, l);
				t.expect_cmd(mkexp(f, drive, l));
				listed += l;
			}
		}
		t.run(q, 16);
		for (uint64_t cb : cbs) {
			t.ok(cb);
		}
		t.ck(e.ssd.n_lists == listed, "phase %d: %llu page-list reads for %llu IOs of more than two pages", phase,
		     (unsigned long long)e.ssd.n_lists, (unsigned long long)listed);
	}
	t.ck(listed > 0 && e.ssd.n_refused == 0, "list reads %llu refused %llu", (unsigned long long)listed, (unsigned long long)e.ssd.n_refused);
	t.cmds_done("f2_sizes");
	t.min_events("S1", t.total_ios);
	t.min_events("S3", t.total_ios);
}

// ---------------------------------------------------------------------------------------------------------- f2_bound
// D-037 / B-026: one page-list page holds 512 entries, so a contiguous read, write or compare of 2 MiB (4096 blocks) passes (with
// the buffer 4 KiB aligned: PRP1 + 511 list entries; at a 512 B offset it spans 513 pages, PRP1 + 512 entries, still the one
// page) and 2 MiB + 1 block is a bad descriptor, status Invalid Field (SC 02h) with DNR (bit 15) = 0x8004, no command. Write
// zeroes and verify carry no data pointer and are not bounded; a LIST descriptor is not "contiguous" (B-026) and is not either.
static void f2b_cfg(TbCfg &c)
{
	c.max_cycles = 200000;  // hang bound per wait, about 10 to 40 times the cycles a pass takes
	cfg_cores(c, 1, 2);
}
static void f2b_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	std::vector<std::deque<Desc>> q(1);
	std::vector<uint64_t> good;
	std::vector<std::pair<uint64_t, uint32_t>> refused;
	auto add = [&](uint32_t op, uint32_t flags, uint32_t blocks, uint32_t off, bool want_ok) {
		uint32_t drive = (uint32_t)t.seq % e.cfg.ndrives;
		uint64_t lba = ((uint64_t)1 << 33) + (t.seq + 1) * 8192, buf = t.dbuf(0, t.seq + 1) + off, cb, nent = 0;
		if (flags & RTL_F_LIST) {
			nent = 1;
			buf = t.sgl(0, t.seq + 1, buf, (uint64_t)blocks << 9, 2);
		}
		if (op == RTL_OP_WRITE_ZEROES || op == RTL_OP_VERIFY) {
			buf = 0;  // no data pointer: the driver leaves the buffer field 0
		}
		q[0].push_back(t.io(0, op, flags, drive, blocks, lba, buf, (uint32_t)nent, cb));
		if (want_ok) {
			good.push_back(cb);
		} else {
			refused.push_back({cb, drive});
		}
		if (!want_ok) {
			return;
		}
		F f;
		bool l = false;
		if (op == RTL_OP_WRITE_ZEROES || op == RTL_OP_VERIFY) {
			f.opc = op == RTL_OP_VERIFY ? NOPC_VERIFY : NOPC_WZ;
			f.nsid = drive + 1;
			f.cdw10 = lba & 0xFFFFFFFFull;
			f.cdw11 = lba >> 32;
			f.cdw12 = blocks - 1;
		} else if (flags & RTL_F_LIST) {
			f = rw_exp(op == RTL_OP_READ ? NOPC_READ : NOPC_WRITE, drive, lba, blocks, 0, 0, l);
			f.psdt = RTL_PSDT_SGL_MPTR_CONTIG;
			l = false;
			f.prp1 = buf;
			f.sgl_len = 32;
			f.sgl_type = NVME_SGLT_LAST_SEGMENT;
		} else {
			f = rw_exp(op == RTL_OP_READ ? NOPC_READ : op == RTL_OP_WRITE ? NOPC_WRITE : NOPC_COMPARE, drive, lba, blocks, 0, buf, l);
		}
		t.expect_cmd(mkexp(f, drive, l));
	};
	add(RTL_OP_READ, 0, 4096, 0, true);
	add(RTL_OP_WRITE, 0, 4096, 0, true);
	add(RTL_OP_COMPARE, 0, 4096, 0, true);
	add(RTL_OP_READ, 0, 4096, 512, true);
	add(RTL_OP_READ, 0, 4097, 0, false);
	add(RTL_OP_WRITE, 0, 4097, 0, false);
	add(RTL_OP_COMPARE, 0, 4097, 0, false);
	add(RTL_OP_READ, 0, 4097, 512, false);
	add(RTL_OP_WRITE_ZEROES, 0, 4097, 0, true);
	add(RTL_OP_VERIFY, 0, 4097, 0, true);
	add(RTL_OP_READ, RTL_F_LIST, 4097, 0, true);
	t.run(q, 4);
	for (uint64_t cb : good) {
		t.ok(cb);
	}
	for (auto &r : refused) {
		t.bad(r.first, (uint16_t)NVME_ST_INVALID_FIELD, r.second);
	}
	t.ck(e.ssd.n_lists == 4, "page-list reads %llu, want 4 (the three 2 MiB and the offset one)", (unsigned long long)e.ssd.n_lists);
	t.cmds_done("f2_bound");
	sc.exact[RTL_CNT_BAD] = refused.size();
	t.min_events("S1", good.size());
	t.min_events("S3", good.size());
}

// ----------------------------------------------------------------------------------------------------------- f3_list
// FN-3 (IAU side) / D-036: a LIST descriptor (read, write, compare) becomes an SGL command: PSDT 01b, SGL1 = one Last Segment
// descriptor (type 3, subtype 0) whose address (the PRP1 field) is the descriptor's buffer field and whose length is 16 bytes
// x entries (NENT + 1 entries), NLB as usual. The drive reads the segment itself (the SSD model reads it from core memory and
// checks the entries cover the transfer, S3), so the tile serves no page-list read for it.
static void f3_cfg(TbCfg &c)
{
	c.max_cycles = 200000;  // hang bound per wait, about 10 to 40 times the cycles a pass takes
	cfg_cores(c, 2, 2);
}
static void f3_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	std::vector<std::deque<Desc>> q(e.cfg.ncores);
	std::vector<uint64_t> cbs;
	static const uint32_t ents[6] = {1, 2, 3, 8, 32, 256};
	static const uint32_t ops[3] = {RTL_OP_READ, RTL_OP_WRITE, RTL_OP_COMPARE};
	for (uint32_t k = 0; k < 6; k++) {
		for (uint32_t oi = 0; oi < 3; oi++) {
			uint32_t c = (k + oi) % e.cfg.ncores, drive = (k + oi) % e.cfg.ndrives, blocks = ents[k] == 256 ? 256 : 16;
			uint32_t flags = oi == 1 ? RTL_F_FUA : 0;
			uint64_t s = t.seq + 1, lba = ((uint64_t)(c + 1) << 33) + s * 512, data = t.dbuf((int)c, s), cb;
			uint64_t seg = t.sgl((int)c, s, data, (uint64_t)blocks << 9, ents[k]);
			q[c].push_back(t.io((int)c, ops[oi], flags | RTL_F_LIST, drive, blocks, lba, seg, ents[k] - 1, cb));
			cbs.push_back(cb);
			F f;
			bool l;
			f = rw_exp(ops[oi] == RTL_OP_READ ? NOPC_READ : ops[oi] == RTL_OP_WRITE ? NOPC_WRITE : NOPC_COMPARE, drive, lba, blocks,
				   flags, 0, l);
			f.psdt = RTL_PSDT_SGL_MPTR_CONTIG;
			f.prp1 = seg;
			f.sgl_len = 16 * ents[k];
			f.sgl_type = NVME_SGLT_LAST_SEGMENT;
			t.expect_cmd(mkexp(f, drive));
		}
	}
	t.run(q, 8);
	for (uint64_t cb : cbs) {
		t.ok(cb);
	}
	t.ck(e.ssd.n_lists == 0, "the tile served %llu page-list reads for SGL commands", (unsigned long long)e.ssd.n_lists);
	t.cmds_done("f3_list");
	t.min_events("S1", t.total_ios);
	t.min_events("S3", t.total_ios);
}

// ----------------------------------------------------------------------------------------------------------- f4_ops
// FN-1 / F4, D-036: the other NVM commands as exact command words. Flush: opcode 00h, NSID, nothing else. Write zeroes 08h and
// verify 0Ch: SLBA, cdw12 = NLB | FUA (bit 30) | LR (bit 31), no data pointer. Compare 05h: like read (PRP). Dataset management
// 09h: cdw10 = ranges - 1 (NR), cdw11 = attributes (IDR 1, IDW 2, AD 4) from the low bits of the descriptor's starting-block field,
// data pointer over 16 bytes per range (PRP1 = the range list, PRP2 0 for one page). One flush per drive in flight (the
// scoreboard tells flushes apart by drive).
static void f4_cfg(TbCfg &c)
{
	c.max_cycles = 200000;  // hang bound per wait, about 10 to 40 times the cycles a pass takes
	cfg_cores(c, 2, 2);
}
static void f4_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	std::vector<std::deque<Desc>> q(e.cfg.ncores);
	std::vector<uint64_t> cbs;
	auto put = [&](uint32_t c, uint32_t op, uint32_t flags, uint32_t drive, uint32_t blocks, uint64_t lba, uint64_t buf, uint32_t cnt, F f) {
		uint64_t cb;
		q[c].push_back(t.io((int)c, op, flags, drive, blocks, lba, buf, 0, cb, cnt));
		cbs.push_back(cb);
		f.nsid = drive + 1;
		t.expect_cmd(mkexp(f, drive));
	};
	for (uint32_t d = 0; d < e.cfg.ndrives; d++) {
		uint32_t c = d % e.cfg.ncores;
		put(c, RTL_OP_FLUSH, 0, d, 1, 0, 0, 0, F{NOPC_FLUSH});
		for (uint32_t v = 0; v < 4; v++) {  // flags none, FUA, LR, both
			uint32_t fl = (v & 1 ? RTL_F_FUA : 0) | (v & 2 ? RTL_F_LIMITED_RETRY : 0);
			uint64_t lba = ((uint64_t)(d + 1) << 33) + 0x1000 * (v + 1);
			for (int w = 0; w < 2; w++) {
				F f;
				f.opc = w ? NOPC_VERIFY : NOPC_WZ;
				f.cdw10 = lba & 0xFFFFFFFFull;
				f.cdw11 = lba >> 32;
				f.cdw12 = 15 | (uint64_t)(v & 1) << 30 | (uint64_t)(v >> 1) << 31;
				put(c, w ? RTL_OP_VERIFY : RTL_OP_WRITE_ZEROES, fl, d, 16, lba, 0, ~0u, f);
			}
		}
		for (uint32_t b : {8u, 16u}) {  // compare: 4 KiB (one page) and 8 KiB (two pages, PRP2 = the next page)
			uint64_t lba = ((uint64_t)(d + 1) << 33) + 0x9000 + b, buf = t.dbuf((int)c, t.seq + 1);
			bool l;
			F f = rw_exp(NOPC_COMPARE, d, lba, b, RTL_F_FUA, buf, l);
			put(c, RTL_OP_COMPARE, RTL_F_FUA, d, b, lba, buf, ~0u, f);
		}
		static const uint32_t ranges[3] = {1, 4, 256}, attrs[3] = {4, 7, 1};
		for (uint32_t k = 0; k < 3; k++) {
			uint64_t buf = t.scr((int)c, t.seq + 1);
			F f;
			f.opc = NOPC_DSM;
			f.cdw10 = ranges[k] - 1;
			f.cdw11 = attrs[k];
			f.prp1 = buf;
			put(c, RTL_OP_DSM, 0, d, ranges[k], attrs[k], buf, ~0u, f);
		}
	}
	t.run(q, 8);
	for (uint64_t cb : cbs) {
		t.ok(cb);
	}
	t.cmds_done("f4_ops");
	t.min_events("S1", t.total_ios);
	t.min_events("S3", t.total_ios);
}

// ----------------------------------------------------------------------------------------------------------- fn5_pt
// FN-5 / D-036, D-039, D-041: a vendor-specific opcode (80h-FFh), and a command for another namespace, go as pass-through: the
// 64 bytes at the descriptor's buffer address (8-byte aligned, may straddle two lines) are read at intake, and the drive reads
// them back with only the command id replaced (a slot number). The pass-through buffer holds PT_N commands (D-039 hardware form,
// B-029): one more waits, and the tile answers BUSY with status 0 (the driver resends after its back-off; nothing is lost, and
// the BUSY never takes a slot). A command whose lines cannot be read (mrr_err) is a bad descriptor, Invalid Field with DNR.
static void pt_cfg(TbCfg &c)
{
	c.max_cycles = 2000000;  // hang bound per wait, about 10 to 40 times the cycles a pass takes
	cfg_cores(c, 1, 2);
	// Seeds 1-3: the seed draws the command bytes and the memory and drive latencies. The drive latency stays at 20,000 or more, long
	// enough for the buffer to stay full while the next descriptors arrive.
	c.mem.lat_lo = 50;
	c.mem.lat_hi = 200;
	c.ssd.lat_lo = 20000;
	c.ssd.lat_hi = 30000;
}
static void pt_run(Env &e, ScenCtx &sc)
{
	Tk t(e, sc);
	Rng r(e.cfg.seed + 11);
	const uint32_t nd = e.cfg.ndrives;
	auto mkpt = [&](uint32_t opc, uint32_t nsid, uint32_t tag, uint8_t *c) {
		memset(c, 0, 64);
		pb(c, FLD(NVC_OPC), opc);
		pb(c, FLD(NVC_NSID), nsid);
		pb(c, FLD(NVC_CID), 0xA5A5);
		pb(c, FLD(NVC_CDW10), tag);
		pb(c, FLD(NVC_CDW11), 0x1234 + tag);
		pb(c, FLD(NVC_CDW12), r.next() & 0xFFFFFFFFull);
		pb(c, FLD(NVC_CDW13), r.next() & 0xFFFFFFFFull);
		pb(c, FLD(NVC_CDW14), r.next() & 0xFFFFFFFFull);
		pb(c, FLD(NVC_CDW15), r.next() & 0xFFFFFFFFull);
	};
	auto add = [&](std::vector<std::deque<Desc>> &q, std::vector<uint64_t> &cbs, uint32_t drive, uint8_t *c, uint32_t off, bool exp) {
		uint64_t s = t.seq + 1, buf = t.scr(0, s) + off, cb;
		e.mem.wr(buf, c, 64);
		Desc d = t.io(0, RTL_OP_PASSTHRU, 0, drive, 1, 0, buf, 0, cb, 0);
		q[0].push_back(d);
		cbs.push_back(cb);
		if (exp) {
			Exp x;
			memcpy(x.b, c, 64);
			x.drive = drive;
			t.expect_cmd(x);
		}
		return buf;
	};
	// phase 1: vendor commands (opcodes C1h, 80h, FFh), a standard read of another namespace, aligned and straddling lines
	{
		std::vector<std::deque<Desc>> q(1);
		std::vector<uint64_t> cbs;
		uint8_t c[64];
		uint32_t k = 0;
		for (uint32_t opc : {0xC1u, 0x80u, 0xFFu, 0x02u}) {
			for (uint32_t off : {0u, 8u, 40u}) {
				mkpt(opc, opc == 0x02 ? 7 : 1 + k % nd, 100 + k, c);
				if (opc == 0x02) {  // a valid one-page read of namespace 7: PRP1 and cdw12 as NVMe base wants
					pb(c, FLD(NVC_PRP1), amap::DATA_BASE + k * PAGE);
					pb(c, FLD(NVC_PRP2), 0);
					pb(c, FLD(NVC_CDW12), 7);
				}
				add(q, cbs, k % nd, c, off, true);
				k++;
			}
		}
		t.run(q, 12);
		for (uint64_t cb : cbs) {
			t.ok(cb);
		}
		t.cmds_done("fn5_pt phase 1");
	}
	// phase 2: PT_N + 4 vendor commands at once on one drive with a long SSD latency: the buffer fills
	{
		std::vector<std::deque<Desc>> q(1);
		std::vector<uint64_t> cbs;
		uint8_t c[64];
		uint32_t n = e.cfg.b.pt_n + 4, pre = (uint32_t)t.busies();
		for (uint32_t k = 0; k < n; k++) {
			mkpt(0xC1, 1, 500 + k, c);
			add(q, cbs, 0, c, 8 * (k % 8), true);
		}
		t.run(q, n);
		for (uint64_t cb : cbs) {
			t.ok(cb);
			t.ck(t.obs[cb].busy == 0 || t.obs[cb].bst == 0, "IO 0x%llx BUSY status 0x%x, want 0 (no PT buffer room)", (unsigned long long)cb,
			     t.obs[cb].bst);
		}
		t.ck(t.busies() > pre, "%u pass-through commands (buffer holds %u) produced no BUSY", n, e.cfg.b.pt_n);
		t.cmds_done("fn5_pt phase 2");
	}
	// phase 3: unreadable command lines: the line itself, and the second line of a straddling command
	{
		std::vector<std::deque<Desc>> q(1);
		std::vector<uint64_t> cbs;
		uint8_t c[64];
		for (uint32_t off : {0u, 40u}) {
			mkpt(0xC1, 1, 900 + off, c);
			uint64_t buf = add(q, cbs, 0, c, off, false);
			e.mem.err_lines.insert((off ? buf + 63 : buf) >> 6);
		}
		t.run(q, 2);
		for (uint64_t cb : cbs) {
			t.bad(cb, (uint16_t)NVME_ST_INVALID_FIELD, 0);
		}
		t.ck(e.mem.n_errs >= 2, "memory errors injected %llu", (unsigned long long)e.mem.n_errs);
		t.cmds_done("fn5_pt phase 3");
	}
	sc.exact[RTL_CNT_BAD] = 2;
	sc.exact[RTL_CNT_BUSY] = t.busies();
	t.min_events("S1", sat_sub(t.total_ios, 2));  // the two unreadable commands never reach the drive
	t.min_events("S3", sat_sub(t.total_ios, 2));
}

static const Scen TABLE[] = {
	{"f1_rw", true, f1_cfg, f1_run, nullptr},
	{"f2_sizes", true, f2s_cfg, f2s_run, nullptr},
	{"f2_bound", false, f2b_cfg, f2b_run, nullptr},
	{"f3_list", false, f3_cfg, f3_run, nullptr},
	{"f4_ops", false, f4_cfg, f4_run, nullptr},
	{"fn5_pt", true, pt_cfg, pt_run, nullptr},
};
static const ScenReg reg(TABLE);

}  // namespace
}  // namespace iau2
