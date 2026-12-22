// scen_tk.h: the toolkit of the directed scenarios (plan Task 18): NVMe literals, what a scenario observed and expects (Obs, Exp, F),
// the command-word builders and the tracker Tk (stimulus, observation, expectations). Scenario files (scen_a.cpp, scen_b.cpp, ...)
// include this and register their own table with SCEN_TABLE (scen.h); build.sh compiles every scen*.cpp.
#pragma once
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <tuple>
#include <unordered_map>

#include "scen.h"
#include "verilated.h"

namespace iau2 {

using Cnt = std::map<uint32_t, uint64_t>;

using Cnt = std::map<uint32_t, uint64_t>;

// V5.5 independence: the NVMe codes below are literals from the NVMe base spec 1.4, not read from iau2_layout_gen.h (the RTL's own
// source). The status field is CQE DW3 bits 31:16 as the IAU reports it: DNR (bit 15) | SCT (bits 11:9) | SC << 1 (bit 0 is the
// phase tag, not part of the code). SC values: Fig. "Status Code - Generic Command Status Values" (Invalid Command Opcode 01h,
// Invalid Field in Command 02h, Invalid Namespace or Format 0Bh, Command Abort Requested 07h, Command Sequence Error 0Ch) and the
// Namespace Not Ready 82h of the same table (a retryable BUSY: DNR 0). SGL descriptor identifier byte (base spec section
// "Scatter Gather List", Fig. "SGL Descriptor Type"): type in bits 7:4, so Data Block = 0x00 and Last Segment = 0x30.
inline constexpr uint16_t NVME_ST_INVALID_OPCODE = 0x8000 | 0x01 << 1;
inline constexpr uint16_t NVME_ST_INVALID_FIELD = 0x8000 | 0x02 << 1;
inline constexpr uint16_t NVME_ST_INVALID_NS_FORMAT = 0x8000 | 0x0B << 1;
inline constexpr uint16_t NVME_ST_NS_NOT_READY = 0x82 << 1;
inline constexpr uint32_t NVME_SGL_ID_DATA_BLOCK = 0x00, NVME_SGL_ID_LAST_SEGMENT = 0x30;
inline constexpr uint32_t NVME_SGLT_DATA_BLOCK = NVME_SGL_ID_DATA_BLOCK >> 4, NVME_SGLT_LAST_SEGMENT = NVME_SGL_ID_LAST_SEGMENT >> 4;
inline constexpr uint64_t PAGE = 4096;

// An ERROR or TIMEOUT notice of one IO (exception fields: notices = error and timeout notices so far, this one included).
struct Not {
	uint8_t kind, notices, touts;
	uint16_t st;
	uint32_t cdw0;
	uint64_t cyc;  // cycle the core read it
};

// What a scenario saw of one IO (by cb_arg): its record or exception. A control answer is kept the same way under its cookie.
struct Obs {
	int core = -1;
	bool done = false;  // final record, BAD or ABORTED exception; a BUSY too when the core does not resend
	int busy = 0;
	uint16_t st = 0, bst = 0;
	uint8_t kind = 0, idx = 0, xdrive = 0;
	uint32_t cdw0 = 0;
	uint64_t cyc = 0;       // cycle the core read its last record
	std::vector<Not> nots;  // ERROR / TIMEOUT notices in order
};

// A command the SSD must read: the 64 bytes written from the spec fields; the command id (and, for a page list, PRP2 =
// list window + cid x 4 KiB, D-037) is taken from what the SSD read.
struct Exp {
	uint8_t b[64]{};
	uint32_t drive = 0;
	bool list2 = false, seen = false;
};

struct F {  // the command fields of a scenario's expectation
	uint32_t opc = 0, nsid = 0, sgl_len = 0, sgl_type = 0;
	uint64_t cdw10 = 0, cdw11 = 0, cdw12 = 0, prp1 = 0, prp2 = 0;
	int psdt = 0;
};

Exp mkexp(const F &f, uint32_t drive, bool list2 = false);
uint64_t pages_of(uint64_t buf, uint64_t len);
F rw_exp(uint32_t opc, uint32_t drive, uint64_t lba, uint32_t blocks, uint32_t flags, uint64_t buf, bool &list);
uint64_t rdreg(Env &e, uint32_t addr);  // a register read through the bus
void settle(Env &e, uint64_t n);        // n idle cycles; returns early once an SVA $stop set Verilated::gotFinish()

// Slack added to a tick-window bound (f7_timeout) for what is not the timeout itself: the drive's command read to the sweep's admission
// (fetch about 150 cycles plus memory latency up to 150) and one sweep visit (SWEEP_K x SLOTS, below a tenth of the must tick) and the
// core's record read. A margin of more than 10x those, still far below one tick, so a window off by a tick is caught.
constexpr uint64_t kRecordReadSlack = 5000;
// Register polls in gauge_zero: one counter read costs tens of cycles, so a 500-cycle step keeps the poll traffic low while the
// loop still spans max_cycles in total.
constexpr uint64_t kGaugePollStep = 500;

// NVM Command Set 1.0 figure 18 opcodes
inline constexpr uint32_t NOPC_FLUSH = 0x00, NOPC_WRITE = 0x01, NOPC_READ = 0x02, NOPC_COMPARE = 0x05, NOPC_WZ = 0x08, NOPC_DSM = 0x09,
		      NOPC_VERIFY = 0x0C;

struct Tk {
	Env &e;
	ScenCtx &sc;
	std::unordered_map<uint64_t, Obs> obs;
	using Key = std::tuple<uint64_t, uint64_t, uint64_t>;
	std::map<Key, std::deque<Exp>> want;
	uint64_t n_cmds = 0, n_want = 0, ndone = 0, seq = 0, nchk = 0, total_ios = 0;
	std::vector<uint64_t> outst;
	std::map<uint64_t, std::vector<std::pair<uint16_t, uint32_t>>> cqes;  // by command key (cdw10-11): the (status, cdw0) of each CQE the drive wrote
	std::map<uint32_t, uint64_t> ckey;                                     // (queue << 16 | cid) -> key of the last command read with it

	Tk(Env &e_, ScenCtx &sc_, bool track = true) : e(e_), sc(sc_), outst(e_.cores.size())
	{
		// track = false: the cores run their own random workload (wrap, backpressure): no expectations, only waiting
		for (size_t c = 0; c < e.cores.size() && track; c++) {
			e.cores[c]->on_rec = [this, c](const Rec &r, const Rec *x) { rec((int)c, r, x); };
		}
		if (track) {
			e.ssd.on_cmd = [this](int q, uint32_t, const uint8_t *cm) { cmd(q, cm); };
			e.ssd.on_cqe = [this](int q, uint16_t cid, uint16_t st, uint32_t cdw0, int inj) {
				auto k = ckey.find((uint32_t)q << 16 | cid);
				if (inj == 0 && k != ckey.end()) {
					cqes[k->second].push_back({st, cdw0});
				}
			};
		}
		wait_active();
	}
	~Tk()
	{
		for (auto &c : e.cores) {
			c->on_rec = nullptr;
		}
		e.ssd.on_cmd = nullptr;
		e.ssd.on_cqe = nullptr;
	}

	void ck(bool c, const char *fmt, ...) __attribute__((format(printf, 3, 4)))
	{
		nchk++;
		if (c) {
			return;
		}
		char buf[300];
		va_list ap;
		va_start(ap, fmt);
		vsnprintf(buf, sizeof(buf), fmt, ap);
		va_end(ap);
		e.rep.fail("SCEN", "%s", buf);
	}

	void finish(Obs &o)
	{
		if (!o.done) {
			o.done = true;
			ndone++;
			if (o.core >= 0 && outst[o.core]) {
				outst[o.core]--;
			}
		}
	}

	void rec(int core, const Rec &r, const Rec *x)
	{
		uint64_t cb = gb(r.data(), FLD(REC_CB_ARG));
		Obs &o = obs[cb];
		o.core = core;
		uint16_t st = (uint16_t)gb(r.data(), FLD(REC_STATUS));
		o.idx = (uint8_t)gb(r.data(), FLD(REC_CB_IDX));
		uint32_t kind = x ? (uint32_t)gb(x->data(), FLD(EXC_KIND)) : 0;
		if (kind == RTL_X_BUSY) {
			o.busy++;
			o.bst = st;
			o.xdrive = (uint8_t)gb(x->data(), FLD(EXC_DRIVE));
			if (!e.cores[core]->cfg.react) {
				o.kind = RTL_X_BUSY;
				finish(o);
			}
			return;
		}
		if (kind == RTL_X_ERROR || kind == RTL_X_TIMEOUT) {
			o.nots.push_back({(uint8_t)kind, (uint8_t)gb(x->data(), FLD(EXC_NOTICES)), (uint8_t)gb(x->data(), FLD(EXC_TIMEOUTS)), st,
					  (uint32_t)gb(r.data(), FLD(REC_CDW0)), e.now});
			return;
		}
		o.cyc = e.now;
		if (cb >> 56 == 0xC0) {  // a control answer (Core::send_ctl cookie), not an IO
			o.st = st;
			o.cdw0 = (uint32_t)gb(r.data(), FLD(REC_CDW0));
			o.done = true;
			return;
		}
		o.st = st;
		o.cdw0 = (uint32_t)gb(r.data(), FLD(REC_CDW0));
		o.kind = (uint8_t)kind;
		if (x) {
			o.xdrive = (uint8_t)gb(x->data(), FLD(EXC_DRIVE));
		}
		finish(o);
	}

	void expect_cmd(const Exp &x)
	{
		uint8_t *b = const_cast<uint8_t *>(x.b);
		want[Key{gb(b, FLD(NVC_OPC)) | gb(b, FLD(NVC_NSID)) << 32, gb(b, FLD(NVC_CDW10)) | gb(b, FLD(NVC_CDW11)) << 32,
			 gb(b, FLD(NVC_PRP1))}]
			.push_back(x);
		n_want++;
	}

	void cmd(int q, const uint8_t *c)
	{
		n_cmds++;
		ckey[(uint32_t)q << 16 | (uint32_t)gb(c, FLD(NVC_CID))] = gb(c, FLD(NVC_CDW10)) | gb(c, FLD(NVC_CDW11)) << 32;
		Key k{gb(c, FLD(NVC_OPC)) | gb(c, FLD(NVC_NSID)) << 32, gb(c, FLD(NVC_CDW10)) | gb(c, FLD(NVC_CDW11)) << 32, gb(c, FLD(NVC_PRP1))};
		auto it = want.find(k);
		if (it == want.end() || it->second.empty()) {
			ck(false, "unexpected command on queue %d: opcode 0x%x nsid %u cdw10-11 0x%llx prp1 0x%llx", q,
			   (unsigned)gb(c, FLD(NVC_OPC)), (unsigned)gb(c, FLD(NVC_NSID)), (unsigned long long)std::get<1>(k),
			   (unsigned long long)std::get<2>(k));
			return;
		}
		Exp x = it->second.front();
		it->second.pop_front();
		uint16_t cid = (uint16_t)gb(c, FLD(NVC_CID));
		uint8_t w[64];
		memcpy(w, x.b, 64);
		pb(w, FLD(NVC_CID), cid);
		if (x.list2) {
			pb(w, FLD(NVC_PRP2), RTL_WIN_LIST + (uint64_t)cid * PAGE);
		}
		int bad = -1;
		for (int i = 0; i < 64 && bad < 0; i++) {
			bad = w[i] != c[i] ? i : -1;
		}
		ck(bad < 0, "command on queue %d (opcode 0x%x cdw10 0x%llx) differs at byte %d: want 0x%02x got 0x%02x", q,
		   (unsigned)gb(c, FLD(NVC_OPC)), (unsigned long long)std::get<1>(k), bad, bad < 0 ? 0 : w[bad], bad < 0 ? 0 : c[bad]);
		ck(cid < e.cfg.b.slots, "command id %u is no slot", cid);
		ck((uint32_t)q / e.cfg.b.qpd == x.drive, "command for drive %u read from queue %d of drive %u", x.drive, q,
		   (unsigned)q / e.cfg.b.qpd);
		ck(gb(c, FLD(NVC_FUSE)) == 0, "fuse bits set");
	}

	void wait_active()
	{
		size_t stuck = SIZE_MAX;
		bool ok = e.run_until(
			[&] {
				for (size_t i = 0; i < e.cores.size() && i < e.cfg.cores_started; i++) {
					if (e.cores[i]->st == Core::PROBE) {
						stuck = i;
						return false;
					}
				}
				return true;
			},
			e.cfg.max_cycles);
		ck(ok, "core %zu did not leave the probe state within %llu cycles", stuck, (unsigned long long)e.cfg.max_cycles);
	}

	// The scenario's minimum event count for a scoreboard rule. A zero minimum would pass a run that checked nothing, so it fails here.
	void min_events(const char *rule, uint64_t n)
	{
		ck(n > 0, "scenario minimum for rule %s is 0: the run would pass without checking anything", rule);
		sc.mins[rule] = n;
	}

	// ---- stimulus
	uint64_t scr(int core, uint64_t s) const
	{
		return amap::CORE_BASE + (uint64_t)core * amap::CORE_STRIDE + amap::SCR_OFF + (s % amap::SCR_PAGES) * PAGE;
	}
	uint64_t dbuf(int core, uint64_t s) const { return amap::DATA_BASE + ((uint64_t)core << 36) + ((s % 1024) << 22); }

	Desc io(int core, uint32_t op, uint32_t flags, uint32_t drive, uint32_t blocks, uint64_t lba, uint64_t buf,
		uint32_t nent, uint64_t &cb, uint32_t count_override = ~0u)
	{
		uint64_t s = ++seq;
		cb = (uint64_t)(core + 1) << 48 | s;
		obs[cb].core = core;
		total_ios++;
		return mk_desc(op, flags, drive, count_override != ~0u ? count_override : blocks - 1, (uint32_t)(s & 0xFF), nent, lba, buf, cb);
	}

	// SGL Data Block descriptors over len bytes at buf in core scratch (NVMe base 4.4.3), the drive reads them itself (D-036)
	uint64_t sgl(int core, uint64_t s, uint64_t buf, uint64_t len, uint32_t ne)
	{
		uint64_t a = scr(core, s);
		for (uint32_t i = 0; i < ne; i++) {
			uint8_t d[16] = {};
			pb(d, 0, 64, buf + (len / ne) * i);
			pb(d, SGLD_LEN_LSB, RTL_NVC_SGL_LEN_W, len / ne + (i + 1 == ne ? len % ne : 0));
			pb(d, SGLD_TYPE_LSB, RTL_NVC_SGL_TYPE_W, NVME_SGLT_DATA_BLOCK);
			e.mem.wr(a + 16 * i, d, 16);
		}
		return a;
	}

	// descriptors per core, sent at most depth in flight per core, until every one of them has its end record
	void run(std::vector<std::deque<Desc>> q, uint32_t depth, uint64_t cap = 0)  // cap 0: the run's --max-cycles (per scenario default in its config())
	{
		uint64_t total = 0, base = ndone, t0 = e.now;
		if (cap == 0) {
			cap = e.cfg.max_cycles;
		}
		for (auto &d : q) {
			total += d.size();
		}
		while (ndone - base < total) {
			if (e.now - t0 > cap) {
				ck(false, "%llu of %llu IOs ended after %llu cycles", (unsigned long long)(ndone - base),
				   (unsigned long long)total, (unsigned long long)cap);
				return;
			}
			for (size_t c = 0; c < q.size(); c++) {
				uint64_t lim = std::min<uint64_t>(depth, e.cores[c]->cfg.max_inflight);
				while (!q[c].empty() && outst[c] < lim && e.cores[c]->put(q[c].front(), e.now)) {
					outst[c]++;
					q[c].pop_front();
				}
			}
			e.step();
			if (Verilated::gotFinish()) {
				return;
			}
		}
	}

	void ok(uint64_t cb)  // a successful final record
	{
		const Obs &o = obs[cb];
		ck(o.done && o.kind == 0 && o.st == 0, "IO 0x%llx: done %d kind %u status 0x%x, want a final record with status 0",
		   (unsigned long long)cb, o.done, o.kind, o.st);
	}
	void bad(uint64_t cb, uint16_t st, uint32_t drive)  // a bad-descriptor refusal (B-030: cb_idx, drive echoed)
	{
		const Obs &o = obs[cb];
		ck(o.done && o.kind == RTL_X_BAD_DESC && o.st == st, "IO 0x%llx: done %d kind %u status 0x%x, want BAD_DESC status 0x%x",
		   (unsigned long long)cb, o.done, o.kind, o.st, st);
		ck(o.idx == (cb & 0xFF) && o.xdrive == drive, "IO 0x%llx: BAD echoes cb_idx %u drive %u, want %u %u", (unsigned long long)cb,
		   o.idx, o.xdrive, (unsigned)(cb & 0xFF), drive);
	}
	uint64_t busies() const
	{
		uint64_t n = 0;
		for (auto &kv : obs) {
			n += kv.second.busy;
		}
		return n;
	}

	void cmds_done(const char *what)  // every expected command was read exactly once and no other
	{
		ck(total_ios > 0, "%s: the scenario issued no IO", what);
		uint64_t unseen = 0;
		for (auto &kv : want) {
			unseen += kv.second.size();
		}
		ck(unseen == 0, "%s: %llu expected commands never read", what, (unsigned long long)unseen);
		ck(n_cmds == n_want, "%s: the drives read %llu commands, expected %llu", what, (unsigned long long)n_cmds,
		   (unsigned long long)n_want);
	}
};

// ---- helpers of the exception and drive-control scenarios (scen_c.cpp)
// NVMe base 1.4 generic status codes as the IAU reports them (DNR bit 15, SC << 1): Command Abort Requested 07h, Command Aborted
// due to SQ Deletion 08h, Command Sequence Error 0Ch, Data Transfer Error 04h (not retryable by SPDK's rule).
constexpr uint16_t ST_ABORT_REQ = 0x8000 | 0x07 << 1, ST_SQ_DEL = 0x8000 | 0x08 << 1, ST_SEQ_ERR = 0x8000 | 0x0C << 1, ST_DATA_XFER = 0x04 << 1;

struct H {  // scenario helpers over the toolkit
	Env &e;
	Tk &t;
	bool down = false;  // f9_queue_delete: drive 0 is down
	H(Env &e_, Tk &t_) : e(e_), t(t_)
	{
		t.ck(ST_ABORT_REQ == RTL_STATUS_ABORTED_BY_REQUEST && ST_SEQ_ERR == RTL_STATUS_COMMAND_SEQUENCE_ERROR, "status literals differ from the layout");
	}
	struct Io {
		uint64_t cb, key;
		uint32_t drive;
		Desc d;
	};
	uint32_t qpd() const { return e.cfg.b.qpd; }
	uint32_t cap(uint32_t n) const { return e.cfg.b.is_must_size() ? n : std::min<uint32_t>(n, 2); }  // the small build has 4 slots and 8 record lines
	bool wait(const std::function<bool()> &f, const char *what, uint64_t cap = 0)
	{
		bool ok = e.run_until(f, cap ? cap : e.cfg.max_cycles);
		t.ck(ok, "timed out waiting for %s (cycle %llu)", what, (unsigned long long)e.now);
		return ok;
	}
	// a read or write IO of `blocks` 512 B blocks; ncmd = how many times the drive must read its command; hold = the drive withholds it
	Io mk(int core, uint32_t drive, bool hold = false, int ncmd = 1, uint32_t blocks = 8, uint32_t op = RTL_OP_READ)
	{
		uint64_t s = t.seq + 1, lba = s << 12, buf = t.dbuf(core, s), cb;
		Desc d = t.io(core, op, 0, drive, blocks, lba, buf, 0, cb);
		bool l;
		F f = rw_exp(op == RTL_OP_READ ? NOPC_READ : NOPC_WRITE, drive, lba, blocks, 0, buf, l);
		for (int i = 0; i < ncmd; i++) {
			t.expect_cmd(mkexp(f, drive, l));
		}
		if (hold) {
			e.ssd.plan[lba].hold = true;  // the command key is cdw10 | cdw11 << 32 = lba
		}
		return {cb, lba, drive, d};
	}
	void put(int core, const Desc &d)
	{
		Core &k = *e.cores[core];
		for (uint64_t n = 0; !k.put(d, e.now); n++) {
			k.ring(e.now);
			e.step();
			if (Verilated::gotFinish() || n > e.cfg.max_cycles) {
				t.ck(false, "no descriptor ring room");
				return;
			}
		}
	}
	// an IO whose first nerr attempts complete with status errst (Fault), read ncmd times in all, put on its core's ring
	Io err_io(int core, uint32_t drive, int ncmd, uint16_t errst = NVME_ST_NS_NOT_READY, uint32_t nerr = 1)
	{
		Io x = mk(core, drive, false, ncmd);
		Fault f;
		f.nerr = nerr;
		f.errst = errst;
		e.ssd.plan[x.key] = f;
		put(core, x.d);
		return x;
	}
	std::vector<Io> burst(int core, uint32_t drive, uint32_t n, bool hold = false, int ncmd = 1)
	{
		std::vector<Io> v;
		for (uint32_t i = 0; i < n; i++) {
			v.push_back(mk(core, drive, hold, ncmd));
			put(core, v.back().d);
		}
		e.cores[core]->ring(e.now);
		return v;
	}
	// done only ever turns true, so a cursor over the same vector (same data, size and end cbs) resumes where the last call stopped;
	// find() never inserts an empty Obs
	const Io *ad_p = nullptr;
	size_t ad_n = 0, ad_i = 0;
	uint64_t ad_f = 0, ad_l = 0;
	bool all_done(const std::vector<Io> &v)
	{
		if (v.empty()) {
			return true;
		}
		if (t.ndone < v.size()) {
			return false;
		}
		if (ad_p != v.data() || ad_n != v.size() || ad_f != v.front().cb || ad_l != v.back().cb) {
			ad_p = v.data(), ad_n = v.size(), ad_f = v.front().cb, ad_l = v.back().cb, ad_i = 0;
		}
		for (; ad_i < v.size(); ad_i++) {
			auto it = t.obs.find(v[ad_i].cb);
			if (it == t.obs.end() || !it->second.done) {
				return false;
			}
		}
		return true;
	}
	void wait_done(const std::vector<Io> &v, const char *what, uint64_t cap = 0)
	{
		wait([&] { return all_done(v); }, what, cap);
	}
	void wait_ok(const std::vector<Io> &v, const char *what, uint64_t cap = 0)  // every IO of v ends with a final record, status 0
	{
		wait_done(v, what, cap);
		for (const Io &x : v) {
			t.ok(x.cb);
		}
	}
	// a control descriptor; the cookie it is answered under
	uint64_t ctl(int core, uint8_t op, uint32_t drive, uint64_t arg = 0, uint16_t status = 0)
	{
		Core &k = *e.cores[core];
		k.ctl.push_back({e.now, op, drive, arg, status});
		return 0xC0ull << 56 | (uint64_t)core << 32 | (k.ctl.size() - 1);
	}
	Obs ans(uint64_t ck, uint16_t st, const char *what, uint64_t cap = 0)
	{
		wait([&] { return t.obs[ck].done; }, what, cap);
		Obs o = t.obs[ck];
		t.ck(o.done && o.st == st, "%s: answer status 0x%x, want 0x%x", what, o.st, st);
		return o;
	}
	uint64_t cnt(uint32_t k) { return rdreg(e, RTL_REG_CNT_BASE + k * RTL_REG_CNT_STRIDE); }
	uint64_t att(uint32_t d) { return rdreg(e, RTL_REG_DRV_BASE + d * RTL_REG_DRV_STRIDE + RTL_REG_DRV_ATTACH); }
	static uint64_t att_want(uint32_t gate, uint32_t up) { return (uint64_t)gate << RTL_DATT_GATE_LSB | (uint64_t)up << RTL_DATT_UP_LSB | 1; }
	static uint32_t qreg(uint32_t q) { return RTL_REG_Q_BASE + q * RTL_REG_Q_STRIDE; }
	// every queue of drive d: e.dr[d].queues of them (qpd() in every scenario; the replay's ATTACH sets fewer); static for
	// replay.cpp, which has no Tk
	static void qdel(Env &e, uint32_t d)  // the driver's STATE := 0 of every queue of d (D-043: before the SSD deletes them)
	{
		for (uint32_t y = 0; y < e.dr[d].queues; y++) {
			e.bus.write(qreg(d * e.cfg.b.qpd + y) + RTL_REG_Q_STATE, 0);
		}
	}
	static void ssd_del(Env &e, uint32_t d)
	{
		for (uint32_t y = 0; y < e.dr[d].queues; y++) {
			e.ssd.destroy((int)(d * e.cfg.b.qpd + y));
		}
	}
	static void qcre(Env &e, uint32_t d)  // queues created again at the SSD, then STATE := 1 (D-039)
	{
		for (uint32_t y = 0; y < e.dr[d].queues; y++) {
			e.ssd.create((int)(d * e.cfg.b.qpd + y));
			e.bus.write(qreg(d * e.cfg.b.qpd + y) + RTL_REG_Q_STATE, 1);
		}
	}
	void qdel(uint32_t d) { qdel(e, d); }
	void ssd_del(uint32_t d) { ssd_del(e, d); }
	void qcre(uint32_t d) { qcre(e, d); }
	void recreate(uint32_t d)  // the driver deletes and creates every queue of d (qdel, ssd_del, qcre)
	{
		qdel(d);
		ssd_del(d);
		qcre(d);
	}
	Obs down_recreate(int core, uint32_t d, const char *what)  // DRIVE_DOWN of d answered status 0, then recreate(d); its answer
	{
		Obs o = ans(ctl(core, RTL_OP_DRIVE_DOWN, d), 0, what);
		recreate(d);
		return o;
	}
	std::vector<uint32_t> tails(uint32_t d) const  // the SSD's SQ tails of d's queues
	{
		std::vector<uint32_t> v(qpd());
		for (uint32_t y = 0; y < qpd(); y++) {
			v[y] = e.ssd.tail((int)(d * qpd() + y));
		}
		return v;
	}
	uint32_t appended_since(uint32_t d, const std::vector<uint32_t> &tl0) const  // SQ entries announced on d's queues since tails(d) = tl0
	{
		uint32_t s = 0;
		for (uint32_t y = 0; y < qpd(); y++) {
			s += (e.ssd.tail((int)(d * qpd() + y)) + e.cfg.b.pos - tl0[y]) % e.cfg.b.pos;
		}
		return s;
	}
	// an IO the drive cannot take: BUSY Namespace Not Ready n times (the core resends), then its core detaches (the IO never ends)
	void busy_probe(int core, uint32_t drive, uint32_t n, const char *what)
	{
		Io x = mk(core, drive, false, 0);
		put(core, x.d);
		e.cores[core]->ring(e.now);
		wait([&] { return t.obs[x.cb].busy >= (int)n; }, what);
		Obs o = t.obs[x.cb];
		t.ck(o.bst == NVME_ST_NS_NOT_READY && !o.done && o.idx == (x.cb & 0xFF) && o.xdrive == drive, "%s: BUSY status 0x%x (want 0x%x), cb_idx %u drive %u", what, o.bst,
		     (unsigned)NVME_ST_NS_NOT_READY, o.idx, o.xdrive);
		ctl(core, RTL_OP_DETACH, 0);
		wait([&] { return e.cores[core]->st == Core::DETACHED; }, "the probe core to detach");
	}
	void att_is(uint32_t d, uint32_t gate, uint32_t up, const char *what)  // the drive's ATTACH register reads {gate, up, attached} (design 2)
	{
		uint64_t a = 0;
		for (int i = 0; i < 200 && !Verilated::gotFinish(); i++) {
			a = att(d);
			if (a == att_want(gate, up)) {
				break;
			}
			settle(e, 50);
		}
		t.ck(a == att_want(gate, up), "%s: drive %u ATTACH register 0x%llx, want 0x%llx", what, d, (unsigned long long)a, (unsigned long long)att_want(gate, up));
	}
	void gauge_zero(const char *what)  // the quarantine gauge (counter 5) falls to 0
	{
		uint64_t v = 1;
		for (uint64_t i = 0; i < e.cfg.max_cycles / kGaugePollStep && v != 0 && !Verilated::gotFinish(); i++) {
			v = cnt(RTL_CNT_QUARANTINED);
			if (v) {
				settle(e, kGaugePollStep);
			}
		}
		t.ck(v == 0, "%s: quarantined gauge still %llu", what, (unsigned long long)v);
	}
};

// A scenario's window evidence: while alive, f sees the RTL probes of every cycle (Env::on_step, before the clock edge).
struct OnStep {
	Env &e;
	OnStep(Env &e_, std::function<void(const Probe &)> f) : e(e_)
	{
		e.on_step = [this, f] { f(e.probe()); };
	}
	~OnStep() { e.on_step = nullptr; }
};

// The small build (4 slots, 1 drive of 2 queues of 4 positions, a watchdog tick below one IO) cannot hold the situation some
// scenarios build: they run 2 plain IOs there instead and say so.
inline bool must_only(Env &e, Tk &t, H &h, const char *name, const char *why)
{
	if (e.cfg.b.is_must_size()) {
		return false;
	}
	printf("%s: must build only (%s): 2 plain IOs here\n", name, why);
	std::vector<H::Io> v = h.burst(0, 0, 2);
	h.wait_done(v, "the plain IOs");
	for (const H::Io &x : v) {
		t.ok(x.cb);
	}
	t.cmds_done(name);
	t.min_events("S1", 2);
	t.min_events("S3", 2);
	return true;
}

inline uint32_t nd_of(const TbCfg &c, uint32_t want) { return std::min(want, c.b.ndrive()); }
// The usual scenario setup: at most nc cores and nd drives, as far as the build has them.
inline void cfg_cores(TbCfg &c, uint32_t nc, uint32_t nd)
{
	c.ncores = std::min(nc, c.b.cores);
	c.ndrives = nd_of(c, nd);
}
// Differences of event counts: a wrap would turn into a huge minimum, so it gives 0 (which min_events rejects).
inline uint64_t sat_sub(uint64_t a, uint64_t b) { return a > b ? a - b : 0; }

}  // namespace iau2
