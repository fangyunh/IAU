// sb.h: the tile testbench scoreboard, rules S1-S8 of plan Task 17. It is fed events by the models (what the cores
// wrote and read, what the memory face carried, what the SSD read, completed and was rung) and reports each violation
// as "SB <rule> ..." through Report. It keys IOs by a unique id; a record names its IO by (core, cb_arg, cb_idx), as several IOs of
// a core may share one cb_arg (iau2_abi.h ABORT: "this core's IOs" with that cb_arg; B-040), and slots by the command id the SSD
// reads (cid = slot).
//   S1 exactly once     S2 record content    S3 command content   S4 slot rules
//   S5 ring rules       S6 queue rules       S7 bounds            S8 liveness
// The expected NVMe command of a descriptor comes from encode_cmd(), written from the NVMe specification and D-036,
// not from the RTL or the C model.
#pragma once
#include <deque>
#include <map>
#include <set>
#include <tuple>
#include <unordered_map>

#include "env.h"

namespace iau2 {

class CoreMem;

// The NVMe command a descriptor must become (cid = its slot). pt: the 64-byte pass-through command (PASSTHRU only).
// false: the descriptor makes no command (op 0, a control op or an invalid op).
bool encode_cmd(const Desc &d, const DriveCfg &dc, uint16_t cid, const uint8_t *pt, uint8_t out[64]);
// Status of a descriptor that must be refused as bad (intake checks, D-035, D-037), 0 when none applies.
uint16_t bad_cause(const Desc &d, const std::vector<DriveCfg> &dr, const CoreMem *mem);

class Sb {
public:
	Sb(const Build &b, Report &rep, const std::vector<DriveCfg> &dr, const CoreMem *mem);

	// registration and queue life (the models tell what they did)
	void reg(int core, uint64_t desc_base, uint64_t rec_base);  // registration written: fetch and record state from 0
	void detach_exec(int core);  // the tile executed core's DETACH (its ctl det[core] rose, B-131; wired by the tile tb)
	void detached(int core);     // REGISTERED read 0 after a DETACH: IOs left are orphans
	void queue_created(int q);
	void queue_deleted(int q);  // the SSD dropped the queue's commands (controller reset)
	// core side
	void desc(int core, uint64_t pos, const Desc &d);  // descriptor written at cumulative ring position pos (pads too)
	void doorbell(int core, uint64_t value);
	void record(int core, uint64_t line, int i, const Rec &r, const Rec *x);  // consumed, ring order; x: exception half
	// memory face
	void mem_read(uint64_t line, int tag);
	void mem_answer(uint64_t line, int tag, bool err);
	void mem_write(uint64_t line, const Line &d, uint64_t be);
	// drive face
	void cmd(int q, uint32_t pos, const uint8_t c[64]);  // a command the SSD read at position pos of queue q
	void cqe(int q, uint16_t cid, uint16_t status, uint32_t cdw0, int inj);  // inj: 0 real, 1 stray / duplicate, 2 foreign
	void sq_db(int q, uint32_t tail);
	void cq_db(int q, uint32_t head);
	// end of test
	void drain(bool idle, uint64_t waited, uint64_t bound, uint32_t quarantined);  // S8
	void finish();                                                                    // S1 orphans, missing answers
	// a tile reset (rst_n low, the exit from SHUTDOWN, B-132): every IO ended and released and every answer read before it
	// (else S1); registrations, queues and drive state start again
	void tile_reset();

	// --sbtest (tile_tb): corrupt the first real observed item of rule k at its Sb call site, once: S1 a final record seen twice,
	// S2 a record's cdw0 flipped, S3 / S4 / S5 / S6 / S7 a corrupted copy of the first command / command / record line write /
	// SQ tail / line write passed first, then the real one (a corrupted-only item would cascade into other rules);
	// S8 is the tb's drain call (the idle flag it observes, forced false)

	int sbtest = 0;
	uint64_t finals = 0, busy = 0, bad = 0, notices = 0, cmds = 0, answers = 0;
	size_t live() const { return io.size(); }  // IOs not ended and released

private:
	// Io flags: flag | set at | cleared at | expiry | B-line
	//   at       | cmd() read                              | cqe(), its queue deleted             | -                        | S3, B-096
	//   orphan   | detached()                              | never                                | the IO's release         | D-022, B-131
	//   ptl      | desc() of a PASSTHRU                    | read, BUSY, notice, ABORTED, release | -                        | S7, D-036
	//   reapp    | DRIVE_RETRY_ALL of its drive, any form  | never: it only exempts the first read (idx path) from the S6 order; later
	//            |                                         | reads are resends (holder path, no S6 check); a refused IO resent is new | B-129
	//   adm      | notice, final, ABORTED                  | never                                | the IO's release         | CP-6 counts
	//   gave_up  | GIVEUP written                          | never (its final record follows)     | the IO's release         | B-124
	//   dex      | detach_exec()                           | never: from det the IO only ends, an orphan from detached(); a refused one
	//            |                                         | resent is a new Io (desc())          | the IO's release         | B-098, B-131
	//   ghost    | on_final(keep) of an IO never read      | on_read(), its drive's queues gone   | -                        | B-130, B-132
	//   rs       | RETRY of a slot still ERROR-parked      | on_read(), cqe(), its BUSY, on_final(!keep), queues gone | -    | B-123, B-131
	//   ra       | reset-form RETRY_ALL, its notice unanswered or a GIVEUP not yet final | on_read(), its ABORTED by an ABORT, queues gone
	//            |                                         |                                      | -                        | B-129, B-125, A-19
	//   rs_acc   | detached() (retry_taken() frozen), a notice while rs | a RETRY that sets rs    | read only while rs       | D-042, B-122
	//   rt       | RETRY answering a notice                | its BUSY, the next notice            | -                        | D-042, B-038
	//   rs_ln    | with rt                                 | -                                    | valid while rt           | D-042
	//   dec      | cqe(): retry_taken()                    | overwritten at the next cqe()        | late() reads it only after a completion since the last notice | B-097, B-098
	//   wo       | reset-form RETRY_ALL, ERROR-parked, !retry_taken() | the next notice           | -                        | B-129, B-097
	//   cdone    | cqe()                                   | on_read()                            | -                        | B-096, B-131
	//   qdel     | queue_deleted() of its drive, not at    | on_read()                            | -                        | B-129, B-131
	//   tmo      | TIMEOUT notice                          | never                                | the IO's release         | B-119 (no CP-6 face evidence)
	//   tq       | final record of a timed-out IO never read | on_read(), its cid taken again, queues gone | -                 | A-19, B-125; B-124, B-136: its announced command may still be read (T23)
	//   last_err | notice (ERROR 1, TIMEOUT 0)             | the next notice                      | -                        | B-098
	struct Io {
		Desc d{};
		int core = 0;
		uint64_t pos = 0;  // ring position of its current descriptor
		enum St : uint8_t { PEND, REFUSED, ADMIT, FINAL } st = PEND;
		int cid = -1, q = -1;
		bool at = false;      // a command at the drive: read, no completion since
		bool orphan = false;  // its core detached
		bool ptl = false;     // its pass-through command lines may be read (descriptor pending)
		bool reapp = false;   // re-appended by a drive's reset walk (slot order, not ring order)
		uint32_t ncmd = 0;
		uint32_t notices = 0, timeouts = 0;
		int pend = 0;  // notices the core has not answered
		bool gave_up = false;
		uint16_t gu_st = 0;
		uint32_t gu_cdw0 = 0;
		std::vector<std::pair<uint16_t, uint32_t>> cpl;  // the drive's completions: status (phase clear), cdw0
		bool adm = false;       // admitted: it held a slot
		bool dex = false;       // its core's DETACH executes (det rose): the tile may free its slot without a record (B-098, B-131)
		bool ghost = false;     // ended by a dead GIVEUP_ALL or a SHUTDOWN before its command was read: an announced one may still be
		bool rs = false;        // a RETRY written since its last completion: its resend may still be read (also after a DETACH)
		bool ra = false;        // re-appended by a reset walk with NOTICE kept and OUT set (B-129): that resend may still be read,
		                        // also after its GIVEUP's final record (quarantined, c_guq); an ABORT may end it unannounced (A-19)
		bool rs_acc = false;    // that resend's RETRY known accepted: retry_taken() frozen at detached(), or a notice since (B-122)
		bool rt = false;        // a RETRY answers its last notice, not refused (BUSY)
		uint64_t rs_ln = 0;     // that RETRY's descriptor line (valid while rt)
		bool dec = false;       // at its last completion the RETRY was taken (retry_taken()): an error is an ERROR notice
		bool wo = false;        // ERROR-parked, re-appended by a reset-form RETRY_ALL (B-129: NOTICE kept, OUT set) since its last notice
		bool cdone = false;     // a completion since its last read
		bool qdel = false;      // its drive's queues deleted since its last read
		bool tmo = false;       // a TIMEOUT notice came (its slot may stay out of use past its final record)
		bool tq = false;        // timed out and ended never read: quarantined, an ABORT may end its CANCEL entry without a record (A-19)
		bool last_err = false;  // its last notice is an ERROR (parked: not in any queue until a RETRY)
		uint32_t en = ~0u;      // completions seen at its last ERROR notice
		uint32_t nc = 0;        // completions seen at its last notice (ERROR or TIMEOUT)
		uint64_t seq = 0;       // descriptor sequence number of its current descriptor
	};
	struct Ans {
		int core;
		uint8_t op, cb_idx;
		uint32_t drive;
		bool got;
		uint64_t cb = 0;   // ABORT: the cb_arg to match
		bool att = false;  // its drive attached when sent
		uint32_t cut = 0;  // ABORT: ABORTED records it caused
		bool amb = false;  // ABORT: an ABORTED that another walk may have sent
		int gi = -1;       // DRIVE_GIVEUP_ALL: its entry in gall
	};
	struct Snap {  // at the in-order answer of a descriptor line (CP-6, cp6())
		uint64_t t, mat_c, mat_all;
		std::vector<uint64_t> cqh;  // per drive: CQ head doorbells seen, cumulative over its queues
	};
	struct Gall {  // a DRIVE_GIVEUP_ALL: status, form (F_RESET ABORTED, F_DEAD plain final), seq when its answer was read
		uint16_t st;
		uint8_t form;
		uint64_t end;
	};
	struct DrSt {
		uint64_t down = 0;  // cores whose DRIVE_DOWN went since the drive last ran
		bool del = false;   // a queue deleted since then
		bool amb = false;   // a drive command not ordered with the ones before it: its form is unknown
	};
	static bool is_err(uint16_t st) { return (st & 0x0FFE) != 0; }  // SC or SCT nonzero (B-098)
	static const uint8_t F_RESET = 1, F_DEAD = 2;
	// recw picks no line of a det core from the cycle after det rises, a picked line goes out (iau2_recw.v): writes still in the
	// tile at det are recw's line in progress (2) and the 2-entry mw skid of the tile
	static const uint32_t DET_WRITES = 4;
	static const uint64_t FREE_MARGIN = 16;  // cycles: staging to free (SUP S2 -> S3) and free to visible (B-053), with slack
	struct CoreSt {
		bool on = false, gone = false;
		uint64_t desc_line = 0, rec_line = 0, db = 0, fetch_next = 0, answered = 0, rec_next = 0;
		std::set<uint64_t> ans_ahead;  // answered lines beyond the answered prefix
		bool rec_b = false;            // write A of line rec_next seen
		Line rec_a{};
		uint32_t fetched = 0;  // highest FETCHED count in the record stream
		std::vector<std::pair<uint64_t, Desc>> ring;  // by pos % (2 * DESC_LINES): (pos, descriptor)
		bool det = false;  // its DETACH executed
		uint32_t det_w = 0;  // record line writes still allowed after it (lines recw picked before det, still in the tile)
		std::map<uint64_t, Snap> snap;    // by cumulative descriptor line, from FETCHED on
	};
	struct QSt {
		bool on = false;
		uint32_t tail = 0, head = 0;
		uint64_t ann = 0, rd = 0, cqw = 0, cqh = 0;  // cumulative: announced, read, CQ entries written, CQ head
		int at = 0;                                  // commands at the drive
		std::map<int, uint64_t> last;                // per core: ring position of the last first-time command
	};
	using Key = std::tuple<uint32_t, uint64_t, uint64_t, uint64_t>;  // drive, opc | nsid << 32, cdw10-11, data pointer

	const Build b;
	Report &rep;
	const std::vector<DriveCfg> &dr;
	const CoreMem *mem;
	std::unordered_map<uint64_t, Io> io;  // by IO key (nio at its first descriptor)
	std::map<std::tuple<int, uint64_t, uint32_t>, uint64_t> rk;  // (core, cb_arg, cb_idx) -> key of the IO a record of it names
	uint64_t nio = 0;
	std::unordered_map<uint64_t, Ans> ans;  // control answers by cookie (descriptor buf)
	std::map<Key, std::deque<uint64_t>> idx;  // pending IOs by command key, in ring order
	std::vector<uint64_t> slot;               // cid -> key of the IO holding it, 0 none
	std::vector<CoreSt> cs;
	std::vector<QSt> qs;
	std::map<int, std::pair<int, uint64_t>> tags;      // memory tag -> (core, cumulative descriptor line)
	std::map<uint64_t, int> ptl;                         // pass-through command lines of pending descriptors
	std::map<std::tuple<int, uint32_t, uint64_t>, std::deque<uint64_t>> aborts;  // (core, drive, cb_arg): cookies unanswered
	std::vector<std::deque<Gall>> gall; std::vector<size_t> gbase;  // entries pruned from the front                   // per drive: DRIVE_GIVEUP_ALLs sent
	std::vector<DrSt> ds;
	std::set<uint16_t> shut_st;                             // SHUTDOWN statuses sent
	int drained = -1;                                       // drain(): -1 not run, 0 failed, 1 idle
	uint64_t dseq = 0;                                      // descriptors written
	// CP-6 (cp6()): slots released per core and in all, those with free evidence FREE_MARGIN old, the younger ones
	std::vector<uint64_t> rel_n, mat_n;
	uint64_t rel_all = 0, mat_all = 0;
	std::deque<std::pair<uint64_t, int>> young;  // (release cycle, core)
	std::vector<int64_t> app, strays;            // per drive: appends possible (IO and RETRY descriptors not refused), stray CQEs
	bool life = false;                           // a queue delete or drive command went: CP-6 is no longer checked

	static uint64_t cba(const Io &o) { return gb(o.d.data(), FLD(DESC_CB_ARG)); }
	static std::tuple<int, uint64_t, uint32_t> rkey(const Io &o) { return {o.core, cba(o), (uint32_t)gb(o.d.data(), FLD(DESC_CB_IDX))}; }
	uint64_t find_io(int core, uint64_t cb, uint32_t ix) const;
	bool expect(const Io &o, uint16_t cid, uint8_t out[64]) const;
	Key key_of(uint32_t drive, const uint8_t c[64]) const;
	void index(uint64_t cb, const Io &o);
	void pt_lines(Io &o, bool on);
	bool released(const Io &o) const;
	bool staged_ok(const Io &o) const;
	bool late(const Io &o) const;
	bool retry_taken(const Io &o) const;
	bool freeable(const Io &o) const;
	void try_release(uint64_t cb, bool evid = false);
	void drop_pend_orphans(uint32_t d);
	void bind(uint64_t cb, Io &o, uint32_t cid);
	void on_read(Io &o);
	void on_final(Io &o, bool keep);
	int desc_core(uint64_t line) const;
	int rec_core(uint64_t line) const;
	Snap snapshot(int core);
	void cp6(int core, uint64_t cb, uint64_t p, uint32_t line, uint32_t d);
	uint8_t form_of(int core, uint32_t d);
	void prune_gall(uint32_t d);
	bool gall_ok(uint32_t d, const Io &o, uint16_t st, uint8_t form) const;
	bool answer(int core, const Rec &r);
	void plain(int core, const Rec &r);
	void exc(int core, const Rec &r, const Rec &x);
};

}  // namespace iau2
