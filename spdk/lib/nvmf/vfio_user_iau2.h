/* SPDX-License-Identifier: BSD-3-Clause
 * IAU2 engine glue: the loops that run the model core (vfio_user_iau2_core.h) against the cores' rings, spec 3a (fetch:
 * up to 4 lines per core per pass, round robin over cores with unfetched lines) and 3f. Pure C, no SPDK runtime: the
 * target (vfio_user.c, IAU_UNCORE_MODE=7) fills the hooks; tests/realcore/test_iau2_glue.c runs it against a fake.
 *
 * Threads. One engine thread runs every pass, or each pass has its own thread: 2 roles, the submit pass and the
 * completion pass; 3 roles (cfg.r_thread, Task 14d step 2), the submit pass, the finisher's pass and the record writer's.
 * The submit pass (registration scan, fetch, intake, requeue, announce) touches only the model's submit half and `sub`;
 * the completion pass (control, watchdog, finisher, CQ head doorbells, and with 2 roles the record lines) only the
 * completion half and `cpl`; the writer's pass (record lines) only the model's record writer state and `wr`. They meet
 * through the model (acquire / release) and through `active` and each core's `rec` (release by the submit pass, acquire
 * by the others).
 * Instances (Task 14d step 4, testbed only: the IAU is one tile): m glues, each with its own model and engine threads,
 * instance i serving the cores n = i and the drives d = i (mod m); they share no written word (each has its own page
 * views; a block is written only by its core's instance). iau2_glue_call_inst routes the target's requests.
 *
 * Registration (iau2_abi.h). Pages are the target's views of the IAU2 page (BAR0 0x6000) of each endpoint
 * (iau2_glue_add_page: before the engines start or from the submit thread, e.g. its refresh hook); block n of a page
 * is core n. The submit pass checks a block when its REGISTERED word turns nonzero: core id field = n < cfg.cores,
 * ring sizes IAU2_DESC_LINES and IAU2_REC_LINES, nonzero 64-byte aligned ring addresses, and core n not registered
 * through any page. A bad block is refused (logged, counted, never mapped) until its REGISTERED word reads 0 again;
 * a good one has its two rings mapped once, through the page's endpoint (hook map; IAU2_MAP_AGAIN: not now, the
 * next scan tries again). The doorbell word counts the
 * descriptors written since registration and is even: the host pads a half line with an empty descriptor first.
 * DETACH: the core's fetch stops at that descriptor; once the model has executed it the glue forgets the rings and
 * stores 0 in REGISTERED (the host waits for that 0 before it frees the rings or registers again).
 * Drop (the host's memory goes away without a DETACH, Task 9): iau2_glue_call(DROP) forgets the rings of the cores it
 * names before it returns (no engine touches them afterwards), then the model treats the core as detached (a DETACH
 * is injected: orphans free silently) and, if the block still names those rings, the glue stores 0 in REGISTERED and
 * the block can register again. A block whose ring fields change while its core is registered (rewritten without
 * storing 0 first) drops that core and stays refused until REGISTERED reads 0. A registration refused only because
 * its core was registered elsewhere is checked again once that core is free.
 * Pages are slots: iau2_glue_remove_page() retires one (no scan from then on) and frees the slot once no core
 * registered there is left; the target names a page by an id of its own (page_ctx), never by an endpoint pointer.
 *
 * Requests (iau2_glue_call): one requester at a time (the caller serialises) posts a request, the submit pass executes
 * it at its start and answers; the call then waits until every engine thread has left the pass it was in (an epoch
 * per engine thread: odd while in a pass). So after the call no engine uses what the request took away: ring
 * pointers (DROP), the drive's doorbells (DOWN: nothing announced, no CQ head doorbell). With no
 * engine running (engines = 0) the caller executes the request itself.
 */
#ifndef SPDK_VFIO_USER_IAU2_H
#define SPDK_VFIO_USER_IAU2_H

#include "vfio_user_iau2_core.h"

#define IAU2_GLUE_ENGINES   3	/* engine threads per model instance: one runs every pass, or one each */
#define IAU2_GLUE_MAX_PAGES 64	/* endpoints (drives) whose IAU2 page is scanned */
#define IAU2_GLUE_SUBMIT    1u	/* iau2_glue_run passes */
#define IAU2_GLUE_COMPLETE  2u
#define IAU2_GLUE_WRITE     4u	/* 3 roles only: the record writer's */

struct iau2_glue_hooks {
	void *ctx;
	uint64_t (*now_ns)(void *ctx);	/* monotonic clock in ns (the target: rdtsc) */
	/* the core's ring [addr, addr + len) mapped through the endpoint of the page it registered on; NULL: refused;
	 * IAU2_MAP_AGAIN: not now (a lock the hook must not wait for), the next scan tries again */
	void *(*map)(void *ctx, void *page_ctx, uint64_t addr, size_t len, int write);
	void (*refresh)(void *ctx);	/* optional, submit pass, every scan: add the pages of new endpoints */
	/* optional (tests): a queue's SQ tail doorbell (submit pass), a queue's CQ head doorbell (completion pass) */
	void (*sq_tail)(void *ctx, unsigned queue, unsigned tail);
	void (*cq_head)(void *ctx, unsigned queue, unsigned head);
	void (*log)(void *ctx, int err, const char *msg);	/* optional */
	void (*line)(void *ctx, unsigned core, const uint8_t *line);	/* optional (tests): a record line, before its store */
};

#define IAU2_MAP_AGAIN ((void *)1)

/* iau2_glue_call requests. DROP: the cores registered on the page whose page_ctx is `ctx` (NULL: none) and the cores
 * with a ring overlapping the mapped range [lo, hi) (lo < hi; else no range); rc = cores dropped. ATTACH: queue
 * `queue` (0 .. dc.queues - 1) of drive `drive` is bound, with dc (0, -EEXIST when the drive is attached with another
 * configuration, -EINVAL): the drive is attached at its first ATTACH and comes up once every one of its queues is
 * bound (gate NEW, then RUN); after a DOWN, once every queue is bound again its queue set is fresh (gate FRESH: the
 * drive stays down until a DRIVE_RETRY_ALL / GIVEUP_ALL resets them). DOWN: a queue of drive `drive` is unbound: busy
 * at intake, nothing more announced, no CQ head doorbell, no re-append (gate DOWN; the intake half of DRIVE_DOWN, no
 * walk; 0 or -EINVAL when not attached). After the call no engine writes that drive's doorbells. */
enum { IAU2_GR_DROP = 1, IAU2_GR_ATTACH, IAU2_GR_DOWN };
struct iau2_glue_req {
	uint32_t kind, drive, queue;
	void *ctx;
	uint64_t lo, hi;
	struct iau2_drive_cfg dc;
	int rc;
};

struct iau2_glue_core {
	/* submit pass */
	volatile uint8_t *reg;		/* the registration block */
	const uint8_t *desc;		/* descriptor ring, IAU2_DESC_LINES x 64 B */
	uint32_t fetched;		/* lines fetched (cumulative, mod 2^32) */
	uint64_t db;			/* the doorbell as last read */
	uint32_t detach_ctl;		/* DETACHING: done once the model's ctl_taken reaches it */
	uint8_t half;			/* descriptors of line `fetched` already taken: a stop resumes there */
	uint8_t state;			/* IAU2_GC_* */
	uint8_t page;			/* the page it registered on */
	uint8_t bad_db;			/* doorbell outside [fetched, fetched + ring]: logged once, core stalled */
	uint8_t dropped;		/* its rings were dropped (DROP or a rewritten block) */
	uint64_t da, ra;		/* the ring addresses it registered with (block fields) */
	uintptr_t dva, rva;		/* and their mappings */
	/* release by the submit pass, acquire (seq_cst) by the completion pass; a line apart from the fields above, which
	 * the submit pass writes every pass (Task 14c: the completion pass reads rec per record line) */
	uint8_t *rec __attribute__((aligned(64)));	/* record ring, IAU2_REC_LINES x 64 B; NULL once dropped */
	void *ctx;			/* page_ctx while registered (other threads: hook host_ptr) */
};
/* DROPPED: rings forgotten, the DETACH not yet taken by the model (the control queue was full) */
enum { IAU2_GC_FREE, IAU2_GC_ACTIVE, IAU2_GC_DETACHING, IAU2_GC_DROPPED };

struct iau2_glue_busy {
	uint64_t start, end;		/* first pass began, last pass ended (ns) */
	uint64_t busy;			/* ns in passes that did work */
	uint64_t passes;
	uint64_t work_passes;		/* of those, passes that did work */
	uint64_t empty_min;		/* the shortest pass without work (ns), UINT64_MAX before one */
	uint32_t epoch;			/* odd while the engine thread is in a pass (iau2_glue_call) */
} __attribute__((aligned(64)));	/* one line per engine thread (each writes its own every pass) */

struct iau2_glue {
	struct iau2 a;
	struct iau2_glue_hooks h;
	uint64_t scan_ns, scan_last;	/* registration scan interval */
	uint32_t n_pages;
	uint32_t rr;			/* round robin start */
	uint32_t live;			/* submit pass: cores not IAU2_GC_FREE (bit n), the ones its pass visits */
	/* cores with mapped rings (bit n), release / acquire; not in the line of rr, which the submit pass writes every
	 * pass, since the completion pass reads it every pass */
	uint32_t active __attribute__((aligned(64)));
	/* Task 14d step 4: this glue is model instance inst of ninst (iau2_glue_init: 0 of 1; set before the engines
	 * start): its passes scan only the registration blocks n = inst (mod ninst) and walk only the drives d = inst
	 * (mod ninst). Read-only, in the line of active (both passes read it, neither writes it per pass) */
	uint8_t inst, ninst;
	/* PF-1 testbed (IAU2_CLDEMOTE, set before the engines start): CLDEMOTE each record line after storing it, so it
	 * leaves the engine core's private cache for the shared L3 (spec 3d "lands in the shared cache"); a NOP on CPUs
	 * without CLDEMOTE. Read-only, in the line of active */
	uint8_t cldemote;
	struct {
		volatile uint8_t *base;	/* page view: block n at base + n x IAU2_REG_STRIDE */
		void *ctx;		/* hook map's page_ctx */
		uint32_t seen;		/* blocks taken (accepted or refused) while REGISTERED is nonzero */
		uint32_t busy_ref;	/* of those, refused only because the core was registered: checked again when free */
		uint8_t live, dead;	/* slot in use; retired (not scanned, freed once no core is left) */
	} page[IAU2_GLUE_MAX_PAGES];
	struct iau2_glue_core core[IAU2_REG_MAX_CORES];
	uint8_t bound[IAU2_MAX_DRIVES];	/* submit pass: the drive's queues bound (bit i) since its last DOWN */
	struct iau2_glue_req req;	/* the requester's, until req_seq; the submit pass's, until req_done */
	uint32_t req_seq, req_done;
	struct {
		uint64_t fetched_lines, admitted, busy_recs, bad, cmds, refused;
	} sub __attribute__((aligned(64)));
	struct {
		uint64_t cpls;
		/* the watchdog (iau2_glue_watchdog): next sweep due, next tick, sweep interval; its last call stopped early */
		uint64_t wd_due, wd_tick, wd_period;
		uint8_t wd_pending;
	} cpl __attribute__((aligned(64)));
	struct {
		uint64_t records, lines;	/* the record lines' sender: the completion pass (2 roles) or the writer's */
	} wr __attribute__((aligned(64)));
	struct iau2_glue_busy busy[IAU2_GLUE_ENGINES];	/* one per engine thread, written by it */
};

/* 0, or -EINVAL (bad config, no clock hook), -ENOMEM; g is zeroed first. scan_ns: registration scan interval. */
int iau2_glue_init(struct iau2_glue *g, const struct iau2_cfg *cfg, const struct iau2_glue_hooks *h, uint64_t scan_ns);
void iau2_glue_fini(struct iau2_glue *g);
/* The page view of one more endpoint: its slot, or -ENOSPC. Before the engines start, or on the submit pass's thread. */
int iau2_glue_add_page(struct iau2_glue *g, volatile void *page, void *page_ctx);
/* Retire page slot p (submit pass's thread): 1 once no core registered there is left (the slot is free, the caller may
 * unmap the view), else 0 (call again later). */
int iau2_glue_remove_page(struct iau2_glue *g, unsigned p);
/* Execute request r on the engines (engines: threads running iau2_glue_run, 0 = none); r->rc, or -ETIMEDOUT after
 * 10 s without an answer (logged at 1 s; the engines may still use what the request named). */
int iau2_glue_call(struct iau2_glue *g, struct iau2_glue_req *r, unsigned engines);
/* Task 14d step 4: request r on m instances g[0 .. m - 1] (g[i]->inst = i, ninst = m; engines threads each): ATTACH
 * and DOWN on drive r->drive's instance (drive % m) alone, DROP on every instance in turn (rc: the cores dropped, summed;
 * a negative rc of one instance is the result). One requester at a time, as iau2_glue_call. */
int iau2_glue_call_inst(struct iau2_glue *const *g, unsigned m, struct iau2_glue_req *r, unsigned engines);
/* Task 14d step 4 review: the instance (and *drive) of slot `slot` for a page-list read of an endpoint whose drives are
 * the bits of `drives`: the slot in use at one of them, d = i (mod m), the drive attached there and not down (a
 * quarantined slot of a drive the endpoint left keeps its stale drive); -1 none. Any thread (acquire loads). */
int iau2_glue_list_inst(struct iau2_glue *const *g, unsigned m, unsigned slot, uint64_t drives, unsigned *drive);
/* One pass each; nonzero when it did work. The writer's pass only with 3 roles (cfg.r_thread). */
int iau2_glue_submit_pass(struct iau2_glue *g, uint64_t now_ns);
int iau2_glue_complete_pass(struct iau2_glue *g, uint64_t now_ns);
int iau2_glue_write_pass(struct iau2_glue *g, uint64_t now_ns);
/* Engine thread e (< IAU2_GLUE_ENGINES): the passes named (IAU2_GLUE_*) at one clock reading, with busy accounting. */
int iau2_glue_run(struct iau2_glue *g, unsigned e, unsigned passes);
/* Busy fraction of engine e: ns in passes that did work / ns from its first pass to its last. */
double iau2_glue_busy(const struct iau2_glue *g, unsigned e);
/* Work-time busy of engine e (Task 14d, a diagnostic): the time of passes that did work beyond the shortest empty pass
 * (each), over the same window; no empty pass: = busy. A pass that finds one item counts whole in busy, so a thread
 * polling at a pass cost near the arrival interval reads about 1.0 there at any load. */
double iau2_glue_wbusy(const struct iau2_glue *g, unsigned e);
/* The IAU2_ENGINE evidence line (roles = 2 or 3, busy = the max over engines 0 .. engines - 1, then wbusy<e>= per
 * engine); snprintf's result. Read after the engines stopped. */
int iau2_glue_evidence(const struct iau2_glue *g, unsigned engines, char *buf, size_t len);
/* Task 14d step 4: the same line over m instances of `engines` threads each: counters summed, engines = m x engines,
 * busy the max over every engine, wbusy<i x engines + e>= per engine, then (m > 1) instances=<m>. */
int iau2_glue_evidence_all(const struct iau2_glue *const *g, unsigned m, unsigned engines, char *buf, size_t len);

/*
 * Drive face, the drive's side (Task 9): what the emulated drive (vfio_user.c, IAU_UNCORE_MODE=7) does with a command's
 * data pointers, as an SSD fetches them before it moves data (no payload moves in the testbed). Memory page 4 KiB.
 * PRP: PRP1 dword aligned; a transfer within PRP1's page ignores PRP2; within two pages PRP2 is the page-aligned second
 * page; beyond, PRP2 points at a PRP list (qword aligned) whose entries are page-aligned nonzero pages, the last entry
 * of a full list page chaining to the next. A list inside the IAU2 window's page-list region is read through
 * iau2_drive_read_list (a read of the IAU's address range), one elsewhere through the host hook. SGL (PSDT 1 or 2): a
 * Data Block, or a (Last) Segment chain in host memory of Data Blocks; the lengths must add up to the transfer exactly.
 */
struct iau2_dptr_io {
	struct iau2 *a;
	unsigned drive;			/* the drive reading: page lists of its own slots only */
	/* host memory [addr, addr + len) readable by the drive, NULL if not mapped */
	const void *(*host)(void *ctx, uint64_t addr, size_t len);
	void *ctx;
	uint64_t list_reads;		/* PRP list pages and SGL segments read (page-list region or host) */
	uint64_t list_bad;		/* commands whose data pointers did not cover their transfer */
};
/* Bytes a command moves as the drive decodes it: read, write, compare (NLB + 1) x block_size, dataset management
 * (NR + 1) x 16; 0 for the others (no data pointer the drive checks). */
uint32_t iau2_drive_xfer_len(const struct spdk_nvme_cmd *c, uint32_t block_size);
/* 0 when c's data pointers cover exactly len bytes (len 0: nothing checked); else list_bad is counted and the result is
 * the generic status code the drive completes c with: INVALID_PRP_OFFSET (a misaligned PRP or list entry),
 * DATA_SGL_LENGTH_INVALID (SGL lengths not equal to the transfer), INVALID_SGL_SEG_DESCRIPTOR (a segment length not a
 * whole number of descriptors, or a Last Segment that chains), SGL_DESCRIPTOR_TYPE_INVALID (another descriptor type),
 * DATA_TRANSFER_ERROR (a list the drive cannot read, a zero PRP entry or PRP1, more than 16 segments or 512 list pages),
 * INVALID_FIELD (a reserved PSDT). */
uint16_t iau2_drive_check_dptr(struct iau2_dptr_io *io, const struct spdk_nvme_cmd *c, uint32_t len);

/*
 * Drive face, the target's decisions (Task 9 review), pure; vfio_user.c is glue around them.
 *
 * Binding (iau2_face_check, at the connect of an I/O SQ): an SQ inside the IAU2 window is window queue q; it binds only
 * with the CQ of the same window queue, both 512 positions and fresh (SQ head, CQ tail and head 0, nothing
 * outstanding: positions restart at 0 only for a freshly created queue), the CQ with interrupts off, serving this SQ
 * alone and mapped by no other CQ, the fast path on, a namespace and a transfer size. A CQ inside the window serves only
 * the SQ of the same window queue: an SQ in host memory on it is refused. Refused: the Create I/O SQ fails with Invalid
 * Field. Each bound queue is announced to the glue (ATTACH, queue q % IAU2_QUEUES_PER_DRIVE of drive q /
 * IAU2_QUEUES_PER_DRIVE), each unbound one too (DOWN): the drive takes IOs only while all its queues are bound.
 *
 * Fetch stage (iau2_face_fetch, on the queue's poll-group thread): the commands from `fetched` up to the IAU's SQ tail
 * doorbell are read into the drive's SQ buffer (one iau2_drive_read_sq per contiguous run, never past the queue end)
 * and checked in order (iau2_drive_check_dptr) up to the first that fails; `checked` is the SQ tail the stock decode
 * reads (a word of the target's: the host's BAR0 doorbells of a bound queue have no effect). A command that failed is
 * not handed on; once the decode's head reached it (iau2_face_bad), the target completes it with that status and
 * skips it (iau2_face_skip). A doorbell beyond the queue or naming positions the IAU had not announced stops the queue.
 * Completions (iau2_face_forward): the CQ entries the decode wrote go to the IAU, only those of this queue's SQ.
 */
struct iau2_face {
	struct iau2_dptr_io io;		/* io.a, io.drive: the model, this queue's drive */
	uint32_t q, size, block_size;	/* window queue, positions, the drive's block size */
	uint32_t fetched, checked;	/* positions read from the IAU; of those, checked and handed on */
	uint32_t fwd;			/* the next CQ position to hand to the IAU */
	uint16_t sqid;			/* the SQ's id: CQ entries of another SQ are not forwarded */
	uint16_t bad_sc;		/* the command at `checked` failed its check (generic status), 0 none */
	uint8_t stalled;
	uint64_t cmds;			/* commands read from the queue */
	uint64_t foreign;		/* CQ entries of another SQ, not forwarded */
};
/* The facts of an I/O SQ that connects and of its CQ, as the target holds them. */
struct iau2_face_conn {
	uint64_t sq_addr, cq_addr;	/* their PRP1 */
	uint32_t sq_size, cq_size, sq_head, cq_tail, cq_head, cq_outstanding, cq_ref;
	uint8_t cq_ien, fast_path;
	uint8_t cq_shared;		/* another CQ of the controller maps the same window CQ */
	uint32_t block_size;		/* the namespace's; 0: no namespace */
	uint32_t max_io;		/* the transport's max_io_size */
};
/* NULL with *q = IAU2_NONE: both queues in host memory (the stock drive); NULL with *q < IAU2_WIN_QUEUES: window
 * queue *q may be bound, dc = its drive's block size, transfer limit (MDTS, 2^n pages of 4 KiB) and queues (nsid is the
 * caller's); else why not. */
const char *iau2_face_check(const struct iau2_face_conn *c, uint32_t *q, struct iau2_drive_cfg *dc);
/* A fetch pass up to the IAU's doorbell `tail` into sq[0 .. size - 1]: 1 when a command was read or checked, 0 idle,
 * -EINVAL (tail beyond the queue) or -EIO (positions the IAU had not announced) when the queue stops now. */
int iau2_face_fetch(struct iau2_face *f, uint32_t tail, struct spdk_nvme_cmd *sq);
/* The decode's head is `head`: the status of the command there when it failed its check (complete it, then skip it),
 * else 0. */
uint16_t iau2_face_bad(const struct iau2_face *f, uint32_t head);
void iau2_face_skip(struct iau2_face *f);
/* The CQ entries [fwd, tail) of ring (size positions) to the IAU, those of sqid; how many went. */
int iau2_face_forward(struct iau2_face *f, const struct spdk_nvme_cpl *ring, uint32_t tail);

#endif
