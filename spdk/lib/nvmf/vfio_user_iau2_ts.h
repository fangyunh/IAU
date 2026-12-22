/* SPDX-License-Identifier: BSD-3-Clause
 * IAU2 timing stand-in, its threads (plan 2026-12-02 Task 5): the loops that run the stand-in core
 * (vfio_user_iau2_ts_core.h) against the cores' rings and write the record lines through the delivery backend
 * (vfio_user_dma.h). Pure C, no SPDK runtime: the target (vfio_user.c, IAU_UNCORE_MODE=7 with IAU2_TS=1) fills the
 * hooks and runs the passes on SPDK threads; tests/realcore/test_iau2_ts.c runs them against a fake ring.
 *
 * Threads. Per app core i (k cores, one stand-in tile) one submit thread S_i (iau2tsg_s_pass) and one completion
 * thread F_i (iau2tsg_f_pass). The target pins S_i, F_i to IAU_ENGINE_CPUS entries 2i, 2i + 1.
 *   S_i: registration of block i (every scan interval; S_0 also adds the pages of new endpoints through the refresh
 *        hook and refuses blocks k .. 31 loudly), then per pass: the doorbell word (one acquire load), the new
 *        descriptor lines in ring order (at most 4 per pass, spec 3a; memcpy after the acquire, as the C model's
 *        fetch), iau2ts_take_line with t_db = the tick of the doorbell reading that first covered the line, the IOs
 *        pushed to F_i, iau2ts_publish_fetched once per pass that took a line.
 *   F_i: pulls from S_i into the wheel, pops what is due (now = the pass's one clock reading), stages (a full line:
 *        sent, then staged again), the C model's send rule (iau2ts_line_ready), each line through the backend
 *        (vu_dma_alloc of the ring line, fill; one flush and one reap per pass). A full backend keeps the line and the
 *        IOs behind it for the next pass: nothing is dropped. The record ring is prefaulted (vu_dma_prefault) before
 *        its first line.
 * Drives. The target names each drive's model values when its window queue binds (iau2tsg_drive_add); the drive
 * belongs to the first core whose descriptor names it (S_i claims it and calls iau2ts_drive_attach on its own
 * thread: the target cannot know the core when the queue binds). A descriptor naming a drive of another core, or one
 * not added, is counted unsupported (shortcut: a drive serves one core; every judged cell gives each core its own).
 * Registration (iau2_abi.h) as the C model's glue: block i of any page, core id = i < k, ring sizes, nonzero 64 B
 * aligned addresses, rings mapped through the page's endpoint (hook map; IAU2_MAP_AGAIN: the next scan). DETACH: S_i
 * stops at it, F_i writes its pending line and waits for the backend's copies, then S_i stores 0 in REGISTERED.
 * shortcut: one registration per core per target run (a point starts its own target): a core registering again
 * after its DETACH is refused loudly and counted unsupported (iau2ts_core_reset would be the upgrade).
 * Drop (iau2tsg_drop, the host's memory going away without a DETACH): the cores registered on that page or with a
 * ring in [lo, hi) stop: S_i forgets the rings (and stores 0 in REGISTERED if the block still names them), F_i waits
 * for its backend's copies and discards every later line; the call returns once both answered. With no pass running
 * (g->running 0: before the threads start or after teardown stopped them) the caller does it, leaving the block.
 *
 * Evidence: busy per thread = ticks in passes that did work / ticks from its first pass to its last (the C model
 * glue's rule, lifetime); wbusy = the same over the thread's IO window, from the start of its first pass that moved
 * an IO (S: took a line or pushed one; F: pulled, popped or sent) to the end of its last (the harness's measurement
 * window is device_stats.py's thread_get_stats deltas of these SPDK threads, iau_engine<n>). Lateness = staging tick - t_rec; int = staging tick - t_db - (t_due - t_cmd) - H_in - H_out (the
 * IAU's own time per IO with its lateness, Gate V (b)); cap_waits = IOs whose SQ doorbell waited for the rate cap.
 */
#ifndef VFIO_USER_IAU2_TS_H
#define VFIO_USER_IAU2_TS_H

#include <stdatomic.h>
#include "vfio_user_iau2_ts_core.h"
#include "vfio_user_dma.h"

#define IAU2TSG_MAX_PAGES 64	/* endpoints whose IAU2 page is scanned */
#define IAU2TSG_FETCH     4	/* descriptor lines per core per S pass (spec 3a) */
#define IAU2TSG_BATCH     64	/* IOs per pull / pop */
#define IAU2TSG_WHEEL     16384	/* wheel entries per F (IAU2_SLOTS: more than a core can have in flight) */
#define IAU2TSG_HIST_NS   4	/* int histogram: bucket width, ns */
#define IAU2TSG_HIST_N    2048	/* buckets; the last also holds everything later */
#define IAU2TSG_MAP_AGAIN ((void *)1)	/* = IAU2_MAP_AGAIN */
#define IAU2TSG_RD        (2 * IAU2_DESC_LINES)	/* doorbell readings kept: one per line covered, and one taken */

struct iau2tsg_hooks {
	void *ctx;
	uint64_t (*now)(void *ctx);	/* ticks at cfg.hz (the target: rdtsc) */
	/* the core's ring [addr, addr + len) mapped through the endpoint of the page it registered on; NULL: refused;
	 * IAU2TSG_MAP_AGAIN: not now, the next scan tries again */
	void *(*map)(void *ctx, void *page_ctx, uint64_t addr, size_t len, int write);
	void (*refresh)(void *ctx);	/* optional, S_0 every scan: iau2tsg_add_page for new endpoints */
	void (*log)(void *ctx, int err, const char *msg);	/* optional */
};

struct iau2tsg_busy {
	uint64_t start, end, busy, passes;	/* ticks */
	uint64_t w0, w1, wb0, wb1, wpasses;	/* IO window: first IO pass start, last end, busy before and after them */
};

enum { IAU2TSG_FREE, IAU2TSG_ACTIVE, IAU2TSG_DETACHING, IAU2TSG_DONE };

struct iau2tsg_s {			/* S_i's own */
	struct iau2tsg_busy b;
	volatile uint8_t *reg;		/* the registration block served, NULL none */
	const uint8_t *desc;
	uint8_t *rec;			/* the rings as mapped */
	uint64_t da, ra, seen;		/* ring addresses; pages whose block i was taken while REGISTERED is nonzero */
	uint64_t scan_last;
	uint32_t page, taken, cover;	/* lines taken; lines the doorbell readings cover */
	uint32_t rd_h, rd_t;		/* doorbell readings queue: (lines covered, tick) */
	uint32_t rd_upto[IAU2TSG_RD];
	uint64_t rd_tick[IAU2TSG_RD];
	struct iau2ts_io pend[2];	/* taken, not yet pushed (the handoff was full) */
	uint8_t npend, ip, state, bad_db, logged;	/* logged: 1 unsupported, 2 would_busy ERRLOG printed */
	uint32_t req_done;
	uint64_t cap_waits, refused, unsupported;
	IAU2TS_GAP(gap);		/* S_i and S_i+1 (and the arrays after s[]) keep a cold line between them */
} __attribute__((aligned(64)));

struct iau2tsg_f {			/* F_i's own */
	struct iau2tsg_busy b;
	struct iau2ts_f w;
	struct vu_dma *d;
	uint8_t *rec;			/* the record ring as last loaded */
	uint8_t line[64];		/* a line produced, not yet in the backend (has_line) */
	uint32_t line_idx, in_wheel, nc, ci, fdrop_ack;
	uint8_t has_line, open, dropped, det_acked;
	struct iau2ts_io carry[IAU2TSG_BATCH];	/* popped, not yet staged */
	uint64_t records, lines, fetched_recs, discarded, pf_err;
	uint64_t err_seen, t_hold;	/* backend err + pf already logged; vu_dma_flush_held()'s */
	uint64_t hint[IAU2TSG_HIST_N];	/* int histogram */
	IAU2TS_GAP(gap);		/* F_i and F_i+1, and F_i's last line and x[] */
} __attribute__((aligned(64)));

struct iau2tsg_x {			/* core i's crossings, each written by one side on its own line */
	_Atomic(uint8_t *) rec __attribute__((aligned(64)));	/* S release (registration), F acquire */
	_Atomic uint32_t f_state;	/* F: 1 backend open, 2 failed (S registers only at 1) */
	_Atomic uint32_t f_detached __attribute__((aligned(64)));	/* F: DETACH drained (release) */
	_Atomic uint32_t fdrop_ack;	/* F: drop seq answered */
	_Atomic uint32_t req_seq __attribute__((aligned(64)));	/* requester: a drop request (ctx, lo, hi before it) */
	void *req_ctx;
	uint64_t req_lo, req_hi;
	_Atomic uint32_t req_done __attribute__((aligned(64)));	/* S: request executed (req_rc before it) */
	_Atomic uint32_t s_up;		/* S: its first pass ran (a drop waits only for an S that runs) */
	_Atomic uint32_t fdrop;		/* S: drop seq for F */
	int req_rc;
};

struct iau2tsg {
	struct iau2ts t;		/* the stand-in core */
	struct iau2tsg_hooks h;
	uint64_t scan_ticks;
	struct vu_dma_cfg dcfg;		/* wq_path per F from wqs; flush_min, flush_ns: F's submit coalescing */
	uint64_t flush_ticks;		/* dcfg.flush_ns in ticks */
	char wqs[512];
	double ns_per_tick;
	struct {
		volatile uint8_t *base;	/* page view: block n at base + n x IAU2_REG_STRIDE */
		void *ctx;
	} page[IAU2TSG_MAX_PAGES];
	_Atomic uint32_t n_pages;	/* S_0 (refresh) release, the other S acquire */
	_Atomic uint32_t running;	/* the passes run on their threads: a drop goes through them */
	uint32_t hi_seen[IAU2TSG_MAX_PAGES];	/* S_0: blocks k .. 31 refused while nonzero */
	struct {
		uint32_t channels;
		uint64_t svc, lmin;
	} dv[IAU2TS_MAX_DRIVES];	/* drive values (iau2tsg_drive_add before dv_ok) */
	_Atomic uint8_t dv_ok[IAU2TS_MAX_DRIVES];
	_Atomic uint8_t claim[IAU2TS_MAX_DRIVES];	/* 0: free, i + 1: core i's */
	uint32_t req_seq[IAU2TS_MAX_CORES];	/* the requester's */
	struct iau2tsg_s s[IAU2TS_MAX_CORES];
	struct iau2tsg_f f[IAU2TS_MAX_CORES];
	struct iau2tsg_x x[IAU2TS_MAX_CORES];
};

/* g 64 B aligned and zeroed or fini'd; dc: the backend (wq_path ignored: F_i takes entry i mod n of the comma list
 * wqs for dsa, no empty entry) and F's submit coalescing (flush_min, flush_ns); scan_ticks: registration scan
 * interval. 0, -EINVAL, -ENOMEM, -EBUSY (iau2ts_init's). */
int iau2tsg_init(struct iau2tsg *g, const struct iau2ts_cfg *c, const struct iau2tsg_hooks *h, const struct vu_dma_cfg *dc,
		 const char *wqs, uint64_t scan_ticks);
/* Closes the backends (iau2tsg_stop) and frees everything; the page views are the caller's. */
void iau2tsg_fini(struct iau2tsg *g);
/* The page view of one more endpoint (S_0's thread, the refresh hook, or before the threads start): slot or -ENOSPC */
int iau2tsg_add_page(struct iau2tsg *g, volatile void *page, void *page_ctx);
/* Drive d's model values (the controller's fp_channels, fp_svc_ticks, fp_lmin_ticks), once per drive, before a
 * descriptor names it; callers serialise. 0, -EINVAL, -EEXIST (added with other values). */
int iau2tsg_drive_add(struct iau2tsg *g, unsigned d, uint32_t channels, uint64_t svc_ticks, uint64_t lmin_ticks);
/* F_i's thread, before its first pass: opens its backend (the swq copier inherits this thread's CPU) and its wheel */
int iau2tsg_f_start(struct iau2tsg *g, unsigned i);
/* One pass each; nonzero when it did work */
int iau2tsg_s_pass(struct iau2tsg *g, unsigned i);
int iau2tsg_f_pass(struct iau2tsg *g, unsigned i);
/* After the threads stopped: closes the backends (each drains, at most 1 s); idempotent */
void iau2tsg_stop(struct iau2tsg *g);
/* Drop (callers serialise): the cores registered on the page whose ctx is page_ctx (NULL: none) or with a ring in
 * [lo, hi) (lo < hi) stop touching their rings before it returns (with g->running, through S_i and F_i; else at once;
 * a core whose S_i never ran has nothing registered and is skipped). Cores dropped, or -ETIMEDOUT after 10 s without
 * an answer. */
int iau2tsg_drop(struct iau2tsg *g, void *page_ctx, uint64_t lo, uint64_t hi);
/* Evidence (after iau2tsg_stop): "IAU2TS_START ...", "IAU2TS_ENGINE ...", "IAU2TS_DMA f=<i> ..." (F_i opened) */
int iau2tsg_start_line(const struct iau2tsg *g, const char *delivery, unsigned lat_row, char *buf, size_t len);
int iau2tsg_evidence(const struct iau2tsg *g, char *buf, size_t len);
int iau2tsg_dma_evidence(const struct iau2tsg *g, unsigned i, char *buf, size_t len);
double iau2tsg_busy(const struct iau2tsg_busy *b);

#endif
