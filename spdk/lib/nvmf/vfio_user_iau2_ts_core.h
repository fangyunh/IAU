/* SPDX-License-Identifier: BSD-3-Clause
 * IAU2 timing stand-in core (plan 2026-12-02 sections 3 and 4, Task 3): pure C, no SPDK runtime; only iau2_abi.h and
 * the RTL stage table (vfio_user_iau2_ts_lat.h). It shows the host what IAU2 shows it (descriptor fetch, records in the
 * IAU2 format and packing) with the IAU's own time taken from the RTL; the IAU's slots, SSD queues, errors, watchdog
 * and control paths are not modelled (counted instead: would_busy, unsupported).
 *
 * Threads (Task 5): per app core i one submit thread S_i (iau2ts_take_line, iau2ts_push) and one completion thread F_i
 * (iau2ts_pull, the wheel, iau2ts_stage, iau2ts_line_ready). S_i writes only core i's `s` group and its drives' S
 * fields; F_i only core i's `f` group and its drives' `done`. Crossings: the S_i -> F_i handoff (single producer, single
 * consumer, release / acquire on its indices; the producer and the consumer group each hold their own copy of the ring
 * pointer on their own 64 B line, so a push touches F's line only to refresh the cached head), `fetched` (S publishes it
 * once per doorbell poll with iau2ts_publish_fetched, F loads it in line_ready) and `detached` (S stores, F loads; its own
 * line), the done counts (F release, S acquire). FETCHED is published at the real read time, not at the modelled t_line,
 * exactly as the C model's iau2_set_fetched is called when its fetch pass ends. Nothing else is shared across cores: the tile's rate and fetch tags are per-core shares
 * (shortcut: symmetric cores, every judged cell is symmetric; a per-tile arbiter would be needed for asymmetric cells).
 *
 * Timing per IO (section 4, decisions D1, D4; ticks of the TSC; c = one RTL cycle at cfg.rtl_mhz):
 *   t_req  = max(t_db + L1_0, previous request + k c, ROB rule, tag rule)    L1_0 = 5 c (the table's depth-1 row)
 *            ROB rule: line j waits for line j - 4 (FETCH_CORE reorder lines per core, design.md B-016, released when
 *            its half 1 has passed intake, iau2_fetch.v tk1): at that line's last t_sq - 2 c (from the RTL's
 *            k = 1 staircase: 5,6,7,8 then 43 = 35 + 8, the next request two cycles before half 1's SQ doorbell).
 *            Tag rule: line j waits for line j - floor(16 / k) (FETCH_TILE tags per tile, B-014, each core's share,
 *            at least 1; a tag is freed at its line's return, iau2_fetch.v dret): at that line's t_line + 3 c (the
 *            mrr tile register, the tag flop, the mr skid).
 *   t_line = t_req + F                                                     F = cfg.fetch_ns (100 ns, RTL bench K8)
 *   t_sq   = max(t_line + L2_0, next_n); next_n = t_sq + k x cyc_per_io c   L2_0 = 8 c; or k / tile_miops us (test knob)
 *   t_cmd  = t_sq + H_in + L3; start = max(t_cmd, nf[drive][ch]); nf = start + svc; t_due = start + lmin
 *            (vfio_user_fastpath.c fp_schedule, ch = slba % channels; a flush has slba 0 as its built command)
 *   t_rec  = t_due + H_out + L4                L3, L4 drawn per IO from cfg.lat: q[s][floor(32 u)] (constant row: median)
 * F stages the IO's record when its clock passes t_rec (the wheel); lateness = staging time - t_rec, per core.
 *
 * Records (section 3 "Records", D6): re-implemented by rule from iau2_abi.h and the C model's record writer
 * (vfio_user_iau2_core.c iau2_stage, iau2_stage_side, iau2_line_ready) for plain success records and FETCHED only:
 * positions in arrival order, a line sent when full or due; due = arrival if the core's previous record is more than
 * hold old (or none), else the line's first arrival + hold; the earliest due of the line wins; the FETCHED count is
 * staged before a due check when it moved and no FETCHED record is in the line, its cdw0 is the count at sending; after
 * each sent line the next opens with the count if it moved; LAP = ring lap parity in each record's flags; ring of
 * IAU2_REC_LINES lines. Proven equal to the C model line by line in tests/realcore/test_iau2_ts.c.
 */
#ifndef VFIO_USER_IAU2_TS_CORE_H
#define VFIO_USER_IAU2_TS_CORE_H

#include <stdatomic.h>
#include <stdint.h>
#include "spdk_internal/iau2_abi.h"
#include "vfio_user_iau2_ts_lat.h"

#define IAU2TS_MAX_CORES    16		/* IAU_ENGINE_MAX 16 engine CPUs = 2k: k <= 8 in the arms; the table has k = 16 */
#define IAU2TS_MAX_DRIVES   128		/* 7-bit drive field */
#define IAU2TS_MAX_CHANNELS 64		/* FP_MAX_CHANNELS */
#define IAU2TS_ROB          4		/* FETCH_CORE */
#define IAU2TS_TAGS         16		/* FETCH_TILE */
#define IAU2TS_RING         4096	/* S_i -> F_i handoff entries (a power of two) */
#define IAU2TS_LATE_NS      2		/* lateness histogram: bucket width, ns */
#define IAU2TS_LATE_N       512		/* buckets; the last also holds everything later */
#define IAU2TS_WHEEL_LOG2   14		/* wheel buckets (log2) */

struct iau2ts_cfg {
	uint64_t hz;			/* ticks per second */
	double rtl_mhz, cyc_per_io;	/* RTL clock (the table's, 300) and tile cycles per IO (2.000) */
	uint32_t k;			/* app cores on the tile, 1 .. IAU2TS_MAX_CORES */
	uint64_t fetch_ns, ssd_in_ns, ssd_out_ns, hold_ns;	/* F, H_in, H_out, record-line hold */
	const struct iau2ts_lat_row *lat;	/* L3, L4 row; NULL = iau2ts_lat_lookup(k, 32.2) */
	double tile_miops;		/* > 0: tile rate k / tile_miops us per IO per core instead (test-only knob) */
};

/* A cold line between a line one thread writes and a line the other touches: the L2 spatial prefetcher completes
 * 128 B pairs of lines (Intel 64 and IA-32 Architectures Optimization Reference Manual, "Data Prefetch to the L2 and
 * Last Level Cache": the spatial prefetcher), so 64 B alignment alone still makes S and F steal each other's lines */
#define IAU2TS_GAP(n) uint8_t n[64] __attribute__((aligned(64)))

/* One timed IO (S_i fills it, F_i stages it). t_line = t_req + fetch ticks. */
struct iau2ts_io {
	uint64_t cb_arg;
	uint64_t t_db, t_req, t_sq, t_cmd, t_due, t_rec;	/* ticks */
	uint32_t line;			/* the core's cumulative descriptor line */
	uint8_t cb_idx, core, drive, half;
};
_Static_assert(sizeof(struct iau2ts_io) == 64, "one cache line per IO");

struct iau2ts_drive {
	uint64_t nf[IAU2TS_MAX_CHANNELS];	/* S of the owner core */
	uint64_t svc, lmin;
	uint32_t channels, issued, done_seen;
	uint8_t attached, owner, ch_pow2;	/* ch_pow2: channels is a power of two (mask instead of %) */
	IAU2TS_GAP(g0);
	_Atomic uint32_t done __attribute__((aligned(64)));	/* F of the owner core */
	IAU2TS_GAP(g1);
} __attribute__((aligned(64)));

struct iau2ts_core {
	struct {			/* S_i only */
		uint64_t t_req;			/* the previous line's request */
		uint32_t tagi;			/* j % tags, kept running */
		uint64_t rob[IAU2TS_ROB];	/* line j is not requested before rob[j % ROB] */
		uint64_t tag[IAU2TS_TAGS];	/* ... nor before tag[j % tags] */
		uint64_t next_n, rng;
		uint32_t frac;			/* next_n's fraction, 1/65536 tick */
		uint32_t lines, issued, done_seen;	/* lines: the private fetched count (publish_fetched) */
		uint8_t stopped;		/* DETACH taken: no further descriptor */
		uint64_t ios, would_busy, unsupported;	/* evidence; read once the threads stopped */
	} s __attribute__((aligned(64)));
	IAU2TS_GAP(g0);
	_Atomic uint32_t fetched __attribute__((aligned(64)));	/* descriptor lines published (S release, F acquire) */
	IAU2TS_GAP(g1);
	_Atomic uint8_t detached __attribute__((aligned(64)));	/* DETACH taken (S release, F acquire), alone on its line */
	struct {			/* F_i only: the record writer and lateness */
		uint64_t pos[4][2];	/* staged positions (bytes 0-7, 8-15); positions not staged are zero */
		uint64_t first, last, due;
		uint32_t idx, fetched_sent;
		uint8_t n, fpos, lap, seen;
		uint64_t staged, dropped, late_max;	/* dropped: records of a detached core */
		uint64_t late[IAU2TS_LATE_N];		/* lateness histogram, IAU2TS_LATE_NS per bucket */
		_Atomic uint32_t done;	/* IOs staged or dropped (S reads it for in flight) */
	} f __attribute__((aligned(64)));
	IAU2TS_GAP(g2);
	struct { _Atomic uint32_t tail; uint32_t head_seen; struct iau2ts_io *ring; } p __attribute__((aligned(64)));	/* handoff producer */
	IAU2TS_GAP(g3);
	struct { _Atomic uint32_t head; uint32_t tail_seen; struct iau2ts_io *ring; } c __attribute__((aligned(64)));	/* handoff consumer */
	IAU2TS_GAP(g4);
};

struct iau2ts {
	struct iau2ts_cfg cfg;
	const struct iau2ts_lat_row *lat;
	/* derived, ticks (read only once initialised) */
	uint64_t l1, l2, fetch, rob_lead, tag_gap, req_gap, h_in, h_out, hold, step;
	uint32_t step_frac, tags, share;
	uint32_t l34[2][IAU2TS_LAT_Q];
	double late_inv;		/* lateness histogram buckets per tick */
	uint8_t live;			/* iau2ts_init done, iau2ts_fini not yet */
	_Atomic uint64_t bad_core;	/* calls with core >= cfg.k (refused) */
	struct iau2ts_drive drive[IAU2TS_MAX_DRIVES];
	struct iau2ts_core core[IAU2TS_MAX_CORES];
};

/* F_i: the timing wheel (2^IAU2TS_WHEEL_LOG2 buckets of 2^shift ticks, a few ns; entries past the horizon wait in
 * an overflow list; an entry put behind the cursor is due at once and leaves first, in put order) */
struct iau2ts_f {
	struct iau2ts *t;
	struct iau2ts_io *node;
	uint32_t *next, *head, *tail, *sort;
	uint64_t *bits;			/* non-empty buckets, one bit each: pop skips empty runs a word at a time */
	uint32_t cap, free, n, late_h, late_t, ovf, ovf_t, n_ovf;
	uint64_t rescans;		/* overflow entries looked at by migrations (each costs one visit) */
	uint32_t shift;
	uint64_t cur, ovf_min;		/* cursor bucket (absolute), earliest overflow bucket */
	uint64_t full;			/* puts refused: the wheel had no free entry */
};

/* The table row for a cell (decision D2): the cell's k if present, else the nearest k above, else the largest; then
 * that k's smallest d >= demand (per-core MIOPS), else its largest d; d = 0 (depth 1) only for demand 0. */
const struct iau2ts_lat_row *iau2ts_lat_lookup(uint32_t k, double demand_miops_per_core);

/* 0, -EINVAL (cfg), -ENOMEM, -EBUSY (t is live: init needs a zeroed object or one after iau2ts_fini); every drive
 * detached, every core fresh. iau2ts_fini frees the handoff rings. */
int iau2ts_init(struct iau2ts *t, const struct iau2ts_cfg *c);
void iau2ts_fini(struct iau2ts *t);
/* Re-registration after DETACH, the core's threads stopped: the core's S, F and handoff state fresh (its drives stay
 * attached, their queue counts restart). 0 or -EINVAL (core >= k). */
int iau2ts_core_reset(struct iau2ts *t, unsigned core);
/* Set-up (before the threads run): drive -> owner core's S_i and F_i; 0 or -EINVAL. */
int iau2ts_drive_attach(struct iau2ts *t, unsigned drive, unsigned owner_core, uint32_t channels, uint64_t svc_ticks,
			uint64_t lmin_ticks);

/* S: one descriptor line of `core` seen with doorbell time t_db; fills up to 2 timed IOs, counts FETCHED. A control
 * descriptor other than DETACH, an op other than read, write, flush, or a drive not attached to this core: counted
 * unsupported, no IO. DETACH: the core stops (no further descriptor, its records dropped). */
unsigned iau2ts_take_line(struct iau2ts *t, unsigned core, const uint8_t line[64], uint64_t t_db,
			  struct iau2ts_io out[2]);
/* S: publish the lines taken so far as FETCHED to F (once per doorbell poll, where the C model's fetch pass ends) */
void iau2ts_publish_fetched(struct iau2ts *t, unsigned core);

/* A core >= cfg.k is refused everywhere (take_line / pull / line_ready 0, push / stage -EINVAL) and counted in bad_core.
 * S_i -> F_i handoff: 0, or -EAGAIN when full (try again). F_i takes up to max in order. */
int iau2ts_push(struct iau2ts *t, unsigned core, const struct iau2ts_io *io);
unsigned iau2ts_pull(struct iau2ts *t, unsigned core, struct iau2ts_io *out, unsigned max);

/* F: the wheel (cap entries, now = the current tick), its insert and pop (entries with t_rec <= now, in t_rec order,
 * at most max); put returns 0 or -ENOSPC (counted in f->full). */
int iau2ts_f_init(struct iau2ts_f *f, struct iau2ts *t, uint32_t cap, uint64_t now);
void iau2ts_f_fini(struct iau2ts_f *f);
int iau2ts_wheel_put(struct iau2ts_f *f, const struct iau2ts_io *io);
unsigned iau2ts_wheel_pop(struct iau2ts_f *f, uint64_t now, struct iau2ts_io *out, unsigned max);
/* F: iau2ts_pull and iau2ts_wheel_put in one, each entry put straight from the handoff (no copy between): up to max,
 * fewer when the wheel is full (the rest stays in the handoff) */
unsigned iau2ts_pull_wheel(struct iau2ts_f *f, unsigned core, unsigned max);
/* F: stage the IO's record (lateness counted); 0, -EINVAL, or -1 when the core's line is full: nothing done, send the line
 * (iau2ts_line_ready) and stage again. A detached core's record is dropped (0). */
int iau2ts_stage(struct iau2ts_f *f, unsigned core, const struct iau2ts_io *io, uint64_t now);
/* F, the C model's send rule: 1 with line[] (LAP stamped) and its record ring line when one is due, else 0 */
int iau2ts_line_ready(struct iau2ts_f *f, unsigned core, uint64_t now, uint8_t line[64], uint32_t *ring_idx);
/* Lateness quantile q (0..1) of the core's staged IOs, ns (the bucket's upper edge; 0 when none) */
double iau2ts_late_ns(const struct iau2ts *t, unsigned core, double q);

/* The native drive model's channel arithmetic on drive's state (fp_schedule's due). */
static inline uint64_t
iau2ts_drive_due(struct iau2ts_drive *d, uint64_t now, uint64_t slba)
{
	uint32_t ch = d->ch_pow2 ? (uint32_t)slba & (d->channels - 1) : (uint32_t)(slba % d->channels);
	uint64_t start = d->nf[ch] > now ? d->nf[ch] : now;

	d->nf[ch] = start + d->svc;
	return start + d->lmin;
}

#endif
