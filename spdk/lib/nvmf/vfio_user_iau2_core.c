/* SPDX-License-Identifier: BSD-3-Clause */
#include <assert.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include "spdk/nvme_spec.h"
#include "vfio_user_iau2_core.h"
#include "vfio_user_text_pad.h"

VU_TEXT_PAD64();	/* this object's .text is a multiple of 64 B: the objects linked after it keep their phase */

/* NVMe status field of a rejection record: generic command status, phase bit clear */
#define IAU2_STATUS(sc, dnr) ((uint16_t)((sc) << 1 | (dnr) << 15))

#define IAU2_PF 4	/* completions (finisher) and free-list entries (allocation) whose slot lines are fetched ahead */

/* Slot s's line fetched for writing ahead of its use (Task 14c; a hint: nothing read, any value is safe). */
static inline void
iau2_pf_slot(const struct iau2 *a, uint32_t s)
{
	if (s < a->cfg.slots) {
		__builtin_prefetch(&a->sl[s], 1, 3);
	}
}

/* The return memory's state byte: written by the completion half for an in-use slot, read by the submit half too. */
static inline uint8_t
st_get(const struct iau2 *a, uint32_t s)
{
	return __atomic_load_n(&a->sl[s].ret.state, __ATOMIC_ACQUIRE);
}

static inline void
st_set(struct iau2 *a, uint32_t s, uint8_t v)
{
	__atomic_store_n(&a->sl[s].ret.state, v, __ATOMIC_RELEASE);
}

int
iau2_init(struct iau2 *a, const struct iau2_cfg *cfg)
{
	uint32_t p = cfg->positions, c;
	size_t nq = (size_t)cfg->drives * cfg->queues_per_drive;

	if (cfg->slots == 0 || cfg->slots > IAU2_SLOTS || cfg->cores == 0 || cfg->cores > IAU2_REG_MAX_CORES ||
	    (uint64_t)cfg->cores * cfg->guarantee > cfg->slots) {
		return -EINVAL;
	}
	/* power-of-two positions: a queue position is the appended count masked, also across the 2^32 wrap */
	if (cfg->drives && (cfg->queues_per_drive == 0 || nq > IAU2_MAX_QUEUES || p < 2 ||
			    p > IAU2_QUEUE_POSITIONS || (p & (p - 1)))) {
		return -EINVAL;
	}
	memset(a, 0, sizeof(*a));
	a->cfg = *cfg;
	a->pool_size = cfg->slots - cfg->cores * cfg->guarantee;
	if (posix_memalign((void **)&a->sl, 64, cfg->slots * sizeof(*a->sl)) == 0) {	/* a line per slot */
		memset(a->sl, 0, cfg->slots * sizeof(*a->sl));
	} else {
		a->sl = NULL;
	}
	a->pt = calloc(cfg->slots, sizeof(*a->pt));
	a->list = malloc(cfg->slots * sizeof(*a->list));	/* reset leaves it unwritten (spec 3e) */
	a->order = nq ? calloc(nq * p, sizeof(*a->order)) : NULL;
	a->cq = nq ? calloc(nq * p, sizeof(*a->cq)) : NULL;	/* phase tags 0: nothing written on the first lap */
	a->noticed = calloc(cfg->slots, 1);
	a->decided = calloc(cfg->slots, 1);
	a->notices = calloc(cfg->slots, 1);
	a->timeouts = calloc(cfg->slots, 1);
	a->cancel = malloc(cfg->slots * sizeof(*a->cancel));
	a->app = malloc(cfg->slots * sizeof(*a->app));
	if (a->sl == NULL || a->pt == NULL || a->list == NULL || a->noticed == NULL ||
	    a->decided == NULL || a->notices == NULL || a->timeouts == NULL || a->cancel == NULL || a->app == NULL ||
	    (nq && (a->order == NULL || a->cq == NULL))) {
		iau2_fini(a);
		return -ENOMEM;
	}
	for (c = 0; c < IAU2_REG_MAX_CORES; c++) {
		a->stage[c].rec_lines = IAU2_REC_LINES;
	}
	return 0;
}

void
iau2_fini(struct iau2 *a)
{
	free(a->sl);
	free(a->pt);
	free(a->list);
	free(a->order);
	free(a->cq);
	free(a->noticed);
	free(a->decided);
	free(a->notices);
	free(a->timeouts);
	free(a->cancel);
	free(a->app);
	memset(a, 0, sizeof(*a));
}

int
iau2_drive_attach(struct iau2 *a, unsigned drive, const struct iau2_drive_cfg *dc)
{
	if (drive >= a->cfg.drives || dc->queues == 0 || dc->queues > a->cfg.queues_per_drive || dc->block_size == 0 ||
	    dc->max_blocks == 0 || dc->max_blocks > 65536) {
		return -EINVAL;
	}
	a->drive[drive].cfg = *dc;
	a->drive[drive].up = 1;
	__atomic_store_n(&a->drive[drive].attached, 1, __ATOMIC_RELEASE);	/* cfg first: the completion half reads it */
	if (drive >= a->drives_hi) {
		__atomic_store_n(&a->drives_hi, drive + 1, __ATOMIC_RELEASE);
	}
	return 0;
}

/* A two-position exception (spec 3e): the callback record, then the slot (none for intake), the kind and the drive. */
static enum iau2_admit_res
iau2_reject(const struct iau2_desc *d, struct iau2_rec out[2], uint8_t kind, uint16_t status, uint32_t slot)
{
	struct iau2_exc x = { .slot = slot, .kind = kind, .drive = (uint8_t)(d->w0 >> 16 & 0x7F) };

	memset(out, 0, 2 * sizeof(*out));
	out[0].cb_arg = d->cb_arg;
	out[0].status = status;
	out[0].cb_idx = (uint8_t)(d->w0 >> 40);
	out[0].flags = IAU2_RF_VALID | IAU2_RF_EXC;
	memcpy(&out[1], &x, sizeof(x));
	return kind == IAU2_X_BUSY ? IAU2_A_BUSY : IAU2_A_BAD;
}

/* The drive's queue with the most free positions, ties to the lowest; -1 when none has room. NVMe: at most P - 1
 * queued, and at most P - 1 not yet reported free through the drive's CQ head doorbell, so the drive never finds its
 * completion queue full. Task 14d: by the room cache (older values of the two cumulative heads, so never more room than
 * the live ones); the live heads are read only when the best cached room is below IAU2_ROOM_LOW, so a BUSY always
 * follows a read finding every queue full. Either head ahead of the appended count, or P - 1 or more behind it, leaves
 * no room. */
static int
iau2_pick(struct iau2 *a, unsigned drive)
{
	uint32_t p = a->cfg.positions, lo = drive * a->cfg.queues_per_drive, hi = lo + a->drive[drive].cfg.queues;
	uint32_t best, used, i;
	int q, live;

	for (live = 0;; live = 1) {
		for (best = 0, q = -1, i = lo; i < hi; i++) {
			if (live) {
				a->room.head[i] = __atomic_load_n(&a->finish.sq_head[i], __ATOMIC_ACQUIRE);
				a->room.cqr[i] = __atomic_load_n(&a->finish.cq_reported[i], __ATOMIC_ACQUIRE);
			}
			used = a->submit.appended[i] - a->room.head[i];
			used = a->submit.appended[i] - a->room.cqr[i] > used ? a->submit.appended[i] - a->room.cqr[i] : used;
			if (used < p - 1 && p - 1 - used > best) {
				best = p - 1 - used;
				q = (int)i;
			}
		}
		if (live || best >= IAU2_ROOM_LOW) {
			return q;
		}
	}
}

static void
iau2_append(struct iau2 *a, unsigned q, uint32_t slot)
{
	uint32_t p = a->cfg.positions, n = a->submit.appended[q];

	a->order[q * p + (n & (p - 1))] = (uint16_t)slot;
	/* release: whoever reads the new count also sees the order list position and the slot's memories */
	__atomic_store_n(&a->submit.appended[q], n + 1, __ATOMIC_RELEASE);
}

/* ABORT at intake: the core's IOs to the drive with that callback argument that are not yet announced leave the order
 * lists (the unannounced tail is compacted, so the drive never sees them) for the cancel ring; how many. */
static uint32_t
iau2_cancel(struct iau2 *a, unsigned core, unsigned drive, uint64_t arg)
{
	uint32_t p = a->cfg.positions, n = 0, q, i, j, s;
	uint16_t *o;

	for (q = drive * a->cfg.queues_per_drive; q < drive * a->cfg.queues_per_drive + a->drive[drive].cfg.queues; q++) {
		o = &a->order[q * p];
		for (i = j = a->submit.announced[q]; i != a->submit.appended[q]; i++) {
			s = o[i & (p - 1)];
			if (a->sl[s].ret.core == core && a->sl[s].ret.cb_arg == arg) {
				a->cancel[a->submit.cancel_pushed++ % a->cfg.slots] = (uint16_t)s;	/* distinct in-use slots */
				n++;
			} else {
				o[j++ & (p - 1)] = (uint16_t)s;
			}
		}
		__atomic_store_n(&a->submit.appended[q], j, __ATOMIC_RELEASE);
	}
	return n;
}

/* Control descriptors at intake (spec 3e): the submit half's part now, the rest through the control queue. */
static enum iau2_admit_res
iau2_control(struct iau2 *a, unsigned core, const struct iau2_desc *d, struct iau2_rec out[2])
{
	unsigned op = d->w0 & 0xFF, drive = d->w0 >> 16 & 0x7F;
	uint32_t s = (uint32_t)d->lba, n = a->submit.ctl_pushed, cnt = 0;
	struct iau2_drive *dr = &a->drive[drive];
	uint8_t ep = 0, st = 0;
	int q = -1;

	if (n - __atomic_load_n(&a->finish.ctl_taken, __ATOMIC_ACQUIRE) == IAU2_CTL_N) {
		return IAU2_A_AGAIN;
	}
	if (op == IAU2_OP_RETRY || op == IAU2_OP_GIVEUP) {
		/* a slot whose ERROR or TIMEOUT exception went to this core with no decision taken since (spec 3e: the
		 * slot is not reused before the decision); anything else is stale or bogus */
		if (s >= a->cfg.slots || !__atomic_load_n(&a->sl[s].in_use, __ATOMIC_RELAXED) || a->sl[s].ret.core != core ||
		    (ep = __atomic_load_n(&a->noticed[s], __ATOMIC_ACQUIRE)) == a->decided[s] ||
		    !((st = st_get(a, s)) & IAU2_RS_NOTICE)) {
			a->submit.stale++;
			return IAU2_A_CONTROL;
		}
		dr = &a->drive[a->sl[s].ret.drive];
		/* RETRY resends only a command the drive no longer holds (one command id per queue, NVMe); a timed-out one
		 * stays at the drive. Busy while the drive is not up or has no room: the core sends it again */
		if (op == IAU2_OP_RETRY && !(st & IAU2_RS_CB) &&
		    (dr->up != 1 || (!(st & IAU2_RS_OUT) && (q = iau2_pick(a, a->sl[s].ret.drive)) < 0))) {
			/* a drive not up says so, as at intake (Task 12b: the core waits for it; queue room: at once) */
			iau2_reject(d, out, IAU2_X_BUSY, dr->up != 1 ? IAU2_STATUS(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0) : 0, s);
			return IAU2_A_BUSY;
		}
		/* taken: a second decision for this exception is stale; the finisher takes the slot's next completion */
		__atomic_store_n(&a->decided[s], ep, __ATOMIC_RELEASE);
	} else if (op == IAU2_OP_ABORT && dr->attached && dr->up == 1) {
		cnt = iau2_cancel(a, core, drive, d->cb_arg);
	} else if (op == IAU2_OP_DRIVE_DOWN && dr->attached) {
		dr->up = 0;
		a->submit.downs[drive]++;
	} else if (op == IAU2_OP_DRIVE_RETRY_ALL || op == IAU2_OP_DRIVE_GIVEUP_ALL) {
		/* the queue set its reset may zero: only one bound anew that no command reached (gate FRESH) */
		s = dr->gate == IAU2_GATE_NONE ? 0 : dr->gate == IAU2_GATE_FRESH ? dr->fresh : IAU2_NONE;
	} else if (op == IAU2_OP_DETACH) {
		__atomic_store_n(&a->submit.fetched[core], 0, __ATOMIC_RELEASE);	/* a new registration counts from 0 */
	}
	a->ctl[n % IAU2_CTL_N] = (struct iau2_ctl) {
		.arg = d->buf, .n = op == IAU2_OP_ABORT ? cnt : s, .status = (uint16_t)(d->w0 >> 24), .op = (uint8_t)op,
		.core = (uint8_t)core, .drive = (uint8_t)drive, .cb_idx = (uint8_t)(d->w0 >> 40), .ep = ep,
	};
	__atomic_store_n(&a->submit.ctl_pushed, n + 1, __ATOMIC_RELEASE);
	if (q >= 0) {
		iau2_append(a, (unsigned)q, s);
	}
	return IAU2_A_CONTROL;
}

static uint32_t iau2_take(struct iau2 *a, unsigned core);

enum iau2_admit_res
iau2_admit(struct iau2 *a, unsigned core, const struct iau2_desc *d, struct iau2_rec out[2])
{
	unsigned op = d->w0 & 0xFF, drive = d->w0 >> 16 & 0x7F, count = (unsigned)(d->w0 >> 24 & 0xFFFF) + 1;
	const struct iau2_drive *dr = &a->drive[drive];
	const void *host = NULL;
	uint32_t slot;
	struct iau2_ret *r;
	int q;

	assert(core < a->cfg.cores);	/* a caller bug, not a descriptor field */
	if (op == IAU2_OP_NONE) {
		return IAU2_A_EMPTY;
	}
	if (op >= IAU2_OP_RETRY && op <= IAU2_OP_DETACH) {
		return iau2_control(a, core, d, out);
	}
	/* bad before busy, all with Do Not Retry: a bad descriptor must never invite a retry */
	if (op > IAU2_OP_PASSTHRU) {
		return iau2_reject(d, out, IAU2_X_BAD_DESC, IAU2_STATUS(SPDK_NVME_SC_INVALID_OPCODE, 1), IAU2_NONE);
	}
	if (!dr->attached) {	/* attach accepts only drive < cfg.drives */
		return iau2_reject(d, out, IAU2_X_BAD_DESC, IAU2_STATUS(SPDK_NVME_SC_INVALID_NAMESPACE_OR_FORMAT, 1),
				   IAU2_NONE);
	}
	/* the transfer limit bounds data moved between host and drive (MDTS): read, write, compare; a contiguous buffer
	 * also by the one 4 KiB page list per slot, 512 entries = 2 MiB (D-037; a list descriptor is an SGL, no page list) */
	if ((op == IAU2_OP_READ || op == IAU2_OP_WRITE || op == IAU2_OP_COMPARE) &&
	    (count > dr->cfg.max_blocks ||
	     (!(d->w0 >> 8 & IAU2_F_LIST) && (uint64_t)count * dr->cfg.block_size > 512u * 4096))) {
		return iau2_reject(d, out, IAU2_X_BAD_DESC, IAU2_STATUS(SPDK_NVME_SC_INVALID_FIELD, 1), IAU2_NONE);
	}
	/* deallocate: cdw10 NR is 8 bits; pass-through: the IAU must be able to read the 64-byte command (D-037) */
	if ((op == IAU2_OP_DSM && count > 256) ||
	    (op == IAU2_OP_PASSTHRU && (a->cfg.host_ptr == NULL ||
					(host = a->cfg.host_ptr(a->cfg.host_ctx, core, d->buf, sizeof(*a->pt))) == NULL))) {
		return iau2_reject(d, out, IAU2_X_BAD_DESC, IAU2_STATUS(SPDK_NVME_SC_INVALID_FIELD, 1), IAU2_NONE);
	}
	/* busy: the core tries again; a drive that is down only after its reset (D-022), hence a distinct status */
	if (dr->up != 1) {
		return iau2_reject(d, out, IAU2_X_BUSY, IAU2_STATUS(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0), IAU2_NONE);
	}
	/* the slot last: a rejected descriptor never consumes one */
	if ((q = iau2_pick(a, drive)) < 0 || (slot = iau2_take(a, core)) == IAU2_NONE) {
		return iau2_reject(d, out, IAU2_X_BUSY, 0, IAU2_NONE);
	}
	a->sl[slot].cmd.slba = d->lba;
	a->sl[slot].cmd.buf = d->buf;
	a->sl[slot].cmd.nlb = (uint16_t)(count - 1);
	a->sl[slot].cmd.op = (uint8_t)op;
	a->sl[slot].cmd.flags = (uint8_t)(d->w0 >> 8);
	a->sl[slot].cmd.nent = (uint16_t)(d->w0 >> 48);
	if (host != NULL) {	/* the IAU's only main-memory read (D-036), here: no drive thread reads host memory */
		memcpy(&a->pt[slot], host, sizeof(*a->pt));
	}
	r = &a->sl[slot].ret;	/* core and pool bit written by iau2_take */
	r->cb_arg = d->cb_arg;
	r->cb_idx = (uint8_t)(d->w0 >> 40);
	r->drive = (uint8_t)drive;
	__atomic_store_n(&r->state, (r->state & IAU2_RS_POOL) |
			 (__atomic_load_n(&a->finish.tick, __ATOMIC_RELAXED) & IAU2_RS_TICK), __ATOMIC_RELAXED);
	/* release: the watchdog sweep (acquire) reads the slot's memories only after it sees the slot in use */
	__atomic_store_n(&a->sl[slot].in_use, 1, __ATOMIC_RELEASE);
	iau2_append(a, (unsigned)q, slot);
	return IAU2_A_ADMITTED;
}

/* A slot from the core's guarantee or else from the shared pool, its in-use byte not yet set; IAU2_NONE when none. */
static uint32_t
iau2_take(struct iau2 *a, unsigned core)
{
	uint32_t slot;
	int pool;

	if (core >= a->cfg.cores) {
		return IAU2_NONE;
	}
	pool = iau2_core_guar_in_use(a, core) >= a->cfg.guarantee;	/* A-24: pool slots do not count */
	if (pool && iau2_pool_in_use(a) >= a->pool_size) {
		return IAU2_NONE;
	}
	/* returned slots first; the counter hands out fresh ones only while the list is empty */
	if (a->submit.taken == a->submit.seen) {
		a->submit.seen = __atomic_load_n(&a->finish.returned, __ATOMIC_ACQUIRE);
	}
	if (a->submit.taken != a->submit.seen) {
		slot = a->list[a->submit.head];
		if (a->submit.seen - a->submit.taken > IAU2_PF) {	/* the slot taken IAU2_PF allocations later */
			uint32_t h = a->submit.head + IAU2_PF;

			iau2_pf_slot(a, a->list[h >= a->cfg.slots ? h - a->cfg.slots : h]);
		}
		a->submit.head = a->submit.head + 1 == a->cfg.slots ? 0 : a->submit.head + 1;
		a->submit.taken++;
	} else if (a->submit.fresh < a->cfg.slots) {
		slot = a->submit.fresh++;
		iau2_pf_slot(a, slot + IAU2_PF);
	} else {
		return IAU2_NONE;
	}
	a->sl[slot].ret.core = (uint8_t)core;
	__atomic_store_n(&a->sl[slot].ret.state, pool ? IAU2_RS_POOL : 0, __ATOMIC_RELAXED);
	__atomic_store_n(&a->submit.added[core], a->submit.added[core] + 1, __ATOMIC_RELAXED);
	if (pool) {
		__atomic_store_n(&a->submit.pool_added, a->submit.pool_added + 1, __ATOMIC_RELAXED);
	} else {
		__atomic_store_n(&a->submit.guar_added[core], a->submit.guar_added[core] + 1, __ATOMIC_RELAXED);
	}
	return slot;
}

uint32_t
iau2_slot_alloc(struct iau2 *a, unsigned core)
{
	uint32_t slot = iau2_take(a, core);

	if (slot != IAU2_NONE) {
		__atomic_store_n(&a->sl[slot].in_use, 1, __ATOMIC_RELAXED);
	}
	return slot;
}

/* The free counts to the submit half (Task 14c: once per completion-half call, not per slot): returned first, then the
 * per-core and pool counts, so a submit half that sees a lower in-use count also finds the slot in the list. Then (3
 * roles) the records queued since: the writer stages none of them before the frees they report are visible. */
static void
iau2_publish(struct iau2 *a)
{
	uint32_t m = a->finish.freed_mask;
	unsigned c;

	if (m != 0) {	/* every free sets its core's bit */
		__atomic_store_n(&a->finish.returned, a->finish.returned_n, __ATOMIC_RELEASE);
		for (; m != 0; m &= m - 1) {
			c = (unsigned)__builtin_ctz(m);
			__atomic_store_n(&a->finish.freed[c], a->finish.freed_n[c], __ATOMIC_RELEASE);
			__atomic_store_n(&a->finish.guar_freed[c], a->finish.guar_freed_n[c], __ATOMIC_RELEASE);
		}
		a->finish.freed_mask = 0;
		if (a->finish.pool_freed_n != a->finish.pool_freed) {
			__atomic_store_n(&a->finish.pool_freed, a->finish.pool_freed_n, __ATOMIC_RELEASE);
		}
	}
	if ((m = a->finish.fq_mask) != 0) {	/* every queued record sets its core's bit */
		for (; m != 0; m &= m - 1) {
			c = (unsigned)__builtin_ctz(m);
			__atomic_store_n(&a->fq_pushed[c], a->finish.fq_n[c], __ATOMIC_RELEASE);
		}
		a->finish.fq_mask = 0;
	}
}

/* The slot back on the free list, counted; the submit half sees it at the caller's iau2_publish. */
static void
slot_free(struct iau2 *a, uint32_t slot)
{
	unsigned core = a->sl[slot].ret.core;
	uint8_t st = __atomic_load_n(&a->sl[slot].ret.state, __ATOMIC_RELAXED);

	if ((st & (IAU2_RS_CB | IAU2_RS_NOTICE)) == IAU2_RS_CB) {
		a->finish.quarantined--;	/* a branch, not a subtraction of 0: no store to the line per IO */
	}
	a->notices[slot] = a->timeouts[slot] = 0;	/* the next IO on it counts its notices from 1 */
	/* cleared before the slot can be taken again: a stale RETRY or GIVEUP finds no exception awaiting a decision */
	__atomic_store_n(&a->sl[slot].ret.state, 0, __ATOMIC_RELAXED);
	__atomic_store_n(&a->sl[slot].in_use, 0, __ATOMIC_RELAXED);
	a->list[a->finish.tail] = (uint16_t)slot;
	a->finish.tail = a->finish.tail + 1 == a->cfg.slots ? 0 : a->finish.tail + 1;
	a->finish.returned_n++;
	a->finish.freed_n[core]++;
	a->finish.freed_mask |= 1u << core;
	a->finish.pool_freed_n += (st & IAU2_RS_POOL) != 0;
	a->finish.guar_freed_n[core] += (st & IAU2_RS_POOL) == 0;
}

void
iau2_slot_free(struct iau2 *a, uint32_t slot)
{
	slot_free(a, slot);
	iau2_publish(a);
}

int
iau2_announce(struct iau2 *a, unsigned queue)
{
	uint32_t n = a->submit.appended[queue];

	assert(queue < a->cfg.drives * a->cfg.queues_per_drive);
	if (n == a->submit.announced[queue] || a->drive[queue / a->cfg.queues_per_drive].up == 0) {
		return -1;
	}
	/* release: a drive that reads the new tail also sees the order list positions and the slots' command memories */
	__atomic_store_n(&a->submit.announced[queue], n, __ATOMIC_RELEASE);
	return (int)(n & (a->cfg.positions - 1));
}

int
iau2_requeue_poll(struct iau2 *a)
{
	uint32_t t = a->submit.app_taken, end = __atomic_load_n(&a->finish.app_pushed, __ATOMIC_ACQUIRE), q;
	const struct iau2_app *e;
	struct iau2_drive *dr;
	unsigned drive;
	int got = 0, k;

	for (; t != end; t++, got++) {
		e = &a->app[t % a->cfg.slots];
		drive = e->drive;
		dr = &a->drive[drive];
		/* overtaken by a newer DRIVE_DOWN: dropped (that drive's next reset resends the slot; only such a reset frees
		 * a slot whose entry is still here, so a dropped entry may name a slot in use again) */
		if (e->gen != a->submit.downs[drive]) {
			continue;
		}
		if (e->kind == IAU2_APP_SLOT) {
			if (!IAU2_GATE_OK(dr)) {
				continue;	/* a queue went away: dropped, the next DRIVE_DOWN parks the slot again */
			}
			if ((k = iau2_pick(a, drive)) < 0) {
				break;	/* the drive frees room as it completes (announce is on) */
			}
			iau2_append(a, (unsigned)k, e->slot);
		} else {
			if (e->kind == IAU2_APP_RESET) {	/* the drive's fresh queues (the completion half reset its part) */
				for (q = drive * a->cfg.queues_per_drive; q < (drive + 1) * a->cfg.queues_per_drive; q++) {
					__atomic_store_n(&a->submit.appended[q], 0, __ATOMIC_RELEASE);
					__atomic_store_n(&a->submit.announced[q], 0, __ATOMIC_RELEASE);
					a->room.head[q] = a->room.cqr[q] = 0;	/* the completion half zeroed the live ones */
				}
				if (dr->gate == IAU2_GATE_FRESH && e->slot == dr->fresh) {	/* the set still bound */
					__atomic_store_n(&dr->gate, IAU2_GATE_RUN, __ATOMIC_SEQ_CST);
				}
			}
			if (IAU2_GATE_OK(dr)) {	/* else a queue went away meanwhile: stays down */
				dr->up = e->kind == IAU2_APP_RESET ? 2 : 1;
			}
		}
	}
	if (got != 0) {	/* stored only when it moved: the completion half reads the line every control poll */
		__atomic_store_n(&a->submit.app_taken, t, __ATOMIC_RELEASE);
	}
	return got;
}

static const uint8_t iau2_opc[IAU2_OP_PASSTHRU] = {
	[IAU2_OP_READ] = SPDK_NVME_OPC_READ, [IAU2_OP_WRITE] = SPDK_NVME_OPC_WRITE, [IAU2_OP_FLUSH] = SPDK_NVME_OPC_FLUSH,
	[IAU2_OP_WRITE_ZEROES] = SPDK_NVME_OPC_WRITE_ZEROES, [IAU2_OP_COMPARE] = SPDK_NVME_OPC_COMPARE,
	[IAU2_OP_VERIFY] = SPDK_NVME_OPC_VERIFY, [IAU2_OP_DSM] = SPDK_NVME_OPC_DATASET_MANAGEMENT,
};
_Static_assert((uint32_t)IAU2_F_FUA << 30 == SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS &&
	       (uint32_t)IAU2_F_LIMITED_RETRY << 30 == SPDK_NVME_IO_FLAGS_LIMITED_RETRY, "flags map to cdw12 bits 30, 31");

/* Spec 3c step 5: the slot's command memory wired into a 64-byte command. */
static void
iau2_build(const struct iau2 *a, unsigned queue, uint32_t slot, struct spdk_nvme_cmd *c)
{
	const struct iau2_cmd *m = &a->sl[slot].cmd;
	const struct iau2_drive_cfg *dc = &a->drive[queue / a->cfg.queues_per_drive].cfg;
	uint64_t len, pages;

	memset(c, 0, sizeof(*c));
	if (m->op == IAU2_OP_PASSTHRU) {	/* the command intake copied */
		*c = a->pt[slot];
		c->cid = (uint16_t)slot;
		return;
	}
	c->opc = iau2_opc[m->op];
	c->cid = (uint16_t)slot;
	c->nsid = dc->nsid;
	switch (m->op) {
	case IAU2_OP_FLUSH:
		return;
	case IAU2_OP_DSM:	/* D-036 */
		c->cdw10 = m->nlb;			/* ranges minus 1 */
		c->cdw11 = (uint32_t)m->slba & 7;	/* integral read, integral write, deallocate */
		len = 16u * (m->nlb + 1u);
		break;
	default:
		c->cdw10 = (uint32_t)m->slba;
		c->cdw11 = (uint32_t)(m->slba >> 32);
		c->cdw12 = m->nlb | (uint32_t)(m->flags & (IAU2_F_FUA | IAU2_F_LIMITED_RETRY)) << 30;
		if (m->op == IAU2_OP_WRITE_ZEROES || m->op == IAU2_OP_VERIFY) {
			return;
		}
		if (m->flags & IAU2_F_LIST) {	/* D-036: the drive reads the driver's SGL segment itself */
			c->psdt = SPDK_NVME_PSDT_SGL_MPTR_CONTIG;
			c->dptr.sgl1.address = m->buf;
			c->dptr.sgl1.unkeyed.length = 16u * (m->nent + 1u);
			c->dptr.sgl1.unkeyed.type = SPDK_NVME_SGL_TYPE_LAST_SEGMENT;
			return;
		}
		len = (uint64_t)(m->nlb + 1u) * dc->block_size;
	}
	/* one page: buffer, 0; two pages: buffer, second page; more: buffer, the slot's page list (computed on read) */
	pages = ((m->buf & 4095) + len + 4095) / 4096;
	c->dptr.prp.prp1 = m->buf;
	c->dptr.prp.prp2 = pages == 1 ? 0 : pages == 2 ? (m->buf | 4095) + 1 : IAU2_LIST_ADDR(slot);
}

int
iau2_drive_read_sq(struct iau2 *a, unsigned queue, unsigned pos, unsigned n, struct spdk_nvme_cmd *out)
{
	uint32_t p = a->cfg.positions, upto, ready, k, end = 0, got = 0, j;

	if (queue >= a->cfg.drives * a->cfg.queues_per_drive || pos >= p || n > p - pos) {
		return -EINVAL;
	}
	upto = a->face[queue].read_upto;	/* this thread is its only writer */
	/* acquire: the order list positions and command memories written before the announce */
	ready = __atomic_load_n(&a->submit.announced[queue], __ATOMIC_ACQUIRE) - upto;
	for (j = 0; j < n; j++) {	/* the slot lines first: their misses overlap (Task 14c) */
		if (((pos + j - upto) & (p - 1)) < ready) {
			__builtin_prefetch(&a->sl[a->order[queue * p + pos + j]].cmd);
		}
	}
	for (j = 0; j < n; j++) {
		k = (pos + j - upto) & (p - 1);	/* distance from the read-up-to point */
		if (k < ready) {
			iau2_build(a, queue, a->order[queue * p + pos + j], &out[j]);
			end = k + 1 > end ? k + 1 : end;
			got++;
		} else {
			memset(&out[j], 0, sizeof(out[j]));
		}
	}
	/* the drive thread's own word (ABORT tells waiting from at the drive by `announced`, not by this) */
	__atomic_store_n(&a->face[queue].read_upto, upto + end, __ATOMIC_RELEASE);
	return (int)got;
}

int
iau2_drive_read_list(struct iau2 *a, unsigned drive, unsigned slot, unsigned first, unsigned n, uint64_t *out)
{
	uint64_t page;
	unsigned i;

	/* one list page per slot, 512 entries: intake bounds a contiguous transfer to 2 MiB (D-037); in use (acquire:
	 * its memories were written before) at this drive */
	if (slot >= a->cfg.slots || first > 512 || n > 512 - first || !__atomic_load_n(&a->sl[slot].in_use, __ATOMIC_ACQUIRE) ||
	    a->sl[slot].ret.drive != drive) {
		return -EINVAL;
	}
	page = a->sl[slot].cmd.buf & ~4095ull;
	for (i = 0; i < n; i++) {
		out[i] = page + (uint64_t)(first + i + 1) * 4096;	/* PRP1 covers the first, possibly offset, page */
	}
	return 0;
}

int
iau2_drive_write_cpl(struct iau2 *a, unsigned queue, const struct spdk_nvme_cpl *cpl)
{
	uint32_t p = a->cfg.positions, n;
	struct spdk_nvme_cpl *e;

	if (queue >= a->cfg.drives * a->cfg.queues_per_drive) {
		return -EINVAL;
	}
	n = a->face[queue].cq_written;	/* this thread is its only writer */
	e = &a->cq[queue * p + (n & (p - 1))];
	memcpy(e, cpl, offsetof(struct spdk_nvme_cpl, status_raw));
	/* release: the phase tag (1 on even laps) is the entry's presence; the other fields are written before it */
	__atomic_store_n(&e->status_raw, (uint16_t)((cpl->status_raw & ~1u) | ((n & p) == 0)), __ATOMIC_RELEASE);
	a->face[queue].cq_written = n + 1;
	return 0;
}

/* The completion queue entry with count n, or NULL while the drive has not written it (its phase tag is the old lap's). */
static const struct spdk_nvme_cpl *
iau2_cq_entry(struct iau2 *a, unsigned queue, uint32_t n)
{
	uint32_t p = a->cfg.positions;
	const struct spdk_nvme_cpl *e = &a->cq[queue * p + (n & (p - 1))];

	/* the lap's parity: n / p & 1 for a power-of-two p, without the division */
	return (__atomic_load_n(&e->status_raw, __ATOMIC_ACQUIRE) & 1) != ((n & p) != 0) ? e : NULL;
}

/* Record positions as 8-byte words (Task 14c): a record built by narrow stores and copied by a wider load stalls that
 * load until the store buffer drains, behind the stores to shared slot lines. Word 0 is cb_arg, word 1 cdw0 | status
 * << 32 | cb_idx << 48 | flags << 56; an exception's second position is slot | kind << 32 | drive << 40 | notices << 48
 * | half << 56, then line | timeouts << 32. Stage and line buffers are only accessed by these 8-byte loads and stores. */
_Static_assert(offsetof(struct iau2_rec, cdw0) == 8 && offsetof(struct iau2_rec, status) == 12 &&
	       offsetof(struct iau2_rec, cb_idx) == 14 && offsetof(struct iau2_rec, flags) == 15, "record words");
_Static_assert(offsetof(struct iau2_exc, kind) == 4 && offsetof(struct iau2_exc, drive) == 5 &&
	       offsetof(struct iau2_exc, notices) == 6 && offsetof(struct iau2_exc, half) == 7 &&
	       offsetof(struct iau2_exc, line) == 8 && offsetof(struct iau2_exc, timeouts) == 12, "exception words");
#define IAU2_W1(cdw0, status, cb_idx, flags) ((uint64_t)(uint32_t)(cdw0) | (uint64_t)(uint16_t)(status) << 32 | \
					      (uint64_t)(uint8_t)(cb_idx) << 48 | (uint64_t)(uint8_t)(flags) << 56)

static inline uint64_t
ld8(const void *p)
{
	return __atomic_load_n((const uint64_t *)p, __ATOMIC_RELAXED);	/* relaxed: never merged into a wider access */
}

static inline void
st8(void *p, uint64_t v)
{
	__atomic_store_n((uint64_t *)p, v, __ATOMIC_RELAXED);
}

/* Stage need (1 or 2) positions (words w0..w3) in the core's line at time now (spec 3d send rule); -1 when they do not
 * fit: a line with too few positions left is closed (padded, due at once), so an exception never straddles two lines.
 * Priority (spec 3f): the finisher and intake rejections leave the room that the watchdog and control (low) reserved
 * in the line after the one theirs did not fit, so a finisher that fills every line cannot starve them; the
 * reservation lasts that one line (D-038 correction), so a record no longer needed does not shrink every later line. */
static int
iau2_stage(struct iau2 *a, struct iau2_stage *s, uint64_t w0, uint64_t w1, uint64_t w2, uint64_t w3, unsigned need,
	   uint64_t now, int low)
{
	uint64_t due;

	if (s->n + need > 4) {
		s->n = 4;
		s->resv_next = low && need > s->resv_next ? (uint8_t)need : s->resv_next;
		return -1;
	}
	if (!low && s->n + need + s->resv > 4) {
		return -1;	/* reserved: the line stays open for the watchdog or control */
	}
	s->resv = low ? 0 : s->resv;
	if (s->n == 0) {
		s->first_ns = now;
	}
	/* the core's previous record more than hold_ns ago (or none): at once; else hold_ns after the line's first */
	due = !s->seen || now - s->last_ns > a->cfg.hold_ns ? now : s->first_ns + a->cfg.hold_ns;
	s->due_ns = s->n == 0 || due < s->due_ns ? due : s->due_ns;
	st8(&s->pos[s->n], w0);
	st8((uint8_t *)&s->pos[s->n] + 8, w1);
	if (need == 2) {
		st8(&s->pos[s->n + 1], w2);
		st8((uint8_t *)&s->pos[s->n + 1] + 8, w3);
	}
	s->n += need;
	s->last_ns = now;
	s->seen = 1;
	return 0;
}

/* The finisher's records (completions, watchdog, control) to the core's record writer: staged at once, or (3 roles) put
 * in the core's queue, released by iau2_publish; -1 when they do not fit (the queue's last IAU2_FQ_LOW positions only
 * for low, the watchdog and control: as the line reservation, a finisher that fills the queue cannot starve them). */
static int
iau2_fput(struct iau2 *a, unsigned core, uint64_t w0, uint64_t w1, uint64_t w2, uint64_t w3, unsigned need, uint64_t now,
	  int low)
{
	uint32_t n = a->finish.fq_n[core], lim = low ? IAU2_FQ_N : IAU2_FQ_N - IAU2_FQ_LOW;
	struct iau2_rec *q = a->fq[core];

	if (!a->cfg.r_thread) {
		return iau2_stage(a, &a->stage[core], w0, w1, w2, w3, need, now, low);
	}
	/* the writer's count read again only when the last reading leaves no room */
	if (n + need - a->finish.fq_seen[core] > lim &&
	    n + need - (a->finish.fq_seen[core] = __atomic_load_n(&a->fq_taken[core], __ATOMIC_ACQUIRE)) > lim) {
		return -1;
	}
	st8(&q[n % IAU2_FQ_N], w0);
	st8((uint8_t *)&q[n % IAU2_FQ_N] + 8, w1 | (low ? (uint64_t)IAU2_QF_LOW << 56 : 0));
	if (need == 2) {
		st8(&q[(n + 1) % IAU2_FQ_N], w2);
		st8((uint8_t *)&q[(n + 1) % IAU2_FQ_N] + 8, w3);
	}
	a->finish.fq_n[core] = n + need;
	a->finish.fq_mask |= 1u << core;
	return 0;
}

static inline int
iau2_detached(const struct iau2 *a, unsigned core)
{
	return __atomic_load_n(&a->finish.detached[core], __ATOMIC_ACQUIRE);
}

/* Record writer, 3 roles: the finisher's released records of the core, in order, into its staging line while they fit
 * (as the finisher staged them with 2 roles; arrival = now). A detaching core's are dropped, as its line with 2 roles,
 * and the DETACH mark resets its record writer state (the finisher counts the DETACH taken once the writer took it). */
static void
iau2_fq_take(struct iau2 *a, unsigned core, uint64_t now)
{
	struct iau2_stage *s = &a->stage[core];
	uint32_t t0 = a->fq_taken[core], t = t0, end = __atomic_load_n(&a->fq_pushed[core], __ATOMIC_ACQUIRE);
	const uint8_t *r, *r2;
	uint64_t w1;
	unsigned need;
	int det;

	if (t == end) {
		return;
	}
	det = iau2_detached(a, core);	/* after `end`: a released mark comes with its detached flag */
	for (; t != end; t += need) {
		r = (const uint8_t *)&a->fq[core][t % IAU2_FQ_N];
		w1 = ld8(r + 8);
		need = w1 >> 56 & IAU2_RF_EXC ? 2 : 1;
		if (!(w1 >> 56 & IAU2_RF_VALID)) {	/* the DETACH mark (a reset as at DETACH's end with 2 roles) */
			*s = (struct iau2_stage) {
				.rec_lines = IAU2_REC_LINES,
				.rej_taken = __atomic_load_n(&a->submit.rej_pushed[core], __ATOMIC_ACQUIRE),
			};
			continue;
		}
		if (det) {
			continue;
		}
		r2 = (const uint8_t *)&a->fq[core][(t + 1) % IAU2_FQ_N];
		if (iau2_stage(a, s, ld8(r), w1 & ~((uint64_t)IAU2_QF_LOW << 56), need == 2 ? ld8(r2) : 0,
			       need == 2 ? ld8(r2 + 8) : 0, need, now, (w1 >> 56 & IAU2_QF_LOW) != 0) != 0) {
			break;
		}
	}
	if (t != t0) {
		__atomic_store_n(&a->fq_taken[core], t, __ATOMIC_RELEASE);	/* the positions free for the finisher */
	}
}

/* Stage slot s's record in its core's line: plain (1 position) or, with kind, a two-position exception naming the
 * slot; -1 when it does not fit. */
static int
iau2_stage_slot(struct iau2 *a, uint32_t s, uint32_t cdw0, uint16_t status, uint8_t kind, uint64_t now, int low)
{
	const struct iau2_ret *m = &a->sl[s].ret;
	uint64_t x0 = 0, x1 = 0;
	uint8_t notices = 0, timeouts = 0;

	if (kind == IAU2_X_ERROR || kind == IAU2_X_TIMEOUT) {	/* iau2_notice() counts it once staged */
		notices = (uint8_t)(a->notices[s] + (a->notices[s] != UINT8_MAX));
		timeouts = (uint8_t)(a->timeouts[s] + (kind == IAU2_X_TIMEOUT && a->timeouts[s] != UINT8_MAX));
	}
	if (kind) {	/* struct iau2_exc: slot, kind, drive, notices; timeouts */
		x0 = s | (uint64_t)kind << 32 | (uint64_t)m->drive << 40 | (uint64_t)notices << 48;
		x1 = (uint64_t)timeouts << 32;
	}
	return iau2_fput(a, m->core, m->cb_arg,
			 IAU2_W1(cdw0, status, m->cb_idx, IAU2_RF_VALID | (kind ? IAU2_RF_EXC : 0)), x0, x1, kind ? 2 : 1, now,
			 low);
}

/* An exception that invites the core's RETRY or GIVEUP (spec 3e): the slot is held until then. */
static void
iau2_notice(struct iau2 *a, uint32_t s, uint8_t st)
{
	st_set(a, s, st | IAU2_RS_PARKED | IAU2_RS_NOTICE);
	a->notices[s] += a->notices[s] != UINT8_MAX;
	__atomic_store_n(&a->noticed[s], (uint8_t)(a->noticed[s] + 1), __ATOMIC_RELEASE);
}

/* Slot s's final record went out (st its state before): freed, or, when its notice reached the core, held until the
 * core's decision, which then only frees it (D-038 correction: a decision never reaches a reused slot). */
static void
iau2_ended(struct iau2 *a, uint32_t s, uint8_t st)
{
	if (st & IAU2_RS_NOTICE) {
		st_set(a, s, (st & ~IAU2_RS_OUT) | IAU2_RS_CB);
	} else {
		slot_free(a, s);
	}
}

/* Spec 3d steps 4-7 and 3e for a completion of in-use slot s at its drive; -1 when its record does not fit. */
static int
iau2_complete(struct iau2 *a, uint32_t s, const struct spdk_nvme_cpl *c, uint64_t now)
{
	uint8_t st = st_get(a, s);
	uint16_t status = c->status_raw & ~1u;
	int detached = iau2_detached(a, a->sl[s].ret.core);

	if (st & IAU2_RS_CB) {	/* called back: quarantined (now free) or done awaiting the decision (a duplicate) */
		if ((st & (IAU2_RS_NOTICE | IAU2_RS_OUT)) == (IAU2_RS_NOTICE | IAU2_RS_OUT)) {
			st_set(a, s, st & ~IAU2_RS_OUT);	/* a dead drive's: no longer at the drive, the decision frees */
			a->finish.late++;
		} else if (st & IAU2_RS_NOTICE) {
			a->finish.dropped++;
		} else {
			slot_free(a, s);
			a->finish.late++;
		}
		return 0;
	}
	/* parked and no decision taken: a timed-out IO's late completion is its outcome, delivered now (the slot is held
	 * for the decision, which then frees it); else a duplicate or a drive being reset */
	if ((st & IAU2_RS_PARKED) && !((st & IAU2_RS_NOTICE) &&
				       __atomic_load_n(&a->decided[s], __ATOMIC_ACQUIRE) == a->noticed[s])) {
		if ((st & (IAU2_RS_NOTICE | IAU2_RS_OUT)) != (IAU2_RS_NOTICE | IAU2_RS_OUT)) {
			a->finish.dropped++;
			return 0;
		}
		if (!detached && iau2_stage_slot(a, s, c->cdw0, status, 0, now, 0) != 0) {
			return -1;
		}
		iau2_ended(a, s, st);
		a->finish.late++;
		return 0;
	}
	/* steps 4, 5, 7 (also for a slot whose decision was taken: its resent or awaited command answered): the record
	 * from the return memory, staged before the slot can be reused; a detached core's slot frees silently */
	if (detached) {
		slot_free(a, s);
	} else if (spdk_nvme_cpl_is_error(c)) {
		if (iau2_stage_slot(a, s, c->cdw0, status, IAU2_X_ERROR, now, 0) != 0) {
			return -1;
		}
		iau2_notice(a, s, st & (IAU2_RS_TICK | IAU2_RS_POOL));
	} else {
		if (iau2_stage_slot(a, s, c->cdw0, status, 0, now, 0) != 0) {
			return -1;
		}
		slot_free(a, s);	/* step 6 */
	}
	return 0;
}

void
iau2_finish_prefetch(struct iau2 *a, unsigned queue, unsigned n)
{
	const struct spdk_nvme_cpl *f;
	uint32_t done = a->finish.completed[queue], k;

	for (k = 0; k < n && (f = iau2_cq_entry(a, queue, done + k)) != NULL; k++) {
		iau2_pf_slot(a, f->cid);
	}
}

int
iau2_finish_poll(struct iau2 *a, unsigned queue, uint64_t now_ns)
{
	uint32_t done = a->finish.completed[queue], slot, head = a->finish.sq_head[queue], sqhd = head, d;
	uint32_t dropped = a->finish.dropped;	/* this half is its only writer */
	unsigned drive = queue / a->cfg.queues_per_drive;
	const struct spdk_nvme_cpl *e, *f;
	struct spdk_nvme_cpl c;
	int got = 0;

	assert(queue < a->cfg.drives * a->cfg.queues_per_drive);
	iau2_finish_prefetch(a, queue, IAU2_PF);
	while ((e = iau2_cq_entry(a, queue, done)) != NULL) {
		if ((f = iau2_cq_entry(a, queue, done + IAU2_PF)) != NULL) {
			iau2_pf_slot(a, f->cid);
		}
		c = *e;
		slot = c.cid;
		/* step 3: a slot in use at this queue's drive (acquire: a stray id may name a slot being admitted) */
		if (slot >= a->cfg.slots || !__atomic_load_n(&a->sl[slot].in_use, __ATOMIC_ACQUIRE) ||
		    a->sl[slot].ret.drive != drive) {
			a->finish.dropped++;	/* a stray entry's sqhd is not taken (Task 14d review) */
		} else if (iau2_complete(a, slot, &c, now_ns) != 0) {
			break;	/* the line is full: it goes out first, this entry stays for the next poll */
		} else {
			sqhd = c.sqhd;
		}
		done++;
		got++;
	}
	/* step 2: positions freed and the entries consumed (queue room at intake, CQ head doorbell), once per call
	 * (Task 14c: a store per entry moved the line intake reads per IO). The head cumulative (Task 14d room cache):
	 * the drive's sqhd moved ahead by under P since the last one (intake keeps under P queued). A stale sqhd, d behind,
	 * reads as P - d ahead and would leave the queue without room until its reset: a move beyond the announced
	 * commands (the drive reads no other) is not taken (Task 14d review) */
	if (got != 0) {
		d = (sqhd - head) & (a->cfg.positions - 1);	/* this half is the head's only writer */
		if (d != 0 && (int32_t)(__atomic_load_n(&a->submit.announced[queue], __ATOMIC_ACQUIRE) - head - d) >= 0) {
			__atomic_store_n(&a->finish.sq_head[queue], head + d, __ATOMIC_RELEASE);
		}
		__atomic_store_n(&a->finish.completed[queue], done, __ATOMIC_RELEASE);
		a->finish.strays[queue] += a->finish.dropped - dropped;	/* entries of no command: no room freed */
	}
	iau2_publish(a);	/* before the glue sends the records: a host that saw one finds its slot free */
	return got;
}

int
iau2_cq_doorbell(struct iau2 *a, unsigned queue)
{
	uint32_t done = a->finish.completed[queue], n = done - a->finish.cq_rung[queue], lim = a->cfg.positions / 2;

	assert(queue < a->cfg.drives * a->cfg.queues_per_drive);
	/* min(64, P / 2): a queue of 64 positions or fewer is not left without head reports while busy */
	if (n == 0 || (n < (lim < 64 ? lim : 64) && iau2_cq_entry(a, queue, done) != NULL)) {
		return -1;
	}
	a->finish.cq_rung[queue] = done;
	a->finish.rung_cmds[queue] = done - a->finish.strays[queue];
	return (int)(done & (a->cfg.positions - 1));
}

void
iau2_cq_doorbell_done(struct iau2 *a, unsigned queue)
{
	/* release: intake counts these completions as free queue room only once the drive has the head; the head counts
	 * the strays too (the drive's CQ), the room only its commands' (Task 14d step 4: a stray overstated it) */
	__atomic_store_n(&a->finish.cq_reported[queue], a->finish.rung_cmds[queue], __ATOMIC_RELEASE);
}

int
iau2_reject_push(struct iau2 *a, unsigned core, const struct iau2_rec rec[2])
{
	uint32_t n = a->submit.rej_pushed[core];

	assert(core < a->cfg.cores);
	if (n - __atomic_load_n(&a->stage[core].rej_taken, __ATOMIC_ACQUIRE) == IAU2_REJ_N) {
		return -EAGAIN;
	}
	memcpy(a->rej[core][n % IAU2_REJ_N], rec, sizeof(a->rej[core][0]));
	__atomic_store_n(&a->submit.rej_pushed[core], n + 1, __ATOMIC_RELEASE);
	return 0;
}

/* The fetched count the core may be told (iau2_abi.h, Task 12b): below the line of the oldest BUSY that would follow
 * the count, the first staged from position `from` on or else the first in the mailbox (rejections are staged in ring
 * order; a line already reported, i.e. a rejection without a position, is not held back). */
static uint32_t
iau2_fetch_cap(const struct iau2 *a, unsigned core, uint32_t fetched, unsigned from)
{
	const struct iau2_stage *s = &a->stage[core];
	const struct iau2_rec *r = NULL;
	struct iau2_exc x;
	uint32_t t, end;
	unsigned i;

	for (i = from; i < s->n && r == NULL; i++) {
		if (s->pos[i].flags & IAU2_RF_EXC) {
			memcpy(&x, &s->pos[++i], sizeof(x));
			r = x.kind == IAU2_X_BUSY ? &s->pos[i - 1] : NULL;
		}
	}
	end = r == NULL ? __atomic_load_n(&a->submit.rej_pushed[core], __ATOMIC_ACQUIRE) : s->rej_taken;
	for (t = s->rej_taken; t != end && r == NULL; t++) {	/* at most IAU2_REJ_N; a BAD one hides nothing */
		memcpy(&x, &a->rej[core][t % IAU2_REJ_N][1], sizeof(x));
		r = x.kind == IAU2_X_BUSY ? a->rej[core][t % IAU2_REJ_N] : NULL;
	}
	if (r != NULL && (int32_t)(fetched - x.line) > 0 && (int32_t)(x.line - s->fetched_sent) >= 0) {
		return x.line;
	}
	return fetched;
}

/* The fetched count (when it moved since the last report) and up to max rejections from the mailbox, staged. */
static void
iau2_stage_side(struct iau2 *a, unsigned core, uint32_t fetched, unsigned max, uint64_t now)
{
	struct iau2_stage *s = &a->stage[core];
	uint32_t taken = s->rej_taken;
	const struct iau2_rec *r;

	if (s->fpos == 0 && iau2_fetch_cap(a, core, fetched, s->n) != s->fetched_sent &&
	    iau2_stage(a, s, 0, IAU2_W1(0, 0, 0, IAU2_RF_VALID | IAU2_RF_FETCHED), 0, 0, 1, now, 0) == 0) {
		s->fpos = s->n;
	}
	while (max-- > 0 && taken != __atomic_load_n(&a->submit.rej_pushed[core], __ATOMIC_ACQUIRE) &&
	       (r = a->rej[core][taken % IAU2_REJ_N],
		iau2_stage(a, s, ld8(r), ld8((const uint8_t *)r + 8), ld8(r + 1), ld8((const uint8_t *)(r + 1) + 8), 2,
			   now, 0) == 0)) {
		__atomic_store_n(&s->rej_taken, ++taken, __ATOMIC_RELEASE);
	}
}

int
iau2_line_ready(struct iau2 *a, unsigned core, uint64_t now_ns, uint8_t line[64])
{
	struct iau2_stage *s = &a->stage[core];
	uint64_t w0, w1;
	uint32_t fetched, i;
	int idx, second = 0;

	assert(core < a->cfg.cores);
	if (a->cfg.r_thread) {
		iau2_fq_take(a, core, now_ns);	/* 3 roles: the finisher's records first, as it staged them with 2 */
	}
	if (iau2_detached(a, core)) {
		return -1;
	}
	fetched = __atomic_load_n(&a->submit.fetched[core], __ATOMIC_ACQUIRE);
	/* staging priority (spec 3f): the finisher staged during the poll, then the count and intake rejections */
	iau2_stage_side(a, core, fetched, IAU2_REJ_N, now_ns);
	if (s->n == 0 || (s->n < 4 && now_ns < s->due_ns)) {
		return -1;
	}
	if (s->fpos) {	/* the latest count, held below a BUSY that follows it */
		s->fetched_sent = iau2_fetch_cap(a, core, fetched, s->fpos);
	}
	/* the line by 8-byte words (see ld8): LAP in each record's flags, not in an exception's second position; the
	 * FETCHED record's cdw0 = the count; the stage zeroed (positions not staged are padding) */
	assert(((uintptr_t)line & 7) == 0);
	for (i = 0; i < 4; i++) {
		w0 = ld8(&s->pos[i]);
		w1 = ld8((uint8_t *)&s->pos[i] + 8);
		if (second) {
			second = 0;
		} else if (w1 >> 56 & IAU2_RF_VALID) {
			if (i + 1 == s->fpos) {
				w1 = (w1 & ~(uint64_t)UINT32_MAX) | s->fetched_sent;
			}
			w1 |= s->lap ? (uint64_t)IAU2_RF_LAP << 56 : 0;
			second = (w1 >> 56 & IAU2_RF_EXC) != 0;
		}
		st8(line + 16 * i, w0);	/* 8-byte stores: iau2_line_store reads them so */
		st8(line + 16 * i + 8, w1);
		st8(&s->pos[i], 0);
		st8((uint8_t *)&s->pos[i] + 8, 0);
	}
	s->n = 0;
	s->fpos = 0;
	s->resv = s->resv_next;
	s->resv_next = 0;
	idx = (int)s->idx;
	if (++s->idx >= s->rec_lines) {
		s->idx = 0;
		s->lap ^= 1;
	}
	/* the next line opens with the count (if it changed) and one rejection: a finisher that fills every line before
	 * the record writer runs cannot starve them */
	iau2_stage_side(a, core, fetched, 1, now_ns);
	return idx;
}

int
iau2_watchdog(struct iau2 *a, uint64_t now_ns, unsigned budget)
{
	uint32_t tick, s;
	uint8_t st;
	int got = 0;

	if (a->cfg.tick_ns == 0) {
		return 0;
	}
	tick = (uint32_t)(now_ns / a->cfg.tick_ns);
	if (tick != a->finish.tick) {	/* stored only when it moves: admission reads the line per IO */
		__atomic_store_n(&a->finish.tick, tick, __ATOMIC_RELAXED);	/* admission stamps new slots with it */
	}
	for (; budget > 0; budget--) {
		s = a->finish.sweep;
		/* acquire: admission wrote the slot's memories before its in-use byte */
		if (__atomic_load_n(&a->sl[s].in_use, __ATOMIC_ACQUIRE) &&
		    !((st = st_get(a, s)) & (IAU2_RS_PARKED | IAU2_RS_CB)) && ((tick - st) & IAU2_RS_TICK) >= 2) {
			if (iau2_detached(a, a->sl[s].ret.core)) {
				st_set(a, s, st | IAU2_RS_CB);	/* an orphan: quarantined, no record */
				a->finish.quarantined++;
			} else if (iau2_stage_slot(a, s, 0, 0, IAU2_X_TIMEOUT, now_ns, 1) != 0) {
				break;	/* the core's line is full: this slot again once it went out */
			} else {
				iau2_notice(a, s, st | IAU2_RS_OUT);
				a->timeouts[s] += a->timeouts[s] != UINT8_MAX;
				a->finish.timeouts++;
				got++;
			}
		}
		a->finish.sweep = s + 1 == a->cfg.slots ? 0 : s + 1;
	}
	a->finish.wd_stopped = budget != 0;	/* stopped at a full line (queue): the glue calls again */
	iau2_publish(a);	/* 3 roles: its records to the writer */
	return got;
}

/* A control command's answer record (iau2_abi.h): plain, to the core that sent it; -1 when it does not fit. */
static int
iau2_answer(struct iau2 *a, const struct iau2_ctl *e, uint32_t cdw0, uint16_t status, uint64_t now)
{
	return iau2_detached(a, e->core) ? 0 : iau2_fput(a, e->core, e->arg, IAU2_W1(cdw0, status, e->cb_idx, IAU2_RF_VALID),
			0, 0, 1, now, 1);
}

static int
iau2_app_full(const struct iau2 *a)
{
	return a->finish.app_pushed - __atomic_load_n(&a->submit.app_taken, __ATOMIC_ACQUIRE) == a->cfg.slots;
}

/* Hand the submit half a requeue entry; the caller checked iau2_app_full. */
static void
iau2_app_push(struct iau2 *a, uint8_t kind, uint8_t drive, uint32_t slot)
{
	uint32_t n = a->finish.app_pushed;

	a->app[n % a->cfg.slots] = (struct iau2_app) { .slot = slot, .gen = a->finish.downs[drive], .kind = kind,
						       .drive = drive };
	__atomic_store_n(&a->finish.app_pushed, n + 1, __ATOMIC_RELEASE);
}

/* The drive's queues as after its reset (iau2_control_poll's precondition: the drive touches none of them): the
 * completion half's words, the completion queues, the drive-face words; the submit half resets its own at
 * IAU2_APP_RESET. */
static void
iau2_queues_reset(struct iau2 *a, unsigned drive)
{
	uint32_t p = a->cfg.positions, q;

	for (q = drive * a->cfg.queues_per_drive; q < (drive + 1) * a->cfg.queues_per_drive; q++) {
		a->face[q].read_upto = a->face[q].cq_written = 0;
		a->finish.completed[q] = a->finish.cq_rung[q] = a->finish.strays[q] = a->finish.rung_cmds[q] = 0;
		__atomic_store_n(&a->finish.sq_head[q], 0, __ATOMIC_RELEASE);
		__atomic_store_n(&a->finish.cq_reported[q], 0, __ATOMIC_RELEASE);
		memset(&a->cq[q * p], 0, p * sizeof(*a->cq));
	}
}

/* A dead drive's DRIVE_GIVEUP_ALL: mark its slots never announced (IAU2_RS_WAIT; the drive is down, so its order
 * lists no longer move: announce is off and every re-append is stale or gated). The tail stays until the drive's reset,
 * so a later GIVEUP_ALL finds positions whose slots were freed since: only a slot in use at this drive and not yet
 * called back is one of them (a dead drive takes no new IO). */
static void
iau2_mark_waiting(struct iau2 *a, unsigned drive)
{
	uint32_t p = a->cfg.positions, q, i, s;

	for (q = drive * a->cfg.queues_per_drive; q < (drive + 1) * a->cfg.queues_per_drive; q++) {
		for (i = __atomic_load_n(&a->submit.announced[q], __ATOMIC_ACQUIRE);
		     i != __atomic_load_n(&a->submit.appended[q], __ATOMIC_ACQUIRE); i++) {
			s = a->order[q * p + (i & (p - 1))];
			if (__atomic_load_n(&a->sl[s].in_use, __ATOMIC_ACQUIRE) && a->sl[s].ret.drive == drive &&
			    !(st_get(a, s) & IAU2_RS_CB)) {
				st_set(a, s, st_get(a, s) | IAU2_RS_WAIT);
			}
		}
	}
}

/* One slot of a walk (spec 3e: drive down, try all again, give all up, detach); -1 to wait (a full line or requeue
 * ring) and visit this slot again. */
static int
iau2_walk_slot(struct iau2 *a, const struct iau2_ctl *e, uint32_t s, uint64_t now)
{
	const struct iau2_ret *m = &a->sl[s].ret;
	uint8_t st;

	if (!__atomic_load_n(&a->sl[s].in_use, __ATOMIC_ACQUIRE) ||
	    (e->op == IAU2_OP_DETACH ? m->core != e->core : m->drive != e->drive)) {
		return 0;
	}
	st = st_get(a, s);
	switch (e->op) {
	case IAU2_OP_DRIVE_DOWN:	/* waiting for or at the drive: parked until its reset */
		if (!(st & (IAU2_RS_PARKED | IAU2_RS_CB))) {
			st_set(a, s, st | IAU2_RS_PARKED);
			a->finish.wn++;
		}
		return 0;
	case IAU2_OP_DETACH:
		if ((st & (IAU2_RS_NOTICE | IAU2_RS_OUT)) == IAU2_RS_NOTICE) {
			slot_free(a, s);	/* done, or awaiting with no command at the drive */
		} else if ((st & (IAU2_RS_CB | IAU2_RS_NOTICE)) != IAU2_RS_CB) {	/* an orphan: freed silently at its
											   completion or its drive's reset */
			st_set(a, s, (st & ~(IAU2_RS_NOTICE | IAU2_RS_OUT)) | IAU2_RS_CB);
			a->finish.quarantined++;
		}
		return 0;
	}
	if (a->finish.dead) {	/* DRIVE_GIVEUP_ALL of a dead drive (D-039): no reset, so nothing at the drive is freed */
		if (st & IAU2_RS_CB) {
			return 0;	/* called back already: stays as it is */
		}
		if (!iau2_detached(a, m->core) && iau2_stage_slot(a, s, 0, e->status, 0, now, 1) != 0) {
			return -1;
		}
		if (st & IAU2_RS_WAIT) {	/* never announced */
			iau2_ended(a, s, st & ~IAU2_RS_WAIT);
		} else if (st & IAU2_RS_NOTICE) {	/* held for the decision; OUT: it may be at the drive */
			st_set(a, s, st | IAU2_RS_CB);
		} else {	/* may be at the drive: quarantined until its late completion or the drive's reset */
			st_set(a, s, (st & (IAU2_RS_TICK | IAU2_RS_POOL)) | IAU2_RS_CB);
			a->finish.quarantined++;
		}
		a->finish.wn++;
		return 0;
	}
	if (st & IAU2_RS_CB) {	/* the drive's reset frees a slot whose callback ran (one awaiting a decision: held) */
		iau2_ended(a, s, st);
		return 0;
	}
	if (e->op == IAU2_OP_DRIVE_RETRY_ALL) {
		if (iau2_app_full(a)) {
			return -1;
		}
		/* before the handoff: its resent command may complete as soon as the submit half appends it; one whose notice
		 * awaits the core's decision stays parked as if timed out at the drive (D-038 correction) */
		st_set(a, s, st & IAU2_RS_NOTICE ? st | IAU2_RS_OUT : (st & IAU2_RS_POOL) | (a->finish.tick & IAU2_RS_TICK));
		iau2_app_push(a, IAU2_APP_SLOT, e->drive, s);
	} else {	/* the descriptor's status, as a dead drive's give-up (Task 12c: the host passes native SPDK's) */
		if (!iau2_detached(a, m->core) && iau2_stage_slot(a, s, 0, e->status, IAU2_X_ABORTED, now, 1) != 0) {
			return -1;
		}
		iau2_ended(a, s, st);
	}
	a->finish.wn++;
	return 0;
}

/* Execute control entry e (spec 3e); 0 done, -1 to wait (a full line, the requeue ring, the walk budget). */
static int
iau2_exec(struct iau2 *a, const struct iau2_ctl *e, uint64_t now, unsigned *budget)
{
	uint32_t s = e->n;
	uint8_t st;

	if (e->op == IAU2_OP_RETRY || e->op == IAU2_OP_GIVEUP) {
		st = st_get(a, s);
		/* the exception it answered is still the slot's latest; else the slot completed meanwhile (its resent or
		 * awaited command answered) or a drive command decided for it */
		if (!__atomic_load_n(&a->sl[s].in_use, __ATOMIC_ACQUIRE) || !(st & IAU2_RS_NOTICE) || a->noticed[s] != e->ep) {
			return 0;
		}
		if ((st & (IAU2_RS_CB | IAU2_RS_OUT)) == (IAU2_RS_CB | IAU2_RS_OUT)) {	/* a dead drive gave it up and may
											   hold it: quarantined */
			st_set(a, s, (st & (IAU2_RS_TICK | IAU2_RS_POOL)) | IAU2_RS_CB);
			a->finish.quarantined++;
		} else if (st & IAU2_RS_CB) {	/* its late completion was the final record: the decision only frees */
			slot_free(a, s);
		} else if (e->op == IAU2_OP_RETRY) {	/* resent at intake, or left at the drive: a fresh stamp */
			st_set(a, s, (st & IAU2_RS_POOL) | (a->finish.tick & IAU2_RS_TICK));
		} else if (!iau2_detached(a, e->core) && iau2_stage_slot(a, s, (uint32_t)e->arg, e->status, 0, now, 1) != 0) {
			return -1;	/* GIVEUP: cdw0 = the descriptor's buf (the ERROR notice's, Task 12b) */
		} else if (st & IAU2_RS_OUT) {	/* quarantined: the drive may still answer (spec 3e exactly-once rule) */
			st_set(a, s, (st & (IAU2_RS_TICK | IAU2_RS_POOL)) | IAU2_RS_CB);
			a->finish.quarantined++;
		} else {
			slot_free(a, s);
		}
		return 0;
	}
	if (e->op == IAU2_OP_ABORT) {	/* the IOs taken out at intake, never announced: ended now */
		for (; a->finish.wn < e->n; a->finish.wn++, a->finish.cancel_taken++) {
			s = a->cancel[a->finish.cancel_taken % a->cfg.slots];
			st = st_get(a, s);
			if (!(st & IAU2_RS_CB) && !iau2_detached(a, e->core) &&
			    iau2_stage_slot(a, s, 0, IAU2_STATUS(SPDK_NVME_SC_ABORTED_BY_REQUEST, 1), IAU2_X_ABORTED,
					    now, 1) != 0) {
				return -1;
			}
			iau2_ended(a, s, st);	/* a timed-out one may hold a notice */
		}
		return iau2_answer(a, e, e->n == 0, __atomic_load_n(&a->drive[e->drive].attached, __ATOMIC_ACQUIRE) ? 0 :
				   IAU2_STATUS(SPDK_NVME_SC_INVALID_NAMESPACE_OR_FORMAT, 1), now);
	}
	if (a->finish.phase == 0) {	/* the walk commands: start */
		a->finish.status = 0;
		/* (the target's drive) no fresh queue set it has not reset yet: RETRY_ALL refused, GIVEUP_ALL without reset */
		a->finish.dead = (e->op == IAU2_OP_DRIVE_RETRY_ALL || e->op == IAU2_OP_DRIVE_GIVEUP_ALL) &&
				 (e->n == IAU2_NONE || (e->n != 0 && e->n == a->finish.reset[e->drive]));
		if (e->op != IAU2_OP_DETACH && !__atomic_load_n(&a->drive[e->drive].attached, __ATOMIC_ACQUIRE)) {
			a->finish.status = IAU2_STATUS(SPDK_NVME_SC_INVALID_NAMESPACE_OR_FORMAT, 1);
		} else if (e->op != IAU2_OP_DRIVE_DOWN && e->op != IAU2_OP_DETACH &&
			   (!a->finish.down[e->drive] || (e->op == IAU2_OP_DRIVE_RETRY_ALL && a->finish.dead))) {
			a->finish.status = IAU2_STATUS(SPDK_NVME_SC_COMMAND_SEQUENCE_ERROR, 1);
		} else if (e->op == IAU2_OP_DRIVE_GIVEUP_ALL && a->finish.dead) {
			iau2_mark_waiting(a, e->drive);	/* D-039: give all up, reset nothing, the drive stays down */
		} else if (e->op == IAU2_OP_DRIVE_DOWN) {
			a->finish.down[e->drive] = 1;
			a->finish.downs[e->drive]++;
		} else if (e->op == IAU2_OP_DETACH) {
			__atomic_store_n(&a->finish.detached[e->core], 1, __ATOMIC_RELEASE);
		} else if (iau2_app_full(a)) {
			return -1;
		} else {
			iau2_queues_reset(a, e->drive);
			a->finish.reset[e->drive] = e->n;
			iau2_app_push(a, IAU2_APP_RESET, e->drive, e->n);	/* slot: the fresh set reset */
		}
		a->finish.phase = a->finish.status ? 3 : 1;
	}
	for (; a->finish.phase == 1 && a->finish.walk < a->cfg.slots; a->finish.walk++, (*budget)--) {
		if (*budget == 0 || iau2_walk_slot(a, e, a->finish.walk, now) != 0) {
			return -1;
		}
	}
	if (a->finish.phase == 1) {	/* the walk is done: once */
		if ((e->op == IAU2_OP_DRIVE_RETRY_ALL || e->op == IAU2_OP_DRIVE_GIVEUP_ALL) && !a->finish.dead) {
			if (iau2_app_full(a)) {
				return -1;
			}
			iau2_app_push(a, IAU2_APP_UP, e->drive, 0);
			a->finish.down[e->drive] = 0;
		} else if (e->op == IAU2_OP_DETACH && !a->cfg.r_thread) {	/* the core number may register again */
			a->stage[e->core] = (struct iau2_stage) {
				.rec_lines = IAU2_REC_LINES,
				.rej_taken = __atomic_load_n(&a->submit.rej_pushed[e->core], __ATOMIC_ACQUIRE),
			};
			__atomic_store_n(&a->finish.detached[e->core], 0, __ATOMIC_RELEASE);
		} else if (e->op == IAU2_OP_DETACH) {	/* 3 roles: the writer resets the core at this mark */
			if (iau2_fput(a, e->core, 0, 0, 0, 0, 1, now, 1) != 0) {
				return -1;
			}
			a->finish.phase = 2;
			return -1;	/* released by the control poll's publish */
		}
		a->finish.phase = 3;
	}
	if (a->finish.phase == 2) {	/* 3 roles, DETACH: done once the writer took the mark (and everything before it) */
		if (__atomic_load_n(&a->fq_taken[e->core], __ATOMIC_ACQUIRE) != a->finish.fq_n[e->core]) {
			return -1;
		}
		__atomic_store_n(&a->finish.detached[e->core], 0, __ATOMIC_RELEASE);	/* the core number may register again */
		a->finish.phase = 3;
	}
	return e->op == IAU2_OP_DETACH ? 0 : iau2_answer(a, e, a->finish.wn, a->finish.status, now);
}

int
iau2_control_poll(struct iau2 *a, uint64_t now_ns, unsigned budget)
{
	unsigned left = budget;
	int done = 0;

	while (a->finish.ctl_taken != __atomic_load_n(&a->submit.ctl_pushed, __ATOMIC_ACQUIRE) &&
	       iau2_exec(a, &a->ctl[a->finish.ctl_taken % IAU2_CTL_N], now_ns, &left) == 0) {
		a->finish.phase = 0;
		a->finish.walk = a->finish.wn = 0;
		iau2_publish(a);	/* the command's frees visible before it counts as taken */
		__atomic_store_n(&a->finish.ctl_taken, a->finish.ctl_taken + 1, __ATOMIC_RELEASE);
		done = 1;
	}
	iau2_publish(a);	/* a walk that stopped part way may have freed slots */
	return done || left != budget;
}
