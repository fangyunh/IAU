/* IAU2 model core (spdk/lib/nvmf/vfio_user_iau2_core.c), spec 3b: slots, free list, counters;
 * spec 3a step 5: intake checks, sharing, allocation; spec 3c: command responder, data pointers, page lists, announce;
 * spec 3d: completion receiver, finisher, record writer, line packing. */
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "spdk/nvme_spec.h"
#include "vfio_user_iau2_core.h"
#include "vfio_user_iau2.h"	/* (39b): the target's gate through the glue's ATTACH / DOWN requests */

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static struct iau2_cfg
cfg(uint32_t slots, uint32_t cores, uint32_t guarantee)
{
	struct iau2_cfg c = { .slots = slots, .cores = cores, .guarantee = guarantee };

	return c;
}

/* Task 14d step 2: the tests run in both modes set it; 1 = the record writer apart (3 roles), its records through the
 * finisher-to-writer queues (iau2_line_ready takes them). R_MODES: 2 where the test's finisher records (up to 4 at a
 * time) fit the queue's finisher part, else 1 (2 roles only; the iau2fq4 build) */
static uint8_t g_r;
#define R_MODES (IAU2_FQ_N - IAU2_FQ_LOW >= 4 ? 2 : 1)

static struct iau2_cfg
dcfg(uint32_t slots, uint32_t cores, uint32_t guarantee, uint32_t drives, uint32_t qpd, uint32_t positions)
{
	struct iau2_cfg c = cfg(slots, cores, guarantee);

	c.r_thread = g_r;
	c.drives = drives;
	c.queues_per_drive = qpd;
	c.positions = positions;
	return c;
}

static struct iau2_desc
dsc(uint8_t op, uint8_t flags, uint32_t drive, uint32_t count, uint8_t cb_idx)
{
	struct iau2_desc d = {
		.w0 = op | (uint64_t)flags << 8 | (uint64_t)drive << 16 | (uint64_t)(count - 1) << 24 | (uint64_t)cb_idx << 40,
		.lba = 0x1000u + cb_idx, .buf = 0x200000u, .cb_arg = 0xC0DE0000u + cb_idx,
	};

	return d;
}

/* NVMe status field, phase bit clear, generic command status, built through SPDK's own bit fields */
static uint16_t
st(uint8_t sc, int dnr)
{
	struct spdk_nvme_status s = { .sct = SPDK_NVME_SCT_GENERIC, .sc = sc, .dnr = dnr };
	uint16_t v;

	memcpy(&v, &s, sizeof(v));
	return v;
}

/* a two-position exception: VALID|EXC record echoing the callback, then no slot, the kind and the drive */
static int
rejected(const struct iau2_rec out[2], const struct iau2_desc *d, uint8_t kind, uint16_t status)
{
	struct iau2_exc x;

	memcpy(&x, &out[1], sizeof(x));
	return out[0].flags == (IAU2_RF_VALID | IAU2_RF_EXC) && out[0].cb_arg == d->cb_arg &&
	       out[0].cb_idx == (uint8_t)(d->w0 >> 40) && out[0].status == status && out[0].cdw0 == 0 &&
	       x.slot == IAU2_NONE && x.kind == kind && x.drive == ((d->w0 >> 16) & 0x7F);
}

/* the submit half's words (slot counter, free list head, counters, appended) before and after */
static unsigned char snap[sizeof(((struct iau2 *)0)->submit)];
static void
take(const struct iau2 *a)
{
	memcpy(snap, &a->submit, sizeof(snap));
}
static int
same(const struct iau2 *a)
{
	return memcmp(snap, &a->submit, sizeof(snap)) == 0;
}

/* in-use bits counted per core (all, and not charged to the pool: A-24) and for the pool must equal the counters */
static int
counts_ok(const struct iau2 *a)
{
	uint32_t n[IAU2_REG_MAX_CORES] = { 0 }, g[IAU2_REG_MAX_CORES] = { 0 }, pool = 0, s, c;

	for (s = 0; s < a->cfg.slots; s++) {
		if (a->sl[s].in_use) {
			n[a->sl[s].ret.core]++;
			g[a->sl[s].ret.core] += (a->sl[s].ret.state & IAU2_RS_POOL) == 0;
			pool += (a->sl[s].ret.state & IAU2_RS_POOL) != 0;
		}
	}
	for (c = 0; c < a->cfg.cores; c++) {
		if (n[c] != iau2_core_in_use(a, c) || g[c] != iau2_core_guar_in_use(a, c) || g[c] > a->cfg.guarantee) {
			return 0;
		}
	}
	return pool == iau2_pool_in_use(a);
}

static uint64_t rng = 0x2545F4914F6CDD1Dull;
static uint32_t
rnd(void)
{
	rng ^= rng << 13;
	rng ^= rng >> 7;
	rng ^= rng << 17;
	return (uint32_t)(rng >> 32);
}

/* (6) one thread allocates, one frees, through a single-producer single-consumer channel */
#define TT_N    1000000u
#define TT_KEEP 1000u
#define TT_CAP  4096u	/* = slots: in flight never exceeds it */
static struct iau2 tt;
static uint32_t tt_ch[TT_CAP], tt_w;
static uint8_t tt_owner[TT_CAP];	/* 1 while the slot is out: cleared before the free, checked after the alloc */

/* Native SPDK's commands (tests/realcore/iau2_golden_capture.c, run in the CUnit image against
 * .build/spdk-host-ut-p16a whose lib/nvme equals this checkout's): nsid 5, lba 0x123456789a, 512 B blocks;
 * cid, psdt and the data pointer are zero (set later by the PCIe transport). */
static const uint32_t golden[7][16] = {
	/* read 8 blocks, FUA | limited retry */
	{ 0x00000002, 0x00000005, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3456789a, 0x00000012, 0xc0000007, 0x00000000, 0x00000000, 0x00000000, },
	/* write 256 blocks, FUA */
	{ 0x00000001, 0x00000005, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3456789a, 0x00000012, 0x400000ff, 0x00000000, 0x00000000, 0x00000000, },
	/* compare 1 block, limited retry */
	{ 0x00000005, 0x00000005, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3456789a, 0x00000012, 0x80000000, 0x00000000, 0x00000000, 0x00000000, },
	/* write zeroes 65536 blocks, FUA | limited retry */
	{ 0x00000008, 0x00000005, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3456789a, 0x00000012, 0xc000ffff, 0x00000000, 0x00000000, 0x00000000, },
	/* verify 300 blocks */
	{ 0x0000000c, 0x00000005, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3456789a, 0x00000012, 0x0000012b, 0x00000000, 0x00000000, 0x00000000, },
	/* flush */
	{ 0x00000000, 0x00000005, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, },
	/* dataset management 3 ranges, integral read | deallocate */
	{ 0x00000009, 0x00000005, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000002, 0x00000005, 0x00000000, 0x00000000, 0x00000000, 0x00000000, },
};

/* the 64 bytes except the command id (bytes 2-3) and the data pointer (bytes 24-39), which have their own tests */
static int
golden_ok(const struct spdk_nvme_cmd *c, const uint32_t g[16])
{
	struct spdk_nvme_cmd t = *c;

	t.cid = 0;
	memset(&t.dptr, 0, sizeof(t.dptr));
	return memcmp(&t, g, sizeof(t)) == 0;
}

static int
zeroed(const struct spdk_nvme_cmd *c)
{
	static const struct spdk_nvme_cmd z;

	return memcmp(c, &z, sizeof(z)) == 0;
}

/* NVMe PRP rule: PRP1 = the buffer (to the end of its page), then whole pages, contiguous, from PRP2 (two pages) or
 * from the slot's computed list, until the transfer is covered exactly (no entry beyond it) */
static int
prp_covers(struct iau2 *a, const struct spdk_nvme_cmd *c, uint64_t buf, uint64_t len)
{
	uint64_t e[4096 / 8], next = (buf | 4095) + 1, covered = next - buf, n = 0, i;

	if (c->psdt != SPDK_NVME_PSDT_PRP || c->dptr.prp.prp1 != buf) {
		return 0;
	}
	if (covered >= len) {
		return c->dptr.prp.prp2 == 0;
	}
	if (covered + 4096 >= len) {
		return c->dptr.prp.prp2 == next;
	}
	n = (len - covered + 4095) / 4096;
	if (c->dptr.prp.prp2 != IAU2_LIST_ADDR(c->cid) || iau2_drive_read_list(a, a->sl[c->cid].ret.drive, c->cid, 0, n, e) != 0) {
		return 0;
	}
	for (i = 0; i < n; i++, next += 4096) {
		if (e[i] != next) {
			return 0;
		}
	}
	return 1;
}

/* pass-through accessor: host addresses are this process's addresses */
static unsigned ident_calls;	/* T9 review I5: intake reads a pass-through command, no drive thread does */
static void *
ident(void *ctx, unsigned core, uint64_t addr, size_t len)
{
	(void)ctx;
	(void)core;
	(void)len;
	ident_calls++;
	return (void *)(uintptr_t)addr;
}
static void *
unmapped(void *ctx, unsigned core, uint64_t addr, size_t len)
{
	(void)ctx;
	(void)core;
	(void)addr;
	(void)len;
	return NULL;
}

/* Task 6 helpers. The drive reads every announced command of queue q from its read position (two reads at the wrap). */
static unsigned
drive_read(struct iau2 *a, unsigned q, struct spdk_nvme_cmd *out)
{
	uint32_t p = a->cfg.positions, got = 0, pos, m;
	int k;

	do {
		pos = a->face[q].read_upto & (p - 1);
		m = p - pos;
		k = iau2_drive_read_sq(a, q, pos, m, out + got);
		got += k > 0 ? (uint32_t)k : 0;
	} while (k > 0 && (uint32_t)k == m);
	return got;
}

/* the drive's completion: its SQ head, generic status sc, cdw0 = the command's cdw10 (the test's IO number) */
static void
drive_cpl(struct iau2 *a, unsigned q, uint16_t cid, uint32_t cdw0, uint8_t sc)
{
	struct spdk_nvme_cpl k = { .cdw0 = cdw0, .sqhd = a->face[q].read_upto & (a->cfg.positions - 1), .cid = cid };

	k.status.sc = sc;
	CHECK(iau2_drive_write_cpl(a, q, &k) == 0);
}

/* core admits n reads to drive (queue drive x queues_per_drive): IO k has callback index cb + k, argument
 * 0xA000 + cb + k, starting block cb + k; announced and read by the drive, cmd[k] = its command */
static void
submit(struct iau2 *a, unsigned core, unsigned drive, unsigned n, unsigned cb, struct spdk_nvme_cmd *cmd)
{
	unsigned k, q = drive * a->cfg.queues_per_drive;
	struct iau2_rec out[2];
	struct iau2_desc d;

	for (k = 0; k < n; k++) {
		d = dsc(IAU2_OP_READ, 0, drive, 1, (uint8_t)(cb + k));
		d.lba = cb + k;
		d.cb_arg = 0xA000 + cb + k;
		CHECK(iau2_admit(a, core, &d, out) == IAU2_A_ADMITTED);
	}
	iau2_announce(a, q);
	CHECK(drive_read(a, q, cmd) == n);
}

static void
done(struct iau2 *a, unsigned q, const struct spdk_nvme_cmd *cmd, uint8_t sc)
{
	drive_cpl(a, q, cmd->cid, cmd->cdw10, sc);
}

static struct iau2_rec
pos(const uint8_t line[64], unsigned i)
{
	struct iau2_rec r;

	memcpy(&r, line + 16 * i, sizeof(r));
	return r;
}

/* position i is the record of submit()'s IO number cb, success */
static int
rec_ok(const uint8_t line[64], unsigned i, unsigned cb, uint8_t flags)
{
	struct iau2_rec r = pos(line, i);

	return r.cb_arg == 0xA000 + cb && r.cb_idx == (uint8_t)cb && r.cdw0 == cb && r.status == 0 && r.flags == flags;
}

/* positions from .. 3 are padding (all zero) */
static int
padded(const uint8_t line[64], unsigned from)
{
	unsigned i;

	for (i = 16 * from; i < 64; i++) {
		if (line[i]) {
			return 0;
		}
	}
	return 1;
}

/* Task 7 helpers. A control descriptor from the core: slot (lba), drive, status (w0 bits 24-39), callback index 0xEE,
 * cb_arg arg, answer argument (buf) 0xA45 (GIVEUP: cdw0 0) */
static struct iau2_desc
ctl(uint8_t op, uint64_t slot, unsigned drive, uint16_t status, uint64_t arg)
{
	struct iau2_desc d = { .w0 = op | (uint64_t)drive << 16 | (uint64_t)status << 24 | 0xEEull << 40,
			       .lba = slot, .buf = op == IAU2_OP_GIVEUP ? 0 : 0xA45, .cb_arg = arg };	/* GIVEUP: cdw0 */

	return d;
}

static enum iau2_admit_res
csend(struct iau2 *a, unsigned core, struct iau2_desc d)
{
	struct iau2_rec out[2];

	return iau2_admit(a, core, &d, out);
}

/* the records of every core's sent lines, in order: FETCHED skipped, an exception's second position alongside */
static struct { struct iau2_rec r; struct iau2_exc x; uint8_t core; } gv[8192];
static unsigned gn;

static unsigned
lines(struct iau2 *a, uint64_t now)
{
	unsigned core, i, n = 0;
	uint8_t line[64];
	struct iau2_rec r;
	uint32_t t;

	for (core = 0; core < a->cfg.cores; core++) {
		t = a->fq_taken[core];
		while (iau2_line_ready(a, core, now, line) >= 0) {
			n++;
			for (i = 0; i < 4 && ((r = pos(line, i)).flags & IAU2_RF_VALID) && gn < 8192; i++) {
				if (r.flags & IAU2_RF_FETCHED) {
					continue;
				}
				r.flags &= ~IAU2_RF_LAP;
				gv[gn].r = r;
				gv[gn].core = (uint8_t)core;
				memset(&gv[gn].x, 0, sizeof(gv[gn].x));
				if (r.flags & IAU2_RF_EXC) {
					memcpy(&gv[gn].x, line + 16 * ++i, sizeof(gv[gn].x));
				}
				gn++;
			}
		}
		n += a->fq_taken[core] != t;	/* 3 roles: records taken without a line (a DETACH mark) */
	}
	return n;
}

/* the completion half (finisher, doorbells, control) and the requeue until nothing moves; records collected in gv */
static void
pump(struct iau2 *a, uint64_t now)
{
	unsigned k, q, w;

	for (k = 0; k < 100000; k++) {
		w = 0;
		for (q = 0; q < a->cfg.drives * a->cfg.queues_per_drive; q++) {
			w += iau2_finish_poll(a, q, now) > 0;
			if (iau2_cq_doorbell(a, q) >= 0) {
				iau2_cq_doorbell_done(a, q);
			}
		}
		w += iau2_control_poll(a, now, 64) != 0;
		w += iau2_requeue_poll(a) > 0;
		w += lines(a, now);
		if (!w) {
			return;
		}
	}
	CHECK(0);
}

/* collected records with callback argument arg and flags (and, with IAU2_RF_EXC, exception kind) */
static unsigned
count(uint64_t arg, uint8_t flags, uint8_t kind)
{
	unsigned i, n = 0;

	for (i = 0; i < gn; i++) {
		n += gv[i].r.cb_arg == arg && gv[i].r.flags == flags && (!(flags & IAU2_RF_EXC) || gv[i].x.kind == kind);
	}
	return n;
}

/* the answer record of a control command: plain, argument 0xA45, index 0xEE */
static int
answer(unsigned i, uint32_t cdw0, uint16_t status)
{
	return i < gn && gv[i].r.cb_arg == 0xA45 && gv[i].r.cb_idx == 0xEE && gv[i].r.flags == IAU2_RF_VALID &&
	       gv[i].r.cdw0 == cdw0 && gv[i].r.status == status;
}

/* Task 14d: queue q's room from a (cumulative) SQ head and CQ head reported, P - 1 - the larger of queued and in
 * flight (0 when either is P - 1 or more, or the head is ahead of the appended count) */
static uint32_t
t_room(const struct iau2 *a, unsigned q, uint32_t head, uint32_t cqr)
{
	uint32_t p = a->cfg.positions, n = a->submit.appended[q], used = n - head > n - cqr ? n - head : n - cqr;

	return used >= p - 1 ? 0 : p - 1 - used;
}
#define LIVE(a, q)   t_room(a, q, (a)->finish.sq_head[q], (a)->finish.cq_reported[q])
#define CACHED(a, q) t_room(a, q, (a)->room.head[q], (a)->room.cqr[q])

/* (50) every record line of core 0 taken: each callback argument below n once, status 0 */
static uint32_t
t_drain(struct iau2 *a, uint8_t *seen, uint32_t n, uint32_t *bad)
{
	uint8_t line[64];
	struct iau2_rec r;
	uint32_t got = 0, k;

	while (iau2_line_ready(a, 0, 0, line) >= 0) {
		for (k = 0; k < 4 && ((r = pos(line, k)).flags & IAU2_RF_VALID); k++) {
			if (!(r.flags & IAU2_RF_FETCHED)) {
				*bad += r.cb_arg >= n || seen[r.cb_arg]++ != 0 || r.status != 0;
				got++;
			}
		}
	}
	return got;
}

/* (39) random events: IO ids are callback arguments; 0 not admitted, 1 admitted, 2 its final record seen */
#define RT_N   1000000u
#define RT_IDS 1000000u
#define RT_Q   4u
static uint8_t rt_io[RT_IDS], rt_drv[RT_IDS];
static uint32_t rt_slot[RT_IDS];	/* the IO's slot, from its admission */
static uint32_t rt_ids, rt_admitted, rt_open, rt_bad, rt_notices, rt_aborted, rt_aborts, rt_abort_ans, rt_resets;
static uint32_t rt_decided, rt_after;	/* decisions taken; of those, for an IO whose final record came first */
static struct { uint16_t cid; uint32_t id; } rt_held[RT_Q][64];	/* per queue: the commands the drive holds */
static uint32_t rt_nh[RT_Q];
static struct { uint32_t slot, id; } rt_pend[3][8192];	/* per core: notices to answer, the slot and the IO named */
static uint32_t rt_np[3];
static uint32_t rt_recent[3][64];		/* per core: recent IO ids, ABORT targets */
static uint8_t rt_dstate[2], rt_dcore[2];	/* 0 up, 1 DOWN sent, 2 reset: follow-up to send, 3 follow-up sent,
						   4 (gated) given up while dead: down, a follow-up may be sent again */
/* (39b) gated: the drives' queues as the target binds them (0 live, 1 unbound: its commands at the drive lost, 2 bound
 * anew: untouched until the IAU reset it); a follow-up sent while the queues were fresh */
static uint8_t rt_gated, rt_qstate[RT_Q], rt_fresh_sent[2];
static struct iau2_glue rg;

/* Frees before lines (Task 14d step 2, design 1.2), checked when the record writer hands out the line: the slot of a
 * final record is free in the submit half's view, i.e. no longer the IO's and not in the free list's unpublished part,
 * unless held by the rules (its notice awaits the core's decision, or quarantined: the drive may still answer) */
static void
rt_freed(const struct iau2 *a, uint32_t id)
{
	uint32_t s = rt_slot[id], k;

	if (a->sl[s].in_use && a->sl[s].ret.cb_arg == id) {
		rt_bad += !(a->sl[s].ret.state & (IAU2_RS_NOTICE | IAU2_RS_CB));
		return;
	}
	for (k = a->finish.returned; k != a->finish.returned_n; k++) {
		rt_bad += a->list[k % a->cfg.slots] == s;
	}
}

static void
rt_take(struct iau2 *a, unsigned core, const uint8_t line[64])
{
	struct iau2_rec r;
	struct iau2_exc x;
	unsigned i, d;

	for (i = 0; i < 4 && ((r = pos(line, i)).flags & IAU2_RF_VALID); i++) {
		if (r.flags & IAU2_RF_FETCHED) {
			continue;
		}
		if (r.flags & IAU2_RF_EXC) {
			memcpy(&x, line + 16 * ++i, sizeof(x));
			if (x.kind == IAU2_X_ERROR || x.kind == IAU2_X_TIMEOUT) {
				if (rt_np[core] == 8192 || x.slot >= a->cfg.slots) {
					rt_bad++;
				} else {
					rt_pend[core][rt_np[core]].slot = x.slot;
					rt_pend[core][rt_np[core]++].id = (uint32_t)r.cb_arg;
				}
				rt_notices++;
				continue;
			}
			rt_bad += x.kind != IAU2_X_ABORTED;
			rt_aborted++;
			if (r.cb_arg < rt_ids) {
				rt_freed(a, (uint32_t)r.cb_arg);
			}
		} else if (r.cb_idx == 0xEE) {	/* an answer: buf = op << 8 | drive */
			d = r.cb_arg & 0xFF;
			/* gated: RETRY_ALL without its queues created again is refused (D-039) */
			rt_bad += r.status != (rt_gated && r.cb_arg >> 8 == IAU2_OP_DRIVE_RETRY_ALL && !rt_fresh_sent[d] ?
					       st(SPDK_NVME_SC_COMMAND_SEQUENCE_ERROR, 1) : 0);
			if (r.cb_arg >> 8 == IAU2_OP_ABORT) {
				rt_abort_ans++;
			} else if (r.cb_arg >> 8 == IAU2_OP_DRIVE_DOWN) {
				rt_bad += rt_dstate[d] != 1 || rt_dcore[d] != core;
				if (!rt_gated) {
					rt_nh[2 * d] = rt_nh[2 * d + 1] = 0;	/* the drive is reset: the commands it held are gone */
				}
				rt_dstate[d] = 2;
				rt_resets++;
			} else {
				rt_bad += rt_dstate[d] != 3;
				rt_dstate[d] = !rt_gated || rt_fresh_sent[d] ? 0 : r.cb_arg >> 8 == IAU2_OP_DRIVE_RETRY_ALL ? 2 : 4;
			}
			continue;
		}
		rt_bad += r.status == 0 && r.cdw0 != r.cb_arg;	/* a drive's success names its own IO (cdw0 = the IO) */
		if (r.cb_arg >= rt_ids || rt_io[r.cb_arg] != 1) {	/* a final record: once, for an admitted IO */
			rt_bad++;
		} else {
			rt_freed(a, (uint32_t)r.cb_arg);
			rt_io[r.cb_arg] = 2;
			rt_open--;
		}
	}
}

/* the finisher once over every queue: completions consumed, doorbells written; how many queues moved */
static unsigned
rt_fpoll(struct iau2 *a, uint64_t now)
{
	unsigned q, w = 0;

	for (q = 0; q < RT_Q; q++) {
		w += iau2_finish_poll(a, q, now) > 0;
		if (iau2_cq_doorbell(a, q) >= 0) {
			iau2_cq_doorbell_done(a, q);
		}
	}
	return w;
}

/* the record writer: every due line sent and read; how many */
static unsigned
rt_write(struct iau2 *a, uint64_t now)
{
	unsigned core, w = 0;
	uint8_t line[64];

	for (core = 0; core < 3; core++) {
		while (iau2_line_ready(a, core, now, line) >= 0) {
			rt_take(a, core, line);
			w++;
		}
	}
	return w;
}

/* the completion half drained */
static void
rt_finish(struct iau2 *a, uint64_t now)
{
	while (rt_fpoll(a, now) + rt_write(a, now)) {
	}
}

/* the drive touches a queue except between its reset and the IAU's queue reset; gated: a live queue, or one bound anew
 * once the IAU reset it (the drive runs again) */
static int
rt_drive_ok(const struct iau2 *a, unsigned q)
{
	if (rt_gated) {
		if (rt_qstate[q] == 2 && a->drive[q / 2].gate == IAU2_GATE_RUN) {
			rt_qstate[q] = 0;
		}
		return rt_qstate[q] == 0;
	}
	return !(rt_dstate[q / 2] >= 2 && a->drive[q / 2].up == 0);
}

static void
rt_drive_read(struct iau2 *a, unsigned q)
{
	static struct spdk_nvme_cmd cmd[128];
	unsigned n, j;

	if (!rt_drive_ok(a, q)) {
		return;
	}
	n = drive_read(a, q, cmd);
	for (j = 0; j < n; j++) {
		if (rt_nh[q] == 64) {	/* more than P - 1 at the drive */
			rt_bad++;
			continue;
		}
		rt_held[q][rt_nh[q]].cid = cmd[j].cid;
		rt_held[q][rt_nh[q]++].id = cmd[j].cdw10;
	}
}

static void
rt_complete(struct iau2 *a, unsigned q, unsigned j, uint8_t sc)
{
	drive_cpl(a, q, rt_held[q][j].cid, rt_held[q][j].id, sc);
	rt_held[q][j] = rt_held[q][--rt_nh[q]];
}

/* the follow-up of a reset drive: try all again or give all up, from the core that took it down */
static void
rt_followups(struct iau2 *a)
{
	struct iau2_desc e;
	unsigned d, op;

	for (d = 0; d < 2; d++) {
		if (rt_dstate[d] == 2 || rt_dstate[d] == 4) {
			op = rnd() % 2 ? IAU2_OP_DRIVE_RETRY_ALL : IAU2_OP_DRIVE_GIVEUP_ALL;
			e = ctl((uint8_t)op, 0, d, st(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0), 0);
			e.buf = op << 8 | d;
			rt_fresh_sent[d] = a->drive[d].gate == IAU2_GATE_FRESH;
			if (csend(a, rt_dcore[d], e) == IAU2_A_CONTROL) {
				rt_dstate[d] = 3;
			}
		}
	}
}

/* the core sends its decision for pending notice j (D-038 correction): the slot still holds the IO the notice named,
 * whatever came since (its final record, ABORT, the drive given up or tried again), and the decision is taken, never
 * stale; IAU2_A_CONTROL, or the result that keeps it pending */
static enum iau2_admit_res
rt_decide(struct iau2 *a, unsigned core, uint32_t j, uint8_t op)
{
	uint32_t s = rt_pend[core][j].slot, id = rt_pend[core][j].id, stale0 = a->submit.stale;
	struct iau2_desc d = ctl(op, s, 0, st(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0), 0);
	struct iau2_rec out[2];
	enum iau2_admit_res res;

	rt_bad += !a->sl[s].in_use || a->sl[s].ret.core != core || a->sl[s].ret.cb_arg != id;
	res = iau2_admit(a, core, &d, out);
	if (res == IAU2_A_CONTROL) {
		rt_bad += a->submit.stale != stale0;
		rt_decided++;
		rt_after += rt_io[id] == 2;
		rt_pend[core][j] = rt_pend[core][--rt_np[core]];
		if (rnd() % 20 == 0) {	/* sent twice: the second is stale */
			stale0 = a->submit.stale;
			rt_bad += iau2_admit(a, core, &d, out) == IAU2_A_CONTROL && a->submit.stale != stale0 + 1;
		}
	}
	return res;
}

/* exactly once at the drive: every command a drive holds names a slot still in use for that IO (a slot freed while
 * the drive may still answer it could be reused under the drive's command id) */
static void
rt_held_check(const struct iau2 *a)
{
	uint32_t q, j, s;

	for (q = 0; q < RT_Q; q++) {
		for (j = 0; j < rt_nh[q]; j++) {
			s = rt_held[q][j].cid;
			rt_bad += s >= a->cfg.slots || !a->sl[s].in_use || a->sl[s].ret.cb_arg != rt_held[q][j].id;
		}
	}
}

/* every in-use slot is an open IO or holds a callback already sent; counters consistent */
static void
rt_check(struct iau2 *a)
{
	uint32_t s, used = 0, cb = 0, quar = 0;
	uint8_t st;

	for (s = 0; s < a->cfg.slots; s++) {
		if (a->sl[s].in_use) {
			st = a->sl[s].ret.state;
			used++;
			cb += (st & IAU2_RS_CB) != 0;
			quar += (st & (IAU2_RS_CB | IAU2_RS_NOTICE)) == IAU2_RS_CB;
		}
	}
	CHECK(used == rt_open + cb && quar == a->finish.quarantined && counts_ok(a));
}

/* (22) the line store helper: a writer stores LS_N lines into an LS_R-line ring, a reader polls position 0 */
#define LS_N 100000u
#define LS_R 8u
static uint8_t ls_ring[LS_R][64] __attribute__((aligned(64)));
static uint32_t ls_read, ls_bad;

static void *
ls_reader(void *arg)
{
	struct iau2_rec r[4];
	uint32_t i, k;
	uint8_t want;

	(void)arg;
	for (i = 0; i < LS_N; i++) {
		want = IAU2_RF_VALID | (i / LS_R & 1 ? IAU2_RF_LAP : 0);
		while ((__atomic_load_n((uint64_t *)(ls_ring[i % LS_R] + 8), __ATOMIC_ACQUIRE) >> 56 &
			(IAU2_RF_VALID | IAU2_RF_LAP)) != want) {
			sched_yield();
		}
		memcpy(r, ls_ring[i % LS_R], sizeof(r));
		for (k = 0; k < 4; k++) {
			ls_bad += r[k].cb_arg != 4ull * i + k || r[k].cdw0 != i || r[k].flags != want;
		}
		__atomic_store_n(&ls_read, i + 1, __ATOMIC_RELEASE);	/* the line is consumed: the writer may reuse it */
	}
	return NULL;
}

/* (26) end to end: one line of core `core` taken apart; IO numbers are the callback arguments */
#define E2E_N 20000u
static uint8_t e2e_got[E2E_N];
static uint32_t e2e_recs, e2e_busy_got, e2e_idx[2], e2e_fetched[2], e2e_last_f[2];

static void
e2e_line(unsigned core, int li, const uint8_t line[64])
{
	uint8_t lap = e2e_idx[core] / IAU2_REC_LINES & 1 ? IAU2_RF_LAP : 0;
	struct iau2_exc x;
	struct iau2_rec r;
	unsigned i;

	CHECK(li == (int)(e2e_idx[core]++ % IAU2_REC_LINES));
	for (i = 0; i < 4; i++) {
		r = pos(line, i);
		if (!(r.flags & IAU2_RF_VALID)) {
			CHECK(padded(line, i));
			break;
		}
		CHECK((r.flags & IAU2_RF_LAP) == lap);
		if (r.flags & IAU2_RF_FETCHED) {
			CHECK(r.cdw0 >= e2e_last_f[core] && r.cdw0 <= e2e_fetched[core] && r.cdw0 != 0);
			e2e_last_f[core] = r.cdw0;
		} else if (r.flags & IAU2_RF_EXC) {
			memcpy(&x, line + 16 * ++i, sizeof(x));
			CHECK(x.kind == IAU2_X_BUSY && x.slot == IAU2_NONE && r.status == 0 && r.cb_arg % 2 == core);
			e2e_busy_got++;
		} else {
			CHECK(r.cb_arg < E2E_N && r.cb_arg % 2 == core && r.cdw0 == r.cb_arg && r.cb_idx == (uint8_t)r.cb_arg &&
			      r.status == 0 && r.flags == (IAU2_RF_VALID | lap));
			if (r.cb_arg < E2E_N) {
				CHECK(!e2e_got[r.cb_arg]);
				e2e_got[r.cb_arg] = 1;
			}
			e2e_recs++;
		}
	}
}

/* (28) one line under load: FETCHED and rejections (callback argument = the round it was pushed in) */
static uint32_t fr_lines, fr_recs, fr_rejs, fr_reported, fr_cur, fr_want, fr_push_line[64];

static void
fr_take(const uint8_t line[64])
{
	struct iau2_rec r;
	unsigned k, has = 0;

	for (k = 0; k < 4; k++) {
		r = pos(line, k);
		if (r.flags & IAU2_RF_FETCHED) {
			has = 1;
			fr_reported = r.cdw0;
		} else if (r.flags & IAU2_RF_EXC) {
			CHECK(r.cb_arg < 64 && fr_lines + 1 - fr_push_line[r.cb_arg] <= 2);	/* within two lines of its push */
			fr_rejs++;
			k++;
		} else if (r.flags & IAU2_RF_VALID) {
			fr_recs++;
		}
	}
	CHECK(has || !fr_want);	/* the count differed from the last reported one when the previous line went out */
	fr_lines++;
	fr_want = fr_cur != fr_reported;
}

/* (30) four threads: submit (admit, announce, requeue_poll, reject_push, set_fetched; RETRY, GIVEUP, ABORT, one
 * DRIVE_DOWN + DRIVE_RETRY_ALL), drive (read_sq, write_cpl only; 1 in 50 fails, 1 in 64 withheld until the IAU reports
 * its timeout or its final record), completion (finish_poll, cq_doorbell, control_poll, watchdog, line_ready,
 * line_store), and the core reading its record ring, which hands ERROR and TIMEOUT exceptions to the submit thread
 * for a decision */
#define MT_N 100000u
#define MT_P 64u
#define MT_R 16u	/* record ring lines */
static struct iau2 mt;
static uint8_t mt_ring[MT_R][64] __attribute__((aligned(64)));
static uint8_t mt_got[MT_N];	/* reader: final record seen (atomic store, the drive reads it) */
static uint32_t mt_db[2];	/* the drive's CQ head doorbells (positions), written by the completion thread */
static uint32_t mt_read_lines, mt_stop, mt_submit_done, mt_busy;
static uint32_t mt_drive_bad, mt_drive_full, mt_cpl_bad, mt_read_bad, mt_recs, mt_busy_got;
static uint32_t mt_dec[1024], mt_dec_w, mt_dec_r, mt_errs, mt_aborts, mt_ans, mt_aborted;	/* reader to submit */
static uint32_t mt_to[256], mt_tos, mt_withheld;	/* reader to drive: TIMEOUT notices per slot */
static uint32_t mt_quiesce, mt_quiet, mt_cmds, mt_cmd_ans, mt_cmd_cdw0[2];	/* the drive's reset (submit, drive) */
#define MT_GIVE 0x000E		/* GIVEUP's status: generic Command Abort Requested */
#define MT_ANS  (1ull << 40)	/* answer records' callback argument: ABORT */
#define MT_DRV  (1ull << 41)	/* the same, drive commands */

static void *
mt_drive(void *arg)
{
	struct { uint16_t cid; uint32_t io; } pool[2][MT_P];
	struct { uint16_t cid; uint32_t io, to; } slow[2][8];	/* withheld */
	uint32_t head[2] = { 0 }, np[2] = { 0 }, ns[2] = { 0 }, written[2] = { 0 }, q, j, m, x = 12345, idle;
	struct spdk_nvme_cmd cmd[16];
	struct spdk_nvme_cpl c;
	int k;

	(void)arg;
	while (!__atomic_load_n(&mt_stop, __ATOMIC_ACQUIRE)) {
		if (__atomic_load_n(&mt_quiesce, __ATOMIC_ACQUIRE)) {	/* reset: the commands it holds are gone */
			memset(head, 0, sizeof(head));
			memset(np, 0, sizeof(np));
			memset(ns, 0, sizeof(ns));
			memset(written, 0, sizeof(written));
			__atomic_store_n(&mt_quiet, 1, __ATOMIC_RELEASE);
			while (__atomic_load_n(&mt_quiesce, __ATOMIC_ACQUIRE)) {	/* until a doorbell after the queue reset */
				sched_yield();
			}
			__atomic_store_n(&mt_db[0], 0, __ATOMIC_RELAXED);	/* its CQ head doorbells were reset too */
			__atomic_store_n(&mt_db[1], 0, __ATOMIC_RELAXED);
		}
		idle = 1;
		for (q = 0; q < 2; q++) {
			m = MT_P - head[q] < 16 ? MT_P - head[q] : 16;	/* a read stops at the queue's end */
			k = iau2_drive_read_sq(&mt, q, head[q], m, cmd);
			if (k < 0) {
				mt_drive_bad++;
				return NULL;
			}
			for (j = 0; j < (uint32_t)k && np[q] + ns[q] < MT_P; j++) {
				x = x * 1103515245u + 12345u;
				if ((x >> 16) % 64 == 0 && ns[q] < 8) {
					slow[q][ns[q]].to = __atomic_load_n(&mt_to[cmd[j].cid], __ATOMIC_ACQUIRE);
					slow[q][ns[q]].cid = cmd[j].cid;
					slow[q][ns[q]++].io = cmd[j].cdw10;
					mt_withheld++;
					continue;
				}
				pool[q][np[q]].cid = cmd[j].cid;
				pool[q][np[q]++].io = cmd[j].cdw10;
			}
			mt_drive_bad += j != (uint32_t)k;
			head[q] = (head[q] + k) & (MT_P - 1);
			for (j = 0; j < ns[q];) {	/* released once timed out (or already ended: a GIVEUP of its timeout) */
				if (__atomic_load_n(&mt_to[slow[q][j].cid], __ATOMIC_ACQUIRE) == slow[q][j].to &&
				    !__atomic_load_n(&mt_got[slow[q][j].io], __ATOMIC_ACQUIRE)) {
					j++;
					continue;
				}
				pool[q][np[q]].cid = slow[q][j].cid;
				pool[q][np[q]++].io = slow[q][j].io;
				slow[q][j] = slow[q][--ns[q]];
			}
			while (np[q] > 0) {
				/* NVMe: full with P - 1 entries past the head the IAU last wrote to the doorbell */
				if (((written[q] - __atomic_load_n(&mt_db[q], __ATOMIC_ACQUIRE)) & (MT_P - 1)) == MT_P - 1) {
					mt_drive_full++;
					break;
				}
				x = x * 1103515245u + 12345u;
				j = (x >> 16) % np[q];	/* any order */
				c = (struct spdk_nvme_cpl) { .cdw0 = pool[q][j].io, .sqhd = head[q], .cid = pool[q][j].cid };
				c.status.sc = (x >> 8) % 50 ? 0 : SPDK_NVME_SC_DATA_TRANSFER_ERROR;
				mt_drive_bad += iau2_drive_write_cpl(&mt, q, &c) != 0;
				pool[q][j] = pool[q][--np[q]];
				written[q]++;
				idle = 0;
			}
			idle &= k == 0;
		}
		if (idle) {
			sched_yield();
		}
	}
	return NULL;
}

static void *
mt_cpl(void *arg)
{
	uint32_t sent = 0, q, work;
	uint64_t now = 0;
	uint8_t line[64];
	int h, li;

	(void)arg;
	while (!__atomic_load_n(&mt_stop, __ATOMIC_ACQUIRE)) {
		work = 0;
		for (q = 0; q < 2; q++) {
			work |= iau2_finish_poll(&mt, q, now) > 0;
			work |= iau2_control_poll(&mt, now, 64);
			if ((h = iau2_cq_doorbell(&mt, q)) >= 0) {
				__atomic_store_n(&mt_db[q], (uint32_t)h, __ATOMIC_RELEASE);	/* the doorbell write, then publish */
				iau2_cq_doorbell_done(&mt, q);
			}
		}
		work |= iau2_watchdog(&mt, now, 64) > 0;
		/* the core's ring has room (the driver's outstanding count in the real system) */
		while (sent - __atomic_load_n(&mt_read_lines, __ATOMIC_ACQUIRE) < MT_R &&
		       (li = iau2_line_ready(&mt, 0, now, line)) >= 0) {
			mt_cpl_bad += (uint32_t)li != sent % MT_R;
			iau2_line_store(mt_ring[li], line);
			sent++;
			work = 1;
		}
		now += 8;
		if (!work) {
			sched_yield();
		}
	}
	return NULL;
}

static void *
mt_reader(void *arg)
{
	uint32_t i = 0, k, last_f = 0;
	struct iau2_rec r[4], f;
	struct iau2_exc x;
	uint8_t want;

	(void)arg;
	for (;;) {
		want = IAU2_RF_VALID | (i / MT_R & 1 ? IAU2_RF_LAP : 0);
		while ((__atomic_load_n((uint64_t *)(mt_ring[i % MT_R] + 8), __ATOMIC_ACQUIRE) >> 56 &
			(IAU2_RF_VALID | IAU2_RF_LAP)) != want) {
			/* every slot free too: quarantined ones and those held for a decision come back after their record */
			if (mt_recs == MT_N && __atomic_load_n(&mt_submit_done, __ATOMIC_ACQUIRE) && mt_busy_got == mt_busy &&
			    mt_ans == mt_aborts && mt_cmd_ans == mt_cmds && iau2_core_in_use(&mt, 0) == 0) {
				__atomic_store_n(&mt_stop, 1, __ATOMIC_RELEASE);
				return NULL;
			}
			sched_yield();
		}
		memcpy(r, mt_ring[i % MT_R], sizeof(r));
		for (k = 0; k < 4 && ((f = r[k]).flags & IAU2_RF_VALID); k++) {
			mt_read_bad += (f.flags & IAU2_RF_LAP) != (want & IAU2_RF_LAP);
			x.kind = 0;
			if (f.flags & IAU2_RF_FETCHED) {
				mt_read_bad += f.cdw0 < last_f;
				last_f = f.cdw0;
				continue;
			}
			if (f.flags & IAU2_RF_EXC) {
				memcpy(&x, &r[++k], sizeof(x));
				mt_read_bad += k > 3;
			}
			if (f.cb_arg == MT_ANS) {	/* the answer to an ABORT */
				mt_ans++;
			} else if (f.cb_arg == MT_DRV) {	/* DRIVE_DOWN (parked), DRIVE_RETRY_ALL (resent) */
				mt_read_bad += f.status != 0 || mt_cmd_ans >= 2;
				mt_cmd_cdw0[mt_cmd_ans++ & 1] = f.cdw0;
			} else if (x.kind == IAU2_X_BUSY) {
				mt_read_bad += f.cb_arg >= MT_N;
				mt_busy_got++;
			} else if (x.kind == IAU2_X_ERROR || x.kind == IAU2_X_TIMEOUT) {	/* a decision for the submit thread */
				if (x.kind == IAU2_X_TIMEOUT) {
					__atomic_store_n(&mt_to[x.slot % 256], mt_to[x.slot % 256] + 1, __ATOMIC_RELEASE);
					mt_tos++;
				}
				while (mt_dec_w - __atomic_load_n(&mt_dec_r, __ATOMIC_ACQUIRE) == 1024) {
					sched_yield();
				}
				mt_dec[mt_dec_w % 1024] = x.slot;
				__atomic_store_n(&mt_dec_w, mt_dec_w + 1, __ATOMIC_RELEASE);
				mt_errs += x.kind == IAU2_X_ERROR;
			} else if (f.cb_arg >= MT_N || mt_got[f.cb_arg] || (x.kind && x.kind != IAU2_X_ABORTED) ||
				   !(x.kind ? f.status == ((SPDK_NVME_SC_ABORTED_BY_REQUEST << 1) | 0x8000) :
				     f.status == 0 || f.status == SPDK_NVME_SC_DATA_TRANSFER_ERROR << 1 ? f.cdw0 == f.cb_arg :
				     f.status == MT_GIVE && f.cdw0 == 0)) {
				mt_read_bad++;
			} else {	/* a final record: success (or a late one's real status), given up, or aborted */
				mt_aborted += x.kind != 0;
				__atomic_store_n(&mt_got[f.cb_arg], 1, __ATOMIC_RELEASE);
				mt_recs++;
			}
		}
		__atomic_store_n(&mt_read_lines, ++i, __ATOMIC_RELEASE);	/* consumed: the writer may reuse the line */
	}
}

/* (30) the submit thread answers the ERROR and TIMEOUT exceptions: RETRY (2 in 3) or GIVEUP; a busy RETRY waits for
 * room */
static void
mt_decide(void)
{
	uint32_t r = mt_dec_r, slot;
	struct iau2_rec out[2];
	struct iau2_desc d;

	for (; r != __atomic_load_n(&mt_dec_w, __ATOMIC_ACQUIRE); r++) {
		slot = mt_dec[r % 1024];
		d = ctl(slot % 3 ? IAU2_OP_RETRY : IAU2_OP_GIVEUP, slot, 0, MT_GIVE, 0);
		if (iau2_admit(&mt, 0, &d, out) != IAU2_A_CONTROL) {
			break;
		}
	}
	__atomic_store_n(&mt_dec_r, r, __ATOMIC_RELEASE);
}

/* (30) the submit thread's pass while it waits: requeue (the drive's reset), decisions, doorbells */
static void
mt_pass(void)
{
	iau2_requeue_poll(&mt);
	mt_decide();
	iau2_announce(&mt, 0);
	iau2_announce(&mt, 1);
}

/* (5) a submit thread admits and announces, a drive thread reads and checks each command, then completes it */
#define DT_N 200000u
#define DT_P 64u
static struct iau2 dt;
static uint8_t dt_seen[DT_N];
static uint32_t dt_bad, dt_got;

static void *
dt_drive_thread(void *arg)
{
	struct spdk_nvme_cmd cmd[8];
	uint32_t head[2] = { 0 }, done[2] = { 0 }, q, j, m;
	uint64_t next[2] = { 0 };	/* per queue, IO numbers arrive in admission order */
	int k;

	(void)arg;
	while (dt_got < DT_N) {
		for (q = 0; q < 2; q++) {
			m = DT_P - head[q] < 8 ? DT_P - head[q] : 8;	/* a read stops at the queue's end */
			k = iau2_drive_read_sq(&dt, q, head[q], m, cmd);
			if (k < 0) {
				dt_bad++;
				return NULL;
			}
			for (j = 0; j < (uint32_t)k; j++) {
				uint64_t i = cmd[j].cdw10 | (uint64_t)cmd[j].cdw11 << 32;

				/* every field of what was admitted for IO i, in admission order on its queue, once */
				dt_bad += i >= DT_N || dt_seen[i] || i < next[q] ||
					  cmd[j].opc != (i & 1 ? SPDK_NVME_OPC_WRITE : SPDK_NVME_OPC_READ) || cmd[j].nsid != 7 ||
					  cmd[j].cdw12 != i % 16 || cmd[j].dptr.prp.prp1 != 0x100000 + i * 512 ||
					  cmd[j].cid >= dt.cfg.slots || dt.sl[cmd[j].cid].ret.cb_arg != i;
				if (i < DT_N) {
					dt_seen[i] = 1;
					next[q] = i + 1;
				}
				iau2_slot_free(&dt, cmd[j].cid);	/* the completion half's part, on this thread */
			}
			for (j = k; j < m; j++) {
				dt_bad += !zeroed(&cmd[j]);
			}
			if (k > 0) {
				head[q] = (head[q] + k) & (DT_P - 1);
				done[q] += k;
				__atomic_store_n(&dt.finish.sq_head[q], done[q], __ATOMIC_RELEASE);	/* cumulative */
				__atomic_store_n(&dt.finish.cq_reported[q], done[q], __ATOMIC_RELEASE);
				dt_got += k;
			} else {
				sched_yield();
			}
		}
	}
	return NULL;
}

static void *
tt_free_thread(void *arg)
{
	uint32_t r;

	(void)arg;
	for (r = 0; r < TT_N - TT_KEEP; r++) {
		while (__atomic_load_n(&tt_w, __ATOMIC_ACQUIRE) == r) {
			sched_yield();
		}
		tt_owner[tt_ch[r % TT_CAP]] = 0;
		iau2_slot_free(&tt, tt_ch[r % TT_CAP]);
	}
	return NULL;
}

static uint64_t
rt_clock(void *ctx)
{
	(void)ctx;
	return 0;
}

static void
rt_reset(int gated)
{
	memset(rt_io, 0, sizeof(rt_io));
	memset(rt_drv, 0, sizeof(rt_drv));
	rt_ids = rt_admitted = rt_open = rt_bad = rt_notices = rt_aborted = rt_aborts = rt_abort_ans = rt_resets = 0;
	rt_decided = rt_after = 0;
	memset(rt_nh, 0, sizeof(rt_nh));
	memset(rt_np, 0, sizeof(rt_np));
	memset(rt_recent, 0, sizeof(rt_recent));
	memset(rt_dstate, 0, sizeof(rt_dstate));
	memset(rt_qstate, 0, sizeof(rt_qstate));
	memset(rt_fresh_sent, 0, sizeof(rt_fresh_sent));
	rt_gated = (uint8_t)gated;
}

static const struct iau2_drive_cfg rt_dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 2 };

/* (39b) the target deletes queue q (its commands at the drive are lost) or creates it again */
static void
rt_unbind(unsigned q)
{
	struct iau2_glue_req dn = { .kind = IAU2_GR_DOWN, .drive = q / 2 };

	CHECK(iau2_glue_call(&rg, &dn, 0) == 0);
	rt_qstate[q] = 1;
	rt_nh[q] = 0;
}

static void
rt_rebind(unsigned q)
{
	struct iau2_glue_req r = { .kind = IAU2_GR_ATTACH, .drive = q / 2, .queue = q % 2, .dc = rt_dc };

	CHECK(iau2_glue_call(&rg, &r, 0) == 0);
	rt_qstate[q] = 2;
}

/* core takes drive d down */
static void
rt_down(struct iau2 *a, unsigned core, unsigned d)
{
	struct iau2_desc e = ctl(IAU2_OP_DRIVE_DOWN, 0, d, 0, 0);

	e.buf = IAU2_OP_DRIVE_DOWN << 8 | d;
	if (csend(a, core, e) == IAU2_A_CONTROL) {
		rt_dstate[d] = 1;
		rt_dcore[d] = (uint8_t)core;
	}
}

/* (39b) drain: a drive that does not run is taken down, its queues created again, then tried again or given up */
static void
rt_revive(struct iau2 *a, unsigned d)
{
	unsigned q;

	if (rt_dstate[d] == 0 && a->drive[d].gate != IAU2_GATE_RUN) {
		rt_down(a, 0, d);
	} else if ((rt_dstate[d] == 2 || rt_dstate[d] == 4) && a->drive[d].gate != IAU2_GATE_FRESH) {
		for (q = 2 * d; q < 2 * d + 2; q++) {
			if (rt_qstate[q] != 1) {
				rt_unbind(q);
			}
		}
		for (q = 2 * d; q < 2 * d + 2; q++) {
			rt_rebind(q);
		}
	}
}

/* (39) spec 3e test 8: 1,000,000 random events over 3 cores and 2 drives (2 queues of 64 each): every admitted IO
 * gets exactly one final record, none twice, a drive's success for its own IO; every decision is taken for the IO its
 * notice named, also after that IO's final record (rt_decide); at the end every slot is free and the counters are
 * zero. (39b) gated (T9 re-review E, D-039): the same with the target's gate: drives attached queue by queue, queues
 * deleted (their commands at the drive lost) and created again, a drive's follow-up DRIVE_RETRY_ALL / GIVEUP_ALL with
 * or without its queues created again (RETRY_ALL refused; GIVEUP_ALL a dead drive's give-up, possibly again). */
static void
rt_run(int gated)
{
	struct iau2_drive_cfg dc = rt_dc;
	struct iau2_glue_hooks h = { .now_ns = rt_clock };
	struct iau2_glue_req r = { .kind = IAU2_GR_ATTACH, .dc = rt_dc };
	struct iau2 *ra = &rg.a;
	struct iau2_cfg c = dcfg(512, 3, 64, 2, 2, 64);
	struct iau2_rec out[2];
	struct iau2_desc d;
	enum iau2_admit_res res;
	uint32_t ev, k, q, j, core, id, step;
	uint64_t now = 0;

	rt_reset(gated);
	c.tick_ns = 1000;
	CHECK(iau2_glue_init(&rg, &c, &h, 0) == 0);
	for (r.drive = 0; r.drive < 2; r.drive++) {	/* gated: queue by queue, as the target binds them */
		for (r.queue = 0; r.queue < 2; r.queue++) {
			CHECK(gated ? iau2_glue_call(&rg, &r, 0) == 0 : r.queue == 1 || iau2_drive_attach(ra, r.drive, &dc) == 0);
		}
	}
	for (ev = 0; ev < RT_N; ev++) {
		k = rnd() % 1000;
		core = rnd() % 3;
		q = rnd() % RT_Q;
		if (k < 300 && rt_ids < RT_IDS) {	/* admit */
			id = rt_ids++;
			d = dsc(IAU2_OP_READ, 0, q / 2, 1, (uint8_t)(id % 200));
			d.lba = id;
			d.cb_arg = id;
			j = ra->submit.appended[q / 2 * 2];
			res = iau2_admit(ra, core, &d, out);
			if (res == IAU2_A_ADMITTED) {
				q = q / 2 * 2 + (ra->submit.appended[q / 2 * 2] == j);	/* the queue it went to */
				rt_slot[id] = ra->order[q * ra->cfg.positions + ((ra->submit.appended[q] - 1) & (ra->cfg.positions - 1))];
				rt_io[id] = 1;
				rt_drv[id] = (uint8_t)(q / 2);
				rt_admitted++;
				rt_open++;
				rt_recent[core][rnd() % 64] = id;
			} else {
				rt_bad += res != IAU2_A_BUSY;
			}
		} else if (k < 380) {
			iau2_announce(ra, q);
		} else if (k < 460) {
			rt_drive_read(ra, q);
		} else if (k < 640) {	/* the drive completes one: 1 in 20 fails */
			if (rt_drive_ok(ra, q) && rt_nh[q]) {
				rt_complete(ra, q, rnd() % rt_nh[q], rnd() % 20 ? 0 : SPDK_NVME_SC_DATA_TRANSFER_ERROR);
			}
		} else if (k < 740) {	/* 3 roles: the finisher, the writer or both (their records meet in the queues) */
			j = g_r ? rnd() % 3 : 2;
			if (j == 0) {
				rt_fpoll(ra, now);
			} else if (j == 1) {
				rt_write(ra, now);
			} else {
				rt_finish(ra, now);
			}
			iau2_requeue_poll(ra);
		} else if (k < 760) {	/* half a tick (as the glue clamped it), one sweep over every slot */
			now += ra->cfg.tick_ns / 2;
			iau2_watchdog(ra, now, ra->cfg.slots);
		} else if (k < 840) {
			iau2_control_poll(ra, now, 1 + rnd() % 64);
			iau2_requeue_poll(ra);
		} else if (k < 960) {	/* the core answers a notice: try again (7 in 10) or give up */
			if (rt_np[core]) {
				res = rt_decide(ra, core, rnd() % rt_np[core], rnd() % 10 < 7 ? IAU2_OP_RETRY : IAU2_OP_GIVEUP);
				rt_bad += res != IAU2_A_CONTROL && res != IAU2_A_BUSY && res != IAU2_A_AGAIN;
			}
		} else if (k < 990) {	/* the core aborts one of its recent IOs */
			id = rt_recent[core][rnd() % 64];
			if (id < rt_ids && rt_io[id] == 1) {
				d = ctl(IAU2_OP_ABORT, 0, rt_drv[id], 0, id);
				d.buf = IAU2_OP_ABORT << 8;
				rt_aborts += iau2_admit(ra, core, &d, out) == IAU2_A_CONTROL;
			}
		} else if (gated && rnd() % 2 == 0) {	/* (39b) the target and the core's drive commands */
			j = rnd() % 16;
			if (rt_dstate[q / 2] == 0) {
				if (ra->drive[q / 2].gate != IAU2_GATE_RUN || j == 0) {
					rt_down(ra, core, q / 2);	/* its queues gone, or the core's own (queues live) */
				} else if (j == 1) {
					rt_unbind(q);	/* the target deletes a queue */
				}
			} else if (rt_dstate[q / 2] == 2 || rt_dstate[q / 2] == 4) {
				if (j < 6) {
					rt_followups(ra);	/* with the queues created again or not */
				} else if (j < 10 && rt_qstate[q] == 1) {
					rt_rebind(q);
				} else if (j < 12 && rt_qstate[q] != 1 && ra->drive[q / 2].gate != IAU2_GATE_FRESH) {
					rt_unbind(q);	/* a queue cycled so that the set is created again */
				}
			}
		} else if (rnd() % 64 == 0 && rt_dstate[q / 2] == 0) {	/* a drive goes down */
			rt_down(ra, core, q / 2);
		}
		if (!gated) {
			rt_followups(ra);
		}
		if (ev % 16 == 15) {
			rt_held_check(ra);
		}
		if (ev % 4096 == 4095) {
			rt_finish(ra, now);
			rt_check(ra);
		}
	}
	/* drain: the drives answer everything, the cores give up every notice, resets finish */
	for (step = 0; step < 100000; step++) {
		for (q = 0; q < RT_Q; q++) {
			iau2_announce(ra, q);
			rt_drive_read(ra, q);
			while (rt_drive_ok(ra, q) && rt_nh[q]) {
				rt_complete(ra, q, 0, 0);
			}
		}
		rt_finish(ra, now);
		iau2_control_poll(ra, now, 512);
		iau2_requeue_poll(ra);
		for (core = 0; core < 3; core++) {
			while (rt_np[core] && rt_decide(ra, core, rt_np[core] - 1, IAU2_OP_GIVEUP) == IAU2_A_CONTROL) {
			}
		}
		for (k = 0; gated && k < 2; k++) {
			rt_revive(ra, k);
		}
		rt_followups(ra);
		for (k = 0, j = 0; k < ra->cfg.slots; k++) {
			j += ra->sl[k].in_use;
		}
		/* also every control command executed and every staged record read (Task 14d: with the 32 us tick floor
		 * the last ABORT answers could still sit in a staging line when the IOs were done) */
		if (!rt_open && !j && !rt_dstate[0] && !rt_dstate[1] && !rt_np[0] && !rt_np[1] && !rt_np[2] &&
		    ra->finish.ctl_taken == ra->submit.ctl_pushed && !ra->stage[0].n && !ra->stage[1].n && !ra->stage[2].n &&
		    (!gated || (ra->drive[0].gate == IAU2_GATE_RUN && ra->drive[1].gate == IAU2_GATE_RUN))) {
			break;
		}
	}
	for (id = 0, j = 0; id < rt_ids; id++) {
		j += rt_io[id] == 2;
	}
	CHECK(rt_bad == 0 && rt_open == 0 && j == rt_admitted && rt_abort_ans == rt_aborts);
	CHECK(counts_ok(ra) && iau2_pool_in_use(ra) == 0 && ra->finish.quarantined == 0 && rt_after > 0);
	/* the watchdog's share of the test (Task 14d review): half-tick steps give about 0.35 TIMEOUT notices per admitted IO
	 * (gated 0.51); a step that no longer matches the tick (500 ns at the clamped 32 us tick) gave 0.024 (0.008) */
	CHECK(ra->finish.timeouts * 10 > rt_admitted);
	for (core = 0; core < 3; core++) {
		CHECK(iau2_core_in_use(ra, core) == 0);
	}
	printf("random%s%s: events=%u admitted=%u notices=%u timeouts=%u aborted=%u aborts=%u resets=%u late=%u "
	       "dropped=%u stale=%u decided=%u after_final=%u drain_steps=%u bad=%u\n", gated ? " gated" : "",
	       g_r ? " 3roles" : "", RT_N,
	       rt_admitted, rt_notices,
	       ra->finish.timeouts, rt_aborted, rt_aborts, rt_resets, ra->finish.late, ra->finish.dropped, ra->submit.stale,
	       rt_decided, rt_after, step, rt_bad);
	iau2_glue_fini(&rg);
}

int
main(void)
{
	struct iau2 a;
	struct iau2_cfg c;
	uint32_t i, s, n;
	int poisoned;

	/* (0) config checks; the must-build size inits */
	c = cfg(0, 1, 0);
	CHECK(iau2_init(&a, &c) == -EINVAL);
	c = cfg(IAU2_SLOTS + 1, 1, 0);
	CHECK(iau2_init(&a, &c) == -EINVAL);
	c = cfg(64, 0, 0);
	CHECK(iau2_init(&a, &c) == -EINVAL);
	c = cfg(64, IAU2_REG_MAX_CORES + 1, 0);
	CHECK(iau2_init(&a, &c) == -EINVAL);
	c = cfg(64, 4, 17);
	CHECK(iau2_init(&a, &c) == -EINVAL);
	c = cfg(IAU2_SLOTS, IAU2_REG_MAX_CORES, IAU2_GUARANTEE);
	CHECK(iau2_init(&a, &c) == 0);
	CHECK(a.pool_size == IAU2_SLOTS - IAU2_REG_MAX_CORES * IAU2_GUARANTEE);
	CHECK(iau2_slot_alloc(&a, IAU2_REG_MAX_CORES) == IAU2_NONE);
	iau2_fini(&a);

	/* (1) first pass hands out 0, 1, 2, ... and leaves the free-list memory untouched */
	c = cfg(64, 1, 0);
	CHECK(iau2_init(&a, &c) == 0);
	memset(a.list, 0xA5, 64 * sizeof(a.list[0]));
	for (i = 0; i < 64; i++) {
		CHECK(iau2_slot_alloc(&a, 0) == i);
	}
	poisoned = 1;
	for (i = 0; i < 64 * sizeof(a.list[0]); i++) {
		poisoned &= ((uint8_t *)a.list)[i] == 0xA5;
	}
	CHECK(poisoned);
	/* (2) all slots in use: none */
	CHECK(iau2_slot_alloc(&a, 0) == IAU2_NONE);
	/* (3) a freed slot is reused, returned slots in the order they came back */
	iau2_slot_free(&a, 17);
	CHECK(iau2_slot_alloc(&a, 0) == 17);
	iau2_slot_free(&a, 5);
	iau2_slot_free(&a, 9);
	CHECK(iau2_slot_alloc(&a, 0) == 5);
	CHECK(iau2_slot_alloc(&a, 0) == 9);
	CHECK(iau2_slot_alloc(&a, 0) == IAU2_NONE);
	CHECK(counts_ok(&a) && iau2_core_in_use(&a, 0) == 64);
	iau2_fini(&a);

	/* (4) in-use bit set at alloc, cleared at free; reset clears it */
	c = cfg(8, 2, 0);
	CHECK(iau2_init(&a, &c) == 0);
	s = iau2_slot_alloc(&a, 1);
	CHECK(s == 0 && a.sl[0].in_use == 1 && a.sl[0].ret.core == 1 && iau2_core_in_use(&a, 1) == 1);
	iau2_slot_free(&a, s);
	CHECK(a.sl[0].in_use == 0 && iau2_core_in_use(&a, 1) == 0);
	iau2_fini(&a);

	/* guarantee and shared pool: 2 cores x 2 guaranteed, pool 2 */
	c = cfg(6, 2, 2);
	CHECK(iau2_init(&a, &c) == 0);
	for (i = 0; i < 4; i++) {
		CHECK(iau2_slot_alloc(&a, 0) == i);	/* 0, 1 guaranteed; 2, 3 from the pool */
	}
	CHECK(iau2_slot_alloc(&a, 0) == IAU2_NONE);
	CHECK(iau2_pool_in_use(&a) == 2 && (a.sl[2].ret.state & IAU2_RS_POOL) && !(a.sl[1].ret.state & IAU2_RS_POOL));
	/* A-24: core 0 frees a guaranteed slot while it holds the whole pool; its next IO takes it again, not charged to
	 * the pool (D-034's all-slots count refused it: 3 in use >= 2) */
	iau2_slot_free(&a, 1);
	CHECK(iau2_core_in_use(&a, 0) == 3 && iau2_core_guar_in_use(&a, 0) == 1 && iau2_pool_in_use(&a) == 2);
	CHECK(iau2_slot_alloc(&a, 0) == 1 && !(a.sl[1].ret.state & IAU2_RS_POOL) && iau2_core_guar_in_use(&a, 0) == 2);
	CHECK(iau2_slot_alloc(&a, 0) == IAU2_NONE && counts_ok(&a));	/* guarantee and pool full again */
	CHECK(iau2_slot_alloc(&a, 1) == 4 && iau2_slot_alloc(&a, 1) == 5);	/* core 1 keeps its guarantee */
	CHECK(iau2_slot_alloc(&a, 1) == IAU2_NONE);
	iau2_slot_free(&a, 3);	/* a pool slot comes back */
	CHECK(iau2_pool_in_use(&a) == 1);
	CHECK(iau2_slot_alloc(&a, 1) == 3 && (a.sl[3].ret.state & IAU2_RS_POOL) && a.sl[3].ret.core == 1);
	CHECK(counts_ok(&a));
	iau2_fini(&a);

	/* (5) 100,000 random alloc and free on 4 cores against a reference */
	{
		enum { S = 1200, C = 4, G = 100, OPS = 100000 };
		static uint32_t held[C][S];
		static uint8_t owner[S], charged[S];
		uint32_t nh[C] = { 0 }, ng[C] = { 0 }, ref_pool = 0, k, op, busy = 0, retake = 0;	/* ng: not charged (A-24) */

		c = cfg(S, C, G);
		CHECK(iau2_init(&a, &c) == 0);
		for (op = 0; op < OPS; op++) {
			uint32_t core = rnd() % C;

			if (rnd() % 100 < 55) {
				s = iau2_slot_alloc(&a, core);
				if (ng[core] < G || ref_pool < a.pool_size) {
					CHECK(s < S && !owner[s]);
					if (s >= S || owner[s]) {
						break;
					}
					owner[s] = core + 1;
					charged[s] = ng[core] >= G;
					retake += !charged[s] && nh[core] >= G;	/* D-034 would have charged or refused it */
					ref_pool += charged[s];
					ng[core] += !charged[s];
					held[core][nh[core]++] = s;
					CHECK(a.sl[s].in_use && !!(a.sl[s].ret.state & IAU2_RS_POOL) == charged[s]);
				} else {
					CHECK(s == IAU2_NONE);
					busy++;
				}
			} else if (nh[core]) {
				k = rnd() % nh[core];
				s = held[core][k];
				held[core][k] = held[core][--nh[core]];
				owner[s] = 0;
				ref_pool -= charged[s];
				ng[core] -= !charged[s];
				iau2_slot_free(&a, s);
				CHECK(!a.sl[s].in_use);
			}
			if (op % 1000 == 999) {
				CHECK(counts_ok(&a));
				for (k = 0; k < C; k++) {
					CHECK(iau2_core_in_use(&a, k) == nh[k] && iau2_core_guar_in_use(&a, k) == ng[k]);
				}
				CHECK(iau2_pool_in_use(&a) == ref_pool);
			}
		}
		CHECK(counts_ok(&a) && iau2_pool_in_use(&a) == ref_pool);
		CHECK(busy > 0 && retake > 0);	/* the limits were reached; A-24 retakes happened */
		iau2_fini(&a);
	}

	/* (6) two threads: 1,000,000 allocs on one, all but the last 1,000 freed on the other */
	{
		pthread_t t;
		uint8_t *seen;
		uint32_t twice = 0, pooled = 0;

		c = cfg(TT_CAP, 4, 256);
		CHECK(iau2_init(&tt, &c) == 0);
		CHECK(pthread_create(&t, NULL, tt_free_thread, NULL) == 0);
		for (i = 0; i < TT_N; i++) {
			while ((s = iau2_slot_alloc(&tt, i % 4)) == IAU2_NONE) {
				sched_yield();
			}
			twice += tt_owner[s];	/* handed out again while still in use */
			tt_owner[s] = 1;
			tt_ch[i % TT_CAP] = s;
			__atomic_store_n(&tt_w, i + 1, __ATOMIC_RELEASE);
		}
		pthread_join(t, NULL);
		CHECK(twice == 0);
		seen = calloc(TT_CAP, 1);
		n = 0;
		for (i = TT_N - TT_KEEP; i < TT_N; i++) {
			s = tt_ch[i % TT_CAP];
			CHECK(tt.sl[s].in_use && !seen[s] && tt.sl[s].ret.core == i % 4 && tt_owner[s]);
			seen[s] = 1;
			pooled += (tt.sl[s].ret.state & IAU2_RS_POOL) != 0;
		}
		for (s = 0; s < TT_CAP; s++) {
			n += tt.sl[s].in_use;
		}
		CHECK(n == TT_KEEP && counts_ok(&tt));
		CHECK(iau2_pool_in_use(&tt) == pooled && pooled <= tt.pool_size);
		for (i = 0; i < 4; i++) {
			CHECK(iau2_core_in_use(&tt, i) == TT_KEEP / 4);
		}
		free(seen);
		iau2_fini(&tt);
	}

	/* drive and queue config checks */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 32, .queues = 2 };

		c = dcfg(64, 1, 0, 1, 2, 6);
		CHECK(iau2_init(&a, &c) == -EINVAL);	/* positions not a power of two */
		c.positions = 2 * IAU2_QUEUE_POSITIONS;
		CHECK(iau2_init(&a, &c) == -EINVAL);
		c = dcfg(64, 1, 0, 65, 2, 8);
		CHECK(iau2_init(&a, &c) == -EINVAL);	/* 130 queues */
		c = dcfg(64, 1, 0, 1, 0, 8);
		CHECK(iau2_init(&a, &c) == -EINVAL);
		c = dcfg(64, 1, 0, 1, 2, 8);
		CHECK(iau2_init(&a, &c) == 0);
		CHECK(iau2_drive_attach(&a, 1, &dc) == -EINVAL);
		dc.queues = 3;
		CHECK(iau2_drive_attach(&a, 0, &dc) == -EINVAL);
		dc.queues = 0;
		CHECK(iau2_drive_attach(&a, 0, &dc) == -EINVAL);
		dc.queues = 2;
		dc.block_size = 0;
		CHECK(iau2_drive_attach(&a, 0, &dc) == -EINVAL);
		dc.block_size = 512;
		dc.max_blocks = 0;
		CHECK(iau2_drive_attach(&a, 0, &dc) == -EINVAL);
		dc.max_blocks = 65537;
		CHECK(iau2_drive_attach(&a, 0, &dc) == -EINVAL);
		CHECK(!a.drive[0].attached);
		dc.max_blocks = 65536;
		CHECK(iau2_drive_attach(&a, 0, &dc) == 0 && a.drive[0].attached && a.drive[0].up);
		iau2_fini(&a);
	}

	/* (7) intake checks: drive 0 up (limit 32 blocks), drive 1 not attached, drive 2 down; 4 slots */
	{
		static const uint8_t unknown[] = { 9, 0x7F, 0x90, 0xFF };
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 32, .queues = 2 };
		struct iau2_rec out[2];
		struct iau2_desc d;

		c = dcfg(4, 2, 0, 3, 2, 8);
		CHECK(iau2_init(&a, &c) == 0);
		CHECK(iau2_drive_attach(&a, 0, &dc) == 0 && iau2_drive_attach(&a, 2, &dc) == 0);
		a.drive[2].up = 0;
		take(&a);
		for (i = 0; i < sizeof(unknown); i++) {
			d = dsc(unknown[i], 0, 0, 1, (uint8_t)i);
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BAD);
			CHECK(rejected(out, &d, IAU2_X_BAD_DESC, st(SPDK_NVME_SC_INVALID_OPCODE, 1)));
		}
		d = dsc(IAU2_OP_READ, 0, 1, 1, 20);	/* in range, not attached */
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BAD);
		CHECK(rejected(out, &d, IAU2_X_BAD_DESC, st(SPDK_NVME_SC_INVALID_NAMESPACE_OR_FORMAT, 1)));
		d = dsc(IAU2_OP_READ, 0, 3, 1, 21);	/* beyond cfg.drives */
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BAD);
		CHECK(rejected(out, &d, IAU2_X_BAD_DESC, st(SPDK_NVME_SC_INVALID_NAMESPACE_OR_FORMAT, 1)));
		d = dsc(IAU2_OP_WRITE, 0, 0, 33, 22);	/* above the transfer limit */
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BAD);
		CHECK(rejected(out, &d, IAU2_X_BAD_DESC, st(SPDK_NVME_SC_INVALID_FIELD, 1)));
		d = dsc(IAU2_OP_READ, 0, 2, 1, 23);	/* drive down: busy, retry after the reset */
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BUSY);
		CHECK(rejected(out, &d, IAU2_X_BUSY, st(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0)));
		d = dsc(IAU2_OP_READ, 0, 2, 33, 24);	/* down and above the limit: bad wins */
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BAD);
		CHECK(rejected(out, &d, IAU2_X_BAD_DESC, st(SPDK_NVME_SC_INVALID_FIELD, 1)));
		d = dsc(9, 0, 2, 1, 25);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BAD);
		CHECK(rejected(out, &d, IAU2_X_BAD_DESC, st(SPDK_NVME_SC_INVALID_OPCODE, 1)));
		d = dsc(IAU2_OP_DSM, 0, 0, 257, 26);	/* more than 256 ranges (cdw10 NR is 8 bits) */
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BAD);
		CHECK(rejected(out, &d, IAU2_X_BAD_DESC, st(SPDK_NVME_SC_INVALID_FIELD, 1)));
		CHECK(same(&a) && counts_ok(&a) && a.submit.fresh == 0);
		/* the limit is inclusive; all 4 slots taken, then busy with status 0, and bad still wins */
		for (i = 0; i < 3; i++) {
			d = dsc(IAU2_OP_READ, 0, 0, 32, (uint8_t)(30 + i));
			CHECK(iau2_admit(&a, i % 2, &d, out) == IAU2_A_ADMITTED);
		}
		d = dsc(IAU2_OP_WRITE_ZEROES, 0, 0, 33, 33);	/* moves no data: the transfer limit does not apply */
		CHECK(iau2_admit(&a, 1, &d, out) == IAU2_A_ADMITTED);
		take(&a);
		d = dsc(IAU2_OP_READ, 0, 0, 1, 40);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BUSY && rejected(out, &d, IAU2_X_BUSY, 0));
		d = dsc(IAU2_OP_READ, 0, 0, 33, 41);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BAD);
		CHECK(rejected(out, &d, IAU2_X_BAD_DESC, st(SPDK_NVME_SC_INVALID_FIELD, 1)));
		CHECK(same(&a) && counts_ok(&a));
		iau2_fini(&a);
	}

	/* (8) sharing (CP-6): 2 cores x 256 guaranteed, pool 8; core 0 takes its 256 and the whole pool */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 256, .queues = 2 };
		struct iau2_rec out[2];
		struct iau2_desc d;

		c = dcfg(2 * IAU2_GUARANTEE + 8, 2, IAU2_GUARANTEE, 1, 2, IAU2_QUEUE_POSITIONS);
		CHECK(iau2_init(&a, &c) == 0);
		CHECK(iau2_drive_attach(&a, 0, &dc) == 0);
		for (i = 0; i < IAU2_GUARANTEE + 8; i++) {
			d = dsc(IAU2_OP_READ, 0, 0, 8, (uint8_t)i);
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		}
		CHECK(iau2_core_in_use(&a, 0) == IAU2_GUARANTEE + 8 && iau2_pool_in_use(&a) == 8);
		/* a core at 256 or more is refused when the pool is empty */
		take(&a);
		d = dsc(IAU2_OP_READ, 0, 0, 8, 1);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BUSY && rejected(out, &d, IAU2_X_BUSY, 0) && same(&a));
		/* a core under 256 is admitted although the pool is exhausted by core 0 */
		for (i = 0; i < IAU2_GUARANTEE; i++) {
			d = dsc(IAU2_OP_READ, 0, 0, 8, (uint8_t)i);
			CHECK(iau2_admit(&a, 1, &d, out) == IAU2_A_ADMITTED);
		}
		CHECK(iau2_core_in_use(&a, 1) == IAU2_GUARANTEE && iau2_pool_in_use(&a) == 8);
		take(&a);
		CHECK(iau2_admit(&a, 1, &d, out) == IAU2_A_BUSY && rejected(out, &d, IAU2_X_BUSY, 0) && same(&a));
		CHECK(counts_ok(&a));
		iau2_fini(&a);
	}

	/* (9) queue room: 2 queues of 4 positions hold 3 each (NVMe: P - 1) */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 4096, .max_blocks = 64, .queues = 2 };
		struct iau2_rec out[2];
		struct iau2_desc d;

		c = dcfg(64, 1, 0, 1, 2, 4);
		CHECK(iau2_init(&a, &c) == 0);
		CHECK(iau2_drive_attach(&a, 0, &dc) == 0);
		for (i = 0; i < 6; i++) {
			d = dsc(IAU2_OP_READ, 0, 0, 1, (uint8_t)i);
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		}
		CHECK(a.submit.appended[0] == 3 && a.submit.appended[1] == 3);
		take(&a);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BUSY && rejected(out, &d, IAU2_X_BUSY, 0) && same(&a));
		/* the drive has read all of queue 1 (head 3) but completed none: still 3 in flight */
		__atomic_store_n(&a.finish.sq_head[1], 3, __ATOMIC_RELEASE);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BUSY && same(&a));
		/* one completion on queue 1, reported to the drive by the CQ head doorbell: the next admit goes there */
		__atomic_store_n(&a.finish.cq_reported[1], 1, __ATOMIC_RELEASE);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		CHECK(a.submit.appended[0] == 3 && a.submit.appended[1] == 4 && a.order[1 * 4 + 3] == 6);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BUSY);
		CHECK(counts_ok(&a) && iau2_core_in_use(&a, 0) == 7);
		iau2_fini(&a);
	}

	/* (10) queue choice: most free positions, ties to the lowest; drive 1 of 4 queues per drive = queues 4..6 */
	{
		struct iau2_drive_cfg dc = { .nsid = 2, .block_size = 512, .max_blocks = 64, .queues = 3 };
		struct iau2_rec out[2];
		struct iau2_desc d = dsc(IAU2_OP_WRITE, 0, 1, 4, 0);

		c = dcfg(64, 1, 0, 2, 4, 8);
		CHECK(iau2_init(&a, &c) == 0);
		CHECK(iau2_drive_attach(&a, 1, &dc) == 0);
		for (i = 0; i < 3; i++) {
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		}
		CHECK(a.submit.appended[4] == 1 && a.submit.appended[5] == 1 && a.submit.appended[6] == 1);
		CHECK(a.submit.appended[0] == 0 && a.submit.appended[3] == 0 && a.submit.appended[7] == 0);
		__atomic_store_n(&a.finish.sq_head[5], 1, __ATOMIC_RELEASE);
		__atomic_store_n(&a.finish.cq_reported[5], 1, __ATOMIC_RELEASE);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED && a.submit.appended[5] == 2);	/* 7 free */
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED && a.submit.appended[4] == 2);	/* 6, 6, 6 */
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED && a.submit.appended[5] == 3);	/* 5, 6, 6 */
		CHECK(a.submit.appended[6] == 1);
		iau2_fini(&a);
	}

	/* (11) an admitted descriptor: every w0 field into command and return memory; drive 127, 65,536 blocks */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 65536, .queues = 1 };
		struct iau2_rec out[2];
		struct iau2_desc d;

		c = dcfg(4, 2, 1, 128, 1, 8);
		CHECK(iau2_init(&a, &c) == 0);
		CHECK(iau2_drive_attach(&a, 127, &dc) == 0);
		a.finish.tick = 6;	/* stamp = tick mod 4 */
		/* reserved bit 23 set: it must not leak into the fields; bits 48-63 = list entries minus 1 (D-036) */
		d.w0 = IAU2_OP_WRITE | (uint64_t)(IAU2_F_FUA | IAU2_F_LIMITED_RETRY | IAU2_F_LIST) << 8 | 127ull << 16 |
		       1ull << 23 | 0xFFFFull << 24 | 0xFFull << 40 | 0xFFFFull << 48;
		d.lba = 0x0123456789ABCDEFull;
		d.buf = 0xFEDCBA9876543210ull;
		d.cb_arg = 0x1122334455667788ull;
		CHECK(iau2_admit(&a, 1, &d, out) == IAU2_A_ADMITTED);
		s = a.order[127 * 8 + 0];
		CHECK(s == 0 && a.submit.appended[127] == 1);
		CHECK(a.sl[s].cmd.op == IAU2_OP_WRITE && a.sl[s].cmd.flags == 7 && a.sl[s].cmd.nlb == 0xFFFF &&
		      a.sl[s].cmd.slba == d.lba && a.sl[s].cmd.buf == d.buf && a.sl[s].cmd.nent == 0xFFFF);
		CHECK(a.sl[s].ret.cb_arg == d.cb_arg && a.sl[s].ret.cb_idx == 0xFF && a.sl[s].ret.core == 1 && a.sl[s].ret.drive == 127);
		CHECK(a.sl[s].ret.state == 2);	/* stamp 2, not parked, charged to the guarantee */
		/* core 1's second IO: from the pool, the next queue position */
		a.finish.tick = 7;
		d = dsc(IAU2_OP_READ, 0, 127, 1, 3);
		CHECK(iau2_admit(&a, 1, &d, out) == IAU2_A_ADMITTED && a.submit.appended[127] == 2);
		s = a.order[127 * 8 + 1];
		CHECK(s == 1 && a.sl[s].cmd.op == IAU2_OP_READ && a.sl[s].cmd.flags == 0 && a.sl[s].cmd.nlb == 0 &&
		      a.sl[s].cmd.slba == d.lba && a.sl[s].ret.cb_idx == 3 && a.sl[s].ret.state == (IAU2_RS_POOL | 3));
		CHECK(counts_ok(&a));
		iau2_fini(&a);
	}

	/* (12) op NONE (the empty half of a ring line): empty, nothing touched */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct iau2_rec out[2], ref[2];
		struct iau2_desc d = { 0 };

		c = dcfg(4, 1, 0, 1, 1, 4);
		CHECK(iau2_init(&a, &c) == 0);
		CHECK(iau2_drive_attach(&a, 0, &dc) == 0);
		memset(out, 0x5A, sizeof(out));
		memcpy(ref, out, sizeof(out));
		take(&a);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_EMPTY);
		d = dsc(IAU2_OP_NONE, IAU2_F_FUA, 0, 2, 9);	/* op 0 with other fields set */
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_EMPTY);
		CHECK(same(&a) && memcmp(out, ref, sizeof(out)) == 0 && !a.sl[0].in_use);
		iau2_fini(&a);
	}

	/* (13) spec 3c test 1: the 64 bytes against native SPDK (golden), data pointers excluded and checked here apart */
	{
		static const struct { uint8_t op, flags; uint32_t count; uint64_t lba, buf; } g[7] = {
			{ IAU2_OP_READ, IAU2_F_FUA | IAU2_F_LIMITED_RETRY, 8, 0x123456789Aull, 0x40000200 },	/* 2 pages */
			{ IAU2_OP_WRITE, IAU2_F_FUA, 256, 0x123456789Aull, 0x40100000 },
			{ IAU2_OP_COMPARE, IAU2_F_LIMITED_RETRY, 1, 0x123456789Aull, 0x40200E00 },
			{ IAU2_OP_WRITE_ZEROES, IAU2_F_FUA | IAU2_F_LIMITED_RETRY, 65536, 0x123456789Aull, 0x40300000 },
			{ IAU2_OP_VERIFY, 0, 300, 0x123456789Aull, 0x40400000 },
			{ IAU2_OP_FLUSH, IAU2_F_FUA, 9, 0x123456789Aull, 0x40500000 },	/* fields set: none may leak */
			/* DSM (D-036): count = ranges, attributes in the low bits of the starting-block field */
			{ IAU2_OP_DSM, 0, 3, 0xABCDEF00ull | SPDK_NVME_DSM_ATTR_INTEGRAL_READ | SPDK_NVME_DSM_ATTR_DEALLOCATE,
			  0x40600FF0 },
		};
		struct iau2_drive_cfg dc = { .nsid = 5, .block_size = 512, .max_blocks = 256, .queues = 1 };
		struct spdk_nvme_cmd cmd[8];
		struct iau2_rec out[2];
		struct iau2_desc d;

		c = dcfg(16, 1, 0, 1, 1, 16);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		for (i = 0; i < 7; i++) {
			d = dsc(g[i].op, g[i].flags, 0, g[i].count, (uint8_t)i);
			d.lba = g[i].lba;
			d.buf = g[i].buf;
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		}
		CHECK(iau2_announce(&a, 0) == 7);
		CHECK(iau2_drive_read_sq(&a, 0, 0, 7, cmd) == 7);
		for (i = 0; i < 7; i++) {
			CHECK(golden_ok(&cmd[i], golden[i]) && cmd[i].cid == i);
		}
		CHECK(prp_covers(&a, &cmd[0], g[0].buf, 8 * 512) && cmd[0].dptr.prp.prp2 == 0x40001000);
		CHECK(prp_covers(&a, &cmd[1], g[1].buf, 256 * 512) && cmd[1].dptr.prp.prp2 == IAU2_LIST_ADDR(1));
		CHECK(prp_covers(&a, &cmd[2], g[2].buf, 512) && cmd[2].dptr.prp.prp2 == 0);	/* ends at the page end */
		CHECK(cmd[3].dptr.prp.prp1 == 0 && cmd[3].dptr.prp.prp2 == 0);	/* no data moves */
		CHECK(cmd[4].dptr.prp.prp1 == 0 && cmd[4].dptr.prp.prp2 == 0);
		CHECK(cmd[5].dptr.prp.prp1 == 0 && cmd[5].dptr.prp.prp2 == 0);
		CHECK(prp_covers(&a, &cmd[6], g[6].buf, 3 * 16) && cmd[6].dptr.prp.prp2 == 0x40601000);	/* range list */
		d = dsc(IAU2_OP_DSM, 0, 0, 256, 7);	/* 256 ranges, the most */
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		iau2_fini(&a);
	}

	/* (14) spec 3c test 2: command id = slot number, also for a reused slot; pass-through */
	{
		struct iau2_drive_cfg dc = { .nsid = 3, .block_size = 4096, .max_blocks = 32, .queues = 1 };
		struct spdk_nvme_cmd host, want, cmd[4];
		struct iau2_rec out[2];
		struct iau2_desc d;

		c = dcfg(8, 1, 0, 1, 1, 8);
		c.host_ptr = ident;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		for (i = 0; i < 3; i++) {
			d = dsc(IAU2_OP_READ, 0, 0, 1, (uint8_t)i);
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		}
		CHECK(iau2_announce(&a, 0) == 3 && iau2_drive_read_sq(&a, 0, 0, 3, cmd) == 3);
		CHECK(cmd[0].cid == 0 && cmd[1].cid == 1 && cmd[2].cid == 2);
		iau2_slot_free(&a, 1);	/* slot 1 comes back and is taken by the next IO, at queue position 3 */
		memset(&host, 0xA5, sizeof(host));
		host.cid = 0xBEEF;
		d = dsc(IAU2_OP_PASSTHRU, 0, 0, 1, 9);
		d.buf = (uintptr_t)&host;
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		CHECK(iau2_announce(&a, 0) == 4 && iau2_drive_read_sq(&a, 0, 3, 1, cmd) == 1);
		want = host;
		want.cid = 1;
		CHECK(memcmp(&cmd[0], &want, sizeof(want)) == 0);
		/* an address the accessor cannot map, or no accessor: a bad descriptor (D-037), nothing taken */
		take(&a);
		a.cfg.host_ptr = unmapped;
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BAD);
		CHECK(rejected(out, &d, IAU2_X_BAD_DESC, st(SPDK_NVME_SC_INVALID_FIELD, 1)));
		a.cfg.host_ptr = NULL;
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BAD);
		CHECK(rejected(out, &d, IAU2_X_BAD_DESC, st(SPDK_NVME_SC_INVALID_FIELD, 1)) && same(&a));
		/* T9 review I5: the command is copied at intake; the drive's read touches no host memory: host memory changed
		 * or unmapped by then, the drive still gets the command as admitted, with the slot's id */
		a.cfg.host_ptr = ident;
		ident_calls = 0;
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED && ident_calls == 1);
		memset(&host, 0x5A, sizeof(host));
		a.cfg.host_ptr = unmapped;
		CHECK(iau2_announce(&a, 0) == 5 && iau2_drive_read_sq(&a, 0, 4, 1, cmd) == 1 && cmd[0].cid == 3);
		want.cid = 3;
		CHECK(memcmp(&cmd[0], &want, sizeof(want)) == 0 && ident_calls == 1);
		iau2_fini(&a);
	}

	/* (15) spec 3c test 3: data pointers for one page, two pages, 128 KiB, each from a page start and an offset, and up
	 * to 2 MiB, the most one 4 KiB list page per slot covers (D-037; intake rejects more) */
	{
		static const struct { uint64_t buf; uint32_t blocks; uint64_t prp2; } v[9] = {
			{ 0x10000, 8, 0 },		/* one page */
			{ 0x10200, 4, 0 },		/* 2 KiB from offset 0x200: still one page */
			{ 0x10000, 16, 0x11000 },	/* two pages */
			{ 0x10200, 8, 0x11000 },	/* 4 KiB from an offset: two pages */
			{ 0x10000, 256, 1 },		/* 128 KiB: 32 pages, a list of 31 (1 = the slot's list address) */
			{ 0x10200, 256, 1 },		/* 128 KiB from an offset: 33 pages, a list of 32 */
			{ 0x10FFF, 1, 0x11000 },	/* 512 B from a page's last byte: two pages */
			{ 0x10E00, 1, 0 },		/* 512 B ending exactly at the page end: one page */
			{ 0x10200, 4096, 1 },		/* 2 MiB from an offset: 513 pages, a full list page of 512 */
		};
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 65536, .queues = 1 };
		struct spdk_nvme_cmd cmd[16];
		struct iau2_rec out[2];
		struct iau2_desc d;
		uint64_t e[2];

		c = dcfg(16, 1, 0, 1, 1, 16);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		for (i = 0; i < 9; i++) {
			d = dsc(IAU2_OP_READ, 0, 0, v[i].blocks, (uint8_t)i);
			d.buf = v[i].buf;
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		}
		/* 2 MiB plus one block, also when the drive's limit allows it: a bad descriptor */
		take(&a);
		for (i = 0; i < 3; i++) {
			d = dsc((uint8_t[]){ IAU2_OP_READ, IAU2_OP_WRITE, IAU2_OP_COMPARE }[i], 0, 0, 4097, 20);
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BAD);
			CHECK(rejected(out, &d, IAU2_X_BAD_DESC, st(SPDK_NVME_SC_INVALID_FIELD, 1)));
		}
		CHECK(same(&a));
		CHECK(iau2_announce(&a, 0) == 9 && iau2_drive_read_sq(&a, 0, 0, 9, cmd) == 9);
		for (i = 0; i < 9; i++) {
			CHECK(prp_covers(&a, &cmd[i], v[i].buf, v[i].blocks * 512ull));
			CHECK(cmd[i].dptr.prp.prp2 == (v[i].prp2 == 1 ? IAU2_LIST_ADDR(cmd[i].cid) : v[i].prp2));
		}
		/* a list read in parts: entry n = buffer page + (n + 1) x 4 KiB */
		CHECK(iau2_drive_read_list(&a, 0, cmd[5].cid, 30, 2, e) == 0 && e[0] == 0x10000 + 31 * 4096 &&
		      e[1] == 0x10000 + 32 * 4096);
		CHECK(iau2_drive_read_list(&a, 0, cmd[4].cid, 0, 1, e) == 0 && e[0] == 0x11000);
		/* beyond one list page, or no such slot */
		CHECK(iau2_drive_read_list(&a, 0, 0, 4096 / 8 - 1, 2, e) == -EINVAL);
		CHECK(iau2_drive_read_list(&a, 0, 16, 0, 1, e) == -EINVAL);
		/* T9 review M1: only a slot sent to that drive (spec 3e): another drive, a slot not in use */
		CHECK(iau2_drive_read_list(&a, 1, cmd[4].cid, 0, 1, e) == -EINVAL);
		CHECK(iau2_drive_read_list(&a, 0, 15, 0, 1, e) == -EINVAL);
		/* IAU2_F_LIST (D-036): SGL, one Last Segment descriptor at the buffer field, 16 B x (w0 bits 48-63 + 1) */
		d = dsc(IAU2_OP_WRITE, IAU2_F_LIST | IAU2_F_FUA, 0, 64, 7);
		d.w0 |= 4ull << 48;
		d.buf = 0xABC010;
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		CHECK(iau2_announce(&a, 0) == 10 && iau2_drive_read_sq(&a, 0, 9, 1, cmd) == 1);
		CHECK(cmd[0].psdt == SPDK_NVME_PSDT_SGL_MPTR_CONTIG && cmd[0].dptr.sgl1.address == 0xABC010 &&
		      cmd[0].dptr.sgl1.unkeyed.length == 5 * 16 &&
		      cmd[0].dptr.sgl1.unkeyed.type == SPDK_NVME_SGL_TYPE_LAST_SEGMENT &&
		      cmd[0].dptr.sgl1.unkeyed.subtype == SPDK_NVME_SGL_SUBTYPE_ADDRESS);
		CHECK(cmd[0].opc == SPDK_NVME_OPC_WRITE && cmd[0].cid == 9 && cmd[0].cdw10 == 0x1007 &&
		      cmd[0].cdw12 == (63 | SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS));
		iau2_fini(&a);
	}

	/* (16) spec 3c test 4: announce, reads beyond the announced tail, the read-up-to word; queue 0 of 8 positions */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[8];
		struct iau2_rec out[2];
		struct iau2_desc d;

		c = dcfg(64, 1, 0, 1, 2, 8);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		CHECK(iau2_announce(&a, 0) == -1 && iau2_announce(&a, 1) == -1);	/* nothing new */
		memset(cmd, 0x5A, sizeof(cmd));
		CHECK(iau2_drive_read_sq(&a, 0, 0, 8, cmd) == 0);
		for (i = 0; i < 8; i++) {
			CHECK(zeroed(&cmd[i]));
		}
		for (i = 0; i < 3; i++) {
			d = dsc(IAU2_OP_READ, 0, 0, 1, (uint8_t)i);
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		}
		/* appended but not announced: not visible */
		memset(cmd, 0x5A, sizeof(cmd));
		CHECK(iau2_drive_read_sq(&a, 0, 0, 2, cmd) == 0 && zeroed(&cmd[0]) && zeroed(&cmd[1]));
		CHECK(a.face[0].read_upto == 0);
		CHECK(iau2_announce(&a, 0) == 3 && iau2_announce(&a, 0) == -1);
		memset(cmd, 0x5A, sizeof(cmd));
		CHECK(iau2_drive_read_sq(&a, 0, 0, 5, cmd) == 3 && a.face[0].read_upto == 3);
		CHECK(cmd[0].cdw10 == 0x1000 && cmd[1].cdw10 == 0x1001 && cmd[2].cdw10 == 0x1002);
		CHECK(zeroed(&cmd[3]) && zeroed(&cmd[4]));
		/* the drive reports the 3 read, their completions reported back; 7 more wrap the queue (positions 3..7, 0, 1) */
		__atomic_store_n(&a.finish.sq_head[0], 3, __ATOMIC_RELEASE);
		__atomic_store_n(&a.finish.cq_reported[0], 3, __ATOMIC_RELEASE);
		for (i = 3; i < 10; i++) {
			d = dsc(IAU2_OP_READ, 0, 0, 1, (uint8_t)i);
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		}
		CHECK(iau2_announce(&a, 0) == 2);	/* 10 appended, tail position 10 mod 8 */
		CHECK(iau2_drive_read_sq(&a, 0, 3, 5, cmd) == 5 && a.face[0].read_upto == 8 && cmd[4].cdw10 == 0x1007);
		memset(cmd, 0x5A, sizeof(cmd));
		CHECK(iau2_drive_read_sq(&a, 0, 0, 4, cmd) == 2 && a.face[0].read_upto == 10);
		CHECK(cmd[0].cdw10 == 0x1008 && cmd[1].cdw10 == 0x1009 && zeroed(&cmd[2]) && zeroed(&cmd[3]));
		CHECK(iau2_drive_read_sq(&a, 1, 0, 1, cmd) == 0 && zeroed(&cmd[0]));	/* a queue the drive does not use */
		CHECK(iau2_drive_read_sq(&a, 2, 0, 1, cmd) == -EINVAL && iau2_drive_read_sq(&a, 0, 8, 1, cmd) == -EINVAL);
		CHECK(iau2_drive_read_sq(&a, 0, 6, 3, cmd) == -EINVAL);	/* past the queue's end */
		iau2_fini(&a);
	}

	/* (17) spec 3c test 5: submit thread (admit, announce) against a drive thread (read, check, complete) */
	{
		struct iau2_drive_cfg dc = { .nsid = 7, .block_size = 512, .max_blocks = 16, .queues = 2 };
		struct iau2_rec out[2];
		struct iau2_desc d;
		enum iau2_admit_res r;
		pthread_t t;

		c = dcfg(256, 1, 0, 1, 2, DT_P);
		CHECK(iau2_init(&dt, &c) == 0 && iau2_drive_attach(&dt, 0, &dc) == 0);
		CHECK(pthread_create(&t, NULL, dt_drive_thread, NULL) == 0);
		for (i = 0; i < DT_N; i++) {
			d = dsc(i & 1 ? IAU2_OP_WRITE : IAU2_OP_READ, 0, 0, i % 16 + 1, 0);
			d.lba = i;
			d.buf = 0x100000 + (uint64_t)i * 512;
			d.cb_arg = i;
			while ((r = iau2_admit(&dt, 0, &d, out)) == IAU2_A_BUSY) {
				iau2_announce(&dt, 0);
				iau2_announce(&dt, 1);
				sched_yield();
			}
			if (r != IAU2_A_ADMITTED) {
				printf("FAIL line %d: admit %u refused\n", __LINE__, i);
				return 1;
			}
			if (i % 4 == 3) {
				iau2_announce(&dt, 0);
				iau2_announce(&dt, 1);
			}
		}
		iau2_announce(&dt, 0);
		iau2_announce(&dt, 1);
		pthread_join(t, NULL);
		n = 0;
		for (i = 0; i < DT_N; i++) {
			n += dt_seen[i];
		}
		CHECK(dt_bad == 0 && dt_got == DT_N && n == DT_N);
		CHECK(counts_ok(&dt) && iau2_core_in_use(&dt, 0) == 0);
		CHECK(dt.face[0].read_upto + dt.face[1].read_upto == DT_N);
		iau2_fini(&dt);
	}

	/* (18) spec 3d test 1: a success completion frees the slot and yields one record */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[16];
		uint8_t line[64];

		c = dcfg(8, 2, 0, 2, 1, 8);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 1, &dc) == 0);
		submit(&a, 1, 1, 1, 7, cmd);
		s = cmd[0].cid;
		CHECK(iau2_finish_poll(&a, 1, 100) == 0 && iau2_line_ready(&a, 1, 100, line) == -1);	/* nothing yet */
		done(&a, 1, &cmd[0], 0);
		CHECK(iau2_finish_poll(&a, 1, 100) == 1 && iau2_finish_poll(&a, 1, 100) == 0);
		CHECK(!a.sl[s].in_use && iau2_core_in_use(&a, 1) == 0 && counts_ok(&a));
		CHECK(a.finish.sq_head[1] == 1 && a.finish.completed[1] == 1 && a.finish.dropped == 0);
		CHECK(iau2_line_ready(&a, 0, 100, line) == -1);	/* core 0 has nothing */
		CHECK(iau2_line_ready(&a, 1, 100, line) == 0);
		CHECK(rec_ok(line, 0, 7, IAU2_RF_VALID) && padded(line, 1));	/* status without the phase tag */
		CHECK(iau2_line_ready(&a, 1, 100, line) == -1);	/* sent once */
		/* the slot came back: the next IO takes it */
		submit(&a, 0, 1, 1, 8, cmd);
		CHECK(cmd[0].cid == s);
		done(&a, 1, &cmd[0], 0);
		CHECK(iau2_finish_poll(&a, 1, 100) == 1 && iau2_line_ready(&a, 0, 100, line) == 0 && rec_ok(line, 0, 8, IAU2_RF_VALID));
		/* a detached core (Task 7 sets the flag): its slots free silently, after success or error */
		submit(&a, 1, 1, 2, 20, cmd);
		a.finish.detached[1] = 1;
		done(&a, 1, &cmd[0], 0);
		done(&a, 1, &cmd[1], SPDK_NVME_SC_DATA_TRANSFER_ERROR);
		CHECK(iau2_finish_poll(&a, 1, 200) == 2 && iau2_core_in_use(&a, 1) == 0 && counts_ok(&a));
		CHECK(iau2_line_ready(&a, 1, 200, line) == -1);
		iau2_fini(&a);
	}

	/* (19) spec 3d test 2: stray command ids (beyond the slots, not in use, at another drive) and a duplicate are dropped
	 * and counted; each still consumes its completion queue entry */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[16];
		uint8_t line[64];

		c = dcfg(8, 1, 0, 2, 1, 8);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0 && iau2_drive_attach(&a, 1, &dc) == 0);
		submit(&a, 0, 0, 1, 1, cmd);
		submit(&a, 0, 1, 1, 2, cmd + 1);
		drive_cpl(&a, 0, 8, 0, 0);		/* beyond the slots */
		drive_cpl(&a, 0, 5, 0, 0);		/* not in use */
		done(&a, 0, &cmd[1], 0);		/* in use, but at drive 1 */
		done(&a, 0, &cmd[0], 0);
		done(&a, 0, &cmd[0], 0);		/* duplicate: the slot is free by now */
		CHECK(iau2_finish_poll(&a, 0, 0) == 5 && a.finish.dropped == 4 && a.finish.completed[0] == 5);
		CHECK(!a.sl[cmd[0].cid].in_use && a.sl[cmd[1].cid].in_use && iau2_core_in_use(&a, 0) == 1);
		CHECK(iau2_line_ready(&a, 0, 0, line) == 0 && rec_ok(line, 0, 1, IAU2_RF_VALID) && padded(line, 1));
		CHECK(iau2_line_ready(&a, 0, 0, line) == -1);
		done(&a, 1, &cmd[1], 0);
		CHECK(iau2_finish_poll(&a, 1, 0) == 1 && a.finish.dropped == 4 && iau2_core_in_use(&a, 0) == 0 && counts_ok(&a));
		iau2_fini(&a);
	}

	/* (20) spec 3d test 3: an error parks the slot and yields a two-position exception that never straddles a line */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[16];
		uint16_t err = st(SPDK_NVME_SC_DATA_TRANSFER_ERROR, 0);
		uint8_t line[64];
		struct iau2_exc x;
		struct iau2_rec r;

		c = dcfg(8, 1, 0, 2, 1, 8);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 1, &dc) == 0);
		submit(&a, 0, 1, 6, 0, cmd);
		for (i = 0; i < 6; i++) {
			done(&a, 1, &cmd[i], i == 3 || i == 5 ? SPDK_NVME_SC_DATA_TRANSFER_ERROR : 0);
		}
		/* three records, then the exception does not fit the one position left: the line is closed */
		CHECK(iau2_finish_poll(&a, 1, 0) == 3);
		CHECK(iau2_line_ready(&a, 0, 0, line) == 0);
		CHECK(rec_ok(line, 0, 0, IAU2_RF_VALID) && rec_ok(line, 1, 1, IAU2_RF_VALID) && rec_ok(line, 2, 2, IAU2_RF_VALID));
		CHECK(padded(line, 3));
		/* exception 3 at positions 0-1, record 4, exception 5 again does not fit */
		CHECK(iau2_finish_poll(&a, 1, 0) == 2 && iau2_line_ready(&a, 0, 0, line) == 1);
		r = pos(line, 0);
		memcpy(&x, line + 16, sizeof(x));
		CHECK(r.flags == (IAU2_RF_VALID | IAU2_RF_EXC) && r.cb_arg == 0xA003 && r.cb_idx == 3 && r.cdw0 == 3 &&
		      r.status == err);
		CHECK(x.slot == cmd[3].cid && x.kind == IAU2_X_ERROR && x.drive == 1 && line[31] == 0);
		CHECK(rec_ok(line, 2, 4, IAU2_RF_VALID) && padded(line, 3));
		CHECK(iau2_finish_poll(&a, 1, 0) == 1 && iau2_line_ready(&a, 0, 0, line) == 2);
		memcpy(&x, line + 16, sizeof(x));
		CHECK(pos(line, 0).flags == (IAU2_RF_VALID | IAU2_RF_EXC) && pos(line, 0).cb_arg == 0xA005 && x.slot == cmd[5].cid);
		CHECK(padded(line, 2));
		/* parked: still in use, charged to the core */
		CHECK(a.sl[cmd[3].cid].in_use && (a.sl[cmd[3].cid].ret.state & IAU2_RS_PARKED) && a.sl[cmd[5].cid].in_use);
		CHECK((a.sl[cmd[5].cid].ret.state & IAU2_RS_PARKED) && iau2_core_in_use(&a, 0) == 2 && counts_ok(&a));
		/* a second completion for a parked slot: dropped (late completions are Task 7's) */
		done(&a, 1, &cmd[3], 0);
		CHECK(iau2_finish_poll(&a, 1, 0) == 1 && a.finish.dropped == 1 && a.sl[cmd[3].cid].in_use);
		CHECK(iau2_line_ready(&a, 0, 0, line) == -1);
		iau2_fini(&a);
	}

	/* (21) spec 3d test 4: the send rule with a 128 ns hold */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[128];
		uint8_t line[64];

		c = dcfg(64, 1, 0, 1, 1, 64);
		c.hold_ns = 128;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 12, 0, cmd);
		/* a quiet core (no record before): at once */
		done(&a, 0, &cmd[0], 0);
		CHECK(iau2_finish_poll(&a, 0, 1000) == 1 && iau2_line_ready(&a, 0, 1000, line) == 0);
		/* four within the hold of the previous: a full line goes at once */
		for (i = 1; i <= 4; i++) {
			done(&a, 0, &cmd[i], 0);
		}
		CHECK(iau2_finish_poll(&a, 0, 1050) == 4 && iau2_line_ready(&a, 0, 1050, line) == 1);
		CHECK(rec_ok(line, 0, 1, IAU2_RF_VALID) && rec_ok(line, 3, 4, IAU2_RF_VALID));
		/* the previous record more than 128 ns ago: at once */
		done(&a, 0, &cmd[5], 0);
		CHECK(iau2_finish_poll(&a, 0, 5000) == 1 && iau2_line_ready(&a, 0, 5000, line) == 2);
		/* within 128 ns of the previous: held until 128 ns after the line's first record; a later one does not extend it */
		done(&a, 0, &cmd[6], 0);
		CHECK(iau2_finish_poll(&a, 0, 5050) == 1 && iau2_line_ready(&a, 0, 5050, line) == -1);
		done(&a, 0, &cmd[7], 0);
		CHECK(iau2_finish_poll(&a, 0, 5100) == 1 && iau2_line_ready(&a, 0, 5177, line) == -1);
		CHECK(iau2_line_ready(&a, 0, 5178, line) == 3);
		CHECK(rec_ok(line, 0, 6, IAU2_RF_VALID) && rec_ok(line, 1, 7, IAU2_RF_VALID) && padded(line, 2));
		/* hold 0: always at once */
		a.cfg.hold_ns = 0;
		for (i = 8; i < 10; i++) {
			done(&a, 0, &cmd[i], 0);
			CHECK(iau2_finish_poll(&a, 0, 5179) == 1 && iau2_line_ready(&a, 0, 5179, line) == (int)(i - 4));
			CHECK(rec_ok(line, 0, i, IAU2_RF_VALID) && padded(line, 1));
		}
		iau2_fini(&a);
	}

	/* (22) spec 3d test 5: position 0 is written last (TSan checks the release / acquire pairing) */
	{
		pthread_t t;
		struct iau2_rec r[4];
		uint8_t lap;
		uint32_t k;

		CHECK(pthread_create(&t, NULL, ls_reader, NULL) == 0);
		for (i = 0; i < LS_N; i++) {
			while (i - __atomic_load_n(&ls_read, __ATOMIC_ACQUIRE) >= LS_R) {
				sched_yield();
			}
			lap = i / LS_R & 1 ? IAU2_RF_LAP : 0;
			for (k = 0; k < 4; k++) {
				r[k] = (struct iau2_rec) { .cb_arg = 4ull * i + k, .cdw0 = i, .flags = IAU2_RF_VALID | lap };
			}
			iau2_line_store(ls_ring[i % LS_R], (const uint8_t *)r);
		}
		pthread_join(t, NULL);
		CHECK(ls_bad == 0 && ls_read == LS_N);
	}

	/* (23) spec 3d test 6: the ring line advances per sent line, IAU2_RF_LAP toggles at every wrap */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[16];
		uint8_t line[64];
		struct iau2_rec r;

		c = dcfg(8, 2, 0, 1, 1, 8);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		a.stage[1].rec_lines = 4;	/* core 1 registered a 4-line ring */
		for (i = 0; i < 9; i++) {
			iau2_set_fetched(&a, 1, i + 1);
			CHECK(iau2_line_ready(&a, 1, 1000ull * i, line) == (int)(i % 4));
			r = pos(line, 0);
			CHECK(r.cdw0 == i + 1 && r.flags == (IAU2_RF_VALID | IAU2_RF_FETCHED | (i / 4 & 1 ? IAU2_RF_LAP : 0)));
			CHECK(padded(line, 1));
		}
		/* core 0, the default ring: lap 0 up to its last line, then line 0 with LAP, also in records and exceptions */
		for (i = 0; i < IAU2_REC_LINES; i++) {
			iau2_set_fetched(&a, 0, i + 1);
			CHECK(iau2_line_ready(&a, 0, 1000ull * i, line) == (int)i && pos(line, 0).flags == (IAU2_RF_VALID | IAU2_RF_FETCHED));
		}
		submit(&a, 0, 0, 2, 3, cmd);
		done(&a, 0, &cmd[0], 0);
		CHECK(iau2_finish_poll(&a, 0, 1ull << 40) == 1 && iau2_line_ready(&a, 0, 1ull << 40, line) == 0);
		CHECK(rec_ok(line, 0, 3, IAU2_RF_VALID | IAU2_RF_LAP) && padded(line, 1));
		done(&a, 0, &cmd[1], SPDK_NVME_SC_DATA_TRANSFER_ERROR);
		CHECK(iau2_finish_poll(&a, 0, 1ull << 40) == 1 && iau2_line_ready(&a, 0, 1ull << 40, line) == 1);
		CHECK(pos(line, 0).flags == (IAU2_RF_VALID | IAU2_RF_EXC | IAU2_RF_LAP) && line[31] == 0 && padded(line, 2));
		iau2_fini(&a);
	}

	/* (24) spec 3d test 7 (spec 3a): a FETCHED record rides in the next line when the count changed; a count-only line
	 * when nothing else is due, under the same hold rule */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[32];
		uint8_t line[64];
		struct iau2_rec r;

		c = dcfg(16, 1, 0, 1, 1, 16);
		c.hold_ns = 128;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 6, 0, cmd);
		CHECK(iau2_line_ready(&a, 0, 0, line) == -1);	/* count unchanged, nothing staged */
		iau2_set_fetched(&a, 0, 5);
		done(&a, 0, &cmd[0], 0);
		CHECK(iau2_finish_poll(&a, 0, 1000) == 1 && iau2_line_ready(&a, 0, 1000, line) == 0);
		r = pos(line, 1);
		CHECK(rec_ok(line, 0, 0, IAU2_RF_VALID) && r.cb_arg == 0 && r.cdw0 == 5 && r.status == 0 && r.cb_idx == 0 &&
		      r.flags == (IAU2_RF_VALID | IAU2_RF_FETCHED) && padded(line, 2));
		/* unchanged: no FETCHED */
		done(&a, 0, &cmd[1], 0);
		CHECK(iau2_finish_poll(&a, 0, 2000) == 1 && iau2_line_ready(&a, 0, 2000, line) == 1);
		CHECK(rec_ok(line, 0, 1, IAU2_RF_VALID) && padded(line, 1));
		/* a full line has no room: the count goes in the next line, count-only, held like a record */
		iau2_set_fetched(&a, 0, 9);
		for (i = 2; i < 6; i++) {
			done(&a, 0, &cmd[i], 0);
		}
		CHECK(iau2_finish_poll(&a, 0, 3000) == 4 && iau2_line_ready(&a, 0, 3000, line) == 2);
		CHECK(rec_ok(line, 3, 5, IAU2_RF_VALID));
		CHECK(iau2_line_ready(&a, 0, 3000, line) == -1 && iau2_line_ready(&a, 0, 3127, line) == -1);
		CHECK(iau2_line_ready(&a, 0, 3128, line) == 3);
		CHECK(pos(line, 0).cdw0 == 9 && pos(line, 0).flags == (IAU2_RF_VALID | IAU2_RF_FETCHED) && padded(line, 1));
		/* a quiet core whose count changed: a count-only line at once, once */
		iau2_set_fetched(&a, 0, 12);
		CHECK(iau2_line_ready(&a, 0, 10000, line) == 4 && pos(line, 0).cdw0 == 12 && padded(line, 1));
		CHECK(iau2_line_ready(&a, 0, 20000, line) == -1);
		iau2_fini(&a);
	}

	/* (25) spec 3d test 8 (spec 3c): the drive's completion queue (phase tag flips at the wrap, consumed in order) and
	 * the "completions consumed" doorbell (after 64, or when idle with at least one unreported) */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[256];
		struct spdk_nvme_cpl k = { 0 };
		struct iau2_rec out[2];
		struct iau2_desc d;
		uint8_t line[64];
		int db;

		c = dcfg(16, 1, 0, 1, 1, 4);	/* 4 positions: at most 3 in flight */
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 3, 0, cmd);
		done(&a, 0, &cmd[2], 0);
		done(&a, 0, &cmd[0], 0);
		done(&a, 0, &cmd[1], 0);
		CHECK((a.cq[0].status_raw & 1) && (a.cq[1].status_raw & 1) && (a.cq[2].status_raw & 1) && a.cq[0].cid == cmd[2].cid);
		CHECK(iau2_cq_doorbell(&a, 0) == -1);	/* nothing consumed */
		CHECK(iau2_finish_poll(&a, 0, 0) == 3 && iau2_line_ready(&a, 0, 0, line) == 0);
		CHECK(rec_ok(line, 0, 2, IAU2_RF_VALID) && rec_ok(line, 1, 0, IAU2_RF_VALID) && rec_ok(line, 2, 1, IAU2_RF_VALID));
		CHECK(iau2_cq_doorbell(&a, 0) == 3 && iau2_cq_doorbell(&a, 0) == -1);	/* idle with 3 unreported */
		/* the 3 consumed free queue room only once the glue has written the drive's CQ head doorbell */
		d = dsc(IAU2_OP_READ, 0, 0, 1, 50);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BUSY);
		iau2_cq_doorbell_done(&a, 0);
		CHECK(a.finish.cq_reported[0] == 3);
		submit(&a, 0, 0, 3, 3, cmd);
		for (i = 0; i < 3; i++) {
			done(&a, 0, &cmd[i], 0);	/* positions 3, 0, 1: the phase tag flips at the wrap */
		}
		CHECK((a.cq[3].status_raw & 1) && !(a.cq[0].status_raw & 1) && !(a.cq[1].status_raw & 1));
		CHECK(a.face[0].cq_written == 6 && iau2_finish_poll(&a, 0, 0) == 3 && a.finish.completed[0] == 6);
		CHECK(iau2_line_ready(&a, 0, 0, line) == 1 && rec_ok(line, 0, 3, IAU2_RF_VALID) && rec_ok(line, 2, 5, IAU2_RF_VALID));
		CHECK(iau2_cq_doorbell(&a, 0) == 2 && a.finish.cq_reported[0] == 3);
		iau2_cq_doorbell_done(&a, 0);
		CHECK(a.finish.cq_reported[0] == 6);
		CHECK(iau2_drive_write_cpl(&a, 1, &k) == -EINVAL);	/* no such queue */
		iau2_fini(&a);
		/* 128 positions, 70 completions waiting: polls of 4 (one staging line); the head goes out at 64 and, idle, at 70 */
		c = dcfg(128, 1, 0, 1, 1, 128);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 70, 0, cmd);
		for (i = 0; i < 70; i++) {
			done(&a, 0, &cmd[i], 0);
		}
		n = 0;
		while (a.finish.completed[0] < 70 && n++ < 100) {
			db = iau2_finish_poll(&a, 0, 0);
			CHECK(db == (a.finish.completed[0] == 70 ? 2 : 4));
			db = iau2_cq_doorbell(&a, 0);
			CHECK(db == (a.finish.completed[0] == 64 ? 64 : a.finish.completed[0] == 70 ? 70 : -1));
			CHECK(iau2_line_ready(&a, 0, 0, line) >= 0);
		}
		CHECK(a.finish.completed[0] == 70 && iau2_cq_doorbell(&a, 0) == -1 && iau2_core_in_use(&a, 0) == 0);
		iau2_fini(&a);
	}

	/* (26) spec 3d test 9: end to end in one thread: 2 cores, 2 drives x 2 queues, completions in a shuffled order,
	 * busy answers through the mailbox; every admitted IO yields exactly one record, counters back to zero */
	{
		enum { P = 32 };
		static struct { uint16_t cid; uint8_t q; uint32_t io; } pend[256];
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 2 };
		struct spdk_nvme_cmd cmd[2 * P];
		struct iau2_rec out[2], rej[2];
		struct iau2_desc d;
		enum iau2_admit_res res;
		uint32_t next = 0, busy = 0, np = 0, have_rej = 0, rej_core = 0, steps = 0, q, j, core;
		uint64_t now = 0;
		uint8_t line[64];
		int li;

		c = dcfg(96, 2, 32, 2, 2, P);	/* 4 queues x 31 > 96 slots: busy from both slots and queue room */
		c.hold_ns = 128;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0 && iau2_drive_attach(&a, 1, &dc) == 0);
		while ((e2e_recs < E2E_N || e2e_busy_got < busy || have_rej) && steps++ < 10000000) {
			/* submit half: admit until busy; the busy answer goes to the core's mailbox, kept while that is full */
			while (next < E2E_N) {
				if (have_rej) {
					/* its line as the glue stamps it (Task 12b): the glue's fetched count stops at a
					 * descriptor whose rejection waits for the mailbox, so that line is the current one */
					((struct iau2_exc *)&rej[1])->line = e2e_fetched[rej_core];
					if (iau2_reject_push(&a, rej_core, rej) != 0) {
						break;
					}
					have_rej = 0;
					busy++;
				}
				core = next % 2;
				d = dsc(IAU2_OP_READ, 0, next / 2 % 2, 1, (uint8_t)next);
				d.lba = next;
				d.cb_arg = next;
				res = iau2_admit(&a, core, &d, out);
				if (res == IAU2_A_BUSY) {
					memcpy(rej, out, sizeof(rej));
					rej_core = core;
					have_rej = 1;
					break;
				}
				CHECK(res == IAU2_A_ADMITTED);
				next++;
			}
			/* the drive: everything announced is read, then a few completions in a random order */
			for (q = 0; q < 4; q++) {
				iau2_announce(&a, q);
				n = drive_read(&a, q, cmd);
				for (j = 0; j < n; j++) {
					pend[np].cid = cmd[j].cid;
					pend[np].q = (uint8_t)q;
					pend[np++].io = cmd[j].cdw10;
				}
			}
			for (j = rnd() % 8; j > 0 && np > 0; j--) {
				i = rnd() % np;
				drive_cpl(&a, pend[i].q, pend[i].cid, pend[i].io, 0);
				pend[i] = pend[--np];
			}
			/* completion half */
			for (q = 0; q < 4; q++) {
				iau2_finish_poll(&a, q, now);
				if (iau2_cq_doorbell(&a, q) >= 0) {
					iau2_cq_doorbell_done(&a, q);	/* the doorbell is written at once here */
				}
			}
			for (core = 0; core < 2; core++) {
				if (rnd() % 4 == 0) {
					iau2_set_fetched(&a, core, ++e2e_fetched[core]);
				}
				while ((li = iau2_line_ready(&a, core, now, line)) >= 0) {
					e2e_line(core, li, line);
				}
			}
			now += 13;
		}
		for (core = 0; core < 2; core++) {	/* held count-only lines go out when the hold ends */
			while ((li = iau2_line_ready(&a, core, now + 1000, line)) >= 0) {
				e2e_line(core, li, line);
			}
		}
		n = 0;
		for (i = 0; i < E2E_N; i++) {
			n += e2e_got[i];
		}
		CHECK(e2e_recs == E2E_N && n == E2E_N && np == 0 && !have_rej);
		CHECK(busy > 0 && e2e_busy_got == busy && e2e_idx[0] > IAU2_REC_LINES && e2e_idx[1] > IAU2_REC_LINES);
		CHECK(e2e_last_f[0] == e2e_fetched[0] && e2e_last_f[1] == e2e_fetched[1]);
		CHECK(counts_ok(&a) && iau2_core_in_use(&a, 0) == 0 && iau2_core_in_use(&a, 1) == 0 && iau2_pool_in_use(&a) == 0);
		CHECK(a.finish.dropped == 0);
		iau2_fini(&a);
	}

	/* (27) rejections reach the staging line through the core's mailbox, after the finisher's records (spec 3f) */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[16];
		struct iau2_rec out[2];
		struct iau2_desc d = dsc(9, 0, 0, 1, 40);
		uint8_t line[64];
		struct iau2_exc x;

		c = dcfg(8, 2, 0, 1, 1, 8);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		CHECK(iau2_admit(&a, 1, &d, out) == IAU2_A_BAD);
		for (i = 0; i < IAU2_REJ_N; i++) {
			out[0].cb_arg = i;
			CHECK(iau2_reject_push(&a, 1, out) == 0);
		}
		CHECK(iau2_reject_push(&a, 1, out) == -EAGAIN);	/* full */
		submit(&a, 1, 0, 1, 9, cmd);
		done(&a, 0, &cmd[0], 0);
		CHECK(iau2_finish_poll(&a, 0, 0) == 1 && iau2_line_ready(&a, 1, 0, line) == 0);
		memcpy(&x, line + 32, sizeof(x));
		CHECK(rec_ok(line, 0, 9, IAU2_RF_VALID) && pos(line, 1).cb_arg == 0 && pos(line, 1).cb_idx == 40 &&
		      pos(line, 1).flags == (IAU2_RF_VALID | IAU2_RF_EXC) &&
		      pos(line, 1).status == st(SPDK_NVME_SC_INVALID_OPCODE, 1));
		CHECK(x.slot == IAU2_NONE && x.kind == IAU2_X_BAD_DESC && padded(line, 3));
		out[0].cb_arg = IAU2_REJ_N;
		CHECK(iau2_reject_push(&a, 1, out) == 0);	/* room again */
		for (i = 1; (s = (uint32_t)iau2_line_ready(&a, 1, 0, line)) != (uint32_t)-1; i += 2) {
			CHECK(s == (i + 1) / 2 && pos(line, 0).cb_arg == i && pos(line, 2).cb_arg == i + 1);
		}
		CHECK(i == IAU2_REJ_N + 1 && iau2_line_ready(&a, 0, 0, line) == -1);	/* two per line; core 0 had none */
		iau2_fini(&a);
	}

	/* (28) review fix: sustained load, each poll finds at least 4 completions of the core (its line is full before the
	 * record writer runs), the fetched count changes and a rejection is queued every round: neither is starved */
	{
		static struct spdk_nvme_cmd cmd[2 * IAU2_QUEUE_POSITIONS];	/* drive_read fills up to two reads */
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct iau2_rec out[2];
		struct iau2_desc d = dsc(9, 0, 0, 1, 0);
		uint32_t io, round, k;
		uint8_t line[64];
		int li;

		c = dcfg(1024, 1, 0, 1, 1, IAU2_QUEUE_POSITIONS);
		c.hold_ns = 128;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BAD);
		submit(&a, 0, 0, 8, 0, cmd);	/* a backlog of 8 completions */
		for (k = 0; k < 8; k++) {
			done(&a, 0, &cmd[k], 0);
		}
		for (io = 8, round = 0; round < 50; round++, io += 4) {
			iau2_set_fetched(&a, 0, fr_cur = round + 1);
			out[0].cb_arg = round;
			fr_push_line[round] = fr_lines;
			CHECK(iau2_reject_push(&a, 0, out) == 0);
			submit(&a, 0, 0, 4, io, cmd);
			for (k = 0; k < 4; k++) {
				done(&a, 0, &cmd[k], 0);
			}
			/* one glue pass: poll, doorbell, one line (full: sent at once) */
			CHECK(iau2_finish_poll(&a, 0, 10ull * round) > 0);
			if (iau2_cq_doorbell(&a, 0) >= 0) {
				iau2_cq_doorbell_done(&a, 0);
			}
			li = iau2_line_ready(&a, 0, 10ull * round, line);
			CHECK(li >= 0);
			if (li >= 0) {
				fr_take(line);
			}
		}
		for (k = 0; k < 1000 && (fr_recs < io || fr_rejs < 50); k++) {	/* the backlog drains */
			iau2_finish_poll(&a, 0, 1000 + 1000ull * k);
			while ((li = iau2_line_ready(&a, 0, 1000 + 1000ull * k, line)) >= 0) {
				fr_take(line);
			}
		}
		CHECK(fr_recs == io && fr_rejs == 50 && fr_reported == fr_cur && iau2_core_in_use(&a, 0) == 0);
		iau2_fini(&a);
	}

	/* (29) review fix: P = 64, a long random run with the doorbell written late: the drive's view of its completion
	 * queue (written minus the head it was given) never exceeds P - 1, nor does intake's unreported count */
	{
		enum { P = 64, N = 200000 };
		static struct { uint16_t cid; uint32_t io; } pend[256];
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[2 * P];
		struct iau2_rec out[2], r;
		struct iau2_desc d;
		enum iau2_admit_res res;
		uint32_t next = 0, np = 0, told = 0, pending = 0, have = 0, worst = 0, recs = 0, steps = 0, j, k;
		uint8_t line[64];

		c = dcfg(256, 1, 0, 1, 1, P);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		while (recs < N && steps++ < 10000000) {
			for (j = rnd() % 8; j > 0 && next < N; j--) {
				d = dsc(IAU2_OP_READ, 0, 0, 1, (uint8_t)next);
				d.lba = next;
				d.cb_arg = next;
				if ((res = iau2_admit(&a, 0, &d, out)) == IAU2_A_BUSY) {
					break;
				}
				CHECK(res == IAU2_A_ADMITTED && a.submit.appended[0] - a.finish.cq_reported[0] <= P - 1);
				next++;
			}
			iau2_announce(&a, 0);
			n = drive_read(&a, 0, cmd);
			for (j = 0; j < n; j++) {
				pend[np].cid = cmd[j].cid;
				pend[np++].io = cmd[j].cdw10;
			}
			for (j = rnd() % 8; j > 0 && np > 0; j--) {	/* the drive completes a few, in any order */
				i = rnd() % np;
				drive_cpl(&a, 0, pend[i].cid, pend[i].io, 0);
				worst = a.face[0].cq_written - told > worst ? a.face[0].cq_written - told : worst;
				pend[i] = pend[--np];
			}
			iau2_finish_poll(&a, 0, 0);
			while (iau2_line_ready(&a, 0, 0, line) >= 0) {
				for (k = 0; k < 4 && ((r = pos(line, k)).flags & IAU2_RF_VALID); k++) {
					recs++;
				}
			}
			/* the glue writes the head to the drive's doorbell some passes after it was due */
			if (!have && iau2_cq_doorbell(&a, 0) >= 0) {
				pending = a.finish.completed[0];
				have = 1;
			}
			if (have && rnd() % 3 == 0) {
				told = pending;
				have = 0;
				iau2_cq_doorbell_done(&a, 0);
			}
		}
		CHECK(recs == N && worst <= P - 1 && worst >= P - 4);	/* the bound is reached, never passed */
		CHECK(counts_ok(&a) && iau2_core_in_use(&a, 0) == 0 && a.finish.dropped == 0);
		iau2_fini(&a);
	}

	/* (30) review fix: the crossings on four threads (TSan), exactly once at the end */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 2 };
		struct iau2_rec out[2];
		struct iau2_desc d;
		enum iau2_admit_res res = IAU2_A_ADMITTED;
		pthread_t t[3];

		c = dcfg(256, 1, 0, 1, 2, MT_P);
		c.hold_ns = 64;
		c.tick_ns = 4096;
		CHECK(iau2_init(&mt, &c) == 0 && iau2_drive_attach(&mt, 0, &dc) == 0);
		mt.stage[0].rec_lines = MT_R;
		CHECK(pthread_create(&t[0], NULL, mt_drive, NULL) == 0 && pthread_create(&t[1], NULL, mt_cpl, NULL) == 0 &&
		      pthread_create(&t[2], NULL, mt_reader, NULL) == 0);
		for (i = 0; i < MT_N && res == IAU2_A_ADMITTED; i++) {
			d = dsc(IAU2_OP_READ, 0, 0, 1, (uint8_t)i);
			d.lba = i;
			d.cb_arg = i;
			while ((res = iau2_admit(&mt, 0, &d, out)) == IAU2_A_BUSY) {
				((struct iau2_exc *)&out[1])->line = i / 2;	/* as the glue stamps it (Task 12b) */
				((struct iau2_exc *)&out[1])->half = i % 2;
				while (iau2_reject_push(&mt, 0, out) != 0) {
					sched_yield();
				}
				mt_busy++;
				mt_pass();	/* parked slots come back only by a decision, the drive by the requeue */
				sched_yield();
			}
			if (res == IAU2_A_ADMITTED && i % 997 == 0) {	/* likely not yet announced: cancelled */
				struct iau2_desc e = ctl(IAU2_OP_ABORT, 0, 0, 0, i);

				e.buf = MT_ANS;
				mt_aborts += iau2_admit(&mt, 0, &e, out) == IAU2_A_CONTROL;
			}
			if (i == MT_N / 2) {	/* the drive is reset: quiet, everything it wrote consumed, then the commands */
				__atomic_store_n(&mt_quiesce, 1, __ATOMIC_RELEASE);
				while (!__atomic_load_n(&mt_quiet, __ATOMIC_ACQUIRE) ||
				       __atomic_load_n(&mt.finish.completed[0], __ATOMIC_ACQUIRE) != mt.face[0].cq_written ||
				       __atomic_load_n(&mt.finish.completed[1], __ATOMIC_ACQUIRE) != mt.face[1].cq_written) {
					mt_decide();
					sched_yield();
				}
				for (n = 0; n < 2; n++) {
					struct iau2_desc e = ctl(n ? IAU2_OP_DRIVE_RETRY_ALL : IAU2_OP_DRIVE_DOWN, 0, 0, 0, 0);

					e.buf = MT_DRV;
					while (iau2_admit(&mt, 0, &e, out) == IAU2_A_AGAIN) {
						mt_decide();
						sched_yield();
					}
				}
				mt_cmds = 2;
				while (mt.drive[0].up == 0) {	/* until the submit half took the queue reset */
					iau2_requeue_poll(&mt);
					mt_decide();
					sched_yield();
				}
				__atomic_store_n(&mt_quiesce, 0, __ATOMIC_RELEASE);	/* the drive runs again; doorbells follow */
			}
			mt_decide();
			if (i % 4 == 3) {
				iau2_announce(&mt, 0);
				iau2_announce(&mt, 1);
			}
			if (i % 32 == 31) {
				iau2_set_fetched(&mt, 0, i / 2);
			}
		}
		CHECK(res == IAU2_A_ADMITTED);
		iau2_announce(&mt, 0);
		iau2_announce(&mt, 1);
		__atomic_store_n(&mt_submit_done, 1, __ATOMIC_RELEASE);
		while (!__atomic_load_n(&mt_stop, __ATOMIC_ACQUIRE)) {	/* retried commands still need deciding, announcing */
			mt_pass();
			sched_yield();
		}
		for (i = 0; i < 3; i++) {
			pthread_join(t[i], NULL);
		}
		n = 0;
		for (i = 0; i < MT_N; i++) {
			n += mt_got[i];
		}
		CHECK(mt_drive_bad == 0 && mt_drive_full == 0 && mt_cpl_bad == 0 && mt_read_bad == 0);
		CHECK(mt_recs == MT_N && n == MT_N && mt_busy_got == mt_busy && mt_busy > 0);
		CHECK(mt_errs > 0 && mt_aborts > 0 && mt_ans == mt_aborts && mt_aborted > 0);
		CHECK(mt_tos > 0 && mt_tos == mt.finish.timeouts && mt_withheld > 0 && mt.finish.late > 0);
		CHECK(mt_cmd_ans == 2 && mt_cmd_cdw0[1] >= mt_cmd_cdw0[0] && mt.drive[0].up == 1);
		printf("threads: ios=%u errors=%u timeouts=%u withheld=%u late=%u aborts=%u aborted=%u busy=%u parked=%u "
		       "resent=%u\n", MT_N, mt_errs, mt_tos, mt_withheld, mt.finish.late, mt_aborts, mt_aborted, mt_busy,
		       mt_cmd_cdw0[0], mt_cmd_cdw0[1]);
		CHECK(counts_ok(&mt) && iau2_core_in_use(&mt, 0) == 0 && mt.finish.dropped == 0 && mt.finish.quarantined == 0);
		iau2_fini(&mt);
	}

	/* (31) review fix: P = 32 under sustained load (the completion queue is never idle when polled): the CQ head is
	 * reported after P / 2 = 16 unreported completions, not only at 64 or when idle */
	{
		static struct spdk_nvme_cmd cmd[64];
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct iau2_rec out[2];
		struct iau2_desc d;
		uint32_t next = 0, rung = 0, worst = 0, unrep, k, j;
		uint8_t line[64];

		c = dcfg(64, 1, 0, 1, 1, 32);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		for (k = 0; k < 400; k++) {
			for (;;) {	/* intake fills the queue; the drive reads and completes all at once */
				d = dsc(IAU2_OP_READ, 0, 0, 1, (uint8_t)next);
				d.lba = next;
				d.cb_arg = next;
				if (iau2_admit(&a, 0, &d, out) != IAU2_A_ADMITTED) {
					break;
				}
				next++;
			}
			iau2_announce(&a, 0);
			n = drive_read(&a, 0, cmd);
			for (j = 0; j < n; j++) {
				done(&a, 0, &cmd[j], 0);
			}
			iau2_finish_poll(&a, 0, 0);	/* one line: 4 completions */
			iau2_line_ready(&a, 0, 0, line);
			unrep = a.finish.completed[0] - a.finish.cq_rung[0];
			if (iau2_cq_doorbell(&a, 0) >= 0) {
				worst = unrep > worst ? unrep : worst;
				rung++;
				iau2_cq_doorbell_done(&a, 0);
			}
		}
		CHECK(worst == 16 && rung > 50 && next > 50 * 16);
		iau2_fini(&a);
	}

	/* (32) spec 3e test 1: a slot two ticks old is parked with a TIMEOUT exception, one tick old is not */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[16];
		uint32_t s0, s1;

		c = dcfg(8, 1, 0, 1, 1, 8);
		c.tick_ns = 1000;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		CHECK(iau2_watchdog(&a, 500, 8) == 0);
		submit(&a, 0, 0, 1, 0, cmd);	/* stamp 0 */
		s0 = cmd[0].cid;
		CHECK(iau2_watchdog(&a, 1500, 8) == 0);
		submit(&a, 0, 0, 1, 1, cmd);	/* stamp 1 */
		s1 = cmd[0].cid;
		CHECK(iau2_watchdog(&a, 1999, 8) == 0);	/* tick 1: s0 one tick old */
		CHECK(iau2_watchdog(&a, 2000, 8) == 1);	/* tick 2: s0 two ticks old, s1 one */
		CHECK(a.sl[s0].in_use && a.sl[s0].ret.state == (IAU2_RS_POOL | IAU2_RS_PARKED | IAU2_RS_NOTICE | IAU2_RS_OUT));
		CHECK(!(a.sl[s1].ret.state & IAU2_RS_PARKED) && a.finish.timeouts == 1 && iau2_core_in_use(&a, 0) == 2);
		gn = 0;
		lines(&a, 2000);
		CHECK(gn == 1 && count(0xA000, IAU2_RF_VALID | IAU2_RF_EXC, IAU2_X_TIMEOUT) == 1 && gv[0].r.cb_idx == 0 &&
		      gv[0].r.status == 0 && gv[0].x.slot == s0 && gv[0].x.drive == 0);
		CHECK(iau2_watchdog(&a, 2500, 8) == 0);	/* parked: reported once */
		CHECK(iau2_watchdog(&a, 3000, 8) == 1 && (a.sl[s1].ret.state & IAU2_RS_PARKED));
		iau2_fini(&a);
	}

	/* (33) spec 3e test 2: GIVEUP of an error-parked slot frees it at once with the status it names; stale ones are
	 * ignored and counted */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		uint16_t err = st(SPDK_NVME_SC_DATA_TRANSFER_ERROR, 0);
		struct spdk_nvme_cmd cmd[16];

		c = dcfg(8, 2, 0, 1, 1, 8);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 1, 5, cmd);
		s = cmd[0].cid;
		done(&a, 0, &cmd[0], SPDK_NVME_SC_DATA_TRANSFER_ERROR);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 1 && gv[0].x.kind == IAU2_X_ERROR && gv[0].x.slot == s && a.sl[s].in_use);
		CHECK(csend(&a, 1, ctl(IAU2_OP_GIVEUP, s, 0, err, 0)) == IAU2_A_CONTROL);	/* another core's slot */
		CHECK(csend(&a, 0, ctl(IAU2_OP_GIVEUP, 99, 0, err, 0)) == IAU2_A_CONTROL);	/* beyond the slots */
		CHECK(a.submit.stale == 2);
		CHECK(csend(&a, 0, ctl(IAU2_OP_GIVEUP, s, 0, err, 0)) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 1 && count(0xA005, IAU2_RF_VALID, 0) == 1 && gv[0].r.cb_idx == 5 && gv[0].r.status == err &&
		      gv[0].r.cdw0 == 0);
		CHECK(!a.sl[s].in_use && iau2_core_in_use(&a, 0) == 0 && counts_ok(&a));
		CHECK(csend(&a, 0, ctl(IAU2_OP_GIVEUP, s, 0, err, 0)) == IAU2_A_CONTROL);	/* decided already */
		CHECK(csend(&a, 0, ctl(IAU2_OP_RETRY, s, 0, 0, 0)) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 0 && a.submit.stale == 4);
		submit(&a, 0, 0, 1, 6, cmd);	/* the slot is used again */
		CHECK(cmd[0].cid == s);
		iau2_fini(&a);
	}

	/* (34) spec 3e test 3: GIVEUP of a timed-out slot: the callback record at once, the slot quarantined until its late
	 * completion (or its drive's reset); a late completion before the decision is the final record, the decision frees */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		uint16_t ab = st(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0);
		struct spdk_nvme_cmd cmd[16], held[16];
		uint32_t t[3];

		c = dcfg(4, 1, 0, 1, 1, 8);
		c.tick_ns = 1000;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 3, 0, held);
		for (i = 0; i < 3; i++) {
			t[i] = held[i].cid;
		}
		CHECK(iau2_watchdog(&a, 2000, 4) == 2);	/* two exceptions fill the line: the sweep waits for it to go */
		gn = 0;
		lines(&a, 2000);
		CHECK(iau2_watchdog(&a, 2000, 4) == 1);
		pump(&a, 2000);
		CHECK(gn == 3 && count(0xA001, IAU2_RF_VALID | IAU2_RF_EXC, IAU2_X_TIMEOUT) == 1);
		/* GIVEUP: the record now; the slot stays out of the free list */
		CHECK(csend(&a, 0, ctl(IAU2_OP_GIVEUP, t[0], 0, ab, 0)) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 2000);
		CHECK(gn == 1 && count(0xA000, IAU2_RF_VALID, 0) == 1 && gv[0].r.status == ab);
		CHECK(a.sl[t[0]].in_use && a.sl[t[0]].ret.state == (IAU2_RS_POOL | IAU2_RS_CB) && a.finish.quarantined == 1);
		CHECK(iau2_slot_alloc(&a, 0) == 3 && iau2_slot_alloc(&a, 0) == IAU2_NONE);	/* only slot 3 is free */
		iau2_slot_free(&a, 3);
		/* its late completion frees it, no record */
		done(&a, 0, &held[0], 0);
		gn = 0;
		pump(&a, 2000);
		CHECK(gn == 0 && !a.sl[t[0]].in_use && a.finish.quarantined == 0 && a.finish.late == 1 && counts_ok(&a));
		/* a late completion before the decision: delivered at once; RETRY (or GIVEUP) then frees silently */
		done(&a, 0, &held[1], 0);
		gn = 0;
		pump(&a, 2000);
		CHECK(gn == 1 && count(0xA001, IAU2_RF_VALID, 0) == 1 && gv[0].r.cdw0 == 1 && gv[0].r.status == 0);
		CHECK(a.sl[t[1]].in_use && (a.sl[t[1]].ret.state & IAU2_RS_CB) && a.finish.late == 2);
		done(&a, 0, &held[1], 0);	/* a duplicate */
		CHECK(csend(&a, 0, ctl(IAU2_OP_RETRY, t[1], 0, 0, 0)) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 2000);
		CHECK(gn == 0 && !a.sl[t[1]].in_use && iau2_announce(&a, 0) == -1 && a.finish.dropped == 1);
		/* GIVEUP, then the drive goes down and is given up: freed silently, no ABORTED record */
		CHECK(csend(&a, 0, ctl(IAU2_OP_GIVEUP, t[2], 0, ab, 0)) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 2000);
		CHECK(gn == 1 && count(0xA002, IAU2_RF_VALID, 0) == 1 && a.finish.quarantined == 1);
		CHECK(csend(&a, 0, ctl(IAU2_OP_DRIVE_DOWN, 0, 0, 0, 0)) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 2000);
		CHECK(gn == 1 && answer(0, 0, 0) && a.sl[t[2]].in_use);	/* nothing parked: t[2] already called back */
		CHECK(csend(&a, 0, ctl(IAU2_OP_DRIVE_GIVEUP_ALL, 0, 0, 0, 0)) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 2000);
		CHECK(gn == 1 && answer(0, 0, 0) && !a.sl[t[2]].in_use && a.finish.quarantined == 0);
		CHECK(counts_ok(&a) && iau2_core_in_use(&a, 0) == 0 && a.drive[0].up == 1);
		submit(&a, 0, 0, 1, 9, cmd);	/* up again, fresh queues */
		done(&a, 0, &cmd[0], 0);
		gn = 0;
		pump(&a, 2000);
		CHECK(gn == 1 && count(0xA009, IAU2_RF_VALID, 0) == 1 && iau2_core_in_use(&a, 0) == 0);
		iau2_fini(&a);
	}

	/* (35) spec 3e test 4: RETRY re-appends an error-parked slot and the drive reads the same command; a timed-out one
	 * stays at the drive with its timer restarted; RETRY without queue room is busy, naming the slot */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[16], first, more[8];
		struct iau2_rec out[2];
		struct iau2_desc d;
		struct iau2_exc x;

		c = dcfg(8, 1, 0, 1, 1, 4);	/* 4 positions: 3 queued */
		c.tick_ns = 1000;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 1, 7, cmd);
		first = cmd[0];
		s = first.cid;
		done(&a, 0, &first, SPDK_NVME_SC_DATA_TRANSFER_ERROR);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 1 && gv[0].x.kind == IAU2_X_ERROR);
		CHECK(csend(&a, 0, ctl(IAU2_OP_RETRY, s, 0, 0, 0)) == IAU2_A_CONTROL);
		CHECK(iau2_announce(&a, 0) == 2 && drive_read(&a, 0, cmd) == 1 && memcmp(&cmd[0], &first, sizeof(first)) == 0);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 0 && !(a.sl[s].ret.state & (IAU2_RS_PARKED | IAU2_RS_NOTICE)));
		done(&a, 0, &cmd[0], 0);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 1 && count(0xA007, IAU2_RF_VALID, 0) == 1 && gv[0].r.cdw0 == 7 && !a.sl[s].in_use);
		/* timed out: not sent again, the timer restarts at the RETRY */
		submit(&a, 0, 0, 1, 8, cmd);
		s = cmd[0].cid;
		CHECK(iau2_watchdog(&a, 2000, 8) == 1);
		pump(&a, 2000);
		CHECK(csend(&a, 0, ctl(IAU2_OP_RETRY, s, 0, 0, 0)) == IAU2_A_CONTROL && iau2_announce(&a, 0) == -1);
		gn = 0;
		pump(&a, 2000);
		CHECK(gn == 0 && a.sl[s].ret.state == (IAU2_RS_POOL | 2));	/* stamp 2, not parked */
		CHECK(iau2_watchdog(&a, 3999, 8) == 0 && iau2_watchdog(&a, 4000, 8) == 1);
		pump(&a, 4000);
		CHECK(csend(&a, 0, ctl(IAU2_OP_RETRY, s, 0, 0, 0)) == IAU2_A_CONTROL);
		pump(&a, 4000);
		done(&a, 0, &cmd[0], 0);	/* the drive answers at last: the normal record */
		gn = 0;
		pump(&a, 4000);
		CHECK(gn == 1 && count(0xA008, IAU2_RF_VALID, 0) == 1 && !a.sl[s].in_use);
		/* no room: one error-parked slot, three others queued */
		submit(&a, 0, 0, 1, 9, cmd);
		s = cmd[0].cid;
		done(&a, 0, &cmd[0], SPDK_NVME_SC_DATA_TRANSFER_ERROR);
		pump(&a, 4000);
		submit(&a, 0, 0, 3, 10, more);
		d = ctl(IAU2_OP_RETRY, s, 0, 0, 0);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BUSY);
		memcpy(&x, &out[1], sizeof(x));
		CHECK(out[0].flags == (IAU2_RF_VALID | IAU2_RF_EXC) && x.kind == IAU2_X_BUSY && x.slot == s);
		done(&a, 0, &more[0], 0);
		pump(&a, 4000);
		CHECK(csend(&a, 0, d) == IAU2_A_CONTROL && iau2_announce(&a, 0) >= 0 && drive_read(&a, 0, cmd) == 1 &&
		      cmd[0].cid == s);
		iau2_fini(&a);
	}

	/* (36) spec 3e test 5: ABORT cancels the core's unannounced IOs with that argument at once (the drive never sees
	 * them) and answers with cdw0 bit 0 = 0; an announced IO runs on (bit 0 = 1) and reports its real outcome */
	{
		static const struct { uint8_t core; uint64_t arg; } io[5] = {
			{ 0, 0x77 }, { 0, 0x55 }, { 0, 0x55 }, { 1, 0x55 }, { 0, 0x66 },
		};
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 2 };
		uint16_t ab = st(SPDK_NVME_SC_ABORTED_BY_REQUEST, 1);
		struct spdk_nvme_cmd cmd[16], held[16];
		struct iau2_rec out[2];
		struct iau2_desc d;
		uint32_t slot[5], hq[8], nh = 0;

		c = dcfg(16, 2, 0, 1, 2, 8);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		for (i = 0; i < 5; i++) {
			d = dsc(IAU2_OP_READ, 0, 0, 1, (uint8_t)i);
			d.lba = i;
			d.cb_arg = io[i].arg;
			CHECK(iau2_admit(&a, io[i].core, &d, out) == IAU2_A_ADMITTED);
			slot[i] = i;
			if (i == 0) {	/* only the first is announced and read */
				iau2_announce(&a, 0);
				CHECK(drive_read(&a, 0, held) == 1);
				hq[nh++] = 0;
			}
		}
		CHECK(csend(&a, 0, ctl(IAU2_OP_ABORT, 0, 0, 0, 0x55)) == IAU2_A_CONTROL);
		CHECK(a.submit.appended[0] + a.submit.appended[1] == 3);	/* two left the order lists */
		for (i = 0; i < 2; i++) {
			iau2_announce(&a, i);
			n = drive_read(&a, i, cmd);
			while (n-- > 0) {
				hq[nh] = i;
				held[nh++] = cmd[n];
			}
		}
		CHECK(nh == 3);
		for (i = 0; i < nh; i++) {
			CHECK(held[i].cdw10 == 0 || held[i].cdw10 == 3 || held[i].cdw10 == 4);	/* never IO 1 or 2 */
		}
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 3 && count(0x55, IAU2_RF_VALID | IAU2_RF_EXC, IAU2_X_ABORTED) == 2 && answer(2, 0, 0));
		CHECK(gv[0].r.status == ab && gv[0].core == 0 && (gv[0].x.slot == slot[1] || gv[0].x.slot == slot[2]));
		CHECK(!a.sl[slot[1]].in_use && !a.sl[slot[2]].in_use && a.sl[slot[3]].in_use && iau2_core_in_use(&a, 0) == 2);
		/* the announced IO: left alone */
		CHECK(csend(&a, 0, ctl(IAU2_OP_ABORT, 0, 0, 0, 0x77)) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 1 && answer(0, 1, 0));
		for (i = 0; i < nh; i++) {
			drive_cpl(&a, hq[i], held[i].cid, held[i].cdw10, 0);
		}
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 3 && count(0x77, IAU2_RF_VALID, 0) == 1 && count(0x55, IAU2_RF_VALID, 0) == 1);
		CHECK(count(0x66, IAU2_RF_VALID, 0) == 1 && counts_ok(&a) && iau2_core_in_use(&a, 0) == 0);
		iau2_fini(&a);
	}

	/* (37) spec 3e test 6: DRIVE_DOWN then DRIVE_RETRY_ALL, and DRIVE_DOWN then DRIVE_GIVEUP_ALL, over 1,000 slots */
	for (i = 0; i < 2; i++) {
		static struct spdk_nvme_cmd cmd[1024], got[1024];
		static uint8_t fin[1000];
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 2 };
		struct iau2_rec out[2];
		struct iau2_desc d;
		uint32_t k, j, n0, nc = 0, aborted = 0;

		c = dcfg(1100, 2, 0, 1, 2, IAU2_QUEUE_POSITIONS);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		memset(fin, 0, sizeof(fin));
		for (k = 0; k < 1000; k++) {
			d = dsc(IAU2_OP_READ, 0, 0, 1, (uint8_t)k);
			d.lba = k;
			d.cb_arg = k;
			CHECK(iau2_admit(&a, k % 2, &d, out) == IAU2_A_ADMITTED);
		}
		iau2_announce(&a, 0);
		iau2_announce(&a, 1);
		n0 = drive_read(&a, 0, cmd);	/* queue 0's commands first, then queue 1's */
		nc = n0 + drive_read(&a, 1, cmd + n0);
		CHECK(nc == 1000 && n0 == 500);
		for (k = 0; k < 80; k++) {	/* 50 succeed, 30 fail */
			drive_cpl(&a, k >= n0, cmd[k].cid, cmd[k].cdw10, k < 50 ? 0 : SPDK_NVME_SC_DATA_TRANSFER_ERROR);
		}
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 80 && a.finish.dropped == 0);
		CHECK(csend(&a, 0, ctl(IAU2_OP_DRIVE_DOWN, 0, 0, 0, 0)) == IAU2_A_CONTROL);
		d = dsc(IAU2_OP_READ, 0, 0, 1, 1);
		CHECK(iau2_admit(&a, 1, &d, out) == IAU2_A_BUSY && rejected(out, &d, IAU2_X_BUSY,
		      st(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0)));
		d = ctl(IAU2_OP_RETRY, cmd[60].cid, 0, 0, 0);	/* an error-parked slot: busy while the drive is down */
		CHECK(iau2_admit(&a, a.sl[cmd[60].cid].ret.core, &d, out) == IAU2_A_BUSY);
		CHECK(iau2_announce(&a, 0) == -1);
		gn = 0;
		pump(&a, 0);	/* the walk, 64 slots per call */
		CHECK(gn == 1 && answer(0, 920, 0) && gv[0].core == 0);
		for (k = 80; k < 90; k++) {	/* the drive still completes a few before its reset: dropped */
			drive_cpl(&a, k >= n0, cmd[k].cid, cmd[k].cdw10, 0);
		}
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 0 && a.finish.dropped == 10);
		/* the drive is reset (its commands are gone), then all again or all given up, from the other core; a give-up
		 * ends each IO with the descriptor's status (Task 12c: the host passes native SPDK's, Aborted - By Request) */
		d = ctl(i == 0 ? IAU2_OP_DRIVE_RETRY_ALL : IAU2_OP_DRIVE_GIVEUP_ALL, 0, 0,
			i == 0 ? 0 : st(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0), 0);
		CHECK(iau2_admit(&a, 1, &d, out) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == (i == 0 ? 1 : 951) && answer(gn - 1, 950, 0) && gv[gn - 1].core == 1 && a.drive[0].up == 1);
		for (k = 0; k < gn; k++) {
			if (gv[k].r.cb_arg < 1000 && gv[k].x.kind == IAU2_X_ABORTED) {
				CHECK(gv[k].r.status == st(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0));
				fin[gv[k].r.cb_arg]++;
				aborted++;
			}
		}
		if (i == 0) {	/* the 920 parked and the 30 error-parked go to the drive again, once each */
			iau2_announce(&a, 0);
			iau2_announce(&a, 1);
			n0 = drive_read(&a, 0, got);
			nc = n0 + drive_read(&a, 1, got + n0);
			CHECK(nc == 950);
			for (k = 0; k < nc; k++) {
				drive_cpl(&a, k >= n0, got[k].cid, got[k].cdw10, 0);
			}
		}
		gn = 0;
		pump(&a, 0);
		CHECK(aborted == (i == 0 ? 0 : 950) && gn == (i == 0 ? 950 : 0));
		for (k = 0; k < gn; k++) {
			CHECK(gv[k].r.flags == IAU2_RF_VALID && gv[k].r.cb_arg < 1000);
			fin[gv[k].r.cb_arg < 1000 ? gv[k].r.cb_arg : 0]++;
		}
		for (k = 0; k < 50; k++) {
			fin[cmd[k].cdw10]++;	/* the first 50 had their records before the reset */
		}
		for (k = 50; k < 80; k++) {	/* the 30 notices: held until the core's decisions, which only free */
			CHECK(a.sl[cmd[k].cid].in_use &&
			      csend(&a, a.sl[cmd[k].cid].ret.core, ctl(IAU2_OP_GIVEUP, cmd[k].cid, 0, 0, 0)) == IAU2_A_CONTROL);
		}
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 0 && a.submit.stale == 0);
		for (k = 0, j = 0; k < 1000; k++) {
			j += fin[k] == 1;
		}
		CHECK(j == 1000 && counts_ok(&a) && iau2_core_in_use(&a, 0) == 0 && iau2_core_in_use(&a, 1) == 0);
		d = dsc(IAU2_OP_READ, 0, 0, 1, 1);
		CHECK(iau2_admit(&a, 1, &d, out) == IAU2_A_ADMITTED);	/* up again */
		iau2_fini(&a);
	}

	/* (38) spec 3e test 7: DETACH makes the core's slots orphans that free silently; the core registers again */
	for (g_r = 0; g_r < 2; g_r++) {	/* 2 roles, then 3 (Task 14d step 2) */
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd r[32], p[32], z[32], u[32], cmd[32];	/* drive_read fills up to 2 P */
		struct iau2_rec out[2];
		struct iau2_desc d;
		uint8_t line[64];

		c = dcfg(16, 2, 0, 1, 1, 16);
		c.tick_ns = 1000;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 1, 0, 1, 0, r);	/* R, tick 0 */
		CHECK(iau2_watchdog(&a, 1000, 16) == 0);
		submit(&a, 1, 0, 2, 1, p);	/* P and Q, tick 1 */
		submit(&a, 0, 0, 1, 3, z);	/* Z on core 0 */
		done(&a, 0, &p[1], SPDK_NVME_SC_DATA_TRANSFER_ERROR);	/* Q fails */
		CHECK(iau2_watchdog(&a, 2000, 16) == 1);	/* R times out */
		d = dsc(IAU2_OP_READ, 0, 0, 1, 4);	/* U: not announced */
		d.cb_arg = 0xA004;
		CHECK(iau2_admit(&a, 1, &d, out) == IAU2_A_ADMITTED);
		gn = 0;
		pump(&a, 2000);
		CHECK(gn == 2 && a.stage[1].idx > 0);	/* core 1 had its two exceptions */
		CHECK(csend(&a, 1, ctl(IAU2_OP_DETACH, 0, 0, 0, 0)) == IAU2_A_CONTROL);
		/* 3 roles: the finisher alone does not finish it, the writer resets the core at the mark first */
		CHECK(!g_r || (iau2_control_poll(&a, 2000, 64) >= 0 && iau2_control_poll(&a, 2000, 64) >= 0 &&
			       a.finish.ctl_taken + 1 == a.submit.ctl_pushed && a.finish.detached[1] && a.stage[1].idx > 0));
		gn = 0;
		pump(&a, 2000);
		CHECK(gn == 0 && !a.sl[p[1].cid].in_use && a.finish.quarantined == 3 && iau2_core_in_use(&a, 1) == 3);
		CHECK(a.stage[1].idx == 0 && !a.finish.detached[1] && a.stage[1].n == 0);
		done(&a, 0, &z[0], 0);
		gn = 0;
		pump(&a, 2000);
		CHECK(gn == 1 && count(0xA003, IAU2_RF_VALID, 0) == 1 && gv[0].core == 0);
		CHECK(iau2_watchdog(&a, 3000, 16) == 0);	/* P is two ticks old, an orphan: not reported */
		iau2_announce(&a, 0);
		CHECK(drive_read(&a, 0, u) == 1 && u[0].cdw10 == 0x1004);
		done(&a, 0, &u[0], 0);
		done(&a, 0, &r[0], 0);
		done(&a, 0, &p[0], SPDK_NVME_SC_DATA_TRANSFER_ERROR);
		gn = 0;
		pump(&a, 3000);
		CHECK(gn == 0 && iau2_core_in_use(&a, 1) == 0 && a.finish.quarantined == 0 && counts_ok(&a));
		/* core 1 again: its first record in ring line 0, first lap */
		submit(&a, 1, 0, 1, 5, cmd);
		done(&a, 0, &cmd[0], 0);
		CHECK(iau2_finish_poll(&a, 0, 3000) == 1 && iau2_line_ready(&a, 1, 3000, line) == 0);
		CHECK(rec_ok(line, 0, 5, IAU2_RF_VALID));
		iau2_fini(&a);
	}
	g_r = 0;

	for (g_r = 0; g_r < 2; g_r++) {	/* 2 roles, then 3 (S, F and R interleaved at random) */
		rt_run(0);
		rt_run(1);
	}
	g_r = 0;

	/* (40) the control path is not starved by a finisher that fills every line (its record reserves room in the next) */
	{
		static struct spdk_nvme_cmd cmd[2 * IAU2_QUEUE_POSITIONS];
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		uint32_t io, k, sent = 0, at = 0, e;
		uint8_t line[64];
		struct iau2_rec r;

		c = dcfg(1024, 1, 0, 1, 1, IAU2_QUEUE_POSITIONS);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 1, 200, cmd);	/* IO 200 fails: a notice, then GIVEUP under load */
		e = cmd[0].cid;
		done(&a, 0, &cmd[0], SPDK_NVME_SC_DATA_TRANSFER_ERROR);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 1 && gv[0].x.kind == IAU2_X_ERROR);
		submit(&a, 0, 0, 8, 0, cmd);	/* a backlog of 8 completions */
		for (k = 0; k < 8; k++) {
			done(&a, 0, &cmd[k], 0);
		}
		CHECK(csend(&a, 0, ctl(IAU2_OP_GIVEUP, e, 0, 0x000E, 0)) == IAU2_A_CONTROL);
		for (io = 8; io < 108 && !at; io += 4) {	/* each pass: 4 more completions, the line full before control */
			submit(&a, 0, 0, 4, io, cmd);
			for (k = 0; k < 4; k++) {
				done(&a, 0, &cmd[k], 0);
			}
			iau2_finish_poll(&a, 0, 0);
			if (iau2_cq_doorbell(&a, 0) >= 0) {
				iau2_cq_doorbell_done(&a, 0);
			}
			iau2_control_poll(&a, 0, 64);
			CHECK(iau2_line_ready(&a, 0, 0, line) >= 0);
			sent++;
			for (k = 0; k < 4; k++) {
				r = pos(line, k);
				at = r.cb_arg == 0xA000 + 200 && r.status == 0x000E ? sent : at;
			}
		}
		CHECK(at > 0 && at <= 2 && !a.sl[e].in_use);
		iau2_fini(&a);
	}

	/* (41) a re-append still waiting for room when its drive goes down again and is given up: the slot is freed and
	 * taken by an IO on another drive, the stale re-append is dropped (never a second copy of that IO) */
	{
		struct iau2_drive_cfg d0 = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct iau2_drive_cfg d1 = { .nsid = 2, .block_size = 512, .max_blocks = 8, .queues = 2 };
		struct spdk_nvme_cmd cmd[16];
		struct iau2_rec out[2];
		struct iau2_desc d;
		uint32_t k;

		c = dcfg(16, 1, 0, 2, 2, 4);	/* drive 0: queue 0 (3 queued at most); drive 1: queues 2 and 3 */
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &d0) == 0 && iau2_drive_attach(&a, 1, &d1) == 0);
		submit(&a, 0, 0, 3, 0, cmd);
		for (k = 0; k < 3; k++) {
			done(&a, 0, &cmd[k], SPDK_NVME_SC_DATA_TRANSFER_ERROR);
		}
		pump(&a, 0);	/* three error-parked */
		submit(&a, 0, 0, 3, 3, cmd);	/* three more fill the queue: six in use on drive 0 */
		CHECK(csend(&a, 0, ctl(IAU2_OP_DRIVE_DOWN, 0, 0, 0, 0)) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 0);
		CHECK(answer(0, 3, 0));
		CHECK(csend(&a, 0, ctl(IAU2_OP_DRIVE_RETRY_ALL, 0, 0, 0, 0)) == IAU2_A_CONTROL);
		while (iau2_control_poll(&a, 0, 64)) {
		}
		CHECK(iau2_requeue_poll(&a) == 4 && a.submit.appended[0] == 3);	/* the reset, 3 re-appends; the 4th waits */
		CHECK(csend(&a, 0, ctl(IAU2_OP_DRIVE_DOWN, 0, 0, 0, 0)) == IAU2_A_CONTROL);
		while (iau2_control_poll(&a, 0, 64)) {
		}
		CHECK(csend(&a, 0, ctl(IAU2_OP_DRIVE_GIVEUP_ALL, 0, 0, 0, 0)) == IAU2_A_CONTROL);
		gn = 0;
		do {	/* the completion half alone, no requeue */
			while (iau2_control_poll(&a, 0, 64)) {
			}
		} while (lines(&a, 0));
		CHECK(answer(gn - 1, 6, 0) && count(0xA003, IAU2_RF_VALID | IAU2_RF_EXC, IAU2_X_ABORTED) == 1);
		CHECK(iau2_core_in_use(&a, 0) == 3);	/* the three notices are held until the core's decisions */
		for (k = 0; k < 3; k++) {
			CHECK(csend(&a, 0, ctl(IAU2_OP_GIVEUP, k, 0, 0, 0)) == IAU2_A_CONTROL);
		}
		while (iau2_control_poll(&a, 0, 64)) {
		}
		CHECK(iau2_core_in_use(&a, 0) == 0 && a.submit.stale == 0);
		for (k = 0; k < 5; k++) {	/* five freed slots, slot 3 first, go to IOs on drive 1 */
			d = dsc(IAU2_OP_READ, 0, 1, 1, (uint8_t)(20 + k));
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		}
		iau2_requeue_poll(&a);
		CHECK(a.drive[0].up == 1 && a.submit.appended[0] == 0 && a.submit.appended[2] + a.submit.appended[3] == 5);
		iau2_announce(&a, 2);
		iau2_announce(&a, 3);
		CHECK(drive_read(&a, 2, cmd) + drive_read(&a, 3, cmd + 8) == 5);
		iau2_fini(&a);
	}

	/* (42) review fix (D-038 correction): a slot whose notice reached the core stays in use until the core's decision
	 * on every path, so a decision never reaches a reused slot (the probe: DRIVE_GIVEUP_ALL freed IO A's slot, IO B took
	 * it, and the GIVEUP meant for A ended B with A's status). One slot: B is busy while A's decision is pending. Case 0
	 * an ERROR notice, then drive down and give all up; 1 a TIMEOUT notice and the late completion, then drive down and
	 * try all again; 2 an ERROR notice, then drive down and try all again (resent, answered); 3 a TIMEOUT notice of an
	 * unannounced IO, then ABORT */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct iau2_desc d, b = dsc(IAU2_OP_READ, 0, 0, 1, 9);
		struct spdk_nvme_cmd cmd[16];
		struct iau2_rec out[2];
		uint64_t now = 0;

		c = dcfg(1, 1, 0, 1, 1, 8);
		c.tick_ns = 1000;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		b.cb_arg = 0xA009;
		for (i = 0; i < 4; i++) {
			now += 10000;
			iau2_watchdog(&a, now, 1);	/* A is stamped with this tick */
			if (i < 3) {
				submit(&a, 0, 0, 1, 1 + i, cmd);	/* A = 0xA001 + i on slot 0, read by the drive */
			} else {
				d = dsc(IAU2_OP_READ, 0, 0, 1, 4);
				d.cb_arg = 0xA004;
				CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
			}
			if (i % 2 == 0) {
				done(&a, 0, &cmd[0], SPDK_NVME_SC_DATA_TRANSFER_ERROR);
			} else {
				CHECK(iau2_watchdog(&a, now + 2000, 1) == 1);
			}
			gn = 0;
			pump(&a, now + 2000);
			CHECK(gn == 1 && gv[0].r.cb_arg == 0xA001 + i && gv[0].x.slot == 0 &&
			      gv[0].x.kind == (i % 2 ? IAU2_X_TIMEOUT : IAU2_X_ERROR));
			if (i == 1) {
				done(&a, 0, &cmd[0], 0);	/* the late completion: A's final record */
			}
			if (i < 3) {
				CHECK(csend(&a, 0, ctl(IAU2_OP_DRIVE_DOWN, 0, 0, 0, 0)) == IAU2_A_CONTROL);
				CHECK(csend(&a, 0, ctl(i ? IAU2_OP_DRIVE_RETRY_ALL : IAU2_OP_DRIVE_GIVEUP_ALL, 0, 0, 0, 0)) ==
				      IAU2_A_CONTROL);
			} else {
				CHECK(csend(&a, 0, ctl(IAU2_OP_ABORT, 0, 0, 0, 0xA004)) == IAU2_A_CONTROL);
			}
			gn = 0;
			pump(&a, now + 2000);
			switch (i) {
			case 0:
				CHECK(gn == 3 && count(0xA001, IAU2_RF_VALID | IAU2_RF_EXC, IAU2_X_ABORTED) == 1 && answer(2, 1, 0));
				break;
			case 1:
				CHECK(gn == 3 && count(0xA002, IAU2_RF_VALID, 0) == 1 && answer(2, 0, 0));
				break;
			case 2:	/* resent at once: the drive answers, A's final record */
				CHECK(gn == 2 && answer(1, 1, 0) && iau2_announce(&a, 0) >= 0 && drive_read(&a, 0, cmd) == 1 &&
				      cmd[0].cid == 0);
				done(&a, 0, &cmd[0], 0);
				gn = 0;
				pump(&a, now + 2000);
				CHECK(gn == 1 && count(0xA003, IAU2_RF_VALID, 0) == 1);
				break;
			default:	/* the drive never sees it */
				CHECK(gn == 2 && count(0xA004, IAU2_RF_VALID | IAU2_RF_EXC, IAU2_X_ABORTED) == 1 && answer(1, 0, 0) &&
				      iau2_announce(&a, 0) == -1);
			}
			/* A's slot is held: B is busy; A's decision is taken and only frees (no second record) */
			CHECK(a.sl[0].in_use && iau2_admit(&a, 0, &b, out) == IAU2_A_BUSY);
			CHECK(csend(&a, 0, ctl(i % 2 ? IAU2_OP_RETRY : IAU2_OP_GIVEUP, 0, 0, 0x7777, 0)) == IAU2_A_CONTROL &&
			      a.submit.stale == 0);
			gn = 0;
			pump(&a, now + 2000);
			CHECK(gn == 0 && !a.sl[0].in_use && counts_ok(&a));
		}
		/* B on the reused slot: no decision for A is left to reach it; its own ends it with its status */
		submit(&a, 0, 0, 1, 9, cmd);
		done(&a, 0, &cmd[0], SPDK_NVME_SC_DATA_TRANSFER_ERROR);
		gn = 0;
		pump(&a, now + 2000);
		CHECK(gn == 1 && gv[0].r.cb_arg == 0xA009 && gv[0].x.kind == IAU2_X_ERROR && gv[0].x.slot == 0);
		CHECK(csend(&a, 0, ctl(IAU2_OP_GIVEUP, 0, 0, 0x1234, 0)) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, now + 2000);
		CHECK(gn == 1 && count(0xA009, IAU2_RF_VALID, 0) == 1 && gv[0].r.status == 0x1234 && !a.sl[0].in_use);
		iau2_fini(&a);
	}

	/* (43) review fix (D-038 correction): a staging reservation lasts one line. T's TIMEOUT does not fit a full line and
	 * reserves 2 positions, then T completes before the next sweep (the exception is no longer needed): later lines
	 * are not shrunk, four completions fill one line and go at once despite the 128 ns hold */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		static struct spdk_nvme_cmd cmd[128];	/* drive_read fills up to 2 P */
		uint8_t line[64];
		uint32_t k;

		c = dcfg(64, 1, 0, 1, 1, 64);
		c.tick_ns = 1000;
		c.hold_ns = 128;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 5, 0, cmd);	/* T = IO 0, then IOs 1 .. 4, stamp 0 */
		for (k = 1; k < 5; k++) {
			done(&a, 0, &cmd[k], 0);
		}
		CHECK(iau2_finish_poll(&a, 0, 0) == 4);	/* the line is full, not yet sent */
		CHECK(iau2_watchdog(&a, 2500, 64) == 0);	/* T's TIMEOUT does not fit: it reserves room in the next line */
		done(&a, 0, &cmd[0], 0);
		CHECK(iau2_line_ready(&a, 0, 2500, line) == 0 && iau2_finish_poll(&a, 0, 2500) == 1);
		CHECK(iau2_line_ready(&a, 0, 5000, line) == 1 && rec_ok(line, 0, 0, IAU2_RF_VALID) && padded(line, 1));
		CHECK(iau2_watchdog(&a, 5000, 64) == 0 && iau2_core_in_use(&a, 0) == 0);
		submit(&a, 0, 0, 8, 10, cmd);
		for (k = 0; k < 8; k++) {
			done(&a, 0, &cmd[k], 0);
		}
		for (i = 0; i < 2; i++) {
			CHECK(iau2_finish_poll(&a, 0, 10000) == 4 && iau2_line_ready(&a, 0, 10000, line) == (int)(2 + i));
			for (k = 0; k < 4; k++) {
				CHECK(rec_ok(line, k, 10 + 4 * i + k, IAU2_RF_VALID));
			}
		}
		iau2_fini(&a);
	}

	/* (44) Task 12b: a notice carries the IO's notice count since admission; GIVEUP's final record carries buf's low
	 * 32 bits as cdw0; a new IO on the same slot counts from 1 again */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[16];
		struct iau2_desc g;
		uint32_t k;

		c = dcfg(1, 1, 0, 1, 1, 8);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 1, 1, cmd);
		for (k = 1; k <= 3; k++) {
			done(&a, 0, &cmd[0], SPDK_NVME_SC_NAMESPACE_NOT_READY);
			gn = 0;
			pump(&a, 0);
			CHECK(gn == 1 && gv[0].x.kind == IAU2_X_ERROR && gv[0].x.slot == 0 && gv[0].x.notices == k);
			if (k < 3) {	/* resent: the drive reads the same command again */
				CHECK(csend(&a, 0, ctl(IAU2_OP_RETRY, 0, 0, 0, 0)) == IAU2_A_CONTROL);
				pump(&a, 0);
				CHECK(iau2_announce(&a, 0) >= 0 && drive_read(&a, 0, cmd) == 1 && cmd[0].cid == 0);
			}
		}
		g = ctl(IAU2_OP_GIVEUP, 0, 0, st(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0), 0);
		g.buf = 0xFFFFFFFF0000BEEFull;
		CHECK(csend(&a, 0, g) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 1 && gv[0].r.cb_arg == 0xA001 && gv[0].r.cdw0 == 0xBEEF &&
		      gv[0].r.status == st(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0) && !a.sl[0].in_use);
		submit(&a, 0, 0, 1, 2, cmd);	/* the next IO on slot 0 */
		done(&a, 0, &cmd[0], SPDK_NVME_SC_DATA_TRANSFER_ERROR);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 1 && gv[0].r.cb_arg == 0xA002 && gv[0].x.notices == 1);
		iau2_fini(&a);
	}

	/* (45) Task 12b ordering rule: a BUSY names its descriptor's line; no FETCHED count covering that line goes out ahead
	 * of the BUSY record (here the rejection does not fit the finisher's line, and the count moved past its line) */
	for (g_r = 0; g_r < R_MODES; g_r++) {	/* 2 roles, then 3 (Task 14d step 2) */
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[16];
		struct iau2_rec out[2], r;
		struct iau2_desc d = dsc(IAU2_OP_READ, 0, 0, 1, 7);
		struct iau2_exc x;
		uint32_t seen = 0, k, busy_seen = 0;
		uint8_t line[64];
		int li, n;

		c = dcfg(3, 1, 0, 1, 1, 8);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 3, 0, cmd);	/* every slot taken */
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BUSY);
		memcpy(&x, &out[1], sizeof(x));
		x.line = 2;	/* as the glue stamps it: line 2, second half */
		x.half = 1;
		memcpy(&out[1], &x, sizeof(x));
		CHECK(iau2_reject_push(&a, 0, out) == 0);
		iau2_set_fetched(&a, 0, 5);
		for (k = 0; k < 3; k++) {
			done(&a, 0, &cmd[k], 0);
		}
		CHECK(iau2_finish_poll(&a, 0, 0) == 3);	/* three records: the line has room for the count, not the BUSY */
		CHECK(!g_r || (a.stage[0].n == 0 && a.fq_pushed[0] == 3));	/* 3 roles: in the queue, the line untouched */
		for (n = 0; n < 8 && (li = iau2_line_ready(&a, 0, 0, line)) >= 0; n++) {
			for (k = 0; k < 4 && ((r = pos(line, k)).flags & IAU2_RF_VALID); k++) {
				if (r.flags & IAU2_RF_FETCHED) {
					CHECK((int32_t)(r.cdw0 - seen) > 0 && (busy_seen || r.cdw0 <= 2));
					seen = r.cdw0;
				} else if (r.flags & IAU2_RF_EXC) {
					memcpy(&x, line + 16 * ++k, sizeof(x));
					CHECK(x.kind == IAU2_X_BUSY && x.line == 2 && x.half == 1 && (int32_t)(x.line - seen) >= 0);
					busy_seen = 1;
				}
			}
		}
		CHECK(busy_seen && seen == 5);
		iau2_fini(&a);
	}
	g_r = 0;

	/* (46) Task 12b F9: an ERROR-noticed slot resent by DRIVE_RETRY_ALL is still at the drive when the core's RETRY
	 * comes: no second copy on the queue (one command id once), one final record when the drive answers */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[16];

		c = dcfg(2, 1, 0, 1, 1, 8);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 1, 1, cmd);
		done(&a, 0, &cmd[0], SPDK_NVME_SC_DATA_TRANSFER_ERROR);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 1 && gv[0].x.kind == IAU2_X_ERROR);
		CHECK(csend(&a, 0, ctl(IAU2_OP_DRIVE_DOWN, 0, 0, 0, 0)) == IAU2_A_CONTROL);
		CHECK(csend(&a, 0, ctl(IAU2_OP_DRIVE_RETRY_ALL, 0, 0, 0, 0)) == IAU2_A_CONTROL);
		pump(&a, 0);
		CHECK(iau2_announce(&a, 0) >= 0 && drive_read(&a, 0, cmd) == 1 && cmd[0].cid == 0);	/* resent, at the drive */
		CHECK(csend(&a, 0, ctl(IAU2_OP_RETRY, 0, 0, 0, 0)) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 0);
		CHECK(a.submit.appended[0] == a.submit.announced[0] && iau2_announce(&a, 0) == -1 && drive_read(&a, 0, cmd) == 0);
		done(&a, 0, &cmd[0], 0);
		pump(&a, 0);
		CHECK(gn == 1 && count(0xA001, IAU2_RF_VALID, 0) == 1 && !a.sl[0].in_use && a.finish.dropped == 0);
		iau2_fini(&a);
	}

	/* (47) review fix (Task 12b): a BAD rejection ahead of a BUSY in the mailbox does not hide it from the fetched
	 * count's cap (BAD at line 1, BUSY at line 2, the count moved to 5) */
	for (g_r = 0; g_r < R_MODES; g_r++) {	/* 2 roles, then 3 (Task 14d step 2) */
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[16];
		struct iau2_rec out[2], r;
		struct iau2_desc d = dsc(IAU2_OP_READ, 0, 0, 1, 7), bad = dsc(IAU2_OP_READ, 0, 0, 9, 7);
		struct iau2_exc x;
		uint32_t seen = 0, k, busy_seen = 0;
		uint8_t line[64];
		int li, n;

		c = dcfg(3, 1, 0, 1, 1, 8);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 3, 0, cmd);
		CHECK(iau2_admit(&a, 0, &bad, out) == IAU2_A_BAD && iau2_reject_push(&a, 0, out) == 0);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BUSY);
		memcpy(&x, &out[1], sizeof(x));
		x.line = 2;
		x.half = 1;
		memcpy(&out[1], &x, sizeof(x));
		CHECK(iau2_reject_push(&a, 0, out) == 0);
		iau2_set_fetched(&a, 0, 5);
		for (k = 0; k < 3; k++) {
			done(&a, 0, &cmd[k], 0);
		}
		CHECK(iau2_finish_poll(&a, 0, 0) == 3);
		for (n = 0; n < 8 && (li = iau2_line_ready(&a, 0, 0, line)) >= 0; n++) {
			for (k = 0; k < 4 && ((r = pos(line, k)).flags & IAU2_RF_VALID); k++) {
				if (r.flags & IAU2_RF_FETCHED) {
					CHECK((int32_t)(r.cdw0 - seen) > 0 && (busy_seen || r.cdw0 <= 2));
					seen = r.cdw0;
				} else if (r.flags & IAU2_RF_EXC) {
					memcpy(&x, line + 16 * ++k, sizeof(x));
					busy_seen |= x.kind == IAU2_X_BUSY;
				}
			}
		}
		CHECK(busy_seen && seen == 5);
		iau2_fini(&a);
	}
	g_r = 0;

	/* (48) review fix (Task 12b): the rule across the 2^32 wrap of the cumulative line count (BUSY at line 2^32 - 2,
	 * the count moved past the wrap to 3); a timed-out IO's notices count its TIMEOUTs too (exc.timeouts) */
	for (g_r = 0; g_r < R_MODES; g_r++) {	/* 2 roles, then 3 (Task 14d step 2) */
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cmd cmd[16];
		struct iau2_rec out[2], r;
		struct iau2_desc d = dsc(IAU2_OP_READ, 0, 0, 1, 7);
		struct iau2_exc x;
		uint32_t seen, k, busy_seen = 0;
		uint8_t line[64];
		int li, n;

		c = dcfg(3, 1, 0, 1, 1, 8);
		c.tick_ns = 1000;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		iau2_set_fetched(&a, 0, 0xFFFFFFF0u);
		CHECK(iau2_line_ready(&a, 0, 0, line) == 0 && pos(line, 0).cdw0 == 0xFFFFFFF0u);
		seen = 0xFFFFFFF0u;
		submit(&a, 0, 0, 3, 0, cmd);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BUSY);
		memcpy(&x, &out[1], sizeof(x));
		x.line = 0xFFFFFFFEu;
		memcpy(&out[1], &x, sizeof(x));
		CHECK(iau2_reject_push(&a, 0, out) == 0);
		iau2_set_fetched(&a, 0, 3);
		for (k = 0; k < 3; k++) {
			done(&a, 0, &cmd[k], 0);
		}
		CHECK(iau2_finish_poll(&a, 0, 0) == 3);
		for (n = 0; n < 8 && (li = iau2_line_ready(&a, 0, 0, line)) >= 0; n++) {
			for (k = 0; k < 4 && ((r = pos(line, k)).flags & IAU2_RF_VALID); k++) {
				if (r.flags & IAU2_RF_FETCHED) {
					CHECK((int32_t)(r.cdw0 - seen) > 0 && (busy_seen || (int32_t)(r.cdw0 - 0xFFFFFFFEu) <= 0));
					seen = r.cdw0;
				} else if (r.flags & IAU2_RF_EXC) {
					memcpy(&x, line + 16 * ++k, sizeof(x));
					busy_seen |= x.kind == IAU2_X_BUSY && x.line == 0xFFFFFFFEu;
				}
			}
		}
		CHECK(busy_seen && seen == 3);
		/* two TIMEOUTs of one IO, then an ERROR: notices 1, 2, 3 and timeouts 1, 2, 2; a new IO counts from 0 */
		submit(&a, 0, 0, 1, 1, cmd);
		for (k = 1; k <= 2; k++) {
			CHECK(iau2_watchdog(&a, 3000ull * k, 3) == 1);
			gn = 0;
			pump(&a, 3000ull * k);
			CHECK(gn == 1 && gv[0].x.kind == IAU2_X_TIMEOUT && gv[0].x.notices == k && gv[0].x.timeouts == k);
			CHECK(csend(&a, 0, ctl(IAU2_OP_RETRY, gv[0].x.slot, 0, 0, 0)) == IAU2_A_CONTROL);
			pump(&a, 3000ull * k);
		}
		done(&a, 0, &cmd[0], SPDK_NVME_SC_DATA_TRANSFER_ERROR);
		gn = 0;
		pump(&a, 6000);
		CHECK(gn == 1 && gv[0].x.kind == IAU2_X_ERROR && gv[0].x.notices == 3 && gv[0].x.timeouts == 2);
		CHECK(csend(&a, 0, ctl(IAU2_OP_GIVEUP, gv[0].x.slot, 0, 0, 0)) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 6000);
		submit(&a, 0, 0, 1, 2, cmd);
		done(&a, 0, &cmd[0], SPDK_NVME_SC_DATA_TRANSFER_ERROR);
		gn = 0;
		pump(&a, 6000);
		CHECK(gn == 1 && gv[0].x.notices == 1 && gv[0].x.timeouts == 0);
		iau2_fini(&a);
	}
	g_r = 0;

	/* (49) Task 14d room cache, test 37's reset with the cache filled: DRIVE_DOWN then DRIVE_GIVEUP_ALL zero it with
	 * the queues; the first IOs after it take both queues from position 0 */
	{
		static struct spdk_nvme_cmd cmd[1024];
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 2 };
		struct iau2_rec out[2];
		struct iau2_desc d;
		uint32_t k, n0, nc, q;

		c = dcfg(1100, 2, 0, 1, 2, IAU2_QUEUE_POSITIONS);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		for (k = 0; k < 1000; k++) {
			d = dsc(IAU2_OP_READ, 0, 0, 1, (uint8_t)k);
			d.lba = k;
			d.cb_arg = k;
			CHECK(iau2_admit(&a, k % 2, &d, out) == IAU2_A_ADMITTED);
		}
		iau2_announce(&a, 0);
		iau2_announce(&a, 1);
		n0 = drive_read(&a, 0, cmd);
		nc = n0 + drive_read(&a, 1, cmd + n0);
		CHECK(nc == 1000 && n0 == 500);
		for (k = 0; k < 100; k++) {	/* 100 of each queue complete */
			drive_cpl(&a, 0, cmd[k].cid, cmd[k].cdw10, 0);
			drive_cpl(&a, 1, cmd[n0 + k].cid, cmd[n0 + k].cdw10, 0);
		}
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 200 && a.finish.sq_head[0] == 500 && a.finish.cq_reported[1] == 100);
		/* cached room 11 on both, below IAU2_ROOM_LOW: this admit reads the live words (room 111 each) */
		d = dsc(IAU2_OP_READ, 0, 0, 1, 1);
		d.cb_arg = 1000;
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED && a.submit.appended[0] == 501);
		for (q = 0; q < 2; q++) {
			CHECK(a.room.head[q] == 500 && a.room.cqr[q] == 100 && CACHED(&a, q) == LIVE(&a, q));
		}
		CHECK(csend(&a, 0, ctl(IAU2_OP_DRIVE_DOWN, 0, 0, 0, 0)) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 1 && answer(0, 801, 0));
		/* the drive was reset (its commands are gone); everything given up from the other core */
		d = ctl(IAU2_OP_DRIVE_GIVEUP_ALL, 0, 0, st(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0), 0);
		CHECK(iau2_admit(&a, 1, &d, out) == IAU2_A_CONTROL);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 802 && answer(gn - 1, 801, 0) && a.drive[0].up == 1);
		for (q = 0; q < 2; q++) {
			CHECK(a.room.head[q] == 0 && a.room.cqr[q] == 0 && a.submit.appended[q] == 0 && a.finish.sq_head[q] == 0 &&
			      a.finish.cq_reported[q] == 0);
		}
		for (k = 0; k < 2; k++) {
			d = dsc(IAU2_OP_READ, 0, 0, 1, (uint8_t)k);
			CHECK(iau2_admit(&a, k, &d, out) == IAU2_A_ADMITTED && a.submit.appended[k] == 1);
		}
		CHECK(counts_ok(&a) && iau2_core_in_use(&a, 0) + iau2_core_in_use(&a, 1) == 2);
		iau2_fini(&a);
	}

	/* (50) Task 14d room cache under random stale publication: P = 512, two queues; the drive reads and completes at
	 * random rates (slow: the queues fill; a burst: its CQ fills; fast), the completion half publishes its heads and
	 * the CQ head doorbell late at random. The cached room is never above the live room, a BUSY comes only with every
	 * live room 0, the drive never finds its SQ or CQ over P - 1, every IO completes once, and the cache serves */
	{
		enum { P = IAU2_QUEUE_POSITIONS, N = 300000 };
		static struct { uint16_t cid; uint32_t io; } pend[2][P];
		static struct spdk_nvme_cmd cmd[2 * P];
		static uint8_t once[N];
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 2 };
		struct iau2_rec out[2];
		struct iau2_desc d;
		enum iau2_admit_res res;
		uint32_t next = 0, np[2] = { 0 }, told[2] = { 0 }, pending[2] = { 0 }, have[2] = { 0 }, worst = 0, recs = 0;
		uint32_t steps = 0, busy = 0, rereads = 0, admits = 0, bad = 0, w[4], l0, l1, ph, q, j, k, i, n;
		int got;

		c = dcfg(2048, 1, 0, 1, 2, P);
		c.hold_ns = 0;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		memset(once, 0, sizeof(once));
		while (recs < N && steps++ < 1000000) {
			ph = steps % 1000;
			for (j = rnd() % 32; j > 0 && next < N; j--) {
				d = dsc(IAU2_OP_READ, 0, 0, 1, (uint8_t)next);
				d.lba = next;
				d.cb_arg = next;
				memcpy(w, (uint32_t[]){ a.room.head[0], a.room.cqr[0], a.room.head[1], a.room.cqr[1] }, sizeof(w));
				l0 = LIVE(&a, 0);
				l1 = LIVE(&a, 1);
				res = iau2_admit(&a, 0, &d, out);
				rereads += w[0] != a.room.head[0] || w[1] != a.room.cqr[0] || w[2] != a.room.head[1] ||
					   w[3] != a.room.cqr[1];
				for (q = 0; q < 2; q++) {
					bad += CACHED(&a, q) > LIVE(&a, q) || (int32_t)(a.finish.sq_head[q] - a.room.head[q]) < 0 ||
					       (int32_t)(a.finish.cq_reported[q] - a.room.cqr[q]) < 0;
				}
				if (res == IAU2_A_BUSY) {
					bad += l0 != 0 || l1 != 0 || !rejected(out, &d, IAU2_X_BUSY, 0);
					busy++;
					break;
				}
				bad += res != IAU2_A_ADMITTED;
				admits++;
				next++;
			}
			if (rnd() % 2) {
				iau2_announce(&a, 0);
				iau2_announce(&a, 1);
			}
			for (q = 0; q < 2; q++) {
				if (rnd() % 2) {	/* the drive reads late too: the head it reports lags */
					n = drive_read(&a, q, cmd);
					for (k = 0; k < n; k++) {
						pend[q][np[q]].cid = cmd[k].cid;
						pend[q][np[q]++].io = cmd[k].cdw10;
					}
				}
				bad += a.submit.announced[q] - a.face[q].read_upto > P - 1;
				for (j = ph < 300 ? rnd() % 6 : ph < 310 ? np[q] : rnd() % 48; j > 0 && np[q] > 0; j--) {
					i = rnd() % np[q];	/* any order; sqhd = the drive's read position */
					drive_cpl(&a, q, pend[q][i].cid, pend[q][i].io, 0);
					worst = a.face[q].cq_written - told[q] > worst ? a.face[q].cq_written - told[q] : worst;
					pend[q][i] = pend[q][--np[q]];
				}
			}
			for (q = 0; q < 2; q++) {
				if (rnd() % 3 == 0) {	/* the heads published late */
					do {
						got = iau2_finish_poll(&a, q, 0);
						recs += t_drain(&a, once, N, &bad);
					} while (got > 0);
				}
				if (!have[q] && iau2_cq_doorbell(&a, q) >= 0) {
					pending[q] = a.finish.completed[q];
					have[q] = 1;
				}
				if (have[q] && rnd() % 3 == 0) {	/* the glue writes the head some passes later */
					told[q] = pending[q];
					have[q] = 0;
					iau2_cq_doorbell_done(&a, q);
				}
			}
		}
		printf("room cache: ios=%u admits=%u busy=%u rereads=%u worst_cq=%u steps=%u\n", recs, admits, busy, rereads,
		       worst, steps);
		CHECK(bad == 0 && recs == N && next == N);
		CHECK(worst <= P - 1 && worst >= P - 16);	/* the bound is reached, never passed */
		CHECK(busy > 0 && rereads > 0 && rereads * 3 < admits);
		CHECK(counts_ok(&a) && iau2_core_in_use(&a, 0) == 0 && a.finish.dropped == 0);
		iau2_fini(&a);
	}

	/* (51) Task 14d room cache: queue choice as far as the cache knows (spec 3c, ties to the lowest), the live words read
	 * again once the best cached room is below IAU2_ROOM_LOW, BUSY only when the live room is 0 */
	{
		static struct spdk_nvme_cmd cmd[1024];
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 2 };
		struct iau2_rec out[2];
		struct iau2_desc d = dsc(IAU2_OP_READ, 0, 0, 1, 3);
		uint32_t k, n0, nc, q, prev;

		c = dcfg(2048, 1, 0, 1, 2, IAU2_QUEUE_POSITIONS);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		for (k = 0; k < 600; k++) {	/* the queues take turns */
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED && a.submit.appended[0] == (k + 2) / 2 &&
			      a.submit.appended[1] == (k + 1) / 2);
		}
		iau2_announce(&a, 0);
		iau2_announce(&a, 1);
		n0 = drive_read(&a, 0, cmd);
		nc = n0 + drive_read(&a, 1, cmd + n0);
		CHECK(n0 == 300 && nc == 600);
		for (k = 0; k < 200; k++) {	/* queue 1 completes 200: live room 211 / 411, the cache still knows 211 / 211 */
			drive_cpl(&a, 1, cmd[n0 + k].cid, cmd[n0 + k].cdw10, 0);
		}
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 200 && LIVE(&a, 0) == 211 && LIVE(&a, 1) == 411 && CACHED(&a, 1) == 211);
		for (k = 0; k < 168; k++) {	/* by the cache (best stays >= 128): turns, although queue 1 has more room */
			q = k % 2;
			prev = a.submit.appended[q];
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED && a.submit.appended[q] == prev + 1);
		}
		CHECK(CACHED(&a, 0) == 127 && CACHED(&a, 1) == 127 && LIVE(&a, 1) == 327 && a.room.head[1] == 0);
		for (k = 0; k < 200; k++) {	/* best cached 127: the live words read, queue 1 takes the next 200 */
			prev = a.submit.appended[1];
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED && a.submit.appended[1] == prev + 1);
		}
		CHECK(a.room.head[1] == 300 && a.room.cqr[1] == 200 && CACHED(&a, 0) == 127 && CACHED(&a, 1) == 127);
		for (k = 0; k < 254; k++) {	/* the last positions, the live words read every admit */
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		}
		CHECK(LIVE(&a, 0) == 0 && LIVE(&a, 1) == 0);
		take(&a);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BUSY && rejected(out, &d, IAU2_X_BUSY, 0) && same(&a));
		for (k = 0; k < 10; k++) {	/* queue 0 frees 10 (reported): the cache shows 0, the live room 10 */
			drive_cpl(&a, 0, cmd[k].cid, cmd[k].cdw10, 0);
		}
		pump(&a, 0);
		CHECK(CACHED(&a, 0) == 0 && LIVE(&a, 0) == 10);
		for (k = 0; k < 10; k++) {
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		}
		CHECK(a.submit.appended[0] == 521 && iau2_admit(&a, 0, &d, out) == IAU2_A_BUSY);
		CHECK(counts_ok(&a) && iau2_core_in_use(&a, 0) == 1022);
		iau2_fini(&a);
	}

	/* (52) Task 14d review: the cumulative SQ head takes no stale sqhd. P = 8: 3 announced and read, IO 0 completes
	 * (head 3); a stray entry (no slot) with sqhd 2 and IO 1 with a stale sqhd 1 would read as 7 and 6 ahead and leave
	 * the queue without room until its reset; neither moves the head, the queue keeps its room, IO 2's sqhd 3 counts */
	{
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		struct spdk_nvme_cpl k = { .sqhd = 2, .cid = 99 };
		struct spdk_nvme_cmd cmd[16];
		struct iau2_rec out[2];
		struct iau2_desc d = dsc(IAU2_OP_READ, 0, 0, 1, 9);
		uint32_t j;

		c = dcfg(16, 1, 0, 1, 1, 8);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 3, 0, cmd);
		done(&a, 0, &cmd[0], 0);
		gn = 0;
		pump(&a, 0);
		CHECK(gn == 1 && a.finish.sq_head[0] == 3 && LIVE(&a, 0) == 5);
		CHECK(iau2_drive_write_cpl(&a, 0, &k) == 0);	/* stray: dropped, its sqhd not taken */
		k = (struct spdk_nvme_cpl) { .cdw0 = cmd[1].cdw10, .sqhd = 1, .cid = cmd[1].cid };
		CHECK(iau2_drive_write_cpl(&a, 0, &k) == 0);	/* IO 1, stale: beyond the announced commands */
		gn = 0;
		pump(&a, 0);
		/* Task 14d step 4 (step 2 review): the stray is not a command, so it frees no room: IO 2 alone is in
		 * flight, room P - 2 (the stray counted as a completion read P - 1) */
		CHECK(gn == 1 && a.finish.dropped == 1 && a.finish.sq_head[0] == 3 && LIVE(&a, 0) == 6);
		for (j = 0; j < 6; j++) {	/* the queue is not blocked: IO 2 and 6 more make P - 1 */
			CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
		}
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_BUSY);	/* no 7th: the drive's CQ could overflow */
		done(&a, 0, &cmd[2], 0);	/* sqhd 3 (read_upto): taken, nothing moves */
		pump(&a, 0);
		CHECK(a.finish.sq_head[0] == 3 && iau2_announce(&a, 0) >= 0 && drive_read(&a, 0, cmd) == 6);
		for (j = 0; j < 6; j++) {	/* the drive read 6 more: sqhd 1 is 6 ahead, within the announced: head 9 */
			done(&a, 0, &cmd[j], 0);
		}
		pump(&a, 0);
		CHECK(a.finish.sq_head[0] == 9 && counts_ok(&a) && iau2_core_in_use(&a, 0) == 0);
		iau2_fini(&a);
	}

	/* (53) Task 14d step 2, 2 and 3 roles: each core's records in the order the finisher made them (the queue is FIFO,
	 * the writer stages it in order): completions of two cores interleaved, an ERROR notice before its GIVEUP's final
	 * record, the ABORTED record before the ABORT's answer */
	for (g_r = 0; g_r < 2; g_r++) {
		static const uint64_t want0[] = { 0xA000, 0xA002, 0xA004, 0xA006, 0xA002 };
		static const uint64_t want1[] = { 0xA001, 0xA003, 0xA005, 0xA007, 0xA009, 0xA45 };
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		static struct spdk_nvme_cmd cmd[128];	/* drive_read fills up to 2 P */
		struct iau2_rec out[2];
		struct iau2_desc d;
		uint32_t k, n0 = 0, n1 = 0, e;

		c = dcfg(64, 2, 0, 1, 1, 64);
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		for (k = 0; k < 10; k++) {	/* IO k on core k % 2; 8 and 9 stay unannounced */
			d = dsc(IAU2_OP_READ, 0, 0, 1, (uint8_t)k);
			d.lba = k;
			d.cb_arg = 0xA000 + k;
			CHECK(iau2_admit(&a, k % 2, &d, out) == IAU2_A_ADMITTED);
			if (k == 7) {
				iau2_announce(&a, 0);
				CHECK(drive_read(&a, 0, cmd) == 8);
			}
		}
		for (k = 0; k < 8; k++) {	/* in order; IO 2 fails */
			done(&a, 0, &cmd[k], k == 2 ? SPDK_NVME_SC_DATA_TRANSFER_ERROR : 0);
		}
		e = cmd[2].cid;
		gn = 0;
		pump(&a, 0);
		CHECK(csend(&a, 1, ctl(IAU2_OP_ABORT, 0, 0, 0, 0xA009)) == IAU2_A_CONTROL);
		CHECK(csend(&a, 0, ctl(IAU2_OP_GIVEUP, e, 0, 0, 0)) == IAU2_A_CONTROL);
		pump(&a, 0);
		for (k = 0; k < gn; k++) {
			if (gv[k].core == 0) {
				CHECK(n0 < 5 && gv[k].r.cb_arg == want0[n0] && !!(gv[k].r.flags & IAU2_RF_EXC) == (n0 == 1) &&
				      (n0 != 1 || gv[k].x.kind == IAU2_X_ERROR));
				n0++;
			} else {
				CHECK(n1 < 6 && gv[k].r.cb_arg == want1[n1] && !!(gv[k].r.flags & IAU2_RF_EXC) == (n1 == 4) &&
				      (n1 != 4 || gv[k].x.kind == IAU2_X_ABORTED));
				n1++;
			}
		}
		CHECK(n0 == 5 && n1 == 6);
		iau2_fini(&a);
	}
	g_r = 0;

	/* (54) Task 14d step 2, 2 and 3 roles: a full finisher-to-writer queue (IAU2_FQ_N positions, 4 in the iau2fq4 test
	 * build; 2 roles: a full staging line): the finisher stops at it and keeps the completion queue entry, the watchdog
	 * still gets in (the queue's last IAU2_FQ_LOW positions; 2 roles: the line reservation), every record once, in order */
	for (g_r = 0; g_r < 2; g_r++) {
		static struct spdk_nvme_cmd cmd[2 * IAU2_QUEUE_POSITIONS];
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		uint32_t m = IAU2_FQ_N - IAU2_FQ_LOW + 1, k, j, got = 0, nt = 0, bad = 0;
		uint8_t line[64];
		struct iau2_rec r;
		struct iau2_exc x;

		c = dcfg(1024, 1, 0, 1, 1, IAU2_QUEUE_POSITIONS);
		c.tick_ns = 1000;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 1, 0, cmd);	/* T = IO 0, stamp tick 0, never completed */
		CHECK(iau2_watchdog(&a, 1000, 0) == 0);
		submit(&a, 0, 0, m, 1, cmd);	/* IOs 1 .. m, tick 1: one more than the finisher's part of the queue */
		for (k = 0; k < m; k++) {
			done(&a, 0, &cmd[k], 0);
		}
		CHECK(iau2_finish_poll(&a, 0, 0) == (int)(g_r ? m - 1 : m < 4 ? m : 4));
		CHECK(!g_r || (a.stage[0].n == 0 && a.fq_pushed[0] == m - 1));
		CHECK(iau2_watchdog(&a, 2500, 1024) == (int)g_r);	/* 2 roles: it reserves room in the next line */
		CHECK(iau2_finish_poll(&a, 0, 2500) == 0);
		for (k = 0; k < 1000 && (got < m || nt == 0); k++) {
			iau2_watchdog(&a, 2500, 1024);
			iau2_finish_poll(&a, 0, 2500);
			while (iau2_line_ready(&a, 0, 2500, line) >= 0) {
				for (j = 0; j < 4 && ((r = pos(line, j)).flags & IAU2_RF_VALID); j++) {
					if (r.flags & IAU2_RF_EXC) {
						memcpy(&x, line + 16 * ++j, sizeof(x));
						bad += x.kind != IAU2_X_TIMEOUT || r.cb_arg != 0xA000;
						nt++;
					} else if (!(r.flags & IAU2_RF_FETCHED)) {
						bad += r.cb_arg != 0xA001 + got++;
					}
				}
			}
		}
		CHECK(got == m && nt == 1 && bad == 0 && iau2_core_in_use(&a, 0) == 1);
		iau2_fini(&a);
	}
	g_r = 0;

	/* (55) Task 14d step 2, 2 and 3 roles: the watchdog against a finisher that keeps the queue (2 roles: the line)
	 * full: 8 completions a pass, one line sent a pass (the writer the slower), T never completes. T's TIMEOUT arrives
	 * within the queue's length in lines after it came due; with 3 roles the queue was full then */
	for (g_r = 0; g_r < 2; g_r++) {
		static struct spdk_nvme_cmd cmd[2 * IAU2_QUEUE_POSITIONS];
		struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 8, .queues = 1 };
		uint32_t pass, k, due = 0, at = 0, io = 1, full = 0;
		uint64_t now;
		uint8_t line[64];
		struct iau2_rec r;
		struct iau2_exc x;

		c = dcfg(2048, 1, 0, 1, 1, IAU2_QUEUE_POSITIONS);
		c.tick_ns = 5000;
		CHECK(iau2_init(&a, &c) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
		submit(&a, 0, 0, 1, 0, cmd);	/* T: IO 0, tick 0 */
		for (pass = 1; pass < 200 && !at; pass++, io += 8) {
			now = pass * 500ull;
			submit(&a, 0, 0, 8, io, cmd);
			for (k = 0; k < 8; k++) {
				done(&a, 0, &cmd[k], 0);
			}
			iau2_finish_poll(&a, 0, now);
			if (iau2_cq_doorbell(&a, 0) >= 0) {
				iau2_cq_doorbell_done(&a, 0);
			}
			if (!due && now >= 2 * c.tick_ns) {	/* T two ticks old: it may time out from here */
				due = pass;
				full = a.finish.fq_n[0] - a.fq_taken[0] >= IAU2_FQ_N - IAU2_FQ_LOW;
			}
			iau2_watchdog(&a, now, 2048);
			if (iau2_line_ready(&a, 0, now, line) >= 0) {
				for (k = 0; k < 4 && ((r = pos(line, k)).flags & IAU2_RF_VALID); k++) {
					if (r.flags & IAU2_RF_EXC) {
						memcpy(&x, line + 16 * ++k, sizeof(x));
						at = x.kind == IAU2_X_TIMEOUT && r.cb_arg == 0xA000 ? pass : at;
					}
				}
			}
		}
		CHECK(due > 0 && at >= due && at - due <= IAU2_FQ_N / 4 + 2 && (!g_r || full));
		iau2_fini(&a);
	}
	g_r = 0;

	if (fails) {
		printf("test_iau2_core: %d FAILURES\n", fails);
		return 1;
	}
	printf("test_iau2_core: ALL PASS\n");
	return 0;
}
