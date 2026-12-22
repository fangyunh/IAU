/* SPDX-License-Identifier: BSD-3-Clause */
#include <errno.h>
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "vfio_user_iau2.h"
#include "vfio_user_text_pad.h"

VU_TEXT_PAD64();	/* this object's .text is a multiple of 64 B: the objects linked after it keep their phase */

#define IAU2_GLUE_FETCH  4	/* lines per core per pass (spec 3a: 4 fetches outstanding per core) */
#define IAU2_GLUE_PASS_NS 4000	/* tick floor per sweep call: 4 x the assumed longest pass, 1 us */
#define IAU2_GLUE_BUDGET 64	/* slots per watchdog sweep or control walk call */
/* record lines per core per completion pass: the submit pass refills the rejection mailbox while lines go out, so an
 * unbounded send loop under a BUSY storm never returns to the completions (Task 12b: the host sends BUSY ones again) */
#define IAU2_GLUE_SEND_MAX 16
#define IAU2_PG          4096u	/* the drive's memory page */

static void
glog(struct iau2_glue *g, int err, const char *fmt, ...)
{
	char m[256];
	va_list ap;

	if (g->h.log == NULL) {
		return;
	}
	va_start(ap, fmt);
	vsnprintf(m, sizeof(m), fmt, ap);
	va_end(ap);
	g->h.log(g->h.ctx, err, m);
}

static inline volatile uint8_t *
blk(const struct iau2_glue *g, unsigned p, unsigned n)
{
	return g->page[p].base + (IAU2_REG_BASE - IAU2_BAR0_PAGE_OFFSET) + n * IAU2_REG_STRIDE;
}

static inline uint64_t
rd64(volatile uint8_t *p)
{
	return __atomic_load_n((volatile uint64_t *)p, __ATOMIC_ACQUIRE);
}

int
iau2_glue_init(struct iau2_glue *g, const struct iau2_cfg *cfg, const struct iau2_glue_hooks *h, uint64_t scan_ns)
{
	struct iau2_cfg c;
	uint64_t floor_ns;
	unsigned e;
	int rc;

	memset(g, 0, sizeof(*g));
	g->ninst = 1;
	if (h->now_ns == NULL) {
		return -EINVAL;
	}
	for (e = 0; e < IAU2_GLUE_ENGINES; e++) {
		g->busy[e].empty_min = UINT64_MAX;	/* no empty pass yet */
	}
	g->h = *h;
	g->scan_ns = scan_ns;
	c = *cfg;
	/* A full rotation of the sweep is slots/64 sweep calls, at most one per pass; the tick must outlast it or timeouts
	 * are missed. Clamped (not rejected: a tick of a few ns is a typo, not a request) to 4 us per sweep call, so at a
	 * clamped tick a rotation still takes at most a quarter tick and a timeout is seen within half a tick.
	 * shortcut: assumes a pass takes under 1 us (2 us keeps half a tick); upgrade to catch-up sweeps if passes get
	 * slower. */
	floor_ns = (uint64_t)IAU2_GLUE_PASS_NS * ((c.slots + IAU2_GLUE_BUDGET - 1) / IAU2_GLUE_BUDGET);
	if (c.tick_ns != 0 && c.tick_ns < floor_ns) {
		c.tick_ns = floor_ns;
		glog(g, 0, "IAU2: tick raised to %" PRIu64 " ns (a sweep rotation of %u slots needs it)", floor_ns, c.slots);
	}
	rc = iau2_init(&g->a, &c);
	if (rc == 0 && c.tick_ns != 0) {
		/* the current tick before any admission: else the first IOs carry stamp 0 and time out at the first sweep */
		g->a.finish.tick = (uint32_t)(h->now_ns(h->ctx) / c.tick_ns);
		/* every slot swept within 1/16 tick (the sweep must see each once per tick); 0: every pass; one call covers
		 * all slots of a small model, so no shorter period than tick/16 for slots < 64 (the stamp would wrap unseen) */
		g->cpl.wd_period = c.tick_ns * IAU2_GLUE_BUDGET / (c.slots > IAU2_GLUE_BUDGET ? c.slots : IAU2_GLUE_BUDGET) / 16;
	}
	return rc;
}

void
iau2_glue_fini(struct iau2_glue *g)
{
	iau2_fini(&g->a);
}

int
iau2_glue_add_page(struct iau2_glue *g, volatile void *page, void *page_ctx)
{
	unsigned p;

	for (p = 0; p < IAU2_GLUE_MAX_PAGES && g->page[p].live; p++) {
	}
	if (p == IAU2_GLUE_MAX_PAGES) {
		return -ENOSPC;
	}
	memset(&g->page[p], 0, sizeof(g->page[p]));
	g->page[p].base = page;
	g->page[p].ctx = page_ctx;
	g->page[p].live = 1;
	g->n_pages = p + 1 > g->n_pages ? p + 1 : g->n_pages;
	return (int)p;
}

int
iau2_glue_remove_page(struct iau2_glue *g, unsigned p)
{
	unsigned c;

	g->page[p].dead = 1;
	for (c = 0; c < IAU2_REG_MAX_CORES; c++) {
		if (g->core[c].state != IAU2_GC_FREE && g->core[c].page == p) {
			return 0;
		}
	}
	g->page[p].live = 0;
	return 1;
}

/* Block n of page p turned registered: check it, map the rings, or refuse it (never mapped). */
static void
iau2_glue_register(struct iau2_glue *g, unsigned p, unsigned n)
{
	volatile uint8_t *b = blk(g, p, n);
	uint64_t da = *(volatile uint64_t *)(b + IAU2_REG_DESC_ADDR), ra = *(volatile uint64_t *)(b + IAU2_REG_REC_ADDR);
	uint32_t dl = *(volatile uint32_t *)(b + IAU2_REG_DESC_LINES), rl = *(volatile uint32_t *)(b + IAU2_REG_REC_LINES);
	uint32_t id = *(volatile uint32_t *)(b + IAU2_REG_CORE_ID);
	struct iau2_glue_core *k = &g->core[n];
	const char *why = NULL;
	void *d = NULL, *r = NULL;

	if (id != n || id >= g->a.cfg.cores) {
		why = "core id is not its block's, or beyond the configured cores";
	} else if (dl != IAU2_DESC_LINES || rl != IAU2_REC_LINES) {
		why = "ring sizes are not the model's";
	} else if (da == 0 || ra == 0 || ((da | ra) & 63)) {
		why = "ring address zero or not 64-byte aligned";
	} else if (k->state != IAU2_GC_FREE) {
		why = "core already registered";
		g->page[p].busy_ref |= 1u << n;	/* checked again once that core is free */
	} else if (g->h.map == NULL || (d = g->h.map(g->h.ctx, g->page[p].ctx, da, (size_t)dl * 64, 0)) == NULL ||
		   d == IAU2_MAP_AGAIN || (r = g->h.map(g->h.ctx, g->page[p].ctx, ra, (size_t)rl * 64, 1)) == NULL ||
		   r == IAU2_MAP_AGAIN) {
		if (d == IAU2_MAP_AGAIN || r == IAU2_MAP_AGAIN) {
			g->page[p].seen &= ~(1u << n);	/* not now: the next scan takes the block again */
			return;
		}
		why = "rings not mappable";
	}
	if (why != NULL) {
		g->sub.refused++;
		glog(g, 1, "IAU2: registration refused (%s): page %u block %u core id %" PRIu32 " desc %#" PRIx64
		     " x %" PRIu32 " lines rec %#" PRIx64 " x %" PRIu32 " lines", why, p, n, id, da, dl, ra, rl);
		return;
	}
	k->reg = b;
	k->desc = d;
	k->fetched = 0;
	k->db = 0;	/* the doorbell counts from 0 at each registration */
	k->half = 0;
	k->page = (uint8_t)p;
	k->bad_db = 0;
	k->dropped = 0;
	k->da = da;
	k->ra = ra;
	k->dva = (uintptr_t)d;
	k->rva = (uintptr_t)r;
	k->state = IAU2_GC_ACTIVE;
	g->live |= 1u << n;
	__atomic_store_n(&k->ctx, g->page[p].ctx, __ATOMIC_RELEASE);
	__atomic_store_n(&k->rec, (uint8_t *)r, __ATOMIC_RELEASE);
	__atomic_store_n(&g->active, g->active | 1u << n, __ATOMIC_RELEASE);
	glog(g, 0, "IAU2_REGISTER core=%u page=%u desc=%#" PRIx64 " rec=%#" PRIx64, n, p, da, ra);
}

/* Core c's rings forgotten (submit pass): nothing fetched or stored from here on (the completion pass loads rec seq_cst
 * and iau2_glue_call waits for it to leave its pass); the model learns it from an injected DETACH. */
static void
iau2_glue_drop_core(struct iau2_glue *g, unsigned c, const char *why)
{
	struct iau2_glue_core *k = &g->core[c];

	__atomic_store_n(&k->rec, NULL, __ATOMIC_SEQ_CST);
	k->desc = NULL;
	k->dropped = 1;
	if (k->state == IAU2_GC_ACTIVE) {
		k->state = IAU2_GC_DROPPED;
	}
	glog(g, 1, "IAU2_DROP core=%u page=%u (%s): rings forgotten, its IOs become orphans", c, k->page, why);
}

/* Block n of page p is registered and served: its ring fields still those it registered with? */
static int
iau2_glue_same(const struct iau2_glue *g, unsigned p, unsigned n)
{
	volatile uint8_t *b = blk(g, p, n);
	const struct iau2_glue_core *k = &g->core[n];

	return *(volatile uint64_t *)(b + IAU2_REG_DESC_ADDR) == k->da && *(volatile uint64_t *)(b + IAU2_REG_REC_ADDR) ==
	       k->ra && *(volatile uint32_t *)(b + IAU2_REG_DESC_LINES) == IAU2_DESC_LINES &&
	       *(volatile uint32_t *)(b + IAU2_REG_REC_LINES) == IAU2_REC_LINES &&
	       *(volatile uint32_t *)(b + IAU2_REG_CORE_ID) == n;
}

static int
iau2_glue_scan(struct iau2_glue *g)
{
	unsigned p, n;
	int work = 0;

	if (g->h.refresh != NULL) {
		g->h.refresh(g->h.ctx);
	}
	for (p = 0; p < g->n_pages; p++) {
		if (!g->page[p].live || g->page[p].dead) {
			continue;
		}
		for (n = g->inst; n < IAU2_REG_MAX_CORES; n += g->ninst) {	/* this instance's blocks only */
			if (rd64(blk(g, p, n) + IAU2_REG_REGISTERED) == 0) {
				g->page[p].seen &= ~(1u << n);
				g->page[p].busy_ref &= ~(1u << n);
			} else if (!(g->page[p].seen & 1u << n)) {
				g->page[p].seen |= 1u << n;
				iau2_glue_register(g, p, n);
				work = 1;
			} else if (g->core[n].state == IAU2_GC_ACTIVE && g->core[n].page == p && !iau2_glue_same(g, p, n)) {
				/* rewritten without storing 0 first: the old rings may be gone; the block waits for its 0 */
				g->sub.refused++;
				iau2_glue_drop_core(g, n, "block rewritten without storing 0 first; refused until REGISTERED reads 0");
				work = 1;
			}
		}
	}
	return work;
}

/* Spec 3a for core c: up to IAU2_GLUE_FETCH written lines, two descriptors each, admitted in ring order. A full
 * mailbox (-EAGAIN) or control queue (AGAIN) stops the core at that descriptor (`half`), resumed next pass; a line
 * counts as fetched once both its descriptors are taken. Nonzero when a descriptor was taken. */
static int
iau2_glue_fetch(struct iau2_glue *g, unsigned c)
{
	struct iau2_glue_core *k = &g->core[c];
	/* the doorbell read again only when the last reading has fewer lines left than a pass takes (Task 14c: the host
	 * stores it at every doorbell, so each read missed; an older reading is one the IAU could have taken then) */
	uint32_t left = (uint32_t)(k->db / 2) - k->fetched, avail, n;
	uint64_t db = left >= IAU2_GLUE_FETCH && left <= IAU2_DESC_LINES ? k->db :
		      (k->db = rd64(k->reg + IAU2_REG_DOORBELL));
	struct iau2_desc d[2];
	struct iau2_rec out[2];
	enum iau2_admit_res r;
	int work = 0;

	avail = (uint32_t)(db / 2) - k->fetched;
	for (n = 1; n < IAU2_GLUE_FETCH && n < avail && avail <= IAU2_DESC_LINES; n++) {	/* their misses overlap */
		__builtin_prefetch(k->desc + (size_t)((k->fetched + n) % IAU2_DESC_LINES) * 64);
	}
	if (avail > IAU2_DESC_LINES) {	/* backwards, or beyond the ring: nothing read past what the host reported */
		if (!k->bad_db) {
			glog(g, 1, "IAU2: core %u doorbell %" PRIu64 " (%" PRIu64 " lines) outside [fetched, fetched + %u] = "
			     "[%" PRIu32 ", %" PRIu32 "]; core stalled", c, db, db / 2, IAU2_DESC_LINES, k->fetched,
			     k->fetched + IAU2_DESC_LINES);
		}
		k->bad_db = 1;
		return 0;
	}
	for (n = 0; n < IAU2_GLUE_FETCH && n < avail; n++) {
		memcpy(d, k->desc + (size_t)(k->fetched % IAU2_DESC_LINES) * 64, sizeof(d));
		for (; k->half < 2; k->half++) {
			r = iau2_admit(&g->a, c, &d[k->half], out);
			if (r == IAU2_A_BUSY) {	/* its ring position: the host sends it again from there (Task 12b) */
				((struct iau2_exc *)&out[1])->line = k->fetched;
				((struct iau2_exc *)&out[1])->half = k->half;
			}
			if (r == IAU2_A_AGAIN ||
			    ((r == IAU2_A_BUSY || r == IAU2_A_BAD) && iau2_reject_push(&g->a, c, out) != 0)) {
				goto out;	/* BUSY and BAD did nothing else: taken again next pass */
			}
			work = 1;
			g->sub.admitted += r == IAU2_A_ADMITTED;
			g->sub.busy_recs += r == IAU2_A_BUSY;
			g->sub.bad += r == IAU2_A_BAD;
			if (r == IAU2_A_CONTROL && (d[k->half].w0 & 0xFF) == IAU2_OP_DETACH) {
				/* nothing of this core is served from here on; the model zeroed its fetched count */
				k->state = IAU2_GC_DETACHING;
				k->detach_ctl = g->a.submit.ctl_pushed;
				return 1;
			}
		}
		k->half = 0;
		k->fetched++;
		g->sub.fetched_lines++;
	}
out:
	if (n != 0) {
		iau2_set_fetched(&g->a, c, k->fetched);
	}
	return work;
}

/* The model executed core c's DETACH: no record line for c can follow (its record writer state is reset and intake
 * served nothing of c since), so the rings are forgotten and REGISTERED goes back to 0. After a drop only while the
 * block still names the dropped rings (a rewritten block waits for the host's 0). */
static void
iau2_glue_detached(struct iau2_glue *g, unsigned c)
{
	struct iau2_glue_core *k = &g->core[c];
	int clear = !k->dropped || iau2_glue_same(g, k->page, c);
	unsigned p;

	__atomic_store_n(&g->active, g->active & ~(1u << c), __ATOMIC_RELEASE);
	__atomic_store_n(&k->rec, NULL, __ATOMIC_SEQ_CST);
	__atomic_store_n(&k->ctx, NULL, __ATOMIC_RELEASE);
	k->desc = NULL;
	k->state = IAU2_GC_FREE;
	g->live &= ~(1u << c);
	k->dropped = 0;
	for (p = 0; p < g->n_pages; p++) {	/* refused only because core c was registered: checked again */
		if (g->page[p].busy_ref & 1u << c) {
			g->page[p].busy_ref &= ~(1u << c);
			g->page[p].seen &= ~(1u << c);
		}
	}
	if (clear) {
		g->page[k->page].seen &= ~(1u << c);	/* the next nonzero REGISTERED is a new registration */
		__atomic_store_n((volatile uint64_t *)(k->reg + IAU2_REG_REGISTERED), 0, __ATOMIC_RELEASE);
	}
	glog(g, 0, "IAU2_DETACH core=%u page=%u%s", c, k->page, clear ? "" : " (block rewritten: left as written)");
}

static int
iau2_glue_overlap(uintptr_t va, size_t len, const struct iau2_glue_req *r)
{
	return va != 0 && r->lo < r->hi && va < r->hi && r->lo < va + len;	/* [lo, hi) */
}

/* A request, on the submit pass's thread (or the caller's when no engine runs). */
static void
iau2_glue_exec(struct iau2_glue *g, struct iau2_glue_req *r)
{
	struct iau2_glue_core *k;
	struct iau2_drive *dr = r->drive < g->a.cfg.drives ? &g->a.drive[r->drive] : NULL;
	unsigned c;

	r->rc = 0;
	switch (r->kind) {
	case IAU2_GR_DROP:
		for (c = 0; c < IAU2_REG_MAX_CORES; c++) {
			k = &g->core[c];
			if (k->state != IAU2_GC_FREE && !k->dropped &&
			    ((r->ctx != NULL && __atomic_load_n(&k->ctx, __ATOMIC_RELAXED) == r->ctx) ||
			     iau2_glue_overlap(k->dva, (size_t)IAU2_DESC_LINES * 64, r) ||
			     iau2_glue_overlap(k->rva, (size_t)IAU2_REC_LINES * 64, r))) {
				iau2_glue_drop_core(g, c, "its memory is going away without a DETACH");
				r->rc++;
			}
		}
		break;
	case IAU2_GR_ATTACH:	/* queue r->queue of the drive bound */
		if (dr == NULL || r->queue >= r->dc.queues) {
			r->rc = -EINVAL;
		} else if (dr->attached) {
			r->rc = memcmp(&dr->cfg, &r->dc, sizeof(r->dc)) != 0 ? -EEXIST : 0;
		} else if ((r->rc = iau2_drive_attach(&g->a, r->drive, &r->dc)) == 0) {
			dr->up = 0;	/* up once every queue is bound */
			__atomic_store_n(&dr->gate, IAU2_GATE_NEW, __ATOMIC_SEQ_CST);
		}
		if (r->rc == 0 && (g->bound[r->drive] |= 1u << r->queue) == (1u << dr->cfg.queues) - 1) {
			if (dr->gate == IAU2_GATE_NEW) {	/* the first time: every position 0 on both sides */
				__atomic_store_n(&dr->gate, IAU2_GATE_RUN, __ATOMIC_SEQ_CST);
				dr->up = 1;
			} else if (dr->gate == IAU2_GATE_DOWN) {	/* bound anew: reset by the next RETRY_ALL / GIVEUP_ALL */
				dr->fresh++;
				__atomic_store_n(&dr->gate, IAU2_GATE_FRESH, __ATOMIC_SEQ_CST);
			}
		}
		break;
	case IAU2_GR_DOWN:	/* a queue of the drive unbound */
		if (dr == NULL || !dr->attached) {
			r->rc = -EINVAL;
		} else {
			dr->up = 0;
			g->bound[r->drive] = 0;	/* every queue must be bound anew: the others' positions are stale too */
			if (dr->gate != IAU2_GATE_NEW) {	/* NEW: nothing was ever sent, the positions stay 0 */
				__atomic_store_n(&dr->gate, IAU2_GATE_DOWN, __ATOMIC_SEQ_CST);
			}
		}
		break;
	default:
		r->rc = -EINVAL;
	}
}

/* The submit pass's start: the request posted, if any. */
static int
iau2_glue_serve(struct iau2_glue *g)
{
	uint32_t s = __atomic_load_n(&g->req_seq, __ATOMIC_ACQUIRE);

	if (s == __atomic_load_n(&g->req_done, __ATOMIC_RELAXED)) {
		return 0;
	}
	iau2_glue_exec(g, &g->req);
	__atomic_store_n(&g->req_done, s, __ATOMIC_RELEASE);
	return 1;
}

/* One spin of iau2_glue_call; nonzero after 10 s. */
static int
iau2_glue_wait(struct iau2_glue *g, uint64_t t0, int *warned)
{
	uint64_t dt = g->h.now_ns(g->h.ctx) - t0;

#if defined(__x86_64__) || defined(__i386__)
	__builtin_ia32_pause();
#endif
	if (dt > 1000000000ull && !*warned) {
		glog(g, 1, "IAU2: the engine has not answered a request in 1 s; still waiting");
		*warned = 1;
	}
	return dt > 10000000000ull;
}

int
iau2_glue_call(struct iau2_glue *g, struct iau2_glue_req *r, unsigned engines)
{
	uint64_t t0;
	uint32_t s, v;
	unsigned e;
	int warned = 0;

	if (engines == 0) {
		iau2_glue_exec(g, r);
		return r->rc;
	}
	t0 = g->h.now_ns(g->h.ctx);
	g->req = *r;
	s = g->req_seq + 1;	/* this thread is its only writer */
	__atomic_store_n(&g->req_seq, s, __ATOMIC_RELEASE);
	while (__atomic_load_n(&g->req_done, __ATOMIC_ACQUIRE) != s) {
		if (iau2_glue_wait(g, t0, &warned)) {
			return -ETIMEDOUT;
		}
	}
	r->rc = g->req.rc;
	/* every engine thread out of the pass it was in: a later pass sees what the request changed (seq_cst on both
	 * sides: the epoch store before the pass's loads, the request's stores before this load) */
	for (e = 0; e < engines && e < IAU2_GLUE_ENGINES; e++) {
		v = __atomic_load_n(&g->busy[e].epoch, __ATOMIC_SEQ_CST);
		while ((v & 1) && __atomic_load_n(&g->busy[e].epoch, __ATOMIC_ACQUIRE) == v) {
			if (iau2_glue_wait(g, t0, &warned)) {
				return -ETIMEDOUT;
			}
		}
	}
	return r->rc;
}

int
iau2_glue_call_inst(struct iau2_glue *const *g, unsigned m, struct iau2_glue_req *r, unsigned engines)
{
	unsigned i;
	int n = 0, rc;

	if (r->kind != IAU2_GR_DROP) {
		return iau2_glue_call(g[r->drive % m], r, engines);
	}
	for (i = 0; i < m; i++) {	/* every instance: a core of any of them may have its rings in the range */
		if ((rc = iau2_glue_call(g[i], r, engines)) < 0) {
			return rc;
		}
		n += rc;
	}
	r->rc = n;
	return n;
}

int
iau2_glue_list_inst(struct iau2_glue *const *g, unsigned m, unsigned slot, uint64_t drives, unsigned *drive)
{
	const struct iau2 *a;
	unsigned i, d;

	for (i = 0; i < m; i++) {
		a = &g[i]->a;
		if (slot >= a->cfg.slots || !__atomic_load_n(&a->sl[slot].in_use, __ATOMIC_ACQUIRE)) {
			continue;
		}
		d = a->sl[slot].ret.drive;
		if (d < a->cfg.drives && d % m == i && (drives >> d & 1) &&
		    __atomic_load_n(&a->drive[d].attached, __ATOMIC_ACQUIRE) &&
		    __atomic_load_n(&a->drive[d].gate, __ATOMIC_SEQ_CST) != IAU2_GATE_DOWN) {
			*drive = d;
			return (int)i;
		}
	}
	return -1;
}

int
iau2_glue_submit_pass(struct iau2_glue *g, uint64_t now_ns)
{
	struct iau2 *a = &g->a;
	unsigned c, d, q, nd, r = g->rr;
	uint32_t prev, m;
	int work = 0, t;

	work |= iau2_glue_serve(g);
	if (now_ns - g->scan_last >= g->scan_ns) {
		g->scan_last = now_ns;
		work |= iau2_glue_scan(g);
	}
	work |= iau2_requeue_poll(a) > 0;
	/* round robin over the cores not free: the start moves by one core each pass */
	for (m = r == 0 ? g->live : g->live >> r | g->live << (IAU2_REG_MAX_CORES - r); m != 0; m &= m - 1) {
		c = (r + (unsigned)__builtin_ctz(m)) % IAU2_REG_MAX_CORES;
		if (g->core[c].state == IAU2_GC_ACTIVE) {
			work |= iau2_glue_fetch(g, c);
		} else if (g->core[c].state == IAU2_GC_DROPPED) {
			static const struct iau2_desc detach = { .w0 = IAU2_OP_DETACH };
			struct iau2_rec out[2];

			if (iau2_admit(a, c, &detach, out) == IAU2_A_CONTROL) {	/* else the control queue is full */
				g->core[c].state = IAU2_GC_DETACHING;
				g->core[c].detach_ctl = a->submit.ctl_pushed;
				work = 1;
			}
		} else if (g->core[c].state == IAU2_GC_DETACHING &&
			   (int32_t)(__atomic_load_n(&a->finish.ctl_taken, __ATOMIC_ACQUIRE) - g->core[c].detach_ctl) >= 0) {
			iau2_glue_detached(g, c);
			work = 1;
		}
	}
	g->rr = (g->rr + 1) % IAU2_REG_MAX_CORES;
	nd = __atomic_load_n(&a->drives_hi, __ATOMIC_ACQUIRE);	/* past the highest attached drive: none */
	for (d = g->inst; d < nd; d += g->ninst) {
		for (q = d * a->cfg.queues_per_drive; a->drive[d].attached && q < d * a->cfg.queues_per_drive +
		     a->drive[d].cfg.queues; q++) {
			prev = a->submit.announced[q];
			if ((t = iau2_announce(a, q)) >= 0) {
				g->sub.cmds += a->submit.announced[q] - prev;
				if (g->h.sq_tail != NULL) {
					g->h.sq_tail(g->h.ctx, q, (unsigned)t);
				}
				work = 1;
			}
		}
	}
	return work;
}

/* The watchdog (Task 14c; it swept IAU2_GLUE_BUDGET slots after every record line, far more than once per tick): a
 * sweep call every wd_period ns, and after every pass and line send while its last call stopped at a full staging
 * line (the reservation it made is used only when it runs between line sends); the tick is stored when it moves. */
static int
iau2_glue_watchdog(struct iau2_glue *g, uint64_t now)
{
	struct iau2 *a = &g->a;
	int got;

	if (a->cfg.tick_ns == 0 || (!g->cpl.wd_pending && now < g->cpl.wd_due && now < g->cpl.wd_tick)) {
		return 0;
	}
	g->cpl.wd_tick = (now / a->cfg.tick_ns + 1) * a->cfg.tick_ns;
	if (!g->cpl.wd_pending && now < g->cpl.wd_due) {
		return iau2_watchdog(a, now, 0);	/* the tick only */
	}
	got = iau2_watchdog(a, now, IAU2_GLUE_BUDGET);
	g->cpl.wd_pending = a->finish.wd_stopped;
	g->cpl.wd_due = now + g->cpl.wd_period;
	return got;
}

/* CLDEMOTE (NP 0F 1C /0) of the line at p: a hint, executed as a NOP by CPUs without it (CPUID.7.0:ECX[25]) */
static inline void
iau2_cldemote(const void *p)
{
	__asm__ volatile("cldemote (%0)" : : "r"(p) : "memory");	/* memory: after the line's stores */
}

/* Send core c's record line if one is due (the record writer); nonzero when one was. The ring pointer is read after
 * the line was due: whatever made it due was published after the registration that set it. */
static int
iau2_glue_line(struct iau2_glue *g, unsigned c, uint64_t now)
{
	uint8_t line[64] __attribute__((aligned(64))), *rec;
	unsigned i;
	int idx = iau2_line_ready(&g->a, c, now, line);

	if (idx < 0) {
		return 0;
	}
	rec = __atomic_load_n(&g->core[c].rec, __ATOMIC_SEQ_CST);	/* NULL once dropped: the line is lost */
	if (rec != NULL) {
		if (g->h.line != NULL) {
			g->h.line(g->h.ctx, c, line);
		}
		iau2_line_store(rec + (size_t)idx * 64, line);
		if (g->cldemote) {
			iau2_cldemote(rec + (size_t)idx * 64);
		}
		g->wr.lines++;
		for (i = 0; i < 4; i++) {	/* records with a callback: not the FETCHED count, an exception once */
			if (line[16 * i + 15] & IAU2_RF_VALID) {
				g->wr.records += !(line[16 * i + 15] & IAU2_RF_FETCHED);
				i += (line[16 * i + 15] & IAU2_RF_EXC) != 0;
			}
		}
	}
	return 1;
}

/* 2 roles: a line, then the watchdog and control polls (the model's one-line staging reservation guarantees their
 * progress only when they run between line sends; with 3 roles the queue's last positions do). */
static int
iau2_glue_send(struct iau2_glue *g, unsigned c, uint64_t now)
{
	if (!iau2_glue_line(g, c, now)) {
		return 0;
	}
	iau2_control_poll(&g->a, now, IAU2_GLUE_BUDGET);
	iau2_glue_watchdog(g, now);
	return 1;
}

/* The full staging lines (the finisher stops at one): sent. Nonzero when one was. */
static int
iau2_glue_send_full(struct iau2_glue *g, uint32_t mask, uint64_t now)
{
	int sent = 0;
	unsigned c;

	for (c = 0; mask != 0; c++, mask >>= 1) {
		if ((mask & 1) && g->a.stage[c].n == 4) {
			sent |= iau2_glue_send(g, c, now);
		}
	}
	return sent;
}

int
iau2_glue_complete_pass(struct iau2_glue *g, uint64_t now_ns)
{
	struct iau2 *a = &g->a;
	/* 2 roles: this pass also sends the record lines; 3 roles: the finisher's records go to the writer's queues */
	uint32_t mask = a->cfg.r_thread ? 0 : __atomic_load_n(&g->active, __ATOMIC_ACQUIRE), m;
	unsigned d, q, c, nd = __atomic_load_n(&a->drives_hi, __ATOMIC_ACQUIRE);
	int work, n, h;

	work = iau2_control_poll(a, now_ns, IAU2_GLUE_BUDGET) != 0;
	work |= iau2_glue_watchdog(g, now_ns) > 0;
	/* every queue's next completions' slot lines first: a poll takes 2 or 3 per queue, too few to overlap alone */
	for (d = g->inst; d < nd; d += g->ninst) {
		for (q = d * a->cfg.queues_per_drive; __atomic_load_n(&a->drive[d].attached, __ATOMIC_ACQUIRE) &&
		     q < (d + 1) * a->cfg.queues_per_drive; q++) {
			iau2_finish_prefetch(a, q, 8);
		}
	}
	for (d = g->inst; d < nd; d += g->ninst) {
		/* the target's queues: no CQ head doorbell while one is gone or not yet reset (seq_cst: a DOWN request) */
		uint8_t gate = __atomic_load_n(&a->drive[d].gate, __ATOMIC_SEQ_CST);

		/* acquire: attached by the submit pass (a request) while this pass runs */
		for (q = d * a->cfg.queues_per_drive; __atomic_load_n(&a->drive[d].attached, __ATOMIC_ACQUIRE) &&
		     q < d * a->cfg.queues_per_drive + a->drive[d].cfg.queues; q++) {
			for (;;) {
				n = iau2_finish_poll(a, q, now_ns);
				g->cpl.cpls += (uint64_t)n;
				work |= n > 0;
				if (!iau2_glue_send_full(g, mask, now_ns)) {
					break;	/* else the poll may have stopped at a full line: poll again (3 roles: a full
						   queue, the next pass polls again) */
				}
				work = 1;
			}
			if ((gate == IAU2_GATE_NONE || gate == IAU2_GATE_RUN) && (h = iau2_cq_doorbell(a, q)) >= 0) {
				if (g->h.cq_head != NULL) {
					g->h.cq_head(g->h.ctx, q, (unsigned)h);
				}
				iau2_cq_doorbell_done(a, q);
				work = 1;
			}
		}
	}
	for (c = 0, m = mask; m != 0; c++, m >>= 1) {
		for (n = 0; (m & 1) && n < IAU2_GLUE_SEND_MAX && iau2_glue_send(g, c, now_ns); n++) {
			work = 1;
		}
	}
	return work;
}

int
iau2_glue_write_pass(struct iau2_glue *g, uint64_t now_ns)
{
	uint32_t m = __atomic_load_n(&g->active, __ATOMIC_ACQUIRE), t;
	unsigned c, n;
	int work = 0;

	for (c = 0; m != 0; c++, m >>= 1) {
		if (!(m & 1)) {
			continue;
		}
		t = g->a.fq_taken[c];	/* this pass is its only writer */
		for (n = 0; n < IAU2_GLUE_SEND_MAX && iau2_glue_line(g, c, now_ns); n++) {
			work = 1;
		}
		work |= g->a.fq_taken[c] != t;	/* records staged, the line not due yet */
	}
	return work;
}

int
iau2_glue_run(struct iau2_glue *g, unsigned e, unsigned passes)
{
	struct iau2_glue_busy *b = &g->busy[e];
	uint64_t t0, t1;
	int work = 0;

	__atomic_store_n(&b->epoch, b->epoch + 1, __ATOMIC_SEQ_CST);	/* in a pass: before any of its loads */
	t0 = g->h.now_ns(g->h.ctx);
	if (passes & IAU2_GLUE_SUBMIT) {
		work |= iau2_glue_submit_pass(g, t0);
	}
	if (passes & IAU2_GLUE_COMPLETE) {
		work |= iau2_glue_complete_pass(g, t0);
	}
	if (passes & IAU2_GLUE_WRITE) {
		work |= iau2_glue_write_pass(g, t0);
	}
	__atomic_store_n(&b->epoch, b->epoch + 1, __ATOMIC_RELEASE);
	t1 = g->h.now_ns(g->h.ctx);
	if (b->passes++ == 0) {
		b->start = t0;
	}
	b->end = t1;
	if (work) {
		b->busy += t1 - t0;
		b->work_passes++;
	} else if (t1 - t0 < b->empty_min) {
		b->empty_min = t1 - t0;
	}
	return work;
}

double
iau2_glue_busy(const struct iau2_glue *g, unsigned e)
{
	const struct iau2_glue_busy *b = &g->busy[e];

	return b->end > b->start ? (double)b->busy / (double)(b->end - b->start) : 0.0;
}

double
iau2_glue_wbusy(const struct iau2_glue *g, unsigned e)
{
	const struct iau2_glue_busy *b = &g->busy[e];
	uint64_t idle = b->empty_min == UINT64_MAX ? 0 : b->work_passes * b->empty_min;

	return b->end > b->start && b->busy > idle ? (double)(b->busy - idle) / (double)(b->end - b->start) : 0.0;
}

int
iau2_glue_evidence(const struct iau2_glue *g, unsigned engines, char *buf, size_t len)
{
	return iau2_glue_evidence_all(&g, 1, engines, buf, len);
}

int
iau2_glue_evidence_all(const struct iau2_glue *const *g, unsigned m, unsigned engines, char *buf, size_t len)
{
	uint64_t s[8] = { 0 };
	uint32_t dropped = 0, quarantined = 0;
	double busy = 0, x;
	unsigned i, e;
	int n;

	for (i = 0; i < m; i++) {
		for (e = 0; e < engines && e < IAU2_GLUE_ENGINES; e++) {
			x = iau2_glue_busy(g[i], e);
			busy = x > busy ? x : busy;
		}
		s[0] += g[i]->sub.fetched_lines;
		s[1] += g[i]->sub.admitted;
		s[2] += g[i]->sub.busy_recs;
		s[3] += g[i]->sub.bad;
		s[4] += g[i]->sub.cmds;
		s[5] += g[i]->cpl.cpls;
		s[6] += g[i]->wr.records;
		s[7] += g[i]->wr.lines;
		dropped += g[i]->a.finish.dropped;
		quarantined += g[i]->a.finish.quarantined;
	}
	n = snprintf(buf, len, "IAU2_ENGINE engines=%u roles=%u busy=%.3f fetched_lines=%" PRIu64 " admitted=%" PRIu64
		     " busy_recs=%" PRIu64 " bad=%" PRIu64 " cmds=%" PRIu64 " cpls=%" PRIu64 " dropped=%" PRIu32
		     " records=%" PRIu64 " lines=%" PRIu64 " quarantined=%" PRIu32, m * engines,
		     m != 0 && g[0]->a.cfg.r_thread ? 3u : 2u, busy, s[0], s[1], s[2], s[3], s[4], s[5], dropped, s[6], s[7],
		     quarantined);
	for (i = 0; i < m && n >= 0; i++) {
		for (e = 0; e < engines && e < IAU2_GLUE_ENGINES && n >= 0; e++) {
			n += snprintf(buf + ((size_t)n < len ? (size_t)n : len), (size_t)n < len ? len - (size_t)n : 0,
				      " wbusy%u=%.3f", i * engines + e, iau2_glue_wbusy(g[i], e));
		}
	}
	if (n >= 0 && m > 1) {	/* m = 1: the line as before instances (check_l reads no key as 1) */
		n += snprintf(buf + ((size_t)n < len ? (size_t)n : len), (size_t)n < len ? len - (size_t)n : 0,
			      " instances=%u", m);
	}
	return n;
}

uint32_t
iau2_drive_xfer_len(const struct spdk_nvme_cmd *c, uint32_t block_size)
{
	uint64_t n;

	switch (c->opc) {
	case SPDK_NVME_OPC_READ:
	case SPDK_NVME_OPC_WRITE:
	case SPDK_NVME_OPC_COMPARE:
		n = ((uint64_t)(c->cdw12 & 0xFFFFu) + 1) * block_size;
		return n > UINT32_MAX ? UINT32_MAX : (uint32_t)n;	/* beyond any list: refused as unreadable */
	case SPDK_NVME_OPC_DATASET_MANAGEMENT:
		return ((c->cdw10 & 0xFFu) + 1) * (uint32_t)sizeof(struct spdk_nvme_dsm_range);
	default:
		return 0;
	}
}

/* n 8-byte entries of the PRP list at addr: inside the IAU2 page-list region read from the model (into buf), the IAU's
 * queues are no list, elsewhere host memory; NULL when the drive cannot read them. */
static const uint64_t *
iau2_dptr_list(struct iau2_dptr_io *io, uint64_t addr, unsigned n, uint64_t buf[512])
{
	uint32_t slot, entry;

	io->list_reads++;
	switch (iau2_win_decode(addr, &slot, &entry)) {
	case IAU2_WR_LIST:
		return iau2_drive_read_list(io->a, io->drive, slot, entry, n, buf) == 0 ? buf : NULL;
	case IAU2_WR_NONE:
		return io->host != NULL ? io->host(io->ctx, addr, (size_t)n * 8) : NULL;
	default:
		return NULL;
	}
}

static uint16_t
iau2_dptr_prp(struct iau2_dptr_io *io, const struct spdk_nvme_cmd *c, uint64_t len)
{
	uint64_t prp1 = c->dptr.prp.prp1, lp = c->dptr.prp.prp2, first = IAU2_PG - (prp1 & (IAU2_PG - 1)), buf[512];
	uint64_t pages, m, cnt, i, k, v = 0;
	const uint64_t *e;

	if (prp1 & 3) {
		return SPDK_NVME_SC_INVALID_PRP_OFFSET;
	}
	if (prp1 == 0) {
		return SPDK_NVME_SC_DATA_TRANSFER_ERROR;
	}
	if (len <= first) {
		return 0;	/* PRP2 not used */
	}
	len -= first;
	if (len <= IAU2_PG) {	/* PRP2 is the second page */
		return lp & (IAU2_PG - 1) ? SPDK_NVME_SC_INVALID_PRP_OFFSET : lp == 0 ? SPDK_NVME_SC_DATA_TRANSFER_ERROR : 0;
	}
	pages = (len + IAU2_PG - 1) / IAU2_PG;	/* the pages the list names */
	for (k = 0; k < 512; k++) {
		if (lp & 7) {
			return SPDK_NVME_SC_INVALID_PRP_OFFSET;
		}
		m = (IAU2_PG - (lp & (IAU2_PG - 1))) / 8;	/* entries left in this list page */
		cnt = pages <= m ? pages : m;			/* a full list page's last entry chains to the next */
		if ((e = iau2_dptr_list(io, lp, (unsigned)cnt, buf)) == NULL) {
			return SPDK_NVME_SC_DATA_TRANSFER_ERROR;
		}
		for (i = 0; i < cnt; i++) {	/* the chain entry too: a list page is page-aligned */
			v = e[i];	/* read once: host memory may change under the check */
			if (v == 0) {
				return SPDK_NVME_SC_DATA_TRANSFER_ERROR;
			}
			if (v & (IAU2_PG - 1)) {
				return SPDK_NVME_SC_INVALID_PRP_OFFSET;
			}
		}
		if (pages <= m) {
			return 0;
		}
		pages -= m - 1;
		lp = v;	/* e[m - 1], as checked */
	}
	return SPDK_NVME_SC_DATA_TRANSFER_ERROR;
}

static uint16_t
iau2_dptr_sgl(struct iau2_dptr_io *io, const struct spdk_nvme_cmd *c, uint64_t len)
{
	/* every descriptor copied once: a segment is host memory, which may change under the check */
	struct spdk_nvme_sgl_descriptor d = c->dptr.sgl1, e;
	const struct spdk_nvme_sgl_descriptor *seg;
	uint32_t slot, entry;
	uint64_t total = 0;
	unsigned k, n, i, last;

	if (d.generic.type == SPDK_NVME_SGL_TYPE_DATA_BLOCK) {
		return d.unkeyed.length == len ? 0 : SPDK_NVME_SC_DATA_SGL_LENGTH_INVALID;
	}
	for (k = 0;; k++) {
		if (d.generic.type != SPDK_NVME_SGL_TYPE_SEGMENT && d.generic.type != SPDK_NVME_SGL_TYPE_LAST_SEGMENT) {
			return SPDK_NVME_SC_SGL_DESCRIPTOR_TYPE_INVALID;
		}
		if (d.unkeyed.length == 0 || d.unkeyed.length % sizeof(d) != 0) {
			return SPDK_NVME_SC_INVALID_SGL_SEG_DESCRIPTOR;
		}
		if (k == 16) {
			return SPDK_NVME_SC_DATA_TRANSFER_ERROR;
		}
		n = d.unkeyed.length / sizeof(d);
		last = d.generic.type == SPDK_NVME_SGL_TYPE_LAST_SEGMENT;
		io->list_reads++;
		if (iau2_win_decode(d.address, &slot, &entry) != IAU2_WR_NONE || io->host == NULL ||
		    (seg = io->host(io->ctx, d.address, d.unkeyed.length)) == NULL) {
			return SPDK_NVME_SC_DATA_TRANSFER_ERROR;
		}
		for (i = 0; i < n; i++) {
			e = seg[i];
			if (e.generic.type == SPDK_NVME_SGL_TYPE_DATA_BLOCK) {
				total += e.unkeyed.length;
			} else if (i + 1 == n && (e.generic.type == SPDK_NVME_SGL_TYPE_SEGMENT ||
						  e.generic.type == SPDK_NVME_SGL_TYPE_LAST_SEGMENT)) {
				if (last) {
					return SPDK_NVME_SC_INVALID_SGL_SEG_DESCRIPTOR;
				}
				break;
			} else {
				return SPDK_NVME_SC_SGL_DESCRIPTOR_TYPE_INVALID;
			}
		}
		if (i == n) {
			return total == len ? 0 : SPDK_NVME_SC_DATA_SGL_LENGTH_INVALID;
		}
		d = e;	/* the next segment */
	}
}

uint16_t
iau2_drive_check_dptr(struct iau2_dptr_io *io, const struct spdk_nvme_cmd *c, uint32_t len)
{
	uint16_t sc;

	if (len == 0) {
		return 0;
	}
	sc = c->psdt == SPDK_NVME_PSDT_PRP ? iau2_dptr_prp(io, c, len) :
	     c->psdt == SPDK_NVME_PSDT_SGL_MPTR_CONTIG || c->psdt == SPDK_NVME_PSDT_SGL_MPTR_SGL ? iau2_dptr_sgl(io, c, len) :
	     SPDK_NVME_SC_INVALID_FIELD;
	io->list_bad += sc != 0;
	return sc;
}

const char *
iau2_face_check(const struct iau2_face_conn *c, uint32_t *q, struct iau2_drive_cfg *dc)
{
	enum iau2_win_region r;
	uint32_t cq_q, pos, pages;

	if ((r = iau2_win_decode(c->sq_addr, q, &pos)) != IAU2_WR_SQ) {
		*q = IAU2_NONE;
		return r != IAU2_WR_NONE ? "not a submission queue address of the IAU2 window" :
		       iau2_win_decode(c->cq_addr, &cq_q, &pos) == IAU2_WR_NONE ? NULL :
		       "its CQ is inside the IAU2 window, which serves only the SQ of the same window queue";
	}
	if (pos != 0 || iau2_win_decode(c->cq_addr, &cq_q, &pos) != IAU2_WR_CQ || cq_q != *q || pos != 0) {
		return "its CQ is not the same window queue's";
	}
	if (c->sq_size != IAU2_QUEUE_POSITIONS || c->cq_size != IAU2_QUEUE_POSITIONS) {
		return "not 512 positions";
	}
	if (c->cq_ien) {
		return "its CQ has interrupts on (IAU2 queues run without)";
	}
	if (c->cq_ref != 1) {
		return "its CQ is shared with another SQ";
	}
	if (c->cq_shared) {
		return "another CQ of the controller maps the same window CQ";
	}
	if (c->sq_head != 0 || c->cq_tail != 0 || c->cq_head != 0 || c->cq_outstanding != 0) {
		return "not freshly created (positions restart at 0 only for a new queue)";
	}
	if (!c->fast_path) {
		return "no fast path (the drive's timing model)";
	}
	if (c->block_size == 0 || c->max_io < IAU2_PG) {
		return "no namespace or no transfer size";
	}
	pages = c->max_io / IAU2_PG;
	pages = 1u << (31 - __builtin_clz(pages));	/* MDTS as the controller reports it (nvmf ctrlr.c) */
	dc->block_size = c->block_size;
	dc->max_blocks = (uint32_t)((uint64_t)pages * IAU2_PG / c->block_size > 65536 ? 65536 :
				    (uint64_t)pages * IAU2_PG / c->block_size);
	dc->queues = IAU2_QUEUES_PER_DRIVE;
	return dc->max_blocks == 0 ? "transfer limit below one block" : NULL;
}

int
iau2_face_fetch(struct iau2_face *f, uint32_t tail, struct spdk_nvme_cmd *sq)
{
	struct spdk_nvme_cmd *cmd;
	uint32_t n;
	int got, work = 0, rc = 0;

	if (f->stalled) {
		return 0;
	}
	if (tail >= f->size) {
		f->stalled = 1;
		return -EINVAL;
	}
	while (f->bad_sc == 0) {
		if (f->checked != f->fetched) {
			cmd = &sq[f->checked];
			f->bad_sc = iau2_drive_check_dptr(&f->io, cmd, iau2_drive_xfer_len(cmd, f->block_size));
			f->checked = f->bad_sc != 0 ? f->checked : f->checked + 1 == f->size ? 0 : f->checked + 1;
			work = 1;
			continue;
		}
		if (f->fetched == tail || f->stalled) {
			break;
		}
		n = tail > f->fetched ? tail - f->fetched : f->size - f->fetched;	/* to the doorbell or the queue end */
		got = iau2_drive_read_sq(f->io.a, f->q, f->fetched, n, &sq[f->fetched]);
		if (got > 0) {
			f->cmds += (uint64_t)got;
			f->fetched = (f->fetched + (uint32_t)got) % f->size;
			work = 1;
		}
		if (got != (int)n) {	/* stops after checking what was read: those go on to the decode */
			f->stalled = 1;
			rc = -EIO;
		}
	}
	return rc != 0 ? rc : work;
}

uint16_t
iau2_face_bad(const struct iau2_face *f, uint32_t head)
{
	return head == f->checked ? f->bad_sc : 0;
}

void
iau2_face_skip(struct iau2_face *f)
{
	f->checked = f->checked + 1 == f->size ? 0 : f->checked + 1;
	f->bad_sc = 0;
}

int
iau2_face_forward(struct iau2_face *f, const struct spdk_nvme_cpl *ring, uint32_t tail)
{
	int n = 0;

	for (; f->fwd != tail; f->fwd = f->fwd + 1 == f->size ? 0 : f->fwd + 1) {
		if (ring[f->fwd].sqid != f->sqid) {	/* spec 3e: a drive reaches only its own queues */
			f->foreign++;
			continue;
		}
		iau2_drive_write_cpl(f->io.a, f->q, &ring[f->fwd]);
		n++;
	}
	return n;
}
