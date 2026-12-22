/* SPDX-License-Identifier: BSD-3-Clause
 * IAU2 timing stand-in threads (plan 2026-12-02 Task 5); the rules are in vfio_user_iau2_ts.h. */
#include <errno.h>
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "vfio_user_iau2_ts.h"
#include "vfio_user_text_pad.h"

VU_TEXT_PAD64();	/* in libspdk_nvmf: the objects linked after this one keep their 64 B phase */

#define TSG_OP_FOREIGN 0x7F	/* a descriptor's op rewritten: its drive is another core's or not added (unsupported) */
#define TSG_REQ_WAIT_S 10	/* a drop request unanswered this long: -ETIMEDOUT */

static void tlog(struct iau2tsg *g, int err, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

static void
tlog(struct iau2tsg *g, int err, const char *fmt, ...)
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
tblk(const struct iau2tsg *g, unsigned p, unsigned n)
{
	return g->page[p].base + (IAU2_REG_BASE - IAU2_BAR0_PAGE_OFFSET) + n * IAU2_REG_STRIDE;
}

static inline uint64_t
trd64(volatile uint8_t *p)
{
	return __atomic_load_n((volatile uint64_t *)p, __ATOMIC_ACQUIRE);
}

static inline void
tpause(void)
{
#if defined(__x86_64__) || defined(__i386__)
	__builtin_ia32_pause();
#endif
}

/* io: the pass moved an IO (implies work) */
static inline void
tbusy(struct iau2tsg_busy *b, uint64_t t0, uint64_t t1, int work, int io)
{
	if (b->passes++ == 0) {
		b->start = t0;
	}
	if (io && b->wpasses++ == 0) {
		b->w0 = t0;
		b->wb0 = b->busy;
	}
	b->end = t1;
	if (work) {
		b->busy += t1 - t0;
	}
	if (io) {
		b->w1 = t1;
		b->wb1 = b->busy;
	}
}

double
iau2tsg_busy(const struct iau2tsg_busy *b)
{
	return b->end > b->start ? (double)b->busy / (double)(b->end - b->start) : 0.0;
}

static double
twbusy(const struct iau2tsg_busy *b)
{
	return b->w1 > b->w0 ? (double)(b->wb1 - b->wb0) / (double)(b->w1 - b->w0) : 0.0;
}

/* t_db: the clock read after the doorbell load that saw a new value; LFENCE first, else RDTSC may execute before that
 * load completes (Intel SDM Vol. 2B, RDTSC: "it can execute LFENCE immediately before RDTSC") */
static inline uint64_t
tstamp(struct iau2tsg *g)
{
#if defined(__x86_64__) || defined(__i386__)
	__builtin_ia32_lfence();
#endif
	return g->h.now(g->h.ctx);
}

int
iau2tsg_init(struct iau2tsg *g, const struct iau2ts_cfg *c, const struct iau2tsg_hooks *h, const struct vu_dma_cfg *dc,
	     const char *wqs, uint64_t scan_ticks)
{
	uint64_t now;
	unsigned i;
	int rc;

	if (g->t.live) {
		return -EBUSY;
	}
	if (h == NULL || h->now == NULL || dc == NULL || (unsigned)dc->kind > VU_DMA_DSA ||
	    (dc->kind == VU_DMA_DSA && (!vu_dma_wqs_ok(wqs, 256) || strlen(wqs) >= sizeof(g->wqs)))) {
		return -EINVAL;
	}
	memset(g, 0, sizeof(*g));
	if ((rc = iau2ts_init(&g->t, c)) != 0) {
		return rc;
	}
	g->h = *h;
	g->scan_ticks = scan_ticks;
	g->dcfg = *dc;
	g->dcfg.wq_path = NULL;
	g->dcfg.flush_min = dc->flush_min ? dc->flush_min : 1;	/* 1: every pass */
	g->flush_ticks = (uint64_t)dc->flush_ns * c->hz / 1000000000ull;
	snprintf(g->wqs, sizeof(g->wqs), "%s", wqs != NULL ? wqs : "");
	g->ns_per_tick = 1e9 / (double)c->hz;
	now = h->now(h->ctx);
	for (i = 0; i < c->k; i++) {
		g->s[i].scan_last = now - scan_ticks;	/* the first pass scans */
	}
	return 0;
}

void
iau2tsg_stop(struct iau2tsg *g)
{
	unsigned i;

	for (i = 0; i < IAU2TS_MAX_CORES; i++) {
		if (g->f[i].d != NULL) {
			vu_dma_close(g->f[i].d);	/* idempotent: a closed instance has no region */
		}
		g->f[i].open = 0;	/* no pass and no drop uses it again; its counters stay (evidence) */
	}
}

void
iau2tsg_fini(struct iau2tsg *g)
{
	unsigned i;

	iau2tsg_stop(g);
	for (i = 0; i < IAU2TS_MAX_CORES; i++) {
		iau2ts_f_fini(&g->f[i].w);
		free(g->f[i].d);
		g->f[i].d = NULL;
		g->f[i].open = 0;
	}
	iau2ts_fini(&g->t);
}

int
iau2tsg_add_page(struct iau2tsg *g, volatile void *page, void *page_ctx)
{
	uint32_t n = atomic_load_explicit(&g->n_pages, memory_order_relaxed);

	if (n == IAU2TSG_MAX_PAGES) {
		return -ENOSPC;
	}
	g->page[n].base = page;
	g->page[n].ctx = page_ctx;
	atomic_store_explicit(&g->n_pages, n + 1, memory_order_release);
	return (int)n;
}

int
iau2tsg_drive_add(struct iau2tsg *g, unsigned d, uint32_t channels, uint64_t svc_ticks, uint64_t lmin_ticks)
{
	if (d >= IAU2TS_MAX_DRIVES || channels < 1 || channels > IAU2TS_MAX_CHANNELS) {
		return -EINVAL;
	}
	if (atomic_load_explicit(&g->dv_ok[d], memory_order_acquire)) {
		return g->dv[d].channels == channels && g->dv[d].svc == svc_ticks && g->dv[d].lmin == lmin_ticks ? 0 : -EEXIST;
	}
	g->dv[d].channels = channels;
	g->dv[d].svc = svc_ticks;
	g->dv[d].lmin = lmin_ticks;
	atomic_store_explicit(&g->dv_ok[d], 1, memory_order_release);
	return 0;
}

int
iau2tsg_f_start(struct iau2tsg *g, unsigned i)
{
	struct iau2tsg_f *f = &g->f[i < IAU2TS_MAX_CORES ? i : 0];
	struct vu_dma_cfg dc = g->dcfg;
	const char *p;
	char wq[256] = "";
	unsigned n = 1, j;
	int rc;

	if (i >= g->t.cfg.k || f->d != NULL) {
		return -EINVAL;
	}
	if (dc.kind == VU_DMA_DSA) {	/* entry i mod n of the work queue list */
		for (p = g->wqs; *p != '\0'; p++) {
			n += *p == ',';
		}
		for (p = g->wqs, j = 0; j < i % n; j++) {
			p += strcspn(p, ",") + 1;
		}
		snprintf(wq, sizeof(wq), "%.*s", (int)strcspn(p, ","), p);
		dc.wq_path = wq;
	}
	f->d = aligned_alloc(_Alignof(struct vu_dma), sizeof(*f->d));
	rc = f->d == NULL ? -ENOMEM : vu_dma_open(f->d, &dc);
	if (rc == 0 && (rc = iau2ts_f_init(&f->w, &g->t, IAU2TSG_WHEEL, g->h.now(g->h.ctx))) != 0) {
		vu_dma_close(f->d);
	}
	if (rc != 0) {
		free(f->d);
		f->d = NULL;
		tlog(g, 1, "IAU2TS: F%u: the delivery backend or the wheel does not open (%d, wq '%s'); core %u is not served",
		     i, rc, wq, i);
		atomic_store_explicit(&g->x[i].f_state, 2, memory_order_release);
		return rc;
	}
	f->open = 1;
	atomic_store_explicit(&g->x[i].f_state, 1, memory_order_release);
	return 0;
}

/* ---- S ---- */

/* Block i of page p turned registered: check it, map the rings, or refuse it (never mapped). */
static void
s_register(struct iau2tsg *g, unsigned i, unsigned p)
{
	struct iau2tsg_s *s = &g->s[i];
	volatile uint8_t *b = tblk(g, p, i);
	uint64_t da = *(volatile uint64_t *)(b + IAU2_REG_DESC_ADDR), ra = *(volatile uint64_t *)(b + IAU2_REG_REC_ADDR);
	uint32_t dl = *(volatile uint32_t *)(b + IAU2_REG_DESC_LINES), rl = *(volatile uint32_t *)(b + IAU2_REG_REC_LINES);
	uint32_t id = *(volatile uint32_t *)(b + IAU2_REG_CORE_ID);
	uint32_t fs = atomic_load_explicit(&g->x[i].f_state, memory_order_acquire);
	const char *why = NULL;
	void *d = NULL, *r = NULL;

	if (s->state == IAU2TSG_DONE) {
		s->unsupported++;
		tlog(g, 1, "IAU2TS: core %u registers again (page %u): the stand-in serves one registration per core and "
		     "target run; refused", i, p);
		return;
	}
	if (id != i) {
		why = "core id is not its block's";
	} else if (dl != IAU2_DESC_LINES || rl != IAU2_REC_LINES) {
		why = "ring sizes are not the model's";
	} else if (da == 0 || ra == 0 || ((da | ra) & 63)) {
		why = "ring address zero or not 64-byte aligned";
	} else if (s->state != IAU2TSG_FREE) {
		why = "core already registered";
	} else if (fs == 0) {
		s->seen &= ~(1ull << p);	/* F not started yet: the next scan */
		return;
	} else if (fs != 1) {
		why = "its F thread's delivery backend did not open";
	} else if (g->h.map == NULL || (d = g->h.map(g->h.ctx, g->page[p].ctx, da, (size_t)dl * 64, 0)) == NULL ||
		   d == IAU2TSG_MAP_AGAIN || (r = g->h.map(g->h.ctx, g->page[p].ctx, ra, (size_t)rl * 64, 1)) == NULL ||
		   r == IAU2TSG_MAP_AGAIN) {
		if (d == IAU2TSG_MAP_AGAIN || r == IAU2TSG_MAP_AGAIN) {
			s->seen &= ~(1ull << p);	/* not now: the next scan takes the block again */
			return;
		}
		why = "rings not mappable";
	}
	if (why != NULL) {
		s->refused++;
		tlog(g, 1, "IAU2TS: registration refused (%s): page %u block %u core id %" PRIu32 " desc %#" PRIx64 " x %"
		     PRIu32 " lines rec %#" PRIx64 " x %" PRIu32 " lines", why, p, i, id, da, dl, ra, rl);
		return;
	}
	s->reg = b;
	s->desc = d;
	s->rec = r;
	s->da = da;
	s->ra = ra;
	s->page = p;
	s->taken = s->cover = s->rd_h = s->rd_t = 0;	/* the doorbell counts from 0 at each registration */
	s->bad_db = 0;
	s->state = IAU2TSG_ACTIVE;
	atomic_store_explicit(&g->x[i].rec, (uint8_t *)r, memory_order_release);
	tlog(g, 0, "IAU2TS_REGISTER core=%u page=%u desc=%#" PRIx64 " rec=%#" PRIx64, i, p, da, ra);
}

static int
s_scan(struct iau2tsg *g, unsigned i)
{
	struct iau2tsg_s *s = &g->s[i];
	uint32_t np = atomic_load_explicit(&g->n_pages, memory_order_acquire), p, n;
	int work = 0;

	for (p = 0; p < np; p++) {
		if (trd64(tblk(g, p, i) + IAU2_REG_REGISTERED) == 0) {
			s->seen &= ~(1ull << p);
		} else if (!(s->seen >> p & 1)) {
			s->seen |= 1ull << p;
			s_register(g, i, p);
			work = 1;
		}
		for (n = g->t.cfg.k; i == 0 && n < IAU2_REG_MAX_CORES; n++) {	/* S_0: the blocks no S serves */
			if (trd64(tblk(g, p, n) + IAU2_REG_REGISTERED) == 0) {
				g->hi_seen[p] &= ~(1u << n);
			} else if (!(g->hi_seen[p] >> n & 1)) {
				g->hi_seen[p] |= 1u << n;
				s->refused++;
				tlog(g, 1, "IAU2TS: registration refused (core id %u is beyond the stand-in's %u cores, "
				     "IAU_ENGINE_CPUS / 2): page %u block %u", n, g->t.cfg.k, p, n);
				work = 1;
			}
		}
	}
	return work;
}

/* Each half naming a drive: the drive is claimed for core i at its first descriptor (and attached on this thread);
 * a drive of another core or not added gets an op take_line counts unsupported without reading that drive. */
static void
s_claim(struct iau2tsg *g, unsigned i, uint8_t line[64])
{
	uint8_t want = (uint8_t)(i + 1), c;
	unsigned h, op, d;
	uint64_t w0;

	for (h = 0; h < 2; h++) {
		memcpy(&w0, line + 32 * h, 8);
		op = w0 & 0xFF;
		if (op != IAU2_OP_READ && op != IAU2_OP_WRITE && op != IAU2_OP_FLUSH) {
			continue;
		}
		d = w0 >> 16 & 0x7F;
		c = atomic_load_explicit(&g->claim[d], memory_order_acquire);
		if (c == 0 && atomic_load_explicit(&g->dv_ok[d], memory_order_acquire) &&
		    atomic_compare_exchange_strong(&g->claim[d], &c, want)) {
			iau2ts_drive_attach(&g->t, d, i, g->dv[d].channels, g->dv[d].svc, g->dv[d].lmin);
			tlog(g, 0, "IAU2TS_CLAIM drive=%u core=%u channels=%" PRIu32 " svc_ticks=%" PRIu64 " lmin_ticks=%" PRIu64,
			     d, i, g->dv[d].channels, g->dv[d].svc, g->dv[d].lmin);
			c = want;
		}
		if (c != want) {
			w0 = (w0 & ~(uint64_t)0xFF) | TSG_OP_FOREIGN;
			memcpy(line + 32 * h, &w0, 8);
		}
	}
}

/* The first unsupported descriptor and the first would-be BUSY of core i, one ERRLOG each (the point fails on them) */
static void
s_logonce(struct iau2tsg *g, unsigned i, const uint8_t line[64], uint32_t j)
{
	struct iau2tsg_s *s = &g->s[i];
	uint64_t u = g->t.core[i].s.unsupported, wb = g->t.core[i].s.would_busy, w0, w1;

	if (u != 0 && !(s->logged & 1)) {
		s->logged |= 1;
		memcpy(&w0, line, 8);
		memcpy(&w1, line + 32, 8);
		tlog(g, 1, "IAU2TS_UNSUPPORTED core=%u count=%" PRIu64 " line=%" PRIu32 " op0=%#x drive0=%u op1=%#x drive1=%u: "
		     "the stand-in serves READ, WRITE, FLUSH to the core's own bound drives and DETACH (op %#x: a drive of another "
		     "core or never bound); no record for it, the point fails", i, u, j, (unsigned)(w0 & 0xFF),
		     (unsigned)(w0 >> 16 & 0x7F), (unsigned)(w1 & 0xFF), (unsigned)(w1 >> 16 & 0x7F), TSG_OP_FOREIGN);
	}
	if (wb != 0 && !(s->logged & 2)) {
		s->logged |= 2;
		tlog(g, 1, "IAU2TS_WOULD_BUSY core=%u count=%" PRIu64 " line=%" PRIu32 ": IAU2 would answer BUSY here (slots or "
		     "drive queue room), which the stand-in does not model; the point fails", i, wb, j);
	}
}

/* Spec 3a for core i: up to IAU2TSG_FETCH written lines, each taken with the tick of the doorbell reading that first
 * covered it; the IOs to F (a full handoff keeps them for the next pass, no line taken before they went). */
static int
s_fetch(struct iau2tsg *g, unsigned i)
{
	struct iau2tsg_s *s = &g->s[i];
	struct iau2ts *t = &g->t;
	uint8_t line[64] __attribute__((aligned(64)));
	struct iau2ts_io io[2];
	uint32_t db_lines, avail, n, m, j, k;
	uint64_t db;
	int work = 0;

	for (; s->ip < s->npend; s->ip++) {
		if (iau2ts_push(t, i, &s->pend[s->ip]) != 0) {
			return work;
		}
		work = 1;
	}
	s->npend = s->ip = 0;
	if (s->bad_db) {
		return work;
	}
	db = trd64(s->reg + IAU2_REG_DOORBELL);
	db_lines = (uint32_t)(db / 2);
	avail = db_lines - s->taken;
	if (avail > IAU2_DESC_LINES) {	/* backwards, or beyond the ring: nothing read past what the host reported */
		tlog(g, 1, "IAU2TS: core %u doorbell %" PRIu64 " (%" PRIu32 " lines) outside [taken, taken + %u] = [%" PRIu32
		     ", %" PRIu32 "]; core stalled", i, db, db_lines, IAU2_DESC_LINES, s->taken, s->taken + IAU2_DESC_LINES);
		s->bad_db = 1;
		return work;
	}
	if (db_lines != s->cover) {	/* this reading covers lines [cover, db_lines) first */
		s->rd_upto[s->rd_t % IAU2TSG_RD] = db_lines;
		s->rd_tick[s->rd_t % IAU2TSG_RD] = tstamp(g);
		s->rd_t++;
		s->cover = db_lines;
	}
	for (n = 1; n < IAU2TSG_FETCH && n < avail; n++) {	/* their misses overlap, as the C model's fetch */
		__builtin_prefetch(s->desc + (size_t)((s->taken + n) % IAU2_DESC_LINES) * 64);
	}
	for (n = 0; n < IAU2TSG_FETCH && n < avail;) {
		j = s->taken;
		while ((int32_t)(s->rd_upto[s->rd_h % IAU2TSG_RD] - j) <= 0) {
			s->rd_h++;
		}
		memcpy(line, s->desc + (size_t)(j % IAU2_DESC_LINES) * 64, 64);
		s_claim(g, i, line);
		m = iau2ts_take_line(t, i, line, s->rd_tick[s->rd_h % IAU2TSG_RD], io);
		if (__builtin_expect((t->core[i].s.unsupported != 0 && !(s->logged & 1)) ||
				     (t->core[i].s.would_busy != 0 && !(s->logged & 2)), 0)) {
			s_logonce(g, i, line, j);
		}
		s->taken = j + 1;
		n++;
		work = 1;
		for (k = 0; k < m; k++) {
			s->cap_waits += io[k].t_sq > io[k].t_req + t->fetch + t->l2;	/* the SQ doorbell waited for the rate */
			if (s->npend != 0 || iau2ts_push(t, i, &io[k]) != 0) {
				s->pend[s->npend++] = io[k];
			}
		}
		if (t->core[i].s.stopped) {	/* DETACH: no further descriptor; F writes what it holds, then REGISTERED 0 */
			s->state = IAU2TSG_DETACHING;
			break;
		}
		if (s->npend != 0) {
			break;
		}
	}
	if (n != 0) {
		iau2ts_publish_fetched(t, i);
	}
	return work;
}

static int
toverlap(uintptr_t va, size_t len, uint64_t lo, uint64_t hi)
{
	return va != 0 && lo < hi && va < hi && lo < va + len;	/* [lo, hi) */
}

/* A drop request on S_i: 1 when core i's rings were forgotten (F told through fdrop = seq). block: S_i's own pass may
 * store 0 in REGISTERED; a drop with no pass running (teardown, the page views going away) leaves the block alone,
 * as the model's glue does with its engines stopped. */
static int
s_drop(struct iau2tsg *g, unsigned i, void *ctx, uint64_t lo, uint64_t hi, uint32_t seq, int block)
{
	struct iau2tsg_s *s = &g->s[i];
	volatile uint8_t *b = s->reg;

	if ((s->state != IAU2TSG_ACTIVE && s->state != IAU2TSG_DETACHING) ||
	    !((ctx != NULL && g->page[s->page].ctx == ctx) ||
	      toverlap((uintptr_t)s->desc, (size_t)IAU2_DESC_LINES * 64, lo, hi) ||
	      toverlap((uintptr_t)s->rec, (size_t)IAU2_REC_LINES * 64, lo, hi))) {
		return 0;
	}
	if (block && *(volatile uint64_t *)(b + IAU2_REG_DESC_ADDR) == s->da && *(volatile uint64_t *)(b + IAU2_REG_REC_ADDR) == s->ra &&
	    *(volatile uint32_t *)(b + IAU2_REG_CORE_ID) == i) {	/* the block still names these rings */
		s->seen &= ~(1ull << s->page);	/* the next nonzero REGISTERED is a new registration */
		__atomic_store_n((volatile uint64_t *)(b + IAU2_REG_REGISTERED), 0, __ATOMIC_RELEASE);
	}
	s->state = IAU2TSG_DONE;
	s->reg = NULL;
	s->desc = NULL;
	s->rec = NULL;
	atomic_store_explicit(&g->x[i].fdrop, seq, memory_order_release);
	tlog(g, 1, "IAU2TS_DROP core=%u page=%u: its memory goes away without a DETACH; rings forgotten", i, s->page);
	return 1;
}

int
iau2tsg_s_pass(struct iau2tsg *g, unsigned i)
{
	struct iau2tsg_s *s = &g->s[i < IAU2TS_MAX_CORES ? i : 0];
	struct iau2tsg_x *x = &g->x[i < IAU2TS_MAX_CORES ? i : 0];
	uint64_t t0;
	uint32_t q;
	int work = 0, io = 0;

	if (i >= g->t.cfg.k) {
		return 0;
	}
	t0 = g->h.now(g->h.ctx);
	if (__builtin_expect(s->b.passes == 0, 0)) {	/* seq_cst with req_seq: iau2tsg_drop() sees this or S its request */
		atomic_store_explicit(&x->s_up, 1, memory_order_seq_cst);
	}
	q = atomic_load_explicit(&x->req_seq, memory_order_seq_cst);
	if (q != s->req_done) {
		x->req_rc = s_drop(g, i, x->req_ctx, x->req_lo, x->req_hi, q, 1);
		s->req_done = q;
		atomic_store_explicit(&x->req_done, q, memory_order_release);
		work = 1;
	}
	if (s->state == IAU2TSG_ACTIVE) {
		work |= io = s_fetch(g, i);
	} else if (s->state == IAU2TSG_DETACHING && atomic_load_explicit(&x->f_detached, memory_order_acquire)) {
		s->seen &= ~(1ull << s->page);	/* the next nonzero REGISTERED is a new registration */
		__atomic_store_n((volatile uint64_t *)(s->reg + IAU2_REG_REGISTERED), 0, __ATOMIC_RELEASE);
		tlog(g, 0, "IAU2TS_DETACH core=%u page=%u", i, s->page);
		s->state = IAU2TSG_DONE;
		s->reg = NULL;
		s->desc = NULL;
		s->rec = NULL;
		work = 1;
	}
	if (t0 - s->scan_last >= g->scan_ticks) {	/* after the fetch: its doorbell reading is not delayed by the scan */
		s->scan_last = t0;
		if (i == 0 && g->h.refresh != NULL) {
			g->h.refresh(g->h.ctx);
		}
		work |= s_scan(g, i);
	}
	tbusy(&s->b, t0, g->h.now(g->h.ctx), work, io);
	return work;
}

/* ---- F ---- */

/* The backend's copies all finished (at most 1 s, as vu_dma_close) */
static void
f_drain(struct iau2tsg *g, struct iau2tsg_f *f, unsigned i)
{
	uint64_t t0 = g->h.now(g->h.ctx);

	while (f->d->e_done != f->d->e_head) {
		if (g->h.now(g->h.ctx) - t0 >= g->t.cfg.hz) {
			tlog(g, 1, "IAU2TS_DMA_DRAIN f=%u timeout: %" PRIu32 " copies still in flight", i,
			     f->d->e_head - f->d->e_done);
			break;
		}
		vu_dma_flush(f->d);
		vu_dma_reap(f->d);
	}
	vu_dma_recheck(f->d);	/* addr_phys: the frames while the memory is still mapped (no-op otherwise) */
}

/* The produced line into the backend: 1 (or discarded after a drop), 0 when the backend is full (kept). The ring
 * pointer is read after the line was due: whatever made it due was published after the registration that set it. */
static int
f_send(struct iau2tsg *g, struct iau2tsg_f *f, unsigned i)
{
	uint8_t *rec, *p, fl;
	uint64_t e0 = f->d->err;
	unsigned k;

	if (f->dropped) {
		f->discarded++;
		f->has_line = 0;
		return 1;
	}
	rec = atomic_load_explicit(&g->x[i].rec, memory_order_acquire);
	if (rec != f->rec) {	/* a ring seen first: its page table entries before the first copy (DSA svm) */
		if (rec != NULL && vu_dma_prefault(f->d, rec, (size_t)IAU2_REC_LINES * 64) != 0) {
			f->pf_err++;
			tlog(g, 1, "IAU2TS: core %u: the record ring does not prefault; a device write there may fault", i);
		}
		f->rec = rec;
	}
	if (rec == NULL) {
		f->discarded++;
		f->has_line = 0;
		return 1;
	}
	if ((p = vu_dma_alloc(f->d, rec + (size_t)f->line_idx * 64, 64)) == NULL) {
		if (f->d->err == e0) {
			return 0;	/* the backend is full: kept */
		}
		f->discarded++;	/* a malformed copy is refused every time: not retried */
		f->has_line = 0;
		f->err_seen = f->d->err + f->d->pf;
		tlog(g, 1, "IAU2TS_DMA_ERR f=%u err=%" PRIu64 " pf=%" PRIu64 ": the backend refuses record line %" PRIu32
		     " (malformed copy); record lines lost, host will stall", i, f->d->err, f->d->pf, f->line_idx);
		return 1;
	}
	memcpy(p, f->line, 64);
	for (k = 0; k < 4; k++) {
		fl = f->line[16 * k + 15];
		f->records += (fl & (IAU2_RF_VALID | IAU2_RF_FETCHED)) == IAU2_RF_VALID;
		f->fetched_recs += (fl & (IAU2_RF_VALID | IAU2_RF_FETCHED)) == (IAU2_RF_VALID | IAU2_RF_FETCHED);
	}
	f->lines++;
	f->has_line = 0;
	return 1;
}

/* int = staging - t_db - drive model time - H (Gate V (b)), ns, into the histogram */
static inline void
f_int(struct iau2tsg *g, struct iau2tsg_f *f, const struct iau2ts_io *io, uint64_t now)
{
	int64_t v = (int64_t)(now - io->t_db) - (int64_t)(io->t_due - io->t_cmd) - (int64_t)(g->t.h_in + g->t.h_out);
	double b = v > 0 ? (double)v * g->ns_per_tick / IAU2TSG_HIST_NS : 0;

	f->hint[b < IAU2TSG_HIST_N ? (unsigned)b : IAU2TSG_HIST_N - 1]++;
}

int
iau2tsg_f_pass(struct iau2tsg *g, unsigned i)
{
	struct iau2tsg_f *f = &g->f[i < IAU2TS_MAX_CORES ? i : 0];
	struct iau2tsg_x *x = &g->x[i < IAU2TS_MAX_CORES ? i : 0];
	struct iau2ts *t = &g->t;
	const struct iau2ts_io *io;
	uint32_t q, n, room, popped = 0, sub;
	uint64_t now, lines0 = f->lines;
	int work = 0, rc, k;

	if (i >= t->cfg.k || !f->open) {
		return 0;
	}
	now = g->h.now(g->h.ctx);
	q = atomic_load_explicit(&x->fdrop, memory_order_acquire);
	if (q != f->fdrop_ack) {	/* dropped: the copies in flight finish, nothing is written from here on */
		f_drain(g, f, i);
		f->dropped = 1;
		f->discarded += f->has_line;
		f->has_line = 0;
		f->fdrop_ack = q;
		atomic_store_explicit(&x->fdrop_ack, q, memory_order_release);
		work = 1;
	}
	room = IAU2TSG_WHEEL - f->in_wheel;
	n = iau2ts_pull_wheel(&f->w, i, room < IAU2TSG_BATCH ? room : IAU2TSG_BATCH);
	f->in_wheel += n;
	work |= n != 0;
	if (f->has_line && !f_send(g, f, i)) {
		goto out;	/* the backend is still full: the line and the IOs behind it wait */
	}
	while (popped < 4 * IAU2TSG_BATCH) {
		if (f->ci == f->nc) {
			f->ci = 0;
			f->nc = iau2ts_wheel_pop(&f->w, now, f->carry, IAU2TSG_BATCH);
			f->in_wheel -= f->nc;
			popped += f->nc;
			if (f->nc == 0) {
				break;
			}
			work = 1;
		}
		for (; f->ci < f->nc; f->ci++) {
			io = &f->carry[f->ci];
			if ((rc = iau2ts_stage(&f->w, i, io, now)) == -1) {	/* the line is full: sent, then staged again */
				if (iau2ts_line_ready(&f->w, i, now, f->line, &f->line_idx)) {
					f->has_line = 1;
					if (!f_send(g, f, i)) {
						goto out;	/* this IO waits with the line */
					}
				}
				if ((rc = iau2ts_stage(&f->w, i, io, now)) == -1) {
					goto out;
				}
			}
			if (rc == 0) {
				f_int(g, f, io, now);
			}
		}
	}
	for (k = 0; k < 4 && iau2ts_line_ready(&f->w, i, now, f->line, &f->line_idx); k++) {	/* the send rule */
		f->has_line = 1;
		work = 1;
		if (!f_send(g, f, i)) {
			break;
		}
	}
out:
	if (f->d->e_done != f->d->e_head) {
		sub = f->d->e_sub;
		vu_dma_flush_held(f->d, g->dcfg.flush_min, g->flush_ticks, &f->t_hold, now);
		work |= f->d->e_sub != sub;
		work |= vu_dma_reap(f->d) != 0;
	}
	if (__builtin_expect(f->d->err + f->d->pf != f->err_seen, 0)) {
		f->err_seen = f->d->err + f->d->pf;
		tlog(g, 1, "IAU2TS_DMA_ERR f=%u err=%" PRIu64 " pf=%" PRIu64 ": record lines lost, host will stall", i,
		     f->d->err, f->d->pf);
	}
	/* DETACH: once the lines produced before it are written and the backend has finished them, S stores 0 */
	if (!f->det_acked && !f->has_line && f->d->e_done == f->d->e_head &&
	    atomic_load_explicit(&t->core[i].detached, memory_order_acquire)) {
		f->det_acked = 1;
		vu_dma_recheck(f->d);	/* addr_phys: the frames before the host may unmap its ring (no-op otherwise) */
		atomic_store_explicit(&x->f_detached, 1, memory_order_release);
		work = 1;
	}
	tbusy(&f->b, now, g->h.now(g->h.ctx), work, n != 0 || popped != 0 || f->lines != lines0);
	return work;
}

/* ---- requests, evidence ---- */

int
iau2tsg_drop(struct iau2tsg *g, void *page_ctx, uint64_t lo, uint64_t hi)
{
	uint32_t q[IAU2TS_MAX_CORES];
	unsigned i, k = g->t.cfg.k;
	uint64_t t0;
	int n = 0;

	if (!atomic_load_explicit(&g->running, memory_order_acquire)) {	/* no pass runs: here, and F's copies drained */
		for (i = 0; i < k; i++) {
			if (s_drop(g, i, page_ctx, lo, hi, ++g->req_seq[i], 0)) {
				if (g->f[i].open) {
					f_drain(g, &g->f[i], i);
				}
				n++;
			}
		}
		return n;
	}
	for (i = 0; i < k; i++) {
		g->x[i].req_ctx = page_ctx;
		g->x[i].req_lo = lo;
		g->x[i].req_hi = hi;
		q[i] = ++g->req_seq[i];
		atomic_store_explicit(&g->x[i].req_seq, q[i], memory_order_seq_cst);
	}
	t0 = g->h.now(g->h.ctx);
	for (i = 0; i < k; i++) {
		if (!atomic_load_explicit(&g->x[i].s_up, memory_order_seq_cst)) {
			continue;	/* S_i never ran (its poller never started): nothing registered; it answers if it starts */
		}
		while (atomic_load_explicit(&g->x[i].req_done, memory_order_acquire) != q[i] ||
		       (g->x[i].req_rc && atomic_load_explicit(&g->x[i].fdrop_ack, memory_order_acquire) != q[i])) {
			if (g->h.now(g->h.ctx) - t0 > TSG_REQ_WAIT_S * g->t.cfg.hz) {
				return -ETIMEDOUT;
			}
			tpause();
		}
		n += g->x[i].req_rc;
	}
	return n;
}

/* quantile q of a histogram of n buckets of `width` ns: the bucket's upper edge (0 when empty) */
static double
thist_q(const uint64_t *h, unsigned n, double q, double width)
{
	uint64_t tot = 0, want, s = 0;
	unsigned i;

	for (i = 0; i < n; i++) {
		tot += h[i];
	}
	if (tot == 0) {
		return 0;
	}
	want = (uint64_t)(q * (double)tot);
	want += (double)want < q * (double)tot || want == 0;	/* ceil, at least 1 */
	for (i = 0; i < n && (s += h[i]) < want; i++) {
	}
	return (double)(i + 1) * width;
}

int
iau2tsg_start_line(const struct iau2tsg *g, const char *delivery, unsigned lat_row, char *buf, size_t len)
{
	const struct iau2ts_cfg *c = &g->t.cfg;

	return snprintf(buf, len, "IAU2TS_START k=%" PRIu32 " delivery=%s rtl_mhz=%g cyc_per_io=%.3f fetch_ns=%" PRIu64
			" ssd_in_ns=%" PRIu64 " ssd_out_ns=%" PRIu64 " hold_ns=%" PRIu64 " lat_row=%u constant=%d tile_miops=%g"
			" flush_min=%u flush_ns=%u", c->k, delivery, c->rtl_mhz, c->cyc_per_io, c->fetch_ns, c->ssd_in_ns,
			c->ssd_out_ns, c->hold_ns, lat_row, g->t.lat->constant, c->tile_miops, g->dcfg.flush_min,
			g->dcfg.flush_ns);
}

int
iau2tsg_evidence(const struct iau2tsg *g, char *buf, size_t len)
{
	static uint64_t late[IAU2TS_LATE_N], hint[IAU2TSG_HIST_N];	/* read after the threads stopped: one caller */
	const struct iau2ts *t = &g->t;
	uint64_t taken = 0, rec = 0, lines = 0, frec = 0, wb = 0, uns = 0, cap = 0, ref = 0, disc = 0;
	unsigned i, b, k = t->cfg.k;
	int n;

	memset(late, 0, sizeof(late));
	memset(hint, 0, sizeof(hint));
	for (i = 0; i < k; i++) {
		taken += t->core[i].s.ios;
		wb += t->core[i].s.would_busy;
		uns += t->core[i].s.unsupported + g->s[i].unsupported;
		cap += g->s[i].cap_waits;
		ref += g->s[i].refused;
		rec += g->f[i].records;
		lines += g->f[i].lines;
		frec += g->f[i].fetched_recs;
		disc += g->f[i].discarded;
		for (b = 0; b < IAU2TS_LATE_N; b++) {
			late[b] += t->core[i].f.late[b];
		}
		for (b = 0; b < IAU2TSG_HIST_N; b++) {
			hint[b] += g->f[i].hint[b];
		}
	}
	uns += atomic_load_explicit(&t->bad_core, memory_order_relaxed);
	n = snprintf(buf, len, "IAU2TS_ENGINE threads=%u", 2 * k);
	for (i = 0; i < k && n >= 0; i++) {
		n += snprintf(buf + ((size_t)n < len ? (size_t)n : len), (size_t)n < len ? len - (size_t)n : 0,
			      " busy_s%u=%.3f busy_f%u=%.3f wbusy_s%u=%.3f wbusy_f%u=%.3f", i, iau2tsg_busy(&g->s[i].b), i,
			      iau2tsg_busy(&g->f[i].b), i, twbusy(&g->s[i].b), i, twbusy(&g->f[i].b));
	}
	if (n >= 0) {
		n += snprintf(buf + ((size_t)n < len ? (size_t)n : len), (size_t)n < len ? len - (size_t)n : 0,
			      " taken=%" PRIu64 " records=%" PRIu64 " lines=%" PRIu64 " fetched_recs=%" PRIu64 " would_busy=%"
			      PRIu64 " unsupported=%" PRIu64 " late_p50_ns=%.0f late_p99_ns=%.0f int_p50_ns=%.0f cap_waits=%"
			      PRIu64 " refused=%" PRIu64 " discarded=%" PRIu64, taken, rec, lines, frec, wb, uns,
			      thist_q(late, IAU2TS_LATE_N, 0.5, IAU2TS_LATE_NS), thist_q(late, IAU2TS_LATE_N, 0.99, IAU2TS_LATE_NS),
			      thist_q(hint, IAU2TSG_HIST_N, 0.5, IAU2TSG_HIST_NS), cap, ref, disc);
	}
	return n;
}

int
iau2tsg_dma_evidence(const struct iau2tsg *g, unsigned i, char *buf, size_t len)
{
	int n;

	if (i >= g->t.cfg.k || g->f[i].d == NULL) {
		return -1;
	}
	n = snprintf(buf, len, "IAU2TS_DMA f=%u ", i);
	return n < 0 ? n : n + vu_dma_evidence(g->f[i].d, buf + ((size_t)n < len ? (size_t)n : len),
					       (size_t)n < len ? len - (size_t)n : 0);
}
