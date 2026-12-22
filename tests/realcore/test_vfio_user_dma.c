/* test_vfio_user_dma.c: the completion delivery backend (spdk/lib/nvmf/vfio_user_dma.c), plan
 * docs/superpowers/plans/2026-12-02-iau2-timing-standin-dma.md Task 4.
 *
 * Without arguments: kinds store, cldemote, swq, and (built with -DVU_DMA_TEST_FAKE, as run_c_tests.sh vudma does)
 * dsa through an in-process fake device on wq_path "fake" that checks the descriptor encodings, finishes submissions
 * late and newest first, runs a batch's fence groups each in reverse (split mode must still deliver whole lines), and
 * writes each move in ascending 8-byte words; plus vu_dma_prefault, page fault counting (pf=) and the close leak.
 * --dsa <wq> [--phys] [--split] [--batch N]: the same suite on a real DSA work queue (node, Task 12).
 *
 * Per configuration: every byte of 16 B and n x 64 B copies arrives (mixed sizes, partial reaps, staging wrap);
 * alloc returns NULL when the staging ring is full, counts one full episode, and recovers after reap; a reader thread
 * polls each entry's / line's commit word (bytes 8-15) and checks the other words of the same generation, 10^7 lines
 * and 10^7 16 B entries, 0 torn (10^6 under ThreadSanitizer); the evidence line carries every field.
 * IAU_CQ_DMA (Task 6, vfio_user_cqdma.h) with store, swq and the fake dsa: the staged CQE equals post_completion()'s
 * bytes; passes over a fake CQ with the real drive model (vfio_user_fastpath.c) post those bytes slot by slot with
 * the phase flipping at each wrap; a full backend leaves the entry due (no pop, no tail advance) and later passes post
 * it in order; a host thread polling the phase bit sees 2x10^6 complete entries (0 torn); ops= equals the entries.
 */
#include "vfio_user_dma.h"
#include "vfio_user_cqdma.h"

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <linux/idxd.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#ifdef __SANITIZE_THREAD__
#define TORN_N 1000000ull
#else
#define TORN_N 10000000ull
#endif

static int g_fail;
static const char *g_name = "";
static uint64_t g_torn_lines, g_torn;

#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s [%s]\n", __FILE__, __LINE__, #c, g_name); g_fail = 1; } } \
	while (0)

static double
now_s(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec * 1e-9;
}

static uint8_t
pat(uint32_t seed, uint32_t j)
{
	uint32_t x = seed * 2654435761u + j * 40503u;

	return (uint8_t)(x ^ (x >> 13) ^ (x >> 24));
}

static struct vu_dma *
new_dma(void)	/* struct vu_dma is 64 B aligned (the copier's cache lines) */
{
	struct vu_dma *d = aligned_alloc(_Alignof(struct vu_dma), sizeof(*d));

	memset(d, 0, sizeof(*d));
	return d;
}

static int g_pagemap = -1;

static int
present(uintptr_t a)	/* pagemap bit 63, shown without root (admin-guide/mm/pagemap.rst) */
{
	uint64_t e = 0;

	return pread(g_pagemap, &e, 8, (off_t)(a / 4096 * 8)) == 8 && (e >> 63);
}

/* ---- the fake DSA device (wq_path "fake", VU_DMA_TEST_FAKE builds): work queue size 8, max batch 16 ----
 * A submission is queued; every later submit and every reap (vu_dma_fake_poll) runs one, the newest first, so
 * submissions finish late and out of order. A batch runs in fence groups: a fenced descriptor starts after all
 * earlier ones of its batch complete, unfenced ones in any order (spec 3.9, Table 8-3 bit 0), here each group in
 * reverse; after a failure the next fenced descriptor and the rest are abandoned (3.9). A move into
 * [g_pf_lo, g_pf_hi) whose page has no page table entry here ends as a page fault without block on fault (3.13.2,
 * status 0x03, nothing written), reported in its error record (in a batch) or the submission's record. */
#ifdef VU_DMA_TEST_FAKE
#define FAKE_MAX_BATCH 16u
#define FAKE_WQ 8u
int vu_dma_fake_submit(const void *desc);
void vu_dma_fake_poll(void);
static uint64_t g_fake_bad;
static struct dsa_hw_desc g_fq[FAKE_WQ];
static unsigned g_fq_n, g_fake_stall;
static uintptr_t g_pf_lo, g_pf_hi;

static uint8_t
fake_move(const struct dsa_hw_desc *w, int in_batch)
{
	struct dsa_completion_record *r = (struct dsa_completion_record *)(uintptr_t)w->completion_addr;
	uint64_t x;
	uint32_t i;

	if (w->opcode == DSA_OPCODE_NOOP) {
		return DSA_COMP_SUCCESS;
	}
	/* a move in a batch: an error-only record (CRAV without RCR, 3.6), cleared, and no BOF; Fence only in a batch */
	if (w->opcode != DSA_OPCODE_MEMMOVE || !(w->flags & IDXD_OP_FLAG_CC) || (w->flags & IDXD_OP_FLAG_BOF) ||
	    (!in_batch && (w->flags & IDXD_OP_FLAG_FENCE)) || (in_batch && ((w->flags & IDXD_OP_FLAG_RCR) ||
	    !(w->flags & IDXD_OP_FLAG_CRAV) || (w->completion_addr & 31) || r->status != 0)) ||
	    w->xfer_size == 0 || (w->xfer_size & 7) || (w->src_addr & 7) || (w->dst_addr & 7)) {
		g_fake_bad++;
		return DSA_COMP_INVALID_FLAGS;
	}
	if (w->dst_addr < g_pf_hi && w->dst_addr + w->xfer_size > g_pf_lo &&
	    (!present(w->dst_addr) || !present(w->dst_addr + w->xfer_size - 1))) {	/* a move spans <= 2 pages */
		if (in_batch) {
			r->status = DSA_COMP_PAGE_FAULT_NOBOF;
		}
		return DSA_COMP_PAGE_FAULT_NOBOF;
	}
	for (i = 0; i < w->xfer_size; i += 8) {	/* ascending: the commit word before positions 1-3 */
		memcpy(&x, (const uint8_t *)(uintptr_t)w->src_addr + i, 8);
		__atomic_store_n((uint64_t *)(uintptr_t)(w->dst_addr + i), x, __ATOMIC_RELAXED);
	}
	return DSA_COMP_SUCCESS;
}

static void
fake_run(const struct dsa_hw_desc *t)
{
	const struct dsa_hw_desc *w = (const struct dsa_hw_desc *)(uintptr_t)t->desc_list_addr;
	uint8_t st = DSA_COMP_SUCCESS;
	uint32_t g, e, i;

	if (t->opcode != DSA_OPCODE_BATCH) {
		st = fake_move(t, 0);
	} else if ((t->desc_list_addr & 63) || t->desc_count < 2 || t->desc_count > FAKE_MAX_BATCH ||
		   (t->flags & (IDXD_OP_FLAG_BOF | IDXD_OP_FLAG_FENCE | IDXD_OP_FLAG_CC))) {
		g_fake_bad++;
		st = DSA_COMP_INVALID_FLAGS;
	} else {
		for (g = 0; g < t->desc_count && st == DSA_COMP_SUCCESS; g = e) {	/* a group: up to the next Fence */
			for (e = g + 1; e < t->desc_count && !(w[e].flags & IDXD_OP_FLAG_FENCE); e++) {
			}
			for (i = e; i-- > g;) {
				st = fake_move(&w[i], 1) == DSA_COMP_SUCCESS ? st : DSA_COMP_BATCH_FAIL;
			}
		}
	}
	__atomic_store_n(&((struct dsa_completion_record *)(uintptr_t)t->completion_addr)->status, st,
			 __ATOMIC_RELEASE);
}

void
vu_dma_fake_poll(void)
{
	if (g_fq_n > 0 && !g_fake_stall) {
		fake_run(&g_fq[--g_fq_n]);
	}
}

int
vu_dma_fake_submit(const void *desc)
{
	const struct dsa_hw_desc *t = desc;
	struct dsa_completion_record *cr = (struct dsa_completion_record *)(uintptr_t)t->completion_addr;

	vu_dma_fake_poll();	/* never the submission itself */
	/* 8.2: a 32 B aligned, cleared record; a full dedicated queue drops the descriptor (3.3.2) */
	if ((t->flags & (IDXD_OP_FLAG_CRAV | IDXD_OP_FLAG_RCR)) != (IDXD_OP_FLAG_CRAV | IDXD_OP_FLAG_RCR) ||
	    (t->completion_addr & 31) || cr->status != 0 || g_fq_n == FAKE_WQ) {
		g_fake_bad++;
		return 0;
	}
	g_fq[g_fq_n++] = *t;	/* MOVDIR64B copies the descriptor; the batch's list is read when it runs */
	return 0;
}
#endif

/* ---- bytes: mixed sizes, flushes and partial reaps, staging wrap ---- */
enum { SLOT = 512, NSLOT = 256 };
struct pend { uint32_t slot, len, seed; };

static void
verify(uint8_t *dst, struct pend *fifo, uint32_t *tail, unsigned n)
{
	while (n--) {
		struct pend *f = &fifo[*tail % NSLOT];
		uint8_t *p = dst + (size_t)f->slot * SLOT;
		uint32_t j, bad = 0;

		for (j = 0; j < f->len; j++) {
			bad += p[j] != pat(f->seed, j);
		}
		CHECK(bad == 0);
		memset(p, 0, f->len);
		(*tail)++;
	}
}

static void
t_bytes(const struct vu_dma_cfg *c, unsigned maxl)
{
	struct vu_dma *d = new_dma();
	uint8_t *dst = aligned_alloc(64, (size_t)SLOT * NSLOT), *p = NULL;
	struct pend fifo[NSLOT];
	uint32_t head = 0, tail = 0, i, j, len, r = 12345, iters = 20000;
	double t0;

	memset(dst, 0, (size_t)SLOT * NSLOT);
	CHECK(vu_dma_open(d, c) == 0);
	if (c->kind == VU_DMA_DSA && d->batch_max / (c->split ? 2 : 1) < maxl) {	/* the queue's batch limit */
		maxl = d->batch_max / (c->split ? 2 : 1);
	}
	for (i = 0; i < iters && !g_fail; i++) {
		r = r * 1103515245u + 12345u;
		len = (r >> 8) % 9 == 0 ? 16 : 64 * (1 + (r >> 12) % maxl);
		for (t0 = now_s(); head - tail == NSLOT || (p = vu_dma_alloc(d, dst + (size_t)(head % NSLOT) * SLOT, len))
		     == NULL;) {
			vu_dma_flush(d);
			verify(dst, fifo, &tail, vu_dma_reap(d));
			if (now_s() - t0 > 10) {
				CHECK(!"alloc does not recover");
				break;
			}
		}
		if (g_fail) {
			break;
		}
		fifo[head % NSLOT] = (struct pend){ head % NSLOT, len, r };
		for (j = 0; j < len; j++) {
			p[j] = pat(r, j);
		}
		head++;
		if ((r >> 20) % 4 == 0) {
			vu_dma_flush(d);
		}
		if ((r >> 24) % 7 == 0) {
			verify(dst, fifo, &tail, vu_dma_reap(d));
		}
	}
	for (t0 = now_s(); tail != head && now_s() - t0 < 10;) {
		vu_dma_flush(d);
		verify(dst, fifo, &tail, vu_dma_reap(d));
	}
	CHECK(tail == head);
	vu_dma_close(d);
	CHECK(d->ops == iters && d->err == 0);
	free(dst);
	free(d);
}

/* ---- full: alloc NULL when the staging ring is full, one episode counted, recovery after reap ---- */
static unsigned
drain(struct vu_dma *d, unsigned n)
{
	unsigned got = 0;
	double t0 = now_s();

	while (got < n && now_s() - t0 < 10) {
		vu_dma_flush(d);
		got += vu_dma_reap(d);
	}
	CHECK(got == n);
	return got;
}

static void
t_full(const struct vu_dma_cfg *c, unsigned maxl)
{
	struct vu_dma *d = new_dma();
	uint8_t *dst = aligned_alloc(64, 64 * VU_DMA_LINES), *p;
	unsigned n, i;
	uint64_t fw;

	memset(dst, 0, 64 * VU_DMA_LINES);
	CHECK(vu_dma_open(d, c) == 0);
	if (c->kind == VU_DMA_DSA && d->batch_max / (c->split ? 2 : 1) < maxl) {
		maxl = d->batch_max / (c->split ? 2 : 1);
	}
	for (n = 0; n <= VU_DMA_ENTRIES && (p = vu_dma_alloc(d, dst + 16 * n, 16)) != NULL; n++) {
		memset(p, (int)(n & 255) | 1, 16);
	}
	CHECK(n == VU_DMA_ENTRIES);	/* 16 B copies: the entry ring binds before the staging lines */
	fw = d->full_waits;
	CHECK(fw == 1);
	CHECK(vu_dma_alloc(d, dst, 16) == NULL && d->full_waits == fw);	/* the same episode */
	drain(d, n);
	for (i = 0; i < n; i++) {
		CHECK(dst[16 * i] == ((i & 255) | 1) && dst[16 * i + 15] == ((i & 255) | 1));
	}
	fw = d->full_waits;
	CHECK((p = vu_dma_alloc(d, dst, 16)) != NULL);	/* recovered */
	if (p != NULL) {
		memset(p, 7, 16);
	}
	drain(d, 1);
	for (n = 0; n <= VU_DMA_LINES && (p = vu_dma_alloc(d, dst + 512 * (n % 32), 64 * maxl)) != NULL; n++) {
		memset(p, 9, 64 * maxl);
	}
	/* maxl-line copies: the staging lines bind (one skip at the ring end can cost a copy) */
	CHECK(n >= VU_DMA_LINES / maxl - 1 && n <= VU_DMA_LINES / maxl);
	CHECK(d->full_waits >= fw + 1);
	drain(d, n);
	CHECK(dst[0] == 9 && dst[64 * maxl - 1] == 9);
	vu_dma_close(d);
	CHECK(d->err == 0);
	free(dst);
	free(d);
}

/* ---- torn: a reader polls each commit word, then checks the other words of the same generation ---- */
struct torn {
	struct vu_dma *d;
	uint8_t *ring;
	uint32_t esz, R;
	uint64_t n, rd, torn;
	int timeout;
};

static uint64_t
word(uint64_t gen, unsigned i)
{
	return gen << 4 | i;
}

static void *
reader(void *arg)
{
	struct torn *t = arg;
	uint64_t L, *w, spins;
	unsigned i;
	double t0;

	for (L = 1; L <= t->n; L++) {
		w = (uint64_t *)(t->ring + (L % t->R) * t->esz);
		for (spins = 0, t0 = now_s(); __atomic_load_n(&w[1], __ATOMIC_ACQUIRE) != word(L, 1); spins++) {
			if ((spins & 0xffff) == 0 && now_s() - t0 > 20) {
				t->timeout = 1;
				return NULL;
			}
		}
		for (i = 0; i < t->esz / 8; i++) {
			if (i != 1 && __atomic_load_n(&w[i], __ATOMIC_RELAXED) != word(L, i)) {
				t->torn++;
				break;
			}
		}
		__atomic_store_n(&t->rd, L, __ATOMIC_RELEASE);
	}
	return NULL;
}

static void
t_torn(const struct vu_dma_cfg *c, uint32_t esz)
{
	struct vu_dma *d = new_dma();
	struct torn t = { .d = d, .esz = esz, .R = esz == 16 ? 256 : 64, .n = TORN_N };
	uint64_t L, *p, flushes = 0, sent = 0, got = 0;
	uint32_t m, j, i;
	pthread_t th;
	double t0;

	t.ring = aligned_alloc(64, 4096);
	memset(t.ring, 0, 4096);
	CHECK(vu_dma_open(d, c) == 0);
	CHECK(pthread_create(&th, NULL, reader, &t) == 0);
	for (L = 1; L <= t.n && !t.timeout; L += m) {
		m = esz == 64 && L % 3 == 0 && L % t.R != t.R - 1 && L < t.n ? 2 : 1;
		/* the slot of line L+m-1 last held line L+m-1-R: it must have been read */
		for (t0 = now_s(); L + m - 1 > __atomic_load_n(&t.rd, __ATOMIC_ACQUIRE) + t.R ||
		     (p = vu_dma_alloc(d, t.ring + (L % t.R) * esz, m * esz)) == NULL;) {
			vu_dma_flush(d);
			got += vu_dma_reap(d);
			if (t.timeout || now_s() - t0 > 20) {
				t.timeout = 1;
				break;
			}
		}
		if (t.timeout) {
			break;
		}
		for (j = 0; j < m; j++) {
			for (i = 0; i < esz / 8; i++) {
				p[j * esz / 8 + i] = word(L + j, i);
			}
		}
		sent++;
		if (++flushes % 4 == 0) {
			vu_dma_flush(d);
			got += vu_dma_reap(d);
		}
	}
	if (!t.timeout) {
		got += drain(d, (unsigned)(sent - got));
	}
	pthread_join(th, NULL);
	vu_dma_close(d);
	printf("torn %s esz=%u lines=%" PRIu64 " torn=%" PRIu64 " timeout=%d\n", g_name, esz, t.n, t.torn, t.timeout);
	g_torn_lines += t.n;
	g_torn += t.torn;
	CHECK(!t.timeout && t.torn == 0 && got == sent && d->err == 0);
	free(t.ring);
	free(d);
}

/* ---- evidence: every field present ---- */
static void
t_evidence(const struct vu_dma_cfg *c, const char *kind)
{
	struct vu_dma *d = new_dma();
	uint8_t *dst = aligned_alloc(64, 64), *p;
	char buf[512], want[64];
	const char *keys[] = { "ops=1 ", "batches=1 ", "full_waits=0 ", "err=0 ", "lat_p50_ns=", "lat_p99_ns=",
			       "split=", "wq_shared=", "pf=0 ", "leak=0" };
	unsigned i;

	CHECK(vu_dma_open(d, c) == 0);
	CHECK((p = vu_dma_alloc(d, dst, 64)) != NULL);
	if (p != NULL) {
		memset(p, 1, 64);
	}
	drain(d, 1);
	vu_dma_close(d);
	CHECK(vu_dma_evidence(d, buf, sizeof(buf)) > 0);
	printf("evidence %s: %s\n", g_name, buf);
	snprintf(want, sizeof(want), "kind=%s ", kind);
	CHECK(strncmp(buf, want, strlen(want)) == 0);
	for (i = 0; i < sizeof(keys) / sizeof(keys[0]); i++) {
		CHECK(strstr(buf, keys[i]) != NULL);
	}
	free(dst);
	free(d);
}

static void
suite(const char *name, const struct vu_dma_cfg *c, unsigned maxl, int torn)
{
	static const char *kinds[] = { "store", "cldemote", "swq", "dsa" };

	g_name = name;
	t_bytes(c, maxl);
	t_full(c, maxl);
	if (torn) {
		t_torn(c, 64);
		t_torn(c, 16);
	}
	t_evidence(c, kinds[c->kind]);
}

#ifdef VU_DMA_TEST_FAKE
/* malformed copies, the batch limit, and one dedicated work queue shared by two instances */
static void
t_fake_rules(void)
{
	struct vu_dma *a = new_dma(), *b = new_dma();
	struct vu_dma_cfg c = { VU_DMA_DSA, "fake", 0, 4, 1, 0, 0 };
	uint8_t *dst = aligned_alloc(64, 4096), *p;
	unsigned i;

	g_name = "dsa-fake-rules";
	memset(dst, 0, 4096);
	CHECK(vu_dma_open(a, &c) == 0);
	CHECK(vu_dma_alloc(a, dst, 3 * 64) == NULL && a->err == 1);	/* 6 moves > batch_max 4 */
	CHECK(vu_dma_alloc(a, dst + 8, 16) == NULL && a->err == 2);	/* misaligned */
	CHECK(vu_dma_alloc(a, dst, 32) == NULL && a->err == 3);	/* neither 16 nor n x 64 */
	CHECK(a->full_waits == 0);
	CHECK((p = vu_dma_alloc(a, dst, 128)) != NULL);	/* 4 moves: one batch */
	if (p != NULL) {
		memset(p, 5, 128);
	}
	drain(a, 1);
	CHECK(dst[0] == 5 && dst[127] == 5 && a->batches == 1);
	vu_dma_close(a);
	CHECK(a->err == 3);

	c = (struct vu_dma_cfg){ VU_DMA_DSA, "fake", 0, 64, 0, 0, 0 };
	memset(a, 0, sizeof(*a));
	CHECK(vu_dma_open(a, &c) == 0 && a->batch_max == FAKE_MAX_BATCH);	/* clamped to the queue's limit */
	CHECK(vu_dma_open(b, &c) == 0);
	for (i = 0; i < 5; i++) {	/* A: 5 single moves in flight, not reaped */
		CHECK((p = vu_dma_alloc(a, dst + 16 * i, 16)) != NULL);
		if (p != NULL) {
			memset(p, 1, 16);
		}
		CHECK(vu_dma_flush(a) == 0);
	}
	for (i = 0; i < 4; i++) {	/* B: the shared queue (size 8) takes 3 more */
		CHECK((p = vu_dma_alloc(b, dst + 1024 + 16 * i, 16)) != NULL);
		if (p != NULL) {
			memset(p, 2, 16);
		}
		CHECK(vu_dma_flush(b) == (i < 3 ? 0 : 1));
	}
	CHECK(b->full_waits == 1 && vu_dma_flush(b) == 1 && b->full_waits == 1);	/* one episode */
	CHECK(vu_dma_reap(a) == 5);	/* A's completions free the queue B waits on */
	CHECK(vu_dma_flush(b) == 0 && vu_dma_reap(b) == 4);
	CHECK(a->wq_shared == 5 && b->wq_shared == 4 && a->err == 0 && b->err == 0);
	vu_dma_close(b);
	CHECK((p = vu_dma_alloc(a, dst, 16)) != NULL);	/* A alone again: its own queue */
	if (p != NULL) {
		memset(p, 3, 16);
	}
	drain(a, 1);
	CHECK(a->wq_shared == 5);
	vu_dma_close(a);
	CHECK(g_fake_bad == 0);

	/* close's drain times out with two submissions in flight on a queue B shares: both slots stay taken */
	CHECK(vu_dma_open(a, &c) == 0 && vu_dma_open(b, &c) == 0);
	g_fake_stall = 1;
	for (i = 0; i < 2; i++) {
		CHECK((p = vu_dma_alloc(a, dst + 16 * i, 16)) != NULL);
		if (p != NULL) {
			memset(p, 4, 16);
		}
		CHECK(vu_dma_flush(a) == 0);
	}
	vu_dma_close(a);
	CHECK(a->leak == 2 && a->err == 2);
	for (i = 0; i < 7; i++) {	/* B: the queue (size 8) has 6 slots left */
		CHECK((p = vu_dma_alloc(b, dst + 1024 + 16 * i, 16)) != NULL);
		if (p != NULL) {
			memset(p, 6, 16);
		}
		CHECK(vu_dma_flush(b) == (i < 6 ? 0 : 1));
	}
	g_fake_stall = 0;
	drain(b, 7);
	vu_dma_close(b);
	CHECK(b->leak == 0 && b->err == 0 && dst[1024 + 16 * 6] == 6);
	while (g_fq_n > 0) {	/* A's late copies land in its region, left mapped, and dst */
		vu_dma_fake_poll();
	}
	CHECK(g_fake_bad == 0 && dst[16] == 4);
	free(dst);
	free(a);
	free(b);
}
#endif

#ifdef VU_DMA_TEST_FAKE
/* ---- addr_phys close (capacity round 1, fix A): the lab has no root (pagemap PFNs read 0), so the fake pagemap
 * gives present pages frame = page number (PA = VA: the fake device writes through it) and absent pages 0 (the real
 * present bit); g_pm_moved: that page answers another frame, a different page mapped at the same VA. Recorded,
 * then unmapped by the host: close err 0. Moved while mapped: 1, counted once (drain-time vu_dma_recheck, then close). */
extern uint64_t (*vu_dma_fake_pagemap)(uint64_t vp);
static uint64_t g_pm_moved;
static uint64_t
fake_pm(uint64_t vp)
{
	return !present(vp * 4096) ? 0 : 1ull << 63 | (vp == g_pm_moved ? vp + 1 : vp);
}

static void
t_phys_close(void)
{
	struct vu_dma_cfg c = { VU_DMA_DSA, "fake", 1, 0, 0, 0, 0 };
	struct vu_dma *d = new_dma();
	uint8_t *ring, *p;
	unsigned r;

	g_name = "phys-close";
	vu_dma_fake_pagemap = fake_pm;
	for (r = 0; r < 2; r++) {
		ring = mmap(NULL, 2 * 4096, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_POPULATE, -1, 0);
		CHECK(ring != MAP_FAILED && vu_dma_open(d, &c) == 0);
		CHECK((p = vu_dma_alloc(d, ring + 4096, 64)) != NULL);
		if (p != NULL) {
			memset(p, 0x5a, 64);
		}
		drain(d, 1);
		CHECK(d->err == 0 && ring[4096] == 0x5a && ring[4096 + 63] == 0x5a);
		if (r == 0) {	/* the host unmaps its ring before the target closes: not an error */
			munmap(ring, 2 * 4096);
			vu_dma_close(d);
			CHECK(d->err == 0);
		} else {	/* another page at the same VA while mapped: one error, at drain time, not again at close */
			g_pm_moved = (uintptr_t)(ring + 4096) / 4096;
			CHECK(vu_dma_recheck(d) == 1 && d->err == 1);
			vu_dma_close(d);
			CHECK(d->err == 1);
			munmap(ring, 2 * 4096);
		}
	}
	printf("phys-close: unmapped err 0, moved err 1 %s\n", g_fail ? "FAIL" : "ok");
	g_pm_moved = 0;
	vu_dma_fake_pagemap = NULL;
	free(d);
}
#endif

/* ---- prefault: a fresh MAP_SHARED memfd mapping has no page table entries until vu_dma_prefault ---- */
static void
t_prefault(void)
{
	const size_t len = 4 * 4096;
	struct vu_dma *d = new_dma();
	struct vu_dma_cfg c = { VU_DMA_STORE, NULL, 0, 0, 0, 0, 0 };
	uint8_t *buf = malloc(len), *m;
	int fd = memfd_create("vudma", 0);
	unsigned i, pres;

	g_name = "prefault";
	for (i = 0; i < len; i++) {
		buf[i] = pat(7, i);
	}
	CHECK(fd >= 0 && pwrite(fd, buf, len, 0) == (ssize_t)len);
	m = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	CHECK(m != MAP_FAILED);
	CHECK(vu_dma_open(d, &c) == 0 && vu_dma_prefault(d, m, len) == 0);	/* the CPU kinds: a no-op */
	vu_dma_close(d);
	for (i = 0, pres = 0; i < 4; i++) {
		pres += present((uintptr_t)m + 4096 * i);
	}
	CHECK(pres == 0);
#ifdef VU_DMA_TEST_FAKE
	{
		struct vu_dma_cfg f = { VU_DMA_DSA, "fake", 0, 0, 0, 0, 0 };
		uint8_t *p;

		CHECK(vu_dma_open(d, &f) == 0);
		g_pf_lo = (uintptr_t)m;
		g_pf_hi = (uintptr_t)m + len;
		CHECK((p = vu_dma_alloc(d, m + 4096, 16)) != NULL);	/* one move: the submission's own record */
		if (p != NULL) {
			memset(p, 0xab, 16);
		}
		vu_dma_flush(d);
		CHECK((p = vu_dma_alloc(d, m + 8192, 128)) != NULL);	/* a batch of 2: per-descriptor error records */
		if (p != NULL) {
			memset(p, 0xab, 128);
		}
		drain(d, 2);
		CHECK(d->pf == 3 && d->err == 2);
		CHECK(vu_dma_prefault(d, m + 100, len - 200) == 0);	/* rounded out to all 4 pages */
		for (i = 0, pres = 0; i < 4; i++) {
			pres += present((uintptr_t)m + 4096 * i);
		}
		CHECK(pres == 4 && memcmp(m, buf, len) == 0);	/* nothing written, nothing changed */
		CHECK((p = vu_dma_alloc(d, m + 8192, 128)) != NULL);
		if (p != NULL) {
			memset(p, 0xab, 128);
		}
		drain(d, 1);
		CHECK(d->pf == 3 && d->err == 2 && m[8192] == 0xab && m[8192 + 127] == 0xab);
		g_pf_lo = g_pf_hi = 0;
		vu_dma_close(d);
		CHECK(g_fake_bad == 0);
	}
#endif
	munmap(m, len);
	close(fd);
	free(buf);
	free(d);
}

/* ---- IAU_CQ_DMA (Task 6): mode 0 completion entries through the backend (vfio_user_cqdma.h) ----
 * A fake CQ kept as vfio_user.c keeps one (tail, phase: cq_tail_advance(); head: the host's), a real fp_sq (the
 * drive model, FIFO: one channel, service 1 tick), and cq_pass(), the per-SQ pass of vfio_user.c cqdma_poll(). */
#ifdef __SANITIZE_THREAD__
#define CQ_E2E_N 200000ull
#else
#define CQ_E2E_N 2000000ull
#endif
static uint64_t g_cq_entries, g_cq_torn;

struct fcq {
	struct spdk_nvme_cpl *ring;
	uint32_t size, tail, head;	/* head: the reader's, atomic in the end-to-end case */
	bool phase;
};

/* The CQE today's post_completion() (vfio_user.c) leaves on the host's zeroed slot: its field stores, copied */
static void
ref_cpl(struct spdk_nvme_cpl *cpl, uint32_t cdw0, uint16_t sqhd, uint16_t sqid, uint16_t cid, uint16_t sc,
	uint16_t sct, bool phase)
{
	struct spdk_nvme_status cpl_status = { 0 };

	memset(cpl, 0, sizeof(*cpl));
	cpl->sqhd = sqhd;
	cpl->sqid = sqid;
	cpl->cid = cid;
	cpl->cdw0 = cdw0;
	cpl_status.sct = sct;
	cpl_status.sc = sc;
	cpl_status.p = phase;
	cpl->status = cpl_status;
}

static uint32_t
fcq_room(const struct fcq *cq)	/* cq_free_slots() */
{
	return (__atomic_load_n(&cq->head, __ATOMIC_ACQUIRE) + cq->size - cq->tail - 1) % cq->size;
}

static uint32_t
cq_pass(struct vu_dma *d, struct fp_sq *q, struct fcq *cq, uint64_t now, uint16_t sqhd)
{
	struct fp_entry e;
	uint32_t n = 0;

	while (vu_fp_due(q, now) && fcq_room(cq) != 0 &&
	       vu_cqdma_post(d, q, now, cq->ring + cq->tail, sqhd, 1, cq->phase, &e)) {
		if (++cq->tail == cq->size) {
			cq->tail = 0;
			cq->phase = !cq->phase;
		}
		n++;
	}
	vu_dma_flush(d);
	vu_dma_reap(d);
	return n;
}

static void
settle(struct vu_dma *d)
{
	double t0 = now_s();

	while (d->e_done != d->e_head && now_s() - t0 < 10) {
		vu_dma_flush(d);
		vu_dma_reap(d);
	}
	CHECK(d->e_done == d->e_head);
}

static void
cq_sched(struct fp_sq *q, uint64_t *t, uint16_t cid)
{
	struct fp_entry e = { .cid = cid };

	CHECK(fp_schedule(q, ++*t, 0, &e) != UINT64_MAX);
}

static uint64_t
ev_ops(const struct vu_dma *d)	/* ops= of the evidence line */
{
	char buf[512];
	const char *p;

	vu_dma_evidence(d, buf, sizeof(buf));
	p = strstr(buf, " ops=");
	return p != NULL ? strtoull(p + 5, NULL, 10) : UINT64_MAX;
}

/* every byte of the staged CQE equals post_completion()'s, whatever the staging held */
static void
t_cqe_fill(void)
{
	static const uint32_t cdw0[] = { 0, 0xdeadbeef };
	static const uint16_t v16[] = { 0, 0x1234, 0xffff };
	static const uint16_t sc[] = { 0, 0x02, 0xff }, sct[] = { 0, 1, 7 };
	struct spdk_nvme_cpl got, want;
	unsigned a, b, c, s, t, p, bad = 0;

	g_name = "cqe-fill";
	for (a = 0; a < 2; a++) {
		for (b = 0; b < 3; b++) {
			for (c = 0; c < 3; c++) {
				for (s = 0; s < 3; s++) {
					for (t = 0; t < 3; t++) {
						for (p = 0; p < 2; p++) {
							memset(&got, 0xa5, sizeof(got));
							vu_cqe_fill(&got, cdw0[a], v16[b], v16[c] | 1, v16[(b + c) % 3], sc[s],
								    sct[t], p);
							ref_cpl(&want, cdw0[a], v16[b], v16[c] | 1, v16[(b + c) % 3], sc[s],
								sct[t], p);
							bad += memcmp(&got, &want, sizeof(got)) != 0;
						}
					}
				}
			}
		}
	}
	CHECK(bad == 0);
}

/* passes over an 8-slot CQ: post_completion()'s bytes slot by slot, the phase flips at each wrap */
static void
t_cq_bytes(const struct vu_dma_cfg *c)
{
	struct vu_dma *d = new_dma();
	struct fcq cq = { .ring = aligned_alloc(64, 8 * 16), .size = 8, .phase = true };
	struct spdk_nvme_cpl want;
	struct fp_sq q;
	uint64_t t = 0;
	uint32_t r, i, k = 0, sent = 0, n;
	bool ph = true;

	memset(cq.ring, 0, 8 * 16);
	CHECK(fp_sq_init(&q, 64, 1, 1, 0) == 0 && vu_dma_open(d, c) == 0);
	for (r = 0; r < 9; r++) {
		for (i = 0; i < 1 + r % 5; i++) {
			cq_sched(&q, &t, (uint16_t)(0x100 + sent++));
		}
		n = cq_pass(d, &q, &cq, UINT64_MAX, (uint16_t)(7 * r));
		CHECK(n == 1 + r % 5 && q.n == 0);
		settle(d);
		for (i = 0; i < n; i++) {
			ref_cpl(&want, 0, (uint16_t)(7 * r), 1, (uint16_t)(0x100 + k), SPDK_NVME_SC_SUCCESS,
				SPDK_NVME_SCT_GENERIC, ph);
			CHECK(memcmp(&cq.ring[cq.head], &want, 16) == 0);
			k++;
			if (++cq.head == cq.size) {
				cq.head = 0;
				ph = !ph;
			}
		}
	}
	CHECK(k == sent && cq.tail == cq.head && cq.phase == ph);
	vu_dma_close(d);
	CHECK(d->err == 0 && ev_ops(d) == sent);
	fp_sq_fini(&q);
	free(cq.ring);
	free(d);
}

/* a full backend defers: no pop, no tail advance; the deferred entries post on later passes, none lost or reordered */
static void
t_cq_full(const struct vu_dma_cfg *c)
{
	const uint32_t total = VU_DMA_ENTRIES + 5;
	struct vu_dma *d = new_dma();
	struct fcq cq = { .ring = aligned_alloc(64, 2048 * 16), .size = 2048, .phase = true };
	struct spdk_nvme_cpl want;
	struct fp_sq q;
	uint64_t t = 0;
	uint32_t i, n, posted, bad = 0;
	double t0;

	memset(cq.ring, 0, 2048 * 16);
	CHECK(fp_sq_init(&q, 2048, 1, 1, 0) == 0 && vu_dma_open(d, c) == 0);
	for (i = 0; i < total; i++) {
		cq_sched(&q, &t, (uint16_t)i);
	}
	posted = n = cq_pass(d, &q, &cq, UINT64_MAX, 3);
	CHECK(n == VU_DMA_ENTRIES && cq.tail == VU_DMA_ENTRIES && q.n == 5 && d->full_waits >= 1);	/* dsa: + the queue */
	for (t0 = now_s(); q.n != 0 && now_s() - t0 < 10;) {
		posted += cq_pass(d, &q, &cq, UINT64_MAX, 3);
	}
	settle(d);
	CHECK(posted == total && q.n == 0 && cq.tail == total);
	for (i = 0; i < total; i++) {
		ref_cpl(&want, 0, 3, 1, (uint16_t)i, SPDK_NVME_SC_SUCCESS, SPDK_NVME_SCT_GENERIC, true);
		bad += memcmp(&cq.ring[i], &want, 16) != 0;
	}
	CHECK(bad == 0);
	vu_dma_close(d);
	CHECK(d->err == 0 && ev_ops(d) == total);
	fp_sq_fini(&q);
	free(cq.ring);
	free(d);
}

/* end to end: a host thread polls the phase bit at its head, checks the whole entry, poisons bytes 0-7 for the
 * slot's next write and frees the slot; the producer posts only into free slots (cq_free_slots()) */
struct cq_e2e {
	struct fcq *cq;
	uint64_t n, rd, torn;
	int timeout;
};

static void *
cq_reader(void *arg)
{
	struct cq_e2e *x = arg;
	struct fcq *cq = x->cq;
	uint32_t head = 0;
	uint64_t k, w0, w1, spins;
	bool ph = true;
	double t0;

	for (k = 0; k < x->n; k++) {
		uint64_t *w = (uint64_t *)&cq->ring[head];

		for (spins = 0, t0 = now_s(); ((w1 = __atomic_load_n(&w[1], __ATOMIC_ACQUIRE)) >> 48 & 1) != ph; spins++) {
			if ((spins & 0xffff) == 0 && now_s() - t0 > 20) {
				x->timeout = 1;
				return NULL;
			}
		}
		w0 = __atomic_load_n(&w[0], __ATOMIC_RELAXED);
		/* bytes 8-15: sqhd (any), sqid 1, cid k, status SUCCESS with the phase */
		x->torn += w0 != 0 || (w1 >> 16 & 0xffff) != 1 || (w1 >> 32 & 0xffff) != (k & 0xffff) || (w1 >> 49) != 0;
		__atomic_store_n(&w[0], 0xa5a5a5a5a5a5a5a5ull, __ATOMIC_RELAXED);
		if (++head == cq->size) {
			head = 0;
			ph = !ph;
		}
		__atomic_store_n(&cq->head, head, __ATOMIC_RELEASE);
		__atomic_store_n(&x->rd, k + 1, __ATOMIC_RELEASE);
	}
	return NULL;
}

static void
t_cq_e2e(const struct vu_dma_cfg *c)
{
	struct vu_dma *d = new_dma();
	struct fcq cq = { .ring = aligned_alloc(64, 256 * 16), .size = 256, .phase = true };
	struct cq_e2e x = { .cq = &cq, .n = CQ_E2E_N };
	struct fp_sq q;
	uint64_t t = 0, sent = 0, posted = 0, passes = 0;
	pthread_t th;
	double t0 = now_s();

	memset(cq.ring, 0, 256 * 16);
	CHECK(fp_sq_init(&q, 512, 1, 1, 0) == 0 && vu_dma_open(d, c) == 0);
	CHECK(pthread_create(&th, NULL, cq_reader, &x) == 0);
	while (posted < x.n && !x.timeout && now_s() - t0 < 60) {
		for (; sent < x.n && q.n < 64 + passes % 200; sent++) {
			cq_sched(&q, &t, (uint16_t)sent);
		}
		posted += cq_pass(d, &q, &cq, UINT64_MAX, (uint16_t)passes++);
	}
	settle(d);
	pthread_join(th, NULL);
	vu_dma_close(d);
	printf("cq-e2e %s entries=%" PRIu64 " torn=%" PRIu64 " timeout=%d passes=%" PRIu64 " full_waits=%" PRIu64 "\n",
	       g_name, x.rd, x.torn, x.timeout, passes, d->full_waits);
	g_cq_entries += x.rd;
	g_cq_torn += x.torn;
	CHECK(!x.timeout && x.rd == x.n && posted == x.n && x.torn == 0 && d->err == 0 && ev_ops(d) == posted);
	fp_sq_fini(&q);
	free(cq.ring);
	free(d);
}

static void
t_cqdma(const char *name, const struct vu_dma_cfg *c)
{
	g_name = name;
	t_cq_bytes(c);
	t_cq_full(c);
	t_cq_e2e(c);
}

int
main(int argc, char **argv)
{
	struct vu_dma_cfg c = { 0 };
	struct vu_dma *d = new_dma();
	const char *wq = NULL;
	int i, phys = 0, split = 0;
	unsigned batch = 0;

	for (i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "--dsa") && i + 1 < argc) {
			wq = argv[++i];
		} else if (!strcmp(argv[i], "--phys")) {
			phys = 1;
		} else if (!strcmp(argv[i], "--split")) {
			split = 1;
		} else if (!strcmp(argv[i], "--split2")) {
			split = 2;
		} else if (!strcmp(argv[i], "--batch") && i + 1 < argc) {
			batch = (unsigned)atoi(argv[++i]);
		} else {
			fprintf(stderr, "usage: %s [--dsa <wq> [--phys] [--split] [--batch N]]\n", argv[0]);
			return 2;
		}
	}
	g_pagemap = open("/proc/self/pagemap", O_RDONLY);
	g_name = "open";
	c = (struct vu_dma_cfg){ (enum vu_dma_kind)9, NULL, 0, 0, 0, 0, 0 };
	CHECK(vu_dma_open(d, &c) == -EINVAL);
	c = (struct vu_dma_cfg){ VU_DMA_DSA, "/nonexistent/wq9.9", 0, 0, 0, 0, 0 };
	CHECK(vu_dma_open(d, &c) < 0);
	c = (struct vu_dma_cfg){ VU_DMA_DSA, "fake", 0, 1, 1, 0, 0 };	/* split needs a batch of 2 */
	CHECK(vu_dma_open(d, &c) == -EINVAL);
	free(d);

	c = (struct vu_dma_cfg){ VU_DMA_STORE, NULL, 0, 0, 0, 0, 0 };
	suite("store", &c, VU_DMA_MAX_LINES, 1);
	c.kind = VU_DMA_CLDEMOTE;
	suite("cldemote", &c, VU_DMA_MAX_LINES, 1);
	c.kind = VU_DMA_SWQ;
	suite("swq", &c, VU_DMA_MAX_LINES, 1);
#ifdef VU_DMA_TEST_FAKE
	c = (struct vu_dma_cfg){ VU_DMA_DSA, "fake", 0, 0, 1, 0, 0 };	/* split: whole lines even from an ascending writer */
	suite("dsa-fake-split", &c, VU_DMA_MAX_LINES, 1);
	c.split = 2;	/* fence on every commit copy */
	suite("dsa-fake-split2", &c, VU_DMA_MAX_LINES, 1);
	c = (struct vu_dma_cfg){ VU_DMA_DSA, "fake", 0, 4, 0, 0, 0 };	/* batches cut at 4 moves; no torn run: the
									 * ascending fake tears unsplit lines (F5) */
	suite("dsa-fake-b4", &c, 4, 0);
	t_fake_rules();
#endif
	t_prefault();
#ifdef VU_DMA_TEST_FAKE
	t_phys_close();
#endif
	t_cqe_fill();
	c = (struct vu_dma_cfg){ VU_DMA_STORE, NULL, 0, 0, 0, 0, 0 };
	t_cqdma("cq-store", &c);
	c.kind = VU_DMA_SWQ;
	t_cqdma("cq-swq", &c);
#ifdef VU_DMA_TEST_FAKE
	c = (struct vu_dma_cfg){ VU_DMA_DSA, "fake", 0, 0, 0, 0, 0 };
	t_cqdma("cq-dsa-fake", &c);
#endif
	if (wq != NULL) {
		c = (struct vu_dma_cfg){ VU_DMA_DSA, wq, phys, batch, split, 0, 0 };
		suite("dsa", &c, VU_DMA_MAX_LINES, 1);
	} else {
		printf("dsa: SKIP (no --dsa <wq>; runs on the node, Task 12)\n");
	}
	printf("VUDMA %s kinds=store,cldemote,swq%s%s commit_word_checks=%" PRIu64 " torn=%" PRIu64
	       " cq_entries=%" PRIu64 " cq_torn=%" PRIu64 "\n", g_fail ? "FAIL" : "PASS",
#ifdef VU_DMA_TEST_FAKE
	       ",dsa-fake",
#else
	       "",
#endif
	       wq != NULL ? ",dsa" : "", g_torn_lines, g_torn, g_cq_entries, g_cq_torn);
	return g_fail;
}
