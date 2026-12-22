/* vfio_user_dma.c: completion delivery backend (contract and kinds: vfio_user_dma.h). Plan
 * docs/superpowers/plans/2026-12-02-iau2-timing-standin-dma.md Task 4.
 *
 * Sources for the DSA path (Intel DSA Architecture Specification, 341204-006, rev 3.0, June 2025; Linux
 * include/uapi/linux/idxd.h for the encodings, used as installed):
 *   3.3.1 shared WQ: ENQCMD, ZF = 1 is Retry; 3.3.2 dedicated WQ: MOVDIR64B, a descriptor sent to a full queue is
 *   dropped, so software counts what is in flight; 3.8 / 8.3.2 batch: opcode 0x01, a 64 B aligned array, at least 2
 *   descriptors unless GENCAP Batch1, at most the WQ's max batch size, its completion record written after all of
 *   the batch's; 3.9 / Table 8-3 bit 0 Fence: "processing of that descriptor will not start until all previous
 *   descriptors in the same batch are completed", without it a batch's descriptors run in any order, and a failure
 *   abandons the next fenced descriptor and the rest; reserved outside a batch;
 *   8.1.3 bit 1 Block On Fault (reserved unless the WQ enables it, and in a batch descriptor), bit 2 completion
 *   record address valid, bit 3 request completion record (0: the record is written only on an error, 3.6), bit 8
 *   Cache Control 1; 8.1.3.1 cache control 0-0-1 = write data to cache; 8.2 completion record 32 B aligned, status
 *   byte 0x01 = success (status & 0x7f); 5.8.1 status 0x03 / 0x04 page fault (partial completion, 3.13.2: block on
 *   fault 0), 0x05 a batch with a failed descriptor (the descriptor's own status only in its own record), 0x06 page
 *   fault on a batch's descriptor list;
 *   8.3.4 memory move: opcode 0x03, no alignment rules.
 * Kernel idxd character device (drivers/dma/idxd/cdev.c): one open of a dedicated queue at a time (EBUSY), the
 * limited portal is one page from mmap; a DSA 1.0 device without user_submission_safe needs CAP_SYS_RAWIO for that
 * mmap. Work queue attributes: Documentation/ABI/stable/sysfs-driver-dma-idxd (size, mode "dedicated" / "shared",
 * max_batch_size absent without batch support, block_on_fault). Portal write after a write barrier as
 * drivers/dma/idxd/submit.c (wmb before iosubmit_cmds512).
 */
#include "vfio_user_dma.h"
#include "vfio_user_text_pad.h"

#include <cpuid.h>
#include <errno.h>
#include <fcntl.h>
#include <immintrin.h>
#include <inttypes.h>
#include <linux/idxd.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include <x86intrin.h>

VU_TEXT_PAD64();	/* in libspdk_nvmf (Task 6): the objects linked after this one keep their 64 B phase */

#define VU_PG 4096u			/* x86 base page: /proc/self/pagemap is indexed by it */
#define VU_PAGES 8192u			/* addr_phys: page frame cache entries */
#define VU_WQ_MAX 16u
#define VU_PFN_MASK ((1ull << 55) - 1)	/* pagemap: bits 0-54 PFN, bit 63 present (admin-guide/mm/pagemap.rst) */
#ifndef MADV_POPULATE_WRITE
#define MADV_POPULATE_WRITE 23		/* linux/mman.h (asm-generic/mman-common.h); glibc < 2.35 lacks it */
#endif

struct vu_dma_page {
	uint64_t vp, pa;
};

/* One open work queue of this process, shared by every instance that names it */
struct vu_dma_wq {
	char path[128];
	int fd, refs, swq, fake;
	void *portal;
	uint32_t size, max_batch, bof;
	uint32_t occ;			/* dedicated queue: submissions in flight, all instances (atomic) */
};

static struct vu_dma_wq g_wq[VU_WQ_MAX];
static pthread_mutex_t g_wq_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_once_t g_once = PTHREAD_ONCE_INIT;
static uint64_t g_ns_mult;		/* ns = TSC ticks * g_ns_mult >> 32 */

#ifdef VU_DMA_TEST_FAKE
int vu_dma_fake_submit(const void *desc);	/* the test's fake device (tests/realcore/test_vfio_user_dma.c) */
void vu_dma_fake_poll(void);			/* runs it a step: on the caller's thread, from reap */
uint64_t (*vu_dma_fake_pagemap)(uint64_t vp);	/* set: the test's pagemap entries (the lab has no root: PFNs read 0) */
#endif

/* pagemap entry of virtual page vp: 0, or -1 when unreadable */
static int
vu_pm(const struct vu_dma *d, uint64_t vp, uint64_t *e)
{
#ifdef VU_DMA_TEST_FAKE
	if (vu_dma_fake_pagemap != NULL) {
		*e = vu_dma_fake_pagemap(vp);
		return 0;
	}
#endif
	return pread(d->pagemap, e, 8, (off_t)(vp * 8)) == 8 ? 0 : -1;
}

static void
vu_tsc_calibrate(void)
{
	struct timespec a, b;
	uint64_t c0, c1;
	double ns;

	clock_gettime(CLOCK_MONOTONIC_RAW, &a);
	c0 = __rdtsc();
	do {
		clock_gettime(CLOCK_MONOTONIC_RAW, &b);
		ns = (b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec);
	} while (ns < 2e6);
	c1 = __rdtsc();
	g_ns_mult = (uint64_t)(ns * 4294967296.0 / (double)(c1 - c0));
}

static double
vu_now(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec * 1e-9;
}

static void
vu_lat(struct vu_dma *d, uint64_t t0)
{
	uint64_t dt = __rdtsc() - t0, b;

	dt = dt > 0xffffffffull ? 0xffffffffull : dt;
	b = (dt * g_ns_mult >> 32) / 4;
	d->lat[b < VU_DMA_LAT_BINS ? b : VU_DMA_LAT_BINS - 1]++;
	d->lat_n++;
}

/* One copy in commit order: per line positions 1-3, bytes 0-7, then bytes 8-15 by one release store (the C model's
 * iau2_line_store, vfio_user_iau2_core.h); a 16 B entry bytes 0-7, then 8-15. 8-byte words: the reader polls them. */
static void
vu_put(const uint8_t *stage, const struct vu_dma_entry *e)
{
	const uint8_t *s = stage + (size_t)e->line * 64;
	uint8_t *p = e->dst;
	unsigned l, i, n = e->len == 16 ? 1 : e->len / 64;
	uint64_t w;

	for (l = 0; l < n; l++, s += 64, p += 64) {
		for (i = 2; e->len != 16 && i < 8; i++) {
			memcpy(&w, s + 8 * i, 8);
			__atomic_store_n((uint64_t *)(p + 8 * i), w, __ATOMIC_RELAXED);
		}
		memcpy(&w, s, 8);
		__atomic_store_n((uint64_t *)p, w, __ATOMIC_RELAXED);
		memcpy(&w, s + 8, 8);
		__atomic_store_n((uint64_t *)(p + 8), w, __ATOMIC_RELEASE);
	}
}

/* CLDEMOTE (NP 0F 1C /0, CPUID.(EAX=7,ECX=0):ECX[25]): a hint in the NOP space, a NOP on CPUs without it; as
 * vfio_user_iau2.c iau2_cldemote */
static inline void
vu_cldemote(const void *p)
{
	__asm__ volatile("cldemote (%0)" : : "r"(p) : "memory");
}

/* ---- the software copier (swq) ---- */
static void *
vu_copier(void *arg)
{
	struct vu_dma *d = arg;
	const uint8_t *stage = d->stage;	/* read once: its line also holds the producer's counters */
	uint32_t done = 0, sub, idle = 0;

	for (;;) {
		sub = __atomic_load_n(&d->sub_pub, __ATOMIC_ACQUIRE);
		if (sub == done) {
			if (__atomic_load_n(&d->stop, __ATOMIC_ACQUIRE)) {
				return NULL;
			}
			if (++idle % 1024 == 0) {
				sched_yield();	/* lets it share a CPU with its producer */
			} else {
				_mm_pause();
			}
			continue;
		}
		for (; done != sub; done++) {
			vu_put(stage, &d->ent[done % VU_DMA_ENTRIES]);
		}
		__atomic_store_n(&d->done_pub, done, __ATOMIC_RELEASE);
	}
}

/* ---- DSA ---- */
static int
vu_sysfs(const char *wq, const char *attr, char *buf, size_t n)
{
	char p[256];
	FILE *f;

	snprintf(p, sizeof(p), "/sys/bus/dsa/devices/%s/%s", wq, attr);
	buf[0] = 0;
	if ((f = fopen(p, "r")) == NULL) {
		return -1;
	}
	if (fgets(buf, (int)n, f) == NULL) {
		buf[0] = 0;
	}
	fclose(f);
	return 0;
}

static int
vu_wq_init(struct vu_dma_wq *q, const char *path)
{
	const char *name = strrchr(path, '/');
	unsigned a = 0, b = 0, c = 0, dd = 0;
	char v[32];
	int rc;

	memset(q, 0, sizeof(*q));
	snprintf(q->path, sizeof(q->path), "%s", path);
#ifdef VU_DMA_TEST_FAKE
	if (strcmp(path, "fake") == 0) {
		q->fake = 1;
		q->size = 8;
		q->max_batch = 16;
		return 0;
	}
#endif
	name = name != NULL ? name + 1 : path;
	if ((q->fd = open(path, O_RDWR)) < 0) {
		return -errno;
	}
	rc = vu_sysfs(name, "size", v, sizeof(v)) == 0 ? 0 : -ENODEV;
	q->size = (uint32_t)strtoul(v, NULL, 0);
	vu_sysfs(name, "max_batch_size", v, sizeof(v));
	q->max_batch = (uint32_t)strtoul(v, NULL, 0);
	vu_sysfs(name, "block_on_fault", v, sizeof(v));
	q->bof = (uint32_t)strtoul(v, NULL, 0);
	vu_sysfs(name, "mode", v, sizeof(v));
	q->swq = strncmp(v, "shared", 6) == 0;
	__get_cpuid_count(7, 0, &a, &b, &c, &dd);
	if (rc == 0 && (q->size == 0 || !(c & bit_MOVDIR64B) || (q->swq && !(c & bit_ENQCMD)))) {
		rc = -ENOTSUP;
	}
	if (rc == 0) {
		q->portal = mmap(NULL, VU_PG, PROT_WRITE, MAP_SHARED | MAP_POPULATE, q->fd, 0);
		rc = q->portal == MAP_FAILED ? -errno : 0;
	}
	if (rc != 0) {
		close(q->fd);
	}
	return rc;
}

static int
vu_wq_get(const char *path, struct vu_dma_wq **out)
{
	struct vu_dma_wq *q = NULL;
	unsigned i;
	int rc = 0;

	pthread_mutex_lock(&g_wq_lock);
	for (i = 0; i < VU_WQ_MAX && q == NULL; i++) {
		if (g_wq[i].refs > 0 && strcmp(g_wq[i].path, path) == 0) {
			q = &g_wq[i];
		}
	}
	if (q == NULL) {
		for (i = 0; i < VU_WQ_MAX && g_wq[i].refs > 0; i++) {
		}
		rc = i == VU_WQ_MAX ? -ENOSPC : strlen(path) >= sizeof(g_wq[0].path) ? -ENAMETOOLONG :
		     vu_wq_init(&g_wq[i], path);
		q = rc == 0 ? &g_wq[i] : NULL;
	}
	if (q != NULL) {
		__atomic_add_fetch(&q->refs, 1, __ATOMIC_RELAXED);
	}
	pthread_mutex_unlock(&g_wq_lock);
	*out = q;
	return rc;
}

static void
vu_wq_put(struct vu_dma_wq *q)
{
	pthread_mutex_lock(&g_wq_lock);
	if (__atomic_sub_fetch(&q->refs, 1, __ATOMIC_RELAXED) == 0 && !q->fake) {
		munmap(q->portal, VU_PG);
		close(q->fd);
	}
	pthread_mutex_unlock(&g_wq_lock);
}

/* a dedicated queue's slot for one submission, below its size across every instance (spec 3.3.2: an overfull
 * dedicated queue drops the descriptor); a shared queue answers by ENQCMD's Retry instead */
static int
vu_wq_take(struct vu_dma_wq *q)
{
	uint32_t o = __atomic_load_n(&q->occ, __ATOMIC_RELAXED);

	if (q->swq) {
		return 1;
	}
	do {
		if (o >= q->size) {
			return 0;
		}
	} while (!__atomic_compare_exchange_n(&q->occ, &o, o + 1, 0, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED));
	return 1;
}

static void
vu_wq_give(struct vu_dma_wq *q)
{
	if (!q->swq) {
		__atomic_sub_fetch(&q->occ, 1, __ATOMIC_RELEASE);
	}
}

__attribute__((target("movdir64b,enqcmd"))) static int
vu_dsa_submit(struct vu_dma_wq *q, const struct dsa_hw_desc *desc)
{
#ifdef VU_DMA_TEST_FAKE
	if (q->fake) {
		return vu_dma_fake_submit(desc);
	}
#endif
	_mm_sfence();	/* staging, descriptors and the cleared record before the device reads them */
	if (q->swq) {
		return _enqcmd(q->portal, desc) ? -EAGAIN : 0;
	}
	_movdir64b(q->portal, desc);
	return 0;
}

/* physical address of va through the page frame cache (pagemap read on a miss); 0 = none (needs root) or full */
static uint64_t
vu_pa(struct vu_dma *d, const void *va)
{
	uint64_t vp = (uintptr_t)va / VU_PG, e;
	uint32_t h = (uint32_t)((vp * 0x9E3779B97F4A7C15ull) >> 51), i;	/* 13 bits: VU_PAGES */
	struct vu_dma_page *p;

	for (i = 0; i < VU_PAGES; i++, h = (h + 1) % VU_PAGES) {
		p = &d->pages[h];
		if (p->vp == 0 || (p->vp == vp && p->pa == 0)) {	/* pa 0: found unmapped by vu_dma_recheck, look again */
			if (vu_pm(d, vp, &e) != 0 || !(e >> 63) || (e & VU_PFN_MASK) == 0) {
				return 0;
			}
			p->vp = vp;
			p->pa = (e & VU_PFN_MASK) * VU_PG;
		}
		if (p->vp == vp) {
			return p->pa + (uintptr_t)va % VU_PG;
		}
	}
	return 0;
}

static uint64_t
vu_addr(struct vu_dma *d, const void *p)
{
	return d->cfg.addr_phys ? vu_pa(d, p) : (uint64_t)(uintptr_t)p;
}

static uint32_t
vu_need(const struct vu_dma *d, uint32_t len)	/* DSA work descriptors for one copy */
{
	return len == 16 ? 1 : len / 64 * (d->cfg.split ? 2u : 1u);
}

static void
vu_move(struct vu_dma *d, struct dsa_hw_desc *w, const uint8_t *src, uint8_t *dst, uint32_t len, uint32_t flags)
{
	uint64_t s = vu_addr(d, src), t = vu_addr(d, dst);

	memset(w, 0, sizeof(*w));	/* opcode 0: a no-op keeps the batch's shape (and Fence) when an address is missing */
	w->flags = flags;
	if (s == 0 || t == 0) {
		d->err++;
		return;
	}
	w->opcode = DSA_OPCODE_MEMMOVE;
	/* an error-only record (CRAV without RCR, 3.6): a page fault in a batch shows only there (5.8.1) */
	w->flags |= d->move_flags | IDXD_OP_FLAG_CRAV;
	w->completion_addr = vu_addr(d, d->wrecs + ((uint8_t *)w - d->descs) / 2);	/* 64 B descriptor -> 32 B record */
	w->src_addr = s;
	w->dst_addr = t;
	w->xfer_size = len;
}

static int
vu_dsa_flush(struct vu_dma *d)
{
	struct vu_dma_wq *q = d->wq;
	uint64_t shared = __atomic_load_n(&q->refs, __ATOMIC_RELAXED) > 1 || q->swq;

	while (d->e_sub != d->e_head) {
		uint32_t slot = d->b_head % VU_DMA_BATCHES, e, end, n = 0, na, l, k;
		struct dsa_hw_desc *w = (struct dsa_hw_desc *)(d->descs + (size_t)slot * VU_PG);
		struct dsa_hw_desc top __attribute__((aligned(64)));
		struct dsa_completion_record *cr = (struct dsa_completion_record *)(d->comps + (size_t)slot * 64);
		const struct vu_dma_entry *x;

		if (d->b_head - d->b_done == VU_DMA_BATCHES || !vu_wq_take(q)) {
			break;
		}
		for (end = d->e_sub; end != d->e_head && n + vu_need(d, d->ent[end % VU_DMA_ENTRIES].len) <= d->batch_max;
		     end++) {
			n += vu_need(d, d->ent[end % VU_DMA_ENTRIES].len);
		}
		n = 0;
		for (e = d->e_sub; d->cfg.split && e != end; e++) {	/* split: bytes 16-63 of every line first */
			x = &d->ent[e % VU_DMA_ENTRIES];
			for (l = 0; x->len != 16 && l < x->len / 64; l++) {
				vu_move(d, &w[n++], d->stage + (size_t)(x->line + l) * 64 + 16, x->dst + 64 * l + 16, 48, 0);
			}
		}
		na = n;
		/* whole copies, or (split) the bytes 0-15 copies behind one Fence on the first: it waits for all of the
		 * batch's earlier descriptors (3.9), the rest of the group runs in any order after it. One fence relies
		 * on in-order dispatch of batch members: DSA spec 341204-006 Table 8-3 bit 0 orders only the fenced
		 * descriptor, but DPDK's rte_ioat_fence() (drivers/raw/ioat/rte_idxd_rawdev_fns.h, rte_ioat_rawdev_fns.h)
		 * is one flag with "all before complete before all after" semantics; split=2 fences every copy instead */
		for (e = d->e_sub; e != end; e++) {
			x = &d->ent[e % VU_DMA_ENTRIES];
			k = x->len == 16 ? 1 : x->len / 64;
			for (l = 0; l < k; l++, n++) {
				vu_move(d, &w[n], d->stage + (size_t)(x->line + l) * 64, x->dst + 64 * l,
					x->len == 16 || d->cfg.split ? 16 : 64, na > 0 && (d->cfg.split == 2 || n == na) ? IDXD_OP_FLAG_FENCE : 0);
			}
		}
		__atomic_store_n(&cr->status, 0, __ATOMIC_RELAXED);
		if (n == 1) {	/* one move: no batch (a batch of 1 needs GENCAP Batch1) */
			top = w[0];
		} else {
			memset(&top, 0, sizeof(top));
			top.opcode = DSA_OPCODE_BATCH;
			top.desc_list_addr = vu_addr(d, w);
			top.desc_count = n;
		}
		top.flags |= IDXD_OP_FLAG_CRAV | IDXD_OP_FLAG_RCR;
		top.completion_addr = vu_addr(d, cr);	/* own pages: open translated them all */
		d->bat[slot].t0 = __rdtsc();
		if (vu_dsa_submit(q, &top) != 0) {
			break;	/* ENQCMD Retry: the copies stay unsubmitted */
		}
		d->bat[slot].end = end;
		d->bat[slot].nd = n;
		d->b_head++;
		d->batches++;
		d->ops += end - d->e_sub;
		d->wq_shared += shared;
		d->e_sub = end;
		d->full_flush = 0;
	}
	if (d->e_sub != d->e_head) {
		d->full_waits += !d->full_flush;
		d->full_flush = 1;
	}
	return (int)(d->e_head - d->e_sub);
}

static int
vu_phys_open(struct vu_dma *d)
{
	size_t off;

	d->pagemap = open("/proc/self/pagemap", O_RDONLY);
	if (d->pagemap < 0) {
		return -errno;
	}
	if ((d->pages = calloc(VU_PAGES, sizeof(*d->pages))) == NULL) {
		return -ENOMEM;
	}
	for (off = 0; off < d->region_len; off += VU_PG) {	/* page frames need CAP_SYS_ADMIN */
		if (vu_pa(d, d->region + off) == 0) {
			return -EPERM;
		}
	}
	return 0;
}

static int
vu_dsa_open(struct vu_dma *d, const struct vu_dma_cfg *c)
{
	uint32_t max;
	int rc = vu_wq_get(c->wq_path, &d->wq);

	if (rc != 0) {
		return rc;
	}
	max = d->wq->max_batch ? d->wq->max_batch : 1;	/* no max_batch_size: no batch support */
	d->batch_max = c->batch_max ? c->batch_max : 32;
	d->batch_max = d->batch_max < VU_DMA_DESC_MAX ? d->batch_max : VU_DMA_DESC_MAX;
	d->batch_max = d->batch_max < max ? d->batch_max : max;
	d->move_flags = IDXD_OP_FLAG_CC | (d->wq->bof && !c->addr_phys ? IDXD_OP_FLAG_BOF : 0);
	d->descs = d->region + (size_t)VU_DMA_LINES * 64;
	d->comps = d->descs + (size_t)VU_DMA_BATCHES * VU_PG;
	d->wrecs = d->comps + VU_PG;
	if (c->split && d->batch_max < 2) {
		return -ENOTSUP;
	}
	return c->addr_phys ? vu_phys_open(d) : 0;
}

/* ---- API ---- */
static void
vu_release(struct vu_dma *d)
{
	free(d->pages);
	d->pages = NULL;
	if (d->pagemap >= 0) {
		close(d->pagemap);
		d->pagemap = -1;
	}
	if (d->wq != NULL) {
		vu_wq_put(d->wq);
		d->wq = NULL;
	}
	if (d->b_done == d->b_head) {	/* else a late DMA could land in it: left mapped */
		munmap(d->region, d->region_len);
	}
	d->region = NULL;
}

int
vu_dma_open(struct vu_dma *d, const struct vu_dma_cfg *c)
{
	int rc = 0;

	if ((unsigned)c->kind > VU_DMA_DSA || (c->kind == VU_DMA_DSA && (c->wq_path == NULL || (c->split &&
			c->batch_max == 1)))) {
		return -EINVAL;
	}
	memset(d, 0, sizeof(*d));
	d->cfg = *c;
	d->pagemap = -1;
	pthread_once(&g_once, vu_tsc_calibrate);
	d->region_len = (size_t)VU_DMA_LINES * 64 + (c->kind == VU_DMA_DSA ? (size_t)VU_DMA_BATCHES * VU_PG + VU_PG +
			(size_t)VU_DMA_BATCHES * VU_DMA_DESC_MAX * 32 : 0);
	d->region = mmap(NULL, d->region_len, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_POPULATE |
			 (c->kind == VU_DMA_DSA && c->addr_phys ? MAP_LOCKED : 0), -1, 0);
	if (d->region == MAP_FAILED) {
		d->region = NULL;
		return -errno;
	}
	d->stage = d->region;
	if (c->kind == VU_DMA_SWQ) {
		rc = -pthread_create(&d->copier, NULL, vu_copier, d);
	} else if (c->kind == VU_DMA_DSA) {
		rc = vu_dsa_open(d, c);
	}
	if (rc != 0) {
		vu_release(d);
	}
	return rc;
}

void *
vu_dma_alloc(struct vu_dma *d, void *dst, uint32_t len)
{
	uint32_t n = len == 16 ? 1 : len / 64, pos = d->l_head % VU_DMA_LINES, skip, need;
	struct vu_dma_entry *e;

	if ((len != 16 && (len % 64 != 0 || n == 0 || n > VU_DMA_MAX_LINES)) ||
	    (uintptr_t)dst % (len == 16 ? 16 : 64) != 0 || (d->cfg.kind == VU_DMA_DSA && vu_need(d, len) > d->batch_max)) {
		d->err++;
		return NULL;
	}
	skip = pos + n > VU_DMA_LINES ? VU_DMA_LINES - pos : 0;	/* a copy's lines are contiguous */
	need = skip + n;
	if (d->e_head - d->e_done == VU_DMA_ENTRIES || d->l_head + need - d->l_done > VU_DMA_LINES) {
		d->full_waits += !d->full_alloc;
		d->full_alloc = 1;
		return NULL;
	}
	d->full_alloc = 0;
	e = &d->ent[d->e_head++ % VU_DMA_ENTRIES];
	e->dst = dst;
	e->len = len;
	e->line = (pos + skip) % VU_DMA_LINES;
	e->lines = need;
	d->l_head += need;
	return d->stage + (size_t)e->line * 64;
}

int
vu_dma_flush(struct vu_dma *d)
{
	const struct vu_dma_entry *x;
	uint64_t t0;
	uint32_t e, l;

	if (d->e_sub == d->e_head) {
		return 0;
	}
	switch (d->cfg.kind) {
	case VU_DMA_STORE:
	case VU_DMA_CLDEMOTE:
		t0 = __rdtsc();
		for (e = d->e_sub; e != d->e_head; e++) {
			x = &d->ent[e % VU_DMA_ENTRIES];
			vu_put(d->stage, x);
			for (l = 0; d->cfg.kind == VU_DMA_CLDEMOTE && l < (x->len == 16 ? 1u : x->len / 64); l++) {
				vu_cldemote((const uint8_t *)((uintptr_t)x->dst & ~(uintptr_t)63) + 64 * l);
			}
		}
		vu_lat(d, t0);
		break;
	case VU_DMA_SWQ:
		if (d->b_head - d->b_done == VU_DMA_BATCHES) {
			d->full_waits += !d->full_flush;
			d->full_flush = 1;
			return (int)(d->e_head - d->e_sub);
		}
		d->bat[d->b_head % VU_DMA_BATCHES] = (struct vu_dma_batch){ .t0 = __rdtsc(), .end = d->e_head };
		d->b_head++;
		__atomic_store_n(&d->sub_pub, d->e_head, __ATOMIC_RELEASE);	/* the staging the caller filled */
		d->full_flush = 0;
		break;
	default:
		return vu_dsa_flush(d);
	}
	d->batches++;
	d->ops += d->e_head - d->e_sub;
	d->e_sub = d->e_head;
	return 0;
}

static int
vu_is_pf(uint8_t s)	/* 5.8.1: page fault statuses */
{
	s &= DSA_COMP_STATUS_MASK;
	return s == DSA_COMP_PAGE_FAULT_NOBOF || s == DSA_COMP_PAGE_FAULT_IR || s == DSA_COMP_BATCH_PAGE_FAULT;
}

unsigned
vu_dma_reap(struct vu_dma *d)
{
	uint32_t start = d->e_done, end = d->e_done, done, slot, e, i;
	struct dsa_completion_record *cr, *r;
	uint8_t s;

	switch (d->cfg.kind) {
	case VU_DMA_STORE:
	case VU_DMA_CLDEMOTE:
		end = d->e_sub;
		break;
	case VU_DMA_SWQ:
		done = __atomic_load_n(&d->done_pub, __ATOMIC_ACQUIRE);
		for (; d->b_done != d->b_head && (int32_t)(done - d->bat[d->b_done % VU_DMA_BATCHES].end) >= 0; d->b_done++) {
			vu_lat(d, d->bat[d->b_done % VU_DMA_BATCHES].t0);
			end = d->bat[d->b_done % VU_DMA_BATCHES].end;
		}
		break;
	default:	/* in submission order: a later batch that finished first waits for the earlier one */
#ifdef VU_DMA_TEST_FAKE
		if (d->wq->fake) {
			vu_dma_fake_poll();
		}
#endif
		for (; d->b_done != d->b_head; d->b_done++) {
			slot = d->b_done % VU_DMA_BATCHES;
			cr = (struct dsa_completion_record *)(d->comps + (size_t)slot * 64);
			if ((s = __atomic_load_n(&cr->status, __ATOMIC_ACQUIRE)) == 0) {
				break;
			}
			if ((s & DSA_COMP_STATUS_MASK) != DSA_COMP_SUCCESS) {
				d->err++;
				d->pf += vu_is_pf(s);
				for (i = 0; (s & DSA_COMP_STATUS_MASK) == DSA_COMP_BATCH_FAIL && i < d->bat[slot].nd; i++) {
					r = (struct dsa_completion_record *)(d->wrecs + ((size_t)slot * VU_DMA_DESC_MAX + i) * 32);
					d->pf += vu_is_pf(r->status);
					r->status = 0;	/* written only on an error: clear for the slot's next batch */
				}
			}
			vu_wq_give(d->wq);
			vu_lat(d, d->bat[slot].t0);
			end = d->bat[slot].end;
		}
		break;
	}
	for (e = start; e != end; e++) {
		d->l_done += d->ent[e % VU_DMA_ENTRIES].lines;
	}
	d->e_done = end;
	return end - start;
}

static uint64_t
vu_pct(const struct vu_dma *d, unsigned q)
{
	uint64_t want = (d->lat_n * q + 99) / 100, cum = 0;
	unsigned b;

	for (b = 0; d->lat_n > 0 && b < VU_DMA_LAT_BINS; b++) {
		if ((cum += d->lat[b]) >= want) {
			return (uint64_t)b * 4;
		}
	}
	return 0;
}

int
vu_dma_evidence(const struct vu_dma *d, char *buf, size_t n)
{
	static const char *const kinds[] = { "store", "cldemote", "swq", "dsa" };

	return snprintf(buf, n, "kind=%s ops=%" PRIu64 " batches=%" PRIu64 " full_waits=%" PRIu64 " err=%" PRIu64
			" lat_p50_ns=%" PRIu64 " lat_p99_ns=%" PRIu64 " split=%d wq_shared=%" PRIu64 " pf=%" PRIu64
			" leak=%" PRIu64, kinds[d->cfg.kind & 3], d->ops, d->batches, d->full_waits, d->err, vu_pct(d, 50),
			vu_pct(d, 99), d->cfg.kind == VU_DMA_DSA ? d->cfg.split : 0, d->wq_shared, d->pf, d->leak);
}

/* MADV_POPULATE_WRITE: man madvise(2), since Linux 5.14, "Populate (prefault) page tables writable"; an older kernel
 * answers EINVAL (advice not valid): then one atomic add of 0 per page, a write fault that keeps the value (only the
 * device side writes these rings) */
int
vu_dma_prefault(struct vu_dma *d, void *addr, size_t len)
{
	uintptr_t a = (uintptr_t)addr & ~(uintptr_t)(VU_PG - 1), end = (uintptr_t)addr + len;

	if (d->cfg.kind != VU_DMA_DSA || len == 0 || madvise((void *)a, end - a, MADV_POPULATE_WRITE) == 0) {
		return 0;
	}
	if (errno != EINVAL) {
		return -errno;
	}
	for (; a < end; a += VU_PG) {
		__atomic_fetch_add((uint64_t *)a, 0, __ATOMIC_RELAXED);
	}
	return 0;
}

unsigned
vu_dma_recheck(struct vu_dma *d)
{
	struct vu_dma_page *p;
	unsigned i, moved = 0;
	uint64_t e;
	int rc;

	for (i = 0; d->pages != NULL && i < VU_PAGES; i++) {
		p = &d->pages[i];
		if (p->vp == 0 || p->pa == 0) {
			continue;
		}
		rc = vu_pm(d, p->vp, &e);
		if (rc == 0 && !(e >> 63)) {
			p->pa = 0;	/* no longer present (the host unmapped it): not an error, looked up again if used */
		} else if (rc != 0 || (e & VU_PFN_MASK) * VU_PG != p->pa) {
			moved++;	/* present on another frame (or unreadable): earlier copies went to the old one */
			p->pa = 0;
		}
	}
	d->err += moved;
	return moved;
}

void
vu_dma_close(struct vu_dma *d)
{
	double t0 = vu_now();

	if (d->region == NULL) {
		return;
	}
	while (d->e_done != d->e_head && vu_now() - t0 < 1.0) {
		vu_dma_flush(d);
		vu_dma_reap(d);
	}
	d->err += d->e_head - d->e_done;	/* copies that never finished */
	if (d->cfg.kind == VU_DMA_DSA && !d->wq->swq) {
		d->leak = d->b_head - d->b_done;	/* dedicated queue slots never given back (the device may hold them) */
	}
	if (d->cfg.kind == VU_DMA_SWQ) {
		__atomic_store_n(&d->stop, 1, __ATOMIC_RELEASE);
		pthread_join(d->copier, NULL);
	}
	vu_dma_recheck(d);	/* addr_phys: a page that moved got stale DMA */
	vu_release(d);
}
