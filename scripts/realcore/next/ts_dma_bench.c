/* ts_dma_bench.c: Gate F microbench of the IAU2 timing stand-in plan (docs/superpowers/plans/
 * 2026-12-02-iau2-timing-standin-dma.md, section 6 Gate F, Task 10). It drives the production delivery backend
 * spdk/lib/nvmf/vfio_user_dma.{c,h}, so it measures what the target uses. Raw code only where the backend has no
 * knob: the "DSA cache control off" variant of `land` clears IDXD_OP_FLAG_CC in the backend's move_flags after open.
 *
 * Build (any machine, CPUs 8-15):
 *   taskset -c 8-15 gcc -O2 -Wall -Wextra -Werror -march=native -I spdk/lib/nvmf -o ts_dma_bench \
 *       scripts/realcore/next/ts_dma_bench.c spdk/lib/nvmf/vfio_user_dma.c -lpthread
 * Node: run as root (DSA portals, pagemap) or with cap_sys_rawio (cl_dsa.sh setup). Without DSA use --kind store|swq.
 *
 * Usage: ts_dma_bench <rate|lat|torn|land|memfd> [--kind store|cldemote|swq|dsa] [--wq P1,P2,..] [--cpus C1,C2,..]
 *        [--phys] [--split 0|1|2] [--threads N] [--batches 1,4,8,16,32] [--secs S] [--count N] [--len 16|64|256]
 *        [--reps N] [--lines N] [--need-lines-per-s X]
 * Each mode prints one line:  TSDMA <mode> key=value ... PASS|FAIL   (rate: one line per batch size)
 * Gate F: F1 memfd, F2/F4 rate (--need-lines-per-s: F2 needs >= 1.43 x it, F4 submit ns/line <= 15 at batch >= 8),
 * F3 lat, F5 torn, F6 land. Exit status 0 when every printed line passed. */
#define _GNU_SOURCE
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <sys/prctl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include <x86intrin.h>
#include <linux/idxd.h>
#include "vfio_user_dma.h"

#define MAXL 64
static enum vu_dma_kind g_kind = VU_DMA_STORE;
static const char *g_wq[MAXL];
static int g_nwq, g_cpu[MAXL], g_ncpu, g_phys, g_split, g_threads = 1, g_len = 256, g_fail;
static long g_secs = 1, g_count = 1000000, g_reps = 20000, g_lines = 100000;
static double g_need, g_ns_per_tick;
static uint64_t g_2s;	/* TSC ticks in 2 s: the no-progress deadline */
static const char *g_mode = "";
static int g_cbase = 2;	/* swq copier of instance idx runs on cpu_at(g_cbase + idx) */
static unsigned g_batches[8] = { 1, 4, 8, 16, 32 }, g_nb = 5;

static void
calibrate(void)
{
	struct timespec a, b;
	uint64_t c0, c1;
	double ns;

	clock_gettime(CLOCK_MONOTONIC_RAW, &a);
	c0 = __rdtsc();
	do {
		clock_gettime(CLOCK_MONOTONIC_RAW, &b);
		ns = (b.tv_sec - a.tv_sec) * 1e9 + (b.tv_nsec - a.tv_nsec);
	} while (ns < 20e6);
	c1 = __rdtsc();
	g_ns_per_tick = ns / (double)(c1 - c0);
}

/* every wait loop carries a deadline (2 s without progress): a hang on the node costs booked hours */
static uint64_t
dl_new(void)
{
	return __rdtsc() + g_2s;
}

static void
dl_check(uint64_t dl)
{
	if (__rdtsc() > dl) {
		printf("TSDMA %s timeout FAIL\n", g_mode);
		fflush(stdout);
		_exit(3);
	}
}

static void
pin(int cpu)
{
	cpu_set_t s;

	CPU_ZERO(&s);
	CPU_SET(cpu, &s);
	if (sched_setaffinity(0, sizeof(s), &s) != 0) {
		fprintf(stderr, "pin cpu %d: %s\n", cpu, strerror(errno));
		exit(2);
	}
}

static int
cpu_at(int i)
{
	return g_cpu[i % g_ncpu];
}

static void *
region(size_t bytes)	/* zeroed, populated, 64 B aligned */
{
	void *p = mmap(NULL, bytes, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_POPULATE, -1, 0);

	if (p == MAP_FAILED) {
		perror("mmap");
		exit(2);
	}
	return p;
}

static int
dopen(struct vu_dma *d, int idx, void *buf, size_t len)
{
	struct vu_dma_cfg c = { .kind = g_kind, .wq_path = g_nwq ? g_wq[idx % g_nwq] : NULL, .addr_phys = g_phys,
				.batch_max = 32, .split = g_split };
	int rc = vu_dma_open(d, &c);

	if (rc == 0 && g_kind == VU_DMA_SWQ) {
		cpu_set_t s;

		CPU_ZERO(&s);
		CPU_SET(cpu_at(g_cbase + idx), &s);
		pthread_setaffinity_np(d->copier, sizeof(s), &s);
	}
	if (rc == 0 && buf != NULL) {
		rc = vu_dma_prefault(d, buf, len);
	}
	if (rc != 0) {
		fprintf(stderr, "vu_dma_open(kind=%d wq=%s): %s\n", g_kind, c.wq_path ? c.wq_path : "-", strerror(-rc));
	}
	return rc;
}

static void
drain(struct vu_dma *d)
{
	uint64_t dl = dl_new();

	while (d->e_done != d->e_head) {
		vu_dma_flush(d);
		if (vu_dma_reap(d)) {
			dl = dl_new();
		}
		dl_check(dl);
	}
}

/* one copy of len bytes at dst, every 8-byte word = v; batches by hand: *pend counts allocated-unflushed copies.
 * Returns 1 when backpressure was hit (alloc NULL or flush left work). */
static int
emit(struct vu_dma *d, void *dst, uint32_t len, uint64_t v, unsigned *pend, unsigned batch)
{
	uint64_t *s;
	int bp = 0;
	unsigned i;
	uint64_t dl = dl_new();

	while ((s = vu_dma_alloc(d, dst, len)) == NULL) {
		bp = 1;
		if (d->err > 0 && d->e_head == d->e_done) {
			fprintf(stderr, "alloc rejected (err=%lu)\n", (unsigned long)d->err);
			exit(2);
		}
		vu_dma_flush(d);
		if (vu_dma_reap(d)) {
			dl = dl_new();
		}
		dl_check(dl);
		*pend = 0;
	}
	for (i = 0; i < len / 8; i++) {
		s[i] = v;
	}
	if (++*pend >= batch) {
		if (vu_dma_flush(d) != 0) {
			bp = 1;
			dl = dl_new();
			while (vu_dma_flush(d) != 0) {
				if (vu_dma_reap(d)) {
					dl = dl_new();
				}
				dl_check(dl);
			}
		}
		*pend = 0;
	}
	return bp;
}

static int
cmp_d(const void *a, const void *b)
{
	double x = *(const double *)a, y = *(const double *)b;

	return x < y ? -1 : x > y;
}

static double
pct(double *v, long n, double p)
{
	if (n == 0) {
		return 0;
	}
	qsort(v, (size_t)n, sizeof(double), cmp_d);
	return v[(long)((double)(n - 1) * p)];
}

static const char *
verdict(int ok)
{
	g_fail |= !ok;
	return ok ? "PASS" : "FAIL";
}

static const char *kn(void) { static const char *const n[] = { "store", "cldemote", "swq", "dsa" }; return n[g_kind]; }

/* ---- rate ---- */
struct rt {
	int idx;
	unsigned batch;
	pthread_t th;
	double lines_s, sub_p50, sub_mean;
	uint64_t ops, err, fullw;
	int rc;
};
static pthread_barrier_t g_bar;

static void *
rate_thread(void *arg)
{
	struct rt *t = arg;
	struct vu_dma *d = aligned_alloc(64, sizeof(*d));
	enum { RING = 4096, SMAX = 1 << 20 };
	uint8_t *ring = region(RING * 64);
	double *smp = malloc(SMAX * sizeof(double));
	long ns = 0, n = 0;
	unsigned pend, j, idx = 0;
	uint64_t t0, t1, end, cyc = 0, lines = 0, start;
	int dirty;

	pin(cpu_at(t->idx));
	t->rc = d == NULL || smp == NULL || dopen(d, t->idx, ring, RING * 64);
	pthread_barrier_wait(&g_bar);
	if (t->rc) {
		return NULL;
	}
	start = __rdtsc();
	end = start + (uint64_t)((double)g_secs * 1e9 / g_ns_per_tick);
	for (n = 0; __rdtsc() < end; n++) {
		pend = 0;
		dirty = 0;
		t0 = __rdtsc();
		for (j = 0; j < t->batch; j++) {
			dirty |= emit(d, ring + (size_t)(idx++ % RING) * 64, 64, (uint64_t)n + 1, &pend, t->batch);
		}
		dirty |= vu_dma_flush(d) != 0;
		t1 = __rdtsc();
		if (!dirty) {
			cyc += t1 - t0;
			lines += t->batch;
			if (ns < SMAX) {
				smp[ns++] = (double)(t1 - t0) * g_ns_per_tick / t->batch;
			}
		}
		vu_dma_reap(d);
	}
	drain(d);
	t->lines_s = (double)d->ops / ((double)(__rdtsc() - start) * g_ns_per_tick * 1e-9);
	t->sub_mean = lines ? (double)cyc * g_ns_per_tick / (double)lines : 0;
	t->sub_p50 = pct(smp, ns, 0.5);
	vu_dma_close(d);
	t->ops = d->ops;
	t->err = d->err;
	t->fullw = d->full_waits;
	return NULL;
}

static void
mode_rate(void)
{
	unsigned bi, k;
	int th, bad;

	g_cbase = g_threads;
	for (bi = 0; bi < g_nb; bi++) {
		struct rt r[MAXL] = { { 0 } };
		double tot = 0, p50 = 0, mean = 0;
		uint64_t err = 0, fw = 0, ops = 0;
		int f2 = 1, f4 = 1;

		pthread_barrier_init(&g_bar, NULL, (unsigned)g_threads);
		for (th = 0; th < g_threads; th++) {
			r[th].idx = th;
			r[th].batch = g_batches[bi];
			pthread_create(&r[th].th, NULL, rate_thread, &r[th]);
		}
		for (th = 0, bad = 0; th < g_threads; th++) {
			pthread_join(r[th].th, NULL);
			bad |= r[th].rc;
			tot += r[th].lines_s;
			p50 = r[th].sub_p50 > p50 ? r[th].sub_p50 : p50;
			mean = r[th].sub_mean > mean ? r[th].sub_mean : mean;
			err += r[th].err;
			fw += r[th].fullw;
			ops += r[th].ops;
		}
		pthread_barrier_destroy(&g_bar);
		if (g_need > 0) {
			f2 = tot >= 1.43 * g_need;
		}
		f4 = g_batches[bi] < 8 || p50 <= 15.0;
		k = (unsigned)(!bad && err == 0 && ops > 0 && f2 && f4);
		printf("TSDMA rate kind=%s threads=%d batch=%u lines_per_s=%.0f submit_ns_per_line_p50=%.2f "
		       "submit_ns_per_line_mean=%.2f full_waits=%lu err=%lu need=%.0f F2=%s F4=%s %s\n", kn(), g_threads,
		       g_batches[bi], tot, p50, mean, (unsigned long)fw, (unsigned long)err, g_need,
		       g_need > 0 ? (f2 ? "ok" : "fail") : "na", g_batches[bi] < 8 ? "na" : (f4 ? "ok" : "fail"),
		       verdict(k));
	}
}

/* ---- lat ---- */
static void
mode_lat(void)
{
	struct vu_dma *d = aligned_alloc(64, sizeof(*d));
	uint8_t *buf = region(64 * 1024);
	double *v = malloc(g_reps * sizeof(double));
	char ev[400];
	long i;
	unsigned pend = 0;
	uint64_t t0, dl;
	int rc;

	pin(cpu_at(0));
	rc = dopen(d, 0, buf, 64 * 1024);
	for (i = 0; rc == 0 && i < g_reps; i++) {
		emit(d, buf + (size_t)(i % 1024) * 64, 64, (uint64_t)i + 1, &pend, 1000000);
		t0 = __rdtsc();
		dl = dl_new();
		while (vu_dma_flush(d) != 0) {
			dl_check(dl);
		}
		while (vu_dma_reap(d) == 0) {
			dl_check(dl);
		}
		v[i] = (double)(__rdtsc() - t0) * g_ns_per_tick;
	}
	if (rc == 0) {
		drain(d);
		vu_dma_close(d);
		vu_dma_evidence(d, ev, sizeof(ev));
		printf("TSDMA lat kind=%s reps=%ld p50_ns=%.1f p99_ns=%.1f err=%lu backend[%s] %s\n", kn(), g_reps,
		       pct(v, g_reps, 0.5), pct(v, g_reps, 0.99), (unsigned long)d->err, ev, verdict(d->err == 0));
	} else {
		printf("TSDMA lat kind=%s open_failed %s\n", kn(), verdict(0));
	}
}

/* ---- torn ----
 * A copy of len bytes at slot s is len/64 lines (a 16 B entry: one 2-word line); every word of copy i holds i+1. Each
 * line has its own commit word q[8l+1] (bytes 8-15); a line is torn when one of its other words (q[8l], counted also
 * in torn_pos0; q[8l+2..7]) is older than that line's commit word as the reader saw it. The reader follows the
 * writer (spins on the next expected copy's commit word and checks that line at once: the sensitive check) and also
 * sweeps one slot per followed copy (second counter). */
struct tn {
	uint8_t *ring;
	unsigned slots;
	uint32_t len;
	volatile int stop;
	uint64_t torn, torn_p0, lines_checked, sweep_torn, sweep_lines;
};

static int	/* 1 when the line at q (wl words, commit q[1]) is torn */
torn_line(const uint64_t *q, unsigned wl, uint64_t w, uint64_t *p0)
{
	unsigned i;
	int bad = 0;

	if (__atomic_load_n(&q[0], __ATOMIC_RELAXED) < w) {
		*p0 += 1;
		bad = 1;
	}
	for (i = 2; i < wl && !bad; i++) {
		bad = __atomic_load_n(&q[i], __ATOMIC_RELAXED) < w;
	}
	return bad;
}

static void *
torn_reader(void *arg)
{
	struct tn *t = arg;
	unsigned nl = t->len >= 64 ? t->len / 64 : 1, wl = t->len >= 64 ? 8 : 2, l, sw = 0;
	uint64_t ev = 1, w, w0, p0, dl;	/* ev: the least commit value the next copy shows */

	pin(cpu_at(1));
	for (;;) {
		const uint8_t *c = t->ring + (size_t)((ev - 1) % t->slots) * t->len;

		dl = dl_new();
		while ((w0 = __atomic_load_n((const uint64_t *)c + 1, __ATOMIC_ACQUIRE)) < ev) {
			if (t->stop) {
				return NULL;
			}
			dl_check(dl);
		}
		/* the writer may have lapped us: the slot of w0 */
		c = t->ring + (size_t)((w0 - 1) % t->slots) * t->len;
		for (l = 0; l < nl; l++) {
			const uint64_t *q = (const uint64_t *)(c + (size_t)l * 64);

			dl = dl_new();
			while ((w = __atomic_load_n(&q[1], __ATOMIC_ACQUIRE)) < w0) {
				dl_check(dl);	/* this line of the copy has not landed yet */
			}
			t->lines_checked++;
			p0 = 0;
			if (torn_line(q, wl, w, &p0)) {
				t->torn++;
				t->torn_p0 += p0;
			}
		}
		ev = w0 + 1;
		{	/* sweep: one slot per followed copy */
			const uint64_t *q = (const uint64_t *)(t->ring + (size_t)(sw++ % t->slots) * t->len);

			for (l = 0; l < nl; l++, q += wl) {
				if ((w = __atomic_load_n(&q[1], __ATOMIC_ACQUIRE)) != 0) {
					t->sweep_lines++;
					p0 = 0;
					t->sweep_torn += torn_line(q, wl, w, &p0);
					t->torn_p0 += p0;
				}
			}
		}
	}
}

static void
mode_torn(void)
{
	struct vu_dma *d = aligned_alloc(64, sizeof(*d));
	struct tn t = { .len = (uint32_t)g_len, .slots = g_len == 16 ? 65536 : 4096 };
	pthread_t rd;
	unsigned pend = 0;
	long i;
	char ev[400];
	int rc;

	t.ring = region((size_t)t.slots * t.len);
	pin(cpu_at(0));
	rc = dopen(d, 0, t.ring, (size_t)t.slots * t.len);
	if (rc != 0) {
		printf("TSDMA torn kind=%s open_failed %s\n", kn(), verdict(0));
		return;
	}
	pthread_create(&rd, NULL, torn_reader, &t);
	for (i = 0; i < g_count; i++) {
		emit(d, t.ring + (size_t)(i % t.slots) * t.len, t.len, (uint64_t)i + 1, &pend, 32);
	}
	vu_dma_flush(d);
	drain(d);
	t.stop = 1;
	pthread_join(rd, NULL);
	vu_dma_close(d);
	vu_dma_evidence(d, ev, sizeof(ev));
	printf("TSDMA torn kind=%s len=%d split=%d records=%ld line_writes=%ld lines_checked=%lu torn=%lu "
	       "torn_pos0_bytes0_7=%lu sweep_lines=%lu sweep_torn=%lu err=%lu backend[%s] %s\n",
	       kn(), g_len, g_split, g_count, g_count * (g_len / 64 > 0 ? g_len / 64 : 1), (unsigned long)t.lines_checked,
	       (unsigned long)t.torn, (unsigned long)t.torn_p0, (unsigned long)t.sweep_lines, (unsigned long)t.sweep_torn,
	       (unsigned long)d->err, ev, verdict(t.torn + t.sweep_torn == 0 && d->err == 0 && t.lines_checked > 0));
}

/* ---- land ----
 * Reader-side latency of the first read of a landed line (rdtsc between lfences), per variant. Lines are visited in a
 * permuted order (i * 7919 mod nlines) so that no prefetcher helps. The variants rotate LAND_ROT times in one
 * process and the verdict uses the medians of the per-rotation medians. Both threads spin 1 s first (E3: a cold clock
 * made the first variant look slow). */
#define LAND_ROT 5
#define LAND_LINES 16384u
struct ln {
	uint8_t *buf;
	long reps, bad;
	double *lat;
	int warm;
	_Alignas(64) volatile uint64_t go;
	_Alignas(64) volatile uint64_t ack;
};

static void
spin_1s(void)
{
	uint64_t e = __rdtsc() + (uint64_t)(1e9 / g_ns_per_tick);

	while (__rdtsc() < e) {
	}
}

static size_t
land_slot(long i)
{
	return (size_t)(((uint64_t)i * 7919u) % LAND_LINES) * 64;
}

static void *
land_reader(void *arg)
{
	struct ln *l = arg;
	long i;
	uint64_t t0, t1, v, dl;

	pin(cpu_at(1));
	if (l->warm) {
		spin_1s();
	}
	for (i = 1; i <= l->reps; i++) {
		dl = dl_new();
		while (__atomic_load_n(&l->go, __ATOMIC_ACQUIRE) != (uint64_t)i) {
			dl_check(dl);
		}
		_mm_lfence();
		t0 = __rdtsc();
		_mm_lfence();
		v = *(volatile uint64_t *)(l->buf + land_slot(i) + 8);
		_mm_lfence();
		t1 = __rdtsc();
		l->lat[i - 1] = (double)(t1 - t0) * g_ns_per_tick;
		l->bad += v != (uint64_t)i;
		__atomic_store_n(&l->ack, (uint64_t)i, __ATOMIC_RELEASE);
	}
	return NULL;
}

static double
land_one(enum vu_dma_kind kind, int nocc, int warm, long reps, long *bad)
{
	struct ln l = { .reps = reps, .warm = warm };
	struct vu_dma *d = aligned_alloc(64, sizeof(*d));
	pthread_t rd;
	unsigned pend = 0;
	long i;
	double r;
	uint64_t dl;
	enum vu_dma_kind save = g_kind;

	g_kind = kind;
	l.buf = region(LAND_LINES * 64);
	l.lat = malloc((size_t)reps * sizeof(double));
	pin(cpu_at(0));
	if (dopen(d, 0, l.buf, LAND_LINES * 64) != 0) {
		g_kind = save;
		return -1;
	}
	if (nocc) {
		d->move_flags &= ~(uint32_t)IDXD_OP_FLAG_CC;	/* backend has no knob for this bench-only variant */
	}
	pthread_create(&rd, NULL, land_reader, &l);
	if (warm) {
		spin_1s();
	}
	for (i = 1; i <= reps; i++) {
		emit(d, l.buf + land_slot(i), 64, (uint64_t)i, &pend, 1);
		drain(d);
		_mm_sfence();
		__atomic_store_n(&l.go, (uint64_t)i, __ATOMIC_RELEASE);
		dl = dl_new();
		while (__atomic_load_n(&l.ack, __ATOMIC_ACQUIRE) != (uint64_t)i) {
			dl_check(dl);
		}
	}
	pthread_join(rd, NULL);
	vu_dma_close(d);
	*bad += l.bad + (long)d->err;
	r = pct(l.lat, reps, 0.5);
	free(l.lat);
	g_kind = save;
	return r;
}

static void
mode_land(void)
{
	struct { const char *name; enum vu_dma_kind kind; int nocc; double m[LAND_ROT], med; } v[] = {
		{ "dsa_cc_on", VU_DMA_DSA, 0, { 0 }, 0 }, { "dsa_cc_off", VU_DMA_DSA, 1, { 0 }, 0 },
		{ "store_cldemote", VU_DMA_CLDEMOTE, 0, { 0 }, 0 }, { "other_core_cache", VU_DMA_STORE, 0, { 0 }, 0 },
		{ "swq", VU_DMA_SWQ, 0, { 0 }, 0 } };
	enum { NV = sizeof(v) / sizeof(v[0]) };
	long bad = 0;
	int r, k, ok = 1, use[NV];
	const char *f6 = "na";
	double on, cd, st;

	for (k = 0; k < NV; k++) {
		use[k] = v[k].kind == VU_DMA_DSA ? g_kind == VU_DMA_DSA : v[k].kind == VU_DMA_SWQ ? g_kind == VU_DMA_SWQ : 1;
	}
	for (r = 0; r < LAND_ROT; r++) {
		for (k = 0; k < NV; k++) {
			if (use[k]) {
				v[k].m[r] = land_one(v[k].kind, v[k].nocc, r == 0 && k == 0, g_reps, &bad);
			}
		}
	}
	for (k = 0; k < NV; k++) {
		if (use[k]) {
			v[k].med = pct(v[k].m, LAND_ROT, 0.5);
			ok &= v[k].med > 0 && v[k].m[0] > 0;
		}
	}
	on = v[0].med;
	cd = v[2].med;
	st = v[3].med;
	if (g_kind == VU_DMA_DSA) {
		f6 = on > 0 && on <= cd * 1.10 && on < st ? "ok" : "fail";
	}
	printf("TSDMA land reps=%ld rotations=%d", g_reps, LAND_ROT);
	for (k = 0; k < NV; k++) {
		if (use[k]) {
			printf(" %s_p50_ns=%.1f", v[k].name, v[k].med);
		}
	}
	printf(" bad=%ld F6=%s %s\n", bad, f6, verdict(ok && bad == 0 && strcmp(f6, "fail") != 0));
}

/* ---- memfd ---- */
#include <sys/syscall.h>
/* 4 MiB: 1024 pages, inside the backend's 8192-entry page frame cache (vfio_user_dma.c VU_PAGES) in phys mode; g_lines
 * line writes wrap this ring in passes */
#define MFD_LINES (1u << 16)

static void
mode_memfd(void)
{
	volatile uint64_t *shared = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
	int fd = (int)syscall(SYS_memfd_create, "tsdma", 0);
	long passes = (g_lines + MFD_LINES - 1) / MFD_LINES;
	pid_t pid, ppid = getpid();
	int st = 0;

	if (fd < 0 || ftruncate(fd, (off_t)MFD_LINES * 64) != 0 || shared == MAP_FAILED) {
		perror("memfd");
		exit(2);
	}
	pid = fork();
	if (pid == 0) {	/* the checker: its own mapping of the memfd, as a vfio-user client maps guest memory */
		const uint64_t *m = mmap(NULL, (size_t)MFD_LINES * 64, PROT_READ, MAP_SHARED | MAP_POPULATE, fd, 0);
		long p, j;
		unsigned w;
		uint64_t errs = 0, chk = 0;

		uint64_t dl;

		prctl(PR_SET_PDEATHSIG, SIGKILL);	/* never outlive the parent (a spinning orphan holds a CPU) */
		if (getppid() != ppid) {
			_exit(3);
		}
		pin(cpu_at(1));
		for (p = 1; p <= passes; p++) {
			dl = dl_new();
			while (shared[0] < (uint64_t)p) {
				if (shared[2] || getppid() != ppid) {
					_exit(3);
				}
				dl_check(dl);
			}
			__atomic_thread_fence(__ATOMIC_ACQUIRE);
			for (j = 0; j < (long)MFD_LINES; j++) {
				if (((p - 1) * MFD_LINES + j) >= g_lines) {
					break;
				}
				for (w = 0; w < 8; w++) {
					errs += m[(size_t)j * 8 + w] != (uint64_t)((p - 1) * MFD_LINES + j + 1);
				}
				chk++;
			}
			shared[5] = (uint64_t)p;
		}
		shared[1] = errs;
		shared[3] = chk;
		_exit(0);
	} else {
		struct vu_dma *d = aligned_alloc(64, sizeof(*d));
		uint8_t *m = mmap(NULL, (size_t)MFD_LINES * 64, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
		unsigned pend = 0;
		long p, j;
		char ev[400];
		int rc;

		pin(cpu_at(0));
		rc = dopen(d, 0, NULL, 0) ? -1 : vu_dma_prefault(d, m, (size_t)MFD_LINES * 64);
		if (rc != 0) {
			shared[2] = 1;
			waitpid(pid, &st, 0);
			printf("TSDMA memfd kind=%s setup_failed %s\n", kn(), verdict(0));
			return;
		}
		for (p = 1; p <= passes; p++) {
			for (j = 0; j < (long)MFD_LINES && (p - 1) * MFD_LINES + j < g_lines; j++) {
				emit(d, m + (size_t)j * 64, 64, (uint64_t)((p - 1) * MFD_LINES + j + 1), &pend, 32);
			}
			vu_dma_flush(d);
			drain(d);
			__atomic_thread_fence(__ATOMIC_RELEASE);
			shared[0] = (uint64_t)p;
			/* the next pass overwrites the ring: wait until the checker has finished this one */
			if (p < passes) {
				struct timespec ts = { 0, 2000000 };
				uint64_t dl = dl_new();

				while (shared[5] < (uint64_t)p) {
					nanosleep(&ts, NULL);
					dl_check(dl);
					if (waitpid(pid, &st, WNOHANG) == pid) {
						break;
					}
				}
			}
		}
		waitpid(pid, &st, 0);
		vu_dma_close(d);
		vu_dma_evidence(d, ev, sizeof(ev));
		printf("TSDMA memfd kind=%s lines=%ld checked=%lu errors=%lu parent_err=%lu backend[%s] %s\n", kn(),
		       g_lines, (unsigned long)shared[3], (unsigned long)shared[1], (unsigned long)d->err, ev,
		       verdict(WIFEXITED(st) && WEXITSTATUS(st) == 0 && shared[1] == 0 && d->err == 0 &&
			       shared[3] == (uint64_t)g_lines));
	}
}

static void
splitlist(char *s, const char **out, int *n)
{
	char *t;

	for (t = strtok(s, ","); t != NULL && *n < MAXL; t = strtok(NULL, ",")) {
		out[(*n)++] = t;
	}
}

int
main(int argc, char **argv)
{
	const char *mode = argc > 1 ? argv[1] : "";
	char defcpu[] = "8,9,10,11,12,13,14,15", *cl = NULL, *wl = NULL, *bl = NULL;
	const char *cp[MAXL];
	int i, n = 0;

	for (i = 2; i < argc; i++) {
		const char *a = argv[i], *v = i + 1 < argc ? argv[i + 1] : "";

		if (!strcmp(a, "--phys")) {
			g_phys = 1;
			continue;
		}
		if (i + 1 >= argc) {
			fprintf(stderr, "missing value for %s\n", a);
			return 2;
		}
		i++;
		if (!strcmp(a, "--kind")) {
			if (!strcmp(v, "store")) {
				g_kind = VU_DMA_STORE;
			} else if (!strcmp(v, "cldemote")) {
				g_kind = VU_DMA_CLDEMOTE;
			} else if (!strcmp(v, "swq")) {
				g_kind = VU_DMA_SWQ;
			} else if (!strcmp(v, "dsa")) {
				g_kind = VU_DMA_DSA;
			} else {
				fprintf(stderr, "unknown --kind %s (store|cldemote|swq|dsa)\n", v);
				return 2;
			}
		} else if (!strcmp(a, "--wq")) {
			wl = strdup(v);
		} else if (!strcmp(a, "--cpus")) {
			cl = strdup(v);
		} else if (!strcmp(a, "--split")) {
			g_split = atoi(v);
		} else if (!strcmp(a, "--threads")) {
			g_threads = atoi(v);
		} else if (!strcmp(a, "--batches")) {
			bl = strdup(v);
		} else if (!strcmp(a, "--secs")) {
			g_secs = atol(v);
		} else if (!strcmp(a, "--count")) {
			g_count = atol(v);
		} else if (!strcmp(a, "--len")) {
			g_len = atoi(v);
		} else if (!strcmp(a, "--reps")) {
			g_reps = atol(v);
		} else if (!strcmp(a, "--lines")) {
			g_lines = atol(v);
		} else if (!strcmp(a, "--need-lines-per-s")) {
			g_need = atof(v);
		} else {
			fprintf(stderr, "unknown option %s\n", a);
			return 2;
		}
	}
	splitlist(cl ? cl : defcpu, cp, &n);
	for (i = 0; i < n; i++) {
		g_cpu[i] = atoi(cp[i]);
	}
	g_ncpu = n;
	if (wl) {
		splitlist(wl, g_wq, &g_nwq);
	}
	if (bl) {
		const char *bp[MAXL];
		int nb = 0;

		splitlist(bl, bp, &nb);
		if (nb < 1 || nb > 8) {
			fprintf(stderr, "--batches takes 1 to 8 sizes\n");
			return 2;
		}
		for (i = 0; i < nb; i++) {
			g_batches[i] = (unsigned)atoi(bp[i]);
		}
		g_nb = (unsigned)nb;
	}
	if (g_threads < 1 || g_threads > MAXL || g_threads > g_ncpu || g_ncpu < 1 || (g_len != 16 && g_len != 64 && g_len != 256) ||
	    (g_kind == VU_DMA_DSA && !g_nwq) || (g_ncpu < 2 && strcmp(mode, "rate") && strcmp(mode, "lat"))) {
		fprintf(stderr, "bad arguments (dsa needs --wq; threads 1..%d and <= number of --cpus; len 16|64|256; "
			"torn|land|memfd need 2 cpus)\n", MAXL);
		return 2;
	}
	g_mode = mode;
	calibrate();
	g_2s = (uint64_t)(2e9 / g_ns_per_tick);
	if (!strcmp(mode, "rate")) {
		mode_rate();
	} else if (!strcmp(mode, "lat")) {
		mode_lat();
	} else if (!strcmp(mode, "torn")) {
		mode_torn();
	} else if (!strcmp(mode, "land")) {
		mode_land();
	} else if (!strcmp(mode, "memfd")) {
		mode_memfd();
	} else {
		fprintf(stderr, "usage: %s rate|lat|torn|land|memfd [options], see the file header\n", argv[0]);
		return 2;
	}
	return g_fail;
}
