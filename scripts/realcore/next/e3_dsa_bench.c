/* E3b step 3: core cost of MOVDIR64B into a real DSA dedicated work-queue portal (arm DWP)
 * and the no-op round trip. Plan: docs/superpowers/plans/2026-11-22-e3-direct-write-cost.md
 * Needs root (portal /dev/dsa/wq0.0, page frame numbers), hugepages, a dedicated user work
 * queue WITHOUT PASID and the IOMMU off: completion addresses are physical addresses.
 *
 *   e3_dsa_bench blind K CPU   -> 2^20 no-op descriptors, one MOVDIR64B each, no flow control.
 *                                 Every descriptor has its own completion record; records
 *                                 not written after 200 ms are counted as dropped (queue full).
 *   e3_dsa_bench rt D K CPU    -> 2^20 no-ops with at most D in flight (D <= queue size):
 *                                 before a slot is reused its completion record is polled.
 *                                 D = 1 gives the round-trip latency. Exit 1 unless all
 *                                 2^20 completion records read status 1 (success).
 * K as in e3_handoff_bench (multiply steps, or S<n> store-heavy work); cost = loop with the
 * submit minus the same loop without it.
 */
#define _GNU_SOURCE
#include <fcntl.h>
#include <immintrin.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include <x86intrin.h>

#define N (1ull << 20)
#define HUGE (2ull << 20)
#define REC_BYTES (N * 32)
#define ARR_WORDS (1ull << 23)
#define FLAG_CRAV_RCR 0x0cu   /* completion record address valid, request completion record */

struct desc { uint32_t pasid_priv, flags_op; uint64_t cpl_addr, rest[6]; } __attribute__((aligned(64)));
struct rec { volatile uint8_t status; uint8_t pad[31]; };

static uint64_t *g_arr;
static struct rec *g_rec;
static uint64_t g_phys[REC_BYTES / HUGE];   /* physical address of each huge page */
static void *g_portal;
static volatile uint64_t g_sink;

static double now_ns(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC_RAW, &t);
	return t.tv_sec * 1e9 + t.tv_nsec;
}

static inline __attribute__((always_inline)) uint64_t work(uint64_t x, uint64_t i, unsigned k, unsigned s)
{
	for (unsigned j = 0; j < k; j++)
		x = x * 6364136223846793005ull + i;
	for (unsigned j = 0; j < s; j++)
		g_arr[((x + j) * 0x9E3779B97F4A7C15ull) >> 41] += i;
	return x;
}

static inline uint64_t rec_phys(uint64_t r) { return g_phys[r * 32 / HUGE] + (r * 32) % HUGE; }

static __attribute__((noinline)) uint64_t loop_base(unsigned k, unsigned s)
{
	uint64_t x = 1;
	for (uint64_t i = 0; i < N; i++)
		x = work(x, i, k, s);
	return x;
}

static __attribute__((noinline)) uint64_t loop_blind(unsigned k, unsigned s)
{
	uint64_t x = 1;
	struct desc d = { .flags_op = FLAG_CRAV_RCR };   /* opcode 0 = no-op */
	for (uint64_t i = 0; i < N; i++) {
		x = work(x, i, k, s);
		d.cpl_addr = rec_phys(i);
		_movdir64b(g_portal, &d);
	}
	return x;
}

/* shortcut: the record is cleared by a plain store just before the weakly ordered MOVDIR64B,
 * no sfence; a completion lost to that order would show as the 1 s timeout below. */
static __attribute__((noinline)) uint64_t loop_rt(unsigned k, unsigned s, uint64_t depth, uint64_t *polls, uint64_t *bad)
{
	uint64_t x = 1, np = 0, nb = 0;
	struct desc d = { .flags_op = FLAG_CRAV_RCR };
	for (uint64_t i = 0; i < N + depth; i++) {
		struct rec *r = &g_rec[i % depth];
		if (i < N) x = work(x, i, k, s);
		if (i >= depth) {
			uint64_t p = 0;
			while (!r->status)
				if (++p > (1ull << 30)) { fprintf(stderr, "completion lost at op %llu\n", (unsigned long long)i); exit(1); }
			np += p;
			nb += r->status != 1;
			r->status = 0;
		}
		if (i < N) {
			d.cpl_addr = rec_phys(i % depth);
			_movdir64b(g_portal, &d);
		}
	}
	*polls = np; *bad = nb;
	return x;
}

int main(int argc, char **argv)
{
	int blind = argc == 4 && !strcmp(argv[1], "blind"), rt = argc == 5 && !strcmp(argv[1], "rt");
	if (!blind && !rt) { fprintf(stderr, "usage: %s blind K CPU | rt D K CPU\n", argv[0]); return 2; }
	const char *ks = argv[argc - 2];
	unsigned s = ks[0] == 'S' ? atoi(ks + 1) : 0, k = s ? 1 : atoi(ks);
	uint64_t depth = rt ? strtoull(argv[2], NULL, 0) : 0;
	if (rt && (depth < 1 || depth > 64)) { fprintf(stderr, "bad depth\n"); return 2; }
	cpu_set_t cs;
	CPU_ZERO(&cs);
	CPU_SET(atoi(argv[argc - 1]), &cs);
	if (sched_setaffinity(0, sizeof(cs), &cs)) { perror("sched_setaffinity"); return 2; }

	int fd = open("/dev/dsa/wq0.0", O_RDWR), pm = open("/proc/self/pagemap", O_RDONLY);
	if (fd < 0 || pm < 0) { perror("open wq or pagemap"); return 2; }
	g_portal = mmap(NULL, 4096, PROT_WRITE, MAP_SHARED | MAP_POPULATE, fd, 0);
	g_rec = mmap(NULL, REC_BYTES, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB | MAP_LOCKED, -1, 0);
	if (g_portal == MAP_FAILED || g_rec == MAP_FAILED) { perror("mmap portal or hugepages"); return 2; }
	memset(g_rec, 0, REC_BYTES);
	for (uint64_t p = 0; p < REC_BYTES / HUGE; p++) {   /* hugetlb pages do not move */
		uint64_t e;
		if (pread(pm, &e, 8, ((uintptr_t)g_rec + p * HUGE) / 4096 * 8) != 8 || !(e >> 63) || !(e & ((1ull << 55) - 1))) {
			fprintf(stderr, "no page frame number (need root)\n"); return 2;
		}
		g_phys[p] = (e & ((1ull << 55) - 1)) * 4096;
	}
	if (s) {
		if (posix_memalign((void **)&g_arr, 4096, ARR_WORDS * 8)) return 2;
		memset(g_arr, 0, ARR_WORDS * 8);
	}

	for (double w0 = now_ns(); now_ns() - w0 < 1e9;)   /* 1 s: let the core clock ramp up */
		loop_base(k ? k : 64, s);
	uint64_t b0 = __rdtsc();
	uint64_t xb = loop_base(k, s);
	uint64_t b1 = __rdtsc();
	double n0 = now_ns();
	uint64_t polls = 0, bad = 0, done = 0;
	uint64_t s0 = __rdtsc();
	uint64_t xs = blind ? loop_blind(k, s) : loop_rt(k, s, depth, &polls, &bad);
	uint64_t s1 = __rdtsc();
	double n1 = now_ns();
	g_sink = xb ^ xs;
	double base = (double)(b1 - b0) / N, sub = (double)(s1 - s0) / N, tpn = (s1 - s0) / (n1 - n0);
	if (blind) {
		usleep(200000);
		for (uint64_t i = 0; i < N; i++) { done += g_rec[i].status == 1; bad += g_rec[i].status > 1; }
		printf("mode=blind K=%s base_cyc=%.3f submit_cyc=%.3f delta_cyc=%.3f completed=%llu dropped=%llu bad_status=%llu "
		       "tsc_per_ns=%.4f\n", ks, base, sub, sub - base, (unsigned long long)done,
		       (unsigned long long)(N - done - bad), (unsigned long long)bad, tpn);
		return xb == xs ? 0 : 1;
	}
	printf("mode=rt depth=%llu K=%s base_cyc=%.3f submit_cyc=%.3f delta_cyc=%.3f ns_per_op=%.2f wait_polls_per_op=%.3f "
	       "bad_status=%llu tsc_per_ns=%.4f ok=%d\n", (unsigned long long)depth, ks, base, sub, sub - base,
	       (n1 - n0) / N, (double)polls / N, (unsigned long long)bad, tpn, xb == xs && !bad);
	return xb == xs && !bad ? 0 : 1;
}
