/* Calibration for 00-spin. The spin functions are copied from scripts/realcore/inv/patches/00-spin.diff
 * (the TSC source is rdtsc here, spdk_get_ticks() in SPDK). SPDK builds with CONFIG_ARCH=native:
 *   gcc -O2 -march=native -o inv_spin_calib inv_spin_calib.c
 * Cycles mode: perf stat -e cycles ./inv_spin_calib cycles 100000000 ; cycles_per_iter = cycles / N.
 * NS mode: ./inv_spin_calib ns <K ns> [N spins, default 1000000]
 *   prints the measured wall ns per spin (expect K plus a small fixed per-spin overhead). */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static uint64_t g_inv_spin_iters;
static uint64_t g_inv_spin_ns;
static uint64_t g_inv_spin_ticks;
static uint64_t g_tsc_hz;

static inline uint64_t spdk_get_ticks(void) { return __builtin_ia32_rdtsc(); }
static inline uint64_t spdk_get_ticks_hz(void) { return g_tsc_hz; }

static void __attribute__((noinline, cold))
inv_spin_cycles(void)
{
	uint64_t i, x = 0;

	__asm__ volatile("lfence" ::: "memory");
	for (i = 0; i < g_inv_spin_iters; i++) {
		__asm__ volatile("add $1, %0" : "+r"(x));
	}
	__asm__ volatile("lfence" ::: "memory");
}

static void __attribute__((noinline, cold))
inv_spin_ns(void)
{
	uint64_t t0;

	if (g_inv_spin_ticks == 0) {
		g_inv_spin_ticks = g_inv_spin_ns * spdk_get_ticks_hz() / 1000000000ULL;
	}
	t0 = spdk_get_ticks();
	while (spdk_get_ticks() - t0 < g_inv_spin_ticks) {
	}
}

static uint64_t
now_ns(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

int
main(int argc, char **argv)
{
	if (argc > 1 && strcmp(argv[1], "ns") == 0) {
		uint64_t k = (argc > 2) ? strtoull(argv[2], NULL, 10) : 20;
		uint64_t n = (argc > 3) ? strtoull(argv[3], NULL, 10) : 1000000ULL, i, t0, c0, t1, c1;

		t0 = now_ns(); c0 = spdk_get_ticks();
		while (now_ns() - t0 < 200000000ULL) {
		}
		t1 = now_ns(); c1 = spdk_get_ticks();
		g_tsc_hz = (c1 - c0) * 1000000000ULL / (t1 - t0);
		g_inv_spin_ns = k;
		t0 = now_ns();
		for (i = 0; i < n; i++) {
			inv_spin_ns();
		}
		t1 = now_ns();
		printf("tsc_hz=%llu k_ns=%llu n=%llu wall_ns_per_spin=%.2f\n", (unsigned long long)g_tsc_hz,
		       (unsigned long long)k, (unsigned long long)n, (double)(t1 - t0) / (double)n);
		return 0;
	}
	g_inv_spin_iters = (argc > 2) ? strtoull(argv[2], NULL, 10) : 100000000ULL;
	inv_spin_cycles();
	printf("iters=%llu\n", (unsigned long long)g_inv_spin_iters);
	return 0;
}
