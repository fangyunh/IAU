/* IAU2 RTL layout check: the generated constants (iau2_layout_gen.h, from iau2_layout.py) against the testbed ABI
 * (spdk_internal/iau2_abi.h, iau2_host.h), the C model's state byte and NVMe structures (spdk/nvme_spec.h).
 * Constants are compile-time asserts (counted when run); w0 packing, NVMe bitfields and the window vectors run.
 * Usage: check_layout <win_vectors.hex>; prints LAYOUT PASS checks=<n> packing=<ok>/<n> vectors=<n>. */
#include <inttypes.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "spdk_internal/iau2_abi.h"
#include "spdk_internal/iau2_host.h"
#include "../../../spdk/lib/nvmf/vfio_user_iau2_core.h"	/* IAU2_RS_*, IAU2_NONE */
#include "iau2_layout_gen.h"

/* verbatim copy of spdk/lib/nvmf/vfio_user_iau2_core.c line 13 (test_layout.py keeps the two equal) */
#define IAU2_STATUS(sc, dnr) ((uint16_t)((sc) << 1 | (dnr) << 15))

#define PACK_N 10000
#define VEC_N 4096

static unsigned checks, fails;

#define EQ(a, b) do { _Static_assert((a) == (b), #a " == " #b); checks++; } while (0)
#define RUN(c, ...) do { checks++; if (!(c)) { fails++; printf("LAYOUT FAIL " __VA_ARGS__); printf("\n"); } } while (0)

#define CK_PAIR(r, a) EQ(r, a);
#define CK_SHUT(r, a) EQ(RTL_OP_SHUTDOWN != (a), 1);
#define CK_STATUS(r, sc, dnr) EQ(r, IAU2_STATUS(sc, dnr));
#define CK_FIELD(off, f, T, m) EQ(off, offsetof(T, m)); EQ(f##_LSB, offsetof(T, m) * 8); \
	EQ(f##_W, sizeof(((T *)0)->m) * 8);

/* a bitfield set to all ones in a zeroed struct must cover exactly bits [LSB+W-1:LSB] */
#define CK_BITS(f, T, m) do { T v; uint8_t want[sizeof(T)] = {0}; memset(&v, 0, sizeof(v)); \
	v.m = (1ull << f##_W) - 1; for (unsigned i = f##_LSB; i < f##_LSB + f##_W; i++) want[i / 8] |= 1u << (i % 8); \
	RUN(memcmp(&v, want, sizeof(v)) == 0, "bitfield " #T "." #m " != [%d +: %d]", f##_LSB, f##_W); } while (0);

static uint64_t rs = 0x9E3779B97F4A7C15ull;
static uint64_t
rnd(void)
{
	rs ^= rs << 13;
	rs ^= rs >> 7;
	rs ^= rs << 17;
	return rs;
}

#define FLD(w, F) ((w) >> RTL_DESC_##F##_LSB & ((1ull << RTL_DESC_##F##_W) - 1))

/* one tuple: the RTL shift constants pack it as iau2_host_w0() does, and unpack it back */
static int
pack_ok(uint32_t op, uint32_t fl, uint32_t drive, uint32_t count, uint32_t idx, uint32_t nent)
{
	uint32_t ne = nent != 0 ? nent - 1 : 0;
	uint64_t w = (uint64_t)op << RTL_DESC_OP_LSB | (uint64_t)fl << RTL_DESC_FLAGS_LSB |
		     (uint64_t)drive << RTL_DESC_DRIVE_LSB | (uint64_t)(count - 1) << RTL_DESC_COUNT_LSB |
		     (uint64_t)idx << RTL_DESC_CB_IDX_LSB | (uint64_t)ne << RTL_DESC_NENT_LSB;
	uint64_t h = iau2_host_w0(op, fl, drive, count, idx, nent);

	return w == h && FLD(h, OP) == op && FLD(h, FLAGS) == fl && FLD(h, DRIVE) == drive &&
	       FLD(h, COUNT) == count - 1 && FLD(h, CB_IDX) == idx && FLD(h, NENT) == ne;
}

static int
write_vectors(const char *path)
{
	static const uint64_t base[] = { RTL_WIN_SQ, RTL_WIN_CQ, RTL_WIN_LIST, RTL_WIN_END };
	uint64_t a[VEC_N];
	unsigned n = 0, i;
	int k;
	FILE *f;

	for (i = 0; i < 4; i++) {	/* region edges */
		for (k = -2; k <= 2; k++) {
			a[n++] = base[i] + (uint64_t)(int64_t)k;
		}
	}
	for (i = 0; i < 3; i++) {	/* queue, slot and entry edges inside each region */
		uint64_t step = i == 0 ? (uint64_t)RTL_POS << RTL_WIN_SQ_ESZ_LOG2 :
				i == 1 ? (uint64_t)RTL_POS << RTL_WIN_CQ_ESZ_LOG2 : 1ull << RTL_WIN_PAGE_LOG2;
		uint64_t cnt = i == 2 ? RTL_WIN_SLOTS : RTL_WIN_QUEUES;
		uint64_t at[] = { 1, 2, cnt / 2, cnt - 1 };

		for (unsigned j = 0; j < 4; j++) {
			for (k = -1; k <= 1; k++) {
				a[n++] = base[i] + at[j] * step + (uint64_t)(int64_t)k;
			}
			a[n++] = base[i] + at[j] * step + step - 8;
		}
	}
	a[n++] = 0;
	a[n++] = UINT64_MAX;
	a[n++] = RTL_WIN_SQ | 1ull << 63;
	a[n++] = RTL_WIN_SQ << 1;
	a[n++] = RTL_WIN_SQ - 1 - (RTL_WIN_END - RTL_WIN_SQ);
	while (n < VEC_N) {	/* random: inside each region, around the window, anywhere */
		uint64_t r = rnd();

		switch (r % 5) {
		case 0: case 1: case 2:
			i = (unsigned)(r >> 3) % 3;
			a[n++] = base[i] + rnd() % (base[i + 1] - base[i]);
			break;
		case 3:
			a[n++] = RTL_WIN_SQ - (1ull << 28) + rnd() % (RTL_WIN_END - RTL_WIN_SQ + (2ull << 28));
			break;
		default:
			a[n++] = rnd();
		}
	}
	if ((f = fopen(path, "w")) == NULL) {
		perror(path);
		return -1;
	}
	for (i = 0; i < n; i++) {
		uint32_t idx = 0, ent = 0;
		enum iau2_win_region r = iau2_win_decode(a[i], &idx, &ent);

		fprintf(f, "%016" PRIx64 " %x %08x %08x\n", a[i], (unsigned)r, idx, ent);
	}
	return fclose(f) == 0 ? (int)n : -1;
}

int
main(int argc, char **argv)
{
	unsigned ok = 0, i;
	int nv;

	if (argc != 2) {
		fprintf(stderr, "usage: %s <win_vectors.hex>\n", argv[0]);
		return 2;
	}
	RTL_ABI_PAIRS(CK_PAIR)
	RTL_OP_PAIRS(CK_PAIR)
	RTL_OP_PAIRS(CK_SHUT)	/* the RTL-only op is no ABI op */
	EQ(RTL_OP_SHUTDOWN > IAU2_OP_DETACH, 1);
	RTL_STATUS_PAIRS(CK_STATUS)
	RTL_FIELD_PAIRS(CK_FIELD)
	RTL_BIT_PAIRS(CK_BITS)
	EQ(RTL_CORES_MAX * RTL_REG_STRIDE <= RTL_REG_DRV_BASE, 1);	/* the testbed's 32 blocks fit the core region */

	/* each w0 field alone at its maximum, then random tuples */
	RUN(pack_ok(0xFF, 0, 0, 1, 0, 0) && pack_ok(0, 0xFF, 0, 1, 0, 0) && pack_ok(0, 0, 0x7F, 1, 0, 0) &&
	    pack_ok(0, 0, 0, 0x10000, 0, 0) && pack_ok(0, 0, 0, 1, 0xFF, 0) && pack_ok(0, 0, 0, 1, 0, 0x10000),
	    "w0 single-field packing");
	for (i = 0; i < PACK_N; i++) {
		uint64_t r = rnd(), r2 = rnd();
		uint32_t nent = (uint32_t)(r2 % 3 == 0 ? 0 : 1 + (r2 >> 2) % 0x10000);

		ok += pack_ok(r & 0xFF, r >> 8 & 0xFF, r >> 16 & 0x7F, 1 + (uint32_t)(r >> 24 & 0xFFFF), r >> 40 & 0xFF, nent);
	}
	RUN(ok == PACK_N, "packing %u/%u", ok, PACK_N);

	nv = write_vectors(argv[1]);
	RUN(nv == VEC_N, "vectors %d written to %s", nv, argv[1]);
	if (fails != 0) {
		printf("LAYOUT FAIL checks=%u fails=%u\n", checks, fails);
		return 1;
	}
	printf("LAYOUT PASS checks=%u packing=%u/%u vectors=%d -> %s\n", checks, ok, PACK_N, nv, argv[1]);
	return 0;
}
