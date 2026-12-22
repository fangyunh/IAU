/* IAU-next P4.3: unit test for spdk/lib/nvmf/vfio_user_iau_tile.c, the IAU tile engine core, with a model host
 * (descriptor ring, record ring, the D8 retry policy, credits) and a model SSD (an I/O SQ/CQ pair per route),
 * no SPDK runtime.
 * Cases a-u follow the P4 plan rev 2 Task P4.3 (j restored per A10: timeouts on a microsecond ts32, with a
 * wrap); extras: v (V9 stop, phase 1 of the two-phase detach), w (GCB d_head, resume positions, remap),
 * x (random soak at the A1 ring bound: one delivery per IO, engine slots == host credits, D and R never
 * overrun), y (the R-overflow tripwire), z (host, engine and SSD on three threads: the D20 orderings, also
 * under ThreadSanitizer), z2 / z3 (D-slot reuse ordered by the GCB d_head alone, CQ-slot reuse by the CQ-head
 * doorbell alone), z4 / z5 (P4.5 fix A, the private-ring rule: the final D fetch at the ring's last member's
 * detach for K = 1, 64, 65 unfetched descriptors, emit=false, a shared ring; the R ring at the A1 bound).
 * spill (P4.10b): the IAU_TILE_CTX_SPILL poll, vfio_user_iau_tile_spill.c; P4.10e: set_ctx's slot count and the
 * credits policy (a member armed with s = credits < entries hands out slots 0..s-1 only, so every spill line lies
 * in its s-slot block; members not armed keep all entries).
 * Run: bash tests/realcore/run_c_tests.sh engine6 */
#include "spdk/stdinc.h"
#include <pthread.h>
#include "spdk_internal/iau_tile_abi.h"
#include "vfio_user_iau_tile.h"
#include "vfio_user_iau_record.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

#define DMAX 1024	/* model D / R ring capacity (a case uses g_dn / g_rn entries) */
#define SMAX 256	/* model SSD SQ / CQ / echo capacity per route */
#define NM 3		/* model routes (members) */
#define NSID 7
#define SHIFT 9		/* 512 B LBAs */
#define FN(route) (0xF000ull + (route))

#define S_SQDEL iau_tile_status(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_ABORTED_SQ_DELETION, true)
#define S_ABRQ iau_tile_status(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_ABORTED_BY_REQUEST, true)
#define S_INVAL iau_tile_status(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_INVALID_FIELD, true)
#define S_NNR iau_tile_status(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false)
#define S_LBA iau_tile_status(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_LBA_OUT_OF_RANGE, true)
#define S_DNR 0x8000u

/* record fields */
#define RK(w) iau_tile_w2_kind((w)[2])
#define RF(w) iau_tile_w2_rflags((w)[2])
#define RR(w) iau_tile_w2_retries((w)[2])
#define RC0(w) iau_tile_w2_cdw0((w)[2])
#define RT(w) iau_tile_w3_tag((w)[3])
#define RRT(w) iau_tile_w3_route((w)[3])
#define RS(w) iau_tile_w3_status((w)[3])

static uint64_t g_rng = 0x2545F4914F6CDD1Dull;
static uint64_t rnd(void) { g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17; return g_rng; }

/* ---- the model host's rings (one group ring pair) ---- */
static uint64_t g_dmem[DMAX * 8] __attribute__((aligned(64)));
static struct iau_tile_rec g_r[DMAX] __attribute__((aligned(64)));
static uint32_t g_db;			/* GCB db[k].d_tail */
static uint64_t g_dhead;		/* GCB ring[k].d_head (engine-written) */
static uint64_t g_rcons;		/* the host's R-consumed count (y, x) */
static int g_use_rcons;
static uint32_t g_dn, g_rn, g_stride;
static uint32_t h_dtail, h_rhead;
static uint64_t h_dwritten, h_rtaken;
static uint8_t h_rphase;
static uint64_t g_now;			/* the injectable clock, us */
static uint8_t g_hgen[IAU_TILE_MAX_ROUTES];	/* the host's member gen per route: d0 cflags [15:13] of its descriptors */
static struct iau_eng6_ring R;

/* ---- the model SSD queues, one per route ---- */
struct mm {
	uint64_t sq[SMAX * 8];
	uint64_t cq[SMAX * 2];
	uint64_t echo[SMAX * 8];
	uint32_t sq_db, cq_db, sink;
	uint32_t ne, nce, s_head, s_cq_tail;
	uint8_t s_cq_phase;
	int live;
	struct iau_eng6_member m;
};
static struct mm g_mm[NM];

static struct iau_eng6_ring_cfg
rcfg(void)
{
	struct iau_eng6_ring_cfg c;

	memset(&c, 0, sizeof(c));
	c.gid = 3;
	c.k = 0;
	c.nk = 1;
	c.d = g_dmem;
	c.d_entries = g_dn;
	c.d_stride = g_stride;
	c.db = &g_db;
	c.d_head_out = &g_dhead;
	c.r = g_r;
	c.r_entries = g_rn;
	c.r_consumed = g_use_rcons ? &g_rcons : NULL;
	c.gcb_flags = g_use_rcons ? IAU_TILE_GCB_F_RCONS : 0;
	return c;
}

static void
fini_members(void)
{
	int i;

	for (i = 0; i < NM; i++) {
		if (g_mm[i].live) {
			iau_eng6_member_fini(&g_mm[i].m);
			g_mm[i].live = 0;
		}
	}
}

/* a fresh group ring pair whose engine and host start at D slot d0 / record r0 (monotonic positions) */
static void
reset_full(uint32_t dn, uint32_t rn, uint32_t stride, uint16_t nk, uint16_t k, uint64_t d0, uint64_t r0)
{
	struct iau_eng6_ring_cfg c;
	int i;

	fini_members();
	memset(g_mm, 0, sizeof(g_mm));
	for (i = 0; i < NM; i++) {
		g_mm[i].s_cq_phase = 1;
	}
	memset(g_dmem, 0, sizeof(g_dmem));
	memset(g_r, 0, sizeof(g_r));
	g_dn = dn;
	g_rn = rn;
	g_stride = stride;
	g_dhead = d0;
	g_rcons = r0;
	h_dtail = (uint32_t)(d0 % dn);
	h_dwritten = d0;
	g_db = h_dtail;
	h_rhead = (uint32_t)(r0 % rn);
	h_rtaken = r0;
	h_rphase = (uint8_t)(1u ^ ((r0 / rn) & 1u));
	g_now = 1000;
	memset(g_hgen, 0, sizeof(g_hgen));
	c = rcfg();
	c.nk = nk;
	c.k = k;
	c.d_seq0 = d0;
	c.r_seq0 = r0;
	CHECK(iau_eng6_ring_init(&R, &c) == 0);
}
static void reset(uint32_t dn, uint32_t rn) { reset_full(dn, rn, 64, 1, 0, 0, 0); }

static struct iau_eng6_member_cfg
mcfg(int i, uint16_t route, uint32_t ne, uint32_t credits)
{
	struct mm *x = &g_mm[i];
	struct iau_eng6_member_cfg c;

	memset(&c, 0, sizeof(c));
	c.route = route;
	c.qid = (uint16_t)(i + 1);
	c.ctrlr = 2;
	c.gen = 0;
	c.lba_shift = SHIFT;
	c.entries = ne;
	c.credits = credits;
	c.nsid = NSID;
	c.ssd_sq = x->sq;
	c.ssd_cq = x->cq;
	c.sq_entries = ne;
	c.cq_entries = ne;
	c.ssd_sq_db = &x->sq_db;
	c.ssd_cq_db = &x->cq_db;
	c.host_sink = &x->sink;
	c.echo = x->echo;
	return c;
}

static int
madd(int i, const struct iau_eng6_member_cfg *c)
{
	int rc;

	if (g_mm[i].live) {
		iau_eng6_member_fini(&g_mm[i].m);
		g_mm[i].live = 0;
	}
	rc = iau_eng6_member_init(&g_mm[i].m, c);
	if (rc != 0) {
		return rc;
	}
	g_mm[i].live = 1;
	g_mm[i].ne = c->entries;
	g_mm[i].nce = c->cq_entries;
	return iau_eng6_member_add(&R, &g_mm[i].m);
}

/* host: one descriptor at the tail; the six host words only (D5), or all eight (d3 / d7 garbage tests) */
static void
dput(uint32_t slot, const uint64_t d[8], int all)
{
	uint8_t *base = (uint8_t *)g_dmem + (size_t)slot * g_stride;
	unsigned i;

	for (i = 0; i < 8; i++) {
		int w = all && g_stride == 64 ? (int)i : iau_tile_word(g_stride, i);

		if (w >= 0 && (all || (i != 3 && i != 7))) {
			memcpy(base + 8 * (unsigned)w, &d[i], 8);
		}
	}
}
static void
dpush_all(const uint64_t d[8], int all)
{
	dput(h_dtail, d, all);
	h_dtail = (h_dtail + 1) % g_dn;
	h_dwritten++;
}
static void dpush(const uint64_t d[8]) { dpush_all(d, 0); }

static void
put_io_f(uint16_t route, uint8_t opc, uint8_t flags, uint16_t nlb, uint16_t cflags, uint64_t slba, uint64_t buf,
	 uint64_t fn, uint64_t arg)
{
	uint64_t d[8] = { iau_tile_d0(opc, (uint8_t)(flags & 0x0Fu), route, nlb,
				    (uint16_t)(cflags | iau_tile_cflags(0, route < IAU_TILE_MAX_ROUTES ? g_hgen[route] : 0))),
			  slba, buf, 0, 0, fn, arg, 0
			};

	dpush(d);
}
static void
put_io(uint16_t route, uint8_t opc, uint16_t nlb, uint64_t slba, uint64_t buf, uint64_t fn, uint64_t arg)
{
	put_io_f(route, opc, 0, nlb, 0, slba, buf, fn, arg);
}
static void
put_ctrl(uint8_t kind, uint16_t route, uint64_t d2, uint64_t d5, uint64_t d6)
{
	uint64_t d[8] = { iau_tile_d0_ctrl(kind, route, route < IAU_TILE_MAX_ROUTES ? g_hgen[route] : 0), 0, d2, 0, 0, d5, d6, 0 };

	dpush(d);
}
/* RAW: the header, then the host-built SQE as the next slot (64 B) */
static void
put_raw_hdr(uint16_t route, uint16_t cflags, uint64_t fn, uint64_t arg)
{
	uint64_t d[8] = { iau_tile_d0(0, IAU_TILE_K_RAW << IAU_TILE_F_KIND_SHIFT, route, 0,
				    (uint16_t)(cflags | iau_tile_cflags(0, route < IAU_TILE_MAX_ROUTES ? g_hgen[route] : 0))),
			  0, 0, 0, 0, fn, arg, 0
			};

	dpush(d);
}
static void
put_raw_sqe(const struct spdk_nvme_cmd *sqe)
{
	uint64_t s[8];

	memcpy(s, sqe, 64);
	dpush_all(s, 1);
}
static void
put_raw(uint16_t route, uint16_t cflags, const struct spdk_nvme_cmd *sqe, uint64_t fn, uint64_t arg)
{
	put_raw_hdr(route, cflags, fn, arg);
	put_raw_sqe(sqe);
}
static void ring(void) { __atomic_store_n(&g_db, h_dtail, __ATOMIC_RELEASE); }
static uint32_t eng(void) { return iau_eng6_ring_poll(&R, g_now); }

/* host: one record if present (load order per the contract: w3 acquire, then w2, then w0 / w1) */
static int
take(uint64_t w[4])
{
	const volatile struct iau_tile_rec *s = &g_r[h_rhead];
	uint64_t w2, w3 = iau_tile_rec_peek(s, &w2);

	if (!iau_tile_rec_ready(w3, h_rphase)) {
		return 0;
	}
	w[0] = s->w0;
	w[1] = s->w1;
	w[2] = w2;
	w[3] = w3;
	if (++h_rhead == g_rn) {
		h_rhead = 0;
		h_rphase ^= 1;
	}
	h_rtaken++;
	__atomic_store_n(&g_rcons, h_rtaken, __ATOMIC_RELEASE);
	return 1;
}
static int
none(void)
{
	uint64_t w[4];

	return !take(w);
}

/* SSD */
static struct spdk_nvme_cmd
sqe_at(int i, uint32_t pos)
{
	struct spdk_nvme_cmd c;

	memcpy(&c, &g_mm[i].sq[(size_t)pos * 8], 64);
	return c;
}
static struct spdk_nvme_cmd
echo_at(int i, uint32_t slot)
{
	struct spdk_nvme_cmd c;

	memcpy(&c, &g_mm[i].echo[(size_t)slot * 8], 64);
	return c;
}
/* every SQE up to the SQ doorbell */
static uint32_t
ssd_fetch(int i, uint16_t *cids, struct spdk_nvme_cmd *cmds)
{
	struct mm *x = &g_mm[i];
	uint32_t n = 0, db = __atomic_load_n(&x->sq_db, __ATOMIC_ACQUIRE);

	while (x->s_head != db) {
		struct spdk_nvme_cmd c = sqe_at(i, x->s_head);

		if (cids != NULL) {
			cids[n] = c.cid;
		}
		if (cmds != NULL) {
			cmds[n] = c;
		}
		n++;
		x->s_head = (x->s_head + 1) % x->ne;
	}
	return n;
}
/* one CQE: cdw0, then bytes 8-15 (sqhd, sqid, cid, status with the phase) as one release store */
static void
ssd_post_hd(int i, uint16_t cid, uint16_t st, uint32_t cdw0, uint16_t sqhd)
{
	struct mm *x = &g_mm[i];
	uint64_t *c = &x->cq[(size_t)x->s_cq_tail * 2];
	uint64_t hi = (uint64_t)sqhd | ((uint64_t)(i + 1) << 16) | ((uint64_t)cid << 32) |
		      ((uint64_t)((st & 0xFFFEu) | x->s_cq_phase) << 48);

	c[0] = cdw0;
	__atomic_store_n(&c[1], hi, __ATOMIC_RELEASE);
	if (++x->s_cq_tail == x->nce) {
		x->s_cq_tail = 0;
		x->s_cq_phase ^= 1;
	}
}
static void ssd_post(int i, uint16_t cid, uint16_t st, uint32_t cdw0) { ssd_post_hd(i, cid, st, cdw0, (uint16_t)g_mm[i].s_head); }

/* one IO end to end on route 0 / model queue 0, returning its tag and its record */
static uint16_t
io_round(uint16_t st, uint64_t arg, uint64_t w[4])
{
	uint16_t cid = 0xEEEE;

	put_io(0, SPDK_NVME_OPC_READ, 0, arg, 0x10000, FN(0), arg);
	ring();
	eng();
	CHECK(ssd_fetch(0, &cid, NULL) == 1);
	ssd_post(0, cid, st, 0);
	eng();
	CHECK(take(w));
	return cid;
}

static uint64_t
mstat(const struct iau_eng6_member *m, const char *key)
{
	unsigned i;

	for (i = 0; i < IAU_ENG6_MEMBER_NSTATS; i++) {
		if (strcmp(iau_eng6_member_stat_keys[i], key) == 0) {
			return iau_eng6_member_stat(&m->st, i);
		}
	}
	CHECK(0 && "unknown member key");
	return UINT64_MAX;
}

/* (a) registration refuses what the tile's registration refuses */
static void
case_a(void)
{
	struct iau_eng6_ring_cfg rc;
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member m;
	struct iau_eng6_ring r2;
	uint64_t w[4];

	reset(64, 64);
	rc = rcfg();
	rc.d_stride = 40;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);
	rc = rcfg();
	rc.d_entries = 3;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);
	rc = rcfg();
	rc.r_entries = IAU_ENG6_RING_MAX + 1;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);
	/* m2: at most 65536 entries, so w3.sqhd (the D index, informational) always fits its 16 bits */
	CHECK(IAU_ENG6_RING_MAX == 65536u);
	rc = rcfg();
	rc.d_entries = 65537;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);
	rc.d_entries = 65536;
	CHECK(iau_eng6_ring_init(&r2, &rc) == 0);
	rc = rcfg();
	rc.db = NULL;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);
	rc = rcfg();
	rc.d_head_out = NULL;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);
	rc = rcfg();
	rc.r = NULL;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);
	rc = rcfg();
	rc.d = NULL;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);
	rc = rcfg();
	rc.nk = 0;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);
	rc.nk = IAU_TILE_MAX_K + 1;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);
	rc.nk = 2;
	rc.k = 2;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);
	rc.k = 1;
	CHECK(iau_eng6_ring_init(&r2, &rc) == 0);
	rc = rcfg();
	rc.d_stride = 48;
	CHECK(iau_eng6_ring_init(&r2, &rc) == 0);
	CHECK(iau_eng6_ring_init(NULL, &rc) == -EINVAL && iau_eng6_ring_init(&r2, NULL) == -EINVAL);

	/* member registration (the coordinator's P4.2 re-review input: entries <= 4095, 0 < credits < entries) */
	c = mcfg(0, 0, 16, 15);
	CHECK(iau_eng6_member_init(&m, &c) == 0 && m.n_free == 16 && iau_eng6_inflight(&m) == 0);
	iau_eng6_member_fini(&m);
	c.credits = 0;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c.credits = 16;					/* == entries: the SSD SQ keeps one slot empty */
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c.credits = 21;					/* > entries */
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c = mcfg(0, 0, 16, 15);
	c.cq_entries = 15;				/* credits > CQ capacity */
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c.cq_entries = 1;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c = mcfg(0, 0, 16, 15);
	c.entries = c.sq_entries = IAU_TILE_MAX_SLOTS + 1;	/* 4096: a tag would equal TAG_NONE */
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c.entries = c.sq_entries = 65536;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c.entries = c.sq_entries = c.cq_entries = IAU_TILE_MAX_SLOTS;
	c.credits = IAU_TILE_MAX_SLOTS - 1;
	CHECK(iau_eng6_member_init(&m, &c) == 0 && m.n_free == 4095);
	CHECK(((uintptr_t)m.prp & 255u) == 0);		/* 256 B-aligned per-slot PRP lists */
	iau_eng6_member_fini(&m);
	c = mcfg(0, 0, 16, 15);
	c.sq_entries = 8;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c = mcfg(0, 0, 16, 15);
	c.entries = c.sq_entries = 1;
	c.credits = 1;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c = mcfg(0, 0, 16, 15);
	c.nsid = 0;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c = mcfg(0, 0, 16, 15);
	c.lba_shift = 8;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c.lba_shift = 32;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c = mcfg(0, 0, 16, 15);
	c.gen = IAU_TILE_MEMBER_GEN_MASK + 1;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c = mcfg(0, IAU_TILE_MAX_ROUTES, 16, 15);
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c = mcfg(0, 0, 16, 15);
	c.qid = 0;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c.qid = IAU_TILE_QIDS;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c = mcfg(0, 0, 16, 15);
	c.echo = NULL;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c = mcfg(0, 0, 16, 15);
	c.ssd_sq = NULL;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c = mcfg(0, 0, 16, 15);
	c.ssd_cq_db = NULL;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c = mcfg(0, 0, 16, 15);
	c.host_sink = NULL;
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c = mcfg(0, 0, 16, 15);
	c.fault.err_every = 1;
	c.fault.err_status = 0;				/* "inject success": not an error */
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c.fault.err_status = S_NNR | 1;			/* a phase bit */
	CHECK(iau_eng6_member_init(&m, &c) == -EINVAL);
	c.fault.err_status = S_NNR;
	CHECK(iau_eng6_member_init(&m, &c) == 0);
	iau_eng6_member_fini(&m);
	CHECK(iau_eng6_member_init(NULL, &c) == -EINVAL && iau_eng6_member_init(&m, NULL) == -EINVAL);

	/* add: the route must belong to the ring (r mod K == k), once, with a new member gen (A15) */
	reset_full(64, 64, 64, 2, 1, 0, 0);
	c = mcfg(0, 2, 8, 4);				/* 2 mod 2 = 0: ring 0's */
	CHECK(madd(0, &c) == -EINVAL);
	c = mcfg(0, 3, 8, 4);
	CHECK(madd(0, &c) == 0 && R.route[3] == &g_mm[0].m && R.n == 1);
	c = mcfg(1, 3, 8, 4);
	CHECK(madd(1, &c) == -EEXIST && R.n == 1);
	CHECK(iau_eng6_member_add(&R, &g_mm[0].m) == -EINVAL);	/* already bound */
	CHECK(iau_eng6_member_detach(&R, &g_mm[0].m, true) == 1);	/* idle: only R_DETACHED */
	/* I2: the GONE member left the ring, its route keeps the need reserved until released */
	CHECK(R.route[3] == NULL && R.n == 0 && R.resv[3] == 4 && R.need_d == iau_tile_route_need_d(4) &&
	      R.need_r == iau_tile_route_need_r(4));
	c = mcfg(1, 3, 8, 4);				/* gen 0 again: a stale rejoin */
	CHECK(madd(1, &c) == -ESTALE && R.resv[3] == 4);
	c.gen = 1;					/* the rejoin replaces the reservation */
	CHECK(madd(1, &c) == 0 && R.route[3] == &g_mm[1].m && R.resv[3] == 0 && R.need_d == iau_tile_route_need_d(4));
	/* m8: slot gens start at the member gen, so a rejoined route's tags differ from the last incarnation's */
	CHECK(g_mm[1].m.slots[0].gen == 1 && g_mm[1].m.slots[7].gen == 1);
	CHECK(iau_eng6_route_release(&R, 3, 1) == -EBUSY && iau_eng6_route_release(&R, 5, 0) == -ENOENT &&
	      iau_eng6_route_release(&R, IAU_TILE_MAX_ROUTES, 0) == -EINVAL);
	CHECK(iau_eng6_member_detach(&R, &g_mm[1].m, true) == 1 && R.resv_gen[3] == 1);
	while (take(w)) {				/* both incarnations' R_DETACHED */
	}
	CHECK(iau_eng6_route_release(&R, 3, 0) == -ESTALE && R.resv[3] == 4);	/* H1: the older incarnation's */
	CHECK(iau_eng6_route_release(&R, 3, 1) == 0);
	CHECK(R.need_d == 0 && R.need_r == 0 && R.resv[3] == 0 && iau_eng6_route_release(&R, 3, 1) == -ENOENT);
	/* detach of a member that is not in this ring: refused, nothing done */
	c = mcfg(2, 1, 8, 4);
	CHECK(iau_eng6_member_init(&g_mm[2].m, &c) == 0);
	g_mm[2].live = 1;
	CHECK(iau_eng6_member_detach(&R, &g_mm[2].m, true) == -EINVAL && g_mm[2].m.state == IAU_ENG6_M_ACTIVE && none());
	fini_members();
}

/* (b) one read end to end: the SQE is the descriptor's (iau_tile_sqe_from_io) with tag 0 and the route's
 * nsid; one SSD SQ doorbell, one CQ-head doorbell; the record is the LOCKED packer's bytes */
static void
case_b(void)
{
	struct iau_eng6_member_cfg c;
	struct spdk_nvme_cmd s, want;
	struct iau_eng6_member *m = &g_mm[0].m;
	uint64_t w[4];
	uint16_t cid = 0xEEEE;
	uint8_t rec[32];

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	CHECK(eng() == 0 && g_dhead == 0);
	put_io(0, SPDK_NVME_OPC_READ, 7, 0x1122334455ull, 0x10000, 0xF1, 0xA1);
	ring();
	CHECK(eng() == 1);
	CHECK(g_mm[0].sq_db == 1 && g_dhead == 1 && R.d_idx == 1);
	s = sqe_at(0, 0);
	CHECK(s.opc == SPDK_NVME_OPC_READ && s.cid == 0 && s.nsid == NSID && s.cdw10 == 0x22334455u && s.cdw11 == 0x11u);
	CHECK(s.cdw12 == 7 && s.dptr.prp.prp1 == 0x10000 && s.dptr.prp.prp2 == 0 && s.fuse == 0 && s.cdw13 == 0);
	{
		const uint64_t d[8] = { iau_tile_d0(SPDK_NVME_OPC_READ, 0, 0, 7, 0), 0x1122334455ull, 0x10000, 0, 0, 0xF1, 0xA1, 0 };

		CHECK(iau_tile_sqe_from_io(d, 0, NSID, SHIFT, NULL, 0, &want) == 0 && memcmp(&s, &want, 64) == 0);
	}
	CHECK(ssd_fetch(0, &cid, NULL) == 1 && cid == 0);
	CHECK(eng() == 0 && none());
	ssd_post(0, cid, 0, 0xDEADBEEFu);
	CHECK(eng() == 1 && g_mm[0].cq_db == 1);
	CHECK(take(w));
	CHECK(w[0] == 0xF1 && w[1] == 0xA1 && w[2] == 0xDEADBEEFull);
	CHECK(RRT(w) == 0 && RT(w) == 0 && RS(w) == 0 && iau_tile_w3_phase(w[3]) == 1 && iau_tile_w3_sqhd(w[3]) == 1);
	CHECK(iau_tile_rec_fast(w[2], w[3], 1));
	iau_pack_moded_record(0xF1, 0xA1, 0xDEADBEEFull, iau_tile_w3(1, 0, 0, 0), 1, rec);
	CHECK(memcmp(&g_r[0], rec, 32) == 0);
	CHECK(m->st.io_fetched == 1 && m->st.sqes_written == 1 && m->st.cqes_consumed == 1 && m->st.rec_cpl == 1);
	CHECK(m->st.ssd_db_writes == 1 && m->st.cq_db_writes == 1 && iau_eng6_inflight(m) == 0 && m->n_parked == 0);
	CHECK(R.st.desc_fetched == 1 && R.st.d_slots == 1 && R.st.records_emitted == 1 && iau_eng6_ring_in_use(&R) == 0);
	CHECK(m->st.bad_cid == 0 && m->st.credit_stalls == 0 && m->st.sq_full_stalls == 0 && iau_eng6_member_foreign_db(m) == 0);
	/* d3 and d7 are defined ignored: garbage there changes nothing */
	{
		const uint64_t d[8] = { iau_tile_d0(SPDK_NVME_OPC_WRITE, IAU_TILE_F_FUA, 0, 3, 0), 99, 0x20000, ~0ull, 0, 0xF2,
					0xA2, 0x5A5A5A5A5A5A5A5Aull
				      };

		dpush_all(d, 1);
		ring();
		CHECK(eng() == 1);
		s = sqe_at(0, 1);
		CHECK(iau_tile_sqe_from_io(d, 1, NSID, SHIFT, NULL, 0, &want) == 0 && memcmp(&s, &want, 64) == 0);
		CHECK(s.cdw12 == (3u | (1u << 30)) && s.cid == 1);
	}
	fini_members();
}

/* (c) PRP: two pages -> PRP2 = the next page; beyond two pages -> PRP2 = the slot's own 256 B-aligned list;
 * buffers the contract refuses get a final INVALID_FIELD record and no SQE */
static void
case_c(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	struct spdk_nvme_cmd s;
	uint64_t w[4], *list;
	uint32_t k;

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	put_io(0, SPDK_NVME_OPC_READ, 15, 0, 0x10000, 1, 1);		/* 8 KiB, aligned */
	put_io(0, SPDK_NVME_OPC_WRITE, 31, 0, 0x10100, 2, 2);		/* 16 KiB at +0x100: 4 list entries */
	put_io(0, SPDK_NVME_OPC_READ, 255, 0, 0x10100, 3, 3);		/* 128 KiB at +0x100: 32 entries */
	ring();
	CHECK(eng() == 3 && m->st.sqes_written == 3);
	s = sqe_at(0, 0);
	CHECK(s.dptr.prp.prp1 == 0x10000 && s.dptr.prp.prp2 == 0x11000);
	s = sqe_at(0, 1);
	list = &m->prp[1 * IAU_TILE_PRP_MAX];
	CHECK(s.dptr.prp.prp1 == 0x10100 && s.dptr.prp.prp2 == (uint64_t)(uintptr_t)list && (s.dptr.prp.prp2 & 255u) == 0);
	CHECK(list[0] == 0x11000 && list[1] == 0x12000 && list[2] == 0x13000 && list[3] == 0x14000);
	s = sqe_at(0, 2);
	list = &m->prp[2 * IAU_TILE_PRP_MAX];
	CHECK(s.dptr.prp.prp2 == (uint64_t)(uintptr_t)list && list[0] == 0x11000 && list[31] == 0x11000 + 31 * 0x1000ull);
	CHECK((((uintptr_t)list) & 4095u) + 8 * IAU_TILE_PRP_MAX <= 4096);	/* a list never crosses a page */
	CHECK(none());
	/* refused by the builder: unaligned buffer, > 128 KiB, an opcode with no IO kind, a foreign nsid */
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x10002, 4, 4);
	put_io(0, SPDK_NVME_OPC_READ, 256, 0, 0x10000, 5, 5);
	put_io(0, SPDK_NVME_OPC_DATASET_MANAGEMENT, 1, 0, 0x10000, 6, 6);
	{
		uint64_t d[8] = { iau_tile_d0(SPDK_NVME_OPC_READ, 0, 0, 0, 0), 0, 0x10000, 0, NSID + 1, 7, 7, 0 };

		dpush(d);
	}
	ring();
	CHECK(eng() == 4 && m->st.sqes_written == 3 && m->st.rec_inval == 4 && iau_eng6_inflight(m) == 3);
	for (k = 4; k <= 7; k++) {
		CHECK(take(w) && w[0] == k && w[1] == k && RK(w) == IAU_TILE_R_CPL && RS(w) == S_INVAL &&
		      RT(w) == IAU_TILE_TAG_NONE && RF(w) == 0);
	}
	/* the route's own nsid in d4 is accepted */
	{
		uint64_t d[8] = { iau_tile_d0(SPDK_NVME_OPC_READ, 0, 0, 0, 0), 0, 0x10000, 0, NSID, 8, 8, 0 };

		dpush(d);
		ring();
		CHECK(eng() == 1 && m->st.sqes_written == 4 && sqe_at(0, 3).nsid == NSID);
	}
	CHECK(m->st.io_fetched == 8);
	fini_members();
}

/* (d) two routes on one ring: records carry their own route; one SSD doorbell per route per pass; a
 * credit stall on route 0 (the host over-submitted) holds route 1's later descriptor (one D ring: HOL) */
static void
case_d(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m0 = &g_mm[0].m, *m1 = &g_mm[1].m;
	uint16_t c0[8], c1[8];
	uint64_t w[4];

	reset(64, 64);
	c = mcfg(0, 0, 8, 2);
	CHECK(madd(0, &c) == 0);
	c = mcfg(1, 1, 8, 4);
	CHECK(madd(1, &c) == 0);
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(0), 10);
	put_io(1, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(1), 20);
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(0), 11);
	put_io(1, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(1), 21);
	ring();
	CHECK(eng() == 4 && m0->st.ssd_db_writes == 1 && m1->st.ssd_db_writes == 1);
	CHECK(g_mm[0].sq_db == 2 && g_mm[1].sq_db == 2);
	CHECK(ssd_fetch(0, c0, NULL) == 2 && ssd_fetch(1, c1, NULL) == 2);
	ssd_post(1, c1[0], 0, 0);
	ssd_post(0, c0[1], 0, 0);
	CHECK(eng() == 2);
	CHECK(take(w) && w[1] == 11 && RRT(w) == 0 && w[0] == FN(0));	/* list order: route 0 first */
	CHECK(take(w) && w[1] == 20 && RRT(w) == 1 && w[0] == FN(1));
	/* route 0 at its credits (2 in flight: c0[0] and a new one), then a third (over-submit) and route 1 */
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(0), 12);
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(0), 13);
	put_io(1, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(1), 22);
	ring();
	CHECK(eng() == 1 && m0->st.credit_stalls == 1 && iau_eng6_inflight(m0) == 2);
	CHECK(m1->st.sqes_written == 2 && iau_eng6_inflight(m1) == 1);		/* 22 waits behind 13 */
	CHECK(eng() == 0 && m0->st.credit_stalls == 2);
	ssd_post(0, c0[0], 0, 0);
	CHECK(eng() == 1 + 2 && m1->st.sqes_written == 3 && m0->st.sqes_written == 4);
	CHECK(take(w) && w[1] == 10 && none());
	fini_members();
}

/* (e) error -> PARKED record (rflags PARKED, retries 0), echo = the SQE rebuilt from the replay fields =
 * the original SQE; REISSUE -> the same SQE (same tag), retries 1, the success record has retries 1 (cdw1 != 0);
 * RELEASE frees with no record (a wrong-gen RELEASE is bad_ctrl); a RAW error parks (no echo) and a
 * REISSUE of the RAW tag is bad_ctrl + a final ABORTED_SQ_DELETION */
static void
case_e(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	struct spdk_nvme_cmd orig, e, raw;
	uint64_t w[4];
	uint16_t cid = 0xEEEE, cid2 = 0xEEEE;

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	put_io_f(0, SPDK_NVME_OPC_WRITE, IAU_TILE_F_FUA, 31, 0, 0x777, 0x10100, FN(0), 0xA1);	/* with a PRP list */
	ring();
	eng();
	CHECK(ssd_fetch(0, &cid, &orig) == 1 && cid == 0);
	ssd_post(0, cid, S_NNR, 0x55);
	CHECK(eng() == 1);
	CHECK(take(w) && w[0] == FN(0) && w[1] == 0xA1 && RC0(w) == 0x55 && RK(w) == IAU_TILE_R_CPL);
	CHECK(RF(w) == IAU_TILE_RF_PARKED && RR(w) == 0 && RT(w) == 0 && RS(w) == S_NNR && !iau_tile_rec_fast(w[2], w[3], 1));
	e = echo_at(0, 0);
	CHECK(memcmp(&e, &orig, 64) == 0);
	CHECK(m->n_parked == 1 && iau_eng6_inflight(m) == 1 && m->st.rec_err_parked == 1 && m->slots[0].state == IAU_ENG6_S_PARKED);
	/* REISSUE with the wrong gen: refused, still parked */
	put_ctrl(IAU_TILE_K_REISSUE, 0, iau_tile_tag(1, 0), 0, 0);
	put_ctrl(IAU_TILE_K_REISSUE, 0, iau_tile_tag(0, 0), 0, 0);
	ring();
	CHECK(eng() == 2 && m->st.bad_ctrl == 1 && m->st.reissues == 1 && m->n_parked == 0 && none());
	CHECK(ssd_fetch(0, &cid2, &e) == 1 && cid2 == 0 && memcmp(&e, &orig, 64) == 0 && m->st.sqes_written == 2);
	ssd_post(0, cid2, 0, 0x66);
	eng();
	CHECK(take(w) && w[1] == 0xA1 && RK(w) == IAU_TILE_R_CPL && RR(w) == 1 && RF(w) == 0 && RS(w) == 0 && RC0(w) == 0x66);
	CHECK(iau_tile_w2_cdw1(w[2]) != 0 && !iau_tile_rec_fast(w[2], w[3], 1));	/* a retried success goes cold */
	CHECK(iau_eng6_inflight(m) == 0 && m->slots[0].gen == 1 && m->st.rec_cpl == 1);
	/* a second error, then RELEASE (first with a stale gen): freed, no record */
	cid = io_round(S_LBA, 0xB1, w);
	CHECK(cid == 1 && RF(w) == IAU_TILE_RF_PARKED && RS(w) == S_LBA);
	put_ctrl(IAU_TILE_K_RELEASE, 0, iau_tile_tag(5, 1), 0, 0);
	ring();
	CHECK(eng() == 1 && m->st.bad_ctrl == 2 && m->n_parked == 1);
	put_ctrl(IAU_TILE_K_RELEASE, 0, cid, 0, 0);
	ring();
	CHECK(eng() == 1 && m->st.releases == 1 && m->n_parked == 0 && iau_eng6_inflight(m) == 0 && none());
	/* RAW error: parked, the echo slot is not written; REISSUE of a RAW slot -> bad_ctrl + final ABORTED */
	memset(&raw, 0, sizeof(raw));
	raw.opc = SPDK_NVME_OPC_WRITE;
	raw.nsid = NSID;
	raw.cdw13 = 0x1234;
	raw.dptr.prp.prp1 = 0x30000;
	raw.cid = 0x4321;
	memset(&g_mm[0].echo[2 * 8], 0xA5, 64);
	put_raw(0, 0, &raw, FN(0), 0xC1);
	ring();
	CHECK(eng() == 1 && m->st.raw_fetched == 1);
	CHECK(ssd_fetch(0, &cid, NULL) == 1 && cid == 2);
	ssd_post(0, cid, S_NNR, 0);
	eng();
	CHECK(take(w) && w[1] == 0xC1 && RF(w) == IAU_TILE_RF_PARKED && RT(w) == 2);
	CHECK(m->slots[2].state == IAU_ENG6_S_PARKED && (m->slots[2].flags & IAU_ENG6_F_RAW) != 0);
	e = echo_at(0, 2);
	CHECK(((const uint8_t *)&e)[0] == 0xA5 && ((const uint8_t *)&e)[63] == 0xA5);
	put_ctrl(IAU_TILE_K_REISSUE, 0, 2, 0, 0);
	ring();
	CHECK(eng() == 1 && m->st.bad_ctrl == 3 && m->st.reissues == 1 && m->st.sqes_written == 4);
	CHECK(take(w) && w[1] == 0xC1 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL && RT(w) == 2 && none());
	CHECK(iau_eng6_inflight(m) == 0 && m->n_parked == 0);
	fini_members();
}

/* (f) late abort (C1/DV5): busy X, X, Y; ABORT_COOKIE(X) is acked at once (ACK, cdw0 2, tag NONE) and
 * nothing else; the X CQEs (a success and an error) become final ABORTED_BY_REQUEST with their own cb; Y
 * completes normally; a second ABORT_COOKIE(X) marks nothing; a parked slot is never marked */
static void
case_f(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	uint64_t w[4];
	uint16_t cid[4];

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	put_io(0, SPDK_NVME_OPC_READ, 0, 1, 0x1000, 0xF1, 0x58);
	put_io(0, SPDK_NVME_OPC_READ, 0, 2, 0x1000, 0xF2, 0x58);
	put_io(0, SPDK_NVME_OPC_READ, 0, 3, 0x1000, 0xF3, 0x59);
	ring();
	eng();
	CHECK(ssd_fetch(0, cid, NULL) == 3);
	put_ctrl(IAU_TILE_K_ABORT_COOKIE, 0, 0x58, 0xAC, 0xAD);
	ring();
	CHECK(eng() == 1);
	CHECK(take(w) && w[0] == 0xAC && w[1] == 0xAD && RF(w) == IAU_TILE_RF_ACK && RC0(w) == 2 && RK(w) == IAU_TILE_R_CPL);
	CHECK(RT(w) == IAU_TILE_TAG_NONE && RS(w) == 0 && RRT(w) == 0 && none());
	CHECK(m->st.aborts == 1 && m->st.marked == 2 && m->st.rec_ack == 1 && iau_eng6_inflight(m) == 3);
	put_ctrl(IAU_TILE_K_ABORT_COOKIE, 0, 0x58, 0xAC, 0xAE);
	ring();
	eng();
	CHECK(take(w) && w[1] == 0xAE && RC0(w) == 0 && RF(w) == IAU_TILE_RF_ACK && none());
	ssd_post(0, cid[0], 0, 9);
	ssd_post(0, cid[1], S_LBA, 9);
	ssd_post(0, cid[2], 0, 9);
	CHECK(eng() == 3);
	CHECK(take(w) && w[0] == 0xF1 && w[1] == 0x58 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_ABRQ && RT(w) == cid[0]);
	CHECK(RF(w) == 0 && RC0(w) == 0);
	CHECK(take(w) && w[0] == 0xF2 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_ABRQ && RT(w) == cid[1] && RF(w) == 0);
	CHECK(take(w) && w[0] == 0xF3 && w[1] == 0x59 && RK(w) == IAU_TILE_R_CPL && RS(w) == 0 && RC0(w) == 9);
	CHECK(none() && iau_eng6_inflight(m) == 0 && m->st.rec_abort_req == 2 && m->st.rec_err_parked == 0);
	/* a parked slot cannot be marked */
	cid[0] = io_round(S_NNR, 0x5A, w);
	CHECK(RF(w) == IAU_TILE_RF_PARKED);
	put_ctrl(IAU_TILE_K_ABORT_COOKIE, 0, 0x5A, 0xAC, 0xAF);
	put_ctrl(IAU_TILE_K_ABORT_TAG, 0, cid[0], 0xAC, 0xB0);
	ring();
	eng();
	CHECK(take(w) && w[1] == 0xAF && RC0(w) == 0 && take(w) && w[1] == 0xB0 && RC0(w) == 0 && none());
	CHECK((m->slots[iau_tile_tag_slot(cid[0])].bits & IAU_ENG6_B_ABORT) == 0 && m->st.marked == 2);
	fini_members();
}

/* (g) ABORT_TAG checks the gen; ABORT_TAG of a free or out-of-range slot acks 0 and is not bad_ctrl;
 * ABORT_* on a FLUSHED route acks 0 */
static void
case_g(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	uint64_t w[4];
	uint16_t cid = 0xEEEE;

	reset(64, 64);
	c = mcfg(0, 0, 4, 3);
	CHECK(madd(0, &c) == 0);
	io_round(0, 1, w);				/* slot 0 now has gen 1 */
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, 0xF1, 0x77);	/* slot 1 */
	ring();
	eng();
	CHECK(ssd_fetch(0, &cid, NULL) == 1 && cid == 1);
	put_ctrl(IAU_TILE_K_ABORT_TAG, 0, iau_tile_tag(1, 1), 0xAC, 1);	/* wrong gen */
	put_ctrl(IAU_TILE_K_ABORT_TAG, 0, iau_tile_tag(1, 0), 0xAC, 2);	/* slot 0: free */
	put_ctrl(IAU_TILE_K_ABORT_TAG, 0, iau_tile_tag(0, 7), 0xAC, 3);	/* slot >= entries */
	put_ctrl(IAU_TILE_K_ABORT_TAG, 0, iau_tile_tag(0, 1), 0xAC, 4);	/* the busy slot */
	ring();
	CHECK(eng() == 4);
	CHECK(take(w) && w[1] == 1 && RC0(w) == 0 && take(w) && w[1] == 2 && RC0(w) == 0);
	CHECK(take(w) && w[1] == 3 && RC0(w) == 0 && take(w) && w[1] == 4 && RC0(w) == 1 && RF(w) == IAU_TILE_RF_ACK);
	CHECK(m->st.bad_ctrl == 0 && m->st.marked == 1 && m->st.aborts == 4);
	ssd_post(0, cid, 0, 0);
	eng();
	CHECK(take(w) && w[1] == 0x77 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_ABRQ && none());
	/* FLUSHED: acks 0, busy slots are not marked */
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, 0xF1, 0x78);
	put_ctrl(IAU_TILE_K_FLUSH, 0, 0, 0, 0);
	put_ctrl(IAU_TILE_K_ABORT_COOKIE, 0, 0x78, 0xAC, 5);
	put_ctrl(IAU_TILE_K_ABORT_TAG, 0, iau_tile_tag(1, 2), 0xAC, 6);
	ring();
	CHECK(eng() == 4 && m->state == IAU_ENG6_M_FLUSHED);
	CHECK(take(w) && w[1] == 5 && RC0(w) == 0 && RF(w) == IAU_TILE_RF_ACK && take(w) && w[1] == 6 && RC0(w) == 0);
	CHECK(none() && m->st.marked == 1 && (m->slots[2].bits & IAU_ENG6_B_ABORT) == 0);
	CHECK(ssd_fetch(0, &cid, NULL) == 1);
	ssd_post(0, cid, 0, 0);
	eng();
	CHECK(take(w) && w[1] == 0x78 && RK(w) == IAU_TILE_R_CPL && RS(w) == 0);
	fini_members();
}

/* (h) FLUSH with 2 busy and 1 parked: one final ABORTED_SQ_DELETION for the parked slot and no DETACHED;
 * the busy ones complete normally afterwards (an error CQE now: a final error record, not parked); an IO
 * and a RAW after FLUSH get an immediate final ABORTED (tag NONE, no SQE); a second FLUSH is bad_ctrl */
static void
case_h(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	struct spdk_nvme_cmd raw;
	uint64_t w[4];
	uint16_t cid[3], pc;

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	pc = io_round(S_NNR, 0xC0, w);			/* parked, tag 0 */
	CHECK(RF(w) == IAU_TILE_RF_PARKED);
	put_io(0, SPDK_NVME_OPC_READ, 0, 1, 0x1000, 0xF1, 0xA1);
	put_io(0, SPDK_NVME_OPC_READ, 0, 2, 0x1000, 0xF2, 0xA2);
	ring();
	eng();
	CHECK(ssd_fetch(0, cid, NULL) == 2);
	put_ctrl(IAU_TILE_K_FLUSH, 0, 0, 0, 0);
	ring();
	CHECK(eng() == 1 && m->state == IAU_ENG6_M_FLUSHED && m->st.flushes == 1);
	CHECK(take(w) && w[0] == FN(0) && w[1] == 0xC0 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL && RT(w) == pc);
	CHECK(RF(w) == 0 && none() && m->n_parked == 0 && iau_eng6_inflight(m) == 2 && m->st.rec_detached == 0);
	put_io(0, SPDK_NVME_OPC_READ, 0, 3, 0x1000, 0xF3, 0xA3);
	memset(&raw, 0, sizeof(raw));
	raw.opc = SPDK_NVME_OPC_WRITE;
	raw.nsid = NSID;
	put_raw(0, 0, &raw, 0xF4, 0xA4);
	put_ctrl(IAU_TILE_K_FLUSH, 0, 0, 0, 0);
	ring();
	CHECK(eng() == 3 && m->st.sqes_written == 3 && m->st.bad_ctrl == 1 && m->st.flushes == 2);
	CHECK(take(w) && w[0] == 0xF3 && w[1] == 0xA3 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL && RT(w) == IAU_TILE_TAG_NONE);
	CHECK(take(w) && w[0] == 0xF4 && w[1] == 0xA4 && RK(w) == IAU_TILE_R_ABORTED && RT(w) == IAU_TILE_TAG_NONE && none());
	CHECK(ssd_fetch(0, NULL, NULL) == 0);
	ssd_post(0, cid[0], 0, 0);
	ssd_post(0, cid[1], S_NNR, 0);
	CHECK(eng() == 2);
	CHECK(take(w) && w[1] == 0xA1 && RK(w) == IAU_TILE_R_CPL && RS(w) == 0);
	CHECK(take(w) && w[1] == 0xA2 && RK(w) == IAU_TILE_R_CPL && RS(w) == S_NNR && RF(w) == 0 && none());
	CHECK(iau_eng6_inflight(m) == 0 && m->st.rec_err_final == 1 && m->st.rec_err_parked == 1 && m->st.rec_sqdel == 3);
	fini_members();
}

/* (i) detach (V9 phase 2) with 2 busy (one with a posted CQE), one the device model dropped (written, rung,
 * never fetched), 1 parked: the posted CQE drains as a normal record, the other busy ones get
 * ABORTED_SQ_DELETION, the parked slot is dropped (parked_dropped), then R_DETACHED; GONE; reap; a detach
 * without emit writes nothing */
static void
case_i(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	uint64_t w[4];
	uint16_t cid[3], pc;
	char line[IAU_ENG6_LINE_MAX];

	reset(128, 128);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	c = mcfg(1, 1, 16, 15);
	CHECK(madd(1, &c) == 0);
	pc = io_round(S_NNR, 0xC0, w);
	CHECK(RF(w) == IAU_TILE_RF_PARKED);
	put_io(0, SPDK_NVME_OPC_READ, 0, 1, 0x1000, 0xF1, 0xA1);
	put_io(0, SPDK_NVME_OPC_READ, 0, 2, 0x1000, 0xF2, 0xA2);
	ring();
	eng();
	CHECK(ssd_fetch(0, cid, NULL) == 2);
	put_io(0, SPDK_NVME_OPC_READ, 0, 3, 0x1000, 0xF3, 0xA3);	/* the device model will drop it */
	ring();
	eng();
	ssd_post(0, cid[0], 0, 0x11);				/* posted, not yet consumed */
	CHECK(iau_eng6_inflight(m) == 4);
	CHECK(iau_eng6_member_detach(&R, m, true) == 4);
	CHECK(take(w) && w[1] == 0xA1 && RK(w) == IAU_TILE_R_CPL && RS(w) == 0 && RC0(w) == 0x11);
	CHECK(take(w) && w[1] == 0xA2 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL && RT(w) == cid[1]);
	CHECK(take(w) && w[1] == 0xA3 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL);
	CHECK(take(w) && w[0] == 0 && w[1] == 0 && RK(w) == IAU_TILE_R_DETACHED && RS(w) == IAU_TILE_MARK_STATUS);
	CHECK(RT(w) == IAU_TILE_TAG_NONE && RRT(w) == 0 && none());
	CHECK(m->state == IAU_ENG6_M_GONE && m->sq == NULL && m->cq == NULL && m->echo == NULL && iau_eng6_inflight(m) == 0);
	CHECK(m->st.dropped_busy == 2 && m->st.parked_dropped == 1 && m->st.rec_detached == 1 && iau_eng6_ring_in_use(&R) == 0);
	CHECK(m->st.sqes_written == m->st.cqes_consumed - m->st.bad_cid + m->st.dropped_busy);
	(void)pc;
	CHECK(iau_eng6_member_detach(&R, m, true) == 0 && none());	/* GONE: no-op */
	iau_eng6_fmt_stats(line, sizeof(line), &R, m, 1);
	CHECK(strstr(line, " dropped_busy=2 parked_dropped=1 ") != NULL && strstr(line, " state=gone host_ssd_db=0") != NULL);
	/* unlinked at detach: descriptors for the route are orphans; the other route is untouched */
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, 0xF5, 0xA5);
	ring();
	CHECK(eng() == 1 && R.st.orphan_io == 1);
	CHECK(take(w) && w[1] == 0xA5 && RK(w) == IAU_TILE_R_ABORTED && RT(w) == IAU_TILE_TAG_NONE);
	CHECK(R.route[0] == NULL && R.n == 1 && R.resv[0] == 15 && R.need_d == 2 * iau_tile_route_need_d(15));
	CHECK(iau_eng6_route_release(&R, 0, 0) == 0);	/* the host's Delete I/O CQ (P4.4) */
	CHECK(R.route[0] == NULL && R.n == 1 && R.need_d == iau_tile_route_need_d(15) && R.need_r == iau_tile_route_need_r(15));
	/* detach without emit (the ring's memory is gone): no CQ access, no record */
	io_round(S_NNR, 0xD0, w);			/* fails: route 0 is gone; take its orphan record */
	CHECK(RK(w) == IAU_TILE_R_ABORTED);
	put_io(1, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(1), 0xE1);
	ring();
	eng();
	CHECK(ssd_fetch(1, cid, NULL) == 1);
	ssd_post(1, cid[0], 0, 0);
	g_mm[1].sink = 1;				/* m3: not even read without emit */
	CHECK(iau_eng6_member_detach(&R, &g_mm[1].m, false) == 0 && none());
	CHECK(g_mm[1].m.state == IAU_ENG6_M_GONE && g_mm[1].m.st.dropped_busy == 1 && g_mm[1].m.st.rec_detached == 0);
	CHECK(iau_eng6_member_foreign_db(&g_mm[1].m) == 0 && g_mm[1].m.st.cqes_consumed == 0);
	g_mm[1].sink = 0;
	/* an error CQE drained at detach of an ACTIVE route is a final error record (never parked, then dropped) */
	c = mcfg(2, 2, 16, 15);
	CHECK(madd(2, &c) == 0);
	put_io(2, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(2), 0xE2);
	ring();
	eng();
	CHECK(ssd_fetch(2, cid, NULL) == 1);
	ssd_post(2, cid[0], S_NNR, 0);
	g_mm[2].sink = 1;				/* a foreign CQ-head write, latched at detach */
	CHECK(iau_eng6_member_detach(&R, &g_mm[2].m, true) == 2 && iau_eng6_member_foreign_db(&g_mm[2].m) == 1);
	g_mm[2].sink = 0;
	CHECK(take(w) && w[1] == 0xE2 && RK(w) == IAU_TILE_R_CPL && RS(w) == S_NNR && RF(w) == 0);
	CHECK(take(w) && RK(w) == IAU_TILE_R_DETACHED && none());
	CHECK(g_mm[2].m.st.rec_err_final == 1 && g_mm[2].m.st.rec_err_parked == 0 && g_mm[2].m.st.parked_dropped == 0);
	fini_members();
}

/* (j) timeouts (D9, restored per A10): a timed command on a route with timeout_us gets exactly one
 * R_TIMEOUT once (now32 - ts32) >= timeout_us at a scan; scans run every IAU_ENG6_TMO_SCAN_US; notified
 * survives REISSUE; an untimed command or a route without timeout_us never times out; ts32 wraps safely */
static void
case_j(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	uint64_t w[4];
	uint16_t cid[4];
	uint64_t t0;

	reset(128, 128);
	c = mcfg(0, 0, 16, 15);
	c.timeout_us = 1000;
	CHECK(madd(0, &c) == 0);
	c = mcfg(1, 1, 16, 15);				/* timeout_us 0 */
	CHECK(madd(1, &c) == 0);
	g_now = t0 = 10000;
	put_io_f(0, SPDK_NVME_OPC_READ, 0, 0, IAU_TILE_CF_TMO, 1, 0x1000, 0xF1, 0xA1);	/* timed */
	put_io_f(0, SPDK_NVME_OPC_READ, 0, 0, 0, 2, 0x1000, 0xF2, 0xA2);		/* untimed */
	put_io_f(1, SPDK_NVME_OPC_READ, 0, 0, IAU_TILE_CF_TMO, 3, 0x1000, 0xF3, 0xA3);	/* timed, no timeout_us */
	ring();
	CHECK(eng() == 3 && m->slots[0].ts32 == (uint32_t)t0 && (m->slots[0].bits & IAU_ENG6_B_TMO) != 0);
	CHECK((m->slots[1].bits & IAU_ENG6_B_TMO) == 0 && (g_mm[1].m.slots[0].bits & IAU_ENG6_B_TMO) == 0);
	g_now = t0 + 950;				/* a scan: 950 < 1000 */
	CHECK(eng() == 0 && none());
	g_now = t0 + 1010;				/* due, but the next scan is at t0 + 1050 */
	CHECK(eng() == 0 && none());
	g_now = t0 + 1050;
	CHECK(eng() == 1);
	CHECK(take(w) && w[0] == 0xF1 && w[1] == 0xA1 && RK(w) == IAU_TILE_R_TIMEOUT && RS(w) == IAU_TILE_MARK_STATUS);
	CHECK(RT(w) == 0 && RR(w) == 0 && RF(w) == 0 && RRT(w) == 0 && none() && m->st.rec_timeout == 1);
	g_now = t0 + 5000;
	CHECK(eng() == 0 && none());
	g_now = t0 + 900000;
	CHECK(eng() == 0 && none() && g_mm[1].m.st.rec_timeout == 0);
	/* error -> REISSUE: notified kept, so no second notice; the success is the only final */
	CHECK(ssd_fetch(0, cid, NULL) == 2);
	ssd_post(0, cid[0], S_NNR, 0);
	eng();
	CHECK(take(w) && RF(w) == IAU_TILE_RF_PARKED && w[1] == 0xA1);
	put_ctrl(IAU_TILE_K_REISSUE, 0, cid[0], 0, 0);
	ring();
	eng();
	CHECK((m->slots[0].bits & IAU_ENG6_B_NOTIFIED) != 0 && m->slots[0].ts32 == (uint32_t)t0);
	g_now += 100000;
	CHECK(eng() == 0 && none());
	CHECK(ssd_fetch(0, cid + 2, NULL) == 1);
	ssd_post(0, cid[2], 0, 0);
	ssd_post(0, cid[1], 0, 0);
	eng();
	CHECK(take(w) && w[1] == 0xA1 && RR(w) == 1 && RK(w) == IAU_TILE_R_CPL && take(w) && w[1] == 0xA2 && none());
	/* a REISSUE of a command never notified keeps its first-issue stamp: it times out from t1, not from the
	 * re-issue */
	g_now = t0 = 2000000;
	put_io_f(0, SPDK_NVME_OPC_READ, 0, 0, IAU_TILE_CF_TMO, 1, 0x1000, 0xF1, 0xB1);
	ring();
	eng();
	CHECK(ssd_fetch(0, cid, NULL) == 1);
	ssd_post(0, cid[0], S_NNR, 0);
	g_now = t0 + 600;
	eng();
	CHECK(take(w) && RF(w) == IAU_TILE_RF_PARKED);
	put_ctrl(IAU_TILE_K_REISSUE, 0, cid[0], 0, 0);
	ring();
	eng();
	g_now = t0 + 1000;
	CHECK(eng() == 1 && take(w) && RK(w) == IAU_TILE_R_TIMEOUT && w[1] == 0xB1 && RR(w) == 1 && RT(w) == cid[0]);
	CHECK(ssd_fetch(0, cid, NULL) == 1);
	ssd_post(0, cid[0], 0, 0);
	eng();
	CHECK(take(w) && RK(w) == IAU_TILE_R_CPL && none());
	/* a parked slot never times out (the host holds its record) */
	g_now = t0 = 3000000;
	put_io_f(0, SPDK_NVME_OPC_READ, 0, 0, IAU_TILE_CF_TMO, 1, 0x1000, 0xF1, 0xC1);
	ring();
	eng();
	CHECK(ssd_fetch(0, cid, NULL) == 1);
	ssd_post(0, cid[0], S_NNR, 0);
	eng();
	CHECK(take(w) && RF(w) == IAU_TILE_RF_PARKED);
	g_now = t0 + 50000;
	CHECK(eng() == 0 && none());
	put_ctrl(IAU_TILE_K_RELEASE, 0, cid[0], 0, 0);
	ring();
	eng();
	fini_members();

	/* wrap: ts32 stamped 300 us before 2^32 us; 700 us later now32 has wrapped to 400 (< ts32) */
	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	c.timeout_us = 1000;
	CHECK(madd(0, &c) == 0);
	g_now = t0 = (1ull << 32) - 300;
	put_io_f(0, SPDK_NVME_OPC_READ, 0, 0, IAU_TILE_CF_TMO, 1, 0x1000, 0xF1, 0xD1);
	ring();
	eng();
	CHECK(m->slots[0].ts32 == 0xFFFFFED4u);
	g_now = t0 + 700;
	CHECK((uint32_t)g_now == 400 && eng() == 0 && none());	/* a 64-bit or signed compare fires here */
	g_now = t0 + 999;
	CHECK(eng() == 0 && none());
	g_now = t0 + 1100;
	CHECK(eng() == 1 && take(w) && RK(w) == IAU_TILE_R_TIMEOUT && w[1] == 0xD1 && none());
	/* far past a full 2^32 us lap a notified command stays notified */
	g_now = t0 + (1ull << 32) + 5000;
	CHECK(eng() == 0 && none());
	/* RAW commands time out too */
	put_raw_hdr(0, IAU_TILE_CF_TMO, 0xF9, 0xD2);
	{
		struct spdk_nvme_cmd raw;

		memset(&raw, 0, sizeof(raw));
		raw.opc = SPDK_NVME_OPC_FLUSH;
		raw.nsid = NSID;
		put_raw_sqe(&raw);
	}
	ring();
	eng();
	g_now += 1000;
	eng();
	g_now += 100;
	eng();
	CHECK(take(w) && RK(w) == IAU_TILE_R_TIMEOUT && w[1] == 0xD2 && none());
	fini_members();
}

/* (k) RAW: the SSD SQE is the host's SQE with cid = tag; a header published without its SQE slot waits */
static void
case_k(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	struct spdk_nvme_cmd raw, s;
	uint64_t w[4];
	uint16_t cid = 0xEEEE;

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	memset(&raw, 0x3C, sizeof(raw));
	raw.opc = SPDK_NVME_OPC_WRITE;
	raw.fuse = 0;
	raw.psdt = 0;
	raw.cid = 0x5555;
	raw.nsid = 9;					/* RAW: the host's SQE as is (any nsid) */
	raw.cdw13 = 0x1234;
	put_raw(0, 0, &raw, 0xF1, 0xA1);
	ring();
	CHECK(eng() == 1 && m->st.raw_fetched == 1 && R.st.d_slots == 2 && R.st.desc_fetched == 1 && g_dhead == 2);
	s = sqe_at(0, 0);
	CHECK(s.cid == 0);
	s.cid = 0x5555;
	CHECK(memcmp(&s, &raw, 64) == 0);
	CHECK(ssd_fetch(0, &cid, NULL) == 1);
	ssd_post(0, cid, 0, 0x99);
	eng();
	CHECK(take(w) && w[0] == 0xF1 && w[1] == 0xA1 && RC0(w) == 0x99 && RK(w) == IAU_TILE_R_CPL && iau_tile_rec_fast(w[2], w[3], 1));
	/* the header alone */
	put_raw_hdr(0, 0, 0xF2, 0xA2);
	ring();
	CHECK(eng() == 0 && R.st.raw_waits == 1 && m->st.raw_fetched == 1 && g_dhead == 2 && R.d_idx == 2);
	CHECK(eng() == 0 && R.st.raw_waits == 2);
	put_raw_sqe(&raw);
	ring();
	CHECK(eng() == 1 && m->st.raw_fetched == 2 && g_dhead == 4 && R.d_idx == 4 && sqe_at(0, 1).cid == 1);
	fini_members();
}

/* (l) the engine fault knob: every 3rd successful first-issue completion becomes the injected error; a
 * re-issued command is never injected */
static void
case_l(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	uint64_t w[4];
	uint16_t cid;
	int k, parked = 0;

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	c.fault.err_every = 3;
	c.fault.err_status = S_NNR;
	CHECK(madd(0, &c) == 0);
	for (k = 1; k <= 6; k++) {
		cid = io_round(0, (uint64_t)k, w);
		if (k % 3 == 0) {
			CHECK(RF(w) == IAU_TILE_RF_PARKED && RS(w) == S_NNR && w[1] == (uint64_t)k);
			parked++;
			if (k == 3) {
				put_ctrl(IAU_TILE_K_REISSUE, 0, cid, 0, 0);
				ring();
				eng();
				CHECK(ssd_fetch(0, &cid, NULL) == 1);
				ssd_post(0, cid, 0, 0);
				eng();
				CHECK(take(w) && RF(w) == 0 && RS(w) == 0 && RR(w) == 1);	/* not injected */
			} else {
				put_ctrl(IAU_TILE_K_RELEASE, 0, cid, 0, 0);
				ring();
				eng();
			}
		} else {
			CHECK(RF(w) == 0 && RS(w) == 0);
		}
	}
	CHECK(parked == 2 && m->st.injected == 2 && m->first_cpls == 6 && iau_eng6_inflight(m) == 0 && none());
	fini_members();
}

/* (m) bad inputs: a doorbell >= d_entries (per poll), a reserved kind (consumed, no record), an IO for an
 * unknown route (orphan), REISSUE / RELEASE of a non-parked tag, a stray CQE, a CQE sqhd past the SQ */
static void
case_m(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	uint64_t w[4];
	uint16_t cid = 0xEEEE;

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	__atomic_store_n(&g_db, 64, __ATOMIC_RELEASE);
	CHECK(eng() == 0 && R.st.bad_db == 1 && eng() == 0 && R.st.bad_db == 2 && g_dhead == 0);
	ring();
	{
		uint64_t d[8] = { iau_tile_d0(0, 9 << IAU_TILE_F_KIND_SHIFT, 0, 0, 0), 0, 0, 0, 0, 1, 1, 0 };

		dpush(d);
	}
	put_io(9, SPDK_NVME_OPC_READ, 0, 0, 0x1000, 0xF9, 0xA9);
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, 0xF1, 0xA1);
	ring();
	CHECK(eng() == 3 && R.st.bad_kind == 1 && R.st.orphan_io == 1 && g_dhead == 3);
	CHECK(take(w) && w[1] == 0xA9 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL && RRT(w) == 9 && none());
	put_ctrl(IAU_TILE_K_REISSUE, 0, 0, 0, 0);		/* busy, not parked */
	put_ctrl(IAU_TILE_K_RELEASE, 0, 0, 0, 0);
	put_ctrl(IAU_TILE_K_RELEASE, 0, 5, 0, 0);		/* free */
	put_ctrl(IAU_TILE_K_RELEASE, 0, 0xFFFF, 0, 0);	/* slot 4095 >= entries */
	ring();
	CHECK(eng() == 4 && m->st.bad_ctrl == 4 && iau_eng6_inflight(m) == 1 && m->slots[0].state == IAU_ENG6_S_BUSY);
	CHECK(ssd_fetch(0, &cid, NULL) == 1);
	ssd_post(0, 5, 0, 0);				/* stray: slot 5 free */
	ssd_post(0, iau_tile_tag(3, 0), 0, 0);		/* slot 0 busy with gen 0, not 3 */
	ssd_post(0, 0xFFFF, 0, 0);			/* out of range */
	ssd_post_hd(0, cid, 0, 0, 16);			/* the real one, with sqhd >= sq_entries */
	CHECK(eng() == 4 && m->st.bad_cid == 3 && m->st.bad_sqhd == 1 && m->st.cqes_consumed == 4);
	CHECK(take(w) && w[1] == 0xA1 && none() && iau_eng6_inflight(m) == 0);
	fini_members();

	/* an SSD whose SQHD lags: the engine stalls (sq_full_stalls) instead of overwriting unconsumed SQEs, and
	 * resumes when a CQE moves the SQHD; a REISSUE stalls the same way */
	{
		uint16_t c3[4];
		uint32_t k;

		reset(64, 64);
		c = mcfg(0, 0, 4, 3);
		CHECK(madd(0, &c) == 0);
		for (k = 0; k < 3; k++) {
			put_io(0, SPDK_NVME_OPC_READ, 0, k, 0x1000, FN(0), k);
		}
		ring();
		CHECK(eng() == 3 && ssd_fetch(0, c3, NULL) == 3);
		ssd_post_hd(0, c3[0], 0, 0, 0);			/* completes, but reports SQHD 0 */
		ssd_post_hd(0, c3[1], S_NNR, 0, 0);		/* parks, SQHD 0 */
		CHECK(eng() == 2 && take(w) && w[1] == 0 && take(w) && RF(w) == IAU_TILE_RF_PARKED && none());
		put_io(0, SPDK_NVME_OPC_READ, 0, 3, 0x1000, FN(0), 3);	/* SQ slot 3: next == SQHD 0 */
		ring();
		CHECK(eng() == 0 && m->st.sq_full_stalls == 1 && m->st.sqes_written == 3 && g_mm[0].sq_db == 3);
		ssd_post_hd(0, c3[2], 0, 0, 3);			/* SQHD 3 */
		CHECK(eng() == 1 + 1 && m->st.sqes_written == 4 && g_mm[0].sq_db == 0 && take(w) && w[1] == 2);
		CHECK(ssd_fetch(0, c3, NULL) == 1);		/* the 4th IO, at SQ slot 3 */
		ssd_post_hd(0, c3[0], 0, 0, 3);			/* done, SQHD stale at 3 */
		put_io(0, SPDK_NVME_OPC_READ, 0, 5, 0x1000, FN(0), 5);	/* SQ slots 0, 1 */
		put_io(0, SPDK_NVME_OPC_READ, 0, 6, 0x1000, FN(0), 6);
		put_ctrl(IAU_TILE_K_REISSUE, 0, iau_tile_tag(0, 1), 0, 0);	/* SQ slot 2: next 3 == SQHD 3 */
		ring();
		CHECK(eng() == 1 + 2 && m->st.sq_full_stalls == 2 && m->st.reissues == 0 && m->st.sqes_written == 6);
		CHECK(take(w) && w[1] == 3 && none() && m->n_parked == 1);
		CHECK(ssd_fetch(0, c3, NULL) == 2);
		ssd_post_hd(0, c3[0], 0, 0, 2);			/* SQHD 2 */
		CHECK(eng() == 1 + 1 && m->st.reissues == 1 && m->st.sqes_written == 7 && m->n_parked == 0);
		CHECK(take(w) && w[1] == 5 && sqe_at(0, 2).cid == iau_tile_tag(0, 1));
		fini_members();
	}
}

/* (n) stride 48 (lever I1v6n48): the six packed words decode to the stride-64 SQE; RAW at 48 -> a final
 * INVALID_FIELD record (one slot) */
static void
case_n(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	struct spdk_nvme_cmd s, want;
	uint64_t w[4];
	const uint64_t d[8] = { iau_tile_d0(SPDK_NVME_OPC_WRITE, IAU_TILE_F_LR, 0, 9, 0), 0xABCDEF, 0x40100, 0, 0, 0xF1, 0xA1, 0 };

	reset_full(64, 64, 48, 1, 0, 0, 0);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	dpush(d);
	put_raw_hdr(0, 0, 0xF2, 0xA2);
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, 0xF3, 0xA3);
	ring();
	CHECK(eng() == 3 && R.st.d_slots == 3 && g_dhead == 3 && m->st.rec_inval == 1 && m->st.sqes_written == 2);
	s = sqe_at(0, 0);
	CHECK(iau_tile_sqe_from_io(d, 0, NSID, SHIFT, NULL, 0, &want) == 0 && memcmp(&s, &want, 64) == 0);
	CHECK(s.cdw12 == (9u | (1u << 31)) && s.cdw10 == 0xABCDEF && s.dptr.prp.prp1 == 0x40100 && s.dptr.prp.prp2 == 0x41000);
	CHECK(take(w) && w[1] == 0xA2 && RS(w) == S_INVAL && RK(w) == IAU_TILE_R_CPL && RT(w) == IAU_TILE_TAG_NONE && none());
	CHECK(sqe_at(0, 1).cid == 1 && sqe_at(0, 1).opc == SPDK_NVME_OPC_READ);
	fini_members();
}

/* (o) wrap: 70 records on a 64-entry R ring flip the phase; a RAW straddling the end of D decodes */
static void
case_o(void)
{
	struct iau_eng6_member_cfg c;
	struct spdk_nvme_cmd raw, s;
	uint64_t w[4];
	uint32_t k;

	reset(128, 64);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	for (k = 0; k < 70; k++) {
		io_round(0, k, w);
		CHECK(w[1] == k && iau_tile_w3_phase(w[3]) == (k < 64 ? 1 : 0));
	}
	CHECK(R.r_tail == 6 && R.r_phase == 0 && R.st.records_emitted == 70);
	fini_members();
	/* D: header at slot 63, its SQE at slot 0 */
	reset_full(64, 64, 64, 1, 0, 63, 0);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	memset(&raw, 0, sizeof(raw));
	raw.opc = SPDK_NVME_OPC_READ;
	raw.nsid = NSID;
	raw.cdw10 = 0xFEED;
	raw.dptr.prp.prp1 = 0x5000;
	put_raw(0, 0, &raw, 0xF1, 0xA1);
	CHECK(h_dtail == 1);
	ring();
	CHECK(eng() == 1 && R.d_idx == 1 && g_dhead == 65);
	s = sqe_at(0, 0);
	CHECK(s.cdw10 == 0xFEED && s.dptr.prp.prp1 == 0x5000 && s.cid == 0);
	fini_members();
}

/* (p) the poll budget: per poll at most IAU_ENG6_POLL_BUDGET descriptors per ring and CQEs per route,
 * one SSD doorbell per route per pass; the other route's CQ is served in the first pass */
static void
case_p(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *a = &g_mm[0].m, *b = &g_mm[1].m;
	uint16_t cid[128];
	uint64_t w[4];
	uint32_t k, n;

	CHECK(IAU_ENG6_POLL_BUDGET == 64);
	reset(512, 512);
	c = mcfg(0, 0, 128, 127);
	CHECK(madd(0, &c) == 0);
	c = mcfg(1, 1, 16, 15);
	CHECK(madd(1, &c) == 0);
	put_io(1, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(1), 1000);
	for (k = 0; k < 100; k++) {
		put_io(0, SPDK_NVME_OPC_READ, 0, k, 0x1000, FN(0), k);
	}
	put_io(1, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(1), 1001);
	ring();
	CHECK(eng() == 64 && a->st.sqes_written == 63 && b->st.sqes_written == 1 && g_dhead == 64);
	CHECK(a->st.ssd_db_writes == 1 && g_mm[0].sq_db == 63);
	CHECK(eng() == 38 && a->st.sqes_written == 100 && b->st.sqes_written == 2 && a->st.ssd_db_writes == 2);
	CHECK(eng() == 0);
	CHECK(ssd_fetch(0, cid, NULL) == 100);
	for (k = 0; k < 100; k++) {
		ssd_post(0, cid[k], 0, 0);
	}
	CHECK(ssd_fetch(1, cid, NULL) == 2);
	ssd_post(1, cid[0], 0, 0);
	CHECK(eng() == 64 + 1 && a->st.cqes_consumed == 64 && b->st.cqes_consumed == 1 && a->st.cq_db_writes == 1);
	CHECK(eng() == 36 && a->st.cqes_consumed == 100 && a->st.cq_db_writes == 2 && g_mm[0].cq_db == 100);
	for (n = 0; take(w); n++) {
	}
	CHECK(n == 101 && iau_eng6_inflight(a) == 0);
	fini_members();
}

/* (q) evidence lines: the key table (pinned here), the exact formats, truncation, the longest line */
static void
case_q(void)
{
	static const char *const want_m[] = {
		"io_fetched", "raw_fetched", "reissues", "releases", "aborts", "flushes", "sqes_written", "ssd_db_writes",
		"cqes_consumed", "cq_db_writes", "rec_cpl", "rec_err_parked", "rec_err_final", "rec_timeout",
		"rec_abort_req", "rec_sqdel", "rec_ack", "rec_detached", "rec_inval", "marked", "bad_cid", "bad_sqhd",
		"bad_ctrl", "injected", "dropped_busy", "parked_dropped", "credit_stalls", "sq_full_stalls", "fuse_waits",
		"peak_inflight"
	};
	static const char *const want_r[] = {
		"desc_fetched", "d_slots", "records_emitted", "bad_db", "bad_route", "bad_kind", "orphan_io", "orphan_ack",
		"stale_gen", "raw_waits", "r_overflow", "peak_slots"
	};
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	char line[IAU_ENG6_LINE_MAX], want[IAU_ENG6_LINE_MAX];
	uint64_t w[4];
	unsigned i;
	int n, off;

	CHECK(IAU_ENG6_MEMBER_NSTATS == sizeof(want_m) / sizeof(want_m[0]));
	CHECK(IAU_ENG6_RING_NSTATS == sizeof(want_r) / sizeof(want_r[0]));
	for (i = 0; i < IAU_ENG6_MEMBER_NSTATS && i < sizeof(want_m) / sizeof(want_m[0]); i++) {
		CHECK(strcmp(iau_eng6_member_stat_keys[i], want_m[i]) == 0);
	}
	for (i = 0; i < IAU_ENG6_RING_NSTATS && i < sizeof(want_r) / sizeof(want_r[0]); i++) {
		CHECK(strcmp(iau_eng6_ring_stat_keys[i], want_r[i]) == 0);
	}
	CHECK(sizeof(struct iau_eng6_mstats) == 8 * IAU_ENG6_MEMBER_NSTATS && sizeof(struct iau_eng6_rstats) == 8 * IAU_ENG6_RING_NSTATS);

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	c.timeout_us = 500;
	CHECK(madd(0, &c) == 0);
	n = iau_eng6_fmt_ring(line, sizeof(line), &R, 1, 7);
	CHECK(strcmp(line, "IAU_ENGINE6_RING gid=3 ring=0 nk=1 engine=1 lcore=7 d_entries=64 r_entries=64 stride=64") == 0);
	CHECK(n == (int)strlen(line));
	printf("%s\n", line);
	n = iau_eng6_fmt_bind(line, sizeof(line), &R, m, 1, 7);
	CHECK(strcmp(line, "IAU_ENGINE6_BIND ctrlr=2 qid=1 gid=3 route=0 ring=0 gen=0 engine=1 lcore=7 nsid=7 credits=15 "
		      "entries=16 timeout_us=500") == 0 && n == (int)strlen(line));
	printf("%s\n", line);
	io_round(0, 1, w);
	io_round(S_NNR, 2, w);				/* parked */
	put_ctrl(IAU_TILE_K_FLUSH, 9, 0, 0, 0);		/* bad route */
	ring();
	eng();
	/* every member key in table order, values as counted */
	off = snprintf(want, sizeof(want), "IAU_ENGINE6_STATS ctrlr=2 qid=1 gid=3 route=0 ring=0 engine=1");
	for (i = 0; i < IAU_ENG6_MEMBER_NSTATS; i++) {
		off += snprintf(want + off, sizeof(want) - (size_t)off, " %s=%" PRIu64, want_m[i], iau_eng6_member_stat(&m->st, i));
	}
	snprintf(want + off, sizeof(want) - (size_t)off, " inflight=1 parked=1 state=active host_ssd_db=0");
	n = iau_eng6_fmt_stats(line, sizeof(line), &R, m, 1);
	CHECK(strcmp(line, want) == 0 && n == (int)strlen(line));
	CHECK(strstr(line, " io_fetched=2 raw_fetched=0 reissues=0 ") != NULL && strstr(line, " rec_err_parked=1 ") != NULL);
	CHECK(strstr(line, " ssd_db_writes=2 ") != NULL && strstr(line, " peak_inflight=1 inflight=1 ") != NULL);
	printf("%s\n", line);
	n = iau_eng6_fmt_ring_end(line, sizeof(line), &R, 1);
	CHECK(strcmp(line, "IAU_ENGINE6_RING_END gid=3 ring=0 engine=1 desc_fetched=3 d_slots=3 records_emitted=2 bad_db=0 "
		      "bad_route=1 bad_kind=0 orphan_io=0 orphan_ack=0 stale_gen=0 raw_waits=0 r_overflow=0 peak_slots=1 members=1 "
		      "in_use=1 reserved=0") == 0 && n == (int)strlen(line));
	printf("%s\n", line);
	CHECK(mstat(m, "rec_cpl") == 1 && mstat(m, "bad_ctrl") == 0);
	/* a foreign doorbell write is reported */
	g_mm[0].sink = 1;
	iau_eng6_fmt_stats(line, sizeof(line), &R, m, 1);
	CHECK(strstr(line, " host_ssd_db=1") != NULL);
	g_mm[0].sink = 0;
	g_mm[0].sq_db = 9;
	CHECK(iau_eng6_member_foreign_db(m) == 1);
	g_mm[0].sq_db = 2;
	CHECK(iau_eng6_member_foreign_db(m) == 0);
	/* truncation (snprintf semantics) */
	n = iau_eng6_fmt_stats(line, 8, &R, m, 1);
	CHECK(n > 8 && strlen(line) == 7);
	n = iau_eng6_fmt_ring_end(line, 30, &R, 1);
	CHECK(n > 30 && strlen(line) == 29);
	CHECK(iau_eng6_fmt_bind(NULL, 0, &R, m, 1, 7) > 0);
	/* the longest lines fit */
	memset(&m->st, 0xFF, sizeof(m->st));
	memset(&R.st, 0xFF, sizeof(R.st));
	m->ctrlr = INT32_MIN;
	m->qid = m->route = UINT16_MAX;
	R.gid = UINT32_MAX;
	R.k = R.nk = UINT16_MAX;
	m->n_free = 0;
	m->entries = m->n_parked = UINT32_MAX;
	R.in_use = UINT32_MAX;
	R.n = UINT32_MAX;
	CHECK(iau_eng6_fmt_stats(line, sizeof(line), &R, m, UINT32_MAX) < IAU_ENG6_LINE_MAX);
	CHECK(iau_eng6_fmt_ring_end(line, sizeof(line), &R, UINT32_MAX) < IAU_ENG6_LINE_MAX);
	CHECK(iau_eng6_fmt_ring(line, sizeof(line), &R, UINT32_MAX, UINT32_MAX) < IAU_ENG6_LINE_MAX);
	CHECK(iau_eng6_fmt_bind(line, sizeof(line), &R, m, UINT32_MAX, UINT32_MAX) < IAU_ENG6_LINE_MAX);
	m->entries = 16;
	m->n_free = 16;
	R.n = 1;
	fini_members();
}

/* (r) a GONE or unknown route: IO and RAW -> final ABORTED (orphan_io), ABORT_* -> ack 0 (orphan_ack),
 * REISSUE / RELEASE / FLUSH -> ignored (bad_route); routes past the table are unknown (no OOB, ASan) */
static void
case_r(void)
{
	struct iau_eng6_member_cfg c;
	struct spdk_nvme_cmd raw;
	uint64_t w[4];
	uint16_t route;
	int pass;

	reset(64, 64);
	c = mcfg(0, 4, 16, 15);
	CHECK(madd(0, &c) == 0);
	CHECK(iau_eng6_member_detach(&R, &g_mm[0].m, true) == 1 && take(w) && RK(w) == IAU_TILE_R_DETACHED);
	memset(&raw, 0, sizeof(raw));
	raw.opc = SPDK_NVME_OPC_WRITE;
	for (pass = 0; pass < 3; pass++) {
		route = pass == 0 ? 4 : pass == 1 ? 5 : 300;	/* GONE, unknown, past the table */
		put_io(route, SPDK_NVME_OPC_READ, 0, 0, 0x1000, 0xF1, 0xA1);
		put_raw(route, 0, &raw, 0xF2, 0xA2);
		put_ctrl(IAU_TILE_K_ABORT_COOKIE, route, 0xA1, 0xF3, 0xA3);
		put_ctrl(IAU_TILE_K_ABORT_TAG, route, 0, 0xF4, 0xA4);
		put_ctrl(IAU_TILE_K_REISSUE, route, 0, 0, 0);
		put_ctrl(IAU_TILE_K_RELEASE, route, 0, 0, 0);
		put_ctrl(IAU_TILE_K_FLUSH, route, 0, 0, 0);
		ring();
		CHECK(eng() == 7);
		CHECK(take(w) && w[0] == 0xF1 && w[1] == 0xA1 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL && RT(w) == IAU_TILE_TAG_NONE);
		CHECK(RRT(w) == route);
		CHECK(take(w) && w[0] == 0xF2 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL);
		CHECK(take(w) && w[0] == 0xF3 && w[1] == 0xA3 && RF(w) == IAU_TILE_RF_ACK && RC0(w) == 0 && RT(w) == IAU_TILE_TAG_NONE);
		CHECK(take(w) && w[0] == 0xF4 && RF(w) == IAU_TILE_RF_ACK && RC0(w) == 0 && none());
		CHECK(R.st.orphan_io == 2u * (pass + 1) && R.st.orphan_ack == 2u * (pass + 1) && R.st.bad_route == 3u * (pass + 1));
	}
	CHECK(g_mm[0].m.st.sqes_written == 0 && R.st.d_slots == 3 * 8);
	fini_members();
}

/* (s) fused commands: the SSD doorbell never exposes a FUSE_FIRST without its SECOND; earlier SQEs are rung */
static void
case_s(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	struct spdk_nvme_cmd raw;

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	put_io_f(0, SPDK_NVME_OPC_COMPARE, SPDK_NVME_CMD_FUSE_FIRST, 0, 0, 1, 0x1000, 1, 1);
	ring();
	CHECK(eng() == 1 && m->st.sqes_written == 1 && g_mm[0].sq_db == 0 && m->st.ssd_db_writes == 0 && m->st.fuse_waits == 1);
	CHECK(sqe_at(0, 0).fuse == SPDK_NVME_CMD_FUSE_FIRST);
	put_io_f(0, SPDK_NVME_OPC_WRITE, SPDK_NVME_CMD_FUSE_SECOND, 0, 0, 1, 0x2000, 2, 2);
	ring();
	CHECK(eng() == 1 && g_mm[0].sq_db == 2 && m->st.ssd_db_writes == 1 && m->st.fuse_waits == 1);
	/* a plain IO then a FIRST in one batch: the plain one is rung */
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, 3, 3);
	put_io_f(0, SPDK_NVME_OPC_COMPARE, SPDK_NVME_CMD_FUSE_FIRST, 0, 0, 1, 0x1000, 4, 4);
	ring();
	CHECK(eng() == 2 && g_mm[0].sq_db == 3 && m->st.ssd_db_writes == 2 && m->st.fuse_waits == 2);
	/* a RAW SECOND closes the pair */
	memset(&raw, 0, sizeof(raw));
	raw.opc = SPDK_NVME_OPC_WRITE;
	raw.fuse = SPDK_NVME_CMD_FUSE_SECOND;
	raw.nsid = NSID;
	put_raw(0, 0, &raw, 5, 5);
	ring();
	CHECK(eng() == 1 && g_mm[0].sq_db == 5 && m->st.ssd_db_writes == 3 && sqe_at(0, 4).fuse == SPDK_NVME_CMD_FUSE_SECOND);
	/* a FIRST whose SECOND never comes (FLUSH): never rung, dropped at detach */
	put_io_f(0, SPDK_NVME_OPC_COMPARE, SPDK_NVME_CMD_FUSE_FIRST, 0, 0, 1, 0x1000, 6, 6);
	put_ctrl(IAU_TILE_K_FLUSH, 0, 0, 0, 0);
	put_io_f(0, SPDK_NVME_OPC_WRITE, SPDK_NVME_CMD_FUSE_SECOND, 0, 0, 1, 0x2000, 7, 7);
	ring();
	CHECK(eng() == 3 && g_mm[0].sq_db == 5 && m->st.sqes_written == 6);
	CHECK(none() == 0);					/* 7's immediate ABORTED */
	CHECK(iau_eng6_member_detach(&R, m, true) == 6 + 1 && m->st.dropped_busy == 6);	/* 6 drops + DETACHED */
	CHECK(iau_eng6_member_foreign_db(m) == 0);
	fini_members();
}


/* (t) gens: a slot's tag recurs only after 16 reuses (FIFO over the pool: 16 x entries allocations); a stale
 * CQE with an old gen is bad_cid and completes nothing; peak_inflight / peak_slots keep the maximum */
static void
case_t(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	uint64_t w[4];
	uint16_t cid[4];
	uint32_t k;

	reset(128, 128);
	c = mcfg(0, 0, 4, 3);
	CHECK(madd(0, &c) == 0);
	for (k = 0; k < 16 * 4 + 1; k++) {
		uint16_t t = io_round(0, k, w);

		CHECK(t == iau_tile_tag((uint8_t)((k / 4) % 16), (uint16_t)(k % 4)) && RT(w) == t && w[1] == k);
	}
	CHECK(io_round(0, 99, w) == iau_tile_tag(0, 1));	/* allocation 65: slot 1, its 17th use: gen 0 again */
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(0), 0x77);
	ring();
	eng();
	CHECK(ssd_fetch(0, cid, NULL) == 1 && cid[0] == iau_tile_tag(0, 2));
	ssd_post(0, iau_tile_tag(15, 2), 0, 0);		/* the previous incarnation's tag */
	CHECK(eng() == 1 && m->st.bad_cid == 1 && none() && m->slots[2].state == IAU_ENG6_S_BUSY);
	ssd_post(0, cid[0], 0, 0);
	eng();
	CHECK(take(w) && w[1] == 0x77 && none());
	CHECK(m->st.peak_inflight == 1 && R.st.peak_slots == 1);
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(0), 1);
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(0), 2);
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, FN(0), 3);
	ring();
	eng();
	CHECK(m->st.peak_inflight == 3 && R.st.peak_slots == 3 && iau_eng6_ring_in_use(&R) == 3);
	CHECK(ssd_fetch(0, cid, NULL) == 3);
	for (k = 0; k < 3; k++) {
		ssd_post(0, cid[k], 0, 0);
	}
	eng();
	io_round(0, 4, w);
	CHECK(m->st.peak_inflight == 3 && R.st.peak_slots == 3 && iau_eng6_ring_in_use(&R) == 0);
	fini_members();
}

/* (u) the ring invariant (A1): route_need_d / route_need_r summed over the ring's routes must fit;
 * either ring one entry short refuses the second route (-ENOSPC); a reap returns the need */
static void
case_u(void)
{
	struct iau_eng6_member_cfg c;
	uint32_t nd = (uint32_t)(iau_tile_route_need_d(6) + iau_tile_route_need_d(5));
	uint32_t nr = (uint32_t)(iau_tile_route_need_r(6) + iau_tile_route_need_r(5));

	CHECK(nd == 39 && nr == 39);
	reset(nd + 1, nr);
	c = mcfg(0, 0, 8, 6);
	CHECK(madd(0, &c) == 0);
	c = mcfg(1, 1, 8, 5);
	CHECK(madd(1, &c) == 0 && R.need_d == nd && R.need_r == nr);
	CHECK(iau_eng6_member_detach(&R, &g_mm[0].m, true) == 1);
	/* I2: a GONE route keeps its need reserved: another route cannot bind into it */
	CHECK(R.need_d == nd && R.need_r == nr && R.resv[0] == 6);
	c = mcfg(2, 2, 8, 6);
	CHECK(madd(2, &c) == -ENOSPC && R.n == 1 && R.need_d == nd);
	c = mcfg(0, 0, 8, 6);				/* the same route rejoins: replaces its reservation */
	c.gen = 1;
	CHECK(madd(0, &c) == 0 && R.resv[0] == 0 && R.need_d == nd && R.need_r == nr && R.n == 2);
	CHECK(iau_eng6_member_detach(&R, &g_mm[0].m, true) == 1 && iau_eng6_route_release(&R, 0, 1) == 0);
	CHECK(R.need_d == iau_tile_route_need_d(5) && R.need_r == iau_tile_route_need_r(5));
	c = mcfg(2, 2, 8, 6);				/* released: now it fits */
	CHECK(madd(2, &c) == 0 && R.need_d == nd);
	reset(nd, nr);					/* D one short (one slot stays empty) */
	c = mcfg(0, 0, 8, 6);
	CHECK(madd(0, &c) == 0);
	c = mcfg(1, 1, 8, 5);
	CHECK(madd(1, &c) == -ENOSPC && R.n == 1 && R.route[1] == NULL && R.need_d == iau_tile_route_need_d(6));
	reset(nd + 1, nr - 1);				/* R one short */
	c = mcfg(0, 0, 8, 6);
	CHECK(madd(0, &c) == 0);
	c = mcfg(1, 1, 8, 5);
	CHECK(madd(1, &c) == -ENOSPC && R.n == 1);
	reset(64, 64);					/* one route alone: 3 x 21 + 3 = 66 > 64 */
	c = mcfg(0, 0, 32, 21);
	CHECK(madd(0, &c) == -ENOSPC && R.n == 0);
	c = mcfg(0, 0, 32, 20);
	CHECK(madd(0, &c) == 0);
	fini_members();
}

/* (v) V9 phase 1, member_stop (controller disable): STOPPED issues nothing; a new IO / RAW gets an
 * immediate final ABORTED; a REISSUE of a parked slot a final ABORTED; a RELEASE frees; ABORT_* acks 0;
 * in-flight commands complete normally (an error is final, not parked); a later FLUSH disposes the parked
 * slots that remain (-> FLUSHED); then the final detach */
static void
case_v(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	struct spdk_nvme_cmd raw;
	uint64_t w[4];
	uint16_t p[3], cid[2];
	int k;

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	for (k = 0; k < 3; k++) {
		p[k] = io_round(S_NNR, 0xC0u + (unsigned)k, w);
		CHECK(RF(w) == IAU_TILE_RF_PARKED);
	}
	put_io(0, SPDK_NVME_OPC_READ, 0, 1, 0x1000, 0xF1, 0xA1);
	put_io(0, SPDK_NVME_OPC_READ, 0, 2, 0x1000, 0xF2, 0xA2);
	ring();
	eng();
	CHECK(ssd_fetch(0, cid, NULL) == 2 && iau_eng6_inflight(m) == 5);
	iau_eng6_member_stop(&R, m);
	CHECK(m->state == IAU_ENG6_M_STOPPED);
	put_io(0, SPDK_NVME_OPC_READ, 0, 3, 0x1000, 0xF3, 0xA3);
	memset(&raw, 0, sizeof(raw));
	raw.opc = SPDK_NVME_OPC_WRITE;
	put_raw(0, 0, &raw, 0xF4, 0xA4);
	put_ctrl(IAU_TILE_K_REISSUE, 0, p[0], 0, 0);
	put_ctrl(IAU_TILE_K_RELEASE, 0, p[1], 0, 0);
	put_ctrl(IAU_TILE_K_ABORT_COOKIE, 0, 0xA1, 0xAC, 0xAD);
	ring();
	CHECK(eng() == 5 && m->st.sqes_written == 5 && g_mm[0].sq_db == 5);
	CHECK(take(w) && w[1] == 0xA3 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL && RT(w) == IAU_TILE_TAG_NONE);
	CHECK(take(w) && w[1] == 0xA4 && RK(w) == IAU_TILE_R_ABORTED && RT(w) == IAU_TILE_TAG_NONE);
	CHECK(take(w) && w[1] == 0xC0 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL && RT(w) == p[0]);
	CHECK(take(w) && w[1] == 0xAD && RF(w) == IAU_TILE_RF_ACK && RC0(w) == 0 && none());
	CHECK(iau_eng6_inflight(m) == 3 && m->n_parked == 1 && m->st.releases == 1);
	ssd_post(0, cid[0], 0, 0);
	ssd_post(0, cid[1], S_NNR, 0);
	CHECK(eng() == 2);
	CHECK(take(w) && w[1] == 0xA1 && RK(w) == IAU_TILE_R_CPL && RS(w) == 0);
	CHECK(take(w) && w[1] == 0xA2 && RK(w) == IAU_TILE_R_CPL && RS(w) == S_NNR && RF(w) == 0 && none());
	put_ctrl(IAU_TILE_K_FLUSH, 0, 0, 0, 0);
	ring();
	CHECK(eng() == 1 && m->state == IAU_ENG6_M_FLUSHED);
	CHECK(take(w) && w[1] == 0xC2 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL && RT(w) == p[2] && none());
	iau_eng6_member_stop(&R, m);
	CHECK(m->state == IAU_ENG6_M_FLUSHED && iau_eng6_inflight(m) == 0);
	CHECK(iau_eng6_member_detach(&R, m, true) == 1 && take(w) && RK(w) == IAU_TILE_R_DETACHED && none());
	CHECK(m->st.parked_dropped == 0 && m->st.dropped_busy == 0 && m->st.rec_err_final == 1);
	fini_members();
}

/* (w) the GCB d_head (A15): the monotonic count of D slots consumed (a RAW counts 2), stored after each
 * fetch batch; resume positions (d_seq0, r_seq0); a remap moves the ring onto another mapping */
static void
case_w(void)
{
	static uint64_t alt_d[64 * 8];
	static struct iau_tile_rec alt_r[64];
	uint32_t alt_db = 0;
	uint64_t alt_dhead = 0;
	struct iau_eng6_member_cfg c;
	struct spdk_nvme_cmd raw;
	uint64_t w[4];
	uint32_t k;

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	for (k = 0; k < 70; k++) {
		io_round(0, k, w);
		CHECK(g_dhead == k + 1);
	}
	memset(&raw, 0, sizeof(raw));
	raw.opc = SPDK_NVME_OPC_FLUSH;
	raw.nsid = NSID;
	put_raw(0, 0, &raw, 1, 1);
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, 2, 2);
	ring();
	CHECK(eng() == 2 && g_dhead == 73 && R.d_seq == 73 && R.d_idx == 73 % 64);
	CHECK(eng() == 0 && g_dhead == 73);
	fini_members();
	/* resume: the engine starts where the group's rings are (D slot 130 % 64, record 70 % 64 with phase 0) */
	reset_full(64, 64, 64, 1, 0, 130, 70);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	CHECK(R.d_idx == 2 && R.r_tail == 6 && R.r_phase == 0);
	io_round(0, 0x55, w);
	CHECK(w[1] == 0x55 && iau_tile_w3_phase(w[3]) == 0 && g_dhead == 131 && h_rhead == 7);
	CHECK(iau_tile_w3_phase(g_r[6].w3) == 0 && g_r[6].w1 == 0x55);
	/* remap: the same rings through another mapping (here: a copy) */
	memcpy(alt_d, g_dmem, sizeof(alt_d));
	memcpy(alt_r, g_r, sizeof(alt_r));
	alt_db = g_db;
	alt_dhead = g_dhead;
	CHECK(iau_eng6_ring_remap(&R, NULL, &alt_db, &alt_dhead, alt_r, NULL) == -EINVAL);
	CHECK(iau_eng6_ring_remap(&R, alt_d, &alt_db, &alt_dhead, alt_r, NULL) == 0);
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, 3, 0x56);
	memcpy(alt_d, g_dmem, sizeof(alt_d));
	__atomic_store_n(&alt_db, h_dtail, __ATOMIC_RELEASE);
	CHECK(eng() == 1 && alt_dhead == 132 && g_dhead == 131);
	{
		uint16_t cid = 0xEEEE;

		CHECK(ssd_fetch(0, &cid, NULL) == 1);
		ssd_post(0, cid, 0, 0);
	}
	eng();
	CHECK(alt_r[7].w1 == 0x56 && iau_tile_w3_phase(alt_r[7].w3) == 0 && g_r[7].w1 != 0x56);
	fini_members();
}

/* (f2) review I1a / I1d: a late abort is honoured whatever the route state when the CQE arrives: ABORT_TAG while
 * ACTIVE, then FLUSH, then a success CQE -> ABORTED_BY_REQUEST; ABORT_TAG, then stop, then an error CQE drained
 * at detach -> ABORTED_BY_REQUEST; a second ABORT_TAG of an already-marked slot acks 0 (not counted again) */
static void
case_f2(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	uint64_t w[4];
	uint16_t cid = 0xEEEE;

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	put_io(0, SPDK_NVME_OPC_READ, 0, 1, 0x1000, 0xF1, 0x58);
	ring();
	eng();
	CHECK(ssd_fetch(0, &cid, NULL) == 1);
	put_ctrl(IAU_TILE_K_ABORT_TAG, 0, cid, 0xAC, 1);
	put_ctrl(IAU_TILE_K_ABORT_TAG, 0, cid, 0xAC, 2);
	put_ctrl(IAU_TILE_K_FLUSH, 0, 0, 0, 0);
	ring();
	CHECK(eng() == 3 && m->state == IAU_ENG6_M_FLUSHED && m->st.marked == 1);
	CHECK(take(w) && w[1] == 1 && RF(w) == IAU_TILE_RF_ACK && RC0(w) == 1);
	CHECK(take(w) && w[1] == 2 && RF(w) == IAU_TILE_RF_ACK && RC0(w) == 0 && none());
	ssd_post(0, cid, 0, 7);
	CHECK(eng() == 1);
	CHECK(take(w) && w[0] == 0xF1 && w[1] == 0x58 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_ABRQ && RT(w) == cid);
	CHECK(none() && iau_eng6_inflight(m) == 0 && m->st.rec_abort_req == 1 && m->st.rec_cpl == 0);
	fini_members();

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	put_io(0, SPDK_NVME_OPC_READ, 0, 1, 0x1000, 0xF1, 0x60);
	ring();
	eng();
	CHECK(ssd_fetch(0, &cid, NULL) == 1);
	put_ctrl(IAU_TILE_K_ABORT_TAG, 0, cid, 0xAC, 3);
	ring();
	eng();
	CHECK(take(w) && w[1] == 3 && RC0(w) == 1 && none());
	iau_eng6_member_stop(&R, m);
	ssd_post(0, cid, S_NNR, 0);
	CHECK(iau_eng6_member_detach(&R, m, true) == 2);
	CHECK(take(w) && w[1] == 0x60 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_ABRQ && RF(w) == 0);
	CHECK(take(w) && RK(w) == IAU_TILE_R_DETACHED && none());
	CHECK(m->st.rec_abort_req == 1 && m->st.rec_err_final == 0 && m->st.dropped_busy == 0);
	fini_members();
}

/* (j2) review I1b: a timed command still gets its TIMEOUT notice on a FLUSHED and on a STOPPED route (its
 * command is still at the SSD) */
static void
case_j2(void)
{
	struct iau_eng6_member_cfg c;
	uint64_t w[4];
	uint16_t cid[2];

	reset(128, 128);
	c = mcfg(0, 0, 16, 15);
	c.timeout_us = 1000;
	CHECK(madd(0, &c) == 0);
	c = mcfg(1, 1, 16, 15);
	c.timeout_us = 1000;
	CHECK(madd(1, &c) == 0);
	g_now = 10000;
	put_io_f(0, SPDK_NVME_OPC_READ, 0, 0, IAU_TILE_CF_TMO, 1, 0x1000, 0xF1, 0xA1);
	put_io_f(1, SPDK_NVME_OPC_READ, 0, 0, IAU_TILE_CF_TMO, 1, 0x1000, 0xF2, 0xA2);
	put_ctrl(IAU_TILE_K_FLUSH, 0, 0, 0, 0);
	ring();
	CHECK(eng() == 3);
	iau_eng6_member_stop(&R, &g_mm[1].m);
	CHECK(g_mm[0].m.state == IAU_ENG6_M_FLUSHED && g_mm[1].m.state == IAU_ENG6_M_STOPPED);
	CHECK(ssd_fetch(0, cid, NULL) == 1 && ssd_fetch(1, cid + 1, NULL) == 1);
	g_now = 12000;
	CHECK(eng() == 2);
	CHECK(take(w) && RK(w) == IAU_TILE_R_TIMEOUT && w[1] == 0xA1 && RRT(w) == 0);
	CHECK(take(w) && RK(w) == IAU_TILE_R_TIMEOUT && w[1] == 0xA2 && RRT(w) == 1 && none());
	ssd_post(0, cid[0], 0, 0);
	ssd_post(1, cid[1], 0, 0);
	CHECK(eng() == 2 && take(w) && RK(w) == IAU_TILE_R_CPL && take(w) && RK(w) == IAU_TILE_R_CPL && none());
	fini_members();
}

/* (i2) review I1c: detach drains every posted CQE: several, and more than one poll budget (90 > 64, entries
 * 128); the rest of the in-flight commands get ABORTED_SQ_DELETION, in that order, then R_DETACHED */
static void
case_i2(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	uint16_t cid[128];
	uint64_t w[4];
	uint32_t k, total, posted;
	int pass;

	for (pass = 0; pass < 2; pass++) {
		total = pass == 0 ? 5 : 100;
		posted = pass == 0 ? 4 : 90;
		reset(512, 512);
		c = mcfg(0, 0, 128, 100);
		CHECK(madd(0, &c) == 0);
		for (k = 0; k < total; k++) {
			put_io(0, SPDK_NVME_OPC_READ, 0, k, 0x1000, FN(0), k);
		}
		ring();
		eng();
		eng();
		CHECK(ssd_fetch(0, cid, NULL) == total);
		for (k = 0; k < posted; k++) {
			ssd_post(0, cid[k], 0, k);
		}
		iau_eng6_member_stop(&R, m);
		CHECK(iau_eng6_member_detach(&R, m, true) == (int)total + 1);
		for (k = 0; k < posted; k++) {
			CHECK(take(w) && w[1] == k && RK(w) == IAU_TILE_R_CPL && RS(w) == 0 && RC0(w) == k);
		}
		for (; k < total; k++) {
			CHECK(take(w) && w[1] == k && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL);
		}
		CHECK(take(w) && RK(w) == IAU_TILE_R_DETACHED && none());
		CHECK(m->st.cqes_consumed == posted && m->st.dropped_busy == total - posted && m->st.rec_cpl == posted);
		CHECK(m->st.sqes_written == m->st.cqes_consumed - m->st.bad_cid + m->st.dropped_busy);
		fini_members();
	}
}

/* (e2) review I1e and m1: retries saturate at 255 over 300 REISSUEs (a wrap to 0 would send a retried success
 * down the host fast path); DV21: an error on a fused command (IO kind or RAW) is final, never parked (a fused
 * command is not retried; its error is delivered) */
static void
case_e2(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	struct spdk_nvme_cmd raw;
	uint64_t w[4];
	uint16_t cid, cids[4];
	int k;

	reset(64, 64);
	c = mcfg(0, 0, 4, 3);
	CHECK(madd(0, &c) == 0);
	cid = io_round(S_NNR, 0x11, w);
	CHECK(RF(w) == IAU_TILE_RF_PARKED && RR(w) == 0);
	for (k = 0; k < 300; k++) {
		uint16_t c2 = 0xEEEE;

		put_ctrl(IAU_TILE_K_REISSUE, 0, cid, 0, 0);
		ring();
		eng();
		CHECK(ssd_fetch(0, &c2, NULL) == 1 && c2 == cid);
		ssd_post(0, cid, k == 299 ? 0 : S_NNR, 0);
		eng();
		CHECK(take(w) && RR(w) == (k + 1 < 255 ? k + 1 : 255));
		CHECK(k == 299 ? RF(w) == 0 : RF(w) == IAU_TILE_RF_PARKED);
	}
	CHECK(RK(w) == IAU_TILE_R_CPL && RS(w) == 0 && iau_tile_w2_cdw1(w[2]) != 0 && !iau_tile_rec_fast(w[2], w[3], (uint8_t)iau_tile_w3_phase(w[3])));
	CHECK(m->st.reissues == 300 && iau_eng6_inflight(m) == 0 && none());
	fini_members();

	reset(64, 64);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	put_io_f(0, SPDK_NVME_OPC_COMPARE, SPDK_NVME_CMD_FUSE_FIRST, 0, 0, 1, 0x1000, 1, 1);
	put_io_f(0, SPDK_NVME_OPC_WRITE, SPDK_NVME_CMD_FUSE_SECOND, 0, 0, 1, 0x2000, 2, 2);
	memset(&raw, 0, sizeof(raw));
	raw.opc = SPDK_NVME_OPC_COMPARE;
	raw.fuse = SPDK_NVME_CMD_FUSE_FIRST;
	raw.nsid = NSID;
	put_raw(0, 0, &raw, 3, 3);
	raw.opc = SPDK_NVME_OPC_WRITE;
	raw.fuse = SPDK_NVME_CMD_FUSE_SECOND;
	put_raw(0, 0, &raw, 4, 4);
	put_io(0, SPDK_NVME_OPC_READ, 0, 0, 0x1000, 5, 5);		/* not fused: parks as usual */
	ring();
	{
		uint16_t five[5];

		CHECK(eng() == 5 && ssd_fetch(0, five, NULL) == 5);	/* the plain READ last: everything rung */
		memcpy(cids, five, sizeof(cids));
		cid = five[4];
	}
	ssd_post(0, cids[0], S_NNR, 0);
	ssd_post(0, cids[1], iau_tile_status(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_ABORTED_FAILED_FUSED, false), 0);
	ssd_post(0, cids[2], S_NNR, 0);
	ssd_post(0, cids[3], S_NNR, 0);
	CHECK(eng() == 4);
	for (k = 1; k <= 4; k++) {
		CHECK(take(w) && w[1] == (uint64_t)k && RK(w) == IAU_TILE_R_CPL && RF(w) == 0 && RS(w) != 0);
	}
	CHECK(none() && m->st.rec_err_final == 4 && m->st.rec_err_parked == 0 && iau_eng6_inflight(m) == 1);
	ssd_post(0, cid, S_NNR, 0);
	eng();
	CHECK(take(w) && w[1] == 5 && RF(w) == IAU_TILE_RF_PARKED && m->n_parked == 1);
	fini_members();
}

/* (m2) every CQE carries the SSD's SQ head: a stray one (bad_cid) still moves the SQ-full guard */
static void
case_m2(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[0].m;
	uint16_t c3[4];
	uint64_t w[4];
	uint32_t k;

	reset(64, 64);
	c = mcfg(0, 0, 4, 3);
	CHECK(madd(0, &c) == 0);
	for (k = 0; k < 3; k++) {
		put_io(0, SPDK_NVME_OPC_READ, 0, k, 0x1000, FN(0), k);
	}
	ring();
	CHECK(eng() == 3 && ssd_fetch(0, c3, NULL) == 3);
	ssd_post_hd(0, c3[0], 0, 0, 0);			/* SQHD stale at 0 */
	CHECK(eng() == 1 && take(w) && w[1] == 0);
	put_io(0, SPDK_NVME_OPC_READ, 0, 3, 0x1000, FN(0), 3);
	ring();
	CHECK(eng() == 0 && m->st.sq_full_stalls == 1);
	ssd_post_hd(0, 0xFFFF, 0, 0, 3);			/* a stray CQE with the current SQHD */
	CHECK(eng() == 1 + 1 && m->st.bad_cid == 1 && m->st.sqes_written == 4 && none());
	fini_members();
}

/* (h1) re-review H1: a late route_release of an older incarnation (its Delete I/O CQ arriving after the route
 * rejoined and was detached again, with that newer incarnation's records still unread) is -ESTALE and frees
 * nothing: another route cannot bind into the newer reservation and the R ring never overruns */
static void
case_h1(void)
{
	struct iau_eng6_member_cfg c;
	uint64_t w[4];
	uint16_t cid[8];
	uint32_t k, cr = 5, n = 0;

	g_use_rcons = 1;
	reset((uint32_t)iau_tile_route_need_d(cr) + 1, (uint32_t)iau_tile_route_need_r(cr));	/* one route's worth */
	g_use_rcons = 0;
	c = mcfg(0, 0, 8, cr);
	CHECK(madd(0, &c) == 0);
	CHECK(iau_eng6_member_detach(&R, &g_mm[0].m, true) == 1 && take(w) && RK(w) == IAU_TILE_R_DETACHED);
	c = mcfg(1, 0, 8, cr);					/* incarnation 2 (gen 1) replaces the reservation */
	c.gen = 1;
	CHECK(madd(1, &c) == 0 && R.resv[0] == 0);
	g_hgen[0] = 1;
	for (k = 0; k < cr; k++) {
		put_io(0, SPDK_NVME_OPC_READ, 0, k, 0x1000, FN(0), 0x100 + k);
	}
	ring();
	CHECK(eng() == cr && ssd_fetch(1, cid, NULL) == cr);
	CHECK(iau_eng6_member_detach(&R, &g_mm[1].m, true) == (int)cr + 1);	/* cr SQDEL + DETACHED, unread */
	CHECK(R.resv[0] == cr && R.resv_gen[0] == 1);
	CHECK(iau_eng6_route_release(&R, 0, 0) == -ESTALE);	/* incarnation 1's late Delete I/O CQ */
	CHECK(R.resv[0] == cr && R.need_d == iau_tile_route_need_d(cr) && R.need_r == iau_tile_route_need_r(cr));
	c = mcfg(2, 1, 8, cr);
	c.timeout_us = 100;
	CHECK(madd(2, &c) == -ENOSPC);				/* cannot bind into the reservation */
	CHECK(R.st.r_overflow == 0);
	while (take(w)) {
		n++;
	}
	CHECK(n == cr + 1 && R.st.r_overflow == 0);
	CHECK(iau_eng6_route_release(&R, 0, 1) == 0 && R.need_d == 0);	/* incarnation 2's own release */
	CHECK(madd(2, &c) == 0);
	fini_members();
}

/* (h3) re-review H3: descriptors carry the member gen (d0 cflags [15:13]). An old incarnation's IO written
 * after its detach but fetched after the rejoin becomes an orphan (one final ABORTED_SQ_DELETION, tag NONE),
 * never an SSD command; a stale RAW likewise (two slots), a stale ABORT_* acks 0, a stale REISSUE / RELEASE /
 * FLUSH is ignored (the rejoined route stays ACTIVE); all are counted in stale_gen only. The rejoined route's
 * own descriptors (gen 1) run normally. */
static void
case_h3(void)
{
	struct iau_eng6_member_cfg c;
	struct iau_eng6_member *m = &g_mm[1].m;
	struct spdk_nvme_cmd raw;
	uint64_t w[4];
	uint16_t cid = 0xEEEE;

	reset(128, 128);
	c = mcfg(0, 0, 8, 5);
	CHECK(madd(0, &c) == 0);
	CHECK(iau_eng6_member_detach(&R, &g_mm[0].m, true) == 1 && take(w));
	put_io(0, SPDK_NVME_OPC_READ, 0, 7, 0x1000, FN(0), 0xDEAD);	/* incarnation 1 (gen 0), written late */
	memset(&raw, 0, sizeof(raw));
	raw.opc = SPDK_NVME_OPC_WRITE;
	raw.nsid = NSID;
	put_raw(0, 0, &raw, FN(0), 0xDEAE);
	put_ctrl(IAU_TILE_K_ABORT_COOKIE, 0, 0xDEAD, 0xAC, 0xAD);
	put_ctrl(IAU_TILE_K_REISSUE, 0, 0, 0, 0);
	put_ctrl(IAU_TILE_K_RELEASE, 0, 0, 0, 0);
	put_ctrl(IAU_TILE_K_FLUSH, 0, 0, 0, 0);
	c = mcfg(1, 0, 8, 5);					/* the rejoin, before the engine fetched them */
	c.gen = 1;
	CHECK(madd(1, &c) == 0);
	g_hgen[0] = 1;
	put_io(0, SPDK_NVME_OPC_READ, 0, 8, 0x1000, FN(0), 0xBEEF);	/* incarnation 2's own */
	ring();
	CHECK(eng() == 7 && R.st.d_slots == 8);
	CHECK(take(w) && w[1] == 0xDEAD && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL && RT(w) == IAU_TILE_TAG_NONE);
	CHECK(take(w) && w[1] == 0xDEAE && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL && RT(w) == IAU_TILE_TAG_NONE);
	CHECK(take(w) && w[1] == 0xAD && RF(w) == IAU_TILE_RF_ACK && RC0(w) == 0 && none());
	CHECK(R.st.stale_gen == 6 && R.st.orphan_io == 0 && R.st.orphan_ack == 0 && R.st.bad_route == 0);
	CHECK(m->state == IAU_ENG6_M_ACTIVE && m->st.flushes == 0 && m->st.sqes_written == 1 && m->st.bad_ctrl == 0);
	CHECK(ssd_fetch(1, &cid, NULL) == 1 && sqe_at(1, 0).cdw10 == 8);	/* only incarnation 2's IO reached the SSD */
	ssd_post(1, cid, 0, 0);
	CHECK(eng() == 1 && take(w) && w[1] == 0xBEEF && RK(w) == IAU_TILE_R_CPL && RS(w) == 0 && none());
	fini_members();
}

/* (w2) GCB header flags: an unknown flag bit is refused; IAU_TILE_GCB_F_RCONS needs r_consumed; without the flag
 * an r_consumed pointer is ignored (no tripwire) */
static void
case_w2(void)
{
	struct iau_eng6_ring_cfg rc;
	struct iau_eng6_ring r2;
	struct iau_eng6_member_cfg c;
	uint64_t w[4], frozen;
	uint32_t k;

	reset(128, 64);
	rc = rcfg();
	rc.gcb_flags = 0x2;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);
	rc.gcb_flags = IAU_TILE_GCB_F_RCONS | 0x80000000u;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);
	rc.gcb_flags = IAU_TILE_GCB_F_RCONS;
	rc.r_consumed = NULL;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);
	rc.r_consumed = &g_rcons;
	CHECK(iau_eng6_ring_init(&r2, &rc) == 0 && r2.r_consumed == &g_rcons);
	CHECK(iau_eng6_ring_remap(&r2, g_dmem, &g_db, &g_dhead, g_r, NULL) == -EINVAL);	/* RCONS: r_consumed needed */
	rc.gcb_flags = 0;
	CHECK(iau_eng6_ring_init(&r2, &rc) == 0 && r2.r_consumed == NULL);
	CHECK(iau_eng6_ring_remap(&r2, g_dmem, &g_db, &g_dhead, g_r, &g_rcons) == 0 && r2.r_consumed == NULL);
	/* the default ring (flags 0) with a lagging host: no tripwire counts */
	rc = rcfg();
	rc.r_consumed = &g_rcons;
	CHECK(rc.gcb_flags == 0 && iau_eng6_ring_init(&R, &rc) == 0);
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	frozen = g_rcons;
	for (k = 0; k < 70; k++) {
		io_round(0, k, w);
		__atomic_store_n(&g_rcons, frozen, __ATOMIC_RELEASE);
	}
	CHECK(R.st.r_overflow == 0 && R.st.records_emitted == 70);
	fini_members();
}

/* ---- (x) random soak with the D8 model host at the A1 ring bound ---- */
#define XN 3000
enum { XQ_FREE = 0, XQ_INFLIGHT, XQ_PEND, XQ_DONE };
struct xreq {
	uint16_t route, tag;
	uint8_t raw, st, retries, notified, abort_req, timed, have_first, delivered;
	struct spdk_nvme_cmd first;	/* IO kind: the SSD's first SQE (REISSUE and echo check); RAW: the host SQE */
};
struct xroute {
	uint32_t credits, used, ctrl, flushed, gone, timed;
};
struct xcfg {
	uint32_t n, c0, c1;
	uint32_t raw_pct, err_pct, abort_pct;
	int timed0, lazy, mid_flush, end_stop;
};
static struct xreq g_x[XN];
static struct xroute g_xr[2];
static uint32_t g_xsub, g_xdone, g_xtmo, g_xquiet, g_xpost;
static uint32_t g_xerr;
static uint16_t g_xp[2][SMAX];		/* the model SSD's fetched, uncompleted commands: cid */
static uint32_t g_xpid[2][SMAX];	/* ... and the request id it read from the SQE */
static uint32_t g_xnp[2];

static void
x_dspace(uint32_t slots)
{
	/* the A15 host assert: written - d_head < d_entries (the D ring never overruns at the A1 bound) */
	CHECK(h_dwritten + slots - __atomic_load_n(&g_dhead, __ATOMIC_ACQUIRE) < g_dn);
}
static void
x_raw_put(struct xreq *q, uint32_t id)
{
	struct spdk_nvme_cmd s;

	memset(&s, 0, sizeof(s));
	s.opc = SPDK_NVME_OPC_WRITE;
	s.nsid = NSID;
	s.cid = 0xABCD;
	s.cdw10 = id * 64;
	s.cdw13 = 0x80000000u | id;
	s.dptr.prp.prp1 = 0x200000ull + (uint64_t)id * 0x1000;
	q->first = s;
	x_dspace(2);
	put_raw(q->route, q->timed ? IAU_TILE_CF_TMO : 0, &s, FN(q->route), id);
}
static void
x_submit(uint16_t route, uint32_t id, int raw)
{
	struct xreq *q = &g_x[id];

	memset(q, 0, sizeof(*q));
	q->route = route;
	q->raw = (uint8_t)raw;
	q->st = XQ_INFLIGHT;
	q->timed = g_xr[route].timed != 0;
	q->tag = IAU_TILE_TAG_NONE;
	if (!raw) {
		uint16_t nlb = (uint16_t)(rnd() % 32);
		uint64_t buf = 0x100000ull + (uint64_t)id * 0x10000 + (rnd() % 1024) * 4;

		x_dspace(1);
		put_io_f(route, (id & 1) ? SPDK_NVME_OPC_WRITE : SPDK_NVME_OPC_READ, (rnd() % 4 == 0) ? IAU_TILE_F_FUA : 0, nlb,
			 q->timed ? IAU_TILE_CF_TMO : 0, (uint64_t)id * 64, buf, FN(route), id);
	} else {
		x_raw_put(q, id);
	}
	g_xr[route].used++;
}
static void
x_deliver(struct xreq *q)
{
	CHECK(q->delivered == 0);
	q->delivered++;
	q->st = XQ_DONE;
	g_xr[q->route].used--;
	g_xdone++;
}
static void
x_record(const uint64_t w[4])
{
	uint8_t kind = RK(w), rf = RF(w);
	uint16_t tag = RT(w), route = RRT(w), st = RS(w);
	struct xreq *q;
	uint32_t id, k;

	if (kind == IAU_TILE_R_DETACHED) {
		CHECK(route < 2 && w[0] == 0 && tag == IAU_TILE_TAG_NONE && st == IAU_TILE_MARK_STATUS);
		if (route < 2) {
			CHECK(!g_xr[route].gone);
			g_xr[route].gone = 1;
			for (k = 0; k < g_xsub; k++) {
				if (g_x[k].route == route && g_x[k].st == XQ_PEND) {
					x_deliver(&g_x[k]);	/* R_DETACHED delivers the pending entries (D8) */
				}
			}
		}
		return;
	}
	if (rf & IAU_TILE_RF_ACK) {
		CHECK(tag == IAU_TILE_TAG_NONE && RC0(w) <= 1 && route < 2 && w[0] == 0xAC00u + route && RK(w) == IAU_TILE_R_CPL);
		if (route < 2 && g_xr[route].ctrl > 0) {
			g_xr[route].ctrl--;
		} else {
			CHECK(0 && "ack without an abort");
		}
		return;
	}
	id = (uint32_t)w[1];
	if (id >= g_xsub || g_x[id].st == XQ_DONE || g_x[id].st == XQ_FREE) {
		CHECK(0 && "stray record");
		return;
	}
	q = &g_x[id];
	CHECK(w[0] == FN(q->route) && route == q->route);
	if (kind == IAU_TILE_R_TIMEOUT) {
		CHECK(q->timed && st == IAU_TILE_MARK_STATUS && tag != IAU_TILE_TAG_NONE && RF(w) == 0);
		CHECK(!q->notified);	/* once per command lifetime (a RAW retry is a new command) */
		q->notified = 1;
		g_xtmo++;
		return;
	}
	if (rf & IAU_TILE_RF_PARKED) {
		int retry;

		/* a first issue (INFLIGHT) or a re-issue (PEND: the host wrote REISSUE) that failed again */
		CHECK((q->st == XQ_INFLIGHT || (q->st == XQ_PEND && !q->raw)) && kind == IAU_TILE_R_CPL && (st & 0x0FFEu) != 0 &&
		      RC0(w) == id);
		CHECK(RR(w) == (q->raw ? 0 : q->retries));
		q->tag = tag;
		if (g_xr[route].flushed) {
			q->st = XQ_PEND;	/* the host FLUSHed: FLUSH's final record delivers it (D8) */
			return;
		}
		retry = (st & S_DNR) == 0 && q->retries < 2;
		x_dspace(1);
		if (!q->raw) {
			struct spdk_nvme_cmd e = echo_at(route, iau_tile_tag_slot(tag));

			CHECK(q->have_first && memcmp(&e, &q->first, 64) == 0);	/* echo = the replayed SQE */
			if (retry) {
				put_ctrl(IAU_TILE_K_REISSUE, route, tag, 0, 0);
				q->st = XQ_PEND;
				q->retries++;
			} else {
				put_ctrl(IAU_TILE_K_RELEASE, route, tag, 0, 0);	/* before the callback */
				x_deliver(q);
			}
		} else {
			put_ctrl(IAU_TILE_K_RELEASE, route, tag, 0, 0);
			if (retry) {			/* RELEASE + a new RAW from the request (credit kept) */
				q->retries++;
				q->notified = 0;
				x_raw_put(q, id);
			} else {
				x_deliver(q);
			}
		}
		return;
	}
	CHECK(q->st == XQ_INFLIGHT || q->st == XQ_PEND);
	if (kind == IAU_TILE_R_ABORTED && st == S_ABRQ) {
		CHECK(q->abort_req);
	}
	if (kind == IAU_TILE_R_CPL) {
		CHECK(RC0(w) == id && RF(w) == 0);
		CHECK(RR(w) == (q->raw ? 0 : q->retries));
	}
	x_deliver(q);
}
static void
x_take_all(int lazy)
{
	uint64_t w[4];

	while ((!lazy || rnd() % 5 != 0) && take(w)) {
		x_record(w);
	}
}
static void
x_ssd(int i, int mode)	/* mode 0: complete a random subset; 1: everything; 2: fetch only; 3: a subset, keep >= 1 */
{
	struct spdk_nvme_cmd cmds[SMAX];
	uint16_t cids[SMAX];
	uint32_t n = ssd_fetch(i, cids, cmds), k, r;

	for (k = 0; k < n; k++) {
		const struct spdk_nvme_cmd *cm = &cmds[k];
		uint32_t id = (cm->cdw13 & 0x80000000u) ? (cm->cdw13 & 0xFFFFu) :
			      (uint32_t)((((uint64_t)cm->cdw11 << 32) | cm->cdw10) / 64);

		CHECK(id < g_xsub);
		if (id < g_xsub) {
			struct xreq *q = &g_x[id];

			CHECK(q->route == i && (q->st == XQ_INFLIGHT || q->st == XQ_PEND));
			if (q->raw) {
				struct spdk_nvme_cmd want = q->first;

				want.cid = cm->cid;
				CHECK(memcmp(cm, &want, 64) == 0);
			} else if (!q->have_first) {
				q->first = *cm;
				q->have_first = 1;
				CHECK(cm->nsid == NSID && (cm->cdw12 & 0xFFFFu) < 32 && cm->dptr.prp.prp1 >= 0x100000ull);
			} else {
				CHECK(memcmp(cm, &q->first, 64) == 0);	/* REISSUE: the same SQE, the same tag */
			}
		}
		g_xpid[i][g_xnp[i]] = id;
		g_xp[i][g_xnp[i]++] = cids[k];
	}
	if (mode == 2) {
		return;
	}
	r = mode == 1 ? g_xnp[i] : mode == 3 ? (g_xnp[i] > 1 ? (uint32_t)(rnd() % g_xnp[i]) : 0) :
	    (g_xnp[i] != 0 ? (uint32_t)(rnd() % (g_xnp[i] + 1)) : 0);
	while (r-- > 0 && g_xnp[i] > 0) {
		uint32_t j = (uint32_t)(rnd() % g_xnp[i]), p = (uint32_t)(rnd() % 100);
		uint16_t st = p < g_xerr ? S_NNR : p < g_xerr + 2 ? S_LBA : 0;

		ssd_post(i, g_xp[i][j], st, g_xpid[i][j]);	/* cdw0 = the request id */
		g_xnp[i]--;
		g_xp[i][j] = g_xp[i][g_xnp[i]];
		g_xpid[i][j] = g_xpid[i][g_xnp[i]];
	}
}
static void
x_abort(uint16_t route)
{
	uint32_t k, n;

	if (g_xsub == 0 || g_xr[route].ctrl >= 2 || g_xr[route].flushed || g_xr[route].gone) {
		return;
	}
	for (n = 0, k = (uint32_t)(rnd() % g_xsub); n < 64; n++, k = (k + 1) % g_xsub) {
		if (g_x[k].st == XQ_INFLIGHT && g_x[k].route == route) {
			x_dspace(1);
			put_ctrl(IAU_TILE_K_ABORT_COOKIE, route, k, 0xAC00u + route, k);
			g_x[k].abort_req = 1;
			g_xr[route].ctrl++;
			return;
		}
	}
}
static void
x_quiet_check(void)
{
	const volatile struct iau_tile_rec *s = &g_r[h_rhead];
	uint64_t w2, w3 = iau_tile_rec_peek(s, &w2);
	int i;

	if (__atomic_load_n(&g_dhead, __ATOMIC_ACQUIRE) != h_dwritten || iau_tile_rec_ready(w3, h_rphase)) {
		return;
	}
	g_xquiet++;
	for (i = 0; i < 2; i++) {
		if (g_mm[i].m.state != IAU_ENG6_M_GONE) {
			CHECK(iau_eng6_inflight(&g_mm[i].m) == g_xr[i].used);	/* engine slots == host credits */
		}
	}
}
static void
x_run(const struct xcfg *xc)
{
	struct iau_eng6_member_cfg c;
	uint32_t i, it = 0, nd, nr, quiet0 = g_xquiet, since_stop = 0, post0 = g_xpost;
	int smode;
	int fails0 = fails;

	nd = (uint32_t)(iau_tile_route_need_d(xc->c0) + iau_tile_route_need_d(xc->c1)) + 1;
	nr = (uint32_t)(iau_tile_route_need_r(xc->c0) + iau_tile_route_need_r(xc->c1));
	g_use_rcons = 1;
	reset(nd, nr);					/* the tight A1 bound */
	g_use_rcons = 0;
	memset(g_x, 0, sizeof(g_x));
	memset(g_xr, 0, sizeof(g_xr));
	memset(g_xnp, 0, sizeof(g_xnp));
	g_xsub = g_xdone = 0;
	g_xerr = xc->err_pct;
	for (i = 0; i < 2; i++) {
		c = mcfg((int)i, (uint16_t)i, 32, i == 0 ? xc->c0 : xc->c1);
		c.timeout_us = (i == 0 && xc->timed0) ? 40 : 0;
		CHECK(madd((int)i, &c) == 0);
		g_xr[i].credits = c.credits;
		g_xr[i].timed = c.timeout_us != 0;
	}
	while (g_xsub < xc->n && it++ < 200000) {
		uint32_t tries;

		for (tries = 0; tries < 8 && g_xsub < xc->n; tries++) {
			uint16_t r = (uint16_t)(rnd() % 2);

			if (g_xr[r].flushed || g_xr[r].used >= g_xr[r].credits) {
				continue;
			}
			x_submit(r, g_xsub++, (uint32_t)(rnd() % 100) < xc->raw_pct);
		}
		if ((uint32_t)(rnd() % 100) < xc->abort_pct) {
			x_abort((uint16_t)(rnd() % 2));
		}
		ring();
		g_now += rnd() % 16;
		eng();
		x_quiet_check();
		smode = since_stop > 0 ? 2 : 0;
		if (xc->end_stop == 1 && g_mm[0].m.state == IAU_ENG6_M_ACTIVE && g_xsub >= xc->n * 3 / 4 &&
		    iau_eng6_inflight(&g_mm[0].m) - g_mm[0].m.n_parked + iau_eng6_inflight(&g_mm[1].m) -
		    g_mm[1].m.n_parked > 0) {
			/* target-initiated (controller disable, V9 phase 1) with commands at the SSD; the host does
			 * not know and keeps going; in this pass the SSD completes some but keeps at least one */
			iau_eng6_member_stop(&R, &g_mm[0].m);
			iau_eng6_member_stop(&R, &g_mm[1].m);
			smode = 3;
		}
		/* after the stop pass the device model completes nothing it holds (they are dropped at detach) */
		if (g_mm[0].m.state == IAU_ENG6_M_STOPPED) {
			since_stop++;
		}
		x_ssd(0, smode);
		x_ssd(1, smode);
		eng();
		x_quiet_check();
		if (xc->mid_flush && !g_xr[1].flushed && g_xsub >= xc->n / 2) {
			x_dspace(1);
			put_ctrl(IAU_TILE_K_FLUSH, 1, 0, 0, 0);	/* route 1, records unconsumed: no more submits */
			g_xr[1].flushed = 1;
		}
		x_take_all(xc->lazy);
		ring();
	}
	CHECK(g_xsub == xc->n);
	if (!xc->end_stop) {
		/* host teardown (D11): FLUSH each route (with records unconsumed), drain until every IO is back,
		 * then the target detaches */
		ring();
		eng();
		g_xerr = 50;				/* fresh parked slots for FLUSH to dispose */
		x_ssd(0, 0);
		x_ssd(1, 0);
		eng();
		g_xerr = xc->err_pct;
		for (i = 0; i < 2; i++) {
			if (!g_xr[i].flushed) {
				x_dspace(1);
				put_ctrl(IAU_TILE_K_FLUSH, (uint16_t)i, 0, 0, 0);
				g_xr[i].flushed = 1;
			}
		}
		for (it = 0; g_xdone < xc->n && it < 100000; it++) {
			ring();
			g_now += rnd() % 16;
			eng();
			x_ssd(0, 1);
			x_ssd(1, 1);
			eng();
			x_take_all(0);
		}
		CHECK(g_xdone == xc->n);
		for (i = 0; i < 2; i++) {
			CHECK(iau_eng6_inflight(&g_mm[i].m) == 0 && g_mm[i].m.state == IAU_ENG6_M_FLUSHED);
			CHECK(iau_eng6_member_detach(&R, &g_mm[i].m, true) == 1);
		}
		x_take_all(0);
	} else {
		if (xc->end_stop == 2) {
			/* stop and detach at once, with fresh PARKED records unconsumed: the parked slots are dropped
			 * and the host's dispositions (pending list) and R_DETACHED cover them (D11). A few fresh IOs
			 * (host credits permitting) and an SSD that fails everything it holds make sure some park. */
			x_take_all(0);
			for (i = 0; i < 2; i++) {
				uint32_t k;

				for (k = 0; k < 2 && !g_xr[i].flushed && g_xr[i].used < g_xr[i].credits && g_xsub < XN; k++) {
					x_submit((uint16_t)i, g_xsub++, 0);
				}
			}
			ring();
			eng();
			g_xerr = 100;
			x_ssd(0, 1);
			x_ssd(1, 1);
			eng();
			iau_eng6_member_stop(&R, &g_mm[0].m);
			iau_eng6_member_stop(&R, &g_mm[1].m);
		} else {
			/* stopped since 3/4 of the run: a few more passes, then the final detach (V9 phase 2) */
			for (it = 0; it < 3; it++) {
				ring();
				g_now += rnd() % 16;
				eng();
				x_ssd(0, 2);
				x_ssd(1, 2);
				eng();
				x_take_all(xc->lazy);
			}
			ring();
			eng();
			x_ssd(0, 2);
			x_ssd(1, 2);
		}
		for (i = 0; i < 2; i++) {
			iau_eng6_member_detach(&R, &g_mm[i].m, true);
		}
		/* m5: the host has not seen R_DETACHED yet and keeps submitting: those IOs are orphans */
		for (i = 0; i < 2; i++) {
			uint32_t k;

			for (k = 0; k < 3 && !g_xr[i].flushed && g_xr[i].used < g_xr[i].credits && g_xsub < XN; k++) {
				x_submit((uint16_t)i, g_xsub++, 0);
				g_xpost++;
			}
		}
		post0 = g_xpost - post0;
		ring();
		for (it = 0; it < 50 && g_xdone < g_xsub; it++) {
			x_take_all(0);
			ring();
			eng();			/* orphans: descriptors written after the detach */
		}
		x_take_all(0);
	}
	CHECK(g_xdone == g_xsub && none());
	for (i = 0; i < g_xsub; i++) {
		if (g_x[i].delivered != 1) {
			CHECK(g_x[i].delivered == 1);
			break;
		}
	}
	for (i = 0; i < 2; i++) {
		struct iau_eng6_member *m = &g_mm[i].m;

		CHECK(g_xr[i].gone && g_xr[i].used == 0 && g_xr[i].ctrl == 0 && m->state == IAU_ENG6_M_GONE);
		CHECK(m->st.bad_cid == 0 && m->st.bad_ctrl == 0 && m->st.bad_sqhd == 0);
		CHECK(m->st.credit_stalls == 0 && m->st.sq_full_stalls == 0);	/* the tripwires: 0 on a clean run */
		CHECK(m->st.sqes_written == m->st.cqes_consumed - m->st.bad_cid + m->st.dropped_busy);
		CHECK(m->st.rec_detached == 1 && m->st.peak_inflight <= m->credits);
		if (!xc->end_stop) {
			CHECK(m->st.dropped_busy == 0 && m->st.parked_dropped == 0);
		}
	}
	CHECK(R.st.r_overflow == 0 && R.st.bad_kind == 0 && R.st.bad_db == 0);
	CHECK(R.st.peak_slots <= xc->c0 + xc->c1);
	CHECK(g_xquiet > quiet0);
	if (xc->err_pct > 0) {
		CHECK(g_mm[0].m.st.rec_err_parked + g_mm[1].m.st.rec_err_parked > 0);
	}
	if (xc->end_stop == 1) {
		CHECK(g_mm[0].m.st.dropped_busy + g_mm[1].m.st.dropped_busy > 0);	/* the device-model drops */
		CHECK(g_mm[0].m.st.rec_sqdel + g_mm[1].m.st.rec_sqdel > g_mm[0].m.st.dropped_busy + g_mm[1].m.st.dropped_busy);
	}
	if (xc->end_stop == 2) {
		CHECK(g_mm[0].m.st.parked_dropped + g_mm[1].m.st.parked_dropped > 0);
	}
	if (xc->end_stop) {
		CHECK(R.st.orphan_io >= post0);		/* every post-detach IO got its one final record */
	}
	if (xc->end_stop == 0 && xc->err_pct > 0) {
		CHECK(g_mm[0].m.st.rec_sqdel + g_mm[1].m.st.rec_sqdel > 0);	/* FLUSH disposed parked slots */
	}
	printf("x_run c=%u/%u end_stop=%d: parked=%" PRIu64 " reissues=%" PRIu64 " releases=%" PRIu64 " raw=%" PRIu64
	       " acks=%" PRIu64 " abort_req=%" PRIu64 " timeouts=%" PRIu64 " sqdel=%" PRIu64 " dropped_busy=%" PRIu64
	       " parked_dropped=%" PRIu64 " orphan_io=%" PRIu64 " bad_route=%" PRIu64 "\n", xc->c0, xc->c1, xc->end_stop,
	       g_mm[0].m.st.rec_err_parked + g_mm[1].m.st.rec_err_parked, g_mm[0].m.st.reissues + g_mm[1].m.st.reissues,
	       g_mm[0].m.st.releases + g_mm[1].m.st.releases, g_mm[0].m.st.raw_fetched + g_mm[1].m.st.raw_fetched,
	       g_mm[0].m.st.rec_ack + g_mm[1].m.st.rec_ack, g_mm[0].m.st.rec_abort_req + g_mm[1].m.st.rec_abort_req,
	       g_mm[0].m.st.rec_timeout + g_mm[1].m.st.rec_timeout, g_mm[0].m.st.rec_sqdel + g_mm[1].m.st.rec_sqdel,
	       g_mm[0].m.st.dropped_busy + g_mm[1].m.st.dropped_busy, g_mm[0].m.st.parked_dropped + g_mm[1].m.st.parked_dropped,
	       R.st.orphan_io, R.st.bad_route);
	if (fails != fails0) {
		printf("  ... in x_run(n=%u c=%u/%u raw=%u err=%u abort=%u timed=%d lazy=%d mid_flush=%d end_stop=%d)\n",
		       xc->n, xc->c0, xc->c1, xc->raw_pct, xc->err_pct, xc->abort_pct, xc->timed0, xc->lazy, xc->mid_flush,
		       xc->end_stop);
	}
	fini_members();
}
static void
case_x(void)
{
	const struct xcfg cfgs[] = {
		{ XN, 6, 5, 0, 0, 0, 0, 0, 0, 0 },	/* plain */
		{ XN, 6, 5, 20, 8, 3, 1, 1, 0, 0 },	/* RAW, errors, aborts, timeouts, lazy host */
		{ XN, 12, 3, 30, 10, 5, 1, 1, 1, 0 },	/* + a mid-run FLUSH of route 1 */
		{ XN - 16, 6, 5, 20, 8, 3, 1, 1, 0, 1 },	/* target stop at 3/4, device drops, detach */
		{ XN - 16, 31, 1, 25, 6, 4, 1, 0, 1, 1 },	/* asymmetric routes, mid FLUSH, stop */
		{ XN - 16, 6, 5, 20, 8, 3, 1, 1, 0, 2 },	/* stop + detach with PARKED records unconsumed */
		{ XN - 16, 12, 3, 30, 10, 5, 1, 0, 1, 2 },
	};
	unsigned k;

	g_xtmo = 0;
	g_xpost = 0;
	for (k = 0; k < sizeof(cfgs) / sizeof(cfgs[0]); k++) {
		x_run(&cfgs[k]);
	}
	CHECK(g_xtmo > 0 && g_xpost > 0);
	printf("x_soak runs=%u quiet_checks=%u timeouts=%u post_detach_ios=%u\n", k, g_xquiet, g_xtmo, g_xpost);
}

/* (y) the optional R-overflow tripwire: a host whose consumed count lags by a full ring is reported */
static void
case_y(void)
{
	struct iau_eng6_member_cfg c;
	uint64_t w[4], frozen;
	uint32_t k;

	g_use_rcons = 1;
	reset(128, 64);
	g_use_rcons = 0;
	c = mcfg(0, 0, 16, 15);
	CHECK(madd(0, &c) == 0);
	for (k = 0; k < 70; k++) {
		io_round(0, k, w);
	}
	CHECK(R.st.r_overflow == 0 && R.st.records_emitted == 70);
	frozen = g_rcons;
	for (k = 0; k < 70; k++) {
		io_round(0, k, w);
		__atomic_store_n(&g_rcons, frozen, __ATOMIC_RELEASE);
	}
	CHECK(R.st.r_overflow == 70 - 64);
	fini_members();
}

/* ---- (z) three threads: model host, engine, model SSD, with exactly the contract's orderings (d_tail
 * release -> acquire, d_head release -> acquire, SQ doorbell, CQE status word, CQ-head doorbell, the record
 * publish / peek, the R-consumed word); ThreadSanitizer checks them (run_c_tests.sh tsan) ---- */
#define ZN 30000u
#define ZE 64u		/* SSD SQ / CQ entries */
#define ZC 40u		/* credits */
#define ZD 128u		/* >= need_d(40) + 1 = 124 */
#define ZR 128u		/* >= need_r(40) = 123 */
static struct {
	uint64_t d[ZD * 8] __attribute__((aligned(64)));
	struct iau_tile_rec r[ZR] __attribute__((aligned(64)));
	uint64_t sq[ZE * 8] __attribute__((aligned(64)));
	uint64_t cq[ZE * 2] __attribute__((aligned(64)));
	uint64_t echo[ZE * 8] __attribute__((aligned(64)));
	uint32_t db, sq_db, cq_db, sink;
	uint64_t dhead, rcons;
	int stop;
	uint32_t ssd_overrun;
	struct iau_eng6_ring ring;
	struct iau_eng6_member m;
} Z;
static uint8_t z_st[ZN], z_retries[ZN], z_ntmo[ZN], z_deliv[ZN];

static uint64_t
z_xs(uint64_t *s)
{
	*s ^= *s << 13;
	*s ^= *s >> 7;
	*s ^= *s << 17;
	return *s;
}
static uint64_t
z_ns(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}
static void *
z_engine(void *a)
{
	uint64_t now = 0;

	(void)a;
	while (!__atomic_load_n(&Z.stop, __ATOMIC_ACQUIRE)) {
		iau_eng6_ring_poll(&Z.ring, now++);	/* a synthetic clock: 1 us per poll */
	}
	return NULL;
}
static void *
z_ssd(void *a)
{
	uint64_t rng = 0x9E3779B97F4A7C15ull;
	uint32_t head = 0, cq_tail = 0, np = 0;
	uint8_t phase = 1;
	uint16_t pend[ZE];

	(void)a;
	while (!__atomic_load_n(&Z.stop, __ATOMIC_ACQUIRE)) {
		uint32_t db = __atomic_load_n(&Z.sq_db, __ATOMIC_ACQUIRE);

		while (head != db) {
			struct spdk_nvme_cmd c;

			memcpy(&c, &Z.sq[(size_t)head * 8], 64);
			if (np >= ZE) {
				Z.ssd_overrun++;
				break;
			}
			pend[np++] = c.cid;
			head = (head + 1) % ZE;
		}
		if (np > 0 && (z_xs(&rng) & 3) != 0) {
			uint32_t j = (uint32_t)(z_xs(&rng) % np);

			if ((cq_tail + 1) % ZE != __atomic_load_n(&Z.cq_db, __ATOMIC_ACQUIRE)) {
				uint16_t st = z_xs(&rng) % 32 == 0 ? S_NNR : 0;
				uint64_t *c = &Z.cq[(size_t)cq_tail * 2];

				c[0] = pend[j];
				__atomic_store_n(&c[1], (uint64_t)head | (1ull << 16) | ((uint64_t)pend[j] << 32) |
						 ((uint64_t)((st & 0xFFFEu) | phase) << 48), __ATOMIC_RELEASE);
				if (++cq_tail == ZE) {
					cq_tail = 0;
					phase ^= 1;
				}
				pend[j] = pend[--np];
			}
		}
	}
	return NULL;
}
struct zctl {
	uint64_t d[8];
};
static void
case_z(void)
{
	struct iau_eng6_ring_cfg rc;
	struct iau_eng6_member_cfg c;
	pthread_t te, ts;
	struct zctl q[2 * ZC + 8];
	uint64_t abort_end[4], rng = 0xD1B54A32D192ED03ull, t_end, written = 0, taken = 0;
	uint32_t nq = 0, sub = 0, done = 0, used = 0, ctrl = 0, h_tail = 0, r_head = 0, k;
	uint32_t dfull = 0, late_head = 0, n_ack = 0, n_tmo = 0, n_park = 0, n_abrt = 0, ab_head = 0, ab_tail = 0;
	uint8_t r_phase = 1;
	char line[IAU_ENG6_LINE_MAX];

	memset(&Z, 0, sizeof(Z));
	memset(z_st, 0, sizeof(z_st));
	memset(z_retries, 0, sizeof(z_retries));
	memset(z_ntmo, 0, sizeof(z_ntmo));
	memset(z_deliv, 0, sizeof(z_deliv));
	memset(&rc, 0, sizeof(rc));
	rc.gid = 9;
	rc.nk = 1;
	rc.d = Z.d;
	rc.d_entries = ZD;
	rc.d_stride = 64;
	rc.db = &Z.db;
	rc.d_head_out = &Z.dhead;
	rc.r = Z.r;
	rc.r_entries = ZR;
	rc.r_consumed = &Z.rcons;
	rc.gcb_flags = IAU_TILE_GCB_F_RCONS;
	CHECK(iau_eng6_ring_init(&Z.ring, &rc) == 0);
	memset(&c, 0, sizeof(c));
	c.route = 0;
	c.qid = 1;
	c.lba_shift = SHIFT;
	c.entries = c.sq_entries = c.cq_entries = ZE;
	c.credits = ZC;
	c.nsid = NSID;
	c.timeout_us = 300;
	c.ssd_sq = Z.sq;
	c.ssd_cq = Z.cq;
	c.ssd_sq_db = &Z.sq_db;
	c.ssd_cq_db = &Z.cq_db;
	c.host_sink = &Z.sink;
	c.echo = Z.echo;
	CHECK(iau_eng6_member_init(&Z.m, &c) == 0 && iau_eng6_member_add(&Z.ring, &Z.m) == 0);
	CHECK(pthread_create(&te, NULL, z_engine, NULL) == 0);
	CHECK(pthread_create(&ts, NULL, z_ssd, NULL) == 0);
	t_end = z_ns() + 60ull * 1000000000ull;		/* a broken protocol fails instead of hanging */
	while (done < ZN && z_ns() < t_end) {
		int wrote = 0;

		/* consume records: w3 (acquire) first, then w2, then w0 / w1 */
		for (k = 0; k < 64; k++) {
			const volatile struct iau_tile_rec *s = &Z.r[r_head];
			uint64_t w2, w3 = iau_tile_rec_peek(s, &w2), w0, w1;
			uint8_t kind, rf;
			uint32_t id;

			if (!iau_tile_rec_ready(w3, r_phase)) {
				break;
			}
			w0 = s->w0;
			w1 = s->w1;
			if (++r_head == ZR) {
				r_head = 0;
				r_phase ^= 1;
			}
			taken++;
			kind = iau_tile_w2_kind(w2);
			rf = iau_tile_w2_rflags(w2);
			if (rf & IAU_TILE_RF_ACK) {
				/* the engine published d_head past the ABORT before its ack (A15 assert soundness) */
				if (ab_head == ab_tail || __atomic_load_n(&Z.dhead, __ATOMIC_ACQUIRE) < abort_end[ab_head % 4]) {
					late_head++;
				}
				ab_head++;
				ctrl--;
				n_ack++;
				continue;
			}
			id = (uint32_t)w1;
			if (id >= sub || z_st[id] == 0 || z_st[id] == 3 || w0 != 0xF0) {
				CHECK(0 && "z: stray record");
				continue;
			}
			if (kind == IAU_TILE_R_TIMEOUT) {
				n_tmo++;
				if (++z_ntmo[id] > 1) {
					CHECK(0 && "z: a second TIMEOUT for one command");
				}
				continue;
			}
			if (rf & IAU_TILE_RF_PARKED) {
				uint16_t tag = iau_tile_w3_tag(w3);
				struct spdk_nvme_cmd e;
				int retry = z_retries[id] < 2;

				memcpy(&e, &Z.echo[(size_t)iau_tile_tag_slot(tag) * 8], 64);
				CHECK(e.cid == tag && e.cdw10 == id * 64);
				n_park++;
				q[nq].d[0] = iau_tile_d0_ctrl(retry ? IAU_TILE_K_REISSUE : IAU_TILE_K_RELEASE, 0, 0);
				q[nq].d[2] = tag;
				nq++;
				if (retry) {
					z_retries[id]++;
					z_st[id] = 2;
				} else {
					z_st[id] = 3;
					z_deliv[id]++;
					done++;
					used--;
				}
				continue;
			}
			if (kind == IAU_TILE_R_ABORTED) {
				n_abrt++;
			}
			z_st[id] = 3;
			z_deliv[id]++;
			done++;
			used--;
		}
		__atomic_store_n(&Z.rcons, taken, __ATOMIC_RELEASE);	/* before the next d_tail store */
		/* dispositions first, then new IOs and an occasional abort; the D space assert (A15) */
		for (k = 0; k < nq || (used < ZC && sub < ZN); ) {
			uint64_t d[8], head = __atomic_load_n(&Z.dhead, __ATOMIC_ACQUIRE);

			if (written + 1 - head >= ZD) {
				dfull++;		/* would overrun: never at the A1 bound */
				break;
			}
			if (k < nq) {
				memcpy(d, q[k].d, sizeof(d));
				k++;
			} else if (ctrl < 2 && sub > 0 && z_xs(&rng) % 64 == 0) {
				uint32_t id = (uint32_t)(z_xs(&rng) % sub);

				memset(d, 0, sizeof(d));
				d[0] = iau_tile_d0_ctrl(IAU_TILE_K_ABORT_COOKIE, 0, 0);
				d[2] = id;
				ctrl++;
				abort_end[ab_tail % 4] = written + 1;
				ab_tail++;
			} else {
				memset(d, 0, sizeof(d));
				d[0] = iau_tile_d0((sub & 1) ? SPDK_NVME_OPC_WRITE : SPDK_NVME_OPC_READ, 0, 0,
						 (uint16_t)(z_xs(&rng) % 32), IAU_TILE_CF_TMO);
				d[1] = (uint64_t)sub * 64;
				d[2] = 0x100000ull + (uint64_t)sub * 0x10000 + (z_xs(&rng) % 1024) * 4;
				d[5] = 0xF0;
				d[6] = sub;
				z_st[sub] = 1;
				sub++;
				used++;
			}
			memcpy(&Z.d[(size_t)h_tail * 8], d, 64);
			h_tail = (h_tail + 1) % ZD;
			written++;
			wrote = 1;
		}
		if (k > 0 && k < nq) {
			memmove(&q[0], &q[k], (nq - k) * sizeof(q[0]));
		}
		nq = k < nq ? nq - k : 0;
		if (wrote) {
			__atomic_store_n(&Z.db, h_tail, __ATOMIC_RELEASE);	/* descriptors before d_tail */
		}
	}
	__atomic_store_n(&Z.stop, 1, __ATOMIC_RELEASE);
	CHECK(pthread_join(te, NULL) == 0 && pthread_join(ts, NULL) == 0);
	CHECK(done == ZN && sub == ZN && used == 0 && dfull == 0 && late_head == 0 && Z.ssd_overrun == 0);
	for (k = 0; k < ZN; k++) {
		if (z_deliv[k] != 1) {
			CHECK(z_deliv[k] == 1);
			break;
		}
	}
	CHECK(Z.m.st.credit_stalls == 0 && Z.m.st.sq_full_stalls == 0 && Z.m.st.bad_cid == 0 && Z.m.st.bad_ctrl == 0);
	CHECK(Z.ring.st.r_overflow == 0 && iau_eng6_inflight(&Z.m) == 0 && n_park > 0 && n_ack > 0);
	CHECK(Z.m.st.rec_ack == n_ack && Z.m.st.rec_timeout == n_tmo && Z.m.st.rec_abort_req == n_abrt);
	CHECK(Z.m.st.sqes_written == Z.m.st.cqes_consumed);
	CHECK(iau_eng6_member_detach(&Z.ring, &Z.m, true) == 1 && Z.ring.st.records_emitted == taken + 1);
	iau_eng6_fmt_stats(line, sizeof(line), &Z.ring, &Z.m, 0);
	printf("z_threads n=%u parked=%u acks=%u aborted=%u timeouts=%u %s\n", ZN, n_park, n_ack, n_abrt, n_tmo,
	       strstr(line, " sqes_written=") != NULL ? strstr(line, " sqes_written=") + 1 : line);
	iau_eng6_member_fini(&Z.m);
}

/* (z2) D-slot reuse ordered by the GCB d_head alone: the host writes RELEASE descriptors for a route with no
 * member (bad_route: no record at all, so nothing else synchronises) and reuses a slot only once its acquire
 * load of d_head covers it; TSan sees the engine's descriptor loads ordered before the overwrite only through
 * the release store of d_head */
#define Z2N 100000u
static struct {
	uint64_t d[64 * 8] __attribute__((aligned(64)));
	struct iau_tile_rec r[64] __attribute__((aligned(64)));
	uint32_t db;
	uint64_t dhead;
	int stop;
	struct iau_eng6_ring ring;
} Z2;
static void *
z2_engine(void *a)
{
	(void)a;
	while (!__atomic_load_n(&Z2.stop, __ATOMIC_ACQUIRE)) {
		iau_eng6_ring_poll(&Z2.ring, 0);
	}
	return NULL;
}
static void
case_z2(void)
{
	struct iau_eng6_ring_cfg rc;
	pthread_t te;
	uint64_t written = 0, t_end;
	uint32_t tail = 0, i, waits = 0;

	memset(&Z2, 0, sizeof(Z2));
	memset(&rc, 0, sizeof(rc));
	rc.nk = 1;
	rc.d = Z2.d;
	rc.d_entries = 64;
	rc.d_stride = 64;
	rc.db = &Z2.db;
	rc.d_head_out = &Z2.dhead;
	rc.r = Z2.r;
	rc.r_entries = 64;
	CHECK(iau_eng6_ring_init(&Z2.ring, &rc) == 0);
	CHECK(pthread_create(&te, NULL, z2_engine, NULL) == 0);
	t_end = z_ns() + 60ull * 1000000000ull;
	for (i = 0; i < Z2N && z_ns() < t_end; i++) {
		uint64_t d[8] = { iau_tile_d0_ctrl(IAU_TILE_K_RELEASE, 7, 0), 0, i, 0, 0, 0, 0, 0 };

		while (written + 1 - __atomic_load_n(&Z2.dhead, __ATOMIC_ACQUIRE) >= 64 && z_ns() < t_end) {
			waits++;
			__atomic_store_n(&Z2.db, tail, __ATOMIC_RELEASE);
		}
		memcpy(&Z2.d[(size_t)tail * 8], d, sizeof(d));
		tail = (tail + 1) % 64;
		written++;
		if ((i & 7) == 7) {
			__atomic_store_n(&Z2.db, tail, __ATOMIC_RELEASE);
		}
	}
	__atomic_store_n(&Z2.db, tail, __ATOMIC_RELEASE);
	while (__atomic_load_n(&Z2.dhead, __ATOMIC_ACQUIRE) != written && z_ns() < t_end) {
	}
	__atomic_store_n(&Z2.stop, 1, __ATOMIC_RELEASE);
	CHECK(pthread_join(te, NULL) == 0);
	CHECK(written == Z2N && Z2.dhead == Z2N && Z2.ring.st.bad_route == Z2N && Z2.ring.st.records_emitted == 0);
	printf("z2_d_head n=%u waits=%u\n", Z2N, waits);
}

/* (z3) CQ-slot reuse ordered by the CQ-head doorbell alone: the model SSD posts CQEs for no command (bad_cid:
 * no record, no SQ traffic) and reuses a CQ slot only once its acquire load of the CQ-head doorbell has passed
 * it; TSan sees the engine's CQE loads ordered before the overwrite only through that release store */
#define Z3N 100000u
#define Z3E 8u
static struct {
	uint64_t sq[Z3E * 8], cq[Z3E * 2], echo[Z3E * 8];
	uint32_t sq_db, cq_db, sink;
	int stop;
	struct iau_eng6_ring ring;
	struct iau_eng6_member m;
	uint64_t d[64 * 8];
	struct iau_tile_rec r[64];
	uint32_t db;
	uint64_t dhead;
} Z3;
static void *
z3_engine(void *a)
{
	(void)a;
	while (!__atomic_load_n(&Z3.stop, __ATOMIC_ACQUIRE)) {
		iau_eng6_ring_poll(&Z3.ring, 0);
	}
	return NULL;
}
static void
case_z3(void)
{
	struct iau_eng6_ring_cfg rc;
	struct iau_eng6_member_cfg c;
	pthread_t te;
	uint64_t t_end;
	uint32_t i, tail = 0;
	uint8_t phase = 1;

	memset(&Z3, 0, sizeof(Z3));
	memset(&rc, 0, sizeof(rc));
	rc.nk = 1;
	rc.d = Z3.d;
	rc.d_entries = 64;
	rc.d_stride = 64;
	rc.db = &Z3.db;
	rc.d_head_out = &Z3.dhead;
	rc.r = Z3.r;
	rc.r_entries = 64;
	CHECK(iau_eng6_ring_init(&Z3.ring, &rc) == 0);
	memset(&c, 0, sizeof(c));
	c.qid = 1;
	c.lba_shift = SHIFT;
	c.entries = c.sq_entries = c.cq_entries = Z3E;
	c.credits = Z3E - 1;
	c.nsid = NSID;
	c.ssd_sq = Z3.sq;
	c.ssd_cq = Z3.cq;
	c.ssd_sq_db = &Z3.sq_db;
	c.ssd_cq_db = &Z3.cq_db;
	c.host_sink = &Z3.sink;
	c.echo = Z3.echo;
	CHECK(iau_eng6_member_init(&Z3.m, &c) == 0 && iau_eng6_member_add(&Z3.ring, &Z3.m) == 0);
	CHECK(pthread_create(&te, NULL, z3_engine, NULL) == 0);
	t_end = z_ns() + 60ull * 1000000000ull;
	for (i = 0; i < Z3N && z_ns() < t_end; i++) {
		uint64_t *e = &Z3.cq[(size_t)tail * 2];

		while ((tail + 1) % Z3E == __atomic_load_n(&Z3.cq_db, __ATOMIC_ACQUIRE) && z_ns() < t_end) {
		}
		e[0] = i;
		__atomic_store_n(&e[1], (0xFFFFull << 32) | ((uint64_t)phase << 48), __ATOMIC_RELEASE);
		if (++tail == Z3E) {
			tail = 0;
			phase ^= 1;
		}
	}
	while (__atomic_load_n(&Z3.cq_db, __ATOMIC_ACQUIRE) != tail && z_ns() < t_end) {
	}
	__atomic_store_n(&Z3.stop, 1, __ATOMIC_RELEASE);
	CHECK(pthread_join(te, NULL) == 0);
	CHECK(Z3.m.st.cqes_consumed == Z3N && Z3.m.st.bad_cid == Z3N && Z3.m.st.bad_sqhd == 0 &&
	      Z3.ring.st.records_emitted == 0);
	printf("z3_cq_db n=%u cq_db_writes=%" PRIu64 "\n", Z3N, Z3.m.st.cq_db_writes);
	iau_eng6_member_fini(&Z3.m);
}

/* (z4) the private-ring rule (P4.5 fix A): the ring's last member detaching with emit fetches D up to the
 * detach-time d_tail, however many descriptors (K = 1, 64, 65: more than one poll budget), answers each with the
 * memberless rule's one final record (no SSD command), stores the GCB d_head, and only then writes R_DETACHED as
 * the ring's last record; nothing follows on later polls. emit=false fetches nothing. A non-last member keeps the
 * shared-ring order (R_DETACHED at once, later descriptors orphaned after it). */
static void
z4_one(uint32_t k_unfetched)
{
	struct iau_eng6_member_cfg c;
	uint64_t w[4];
	uint32_t i;
	int rc;

	reset(512, 512);
	c = mcfg(0, 0, 128, 100);	/* need 3 x 100 + 3 < 512 (A1) */
	CHECK(madd(0, &c) == 0);
	/* one IO the engine issued before, still at the SSD at the detach */
	put_io(0, SPDK_NVME_OPC_READ, 0, 1000, 0x10000, FN(0), 1000);
	ring();
	CHECK(eng() == 1 && ssd_fetch(0, NULL, NULL) == 1);
	for (i = 0; i < k_unfetched; i++) {
		put_io(0, SPDK_NVME_OPC_READ, 0, i, 0x10000, FN(0), i);	/* written and rung, never fetched */
	}
	put_ctrl(IAU_TILE_K_FLUSH, 0, 0, 0, 0);	/* a control among them: no record */
	ring();
	rc = iau_eng6_member_detach(&R, &g_mm[0].m, true);
	CHECK(rc == (int)k_unfetched + 2);		/* the BUSY sweep's record, K orphans, R_DETACHED */
	CHECK(g_dhead == h_dwritten && R.n == 0);	/* every written slot consumed, the d_head stored */
	CHECK(take(w) && w[1] == 1000 && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL && RT(w) != IAU_TILE_TAG_NONE);
	for (i = 0; i < k_unfetched; i++) {
		CHECK(take(w) && w[0] == FN(0) && w[1] == i && RK(w) == IAU_TILE_R_ABORTED && RS(w) == S_SQDEL);
		CHECK(RT(w) == IAU_TILE_TAG_NONE && RRT(w) == 0 && RF(w) == 0);
	}
	/* the ring's last record carries rflags CLOSED (fix round 2): the host may end what is still in flight */
	CHECK(take(w) && RK(w) == IAU_TILE_R_DETACHED && RT(w) == IAU_TILE_TAG_NONE && RS(w) == IAU_TILE_MARK_STATUS);
	CHECK(RF(w) == IAU_TILE_RF_CLOSED && w[0] == 0 && w[1] == 0 && RRT(w) == 0);
	CHECK(none());
	CHECK(R.st.orphan_io == k_unfetched && R.st.bad_route == 1 && g_mm[0].m.st.sqes_written == 1);
	CHECK(g_mm[0].m.st.rec_detached == 1 && g_mm[0].m.st.dropped_busy == 1);
	CHECK(eng() == 0 && eng() == 0 && none());	/* nothing more */
}

static void
case_z4(void)
{
	struct iau_eng6_member_cfg c;
	uint64_t w[4];
	uint32_t i;

	z4_one(1);
	z4_one(64);
	z4_one(65);
	/* emit=false (the ring's memory is going away): no D fetch, no record, the d_head unchanged */
	reset(512, 512);
	c = mcfg(0, 0, 128, 100);
	CHECK(madd(0, &c) == 0);
	for (i = 0; i < 10; i++) {
		put_io(0, SPDK_NVME_OPC_READ, 0, i, 0x10000, FN(0), i);
	}
	ring();
	CHECK(iau_eng6_member_detach(&R, &g_mm[0].m, false) == 0 && g_dhead == 0 && none() && R.n == 0);
	/* a shared ring: the non-last member's R_DETACHED comes at once; its later descriptor is an orphan after it */
	reset(512, 512);
	c = mcfg(0, 0, 64, 63);
	CHECK(madd(0, &c) == 0);
	c = mcfg(1, 1, 64, 63);
	CHECK(madd(1, &c) == 0);
	put_io(0, SPDK_NVME_OPC_READ, 0, 7, 0x10000, FN(0), 7);	/* unfetched at the detach */
	ring();
	CHECK(iau_eng6_member_detach(&R, &g_mm[0].m, true) == 1 && R.n == 1);
	CHECK(take(w) && RK(w) == IAU_TILE_R_DETACHED && RF(w) == 0 && none());	/* early: never CLOSED */
	CHECK(eng() == 1 && take(w) && w[1] == 7 && RK(w) == IAU_TILE_R_ABORTED && RT(w) == IAU_TILE_TAG_NONE);
	CHECK(RF(w) == 0);
	/* the ring's last member then closes it: its R_DETACHED is CLOSED */
	CHECK(iau_eng6_member_detach(&R, &g_mm[1].m, true) == 1 && R.n == 0);
	CHECK(take(w) && RK(w) == IAU_TILE_R_DETACHED && RF(w) == IAU_TILE_RF_CLOSED && RRT(w) == 1 && none());
}

/* (z5) the R ring at the A1 bound (route_need_r = 3c + 1 + CTRL) with the private-ring final fetch, nothing
 * consumed: per credit a TIMEOUT notice, a PARKED record and a FLUSH disposal (3c), the CTRL acks, R_DETACHED:
 * exactly r_entries records, none overwritten (RCONS tripwire 0). Then the same ring with one credit's IO and both
 * controls unfetched at the detach: each adds only its one orphan record (3 (c - 1) + 1 + CTRL + 1 <= r_entries). */
static void
z5_ring(uint32_t c, uint32_t timed)
{
	struct iau_eng6_member_cfg mc;
	uint32_t rn = (uint32_t)iau_tile_route_need_r(c), dn = (uint32_t)iau_tile_route_need_d(c) + 1;

	g_use_rcons = 1;
	reset(dn, rn);
	g_use_rcons = 0;
	mc = mcfg(0, 0, 8, c);
	mc.timeout_us = 50;
	CHECK(madd(0, &mc) == 0);
	(void)timed;
}

static void
case_z5(void)
{
	const uint32_t c = 5;
	uint16_t cid[8];
	uint64_t w[4];
	uint32_t i, n, kinds[4] = { 0 }, acks = 0;

	/* exactly full */
	z5_ring(c, 1);
	for (i = 0; i < c; i++) {
		put_io_f(0, SPDK_NVME_OPC_READ, 0, 0, IAU_TILE_CF_TMO, i, 0x10000, FN(0), i);
	}
	ring();
	CHECK(eng() == c && ssd_fetch(0, cid, NULL) == c);
	put_ctrl(IAU_TILE_K_ABORT_COOKIE, 0, 0xDEADull, 0xAC00u, 0xA1);	/* matches nothing: ack 0 */
	put_ctrl(IAU_TILE_K_ABORT_COOKIE, 0, 0xDEADull, 0xAC00u, 0xA2);
	ring();
	eng();
	g_now += 1000;			/* every command times out: one notice each */
	eng();
	for (i = 0; i < c; i++) {
		ssd_post(0, cid[i], S_NNR, 0);	/* retryable errors: parked */
	}
	eng();
	put_ctrl(IAU_TILE_K_FLUSH, 0, 0, 0, 0);	/* disposes the parked slots */
	ring();
	eng();
	CHECK(R.r_seq == 3 * c + IAU_TILE_CTRL_CREDITS);
	CHECK(iau_eng6_member_detach(&R, &g_mm[0].m, true) == 1);
	CHECK(R.r_seq == R.r_entries && R.st.r_overflow == 0);	/* exactly the A1 bound, nothing overwritten */
	for (n = 0; take(w); n++) {
		if (RF(w) & IAU_TILE_RF_ACK) {
			acks++;
		} else if (RK(w) < 4) {
			kinds[RK(w)]++;
		}
		CHECK(n != R.r_entries - 1 || RK(w) == IAU_TILE_R_DETACHED);	/* the last one */
		CHECK((n == R.r_entries - 1) == ((RF(w) & IAU_TILE_RF_CLOSED) != 0));	/* and only it is CLOSED */
	}
	CHECK(n == R.r_entries && acks == IAU_TILE_CTRL_CREDITS && kinds[IAU_TILE_R_TIMEOUT] == c);
	CHECK(kinds[IAU_TILE_R_ABORTED] == c && kinds[IAU_TILE_R_DETACHED] == 1 && g_mm[0].m.st.rec_err_parked == c);

	/* one credit's IO and both controls unfetched at the detach: one orphan each */
	z5_ring(c, 1);
	for (i = 0; i < c - 1; i++) {
		put_io_f(0, SPDK_NVME_OPC_READ, 0, 0, IAU_TILE_CF_TMO, i, 0x10000, FN(0), i);
	}
	ring();
	CHECK(eng() == c - 1 && ssd_fetch(0, cid, NULL) == c - 1);
	g_now += 1000;
	eng();
	for (i = 0; i < c - 1; i++) {
		ssd_post(0, cid[i], S_NNR, 0);
	}
	eng();
	put_ctrl(IAU_TILE_K_FLUSH, 0, 0, 0, 0);
	ring();
	eng();
	put_io(0, SPDK_NVME_OPC_READ, 0, 99, 0x10000, FN(0), 99);			/* unfetched */
	put_ctrl(IAU_TILE_K_ABORT_COOKIE, 0, 0xDEADull, 0xAC00u, 0xB1);		/* unfetched */
	put_ctrl(IAU_TILE_K_ABORT_COOKIE, 0, 0xDEADull, 0xAC00u, 0xB2);
	ring();
	CHECK(iau_eng6_member_detach(&R, &g_mm[0].m, true) == 1 + 1 + IAU_TILE_CTRL_CREDITS);
	CHECK(R.r_seq == 3 * (c - 1) + 1 + IAU_TILE_CTRL_CREDITS + 1 && R.r_seq <= R.r_entries && R.st.r_overflow == 0);
	for (n = 0; take(w); n++) {
		CHECK(n != R.r_seq - 1 || RK(w) == IAU_TILE_R_DETACHED);
	}
	CHECK(n == R.r_seq && R.st.orphan_io == 1 && R.st.orphan_ack == IAU_TILE_CTRL_CREDITS && g_dhead == h_dwritten);
}

/* ---- P4.10b: IAU_TILE_CTX_SPILL (A19), the _spill poll: one 64 B store of the slot line at fetch, one 64 B load at
 * completion, at the member's own per-slot address; nothing for a member without a ctx block, nothing from the
 * knob-off poll ---- */
static uint8_t g_ctx[4096] __attribute__((aligned(64)));
static uint32_t eng_s(void) { return iau_eng6_ring_poll_spill(&R, g_now); }

static void
spill_expect_lines(uint8_t *exp, const struct iau_eng6_member *m, const uint8_t *base, uint32_t n, const uint16_t *cid)
{
	uint32_t i;

	for (i = 0; i < n; i++) {
		uint32_t idx = iau_tile_tag_slot(cid[i]);

		memset(exp + (base - g_ctx) + (size_t)idx * 64, 0, 64);
		memcpy(exp + (base - g_ctx) + (size_t)idx * 64, &m->slots[idx], sizeof(m->slots[idx]));
	}
}

/* (6) P4.10e, the credits policy: route 0 armed with s = credits 6 < entries 8 (the target's set_ctx call order:
 * member_init, set_ctx, member_add) hands out slots 0..5 only, in FIFO order from 0, so its spill lines stay in a
 * 6-slot block (6 x 64 B); route 1, not armed, keeps all 8 slots. Completions out of order, many rounds. */
static void
case_spill_credits(void)
{
	struct iau_eng6_member_cfg c0, c1;
	uint8_t canary[sizeof(g_ctx)];
	uint8_t *const b0 = g_ctx + 1024;
	uint16_t cid0[8], cid1[8];
	uint32_t seen0 = 0, seen1 = 0, n0 = 0, n1 = 0, done0 = 0, round, i, k;
	uint64_t w[4];
	int rc;

	reset(256, 256);
	memset(g_ctx, 0xA5, sizeof(g_ctx));
	memcpy(canary, g_ctx, sizeof(canary));
	c0 = mcfg(0, 0, 8, 6);
	c1 = mcfg(1, 1, 8, 6);
	rc = iau_eng6_member_init(&g_mm[0].m, &c0);
	CHECK(rc == 0);
	g_mm[0].live = 1;
	g_mm[0].ne = c0.entries;
	g_mm[0].nce = c0.cq_entries;
	CHECK(iau_eng6_member_set_ctx(&g_mm[0].m, b0, 6 * 64, 6) == 0 && g_mm[0].m.free_tail == 6 &&
	      g_mm[0].m.n_free == 8);
	CHECK(iau_eng6_member_add(&R, &g_mm[0].m) == 0);
	CHECK(madd(1, &c1) == 0);
	for (round = 0; round < 40; round++) {
		uint32_t q0 = 1 + round % 6, q1 = 1 + (round * 5) % 6;	/* <= credits in flight per route */

		for (i = 0; i < q0; i++) {
			put_io(0, SPDK_NVME_OPC_READ, 0, round * 8 + i, 0x10000, FN(0), round * 8 + i);
		}
		for (i = 0; i < q1; i++) {
			put_io(1, SPDK_NVME_OPC_READ, 0, round * 8 + i, 0x20000, FN(1), round * 8 + i);
		}
		ring();
		CHECK(eng_s() == q0 + q1);
		CHECK(ssd_fetch(0, cid0, NULL) == q0 && ssd_fetch(1, cid1, NULL) == q1);
		for (i = 0; i < q0; i++) {
			uint32_t sl = iau_tile_tag_slot(cid0[i]);

			CHECK(sl < 6);
			if (round == 0) {
				CHECK(sl == i);		/* FIFO order from 0, as the tile's pool_init */
			}
			seen0 |= 1u << (sl & 31u);
		}
		for (i = 0; i < q1; i++) {
			uint32_t sl = iau_tile_tag_slot(cid1[i]);

			CHECK(sl < 8);
			seen1 |= 1u << (sl & 31u);
		}
		n0 += q0;
		n1 += q1;
		/* complete in reverse order, so the FIFOs mix */
		for (k = q0; k-- > 0;) {
			ssd_post(0, cid0[k], 0, 0);
		}
		for (k = q1; k-- > 0;) {
			ssd_post(1, cid1[k], 0, 0);
		}
		CHECK(eng_s() == q0 + q1);
		for (i = 0; i < q0 + q1; i++) {
			CHECK(take(w));
		}
		CHECK(none());
		done0 += q0;
	}
	CHECK(seen0 == 0x3Fu);			/* all six slots used, never 6 or 7 */
	CHECK((seen1 & 0xC0u) != 0);		/* the unarmed member reaches slots 6 / 7 */
	CHECK(g_mm[0].m.spill_stores == n0 && g_mm[0].m.spill_loads == done0);
	CHECK(g_mm[1].m.spill_stores == 0 && g_mm[1].m.spill_loads == 0);
	CHECK(g_mm[0].m.st.credit_stalls == 0 && g_mm[1].m.st.credit_stalls == 0 && n1 > 0);
	/* nothing outside route 0's 6-slot block changed */
	CHECK(memcmp(g_ctx, canary, (size_t)(b0 - g_ctx)) == 0);
	CHECK(memcmp(b0 + 6 * 64, canary + (b0 - g_ctx) + 6 * 64, sizeof(g_ctx) - (size_t)(b0 - g_ctx) - 6 * 64) == 0);
	/* the credit check still stalls at credits (6 in flight), with slots 0..5 all taken: no FIFO underflow */
	for (i = 0; i < 7; i++) {
		put_io(0, SPDK_NVME_OPC_READ, 0, 900 + i, 0x10000, FN(0), 900 + i);
	}
	ring();
	CHECK(eng_s() == 6 && ssd_fetch(0, cid0, NULL) == 6 && g_mm[0].m.st.credit_stalls >= 1);
	for (i = 0; i < 6; i++) {
		CHECK(iau_tile_tag_slot(cid0[i]) < 6);
	}
	fini_members();
}

static void
case_spill(void)
{
	struct iau_eng6_member_cfg c0, c1, c2;
	uint8_t exp[sizeof(g_ctx)];
	uint8_t *const b0 = g_ctx + 512, *const b1 = g_ctx + 2048;
	uint16_t cid0[8], cid1[8], cidn[8];
	uint64_t w[4], x0 = 0, x1 = 0, *p;
	char line[256];
	uint32_t i;

	reset(64, 64);
	memset(g_ctx, 0xC3, sizeof(g_ctx));
	memcpy(exp, g_ctx, sizeof(exp));
	c0 = mcfg(0, 0, 8, 6);
	c1 = mcfg(1, 1, 8, 6);
	c2 = mcfg(2, 2, 8, 6);
	CHECK(madd(0, &c0) == 0 && madd(1, &c1) == 0 && madd(2, &c2) == 0);
	/* set_ctx refuses what it must and leaves the member alone (slots = entries 8 here: the entries policy) */
	CHECK(iau_eng6_member_set_ctx(&g_mm[0].m, NULL, 8 * 64, 8) == -EINVAL);
	CHECK(iau_eng6_member_set_ctx(&g_mm[0].m, b0 + 8, 8 * 64, 8) == -EINVAL);	/* not 64 B aligned */
	CHECK(iau_eng6_member_set_ctx(&g_mm[0].m, b0, 8 * 64 - 1, 8) == -EINVAL);	/* fewer than slots x 64 B */
	CHECK(iau_eng6_member_set_ctx(&g_mm[0].m, b0, 8 * 64, 5) == -EINVAL);		/* slots < credits 6 */
	CHECK(iau_eng6_member_set_ctx(&g_mm[0].m, b0, 9 * 64, 9) == -EINVAL);		/* slots > entries 8 */
	CHECK(iau_eng6_member_set_ctx(NULL, b0, 8 * 64, 8) == -EINVAL);
	CHECK(g_mm[0].m.ctx == NULL && g_mm[0].m.free_head == 0 && g_mm[0].m.free_tail == 0 && g_mm[0].m.n_free == 8);
	CHECK(iau_eng6_member_set_ctx(&g_mm[0].m, b0, 8 * 64, 8) == 0 && g_mm[0].m.ctx == b0 && g_mm[0].m.free_tail == 0);
	CHECK(iau_eng6_member_set_ctx(&g_mm[1].m, b1, 8 * 64 + 64, 8) == 0 && g_mm[1].m.ctx == b1);

	/* (1) knob-off poll with the block armed: no access at all */
	put_io(0, SPDK_NVME_OPC_READ, 0, 1, 0x10000, FN(0), 1);
	put_io(1, SPDK_NVME_OPC_READ, 0, 2, 0x10000, FN(1), 2);
	ring();
	CHECK(eng() == 2 && ssd_fetch(0, cid0, NULL) == 1 && ssd_fetch(1, cid1, NULL) == 1);
	ssd_post(0, cid0[0], 0, 0);
	ssd_post(1, cid1[0], 0, 0);
	CHECK(eng() == 2 && take(w) && take(w) && none());
	CHECK(memcmp(g_ctx, exp, sizeof(g_ctx)) == 0);
	CHECK(g_mm[0].m.spill_stores == 0 && g_mm[0].m.spill_loads == 0 && g_mm[0].m.spill_sink == 0);
	CHECK(g_mm[1].m.spill_stores == 0 && g_mm[1].m.spill_loads == 0);

	/* (2) spill poll: 5 fetches on route 0, 3 on route 1, one 64 B line each */
	for (i = 0; i < 5; i++) {
		put_io(0, SPDK_NVME_OPC_WRITE, 0, 100 + i, 0x20000, FN(0), 100 + i);
	}
	for (i = 0; i < 3; i++) {
		put_io(1, SPDK_NVME_OPC_READ, 7, 200 + i, 0x30000, FN(1), 200 + i);
	}
	ring();
	CHECK(eng_s() == 8 && ssd_fetch(0, cid0, NULL) == 5 && ssd_fetch(1, cid1, NULL) == 3);
	CHECK(g_mm[0].m.spill_stores == 5 && g_mm[1].m.spill_stores == 3 && g_mm[2].m.spill_stores == 0);
	CHECK(g_mm[0].m.spill_loads == 0 && g_mm[1].m.spill_loads == 0);
	spill_expect_lines(exp, &g_mm[0].m, b0, 5, cid0);
	spill_expect_lines(exp, &g_mm[1].m, b1, 3, cid1);
	CHECK(memcmp(g_ctx, exp, sizeof(g_ctx)) == 0);	/* exactly those lines changed, bytes 48-63 of each zero */

	/* (3) the completions load the same lines: poison them first, the sink must see exactly the poison */
	for (i = 0; i < 5; i++) {
		p = (uint64_t *)(b0 + (size_t)iau_tile_tag_slot(cid0[i]) * 64);
		for (unsigned k = 0; k < 8; k++) {
			p[k] = rnd();
			x0 ^= p[k];
		}
		memcpy(exp + (b0 - g_ctx) + (size_t)iau_tile_tag_slot(cid0[i]) * 64, p, 64);
	}
	for (i = 0; i < 3; i++) {
		p = (uint64_t *)(b1 + (size_t)iau_tile_tag_slot(cid1[i]) * 64);
		for (unsigned k = 0; k < 8; k++) {
			p[k] = rnd();
			x1 ^= p[k];
		}
		memcpy(exp + (b1 - g_ctx) + (size_t)iau_tile_tag_slot(cid1[i]) * 64, p, 64);
	}
	for (i = 0; i < 5; i++) {
		ssd_post(0, cid0[i], 0, 0);
	}
	for (i = 0; i < 3; i++) {
		ssd_post(1, cid1[i], 0, 0);
	}
	CHECK(eng_s() == 8);
	CHECK(g_mm[0].m.spill_loads == 5 && g_mm[1].m.spill_loads == 3 && g_mm[2].m.spill_loads == 0);
	CHECK(g_mm[0].m.spill_stores == 5 && g_mm[1].m.spill_stores == 3);
	CHECK(g_mm[0].m.spill_sink == x0 && g_mm[1].m.spill_sink == x1);
	CHECK(memcmp(g_ctx, exp, sizeof(g_ctx)) == 0);	/* a load writes nothing */
	for (i = 0; i < 8; i++) {
		CHECK(take(w));
	}
	CHECK(none());

	/* (4) a member without a block under the spill poll: no access, no count */
	put_io(2, SPDK_NVME_OPC_READ, 0, 5, 0x10000, FN(2), 5);
	ring();
	CHECK(eng_s() == 1 && ssd_fetch(2, cidn, NULL) == 1);
	ssd_post(2, cidn[0], 0, 0);
	CHECK(eng_s() == 1 && take(w) && none());
	CHECK(memcmp(g_ctx, exp, sizeof(g_ctx)) == 0);
	CHECK(g_mm[2].m.spill_stores == 0 && g_mm[2].m.spill_loads == 0 && g_mm[2].m.spill_sink == 0);

	/* (5) the evidence line: member 0's counters; none for the member without a block */
	CHECK(iau_eng6_fmt_spill(line, sizeof(line), &R, &g_mm[0].m) > 0);
	CHECK(strstr(line, "IAU_ENGINE6_CTX_SPILL_STATS ctrlr=2 qid=1 gid=3 route=0 ring=0 stores=5 loads=5") != NULL);
	CHECK(iau_eng6_fmt_spill(line, sizeof(line), &R, &g_mm[2].m) == 0 && line[0] == '\0');
	/* a member that has taken a slot cannot be re-armed (its FIFO is no longer member_init's) */
	CHECK(iau_eng6_member_set_ctx(&g_mm[0].m, b0, 8 * 64, 8) == -EINVAL && g_mm[0].m.ctx == b0);

	case_spill_credits();
}

/* P16: IAU_TILE_TEST_FLUSH_LOG (run_c_tests.sh) makes iau_clflushopt() this function, so the checks see addresses. A record
 * flush is checked as it happens: the slot just published, with its lap's phase, a line's last slot. The rest is logged. */
#define FLOG_MAX 64
static uintptr_t g_flog[FLOG_MAX];
static uint32_t g_nflog, g_nrecf;

void
iau_clflushopt(const volatile void *p)
{
	uintptr_t a = (uintptr_t)p;

	if (a >= (uintptr_t)g_r && a < (uintptr_t)(g_r + DMAX)) {
		uint32_t s = (uint32_t)((a - (uintptr_t)g_r) / sizeof(g_r[0]));
		uint64_t w2, w3 = iau_tile_rec_peek(&g_r[s], &w2);

		CHECK(s == (R.r_seq - 1) % g_rn && ((s & 1u) != 0 || s + 1 == g_rn));
		CHECK(iau_tile_rec_ready(w3, (uint8_t)(1u ^ (((R.r_seq - 1) / g_rn) & 1u))));
		g_nrecf++;
		return;
	}
	if (g_nflog == FLOG_MAX) {	/* a walk that misses d_idx would run on: fail now */
		printf("FAIL flush log full: a runaway walk\n");
		exit(1);
	}
	g_flog[g_nflog++] = a;
}

/* the flushes logged since the last call: the D slots from *fs, in order, up to all consumed; one count per descriptor */
static void
flog_check_d(uint64_t *fs)
{
	uint32_t i;

	for (i = 0; i < g_nflog; i++, (*fs)++) {
		CHECK(g_flog[i] == (uintptr_t)&g_dmem[(*fs % g_dn) * 8]);
	}
	g_nflog = 0;
	CHECK(*fs == R.d_seq && R.d_flush_idx == R.d_idx && R.desc_flushes == R.st.desc_fetched);
}

static void
drain_all(int q)
{
	uint16_t cids[SMAX];
	uint32_t n = ssd_fetch(q, cids, NULL), i;
	uint64_t w[4];

	for (i = 0; i < n; i++) {
		ssd_post(q, cids[i], 0, 0);
	}
	eng();
	while (take(w)) {
	}
}

/* P16: one flush per fetched descriptor; a record line flushed at its second record, across wraps; off by default */
static void
case_p16_flush(void)
{
	struct iau_eng6_ring_cfg rc;
	struct iau_eng6_member_cfg c;
	struct iau_eng6_ring r2;
	struct spdk_nvme_cmd raw;
	char line[IAU_ENG6_LINE_MAX];
	uint64_t w[4], fs;
	int i, lap;

	reset(8, 8);
	c = mcfg(0, 0, 64, 1);
	CHECK(madd(0, &c) == 0);
	(void)io_round(0, 1, w);
	CHECK(R.desc_flushes == 0 && R.rec_flushes == 0 && iau_eng6_fmt_flush(line, sizeof(line), &R) == 0);
	CHECK(g_nflog == 0 && g_nrecf == 0);

	reset(8, 8);
	R.desc_flush = R.rec_flush = true;
	c = mcfg(0, 0, 64, 1);
	CHECK(madd(0, &c) == 0);
	for (i = 0; i < 19; i++) {
		(void)io_round(0, (uint64_t)i + 1, w);
	}
	CHECK(R.st.desc_fetched == 19 && R.desc_flushes == 19);
	CHECK(R.st.records_emitted == 19 && R.rec_flushes == 9);	/* slots 1, 3, 5, 7 of each lap */
	CHECK(g_nrecf == 9);
	fs = 0;
	flog_check_d(&fs);
	CHECK(iau_eng6_fmt_flush(line, sizeof(line), &R) > 0 && strcmp(line, "IAU_ENGINE6_FLUSH_END gid=3 ring=0 desc_fetched=19 "
			"desc_flushes=19 records_emitted=19 rec_flushes=9") == 0);	/* check_l.py FLUSH_END */

	/* resumed at d_seq0 = 61: 5-descriptor batches, the first across the wrap */
	reset_full(64, 64, 64, 1, 0, 61, 0);
	R.desc_flush = true;
	c = mcfg(0, 0, 64, 8);
	CHECK(madd(0, &c) == 0);
	CHECK(R.d_flush_idx == 61);
	fs = 61;
	for (lap = 0; lap < 3; lap++) {
		for (i = 0; i < 5; i++) {
			put_io(0, SPDK_NVME_OPC_READ, 0, (uint64_t)i, 0x10000, FN(0), (uint64_t)i + 1);
		}
		ring();
		eng();
		CHECK(g_nflog == 5);
		flog_check_d(&fs);
		drain_all(0);
		flog_check_d(&fs);
	}
	CHECK(R.desc_flushes == 15 && fs == 76);

	/* a refused slot stays unflushed until it is consumed: 8 credits, 12 descriptors */
	reset_full(64, 64, 64, 1, 0, 60, 0);
	R.desc_flush = true;
	c = mcfg(0, 0, 64, 8);
	CHECK(madd(0, &c) == 0);
	fs = 60;
	for (i = 0; i < 12; i++) {
		put_io(0, SPDK_NVME_OPC_READ, 0, (uint64_t)i, 0x10000, FN(0), (uint64_t)i + 1);
	}
	ring();
	eng();
	CHECK(R.d_seq == 68 && g_mm[0].m.st.credit_stalls >= 1 && g_nflog == 8);
	flog_check_d(&fs);
	eng();	/* retried and refused again: no flush, no count */
	CHECK(g_nflog == 0);
	flog_check_d(&fs);
	drain_all(0);
	CHECK(R.d_seq == 72 && g_nflog == 4);
	flog_check_d(&fs);
	drain_all(0);

	/* RAW: nothing until its SQE slot is published, then both slots, across the wrap, as one count */
	reset_full(64, 64, 64, 1, 0, 63, 0);
	R.desc_flush = true;
	c = mcfg(0, 0, 64, 8);
	CHECK(madd(0, &c) == 0);
	fs = 63;
	memset(&raw, 0, sizeof(raw));
	raw.opc = SPDK_NVME_OPC_READ;
	raw.nsid = NSID;
	put_raw_hdr(0, 0, FN(0), 1);
	ring();
	eng();
	CHECK(R.st.raw_waits == 1 && g_nflog == 0 && R.d_seq == 63);
	put_raw_sqe(&raw);
	ring();
	eng();
	CHECK(R.desc_flushes == 1 && R.d_seq == 65 && g_nflog == 2);
	CHECK(g_flog[0] == (uintptr_t)&g_dmem[63 * 8] && g_flog[1] == (uintptr_t)&g_dmem[0]);
	flog_check_d(&fs);
	drain_all(0);

	/* records resumed at r_seq0, even and odd rings: iau_clflushopt() checks each flush, this their number */
	for (i = 0; i < 3; i++) {
		static const struct { uint32_t rn; uint64_t r0; } gc[] = { { 64, 1 }, { 65, 3 }, { 67, 66 } };
		uint64_t want = 0, seq;

		reset_full(64, gc[i].rn, 64, 1, 0, 0, gc[i].r0);
		R.rec_flush = true;
		c = mcfg(0, 0, 64, 8);
		CHECK(madd(0, &c) == 0);
		g_nrecf = 0;
		for (seq = gc[i].r0; seq < gc[i].r0 + 200; seq++) {
			uint32_t s = (uint32_t)(seq % gc[i].rn);

			(void)io_round(0, seq, w);
			want += (s & 1u) != 0 || s + 1 == gc[i].rn;
		}
		CHECK(R.rec_flushes == want && g_nrecf == want);
	}

	reset(8, 7);
	R.rec_flush = true;
	g_nrecf = 0;
	c = mcfg(0, 0, 64, 1);
	CHECK(madd(0, &c) == 0);
	for (i = 0; i < 16; i++) {
		(void)io_round(0, (uint64_t)i + 1, w);
	}
	CHECK(g_nrecf == 9 && g_nflog == 0);
	CHECK(R.desc_flushes == 0 && R.rec_flushes == 9);	/* an odd ring's last slot closes its line: 1, 3, 5, 6 per lap */

	rc = rcfg();
	rc.d_stride = 48;
	CHECK(iau_eng6_ring_init(&r2, &rc) == 0);
	rc.desc_flush = true;
	CHECK(iau_eng6_ring_init(&r2, &rc) == -EINVAL);	/* a 48 B stride has no one-line-per-slot rule */
	fini_members();
}

int
main(void)
{
	case_a();
	case_b();
	case_c();
	case_d();
	case_e();
	case_e2();
	case_f();
	case_f2();
	case_g();
	case_h();
	case_i();
	case_i2();
	case_j();
	case_j2();
	case_k();
	case_l();
	case_m();
	case_m2();
	case_n();
	case_o();
	case_p();
	case_q();
	case_r();
	case_s();
	case_t();
	case_u();
	case_v();
	case_w();
	case_w2();
	case_h1();
	case_h3();
	case_x();
	case_y();
	case_z();
	case_z2();
	case_z3();
	case_z4();
	case_z5();
	case_spill();
	case_p16_flush();
	if (fails) {
		printf("test_vfio_user_iau_tile: %d FAILURES\n", fails);
		return 1;
	}
	printf("test_vfio_user_iau_tile: ALL PASS\n");
	return 0;
}
