/* Unit test for spdk/lib/nvmf/vfio_user_iau_tile_bind.c (IAU-next P4.4 glue between vfio_user.c and the tile engine
 * core), with real engine rings (vfio_user_iau_tile.c). No SPDK runtime. Run: bash tests/realcore/run_c_tests.sh bind6
 * Cases:
 *   a  queue decision (mode, QCFG, QCFG2) -> NONE / ENG40 / TILE / refusals
 *   b  GCB check: a good GCB, then every field it checks, one at a time
 *   c  fresh-ring positions, same-ring comparison
 *   d  ring / member configurations drive a real ring: RCONS pointer, member add, stale member gen on rejoin
 *   e  reservation release trigger: only the host's Delete I/O CQ of the route's CQ in the CURRENT controller
 *      incarnation (controller keys: a reset or a new controller at the same address gets a new key), with the
 *      bind's gen; target-internal deletion and a departed controller release nothing; a rejoin replaces
 *   j  source plan (I3): a region removal hands the ring's source over before members detach, so every member's
 *      emit is the same whatever order the members detach in; a full drop only when no mapping survives
 *   f  ticks -> us clock (exact at whole seconds, no overflow over the 64-bit range)
 *   g  per-engine ring set: add / del rules, peak = max over passes of the summed slots in use
 *   h  fault knobs: engine (decimal / hex SC) and device (devcfg rules, _C<k>), scan at transport create
 *   i  V9 two-phase detach over the P3 handshake on three threads (requester, engine, SSD): stop, then the SSD
 *      stops serving, then detach(emit): every IO gets exactly one final record, no SQE after the stop, R_DETACHED
 *      last, the member is finished only after DONE (the TSan pass checks the hand-offs)
 *   k  the private-ring rule (P4.5 fix A) at the glue: iau_tile_eng_member_last_out() detaches the ring's last
 *      member (the engine's final D fetch: one record for every descriptor up to the detach-time d_tail, more
 *      than one poll budget) and takes the ring off its engine in the same step; -EBUSY for a non-last member;
 *      two threads (the host writing on during the detach): R_DETACHED is the ring's last record every round
 *   l  IAU_TILE_CTX_SPILL glue (P4.10b): the knob, the GCB region check, the A19 route block and its first-fit map,
 *      the bounds check, iau_tile_eng_poll_fn()
 *   m  P4.10e: the ctx map against iau_mmio's BIND step 7 (RTL_design/src/iau_mmio.v:742-774 and its tb_iau_mmio ctx
 *      scenarios C2, C3, C4, FF ported with the same offsets and reasons): the sum check before reuse and first fit,
 *      reuse of a held block of >= s slots (shrinks in place), a larger rejoin's own old block free for it, the
 *      re-scan after a move, every refusal changing nothing, undo, the ring unbind freeing its routes' blocks
 *   n  P4.10e, plan A21: the host's ctx_bytes. M(U) equals the exhaustive maximum over credit sets the invariant
 *      admits; regions sized by A21 admit the maximum route set of real engine rings (member_add is the
 *      invariant) in the target's order (alloc, set_ctx, member_add, undo on a refusal): the review's K = 1 ring
 *      of 16384 entries with 256-entry / 192-credit routes (28), a K = 2 group (56), the sets that attain M (K = 1
 *      and 2, credits 4093 + 1366), the private group; one byte less refuses the last route cleanly (map unchanged)
 *   o  P4.10e, review I4: two binds of one GCB on two threads, the first failing after the second took its
 *      reference; the map survives for the second (ASan / TSan passes); a free-running stress of binds that fail or
 *      stay bound, with unbinds
 */
#include "spdk/stdinc.h"
#include "vfio_user_iau_tile_bind.h"
#include "vfio_user_iau_engine.h"
#include <pthread.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

#define NSID 7
#define QENT 64		/* SSD SQ entries == route slots */
#define CQENT 64
#define RENT 512	/* D / R ring entries in the fixtures */
#define GCB_IOVA 0x40000ull

/* ---------- fixtures: one GCB with up to 4 routes on ring 0 or 1, real D / R / SSD memory ---------- */
struct ssdq {
	struct spdk_nvme_cmd sq[QENT] __attribute__((aligned(64)));
	struct spdk_nvme_cpl cq[CQENT] __attribute__((aligned(64)));
	struct spdk_nvme_cmd echo[QENT] __attribute__((aligned(64)));
	uint32_t sq_db, cq_db, sink;
};
static struct iau_tile_gcb *g_gcb;
static uint64_t g_d[2][RENT * 8] __attribute__((aligned(64)));
static struct iau_tile_rec g_r[2][RENT] __attribute__((aligned(64)));
static struct ssdq g_q[4];

static void
gcb_init(uint16_t nk, uint32_t flags)
{
	uint16_t k;

	if (g_gcb == NULL) {
		g_gcb = aligned_alloc(IAU_TILE_GCB_ALIGN, IAU_TILE_GCB_BYTES);
	}
	memset(g_gcb, 0, IAU_TILE_GCB_BYTES);
	memset(g_d, 0, sizeof(g_d));
	memset(g_r, 0, sizeof(g_r));
	memset(g_q, 0, sizeof(g_q));
	g_gcb->magic = IAU_TILE_GCB_MAGIC;
	g_gcb->version = IAU_TILE_GCB_VERSION;
	g_gcb->k = nk;
	g_gcb->n_routes = 8;
	g_gcb->gid = 3;
	g_gcb->flags = flags;
	for (k = 0; k < nk && k < 2; k++) {
		g_gcb->ring[k].d_iova = 0x100000ull + 0x10000ull * k;
		g_gcb->ring[k].r_iova = 0x200000ull + 0x10000ull * k;
		g_gcb->ring[k].d_entries = RENT;
		g_gcb->ring[k].r_entries = RENT;
		g_gcb->ring[k].d_stride = 64;
	}
}

static void
member_line(uint16_t route, uint16_t qid, uint32_t credits, uint8_t gen)
{
	struct iau_tile_gcb_member *m = &g_gcb->member[route];

	memset(m, 0, sizeof(*m));
	m->valid = IAU_TILE_MEMBER_VALID;
	m->ring = (uint16_t)(route % g_gcb->k);
	m->qid = qid;
	m->credits = credits;
	m->nsid = NSID;
	m->timeout_us = 0;
	m->entries = QENT;
	m->echo_iova = 0x300000ull + 0x1000ull * route;
	m->lba_shift = 9;
	m->gen = gen;
}

static struct iau_tile_qreg
qreg(uint16_t route, uint32_t credits, uint8_t gen)
{
	struct iau_tile_qreg q;

	memset(&q, 0, sizeof(q));
	CHECK(iau_tile_queue_decide(IAU_MODE_ENGINE, iau_qcfg_pack((uint16_t)credits, NSID),
				iau_tile_qcfg2_pack(GCB_IOVA, route, gen), &q) == IAU_TILE_Q_TILE);
	return q;
}

static int
ring_up(struct iau_eng6_ring *R, uint16_t route, uint16_t qid, uint32_t credits, uint8_t gen, struct iau_tile_gcb_view *v)
{
	struct iau_tile_qreg q = qreg(route, credits, gen);
	struct iau_eng6_ring_cfg rc;
	char err[160];
	uint16_t k;

	if (iau_tile_gcb_check(g_gcb, &q, qid, QENT, v, err, sizeof(err)) != 0) {
		printf("gcb_check: %s\n", err);
		return -1;
	}
	k = v->k;
	iau_tile_ring_cfg(v, g_gcb, g_d[k], g_r[k], &rc);
	return iau_eng6_ring_init(R, &rc);
}

static int
member_up(struct iau_eng6_ring *R, struct iau_eng6_member *m, int qi, uint16_t route, uint16_t qid, uint32_t credits,
	  uint8_t gen)
{
	struct iau_tile_qreg q = qreg(route, credits, gen);
	struct iau_eng6_member_cfg mc;
	struct iau_tile_gcb_view v;
	char err[160];
	int rc;

	if (iau_tile_gcb_check(g_gcb, &q, qid, QENT, &v, err, sizeof(err)) != 0) {
		printf("gcb_check: %s\n", err);
		return -1;
	}
	iau_tile_member_cfg(&v, &q, qid, 0, &mc);
	mc.ssd_sq = g_q[qi].sq;
	mc.ssd_cq = g_q[qi].cq;
	mc.sq_entries = QENT;
	mc.cq_entries = CQENT;
	mc.ssd_sq_db = &g_q[qi].sq_db;
	mc.ssd_cq_db = &g_q[qi].cq_db;
	mc.host_sink = &g_q[qi].sink;
	mc.echo = g_q[qi].echo;
	rc = iau_eng6_member_init(m, &mc);
	if (rc != 0) {
		return rc;
	}
	rc = iau_eng6_member_add(R, m);
	if (rc != 0) {
		iau_eng6_member_fini(m);
	}
	return rc;
}

/* host side of ring k: push descriptors, ring the GCB doorbell, take records */
static uint32_t h_tail[2], h_rhead[2];
static uint8_t h_rphase[2];
static void
host_reset(void)
{
	memset(h_tail, 0, sizeof(h_tail));
	memset(h_rhead, 0, sizeof(h_rhead));
	h_rphase[0] = h_rphase[1] = 1;
}
static void
host_io(uint16_t k, uint16_t route, uint8_t gen, uint64_t cookie)
{
	uint64_t *s = &g_d[k][(size_t)h_tail[k] * 8];

	memset(s, 0, 64);
	s[0] = iau_tile_d0(SPDK_NVME_OPC_READ, 0, route, 0, iau_tile_cflags(0, gen));
	s[1] = cookie;
	s[2] = 0x80000ull + cookie * 512;
	s[5] = 0xF00Dull;
	s[6] = cookie;
	h_tail[k] = (h_tail[k] + 1) % RENT;
	__atomic_store_n(&g_gcb->db[k].d_tail, h_tail[k], __ATOMIC_RELEASE);
}
/* 1 and the record if one is ready */
static int
host_rec(uint16_t k, struct iau_tile_rec *out)
{
	uint64_t w2, w3 = iau_tile_rec_peek(&g_r[k][h_rhead[k]], &w2);

	if (!iau_tile_rec_ready(w3, h_rphase[k])) {
		return 0;
	}
	out->w0 = g_r[k][h_rhead[k]].w0;
	out->w1 = g_r[k][h_rhead[k]].w1;
	out->w2 = w2;
	out->w3 = w3;
	if (++h_rhead[k] == RENT) {
		h_rhead[k] = 0;
		h_rphase[k] ^= 1;
	}
	return 1;
}

/* SSD side of queue qi: complete every SQE up to the doorbell */
static uint32_t s_head[4], s_ctail[4];
static uint8_t s_cphase[4];
static void
ssd_reset(void)
{
	memset(s_head, 0, sizeof(s_head));
	memset(s_ctail, 0, sizeof(s_ctail));
	memset(s_cphase, 1, sizeof(s_cphase));
}
static uint32_t
ssd_serve(int qi, uint32_t max)
{
	uint32_t db = __atomic_load_n(&g_q[qi].sq_db, __ATOMIC_ACQUIRE), n = 0;

	while (s_head[qi] != db && n < max) {
		uint16_t cid = g_q[qi].sq[s_head[qi]].cid;
		volatile uint64_t *c = (volatile uint64_t *)&g_q[qi].cq[s_ctail[qi]];

		__atomic_store_n(&s_head[qi], (s_head[qi] + 1) % QENT, __ATOMIC_RELAXED);	/* case i reads it */
		c[0] = 0;
		__atomic_store_n(&c[1], (uint64_t)s_head[qi] | ((uint64_t)cid << 32) | ((uint64_t)s_cphase[qi] << 48),
				 __ATOMIC_RELEASE);
		if (++s_ctail[qi] == CQENT) {
			s_ctail[qi] = 0;
			s_cphase[qi] ^= 1;
		}
		n++;
	}
	return n;
}

/* ---------- a: queue decision ---------- */
static void
case_a(void)
{
	const uint64_t qc = iau_qcfg_pack(31, NSID), q2 = iau_tile_qcfg2_pack(GCB_IOVA, 9, 5);
	struct iau_tile_qreg q;

	CHECK(iau_tile_queue_decide(IAU_MODE_ENGINE, qc, 0, &q) == IAU_TILE_Q_ENG40 && q.credits == 31 && q.nsid == NSID);
	CHECK(iau_tile_queue_decide(IAU_MODE_ENGINE, qc, q2, &q) == IAU_TILE_Q_TILE && q.credits == 31 && q.nsid == NSID &&
	      q.gcb_iova == GCB_IOVA && q.route == 9 && q.gen == 5);
	CHECK(iau_tile_queue_decide(IAU_MODE_ENGINE, qc, IAU_QCFG2_INVALID, &q) == -EPROTO);
	CHECK(iau_tile_queue_decide(IAU_MODE_ENGINE, qc, GCB_IOVA | 9, &q) == -EPROTO);	/* TILE bit clear */
	CHECK(iau_tile_queue_decide(IAU_MODE_ENGINE, 0, q2, &q) == -ENOENT);
	CHECK(iau_tile_queue_decide(IAU_MODE_ENGINE, 0, 0, &q) == -ENOENT);
	CHECK(iau_tile_queue_decide(IAU_MODE_ENGINE, qc | 0x2, q2, &q) == -EINVAL);
	CHECK(iau_tile_queue_decide(IAU_MODE_BASELINE, 0, 0, &q) == IAU_TILE_Q_NONE);
	CHECK(iau_tile_queue_decide(IAU_MODE_D, 0, 0, &q) == IAU_TILE_Q_NONE);
	CHECK(iau_tile_queue_decide(IAU_MODE_BASELINE, 0, q2, &q) == -EEXIST);
	CHECK(iau_tile_queue_decide(IAU_MODE_D, 0, q2, &q) == -EEXIST);
	CHECK(iau_tile_queue_decide(IAU_MODE_BASELINE, qc, 0, &q) == -EEXIST);
	CHECK(iau_tile_queue_decide(IAU_MODE_BASELINE, 0x2, 0, &q) == -EINVAL);
}

/* ---------- b: GCB check ---------- */
static int
gcheck(uint16_t route, uint16_t qid, uint32_t credits, uint8_t gen, uint32_t sqe, struct iau_tile_gcb_view *v)
{
	struct iau_tile_qreg q = qreg(route, credits, gen);
	char err[160];

	err[0] = '\0';
	q.nsid = NSID;
	return iau_tile_gcb_check(g_gcb, &q, qid, sqe, v, err, sizeof(err));
}

static void
case_b(void)
{
	struct iau_tile_gcb_view v;
	struct iau_tile_qreg q;
	char err[160];
	int i;

	gcb_init(2, 0);
	member_line(3, 5, 31, 2);
	CHECK(gcheck(3, 5, 31, 2, QENT, &v) == 0);
	CHECK(v.gid == 3 && v.nk == 2 && v.k == 1 && v.n_routes == 8 && v.flags == 0 && v.d_iova == 0x110000ull &&
	      v.r_iova == 0x210000ull && v.d_entries == RENT && v.r_entries == RENT && v.d_stride == 64 &&
	      v.m_credits == 31 && v.m_nsid == NSID && v.m_entries == QENT && v.m_echo_iova == 0x303000ull &&
	      v.m_lba_shift == 9 && v.m_gen == 2 && iau_tile_echo_bytes(&v) == QENT * 64u &&
	      iau_tile_d_bytes(&v) == RENT * 64u && iau_tile_r_bytes(&v) == RENT * 32u);
	q = qreg(3, 31, 2);
	CHECK(iau_tile_gcb_check(g_gcb, &q, 5, QENT, &v, err, sizeof(err)) == 0);
	g_gcb->flags = IAU_TILE_GCB_F_RCONS;
	CHECK(gcheck(3, 5, 31, 2, QENT, &v) == 0 && v.flags == IAU_TILE_GCB_F_RCONS);
	/* every refusal: mutate one field, expect -EINVAL with a message, restore */
	for (i = 0; i < 27; i++) {
		struct iau_tile_gcb_member *m = &g_gcb->member[3];
		struct iau_tile_gcb_ring *r = &g_gcb->ring[1];
		uint16_t route = 3, qid = 5;
		uint32_t credits = 31, sqe = QENT;
		uint8_t gen = 2;

		gcb_init(2, 0);
		member_line(3, 5, 31, 2);
		switch (i) {
		case 0: g_gcb->magic ^= 1; break;
		case 1: g_gcb->version = 2; break;
		case 2: g_gcb->k = 0; break;
		case 3: g_gcb->k = IAU_TILE_MAX_K + 1; break;
		case 4: g_gcb->n_routes = 0; break;
		case 5: g_gcb->n_routes = IAU_TILE_MAX_ROUTES + 1; break;
		case 6: g_gcb->n_routes = 3; break;	/* route 3 not below n_routes */
		case 7: g_gcb->flags = 0x2; break;	/* unknown flag */
		case 8: m->valid = 0; break;
		case 9: m->ring = 0; break;
		case 10: qid = 6; break;
		case 11: credits = 30; break;
		case 12: m->nsid = NSID + 1; break;
		case 13: gen = 3; break;	/* QCFG2's gen != the line's */
		case 14: sqe = QENT / 2; break;
		case 15: m->entries = IAU_TILE_MAX_SLOTS + 1; sqe = IAU_TILE_MAX_SLOTS + 1; break;
		case 16: m->echo_iova = 0; break;
		case 17: m->echo_iova |= 8; break;
		case 18: m->lba_shift = 8; break;
		case 19: m->lba_shift = 32; break;
		case 20: r->d_iova = 0; break;
		case 21: r->r_iova |= 32; break;
		case 22: r->d_entries = IAU_ENG6_RING_MIN - 1; break;
		case 23: r->r_entries = IAU_ENG6_RING_MAX + 1; break;
		case 24: r->d_stride = 32; break;
		case 25: route = 4; member_line(4, 5, 31, 2); g_gcb->member[4].valid = 0; break;
		case 26: g_gcb->member[3].credits = 0; credits = 0; break;
		}
		q = qreg(route, credits == 0 ? 1 : credits, gen);
		q.credits = credits;
		err[0] = '\0';
		CHECK(iau_tile_gcb_check(g_gcb, &q, qid, sqe, &v, err, sizeof(err)) == -EINVAL && err[0] != '\0');
		if (iau_tile_gcb_check(g_gcb, &q, qid, sqe, &v, err, sizeof(err)) != -EINVAL) {
			printf("  (mutation %d accepted)\n", i);
		}
	}
}

/* ---------- c: fresh positions, same ring ---------- */
static void
case_c(void)
{
	struct iau_tile_gcb_view a, b;
	char err[160];

	gcb_init(2, 0);
	member_line(0, 1, 15, 0);
	member_line(2, 2, 15, 0);
	member_line(1, 3, 15, 0);
	CHECK(gcheck(0, 1, 15, 0, QENT, &a) == 0 && gcheck(1, 3, 15, 0, QENT, &b) == 0 && a.k == 0 && b.k == 1);
	CHECK(iau_tile_gcb_fresh(g_gcb, &a, err, sizeof(err)) == 0);
	g_gcb->ring[0].d_head = 5;
	CHECK(iau_tile_gcb_fresh(g_gcb, &a, err, sizeof(err)) == -EINVAL);
	g_gcb->ring[0].d_head = 0;
	g_gcb->db[0].d_tail = 1;
	CHECK(iau_tile_gcb_fresh(g_gcb, &a, err, sizeof(err)) == -EINVAL);
	CHECK(iau_tile_gcb_fresh(g_gcb, &b, err, sizeof(err)) == 0);	/* ring 1 is fresh */
	g_gcb->db[0].d_tail = 0;
	g_gcb->ring[0].r_consumed = 7;	/* ignored without RCONS ... */
	CHECK(iau_tile_gcb_fresh(g_gcb, &a, err, sizeof(err)) == 0);
	a.flags = IAU_TILE_GCB_F_RCONS;	/* ... a fresh RCONS ring also starts at r_consumed 0 (M8) */
	CHECK(iau_tile_gcb_fresh(g_gcb, &a, err, sizeof(err)) == -EINVAL);
	g_gcb->ring[0].r_consumed = 0;
	CHECK(iau_tile_gcb_fresh(g_gcb, &a, err, sizeof(err)) == 0);
	a.flags = 0;
	a.k = IAU_TILE_MAX_K;
	CHECK(iau_tile_gcb_fresh(g_gcb, &a, err, sizeof(err)) == -EINVAL);
	CHECK(gcheck(0, 1, 15, 0, QENT, &a) == 0 && gcheck(2, 2, 15, 0, QENT, &b) == 0);
	CHECK(iau_tile_gcb_same_ring(&a, &b));			/* routes 0 and 2: ring 0 */
	CHECK(gcheck(1, 3, 15, 0, QENT, &b) == 0 && !iau_tile_gcb_same_ring(&a, &b));	/* ring 1 */
	CHECK(gcheck(2, 2, 15, 0, QENT, &b) == 0);
	b.gid++;
	CHECK(!iau_tile_gcb_same_ring(&a, &b));
	b.gid--;
	b.d_entries /= 2;
	CHECK(!iau_tile_gcb_same_ring(&a, &b));
	b.d_entries *= 2;
	b.flags = IAU_TILE_GCB_F_RCONS;
	CHECK(!iau_tile_gcb_same_ring(&a, &b));
	b.flags = 0;
	b.r_iova += 64;
	CHECK(!iau_tile_gcb_same_ring(&a, &b));
}

/* ---------- d: configurations drive a real ring ---------- */
static void
case_d(void)
{
	struct iau_eng6_ring R;
	struct iau_eng6_member m, m2;
	struct iau_tile_gcb_view v;
	const volatile uint32_t *db;
	volatile uint64_t *dh;
	const volatile uint64_t *rc;
	struct iau_tile_rec rec;
	uint32_t n = 0;

	gcb_init(1, IAU_TILE_GCB_F_RCONS);
	member_line(0, 1, 15, 4);
	CHECK(ring_up(&R, 0, 1, 15, 4, &v) == 0);
	CHECK(R.r_consumed == &g_gcb->ring[0].r_consumed && R.db == &g_gcb->db[0].d_tail &&
	      R.d_head_out == &g_gcb->ring[0].d_head && R.gid == 3 && R.nk == 1 && R.k == 0);
	iau_tile_ring_ptrs(&v, g_gcb, &db, &dh, &rc);
	CHECK(db == &g_gcb->db[0].d_tail && dh == &g_gcb->ring[0].d_head && rc == &g_gcb->ring[0].r_consumed);
	gcb_init(1, 0);
	member_line(0, 1, 15, 4);
	CHECK(ring_up(&R, 0, 1, 15, 4, &v) == 0 && R.r_consumed == NULL);
	iau_tile_ring_ptrs(&v, g_gcb, &db, &dh, &rc);
	CHECK(rc == NULL);
	host_reset();
	ssd_reset();
	CHECK(member_up(&R, &m, 0, 0, 1, 15, 4) == 0);
	CHECK(m.route == 0 && m.qid == 1 && m.gen == 4 && m.credits == 15 && m.nsid == NSID && m.entries == QENT &&
	      m.lba_shift == 9);
	host_io(0, 0, 4, 1);
	CHECK(iau_eng6_ring_poll(&R, 0) == 1 && g_q[0].sq_db == 1 && g_q[0].sq[0].nsid == NSID);
	CHECK(ssd_serve(0, 8) == 1 && iau_eng6_ring_poll(&R, 1) == 1 && host_rec(0, &rec) && rec.w1 == 1 &&
	      iau_tile_rec_fast(rec.w2, rec.w3, 1));
	CHECK(iau_eng6_member_detach(&R, &m, true) == 1);	/* R_DETACHED */
	while (host_rec(0, &rec)) {
		n++;
	}
	CHECK(n == 1);
	iau_eng6_member_fini(&m);
	/* rejoin with the same member gen is stale; the bumped gen binds and replaces the reservation */
	CHECK(member_up(&R, &m2, 0, 0, 1, 15, 4) == -ESTALE && R.n_resv == 1);	/* gen 4 again (GCB and QCFG2) */
	CHECK(member_up(&R, &m2, 0, 0, 1, 15, iau_tile_member_gen_next(4)) == -1);	/* QCFG2 bumped, GCB line not */
	member_line(0, 1, 15, iau_tile_member_gen_next(4));
	CHECK(member_up(&R, &m2, 0, 0, 1, 15, iau_tile_member_gen_next(4)) == 0 && R.n_resv == 0);
	CHECK(iau_eng6_member_detach(&R, &m2, false) == 0);
	iau_eng6_member_fini(&m2);
}

/* ---------- e: reservation release trigger ---------- */
static void
case_e(void)
{
	uint64_t key_next = 0, slot_a = 0, slot_b = 0, ka, kb, ka2;
	/* a ring of 2 routes of 15 credits: need 3*15+3 = 48 each; 2*48 + 1 <= d 97, r 96 */
	struct iau_eng6_ring R;
	struct iau_eng6_member m0, m1, m2;
	struct iau_tile_note note[3];
	struct iau_tile_gcb_view v;
	uint8_t gen;

	gcb_init(1, 0);
	g_gcb->ring[0].d_entries = 97;
	g_gcb->ring[0].r_entries = 96;
	member_line(0, 1, 15, 0);
	member_line(1, 2, 15, 0);
	member_line(2, 3, 15, 0);
	CHECK(ring_up(&R, 0, 1, 15, 0, &v) == 0);
	memset(note, 0, sizeof(note));
	ka = iau_tile_ctrlr_key(&slot_a, &key_next);
	kb = iau_tile_ctrlr_key(&slot_b, &key_next);
	CHECK(ka != 0 && kb != 0 && ka != kb && iau_tile_ctrlr_key(&slot_a, &key_next) == ka);	/* stable per incarnation */
	CHECK(member_up(&R, &m0, 0, 0, 1, 15, 0) == 0);
	iau_tile_note_bind(&note[0], ka, 1, 0);
	CHECK(member_up(&R, &m1, 1, 1, 2, 15, 0) == 0);
	iau_tile_note_bind(&note[1], ka, 2, 0);
	CHECK(note[0].state == IAU_TILE_N_LIVE && note[0].ckey == ka && note[0].cqid == 1 && note[0].gen == 0);
	CHECK(member_up(&R, &m2, 2, 2, 3, 15, 0) == -ENOSPC);	/* full */
	/* route 0 deleted by the host: GONE, reserved */
	CHECK(iau_eng6_member_detach(&R, &m0, true) >= 1);
	iau_eng6_member_fini(&m0);
	iau_tile_note_detach(&note[0], false);
	CHECK(note[0].state == IAU_TILE_N_RESV && R.n_resv == 1);
	CHECK(member_up(&R, &m2, 2, 2, 3, 15, 0) == -ENOSPC);	/* the reservation holds the need */
	/* a live route's CQ, another controller, another CQ: nothing */
	CHECK(!iau_tile_note_cq_deleted(&note[1], ka, 2, &gen) && note[1].state == IAU_TILE_N_LIVE);
	CHECK(!iau_tile_note_cq_deleted(&note[0], kb, 1, &gen));
	CHECK(!iau_tile_note_cq_deleted(&note[0], ka, 2, &gen));
	/* the host's Delete I/O CQ of route 0's CQ: release with the bind's gen */
	CHECK(iau_tile_note_cq_deleted(&note[0], ka, 1, &gen) && gen == 0 && note[0].state == IAU_TILE_N_NONE);
	CHECK(iau_eng6_route_release(&R, 0, (uint8_t)(gen + 1)) == -ESTALE && R.n_resv == 1);	/* the gen matters */
	CHECK(iau_eng6_route_release(&R, 0, gen) == 0 && R.n_resv == 0);
	CHECK(!iau_tile_note_cq_deleted(&note[0], ka, 1, &gen));	/* once */
	CHECK(member_up(&R, &m2, 2, 2, 3, 15, 0) == 0);
	iau_tile_note_bind(&note[2], ka, 3, 0);
	/* route 1 deleted target-internally (CC.EN): no Delete I/O CQ comes, the need stays reserved */
	CHECK(iau_eng6_member_detach(&R, &m1, true) >= 1);
	iau_eng6_member_fini(&m1);
	iau_tile_note_detach(&note[1], false);
	CHECK(R.n_resv == 1 && note[1].state == IAU_TILE_N_RESV);
	/* the controller goes away (disconnect): its routes' notes forget it */
	CHECK(iau_eng6_member_detach(&R, &m2, true) >= 1);
	iau_eng6_member_fini(&m2);
	iau_tile_note_detach(&note[2], true);
	CHECK(note[2].ckey == 0 && !iau_tile_note_cq_deleted(&note[2], ka, 3, &gen) && R.n_resv == 2);
	/* a rejoin of route 1 (new gen) replaces its reservation and its note */
	member_line(1, 2, 15, 1);
	CHECK(member_up(&R, &m1, 1, 1, 2, 15, 1) == 0 && R.n_resv == 1);
	iau_tile_note_bind(&note[1], kb, 2, 1);
	CHECK(note[1].state == IAU_TILE_N_LIVE && note[1].ckey == kb && note[1].gen == 1);
	CHECK(iau_eng6_member_detach(&R, &m1, false) == 0);
	iau_eng6_member_fini(&m1);
	iau_tile_note_detach(&note[1], false);
	CHECK(iau_tile_note_cq_deleted(&note[1], kb, 2, &gen) && gen == 1 && iau_eng6_route_release(&R, 1, gen) == 0);

	/* I2: only the current incarnation's Delete I/O CQ releases. Route 0 rejoins on controller A (gen 2), the
	 * host deletes its SQ (RESV under key ka), then A is reset (CC.EN: a new key) and the host re-creates CQ 1
	 * for a new route 2 and deletes it: the old route 0 must not be released by that CQ. */
	member_line(0, 1, 15, 2);
	CHECK(member_up(&R, &m0, 0, 0, 1, 15, 2) == 0);
	iau_tile_note_bind(&note[0], ka, 1, 2);
	CHECK(iau_eng6_member_detach(&R, &m0, true) >= 1);
	iau_eng6_member_fini(&m0);
	iau_tile_note_detach(&note[0], false);			/* host Delete I/O SQ: reserved under ka */
	iau_tile_ctrlr_key_reset(&slot_a);				/* disable_ctrlr: the next incarnation's key differs */
	ka2 = iau_tile_ctrlr_key(&slot_a, &key_next);
	CHECK(ka2 != 0 && ka2 != ka && ka2 != kb);
	member_line(3, 1, 15, 0);	/* a new route 3 on the re-created queue 1 */
	CHECK(member_up(&R, &m2, 2, 3, 1, 15, 0) == -ENOSPC);	/* route 0's (and 2's) reservations hold the need */
	CHECK(!iau_tile_note_cq_deleted(&note[0], ka2, 1, &gen) && note[0].state == IAU_TILE_N_RESV);	/* new CQ 1: no */
	/* free_ctrlr + a new controller at the same address: calloc'ed, its key slot is 0, it gets a fresh key */
	slot_b = 0;
	CHECK(iau_tile_ctrlr_key(&slot_b, &key_next) != kb);
	CHECK(!iau_tile_note_cq_deleted(&note[0], slot_b, 1, &gen));
	/* the old incarnation's own Delete I/O CQ (key ka) would have released it */
	CHECK(iau_tile_note_cq_deleted(&note[0], ka, 1, &gen) && gen == 2 && iau_eng6_route_release(&R, 0, gen) == 0);
	CHECK(member_up(&R, &m2, 2, 3, 1, 15, 0) == 0);
	CHECK(iau_eng6_member_detach(&R, &m2, false) == 0);
	iau_eng6_member_fini(&m2);
	/* a detach while the controller goes away (disconnect, reset, freed) forgets the key at once */
	iau_tile_note_bind(&note[2], ka2, 1, 0);
	iau_tile_note_detach(&note[2], true);
	CHECK(note[2].state == IAU_TILE_N_RESV && note[2].ckey == 0 && !iau_tile_note_cq_deleted(&note[2], ka2, 1, &gen));
	CHECK(!iau_tile_note_cq_deleted(&note[2], 0, 1, &gen));	/* key 0 never matches */
}

/* ---------- f: clock ---------- */
static void
case_f(void)
{
	static const uint64_t hzs[] = { 1000000000ull, 2600000000ull, 2100000000ull, 3000000000ull, 1000000ull };
	struct iau_tile_clock c;
	unsigned i;

	CHECK(iau_tile_clock_init(&c, 0) == -EINVAL && iau_tile_clock_init(&c, 999) == -EINVAL);
	for (i = 0; i < sizeof(hzs) / sizeof(hzs[0]); i++) {
		uint64_t hz = hzs[i], t, prev = 0;
		unsigned j;

		CHECK(iau_tile_clock_init(&c, hz) == 0);
		CHECK(iau_tile_clock_us(&c, 0) == 0);
		CHECK(iau_tile_clock_us(&c, hz) >= 999999 && iau_tile_clock_us(&c, hz) <= 1000000);
		CHECK(iau_tile_clock_us(&c, 3600 * hz) >= 3599999996ull && iau_tile_clock_us(&c, 3600 * hz) <= 3600000000ull);
		/* the whole tick range: no overflow, never above the exact value, within 1 ppb of it */
		{
			unsigned __int128 exact = (unsigned __int128)UINT64_MAX * 1000000u / hz;
			uint64_t us = iau_tile_clock_us(&c, UINT64_MAX);

			CHECK((unsigned __int128)us <= exact && exact - us <= exact / 1000000000u + 1);
		}
		for (j = 0, t = 12345; j < 1000; j++, t += hz / 977 + 1) {
			uint64_t us = iau_tile_clock_us(&c, t);

			CHECK(us >= prev);
			prev = us;
		}
	}
}

/* ---------- g: per-engine ring set and peak ---------- */
static void
case_g(void)
{
	struct iau_tile_eng_rings e;
	struct iau_eng6_ring R0, R1;
	struct iau_eng6_member m0, m1;
	struct iau_tile_gcb_view v;
	struct iau_tile_rec rec;
	uint32_t i;

	memset(&e, 0, sizeof(e));
	gcb_init(2, 0);
	member_line(0, 1, 31, 0);
	member_line(1, 2, 31, 0);
	CHECK(ring_up(&R0, 0, 1, 31, 0, &v) == 0 && ring_up(&R1, 1, 2, 31, 0, &v) == 0);
	CHECK(iau_tile_eng_add(&e, &R0) == 0 && iau_tile_eng_add(&e, &R1) == 0 && e.n == 2);
	CHECK(iau_tile_eng_add(&e, &R0) == -EEXIST);
	CHECK(iau_tile_eng_poll(&e, 0) == 0 && e.peak_slots == 0 && e.passes == 1);
	host_reset();
	ssd_reset();
	CHECK(member_up(&R0, &m0, 0, 0, 1, 31, 0) == 0 && member_up(&R1, &m1, 1, 1, 2, 31, 0) == 0);
	for (i = 0; i < 3; i++) {
		host_io(0, 0, 0, 100 + i);
	}
	for (i = 0; i < 5; i++) {
		host_io(1, 1, 0, 200 + i);
	}
	CHECK(iau_tile_eng_poll(&e, 1) == 8 && e.peak_slots == 8);	/* one pass: 3 + 5 in use */
	CHECK(ssd_serve(1, 5) == 5 && iau_tile_eng_poll(&e, 2) == 5 && e.peak_slots == 8);
	CHECK(ssd_serve(0, 3) == 3 && iau_tile_eng_poll(&e, 3) == 3 && e.peak_slots == 8 && e.passes == 4);
	while (host_rec(0, &rec) || host_rec(1, &rec)) {
	}
	CHECK(iau_tile_eng_del(&e, &R0) == 0 && e.n == 1 && e.r[0] == &R1 && iau_tile_eng_del(&e, &R0) == -ENOENT);
	CHECK(iau_eng6_member_detach(&R0, &m0, false) == 0 && iau_eng6_member_detach(&R1, &m1, false) == 0);
	iau_eng6_member_fini(&m0);
	iau_eng6_member_fini(&m1);
	CHECK(iau_tile_eng_del(&e, &R1) == 0 && e.n == 0);
	for (i = 0; i < IAU_TILE_ENG_MAX_RINGS; i++) {
		CHECK(iau_tile_eng_add(&e, (struct iau_eng6_ring *)(uintptr_t)(0x1000 + 64 * i)) == 0);
	}
	CHECK(iau_tile_eng_add(&e, &R0) == -ENOSPC);
}

/* ---------- h: fault knobs ---------- */
static const char *g_env[16][2];
static int g_nenv;
static void env_set(const char *k, const char *v) { g_env[g_nenv][0] = k; g_env[g_nenv][1] = v; g_nenv++; }
static void env_clear(void) { g_nenv = 0; }
static char *
fake_getenv(const char *name)
{
	int i;

	for (i = 0; i < g_nenv; i++) {
		if (strcmp(g_env[i][0], name) == 0) {
			return (char *)g_env[i][1];
		}
	}
	return NULL;
}

static void
case_h(void)
{
	static const char *bad_eng[][2] = {
		{ "IAU_ENG_FAULT_ERR_EVERY", "-1" }, { "IAU_ENG_FAULT_ERR_EVERY", "1000000001" },
		{ "IAU_ENG_FAULT_ERR_EVERY", "3 " }, { "IAU_ENG_FAULT_ERR_EVERY", "+3" }, { "IAU_ENG_FAULT_ERR_EVERY", "0x3" },
		{ "IAU_ENG_FAULT_ERR_SC", "256" }, { "IAU_ENG_FAULT_ERR_SC", "0x100" }, { "IAU_ENG_FAULT_ERR_SC", "0x" },
		{ "IAU_ENG_FAULT_ERR_SC", "x82" }, { "IAU_ENG_FAULT_ERR_SCT", "8" }, { "IAU_ENG_FAULT_ERR_DNR", "2" },
		{ "IAU_ENG_FAULT_ERR_DNR", "yes" },
	};
	struct iau_tile_fault f;
	char err[160];
	bool on;
	unsigned i;

	env_clear();
	CHECK(iau_tile_eng_fault_load(&f, fake_getenv, err, sizeof(err)) == 0 && f.every == 0 && f.status == 0 &&
	      f.sc == 0x82 && f.sct == 0 && f.dnr == 0);
	env_set("IAU_ENG_FAULT_ERR_EVERY", "3");
	CHECK(iau_tile_eng_fault_load(&f, fake_getenv, err, sizeof(err)) == 0 && f.every == 3 &&
	      f.status == iau_tile_status(0, 0x82, false));
	env_set("IAU_ENG_FAULT_ERR_SC", "0x06");
	env_set("IAU_ENG_FAULT_ERR_SCT", "1");
	env_set("IAU_ENG_FAULT_ERR_DNR", "1");
	CHECK(iau_tile_eng_fault_load(&f, fake_getenv, err, sizeof(err)) == 0 && f.sc == 6 && f.sct == 1 && f.dnr == 1 &&
	      f.status == iau_tile_status(1, 6, true) && (f.status & 0x8000u) != 0);
	env_clear();
	env_set("IAU_ENG_FAULT_ERR_EVERY", "1");
	env_set("IAU_ENG_FAULT_ERR_SC", "6");
	CHECK(iau_tile_eng_fault_load(&f, fake_getenv, err, sizeof(err)) == 0 && f.sc == 6);
	env_clear();
	env_set("IAU_ENG_FAULT_ERR_EVERY", "5");
	env_set("IAU_ENG_FAULT_ERR_SC", "0");
	CHECK(iau_tile_eng_fault_load(&f, fake_getenv, err, sizeof(err)) == -EINVAL && strstr(err, "IAU_ENG_FAULT") != NULL);
	env_clear();
	env_set("IAU_ENG_FAULT_ERR_EVERY", "");
	CHECK(iau_tile_eng_fault_load(&f, fake_getenv, err, sizeof(err)) == 0 && f.every == 0);
	for (i = 0; i < sizeof(bad_eng) / sizeof(bad_eng[0]); i++) {
		env_clear();
		env_set(bad_eng[i][0], bad_eng[i][1]);
		err[0] = '\0';
		CHECK(iau_tile_eng_fault_load(&f, fake_getenv, err, sizeof(err)) == -EINVAL && strstr(err, bad_eng[i][0]) != NULL);
	}

	/* device knob: _C<k> > global > default, plain decimal */
	env_clear();
	CHECK(iau_tile_dev_fault_load(&f, 0, fake_getenv, err, sizeof(err)) == 0 && f.every == 0 && f.sc == 0x82);
	env_set("IAU_DEV_FAULT_ERR_EVERY", "7");
	env_set("IAU_DEV_FAULT_ERR_EVERY_C1", "2");
	env_set("IAU_DEV_FAULT_ERR_SC_C1", "6");
	env_set("IAU_DEV_FAULT_ERR_DNR_C1", "1");
	CHECK(iau_tile_dev_fault_load(&f, 0, fake_getenv, err, sizeof(err)) == 0 && f.every == 7 &&
	      f.status == iau_tile_status(0, 0x82, false));
	CHECK(iau_tile_dev_fault_load(&f, 1, fake_getenv, err, sizeof(err)) == 0 && f.every == 2 &&
	      f.status == iau_tile_status(0, 6, true));
	CHECK(iau_tile_dev_fault_load(&f, -1, fake_getenv, err, sizeof(err)) == 0 && f.every == 7);
	env_set("IAU_DEV_FAULT_ERR_EVERY_C2", "");	/* empty: falls through to the global */
	CHECK(iau_tile_dev_fault_load(&f, 2, fake_getenv, err, sizeof(err)) == 0 && f.every == 7);
	env_clear();
	env_set("IAU_DEV_FAULT_ERR_SC", "0x82");	/* devcfg rule: decimal only */
	CHECK(iau_tile_dev_fault_load(&f, 0, fake_getenv, err, sizeof(err)) == -EINVAL && strstr(err, "IAU_DEV_FAULT_ERR_SC") != NULL);
	env_clear();
	env_set("IAU_DEV_FAULT_ERR_EVERY_C3", "4");
	env_set("IAU_DEV_FAULT_ERR_SC_C3", "0");
	CHECK(iau_tile_dev_fault_load(&f, 3, fake_getenv, err, sizeof(err)) == -EINVAL);
	CHECK(iau_tile_dev_fault_load(&f, 2, fake_getenv, err, sizeof(err)) == 0 && f.every == 0);

	/* scan at transport create */
	{
		char *ok[] = { "IAU_DEV_FAULT_ERR_EVERY=3", "IAU_DEV_FAULT_ERR_SC_C1=6", "IAU_DEV_TMAX=5", "PATH=/x", NULL };
		char *off[] = { "IAU_DEV_FAULT_ERR_SC=6", NULL };
		char *badv[] = { "IAU_DEV_FAULT_ERR_SCT_C2=9", NULL };
		char *badn[] = { "IAU_DEV_FAULT_ERR_EVERY_C01=3", NULL };
		char *badc[] = { "IAU_DEV_FAULT_ERR_EVERY_C4=3", "IAU_DEV_FAULT_ERR_SC_C4=0", NULL };
		char *noeq[] = { "IAU_DEV_FAULT_ERR_EVERY", NULL };

		env_clear();
		env_set("IAU_DEV_FAULT_ERR_EVERY", "3");
		env_set("IAU_DEV_FAULT_ERR_SC_C1", "6");
		CHECK(iau_tile_dev_fault_scan(ok, fake_getenv, &on, err, sizeof(err)) == 0 && on);
		env_clear();
		env_set("IAU_DEV_FAULT_ERR_SC", "6");
		CHECK(iau_tile_dev_fault_scan(off, fake_getenv, &on, err, sizeof(err)) == 0 && !on);
		env_clear();
		env_set("IAU_DEV_FAULT_ERR_SCT_C2", "9");
		CHECK(iau_tile_dev_fault_scan(badv, fake_getenv, &on, err, sizeof(err)) == -EINVAL &&
		      strstr(err, "IAU_DEV_FAULT_ERR_SCT_C2") != NULL);
		env_clear();
		env_set("IAU_DEV_FAULT_ERR_EVERY_C01", "3");
		CHECK(iau_tile_dev_fault_scan(badn, fake_getenv, &on, err, sizeof(err)) == -EINVAL);
		env_clear();
		env_set("IAU_DEV_FAULT_ERR_EVERY_C4", "3");
		env_set("IAU_DEV_FAULT_ERR_SC_C4", "0");
		CHECK(iau_tile_dev_fault_scan(badc, fake_getenv, &on, err, sizeof(err)) == -EINVAL);
		env_clear();
		CHECK(iau_tile_dev_fault_scan(noeq, fake_getenv, &on, err, sizeof(err)) == -EINVAL);
		CHECK(iau_tile_dev_fault_scan(NULL, fake_getenv, &on, err, sizeof(err)) == 0 && !on);
	}
	env_clear();
}

/* ---------- i: V9 two-phase detach over the P3 handshake, three threads ---------- */
#define IO_N 48
enum { MSG_NONE = 0, MSG_STOP, MSG_DETACH, MSG_QUIT };
static struct {
	struct iau_eng6_ring R;
	struct iau_eng6_member m;
	struct iau_tile_eng_rings e;
	uint32_t hs;
	int msg;		/* the request (written before arm, read after take) */
	int detach_rc;
	int mail;		/* 1: a request is posted (the "SPDK message") */
	int ssd_on, ssd_quit;
	uint64_t sqes_at_stop;
} T;

static void *
eng_thread(void *a)
{
	uint64_t now = 0;

	(void)a;
	for (;;) {
		if (__atomic_load_n(&T.mail, __ATOMIC_ACQUIRE)) {
			__atomic_store_n(&T.mail, 0, __ATOMIC_RELAXED);
			if (iau_eng_hs_take(&T.hs)) {
				int msg = T.msg;

				if (msg == MSG_STOP) {
					iau_eng6_member_stop(&T.R, &T.m);
					T.sqes_at_stop = T.m.st.sqes_written;
				} else if (msg == MSG_DETACH) {
					T.detach_rc = iau_eng6_member_detach(&T.R, &T.m, true);
				}
				iau_eng_hs_done(&T.hs);
				if (msg == MSG_QUIT) {
					return NULL;
				}
			}
		}
		iau_tile_eng_poll(&T.e, now++);	/* messages before pollers, as an SPDK thread */
	}
}

static void *
ssd_thread(void *a)
{
	(void)a;
	while (!__atomic_load_n(&T.ssd_quit, __ATOMIC_ACQUIRE)) {
		if (__atomic_load_n(&T.ssd_on, __ATOMIC_ACQUIRE)) {
			ssd_serve(0, 1);	/* slowly: some commands are still at the SSD at the stop */
		}
	}
	return NULL;
}

static void
call(int msg)
{
	T.msg = msg;
	iau_eng_hs_arm(&T.hs);
	__atomic_store_n(&T.mail, 1, __ATOMIC_RELEASE);
	while (iau_eng_hs_check(&T.hs, false) != 1) {
	}
}

static void
case_i(void)
{
	pthread_t te, ts;
	struct iau_tile_gcb_view v;
	struct iau_tile_rec rec;
	uint32_t finals[2 * IO_N + 1] = { 0 }, n_final = 0, n_det = 0, i, sent = 0;
	uint64_t cookie;
	bool det_last = false;

	memset(&T, 0, sizeof(T));
	gcb_init(1, 0);
	member_line(0, 1, 63, 1);
	host_reset();
	ssd_reset();
	CHECK(ring_up(&T.R, 0, 1, 63, 1, &v) == 0 && member_up(&T.R, &T.m, 0, 0, 1, 63, 1) == 0);
	CHECK(iau_tile_eng_add(&T.e, &T.R) == 0);
	T.ssd_on = 1;
	CHECK(pthread_create(&te, NULL, eng_thread, NULL) == 0 && pthread_create(&ts, NULL, ssd_thread, NULL) == 0);
	for (i = 0; i < IO_N; i++) {
		host_io(0, 0, 1, ++sent);
	}
	/* wait until the engine has issued every one (its SSD SQ doorbell; the stats are the engine thread's) */
	while (__atomic_load_n(&g_q[0].sq_db, __ATOMIC_ACQUIRE) != IO_N) {
	}
	call(MSG_STOP);			/* phase 1: disable_ctrlr(), before the IAU page is zeroed */
	for (i = 0; i < IO_N; i++) {	/* the host keeps submitting until it sees the controller go */
		host_io(0, 0, 1, ++sent);
	}
	/* the SSD keeps serving for a while, then stops (the poll group removes the SQ: delete_sq_done) */
	while (__atomic_load_n(&s_head[0], __ATOMIC_RELAXED) < IO_N / 2) {
	}
	__atomic_store_n(&T.ssd_on, 0, __ATOMIC_RELEASE);
	__atomic_store_n(&T.ssd_quit, 1, __ATOMIC_RELEASE);
	pthread_join(ts, NULL);
	/* the host's drain precondition (A15): every descriptor it wrote is consumed (GCB d_head), else the late
	 * ones would be orphans after R_DETACHED */
	while (__atomic_load_n(&g_gcb->ring[0].d_head, __ATOMIC_ACQUIRE) != sent) {
	}
	call(MSG_DETACH);		/* phase 2: delete_sq_done() on the SSD's thread, after the SSD stopped */
	CHECK(T.detach_rc >= 1);
	iau_eng6_member_fini(&T.m);	/* the requester owns the member again */
	call(MSG_QUIT);
	pthread_join(te, NULL);
	CHECK(T.sqes_at_stop == IO_N && T.m.st.sqes_written == IO_N);	/* no SQE after the stop */
	while (host_rec(0, &rec)) {
		if (iau_tile_w2_kind(rec.w2) == IAU_TILE_R_DETACHED) {
			n_det++;
			det_last = true;
			continue;
		}
		cookie = rec.w1;
		CHECK(cookie >= 1 && cookie <= sent && !det_last);
		if (cookie >= 1 && cookie <= sent) {
			finals[cookie]++;
		}
		n_final++;
	}
	CHECK(n_det == 1 && det_last && n_final == sent);
	for (i = 1; i <= sent; i++) {
		CHECK(finals[i] == 1);
	}
	CHECK(T.m.st.rec_cpl + T.m.st.rec_sqdel == sent && T.m.st.dropped_busy == IO_N - T.m.st.rec_cpl &&
	      T.m.state == IAU_ENG6_M_GONE && T.R.n == 0 && T.R.n_resv == 1);
}

/* ---------- j: source plan (I3) ---------- */
/* One region removal of controller A's DMA region, members detaching in the given order: the pre-pass hands
 * the source over (iau_tile_src_plan() with nobody leaving), then each hit member detaches (iau_tile_src_plan() with it
 * leaving when it is the source). emit[] = what each member's detach would emit. Returns the final plan
 * outcome: 0 ring kept, 1 dropped. */
static int
region_sim(struct iau_tile_rm *m, uint32_t n, uint32_t src, const uint32_t *order, uint32_t n_order, bool *emit)
{
	uint32_t to, i;
	bool dropped = false;
	int p;

	for (i = 0; i < n; i++) {
		m[i].leaving = false;
	}
	p = iau_tile_src_plan(m, n, src, &to);	/* pre-pass */
	if (p == IAU_TILE_SRC_MOVE) {
		src = to;
	} else if (p == IAU_TILE_SRC_DROP) {
		dropped = true;
		for (i = 0; i < n; i++) {
			if (m[i].alive) {
				emit[i] = false;	/* ring drop: every member detaches with emit=false */
				m[i].alive = false;
			}
		}
	}
	for (i = 0; i < n_order; i++) {
		uint32_t k = order[i];

		if (!m[k].alive) {
			continue;	/* dropped already */
		}
		m[k].leaving = true;
		if (k == src) {
			p = iau_tile_src_plan(m, n, src, &to);
			if (p == IAU_TILE_SRC_MOVE) {
				src = to;
			} else if (p == IAU_TILE_SRC_DROP) {
				uint32_t j;

				dropped = true;
				for (j = 0; j < n; j++) {
					if (m[j].alive) {
						emit[j] = false;
						m[j].alive = false;
					}
				}
				continue;
			}
		}
		emit[k] = iau_tile_member_emit(dropped);
		m[k].alive = false;
	}
	return dropped;
}

static void
case_j(void)
{
	/* members: 0 = A1 (the source, controller A), 1 = A2 (controller A), 2 = B (controller B) */
	static const uint32_t o12[] = { 0, 1 }, o21[] = { 1, 0 };
	struct iau_tile_rm m[3];
	bool e1[3], e2[3];
	uint32_t to;

	/* plan rules */
	memset(m, 0, sizeof(m));
	m[0].alive = m[1].alive = m[2].alive = true;
	CHECK(iau_tile_src_plan(m, 3, 0, &to) == IAU_TILE_SRC_KEEP);			/* nothing touches the source */
	m[0].leaving = true;
	CHECK(iau_tile_src_plan(m, 3, 0, &to) == IAU_TILE_SRC_MOVE && to == 1);	/* the source leaves */
	m[1].leaving = true;
	CHECK(iau_tile_src_plan(m, 3, 0, &to) == IAU_TILE_SRC_MOVE && to == 2);	/* prefer a member that stays */
	m[2].alive = false;
	CHECK(iau_tile_src_plan(m, 3, 0, &to) == IAU_TILE_SRC_MOVE && to == 1);	/* else one that leaves later */
	m[1].alive = false;
	CHECK(iau_tile_src_plan(m, 3, 0, &to) == IAU_TILE_SRC_KEEP);			/* the last member detaches itself */
	memset(m, 0, sizeof(m));
	m[0].alive = m[1].alive = true;
	m[0].ring_in = m[1].ring_in = true;
	CHECK(iau_tile_src_plan(m, 2, 0, &to) == IAU_TILE_SRC_DROP);			/* no mapping survives */
	m[1].ring_in = false;
	CHECK(iau_tile_src_plan(m, 2, 0, &to) == IAU_TILE_SRC_MOVE && to == 1);
	m[1].alive = false;
	CHECK(iau_tile_src_plan(m, 2, 0, &to) == IAU_TILE_SRC_DROP);			/* alone, its mapping going */
	memset(m, 0, sizeof(m));
	m[0] = (struct iau_tile_rm){ .alive = true, .leaving = true };	/* the source leaves, its mapping intact */
	m[1] = (struct iau_tile_rm){ .alive = true, .ring_in = true };	/* the only other member loses its mapping */
	CHECK(iau_tile_src_plan(m, 2, 0, &to) == IAU_TILE_SRC_DROP);			/* nobody could poll after it */
	CHECK(iau_tile_member_emit(false) && !iau_tile_member_emit(true));

	/* A's region holds A's mapping of the ring and A1's and A2's SSD queues; B survives: same emit both orders */
	memset(m, 0, sizeof(m));
	m[0] = (struct iau_tile_rm){ .alive = true, .ring_in = true };
	m[1] = (struct iau_tile_rm){ .alive = true, .ring_in = true };
	m[2] = (struct iau_tile_rm){ .alive = true, .ring_in = false };
	CHECK(region_sim(m, 3, 0, o12, 2, e1) == 0);
	m[0] = (struct iau_tile_rm){ .alive = true, .ring_in = true };
	m[1] = (struct iau_tile_rm){ .alive = true, .ring_in = true };
	m[2] = (struct iau_tile_rm){ .alive = true, .ring_in = false };
	CHECK(region_sim(m, 3, 0, o21, 2, e2) == 0);
	CHECK(e1[0] && e1[1] && e2[0] && e2[1]);	/* B took the source over first: both emit, either order */
	/* only A's members: nothing survives, a drop, emit=false for both, either order */
	memset(m, 0, sizeof(m));
	m[0] = (struct iau_tile_rm){ .alive = true, .ring_in = true };
	m[1] = (struct iau_tile_rm){ .alive = true, .ring_in = true };
	CHECK(region_sim(m, 2, 0, o12, 2, e1) == 1);
	m[0] = (struct iau_tile_rm){ .alive = true, .ring_in = true };
	m[1] = (struct iau_tile_rm){ .alive = true, .ring_in = true };
	CHECK(region_sim(m, 2, 0, o21, 2, e2) == 1);
	CHECK(!e1[0] && !e1[1] && !e2[0] && !e2[1]);
	/* A's region holds only A2's SSD queue (not the ring): the source A1 stays, A2 emits */
	memset(m, 0, sizeof(m));
	m[0] = (struct iau_tile_rm){ .alive = true };
	m[1] = (struct iau_tile_rm){ .alive = true };
	CHECK(region_sim(m, 2, 0, o21 + 0, 1, e1) == 0 && e1[1]);
}

/* ---------- k: the private-ring rule at the glue (P4.5 fix A): the last member out in one step ---------- */
static uint32_t
k_take_all(uint16_t ring, uint32_t *n_before_det, bool *after_det, uint32_t *cookies, uint32_t max_cookie)
{
	struct iau_tile_rec rec;
	uint32_t n = 0;
	bool det = false;

	*after_det = false;
	*n_before_det = 0;
	while (host_rec(ring, &rec)) {
		n++;
		if (iau_tile_w2_kind(rec.w2) == IAU_TILE_R_DETACHED) {
			if (det || iau_tile_w2_rflags(rec.w2) != IAU_TILE_RF_CLOSED) {
				*after_det = true;	/* the last member's R_DETACHED closes the ring (CLOSED) */
			}
			det = true;
			continue;
		}
		if (det) {
			*after_det = true;	/* anything after R_DETACHED breaks the rule */
		} else {
			(*n_before_det)++;
		}
		if (cookies != NULL && rec.w1 >= 1 && rec.w1 <= max_cookie) {
			cookies[rec.w1]++;
		}
	}
	return n;
}

#define K_N 400
static struct {
	struct iau_eng6_ring R;
	struct iau_eng6_member m;
	struct iau_tile_eng_rings e;
	uint32_t hs;
	int mail, quit, rc, host_go, host_stop;
	uint32_t written;
} K2;

static void *
k_eng_thread(void *a)
{
	uint64_t now = 0;

	(void)a;
	for (;;) {
		if (__atomic_load_n(&K2.mail, __ATOMIC_ACQUIRE)) {
			__atomic_store_n(&K2.mail, 0, __ATOMIC_RELAXED);
			if (iau_eng_hs_take(&K2.hs)) {
				if (__atomic_load_n(&K2.quit, __ATOMIC_RELAXED)) {
					iau_eng_hs_done(&K2.hs);
					return NULL;
				}
				K2.rc = iau_tile_eng_member_last_out(&K2.e, &K2.R, &K2.m);	/* the one message */
				iau_eng_hs_done(&K2.hs);
			}
		}
		iau_tile_eng_poll(&K2.e, now++);
	}
}

static void *
k_host_thread(void *a)
{
	uint32_t i, spin;

	(void)a;
	while (!__atomic_load_n(&K2.host_go, __ATOMIC_ACQUIRE)) {
	}
	for (i = 1; i <= K_N; i++) {
		host_io(0, 0, 1, i);	/* release-stores the GCB d_tail */
		__atomic_store_n(&K2.written, i, __ATOMIC_RELEASE);
		for (spin = 0; spin < 300; spin++) {
			__asm__ volatile("" ::: "memory");	/* writes keep coming while the engine detaches */
		}
	}
	return NULL;
}

static void
k_call(void)
{
	iau_eng_hs_arm(&K2.hs);
	__atomic_store_n(&K2.mail, 1, __ATOMIC_RELEASE);
	while (iau_eng_hs_check(&K2.hs, false) != 1) {
	}
}

static void
case_k(void)
{
	struct iau_tile_gcb_view v;
	struct iau_eng6_ring R2;
	struct iau_eng6_member m0, m1;
	static uint32_t cookies[K_N + 1];
	uint32_t n, before, i, round, dh;
	bool after;
	int rc;

	/* single thread: 3 issued (at the SSD), 70 rung but unfetched (more than one poll budget) */
	memset(&K2, 0, sizeof(K2));
	gcb_init(1, 0);
	member_line(0, 1, 63, 1);
	host_reset();
	ssd_reset();
	CHECK(ring_up(&K2.R, 0, 1, 63, 1, &v) == 0 && member_up(&K2.R, &K2.m, 0, 0, 1, 63, 1) == 0);
	CHECK(iau_tile_eng_add(&K2.e, &K2.R) == 0);
	for (i = 1; i <= 3; i++) {
		host_io(0, 0, 1, i);
	}
	iau_tile_eng_poll(&K2.e, 1);
	CHECK(K2.m.st.sqes_written == 3);
	for (i = 4; i <= 73; i++) {
		host_io(0, 0, 1, i);
	}
	rc = iau_tile_eng_member_last_out(&K2.e, &K2.R, &K2.m);
	CHECK(rc == 3 + 70 + 1 && K2.e.n == 0 && K2.R.n == 0);
	CHECK(g_gcb->ring[0].d_head == 73 && K2.R.st.orphan_io == 70);
	for (i = 74; i <= 78; i++) {
		host_io(0, 0, 1, i);	/* after the unbind: never fetched */
	}
	CHECK(iau_tile_eng_poll(&K2.e, 2) == 0 && iau_tile_eng_poll(&K2.e, 3) == 0);
	memset(cookies, 0, sizeof(cookies));
	n = k_take_all(0, &before, &after, cookies, K_N);
	CHECK(n == 74 && before == 73 && !after);
	for (i = 1; i <= 78; i++) {
		CHECK(cookies[i] == (i <= 73 ? 1u : 0u));
	}
	iau_eng6_member_fini(&K2.m);
	/* not the last member: -EBUSY, the ring stays on its engine (a shared ring keeps polling) */
	memset(&K2, 0, sizeof(K2));
	gcb_init(1, 0);
	member_line(0, 1, 63, 1);
	member_line(1, 2, 63, 1);
	host_reset();
	ssd_reset();
	CHECK(ring_up(&R2, 0, 1, 63, 1, &v) == 0 && member_up(&R2, &m0, 0, 0, 1, 63, 1) == 0 &&
	      member_up(&R2, &m1, 1, 1, 2, 63, 1) == 0);
	CHECK(iau_tile_eng_add(&K2.e, &R2) == 0);
	CHECK(iau_tile_eng_member_last_out(&K2.e, &R2, &m0) == -EBUSY && K2.e.n == 1 && R2.n == 1);
	CHECK(iau_tile_eng_member_last_out(&K2.e, &R2, &m1) == 1 && K2.e.n == 0 && R2.n == 0);
	iau_eng6_member_fini(&m0);
	iau_eng6_member_fini(&m1);

	/* two threads: the host keeps writing while the engine thread takes the last member out in one message;
	 * every descriptor before the final fetch's d_tail gets exactly one record, R_DETACHED is the ring's last
	 * record, nothing after it (a poll between the detach and the unbind would fetch later descriptors) */
	for (round = 0; round < 8; round++) {
		pthread_t te, th;

		memset(&K2, 0, sizeof(K2));
		gcb_init(1, 0);
		member_line(0, 1, 63, 1);
		host_reset();
		ssd_reset();
		CHECK(ring_up(&K2.R, 0, 1, 63, 1, &v) == 0 && member_up(&K2.R, &K2.m, 0, 0, 1, 63, 1) == 0);
		CHECK(iau_tile_eng_add(&K2.e, &K2.R) == 0);
		CHECK(pthread_create(&te, NULL, k_eng_thread, NULL) == 0 && pthread_create(&th, NULL, k_host_thread, NULL) == 0);
		__atomic_store_n(&K2.host_go, 1, __ATOMIC_RELEASE);
		while (__atomic_load_n(&K2.written, __ATOMIC_ACQUIRE) < 100 + 30 * round) {
		}
		k_call();	/* the last member out, while the host writes on */
		pthread_join(th, NULL);
		__atomic_store_n(&K2.quit, 1, __ATOMIC_RELAXED);
		k_call();
		pthread_join(te, NULL);
		dh = (uint32_t)__atomic_load_n(&g_gcb->ring[0].d_head, __ATOMIC_ACQUIRE);
		memset(cookies, 0, sizeof(cookies));
		n = k_take_all(0, &before, &after, cookies, K_N);
		CHECK(K2.rc >= 1 && K2.e.n == 0 && !after && n == before + 1 && before == dh);
		for (i = 1; i <= K_N; i++) {
			CHECK(cookies[i] == (i <= dh ? 1u : 0u));
		}
		iau_eng6_member_fini(&K2.m);
	}
}

/* ---------- l: IAU_TILE_CTX_SPILL glue (P4.10b, A19): the knob, the region check, the first-fit route blocks ---------- */
static uint32_t g_stub_calls;
static uint32_t
stub_poll(struct iau_eng6_ring *r, uint64_t now_us)
{
	(void)r;
	g_stub_calls++;
	return (uint32_t)now_us + 1;
}

static struct iau_tile_ctx_map g_map_snap;	/* a snapshot for the "a refusal changes nothing" checks */

static void
case_l(void)
{
	struct iau_tile_ctx_map c;
	struct iau_tile_gcb_view v;
	struct iau_tile_ctx_region cr;
	struct iau_tile_qreg q;
	struct iau_tile_eng_rings e;
	struct iau_tile_ctx_undo u;
	char err[200];
	uint32_t off = 123, i, t;
	int why = 0;
	bool on = true;

	/* the knob: unset, empty, 0 = off; 1 = on; anything else refused, naming the variable */
	env_clear();
	CHECK(iau_tile_spill_load(&on, fake_getenv, err, sizeof(err)) == 0 && !on);
	env_clear();
	env_set("IAU_TILE_CTX_SPILL", "");
	CHECK(iau_tile_spill_load(&on, fake_getenv, err, sizeof(err)) == 0 && !on);
	env_clear();
	env_set("IAU_TILE_CTX_SPILL", "0");
	CHECK(iau_tile_spill_load(&on, fake_getenv, err, sizeof(err)) == 0 && !on);
	env_clear();
	env_set("IAU_TILE_CTX_SPILL", "1");
	CHECK(iau_tile_spill_load(&on, fake_getenv, err, sizeof(err)) == 0 && on);
	{
		static const char *bad[] = { "2", "01", "yes", "on", "-1", "1 ", "0x1", "11" };

		for (i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
			env_clear();
			env_set("IAU_TILE_CTX_SPILL", bad[i]);
			on = true;
			CHECK(iau_tile_spill_load(&on, fake_getenv, err, sizeof(err)) == -EINVAL && !on &&
			      strstr(err, "IAU_TILE_CTX_SPILL") != NULL);
		}
	}
	env_clear();

	/* P16: the flush knobs: unset, empty, 0 = off; 1 = on; anything else refused, naming the variable */
	env_clear();
	CHECK(iau_tile_flag_load("IAU_ENG_REC_FLUSH", &on, fake_getenv, err, sizeof(err)) == 0 && !on);
	env_set("IAU_ENG_REC_FLUSH", "1");
	CHECK(iau_tile_flag_load("IAU_ENG_REC_FLUSH", &on, fake_getenv, err, sizeof(err)) == 0 && on);
	env_clear();
	env_set("IAU_ENG_DESC_FLUSH", "2");
	CHECK(iau_tile_flag_load("IAU_ENG_DESC_FLUSH", &on, fake_getenv, err, sizeof(err)) == -EINVAL);
	CHECK(strstr(err, "IAU_ENG_DESC_FLUSH") != NULL);
	env_clear();

	/* the GCB's region: no region, half of one, a misaligned base, a good one; read once from the header */
	gcb_init(1, 0);
	member_line(0, 1, 31, 0);
	q = qreg(0, 31, 0);
	CHECK(iau_tile_gcb_check(g_gcb, &q, 1, QENT, &v, err, sizeof(err)) == 0);
	iau_tile_gcb_ctx(g_gcb, &cr);
	/* P4.10e: the RTL's codes (iau_mmio.v:742): ctx_iova 0 or misaligned -EINVAL; ctx_bytes is the sum check's */
	CHECK(cr.iova == 0 && cr.bytes == 0 && iau_tile_ctx_region_check(&cr, err, sizeof(err)) == -EINVAL &&
	      strstr(err, "no ctx region") != NULL);
	g_gcb->ctx_iova = 0x400000ull;
	iau_tile_gcb_ctx(g_gcb, &cr);
	CHECK(cr.iova == 0x400000ull && cr.bytes == 0 && iau_tile_ctx_region_check(&cr, err, sizeof(err)) == 0);
	g_gcb->ctx_iova = 0;
	g_gcb->ctx_bytes = 4096;
	iau_tile_gcb_ctx(g_gcb, &cr);
	CHECK(iau_tile_ctx_region_check(&cr, err, sizeof(err)) == -EINVAL);
	g_gcb->ctx_iova = 0x400040ull;
	iau_tile_gcb_ctx(g_gcb, &cr);
	CHECK(iau_tile_ctx_region_check(&cr, err, sizeof(err)) == -EINVAL);
	g_gcb->ctx_iova = 0x400000ull;
	iau_tile_gcb_ctx(g_gcb, &cr);
	CHECK(cr.iova == 0x400000ull && cr.bytes == 4096 && iau_tile_ctx_region_check(&cr, err, sizeof(err)) == 0);
	/* the view and its checks do not care about the region */
	CHECK(iau_tile_gcb_check(g_gcb, &q, 1, QENT, &v, err, sizeof(err)) == 0);

	/* the A19 route block: 64 s slot lines, the list slab at the next 256 B boundary, 256 s list slots */
	CHECK(iau_tile_ctx_block_bytes(1) == 512 && iau_tile_ctx_block_bytes(2) == 768 && iau_tile_ctx_block_bytes(3) == 1024 &&
	      iau_tile_ctx_block_bytes(4) == 1280 && iau_tile_ctx_block_bytes(5) == 1792);
	CHECK(iau_tile_ctx_list_off(1) == 256 && iau_tile_ctx_list_off(4) == 256 && iau_tile_ctx_list_off(5) == 512);
	for (i = 1; i <= IAU_TILE_MAX_SLOTS; i++) {
		uint64_t pad = iau_tile_ctx_list_off(i) - iau_tile_ctx_lines_bytes(i);

		CHECK(pad <= 192 && (iau_tile_ctx_list_off(i) & 255u) == 0 && iau_tile_ctx_block_bytes(i) == iau_tile_ctx_list_off(i) + 256ull * i);
	}

	/* first fit, free, rejoin, refusal */
	iau_tile_ctx_map_init(&c, 4096);
	CHECK(iau_tile_ctx_alloc(&c, 0, 4, &off, &u, &why) == 0 && off == 0);
	CHECK(iau_tile_ctx_alloc(&c, 1, 1, &off, &u, &why) == 0 && off == 1280);
	CHECK(iau_tile_ctx_alloc(&c, 2, 4, &off, &u, &why) == 0 && off == 1792);
	CHECK(iau_tile_ctx_alloc(&c, 3, 4, &off, &u, &why) == -ENOSPC && why == IAU_TILE_CTX_R_SUM);	/* 3072 + 1280 > 4096 */
	CHECK(iau_tile_ctx_alloc(&c, 2, 4, &off, &u, &why) == 0 && off == 1792);	/* same size: the same block */
	CHECK(iau_tile_ctx_free(&c, 0) == 0 && iau_tile_ctx_alloc(&c, 2, 4, &off, &u, &why) == 0 && off == 1792);	/* a lower hole: a rejoin keeps its block */
	CHECK(iau_tile_ctx_alloc(&c, 0, 4, &off, &u, &why) == 0 && off == 0);
	CHECK(iau_tile_ctx_free(&c, 1) == 0 && iau_tile_ctx_free(&c, 1) == -ENOENT);
	CHECK(iau_tile_ctx_alloc(&c, 4, 1, &off, &u, &why) == 0 && off == 1280);	/* the hole */
	CHECK(iau_tile_ctx_alloc(&c, 5, 2, &off, &u, &why) == 0 && off == 3072);	/* 768 does not fit the hole */
	CHECK(iau_tile_ctx_alloc(&c, 2, 1, &off, &u, &why) == 0 && off == 1792 &&	/* smaller: kept in place, shrunk */
	      c.blk[2].len == 512 && c.blk[2].slots == 1);
	CHECK(iau_tile_ctx_alloc(&c, 6, 1, &off, &u, &why) == 0 && off == 2304);	/* the rest of route 2's old block */
	CHECK(iau_tile_ctx_alloc(&c, IAU_TILE_MAX_ROUTES, 1, &off, &u, &why) == -EINVAL &&
	      iau_tile_ctx_alloc(&c, 7, 0, &off, &u, &why) == -EINVAL &&
	      iau_tile_ctx_alloc(&c, 7, IAU_TILE_MAX_SLOTS + 1, &off, &u, &why) == -EINVAL);
	CHECK(iau_tile_ctx_free(&c, IAU_TILE_MAX_ROUTES) == -ENOENT);
	/* the bounds check of the addresses the engine touches */
	CHECK(iau_tile_ctx_lines_check(&c, 0, 4) == 0 && iau_tile_ctx_lines_check(&c, 4096 - 64, 1) == 0);
	CHECK(iau_tile_ctx_lines_check(&c, 4096, 1) == -ERANGE && iau_tile_ctx_lines_check(&c, 4096 - 64, 2) == -ERANGE &&
	      iau_tile_ctx_lines_check(&c, 32, 1) == -ERANGE && iau_tile_ctx_lines_check(&c, 0, 0) == -ERANGE &&
	      iau_tile_ctx_lines_check(&c, 0xFFFFFFC0u, 4) == -ERANGE);
	/* random alloc / free soak: blocks never overlap, stay 256 B-aligned and inside the region; a refusal (or an
	 * undo) leaves the map as it was; SUM exactly when the other held blocks plus B(s) exceed the region */
	iau_tile_ctx_map_init(&c, 65536);
	for (t = 0; t < 4000; t++) {
		uint16_t r = (uint16_t)(rand() % 40);
		uint32_t s = 1 + (uint32_t)(rand() % 6), a, b;
		uint64_t others = 0;
		int rc;

		for (a = 0; a < IAU_TILE_MAX_ROUTES; a++) {
			others += a == r ? 0 : c.blk[a].len;
		}
		g_map_snap = c;
		if (rand() % 3 == 0) {
			(void)iau_tile_ctx_free(&c, r);
		} else if ((rc = iau_tile_ctx_alloc(&c, r, s, &off, &u, &why)) == 0) {
			CHECK((off & 255u) == 0 && (uint64_t)off + iau_tile_ctx_block_bytes(s) <= 65536 &&
			      iau_tile_ctx_lines_check(&c, off, s) == 0 && others + iau_tile_ctx_block_bytes(s) <= 65536);
			if (rand() % 4 == 0) {
				iau_tile_ctx_undo(&c, &u);
				CHECK(memcmp(&c, &g_map_snap, sizeof(c)) == 0);
			}
		} else {
			CHECK(rc == -ENOSPC && memcmp(&c, &g_map_snap, sizeof(c)) == 0);
			CHECK((why == IAU_TILE_CTX_R_SUM) == (others + iau_tile_ctx_block_bytes(s) > 65536));
		}
		for (a = 0; a < IAU_TILE_MAX_ROUTES; a++) {
			if (c.blk[a].len == 0) {
				continue;
			}
			CHECK(c.blk[a].len == iau_tile_ctx_block_bytes(c.blk[a].slots) && (c.blk[a].off & 255u) == 0 &&
			      (uint64_t)c.blk[a].off + c.blk[a].len <= 65536);
			for (b = a + 1; b < IAU_TILE_MAX_ROUTES; b++) {
				CHECK(c.blk[b].len == 0 || c.blk[a].off + c.blk[a].len <= c.blk[b].off ||
				      c.blk[b].off + c.blk[b].len <= c.blk[a].off);
			}
		}
	}

	/* the spill pass: iau_tile_eng_poll() with another ring poll; iau_tile_eng_poll() itself is untouched */
	memset(&e, 0, sizeof(e));
	e.n = 2;
	e.r[0] = e.r[1] = NULL;
	g_stub_calls = 0;
	{
		struct iau_eng6_ring r0, r1;

		memset(&r0, 0, sizeof(r0));
		memset(&r1, 0, sizeof(r1));
		r0.in_use = 3;
		r1.in_use = 4;
		e.r[0] = &r0;
		e.r[1] = &r1;
		CHECK(iau_tile_eng_poll_fn(&e, 9, stub_poll) == 20 && g_stub_calls == 2 && e.passes == 1 && e.peak_slots == 7);
		r1.in_use = 1;
		CHECK(iau_tile_eng_poll_fn(&e, 0, stub_poll) == 2 && e.passes == 2 && e.peak_slots == 7);
	}
}

/* ---------- m: the ctx map against iau_mmio's BIND step 7 (P4.10e) ---------- */
#define U64(n) ((uint32_t)(n) * 64u)	/* tb_iau_mmio reports block offsets in 64 B units */

/* iau_tile_ctx_alloc() with the RTL's "a refused BIND changes nothing" checked on every refusal */
static int
m_alloc(struct iau_tile_ctx_map *c, uint16_t route, uint32_t s, uint32_t *off, int *why)
{
	struct iau_tile_ctx_undo u;
	int rc;

	g_map_snap = *c;
	*why = 0;
	rc = iau_tile_ctx_alloc(c, route, s, off, &u, why);
	if (rc != 0) {
		CHECK(memcmp(c, &g_map_snap, sizeof(*c)) == 0);
	}
	return rc;
}

static void
case_m(void)
{
	static struct iau_tile_ctx_map c, c2;
	struct iau_tile_ctx_undo u;
	uint32_t off = 0, i;
	int why = 0;

	/* the block is the RTL's f_csize(s) = 5 s + ((4 - s mod 4) mod 4) units (iau_mmio.v:254-260) */
	for (i = 1; i <= IAU_TILE_MAX_SLOTS; i++) {
		CHECK(iau_tile_ctx_block_bytes(i) == 64ull * (5u * i + ((4u - i % 4u) % 4u)));
	}
	/* tb C2: a 3583 B region (55 units); two s 5 routes need 2 x 28 units: the second is -ENOSPC CTX (sum) */
	iau_tile_ctx_map_init(&c, 3583);
	CHECK(m_alloc(&c, 0, 5, &off, &why) == 0 && off == 0);
	CHECK(m_alloc(&c, 1, 5, &off, &why) == -ENOSPC && why == IAU_TILE_CTX_R_SUM);
	/* tb C2 CTX_FRAG: four s 4 blocks fill 80 units (5120 B); routes 0 and 2 released; s 7 (36 units) fits the sum
	 * (40 + 36 <= 80) but no 20-unit hole: CTX_FRAG; s 9 (48 units) is over the sum: CTX (the sum check first); s 4
	 * takes the lowest hole */
	iau_tile_ctx_map_init(&c, 5120);
	for (i = 0; i < 4; i++) {
		CHECK(m_alloc(&c, (uint16_t)i, 4, &off, &why) == 0 && off == U64(20 * i));
	}
	CHECK(iau_tile_ctx_free(&c, 0) == 0 && iau_tile_ctx_free(&c, 2) == 0);
	CHECK(m_alloc(&c, 4, 7, &off, &why) == -ENOSPC && why == IAU_TILE_CTX_R_FRAG);
	CHECK(m_alloc(&c, 4, 9, &off, &why) == -ENOSPC && why == IAU_TILE_CTX_R_SUM);
	CHECK(m_alloc(&c, 4, 4, &off, &why) == 0 && off == 0);
	/* tb C3: the exact sum is accepted (3584 B: blocks at 0 and 28 units); the sum is per GCB (another map) */
	iau_tile_ctx_map_init(&c, 3584);
	CHECK(m_alloc(&c, 0, 5, &off, &why) == 0 && off == 0);
	CHECK(m_alloc(&c, 1, 5, &off, &why) == 0 && off == U64(28));
	iau_tile_ctx_map_init(&c2, 1792);
	CHECK(m_alloc(&c2, 0, 5, &off, &why) == 0 && off == 0);
	/* the route's own block is not in the sum: a rejoin of route 1 in the full region keeps its block (:726-730) */
	CHECK(m_alloc(&c, 1, 5, &off, &why) == 0 && off == U64(28));
	/* a larger rejoin that does not fit is refused and keeps its old block (a refused BIND changes nothing) */
	CHECK(m_alloc(&c, 1, 6, &off, &why) == -ENOSPC && why == IAU_TILE_CTX_R_SUM && c.blk[1].len == iau_tile_ctx_block_bytes(5));
	/* tb C4: a rejoin with s <= its held block keeps it, also with a lower hole: s 8 -> 6 stays at 40 units */
	iau_tile_ctx_map_init(&c, 1u << 20);
	for (i = 0; i < 3; i++) {
		CHECK(m_alloc(&c, (uint16_t)i, 8, &off, &why) == 0 && off == U64(40 * i));
	}
	CHECK(iau_tile_ctx_free(&c, 0) == 0);	/* route 0 released; route 1 detached: held */
	CHECK(m_alloc(&c, 1, 6, &off, &why) == 0 && off == U64(40) && c.blk[1].len == iau_tile_ctx_block_bytes(6) &&
	      c.blk[1].slots == 6);
	/* tb FF (N5): s 4 blocks at 0, 20, 40 units; route 0 rejoins with s 8: its own old block is free for it, but 40
	 * units fit only at 60; a route of the old size reuses the hole at 0 */
	iau_tile_ctx_map_init(&c, 1u << 20);
	for (i = 0; i < 3; i++) {
		CHECK(m_alloc(&c, (uint16_t)i, 4, &off, &why) == 0 && off == U64(20 * i));
	}
	CHECK(m_alloc(&c, 0, 8, &off, &why) == 0 && off == U64(60));
	CHECK(m_alloc(&c, 3, 4, &off, &why) == 0 && off == 0);
	/* release route 3 ([0, 20) free); route 1 (held at [20, 40)) rejoins with s 8 (40 units): across its own old
	 * block, at 0 (grow in place) */
	CHECK(iau_tile_ctx_free(&c, 3) == 0);
	CHECK(m_alloc(&c, 1, 8, &off, &why) == 0 && off == 0);
	/* tb FF re-scan: a move past a later block re-scans the earlier ones (route 0 at [1024, 2048), route 2 at
	 * [0, 1024): a 512 B block jumps to 1024 over route 2, then to 2048 over route 0) */
	iau_tile_ctx_map_init(&c, 1u << 20);
	c.blk[0].off = 1024;
	c.blk[0].len = 1024;
	c.blk[0].slots = 3;
	c.blk[2].off = 0;
	c.blk[2].len = 1024;
	c.blk[2].slots = 3;
	CHECK(m_alloc(&c, 3, 1, &off, &why) == 0 && off == 2048);
	/* the region is counted in whole 64 B units, as the RTL's ctx_bytes[31:6] */
	iau_tile_ctx_map_init(&c, 575);
	CHECK(m_alloc(&c, 0, 1, &off, &why) == 0 && off == 0);
	iau_tile_ctx_map_init(&c, 511);
	CHECK(m_alloc(&c, 0, 1, &off, &why) == -ENOSPC && why == IAU_TILE_CTX_R_SUM);
	iau_tile_ctx_map_init(&c, 1024 + 63);	/* 2 blocks of 512 B; the 63 B tail holds nothing */
	CHECK(m_alloc(&c, 0, 1, &off, &why) == 0 && m_alloc(&c, 1, 1, &off, &why) == 0 && off == 512);
	/* undo restores exactly: a fresh block, a reuse (shrink) and a larger rejoin (move) */
	iau_tile_ctx_map_init(&c, 1u << 20);
	CHECK(m_alloc(&c, 0, 4, &off, &why) == 0 && m_alloc(&c, 1, 4, &off, &why) == 0);
	g_map_snap = c;
	CHECK(iau_tile_ctx_alloc(&c, 2, 4, &off, &u, &why) == 0 && off == U64(40));
	iau_tile_ctx_undo(&c, &u);
	CHECK(memcmp(&c, &g_map_snap, sizeof(c)) == 0);
	CHECK(iau_tile_ctx_alloc(&c, 1, 2, &off, &u, &why) == 0 && off == U64(20) && c.blk[1].slots == 2);
	iau_tile_ctx_undo(&c, &u);
	CHECK(memcmp(&c, &g_map_snap, sizeof(c)) == 0);
	CHECK(iau_tile_ctx_alloc(&c, 0, 9, &off, &u, &why) == 0 && off == U64(40));
	iau_tile_ctx_undo(&c, &u);
	CHECK(memcmp(&c, &g_map_snap, sizeof(c)) == 0);
	memset(&u, 0, sizeof(u));
	iau_tile_ctx_undo(&c, &u);			/* nothing allocated: nothing to undo */
	iau_tile_ctx_undo(&c, NULL);
	CHECK(memcmp(&c, &g_map_snap, sizeof(c)) == 0);
	CHECK(iau_tile_ctx_alloc(&c, 5, 1, &off, NULL, NULL) == 0);	/* u and reason may be NULL */
	/* the ring unbind (last member out, a dropped ring = RING_RESET) frees its routes' blocks only (K = 2) */
	iau_tile_ctx_map_init(&c, 1u << 20);
	for (i = 0; i < 8; i++) {
		CHECK(m_alloc(&c, (uint16_t)i, 1, &off, &why) == 0);
	}
	CHECK(iau_tile_ctx_ring_free(&c, 2, 1) == 4);
	for (i = 0; i < 8; i++) {
		CHECK((c.blk[i].len != 0) == (i % 2 == 0));
	}
	CHECK(iau_tile_ctx_ring_free(&c, 2, 1) == 0 && iau_tile_ctx_ring_free(&c, 0, 0) == 0);
	CHECK(iau_tile_ctx_ring_free(&c, 1, 0) == 4);
	/* the slot policy: credits (the tile's reset value and the target's) or entries (test mode) */
	CHECK(iau_tile_ctx_slots(IAU_TILE_SLOT_POLICY_CREDITS, 192, 256) == 192 &&
	      iau_tile_ctx_slots(IAU_TILE_SLOT_POLICY_ENTRIES, 192, 256) == 256 && IAU_TILE_SLOT_POLICY_TARGET == IAU_TILE_SLOT_POLICY_CREDITS);
}

/* ---------- n: plan A21, the host's ctx_bytes (P4.10e) ---------- */
/* a group of K rings of e entries on real engine rings, and its ctx map / region (never polled) */
struct n_grp {
	uint16_t nk;
	uint32_t e;
	struct iau_eng6_ring R[2];
	void *d[2], *r[2];
	uint32_t db[2];
	uint64_t dh[2];
	struct iau_tile_ctx_map map;
	uint8_t *ctx;
	struct iau_eng6_member *m[IAU_TILE_MAX_ROUTES];
};
static uint64_t n_ssd[64] __attribute__((aligned(64)));
static uint32_t n_ssd_db, n_ssd_cqdb, n_sink;

static void
n_init(struct n_grp *g, uint16_t nk, uint32_t e, uint32_t ctx_bytes)
{
	struct iau_eng6_ring_cfg rc;
	uint16_t k;

	memset(g, 0, sizeof(*g));
	g->nk = nk;
	g->e = e;
	for (k = 0; k < nk; k++) {
		g->d[k] = aligned_alloc(64, (size_t)e * 64);
		g->r[k] = aligned_alloc(64, (size_t)e * IAU_TILE_REC_BYTES);
		memset(g->d[k], 0, (size_t)e * 64);
		memset(g->r[k], 0, (size_t)e * IAU_TILE_REC_BYTES);
		memset(&rc, 0, sizeof(rc));
		rc.gid = 9;
		rc.k = k;
		rc.nk = nk;
		rc.d = g->d[k];
		rc.d_entries = e;
		rc.d_stride = 64;
		rc.db = &g->db[k];
		rc.d_head_out = &g->dh[k];
		rc.r = g->r[k];
		rc.r_entries = e;
		CHECK(iau_eng6_ring_init(&g->R[k], &rc) == 0);
	}
	iau_tile_ctx_map_init(&g->map, ctx_bytes);
	g->ctx = aligned_alloc(4096, ((size_t)ctx_bytes + 4095) & ~(size_t)4095);
}

static void
n_fini(struct n_grp *g)
{
	uint32_t i;

	for (i = 0; i < IAU_TILE_MAX_ROUTES; i++) {
		if (g->m[i] != NULL) {
			iau_eng6_member_fini(g->m[i]);
			free(g->m[i]);
		}
	}
	free(g->d[0]);
	free(g->d[1]);
	free(g->r[0]);
	free(g->r[1]);
	free(g->ctx);
	memset(g, 0, sizeof(*g));
}

/* one bind in sq_eng6_attach's order (P4.10e): member_init, then under one lock hold the block (iau_tile_ctx_alloc,
 * lines check, set_ctx with s = the target's policy) and member_add, undone if member_add refuses. 0 or the first
 * refusal; *why the ctx reason; a refusal must leave the map as it was. */
static int
n_bind(struct n_grp *g, uint16_t route, uint32_t entries, uint32_t credits, int *why)
{
	struct iau_eng6_member_cfg mc;
	struct iau_eng6_member *m = aligned_alloc(64, (sizeof(*m) + 63) & ~(size_t)63);
	struct iau_tile_ctx_undo u;
	uint32_t s = iau_tile_ctx_slots(IAU_TILE_SLOT_POLICY_TARGET, credits, entries), off = 0;
	int rc;

	*why = 0;
	memset(&mc, 0, sizeof(mc));
	mc.route = route;
	mc.qid = 1;
	mc.gen = 0;
	mc.lba_shift = 9;
	mc.entries = entries;
	mc.credits = credits;
	mc.nsid = NSID;
	mc.ssd_sq = n_ssd;
	mc.ssd_cq = n_ssd;
	mc.sq_entries = entries;
	mc.cq_entries = entries;
	mc.ssd_sq_db = &n_ssd_db;
	mc.ssd_cq_db = &n_ssd_cqdb;
	mc.host_sink = &n_sink;
	mc.echo = n_ssd;
	CHECK(iau_eng6_member_init(m, &mc) == 0);
	g_map_snap = g->map;
	rc = iau_tile_ctx_alloc(&g->map, route, s, &off, &u, why);
	if (rc == 0) {
		CHECK(iau_tile_ctx_lines_check(&g->map, off, s) == 0);
		CHECK(iau_eng6_member_set_ctx(m, g->ctx + off, (uint32_t)iau_tile_ctx_lines_bytes(s), s) == 0);
		rc = iau_eng6_member_add(&g->R[route % g->nk], m);
		if (rc != 0) {
			iau_tile_ctx_undo(&g->map, &u);
		}
	}
	if (rc != 0) {
		CHECK(memcmp(&g->map, &g_map_snap, sizeof(g->map)) == 0);
		iau_eng6_member_fini(m);
		free(m);
		return rc;
	}
	g->m[route] = m;
	return 0;
}

static uint64_t
n_ctx_bytes(uint16_t nk, uint32_t e)
{
	return nk * iau_tile_ctx_ring_bytes(e, e);
}

static void
case_n(void)
{
	static uint64_t best[1201];
	static struct n_grp g;
	static struct iau_tile_ctx_map c;
	uint32_t u, w, L, i, n, why_last = 0;
	uint64_t a21;
	int why = 0, rc;

	/* M(U) is the exhaustive maximum of sum B(c) over credit sets with sum(3 c + 3) <= L (best[U], U = floor(L / 3)),
	 * whichever of d_entries - 1 and r_entries binds */
	for (u = 0; u <= 1200; u++) {
		best[u] = u > 0 ? best[u - 1] : 0;
		for (w = 2; w <= u; w++) {
			uint64_t v = best[u - w] + iau_tile_ctx_block_bytes(w - 1);

			best[u] = v > best[u] ? v : best[u];
		}
	}
	for (L = 0; L <= 3600; L++) {
		CHECK(iau_tile_ctx_ring_bytes(L + 1, L + 1) == best[L / 3]);	/* d binds: L = d - 1 */
		CHECK(iau_tile_ctx_ring_bytes(65536, L) == best[L / 3]);		/* r binds */
	}
	CHECK(iau_tile_ctx_ring_bytes(0, 0) == 0 && iau_tile_ctx_ring_bytes(4, 4) == 0 && iau_tile_ctx_ring_bytes(7, 7) == 512);

	/* the review's case: K = 1, d = r = 16384, routes of 256 entries / 192 credits. A21 = M(5461) = 1,747,200 B
	 * (A19 sized it 5461 x 320 + 49,152 = 1,796,672, where 875db760's entries-sized blocks of 81,920 B fit 21) */
	a21 = n_ctx_bytes(1, 16384);
	CHECK(a21 == 1747200);
	CHECK(21 * iau_tile_ctx_block_bytes(256) <= 1796672 && 22 * iau_tile_ctx_block_bytes(256) > 1796672);
	/* the invariant admits 28 such routes (a region of 2 x A21 never binds first: the 29th is member_add's refusal) */
	CHECK(iau_tile_ring_fits(28 * iau_tile_route_need_d(192), 28 * iau_tile_route_need_r(192), 16384, 16384) &&
	      !iau_tile_ring_fits(29 * iau_tile_route_need_d(192), 29 * iau_tile_route_need_r(192), 16384, 16384));
	n_init(&g, 1, 16384, (uint32_t)(2 * a21));
	for (n = 0; n < 64 && (rc = n_bind(&g, (uint16_t)n, 256, 192, &why)) == 0; n++) {
	}
	CHECK(n == 28 && rc == -ENOSPC && why == 0 && g.R[0].n == 28);
	n_fini(&g);
	/* A21 admits all 28; the 29th is refused (-ENOSPC; the target's ctx step precedes member_add, so its reason is
	 * CTX where the RTL, invariant first, reports ADD: an order deviation, nothing is bound either way) */
	n_init(&g, 1, 16384, (uint32_t)a21);
	for (n = 0; n < 64 && (rc = n_bind(&g, (uint16_t)n, 256, 192, &why)) == 0; n++) {
	}
	CHECK(n == 28 && rc == -ENOSPC && g.R[0].n == 28 && 28 * iau_tile_ctx_block_bytes(192) == 1720320);
	n_fini(&g);
	/* the set's exact need admits all 28; one byte less refuses the 28th cleanly at the ctx step (CTX, the sum) */
	n_init(&g, 1, 16384, 1720320);
	for (n = 0; n < 28 && n_bind(&g, (uint16_t)n, 256, 192, &why) == 0; n++) {
	}
	CHECK(n == 28 && g.R[0].n == 28);
	n_fini(&g);
	n_init(&g, 1, 16384, 1720320 - 1);
	for (n = 0; n < 28 && (rc = n_bind(&g, (uint16_t)n, 256, 192, &why)) == 0; n++) {
	}
	CHECK(n == 27 && rc == -ENOSPC && why == IAU_TILE_CTX_R_SUM && g.R[0].n == 27 && g.map.blk[27].len == 0);
	n_fini(&g);

	/* the set that attains M on that ring (credits capped at 4094): c 4093 + 1366, sum(3 c + 3) = 16383 < 16384.
	 * A21 admits it, the invariant then refuses any third route; A21 - 1 refuses the second at the ctx step */
	n_init(&g, 1, 16384, (uint32_t)a21);
	CHECK(n_bind(&g, 0, 4094, 4093, &why) == 0 && n_bind(&g, 1, 1367, 1366, &why) == 0);
	CHECK(iau_tile_ctx_block_bytes(4093) + iau_tile_ctx_block_bytes(1366) == a21);
	CHECK(!iau_tile_ring_fits(iau_tile_route_need_d(4093) + iau_tile_route_need_d(1366) + iau_tile_route_need_d(1),
				iau_tile_route_need_r(4093) + iau_tile_route_need_r(1366) + iau_tile_route_need_r(1), 16384, 16384));
	CHECK(n_bind(&g, 2, 2, 1, &why) == -ENOSPC && g.R[0].n == 2);
	n_fini(&g);
	n_init(&g, 1, 16384, (uint32_t)a21 - 1);
	CHECK(n_bind(&g, 0, 4094, 4093, &why) == 0);
	CHECK(n_bind(&g, 1, 1367, 1366, &why) == -ENOSPC && why == IAU_TILE_CTX_R_SUM && g.R[0].n == 1);
	n_fini(&g);

	/* K = 2 (the group's two rings, route r on ring r mod 2): 28 routes of 192 credits per ring, 56 in all; the
	 * 57th (ring 0) is the invariant's refusal */
	a21 = n_ctx_bytes(2, 16384);
	CHECK(a21 == 3494400);
	n_init(&g, 2, 16384, (uint32_t)(2 * a21));
	for (n = 0; n < 64 && (rc = n_bind(&g, (uint16_t)n, 256, 192, &why)) == 0; n++) {
	}
	CHECK(n == 56 && rc == -ENOSPC && why == 0 && g.R[0].n == 28 && g.R[1].n == 28);
	n_fini(&g);
	n_init(&g, 2, 16384, (uint32_t)a21);
	for (n = 0; n < 64 && (rc = n_bind(&g, (uint16_t)n, 256, 192, &why)) == 0; n++) {
	}
	CHECK(n == 56 && rc == -ENOSPC && g.R[0].n == 28 && g.R[1].n == 28);
	n_fini(&g);
	n_init(&g, 2, 16384, 56 * 61440 - 1);
	for (n = 0; n < 56 && (rc = n_bind(&g, (uint16_t)n, 256, 192, &why)) == 0; n++) {
	}
	CHECK(n == 55 && rc == -ENOSPC && why == IAU_TILE_CTX_R_SUM);
	n_fini(&g);
	/* K = 2, the attaining set on both rings: routes 0 / 1 of 4093 credits, 2 / 3 of 1366 */
	n_init(&g, 2, 16384, (uint32_t)a21);
	CHECK(n_bind(&g, 0, 4094, 4093, &why) == 0 && n_bind(&g, 1, 4094, 4093, &why) == 0 &&
	      n_bind(&g, 2, 1367, 1366, &why) == 0 && n_bind(&g, 3, 1367, 1366, &why) == 0);
	n_fini(&g);
	n_init(&g, 2, 16384, (uint32_t)a21 - 1);
	CHECK(n_bind(&g, 0, 4094, 4093, &why) == 0 && n_bind(&g, 1, 4094, 4093, &why) == 0 &&
	      n_bind(&g, 2, 1367, 1366, &why) == 0);
	CHECK(n_bind(&g, 3, 1367, 1366, &why) == -ENOSPC && why == IAU_TILE_CTX_R_SUM && g.R[1].n == 1);
	n_fini(&g);

	/* private group (D4: K = 1, d = r = round64(3 c + 4)): B(c) admits its route, one byte less refuses it; the
	 * ring formula covers it too, for every c */
	CHECK(iau_tile_ctx_private_bytes(192) == 61440);
	n_init(&g, 1, iau_tile_private_entries(192), 61440);
	CHECK(n_bind(&g, 0, 256, 192, &why) == 0);
	n_fini(&g);
	n_init(&g, 1, iau_tile_private_entries(192), 61440 - 1);
	CHECK(n_bind(&g, 0, 256, 192, &why) == -ENOSPC && why == IAU_TILE_CTX_R_SUM && g.R[0].n == 0);
	n_fini(&g);
	for (i = 1; i < IAU_TILE_MAX_SLOTS; i++) {
		uint32_t pe = iau_tile_private_entries(i);

		CHECK(iau_tile_ctx_ring_bytes(pe, pe) >= iau_tile_ctx_private_bytes(i));
	}

	/* equal credits never fragment: churn of binds, releases and same-size rejoins in the A21 region of the review's
	 * ring; a bind the invariant allows (fewer than 28 held) always gets its block, a rejoin keeps its offset */
	iau_tile_ctx_map_init(&c, 1747200);
	{
		uint32_t held = 0, t, r, off = 0;
		uint8_t on[64] = { 0 };

		for (t = 0; t < 20000; t++) {
			r = (uint32_t)rand() % 64;
			if (on[r] && rand() % 2 == 0) {
				CHECK(iau_tile_ctx_free(&c, (uint16_t)r) == 0);
				on[r] = 0;
				held--;
			} else if (on[r]) {
				uint32_t o = c.blk[r].off;

				CHECK(iau_tile_ctx_alloc(&c, (uint16_t)r, 192, &off, NULL, &why) == 0 && off == o);
			} else if (held < 28) {
				CHECK(iau_tile_ctx_alloc(&c, (uint16_t)r, 192, &off, NULL, &why) == 0 && off % 61440 == 0);
				on[r] = 1;
				held++;
			} else {
				why = 0;
				CHECK(iau_tile_ctx_alloc(&c, (uint16_t)r, 192, &off, NULL, &why) == -ENOSPC &&
				      why == IAU_TILE_CTX_R_SUM);
				why_last = (uint32_t)why;
			}
		}
		CHECK(why_last == IAU_TILE_CTX_R_SUM);
	}
}

/* ---------- o: review I4, the GCB map's lifetime under concurrent binds of one GCB (P4.10e) ---------- */
struct o_ctx {
	pthread_mutex_t lk;			/* vfio_user.c's eng_lock */
	struct iau_tile_ctxgcb_list l;
	struct iau_tile_ctx_region cr;
	struct iau_tile_ctxgcb *cg_b;
	int step;				/* 1: B took its reference; 2: A failed and dropped its own */
	int b_rc;
	bool b_still;
};
static void o_wait(int *p, int v) { while (__atomic_load_n(p, __ATOMIC_ACQUIRE) < v) { sched_yield(); } }
static void o_set(int *p, int v) { __atomic_store_n(p, v, __ATOMIC_RELEASE); }

/* bind B (it succeeds): its first lock section takes the reference; its second, after A failed, allocates its block
 * in the map it holds (sq_eng6_attach uses cg there without looking it up again) and stays bound */
static void *
o_bind_b(void *arg)
{
	struct o_ctx *x = arg;
	struct iau_tile_ctxgcb *cg;
	struct iau_tile_ctx_undo u;
	uint32_t off = 0;
	int rc = 0;

	pthread_mutex_lock(&x->lk);
	cg = iau_tile_ctxgcb_get(&x->l, GCB_IOVA, &x->cr, &rc);
	x->cg_b = cg;
	pthread_mutex_unlock(&x->lk);
	o_set(&x->step, 1);
	o_wait(&x->step, 2);
	pthread_mutex_lock(&x->lk);
	x->b_still = TAILQ_FIRST(&x->l) == cg;	/* the map B holds is still the GCB's */
	x->b_rc = iau_tile_ctx_alloc(&cg->map, 1, 4, &off, &u, NULL);
	pthread_mutex_unlock(&x->lk);
	return NULL;
}

/* bind A (it fails): its reference after B's, its block, then a later refusal (a member add, a timeout: any
 * refusal after the ctx step): undo, and drop its own reference */
static void *
o_bind_a(void *arg)
{
	struct o_ctx *x = arg;
	struct iau_tile_ctxgcb *cg;
	struct iau_tile_ctx_undo u;
	uint32_t off = 0;
	int rc = 0;

	o_wait(&x->step, 1);
	pthread_mutex_lock(&x->lk);
	cg = iau_tile_ctxgcb_get(&x->l, GCB_IOVA, &x->cr, &rc);
	pthread_mutex_unlock(&x->lk);
	CHECK(cg != NULL);
	pthread_mutex_lock(&x->lk);
	CHECK(iau_tile_ctx_alloc(&cg->map, 0, 4, &off, &u, NULL) == 0);
	iau_tile_ctx_undo(&cg->map, &u);
	iau_tile_ctxgcb_put(&x->l, cg);
	pthread_mutex_unlock(&x->lk);
	o_set(&x->step, 2);
	return NULL;
}

/* the stress: each thread binds and unbinds its own routes of one GCB; a bind takes its reference in one lock
 * section and allocates (then fails, or stays bound) in the next, as sq_eng6_attach */
#define O_THREADS	3
#define O_ROUTES	16
struct o_stress {
	struct o_ctx *x;
	unsigned seed;
	uint16_t base;
	struct iau_tile_ctxgcb *held[O_ROUTES];
	uint32_t bound;
};
static void *
o_stress_fn(void *arg)
{
	struct o_stress *t = arg;
	struct o_ctx *x = t->x;
	uint32_t it;

	for (it = 0; it < 3000; it++) {
		uint32_t i = (uint32_t)rand_r(&t->seed) % O_ROUTES;
		uint16_t route = (uint16_t)(t->base + i);
		struct iau_tile_ctxgcb *cg;
		struct iau_tile_ctx_undo u;
		uint32_t off = 0;
		int rc = 0;

		if (t->held[i] != NULL) {	/* the member leaves: its block (RELEASE) and its reference */
			pthread_mutex_lock(&x->lk);
			CHECK(iau_tile_ctx_free(&t->held[i]->map, route) == 0);
			iau_tile_ctxgcb_put(&x->l, t->held[i]);
			pthread_mutex_unlock(&x->lk);
			t->held[i] = NULL;
			t->bound--;
			continue;
		}
		pthread_mutex_lock(&x->lk);
		cg = iau_tile_ctxgcb_get(&x->l, GCB_IOVA, &x->cr, &rc);
		pthread_mutex_unlock(&x->lk);
		CHECK(cg != NULL);
		if (rand_r(&t->seed) % 2 == 0) {
			sched_yield();
		}
		pthread_mutex_lock(&x->lk);
		rc = iau_tile_ctx_alloc(&cg->map, route, 1 + (uint32_t)rand_r(&t->seed) % 4, &off, &u, NULL);
		if (rc == 0 && rand_r(&t->seed) % 2 == 0) {
			t->held[i] = cg;	/* bound: the bind's reference is the member's */
			t->bound++;
		} else {
			if (rc == 0) {
				iau_tile_ctx_undo(&cg->map, &u);
			}
			iau_tile_ctxgcb_put(&x->l, cg);
		}
		pthread_mutex_unlock(&x->lk);
	}
	return NULL;
}

static void
case_o(void)
{
	static struct o_ctx x;
	static struct o_stress st[O_THREADS];
	pthread_t ta, tb, ts[O_THREADS];
	struct iau_tile_ctxgcb *cg;
	uint32_t i, j, total = 0;
	int round;

	for (round = 0; round < 50; round++) {
		memset(&x, 0, sizeof(x));
		pthread_mutex_init(&x.lk, NULL);
		TAILQ_INIT(&x.l);
		x.cr.iova = 0x400000ull;
		x.cr.bytes = 1u << 20;
		CHECK(pthread_create(&tb, NULL, o_bind_b, &x) == 0 && pthread_create(&ta, NULL, o_bind_a, &x) == 0);
		pthread_join(ta, NULL);
		pthread_join(tb, NULL);
		/* A's failure dropped only its own reference: B's map stayed registered and B bound into it */
		CHECK(x.b_still && x.b_rc == 0);
		CHECK(TAILQ_FIRST(&x.l) == x.cg_b && x.cg_b->refs == 1 && x.cg_b->map.blk[1].len != 0 &&
		      x.cg_b->map.blk[0].len == 0);
		/* B's member leaves: the ring unbind frees its block, its reference the map */
		pthread_mutex_lock(&x.lk);
		CHECK(iau_tile_ctx_ring_free(&x.cg_b->map, 1, 0) == 1);
		CHECK(iau_tile_ctxgcb_put(&x.l, x.cg_b));
		pthread_mutex_unlock(&x.lk);
		CHECK(TAILQ_EMPTY(&x.l));
		pthread_mutex_destroy(&x.lk);
	}
	/* a region that differs from the registered one is refused (-EINVAL) and takes no reference */
	{
		struct iau_tile_ctx_region other = { 0x800000ull, 1u << 20 };
		int rc = 0;

		TAILQ_INIT(&x.l);
		x.cr.iova = 0x400000ull;
		x.cr.bytes = 1u << 20;
		cg = iau_tile_ctxgcb_get(&x.l, GCB_IOVA, &x.cr, &rc);
		CHECK(cg != NULL && cg->refs == 1);
		CHECK(iau_tile_ctxgcb_get(&x.l, GCB_IOVA, &other, &rc) == NULL && rc == -EINVAL && cg->refs == 1);
		CHECK(iau_tile_ctxgcb_get(&x.l, GCB_IOVA + 4096, &other, &rc) != NULL);	/* another GCB, another map */
		CHECK(iau_tile_ctxgcb_put(&x.l, TAILQ_LAST(&x.l, iau_tile_ctxgcb_list)));
		CHECK(iau_tile_ctxgcb_put(&x.l, cg) && TAILQ_EMPTY(&x.l) && !iau_tile_ctxgcb_put(&x.l, NULL));
	}
	/* free-running stress (the TSan pass checks that every access is under the lock) */
	memset(&x, 0, sizeof(x));
	pthread_mutex_init(&x.lk, NULL);
	TAILQ_INIT(&x.l);
	x.cr.iova = 0x400000ull;
	x.cr.bytes = 1u << 20;
	for (i = 0; i < O_THREADS; i++) {
		memset(&st[i], 0, sizeof(st[i]));
		st[i].x = &x;
		st[i].seed = 77u + i;
		st[i].base = (uint16_t)(i * O_ROUTES);
		CHECK(pthread_create(&ts[i], NULL, o_stress_fn, &st[i]) == 0);
	}
	for (i = 0; i < O_THREADS; i++) {
		pthread_join(ts[i], NULL);
		total += st[i].bound;
	}
	cg = TAILQ_FIRST(&x.l);
	CHECK((total == 0) == (cg == NULL));
	if (cg != NULL) {
		CHECK(cg->refs == total && TAILQ_NEXT(cg, link) == NULL);
		for (i = 0; i < O_THREADS; i++) {
			for (j = 0; j < O_ROUTES; j++) {
				CHECK((cg->map.blk[i * O_ROUTES + j].len != 0) == (st[i].held[j] != NULL));
			}
		}
	}
	for (i = 0; i < O_THREADS; i++) {
		for (j = 0; j < O_ROUTES; j++) {
			if (st[i].held[j] != NULL) {
				CHECK(iau_tile_ctx_free(&st[i].held[j]->map, (uint16_t)(i * O_ROUTES + j)) == 0);
				iau_tile_ctxgcb_put(&x.l, st[i].held[j]);
			}
		}
	}
	CHECK(TAILQ_EMPTY(&x.l));
	pthread_mutex_destroy(&x.lk);
}

int
main(void)
{
	case_a();
	case_b();
	case_c();
	case_d();
	case_e();
	case_f();
	case_g();
	case_h();
	case_i();
	case_j();
	case_k();
	case_l();
	case_m();
	case_n();
	case_o();
	free(g_gcb);
	if (fails) {
		printf("test_vfio_user_iau_tile_bind: %d FAILURES\n", fails);
		return 1;
	}
	printf("test_vfio_user_iau_tile_bind: ALL PASS\n");
	return 0;
}
