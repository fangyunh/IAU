/* Unit test for spdk/lib/nvmf/vfio_user_iau_engine.c with a model host and a model SSD (no SPDK runtime).
 * Run: bash tests/realcore/run_c_tests.sh engine */
#include "spdk/stdinc.h"
#include "vfio_user_iau.h"
#include "vfio_user_iau_engine.h"
#include "vfio_user_iau_record.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

#define E 16		/* the default ring size */
#define MAXE 64		/* model array size; a case may use any g_ne, g_nce <= MAXE */
#define QID 3
#define NSID 7

static struct iau_desc_d g_desc[MAXE];
static uint64_t g_rec[MAXE * 4];
static struct spdk_nvme_cmd g_sq[MAXE];
static struct spdk_nvme_cpl g_cq[MAXE];
static uint32_t g_host_db, g_sink, g_sq_db, g_cq_db;
static uint32_t h_tail, h_rec_head, s_head, s_cq_tail;
static uint8_t h_rec_phase, s_cq_phase;
static uint32_t g_ne = E, g_nce = E;	/* this case's entries (descriptor = record = SSD SQ) and SSD CQ entries */
static uint32_t g_cdw0;			/* cdw0 of the CQEs the model SSD posts */
static uint32_t g_cq_overrun;		/* posts into a full SSD CQ (the engine's CQ-head doorbell lagged) */
static uint64_t g_rng = 88172645463325252ULL;

static uint64_t xr(void) { g_rng ^= g_rng << 13; g_rng ^= g_rng >> 7; g_rng ^= g_rng << 17; return g_rng; }

static void
reset_sz(uint32_t ne, uint32_t nce)
{
	memset(g_desc, 0, sizeof(g_desc));
	memset(g_rec, 0, sizeof(g_rec));
	memset(g_sq, 0, sizeof(g_sq));
	memset(g_cq, 0, sizeof(g_cq));
	g_host_db = g_sink = g_sq_db = g_cq_db = 0;
	h_tail = h_rec_head = s_head = s_cq_tail = 0;
	h_rec_phase = s_cq_phase = 1;
	g_ne = ne;
	g_nce = nce;
	g_cdw0 = 0;
	g_cq_overrun = 0;
}

static void reset(void) { reset_sz(E, E); }

static struct iau_eng_q_cfg
cfg(uint32_t credits)
{
	struct iau_eng_q_cfg c;

	memset(&c, 0, sizeof(c));
	c.qid = QID; c.entries = g_ne; c.nsid = NSID; c.credits = credits;
	c.desc_ring = g_desc; c.rec_ring = g_rec; c.host_db = &g_host_db; c.host_cq_sink = &g_sink;
	c.ssd_sq = g_sq; c.ssd_cq = g_cq; c.sq_entries = g_ne; c.cq_entries = g_nce;
	c.ssd_sq_db = &g_sq_db; c.ssd_cq_db = &g_cq_db;
	return c;
}

/* host: one LOCKED 40 B descriptor (w0 = opc|flags|cid|nlb|control, w1 = slba, w3 = cb_arg, w4 = cb_fn) */
static void
host_put(uint8_t opc, uint16_t cid, uint64_t slba, uint16_t nlb, uint64_t cb_arg, uint64_t cb_fn)
{
	struct iau_desc_d *d = &g_desc[h_tail];

	d->w0 = ((uint64_t)opc << 56) | ((uint64_t)cid << 32) | ((uint64_t)nlb << 16);
	d->w1 = slba;
	d->w2 = 0;
	d->w3 = cb_arg;
	d->w4 = cb_fn;
	h_tail = (h_tail + 1) % g_ne;
}

static void host_ring(void) { g_host_db = h_tail; }

static int
host_take(uint64_t w[4])
{
	uint64_t *r = &g_rec[h_rec_head * 4];

	if (((r[3] >> 48) & 1) != h_rec_phase) {
		return 0;
	}
	memcpy(w, r, 32);
	if (++h_rec_head == g_ne) {
		h_rec_head = 0;
		h_rec_phase ^= 1;
	}
	return 1;
}

/* SSD: fetch every SQE up to its doorbell */
static uint32_t
ssd_fetch(uint16_t *cids)
{
	uint32_t k = 0;

	while (s_head != g_sq_db) {
		cids[k++] = g_sq[s_head].cid;
		s_head = (s_head + 1) % g_ne;
	}
	return k;
}

/* SSD: one CQE, fields then status with the phase (post_completion()); sqhd as given; every status bit
 * but the phase as given (st.p is overwritten); cdw0 = g_cdw0 */
static void
ssd_post_st(uint16_t cid, uint16_t sqhd, struct spdk_nvme_status st)
{
	struct spdk_nvme_cpl *c = &g_cq[s_cq_tail];

	if ((s_cq_tail + 1) % g_nce == g_cq_db) {
		g_cq_overrun++;
	}
	c->cdw0 = g_cdw0;
	c->sqhd = sqhd;
	c->sqid = QID;
	c->cid = cid;
	st.p = s_cq_phase;
	c->status = st;
	if (++s_cq_tail == g_nce) {
		s_cq_tail = 0;
		s_cq_phase ^= 1;
	}
}

static struct spdk_nvme_status
mkst(uint8_t sct, uint8_t sc, uint8_t crd, uint8_t m, uint8_t dnr)
{
	struct spdk_nvme_status st;

	memset(&st, 0, sizeof(st));
	st.sct = sct;
	st.sc = sc;
	st.crd = crd;
	st.m = m;
	st.dnr = dnr;
	return st;
}

static uint16_t
st_raw(struct spdk_nvme_status st)
{
	uint16_t raw;

	memcpy(&raw, &st, sizeof(raw));
	return raw;
}

static void
ssd_post_sqhd(uint16_t cid, uint16_t sqhd, uint8_t sct, uint8_t sc, uint8_t dnr)
{
	ssd_post_st(cid, sqhd, mkst(sct, sc, 0, 0, dnr));
}

static void ssd_post(uint16_t cid, uint8_t sct, uint8_t sc, uint8_t dnr) { ssd_post_sqhd(cid, (uint16_t)s_head, sct, sc, dnr); }

/* (d) nio IOs over many laps of every ring at sizes (ne, nce), the host keeping up to `credits` in
 * flight and the SSD completing in random order: exactly one record per IO with its own cb_fn/cb_arg
 * and host cid; the CQ never overruns; the engine ends idle with every counter balanced */
static void
run_random(uint32_t ne, uint32_t nce, uint32_t credits, uint32_t nio)
{
	static uint8_t seen[4000];
	static uint16_t hcid_of[4000];
	uint16_t hfree[MAXE], pend[MAXE];
	uint32_t nhf = credits, submitted = 0, done = 0, npend = 0, inflight = 0, k, r, iter = 0;
	int fails0 = fails;
	struct iau_eng_q q;
	struct iau_eng_q_cfg c;
	uint64_t w[4];

	reset_sz(ne, nce);
	c = cfg(credits); CHECK(iau_eng_q_init(&q, &c) == 0);
	memset(seen, 0, sizeof(seen));
	for (k = 0; k < credits; k++) {
		hfree[k] = (uint16_t)k;
	}
	while (done < nio && iter++ < 200000) {	/* a lost record fails instead of hanging */
		while (inflight < credits && submitted < nio) {
			uint16_t hc = hfree[--nhf];

			hcid_of[submitted] = hc;
			host_put((submitted & 1) ? SPDK_NVME_OPC_WRITE : SPDK_NVME_OPC_READ, hc,
				 (uint64_t)submitted * 8, 0, submitted, 0xF00 + (submitted & 7));
			submitted++;
			inflight++;
		}
		host_ring();
		iau_eng_q_poll(&q);
		npend += ssd_fetch(pend + npend);
		r = npend ? (uint32_t)(xr() % (npend + 1)) : 0;
		if (submitted == nio && r == 0) {
			r = npend;
		}
		while (r-- > 0) {
			uint32_t j = (uint32_t)(xr() % npend);

			ssd_post(pend[j], 0, 0, 0);
			pend[j] = pend[--npend];
		}
		iau_eng_q_poll(&q);
		while (host_take(w)) {
			uint64_t arg = w[1];

			if (arg >= submitted || seen[arg]) {
				CHECK(0);
				break;
			}
			seen[arg] = 1;
			CHECK(w[0] == 0xF00 + (arg & 7));
			CHECK(((w[3] >> 32) & 0xFFFF) == hcid_of[arg]);
			hfree[nhf++] = hcid_of[arg];
			inflight--;
			done++;
		}
	}
	CHECK(iter < 200000 && done == nio && npend == 0 && inflight == 0);
	CHECK(q.desc_fetched == nio && q.sqes_written == nio && q.cqes_consumed == nio && q.records_emitted == nio);
	CHECK(iau_eng_q_inflight(&q) == 0 && q.bad_cid == 0 && q.sq_full_stalls == 0 && q.credit_stalls == 0);
	CHECK(iau_eng_q_foreign_db(&q) == 0 && q.err_records == 0 && q.bad_sqhd == 0 && q.bad_db == 0);
	CHECK(g_cq_overrun == 0 && g_cq_db == q.cq_head && g_sq_db == q.sq_tail);
	if (fails != fails0) {
		printf("  ... in run_random(entries=%u, cq_entries=%u, credits=%u, nio=%u)\n", ne, nce, credits, nio);
	}
	iau_eng_q_fini(&q);
}

/* (h) the SSD's status for the attempt-th (1-based) execution of IO io: */
#define RETRY_COUNT 2	/* the model host's retry budget (transport_retry_count) */
static struct spdk_nvme_status
h_status(uint32_t io, uint32_t attempt)
{
	switch (io % 8) {
	case 1:		/* one retryable error, then success */
		return attempt == 1 ? mkst(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, 1, 0, 0) :
		       mkst(0, 0, 0, 0, 0);
	case 5:		/* same, with M set */
		return attempt == 1 ? mkst(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, 0, 1, 0) :
		       mkst(0, 0, 0, 0, 0);
	case 2:		/* two retryable errors (the whole budget), then success */
		return attempt <= 2 ? mkst(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, 2, 0, 0) :
		       mkst(0, 0, 0, 0, 0);
	case 3:		/* DNR = 1: delivered at once */
		return mkst(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_LBA_OUT_OF_RANGE, 0, 0, 1);
	case 7:		/* retryable forever: delivered once the budget is spent */
		return mkst(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, 3, 0, 0);
	default:
		return mkst(0, 0, 0, 0, 0);
	}
}

/* (k) a real race between a requester's abandon and the engine thread's take (P3.9 handshake). Per
 * round the requester arms a request, posts it to a mailbox the model engine thread drains (the SPDK
 * message) and abandons it after a random number of checks; the engine takes it after a random delay.
 * Exactly one side owns the request in every round: the engine wrote the payload iff the requester saw
 * DONE, and it disposed of the request iff the requester abandoned it. Returns the bad rounds. */
struct hs_req {
	uint32_t hs;
	uint32_t payload;	/* written by the engine only once it has taken the request */
	uint32_t disposed;	/* set by the engine only when its take failed */
};
static struct hs_req *g_mbox;
static int g_hs_stop;
static uint32_t g_hs_delay_mod = 256;	/* engine delay before its take: 0..mod-1 spins */

static void *
hs_engine(void *arg)
{
	uint64_t r = 0x9E3779B97F4A7C15ULL;

	(void)arg;
	while (!__atomic_load_n(&g_hs_stop, __ATOMIC_ACQUIRE)) {
		struct hs_req *m = __atomic_exchange_n(&g_mbox, NULL, __ATOMIC_ACQ_REL);
		uint32_t spin;

		if (m == NULL) {
			continue;
		}
		r ^= r << 13;
		r ^= r >> 7;
		r ^= r << 17;
		for (spin = (uint32_t)(r % g_hs_delay_mod); spin != 0; spin--) {
			__asm__ volatile("" ::: "memory");
		}
		if (iau_eng_hs_take(&m->hs)) {
			m->payload = 1;
			iau_eng_hs_done(&m->hs);
		} else {
			__atomic_store_n(&m->disposed, 1, __ATOMIC_RELEASE);
		}
	}
	return NULL;
}

/* (l) the per-poll budget (P3.9 review m6): two queues of BQ entries with their own model host and SSD.
 * bq_submit() puts n READ descriptors (host cid = cb_arg = the ring index) and rings DESC_TAIL;
 * bq_complete_all() fetches every SQE up to the SSD doorbell and completes each in order. */
#define BQ 256
struct bq {
	struct iau_desc_d desc[BQ];
	uint64_t rec[BQ * 4];
	struct spdk_nvme_cmd sq[BQ];
	struct spdk_nvme_cpl cq[BQ];
	uint32_t host_db, sink, sq_db, cq_db;
	uint32_t h_tail, s_head, s_cq_tail;
	uint8_t s_cq_phase;
	struct iau_eng_q q;
};
static struct bq g_bq[2];

static int
bq_init(struct bq *m, uint16_t qid)
{
	struct iau_eng_q_cfg c;

	memset(m, 0, sizeof(*m));
	m->s_cq_phase = 1;
	memset(&c, 0, sizeof(c));
	c.qid = qid; c.entries = BQ; c.sq_entries = BQ; c.cq_entries = BQ; c.credits = BQ - 1; c.nsid = NSID;
	c.desc_ring = m->desc; c.rec_ring = m->rec; c.host_db = &m->host_db; c.host_cq_sink = &m->sink;
	c.ssd_sq = m->sq; c.ssd_cq = m->cq; c.ssd_sq_db = &m->sq_db; c.ssd_cq_db = &m->cq_db;
	return iau_eng_q_init(&m->q, &c);
}

static void
bq_submit(struct bq *m, uint32_t n)
{
	while (n-- > 0) {
		struct iau_desc_d *d = &m->desc[m->h_tail];

		d->w0 = ((uint64_t)SPDK_NVME_OPC_READ << 56) | ((uint64_t)m->h_tail << 32);
		d->w1 = m->h_tail;
		d->w2 = 0;
		d->w3 = m->h_tail;
		d->w4 = 0xF0;
		m->h_tail = (m->h_tail + 1) % BQ;
	}
	m->host_db = m->h_tail;
}

static void
bq_complete_all(struct bq *m)
{
	while (m->s_head != m->sq_db) {
		struct spdk_nvme_cpl *c = &m->cq[m->s_cq_tail];
		struct spdk_nvme_status st;
		uint16_t cid = m->sq[m->s_head].cid;

		m->s_head = (m->s_head + 1) % BQ;
		c->cdw0 = 0;
		c->sqhd = (uint16_t)m->s_head;
		c->sqid = 1;
		c->cid = cid;
		memset(&st, 0, sizeof(st));
		st.p = m->s_cq_phase;
		c->status = st;
		if (++m->s_cq_tail == BQ) {
			m->s_cq_tail = 0;
			m->s_cq_phase ^= 1;
		}
	}
}

static uint64_t
hs_now_ns(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static uint32_t
hs_race(uint32_t rounds, uint32_t delay_mod, uint32_t near)
{
	struct hs_req *reqs = calloc(rounds, sizeof(*reqs));
	uint32_t i, done = 0, abandoned = 0, bad = 0;
	pthread_t t;

	g_hs_delay_mod = delay_mod;
	__atomic_store_n(&g_hs_stop, 0, __ATOMIC_RELEASE);
	if (reqs == NULL || pthread_create(&t, NULL, hs_engine, NULL) != 0) {
		free(reqs);
		return rounds;
	}
	for (i = 0; i < rounds && bad == 0; i++) {
		struct hs_req *m = &reqs[i];
		uint64_t x = xr(), t_end = hs_now_ns() + 1000000000ULL;	/* a broken handshake fails, not hangs */
		uint32_t k, limit = (x & 1) ? (uint32_t)((x >> 1) % near) : 2000 + (uint32_t)((x >> 1) % 4000);
		int rc = 0;

		iau_eng_hs_arm(&m->hs);
		__atomic_store_n(&g_mbox, m, __ATOMIC_RELEASE);
		for (k = 0; rc == 0; k++) {
			rc = iau_eng_hs_check(&m->hs, k >= limit);
			if (rc == 0 && (k & 1023) == 1023 && hs_now_ns() > t_end) {
				break;
			}
		}
		if (rc == 1) {
			done++;
			bad += m->payload != 1 || __atomic_load_n(&m->disposed, __ATOMIC_ACQUIRE) != 0;
		} else if (rc == -ETIMEDOUT) {
			abandoned++;
			/* test only: the engine owns m now and must dispose of it without taking it */
			while (!__atomic_load_n(&m->disposed, __ATOMIC_ACQUIRE) && hs_now_ns() < t_end) {
			}
			bad += !__atomic_load_n(&m->disposed, __ATOMIC_ACQUIRE) || m->payload != 0;
		} else {
			bad++;	/* neither DONE nor abandoned within 1 s */
		}
	}
	/* a bad round can leave the engine owning m: stop it before freeing reqs */
	__atomic_store_n(&g_hs_stop, 1, __ATOMIC_RELEASE);
	pthread_join(t, NULL);
	printf("hs_race rounds=%u delay_mod=%u near=%u done=%u abandoned=%u bad=%u\n", rounds, delay_mod, near, done,
	       abandoned, bad);
	free(reqs);
	/* both outcomes must have happened, else the race was not exercised */
	return bad + (done == 0) + (abandoned == 0);
}

int
main(void)
{
	struct iau_eng_q q;
	struct iau_eng_q_cfg c;
	uint16_t cids[MAXE];
	uint64_t w[4];

	/* (a) registration refuses a misconfiguration (the tile's QCFG check) */
	reset();
	c = cfg(E - 1); CHECK(iau_eng_q_init(&q, &c) == 0);
	CHECK(q.n_free == E && iau_eng_q_inflight(&q) == 0 && q.free_floor == 1);
	iau_eng_q_fini(&q);
	c = cfg(E); CHECK(iau_eng_q_init(&q, &c) == -EINVAL);		/* credits > SQ capacity */
	c = cfg(0); CHECK(iau_eng_q_init(&q, &c) == -EINVAL);
	c = cfg(4); c.entries = 1; c.sq_entries = 1; CHECK(iau_eng_q_init(&q, &c) == -EINVAL);
	c = cfg(4); c.sq_entries = E / 2; CHECK(iau_eng_q_init(&q, &c) == -EINVAL);
	c = cfg(4); c.cq_entries = 4; CHECK(iau_eng_q_init(&q, &c) == -EINVAL);	/* credits > CQ capacity */
	c = cfg(4); c.cq_entries = 5; CHECK(iau_eng_q_init(&q, &c) == 0);		/* credits == CQ capacity */
	iau_eng_q_fini(&q);
	c = cfg(4); c.cq_entries = 1; CHECK(iau_eng_q_init(&q, &c) == -EINVAL);
	c = cfg(4); c.nsid = 0; CHECK(iau_eng_q_init(&q, &c) == -EINVAL);
	c = cfg(4); c.ssd_cq_db = NULL; CHECK(iau_eng_q_init(&q, &c) == -EINVAL);
	c = cfg(4); c.qid = 0; CHECK(iau_eng_q_init(&q, &c) == -EINVAL);		/* the admin queue */
	c = cfg(4); c.qid = IAU_MAX_QID; CHECK(iau_eng_q_init(&q, &c) == -EINVAL);	/* past the QCFG page */
	c = cfg(4); c.qid = IAU_MAX_QID - 1; CHECK(iau_eng_q_init(&q, &c) == 0);
	iau_eng_q_fini(&q);
	/* entries cap 65535: tag 0xFFFF is never handed out (the rings are not touched by init) */
	c = cfg(4); c.entries = c.sq_entries = 65536; CHECK(iau_eng_q_init(&q, &c) == -EINVAL);
	c = cfg(4); c.entries = c.sq_entries = 65537; CHECK(iau_eng_q_init(&q, &c) == -EINVAL);
	c = cfg(4); c.entries = c.sq_entries = IAU_ENG_MAX_ENTRIES; c.credits = IAU_ENG_MAX_ENTRIES - 1;
	c.cq_entries = IAU_ENG_MAX_ENTRIES;
	CHECK(iau_eng_q_init(&q, &c) == 0 && q.n_free == 65535 && q.free_floor == 1);
	iau_eng_q_fini(&q);
	CHECK(iau_eng_q_init(&q, NULL) == -EINVAL);

	/* (b) one read end to end: the SQE is the decoded descriptor with the slot tag and the QCFG nsid,
	 * the record carries the host's cb_fn/cb_arg/cid, one SQ doorbell and one CQ-head doorbell */
	reset();
	c = cfg(E - 1); CHECK(iau_eng_q_init(&q, &c) == 0);
	CHECK(iau_eng_q_poll(&q) == 0);
	host_put(SPDK_NVME_OPC_READ, 7, 0x1122334455ULL, 7, 0xA1, 0xF1);
	host_ring();
	CHECK(iau_eng_q_poll(&q) == 1);
	CHECK(g_sq_db == 1 && q.desc_fetched == 1 && q.sqes_written == 1 && q.ssd_db_writes == 1);
	{
		struct spdk_nvme_cmd want;
		uint64_t fn, arg;

		iau_decode_desc(&g_desc[0], &want, &fn, &arg);
		want.cid = 0;
		want.nsid = NSID;
		CHECK(memcmp(&g_sq[0], &want, sizeof(want)) == 0);
		CHECK(g_sq[0].opc == SPDK_NVME_OPC_READ && g_sq[0].cdw10 == 0x22334455u && g_sq[0].cdw11 == 0x11u);
		CHECK((g_sq[0].cdw12 & 0xFFFFu) == 7 && g_sq[0].nsid == NSID);
	}
	CHECK(ssd_fetch(cids) == 1 && cids[0] == 0);
	CHECK(iau_eng_q_poll(&q) == 0 && host_take(w) == 0);
	ssd_post(cids[0], 0, 0, 0);
	CHECK(iau_eng_q_poll(&q) == 1 && g_cq_db == 1 && q.cq_db_writes == 1);
	CHECK(host_take(w) == 1);
	CHECK(w[0] == 0xF1 && w[1] == 0xA1 && w[2] == 0);
	CHECK(((w[3] >> 32) & 0xFFFF) == 7 && ((w[3] >> 16) & 0xFFFF) == QID && (w[3] & 0xFFFF) == 1);
	CHECK(((w[3] >> 48) & 1) == 1);
	CHECK(iau_eng_q_inflight(&q) == 0 && q.records_emitted == 1 && q.bad_cid == 0 && iau_eng_q_foreign_db(&q) == 0);
	CHECK(q.err_records == 0 && q.bad_sqhd == 0);
	iau_eng_q_fini(&q);

	/* (c) record bytes == the in-target engine's (I1) for the same IO, success and an error status;
	 * DNR, CRD and M pass through; the CQE's cdw0 reaches w2 */
	{
		static uint64_t page[512];
		static struct iau_desc_d ld[E];
		static uint64_t lr[E * 4];
		struct iau_ctx ctx;
		struct spdk_nvme_cmd lc;
		uint64_t fn, arg;
		int k;

		unsetenv("IAU_UNCORE_MODE");
		unsetenv("IAU_CQ_BATCH_N");
		unsetenv("IAU_CQ_BATCH_T_NS");
		for (k = 0; k < 2; k++) {
			uint8_t sc = k == 0 ? SPDK_NVME_SC_SUCCESS : SPDK_NVME_SC_LBA_OUT_OF_RANGE;

			reset();
			memset(lr, 0, sizeof(lr));
			c = cfg(E - 1); CHECK(iau_eng_q_init(&q, &c) == 0);
			host_put(SPDK_NVME_OPC_READ, 9, 42, 0, 0xB2, 0xF2);
			ld[0] = g_desc[0];
			CHECK(iau_ctx_init(&ctx, page, 1000000000ULL) == 0);
			CHECK(iau_sq_attach(&ctx, QID, E, ld, lr) == 0);
			iau_fetch_one(&ctx, QID, &lc, &fn, &arg);
			iau_complete_words(&ctx, QID, fn, arg, 0,
					   iau_cpl_hi_word((uint16_t)ctx.sq[QID].dev_tail, QID, lc.cid, SPDK_NVME_SCT_GENERIC, sc), 0);
			host_ring();
			iau_eng_q_poll(&q);
			CHECK(ssd_fetch(cids) == 1);
			ssd_post(cids[0], SPDK_NVME_SCT_GENERIC, sc, 0);
			CHECK(iau_eng_q_poll(&q) == 1);
			CHECK(memcmp(lr, g_rec, 32) == 0);
			CHECK(q.err_records == (uint64_t)k);
			iau_ctx_fini(&ctx);
			iau_eng_q_fini(&q);
		}
		reset();
		c = cfg(E - 1); CHECK(iau_eng_q_init(&q, &c) == 0);
		host_put(SPDK_NVME_OPC_READ, 4, 0, 0, 0xC3, 0xF3);
		host_ring();
		iau_eng_q_poll(&q);
		CHECK(ssd_fetch(cids) == 1);
		ssd_post(cids[0], SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_LBA_OUT_OF_RANGE, 1);
		iau_eng_q_poll(&q);
		CHECK(host_take(w) == 1);
		CHECK(((w[3] >> 63) & 1) == 1 && ((w[3] >> 49) & 0xFF) == SPDK_NVME_SC_LBA_OUT_OF_RANGE);
		/* every status bit above the phase as the SSD posted it: CRD [61:60], M [62], DNR [63], SCT, SC */
		{
			struct spdk_nvme_status st = mkst(SPDK_NVME_SCT_PATH, SPDK_NVME_SC_INTERNAL_PATH_ERROR, 2, 1, 0);

			host_put(SPDK_NVME_OPC_WRITE, 5, 0, 0, 0xC4, 0xF4);
			host_ring();
			iau_eng_q_poll(&q);
			CHECK(ssd_fetch(cids) == 1);
			ssd_post_st(cids[0], (uint16_t)s_head, st);
			iau_eng_q_poll(&q);
			CHECK(host_take(w) == 1);
			CHECK((uint16_t)(w[3] >> 48) >> 1 == st_raw(st) >> 1);
			CHECK(((w[3] >> 60) & 3) == 2 && ((w[3] >> 62) & 1) == 1 && ((w[3] >> 63) & 1) == 0);
			CHECK(((w[3] >> 57) & 7) == SPDK_NVME_SCT_PATH && ((w[3] >> 32) & 0xFFFF) == 5);
			CHECK(q.err_records == 2 && q.records_emitted == 2);
		}
		/* cdw0 (cpl bytes [0:4)) is the record's w2 low half; bytes [4:8) are reserved (0) */
		host_put(SPDK_NVME_OPC_READ, 6, 0, 0, 0xC5, 0xF5);
		host_ring();
		iau_eng_q_poll(&q);
		CHECK(ssd_fetch(cids) == 1);
		g_cdw0 = 0xDEADBEEFu;
		ssd_post(cids[0], 0, 0, 0);
		iau_eng_q_poll(&q);
		CHECK(host_take(w) == 1 && w[1] == 0xC5 && w[2] == 0xDEADBEEFull);
		iau_eng_q_fini(&q);
	}

	/* (d) random completion order over many laps of every ring, at sizes that are not powers of two and
	 * with cq_entries != entries (smaller, larger, 2 x) */
	run_random(E, E, E - 1, 4000);
	run_random(13, 13, 12, 3000);
	run_random(13, 17, 12, 3000);
	run_random(13, 26, 12, 3000);		/* cq_entries = 2 x entries */
	run_random(13, 7, 6, 3000);		/* CQ smaller than the rings: credits bound by the CQ */
	run_random(E, 2 * E, E - 1, 3000);
	run_random(11, 11, 3, 2000);		/* few credits: the free FIFO laps with most tags idle */

	/* (e) a CQE for no command in flight (stray or duplicate) is counted, never turned into a record */
	reset();
	c = cfg(E - 1); CHECK(iau_eng_q_init(&q, &c) == 0);
	ssd_post(5, 0, 0, 0);
	CHECK(iau_eng_q_poll(&q) == 1 && q.bad_cid == 1 && q.records_emitted == 0 && g_cq_db == 1 && host_take(w) == 0);
	/* a tag past the pool (cid = entries, and 0xFFFF): bad_cid, and no slot read out of bounds (ASan) */
	ssd_post(E, 0, 0, 0);
	ssd_post(0xFFFF, 0, 0, 0);
	CHECK(iau_eng_q_poll(&q) == 2 && q.bad_cid == 3 && q.records_emitted == 0 && host_take(w) == 0);
	iau_eng_q_fini(&q);
	/* ... a duplicate CQE for a command already completed (its slot was freed) */
	reset();
	c = cfg(E - 1); CHECK(iau_eng_q_init(&q, &c) == 0);
	host_put(SPDK_NVME_OPC_READ, 2, 0, 0, 0xD1, 0xF1);
	host_ring();
	iau_eng_q_poll(&q);
	CHECK(ssd_fetch(cids) == 1);
	ssd_post(cids[0], 0, 0, 0);
	ssd_post(cids[0], 0, 0, 0);
	CHECK(iau_eng_q_poll(&q) == 2 && q.records_emitted == 1 && q.bad_cid == 1 && q.cqes_consumed == 2);
	CHECK(host_take(w) == 1 && w[1] == 0xD1 && host_take(w) == 0 && iau_eng_q_inflight(&q) == 0);
	iau_eng_q_fini(&q);
	/* ... and a LATE duplicate (FIFO reuse distance): serial IOs get tags 0, 1, 2, ...; a duplicate of
	 * IO 0's CQE that arrives after E - 2 further completions, while IO E - 1 is in flight, and again
	 * after E - 1 further completions, is still caught (tag 0 is not reused before the E-th allocation after its free).
	 * A LIFO pool would have handed tag 0 to IO 1 and turned the duplicate into IO E - 1's record. */
	{
		uint32_t k;

		reset();
		c = cfg(E - 1); CHECK(iau_eng_q_init(&q, &c) == 0);
		for (k = 0; k < E; k++) {
			host_put(SPDK_NVME_OPC_READ, 1, k, 0, 0x100 + k, 0xF1);
			host_ring();
			iau_eng_q_poll(&q);
			CHECK(ssd_fetch(cids) == 1 && cids[0] == k);
			if (k == E - 1) {
				ssd_post(0, 0, 0, 0);	/* duplicate of IO 0's CQE, IO E - 1 in flight */
				CHECK(iau_eng_q_poll(&q) == 1 && q.bad_cid == 1 && host_take(w) == 0);
			}
			ssd_post(cids[0], 0, 0, 0);
			iau_eng_q_poll(&q);
			CHECK(host_take(w) == 1 && w[1] == 0x100 + k && host_take(w) == 0);
		}
		ssd_post(0, 0, 0, 0);			/* again, E - 1 completions after IO 0, none in flight */
		CHECK(iau_eng_q_poll(&q) == 1 && q.bad_cid == 2 && host_take(w) == 0);
		host_put(SPDK_NVME_OPC_READ, 1, 99, 0, 0x199, 0xF1);	/* the E-th allocation after its free reuses tag 0 */
		host_ring();
		iau_eng_q_poll(&q);
		CHECK(ssd_fetch(cids) == 1 && cids[0] == 0);
		CHECK(q.records_emitted == E && q.cqes_consumed == E + 2 && iau_eng_q_inflight(&q) == 1);
		iau_eng_q_fini(&q);
	}

	/* (f) an SSD that reports a stale SQHD: the engine stops at a full SQ instead of overwriting
	 * unconsumed SQEs, and resumes when a CQE moves SQHD; a CQE with sqhd >= sq_entries is counted
	 * (bad_sqhd) and does not disable the guard */
	{
		uint32_t k;

		reset();
		c = cfg(E - 1); CHECK(iau_eng_q_init(&q, &c) == 0);
		for (k = 0; k < E - 1; k++) {
			host_put(SPDK_NVME_OPC_READ, (uint16_t)k, k, 0, k, 0xF0);
		}
		host_ring();
		CHECK(iau_eng_q_poll(&q) == E - 1 && g_sq_db == E - 1);
		CHECK(ssd_fetch(cids) == E - 1);
		for (k = 0; k < 4; k++) {
			ssd_post_sqhd(cids[k], 0, 0, 0, 0);
		}
		ssd_post_sqhd(cids[4], E, 0, 0, 0);		/* out of range */
		ssd_post_sqhd(cids[5], 0xFFFF, 0, 0, 0);	/* out of range */
		CHECK(iau_eng_q_poll(&q) == 6 && q.bad_sqhd == 2 && q.records_emitted == 6);
		for (k = 0; k < 6; k++) {
			CHECK(host_take(w) == 1);
		}
		for (k = 0; k < 4; k++) {
			host_put(SPDK_NVME_OPC_READ, (uint16_t)k, 100 + k, 0, 100 + k, 0xF0);
		}
		host_ring();
		CHECK(iau_eng_q_poll(&q) == 0 && q.sq_full_stalls == 1 && g_sq_db == E - 1);
		ssd_post_sqhd(cids[6], E - 1, 0, 0, 0);
		CHECK(iau_eng_q_poll(&q) == 1 + 4 && g_sq_db == (E - 1 + 4) % E);
		CHECK(q.bad_sqhd == 2 && q.sq_full_stalls == 1);
		iau_eng_q_fini(&q);
	}

	/* (f2) the record's sqhd field is the engine's descriptor consumer index (as I1), not the SSD's SQHD:
	 * an SSD whose SQHD lags */
	reset();
	c = cfg(E - 1); CHECK(iau_eng_q_init(&q, &c) == 0);
	{
		uint32_t k;

		for (k = 0; k < 5; k++) {
			host_put(SPDK_NVME_OPC_READ, (uint16_t)(20 + k), k, 0, k, 0xF0);
		}
		host_ring();
		CHECK(iau_eng_q_poll(&q) == 5 && ssd_fetch(cids) == 5);
		ssd_post_sqhd(cids[2], 1, 0, 0, 0);
		CHECK(iau_eng_q_poll(&q) == 1 && host_take(w) == 1);
		CHECK((w[3] & 0xFFFF) == 5 && ((w[3] >> 32) & 0xFFFF) == 22 && q.sq_head_seen == 1);
	}
	iau_eng_q_fini(&q);

	/* (g) a bad host doorbell is counted per poll that reads it and ignored; foreign doorbell writes are
	 * detected */
	reset();
	c = cfg(E - 1); CHECK(iau_eng_q_init(&q, &c) == 0);
	g_host_db = E;
	CHECK(iau_eng_q_poll(&q) == 0 && q.bad_db == 1 && q.sqes_written == 0 && g_sq_db == 0);
	CHECK(iau_eng_q_poll(&q) == 0 && q.bad_db == 2);
	g_host_db = 0;
	CHECK(iau_eng_q_poll(&q) == 0 && q.bad_db == 2);
	CHECK(iau_eng_q_foreign_db(&q) == 0);
	g_sink = 3;
	CHECK(iau_eng_q_foreign_db(&q) == 1);
	g_sink = 0;
	g_sq_db = 9;
	CHECK(iau_eng_q_foreign_db(&q) == 1);
	g_sq_db = 0;
	iau_eng_q_fini(&q);

	/* (h) P2.1 retry through the engine. The SSD fails some commands with a retryable status (NAMESPACE
	 * NOT READY, DNR = 0); the model host (nvme_pcie_md_complete_checked()) consumes the error record and
	 * re-issues the SAME 40 B descriptor on the SAME host cid (nvme_pcie_md_reissue()) while retries <
	 * RETRY_COUNT, and delivers everything else. The engine sees a re-issue as a new descriptor (a new
	 * fetch, SQE, CQE and record), so: per host IO exactly one delivered (final) record, success where
	 * the budget allowed; every record carries the host cid, cb_fn/cb_arg and the SSD's status bits;
	 * desc_fetched == sqes_written == cqes_consumed == records_emitted == IOs + re-issues; the host
	 * consumed every record (error records too, as its pcie_stats completions counts them); the STATS
	 * line reports reissues=0 and err_records = the error records. */
	{
#define NIO 160
		static struct iau_desc_d orig[NIO];
		static uint32_t attempts[NIO], retries[NIO], finals[NIO], posted[NIO];
		static uint16_t final_st[NIO], hcid_of[NIO];
		uint16_t hfree[E], pend[E];
		uint32_t pend_io[E];
		uint32_t nhf = E - 1, submitted = 0, done = 0, npend = 0, inflight = 0, k, r, iter = 0;
		uint64_t taken = 0, reissued = 0, errs = 0;
		char line[IAU_ENG_LINE_MAX], want[64];

		reset();
		memset(attempts, 0, sizeof(attempts));
		memset(retries, 0, sizeof(retries));
		memset(finals, 0, sizeof(finals));
		c = cfg(E - 1); CHECK(iau_eng_q_init(&q, &c) == 0);
		for (k = 0; k < E - 1; k++) {
			hfree[k] = (uint16_t)k;
		}
		while (done < NIO && iter++ < 100000) {
			while (inflight < E - 1 && submitted < NIO) {
				uint16_t hc = hfree[--nhf];

				hcid_of[submitted] = hc;
				/* slba = the IO index, so the model SSD knows which IO an SQE is */
				host_put(SPDK_NVME_OPC_READ, hc, submitted, 0, submitted, 0xE00 + (submitted & 7));
				orig[submitted] = g_desc[(h_tail + E - 1) % E];
				submitted++;
				inflight++;
			}
			host_ring();
			iau_eng_q_poll(&q);
			while (s_head != g_sq_db) {
				pend[npend] = g_sq[s_head].cid;
				pend_io[npend++] = g_sq[s_head].cdw10;
				s_head = (s_head + 1) % E;
			}
			r = npend ? (uint32_t)(xr() % (npend + 1)) : 0;
			if (submitted == NIO && r == 0) {
				r = npend;
			}
			while (r-- > 0) {
				uint32_t j = (uint32_t)(xr() % npend), io = pend_io[j];
				struct spdk_nvme_status st = h_status(io, ++attempts[io]);

				posted[io] = st_raw(st);
				errs += (st.sc != 0 || st.sct != 0);
				ssd_post_st(pend[j], (uint16_t)s_head, st);
				pend[j] = pend[npend - 1];
				pend_io[j] = pend_io[--npend];
			}
			iau_eng_q_poll(&q);
			while (host_take(w)) {
				uint64_t io = w[1];
				uint16_t raw = (uint16_t)(w[3] >> 48);
				uint8_t sc = (raw >> 1) & 0xFF, sct = (raw >> 9) & 7, dnr = (raw >> 15) & 1;

				taken++;
				if (io >= submitted || finals[io] != 0) {
					CHECK(0);	/* a record for an IO already delivered: duplicate or stray */
					break;
				}
				CHECK(w[0] == 0xE00 + (io & 7));
				CHECK(((w[3] >> 32) & 0xFFFF) == hcid_of[io]);	/* the re-issue kept the host cid */
				CHECK(raw >> 1 == posted[io] >> 1);			/* SSD status bits pass through */
				if (sct == SPDK_NVME_SCT_GENERIC && sc == SPDK_NVME_SC_NAMESPACE_NOT_READY && dnr == 0 &&
				    retries[io] < RETRY_COUNT) {
					/* nvme_pcie_md_reissue(): the same descriptor at the host's tail, no callback */
					retries[io]++;
					reissued++;
					g_desc[h_tail] = orig[io];
					h_tail = (h_tail + 1) % E;
					continue;
				}
				finals[io]++;
				final_st[io] = raw >> 1;
				hfree[nhf++] = hcid_of[io];
				inflight--;
				done++;
			}
		}
		CHECK(iter < 100000 && done == NIO && npend == 0 && inflight == 0);
		for (k = 0; k < NIO; k++) {
			/* attempts at the SSD, host re-issues, delivered status a success */
			uint32_t want_attempts = 1, want_retries = 0, want_ok = 1;

			switch (k % 8) {
			case 1: case 5: want_attempts = 2; want_retries = 1; break;
			case 2: want_attempts = 3; want_retries = 2; break;
			case 3: want_ok = 0; break;
			case 7: want_attempts = RETRY_COUNT + 1; want_retries = RETRY_COUNT; want_ok = 0; break;
			}
			CHECK(finals[k] == 1);
			CHECK(attempts[k] == want_attempts && retries[k] == want_retries);
			CHECK(want_ok ? final_st[k] == 0 : final_st[k] != 0);
			if (k % 8 == 3) {
				CHECK(((final_st[k] >> 14) & 1) == 1);	/* DNR = 1 delivered */
			}
		}
		CHECK(reissued == (uint64_t)(NIO / 8) * (1 + 1 + 2 + RETRY_COUNT));
		CHECK(q.desc_fetched == NIO + reissued && q.sqes_written == q.desc_fetched);
		CHECK(q.cqes_consumed == q.desc_fetched && q.records_emitted == q.desc_fetched);
		CHECK(taken == q.records_emitted && q.err_records == errs && errs == reissued + (NIO / 8) * 2);
		CHECK(iau_eng_q_inflight(&q) == 0 && q.bad_cid == 0 && q.bad_db == 0 && iau_eng_q_foreign_db(&q) == 0);
		CHECK(q.bad_sqhd == 0 && q.credit_stalls == 0);
		iau_eng_q_fmt_stats(line, sizeof(line), &q, 0, 0);
		snprintf(want, sizeof(want), " reissues=0 err_records=%" PRIu64 " bad_sqhd=0", errs);
		CHECK(strstr(line, want) != NULL && strstr(line, " bad_cid=0 ") != NULL);
		iau_eng_q_fini(&q);
#undef NIO
	}

	/* (i) evidence lines: exactly the formats check_l.py NX_ENGINE parses (ENG_START, ENG_BIND, ENG_STATS) */
	{
		char line[IAU_ENG_LINE_MAX], want[IAU_ENG_LINE_MAX];
		int n;

		n = iau_eng_fmt_start(line, sizeof(line), 1, 7, 7);
		CHECK(strcmp(line, "IAU_ENGINE_START engine=1 lcore=7 want=7") == 0 && n == (int)strlen(line));
		printf("%s\n", line);

		reset();
		c = cfg(E - 1); CHECK(iau_eng_q_init(&q, &c) == 0);
		n = iau_eng_q_fmt_bind(line, sizeof(line), &q, 2, 1, 7);
		CHECK(strcmp(line, "IAU_ENGINE_BIND ctrlr=2 qid=3 engine=1 lcore=7 nsid=7 credits=15") == 0);
		CHECK(n == (int)strlen(line));
		printf("%s\n", line);
		host_put(SPDK_NVME_OPC_READ, 7, 1, 0, 0xA1, 0xF1);
		host_put(SPDK_NVME_OPC_READ, 8, 2, 0, 0xA2, 0xF2);
		host_put(SPDK_NVME_OPC_READ, 9, 3, 0, 0xA3, 0xF3);
		host_ring();
		iau_eng_q_poll(&q);
		CHECK(ssd_fetch(cids) == 3);
		ssd_post(cids[0], 0, 0, 0);
		ssd_post(5, 0, 0, 0);				/* stray */
		ssd_post_sqhd(cids[1], 0xFFFF, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_LBA_OUT_OF_RANGE, 1);	/* error, bad sqhd */
		iau_eng_q_poll(&q);
		g_host_db = E + 1;				/* bad doorbell */
		iau_eng_q_poll(&q);
		n = iau_eng_q_fmt_stats(line, sizeof(line), &q, 2, 1);
		snprintf(want, sizeof(want), "IAU_ENGINE_STATS ctrlr=2 qid=3 engine=1 desc_fetched=3 sqes_written=3 "
			 "ssd_db_writes=1 cqes_consumed=3 cq_db_writes=1 records_emitted=2 inflight=1 bad_cid=1 "
			 "bad_db=1 host_ssd_db=0 reissues=0 err_records=1 bad_sqhd=1");
		CHECK(strcmp(line, want) == 0 && n == (int)strlen(line));
		printf("%s\n", line);
		g_sink = 1;
		iau_eng_q_fmt_stats(line, sizeof(line), &q, -1, 0);
		CHECK(strncmp(line, "IAU_ENGINE_STATS ctrlr=-1 qid=3 engine=0 ", 41) == 0 &&
		      strstr(line, " host_ssd_db=1 reissues=0 err_records=1 bad_sqhd=1") != NULL);
		/* a short buffer truncates (snprintf semantics), never overflows */
		n = iau_eng_q_fmt_stats(line, 8, &q, 2, 1);
		CHECK(n > 8 && strlen(line) == 7);
		/* the longest possible line fits IAU_ENG_LINE_MAX */
		q.desc_fetched = q.sqes_written = q.ssd_db_writes = q.cqes_consumed = q.cq_db_writes = UINT64_MAX;
		q.records_emitted = q.bad_cid = q.bad_db = q.err_records = q.bad_sqhd = UINT64_MAX;
		q.n_free = 0;
		q.entries = UINT32_MAX;
		q.qid = UINT16_MAX;
		n = iau_eng_q_fmt_stats(line, sizeof(line), &q, INT32_MIN, UINT32_MAX);
		CHECK(n > 0 && n < IAU_ENG_LINE_MAX);
		n = iau_eng_q_fmt_bind(line, sizeof(line), &q, INT32_MIN, UINT32_MAX, UINT32_MAX);
		CHECK(n > 0 && n < IAU_ENG_LINE_MAX);
		iau_eng_q_fini(&q);
	}

	/* (j) a host that breaks its credit contract (more than credits in flight): the engine holds the
	 * excess descriptors in the ring (credit_stalls) and moves them as CQEs return credits */
	reset();
	c = cfg(4); CHECK(iau_eng_q_init(&q, &c) == 0);
	{
		uint32_t k;

		for (k = 0; k < 6; k++) {
			host_put(SPDK_NVME_OPC_READ, (uint16_t)k, k, 0, k, 0xF0);
		}
		host_ring();
		CHECK(iau_eng_q_poll(&q) == 4 && q.credit_stalls == 1 && g_sq_db == 4 && iau_eng_q_inflight(&q) == 4);
		CHECK(ssd_fetch(cids) == 4);
		ssd_post(cids[0], 0, 0, 0);
		CHECK(iau_eng_q_poll(&q) == 1 + 1 && q.credit_stalls == 2 && g_sq_db == 5 && iau_eng_q_inflight(&q) == 4);
		CHECK(ssd_fetch(cids + 4) == 1);
		ssd_post(cids[1], 0, 0, 0);
		CHECK(iau_eng_q_poll(&q) == 1 + 1 && q.credit_stalls == 2 && g_sq_db == 6 && q.desc_fetched == 6);
		CHECK(q.sq_full_stalls == 0 && q.bad_cid == 0);
	}
	iau_eng_q_fini(&q);

	/* (k) P3.9 bind/unbind handshake (vfio_user.c): the requester arms the word and waits for DONE; the
	 * engine thread takes the request once and publishes DONE; a requester that gives up while the word is
	 * PENDING abandons it and the engine's take then fails; a taken request cannot be abandoned. */
	{
		uint32_t hs = IAU_ENG_HS_IDLE;

		iau_eng_hs_arm(&hs);
		CHECK(hs == IAU_ENG_HS_PENDING);
		CHECK(iau_eng_hs_check(&hs, false) == 0 && hs == IAU_ENG_HS_PENDING);
		CHECK(iau_eng_hs_take(&hs) && hs == IAU_ENG_HS_RUNNING);
		CHECK(!iau_eng_hs_take(&hs) && hs == IAU_ENG_HS_RUNNING);		/* taken once */
		CHECK(iau_eng_hs_check(&hs, true) == 0 && hs == IAU_ENG_HS_RUNNING);	/* expired: still waits */
		iau_eng_hs_done(&hs);
		CHECK(iau_eng_hs_check(&hs, false) == 1 && iau_eng_hs_check(&hs, true) == 1);
		CHECK(!iau_eng_hs_take(&hs) && hs == IAU_ENG_HS_DONE);
		iau_eng_hs_arm(&hs);						/* re-armed for the next request */
		CHECK(iau_eng_hs_check(&hs, true) == -ETIMEDOUT && hs == IAU_ENG_HS_ABANDONED);
		CHECK(!iau_eng_hs_take(&hs) && hs == IAU_ENG_HS_ABANDONED);
		CHECK(iau_eng_hs_check(&hs, true) == 0);			/* abandoned is not DONE */
		hs = IAU_ENG_HS_IDLE;
		CHECK(!iau_eng_hs_take(&hs) && iau_eng_hs_check(&hs, true) == 0);	/* never armed */
		CHECK(hs_race(20000, 256, 16) == 0);
		/* tight: the engine takes as soon as it sees the request and the requester expires around then,
		 * so take and abandon collide (a plain-store abandon loses the request here) */
		CHECK(hs_race(200000, 1, 400) == 0);
	}

	/* (l) P3.9 review m6: queue A bursts 200 descriptors, then 200 CQEs; queue B has one of each. In every
	 * engine pass (poll A, then poll B, as iau_engine_poll() does) A moves at most IAU_ENG_POLL_BUDGET of
	 * each kind and B is served in the first pass; nothing is lost or reordered across the passes. */
	{
		struct bq *a = &g_bq[0], *b = &g_bq[1];
		const uint32_t B = IAU_ENG_POLL_BUDGET, N = 200;
		uint32_t pass, ra, rb, k;
		uint64_t w[4];

		CHECK(B == 64 && N > 3 * B && N < 4 * B && N < BQ);
		CHECK(bq_init(a, 1) == 0 && bq_init(b, 2) == 0);
		bq_submit(a, N);
		bq_submit(b, 1);
		for (pass = 0; pass < 4; pass++) {
			ra = iau_eng_q_poll(&a->q);
			rb = iau_eng_q_poll(&b->q);
			CHECK(ra == (pass < 3 ? B : N - 3 * B));
			CHECK(a->q.sqes_written == (pass < 3 ? (pass + 1) * B : N) && a->sq_db == a->q.sqes_written);
			CHECK(a->q.ssd_db_writes == pass + 1);			/* one SQ doorbell per pass that moved any */
			CHECK(rb == (pass == 0 ? 1u : 0u) && b->q.sqes_written == 1 && b->sq_db == 1);
		}
		CHECK(iau_eng_q_poll(&a->q) == 0 && a->q.desc_fetched == N && iau_eng_q_inflight(&a->q) == N);
		bq_complete_all(a);
		bq_complete_all(b);
		for (pass = 0; pass < 4; pass++) {
			ra = iau_eng_q_poll(&a->q);
			rb = iau_eng_q_poll(&b->q);
			CHECK(ra == (pass < 3 ? B : N - 3 * B));
			CHECK(a->q.cqes_consumed == (pass < 3 ? (pass + 1) * B : N) && a->q.records_emitted == a->q.cqes_consumed);
			CHECK(a->q.cq_db_writes == pass + 1 && a->cq_db == a->q.cq_head);	/* one CQ-head doorbell per pass */
			CHECK(rb == (pass == 0 ? 1u : 0u) && b->q.records_emitted == 1 && b->cq_db == 1);
		}
		CHECK(iau_eng_q_poll(&a->q) == 0 && iau_eng_q_inflight(&a->q) == 0 && iau_eng_q_inflight(&b->q) == 0);
		CHECK(a->q.bad_cid == 0 && a->q.sq_full_stalls == 0 && a->q.credit_stalls == 0);
		for (k = 0; k < N; k++) {	/* records in completion order, each with its own cb_arg / host cid */
			memcpy(w, &a->rec[k * 4], sizeof(w));
			CHECK(w[0] == 0xF0 && w[1] == k && ((w[3] >> 32) & 0xFFFF) == k && ((w[3] >> 48) & 1) == 1);
		}
		iau_eng_q_fini(&a->q);
		iau_eng_q_fini(&b->q);
	}

	if (fails) {
		printf("test_vfio_user_iau_engine: %d FAILURES\n", fails);
		return 1;
	}
	printf("test_vfio_user_iau_engine: ALL PASS\n");
	return 0;
}
