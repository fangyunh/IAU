/* Unit test for the vfio-user fast-path engine. No SPDK runtime needed. */
#include "vfio_user_fastpath.h"

#define SVC 4000
#define LMIN 1000
static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static struct fp_entry E(uint16_t cid) { struct fp_entry e; memset(&e, 0, sizeof(e)); e.cid = cid; return e; }

/* (l) the fault knob's post callback: records what fp_pop_due_fault() hands it */
static struct fault_rec {
	uint32_t n;
	uint16_t cid[16], st[16];
	bool arg_ok;
} frec;
static void
fault_rec(void *arg, const struct fp_entry *e)
{
	struct fault_rec *r = arg;

	r->arg_ok = r == &frec;
	if (r->n < 16) {
		r->cid[r->n] = e->cid;
		r->st[r->n] = e->fault_st;
	}
	r->n++;
}

/* P1.2 reference: the pre-P1.2 model verbatim (48 B entries moved inside the heap,
 * ch = slba % channels). The engine must match it op for op, ties included. */
struct ref_q {
	struct fp_entry *heap;
	uint32_t n, cap, channels;
	uint64_t next_free[FP_MAX_CHANNELS], svc, lmin;
};

static uint64_t
ref_schedule(struct ref_q *q, uint64_t now, uint64_t slba, const struct fp_entry *e_in)
{
	uint32_t ch, i;
	uint64_t start, due;

	if (q->n >= q->cap) {
		return UINT64_MAX;
	}
	ch = (uint32_t)(slba % q->channels);
	start = q->next_free[ch] > now ? q->next_free[ch] : now;
	q->next_free[ch] = start + q->svc;
	due = start + q->lmin;
	i = q->n++;
	while (i > 0) {
		uint32_t p = (i - 1) / 2;
		if (!(due < q->heap[p].due_tsc)) {
			break;
		}
		q->heap[i] = q->heap[p];
		i = p;
	}
	q->heap[i] = *e_in;
	q->heap[i].due_tsc = due;
	return due;
}

static int
ref_pop(struct ref_q *q, uint64_t now, struct fp_entry *out)
{
	struct fp_entry last;
	uint32_t i = 0;

	if (q->n == 0 || q->heap[0].due_tsc > now) {
		return 0;
	}
	*out = q->heap[0];
	last = q->heap[--q->n];
	while (true) {
		uint32_t c = 2 * i + 1;
		if (c >= q->n) {
			break;
		}
		if (c + 1 < q->n && q->heap[c + 1].due_tsc < q->heap[c].due_tsc) {
			c++;
		}
		if (!(q->heap[c].due_tsc < last.due_tsc)) {
			break;
		}
		q->heap[i] = q->heap[c];
		i = c;
	}
	if (q->n > 0) {
		q->heap[i] = last;
	}
	return 1;
}

static uint64_t rng = 0x9E3779B97F4A7C15ULL;
static uint64_t
rnd(void)
{
	rng ^= rng << 13;
	rng ^= rng >> 7;
	rng ^= rng << 17;
	return rng;
}

static int
same_entry(const struct fp_entry *a, const struct fp_entry *b)
{
	return a->due_tsc == b->due_tsc && a->cid == b->cid && a->sq_head_after == b->sq_head_after &&
	       a->ts_db_seen == b->ts_db_seen && a->ts_fetched == b->ts_fetched &&
	       a->aux0 == b->aux0 && a->aux1 == b->aux1;
}

/* Random schedule/pop interleavings with many equal due times; returns mismatches. */
static int
diff_vs_ref(uint32_t cap, uint32_t channels, uint32_t ops)
{
	struct fp_sq q;
	struct ref_q r;
	uint64_t now = 0;
	uint32_t k, sched = 0, pops = 0;
	int bad = 0;

	if (fp_sq_init(&q, cap, channels, SVC, LMIN) != 0) {
		return 1;
	}
	memset(&r, 0, sizeof(r));
	r.heap = calloc(cap, sizeof(*r.heap));
	r.cap = cap;
	r.channels = channels;
	r.svc = SVC;
	r.lmin = LMIN;
	for (k = 0; k < ops; k++) {
		uint64_t x = rnd();
		struct fp_entry a, b;

		now += (x & 3) * 250;	/* coarse clock: equal due times are common */
		if ((x >> 8) % 100 < 52) {
			struct fp_entry e = E((uint16_t)k);
			uint64_t slba = (x >> 16) & 1 ? rnd() : (x >> 20) % (channels * 3 + 1);

			e.sq_head_after = (uint32_t)(x >> 32);
			e.ts_db_seen = rnd();
			e.ts_fetched = now;
			e.aux0 = rnd();
			e.aux1 = k;
			if (fp_schedule(&q, now, slba, &e) != ref_schedule(&r, now, slba, &e)) {
				bad++;
			}
			sched++;
		} else {
			uint64_t t = (x >> 12) & 1 ? now : now + LMIN * ((x >> 13) & 7);
			int ra = fp_pop_due(&q, t, &a), rb = ref_pop(&r, t, &b);

			if (ra != rb || (ra && !same_entry(&a, &b))) {
				bad++;
			}
			pops += (uint32_t)ra;
		}
		if (q.n != r.n) {
			bad++;
		}
	}
	while (r.n > 0) {
		struct fp_entry a, b;
		int ra = fp_pop_due(&q, UINT64_MAX - 1, &a), rb = ref_pop(&r, UINT64_MAX - 1, &b);

		if (ra != rb || !same_entry(&a, &b)) {
			bad++;
		}
	}
	if (q.n != 0 || sched == 0 || pops == 0) {
		bad++;
	}
	free(r.heap);
	fp_sq_fini(&q);
	return bad;
}

/* P3: two SQs bound to one fp_chan give the same dues as one unshared SQ fed the same stream (one drive). */
static int
shared_vs_single(uint32_t channels, uint32_t ops)
{
	struct fp_chan c;
	struct fp_sq a, b, one;
	struct fp_entry e, o;
	uint64_t now = 0;
	uint32_t k;
	int bad = 0;

	if (fp_chan_init(&c, channels, SVC) != 0 || fp_sq_init(&a, 256, channels, SVC, LMIN) != 0 ||
	    fp_sq_init(&b, 256, channels, SVC, LMIN) != 0 || fp_sq_init(&one, 512, channels, SVC, LMIN) != 0 ||
	    fp_sq_share(&a, &c) != 0 || fp_sq_share(&b, &c) != 0) {
		return 1;
	}
	for (k = 0; k < ops; k++) {
		uint64_t x = rnd();
		struct fp_sq *q = (x & 1) ? &a : &b;
		uint64_t slba = (x >> 8) % (channels * 4 + 3);

		now += ((x >> 4) & 7) ? 0 : 500;
		e = E((uint16_t)k);
		if (q->n == q->cap) {
			while (fp_pop_due(q, UINT64_MAX - 1, &o)) {
			}
		}
		if (one.n == one.cap) {
			while (fp_pop_due(&one, UINT64_MAX - 1, &o)) {
			}
		}
		if (fp_schedule(q, now, slba, &e) != fp_schedule(&one, now, slba, &e)) {
			bad++;
		}
	}
	if (memcmp(c.next_free, one.next_free, sizeof(c.next_free)) != 0) {
		bad++;
	}
	fp_sq_fini(&a);
	fp_sq_fini(&b);
	fp_sq_fini(&one);
	return bad || c.users != 0;
}

/* (m) reference: SwarmIO's per-request simple-model update for one I/O unit (see case m). */
struct sw_ref {
	uint64_t busy[FP_MAX_CHANNELS];
	uint32_t insts;
	uint64_t sched, min_delay;
};

static uint64_t
sw_ref_due(struct sw_ref *r, uint64_t now, uint64_t slba)
{
	uint32_t u = (uint32_t)(slba % r->insts);
	uint64_t latest = (r->busy[u] > now ? r->busy[u] : now) + r->sched;

	r->busy[u] = latest;
	return latest + r->min_delay;
}

static uint64_t sw_lcg_state;

static uint64_t
sw_lcg(void)
{
	sw_lcg_state = sw_lcg_state * 6364136223846793005ull + 1442695040888963407ull;
	return sw_lcg_state >> 17;
}

/* n arrivals with random gaps averaging sched / (0.8 * insts) (about 80% load), except the first 256 of every
 * 8192, which arrive at one instant. Returns the number of dues that differ, or -1 if the queue refuses. */
static int
diff_vs_swarmio(uint32_t insts, uint64_t sched, uint64_t target_latency, uint32_t n)
{
	struct fp_sq q;
	struct sw_ref r;
	struct fp_entry e, o;
	uint64_t now = 0, mean_gap, slba, due;
	uint32_t i;
	int bad = 0;

	memset(&r, 0, sizeof(r));
	r.insts = insts;
	r.sched = sched;
	r.min_delay = target_latency - sched;
	if (fp_sq_init(&q, 65536, insts, sched, target_latency) != 0) {
		return -1;
	}
	mean_gap = sched * 100 / ((uint64_t)insts * 80);
	sw_lcg_state = 0x5eed0000ull + insts;
	for (i = 0; i < n; i++) {
		if (i % 8192 >= 256) {
			now += sw_lcg() % (2 * mean_gap + 1);
		}
		while (fp_pop_due(&q, now, &o)) {
		}
		slba = sw_lcg();
		e = E((uint16_t)i);
		due = fp_schedule(&q, now, slba, &e);
		if (due == UINT64_MAX) {
			fp_sq_fini(&q);
			return -1;
		}
		bad += due != sw_ref_due(&r, now, slba);
	}
	fp_sq_fini(&q);
	return bad;
}

int
main(void)
{
	struct fp_sq q; struct fp_entry e, o;
	uint32_t i;

	/* (a) unloaded: 32 distinct channels all due at lmin */
	CHECK(fp_sq_init(&q, 64, 32, SVC, LMIN) == 0);
	for (i = 0; i < 32; i++) { e = E(i); CHECK(fp_schedule(&q, 0, i, &e) == LMIN); }
	fp_sq_fini(&q);

	/* (b) same channel */
	fp_sq_init(&q, 64, 32, SVC, LMIN);
	e = E(1); CHECK(fp_schedule(&q, 0, 0, &e) == LMIN);
	e = E(2); CHECK(fp_schedule(&q, 0, 32, &e) == SVC + LMIN);
	e = E(3); CHECK(fp_schedule(&q, 0, 64, &e) == 2 * SVC + LMIN);
	/* (c) pop order and not before due */
	CHECK(fp_pop_due(&q, LMIN - 1, &o) == 0);
	CHECK(fp_pop_due(&q, LMIN, &o) == 1 && o.cid == 1 && o.due_tsc == LMIN);
	CHECK(fp_pop_due(&q, LMIN, &o) == 0);
	CHECK(fp_pop_due(&q, 100000, &o) == 1 && o.cid == 2);
	CHECK(fp_pop_due(&q, 100000, &o) == 1 && o.cid == 3);
	CHECK(fp_pop_due(&q, 100000, &o) == 0);
	fp_sq_fini(&q);

	/* (c2) out-of-order insert pops sorted */
	fp_sq_init(&q, 64, 32, SVC, LMIN);
	{
		uint64_t prev = 0; int cnt = 0;
		for (i = 0; i < 40; i++) { e = E(i); e.aux0 = i * 7; fp_schedule(&q, (i * 37) % 11 * 100, (i * 13) % 5, &e); }
		while (fp_pop_due(&q, UINT64_MAX - 1, &o)) { CHECK(o.due_tsc >= prev); prev = o.due_tsc; cnt++; }
		CHECK(cnt == 40);
	}
	fp_sq_fini(&q);

	/* (d) full */
	fp_sq_init(&q, 4, 32, SVC, LMIN);
	for (i = 0; i < 4; i++) { e = E(i); CHECK(fp_schedule(&q, 0, i, &e) != UINT64_MAX); }
	e = E(9); CHECK(fp_schedule(&q, 0, 9, &e) == UINT64_MAX);
	fp_sq_fini(&q);

	/* (e) max(now, next_free) */
	fp_sq_init(&q, 8, 32, SVC, LMIN);
	e = E(1); fp_schedule(&q, 0, 5, &e);			/* next_free[5] = 4000 */
	e = E(2); CHECK(fp_schedule(&q, 10000, 5, &e) == 10000 + LMIN);	/* now > next_free */
	e = E(3); CHECK(fp_schedule(&q, 10000, 5, &e) == 10000 + SVC + LMIN);
	e = E(4); e.aux0 = 0xabc; e.sq_head_after = 7; fp_schedule(&q, 0, 6, &e);
	while (fp_pop_due(&q, UINT64_MAX - 1, &o)) { if (o.cid == 4) { CHECK(o.aux0 == 0xabc && o.sq_head_after == 7); } }
	fp_sq_fini(&q);

	/* (f) P1.2 channel mask: the channel is slba % channels for power-of-two and other counts */
	{
		static const uint32_t chs[] = { 1, 2, 24, 32, 63, 64 };
		static const uint64_t lbas[] = { 0, 1, 31, 32, 33, 63, 64, 65, 1000003, 0x1122334455667788ULL,
						 0xFFFFFFFFFFFFFFFFULL, 0x8000000000000000ULL, 0x7FFFFFFFFFFFFFC1ULL };
		uint32_t c, l, k;

		for (c = 0; c < sizeof(chs) / sizeof(chs[0]); c++) {
			for (l = 0; l < sizeof(lbas) / sizeof(lbas[0]); l++) {
				fp_sq_init(&q, 4, chs[c], SVC, LMIN);
				CHECK(q.ch_pow2 == ((chs[c] & (chs[c] - 1)) == 0));
				e = E(1); fp_schedule(&q, 0, lbas[l], &e);
				for (k = 0; k < chs[c]; k++) {
					CHECK(q.next_free[k] == (k == lbas[l] % chs[c] ? SVC : 0));
				}
				fp_sq_fini(&q);
			}
		}
	}

	/* (g) P1.2: op-for-op equal to the pre-P1.2 model (dues, pop order incl. ties, payloads, n) */
	CHECK(diff_vs_ref(1, 1, 20000) == 0);
	CHECK(diff_vs_ref(8, 1, 200000) == 0);
	CHECK(diff_vs_ref(64, 24, 200000) == 0);
	CHECK(diff_vs_ref(129, 32, 200000) == 0);
	CHECK(diff_vs_ref(257, 64, 200000) == 0);
	CHECK(diff_vs_ref(1024, 63, 400000) == 0);

	/* (h) P3: SQs sharing one fp_chan share the capacity; unshared SQs do not */
	{
		struct fp_chan c;
		struct fp_sq q1, q2, q3, q4;

		CHECK(fp_chan_init(&c, 32, SVC) == 0);
		CHECK(fp_sq_init(&q1, 8, 32, SVC, LMIN) == 0 && fp_sq_init(&q2, 8, 32, SVC, LMIN) == 0);
		CHECK(fp_sq_share(&q1, &c) == 0 && fp_sq_share(&q2, &c) == 0 && c.users == 2);
		e = E(1); CHECK(fp_schedule(&q1, 0, 5, &e) == LMIN);
		e = E(2); CHECK(fp_schedule(&q2, 0, 37, &e) == SVC + LMIN);	/* 37 % 32 == 5: same channel */
		CHECK(c.next_free[5] == 2 * SVC && q1.next_free[5] == 0 && q2.next_free[5] == 0);
		fp_sq_fini(&q1);
		CHECK(c.users == 1);
		fp_sq_fini(&q2);
		CHECK(c.users == 0);
		CHECK(fp_sq_init(&q3, 8, 32, SVC, LMIN) == 0 && fp_sq_init(&q4, 8, 32, SVC, LMIN) == 0);
		e = E(1); CHECK(fp_schedule(&q3, 0, 5, &e) == LMIN);
		e = E(2); CHECK(fp_schedule(&q4, 0, 37, &e) == LMIN);	/* own channels: no wait */
		fp_sq_fini(&q3);
		fp_sq_fini(&q4);
	}

	/* (i) P3: fp_chan_init / fp_sq_share refuse what would break the model */
	{
		struct fp_chan c, c64;
		struct fp_sq q;

		CHECK(fp_chan_init(NULL, 32, SVC) == -EINVAL);
		CHECK(fp_chan_init(&c, 0, SVC) == -EINVAL);
		CHECK(fp_chan_init(&c, FP_MAX_CHANNELS + 1, SVC) == -EINVAL);
		CHECK(fp_chan_init(&c, 32, SVC) == 0 && fp_chan_init(&c64, 64, SVC) == 0);
		CHECK(fp_sq_init(&q, 8, 32, SVC, LMIN) == 0);
		CHECK(fp_sq_share(&q, NULL) == -EINVAL);
		CHECK(fp_sq_share(NULL, &c) == -EINVAL);
		CHECK(fp_sq_share(&q, &c64) == -EINVAL);		/* channel count differs */
		c.svc_ticks = SVC + 1;
		CHECK(fp_sq_share(&q, &c) == -EINVAL);		/* service time differs */
		c.svc_ticks = SVC;
		e = E(1); fp_schedule(&q, 0, 1, &e);
		CHECK(fp_sq_share(&q, &c) == -EBUSY);		/* not empty */
		CHECK(fp_pop_due(&q, UINT64_MAX - 1, &o) == 1);
		CHECK(fp_sq_share(&q, &c) == 0);
		CHECK(fp_sq_share(&q, &c) == -EBUSY);		/* already bound */
		fp_sq_fini(&q);
		CHECK(c.users == 0);
	}

	/* (j) P3: a shared controller is one drive, op for op, across interleavings and collisions */
	CHECK(shared_vs_single(32, 200000) == 0);
	CHECK(shared_vs_single(64, 200000) == 0);
	CHECK(shared_vs_single(24, 200000) == 0);

	/* (k) P3: lifetime rules. Double fini, rebind of a finished SQ, owner claim, owner cleared at users 0. */
	{
		struct fp_chan c1, c2;
		struct fp_sq q1, q2;
		static const int own_a = 1, own_b = 2;

		/* a second fini neither unbinds again nor decrements another SQ's binding */
		CHECK(fp_chan_init(&c1, 32, SVC) == 0);
		CHECK(fp_sq_init(&q1, 8, 32, SVC, LMIN) == 0 && fp_sq_share(&q1, &c1) == 0 && c1.users == 1);
		fp_sq_fini(&q1);
		CHECK(c1.users == 0 && q1.chan == NULL && q1.nf == q1.next_free);
		fp_sq_fini(&q1);
		CHECK(c1.users == 0 && q1.chan == NULL && q1.nf == q1.next_free);
		CHECK(fp_sq_init(&q1, 8, 32, SVC, LMIN) == 0 && fp_sq_init(&q2, 8, 32, SVC, LMIN) == 0);
		CHECK(fp_sq_share(&q1, &c1) == 0 && fp_sq_share(&q2, &c1) == 0 && c1.users == 2);
		fp_sq_fini(&q1);
		fp_sq_fini(&q1);
		CHECK(c1.users == 1 && q1.chan == NULL && q2.chan == &c1);

		/* a finished SQ, re-initialised, rebinds to a different fp_chan and schedules on it only */
		CHECK(fp_chan_init(&c2, 32, SVC) == 0);
		CHECK(fp_sq_init(&q1, 8, 32, SVC, LMIN) == 0 && fp_sq_share(&q1, &c2) == 0);
		CHECK(c1.users == 1 && c2.users == 1 && q1.chan == &c2 && q1.nf == c2.next_free);
		e = E(1); CHECK(fp_schedule(&q1, 0, 7, &e) == LMIN);
		e = E(2); CHECK(fp_schedule(&q2, 0, 7, &e) == LMIN);	/* c1's channel 7 is still free */
		CHECK(c2.next_free[7] == SVC && c1.next_free[7] == SVC && q1.next_free[7] == 0);
		fp_sq_fini(&q1);
		CHECK(c2.users == 0);

		/* fp_chan_claim: unset or equal claims succeed, another owner is refused */
		CHECK(c1.owner == NULL);
		CHECK(fp_chan_claim(NULL, &own_a) == -EINVAL);
		CHECK(fp_chan_claim(&c1, NULL) == -EINVAL);
		CHECK(fp_chan_claim(&c1, &own_a) == 0 && c1.owner == &own_a);
		CHECK(fp_chan_claim(&c1, &own_a) == 0 && c1.owner == &own_a);
		CHECK(fp_chan_claim(&c1, &own_b) == -EPERM && c1.owner == &own_a);

		/* the owner is cleared only when the last bound SQ is finished */
		CHECK(fp_sq_init(&q1, 8, 32, SVC, LMIN) == 0 && fp_sq_share(&q1, &c1) == 0 && c1.users == 2);
		fp_sq_fini(&q2);
		CHECK(c1.users == 1 && c1.owner == &own_a);
		fp_sq_fini(&q1);
		CHECK(c1.users == 0 && c1.owner == NULL);
		CHECK(fp_chan_claim(&c1, &own_b) == 0 && c1.owner == &own_b);
		CHECK(fp_chan_init(&c1, 32, SVC) == 0 && c1.owner == NULL && c1.users == 0);

		/* users never wraps: a re-init while bound (a lifetime-rule violation) cannot drive it below 0 */
		CHECK(fp_sq_init(&q1, 8, 32, SVC, LMIN) == 0 && fp_sq_share(&q1, &c1) == 0 && c1.users == 1);
		CHECK(fp_chan_init(&c1, 32, SVC) == 0 && c1.users == 0);
		fp_sq_fini(&q1);
		CHECK(c1.users == 0 && q1.chan == NULL && c1.owner == NULL);
	}

	/* (l) IAU-next P4.4 (D19, A12, V11): the mode-0 error knob. fp_schedule_fault() stamps every 3rd
	 * scheduled entry's fault_st (the 2 B hole at offset 10) with FP_FAULT_MARK | status; the others keep 0,
	 * and the payload is otherwise the caller's. fp_schedule() itself never marks. */
	{
		const uint16_t st = (uint16_t)((0x82u << 1) | (0u << 9));	/* NAMESPACE_NOT_READY, DNR 0 */
		uint32_t marked = 0, popped = 0;

		CHECK(offsetof(struct fp_entry, cid) == 8 && offsetof(struct fp_entry, fault_st) == 10 &&
		      offsetof(struct fp_entry, sq_head_after) == 12 && sizeof(struct fp_entry) == 48);
		CHECK(fp_sq_init(&q, 64, 32, SVC, LMIN) == 0);
		CHECK(q.fault_every == 0 && q.fault_post == NULL);
		CHECK(fp_sq_set_fault(&q, 3, st, fault_rec, &frec) == 0);
		for (i = 1; i <= 12; i++) {
			e = E((uint16_t)i);
			e.aux1 = 0x1000 + i;
			e.fault_st = 0x5555;	/* M5: the variant owns fault_st: unmarked entries pop with 0 */
			CHECK(fp_schedule_fault(&q, 0, i, &e) != UINT64_MAX);
		}
		e = E(99);
		CHECK(fp_schedule(&q, 0, 99, &e) != UINT64_MAX);	/* the plain variant: no count, no mark */
		while (fp_pop_due(&q, UINT64_MAX - 1, &o)) {
			popped++;
			CHECK(o.aux1 == (o.cid == 99 ? 0 : 0x1000u + o.cid));	/* aux1 is not the carrier (V11) */
			if (o.cid != 99 && o.cid % 3 == 0) {
				CHECK(o.fault_st == (FP_FAULT_MARK | st));
				marked++;
			} else {
				CHECK(o.fault_st == 0);
			}
		}
		CHECK(popped == 13 && marked == 4 && q.fault_marked == 4 && frec.n == 0);
		fp_sq_fini(&q);
	}

	/* (l2) fp_pop_due_fault(): a marked entry never reaches the caller (which posts SUCCESS); it goes to the
	 * knob's post callback with its status, in due order, and the unmarked ones are returned as by
	 * fp_pop_due(); not before due. */
	{
		const uint16_t st = (uint16_t)((0x06u << 1) | 0x8000u);	/* INTERNAL_DEVICE_ERROR, DNR 1 */
		uint32_t got = 0;

		memset(&frec, 0, sizeof(frec));
		CHECK(fp_sq_init(&q, 64, 1, SVC, LMIN) == 0);	/* one channel: due = LMIN + k*SVC, in order */
		CHECK(fp_sq_set_fault(&q, 2, st, fault_rec, &frec) == 0);
		for (i = 1; i <= 6; i++) {
			e = E((uint16_t)i);
			CHECK(fp_schedule_fault(&q, 0, 0, &e) == LMIN + (i - 1) * SVC);
		}
		CHECK(fp_pop_due_fault(&q, LMIN - 1, &o) == 0 && frec.n == 0);
		CHECK(fp_pop_due_fault(&q, LMIN, &o) == 1 && o.cid == 1 && o.fault_st == 0 && frec.n == 0);
		/* cid 2 is due at LMIN + SVC and marked: posted inside, then cid 3 returned */
		CHECK(fp_pop_due_fault(&q, LMIN + 2 * SVC, &o) == 1 && o.cid == 3 && frec.n == 1 && frec.cid[0] == 2 &&
		      frec.st[0] == (FP_FAULT_MARK | st) && frec.arg_ok);
		/* cid 4 (marked) is due but cid 5 is not: posted, nothing returned */
		CHECK(fp_pop_due_fault(&q, LMIN + 3 * SVC, &o) == 0 && frec.n == 2 && frec.cid[1] == 4);
		while (fp_pop_due_fault(&q, UINT64_MAX - 1, &o)) {
			CHECK(o.cid == 5 && o.fault_st == 0);
			got++;
		}
		CHECK(got == 1 && frec.n == 3 && frec.cid[2] == 6 && q.n == 0 && q.fault_marked == 3 &&
		      q.fault_posted == 3 && q.completed == 6);
		fp_sq_fini(&q);
	}

	/* (l3) knob rules: off (every 0) the variants are fp_schedule / fp_pop_due; a status that is not an error,
	 * a status with the phase bit, or a missing post callback is refused; a refused (full) schedule does not
	 * consume the count, so the next scheduled command carries the fault. */
	{
		const uint16_t st = (uint16_t)(0x82u << 1);

		memset(&frec, 0, sizeof(frec));
		CHECK(fp_sq_init(&q, 2, 32, SVC, LMIN) == 0);
		CHECK(fp_sq_set_fault(NULL, 1, st, fault_rec, &frec) == -EINVAL);
		CHECK(fp_sq_set_fault(&q, 1, 0, fault_rec, &frec) == -EINVAL);		/* success is not an error */
		CHECK(fp_sq_set_fault(&q, 1, 0x8000u, fault_rec, &frec) == -EINVAL);	/* DNR alone: SC = SCT = 0 */
		CHECK(fp_sq_set_fault(&q, 1, (uint16_t)(st | 1u), fault_rec, &frec) == -EINVAL);	/* phase bit */
		CHECK(fp_sq_set_fault(&q, 1, st, NULL, &frec) == -EINVAL);
		CHECK(q.fault_every == 0);
		CHECK(fp_sq_set_fault(&q, 0, 0, NULL, NULL) == 0);			/* off: anything goes */
		e = E(1); CHECK(fp_schedule_fault(&q, 0, 1, &e) == LMIN);
		CHECK(fp_pop_due_fault(&q, LMIN, &o) == 1 && o.cid == 1 && o.fault_st == 0 && q.fault_marked == 0);
		CHECK(fp_sq_set_fault(&q, 3, st, fault_rec, &frec) == 0);
		e = E(1); CHECK(fp_schedule_fault(&q, 0, 1, &e) != UINT64_MAX);	/* count 1 */
		e = E(2); CHECK(fp_schedule_fault(&q, 0, 2, &e) != UINT64_MAX);	/* count 2: q full now */
		e = E(3); CHECK(fp_schedule_fault(&q, 0, 3, &e) == UINT64_MAX);	/* count 3, refused: rolled back */
		CHECK(q.fault_marked == 0);
		CHECK(fp_pop_due_fault(&q, UINT64_MAX - 1, &o) == 1 && fp_pop_due_fault(&q, UINT64_MAX - 1, &o) == 1);
		e = E(4); CHECK(fp_schedule_fault(&q, 0, 4, &e) != UINT64_MAX);	/* this one is the 3rd: marked */
		CHECK(fp_pop_due_fault(&q, UINT64_MAX - 1, &o) == 0 && frec.n == 1 && frec.cid[0] == 4);
		e = E(5); CHECK(fp_schedule_fault(&q, 0, 5, &e) != UINT64_MAX);	/* the count restarts */
		CHECK(fp_pop_due_fault(&q, UINT64_MAX - 1, &o) == 1 && o.cid == 5 && o.fault_st == 0);
		fp_sq_fini(&q);
		CHECK(fp_sq_init(&q, 2, 32, SVC, LMIN) == 0 && q.fault_every == 0 && q.fault_post == NULL &&
		      q.fault_marked == 0);	/* a re-init (a new Create I/O SQ) clears the knob */
		fp_sq_fini(&q);
		/* a refusal before the mark point does not count either: 1 ok, 2 refused, then 3 is the 2nd (clean) */
		memset(&frec, 0, sizeof(frec));
		CHECK(fp_sq_init(&q, 1, 32, SVC, LMIN) == 0 && fp_sq_set_fault(&q, 3, st, fault_rec, &frec) == 0);
		e = E(1); CHECK(fp_schedule_fault(&q, 0, 1, &e) != UINT64_MAX);
		e = E(2); CHECK(fp_schedule_fault(&q, 0, 2, &e) == UINT64_MAX);
		CHECK(fp_pop_due_fault(&q, UINT64_MAX - 1, &o) == 1 && o.cid == 1);
		e = E(3); CHECK(fp_schedule_fault(&q, 0, 3, &e) != UINT64_MAX);
		CHECK(fp_pop_due_fault(&q, UINT64_MAX - 1, &o) == 1 && o.cid == 3 && o.fault_st == 0 && frec.n == 0);
		e = E(4); CHECK(fp_schedule_fault(&q, 0, 4, &e) != UINT64_MAX);
		CHECK(fp_pop_due_fault(&q, UINT64_MAX - 1, &o) == 0 && frec.n == 1 && frec.cid[0] == 4);
		fp_sq_fini(&q);
	}

	/* (l4) Task 16b: the hold knob. Every 2nd scheduled command is marked with FP_FAULT_MARK alone; when it comes due it
	 * goes back unmarked, hold_ticks after that pop (not returned, not completed, counted in fault_posted), then pops as
	 * a plain entry; UINT64_MAX holds it for good. Refused: NULL, every 0, hold 0; the error knob's post is never called. */
	{
		const uint64_t t = LMIN + 3 * SVC;	/* all four due */

		memset(&frec, 0, sizeof(frec));
		CHECK(fp_sq_init(&q, 8, 1, SVC, LMIN) == 0);
		CHECK(fp_sq_set_hold(NULL, 1, 5) == -EINVAL && fp_sq_set_hold(&q, 0, 5) == -EINVAL &&
		      fp_sq_set_hold(&q, 1, 0) == -EINVAL && q.fault_every == 0);
		CHECK(fp_sq_set_hold(&q, 2, 1000) == 0 && q.fault_post == NULL && q.hold_ticks == 1000);
		for (i = 1; i <= 4; i++) {
			e = E((uint16_t)i);
			CHECK(fp_schedule_fault(&q, 0, 0, &e) == LMIN + (i - 1) * SVC);
		}
		CHECK(q.fault_marked == 2);
		CHECK(fp_pop_due_fault(&q, t, &o) == 1 && o.cid == 1 && o.fault_st == 0);
		CHECK(fp_pop_due_fault(&q, t, &o) == 1 && o.cid == 3 && o.fault_st == 0);	/* 2 held */
		CHECK(fp_pop_due_fault(&q, t, &o) == 0);					/* 4 held */
		CHECK(q.n == 2 && q.fault_posted == 2 && q.completed == 2 && q.n_free == 6);
		CHECK(fp_pop_due_fault(&q, t + 999, &o) == 0);
		CHECK(fp_pop_due_fault(&q, t + 1000, &o) == 1 && o.cid == 2 && o.fault_st == 0);
		CHECK(fp_pop_due_fault(&q, t + 1000, &o) == 1 && o.cid == 4 && o.fault_st == 0);
		CHECK(q.n == 0 && q.completed == 4 && q.fault_posted == 2 && frec.n == 0);
		CHECK(fp_sq_set_hold(&q, 2, UINT64_MAX) == 0);	/* forever; the count restarts */
		e = E(5); CHECK(fp_schedule_fault(&q, 0, 0, &e) != UINT64_MAX);
		e = E(6); CHECK(fp_schedule_fault(&q, 0, 0, &e) != UINT64_MAX);
		CHECK(fp_pop_due_fault(&q, UINT64_MAX - 1, &o) == 1 && o.cid == 5);
		CHECK(fp_pop_due_fault(&q, UINT64_MAX - 1, &o) == 0 && q.n == 1 && q.fault_posted == 3);
		CHECK(fp_pop_due_fault(&q, UINT64_MAX - 1, &o) == 0 && q.n == 1);
		fp_sq_fini(&q);
	}

	/* (m) IAU-next P6.0: fp_schedule is SwarmIO's NVMeVirt-style simple timing model for one 4 KiB unit
	 * (SwarmIO src/simple_timing_model.c and scripts/load.sh at 25594a1a, re-derived, not copied:
	 * u = slba % insts; busy[u] = max(now, busy[u]) + sched; due = busy[u] + (target_latency - sched)).
	 * With channels = insts, svc = sched and lmin = target_latency every due must match, over random gaps
	 * at about 80% load and 256-command bursts at one instant. sched = devclass.py's (1000 * insts * 1e6) // cap. */
	CHECK(diff_vs_swarmio(1, 404, 50000, 200000) == 0);	/* SW-G5-N1 */
	CHECK(diff_vs_swarmio(8, 3238, 50000, 200000) == 0);	/* SW-G5 */
	CHECK(diff_vs_swarmio(64, 25910, 50000, 200000) == 0);	/* SW-G5-N64 */
	CHECK(diff_vs_swarmio(8, 3238, 10000, 200000) == 0);	/* SW-G5-L10 */
	CHECK(diff_vs_swarmio(8, 3238, 155000, 200000) == 0);	/* SW-G5-L155 */
	CHECK(diff_vs_swarmio(8, 800, 50000, 200000) == 0);	/* SW-T10 */
	CHECK(diff_vs_swarmio(6, 2429, 50000, 200000) == 0);	/* a non-power-of-two count (the % path) */

	if (fails) { printf("test_vfio_user_fastpath: %d FAILURES\n", fails); return 1; }
	printf("test_vfio_user_fastpath: ALL PASS\n");
	return 0;
}
