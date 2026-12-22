/*   SPDX-License-Identifier: BSD-3-Clause
 *   iau2_func: IAU2 function-matrix rows spdk_nvme_perf cannot drive (testbed Task 16b): F4 (flush, write zeroes,
 *   deallocate, compare, verify), F7 (timeout, with and without a timeout callback), F8 (abort before and after the
 *   command reached the drive), F9 (spdk_nvme_ctrlr_reset with IOs in flight), F11 (two cores on one drive; one core
 *   freeing its qpair with IOs in flight). Public SPDK calls only, so the same source runs on the native host library
 *   (SPDK_IAU2 unset) and on the IAU2 driver (SPDK_IAU2=1, SPDK_PERF_WORKER_GROUP=1). Every qpair sits in a poll group
 *   of its own thread (the IAU2 driver serves poll-group qpairs only).
 *   Output: one line per check, IAU2_FUNC row=<F> case=<c> arm=<a> ... ok=0|1, then IAU2_FUNC_END fails=<n>.
 *   ok= is the arm's own rule (D-042, D-043; native: exactly once); scripts/realcore/next/run_iau2_func.sh compares the
 *   statuses of the two arms. Slow completions come from the target's hold knob (IAU_DEV_FAULT_HOLD_EVERY / _MS).
 *   mix: timed throughput of read+flush (rf) or read+deallocate (rd) at a given depth on one core (Task 20).
 *   Usage: iau2_func -r TRID [-c MASK] [-H hold_ms] [-s mem_mb] f4|f7cb|f7nocb|f8|f9|f11share|f11detach|mix [-m rf|rd -d N -T secs]
 */

#include "spdk/stdinc.h"
#include "spdk/env.h"
#include "spdk/nvme.h"

#define SC_ABORTED	SPDK_NVME_SC_ABORTED_BY_REQUEST	/* 0x07, "Command Abort Requested" */

struct io {
	int			calls;
	int			phase;	/* the test phase it completed in (row-specific) */
	struct spdk_nvme_cpl	cpl;
	uint64_t		t_sub, t_done;
	struct ctx		*c;
	uint32_t		id;
};

struct ctx {
	struct spdk_nvme_poll_group	*pg;
	struct spdk_nvme_qpair		*qp;
	void				*buf;
	int				phase;
	bool				admin;	/* this thread polls the admin queue too */
	uint32_t			left, next, done, depth;	/* f11share */
	struct io			*ios;
};

static struct spdk_nvme_ctrlr *g_ctrlr;
static struct spdk_nvme_ns *g_ns;
static struct spdk_nvme_transport_id g_trid;
static bool g_iau2;
static const char *g_arm;
static uint64_t g_hz;
static uint32_t g_hold_ms = 1000;
static int g_fails;
static int g_tcb;	/* timeout callbacks */
static int g_tcb_cid = -1;	/* the last one's command id */

static uint64_t
ms_since(uint64_t t)
{
	return (spdk_get_ticks() - t) * 1000 / g_hz;
}

static void
io_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	struct io *io = arg;

	io->calls++;
	io->cpl = *cpl;
	io->t_done = spdk_get_ticks();
	io->phase = io->c != NULL ? io->c->phase : 0;
}

static void
tcb(void *arg, struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_qpair *qpair, uint16_t cid)
{
	(void)arg;
	(void)ctrlr;
	(void)qpair;
	__atomic_store_n(&g_tcb_cid, cid, __ATOMIC_RELAXED);
	__atomic_fetch_add(&g_tcb, 1, __ATOMIC_RELAXED);
}

static void
disc_cb(struct spdk_nvme_qpair *qpair, void *ctx)
{
	(void)ctx;
	printf("IAU2_FUNC_NOTE qpair %u disconnected (reason %d)\n", spdk_nvme_qpair_get_id(qpair),
	       spdk_nvme_qpair_get_failure_reason(qpair));
}

static void
ctx_poll(struct ctx *c)
{
	if (c->qp != NULL) {
		spdk_nvme_poll_group_process_completions(c->pg, 0, disc_cb);
	}
	if (c->admin) {
		spdk_nvme_ctrlr_process_admin_completions(g_ctrlr);
	}
}

static void
poll_ms(struct ctx *c, uint32_t ms)
{
	uint64_t t = spdk_get_ticks();

	while (ms_since(t) < ms) {
		ctx_poll(c);
	}
}

/* poll until every io in ios[0..n) completed or ms passed; true when all did */
static bool
wait_ios(struct ctx *c, struct io *ios, uint32_t n, uint32_t ms)
{
	uint64_t t = spdk_get_ticks();
	uint32_t i;

	for (;;) {
		for (i = 0; i < n && ios[i].calls > 0; i++) {
		}
		if (i == n) {
			return true;
		}
		if (ms_since(t) >= ms) {
			return false;
		}
		ctx_poll(c);
	}
}

static int
ctx_open(struct ctx *c, bool delay)
{
	struct spdk_nvme_io_qpair_opts o;
	uint64_t t;
	int rc;

	c->buf = spdk_dma_zmalloc(4096, 4096, NULL);
	c->pg = spdk_nvme_poll_group_create(c, NULL);
	if (c->buf == NULL || c->pg == NULL) {
		return -ENOMEM;
	}
	spdk_nvme_ctrlr_get_default_io_qpair_opts(g_ctrlr, &o, sizeof(o));
	o.create_only = true;
	o.delay_cmd_submit = delay;
	c->qp = spdk_nvme_ctrlr_alloc_io_qpair(g_ctrlr, &o, sizeof(o));
	if (c->qp == NULL || spdk_nvme_poll_group_add(c->pg, c->qp) != 0 ||
	    spdk_nvme_ctrlr_connect_io_qpair(g_ctrlr, c->qp) != 0) {
		return -EIO;
	}
	for (t = spdk_get_ticks(); ms_since(t) < 10000;) {
		spdk_nvme_poll_group_process_completions(c->pg, 0, disc_cb);
		if ((rc = spdk_nvme_poll_group_all_connected(c->pg)) != -EAGAIN) {
			return rc;
		}
	}
	return -ETIMEDOUT;
}

/* free the qpair (if still there) and the group; the IAU2 group refuses its destroy while IOs are in flight */
static int
ctx_close(struct ctx *c)
{
	uint64_t t = spdk_get_ticks();
	int rc;

	if (c->qp != NULL) {
		spdk_nvme_ctrlr_free_io_qpair(c->qp);
		c->qp = NULL;
	}
	while ((rc = spdk_nvme_poll_group_destroy(c->pg)) == -EBUSY && ms_since(t) < 5000) {
		spdk_nvme_poll_group_process_completions(c->pg, 0, disc_cb);
	}
	if (rc != 0) {
		printf("IAU2_FUNC_NOTE poll group destroy rc=%d\n", rc);
	}
	spdk_dma_free(c->buf);
	return rc;
}

static int
sub_read(struct ctx *c, struct io *io, uint64_t lba)
{
	memset(io, 0, sizeof(*io));
	io->c = c;
	io->t_sub = spdk_get_ticks();
	return spdk_nvme_ns_cmd_read(g_ns, c->qp, c->buf, lba, 1, io_cb, io, 0);
}

static bool
st_is(const struct io *io, uint32_t sct, uint32_t sc)
{
	return io->cpl.status.sct == sct && io->cpl.status.sc == sc;
}

static void
verdict(const char *row, const char *cas, const char *what, const struct io *io, int rc, bool ok)
{
	printf("IAU2_FUNC row=%s case=%s %s arm=%s rc=%d calls=%d sct=%u sc=%u dnr=%u cdw0=%u ms=%" PRIu64 " ok=%d\n", row,
	       cas, what, g_arm, rc, io->calls, io->cpl.status.sct, io->cpl.status.sc, io->cpl.status.dnr, io->cpl.cdw0,
	       io->t_done != 0 ? (io->t_done - io->t_sub) * 1000 / g_hz : 0, ok ? 1 : 0);
	g_fails += !ok;
}

/* ---- F4: each command once, its status and result word (compared with native by the runner) */
static int
row_f4(void)
{
	struct spdk_nvme_dsm_range r = { .length = 8, .starting_lba = 16 };
	const struct spdk_nvme_ctrlr_data *cd = spdk_nvme_ctrlr_get_data(g_ctrlr);
	struct ctx c = { .admin = true };
	struct io io[7];
	const char *name[7] = { "read", "write", "flush", "write_zeroes", "deallocate", "compare", "verify" };
	char what[32];
	int rc[7], i;

	if (ctx_open(&c, false) != 0) {
		printf("IAU2_FUNC row=F4 case=open arm=%s ok=0\n", g_arm);
		return 1;
	}
	printf("IAU2_FUNC_NOTE oncs compare=%u write_zeroes=%u dsm=%u verify=%u vwc=%u\n", cd->oncs.compare,
	       cd->oncs.write_zeroes, cd->oncs.dsm, cd->oncs.verify, cd->vwc.present);
	for (i = 0; i < 7; i++) {
		memset(&io[i], 0, sizeof(io[i]));
		io[i].c = &c;
		io[i].t_sub = spdk_get_ticks();
		switch (i) {
		case 0: rc[i] = spdk_nvme_ns_cmd_read(g_ns, c.qp, c.buf, 0, 1, io_cb, &io[i], 0); break;
		case 1: rc[i] = spdk_nvme_ns_cmd_write(g_ns, c.qp, c.buf, 0, 1, io_cb, &io[i], 0); break;
		case 2: rc[i] = spdk_nvme_ns_cmd_flush(g_ns, c.qp, io_cb, &io[i]); break;
		case 3: rc[i] = spdk_nvme_ns_cmd_write_zeroes(g_ns, c.qp, 8, 8, io_cb, &io[i], 0); break;
		case 4: rc[i] = spdk_nvme_ns_cmd_dataset_management(g_ns, c.qp, SPDK_NVME_DSM_ATTR_DEALLOCATE, &r, 1, io_cb,
				&io[i]); break;
		case 5: rc[i] = spdk_nvme_ns_cmd_compare(g_ns, c.qp, c.buf, 0, 1, io_cb, &io[i], 0); break;
		default: rc[i] = spdk_nvme_ns_cmd_verify(g_ns, c.qp, 0, 1, io_cb, &io[i], 0); break;
		}
		if (rc[i] == 0) {
			wait_ios(&c, &io[i], 1, 3000);
		}
	}
	poll_ms(&c, 300);	/* a second completion would land here */
	for (i = 0; i < 7; i++) {
		snprintf(what, sizeof(what), "cmd=%s", name[i]);
		verdict("F4", "cmd", what, &io[i], rc[i], rc[i] == 0 ? io[i].calls == 1 : io[i].calls == 0);
	}
	return ctx_close(&c) != 0;
}

/* ---- F7: N reads whose completions the drive withholds g_hold_ms */
#define F7_N 4
static int
row_f7(bool cb)
{
	struct ctx c = { .admin = true };
	struct io io[F7_N];
	const char *cas = cb ? "cb" : "nocb";
	char what[16];
	int rc[F7_N], i;
	bool ok;

	if (ctx_open(&c, false) != 0) {
		printf("IAU2_FUNC row=F7 case=open arm=%s ok=0\n", g_arm);
		return 1;
	}
	if (cb) {	/* native: the host's own timer, 100 ms like the IAU's tick in the runner */
		spdk_nvme_ctrlr_register_timeout_callback(g_ctrlr, 100000, 0, tcb, NULL);
	}
	printf("IAU2_FUNC_NOTE transport_retry_count=%u hold_ms=%u\n",
	       spdk_nvme_ctrlr_get_opts(g_ctrlr)->transport_retry_count, g_hold_ms);
	for (i = 0; i < F7_N; i++) {
		rc[i] = sub_read(&c, &io[i], (uint64_t)i * 8);
	}
	wait_ios(&c, io, F7_N, g_hold_ms + 5000);
	poll_ms(&c, g_hold_ms + 1000);	/* past every late completion: a second callback would land here */
	for (i = 0; i < F7_N; i++) {
		uint64_t ms = io[i].t_done != 0 ? (io[i].t_done - io[i].t_sub) * 1000 / g_hz : 0;

		ok = rc[i] == 0 && io[i].calls == 1;
		if (cb || !g_iau2) {	/* the late completion is the final one (native: the only one) */
			ok &= st_is(&io[i], 0, 0) && ms + 50 >= g_hold_ms;
		} else {	/* D-042: given up with Command Abort Requested and DNR before the late completion */
			ok &= st_is(&io[i], 0, SC_ABORTED) && io[i].cpl.status.dnr == 1 && ms < g_hold_ms;
		}
		snprintf(what, sizeof(what), "io=%d", i);
		verdict("F7", cas, what, &io[i], rc[i], ok);
	}
	ok = !cb || g_tcb == F7_N;	/* once per IO */
	printf("IAU2_FUNC row=F7 case=%s what=timeout_cb arm=%s tcb=%d ios=%d ok=%d\n", cas, g_arm, g_tcb, F7_N, ok);
	g_fails += !ok;
	if (cb) {
		spdk_nvme_ctrlr_register_timeout_callback(g_ctrlr, 0, 0, NULL, NULL);
	}
	return ctx_close(&c) != 0;
}

/* ---- F8: abort of a read after it reached the drive (held there g_hold_ms), then of one before its doorbell (the qpair
 * delays submission doorbells to the next poll). IAU2: spdk_nvme_ctrlr_cmd_abort_ext(). Native: abort_ext is a NULL call on
 * vfio-user (upstream nvme_vfio_user.c has no qpair_iterate_requests), so the native arm sends what abort_ext would, the
 * admin Abort for the command's cid (spdk_nvme_ctrlr_cmd_abort()): "after" takes the cid from the timeout callback (100 ms,
 * the usual SPDK pattern), "before" the same cid (the PCIe free-tracker list is LIFO), checked by its own later timeout */
static int
row_f8(void)
{
	struct ctx c = { .admin = true };
	struct io r[2], ab[2];
	const char *cas[2] = { "after", "before" };
	char what[48];
	int rc_io[2], rc_ab[2], k, cid[2] = { -1, -1 }, seen;
	bool ok;

	if (ctx_open(&c, true) != 0) {
		printf("IAU2_FUNC row=F8 case=open arm=%s ok=0\n", g_arm);
		return 1;
	}
	if (!g_iau2) {
		spdk_nvme_ctrlr_register_timeout_callback(g_ctrlr, 100000, 0, tcb, NULL);
	}
	for (k = 0; k < 2; k++) {
		g_tcb_cid = -1;
		rc_io[k] = sub_read(&c, &r[k], 0);
		if (k == 0) {
			uint64_t t = spdk_get_ticks();

			poll_ms(&c, 50);	/* doorbell rung, the drive holds it */
			while (!g_iau2 && g_tcb_cid < 0 && ms_since(t) < 2000) {
				ctx_poll(&c);
			}
		}
		cid[k] = k == 0 ? g_tcb_cid : cid[0];
		memset(&ab[k], 0, sizeof(ab[k]));
		ab[k].c = &c;
		ab[k].t_sub = spdk_get_ticks();
		rc_ab[k] = g_iau2 ? spdk_nvme_ctrlr_cmd_abort_ext(g_ctrlr, c.qp, &r[k], io_cb, &ab[k]) :
			   cid[k] < 0 ? -ENOENT : spdk_nvme_ctrlr_cmd_abort(g_ctrlr, c.qp, (uint16_t)cid[k], io_cb, &ab[k]);
		wait_ios(&c, &r[k], 1, g_hold_ms + 3000);
		wait_ios(&c, &ab[k], 1, 3000);
		poll_ms(&c, 200);
		seen = g_tcb_cid;	/* native "before": its own timeout names its cid */
		ok = rc_io[k] == 0 && r[k].calls == 1;
		if (g_iau2) {	/* 12b: before: ended Aborted - By Request, DNR; after: runs on */
			ok &= k == 1 ? st_is(&r[k], 0, SC_ABORTED) && r[k].cpl.status.dnr == 1 : st_is(&r[k], 0, 0);
		}
		snprintf(what, sizeof(what), "what=io cid=%d", g_iau2 ? -1 : k == 1 ? seen : cid[k]);
		verdict("F8", cas[k], what, &r[k], rc_io[k], ok && (g_iau2 || k == 0 || seen == cid[k]));
		ok = rc_ab[k] == 0 && ab[k].calls == 1;
		if (g_iau2) {	/* cdw0 bit 0: 0 = a command was aborted, 1 = not */
			ok &= st_is(&ab[k], 0, 0) && (ab[k].cpl.cdw0 & 1) == (k == 1 ? 0u : 1u);
		}
		snprintf(what, sizeof(what), "what=abort api=%s", g_iau2 ? "abort_ext" : "abort_cid");
		verdict("F8", cas[k], what, &ab[k], rc_ab[k], ok);
	}
	if (!g_iau2) {
		spdk_nvme_ctrlr_register_timeout_callback(g_ctrlr, 0, 0, NULL, NULL);
	}
	return ctx_close(&c) != 0;
}

/* ---- F9: spdk_nvme_ctrlr_reset() with F9_N reads held at the drive, then F9_M new reads at once after it returns.
 * phase: 1 = before the reset returned, 2 = after it, 3 = inside the qpair's free (native vfio-user's trackers) */
#define F9_N 8
#define F9_M 4
static int
row_f9(void)
{
	const char *mode = getenv("SPDK_IAU2_RESET");
	struct ctx c = { .admin = true };
	struct io io[F9_N + F9_M];
	char what[32], cas[16];
	int rc[F9_N + F9_M], rrc, i;
	bool ok;

	snprintf(cas, sizeof(cas), "%s", !g_iau2 ? "native" : mode != NULL && strcmp(mode, "retry") == 0 ? "retry" :
		 "giveup");
	if (ctx_open(&c, false) != 0) {
		printf("IAU2_FUNC row=F9 case=open arm=%s ok=0\n", g_arm);
		return 1;
	}
	c.phase = 1;
	for (i = 0; i < F9_N; i++) {
		rc[i] = sub_read(&c, &io[i], (uint64_t)i * 8);
	}
	poll_ms(&c, 20);
	rrc = spdk_nvme_ctrlr_reset(g_ctrlr);
	c.phase = 2;
	printf("IAU2_FUNC_NOTE reset rc=%d done_before=%d\n", rrc, (int)(io[0].calls + io[1].calls));
	for (i = F9_N; i < F9_N + F9_M; i++) {
		rc[i] = sub_read(&c, &io[i], (uint64_t)i * 8);
	}
	wait_ios(&c, io, F9_N + F9_M, g_hold_ms * 2 + 3000);
	poll_ms(&c, 300);
	c.phase = 3;
	spdk_nvme_ctrlr_free_io_qpair(c.qp);	/* native vfio-user: the trackers the reset left end here */
	c.qp = NULL;
	for (i = 0; i < F9_N + F9_M; i++) {
		ok = rc[i] == 0 && io[i].calls == 1;
		if (g_iau2 && i < F9_N) {	/* D-043: IAU-held IOs Aborted - By Request (giveup) or run on (retry) */
			ok &= io[i].phase == 2 && (strcmp(cas, "retry") == 0 ? st_is(&io[i], 0, 0) : st_is(&io[i], 0, SC_ABORTED));
		} else if (g_iau2) {	/* a new IO: runs, or (12c deviation) refused BUSY and given up, Aborted - SQ Deletion */
			ok &= io[i].phase == 2 && (st_is(&io[i], 0, 0) || st_is(&io[i], 0, SPDK_NVME_SC_ABORTED_SQ_DELETION));
		}
		snprintf(what, sizeof(what), "io=%d %s phase=%d", i, i < F9_N ? "held" : "new", io[i].phase);
		verdict("F9", cas, what, &io[i], rc[i], ok);
	}
	ok = rrc == 0;
	printf("IAU2_FUNC row=F9 case=%s what=reset arm=%s rc=%d ok=%d\n", cas, g_arm, rrc, ok);
	g_fails += !ok;
	return ctx_close(&c) != 0;
}

/* ---- F11 share: two threads, each its own group and qpair on the one controller, F11_K reads at depth F11_D each;
 * every IO's callback exactly once */
#define F11_K 100000
#define F11_D 32
static void
share_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	struct io *io = arg;
	struct ctx *c = io->c;

	io->calls++;
	io->cpl = *cpl;
	c->done++;
	if (c->next < F11_K) {
		struct io *n = &c->ios[c->next];

		n->c = c;
		n->id = c->next;
		if (spdk_nvme_ns_cmd_read(g_ns, c->qp, c->buf, (uint64_t)c->next * 8 % 1000000, 1, share_cb, n, 0) == 0) {
			c->next++;
		}
	}
}

static int
share_fn(void *arg)
{
	struct ctx *c = arg;
	uint64_t t;
	uint32_t i;

	c->ios = calloc(F11_K, sizeof(*c->ios));
	if (c->ios == NULL || ctx_open(c, false) != 0) {
		c->left = UINT32_MAX;
		return 0;
	}
	for (i = 0; i < F11_D; i++) {
		c->ios[i].c = c;
		if (spdk_nvme_ns_cmd_read(g_ns, c->qp, c->buf, i * 8, 1, share_cb, &c->ios[i], 0) == 0) {
			c->next++;
		}
	}
	for (t = spdk_get_ticks(); c->done < F11_K && ms_since(t) < 60000;) {
		ctx_poll(c);
		while (c->next < F11_K && c->next - c->done < F11_D) {	/* refills a refused resubmit (-ENOMEM) */
			struct io *n = &c->ios[c->next];

			n->c = c;
			if (spdk_nvme_ns_cmd_read(g_ns, c->qp, c->buf, (uint64_t)c->next * 8 % 1000000, 1, share_cb, n, 0) != 0) {
				break;
			}
			c->next++;
		}
	}
	poll_ms(c, 300);
	ctx_close(c);
	return 0;
}

static int
row_f11share(void)
{
	struct ctx c[2] = { { .admin = true }, { .admin = false } };
	uint32_t k, i, once, dup, lost, err;
	bool ok;

	if (spdk_env_thread_launch_pinned(1, share_fn, &c[1]) != 0) {
		printf("IAU2_FUNC row=F11 case=share arm=%s what=launch ok=0\n", g_arm);
		return 1;
	}
	share_fn(&c[0]);
	spdk_env_thread_wait_all();
	for (k = 0; k < 2; k++) {
		once = dup = lost = err = 0;
		for (i = 0; c[k].ios != NULL && i < F11_K; i++) {
			once += c[k].ios[i].calls == 1;
			dup += c[k].ios[i].calls > 1;
			lost += c[k].ios[i].calls == 0;
			err += c[k].ios[i].calls != 0 && spdk_nvme_cpl_is_error(&c[k].ios[i].cpl);
		}
		ok = c[k].left != UINT32_MAX && once == F11_K && err == 0;
		printf("IAU2_FUNC row=F11 case=share what=core%u arm=%s ios=%u once=%u dup=%u lost=%u err=%u ok=%d\n", k, g_arm,
		       F11_K, once, dup, lost, err, ok);
		g_fails += !ok;
		free(c[k].ios);
	}
	return 0;
}

/* ---- F11 detach: core 1 frees its qpair with F11_N reads held at the drive while core 0 runs 3 rounds of F11_N
 * (held g_hold_ms each; a timeout callback keeps the IAU2 driver retrying them, D-042) */
#define F11_N 8
static struct io g_dio[F11_N];
static int g_drc[F11_N], g_dfree_rc;
static volatile int g_dgo;

static int
detach_fn(void *arg)
{
	struct ctx *c = arg;
	int i;

	if (ctx_open(c, false) != 0) {
		g_dfree_rc = -1;
		g_dgo = 2;
		return 0;
	}
	while (g_dgo == 0) {
	}
	c->phase = 1;
	for (i = 0; i < F11_N; i++) {
		g_drc[i] = sub_read(c, &g_dio[i], (uint64_t)i * 8 + 4096);
	}
	poll_ms(c, 20);
	c->phase = 2;	/* inside the free (IAU2: the drain; native: the tracker abort) */
	spdk_nvme_ctrlr_free_io_qpair(c->qp);
	c->qp = NULL;
	c->phase = 3;
	g_dfree_rc = ctx_close(c);
	g_dgo = 2;
	return 0;
}

static int
row_f11detach(void)
{
	struct ctx a = { .admin = true }, b = { .admin = false };
	struct io io[3 * F11_N];
	char what[48];
	int rc[3 * F11_N], i, r;
	bool ok;

	spdk_nvme_ctrlr_register_timeout_callback(g_ctrlr, 100000, 0, tcb, NULL);
	if (ctx_open(&a, false) != 0 || spdk_env_thread_launch_pinned(1, detach_fn, &b) != 0) {
		printf("IAU2_FUNC row=F11 case=detach arm=%s what=open ok=0\n", g_arm);
		return 1;
	}
	for (r = 0; r < 3; r++) {
		for (i = r * F11_N; i < (r + 1) * F11_N; i++) {
			rc[i] = sub_read(&a, &io[i], (uint64_t)i * 8);
		}
		if (r == 0) {
			g_dgo = 1;
		}
		wait_ios(&a, &io[r * F11_N], F11_N, g_hold_ms + 5000);
	}
	while (g_dgo != 2) {
		ctx_poll(&a);
	}
	spdk_env_thread_wait_all();
	poll_ms(&a, 300);
	for (i = 0; i < 3 * F11_N; i++) {
		ok = rc[i] == 0 && io[i].calls == 1 && st_is(&io[i], 0, 0);
		snprintf(what, sizeof(what), "core=0 io=%d", i);
		verdict("F11", "detach", what, &io[i], rc[i], ok);
	}
	for (i = 0; i < F11_N; i++) {	/* ended by the time the free returned; IAU2: given up in the drain (D-043) */
		ok = g_drc[i] == 0 && g_dio[i].calls == 1 && g_dio[i].phase == 2;
		if (g_iau2) {
			ok &= st_is(&g_dio[i], 0, SC_ABORTED) && g_dio[i].cpl.status.dnr == 1;
		}
		snprintf(what, sizeof(what), "core=1 io=%d phase=%d", i, g_dio[i].phase);
		verdict("F11", "detach", what, &g_dio[i], g_drc[i], ok);
	}
	ok = g_dfree_rc == 0;
	printf("IAU2_FUNC row=F11 case=detach what=core1_destroy arm=%s rc=%d tcb=%d ok=%d\n", g_arm, g_dfree_rc, g_tcb, ok);
	g_fails += !ok;
	spdk_nvme_ctrlr_register_timeout_callback(g_ctrlr, 0, 0, NULL, NULL);
	return ctx_close(&a) != 0;
}

/* ---- MIX: timed throughput, g_depth commands in flight on one core for g_secs (after a 2 s warmup), every second command
 * a flush (mix rf) or a deallocate (mix rd), the others 4 KiB reads. Prints IOPS and ns/IO (window time / IOs: one core
 * polls all the time, so this is core time per IO) and the exactly-once count (every submission completes, none twice).
 * Deallocate ends in an error on the null bdev (F4), so the rd mix measures the error path too (err= counts it). */
struct mslot {
	struct io	io;
	struct mix	*m;
};

struct mix {
	struct ctx	c;
	struct mslot	*s;
	uint64_t	sub, done, dup, err, subfail;
	bool		stop, dsm;
};

static struct spdk_nvme_dsm_range g_mr = { .length = 8, .starting_lba = 16 };

static void mix_cb(void *arg, const struct spdk_nvme_cpl *cpl);

static void
mix_submit(struct mslot *s)
{
	struct mix *m = s->m;
	int rc;

	s->io.calls = 0;
	if ((m->sub++ & 1) == 0) {
		rc = spdk_nvme_ns_cmd_read(g_ns, m->c.qp, m->c.buf, (m->sub * 8) & 0xfffff, 1, mix_cb, s, 0);
	} else if (m->dsm) {
		rc = spdk_nvme_ns_cmd_dataset_management(g_ns, m->c.qp, SPDK_NVME_DSM_ATTR_DEALLOCATE, &g_mr, 1, mix_cb, s);
	} else {
		rc = spdk_nvme_ns_cmd_flush(g_ns, m->c.qp, mix_cb, s);
	}
	if (rc != 0) {
		m->sub--;
		m->subfail++;
	}
}

static void
mix_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	struct mslot *s = arg;
	struct mix *m = s->m;

	m->dup += s->io.calls++ > 0;
	m->done++;
	m->err += spdk_nvme_cpl_is_error(cpl);
	if (!m->stop) {
		mix_submit(s);
	}
}

static int
row_mix(const char *mixname, uint32_t depth, uint32_t secs)
{
	struct mix m = { .c = { .admin = true }, .dsm = strcmp(mixname, "rd") == 0 };
	uint64_t t0, t1, w0, d0, ios;
	uint32_t i;
	bool ok;

	if (ctx_open(&m.c, false) != 0 || (m.s = calloc(depth, sizeof(*m.s))) == NULL) {
		printf("IAU2_FUNC row=MIX case=%s what=open arm=%s ok=0\n", mixname, g_arm);
		return 1;
	}
	for (i = 0; i < depth; i++) {
		m.s[i].m = &m;
		m.s[i].io.c = NULL;
		mix_submit(&m.s[i]);
	}
	for (t0 = spdk_get_ticks(); ms_since(t0) < 2000;) {	/* warmup */
		ctx_poll(&m.c);
	}
	d0 = m.done;
	w0 = spdk_get_ticks();
	while (ms_since(w0) < (uint64_t)secs * 1000) {
		ctx_poll(&m.c);
	}
	ios = m.done - d0;
	t1 = spdk_get_ticks();
	m.stop = true;
	for (t0 = spdk_get_ticks(); m.done < m.sub && ms_since(t0) < 5000;) {
		ctx_poll(&m.c);
	}
	ok = m.dup == 0 && m.done == m.sub && m.subfail == 0 && ios > 0;
	printf("IAU2_FUNC row=MIX case=%s arm=%s depth=%u secs=%u ios=%" PRIu64 " iops=%.0f ns_io=%.2f sub=%" PRIu64
	       " done=%" PRIu64 " dup=%" PRIu64 " lost=%" PRIu64 " err=%" PRIu64 " subfail=%" PRIu64 " ok=%d\n", mixname, g_arm,
	       depth, secs, ios, (double)ios * g_hz / (t1 - w0), (double)(t1 - w0) * 1e9 / g_hz / ios, m.sub, m.done, m.dup,
	       m.sub - m.done, m.err, m.subfail, ok);
	g_fails += !ok;
	free(m.s);
	return ctx_close(&m.c) != 0;
}

int
main(int argc, char **argv)
{
	struct spdk_env_opts eo;
	struct spdk_nvme_ctrlr_opts co;
	const char *trid = NULL, *mask = "0x1", *row, *v;
	const char *mixname = "rf";
	uint32_t depth = 32, secs = 10;
	int ch, mem = 2048, rc;

	while ((ch = getopt(argc, argv, "r:c:H:s:m:d:T:")) != -1) {
		switch (ch) {
		case 'r': trid = optarg; break;
		case 'c': mask = optarg; break;
		case 'H': g_hold_ms = (uint32_t)strtoul(optarg, NULL, 10); break;
		case 's': mem = atoi(optarg); break;
		case 'm': mixname = optarg; break;
		case 'd': depth = (uint32_t)strtoul(optarg, NULL, 10); break;
		case 'T': secs = (uint32_t)strtoul(optarg, NULL, 10); break;
		default: return 2;
		}
	}
	if (trid == NULL || optind != argc - 1) {
		fprintf(stderr, "usage: %s -r TRID [-c MASK] [-H hold_ms] [-s mem_mb] "
			"f4|f7cb|f7nocb|f8|f9|f11share|f11detach|mix [-m rf|rd] [-d depth] [-T secs]\n", argv[0]);
		return 2;
	}
	row = argv[optind];
	setvbuf(stdout, NULL, _IOLBF, 0);	/* every verdict reaches the log even if a check crashes */
	v = getenv("SPDK_IAU2");
	g_iau2 = v != NULL && strcmp(v, "1") == 0;
	g_arm = getenv("IAU2_FUNC_ARM") != NULL ? getenv("IAU2_FUNC_ARM") : g_iau2 ? "IAU2" : "native";
	eo.opts_size = sizeof(eo);
	spdk_env_opts_init(&eo);
	eo.name = "iau2_func";
	eo.core_mask = mask;
	eo.no_huge = true;	/* as the harness runs perf (--no-huge, memfd-backed) */
	eo.mem_size = mem;
	if (spdk_env_init(&eo) != 0) {
		fprintf(stderr, "spdk_env_init failed\n");
		return 1;
	}
	g_hz = spdk_get_ticks_hz();
	if (spdk_nvme_transport_id_parse(&g_trid, trid) != 0) {
		fprintf(stderr, "bad trid %s\n", trid);
		return 2;
	}
	spdk_nvme_ctrlr_get_default_ctrlr_opts(&co, sizeof(co));
	g_ctrlr = spdk_nvme_connect(&g_trid, &co, sizeof(co));
	if (g_ctrlr == NULL || (g_ns = spdk_nvme_ctrlr_get_ns(g_ctrlr, spdk_nvme_ctrlr_get_first_active_ns(g_ctrlr))) == NULL) {
		fprintf(stderr, "connect to %s failed\n", trid);
		return 1;
	}
	if (strcmp(row, "f4") == 0) {
		rc = row_f4();
	} else if (strcmp(row, "f7cb") == 0 || strcmp(row, "f7nocb") == 0) {
		rc = row_f7(strcmp(row, "f7cb") == 0);
	} else if (strcmp(row, "f8") == 0) {
		rc = row_f8();
	} else if (strcmp(row, "f9") == 0) {
		rc = row_f9();
	} else if (strcmp(row, "f11share") == 0) {
		rc = row_f11share();
	} else if (strcmp(row, "f11detach") == 0) {
		rc = row_f11detach();
	} else if (strcmp(row, "mix") == 0) {
		rc = row_mix(mixname, depth, secs);
	} else {
		fprintf(stderr, "unknown row %s\n", row);
		rc = 2;
	}
	spdk_nvme_detach(g_ctrlr);
	g_fails += rc != 0;
	printf("IAU2_FUNC_END row=%s arm=%s fails=%d\n", row, g_arm, g_fails);
	spdk_env_fini();
	return g_fails != 0;
}
