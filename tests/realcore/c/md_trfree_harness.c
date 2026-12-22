/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * F3 tracker-free Mode D host harness.
 *
 * Links the patched spdk/lib/nvme/nvme_pcie_common.c (unmodified) with md_trfree_stubs.c and a
 * model Mode D device: the device fetches the 40 B descriptors the doorbell published from the
 * descriptor ring at CQ/SQ IOVA registers the host wrote at construct, and writes 32 B records
 * (w0 = descriptor w4, w1 = descriptor w3, w2 = cpl_lo, w3 = cpl_hi with the cid at [47:32], the
 * status at [63:49] (success unless g_plan says otherwise) and the ring phase at bit 48, published
 * last) into the record ring, exactly like the RTL, gem5 and the vfio-user target.  Like the target,
 * it reads only the descriptor ring: a request the host puts on the classic NVMe SQ is never seen
 * (it can only be aborted).
 *
 * Every case runs in its own forked child (the library reads its env switches once per process)
 * with stderr captured to a file, so evidence lines can be checked.  Output: one line per case and
 * "md_trfree: N/29 PASS"; exit status 0 only if all pass.  Run one case: md_trfree <1..29>.
 * Cases 1-7 are the F3 brief; 8-12 are the F3 review probes (max_completions 1, abort from a
 * completion callback, nested abort, a timeout callback aborting mid-walk, reset before abort);
 * 13 is the expected behaviour on a stale record after an abort whose callback resubmits (ABA).
 * 14-19 are IAU-next P2.1, the stock completion-error semantics on the Mode D path: retry on the
 * same cid, DNR / non-retryable delivery, retries exhausted, print control, completion-side error
 * injection, and an error record under max_completions = 1; 20 pins the documented deviation (an
 * injection armed inside a completion callback applies from the next poll) and 21 is an error
 * record while an injection is armed.
 * 22-29 are IAU-next P3, the IAU-engine registration hook (QCFG, DESC_TAIL doorbell, CQ sink, split
 * SQ) at construct: bind and IO through DESC_TAIL only, the Mode D gate (and the Mode C qid bound),
 * forced trackers, a P2.1 re-issue ringing DESC_TAIL, the refusals (no or a second active namespace,
 * a ring-IOVA register missing, shadow doorbells, CMB or caller SQ memory, qid past the IAU page
 * tables), classic SQEs kept in the host-private SQ half, the exact SPDK_IAU_ENGINE=1 switch, and two
 * engine-bound qpairs on one controller.  In these cases the model device is the IAU engine: it reads
 * the full 4 KiB IAU page and watches DESC_TAIL[qid], never the SSD's doorbells.
 */
#include "spdk/stdinc.h"
#include "nvme_internal.h"
#include "nvme_pcie_internal.h"
#include <sys/resource.h>
#include <sys/wait.h>

/* ------------------------------------------------------------------ failure reporting */
static char g_errpath[512];

static void
dump_stderr_tail(void)
{
	char line[512];
	char ring[20][512];
	uint32_t n = 0, i;
	FILE *f;

	fflush(stderr);
	f = fopen(g_errpath, "r");
	if (f == NULL) {
		return;
	}
	while (fgets(line, sizeof(line), f) != NULL) {
		snprintf(ring[n % 20], sizeof(ring[0]), "%s", line);
		n++;
	}
	fclose(f);
	printf("    --- last %u stderr lines ---\n", n < 20 ? n : 20);
	for (i = n < 20 ? 0 : n - 20; i < n; i++) {
		printf("    | %s", ring[i % 20]);
	}
}

#define CHECK(c) do { if (!(c)) { printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
			dump_stderr_tail(); fflush(stdout); _exit(1); } } while (0)

static void
capture_stderr(void)
{
	const char *td = getenv("TMPDIR");
	int fd;

	snprintf(g_errpath, sizeof(g_errpath), "%s/md_trfree_err_XXXXXX", td && td[0] ? td : "/tmp");
	fd = mkstemp(g_errpath);
	if (fd < 0) {
		printf("    FAIL mkstemp(%s)\n", g_errpath);
		_exit(1);
	}
	fflush(stderr);
	dup2(fd, 2);
	close(fd);
}

/* number of captured stderr lines containing needle */
static int
stderr_lines(const char *needle)
{
	char line[1024];
	int n = 0;
	FILE *f;

	fflush(stderr);
	f = fopen(g_errpath, "r");
	if (f == NULL) {
		return -1;
	}
	while (fgets(line, sizeof(line), f) != NULL) {
		n += strstr(line, needle) != NULL;
	}
	fclose(f);
	return n;
}

/* ------------------------------------------------------------------ models needing SPDK structs */
extern uint64_t g_md_now;
extern long g_md_live_allocs;
static struct spdk_nvme_ctrlr_process *g_md_proc;
static uint32_t g_md_print_cmd, g_md_print_cpl;

struct spdk_nvme_ctrlr_process *
nvme_ctrlr_get_current_process(struct spdk_nvme_ctrlr *ctrlr)
{
	return g_md_proc;
}

void
spdk_nvme_qpair_print_command(struct spdk_nvme_qpair *qpair, struct spdk_nvme_cmd *cmd)
{
	g_md_print_cmd++;
}

void
spdk_nvme_qpair_print_completion(struct spdk_nvme_qpair *qpair, struct spdk_nvme_cpl *cpl)
{
	g_md_print_cpl++;
}

int32_t
spdk_nvme_qpair_process_completions(struct spdk_nvme_qpair *qpair, uint32_t max_completions)
{
	int32_t rc;

	qpair->in_completion_context = 1;
	rc = nvme_pcie_qpair_process_completions(qpair, max_completions);
	qpair->in_completion_context = 0;
	return rc;
}

/* spdk/lib/nvme/nvme_qpair.c logic */
bool
nvme_completion_is_retry(const struct spdk_nvme_cpl *cpl)
{
	switch ((int)cpl->status.sct) {
	case SPDK_NVME_SCT_GENERIC:
		switch ((int)cpl->status.sc) {
		case SPDK_NVME_SC_NAMESPACE_NOT_READY:
		case SPDK_NVME_SC_FORMAT_IN_PROGRESS:
			return !cpl->status.dnr;
		default:
			return false;
		}
	case SPDK_NVME_SCT_PATH:
		return cpl->status.sc == SPDK_NVME_SC_INTERNAL_PATH_ERROR && !cpl->status.dnr;
	default:
		return false;
	}
}

/* spdk/lib/nvme/nvme.c logic (IO qpairs only) */
int
nvme_request_check_timeout(struct nvme_request *req, uint16_t cid,
			   struct spdk_nvme_ctrlr_process *active_proc, uint64_t now_tick)
{
	struct spdk_nvme_qpair *qpair = req->qpair;

	CHECK(active_proc->timeout_cb_fn != NULL);
	CHECK(!nvme_qpair_is_admin_queue(qpair));
	if (req->timed_out || req->submit_tick == 0) {
		return 0;
	}
	if (req->pid != g_spdk_nvme_pid) {
		return 0;
	}
	if (req->submit_tick + active_proc->timeout_io_ticks > now_tick) {
		return 1;
	}
	req->timed_out = true;
	active_proc->timeout_cb_fn(active_proc->timeout_cb_arg, qpair->ctrlr, qpair, cid);
	return 0;
}

/* ------------------------------------------------------------------ fixtures */
#define QID	1
#define QS	256	/* io_queue_size: max_completions_cap 64, num_trackers 192, F = 176 */
#define NTR	(QS - QS / 4)
#define NREQ	600
#define MAXIO	20000

enum io_kind { K_CONTIG, K_SGL2, K_MD, K_FLUSH, K_BIG };

struct io_ctx {
	struct nvme_request	*req;
	uint16_t		cid;
	uint8_t			kind;
	uint8_t			submitted;
	uint32_t		ncb;
	uint8_t			sct, sc, dnr;
	uint16_t		cpl_cid;
};

static struct io_ctx g_io[MAXIO];
static uint32_t g_cb_total;
static uint32_t g_next_id, g_total;	/* ids to submit from callbacks */
static uint32_t g_resub_left;		/* abort test: IOs abort callbacks still submit */
static void (*g_hook)(struct io_ctx *c);
static uint8_t g_set_submit_tick;
static uint32_t g_sgl_calls;
static struct io_ctx *g_cb_order[MAXIO];

static struct nvme_pcie_ctrlr *g_pc;
static struct nvme_pcie_qpair *g_pq;
static struct nvme_request *g_reqpool;
#define REQ_STRIDE	((sizeof(struct nvme_request) + 63) & ~(size_t)63)
static uint8_t g_buf[256 * 1024] __attribute__((aligned(4096)));
static uint8_t g_mdbuf[4096] __attribute__((aligned(64)));
static long g_allocs_before;

/* device side; g_db (the SSD's doorbells) covers qid 0..64, so case 26's qid 64 stays in bounds */
static uint32_t g_db[2 * 65];
static uint64_t g_sq_iova[64], g_cq_iova[64];
extern uint32_t g_md_first_ns, g_md_next_ns;
/* P3 cases 22-26: the full 4 KiB IAU page (BAR0 0x5000) as nvme_vfio_user.c maps it; the default
 * 512 B tables would not hold DESC_TAIL / CQDB_SINK / QCFG.  g_dev_engine: the model device is the
 * IAU engine (reads DESC_TAIL[qid], not the SSD's SQ doorbell).  g_make_qid: qid for make_qpair. */
static uint64_t g_iau_page[512] __attribute__((aligned(4096)));
static uint64_t *g_page_override;
static int g_dev_engine;
static uint16_t g_make_qid = QID;
static uint8_t g_drop_iova_regs;	/* case 26: bit 0 / bit 1 = no SQ-desc / CQ-rec IOVA register */
/* case 26: shadow doorbells on, SQs in a model CMB, caller-provided SQ memory; case 29: next
 * construct_qpair() reuses the controller */
static uint8_t g_shadow_db, g_use_cmb, g_keep_ctrlr;
static void *g_user_sq;
static uint32_t g_shadow_buf[2 * 65];
static uint8_t g_cmb_buf[64 * 1024] __attribute__((aligned(4096)));
/* the split SQ of an engine-bound qpair: [host-private classic SQ | SSD SQ], each half this size */
#define SQ_HALF	(QS * 64)

/* the IAU-page register at BAR0 offset off (in g_iau_page) */
static volatile uint32_t *
page_u32(uint32_t off)
{
	return (volatile uint32_t *)((uint8_t *)g_iau_page + (off - SQ_DESC_RING_IOVA_OFFSET));
}

static volatile uint64_t *
page_u64(uint32_t off)
{
	return (volatile uint64_t *)((uint8_t *)g_iau_page + (off - SQ_DESC_RING_IOVA_OFFSET));
}

/* the device's view of the ring IOVAs the host published and of the tail doorbell it watches */
static uint64_t
dev_sq_ring_iova(void)
{
	return g_page_override != NULL ? page_u64(SQ_DESC_RING_IOVA_OFFSET)[QID] : g_sq_iova[QID];
}

static uint64_t
dev_cq_ring_iova(void)
{
	return g_page_override != NULL ? page_u64(CQ_REC_RING_IOVA_OFFSET)[QID] : g_cq_iova[QID];
}

static uint32_t
dev_sq_doorbell(void)
{
	return g_dev_engine ? page_u32(IAU_DESC_TAIL_OFFSET)[QID] : g_db[2 * QID];
}

/* nonzero if any SSD SQ/CQ doorbell (qid 0..64) was ever written */
static int
ssd_doorbells_written(void)
{
	uint32_t i;

	for (i = 0; i < sizeof(g_db) / sizeof(g_db[0]); i++) {
		if (g_db[i] != 0) {
			return 1;
		}
	}
	return 0;
}

/* number of nonzero entries in an IAU-page table of n words of size sz at BAR0 offset off */
static uint32_t
page_nonzero(uint32_t off, uint32_t sz, uint32_t n)
{
	uint32_t i, k = 0;

	for (i = 0; i < n; i++) {
		k += sz == 8 ? page_u64(off)[i] != 0 : page_u32(off)[i] != 0;
	}
	return k;
}

struct dev_rec {
	uint64_t w0, w1;
	uint16_t cid;
	uint16_t status;	/* P2.1: NVMe status word without the phase bit (0 = success) */
};
static struct {
	uint32_t	dev_tail, rec_tail;
	uint8_t		rec_phase;
	struct dev_rec	pend[QS];
	uint32_t	npend;
	uint8_t		busy[65536];
	struct io_ctx	*emit_order[MAXIO];
	uint32_t	nemit;
} g_dev;

/* P2.1: per-IO device error plan, keyed by io id: the first fail_left executions of the IO
 * complete with status word fail_st, later ones with success; fetched counts executions. */
static struct {
	uint8_t		fail_left;
	uint16_t	fail_st;
	uint32_t	fetched;
} g_plan[MAXIO];

static uint16_t
st_word(uint8_t sct, uint8_t sc, uint8_t dnr)
{
	return (uint16_t)(((uint16_t)sc << 1) | ((uint16_t)(sct & 0x7u) << 9) |
			  ((uint16_t)(dnr & 0x1u) << 15));
}

static uint64_t g_rnd = 0x9E3779B97F4A7C15ull;
static uint32_t
rnd(void)
{
	g_rnd ^= g_rnd << 13;
	g_rnd ^= g_rnd >> 7;
	g_rnd ^= g_rnd << 17;
	return (uint32_t)(g_rnd >> 11);
}

static void
sgl_reset(void *cb_arg, uint32_t offset)
{
	g_sgl_calls++;
}

static int
sgl_next(void *cb_arg, void **address, uint32_t *length)
{
	g_sgl_calls++;
	*address = g_buf;
	*length = 4096;
	return 0;
}

static void
io_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	struct io_ctx *c = arg;

	CHECK(c >= g_io && c < g_io + MAXIO && c->submitted);
	c->ncb++;
	c->sct = cpl->status.sct;
	c->sc = cpl->status.sc;
	c->dnr = cpl->status.dnr;
	c->cpl_cid = cpl->cid;
	CHECK(cpl->cid == c->cid);	/* the completion carries this request's own cid */
	CHECK(g_cb_total < MAXIO);
	g_cb_order[g_cb_total++] = c;
	if (g_hook != NULL) {
		g_hook(c);
	}
}

static void
setup_ctrlr(void)
{
	g_pc = calloc(1, sizeof(*g_pc));
	CHECK(g_pc != NULL);
	g_pc->ctrlr.trid.trtype = SPDK_NVME_TRANSPORT_VFIOUSER;	/* IOVA = VA, no spdk_vtophys */
	g_pc->ctrlr.page_size = 4096;
	g_pc->ctrlr.opts.transport_retry_count = 4;
	g_pc->ctrlr.state = NVME_CTRLR_STATE_READY;
	g_pc->doorbell_base = g_db;
	g_pc->doorbell_stride_u32 = 1;
	g_pc->uncore_sq_desc_iova_reg = g_sq_iova;
	g_pc->uncore_cq_rec_iova_reg = g_cq_iova;
	if (g_page_override != NULL) {
		g_pc->uncore_sq_desc_iova_reg = g_page_override;
		g_pc->uncore_cq_rec_iova_reg = g_page_override + (CQ_REC_RING_IOVA_OFFSET - SQ_DESC_RING_IOVA_OFFSET) / 8;
	}
	if (g_drop_iova_regs & 1) {
		g_pc->uncore_sq_desc_iova_reg = NULL;
	}
	if (g_drop_iova_regs & 2) {
		g_pc->uncore_cq_rec_iova_reg = NULL;
	}
	if (g_shadow_db) {
		g_pc->ctrlr.shadow_doorbell = g_shadow_buf;
	}
	if (g_use_cmb) {
		g_pc->ctrlr.opts.use_cmb_sqs = true;
		g_pc->cmb.bar_va = g_cmb_buf;
		g_pc->cmb.bar_pa = 0x100000000ull;
		g_pc->cmb.size = sizeof(g_cmb_buf);
	}
	g_spdk_nvme_pid = getpid();
}

static void
dev_reset(void)
{
	memset(&g_dev, 0, sizeof(g_dev));
	g_dev.rec_phase = 1;
}

/* build and construct a qpair (qid g_make_qid); on a construct error destroy it as
 * nvme_pcie_ctrlr_create_io_qpair() does and return the error */
static int
construct_qpair(int delay_cmd_submit)
{
	struct spdk_nvme_io_qpair_opts o;
	struct nvme_pcie_qpair *pq;
	uint32_t i;
	int rc;

	if (!g_keep_ctrlr) {
		setup_ctrlr();
	}
	g_allocs_before = g_md_live_allocs;
	pq = spdk_zmalloc(sizeof(*pq), 64, NULL, SPDK_ENV_NUMA_ID_ANY, SPDK_MALLOC_SHARE);
	CHECK(pq != NULL);
	pq->num_entries = QS;
	pq->flags.delay_cmd_submit = delay_cmd_submit;
	pq->pcie_state = NVME_PCIE_QPAIR_READY;
	pq->qpair.id = g_make_qid;
	pq->qpair.ctrlr = &g_pc->ctrlr;
	STAILQ_INIT(&pq->qpair.free_req);
	STAILQ_INIT(&pq->qpair.queued_req);
	STAILQ_INIT(&pq->qpair.aborting_queued_req);
	STAILQ_INIT(&pq->qpair.err_req_head);
	TAILQ_INIT(&pq->qpair.err_cmd_head);
	/* as nvme_qpair_init() lays them out: 64 B aligned on a 64 B-padded stride (the classic SQE copy,
	 * nvme_pcie_copy_command(), loads req->cmd with aligned 16 B loads) */
	g_reqpool = aligned_alloc(64, NREQ * REQ_STRIDE);
	CHECK(g_reqpool != NULL);
	memset(g_reqpool, 0, NREQ * REQ_STRIDE);
	for (i = 0; i < NREQ; i++) {
		struct nvme_request *r = (struct nvme_request *)((uint8_t *)g_reqpool + i * REQ_STRIDE);

		r->qpair = &pq->qpair;
		STAILQ_INSERT_HEAD(&pq->qpair.free_req, r, stailq);
	}
	pq->stat = calloc(1, sizeof(*pq->stat));
	CHECK(pq->stat != NULL);
	memset(&o, 0, sizeof(o));
	o.io_queue_size = QS;
	o.io_queue_requests = NREQ;
	o.sq.vaddr = g_user_sq;
	rc = nvme_pcie_qpair_construct(&pq->qpair, &o);
	if (rc != 0) {
		nvme_pcie_qpair_destroy(&pq->qpair);
		CHECK(g_md_live_allocs == g_allocs_before);
		free(g_reqpool);
		return rc;
	}
	nvme_qpair_set_state(&pq->qpair, NVME_QPAIR_ENABLED);
	dev_reset();
	g_pq = pq;
	return 0;
}

static struct nvme_pcie_qpair *
make_qpair(int delay_cmd_submit)
{
	CHECK(construct_qpair(delay_cmd_submit) == 0);
	return g_pq;
}

static void
destroy_qpair(void)
{
	nvme_pcie_qpair_destroy(&g_pq->qpair);
	/* every spdk_zmalloc of construct (rings, trackers, pool, md arrays, the qpair) is freed */
	CHECK(g_md_live_allocs == g_allocs_before);
	free(g_reqpool);
	g_pq = NULL;
}

static uint32_t
free_tr_count(void)
{
	struct nvme_tracker *tr;
	uint32_t n = 0;

	TAILQ_FOREACH(tr, &g_pq->free_tr, tq_list) {
		CHECK(tr->cid >= g_pq->md_fast_cids);	/* the tracker free list holds tracker cids only */
		CHECK(tr->req == NULL);
		n++;
	}
	return n;
}

static uint32_t
md_inflight_count(void)
{
	uint32_t n = 0, i;

	for (i = 0; i < g_pq->md_fast_cids; i++) {
		n += g_pq->md_inflight[i] != NULL;
	}
	return n;
}

/* quiescent-state invariants: nothing in flight, every cid back where it belongs */
static void
check_idle(void)
{
	uint8_t seen[65536];
	uint32_t i, F = g_pq->md_fast_cids;

	CHECK(g_pq->qpair.queue_depth == 0);
	CHECK(TAILQ_EMPTY(&g_pq->outstanding_tr));
	CHECK(free_tr_count() == NTR - F);
	if (F != 0) {
		CHECK(md_inflight_count() == 0);
		CHECK(g_pq->md_cid_top == F);
		memset(seen, 0, sizeof(seen));
		for (i = 0; i < F; i++) {
			uint16_t cid = g_pq->md_cid_stack[i];

			CHECK(cid < F && !seen[cid]);	/* the stack is a permutation of [0, F) */
			seen[cid] = 1;
		}
	}
	CHECK(g_pq->qpair.num_outstanding_reqs == 0);
}

static int
submit_io(uint32_t id, enum io_kind kind)
{
	struct io_ctx *c = &g_io[id];
	struct nvme_payload p;
	struct nvme_request *req;
	uint32_t size = 4096, md_size = 0;
	uint8_t opc = SPDK_NVME_OPC_READ;
	int rc;

	CHECK(id < MAXIO && !c->submitted);
	switch (kind) {
	case K_CONTIG:
		p = NVME_PAYLOAD_CONTIG(g_buf, NULL);
		break;
	case K_SGL2:	/* two 4 KiB segments */
		p = NVME_PAYLOAD_SGL(sgl_reset, sgl_next, c, NULL);
		size = 8192;
		break;
	case K_MD:	/* separate metadata buffer */
		p = NVME_PAYLOAD_CONTIG(g_buf, g_mdbuf);
		md_size = 8;
		break;
	case K_FLUSH:	/* non read/write: classic SQE */
		p = NVME_PAYLOAD_CONTIG(NULL, NULL);
		size = 0;
		opc = SPDK_NVME_OPC_FLUSH;
		break;
	case K_BIG:	/* > 128 KiB: classic SQE with a PRP list */
	default:
		p = NVME_PAYLOAD_CONTIG(g_buf, NULL);
		size = 256 * 1024;
		break;
	}
	req = nvme_allocate_request(&g_pq->qpair, &p, size, md_size, io_cb, c);
	CHECK(req != NULL);
	req->cmd.opc = opc;
	req->cmd.nsid = 1;
	req->cmd.cdw10 = id;
	req->cmd.cdw11 = 0;
	req->cmd.cdw12 = size ? size / 512 - 1 : 0;
	if (g_set_submit_tick) {	/* what nvme_qpair.c does before the transport submit */
		req->submit_tick = g_md_now;
		req->timed_out = false;
	}
	memset(c, 0, sizeof(*c));
	c->req = req;
	c->kind = kind;
	c->submitted = 1;
	rc = nvme_pcie_qpair_submit_request(&g_pq->qpair, req);
	if (rc != 0) {
		c->submitted = 0;
		nvme_free_request(req);
		return rc;
	}
	c->cid = req->cmd.cid;
	return 0;
}

static int32_t
host_poll(void)
{
	int32_t rc = spdk_nvme_qpair_process_completions(&g_pq->qpair, 0);

	CHECK(rc >= 0);
	return rc;
}

/* fetch every descriptor the doorbell published; validates the descriptor against the request */
static void
dev_fetch(void)
{
	struct nvme_uncore_sq_desc_d *ring = (void *)(uintptr_t)dev_sq_ring_iova();
	uint32_t db = dev_sq_doorbell();
	uint16_t F = g_pq->md_fast_cids;

	CHECK(ring == (void *)g_pq->sq_desc_ring && db < QS);
	while (g_dev.dev_tail != db) {
		struct nvme_uncore_sq_desc_d d = ring[g_dev.dev_tail];
		uint16_t cid = (uint16_t)(d.w0 >> 32);
		struct io_ctx *c = (struct io_ctx *)(uintptr_t)d.w3;

		CHECK(c >= g_io && c < g_io + MAXIO && c->submitted && c->ncb == 0);
		CHECK(c->cid == cid);
		CHECK(!g_dev.busy[cid]);		/* a cid is never in flight twice */
		g_dev.busy[cid] = 1;
		CHECK((uint8_t)(d.w0 >> 56) == c->req->cmd.opc && (uint32_t)d.w1 == c->req->cmd.cdw10);
		if (cid < F) {				/* tracker-free: w4 = request, no cookie */
			CHECK(d.w4 == (uint64_t)(uintptr_t)c->req && d.w2 == 0);
		} else {				/* tracker: w4 = cb_fn, w2 = tracker */
			CHECK(d.w4 == (uint64_t)(uintptr_t)io_cb);
			CHECK(d.w2 == (uint64_t)(uintptr_t)&g_pq->tr[cid] && g_pq->tr[cid].req == c->req);
		}
		CHECK(g_dev.npend < QS);
		g_dev.pend[g_dev.npend].w0 = d.w4;	/* echo w4 -> w0 */
		g_dev.pend[g_dev.npend].w1 = d.w3;	/* echo w3 -> w1 */
		g_dev.pend[g_dev.npend].cid = cid;
		g_dev.pend[g_dev.npend].status = 0;
		g_plan[c - g_io].fetched++;		/* P2.1: one execution of this IO */
		if (g_plan[c - g_io].fail_left != 0) {
			g_plan[c - g_io].fail_left--;
			g_dev.pend[g_dev.npend].status = g_plan[c - g_io].fail_st;
		}
		g_dev.npend++;
		g_dev.dev_tail = (g_dev.dev_tail + 1) % QS;
	}
}

static void
dev_write_rec(const struct dev_rec *r)
{
	volatile uint64_t *ring = (volatile uint64_t *)(uintptr_t)dev_cq_ring_iova();
	uint32_t s = g_dev.rec_tail;
	uint64_t hi = ((uint64_t)r->cid << 32) | ((uint64_t)QID << 16) | (g_dev.dev_tail & 0xFFFFu);

	CHECK(ring == (volatile uint64_t *)g_pq->cq_rec_ring);
	hi |= (uint64_t)r->status << 48;	/* P2.1: status [63:49] (0 = success); its bit 48 is 0 */
	hi |= (uint64_t)g_dev.rec_phase << 48;	/* bit 48 = ring phase */
	ring[s * 4 + 0] = r->w0;
	ring[s * 4 + 1] = r->w1;
	ring[s * 4 + 2] = 0;			/* cdw0 + rsvd */
	__atomic_thread_fence(__ATOMIC_RELEASE);
	ring[s * 4 + 3] = hi;			/* phase word last */
	if (++g_dev.rec_tail == QS) {
		g_dev.rec_tail = 0;
		g_dev.rec_phase ^= 1;
	}
	g_dev.busy[r->cid] = 0;
	CHECK(g_dev.nemit < MAXIO);
	g_dev.emit_order[g_dev.nemit++] = (struct io_ctx *)(uintptr_t)r->w1;
}

/* emit up to n pending completions, oldest first */
static void
dev_emit_fifo(uint32_t n)
{
	uint32_t i;

	if (n > g_dev.npend) {
		n = g_dev.npend;
	}
	for (i = 0; i < n; i++) {
		dev_write_rec(&g_dev.pend[i]);
	}
	memmove(&g_dev.pend[0], &g_dev.pend[n], (g_dev.npend - n) * sizeof(g_dev.pend[0]));
	g_dev.npend -= n;
}

/* emit up to n pending completions in random order */
static void
dev_emit_random(uint32_t n)
{
	while (n-- > 0 && g_dev.npend > 0) {
		uint32_t k = rnd() % g_dev.npend;

		dev_write_rec(&g_dev.pend[k]);
		g_dev.pend[k] = g_dev.pend[--g_dev.npend];
	}
}

/* SQ deleted: the device forgets every fetched, uncompleted command */
static void
dev_drop(void)
{
	uint32_t i;

	for (i = 0; i < g_dev.npend; i++) {
		g_dev.busy[g_dev.pend[i].cid] = 0;
	}
	g_dev.npend = 0;
}

/* drive the host and the device until `want` callbacks ran */
static void
run_until(uint32_t want, uint32_t max_qd, int random_order)
{
	uint32_t iter = 0;

	while (g_cb_total < want) {
		host_poll();
		CHECK(g_pq->qpair.queue_depth <= max_qd);
		dev_fetch();
		if (random_order) {
			dev_emit_random(1 + rnd() % 48);
		} else {
			dev_emit_fifo(1 + rnd() % 48);
		}
		CHECK(++iter < 1000000);
	}
	host_poll();
}

static void
hook_resubmit(struct io_ctx *c)
{
	if (g_next_id < g_total) {
		CHECK(submit_io(g_next_id++, K_CONTIG) == 0);
	}
}

static void
mode_d_env(void)
{
	setenv("SPDK_UNCORE_MODE_C", "1", 1);
	setenv("SPDK_UNCORE_MODE_D", "1", 1);
	unsetenv("SPDK_UNCORE_MODE_E");
	unsetenv("SPDK_MD_TRACKERS");
	unsetenv("SPDK_IAU_ENGINE");
}

/* P3: Mode D bound to the IAU engine; the model device is the engine and sees the full IAU page */
static void
engine_env(void)
{
	mode_d_env();
	setenv("SPDK_IAU_ENGINE", "1", 1);
	g_page_override = g_iau_page;
	g_dev_engine = 1;
}

/* ------------------------------------------------------------------ cases */

/* 1: 10 000 IOs at QD 128: every callback once with its own cb_arg; idle state at the end */
static void
case_qd128(void)
{
	uint32_t i, F;

	mode_d_env();
	make_qpair(1);
	F = g_pq->md_fast_cids;
	CHECK(F == NTR - NVME_PCIE_MD_TRACKER_CIDS && g_pq->flags.md_trfree);
	CHECK(stderr_lines("MD_TRFREE qid=1 fast_cids=176") == 1);
	CHECK(stderr_lines("MD_TRACKERS") == 0);
	check_idle();
	g_total = 10000;
	g_hook = hook_resubmit;
	for (g_next_id = 0; g_next_id < 128; g_next_id++) {
		CHECK(submit_io(g_next_id, K_CONTIG) == 0);
	}
	CHECK(g_pq->qpair.queue_depth == 128 && md_inflight_count() == 128);
	run_until(g_total, 128, 0);
	CHECK(g_cb_total == g_total && g_dev.nemit == g_total);
	for (i = 0; i < g_total; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].cid < F && g_io[i].sct == 0 && g_io[i].sc == 0);
	}
	CHECK(g_pq->stat->submitted_requests == g_total);
	check_idle();
	destroy_qpair();
}

/* 2: ineligible requests mid-stream take a tracker cid >= F and complete through the tracker path */
static void
case_ineligible(void)
{
	uint32_t i, F, sgl_id = 5000, md_id = 5001;
	int done_special = 0;

	mode_d_env();
	make_qpair(1);
	F = g_pq->md_fast_cids;
	g_total = 2000;
	g_hook = hook_resubmit;
	for (g_next_id = 0; g_next_id < 64; g_next_id++) {
		CHECK(submit_io(g_next_id, K_CONTIG) == 0);
	}
	while (g_cb_total < g_total + 2) {
		host_poll();
		if (!done_special && g_next_id >= 1000) {
			CHECK(submit_io(sgl_id, K_SGL2) == 0);	/* two-segment SGL */
			CHECK(submit_io(md_id, K_MD) == 0);	/* separate metadata buffer */
			CHECK(g_io[sgl_id].cid >= F && g_io[sgl_id].cid < NTR);
			CHECK(g_io[md_id].cid >= F && g_io[md_id].cid < NTR);
			CHECK(g_pq->tr[g_io[sgl_id].cid].req == g_io[sgl_id].req);
			CHECK(md_inflight_count() + 2 == g_pq->qpair.queue_depth);
			done_special = 1;
		}
		dev_fetch();
		dev_emit_fifo(1 + rnd() % 48);
	}
	host_poll();
	CHECK(done_special);
	for (i = 0; i < g_total; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].cid < F);
	}
	CHECK(g_io[sgl_id].ncb == 1 && g_io[sgl_id].sc == 0 && g_io[sgl_id].cpl_cid == g_io[sgl_id].cid);
	CHECK(g_io[md_id].ncb == 1 && g_io[md_id].sc == 0 && g_io[md_id].cpl_cid == g_io[md_id].cid);
	CHECK(g_sgl_calls == 0);	/* the descriptor path never walks the SGL */
	check_idle();
	destroy_qpair();
}

/* 3: fast stack exhausted (QD = F + 8): the extra 8 take tracker cids */
static void
case_stack_exhausted(void)
{
	uint8_t seen[65536];
	uint32_t i, F, n;

	mode_d_env();
	make_qpair(1);
	F = g_pq->md_fast_cids;
	n = F + 8;
	memset(seen, 0, sizeof(seen));
	for (i = 0; i < n; i++) {
		CHECK(submit_io(i, K_CONTIG) == 0);
		CHECK(!seen[g_io[i].cid]);
		seen[g_io[i].cid] = 1;
		if (i < F) {
			CHECK(g_io[i].cid < F);		/* first F: exactly the fast cids */
		} else {
			CHECK(g_io[i].cid >= F && g_io[i].cid < NTR);	/* the extra 8: trackers */
		}
	}
	CHECK(g_pq->md_cid_top == 0 && md_inflight_count() == F);
	CHECK(free_tr_count() == NTR - F - 8 && g_pq->qpair.queue_depth == n);
	/* the remaining trackers, then -EAGAIN (same total in-flight bound as before, num_trackers) */
	for (; i < NTR; i++) {
		CHECK(submit_io(i, K_CONTIG) == 0 && g_io[i].cid >= F);
	}
	CHECK(submit_io(i, K_CONTIG) == -EAGAIN && g_pq->stat->queued_requests == 1);
	run_until(NTR, NTR, 0);
	for (i = 0; i < NTR; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].sc == 0);
	}
	check_idle();
	/* stack refilled: new eligible IO is tracker-free again */
	CHECK(submit_io(NTR + 1, K_CONTIG) == 0 && g_io[NTR + 1].cid < F);
	run_until(NTR + 1, NTR, 0);
	check_idle();
	destroy_qpair();
}

/* abort test: the first aborted tracker-free IO's callback submits 2 new IOs, the next one 1.  A
 * second submit from one callback pops a cid the abort has not reached yet in cid order, so only a
 * snapshot taken before the first callback keeps it from being aborted by the same call. */
static void
hook_resubmit_abort(struct io_ctx *c)
{
	uint32_t k;

	if (c->cid >= g_pq->md_fast_cids) {
		return;
	}
	for (k = 0; k < 2 && g_resub_left > 0; k++) {
		g_resub_left--;
		CHECK(submit_io(g_next_id++, K_CONTIG) == 0);
	}
}

/* 4: abort with 50 in flight: each completes exactly once with the tracker path's abort status;
 * IO submitted from an abort callback is not aborted by that call; reset clears stale records;
 * the qpair is reusable afterwards */
static void
case_abort(void)
{
	static const enum io_kind special[6] = { K_SGL2, K_SGL2, K_MD, K_MD, K_FLUSH, K_BIG };
	uint32_t i, F, base = 100, nfast = 0, ntr = 0;
	const volatile uint64_t *rec;

	mode_d_env();
	make_qpair(1);
	F = g_pq->md_fast_cids;
	/* warm-up: 100 IOs leave phase-1 records in record-ring slots 0..99 */
	for (i = 0; i < 100; i++) {
		CHECK(submit_io(i, K_CONTIG) == 0);
		if (i % 32 == 31) {
			run_until(i + 1, 32, 0);
		}
	}
	run_until(100, 100, 0);
	check_idle();
	CHECK(g_pq->cq_rec_head == 100 && g_pq->cq_rec_phase == 1);

	/* 50 in flight: 44 tracker-free + 6 tracker (2 SGL + 2 metadata via the Mode D descriptor,
	 * 1 flush + 1 > 128 KiB read on the classic SQ, which the device never fetches) */
	for (i = 0; i < 50; i++) {
		enum io_kind k = (i % 8 == 7 && i / 8 < 6) ? special[i / 8] : K_CONTIG;

		CHECK(submit_io(base + i, k) == 0);
		if (g_io[base + i].cid < F) {
			nfast++;
		} else {
			ntr++;
		}
	}
	CHECK(nfast == 44 && ntr == 6 && g_pq->qpair.queue_depth == 50);
	host_poll();			/* batched doorbell */
	dev_fetch();
	CHECK(g_dev.npend == 48);	/* the 2 classic SQEs are invisible to a Mode D device */
	dev_emit_fifo(3);		/* 3 records land, never polled before the SQ is deleted */
	dev_drop();			/* SQ deleted */

	g_next_id = 1000;
	g_resub_left = 3;
	g_hook = hook_resubmit_abort;
	g_md_print_cmd = g_md_print_cpl = 0;
	nvme_pcie_qpair_abort_trackers(&g_pq->qpair, 1);
	for (i = 0; i < 50; i++) {
		struct io_ctx *c = &g_io[base + i];

		CHECK(c->ncb == 1);
		CHECK(c->sct == SPDK_NVME_SCT_GENERIC && c->sc == SPDK_NVME_SC_ABORTED_BY_REQUEST &&
		      c->dnr == 1);
	}
	CHECK(g_md_print_cmd == 50 && g_md_print_cpl == 50);	/* same error printing as trackers */
	CHECK(stderr_lines("aborting outstanding command") == 50);
	/* the 3 IOs submitted from abort callbacks are still in flight, on fast cids */
	for (i = 1000; i < 1003; i++) {
		CHECK(g_io[i].submitted && g_io[i].ncb == 0 && g_io[i].cid < F);
		CHECK(g_pq->md_inflight[g_io[i].cid] == g_io[i].req);
	}
	CHECK(md_inflight_count() == 3 && g_pq->qpair.queue_depth == 3);
	/* a later teardown aborts them, once */
	g_hook = NULL;
	nvme_pcie_qpair_abort_trackers(&g_pq->qpair, 1);
	for (i = 1000; i < 1003; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].sc == SPDK_NVME_SC_ABORTED_BY_REQUEST);
	}
	for (i = 0; i < 50; i++) {
		CHECK(g_io[base + i].ncb == 1);
	}
	CHECK(g_cb_total == 100 + 50 + 3);
	check_idle();

	/* reconnect: the qpair and the device restart their rings; stale records are gone */
	nvme_pcie_qpair_reset(&g_pq->qpair);
	dev_reset();
	/* slot 0 held a phase-1 record from the warm-up: a poll must not take it as new */
	CHECK(host_poll() == 0);
	CHECK(g_cb_total == 100 + 50 + 3);
	CHECK(stderr_lines("does not map") == 0);
	rec = (const volatile uint64_t *)g_pq->cq_rec_ring;
	for (i = 0; i < QS * 4; i++) {
		CHECK(rec[i] == 0);
	}

	/* reusable: 1000 more IOs */
	g_total = 3000;
	g_next_id = 2000;
	g_hook = hook_resubmit;
	for (i = 0; i < 32; i++) {
		CHECK(submit_io(g_next_id++, K_CONTIG) == 0);
	}
	run_until(153 + 1000, 32, 0);
	for (i = 2000; i < 3000; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].sc == 0);
	}
	check_idle();
	destroy_qpair();
}

static struct {
	uint32_t	n;
	uint16_t	cids[64];
	struct spdk_nvme_qpair *qp;
} g_to;

static void
timeout_cb(void *cb_arg, struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_qpair *qpair, uint16_t cid)
{
	CHECK(g_to.n < 64);
	g_to.cids[g_to.n++] = cid;
	g_to.qp = qpair;
}

static int
to_seen(uint16_t cid)
{
	uint32_t i, k = 0;

	for (i = 0; i < g_to.n; i++) {
		k += g_to.cids[i] == cid;
	}
	return (int)k;
}

/* 5: timeouts: the callback fires exactly for the 3 requests older than the timeout */
static void
case_timeout(void)
{
	static struct spdk_nvme_ctrlr_process proc;
	uint32_t i, F;

	mode_d_env();
	make_qpair(1);
	F = g_pq->md_fast_cids;
	memset(&proc, 0, sizeof(proc));
	proc.timeout_cb_fn = timeout_cb;
	proc.timeout_io_ticks = 1000;
	g_pq->qpair.active_proc = &proc;
	g_md_proc = &proc;
	g_pc->ctrlr.timeout_enabled = true;
	g_set_submit_tick = 1;

	g_md_now = 100;		/* old: 2 tracker-free + 1 tracker (SGL) */
	CHECK(submit_io(0, K_CONTIG) == 0 && submit_io(1, K_CONTIG) == 0 && submit_io(2, K_SGL2) == 0);
	g_md_now = 2000;	/* new: 4 tracker-free + 1 tracker */
	for (i = 3; i < 7; i++) {
		CHECK(submit_io(i, K_CONTIG) == 0);
	}
	CHECK(submit_io(7, K_SGL2) == 0);
	CHECK(g_io[0].cid < F && g_io[1].cid < F && g_io[2].cid >= F && g_io[7].cid >= F);

	g_md_now = 2500;	/* 100 + 1000 < 2500 < 2000 + 1000 */
	host_poll();
	CHECK(g_to.n == 3);
	CHECK(to_seen(g_io[0].cid) == 1 && to_seen(g_io[1].cid) == 1 && to_seen(g_io[2].cid) == 1);
	CHECK(g_to.qp == &g_pq->qpair);
	host_poll();		/* timed_out is set: no second report */
	CHECK(g_to.n == 3);
	g_md_now = 5000;	/* now the 5 new ones time out, once each */
	host_poll();
	CHECK(g_to.n == 8);
	for (i = 0; i < 8; i++) {
		CHECK(to_seen(g_io[i].cid) == 1);
	}
	run_until(8, 8, 0);
	for (i = 0; i < 8; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].sc == 0);
	}
	check_idle();
	destroy_qpair();
}

static int run_child(void (*fn)(void));

static void
sub_mode0(void)
{
	unsetenv("SPDK_UNCORE_MODE_C");
	unsetenv("SPDK_UNCORE_MODE_D");
	unsetenv("SPDK_MD_TRACKERS");
	make_qpair(1);
	CHECK(g_pq->sq_desc_ring == NULL && !g_pq->flags.md_trfree && g_pq->md_fast_cids == 0);
	CHECK(stderr_lines("MD_TRFREE") == 0 && stderr_lines("MD_TRACKERS") == 0);
	CHECK(free_tr_count() == NTR);
	destroy_qpair();
}

static void
sub_mode_c(void)
{
	setenv("SPDK_UNCORE_MODE_C", "1", 1);
	unsetenv("SPDK_UNCORE_MODE_D");
	unsetenv("SPDK_MD_TRACKERS");
	make_qpair(1);
	CHECK(g_pq->sq_desc_ring != NULL && !g_pq->flags.md_trfree && g_pq->md_fast_cids == 0);
	CHECK(stderr_lines("MD_TRFREE") == 0 && stderr_lines("MD_TRACKERS") == 0);
	destroy_qpair();
}

static void
sub_forced_not_one(void)
{
	mode_d_env();
	setenv("SPDK_MD_TRACKERS", "10", 1);	/* only the exact value "1" forces trackers */
	make_qpair(1);
	CHECK(g_pq->flags.md_trfree && stderr_lines("MD_TRFREE qid=1 fast_cids=176") == 1);
	destroy_qpair();
}

/* 6: SPDK_MD_TRACKERS=1: no fast cid is used, evidence MD_TRACKERS; Mode 0 / C print neither */
static void
case_forced_trackers(void)
{
	uint32_t i;

	/* the library caches its env switches on first use: fork the other-mode children first */
	CHECK(run_child(sub_mode0) == 0);
	CHECK(run_child(sub_mode_c) == 0);
	CHECK(run_child(sub_forced_not_one) == 0);

	mode_d_env();
	setenv("SPDK_MD_TRACKERS", "1", 1);
	make_qpair(1);
	CHECK(stderr_lines("MD_TRACKERS qid=1") == 1 && stderr_lines("MD_TRFREE") == 0);
	CHECK(!g_pq->flags.md_trfree && g_pq->md_fast_cids == 0 && g_pq->md_inflight == NULL);
	CHECK(free_tr_count() == NTR);
	g_total = 2000;
	g_hook = hook_resubmit;
	for (g_next_id = 0; g_next_id < 128; g_next_id++) {
		CHECK(submit_io(g_next_id, K_CONTIG) == 0);
	}
	CHECK(submit_io(5000, K_SGL2) == 0);
	run_until(g_total + 1, 129, 0);	/* dev_fetch checks w4 == cb_fn, w2 == tr for every cid */
	for (i = 0; i < g_total; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].sc == 0);
	}
	CHECK(g_io[5000].ncb == 1);
	check_idle();
	destroy_qpair();
}

/* 7: out-of-order completion records: each completes the right request; immediate doorbells */
static void
case_out_of_order(void)
{
	uint32_t round, i, id = 0, F;

	mode_d_env();
	make_qpair(0);		/* delay_cmd_submit = 0: the doorbell rings inside submit */
	F = g_pq->md_fast_cids;
	for (round = 0; round < 5; round++) {
		uint32_t first = id, want;

		for (i = 0; i < 120; i++, id++) {
			CHECK(submit_io(id, i % 11 == 10 ? K_SGL2 : K_CONTIG) == 0);
			CHECK((g_io[id].kind == K_SGL2) == (g_io[id].cid >= F));
		}
		dev_fetch();
		CHECK(g_dev.npend == 120);
		want = id;
		while (g_cb_total < want) {
			dev_emit_random(1 + rnd() % 16);
			host_poll();
		}
		for (i = first; i < id; i++) {
			CHECK(g_io[i].ncb == 1 && g_io[i].cpl_cid == g_io[i].cid);
		}
	}
	/* records are consumed in ring order: callback order == device emission order */
	CHECK(g_dev.nemit == g_cb_total);
	for (i = 0; i < g_cb_total; i++) {
		CHECK(g_cb_order[i] == g_dev.emit_order[i]);
	}
	check_idle();
	destroy_qpair();
}

/* 8: max_completions = 1 on tracker-free records: one completion per call, loop state intact */
static void
case_maxc1(void)
{
	uint32_t i;

	mode_d_env();
	make_qpair(1);
	for (i = 0; i < 10; i++) {
		CHECK(submit_io(i, K_CONTIG) == 0);
	}
	CHECK(spdk_nvme_qpair_process_completions(&g_pq->qpair, 1) == 0);	/* batched doorbell */
	dev_fetch();
	dev_emit_fifo(10);
	for (i = 0; i < 10; i++) {
		CHECK(spdk_nvme_qpair_process_completions(&g_pq->qpair, 1) == 1);
		CHECK(g_cb_total == i + 1 && g_cb_order[i] == &g_io[i]);
	}
	CHECK(host_poll() == 0);
	check_idle();
	destroy_qpair();
}

static int g_abort_once;

static void
hook_abort_in_cb(struct io_ctx *c)
{
	if (!g_abort_once) {
		g_abort_once = 1;
		dev_drop();				/* SQ deleted under the poller */
		nvme_pcie_qpair_abort_trackers(&g_pq->qpair, 1);
	}
}

/* 9: abort from inside a completion callback (record loop active): the polled request completes
 * once with success, the other 19 (fast + tracker) once with the abort status */
static void
case_abort_in_completion(void)
{
	uint32_t i, n = 0;

	mode_d_env();
	make_qpair(1);
	for (i = 0; i < 20; i++) {
		CHECK(submit_io(i, i % 7 == 6 ? K_SGL2 : K_CONTIG) == 0);
	}
	host_poll();
	dev_fetch();
	dev_emit_fifo(1);		/* exactly one record in the ring */
	g_hook = hook_abort_in_cb;
	host_poll();
	for (i = 0; i < 20; i++) {
		CHECK(g_io[i].ncb == 1);
		n += g_io[i].sc == SPDK_NVME_SC_ABORTED_BY_REQUEST;
	}
	CHECK(n == 19 && g_io[0].sc == 0);
	CHECK(stderr_lines("does not map") == 0);
	check_idle();
	destroy_qpair();
}

static int g_nest;

static void
hook_nested_abort(struct io_ctx *c)
{
	if (g_nest == 0) {
		g_nest = 1;
		/* submit 2 new IOs, then abort again from inside the abort callback */
		CHECK(submit_io(500, K_CONTIG) == 0);
		CHECK(submit_io(501, K_CONTIG) == 0);
		CHECK(g_io[500].cid != g_io[c - g_io].cid && g_io[501].cid != g_io[c - g_io].cid);
		nvme_pcie_qpair_abort_trackers(&g_pq->qpair, 1);
	}
}

/* 10: nested abort: an abort callback submits 2 IOs and aborts again; everything completes once,
 * every cid returns exactly once */
static void
case_nested_abort(void)
{
	uint32_t i;

	mode_d_env();
	make_qpair(1);
	for (i = 0; i < 30; i++) {
		CHECK(submit_io(i, K_CONTIG) == 0);
	}
	host_poll();
	dev_fetch();
	dev_drop();
	g_hook = hook_nested_abort;
	nvme_pcie_qpair_abort_trackers(&g_pq->qpair, 1);
	for (i = 0; i < 30; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].sc == SPDK_NVME_SC_ABORTED_BY_REQUEST);
	}
	CHECK(g_io[500].ncb == 1 && g_io[501].ncb == 1);
	CHECK(g_cb_total == 32);
	check_idle();
	destroy_qpair();
}

static void
timeout_abort_cb(void *cb_arg, struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_qpair *qpair, uint16_t cid)
{
	g_to.n++;
	dev_drop();
	nvme_pcie_qpair_abort_trackers(&g_pq->qpair, 1);
}

/* 11: the timeout callback aborts every IO in the middle of the md_inflight walk.  Tracker-free IO
 * only: the tracker timeout walk (upstream TAILQ_FOREACH_SAFE) is not safe against a callback that
 * aborts the qpair synchronously (its saved next tracker is then on free_tr: assert(tr->req) /
 * NULL dereference), a pre-existing limit F3 does not change.  The md_inflight walk re-reads each
 * slot, so it is. */
static void
case_timeout_cb_aborts(void)
{
	static struct spdk_nvme_ctrlr_process proc;
	uint32_t i;

	mode_d_env();
	make_qpair(1);
	memset(&proc, 0, sizeof(proc));
	proc.timeout_cb_fn = timeout_abort_cb;
	proc.timeout_io_ticks = 1000;
	g_pq->qpair.active_proc = &proc;
	g_md_proc = &proc;
	g_pc->ctrlr.timeout_enabled = true;
	g_set_submit_tick = 1;
	g_md_now = 100;
	for (i = 0; i < 40; i++) {
		CHECK(submit_io(i, K_CONTIG) == 0);
	}
	host_poll();
	dev_fetch();
	g_md_now = 5000;
	host_poll();
	CHECK(g_to.n == 1);		/* the first timed-out IO's callback aborted all of them */
	for (i = 0; i < 40; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].sc == SPDK_NVME_SC_ABORTED_BY_REQUEST);
	}
	check_idle();
	destroy_qpair();
}

/* 12: PCIe reconnect order: reset (create_sq_cb) BEFORE the abort (check_enabled), with records
 * the host never polled and IO in flight; the qpair is clean and reusable afterwards */
static void
case_reset_then_abort(void)
{
	uint32_t i;

	mode_d_env();
	make_qpair(1);
	for (i = 0; i < 300; i++) {	/* wrap the record ring once so phase 0 is in use */
		CHECK(submit_io(i, K_CONTIG) == 0);
		if (i % 32 == 31) {
			run_until(i + 1, 32, 0);
		}
	}
	run_until(300, 300, 0);
	for (i = 1000; i < 1010; i++) {
		CHECK(submit_io(i, K_CONTIG) == 0);
	}
	host_poll();
	dev_fetch();
	dev_emit_fifo(3);	/* 3 records the host never polls */
	/* controller reset: the device forgets everything, the host resets the qpair, then aborts */
	dev_reset();
	nvme_pcie_qpair_reset(&g_pq->qpair);
	CHECK(md_inflight_count() == 10 && g_pq->md_cid_top == g_pq->md_fast_cids - 10);
	CHECK(host_poll() == 0);	/* the 3 unpolled records were cleared by the reset */
	nvme_pcie_qpair_abort_trackers(&g_pq->qpair, 0);
	for (i = 1000; i < 1010; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].sc == SPDK_NVME_SC_ABORTED_BY_REQUEST && g_io[i].dnr == 0);
	}
	check_idle();
	g_total = 3000;
	g_next_id = 2000;
	g_hook = hook_resubmit;
	for (i = 0; i < 64; i++) {
		CHECK(submit_io(g_next_id++, K_CONTIG) == 0);
	}
	run_until(310 + 1000, 64, 0);
	check_idle();
	CHECK(stderr_lines("does not map") == 0);
	destroy_qpair();
}

static int g_aba_resub;

static void
hook_aba(struct io_ctx *c)
{
	if (g_aba_resub) {
		g_aba_resub = 0;
		CHECK(submit_io(900, K_CONTIG) == 0);
	}
}

/* the ABA scenario: a record for (cid c, request R) is still in the ring when an abort completes R
 * (device NOT quiesced, which SPDK's abort callers normally guarantee) and R's callback resubmits;
 * the request pool hands R straight back */
static void
aba_scenario(void)
{
	mode_d_env();	/* the asserting build dies in here on purpose (run_child_status: no core) */
	make_qpair(1);
	CHECK(submit_io(0, K_CONTIG) == 0);
	host_poll();
	dev_fetch();
	dev_emit_fifo(1);	/* record (cid of io0, req R) in the ring, not yet polled */
	g_aba_resub = 1;
	g_hook = hook_aba;
	nvme_pcie_qpair_abort_trackers(&g_pq->qpair, 1);
	CHECK(g_io[0].ncb == 1 && g_io[0].sc == SPDK_NVME_SC_ABORTED_BY_REQUEST);
	CHECK(g_io[900].submitted && g_io[900].req == g_io[0].req);	/* R reused */
	/* the aborted cid returns only after R's callback, so the resubmit got another cid: the
	 * stale (cid, R) record no longer matches md_inflight */
	CHECK(g_io[900].cid != g_io[0].cid);
	CHECK(g_pq->md_inflight[g_io[0].cid] == NULL);
	g_hook = NULL;
	host_poll();		/* the stale record: the guard reports it (assert in debug builds) */
	CHECK(g_io[900].ncb == 0);	/* not completed early */
	CHECK(stderr_lines("does not map to outstanding cmd") == 1);
	dev_fetch();		/* io900 itself completes normally */
	dev_emit_fifo(1);
	host_poll();
	CHECK(g_io[900].ncb == 1 && g_io[900].sc == 0);
	check_idle();
	destroy_qpair();
}

static int run_child_status(void (*fn)(void));

/* 13: (expected behaviour) the ABA stale record is caught by the completion guard and never
 * completes the resubmitted request: logged and dropped with NDEBUG, assert(0) otherwise */
static void
case_aba_stale_record(void)
{
#ifdef NDEBUG
	aba_scenario();
#else
	int st = run_child_status(aba_scenario);

	CHECK(WIFSIGNALED(st) && WTERMSIG(st) == SIGABRT);
#endif
}

/* 14 (P2.1): a retryable error (NAMESPACE NOT READY, DNR = 0) on the first 2 executions of a
 * tracker-free IO and of a tracker IO: each is re-issued on its own cid with no callback in between
 * (dev_fetch checks the re-issued descriptor) and completes once with success; each error record
 * prints the command and the completion (complete_tracker prints retried errors too); a retry is not
 * a new submission */
static void
case_retry_then_success(void)
{
	uint32_t i, F;

	mode_d_env();
	make_qpair(1);
	F = g_pq->md_fast_cids;
	g_plan[3].fail_left = 2;
	g_plan[3].fail_st = st_word(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, 0);
	g_plan[7] = g_plan[3];
	for (i = 0; i < 20; i++) {
		CHECK(submit_io(i, i == 7 ? K_SGL2 : K_CONTIG) == 0);
	}
	CHECK(g_io[3].cid < F && g_io[7].cid >= F);
	run_until(20, 20, 0);
	CHECK(g_cb_total == 20);
	for (i = 0; i < 20; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].sct == 0 && g_io[i].sc == 0);
		CHECK(g_plan[i].fetched == ((i == 3 || i == 7) ? 3u : 1u));
	}
	/* no request is allocated after the last callback, so the freed requests keep retries */
	CHECK(g_io[3].req->retries == 2 && g_io[7].req->retries == 2);
	CHECK(g_md_print_cmd == 4 && g_md_print_cpl == 4);
	CHECK(g_pq->stat->submitted_requests == 20);
	CHECK(stderr_lines("does not map") == 0);
	check_idle();
	destroy_qpair();
}

/* 15 (P2.1): no retry for DNR = 1 or a non-retryable status: NAMESPACE NOT READY with DNR = 1
 * (tracker-free and tracker) and an unrecovered read error with DNR = 0 each reach their callback
 * once with the device's status, after one execution, printed once */
static void
case_error_delivered_once(void)
{
	uint32_t i;

	mode_d_env();
	make_qpair(1);
	g_plan[2].fail_left = 255;
	g_plan[2].fail_st = st_word(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, 1);
	g_plan[8] = g_plan[2];
	g_plan[5].fail_left = 255;
	g_plan[5].fail_st = st_word(SPDK_NVME_SCT_MEDIA_ERROR, SPDK_NVME_SC_UNRECOVERED_READ_ERROR, 0);
	for (i = 0; i < 12; i++) {
		CHECK(submit_io(i, i == 8 ? K_MD : K_CONTIG) == 0);
	}
	CHECK(g_io[8].cid >= g_pq->md_fast_cids);
	run_until(12, 12, 0);
	CHECK(g_cb_total == 12);
	for (i = 0; i < 12; i++) {
		CHECK(g_io[i].ncb == 1 && g_plan[i].fetched == 1);
		if (i != 2 && i != 5 && i != 8) {
			CHECK(g_io[i].sct == 0 && g_io[i].sc == 0);
		}
	}
	CHECK(g_io[2].sct == SPDK_NVME_SCT_GENERIC && g_io[2].sc == SPDK_NVME_SC_NAMESPACE_NOT_READY &&
	      g_io[2].dnr == 1);
	CHECK(g_io[8].sct == SPDK_NVME_SCT_GENERIC && g_io[8].sc == SPDK_NVME_SC_NAMESPACE_NOT_READY &&
	      g_io[8].dnr == 1);
	CHECK(g_io[5].sct == SPDK_NVME_SCT_MEDIA_ERROR && g_io[5].sc == SPDK_NVME_SC_UNRECOVERED_READ_ERROR &&
	      g_io[5].dnr == 0);
	CHECK(g_md_print_cmd == 3 && g_md_print_cpl == 3);
	check_idle();
	destroy_qpair();
}

/* 16 (P2.1): a retryable error on every execution: re-issued transport_retry_count (4) times, then
 * delivered once with the error (5 executions, 5 prints each); immediate doorbells
 * (delay_cmd_submit = 0) */
static void
case_retries_exhausted(void)
{
	uint32_t i;

	mode_d_env();
	make_qpair(0);
	CHECK(g_pq->retry_count == 4);
	g_plan[4].fail_left = 255;
	g_plan[4].fail_st = st_word(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, 0);
	g_plan[9] = g_plan[4];
	for (i = 0; i < 12; i++) {
		CHECK(submit_io(i, i == 9 ? K_SGL2 : K_CONTIG) == 0);
	}
	run_until(12, 12, 0);
	CHECK(g_cb_total == 12);
	for (i = 0; i < 12; i++) {
		CHECK(g_io[i].ncb == 1);
		CHECK(g_plan[i].fetched == ((i == 4 || i == 9) ? 5u : 1u));
	}
	CHECK(g_io[4].sc == SPDK_NVME_SC_NAMESPACE_NOT_READY && g_io[4].dnr == 0);
	CHECK(g_io[9].sc == SPDK_NVME_SC_NAMESPACE_NOT_READY && g_io[9].dnr == 0);
	CHECK(g_io[4].req->retries == 4 && g_io[9].req->retries == 4);
	CHECK(g_md_print_cmd == 10 && g_md_print_cpl == 10);
	check_idle();
	destroy_qpair();
}

/* 17 (P2.1): printing follows complete_tracker: with disable_error_logging neither a retried nor a
 * delivered error prints; the callbacks are unchanged */
static void
case_error_print_disabled(void)
{
	uint32_t i;

	mode_d_env();
	make_qpair(1);
	g_pc->ctrlr.opts.disable_error_logging = true;
	g_plan[1].fail_left = 1;
	g_plan[1].fail_st = st_word(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, 0);
	g_plan[2].fail_left = 255;
	g_plan[2].fail_st = st_word(SPDK_NVME_SCT_MEDIA_ERROR, SPDK_NVME_SC_UNRECOVERED_READ_ERROR, 0);
	for (i = 0; i < 6; i++) {
		CHECK(submit_io(i, K_CONTIG) == 0);
	}
	run_until(6, 6, 0);
	CHECK(g_cb_total == 6);
	CHECK(g_io[1].ncb == 1 && g_io[1].sc == 0 && g_plan[1].fetched == 2);
	CHECK(g_io[2].ncb == 1 && g_io[2].sc == SPDK_NVME_SC_UNRECOVERED_READ_ERROR && g_plan[2].fetched == 1);
	CHECK(g_md_print_cmd == 0 && g_md_print_cpl == 0);
	check_idle();
	destroy_qpair();
}

/* 18 (P2.1): completion-side error injection, set up as spdk_nvme_qpair_add_cmd_error_injection()
 * does (an err_cmd_head entry, do_not_submit false): READ, err_count 3, armed while 12 IOs are in
 * flight (1 tracker + 11 tracker-free).  The next 3 READ completions in record order reach their
 * callback with the injected status, the other 9 with success; injected errors are neither retried
 * nor printed (stock applies the injection in nvme_complete_request(), after the retry and print
 * decisions).  Removing the entry restores the tracker-free fast path. */
static void
case_error_injection(void)
{
	static struct nvme_error_cmd inj;
	uint32_t i;

	mode_d_env();
	make_qpair(1);
	for (i = 0; i < 12; i++) {
		CHECK(submit_io(i, i == 0 ? K_SGL2 : K_CONTIG) == 0);
	}
	host_poll();			/* batched doorbell */
	dev_fetch();
	memset(&inj, 0, sizeof(inj));
	inj.opc = SPDK_NVME_OPC_READ;
	inj.err_count = 3;
	inj.status.sct = SPDK_NVME_SCT_MEDIA_ERROR;
	inj.status.sc = SPDK_NVME_SC_UNRECOVERED_READ_ERROR;
	TAILQ_INSERT_TAIL(&g_pq->qpair.err_cmd_head, &inj, link);
	dev_emit_fifo(12);
	CHECK(host_poll() == 12);
	CHECK(g_cb_total == 12 && inj.err_count == 0);
	for (i = 0; i < 12; i++) {
		CHECK(g_cb_order[i] == &g_io[i] && g_io[i].ncb == 1 && g_plan[i].fetched == 1);
		if (i < 3) {
			CHECK(g_io[i].sct == SPDK_NVME_SCT_MEDIA_ERROR &&
			      g_io[i].sc == SPDK_NVME_SC_UNRECOVERED_READ_ERROR);
		} else {
			CHECK(g_io[i].sct == 0 && g_io[i].sc == 0);
		}
	}
	CHECK(g_md_print_cmd == 0 && g_md_print_cpl == 0);
	check_idle();
	/* disarmed: tracker-free IO completes on the fast path again, without injection */
	TAILQ_REMOVE(&g_pq->qpair.err_cmd_head, &inj, link);
	for (i = 100; i < 110; i++) {
		CHECK(submit_io(i, K_CONTIG) == 0 && g_io[i].cid < g_pq->md_fast_cids);
	}
	run_until(22, 10, 0);
	for (i = 100; i < 110; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].sc == 0);
	}
	check_idle();
	destroy_qpair();
}

/* 19 (P2.1): an error record counts as one completion under max_completions = 1, retried or
 * delivered, as the stock CQ loop counts it */
static void
case_error_maxc1(void)
{
	mode_d_env();
	make_qpair(1);
	g_plan[0].fail_left = 1;
	g_plan[0].fail_st = st_word(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, 0);
	g_plan[1].fail_left = 255;
	g_plan[1].fail_st = st_word(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, 1);
	CHECK(submit_io(0, K_CONTIG) == 0 && submit_io(1, K_CONTIG) == 0 && submit_io(2, K_CONTIG) == 0);
	CHECK(spdk_nvme_qpair_process_completions(&g_pq->qpair, 1) == 0);	/* batched doorbell */
	dev_fetch();
	dev_emit_fifo(3);
	CHECK(spdk_nvme_qpair_process_completions(&g_pq->qpair, 1) == 1);	/* io0: re-issued */
	CHECK(g_cb_total == 0);
	CHECK(spdk_nvme_qpair_process_completions(&g_pq->qpair, 1) == 1);	/* io1: DNR, delivered */
	CHECK(g_cb_total == 1 && g_cb_order[0] == &g_io[1] && g_io[1].dnr == 1);
	CHECK(spdk_nvme_qpair_process_completions(&g_pq->qpair, 1) == 1);	/* io2: success */
	CHECK(g_cb_total == 2 && g_cb_order[1] == &g_io[2]);
	/* nothing new; the second call's doorbell already published io0's re-issue */
	CHECK(spdk_nvme_qpair_process_completions(&g_pq->qpair, 1) == 0);
	dev_fetch();
	dev_emit_fifo(1);
	CHECK(spdk_nvme_qpair_process_completions(&g_pq->qpair, 1) == 1);
	CHECK(g_cb_total == 3 && g_io[0].ncb == 1 && g_io[0].sc == 0 && g_plan[0].fetched == 2);
	CHECK(host_poll() == 0);
	check_idle();
	destroy_qpair();
}

/* 20 (P2.1, deviation D3 pinned): an injection armed from inside a completion callback applies from
 * the next poll.  The first callback of a poll arms READ / err_count 2; the other 3 records of that
 * poll still complete with success on the fast path (stock would inject into 2 of them); the next
 * poll's first 2 READ completions carry the injected status and its other 2 succeed. */
static struct nvme_error_cmd g_inj;
static int g_arm_once;

static void
hook_arm_inject(struct io_ctx *c)
{
	if (!g_arm_once) {
		g_arm_once = 1;
		memset(&g_inj, 0, sizeof(g_inj));
		g_inj.opc = SPDK_NVME_OPC_READ;
		g_inj.err_count = 2;
		g_inj.status.sct = SPDK_NVME_SCT_MEDIA_ERROR;
		g_inj.status.sc = SPDK_NVME_SC_UNRECOVERED_READ_ERROR;
		TAILQ_INSERT_TAIL(&g_pq->qpair.err_cmd_head, &g_inj, link);
	}
}

static void
case_inject_armed_in_cb(void)
{
	uint32_t i;

	mode_d_env();
	make_qpair(1);
	for (i = 0; i < 8; i++) {
		CHECK(submit_io(i, K_CONTIG) == 0 && g_io[i].cid < g_pq->md_fast_cids);
	}
	host_poll();			/* batched doorbell */
	dev_fetch();
	dev_emit_fifo(4);
	g_hook = hook_arm_inject;
	CHECK(host_poll() == 4);
	CHECK(g_arm_once && g_inj.err_count == 2);	/* armed, not applied in this poll */
	for (i = 0; i < 4; i++) {
		CHECK(g_cb_order[i] == &g_io[i] && g_io[i].ncb == 1 && g_io[i].sct == 0 && g_io[i].sc == 0);
	}
	dev_emit_fifo(4);
	CHECK(host_poll() == 4);
	CHECK(g_cb_total == 8 && g_inj.err_count == 0);
	for (i = 4; i < 8; i++) {
		CHECK(g_cb_order[i] == &g_io[i] && g_io[i].ncb == 1);
		if (i < 6) {
			CHECK(g_io[i].sct == SPDK_NVME_SCT_MEDIA_ERROR &&
			      g_io[i].sc == SPDK_NVME_SC_UNRECOVERED_READ_ERROR);
		} else {
			CHECK(g_io[i].sct == 0 && g_io[i].sc == 0);
		}
	}
	CHECK(g_md_print_cmd == 0 && g_md_print_cpl == 0);
	TAILQ_REMOVE(&g_pq->qpair.err_cmd_head, &g_inj, link);
	check_idle();
	destroy_qpair();
}

/* 21 (P2.1): an error record while an injection is armed (READ, err_count 2) follows stock: the
 * injection applies only to successful completions (nvme_complete_request()), so a retryable error
 * is re-issued and a DNR error delivered with the device's status, each printed once and neither
 * consuming the injection; the successful records take the injected status in record order until
 * it is used up (io0, io3), the tracker IO after them succeeds, and so does io1's re-issue. */
static void
case_error_while_injecting(void)
{
	static struct nvme_error_cmd inj;

	mode_d_env();
	make_qpair(1);
	g_plan[1].fail_left = 1;
	g_plan[1].fail_st = st_word(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, 0);
	g_plan[2].fail_left = 255;
	g_plan[2].fail_st = st_word(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, 1);
	CHECK(submit_io(0, K_CONTIG) == 0 && submit_io(1, K_CONTIG) == 0 && submit_io(2, K_CONTIG) == 0);
	CHECK(submit_io(3, K_CONTIG) == 0 && submit_io(4, K_SGL2) == 0);
	CHECK(g_io[3].cid < g_pq->md_fast_cids && g_io[4].cid >= g_pq->md_fast_cids);
	memset(&inj, 0, sizeof(inj));
	inj.opc = SPDK_NVME_OPC_READ;
	inj.err_count = 2;
	inj.status.sct = SPDK_NVME_SCT_MEDIA_ERROR;
	inj.status.sc = SPDK_NVME_SC_UNRECOVERED_READ_ERROR;
	TAILQ_INSERT_TAIL(&g_pq->qpair.err_cmd_head, &inj, link);
	host_poll();			/* batched doorbell */
	dev_fetch();
	dev_emit_fifo(5);
	CHECK(host_poll() == 5);	/* 5 records, 4 callbacks: io1 is re-issued */
	CHECK(g_cb_total == 4 && g_io[1].ncb == 0 && inj.err_count == 0);
	CHECK(g_io[0].ncb == 1 && g_io[0].sct == SPDK_NVME_SCT_MEDIA_ERROR &&
	      g_io[0].sc == SPDK_NVME_SC_UNRECOVERED_READ_ERROR);
	CHECK(g_io[2].ncb == 1 && g_io[2].sct == SPDK_NVME_SCT_GENERIC &&
	      g_io[2].sc == SPDK_NVME_SC_NAMESPACE_NOT_READY && g_io[2].dnr == 1);
	CHECK(g_io[3].ncb == 1 && g_io[3].sct == SPDK_NVME_SCT_MEDIA_ERROR &&
	      g_io[3].sc == SPDK_NVME_SC_UNRECOVERED_READ_ERROR);
	CHECK(g_io[4].ncb == 1 && g_io[4].sct == 0 && g_io[4].sc == 0);
	CHECK(g_md_print_cmd == 2 && g_md_print_cpl == 2);
	dev_fetch();			/* io1's re-issue: the poll's doorbell published it */
	CHECK(g_plan[1].fetched == 2);
	dev_emit_fifo(1);
	CHECK(host_poll() == 1);
	CHECK(g_cb_total == 5 && g_io[1].ncb == 1 && g_io[1].sct == 0 && g_io[1].sc == 0);
	CHECK(g_io[1].req->retries == 1 && g_md_print_cmd == 2 && g_md_print_cpl == 2);
	TAILQ_REMOVE(&g_pq->qpair.err_cmd_head, &inj, link);
	check_idle();
	destroy_qpair();
}

/* P3: the IAU-engine registration of qid q: QCFG[q] = nvme_pcie_iau_qcfg_pack(NTR, 1) (also checked
 * against the literal layout), sq_tdbl = DESC_TAIL[q], cq_hdbl = the sink, the ring IOVAs still
 * published, the split SQ (cmd = the host-private half at the allocation start, cmd_bus_addr = the
 * page-aligned SSD half after it), exactly one MD_ENGINE line in check_l's format, and nothing else
 * in the QCFG table */
static void
check_engine_bound(uint16_t q)
{
	uint64_t qcfg = nvme_pcie_iau_qcfg_pack(NTR, 1);
	char want[128];

	CHECK(qcfg == (IAU_QCFG_VALID | ((uint64_t)NTR << 16) | ((uint64_t)1 << 32)));
	CHECK(page_u64(IAU_QCFG_OFFSET)[q] == qcfg);
	CHECK(page_nonzero(IAU_QCFG_OFFSET, 8, 64) == 1);
	CHECK(g_pq->sq_tdbl == page_u32(IAU_DESC_TAIL_OFFSET) + q);
	CHECK(g_pq->cq_hdbl == page_u32(IAU_CQDB_SINK_OFFSET) + q);
	CHECK(page_u64(SQ_DESC_RING_IOVA_OFFSET)[q] == (uint64_t)(uintptr_t)g_pq->sq_desc_ring);
	CHECK(page_u64(CQ_REC_RING_IOVA_OFFSET)[q] == (uint64_t)(uintptr_t)g_pq->cq_rec_ring);
	CHECK(g_pq->cmd_bus_addr == (uint64_t)(uintptr_t)g_pq->cmd + SQ_HALF);
	CHECK(((uintptr_t)g_pq->cmd & (2 * SQ_HALF - 1)) == 0 && (g_pq->cmd_bus_addr & 4095) == 0);
	/* nothing rang yet: construct writes no doorbell */
	CHECK(page_nonzero(IAU_DESC_TAIL_OFFSET, 4, 64) == 0 && page_nonzero(IAU_CQDB_SINK_OFFSET, 4, 64) == 0);
	snprintf(want, sizeof(want), "MD_ENGINE qid=%u qcfg=0x%016" PRIx64 " nsid=1 credits=%u io=read,write "
		 "max_kib=128 classic_sq=private\n", (unsigned)q, qcfg, (unsigned)NTR);
	CHECK(stderr_lines(want) == 1);
	CHECK(stderr_lines("MD_ENGINE") == 1);
	CHECK(stderr_lines("IAU engine") == 0);
}

/* P3: a qpair the engine did not bind: no hook write, the SSD's doorbells, the SQ unsplit */
static void
check_not_bound(void)
{
	CHECK(page_nonzero(IAU_QCFG_OFFSET, 8, 64) == 0);
	CHECK(page_nonzero(IAU_DESC_TAIL_OFFSET, 4, 64) == 0 && page_nonzero(IAU_CQDB_SINK_OFFSET, 4, 64) == 0);
	CHECK(g_pq->sq_tdbl == g_db + 2 * g_pq->qpair.id && g_pq->cq_hdbl == g_db + 2 * g_pq->qpair.id + 1);
	CHECK(g_pq->cmd_bus_addr == (uint64_t)(uintptr_t)g_pq->cmd);
}

/* P3: after IO on an engine-bound queue: the last published descriptor tail is in DESC_TAIL[QID], the
 * CQ sink and every SSD doorbell were never written */
static void
check_engine_doorbells(void)
{
	CHECK(page_u32(IAU_DESC_TAIL_OFFSET)[QID] == g_pq->sq_desc_tail);
	CHECK(page_nonzero(IAU_DESC_TAIL_OFFSET, 4, 64) == (g_pq->sq_desc_tail != 0));
	CHECK(page_nonzero(IAU_CQDB_SINK_OFFSET, 4, 64) == 0);
	CHECK(!ssd_doorbells_written());
	CHECK(g_pq->stat->cq_mmio_doorbell_updates == 0);
}

/* 22 (IAU-next P3): SPDK_IAU_ENGINE=1 binds a Mode D IO qpair to the IAU engine at construct (QCFG,
 * DESC_TAIL, CQ sink, one MD_ENGINE line, MD_TRFREE as in Mode D); 2000 IOs at QD 32 with batched
 * doorbells then run through DESC_TAIL alone */
static void
case_engine_bind(void)
{
	uint32_t i;

	engine_env();
	make_qpair(1);
	CHECK(g_pq->flags.md_trfree && g_pq->md_fast_cids == NTR - NVME_PCIE_MD_TRACKER_CIDS);
	CHECK(stderr_lines("MD_TRFREE qid=1 fast_cids=176") == 1);
	check_engine_bound(QID);
	g_total = 2000;
	g_hook = hook_resubmit;
	for (g_next_id = 0; g_next_id < 32; g_next_id++) {
		CHECK(submit_io(g_next_id, K_CONTIG) == 0);
	}
	run_until(g_total, 32, 0);
	for (i = 0; i < g_total; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].sct == 0 && g_io[i].sc == 0);
	}
	CHECK(g_pq->sq_desc_tail == g_total % QS && g_pq->stat->sq_mmio_doorbell_updates > 0);
	check_engine_doorbells();
	check_idle();
	destroy_qpair();
}

/* 23 (IAU-next P3): SPDK_IAU_ENGINE=1 on a Mode C (not Mode D) qpair binds nothing; a Mode C qid past
 * the 64-entry IAU page tables is refused (-EINVAL) before any page write */
static void
case_engine_needs_mode_d(void)
{
	setenv("SPDK_UNCORE_MODE_C", "1", 1);
	unsetenv("SPDK_UNCORE_MODE_D");
	unsetenv("SPDK_UNCORE_MODE_E");
	unsetenv("SPDK_MD_TRACKERS");
	setenv("SPDK_IAU_ENGINE", "1", 1);
	g_page_override = g_iau_page;
	make_qpair(1);
	CHECK(!g_pq->flags.md_trfree);
	CHECK(page_u64(SQ_DESC_RING_IOVA_OFFSET)[QID] == (uint64_t)(uintptr_t)g_pq->sq_desc_ring);
	check_not_bound();
	CHECK(stderr_lines("MD_ENGINE") == 0 && stderr_lines("IAU engine") == 0);
	destroy_qpair();
	memset(g_iau_page, 0, sizeof(g_iau_page));
	g_make_qid = 64;
	CHECK(construct_qpair(1) == -EINVAL);
	CHECK(page_nonzero(SQ_DESC_RING_IOVA_OFFSET, 8, 512) == 0);	/* the whole page */
	CHECK(stderr_lines("Mode C/D: qid 64 past the 64-entry IAU page tables") == 1);
}

/* 24 (IAU-next P3): SPDK_MD_TRACKERS=1 is still a Mode D qpair: it binds (MD_TRACKERS, MD_ENGINE) and
 * its tracker submits and the stock Mode D poll ring DESC_TAIL only */
static void
case_engine_forced_trackers(void)
{
	uint32_t i;

	engine_env();
	setenv("SPDK_MD_TRACKERS", "1", 1);
	make_qpair(1);
	CHECK(!g_pq->flags.md_trfree && g_pq->md_fast_cids == 0);
	CHECK(stderr_lines("MD_TRACKERS qid=1") == 1 && stderr_lines("MD_TRFREE") == 0);
	check_engine_bound(QID);
	g_total = 1000;
	g_hook = hook_resubmit;
	for (g_next_id = 0; g_next_id < 32; g_next_id++) {
		CHECK(submit_io(g_next_id, K_CONTIG) == 0);
	}
	run_until(g_total, 32, 0);
	for (i = 0; i < g_total; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].sc == 0 && g_io[i].cid < NTR);
	}
	check_engine_doorbells();
	check_idle();
	destroy_qpair();
}

/* 25 (IAU-next P3): under the engine hook a retryable error record (NAMESPACE NOT READY, DNR = 0) of a
 * tracker-free IO and of a tracker IO is re-issued (P2.1) and each re-issue's doorbell write lands at
 * DESC_TAIL[qid] (immediate doorbells: 3 submits + 2 re-issues = 5 writes, tail 5); the engine device
 * fetches the re-issued descriptors from there, and the SSD's SQ/CQ doorbells and the CQ sink are
 * never written */
static void
case_engine_retry_desc_tail(void)
{
	uint32_t F;

	engine_env();
	make_qpair(0);
	check_engine_bound(QID);
	F = g_pq->md_fast_cids;
	g_plan[0].fail_left = 1;
	g_plan[0].fail_st = st_word(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, 0);
	g_plan[1] = g_plan[0];
	CHECK(submit_io(0, K_CONTIG) == 0 && submit_io(1, K_SGL2) == 0 && submit_io(2, K_CONTIG) == 0);
	CHECK(g_io[0].cid < F && g_io[1].cid >= F && g_io[2].cid < F);
	CHECK(page_u32(IAU_DESC_TAIL_OFFSET)[QID] == 3 && g_pq->stat->sq_mmio_doorbell_updates == 3);
	CHECK(!ssd_doorbells_written());
	dev_fetch();
	CHECK(g_dev.npend == 3);
	dev_emit_fifo(3);
	CHECK(host_poll() == 3);	/* 3 records: io0 and io1 re-issued, io2 delivered */
	CHECK(g_cb_total == 1 && g_cb_order[0] == &g_io[2] && g_io[0].ncb == 0 && g_io[1].ncb == 0);
	CHECK(page_u32(IAU_DESC_TAIL_OFFSET)[QID] == 5 && g_pq->sq_desc_tail == 5);
	CHECK(g_pq->stat->sq_mmio_doorbell_updates == 5);
	CHECK(!ssd_doorbells_written() && page_nonzero(IAU_CQDB_SINK_OFFSET, 4, 64) == 0);
	dev_fetch();			/* the re-issues, on their own cids (dev_fetch checks them) */
	CHECK(g_plan[0].fetched == 2 && g_plan[1].fetched == 2 && g_plan[2].fetched == 1);
	dev_emit_fifo(2);
	CHECK(host_poll() == 2);
	CHECK(g_cb_total == 3 && g_io[0].ncb == 1 && g_io[0].sc == 0 && g_io[1].ncb == 1 && g_io[1].sc == 0);
	CHECK(g_io[0].req->retries == 1 && g_io[1].req->retries == 1);
	CHECK(g_md_print_cmd == 2 && g_md_print_cpl == 2);
	CHECK(g_pq->stat->sq_mmio_doorbell_updates == 5);
	check_engine_doorbells();
	check_idle();
	destroy_qpair();
}

/* 26 (IAU-next P3): a Mode D qpair the engine was asked for but that cannot be registered fails
 * construct with -EINVAL (and is destroyed, allocations balanced) instead of running unbound, with the
 * hook writing nothing (QCFG, DESC_TAIL, sink): no active namespace, a second active namespace (QCFG
 * names one), an IAU page ring-IOVA register missing (either or both), shadow doorbells, SQ memory in
 * the CMB or caller-provided.  A qid past the 64-entry IAU page tables is refused by the ring-IOVA
 * publish before any page write, with and without the engine.  qid 63, the last one the tables hold,
 * binds (with namespace 7). */
static void
refused(const char *why, int n)
{
	CHECK(construct_qpair(1) == -EINVAL);
	CHECK(stderr_lines("IAU engine: queue not registered") == n && stderr_lines(why) == 1);
	CHECK(page_nonzero(IAU_QCFG_OFFSET, 8, 64) == 0);
	CHECK(page_nonzero(IAU_DESC_TAIL_OFFSET, 4, 64) == 0 && page_nonzero(IAU_CQDB_SINK_OFFSET, 4, 64) == 0);
}

static void
case_engine_unregistrable(void)
{
	static uint8_t user_sq[SQ_HALF] __attribute__((aligned(4096)));

	engine_env();
	g_md_first_ns = 0;
	refused("sq=mapped cq=mapped, nsid 0, next nsid 0, shadow doorbells off, SQ own)", 1);
	g_md_first_ns = 1;
	g_md_next_ns = 2;
	refused("nsid 1, next nsid 2, shadow doorbells off, SQ own)", 2);
	g_md_next_ns = 0;
	g_drop_iova_regs = 1;
	refused("IAU page sq=unmapped cq=mapped, nsid 1, next nsid 0", 3);
	g_drop_iova_regs = 2;
	refused("IAU page sq=mapped cq=unmapped, nsid 1, next nsid 0", 4);
	g_drop_iova_regs = 3;
	refused("IAU page sq=unmapped cq=unmapped, nsid 1, next nsid 0", 5);
	g_drop_iova_regs = 0;
	g_shadow_db = 1;
	refused("next nsid 0, shadow doorbells on, SQ own)", 6);
	g_shadow_db = 0;
	g_user_sq = user_sq;
	refused("shadow doorbells off, SQ caller-provided)", 7);
	g_user_sq = NULL;
	g_use_cmb = 1;
	refused("shadow doorbells off, SQ in CMB)", 8);
	g_use_cmb = 0;
	CHECK(stderr_lines("MD_ENGINE") == 0);
	/* qid 64: the ring-IOVA publish refuses it before any page write, engine on or off (the switch is
	 * read per construct) */
	memset(g_iau_page, 0, sizeof(g_iau_page));
	g_make_qid = 64;
	CHECK(construct_qpair(1) == -EINVAL);
	CHECK(page_nonzero(SQ_DESC_RING_IOVA_OFFSET, 8, 512) == 0);	/* the whole page */
	unsetenv("SPDK_IAU_ENGINE");
	CHECK(construct_qpair(1) == -EINVAL);
	CHECK(page_nonzero(SQ_DESC_RING_IOVA_OFFSET, 8, 512) == 0);
	CHECK(stderr_lines("Mode C/D: qid 64 past the 64-entry IAU page tables") == 2);
	CHECK(stderr_lines("IAU engine: queue not registered") == 8 && stderr_lines("MD_ENGINE") == 0);
	setenv("SPDK_IAU_ENGINE", "1", 1);
	/* qid 63, with the first active namespace 7: QCFG and MD_ENGINE carry that nsid */
	g_make_qid = 63;
	g_md_first_ns = 7;
	make_qpair(1);
	CHECK(g_pq->qpair.id == 63 && g_pq->flags.md_trfree);
	CHECK(page_u64(IAU_QCFG_OFFSET)[63] == nvme_pcie_iau_qcfg_pack(NTR, 7));
	CHECK(page_u64(IAU_QCFG_OFFSET)[63] >> 32 == 7);
	CHECK(page_nonzero(IAU_QCFG_OFFSET, 8, 64) == 1);
	CHECK(g_pq->sq_tdbl == page_u32(IAU_DESC_TAIL_OFFSET) + 63);
	CHECK(g_pq->cq_hdbl == page_u32(IAU_CQDB_SINK_OFFSET) + 63);
	CHECK(g_pq->cmd_bus_addr == (uint64_t)(uintptr_t)g_pq->cmd + SQ_HALF);
	CHECK(stderr_lines("MD_ENGINE qid=63 ") == 1 && stderr_lines(" nsid=7 credits=192 ") == 1);
	CHECK(stderr_lines("MD_ENGINE") == 1);
	destroy_qpair();
}

/* 27 (IAU-next P3, review I-1): Mode D queues take READ / WRITE of at most 128 KiB only; any other IO is
 * a classic SQE that no Mode D device fetches and hangs until abort (I1 and I1e).  On an engine-bound
 * queue such SQEs land in the host-private half of the split SQ: a FLUSH and a 256 KiB READ between
 * descriptor IOs sit in host slots 0 and 1, leave the SSD half (cmd_bus_addr, written by the engine
 * alone) all zero, never move DESC_TAIL, and complete exactly once, by abort; the descriptor IOs
 * complete normally. */
static int
ssd_sq_zero(void)
{
	const uint8_t *ssd = (const uint8_t *)(uintptr_t)g_pq->cmd_bus_addr;
	uint32_t i;

	for (i = 0; i < SQ_HALF; i++) {
		if (ssd[i] != 0) {
			return 0;
		}
	}
	return 1;
}

static void
case_engine_classic_private(void)
{
	uint32_t i;

	engine_env();
	make_qpair(1);
	check_engine_bound(QID);
	for (i = 0; i < 4; i++) {
		CHECK(submit_io(i, K_CONTIG) == 0);
	}
	CHECK(submit_io(4, K_FLUSH) == 0 && submit_io(5, K_BIG) == 0);
	CHECK(submit_io(6, K_CONTIG) == 0 && submit_io(7, K_CONTIG) == 0);
	CHECK(g_pq->sq_tail == 2 && g_pq->sq_desc_tail == 6);
	CHECK(g_pq->cmd[0].opc == SPDK_NVME_OPC_FLUSH && g_pq->cmd[0].cid == g_io[4].cid);
	CHECK(g_pq->cmd[1].opc == SPDK_NVME_OPC_READ && g_pq->cmd[1].cid == g_io[5].cid);
	CHECK(ssd_sq_zero());
	host_poll();			/* batched doorbell: the 6 descriptors only */
	CHECK(page_u32(IAU_DESC_TAIL_OFFSET)[QID] == 6);
	dev_fetch();
	CHECK(g_dev.npend == 6);	/* the 2 classic SQEs are invisible to the engine */
	dev_emit_fifo(6);
	CHECK(host_poll() == 6 && g_cb_total == 6);
	CHECK(g_io[4].ncb == 0 && g_io[5].ncb == 0 && g_pq->qpair.queue_depth == 2);
	CHECK(host_poll() == 0 && page_u32(IAU_DESC_TAIL_OFFSET)[QID] == 6);
	nvme_pcie_qpair_abort_trackers(&g_pq->qpair, 1);
	CHECK(g_io[4].ncb == 1 && g_io[4].sc == SPDK_NVME_SC_ABORTED_BY_REQUEST);
	CHECK(g_io[5].ncb == 1 && g_io[5].sc == SPDK_NVME_SC_ABORTED_BY_REQUEST);
	nvme_pcie_qpair_abort_trackers(&g_pq->qpair, 1);	/* nothing left to complete */
	CHECK(g_io[4].ncb == 1 && g_io[5].ncb == 1 && g_cb_total == 8);
	for (i = 0; i < 8; i++) {
		CHECK(g_io[i].ncb == 1);
	}
	CHECK(ssd_sq_zero());
	check_engine_doorbells();
	check_idle();
	destroy_qpair();
}

/* 28 (IAU-next P3): the switch is exactly SPDK_IAU_ENGINE=1: "0", "10", "", "1 " and "true" bind nothing
 * (no error either); "1" binds.  It is read per construct, so one child sees every value. */
static void
case_engine_switch_exact(void)
{
	static const char *const off[] = { "0", "10", "", "1 ", "true" };
	uint32_t i;

	mode_d_env();
	g_page_override = g_iau_page;
	for (i = 0; i < sizeof(off) / sizeof(off[0]); i++) {
		setenv("SPDK_IAU_ENGINE", off[i], 1);
		memset(g_iau_page, 0, sizeof(g_iau_page));
		make_qpair(1);
		CHECK(g_pq->flags.md_trfree);
		check_not_bound();
		destroy_qpair();
	}
	CHECK(stderr_lines("MD_ENGINE") == 0 && stderr_lines("IAU engine") == 0);
	setenv("SPDK_IAU_ENGINE", "1", 1);
	memset(g_iau_page, 0, sizeof(g_iau_page));
	make_qpair(1);
	check_engine_bound(QID);
	destroy_qpair();
}

/* 29 (IAU-next P3): two engine-bound qpairs on one controller (qid 1, batched doorbells; qid 2,
 * immediate doorbells): each gets its own QCFG, DESC_TAIL and sink entry, split SQ and MD_ENGINE line;
 * qid 2's submits ring DESC_TAIL[2] only, 500 IOs on qid 1 through the model engine ring DESC_TAIL[1]
 * only; no SSD doorbell or sink is written; qid 2's unserved IOs complete once by abort */
static void
case_engine_two_qpairs(void)
{
	struct nvme_pcie_qpair *qa, *qb;
	struct nvme_request *pool_a, *pool_b;
	long allocs_a, allocs_b;
	uint64_t qcfg = nvme_pcie_iau_qcfg_pack(NTR, 1);
	uint32_t i;

	engine_env();
	make_qpair(1);
	qa = g_pq;
	pool_a = g_reqpool;
	allocs_a = g_allocs_before;
	g_keep_ctrlr = 1;
	g_make_qid = 2;
	make_qpair(0);
	qb = g_pq;
	pool_b = g_reqpool;
	allocs_b = g_allocs_before;
	CHECK(qb->qpair.ctrlr == qa->qpair.ctrlr && qb->qpair.id == 2);
	CHECK(page_u64(IAU_QCFG_OFFSET)[1] == qcfg && page_u64(IAU_QCFG_OFFSET)[2] == qcfg);
	CHECK(page_nonzero(IAU_QCFG_OFFSET, 8, 64) == 2);
	CHECK(qa->sq_tdbl == page_u32(IAU_DESC_TAIL_OFFSET) + 1 && qb->sq_tdbl == page_u32(IAU_DESC_TAIL_OFFSET) + 2);
	CHECK(qa->cq_hdbl == page_u32(IAU_CQDB_SINK_OFFSET) + 1 && qb->cq_hdbl == page_u32(IAU_CQDB_SINK_OFFSET) + 2);
	CHECK(qa->cmd_bus_addr == (uint64_t)(uintptr_t)qa->cmd + SQ_HALF);
	CHECK(qb->cmd_bus_addr == (uint64_t)(uintptr_t)qb->cmd + SQ_HALF);
	CHECK(page_u64(SQ_DESC_RING_IOVA_OFFSET)[1] == (uint64_t)(uintptr_t)qa->sq_desc_ring);
	CHECK(page_u64(SQ_DESC_RING_IOVA_OFFSET)[2] == (uint64_t)(uintptr_t)qb->sq_desc_ring);
	CHECK(stderr_lines("MD_ENGINE qid=1 ") == 1 && stderr_lines("MD_ENGINE qid=2 ") == 1);
	CHECK(stderr_lines("MD_ENGINE") == 2);
	for (i = 5000; i < 5003; i++) {			/* g_pq == qb */
		CHECK(submit_io(i, K_CONTIG) == 0);
	}
	CHECK(page_u32(IAU_DESC_TAIL_OFFSET)[2] == 3 && page_u32(IAU_DESC_TAIL_OFFSET)[1] == 0);
	g_pq = qa;
	g_total = 500;
	g_hook = hook_resubmit;
	for (g_next_id = 0; g_next_id < 32; g_next_id++) {
		CHECK(submit_io(g_next_id, K_CONTIG) == 0);
	}
	run_until(g_total, 32, 0);
	for (i = 0; i < g_total; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].sc == 0);
	}
	CHECK(page_u32(IAU_DESC_TAIL_OFFSET)[1] == qa->sq_desc_tail && qa->sq_desc_tail == g_total % QS);
	CHECK(page_u32(IAU_DESC_TAIL_OFFSET)[2] == 3 && page_nonzero(IAU_DESC_TAIL_OFFSET, 4, 64) == 2);
	CHECK(page_nonzero(IAU_CQDB_SINK_OFFSET, 4, 64) == 0 && !ssd_doorbells_written());
	CHECK(qa->stat->cq_mmio_doorbell_updates == 0 && qb->stat->cq_mmio_doorbell_updates == 0);
	check_idle();
	g_hook = NULL;
	g_pq = qb;
	nvme_pcie_qpair_abort_trackers(&qb->qpair, 1);
	for (i = 5000; i < 5003; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].sc == SPDK_NVME_SC_ABORTED_BY_REQUEST);
	}
	CHECK(g_cb_total == g_total + 3);
	check_idle();
	g_reqpool = pool_b;
	g_allocs_before = allocs_b;
	destroy_qpair();
	g_pq = qa;
	g_reqpool = pool_a;
	g_allocs_before = allocs_a;
	destroy_qpair();
}

/* ------------------------------------------------------------------ driver */
/* fork, run fn with stderr captured, return the raw wait status (-1: fork/wait failed) */
static int
run_child_status(void (*fn)(void))
{
	pid_t pid;
	int st;

	fflush(stdout);
	fflush(stderr);
	pid = fork();
	if (pid < 0) {
		return -1;
	}
	if (pid == 0) {
		struct rlimit no_core = { 0, 0 };

		setrlimit(RLIMIT_CORE, &no_core);	/* a failing or asserting case leaves no core file */
		capture_stderr();
		fn();
		unlink(g_errpath);
		fflush(stdout);
		_exit(0);
	}
	if (waitpid(pid, &st, 0) != pid) {
		return -1;
	}
	return st;
}

static int
run_child(void (*fn)(void))
{
	int st = run_child_status(fn);

	if (st == -1) {
		return -1;
	}
	if (WIFSIGNALED(st)) {
		printf("    child killed by signal %d\n", WTERMSIG(st));
		return -1;
	}
	return WIFEXITED(st) ? WEXITSTATUS(st) : -1;
}

static const struct {
	const char *name;
	void (*fn)(void);
} g_cases[] = {
	{ "qd128_10000_ios", case_qd128 },
	{ "ineligible_takes_tracker", case_ineligible },
	{ "stack_exhausted", case_stack_exhausted },
	{ "abort_50_inflight", case_abort },
	{ "timeout_3_old", case_timeout },
	{ "forced_trackers", case_forced_trackers },
	{ "out_of_order_records", case_out_of_order },
	{ "max_completions_1", case_maxc1 },
	{ "abort_in_completion_cb", case_abort_in_completion },
	{ "nested_abort", case_nested_abort },
	{ "timeout_cb_aborts_all", case_timeout_cb_aborts },
	{ "reset_then_abort", case_reset_then_abort },
	{ "aba_stale_record_caught", case_aba_stale_record },
	{ "error_retry_then_success", case_retry_then_success },
	{ "error_dnr_or_fatal_once", case_error_delivered_once },
	{ "error_retries_exhausted", case_retries_exhausted },
	{ "error_print_disabled", case_error_print_disabled },
	{ "completion_error_inject", case_error_injection },
	{ "error_record_maxc1", case_error_maxc1 },
	{ "inject_armed_in_callback", case_inject_armed_in_cb },
	{ "error_while_injecting", case_error_while_injecting },
	{ "engine_bind_qcfg", case_engine_bind },
	{ "engine_needs_mode_d", case_engine_needs_mode_d },
	{ "engine_forced_trackers", case_engine_forced_trackers },
	{ "engine_retry_desc_tail", case_engine_retry_desc_tail },
	{ "engine_unregistrable", case_engine_unregistrable },
	{ "engine_classic_private", case_engine_classic_private },
	{ "engine_switch_exact", case_engine_switch_exact },
	{ "engine_two_qpairs", case_engine_two_qpairs },
};
#define NCASES ((int)(sizeof(g_cases) / sizeof(g_cases[0])))

int
main(int argc, char **argv)
{
	int i, pass = 0, only = argc > 1 ? atoi(argv[1]) : 0;
	int ran = 0;

	setvbuf(stdout, NULL, _IOLBF, 0);
	printf("md_trfree harness: %s build, asserts %s\n",
#ifdef SPDK_NVME_IO_CYCLE_OFF
	       "lean",
#else
	       "instr",
#endif
#ifdef NDEBUG
	       "off"
#else
	       "on"
#endif
	      );
	for (i = 0; i < NCASES; i++) {
		int rc;

		if (only != 0 && only != i + 1) {
			continue;
		}
		ran++;
		rc = run_child(g_cases[i].fn);
		printf("  case %d %-26s %s\n", i + 1, g_cases[i].name, rc == 0 ? "PASS" : "FAIL");
		pass += rc == 0;
	}
	printf("md_trfree: %d/%d PASS\n", pass, ran);
	return pass == ran && ran > 0 ? 0 : 1;
}
