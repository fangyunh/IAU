/*   SPDX-License-Identifier: BSD-3-Clause
 *   IAU2 host driver (lib/nvme/nvme_iau2.c) unit tests, suite "nvme_iau2" of nvme_pcie_common_ut (included by
 *   nvme_pcie_common_ut.c after its stubs: the IAU2 poll group wraps the PCIe one compiled there, and the runner,
 *   scripts/realcore/next/run_spdk_nvme_ut.sh, runs only its fixed list of uts).
 *   Task 10: selection, controller numbering, window queues, registration, detach. A fake IAU2 page stands for BAR0
 *   0x6000; on x86-64 a write recorder (the page read-only, each store faults once, then one single step) gives the
 *   order of the driver's stores into it.
 *   Task 11: submit and poll. A fake engine (ut_core_*) serves the registration blocks by the contract
 *   (iau2_abi.h): it maps a registered block's rings, fetches whole announced lines up to the doorbell (checking that
 *   the doorbell is even, inside the ring, and that no announced line changes before it is fetched), checks every
 *   descriptor against the IO the test submitted, and writes record lines (positions 1 to 3, then position 0 with one
 *   8-byte release store; LAP by the lap's parity) packed from its queue of records: plain, exceptions of every kind
 *   in two positions, FETCHED counts, partial and FETCHED-only lines, and it fails the test if it would ever write a
 *   line the host has not consumed (the in-flight bound). On a thread (ut_eng_start/stop) it answers the attach probe
 *   and DETACH while the driver waits; synchronously (test_iau2_million) it runs between submits and polls.
 */

#include "nvme/nvme_iau2.c"
/* Task 12b: the real IAU2 model (core and engine glue, no SPDK dependency) for test_iau2_real_model; their .text pads
 * are for the target's objects, two of them in one translation unit would clash */
#include "nvmf/vfio_user_text_pad.h"
#undef VU_TEXT_PAD64
#define VU_TEXT_PAD64() struct vu_text_pad64_unused
#include "nvmf/vfio_user_iau2_core.c"
#include "nvmf/vfio_user_iau2.c"
#include <sys/mman.h>
#include <ucontext.h>

/* ---- fakes: the stock admin path and qid allocation */
static struct spdk_nvme_cmd g_ut_admin[16];
static uint32_t g_ut_nadmin;
static int g_ut_admin_rc;
static int32_t g_ut_next_qid;

int
spdk_nvme_ctrlr_cmd_admin_raw(struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_cmd *cmd, void *buf, uint32_t len,
			      spdk_nvme_cmd_cb cb_fn, void *cb_arg)
{
	CU_ASSERT(buf == NULL && len == 0 && cb_fn == nvme_completion_poll_cb && cb_arg != NULL);
	if (g_ut_nadmin < SPDK_COUNTOF(g_ut_admin)) {
		g_ut_admin[g_ut_nadmin] = *cmd;
	}
	g_ut_nadmin++;
	return g_ut_admin_rc;
}

int32_t
spdk_nvme_ctrlr_alloc_qid(struct spdk_nvme_ctrlr *ctrlr)
{
	return g_ut_next_qid++;
}

static uint32_t g_ut_stock_connects;
static int g_ut_stock_rc;

static int
ut_stock_connect(struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_qpair *qpair)
{
	g_ut_stock_connects++;
	return g_ut_stock_rc;
}

/* the stock transport submit (the qpair's own queue): records the request; a failed controller's -ENXIO, as the
 * stock layer refuses it (nvme_qpair.c, before the transport) */
static uint32_t g_ut_stock_submits;
static struct nvme_request *g_ut_stock_req;

static int
ut_stock_submit(struct spdk_nvme_qpair *qpair, struct nvme_request *req)
{
	g_ut_stock_submits++;
	g_ut_stock_req = req;
	return qpair->ctrlr->is_failed ? -ENXIO : 0;
}

static uint16_t
ut_stock_max_sges(struct spdk_nvme_ctrlr *ctrlr)
{
	return 1;	/* nvme_vfio_user.c NVME_MAX_SGES */
}

/* nvme_ns_cmd.c's stock bodies (not linked here; the IAU2 entries' public symbols jump to them by these aliases) */
static uint32_t g_ut_nsstock;

#define UT_NSSTOCK(name, ...) int nvme_ns_cmd_##name##_stock(__VA_ARGS__) \
	{ g_ut_nsstock++; return ns->ctrlr->is_failed ? -ENXIO : 0; }	/* a failed controller: as the stock layer */
UT_NSSTOCK(flush, struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, spdk_nvme_cmd_cb cb_fn, void *cb_arg)
UT_NSSTOCK(write_zeroes, struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba, uint32_t lba_count,
	   spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags)
UT_NSSTOCK(verify, struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba, uint32_t lba_count,
	   spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags)
UT_NSSTOCK(compare, struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, uint64_t lba,
	   uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags)
UT_NSSTOCK(compare_with_md, struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, void *metadata,
	   uint64_t lba, uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags,
	   uint16_t apptag_mask, uint16_t apptag)
#define UT_NSSTOCK_V(name) UT_NSSTOCK(name, struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba, \
	uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags, \
	spdk_nvme_req_reset_sgl_cb reset_sgl_fn, spdk_nvme_req_next_sge_cb next_sge_fn)
#define UT_NSSTOCK_VMD(name) UT_NSSTOCK(name, struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba, \
	uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags, \
	spdk_nvme_req_reset_sgl_cb reset_sgl_fn, spdk_nvme_req_next_sge_cb next_sge_fn, void *metadata, \
	uint16_t apptag_mask, uint16_t apptag)
UT_NSSTOCK_V(comparev) UT_NSSTOCK_V(readv) UT_NSSTOCK_V(writev)
UT_NSSTOCK_VMD(comparev_with_md) UT_NSSTOCK_VMD(readv_with_md) UT_NSSTOCK_VMD(writev_with_md)
#define UT_NSSTOCK_EXT(name) UT_NSSTOCK(name, struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *payload, \
	uint64_t lba, uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, struct spdk_nvme_ns_cmd_ext_io_opts *opts)
#define UT_NSSTOCK_VEXT(name) UT_NSSTOCK(name, struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba, \
	uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, spdk_nvme_req_reset_sgl_cb reset_sgl_fn, \
	spdk_nvme_req_next_sge_cb next_sge_fn, struct spdk_nvme_ns_cmd_ext_io_opts *opts)
UT_NSSTOCK_EXT(read_ext) UT_NSSTOCK_EXT(write_ext) UT_NSSTOCK_VEXT(readv_ext) UT_NSSTOCK_VEXT(writev_ext)
UT_NSSTOCK(dataset_management, struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint32_t type,
	   const struct spdk_nvme_dsm_range *ranges, uint16_t num_ranges, spdk_nvme_cmd_cb cb_fn, void *cb_arg)

/* nvme_qpair.c's (not linked here): the queued requests through the transport until one is refused again */
static uint32_t g_ut_resubmits;

void
nvme_qpair_resubmit_requests(struct spdk_nvme_qpair *qpair, uint32_t num_requests)
{
	struct nvme_request *req;
	uint32_t i;

	g_ut_resubmits++;
	for (i = 0; i < num_requests && (req = STAILQ_FIRST(&qpair->queued_req)) != NULL; i++) {
		STAILQ_REMOVE_HEAD(&qpair->queued_req, stailq);
		if (iau2_submit_request(qpair, req) == -EAGAIN) {	/* the transport's, for an IAU2 qpair */
			STAILQ_INSERT_HEAD(&qpair->queued_req, req, stailq);
			break;
		}
	}
}

/* the stock transport disconnect */
static uint32_t g_ut_stock_disconnects;

static void
ut_stock_disconnect(struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_qpair *qpair)
{
	g_ut_stock_disconnects++;
}

/* nvme_qpair.c's: queued requests with that callback argument (none here unless a test says so) */
static uint32_t g_ut_queued_aborts, g_ut_queued_abort_calls;

uint32_t
nvme_qpair_abort_queued_reqs_with_cbarg(struct spdk_nvme_qpair *qpair, void *cmd_cb_arg)
{
	g_ut_queued_abort_calls++;
	return g_ut_queued_aborts;
}

/* nvme_qpair.c's nvme_completion_is_retry() rule (SPDK's retry policy), for g_ut_is_retry */
static bool
ut_is_retry_spdk(const struct spdk_nvme_cpl *cpl)
{
	switch ((int)cpl->status.sct) {
	case SPDK_NVME_SCT_GENERIC:
		return (cpl->status.sc == SPDK_NVME_SC_NAMESPACE_NOT_READY ||
			cpl->status.sc == SPDK_NVME_SC_FORMAT_IN_PROGRESS) && !cpl->status.dnr;
	case SPDK_NVME_SCT_PATH:
		return cpl->status.sc == SPDK_NVME_SC_INTERNAL_PATH_ERROR && !cpl->status.dnr;
	default:
		return false;
	}
}

/* ---- fakes: configuration, the BAR0 mapper, namespaces, the old fast path and the stock body */
struct nvme_iau_cfg g_nvme_iau_cfg;	/* nvme_iau.c's, which this ut does not link */
static struct spdk_nvme_ctrlr g_ut_ctrlr[2];
static struct spdk_nvme_ns g_ut_ns[2];	/* namespace 1 of each controller */
static uint32_t g_ut_bar_calls;

/* nvme_qpair.c's: a qpair's queued requests aborted (Task 12c: a give-up's); counted per controller */
static uint32_t g_ut_qabort[2];

void
nvme_qpair_abort_all_queued_reqs(struct spdk_nvme_qpair *qpair)
{
	g_ut_qabort[qpair->ctrlr == &g_ut_ctrlr[1]]++;
}

/* nvme_transport.c's: a qpair's own outstanding trackers aborted (Task 12c review: a reset's); counted per controller */
static uint32_t g_ut_trabort[2];

void
nvme_transport_qpair_abort_reqs(struct spdk_nvme_qpair *qpair)
{
	g_ut_trabort[qpair->ctrlr == &g_ut_ctrlr[1]]++;
}

/* nvme_ctrlr.c's: a deferred free run by the stock pass (Task 12c review); the qpair leaves its group's lists */
static uint32_t g_ut_frees;

int
spdk_nvme_ctrlr_free_io_qpair(struct spdk_nvme_qpair *qpair)
{
	struct spdk_nvme_transport_poll_group *tg = qpair->poll_group;
	struct spdk_nvme_qpair *qp;

	g_ut_frees++;
	STAILQ_FOREACH(qp, &tg->connected_qpairs, poll_group_stailq) {
		if (qp == qpair) {
			STAILQ_REMOVE(&tg->connected_qpairs, qpair, spdk_nvme_qpair, poll_group_stailq);
			return 0;
		}
	}
	STAILQ_REMOVE(&tg->disconnected_qpairs, qpair, spdk_nvme_qpair, poll_group_stailq);
	return 0;
}

void *
spdk_vfio_user_get_bar_addr(struct vfio_device *dev, uint32_t index, uint64_t offset, uint32_t len)
{
	g_ut_bar_calls++;
	CU_ASSERT(index == 0 && offset == IAU2_BAR0_PAGE_OFFSET && len == IAU2_BAR0_PAGE_SIZE);
	return dev;	/* the tests pass the fake page as the device */
}

struct spdk_nvme_ns *
spdk_nvme_ctrlr_get_ns(struct spdk_nvme_ctrlr *ctrlr, uint32_t nsid)
{
	struct spdk_nvme_ns *ns = &g_ut_ns[ctrlr == &g_ut_ctrlr[1]];

	return nsid == ns->id ? ns : NULL;
}

static uint32_t g_ut_fast_calls;

int
nvme_iau_fast_rw(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, void *metadata, uint64_t lba,
		 uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t opc, uint32_t io_flags,
		 uint16_t apptag_mask, uint16_t apptag)
{
	g_ut_fast_calls++;
	return 77;
}

static uint32_t g_ut_contig_calls;
static struct {
	struct spdk_nvme_ns	*ns;
	struct spdk_nvme_qpair	*qpair;
	void			*buffer, *md, *cb_arg;
	uint64_t		lba;
	uint32_t		lba_count, opc, io_flags;
	spdk_nvme_cmd_cb	cb_fn;
	uint16_t		apptag_mask, apptag;
} g_ut_contig;

/* the stock body (nvme_ns_cmd.c): records its arguments; a declined IO is the caller's to complete */
int
nvme_ns_cmd_rw_contig(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, void *metadata,
		      uint64_t lba, uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t opc,
		      uint32_t io_flags, uint16_t apptag_mask, uint16_t apptag)
{
	g_ut_contig_calls++;
	g_ut_contig.ns = ns;
	g_ut_contig.qpair = qpair;
	g_ut_contig.buffer = buffer;
	g_ut_contig.md = metadata;
	g_ut_contig.lba = lba;
	g_ut_contig.lba_count = lba_count;
	g_ut_contig.cb_fn = cb_fn;
	g_ut_contig.cb_arg = cb_arg;
	g_ut_contig.opc = opc;
	g_ut_contig.io_flags = io_flags;
	g_ut_contig.apptag_mask = apptag_mask;
	g_ut_contig.apptag = apptag;
	return ns->ctrlr->is_failed ? -ENXIO : 0;	/* a failed controller: as the stock layer */
}

/* ---- the fake IAU2 page and its write recorder */
#define UT_PG 4096u
static uint8_t *g_ut_page[2];	/* two controllers' IAU2 pages */
static uint8_t *g_ut_rec_page;	/* the page being recorded */
static uint32_t g_ut_wr[64], g_ut_nwr;

#if defined(__x86_64__) && defined(__linux__)
static struct sigaction g_ut_old_segv, g_ut_old_trap;

static void
ut_segv(int sig, siginfo_t *si, void *ctx)
{
	ucontext_t *uc = ctx;
	uintptr_t o = (uintptr_t)si->si_addr - (uintptr_t)g_ut_rec_page;

	if (o >= UT_PG || g_ut_nwr == SPDK_COUNTOF(g_ut_wr)) {
		abort();
	}
	g_ut_wr[g_ut_nwr++] = (uint32_t)o;
	mprotect(g_ut_rec_page, UT_PG, PROT_READ | PROT_WRITE);
	uc->uc_mcontext.gregs[REG_EFL] |= 0x100;	/* TF: trap once the store has retired */
}

static void
ut_trap(int sig, siginfo_t *si, void *ctx)
{
	ucontext_t *uc = ctx;

	uc->uc_mcontext.gregs[REG_EFL] &= ~0x100;
	mprotect(g_ut_rec_page, UT_PG, PROT_READ);
}

static void
ut_rec_begin(uint8_t *page)
{
	struct sigaction s = { .sa_flags = SA_SIGINFO };

	g_ut_rec_page = page;
	g_ut_nwr = 0;
	sigemptyset(&s.sa_mask);
	s.sa_sigaction = ut_segv;
	sigaction(SIGSEGV, &s, &g_ut_old_segv);
	s.sa_sigaction = ut_trap;
	sigaction(SIGTRAP, &s, &g_ut_old_trap);
	mprotect(page, UT_PG, PROT_READ);
}

static void
ut_rec_end(void)
{
	mprotect(g_ut_rec_page, UT_PG, PROT_READ | PROT_WRITE);
	sigaction(SIGSEGV, &g_ut_old_segv, NULL);
	sigaction(SIGTRAP, &g_ut_old_trap, NULL);
}
#define UT_REC 1
#else
static void ut_rec_begin(uint8_t *page) { g_ut_rec_page = page; g_ut_nwr = 0; }
static void ut_rec_end(void) {}
#define UT_REC 0	/* no recorder: the order checks are skipped */
#endif

static volatile uint64_t *
ut_reg64(uint8_t *page, uint32_t core, uint32_t off)
{
	return (volatile uint64_t *)(page + core * IAU2_REG_STRIDE + off);
}

static uint32_t
ut_reg32(uint8_t *page, uint32_t core, uint32_t off)
{
	return *(volatile uint32_t *)(page + core * IAU2_REG_STRIDE + off);
}

/* ---- the fake engine: one ut_core per (page, block) */
enum { UT_FREE, UT_MAPPED, UT_REFUSED };
struct ut_slot {	/* a record of the engine's queue: one or two positions */
	struct iau2_rec	r[2];
	uint8_t		n;
};
struct ut_core {
	int		state;
	struct iau2_desc *desc;
	struct iau2_rec	*rec;
	uint32_t	fetched, sent;	/* lines fetched; the count last reported */
	uint32_t	widx;		/* record lines written */
	uint64_t	db;		/* the doorbell last read */
	uint64_t	sum[IAU2_DESC_LINES];	/* checksums of the announced lines */
	uint64_t	records, busy, exc, lines, ios;
};
static struct ut_core g_ut_core[2][IAU2_REG_MAX_CORES];
static uint32_t g_ut_eng_errs;	/* contract violations the engine saw */
static uint32_t g_ut_overrun;	/* lines it would have written over unconsumed ones */
static bool g_ut_refuse;	/* registrations are refused (never mapped, never answered) */
static bool g_ut_no_timeout;	/* no TIMEOUT notices (whose late final record can take a second line) */
static const struct nvme_iau2_att *g_ut_host;	/* the attachment of core [0][0], for the overrun check */
/* without the million run's IO table: an IO descriptor is counted (UT_ECHO_COUNT, the test writes the records), or
 * logged and answered with one plain record (status g_ut_echo_st()), or with a TIMEOUT notice now and its late final
 * record queued in g_ut_late */
enum { UT_ECHO_COUNT, UT_ECHO_PLAIN, UT_ECHO_TIMEOUT };
static int g_ut_echo;
static uint16_t (*g_ut_echo_st)(const struct iau2_desc *d);
static struct iau2_desc g_ut_dlog[512];
static uint32_t g_ut_ndlog;
/* control descriptors core [0][0] fetched (RETRY, GIVEUP, ABORT), the last ones logged; ERROR notices of the million
 * run by slot, which a GIVEUP ends with one final record (its status and cdw0 from the descriptor) */
static uint32_t g_ut_ctl[6];	/* RETRY .. DRIVE_GIVEUP_ALL */
static struct iau2_desc g_ut_clog[64];
static uint32_t g_ut_nclog;
static struct { uint32_t id; uint8_t idx, live; } g_ut_err[IAU2_SLOTS];

/* the IO queue of core [0][0] (synchronous mode only) */
#define UT_Q 8192u
static struct ut_slot g_ut_q[UT_Q], g_ut_late[UT_Q];
static uint32_t g_ut_qh, g_ut_qt, g_ut_lh, g_ut_lt;
static uint64_t g_ut_rnd = 0x9E3779B97F4A7C15ull;

static uint32_t
ut_rand(void)
{
	g_ut_rnd ^= g_ut_rnd << 13;
	g_ut_rnd ^= g_ut_rnd >> 7;
	g_ut_rnd ^= g_ut_rnd << 17;
	return (uint32_t)(g_ut_rnd >> 11);
}

static uint64_t
ut_sum(const struct iau2_desc *d)
{
	uint64_t s = 0x84222325;
	const uint64_t *w = (const uint64_t *)d;
	uint32_t i;

	for (i = 0; i < 8; i++) {
		s = (s ^ w[i]) * 0x100000001b3ull;
	}
	return s;
}

static volatile uint8_t *
ut_blk(uint32_t p, uint32_t n)
{
	return g_ut_page[p] + n * IAU2_REG_STRIDE;
}

/* the engine executed a DETACH (or the test plays that answer): REGISTERED 0, the block free */
static void
ut_answer_detach(uint32_t p, uint32_t n)
{
	g_ut_core[p][n].state = UT_FREE;
	__atomic_store_n((volatile uint64_t *)(ut_blk(p, n) + IAU2_REG_REGISTERED), 0, __ATOMIC_RELEASE);
}

/* the 1,000,000-IO run's IOs: every attribute follows from the id (the callback argument) */
#define UT_N 1000000u
struct ut_io {
	uint32_t	exp_cdw0;
	uint16_t	exp_status;
	uint8_t		exp_set, calls;
};
static struct ut_io *g_ut_io;
static uint32_t g_ut_bad;	/* callbacks with a wrong argument, status, result word or function, or a second call */
static uint32_t g_ut_done;

static uint32_t ut_io_drive(uint32_t id) { return id & 1; }
static uint32_t ut_io_opc(uint32_t id) { return (id >> 1) & 1 ? SPDK_NVME_OPC_READ : SPDK_NVME_OPC_WRITE; }
static uint32_t ut_io_cnt(uint32_t id) { return 1 + id % 8; }
static uint64_t ut_io_lba(uint32_t id) { return (uint64_t)id * 13; }
static uint64_t ut_io_buf(uint32_t id) { return 0x100000ull + (uint64_t)id * 64; }
static uint32_t ut_io_cbw(uint32_t id) { return (id / 3) % 3; }

static uint32_t
ut_io_flags(uint32_t id)
{
	return (id % 7 == 0 ? SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS : 0) |
	       (id % 11 == 0 ? SPDK_NVME_IO_FLAGS_LIMITED_RETRY : 0);
}

static void
ut_push(struct ut_slot *q, uint32_t *t, uint32_t h, const struct iau2_rec *r, uint8_t n)
{
	if (*t - h == UT_Q) {
		g_ut_eng_errs++;
		return;
	}
	memcpy(q[*t % UT_Q].r, r, n * sizeof(*r));
	q[*t % UT_Q].n = n;
	(*t)++;
}

#define UT_ST(sc, sct, dnr) ((uint16_t)(((sc) << 1) | ((sct) << 9) | ((dnr) << 15)))

/* an IO descriptor fetched by core [0][0]: checked against its id, then an outcome queued */
static void
ut_core_io(const struct iau2_desc *d)
{
	uint32_t id = (uint32_t)d->cb_arg, r = ut_rand() % 100, kind = 0;
	uint8_t idx = (uint8_t)(d->w0 >> 40);
	struct iau2_rec rec[2] = { { .cb_arg = d->cb_arg, .cb_idx = idx, .flags = IAU2_RF_VALID } };
	struct iau2_exc *x = (struct iau2_exc *)&rec[1];
	struct iau2_rec late = rec[0];
	struct ut_io *io;
	uint32_t fl;

	if (g_ut_io == NULL) {
		g_ut_core[0][0].ios++;
		if (g_ut_echo == UT_ECHO_COUNT) {
			return;	/* fetch only: the test writes the records */
		}
		g_ut_dlog[g_ut_ndlog++ % SPDK_COUNTOF(g_ut_dlog)] = *d;
		rec[0].cdw0 = (uint32_t)d->cb_arg ^ 0xC0DE;
		rec[0].status = g_ut_echo_st != NULL ? g_ut_echo_st(d) : 0;
		if (g_ut_echo == UT_ECHO_TIMEOUT) {
			late = rec[0];
			rec[0].flags |= IAU2_RF_EXC;
			rec[0].status = UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 0);
			x->kind = IAU2_X_TIMEOUT;
			ut_push(g_ut_late, &g_ut_lt, g_ut_lh, &late, 1);
		}
		ut_push(g_ut_q, &g_ut_qt, g_ut_qh, rec, g_ut_echo == UT_ECHO_TIMEOUT ? 2 : 1);
		return;
	}
	if (id >= UT_N || d->cb_arg >= UT_N) {
		g_ut_eng_errs++;
		return;
	}
	io = &g_ut_io[id];
	fl = ut_io_flags(id);
	if ((d->w0 & 0xFF) != (ut_io_opc(id) == SPDK_NVME_OPC_READ ? IAU2_OP_READ : IAU2_OP_WRITE) ||
	    (d->w0 >> 8 & 0xFF) != ((fl & SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS ? IAU2_F_FUA : 0) |
				    (fl & SPDK_NVME_IO_FLAGS_LIMITED_RETRY ? IAU2_F_LIMITED_RETRY : 0)) ||
	    (d->w0 >> 16 & 0x7F) != ut_io_drive(id) || (d->w0 >> 23 & 1) != 0 ||
	    (d->w0 >> 24 & 0xFFFF) != ut_io_cnt(id) - 1 || (d->w0 >> 48) != 0 || d->lba != ut_io_lba(id) ||
	    d->buf != ut_io_buf(id) || io->exp_set) {
		g_ut_eng_errs++;
	}
	g_ut_core[0][0].ios++;
	if (r < 66) {			/* success */
		rec[0].cdw0 = id * 2654435761u;
	} else if (r < 72) {		/* a plain record with an error status */
		rec[0].status = UT_ST(SPDK_NVME_SC_DATA_TRANSFER_ERROR, 0, 0);
	} else if (r < 77) {		/* (BUSY needs its ring position: the real-model test has it) */
		rec[0].status = UT_ST(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0, 1);
	} else if (r < 80) {
		kind = IAU2_X_BAD_DESC;
		rec[0].status = UT_ST(SPDK_NVME_SC_INVALID_OPCODE, 0, 1);
	} else if (r < 85) {		/* a notice: not retryable (the rule is unset), so a GIVEUP ends it */
		kind = IAU2_X_ERROR;
		rec[0].status = UT_ST(SPDK_NVME_SC_UNRECOVERED_READ_ERROR, SPDK_NVME_SCT_MEDIA_ERROR, 0);
		rec[0].cdw0 = id;
	} else if (r < 91 && !g_ut_no_timeout) {	/* a notice, then the late completion: the final record */
		kind = IAU2_X_TIMEOUT;
		rec[0].status = UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 0);
		late.cdw0 = id ^ 0x5A5A5A5Au;
		late.status = (r & 1) ? 0 : UT_ST(SPDK_NVME_SC_DATA_TRANSFER_ERROR, 0, 0);
	} else if (r < 95) {
		kind = IAU2_X_ABORTED;
		rec[0].status = UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 1);
	} else {
		rec[0].cdw0 = ~id;
	}
	if (kind != 0) {
		rec[0].flags |= IAU2_RF_EXC;
		x->slot = id % IAU2_SLOTS;
		x->kind = (uint8_t)kind;
		x->drive = (uint8_t)ut_io_drive(id);
		x->notices = 1;
		if (kind == IAU2_X_ERROR) {
			g_ut_eng_errs += g_ut_err[x->slot].live;
			g_ut_err[x->slot].id = id;
			g_ut_err[x->slot].idx = idx;
			g_ut_err[x->slot].live = 1;
		}
	}
	io->exp_set = 1;
	io->exp_status = kind == IAU2_X_TIMEOUT ? late.status : rec[0].status;
	io->exp_cdw0 = kind == IAU2_X_TIMEOUT ? late.cdw0 : rec[0].cdw0;
	ut_push(g_ut_q, &g_ut_qt, g_ut_qh, rec, kind ? 2 : 1);
	if (kind == IAU2_X_TIMEOUT) {
		ut_push(g_ut_late, &g_ut_lt, g_ut_lh, &late, 1);
	}
}

/* a control descriptor of core [0][0]: counted, logged; the million run's GIVEUP of an ERROR notice: the final record */
static void
ut_core_ctl(const struct iau2_desc *d)
{
	uint32_t op = d->w0 & 0xFF, s = (uint32_t)d->lba;
	struct iau2_rec rec = { .cdw0 = (uint32_t)d->buf, .status = (uint16_t)(d->w0 >> 24), .flags = IAU2_RF_VALID };

	g_ut_ctl[op - IAU2_OP_RETRY]++;
	g_ut_clog[g_ut_nclog++ % SPDK_COUNTOF(g_ut_clog)] = *d;
	if (g_ut_io != NULL && op == IAU2_OP_GIVEUP && s < IAU2_SLOTS && g_ut_err[s].live) {
		rec.cb_arg = g_ut_err[s].id;
		rec.cb_idx = g_ut_err[s].idx;
		g_ut_err[s].live = 0;
		ut_push(g_ut_q, &g_ut_qt, g_ut_qh, &rec, 1);
	} else if (g_ut_io != NULL && op != IAU2_OP_RETRY) {
		g_ut_eng_errs++;	/* the million run's notices: ERROR given up, TIMEOUT retried */
	}
}

/* up to max announced lines of block (p, n): each checked unchanged since its doorbell, its descriptors taken */
static void
ut_core_fetch(uint32_t p, uint32_t n, uint32_t max)
{
	struct ut_core *k = &g_ut_core[p][n];
	volatile uint8_t *b = ut_blk(p, n);
	uint64_t db = __atomic_load_n((volatile uint64_t *)(b + IAU2_REG_DOORBELL), __ATOMIC_ACQUIRE);
	const struct iau2_desc *d;
	uint32_t l, h, op;

	if ((db & 1) || db < k->db || (uint32_t)(db / 2) - k->fetched > IAU2_DESC_LINES) {
		g_ut_eng_errs++;	/* a half line announced, backwards, or beyond the ring */
		return;
	}
	for (l = (uint32_t)(k->db / 2); l != (uint32_t)(db / 2); l++) {
		k->sum[l % IAU2_DESC_LINES] = ut_sum(&k->desc[(size_t)(l % IAU2_DESC_LINES) * 2]);
	}
	k->db = db;
	for (l = 0; l < max && k->fetched != (uint32_t)(db / 2); l++) {
		d = &k->desc[(size_t)(k->fetched % IAU2_DESC_LINES) * 2];
		if (ut_sum(d) != k->sum[k->fetched % IAU2_DESC_LINES]) {
			g_ut_eng_errs++;	/* the host wrote into an announced line */
		}
		k->fetched++;
		for (h = 0; h < 2; h++) {
			op = d[h].w0 & 0xFF;
			if (op == IAU2_OP_DETACH) {
				ut_answer_detach(p, n);
				return;
			} else if (op >= IAU2_OP_READ && op <= IAU2_OP_PASSTHRU) {
				if (p == 0 && n == 0) {
					ut_core_io(&d[h]);
				} else {
					g_ut_core[p][n].ios++;	/* other cores: fetch only, the test writes the records */
				}
			} else if (op >= IAU2_OP_RETRY && op <= IAU2_OP_DRIVE_GIVEUP_ALL && p == 0 && n == 0) {
				ut_core_ctl(&d[h]);
			} else if (op != IAU2_OP_NONE) {
				g_ut_eng_errs++;
			}
		}
	}
}

/* one record line of block (p, n): up to want positions from the queue, the FETCHED count if it moved (first or
 * last); 0 when there is nothing to write */
static int
ut_core_line(uint32_t p, uint32_t n, uint32_t want, bool fetched_first)
{
	struct ut_core *k = &g_ut_core[p][n];
	struct iau2_rec l[4];
	uint32_t m = 0, i;
	bool f = k->fetched != k->sent;
	struct iau2_rec *dst;

	memset(l, 0, sizeof(l));
	if (f && fetched_first) {
		l[m++] = (struct iau2_rec) { .cdw0 = k->fetched, .flags = IAU2_RF_VALID | IAU2_RF_FETCHED };
		f = false;
	}
	while (p == 0 && n == 0 && m < want && g_ut_qh != g_ut_qt && m + g_ut_q[g_ut_qh % UT_Q].n <= 4) {
		memcpy(&l[m], g_ut_q[g_ut_qh % UT_Q].r, g_ut_q[g_ut_qh % UT_Q].n * sizeof(l[0]));
		m += g_ut_q[g_ut_qh % UT_Q].n;
		g_ut_qh++;
	}
	if (f && m < 4) {
		l[m++] = (struct iau2_rec) { .cdw0 = k->fetched, .flags = IAU2_RF_VALID | IAU2_RF_FETCHED };
	}
	if (m == 0) {
		return 0;
	}
	if (p == 0 && n == 0 && g_ut_host != NULL && k->widx - g_ut_host->rhead >= IAU2_REC_LINES) {
		g_ut_overrun++;	/* the line would land on one the host has not read */
	}
	for (i = 0; i < 4; i++) {
		if (l[i].flags & IAU2_RF_VALID) {
			if (l[i].flags & IAU2_RF_FETCHED) {
				k->sent = l[i].cdw0;
			} else {
				k->records++;
				if (l[i].flags & IAU2_RF_EXC) {
					((struct iau2_exc *)&l[i + 1])->kind == IAU2_X_BUSY ? k->busy++ : k->exc++;
				}
			}
			l[i].flags |= ((k->widx / IAU2_REC_LINES) & 1) ? IAU2_RF_LAP : 0;
			i += (l[i].flags & IAU2_RF_EXC) != 0;
		}
	}
	dst = &k->rec[(size_t)(k->widx % IAU2_REC_LINES) * 4];
	memcpy(&dst[1], &l[1], 3 * sizeof(l[0]));
	__atomic_thread_fence(__ATOMIC_RELEASE);
	dst[0].cb_arg = l[0].cb_arg;
	__atomic_store_n((uint64_t *)&dst[0].cdw0, *(uint64_t *)&l[0].cdw0, __ATOMIC_RELEASE);
	k->widx++;
	k->lines++;
	return 1;
}

/* a registration seen by the engine: mapped, or refused (never mapped) */
static void
ut_core_scan(uint32_t p, uint32_t n)
{
	struct ut_core *k = &g_ut_core[p][n];
	volatile uint8_t *b = ut_blk(p, n);
	uint64_t reg = __atomic_load_n((volatile uint64_t *)(b + IAU2_REG_REGISTERED), __ATOMIC_ACQUIRE);

	if (reg == 0) {
		if (k->state == UT_REFUSED) {
			k->state = UT_FREE;
		}
		return;
	}
	if (k->state != UT_FREE) {
		return;
	}
	if (g_ut_refuse) {
		k->state = UT_REFUSED;
		return;
	}
	if (*(volatile uint32_t *)(b + IAU2_REG_CORE_ID) != n ||
	    *(volatile uint32_t *)(b + IAU2_REG_DESC_LINES) != IAU2_DESC_LINES ||
	    *(volatile uint32_t *)(b + IAU2_REG_REC_LINES) != IAU2_REC_LINES) {
		g_ut_eng_errs++;
	}
	memset(k, 0, sizeof(*k));
	k->desc = (struct iau2_desc *)(uintptr_t) * (volatile uint64_t *)(b + IAU2_REG_DESC_ADDR);
	k->rec = (struct iau2_rec *)(uintptr_t) * (volatile uint64_t *)(b + IAU2_REG_REC_ADDR);
	k->state = UT_MAPPED;
}

/* every block of both pages: registration, fetch, the FETCHED count (the attach probe's answer, DETACH) */
static void
ut_core_all(void)
{
	uint32_t p, n;

	for (p = 0; p < 2; p++) {
		for (n = 0; n < IAU2_REG_MAX_CORES; n++) {
			ut_core_scan(p, n);
			if (g_ut_core[p][n].state == UT_MAPPED) {
				ut_core_fetch(p, n, IAU2_DESC_LINES);
			}
			if (g_ut_core[p][n].state == UT_MAPPED) {
				ut_core_line(p, n, 4, true);
			}
		}
	}
}

static volatile int g_ut_eng_run;
static pthread_t g_ut_eng_thr;

static void *
ut_eng_thread(void *arg)
{
	while (__atomic_load_n(&g_ut_eng_run, __ATOMIC_ACQUIRE)) {
		ut_core_all();
	}
	return NULL;
}

static void
ut_eng_start(void)
{
	__atomic_store_n(&g_ut_eng_run, 1, __ATOMIC_RELEASE);
	SPDK_CU_ASSERT_FATAL(pthread_create(&g_ut_eng_thr, NULL, ut_eng_thread, NULL) == 0);
}

static void
ut_eng_stop(void)
{
	__atomic_store_n(&g_ut_eng_run, 0, __ATOMIC_RELEASE);
	pthread_join(g_ut_eng_thr, NULL);
}

/* ---- fixtures */
static struct spdk_nvme_transport_ops g_ut_ops;

static void
ut_reset(void)
{
	uint32_t i;

	memset(g_iau2_drive, 0, sizeof(g_iau2_drive));
	memset(g_iau2_pend, 0, sizeof(g_iau2_pend));
	g_iau2_dused = 0;
	g_iau2_ndrives = 0;
	g_iau2_cores = 0;
	g_ut_nadmin = 0;
	g_ut_admin_rc = 0;
	g_ut_next_qid = 10;
	g_ut_stock_connects = 0;
	g_ut_stock_rc = 0;
	g_ut_bar_calls = 0;
	g_ut_fast_calls = 0;
	g_ut_contig_calls = 0;
	g_ut_eng_errs = 0;
	g_ut_overrun = 0;
	g_ut_refuse = false;
	g_ut_no_timeout = false;
	g_ut_host = NULL;
	g_ut_echo = UT_ECHO_COUNT;
	g_ut_echo_st = NULL;
	g_ut_ndlog = 0;
	g_ut_stock_submits = 0;
	g_ut_stock_req = NULL;
	g_ut_resubmits = 0;
	g_ut_nsstock = 0;
	g_ut_queued_aborts = g_ut_queued_abort_calls = 0;
	g_ut_stock_disconnects = 0;
	memset(g_ut_qabort, 0, sizeof(g_ut_qabort));
	memset(g_ut_trabort, 0, sizeof(g_ut_trabort));
	g_ut_frees = 0;
	g_ut_admin_wait_hook = NULL;
	g_ut_is_retry = NULL;
	memset(g_ut_ctl, 0, sizeof(g_ut_ctl));
	g_ut_nclog = 0;
	memset(g_ut_err, 0, sizeof(g_ut_err));
	MOCK_CLEAR(nvme_ctrlr_get_current_process);
	g_ut_qh = g_ut_qt = g_ut_lh = g_ut_lt = 0;
	memset(g_ut_core, 0, sizeof(g_ut_core));
	g_nvme_iau2_detach_us = 100;
	MOCK_SET(nvme_wait_for_adminq_completion, 0);
	MOCK_SET(spdk_nvme_ctrlr_get_first_active_ns, 1);
	for (i = 0; i < 2; i++) {
		if (g_ut_page[i] == NULL) {
			g_ut_page[i] = mmap(NULL, UT_PG, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
			SPDK_CU_ASSERT_FATAL(g_ut_page[i] != MAP_FAILED);
		}
		memset(g_ut_page[i], 0, UT_PG);
		memset(&g_ut_ctrlr[i], 0, sizeof(g_ut_ctrlr[i]));
		snprintf(g_ut_ctrlr[i].trid.traddr, sizeof(g_ut_ctrlr[i].trid.traddr), "/ut/ep%u", i);
		memset(&g_ut_ns[i], 0, sizeof(g_ut_ns[i]));
		g_ut_ns[i].ctrlr = &g_ut_ctrlr[i];
		g_ut_ns[i].id = 1;
		g_ut_ns[i].sector_size = 4096;
		g_ut_ns[i].extended_lba_size = 4096;
		g_ut_ns[i].sectors_per_max_io = 256;
		g_ut_ctrlr[i].opts.transport_retry_count = SPDK_NVME_DEFAULT_RETRY_COUNT;
	}
	memset(&g_nvme_iau_cfg, 0, sizeof(g_nvme_iau_cfg));
	g_nvme_iau_cfg.iau2 = 1;
	g_nvme_iau_cfg.iau2_db_batch = NVME_IAU2_DB_BATCH_DEFAULT;
	memset(&g_ut_ops, 0, sizeof(g_ut_ops));
	g_ut_ops.ctrlr_connect_qpair = ut_stock_connect;
	g_ut_ops.ctrlr_disconnect_qpair = ut_stock_disconnect;
	g_ut_ops.poll_group_create = nvme_pcie_poll_group_create;
	g_ut_ops.poll_group_process_completions = nvme_pcie_poll_group_process_completions;
	g_ut_ops.poll_group_destroy = nvme_pcie_poll_group_destroy;
	g_ut_ops.poll_group_remove = nvme_pcie_poll_group_remove;
	g_ut_ops.qpair_submit_request = ut_stock_submit;
	g_ut_ops.ctrlr_get_max_sges = ut_stock_max_sges;
	nvme_iau2_select_ops(&g_ut_ops);
}

/* the two controllers as drives 0 and 1 (their pages stand for their devices) */
static void
ut_add_drives(void)
{
	CU_ASSERT(nvme_iau2_ctrlr_add(&g_ut_ctrlr[0], (struct vfio_device *)g_ut_page[0]) == 0);
	CU_ASSERT(nvme_iau2_ctrlr_add(&g_ut_ctrlr[1], (struct vfio_device *)g_ut_page[1]) == 0);
}

/* a poll group as nvme_transport_poll_group_create() makes it */
static struct spdk_nvme_transport_poll_group *
ut_group(void)
{
	struct spdk_nvme_transport_poll_group *tg = g_ut_ops.poll_group_create();

	SPDK_CU_ASSERT_FATAL(tg != NULL);
	STAILQ_INIT(&tg->connected_qpairs);
	STAILQ_INIT(&tg->disconnected_qpairs);
	return tg;
}

static struct nvme_iau2_att *
ut_att(struct spdk_nvme_transport_poll_group *tg)
{
	return &SPDK_CONTAINEROF(tg, struct nvme_iau2_pg, pg.group)->att;
}

/* a vfio-user (PCIe) IO qpair with delay_cmd_submit, as perf opens them */
static struct spdk_nvme_qpair *
ut_qpair(struct nvme_pcie_qpair *pq, struct spdk_nvme_ctrlr *ctrlr, uint16_t id,
	 struct spdk_nvme_transport_poll_group *tg)
{
	memset(pq, 0, sizeof(*pq));
	pq->qpair.ctrlr = ctrlr;
	pq->qpair.id = id;
	pq->qpair.poll_group = tg;
	pq->flags.delay_cmd_submit = 1;
	STAILQ_INIT(&pq->qpair.free_req);
	STAILQ_INIT(&pq->qpair.queued_req);
	return &pq->qpair;
}

/* the connect with the engine running (the attach probe waits for its answer) */
static int
ut_connect(struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_qpair *qp)
{
	uint32_t us = g_nvme_iau2_detach_us;
	int rc;

	g_nvme_iau2_detach_us = 100000000;	/* ut ticks: one per wait loop turn */
	ut_eng_start();
	rc = g_ut_ops.ctrlr_connect_qpair(ctrlr, qp);
	ut_eng_stop();
	g_nvme_iau2_detach_us = us;
	return rc;
}

static int
ut_destroy(struct spdk_nvme_transport_poll_group *tg)
{
	uint32_t us = g_nvme_iau2_detach_us;
	int rc;

	g_nvme_iau2_detach_us = 100000000;
	ut_eng_start();
	rc = g_ut_ops.poll_group_destroy(tg);
	ut_eng_stop();
	g_nvme_iau2_detach_us = us;
	return rc;
}

static int64_t
ut_poll(struct spdk_nvme_transport_poll_group *tg, uint32_t cpq)
{
	return g_ut_ops.poll_group_process_completions(tg, cpq, NULL);
}

/* the four admin commands of drive d (window queues 2d, 2d + 1) from g_ut_admin[first], qids qid0, qid0 + 1 */
static void
ut_check_drive_cmds(uint32_t first, uint32_t d, uint16_t qid0)
{
	uint32_t i, q;
	const struct spdk_nvme_cmd *cq, *sq;

	for (i = 0; i < IAU2_QUEUES_PER_DRIVE; i++) {
		q = d * IAU2_QUEUES_PER_DRIVE + i;
		cq = &g_ut_admin[first + 2 * i];
		sq = &g_ut_admin[first + 2 * i + 1];
		CU_ASSERT(cq->opc == SPDK_NVME_OPC_CREATE_IO_CQ);
		CU_ASSERT(cq->cdw10_bits.create_io_q.qid == qid0 + i);
		CU_ASSERT(cq->cdw10_bits.create_io_q.qsize == IAU2_QUEUE_POSITIONS - 1);
		CU_ASSERT(cq->cdw11_bits.create_io_cq.pc == 1);
		CU_ASSERT(cq->cdw11_bits.create_io_cq.ien == 0);
		CU_ASSERT(cq->cdw11_bits.create_io_cq.iv == 0);
		CU_ASSERT(cq->dptr.prp.prp1 == IAU2_CQ_ADDR(q, 0));
		CU_ASSERT(sq->opc == SPDK_NVME_OPC_CREATE_IO_SQ);
		CU_ASSERT(sq->cdw10_bits.create_io_q.qid == qid0 + i);
		CU_ASSERT(sq->cdw10_bits.create_io_q.qsize == IAU2_QUEUE_POSITIONS - 1);
		CU_ASSERT(sq->cdw11_bits.create_io_sq.pc == 1);
		CU_ASSERT(sq->cdw11_bits.create_io_sq.cqid == qid0 + i);	/* the SQ on its own window queue's CQ */
		CU_ASSERT(sq->dptr.prp.prp1 == IAU2_SQ_ADDR(q, 0));
		CU_ASSERT(sq->nsid == 0 && cq->nsid == 0);
	}
}

/* block `core` of page: registered with att's rings, REGISTERED stored once after every field, then the probe's
 * doorbell 2 (recorded writes); the probe answered (one line consumed, one fetched) */
static void
ut_check_block(uint8_t *page, uint32_t core, const struct nvme_iau2_att *a)
{
	uint32_t i, base = core * IAU2_REG_STRIDE, nreg = 0, seen = 0;
	static const uint32_t fields[] = { IAU2_REG_DESC_ADDR, IAU2_REG_REC_ADDR, IAU2_REG_DESC_LINES,
					   IAU2_REG_REC_LINES, IAU2_REG_CORE_ID, IAU2_REG_DOORBELL
					 };

	SPDK_CU_ASSERT_FATAL(a->desc != NULL && a->rec != NULL);
	CU_ASSERT(a->core == core);
	CU_ASSERT(((uintptr_t)a->desc & 63) == 0 && ((uintptr_t)a->rec & 63) == 0);
	CU_ASSERT(*ut_reg64(page, core, IAU2_REG_DESC_ADDR) == (uint64_t)(uintptr_t)a->desc);
	CU_ASSERT(*ut_reg64(page, core, IAU2_REG_REC_ADDR) == (uint64_t)(uintptr_t)a->rec);
	CU_ASSERT(ut_reg32(page, core, IAU2_REG_DESC_LINES) == IAU2_DESC_LINES);
	CU_ASSERT(ut_reg32(page, core, IAU2_REG_REC_LINES) == IAU2_REC_LINES);
	CU_ASSERT(ut_reg32(page, core, IAU2_REG_CORE_ID) == core);
	CU_ASSERT(*ut_reg64(page, core, IAU2_REG_DOORBELL) == 2);	/* the probe's line */
	CU_ASSERT(*ut_reg64(page, core, IAU2_REG_REGISTERED) != 0);
	CU_ASSERT(a->pos == 2 && a->rung == 2 && a->fetched == 1 && a->rhead == 1 && a->inflight == 0);
	if (!UT_REC) {
		return;
	}
	CU_ASSERT(g_ut_nwr >= 8);
	for (i = 0; i < g_ut_nwr; i++) {
		CU_ASSERT(g_ut_wr[i] >= base && g_ut_wr[i] < base + IAU2_REG_STRIDE);	/* only its own block */
		nreg += g_ut_wr[i] == base + IAU2_REG_REGISTERED;
	}
	CU_ASSERT(nreg == 1);
	CU_ASSERT(g_ut_nwr >= 2 && g_ut_wr[g_ut_nwr - 2] == base + IAU2_REG_REGISTERED);
	CU_ASSERT(g_ut_nwr >= 1 && g_ut_wr[g_ut_nwr - 1] == base + IAU2_REG_DOORBELL);	/* the probe, last */
	for (i = 0; i + 2 < g_ut_nwr; i++) {
		uint32_t f;

		for (f = 0; f < SPDK_COUNTOF(fields); f++) {
			seen |= (g_ut_wr[i] == base + fields[f]) << f;
		}
	}
	CU_ASSERT(seen == (1u << SPDK_COUNTOF(fields)) - 1);	/* every field (doorbell 0 included) before it */
}

/* ---- tests: selection */
static void
test_iau2_cfg_check(void)
{
	char err[256];
	struct nvme_iau_cfg c = { .iau2 = 1 };
	static const char *knobs[] = { "SPDK_UNCORE_MODE_C", "SPDK_UNCORE_MODE_D", "SPDK_UNCORE_MODE_E",
				       "SPDK_IAU_ENGINE", "SPDK_PERF_WORKER_GROUP"
				     };
	uint32_t i;

	for (i = 0; i < SPDK_COUNTOF(knobs); i++) {
		unsetenv(knobs[i]);
	}
	err[0] = '\0';
	CU_ASSERT(nvme_iau2_cfg_check(&c, err, sizeof(err)) == -EINVAL);	/* no worker group */
	CU_ASSERT(strstr(err, "SPDK_PERF_WORKER_GROUP=1") != NULL);
	setenv("SPDK_PERF_WORKER_GROUP", "0", 1);
	CU_ASSERT(nvme_iau2_cfg_check(&c, err, sizeof(err)) == -EINVAL);
	setenv("SPDK_PERF_WORKER_GROUP", "1", 1);
	CU_ASSERT(nvme_iau2_cfg_check(&c, err, sizeof(err)) == 0);
	for (i = 0; i + 1 < SPDK_COUNTOF(knobs); i++) {	/* each old switch is refused */
		err[0] = '\0';
		setenv(knobs[i], "1", 1);
		CU_ASSERT(nvme_iau2_cfg_check(&c, err, sizeof(err)) == -EINVAL);
		CU_ASSERT(strstr(err, knobs[i]) != NULL);
		setenv(knobs[i], "0", 1);	/* an env column of 0 is no switch */
		CU_ASSERT(nvme_iau2_cfg_check(&c, err, sizeof(err)) == 0);
		unsetenv(knobs[i]);
	}
	/* the old IAU host interfaces, as nvme_iau_cfg_load() parsed them (no environment read again) */
	setenv("SPDK_IAU_TILE", "1", 1);
	CU_ASSERT(nvme_iau2_cfg_check(&c, err, sizeof(err)) == 0);
	unsetenv("SPDK_IAU_TILE");
	c.tile = 1;
	err[0] = '\0';
	CU_ASSERT(nvme_iau2_cfg_check(&c, err, sizeof(err)) == -EINVAL && strstr(err, "SPDK_IAU_TILE") != NULL);
	c.tile = 0;
	c.s2 = 1;
	err[0] = '\0';
	CU_ASSERT(nvme_iau2_cfg_check(&c, err, sizeof(err)) == -EINVAL && strstr(err, "SPDK_IAU_S2") != NULL);
	unsetenv("SPDK_PERF_WORKER_GROUP");
}

static void
test_iau2_override_ops(void)
{
	struct spdk_nvme_transport_ops before, after;
	struct spdk_nvme_qpair q;

	ut_reset();
	CU_ASSERT(g_iau2_stock.ctrlr_connect_qpair == ut_stock_connect);
	CU_ASSERT(g_iau2_stock.poll_group_destroy == nvme_pcie_poll_group_destroy);
	CU_ASSERT(g_iau2_stock.poll_group_process_completions == nvme_pcie_poll_group_process_completions);
	CU_ASSERT(g_ut_ops.ctrlr_connect_qpair != ut_stock_connect);
	CU_ASSERT(g_ut_ops.poll_group_create != nvme_pcie_poll_group_create);
	CU_ASSERT(g_ut_ops.poll_group_process_completions != nvme_pcie_poll_group_process_completions);
	CU_ASSERT(g_ut_ops.poll_group_destroy != nvme_pcie_poll_group_destroy);
	/* the request path (Task 12) and its SGE limit: one IAU2 list, which the stock fallback's list page also holds */
	CU_ASSERT(g_iau2_stock.qpair_submit_request == ut_stock_submit && g_ut_ops.qpair_submit_request != ut_stock_submit);
	CU_ASSERT(g_ut_ops.ctrlr_get_max_sges(&g_ut_ctrlr[0]) == NVME_MAX_SGL_DESCRIPTORS);
	/* the disconnect (Task 12c: a reset's start, a failure, an IO qpair's teardown) */
	CU_ASSERT(g_iau2_stock.ctrlr_disconnect_qpair == ut_stock_disconnect &&
		  g_ut_ops.ctrlr_disconnect_qpair != ut_stock_disconnect);
	/* the removal from a group (Task 12c re-review: it drains) */
	CU_ASSERT(g_iau2_stock.poll_group_remove == nvme_pcie_poll_group_remove &&
		  g_ut_ops.poll_group_remove != nvme_pcie_poll_group_remove);
	/* nothing else replaced */
	before = g_iau2_stock;
	after = g_ut_ops;
	before.ctrlr_connect_qpair = after.ctrlr_connect_qpair = NULL;
	before.poll_group_create = after.poll_group_create = NULL;
	before.poll_group_process_completions = after.poll_group_process_completions = NULL;
	before.poll_group_destroy = after.poll_group_destroy = NULL;
	before.qpair_submit_request = after.qpair_submit_request = NULL;
	before.ctrlr_get_max_sges = after.ctrlr_get_max_sges = NULL;
	before.ctrlr_disconnect_qpair = after.ctrlr_disconnect_qpair = NULL;
	before.poll_group_remove = after.poll_group_remove = NULL;
	CU_ASSERT(memcmp(&before, &after, sizeof(before)) == 0);
	/* the entries' one testb ($0x90) and nvme_iau_hook_rw()'s testb ($0x80) of byte 12 */
	memset(&q, 0, sizeof(q));
	q.iau2 = 1;
	CU_ASSERT(((const uint8_t *)&q)[12] == 0x80);
	memset(&q, 0, sizeof(q));
	q.iau_fast = 1;
	CU_ASSERT(((const uint8_t *)&q)[12] == 0x10);
}

/* SPDK_IAU2 unset: the ops table and the vfio-user construct path are unchanged */
static void
test_iau2_unset(void)
{
	struct spdk_nvme_transport_ops ops, ref;

	ut_reset();
	g_nvme_iau_cfg.iau2 = 0;
	memset(&ops, 0x5A, sizeof(ops));
	ref = ops;
	nvme_iau2_select_ops(&ops);
	CU_ASSERT(memcmp(&ops, &ref, sizeof(ops)) == 0);
	CU_ASSERT(nvme_iau2_ctrlr_add(&g_ut_ctrlr[0], (struct vfio_device *)g_ut_page[0]) == 0);
	CU_ASSERT(g_ut_bar_calls == 0 && g_iau2_ndrives == 0);	/* no BAR0 0x6000 map, no drive */
	nvme_iau2_ctrlr_remove(&g_ut_ctrlr[0]);
	/* set: the page is mapped and the controller is drive 0; an unmappable page fails the construct */
	g_nvme_iau_cfg.iau2 = 1;
	CU_ASSERT(nvme_iau2_ctrlr_add(&g_ut_ctrlr[0], (struct vfio_device *)g_ut_page[0]) == 0);
	CU_ASSERT(g_ut_bar_calls == 1 && g_iau2_ndrives == 1 && g_iau2_drive[0].page == g_ut_page[0]);
	CU_ASSERT(nvme_iau2_ctrlr_add(&g_ut_ctrlr[1], NULL) == -ENXIO);
	CU_ASSERT(g_ut_bar_calls == 2 && g_iau2_ndrives == 1);
}

static void
test_iau2_ctrlr_add(void)
{
	static struct spdk_nvme_ctrlr many[NVME_IAU2_DRIVES + 1];
	uint32_t i;

	ut_reset();
	CU_ASSERT(nvme_iau2_ctrlr_add(&g_ut_ctrlr[0], NULL) == -ENXIO);	/* no IAU2 page: no drive */
	CU_ASSERT(g_iau2_ndrives == 0);
	for (i = 0; i < NVME_IAU2_DRIVES; i++) {
		CU_ASSERT(nvme_iau2_ctrlr_add(&many[i], (struct vfio_device *)g_ut_page[0]) == 0);
	}
	CU_ASSERT(nvme_iau2_ctrlr_add(&many[NVME_IAU2_DRIVES], (struct vfio_device *)g_ut_page[0]) == -ENOSPC);
	nvme_iau2_ctrlr_remove(&many[3]);	/* its number is not handed out again */
	CU_ASSERT(nvme_iau2_ctrlr_add(&many[NVME_IAU2_DRIVES], (struct vfio_device *)g_ut_page[0]) == -ENOSPC);
	CU_ASSERT(g_iau2_drive[3].ctrlr == NULL && g_iau2_drive[4].ctrlr == &many[4]);
}

/* ---- tests: attach */
static void
test_iau2_attach(void)
{
	struct spdk_nvme_transport_poll_group *tg0, *tg1;
	struct nvme_pcie_qpair pa, pb, pc, pd, pn;
	struct spdk_nvme_qpair *qa, *qb, *qc, *qd, *qn;
	struct nvme_iau2_att *a0, *a1;

	ut_reset();
	ut_add_drives();
	tg0 = ut_group();
	tg1 = ut_group();
	a0 = ut_att(tg0);
	a1 = ut_att(tg1);
	CU_ASSERT(a0->desc == NULL && ((uintptr_t)a0 & 63) == 0);

	/* no poll group: refused, nothing sent */
	qn = ut_qpair(&pn, &g_ut_ctrlr[0], 1, NULL);
	CU_ASSERT(g_ut_ops.ctrlr_connect_qpair(&g_ut_ctrlr[0], qn) == -EINVAL);
	CU_ASSERT(g_ut_nadmin == 0 && g_ut_stock_connects == 0 && qn->iau_kind == NVME_IAU_KIND_NONE && !qn->iau2);

	/* the admin qpair: the stock connect only */
	qn = ut_qpair(&pn, &g_ut_ctrlr[0], 0, NULL);
	CU_ASSERT(g_ut_ops.ctrlr_connect_qpair(&g_ut_ctrlr[0], qn) == 0);
	CU_ASSERT(g_ut_nadmin == 0 && g_ut_stock_connects == 1 && qn->iau_kind == NVME_IAU_KIND_NONE && !qn->iau2);

	/* group 0, controller 0: drive 0's window queues 0 and 1, its namespace marked, then core 0 registered on
	 * controller 0's page and probed */
	qa = ut_qpair(&pa, &g_ut_ctrlr[0], 1, tg0);
	ut_rec_begin(g_ut_page[0]);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qa) == 0);
	ut_rec_end();
	CU_ASSERT(g_ut_nadmin == 4);
	ut_check_drive_cmds(0, 0, 10);
	ut_check_block(g_ut_page[0], 0, a0);
	CU_ASSERT(qa->iau_kind == NVME_IAU_KIND_IAU2 && qa->iau2 && !qa->iau_fast && g_ut_stock_connects == 2);
	CU_ASSERT(a0->drives == 1 && !a0->detaching && a0->stock && !a0->db_now);
	CU_ASSERT(g_ut_ns[0].iau2_drive1 == 1 && g_ut_ns[1].iau2_drive1 == 0);
	CU_ASSERT(a0->st.lines == 1 && a0->st.records == 0 && a0->st.doorbells == 0);

	/* a second qpair of the same controller and group: no admin command, no store into the page */
	qb = ut_qpair(&pb, &g_ut_ctrlr[0], 2, tg0);
	ut_rec_begin(g_ut_page[0]);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qb) == 0);
	ut_rec_end();
	CU_ASSERT(g_ut_nadmin == 4 && g_ut_nwr == 0 && qb->iau_kind == NVME_IAU_KIND_IAU2 && qb->iau2);

	/* group 0, controller 1: drive 1's window queues 2 and 3; the core stays registered where it was */
	qc = ut_qpair(&pc, &g_ut_ctrlr[1], 1, tg0);
	ut_rec_begin(g_ut_page[1]);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[1], qc) == 0);
	ut_rec_end();
	CU_ASSERT(g_ut_nadmin == 8 && g_ut_nwr == 0);
	ut_check_drive_cmds(4, 1, 12);
	CU_ASSERT(a0->drives == 3 && a0->core == 0 && g_ut_ns[1].iau2_drive1 == 2);

	/* group 1 (another core), controller 1: its drive exists; core 1 registered on controller 1's page */
	qd = ut_qpair(&pd, &g_ut_ctrlr[1], 2, tg1);
	ut_rec_begin(g_ut_page[1]);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[1], qd) == 0);
	ut_rec_end();
	CU_ASSERT(g_ut_nadmin == 8);
	ut_check_block(g_ut_page[1], 1, a1);
	CU_ASSERT(a1->drives == 2 && a1->desc != a0->desc && a1->rec != a0->rec);
	CU_ASSERT(*ut_reg64(g_ut_page[1], 0, IAU2_REG_REGISTERED) == 0);	/* block 0 of page 1 untouched */
	CU_ASSERT(g_ut_eng_errs == 0);

	/* teardown: the engine answers the DETACH */
	CU_ASSERT(ut_destroy(tg0) == 0);
	CU_ASSERT(ut_destroy(tg1) == 0);
	CU_ASSERT(g_iau2_cores == 0 && g_ut_eng_errs == 0);
}

static void
test_iau2_attach_fail(void)
{
	struct spdk_nvme_transport_poll_group *tg;
	struct nvme_pcie_qpair pa;
	struct spdk_nvme_qpair *qa;
	struct nvme_iau2_att *a;

	/* a failing Create I/O CQ: the connect fails, no registration, no stock connect */
	ut_reset();
	ut_add_drives();
	tg = ut_group();
	qa = ut_qpair(&pa, &g_ut_ctrlr[0], 1, tg);
	MOCK_SET(nvme_wait_for_adminq_completion, -EIO);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qa) == -EIO);
	MOCK_SET(nvme_wait_for_adminq_completion, 0);	/* a DEFINE_STUB returns its value even when cleared */
	CU_ASSERT(g_ut_nadmin == 1 && g_ut_stock_connects == 0 && qa->iau_kind == NVME_IAU_KIND_NONE && !qa->iau2);
	CU_ASSERT(*ut_reg64(g_ut_page[0], 0, IAU2_REG_REGISTERED) == 0 && ut_att(tg)->desc == NULL);
	CU_ASSERT(g_ut_ops.poll_group_destroy(tg) == 0);	/* nothing attached: nothing to detach */

	/* a controller this process never added (not a drive) */
	ut_reset();
	tg = ut_group();
	qa = ut_qpair(&pa, &g_ut_ctrlr[1], 1, tg);
	CU_ASSERT(g_ut_ops.ctrlr_connect_qpair(&g_ut_ctrlr[1], qa) == -ENODEV);
	CU_ASSERT(g_ut_nadmin == 0 && g_ut_stock_connects == 0);
	CU_ASSERT(g_ut_ops.poll_group_destroy(tg) == 0);

	/* block 0 in use (REGISTERED set): refused, block untouched, the rings not kept */
	ut_reset();
	ut_add_drives();
	*ut_reg64(g_ut_page[0], 0, IAU2_REG_REGISTERED) = 7;
	tg = ut_group();
	qa = ut_qpair(&pa, &g_ut_ctrlr[0], 1, tg);
	ut_rec_begin(g_ut_page[0]);
	CU_ASSERT(g_ut_ops.ctrlr_connect_qpair(&g_ut_ctrlr[0], qa) == -EBUSY);
	ut_rec_end();
	CU_ASSERT(g_ut_nwr == 0 && ut_att(tg)->desc == NULL && g_iau2_cores == 0 && g_ut_stock_connects == 0);
	CU_ASSERT(g_ut_ops.poll_group_destroy(tg) == 0);

	/* the rings cannot be allocated */
	ut_reset();
	ut_add_drives();
	tg = ut_group();
	qa = ut_qpair(&pa, &g_ut_ctrlr[0], 1, tg);
	MOCK_SET(spdk_zmalloc, NULL);
	CU_ASSERT(g_ut_ops.ctrlr_connect_qpair(&g_ut_ctrlr[0], qa) == -ENOMEM);
	MOCK_CLEAR(spdk_zmalloc);
	CU_ASSERT(*ut_reg64(g_ut_page[0], 0, IAU2_REG_REGISTERED) == 0 && ut_att(tg)->desc == NULL);
	CU_ASSERT(g_ut_ops.poll_group_destroy(tg) == 0);

	/* the target refuses the block (core id beyond its cores, rings not mappable): no FETCHED answer, the connect
	 * fails, no IO can be written to that core; the block stays set (the target's state is unknown) and its core
	 * id taken, a later connect tries the next one */
	ut_reset();
	ut_add_drives();
	tg = ut_group();
	a = ut_att(tg);
	qa = ut_qpair(&pa, &g_ut_ctrlr[0], 1, tg);
	g_ut_refuse = true;
	/* no engine thread during the wait (it might never be scheduled in it): the wait times out, then the engine scans
	 * the block and refuses it */
	CU_ASSERT(g_ut_ops.ctrlr_connect_qpair(&g_ut_ctrlr[0], qa) == -ENODEV);
	ut_core_all();
	CU_ASSERT(g_ut_core[0][0].state == UT_REFUSED && *ut_reg64(g_ut_page[0], 0, IAU2_REG_REGISTERED) != 0);
	CU_ASSERT(*ut_reg64(g_ut_page[0], 0, IAU2_REG_DOORBELL) == 2);
	CU_ASSERT(a->desc == NULL && a->rec == NULL && g_iau2_cores == 1 && g_ut_stock_connects == 0);
	CU_ASSERT(!qa->iau2 && qa->iau_kind == NVME_IAU_KIND_NONE && a->drives == 0);
	g_ut_refuse = false;
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qa) == 0);	/* core 1 */
	CU_ASSERT(a->core == 1 && a->desc != NULL && qa->iau2 && g_iau2_cores == 3);
	CU_ASSERT(ut_destroy(tg) == 0);

	/* the stock connect fails after the attach: no IAU2 qpair, no drive counted (IAU2_ATTACH not printed) */
	ut_reset();
	ut_add_drives();
	tg = ut_group();
	a = ut_att(tg);
	qa = ut_qpair(&pa, &g_ut_ctrlr[0], 1, tg);
	g_ut_stock_rc = -EIO;
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qa) == -EIO);
	CU_ASSERT(g_ut_stock_connects == 1 && a->desc != NULL && a->drives == 0 && !qa->iau2 &&
		  qa->iau_kind == NVME_IAU_KIND_NONE);
	g_ut_stock_rc = 0;
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qa) == 0);
	CU_ASSERT(a->drives == 1 && qa->iau2 && g_ut_nadmin == 4);
	CU_ASSERT(ut_destroy(tg) == 0);

	/* a namespace with metadata is not served: no mark (its IOs take the stock path) */
	ut_reset();
	ut_add_drives();
	g_ut_ns[0].md_size = 8;
	tg = ut_group();
	qa = ut_qpair(&pa, &g_ut_ctrlr[0], 1, tg);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qa) == 0);
	CU_ASSERT(g_ut_ns[0].iau2_drive1 == 0 && qa->iau2);
	CU_ASSERT(ut_destroy(tg) == 0);
	CU_ASSERT(g_ut_eng_errs == 0);
}

static void
test_iau2_detach(void)
{
	struct spdk_nvme_transport_poll_group *tg;
	struct nvme_pcie_qpair pa, pm;
	struct spdk_nvme_qpair *qa, *member;
	struct nvme_iau2_att *a;
	uint64_t t0;

	ut_reset();
	ut_add_drives();
	tg = ut_group();
	a = ut_att(tg);
	qa = ut_qpair(&pa, &g_ut_ctrlr[0], 1, tg);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qa) == 0);
	SPDK_CU_ASSERT_FATAL(a->desc != NULL);

	/* a member left: -EBUSY, nothing sent */
	member = ut_qpair(&pm, &g_ut_ctrlr[0], 2, tg);
	STAILQ_INSERT_TAIL(&tg->connected_qpairs, member, poll_group_stailq);
	CU_ASSERT(g_ut_ops.poll_group_destroy(tg) == -EBUSY);
	CU_ASSERT(*ut_reg64(g_ut_page[0], 0, IAU2_REG_DOORBELL) == 2 && !a->detaching);
	STAILQ_REMOVE(&tg->connected_qpairs, member, spdk_nvme_qpair, poll_group_stailq);

	/* an IO in flight: -EBUSY, nothing sent (a DETACH would orphan it) */
	a->inflight = 1;
	CU_ASSERT(g_ut_ops.poll_group_destroy(tg) == -EBUSY);
	CU_ASSERT(*ut_reg64(g_ut_page[0], 0, IAU2_REG_DOORBELL) == 2 && !a->detaching && a->pos == 2);
	a->inflight = 0;

	/* no engine answer: DETACH and its doorbell once, the bounded wait times out, the rings are kept */
	t0 = spdk_get_ticks();
	ut_rec_begin(g_ut_page[0]);
	CU_ASSERT(g_ut_ops.poll_group_destroy(tg) == -ETIMEDOUT);
	ut_rec_end();
	CU_ASSERT(spdk_get_ticks() - t0 >= g_nvme_iau2_detach_us);	/* ut ticks are microseconds */
	CU_ASSERT(spdk_get_ticks() - t0 <= g_nvme_iau2_detach_us + 2);
	CU_ASSERT(a->detaching && a->desc != NULL && a->rec != NULL && g_iau2_cores == 1);
	CU_ASSERT((a->desc[2].w0 & 0xFF) == IAU2_OP_DETACH && a->desc[2].lba == 0 && a->desc[2].buf == 0 &&
		  a->desc[2].cb_arg == 0 && a->desc[2].w0 == IAU2_OP_DETACH);
	CU_ASSERT(a->desc[3].w0 == IAU2_OP_NONE);	/* the line's other half: an empty descriptor */
	CU_ASSERT(*ut_reg64(g_ut_page[0], 0, IAU2_REG_DOORBELL) == 4 && a->pos == 4);	/* one whole line */
	if (UT_REC) {	/* the host stores only the doorbell; REGISTERED is the engine's to clear */
		CU_ASSERT(g_ut_nwr == 1 && g_ut_wr[0] == IAU2_REG_DOORBELL);
	}

	/* a later destroy sends nothing again and waits again */
	ut_rec_begin(g_ut_page[0]);
	CU_ASSERT(g_ut_ops.poll_group_destroy(tg) == -ETIMEDOUT);
	ut_rec_end();
	CU_ASSERT(g_ut_nwr == 0 && a->pos == 4 && a->desc != NULL);

	/* the engine executed the DETACH (REGISTERED 0): the rings are freed and core 0 is free again */
	ut_answer_detach(0, 0);
	CU_ASSERT(g_ut_ops.poll_group_destroy(tg) == 0);
	CU_ASSERT(g_iau2_cores == 0);
	tg = ut_group();
	qa = ut_qpair(&pa, &g_ut_ctrlr[0], 3, tg);
	ut_rec_begin(g_ut_page[0]);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qa) == 0);
	ut_rec_end();
	ut_check_block(g_ut_page[0], 0, ut_att(tg));	/* core 0 again, its doorbell from 0 (the probe: 2) */
	CU_ASSERT(g_ut_nadmin == 4);	/* the drive's queues exist: not created again */

	/* a DETACH after a half-written line fills that line; the ring's last line wraps to position 0 */
	a = ut_att(tg);
	a->pos = 2 * IAU2_DESC_LINES - 1;
	a->fetched = IAU2_DESC_LINES - 1;
	ut_answer_detach(0, 0);
	CU_ASSERT(g_ut_ops.poll_group_destroy(tg) == 0);
	CU_ASSERT(*ut_reg64(g_ut_page[0], 0, IAU2_REG_DOORBELL) == 2 * IAU2_DESC_LINES);

	/* a full ring (every line written and not reported fetched): no DETACH overwrites a line, -EBUSY */
	tg = ut_group();
	qa = ut_qpair(&pa, &g_ut_ctrlr[0], 4, tg);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qa) == 0);
	a = ut_att(tg);
	a->pos = 2 * IAU2_DESC_LINES + 2;
	a->fetched = 1;
	CU_ASSERT(g_ut_ops.poll_group_destroy(tg) == -EBUSY);
	CU_ASSERT(*ut_reg64(g_ut_page[0], 0, IAU2_REG_DOORBELL) == 2 && !a->detaching && a->desc[2].w0 == 0);
	a->fetched = 2;	/* the engine reported a line: room for the DETACH (at position 2 again, the next lap) */
	ut_answer_detach(0, 0);
	CU_ASSERT(g_ut_ops.poll_group_destroy(tg) == 0);
	CU_ASSERT(*ut_reg64(g_ut_page[0], 0, IAU2_REG_DOORBELL) == 2 * IAU2_DESC_LINES + 4);

	/* the room math is 32-bit, as the engine's FETCHED count: across 2^32 lines */
	tg = ut_group();
	qa = ut_qpair(&pa, &g_ut_ctrlr[0], 5, tg);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qa) == 0);
	a = ut_att(tg);
	a->pos = (1ull << 33) + 2 * 10;	/* line 2^32 + 10 */
	a->fetched = (uint32_t)(10 - IAU2_DESC_LINES);	/* 256 lines out */
	CU_ASSERT(g_ut_ops.poll_group_destroy(tg) == -EBUSY);
	a->fetched = 2;	/* the engine's count wrapped past 2^32 too: 8 lines out (a 64-bit difference would refuse) */
	ut_answer_detach(0, 0);
	CU_ASSERT(g_ut_ops.poll_group_destroy(tg) == 0);
	CU_ASSERT(*ut_reg64(g_ut_page[0], 0, IAU2_REG_DOORBELL) == (1ull << 33) + 22);
}

/* ---- tests: submit and poll */
static uint32_t g_ut_cb_hits[3];
static void *g_ut_cb_last_arg;
static struct spdk_nvme_cpl g_ut_cb_last_cpl;

static void
ut_cb_n(uint32_t which, void *arg, const struct spdk_nvme_cpl *cpl)
{
	g_ut_cb_hits[which]++;
	g_ut_cb_last_arg = arg;
	g_ut_cb_last_cpl = *cpl;
}

static void ut_cb0(void *arg, const struct spdk_nvme_cpl *cpl) { ut_cb_n(0, arg, cpl); }
static void ut_cb1(void *arg, const struct spdk_nvme_cpl *cpl) { ut_cb_n(1, arg, cpl); }

/* a group of one core with drives 0 and 1 (qpairs pq[0], pq[1]), attached */
static struct spdk_nvme_transport_poll_group *
ut_attached(struct nvme_pcie_qpair pq[2], struct spdk_nvme_qpair *qp[2])
{
	struct spdk_nvme_transport_poll_group *tg;
	uint32_t i;

	ut_reset();
	ut_add_drives();
	tg = ut_group();
	for (i = 0; i < 2; i++) {
		qp[i] = ut_qpair(&pq[i], &g_ut_ctrlr[i], 1, tg);
		CU_ASSERT(ut_connect(&g_ut_ctrlr[i], qp[i]) == 0);
	}
	g_ut_host = ut_att(tg);
	return tg;
}

static int
ut_rw(struct spdk_nvme_qpair *qp, uint32_t i, void *buf, uint64_t lba, uint32_t n, spdk_nvme_cmd_cb cb, void *arg,
      uint32_t opc, uint32_t flags)
{
	return nvme_iau_hook_rw(&g_ut_ns[i], qp, buf, NULL, lba, n, cb, arg, opc, flags, 0, 0);
}

/* callbacks by index (the callback argument): calls and the last status */
static uint32_t g_ut_bound_calls[4096];
static uint16_t g_ut_bound_st[4096];

static void
ut_cb_bound(void *arg, const struct spdk_nvme_cpl *cpl)
{
	uintptr_t i = (uintptr_t)arg;

	if (i < SPDK_COUNTOF(g_ut_bound_calls)) {
		g_ut_bound_calls[i]++;
		g_ut_bound_st[i] = cpl->status_raw;
	}
}

/* ---- tests: the request path (Task 12): what the stock layer hands the transport (nvme_qpair_submit_request()) */
static struct nvme_request g_ut_req[2048];

/* request i as nvme_allocate_request() and a stock entry build it (nvme_ns_cmd.c, nvme_ctrlr_cmd.c) */
static struct nvme_request *
ut_req(struct spdk_nvme_qpair *qp, uint32_t i, uint8_t opc, void *buf, uint32_t len, uint64_t lba, uint32_t cdw12)
{
	struct nvme_request *r = &g_ut_req[i];

	memset(r, 0, sizeof(*r));
	r->qpair = qp;
	r->cb_fn = ut_cb_bound;
	r->cb_arg = (void *)(uintptr_t)i;
	r->payload = NVME_PAYLOAD_CONTIG(buf, NULL);
	r->payload_size = len;
	r->cmd.opc = opc;
	r->cmd.nsid = 1;
	*(uint64_t *)&r->cmd.cdw10 = lba;
	r->cmd.cdw12 = cdw12;
	qp->num_outstanding_reqs++;
	return r;
}

static int
ut_sub(struct nvme_request *r)
{
	return g_ut_ops.qpair_submit_request(r->qpair, r);
}

/* a scattered payload: the SGEs, iterated from an offset like the stock callbacks */
struct ut_sgl {
	uint32_t	n, i, off;
	uint64_t	addr[300];
	uint32_t	len[300];
	uint32_t	id;	/* as a scattered IO's callback argument: ut_cb_v() books it under 1000 + id */
};

static void
ut_cb_v(void *arg, const struct spdk_nvme_cpl *cpl)
{
	ut_cb_bound((void *)(uintptr_t)(1000 + ((struct ut_sgl *)arg)->id), cpl);
}

static void
ut_reset_sgl(void *arg, uint32_t offset)
{
	struct ut_sgl *s = arg;

	for (s->i = 0; s->i < s->n && offset >= s->len[s->i]; s->i++) {
		offset -= s->len[s->i];
	}
	s->off = offset;
}

static int
ut_next_sge(void *arg, void **addr, uint32_t *len)
{
	struct ut_sgl *s = arg;

	if (s->i >= s->n) {
		return -1;
	}
	*addr = (void *)(uintptr_t)(s->addr[s->i] + s->off);
	*len = s->len[s->i] - s->off;
	s->off = 0;
	s->i++;
	return 0;
}

static struct nvme_request *
ut_req_sgl(struct spdk_nvme_qpair *qp, uint32_t i, uint8_t opc, struct ut_sgl *s, uint32_t len, uint64_t lba,
	   uint32_t cdw12)
{
	struct nvme_request *r = ut_req(qp, i, opc, NULL, len, lba, cdw12);

	r->payload = NVME_PAYLOAD_SGL(ut_reset_sgl, ut_next_sge, s, NULL);
	return r;
}

/* doorbell, the engine fetches and answers everything, the host polls: the callbacks */
static uint32_t
ut_drain(struct spdk_nvme_transport_poll_group *tg)
{
	uint32_t got = 0, t;
	int64_t r;

	for (t = 0; t < 1000; t++) {
		got += (uint32_t)ut_poll(tg, 0);	/* the doorbell; also what a pass budget left */
		ut_core_fetch(0, 0, IAU2_DESC_LINES);
		while (ut_core_line(0, 0, 4, true) == 1) {
		}
		r = ut_poll(tg, 0);
		got += (uint32_t)r;
		if (r == 0 && g_ut_qh == g_ut_qt) {
			break;
		}
	}
	return got;
}

/* until the host holds no descriptor (answers, BUSY ones) and the engine fetched and reported every line */
static void
ut_flush(struct spdk_nvme_transport_poll_group *tg)
{
	struct nvme_iau2_att *a = ut_att(tg);
	uint32_t t;

	for (t = 0; t < 1000 && (a->rq.n != 0 || a->wq.n != 0 || a->pos != a->rung ||
				 a->fetched != (uint32_t)(a->pos >> 1) || g_ut_qh != g_ut_qt); t++) {
		ut_poll(tg, 0);
		ut_core_fetch(0, 0, IAU2_DESC_LINES);
		while (ut_core_line(0, 0, 4, true) == 1) {
		}
		ut_poll(tg, 0);
	}
	CU_ASSERT(a->rq.n == 0 && a->wq.n == 0 && a->fetched == (uint32_t)(a->pos >> 1));
}

/* the hook: iau2 to nvme_iau2_rw(), iau_fast to nvme_iau_fast_rw(); descriptor fields; a record line back */
static void
test_iau2_submit_poll(void)
{
	struct nvme_pcie_qpair pq[2], pf;
	struct spdk_nvme_qpair *qp[2], *qf;
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct iau2_desc *d;
	struct iau2_rec *l;
	uint64_t db0;

	/* not an IAU2 qpair: the old fast path */
	qf = ut_qpair(&pf, &g_ut_ctrlr[0], 9, tg);
	qf->iau_fast = 1;
	CU_ASSERT(ut_rw(qf, 0, (void *)0x1000, 5, 1, ut_cb0, NULL, SPDK_NVME_OPC_READ, 0) == 77);
	CU_ASSERT(g_ut_fast_calls == 1 && a->pos == 2);

	/* a read on drive 1 and a FUA write on drive 0: four stores each, no doorbell yet (delay_cmd_submit) */
	db0 = *ut_reg64(g_ut_page[0], 0, IAU2_REG_DOORBELL);
	CU_ASSERT(ut_rw(qp[1], 1, (void *)0x2000, 0x123456789ull, 8, ut_cb0, (void *)0xA1, SPDK_NVME_OPC_READ, 0) == 0);
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x3000, 7, 256, ut_cb1, (void *)0xB2, SPDK_NVME_OPC_WRITE,
			SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS | SPDK_NVME_IO_FLAGS_LIMITED_RETRY) == 0);
	CU_ASSERT(g_ut_fast_calls == 1 && g_ut_contig_calls == 0);
	CU_ASSERT(a->pos == 4 && a->inflight == 2 && a->st.submitted == 2 && a->ncb == 2);
	CU_ASSERT(*ut_reg64(g_ut_page[0], 0, IAU2_REG_DOORBELL) == db0);
	d = &a->desc[2];
	CU_ASSERT(d[0].w0 == iau2_host_w0(IAU2_OP_READ, 0, 1, 8, 0, 0) &&
		  d[1].w0 == iau2_host_w0(IAU2_OP_WRITE, IAU2_F_FUA | IAU2_F_LIMITED_RETRY, 0, 256, 1, 0));
	CU_ASSERT(d[0].w0 == (IAU2_OP_READ | 1ull << 16 | 7ull << 24 | 0ull << 40) && d[0].lba == 0x123456789ull &&
		  d[0].buf == 0x2000 && d[0].cb_arg == 0xA1);
	CU_ASSERT(d[1].w0 == (IAU2_OP_WRITE | (uint64_t)(IAU2_F_FUA | IAU2_F_LIMITED_RETRY) << 8 | 0ull << 16 |
			      255ull << 24 | 1ull << 40) && d[1].lba == 7 && d[1].buf == 0x3000 && d[1].cb_arg == 0xB2);

	/* one more (an odd count): the poll rings once at its end, the half line padded with an empty descriptor */
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x4000, 9, 1, ut_cb0, (void *)0xC3, SPDK_NVME_OPC_READ, 0) == 0);
	a->desc[5].w0 = 0xFF;	/* stale content of the half line */
	CU_ASSERT(ut_poll(tg, 0) == 0);
	CU_ASSERT(a->pos == 6 && a->rung == 6 && a->desc[5].w0 == IAU2_OP_NONE && a->st.doorbells == 1);
	CU_ASSERT(*ut_reg64(g_ut_page[0], 0, IAU2_REG_DOORBELL) == 6);
	CU_ASSERT(ut_poll(tg, 0) == 0 && a->st.doorbells == 1);	/* nothing new: no doorbell */

	/* the engine fetches both lines; one line: FETCHED, the read's record, the FUA write's exception (ABORTED: final) */
	ut_core_fetch(0, 0, 8);
	CU_ASSERT(g_ut_core[0][0].fetched == 3 && g_ut_eng_errs == 0);
	l = &a->rec[1 * 4];
	l[1] = (struct iau2_rec) { .cb_arg = 0xA1, .cdw0 = 0xDEAD, .status = 0, .cb_idx = 0, .flags = IAU2_RF_VALID };
	l[2] = (struct iau2_rec) { .cb_arg = 0xB2, .cdw0 = 3, .status = UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 1),
				   .cb_idx = 1, .flags = IAU2_RF_VALID | IAU2_RF_EXC
				 };
	((struct iau2_exc *)&l[3])->kind = IAU2_X_ABORTED;
	l[0] = (struct iau2_rec) { .cdw0 = 3, .flags = IAU2_RF_VALID | IAU2_RF_FETCHED };
	memset(g_ut_cb_hits, 0, sizeof(g_ut_cb_hits));
	CU_ASSERT(ut_poll(tg, 0) == 2);
	CU_ASSERT(g_ut_cb_hits[0] == 1 && g_ut_cb_hits[1] == 1 && a->fetched == 3 && a->rhead == 2);
	CU_ASSERT(g_ut_cb_last_arg == (void *)0xB2 && g_ut_cb_last_cpl.cdw0 == 3 &&
		  g_ut_cb_last_cpl.status_raw == UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 1));
	CU_ASSERT(a->inflight == 1 && a->st.records == 2 && a->st.busy == 0 && a->st.exc == 1 && a->st.lines == 2);
	/* the same line again (no new lap): not present */
	CU_ASSERT(ut_poll(tg, 0) == 0 && a->rhead == 2);

	/* the last one: alone in its line */
	l = &a->rec[2 * 4];
	l[0] = (struct iau2_rec) { .cb_arg = 0xC3, .cdw0 = 1, .cb_idx = 0, .flags = IAU2_RF_VALID };
	CU_ASSERT(ut_poll(tg, 0) == 1 && g_ut_cb_last_arg == (void *)0xC3 && a->inflight == 0 && a->rhead == 3);

	/* a qpair without delay_cmd_submit: a doorbell at every submit */
	a->db_now = 1;
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x5000, 1, 1, ut_cb0, (void *)0xD4, SPDK_NVME_OPC_READ, 0) == 0);
	CU_ASSERT(a->pos == 8 && a->rung == 8 && a->st.doorbells == 2 && *ut_reg64(g_ut_page[0], 0, IAU2_REG_DOORBELL) == 8);
	a->db_now = 0;
	ut_core_fetch(0, 0, 8);
	CU_ASSERT(g_ut_eng_errs == 0);
	/* a BAD_DESC exception: final, the callback with its status */
	a->rec[3 * 4 + 1] = (struct iau2_rec) { .flags = 0 };
	((struct iau2_exc *)&a->rec[3 * 4 + 1])->kind = IAU2_X_BAD_DESC;
	a->rec[3 * 4] = (struct iau2_rec) { .cb_arg = 0xD4, .cdw0 = 9, .status = UT_ST(SPDK_NVME_SC_INVALID_FIELD, 0, 1),
					    .flags = IAU2_RF_VALID | IAU2_RF_EXC
					  };
	CU_ASSERT(ut_poll(tg, 0) == 1 && a->inflight == 0 && a->st.exc == 2 && g_ut_cb_last_arg == (void *)0xD4);
	CU_ASSERT(g_ut_cb_last_cpl.status_raw == UT_ST(SPDK_NVME_SC_INVALID_FIELD, 0, 1) && g_ut_cb_last_cpl.cdw0 == 9);
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;	/* those FETCHED counts went by hand */
	g_ut_core[0][0].widx = 4;
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

/* declined IOs go to the stock body with the same twelve arguments; nothing written. Not counted here: the stock body's
 * request reaches the request path, which counts it (declined=) only when it takes the qpair's own queue */
static void
test_iau2_decline(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	char md[8];
	uint32_t n = 0;

	a->stock = 0;
	CU_ASSERT(nvme_iau_hook_rw(&g_ut_ns[0], qp[0], (void *)0x1000, md, 3, 2, ut_cb0, (void *)0x77,
				   SPDK_NVME_OPC_WRITE, 0, 0xF0F0, 0x1357) == 0);	/* metadata */
	n++;
	CU_ASSERT(g_ut_contig_calls == n && g_ut_contig.ns == &g_ut_ns[0] && g_ut_contig.qpair == qp[0] &&
		  g_ut_contig.buffer == (void *)0x1000 && g_ut_contig.md == md && g_ut_contig.lba == 3 &&
		  g_ut_contig.lba_count == 2 && g_ut_contig.cb_fn == ut_cb0 && g_ut_contig.cb_arg == (void *)0x77 &&
		  g_ut_contig.opc == SPDK_NVME_OPC_WRITE && g_ut_contig.io_flags == 0 &&
		  g_ut_contig.apptag_mask == 0xF0F0 && g_ut_contig.apptag == 0x1357);
	CU_ASSERT(a->stock == 1);	/* the stock pass runs at the next poll */
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x1000, 3, 2, ut_cb0, NULL, SPDK_NVME_OPC_READ,
			SPDK_NVME_IO_FLAGS_PRCHK_GUARD) == 0);	/* a flag the descriptor has not */
	n++;
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x1000, 3, 257, ut_cb0, NULL, SPDK_NVME_OPC_READ, 0) == 0);	/* too long */
	n++;
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x1000, 3, 0, ut_cb0, NULL, SPDK_NVME_OPC_READ, 0) == 0);	/* no block */
	n++;
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x1002, 3, 1, ut_cb0, NULL, SPDK_NVME_OPC_READ, 0) == 0);	/* unaligned */
	n++;
	g_ut_ns[1].iau2_drive1 = 0;	/* not the drive's namespace */
	CU_ASSERT(ut_rw(qp[1], 1, (void *)0x1000, 3, 1, ut_cb0, NULL, SPDK_NVME_OPC_READ, 0) == 0);
	n++;
	CU_ASSERT(g_ut_contig_calls == n && a->st.declined == 0 && a->pos == 2 && a->inflight == 0 &&
		  a->st.submitted == 0);
	/* the stock pass: once all connected qpairs are idle, back to every NVME_IAU2_SWEEP polls */
	CU_ASSERT(ut_poll(tg, 0) == 0 && a->stock == 0 && a->sweep == 0);
	CU_ASSERT(ut_destroy(tg) == 0);
}

/* the callback table: 256 distinct callbacks (NULL among them) on the IAU2 path, the 257th to the stock path */
static uint32_t g_ut_cbx[IAU2_CB_TABLE + 1];
#define UT_CBX(n) static void ut_cbx##n(void *arg, const struct spdk_nvme_cpl *cpl) { g_ut_cbx[0x##n]++; }
#define UT_CBX16(h) UT_CBX(h##0) UT_CBX(h##1) UT_CBX(h##2) UT_CBX(h##3) UT_CBX(h##4) UT_CBX(h##5) UT_CBX(h##6) \
	UT_CBX(h##7) UT_CBX(h##8) UT_CBX(h##9) UT_CBX(h##a) UT_CBX(h##b) UT_CBX(h##c) UT_CBX(h##d) UT_CBX(h##e) \
	UT_CBX(h##f)
UT_CBX16(0) UT_CBX16(1) UT_CBX16(2) UT_CBX16(3) UT_CBX16(4) UT_CBX16(5) UT_CBX16(6) UT_CBX16(7)
UT_CBX16(8) UT_CBX16(9) UT_CBX16(a) UT_CBX16(b) UT_CBX16(c) UT_CBX16(d) UT_CBX16(e) UT_CBX16(f) UT_CBX(100)
#define UT_CBXA(n) ut_cbx##n,
#define UT_CBXA16(h) UT_CBXA(h##0) UT_CBXA(h##1) UT_CBXA(h##2) UT_CBXA(h##3) UT_CBXA(h##4) UT_CBXA(h##5) \
	UT_CBXA(h##6) UT_CBXA(h##7) UT_CBXA(h##8) UT_CBXA(h##9) UT_CBXA(h##a) UT_CBXA(h##b) UT_CBXA(h##c) \
	UT_CBXA(h##d) UT_CBXA(h##e) UT_CBXA(h##f)
static spdk_nvme_cmd_cb g_ut_cbxs[] = { UT_CBXA16(0) UT_CBXA16(1) UT_CBXA16(2) UT_CBXA16(3) UT_CBXA16(4)
					UT_CBXA16(5) UT_CBXA16(6) UT_CBXA16(7) UT_CBXA16(8) UT_CBXA16(9)
					UT_CBXA16(a) UT_CBXA16(b) UT_CBXA16(c) UT_CBXA16(d) UT_CBXA16(e)
					UT_CBXA16(f) UT_CBXA(100)
				      };

static void
test_iau2_cb_table(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	uint32_t i, n;
	int64_t got = 0;

	SPDK_CU_ASSERT_FATAL(SPDK_COUNTOF(g_ut_cbxs) == IAU2_CB_TABLE + 1);
	memset(g_ut_cbx, 0, sizeof(g_ut_cbx));
	g_ut_cbxs[17] = NULL;	/* a NULL callback is one of them (its records call nothing) */
	for (i = 0; i <= IAU2_CB_TABLE; i++) {
		CU_ASSERT(ut_rw(qp[0], 0, (void *)0x1000, i, 1, g_ut_cbxs[i], (void *)(uintptr_t)i,
				SPDK_NVME_OPC_READ, 0) == 0);
	}
	/* the 257th to the stock body: its request needs only the request path's index, so it is no fallback yet */
	CU_ASSERT(a->ncb == IAU2_CB_TABLE && a->st.cb_fallback == 0 && a->st.submitted == IAU2_CB_TABLE);
	CU_ASSERT(g_ut_contig_calls == 1 && g_ut_contig.cb_fn == g_ut_cbxs[IAU2_CB_TABLE] &&
		  g_ut_contig.cb_arg == (void *)(uintptr_t)IAU2_CB_TABLE);
	/* the full table has no index for the request path's callback: the request takes the stock queue */
	CU_ASSERT(ut_sub(ut_req(qp[0], 0, SPDK_NVME_OPC_FLUSH, NULL, 0, 0, 0)) == 0);
	CU_ASSERT(g_ut_stock_submits == 1 && a->st.cb_fallback == 1 && a->st.declined == 0 && a->stock == 1);
	/* a callback already in the table, after others: found again (no new index) */
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x1000, 0, 1, g_ut_cbxs[5], (void *)5, SPDK_NVME_OPC_READ, 0) == 0);
	CU_ASSERT(a->ncb == IAU2_CB_TABLE && a->last_idx == 5 && a->st.submitted == IAU2_CB_TABLE + 1);
	/* the records, one per line as an engine echoes them: each IO's own index back (0..255, then 5) */
	for (i = 2; i < a->pos; i++) {
		struct iau2_desc *d = &a->desc[i % (2 * IAU2_DESC_LINES)];
		struct iau2_rec *l = &a->rec[(size_t)(a->rhead + (i - 2)) % IAU2_REC_LINES * 4];

		CU_ASSERT((d->w0 >> 40 & 0xFF) == (i - 2 == IAU2_CB_TABLE ? 5 : i - 2));
		l->cb_arg = d->cb_arg;
		l->cb_idx = (uint8_t)(d->w0 >> 40);
		__atomic_store_n(&l->flags, IAU2_RF_VALID, __ATOMIC_RELEASE);
	}
	n = (uint32_t)(a->pos - 2);
	while (got < n) {
		int64_t r = ut_poll(tg, 0);

		SPDK_CU_ASSERT_FATAL(r > 0);
		got += r;
	}
	for (i = 0; i < IAU2_CB_TABLE; i++) {
		CU_ASSERT(g_ut_cbx[i] == (i == 17 ? 0 : i == 5 ? 2 : 1));
	}
	CU_ASSERT(g_ut_cbx[IAU2_CB_TABLE] == 0 && a->inflight == 0);	/* the stock one is the stock path's */
	g_ut_cbxs[17] = ut_cbx11;
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;
	g_ut_core[0][0].widx = a->rhead;
	CU_ASSERT(ut_destroy(tg) == 0);
}

/* -ENOMEM at the bounds: the descriptor ring without FETCHED room, then NVME_IAU2_MAX_INFLIGHT in flight */
static void
test_iau2_enomem(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	uint32_t i, ok = 0, refills = 0;

	g_ut_io = calloc(UT_N, sizeof(*g_ut_io));
	SPDK_CU_ASSERT_FATAL(g_ut_io != NULL);
	/* the probe's line 0 reported: 256 lines free (the last on line 0's slot), 512 descriptors, then -ENOMEM */
	g_ut_no_timeout = true;
	for (i = 0; i <= 2 * IAU2_DESC_LINES; i++) {
		int rc = ut_rw(qp[ut_io_drive(i)], ut_io_drive(i), (void *)(uintptr_t)ut_io_buf(i), ut_io_lba(i),
			       ut_io_cnt(i), ut_cb0, (void *)(uintptr_t)i, ut_io_opc(i), ut_io_flags(i));

		if (rc != 0) {
			CU_ASSERT(rc == -ENOMEM);
			CU_ASSERT(a->xs.refused_free == 1);	/* the refusal counted once */
			break;
		}
		ok++;
	}
	CU_ASSERT(ok == 2 * IAU2_DESC_LINES && a->inflight == ok && a->pos == 2 + ok);
	/* the doorbell, the engine fetches it all and reports it: room again; then until the in-flight bound */
	ut_poll(tg, 0);
	ut_core_fetch(0, 0, IAU2_DESC_LINES);
	ut_core_line(0, 0, 0, true);	/* a FETCHED-only line */
	CU_ASSERT(ut_poll(tg, 0) == 0 && a->fetched == IAU2_DESC_LINES + 1 && a->st.lines == 2);
	for (i = ok; i < UT_N; i++) {
		int rc = ut_rw(qp[ut_io_drive(i)], ut_io_drive(i), (void *)(uintptr_t)ut_io_buf(i), ut_io_lba(i),
			       ut_io_cnt(i), ut_cb0, (void *)(uintptr_t)i, ut_io_opc(i), ut_io_flags(i));

		if (rc == -ENOMEM && (uint32_t)((uint32_t)(a->pos >> 1) - a->fetched) >= IAU2_DESC_LINES) {
			if (++refills > 64) {	/* 1,920 IOs need 4 refills of 512 */
				CU_FAIL("the descriptor ring never gets room");
				break;
			}
			ut_poll(tg, 0);
			ut_core_fetch(0, 0, IAU2_DESC_LINES);
			ut_core_line(0, 0, 0, true);
			ut_poll(tg, 0);
			i--;
			continue;
		}
		if (rc != 0) {
			CU_ASSERT(rc == -ENOMEM);
			break;
		}
		ok++;
	}
	/* D-040 as amended (Task 12c review): (4,096 - 256 - 2 x 64 drive command answers) / 2, not the driver's macro */
	CU_ASSERT(ok == 1856 && a->inflight == 1856 && NVME_IAU2_MAX_INFLIGHT == 1856);
	CU_ASSERT((uint32_t)((uint32_t)(a->pos >> 1) - a->fetched) < IAU2_DESC_LINES);	/* not the ring: the bound */
	CU_ASSERT(a->st.submitted == 1856 && g_ut_contig_calls == 0);
	/* the engine answers them all, every record alone in its line: the ring holds them (no overrun) */
	ut_poll(tg, 0);
	ut_core_fetch(0, 0, IAU2_DESC_LINES);
	while (g_ut_qh != g_ut_qt || g_ut_lh != g_ut_lt || g_ut_core[0][0].fetched != g_ut_core[0][0].sent) {
		if (g_ut_qh == g_ut_qt && g_ut_lh != g_ut_lt) {
			g_ut_q[g_ut_qt++ % UT_Q] = g_ut_late[g_ut_lh++ % UT_Q];
		}
		CU_ASSERT(ut_core_line(0, 0, 1, false) == 1);
		if (ut_rand() % 512 == 0) {
			ut_poll(tg, 0);
		}
	}
	CU_ASSERT(g_ut_overrun == 0 && g_ut_eng_errs == 0);
	ut_flush(tg);	/* ERROR notices end with the GIVEUP's record (Task 12b) */
	CU_ASSERT(a->inflight == 0 && a->st.lines == g_ut_core[0][0].lines);
	CU_ASSERT(ut_destroy(tg) == 0);
	free(g_ut_io);
	g_ut_io = NULL;
}

/* D-040, adversarial: the worst case the in-flight bound allows, with no host poll while the engine writes it: every
 * IO in flight a TIMEOUT notice and then its late final record, each alone in its line, plus a FETCHED-only line for
 * each descriptor line still unfetched (the ring kept full, the engine fetching one line at a time). Against literals
 * (a 4,096-line ring, 1,920 IOs), not the driver's macros: a higher bound or one without the FETCHED margin overruns. */
static uint16_t
ut_st_by_lba(const struct iau2_desc *d)
{
	return d->lba % 3 == 1 ? UT_ST(SPDK_NVME_SC_DATA_TRANSFER_ERROR, 0, 0) : 0;
}

static void
test_iau2_rec_bound(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct ut_core *k = &g_ut_core[0][0];
	uint32_t n = 0, turns, f, fetched_only = 0, i, once = 0;
	int rc = 0;

	CU_ASSERT(IAU2_REC_LINES == 4096);	/* D-040 */
	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	g_ut_echo = UT_ECHO_TIMEOUT;
	g_ut_echo_st = ut_st_by_lba;
	for (turns = 0; turns < 100000 && n < SPDK_COUNTOF(g_ut_bound_calls); turns++) {
		rc = ut_rw(qp[0], 0, (void *)0x10000, n, 1, ut_cb_bound, (void *)(uintptr_t)n, SPDK_NVME_OPC_READ, 0);
		if (rc == 0) {
			n++;
			continue;
		}
		if (rc != -ENOMEM || (uint32_t)((uint32_t)(a->pos >> 1) - a->fetched) < IAU2_DESC_LINES) {
			break;	/* room in the ring: the in-flight bound */
		}
		/* the ring is full: the engine fetches one line and reports it (a FETCHED-only line, which the host reads) */
		ut_poll(tg, 0);
		ut_core_fetch(0, 0, 1);
		CU_ASSERT(ut_core_line(0, 0, 0, true) == 1);
		CU_ASSERT(ut_poll(tg, 0) == 0);
	}
	CU_ASSERT(rc == -ENOMEM && n == 1856 && a->inflight == 1856);
	ut_poll(tg, 0);	/* the last doorbell */
	/* the engine, no host poll from here: each unfetched line (a FETCHED-only line after each), then the notices,
	 * then the late final records */
	for (;;) {
		f = k->fetched;
		ut_core_fetch(0, 0, 1);
		if (k->fetched == f) {
			break;
		}
		CU_ASSERT(ut_core_line(0, 0, 0, true) == 1);
		fetched_only++;
	}
	while (g_ut_qh != g_ut_qt) {
		CU_ASSERT(ut_core_line(0, 0, 2, false) == 1);
	}
	while (g_ut_lh != g_ut_lt) {
		g_ut_q[g_ut_qt++ % UT_Q] = g_ut_late[g_ut_lh++ % UT_Q];
		CU_ASSERT(ut_core_line(0, 0, 1, false) == 1);
	}
	CU_ASSERT(k->ios == n && fetched_only >= IAU2_DESC_LINES - 1);	/* within one line of the worst case */
	CU_ASSERT(k->widx - a->rhead == fetched_only + 2 * n && k->widx - a->rhead <= 4096);
	CU_ASSERT(g_ut_overrun == 0 && g_ut_eng_errs == 0);
	/* the host reads it all: every IO's callback once, with its final record's status */
	while (ut_poll(tg, 0) > 0) {
	}
	for (i = 0; i < n; i++) {
		once += g_ut_bound_calls[i] == 1 && g_ut_bound_st[i] == (i % 3 == 1 ? UT_ST(SPDK_NVME_SC_DATA_TRANSFER_ERROR, 0, 0) : 0);
	}
	/* the answers the ring had no room for wait, counted in flight (Task 12c) */
	CU_ASSERT(once == n && a->rq.n > 0 && a->inflight == a->rq.n && a->rhead == k->widx);
	ut_flush(tg);	/* the notices' answers (Task 12b), more than the ring holds at once */
	CU_ASSERT(g_ut_ctl[0] + g_ut_ctl[1] == n && a->xs.retries == n && a->inflight == 0);
	CU_ASSERT(ut_destroy(tg) == 0);
}

/* the pass's doorbell rings after the stock pass: an IO a stock completion submits goes out in the same poll */
static struct spdk_nvme_qpair *g_ut_sp_qp;

static int64_t
ut_stock_pass_submit(struct spdk_nvme_transport_poll_group *tg, uint32_t cpq, spdk_nvme_disconnected_qpair_cb cb)
{
	CU_ASSERT(ut_rw(g_ut_sp_qp, 0, (void *)0x6000, 4, 1, ut_cb_bound, (void *)0, SPDK_NVME_OPC_READ, 0) == 0);
	return 1;
}

static void
test_iau2_stock_db(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	g_ut_sp_qp = qp[0];
	g_iau2_stock.poll_group_process_completions = ut_stock_pass_submit;
	a->stock = 1;
	CU_ASSERT(ut_poll(tg, 0) == 1);
	CU_ASSERT(a->pos == 4 && a->rung == 4 && *ut_reg64(g_ut_page[0], 0, IAU2_REG_DOORBELL) == 4);
	g_iau2_stock.poll_group_process_completions = nvme_pcie_poll_group_process_completions;
	g_ut_echo = UT_ECHO_PLAIN;
	ut_core_fetch(0, 0, 8);
	CU_ASSERT(ut_core_line(0, 0, 4, true) == 1);
	CU_ASSERT(ut_poll(tg, 0) == 1 && g_ut_bound_calls[0] == 1 && a->inflight == 0);
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

static uint16_t
ut_st_by_op(const struct iau2_desc *d)
{
	return (d->w0 & 0xFF) == IAU2_OP_DSM ? UT_ST(SPDK_NVME_SC_INVALID_FIELD, 0, 1) : 0;
}

static uint8_t g_ut_ranges[4096] __attribute__((aligned(4096)));	/* as the stock entry's bounce copy */

/* every op's descriptor (iau2_abi.h, D-036) from the request the stock entry built; pass-through for what the IAU's
 * own command build cannot carry; each callback once with its record's status, the request freed */
static void
test_iau2_req_ops(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct nvme_request *r[14];
	struct iau2_desc *d = &a->desc[2];
	uint64_t x;
	uint32_t i, n = SPDK_COUNTOF(r), once = 0;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	g_ut_ctrlr[0].flags = SPDK_NVME_CTRLR_SGL_SUPPORTED;	/* drive 0 takes SGLs, drive 1 not */
	r[0] = ut_req(qp[0], 0, SPDK_NVME_OPC_FLUSH, NULL, 0, 0, 0);
	r[1] = ut_req(qp[1], 1, SPDK_NVME_OPC_WRITE_ZEROES, NULL, 0, 0x123456789ull, 7 | SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS);
	r[2] = ut_req(qp[0], 2, SPDK_NVME_OPC_VERIFY, NULL, 0, 99, 15 | SPDK_NVME_IO_FLAGS_LIMITED_RETRY);
	r[3] = ut_req(qp[0], 3, SPDK_NVME_OPC_COMPARE, (void *)0x20000, 2 * 4096, 5, 1);
	r[3]->payload_offset = 0x200;	/* a stock split child: its part of the payload */
	r[4] = ut_req(qp[1], 4, SPDK_NVME_OPC_DATASET_MANAGEMENT, g_ut_ranges, 3 * 16, 0, 0);
	r[4]->cmd.cdw10 = 2;
	r[4]->cmd.cdw11 = SPDK_NVME_DSM_ATTR_DEALLOCATE | SPDK_NVME_DSM_ATTR_INTEGRAL_READ;
	r[5] = ut_req(qp[1], 5, SPDK_NVME_OPC_DATASET_MANAGEMENT, g_ut_ranges, 256 * 16, 0, 0);	/* the most */
	r[5]->cmd.cdw10 = 255;
	r[5]->cmd.cdw11 = SPDK_NVME_DSM_ATTR_DEALLOCATE;
	r[6] = ut_req(qp[0], 6, SPDK_NVME_OPC_READ, (void *)0x30000, 8 * 4096, 0x1000, 7);
	r[7] = ut_req(qp[0], 7, SPDK_NVME_OPC_WRITE, (void *)0x38000, 4096, 3,
		      SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS | SPDK_NVME_IO_FLAGS_LIMITED_RETRY);
	/* vendor commands: one page; no data; two pages from an offset; three pages (an SGL data block, drive 0) */
	r[8] = ut_req(qp[0], 8, 0xC1, (void *)0x40000, 4096, 0x0000000200000001ull, 3);
	r[8]->cmd.cdw13 = 4;
	r[8]->cmd.cdw14 = 5;
	r[8]->cmd.cdw15 = 6;
	r[9] = ut_req(qp[1], 9, 0xC2, NULL, 0, 0, 0);
	r[10] = ut_req(qp[1], 10, 0xC3, (void *)0x50100, 4096, 0, 0);
	r[11] = ut_req(qp[0], 11, 0xC4, (void *)0x60000, 3 * 4096, 0, 0);
	/* fields the IAU's own READ and WRITE ZEROES do not carry (a protection check, deallocate): pass-through */
	r[12] = ut_req(qp[0], 12, SPDK_NVME_OPC_READ, (void *)0x70000, 4096, 8, SPDK_NVME_IO_FLAGS_PRCHK_GUARD);
	r[13] = ut_req(qp[0], 13, SPDK_NVME_OPC_WRITE_ZEROES, NULL, 0, 8, 3 | 1u << 25);
	for (i = 0; i < n; i++) {
		CU_ASSERT(ut_sub(r[i]) == 0);
	}
	CU_ASSERT(g_ut_stock_submits == 0 && a->st.declined == 0 && a->pos == 2 + n && a->st.submitted == n &&
		  a->st.req == n);
	CU_ASSERT(a->inflight == n && pq[0].qpair.num_outstanding_reqs == 0 && pq[1].qpair.num_outstanding_reqs == 0);
	x = d[0].w0 >> 40 & 0xFF;	/* the request path's callback index */
	for (i = 0; i < n; i++) {
		CU_ASSERT((d[i].w0 >> 40 & 0xFF) == x && d[i].cb_arg == (uintptr_t)r[i]);
	}
	x <<= 40;
	CU_ASSERT(d[0].w0 == (IAU2_OP_FLUSH | x) && d[0].lba == 0 && d[0].buf == 0);
	CU_ASSERT(d[1].w0 == (IAU2_OP_WRITE_ZEROES | IAU2_F_FUA << 8 | 1ull << 16 | 7ull << 24 | x) &&
		  d[1].lba == 0x123456789ull && d[1].buf == 0);
	CU_ASSERT(d[2].w0 == (IAU2_OP_VERIFY | IAU2_F_LIMITED_RETRY << 8 | 15ull << 24 | x) && d[2].lba == 99 &&
		  d[2].buf == 0);
	CU_ASSERT(d[3].w0 == (IAU2_OP_COMPARE | 1ull << 24 | x) && d[3].lba == 5 && d[3].buf == 0x20200);
	CU_ASSERT(d[4].w0 == (IAU2_OP_DSM | 1ull << 16 | 2ull << 24 | x) && d[4].lba == 5 &&
		  d[4].buf == (uintptr_t)g_ut_ranges);
	CU_ASSERT(d[5].w0 == (IAU2_OP_DSM | 1ull << 16 | 255ull << 24 | x) && d[5].lba == SPDK_NVME_DSM_ATTR_DEALLOCATE);
	CU_ASSERT(d[6].w0 == (IAU2_OP_READ | 7ull << 24 | x) && d[6].lba == 0x1000 && d[6].buf == 0x30000);
	CU_ASSERT(d[7].w0 == (IAU2_OP_WRITE | (uint64_t)(IAU2_F_FUA | IAU2_F_LIMITED_RETRY) << 8 | x) && d[7].lba == 3 &&
		  d[7].buf == 0x38000);
	for (i = 8; i < n; i++) {	/* pass-through: the request's own 64-byte command, read at intake (D-039) */
		CU_ASSERT(d[i].w0 == (IAU2_OP_PASSTHRU | (uint64_t)(r[i]->qpair == qp[1]) << 16 | x) && d[i].lba == 0 &&
			  d[i].buf == (uintptr_t)&r[i]->cmd);
	}
	CU_ASSERT(r[8]->cmd.opc == 0xC1 && r[8]->cmd.nsid == 1 && r[8]->cmd.cdw10 == 1 && r[8]->cmd.cdw11 == 2 &&
		  r[8]->cmd.cdw12 == 3 && r[8]->cmd.cdw13 == 4 && r[8]->cmd.cdw14 == 5 && r[8]->cmd.cdw15 == 6);
	CU_ASSERT(r[8]->cmd.psdt == SPDK_NVME_PSDT_PRP && r[8]->cmd.dptr.prp.prp1 == 0x40000 &&
		  r[8]->cmd.dptr.prp.prp2 == 0);
	CU_ASSERT(r[9]->cmd.dptr.prp.prp1 == 0 && r[9]->cmd.dptr.prp.prp2 == 0);
	CU_ASSERT(r[10]->cmd.psdt == SPDK_NVME_PSDT_PRP && r[10]->cmd.dptr.prp.prp1 == 0x50100 &&
		  r[10]->cmd.dptr.prp.prp2 == 0x51000);
	CU_ASSERT(r[11]->cmd.psdt == SPDK_NVME_PSDT_SGL_MPTR_CONTIG && r[11]->cmd.dptr.sgl1.address == 0x60000 &&
		  r[11]->cmd.dptr.sgl1.unkeyed.length == 3 * 4096 &&
		  r[11]->cmd.dptr.sgl1.unkeyed.type == SPDK_NVME_SGL_TYPE_DATA_BLOCK &&
		  r[11]->cmd.dptr.sgl1.unkeyed.subtype == 0);
	CU_ASSERT(r[12]->cmd.opc == SPDK_NVME_OPC_READ && r[12]->cmd.cdw12 == SPDK_NVME_IO_FLAGS_PRCHK_GUARD &&
		  r[12]->cmd.dptr.prp.prp1 == 0x70000);
	CU_ASSERT(r[13]->cmd.opc == SPDK_NVME_OPC_WRITE_ZEROES && r[13]->cmd.cdw12 == (3 | 1u << 25));
	/* the answers: deallocate refused (Invalid Field), the rest done */
	g_ut_echo = UT_ECHO_PLAIN;
	g_ut_echo_st = ut_st_by_op;
	CU_ASSERT(ut_drain(tg) == n);
	for (i = 0; i < n; i++) {
		once += g_ut_bound_calls[i] == 1 &&
			g_ut_bound_st[i] == (i == 4 || i == 5 ? UT_ST(SPDK_NVME_SC_INVALID_FIELD, 0, 1) : 0);
	}
	CU_ASSERT(once == n && a->inflight == 0 && g_ut_ndlog == n);
	CU_ASSERT(pq[0].qpair.num_outstanding_reqs == 0 && pq[1].qpair.num_outstanding_reqs == 0);
	CU_ASSERT(STAILQ_FIRST(&pq[0].qpair.free_req) == r[13]);	/* nvme_complete_request() freed them */
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

/* what the IAU cannot carry takes the qpair's own queue, counted (declined=); nothing written */
static void
test_iau2_req_stock(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct spdk_nvme_ns_cmd_ext_io_opts opts = { .size = sizeof(opts), .memory_domain = (void *)0x1 };
	static struct ut_sgl s, sbb, s257;
	struct nvme_request *r[12];
	uint32_t i, n = 0;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	g_ut_ctrlr[0].flags = SPDK_NVME_CTRLR_SGL_SUPPORTED;
	s = (struct ut_sgl) { .n = 1, .addr = { 0x100000 }, .len = { 4096 } };
	sbb = (struct ut_sgl) { .n = 2, .addr = { 0x100000, UINT64_MAX }, .len = { 2048, 2048 } };	/* a bit bucket */
	s257.n = 257;
	for (i = 0; i < 257; i++) {
		s257.addr[i] = 0x100000 + i * 4096ull;
		s257.len[i] = 512;
	}
	r[n] = ut_req(qp[0], n, SPDK_NVME_OPC_READ, (void *)0x30000, 4096, 1, 0);
	r[n++]->payload.md = (void *)0x1000;	/* metadata */
	r[n] = ut_req(qp[0], n, SPDK_NVME_OPC_COMPARE, (void *)0x30000, 4096, 1, 0);
	r[n++]->cmd.fuse = SPDK_NVME_CMD_FUSE_FIRST;	/* fused (stock, fused=) */
	r[n] = ut_req(qp[0], n, SPDK_NVME_OPC_WRITE, (void *)0x30002, 4096, 1, 0);	/* not dword aligned */
	n++;
	r[n] = ut_req(qp[0], n, SPDK_NVME_OPC_READ, (void *)0x30000, 4096, 1, 0);
	r[n++]->accel_sequence = (void *)0x1;
	r[n] = ut_req(qp[0], n, SPDK_NVME_OPC_READ, (void *)0x30000, 4096, 1, 0);
	r[n++]->payload.opts = &opts;	/* a memory domain */
	r[n] = ut_req_sgl(qp[1], n, SPDK_NVME_OPC_READ, &s, 4096, 1, 0);	/* scattered, drive 1 has no SGL */
	n++;
	r[n] = ut_req_sgl(qp[0], n, SPDK_NVME_OPC_READ, &sbb, 4096, 1, 0);
	n++;
	r[n] = ut_req_sgl(qp[0], n, 0xC1, &s, 4096, 1, 0);	/* a scattered pass-through */
	n++;
	r[n] = ut_req(qp[1], n, 0xC3, (void *)0x60000, 3 * 4096, 0, 0);	/* three pages, no SGL */
	n++;
	r[n] = ut_req_sgl(qp[0], n, SPDK_NVME_OPC_READ, &s257, 257 * 512, 1, 257 * 512 / 4096 - 1);	/* > one list */
	n++;
	for (i = 0; i < n; i++) {
		CU_ASSERT(ut_sub(r[i]) == 0 && g_ut_stock_submits == i + 1 && g_ut_stock_req == r[i]);
		CU_ASSERT(a->st.declined == i + 1);
	}
	CU_ASSERT(a->pos == 2 && a->inflight == 0 && a->st.submitted == 0 && a->st.req == 0 && a->stock == 1);
	CU_ASSERT(pq[0].qpair.num_outstanding_reqs + pq[1].qpair.num_outstanding_reqs == n);	/* the stock path's */
	/* not an IAU2 qpair (the admin queue): stock, not counted */
	qp[0]->iau2 = 0;
	r[n] = ut_req(qp[0], n, SPDK_NVME_OPC_FLUSH, NULL, 0, 0, 0);
	CU_ASSERT(ut_sub(r[n]) == 0 && g_ut_stock_submits == n + 1 && a->st.declined == n);
	qp[0]->iau2 = 1;
	CU_ASSERT(a->st.fused == 1);
	/* FN-5: a command for another namespace (an io_raw, a plain read for nsid 2): pass-through, the request's own
	 * command with the host's data pointer, not the stock queue */
	r[n] = ut_req(qp[0], n, SPDK_NVME_OPC_READ, (void *)0x30000, 4096, 1, 0);
	r[n]->cmd.nsid = 2;
	CU_ASSERT(ut_sub(r[n]) == 0 && g_ut_stock_submits == n + 1 && a->pos == 3 && a->st.declined == n);
	CU_ASSERT(a->desc[2].w0 == iau2_host_w0(IAU2_OP_PASSTHRU, 0, 0, 1, a->desc[2].w0 >> 40 & 0xFF, 0) &&
		  a->desc[2].buf == (uintptr_t)&r[n]->cmd && r[n]->cmd.nsid == 2 && r[n]->cmd.dptr.prp.prp1 == 0x30000);
	g_ut_echo = UT_ECHO_PLAIN;
	CU_ASSERT(ut_drain(tg) == 1 && g_ut_bound_calls[n] == 1 && a->inflight == 0);
	CU_ASSERT(ut_destroy(tg) == 0);
}

/* scattered payloads (D-036): one list of SGL Data Block descriptors from the per-thread pool, IAU2_F_LIST and the
 * entry count minus 1 in w0 bits 48-63; the list back to the pool at the final record; a pool exhausted: -EAGAIN
 * (the stock layer queues the request and resubmits it), never a crash */
static void
test_iau2_req_sgl(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	static struct ut_sgl s, s256;
	const struct spdk_nvme_sgl_descriptor *l;
	struct nvme_request *r[4], *rx;
	struct iau2_desc *d = &a->desc[2];
	uint32_t i, k, once = 0;
	uint64_t pos = 0, x;
	int rc = 0;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	g_ut_ctrlr[0].flags = SPDK_NVME_CTRLR_SGL_SUPPORTED;
	s = (struct ut_sgl) { .n = 5, .addr = { 0x100000, 0x200200, 0x300000, 0x400000, 0x500000 },
		.len = { 4096, 3584, 512, 8192, 8192 } };
	s256.n = 256;
	for (i = 0; i < 256; i++) {
		s256.addr[i] = 0x1000000 + i * 8192ull;
		s256.len[i] = 512;
	}
	r[0] = ut_req_sgl(qp[0], 0, SPDK_NVME_OPC_READ, &s, 5 * 4096, 77, 4);	/* the last SGE cut to the length */
	r[1] = ut_req_sgl(qp[0], 1, SPDK_NVME_OPC_WRITE, &s, 2 * 4096, 9, 1 | SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS);
	r[1]->payload_offset = 8192;	/* a stock split child: from SGE 3 */
	r[2] = ut_req_sgl(qp[0], 2, SPDK_NVME_OPC_COMPARE, &s, 4096, 1, 0);
	r[2]->payload_offset = 1024;	/* inside SGE 0 */
	r[3] = ut_req_sgl(qp[0], 3, SPDK_NVME_OPC_READ, &s256, 256 * 512, 0, 256 * 512 / 4096 - 1);	/* a full list */
	for (i = 0; i < 4; i++) {
		CU_ASSERT(ut_sub(r[i]) == 0);
	}
	CU_ASSERT(g_ut_stock_submits == 0 && a->st.declined == 0 && a->pos == 6 && a->inflight == 4);
	x = (d[0].w0 >> 40 & 0xFF) << 40;
	CU_ASSERT(d[0].w0 == (IAU2_OP_READ | IAU2_F_LIST << 8 | 4ull << 24 | x | 4ull << 48) && d[0].lba == 77);
	CU_ASSERT(d[1].w0 == (IAU2_OP_WRITE | (IAU2_F_LIST | IAU2_F_FUA) << 8 | 1ull << 24 | x | 0ull << 48));
	CU_ASSERT(d[2].w0 == (IAU2_OP_COMPARE | IAU2_F_LIST << 8 | x | 1ull << 48));
	CU_ASSERT(d[3].w0 == (IAU2_OP_READ | IAU2_F_LIST << 8 | 31ull << 24 | x | 255ull << 48));
	for (i = 0; i < 4; i++) {	/* a list each, 4 KiB aligned, distinct; the callback argument is not the request */
		SPDK_CU_ASSERT_FATAL(d[i].buf != 0);
		CU_ASSERT((d[i].buf & 4095) == 0 && d[i].cb_arg != (uintptr_t)r[i]);
		CU_ASSERT(i == 0 || (d[i].buf != d[0].buf && d[i].cb_arg != d[0].cb_arg));
	}
	l = (const struct spdk_nvme_sgl_descriptor *)(uintptr_t)d[0].buf;
	for (i = 0; i < 5; i++) {
		CU_ASSERT(l[i].address == s.addr[i] && l[i].unkeyed.length == (i == 4 ? 4096 : s.len[i]) &&
			  l[i].unkeyed.type == SPDK_NVME_SGL_TYPE_DATA_BLOCK && l[i].unkeyed.subtype == 0);
	}
	l = (const struct spdk_nvme_sgl_descriptor *)(uintptr_t)d[1].buf;
	CU_ASSERT(l[0].address == 0x400000 && l[0].unkeyed.length == 8192);
	l = (const struct spdk_nvme_sgl_descriptor *)(uintptr_t)d[2].buf;
	CU_ASSERT(l[0].address == 0x100400 && l[0].unkeyed.length == 3072 && l[1].address == 0x200200 &&
		  l[1].unkeyed.length == 1024);
	l = (const struct spdk_nvme_sgl_descriptor *)(uintptr_t)d[3].buf;
	CU_ASSERT(l[255].address == s256.addr[255] && l[255].unkeyed.length == 512);
	g_ut_echo = UT_ECHO_PLAIN;
	CU_ASSERT(ut_drain(tg) == 4);
	for (i = 0; i < 4; i++) {
		once += g_ut_bound_calls[i] == 1 && g_ut_bound_st[i] == 0;
	}
	CU_ASSERT(once == 4 && a->inflight == 0 && pq[0].qpair.num_outstanding_reqs == 0);
	/* the pool holds a list for every IO the in-flight bound allows: 1,920 scattered IOs in flight (the engine
	 * fetching whenever the ring is full, their records held), then -EAGAIN at the bound, nothing written */
	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	g_ut_echo = UT_ECHO_PLAIN;
	s = (struct ut_sgl) { .n = 1, .addr = { 0x100000 }, .len = { 4096 } };
	k = 0;
	rx = ut_req_sgl(qp[0], k, SPDK_NVME_OPC_READ, &s, 4096, k, 0);
	for (i = 0; i < 100000 && k < 2000; i++) {
		pos = a->pos;
		rc = ut_sub(rx);
		if (rc == 0) {
			k++;
			rx = ut_req_sgl(qp[0], k, SPDK_NVME_OPC_READ, &s, 4096, k, 0);
			continue;
		}
		if (rc != -EAGAIN || (uint32_t)((uint32_t)(a->pos >> 1) - a->fetched) < IAU2_DESC_LINES) {
			break;	/* ring room left: the in-flight bound */
		}
		ut_poll(tg, 0);
		ut_core_fetch(0, 0, IAU2_DESC_LINES);
		ut_core_line(0, 0, 0, true);	/* the FETCHED count only */
		ut_poll(tg, 0);
	}
	CU_ASSERT(rc == -EAGAIN && k == 1856 && a->inflight == 1856 && a->pos == pos && a->stock == 1);
	CU_ASSERT(g_ut_stock_submits == 0 && a->st.declined == 0 && pq[0].qpair.num_outstanding_reqs == 1);
	/* as nvme_qpair_submit_request() does on -EAGAIN: queued; the stock pass resubmits it (refused again at the
	 * bound), then once the records came back */
	STAILQ_INSERT_TAIL(&qp[0]->queued_req, rx, stailq);
	nvme_qpair_set_state(qp[0], NVME_QPAIR_ENABLED);
	STAILQ_INSERT_TAIL(&tg->connected_qpairs, qp[0], poll_group_stailq);
	CU_ASSERT(ut_poll(tg, 0) == 0 && g_ut_resubmits == 1 && STAILQ_FIRST(&qp[0]->queued_req) == rx && a->stock);
	while (g_ut_qh != g_ut_qt) {
		CU_ASSERT(ut_core_line(0, 0, 4, true) == 1);
	}
	CU_ASSERT(ut_drain(tg) == 1857);
	for (i = 0, once = 0; i <= 1856; i++) {
		once += g_ut_bound_calls[i] == 1;
	}
	CU_ASSERT(once == 1857 && a->inflight == 0 && g_ut_eng_errs == 0 && g_ut_overrun == 0 &&
		  STAILQ_EMPTY(&qp[0]->queued_req));
	CU_ASSERT(pq[0].qpair.num_outstanding_reqs == 0 && g_ut_stock_submits == 0 && a->st.req == 4 + 1857);
	STAILQ_REMOVE(&tg->connected_qpairs, qp[0], spdk_nvme_qpair, poll_group_stailq);
	CU_ASSERT(ut_destroy(tg) == 0);
}

/* the stock split (nvme_ns_cmd.c: above the transfer limit, across a stripe): the children take the request path
 * (split_children=) and complete the parent's callback once, with the status native SPDK reports (CN-7:
 * nvme_cb_complete_child() keeps the last failing child's); the request-free entry sends such IOs to the stock body,
 * which splits them (not counted as declined: the children are IAU2 IOs) */
static uint16_t
ut_st_child(const struct iau2_desc *d)
{
	return d->lba == 8 ? UT_ST(SPDK_NVME_SC_DATA_TRANSFER_ERROR, 0, 0) :
	       d->lba == 16 ? UT_ST(SPDK_NVME_SC_UNRECOVERED_READ_ERROR, SPDK_NVME_SCT_MEDIA_ERROR, 0) : 0;
}

static void
test_iau2_req_split(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg;
	struct nvme_iau2_att *a;
	struct nvme_request *p, *c[3];
	static const uint32_t lba[3] = { 4, 8, 16 }, cnt[3] = { 4, 8, 8 };
	uint32_t i, off = 0;

	ut_reset();
	ut_add_drives();
	g_ut_ns[0].sectors_per_stripe = 8;	/* drive 0's namespace has a stripe */
	tg = ut_group();
	for (i = 0; i < 2; i++) {
		qp[i] = ut_qpair(&pq[i], &g_ut_ctrlr[i], 1, tg);
		CU_ASSERT(ut_connect(&g_ut_ctrlr[i], qp[i]) == 0);
	}
	a = ut_att(tg);
	g_ut_host = a;
	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	CU_ASSERT(g_ut_ns[0].iau2_drive1 == 0 && g_ut_ns[1].iau2_drive1 == 2);	/* striped: not the request-free entry */
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x80000, 4, 20, ut_cb0, (void *)1, SPDK_NVME_OPC_READ, 0) == 0);
	CU_ASSERT(ut_rw(qp[1], 1, (void *)0x80000, 0, 257, ut_cb0, (void *)2, SPDK_NVME_OPC_READ, 0) == 0);	/* > limit */
	CU_ASSERT(g_ut_contig_calls == 2 && g_ut_contig.lba_count == 257 && a->st.declined == 0 && a->pos == 2);
	/* the stock body's split of the first: parent [4, 24), children [4, 8), [8, 16), [16, 24) */
	p = ut_req(qp[0], 0, SPDK_NVME_OPC_READ, (void *)0x80000, 20 * 4096, 4, 19);
	p->cb_arg = (void *)7;
	for (i = 0; i < 3; i++) {
		c[i] = ut_req(qp[0], 1 + i, SPDK_NVME_OPC_READ, (void *)0x80000, cnt[i] * 4096, lba[i], cnt[i] - 1);
		c[i]->payload_offset = off;
		off += cnt[i] * 4096;
		nvme_request_add_child(p, c[i]);
	}
	for (i = 0; i < 3; i++) {
		CU_ASSERT(ut_sub(c[i]) == 0);
		CU_ASSERT((a->desc[2 + i].w0 & 0xFFFFFFFFFFull) == (IAU2_OP_READ | (uint64_t)(cnt[i] - 1) << 24) &&
			  a->desc[2 + i].lba == lba[i] && a->desc[2 + i].buf == 0x80000 + c[i]->payload_offset);
	}
	CU_ASSERT(pq[0].qpair.num_outstanding_reqs == 1 && p->num_children == 3);	/* the parent */
	g_ut_echo = UT_ECHO_PLAIN;
	g_ut_echo_st = ut_st_child;
	CU_ASSERT(ut_drain(tg) == 3);	/* records in fetch order: [8, 16) fails, then [16, 24) */
	CU_ASSERT(g_ut_bound_calls[7] == 1 &&
		  g_ut_bound_st[7] == UT_ST(SPDK_NVME_SC_UNRECOVERED_READ_ERROR, SPDK_NVME_SCT_MEDIA_ERROR, 0));
	CU_ASSERT(a->st.split_children == 3 && a->st.req == 3);
	CU_ASSERT(g_ut_bound_calls[1] + g_ut_bound_calls[2] + g_ut_bound_calls[3] == 0);	/* the children's are internal */
	CU_ASSERT(pq[0].qpair.num_outstanding_reqs == 0 && a->inflight == 0);
	/* the striped namespace: a flush is still a no-request descriptor (its drive by the served namespace); a compare,
	 * which may cross the stripe, goes to the stock body (and its split) */
	CU_ASSERT(spdk_nvme_ns_cmd_flush(&g_ut_ns[0], qp[0], ut_cb_bound, (void *)8) == 0 && a->st.submitted == 4);
	CU_ASSERT((a->desc[a->pos - 1].w0 & 0xFFFFFF) == IAU2_OP_FLUSH && a->desc[a->pos - 1].cb_arg == 8 &&
		  g_ut_nsstock == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_compare(&g_ut_ns[0], qp[0], (void *)0x80000, 0, 1, ut_cb_bound, (void *)9, 0) == 0);
	CU_ASSERT(g_ut_nsstock == 1 && a->st.submitted == 4);
	CU_ASSERT(ut_drain(tg) == 1 && g_ut_bound_calls[8] == 1);
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

/* FN-1: the other IO entries without a request object. On an IAU2 qpair each public entry writes one descriptor with
 * the caller's callback argument (an ABORT by it matches) and takes nothing from the qpair's request pool; a
 * scattered IO's SGEs and a deallocate's ranges (copied: the caller may reuse its array) in a list of the per-core
 * pool, back at the final record */
static void
test_iau2_ns_entries(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct spdk_nvme_ns *n0 = &g_ut_ns[0], *n1 = &g_ut_ns[1];
	struct spdk_nvme_dsm_range rg[3] = { { .starting_lba = 10, .length = 8 }, { .starting_lba = 100, .length = 1 },
		{ .starting_lba = 7, .length = 64 }
	};
	static const uint32_t vop[6] = { IAU2_OP_READ, IAU2_OP_WRITE, IAU2_OP_COMPARE, IAU2_OP_READ, IAU2_OP_WRITE,
					 IAU2_OP_COMPARE
				       };
	static struct ut_sgl sv[6];
	const struct spdk_nvme_sgl_descriptor *l;
	struct iau2_desc *d = &a->desc[2];
	uint32_t i, k = 12, once = 0, nfree = 0;
	uint64_t xb, xv;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	g_ut_ctrlr[0].flags = SPDK_NVME_CTRLR_SGL_SUPPORTED;
	for (i = 0; i < 2; i++) {	/* a request in each qpair's pool: none may be taken */
		STAILQ_INSERT_HEAD(&qp[i]->free_req, &g_ut_req[i], stailq);
	}
	for (i = 0; i < 6; i++) {
		sv[i] = (struct ut_sgl) { .n = 2, .addr = { 0x100000 + i * 0x10000ull, 0x200000 + i * 0x10000ull },
			.len = { 4096, 4096 }, .id = i
		};
	}
	CU_ASSERT(spdk_nvme_ns_cmd_flush(n0, qp[0], ut_cb_bound, (void *)0) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_write_zeroes(n1, qp[1], 0x123456789ull, 8, ut_cb_bound, (void *)1,
						SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_verify(n0, qp[0], 99, 16, ut_cb_bound, (void *)2,
					  SPDK_NVME_IO_FLAGS_LIMITED_RETRY) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_compare(n0, qp[0], (void *)0x20200, 5, 2, ut_cb_bound, (void *)3, 0) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_compare_with_md(n0, qp[0], (void *)0x21000, NULL, 7, 1, ut_cb_bound, (void *)4,
			SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS, 0, 0) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_dataset_management(n1, qp[1], SPDK_NVME_DSM_ATTR_DEALLOCATE |
			SPDK_NVME_DSM_ATTR_INTEGRAL_READ, rg, 3, ut_cb_bound, (void *)5) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_readv(n0, qp[0], 77, 2, ut_cb_v, &sv[0], 0, ut_reset_sgl, ut_next_sge) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_writev(n0, qp[0], 78, 2, ut_cb_v, &sv[1], SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS,
					  ut_reset_sgl, ut_next_sge) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_comparev(n0, qp[0], 79, 2, ut_cb_v, &sv[2], 0, ut_reset_sgl, ut_next_sge) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_readv_with_md(n0, qp[0], 80, 2, ut_cb_v, &sv[3], 0, ut_reset_sgl, ut_next_sge, NULL,
			0, 0) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_writev_with_md(n0, qp[0], 81, 2, ut_cb_v, &sv[4], 0, ut_reset_sgl, ut_next_sge,
			NULL, 0, 0) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_comparev_with_md(n0, qp[0], 82, 2, ut_cb_v, &sv[5], 0, ut_reset_sgl, ut_next_sge,
			NULL, 0, 0) == 0);
	CU_ASSERT(g_ut_nsstock == 0 && g_ut_stock_submits == 0 && a->st.submitted == k && a->st.req == 0 &&
		  a->pos == 2 + k && a->inflight == k);
	for (i = 0; i < 2; i++) {	/* no request object: the pools untouched */
		CU_ASSERT(STAILQ_FIRST(&qp[i]->free_req) == &g_ut_req[i] && STAILQ_NEXT(&g_ut_req[i], stailq) == NULL &&
			  qp[i]->num_outstanding_reqs == 0);
	}
	xb = (uint64_t)iau2_cb_find(a, ut_cb_bound) << 40;	/* the caller's callback */
	xv = (uint64_t)iau2_cb_find(a, g_iau2_vld[a->core]) << 40;	/* a list's (per core): the list back, the caller's */
	CU_ASSERT(a->ncb == 2 && xb != xv);
	CU_ASSERT(d[0].w0 == (IAU2_OP_FLUSH | xb) && d[0].lba == 0 && d[0].buf == 0 && d[0].cb_arg == 0);
	CU_ASSERT(d[1].w0 == (IAU2_OP_WRITE_ZEROES | IAU2_F_FUA << 8 | 1ull << 16 | 7ull << 24 | xb) &&
		  d[1].lba == 0x123456789ull && d[1].buf == 0 && d[1].cb_arg == 1);
	CU_ASSERT(d[2].w0 == (IAU2_OP_VERIFY | IAU2_F_LIMITED_RETRY << 8 | 15ull << 24 | xb) && d[2].lba == 99 &&
		  d[2].buf == 0 && d[2].cb_arg == 2);
	CU_ASSERT(d[3].w0 == (IAU2_OP_COMPARE | 1ull << 24 | xb) && d[3].lba == 5 && d[3].buf == 0x20200 &&
		  d[3].cb_arg == 3);
	CU_ASSERT(d[4].w0 == (IAU2_OP_COMPARE | IAU2_F_FUA << 8 | xb) && d[4].lba == 7 && d[4].buf == 0x21000 &&
		  d[4].cb_arg == 4);
	CU_ASSERT(d[5].w0 == (IAU2_OP_DSM | 1ull << 16 | 2ull << 24 | xv) && d[5].lba == 5 && d[5].cb_arg == 5);
	SPDK_CU_ASSERT_FATAL(d[5].buf != 0 && d[5].buf != (uintptr_t)rg && (d[5].buf & 4095) == 0);
	CU_ASSERT(memcmp((void *)(uintptr_t)d[5].buf, rg, sizeof(rg)) == 0);
	rg[0].length = 0;	/* the caller reuses its array */
	CU_ASSERT(((const struct spdk_nvme_dsm_range *)(uintptr_t)d[5].buf)[0].length == 8);
	for (i = 0; i < 6; i++) {
		CU_ASSERT(d[6 + i].w0 == (vop[i] | (uint64_t)(IAU2_F_LIST | (i == 1 ? IAU2_F_FUA : 0)) << 8 | 1ull << 24 |
					  xv | 1ull << 48) && d[6 + i].lba == 77 + i && d[6 + i].cb_arg == (uintptr_t)&sv[i]);
		SPDK_CU_ASSERT_FATAL(d[6 + i].buf != 0 && d[6 + i].buf != d[5].buf);
		l = (const struct spdk_nvme_sgl_descriptor *)(uintptr_t)d[6 + i].buf;
		CU_ASSERT(l[0].address == sv[i].addr[0] && l[0].unkeyed.length == 4096 && l[1].address == sv[i].addr[1] &&
			  l[1].unkeyed.length == 4096 && l[1].unkeyed.type == SPDK_NVME_SGL_TYPE_DATA_BLOCK);
	}
	/* the answers (deallocate refused, Invalid Field): each callback once with its argument and status */
	g_ut_echo = UT_ECHO_PLAIN;
	g_ut_echo_st = ut_st_by_op;
	CU_ASSERT(ut_drain(tg) == k);
	for (i = 0; i < 6; i++) {
		once += g_ut_bound_calls[i] == 1 && g_ut_bound_st[i] == (i == 5 ? UT_ST(SPDK_NVME_SC_INVALID_FIELD, 0, 1) : 0);
		once += g_ut_bound_calls[1000 + i] == 1 && g_ut_bound_st[1000 + i] == 0;
	}
	for (i = a->lfree; i != 0; i = a->lent[i - 1].next) {
		nfree++;
	}
	CU_ASSERT(once == k && a->inflight == 0 && nfree == NVME_IAU2_LISTS);	/* every list back */
	CU_ASSERT(STAILQ_FIRST(&qp[0]->free_req) == &g_ut_req[0] && qp[0]->num_outstanding_reqs == 0);
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

/* the entries' other paths: a qpair that is not IAU2's runs the unchanged stock body; on an IAU2 qpair what a
 * descriptor cannot carry goes to the stock body (its request then meets the request path); -ENOMEM with the list
 * pool empty, without ring room and at the in-flight bound, as for read and write (nothing written, no stock body) */
static void
test_iau2_ns_stock(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct spdk_nvme_ns *n0 = &g_ut_ns[0], *n1 = &g_ut_ns[1];
	static struct spdk_nvme_ns other;
	static struct spdk_nvme_dsm_range rg[257] = { { .length = 1 } };
	static struct ut_sgl s, s257, sx[2000];
	uint32_t i, k, n = 0;
	uint64_t pos = 0;
	int rc = 0;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	g_ut_ctrlr[0].flags = SPDK_NVME_CTRLR_SGL_SUPPORTED;
	s = (struct ut_sgl) { .n = 1, .addr = { 0x100000 }, .len = { 4096 } };
	s257.n = 257;	/* 32 blocks in 257 SGEs: one more than a list */
	for (i = 0; i < 257; i++) {
		s257.addr[i] = 0x400000 + i * 4096ull;
		s257.len[i] = i < 256 ? 508 : 1024;
	}
	other = *n0;
	other.id = 2;	/* another namespace of drive 0's controller */
	other.iau2_drive1 = 0;
	/* not an IAU2 qpair: every entry once to its stock body */
	qp[0]->iau2 = 0;
	CU_ASSERT(spdk_nvme_ns_cmd_flush(n0, qp[0], ut_cb_bound, NULL) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_write_zeroes(n0, qp[0], 0, 1, ut_cb_bound, NULL, 0) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_verify(n0, qp[0], 0, 1, ut_cb_bound, NULL, 0) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_compare(n0, qp[0], (void *)0x20000, 0, 1, ut_cb_bound, NULL, 0) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_compare_with_md(n0, qp[0], (void *)0x20000, NULL, 0, 1, ut_cb_bound, NULL, 0, 0,
			0) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_dataset_management(n0, qp[0], 4, rg, 1, ut_cb_bound, NULL) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_readv(n0, qp[0], 0, 1, ut_cb_v, &s, 0, ut_reset_sgl, ut_next_sge) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_writev(n0, qp[0], 0, 1, ut_cb_v, &s, 0, ut_reset_sgl, ut_next_sge) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_comparev(n0, qp[0], 0, 1, ut_cb_v, &s, 0, ut_reset_sgl, ut_next_sge) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_readv_with_md(n0, qp[0], 0, 1, ut_cb_v, &s, 0, ut_reset_sgl, ut_next_sge, NULL, 0,
			0) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_writev_with_md(n0, qp[0], 0, 1, ut_cb_v, &s, 0, ut_reset_sgl, ut_next_sge, NULL, 0,
			0) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_comparev_with_md(n0, qp[0], 0, 1, ut_cb_v, &s, 0, ut_reset_sgl, ut_next_sge, NULL, 0,
			0) == 0);
	CU_ASSERT(g_ut_nsstock == 12 && a->pos == 2 && a->st.submitted == 0);
	qp[0]->iau2 = 1;
	/* IAU2 qpairs: the stock body for what a descriptor cannot carry */
	g_ut_nsstock = 0;
	n += spdk_nvme_ns_cmd_compare_with_md(n0, qp[0], (void *)0x20000, (void *)0x1000, 0, 1, ut_cb_bound, NULL, 0, 0,
					     0) == 0;	/* metadata */
	n += spdk_nvme_ns_cmd_compare_with_md(n0, qp[0], (void *)0x20000, NULL, 0, 1, ut_cb_bound, NULL, 0, 0xFFFF,
					     0x12) == 0;	/* an application tag */
	n += spdk_nvme_ns_cmd_compare(n0, qp[0], (void *)0x20002, 0, 1, ut_cb_bound, NULL, 0) == 0;	/* unaligned */
	n += spdk_nvme_ns_cmd_compare(n0, qp[0], (void *)0x20000, 0, 257, ut_cb_bound, NULL, 0) == 0;	/* > limit */
	n += spdk_nvme_ns_cmd_write_zeroes(n0, qp[0], 0, 1, ut_cb_bound, NULL, SPDK_NVME_IO_FLAGS_PRCHK_GUARD) == 0;
	n += spdk_nvme_ns_cmd_write_zeroes(n0, qp[0], 0, 0, ut_cb_bound, NULL, 0) == 0;	/* no block */
	n += spdk_nvme_ns_cmd_verify(n0, qp[0], 0, 65537, ut_cb_bound, NULL, 0) == 0;	/* beyond 16 bits */
	n += spdk_nvme_ns_cmd_flush(&other, qp[0], ut_cb_bound, NULL) == 0;	/* not the drive's namespace */
	n += spdk_nvme_ns_cmd_readv(n1, qp[1], 0, 1, ut_cb_v, &s, 0, ut_reset_sgl, ut_next_sge) == 0;	/* no SGL */
	n += spdk_nvme_ns_cmd_readv(n0, qp[0], 0, 32, ut_cb_v, &s257, 0, ut_reset_sgl, ut_next_sge) == 0;	/* > list */
	n += spdk_nvme_ns_cmd_readv_with_md(n0, qp[0], 0, 1, ut_cb_v, &s, 0, ut_reset_sgl, ut_next_sge, (void *)0x1000,
					    0, 0) == 0;
	n += spdk_nvme_ns_cmd_dataset_management(n0, qp[0], 4, rg, 257, ut_cb_bound, NULL) == 0;	/* > 256 */
	n += spdk_nvme_ns_cmd_dataset_management(n0, qp[0], 4, rg, 0, ut_cb_bound, NULL) == 0;
	n += spdk_nvme_ns_cmd_dataset_management(n0, qp[0], 8, rg, 1, ut_cb_bound, NULL) == 0;	/* attribute bit 3 */
	CU_ASSERT(n == 14 && g_ut_nsstock == n && a->pos == 2 && a->inflight == 0);
	/* a list IO whose callback argument names one in flight: its record could not tell them apart */
	CU_ASSERT(spdk_nvme_ns_cmd_readv(n0, qp[0], 0, 1, ut_cb_v, &s, 0, ut_reset_sgl, ut_next_sge) == 0);
	CU_ASSERT(a->pos == 3 && g_ut_nsstock == n);
	CU_ASSERT(spdk_nvme_ns_cmd_writev(n0, qp[0], 0, 1, ut_cb_v, &s, 0, ut_reset_sgl, ut_next_sge) == 0);
	CU_ASSERT(a->pos == 3 && g_ut_nsstock == n + 1);
	/* the list pool holds a list for every IO the in-flight bound allows: scattered IOs (one is out) up to 1,920 in
	 * flight (the engine fetching whenever the ring is full, their records held), then -ENOMEM at the bound, as for
	 * read and write; never from the pool */
	g_ut_echo = UT_ECHO_PLAIN;
	for (k = 1, i = 0; k < 2000 && i < 100000; i++) {
		sx[k] = (struct ut_sgl) { .n = 1, .addr = { 0x300000 }, .len = { 4096 }, .id = k };
		pos = a->pos;
		rc = spdk_nvme_ns_cmd_readv(n0, qp[0], k, 1, ut_cb_v, &sx[k], 0, ut_reset_sgl, ut_next_sge);
		if (rc == 0) {
			k++;
			continue;
		}
		if (rc != -ENOMEM || (uint32_t)((uint32_t)(a->pos >> 1) - a->fetched) < IAU2_DESC_LINES) {
			break;	/* ring room left: the in-flight bound */
		}
		ut_poll(tg, 0);
		ut_core_fetch(0, 0, IAU2_DESC_LINES);
		ut_core_line(0, 0, 0, true);	/* the FETCHED count only */
		ut_poll(tg, 0);
	}
	CU_ASSERT(rc == -ENOMEM && k == 1856 && a->inflight == 1856 && a->pos == pos && g_ut_nsstock == n + 1);
	CU_ASSERT(spdk_nvme_ns_cmd_dataset_management(n0, qp[0], 4, rg, 1, ut_cb_bound, NULL) == -ENOMEM);
	CU_ASSERT(spdk_nvme_ns_cmd_flush(n0, qp[0], ut_cb_bound, NULL) == -ENOMEM && a->pos == pos);
	/* the records: every list comes back */
	while (g_ut_qh != g_ut_qt) {
		CU_ASSERT(ut_core_line(0, 0, 4, true) == 1);
	}
	CU_ASSERT(ut_drain(tg) == 1856);
	for (i = 0, k = 0; i < 1856; i++) {
		k += g_ut_bound_calls[1000 + i] == 1;
	}
	CU_ASSERT(k == 1856 && a->inflight == 0 && g_ut_nsstock == n + 1 && g_ut_overrun == 0);
	/* the ring: no-list IOs without polls until it is full (256 lines), then -ENOMEM */
	g_ut_echo = UT_ECHO_PLAIN;
	for (i = 0; i < 1000; i++) {
		rc = spdk_nvme_ns_cmd_flush(n0, qp[0], ut_cb_bound, (void *)(uintptr_t)(3000 + i));
		if (rc != 0) {
			break;
		}
	}
	CU_ASSERT(rc == -ENOMEM && (uint32_t)((uint32_t)(a->pos >> 1) - a->fetched) == IAU2_DESC_LINES);
	CU_ASSERT(ut_drain(tg) == i && a->inflight == 0 && g_ut_nsstock == n + 1);
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

/* 1,000,000 IOs through the hook against the fake engine: every callback exactly once, with its argument, its
 * function, the status and result word of its final record; both rings wrap many times, the record ring index and
 * the FETCHED count across 2^32 */
static spdk_nvme_cmd_cb g_ut_iocb[3];
static struct spdk_nvme_qpair *g_ut_qp[2];
static uint32_t g_ut_next, g_ut_out, g_ut_depth, g_ut_enomem, g_ut_bad_enomem;
static struct spdk_nvme_transport_poll_group *g_ut_tg;

static bool
ut_submit(void)
{
	uint32_t id = g_ut_next;
	struct nvme_iau2_att *a = ut_att(g_ut_tg);
	int rc;

	rc = ut_rw(g_ut_qp[ut_io_drive(id)], ut_io_drive(id), (void *)(uintptr_t)ut_io_buf(id), ut_io_lba(id),
		   ut_io_cnt(id), g_ut_iocb[ut_io_cbw(id)], (void *)(uintptr_t)id, ut_io_opc(id), ut_io_flags(id));
	if (rc == -ENOMEM) {
		g_ut_enomem++;
		g_ut_bad_enomem += a->inflight < NVME_IAU2_MAX_INFLIGHT &&
				   (uint32_t)((uint32_t)(a->pos >> 1) - a->fetched) < IAU2_DESC_LINES;
		return false;
	}
	g_ut_bad += rc != 0;
	g_ut_next++;
	g_ut_out++;
	return true;
}

static void
ut_iocb(uint32_t which, void *arg, const struct spdk_nvme_cpl *cpl)
{
	uint32_t id = (uint32_t)(uintptr_t)arg;
	struct ut_io *io = id < UT_N ? &g_ut_io[id] : NULL;

	if (io == NULL || io->calls != 0 || !io->exp_set || which != ut_io_cbw(id) ||
	    cpl->status_raw != io->exp_status || cpl->cdw0 != io->exp_cdw0) {
		g_ut_bad++;
	}
	if (io != NULL) {
		io->calls++;
	}
	g_ut_done++;
	g_ut_out--;
	if (g_ut_next < UT_N && g_ut_out < g_ut_depth && (ut_rand() & 1)) {
		ut_submit();	/* as perf: from the callback, inside the pass */
	}
}

static void ut_iocb0(void *arg, const struct spdk_nvme_cpl *cpl) { ut_iocb(0, arg, cpl); }
static void ut_iocb1(void *arg, const struct spdk_nvme_cpl *cpl) { ut_iocb(1, arg, cpl); }
static void ut_iocb2(void *arg, const struct spdk_nvme_cpl *cpl) { ut_iocb(2, arg, cpl); }

static void
test_iau2_million(void)
{
	static const uint32_t depths[] = { 1, 4, 32, 128, 512, 1024, 2100 };
	static const uint32_t cpqs[] = { 0, 0, 1, 7, 64 };
	struct nvme_pcie_qpair pq[2];
	struct nvme_iau2_att *a;
	struct ut_core *k = &g_ut_core[0][0];
	uint64_t it = 0, notices;
	uint32_t i, idle = 0;

	g_ut_tg = ut_attached(pq, g_ut_qp);
	a = ut_att(g_ut_tg);
	g_ut_iocb[0] = ut_iocb0;
	g_ut_iocb[1] = ut_iocb1;
	g_ut_iocb[2] = ut_iocb2;
	g_ut_io = calloc(UT_N, sizeof(*g_ut_io));
	SPDK_CU_ASSERT_FATAL(g_ut_io != NULL);
	g_ut_next = g_ut_out = g_ut_done = g_ut_bad = g_ut_enomem = g_ut_bad_enomem = 0;
	a->db_batch = 8;	/* doorbells inside long passes too */
	/* start one lap before the record ring index wraps 2^32 and 256 lines before the FETCHED count does: host and
	 * engine agree on these counts (the probe's line holds LAP 0, the lap now expects 1) */
	a->rhead = k->widx = 0u - IAU2_REC_LINES;
	a->fetched = k->fetched = k->sent = 0xFFFFFF00u;
	a->pos = a->rung = k->db = 2ull * 0xFFFFFF00u;
	*ut_reg64(g_ut_page[0], 0, IAU2_REG_DOORBELL) = a->pos;
	g_ut_depth = 128;
	while (g_ut_done < UT_N && it < 100000000ull) {
		it++;
		if (it % 20000 == 0) {
			g_ut_depth = depths[ut_rand() % SPDK_COUNTOF(depths)];
		}
		while (g_ut_next < UT_N && g_ut_out < g_ut_depth && ut_submit()) {
		}
		if (idle > 0) {	/* the engine stalls a while: the rings fill */
			idle--;
		} else {
			if (ut_rand() % 4096 == 0) {
				idle = ut_rand() % 600;
			}
			ut_core_fetch(0, 0, ut_rand() % 6);
			for (i = ut_rand() % 10; i > 0; i--) {
				if (g_ut_lh != g_ut_lt && (ut_rand() % 4 == 0 || g_ut_qh == g_ut_qt)) {
					g_ut_q[g_ut_qt++ % UT_Q] = g_ut_late[g_ut_lh++ % UT_Q];
				}
				ut_core_line(0, 0, 1 + ut_rand() % 4, ut_rand() & 1);
			}
		}
		ut_poll(g_ut_tg, cpqs[ut_rand() % SPDK_COUNTOF(cpqs)]);
	}
	notices = 0;
	for (i = 0; i < UT_N; i++) {
		notices += g_ut_io[i].calls != 1;
	}
	CU_ASSERT(g_ut_done == UT_N && notices == 0 && g_ut_bad == 0 && g_ut_next == UT_N);
	CU_ASSERT(g_ut_eng_errs == 0 && g_ut_overrun == 0 && g_ut_bad_enomem == 0 && g_ut_enomem > 0);
	CU_ASSERT(a->inflight == 0 && a->st.submitted == UT_N && k->ios == UT_N && a->st.cb_fallback == 0 &&
		  a->st.declined == 0);
	CU_ASSERT(a->st.records == k->records && a->st.busy == k->busy && a->st.exc == k->exc && k->exc > 0);
	CU_ASSERT(a->st.lines == k->lines && a->rhead == k->widx && a->rhead < 0u - IAU2_REC_LINES);	/* wrapped */
	CU_ASSERT(a->fetched == k->fetched && a->fetched < 0xFFFFFF00u && a->st.doorbells > 0);
	ut_flush(g_ut_tg);
	CU_ASSERT(g_ut_ctl[0] == a->xs.retries && g_ut_ctl[1] == a->xs.giveups && a->xs.retries > 0 && a->xs.giveups > 0);
	CU_ASSERT(ut_destroy(g_ut_tg) == 0);
	CU_ASSERT(g_iau2_cores == 0);
	free(g_ut_io);
	g_ut_io = NULL;
}

/* a list IO's final record finds its list through the attachment being polled (a per-core callback), on whatever
 * thread polls the group; two attachments on one thread both hold lists */
static void *
ut_poll_thread(void *arg)
{
	ut_poll(arg, 0);
	return NULL;
}

static void
test_iau2_ns_threads(void)
{
	struct nvme_pcie_qpair pq[2], pq2;
	struct spdk_nvme_qpair *qp[2], *q2;
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp), *tg2;
	struct nvme_iau2_att *a = ut_att(tg), *a2;
	static struct ut_sgl s0, s1;
	struct iau2_rec *l;
	pthread_t t;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	g_ut_ctrlr[0].flags = SPDK_NVME_CTRLR_SGL_SUPPORTED;
	tg2 = ut_group();
	q2 = ut_qpair(&pq2, &g_ut_ctrlr[0], 2, tg2);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], q2) == 0);
	a2 = ut_att(tg2);
	CU_ASSERT(a2->core == 1);
	s0 = (struct ut_sgl) { .n = 1, .addr = { 0x100000 }, .len = { 4096 }, .id = 0 };
	s1 = (struct ut_sgl) { .n = 1, .addr = { 0x200000 }, .len = { 4096 }, .id = 1 };
	CU_ASSERT(spdk_nvme_ns_cmd_readv(&g_ut_ns[0], qp[0], 1, 1, ut_cb_v, &s0, 0, ut_reset_sgl, ut_next_sge) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_readv(&g_ut_ns[0], q2, 2, 1, ut_cb_v, &s1, 0, ut_reset_sgl, ut_next_sge) == 0);
	CU_ASSERT(a->pos == 3 && a2->pos == 3 && g_ut_nsstock == 0 && g_ut_stock_submits == 0);
	CU_ASSERT(a->cb[a->desc[2].w0 >> 40 & 0xFF] == g_iau2_vld[0] && a2->cb[a2->desc[2].w0 >> 40 & 0xFF] == g_iau2_vld[1]);
	/* attachment 0's record, polled on another thread */
	g_ut_echo = UT_ECHO_PLAIN;
	ut_poll(tg, 0);
	ut_core_fetch(0, 0, 8);
	CU_ASSERT(ut_core_line(0, 0, 4, true) == 1);
	SPDK_CU_ASSERT_FATAL(pthread_create(&t, NULL, ut_poll_thread, tg) == 0);
	pthread_join(t, NULL);
	CU_ASSERT(g_ut_bound_calls[1000] == 1 && a->inflight == 0);
	/* attachment 1's record by hand (the fake engine answers IOs of core [0][0] only) */
	ut_poll(tg2, 0);
	l = &a2->rec[(size_t)(a2->rhead % IAU2_REC_LINES) * 4];
	l[0].cb_arg = a2->desc[2].cb_arg;
	l[0].cb_idx = (uint8_t)(a2->desc[2].w0 >> 40);
	__atomic_store_n(&l[0].flags, IAU2_RF_VALID, __ATOMIC_RELEASE);
	CU_ASSERT(ut_poll(tg2, 0) == 1 && g_ut_bound_calls[1001] == 1 && a2->inflight == 0);
	CU_ASSERT(ut_destroy(tg2) == 0 && ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

/* FN-1 traceability: read_ext / write_ext / readv_ext / writev_ext without a memory domain, an accel sequence or cdw13
 * take the same no-request descriptors as read / write / readv / writev; with one, the stock body */
static void
test_iau2_ns_ext(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct spdk_nvme_ns *n0 = &g_ut_ns[0];
	struct spdk_nvme_ns_cmd_ext_io_opts o = { .size = sizeof(o), .io_flags = SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS };
	struct spdk_nvme_ns_cmd_ext_io_opts od = { .size = sizeof(od), .memory_domain = (void *)0x1 };
	struct spdk_nvme_ns_cmd_ext_io_opts oc = { .size = sizeof(oc), .cdw13 = 3 };
	struct spdk_nvme_ns_cmd_ext_io_opts oa = { .size = sizeof(oa), .accel_sequence = (void *)0x1 };
	struct spdk_nvme_ns_cmd_ext_io_opts os = { .size = offsetof(struct spdk_nvme_ns_cmd_ext_io_opts, metadata) };
	static struct ut_sgl sv[4];
	struct iau2_desc *d = &a->desc[2];
	uint32_t i, xb, xv;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	g_ut_ctrlr[0].flags = SPDK_NVME_CTRLR_SGL_SUPPORTED;
	STAILQ_INSERT_HEAD(&qp[0]->free_req, &g_ut_req[0], stailq);	/* none may be taken */
	for (i = 0; i < 4; i++) {
		sv[i] = (struct ut_sgl) { .n = 1, .addr = { 0x100000 + i * 0x10000ull }, .len = { 4096 }, .id = i };
	}
	CU_ASSERT(spdk_nvme_ns_cmd_read_ext(n0, qp[0], (void *)0x30000, 5, 1, ut_cb_bound, (void *)0, NULL) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_write_ext(n0, qp[0], (void *)0x31000, 6, 2, ut_cb_bound, (void *)1, &o) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_readv_ext(n0, qp[0], 7, 1, ut_cb_v, &sv[0], ut_reset_sgl, ut_next_sge, NULL) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_writev_ext(n0, qp[0], 8, 1, ut_cb_v, &sv[1], ut_reset_sgl, ut_next_sge, &o) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_read_ext(n0, qp[0], (void *)0x32000, 9, 1, ut_cb_bound, (void *)2, &os) == 0);
	CU_ASSERT(g_ut_nsstock == 0 && g_ut_contig_calls == 0 && a->st.req == 0 && a->pos == 7 &&
		  STAILQ_FIRST(&qp[0]->free_req) == &g_ut_req[0] && qp[0]->num_outstanding_reqs == 0);
	xb = (uint32_t)iau2_cb_find(a, ut_cb_bound);
	xv = (uint32_t)iau2_cb_find(a, g_iau2_vld[a->core]);
	CU_ASSERT(d[0].w0 == iau2_host_w0(IAU2_OP_READ, 0, 0, 1, xb, 0) && d[0].lba == 5 && d[0].buf == 0x30000 &&
		  d[0].cb_arg == 0);
	CU_ASSERT(d[1].w0 == iau2_host_w0(IAU2_OP_WRITE, IAU2_F_FUA, 0, 2, xb, 0) && d[1].lba == 6 && d[1].buf == 0x31000);
	CU_ASSERT(d[2].w0 == iau2_host_w0(IAU2_OP_READ, IAU2_F_LIST, 0, 1, xv, 1) && d[2].lba == 7 &&
		  d[2].cb_arg == (uintptr_t)&sv[0]);
	CU_ASSERT(d[3].w0 == iau2_host_w0(IAU2_OP_WRITE, IAU2_F_LIST | IAU2_F_FUA, 0, 1, xv, 1) && d[3].lba == 8 &&
		  d[3].cb_arg == (uintptr_t)&sv[1]);
	CU_ASSERT(d[4].w0 == iau2_host_w0(IAU2_OP_READ, 0, 0, 1, xb, 0) && d[4].lba == 9);	/* a short opts: plain */
	/* a memory domain, cdw13, an accel sequence: the stock body */
	CU_ASSERT(spdk_nvme_ns_cmd_read_ext(n0, qp[0], (void *)0x30000, 5, 1, ut_cb_bound, NULL, &od) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_write_ext(n0, qp[0], (void *)0x30000, 5, 1, ut_cb_bound, NULL, &oc) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_readv_ext(n0, qp[0], 7, 1, ut_cb_v, &sv[2], ut_reset_sgl, ut_next_sge, &oa) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_writev_ext(n0, qp[0], 7, 1, ut_cb_v, &sv[3], ut_reset_sgl, ut_next_sge, &od) == 0);
	CU_ASSERT(g_ut_nsstock == 4 && a->pos == 7);
	/* not an IAU2 qpair: the stock bodies */
	qp[0]->iau2 = 0;
	CU_ASSERT(spdk_nvme_ns_cmd_read_ext(n0, qp[0], (void *)0x30000, 5, 1, ut_cb_bound, NULL, NULL) == 0);
	CU_ASSERT(spdk_nvme_ns_cmd_readv_ext(n0, qp[0], 7, 1, ut_cb_v, &sv[2], ut_reset_sgl, ut_next_sge, NULL) == 0);
	qp[0]->iau2 = 1;
	CU_ASSERT(g_ut_nsstock == 6 && a->pos == 7);
	g_ut_echo = UT_ECHO_PLAIN;
	CU_ASSERT(ut_drain(tg) == 5 && g_ut_bound_calls[0] == 1 && g_ut_bound_calls[1] == 1 && g_ut_bound_calls[2] == 1 &&
		  g_ut_bound_calls[1000] == 1 && g_ut_bound_calls[1001] == 1 && a->inflight == 0);
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

/* ---- tests: the exception slow path (Task 12b) */

/* the record line at the host's head: positions r[0 .. n - 1], position 0 last (the engine's order) */
static void
ut_put_line_at(struct nvme_iau2_att *a, uint32_t h, const struct iau2_rec *r, uint32_t n)
{
	struct iau2_rec *l = &a->rec[(size_t)(h % IAU2_REC_LINES) * 4];
	uint32_t i;

	for (i = 1; i < n; i++) {
		l[i] = r[i];
	}
	for (; i < 4; i++) {
		memset(&l[i], 0, sizeof(l[i]));
	}
	l[0].cb_arg = r[0].cb_arg;
	__atomic_store_n((uint64_t *)&l[0].cdw0, *(const uint64_t *)&r[0].cdw0 |
			 ((h / IAU2_REC_LINES) & 1 ? (uint64_t)IAU2_RF_LAP << 56 : 0), __ATOMIC_RELEASE);
}

/* a record line at the host's head */
static void
ut_put_line(struct nvme_iau2_att *a, const struct iau2_rec *r, uint32_t n)
{
	ut_put_line_at(a, a->rhead, r, n);
}

/* an exception's two positions: the record (cb_arg, status, cdw0, cb_idx) and the second position */
static void
ut_exc(struct iau2_rec r[2], uint64_t arg, uint16_t status, uint32_t cdw0, uint8_t idx, struct iau2_exc x)
{
	r[0] = (struct iau2_rec) { .cb_arg = arg, .cdw0 = cdw0, .status = status, .cb_idx = idx,
				   .flags = IAU2_RF_VALID | IAU2_RF_EXC };
	memcpy(&r[1], &x, sizeof(x));
}

/* BUSY: the descriptor at the named position (copied at the BUSY record: the line is not reused before) is held and
 * sent again at the next stock pass (a back-off: not at FETCHED records, not in the same poll), whatever the reason
 * (slots, queue room, the drive not up); without ring room at that pass, at a later one; no callback, the IO stays in
 * flight */
static void
test_iau2_busy_requeue(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct iau2_desc d3, d4;
	struct iau2_rec l[4];
	uint32_t i;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	for (i = 0; i < 3; i++) {	/* positions 2, 3, 4 */
		CU_ASSERT(ut_rw(qp[0], 0, (void *)0x10000, i, 1, ut_cb_bound, (void *)(uintptr_t)i, SPDK_NVME_OPC_READ, 0) == 0);
	}
	CU_ASSERT(ut_poll(tg, 0) == 0 && a->pos == 6 && a->rung == 6);
	ut_core_fetch(0, 0, 8);
	d3 = a->desc[3];
	d4 = a->desc[4];
	a->stock = 0;
	a->sweep = 0;
	/* IO 1 BUSY (slots short: status 0), IO 2 BUSY Namespace Not Ready (the drive is down), then FETCHED 3: both held,
	 * nothing sent at the FETCHED record or by this poll */
	ut_exc(&l[0], 1, 0, 0, 0, (struct iau2_exc) { .slot = IAU2_NONE, .kind = IAU2_X_BUSY, .line = 1, .half = 1 });
	ut_exc(&l[2], 2, UT_ST(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0, 0), 0, 0,
	       (struct iau2_exc) { .slot = IAU2_NONE, .kind = IAU2_X_BUSY, .line = 2, .half = 0 });
	ut_put_line(a, l, 4);
	l[0] = (struct iau2_rec) { .cdw0 = 3, .flags = IAU2_RF_VALID | IAU2_RF_FETCHED };
	CU_ASSERT(ut_poll(tg, 1) == 0 && a->rhead == 2);
	ut_put_line(a, l, 1);
	CU_ASSERT(ut_poll(tg, 1) == 0 && a->rhead == 3 && a->fetched == 3 && a->wq.n == 2 && a->rq.n == 0 &&
		  a->pos == 6 && a->st.busy == 2 && a->inflight == 3 && a->sweep == 2 && a->xs.resent == 0);
	a->desc[3].w0 = a->desc[4].w0 = 0xEE;	/* the copies were taken at the BUSY records */
	/* the sweep's stock pass sends both */
	for (i = 2; i < NVME_IAU2_SWEEP - 1; i++) {
		ut_poll(tg, 1);
	}
	CU_ASSERT(a->wq.n == 2 && a->pos == 6);
	ut_poll(tg, 1);
	CU_ASSERT(a->wq.n == 0 && a->pos == 8 && a->rung == 8 && a->xs.resent == 2 && a->inflight == 3);
	CU_ASSERT(memcmp(&a->desc[6], &d3, sizeof(d3)) == 0 && memcmp(&a->desc[7], &d4, sizeof(d4)) == 0);
	ut_core_fetch(0, 0, 8);
	/* IO 1 BUSY again: sent at the next stock pass that runs for another reason (here: a stock request out) */
	ut_exc(&l[0], 1, 0, 0, 0, (struct iau2_exc) { .slot = IAU2_NONE, .kind = IAU2_X_BUSY, .line = 3, .half = 0 });
	ut_put_line(a, l, 2);
	CU_ASSERT(ut_poll(tg, 1) == 0 && a->wq.n == 1 && a->pos == 8);
	a->stock = 1;
	CU_ASSERT(ut_poll(tg, 1) == 0 && a->wq.n == 0 && a->pos == 10 && memcmp(&a->desc[8], &d3, sizeof(d3)) == 0);
	ut_core_fetch(0, 0, 8);
	/* IO 2 BUSY again, no ring room at the stock pass: held, sent at a later one */
	ut_exc(&l[0], 2, 0, 0, 0, (struct iau2_exc) { .slot = IAU2_NONE, .kind = IAU2_X_BUSY, .line = 3, .half = 1 });
	ut_put_line(a, l, 2);
	a->fetched = (uint32_t)(a->pos >> 1) - IAU2_DESC_LINES;
	a->stock = 1;
	CU_ASSERT(ut_poll(tg, 1) == 0 && a->wq.n == 1 && a->pos == 10);
	a->fetched = (uint32_t)(a->pos >> 1);
	a->stock = 1;
	CU_ASSERT(ut_poll(tg, 1) == 0 && a->wq.n == 0 && a->pos == 12 && memcmp(&a->desc[10], &d4, sizeof(d4)) == 0 &&
		  a->xs.resent == 4);
	g_ut_core[0][0].sent = 3;	/* that FETCHED count went by hand */
	g_ut_core[0][0].widx = a->rhead;
	ut_flush(tg);
	CU_ASSERT(g_ut_ctl[0] == 0 && g_ut_core[0][0].ios == 3 + 4);	/* the IOs and 4 resends */
	/* the three IOs end, once each */
	l[0] = (struct iau2_rec) { .cb_arg = 0, .flags = IAU2_RF_VALID };
	l[1] = (struct iau2_rec) { .cb_arg = 1, .flags = IAU2_RF_VALID };
	l[2] = (struct iau2_rec) { .cb_arg = 2, .flags = IAU2_RF_VALID };
	ut_put_line(a, l, 3);
	g_ut_core[0][0].widx++;
	CU_ASSERT(ut_poll(tg, 0) == 3 && g_ut_bound_calls[0] == 1 && g_ut_bound_calls[1] == 1 && g_ut_bound_calls[2] == 1);
	CU_ASSERT(a->inflight == 0 && ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

static struct spdk_nvme_qpair *g_ut_tmo_qp;
static uint32_t g_ut_tmo_calls;
static uint16_t g_ut_tmo_cid;

static void
ut_tmo_cb(void *arg, struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_qpair *qpair, uint16_t cid)
{
	CU_ASSERT(arg == (void *)0x7E && ctrlr == &g_ut_ctrlr[0]);
	g_ut_tmo_calls++;
	g_ut_tmo_qp = qpair;
	g_ut_tmo_cid = cid;
}

/* one notice of slot 9, drive 0 at the host's head (notices, of them timeouts); the answer it wrote: its descriptor */
static struct iau2_desc
ut_notice(struct spdk_nvme_transport_poll_group *tg, uint8_t kind, uint64_t arg, uint16_t status, uint32_t cdw0,
	  uint8_t notices, uint8_t timeouts)
{
	struct nvme_iau2_att *a = ut_att(tg);
	struct iau2_rec l[2];
	uint64_t pos = a->pos;

	ut_exc(l, arg, status, cdw0, 0, (struct iau2_exc) { .slot = 9, .kind = kind, .drive = 0, .notices = notices,
		.timeouts = timeouts });
	ut_put_line(a, l, 2);
	CU_ASSERT(ut_poll(tg, 1) == 0 && a->pos == pos + 2);	/* no callback; the answer, padded */
	return a->desc[pos % (2 * IAU2_DESC_LINES)];
}

static int
ut_is(const struct iau2_desc *d, uint32_t op, uint16_t status, uint32_t cdw0)
{
	return (d->w0 & 0xFF) == op && (d->w0 >> 16 & 0x7F) == 0 && (uint16_t)(d->w0 >> 24) == status && d->lba == 9 &&
	       d->buf == cdw0;
}

/* SPDK's policy on notices: ERROR retried while nvme_completion_is_retry() and the error retries (notices - timeouts
 * - 1) stay below transport_retry_count, else GIVEUP with its status and cdw0 (a TIMEOUT uses up no error retry);
 * TIMEOUT: the timeout callback once per IO and RETRY, or RETRY up to the count, then GIVEUP Command Abort Requested;
 * a list stays held over a notice */
static void
test_iau2_notice_policy(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct spdk_nvme_ctrlr_process proc;
	static struct ut_sgl sv;
	struct iau2_desc d;
	uint16_t nnr = UT_ST(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0, 0), ab = UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 1);
	uint32_t n, lfree;

	g_ut_is_retry = ut_is_retry_spdk;
	g_ut_ctrlr[0].flags = SPDK_NVME_CTRLR_SGL_SUPPORTED;
	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	sv = (struct ut_sgl) { .n = 1, .addr = { 0x100000 }, .len = { 4096 }, .id = 0 };
	CU_ASSERT(spdk_nvme_ns_cmd_readv(&g_ut_ns[0], qp[0], 1, 1, ut_cb_v, &sv, 0, ut_reset_sgl, ut_next_sge) == 0);
	CU_ASSERT(ut_poll(tg, 0) == 0);
	ut_core_fetch(0, 0, 8);
	lfree = a->lfree;
	for (n = 1; n <= 5; n++) {	/* Namespace Not Ready: retried 4 times (SPDK_NVME_DEFAULT_RETRY_COUNT) */
		d = ut_notice(tg, IAU2_X_ERROR, (uintptr_t)&sv, nnr, 0xE0 + n, (uint8_t)n, 0);
		CU_ASSERT(n < 5 ? ut_is(&d, IAU2_OP_RETRY, 0, 0) : ut_is(&d, IAU2_OP_GIVEUP, nnr, 0xE5));
		ut_core_fetch(0, 0, 8);
	}
	CU_ASSERT(a->lfree == lfree && *iau2_lfind(a, &sv) != 0 && g_ut_bound_calls[1000] == 0 && a->inflight == 1);
	CU_ASSERT(a->xs.retries == 4 && a->xs.giveups == 1 && a->st.exc == 5);
	/* not retryable: a media error, Namespace Not Ready with DNR, a retryable one with the count 0 */
	d = ut_notice(tg, IAU2_X_ERROR, 7, UT_ST(SPDK_NVME_SC_UNRECOVERED_READ_ERROR, SPDK_NVME_SCT_MEDIA_ERROR, 0), 3, 1,
		      0);
	CU_ASSERT(ut_is(&d, IAU2_OP_GIVEUP, UT_ST(SPDK_NVME_SC_UNRECOVERED_READ_ERROR, SPDK_NVME_SCT_MEDIA_ERROR, 0), 3));
	d = ut_notice(tg, IAU2_X_ERROR, 7, UT_ST(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0, 1), 0, 1, 0);
	CU_ASSERT(ut_is(&d, IAU2_OP_GIVEUP, UT_ST(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0, 1), 0));
	d = ut_notice(tg, IAU2_X_ERROR, 7, UT_ST(SPDK_NVME_SC_INTERNAL_PATH_ERROR, SPDK_NVME_SCT_PATH, 0), 0, 1, 0);
	CU_ASSERT(ut_is(&d, IAU2_OP_RETRY, 0, 0));
	g_ut_ctrlr[0].opts.transport_retry_count = 0;
	d = ut_notice(tg, IAU2_X_ERROR, 7, nnr, 0, 1, 0);
	CU_ASSERT(ut_is(&d, IAU2_OP_GIVEUP, nnr, 0));
	g_ut_ctrlr[0].opts.transport_retry_count = SPDK_NVME_DEFAULT_RETRY_COUNT;
	ut_core_fetch(0, 0, 8);
	/* TIMEOUT without a timeout callback: RETRY 4 times, then Command Abort Requested */
	for (n = 1; n <= 5; n++) {
		d = ut_notice(tg, IAU2_X_TIMEOUT, 7, 0, 0, (uint8_t)n, (uint8_t)n);
		CU_ASSERT(n < 5 ? ut_is(&d, IAU2_OP_RETRY, 0, 0) : ut_is(&d, IAU2_OP_GIVEUP, ab, 0));
		ut_core_fetch(0, 0, 8);
	}
	/* two TIMEOUTs, then retryable errors: 4 error retries still (notices 3 .. 6), the 5th error ends it */
	for (n = 3; n <= 7; n++) {
		d = ut_notice(tg, IAU2_X_ERROR, 7, nnr, n, (uint8_t)n, 2);
		CU_ASSERT(n < 7 ? ut_is(&d, IAU2_OP_RETRY, 0, 0) : ut_is(&d, IAU2_OP_GIVEUP, nnr, 7));
		ut_core_fetch(0, 0, 8);
	}
	/* with one: called once per IO, at its first TIMEOUT (cid = the slot, the group's qpair of that controller), RETRY
	 * however many */
	memset(&proc, 0, sizeof(proc));
	proc.timeout_cb_fn = ut_tmo_cb;
	proc.timeout_cb_arg = (void *)0x7E;
	MOCK_SET(nvme_ctrlr_get_current_process, &proc);
	g_ut_ctrlr[0].timeout_enabled = true;
	STAILQ_INSERT_TAIL(&tg->connected_qpairs, qp[1], poll_group_stailq);
	STAILQ_INSERT_TAIL(&tg->connected_qpairs, qp[0], poll_group_stailq);
	for (n = 1; n <= 4; n++) {	/* the handler itself: a poll's stock pass would poll these fake qpairs */
		/* one IO's TIMEOUTs 1, 2, 9 (an ERROR between: notices 2 .. 10), then another IO's first */
		struct iau2_exc x = { .slot = 9, .kind = IAU2_X_TIMEOUT, .drive = 0, .notices = n < 4 ? 1 + n * n : 1,
			.timeouts = n == 1 ? 1 : n == 2 ? 2 : n == 3 ? 9 : 1 };
		uint64_t pos = a->pos;

		iau2_answer_notice(a, &x, 0);
		d = a->desc[pos % (2 * IAU2_DESC_LINES)];
		CU_ASSERT(ut_is(&d, IAU2_OP_RETRY, 0, 0) && g_ut_tmo_calls == (n < 4 ? 1 : 2) && g_ut_tmo_cid == 9 &&
			  g_ut_tmo_qp == qp[0]);
	}
	STAILQ_INIT(&tg->connected_qpairs);
	CU_ASSERT(ut_poll(tg, 1) == 0);	/* its doorbell */
	g_ut_ctrlr[0].timeout_enabled = false;
	MOCK_CLEAR(nvme_ctrlr_get_current_process);
	ut_core_fetch(0, 0, 8);
	/* an answer without ring room is held, then sent at the FETCHED record */
	a->fetched = (uint32_t)(a->pos >> 1) - IAU2_DESC_LINES;
	{
		struct iau2_rec l[3];
		uint64_t pos = a->pos;

		ut_exc(l, 7, nnr, 0, 0, (struct iau2_exc) { .slot = 9, .kind = IAU2_X_ERROR, .notices = 1 });
		l[2] = (struct iau2_rec) { .cdw0 = (uint32_t)(pos >> 1), .flags = IAU2_RF_VALID | IAU2_RF_FETCHED };
		ut_put_line(a, l, 3);
		CU_ASSERT(ut_poll(tg, 1) == 0 && a->rq.n == 0 && a->pos == pos + 2 &&
			  ut_is(&a->desc[pos % (2 * IAU2_DESC_LINES)], IAU2_OP_RETRY, 0, 0));
		g_ut_core[0][0].sent = (uint32_t)(pos >> 1);
	}
	/* the IO ends: its list back, its callback once */
	g_ut_core[0][0].widx = a->rhead;
	ut_flush(tg);
	{
		struct iau2_rec l = { .cb_arg = (uintptr_t)&sv, .cb_idx = (uint8_t)(a->desc[2].w0 >> 40), .flags = IAU2_RF_VALID };

		ut_put_line(a, &l, 1);
		g_ut_core[0][0].widx++;
	}
	CU_ASSERT(ut_poll(tg, 0) == 1 && g_ut_bound_calls[1000] == 1 && a->inflight == 0 && *iau2_lfind(a, &sv) == 0);
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

static uint32_t g_ut_ab_calls;
static struct spdk_nvme_cpl g_ut_ab_cpl;

static void
ut_ab_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	CU_ASSERT(arg == (void *)0xAB);
	g_ut_ab_calls++;
	g_ut_ab_cpl = *cpl;
}

/* spdk_nvme_ctrlr_cmd_abort_ext() on an IAU2 qpair: one ABORT by the cookie for the qpair's drive (its answer to the
 * abort's callback, cdw0 bit 0 as NVMe Abort's); a held IO with that cookie is ended in the host; -ENOMEM at a full
 * abort table */
static void
test_iau2_abort_ext(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct iau2_desc *d;
	struct iau2_rec l[4];
	uint64_t pr, pa[2];
	uint32_t i;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	CU_ASSERT(nvme_iau2_cmd_abort_ext(&g_ut_ctrlr[1], qp[1], (void *)0x55, ut_ab_cb, (void *)0xAB) == 0);
	d = &a->desc[2];
	CU_ASSERT((d->w0 & 0xFF) == IAU2_OP_ABORT && (d->w0 >> 16 & 0x7F) == 1 && d->cb_arg == 0x55 &&
		  d->buf == (uintptr_t)&a->ab[0] && a->cb[d->w0 >> 40 & 0xFF] == iau2_abort_done && a->inflight == 1);
	CU_ASSERT(g_ut_queued_abort_calls == 1 && a->xs.aborts == 1);
	ut_poll(tg, 0);
	ut_core_fetch(0, 0, 8);
	l[0] = (struct iau2_rec) { .cb_arg = d->buf, .cdw0 = 1, .cb_idx = (uint8_t)(d->w0 >> 40), .flags = IAU2_RF_VALID };
	ut_put_line(a, l, 1);
	CU_ASSERT(ut_poll(tg, 0) == 1 && g_ut_ab_calls == 1 && g_ut_ab_cpl.cdw0 == 1 && a->inflight == 0 && !a->ab[0].busy);
	/* an IO held after its BUSY, with that cookie, and a request-path one (a pass-through) whose request's callback
	 * argument is another cookie: their callbacks (Command Abort Requested, DNR) at the next poll (the stock pass), and
	 * each abort reports one cancelled whatever the IAU's answer says */
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x10000, 3, 1, ut_cb_bound, (void *)(uintptr_t)5, SPDK_NVME_OPC_READ, 0) == 0);
	pr = a->pos;
	CU_ASSERT(ut_sub(ut_req(qp[0], 7, 0x81, NULL, 0, 0, 0)) == 0 && a->st.req == 1);
	ut_poll(tg, 0);
	ut_core_fetch(0, 0, 8);
	ut_exc(&l[0], 5, 0, 0, 0, (struct iau2_exc) { .slot = IAU2_NONE, .kind = IAU2_X_BUSY, .line = 2, .half = 0 });
	ut_exc(&l[2], (uintptr_t)&g_ut_req[7], UT_ST(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0, 0), 0, 0,
	       (struct iau2_exc) { .slot = IAU2_NONE, .kind = IAU2_X_BUSY, .line = (uint32_t)(pr / 2), .half = pr % 2 });
	a->stock = 0;
	a->sweep = 0;
	ut_put_line(a, l, 4);
	CU_ASSERT(ut_poll(tg, 1) == 0 && a->wq.n == 2 && a->inflight == 2);
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;
	g_ut_queued_aborts = 1;	/* and one queued request with cookie 5 */
	pa[0] = a->pos;
	CU_ASSERT(nvme_iau2_cmd_abort_ext(&g_ut_ctrlr[0], qp[0], (void *)5, ut_ab_cb, (void *)0xAB) == 0);
	g_ut_queued_aborts = 0;
	pa[1] = a->pos;
	CU_ASSERT(nvme_iau2_cmd_abort_ext(&g_ut_ctrlr[0], qp[0], (void *)7, ut_ab_cb, (void *)0xAB) == 0);
	CU_ASSERT(a->ab[0].cancelled == 2 && a->ab[1].cancelled == 1 && a->inflight == 4);
	CU_ASSERT(ut_poll(tg, 0) == 0 && g_ut_bound_calls[5] == 1 && g_ut_bound_st[5] == UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 1));
	CU_ASSERT(g_ut_bound_calls[7] == 1 && g_ut_bound_st[7] == UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 1));
	CU_ASSERT(a->wq.n == 0 && a->xs.resent == 0 && a->inflight == 2 && a->xs.cancelled == 3);
	ut_core_fetch(0, 0, 8);
	for (i = 0; i < 2; i++) {
		d = &a->desc[pa[i] % (2 * IAU2_DESC_LINES)];
		CU_ASSERT((d->w0 & 0xFF) == IAU2_OP_ABORT && d->cb_arg == (i ? 7u : 5u));
		l[i] = (struct iau2_rec) { .cb_arg = d->buf, .cdw0 = 1, .cb_idx = (uint8_t)(d->w0 >> 40), .flags = IAU2_RF_VALID };
	}
	ut_put_line(a, l, 2);
	CU_ASSERT(ut_poll(tg, 0) == 2 && g_ut_ab_calls == 3 && g_ut_ab_cpl.cdw0 == 0 && a->inflight == 0);
	/* the table: NVME_IAU2_ABORTS in flight, then -ENOMEM */
	for (i = 0; i < NVME_IAU2_ABORTS; i++) {
		CU_ASSERT(nvme_iau2_cmd_abort_ext(&g_ut_ctrlr[0], qp[0], (void *)9, ut_ab_cb, (void *)0xAB) == 0);
	}
	CU_ASSERT(nvme_iau2_cmd_abort_ext(&g_ut_ctrlr[0], qp[0], (void *)9, ut_ab_cb, (void *)0xAB) == -ENOMEM);
	g_ut_core[0][0].widx = a->rhead;
	g_ut_echo = UT_ECHO_COUNT;
	ut_flush(tg);
	CU_ASSERT(g_ut_ctl[2] == 3 + NVME_IAU2_ABORTS);
	for (i = 0; i < NVME_IAU2_ABORTS; i++) {
		l[0] = (struct iau2_rec) { .cb_arg = (uintptr_t)&a->ab[i], .cdw0 = 1, .cb_idx = a->abort_idx1 - 1,
					   .flags = IAU2_RF_VALID };
		ut_put_line(a, l, 1);
		g_ut_core[0][0].widx++;
		ut_poll(tg, 0);
	}
	CU_ASSERT(g_ut_ab_calls == 3 + NVME_IAU2_ABORTS && a->inflight == 0);
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

/* ---- Task 12c: held answers, controller reset and failure, IO qpair disconnect */

/* an answer without ring room waits counted in inflight (+1 at the hold, -1 into the ring), also after its IO's final
 * record went first: held answers stay within twice the in-flight bound, and the group's destroy waits for them */
static void
test_iau2_held_answer(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct iau2_rec l[4];
	uint64_t pos;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x10000, 1, 1, ut_cb_bound, (void *)(uintptr_t)1, SPDK_NVME_OPC_READ, 0) == 0);
	CU_ASSERT(ut_poll(tg, 0) == 0 && a->inflight == 1);
	ut_core_fetch(0, 0, 8);
	pos = a->pos;
	a->fetched = (uint32_t)(a->pos >> 1) - IAU2_DESC_LINES;	/* no ring room */
	/* a TIMEOUT notice (no timeout callback: RETRY, held), then the late completion: the IO's final record */
	ut_exc(&l[0], 1, 0, 0, 0, (struct iau2_exc) { .slot = 9, .kind = IAU2_X_TIMEOUT, .notices = 1, .timeouts = 1 });
	l[2] = (struct iau2_rec) { .cb_arg = 1, .cdw0 = 5, .flags = IAU2_RF_VALID };
	ut_put_line(a, l, 3);
	CU_ASSERT(ut_poll(tg, 0) == 1 && g_ut_bound_calls[1] == 1 && a->rq.n == 1 && a->pos == pos);
	CU_ASSERT(a->inflight == 1);	/* the held RETRY */
	if (ut_destroy(tg) != -EBUSY) {	/* a DETACH now would leave the slot held in the IAU */
		CU_FAIL("the group was destroyed with an answer held");
		return;
	}
	a->fetched = (uint32_t)(a->pos >> 1);	/* room: the next stock pass sends it */
	CU_ASSERT(ut_poll(tg, 0) == 0 && a->rq.n == 0 && a->pos == pos + 2 && a->inflight == 0);
	CU_ASSERT(ut_is(&a->desc[pos % (2 * IAU2_DESC_LINES)], IAU2_OP_RETRY, 0, 0));
	g_ut_core[0][0].widx = a->rhead;
	ut_flush(tg);
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

static struct spdk_nvme_qpair g_ut_adm;	/* the admin queue (id 0) of the controller being reset */

/* the admin queue's disconnect as nvme_ctrlr_disconnect() (a reset's start) or nvme_ctrlr_fail() calls it */
static void
ut_admin_disconnect(uint32_t c, bool failed)
{
	memset(&g_ut_adm, 0, sizeof(g_ut_adm));
	g_ut_adm.ctrlr = &g_ut_ctrlr[c];
	g_ut_ctrlr[c].is_failed = failed;
	g_ut_ctrlr[c].is_disconnecting = !failed;
	g_ut_ctrlr[c].is_resetting = !failed;
	g_ut_ops.ctrlr_disconnect_qpair(&g_ut_ctrlr[c], &g_ut_adm);
}

/* IOs 1, 2 to drive 0 and 3 to drive 1 (positions 2-4), 2 and 3 refused BUSY and held; qp[0], qp[1] in the group's
 * connected list (the stock pass aborts their queued requests), qp[0] controller 0's active qpair */
static void
ut_rst_ios(struct spdk_nvme_transport_poll_group *tg, struct spdk_nvme_qpair *qp[2])
{
	struct nvme_iau2_att *a = ut_att(tg);
	struct iau2_rec l[4];
	uint32_t i;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	for (i = 1; i <= 3; i++) {
		CU_ASSERT(ut_rw(qp[i == 3], i == 3, (void *)0x10000, i, 1, ut_cb_bound, (void *)(uintptr_t)i,
				SPDK_NVME_OPC_READ, 0) == 0);
	}
	CU_ASSERT(ut_poll(tg, 0) == 0 && a->pos == 6);
	ut_core_fetch(0, 0, 8);
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;	/* the test writes the records */
	ut_exc(&l[0], 2, 0, 0, 0, (struct iau2_exc) { .slot = IAU2_NONE, .kind = IAU2_X_BUSY, .line = 1, .half = 1 });
	ut_exc(&l[2], 3, 0, 0, 0, (struct iau2_exc) { .slot = IAU2_NONE, .kind = IAU2_X_BUSY, .line = 2, .half = 0 });
	a->stock = 0;
	a->sweep = 0;
	ut_put_line(a, l, 4);
	CU_ASSERT(ut_poll(tg, 1) == 0 && a->wq.n == 2 && a->inflight == 3);
	STAILQ_INSERT_TAIL(&tg->connected_qpairs, qp[0], poll_group_stailq);
	STAILQ_INSERT_TAIL(&tg->connected_qpairs, qp[1], poll_group_stailq);
	TAILQ_INIT(&g_ut_ctrlr[0].active_io_qpairs);
	TAILQ_INSERT_TAIL(&g_ut_ctrlr[0].active_io_qpairs, qp[0], tailq);
	a->stock = 1;	/* from here every poll has a stock pass (the listed qpairs are not enabled) */
}

/* ut_rst_ios(), then spdk_nvme_ctrlr_reset() of controller 0: at its start the stock pass sends DRIVE_DOWN (position
 * *pd) and IO 3 again (another drive), IO 2 is held; the reconnect creates the window queues again (the same qids)
 * and reads the namespace again (512 B blocks now). -1 when no DRIVE_DOWN went */
static int
ut_rst_setup(struct spdk_nvme_transport_poll_group *tg, struct spdk_nvme_qpair *qp[2], uint64_t *pd)
{
	struct nvme_iau2_att *a = ut_att(tg);
	uint32_t nadmin = g_ut_nadmin;
	int32_t qid = g_ut_next_qid;
	const struct iau2_desc *d;

	ut_rst_ios(tg, qp);
	ut_admin_disconnect(0, false);
	CU_ASSERT(g_ut_stock_disconnects == 1);
	*pd = a->pos;
	CU_ASSERT(ut_poll(tg, 1) == 0);
	d = &a->desc[*pd % (2 * IAU2_DESC_LINES)];
	if ((d->w0 & 0xFF) != IAU2_OP_DRIVE_DOWN) {
		CU_FAIL("no DRIVE_DOWN at the reset's start");
		return -1;
	}
	CU_ASSERT((d->w0 >> 16 & 0x7F) == 0 && a->desc[(*pd + 1) % (2 * IAU2_DESC_LINES)].cb_arg == 3);
	CU_ASSERT(a->wq.n == 1 && a->xs.resent == 1 && a->xs.drvcmds == 1 && a->inflight == 4);
	ut_core_fetch(0, 0, 8);
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;
	g_ut_ctrlr[0].is_disconnecting = false;
	g_ut_ns[0].sector_size = g_ut_ns[0].extended_lba_size = 512;
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qp[0]) == 0);
	g_ut_ctrlr[0].is_resetting = false;
	CU_ASSERT(g_ut_nadmin == nadmin + 4 && g_ut_next_qid == qid);
	ut_check_drive_cmds(nadmin, 0, 10);
	CU_ASSERT(g_iau2_drive[0].bs == 512 && g_ut_ns[0].iau2_drive1 == 1);
	return 0;
}

/* a record line of drive command answers (positions p[0..n-1] of the ring, cdw0 1, status st[i]) and up to 4 - n more
 * records r[] */
static void
ut_cmd_answers(struct nvme_iau2_att *a, const uint64_t *p, const uint16_t *st, uint32_t n, const struct iau2_rec *r,
	       uint32_t m)
{
	struct iau2_rec l[4];
	const struct iau2_desc *d;
	uint32_t i;

	for (i = 0; i < n; i++) {
		d = &a->desc[p[i] % (2 * IAU2_DESC_LINES)];
		l[i] = (struct iau2_rec) { .cb_arg = d->buf, .cdw0 = 1, .status = st[i], .cb_idx = (uint8_t)(d->w0 >> 40),
					   .flags = IAU2_RF_VALID };
	}
	memcpy(&l[n], r, m * sizeof(*r));
	ut_put_line(a, l, n + m);
}

/* the drive's IOs end: IO 3's record, a new IO to drive 0 goes to the IAU at once and ends, the group goes */
static void
ut_rst_end(struct spdk_nvme_transport_poll_group *tg, struct spdk_nvme_qpair *qp[2])
{
	struct nvme_iau2_att *a = ut_att(tg);
	struct iau2_rec l = { .cb_arg = 3, .flags = IAU2_RF_VALID };
	uint64_t pos;

	ut_put_line(a, &l, 1);
	CU_ASSERT(ut_poll(tg, 0) == 1 && g_ut_bound_calls[3] == 1 && g_ut_bound_st[3] == 0 && a->inflight == 0);
	pos = a->pos;
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x10000, 7, 1, ut_cb_bound, (void *)(uintptr_t)7, SPDK_NVME_OPC_READ, 0) == 0);
	CU_ASSERT(a->pos == pos + 1 && a->inflight == 1);
	l.cb_arg = 7;
	ut_put_line(a, &l, 1);
	CU_ASSERT(ut_poll(tg, 0) == 1 && g_ut_bound_calls[7] == 1 && a->inflight == 0);
	STAILQ_INIT(&tg->connected_qpairs);
	g_ut_core[0][0].widx = a->rhead;
	g_ut_core[0][0].sent = a->fetched;	/* the engine reports its count again */
	ut_flush(tg);
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

/* spdk_nvme_ctrlr_reset() in the default mode (SPDK_IAU2_RESET=giveup): DRIVE_GIVEUP_ALL with native SPDK's status for
 * an outstanding command (Aborted - By Request, the qpairs' abort_dnr), the held IO ends with a queued request's
 * (Aborted - SQ Deletion), the drive's qpairs' queued requests are aborted (not another controller's); every callback
 * once */
static void
test_iau2_reset_giveup(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	uint16_t ab = UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 0), st[2] = { 0, 0 };
	struct iau2_rec r[2];
	const struct iau2_desc *d;
	uint64_t p[2];

	if (ut_rst_setup(tg, qp, &p[0]) != 0) {
		return;
	}
	p[1] = a->pos;
	CU_ASSERT(ut_poll(tg, 1) == 0);
	d = &a->desc[p[1] % (2 * IAU2_DESC_LINES)];
	CU_ASSERT((d->w0 & 0xFF) == IAU2_OP_DRIVE_GIVEUP_ALL && (d->w0 >> 16 & 0x7F) == 0 && (uint16_t)(d->w0 >> 24) == ab);
	CU_ASSERT(g_ut_bound_calls[2] == 1 && g_ut_bound_st[2] == UT_ST(SPDK_NVME_SC_ABORTED_SQ_DELETION, 0, 0));
	CU_ASSERT(a->xs.ended == 1 && a->wq.n == 0 && g_ut_qabort[0] == 1 && g_ut_qabort[1] == 0 && a->inflight == 4);
	/* and their own queues' outstanding trackers, as PCIe's re-enable does (review item 7) */
	CU_ASSERT(g_ut_trabort[0] == 1 && g_ut_trabort[1] == 0);
	ut_core_fetch(0, 0, 8);
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;
	/* the IAU: both answers, IO 1's give-up (an ABORTED exception with the descriptor's status) */
	ut_exc(r, 1, ab, 0, 0, (struct iau2_exc) { .slot = 4, .kind = IAU2_X_ABORTED, .drive = 0 });
	ut_cmd_answers(a, p, st, 2, r, 2);
	CU_ASSERT(ut_poll(tg, 0) == 3 && g_ut_bound_calls[1] == 1 && g_ut_bound_st[1] == ab && a->inflight == 1);
	ut_rst_end(tg, qp);
}

/* SPDK_IAU2_RESET=retry: DRIVE_RETRY_ALL, the held IO sent after it, no queued request aborted; the IAU resends its
 * IOs, which end with their own status */
static void
test_iau2_reset_retry(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	uint16_t st[2] = { 0, 0 };
	struct iau2_rec r[2] = { { .cb_arg = 1, .cdw0 = 11, .flags = IAU2_RF_VALID },
		{ .cb_arg = 2, .cdw0 = 12, .flags = IAU2_RF_VALID } };
	const struct iau2_desc *d;
	uint64_t p[2];

	g_nvme_iau_cfg.iau2_reset = 1;
	if (ut_rst_setup(tg, qp, &p[0]) != 0) {
		return;
	}
	p[1] = a->pos;
	CU_ASSERT(ut_poll(tg, 1) == 0);
	d = &a->desc[p[1] % (2 * IAU2_DESC_LINES)];
	CU_ASSERT((d->w0 & 0xFF) == IAU2_OP_DRIVE_RETRY_ALL && (d->w0 >> 16 & 0x7F) == 0 && (uint16_t)(d->w0 >> 24) == 0);
	CU_ASSERT(a->desc[(p[1] + 1) % (2 * IAU2_DESC_LINES)].cb_arg == 2 && a->wq.n == 0 && a->xs.resent == 2);
	CU_ASSERT(g_ut_bound_calls[2] == 0 && a->xs.ended == 0 && g_ut_qabort[0] == 0 && a->inflight == 5);
	CU_ASSERT(g_ut_trabort[0] == 1 && g_ut_trabort[1] == 0);	/* the deleted stock queue's trackers cannot survive */
	ut_core_fetch(0, 0, 8);
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;
	ut_cmd_answers(a, p, st, 2, r, 2);
	CU_ASSERT(ut_poll(tg, 0) == 4 && g_ut_bound_calls[1] == 1 && g_ut_bound_st[1] == 0 && g_ut_bound_calls[2] == 1 &&
		  g_ut_bound_st[2] == 0 && a->inflight == 1);
	ut_rst_end(tg, qp);
}

/* a refused DRIVE_RETRY_ALL (Command Sequence Error: the IAU did not see the queues created again) is followed by the
 * dead drive's give-up (Aborted - By Request, DNR); the drive's IOs refused meanwhile end in the host */
static void
test_iau2_reset_refused(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	uint16_t abd = UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 1), sqd = UT_ST(SPDK_NVME_SC_ABORTED_SQ_DELETION, 0, 0);
	uint16_t st[2] = { 0, UT_ST(SPDK_NVME_SC_COMMAND_SEQUENCE_ERROR, 0, 1) };
	struct iau2_rec r[2];
	const struct iau2_desc *d;
	uint64_t p[2];

	g_nvme_iau_cfg.iau2_reset = 1;
	if (ut_rst_setup(tg, qp, &p[0]) != 0) {
		return;
	}
	p[1] = a->pos;
	CU_ASSERT(ut_poll(tg, 1) == 0 && (a->desc[p[1] % (2 * IAU2_DESC_LINES)].w0 & 0xFF) == IAU2_OP_DRIVE_RETRY_ALL);
	ut_core_fetch(0, 0, 8);
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;
	/* refused; IO 2, sent after it, BUSY again (the drive is still down in the IAU): the same poll's stock pass sends
	 * the give-up and ends IO 2 */
	ut_exc(r, 2, UT_ST(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0, 0), 0, 0, (struct iau2_exc) { .slot = IAU2_NONE,
		.kind = IAU2_X_BUSY, .line = (uint32_t)((p[1] + 1) / 2), .half = (p[1] + 1) % 2 });
	ut_cmd_answers(a, p, st, 2, r, 2);
	p[0] = a->pos;
	CU_ASSERT(ut_poll(tg, 0) == 2);
	d = &a->desc[p[0] % (2 * IAU2_DESC_LINES)];
	CU_ASSERT((d->w0 & 0xFF) == IAU2_OP_DRIVE_GIVEUP_ALL && (uint16_t)(d->w0 >> 24) == abd);
	CU_ASSERT(g_ut_bound_calls[2] == 1 && g_ut_bound_st[2] == sqd && a->wq.n == 0 && a->inflight == 3);
	ut_core_fetch(0, 0, 8);
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;
	r[0] = (struct iau2_rec) { .cb_arg = 1, .status = abd, .flags = IAU2_RF_VALID };	/* a dead give-up: plain */
	st[0] = 0;
	ut_cmd_answers(a, p, st, 1, r, 1);
	CU_ASSERT(ut_poll(tg, 0) == 2 && g_ut_bound_calls[1] == 1 && g_ut_bound_st[1] == abd && a->inflight == 1);
	/* dead until the next reset: the drive's IOs take the stock body (review item 6), not the IAU */
	p[0] = a->pos;
	CU_ASSERT(g_ut_ns[0].iau2_drive1 == 0 && g_iau2_drive[0].nsid == 0);
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x10000, 8, 1, ut_cb_bound, (void *)(uintptr_t)8, SPDK_NVME_OPC_READ, 0) == 0);
	CU_ASSERT(g_ut_contig_calls == 1 && a->pos == p[0] && g_ut_bound_calls[8] == 0);
	r[0] = (struct iau2_rec) { .cb_arg = 3, .flags = IAU2_RF_VALID };
	ut_put_line(a, r, 1);
	CU_ASSERT(ut_poll(tg, 0) == 1 && g_ut_bound_calls[3] == 1 && a->inflight == 0);
	STAILQ_INIT(&tg->connected_qpairs);
	g_ut_core[0][0].widx = a->rhead;
	g_ut_core[0][0].sent = a->fetched;	/* the engine reports its count again */
	ut_flush(tg);
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

/* nvme_ctrlr_fail() (the admin queue's disconnect while is_failed): DRIVE_DOWN and the dead drive's DRIVE_GIVEUP_ALL
 * in one stock pass, with the status of a failed controller's outstanding command at its qpair's delete (Aborted - By
 * Request, DNR); the held IO and the queued requests end as queued requests (Aborted - SQ Deletion); another drive's
 * held IO goes */
static void
test_iau2_dead(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	uint16_t abd = UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 1), st[2] = { 0, 0 };
	struct iau2_rec r = { .cb_arg = 1, .status = abd, .flags = IAU2_RF_VALID };
	const struct iau2_desc *d;
	uint64_t p[2];

	ut_rst_ios(tg, qp);
	ut_admin_disconnect(0, true);
	p[0] = a->pos;
	p[1] = p[0] + 1;
	CU_ASSERT(ut_poll(tg, 1) == 0 && g_ut_stock_disconnects == 1);
	d = &a->desc[p[0] % (2 * IAU2_DESC_LINES)];
	CU_ASSERT((d->w0 & 0xFF) == IAU2_OP_DRIVE_DOWN && (d->w0 >> 16 & 0x7F) == 0);
	d = &a->desc[p[1] % (2 * IAU2_DESC_LINES)];
	CU_ASSERT((d->w0 & 0xFF) == IAU2_OP_DRIVE_GIVEUP_ALL && (uint16_t)(d->w0 >> 24) == abd);
	CU_ASSERT(a->desc[(p[0] + 2) % (2 * IAU2_DESC_LINES)].cb_arg == 3 && a->wq.n == 0);
	CU_ASSERT(g_ut_bound_calls[2] == 1 && g_ut_bound_st[2] == UT_ST(SPDK_NVME_SC_ABORTED_SQ_DELETION, 0, 0));
	CU_ASSERT(g_ut_qabort[0] == 1 && g_ut_qabort[1] == 0 && a->xs.ended == 1 && a->xs.drvcmds == 2);
	CU_ASSERT(g_ut_trabort[0] == 0);	/* a failed controller's trackers end at its qpairs' delete, as native */
	/* the drive's namespace unmarked: its IOs take the stock bodies, which refuse a failed controller (-ENXIO), the
	 * request path too (review item 6) */
	CU_ASSERT(g_ut_ns[0].iau2_drive1 == 0 && g_iau2_drive[0].nsid == 0);
	p[1] = a->pos;
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x10000, 8, 1, ut_cb_bound, (void *)(uintptr_t)8, SPDK_NVME_OPC_READ, 0) ==
		  -ENXIO);
	CU_ASSERT(spdk_nvme_ns_cmd_flush(&g_ut_ns[0], qp[0], ut_cb_bound, (void *)(uintptr_t)8) == -ENXIO);
	CU_ASSERT(ut_sub(ut_req(qp[0], 9, SPDK_NVME_OPC_FLUSH, NULL, 0, 0, 0)) == -ENXIO);
	CU_ASSERT(g_ut_contig_calls == 1 && g_ut_nsstock == 1 && g_ut_stock_submits == 1 && a->pos == p[1]);
	p[1] = p[0] + 1;
	ut_core_fetch(0, 0, 8);
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;
	ut_cmd_answers(a, p, st, 2, &r, 1);	/* the answers and IO 1's give-up (a dead drive's: plain) */
	CU_ASSERT(ut_poll(tg, 0) == 3 && g_ut_bound_calls[1] == 1 && g_ut_bound_st[1] == abd && a->inflight == 1);
	g_ut_ctrlr[0].is_failed = false;
	r = (struct iau2_rec) { .cb_arg = 3, .flags = IAU2_RF_VALID };
	ut_put_line(a, &r, 1);
	CU_ASSERT(ut_poll(tg, 0) == 1 && g_ut_bound_calls[3] == 1 && a->inflight == 0);
	STAILQ_INIT(&tg->connected_qpairs);
	g_ut_core[0][0].widx = a->rhead;
	g_ut_core[0][0].sent = a->fetched;	/* the engine reports its count again */
	ut_flush(tg);
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

static int g_ut_resub_rc;

/* IO 4's callback submits once more on qp[1] (during a drain: refused) */
static void
ut_cb_resub(void *arg, const struct spdk_nvme_cpl *cpl)
{
	ut_cb_bound(arg, cpl);
	if ((uintptr_t)arg == 4) {
		g_ut_resub_rc = ut_rw(g_ut_qp[1], 1, (void *)0x10000, 9, 1, ut_cb_bound, (void *)(uintptr_t)9,
				      SPDK_NVME_OPC_READ, 0);
	}
}

/* An IO qpair's disconnect (spdk_nvme_ctrlr_disconnect_io_qpair(), also inside spdk_nvme_ctrlr_free_io_qpair()) only
 * turns IAU2 off for it (later IOs take the stock path), without waiting (it can run under the controller's lock);
 * the free drains the group's IAU2 IOs at its start (nvme_iau2_defer_free(), no lock held: every callback once, the
 * group's new IAU2 IOs refused meanwhile), also inside a stock pass; inside a record pass it is deferred and the next
 * stock pass frees it; a TIMEOUT during a drain is given up */
static void
test_iau2_qpair_free(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct spdk_nvme_poll_group grp;
	struct iau2_exc x = { .slot = 9, .kind = IAU2_X_TIMEOUT, .drive = 0, .notices = 1, .timeouts = 1 };
	uint32_t i, calls = 0;
	uint64_t pos;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	g_ut_qp[1] = qp[1];
	g_ut_resub_rc = 1;
	g_ut_echo = UT_ECHO_PLAIN;	/* the engine answers each IO with a plain record */
	for (i = 1; i <= 5; i++) {
		CU_ASSERT(ut_rw(qp[i > 3], i > 3, (void *)0x10000, i, 1, ut_cb_resub, (void *)(uintptr_t)i,
				SPDK_NVME_OPC_READ, 0) == 0);
	}
	CU_ASSERT(ut_poll(tg, 0) == 0 && a->inflight == 5);
	ut_eng_start();
	g_ut_ops.ctrlr_disconnect_qpair(&g_ut_ctrlr[0], qp[0]);
	CU_ASSERT(qp[0]->iau2 == 0 && a->inflight == 5 && g_ut_stock_disconnects == 1);	/* no wait */
	CU_ASSERT(qp[0]->iau_kind == NVME_IAU_KIND_IAU2 && !nvme_iau2_defer_free(qp[0]));	/* the free: drained */
	ut_eng_stop();
	for (i = 1; i <= 5; i++) {
		calls += g_ut_bound_calls[i] == 1;
	}
	CU_ASSERT(calls == 5 && g_ut_resub_rc == -ENOMEM && a->inflight == 0 && g_ut_bound_calls[9] == 0);
	/* the disconnected qpair's IOs take the stock path; the other one's still the IAU */
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x10000, 6, 1, ut_cb_bound, (void *)(uintptr_t)6, SPDK_NVME_OPC_READ, 0) == 77 &&
		  g_ut_fast_calls == 1);
	pos = a->pos;
	CU_ASSERT(ut_rw(qp[1], 1, (void *)0x10000, 7, 1, ut_cb_bound, (void *)(uintptr_t)7, SPDK_NVME_OPC_READ, 0) == 0 &&
		  a->pos == pos + 1 && a->inflight == 1);
	/* a free inside a stock pass (a disconnect callback): drained there too */
	memset(&grp, 0, sizeof(grp));
	grp.in_process_completions = true;
	tg->group = &grp;
	a->in_stock = 1;
	ut_eng_start();
	CU_ASSERT(!nvme_iau2_defer_free(qp[1]));
	ut_eng_stop();
	a->in_stock = 0;
	CU_ASSERT(g_ut_bound_calls[7] == 1 && a->inflight == 0);
	/* inside a record pass: deferred; the next stock pass frees it (the flag as stock sets it); nothing in flight: no
	 * deferral */
	CU_ASSERT(!nvme_iau2_defer_free(qp[1]));
	CU_ASSERT(ut_rw(qp[1], 1, (void *)0x10000, 8, 1, ut_cb_bound, (void *)(uintptr_t)8, SPDK_NVME_OPC_READ, 0) == 0);
	a->stock = 0;
	CU_ASSERT(nvme_iau2_defer_free(qp[1]) && a->stock == 1 && a->inflight == 1);
	qp[1]->delete_after_completion_context = 1;
	STAILQ_INSERT_TAIL(&tg->connected_qpairs, qp[1], poll_group_stailq);
	ut_poll(tg, 0);
	CU_ASSERT(g_ut_frees == 1 && STAILQ_EMPTY(&tg->connected_qpairs));
	tg->group = NULL;
	g_ut_core[0][0].widx = a->rhead;
	ut_drain(tg);
	CU_ASSERT(g_ut_bound_calls[8] == 1 && a->inflight == 0);
	/* a TIMEOUT during a drain: given up at once (the status a qpair's delete gives an outstanding command) */
	pos = a->pos;
	a->draining = 1;
	iau2_answer_notice(a, &x, 0);
	a->draining = 0;
	CU_ASSERT(ut_is(&a->desc[pos % (2 * IAU2_DESC_LINES)], IAU2_OP_GIVEUP, UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 1),
			0));
	g_ut_echo = UT_ECHO_COUNT;
	ut_flush(tg);
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

/* review item 2: a disconnect inside one of the group's record passes (a callback; no drain there), then the free
 * outside it: the free drains, so no record names the freed qpair's request (req_buf) */
static void
test_iau2_disc_then_free(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct spdk_nvme_poll_group grp;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x10000, 1, 1, ut_cb_bound, (void *)(uintptr_t)1, SPDK_NVME_OPC_READ, 0) == 0);
	CU_ASSERT(ut_sub(ut_req(qp[0], 7, 0x81, NULL, 0, 0, 0)) == 0 && a->st.req == 1);	/* its request in req_buf */
	CU_ASSERT(ut_poll(tg, 0) == 0 && a->inflight == 2);
	memset(&grp, 0, sizeof(grp));
	grp.in_process_completions = true;
	tg->group = &grp;
	g_ut_ops.ctrlr_disconnect_qpair(&g_ut_ctrlr[0], qp[0]);
	CU_ASSERT(qp[0]->iau2 == 0 && a->inflight == 2);
	grp.in_process_completions = false;
	g_ut_echo = UT_ECHO_PLAIN;
	ut_eng_start();
	CU_ASSERT(!(qp[0]->iau_kind == NVME_IAU_KIND_IAU2 && nvme_iau2_defer_free(qp[0])));	/* the free's start */
	ut_eng_stop();
	CU_ASSERT(a->inflight == 0 && g_ut_bound_calls[1] == 1 && g_ut_bound_calls[7] == 1);
	tg->group = NULL;
	g_ut_echo = UT_ECHO_COUNT;
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

static volatile int g_ut_disc_done;

static void *
ut_disc_thread(void *arg)
{
	g_ut_ops.ctrlr_disconnect_qpair(&g_ut_ctrlr[0], arg);
	__atomic_store_n(&g_ut_disc_done, 1, __ATOMIC_RELEASE);
	return NULL;
}

/* review item 1: a reset on another thread sets the qpairs' failure reason and the poll thread's stock pass then
 * disconnects its qpair under the controller's lock, while its IOs wait for the reset (DRIVE_DOWN parked them; the
 * reconnect needs that lock): the disconnect must not wait for IOs (here: one the engine never answers) */
static void
test_iau2_disc_no_block(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct iau2_rec l = { .cb_arg = 1, .flags = IAU2_RF_VALID };
	struct timespec t0, t;
	pthread_t th;
	int done = 0;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x10000, 1, 1, ut_cb_bound, (void *)(uintptr_t)1, SPDK_NVME_OPC_READ, 0) == 0);
	CU_ASSERT(ut_poll(tg, 0) == 0 && a->inflight == 1);
	ut_core_fetch(0, 0, 8);
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;
	g_ut_disc_done = 0;
	SPDK_CU_ASSERT_FATAL(pthread_create(&th, NULL, ut_disc_thread, qp[0]) == 0);
	clock_gettime(CLOCK_MONOTONIC, &t0);
	do {
		sched_yield();
		done = __atomic_load_n(&g_ut_disc_done, __ATOMIC_ACQUIRE);
		clock_gettime(CLOCK_MONOTONIC, &t);
	} while (!done && (t.tv_sec - t0.tv_sec) * 1000000000ll + t.tv_nsec - t0.tv_nsec < 1000000000ll);
	CU_ASSERT(done);
	if (!done) {	/* it waits for the IO: its record ends the wait (the test thread writes it meanwhile) */
		ut_put_line(a, &l, 1);
	}
	pthread_join(th, NULL);
	CU_ASSERT(qp[0]->iau2 == 0 && g_ut_stock_disconnects == 1);
	if (done) {
		CU_ASSERT(a->inflight == 1 && g_ut_bound_calls[1] == 0);
		ut_put_line(a, &l, 1);
		a->stock = 0;
		a->sweep = 0;
		CU_ASSERT(ut_poll(tg, 1) == 1);
	}
	CU_ASSERT(g_ut_bound_calls[1] == 1 && a->inflight == 0);
	g_ut_core[0][0].widx = a->rhead;
	CU_ASSERT(ut_destroy(tg) == 0);
}

/* review item 3: a reset while no attachment exists (its group destroyed), then a new group's first connect re-creates
 * the queues and attaches: that attachment still sends the DRIVE_DOWN and the give-up (its first stock pass looks) */
static void
test_iau2_reset_no_att(void)
{
	struct nvme_pcie_qpair pq[2], pq2;
	struct spdk_nvme_qpair *qp[2], *q2;
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp), *tg2;
	struct nvme_iau2_att *a;
	uint64_t pos, p, cmd[2];
	uint16_t st[2] = { 0, 0 };
	struct iau2_rec none[1];
	uint32_t i, down = 0, fin = 0, op;

	CU_ASSERT(ut_destroy(tg) == 0);
	g_ut_host = NULL;
	ut_admin_disconnect(0, false);
	g_ut_ctrlr[0].is_disconnecting = false;
	tg2 = ut_group();
	q2 = ut_qpair(&pq2, &g_ut_ctrlr[0], 1, tg2);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], q2) == 0);
	g_ut_ctrlr[0].is_resetting = false;
	a = ut_att(tg2);
	g_ut_host = a;
	pos = a->pos;
	for (i = 0; i < NVME_IAU2_SWEEP; i++) {
		ut_poll(tg2, 1);
	}
	for (p = pos; p < a->pos; p++) {
		op = a->desc[p % (2 * IAU2_DESC_LINES)].w0 & 0xFF;
		if (op == IAU2_OP_DRIVE_DOWN || op == IAU2_OP_DRIVE_GIVEUP_ALL) {
			cmd[(down + fin) % 2] = p;
		}
		down += op == IAU2_OP_DRIVE_DOWN;
		fin += op == IAU2_OP_DRIVE_GIVEUP_ALL;
	}
	CU_ASSERT(down == 1 && fin == 1 && a->xs.drvcmds == 2);
	if (down + fin == 2) {
		ut_core_fetch(0, 0, 8);
		g_ut_core[0][0].sent = g_ut_core[0][0].fetched;
		ut_cmd_answers(a, cmd, st, 2, none, 0);
		CU_ASSERT(ut_poll(tg2, 0) == 2 && a->inflight == 0);
		g_ut_core[0][0].widx = a->rhead;
		g_ut_core[0][0].sent = a->fetched;
		ut_flush(tg2);
	}
	CU_ASSERT(ut_destroy(tg2) == 0 && g_ut_eng_errs == 0);
}

/* re-review 1: a free while its drive sits between a reset's start and its reconnect (a detach after
 * spdk_nvme_ctrlr_disconnect(), a controller deleted mid-reset): the queues may not come back, so the free gives the
 * drive up instead of waiting for a reconnect: the dead give-up with the reset's status (Aborted - By Request, the
 * qpairs' abort_dnr: the controller stays; DNR 1 only for one failed or going away, review 3); the held IO Aborted - SQ
 * Deletion; another drive's goes */
static void
test_iau2_free_mid_reset(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	uint16_t abd = UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 0);	/* the reset's: abort_dnr 0 */
	const struct iau2_desc *dn, *d;
	struct iau2_rec l[4];
	uint64_t pd;

	ut_rst_ios(tg, qp);
	ut_admin_disconnect(0, false);	/* the reset starts; no reconnect follows */
	pd = a->pos;
	CU_ASSERT(ut_poll(tg, 1) == 0);
	dn = &a->desc[pd % (2 * IAU2_DESC_LINES)];
	if ((dn->w0 & 0xFF) != IAU2_OP_DRIVE_DOWN || a->desc[(pd + 1) % (2 * IAU2_DESC_LINES)].cb_arg != 3) {
		CU_FAIL("no DRIVE_DOWN at the reset's start");
		return;
	}
	ut_core_fetch(0, 0, 8);
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;
	/* the IAU's records, written ahead (the free's drain reads them): DRIVE_DOWN's answer, IO 1's dead give-up (plain,
	 * the descriptor's status), the give-up's answer (its cb_arg: core << 16 | drive << 8 | op), IO 3's record */
	l[0] = (struct iau2_rec) { .cb_arg = dn->buf, .cdw0 = 1, .cb_idx = (uint8_t)(dn->w0 >> 40), .flags = IAU2_RF_VALID };
	l[1] = (struct iau2_rec) { .cb_arg = 1, .status = abd, .flags = IAU2_RF_VALID };
	l[2] = (struct iau2_rec) { .cb_arg = (uint64_t)a->core << 16 | IAU2_OP_DRIVE_GIVEUP_ALL, .cdw0 = 1,
				   .cb_idx = (uint8_t)(dn->w0 >> 40), .flags = IAU2_RF_VALID };
	l[3] = (struct iau2_rec) { .cb_arg = 3, .flags = IAU2_RF_VALID };
	ut_put_line(a, l, 4);
	CU_ASSERT(qp[0]->iau_kind == NVME_IAU_KIND_IAU2 && !nvme_iau2_defer_free(qp[0]));	/* the free's start */
	d = &a->desc[(pd + 2) % (2 * IAU2_DESC_LINES)];
	CU_ASSERT((d->w0 & 0xFF) == IAU2_OP_DRIVE_GIVEUP_ALL && (d->w0 >> 16 & 0x7F) == 0 && (uint16_t)(d->w0 >> 24) == abd);
	CU_ASSERT(g_ut_bound_calls[1] == 1 && g_ut_bound_st[1] == abd);
	CU_ASSERT(g_ut_bound_calls[2] == 1 && g_ut_bound_st[2] == UT_ST(SPDK_NVME_SC_ABORTED_SQ_DELETION, 0, 0));
	CU_ASSERT(g_ut_bound_calls[3] == 1 && g_ut_bound_st[3] == 0 && a->inflight == 0 && g_ut_qabort[0] == 1);
	CU_ASSERT(g_iau2_drive[0].rst == IAU2_RST_DEAD && a->xs.drvcmds == 2);
	STAILQ_INIT(&tg->connected_qpairs);
	g_ut_ctrlr[0].is_disconnecting = g_ut_ctrlr[0].is_resetting = false;
	g_ut_core[0][0].widx = a->rhead;
	g_ut_core[0][0].sent = a->fetched;
	ut_flush(tg);
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

static volatile int g_ut_free_done;

static void *
ut_free_thread(void *arg)
{
	(void)nvme_iau2_defer_free(arg);
	__atomic_store_n(&g_ut_free_done, 1, __ATOMIC_RELEASE);
	return NULL;
}

/* review 3: both controllers of the group between a reset's start and a reconnect that does not come, the free of
 * one's qpair: the drain waits for every IO of the group, so both drives are given up; DNR 1 for the controller going
 * away (is_destructed: its qpairs' delete), the reset's own status (abort_dnr) for the one that stays. The test thread
 * plays the IAU: each give-up's IO record (the descriptor's status) and answer as the free's drain sends them */
static void
test_iau2_free_two_mid_reset(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);
	struct iau2_rec l[4];
	const struct iau2_desc *d;
	struct timespec t0, t;
	uint64_t pd, p;
	uint32_t h, dv, gu = 0;
	pthread_t th;

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x10000, 1, 1, ut_cb_bound, (void *)(uintptr_t)1, SPDK_NVME_OPC_READ, 0) == 0);
	CU_ASSERT(ut_rw(qp[1], 1, (void *)0x10000, 3, 1, ut_cb_bound, (void *)(uintptr_t)3, SPDK_NVME_OPC_READ, 0) == 0);
	CU_ASSERT(ut_poll(tg, 0) == 0 && a->inflight == 2);
	ut_core_fetch(0, 0, 8);
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;
	TAILQ_INIT(&g_ut_ctrlr[0].active_io_qpairs);
	TAILQ_INIT(&g_ut_ctrlr[1].active_io_qpairs);
	ut_admin_disconnect(0, false);
	ut_admin_disconnect(1, false);
	pd = a->pos;
	a->stock = 1;
	CU_ASSERT(ut_poll(tg, 1) == 0 && a->xs.drvcmds == 2 && a->pos == pd + 2);	/* both DRIVE_DOWNs */
	for (p = pd; p < pd + 2; p++) {	/* their answers */
		d = &a->desc[p % (2 * IAU2_DESC_LINES)];
		l[p - pd] = (struct iau2_rec) { .cb_arg = d->buf, .cdw0 = 1, .cb_idx = (uint8_t)(d->w0 >> 40),
						.flags = IAU2_RF_VALID };
	}
	ut_put_line(a, l, 2);
	h = a->rhead + 1;
	g_ut_ctrlr[0].is_destructed = true;	/* controller 0 goes away (its detach frees its qpairs) */
	g_ut_free_done = 0;
	SPDK_CU_ASSERT_FATAL(pthread_create(&th, NULL, ut_free_thread, qp[0]) == 0);
	clock_gettime(CLOCK_MONOTONIC, &t0);
	for (p = pd + 2; !__atomic_load_n(&g_ut_free_done, __ATOMIC_ACQUIRE);) {
		for (; p < __atomic_load_n(&a->pos, __ATOMIC_ACQUIRE); p++) {
			d = &a->desc[p % (2 * IAU2_DESC_LINES)];
			if ((d->w0 & 0xFF) != IAU2_OP_DRIVE_GIVEUP_ALL) {
				continue;
			}
			dv = d->w0 >> 16 & 0x7F;	/* its IO (1 or 3) given up with its status, then its answer */
			l[0] = (struct iau2_rec) { .cb_arg = dv ? 3 : 1, .status = (uint16_t)(d->w0 >> 24), .flags = IAU2_RF_VALID };
			l[1] = (struct iau2_rec) { .cb_arg = d->buf, .cdw0 = 1, .cb_idx = (uint8_t)(d->w0 >> 40),
						   .flags = IAU2_RF_VALID };
			ut_put_line_at(a, h++, l, 2);
			gu |= 1u << dv;
		}
		clock_gettime(CLOCK_MONOTONIC, &t);
		if ((t.tv_sec - t0.tv_sec) * 1000000000ll + t.tv_nsec - t0.tv_nsec > 2000000000ll && gu != 3) {
			CU_FAIL("the free waits for the other drive's IO");
			l[0] = (struct iau2_rec) { .cb_arg = gu & 1 ? 3 : 1, .flags = IAU2_RF_VALID };	/* (red) let it end */
			ut_put_line_at(a, h++, l, 1);
			gu = 3;
		}
		sched_yield();
	}
	pthread_join(th, NULL);
	CU_ASSERT(a->inflight == 0 && g_ut_bound_calls[1] == 1 && g_ut_bound_calls[3] == 1);
	CU_ASSERT(g_ut_bound_st[1] == UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 1));	/* going away: DNR 1 */
	CU_ASSERT(g_ut_bound_st[3] == UT_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 0));	/* stays: abort_dnr */
	CU_ASSERT(g_iau2_drive[0].rst == IAU2_RST_DEAD && g_iau2_drive[1].rst == IAU2_RST_DEAD);
	g_ut_ctrlr[0].is_destructed = false;
	g_ut_ctrlr[0].is_disconnecting = g_ut_ctrlr[0].is_resetting = false;
	g_ut_ctrlr[1].is_disconnecting = g_ut_ctrlr[1].is_resetting = false;
	g_ut_core[0][0].widx = a->rhead;
	g_ut_core[0][0].sent = a->fetched;
	ut_flush(tg);
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

/* re-review 2: disconnect, spdk_nvme_poll_group_remove() (stock allows it once disconnected), then the free, with IAU2
 * IOs in flight: the removal drains (the free no longer knows the group), so none outlives the qpair's memory */
static void
test_iau2_disc_remove_free(void)
{
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tg = ut_attached(pq, qp);
	struct nvme_iau2_att *a = ut_att(tg);

	memset(g_ut_bound_calls, 0, sizeof(g_ut_bound_calls));
	CU_ASSERT(ut_rw(qp[0], 0, (void *)0x10000, 1, 1, ut_cb_bound, (void *)(uintptr_t)1, SPDK_NVME_OPC_READ, 0) == 0);
	CU_ASSERT(ut_sub(ut_req(qp[0], 7, 0x81, NULL, 0, 0, 0)) == 0);	/* its request in req_buf */
	CU_ASSERT(ut_poll(tg, 0) == 0 && a->inflight == 2);
	g_ut_ops.ctrlr_disconnect_qpair(&g_ut_ctrlr[0], qp[0]);
	CU_ASSERT(qp[0]->iau2 == 0 && a->inflight == 2);
	g_ut_echo = UT_ECHO_PLAIN;
	ut_eng_start();
	CU_ASSERT(g_ut_ops.poll_group_remove(tg, qp[0]) == 0);	/* nvme_transport_poll_group_remove()'s call */
	ut_eng_stop();
	qp[0]->poll_group = NULL;	/* as nvme_transport_poll_group_remove() leaves it */
	CU_ASSERT(!(qp[0]->iau_kind == NVME_IAU_KIND_IAU2 && nvme_iau2_defer_free(qp[0])));	/* the free */
	CU_ASSERT(a->inflight == 0 && g_ut_bound_calls[1] == 1 && g_ut_bound_calls[7] == 1);
	if (a->inflight != 0) {	/* (red) end them through the group before it goes */
		qp[0]->poll_group = tg;
		ut_eng_start();
		(void)nvme_iau2_defer_free(qp[0]);
		ut_eng_stop();
	}
	g_ut_echo = UT_ECHO_COUNT;
	CU_ASSERT(ut_destroy(tg) == 0 && g_ut_eng_errs == 0);
}

/* review item 5: nvme_ctrlr_fail() reached from inside the window queue creation's admin wait (a timeout, or a
 * timeout callback that fails the controller) while the connect holds g_iau2_lock: the admin hook takes it again */
static void
ut_admin_wait_fail(struct spdk_nvme_ctrlr *ctrlr)
{
	g_ut_admin_wait_hook = NULL;	/* once */
	if (pthread_mutex_trylock(&g_iau2_lock) != 0) {
		CU_FAIL("g_iau2_lock is not recursive: the admin hook would deadlock here");
		return;
	}
	pthread_mutex_unlock(&g_iau2_lock);
	ut_admin_disconnect(0, true);
}

/* ---- tests: instances (Task 14d step 4, SPDK_IAU2_INSTANCES = 2) */

/* a controller waits for its number until its first IAU2 connect: the group attaches first (core id), then the lowest
 * drive number never given with d = core (mod 2); a later group's qpair on another instance's drive stays stock
 * (xinst=, no window queue, no admin command) */
static void
test_iau2_inst_numbering(void)
{
	static struct spdk_nvme_ctrlr c3;
	struct spdk_nvme_transport_poll_group *tg0, *tg1;
	struct nvme_pcie_qpair pa, pb, pc, pd;
	struct spdk_nvme_qpair *qa, *qb, *qc, *qd;
	struct nvme_iau2_att *a0, *a1;
	uint32_t conn;

	ut_reset();
	g_nvme_iau_cfg.iau2_instances = 2;
	ut_add_drives();
	memset(&c3, 0, sizeof(c3));
	snprintf(c3.trid.traddr, sizeof(c3.trid.traddr), "/ut/ep3");
	CU_ASSERT(nvme_iau2_ctrlr_add(&c3, (struct vfio_device *)g_ut_page[0]) == 0);
	CU_ASSERT(g_iau2_ndrives == 0 && g_iau2_drive[0].ctrlr == NULL && g_iau2_pend[2].ctrlr == &c3);
	tg0 = ut_group();
	tg1 = ut_group();
	a0 = ut_att(tg0);
	a1 = ut_att(tg1);
	/* group 0's first: controller 1, so core 0 registers on its page and it becomes drive 0 */
	qa = ut_qpair(&pa, &g_ut_ctrlr[1], 1, tg0);
	ut_rec_begin(g_ut_page[1]);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[1], qa) == 0);
	ut_rec_end();
	ut_check_block(g_ut_page[1], 0, a0);
	CU_ASSERT(g_iau2_drive[0].ctrlr == &g_ut_ctrlr[1] && g_iau2_drive[0].page == g_ut_page[1] && g_iau2_ndrives == 1);
	CU_ASSERT(g_ut_nadmin == 4 && a0->drives == 1 && qa->iau2 && g_ut_ns[1].iau2_drive1 == 1);
	ut_check_drive_cmds(0, 0, 10);
	/* group 1 (core 1), controller 0: drive 1 (= 1 mod 2), window queues 2 and 3 */
	qb = ut_qpair(&pb, &g_ut_ctrlr[0], 1, tg1);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qb) == 0);
	CU_ASSERT(a1->core == 1 && g_iau2_drive[1].ctrlr == &g_ut_ctrlr[0] && a1->drives == 2 && g_ut_nadmin == 8);
	ut_check_drive_cmds(4, 1, 12);
	CU_ASSERT(g_ut_ns[0].iau2_drive1 == 2 && g_iau2_pend[0].ctrlr == NULL && g_iau2_pend[1].ctrlr == NULL);
	/* group 0, controller 0 (drive 1, instance 1): a stock qpair of group 0 */
	conn = g_ut_stock_connects;
	qc = ut_qpair(&pc, &g_ut_ctrlr[0], 2, tg0);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qc) == 0);
	CU_ASSERT(qc->iau_kind == NVME_IAU_KIND_NONE && !qc->iau2 && a0->xinst == 1 && a0->drives == 1 && a0->stock);
	CU_ASSERT(g_ut_stock_connects == conn + 1 && g_ut_nadmin == 8 && a1->xinst == 0);
	/* group 0, a third controller: the lowest free number = 0 (mod 2) is 2 */
	qd = ut_qpair(&pd, &c3, 1, tg0);
	CU_ASSERT(ut_connect(&c3, qd) == 0);
	CU_ASSERT(g_iau2_drive[2].ctrlr == &c3 && g_iau2_ndrives == 3 && a0->drives == 5 && qd->iau2);
	ut_check_drive_cmds(8, 2, 14);
	CU_ASSERT(g_ut_eng_errs == 0);
	CU_ASSERT(ut_destroy(tg0) == 0 && ut_destroy(tg1) == 0 && g_iau2_cores == 0 && g_ut_eng_errs == 0);
	nvme_iau2_ctrlr_remove(&c3);
}

/* drive commands go only from an attachment that uses the drive (iau2_rst_poll() checks a->drives): with instances
 * only the drive's instance holds its IOs (D-043 walk). Controller 0's reset: group 1 (drive 1 only) polls first and
 * sends nothing, group 0 (drive 0) sends the DRIVE_DOWN */
static void
test_iau2_inst_reset_sender(void)
{
	struct spdk_nvme_transport_poll_group *tg0, *tg1;
	struct nvme_pcie_qpair p0, p1;
	struct spdk_nvme_qpair *q0, *q1;
	struct nvme_iau2_att *a0, *a1;
	struct iau2_rec none[1];
	uint16_t st[1] = { 0 };
	uint64_t pd, pos1;

	ut_reset();
	g_nvme_iau_cfg.iau2_instances = 2;
	ut_add_drives();
	tg0 = ut_group();
	tg1 = ut_group();
	a0 = ut_att(tg0);
	a1 = ut_att(tg1);
	q0 = ut_qpair(&p0, &g_ut_ctrlr[0], 1, tg0);
	q1 = ut_qpair(&p1, &g_ut_ctrlr[1], 1, tg1);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], q0) == 0 && ut_connect(&g_ut_ctrlr[1], q1) == 0);
	CU_ASSERT(a0->drives == 1 && a1->drives == 2 && a0->core == 0 && a1->core == 1);
	ut_admin_disconnect(0, false);
	pos1 = a1->pos;
	ut_poll(tg1, 1);
	CU_ASSERT(a1->xs.drvcmds == 0 && a1->pos == pos1 && g_iau2_drive[0].by == NULL);
	pd = a0->pos;
	ut_poll(tg0, 1);
	if (a0->pos == pd || (a0->desc[pd % (2 * IAU2_DESC_LINES)].w0 & 0xFF) != IAU2_OP_DRIVE_DOWN) {
		CU_FAIL("drive 0's DRIVE_DOWN did not go from group 0");	/* nothing to answer: the groups are left */
		return;
	}
	CU_ASSERT(a0->xs.drvcmds == 1 && (a0->desc[pd % (2 * IAU2_DESC_LINES)].w0 >> 16 & 0x7F) == 0 &&
		  g_iau2_drive[0].by == a0);
	/* its answer, then both groups go */
	ut_core_fetch(0, 0, 8);
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;
	ut_cmd_answers(a0, &pd, st, 1, none, 0);
	CU_ASSERT(ut_poll(tg0, 0) == 1 && a0->inflight == 0);
	g_ut_core[0][0].widx = a0->rhead;
	g_ut_core[0][0].sent = a0->fetched;
	g_ut_ctrlr[0].is_disconnecting = g_ut_ctrlr[0].is_resetting = false;
	CU_ASSERT(ut_destroy(tg0) == 0 && ut_destroy(tg1) == 0 && g_iau2_cores == 0 && g_ut_eng_errs == 0);
}

/* drive command p of a (record line answers, status 0), read by a's poll */
static void
ut_answer_cmd(struct spdk_nvme_transport_poll_group *tg, uint64_t p)
{
	struct nvme_iau2_att *a = ut_att(tg);
	struct iau2_rec none[1];
	uint16_t st[1] = { 0 };

	ut_core_fetch(0, 0, 8);
	g_ut_core[0][0].sent = g_ut_core[0][0].fetched;
	ut_cmd_answers(a, &p, st, 1, none, 0);
	CU_ASSERT(ut_poll(tg, 0) == 1 && a->inflight == 0);
}

/* the op of a's descriptor at ring position p */
static uint32_t
ut_op_at(const struct nvme_iau2_att *a, uint64_t p)
{
	return a->desc[p % (2 * IAU2_DESC_LINES)].w0 & 0xFF;
}

/* review of Task 14d step 4, finding 1: a group's stock qpair on another instance's drive (xinst) is not its to abort
 * at that drive's reset: only the group using the drive (a->drives) aborts its qpairs' queued requests and trackers.
 * Controller 0's reset: group 0 sends DRIVE_DOWN and, after the reconnect, the give-up; group 1's stock pass then acts
 * on the give-up's epoch and must leave its xinst qpair on controller 0 alone */
static void
test_iau2_inst_xinst_reset(void)
{
	struct spdk_nvme_transport_poll_group *tg0, *tg1;
	struct nvme_pcie_qpair p0, p1, px;
	struct spdk_nvme_qpair *q0, *q1, *qx;
	struct nvme_iau2_att *a0, *a1;
	uint64_t p;

	ut_reset();
	g_nvme_iau_cfg.iau2_instances = 2;
	ut_add_drives();
	tg0 = ut_group();
	tg1 = ut_group();
	a0 = ut_att(tg0);
	a1 = ut_att(tg1);
	q0 = ut_qpair(&p0, &g_ut_ctrlr[0], 1, tg0);
	q1 = ut_qpair(&p1, &g_ut_ctrlr[1], 1, tg1);
	qx = ut_qpair(&px, &g_ut_ctrlr[0], 2, tg1);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], q0) == 0 && ut_connect(&g_ut_ctrlr[1], q1) == 0 &&
		  ut_connect(&g_ut_ctrlr[0], qx) == 0);
	CU_ASSERT(a0->drives == 1 && a1->drives == 2 && a1->xinst == 1 && !qx->iau2);
	STAILQ_INSERT_TAIL(&tg0->connected_qpairs, q0, poll_group_stailq);
	STAILQ_INSERT_TAIL(&tg1->connected_qpairs, q1, poll_group_stailq);
	STAILQ_INSERT_TAIL(&tg1->connected_qpairs, qx, poll_group_stailq);
	ut_admin_disconnect(0, false);
	p = a0->pos;
	ut_poll(tg0, 1);
	if (ut_op_at(a0, p) != IAU2_OP_DRIVE_DOWN) {
		CU_FAIL("no DRIVE_DOWN from group 0");
		return;
	}
	ut_answer_cmd(tg0, p);
	g_ut_ctrlr[0].is_disconnecting = false;
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], q0) == 0);	/* the reconnect: the window queues again */
	g_ut_ctrlr[0].is_resetting = false;
	p = a0->pos;
	ut_poll(tg0, 1);
	CU_ASSERT(ut_op_at(a0, p) == IAU2_OP_DRIVE_GIVEUP_ALL);
	CU_ASSERT(g_ut_qabort[0] == 1 && g_ut_trabort[0] == 1);	/* group 0's q0 */
	ut_poll(tg1, 1);
	CU_ASSERT(g_ut_qabort[0] == 1 && g_ut_trabort[0] == 1 && g_ut_qabort[1] == 0 && g_ut_trabort[1] == 0);
	CU_ASSERT(a1->xs.drvcmds == 0 && a1->epoch[0] == g_iau2_drive[0].epoch);
	ut_answer_cmd(tg0, p);
	STAILQ_INIT(&tg0->connected_qpairs);
	STAILQ_INIT(&tg1->connected_qpairs);
	g_ut_core[0][0].widx = a0->rhead;
	g_ut_core[0][0].sent = a0->fetched;
	CU_ASSERT(ut_destroy(tg0) == 0 && ut_destroy(tg1) == 0 && g_iau2_cores == 0 && g_ut_eng_errs == 0);
}

/* review of Task 14d step 4, finding 2: the reset's DRIVE_DOWN sender is gone before the reconnect (answered, nothing in
 * flight, its qpair freed without a drain, its group destroyed: by = NULL); the reconnect of a new group c re-creates
 * the queues (todo = FINAL), and the follow-up goes from an attachment using the drive, exactly once: group b uses the
 * drive too (by = NULL for it as well) and sends nothing. m = 1, controller 0 in every group */
static void
test_iau2_rst_sender_gone(void)
{
	struct spdk_nvme_transport_poll_group *ta, *tb, *tc;
	struct nvme_pcie_qpair pa, pb, pc;
	struct spdk_nvme_qpair *qa, *qb, *qc;
	struct nvme_iau2_att *a, *b, *c;
	uint64_t p;
	uint32_t i;

	ut_reset();
	ut_add_drives();
	ta = ut_group();
	tb = ut_group();
	a = ut_att(ta);
	b = ut_att(tb);
	qa = ut_qpair(&pa, &g_ut_ctrlr[0], 1, ta);
	qb = ut_qpair(&pb, &g_ut_ctrlr[0], 2, tb);
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qa) == 0 && ut_connect(&g_ut_ctrlr[0], qb) == 0);
	CU_ASSERT(a->core == 0 && b->core == 1 && a->drives == 1 && b->drives == 1);
	ut_admin_disconnect(0, false);
	p = a->pos;
	ut_poll(ta, 1);
	ut_poll(tb, 1);
	if (ut_op_at(a, p) != IAU2_OP_DRIVE_DOWN || g_iau2_drive[0].by != a || b->xs.drvcmds != 0) {
		CU_FAIL("no DRIVE_DOWN from group a alone");
		return;
	}
	ut_answer_cmd(ta, p);
	CU_ASSERT(!nvme_iau2_defer_free(qa));	/* the free: nothing in flight, no drain */
	g_ut_core[0][0].widx = a->rhead;
	g_ut_core[0][0].sent = a->fetched;
	CU_ASSERT(ut_destroy(ta) == 0 && g_iau2_drive[0].by == NULL && g_iau2_drive[0].todo == 0);
	tc = ut_group();
	c = ut_att(tc);
	qc = ut_qpair(&pc, &g_ut_ctrlr[0], 1, tc);
	g_ut_ctrlr[0].is_disconnecting = false;
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qc) == 0 && c->core == 0 && g_iau2_drive[0].todo == IAU2_DO_FINAL);
	g_ut_ctrlr[0].is_resetting = false;
	p = c->pos;
	for (i = 0; i < 3; i++) {
		ut_poll(tc, 1);
		ut_poll(tb, 1);
	}
	CU_ASSERT(c->xs.drvcmds == 1 && b->xs.drvcmds == 0 && g_iau2_drive[0].todo == 0);
	CU_ASSERT(g_iau2_drive[0].rst == IAU2_RST_UP && g_iau2_drive[0].epoch == 1);
	if (c->xs.drvcmds == 1 && ut_op_at(c, p) == IAU2_OP_DRIVE_GIVEUP_ALL) {
		ut_answer_cmd(tc, p);
	} else {
		CU_FAIL("no follow-up from group c");
	}
	g_ut_core[0][0].widx = c->rhead;
	g_ut_core[0][0].sent = c->fetched;
	CU_ASSERT(ut_destroy(tb) == 0 && ut_destroy(tc) == 0 && g_iau2_cores == 0 && g_ut_eng_errs == 0);
}

/* review of Task 14d step 4, finding 3: groups destroyed and made again in the other order (controller 1's first): a
 * group's first connect on a numbered drive takes a core id of that drive's instance (d = core mod 2), so its qpair
 * stays IAU2 (xinst 0) */
static void
test_iau2_inst_recreate(void)
{
	struct spdk_nvme_transport_poll_group *tg[2];
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	static const uint32_t order[2][2] = { { 0, 1 }, { 1, 0 } };
	struct nvme_iau2_att *a;
	uint32_t i, k, r;

	ut_reset();
	g_nvme_iau_cfg.iau2_instances = 2;
	ut_add_drives();
	for (r = 0; r < 2; r++) {
		for (k = 0; k < 2; k++) {
			i = order[r][k];
			tg[i] = ut_group();
			qp[i] = ut_qpair(&pq[i], &g_ut_ctrlr[i], 1, tg[i]);
			CU_ASSERT(ut_connect(&g_ut_ctrlr[i], qp[i]) == 0);
			a = ut_att(tg[i]);
			CU_ASSERT(g_iau2_drive[i].ctrlr == &g_ut_ctrlr[i] && a->core == i && a->xinst == 0 && qp[i]->iau2 &&
				  a->drives == 1u << i);
		}
		CU_ASSERT(ut_destroy(tg[0]) == 0 && ut_destroy(tg[1]) == 0 && g_iau2_cores == 0);
	}
	CU_ASSERT(g_iau2_ndrives == 2 && g_ut_eng_errs == 0);
}

static void
test_iau2_fail_in_connect(void)
{
	struct nvme_pcie_qpair pq;
	struct spdk_nvme_qpair *qp;
	struct spdk_nvme_transport_poll_group *tg;

	ut_reset();
	ut_add_drives();
	tg = ut_group();
	qp = ut_qpair(&pq, &g_ut_ctrlr[0], 1, tg);
	g_ut_admin_wait_hook = ut_admin_wait_fail;
	MOCK_SET(nvme_wait_for_adminq_completion, -EIO);	/* the wait ends with the failure */
	CU_ASSERT(ut_connect(&g_ut_ctrlr[0], qp) != 0);
	MOCK_SET(nvme_wait_for_adminq_completion, 0);
	CU_ASSERT(g_ut_stock_disconnects == 1 && g_iau2_drive[0].rst == IAU2_RST_DEAD && !g_iau2_drive[0].queues);
	g_ut_ctrlr[0].is_failed = false;
	CU_ASSERT(ut_destroy(tg) == 0);
}

/* ---- the host driver against the real IAU2 model (Task 12b): nvme_iau2.c, vfio_user_iau2_core.c and
 * vfio_user_iau2.c in one process; the engine glue's two passes on two threads, a drive on a third (it reads the
 * queues through iau2_drive_read_sq() and completes through iau2_drive_write_cpl(), with a plan per IO), the host on
 * this one. 64 slots and 16-position queues (BUSY from both), a 200 ms watchdog tick (UT_IAU2_TICK_MS). A TIMEOUT
 * makes the late completion the final record whatever its status (D-038), so normal IOs must never time out here. */
static uint32_t g_rm_n = 200000;	/* UT_IAU2_IOS (the TSan run takes fewer) */
/* UT_IAU2_NOHOLD=1 (the TSan run): no withheld completions. Withheld ones hold queue room for seconds; under TSan the
 * IOs waiting for it can outlast two watchdog ticks, and a timed-out IO's outcome is no longer the retry policy's */
static int g_rm_nohold;
#define RM_N		g_rm_n
static uint32_t g_rm_depth = 64;	/* UT_IAU2_DEPTH; UT_IAU2_SLOTS sets the model's slots (64) */
static uint64_t g_rm_tick_ns = 200000000;	/* UT_IAU2_TICK_MS: longer than any normal IO, so only withheld ones time out */
static unsigned g_rm_roles = 2;	/* UT_IAU2_ROLES=3 (Task 14d step 2): submit, finisher and record writer on 3 threads */
#define RM_P		16u
#define RM_REQS		1024u
enum { RM_RW, RM_READV, RM_DSM, RM_FLUSH, RM_PT };
enum { RM_OK, RM_NNR, RM_PATH, RM_HARD, RM_DNR, RM_HOLD, RM_ABORT };
struct rm_io {
	uint32_t	id, op, plan, k;	/* k: RM_NNR's failing attempts */
	uint32_t	ri;			/* RM_PT: its request */
	uint64_t	t_sub, t_rd[8];		/* debug: submit, drive reads */
	uint32_t	calls, acalls, cdw0;
	uint16_t	st;
	uint8_t		abit, sge;
	uint8_t		rst;	/* Task 12c: 1 in flight on drive 1 at the event, 2 submitted to it after its death */
	struct spdk_nvme_dsm_range range;
};
static struct rm_io *g_rm;
/* UT_IAU2_INSTANCES=2 (Task 14d step 4): two models, instance i serving core i and drive i (the host's two groups, one
 * per qpair, numbered by SPDK_IAU2_INSTANCES = 2); 1: one model, one group with both qpairs */
static struct iau2_glue g_rm_gs[2];
static struct iau2_glue *const g_rm_gp[2] = { &g_rm_gs[0], &g_rm_gs[1] };
static unsigned g_rm_m = 1;
#define RM_A(q)		(&g_rm_gs[(q) / IAU2_QUEUES_PER_DRIVE % g_rm_m].a)	/* window queue q's model */
static volatile int g_rm_run;
static uint32_t g_rm_tail[4];		/* the IAU's SQ tail doorbells (submit pass), read by the drive */
static uint32_t g_rm_nhold, g_rm_att[200000];	/* the drive's: withheld completions, attempts per IO */
static uint32_t g_rm_bad, g_rm_done, g_rm_out, g_rm_aborts, g_rm_cancelled, g_rm_given;
static uint32_t g_rm_aans;	/* abort callbacks */
static uint32_t g_rm_dbad, g_rm_held;	/* the drive thread's (atomic): read failures, completions it withholds now */
static uint32_t g_rm_late[1024], g_rm_nlate;	/* IOs whose abort goes after a poll (likely announced then) */
static struct nvme_request g_rm_req[RM_REQS];
static uint32_t g_rm_free[RM_REQS], g_rm_nfree;
/* Task 12c: UT_IAU2_RESET (giveup, retry, dead, free): one event on drive 1 (controller 1, qp[1]) halfway through */
enum { RM_NONE, RM_RGIVEUP, RM_RRETRY, RM_RDEAD, RM_RFREE, RM_RDF };	/* RDF: reset started, then the free */
static int g_rm_mode;
static uint32_t g_rm_nrst, g_rm_rgiven;	/* IOs in flight on drive 1 at the event; of them, ended by it */
static uint32_t g_rm_enxio, g_rm_dpt;	/* a dead drive's IOs refused at submit; of them, requests (declined=) */
static int g_rm_freed;	/* qp[1] gone: every IO on qp[0] */
static uint32_t g_rm_head[4];	/* the drive's SQ heads (the drive thread's, the test's while it is paused) */
static int g_rm_pause, g_rm_paused;

static uint64_t
rm_now(void *ctx)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return (uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec;
}

static void *
rm_map(void *ctx, void *page_ctx, uint64_t addr, size_t len, int write)
{
	return (void *)(uintptr_t)addr;	/* one process: IOVA = VA */
}

static void *
rm_host_ptr(void *ctx, unsigned core, uint64_t addr, size_t len)
{
	return (void *)(uintptr_t)addr;
}

static void
rm_sq_tail(void *ctx, unsigned queue, unsigned tail)
{
	__atomic_store_n(&g_rm_tail[queue], tail, __ATOMIC_RELEASE);
}

static uint32_t
rm_hash(uint32_t x)
{
	x ^= x >> 16;
	x *= 0x7feb352d;
	x ^= x >> 15;
	x *= 0x846ca68b;
	return x ^ x >> 16;
}

/* the plan of IO id: its op, then what the drive does with it */
static void
rm_plan(struct rm_io *io, uint32_t id)
{
	uint32_t h = rm_hash(id), r = h % 1000;

	io->id = id;
	io->op = (h >> 10) % 10 < 5 ? RM_RW : (h >> 10) % 10 < 7 ? RM_READV : (h >> 10) % 10 == 7 ? RM_DSM :
		 (h >> 10) % 10 == 8 ? RM_FLUSH : RM_PT;
	io->plan = r < 909 ? RM_OK : r < 939 ? RM_NNR : r < 949 ? RM_PATH : r < 964 ? RM_HARD : r < 974 ? RM_DNR :
		   r < 975 ? RM_HOLD : RM_ABORT;
	io->k = 1 + (h >> 20) % 6;
	if (io->op == RM_FLUSH || (io->plan == RM_ABORT && io->op != RM_RW) || (io->plan == RM_HOLD && g_rm_nohold)) {
		io->plan = RM_OK;	/* a flush carries no id the drive can see; aborts only on the request-free reads */
	}
}

#define RM_ST(sc, sct, dnr) UT_ST(sc, sct, dnr)

/* the final status and cdw0 SPDK's policy gives the plan (transport_retry_count 4); 0 when it has two outcomes */
static int
rm_expect(const struct rm_io *io, uint16_t *st, uint32_t *cdw0)
{
	*st = 0;
	*cdw0 = io->op == RM_FLUSH ? 0 : io->id ^ 0x5A5A5A5Au;
	switch (io->plan) {
	case RM_NNR:	/* retried while retries < 4: k <= 4 succeed, else the 5th error */
		if (io->k > 4) {
			*st = RM_ST(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0, 0);
			*cdw0 = 0xE0000000u | 4;
		}
		return 1;
	case RM_HARD:
		*st = RM_ST(SPDK_NVME_SC_DATA_TRANSFER_ERROR, 0, 0);
		*cdw0 = 0xE0000000u;
		return 1;
	case RM_DNR:
		*st = RM_ST(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0, 1);
		*cdw0 = 0xE0000000u;
		return 1;
	case RM_HOLD:
	case RM_ABORT:
		return 0;	/* the real outcome, or Command Abort Requested (given up / cancelled) */
	default:
		return 1;
	}
}

/* an IO in flight on drive 1 at the event: the reset's give-up (native SPDK's statuses: an outstanding command,
 * a queued one), a dead drive's (DNR for the IAU's), or with retry any outcome of its own (a resend is one more
 * attempt at the drive) but never a give-up */
static int
rm_reset_ok(const struct rm_io *io)
{
	uint16_t sqd = RM_ST(SPDK_NVME_SC_ABORTED_SQ_DELETION, 0, 0);

	switch (g_rm_mode) {
	case RM_RGIVEUP:
		return io->st == RM_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 0) || io->st == sqd;
	case RM_RDEAD:
	case RM_RDF:	/* given up as the qpairs' delete during a reset ends them (prepare_for_reset, DNR) */
		return io->st == RM_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 1) || io->st == sqd;
	case RM_RRETRY:
		return io->st != RM_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 0) && io->st != sqd;
	default:
		return 0;
	}
}

static void
rm_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	struct rm_io *io = arg;
	uint16_t st;
	uint32_t cdw0;

	if (io < g_rm || io >= g_rm + RM_N || io->calls++ != 0) {
		g_rm_bad++;
		return;
	}
	io->st = cpl->status_raw & ~1u;
	io->cdw0 = cpl->cdw0;
	if (io->rst == 1 && rm_reset_ok(io)) {	/* the event's outcome (Task 12c) */
		g_rm_rgiven += g_rm_mode != RM_RRETRY;
	} else if (io->rst == 2 ? io->st != RM_ST(SPDK_NVME_SC_ABORTED_SQ_DELETION, 0, 0) : rm_expect(io, &st, &cdw0) ?
		   io->st != st || io->cdw0 != cdw0 :
		   io->st != RM_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 1) && (io->st != 0 || io->cdw0 != (io->id ^ 0x5A5A5A5Au))) {
		if (g_rm_bad++ < 5) {
			uint64_t t = rm_now(NULL), r[6];
			int j;

			for (j = 0; j < 6; j++) {	/* the drive's (debug) */
				r[j] = __atomic_load_n(&io->t_rd[j], __ATOMIC_RELAXED);
			}

			printf("\nIAU2_REAL bad id=%u op=%u plan=%u k=%u st=%#x cdw0=%#x want st=%#x cdw0=%#x attempts=%u "
			       "ms: rd %.1f %.1f %.1f %.1f %.1f %.1f cb %.1f\n", io->id, io->op, io->plan, io->k, io->st, io->cdw0, st,
			       cdw0, __atomic_load_n(&g_rm_att[io->id], __ATOMIC_RELAXED), r[0] ? (r[0] - io->t_sub) / 1e6 : -1,
			       r[1] ? (r[1] - io->t_sub) / 1e6 : -1, r[2] ? (r[2] - io->t_sub) / 1e6 : -1,
			       r[3] ? (r[3] - io->t_sub) / 1e6 : -1, r[4] ? (r[4] - io->t_sub) / 1e6 : -1,
			       r[5] ? (r[5] - io->t_sub) / 1e6 : -1, (t - io->t_sub) / 1e6);
		}
	}
	g_rm_given += io->plan == RM_HOLD && io->st != 0;
	if (io->op == RM_PT) {
		g_rm_free[g_rm_nfree++] = io->ri;
	}
	g_rm_done++;
	g_rm_out--;
}

static void
rm_abort_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	struct rm_io *io = arg;

	if (io->acalls++ != 0 || cpl->status_raw != 0) {
		g_rm_bad++;
	}
	io->abit = cpl->cdw0 & 1;
	g_rm_cancelled += io->abit == 0;
	g_rm_aans++;
}

static void
rm_reset_sgl(void *arg, uint32_t offset)
{
	((struct rm_io *)arg)->sge = 0;
}

static int
rm_next_sge(void *arg, void **addr, uint32_t *len)
{
	struct rm_io *io = arg;

	if (io->sge++ != 0) {
		return -1;
	}
	*addr = (void *)(uintptr_t)(0x200000ull + (io->id % 64) * 16384);
	*len = 4096;
	return 0;
}

/* the drive: a command's IO id (0 for a flush) */
static uint32_t
rm_cmd_id(const struct spdk_nvme_cmd *c)
{
	switch (c->opc) {
	case SPDK_NVME_OPC_FLUSH:
		return UINT32_MAX;
	case SPDK_NVME_OPC_DATASET_MANAGEMENT:
		return (uint32_t)((const struct spdk_nvme_dsm_range *)(uintptr_t)c->dptr.prp.prp1)->starting_lba;
	default:
		return c->cdw10;	/* read, write: the starting block; the vendor command: cdw10 */
	}
}

static struct { uint16_t cid, q; uint32_t cdw0; uint16_t st; uint64_t due; } g_rm_hold[4096];

static void
rm_cpl(unsigned q, uint16_t cid, uint32_t cdw0, uint16_t st, uint32_t head)
{
	struct spdk_nvme_cpl c;

	memset(&c, 0, sizeof(c));
	c.cdw0 = cdw0;
	c.cid = cid;
	c.sqhd = (uint16_t)head;
	c.status_raw = st;
	iau2_drive_write_cpl(RM_A(q), q, &c);
}

static void *
rm_drive(void *arg)
{
	struct spdk_nvme_cmd cmd[RM_P];
	uint32_t *head = g_rm_head, q, tail, n, j, id, i, a;
	uint64_t now;
	struct rm_io *io;
	uint16_t st;

	while (__atomic_load_n(&g_rm_run, __ATOMIC_ACQUIRE)) {
		if (__atomic_load_n(&g_rm_pause, __ATOMIC_ACQUIRE)) {	/* the test resets a drive's queues meanwhile */
			__atomic_store_n(&g_rm_paused, 1, __ATOMIC_RELEASE);
			while (__atomic_load_n(&g_rm_pause, __ATOMIC_ACQUIRE)) {
				sched_yield();
			}
			__atomic_store_n(&g_rm_paused, 0, __ATOMIC_RELEASE);
			continue;
		}
		for (q = 0; q < 4; q++) {
			tail = __atomic_load_n(&g_rm_tail[q], __ATOMIC_ACQUIRE);
			while (head[q] != tail) {
				n = tail > head[q] ? tail - head[q] : RM_P - head[q];
				if (iau2_drive_read_sq(RM_A(q), q, head[q], n, cmd) != (int)n) {
					__atomic_fetch_add(&g_rm_dbad, 1, __ATOMIC_RELAXED);
				}
				head[q] = (head[q] + n) % RM_P;
				for (j = 0; j < n; j++) {
					id = rm_cmd_id(&cmd[j]);
					io = id < RM_N ? &g_rm[id] : NULL;
					if (io == NULL) {	/* a flush */
						rm_cpl(q, cmd[j].cid, 0, 0, head[q]);
						continue;
					}
					a = __atomic_fetch_add(&g_rm_att[id], 1, __ATOMIC_RELAXED);	/* attempts at the drive */
					if (a < 8) {
						__atomic_store_n(&io->t_rd[a], rm_now(NULL), __ATOMIC_RELAXED);
					}
					st = io->plan == RM_NNR && a < io->k ? RM_ST(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0, 0) :
					     io->plan == RM_PATH && a == 0 ? RM_ST(SPDK_NVME_SC_INTERNAL_PATH_ERROR, SPDK_NVME_SCT_PATH, 0) :
					     io->plan == RM_HARD ? RM_ST(SPDK_NVME_SC_DATA_TRANSFER_ERROR, 0, 0) :
					     io->plan == RM_DNR ? RM_ST(SPDK_NVME_SC_NAMESPACE_NOT_READY, 0, 1) : 0;
					if (io->plan == RM_HOLD && a == 0 && g_rm_nhold < SPDK_COUNTOF(g_rm_hold)) {
						/* withheld 2 to 20 ticks: the late completion races the host's give-up */
						g_rm_hold[g_rm_nhold].cid = cmd[j].cid;
						g_rm_hold[g_rm_nhold].q = (uint16_t)q;
						g_rm_hold[g_rm_nhold].cdw0 = id ^ 0x5A5A5A5Au;
						g_rm_hold[g_rm_nhold++].due = rm_now(NULL) + g_rm_tick_ns * (2 + rm_hash(id) % 19);
						continue;
					}
					rm_cpl(q, cmd[j].cid, st != 0 ? 0xE0000000u | a : id ^ 0x5A5A5A5Au, st, head[q]);
				}
			}
		}
		now = rm_now(NULL);
		for (i = 0; i < g_rm_nhold;) {
			if (g_rm_hold[i].due <= now) {
				rm_cpl(g_rm_hold[i].q, g_rm_hold[i].cid, g_rm_hold[i].cdw0, 0, head[g_rm_hold[i].q]);
				g_rm_hold[i] = g_rm_hold[--g_rm_nhold];
			} else {
				i++;
			}
		}
		__atomic_store_n(&g_rm_held, g_rm_nhold, __ATOMIC_RELEASE);
	}
	return NULL;
}

static void *
rm_engine(void *arg)
{
	static const unsigned passes[3] = { IAU2_GLUE_SUBMIT, IAU2_GLUE_COMPLETE, IAU2_GLUE_WRITE };
	unsigned e = (unsigned)(uintptr_t)arg & 0xFF, i = (unsigned)(uintptr_t)arg >> 8;	/* engine e of instance i */

	while (__atomic_load_n(&g_rm_run, __ATOMIC_ACQUIRE)) {
		iau2_glue_run(&g_rm_gs[i], e, passes[e]);
	}
	return NULL;
}

/* IO id on qpair qp of namespace ns: 0, -ENOMEM (try again) */
static int
rm_submit(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qp, uint32_t id)
{
	struct rm_io *io = &g_rm[id];
	struct nvme_request *r;
	int rc;

	io->t_sub = io->t_sub ? io->t_sub : rm_now(NULL);
	switch (io->op) {
	case RM_RW:
		rc = nvme_iau_hook_rw(ns, qp, (void *)(uintptr_t)(0x200000ull + (id % 64) * 16384), NULL, id, 1 + id % 4,
				      rm_cb, io, id & 1 ? SPDK_NVME_OPC_READ : SPDK_NVME_OPC_WRITE, 0, 0, 0);
		if (rc == 0 && io->plan == RM_ABORT && (rm_hash(id) & 1) && g_rm_nlate < 1024) {
			g_rm_late[g_rm_nlate++] = id;	/* after the next poll */
		} else if (rc == 0 && io->plan == RM_ABORT) {	/* before announce: likely in the same line */
			rc = nvme_iau2_cmd_abort_ext(qp->ctrlr, qp, io, rm_abort_cb, io);
			g_rm_aborts++;
			CU_ASSERT(rc == 0 || rc == -ENOMEM);
			if (rc != 0) {
				io->plan = RM_OK;	/* no abort went: the IO's own outcome */
				io->acalls = 1;
				io->abit = 1;
				g_rm_aborts--;
			}
			rc = 0;
		}
		return rc;
	case RM_READV:
		return spdk_nvme_ns_cmd_readv(ns, qp, id, 1, rm_cb, io, 0, rm_reset_sgl, rm_next_sge);
	case RM_DSM:
		io->range = (struct spdk_nvme_dsm_range) { .starting_lba = id, .length = 8 };
		return spdk_nvme_ns_cmd_dataset_management(ns, qp, SPDK_NVME_DSM_ATTR_DEALLOCATE, &io->range, 1, rm_cb, io);
	case RM_FLUSH:
		return spdk_nvme_ns_cmd_flush(ns, qp, rm_cb, io);
	default:	/* a vendor command: the request path, PASSTHRU */
		if (g_rm_nfree == 0) {
			return -ENOMEM;
		}
		io->ri = g_rm_free[--g_rm_nfree];
		r = &g_rm_req[io->ri];
		memset(r, 0, sizeof(*r));
		r->qpair = qp;
		r->cb_fn = rm_cb;
		r->cb_arg = io;
		r->payload = NVME_PAYLOAD_CONTIG(NULL, NULL);
		r->cmd.opc = 0x81;
		r->cmd.nsid = 1;
		r->cmd.cdw10 = id;
		qp->num_outstanding_reqs++;
		rc = g_ut_ops.qpair_submit_request(qp, r);
		if (rc != 0) {
			qp->num_outstanding_reqs--;
			g_rm_free[g_rm_nfree++] = (uint32_t)(r - g_rm_req);
		}
		return rc == -EAGAIN ? -ENOMEM : rc;
	}
}

/* IOs below next still out in qp[1]'s group: every one with one group (m = 1); m = 2 drive 1's (the odd ids, qp[1]'s
 * before the free), group 0's IOs run on meanwhile */
static uint32_t
rm_group1_out(uint32_t next)
{
	uint32_t i, n = 0;

	for (i = 0; i < next; i++) {
		n += g_rm[i].calls == 0 && (g_rm_m == 1 || (i & 1));
	}
	return n;
}

/* The event (Task 12c) on drive 1: a reset (spdk_nvme_ctrlr_reset() of controller 1: its admin queue's disconnect,
 * the target's controller disable taking the drive down, its queues deleted (the commands at the drive lost) and
 * created again (bound at their Create I/O SQ), the host's reconnect), a failure (nvme_ctrlr_fail(): the drive stays
 * down, its late completions still come) or qp[1]'s disconnect (a free: it returns with no IO of its group out) */
static void
rm_event(struct spdk_nvme_qpair *qp[2], const struct iau2_drive_cfg *dc, uint32_t next)
{
	struct iau2_glue_req r = { .kind = IAU2_GR_DOWN, .drive = 1 };
	uint32_t i, j;

	if (g_rm_mode == RM_RFREE) {	/* spdk_nvme_ctrlr_free_io_qpair(): the drain at its start, then the disconnect */
		CU_ASSERT(qp[1]->iau_kind == NVME_IAU_KIND_IAU2 && !nvme_iau2_defer_free(qp[1]));
		g_ut_ops.ctrlr_disconnect_qpair(&g_ut_ctrlr[1], qp[1]);
		CU_ASSERT(rm_group1_out(next) == 0 && qp[1]->iau2 == 0 && g_ut_stock_disconnects == 1);
		g_rm_freed = 1;
		return;
	}
	for (i = 1; i < RM_N; i += 2) {
		if (g_rm[i].t_sub != 0 && g_rm[i].calls == 0) {
			g_rm[i].rst = 1;
			g_rm_nrst++;
		}
	}
	ut_admin_disconnect(1, g_rm_mode == RM_RDEAD);
	CU_ASSERT(iau2_glue_call_inst(g_rm_gp, g_rm_m, &r, g_rm_roles) == 0);
	if (g_rm_mode == RM_RDEAD) {
		return;
	}
	__atomic_store_n(&g_rm_pause, 1, __ATOMIC_RELEASE);
	while (!__atomic_load_n(&g_rm_paused, __ATOMIC_ACQUIRE)) {
		sched_yield();
	}
	for (i = j = 0; i < g_rm_nhold; i++) {	/* drive 1's queues are 2 and 3 */
		if (g_rm_hold[i].q < 2) {
			g_rm_hold[j++] = g_rm_hold[i];
		}
	}
	g_rm_nhold = j;
	g_rm_head[2] = g_rm_head[3] = 0;
	__atomic_store_n(&g_rm_tail[2], 0, __ATOMIC_RELEASE);
	__atomic_store_n(&g_rm_tail[3], 0, __ATOMIC_RELEASE);
	__atomic_store_n(&g_rm_pause, 0, __ATOMIC_RELEASE);
	if (g_rm_mode == RM_RDF) {	/* spdk_nvme_ctrlr_disconnect() done, then the free (the controller deleted): no
					 * reconnect will come; it returns with nothing of the group out */
		g_ut_ctrlr[1].is_destructed = true;	/* the detach frees its qpairs: their commands DNR 1 */
		CU_ASSERT(qp[1]->iau_kind == NVME_IAU_KIND_IAU2 && !nvme_iau2_defer_free(qp[1]));
		CU_ASSERT(rm_group1_out(next) == 0 && g_iau2_drive[1].rst == IAU2_RST_DEAD);
		g_ut_ops.ctrlr_disconnect_qpair(&g_ut_ctrlr[1], qp[1]);
		g_ut_ctrlr[1].is_disconnecting = g_ut_ctrlr[1].is_resetting = g_ut_ctrlr[1].is_destructed = false;
		g_rm_freed = 1;
		return;
	}
	r = (struct iau2_glue_req) { .kind = IAU2_GR_ATTACH, .drive = 1, .queue = 0, .dc = *dc };
	CU_ASSERT(iau2_glue_call_inst(g_rm_gp, g_rm_m, &r, g_rm_roles) == 0);
	r.queue = 1;
	CU_ASSERT(iau2_glue_call_inst(g_rm_gp, g_rm_m, &r, g_rm_roles) == 0 &&
		  RM_A(2)->drive[1].gate == IAU2_GATE_FRESH);
	g_ut_ctrlr[1].is_disconnecting = false;
	CU_ASSERT(g_ut_ops.ctrlr_connect_qpair(&g_ut_ctrlr[1], qp[1]) == 0);
	g_ut_ctrlr[1].is_resetting = false;
}

/* the attachments' counters the checks use, summed over the groups (one, or one per instance); their in-flight IOs */
static uint32_t
rm_sum(struct spdk_nvme_transport_poll_group *const *tgs, struct nvme_iau2_stats *st,
       __typeof__(((struct nvme_iau2_att *)0)->xs) *xs)
{
	const struct nvme_iau2_att *b;
	uint32_t k, inflight = 0;

	memset(st, 0, sizeof(*st));
	memset(xs, 0, sizeof(*xs));
	for (k = 0; k < g_rm_m; k++) {
		b = ut_att(tgs[k]);
		inflight += b->inflight;
		st->busy += b->st.busy;
		st->declined += b->st.declined;
		st->cb_fallback += b->st.cb_fallback;
		xs->resent += b->xs.resent;
		xs->retries += b->xs.retries;
		xs->giveups += b->xs.giveups;
		xs->drvcmds += b->xs.drvcmds;
		xs->ended += b->xs.ended;
	}
	return inflight;
}

static void
rm_run(int mode, uint32_t ios)
{
	struct iau2_cfg cfg = { .slots = 64, .cores = 1, .guarantee = 0, .drives = 2,
				 .queues_per_drive = IAU2_QUEUES_PER_DRIVE, .positions = RM_P, .hold_ns = 0,
				 .tick_ns = g_rm_tick_ns, .host_ptr = rm_host_ptr };
	struct iau2_glue_hooks h = { .now_ns = rm_now, .map = rm_map, .sq_tail = rm_sq_tail };
	struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 4096, .max_blocks = 64, .queues = IAU2_QUEUES_PER_DRIVE };
	struct nvme_pcie_qpair pq[2];
	struct spdk_nvme_qpair *qp[2];
	struct spdk_nvme_transport_poll_group *tgs[2];
	struct nvme_iau2_att *a;
	pthread_t te[6], td;
	uint64_t inflight, dropped, timeouts, late, inuse_all, quar;
	uint32_t k;
	struct iau2_glue_req gr = { .kind = IAU2_GR_ATTACH, .drive = 1, .queue = 0 };
	uint64_t t_up = 0;
	uint32_t early = 0;
	struct nvme_iau2_stats st;
	__typeof__(((struct nvme_iau2_att *)0)->xs) xs;
	uint32_t i, next = 0, hold = 0, bits = 0, us = g_nvme_iau2_detach_us, lists;
	uint64_t t0, polls = 0;
	char ev[512];
	int rc, evd = 0;

	ut_reset();
	g_ut_is_retry = ut_is_retry_spdk;
	g_rm_mode = mode;
	g_nvme_iau_cfg.iau2_reset = mode == RM_RRETRY;	/* SPDK_IAU2_RESET */
	g_rm_nrst = g_rm_rgiven = g_rm_enxio = g_rm_dpt = 0;
	g_rm_freed = g_rm_pause = g_rm_paused = 0;
	memset(g_rm_head, 0, sizeof(g_rm_head));
	if (getenv("UT_IAU2_TICK_MS") != NULL) {
		g_rm_tick_ns = strtoull(getenv("UT_IAU2_TICK_MS"), NULL, 10) * 1000000ull;
	}
	cfg.tick_ns = g_rm_tick_ns;
	cfg.slots = getenv("UT_IAU2_SLOTS") != NULL ? (uint32_t)strtoul(getenv("UT_IAU2_SLOTS"), NULL, 10) : cfg.slots;
	g_rm_depth = getenv("UT_IAU2_DEPTH") != NULL ? (uint32_t)strtoul(getenv("UT_IAU2_DEPTH"), NULL, 10) : g_rm_depth;
	g_rm_n = getenv("UT_IAU2_IOS") != NULL ? (uint32_t)strtoul(getenv("UT_IAU2_IOS"), NULL, 10) : ios;
	g_rm_nohold = getenv("UT_IAU2_NOHOLD") != NULL && strcmp(getenv("UT_IAU2_NOHOLD"), "1") == 0;
	g_rm_roles = getenv("UT_IAU2_ROLES") != NULL && strcmp(getenv("UT_IAU2_ROLES"), "3") == 0 ? 3 : 2;
	cfg.r_thread = g_rm_roles == 3;
	g_rm_m = getenv("UT_IAU2_INSTANCES") != NULL && strcmp(getenv("UT_IAU2_INSTANCES"), "2") == 0 ? 2 : 1;
	/* 3 roles run with one instance only; m = 2: a free drains only its own group (the other's IOs run on) */
	SPDK_CU_ASSERT_FATAL(g_rm_m == 1 || g_rm_roles == 2);
	cfg.cores = g_rm_m;
	g_nvme_iau_cfg.iau2_instances = g_rm_m;	/* SPDK_IAU2_INSTANCES */
	SPDK_CU_ASSERT_FATAL(g_rm_n > 0 && g_rm_n <= 200000);
	g_rm = calloc(RM_N, sizeof(*g_rm));
	SPDK_CU_ASSERT_FATAL(g_rm != NULL);
	for (i = 0; i < RM_N; i++) {
		rm_plan(&g_rm[i], i);
	}
	memset(g_rm_att, 0, sizeof(g_rm_att));
	memset(g_rm_tail, 0, sizeof(g_rm_tail));
	g_rm_bad = g_rm_done = g_rm_out = g_rm_aborts = g_rm_cancelled = g_rm_given = g_rm_nhold = 0;
	g_rm_dbad = g_rm_held = g_rm_nlate = g_rm_aans = 0;
	for (g_rm_nfree = 0; g_rm_nfree < RM_REQS; g_rm_nfree++) {
		g_rm_free[g_rm_nfree] = g_rm_nfree;
	}
	for (k = 0; k < g_rm_m; k++) {
		SPDK_CU_ASSERT_FATAL(iau2_glue_init(&g_rm_gs[k], &cfg, &h, 0) == 0);
		g_rm_gs[k].inst = (uint8_t)k;
		g_rm_gs[k].ninst = (uint8_t)g_rm_m;
		CU_ASSERT(iau2_glue_add_page(&g_rm_gs[k], g_ut_page[0], NULL) == 0 &&
			  iau2_glue_add_page(&g_rm_gs[k], g_ut_page[1], NULL) == 1);
	}
	/* drive 1 as the target attaches it: one queue bound, so not up (intake: BUSY Namespace Not Ready, the host's
	 * held ones wait for stock passes) until its second queue is bound below */
	gr.dc = dc;
	CU_ASSERT(iau2_drive_attach(RM_A(0), 0, &dc) == 0 && iau2_glue_call_inst(g_rm_gp, g_rm_m, &gr, 0) == 0 &&
		  RM_A(2)->drive[1].up == 0);
	ut_add_drives();
	__atomic_store_n(&g_rm_run, 1, __ATOMIC_RELEASE);
	for (i = 0; i < g_rm_m * g_rm_roles; i++) {
		SPDK_CU_ASSERT_FATAL(pthread_create(&te[i], NULL, rm_engine,
						    (void *)(uintptr_t)(i / g_rm_roles << 8 | i % g_rm_roles)) == 0);
	}
	SPDK_CU_ASSERT_FATAL(pthread_create(&td, NULL, rm_drive, NULL) == 0);
	g_nvme_iau2_detach_us = 100000000;	/* ut ticks */
	tgs[0] = ut_group();
	tgs[1] = g_rm_m > 1 ? ut_group() : tgs[0];
	for (i = 0; i < 2; i++) {	/* m = 2: qpair i in group i, core i, drive i */
		g_ut_ctrlr[i].flags = SPDK_NVME_CTRLR_SGL_SUPPORTED;
		qp[i] = ut_qpair(&pq[i], &g_ut_ctrlr[i], 1, tgs[i]);
		CU_ASSERT(g_ut_ops.ctrlr_connect_qpair(&g_ut_ctrlr[i], qp[i]) == 0);
	}
	CU_ASSERT(g_iau2_drive[0].ctrlr == &g_ut_ctrlr[0] && g_iau2_drive[1].ctrlr == &g_ut_ctrlr[1]);
	a = ut_att(tgs[0]);
	t0 = rm_now(NULL);
	while ((g_rm_done < RM_N || g_rm_nlate != 0 || g_rm_aans < g_rm_aborts) && rm_now(NULL) - t0 < 300000000000ull &&
	       g_rm_bad < 5) {
		while (next < RM_N && g_rm_out < g_rm_depth) {
			/* while drive 1 is down in the host (a reset in progress, or dead), its IOs may end with it */
			if (evd && (next & 1) && !g_rm_freed &&
			    __atomic_load_n(&g_iau2_drive[1].rst, __ATOMIC_RELAXED) != IAU2_RST_UP) {
				g_rm[next].rst = mode == RM_RDEAD ? 2 : 1;
			}
			rc = rm_submit(&g_ut_ns[(next & 1) && !g_rm_freed], qp[(next & 1) && !g_rm_freed], next);
			if (rc == -ENOMEM) {
				break;
			}
			if (rc == -ENXIO && g_rm[next].rst == 2) {	/* a dead drive's: refused at once, as native */
				g_rm[next].calls = g_rm[next].acalls = g_rm[next].abit = 1;
				g_rm_done++;
				g_rm_enxio++;
				g_rm_dpt += g_rm[next].op == RM_PT;	/* the request path declines a dead drive's */
				next++;
				continue;
			}
			CU_ASSERT(rc == 0);
			g_rm_out++;
			next++;
		}
		for (k = 0; k < g_rm_m; k++) {
			g_ut_ops.poll_group_process_completions(tgs[k], 0, NULL);
		}
		polls++;
		if (mode != RM_NONE && !evd && t_up != 0 && g_rm_done >= RM_N / 2) {
			evd = 1;
			rm_event(qp, &dc, next);
		}
		if (t_up == 0 && rm_now(NULL) - t0 > 50000000) {	/* 50 ms: drive 1's second queue bound, it comes up */
			gr.queue = 1;
			t_up = rm_now(NULL);	/* before: the drive may take IOs as soon as the engine executed it */
			CU_ASSERT(iau2_glue_call_inst(g_rm_gp, g_rm_m, &gr, g_rm_roles) == 0);
		}
		for (i = 0; i < g_rm_nlate; i++) {	/* announced by now, or done: the IO runs on, bit 0 = 1 */
			struct rm_io *io = &g_rm[g_rm_late[i]];

			rc = nvme_iau2_cmd_abort_ext(qp[(io->id & 1) && !g_rm_freed]->ctrlr, qp[(io->id & 1) && !g_rm_freed], io,
						     rm_abort_cb, io);
			CU_ASSERT(rc == 0 || rc == -ENOMEM);
			if (rc != 0) {
				break;
			}
			g_rm_aborts++;
		}
		memmove(g_rm_late, g_rm_late + i, (g_rm_nlate - i) * sizeof(g_rm_late[0]));
		g_rm_nlate -= i;
	}
	for (i = 0; i < RM_N; i++) {	/* every callback once; an abort's bit 0 is 0 exactly when its IO was cancelled */
		bits += g_rm[i].calls != 1;
		if (g_rm[i].plan == RM_ABORT) {	/* the event's give-up may end one the abort did not cancel */
			bits += g_rm[i].acalls != 1 || (g_rm[i].rst != 1 &&
				(g_rm[i].abit == 0) != (g_rm[i].st == RM_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 0, 1)));
		}
		hold += g_rm[i].plan == RM_HOLD;
		/* drive 1's IOs submitted before it came up were refused (Namespace Not Ready) and reached it after */
		bits += (i & 1) && g_rm[i].op != RM_FLUSH && g_rm[i].plan != RM_ABORT && g_rm[i].t_sub < t_up &&
			__atomic_load_n(&g_rm[i].t_rd[0], __ATOMIC_RELAXED) < t_up;
		early += (i & 1) && g_rm[i].t_sub < t_up;
	}
	inflight = rm_sum(tgs, &st, &xs);
	CU_ASSERT(g_rm_done == RM_N && g_rm_bad == 0 && inflight == 0 && t_up != 0 && early > 0);
	CU_ASSERT(bits == 0);
	for (k = 0; k < g_rm_m; k++) {
		a = ut_att(tgs[k]);
		for (i = a->lfree, lists = 0; i != 0 && lists <= NVME_IAU2_LISTS; i = a->lent[i - 1].next, lists++) {
		}
		CU_ASSERT(lists == NVME_IAU2_LISTS);	/* every list back */
	}
	CU_ASSERT(g_rm_nfree == RM_REQS);	/* every request back */
	CU_ASSERT((g_rm_depth <= cfg.slots * g_rm_m || (st.busy > 0 && xs.resent > 0)) && xs.retries > 0 &&
		  xs.giveups > 0 && g_rm_cancelled > 0 && st.declined == g_rm_dpt && st.cb_fallback == 0);
	if (mode != RM_NONE) {	/* the event happened: drive commands DRIVE_DOWN and the follow-up; IOs in flight */
		CU_ASSERT(evd && (mode == RM_RFREE || (g_rm_nrst > 0 && xs.drvcmds == 2)));
		/* m = 2: only the group using drive 1 (core 1) sent them (iau2_rst_poll()); a free sends none */
		CU_ASSERT(g_rm_m == 1 || (ut_att(tgs[0])->xs.drvcmds == 0 &&
					  ut_att(tgs[1])->xs.drvcmds == (mode == RM_RFREE ? 0 : 2)));
		CU_ASSERT(mode != RM_RGIVEUP || g_rm_rgiven > 0);
		CU_ASSERT(mode != RM_RDEAD || g_rm_enxio > 0);
	}
	/* the withheld ones come in; then every slot is free again (quarantined ones by their late completion; a dead
	 * drive's that may still be at it stay quarantined: their completions dropped while it was down) */
	while (__atomic_load_n(&g_rm_held, __ATOMIC_ACQUIRE) != 0 && rm_now(NULL) - t0 < 400000000000ull) {
		for (k = 0; k < g_rm_m; k++) {
			g_ut_ops.poll_group_process_completions(tgs[k], 0, NULL);
		}
	}
	rm_sum(tgs, &st, &xs);	/* the groups are freed by their destroy */
	for (k = 0; k < g_rm_m; k++) {
		CU_ASSERT(g_ut_ops.poll_group_destroy(tgs[k]) == 0);
	}
	for (i = 0; i < 1000000; i++) {
		for (k = 0, inuse_all = quar = 0; k < g_rm_m; k++) {
			inuse_all += iau2_core_in_use(&g_rm_gs[k].a, k);
			quar += g_rm_gs[k].a.finish.quarantined;
		}
		if (mode == RM_RDEAD || mode == RM_RDF ? inuse_all == quar : inuse_all == 0 && quar == 0) {
			break;
		}
		sched_yield();
	}
	__atomic_store_n(&g_rm_run, 0, __ATOMIC_RELEASE);
	for (i = 0; i < g_rm_m * g_rm_roles; i++) {
		pthread_join(te[i], NULL);
	}
	pthread_join(td, NULL);
	iau2_glue_evidence_all((const struct iau2_glue *const *)g_rm_gp, g_rm_m, g_rm_roles, ev, sizeof(ev));
	for (k = 0, inuse_all = quar = dropped = timeouts = late = 0; k < g_rm_m; k++) {
		inuse_all += iau2_core_in_use(&g_rm_gs[k].a, k);
		quar += g_rm_gs[k].a.finish.quarantined;
		dropped += g_rm_gs[k].a.finish.dropped;
		timeouts += g_rm_gs[k].a.finish.timeouts;
		late += g_rm_gs[k].a.finish.late;
	}
	printf("\nIAU2_REAL ios=%u polls=%" PRIu64 " busy=%" PRIu64 " resent=%" PRIu64 " retries=%" PRIu64 " giveups=%"
	       PRIu64 " aborts=%u cancelled=%u held=%u held_given_up=%u timeouts=%" PRIu64 " late=%" PRIu64 " in_use=%" PRIu64
	       " quarantined=%" PRIu64 " bad=%u not_up=%u event=%s at_event=%u ended_by_it=%u enxio=%u drvcmds=%" PRIu64
	       " ended=%" PRIu64 " dropped=%" PRIu64 " instances=%u ms=%" PRIu64 "\n%s\n", g_rm_done, polls, st.busy,
	       xs.resent, xs.retries, xs.giveups, g_rm_aborts, g_rm_cancelled, hold, g_rm_given, timeouts, late, inuse_all,
	       quar, g_rm_bad, early,
	       (const char *[]) { "none", "giveup", "retry", "dead", "free", "discfree" }[mode], g_rm_nrst, g_rm_rgiven, g_rm_enxio,
	       xs.drvcmds, xs.ended, dropped, g_rm_m, (rm_now(NULL) - t0) / 1000000, ev);
	if (mode == RM_RDEAD || mode == RM_RDF) {	/* the rules quarantine what may still be at the dead drive */
		CU_ASSERT(inuse_all == quar);
	} else {
		CU_ASSERT(inuse_all == 0 && quar == 0);
		CU_ASSERT(dropped == 0 || mode != RM_NONE);	/* a drive being reset drops completions */
	}
	CU_ASSERT(g_rm_nohold || (timeouts > 0 && late > 0));
	CU_ASSERT(g_rm_dbad == 0);
	CU_ASSERT(g_iau2_cores == 0);
	for (k = 0; k < g_rm_m; k++) {
		iau2_glue_fini(&g_rm_gs[k]);
	}
	g_nvme_iau2_detach_us = us;
	free(g_rm);
	g_rm = NULL;
}

/* UT_IAU2_RESET (Task 12c): giveup, retry, dead, free, discfree; unset: none */
static void
test_iau2_real_model(void)
{
	const char *e = getenv("UT_IAU2_RESET");
	int m = RM_NONE;

	if (e != NULL) {
		m = strcmp(e, "giveup") == 0 ? RM_RGIVEUP : strcmp(e, "retry") == 0 ? RM_RRETRY : strcmp(e, "dead") == 0 ?
		    RM_RDEAD : strcmp(e, "free") == 0 ? RM_RFREE : strcmp(e, "discfree") == 0 ? RM_RDF : -1;
		SPDK_CU_ASSERT_FATAL(m >= 0);
	}
	rm_run(m, 200000);
}

/* the five events, 20,000 IOs each (Task 12c) */
static void
test_iau2_real_reset(void)
{
	int m;

	for (m = RM_RGIVEUP; m <= RM_RDF; m++) {
		rm_run(m, 20000);
	}
}

static void
iau2_ut_suite(void)
{
	CU_pSuite suite = CU_add_suite("nvme_iau2", NULL, NULL);

#ifdef UT_IAU2_REAL_ONLY	/* the TSan build: the threaded run against the real model alone */
	CU_ADD_TEST(suite, test_iau2_real_model);
	return;
#endif
	CU_ADD_TEST(suite, test_iau2_cfg_check);
	CU_ADD_TEST(suite, test_iau2_override_ops);
	CU_ADD_TEST(suite, test_iau2_unset);
	CU_ADD_TEST(suite, test_iau2_ctrlr_add);
	CU_ADD_TEST(suite, test_iau2_attach);
	CU_ADD_TEST(suite, test_iau2_attach_fail);
	CU_ADD_TEST(suite, test_iau2_detach);
	CU_ADD_TEST(suite, test_iau2_submit_poll);
	CU_ADD_TEST(suite, test_iau2_decline);
	CU_ADD_TEST(suite, test_iau2_cb_table);
	CU_ADD_TEST(suite, test_iau2_enomem);
	CU_ADD_TEST(suite, test_iau2_rec_bound);
	CU_ADD_TEST(suite, test_iau2_stock_db);
	CU_ADD_TEST(suite, test_iau2_req_ops);
	CU_ADD_TEST(suite, test_iau2_req_stock);
	CU_ADD_TEST(suite, test_iau2_req_sgl);
	CU_ADD_TEST(suite, test_iau2_req_split);
	CU_ADD_TEST(suite, test_iau2_ns_entries);
	CU_ADD_TEST(suite, test_iau2_ns_stock);
	CU_ADD_TEST(suite, test_iau2_ns_threads);
	CU_ADD_TEST(suite, test_iau2_ns_ext);
	CU_ADD_TEST(suite, test_iau2_million);
	CU_ADD_TEST(suite, test_iau2_busy_requeue);
	CU_ADD_TEST(suite, test_iau2_notice_policy);
	CU_ADD_TEST(suite, test_iau2_abort_ext);
	CU_ADD_TEST(suite, test_iau2_held_answer);
	CU_ADD_TEST(suite, test_iau2_reset_giveup);
	CU_ADD_TEST(suite, test_iau2_reset_retry);
	CU_ADD_TEST(suite, test_iau2_reset_refused);
	CU_ADD_TEST(suite, test_iau2_dead);
	CU_ADD_TEST(suite, test_iau2_qpair_free);
	CU_ADD_TEST(suite, test_iau2_disc_then_free);
	CU_ADD_TEST(suite, test_iau2_disc_no_block);
	CU_ADD_TEST(suite, test_iau2_reset_no_att);
	CU_ADD_TEST(suite, test_iau2_fail_in_connect);
	CU_ADD_TEST(suite, test_iau2_free_mid_reset);
	CU_ADD_TEST(suite, test_iau2_free_two_mid_reset);
	CU_ADD_TEST(suite, test_iau2_disc_remove_free);
	CU_ADD_TEST(suite, test_iau2_inst_numbering);
	CU_ADD_TEST(suite, test_iau2_inst_reset_sender);
	CU_ADD_TEST(suite, test_iau2_inst_xinst_reset);
	CU_ADD_TEST(suite, test_iau2_rst_sender_gone);
	CU_ADD_TEST(suite, test_iau2_inst_recreate);
	CU_ADD_TEST(suite, test_iau2_real_reset);
	CU_ADD_TEST(suite, test_iau2_real_model);
}
