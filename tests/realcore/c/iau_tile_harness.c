/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * IAU-next P4.5: the IAU tile host harness (plan 2026-10-17-iau-next-p4.md rev 2 Task P4.5 Step 4, with the
 * controller's superseded items).  Links spdk/lib/nvme/nvme_iau.c (the tile host) and nvme_pcie_common.c (the
 * stock PCIe qpair it builds on) with iau_tile_stubs.c and the model target in iau_tile_target.c, which runs the
 * real target decisions (vfio_user_iau_tile_bind.c) and the real tile engine (vfio_user_iau_tile.c) against a model
 * SSD.  The host is driven through the transport ops table that nvme_iau_select_ops() fills (as the vfio-user
 * registration does), with the generic layer's connect / disconnect / free sequences modelled here.
 *
 * Every case runs in its own forked child (the library reads SPDK_IAU_* once per process) with stderr
 * captured, so evidence lines can be checked.  Output: one line per case and "iau_tile_abi: N/139 PASS"; exit 0 only
 * if all pass.  Run one case: iau_tile_abi <1..139>.  IAU_TILE_KEEP_ERR=1 keeps a passing case's stderr file.
 * The generic layer is modelled in stock call order (P4.8 fix I3): spdk_nvme_qpair_process_completions() with
 * check_enabled() (CONNECTED -> ENABLED and the queued requests' resubmission; a set failure reason disconnects a
 * non-PCIe qpair, RESET reinitializes it), the removed-controller aborts, err_req_head expiry, the deferred free and
 * the resubmission / aborting_queued_req completion after the transport poll; nvme_transport_ctrlr_connect_qpair()
 * (the failure reason cleared, a synchronous connect ends CONNECTED); spdk_nvme_ctrlr_free_io_qpair() (its
 * DISCONNECTING loop, its not-DISCONNECTED and failed-remove exits); the poll-group list moves with their transport
 * ops.
 *  1 connect: registration (GCB member line, QCFG, QCFG2) published before Create I/O CQ / SQ; private group
 *    of one; doorbells redirected to the CQ sink; evidence lines
 *  2 128 reads: one callback each, success, sqid = route, cid = the engine tag; one doorbell per poll with
 *    delay_cmd_submit; descriptor words; no SSD doorbell write.  P4.7e: the fast IO test against
 *    iau_tile_cmd_is_io() (597888 commands); error injection (armed by the application and inside a callback);
 *    NULL cb_fn; payload_size 0; fix round: SGL / metadata (-ENOTSUP) and unaligned (-EINVAL) submits roll
 *    back the index, inflight[], queue_depth and the credit and write nothing; fused READ / WRITE carry the fuse
 *    bits; a child request's d2 = buf + payload_offset; no stale entry after a refused submit; w0 = 0 records
 *    (fast, armed and not, and cold) take the generic path and skip the NULL call
 *  3 credits: at credits in flight the next submit is -EAGAIN (queued_requests); the first callback at full
 *    credits resubmits and succeeds: its index and credit are back before the callback (R55), on the inline
 *    path and on the cold one (a retried success and a final DNR error through nvme_iau_req_done())
 *  4 in-flight index reuse over 3000 IOs: tables back to free, num_outstanding_reqs 0
 *  5 DNR=1 error (IO kind and RAW): PARKED record -> RELEASE written before the callback; printed once
 *  6 DNR=0 error: IO kind REISSUE + a pending entry, the retried success (retries 1) goes cold and clears it,
 *    one callback, the SSD saw the same SQE twice with the same cid; RAW: RELEASE + a new RAW from req->cmd
 *  7 retries exhausted (5 errors, retry_count 4): the error is delivered, req->retries 4, RELEASE first; the
 *    same for a RAW (R60)
 *  8 print control: disable_error_logging prints nothing
 *  9 max_completions 1: at most one callback per poll
 * 10 ring wrap: more than 3 x ring entries IOs; phases flip; no stray record
 * 11 delete with IO in flight: FLUSH -> Delete SQ (wait) -> the model target detaches (posted CQEs normal, the
 *    rest ABORTED_SQ_DELETION, R_DETACHED) -> drain to GONE && queue_depth 0 && ctrl_inflight 0 -> abort_q
 *    entries completed with cdw0 bit0 1 -> Delete CQ only then -> IAU_TILE_STATS lost=0 pend_left=0.  P4.5 fix
 *    round 1: 70 never-fetched descriptors end through the target's final fetch (no LOST, 11b); the engine
 *    dropped (emit=false) still ends LOST at the drain bound (11b', a test-only bound, R56); a control
 *    outstanding at R_DETACHED (11c); abort_q completed and freed on the removed (qpair_abort_reqs and delete)
 *    and in-reset paths (11e, 11f); a drain callback freeing another qpair and itself (11g, R54); a failed
 *    Delete I/O SQ: on a live route no R_DETACHED comes, LOST, no Delete I/O CQ (11h); on a route already GONE
 *    no Delete I/O CQ either (it needs a successful Delete I/O SQ), not LOST, memory freed (11i) (R58b); every
 *    callback sees queue_depth = its qpair's outstanding - 1 (R16)
 * 12 refusals at create (page, namespaces, shadow doorbells, page size, qid, queue size, extended LBA, sector
 *    size), the configuration rules, and the connect guard: a reconnect on a live route is refused
 *    (IAU_TILE_RESET_REFUSED); after the target's disable the reconnect drains, rejoins with the next member
 *    gen, re-publishes before Create I/O CQ / SQ, and IO runs on descriptors that carry the new gen; fix round
 *    1: abort_q completed at the rejoin (R23); GAP18 (8 in flight, the target's disable, a normal poll whose
 *    callbacks resubmit: each ends once, the leftovers' resubmits at R_DETACHED get -ENXIO, the reconnect is
 *    not LOST; R61, m2); GAP19 (a PARKED RAW consumed after the disable: RELEASE + new RAW, then one
 *    ABORTED_SQ_DELETION); R15 (a pending entry, an IO kind's REISSUE, delivered at R_DETACHED: its callback's
 *    resubmit gets -ENXIO, nothing left in flight); a wrong-gen FLUSH is orphaned and a gen > 0 FLUSH acts
 *    (R03); a reconnect after a
 *    failed Create I/O SQ (R22); a never-fetched descriptor at a disable ends through the final fetch and the
 *    reconnect succeeds (E); LOST stays terminal (white box)
 * 13 stride 48 lever: 64 reads, the six words packed; RAW refused
 * 14 private ring sizes: d_entries = r_entries = iau_tile_private_entries(credits) for several credits
 * 15 a PARKED record read after the host's FLUSH: no disposition, not printed; FLUSH's final record delivers
 *    it once and is printed once (R45) (and with the detach first: R_DETACHED delivers the pending entry once,
 *    dnr, R61); stray records (no member, fast and cold) counted and never dereferenced (R11 / R42b); an
 *    R_DETACHED without CLOSED ends no in-flight command: one ends through its later record, two LOST at the
 *    drain bound (fix round 2); a final error on a FLUSHED route delivered and printed once (R36)
 * 16 a long mixed run (errors, retries, RAW, RCONS on): written - GCB d_head < d_entries after every poll,
 *    d_head monotonic, no engine tripwire
 * P4.8 group rings (SPDK_IAU_GROUP=1; a modelled generic poll group, a second controller): 17-63, one comment per
 *    case below (17-28 are rev 1's 15-26; 29, 30 rev 2's; 31, 32 the A2 extras; 33-37 found by the mutant pass;
 *    38-43 the P4.8 fix round: I1 38-39, m3/R12/R21/R30 40, M05/M35 41, M06 42, m2 43; 44-48 fix round 2: N10 44,
 *    N14 45, n3 46, n2/R05b 47, N06 48; fix round 3: RV46 49, the ABBA trylock 50; P4.8e, the group-pass
 *    doorbell policy (SPDK_IAU_DB_BATCH): 51-55; the P4.8 verification's additions: EOWNERDEAD 56, a refused
 *    flag-deferred free 57; the P4.8e fix round's rounds: the reviewer's K = 2 case 58 (I1), exact counts 59-63
 *    (m1)). Every shared member's Delete I/O SQ / CQ is checked under its controller lock (n1).
 *    At every case's end both controllers' lock depths are 0 and another thread can take their locks (the
 *    controller locks are robust and recursive, as stock makes them).
 * P4.9 the request-free fast path (SPDK_IAU_FAST=1; nvme_iau_fast_rw() called as the nvme_ns_cmd.c entries call it,
 *    P4.9b; a declined IO goes to nvme_ns_cmd_rw_contig(), the stock body, here a recording stub): 64-71 are rev 1's 27-34 (rev 2's 31-38: 64 a qualifying read, 65 every disqualifier with rev 2's len >
 *    128 KiB and extended-LBA additions, 66 mixed with requests, 67 DNR = 0 REISSUE with the echo, 68 DNR = 1
 *    RELEASE first, 69 FUA / LR, 70 the engine PRP list, 71 no credit: decline and queue); 72-78 the STATE notes and
 *    D14 rules (72 a NULL cb_fn on every path, 73 the CLOSED walk on a private ring with a RAW SQE slot and a
 *    REISSUE in the unfetched tail, 74 the walk per ring on a shared group filtered by route and gen, 75 a removed
 *    member's request-free records through slow_record() / cold_cb(), 76 the group pass with request-free IO and
 *    the doorbell bound at the default db_batch, 77 the configuration and iau_fast's lifecycle, 78 DV19 lost
 *    counting on a removed / resetting controller, 79 the walk's order: a route still ACTIVE at its ring's CLOSED
 *    goes GONE before the walk's callbacks run). P4.9b (the P4.9 review's surviving mutants R06 / R09): 80 an LBA
 *    >= 2^32 in d1 and the SSD's cdw10 / cdw11, 81 a route still FLUSHING at its ring's CLOSED goes GONE (no LOST).
 * P4.10a semantics (plan rev 2 cases 39-52 as 82-95; then R04, n4 and the P4.9 review's I1): 82 a timeout notice
 *    (request-backed, request-free, re-issued: once each), 83 a timeout registered after connect (none; the next
 *    connect latches it, DV7), 84 a controller not READY (dropped), 85 abort_ext by cookie on request-free IO (ack at
 *    once, ABORTED_BY_REQUEST at the CQE, slots == credits), 86 abort_ext on request-backed IO (and RAW), 87 no match
 *    (cdw0 bit0 1; a GONE route: -ENOENT / -ENXIO; not an IAU qpair: DECLINE), 88 queued requests matched (and a
 *    removed controller's stock path), 89 abort by cid from a timeout notice (a stale gen marks nothing), 90 three
 *    aborts on two control credits, 91 disconnect mid-flight, 92 disconnect with PARKED records unconsumed, 93 the
 *    target's detach with RETRYs pending, 94 a shared route reused with gen + 1 (and a disconnected member's IO
 *    completed by the group passes), 95 qpair_abort_reqs (A5, DV19, M1), 96 never-fetched controls at a shared CLOSED
 *    (R04), 97 a controller reset with group members (n4: the reconnect deferred to the group's thread), 98 / 99 a free
 *    during a reset after its disable (private / shared: the drain ends everything), 100 a reset's private reconnect,
 *    101 the DV19 situations (a drain timeout, a rejoin that cannot drain).
 * P4.10d (the P4.10a review's host fixes; a controller reset's disable is modelled as stock runs it: reset_begin() makes
 *    the admin queue DISCONNECTING, its polls run the disable, dis_poll()): 102 a deferred member's reconnect nested in
 *    a ring pass after the reset is deferred again (I1, the review's PX1), 103 the walk's range clamp (I3: a stale
 *    GCB d_head more than a lap behind), 104 / 105 a drain that ends at the bound ends the unfetched request-free IO by
 *    the cold D walk, a late fetch of it is a stray (DV19 case 2; private, shared), 106 the same at a rejoin's bound,
 *    107 / 108 a free during a reset before its disable runs the disable and drains (DV19 case 3; private, shared), 109
 *    DV19 case 3's residual (a free nested in that run of the disable; a disable that does not finish), 110 no queued
 *    control written on a GONE route (R05), 111 an abort context ended with a control pending reports what it marked
 *    (R13), 112 abort by cid on a FLUSHING route (R14), 113 the re-deferral is the group thread's only (a foreign
 *    thread's nested reconnect is refused, DV26).  Cases 11 (11f'), 44 and 78 model the reset's disable the same way.
 * P4.10c: 114-117 RAW (plan 53-56), 118-119 the ctx region. P4.10f (the P4.10c/d/e review): 120 / 121 a rejoin that
 *    ends LOST calls nothing back inside the connect op; a callback that frees its qpair is safe (I1; private: the end
 *    at the delete, shared: at the attention pass), 122 the equal-credit join rule (I3, A23: the review's queue-size
 *    counterexample no longer reaches CTX_FRAG; a smaller queue refused; the region filled exactly), 123 / 124 RAW
 *    payloads compared with stock itself (I4: a stock PCIe qpair on the same controller as the oracle; the vfio-user
 *    SGL flags, dword alignment required + MPTR SGL, the PRP path, the DSM quirk), 125 a shared member's owed end with
 *    an abort and no free (I1). 109 (a) drains (I2).
 * P4.11, the S2 ablation (SPDK_IAU_S2=1 on a mode 0 model target: plain SQs on the host's own doorbells, the D19
 *    device-model error knob; plan cases 57-63 as 126-132, plan case 64 as 133): 126 S2 init (the configuration, the
 *    table, the cid split, the stock SQE, refusals), 127 request-free reads through the S2 group poll (direct member
 *    polls, the attention pass's queued requests and deferred deletes), 128 a DNR = 0 error retried on the same cid (the
 *    rebuilt SQE identical), 129 the cookie timeout, 130 a controller reset by the real path (tile in a child process, S2
 *    private and poll-group members; a reconnect outside a reset refused), 131 the late abort by cookie / cid in software,
 *    132 the delete with request-free IO in flight (Delete SQ, the S2 poll, the leftovers once), 133 the microbench
 *    (IAU_TILE_BENCH empty_consume_cyc= doorbell_cyc=; IAU_S2_BENCH).
 * P4.11b, the P4.11 / P4.10f review's fixes (cases 134-; 120-122, 128 and 130-132 strengthened): 134 a stray or
 *    duplicate CQE for a free fast cid (I1: the hot line's idle sentinel; counted, never pushed or called back), 135 a
 *    member failure reported once when another member's callback moved it to the disconnected list (MR12), 136 a
 *    delete inside a controller reset waits for the disable (m7); 130 the owed end stops at the reset's snapshot
 *    (I2, PX4), 122 a refused join keeps its credits (m2, PX5), 120 / 121 the LOST end's dnr and a record after the
 *    rejoin-LOST mark (MP02, MP03), 128 / 131 / 132 the retry's doorbell, an idle tracker cid, marked trackers at the end
 *    and a delete with more CQEs than one poll takes (MR07, MR08, MR04, MR10).
 * P14 Fix B (SPDK_IAU_CB_CACHE=1: d5 = NVME_IAU_W0_IDX | the in-flight index, the callback cached at submit): 137 the
 *    inline completion takes the cached callback and the index from w0 (the request's cb_fn / cb_arg poisoned), 138
 *    every tile case rerun with the knob (not 12, 126-136).
 */
#include "spdk/stdinc.h"
#include "nvme_internal.h"
#include "nvme_pcie_internal.h"
#include "nvme_iau.h"
#include "iau_tile_model.h"
#include <sys/resource.h>
#include <sys/wait.h>

/* ------------------------------------------------------------------ failure reporting */
static char g_errpath[512];
static void (*g_case_end_check)(void);	/* set by setup_ctrlr(): the controller locks are free at a case's end */

static void
dump_stderr_tail(void)
{
	char line[1024];
	char ring[24][1024];
	uint32_t n = 0, i;
	FILE *f;

	fflush(stderr);
	f = fopen(g_errpath, "r");
	if (f == NULL) {
		return;
	}
	while (fgets(line, sizeof(line), f) != NULL) {
		snprintf(ring[n % 24], sizeof(ring[0]), "%s", line);
		n++;
	}
	fclose(f);
	printf("    --- last %u stderr lines ---\n", n < 24 ? n : 24);
	for (i = n < 24 ? 0 : n - 24; i < n; i++) {
		printf("    | %s", ring[i % 24]);
	}
}

#define CHECK(c) do { if (!(c)) { printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
			dump_stderr_tail(); fflush(stdout); _exit(1); } } while (0)

static void
capture_stderr(void)
{
	const char *td = getenv("TMPDIR");
	int fd;

	snprintf(g_errpath, sizeof(g_errpath), "%s/iau_tile_err_XXXXXX", td && td[0] ? td : "/tmp");
	fd = mkstemp(g_errpath);
	if (fd < 0) {
		printf("    FAIL mkstemp(%s)\n", g_errpath);
		_exit(1);
	}
	fflush(stderr);
	dup2(fd, 2);
	close(fd);
}

/* number of captured stderr lines containing every one of the (NULL-terminated) needles */
static int
stderr_lines(const char *needle, ...)
{
	char line[2048];
	const char *nd[8];
	int n = 0, k = 0, i, ok;
	va_list ap;
	FILE *f;

	nd[k++] = needle;
	va_start(ap, needle);
	while (k < 8 && (nd[k] = va_arg(ap, const char *)) != NULL) {
		k++;
	}
	va_end(ap);
	fflush(stderr);
	f = fopen(g_errpath, "r");
	if (f == NULL) {
		return -1;
	}
	while (fgets(line, sizeof(line), f) != NULL) {
		for (i = 0, ok = 1; i < k; i++) {
			ok &= strstr(line, nd[i]) != NULL;
		}
		n += ok;
	}
	fclose(f);
	return n;
}

/* ------------------------------------------------------------------ free() tracking (-Wl,--wrap=free) */
void __real_free(void *p);
void __wrap_free(void *p);
static void *g_watch_free;
static uint32_t g_watch_freed;
void
__wrap_free(void *p)
{
	if (p != NULL && p == g_watch_free) {
		g_watch_freed++;
		g_watch_free = NULL;
	}
	__real_free(p);
}

/* ------------------------------------------------------------------ models needing SPDK structs */
extern uint64_t g_md_now;
extern long g_md_live_allocs;
extern uint32_t g_md_first_ns, g_md_next_ns;
static struct spdk_nvme_ctrlr_process g_proc;
static uint32_t g_print_cmd, g_print_cpl;
static uint16_t g_print_last_sc;	/* the status code of the last completion printed */
static struct spdk_nvme_cmd g_print_last_cmd;	/* the last command printed (P4.9: a request-free IO's from the echo) */

struct spdk_nvme_ctrlr_process *
nvme_ctrlr_get_current_process(struct spdk_nvme_ctrlr *ctrlr)
{
	return &g_proc;
}

void
spdk_nvme_qpair_print_command(struct spdk_nvme_qpair *qpair, struct spdk_nvme_cmd *cmd)
{
	g_print_cmd++;
	g_print_last_cmd = *cmd;
}

void
spdk_nvme_qpair_print_completion(struct spdk_nvme_qpair *qpair, struct spdk_nvme_cpl *cpl)
{
	g_print_cpl++;
	g_print_last_sc = cpl->status.sc;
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

/* spdk/lib/nvme/nvme.c nvme_request_check_timeout() for an IO request (P4.11: S2's tracker walk; a tile IO qpair never
 * reaches it) */
int
nvme_request_check_timeout(struct nvme_request *req, uint16_t cid, struct spdk_nvme_ctrlr_process *active_proc,
			   uint64_t now_tick)
{
	struct spdk_nvme_qpair *qpair = req->qpair;

	CHECK(active_proc->timeout_cb_fn != NULL && !nvme_qpair_is_admin_queue(qpair));
	if (req->timed_out || req->submit_tick == 0 || req->pid != g_spdk_nvme_pid) {
		return 0;
	}
	if (req->submit_tick + active_proc->timeout_io_ticks > now_tick) {
		return 1;
	}
	req->timed_out = true;
	active_proc->timeout_cb_fn(active_proc->timeout_cb_arg, qpair->ctrlr, qpair, cid);
	return 0;
}

/* spdk/lib/nvme/nvme_qpair.c nvme_qpair_init() / nvme_qpair_deinit() (requests only) */
int
nvme_qpair_init(struct spdk_nvme_qpair *qpair, uint16_t id, struct spdk_nvme_ctrlr *ctrlr,
		enum spdk_nvme_qprio qprio, uint32_t num_requests, bool async)
{
	size_t padded = (sizeof(struct nvme_request) + 63) & ~(size_t)63;
	struct nvme_request *req;
	uint32_t i;

	qpair->id = id;
	qpair->qprio = qprio;
	qpair->in_completion_context = 0;
	qpair->delete_after_completion_context = 0;
	qpair->no_deletion_notification_needed = 0;
	qpair->ctrlr = ctrlr;
	qpair->trtype = ctrlr->trid.trtype;
	qpair->is_new_qpair = true;
	qpair->async = async;
	qpair->fabric_poll_status = NULL;
	qpair->num_outstanding_reqs = 0;
	qpair->poll_group = NULL;
	STAILQ_INIT(&qpair->free_req);
	STAILQ_INIT(&qpair->queued_req);
	STAILQ_INIT(&qpair->aborting_queued_req);
	TAILQ_INIT(&qpair->err_cmd_head);
	STAILQ_INIT(&qpair->err_req_head);
	num_requests++;
	qpair->req_buf = spdk_zmalloc(padded * num_requests, 64, NULL, SPDK_ENV_NUMA_ID_ANY, SPDK_MALLOC_SHARE);
	if (qpair->req_buf == NULL) {
		return -ENOMEM;
	}
	for (i = 0; i < num_requests; i++) {
		req = (void *)((uintptr_t)qpair->req_buf + i * padded);
		req->qpair = qpair;
		if (i == 0) {
			qpair->reserved_req = req;
		} else {
			STAILQ_INSERT_HEAD(&qpair->free_req, req, stailq);
		}
	}
	return 0;
}

void
nvme_qpair_deinit(struct spdk_nvme_qpair *qpair)
{
	spdk_free(qpair->req_buf);
	qpair->req_buf = NULL;
}

void
nvme_transport_ctrlr_disconnect_qpair_done(struct spdk_nvme_qpair *qpair)
{
	nvme_qpair_set_state(qpair, NVME_QPAIR_DISCONNECTED);
}

static struct spdk_nvme_ns g_ns;

struct spdk_nvme_ns *
spdk_nvme_ctrlr_get_ns(struct spdk_nvme_ctrlr *ctrlr, uint32_t nsid)
{
	return nsid == g_ns.id ? &g_ns : NULL;
}

/* ------------------------------------------------------------------ fixtures */
#define QS	256	/* io_queue_size: max_completions_cap 64, num_trackers 192 */
#define NTR	(QS - QS / 4)
#define NREQ	600
#define MAXIO	MT_MAXID

static struct nvme_pcie_qpair *g_aq;
static uint64_t g_iau_page[512] __attribute__((aligned(4096)));
static uint32_t g_db[2 * 65];		/* the SSD's doorbells: a tile host never writes them */
/* P4.8: a second controller (its own IAU page, admin queue and SSD doorbells; the target's rings are shared) */
static struct nvme_pcie_qpair *g_aq2;
static uint64_t g_iau_page2[512] __attribute__((aligned(4096)));
static uint32_t g_db2[2 * 65];
static uint32_t g_shadow[2 * 65];
static uint8_t g_buf[256 * 1024] __attribute__((aligned(4096)));
static uint8_t g_mdbuf[4096] __attribute__((aligned(64)));
static struct spdk_nvme_transport_ops g_ops, g_stock_ops;
static long g_allocs_base;

static struct nvme_pcie_ctrlr *g_pc, *g_pc2;
static int g_tl_rc;

static void *
th_trylock(void *arg)
{
	pthread_mutex_t *m = arg;

	g_tl_rc = pthread_mutex_trylock(m);
	if (g_tl_rc == 0 || g_tl_rc == EOWNERDEAD) {
		if (g_tl_rc == EOWNERDEAD) {
			(void)pthread_mutex_consistent(m);
		}
		pthread_mutex_unlock(m);
	}
	return NULL;
}

/* at every case's end: each controller's lock depth is 0 and another thread can take its lock (none leaked) */
static void
check_locks_free(void)
{
	struct nvme_pcie_ctrlr *pcs[2] = { g_pc, g_pc2 };
	pthread_t th;
	uint32_t i;

	for (i = 0; i < 2; i++) {
		if (pcs[i] == NULL) {
			continue;
		}
		CHECK(pcs[i]->ctrlr.lock_depth == 0);
		g_tl_rc = -1;
		CHECK(pthread_create(&th, NULL, th_trylock, &pcs[i]->ctrlr.ctrlr_lock) == 0 && pthread_join(th, NULL) == 0);
		CHECK(g_tl_rc == 0);
	}
}

/* the controller lock is robust and recursive, as stock's nvme_robust_mutex_init_recursive_shared() makes it */
static void
ctrlr_lock_init(struct spdk_nvme_ctrlr *ctrlr)
{
	pthread_mutexattr_t a;

	CHECK(pthread_mutexattr_init(&a) == 0);
	CHECK(pthread_mutexattr_settype(&a, PTHREAD_MUTEX_RECURSIVE) == 0);
	CHECK(pthread_mutexattr_setrobust(&a, PTHREAD_MUTEX_ROBUST) == 0);
	CHECK(pthread_mutex_init(&ctrlr->ctrlr_lock, &a) == 0);
	pthread_mutexattr_destroy(&a);
}

static volatile uint64_t *
page64(uint32_t off)
{
	return (volatile uint64_t *)((uint8_t *)g_iau_page + (off - SQ_DESC_RING_IOVA_OFFSET));
}

static volatile uint32_t *
page32(uint32_t off)
{
	return (volatile uint32_t *)((uint8_t *)g_iau_page + (off - SQ_DESC_RING_IOVA_OFFSET));
}

/* the IAU page of qp's own controller (P4.8: two controllers) */
static volatile uint64_t *
qpage64(struct spdk_nvme_qpair *qp, uint32_t off)
{
	return (volatile uint64_t *)((uint8_t *)nvme_pcie_ctrlr(qp->ctrlr)->uncore_sq_desc_iova_reg +
				     (off - SQ_DESC_RING_IOVA_OFFSET));
}

static void
step(void)
{
	mt_step(g_md_now / 1000);
	g_md_now += 1000;	/* 1 us per step (hz 1e9) */
}

void
spdk_delay_us(unsigned int us)
{
	while (us-- != 0) {
		step();
	}
}

/* ------------------------------------------------------------------ the admin queue model */
enum { EV_SUB = 1, EV_DONE, EV_ABORTCB, EV_CB };
#define NEV	(1u << 17)
static struct {
	uint8_t		kind, opc;
	uint16_t	qid;
} g_ev[NEV];
static uint32_t g_nev;
static STAILQ_HEAD(admin_list, nvme_request) g_admin_pending = STAILQ_HEAD_INITIALIZER(g_admin_pending),
	g_admin_pending2 = STAILQ_HEAD_INITIALIZER(g_admin_pending2);

/* the model target's controller index of a host controller (P4.8) */
static uint32_t
ctl_of(const struct spdk_nvme_ctrlr *c)
{
	return g_pc2 != NULL && c == &g_pc2->ctrlr ? 1 : 0;
}
static void (*g_admin_hook)(uint8_t opc, uint16_t qid);
static void hook_admin(uint8_t opc, uint16_t qid);
/* P4.10a: called once the model target has carried out an admin command, before its completion is delivered (a
 * Delete I/O SQ's detach and final fetch are done then) */
static void (*g_admin_done_hook)(uint8_t opc, uint16_t qid);

static void
ev(uint8_t kind, uint8_t opc, uint16_t qid)
{
	CHECK(g_nev < NEV);
	g_ev[g_nev].kind = kind;
	g_ev[g_nev].opc = opc;
	g_ev[g_nev].qid = qid;
	g_nev++;
}

static int
ev_find(uint8_t kind, uint8_t opc, uint16_t qid)
{
	uint32_t i;

	for (i = 0; i < g_nev; i++) {
		if (g_ev[i].kind == kind && g_ev[i].opc == opc && g_ev[i].qid == qid) {
			return (int)i;
		}
	}
	return -1;
}

/* admin commands submitted so far */
static uint32_t
admin_subs(void)
{
	uint32_t i, n = 0;

	for (i = 0; i < g_nev; i++) {
		n += g_ev[i].kind == EV_SUB;
	}
	return n;
}

static uint16_t
admin_qid(const struct spdk_nvme_cmd *c)
{
	return c->opc == SPDK_NVME_OPC_DELETE_IO_SQ || c->opc == SPDK_NVME_OPC_DELETE_IO_CQ ?
	       c->cdw10_bits.delete_io_q.qid : c->cdw10_bits.create_io_q.qid;
}

int
nvme_ctrlr_submit_admin_request(struct spdk_nvme_ctrlr *ctrlr, struct nvme_request *req)
{
	uint16_t qid = admin_qid(&req->cmd);

	ev(EV_SUB, req->cmd.opc, qid);
	if (g_admin_hook != NULL) {
		g_admin_hook(req->cmd.opc, qid);
	}
	STAILQ_INSERT_TAIL(ctl_of(ctrlr) == 0 ? &g_admin_pending : &g_admin_pending2, req, stailq);
	return 0;
}

/* P4.10d: a controller reset's disable, as stock runs it. nvme_ctrlr_disconnect() makes the admin queue DISCONNECTING and
 * starts the disable (nvme_pcie_ctrlr_disconnect_qpair() -> nvme_ctrlr_disable(): CHECK_EN); every poll of that admin
 * queue then runs nvme_ctrlr_disable_poll() after its completions (nvme_pcie_qpair_process_completions()), on whatever
 * thread polls it. The model: its first poll writes CC.EN = 0 (the model target's disable: every route detached with
 * records, the rings unbound, the IAU page zeroed), CSTS.RDY = 0 is seen rdy_polls polls later, then DISABLED and
 * nvme_transport_ctrlr_disconnect_qpair_done(): the admin queue DISCONNECTED (its next poll -ENXIO). hang: the target
 * never answers (no CC.EN = 0 effect, never RDY = 0). g_dis_hook runs at every disable poll before its step, as the
 * callback of an admin command that poll completes */
static struct {
	uint32_t	polls, rdy_polls, hang, en0;
	pthread_t	by;		/* the thread whose poll wrote CC.EN = 0 */
} g_dis[2];
static void (*g_dis_hook)(uint32_t c);

static void
dis_poll(struct spdk_nvme_ctrlr *ctrlr)
{
	uint32_t c = ctl_of(ctrlr), cur = mt_selected();

	g_dis[c].polls++;
	if (g_dis_hook != NULL) {
		g_dis_hook(c);
	}
	if (g_dis[c].hang || nvme_qpair_get_state(ctrlr->adminq) != NVME_QPAIR_DISCONNECTING) {
		return;
	}
	if (!g_dis[c].en0) {
		g_dis[c].en0 = 1;
		g_dis[c].by = pthread_self();
		mt_select(c);
		mt_disable();
		mt_select(cur);
	}
	if (g_dis[c].polls > g_dis[c].rdy_polls) {
		ctrlr->state = NVME_CTRLR_STATE_DISABLED;
		nvme_transport_ctrlr_disconnect_qpair_done(ctrlr->adminq);
	}
}

/* one adminq poll: the commands pending when it starts complete now (their callbacks may submit more); then, on a
 * DISCONNECTING admin queue during a reset, the disable's step (dis_poll()) */
static int32_t
admin_poll(struct spdk_nvme_ctrlr *ctrlr)
{
	uint32_t n = 0, todo = 0, i, cur = mt_selected();
	struct admin_list *l = ctl_of(ctrlr) == 0 ? &g_admin_pending : &g_admin_pending2;
	struct nvme_request *req;

	STAILQ_FOREACH(req, l, stailq) {
		todo++;
	}
	for (i = 0; i < todo; i++) {
		struct spdk_nvme_cpl cpl;
		struct spdk_nvme_cmd *c;
		uint16_t st = 0, qid;

		req = STAILQ_FIRST(l);
		STAILQ_REMOVE_HEAD(l, stailq);
		mt_select(ctl_of(ctrlr));
		c = &req->cmd;
		qid = admin_qid(c);
		switch (c->opc) {
		case SPDK_NVME_OPC_CREATE_IO_CQ:
			st = mt_create_cq(qid, c->dptr.prp.prp1, c->cdw10_bits.create_io_q.qsize + 1u);
			break;
		case SPDK_NVME_OPC_CREATE_IO_SQ:
			st = mt_create_sq(qid, c->cdw11_bits.create_io_sq.cqid, c->dptr.prp.prp1,
					  c->cdw10_bits.create_io_q.qsize + 1u);
			break;
		case SPDK_NVME_OPC_DELETE_IO_SQ:
			st = mt_delete_sq(qid);
			break;
		case SPDK_NVME_OPC_DELETE_IO_CQ:
			st = mt_delete_cq(qid);
			break;
		default:
			CHECK(0);
		}
		memset(&cpl, 0, sizeof(cpl));
		cpl.status_raw = st;
		cpl.cid = c->cid;
		ev(EV_DONE, c->opc, qid);
		mt_select(cur);
		if (g_admin_done_hook != NULL) {
			g_admin_done_hook(c->opc, qid);
		}
		nvme_complete_request(req->cb_fn, req->cb_arg, ctrlr->adminq, req, &cpl);
		n++;
	}
	mt_select(cur);
	if (ctrlr->is_disconnecting && nvme_qpair_get_state(ctrlr->adminq) == NVME_QPAIR_DISCONNECTING) {
		dis_poll(ctrlr);
	}
	return (int32_t)n;
}

/* spdk/lib/nvme/nvme.c */
void
nvme_completion_poll_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	struct nvme_completion_poll_status *status = arg;

	memcpy(&status->cpl, cpl, sizeof(*cpl));
	status->done = true;
}

int
nvme_wait_for_adminq_completion(struct spdk_nvme_ctrlr *ctrlr, struct nvme_completion_poll_status *status,
				bool release)
{
	uint32_t i;
	int rc;

	for (i = 0; !status->done; i++) {
		CHECK(i < 100000);
		spdk_nvme_qpair_process_completions(ctrlr->adminq, 0);
		if (!status->done) {
			step();
		}
	}
	rc = spdk_nvme_cpl_is_error(&status->cpl) ? -EIO : 0;
	if (release) {
		free(status);
	}
	return rc;
}

static void hfree_api(struct spdk_nvme_qpair *qp);
static void gen_resubmit_requests(struct spdk_nvme_qpair *qp, uint32_t n);
static bool gen_check_enabled(struct spdk_nvme_qpair *qp);
static void gen_abort_all_queued(struct spdk_nvme_qpair *qp);
static void gen_complete_abort_queued(struct spdk_nvme_qpair *qp);
static void gen_manual_complete(struct spdk_nvme_qpair *qp, struct nvme_request *req, uint32_t sct, uint32_t sc,
				uint32_t dnr);

/* spdk/lib/nvme/nvme_qpair.c spdk_nvme_qpair_process_completions() for an IO qpair, in stock order (P4.8 fix I3):
 * the failed-controller exit (with the removed controller's aborts), check_enabled() (its CONNECTED -> ENABLED
 * transition with the queued requests' resubmission, and its failure-reason disconnect / reinitialize), the
 * err_req_head expiry, the transport poll in the completion context, the deferred free, then the resubmission of
 * as many queued requests as completed, or the aborting_queued_req completion */
int32_t
spdk_nvme_qpair_process_completions(struct spdk_nvme_qpair *qpair, uint32_t max_completions)
{
	struct nvme_request *req, *tmp;
	int32_t ret;

	if (nvme_qpair_is_admin_queue(qpair)) {
		/* a DISCONNECTED admin queue (P4.10d: a reset's disable done): check_enabled() false, -ENXIO */
		return nvme_qpair_get_state(qpair) == NVME_QPAIR_DISCONNECTED ? -ENXIO : admin_poll(qpair->ctrlr);
	}
	if (qpair->ctrlr->is_failed && nvme_qpair_get_state(qpair) != NVME_QPAIR_DISCONNECTING) {
		if (qpair->ctrlr->is_removed) {
			nvme_qpair_set_state(qpair, NVME_QPAIR_DESTROYING);
			gen_abort_all_queued(qpair);
			g_ops.qpair_abort_reqs(qpair, qpair->abort_dnr);	/* the qpair may be deleted by now (M06) */
		}
		return -ENXIO;
	}
	if (!gen_check_enabled(qpair) && !(nvme_qpair_get_state(qpair) == NVME_QPAIR_CONNECTING ||
					   nvme_qpair_get_state(qpair) == NVME_QPAIR_DISCONNECTING)) {
		return -ENXIO;
	}
	STAILQ_FOREACH_SAFE(req, &qpair->err_req_head, stailq, tmp) {
		if (req->pid == getpid() && spdk_get_ticks() - req->submit_tick > req->timeout_tsc) {
			STAILQ_REMOVE(&qpair->err_req_head, req, nvme_request, stailq);
			gen_manual_complete(qpair, req, req->cpl.status.sct, req->cpl.status.sc, qpair->abort_dnr);
		}
	}
	qpair->in_completion_context = 1;
	ret = g_ops.qpair_process_completions(qpair, max_completions);
	if (ret == -ENXIO && nvme_qpair_get_state(qpair) == NVME_QPAIR_DISCONNECTING) {
		ret = 0;
	}
	qpair->in_completion_context = 0;
	if (qpair->delete_after_completion_context) {
		hfree_api(qpair);	/* spdk_nvme_ctrlr_free_io_qpair(): nothing of it is touched again */
		return ret;
	}
	if (ret > 0) {
		gen_resubmit_requests(qpair, (uint32_t)ret);
	} else {
		gen_complete_abort_queued(qpair);	/* _nvme_qpair_complete_abort_queued_reqs() */
	}
	return ret;
}

/* ------------------------------------------------------------------ controller, ops, qpairs */
static void
setup_ctrlr(void)
{
	g_pc = calloc(1, sizeof(*g_pc));
	CHECK(g_pc != NULL);
	g_pc->ctrlr.trid.trtype = SPDK_NVME_TRANSPORT_VFIOUSER;	/* IOVA = VA, no spdk_vtophys */
	g_pc->ctrlr.page_size = 4096;
	g_pc->ctrlr.opts.transport_retry_count = 4;
	g_pc->ctrlr.opts.admin_timeout_ms = 0;
	g_pc->ctrlr.state = NVME_CTRLR_STATE_READY;
	ctrlr_lock_init(&g_pc->ctrlr);
	g_case_end_check = check_locks_free;
	g_pc->doorbell_base = g_db;
	g_pc->doorbell_stride_u32 = 1;
	g_pc->uncore_sq_desc_iova_reg = (volatile uint64_t *)g_iau_page;	/* the 4 KiB IAU page (BAR0 0x5000) */
	g_pc->uncore_cq_rec_iova_reg = (volatile uint64_t *)page64(CQ_REC_RING_IOVA_OFFSET);
	memset(&g_ns, 0, sizeof(g_ns));
	g_ns.id = 1;
	g_ns.ctrlr = &g_pc->ctrlr;
	g_ns.sector_size = 512;
	g_ns.extended_lba_size = 512;
	g_ns.active = true;
	g_ns.sectors_per_max_io = 256;		/* a 128 KiB max transfer (P4.9: the fast path's lba_count bound) */
	g_ns.sectors_per_max_io_no_md = 256;
	g_md_first_ns = 1;
	g_md_next_ns = 0;
	g_spdk_nvme_pid = getpid();
	memset(&g_proc, 0, sizeof(g_proc));
	g_aq = calloc(1, sizeof(*g_aq));
	CHECK(g_aq != NULL);
	CHECK(nvme_qpair_init(&g_aq->qpair, 0, &g_pc->ctrlr, SPDK_NVME_QPRIO_URGENT, 64, false) == 0);
	g_aq->num_entries = 64;
	nvme_qpair_set_state(&g_aq->qpair, NVME_QPAIR_ENABLED);
	g_pc->ctrlr.adminq = &g_aq->qpair;
	mt_init(g_iau_page);
	memset(g_iau_page, 0, sizeof(g_iau_page));
}

/* P4.8: a second controller of the same target (its own IAU page, admin queue, doorbells) */
static void
setup_ctrlr2(void)
{
	g_pc2 = calloc(1, sizeof(*g_pc2));
	CHECK(g_pc2 != NULL);
	g_pc2->ctrlr.trid.trtype = SPDK_NVME_TRANSPORT_VFIOUSER;	/* as setup_ctrlr(); the namespace stub is shared */
	g_pc2->ctrlr.page_size = 4096;
	g_pc2->ctrlr.opts.transport_retry_count = 4;
	g_pc2->ctrlr.opts.admin_timeout_ms = 0;
	g_pc2->ctrlr.state = NVME_CTRLR_STATE_READY;
	ctrlr_lock_init(&g_pc2->ctrlr);
	g_pc2->doorbell_base = g_db2;
	g_pc2->doorbell_stride_u32 = 1;
	g_pc2->uncore_sq_desc_iova_reg = (volatile uint64_t *)g_iau_page2;
	g_pc2->uncore_cq_rec_iova_reg = (volatile uint64_t *)((uint8_t *)g_iau_page2 +
					(CQ_REC_RING_IOVA_OFFSET - SQ_DESC_RING_IOVA_OFFSET));
	g_aq2 = calloc(1, sizeof(*g_aq2));
	CHECK(g_aq2 != NULL);
	CHECK(nvme_qpair_init(&g_aq2->qpair, 0, &g_pc2->ctrlr, SPDK_NVME_QPRIO_URGENT, 64, false) == 0);
	g_aq2->num_entries = 64;
	nvme_qpair_set_state(&g_aq2->qpair, NVME_QPAIR_ENABLED);
	g_pc2->ctrlr.adminq = &g_aq2->qpair;
	memset(g_iau_page2, 0, sizeof(g_iau_page2));
	mt_ctl_page(1, g_iau_page2);
	g_allocs_base = g_md_live_allocs;	/* its admin queue's requests */
}

/* the vfio-user table as nvme_vfio_user.c has it (qpair ops), then the registration's selection */
static void
setup_ops(void)
{
	memset(&g_stock_ops, 0, sizeof(g_stock_ops));
	snprintf(g_stock_ops.name, sizeof(g_stock_ops.name), "VFIOUSER");
	g_stock_ops.type = SPDK_NVME_TRANSPORT_VFIOUSER;
	g_stock_ops.ctrlr_create_io_qpair = nvme_pcie_ctrlr_create_io_qpair;
	g_stock_ops.ctrlr_delete_io_qpair = nvme_pcie_ctrlr_delete_io_qpair;
	g_stock_ops.ctrlr_connect_qpair = nvme_pcie_ctrlr_connect_qpair;
	g_stock_ops.ctrlr_disconnect_qpair = nvme_pcie_ctrlr_disconnect_qpair;
	g_stock_ops.qpair_reset = nvme_pcie_qpair_reset;
	g_stock_ops.qpair_abort_reqs = nvme_pcie_qpair_abort_reqs;
	g_stock_ops.qpair_submit_request = nvme_pcie_qpair_submit_request;
	g_stock_ops.qpair_process_completions = nvme_pcie_qpair_process_completions;
	g_stock_ops.poll_group_create = nvme_pcie_poll_group_create;
	g_stock_ops.poll_group_connect_qpair = nvme_pcie_poll_group_connect_qpair;
	g_stock_ops.poll_group_disconnect_qpair = nvme_pcie_poll_group_disconnect_qpair;
	g_stock_ops.poll_group_add = nvme_pcie_poll_group_add;
	g_stock_ops.poll_group_remove = nvme_pcie_poll_group_remove;
	g_stock_ops.poll_group_process_completions = nvme_pcie_poll_group_process_completions;
	g_stock_ops.poll_group_destroy = nvme_pcie_poll_group_destroy;
	g_ops = g_stock_ops;
	nvme_iau_select_ops(&g_ops);
}

/* a case's start: env (switches as the library reads them), controller, ops */
static void
setup(const char *stride, bool rcons)
{
	setenv("SPDK_IAU_TILE", "1", 1);
	if (stride != NULL) {
		setenv("SPDK_IAU_DESC_STRIDE", stride, 1);
	}
	if (rcons) {
		setenv("SPDK_IAU_RCONS", "1", 1);
	}
	setup_ctrlr();
	setup_ops();
	CHECK(g_nvme_iau_cfg.tile == 1);
	CHECK(g_ops.qpair_submit_request != g_stock_ops.qpair_submit_request);
	g_admin_hook = hook_admin;	/* every case: the registration and teardown order rules */
	g_allocs_base = g_md_live_allocs;
}

/* P4.8: a case with group rings (SPDK_IAU_GROUP=1, K rings of entries each) and the generic poll group */
static void pg_create(void);
static void
setup_group(uint32_t k, uint32_t entries)
{
	char b[16];

	setenv("SPDK_IAU_GROUP", "1", 1);
	snprintf(b, sizeof(b), "%u", k);
	setenv("SPDK_IAU_RINGS", b, 1);
	snprintf(b, sizeof(b), "%u", entries);
	setenv("SPDK_IAU_RING_ENTRIES", b, 1);
	setup(NULL, false);
	CHECK(g_nvme_iau_cfg.group == 1 && g_nvme_iau_cfg.rings == k && g_nvme_iau_cfg.ring_entries == entries);
	CHECK(g_ops.poll_group_process_completions != g_stock_ops.poll_group_process_completions);
	pg_create();
}

static struct spdk_nvme_qpair *g_hq;	/* the qpair a case checks */
static uint32_t g_freed[65];		/* by qid: transport deletes */
static uint32_t g_free_refused[65];	/* by qid: frees stock ends before the transport delete */
static struct spdk_nvme_qpair *g_qps[65];	/* by qid: the qpair an admin hook checks */
static uint32_t g_out[65];		/* by qid: IOs submitted and not yet called back */
static uint32_t g_fout[65];		/* by qid: request-free IOs (P4.9) submitted and not yet called back */
static uint32_t g_cbq[65];		/* by qid: io_cb calls */

static struct spdk_nvme_ctrlr *g_hctrlr;	/* hcreate()'s controller (NULL: g_pc's) */
static uint32_t g_queued[65];		/* by qid: IOs the generic layer queued (gen_submit()) */

/* P4.8: the generic poll group, as lib/nvme/nvme_poll_group.c and nvme_transport.c keep it */
static struct spdk_nvme_poll_group g_pg;
static struct spdk_nvme_transport_poll_group *g_tg;
static uint32_t g_disc_cb, g_disc_cb_qid[65];
static void (*g_disc_hook)(struct spdk_nvme_qpair *qp);

static void
disc_cb(struct spdk_nvme_qpair *qp, void *ctx)
{
	CHECK(ctx == &g_pg);
	g_disc_cb++;
	g_disc_cb_qid[qp->id]++;
	if (g_disc_hook != NULL) {
		g_disc_hook(qp);
	}
}

static struct spdk_nvme_qpair *
hcreate(uint16_t qid, uint32_t qsize, uint32_t nreq, bool delay)
{
	struct spdk_nvme_io_qpair_opts o;
	struct spdk_nvme_qpair *qp;

	memset(&o, 0, sizeof(o));
	o.io_queue_size = qsize;
	o.io_queue_requests = nreq;
	o.delay_cmd_submit = delay;
	qp = g_ops.ctrlr_create_io_qpair(g_hctrlr != NULL ? g_hctrlr : &g_pc->ctrlr, qid, &o);
	if (qp != NULL) {
		qp->active_proc = &g_proc;
		g_hq = qp;
		g_qps[qid] = qp;
	}
	return qp;
}

/* nvme_transport_ctrlr_disconnect_qpair() */
static void
hdisconnect(struct spdk_nvme_qpair *qp)
{
	if (nvme_qpair_get_state(qp) == NVME_QPAIR_DISCONNECTING ||
	    nvme_qpair_get_state(qp) == NVME_QPAIR_DISCONNECTED) {
		return;
	}
	nvme_qpair_set_state(qp, NVME_QPAIR_DISCONNECTING);
	if (qp->poll_group != NULL && qp->poll_group_tailq_head == &qp->poll_group->connected_qpairs) {
		/* nvme_poll_group_disconnect_qpair() -> nvme_transport_poll_group_disconnect_qpair(): the transport op,
		 * then to the disconnected list */
		CHECK(g_ops.poll_group_disconnect_qpair(qp) == 0);
		qp->poll_group_tailq_head = &qp->poll_group->disconnected_qpairs;
		STAILQ_REMOVE(&qp->poll_group->connected_qpairs, qp, spdk_nvme_qpair, poll_group_stailq);
		qp->poll_group->num_connected_qpairs--;
		STAILQ_INSERT_TAIL(&qp->poll_group->disconnected_qpairs, qp, poll_group_stailq);
	}
	g_ops.ctrlr_disconnect_qpair(qp->ctrlr, qp);
}

/* nvme_poll_group_connect_qpair() -> nvme_transport_poll_group_connect_qpair(): the transport op, then to the
 * connected list (no-op when already there) */
static void
pg_to_connected(struct spdk_nvme_qpair *qp)
{
	if (qp->poll_group != NULL && qp->poll_group_tailq_head == &qp->poll_group->disconnected_qpairs) {
		CHECK(g_ops.poll_group_connect_qpair(qp) == 0);
		qp->poll_group_tailq_head = &qp->poll_group->connected_qpairs;
		STAILQ_REMOVE(&qp->poll_group->disconnected_qpairs, qp, spdk_nvme_qpair, poll_group_stailq);
		STAILQ_INSERT_TAIL(&qp->poll_group->connected_qpairs, qp, poll_group_stailq);
		qp->poll_group->num_connected_qpairs++;
	}
}

/* nvme_transport_ctrlr_connect_qpair() as stock (nvme_transport.c 497-544): the failure reason saved and cleared,
 * CONNECTING, the transport connect, the poll group's connected list, then (a synchronous connect) the qpair's own
 * generic polls until it leaves CONNECTING; a failure restores the reason and disconnects. A synchronous connect
 * ends CONNECTED: the first generic call (check_enabled()) enables it (P4.8 fix I3) */
static int
hconnect(struct spdk_nvme_qpair *qp)
{
	uint32_t i;
	int rc;

	qp->last_transport_failure_reason = qp->transport_failure_reason;
	qp->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_NONE;
	nvme_qpair_set_state(qp, NVME_QPAIR_CONNECTING);
	rc = g_ops.ctrlr_connect_qpair(qp->ctrlr, qp);
	if (rc == 0) {
		pg_to_connected(qp);
	}
	for (i = 0; rc == 0 && nvme_qpair_get_state(qp) == NVME_QPAIR_CONNECTING; i++) {
		CHECK(i < 100000);
		rc = spdk_nvme_qpair_process_completions(qp, 0);
		rc = rc < 0 ? rc : 0;
	}
	if (rc != 0) {
		qp->transport_failure_reason = qp->last_transport_failure_reason;	/* nvme_transport_connect_qpair_fail() */
		hdisconnect(qp);
		return rc;
	}
	return 0;
}

/* the start of an application's first generic poll of a freshly connected qpair: check_enabled() alone (CONNECTED
 * -> ENABLED, its queued requests resubmitted), for the private cases that check the state before polling */
static void
henable(struct spdk_nvme_qpair *qp)
{
	(void)gen_check_enabled(qp);
}

static int pg_remove(struct spdk_nvme_qpair *qp);

/* spdk_nvme_ctrlr_free_io_qpair() after its deferral test, as stock (nvme_ctrlr.c 603-661): the disconnect, the
 * qpair's own generic polls while it is DISCONNECTING, nothing more unless it is DISCONNECTED (stock logs and
 * returns), the poll group remove (nothing more if it fails), DESTROYING, the queued requests aborted, the transport
 * delete. Returns whether the transport delete ran */
static bool
hfree(struct spdk_nvme_qpair *qp)
{
	struct spdk_nvme_ctrlr *ctrlr;
	uint16_t qid = qp->id;
	uint32_t i;

	hdisconnect(qp);
	for (i = 0; nvme_qpair_get_state(qp) == NVME_QPAIR_DISCONNECTING; i++) {
		CHECK(i < 100000);
		(void)spdk_nvme_qpair_process_completions(qp, 0);
	}
	if (nvme_qpair_get_state(qp) != NVME_QPAIR_DISCONNECTED) {
		g_free_refused[qid]++;	/* "qpair is not in DISCONNECTED state" */
		return false;
	}
	if (qp->poll_group != NULL && pg_remove(qp) != 0) {
		g_free_refused[qid]++;	/* "spdk_nvme_poll_group_remove() failed" */
		return false;
	}
	nvme_qpair_set_state(qp, NVME_QPAIR_DESTROYING);
	gen_abort_all_queued(qp);
	ctrlr = qp->ctrlr;
	nvme_ctrlr_lock(ctrlr);
	g_ops.ctrlr_delete_io_qpair(ctrlr, qp);
	nvme_ctrlr_unlock(ctrlr);
	g_freed[qid]++;
	return true;
}

/* spdk_nvme_ctrlr_free_io_qpair(): deferred inside the qpair's own completion context, or (P4.8, the generic line
 * of nvme_ctrlr.c) inside a pass of its poll group */
static void
hfree_api(struct spdk_nvme_qpair *qp)
{
	if (qp->in_completion_context || (qp->poll_group != NULL && qp->poll_group->in_completion_context)) {
		qp->delete_after_completion_context = 1;
		return;
	}
	(void)hfree(qp);
}

/* the generic free the attention pass calls for a deferred delete (P4.8) */
int
spdk_nvme_ctrlr_free_io_qpair(struct spdk_nvme_qpair *qpair)
{
	hfree_api(qpair);
	return 0;
}

static struct nvme_iau_qpair *
IQ(struct spdk_nvme_qpair *qp)
{
	return nvme_iau_qp(qp);
}

/* P4.10d: a controller reset in stock order. reset_begin(): nvme_ctrlr_disconnect() (is_resetting, is_disconnecting,
 * prepare_for_reset; the admin queue DISCONNECTING with the disable started, CHECK_EN: dis_poll() runs it at the admin
 * queue's polls; CSTS.RDY = 0 rdy_polls polls after CC.EN = 0; hang: never). The IO qpairs' failure reason
 * (nvme_ctrlr_fail_io_qpairs()) is the case's. reset_disable_wait(): the resetting context's admin loop
 * (spdk_nvme_ctrlr_process_admin_completions() until -ENXIO, then nvme_ctrlr_disconnect_done()). reset_reconnect():
 * spdk_nvme_ctrlr_reconnect_async() (prepare_for_reset clear), the reinit's enable (the admin queue ENABLED, READY);
 * the IO qpairs' reinitialize and the end of spdk_nvme_ctrlr_reconnect_poll_async() (is_resetting clear) are the
 * case's */
static void
reset_begin(struct nvme_pcie_ctrlr *pc, uint32_t rdy_polls, uint32_t hang)
{
	uint32_t c = ctl_of(&pc->ctrlr);

	memset(&g_dis[c], 0, sizeof(g_dis[c]));
	g_dis[c].rdy_polls = rdy_polls;
	g_dis[c].hang = hang;
	pc->ctrlr.is_resetting = true;
	pc->ctrlr.is_disconnecting = true;
	pc->ctrlr.prepare_for_reset = true;
	pc->ctrlr.state = NVME_CTRLR_STATE_CHECK_EN;
	nvme_qpair_set_state(pc->ctrlr.adminq, NVME_QPAIR_DISCONNECTING);
}

static void
reset_disable_wait(struct nvme_pcie_ctrlr *pc)
{
	uint32_t i;

	for (i = 0; spdk_nvme_qpair_process_completions(pc->ctrlr.adminq, 0) != -ENXIO; i++) {
		CHECK(i < 100000);
		step();
	}
	pc->ctrlr.is_disconnecting = false;
	pc->ctrlr.state = NVME_CTRLR_STATE_DISCONNECTED;
}

static void
reset_reconnect(struct nvme_pcie_ctrlr *pc)
{
	pc->ctrlr.prepare_for_reset = false;
	nvme_qpair_set_state(pc->ctrlr.adminq, NVME_QPAIR_ENABLED);
	pc->ctrlr.state = NVME_CTRLR_STATE_READY;
}

static struct spdk_nvme_qpair *
make_qpair(uint16_t qid, bool delay)
{
	struct spdk_nvme_qpair *qp = hcreate(qid, QS, NREQ, delay);

	CHECK(qp != NULL);
	CHECK(qp->iau_kind == NVME_IAU_KIND_TILE);
	CHECK(hconnect(qp) == 0);
	henable(qp);
	CHECK(IQ(qp)->state == NVME_IAU_RT_ACTIVE);
	CHECK(mt_bound(qid));
	return qp;
}

/* ------------------------------------------------------------------ the D ring and R ring as written */
static uint64_t
dword(struct nvme_iau_qpair *iq, uint64_t pos, unsigned i)
{
	struct nvme_iau_ring *r = iq->ring;
	int w = iau_tile_word(r->stride, i);

	return w < 0 ? 0 : ((const uint64_t *)(r->d + (size_t)(pos % r->d_entries) * r->stride))[w];
}

static uint8_t
dkind(struct nvme_iau_qpair *iq, uint64_t pos)
{
	return iau_tile_d0_kind(dword(iq, pos, 0));
}

/* d5 of request req's IO-kind descriptor: nvme_iau_req_done, or the index form with SPDK_IAU_CB_CACHE=1 (P14 Fix B) */
static uint64_t
exp_d5(const struct nvme_request *req)
{
	return g_nvme_iau_cfg.cb_cache ? NVME_IAU_W0_IDX | req->cmd.cid : (uintptr_t)nvme_iau_req_done;
}

/* descriptors of kind `kind` written in [from, to) (a RAW header's SQE slot skipped); the ring must not have
 * wrapped over from */
static uint32_t
dcount(struct nvme_iau_qpair *iq, uint64_t from, uint64_t to, uint8_t kind, uint16_t d2)
{
	uint32_t n = 0;
	uint64_t p;

	CHECK(to - from <= iq->ring->d_entries);
	for (p = from; p < to; p++) {
		uint8_t k = dkind(iq, p);

		if (k == kind && (d2 == 0xFFFF || (uint16_t)dword(iq, p, 2) == d2)) {
			n++;
		}
		if (k == IAU_TILE_K_RAW) {
			p++;
		}
	}
	return n;
}

/* the records of R (in order) whose w1 is arg: their w2 / w3 */
static uint32_t
rrecs(struct nvme_iau_qpair *iq, uint64_t arg, uint64_t *w2, uint64_t *w3, uint32_t max)
{
	struct nvme_iau_ring *r = iq->ring;
	uint64_t i, n = r->r_seq < r->r_entries ? r->r_seq : r->r_entries;
	uint32_t k = 0;

	for (i = 0; i < n && k < max; i++) {
		volatile struct iau_tile_rec *rec = &r->r[i];

		if (rec->w1 == arg) {
			w2[k] = rec->w2;
			w3[k] = rec->w3;
			k++;
		}
	}
	return k;
}

/* ------------------------------------------------------------------ IO */
enum io_kind { K_READ, K_RAW, K_BIG, K_SGL, K_MD, K_UNAL, K_FUSE1, K_FUSE2, K_OFF };

struct io_ctx {
	struct nvme_request	*req;
	struct spdk_nvme_qpair	*qp;
	uint8_t			submitted, kind;
	uint32_t		ncb;
	struct spdk_nvme_cpl	cpl;
	uint8_t			retries_cb;	/* req->retries at the callback */
	uint64_t		dw_cb;		/* D slots written at the callback */
	uint8_t			dkind_cb;	/* the kind of the last D slot written at the callback */
	uint16_t		dd2_cb;		/* its d2 */
	uint32_t		qd_cb;		/* queue_depth at the callback */
	uint8_t			queued;		/* in the generic layer's queued_req (gen_submit()) */
};

static struct io_ctx g_io[MAXIO];
static uint32_t g_cb_total, g_next_id, g_total, g_qd_cap;
static void (*g_cb_hook)(struct io_ctx *c);

static void
sgl_reset(void *cb_arg, uint32_t offset)
{
}

static int
sgl_next(void *cb_arg, void **address, uint32_t *length)
{
	*address = g_buf;
	*length = 4096;
	return 0;
}

static void
io_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	struct io_ctx *c = arg;
	struct nvme_iau_qpair *iq;

	CHECK(c >= g_io && c < g_io + MAXIO && c->submitted);
	c->ncb++;
	CHECK(c->ncb == 1);		/* exactly one callback per IO */
	c->cpl = *cpl;
	c->retries_cb = c->req->retries;
	iq = c->qp->iau_kind == NVME_IAU_KIND_TILE ? IQ(c->qp) : NULL;	/* P4.11: an S2 qpair has no ring */
	c->dw_cb = iq != NULL && iq->ring != NULL ? iq->ring->d_written : 0;	/* NULL: a queued request after its delete */
	if (c->dw_cb != 0) {
		/* the last slot written: a RAW header's SQE slot is not a descriptor */
		uint64_t p = c->dw_cb - 1;

		if (p >= 1 && dkind(iq, p - 1) == IAU_TILE_K_RAW) {
			p--;
		}
		c->dkind_cb = dkind(iq, p);
		c->dd2_cb = (uint16_t)dword(iq, p, 2);
	}
	c->qd_cb = c->qp->queue_depth;
	/* P4.7e: the stock order of this SPDK (nvme_complete_request()): the request is freed (the head of
	 * free_req, num_outstanding_reqs dropped) BEFORE its callback, on the inline path and the generic one;
	 * num_outstanding_reqs counts the generic layer's queued requests too (P4.8) */
	CHECK(STAILQ_FIRST(&c->qp->free_req) == c->req);
	CHECK(c->qp->num_outstanding_reqs == g_out[c->qp->id] + g_queued[c->qp->id] + g_fout[c->qp->id] - 1);
	if (c->queued) {
		/* a queued request the generic layer aborted (it never reached the transport) */
		CHECK(g_queued[c->qp->id] >= 1);
		g_queued[c->qp->id]--;
	} else {
		/* the credit returns before the callback, exactly once (R16; the index too: case 3, R55) */
		CHECK(g_out[c->qp->id] >= 1 && c->qd_cb == g_out[c->qp->id] + g_fout[c->qp->id] - 1);
		g_out[c->qp->id]--;
	}
	g_cbq[c->qp->id]++;
	CHECK(cpl->cdw1 == 0);		/* cdw1 masked */
	/* a success carries the SSD's cdw0 (mt_cdw0() of its tag), on every path (review m2) */
	CHECK(spdk_nvme_cpl_is_error(cpl) || cpl->cdw0 == mt_cdw0(cpl->cid));
	g_cb_total++;
	ev(EV_CB, 0, (uint16_t)(c - g_io));
	if (g_cb_hook != NULL) {
		g_cb_hook(c);
	}
}

static int
submit_io(struct spdk_nvme_qpair *qp, uint32_t id, enum io_kind kind)
{
	struct io_ctx *c = &g_io[id];
	struct nvme_payload p;
	struct nvme_request *req;
	uint32_t size = 4096, md = 0;
	int rc;

	CHECK(id < MAXIO && !c->submitted);
	switch (kind) {
	case K_SGL:
		p = NVME_PAYLOAD_SGL(sgl_reset, sgl_next, c, NULL);
		size = 8192;
		break;
	case K_MD:
		p = NVME_PAYLOAD_CONTIG(g_buf, g_mdbuf);
		md = 8;
		break;
	case K_BIG:
		p = NVME_PAYLOAD_CONTIG(g_buf + 512, NULL);	/* three pages: an engine PRP list */
		size = 3 * 4096;
		break;
	case K_UNAL:
		p = NVME_PAYLOAD_CONTIG(g_buf + 1, NULL);	/* PRP1 not dword aligned */
		break;
	default:
		p = NVME_PAYLOAD_CONTIG(g_buf, NULL);
		break;
	}
	req = nvme_allocate_request(qp, &p, size, md, io_cb, c);
	CHECK(req != NULL);
	req->cmd.opc = SPDK_NVME_OPC_READ;
	req->cmd.nsid = 1;
	req->cmd.cdw10 = id;
	req->cmd.cdw11 = 0;
	req->cmd.cdw12 = size / 512 - 1;
	if (kind == K_RAW) {
		req->cmd.cdw13 = 1;	/* not expressible as an IO kind: RAW (D7) */
	} else if (kind == K_FUSE1) {
		req->cmd.fuse = SPDK_NVME_CMD_FUSE_FIRST;	/* an IO kind, not the fast one: d0 carries the fuse */
	} else if (kind == K_FUSE2) {
		req->cmd.opc = SPDK_NVME_OPC_WRITE;
		req->cmd.fuse = SPDK_NVME_CMD_FUSE_SECOND;
	} else if (kind == K_OFF) {
		req->payload_offset = 512;	/* a split child request: its data starts 512 B into the payload */
	}
	memset(c, 0, sizeof(*c));
	c->req = req;
	c->qp = qp;
	c->kind = kind;
	c->submitted = 1;
	rc = g_ops.qpair_submit_request(qp, req);
	if (rc != 0) {
		c->submitted = 0;
		nvme_free_request(req);
	} else {
		g_out[qp->id]++;
	}
	return rc;
}

/* _nvme_qpair_submit_request() for a READ without children: check_enabled(); a DISCONNECTED / DISCONNECTING /
 * DESTROYING qpair or a failed controller fails it (a queued request completes ABORTED_SQ_DELETION, abort_dnr; a
 * new one is freed); the transport only while ENABLED, else -EAGAIN */
static int
gen_submit_one(struct spdk_nvme_qpair *qp, struct nvme_request *req)
{
	struct io_ctx *c = req->cb_arg;
	enum nvme_qpair_state st;
	int rc;

	(void)gen_check_enabled(qp);
	st = nvme_qpair_get_state(qp);
	if (st == NVME_QPAIR_DISCONNECTED || st == NVME_QPAIR_DISCONNECTING || st == NVME_QPAIR_DESTROYING ||
	    qp->ctrlr->is_failed) {
		rc = -ENXIO;
	} else if (st != NVME_QPAIR_ENABLED) {
		return -EAGAIN;
	} else {
		rc = g_ops.qpair_submit_request(qp, req);
		if (rc == 0) {
			if (req->queued) {
				g_queued[qp->id]--;
				c->queued = 0;
			}
			req->queued = false;
			g_out[qp->id]++;
			return 0;
		}
		if (rc == -EAGAIN) {
			return -EAGAIN;
		}
	}
	if (req->queued) {
		gen_manual_complete(qp, req, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_ABORTED_SQ_DELETION, qp->abort_dnr);
		return rc;
	}
	nvme_free_request(req);
	return rc;
}

/* the generic submit of a READ (nvme_qpair_submit_request()): behind queued requests, or on the transport's
 * -EAGAIN, the request is queued (queued_req) and resubmitted by a later generic poll */
static int
gen_submit(struct spdk_nvme_qpair *qp, uint32_t id)
{
	struct io_ctx *c = &g_io[id];
	struct nvme_payload p = NVME_PAYLOAD_CONTIG(g_buf, NULL);
	struct nvme_request *req;
	int rc;

	CHECK(id < MAXIO && !c->submitted);
	req = nvme_allocate_request(qp, &p, 4096, 0, io_cb, c);
	CHECK(req != NULL);
	req->cmd.opc = SPDK_NVME_OPC_READ;
	req->cmd.nsid = 1;
	req->cmd.cdw10 = id;
	req->cmd.cdw12 = 7;
	memset(c, 0, sizeof(*c));
	c->req = req;
	c->qp = qp;
	c->kind = K_READ;
	c->submitted = 1;
	/* nvme_qpair_submit_request(): behind queued requests, or on -EAGAIN, the request is queued */
	rc = STAILQ_EMPTY(&qp->queued_req) ? gen_submit_one(qp, req) : -EAGAIN;
	if (rc == -EAGAIN) {
		STAILQ_INSERT_TAIL(&qp->queued_req, req, stailq);
		req->queued = true;
		c->queued = 1;
		g_queued[qp->id]++;
		return 0;
	}
	if (rc != 0) {
		c->submitted = 0;	/* not queued: freed by the error path, no callback */
		return rc;
	}
	return 0;
}

/* nvme_qpair_resubmit_request(): _nvme_qpair_submit_request(), back to the head of the queue on -EAGAIN */
static int
gen_resubmit_one(struct spdk_nvme_qpair *qp, struct nvme_request *req)
{
	int rc = gen_submit_one(qp, req);

	if (rc == -EAGAIN) {
		STAILQ_INSERT_HEAD(&qp->queued_req, req, stailq);
	}
	return rc;
}

/* nvme_qpair_resubmit_requests(): up to n queued requests (not while the controller resets), stopping at the first
 * that does not go, then the aborting_queued_req completion */
static void
gen_resubmit_requests(struct spdk_nvme_qpair *qp, uint32_t n)
{
	struct nvme_request *req;
	uint32_t i;

	for (i = 0; i < n; i++) {
		if (qp->ctrlr->is_resetting || (req = STAILQ_FIRST(&qp->queued_req)) == NULL) {
			break;
		}
		STAILQ_REMOVE_HEAD(&qp->queued_req, stailq);
		if (gen_resubmit_one(qp, req) != 0) {
			break;
		}
	}
	gen_complete_abort_queued(qp);
}

/* nvme_qpair_manual_complete_request() */
static void
gen_manual_complete(struct spdk_nvme_qpair *qp, struct nvme_request *req, uint32_t sct, uint32_t sc, uint32_t dnr)
{
	struct spdk_nvme_cpl cpl;

	memset(&cpl, 0, sizeof(cpl));
	cpl.sqid = qp->id;
	cpl.status.sct = sct;
	cpl.status.sc = sc;
	cpl.status.dnr = dnr;
	nvme_complete_request(req->cb_fn, req->cb_arg, qp, req, &cpl);
}

/* _nvme_qpair_complete_abort_queued_reqs(): the aborting_queued_req list completes ABORTED_BY_REQUEST, dnr; the
 * callbacks run outside the completion context (a free there is immediate) */
static void
gen_complete_abort_queued(struct spdk_nvme_qpair *qp)
{
	STAILQ_HEAD(, nvme_request) tmp;
	struct nvme_request *req;

	if (STAILQ_EMPTY(&qp->aborting_queued_req)) {
		return;
	}
	STAILQ_INIT(&tmp);
	STAILQ_SWAP(&tmp, &qp->aborting_queued_req, nvme_request);
	while ((req = STAILQ_FIRST(&tmp)) != NULL) {
		STAILQ_REMOVE_HEAD(&tmp, stailq);
		gen_manual_complete(qp, req, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_ABORTED_BY_REQUEST, 1);
	}
}

/* nvme_qpair_abort_all_queued_reqs(): the err_req_head requests, the queued ones (ABORTED_SQ_DELETION, abort_dnr,
 * from a swapped-out list: the callbacks may run while the qpair is being deleted), the aborting ones */
static void
gen_abort_all_queued(struct spdk_nvme_qpair *qp)
{
	STAILQ_HEAD(, nvme_request) tmp;
	struct nvme_request *req;

	while ((req = STAILQ_FIRST(&qp->err_req_head)) != NULL) {
		STAILQ_REMOVE_HEAD(&qp->err_req_head, stailq);
		gen_manual_complete(qp, req, req->cpl.status.sct, req->cpl.status.sc, qp->abort_dnr);
	}
	STAILQ_INIT(&tmp);
	STAILQ_SWAP(&tmp, &qp->queued_req, nvme_request);
	while ((req = STAILQ_FIRST(&tmp)) != NULL) {
		STAILQ_REMOVE_HEAD(&tmp, stailq);
		gen_manual_complete(qp, req, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_ABORTED_SQ_DELETION, qp->abort_dnr);
	}
	gen_complete_abort_queued(qp);
}

/* P4.10a: nvme_qpair_abort_queued_reqs_with_cbarg() as stock (nvme_qpair.c 906-926): the queued requests matching
 * cmd_cb_arg (nvme_request_abort_match()) move to aborting_queued_req; the next generic poll completes them
 * ABORTED_BY_REQUEST (gen_complete_abort_queued()) */
uint32_t
nvme_qpair_abort_queued_reqs_with_cbarg(struct spdk_nvme_qpair *qpair, void *cmd_cb_arg)
{
	struct nvme_request *req, *tmp;
	uint32_t n = 0;

	STAILQ_FOREACH_SAFE(req, &qpair->queued_req, stailq, tmp) {
		if (!nvme_request_abort_match(req, cmd_cb_arg)) {
			continue;
		}
		STAILQ_REMOVE(&qpair->queued_req, req, nvme_request, stailq);
		STAILQ_INSERT_TAIL(&qpair->aborting_queued_req, req, stailq);
		n++;
	}
	return n;
}

/* nvme_qpair_check_enabled() as stock (nvme_qpair.c 928-988) */
static bool
gen_check_enabled(struct spdk_nvme_qpair *qp)
{
	struct nvme_request *req;

	if (nvme_qpair_get_state(qp) == NVME_QPAIR_CONNECTED && !qp->ctrlr->is_resetting) {
		nvme_qpair_set_state(qp, NVME_QPAIR_ENABLING);
		if (qp->ctrlr->trid.trtype == SPDK_NVME_TRANSPORT_PCIE && !qp->is_new_qpair) {
			gen_abort_all_queued(qp);
			g_ops.qpair_abort_reqs(qp, qp->abort_dnr);
		}
		nvme_qpair_set_state(qp, NVME_QPAIR_ENABLED);
		while ((req = STAILQ_FIRST(&qp->queued_req)) != NULL) {
			STAILQ_REMOVE_HEAD(&qp->queued_req, stailq);
			if (gen_resubmit_one(qp, req) != 0) {
				break;
			}
		}
	}
	if (qp->transport_failure_reason != SPDK_NVME_QPAIR_FAILURE_NONE &&
	    nvme_qpair_get_state(qp) == NVME_QPAIR_ENABLED) {
		if (qp->ctrlr->trid.trtype != SPDK_NVME_TRANSPORT_PCIE) {
			hdisconnect(qp);	/* nvme_ctrlr_disconnect_qpair(): vfio-user is not PCIe (I2) */
		}
		if (qp->transport_failure_reason == SPDK_NVME_QPAIR_FAILURE_RESET &&
		    hconnect(qp) != 0) {	/* nvme_ctrlr_reinitialize_io_qpair(): a synchronous connect */
			qp->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
		}
		return false;
	}
	return nvme_qpair_get_state(qp) == NVME_QPAIR_ENABLED;
}

/* the generic poll group (nvme_poll_group.c / nvme_transport.c): create, add, remove, process, destroy */
static void
pg_create(void)
{
	memset(&g_pg, 0, sizeof(g_pg));
	STAILQ_INIT(&g_pg.tgroups);
	g_pg.ctx = &g_pg;
	g_tg = g_ops.poll_group_create();
	CHECK(g_tg != NULL);
	g_tg->group = &g_pg;
	STAILQ_INIT(&g_tg->connected_qpairs);
	STAILQ_INIT(&g_tg->disconnected_qpairs);
	g_tg->num_connected_qpairs = 0;
	STAILQ_INSERT_TAIL(&g_pg.tgroups, g_tg, link);
	g_disc_cb = 0;
	memset(g_disc_cb_qid, 0, sizeof(g_disc_cb_qid));
	g_disc_hook = NULL;
}

static int
pg_add(struct spdk_nvme_qpair *qp)
{
	int rc;

	CHECK(nvme_qpair_get_state(qp) < NVME_QPAIR_CONNECTED);	/* nvme_transport_poll_group_add() asserts it */
	rc = g_ops.poll_group_add(g_tg, qp);
	if (rc == 0) {
		qp->poll_group = g_tg;
		qp->poll_group_tailq_head = &g_tg->disconnected_qpairs;
		STAILQ_INSERT_TAIL(&g_tg->disconnected_qpairs, qp, poll_group_stailq);
	}
	return rc;
}

static int
pg_remove(struct spdk_nvme_qpair *qp)
{
	/* spdk_nvme_poll_group_remove() -> nvme_transport_poll_group_remove() */
	if (nvme_qpair_get_state(qp) != NVME_QPAIR_DISCONNECTED) {
		return -EINVAL;
	}
	if (qp->poll_group_tailq_head == &qp->poll_group->connected_qpairs) {
		return -EINVAL;
	}
	if (qp->poll_group_tailq_head != &qp->poll_group->disconnected_qpairs) {
		return -ENOENT;
	}
	CHECK(g_ops.poll_group_remove(qp->poll_group, qp) == 0);
	STAILQ_REMOVE(&qp->poll_group->disconnected_qpairs, qp, spdk_nvme_qpair, poll_group_stailq);
	qp->poll_group = NULL;
	qp->poll_group_tailq_head = NULL;
	return 0;
}

/* spdk_nvme_poll_group_process_completions() for the one tgroup (re-entry refused as the generic code does) */
static int64_t
pg_poll(void)
{
	int64_t rc;

	if (g_pg.in_process_completions) {
		return 0;
	}
	g_pg.in_process_completions = true;
	rc = g_ops.poll_group_process_completions(g_tg, 0, disc_cb);
	g_pg.in_process_completions = false;
	return rc;
}

static int
pg_destroy(void)
{
	int rc = g_ops.poll_group_destroy(g_tg);

	if (rc == 0) {
		g_tg = NULL;
	}
	return rc;
}

/* a group member: created on ctrlr (NULL: g_pc), added to the poll group, connected */
static struct spdk_nvme_qpair *
gmember(struct spdk_nvme_ctrlr *ctrlr, uint16_t qid, bool delay)
{
	struct spdk_nvme_qpair *qp;

	g_hctrlr = ctrlr;
	qp = hcreate(qid, QS, NREQ, delay);
	g_hctrlr = NULL;
	CHECK(qp != NULL);
	nvme_qpair_set_state(qp, NVME_QPAIR_DISCONNECTED);
	CHECK(pg_add(qp) == 0);
	CHECK(hconnect(qp) == 0);
	return qp;
}

/* group polls (each one step of the target first) until n callbacks in total */
static void
gpump(uint32_t n)
{
	uint32_t i;

	for (i = 0; g_cb_total < n; i++) {
		CHECK(i < 2000000);
		step();
		CHECK(pg_poll() >= 0);
	}
}

static int32_t
host_poll(struct spdk_nvme_qpair *qp, uint32_t max)
{
	uint32_t before = g_cbq[qp->id];
	int32_t rc = spdk_nvme_qpair_process_completions(qp, max);

	CHECK(rc >= 0);
	CHECK((uint32_t)rc == g_cbq[qp->id] - before);	/* every completion it delivered, nothing else (P4.7e) */
	return rc;
}

/* keep up to g_qd_cap in flight until g_total have been submitted (from g_next_id) */
static void
fill(struct spdk_nvme_qpair *qp, enum io_kind kind)
{
	while (g_next_id < g_total && qp->queue_depth < g_qd_cap) {
		CHECK(submit_io(qp, g_next_id, kind) == 0);
		g_next_id++;
	}
}

/* step + poll until every submitted IO had its callback */
static void
pump(struct spdk_nvme_qpair *qp, uint32_t expect_cbs)
{
	uint32_t i;

	for (i = 0; g_cb_total < expect_cbs; i++) {
		CHECK(i < 2000000);
		step();
		host_poll(qp, 0);
	}
}

/* quiescent checks of a tile qpair: nothing in flight, every index free, no pending entry */
static void
check_idle(struct spdk_nvme_qpair *qp)
{
	struct nvme_iau_qpair *iq = IQ(qp);
	uint8_t seen[4096];
	uint32_t i;

	CHECK(qp->queue_depth == 0);
	CHECK(qp->num_outstanding_reqs == 0);
	CHECK(iq->n_pend == 0);
	CHECK(iq->ctrl_inflight == 0);
	CHECK(iq->idx_top == iq->credits);
	memset(seen, 0, sizeof(seen));
	for (i = 0; i < iq->credits; i++) {
		CHECK(iq->inflight[i] == NULL);
		CHECK(iq->idx_stack[i] < iq->credits && !seen[iq->idx_stack[i]]);
		seen[iq->idx_stack[i]] = 1;
	}
}

static void
check_no_ssd_db(void)
{
	uint32_t i;

	for (i = 0; i < sizeof(g_db) / sizeof(g_db[0]); i++) {
		CHECK(g_db[i] == 0 && g_db2[i] == 0);	/* the host never writes the SSD doorbells */
	}
}

/* the end of a case: delete, nothing leaked (g_expect_stale: descriptors a case made stale on purpose) */
static uint32_t g_expect_stale;
static void
finish(struct spdk_nvme_qpair *qp, uint16_t qid)
{
	check_no_ssd_db();
	CHECK(*page32(IAU_CQDB_SINK_OFFSET + 4u * qid) == 0);
	CHECK(mt_foreign_db(qid) == 0);
	g_hq = qp;	/* the qpair the Delete I/O CQ hook checks */
	hfree(qp);
	CHECK(ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, qid) >= 0);
	CHECK(!mt_sq_exists(qid) && !mt_cq_exists(qid));
	CHECK(g_md_live_allocs == g_allocs_base);
	CHECK(stderr_lines("IAU_TILE_STATS", " lost=0 ", " pend_left=0", NULL) >= 1);
	CHECK(mt_mstat(qid, "credit_stalls") == 0 && mt_mstat(qid, "sq_full_stalls") == 0);
	CHECK(mt_mstat(qid, "bad_cid") == 0 && mt_mstat(qid, "bad_ctrl") == 0 && mt_mstat(qid, "rec_inval") == 0);
	CHECK(mt_rstat(qid, "stale_gen") == g_expect_stale && mt_rstat(qid, "r_overflow") == 0 && mt_rstat(qid, "bad_db") == 0);
	g_expect_stale = 0;
}

/* run n reads of `kind` at up to cap in flight, all callbacks success */
static void
run_reads(struct spdk_nvme_qpair *qp, uint32_t first, uint32_t n, uint32_t cap, enum io_kind kind)
{
	uint32_t i, want = g_cb_total + n;

	g_next_id = first;
	g_total = first + n;
	g_qd_cap = cap;
	for (i = 0; g_cb_total < want; i++) {
		CHECK(i < 2000000);
		fill(qp, kind);
		step();
		host_poll(qp, 0);
	}
	for (i = first; i < first + n; i++) {
		CHECK(g_io[i].ncb == 1);
		CHECK(!spdk_nvme_cpl_is_error(&g_io[i].cpl));
		CHECK(g_io[i].cpl.sqid == IQ(qp)->route);	/* D6: cpl.sqid = route */
	}
}

/* ------------------------------------------------------------------ hooks */
/* every Create I/O CQ / SQ: the registration of the qpair being connected is published (A6, P4.4) */
static void
hook_registration(uint8_t opc, uint16_t qid)
{
	struct nvme_iau_qpair *iq;
	struct iau_tile_gcb *gcb;
	uint64_t gcb_iova;
	uint16_t route;
	uint8_t gen;

	if (opc != SPDK_NVME_OPC_CREATE_IO_CQ && opc != SPDK_NVME_OPC_CREATE_IO_SQ) {
		return;
	}
	CHECK(g_qps[qid] != NULL && g_qps[qid]->id == qid);
	iq = IQ(g_qps[qid]);
	gcb = iq->g->gcb;
	CHECK(qpage64(g_qps[qid], IAU_QCFG_OFFSET)[qid] == nvme_pcie_iau_qcfg_pack(iq->credits, iq->nsid));
	CHECK(iau_tile_qcfg2_unpack(qpage64(g_qps[qid], IAU_QCFG2_OFFSET)[qid], &gcb_iova, &route, &gen) == 0);
	CHECK(gcb_iova == iq->g->gcb_iova && route == iq->route && gen == iq->gen);
	CHECK(gcb->member[route].valid == IAU_TILE_MEMBER_VALID && gcb->member[route].gen == iq->gen);
	CHECK(gcb->member[route].qid == qid && gcb->member[route].credits == iq->credits);
	if (iq->g->is_private) {
		CHECK(gcb->ring[route % gcb->k].d_head == 0 && gcb->db[route % gcb->k].d_tail == 0);	/* a fresh ring */
		CHECK(iq->ring->d_written == 0 && iq->ring->r_head == 0 && iq->ring->r_phase == 1);
	} else {
		CHECK(gcb->k == iq->g->k && gcb->n_routes == IAU_TILE_MAX_ROUTES && gcb->member[route].ring == route % gcb->k);
	}
}

/* every admin command: the registration before Create I/O CQ / SQ, the route's FLUSH before Delete I/O SQ
 * (D11), and Admin Delete I/O CQ only after the Delete SQ completion and the drain (A4, A18) */
static uint32_t g_dcq_checked, g_dsq_checked, g_locked_deletes;
static uint64_t g_dw_dsq[65];	/* by qid: the ring's d_written at the route's Delete I/O SQ (R08) */
static void
hook_admin(uint8_t opc, uint16_t qid)
{
	struct nvme_iau_qpair *iq;

	hook_registration(opc, qid);
	if ((opc == SPDK_NVME_OPC_DELETE_IO_SQ || opc == SPDK_NVME_OPC_DELETE_IO_CQ) && g_qps[qid] != NULL &&
	    nvme_qpair_get_state(g_qps[qid]) == NVME_QPAIR_DESTROYING && IQ(g_qps[qid])->g != NULL &&
	    !IQ(g_qps[qid])->g->is_private) {
		/* n1: a shared member's delete op (deferred ones too) runs under its controller's lock, as stock's free
		 * holds it around the transport delete (stock's own Create I/O SQ error path is not a delete op) */
		CHECK(g_qps[qid]->ctrlr->lock_depth > 0);
		g_locked_deletes++;
	}
	if (opc == SPDK_NVME_OPC_DELETE_IO_SQ) {
		CHECK(g_qps[qid] != NULL);
		iq = IQ(g_qps[qid]);
		if (iq->state == NVME_IAU_RT_ACTIVE || iq->state == NVME_IAU_RT_FLUSHING) {
			uint64_t p = iq->ring->d_written - 1;
			uint32_t k = iq->route % iq->g->k;

			CHECK(iq->flushed == 1 && iq->state == NVME_IAU_RT_FLUSHING);
			/* the route's last descriptor (on a shared ring other members may write after it) */
			CHECK(iq->ring->d_written != 0 && (!iq->g->is_private || dkind(iq, p) == IAU_TILE_K_FLUSH));
			CHECK(iq->ring->db == &iq->g->gcb->db[k].d_tail && *iq->ring->db == iq->ring->d_tail);	/* rung */
		}
		if (iq->ring != NULL) {
			g_dw_dsq[qid] = iq->ring->d_written;	/* R08: the route's writes end before its Delete I/O SQ */
		}
		g_dsq_checked++;
		return;
	}
	if (opc != SPDK_NVME_OPC_DELETE_IO_CQ) {
		return;
	}
	CHECK(g_qps[qid] != NULL);
	iq = IQ(g_qps[qid]);
	if (iq->state == NVME_IAU_RT_JOINED) {
		return;	/* the stock Create I/O SQ error path's Delete CQ: the route never bound */
	}
	CHECK(ev_find(EV_DONE, SPDK_NVME_OPC_DELETE_IO_SQ, qid) >= 0);
	CHECK(iq->state == NVME_IAU_RT_GONE);
	CHECK(g_qps[qid]->queue_depth == 0 && iq->ctrl_inflight == 0 && iq->n_pend == 0);
	CHECK(TAILQ_EMPTY(&iq->abort_q));
	/* P4.8: a shared route is released only after every slot it wrote was fetched (or its ring closed) */
	/* P4.8: a shared route is released only after every slot it wrote was fetched (or its ring closed); the oracle
	 * is the ring's d_written recorded at the route's Delete I/O SQ, not the implementation's last_w (R08) */
	CHECK(iq->g->is_private || iq->g->gr[iq->route % iq->g->k].closed || *iq->ring->d_head >= g_dw_dsq[qid]);
	g_dcq_checked++;
}

/* ------------------------------------------------------------------ cases */
static void
case_connect(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_pcie_qpair *pq;
	struct nvme_iau_qpair *iq;
	struct iau_tile_gcb *gcb;
	char want[256];

	setup(NULL, false);
	qp = make_qpair(1, true);
	pq = nvme_pcie_qpair(qp);
	iq = IQ(qp);
	gcb = iq->g->gcb;
	CHECK(iq->credits == NTR && iq->nsid == 1 && iq->route == 0 && iq->lba_shift == 9 && iq->entries == QS);
	CHECK(iq->g->is_private && iq->g->k == 1 && iq->g->n_members == 1);
	CHECK(iq->g->route_qp[0] == qp && iq->g->route[0] == iq);
	/* GCB header and lines */
	CHECK(gcb->magic == IAU_TILE_GCB_MAGIC && gcb->version == IAU_TILE_GCB_VERSION && gcb->k == 1);
	CHECK(gcb->n_routes == 1 && gcb->gid == iq->g->gid && gcb->flags == 0);
	/* P4.10c (A21): the ctx region of a private group, B(c) for its one route of c credits, published at its creation */
	CHECK(gcb->ctx_iova != 0 && gcb->ctx_iova == iq->g->ctx_iova && gcb->ctx_iova == (uintptr_t)iq->g->ctx &&
	      (gcb->ctx_iova & 4095) == 0 && gcb->ctx_bytes == iq->g->ctx_bytes && gcb->ctx_bytes == mt_ctx_private_bytes(NTR));
	CHECK(((uintptr_t)gcb & (IAU_TILE_GCB_ALIGN - 1)) == 0 && iq->g->gcb_iova == (uintptr_t)gcb);
	CHECK(gcb->ring[0].d_iova == iq->ring->d_iova && gcb->ring[0].r_iova == iq->ring->r_iova);
	CHECK(gcb->ring[0].d_entries == iau_tile_private_entries(NTR) && gcb->ring[0].r_entries == iau_tile_private_entries(NTR));
	CHECK(gcb->ring[0].d_stride == IAU_TILE_DESC_BYTES);
	CHECK(gcb->member[0].valid == IAU_TILE_MEMBER_VALID && gcb->member[0].ring == 0 && gcb->member[0].qid == 1);
	CHECK(gcb->member[0].credits == NTR && gcb->member[0].nsid == 1 && gcb->member[0].timeout_us == 0);
	CHECK(gcb->member[0].entries == QS && gcb->member[0].echo_iova == iq->echo_iova);
	CHECK((gcb->member[0].echo_iova & 63) == 0 && gcb->member[0].lba_shift == 9 && gcb->member[0].gen == iq->gen);
	/* QCFG / QCFG2 */
	CHECK(page64(IAU_QCFG_OFFSET)[1] == nvme_pcie_iau_qcfg_pack(NTR, 1));
	CHECK(page64(IAU_QCFG2_OFFSET)[1] == iau_tile_qcfg2_pack(iq->g->gcb_iova, 0, iq->gen));
	/* doorbells: the CQ sink */
	CHECK(pq->sq_tdbl == page32(IAU_CQDB_SINK_OFFSET + 4) && pq->cq_hdbl == page32(IAU_CQDB_SINK_OFFSET + 4));
	CHECK(ev_find(EV_SUB, SPDK_NVME_OPC_CREATE_IO_CQ, 1) >= 0 && ev_find(EV_SUB, SPDK_NVME_OPC_CREATE_IO_SQ, 1) >= 0);
	CHECK(mt_member_gen(1) == iq->gen && mt_rings() == 1);
	snprintf(want, sizeof(want), "IAU_TILE_QPAIR qid=1 gid=%u route=0 ring=0 gen=%u credits=%u nsid=1 fast=0 "
		 "tmo_us=0 private=1", iq->g->gid, iq->gen, NTR);
	CHECK(stderr_lines(want, NULL) == 1);
	snprintf(want, sizeof(want), "IAU_TILE_GROUP gid=%u k=1 entries=%u stride=64 private=1", iq->g->gid,
		 iau_tile_private_entries(NTR));
	CHECK(stderr_lines(want, NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_OPS tile=1", NULL) == 1);
	finish(qp, 1);
	CHECK(page64(IAU_QCFG2_OFFSET)[1] == 0 && page64(IAU_QCFG_OFFSET)[1] == 0);	/* left */
	CHECK(stderr_lines("IAU_TILE_GROUP_END", NULL) == 1);
}

/* P4.7e: the fast IO test (nvme_iau_cmd_rw_fast()) against iau_tile_cmd_is_io(), on one command */
static uint64_t g_cls_n, g_cls_fast, g_cls_full;
static void
cls_one(const struct nvme_iau_qpair *iq, const struct spdk_nvme_cmd *c, uint64_t buf)
{
	bool fast = nvme_iau_cmd_rw_fast(iq, c, buf);
	bool full = iau_tile_cmd_is_io(c, buf, iq->lba_shift, iq->nsid);
	bool rw = c->opc == SPDK_NVME_OPC_READ || c->opc == SPDK_NVME_OPC_WRITE;

	g_cls_n++;
	CHECK(nvme_iau_cmd_rw_fast_fw(iq, c, buf) == fast);
	CHECK(!fast || full);				/* fast => full: fast-then-fallback == full */
	CHECK(fast == (rw && c->fuse == 0 && full));	/* exactly the unfused READ / WRITE subset */
	if (full) {
		/* the fast d0 builder equals the full one on every IO kind, fused ones included (so submit_other()
		 * could use either: review C14 is an equivalent mutant; the fused submit test pins the fuse bits) */
		CHECK(nvme_iau_d0_rw_fast(c, 0x1234000000560000ull) == iau_tile_d0_from_cmd(c, 0x1234000000560000ull));
		g_cls_full++;
	}
	if (fast) {
		uint64_t tmpl = iau_tile_d0(0, 0, 3, 0, iau_tile_cflags(IAU_TILE_CF_TMO, 5)), list[IAU_TILE_PRP_MAX];
		uint64_t d[8] = { nvme_iau_d0_rw_fast(c, tmpl), iau_tile_d1_from_cmd(c), buf, 0, c->nsid, 1, 2, 0 };
		struct spdk_nvme_cmd sqe, rep;

		g_cls_fast++;
		CHECK(nvme_iau_d0_rw_fast_fw(c, tmpl) == d[0]);
		CHECK(d[0] == iau_tile_d0_from_cmd(c, tmpl));	/* the same d0 as the full path builds */
		/* the engine's SQE (D7) and its replay (D17) both carry the route's nsid, which is c's (A15) */
		CHECK(iau_tile_sqe_from_io(d, 0x5123, iq->nsid, iq->lba_shift, list, 0x10000, &sqe) == 0);
		CHECK(sqe.opc == c->opc && sqe.fuse == 0 && sqe.nsid == c->nsid && sqe.cid == 0x5123);
		CHECK(sqe.cdw10 == c->cdw10 && sqe.cdw11 == c->cdw11 && sqe.cdw12 == c->cdw12 && sqe.cdw13 == 0);
		CHECK(sqe.cdw14 == 0 && sqe.cdw15 == 0 && sqe.mptr == 0 && sqe.psdt == 0 && sqe.dptr.prp.prp1 == buf);
		CHECK(iau_tile_replay_to_sqe(iau_tile_d0_opc(d[0]), iau_tile_d0_flags(d[0]), iau_tile_d0_nlb(d[0]), d[1], buf,
					   iq->nsid, 0x5123, iq->lba_shift, list, 0x10000, &rep) == 0);
		CHECK(memcmp(&rep, &sqe, sizeof(sqe)) == 0);
	}
}

/* every opcode x fuse x rsvd1 x psdt, then each term of iau_tile_cmd_is_io() at its boundaries, on routes of
 * several lba_shift and nsid values (nsid 0 and lba_shift > 17: never fast) */
static void
classify_p47e(void)
{
	static const uint8_t shifts[] = { 9, 12, 16, 17, 18, 31 };
	static const uint32_t nsids[] = { 1, 7, 0 };
	struct nvme_iau_qpair iq;
	struct spdk_nvme_cmd c, b;
	uint32_t si, ni, opc, fuse, r1, psdt, k, lim, bit;
	uint64_t buf = 0x7f0000101000ull;

	for (si = 0; si < sizeof(shifts); si++) {
		for (ni = 0; ni < 3; ni++) {
			memset(&iq, 0, sizeof(iq));
			iq.lba_shift = shifts[si];
			iq.nsid = nsids[ni];
			iq.nlb_lim = nvme_iau_nlb_lim(iq.nsid, iq.lba_shift);
			CHECK(iq.nlb_lim == (iq.nsid != 0 && iq.lba_shift <= 17 ? 0x20000u >> iq.lba_shift : 0));
			lim = iq.nlb_lim != 0 ? iq.nlb_lim : 1;
			memset(&b, 0, sizeof(b));
			b.nsid = iq.nsid != 0 ? iq.nsid : 1;
			b.cdw10 = 0x1234;
			b.cdw11 = 0x5;
			b.cdw12 = lim - 1;
			for (opc = 0; opc < 256; opc++) {
				for (fuse = 0; fuse < 4; fuse++) {
					for (r1 = 0; r1 < 16; r1 += 5) {
						for (psdt = 0; psdt < 4; psdt++) {
							c = b;
							c.opc = opc;
							c.fuse = fuse;
							c.rsvd1 = r1;
							c.psdt = psdt;
							cls_one(&iq, &c, buf);
							c.cdw12 = 0;	/* DSM / no-data forms */
							cls_one(&iq, &c, buf);
						}
					}
				}
			}
			for (opc = SPDK_NVME_OPC_WRITE; opc <= SPDK_NVME_OPC_READ; opc++) {
				const uint32_t nlbs[] = { 0, lim - 1, lim, lim + 1, 0xFFFF };
				const uint64_t bufs[] = { buf, buf + 1, buf + 2, buf + 3, buf + 4, 0, buf + 0xFFC };
				const uint32_t ns[] = { 0, b.nsid, b.nsid + 1, 0xFFFFFFFFu };

				for (fuse = 0; fuse < 4; fuse++) {
					c = b;
					c.opc = opc;
					c.fuse = fuse;
					for (k = 0; k < 5; k++) {		/* nlb, with FUA / LR */
						c.cdw12 = nlbs[k];
						cls_one(&iq, &c, buf);
						c.cdw12 = nlbs[k] | (1u << 30);
						cls_one(&iq, &c, buf);
						c.cdw12 = nlbs[k] | (1u << 31) | (1u << 30);
						cls_one(&iq, &c, buf);
					}
					c.cdw12 = lim - 1;
					for (bit = 16; bit < 32; bit++) {	/* cdw12 [29:16] reserved, [31:30] flags */
						c.cdw12 = (lim - 1) | (1u << bit);
						cls_one(&iq, &c, buf);
					}
					c.cdw12 = lim - 1;
					for (k = 0; k < 7; k++) {
						cls_one(&iq, &c, bufs[k]);
					}
					for (k = 0; k < 4; k++) {
						c.nsid = ns[k];
						cls_one(&iq, &c, buf);
					}
					c.nsid = b.nsid;
					for (k = 0; k < 7; k++) {	/* one reserved word at a time, low and high bit */
						struct spdk_nvme_cmd x;
						uint32_t v;

						for (v = 0; v < 2; v++) {
							x = c;
							switch (k) {
							case 0: x.rsvd2 = v ? 0x80000000u : 1; break;
							case 1: x.rsvd3 = v ? 0x80000000u : 1; break;
							case 2: x.mptr = v ? 1ull << 63 : 1; break;
							case 3: x.cdw13 = v ? 0x80000000u : 1; break;
							case 4: x.cdw14 = v ? 0x80000000u : 1; break;
							case 5: x.cdw15 = v ? 0x80000000u : 1; break;
							default: x.dptr.prp.prp1 = 0x1000; x.dptr.prp.prp2 = 0x2000; break;
							}
							cls_one(&iq, &x, buf);
						}
					}
				}
			}
		}
	}
	CHECK(g_cls_fast > 200 && g_cls_n > 500000 && g_cls_full > g_cls_fast);
	printf("    classify: %" PRIu64 " commands, %" PRIu64 " IO kinds, %" PRIu64 " fast, fast == (READ/WRITE && fuse 0 && "
	       "full)\n", g_cls_n, g_cls_full, g_cls_fast);
}

/* P4.7e: an injection armed by the application, and one armed from inside a callback */
static struct nvme_error_cmd g_ec;
static uint32_t g_arm_at = UINT32_MAX;
static void
hook_arm(struct io_ctx *c)
{
	if ((uint32_t)(c - g_io) == g_arm_at) {
		g_arm_at = UINT32_MAX;
		TAILQ_INSERT_TAIL(&c->qp->err_cmd_head, &g_ec, link);	/* spdk_nvme_qpair_add_cmd_error_injection() */
	}
}

/* a submit refused after the index was taken: everything it took is back, nothing was written (review I1) */
static void
refused(struct spdk_nvme_qpair *qp, uint32_t id, enum io_kind kind, int want)
{
	struct nvme_iau_qpair *iq = IQ(qp);
	struct nvme_pcie_qpair *pq = nvme_pcie_qpair(qp);
	uint64_t w = iq->ring->d_written, subs = pq->stat->submitted_requests, qr = pq->stat->queued_requests;
	uint32_t top = iq->idx_top, qd = qp->queue_depth, nor = qp->num_outstanding_reqs, i;
	uint16_t next_idx = iq->idx_stack[iq->idx_top - 1], tail = iq->ring->d_tail;

	CHECK(submit_io(qp, id, kind) == want);	/* submit_io() frees the request on failure */
	CHECK(iq->idx_top == top && iq->idx_stack[iq->idx_top - 1] == next_idx && iq->inflight[next_idx] == NULL);
	CHECK(qp->queue_depth == qd && qp->num_outstanding_reqs == nor && iq->ring->d_written == w);
	CHECK(iq->ring->d_tail == tail && pq->stat->submitted_requests == subs && pq->stat->queued_requests == qr);
	CHECK(!g_io[id].submitted && g_out[qp->id] == qd);
	for (i = 0; i < iq->credits; i++) {
		CHECK(iq->inflight[i] == NULL || iq->inflight[i] != g_io[id].req);
	}
}

/* P4.7e review I1: the submit-level guards of the fast IO test, and submit_other()'s rollback */
static void
submit_guards_p47e(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint64_t w;
	uint32_t i;

	qp = make_qpair(4, true);	/* delay_cmd_submit: nothing is rung before a poll */
	iq = IQ(qp);
	/* the rule (nvme_iau.h, P4.5): an SGL payload or a metadata buffer is not an IO kind; a contiguous payload whose
	 * PRP1 is not dword aligned goes RAW. P4.10c: RAW builds them as stock's PRP path does (cases raw_sgl_prp,
	 * raw_bad_payload: a payload it cannot describe is refused through the IAU, rc 0), so submit_other()'s rollback is
	 * reached only by a RAW the ring cannot carry (stride 48, D5: -ENOTSUP), forced here by the ring's stride (white
	 * box). Each after the index was taken: all of it rolled back */
	iq->ring->stride = IAU_TILE_DESC48_BYTES;
	refused(qp, 330, K_SGL, -ENOTSUP);
	refused(qp, 331, K_MD, -ENOTSUP);
	refused(qp, 332, K_UNAL, -ENOTSUP);
	iq->ring->stride = IAU_TILE_DESC_BYTES;
	/* a fused READ (FIRST) + WRITE (SECOND) pair: IO kinds, but not the fast test's: submit_other() builds d0
	 * with the fuse bits (C14) */
	w = iq->ring->d_written;
	CHECK(submit_io(qp, 333, K_FUSE1) == 0 && submit_io(qp, 334, K_FUSE2) == 0);
	CHECK(dkind(iq, w) == IAU_TILE_K_IO && dkind(iq, w + 1) == IAU_TILE_K_IO);
	CHECK((iau_tile_d0_flags(dword(iq, w, 0)) & IAU_TILE_F_FUSE_MASK) == SPDK_NVME_CMD_FUSE_FIRST);
	CHECK((iau_tile_d0_flags(dword(iq, w + 1, 0)) & IAU_TILE_F_FUSE_MASK) == SPDK_NVME_CMD_FUSE_SECOND);
	CHECK(dword(iq, w, 0) == iau_tile_d0_from_cmd(&g_io[333].req->cmd, iq->d0_tmpl));
	CHECK(dword(iq, w + 1, 0) == iau_tile_d0_from_cmd(&g_io[334].req->cmd, iq->d0_tmpl));
	/* a split child request (payload_offset 512): d2 = the payload + 512 (C16) */
	CHECK(submit_io(qp, 335, K_OFF) == 0);
	CHECK(dkind(iq, w + 2) == IAU_TILE_K_IO && dword(iq, w + 2, 2) == (uintptr_t)g_buf + 512);
	CHECK(iq->st.sub_req == 3 && iq->st.sub_raw == 0);
	pump(qp, g_cb_total + 3);
	for (i = 333; i < 336; i++) {
		CHECK(g_io[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[i].cpl));
	}
	{
		struct spdk_nvme_cmd sq[3];	/* the SQEs the SSD saw (copied: mt_seen() keeps bytes) */

		for (i = 0; i < 3; i++) {
			memcpy(&sq[i], mt_seen(333 + i)->sqe[0], sizeof(sq[i]));
		}
		CHECK(sq[0].fuse == SPDK_NVME_CMD_FUSE_FIRST && sq[1].fuse == SPDK_NVME_CMD_FUSE_SECOND);
		CHECK(sq[2].dptr.prp.prp1 == (uintptr_t)g_buf + 512);
	}
	/* the refused submits left no stale in-flight entry (C17): three reads in flight, then the device goes
	 * away and qpair_abort_reqs ends exactly those three; the refused ones never get a callback */
	for (i = 336; i < 339; i++) {
		CHECK(submit_io(qp, i, K_READ) == 0);
	}
	iq->ring->stride = IAU_TILE_DESC48_BYTES;
	refused(qp, 339, K_SGL, -ENOTSUP);
	iq->ring->stride = IAU_TILE_DESC_BYTES;
	host_poll(qp, 0);	/* rung */
	mt_engine_step(g_md_now / 1000);
	mt_vanish(4);
	g_pc->ctrlr.is_removed = true;
	i = g_cb_total;
	g_ops.qpair_abort_reqs(qp, 1);
	CHECK(g_cb_total == i + 3);
	for (i = 336; i < 339; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	}
	for (i = 330; i < 340; i++) {
		CHECK(i == 333 || i == 334 || i == 335 || (i >= 336 && i < 339) || g_io[i].ncb == 0);
	}
	check_idle(qp);
	g_hq = qp;
	hfree(qp);
	g_pc->ctrlr.is_removed = false;
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* P4.7e review m1 / I14: a fast record with w0 == 0 (a request-free IO with a NULL cb_fn, legal in P4.9) takes
 * the generic path, which skips the NULL call, with and without an armed injection (whose inline compare value
 * is NVME_IAU_W0_NEVER, never a w0); and a cold record with w0 == 0 (deliver()) likewise */
static void
sentinel_p47e(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	struct nvme_request *head;
	uint32_t pass, k;

	qp = make_qpair(5, false);
	iq = IQ(qp);
	mt_vanish(5);	/* the engine is gone: these records are injected */
	head = STAILQ_FIRST(&qp->free_req);
	for (pass = 0; pass < 3; pass++) {
		struct nvme_iau_ring *r = iq->ring;
		uint64_t w2 = pass < 2 ? 0x55u : iau_tile_w2(0, IAU_TILE_R_ABORTED, 0, 0);
		uint64_t w3 = iau_tile_w3(0, 0, pass < 2 ? 0x123 : IAU_TILE_TAG_NONE,
					pass < 2 ? 0 : iau_tile_status(0, SPDK_NVME_SC_ABORTED_SQ_DELETION, true));

		if (pass == 1) {
			memset(&g_ec, 0, sizeof(g_ec));
			g_ec.opc = SPDK_NVME_OPC_READ;
			g_ec.err_count = 5;
			TAILQ_INSERT_TAIL(&qp->err_cmd_head, &g_ec, link);	/* armed: inl = NVME_IAU_W0_NEVER */
		}
		qp->queue_depth++;		/* a request-free IO in flight (P4.9 accounting) */
		qp->num_outstanding_reqs++;
		iau_tile_rec_publish(&r->r[r->r_head], 0, 0x1234, w2, w3, r->r_phase);
		CHECK(spdk_nvme_qpair_process_completions(qp, 0) == 1);	/* delivered, no call */
		CHECK(qp->queue_depth == 0 && qp->num_outstanding_reqs == 0 && STAILQ_FIRST(&qp->free_req) == head);
		CHECK(iq->idx_top == iq->credits && iq->g->stray == 0);
		if (pass == 1) {
			TAILQ_REMOVE(&qp->err_cmd_head, &g_ec, link);
		}
	}
	for (k = 0; k < iq->credits; k++) {
		CHECK(iq->inflight[k] == NULL);
	}
	{
		struct nvme_iau_ring *r = iq->ring;

		iau_tile_rec_publish(&r->r[r->r_head], 0, 0, iau_tile_w2(0, IAU_TILE_R_DETACHED, 0, IAU_TILE_RF_CLOSED),
				   iau_tile_w3(0, 0, IAU_TILE_TAG_NONE, IAU_TILE_MARK_STATUS), r->r_phase);
	}
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == 0 && iq->state == NVME_IAU_RT_GONE);
	g_hq = qp;
	hfree(qp);
	CHECK(stderr_lines("IAU_TILE_LOST qid=5", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

static uint32_t g_zero_n;
static void
zero_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	CHECK(!spdk_nvme_cpl_is_error(cpl));
	g_zero_n++;
}

static void
reads_p47e(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	struct nvme_request *req;
	struct nvme_payload pl;
	uint32_t i;

	classify_p47e();

	/* the application armed a completion-side injection (READ, 2 commands, unrecovered read error): every
	 * request-backed record of the pass takes nvme_iau_req_done() -> nvme_complete_request(), which injects
	 * exactly as stock (the first err_count successful READs get the status, every other field kept) */
	qp = make_qpair(2, false);
	iq = IQ(qp);
	memset(&g_ec, 0, sizeof(g_ec));
	g_ec.opc = SPDK_NVME_OPC_READ;
	g_ec.err_count = 2;
	g_ec.status.sct = SPDK_NVME_SCT_MEDIA_ERROR;
	g_ec.status.sc = SPDK_NVME_SC_UNRECOVERED_READ_ERROR;
	TAILQ_INSERT_TAIL(&qp->err_cmd_head, &g_ec, link);
	for (i = 300; i < 305; i++) {
		CHECK(submit_io(qp, i, K_READ) == 0);
		pump(qp, g_cb_total + 1);
		CHECK(g_io[i].ncb == 1 && g_io[i].cpl.cid == mt_seen(i)->cid[0] && g_io[i].cpl.sqid == 0);
		/* the injected cpl is the success cpl with sct / sc replaced: the SSD's cdw0 is kept */
		CHECK(g_io[i].cpl.cdw0 == mt_cdw0(g_io[i].cpl.cid) && g_io[i].cpl.cdw1 == 0 && g_io[i].cpl.status.dnr == 0);
		if (i < 302) {
			CHECK(g_io[i].cpl.status.sct == SPDK_NVME_SCT_MEDIA_ERROR);
			CHECK(g_io[i].cpl.status.sc == SPDK_NVME_SC_UNRECOVERED_READ_ERROR);
		} else {
			CHECK(!spdk_nvme_cpl_is_error(&g_io[i].cpl));
		}
	}
	CHECK(g_ec.err_count == 0 && mt_mstat(2, "rec_cpl") == 5);	/* the SSD completed all five */
	TAILQ_REMOVE(&qp->err_cmd_head, &g_ec, link);
	/* armed from inside a callback: applies from the NEXT pass (nvme_pcie_md_poll()'s per-poll rule; stock
	 * applies it from the next record): the other three records of that pass are not injected */
	g_ec.err_count = 10;
	g_arm_at = 310;
	g_cb_hook = hook_arm;
	for (i = 310; i < 314; i++) {
		CHECK(submit_io(qp, i, K_READ) == 0);
	}
	for (i = 0; i < 50 && mt_mstat(2, "rec_cpl") < 9; i++) {
		step();		/* all four records posted before the host polls */
	}
	CHECK(mt_mstat(2, "rec_cpl") == 9);
	CHECK(host_poll(qp, 0) == 4);
	g_cb_hook = NULL;
	for (i = 310; i < 314; i++) {
		CHECK(g_io[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[i].cpl));
	}
	CHECK(g_arm_at == UINT32_MAX && !TAILQ_EMPTY(&qp->err_cmd_head) && g_ec.err_count == 10);
	CHECK(submit_io(qp, 314, K_READ) == 0);
	pump(qp, g_cb_total + 1);
	CHECK(g_io[314].cpl.status.sc == SPDK_NVME_SC_UNRECOVERED_READ_ERROR && g_ec.err_count == 9);
	TAILQ_REMOVE(&qp->err_cmd_head, &g_ec, link);

	/* a request with no callback (cb_fn NULL) completes inline without a call, as stock skips it; a READ with
	 * payload_size 0 and a non-NULL buffer pointer takes the full test, whose d2 is 0 */
	pl = NVME_PAYLOAD_CONTIG(g_buf, NULL);
	req = nvme_allocate_request(qp, &pl, 4096, 0, NULL, NULL);
	CHECK(req != NULL);
	req->cmd.opc = SPDK_NVME_OPC_READ;
	req->cmd.nsid = 1;
	req->cmd.cdw10 = 320;
	req->cmd.cdw12 = 7;
	CHECK(g_ops.qpair_submit_request(qp, req) == 0);
	for (i = 0; i < 100 && qp->queue_depth != 0; i++) {
		step();
		CHECK(spdk_nvme_qpair_process_completions(qp, 0) == 1 || qp->queue_depth == 1);
	}
	CHECK(qp->queue_depth == 0 && qp->num_outstanding_reqs == 0 && STAILQ_FIRST(&qp->free_req) == req);
	CHECK(mt_seen(320)->n == 1);
	req = nvme_allocate_request(qp, &pl, 0, 0, zero_cb, NULL);
	CHECK(req != NULL);
	req->cmd.opc = SPDK_NVME_OPC_READ;
	req->cmd.nsid = 1;
	req->cmd.cdw10 = 321;
	req->cmd.cdw12 = 7;
	i = (uint32_t)iq->ring->d_written;
	CHECK(g_ops.qpair_submit_request(qp, req) == 0);
	CHECK(iq->ring->d_written == i + 1 && dkind(iq, i) == IAU_TILE_K_IO && dword(iq, i, 2) == 0);	/* d2 = 0 */
	for (i = 0; i < 100 && g_zero_n == 0; i++) {
		step();
		(void)spdk_nvme_qpair_process_completions(qp, 0);
	}
	CHECK(g_zero_n == 1 && qp->queue_depth == 0 && mt_seen(321)->n == 1);
	check_idle(qp);
	finish(qp, 2);
	submit_guards_p47e();
	sentinel_p47e();
}

static void
case_reads(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_pcie_qpair *pq;
	struct nvme_iau_qpair *iq;
	uint32_t i, polls;
	uint16_t tags[128];

	setup(NULL, false);
	qp = make_qpair(1, true);
	pq = nvme_pcie_qpair(qp);
	iq = IQ(qp);
	for (i = 0; i < 128; i++) {
		CHECK(submit_io(qp, i, K_READ) == 0);
	}
	CHECK(iq->ring->d_written == 128 && iq->g->gcb->db[0].d_tail == 0);	/* delay_cmd_submit: not rung */
	CHECK(qp->queue_depth == 128 && iq->st.sub_req == 128);
	/* descriptor 5 */
	CHECK(dword(iq, 5, 0) == iau_tile_d0(SPDK_NVME_OPC_READ, 0, 0, 7, iau_tile_cflags(0, iq->gen)));
	CHECK(dword(iq, 5, 1) == 5 && dword(iq, 5, 2) == (uintptr_t)g_buf && dword(iq, 5, 4) == 1);
	CHECK(dword(iq, 5, 5) == exp_d5(g_io[5].req) && dword(iq, 5, 6) == (uintptr_t)g_io[5].req);
	CHECK(dword(iq, 5, 3) == 0 && dword(iq, 5, 7) == 0);
	CHECK(g_io[5].req->cmd.cid < iq->credits && iq->inflight[g_io[5].req->cmd.cid] == g_io[5].req);
	host_poll(qp, 0);
	CHECK(iq->g->gcb->db[0].d_tail == 128 && pq->stat->sq_mmio_doorbell_updates == 1);	/* one per poll */
	for (polls = 1; g_cb_total < 128; polls++) {
		CHECK(polls < 100000);
		step();
		host_poll(qp, 0);
	}
	CHECK(pq->stat->sq_mmio_doorbell_updates == 1 && pq->stat->polls == polls);
	CHECK(pq->stat->completions == 128 && pq->stat->submitted_requests == 128);
	for (i = 0; i < 128; i++) {
		CHECK(g_io[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[i].cpl));
		CHECK(g_io[i].cpl.sqid == 0);
		tags[i] = g_io[i].cpl.cid;
		CHECK(mt_seen(i)->n == 1 && mt_seen(i)->cid[0] == tags[i]);	/* cpl.cid = the engine's tag */
	}
	CHECK(iq->g->stray == 0 && iq->g->records == 128);
	check_idle(qp);
	CHECK(mt_mstat(1, "rec_cpl") == 128 && mt_mstat(1, "sqes_written") == 128);
	finish(qp, 1);
	reads_p47e();
}

static uint32_t g_fr_armed, g_fr_idx_top, g_fr_qd;
static int g_fr_rc;
static void
hook_full_resubmit(struct io_ctx *c)
{
	if (g_fr_armed) {
		g_fr_armed = 0;
		g_fr_idx_top = IQ(c->qp)->idx_top;
		g_fr_qd = c->qp->queue_depth;
		g_fr_rc = submit_io(c->qp, NTR + 1, K_READ);
	}
}

static uint32_t g_cold_n, g_cold_bad;
static void
hook_cold_full(struct io_ctx *c)
{
	uint32_t id = (uint32_t)(c - g_io);

	if (id == 3000 || id == 3001) {
		/* the cold callback runs with its index and credit already back: one free index, NTR - 1 in flight */
		g_cold_bad += IQ(c->qp)->idx_top != 1 || c->qp->queue_depth != NTR - 1;
		g_cold_bad += submit_io(c->qp, id + NTR, K_READ) != 0;
		g_cold_n++;
	}
}

static void
case_credits(void)
{
	struct spdk_nvme_qpair *qp;
	uint32_t i;

	setup(NULL, false);
	qp = make_qpair(1, true);
	for (i = 0; i < NTR; i++) {
		CHECK(submit_io(qp, i, K_READ) == 0);
	}
	CHECK(qp->queue_depth == NTR && IQ(qp)->idx_top == 0);
	CHECK(submit_io(qp, NTR, K_READ) == -EAGAIN);
	CHECK(nvme_pcie_qpair(qp)->stat->queued_requests == 1);
	/* R55: the first callback runs at full credits; its in-flight index and its credit are back BEFORE the
	 * callback (nvme_iau_req_done(), consume()), so a resubmit from inside it succeeds */
	g_fr_armed = 1;
	g_cb_hook = hook_full_resubmit;
	pump(qp, NTR);
	g_cb_hook = NULL;
	CHECK(g_fr_armed == 0 && g_fr_rc == 0 && g_fr_idx_top == 1 && g_fr_qd == NTR - 1);
	CHECK(nvme_pcie_qpair(qp)->stat->queued_requests == 1);
	pump(qp, NTR + 1);	/* the resubmitted one */
	CHECK(submit_io(qp, NTR, K_READ) == 0);
	pump(qp, NTR + 2);
	check_idle(qp);
	finish(qp, 1);

	/* review m3: the same on the COLD path. At full credits the first callbacks are (a) a retried success (cold:
	 * cdw1 retries 1; deliver() -> nvme_iau_req_done()) and (b) a final DNR error (the PARKED record: RELEASE,
	 * then the callback through nvme_iau_req_done()): the index and the credit are back before each */
	qp = make_qpair(2, true);
	mt_set_lat(1000000);		/* everything else stays at the SSD */
	mt_plan(3000, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);	/* retried */
	mt_set_lat_id(3000, 1);
	mt_plan(3001, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_LBA_OUT_OF_RANGE, true);		/* final */
	mt_set_lat_id(3001, 40);
	for (i = 0; i < NTR; i++) {
		CHECK(submit_io(qp, 3000 + i, K_READ) == 0);
	}
	CHECK(qp->queue_depth == NTR && IQ(qp)->idx_top == 0);
	g_cold_n = 0;
	g_cb_hook = hook_cold_full;
	for (i = 0; i < 200000 && g_cold_n < 2; i++) {
		step();
		host_poll(qp, 0);
	}
	g_cb_hook = NULL;
	CHECK(g_cold_n == 2 && g_cold_bad == 0);
	CHECK(g_io[3000].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[3000].cpl) && g_io[3000].retries_cb == 1);
	CHECK(g_io[3001].ncb == 1 && g_io[3001].cpl.status.sc == SPDK_NVME_SC_LBA_OUT_OF_RANGE);
	CHECK(g_io[3000 + NTR].submitted && g_io[3001 + NTR].submitted && qp->queue_depth == NTR);
	g_hq = qp;
	hfree(qp);		/* the rest end at the detach (ABORTED_SQ_DELETION) */
	for (i = 0; i < NTR; i++) {
		CHECK(g_io[3002 + i].ncb == 1);
	}
	CHECK(g_md_live_allocs == g_allocs_base);
}

static void
case_index_reuse(void)
{
	struct spdk_nvme_qpair *qp;
	uint32_t i;

	setup(NULL, false);
	qp = make_qpair(1, false);
	mt_set_lat(3);
	for (i = 0; i < 3000; i += 37) {
		mt_set_lat_id(i, 1 + i % 7);	/* out-of-order completions */
	}
	run_reads(qp, 0, 3000, NTR - 5, K_READ);
	check_idle(qp);
	CHECK(qp->num_outstanding_reqs == 0);
	finish(qp, 1);
}

/* case 5: DNR=1 */
static void
case_error_dnr(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint32_t id;

	setup(NULL, false);
	qp = make_qpair(1, true);
	iq = IQ(qp);
	mt_plan(0, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_INVALID_FIELD, true);
	mt_plan(1, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_INVALID_FIELD, true);
	CHECK(submit_io(qp, 0, K_READ) == 0);
	CHECK(submit_io(qp, 1, K_RAW) == 0);
	CHECK(iq->st.sub_req == 1 && iq->st.sub_raw == 1 && iq->ring->d_written == 3);	/* RAW: two slots */
	pump(qp, 2);
	for (id = 0; id < 2; id++) {
		struct io_ctx *c = &g_io[id];

		CHECK(c->ncb == 1 && c->cpl.status.sc == SPDK_NVME_SC_INVALID_FIELD && c->cpl.status.dnr == 1);
		/* RELEASE(tag) is in D before the callback runs (D8) */
		CHECK(c->dkind_cb == IAU_TILE_K_RELEASE && c->dd2_cb == c->cpl.cid);
		CHECK(c->retries_cb == 0 && mt_seen(id)->n == 1);
	}
	CHECK(dcount(iq, 0, iq->ring->d_written, IAU_TILE_K_RELEASE, 0xFFFF) == 2);
	CHECK(dcount(iq, 0, iq->ring->d_written, IAU_TILE_K_REISSUE, 0xFFFF) == 0);
	CHECK(g_print_cmd == 2 && g_print_cpl == 2);	/* the policy printed each error once */
	CHECK(iq->st.err == 2 && iq->st.releases == 2);
	for (id = 0; id < 50; id++) {	/* let the engine fetch the RELEASEs */
		step();
		host_poll(qp, 0);
	}
	CHECK(mt_mstat(1, "releases") == 2 && mt_mstat(1, "rec_err_parked") == 2);
	check_idle(qp);
	finish(qp, 1);
}

/* case 6: DNR=0 */
static void
case_error_retry(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	struct io_ctx *c;
	const struct mt_seen *s;
	uint64_t w2[4], w3[4];
	uint32_t i;
	uint16_t tag;

	setup(NULL, false);
	qp = make_qpair(1, true);
	iq = IQ(qp);
	mt_set_lat(20);
	mt_plan(0, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(submit_io(qp, 0, K_READ) == 0);
	for (i = 0; iq->n_pend == 0; i++) {
		CHECK(i < 1000);
		step();
		host_poll(qp, 0);
	}
	/* the PARKED record was taken: REISSUE(tag) written, a pending entry, no callback */
	c = &g_io[0];
	CHECK(c->ncb == 0 && iq->n_pend == 1 && iq->pend[0].w1 == (uintptr_t)c->req);
	tag = iq->pend[0].tag;
	CHECK(dcount(iq, 0, iq->ring->d_written, IAU_TILE_K_REISSUE, tag) == 1);
	CHECK(dcount(iq, 0, iq->ring->d_written, IAU_TILE_K_RELEASE, 0xFFFF) == 0);
	CHECK(c->req->retries == 1 && qp->queue_depth == 1);
	pump(qp, 1);
	CHECK(c->ncb == 1 && !spdk_nvme_cpl_is_error(&c->cpl) && c->retries_cb == 1 && c->cpl.cid == tag);
	CHECK(iq->n_pend == 0);
	/* the records: PARKED (retries 0), then the success with retries 1 (cold: cdw1 != 0) */
	CHECK(rrecs(iq, (uintptr_t)c->req, w2, w3, 4) == 2);
	CHECK((w2[0] & IAU_TILE_W2_PARKED) != 0 && iau_tile_w2_retries(w2[0]) == 0);
	CHECK(iau_tile_w2_retries(w2[1]) == 1 && iau_tile_w2_kind(w2[1]) == IAU_TILE_R_CPL && iau_tile_w3_status(w3[1]) == 0);
	CHECK(!iau_tile_rec_fast(w2[1], w3[1], iau_tile_w3_phase(w3[1])));
	/* the SSD saw the same SQE twice, with the same cid */
	s = mt_seen(0);
	CHECK(s->n == 2 && s->cid[0] == s->cid[1] && s->cid[0] == tag && memcmp(s->sqe[0], s->sqe[1], 64) == 0);
	CHECK(iq->st.retries == 1 && iq->st.reissues == 1);
	CHECK(g_print_cmd == 1 && g_print_cpl == 1);	/* a retried error prints, as stock (complete_tracker) */
	CHECK(mt_mstat(1, "reissues") == 1);

	/* RAW: RELEASE, then a new RAW from req->cmd (req->retries 1); one callback */
	mt_plan(1, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(submit_io(qp, 1, K_RAW) == 0);
	pump(qp, 2);
	c = &g_io[1];
	CHECK(c->ncb == 1 && !spdk_nvme_cpl_is_error(&c->cpl) && c->retries_cb == 1);
	s = mt_seen(1);
	CHECK(s->n == 2 && s->cid[0] != s->cid[1]);
	{
		uint8_t a[64], b[64];

		memcpy(a, s->sqe[0], 64);
		memcpy(b, s->sqe[1], 64);
		memset(a + 2, 0, 2);	/* cid */
		memset(b + 2, 0, 2);
		CHECK(memcmp(a, b, 64) == 0);
	}
	CHECK(dcount(iq, 0, iq->ring->d_written, IAU_TILE_K_RELEASE, s->cid[0]) == 1);
	CHECK(dcount(iq, 0, iq->ring->d_written, IAU_TILE_K_RAW, 0xFFFF) == 2);
	CHECK(iq->st.sub_raw == 2 && iq->n_pend == 0);
	for (i = 0; i < 50; i++) {
		step();
		host_poll(qp, 0);
	}
	CHECK(mt_mstat(1, "releases") == 1 && mt_mstat(1, "raw_fetched") == 2);
	check_idle(qp);
	finish(qp, 1);
}

static void
case_retries_exhausted(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	struct io_ctx *c = &g_io[0];

	setup(NULL, false);
	qp = make_qpair(1, true);
	iq = IQ(qp);
	mt_plan(0, 5, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(submit_io(qp, 0, K_READ) == 0);
	pump(qp, 1);
	CHECK(c->ncb == 1 && c->cpl.status.sc == SPDK_NVME_SC_NAMESPACE_NOT_READY && c->retries_cb == 4);
	CHECK(c->dkind_cb == IAU_TILE_K_RELEASE && c->dd2_cb == c->cpl.cid);
	CHECK(mt_seen(0)->n == 5 && iq->n_pend == 0);
	CHECK(dcount(iq, 0, iq->ring->d_written, IAU_TILE_K_REISSUE, 0xFFFF) == 4);
	CHECK(dcount(iq, 0, iq->ring->d_written, IAU_TILE_K_RELEASE, 0xFFFF) == 1);
	CHECK(g_print_cmd == 5 && g_print_cpl == 5);
	/* R60: a RAW's retries run out the same way (req->retries counts them; RELEASE + a new RAW each, then RELEASE
	 * and the error, once) */
	c = &g_io[1];
	mt_plan(1, 5, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(submit_io(qp, 1, K_RAW) == 0);
	pump(qp, 2);
	CHECK(c->ncb == 1 && c->cpl.status.sc == SPDK_NVME_SC_NAMESPACE_NOT_READY && c->retries_cb == 4);
	CHECK(c->dkind_cb == IAU_TILE_K_RELEASE && c->dd2_cb == c->cpl.cid && mt_seen(1)->n == 5);
	CHECK(dcount(iq, 0, iq->ring->d_written, IAU_TILE_K_RAW, 0xFFFF) == 5);
	CHECK(dcount(iq, 0, iq->ring->d_written, IAU_TILE_K_RELEASE, 0xFFFF) == 1 + 5);
	CHECK(g_print_cmd == 10 && g_print_cpl == 10 && iq->n_pend == 0);
	check_idle(qp);
	finish(qp, 1);
}

static void
case_print_disabled(void)
{
	struct spdk_nvme_qpair *qp;

	setup(NULL, false);
	g_pc->ctrlr.opts.disable_error_logging = true;
	qp = make_qpair(1, true);
	mt_plan(0, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_INVALID_FIELD, true);
	mt_plan(1, 2, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(submit_io(qp, 0, K_READ) == 0);
	CHECK(submit_io(qp, 1, K_READ) == 0);
	pump(qp, 2);
	CHECK(spdk_nvme_cpl_is_error(&g_io[0].cpl) && !spdk_nvme_cpl_is_error(&g_io[1].cpl));
	CHECK(g_print_cmd == 0 && g_print_cpl == 0);
	check_idle(qp);
	finish(qp, 1);
}

static void
case_maxc1(void)
{
	struct spdk_nvme_qpair *qp;
	uint32_t i, before;
	int32_t rc;

	setup(NULL, false);
	qp = make_qpair(1, false);
	for (i = 0; i < 32; i++) {
		CHECK(submit_io(qp, i, K_READ) == 0);
	}
	for (i = 0; i < 20; i++) {
		step();	/* all 32 completed at the engine: 32 records waiting */
	}
	for (i = 0; g_cb_total < 32; i++) {
		CHECK(i < 64);
		before = g_cb_total;
		rc = host_poll(qp, 1);
		CHECK(rc == 1 && g_cb_total == before + 1);
	}
	CHECK(i == 32);
	check_idle(qp);
	finish(qp, 1);
}

static void
case_ring_wrap(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint32_t n;

	setup(NULL, false);
	qp = make_qpair(1, false);
	iq = IQ(qp);
	n = 3 * iq->ring->r_entries + 77;
	run_reads(qp, 0, n, NTR, K_READ);
	CHECK(iq->ring->r_seq == n && iq->ring->d_written == n);
	CHECK(iq->ring->r_seq / iq->ring->r_entries >= 3);
	CHECK(iq->ring->r_phase == (uint8_t)(1u ^ ((n / iq->ring->r_entries) & 1u)));
	CHECK(iq->g->stray == 0);
	check_idle(qp);
	finish(qp, 1);
}

static uint32_t g_abort_cbs, g_abort_cdw0;
static void
abort_ctx_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	g_abort_cbs++;
	g_abort_cdw0 = cpl->cdw0;
	ev(EV_ABORTCB, 0, 0);
}

static struct spdk_nvme_qpair *g_qa, *g_qb;
static uint32_t g_freed_other, g_qa_deferred;
static void
hook_free_other(struct io_ctx *c)
{
	if (c->qp == g_qa && g_freed_other == 0) {
		g_freed_other = 1;
		hfree_api(g_qb);		/* another qpair: freed now */
		hfree_api(g_qa);		/* itself, in its completion context: deferred */
		g_qa_deferred = g_qa->delete_after_completion_context;
	}
}

/* 11c's admin-done hook: once the target ran qid 11's Delete I/O SQ (detach, final fetch, CLOSED), an abort_ext on the
 * still FLUSHING route writes an ABORT_COOKIE after the final fetch */
static struct spdk_nvme_qpair *g_11c_qp;
static int g_11c_rc = -1;
static void
hook_11c(uint8_t opc, uint16_t qid)
{
	if (opc == SPDK_NVME_OPC_DELETE_IO_SQ && qid == 11) {
		CHECK(IQ(g_11c_qp)->state == NVME_IAU_RT_FLUSHING && !mt_bound(11));
		g_11c_rc = nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, g_11c_qp, (void *)0x11c, abort_ctx_cb, NULL);
		CHECK(IQ(g_11c_qp)->ctrl_inflight == 1);
	}
}

static void
case_delete_inflight(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	struct nvme_iau_abort_ctx *a;
	struct iau_tile_gcb *gk;
	struct io_ctx *c;
	uint64_t w0;
	uint32_t i, j, ok = 0, sqdel = 0;
	int dsq, dsqd, dcq, acb;
	long kept;

	setup(NULL, false);
	qp = make_qpair(1, false);
	iq = IQ(qp);
	a = calloc(1, sizeof(*a));	/* an abort waiting in software (P4.10 fills abort_q) */
	CHECK(a != NULL);
	a->cb_fn = abort_ctx_cb;
	TAILQ_INSERT_TAIL(&iq->abort_q, a, link);
	mt_set_lat(100);
	for (i = 0; i < 4; i++) {
		mt_set_lat_id(i, 1);
	}
	for (i = 0; i < 64; i++) {
		CHECK(submit_io(qp, i, K_READ) == 0);	/* rung at once (delay_cmd_submit 0) */
	}
	mt_engine_step(g_md_now / 1000);	/* the engine issues all 64 */
	mt_ssd_step();			/* the SSD takes them */
	mt_ssd_step();			/* and posts 0-3; no engine poll after this */
	CHECK(mt_mstat(1, "cqes_consumed") == 0);
	w0 = iq->ring->d_written;
	hdisconnect(qp);	/* FLUSH, once */
	CHECK(iq->ring->d_written == w0 + 1 && dkind(iq, w0) == IAU_TILE_K_FLUSH && iq->flushed == 1);
	CHECK(iau_tile_d0_gen(dword(iq, w0, 0)) == iq->gen && iau_tile_d0_route(dword(iq, w0, 0)) == iq->route);
	hdisconnect(qp);
	CHECK(iq->ring->d_written == w0 + 1);
	nvme_qpair_set_state(qp, NVME_QPAIR_DESTROYING);
	g_ops.ctrlr_delete_io_qpair(&g_pc->ctrlr, qp);
	/* Delete SQ, its completion, the drain, abort_q, then Delete CQ (hook_admin checked the state there) */
	CHECK(g_dcq_checked == 1);
	for (i = 0; i < 64; i++) {
		CHECK(g_io[i].ncb == 1);
		if (!spdk_nvme_cpl_is_error(&g_io[i].cpl)) {
			CHECK(i < 4);	/* posted before the detach: normal (the detach drains the SSD CQ) */
			ok++;
		} else {
			CHECK(g_io[i].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION && g_io[i].cpl.status.dnr == 1);
			sqdel++;
		}
	}
	CHECK(ok == 4 && sqdel == 60);
	CHECK(g_abort_cbs == 1 && (g_abort_cdw0 & 1u) == 1);
	dsq = ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_SQ, 1);
	dsqd = ev_find(EV_DONE, SPDK_NVME_OPC_DELETE_IO_SQ, 1);
	dcq = ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 1);
	acb = ev_find(EV_ABORTCB, 0, 0);
	CHECK(dsq >= 0 && dsqd > dsq && acb > dsqd && dcq == acb + 1);
	for (i = 0; i < g_nev; i++) {
		if (g_ev[i].kind == EV_CB) {
			CHECK((int)i > dsqd && (int)i < acb);	/* every IO ends in the drain, before abort_q */
		}
	}
	CHECK(mt_mstat(1, "dropped_busy") == 60 && mt_mstat(1, "rec_cpl") == 4 && mt_mstat(1, "rec_detached") == 1);
	CHECK(mt_dropped() == 60 && mt_rings() == 0);
	CHECK(stderr_lines("IAU_TILE_STATS", "qid=1 ", " detached=1 ", " lost=0 ", " pend_left=0", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_GROUP_END", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);
	CHECK(g_md_live_allocs == g_allocs_base);

	/* 11b: a descriptor the engine never fetched before the detach: the private-ring rule (P4.5 fix A), the
	 * target's final fetch answers it with an orphan record before R_DETACHED, so the drain ends, Delete I/O CQ is
	 * sent and nothing is kept; the IO ends once with ABORTED_SQ_DELETION (tag NONE, dnr), no SSD command. 70 of
	 * them: more than one poll budget (64), all fetched by the one final fetch */
	CHECK(g_print_cmd == 60 && g_print_cpl == 60);	/* every ABORTED delivery printed, as stock's aborts (R36) */
	qp = make_qpair(2, true);	/* delay_cmd_submit: rung only by the FLUSH's doorbell */
	for (i = 0; i < 70; i++) {
		CHECK(submit_io(qp, 1400 + i, K_READ) == 0);
	}
	g_hq = qp;
	hfree(qp);
	for (i = 0; i < 70; i++) {
		c = &g_io[1400 + i];
		CHECK(c->ncb == 1 && c->cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
		CHECK(c->cpl.status.dnr == 1 && c->cpl.cid == IAU_TILE_TAG_NONE && mt_seen(1400 + i)->n == 0);
	}
	CHECK(mt_rstat(2, "orphan_io") == 70);
	CHECK(ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 2) >= 0 && g_dcq_checked == 2);
	CHECK(!mt_cq_exists(2) && !mt_sq_exists(2));
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);
	CHECK(stderr_lines("IAU_TILE_STATS", "qid=2 ", " lost=0 ", NULL) == 1);
	CHECK(g_md_live_allocs == g_allocs_base);

	/* 11b': the engine dropped (emit=false, its mapping gone): no record ever comes, the drain times out at the
	 * bound (R56: a test-only short bound, 2000 us of model time) -> IAU_TILE_LOST, no Delete I/O CQ, the request
	 * ends on the host, the ring memory is kept */
	qp = make_qpair(3, false);
	CHECK(submit_io(qp, 110, K_READ) == 0);
	mt_engine_step(g_md_now / 1000);
	mt_vanish(3);
	g_nvme_iau_drain_us = 2000;
	g_hq = qp;
	w0 = g_md_now;
	gk = IQ(qp)->g->gcb;	/* kept (LOST): readable after the delete */
	CHECK(gk->member[0].valid == IAU_TILE_MEMBER_VALID);
	hfree(qp);
	CHECK(gk->member[0].valid == 0);	/* m3: member_leave clears it */
	CHECK(g_md_now - w0 >= 2000ull * 1000 && g_md_now - w0 <= 2000ull * 1000 + 20000);	/* the bound, not 1 s */
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	CHECK(g_io[110].ncb == 1 && g_io[110].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	CHECK(ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 3) < 0);
	/* P4.10a (P4.9 review M2): n counts the commands that get no callback (request-free IO, DV19); the request ended
	 * on the host above, so n = 0; the route itself is LOST (the line is printed: a check_l FAIL) */
	CHECK(stderr_lines("IAU_TILE_LOST qid=3 n=0 reason=drain", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_STATS", "qid=3 ", " lost=0 ", NULL) == 1);
	kept = g_md_live_allocs - g_allocs_base;
	CHECK(kept == 5);	/* GCB, D, R, the echo slab and (P4.10c) the ctx region of the LOST route */

	/* 11c (P4.10a, R04): a control outstanding at a private ring's CLOSED R_DETACHED, its descriptor written after the
	 * detach-time d_tail (an abort_ext once the target's Delete I/O SQ ran: the final fetch is over), so never fetched
	 * and never acked: the CLOSED walk acks it (0 marked), its control credit returns, the abort's callback runs once
	 * with cdw0 bit0 = 1; the route drains: no LOST, Delete I/O CQ sent */
	qp = make_qpair(11, false);
	g_11c_qp = qp;
	g_admin_done_hook = hook_11c;
	g_hq = qp;
	hfree(qp);
	g_admin_done_hook = NULL;
	CHECK(g_11c_rc == 0 && g_abort_cbs == 2 && (g_abort_cdw0 & 1u) == 1);
	CHECK(ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 11) >= 0 && g_dcq_checked == 3);
	CHECK(mt_mstat(11, "aborts") == 0);	/* the engine never fetched it */
	CHECK(stderr_lines("IAU_TILE_STATS", "qid=11 ", " ctrl=1 ", " lost=0 ", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 1);
	CHECK(g_md_live_allocs - g_allocs_base == kept);

	/* 11d: a delete without a disconnect first (the transport op alone) still FLUSHes before Delete I/O SQ
	 * (hook_admin), then drains as above */
	qp = make_qpair(4, true);
	for (i = 0; i < 8; i++) {
		CHECK(submit_io(qp, 200 + i, K_READ) == 0);
	}
	host_poll(qp, 0);	/* rung */
	mt_step(g_md_now / 1000);
	CHECK(IQ(qp)->flushed == 0);
	g_hq = qp;
	nvme_qpair_set_state(qp, NVME_QPAIR_DESTROYING);
	i = g_dsq_checked;
	g_ops.ctrlr_delete_io_qpair(&g_pc->ctrlr, qp);
	CHECK(g_dsq_checked == i + 1 && g_dcq_checked == 4);
	for (i = 0; i < 8; i++) {
		CHECK(g_io[200 + i].ncb == 1);
	}
	CHECK(g_md_live_allocs - g_allocs_base == kept);

	/* 11e: a removed controller (A5): qpair_abort_reqs ends the in-flight requests (no FLUSH, no drain), the
	 * delete sends no admin command; nothing is kept (no device any more) */
	qp = make_qpair(5, false);
	for (i = 0; i < 6; i++) {
		CHECK(submit_io(qp, 300 + i, K_READ) == 0);
	}
	mt_engine_step(g_md_now / 1000);	/* issued to the SSD */
	j = IQ(qp)->ring->d_written;
	a = calloc(1, sizeof(*a));	/* an abort waiting in software: a removed device never acks it (I2) */
	CHECK(a != NULL);
	a->cb_fn = abort_ctx_cb;
	TAILQ_INSERT_TAIL(&IQ(qp)->abort_q, a, link);
	g_watch_free = a;
	g_watch_freed = 0;
	mt_vanish(5);		/* the device is gone before the host notices */
	g_pc->ctrlr.is_removed = true;
	g_ops.qpair_abort_reqs(qp, 1);
	CHECK(g_abort_cbs == 3 && (g_abort_cdw0 & 1u) == 1 && g_watch_freed == 1 && TAILQ_EMPTY(&IQ(qp)->abort_q));
	for (i = 0; i < 6; i++) {
		CHECK(g_io[300 + i].ncb == 1 && g_io[300 + i].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
		CHECK(g_io[300 + i].cpl.status.dnr == 1);
	}
	CHECK(qp->queue_depth == 0 && IQ(qp)->ring->d_written == j);	/* no FLUSH */
	i = admin_subs();
	g_hq = qp;
	hfree(qp);
	CHECK(admin_subs() == i);	/* no admin command */
	CHECK(g_abort_cbs == 3);
	CHECK(stderr_lines("IAU_TILE_STATS", "qid=5 ", " lost=0 ", NULL) == 1);
	/* the delete of a removed controller completes abort_q too (its own path, I2) */
	qp = make_qpair(12, false);
	a = calloc(1, sizeof(*a));
	CHECK(a != NULL);
	a->cb_fn = abort_ctx_cb;
	TAILQ_INSERT_TAIL(&IQ(qp)->abort_q, a, link);
	g_watch_free = a;
	g_watch_freed = 0;
	mt_vanish(12);
	g_pc->ctrlr.is_removed = true;
	g_hq = qp;
	hfree(qp);
	CHECK(g_abort_cbs == 4 && (g_abort_cdw0 & 1u) == 1 && g_watch_freed == 1);
	CHECK(g_md_live_allocs - g_allocs_base == kept);
	g_pc->ctrlr.is_removed = false;

	/* 11f: a delete while the controller is being reset (prepare_for_reset): no admin command. P4.10a (P4.9 review
	 * I1): after the reset's disable (is_disconnecting clear: CSTS.RDY = 0 seen) the target's records are in R, so
	 * the delete drains them: each IO ends once through its record (ABORTED_SQ_DELETION, the SSD never completed
	 * them), nothing is lost, the closed ring is freed */
	qp = make_qpair(6, false);
	for (i = 0; i < 3; i++) {
		CHECK(submit_io(qp, 400 + i, K_READ) == 0);
	}
	mt_set_lat(1000000);		/* they stay at the SSD */
	mt_engine_step(g_md_now / 1000);
	mt_ssd_step();
	a = calloc(1, sizeof(*a));
	CHECK(a != NULL);
	a->cb_fn = abort_ctx_cb;
	TAILQ_INSERT_TAIL(&IQ(qp)->abort_q, a, link);
	g_watch_free = a;
	g_watch_freed = 0;
	g_pc->ctrlr.prepare_for_reset = true;	/* nvme_ctrlr_disconnect() */
	g_pc->ctrlr.is_disconnecting = true;
	mt_disable();				/* CC.EN = 0 at the target: detach with records */
	g_pc->ctrlr.is_disconnecting = false;	/* nvme_ctrlr_disconnect_done(): CSTS.RDY = 0 seen */
	i = admin_subs();
	g_hq = qp;
	hfree(qp);
	CHECK(admin_subs() == i);
	CHECK(g_abort_cbs == 5 && (g_abort_cdw0 & 1u) == 1 && g_watch_freed == 1);
	for (i = 0; i < 3; i++) {
		CHECK(g_io[400 + i].ncb == 1 && g_io[400 + i].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
		CHECK(g_io[400 + i].cpl.cid != IAU_TILE_TAG_NONE);	/* the engine's record of its busy slot */
	}
	CHECK(stderr_lines("IAU_TILE_LOST qid=6", NULL) == 0);
	CHECK(stderr_lines("IAU_TILE_STATS", "qid=6 ", " detached=1 ", " lost=0 ", NULL) == 1);
	CHECK(g_md_live_allocs - g_allocs_base == kept);
	/* 11f': the same delete BEFORE the disable (P4.10d, DV19 case 3 fixed): the reset just began (is_disconnecting, the
	 * admin queue DISCONNECTING); the delete runs the disable itself (the admin queue's polls under the controller
	 * lock it holds: CC.EN = 0 on this thread, then CSTS.RDY = 0), then drains: each request ends once through its
	 * record, nothing is lost, no admin command, the memory freed; the resetting context's own admin poll then sees
	 * -ENXIO (nvme_ctrlr_disconnect_done()) */
	qp = make_qpair(6, false);
	for (i = 0; i < 3; i++) {
		CHECK(submit_io(qp, 410 + i, K_READ) == 0);
	}
	mt_engine_step(g_md_now / 1000);
	mt_ssd_step();
	reset_begin(g_pc, 3, 0);
	i = admin_subs();
	g_hq = qp;
	hfree(qp);
	CHECK(admin_subs() == i);
	CHECK(g_dis[0].en0 && pthread_equal(g_dis[0].by, pthread_self()) && g_dis[0].polls == 4);
	CHECK(nvme_qpair_get_state(g_pc->ctrlr.adminq) == NVME_QPAIR_DISCONNECTED && g_pc->ctrlr.is_disconnecting);
	for (i = 0; i < 3; i++) {
		CHECK(g_io[410 + i].ncb == 1 && g_io[410 + i].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
		CHECK(g_io[410 + i].cpl.cid != IAU_TILE_TAG_NONE);	/* the engine's record of its busy slot */
	}
	CHECK(stderr_lines("IAU_TILE_LOST qid=6", NULL) == 0);
	CHECK(stderr_lines("IAU_TILE_RESET_DISABLE qid=6 done=1 polls=4", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_STATS", "qid=6 ", " detached=1 ", " lost=0 ", NULL) == 2);
	reset_disable_wait(g_pc);
	CHECK(!g_pc->ctrlr.is_disconnecting && g_dis[0].polls == 4);
	reset_reconnect(g_pc);
	g_pc->ctrlr.is_resetting = false;
	CHECK(g_md_live_allocs - g_allocs_base == kept);
	mt_set_lat(100);

	/* 11g (R54): inside qpair A's delete drain, a callback frees qpair B (another qpair, not in a completion
	 * context: deleted at once, its own drain nested in A's callback) and asks to free A itself (deferred:
	 * delete_after_completion_context, A being deleted already); every IO of both ends once */
	g_qa = make_qpair(8, false);
	g_qb = make_qpair(9, false);
	for (i = 0; i < 4; i++) {
		CHECK(submit_io(g_qa, 500 + i, K_READ) == 0);
		CHECK(submit_io(g_qb, 510 + i, K_READ) == 0);
	}
	mt_engine_step(g_md_now / 1000);
	g_cb_hook = hook_free_other;
	g_hq = g_qa;
	hfree(g_qa);
	g_cb_hook = NULL;
	CHECK(g_freed_other == 1 && g_qa_deferred == 1);
	for (i = 0; i < 4; i++) {
		CHECK(g_io[500 + i].ncb == 1 && g_io[510 + i].ncb == 1);
	}
	CHECK(!mt_sq_exists(8) && !mt_sq_exists(9) && g_md_live_allocs - g_allocs_base == kept);

	/* 11h (R58b): a failed Delete I/O SQ: the target never detaches, no R_DETACHED comes, the drain ends at the
	 * bound -> LOST, no Delete I/O CQ, the request ends on the host, the ring memory is kept */
	qp = make_qpair(10, false);
	CHECK(submit_io(qp, 600, K_READ) == 0);
	mt_set_lat(1000000);			/* it stays at the SSD */
	mt_engine_step(g_md_now / 1000);
	mt_ssd_step();
	mt_fail_next_delete_sq();
	g_nvme_iau_drain_us = 2000;
	g_hq = qp;
	hfree(qp);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	mt_vanish(10);		/* the model target lets go of the memory the host freed (the LOST hazard, m4) */
	CHECK(g_io[600].ncb == 1 && g_io[600].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	CHECK(ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 10) < 0);
	CHECK(stderr_lines("IAU_TILE_LOST qid=10 n=0 reason=drain", NULL) == 1);	/* M2: the request ended */
	CHECK(g_md_live_allocs - g_allocs_base == kept + 5);	/* GCB, D, R, echo, ctx (P4.10c) */
	kept += 5;

	/* 11i (R58b): a failed Delete I/O SQ on a route already GONE (its CLOSED R_DETACHED consumed by a normal
	 * poll after the target's disable). The rule: Delete I/O CQ is sent only after a SUCCESSFUL Delete I/O SQ,
	 * so none is sent here; the route is drained (GONE, nothing in flight), so it is not LOST, and its memory
	 * is freed (its ring left the engine at that R_DETACHED) */
	qp = make_qpair(13, false);
	mt_set_lat(3);		/* 11h left a 1 s latency */
	run_reads(qp, 700, 8, 4, K_READ);
	mt_disable();
	CHECK(host_poll(qp, 0) == 0 && IQ(qp)->state == NVME_IAU_RT_GONE);
	mt_fail_next_delete_sq();
	g_hq = qp;
	hfree(qp);
	CHECK(ev_find(EV_DONE, SPDK_NVME_OPC_DELETE_IO_SQ, 13) >= 0 && ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 13) < 0);
	CHECK(stderr_lines("IAU_TILE_LOST qid=13", NULL) == 0);
	CHECK(stderr_lines("IAU_TILE_STATS", "qid=13 ", " lost=0 ", " pend_left=0", NULL) == 1);
	CHECK(g_md_live_allocs - g_allocs_base == kept);
	check_no_ssd_db();
}

static uint32_t
cfg_rc(const char *k1, const char *v1, const char *k2, const char *v2)
{
	char err[256];
	int rc;

	unsetenv("SPDK_IAU_TILE");
	unsetenv("SPDK_IAU_S2");
	unsetenv("SPDK_IAU_DESC_STRIDE");
	unsetenv("SPDK_UNCORE_MODE_E");
	unsetenv("SPDK_IAU_GROUP");
	unsetenv("SPDK_IAU_RINGS");
	unsetenv("SPDK_IAU_RING_ENTRIES");
	unsetenv("SPDK_IAU_DB_BATCH");
	unsetenv("SPDK_IAU_FAST");
	unsetenv("SPDK_IAU2_RESET");
	if (k1 != NULL) {
		setenv(k1, v1, 1);
	}
	if (k2 != NULL) {
		setenv(k2, v2, 1);
	}
	err[0] = '\0';
	rc = nvme_iau_cfg_load(err, sizeof(err));
	CHECK(rc == 0 || err[0] != '\0');
	return rc == 0 ? 0 : 1;
}

static void
refuse_one(uint16_t qid, uint32_t qsize)
{
	long before = g_md_live_allocs;
	int n = stderr_lines("IAU_TILE_REFUSED", NULL);

	CHECK(hcreate(qid, qsize, NREQ, true) == NULL);
	CHECK(stderr_lines("IAU_TILE_REFUSED", NULL) == n + 1);
	CHECK(g_md_live_allocs == before);
}

/* a control descriptor written as the host's ctrl() does, with a chosen member gen */
static void
inject_ctrl(struct nvme_iau_qpair *iq, uint8_t kind, uint8_t gen)
{
	struct nvme_iau_ring *r = iq->ring;
	uint64_t *sl = (uint64_t *)(r->d + (size_t)r->d_tail * r->stride);

	memset(sl, 0, r->stride);
	sl[iau_tile_word(r->stride, 0)] = iau_tile_d0_ctrl(kind, iq->route, gen);
	r->d_tail = r->d_tail + 1 == r->d_entries ? 0 : r->d_tail + 1;
	r->d_written++;
	__atomic_store_n(r->db, r->d_tail, __ATOMIC_RELEASE);
	r->d_rung = r->d_tail;
}

static int g_pr_rc;
static void
hook_pend_resubmit(struct io_ctx *c)
{
	if (c - g_io == 1210) {
		g_pr_rc = submit_io(c->qp, 1211, K_READ);
	}
}

static uint32_t g_resub_ok, g_resub_enxio;
static void
hook_resubmit(struct io_ctx *c)
{
	uint32_t id = (uint32_t)(c - g_io);
	int rc;

	if (id >= 1000 && id < 1008) {
		rc = submit_io(c->qp, id + 100, K_READ);	/* the route still looks ACTIVE */
		g_resub_ok += rc == 0;
	} else if (id >= 1100 && id < 1108) {
		rc = submit_io(c->qp, id + 100, K_READ);	/* after R_DETACHED: refused */
		g_resub_enxio += rc == -ENXIO;
	}
}

static void
case_refusals_and_guard(void)
{
	struct spdk_nvme_transport_ops t;
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	struct nvme_iau_abort_ctx *a;
	uint32_t i, j, pre;
	uint8_t gen0;
	int rc;

	/* the configuration rules (A6 / D1 / D2) */
	CHECK(cfg_rc(NULL, NULL, NULL, NULL) == 0 && g_nvme_iau_cfg.tile == 0);
	memset(&t, 0, sizeof(t));
	t.qpair_submit_request = nvme_pcie_qpair_submit_request;
	{
		struct spdk_nvme_transport_ops u = t;

		nvme_iau_select_ops(&u);	/* no SPDK_IAU_*: the table stays byte for byte */
		CHECK(memcmp(&u, &t, sizeof(t)) == 0);
	}
	CHECK(cfg_rc("SPDK_IAU_TILE", "1", NULL, NULL) == 0 && g_nvme_iau_cfg.tile == 1 && g_nvme_iau_cfg.stride == 64);
	CHECK(g_nvme_iau_cfg.ring_entries == NVME_IAU_RING_ENTRIES_DEFAULT && g_nvme_iau_cfg.rings == 1);
	CHECK(cfg_rc("SPDK_IAU_TILE", "1", "SPDK_IAU_DESC_STRIDE", "48") == 0 && g_nvme_iau_cfg.stride == 48);
	CHECK(cfg_rc("SPDK_IAU_TILE", "1", "SPDK_IAU_DESC_STRIDE", "49") == 1);
	CHECK(cfg_rc("SPDK_IAU_TILE", "1", "SPDK_UNCORE_MODE_E", "1") == 1);	/* Mode E with tile */
	CHECK(cfg_rc("SPDK_IAU_TILE", "1", "SPDK_IAU_S2", "1") == 1);
	/* P4.8: group rings are accepted with tile, refused without it and with the 48 B stride */
	CHECK(cfg_rc("SPDK_IAU_TILE", "1", "SPDK_IAU_GROUP", "1") == 0 && g_nvme_iau_cfg.group == 1);
	CHECK(g_nvme_iau_cfg.rings == 1 && g_nvme_iau_cfg.ring_entries == NVME_IAU_RING_ENTRIES_DEFAULT);
	CHECK(cfg_rc("SPDK_IAU_GROUP", "1", NULL, NULL) == 1);
	/* P4.9: FAST is accepted with tile (fast = 1), refused without it; its stride and group rules: case 77 */
	CHECK(cfg_rc("SPDK_IAU_TILE", "1", "SPDK_IAU_FAST", "1") == 0 && g_nvme_iau_cfg.fast == 1);
	CHECK(cfg_rc("SPDK_IAU_FAST", "1", NULL, NULL) == 1);
	CHECK(cfg_rc("SPDK_IAU_TILE", "1", NULL, NULL) == 0 && g_nvme_iau_cfg.fast == 0);
	{
		char err[256];

		CHECK(cfg_rc("SPDK_IAU_TILE", "1", "SPDK_IAU_GROUP", "1") == 0 && g_nvme_iau_cfg.db_batch == 64);
		/* P4.8e: SPDK_IAU_DB_BATCH is a group-pass knob: refused without TILE + GROUP, 0..65535 */
		CHECK(cfg_rc("SPDK_IAU_TILE", "1", "SPDK_IAU_DB_BATCH", "8") == 1);
		CHECK(cfg_rc("SPDK_IAU_GROUP", "1", "SPDK_IAU_DB_BATCH", "8") == 1);
		CHECK(cfg_rc("SPDK_IAU_DB_BATCH", "8", NULL, NULL) == 1);
		CHECK(cfg_rc("SPDK_IAU_TILE", "1", NULL, NULL) == 0 && g_nvme_iau_cfg.db_batch == 0);	/* no group pass */
		/* fix round m3: 0 is a no-op anywhere (a private arm's env column of 0 runs), printed as db_batch=0 */
		CHECK(cfg_rc("SPDK_IAU_TILE", "1", "SPDK_IAU_DB_BATCH", "0") == 0 && g_nvme_iau_cfg.db_batch == 0);
		CHECK(cfg_rc("SPDK_IAU_GROUP", "1", "SPDK_IAU_DB_BATCH", "0") == 1);	/* GROUP without TILE, as before */
		CHECK(cfg_rc("SPDK_IAU_DB_BATCH", "0", NULL, NULL) == 0 && g_nvme_iau_cfg.tile == 0);
		CHECK(cfg_rc("SPDK_IAU_DB_BATCH", "", NULL, NULL) == 0);
		/* IAU2 Task 12c: SPDK_IAU2_RESET is giveup (the default, native SPDK's outcome) or retry */
		CHECK(cfg_rc(NULL, NULL, NULL, NULL) == 0 && g_nvme_iau_cfg.iau2_reset == 0);
		CHECK(cfg_rc("SPDK_IAU2_RESET", "retry", NULL, NULL) == 0 && g_nvme_iau_cfg.iau2_reset == 1);
		CHECK(cfg_rc("SPDK_IAU2_RESET", "giveup", NULL, NULL) == 0 && g_nvme_iau_cfg.iau2_reset == 0);
		CHECK(cfg_rc("SPDK_IAU2_RESET", "1", NULL, NULL) == 1);
		unsetenv("SPDK_IAU2_RESET");
		CHECK(cfg_rc("SPDK_IAU_TILE", "1", "SPDK_IAU_GROUP", "1") == 0);
		setenv("SPDK_IAU_DB_BATCH", "8", 1);
		CHECK(nvme_iau_cfg_load(err, sizeof(err)) == 0 && g_nvme_iau_cfg.db_batch == 8);
		setenv("SPDK_IAU_DB_BATCH", "0", 1);
		CHECK(nvme_iau_cfg_load(err, sizeof(err)) == 0 && g_nvme_iau_cfg.db_batch == 0);
		setenv("SPDK_IAU_DB_BATCH", "70000", 1);
		CHECK(nvme_iau_cfg_load(err, sizeof(err)) == -EINVAL && strstr(err, "SPDK_IAU_DB_BATCH") != NULL);
		unsetenv("SPDK_IAU_DB_BATCH");
		setenv("SPDK_IAU_DESC_STRIDE", "48", 1);
		CHECK(nvme_iau_cfg_load(err, sizeof(err)) == -EINVAL && strstr(err, "SPDK_IAU_GROUP=1") != NULL);
		unsetenv("SPDK_IAU_DESC_STRIDE");
		unsetenv("SPDK_IAU_GROUP");
	}
	{
		/* P14: Fix A / Fix C are 64 B submit levers (their own submit op): refused at stride 48; Fix B is not */
		static const char *const lev[] = { "SPDK_IAU_FIX_FWD", "SPDK_IAU_DESC_NT" };
		char err[256];

		for (i = 0; i < 2; i++) {
			setenv(lev[i], "1", 1);
			CHECK(cfg_rc("SPDK_IAU_TILE", "1", NULL, NULL) == 0);
			setenv("SPDK_IAU_DESC_STRIDE", "48", 1);
			CHECK(nvme_iau_cfg_load(err, sizeof(err)) == -EINVAL && strstr(err, lev[i]) != NULL &&
			      strstr(err, "SPDK_IAU_DESC_STRIDE=48") != NULL);
			unsetenv(lev[i]);
		}
		setenv("SPDK_IAU_CB_CACHE", "1", 1);
		CHECK(nvme_iau_cfg_load(err, sizeof(err)) == 0 && g_nvme_iau_cfg.stride == 48 && g_nvme_iau_cfg.cb_cache == 1);
		unsetenv("SPDK_IAU_CB_CACHE");
		unsetenv("SPDK_IAU_DESC_STRIDE");
	}
	CHECK(cfg_rc("SPDK_IAU_TILE", "1", "SPDK_IAU_RINGS", "5") == 1);
	CHECK(cfg_rc("SPDK_IAU_TILE", "1", "SPDK_IAU_RING_ENTRIES", "63") == 1);
	CHECK(cfg_rc("SPDK_IAU_TILE", "1", "SPDK_IAU_RING_ENTRIES", "12x") == 1);
	CHECK(cfg_rc("SPDK_IAU_TILE", "yes", NULL, NULL) == 0 && g_nvme_iau_cfg.tile == 0);	/* exactly "1" */
	/* P4.11: S2 is built (case 126 checks its table and its configuration rules) */
	CHECK(cfg_rc("SPDK_IAU_S2", "1", NULL, NULL) == 0 && g_nvme_iau_cfg.s2 == 1 && nvme_iau_s2_override_ops(&t) == 0);
	unsetenv("SPDK_IAU_S2");

	/* refusals at create */
	setup(NULL, false);
	g_pc->ctrlr.trid.trtype = SPDK_NVME_TRANSPORT_PCIE;	/* tile is vfio-user only (OLD_M30, I2, A5) */
	errno = 0;
	refuse_one(1, QS);
	CHECK(errno == ENOTSUP && stderr_lines("IAU_TILE_REFUSED qid=1: not a vfio-user controller", NULL) == 1);
	g_pc->ctrlr.trid.trtype = SPDK_NVME_TRANSPORT_VFIOUSER;
	g_pc->uncore_sq_desc_iova_reg = NULL;
	refuse_one(1, QS);
	g_pc->uncore_sq_desc_iova_reg = (volatile uint64_t *)g_iau_page;
	g_md_next_ns = 2;
	refuse_one(1, QS);
	g_md_next_ns = 0;
	g_pc->ctrlr.shadow_doorbell = g_shadow;
	refuse_one(1, QS);
	g_pc->ctrlr.shadow_doorbell = NULL;
	g_pc->ctrlr.page_size = 8192;
	refuse_one(1, QS);
	g_pc->ctrlr.page_size = 4096;
	refuse_one(64, QS);
	refuse_one(1, 4096);
	g_ns.flags |= SPDK_NVME_NS_EXTENDED_LBA_SUPPORTED;
	refuse_one(1, QS);
	g_ns.flags = 0;
	g_ns.sector_size = 520;
	refuse_one(1, QS);
	g_ns.sector_size = 512;

	/* B. the connect guard (A6): a reconnect on a live route is refused after its drain */
	qp = make_qpair(1, false);
	iq = IQ(qp);
	gen0 = iq->gen;
	run_reads(qp, 0, 100, 32, K_READ);
	mt_set_lat(5000);		/* 5 ms: in flight across the guard's start, done within its 1 s drain */
	for (i = 100; i < 110; i++) {
		CHECK(submit_io(qp, i, K_READ) == 0);
	}
	pre = (uint32_t)stderr_lines("IAU_TILE_RESET_REFUSED", NULL);
	rc = hconnect(qp);
	CHECK(rc == -EBUSY);
	CHECK(stderr_lines("IAU_TILE_RESET_REFUSED", NULL) == (int)pre + 1);
	/* the refused reconnect flushed the old incarnation; its in-flight IO completed normally */
	CHECK(nvme_qpair_get_state(qp) == NVME_QPAIR_DISCONNECTED && iq->flushed == 1);
	for (i = 100; i < 110; i++) {
		CHECK(g_io[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[i].cpl));
	}
	CHECK(iq->state == NVME_IAU_RT_FLUSHING && mt_bound(1) && mt_mstat(1, "flushes") == 1);
	/* a second refused reconnect of the same incarnation writes no second FLUSH (at most one per route, D7) */
	CHECK(hconnect(qp) == -EBUSY);
	for (i = 0; i < 10; i++) {
		step();
	}
	CHECK(mt_mstat(1, "flushes") == 1 && mt_mstat(1, "bad_ctrl") == 0);
	/* the target's controller disable (V9): detach with records, the IAU page zeroed */
	mt_set_lat(3);
	mt_disable();
	CHECK(!mt_bound(1) && mt_rings() == 0 && page64(IAU_QCFG2_OFFSET)[1] == 0);
	/* the reset's reconnect: drain to GONE, rejoin with the next gen, re-publish before Create CQ / SQ; an abort
	 * waiting in software ends at the rejoin (R23: cdw0 bit0 1, freed) */
	a = calloc(1, sizeof(*a));
	CHECK(a != NULL);
	a->cb_fn = abort_ctx_cb;
	TAILQ_INSERT_TAIL(&iq->abort_q, a, link);
	g_watch_free = a;
	g_watch_freed = 0;
	g_abort_cbs = 0;
	j = g_nev;
	CHECK(hconnect(qp) == 0);
	CHECK(g_abort_cbs == 1 && (g_abort_cdw0 & 1u) == 1 && g_watch_freed == 1 && TAILQ_EMPTY(&iq->abort_q));
	CHECK(iq->state == NVME_IAU_RT_ACTIVE && iq->gen == iau_tile_member_gen_next(gen0) && iq->flushed == 0);
	CHECK(mt_bound(1) && mt_member_gen(1) == iq->gen && iq->st.rejoins == 1 && iq->st.detached == 1);
	CHECK(ev_find(EV_SUB, SPDK_NVME_OPC_CREATE_IO_CQ, 1) >= 0 && g_nev > j);
	run_reads(qp, 200, 300, 64, K_READ);
	/* every descriptor of the new incarnation carries the new gen (H3): none was stale */
	for (i = 0; i < iq->ring->d_written; i++) {
		CHECK(iau_tile_d0_gen(dword(iq, i, 0)) == iq->gen);
	}
	CHECK(mt_rstat(1, "stale_gen") == 0 && mt_mstat(1, "rec_cpl") == 300);

	/* C. a reset while the route is ACTIVE with two PARKED records unconsumed (IO kind and RAW, both
	 * retryable): the reconnect FLUSHes before its drain, so neither gets a disposition (no REISSUE / RELEASE
	 * / new RAW into the dying ring); R_DETACHED delivers both as ABORTED_SQ_DELETION */
	mt_plan(600, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	mt_plan(601, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(submit_io(qp, 600, K_READ) == 0);
	CHECK(submit_io(qp, 601, K_RAW) == 0);
	for (i = 0; i < 20 && mt_mstat(1, "rec_err_parked") < 2; i++) {
		step();		/* parked at the engine; the host does not poll */
	}
	CHECK(mt_mstat(1, "rec_err_parked") == 2 && g_io[600].ncb == 0 && g_io[601].ncb == 0);
	pre = (uint32_t)(iq->st.reissues + iq->st.releases + iq->st.sub_raw);
	mt_disable();
	CHECK(mt_mstat(1, "parked_dropped") == 2);
	CHECK(hconnect(qp) == 0);
	CHECK(g_io[600].ncb == 1 && g_io[600].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	CHECK(g_io[601].ncb == 1 && g_io[601].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	/* the pending entries are delivered first, with their PARKED records' tags (then the leftovers, tag NONE) */
	CHECK(g_io[600].cpl.cid != IAU_TILE_TAG_NONE && g_io[601].cpl.cid != IAU_TILE_TAG_NONE);
	CHECK(iq->st.reissues + iq->st.releases + iq->st.sub_raw == pre);
	CHECK(iq->gen == iau_tile_member_gen_next(iau_tile_member_gen_next(gen0)) && iq->st.rejoins == 2);
	/* the new incarnation's controls carry its gen too: a retried IO (REISSUE) and a retried RAW (RELEASE) */
	mt_plan(610, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	mt_plan(611, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(submit_io(qp, 610, K_READ) == 0);
	CHECK(submit_io(qp, 611, K_RAW) == 0);
	pump(qp, g_cb_total + 2);
	CHECK(g_io[610].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[610].cpl) && g_io[610].retries_cb == 1);
	CHECK(g_io[611].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[611].cpl) && g_io[611].retries_cb == 1);
	CHECK(mt_mstat(1, "reissues") == 1 && mt_mstat(1, "releases") == 1 && mt_rstat(1, "stale_gen") == 0);

	/* D. a target-initiated detach of an ACTIVE route seen by a normal poll: the qpair is FAILED (-ENXIO),
	 * new IO is refused; the reset's reconnect then rejoins */
	run_reads(qp, 700, 50, 16, K_READ);
	mt_disable();
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == 0);	/* consumes R_DETACHED */
	CHECK(iq->state == NVME_IAU_RT_GONE && nvme_pcie_qpair(qp)->pcie_state == NVME_PCIE_QPAIR_FAILED);
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == -ENXIO);
	CHECK(submit_io(qp, 760, K_READ) == -ENXIO);
	CHECK(hconnect(qp) == 0 && iq->st.rejoins == 3 && iq->state == NVME_IAU_RT_ACTIVE);
	run_reads(qp, 800, 50, 16, K_READ);

	/* GAP18 (review I1, R61; the pending-entry R15 follows): 8 IOs in flight, a target-side disable, then a
	 * NORMAL poll: each of the 8 ABORTED records' callbacks resubmits while the route still looks ACTIVE (its
	 * descriptor comes after the detach-time d_tail: never fetched); the CLOSED R_DETACHED then ends those 8 on
	 * the host (ABORTED_SQ_DELETION, dnr, exactly once), and their callbacks' resubmits get -ENXIO and are not
	 * left in flight */
	for (i = 1000; i < 1008; i++) {
		CHECK(submit_io(qp, i, K_READ) == 0);
	}
	mt_engine_step(g_md_now / 1000);
	mt_disable();
	g_cb_hook = hook_resubmit;
	g_resub_ok = g_resub_enxio = 0;
	CHECK(host_poll(qp, 0) == 16);	/* the 8 records and the 8 ended at R_DETACHED, all counted */
	g_cb_hook = NULL;
	CHECK(g_resub_ok == 8 && g_resub_enxio == 8);
	for (i = 1000; i < 1008; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
		CHECK(g_io[i + 100].ncb == 1 && g_io[i + 100].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
		CHECK(g_io[i + 100].cpl.status.dnr == 1 && !g_io[i + 200].submitted);
	}
	CHECK(qp->queue_depth == 0 && g_out[1] == 0 && iq->state == NVME_IAU_RT_GONE);
	CHECK(qp->transport_failure_reason == SPDK_NVME_QPAIR_FAILURE_REMOTE);	/* m2 */
	CHECK(hconnect(qp) == 0 && iq->state == NVME_IAU_RT_ACTIVE && iq->st.rejoins == 4);	/* not LOST */
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);

	/* GAP19: a PARKED RAW consumed by a normal poll after the target's disable: the host writes RELEASE + a new
	 * RAW (after the detach-time d_tail: never fetched); R_DETACHED ends it: one callback, ABORTED_SQ_DELETION */
	mt_plan(1200, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(submit_io(qp, 1200, K_RAW) == 0);
	for (i = 0; i < 20 && mt_mstat(1, "rec_err_parked") < 1; i++) {
		step();
	}
	CHECK(mt_mstat(1, "rec_err_parked") == 1 && g_io[1200].ncb == 0);
	mt_disable();
	pre = (uint32_t)iq->st.sub_raw;
	j = (uint32_t)iq->st.releases;
	host_poll(qp, 0);
	CHECK(iq->st.sub_raw == pre + 1 && iq->st.releases == j + 1);	/* RELEASE + the new RAW were written */
	CHECK(g_io[1200].ncb == 1 && g_io[1200].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	CHECK(g_io[1200].retries_cb == 1 && mt_seen(1200)->n == 1 && qp->queue_depth == 0);
	CHECK(hconnect(qp) == 0 && iq->state == NVME_IAU_RT_ACTIVE);

	/* R15: a PENDING entry's callback at R_DETACHED. An IO kind's PARKED record consumed by a normal poll after
	 * the disable writes REISSUE and a pending entry; R_DETACHED (in the same poll) makes the route GONE first and
	 * then delivers it (ABORTED_SQ_DELETION), so the callback's resubmit gets -ENXIO and nothing is left in flight */
	mt_plan(1210, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(submit_io(qp, 1210, K_READ) == 0);
	for (i = 0; i < 20 && mt_mstat(1, "rec_err_parked") < 1; i++) {
		step();
	}
	CHECK(mt_mstat(1, "rec_err_parked") == 1 && g_io[1210].ncb == 0);
	mt_disable();
	pre = (uint32_t)iq->st.reissues;
	g_pr_rc = 1;
	g_cb_hook = hook_pend_resubmit;
	CHECK(host_poll(qp, 0) == 1);
	g_cb_hook = NULL;
	CHECK(iq->st.reissues == pre + 1 && iq->n_pend == 0);	/* the pending entry came from a REISSUE */
	CHECK(g_io[1210].ncb == 1 && g_io[1210].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	CHECK(g_io[1210].retries_cb == 1 && mt_seen(1210)->n == 1);
	CHECK(g_pr_rc == -ENXIO && !g_io[1211].submitted && qp->queue_depth == 0 && g_out[1] == 0);
	CHECK(hconnect(qp) == 0 && iq->state == NVME_IAU_RT_ACTIVE);

	/* R03: a FLUSH with a wrong member gen (an older incarnation's) is orphaned: counted stale, no record, no
	 * flush; the route keeps running */
	inject_ctrl(iq, IAU_TILE_K_FLUSH, iau_tile_member_gen_next(iq->gen));
	mt_engine_step(g_md_now / 1000);
	CHECK(mt_rstat(1, "stale_gen") == 1 && mt_mstat(1, "flushes") == 0 && iq->state == NVME_IAU_RT_ACTIVE);
	run_reads(qp, 1250, 20, 8, K_READ);
	/* and the FLUSH of an incarnation with member gen > 0 is fetched by the live engine and acts */
	CHECK(iq->gen != 0);
	hdisconnect(qp);
	mt_engine_step(g_md_now / 1000);
	CHECK(mt_mstat(1, "flushes") == 1 && mt_rstat(1, "stale_gen") == 1 && mt_rstat(1, "bad_route") == 0);
	check_idle(qp);
	g_expect_stale = 1;
	finish(qp, 1);

	/* R22: a reconnect after a failed Create I/O SQ (the stock error path deletes the CQ): the route never bound,
	 * so the next connect resets the ring and re-publishes; IO then runs */
	qp = hcreate(3, QS, NREQ, false);
	CHECK(qp != NULL);
	mt_fail_next_create_sq();
	CHECK(hconnect(qp) < 0 && IQ(qp)->state == NVME_IAU_RT_JOINED && !mt_sq_exists(3) && !mt_cq_exists(3));
	CHECK(hconnect(qp) == 0 && IQ(qp)->state == NVME_IAU_RT_ACTIVE && mt_bound(3));
	run_reads(qp, 1300, 40, 16, K_READ);
	finish(qp, 3);

	/* E. a descriptor never fetched before the disable: the target's final fetch answers it (an orphan before
	 * R_DETACHED), so the reconnect drains and rejoins: the route is ACTIVE, the IO ended once */
	qp = make_qpair(2, false);
	iq = IQ(qp);
	CHECK(submit_io(qp, 900, K_READ) == 0);	/* rung, not fetched (no step) */
	mt_disable();
	CHECK(hconnect(qp) == 0 && iq->state == NVME_IAU_RT_ACTIVE && mt_bound(2));
	CHECK(g_io[900].ncb == 1 && g_io[900].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION && mt_seen(900)->n == 0);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);
	/* LOST is terminal (white box: a private ring no longer reaches LOST at a rejoin): refused at once, no admin
	 * command; the delete neither drains nor sends Delete I/O CQ and keeps the ring memory */
	run_reads(qp, 910, 20, 8, K_READ);
	iq->state = NVME_IAU_RT_LOST;
	hdisconnect(qp);
	j = admin_subs();
	CHECK(hconnect(qp) == -EIO && admin_subs() == j);
	CHECK(stderr_lines("IAU_TILE_RESET_REFUSED qid=2 state=lost", NULL) == 1);
	g_hq = qp;
	hfree(qp);
	CHECK(ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 2) < 0);
	CHECK(stderr_lines("IAU_TILE_STATS", "qid=2 ", " lost=0 ", NULL) == 1);
	CHECK(g_md_live_allocs - g_allocs_base == 5);	/* GCB, D, R, echo, ctx (P4.10c) */
}

static void
case_stride48(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint64_t *s;
	uint32_t i;

	setup("48", false);
	CHECK(g_nvme_iau_cfg.stride == 48);
	qp = make_qpair(1, false);
	iq = IQ(qp);
	CHECK(iq->ring->stride == 48 && iq->g->gcb->ring[0].d_stride == 48);
	CHECK(stderr_lines("IAU_TILE_GROUP", "stride=48", NULL) == 1);
	run_reads(qp, 0, 64, 16, K_READ);
	for (i = 0; i < 64; i++) {
		s = (uint64_t *)(iq->ring->d + 48 * i);
		CHECK(s[0] == iau_tile_d0(SPDK_NVME_OPC_READ, 0, 0, 7, iau_tile_cflags(0, iq->gen)));
		CHECK(s[1] == i && s[2] == (uintptr_t)g_buf && s[3] == 1);	/* d0 d1 d2 d4 d5 d6 packed */
		CHECK(s[5] == (uintptr_t)g_io[i].req);
		/* its request may serve a later IO since (cid changed): the index form, an index in range */
		CHECK(g_nvme_iau_cfg.cb_cache ? (s[4] & ~0xFFFFull) == NVME_IAU_W0_IDX && (uint16_t)s[4] < iq->credits :
		      s[4] == (uintptr_t)nvme_iau_req_done);
	}
	CHECK(submit_io(qp, 64, K_RAW) == -ENOTSUP);	/* RAW refused at 48 B (D5) */
	CHECK(qp->queue_depth == 0);
	check_idle(qp);
	finish(qp, 1);
}

static void
case_ring_sizes(void)
{
	static const struct {
		uint32_t qsize, nreq;
	} t[] = { { 64, 600 }, { 256, 600 }, { 256, 100 }, { 1024, 4000 }, { 2048, 1000 } };
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	char want[128];
	uint32_t i, cap, c, e;

	setup(NULL, false);
	for (i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
		qp = hcreate((uint16_t)(i + 1), t[i].qsize, t[i].nreq, false);
		CHECK(qp != NULL);
		CHECK(hconnect(qp) == 0);
		iq = IQ(qp);
		cap = spdk_min(spdk_max(t[i].qsize / 4, (uint32_t)NVME_MIN_COMPLETIONS), (uint32_t)NVME_MAX_COMPLETIONS);
		c = spdk_min(t[i].qsize - cap, t[i].nreq);
		e = iau_tile_private_entries(c);
		CHECK(iq->credits == c && e == ((3 * c + 4 + 63) / 64) * 64);
		CHECK(iq->ring->d_entries == e && iq->ring->r_entries == e);
		CHECK(iq->g->gcb->ring[0].d_entries == e && iq->g->gcb->ring[0].r_entries == e);
		CHECK(iq->ring->need_d == iau_tile_route_need_d(c) && iq->ring->need_r == iau_tile_route_need_r(c));
		CHECK(iau_tile_ring_fits(iq->ring->need_d, iq->ring->need_r, e, e));
		CHECK(iq->ring->budget == nvme_pcie_qpair(qp)->max_completions_cap);
		CHECK(mt_bound((uint16_t)(i + 1)));
		snprintf(want, sizeof(want), "IAU_TILE_GROUP gid=%u k=1 entries=%u stride=64 private=1", iq->g->gid, e);
		CHECK(stderr_lines(want, NULL) == 1);
		g_hq = qp;
		run_reads(qp, 1000 * i, 50, 20, K_READ);
		finish(qp, (uint16_t)(i + 1));
	}
}

static void
case_parked_after_flush(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint32_t i;

	setup(NULL, false);
	qp = make_qpair(1, false);
	iq = IQ(qp);
	mt_plan(0, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);	/* the policy would retry */
	CHECK(submit_io(qp, 0, K_READ) == 0);
	for (i = 0; i < 10; i++) {
		step();		/* the engine parks it and writes the PARKED record; the host does not poll */
	}
	CHECK(mt_mstat(1, "rec_err_parked") == 1 && g_io[0].ncb == 0);
	hdisconnect(qp);	/* FLUSH */
	CHECK(iq->flushed == 1 && iq->state == NVME_IAU_RT_FLUSHING && iq->ring->d_written == 2);
	CHECK(dkind(iq, 1) == IAU_TILE_K_FLUSH && iau_tile_d0_gen(dword(iq, 1, 0)) == iq->gen);
	mt_engine_step(g_md_now / 1000);	/* FLUSH disposes the parked slot: a final ABORTED_SQ_DELETION */
	CHECK(mt_mstat(1, "flushes") == 1 && mt_mstat(1, "rec_sqdel") == 1);
	nvme_qpair_set_state(qp, NVME_QPAIR_DESTROYING);
	g_ops.ctrlr_delete_io_qpair(&g_pc->ctrlr, qp);	/* the drain reads PARKED (no disposition), then ABORTED */
	CHECK(g_io[0].ncb == 1 && g_io[0].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	/* R45: one print per delivered completion: the PARKED record read after the FLUSH is not a delivery (not
	 * printed, no policy run), the FLUSH's final ABORTED_SQ_DELETION is printed once */
	CHECK(g_print_cmd == 1 && g_print_cpl == 1 && g_print_last_sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	CHECK(mt_mstat(1, "reissues") == 0 && mt_mstat(1, "releases") == 0 && mt_mstat(1, "bad_ctrl") == 0);
	CHECK(mt_seen(0)->n == 1);
	CHECK(stderr_lines("IAU_TILE_STATS", " lost=0 ", " pend_left=0", " reissues=0 ", " releases=0 ", NULL) == 1);
	CHECK(g_md_live_allocs == g_allocs_base);

	/* the detach first: the parked slot is dropped silently; R_DETACHED delivers the pending entry once */
	g_cb_total = 0;
	qp = make_qpair(2, false);
	iq = IQ(qp);
	mt_plan(1, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(submit_io(qp, 1, K_READ) == 0);
	for (i = 0; i < 10; i++) {
		step();
	}
	hdisconnect(qp);	/* FLUSH written, not fetched */
	nvme_qpair_set_state(qp, NVME_QPAIR_DESTROYING);
	g_ops.ctrlr_delete_io_qpair(&g_pc->ctrlr, qp);
	CHECK(g_io[1].ncb == 1 && g_io[1].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	CHECK(g_io[1].cpl.status.dnr == 1);	/* R61: delivered at R_DETACHED with dnr */
	CHECK(mt_mstat(2, "parked_dropped") == 1 && mt_mstat(2, "flushes") == 0);
	CHECK(g_md_live_allocs == g_allocs_base);

	/* R11 / R42b: records whose route has no member (a stray: fast-path and cold, one route past the table) are
	 * counted and never dereferenced; nothing else changes (the engine is gone: these are injected) */
	qp = make_qpair(3, false);
	iq = IQ(qp);
	mt_vanish(3);
	{
		struct nvme_iau_ring *r = iq->ring;
		uint64_t w2s[4] = { 0, 0, iau_tile_w2(0, IAU_TILE_R_ABORTED, 0, 0), iau_tile_w2(0, IAU_TILE_R_DETACHED, 0, 0) };
		uint64_t w3s[4] = { iau_tile_w3(0, 5, 0, 0), iau_tile_w3(0, 0x1234, 0, 0),
				    iau_tile_w3(0, 7, 3, iau_tile_status(0, SPDK_NVME_SC_ABORTED_SQ_DELETION, true)),
				    iau_tile_w3(0, 0, IAU_TILE_TAG_NONE, IAU_TILE_MARK_STATUS)
				  };
		uint32_t idx = r->r_head, k, before_cbs = g_cb_total;
		uint8_t ph = r->r_phase;

		for (k = 0; k < 4; k++) {
			iau_tile_rec_publish(&r->r[idx], k < 3 ? 0xBADull : 0, 0xBAD0ull + k, w2s[k], w3s[k], ph);
			if (++idx == r->r_entries) {
				idx = 0;
				ph ^= 1;
			}
		}
		CHECK(host_poll(qp, 0) == 0);
		CHECK(iq->g->stray == 3 && g_cb_total == before_cbs && qp->queue_depth == 0 && iq->n_pend == 0);
		CHECK(iq->idx_top == iq->credits && iq->state == NVME_IAU_RT_GONE);	/* only R_DETACHED acted */
	}
	g_hq = qp;
	hfree(qp);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);

	/* fix round 2: an R_DETACHED WITHOUT rflags CLOSED on a private group (a target without the final fetch, or a
	 * last member detached the shared way: injected here, the engine gone) with three IOs in flight: it ends the
	 * pending entries only, never the in-flight commands. One then ends through its own orphan record after it,
	 * the other two at the drain bound (LOST; n=0 since P4.10a M2: both end on the host), each exactly once (io_cb
	 * checks ncb == 1) */
	qp = make_qpair(5, false);
	iq = IQ(qp);
	for (i = 0; i < 3; i++) {
		CHECK(submit_io(qp, 50 + i, K_READ) == 0);
	}
	mt_engine_step(g_md_now / 1000);
	mt_vanish(5);
	{
		struct nvme_iau_ring *r = iq->ring;
		uint64_t w0s[2] = { 0, exp_d5(g_io[50].req) }, w1s[2] = { 0, (uintptr_t)g_io[50].req };
		uint64_t w2s[2] = { iau_tile_w2(0, IAU_TILE_R_DETACHED, 0, 0), iau_tile_w2(0, IAU_TILE_R_ABORTED, 0, 0) };
		uint64_t w3s[2] = { iau_tile_w3(0, 0, IAU_TILE_TAG_NONE, IAU_TILE_MARK_STATUS),
				    iau_tile_w3(0, 0, IAU_TILE_TAG_NONE, iau_tile_status(0, SPDK_NVME_SC_ABORTED_SQ_DELETION, true))
				  };
		uint32_t idx = r->r_head, k;
		uint8_t ph = r->r_phase;

		for (k = 0; k < 2; k++) {
			iau_tile_rec_publish(&r->r[idx], w0s[k], w1s[k], w2s[k], w3s[k], ph);
			if (++idx == r->r_entries) {
				idx = 0;
				ph ^= 1;
			}
		}
	}
	CHECK(host_poll(qp, 0) == 1);	/* only IO 50, through its record */
	CHECK(iq->state == NVME_IAU_RT_GONE && qp->queue_depth == 2 && iq->st.detached == 1);
	CHECK(g_io[50].ncb == 1 && g_io[50].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	CHECK(g_io[51].ncb == 0 && g_io[52].ncb == 0);
	g_nvme_iau_drain_us = 2000;
	g_hq = qp;
	hfree(qp);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	CHECK(g_io[51].ncb == 1 && g_io[52].ncb == 1 && g_io[51].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	CHECK(stderr_lines("IAU_TILE_LOST qid=5 n=0 reason=drain", NULL) == 1);	/* M2: both requests ended */
	CHECK(g_md_live_allocs - g_allocs_base == 5);	/* the LOST route's memory is kept (P4.10c: with its ctx region) */
	g_allocs_base += 5;	/* kept on purpose: the later checks of this case count from here */

	/* R36: an error CQE on a FLUSHED route is a final error record (never parked): delivered with its
	 * status and printed once, as stock prints an error completion; no disposition */
	qp = make_qpair(4, false);
	iq = IQ(qp);
	mt_plan(40, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);	/* retryable, yet final */
	mt_set_lat_id(40, 30);
	CHECK(submit_io(qp, 40, K_READ) == 0);
	mt_step(g_md_now / 1000);
	hdisconnect(qp);
	for (i = 0; i < 60 && mt_mstat(4, "rec_err_final") == 0; i++) {
		step();		/* the FLUSH is fetched first, then the SSD posts the error */
	}
	CHECK(mt_mstat(4, "flushes") == 1 && mt_mstat(4, "rec_err_final") == 1 && mt_mstat(4, "rec_err_parked") == 0);
	i = g_print_cmd;
	nvme_qpair_set_state(qp, NVME_QPAIR_DESTROYING);
	g_hq = qp;
	g_ops.ctrlr_delete_io_qpair(&g_pc->ctrlr, qp);
	CHECK(g_io[40].ncb == 1 && g_io[40].cpl.status.sc == SPDK_NVME_SC_NAMESPACE_NOT_READY && g_io[40].retries_cb == 0);
	CHECK(g_print_cmd == i + 1 && g_print_cpl == g_print_cmd);
	CHECK(stderr_lines("IAU_TILE_STATS", "qid=4 ", " releases=0 ", " reissues=0 ", NULL) == 1);
	CHECK(g_md_live_allocs == g_allocs_base);
	check_no_ssd_db();
}

static void
check_head(struct nvme_iau_qpair *iq, uint64_t *last)
{
	uint64_t h = iq->g->gcb->ring[0].d_head, w = iq->ring->d_written;

	CHECK(h >= *last && h <= w);
	CHECK(w - h < iq->ring->d_entries);	/* A15 */
	*last = h;
}

static void
case_head_assert(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint64_t last = 0;
	uint32_t i, id = 0, done_errs = 0, total = 20000;

	setup(NULL, true);
	qp = make_qpair(1, true);
	iq = IQ(qp);
	CHECK(iq->g->gcb->flags == IAU_TILE_GCB_F_RCONS && iq->ring->r_consumed != NULL);
	mt_set_lat(7);
	for (i = 0; i < total; i++) {
		if (i % 11 == 3) {
			mt_plan(i, 1 + i % 3, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
		} else if (i % 29 == 5) {
			mt_plan(i, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_INVALID_FIELD, true);
		}
		if (i % 13 == 0) {
			mt_set_lat_id(i, 1 + i % 17);
		}
	}
	for (i = 0; g_cb_total < total; i++) {
		CHECK(i < 3000000);
		while (id < total && qp->queue_depth < iq->credits) {
			CHECK(submit_io(qp, id, id % 7 == 1 ? K_RAW : id % 23 == 2 ? K_BIG : K_READ) == 0);
			id++;
			check_head(iq, &last);
		}
		step();
		check_head(iq, &last);
		host_poll(qp, 0);
		check_head(iq, &last);
		CHECK(*iq->ring->r_consumed <= iq->ring->r_seq);
	}
	for (i = 0; i < total; i++) {
		CHECK(g_io[i].ncb == 1);
		done_errs += spdk_nvme_cpl_is_error(&g_io[i].cpl);
	}
	CHECK(done_errs > 0);
	CHECK(iq->st.retries > 0 && iq->st.sub_raw > 0);
	for (i = 0; i < 100; i++) {
		step();
		host_poll(qp, 0);
	}
	CHECK(mt_rstat(1, "r_overflow") == 0 && mt_mstat(1, "peak_inflight") <= iq->credits);
	check_idle(qp);
	finish(qp, 1);
}

/* ------------------------------------------------------------------ runner */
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

		setrlimit(RLIMIT_CORE, &no_core);
		capture_stderr();
		fn();
		if (g_case_end_check != NULL) {
			g_case_end_check();
		}
		if (getenv("IAU_TILE_KEEP_ERR") != NULL) {
			printf("    stderr kept: %s\n", g_errpath);	/* a debugging aid */
		} else {
			unlink(g_errpath);
		}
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

/* ------------------------------------------------------------------ P4.8: group rings (cases 17-50) */

/* the group (and its doorbell / record counters) of a member */
static struct nvme_iau_group *
GG(struct spdk_nvme_qpair *qp)
{
	return IQ(qp)->g;
}

/* n reads on qp from id, each id with latency lat (0: the default) */
static void
reads_on(struct spdk_nvme_qpair *qp, uint32_t id, uint32_t n, uint32_t lat)
{
	uint32_t i;

	for (i = 0; i < n; i++) {
		if (lat != 0) {
			mt_set_lat_id(id + i, lat);
		}
		CHECK(submit_io(qp, id + i, K_READ) == 0);
	}
}

/* 17 (rev 1 case 15): two members, K = 1: one GCB, routes 0 / 1 on one ring, records demuxed by route, one
 * doorbell per poll for both, IAU_TILE_GROUP ... private=0; the poll counts every delivery */
static void
case_group_k1(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint64_t db0;
	uint32_t i;

	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	g = GG(a);
	CHECK(g == GG(b) && !g->is_private && g->k == 1 && g->n_members == 2 && g->gcb->k == 1);
	CHECK(IQ(a)->route == 0 && IQ(b)->route == 1 && IQ(a)->ring == &g->ring[0] && IQ(b)->ring == &g->ring[0]);
	CHECK(stderr_lines("IAU_TILE_GROUP gid=", " private=0", NULL) == 1 && stderr_lines(" private=1", NULL) == 0);
	CHECK(stderr_lines("IAU_TILE_OPS tile=1 ", " group=1 db_batch=64", NULL) == 1 && g->db_batch == 64);
	CHECK(stderr_lines("IAU_TILE_QPAIR qid=1 ", " route=0 ", " private=0", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_QPAIR qid=2 ", " route=1 ", " private=0", NULL) == 1);
	CHECK(mt_rings() == 1 && mt_bound(1) && mt_bound(2));
	CHECK(nvme_pcie_qpair(a)->stat == &((struct nvme_pcie_poll_group *)g_tg)->stats && g->stat == nvme_pcie_qpair(b)->stat);
	/* each connect put its member on the attention list: the generic call there runs check_enabled() for a member
	 * a synchronous connect left CONNECTED (the group pass never runs the generic wrapper) */
	CHECK(IQ(a)->in_attn && IQ(b)->in_attn && IQ(a)->attn_list == &g->attn);
	nvme_qpair_set_state(a, NVME_QPAIR_CONNECTED);
	CHECK(pg_poll() == 0 && nvme_qpair_get_state(a) == NVME_QPAIR_ENABLED && !IQ(a)->in_attn && !IQ(b)->in_attn);
	for (i = 0; i < 16; i++) {
		CHECK(submit_io(a, 1700 + i, K_READ) == 0);
		CHECK(submit_io(b, 1720 + i, K_READ) == 0);
	}
	db0 = g->doorbells;
	CHECK(pg_poll() == 0 && g->doorbells == db0 + 1 && g->gcb->db[0].d_tail == 32);	/* one doorbell for both */
	gpump(32);
	CHECK(g->doorbells == db0 + 1 && g->stray == 0 && g->records == 32);
	for (i = 0; i < 16; i++) {
		CHECK(g_io[1700 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[1700 + i].cpl) && g_io[1700 + i].cpl.sqid == 0);
		CHECK(g_io[1720 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[1720 + i].cpl) && g_io[1720 + i].cpl.sqid == 1);
	}
	CHECK(g_cbq[1] == 16 && g_cbq[2] == 16 && a->queue_depth == 0 && b->queue_depth == 0);
	/* the group poll returns every delivery of its pass */
	reads_on(a, 1740, 2, 0);
	reads_on(b, 1742, 3, 0);
	CHECK(pg_poll() == 0);	/* rung */
	for (i = 0; i < 6; i++) {
		step();
	}
	i = g_cb_total;
	CHECK(pg_poll() == 5 && g_cb_total == i + 5);
	CHECK(pg_poll() == 0 && g->idle_polls >= 1);
	hfree(a);
	CHECK(g->n_members == 1 && mt_rings() == 1 && g_freed[1] == 1);
	hfree(b);
	CHECK(g->n_members == 0 && mt_rings() == 0);
	CHECK(stderr_lines("IAU_TILE_GROUP_END", " stray=0 ", " idle_polls=", NULL) == 2);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
	check_no_ssd_db();
}

/* 18 (rev 1 case 16): K = 2: routes 0 / 1 on rings 0 / 1 (engine (gid + k) mod n distinct), one doorbell per ring
 * whose tail moved, none when neither did */
static void
case_group_k2(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint64_t db0;

	setup_group(2, 1024);
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	g = GG(a);
	CHECK(g->k == 2 && IQ(a)->ring == &g->ring[0] && IQ(b)->ring == &g->ring[1] && mt_rings() == 2);
	CHECK(stderr_lines("IAU_ENGINE6_RING gid=", " ring=0 ", NULL) == 1 && stderr_lines("IAU_ENGINE6_RING gid=", " ring=1 ",
			NULL) == 1);
	CHECK((g->gid + 0) % 2 != (g->gid + 1) % 2);	/* two engines: one per ring (D3) */
	CHECK(pg_poll() == 0);
	db0 = g->doorbells;
	reads_on(a, 1800, 4, 0);
	CHECK(pg_poll() == 0 && g->doorbells == db0 + 1 && g->gcb->db[0].d_tail == 4 && g->gcb->db[1].d_tail == 0);
	reads_on(a, 1804, 4, 0);
	reads_on(b, 1808, 4, 0);
	CHECK(pg_poll() >= 0 && g->doorbells == db0 + 3 && g->gcb->db[0].d_tail == 8 && g->gcb->db[1].d_tail == 4);
	gpump(12);
	db0 = g->doorbells;
	CHECK(pg_poll() == 0 && g->doorbells == db0);
	CHECK(g->ring[0].r_seq == 8 && g->ring[1].r_seq == 4);	/* route 1's records on ring 1 */
	hfree(a);
	hfree(b);
	CHECK(mt_rings() == 0);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
	check_no_ssd_db();
}

/* 19 (rev 1 case 17): 8 members x 2 controllers in one group (K = 2): every callback once, accounting per qpair */
static void
case_group_8x2(void)
{
	struct spdk_nvme_qpair *q[8];
	uint32_t i, j;

	setup_group(2, 4096);
	setup_ctrlr2();
	for (i = 0; i < 8; i++) {
		q[i] = gmember(i < 4 ? NULL : &g_pc2->ctrlr, (uint16_t)(1 + i), i % 2 == 0);
		CHECK(GG(q[i]) == GG(q[0]) && IQ(q[i])->route == i && IQ(q[i])->ring == &GG(q[0])->ring[i % 2]);
	}
	CHECK(mt_rings() == 2 && stderr_lines("IAU_ENGINE6_BIND ctrlr=1 ", NULL) == 4);
	mt_select(1);
	CHECK(mt_bound(5) && mt_bound(8));
	mt_select(0);
	for (j = 0; j < 20; j++) {
		for (i = 0; i < 8; i++) {
			CHECK(submit_io(q[i], 1900 + 20 * i + j, K_READ) == 0);
		}
		if (j % 4 == 3) {
			step();
			CHECK(pg_poll() >= 0);
		}
	}
	gpump(160);
	for (i = 0; i < 8; i++) {
		CHECK(g_cbq[1 + i] == 20 && q[i]->queue_depth == 0);
		for (j = 0; j < 20; j++) {
			CHECK(g_io[1900 + 20 * i + j].ncb == 1 && g_io[1900 + 20 * i + j].cpl.sqid == i);
		}
	}
	CHECK(GG(q[0])->stray == 0 && GG(q[0])->records == 160);
	for (i = 0; i < 8; i++) {
		hfree(q[i]);
	}
	CHECK(mt_rings() == 0);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
	check_no_ssd_db();
}

/* 20 (rev 1 case 18): the invariant: a join beyond the ring's entries is refused (-ENOSPC, IAU_TILE_JOIN_REFUSED, before
 * any admin command); the refused qpair runs on a private group; a non-last member's leave releases its need (its
 * Delete I/O CQ: the target's route_release() and the host's budget), so the next join fits and reuses its route
 * with the next member gen (A15) */
static void
case_group_enospc(void)
{
	struct spdk_nvme_qpair *a, *b, *c, *x, *y;
	uint32_t subs, base;
	uint8_t gen_a;

	setup_group(1, 2048);	/* need_d per route 3 x 192 + 3 = 579: three routes fit, a fourth (2316) does not */
	a = gmember(NULL, 1, false);
	x = gmember(NULL, 2, false);
	y = gmember(NULL, 3, false);
	CHECK(GG(a)->n_members == 3);
	b = hcreate(4, QS, NREQ, false);
	CHECK(b != NULL);
	nvme_qpair_set_state(b, NVME_QPAIR_DISCONNECTED);
	/* m7: a qpair that is not tile (iau_kind NONE: emulated on b for the call) is refused, the group unchanged */
	b->iau_kind = NVME_IAU_KIND_NONE;
	CHECK(pg_add(b) == -EINVAL && b->poll_group == NULL && GG(a)->n_members == 3);
	CHECK(stderr_lines("IAU_TILE_JOIN_REFUSED qid=4 reason=not_tile", NULL) == 1);
	b->iau_kind = NVME_IAU_KIND_TILE;
	subs = admin_subs();
	CHECK(pg_add(b) == -ENOSPC && b->poll_group == NULL && IQ(b)->g == NULL && admin_subs() == subs);
	CHECK(stderr_lines("IAU_TILE_JOIN_REFUSED qid=4 ", " need_d=2316 ", " entries=2048", NULL) == 1);
	CHECK(GG(a)->n_members == 3);
	CHECK(hconnect(b) == 0 && IQ(b)->g->is_private);
	run_reads(b, 2000, 40, 8, K_READ);
	gen_a = IQ(a)->gen;
	hfree(a);
	CHECK(mt_releases() == 1 && mt_rings() == 2 && GG(x)->n_members == 2);	/* the shared ring and B's private one */
	c = gmember(NULL, 5, false);
	CHECK(IQ(c)->route == 0 && IQ(c)->gen == iau_tile_member_gen_next(gen_a) && mt_member_gen(5) == IQ(c)->gen);
	CHECK(GG(c)->n_members == 3);
	base = g_cb_total;
	reads_on(c, 2100, 10, 0);
	gpump(base + 10);
	for (base = 2100; base < 2110; base++) {
		CHECK(g_io[base].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[base].cpl) && g_io[base].cpl.sqid == 0);
	}
	hfree(c);
	hfree(x);
	hfree(y);
	CHECK(mt_rings() == 1);
	CHECK(pg_destroy() == 0);
	finish(b, 4);
	check_no_ssd_db();
}

/* 21 (rev 1 case 19): R3: a direct poll of member A delivers B's records too and returns A's count */
static void
case_group_direct(void)
{
	struct spdk_nvme_qpair *a, *b;
	uint32_t i;

	setup_group(1, 2048);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	CHECK(pg_poll() == 0);
	reads_on(a, 2200, 3, 0);
	reads_on(b, 2210, 5, 0);
	for (i = 0; i < 8; i++) {
		step();		/* every record posted; nobody polls */
	}
	CHECK(spdk_nvme_qpair_process_completions(a, 0) == 3 && g_cbq[1] == 3 && g_cbq[2] == 5);
	CHECK(spdk_nvme_qpair_process_completions(b, 0) == 0 && g_cbq[2] == 5);
	CHECK(nvme_pcie_qpair(a)->stat->polls >= 2);
	hfree(a);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 22 (rev 1 case 20): R3 nested: inside a callback a direct poll of A and a group poll get 0 and consume nothing */
static uint32_t g_nested_n, g_nested_bad;
static void
hook_nested(struct io_ctx *c)
{
	struct nvme_iau_group *g = GG(c->qp);
	uint64_t rec = g->records;

	g_nested_n++;
	g_nested_bad += spdk_nvme_qpair_process_completions(g_qps[1], 0) != 0;
	g_nested_bad += pg_poll() != 0;
	g_nested_bad += g->records != rec;
}

static void
case_group_nested(void)
{
	struct spdk_nvme_qpair *a, *b;
	uint32_t i;

	setup_group(1, 2048);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	CHECK(pg_poll() == 0);
	reads_on(a, 2300, 4, 0);
	reads_on(b, 2310, 4, 0);
	for (i = 0; i < 8; i++) {
		step();
	}
	g_cb_hook = hook_nested;
	CHECK(pg_poll() == 8);
	CHECK(spdk_nvme_qpair_process_completions(a, 0) == 0);
	g_cb_hook = NULL;
	CHECK(g_nested_n == 8 && g_nested_bad == 0);
	hfree(a);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 23 (rev 1 case 21): attention: credits exhausted -> requests queued (-EAGAIN marks the member); group polls
 * resubmit them through the attention pass's generic call; no queued request remains */
static void
case_group_queued(void)
{
	struct spdk_nvme_qpair *a;
	uint32_t i;

	setup_group(1, 2048);
	a = gmember(NULL, 1, false);
	CHECK(pg_poll() == 0);
	for (i = 0; i < NTR + 10; i++) {
		CHECK(gen_submit(a, 2400 + i) == 0);
	}
	CHECK(g_queued[1] == 10 && a->queue_depth == NTR && IQ(a)->in_attn);
	CHECK(nvme_pcie_qpair(a)->stat->queued_requests == 1);	/* the transport saw one -EAGAIN; the rest queued behind */
	for (i = 0; g_cb_total < NTR + 10; i++) {
		CHECK(i < 100000);
		step();
		CHECK(pg_poll() >= 0);
		/* a member with queued requests stays on the attention list after every pass (re-marked when the
		 * resubmission budget ran out before the queue did) */
		CHECK(STAILQ_EMPTY(&a->queued_req) || IQ(a)->in_attn);
	}
	CHECK(STAILQ_EMPTY(&a->queued_req) && g_queued[1] == 0 && GG(a)->attn_calls >= 1);
	for (i = 0; i < NTR + 10; i++) {
		CHECK(g_io[2400 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[2400 + i].cpl));
	}
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 24 (rev 1 case 22): a callback frees its own qpair during the group pass: deferred (the poll group's
 * in_completion_context, nvme_ctrlr.c), deleted by the same poll's attention pass (its destroy at the pass end, A2);
 * its other in-flight IO delivered aborted, once each */
static void
hook_free_self(struct io_ctx *c)
{
	if (c - g_io == 2500 || c - g_io == 2520) {
		hfree_api(c->qp);
		CHECK(c->qp->delete_after_completion_context == 1);	/* deferred, not deleted */
	}
}

static void
case_group_free_self(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint32_t i;

	setup_group(1, 2048);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	mt_set_lat(1000000);
	mt_set_lat_id(2500, 1);
	reads_on(a, 2500, 6, 0);
	for (i = 0; i < 4; i++) {
		step();
	}
	g_cb_hook = hook_free_self;
	CHECK(pg_poll() >= 1);
	g_cb_hook = NULL;
	CHECK(g_freed[1] == 1 && g->n_members == 1 && TAILQ_EMPTY(&g->dead));
	CHECK(!spdk_nvme_cpl_is_error(&g_io[2500].cpl));
	for (i = 0; i < 6; i++) {
		CHECK(g_io[2500 + i].ncb == 1);
		CHECK(i == 0 || g_io[2500 + i].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	}
	mt_set_lat(2);
	reads_on(b, 2510, 4, 0);
	gpump(g_cb_total + 4);
	/* a cold delivery (an error record, dnr: final) whose callback frees its qpair: deleted by the same poll */
	mt_plan(2520, 1, SPDK_NVME_SCT_MEDIA_ERROR, SPDK_NVME_SC_UNRECOVERED_READ_ERROR, true);
	reads_on(b, 2520, 1, 0);
	for (i = 0; i < 6; i++) {
		step();
	}
	g_cb_hook = hook_free_self;
	CHECK(pg_poll() == 1);
	g_cb_hook = NULL;
	CHECK(g_io[2520].ncb == 1 && g_io[2520].cpl.status.sc == SPDK_NVME_SC_UNRECOVERED_READ_ERROR);
	CHECK(g_freed[2] == 1 && g->n_members == 0 && TAILQ_EMPTY(&g->dead));
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 25 (rev 1 case 23): a callback frees ANOTHER (idle) member: deferred by the poll group's in_completion_context;
 * the sweep (every 64 group polls) finds it and its attention call deletes it */
static void
hook_free_other2(struct io_ctx *c)
{
	if (c - g_io == 2600) {
		hfree_api(g_qps[2]);
		CHECK(g_qps[2]->delete_after_completion_context == 1);
	}
}

static void
hook_free_other3(struct io_ctx *c)
{
	if (c - g_io == 2610) {
		hfree_api(g_qps[3]);	/* inside A's direct poll: deferred (the poll group's in_completion_context) */
	}
}

static void
case_group_free_other(void)
{
	struct spdk_nvme_qpair *a;
	struct nvme_iau_group *g;
	uint64_t s0;
	uint32_t i;

	setup_group(1, 2048);
	a = gmember(NULL, 1, false);
	(void)gmember(NULL, 2, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	reads_on(a, 2600, 1, 0);
	g_cb_hook = hook_free_other2;
	gpump(g_cb_total + 1);
	g_cb_hook = NULL;
	for (i = 0; i < 64 && g_freed[2] == 0; i++) {
		CHECK(pg_poll() >= 0);
	}
	CHECK(g_freed[2] == 1 && i <= 64 && g->sweeps >= 1 && g->n_members == 1);
	/* the sweep period: exactly one sweep per 64 group polls */
	s0 = g->sweeps;
	for (i = 0; i < 64 * 65; i++) {
		CHECK(pg_poll() >= 0);
	}
	CHECK(g->sweeps - s0 == 65);
	/* m1: an application that polls its members directly only: the sweep counter runs there too */
	(void)gmember(NULL, 3, false);
	CHECK(pg_poll() == 0);
	reads_on(a, 2610, 1, 0);
	for (i = 0; i < 6; i++) {
		step();
	}
	g_cb_hook = hook_free_other3;
	CHECK(spdk_nvme_qpair_process_completions(a, 0) == 1);
	g_cb_hook = NULL;
	CHECK(g_qps[3]->delete_after_completion_context == 1 && g_freed[3] == 0);
	s0 = g->sweeps;
	for (i = 0; i < 64 && g_freed[3] == 0; i++) {
		CHECK(spdk_nvme_qpair_process_completions(a, 0) >= 0);	/* direct polls only */
	}
	CHECK(g_freed[3] == 1 && g->sweeps == s0 + 1 && g->n_members == 1);
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 26 (rev 1 case 24, rev 2 R4 / C4; P4.8 fix I3: stock semantics): the target detaches the member of controller 2
 * (DETACHED on ACTIVE, the ring shared with controller 1's member A, so not CLOSED). B's attention call runs stock's
 * check_enabled(), which disconnects a non-PCIe qpair whose failure reason is set (nvme_qpair.c 971-984): B moves
 * to the disconnected list and its call returns -ENXIO, which R4 reports to disconnected_qpair_cb once, failing
 * that poll only. From then on stock's disconnected loop calls B back every poll (stock), the attention pass never
 * again (C4: the sweep's entry for the DISCONNECTED B is skipped); A keeps completing. A reconnect from another
 * thread is refused (m10); on the poll group's thread B rejoins the ring A kept using */
static uint32_t g_fail_cb;
static void
hook_disc_r4(struct spdk_nvme_qpair *qp)
{
	struct nvme_iau_group *g = IQ(qp)->g;

	if (g != NULL && g->in_member_pass) {
		g_fail_cb++;	/* an R4 report of the attention pass, not stock's disconnected loop */
	}
}

/* m10: a reconnect from a thread other than the poll group's */
static int g_th_rc;
static void *
th_connect(void *arg)
{
	g_th_rc = hconnect(arg);
	return NULL;
}

static void
case_group_r4(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint64_t calls, r0, dw;
	pthread_t th;
	uint32_t i;
	uint8_t gen;
	int64_t rc;

	setup_group(1, 2048);
	setup_ctrlr2();
	a = gmember(NULL, 1, false);
	b = gmember(&g_pc2->ctrlr, 5, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	mt_set_lat(1000000);
	reads_on(b, 2700, 3, 0);
	mt_engine_step(g_md_now / 1000);	/* issued */
	mt_select(1);
	mt_disable();		/* controller 2's CC.EN = 0: B detaches with records */
	mt_select(0);
	mt_set_lat(2);
	g_disc_hook = hook_disc_r4;
	rc = pg_poll();
	CHECK(rc == -ENXIO && g_fail_cb == 1 && g_disc_cb_qid[5] == 1 && g->n_members == 2);
	for (i = 0; i < 3; i++) {
		CHECK(g_io[2700 + i].ncb == 1 && g_io[2700 + i].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	}
	CHECK(IQ(b)->state == NVME_IAU_RT_GONE && nvme_qpair_get_state(b) == NVME_QPAIR_DISCONNECTED);
	CHECK(b->poll_group_tailq_head == &g_tg->disconnected_qpairs);	/* moved by check_enabled() */
	CHECK(!g->gr[0].closed);	/* A keeps the ring */
	/* A keeps completing; stock's disconnected loop calls B back once per poll, the attention pass never */
	reads_on(a, 2730, 8, 0);
	for (i = 0; i < 200 && g_cbq[1] < 8; i++) {
		step();
		CHECK(pg_poll() >= 0);
	}
	CHECK(g_cbq[1] == 8 && g_fail_cb == 1 && g_disc_cb_qid[5] == 1 + i);
	/* C4: the sweep puts the DISCONNECTED B on the attention list; the pass skips it (no generic call) */
	calls = g->attn_calls;
	for (i = 0; i < 70; i++) {
		CHECK(pg_poll() >= 0);
	}
	CHECK(g->sweeps >= 1 && g->attn_calls == calls && g_fail_cb == 1);
	g_disc_hook = NULL;
	/* m10: from another thread the reconnect is refused before anything changes */
	CHECK(pthread_create(&th, NULL, th_connect, b) == 0 && pthread_join(th, NULL) == 0);
	CHECK(g_th_rc == -EBUSY && stderr_lines("IAU_TILE_RESET_REFUSED qid=5 ", " reason=thread", NULL) == 1);
	CHECK(nvme_qpair_get_state(b) == NVME_QPAIR_DISCONNECTED && IQ(b)->state == NVME_IAU_RT_GONE);
	/* B reconnects onto the ring A kept using (not closed): no FLUSH after GONE, positions kept, the next member gen
	 * (the target's reservation of route 1 is replaced, I2), the route's records come back */
	mt_select(1);
	r0 = mt_rstat(5, "stale_gen") + mt_rstat(5, "bad_route");
	mt_select(0);
	dw = IQ(b)->ring->d_written;
	gen = IQ(b)->gen;
	CHECK(hconnect(b) == 0 && IQ(b)->state == NVME_IAU_RT_ACTIVE && IQ(b)->route == 1);
	CHECK(IQ(b)->gen == iau_tile_member_gen_next(gen) && IQ(b)->ring->d_written == dw && !g->gr[0].closed);
	reads_on(b, 2740, 4, 0);
	reads_on(a, 2750, 4, 0);
	gpump(g_cb_total + 8);
	for (i = 0; i < 4; i++) {
		CHECK(!spdk_nvme_cpl_is_error(&g_io[2740 + i].cpl) && g_io[2740 + i].cpl.sqid == 1);
	}
	mt_select(1);
	CHECK(mt_member_gen(5) == IQ(b)->gen && mt_rstat(5, "stale_gen") + mt_rstat(5, "bad_route") == r0);
	mt_select(0);
	hfree(b);
	hfree(a);
	CHECK(pg_destroy() == 0);
	check_no_ssd_db();
}

/* 27 (rev 1 case 25, P4.8 notes 1-2): remove before delete: a FLUSHING member removed from its poll group keeps its
 * route until its R_DETACHED, its records still come through group polls, and its delete drains past its last slot
 * (GCB d_head, hook_admin) while B keeps the ring. Then CLOSED on a shared ring: both members of controller 1 detach
 * (B first: an early R_DETACHED; C last: CLOSED); the commands B's and C's callbacks resubmitted after the final
 * d_tail never get records, so at C's CLOSED every route of the ring ends its leftovers (ABORTED_SQ_DELETION, dnr,
 * once); the ring is closed and C's rejoin starts it from reset positions */
static void
hook_resub27(struct io_ctx *c)
{
	uint32_t id = (uint32_t)(c - g_io);

	if (id >= 2820 && id < 2828 && c->cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION && c->cpl.cid != IAU_TILE_TAG_NONE) {
		CHECK(submit_io(c->qp, id + 10, K_READ) == 0);	/* the route still ACTIVE: written after the final d_tail */
	}
	if (id >= 2830 && id < 2834) {
		/* B's leftovers end at C's CLOSED, not at B's own (non-last) R_DETACHED: C is GONE by then */
		CHECK(IQ(g_qps[3])->state == NVME_IAU_RT_GONE && IQ(c->qp)->state == NVME_IAU_RT_GONE);
	}
}

static void
case_group_remove(void)
{
	struct spdk_nvme_qpair *a, *b, *c;
	struct nvme_iau_group *g;
	uint32_t i, base;

	setup_group(1, 2048);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	reads_on(a, 2800, 4, 50);
	mt_engine_step(g_md_now / 1000);
	hdisconnect(a);
	CHECK(IQ(a)->state == NVME_IAU_RT_FLUSHING && pg_remove(a) == 0 && a->poll_group == NULL);
	CHECK(g->n_members == 2 && g->route[0] == IQ(a) && nvme_pcie_qpair(a)->stat != g->stat);
	for (i = 0; i < 400 && g_cbq[1] < 4; i++) {
		step();
		CHECK(pg_poll() >= 0);	/* A's records still come through the group */
	}
	CHECK(g_cbq[1] == 4);
	for (i = 0; i < 4; i++) {
		CHECK(g_io[2800 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[2800 + i].cpl));
	}
	base = g_cb_total;
	reads_on(b, 2810, 6, 0);	/* B's slots after A's FLUSH: A's release waits until they are fetched too */
	hfree(a);
	CHECK(g_dcq_checked == 1 && g->n_members == 1 && mt_rings() == 1 && !g->gr[0].closed);
	gpump(base + 6);		/* B's six (some may have come through A's delete drain) */
	/* CLOSED on a shared ring */
	c = gmember(NULL, 3, false);
	CHECK(IQ(c)->route == 0 && IQ(c)->ring == IQ(b)->ring);
	CHECK(pg_poll() >= 0);
	mt_set_lat(1000000);
	reads_on(b, 2820, 4, 0);
	reads_on(c, 2824, 4, 0);
	mt_engine_step(g_md_now / 1000);
	mt_disable();		/* B (qid 2) detaches first: early R_DETACHED; C (qid 3) last: final fetch, CLOSED */
	mt_set_lat(2);
	g_cb_hook = hook_resub27;
	base = g_cb_total;
	CHECK(pg_poll() == -ENXIO);	/* both members failed (R4: once) */
	g_cb_hook = NULL;
	CHECK(g_cb_total == base + 16 && g_disc_cb_qid[2] == 1 && g_disc_cb_qid[3] == 1);
	CHECK(g->gr[0].closed == 1 && IQ(b)->state == NVME_IAU_RT_GONE && IQ(c)->state == NVME_IAU_RT_GONE);
	CHECK(mt_rings() == 0 && b->queue_depth == 0 && c->queue_depth == 0);
	for (i = 2820; i < 2828; i++) {
		CHECK(g_io[i].ncb == 1 && g_io[i].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
		CHECK(g_io[i + 10].ncb == 1 && g_io[i + 10].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
		CHECK(g_io[i + 10].cpl.status.dnr == 1 && g_io[i + 10].cpl.cid == IAU_TILE_TAG_NONE && mt_seen(i + 10)->n == 0);
	}
	/* C rejoins (the application disconnects it first): the closed ring is reset (fresh positions) and bound anew */
	hdisconnect(c);
	CHECK(hconnect(c) == 0 && IQ(c)->state == NVME_IAU_RT_ACTIVE && !g->gr[0].closed && mt_rings() == 1);
	CHECK(g->gcb->ring[0].d_head == 0 && g->gcb->db[0].d_tail == 0 && g->gcb->ring[0].r_consumed == 0);
	reads_on(c, 2840, 8, 0);
	gpump(g_cb_total + 8);
	hfree(b);
	hfree(c);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
	check_no_ssd_db();
}

/* 28 (rev 1 case 26): the group destroy refuses while a member is left (-EBUSY, DV11), then succeeds;
 * IAU_TILE_GROUP_END stray=0 at every leave */
static void
case_group_destroy(void)
{
	struct spdk_nvme_qpair *a, *b;

	setup_group(2, 1024);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	reads_on(a, 2900, 4, 0);
	reads_on(b, 2910, 4, 0);
	gpump(8);
	CHECK(pg_destroy() == -EBUSY);
	hfree(a);
	CHECK(pg_destroy() == -EBUSY);
	/* B removed from the poll group but not deleted: the generic lists are empty, B is still a member (its route
	 * bound, its records consumed by the group) -> still -EBUSY (stock alone would destroy the group under it) */
	hdisconnect(b);
	CHECK(pg_remove(b) == 0 && STAILQ_EMPTY(&g_tg->connected_qpairs) && STAILQ_EMPTY(&g_tg->disconnected_qpairs));
	CHECK(pg_destroy() == -EBUSY);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
	CHECK(stderr_lines("IAU_TILE_GROUP_END", NULL) == 2 && stderr_lines("IAU_TILE_GROUP_END", " stray=0 ", NULL) == 2);
	/* the cumulative group counters at each leave: 8 IO records, then each ring's CLOSED DETACHED */
	CHECK(stderr_lines("IAU_TILE_GROUP_END", " records=9 ", NULL) == 1 && stderr_lines("IAU_TILE_GROUP_END", " records=10 ",
			NULL) == 1);
}

/* 29 (rev 2 I6, A3): during the attention pass a callback deletes another member that is on the pass's local list
 * (the LAST one): no use after free (the ASan build), every member called at most once, and a later attn() is not
 * lost (the local list's head was the one unlinked from) */
static void
hook_disc_29(struct spdk_nvme_qpair *qp)
{
	if (qp->id == 5 && IQ(qp)->g->in_member_pass && g_fail_cb == 0) {
		g_fail_cb++;	/* B's R4 report from the attention pass (B already DISCONNECTED by check_enabled()) */
		CHECK(IQ(g_qps[3])->in_attn && IQ(g_qps[3])->attn_list != &GG(g_qps[3])->attn);	/* on the local list */
		CHECK(TAILQ_NEXT(IQ(g_qps[3]), attn_link) == NULL);	/* its last element */
		hfree_api(g_qps[3]);	/* synchronous: no pass's in_completion_context is set here */
		CHECK(g_freed[3] == 1);
	}
}

static void
case_group_attn_list(void)
{
	struct spdk_nvme_qpair *a, *b, *c, *d;
	struct nvme_iau_group *g;
	uint64_t calls;
	uint32_t i;
	int64_t rc;

	setup_group(1, 4096);
	setup_ctrlr2();
	a = gmember(NULL, 1, false);
	d = gmember(NULL, 2, false);
	c = gmember(NULL, 3, false);
	b = gmember(&g_pc2->ctrlr, 5, false);
	g = GG(a);
	CHECK(pg_poll() == 0 && TAILQ_EMPTY(&g->attn));
	mt_set_lat(1000000);
	for (i = 0; i < NTR + 2; i++) {
		CHECK(gen_submit(b, 3000 + i) == 0);	/* B queued first: attention list [B ... */
	}
	for (i = 0; i < NTR + 2; i++) {
		CHECK(gen_submit(c, 3300 + i) == 0);	/* ... C] */
	}
	CHECK(TAILQ_FIRST(&g->attn) == IQ(b) && TAILQ_LAST(&g->attn, nvme_iau_qlist) == IQ(c));
	mt_engine_step(g_md_now / 1000);
	mt_select(1);
	mt_disable();	/* B detached on ACTIVE */
	mt_select(0);
	mt_set_lat(2);
	g_disc_hook = hook_disc_29;
	calls = g->attn_calls;
	rc = pg_poll();
	CHECK(rc == -ENXIO && g_fail_cb == 1 && g->attn_calls == calls + 1);	/* B once; C deleted before its turn */
	CHECK(g_freed[3] == 1 && g->n_members == 3 && TAILQ_EMPTY(&g->dead));
	for (i = 0; i < NTR + 2; i++) {
		CHECK(g_io[3300 + i].ncb == 1);	/* C's in flight aborted by its delete, its queued ones by the free */
	}
	/* a later attn() on the group list is not lost: D starves, and group polls resubmit its queue */
	for (i = 0; i < NTR + 4; i++) {
		CHECK(gen_submit(d, 3600 + i) == 0);
	}
	CHECK(IQ(d)->in_attn && IQ(d)->attn_list == &g->attn && TAILQ_FIRST(&g->attn) == IQ(d));
	for (i = 0; i < 100000 && (g_queued[2] != 0 || d->queue_depth != 0); i++) {
		step();
		CHECK(pg_poll() >= 0);
	}
	CHECK(g_queued[2] == 0 && d->queue_depth == 0);
	for (i = 0; i < NTR + 4; i++) {
		CHECK(g_io[3600 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[3600 + i].cpl));
	}
	g_disc_hook = NULL;
	hfree(b);
	hfree(a);
	hfree(d);
	CHECK(pg_destroy() == 0);
}

/* 30 (rev 2): a direct poll runs the attention pass, so a deferred delete happens before it returns: B's own
 * callback (delivered by A's direct poll) frees B */
static void
hook_free_30(struct io_ctx *c)
{
	uint32_t id = (uint32_t)(c - g_io);

	if (id == 3900 || id == 3910) {
		hfree_api(c->qp);
		CHECK(c->qp->delete_after_completion_context == 1);
	}
}

static void
case_group_direct_attn(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint64_t calls;
	uint32_t i;

	setup_group(1, 2048);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	reads_on(b, 3900, 1, 0);
	reads_on(a, 3901, 1, 0);
	for (i = 0; i < 6; i++) {
		step();
	}
	g_cb_hook = hook_free_30;
	calls = g->attn_calls;
	CHECK(spdk_nvme_qpair_process_completions(a, 0) == 1);
	g_cb_hook = NULL;
	CHECK(g_freed[2] == 1 && g->n_members == 1 && g->attn_calls == calls + 1);	/* before A's direct poll returned */
	CHECK(TAILQ_EMPTY(&g->dead) && TAILQ_EMPTY(&g->attn));
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 31 (A2): a member's own callback frees it inside its direct poll: the poll's attention pass skips the polled
 * member (its generic call is the outer one), which deletes it after the transport returns; B is untouched */
static void
case_group_direct_self(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint64_t calls;
	uint32_t i;

	setup_group(1, 2048);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	reads_on(a, 3910, 1, 0);
	reads_on(b, 3911, 1, 0);
	for (i = 0; i < 6; i++) {
		step();
	}
	calls = g->attn_calls;
	g_cb_hook = hook_free_30;
	CHECK(spdk_nvme_qpair_process_completions(a, 0) == 1);
	g_cb_hook = NULL;
	CHECK(g_freed[1] == 1 && g->n_members == 1);	/* freed by its generic call, after the transport returned */
	CHECK(g->attn_calls == calls && TAILQ_EMPTY(&g->dead));	/* the pass skipped it */
	CHECK(g_io[3911].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[3911].cpl));	/* B's record came with A's poll */
	reads_on(b, 3912, 4, 0);
	gpump(g_cb_total + 4);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 32 (A2): a FAILED member with a deferred delete in a group pass: controller 2's C detaches (records on the ring
 * it shares with A); C's own callback frees it inside the group pass (deferred: the poll group's
 * in_completion_context); the attention pass's generic call deletes it, so no disconnected_qpair_cb and no -ENXIO;
 * its destroy waits for the pass end; A keeps completing */
static void
hook_free_32(struct io_ctx *c)
{
	if (c - g_io == 3200) {
		hfree_api(c->qp);
		CHECK(c->qp->delete_after_completion_context == 1);
	}
}

static void
case_group_failed_deferred(void)
{
	struct spdk_nvme_qpair *a, *c;
	struct nvme_iau_group *g;
	uint64_t calls;
	int64_t rc;

	setup_group(1, 2048);
	setup_ctrlr2();
	a = gmember(NULL, 1, false);
	c = gmember(&g_pc2->ctrlr, 6, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	mt_set_lat(1000000);
	reads_on(c, 3200, 2, 0);
	mt_engine_step(g_md_now / 1000);
	mt_select(1);
	mt_disable();
	mt_select(0);
	mt_set_lat(2);
	g_disc_hook = hook_disc_r4;
	g_cb_hook = hook_free_32;
	calls = g->attn_calls;
	rc = pg_poll();
	g_cb_hook = NULL;
	CHECK(rc == 2 && g_fail_cb == 0 && g_disc_cb == 0);	/* deleted, not failed; its two (cold) deliveries counted */
	CHECK(g_freed[6] == 1 && g->n_members == 1 && g->attn_calls == calls + 1 && TAILQ_EMPTY(&g->dead));
	CHECK(g_io[3200].ncb == 1 && g_io[3201].ncb == 1);
	CHECK(g_io[3201].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	reads_on(a, 3210, 4, 0);
	gpump(g_cb_total + 4);
	g_disc_hook = NULL;
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
	(void)c;
}

/* 33 (P4.8, the per-record injection test): an injection armed on member B of a shared ring injects B's records
 * only (A's on the same ring stay inline); one armed from inside B's callback applies from B's next record of the
 * same pass (the shared pass tests err_cmd_head per record, as stock nvme_complete_request(); a private pass
 * applies it from the next pass, DV20) */
static void
hook_free_3440(struct io_ctx *c)
{
	if (c - g_io == 3440) {
		hfree_api(c->qp);	/* g_ec stays on its err_cmd_head (the stub nvme_qpair_deinit() frees nothing) */
	}
}

static void
case_group_inject(void)
{
	struct spdk_nvme_qpair *a, *b;
	uint32_t i;

	setup_group(1, 2048);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	CHECK(pg_poll() == 0);
	memset(&g_ec, 0, sizeof(g_ec));
	g_ec.opc = SPDK_NVME_OPC_READ;
	g_ec.err_count = 2;
	g_ec.status.sct = SPDK_NVME_SCT_MEDIA_ERROR;
	g_ec.status.sc = SPDK_NVME_SC_UNRECOVERED_READ_ERROR;
	TAILQ_INSERT_TAIL(&b->err_cmd_head, &g_ec, link);
	for (i = 0; i < 3; i++) {
		mt_set_lat_id(3400 + i, 1 + i);
		mt_set_lat_id(3410 + i, 1 + i);
	}
	reads_on(a, 3400, 3, 0);
	reads_on(b, 3410, 3, 0);
	for (i = 0; i < 10; i++) {
		step();
	}
	CHECK(pg_poll() == 6);
	for (i = 0; i < 3; i++) {
		CHECK(g_io[3400 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[3400 + i].cpl));
		CHECK(g_io[3410 + i].ncb == 1 && g_io[3410 + i].cpl.cdw0 == mt_cdw0(g_io[3410 + i].cpl.cid));
		CHECK((g_io[3410 + i].cpl.status.sc == SPDK_NVME_SC_UNRECOVERED_READ_ERROR) == (i < 2));
	}
	CHECK(g_ec.err_count == 0);
	TAILQ_REMOVE(&b->err_cmd_head, &g_ec, link);
	/* armed inside B's first callback of a pass */
	g_ec.err_count = 10;
	g_arm_at = 3420;
	g_cb_hook = hook_arm;
	for (i = 0; i < 3; i++) {
		mt_set_lat_id(3420 + i, 1 + i);
	}
	mt_set_lat_id(3430, 5);
	reads_on(b, 3420, 3, 0);
	reads_on(a, 3430, 1, 0);
	for (i = 0; i < 10; i++) {
		step();
	}
	CHECK(pg_poll() == 4);
	g_cb_hook = NULL;
	CHECK(g_arm_at == UINT32_MAX && !spdk_nvme_cpl_is_error(&g_io[3420].cpl));
	CHECK(g_io[3421].cpl.status.sc == SPDK_NVME_SC_UNRECOVERED_READ_ERROR);
	CHECK(g_io[3422].cpl.status.sc == SPDK_NVME_SC_UNRECOVERED_READ_ERROR);
	CHECK(!spdk_nvme_cpl_is_error(&g_io[3430].cpl) && g_ec.err_count == 8);
	/* a callback on that generic path (injection armed: no inline completion) frees its qpair: deleted by the same
	 * poll's attention pass */
	reads_on(b, 3440, 1, 0);
	for (i = 0; i < 6; i++) {
		step();
	}
	g_cb_hook = hook_free_3440;
	CHECK(pg_poll() == 1);
	g_cb_hook = NULL;
	CHECK(g_io[3440].cpl.status.sc == SPDK_NVME_SC_UNRECOVERED_READ_ERROR && g_freed[2] == 1);
	CHECK(GG(a)->n_members == 1 && TAILQ_EMPTY(&GG(a)->dead));
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 34 (P4.8; fix m3, R21): a member whose Delete I/O SQ fails ends LOST: its route stays held (no Delete I/O CQ,
 * so the target keeps its member and reservation) and, its ring still bound, the ring is tainted (the group's
 * memory kept); the next join skips the held route. The controller's disable then closes the ring (CLOSED): no
 * engine ring is bound any more, so the taint ends; the rejoin resets the ring and the held route is free again */
static void
case_group_held_tainted(void)
{
	struct spdk_nvme_qpair *a, *x, *d, *e;
	struct nvme_iau_group *g;
	uint32_t i;

	setup_group(1, 2048);
	a = gmember(NULL, 1, false);
	x = gmember(NULL, 2, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	mt_fail_next_delete_sq();
	g_nvme_iau_drain_us = 2000;
	hfree(x);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	mt_vanish(2);	/* the model target lets go of the SSD queue memory the host freed (the LOST hazard, m4) */
	CHECK(stderr_lines("IAU_TILE_LOST qid=2 ", NULL) == 1 && ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 2) < 0);
	CHECK(g->route_held[1] == 1 && g->gr[0].tainted == 1 && g->keep);
	CHECK(stderr_lines("IAU_TILE_GROUP_END", " kept=1 ", NULL) == 1);
	d = gmember(NULL, 3, false);
	CHECK(IQ(d)->route == 2 && mt_bound(3));	/* not the held route 1 (a real target still has its member bound) */
	reads_on(d, 3500, 4, 0);
	reads_on(a, 3510, 4, 0);
	gpump(g_cb_total + 8);
	for (i = 0; i < 4; i++) {
		CHECK(!spdk_nvme_cpl_is_error(&g_io[3500 + i].cpl) && !spdk_nvme_cpl_is_error(&g_io[3510 + i].cpl));
	}
	mt_disable();	/* every SQ of the controller detaches: the last one CLOSED */
	for (i = 0; i < 4 && !g->gr[0].closed; i++) {
		(void)pg_poll();
	}
	CHECK(g->gr[0].closed && IQ(d)->state == NVME_IAU_RT_GONE && IQ(a)->state == NVME_IAU_RT_GONE);
	CHECK(!g->gr[0].tainted && !g->keep);	/* m3 */
	hdisconnect(d);
	CHECK(hconnect(d) == 0 && IQ(d)->state == NVME_IAU_RT_ACTIVE && !g->gr[0].closed && g->route_held[1] == 0);
	e = gmember(NULL, 4, false);
	CHECK(IQ(e)->route == 1 && mt_bound(4));	/* R21: the formerly held route, after the reset */
	reads_on(d, 3520, 4, 0);
	reads_on(e, 3530, 4, 0);
	gpump(g_cb_total + 8);
	for (i = 0; i < 4; i++) {
		CHECK(!spdk_nvme_cpl_is_error(&g_io[3520 + i].cpl) && !spdk_nvme_cpl_is_error(&g_io[3530 + i].cpl));
	}
	hfree(d);
	hfree(e);
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs - g_allocs_base == 1);	/* only the LOST member's echo slab (its DMA kept) */
}

/* 35 (P4.8, D12): an asynchronous connect of a group member is driven by the attention pass (its generic call runs
 * the CONNECTING state machine on the admin queue, then check_enabled()); a failed asynchronous connect (Create
 * I/O SQ refused: DISCONNECTED on the connected list, which stock's disconnected loop never walks) is reported to
 * disconnected_qpair_cb once and fails that one group poll, as stock's connected loop reports every rc < 0; a
 * later synchronous reconnect works */
static void
case_group_async_connect(void)
{
	struct spdk_nvme_qpair *a, *b, *c;
	uint32_t i;
	int64_t rc, enxio = 0;

	setup_group(1, 4096);
	a = gmember(NULL, 1, false);
	CHECK(pg_poll() == 0);
	b = hcreate(2, QS, NREQ, false);
	CHECK(b != NULL);
	nvme_qpair_set_state(b, NVME_QPAIR_DISCONNECTED);
	CHECK(pg_add(b) == 0);
	nvme_qpair_set_state(b, NVME_QPAIR_CONNECTING);	/* async: nobody busy-waits */
	CHECK(g_ops.ctrlr_connect_qpair(b->ctrlr, b) == 0);
	pg_to_connected(b);
	CHECK(IQ(b)->in_attn);
	for (i = 0; i < 50 && nvme_qpair_get_state(b) != NVME_QPAIR_ENABLED; i++) {
		step();
		CHECK(pg_poll() == 0);
	}
	CHECK(nvme_qpair_get_state(b) == NVME_QPAIR_ENABLED && IQ(b)->state == NVME_IAU_RT_ACTIVE && mt_bound(2));
	reads_on(b, 3600, 4, 0);
	gpump(g_cb_total + 4);
	/* the failure */
	c = hcreate(3, QS, NREQ, false);
	CHECK(c != NULL);
	nvme_qpair_set_state(c, NVME_QPAIR_DISCONNECTED);
	CHECK(pg_add(c) == 0);
	mt_fail_next_create_sq();
	nvme_qpair_set_state(c, NVME_QPAIR_CONNECTING);
	CHECK(g_ops.ctrlr_connect_qpair(c->ctrlr, c) == 0);
	pg_to_connected(c);
	for (i = 0; i < 120; i++) {
		step();
		rc = pg_poll();
		CHECK(rc >= 0 || rc == -ENXIO);
		enxio += rc == -ENXIO;
	}
	CHECK(nvme_qpair_get_state(c) == NVME_QPAIR_DISCONNECTED && !mt_sq_exists(3));
	CHECK(g_disc_cb_qid[3] == 1 && enxio == 1 && g_disc_cb_qid[1] == 0 && g_disc_cb_qid[2] == 0);
	CHECK(hconnect(c) == 0 && IQ(c)->state == NVME_IAU_RT_ACTIVE);
	reads_on(c, 3610, 4, 0);
	gpump(g_cb_total + 4);
	hfree(a);
	hfree(b);
	hfree(c);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 36 (P4.8; fix I2): failures seen inside a DIRECT poll's attention pass (it has no disconnected_qpair_cb). (a) B of
 * controller 2 detaches while the application polls A directly: B's call runs check_enabled(), which moves the
 * failed non-PCIe B to the disconnected list, so the next group poll's stock disconnected loop reports it and the
 * attention pass does not call back a second time (I2), nor fail the poll. (b) C's asynchronous connect fails during
 * a direct poll of A: C stays DISCONNECTED on the connected list, unseen by stock's disconnected loop, so the next
 * group poll reports it once (-ENXIO) */
static void
case_group_direct_failure(void)
{
	struct spdk_nvme_qpair *a, *b, *c;
	struct nvme_iau_group *g;
	uint32_t i;

	setup_group(1, 2048);
	setup_ctrlr2();
	a = gmember(NULL, 1, false);
	b = gmember(&g_pc2->ctrlr, 5, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	mt_select(1);
	mt_disable();
	mt_select(0);
	reads_on(a, 3700, 2, 0);
	for (i = 0; i < 6; i++) {
		step();
	}
	CHECK(spdk_nvme_qpair_process_completions(a, 0) == 2);	/* B's DETACHED consumed here too */
	CHECK(IQ(b)->state == NVME_IAU_RT_GONE && IQ(b)->fail_report == 1 && IQ(b)->in_attn && g_disc_cb == 0);
	CHECK(nvme_qpair_get_state(b) == NVME_QPAIR_DISCONNECTED && b->poll_group_tailq_head == &g_tg->disconnected_qpairs);
	g_disc_hook = hook_disc_r4;
	CHECK(pg_poll() >= 0 && g_fail_cb == 0 && g_disc_cb_qid[5] == 1 && IQ(b)->fail_report == 0);	/* stock's loop */
	CHECK(pg_poll() >= 0 && g_fail_cb == 0 && g_disc_cb_qid[5] == 2);
	/* (b) */
	c = hcreate(3, QS, NREQ, false);
	CHECK(c != NULL);
	nvme_qpair_set_state(c, NVME_QPAIR_DISCONNECTED);
	CHECK(pg_add(c) == 0);
	mt_fail_next_create_sq();
	nvme_qpair_set_state(c, NVME_QPAIR_CONNECTING);
	CHECK(g_ops.ctrlr_connect_qpair(c->ctrlr, c) == 0);
	pg_to_connected(c);
	for (i = 0; i < 100 && IQ(c)->fail_report == 0; i++) {
		step();
		CHECK(spdk_nvme_qpair_process_completions(a, 0) >= 0);	/* direct polls of A only */
	}
	CHECK(IQ(c)->fail_report == 1 && nvme_qpair_get_state(c) == NVME_QPAIR_DISCONNECTED);
	CHECK(c->poll_group_tailq_head == &g_tg->connected_qpairs && g_disc_cb_qid[3] == 0);
	CHECK(pg_poll() == -ENXIO && g_fail_cb == 1 && g_disc_cb_qid[3] == 1 && IQ(c)->fail_report == 0);
	CHECK(pg_poll() >= 0 && g_disc_cb_qid[3] == 1);	/* once */
	g_disc_hook = NULL;
	(void)g;
	CHECK(hconnect(c) == 0);	/* the application reconnects it */
	hfree(c);
	hfree(b);
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 37 (P4.8): deferred deletes outside the generic wrapper's reach. (a) A DISCONNECTED member (the application
 * disconnected B, then controller 2 detached it) frees itself from the callback of an aborted record (a cold
 * delivery) during the group pass: the wrapper would return -ENXIO before its own deferred free, so the attention
 * pass frees it directly. (b) A delete drain (A's) delivers C's record, whose callback frees D: deferred (the
 * drain sets the poll group's in_completion_context), and carried out at the end of that top-level drain (n3,
 * fix round 3: a flag-deferred free too) */
static uint32_t g_37_bad;
static void
hook_free_37(struct io_ctx *c)
{
	uint32_t id = (uint32_t)(c - g_io);

	if (id == 3800) {
		hfree_api(c->qp);
		g_37_bad += c->qp->delete_after_completion_context != 1;
	} else if (id == 3811) {
		hfree_api(g_qps[4]);
		g_37_bad += g_qps[4]->delete_after_completion_context != 1 || g_freed[4] != 0;
	}
}

static void
case_group_deferred_other_paths(void)
{
	struct spdk_nvme_qpair *a, *b, *c, *d;
	struct nvme_iau_group *g;
	uint32_t i;

	setup_group(1, 4096);
	setup_ctrlr2();
	a = gmember(NULL, 1, false);
	b = gmember(&g_pc2->ctrlr, 5, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	mt_set_lat(1000000);
	reads_on(b, 3800, 2, 0);
	mt_engine_step(g_md_now / 1000);
	hdisconnect(b);		/* FLUSHING, on the disconnected list */
	CHECK(IQ(b)->state == NVME_IAU_RT_FLUSHING && nvme_qpair_get_state(b) == NVME_QPAIR_DISCONNECTED);
	mt_select(1);
	mt_disable();
	mt_select(0);
	mt_set_lat(2);
	g_cb_hook = hook_free_37;
	CHECK(pg_poll() >= 0);
	CHECK(g_37_bad == 0 && g_freed[5] == 1 && g->n_members == 1 && TAILQ_EMPTY(&g->dead));
	CHECK(g_io[3800].ncb == 1 && g_io[3801].ncb == 1);
	/* (b) */
	c = gmember(NULL, 3, false);
	d = gmember(NULL, 4, false);
	CHECK(pg_poll() == 0);
	mt_set_lat_id(3810, 1000000);
	reads_on(a, 3810, 1, 0);
	reads_on(c, 3811, 1, 0);
	for (i = 0; i < 6; i++) {
		step();		/* C's record posted, nobody polls */
	}
	hfree(a);		/* its drain delivers C's record */
	/* fix round 3 (n3): the flag-deferred free of D is carried out at the end of A's top-level drain, so D is
	 * gone when free(A) returns (the hook saw it deferred) */
	CHECK(g_37_bad == 0 && g_io[3811].ncb == 1 && g_freed[4] == 1 && g->n_members == 1);
	(void)d;
	CHECK(g_io[3810].ncb == 1 && g_io[3810].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	g_cb_hook = NULL;
	hfree(c);
	CHECK(pg_destroy() == 0);
}

/* inject one record into ring k of g at the host's next slot (the engine of that ring gone: case 15's method) */
static void
inject(struct nvme_iau_group *g, uint32_t k, uint64_t w0, uint64_t w1, uint64_t w2, uint64_t w3, uint32_t nth)
{
	struct nvme_iau_ring *r = &g->ring[k];
	uint32_t idx = r->r_head;
	uint8_t ph = r->r_phase;

	while (nth-- != 0) {
		if (++idx == r->r_entries) {
			idx = 0;
			ph ^= 1;
		}
	}
	iau_tile_rec_publish(&r->r[idx], w0, w1, w2, w3, ph);
}

/* 38 (P4.8 fix I1, the reviewer's repro): A and B on one ring; 4 reads on A; the application disconnects A and
 * removes it from the poll group (its records leave the fast path: route_qp cleared); A's own IO callback frees A.
 * The cold path runs A's callbacks in A's own completion context, so the free is deferred and the attention pass
 * carries it out outside the ring pass: no use after free (san), not LOST, the ring not tainted, each IO once */
static void
hook_free_38(struct io_ctx *c)
{
	uint32_t id = (uint32_t)(c - g_io);

	if (id == 3800) {
		CHECK(c->qp->poll_group == NULL && c->qp->in_completion_context == 1);
		spdk_nvme_ctrlr_free_io_qpair(c->qp);
		CHECK(c->qp->delete_after_completion_context == 1 && g_freed[1] == 0);	/* deferred */
	} else if (id == 3810) {
		CHECK(g_qps[1]->poll_group == NULL && g_qps[1]->in_completion_context == 0);
		spdk_nvme_ctrlr_free_io_qpair(g_qps[1]);	/* case 39: another member's callback frees the removed A */
	}
}

static void
case_group_removed_self_free(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint32_t i;

	setup_group(1, 2048);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	for (i = 0; i < 4; i++) {
		mt_set_lat_id(3800 + i, 20 + i);
	}
	reads_on(a, 3800, 4, 0);
	mt_engine_step(g_md_now / 1000);
	hdisconnect(a);
	CHECK(pg_remove(a) == 0 && a->poll_group == NULL && g->route_qp[0] == NULL && g->route[0] == IQ(a));
	g_cb_hook = hook_free_38;
	for (i = 0; i < 400 && g_freed[1] == 0; i++) {
		step();
		CHECK(pg_poll() >= 0);
	}
	g_cb_hook = NULL;
	CHECK(g_freed[1] == 1 && g->n_members == 1 && TAILQ_EMPTY(&g->dead));
	for (i = 0; i < 4; i++) {
		CHECK(g_io[3800 + i].ncb == 1);
	}
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && !g->gr[0].tainted && !g->keep);
	reads_on(b, 3805, 4, 0);
	gpump(g_cb_total + 4);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 39 (P4.8 fix I1, the reviewer's repro): the removed A (2 reads in flight) is freed from B's IO callback, inside
 * the ring pass: A's poll_group is NULL, so the generic free runs, and the delete op, nested in the pass, defers
 * its drain, Delete I/O SQ / CQ and destroy to the attention pass of the same poll: not LOST, each IO once */
static void
case_group_removed_freed_by_other(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint32_t i;

	setup_group(1, 2048);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	reads_on(a, 3820, 2, 1000000);	/* they stay at the SSD */
	mt_engine_step(g_md_now / 1000);
	hdisconnect(a);
	CHECK(pg_remove(a) == 0);
	reads_on(b, 3810, 1, 0);
	for (i = 0; i < 6; i++) {
		step();
	}
	g_cb_hook = hook_free_38;
	CHECK(pg_poll() >= 1);
	g_cb_hook = NULL;
	CHECK(g_freed[1] == 1 && g->n_members == 1 && TAILQ_EMPTY(&g->dead));	/* A destroyed: not touched */
	CHECK(ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 1) >= 0);	/* the deferred delete ran to its end */
	CHECK(g_io[3820].ncb == 1 && g_io[3821].ncb == 1 && g_io[3820].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && !g->gr[0].tainted);
	reads_on(b, 3830, 4, 0);
	gpump(g_cb_total + 4);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 40 (P4.8 fix m3, R12, R30): the ring's only member ends LOST (its Delete I/O SQ fails: the ring stays bound, so it
 * is tainted); the model target lets go (the engine ring unbound, as a real target's later disable does). Its late
 * records are strays (R12); its CLOSED R_DETACHED, arriving after it left, closes the ring and ends the taint (m3);
 * the next member gets the formerly held route on the reset ring (R21). A record of route 0x100 is a stray, never
 * route 0's (R30) */
static void
case_group_lost_ring_closes_later(void)
{
	struct spdk_nvme_qpair *y, *z;
	struct nvme_iau_group *g;
	uint64_t s0, qd, nor, cbs;

	setup_group(1, 2048);
	y = gmember(NULL, 1, false);
	g = GG(y);
	CHECK(pg_poll() == 0);
	reads_on(y, 3840, 2, 0);
	gpump(g_cb_total + 2);
	mt_fail_next_delete_sq();
	g_nvme_iau_drain_us = 2000;
	hfree(y);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	mt_vanish(1);
	CHECK(stderr_lines("IAU_TILE_LOST qid=1 ", NULL) == 1 && g->gr[0].tainted && g->keep && g->route_held[0]);
	/* R12 */
	s0 = g->stray;
	cbs = g_cb_total;
	inject(g, 0, 0xBAD, 0xBAD0, 0, iau_tile_w3(0, 0, 0, 0), 0);
	inject(g, 0, 0xBAD, 0xBAD1, iau_tile_w2(0, IAU_TILE_R_ABORTED, 0, 0),
	       iau_tile_w3(0, 0, 3, iau_tile_status(0, SPDK_NVME_SC_ABORTED_SQ_DELETION, true)), 1);
	CHECK(pg_poll() == 0 && g->stray == s0 + 2 && g_cb_total == cbs);
	/* m3 */
	inject(g, 0, 0, 0, iau_tile_w2(0, IAU_TILE_R_DETACHED, 0, IAU_TILE_RF_CLOSED),
	       iau_tile_w3(0, 0, IAU_TILE_TAG_NONE, IAU_TILE_MARK_STATUS), 0);
	CHECK(pg_poll() == 0 && g->stray == s0 + 2 && g->gr[0].closed && !g->gr[0].tainted && !g->keep);
	/* R21 + the reset */
	z = gmember(NULL, 2, false);
	CHECK(IQ(z)->route == 0 && mt_bound(2) && !g->gr[0].closed && IQ(z)->gen == iau_tile_member_gen_next(1));
	reads_on(z, 3850, 4, 0);
	gpump(g_cb_total + 4);
	/* R30: the engine let go again; a fast record of route 0x100 is a stray, not route 0's */
	mt_vanish(2);
	qd = z->queue_depth;
	nor = z->num_outstanding_reqs;
	cbs = g_cb_total;
	inject(g, 0, 0, 0, 0, iau_tile_w3(0, 0x100, 0, 0), 0);
	CHECK(pg_poll() == 0 && g->stray == s0 + 3 && z->queue_depth == qd && z->num_outstanding_reqs == nor);
	CHECK(g_cb_total == cbs);
	inject(g, 0, 0, 0, iau_tile_w2(0, IAU_TILE_R_DETACHED, 0, IAU_TILE_RF_CLOSED),
	       iau_tile_w3(0, 0, IAU_TILE_TAG_NONE, IAU_TILE_MARK_STATUS), 0);
	CHECK(pg_poll() == -ENXIO && IQ(z)->state == NVME_IAU_RT_GONE && g->gr[0].closed);
	hfree(z);	/* its SQ is gone at the model: drained (GONE, closed), no Delete I/O CQ, not LOST */
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 1);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs - g_allocs_base == 1);	/* y's echo slab */
}

/* 41 (P4.8 fix I3: M05 / M35 / R25 live): a member deleted inside its OWN generic call. B uses every credit and has
 * one more request, queued; the application aborts that one (it moves to aborting_queued_req). B's attention call
 * returns 0 (no free credit), so stock completes the aborting request after the transport poll, outside the
 * completion context; its callback frees B synchronously, inside B's own generic call. The pass must not touch B
 * after that call (attn_cur), and B's destroy waits for the pass end */
static void
hook_free_41(struct io_ctx *c)
{
	if (c - g_io == 3960) {
		CHECK(c->cpl.status.sc == SPDK_NVME_SC_ABORTED_BY_REQUEST && c->qp->in_completion_context == 0);
		hfree_api(c->qp);
		CHECK(g_freed[2] == 1);	/* immediate: no completion context is set here */
	}
}

static void
case_group_free_inside_own_call(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	struct nvme_request *req;
	uint32_t i;

	setup_group(1, 4096);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	mt_set_lat(1000000);
	for (i = 0; i < NTR; i++) {
		CHECK(gen_submit(b, 3700 + i) == 0);
	}
	CHECK(gen_submit(b, 3960) == 0 && g_queued[2] == 1 && IQ(b)->in_attn);
	req = STAILQ_FIRST(&b->queued_req);
	STAILQ_REMOVE_HEAD(&b->queued_req, stailq);
	STAILQ_INSERT_TAIL(&b->aborting_queued_req, req, stailq);	/* nvme_qpair_abort_queued_reqs_with_cbarg() */
	mt_engine_step(g_md_now / 1000);
	mt_set_lat(2);
	g_cb_hook = hook_free_41;
	CHECK(pg_poll() >= 0);
	g_cb_hook = NULL;
	CHECK(g_freed[2] == 1 && g->n_members == 1 && TAILQ_EMPTY(&g->dead) && TAILQ_EMPTY(&g->attn));
	CHECK(g->attn_cur == NULL && g_io[3960].ncb == 1);
	for (i = 0; i < NTR; i++) {
		CHECK(g_io[3700 + i].ncb == 1 && g_io[3700 + i].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	}
	reads_on(a, 3970, 4, 0);
	gpump(g_cb_total + 4);
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 42 (P4.8 fix I3: M06 live): controller 2 is removed (is_failed, is_removed). B's attention call takes stock's
 * removed-controller exit: DESTROYING, every queued request aborted from a swapped-out list, then the transport's
 * abort_reqs. The first aborted callback frees B synchronously, inside that exit: B's destroy must wait for the
 * pass end, since stock goes on with the other queued requests and the transport call on B */
static void
hook_free_42(struct io_ctx *c)
{
	if (c - g_io == 4000 + NTR) {
		hfree_api(c->qp);
		CHECK(g_freed[5] == 1 && GG(g_qps[1])->in_member_pass && !TAILQ_EMPTY(&GG(g_qps[1])->dead));
	}
}

static void
case_group_removed_ctrlr_abort_path(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint32_t i;

	setup_group(1, 4096);
	setup_ctrlr2();
	a = gmember(NULL, 1, false);
	b = gmember(&g_pc2->ctrlr, 5, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	mt_set_lat(1000000);
	for (i = 0; i < NTR + 3; i++) {
		CHECK(gen_submit(b, 4000 + i) == 0);
	}
	CHECK(g_queued[5] == 3 && IQ(b)->in_attn);
	mt_engine_step(g_md_now / 1000);
	g_pc2->ctrlr.is_failed = true;
	g_pc2->ctrlr.is_removed = true;
	g_cb_hook = hook_free_42;
	CHECK(pg_poll() >= 0);
	g_cb_hook = NULL;
	mt_select(1);
	mt_vanish(5);	/* a removed device does no DMA: the model lets go of the queues the host freed */
	mt_select(0);
	CHECK(g_freed[5] == 1 && g->n_members == 1 && TAILQ_EMPTY(&g->dead));
	for (i = 0; i < NTR + 3; i++) {
		CHECK(g_io[4000 + i].ncb == 1);	/* in flight (the removed path) and queued (stock), once each */
	}
	mt_set_lat(2);
	reads_on(a, 4300, 4, 0);
	gpump(g_cb_total + 4);
	hfree(a);
	CHECK(pg_destroy() == 0);
}

/* 43 (P4.8 fix m2): a reconnect asked for inside a ring pass, of a route that is GONE but not drained, returns
 * -EBUSY (its drain cannot run nested), never LOST. B of controller 2 detaches; the callback of B's aborted record
 * resubmits on the still ACTIVE B (its descriptor follows the detach: an orphan record answers it later); A's record
 * in the same pass reconnects B: refused; once drained, B reconnects */
static int g_43_rc = 1;
static void
hook_43(struct io_ctx *c)
{
	uint32_t id = (uint32_t)(c - g_io);

	if (id == 4400) {
		CHECK(submit_io(c->qp, 4401, K_READ) == 0);
	} else if (id == 4410) {
		CHECK(IQ(g_qps[5])->state == NVME_IAU_RT_GONE && g_qps[5]->queue_depth == 1);
		g_43_rc = hconnect(g_qps[5]);
	}
}

static void
case_group_nested_reconnect(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint32_t i;

	setup_group(1, 2048);
	setup_ctrlr2();
	a = gmember(NULL, 1, false);
	b = gmember(&g_pc2->ctrlr, 5, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	reads_on(b, 4400, 1, 1000000);
	reads_on(a, 4410, 1, 4);
	mt_engine_step(g_md_now / 1000);
	mt_select(1);
	mt_disable();	/* B's aborted record and R_DETACHED now; A's record after them */
	mt_select(0);
	for (i = 0; i < 8; i++) {
		step();	/* A's completion posted as a record after B's */
	}
	g_cb_hook = hook_43;
	(void)pg_poll();
	g_cb_hook = NULL;
	CHECK(g_43_rc == -EBUSY && IQ(b)->state == NVME_IAU_RT_GONE && stderr_lines("IAU_TILE_LOST", NULL) == 0);
	CHECK(stderr_lines("IAU_TILE_RESET_REFUSED qid=5 ", NULL) == 1 && g_io[4410].ncb == 1);
	for (i = 0; i < 200 && g_io[4401].ncb == 0; i++) {
		step();
		(void)pg_poll();
	}
	CHECK(g_io[4401].ncb == 1 && g_io[4401].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION && b->queue_depth == 0);
	CHECK(hconnect(b) == 0 && IQ(b)->state == NVME_IAU_RT_ACTIVE);	/* drained now */
	reads_on(b, 4420, 2, 0);
	gpump(g_cb_total + 2);
	hfree(b);
	hfree(a);
	(void)g;
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 44 (P4.8 fix 2, N10): a LOST-kept member leaving a ring that is already CLOSED does not taint it (no engine ring
 * is bound to it): its memory is kept (a delete during a controller reset keeps it) but the next join resets the
 * ring without tripping group_ring_prep()'s assert. P4.10d: the kept delete is DV19 case 3's residual (a reset whose
 * disable never finishes within the drain bound: the delete cannot wait for it, the route ends LOST, reason=reset) */
static void
case_group_kept_leave_closed_ring(void)
{
	struct spdk_nvme_qpair *y, *z;
	struct nvme_iau_group *g;

	setup_group(1, 2048);
	y = gmember(NULL, 1, false);
	g = GG(y);
	CHECK(pg_poll() == 0);
	reads_on(y, 4500, 2, 0);
	gpump(g_cb_total + 2);
	mt_disable();	/* y, the ring's only member: CLOSED */
	CHECK(pg_poll() == -ENXIO && g->gr[0].closed && IQ(y)->state == NVME_IAU_RT_GONE);
	reset_begin(g_pc, 0, 1);	/* the delete keeps its memory (no admin command): the disable hangs */
	g_nvme_iau_drain_us = 2000;
	hfree(y);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	CHECK(stderr_lines("IAU_TILE_RESET_DISABLE qid=1 done=0 ", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_LOST qid=1 n=0 reason=reset", NULL) == 1);
	g_dis[0].hang = 0;
	reset_disable_wait(g_pc);
	reset_reconnect(g_pc);
	g_pc->ctrlr.is_resetting = false;
	CHECK(stderr_lines("IAU_TILE_GROUP_END", " kept=1 ", NULL) == 1);
	CHECK(!g->gr[0].tainted && !g->keep);	/* N10 */
	z = gmember(NULL, 2, false);
	CHECK(IQ(z)->state == NVME_IAU_RT_ACTIVE && !g->gr[0].closed && mt_bound(2));
	reads_on(z, 4510, 4, 0);
	gpump(g_cb_total + 4);
	hfree(z);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs - g_allocs_base == 1);	/* y's kept echo slab */
}

/* 45 (P4.8 fix 2, N14): the TIMEOUT path of a member removed from its poll group: its timeout callback runs in the
 * qpair's own completion context, so the free it asks for is deferred like any cold-path callback's, and the
 * attention pass carries it out */
static uint32_t g_tmo_calls, g_tmo_bad;
static void
tmo_cb_free(void *arg, struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_qpair *qp, uint16_t cid)
{
	(void)arg;
	(void)ctrlr;
	(void)cid;
	if (g_tmo_calls++ == 0) {
		g_tmo_bad += qp->in_completion_context != 1;
		spdk_nvme_ctrlr_free_io_qpair(qp);
		g_tmo_bad += qp->delete_after_completion_context != 1 || g_freed[qp->id] != 0;	/* deferred */
	}
}

static void
case_group_removed_timeout_free(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint32_t i;

	setup_group(1, 2048);
	g_pc->ctrlr.timeout_enabled = true;
	g_proc.timeout_cb_fn = tmo_cb_free;
	g_proc.timeout_io_ticks = 50000;	/* 50 us at the harness's 1 GHz ticks */
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	g = GG(a);
	CHECK(IQ(a)->tmo_us == 50);
	CHECK(pg_poll() == 0);
	reads_on(a, 4520, 1, 1000000);	/* it stays at the SSD past its timeout */
	mt_engine_step(g_md_now / 1000);
	hdisconnect(a);
	CHECK(pg_remove(a) == 0);
	for (i = 0; i < 400 && g_freed[1] == 0; i++) {
		step();
		CHECK(pg_poll() >= 0);
	}
	CHECK(g_tmo_calls >= 1 && g_tmo_bad == 0 && g_freed[1] == 1 && g->n_members == 1);
	CHECK(g_io[4520].ncb == 1 && g_io[4520].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);
	g_proc.timeout_cb_fn = NULL;
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 46 (P4.8 fix 2, n3, the reviewer's shape): a free nested in a TOP-LEVEL drain completes before that call
 * returns. The application frees A (top level); A's drain delivers B's record, whose callback frees the removed C:
 * its delete op, nested in the drain's pass, is deferred, and runs at the drain's end, so C is gone (Delete I/O CQ
 * sent, destroyed) when free(A) returns. Then "free all, then detach": nothing is left for a later poll, the group
 * destroys at once, and the controller can go */
static void
hook_free_46(struct io_ctx *c)
{
	if (c - g_io == 4610) {
		CHECK(g_qps[3]->poll_group == NULL);
		spdk_nvme_ctrlr_free_io_qpair(g_qps[3]);	/* synchronous generic free; the op defers (nested) */
		CHECK(g_freed[3] == 1 && GG(g_qps[1])->n_members == 3);
	} else if (c - g_io == 4620) {
		CHECK(g_qps[6]->poll_group == NULL);
		spdk_nvme_ctrlr_free_io_qpair(g_qps[6]);
		CHECK(g_freed[6] == 1 && GG(g_qps[2])->n_members == 3);	/* deferred: B, D and E */
	}
}

static void
case_group_free_in_toplevel_drain(void)
{
	struct spdk_nvme_qpair *a, *b, *c, *d, *e;
	struct nvme_iau_group *g;
	uint32_t i;

	setup_group(1, 4096);
	setup_ctrlr2();
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	c = gmember(NULL, 3, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	hdisconnect(c);
	CHECK(pg_remove(c) == 0);
	reads_on(b, 4610, 1, 0);
	for (i = 0; i < 6; i++) {
		step();	/* B's record posted, nobody polls */
	}
	g_cb_hook = hook_free_46;
	hfree(a);	/* top level: A's drain delivers B's record */
	g_cb_hook = NULL;
	CHECK(g_io[4610].ncb == 1 && g->n_members == 1);	/* A and C gone */
	CHECK(ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 3) >= 0 && ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 1) >= 0);
	/* (b) the same inside a reconnect's top-level drain: D (controller 2) is detached with its R_DETACHED not yet
	 * consumed; its reconnect drains the ring, B's record frees the removed E, which is gone when the reconnect
	 * returns */
	d = gmember(&g_pc2->ctrlr, 5, false);
	e = gmember(NULL, 6, false);
	CHECK(pg_poll() == 0);
	hdisconnect(e);
	CHECK(pg_remove(e) == 0);
	reads_on(b, 4620, 1, 0);
	mt_select(1);
	mt_disable();
	mt_select(0);
	for (i = 0; i < 6; i++) {
		step();
	}
	hdisconnect(d);	/* FLUSH; D's R_DETACHED is still in the ring */
	g_cb_hook = hook_free_46;
	CHECK(hconnect(d) == 0 && IQ(d)->state == NVME_IAU_RT_ACTIVE);
	g_cb_hook = NULL;
	CHECK(g_io[4620].ncb == 1 && g_freed[6] == 1 && g->n_members == 2);	/* E gone before the reconnect returned */
	CHECK(ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 6) >= 0);
	/* free all, then detach: nothing deferred is left for a later poll */
	hfree(d);
	hfree(b);
	CHECK(g->n_members == 0 && TAILQ_EMPTY(&g->attn) && TAILQ_EMPTY(&g->dead));
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
	(void)c;
}

/* 47 (P4.8 fix 2, n2 / R05b, the reviewer's shape): a reconnect asked for from a leftover's callback inside
 * close_ring(): the ring is already closed there (R05b: closed before the loop), and the reconnect, nested in the
 * pass, is refused before any drain or ring reset (-EBUSY, IAU_TILE_RESET_REFUSED reason=nested). Outside the pass it
 * resets the ring and rejoins */
static int g_47_rc = 1;
static uint32_t g_47_closed;
static void
hook_47(struct io_ctx *c)
{
	uint32_t id = (uint32_t)(c - g_io);

	if (id == 4710 && c->cpl.cid != IAU_TILE_TAG_NONE) {
		CHECK(submit_io(c->qp, 4711, K_READ) == 0);	/* A still ACTIVE: written after the final d_tail */
	} else if (id == 4711) {
		g_47_closed = GG(c->qp)->gr[0].closed;	/* inside close_ring()'s loop */
		g_47_rc = hconnect(c->qp);
	}
}

static void
case_group_reconnect_in_close_loop(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint64_t rh;

	setup_group(1, 2048);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	reads_on(a, 4710, 1, 1000000);
	reads_on(b, 4700, 1, 1000000);
	mt_engine_step(g_md_now / 1000);
	mt_disable();	/* A first (early R_DETACHED), B last (CLOSED) */
	g_cb_hook = hook_47;
	rh = g->ring[0].r_seq;
	(void)pg_poll();
	g_cb_hook = NULL;
	CHECK(g_io[4711].ncb == 1 && g_io[4711].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	CHECK(g_47_closed == 1 && g_47_rc == -EBUSY && g->gr[0].closed && g->ring[0].r_seq > rh);
	CHECK(stderr_lines("IAU_TILE_RESET_REFUSED qid=1 ", " reason=nested", NULL) == 1 && stderr_lines("IAU_TILE_LOST",
			NULL) == 0);
	CHECK(hconnect(a) == 0 && IQ(a)->state == NVME_IAU_RT_ACTIVE && !g->gr[0].closed);	/* outside: the reset */
	reads_on(a, 4720, 4, 0);
	gpump(g_cb_total + 4);
	hfree(a);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 48 (P4.8 fix 2, N06): a member removed from its poll group that reconnects and then fails is not the group's to
 * report: no disconnected_qpair_cb, no -ENXIO from the group poll */
static void
case_group_removed_reconnect_fail(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint32_t i;
	int64_t rc;

	setup_group(1, 2048);
	setup_ctrlr2();
	a = gmember(&g_pc2->ctrlr, 5, false);
	b = gmember(NULL, 1, false);
	g = GG(b);
	CHECK(pg_poll() == 0);
	mt_select(1);
	mt_disable();
	mt_select(0);
	CHECK(pg_poll() == -ENXIO && g_disc_cb_qid[5] == 1);	/* the first failure, A in the group */
	CHECK(pg_remove(a) == 0 && g->route_qp[IQ(a)->route] == NULL);
	CHECK(hconnect(a) == 0 && IQ(a)->state == NVME_IAU_RT_ACTIVE && a->poll_group == NULL);
	reads_on(a, 4800, 2, 0);
	for (i = 0; i < 200 && g_cbq[5] < 2; i++) {
		step();
		CHECK(pg_poll() >= 0);	/* its records come through the group, on the cold path */
	}
	CHECK(g_cbq[5] == 2 && !spdk_nvme_cpl_is_error(&g_io[4800].cpl));
	(void)gen_check_enabled(a);	/* its own first generic call: ENABLED */
	mt_select(1);
	mt_disable();	/* A fails again, outside the poll group */
	mt_select(0);
	for (i = 0; i < 4; i++) {
		rc = pg_poll();
		CHECK(rc >= 0);
	}
	CHECK(g_disc_cb_qid[5] == 1 && IQ(a)->state == NVME_IAU_RT_GONE);	/* N06: not reported by the group */
	CHECK(spdk_nvme_qpair_process_completions(a, 0) == -ENXIO);	/* its own poll sees it */
	hfree(a);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 49 (P4.8 fix round 3, the reviewer's RV46): A is removed from its poll group; A's record is delivered inside
 * C's TOP-LEVEL free (its drain); A's own callback frees A. cold_cb() runs it in A's own completion context, so
 * only the flag is set; the end of C's drain carries out that flag-deferred free, so A is gone when free(C)
 * returns */
static uint32_t g_rv46_freed;
static void
hook_rv46(struct io_ctx *c)
{
	if (c - g_io == 4900) {
		CHECK(c->qp->poll_group == NULL && c->qp->in_completion_context == 1);
		spdk_nvme_ctrlr_free_io_qpair(c->qp);
		g_rv46_freed = c->qp->delete_after_completion_context == 1 && g_freed[1] == 0;	/* deferred by the flag */
	}
}

static void
hook_rv46_self(struct io_ctx *c)
{
	if (c - g_io == 4910) {
		CHECK(c->qp->in_completion_context == 1);	/* its delete's drain */
		spdk_nvme_ctrlr_free_io_qpair(c->qp);
		CHECK(c->qp->delete_after_completion_context == 1);
	}
}

static void
case_group_rv46_flag_free_in_drain(void)
{
	struct spdk_nvme_qpair *a, *b, *c;
	struct nvme_iau_group *g;
	uint32_t i, a_deleted;

	setup_group(1, 4096);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	c = gmember(NULL, 3, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	reads_on(a, 4900, 1, 3);
	hdisconnect(a);
	CHECK(pg_remove(a) == 0);
	for (i = 0; i < 6; i++) {
		step();	/* A's record posted, nobody polls */
	}
	g_cb_hook = hook_rv46;
	hfree(c);	/* top level: C's drain delivers A's record on the cold path */
	g_cb_hook = NULL;
	a_deleted = g_freed[1] == 1 && ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 1) >= 0;
	printf("    RV46: freed-in-cb=%u a_deleted=%u n_members=%u\n", g_rv46_freed, a_deleted, g->n_members);
	CHECK(g_rv46_freed == 1 && a_deleted == 1 && g->n_members == 1 && g_io[4900].ncb == 1);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);
	/* (b) the member whose own delete is draining is skipped: B's IO, aborted in B's delete drain, frees B again
	 * from its callback (the flag only); B's delete finishes once */
	reads_on(b, 4910, 1, 1000000);
	mt_engine_step(g_md_now / 1000);
	g_cb_hook = hook_rv46_self;
	hfree(b);
	g_cb_hook = NULL;
	CHECK(g_freed[2] == 1 && g->n_members == 0 && g_io[4910].ncb == 1);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 50 (P4.8 fix round 3, the ABBA guard): at the end of C's top-level free (controller 1's lock held) a member D of
 * controller 2 has a flag-deferred free; controller 2's lock is held by a second thread, so it is only TRIED
 * (never waited for: no two controller locks nest in a blocking order) and D is left to a later attention pass
 * (DV23), which completes it once the lock is free. A blocking order would deadlock here (the watchdog) */
static volatile int g_hold;
static void *
th_hold_lock(void *arg)
{
	struct spdk_nvme_ctrlr *ctrlr = arg;

	CHECK(pthread_mutex_lock(&ctrlr->ctrlr_lock) == 0);
	__atomic_store_n(&g_hold, 1, __ATOMIC_RELEASE);
	while (__atomic_load_n(&g_hold, __ATOMIC_ACQUIRE) != 2) {
		usleep(100);
	}
	CHECK(pthread_mutex_unlock(&ctrlr->ctrlr_lock) == 0);
	return NULL;
}

static void
hook_free_50(struct io_ctx *c)
{
	if (c - g_io == 5000) {
		hfree_api(g_qps[5]);	/* D, a poll-group member: deferred by the tgroup's in_completion_context */
		CHECK(g_qps[5]->delete_after_completion_context == 1);
	}
}

static void
case_group_abba_trylock(void)
{
	struct spdk_nvme_qpair *b, *c, *d;
	struct nvme_iau_group *g;
	pthread_t th;
	uint32_t i;

	alarm(30);	/* a deadlock fails the case */
	setup_group(1, 4096);
	setup_ctrlr2();
	c = gmember(NULL, 1, false);
	d = gmember(&g_pc2->ctrlr, 5, false);
	b = gmember(NULL, 2, false);
	g = GG(c);
	CHECK(pg_poll() == 0);
	reads_on(b, 5000, 1, 0);
	for (i = 0; i < 6; i++) {
		step();
	}
	CHECK(pthread_create(&th, NULL, th_hold_lock, &g_pc2->ctrlr) == 0);
	while (__atomic_load_n(&g_hold, __ATOMIC_ACQUIRE) != 1) {
		usleep(100);
	}
	g_cb_hook = hook_free_50;
	hfree(c);	/* controller 1's lock held; D's controller is contended */
	g_cb_hook = NULL;
	CHECK(g_io[5000].ncb == 1 && g_freed[5] == 0 && d->delete_after_completion_context == 1 && g->n_members == 2);
	__atomic_store_n(&g_hold, 2, __ATOMIC_RELEASE);
	CHECK(pthread_join(th, NULL) == 0);
	for (i = 0; i < 64 && g_freed[5] == 0; i++) {
		CHECK(pg_poll() >= 0);	/* the sweep puts D on the attention list; the pass frees it */
	}
	CHECK(g_freed[5] == 1 && g->n_members == 1);
	hfree(b);
	CHECK(pg_destroy() == 0);
	alarm(0);
}

/* ------------------------------------------------------------------ P4.8e: the group-pass doorbell policy */

/* setup_group() with SPDK_IAU_DB_BATCH (NULL: unset, the default) */
static void
setup_group_db(uint32_t k, uint32_t entries, const char *db)
{
	alarm(60);	/* a chunk loop that does not end fails the case */
	if (db != NULL) {
		setenv("SPDK_IAU_DB_BATCH", db, 1);
	}
	setup_group(k, entries);
}

/* a burst: every callback of [base, base + n) observes the GCB doorbells and resubmits one READ (id + resub) on
 * qp_to (NULL: its own qpair), as perf's callbacks do; delay_cmd_submit members, so nothing is rung at submit */
static struct {
	uint32_t	base, n, resub, seen;
	uint32_t	db0[256], db1[256], order[256], rc0[256];
	struct spdk_nvme_qpair *to;
	struct nvme_iau_group *g;
	int		kind_raw_every;	/* every Nth resubmit is a RAW (0: none) */
	struct spdk_nvme_qpair *flush_qp;	/* disconnected (FLUSH) from the callback of index flush_at */
	uint32_t	flush_at;
} g_bu;

static void
hook_burst(struct io_ctx *c)
{
	uint32_t id = (uint32_t)(c - g_io), i;
	enum io_kind kind = K_READ;

	if (id < g_bu.base || id >= g_bu.base + g_bu.n) {
		return;
	}
	i = g_bu.seen++;
	CHECK(i < 256);
	g_bu.db0[i] = g_bu.g->gcb->db[0].d_tail;
	g_bu.db1[i] = g_bu.g->k > 1 ? g_bu.g->gcb->db[1].d_tail : 0;
	g_bu.rc0[i] = (uint32_t)g_bu.g->gcb->ring[0].r_consumed;
	g_bu.order[i] = id;
	if (g_bu.kind_raw_every != 0 && (i % (uint32_t)g_bu.kind_raw_every) == 0) {
		kind = K_RAW;
	}
	CHECK(submit_io(g_bu.to != NULL ? g_bu.to : c->qp, id + g_bu.resub, kind) == 0);
	if (g_bu.flush_qp != NULL && i == g_bu.flush_at) {
		hdisconnect(g_bu.flush_qp);	/* FLUSH: written and rung at once, mid-pass */
	}
}

/* n reads on qp from id (and n2 on qp2 from id2), all completed by the SSD and their records posted before the
 * next poll */
static void
burst_ready2(struct spdk_nvme_qpair *qp, uint32_t id, uint32_t n, struct spdk_nvme_qpair *qp2, uint32_t id2,
	     uint32_t n2)
{
	uint64_t r0 = mt_rstat(qp->id, "records_emitted"), r2 = qp2 != NULL ? mt_rstat(qp2->id, "records_emitted") : 0;
	uint32_t i;

	reads_on(qp, id, n, 1);
	if (qp2 != NULL) {
		reads_on(qp2, id2, n2, 1);
	}
	CHECK(pg_poll() == 0);	/* rings the delayed submits (delay_cmd_submit members) */
	for (i = 0; mt_rstat(qp->id, "records_emitted") - r0 < n ||
	     (qp2 != NULL && mt_rstat(qp2->id, "records_emitted") - r2 < n2); i++) {
		CHECK(i < 1000);
		step();
	}
}

static void
burst_ready(struct spdk_nvme_qpair *qp, uint32_t id, uint32_t n)
{
	burst_ready2(qp, id, n, NULL, 0, 0);
}

/* 51 (P4.8e): db_batch 8, one ring, a burst of 40 records whose callbacks resubmit: after every full chunk of 8
 * records the ring's doorbell is rung mid-pass (the 8 resubmitted descriptors reach the device then), 5 doorbells
 * in the pass; with SPDK_IAU_RCONS=1 each mid-pass doorbell publishes the records consumed so far (r_consumed);
 * the records are consumed and the descriptors written in the same order as with db_batch off (UINT32_MAX), where
 * the doorbell moves only at the pass end */
static void
case_group_db_mid_pass(void)
{
	struct spdk_nvme_qpair *a;
	struct nvme_iau_group *g;
	uint32_t i, t0, rc, order_on[40];
	uint64_t db0;

	setenv("SPDK_IAU_RCONS", "1", 1);
	setup_group_db(1, 2048, "8");
	a = gmember(NULL, 1, true);
	g = GG(a);
	CHECK(g->db_batch == 8 && stderr_lines("IAU_TILE_OPS tile=1 ", " db_batch=8", NULL) == 1);
	CHECK(pg_poll() == 0);
	burst_ready(a, 5100, 40);
	g_bu.base = 5100;
	g_bu.n = 40;
	g_bu.resub = 100;
	g_bu.g = g;
	g_cb_hook = hook_burst;
	t0 = g->gcb->db[0].d_tail;
	rc = (uint32_t)g->gcb->ring[0].r_consumed;
	CHECK(rc == g->ring[0].r_seq);
	db0 = g->doorbells;
	CHECK(pg_poll() == 40);
	CHECK(g_bu.seen == 40 && g->doorbells - db0 == 5);
	for (i = 0; i < 40; i++) {
		CHECK(g_bu.db0[i] == t0 + 8 * (i / 8));	/* rung at each chunk end, nowhere else */
		CHECK(g_bu.rc0[i] == rc + 8 * (i / 8));	/* RCONS: the chunks consumed before it */
		order_on[i] = g_bu.order[i];
	}
	CHECK(g->gcb->db[0].d_tail == t0 + 40 && g->ring[0].d_rung == g->ring[0].d_tail);
	gpump(g_cb_total + 40);	/* the 40 resubmits complete once each */
	/* the same burst with db_batch off */
	g->db_batch = UINT32_MAX;
	g_cb_hook = NULL;
	burst_ready(a, 5300, 40);
	g_bu.base = 5300;
	g_bu.seen = 0;
	g_cb_hook = hook_burst;
	t0 = g->gcb->db[0].d_tail;
	db0 = g->doorbells;
	rc = (uint32_t)g->gcb->ring[0].r_consumed;
	CHECK(pg_poll() == 40);
	CHECK(g_bu.seen == 40 && g->doorbells - db0 == 1);	/* the pass end only */
	for (i = 0; i < 40; i++) {
		CHECK(g_bu.db0[i] == t0 && g_bu.order[i] - 5300 == order_on[i] - 5100);	/* same record order */
		CHECK(g_bu.rc0[i] == rc);
	}
	g_cb_hook = NULL;
	gpump(g_cb_total + 40);
	for (i = 0; i < 40; i++) {
		CHECK(g_io[5100 + i].ncb == 1 && g_io[5200 + i].ncb == 1 && g_io[5300 + i].ncb == 1 && g_io[5400 + i].ncb == 1);
		CHECK(!spdk_nvme_cpl_is_error(&g_io[5200 + i].cpl) && !spdk_nvme_cpl_is_error(&g_io[5400 + i].cpl));
	}
	/* a direct poll (R3) chunks the same way, and its mid-pass doorbells count on the caller's stats (the
	 * qpair's), not the poll group's */
	g->db_batch = 8;
	burst_ready(a, 5500, 24);
	g_bu.base = 5500;
	g_bu.n = 24;
	g_bu.seen = 0;
	g_cb_hook = hook_burst;
	{
		struct spdk_nvme_pcie_stat own, *keep = nvme_pcie_qpair(a)->stat;
		uint64_t pg_db = g->stat->sq_mmio_doorbell_updates;

		memset(&own, 0, sizeof(own));
		nvme_pcie_qpair(a)->stat = &own;
		db0 = g->doorbells;
		CHECK(host_poll(a, 0) == 24);
		nvme_pcie_qpair(a)->stat = keep;
		CHECK(own.sq_mmio_doorbell_updates == 3 && g->doorbells - db0 == 3);
		CHECK(g->stat->sq_mmio_doorbell_updates == pg_db);
	}
	g_cb_hook = NULL;
	gpump(g_cb_total + 24);
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 52 (P4.8e): SPDK_IAU_DB_BATCH=0 is today's policy: db_batch=0 in IAU_TILE_OPS, no doorbell inside a pass, one at
 * its end */
static void
case_group_db_off(void)
{
	struct spdk_nvme_qpair *a;
	struct nvme_iau_group *g;
	uint32_t i, t0;
	uint64_t db0;

	setup_group_db(1, 2048, "0");
	a = gmember(NULL, 1, true);
	g = GG(a);
	CHECK(g->db_batch == UINT32_MAX && g_nvme_iau_cfg.db_batch == 0);
	CHECK(stderr_lines("IAU_TILE_OPS tile=1 ", " db_batch=0", NULL) == 1);
	CHECK(pg_poll() == 0);
	burst_ready(a, 5400, 64);
	g_bu.base = 5400;
	g_bu.n = 64;
	g_bu.resub = 100;
	g_bu.g = g;
	g_cb_hook = hook_burst;
	t0 = g->gcb->db[0].d_tail;
	db0 = g->doorbells;
	CHECK(pg_poll() == 64);
	g_cb_hook = NULL;
	CHECK(g->doorbells - db0 == 1 && g->gcb->db[0].d_tail == t0 + 64);
	for (i = 0; i < 64; i++) {
		CHECK(g_bu.db0[i] == t0);
	}
	gpump(g_cb_total + 64);
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 53 (P4.8e): K = 2, db_batch 4, a burst far larger than db_batch x K: 30 records on each ring; ring 0's callbacks
 * resubmit on ring 1's member and the reverse, so a chunk end of one ring rings the other's pending descriptors
 * too; doorbells in the pass <= K + K x floor(records / db_batch); every IO once */
static void
case_group_db_burst_k2(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint32_t i, t1, r = 60;
	uint64_t db0;

	setup_group_db(2, 2048, "4");
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	g = GG(a);
	CHECK(IQ(a)->ring == &g->ring[0] && IQ(b)->ring == &g->ring[1]);
	CHECK(pg_poll() == 0);
	burst_ready2(a, 5500, 30, b, 5530, 30);
	/* A's 30 (ring 0) resubmit on B (ring 1) */
	g_bu.base = 5500;
	g_bu.n = 30;
	g_bu.resub = 100;
	g_bu.to = b;
	g_bu.g = g;
	g_cb_hook = hook_burst;
	t1 = g->gcb->db[1].d_tail;
	db0 = g->doorbells;
	CHECK(pg_poll() == (int64_t)r);
	g_cb_hook = NULL;
	CHECK(g_bu.seen == 30);
	for (i = 0; i < 30; i++) {
		CHECK(g_bu.db1[i] == t1 + 4 * (i / 4));	/* ring 1 rung at ring 0's chunk ends */
	}
	CHECK(g->doorbells - db0 <= 2 + 2 * (r / 4) && g->doorbells - db0 >= 30 / 4);
	g_bu.to = NULL;
	gpump(g_cb_total + 30);
	for (i = 0; i < 30; i++) {
		CHECK(g_io[5500 + i].ncb == 1 && g_io[5530 + i].ncb == 1 && g_io[5600 + i].ncb == 1);
	}
	hfree(a);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 54 (P4.8e): a ring with exactly db_batch pending: 8 records, db_batch 8: the full chunk rings its 8 resubmitted
 * descriptors mid-pass and the next chunk finds nothing (one doorbell). A chunk equal to the ring's budget (64, one
 * member): the pass stops at the budget (the rest wait for the next pass) after its one mid-pass doorbell */
static void
case_group_db_exact(void)
{
	struct spdk_nvme_qpair *a;
	struct nvme_iau_group *g;
	uint32_t t0;
	uint64_t db0;

	setup_group_db(1, 2048, "8");
	a = gmember(NULL, 1, true);
	g = GG(a);
	CHECK(pg_poll() == 0);
	burst_ready(a, 5700, 8);
	g_bu.base = 5700;
	g_bu.n = 8;
	g_bu.resub = 100;
	g_bu.g = g;
	g_cb_hook = hook_burst;
	t0 = g->gcb->db[0].d_tail;
	db0 = g->doorbells;
	CHECK(pg_poll() == 8);
	CHECK(g->doorbells - db0 == 1 && g->gcb->db[0].d_tail == t0 + 8);
	g_cb_hook = NULL;
	gpump(g_cb_total + 8);
	/* db_batch == the ring's budget */
	g->db_batch = nvme_pcie_qpair(a)->max_completions_cap;
	CHECK(g->ring[0].budget == g->db_batch);
	burst_ready(a, 5900, 70);
	g_bu.base = 5900;
	g_bu.n = 70;
	g_bu.seen = 0;
	g_cb_hook = hook_burst;
	db0 = g->doorbells;
	CHECK(pg_poll() == 64 && g->doorbells - db0 == 1);	/* the budget's chunk, rung; 6 records left */
	CHECK(pg_poll() >= 6);
	g_cb_hook = NULL;
	gpump(g_cb_total + 70);
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 55 (P4.8e): mid-pass doorbells with RAW (two-slot) resubmits, dispositions (a retried error: REISSUE written in
 * the pass) and a FLUSH written from a callback: no RAW is split, every IO once, the retried ones succeed */
static void
case_group_db_raw_flush_disp(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint32_t i;
	uint64_t db0;

	setup_group_db(1, 4096, "3");
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	g = GG(a);
	CHECK(pg_poll() == 0);
	mt_plan(5905, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);	/* retried */
	mt_plan(5910, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	burst_ready(a, 5900, 20);
	g_bu.base = 5900;
	g_bu.n = 20;
	g_bu.resub = 100;
	g_bu.g = g;
	g_bu.kind_raw_every = 3;
	g_bu.flush_qp = b;
	g_bu.flush_at = 7;
	g_cb_hook = hook_burst;
	db0 = g->doorbells;
	CHECK(pg_poll() == 18);	/* the two retried records deliver nothing (REISSUE written in the pass) */
	CHECK(g->doorbells - db0 >= 20 / 3);	/* mid-pass doorbells, two-slot RAWs among the descriptors */
	for (i = 0; i < 200 && g_bu.seen < 20; i++) {
		step();
		(void)pg_poll();
	}
	g_cb_hook = NULL;
	CHECK(g_bu.seen == 20 && IQ(b)->state == NVME_IAU_RT_FLUSHING);
	for (i = 0; i < 2000 && (g_cbq[1] < 40); i++) {
		step();
		(void)pg_poll();
	}
	for (i = 0; i < 20; i++) {
		CHECK(g_io[5900 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[5900 + i].cpl));
		CHECK(g_io[6000 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[6000 + i].cpl));
	}
	CHECK(g_io[5905].retries_cb == 1 && g_io[5910].retries_cb == 1);
	CHECK(mt_rstat(1, "bad_kind") == 0 && mt_mstat(1, "reissues") == 2 && mt_mstat(2, "flushes") == 1);
	CHECK(mt_mstat(1, "raw_fetched") == 7);	/* resubmits 0, 3, .., 18 were two-slot RAWs, none split */
	g_bu.kind_raw_every = 0;
	g_bu.flush_qp = NULL;
	hfree(b);
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 56 (P4.8 verification fold-in): EOWNERDEAD. A thread that took controller 2's lock exits holding it; the
 * deferred free of controller 2's member D at the end of C's top-level free takes the lock with the trylock rule,
 * which treats EOWNERDEAD as acquired: D is freed before free(C) returns, and the lock is usable afterwards */
static void *
th_die_holding(void *arg)
{
	struct spdk_nvme_ctrlr *ctrlr = arg;

	CHECK(pthread_mutex_lock(&ctrlr->ctrlr_lock) == 0);
	return NULL;	/* exits holding it */
}

static void
case_group_lock_owner_dead(void)
{
	struct spdk_nvme_qpair *b, *c, *d;
	struct nvme_iau_group *g;
	pthread_t th;
	uint32_t i;

	alarm(30);
	setup_group(1, 4096);
	setup_ctrlr2();
	c = gmember(NULL, 1, false);
	d = gmember(&g_pc2->ctrlr, 5, false);
	b = gmember(NULL, 2, false);
	g = GG(c);
	CHECK(pg_poll() == 0);
	reads_on(b, 5000, 1, 0);
	for (i = 0; i < 6; i++) {
		step();
	}
	CHECK(pthread_create(&th, NULL, th_die_holding, &g_pc2->ctrlr) == 0 && pthread_join(th, NULL) == 0);
	g_cb_hook = hook_free_50;
	hfree(c);
	g_cb_hook = NULL;
	CHECK(g_io[5000].ncb == 1 && g_freed[5] == 1 && g->n_members == 1);	/* EOWNERDEAD: acquired */
	(void)d;
	hfree(b);
	CHECK(pg_destroy() == 0);
	alarm(0);
}

/* 57 (P4.8 verification fold-in: G05 / G12 / G08 / G06): a flag-deferred free that stock refuses (the member's
 * asynchronous connect failed: DISCONNECTED on the connected list, so spdk_nvme_poll_group_remove() fails and the
 * free returns early with the flag still set) is tried once by the end of a top-level drain (no loop), stays a
 * member, and is tried once per later attention pass; once the application reconnects it, its free works */
static void
hook_free_57(struct io_ctx *c)
{
	if (c - g_io == 5960) {
		hfree_api(g_qps[3]);	/* the poll group's in_completion_context: the flag only */
		CHECK(g_qps[3]->delete_after_completion_context == 1);
	}
}

static void
case_group_free_refused_flag_kept(void)
{
	struct spdk_nvme_qpair *a, *b, *c;
	struct nvme_iau_group *g;
	uint32_t i;

	alarm(30);	/* a retry loop fails the case */
	setup_group(1, 4096);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	g = GG(a);
	CHECK(pg_poll() == 0);
	c = hcreate(3, QS, NREQ, false);
	CHECK(c != NULL);
	nvme_qpair_set_state(c, NVME_QPAIR_DISCONNECTED);
	CHECK(pg_add(c) == 0);
	mt_fail_next_create_sq();
	nvme_qpair_set_state(c, NVME_QPAIR_CONNECTING);
	CHECK(g_ops.ctrlr_connect_qpair(c->ctrlr, c) == 0);
	pg_to_connected(c);
	for (i = 0; i < 100 && nvme_qpair_get_state(c) != NVME_QPAIR_DISCONNECTED; i++) {
		step();
		(void)pg_poll();
	}
	CHECK(nvme_qpair_get_state(c) == NVME_QPAIR_DISCONNECTED && c->poll_group_tailq_head == &g_tg->connected_qpairs);
	reads_on(b, 5960, 1, 0);
	for (i = 0; i < 6; i++) {
		step();
	}
	g_cb_hook = hook_free_57;
	hfree(a);	/* its drain delivers B's record: C's flag; the drain's end tries C once */
	g_cb_hook = NULL;
	/* once by the end of A's drain (its disconnect) and once by the end of A's delete: each top-level call tries
	 * it once */
	CHECK(g_free_refused[3] == 2 && g->n_members == 2 && c->delete_after_completion_context == 1);
	for (i = 0; i < 70; i++) {
		(void)pg_poll();	/* one sweep (every 64 polls) */
	}
	CHECK(g_free_refused[3] == 3 && g->n_members == 2);	/* the sweep's one attention pass tried it once */
	c->delete_after_completion_context = 0;	/* the application gives up on that free and reconnects */
	CHECK(hconnect(c) == 0);
	hfree(c);
	hfree(b);
	CHECK(g->n_members == 0);
	CHECK(pg_destroy() == 0);
	alarm(0);
}

/* ------------------------------------------------------------------ P4.8e fix round: the pass's rounds */

/* a group poll with completions_per_qpair = max (pg_poll() passes 0) */
static int64_t
pg_poll_max(uint32_t max)
{
	int64_t rc;

	CHECK(!g_pg.in_process_completions);
	g_pg.in_process_completions = true;
	rc = g_ops.poll_group_process_completions(g_tg, max, disc_cb);
	g_pg.in_process_completions = false;
	return rc;
}

static bool
ring_ready(struct nvme_iau_ring *r)
{
	uint64_t w2, w3 = iau_tile_rec_peek(&r->r[r->r_head], &w2);

	return iau_tile_rec_ready(w3, r->r_phase);
}

/* the reviewer's convoy measure: every callback resubmits on its own qpair (until stop) and steps the device once;
 * run[o] counts the records the other ring consumed in a row while ring o had a ready record and budget left in
 * this pass (cons[o] < its budget): the wait of a ready record, in other-ring records */
static struct {
	struct nvme_iau_group	*g;
	uint32_t		next_id, stop, cons[IAU_TILE_MAX_K], run[IAU_TILE_MAX_K], max_run[IAU_TILE_MAX_K], cb0;
} g_rr;

static void
hook_rr(struct io_ctx *c)
{
	struct nvme_iau_group *g = g_rr.g;
	uint32_t k = (uint32_t)(IQ(c->qp)->ring - g->ring), o;

	g_rr.cons[k]++;
	for (o = 0; o < g->k; o++) {
		if (o == k) {
			g_rr.run[o] = 0;
		} else if (ring_ready(&g->ring[o]) && g_rr.cons[o] < g->ring[o].budget) {
			if (++g_rr.run[o] > g_rr.max_run[o]) {
				g_rr.max_run[o] = g_rr.run[o];
			}
		} else {
			g_rr.run[o] = 0;
		}
	}
	if (g_rr.next_id < g_rr.stop) {
		CHECK(submit_io(c->qp, g_rr.next_id++, K_READ) == 0);
	}
	step();
}

/* one group poll of the reviewer's scenario; returns its deliveries and checks the doorbell bound per busy poll:
 * <= K + K x floor(R / N) (N = db_batch; off: K) */
static uint32_t
rr_poll(uint64_t *max_r)
{
	struct nvme_iau_group *g = g_rr.g;
	uint64_t db0 = g->doorbells;
	int64_t rc;
	uint32_t k, n = g->db_batch == UINT32_MAX ? 0 : g->db_batch;

	for (k = 0; k < IAU_TILE_MAX_K; k++) {
		g_rr.cons[k] = 0;
	}
	rc = pg_poll();
	CHECK(rc >= 0);
	CHECK(g->doorbells - db0 <= g->k + (n != 0 ? g->k * ((uint64_t)rc / n) : 0));
	*max_r = spdk_max(*max_r, (uint64_t)rc);
	return (uint32_t)rc;
}

/* phase of case 58: 4 members per ring at QD 16, resubmit-on-completion with a device step per callback, until
 * stop - base IOs were submitted, then drained; every IO once */
static void
rr_phase(struct spdk_nvme_qpair **m, uint32_t nm, uint32_t base, uint32_t stop, uint64_t *max_r)
{
	uint32_t i, j, id = base, guard;

	g_rr.cb0 = g_cb_total;
	memset(g_rr.run, 0, sizeof(g_rr.run));
	memset(g_rr.max_run, 0, sizeof(g_rr.max_run));
	g_cb_hook = NULL;
	for (i = 0; i < nm; i++) {
		for (j = 0; j < 16; j++) {
			CHECK(submit_io(m[i], id++, K_READ) == 0);
		}
	}
	g_rr.next_id = id;
	g_rr.stop = stop;
	g_cb_hook = hook_rr;
	for (guard = 0; g_cb_total < g_rr.cb0 + (stop - base); guard++) {
		CHECK(guard < 200000);
		step();
		(void)rr_poll(max_r);
	}
	g_cb_hook = NULL;
	for (i = base; i < stop; i++) {
		CHECK(g_io[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[i].cpl));
	}
}
/* 58 (P4.8e fix I1, the reviewer's case): K = 2, 4 members per ring (budget 256 per ring), QD 16 each, every
 * completion resubmits on its own qpair and steps the device once. db_batch 32: a ready record with budget left
 * waits at most (K - 1) x 32 records of the other ring, and every busy poll has <= K + K x floor(R / 32)
 * doorbells. The same run with db_batch off: one round, ring 0 to its budget first: the wait exceeds 32 (the
 * convoy across rings the rounds remove; P4.8e's ring-by-ring chunks waited for the whole budget) */
static void
case_group_db_round_robin(void)
{
	struct spdk_nvme_qpair *m[8];
	struct nvme_iau_group *g;
	uint64_t max_r = 0, max_r_on;
	uint32_t i, on[2] = { 0, 0 }, run_on, run_off;

	setup_group_db(2, 4096, "32");
	for (i = 0; i < 8; i++) {
		m[i] = gmember(NULL, (uint16_t)(i + 1), true);
	}
	g = GG(m[0]);
	for (i = 0; i < 8; i++) {
		on[IQ(m[i])->ring - g->ring]++;
	}
	CHECK(on[0] == 4 && on[1] == 4 && g->ring[0].budget == 256 && g->ring[1].budget == 256);
	g_rr.g = g;
	CHECK(pg_poll() == 0);
	rr_phase(m, 8, 7000, 10000, &max_r);
	run_on = spdk_max(g_rr.max_run[0], g_rr.max_run[1]);
	max_r_on = max_r;
	CHECK(run_on <= (2 - 1) * 32 && max_r_on > 64);	/* the bound, and long passes did happen */
	/* off: ring 0 runs to its budget before ring 1 */
	g->db_batch = UINT32_MAX;
	max_r = 0;
	rr_phase(m, 8, 11000, 13000, &max_r);
	run_off = spdk_max(g_rr.max_run[0], g_rr.max_run[1]);
	CHECK(run_off > 32);
	printf("    db_batch 32: max wait %u records, max pass %" PRIu64 "; off: max wait %u, max pass %" PRIu64 "\n",
	       run_on, max_r_on, run_off, max_r);
	for (i = 0; i < 8; i++) {
		hfree(m[i]);
	}
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* the ring (0 or 1) of the qpair that completed IO id */
static uint32_t
ring_of(struct nvme_iau_group *g, uint32_t id)
{
	return (uint32_t)(IQ(g_io[id].qp)->ring - g->ring);
}

/* 59, 60 (P4.8e fix m1): exact counts that pin the rounds (59: K = 1, 60: K = 2). Every callback resubmits on its
 * own qpair, no device step during the pass. N = 8. K = 1: R = 2N - 1 is 8 (full, rung) + 7 (partial, rung at the end): 2 doorbells, the
 * second chunk's callbacks see D tail + 8; R = 2N: 8 + 8, both rung mid-pass, 2 doorbells. K = 2, R = 2N - 1 on
 * each ring: rounds A8 B8 | A7 B7: 2 + 2 doorbells, ring 0's partial chunk is not rung before the pass end (B's
 * round-2 callbacks see ring 0's tail + 8 only); R = 2N each: A8 B8 | A8 B8 | 0 0: 4 doorbells. K = 2, A = N - 1 and
 * B = 2N: A7 B8 | A0 B8 | 0 0: 3 doorbells; B's round-1 callbacks see ring 0's tail unmoved (A's partial chunk
 * waits for the round end), B's first record after 7 of A */
static void
db_burst(struct nvme_iau_group *g, struct spdk_nvme_qpair *a, uint32_t na, struct spdk_nvme_qpair *b, uint32_t nb,
	 uint32_t base)
{
	burst_ready2(a, base, na, b, base + na, nb);
	g_bu.base = base;
	g_bu.n = na + nb;
	g_bu.resub = 100;
	g_bu.seen = 0;
	g_bu.to = NULL;
	g_bu.g = g;
	g_cb_hook = hook_burst;
}

static void
case_group_db_exact_counts(void)
{
	struct spdk_nvme_qpair *a;
	struct nvme_iau_group *g;
	uint32_t i, t0, R;
	uint64_t db0;

	/* K = 1 */
	setup_group_db(1, 4096, "8");
	a = gmember(NULL, 1, true);
	g = GG(a);
	CHECK(pg_poll() == 0);
	for (R = 15; R <= 16; R++) {
		uint32_t base = R == 15 ? 6000 : 6200;

		db_burst(g, a, R, NULL, 0, base);
		t0 = g->gcb->db[0].d_tail;
		db0 = g->doorbells;
		CHECK(pg_poll() == (int64_t)R);
		g_cb_hook = NULL;
		CHECK(g_bu.seen == R && g->doorbells - db0 == 2);
		for (i = 0; i < R; i++) {
			CHECK(g_bu.db0[i] == t0 + 8 * (i / 8));
		}
		CHECK(g->gcb->db[0].d_tail == t0 + R && g->ring[0].d_rung == g->ring[0].d_tail);
		gpump(g_cb_total + R);
	}
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

static void
case_group_db_exact_counts_k2(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint32_t i, t0, t1, R;
	uint64_t db0;

	setup_group_db(2, 4096, "8");
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	g = GG(a);
	CHECK(IQ(a)->ring == &g->ring[0] && IQ(b)->ring == &g->ring[1]);
	CHECK(pg_poll() == 0);
	/* R = 2N - 1 and 2N on each ring */
	for (R = 15; R <= 16; R++) {
		uint32_t base = R == 15 ? 6000 : 6300;
		uint32_t want[4] = { 8, 8, R - 8, R - 8 }, at = 0, q, ring;

		db_burst(g, a, R, b, R, base);
		t0 = g->gcb->db[0].d_tail;
		t1 = g->gcb->db[1].d_tail;
		db0 = g->doorbells;
		CHECK(pg_poll() == (int64_t)(2 * R));
		g_cb_hook = NULL;
		CHECK(g_bu.seen == 2 * R && g->doorbells - db0 == 4);
		for (q = 0; q < 4; q++) {	/* the rounds: ring 0, ring 1, ring 0, ring 1 */
			ring = q & 1;
			for (i = 0; i < want[q]; i++, at++) {
				CHECK(ring_of(g, g_bu.order[at]) == ring);
				CHECK(g_bu.db0[at] == t0 + (q < 2 ? 0 : 8) && g_bu.db1[at] == t1 + (q < 2 ? 0 : 8));
			}
		}
		CHECK(g->gcb->db[0].d_tail == t0 + R && g->gcb->db[1].d_tail == t1 + R);
		CHECK(g->ring[0].d_rung == g->ring[0].d_tail && g->ring[1].d_rung == g->ring[1].d_tail);
		gpump(g_cb_total + 2 * R);
	}
	/* A = N - 1, B = 2N */
	db_burst(g, a, 7, b, 16, 6600);
	t0 = g->gcb->db[0].d_tail;
	t1 = g->gcb->db[1].d_tail;
	db0 = g->doorbells;
	CHECK(pg_poll() == 23);
	g_cb_hook = NULL;
	CHECK(g_bu.seen == 23 && g->doorbells - db0 == 3);
	for (i = 0; i < 23; i++) {
		uint32_t ring = i < 7 ? 0 : 1, rnd = i < 15 ? 0 : 1;

		CHECK(ring_of(g, g_bu.order[i]) == ring);
		CHECK(g_bu.db0[i] == t0 + (rnd == 0 ? 0 : 7) && g_bu.db1[i] == t1 + (rnd == 0 ? 0 : 8));
	}
	CHECK(g->gcb->db[0].d_tail == t0 + 7 && g->gcb->db[1].d_tail == t1 + 16);
	gpump(g_cb_total + 23);
	hfree(a);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 61 (P4.8e fix m1): the budget and max_completions with db_batch on. A direct poll with max 5 < N = 8 returns 5
 * (one chunk of 5: no mid-pass doorbell, one at the end); the rest in a full poll. A group poll with
 * completions_per_qpair 20: 8 + 8 + 4 = 20 (the last chunk is min(left, N), not N), 3 doorbells. N = 24 against the
 * ring's budget 64 with 70 ready: 24 + 24 + 16 = 64, 3 doorbells, the 6 left for the next poll */
static void
case_group_db_budget_max(void)
{
	struct spdk_nvme_qpair *a;
	struct nvme_iau_group *g;
	uint32_t i, t0;
	uint64_t db0;

	setup_group_db(1, 4096, "8");
	a = gmember(NULL, 1, true);
	g = GG(a);
	CHECK(pg_poll() == 0 && g->ring[0].budget == 64);
	/* direct poll, max 5 */
	db_burst(g, a, 20, NULL, 0, 6000);
	t0 = g->gcb->db[0].d_tail;
	db0 = g->doorbells;
	CHECK(host_poll(a, 5) == 5);
	CHECK(g_bu.seen == 5 && g->doorbells - db0 == 1 && g->gcb->db[0].d_tail == t0 + 5);
	for (i = 0; i < 5; i++) {
		CHECK(g_bu.db0[i] == t0);
	}
	CHECK(pg_poll() == 15 && g->doorbells - db0 == 1 + 2);	/* 8 (rung) + 7 (rung at the end) */
	g_cb_hook = NULL;
	gpump(g_cb_total + 20);
	/* group poll, completions_per_qpair 20 */
	db_burst(g, a, 30, NULL, 0, 6200);
	t0 = g->gcb->db[0].d_tail;
	db0 = g->doorbells;
	CHECK(pg_poll_max(20) == 20);
	CHECK(g_bu.seen == 20 && g->doorbells - db0 == 3 && g->gcb->db[0].d_tail == t0 + 20);
	for (i = 0; i < 20; i++) {
		CHECK(g_bu.db0[i] == t0 + 8 * (i / 8));
	}
	CHECK(pg_poll() == 10);
	g_cb_hook = NULL;
	gpump(g_cb_total + 30);
	/* N = 24 against the budget 64 */
	g->db_batch = 24;
	db_burst(g, a, 70, NULL, 0, 6400);
	t0 = g->gcb->db[0].d_tail;
	db0 = g->doorbells;
	CHECK(pg_poll() == 64);
	CHECK(g_bu.seen == 64 && g->doorbells - db0 == 3 && g->gcb->db[0].d_tail == t0 + 64);
	for (i = 0; i < 64; i++) {
		CHECK(g_bu.db0[i] == t0 + 24 * (i / 24));
	}
	CHECK(pg_poll() == 6);
	g_cb_hook = NULL;
	gpump(g_cb_total + 70);
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 62 (P4.8e fix m1): the pass ends after a round with no full chunk, even if a ring got new records meanwhile.
 * K = 2, N = 4, 7 ready on each ring, 2 slower IOs on A (ring 0) that the device completes during B's round-2
 * callbacks (after A's partial round-2 chunk): rounds A4 B4 | A3 B3 end: 14 delivered, A's 2 left for the next
 * poll (a chunk of N - 1 is partial, and a ring's partial chunk ends nothing by itself) */
static struct spdk_nvme_qpair *g_62a, *g_62b;
static uint64_t g_62r0;
static uint32_t g_62nb;

static void
hook_62(struct io_ctx *c)
{
	uint32_t i;

	if (c->qp == g_62b && ++g_62nb == 5) {
		for (i = 0; mt_rstat(g_62a->id, "records_emitted") - g_62r0 < 2; i++) {
			CHECK(i < 2000);
			step();	/* A's slow IOs complete now, after A's round-2 chunk */
		}
	}
}

static void
case_group_db_partial_round_ends(void)
{
	struct nvme_iau_group *g;

	setup_group_db(2, 4096, "4");
	g_62a = gmember(NULL, 1, true);
	g_62b = gmember(NULL, 2, true);
	g = GG(g_62a);
	CHECK(IQ(g_62a)->ring == &g->ring[0] && IQ(g_62b)->ring == &g->ring[1]);
	CHECK(pg_poll() == 0);
	reads_on(g_62a, 6900, 2, 500);	/* slow: rung by burst_ready2's poll, not done by its steps */
	burst_ready2(g_62a, 6000, 7, g_62b, 6100, 7);
	g_62r0 = mt_rstat(g_62a->id, "records_emitted");
	CHECK(g_io[6900].ncb == 0 && g_io[6901].ncb == 0);
	g_62nb = 0;
	g_cb_hook = hook_62;
	CHECK(pg_poll() == 14);
	g_cb_hook = NULL;
	CHECK(g_62nb == 7 && g_io[6900].ncb == 0 && g_io[6901].ncb == 0 && ring_ready(&g->ring[0]));
	CHECK(pg_poll() == 2 && g_io[6900].ncb == 1 && g_io[6901].ncb == 1);
	hfree(g_62a);
	hfree(g_62b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 63 (P4.8e fix m1): the pass's last round (no full chunk) rings nothing itself: the poll's end rings once after
 * the sweep and the attention pass. K = 1, N = 8: A at full credits with 2 requests queued behind (attention) and 5
 * records ready; A's first callback submits one IO on B (same ring); the attention pass resubmits A's 2 queued
 * requests into the 5 freed credits: 3 descriptors, one doorbell */
static struct spdk_nvme_qpair *g_63b;

static void
hook_63(struct io_ctx *c)
{
	if (c - g_io == 7100) {
		CHECK(submit_io(g_63b, 7400, K_READ) == 0);
	}
}

static void
case_group_db_end_once(void)
{
	struct spdk_nvme_qpair *a;
	struct nvme_iau_group *g;
	uint64_t r0, db0;
	uint32_t i, t0;

	setup_group_db(1, 4096, "8");
	a = gmember(NULL, 1, true);
	g_63b = gmember(NULL, 2, true);
	g = GG(a);
	CHECK(pg_poll() == 0);
	for (i = 0; i < NTR + 2; i++) {
		mt_set_lat_id(7100 + i, i < 5 ? 1 : 3000);
		CHECK(gen_submit(a, 7100 + i) == 0);
	}
	CHECK(g_queued[1] == 2 && IQ(a)->in_attn);
	r0 = mt_rstat(a->id, "records_emitted");
	CHECK(pg_poll() == 0);	/* rings A's NTR descriptors; nothing to resubmit yet */
	for (i = 0; mt_rstat(a->id, "records_emitted") - r0 < 5; i++) {
		CHECK(i < 1000);
		step();
	}
	t0 = g->gcb->db[0].d_tail;
	db0 = g->doorbells;
	g_cb_hook = hook_63;
	CHECK(pg_poll() == 5);
	g_cb_hook = NULL;
	CHECK(g_queued[1] == 0 && g->gcb->db[0].d_tail == t0 + 3 && g->ring[0].d_rung == g->ring[0].d_tail);
	CHECK(g->doorbells - db0 == 1);
	gpump(g_cb_total + NTR + 2 - 5 + 1);
	for (i = 0; i < NTR + 2; i++) {
		CHECK(g_io[7100 + i].ncb == 1);
	}
	CHECK(g_io[7400].ncb == 1);
	hfree(a);
	hfree(g_63b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* ------------------------------------------------------------------ P4.9: the request-free fast path (64-81) */

/* a request-free IO's context (its cb_arg): no nvme_request exists for it */
struct fio {
	struct spdk_nvme_qpair	*qp;
	uint8_t			submitted;
	uint32_t		ncb;
	struct spdk_nvme_cpl	cpl;
	uint8_t			icc_cb;		/* qp->in_completion_context at the callback */
	uint8_t			tgicc_cb;	/* its poll group's in_completion_context (2: no poll group) */
	uint32_t		qd_cb, nor_cb;	/* queue_depth, num_outstanding_reqs at the callback */
	uint64_t		dw_cb;		/* D slots written at the callback */
	uint8_t			dkind_cb;	/* the kind of the last D slot written at the callback */
	uint16_t		dd2_cb;		/* its d2 */
};
static struct fio g_fio[MAXIO];
static uint32_t g_fcb_total;
static void (*g_fcb_hook)(struct fio *f);

static void
fio_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	struct fio *f = arg;
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;

	CHECK(f >= g_fio && f < g_fio + MAXIO && f->submitted);
	qp = f->qp;
	f->ncb++;
	CHECK(f->ncb == 1);		/* exactly one callback per IO */
	f->cpl = *cpl;
	f->icc_cb = qp->in_completion_context;
	f->tgicc_cb = qp->poll_group != NULL ? qp->poll_group->in_completion_context : 2;
	f->qd_cb = qp->queue_depth;
	f->nor_cb = qp->num_outstanding_reqs;
	iq = qp->iau_kind == NVME_IAU_KIND_TILE ? IQ(qp) : NULL;	/* P4.11: an S2 qpair has no ring */
	f->dw_cb = iq != NULL && iq->ring != NULL ? iq->ring->d_written : 0;
	if (f->dw_cb != 0) {
		uint64_t p = f->dw_cb - 1;

		if (p >= 1 && dkind(iq, p - 1) == IAU_TILE_K_RAW) {
			p--;
		}
		f->dkind_cb = dkind(iq, p);
		f->dd2_cb = (uint16_t)dword(iq, p, 2);
	}
	/* the IO credit and the outstanding count are back before the callback, exactly once (no request to free) */
	CHECK(g_fout[qp->id] >= 1);
	g_fout[qp->id]--;
	CHECK(f->qd_cb == g_out[qp->id] + g_fout[qp->id]);
	CHECK(f->nor_cb == g_out[qp->id] + g_queued[qp->id] + g_fout[qp->id]);
	CHECK(cpl->cdw1 == 0);		/* cdw1 masked */
	CHECK(spdk_nvme_cpl_is_error(cpl) || cpl->cdw0 == mt_cdw0(cpl->cid));
	g_cbq[qp->id]++;
	g_fcb_total++;
	ev(EV_CB, 1, (uint16_t)(f - g_fio));
	if (g_fcb_hook != NULL) {
		g_fcb_hook(f);
	}
}

/* P4.9b: nvme_iau_fast_rw() tail-calls nvme_ns_cmd_rw_contig() (nvme_ns_cmd.c, the four entries' stock body, not
 * linked here) for an IO it declines. This stub stands for it: it records its twelve arguments and returns g_contig_rc
 * (default NVME_IAU_DECLINE, so a declined IO reads as the harness's "declined"; the stock body itself is covered by
 * nvme_ns_cmd_ut) */
static uint32_t g_contig_calls;
static int g_contig_rc = NVME_IAU_DECLINE;
static struct {
	struct spdk_nvme_ns	*ns;
	struct spdk_nvme_qpair	*qpair;
	void			*buffer, *metadata, *cb_arg;
	uint64_t		lba;
	uint32_t		lba_count, opc, io_flags;
	spdk_nvme_cmd_cb	cb_fn;
	uint16_t		apptag_mask, apptag;
} g_contig;

int
nvme_ns_cmd_rw_contig(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, void *metadata,
		      uint64_t lba, uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t opc,
		      uint32_t io_flags, uint16_t apptag_mask, uint16_t apptag)
{
	g_contig_calls++;
	g_contig.ns = ns;
	g_contig.qpair = qpair;
	g_contig.buffer = buffer;
	g_contig.metadata = metadata;
	g_contig.lba = lba;
	g_contig.lba_count = lba_count;
	g_contig.cb_fn = cb_fn;
	g_contig.cb_arg = cb_arg;
	g_contig.opc = opc;
	g_contig.io_flags = io_flags;
	g_contig.apptag_mask = apptag_mask;
	g_contig.apptag = apptag;
	return g_contig_rc;
}

/* a request-free IO through nvme_iau_fast_rw() (what the nvme_ns_cmd.c entries call, with md NULL and apptag_mask /
 * apptag 0 as the entries without metadata pass them): n blocks at lba of buf; the model SSD keys its plan and log by
 * cdw10 = lba (its low 32 bits), so lba is an IO id. cb NULL: a NULL cb_fn (not counted in g_fout: nothing calls
 * back). A declined IO returns the contig stub's g_contig_rc */
static int
fio_sub_ns(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qp, uint32_t id, uint64_t lba, uint32_t n, uint8_t opc,
	uint32_t flags, void *buf, spdk_nvme_cmd_cb cb)
{
	struct fio *f = &g_fio[id];
	int rc;

	CHECK(id < MAXIO && !f->submitted);
	memset(f, 0, sizeof(*f));
	f->qp = qp;
	f->submitted = 1;
	rc = nvme_iau_fast_rw(ns, qp, buf, NULL, lba, n, cb, f, opc, flags, 0, 0);
	if (rc == 0 && cb != NULL) {
		g_fout[qp->id]++;
	} else if (rc != 0) {
		f->submitted = 0;
	}
	return rc;
}

static int
fio_sub(struct spdk_nvme_qpair *qp, uint32_t id, uint32_t n, uint8_t opc, uint32_t flags, void *buf)
{
	return fio_sub_ns(&g_ns, qp, id, id, n, opc, flags, buf, fio_cb);
}

/* a 4 KiB request-free read of id */
static int
fread4k(struct spdk_nvme_qpair *qp, uint32_t id)
{
	return fio_sub(qp, id, 8, SPDK_NVME_OPC_READ, 0, g_buf);
}

/* step + qpair polls until n callbacks (request-free and request-backed) in total */
static void
fpump(struct spdk_nvme_qpair *qp, uint32_t n)
{
	uint32_t i;

	for (i = 0; g_fcb_total + g_cb_total < n; i++) {
		CHECK(i < 2000000);
		step();
		host_poll(qp, 0);
	}
}

/* step + polls of every qpair of qps until n callbacks in total */
static void
fpump_all(struct spdk_nvme_qpair **qps, uint32_t nq, uint32_t n)
{
	uint32_t i, j;

	for (i = 0; g_fcb_total + g_cb_total < n; i++) {
		CHECK(i < 2000000);
		step();
		for (j = 0; j < nq; j++) {
			host_poll(qps[j], 0);
		}
	}
}

/* step + group polls until n callbacks in total */
static void
fgpump(uint32_t n)
{
	uint32_t i;

	for (i = 0; g_fcb_total + g_cb_total < n; i++) {
		CHECK(i < 2000000);
		step();
		CHECK(pg_poll() >= 0);
	}
}

/* n request-free reads from first at up to cap in flight, all success, sqid = the route */
static void
run_fast(struct spdk_nvme_qpair *qp, uint32_t first, uint32_t n, uint32_t cap)
{
	uint32_t i, next = first, want = g_fcb_total + n;

	for (i = 0; g_fcb_total < want; i++) {
		CHECK(i < 2000000);
		while (next < first + n && qp->queue_depth < cap) {
			CHECK(fread4k(qp, next) == 0);
			next++;
		}
		step();
		host_poll(qp, 0);
	}
	for (i = first; i < first + n; i++) {
		CHECK(g_fio[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[i].cpl));
		CHECK(g_fio[i].cpl.sqid == IQ(qp)->route && g_fio[i].cpl.cid == mt_seen(i)->cid[0]);
	}
}

static uint32_t
count_free(struct spdk_nvme_qpair *qp)
{
	struct nvme_request *req;
	uint32_t n = 0;

	STAILQ_FOREACH(req, &qp->free_req, stailq) {
		n++;
	}
	return n;
}

/* a case's start with SPDK_IAU_FAST=1 */
static void
setup_fast(void)
{
	setenv("SPDK_IAU_FAST", "1", 1);
	setup(NULL, false);
	CHECK(g_nvme_iau_cfg.fast == 1);
}

/* the SQE the model SSD saw for id (execution 0 or the latest) */
static struct spdk_nvme_cmd
seen_sqe(uint32_t id, int latest)
{
	struct spdk_nvme_cmd c;

	memcpy(&c, mt_seen(id)->sqe[latest ? 1 : 0], sizeof(c));
	return c;
}

/* 64 (rev 1 case 27; rev 2's 31): a qualifying read: no nvme_request (free_req unchanged, num_outstanding_reqs +1,
 * back to 0 after the callback); the IO-kind descriptor the request path writes for the same command, with d5 / d6 =
 * cb_fn / cb_arg; the callback from the record (cid = the engine tag, sqid = the route, the SSD's cdw0) with the credit
 * back first; sub_fast; with delay_cmd_submit the doorbell at the poll, without it at the submit; 1500 request-free
 * reads wrap both rings; the SSD sees the stock SQE */
static void
case_fast_read(void)
{
	struct spdk_nvme_qpair *qp, *q2;
	struct nvme_iau_qpair *iq, *iq2;
	struct spdk_nvme_cmd c, s;
	struct fio *f = &g_fio[6400];
	uint64_t w, d[8], mmio;
	uint32_t nfree, i, db;

	setup_fast();
	qp = make_qpair(1, true);
	iq = IQ(qp);
	CHECK(qp->iau_fast == 1 && iq->fast_nlb == 256 && iq->stripe == 0);
	CHECK(stderr_lines("IAU_TILE_QPAIR qid=1 ", " fast=1 ", NULL) == 1);
	nfree = count_free(qp);
	w = iq->ring->d_written;
	db = *iq->ring->db;
	CHECK(fread4k(qp, 6400) == 0);
	CHECK(count_free(qp) == nfree && qp->num_outstanding_reqs == 1 && qp->queue_depth == 1);
	CHECK(iq->idx_top == iq->credits && iq->st.sub_fast == 1 && iq->st.sub_req == 0 && iq->st.declined == 0);
	CHECK(nvme_pcie_qpair(qp)->stat->submitted_requests == 1);
	CHECK(iq->ring->d_written == w + 1 && *iq->ring->db == db);	/* delay_cmd_submit: rung by the poll */
	for (i = 0; i < 8; i++) {
		d[i] = dword(iq, w, i);
	}
	/* the request path's descriptor of the same command (nvme_iau_qpair_submit_request()'s fast IO test) */
	memset(&c, 0, sizeof(c));
	c.opc = SPDK_NVME_OPC_READ;
	c.nsid = 1;
	c.cdw10 = 6400;
	c.cdw12 = 7;
	CHECK(nvme_iau_cmd_rw_fast(iq, &c, (uintptr_t)g_buf));
	CHECK(d[0] == nvme_iau_d0_rw_fast(&c, iq->d0_tmpl) && d[0] == iau_tile_d0_from_cmd(&c, iq->d0_tmpl));
	CHECK(iau_tile_d0_kind(d[0]) == IAU_TILE_K_IO && iau_tile_d0_route(d[0]) == iq->route && iau_tile_d0_gen(d[0]) == iq->gen);
	CHECK(d[1] == iau_tile_d1_from_cmd(&c) && d[2] == (uintptr_t)g_buf && d[3] == 0 && d[4] == 1 && d[7] == 0);
	CHECK(d[5] == (uintptr_t)fio_cb && d[6] == (uintptr_t)f);
	fpump(qp, 1);
	CHECK(*iq->ring->db == iq->ring->d_tail);
	CHECK(f->ncb == 1 && !spdk_nvme_cpl_is_error(&f->cpl) && f->cpl.sqid == iq->route);
	CHECK(mt_seen(6400)->n == 1 && f->cpl.cid == mt_seen(6400)->cid[0] && f->qd_cb == 0 && f->nor_cb == 0);
	s = seen_sqe(6400, 0);
	CHECK(s.opc == SPDK_NVME_OPC_READ && s.nsid == 1 && s.cdw10 == 6400 && s.cdw11 == 0 && s.cdw12 == 7);
	CHECK(s.dptr.prp.prp1 == (uintptr_t)g_buf && s.dptr.prp.prp2 == 0 && s.cid == f->cpl.cid && s.fuse == 0);
	CHECK(qp->num_outstanding_reqs == 0 && qp->queue_depth == 0 && count_free(qp) == nfree);
	check_idle(qp);
	/* 1500 at up to 64 in flight: both rings wrap (private d = r = 640 entries at 192 credits) */
	run_fast(qp, 10000, 1500, 64);
	CHECK(iq->ring->d_written > 2 * iq->ring->d_entries && iq->ring->r_seq > 2 * iq->ring->r_entries);
	CHECK(iq->g->stray == 0 && iq->st.sub_fast == 1501);
	check_idle(qp);
	/* without delay_cmd_submit: rung at the submit, on the qpair's stats */
	q2 = make_qpair(2, false);
	iq2 = IQ(q2);
	CHECK(q2->iau_fast == 1);
	mmio = nvme_pcie_qpair(q2)->stat->sq_mmio_doorbell_updates;
	CHECK(fread4k(q2, 6401) == 0);
	CHECK(*iq2->ring->db == iq2->ring->d_tail && nvme_pcie_qpair(q2)->stat->sq_mmio_doorbell_updates == mmio + 1);
	fpump(q2, g_fcb_total + 1);
	CHECK(g_fio[6401].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[6401].cpl));
	g_hq = q2;
	hfree(q2);
	finish(qp, 1);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=1 ", " sub_fast=1501 sub_req=0 ", " declined=0 ", NULL) == 1);
}

/* the fast path declines (st.declined + 1), writes nothing, and hands the IO to the stock body with the same twelve
 * arguments (P4.9b: the tail call to nvme_ns_cmd_rw_contig(), here the recording stub), whose return code it returns */
static void
declines(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qp, void *buf, void *md, uint64_t lba, uint32_t n,
	 uint32_t flags, uint8_t opc)
{
	struct nvme_iau_qpair *iq = IQ(qp);
	uint64_t w = iq->ring->d_written, dec = iq->st.declined, fast = iq->st.sub_fast;
	uint64_t subs = nvme_pcie_qpair(qp)->stat->submitted_requests;
	uint32_t tail = iq->ring->d_tail, qd = qp->queue_depth, nor = qp->num_outstanding_reqs, nfree = count_free(qp);
	uint32_t calls = g_contig_calls;

	g_contig_rc = -(int)(0x4000 + (calls & 0xFFF));	/* the stock body's return code, passed back unchanged */
	CHECK(nvme_iau_fast_rw(ns, qp, buf, md, lba, n, fio_cb, &g_fio[0], opc, flags, 0xA5C3, 0x3C5A) == g_contig_rc);
	g_contig_rc = NVME_IAU_DECLINE;
	CHECK(g_contig_calls == calls + 1 && g_contig.ns == ns && g_contig.qpair == qp && g_contig.buffer == buf);
	CHECK(g_contig.metadata == md && g_contig.lba == lba && g_contig.lba_count == n && g_contig.cb_fn == fio_cb);
	CHECK(g_contig.cb_arg == &g_fio[0] && g_contig.opc == opc && g_contig.io_flags == flags);
	CHECK(g_contig.apptag_mask == 0xA5C3 && g_contig.apptag == 0x3C5A);
	CHECK(iq->st.declined == dec + 1 && iq->st.sub_fast == fast);
	CHECK(iq->ring->d_written == w && iq->ring->d_tail == tail && qp->queue_depth == qd);
	CHECK(qp->num_outstanding_reqs == nor && count_free(qp) == nfree);
	CHECK(nvme_pcie_qpair(qp)->stat->submitted_requests == subs);
}

/* a qpair connected with the namespace's properties as they are now (latched at connect) */
static struct spdk_nvme_qpair *
fast_qpair(uint16_t qid)
{
	struct spdk_nvme_qpair *qp = make_qpair(qid, true);

	CHECK(qp->iau_fast == 1);
	return qp;
}

/* 65 (rev 1 case 28; rev 2's 32 with its additions): every disqualifier (D14) declines with nothing written: a
 * metadata buffer; io_flags outside {FUA, LR} (PRACT, PRCHK, fused, a cdw13 / DSM bit, an undefined bit); lba_count
 * 0; lba_count above the namespace's max transfer (a 32 KiB MDTS) and above 128 KiB (4 KiB sectors, a 1 MiB MDTS:
 * the 128 KiB rule binds); a stripe crossing; an unaligned buffer; a foreign nsid; not ENABLED; a transport
 * failure; queued_req, err_cmd_head or err_req_head not empty; no IO credit; a FLUSHING route; a failed
 * controller. The boundaries are taken: FUA, LR, both, 256 blocks (128 KiB), the MDTS, a dword-aligned buffer, an
 * IO ending at the stripe boundary. A namespace with metadata, PI or extended LBA gets no fast path (iau_fast 0,
 * fast=0, everything declines); extended LBA is refused at create */
static void
case_fast_disqualifiers(void)
{
	struct spdk_nvme_qpair *qp, *qm, *qb, *qs, *qx, *three[3];
	struct nvme_iau_qpair *iq;
	uint64_t want_dec;
	struct spdk_nvme_ns ns2;
	struct nvme_request *req;
	struct nvme_payload pl = NVME_PAYLOAD_CONTIG(g_buf, NULL);
	uint32_t i, id = 6500;
	const uint32_t bad_flags[] = { SPDK_NVME_IO_FLAGS_PRACT, SPDK_NVME_IO_FLAGS_PRCHK_GUARD,
				       SPDK_NVME_IO_FLAGS_PRCHK_APPTAG, SPDK_NVME_IO_FLAGS_PRCHK_REFTAG,
				       SPDK_NVME_CMD_FUSE_FIRST, SPDK_NVME_CMD_FUSE_SECOND,
				       SPDK_NVME_IO_FLAGS_STREAMS_DIRECTIVE, SPDK_NVME_IO_FLAGS_DATA_PLACEMENT_DIRECTIVE,
				       1u << 4, 1u << 16, SPDK_NVME_IO_FLAGS_ZONE_APPEND_PIREMAP,
				       SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS | SPDK_NVME_IO_FLAGS_PRACT
				     };
	const uint32_t ok_flags[] = { SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS, SPDK_NVME_IO_FLAGS_LIMITED_RETRY,
				      SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS | SPDK_NVME_IO_FLAGS_LIMITED_RETRY
				    };

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	declines(&g_ns, qp, g_buf, g_mdbuf, id, 8, 0, SPDK_NVME_OPC_READ);	/* metadata */
	for (i = 0; i < SPDK_COUNTOF(bad_flags); i++) {
		declines(&g_ns, qp, g_buf, NULL, id, 8, bad_flags[i], SPDK_NVME_OPC_READ);
	}
	for (i = 0; i < SPDK_COUNTOF(ok_flags); i++) {
		CHECK(fio_sub(qp, id++, 8, SPDK_NVME_OPC_WRITE, ok_flags[i], g_buf) == 0);
	}
	declines(&g_ns, qp, g_buf, NULL, id, 0, 0, SPDK_NVME_OPC_READ);		/* lba_count 0 */
	declines(&g_ns, qp, g_buf, NULL, id, 257, 0, SPDK_NVME_OPC_READ);	/* > 128 KiB and the MDTS */
	declines(&g_ns, qp, g_buf, NULL, id, UINT32_MAX, 0, SPDK_NVME_OPC_READ);
	CHECK(fio_sub(qp, id++, 256, SPDK_NVME_OPC_READ, 0, g_buf) == 0);	/* exactly 128 KiB */
	declines(&g_ns, qp, g_buf + 1, NULL, id, 8, 0, SPDK_NVME_OPC_READ);	/* PRP1 not dword aligned */
	declines(&g_ns, qp, g_buf + 2, NULL, id, 8, 0, SPDK_NVME_OPC_READ);
	CHECK(fio_sub(qp, id++, 8, SPDK_NVME_OPC_READ, 0, g_buf + 4) == 0);
	ns2 = g_ns;
	ns2.id = 2;
	declines(&ns2, qp, g_buf, NULL, id, 8, 0, SPDK_NVME_OPC_READ);		/* a foreign nsid */
	nvme_qpair_set_state(qp, NVME_QPAIR_CONNECTED);
	declines(&g_ns, qp, g_buf, NULL, id, 8, 0, SPDK_NVME_OPC_READ);		/* not ENABLED */
	nvme_qpair_set_state(qp, NVME_QPAIR_ENABLED);
	qp->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
	declines(&g_ns, qp, g_buf, NULL, id, 8, 0, SPDK_NVME_OPC_READ);		/* a transport failure */
	qp->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_NONE;
	req = nvme_allocate_request(qp, &pl, 4096, 0, NULL, NULL);
	CHECK(req != NULL);
	STAILQ_INSERT_TAIL(&qp->queued_req, req, stailq);
	declines(&g_ns, qp, g_buf, NULL, id, 8, 0, SPDK_NVME_OPC_READ);		/* queued requests first */
	STAILQ_REMOVE_HEAD(&qp->queued_req, stailq);
	STAILQ_INSERT_TAIL(&qp->err_req_head, req, stailq);
	declines(&g_ns, qp, g_buf, NULL, id, 8, 0, SPDK_NVME_OPC_READ);		/* err_req_head */
	STAILQ_REMOVE_HEAD(&qp->err_req_head, stailq);
	nvme_free_request(req);
	TAILQ_INSERT_TAIL(&qp->err_cmd_head, &g_ec, link);
	declines(&g_ns, qp, g_buf, NULL, id, 8, 0, SPDK_NVME_OPC_READ);		/* an armed error injection */
	TAILQ_REMOVE(&qp->err_cmd_head, &g_ec, link);
	iq->state = NVME_IAU_RT_FLUSHING;
	declines(&g_ns, qp, g_buf, NULL, id, 8, 0, SPDK_NVME_OPC_READ);		/* the route is not ACTIVE */
	iq->state = NVME_IAU_RT_ACTIVE;
	qp->ctrlr->is_failed = true;
	declines(&g_ns, qp, g_buf, NULL, id, 8, 0, SPDK_NVME_OPC_READ);		/* a failed controller */
	qp->ctrlr->is_failed = false;
	while (qp->queue_depth < iq->credits) {	/* nothing is rung before a poll (delay_cmd_submit) */
		CHECK(fread4k(qp, id++) == 0);
	}
	CHECK(id < 6900);
	declines(&g_ns, qp, g_buf, NULL, id, 8, 0, SPDK_NVME_OPC_READ);		/* no IO credit */
	fpump(qp, g_fcb_total + g_fout[1]);
	for (i = 6500; i < id; i++) {
		CHECK(g_fio[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[i].cpl));
	}
	/* the accepted flags reach cdw12 (case 69 has the bits); 128 KiB moved as one SQE */
	CHECK(seen_sqe(6503, 0).cdw12 == 255 && mt_seen(6503)->n == 1);
	want_dec = 1 + SPDK_COUNTOF(bad_flags) + 3 + 2 + 1 + 1 + 1 + 3 + 1 + 1 + 1;
	CHECK(iq->st.declined == want_dec && iq->st.sub_fast == id - 6500);
	check_idle(qp);
	/* a 32 KiB MDTS: 64 blocks taken, 65 declined (latched at connect) */
	g_ns.sectors_per_max_io = 64;
	qm = fast_qpair(2);
	g_ns.sectors_per_max_io = 256;
	CHECK(IQ(qm)->fast_nlb == 64);
	declines(&g_ns, qm, g_buf, NULL, 6900, 65, 0, SPDK_NVME_OPC_READ);
	CHECK(fio_sub(qm, 6900, 64, SPDK_NVME_OPC_READ, 0, g_buf) == 0);
	/* 4 KiB sectors and a 1 MiB MDTS: the 128 KiB rule binds (32 blocks taken, 33 declined) */
	g_ns.sector_size = g_ns.extended_lba_size = 4096;
	g_ns.sectors_per_max_io = 256;
	qb = fast_qpair(3);
	CHECK(IQ(qb)->lba_shift == 12 && IQ(qb)->fast_nlb == 32);
	declines(&g_ns, qb, g_buf, NULL, 6901, 33, 0, SPDK_NVME_OPC_READ);
	CHECK(fio_sub(qb, 6901, 32, SPDK_NVME_OPC_READ, 0, g_buf) == 0);
	g_ns.sector_size = g_ns.extended_lba_size = 512;
	/* a 16-block stripe: an IO may end at the boundary, not cross it */
	g_ns.sectors_per_stripe = 16;
	qs = fast_qpair(4);
	g_ns.sectors_per_stripe = 0;
	CHECK(IQ(qs)->stripe == 16);
	declines(&g_ns, qs, g_buf, NULL, 6725, 12, 0, SPDK_NVME_OPC_READ);	/* (6725 & 15) 5 + 12 > 16 */
	declines(&g_ns, qs, g_buf, NULL, 6729, 8, 0, SPDK_NVME_OPC_READ);	/* 9 + 8 > 16 */
	CHECK(fio_sub_ns(&g_ns, qs, 6950, 6720, 12, SPDK_NVME_OPC_READ, 0, g_buf, fio_cb) == 0);	/* 0 + 12 */
	CHECK(fio_sub_ns(&g_ns, qs, 6951, 6728, 8, SPDK_NVME_OPC_READ, 0, g_buf, fio_cb) == 0);	/* 8 + 8 = 16 */
	three[0] = qm;
	three[1] = qb;
	three[2] = qs;
	fpump_all(three, 3, g_fcb_total + g_fout[2] + g_fout[3] + g_fout[4]);
	CHECK(g_fio[6900].ncb == 1 && g_fio[6901].ncb == 1 && g_fio[6950].ncb == 1 && g_fio[6951].ncb == 1);
	CHECK(!spdk_nvme_cpl_is_error(&g_fio[6901].cpl) && seen_sqe(6901, 0).cdw12 == 31);	/* 32 x 4 KiB */
	CHECK(seen_sqe(6720, 0).cdw12 == 11 && seen_sqe(6728, 0).cdw12 == 7);
	/* no fast path on a namespace with metadata, or PI; extended LBA is refused at create */
	g_ns.md_size = 8;
	qx = make_qpair(5, true);
	CHECK(qx->iau_fast == 0 && IQ(qx)->fast_nlb == 0 && stderr_lines("IAU_TILE_QPAIR qid=5 ", " fast=0 ", NULL) == 1);
	declines(&g_ns, qx, g_buf, NULL, 6720, 8, 0, SPDK_NVME_OPC_READ);	/* even if called */
	g_ns.md_size = 0;
	g_hq = qx;
	hfree(qx);
	g_ns.flags = SPDK_NVME_NS_DPS_PI_SUPPORTED;
	qx = make_qpair(5, true);
	CHECK(qx->iau_fast == 0);
	g_ns.flags = 0;
	g_hq = qx;
	hfree(qx);
	g_ns.flags = SPDK_NVME_NS_EXTENDED_LBA_SUPPORTED;
	refuse_one(5, QS);
	g_ns.flags = 0;
	/* the request path still runs on a qpair whose IOs were declined */
	run_reads(qp, 6800, 40, 16, K_READ);
	g_hq = qm;
	hfree(qm);
	g_hq = qb;
	hfree(qb);
	g_hq = qs;
	hfree(qs);
	finish(qp, 1);
	CHECK(stderr_lines("IAU_TILE_STATS", " lost=0 ", " pend_left=0", NULL) == 6 && stderr_lines("IAU_TILE_LOST", NULL) == 0);
}

/* 66 (rev 1 case 29; rev 2's 33): request-free and request-backed IO mixed on one qpair: each completes once; the
 * credits are shared (queue_depth = both), the in-flight indices are the requests' only; num_outstanding_reqs 0 at
 * the end */
static void
case_fast_mixed(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint32_t i, j, nreq = 0, nfast = 0, cap = 64, seen_both = 0;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	mt_set_lat(9);
	for (i = 0, j = 0; g_fcb_total + g_cb_total < 400; j++) {
		CHECK(j < 2000000);
		while (i < 400 && qp->queue_depth < cap) {
			if (i % 3 == 0) {
				CHECK(submit_io(qp, 6600 + i, i % 9 == 0 ? K_RAW : K_READ) == 0);
				nreq++;
			} else {
				CHECK(fread4k(qp, 6600 + i) == 0);
				nfast++;
			}
			i++;
		}
		if (g_out[1] != 0 && g_fout[1] != 0) {
			uint32_t k, used = 0;

			for (k = 0; k < iq->credits; k++) {
				used += iq->inflight[k] != NULL;
			}
			CHECK(used == g_out[1] && qp->queue_depth == g_out[1] + g_fout[1]);
			CHECK(iq->idx_top == iq->credits - g_out[1]);
			CHECK(qp->num_outstanding_reqs == g_out[1] + g_fout[1]);
			seen_both++;
		}
		step();
		host_poll(qp, 0);
	}
	for (i = 0; i < 400; i++) {
		if (i % 3 == 0) {
			CHECK(g_io[6600 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[6600 + i].cpl));
		} else {
			CHECK(g_fio[6600 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[6600 + i].cpl));
		}
	}
	CHECK(seen_both > 0 && iq->st.sub_fast == nfast && iq->st.sub_req + iq->st.sub_raw == nreq);
	CHECK(qp->num_outstanding_reqs == 0);
	check_idle(qp);
	finish(qp, 1);
}

/* 67 (rev 1 case 30; rev 2's 34): a request-free IO's error with DNR = 0: the engine parks the slot and rebuilds its
 * SQE into the echo slab; the host's error policy reads the command from the echo (printed: print_command once, the
 * echo's), REISSUEs the same tag with a pending entry and no callback; the retried success comes cold and is the one
 * callback; the SSD saw the same SQE twice with the same cid. Retries exhausted (5 errors, retry_count 4): the
 * record's retries (w2) end it: RELEASE first, then the error */
static void
case_fast_error_retry(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	struct spdk_nvme_cmd e;
	struct fio *f = &g_fio[6700], *g = &g_fio[6701];
	uint16_t tag;
	uint32_t i;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	mt_plan(6700, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(fread4k(qp, 6700) == 0);
	CHECK(host_poll(qp, 0) == 0);		/* rung */
	for (i = 0; i < 50 && mt_mstat(1, "rec_err_parked") < 1; i++) {
		step();
	}
	CHECK(mt_mstat(1, "rec_err_parked") == 1);
	tag = mt_seen(6700)->cid[0];
	memcpy(&e, (const void *)&iq->echo[iau_tile_tag_slot(tag)], sizeof(e));	/* the engine's rebuild */
	CHECK(e.opc == SPDK_NVME_OPC_READ && e.cdw10 == 6700 && e.cdw12 == 7 && e.nsid == 1 && e.cid == tag);
	CHECK(e.dptr.prp.prp1 == (uintptr_t)g_buf);
	g_print_cmd = 0;
	CHECK(host_poll(qp, 0) == 0);		/* the PARKED record: no callback */
	CHECK(f->ncb == 0 && iq->n_pend == 1 && iq->pend[0].tag == tag && iq->pend[0].w0 == (uintptr_t)fio_cb);
	CHECK(iq->st.err == 1 && iq->st.retries == 1 && iq->st.reissues == 1 && g_print_cmd == 1);
	CHECK(memcmp(&g_print_last_cmd, &e, sizeof(e)) == 0);	/* the echo's command was the one printed */
	CHECK(dcount(iq, iq->ring->d_written - 1, iq->ring->d_written, IAU_TILE_K_REISSUE, tag) == 1);
	CHECK(qp->queue_depth == 1 && qp->num_outstanding_reqs == 1);	/* still in flight */
	fpump(qp, g_fcb_total + 1);
	CHECK(f->ncb == 1 && !spdk_nvme_cpl_is_error(&f->cpl) && f->cpl.cid == tag && iq->n_pend == 0);
	CHECK(mt_seen(6700)->n == 2 && mt_seen(6700)->cid[1] == tag);
	CHECK(memcmp(mt_seen(6700)->sqe[0], mt_seen(6700)->sqe[1], 64) == 0);	/* the same SQE */
	/* retries exhausted: 5 errors at retry_count 4: 4 REISSUEs, then RELEASE and the error, once */
	mt_plan(6701, 5, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(fread4k(qp, 6701) == 0);
	fpump(qp, g_fcb_total + 1);
	CHECK(g->ncb == 1 && g->cpl.status.sc == SPDK_NVME_SC_NAMESPACE_NOT_READY && g->cpl.status.dnr == 0);
	CHECK(mt_seen(6701)->n == 5 && iq->st.reissues == 1 + 4);
	CHECK(g->dkind_cb == IAU_TILE_K_RELEASE && g->dd2_cb == g->cpl.cid);	/* RELEASE before the callback */
	CHECK(qp->num_outstanding_reqs == 0 && iq->n_pend == 0);
	check_idle(qp);
	finish(qp, 1);
}

/* 68 (rev 1 case 31; rev 2's 35): a request-free IO's error with DNR = 1: RELEASE is written before the callback
 * (the last D slot at the callback is the RELEASE of its tag), the error is delivered once and printed once */
static void
case_fast_error_dnr(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	struct fio *f = &g_fio[6800];

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	mt_plan(6800, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, true);
	CHECK(fread4k(qp, 6800) == 0);
	g_print_cpl = 0;
	fpump(qp, 1);
	CHECK(f->ncb == 1 && f->cpl.status.sc == SPDK_NVME_SC_NAMESPACE_NOT_READY && f->cpl.status.dnr == 1);
	CHECK(f->dkind_cb == IAU_TILE_K_RELEASE && f->dd2_cb == f->cpl.cid && f->cpl.cid == mt_seen(6800)->cid[0]);
	CHECK(g_print_cpl == 1 && iq->st.releases == 1 && iq->st.err == 1 && iq->st.retries == 0);
	CHECK(f->qd_cb == 0 && f->nor_cb == 0 && qp->num_outstanding_reqs == 0);
	check_idle(qp);
	run_fast(qp, 6810, 20, 8);	/* the slot was released: the route goes on */
	finish(qp, 1);
}

/* 69 (rev 1 case 32; rev 2's 36): FUA and LR reach the SSD's cdw12 bits 30 / 31 (d0 flags [2] / [3]); a WRITE is
 * opcode 1 */
static void
case_fast_flags(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	const uint32_t fl[4] = { 0, SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS, SPDK_NVME_IO_FLAGS_LIMITED_RETRY,
				 SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS | SPDK_NVME_IO_FLAGS_LIMITED_RETRY
			       };
	uint32_t i;
	uint64_t w;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	for (i = 0; i < 4; i++) {
		w = iq->ring->d_written;
		CHECK(fio_sub(qp, 6900 + i, 8, SPDK_NVME_OPC_WRITE, fl[i], g_buf) == 0);
		CHECK(iau_tile_d0_flags(dword(iq, w, 0)) == ((i & 1) ? IAU_TILE_F_FUA : 0) + ((i & 2) ? IAU_TILE_F_LR : 0));
		CHECK(iau_tile_d0_opc(dword(iq, w, 0)) == SPDK_NVME_OPC_WRITE);
	}
	fpump(qp, 4);
	for (i = 0; i < 4; i++) {
		struct spdk_nvme_cmd s = seen_sqe(6900 + i, 0);

		CHECK(g_fio[6900 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[6900 + i].cpl));
		CHECK(s.opc == SPDK_NVME_OPC_WRITE && s.cdw12 == (7u | fl[i]));
	}
	finish(qp, 1);
}

/* 70 (rev 1 case 33; rev 2's 37): beyond two pages the engine builds the PRP list (the SSD's prp2 is the engine's
 * per-slot list, holding the pages after the first); two pages: prp2 = the second page; 128 KiB at a 512 B offset
 * (33 pages, a 32-entry list) */
static void
case_fast_prp_list(void)
{
	struct spdk_nvme_qpair *qp;
	struct spdk_nvme_cmd s;
	const uint64_t *list;
	uint64_t b = (uintptr_t)g_buf;
	uint32_t i;

	setup_fast();
	qp = fast_qpair(1);
	CHECK(fio_sub(qp, 7000, 128, SPDK_NVME_OPC_READ, 0, g_buf) == 0);		/* 64 KiB */
	CHECK(fio_sub(qp, 7001, 16, SPDK_NVME_OPC_READ, 0, g_buf) == 0);		/* 8 KiB */
	CHECK(fio_sub(qp, 7002, 256, SPDK_NVME_OPC_READ, 0, g_buf + 512) == 0);	/* 128 KiB, 33 pages */
	fpump(qp, 3);
	s = seen_sqe(7000, 0);
	CHECK(s.dptr.prp.prp1 == b && s.dptr.prp.prp2 != 0 && s.dptr.prp.prp2 != b + 4096 && (s.dptr.prp.prp2 & 7) == 0);
	list = (const uint64_t *)(uintptr_t)s.dptr.prp.prp2;	/* the model target runs in this process */
	for (i = 0; i < 15; i++) {
		CHECK(list[i] == b + 4096ull * (i + 1));
	}
	s = seen_sqe(7001, 0);
	CHECK(s.dptr.prp.prp1 == b && s.dptr.prp.prp2 == b + 4096);
	s = seen_sqe(7002, 0);
	CHECK(s.dptr.prp.prp1 == b + 512 && s.cdw12 == 255);
	list = (const uint64_t *)(uintptr_t)s.dptr.prp.prp2;
	for (i = 0; i < 32; i++) {
		CHECK(list[i] == b + 4096ull * (i + 1));
	}
	for (i = 7000; i < 7003; i++) {
		CHECK(g_fio[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[i].cpl));
	}
	finish(qp, 1);
}

/* 71 (rev 1 case 34; rev 2's 38): every credit in flight: the fast submit declines and the normal path (the generic
 * layer: the transport's -EAGAIN) queues the request; while it is queued, request-free submits decline too (FIFO
 * order behind it) and queue; the queued requests are resubmitted as credits come back; each IO completes once */
static void
case_fast_credits(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint64_t qr;
	uint32_t i, id = 7100, nq = 0;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	mt_set_lat(50);
	while (qp->queue_depth < iq->credits) {
		CHECK(fread4k(qp, id++) == 0);
	}
	qr = nvme_pcie_qpair(qp)->stat->queued_requests;
	for (i = 0; i < 5; i++) {
		/* a declined IO's stock body (nvme_ns_cmd_rw_contig(): here the generic submit of a READ) */
		declines(&g_ns, qp, g_buf, NULL, 7300 + i, 8, 0, SPDK_NVME_OPC_READ);
		CHECK(gen_submit(qp, 7300 + i) == 0 && g_io[7300 + i].queued == 1);
		nq++;
	}
	CHECK(STAILQ_EMPTY(&qp->queued_req) == false && g_queued[1] == 5);
	CHECK(nvme_pcie_qpair(qp)->stat->queued_requests == qr + 1);	/* the first hit the transport; the rest queued behind */
	fpump(qp, g_fcb_total + g_cb_total + (id - 7100) + nq);
	for (i = 7100; i < id; i++) {
		CHECK(g_fio[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[i].cpl));
	}
	for (i = 0; i < 5; i++) {
		CHECK(g_io[7300 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[7300 + i].cpl));
		CHECK(mt_seen(7300 + i)->n == 1);
	}
	CHECK(g_queued[1] == 0 && STAILQ_EMPTY(&qp->queued_req));
	check_idle(qp);
	finish(qp, 1);
}

/* the deliveries a qpair poll makes, without host_poll()'s callback count (NULL cb_fn completions call nothing) */
static int32_t
raw_poll(struct spdk_nvme_qpair *qp)
{
	int32_t rc = spdk_nvme_qpair_process_completions(qp, 0);

	CHECK(rc >= 0);
	return rc;
}

/* 72 (STATE note: a NULL cb_fn is safe): request-free IO with a NULL cb_fn completes without a call on every path:
 * the fast record (inline compare: w0 = 0 is never the request completion), the generic path while an error
 * injection is armed (inl = NVME_IAU_W0_NEVER), a PARKED DNR = 0 retry (pending entry with w0 = 0, then the cold
 * retried success), a DNR = 1 error (RELEASE, the cold delivery), and the CLOSED walk (end_unfetched()) after the
 * target's disable; the credit and num_outstanding_reqs come back each time */
static void
case_fast_null_cb(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint32_t i, n;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	for (i = 0; i < 8; i++) {
		CHECK(fio_sub_ns(&g_ns, qp, 7200 + i, 7200 + i, 8, SPDK_NVME_OPC_READ, 0, g_buf, NULL) == 0);
	}
	CHECK(qp->queue_depth == 8 && qp->num_outstanding_reqs == 8);
	for (i = 0, n = 0; n < 8; i++) {
		CHECK(i < 1000);
		step();
		n += (uint32_t)raw_poll(qp);
	}
	CHECK(qp->queue_depth == 0 && qp->num_outstanding_reqs == 0 && iq->g->stray == 0);
	/* armed injection: the in-flight ones take the generic path */
	for (i = 0; i < 4; i++) {
		CHECK(fio_sub_ns(&g_ns, qp, 7210 + i, 7210 + i, 8, SPDK_NVME_OPC_READ, 0, g_buf, NULL) == 0);
	}
	CHECK(raw_poll(qp) == 0);	/* rung */
	for (i = 0; i < 10; i++) {
		step();
	}
	TAILQ_INSERT_TAIL(&qp->err_cmd_head, &g_ec, link);
	CHECK(raw_poll(qp) == 4 && qp->queue_depth == 0 && qp->num_outstanding_reqs == 0);
	TAILQ_REMOVE(&qp->err_cmd_head, &g_ec, link);
	/* a retried error (DNR = 0) and a final one (DNR = 1) */
	mt_plan(7220, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	mt_plan(7221, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, true);
	CHECK(fio_sub_ns(&g_ns, qp, 7220, 7220, 8, SPDK_NVME_OPC_READ, 0, g_buf, NULL) == 0);
	CHECK(fio_sub_ns(&g_ns, qp, 7221, 7221, 8, SPDK_NVME_OPC_READ, 0, g_buf, NULL) == 0);
	for (i = 0; i < 1000 && qp->queue_depth != 0; i++) {
		step();
		(void)raw_poll(qp);
	}
	CHECK(qp->queue_depth == 0 && qp->num_outstanding_reqs == 0 && iq->n_pend == 0);
	CHECK(mt_seen(7220)->n == 2 && mt_seen(7221)->n == 1 && iq->st.reissues == 1 && iq->st.releases == 1);
	/* the CLOSED walk: 4 fetched (ABORTED records), 4 written after the detach-time d_tail (ended by the walk) */
	mt_set_lat(100000);
	for (i = 0; i < 4; i++) {
		CHECK(fio_sub_ns(&g_ns, qp, 7230 + i, 7230 + i, 8, SPDK_NVME_OPC_READ, 0, g_buf, NULL) == 0);
	}
	(void)raw_poll(qp);		/* rung */
	mt_engine_step(g_md_now / 1000);
	mt_disable();
	for (i = 0; i < 4; i++) {
		CHECK(fio_sub_ns(&g_ns, qp, 7240 + i, 7240 + i, 8, SPDK_NVME_OPC_READ, 0, g_buf, NULL) == 0);
	}
	CHECK(qp->queue_depth == 8);
	(void)raw_poll(qp);
	CHECK(iq->state == NVME_IAU_RT_GONE && qp->queue_depth == 0 && qp->num_outstanding_reqs == 0);
	for (i = 0; i < 4; i++) {
		CHECK(mt_seen(7240 + i)->n == 0);
	}
	mt_set_lat(2);
	CHECK(hconnect(qp) == 0 && iq->state == NVME_IAU_RT_ACTIVE && qp->iau_fast == 1);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);
	finish(qp, 1);
}

/* case 73's callback hook: a callback of a record consumed while the route still looks ACTIVE (7300..7307) resubmits a
 * request-free read (7400..7407: its descriptor comes after the detach-time d_tail, never fetched); a callback of one
 * the CLOSED walk ends (7400..7407) tries again (7500..7507): the route is GONE first, so the fast path declines */
static uint32_t g_73_resub, g_73_decl;
static void
hook73(struct fio *f)
{
	uint32_t id = (uint32_t)(f - g_fio);

	if (id >= 7300 && id < 7308) {
		g_73_resub += fread4k(f->qp, id + 100) == 0;
	} else if (id >= 7400 && id < 7408) {
		g_73_decl += fread4k(f->qp, id + 100) == NVME_IAU_DECLINE;
	}
}

/* 73 (STATE note: request-free IO ends at CLOSED): on a private ring the request-free IO whose descriptors come after
 * the engine's final fetch end at the CLOSED R_DETACHED (end_unfetched(): GCB d_head .. d_written) with
 * ABORTED_SQ_DELETION, dnr, tag NONE, exactly once, never reaching the SSD: 8 written by the application after the
 * disable (7600..7607) and 8 by callbacks while the route still looked ACTIVE (7400..7407); a RAW request among them
 * (inflight[]: abort_leftovers()) whose SQE slot reads as a route-0, gen-0 IO kind with a non-zero w0 is skipped,
 * not delivered. d_written and last_w are not changed by the walk. A parked request-free IO whose REISSUE is written
 * after the disable: its pending entry is delivered by R_DETACHED once and the REISSUE (a control) is skipped. The
 * reconnects are not LOST and the next incarnation's request-free IO runs */
static void
case_fast_closed_private(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	const uint64_t *sqe;
	uint64_t w0, lw;
	uint32_t i;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	CHECK(iq->gen == 0);	/* a private route's first incarnation: the RAW SQE slot below reads as gen 0 */
	mt_set_lat(100000);
	for (i = 7300; i < 7308; i++) {
		CHECK(fread4k(qp, i) == 0);
	}
	CHECK(host_poll(qp, 0) == 0);		/* rung */
	mt_engine_step(g_md_now / 1000);	/* fetched: busy at the SSD */
	mt_disable();
	mt_set_lat(2);
	/* the application writes more after the disable (the host does not know yet) */
	for (i = 7600; i < 7604; i++) {
		CHECK(fread4k(qp, i) == 0);
	}
	CHECK(submit_io(qp, 7650, K_RAW) == 0);
	sqe = (const uint64_t *)(iq->ring->d + (size_t)((iq->ring->d_written - 1) % iq->ring->d_entries) * 64);
	CHECK(dkind(iq, iq->ring->d_written - 2) == IAU_TILE_K_RAW);
	CHECK(iau_tile_d0_kind(sqe[0]) == IAU_TILE_K_IO && iau_tile_d0_route(sqe[0]) == 0 && iau_tile_d0_gen(sqe[0]) == 0);
	CHECK(sqe[5] == 7650);	/* its "w0" (cdw10 | cdw11 << 32) would be called if it were taken for a descriptor */
	for (i = 7604; i < 7608; i++) {
		CHECK(fread4k(qp, i) == 0);
	}
	w0 = iq->ring->d_written;
	g_fcb_hook = hook73;
	CHECK(host_poll(qp, 0) == 8 + 8 + 8 + 1);	/* 8 ABORTED records; at CLOSED 16 request-free and the RAW */
	g_fcb_hook = NULL;
	CHECK(g_73_resub == 8 && g_73_decl == 8 && iq->state == NVME_IAU_RT_GONE);
	CHECK(iq->ring->d_written == w0 + 8 && iq->last_w == w0 + 8);	/* the 8 resubmits, before the CLOSED */
	lw = iq->last_w;
	for (i = 0; i < 8; i++) {
		struct fio *f = &g_fio[7300 + i], *r = &g_fio[7400 + i], *a = &g_fio[7600 + i];

		CHECK(f->ncb == 1 && f->cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION && f->cpl.cid != IAU_TILE_TAG_NONE);
		CHECK(r->ncb == 1 && r->cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION && r->cpl.status.dnr == 1);
		CHECK(r->cpl.cid == IAU_TILE_TAG_NONE && mt_seen(7400 + i)->n == 0 && !g_fio[7500 + i].submitted);
		CHECK(a->ncb == 1 && a->cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION && a->cpl.status.dnr == 1);
		CHECK(a->cpl.cid == IAU_TILE_TAG_NONE && mt_seen(7600 + i)->n == 0 && a->icc_cb == 1);
	}
	CHECK(g_io[7650].ncb == 1 && g_io[7650].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	CHECK(qp->queue_depth == 0 && qp->num_outstanding_reqs == 0 && g_fout[1] == 0 && g_out[1] == 0);
	CHECK(iq->ring->d_written == lw && iq->st.declined == 8);	/* the walk wrote nothing */
	CHECK(hconnect(qp) == 0 && iq->state == NVME_IAU_RT_ACTIVE && qp->iau_fast == 1 && iq->gen == 1);
	henable(qp);
	/* a parked request-free IO; the disable after its PARKED record is in R; the host's REISSUE comes after the
	 * engine's final fetch */
	mt_plan(7700, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(fread4k(qp, 7700) == 0);
	CHECK(host_poll(qp, 0) == 0);		/* rung */
	for (i = 0; i < 50 && mt_mstat(1, "rec_err_parked") < 1; i++) {
		step();
	}
	CHECK(mt_mstat(1, "rec_err_parked") == 1);
	mt_disable();
	CHECK(host_poll(qp, 0) == 1);	/* PARKED: REISSUE + a pending entry; CLOSED delivers the pending entry */
	CHECK(g_fio[7700].ncb == 1 && g_fio[7700].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	CHECK(g_fio[7700].cpl.cid != IAU_TILE_TAG_NONE && iq->st.reissues == 1 && mt_seen(7700)->n == 1);
	CHECK(dcount(iq, iq->ring->d_written - 1, iq->ring->d_written, IAU_TILE_K_REISSUE, 0xFFFF) == 1);
	CHECK(iq->n_pend == 0 && qp->queue_depth == 0 && qp->num_outstanding_reqs == 0);
	CHECK(hconnect(qp) == 0 && iq->state == NVME_IAU_RT_ACTIVE);
	henable(qp);
	run_fast(qp, 7800, 30, 8);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);
	finish(qp, 1);
}

/* a descriptor written on ring r as a host would (inject_ctrl()'s way, no doorbell): an IO kind of route / gen with
 * the given w0 / w1 */
static void
inject_io(struct nvme_iau_ring *r, uint16_t route, uint8_t gen, uint64_t w0, uint64_t w1)
{
	uint64_t *sl = (uint64_t *)(r->d + (size_t)r->d_tail * r->stride);

	memset(sl, 0, r->stride);
	sl[0] = iau_tile_d0(SPDK_NVME_OPC_READ, 0, route, 7, iau_tile_cflags(0, gen));
	sl[5] = w0;
	sl[6] = w1;
	r->d_tail = r->d_tail + 1 == r->d_entries ? 0 : r->d_tail + 1;
	r->d_written++;
}

/* 74 (STATE note: the walk on a shared ring): K = 2, members a (route 0) and c (route 2) on ring 0, b (route 1) on
 * ring 1, one controller. Request-free IO in flight on all three, the controller's disable (every member detaches;
 * each ring's last member: final fetch + CLOSED), then more request-free IO written on all three: at each ring's
 * CLOSED the walk (GCB d_head .. d_written of THAT ring) ends exactly the request-free IO of that ring's routes, each
 * on its own qpair (the d0 route); a descriptor of a route without a member, or with another gen, is skipped (white
 * box: its w0 is not a function). d_written and last_w are not moved by the walk; every member is drained, deletes
 * without LOST, and the rejoined rings run request-free IO */
static void
case_fast_closed_shared(void)
{
	struct spdk_nvme_qpair *a, *b, *c, *m[3];
	struct nvme_iau_group *g;
	uint64_t w[2];
	uint32_t i, j;

	setenv("SPDK_IAU_FAST", "1", 1);
	setup_group(2, 2048);
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	c = gmember(NULL, 3, true);
	m[0] = a;
	m[1] = b;
	m[2] = c;
	g = GG(a);
	CHECK(pg_poll() >= 0);
	CHECK(IQ(a)->route == 0 && IQ(b)->route == 1 && IQ(c)->route == 2 && IQ(a)->ring == IQ(c)->ring);
	CHECK(a->iau_fast == 1 && b->iau_fast == 1 && c->iau_fast == 1);
	CHECK(stderr_lines("IAU_TILE_QPAIR ", " fast=1 ", " private=0", NULL) == 3);
	mt_set_lat(100000);
	for (j = 0; j < 3; j++) {
		for (i = 0; i < 4; i++) {
			CHECK(fread4k(m[j], 7400 + 10 * j + i) == 0);
		}
	}
	CHECK(pg_poll() >= 0);		/* rung */
	mt_engine_step(g_md_now / 1000);
	mt_disable();
	for (j = 0; j < 3; j++) {
		for (i = 0; i < 4; i++) {
			CHECK(fread4k(m[j], 7500 + 10 * j + i) == 0);
		}
	}
	/* white box: a route with no member and a stale gen of route 0, after the IOs on ring 0 (w0 not a function) */
	inject_io(&g->ring[0], 4, IQ(a)->gen, 0xDEAD0001, 0);
	inject_io(&g->ring[0], 0, iau_tile_member_gen_next(IQ(a)->gen), 0xDEAD0002, 0);
	w[0] = g->ring[0].d_written;
	w[1] = g->ring[1].d_written;
	mt_set_lat(2);
	CHECK(pg_poll() == -ENXIO);	/* the members failed (target-initiated detach; R4) */
	for (j = 0; j < 3; j++) {
		struct nvme_iau_qpair *iq = IQ(m[j]);

		CHECK(iq->state == NVME_IAU_RT_GONE && m[j]->queue_depth == 0 && m[j]->num_outstanding_reqs == 0);
		CHECK(g_cbq[m[j]->id] == 8 && g_fout[m[j]->id] == 0);
		CHECK(iq->last_w == g->ring[iq->route % 2].d_written);
		for (i = 0; i < 4; i++) {
			struct fio *f0 = &g_fio[7400 + 10 * j + i], *f1 = &g_fio[7500 + 10 * j + i];

			CHECK(f0->ncb == 1 && f0->cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION && f0->qp == m[j]);
			CHECK(f1->ncb == 1 && f1->cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION && f1->qp == m[j]);
			CHECK(f1->cpl.status.dnr == 1 && f1->cpl.cid == IAU_TILE_TAG_NONE && f1->cpl.sqid == iq->route);
			CHECK(mt_seen(7500 + 10 * j + i)->n == 0);
			CHECK(f1->tgicc_cb == 1);	/* inside the group pass */
		}
	}
	CHECK(g->ring[0].d_written == w[0] && g->ring[1].d_written == w[1]);	/* the walks wrote nothing */
	CHECK(g->gr[0].closed && g->gr[1].closed && mt_rings() == 0);
	/* the application disconnects and reconnects them: the rings reset, request-free IO runs */
	for (j = 0; j < 3; j++) {
		hdisconnect(m[j]);
		CHECK(hconnect(m[j]) == 0 && IQ(m[j])->state == NVME_IAU_RT_ACTIVE && m[j]->iau_fast == 1);
	}
	CHECK(pg_poll() >= 0);
	for (j = 0; j < 3; j++) {
		for (i = 0; i < 8; i++) {
			CHECK(fread4k(m[j], 7600 + 10 * j + i) == 0);
		}
	}
	fgpump(g_fcb_total + g_cb_total + 24);
	for (j = 0; j < 3; j++) {
		for (i = 0; i < 8; i++) {
			CHECK(g_fio[7600 + 10 * j + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[7600 + 10 * j + i].cpl));
		}
	}
	hfree(a);
	hfree(b);
	hfree(c);
	CHECK(pg_destroy() == 0);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
	check_no_ssd_db();
}

/* case 75: the removed A's own callback frees A (as case 38's, for request-free IO) */
static uint32_t g_75_freed;
static void
hook75(struct fio *f)
{
	if ((uint32_t)(f - g_fio) == 7800) {
		CHECK(f->qp->poll_group == NULL && f->qp->in_completion_context == 1);
		CHECK(spdk_nvme_ctrlr_free_io_qpair(f->qp) == 0);
		CHECK(f->qp->delete_after_completion_context == 1 && g_freed[1] == 0);	/* deferred */
		g_75_freed++;
	}
}

/* 75 (STATE note: removed members' request-free records): A and B on one ring, request-free reads on both; the
 * application disconnects A (FLUSH) and removes it from the poll group (route_qp cleared), so A's request-free
 * records leave the fast record path: slow_record() delivers them (cold_cb(): A's own completion context, no poll
 * group), each once, credit and num_outstanding_reqs back first; A's first callback frees A: deferred, carried out
 * by the attention pass (not LOST, the ring not tainted), whose delete ends A's other reads (still at the SSD) with
 * ABORTED_SQ_DELETION through A's own drain; B's request-free records keep the fast path inside the group pass */
static void
case_fast_removed_member(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint32_t i;

	setenv("SPDK_IAU_FAST", "1", 1);
	setup_group(1, 2048);
	a = gmember(NULL, 1, false);
	b = gmember(NULL, 2, false);
	g = GG(a);
	CHECK(pg_poll() >= 0 && a->iau_fast == 1 && b->iau_fast == 1);
	for (i = 0; i < 4; i++) {
		mt_set_lat_id(7800 + i, 20 + i);
		CHECK(fread4k(a, 7800 + i) == 0);	/* rung at the submit (no delay_cmd_submit) */
		CHECK(fread4k(b, 7810 + i) == 0);
	}
	mt_engine_step(g_md_now / 1000);
	hdisconnect(a);
	CHECK(IQ(a)->state == NVME_IAU_RT_FLUSHING && pg_remove(a) == 0 && a->poll_group == NULL);
	CHECK(g->route_qp[0] == NULL && g->route[0] == IQ(a));
	g_fcb_hook = hook75;
	for (i = 0; i < 400 && (g_freed[1] == 0 || g_fcb_total < 8); i++) {
		step();
		CHECK(pg_poll() >= 0);
	}
	g_fcb_hook = NULL;
	CHECK(g_75_freed == 1 && g_freed[1] == 1 && g->n_members == 1 && TAILQ_EMPTY(&g->dead));
	for (i = 0; i < 4; i++) {
		struct fio *fa = &g_fio[7800 + i], *fb = &g_fio[7810 + i];

		/* the first succeeds; the free it asks for deletes A while the others are at the SSD: they end
		 * ABORTED_SQ_DELETION through A's own drain; every one once, in A's own completion context */
		CHECK(fa->ncb == 1 && fa->icc_cb == 1 && fa->tgicc_cb == 2);
		CHECK(i == 0 ? !spdk_nvme_cpl_is_error(&fa->cpl) : (!spdk_nvme_cpl_is_error(&fa->cpl) ||
				fa->cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION));
		CHECK(fb->ncb == 1 && !spdk_nvme_cpl_is_error(&fb->cpl) && fb->tgicc_cb == 1);
	}
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=1 ", " sub_fast=4 ", " lost=0 ", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && !g->gr[0].tainted && !g->keep && g->stray == 0);
	run_fast(b, 7820, 12, 4);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* the resubmit hook of case 76: every completion resubmits a request-free read on its own qpair */
static uint32_t g_76_next, g_76_stop;
static void
hook76(struct fio *f)
{
	if (g_76_next < g_76_stop) {
		CHECK(fread4k(f->qp, g_76_next++) == 0);
	}
}

/* 76 (the group pass with request-free IO): K = 2, four members (two per ring), QD 16 each, every completion resubmits
 * a request-free read (perf's pattern) until 4000 IOs: each once; the request-free records take the generic record
 * path (w0 is the user's callback, not nvme_iau_req_done) inside the group pass (the poll group's
 * in_completion_context); the doorbells per busy poll stay within K + K x floor(R / N) at the default N = 64; the
 * group's records = 4000 IO records */
static void
case_fast_group_pass(void)
{
	struct spdk_nvme_qpair *m[4];
	struct nvme_iau_group *g;
	uint64_t rec0, db0, max_r = 0;
	uint32_t i, j, guard;
	int64_t rc;

	setenv("SPDK_IAU_FAST", "1", 1);
	setup_group(2, 4096);
	for (i = 0; i < 4; i++) {
		m[i] = gmember(NULL, (uint16_t)(i + 1), true);
	}
	g = GG(m[0]);
	CHECK(g->db_batch == NVME_IAU_DB_BATCH_DEFAULT && NVME_IAU_DB_BATCH_DEFAULT == 64);
	CHECK(pg_poll() >= 0);
	rec0 = g->records;
	g_76_next = 8000 + 64;
	g_76_stop = 8000 + 4000;
	for (i = 0; i < 4; i++) {
		for (j = 0; j < 16; j++) {
			CHECK(fread4k(m[i], 8000 + 16 * i + j) == 0);
		}
	}
	g_fcb_hook = hook76;
	for (guard = 0; g_fcb_total < 4000; guard++) {
		CHECK(guard < 200000);
		step();
		db0 = g->doorbells;
		rc = pg_poll();
		CHECK(rc >= 0);
		CHECK(g->doorbells - db0 <= g->k + g->k * ((uint64_t)rc / g->db_batch));
		max_r = spdk_max(max_r, (uint64_t)rc);
	}
	g_fcb_hook = NULL;
	for (i = 8000; i < 12000; i++) {
		CHECK(g_fio[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[i].cpl) && g_fio[i].tgicc_cb == 1);
	}
	CHECK(g->records - rec0 == 4000 && g->stray == 0);
	for (i = 0; i < 4; i++) {
		CHECK(m[i]->queue_depth == 0 && m[i]->num_outstanding_reqs == 0);
		CHECK(IQ(m[i])->st.sub_fast > 0 && IQ(m[i])->st.sub_req == 0);
		hfree(m[i]);
	}
	printf("    max records per group poll %" PRIu64 "\n", max_r);
	CHECK(pg_destroy() == 0);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

/* 77 (configuration and iau_fast's lifecycle): SPDK_IAU_FAST=1 needs SPDK_IAU_TILE=1 and refuses the 48 B stride; it
 * is accepted with group rings; without it no qpair gets the fast path (fast=0); iau_fast is cleared when the target
 * detaches a live route (route_gone()) and set again by the reconnect (fast=1 on both QPAIR lines), with the
 * namespace's bounds re-latched */
static void
case_fast_lifecycle(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;

	CHECK(cfg_rc("SPDK_IAU_FAST", "1", NULL, NULL) == 1);
	CHECK(cfg_rc("SPDK_IAU_TILE", "1", "SPDK_IAU_FAST", "1") == 0 && g_nvme_iau_cfg.fast == 1);
	setenv("SPDK_IAU_DESC_STRIDE", "48", 1);
	{
		char err[256];

		setenv("SPDK_IAU_TILE", "1", 1);
		setenv("SPDK_IAU_FAST", "1", 1);
		CHECK(nvme_iau_cfg_load(err, sizeof(err)) == -EINVAL && strstr(err, "SPDK_IAU_FAST") != NULL);
		unsetenv("SPDK_IAU_DESC_STRIDE");
		setenv("SPDK_IAU_GROUP", "1", 1);
		CHECK(nvme_iau_cfg_load(err, sizeof(err)) == 0 && g_nvme_iau_cfg.fast == 1 && g_nvme_iau_cfg.group == 1);
		unsetenv("SPDK_IAU_GROUP");
		unsetenv("SPDK_IAU_FAST");
	}
	/* no SPDK_IAU_FAST: no fast path on an eligible namespace */
	setup(NULL, false);
	qp = make_qpair(1, true);
	CHECK(qp->iau_fast == 0 && IQ(qp)->fast_nlb == 0 && stderr_lines("IAU_TILE_QPAIR qid=1 ", " fast=0 ", NULL) == 1);
	finish(qp, 1);
	setenv("SPDK_IAU_FAST", "1", 1);
	setup_ops();
	CHECK(g_nvme_iau_cfg.fast == 1);
	qp = make_qpair(2, true);
	iq = IQ(qp);
	CHECK(qp->iau_fast == 1);
	run_fast(qp, 7700, 20, 8);
	mt_disable();	/* the target detaches the live route */
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == 0 && iq->state == NVME_IAU_RT_GONE && qp->iau_fast == 0);
	g_ns.sectors_per_max_io = 128;	/* re-latched at the reconnect */
	CHECK(hconnect(qp) == 0 && iq->state == NVME_IAU_RT_ACTIVE && qp->iau_fast == 1 && iq->fast_nlb == 128);
	henable(qp);
	g_ns.sectors_per_max_io = 256;
	CHECK(stderr_lines("IAU_TILE_QPAIR qid=2 ", " fast=1 ", NULL) == 2);
	run_fast(qp, 7800, 20, 8);
	finish(qp, 2);
}

/* 78 (DV19: request-free IO that cannot end): a removed controller (qpair_abort_reqs, then the delete) completes the
 * request-backed IO in flight once each and counts the request-free IO in flight as lost (IAU_TILE_LOST n= /
 * IAU_TILE_STATS lost=), with no callback for them. P4.10d (DV19 case 3 fixed): a delete during a reset before its
 * disable runs the disable, then drains: every IO once, nothing lost (the residual: case 109) */
static void
case_fast_lost(void)
{
	struct spdk_nvme_qpair *qp;
	uint32_t i;

	setup_fast();
	qp = fast_qpair(1);
	mt_set_lat(100000);
	for (i = 0; i < 3; i++) {
		CHECK(fread4k(qp, 7900 + i) == 0);
		CHECK(submit_io(qp, 7910 + i, K_READ) == 0);
	}
	(void)host_poll(qp, 0);
	g_pc->ctrlr.is_failed = true;
	g_pc->ctrlr.is_removed = true;
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == -ENXIO);	/* the generic layer's removed-controller aborts */
	for (i = 0; i < 3; i++) {
		CHECK(g_io[7910 + i].ncb == 1 && g_io[7910 + i].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
		CHECK(g_fio[7900 + i].ncb == 0);
	}
	CHECK(stderr_lines("IAU_TILE_LOST qid=1 n=3 reason=removed", NULL) == 1);
	CHECK(qp->queue_depth == 3 && g_out[1] == 0);
	/* P4.10a (P4.9 review M1): the generic layer calls qpair_abort_reqs at every poll of a removed controller; the
	 * LOST line is printed once */
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == -ENXIO);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 1);
	g_hq = qp;
	(void)hfree(qp);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=1 ", " lost=3 ", NULL) == 1);
	mt_vanish(1);	/* the removed device's queues are gone at the model target too (it touches no freed memory) */
	g_pc->ctrlr.is_failed = false;
	g_pc->ctrlr.is_removed = false;
	/* a controller in reset, before its disable (is_disconnecting, the admin queue DISCONNECTING): P4.10d, the delete
	 * runs the disable (the target's final fetch answers the rung, never fetched descriptors), then drains: every IO
	 * ends once, nothing lost (before P4.10d: the request-free IO counted lost, reason=reset) */
	qp = fast_qpair(2);
	for (i = 0; i < 2; i++) {
		CHECK(fread4k(qp, 7920 + i) == 0);
		CHECK(submit_io(qp, 7930 + i, K_READ) == 0);
	}
	(void)host_poll(qp, 0);
	reset_begin(g_pc, 1, 0);
	g_hq = qp;
	(void)hfree(qp);
	for (i = 0; i < 2; i++) {
		CHECK(g_io[7930 + i].ncb == 1 && g_io[7930 + i].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
		CHECK(g_fio[7920 + i].ncb == 1 && g_fio[7920 + i].cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION);
	}
	CHECK(stderr_lines("IAU_TILE_LOST qid=2", NULL) == 0 && stderr_lines("IAU_TILE_RESET_DISABLE qid=2 done=1 ", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=2 ", " lost=0 ", NULL) == 1);
	reset_disable_wait(g_pc);
	reset_reconnect(g_pc);
	g_pc->ctrlr.is_resetting = false;
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* case 79's hook: C's orphan records (7950..7953, consumed while C still looks ACTIVE) resubmit a request-free read
 * (7970..7973: written after the engine's final fetch); the walk's deliveries of those (7970..7973) try again
 * (7990..7993): every route of the closed ring is GONE first, so the fast path declines */
static uint32_t g_79_resub, g_79_decl;
static void
hook79(struct fio *f)
{
	uint32_t id = (uint32_t)(f - g_fio);

	if (id >= 7950 && id < 7954) {
		g_79_resub += fread4k(f->qp, id + 20) == 0;
	} else if (id >= 7970 && id < 7974) {
		g_79_decl += fread4k(f->qp, id + 20) == NVME_IAU_DECLINE;
	}
}

/* 79 (the walk's order on a shared ring): a route still ACTIVE at its ring's CLOSED R_DETACHED. A and C on one ring;
 * C's device vanishes (the engine drops C without a record: emit=false, no R_DETACHED for C), C's application keeps
 * submitting request-free reads (rung, not fetched); the controller's disable detaches A, the ring's last member: the
 * final fetch answers C's reads with orphan ABORTED_SQ_DELETION records, then CLOSED. The host consumes those orphan
 * records while C still looks ACTIVE, and their callbacks resubmit after the final fetch; at the CLOSED every route of
 * the ring goes GONE BEFORE the walk ends those resubmits, so the walk's callbacks cannot write past its end (their
 * submits decline): every IO once, nothing left in flight, no LOST */
static void
case_fast_closed_active_route(void)
{
	struct spdk_nvme_qpair *a, *c;
	struct nvme_iau_group *g;
	uint32_t i;

	setenv("SPDK_IAU_FAST", "1", 1);
	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	c = gmember(NULL, 2, true);
	g = GG(a);
	CHECK(pg_poll() >= 0 && IQ(c)->route == 1 && IQ(c)->ring == IQ(a)->ring);
	mt_vanish(2);		/* C's member dropped without records; the ring stays bound (A) */
	CHECK(mt_rings() == 1);
	for (i = 0; i < 4; i++) {
		CHECK(fread4k(c, 7950 + i) == 0);
	}
	CHECK(pg_poll() >= 0);	/* rung, not fetched (no engine step) */
	mt_disable();		/* A, the last member: final fetch (C's 4: orphan records), then CLOSED */
	CHECK(mt_rings() == 0 && mt_rstat(1, "orphan_io") == 4);
	g_fcb_hook = hook79;
	(void)pg_poll();
	g_fcb_hook = NULL;
	CHECK(g_79_resub == 4 && g_79_decl == 4 && g->gr[0].closed);
	for (i = 0; i < 4; i++) {
		struct fio *o = &g_fio[7950 + i], *r = &g_fio[7970 + i];

		CHECK(o->ncb == 1 && o->cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION && o->cpl.cid == IAU_TILE_TAG_NONE);
		CHECK(r->ncb == 1 && r->cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION && r->cpl.status.dnr == 1);
		CHECK(r->cpl.cid == IAU_TILE_TAG_NONE && mt_seen(7970 + i)->n == 0 && !g_fio[7990 + i].submitted);
	}
	CHECK(IQ(c)->state == NVME_IAU_RT_GONE && IQ(a)->state == NVME_IAU_RT_GONE);
	CHECK(c->queue_depth == 0 && c->num_outstanding_reqs == 0 && g_fout[2] == 0 && IQ(c)->st.declined == 4);
	hfree(a);
	hfree(c);
	CHECK(pg_destroy() == 0);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

/* 80 (P4.9b; P4.9 review M4, its mutant R06): a request-free IO at an LBA >= 2^32. The descriptor's d1 is the full
 * 64-bit LBA, as the request path's descriptor of the same command has it (nvme_iau_cmd_rw_fast(),
 * iau_tile_d1_from_cmd()), and the SSD's SQE carries it: cdw10 = its low word (the model SSD's IO id), cdw11 = its high
 * word. A READ with high word 0x89ABCDEF and a FUA WRITE with 0xFFFFFFFF, each completed once */
static void
case_fast_lba64(void)
{
	const uint64_t lba[2] = { (0x89ABCDEFull << 32) | 8000u, (0xFFFFFFFFull << 32) | 8001u };
	const uint8_t opc[2] = { SPDK_NVME_OPC_READ, SPDK_NVME_OPC_WRITE };
	const uint32_t fl[2] = { 0, SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS };
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	struct spdk_nvme_cmd c, sq;
	uint64_t w;
	uint32_t i;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	for (i = 0; i < 2; i++) {
		w = iq->ring->d_written;
		CHECK(fio_sub_ns(&g_ns, qp, 8000 + i, lba[i], 8, opc[i], fl[i], g_buf, fio_cb) == 0);
		CHECK(iq->ring->d_written == w + 1 && iq->st.sub_fast == i + 1u && iq->st.declined == 0);
		memset(&c, 0, sizeof(c));
		c.opc = opc[i];
		c.nsid = 1;
		c.cdw10 = (uint32_t)lba[i];
		c.cdw11 = (uint32_t)(lba[i] >> 32);
		c.cdw12 = 7u | fl[i];
		CHECK(nvme_iau_cmd_rw_fast(iq, &c, (uintptr_t)g_buf));
		CHECK(dword(iq, w, 1) == lba[i] && dword(iq, w, 1) == iau_tile_d1_from_cmd(&c));
		CHECK(dword(iq, w, 0) == nvme_iau_d0_rw_fast(&c, iq->d0_tmpl) && dword(iq, w, 2) == (uintptr_t)g_buf);
	}
	fpump(qp, g_fcb_total + g_cb_total + 2);
	for (i = 0; i < 2; i++) {
		struct fio *f = &g_fio[8000 + i];

		sq = seen_sqe(8000 + i, 0);
		CHECK(f->ncb == 1 && !spdk_nvme_cpl_is_error(&f->cpl) && mt_seen(8000 + i)->n == 1);
		CHECK(sq.opc == opc[i] && sq.nsid == 1 && sq.cdw12 == (7u | fl[i]) && sq.dptr.prp.prp1 == (uintptr_t)g_buf);
		CHECK(sq.cdw10 == (uint32_t)lba[i] && sq.cdw11 == (uint32_t)(lba[i] >> 32));
	}
	CHECK(g_contig_calls == 0);
	finish(qp, 1);
}

/* 81 (P4.9b; P4.9 review M4, its mutant R09): close_ring()'s FLUSHING term. A and C on one shared ring. C's device
 * vanishes (the engine drops C's member without a record: emit=false, the ring stays bound for A) after C's
 * application wrote 4 request-free reads (rung, not fetched); then C is disconnected: FLUSH written, C FLUSHING, and
 * no R_DETACHED will ever come for it (no engine member). The controller's disable detaches A, the ring's last member:
 * the final fetch answers C's reads with orphan ABORTED_SQ_DELETION records, then CLOSED. At the CLOSED, C (FLUSHING)
 * goes GONE with A, so its delete finds nothing to wait for: every IO once, nothing in flight, C's last_w at the
 * ring's d_written, no LOST (a FLUSHING route left FLUSHING would wait out the drain bound and be counted LOST) */
static void
case_fast_closed_flushing_route(void)
{
	struct spdk_nvme_qpair *a, *c;
	struct nvme_iau_group *g;
	uint8_t st_a, st_c;
	bool last_w_ok;
	uint32_t i;

	setenv("SPDK_IAU_FAST", "1", 1);
	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	c = gmember(NULL, 2, true);
	g = GG(a);
	CHECK(pg_poll() >= 0 && IQ(c)->route == 1 && IQ(c)->ring == IQ(a)->ring && c->iau_fast == 1);
	mt_vanish(2);		/* C's member dropped without records; the ring stays bound (A) */
	CHECK(mt_rings() == 1);
	for (i = 0; i < 4; i++) {
		CHECK(fread4k(c, 8100 + i) == 0);
	}
	CHECK(pg_poll() >= 0);	/* rung, not fetched (no engine step) */
	hdisconnect(c);
	CHECK(IQ(c)->state == NVME_IAU_RT_FLUSHING && IQ(c)->flushed == 1);
	CHECK(nvme_qpair_get_state(c) == NVME_QPAIR_DISCONNECTED);
	CHECK(fread4k(c, 8110) == NVME_IAU_DECLINE && IQ(c)->st.declined == 1);	/* a FLUSHING route takes no IO */
	mt_disable();		/* A, the last member: final fetch (C's 4 reads: orphan records), then CLOSED */
	CHECK(mt_rings() == 0 && mt_rstat(1, "orphan_io") == 4);
	(void)pg_poll();
	CHECK(g->gr[0].closed);
	for (i = 0; i < 4; i++) {
		struct fio *o = &g_fio[8100 + i];

		CHECK(o->ncb == 1 && o->cpl.status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION && o->cpl.cid == IAU_TILE_TAG_NONE);
		CHECK(mt_seen(8100 + i)->n == 0);
	}
	CHECK(c->queue_depth == 0 && c->num_outstanding_reqs == 0 && g_fout[2] == 0);
	st_a = IQ(a)->state;
	st_c = IQ(c)->state;
	last_w_ok = IQ(c)->last_w == IQ(c)->ring->d_written;
	g_nvme_iau_drain_us = 2000;	/* a route left FLUSHING would wait this long, then be counted LOST */
	CHECK(hfree(c) && g_freed[2] == 1);
	CHECK(hfree(a) && g_freed[1] == 1);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);
	CHECK(st_c == NVME_IAU_RT_GONE && st_a == NVME_IAU_RT_GONE && last_w_ok);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* ------------------------------------------------------------------ P4.10a: semantics (plan cases 39-52 as 82-95; R04,
 * n4 and the P4.9 review's I1 as 96-101) */

/* an abort's callback (arg = its index in g_abt): exactly once; the route's control credits and D slots at the call */
#define NABT 32
static struct {
	uint32_t		ncb, seq;
	struct spdk_nvme_cpl	cpl;
	uint16_t		ctrl_cb;	/* ctrl_inflight of g_abt_qp at the callback */
	uint64_t		dw_cb;		/* its ring's d_written at the callback */
} g_abt[NABT];
static uint32_t g_abt_seq;
static struct spdk_nvme_qpair *g_abt_qp;

static void
abt_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	uint32_t i = (uint32_t)(uintptr_t)arg;

	CHECK(i < NABT);
	g_abt[i].ncb++;
	CHECK(g_abt[i].ncb == 1);	/* one callback per abort */
	g_abt[i].cpl = *cpl;
	g_abt[i].seq = ++g_abt_seq;
	if (g_abt_qp != NULL && IQ(g_abt_qp)->ring != NULL) {
		g_abt[i].ctrl_cb = IQ(g_abt_qp)->ctrl_inflight;
		g_abt[i].dw_cb = IQ(g_abt_qp)->ring->d_written;
	}
}

/* stock's abort result as the application sees it: status 0, cdw0 bit0 = 1 if nothing was aborted */
static bool
abt_ok(uint32_t i, uint32_t bit0)
{
	return g_abt[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_abt[i].cpl) && g_abt[i].cpl.cdw0 == bit0;
}

/* timeout notices (D9): timeout_cb_fn(timeout_cb_arg, ctrlr, qpair, cid) */
static uint32_t g_tmo_n;
static struct {
	void			*arg;
	struct spdk_nvme_ctrlr	*ctrlr;
	struct spdk_nvme_qpair	*qp;
	uint16_t		cid;
} g_tmo[32];
static void (*g_tmo_hook)(struct spdk_nvme_qpair *qp, uint16_t cid);

static void
tmo_rec(void *arg, struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_qpair *qp, uint16_t cid)
{
	CHECK(g_tmo_n < 32);
	g_tmo[g_tmo_n].arg = arg;
	g_tmo[g_tmo_n].ctrlr = ctrlr;
	g_tmo[g_tmo_n].qp = qp;
	g_tmo[g_tmo_n].cid = cid;
	g_tmo_n++;
	if (g_tmo_hook != NULL) {
		g_tmo_hook(qp, cid);
	}
}

/* spdk_nvme_ctrlr_register_timeout_callback(): us of IO timeout at the harness's 1 GHz ticks */
static void
tmo_setup(uint32_t us)
{
	g_pc->ctrlr.timeout_enabled = true;
	g_proc.timeout_cb_fn = tmo_rec;
	g_proc.timeout_cb_arg = &g_tmo_n;
	g_proc.timeout_io_ticks = (uint64_t)us * 1000;
}

/* the notice whose cid is the tag the SSD saw for IO id (its first execution); -1 if none */
static int
tmo_of(uint32_t id)
{
	uint32_t i;

	for (i = 0; i < g_tmo_n; i++) {
		if (g_tmo[i].cid == mt_seen(id)->cid[0]) {
			return (int)i;
		}
	}
	return -1;
}

/* request-free IO sharing one cb_arg (a cookie, D10): g_ck[k] counts its callbacks by status */
struct ck {
	struct spdk_nvme_qpair	*qp;
	uint32_t		ncb, ok, abrq, sqdel;
	uint16_t		cid[8];
};
static struct ck g_ck[8];

static void
ck_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	struct ck *k = arg;
	struct spdk_nvme_qpair *qp = k->qp;

	CHECK(k >= g_ck && k < g_ck + 8 && k->ncb < 8);
	k->cid[k->ncb++] = cpl->cid;
	/* the credit and the outstanding count are back before the callback (as fio_cb) */
	CHECK(g_fout[qp->id] >= 1);
	g_fout[qp->id]--;
	CHECK(qp->queue_depth == g_out[qp->id] + g_fout[qp->id]);
	CHECK(qp->num_outstanding_reqs == g_out[qp->id] + g_queued[qp->id] + g_fout[qp->id]);
	CHECK(cpl->cdw1 == 0);
	if (!spdk_nvme_cpl_is_error(cpl)) {
		CHECK(cpl->cdw0 == mt_cdw0(cpl->cid));
		k->ok++;
	} else if (cpl->status.sct == SPDK_NVME_SCT_GENERIC && cpl->status.sc == SPDK_NVME_SC_ABORTED_BY_REQUEST) {
		CHECK(cpl->status.dnr == 1);
		k->abrq++;
	} else if (cpl->status.sct == SPDK_NVME_SCT_GENERIC && cpl->status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION) {
		k->sqdel++;
	}
	g_cbq[qp->id]++;
	g_fcb_total++;
}

/* a 4 KiB request-free read of id (the model SSD's IO id = the LBA) with cookie g_ck[k] as its cb_arg */
static int
ck_sub(struct spdk_nvme_qpair *qp, uint32_t id, uint32_t k)
{
	int rc;

	g_ck[k].qp = qp;
	rc = nvme_iau_fast_rw(&g_ns, qp, g_buf, NULL, id, 8, ck_cb, &g_ck[k], SPDK_NVME_OPC_READ, 0, 0, 0);
	if (rc == 0) {
		g_fout[qp->id]++;
	}
	return rc;
}

/* D13: engine slots in use (busy + parked) == host IO credits in use, where no record is unconsumed and no descriptor
 * unfetched; controls hold neither */
static void
slots_eq(struct spdk_nvme_qpair *qp)
{
	CHECK(mt_inflight(qp->id) == qp->queue_depth);
}

static uint32_t
abort_q_len(struct nvme_iau_qpair *iq)
{
	struct nvme_iau_abort_ctx *a;
	uint32_t n = 0;

	TAILQ_FOREACH(a, &iq->abort_q, link) {
		n++;
	}
	return n;
}

static bool
aborted_sqdel(const struct spdk_nvme_cpl *c)
{
	return c->status.sct == SPDK_NVME_SCT_GENERIC && c->status.sc == SPDK_NVME_SC_ABORTED_SQ_DELETION;
}

/* 82 (plan 39, D9): a timeout notice. The route latches timeout_us at connect (QPAIR tmo_us=, the GCB member line), its
 * descriptors carry the timeout class, and the engine stamps each command at first issue: a request-backed, a
 * request-free and a request-free IO that fails once (DNR = 0) and is re-issued each get exactly one notice,
 * timeout_cb_fn(timeout_cb_arg, ctrlr, qpair, cid = the engine tag), and complete once; a fast IO gets none; the
 * re-issue does not notify again (one notice per command lifetime) */
static void
case_timeout_notice(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint32_t i;
	int t;

	setup_fast();
	tmo_setup(50);
	qp = fast_qpair(1);
	iq = IQ(qp);
	CHECK(iq->tmo_us == 50 && iq->g->gcb->member[0].timeout_us == 50);
	CHECK(stderr_lines("IAU_TILE_QPAIR qid=1 ", " tmo_us=50 ", NULL) == 1);
	mt_set_lat_id(8200, 1000);
	mt_set_lat_id(8201, 1000);
	mt_set_lat_id(8202, 2);
	mt_set_lat_id(8203, 1000);
	mt_plan(8203, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);	/* retried */
	CHECK(submit_io(qp, 8200, K_READ) == 0);
	CHECK(fread4k(qp, 8201) == 0 && fread4k(qp, 8202) == 0 && fread4k(qp, 8203) == 0);
	for (i = 0; i < 4; i++) {
		CHECK((iau_tile_d0_cflags(dword(iq, i, 0)) & IAU_TILE_CF_TMO_MASK) == IAU_TILE_CF_TMO);	/* timed */
	}
	fpump(qp, 4);
	CHECK(g_tmo_n == 3 && iq->st.timeouts == 3 && mt_mstat(1, "rec_timeout") == 3);
	for (i = 0; i < 4; i++) {
		t = tmo_of(8200 + i);
		if (i == 2) {
			CHECK(t < 0);
			continue;
		}
		CHECK(t >= 0 && g_tmo[t].arg == &g_tmo_n && g_tmo[t].ctrlr == &g_pc->ctrlr && g_tmo[t].qp == qp);
	}
	CHECK(g_io[8200].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[8200].cpl));
	CHECK(g_io[8200].cpl.cid == g_tmo[tmo_of(8200)].cid);
	for (i = 8201; i <= 8203; i++) {
		CHECK(g_fio[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[i].cpl));
	}
	CHECK(g_fio[8201].cpl.cid == g_tmo[tmo_of(8201)].cid);
	CHECK(mt_seen(8203)->n == 2 && iq->st.reissues == 1 && mt_seen(8203)->cid[1] == mt_seen(8203)->cid[0]);
	finish(qp, 1);
}

/* 83 (plan 40, D9 / DV7): a timeout callback registered after the connect gives no notices (the route latched
 * timeout_us 0: its descriptors are untimed); it applies from the next connect (a rejoin latches it) */
static void
case_timeout_after_connect(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;

	setup(NULL, false);
	qp = make_qpair(1, false);
	iq = IQ(qp);
	CHECK(iq->tmo_us == 0 && iq->g->gcb->member[0].timeout_us == 0);
	tmo_setup(50);
	reads_on(qp, 8300, 2, 1000);
	pump(qp, 2);
	CHECK(g_io[8300].ncb == 1 && g_io[8301].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[8301].cpl));
	CHECK(g_tmo_n == 0 && iq->st.timeouts == 0 && mt_mstat(1, "rec_timeout") == 0);
	CHECK((iau_tile_d0_cflags(dword(iq, 0, 0)) & IAU_TILE_CF_TMO_MASK) == 0);
	/* the next connect latches it */
	mt_disable();
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == 0 && iq->state == NVME_IAU_RT_GONE);
	CHECK(hconnect(qp) == 0 && iq->state == NVME_IAU_RT_ACTIVE && iq->tmo_us == 50);
	henable(qp);
	CHECK(iq->g->gcb->member[0].timeout_us == 50 && mt_member_gen(1) == iq->gen);
	reads_on(qp, 8310, 1, 1000);
	pump(qp, 3);
	CHECK(g_tmo_n == 1 && g_tmo[0].cid == g_io[8310].cpl.cid && g_io[8310].ncb == 1);
	CHECK(!spdk_nvme_cpl_is_error(&g_io[8310].cpl));
	finish(qp, 1);
}

/* 84 (plan 41, D9): a notice while the controller is not READY (stock checks no timeout then) is counted and dropped:
 * no callback; the IO completes once; the next notice after READY is delivered */
static void
case_timeout_not_ready(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;

	setup_fast();
	tmo_setup(50);
	qp = fast_qpair(1);
	iq = IQ(qp);
	mt_set_lat_id(8400, 1000);
	mt_set_lat_id(8401, 1000);
	CHECK(submit_io(qp, 8400, K_READ) == 0 && fread4k(qp, 8401) == 0);
	g_pc->ctrlr.state = NVME_CTRLR_STATE_CHECK_EN;
	fpump(qp, 2);
	CHECK(g_tmo_n == 0 && iq->st.timeouts == 2 && mt_mstat(1, "rec_timeout") == 2);
	CHECK(g_io[8400].ncb == 1 && g_fio[8401].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[8401].cpl));
	g_pc->ctrlr.state = NVME_CTRLR_STATE_READY;
	mt_set_lat_id(8402, 1000);
	CHECK(fread4k(qp, 8402) == 0);
	fpump(qp, 3);
	CHECK(g_tmo_n == 1 && tmo_of(8402) == 0 && iq->st.timeouts == 3 && g_fio[8402].ncb == 1);
	finish(qp, 1);
}

/* 85 (plan 42; D10, DV5): abort_ext(cookie) on request-free IO: one ABORT_COOKIE (d2 = the cookie, d5 / d6 = the ack
 * function and the abort's context, the route's gen), a control credit, not an IO credit; the engine marks the two IOs
 * with that cb_arg and acks at once: the abort's callback runs at the ack (cdw0 bit0 0), with the control credit back
 * first, while the IOs are still at the SSD; each marked IO ends once, ABORTED_BY_REQUEST (dnr), when the SSD
 * completes it (the SSD ran it: no NVMe Abort), the IO with another cookie completes normally; engine slots in use ==
 * host IO credits in use at every quiescent step */
static void
case_abort_cookie_fast(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint64_t w;
	uint32_t i;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	g_abt_qp = qp;
	for (i = 0; i < 3; i++) {
		mt_set_lat_id(8500 + i, 300);
	}
	CHECK(ck_sub(qp, 8500, 0) == 0 && ck_sub(qp, 8501, 0) == 0 && ck_sub(qp, 8502, 1) == 0);
	CHECK(iq->st.sub_fast == 3);
	(void)host_poll(qp, 0);	/* rung (delay_cmd_submit) */
	step();
	step();
	CHECK(mt_inflight(1) == 3);
	slots_eq(qp);
	w = iq->ring->d_written;
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_ck[0], abt_cb, (void *)0) == 0);
	CHECK(iq->ring->d_written == w + 1 && dkind(iq, w) == IAU_TILE_K_ABORT_COOKIE);
	CHECK(dword(iq, w, 2) == (uintptr_t)&g_ck[0] && dword(iq, w, 5) != 0 && dword(iq, w, 6) != 0);
	CHECK(iau_tile_d0_route(dword(iq, w, 0)) == iq->route && iau_tile_d0_gen(dword(iq, w, 0)) == iq->gen);
	CHECK(iq->ctrl_inflight == 1 && abort_q_len(iq) == 1 && qp->queue_depth == 3 && g_abt[0].ncb == 0);
	(void)host_poll(qp, 0);	/* rung */
	step();			/* fetched: two marked, acked */
	CHECK(mt_mstat(1, "aborts") == 1 && mt_mstat(1, "marked") == 2 && mt_mstat(1, "rec_ack") == 1);
	CHECK(host_poll(qp, 0) == 0);	/* the ack is not an IO completion */
	CHECK(abt_ok(0, 0) && g_abt[0].ctrl_cb == 0);
	CHECK(iq->ctrl_inflight == 0 && abort_q_len(iq) == 0 && iq->st.ctrl == 1);
	CHECK(g_ck[0].ncb == 0 && g_ck[1].ncb == 0);	/* still at the SSD */
	slots_eq(qp);
	for (i = 0; g_fcb_total < 3; i++) {
		CHECK(i < 2000);
		step();
		(void)host_poll(qp, 0);
		slots_eq(qp);
	}
	CHECK(g_ck[0].ncb == 2 && g_ck[0].abrq == 2 && g_ck[1].ncb == 1 && g_ck[1].ok == 1);
	CHECK((g_ck[0].cid[0] == mt_seen(8500)->cid[0] || g_ck[0].cid[0] == mt_seen(8501)->cid[0]) &&
	      g_ck[0].cid[0] != g_ck[0].cid[1]);
	CHECK(mt_seen(8500)->n == 1 && mt_seen(8501)->n == 1);	/* the SSD ran them (DV5) */
	CHECK(iq->st.aborted == 2 && mt_mstat(1, "rec_abort_req") == 2);
	finish(qp, 1);
}

/* 86 (plan 43, D10): abort_ext on request-backed IO: the cookie's control (it marks nothing: a request's slot holds the
 * request as its cb_arg) and one ABORT_COOKIE(req) per matching request in flight, a RAW one too, in one context; the
 * callback after both acks (cdw0 bit0 0); each matching request ends once ABORTED_BY_REQUEST, the other completes */
static void
case_abort_request(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint64_t w;

	setup(NULL, false);
	qp = make_qpair(1, false);
	iq = IQ(qp);
	g_abt_qp = qp;
	mt_set_lat_id(8600, 300);
	mt_set_lat_id(8601, 300);
	mt_set_lat_id(8602, 300);
	CHECK(submit_io(qp, 8600, K_READ) == 0 && submit_io(qp, 8601, K_READ) == 0 && submit_io(qp, 8602, K_RAW) == 0);
	step();
	step();
	w = iq->ring->d_written;
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_io[8600], abt_cb, (void *)1) == 0);
	CHECK(iq->ring->d_written == w + 2 && dkind(iq, w) == IAU_TILE_K_ABORT_COOKIE);
	CHECK(dkind(iq, w + 1) == IAU_TILE_K_ABORT_COOKIE);
	CHECK(dword(iq, w, 2) == (uintptr_t)&g_io[8600] && dword(iq, w + 1, 2) == (uintptr_t)g_io[8600].req);
	CHECK(dword(iq, w, 6) == dword(iq, w + 1, 6) && iq->ctrl_inflight == 2);
	step();			/* rung at the abort (delay_cmd_submit 0) */
	CHECK(host_poll(qp, 0) == 0 && abt_ok(1, 0));
	CHECK(mt_mstat(1, "marked") == 1 && mt_mstat(1, "rec_ack") == 2 && iq->ctrl_inflight == 0);
	/* a RAW request */
	w = iq->ring->d_written;
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_io[8602], abt_cb, (void *)2) == 0);
	CHECK(iq->ring->d_written == w + 2 && dword(iq, w + 1, 2) == (uintptr_t)g_io[8602].req);
	step();
	CHECK(host_poll(qp, 0) == 0 && abt_ok(2, 0) && mt_mstat(1, "marked") == 2);
	pump(qp, 3);
	CHECK(g_io[8600].ncb == 1 && g_io[8600].cpl.status.sc == SPDK_NVME_SC_ABORTED_BY_REQUEST && g_io[8600].cpl.status.dnr);
	CHECK(g_io[8602].ncb == 1 && g_io[8602].cpl.status.sc == SPDK_NVME_SC_ABORTED_BY_REQUEST);
	CHECK(g_io[8601].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[8601].cpl));
	CHECK(mt_seen(8600)->n == 1 && mt_seen(8602)->n == 1);
	finish(qp, 1);
}

/* 87 (plan 44, DV6): no match: rc 0 and the callback after the ack with cdw0 bit0 1 (never a synchronous -ENOENT on a
 * live route); on a route that takes no descriptor (GONE) nothing can be marked: abort_ext gives stock's -ENOENT and
 * abort by cid -ENXIO, nothing written; a qpair that is not an IAU one declines to stock's admin Abort */
static void
case_abort_no_match(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint64_t w;

	setup(NULL, false);
	qp = make_qpair(1, false);
	iq = IQ(qp);
	mt_set_lat_id(8700, 300);
	CHECK(submit_io(qp, 8700, K_READ) == 0);
	step();
	step();
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, (void *)0xdead, abt_cb, (void *)3) == 0);
	CHECK(g_abt[3].ncb == 0);
	step();
	CHECK(host_poll(qp, 0) == 0 && abt_ok(3, 1) && mt_mstat(1, "marked") == 0);
	pump(qp, 1);
	CHECK(g_io[8700].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[8700].cpl));
	mt_disable();
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == 0 && iq->state == NVME_IAU_RT_GONE);
	w = iq->ring->d_written;
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, (void *)0xdead, abt_cb, (void *)4) == -ENOENT);
	CHECK(nvme_iau_ctrlr_cmd_abort(&g_pc->ctrlr, qp, mt_seen(8700)->cid[0], abt_cb, (void *)4) == -ENXIO);
	CHECK(iq->ring->d_written == w && iq->ctrl_inflight == 0 && abort_q_len(iq) == 0 && g_abt[4].ncb == 0);
	CHECK(nvme_iau_ctrlr_cmd_abort(&g_pc->ctrlr, &g_aq->qpair, 1, abt_cb, (void *)4) == NVME_IAU_DECLINE);
	g_hq = qp;
	hfree(qp);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

/* 88 (plan 45, D10): queued requests matching the cookie are aborted in software as stock does
 * (nvme_qpair_abort_queued_reqs_with_cbarg(): their ABORTED_BY_REQUEST comes from the next generic poll) and count as
 * aborted: cdw0 bit0 0 though the IAU marked nothing; the in-flight ones and the other queued one complete. Where
 * nothing can be marked (a removed controller) stock's own result: the callback at once if queued requests matched,
 * else -ENOENT */
static void
case_abort_queued(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint32_t i, n, cr;
	uint64_t w;

	setup(NULL, false);
	qp = hcreate(1, 16, 64, false);
	CHECK(qp != NULL && hconnect(qp) == 0);
	henable(qp);
	iq = IQ(qp);
	cr = iq->credits;
	CHECK(cr >= 4 && cr < 16);
	for (i = 0; i < cr; i++) {
		mt_set_lat_id(8800 + i, 300);
		CHECK(gen_submit(qp, 8800 + i) == 0);
	}
	CHECK(gen_submit(qp, 8820) == 0 && gen_submit(qp, 8821) == 0 && g_queued[1] == 2 && qp->queue_depth == cr);
	step();
	step();
	w = iq->ring->d_written;
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_io[8820], abt_cb, (void *)5) == 0);
	CHECK(iq->ring->d_written == w + 1 && STAILQ_FIRST(&qp->aborting_queued_req) == g_io[8820].req);
	step();
	/* the ack (no IO completion: the poll returns 0), then the generic poll's own completion of the aborting queued
	 * request (stock's _nvme_qpair_complete_abort_queued_reqs(), not counted in the poll's return value) */
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == 0);
	CHECK(abt_ok(5, 0) && mt_mstat(1, "marked") == 0);
	CHECK(g_io[8820].ncb == 1 && g_io[8820].cpl.status.sc == SPDK_NVME_SC_ABORTED_BY_REQUEST && g_queued[1] == 1);
	pump(qp, cr + 2);
	for (i = 0; i < cr; i++) {
		CHECK(g_io[8800 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[8800 + i].cpl));
	}
	CHECK(g_io[8821].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[8821].cpl));
	/* a removed controller: nothing is written; queued matches complete the abort at once (cdw0 0), else -ENOENT */
	mt_set_lat(1000000);
	for (i = 0; i < cr; i++) {
		CHECK(gen_submit(qp, 8830 + i) == 0);
	}
	CHECK(gen_submit(qp, 8850) == 0 && gen_submit(qp, 8851) == 0 && g_queued[1] == 2);
	step();
	mt_vanish(1);
	g_pc->ctrlr.is_removed = true;
	w = iq->ring->d_written;
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_io[8850], abt_cb, (void *)6) == 0);
	CHECK(abt_ok(6, 0) && iq->ring->d_written == w && iq->ctrl_inflight == 0);	/* at once */
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, (void *)0xbeef, abt_cb, (void *)7) == -ENOENT);
	CHECK(nvme_iau_ctrlr_cmd_abort(&g_pc->ctrlr, qp, 1, abt_cb, (void *)7) == -ENXIO && g_abt[7].ncb == 0);
	g_hq = qp;
	hfree(qp);
	g_pc->ctrlr.is_removed = false;
	CHECK(g_io[8850].ncb == 1 && g_io[8850].cpl.status.sc == SPDK_NVME_SC_ABORTED_BY_REQUEST);
	CHECK(g_io[8851].ncb == 1 && aborted_sqdel(&g_io[8851].cpl));
	for (i = 0, n = 0; i < cr; i++) {
		n += g_io[8830 + i].ncb == 1 && aborted_sqdel(&g_io[8830 + i].cpl);
	}
	CHECK(n == cr && g_queued[1] == 0 && g_out[1] == 0);
}

/* 89 (plan 46, D10): abort by cid with the tag a timeout notice gave, called inside the timeout callback: one
 * ABORT_TAG; the IO ends once ABORTED_BY_REQUEST (cdw0 bit0 0); the same tag with another gen marks nothing (the
 * engine checks the gen: cdw0 bit0 1) and that IO completes normally */
static void
hook89(struct spdk_nvme_qpair *qp, uint16_t cid)
{
	if (cid == mt_seen(8900)->cid[0]) {
		CHECK(nvme_iau_ctrlr_cmd_abort(qp->ctrlr, qp, cid, abt_cb, (void *)8) == 0);
		CHECK(dkind(IQ(qp), IQ(qp)->ring->d_written - 1) == IAU_TILE_K_ABORT_TAG);
		CHECK((uint16_t)dword(IQ(qp), IQ(qp)->ring->d_written - 1, 2) == cid);
	} else if (cid == mt_seen(8901)->cid[0]) {
		CHECK(nvme_iau_ctrlr_cmd_abort(qp->ctrlr, qp, (uint16_t)(cid ^ (1u << IAU_TILE_TAG_SLOT_BITS)), abt_cb,
					       (void *)9) == 0);
	}
}

static void
case_abort_tag(void)
{
	struct spdk_nvme_qpair *qp;

	setup(NULL, false);
	tmo_setup(50);
	qp = make_qpair(1, false);
	g_tmo_hook = hook89;
	mt_set_lat_id(8900, 1000);
	mt_set_lat_id(8901, 1000);
	CHECK(submit_io(qp, 8900, K_READ) == 0 && submit_io(qp, 8901, K_READ) == 0);
	pump(qp, 2);
	CHECK(g_tmo_n == 2 && abt_ok(8, 0) && abt_ok(9, 1) && mt_mstat(1, "marked") == 1);
	CHECK(g_io[8900].ncb == 1 && g_io[8900].cpl.status.sc == SPDK_NVME_SC_ABORTED_BY_REQUEST);
	CHECK(g_io[8900].cpl.cid == g_tmo[tmo_of(8900)].cid);
	CHECK(g_io[8901].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[8901].cpl));
	CHECK(IQ(qp)->st.ctrl == 2 && IQ(qp)->ctrl_inflight == 0);
	finish(qp, 1);
}

/* 90 (plan 47, D10, D13, I8): three aborts at once: two controls go out (2 control credits), the third waits in
 * software (abort_q); rc 0 for all three (never -EAGAIN); the first ack's credit goes to the third control before the
 * first callback runs; each callback once, in order; all three IOs end ABORTED_BY_REQUEST */
static void
case_abort_credits(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint64_t w;
	uint32_t i;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	g_abt_qp = qp;
	for (i = 0; i < 3; i++) {
		mt_set_lat_id(9000 + i, 300);
		CHECK(ck_sub(qp, 9000 + i, 2 + i) == 0);
	}
	(void)host_poll(qp, 0);
	step();
	step();
	w = iq->ring->d_written;
	for (i = 0; i < 3; i++) {
		CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_ck[2 + i], abt_cb, (void *)(uintptr_t)(10 + i)) == 0);
	}
	CHECK(iq->ring->d_written == w + 2 && iq->ctrl_inflight == 2 && abort_q_len(iq) == 3);
	CHECK(dword(iq, w, 2) == (uintptr_t)&g_ck[2] && dword(iq, w + 1, 2) == (uintptr_t)&g_ck[3]);
	{
		struct nvme_iau_abort_ctx *a, *last = NULL;

		TAILQ_FOREACH(a, &iq->abort_q, link) {
			last = a;
		}
		CHECK(last != NULL && last->n_issued == 0 && last->n_ctrl == 1 && last->pending == 1);
	}
	(void)host_poll(qp, 0);
	step();
	CHECK(host_poll(qp, 0) == 0);
	CHECK(abt_ok(10, 0) && abt_ok(11, 0) && g_abt[12].ncb == 0 && g_abt[10].seq < g_abt[11].seq);
	CHECK(g_abt[10].ctrl_cb == 2 && g_abt[10].dw_cb == w + 3);
	CHECK(dkind(iq, w + 2) == IAU_TILE_K_ABORT_COOKIE && dword(iq, w + 2, 2) == (uintptr_t)&g_ck[4]);
	(void)host_poll(qp, 0);
	step();
	CHECK(host_poll(qp, 0) == 0 && abt_ok(12, 0) && iq->ctrl_inflight == 0 && abort_q_len(iq) == 0);
	CHECK(iq->st.ctrl == 3 && mt_mstat(1, "marked") == 3);
	fpump(qp, 3);
	for (i = 0; i < 3; i++) {
		CHECK(g_ck[2 + i].ncb == 1 && g_ck[2 + i].abrq == 1);
	}
	finish(qp, 1);
}

/* 91 (plan 48, D11): disconnect mid-flight: FLUSH once, the route FLUSHING and the fast path off (P4.9 review M8: the
 * entries run their stock body), the qpair DISCONNECTED; a new request gets -ENXIO, a request-free one declines; the
 * in-flight IO completes normally at the SSD and its records are delivered once each by the delete's drain (a
 * DISCONNECTED private qpair's generic poll does not reach the transport); no LOST */
static void
case_disconnect_inflight(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint64_t w;
	uint32_t i;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	for (i = 0; i < 4; i++) {
		mt_set_lat_id(9100 + i, 50);
		mt_set_lat_id(9110 + i, 50);
		CHECK(fread4k(qp, 9100 + i) == 0 && submit_io(qp, 9110 + i, K_READ) == 0);
	}
	(void)host_poll(qp, 0);
	step();
	step();
	w = iq->ring->d_written;
	hdisconnect(qp);
	CHECK(iq->ring->d_written == w + 1 && dkind(iq, w) == IAU_TILE_K_FLUSH && iq->flushed == 1);
	CHECK(iq->state == NVME_IAU_RT_FLUSHING && qp->iau_fast == 0 && nvme_qpair_get_state(qp) == NVME_QPAIR_DISCONNECTED);
	hdisconnect(qp);
	CHECK(iq->ring->d_written == w + 1);	/* once */
	CHECK(submit_io(qp, 9120, K_READ) == -ENXIO);
	CHECK(fread4k(qp, 9121) == NVME_IAU_DECLINE && iq->st.declined == 1 && iq->ring->d_written == w + 1);
	for (i = 0; i < 200; i++) {
		step();
	}
	CHECK(mt_mstat(1, "rec_cpl") == 8 && mt_mstat(1, "flushes") == 1 && mt_mstat(1, "rec_sqdel") == 0);
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == -ENXIO && g_fcb_total == 0 && g_cb_total == 0);
	g_hq = qp;
	hfree(qp);
	for (i = 0; i < 4; i++) {
		CHECK(g_fio[9100 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[9100 + i].cpl));
		CHECK(g_io[9110 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[9110 + i].cpl));
	}
	CHECK(ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 1) >= 0 && stderr_lines("IAU_TILE_LOST", NULL) == 0);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=1 ", " lost=0 ", " pend_left=0", NULL) == 1);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 92 (plan 49, D8): a disconnect while PARKED records are unconsumed (a request-free and a request-backed IO failed
 * with DNR = 0): FLUSH goes out before the host read them, the engine disposes the parked slots (final
 * ABORTED_SQ_DELETION records); the host then reads PARKED on a flushed route: no disposition (no REISSUE, no RELEASE),
 * a pending entry; FLUSH's record delivers each once; neither is re-issued */
static void
case_disconnect_parked(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint32_t i;

	setup_fast();
	qp = make_qpair(1, false);
	iq = IQ(qp);
	CHECK(qp->iau_fast == 1);
	mt_plan(9200, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	mt_plan(9201, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(fread4k(qp, 9200) == 0 && submit_io(qp, 9201, K_READ) == 0);
	for (i = 0; i < 100 && mt_mstat(1, "rec_err_parked") < 2; i++) {
		step();	/* no host poll: the PARKED records wait */
	}
	CHECK(mt_mstat(1, "rec_err_parked") == 2);
	hdisconnect(qp);
	CHECK(iq->flushed == 1 && iq->n_pend == 0 && iq->st.err == 0);	/* not yet read */
	step();		/* FLUSH: the parked slots disposed */
	CHECK(mt_mstat(1, "flushes") == 1 && mt_mstat(1, "rec_sqdel") == 2);
	g_hq = qp;
	hfree(qp);
	CHECK(g_fio[9200].ncb == 1 && aborted_sqdel(&g_fio[9200].cpl) && g_fio[9200].cpl.cid == mt_seen(9200)->cid[0]);
	CHECK(g_io[9201].ncb == 1 && aborted_sqdel(&g_io[9201].cpl));
	CHECK(mt_seen(9200)->n == 1 && mt_seen(9201)->n == 1);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=1 ", " err=2 ", " reissues=0 ", " releases=0 ", " lost=0 ", " pend_left=0",
			   NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

/* 93 (plan 50, D8, D11): a target-initiated detach (the controller's disable) with RETRYs pending. (a) The REISSUEs are
 * written but not fetched: the engine drops the parked slots without records, the final fetch ignores the REISSUEs,
 * and the CLOSED R_DETACHED delivers each pending entry once (ABORTED_SQ_DELETION); (b) a REISSUE fetched and
 * re-issued: the retried command is busy at the detach, its own record ends it (retries 1), the R_DETACHED finds no
 * pending entry */
static void
case_detach_retry_pending(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint64_t w;
	uint32_t i;

	setup_fast();
	qp = make_qpair(1, false);
	iq = IQ(qp);
	mt_plan(9300, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	mt_plan(9301, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(fread4k(qp, 9300) == 0 && submit_io(qp, 9301, K_READ) == 0);
	for (i = 0; i < 100 && mt_mstat(1, "rec_err_parked") < 2; i++) {
		step();
	}
	w = iq->ring->d_written;
	CHECK(host_poll(qp, 0) == 0 && iq->n_pend == 2 && iq->st.retries == 2);
	CHECK(dcount(iq, w, iq->ring->d_written, IAU_TILE_K_REISSUE, 0xFFFF) == 2);
	mt_disable();
	CHECK(mt_mstat(1, "parked_dropped") == 2 && mt_mstat(1, "reissues") == 0);
	CHECK(host_poll(qp, 0) == 2 && iq->state == NVME_IAU_RT_GONE && iq->n_pend == 0 && qp->queue_depth == 0);
	CHECK(g_fio[9300].ncb == 1 && aborted_sqdel(&g_fio[9300].cpl) && g_fio[9300].cpl.status.dnr == 1);
	CHECK(g_io[9301].ncb == 1 && aborted_sqdel(&g_io[9301].cpl));
	CHECK(mt_seen(9300)->n == 1 && mt_seen(9301)->n == 1);
	/* (b) */
	CHECK(hconnect(qp) == 0 && iq->state == NVME_IAU_RT_ACTIVE);
	henable(qp);
	mt_set_lat_id(9310, 200);
	mt_plan(9310, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(fread4k(qp, 9310) == 0);
	for (i = 0; i < 1000 && mt_mstat(1, "reissues") < 1; i++) {
		step();
		CHECK(host_poll(qp, 0) == 0);
	}
	CHECK(mt_mstat(1, "reissues") == 1 && iq->n_pend == 1);
	step();
	mt_disable();
	CHECK(host_poll(qp, 0) == 1 && iq->n_pend == 0 && iq->state == NVME_IAU_RT_GONE);
	CHECK(g_fio[9310].ncb == 1 && aborted_sqdel(&g_fio[9310].cpl) && g_fio[9310].cpl.cid == mt_seen(9310)->cid[0]);
	CHECK(mt_seen(9310)->n == 2);
	g_hq = qp;
	hfree(qp);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

/* 94 (plan 51, D11, A15 member gen): on a shared ring, a member disconnected mid-flight keeps getting its IO completed
 * normally by the group passes (they consume every member's records); after its delete (drained: d_head past its last
 * slot) a new member takes the same route with gen + 1 and completes IO; no stale record reaches it (no second
 * callback, no stray, no stale-gen descriptor at the engine), no use of the freed qpair (the san leg); a second reuse
 * gets gen + 2 */
static void
case_route_reuse(void)
{
	struct spdk_nvme_qpair *a, *b, *c, *d;
	struct nvme_iau_group *g;
	uint8_t gen_a;
	uint32_t i;

	setenv("SPDK_IAU_FAST", "1", 1);
	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);	/* keeps the ring bound */
	g = GG(a);
	CHECK(pg_poll() >= 0 && IQ(a)->route == 0 && a->iau_fast == 1);
	gen_a = IQ(a)->gen;
	for (i = 0; i < 4; i++) {
		mt_set_lat_id(9400 + i, 100);
		mt_set_lat_id(9410 + i, 100);
		CHECK(fread4k(a, 9400 + i) == 0 && submit_io(a, 9410 + i, K_READ) == 0);
	}
	CHECK(pg_poll() >= 0);
	step();
	step();
	hdisconnect(a);
	CHECK(IQ(a)->state == NVME_IAU_RT_FLUSHING && a->iau_fast == 0 && nvme_qpair_get_state(a) == NVME_QPAIR_DISCONNECTED);
	for (i = 0; i < 400 && g_fcb_total + g_cb_total < 8; i++) {
		step();
		(void)pg_poll();
	}
	for (i = 0; i < 4; i++) {
		CHECK(g_fio[9400 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[9400 + i].cpl));
		CHECK(g_io[9410 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[9410 + i].cpl));
	}
	hfree(a);
	CHECK(g_freed[1] == 1 && g->route[0] == NULL && ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 1) >= 0);
	c = gmember(NULL, 3, true);
	CHECK(IQ(c)->route == 0 && IQ(c)->gen == iau_tile_member_gen_next(gen_a) && mt_member_gen(3) == IQ(c)->gen);
	CHECK(pg_poll() >= 0);
	for (i = 0; i < 6; i++) {
		CHECK(fread4k(c, 9420 + i) == 0 && submit_io(c, 9430 + i, K_READ) == 0);
	}
	fgpump(20);
	for (i = 0; i < 6; i++) {
		CHECK(g_fio[9420 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[9420 + i].cpl));
		CHECK(g_fio[9420 + i].cpl.sqid == 0 && g_io[9430 + i].ncb == 1);
	}
	CHECK(g->stray == 0 && mt_rstat(3, "stale_gen") == 0 && mt_rstat(3, "orphan_io") == 0);
	hfree(c);
	d = gmember(NULL, 4, true);
	CHECK(IQ(d)->route == 0 && IQ(d)->gen == iau_tile_member_gen_next(iau_tile_member_gen_next(gen_a)));
	CHECK(pg_poll() >= 0);
	CHECK(fread4k(d, 9440) == 0);
	fgpump(21);
	CHECK(g_fio[9440].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[9440].cpl));
	hfree(d);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

/* 95 (plan 52 as amended by A5, DV19): qpair_abort_reqs (a removed controller; the generic layer calls it at every
 * poll): no FLUSH, no drain; the request-backed IO and a pending entry (a request-free IO's REISSUE) end once
 * ABORTED_SQ_DELETION; every abort ends once (two controls written, a third waiting in software; a removed device sends
 * no ack): cdw0 bit0 1, the control credits back; the request-free IO in flight cannot end (DV19): no callback,
 * counted, the LOST line once (M1); the delete then sends no admin command and reports lost=3 */
static void
case_abort_reqs_removed(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint64_t w;
	uint32_t i;

	setup_fast();
	qp = make_qpair(1, false);
	iq = IQ(qp);
	g_abt_qp = qp;
	mt_set_lat(1000000);
	mt_set_lat_id(9503, 1);
	mt_plan(9503, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	for (i = 0; i < 3; i++) {
		CHECK(fread4k(qp, 9500 + i) == 0);
	}
	CHECK(fread4k(qp, 9503) == 0 && submit_io(qp, 9510, K_READ) == 0 && submit_io(qp, 9511, K_READ) == 0);
	for (i = 0; i < 100 && mt_mstat(1, "rec_err_parked") < 1; i++) {
		step();
	}
	CHECK(host_poll(qp, 0) == 0 && iq->n_pend == 1);	/* REISSUE written, not fetched */
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_fio[9500], abt_cb, (void *)13) == 0);
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_fio[9501], abt_cb, (void *)14) == 0);
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, (void *)0x95, abt_cb, (void *)15) == 0);
	CHECK(iq->ctrl_inflight == 2 && abort_q_len(iq) == 3);
	w = iq->ring->d_written;
	mt_vanish(1);
	g_pc->ctrlr.is_removed = true;
	g_pc->ctrlr.is_failed = true;
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == -ENXIO);
	CHECK(iq->ring->d_written == w);	/* no FLUSH */
	CHECK(g_io[9510].ncb == 1 && aborted_sqdel(&g_io[9510].cpl) && g_io[9511].ncb == 1);
	CHECK(g_fio[9503].ncb == 1 && aborted_sqdel(&g_fio[9503].cpl) && iq->n_pend == 0);
	CHECK(abt_ok(13, 1) && abt_ok(14, 1) && abt_ok(15, 1) && g_abt[13].seq < g_abt[15].seq);
	CHECK(iq->ctrl_inflight == 0 && abort_q_len(iq) == 0);
	for (i = 0; i < 3; i++) {
		CHECK(g_fio[9500 + i].ncb == 0);
	}
	CHECK(qp->queue_depth == 3 && stderr_lines("IAU_TILE_LOST qid=1 n=3 reason=removed", NULL) == 1);
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == -ENXIO);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 1 && g_abt_seq == 3);	/* once (M1), nothing more */
	i = admin_subs();
	g_hq = qp;
	hfree(qp);
	CHECK(admin_subs() == i && stderr_lines("IAU_TILE_STATS", " qid=1 ", " lost=3 ", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 1);
	g_pc->ctrlr.is_removed = false;
	g_pc->ctrlr.is_failed = false;
}

/* 96 (R04, D7, D13): never-fetched ABORT_* controls at a SHARED ring's CLOSED. C's abort, rung before the controller's
 * disable, is fetched by the final fetch with no member left: its orphan ack (0 marked); A's abort, written after the
 * disable but before the host saw it (the route still ACTIVE), is never fetched: the CLOSED walk acks it (0 marked).
 * Each abort's callback once (cdw0 bit0 1), every control credit back, no LOST */
static void
case_closed_controls_shared(void)
{
	struct spdk_nvme_qpair *a, *c;
	struct nvme_iau_group *g;
	uint64_t oa;

	setenv("SPDK_IAU_FAST", "1", 1);
	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	c = gmember(NULL, 2, true);
	g = GG(a);
	CHECK(pg_poll() >= 0 && IQ(c)->ring == IQ(a)->ring);
	mt_set_lat_id(9600, 100000);
	CHECK(fread4k(a, 9600) == 0);
	CHECK(pg_poll() >= 0);
	step();
	step();
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, c, (void *)0xc0, abt_cb, (void *)16) == 0);
	CHECK(pg_poll() >= 0);	/* rung: fetched by the final fetch only */
	oa = mt_rstat(2, "orphan_ack");
	mt_disable();			/* A (qid 1) detaches first, C, the ring's last member, does the final fetch */
	CHECK(mt_rings() == 0 && mt_rstat(2, "orphan_ack") == oa + 1);
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, a, &g_fio[9600], abt_cb, (void *)17) == 0);
	CHECK(IQ(a)->ctrl_inflight == 1 && IQ(c)->ctrl_inflight == 1);
	(void)pg_poll();
	CHECK(g->gr[0].closed && IQ(a)->state == NVME_IAU_RT_GONE && IQ(c)->state == NVME_IAU_RT_GONE);
	CHECK(abt_ok(16, 1) && abt_ok(17, 1));
	CHECK(IQ(a)->ctrl_inflight == 0 && IQ(c)->ctrl_inflight == 0 && IQ(a)->st.ctrl == 1 && IQ(c)->st.ctrl == 1);
	CHECK(g_fio[9600].ncb == 1 && aborted_sqdel(&g_fio[9600].cpl));	/* by the detach: the abort came later */
	g_nvme_iau_drain_us = 2000;
	hfree(a);
	hfree(c);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	CHECK(pg_destroy() == 0);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

/* 97 (n4, DV26): a controller reset with group members, as stock runs it: nvme_ctrlr_disconnect() (failure reason on
 * every IO qpair), the disable at the target (every route detached with records), then
 * spdk_nvme_ctrlr_reconnect_poll_async() reinitializes every IO qpair from the RESETTING thread (another pthread here).
 * A shared member's reconnect there is deferred, not refused: IAU_TILE_RESET_DEFERRED, rc 0 (the reset does not fail),
 * nothing of the group touched off its thread, the qpair CONNECTED with FAILURE_RESET. Back on the group's thread its
 * passes end the old incarnations' IO once each (records, the CLOSED walk), and the members' generic polls (the sweep)
 * enable, disconnect and reinitialize them there: each rejoins its route with gen + 1, and IO runs again; no LOST */
static struct spdk_nvme_qpair *g_97_qp[2];
static int g_97_rc[2] = { -1, -1 };

static void *
th_reinit(void *arg)
{
	uint32_t i;

	(void)arg;
	for (i = 0; i < 2; i++) {
		bool async = g_97_qp[i]->async;

		g_97_qp[i]->async = false;	/* nvme_ctrlr_reinitialize_io_qpair(): a synchronous connect */
		g_97_rc[i] = hconnect(g_97_qp[i]);
		g_97_qp[i]->async = async;
	}
	return NULL;
}

static void
case_reset_group_deferred(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint64_t rec, polls;
	uint8_t gen_a, gen_b;
	pthread_t th;
	uint32_t i;

	setenv("SPDK_IAU_FAST", "1", 1);
	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	g = GG(a);
	CHECK(pg_poll() >= 0);
	CHECK(nvme_qpair_get_state(a) == NVME_QPAIR_ENABLED && nvme_qpair_get_state(b) == NVME_QPAIR_ENABLED);
	gen_a = IQ(a)->gen;
	gen_b = IQ(b)->gen;
	mt_set_lat(1000000);
	CHECK(fread4k(a, 9700) == 0 && fread4k(a, 9701) == 0 && submit_io(a, 9702, K_READ) == 0);
	CHECK(fread4k(b, 9710) == 0 && fread4k(b, 9711) == 0 && submit_io(b, 9712, K_READ) == 0);
	CHECK(pg_poll() >= 0);
	step();
	step();
	CHECK(fread4k(a, 9703) == 0);	/* written, never rung: never fetched */
	/* spdk_nvme_ctrlr_reset(): nvme_ctrlr_disconnect(), nvme_ctrlr_fail_io_qpairs() */
	g_pc->ctrlr.is_resetting = true;
	g_pc->ctrlr.prepare_for_reset = true;
	g_pc->ctrlr.is_disconnecting = true;
	a->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
	b->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
	mt_disable();				/* CC.EN = 0 at the target */
	g_pc->ctrlr.is_disconnecting = false;	/* nvme_ctrlr_disconnect_done() */
	g_pc->ctrlr.prepare_for_reset = false;	/* spdk_nvme_ctrlr_reconnect_async() */
	mt_set_lat(3);
	rec = g->records;
	polls = g->polls;
	g_97_qp[0] = a;
	g_97_qp[1] = b;
	CHECK(pthread_create(&th, NULL, th_reinit, NULL) == 0 && pthread_join(th, NULL) == 0);
	CHECK(g_97_rc[0] == 0 && g_97_rc[1] == 0);	/* the reset does not fail (n4) */
	CHECK(stderr_lines("IAU_TILE_RESET_DEFERRED", NULL) == 2 && stderr_lines("IAU_TILE_RESET_REFUSED", NULL) == 0);
	CHECK(g->records == rec && g->polls == polls && g_fcb_total + g_cb_total == 0);	/* nothing consumed there */
	CHECK(nvme_qpair_get_state(a) == NVME_QPAIR_CONNECTED && a->transport_failure_reason == SPDK_NVME_QPAIR_FAILURE_RESET);
	CHECK(nvme_qpair_get_state(b) == NVME_QPAIR_CONNECTED && b->transport_failure_reason == SPDK_NVME_QPAIR_FAILURE_RESET);
	/* the group's thread polls on while the reset is still running: its passes consume the detach's records, the sweep
	 * calls the members' generic polls, which leave a CONNECTED qpair alone during a reset (no reconnect yet) */
	for (i = 0; i < 70; i++) {
		step();
		(void)pg_poll();
	}
	CHECK(g->sweeps >= 1 && stderr_lines("IAU_TILE_RESET_DEFERRED", NULL) == 2);
	CHECK(nvme_qpair_get_state(a) == NVME_QPAIR_CONNECTED && nvme_qpair_get_state(b) == NVME_QPAIR_CONNECTED);
	CHECK(IQ(a)->st.rejoins == 0 && IQ(b)->st.rejoins == 0 && g->gr[0].closed);
	g_pc->ctrlr.is_resetting = false;	/* the end of spdk_nvme_ctrlr_reconnect_poll_async() */
	for (i = 0; i < 400 && !(nvme_qpair_get_state(a) == NVME_QPAIR_ENABLED && nvme_qpair_get_state(b) ==
				 NVME_QPAIR_ENABLED && IQ(a)->state == NVME_IAU_RT_ACTIVE &&
				 IQ(b)->state == NVME_IAU_RT_ACTIVE); i++) {
		step();
		(void)pg_poll();
	}
	CHECK(nvme_qpair_get_state(a) == NVME_QPAIR_ENABLED && nvme_qpair_get_state(b) == NVME_QPAIR_ENABLED);
	CHECK(IQ(a)->state == NVME_IAU_RT_ACTIVE && IQ(b)->state == NVME_IAU_RT_ACTIVE);
	CHECK(IQ(a)->gen == iau_tile_member_gen_next(gen_a) && IQ(b)->gen == iau_tile_member_gen_next(gen_b));
	CHECK(IQ(a)->st.rejoins == 1 && IQ(b)->st.rejoins == 1);
	CHECK(a->transport_failure_reason == SPDK_NVME_QPAIR_FAILURE_NONE);
	CHECK(b->transport_failure_reason == SPDK_NVME_QPAIR_FAILURE_NONE);
	for (i = 0; i < 4; i++) {
		CHECK(g_fio[9700 + i].ncb == 1 || i == 2);
		CHECK(i == 2 || aborted_sqdel(&g_fio[9700 + i].cpl));
	}
	CHECK(g_io[9702].ncb == 1 && aborted_sqdel(&g_io[9702].cpl) && g_io[9712].ncb == 1 && aborted_sqdel(&g_io[9712].cpl));
	CHECK(g_fio[9710].ncb == 1 && g_fio[9711].ncb == 1 && aborted_sqdel(&g_fio[9711].cpl));
	CHECK(g_fio[9703].cpl.cid == IAU_TILE_TAG_NONE && mt_seen(9703)->n == 0);	/* the CLOSED walk */
	CHECK(fread4k(a, 9720) == 0 && fread4k(b, 9721) == 0 && submit_io(a, 9722, K_READ) == 0);
	fgpump(10);
	CHECK(g_fio[9720].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[9720].cpl) && g_fio[9721].ncb == 1);
	CHECK(g_io[9722].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[9722].cpl));
	hfree(a);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

/* 98 (P4.9 review I1): a private qpair freed during a controller reset AFTER the disable (prepare_for_reset,
 * CSTS.RDY = 0 seen: is_disconnecting clear): the delete drains the target's records: every IO ends once, request-free
 * ones too (fetched: the detach's ABORTED_SQ_DELETION with their tag; written but never rung: the CLOSED walk, tag
 * NONE), a request-backed one, and an abort whose control was never fetched (the walk's ack); no admin command, nothing
 * lost, the closed ring freed */
static void
case_reset_free_after_disable(void)
{
	struct spdk_nvme_qpair *qp;
	uint32_t i, n;

	setup_fast();
	qp = fast_qpair(1);
	g_abt_qp = qp;
	mt_set_lat(1000000);
	for (i = 0; i < 4; i++) {
		CHECK(fread4k(qp, 9800 + i) == 0);
	}
	CHECK(submit_io(qp, 9806, K_READ) == 0);
	(void)host_poll(qp, 0);
	step();
	step();
	CHECK(fread4k(qp, 9804) == 0 && fread4k(qp, 9805) == 0);	/* never rung */
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, (void *)0x98, abt_cb, (void *)18) == 0);
	g_pc->ctrlr.prepare_for_reset = true;
	g_pc->ctrlr.is_disconnecting = true;
	mt_disable();
	g_pc->ctrlr.is_disconnecting = false;
	n = admin_subs();
	g_hq = qp;
	hfree(qp);
	g_pc->ctrlr.prepare_for_reset = false;
	CHECK(admin_subs() == n);
	for (i = 0; i < 6; i++) {
		CHECK(g_fio[9800 + i].ncb == 1 && aborted_sqdel(&g_fio[9800 + i].cpl) && g_fio[9800 + i].cpl.status.dnr == 1);
		CHECK((g_fio[9800 + i].cpl.cid == IAU_TILE_TAG_NONE) == (i >= 4));
	}
	CHECK(mt_seen(9804)->n == 0 && mt_seen(9805)->n == 0);
	CHECK(g_io[9806].ncb == 1 && aborted_sqdel(&g_io[9806].cpl) && abt_ok(18, 1));
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=1 ", " ctrl=1 ", " detached=1 ", " lost=0 ", " pend_left=0", NULL) == 1);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 99 (P4.9 review I1): the same on a shared ring: A and B on one ring, IO in flight on both; after the reset's disable
 * A is freed: its drain consumes the whole ring (B's records too, delivered to B), the CLOSED ends what is left; B's
 * free then finds its route drained; every IO once, nothing lost, no admin command */
static void
case_reset_free_after_disable_shared(void)
{
	struct spdk_nvme_qpair *a, *b;
	uint32_t i, n;

	setenv("SPDK_IAU_FAST", "1", 1);
	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	CHECK(pg_poll() >= 0);
	mt_set_lat(1000000);
	for (i = 0; i < 2; i++) {
		CHECK(fread4k(a, 9900 + i) == 0 && fread4k(b, 9910 + i) == 0);
	}
	CHECK(submit_io(a, 9902, K_READ) == 0 && submit_io(b, 9912, K_READ) == 0);
	CHECK(pg_poll() >= 0);
	step();
	step();
	g_pc->ctrlr.prepare_for_reset = true;
	g_pc->ctrlr.is_disconnecting = true;
	mt_disable();
	g_pc->ctrlr.is_disconnecting = false;
	n = admin_subs();
	hfree(a);
	CHECK(g_fio[9910].ncb == 1 && g_fio[9911].ncb == 1 && g_io[9912].ncb == 1);	/* B's, in A's drain */
	hfree(b);
	g_pc->ctrlr.prepare_for_reset = false;
	CHECK(admin_subs() == n && g_freed[1] == 1 && g_freed[2] == 1);
	for (i = 0; i < 2; i++) {
		CHECK(g_fio[9900 + i].ncb == 1 && aborted_sqdel(&g_fio[9900 + i].cpl));
		CHECK(g_fio[9910 + i].ncb == 1 && aborted_sqdel(&g_fio[9910 + i].cpl));
	}
	CHECK(g_io[9902].ncb == 1 && aborted_sqdel(&g_io[9902].cpl) && aborted_sqdel(&g_io[9912].cpl));
	CHECK(pg_destroy() == 0);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

/* 100 (P4.9 review I1, A6, D18): a controller reset that reconnects a PRIVATE qpair on the resetting thread (perf's
 * fault reset runs spdk_nvme_ctrlr_reset() on the IO thread): the reconnect's drain ends the old incarnation's IO once
 * each (fetched: their records; never rung: the CLOSED walk), the ring resets, the route rejoins with gen + 1; no
 * failure reason is left (the reconnect's FLUSH made the route FLUSHING, so the detach its drain consumes flags
 * nothing): the qpair stays ENABLED, IO runs; no LOST */
static void
case_reset_reconnect_private(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint8_t gen;
	uint32_t i;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	gen = iq->gen;
	mt_set_lat(1000000);
	for (i = 0; i < 4; i++) {
		CHECK(fread4k(qp, 10000 + i) == 0);
	}
	CHECK(submit_io(qp, 10006, K_READ) == 0);
	(void)host_poll(qp, 0);
	step();
	step();
	CHECK(fread4k(qp, 10004) == 0 && fread4k(qp, 10005) == 0);	/* never rung */
	g_pc->ctrlr.is_resetting = true;
	g_pc->ctrlr.prepare_for_reset = true;
	g_pc->ctrlr.is_disconnecting = true;
	qp->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
	mt_disable();
	g_pc->ctrlr.is_disconnecting = false;
	g_pc->ctrlr.prepare_for_reset = false;
	mt_set_lat(3);
	CHECK(hconnect(qp) == 0);	/* nvme_ctrlr_reinitialize_io_qpair() */
	g_pc->ctrlr.is_resetting = false;
	CHECK(iq->state == NVME_IAU_RT_ACTIVE && iq->gen == iau_tile_member_gen_next(gen) && iq->st.rejoins == 1);
	CHECK(qp->transport_failure_reason == SPDK_NVME_QPAIR_FAILURE_NONE);
	for (i = 0; i < 6; i++) {
		CHECK(g_fio[10000 + i].ncb == 1 && aborted_sqdel(&g_fio[10000 + i].cpl));
		CHECK((g_fio[10000 + i].cpl.cid == IAU_TILE_TAG_NONE) == (i >= 4));
	}
	CHECK(g_io[10006].ncb == 1 && aborted_sqdel(&g_io[10006].cpl));
	CHECK(qp->queue_depth == 0 && qp->num_outstanding_reqs == 0);
	henable(qp);
	CHECK(nvme_qpair_get_state(qp) == NVME_QPAIR_ENABLED && qp->iau_fast == 1);
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) >= 0 && nvme_qpair_get_state(qp) == NVME_QPAIR_ENABLED);
	run_fast(qp, 10010, 20, 8);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);
	finish(qp, 1);
}

/* 101 (DV19 as amended 2026-10-19): where a request-free IO cannot be called back. (a) The engine dropped the route
 * without records (emit=false) and the target stops answering: the delete's drain ends at the bound -> LOST; the
 * request and the abort (its control written, never acked) end on the host once each; the two fetched request-free IOs
 * get no callback: IAU_TILE_LOST n=2 reason=drain, STATS lost=2, the memory kept. (b) A rejoin whose drain cannot end (an
 * R_DETACHED without CLOSED, no record after it): LOST at the reconnect (n = the request-free IO in flight,
 * reason=rejoin), -EIO, terminal; its delete (during a reset after the disable: no second drain) ends the request,
 * reports lost=3 and prints no second LOST line (M1) */
static void
case_dv19_situations(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint64_t t0;
	long base;
	uint32_t i;

	setup_fast();
	qp = fast_qpair(1);
	g_abt_qp = qp;
	mt_set_lat(1000000);
	CHECK(fread4k(qp, 10100) == 0 && fread4k(qp, 10101) == 0 && submit_io(qp, 10102, K_READ) == 0);
	(void)host_poll(qp, 0);
	step();
	step();
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, (void *)0x101, abt_cb, (void *)19) == 0);
	mt_vanish(1);
	g_nvme_iau_drain_us = 2000;
	g_hq = qp;
	hfree(qp);
	CHECK(g_io[10102].ncb == 1 && aborted_sqdel(&g_io[10102].cpl) && abt_ok(19, 1));
	CHECK(g_fio[10100].ncb == 0 && g_fio[10101].ncb == 0);
	CHECK(stderr_lines("IAU_TILE_LOST qid=1 n=2 reason=drain", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=1 ", " lost=2 ", NULL) == 1);
	base = g_md_live_allocs - g_allocs_base;
	CHECK(base == 5);	/* the LOST route's GCB, D, R, echo slab and (P4.10c) ctx region are kept */
	/* (b) */
	qp = fast_qpair(2);
	iq = IQ(qp);
	for (i = 0; i < 3; i++) {
		CHECK(fread4k(qp, 10110 + i) == 0);
	}
	CHECK(submit_io(qp, 10113, K_READ) == 0);
	(void)host_poll(qp, 0);
	step();
	step();
	mt_vanish(2);
	{
		struct nvme_iau_ring *r = iq->ring;

		iau_tile_rec_publish(&r->r[r->r_head], 0, 0, iau_tile_w2(0, IAU_TILE_R_DETACHED, 0, 0),
				   iau_tile_w3(0, iq->route, IAU_TILE_TAG_NONE, IAU_TILE_MARK_STATUS), r->r_phase);
	}
	CHECK(host_poll(qp, 0) == 0 && iq->state == NVME_IAU_RT_GONE && qp->queue_depth == 4);
	CHECK(hconnect(qp) == -EIO && iq->state == NVME_IAU_RT_LOST && iq->lost_owed);
	CHECK(g_io[10113].ncb == 0 && stderr_lines("IAU_TILE_LOST", NULL) == 1);	/* P4.10f: its end is owed (I1) */
	/* freed during a reset after its disable: a LOST route is not drained again (no wait at the bound); its owed end
	 * runs in the delete (P4.10f) */
	g_pc->ctrlr.prepare_for_reset = true;
	t0 = g_md_now;
	hfree(qp);
	g_pc->ctrlr.prepare_for_reset = false;
	CHECK(g_md_now == t0);
	CHECK(stderr_lines("IAU_TILE_LOST qid=2 n=3 reason=rejoin", NULL) == 1);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	CHECK(g_io[10113].ncb == 1 && aborted_sqdel(&g_io[10113].cpl));
	for (i = 0; i < 3; i++) {
		CHECK(g_fio[10110 + i].ncb == 0);
	}
	CHECK(stderr_lines("IAU_TILE_LOST qid=2", NULL) == 1 && stderr_lines("IAU_TILE_STATS", " qid=2 ", " lost=3 ", NULL) == 1);
}

/* ------------------------------------------------------------------ P4.10d: the P4.10a review's host fixes (I1, I3, DV19
 * cases 2 and 3, the test gaps R05 / R13 / R14) as cases 102-112 */

/* 102 (P4.10a review I1, the review's scratch PX1): a deferred group member (n4) whose callback resubmits after the reset
 * ended reconnects nested in the ring pass that delivers it (the generic submit's check_enabled(): CONNECTED -> ENABLED,
 * FAILURE_RESET -> disconnect, reinitialize). It is deferred again (IAU_TILE_RESET_DEFERRED ... nested=1, rc 0), never
 * refused (no IAU_TILE_RESET_REFUSED, not DISCONNECTED with FAILURE_LOCAL): the resubmit is queued, the attention pass
 * reconnects the member outside the pass (gen + 1), and the queued IO then completes once; the other member reconnects
 * the same way; every old IO once; no LOST */
static uint32_t g_102_resub;
static int g_102_rc = 1;

static void
hook102(struct io_ctx *c)
{
	if (c->qp == g_97_qp[0] && g_102_resub == 0) {
		g_102_resub = 1;
		g_102_rc = gen_submit(c->qp, 10210);
	}
}

static void
case_reset_redefer_nested(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	pthread_t th;
	uint8_t gen_a, gen_b;
	uint32_t i;

	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	g = GG(a);
	CHECK(pg_poll() >= 0);
	CHECK(nvme_qpair_get_state(a) == NVME_QPAIR_ENABLED && nvme_qpair_get_state(b) == NVME_QPAIR_ENABLED);
	gen_a = IQ(a)->gen;
	gen_b = IQ(b)->gen;
	mt_set_lat(1000000);
	CHECK(submit_io(a, 10200, K_READ) == 0 && submit_io(a, 10201, K_READ) == 0 && submit_io(b, 10202, K_READ) == 0);
	CHECK(pg_poll() >= 0);
	step();
	step();
	/* the reset: nvme_ctrlr_disconnect(), nvme_ctrlr_fail_io_qpairs(), the resetting context's disable */
	reset_begin(g_pc, 1, 0);
	a->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
	b->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
	reset_disable_wait(g_pc);
	reset_reconnect(g_pc);
	mt_set_lat(3);
	g_97_qp[0] = a;
	g_97_qp[1] = b;
	CHECK(pthread_create(&th, NULL, th_reinit, NULL) == 0 && pthread_join(th, NULL) == 0);
	CHECK(g_97_rc[0] == 0 && g_97_rc[1] == 0 && IQ(a)->reset_deferred && IQ(b)->reset_deferred);
	CHECK(stderr_lines("IAU_TILE_RESET_DEFERRED", NULL) == 2);
	g_pc->ctrlr.is_resetting = false;	/* the reset ends before the group's thread polls again */
	g_cb_hook = hook102;
	for (i = 0; i < 400 && g_102_resub == 0; i++) {
		step();
		(void)pg_poll();
	}
	/* the same group poll's attention pass (the re-deferral put A on the list) reconnected A, outside the ring pass */
	CHECK(g_102_resub == 1 && IQ(a)->st.rejoins == 1 && IQ(a)->gen == iau_tile_member_gen_next(gen_a));
	for (i = 0; i < 400 && !(nvme_qpair_get_state(a) == NVME_QPAIR_ENABLED && nvme_qpair_get_state(b) == NVME_QPAIR_ENABLED &&
				 IQ(a)->state == NVME_IAU_RT_ACTIVE && IQ(b)->state == NVME_IAU_RT_ACTIVE &&
				 g_io[10210].ncb == 1); i++) {
		step();
		(void)pg_poll();	/* -ENXIO once per member: its reinitialize's generic call (P4.10a report note 2) */
	}
	g_cb_hook = NULL;
	CHECK(g_102_resub == 1 && g_102_rc == 0);	/* queued (the member CONNECTED), not refused */
	CHECK(stderr_lines("IAU_TILE_RESET_DEFERRED qid=1 ", " nested=1", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_RESET_REFUSED", NULL) == 0);
	CHECK(nvme_qpair_get_state(a) == NVME_QPAIR_ENABLED && IQ(a)->state == NVME_IAU_RT_ACTIVE);
	CHECK(nvme_qpair_get_state(b) == NVME_QPAIR_ENABLED && IQ(b)->state == NVME_IAU_RT_ACTIVE);
	CHECK(a->transport_failure_reason == SPDK_NVME_QPAIR_FAILURE_NONE && b->transport_failure_reason ==
	      SPDK_NVME_QPAIR_FAILURE_NONE);
	CHECK(IQ(a)->st.rejoins == 1 && IQ(b)->st.rejoins == 1 && !IQ(a)->reset_deferred && !IQ(b)->reset_deferred);
	CHECK(IQ(a)->gen == iau_tile_member_gen_next(gen_a) && IQ(b)->gen == iau_tile_member_gen_next(gen_b));
	for (i = 0; i < 3; i++) {
		CHECK(g_io[10200 + i].ncb == 1 && aborted_sqdel(&g_io[10200 + i].cpl));
	}
	CHECK(g_io[10210].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[10210].cpl) && g_io[10210].cpl.sqid == IQ(a)->route);
	CHECK(mt_seen(10210)->n == 1 && g->stray == 0);
	hfree(a);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

/* 103 (P4.10a review I3): the D walk's range is checked in every build. A private ring past one lap (700 request-free
 * reads and an abort through 640 slots); at the controller's disable two request-free reads and an abort control are
 * written and never rung; a stale GCB d_head (d_written - d_head > d_entries: an engine that missed the A15 publish)
 * reaches the host with the CLOSED (d_written - d_head = d_entries, the first range A15 forbids). The walk ends nothing:
 * one IAU_TILE_WALK_CLAMP line, no callback from an older lap
 * (a double callback, or an ack through a freed abort context: the unchecked walk read the slots modulo d_entries).
 * The route keeps its credits: its delete's drain ends LOST at the bound, whose walk is clamped too; the abort ends
 * there once (abort_q_complete()), the two reads are counted (n=2) */
static void
case_walk_clamp(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint64_t w;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	g_abt_qp = qp;
	run_fast(qp, 10300, 600, 64);
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, (void *)0x103, abt_cb, (void *)20) == 0);
	(void)host_poll(qp, 0);
	step();
	CHECK(host_poll(qp, 0) == 0 && abt_ok(20, 1));	/* acked; its context freed; its slot stays in D */
	run_fast(qp, 10900, 100, 64);
	CHECK(iq->ring->d_written == 701 && iq->ring->d_entries == 640 && dkind(iq, 600) == IAU_TILE_K_ABORT_COOKIE);
	mt_set_lat(1000000);
	CHECK(fread4k(qp, 11000) == 0 && fread4k(qp, 11001) == 0);	/* never rung (delay_cmd_submit) */
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, (void *)0x1031, abt_cb, (void *)21) == 0);
	CHECK(iq->ctrl_inflight == 1);
	mt_disable();
	w = iq->ring->d_written;
	CHECK(iq->g->gcb->ring[0].d_head == w - 3);
	iq->g->gcb->ring[0].d_head = w - iq->ring->d_entries;	/* stale: a whole lap (A15: d_written - d_head < d_entries) */
	CHECK(host_poll(qp, 0) == 0 && iq->state == NVME_IAU_RT_GONE);
	CHECK(stderr_lines("IAU_TILE_WALK_CLAMP gid=", " ring=0 ", " entries=640", NULL) == 1);
	CHECK(g_fio[11000].ncb == 0 && g_fio[11001].ncb == 0 && g_abt[21].ncb == 0 && g_abt[20].ncb == 1);
	CHECK(qp->queue_depth == 2 && iq->ctrl_inflight == 1);
	g_nvme_iau_drain_us = 2000;
	g_hq = qp;
	hfree(qp);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	CHECK(stderr_lines("IAU_TILE_WALK_CLAMP", NULL) == 2);
	CHECK(g_fio[11000].ncb == 0 && g_fio[11001].ncb == 0 && abt_ok(21, 1) && g_abt[20].ncb == 1);
	CHECK(stderr_lines("IAU_TILE_LOST qid=1 n=2 reason=drain", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=1 ", " lost=2 ", NULL) == 1);
}

/* 104 (DV19 case 2 fixed, P4.10d): a private route's drain ends at the bound (a target that stopped answering: its
 * Delete I/O SQ fails, its engine holds). Three IOs were fetched (two request-free, a request); after the hold, four
 * request-free reads, a RAW request (its SQE slot is not a descriptor) and an abort are written (one read never rung).
 * At the bound the route ends: the unfetched request-free reads each get ABORTED_SQ_DELETION (dnr, tag NONE) from the
 * cold D walk, the requests end, the abort ends (cdw0 bit0 1); only the two fetched request-free reads are counted
 * (IAU_TILE_LOST n=2 reason=drain; no callback, DV5). The walk's first callback lets the engine answer again (the qpair
 * still exists): it fetches the descriptors the walk ended or is about to end and the SSD runs them (DV5's accepted
 * risk: the buffer of an IO already called back), their records go to the ring nothing consumes any more: each IO
 * still gets exactly one callback */
static void
hook104(struct fio *f)
{
	uint32_t i;

	if (f == &g_fio[10403]) {
		mt_hold(false);
		for (i = 0; i < 50; i++) {
			step();
		}
	}
}

static void
case_dv19_drain_unfetched(void)
{
	struct spdk_nvme_qpair *qp;
	uint32_t i;

	setup_fast();
	qp = fast_qpair(1);
	g_abt_qp = qp;
	mt_set_lat(1000000);
	CHECK(fread4k(qp, 10400) == 0 && fread4k(qp, 10401) == 0 && submit_io(qp, 10402, K_READ) == 0);
	(void)host_poll(qp, 0);
	step();
	step();
	mt_hold(true);
	for (i = 10403; i <= 10407; i++) {
		mt_set_lat_id(i, 2);
	}
	CHECK(fread4k(qp, 10403) == 0 && fread4k(qp, 10404) == 0 && submit_io(qp, 10405, K_RAW) == 0);
	CHECK(fread4k(qp, 10406) == 0);
	(void)host_poll(qp, 0);	/* rung; the engine does not answer */
	CHECK(fread4k(qp, 10407) == 0);	/* never rung */
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_fio[10403], abt_cb, (void *)22) == 0);
	CHECK(qp->queue_depth == 8 && IQ(qp)->ctrl_inflight == 1);
	mt_fail_next_delete_sq();
	g_fcb_hook = hook104;
	g_nvme_iau_drain_us = 2000;
	g_hq = qp;
	hfree(qp);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	g_fcb_hook = NULL;
	mt_vanish(1);	/* the model target lets go of the SSD queue memory the host freed (a LOST route, m4) */
	for (i = 10403; i <= 10407; i++) {
		if (i == 10405) {
			continue;
		}
		CHECK(g_fio[i].ncb == 1 && aborted_sqdel(&g_fio[i].cpl) && g_fio[i].cpl.status.dnr == 1);
		CHECK(g_fio[i].cpl.cid == IAU_TILE_TAG_NONE && mt_seen(i)->n == 1);	/* fetched late, run */
	}
	/* their five records written to the ring (10403 marked by the abort, fetched late too): nothing consumes them */
	CHECK(mt_seen(10405)->n == 1 && mt_mstat(1, "rec_cpl") == 4 && mt_mstat(1, "rec_abort_req") == 1);
	CHECK(g_io[10402].ncb == 1 && aborted_sqdel(&g_io[10402].cpl));
	CHECK(g_io[10405].ncb == 1 && aborted_sqdel(&g_io[10405].cpl) && abt_ok(22, 1));
	CHECK(g_fio[10400].ncb == 0 && g_fio[10401].ncb == 0);
	CHECK(stderr_lines("IAU_TILE_LOST qid=1 n=2 reason=drain", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=1 ", " ctrl=0 ", " lost=2 ", NULL) == 1);	/* the abort ended, not acked */
	CHECK(g_md_live_allocs - g_allocs_base == 5);	/* the LOST route's GCB, D, R, echo slab, ctx (P4.10c) are kept */
	for (i = 0; i < 20; i++) {
		step();
	}
	CHECK(g_fio[10400].ncb == 0 && g_fio[10401].ncb == 0 && g_fio[10403].ncb == 1 && g_fio[10407].ncb == 1);
}

/* 105 (DV19 case 2 fixed, P4.10d): the same on a SHARED ring, where every pass consumes the route's records. A and B on
 * one ring; A's drain ends at the bound (its Delete I/O SQ fails, the engine holds) with two fetched request-free reads,
 * two unfetched ones and an unfetched request. The walk's first callback lets the engine answer again and polls the
 * group: the engine fetches the two reads (one already called back by the walk, one not yet) and the request, the SSD
 * completes them, and the pass meets their records while A is still a member: A is LOST, so they are strays
 * (slow_record()), and the walk then ends the second read, once. Every walked IO once, the two fetched ones never
 * (n=2), no callback from a record */
static void
hook105(struct fio *f)
{
	uint32_t i;

	if (f == &g_fio[10502]) {
		mt_hold(false);
		for (i = 0; i < 50; i++) {
			step();
			(void)pg_poll();
		}
	}
}

static void
case_dv19_drain_unfetched_shared(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	uint64_t stray;
	uint32_t i;

	setenv("SPDK_IAU_FAST", "1", 1);
	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	g = GG(a);
	CHECK(pg_poll() >= 0);
	mt_set_lat(1000000);
	CHECK(fread4k(a, 10500) == 0 && fread4k(a, 10501) == 0);
	CHECK(pg_poll() >= 0);
	step();
	step();
	mt_hold(true);
	for (i = 10502; i <= 10504; i++) {
		mt_set_lat_id(i, 1);
	}
	CHECK(fread4k(a, 10502) == 0 && fread4k(a, 10503) == 0 && submit_io(a, 10504, K_READ) == 0);
	CHECK(pg_poll() >= 0);	/* rung; the engine does not answer */
	stray = g->stray;
	mt_fail_next_delete_sq();
	g_fcb_hook = hook105;
	g_nvme_iau_drain_us = 2000;
	hfree(a);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	g_fcb_hook = NULL;
	mt_vanish(1);	/* the model target lets go of the SSD queue memory the host freed (a LOST route, m4) */
	CHECK(mt_seen(10502)->n == 1 && mt_seen(10503)->n == 1 && mt_seen(10504)->n == 1);	/* fetched late, run */
	CHECK(g->stray == stray + 3);	/* their three records, met while A was a LOST member */
	CHECK(g_fio[10502].ncb == 1 && g_fio[10503].ncb == 1 && aborted_sqdel(&g_fio[10503].cpl));
	CHECK(aborted_sqdel(&g_fio[10502].cpl) && g_fio[10502].cpl.cid == IAU_TILE_TAG_NONE);
	CHECK(g_fio[10503].cpl.cid == IAU_TILE_TAG_NONE && g_io[10504].ncb == 1 && aborted_sqdel(&g_io[10504].cpl));
	CHECK(g_fio[10500].ncb == 0 && g_fio[10501].ncb == 0);
	CHECK(stderr_lines("IAU_TILE_LOST qid=1 n=2 reason=drain", NULL) == 1);
	for (i = 0; i < 20; i++) {
		step();
		CHECK(pg_poll() >= 0);
	}
	CHECK(g_fio[10500].ncb == 0 && g_fio[10501].ncb == 0 && g_fcb_total + g_cb_total == 3);
	hfree(b);
	CHECK(pg_destroy() == 0);
}

/* 106 (DV19 case 2 fixed, P4.10d; P4.10f, the P4.10c/d/e review's I1): a rejoin whose drain cannot end (the engine
 * dropped the route without records, an R_DETACHED without CLOSED came) ends the route LOST at the bound, -EIO, but
 * calls nothing back inside the connect op: its end is owed. A private qpair's next entry is its delete: there the
 * request-free read written after the drop (never fetched) gets ABORTED_SQ_DELETION from the walk, the request and an
 * abort end, the two fetched reads are counted (n=2 reason=rejoin), one LOST line */
static void
case_dv19_rejoin_unfetched(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	mt_set_lat(1000000);
	CHECK(fread4k(qp, 10600) == 0 && fread4k(qp, 10601) == 0);
	(void)host_poll(qp, 0);
	step();
	step();
	mt_vanish(1);
	CHECK(fread4k(qp, 10602) == 0 && submit_io(qp, 10603, K_READ) == 0);
	g_abt_qp = qp;
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, (void *)0x106, abt_cb, (void *)29) == 0);
	(void)host_poll(qp, 0);
	{
		struct nvme_iau_ring *r = iq->ring;

		iau_tile_rec_publish(&r->r[r->r_head], 0, 0, iau_tile_w2(0, IAU_TILE_R_DETACHED, 0, 0),
				   iau_tile_w3(0, iq->route, IAU_TILE_TAG_NONE, IAU_TILE_MARK_STATUS), r->r_phase);
	}
	CHECK(host_poll(qp, 0) == 0 && iq->state == NVME_IAU_RT_GONE && qp->queue_depth == 4);
	g_nvme_iau_drain_us = 2000;
	CHECK(hconnect(qp) == -EIO && iq->state == NVME_IAU_RT_LOST && iq->lost_owed);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	/* nothing called back inside the connect op (P4.10f) */
	CHECK(g_abt[29].ncb == 0 && abort_q_len(iq) == 1 && g_fio[10602].ncb == 0 && g_io[10603].ncb == 0);
	CHECK(qp->queue_depth == 4 && stderr_lines("IAU_TILE_LOST", NULL) == 0);
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == -ENXIO && g_fio[10602].ncb == 0);	/* DISCONNECTED */
	g_hq = qp;
	hfree(qp);
	CHECK(abt_ok(29, 1));
	CHECK(g_fio[10602].ncb == 1 && aborted_sqdel(&g_fio[10602].cpl) && g_fio[10602].cpl.cid == IAU_TILE_TAG_NONE);
	CHECK(g_io[10603].ncb == 1 && aborted_sqdel(&g_io[10603].cpl));
	CHECK(g_fio[10600].ncb == 0 && g_fio[10601].ncb == 0);
	CHECK(stderr_lines("IAU_TILE_LOST qid=1 n=2 reason=rejoin", NULL) == 1 && stderr_lines("IAU_TILE_LOST", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=1 ", " lost=2 ", NULL) == 1);
}

/* 107 (DV19 case 3 fixed, P4.10d): a private qpair freed during a controller reset BEFORE its disable (the reset just
 * began: is_disconnecting, the admin queue DISCONNECTING). The delete runs the disable itself: its admin polls, under
 * the controller lock it holds (another thread cannot take it meanwhile: the resetting context waits), write CC.EN = 0
 * (on this thread) and see CSTS.RDY = 0; then it drains: the four fetched request-free reads and the request end through
 * the detach's records (their tags), the two never rung through the CLOSED walk (tag NONE), the unfetched abort through
 * the walk's ack; no admin command, nothing lost, the memory freed. The resetting context's next admin poll sees -ENXIO
 * and finishes (nvme_ctrlr_disconnect_done()) */
static int g_107_tl = -2;

static void
hook107(uint32_t c)
{
	pthread_t th;

	if (c == 0 && g_107_tl == -2) {
		g_tl_rc = -1;
		CHECK(pthread_create(&th, NULL, th_trylock, &g_pc->ctrlr.ctrlr_lock) == 0 && pthread_join(th, NULL) == 0);
		g_107_tl = g_tl_rc;
	}
}

static void
case_reset_free_before_disable(void)
{
	struct spdk_nvme_qpair *qp;
	uint32_t i, n;

	setup_fast();
	qp = fast_qpair(1);
	g_abt_qp = qp;
	mt_set_lat(1000000);
	for (i = 0; i < 4; i++) {
		CHECK(fread4k(qp, 10700 + i) == 0);
	}
	CHECK(submit_io(qp, 10706, K_READ) == 0);
	(void)host_poll(qp, 0);
	step();
	step();
	CHECK(fread4k(qp, 10704) == 0 && fread4k(qp, 10705) == 0);	/* never rung */
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, (void *)0x107, abt_cb, (void *)23) == 0);
	reset_begin(g_pc, 2, 0);
	qp->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
	g_dis_hook = hook107;
	n = admin_subs();
	g_hq = qp;
	hfree(qp);
	g_dis_hook = NULL;
	CHECK(admin_subs() == n && g_107_tl == EBUSY);
	CHECK(g_dis[0].en0 && pthread_equal(g_dis[0].by, pthread_self()) && g_dis[0].polls == 3);
	CHECK(nvme_qpair_get_state(g_pc->ctrlr.adminq) == NVME_QPAIR_DISCONNECTED && g_pc->ctrlr.is_disconnecting);
	for (i = 0; i < 6; i++) {
		CHECK(g_fio[10700 + i].ncb == 1 && aborted_sqdel(&g_fio[10700 + i].cpl) && g_fio[10700 + i].cpl.status.dnr == 1);
		CHECK((g_fio[10700 + i].cpl.cid == IAU_TILE_TAG_NONE) == (i >= 4));
	}
	CHECK(g_io[10706].ncb == 1 && aborted_sqdel(&g_io[10706].cpl) && abt_ok(23, 1));
	CHECK(stderr_lines("IAU_TILE_RESET_DISABLE qid=1 done=1 polls=3", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=1 ", " ctrl=1 ", " detached=1 ", " lost=0 ", " pend_left=0", NULL) == 1);
	CHECK(g_md_live_allocs == g_allocs_base);
	reset_disable_wait(g_pc);
	CHECK(!g_pc->ctrlr.is_disconnecting && g_dis[0].polls == 3);
	reset_reconnect(g_pc);
	g_pc->ctrlr.is_resetting = false;
}

/* 108 (DV19 case 3 fixed, P4.10d): the same on a shared ring: A and B with IO in flight (and a read of A's never rung);
 * A freed before the disable runs it, then drains the whole ring (B's records delivered to B); B, freed after it, finds
 * the disable done (no second run) and its route drained; every IO once, no LOST, no admin command */
static void
case_reset_free_before_disable_shared(void)
{
	struct spdk_nvme_qpair *a, *b;
	uint32_t n;

	setenv("SPDK_IAU_FAST", "1", 1);
	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	CHECK(pg_poll() >= 0);
	mt_set_lat(1000000);
	CHECK(fread4k(a, 10800) == 0 && fread4k(b, 10810) == 0);
	CHECK(submit_io(a, 10802, K_READ) == 0 && submit_io(b, 10812, K_READ) == 0);
	CHECK(pg_poll() >= 0);
	step();
	step();
	CHECK(fread4k(a, 10801) == 0);
	reset_begin(g_pc, 1, 0);
	a->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
	b->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
	n = admin_subs();
	hfree(a);
	CHECK(g_dis[0].en0 && nvme_qpair_get_state(g_pc->ctrlr.adminq) == NVME_QPAIR_DISCONNECTED);
	CHECK(g_fio[10810].ncb == 1 && g_io[10812].ncb == 1);	/* B's, in A's drain */
	hfree(b);
	CHECK(admin_subs() == n && g_freed[1] == 1 && g_freed[2] == 1);
	CHECK(g_fio[10800].ncb == 1 && g_fio[10801].ncb == 1 && g_io[10802].ncb == 1);
	CHECK(aborted_sqdel(&g_fio[10800].cpl) && aborted_sqdel(&g_fio[10801].cpl) && aborted_sqdel(&g_io[10802].cpl));
	CHECK(aborted_sqdel(&g_fio[10810].cpl) && aborted_sqdel(&g_io[10812].cpl));
	CHECK(stderr_lines("IAU_TILE_RESET_DISABLE", NULL) == 1 && stderr_lines("IAU_TILE_RESET_DISABLE qid=1 done=1 ", NULL) == 1);
	reset_disable_wait(g_pc);
	reset_reconnect(g_pc);
	g_pc->ctrlr.is_resetting = false;
	CHECK(pg_destroy() == 0);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

/* 109 (DV19 case 3's residual). (a) Reentrancy (P4.10f, the P4.10c/d/e review's I2: the nesting is safe, P4.10d's guard
 * is gone): while q1's delete runs the disable, an admin command's callback (its first disable poll) frees q2. q2's
 * delete runs inside that poll: it polls the admin queue there, the disable finishes in its run (done=1), and it drains:
 * its two fetched reads and its request end through the detach's records, its never-rung read through the CLOSED walk
 * (tag NONE), every IO once, nothing lost, its memory freed; q1 then finds the disable done and drains. (b) The residual
 * that is left, the DV5 policy: a disable that never finishes (the target does not answer) within the bound: the delete
 * gives up (done=0) and the route ends LOST (n=1, reason=reset); the reset finishes later */
static struct spdk_nvme_qpair *g_109_q2;

static void
hook109(uint32_t c)
{
	if (c == 0 && g_109_q2 != NULL) {
		struct spdk_nvme_qpair *q = g_109_q2;

		g_109_q2 = NULL;
		g_hq = q;
		CHECK(hfree(q));
	}
}

static void
case_reset_free_residual(void)
{
	struct spdk_nvme_qpair *q1, *q2, *q3;
	uint32_t i;

	setup_fast();
	q1 = fast_qpair(1);
	q2 = fast_qpair(2);
	mt_set_lat(1000000);
	CHECK(fread4k(q1, 10900) == 0 && submit_io(q1, 10901, K_READ) == 0);
	CHECK(fread4k(q2, 10910) == 0 && fread4k(q2, 10911) == 0 && submit_io(q2, 10912, K_READ) == 0);
	(void)host_poll(q1, 0);
	(void)host_poll(q2, 0);
	step();
	step();
	CHECK(fread4k(q2, 10913) == 0);	/* never rung */
	reset_begin(g_pc, 1, 0);
	g_109_q2 = q2;
	g_dis_hook = hook109;
	g_hq = q1;
	hfree(q1);
	g_dis_hook = NULL;
	CHECK(g_109_q2 == NULL && g_freed[1] == 1 && g_freed[2] == 1);
	CHECK(stderr_lines("IAU_TILE_RESET_DISABLE qid=2 done=1 ", NULL) == 1 && stderr_lines("nested", NULL) == 0);
	CHECK(stderr_lines("IAU_TILE_RESET_DISABLE qid=1 done=1 ", NULL) == 1);
	CHECK(g_dis[0].en0 && pthread_equal(g_dis[0].by, pthread_self()));
	CHECK(g_fio[10900].ncb == 1 && g_io[10901].ncb == 1 && aborted_sqdel(&g_fio[10900].cpl));
	CHECK(g_fio[10913].ncb == 1 && aborted_sqdel(&g_fio[10913].cpl) && g_fio[10913].cpl.cid == IAU_TILE_TAG_NONE);
	CHECK(g_io[10912].ncb == 1 && aborted_sqdel(&g_io[10912].cpl));
	CHECK(g_fio[10910].ncb == 1 && g_fio[10911].ncb == 1 && aborted_sqdel(&g_fio[10910].cpl) &&
	      aborted_sqdel(&g_fio[10911].cpl) && g_fio[10910].cpl.cid != IAU_TILE_TAG_NONE);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=2 ", " lost=0 ", " pend_left=0", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=1 ", " lost=0 ", NULL) == 1);
	CHECK(g_md_live_allocs == g_allocs_base);	/* nothing kept */
	reset_disable_wait(g_pc);
	reset_reconnect(g_pc);
	g_pc->ctrlr.is_resetting = false;
	CHECK(g_fio[10910].ncb == 1 && g_fio[10911].ncb == 1 && g_fio[10913].ncb == 1 && g_io[10912].ncb == 1);
	/* (b) */
	q3 = fast_qpair(3);
	CHECK(fread4k(q3, 10920) == 0);
	(void)host_poll(q3, 0);
	step();
	step();
	CHECK(fread4k(q3, 10921) == 0);
	reset_begin(g_pc, 0, 1);
	mt_hold(true);		/* the target does not answer at all: its disable never finishes, nothing is fetched */
	g_nvme_iau_drain_us = 2000;
	g_hq = q3;
	hfree(q3);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	mt_vanish(3);	/* as above (m4) */
	mt_hold(false);
	CHECK(stderr_lines("IAU_TILE_RESET_DISABLE qid=3 done=0 ", NULL) == 1 && !g_dis[0].en0);
	CHECK(stderr_lines("IAU_TILE_RESET_DISABLE qid=3 ", " nested", NULL) == 0 && g_dis[0].polls > 1000);
	CHECK(g_fio[10921].ncb == 1 && aborted_sqdel(&g_fio[10921].cpl) && g_fio[10920].ncb == 0);
	CHECK(stderr_lines("IAU_TILE_LOST qid=3 n=1 reason=reset", NULL) == 1);
	g_dis[0].hang = 0;
	reset_disable_wait(g_pc);
	reset_reconnect(g_pc);
	g_pc->ctrlr.is_resetting = false;
	for (i = 0; i < 20; i++) {
		step();
	}
	CHECK(g_fio[10920].ncb == 0 && g_md_live_allocs - g_allocs_base == 5);	/* q3's LOST route: GCB, D, R, echo, ctx */
}

/* 110 (the P4.10a review's R05, m6): abort_q_issue() issues nothing on a route that left (GONE): A and C on one ring; A
 * has an IO at the SSD and three aborts (two controls rung, never fetched; the third waiting in software). The
 * controller's disable detaches A first (R_DETACHED without CLOSED), then C, the ring's last member, whose final fetch
 * answers A's two controls with orphan acks. Each ack returns its control credit, but A is GONE: the third control is not
 * written (nothing of A follows its last slot, last_w); the two aborts call back (cdw0 bit0 1), the third waits on
 * abort_q and ends once at A's delete */
static void
case_abort_issue_gone_route(void)
{
	struct spdk_nvme_qpair *a, *c;
	struct nvme_iau_group *g;

	setenv("SPDK_IAU_FAST", "1", 1);
	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	c = gmember(NULL, 2, true);
	g = GG(a);
	g_abt_qp = a;
	CHECK(pg_poll() >= 0 && IQ(c)->ring == IQ(a)->ring);
	mt_set_lat_id(11100, 100000);
	CHECK(fread4k(a, 11100) == 0);
	CHECK(pg_poll() >= 0);
	step();
	step();
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, a, (void *)0x1101, abt_cb, (void *)24) == 0);
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, a, (void *)0x1102, abt_cb, (void *)25) == 0);
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, a, (void *)0x1103, abt_cb, (void *)26) == 0);
	CHECK(IQ(a)->ctrl_inflight == 2 && abort_q_len(IQ(a)) == 3);
	CHECK(pg_poll() >= 0);	/* rung, not fetched */
	mt_disable();
	CHECK(mt_rings() == 0 && mt_rstat(2, "orphan_ack") == 2);
	(void)pg_poll();
	CHECK(IQ(a)->state == NVME_IAU_RT_GONE && g->gr[0].closed);
	CHECK(abt_ok(24, 1) && abt_ok(25, 1) && g_abt[26].ncb == 0 && abort_q_len(IQ(a)) == 1);
	CHECK(IQ(a)->ctrl_inflight == 0 && IQ(a)->ring->d_written == IQ(a)->last_w);
	CHECK(g_fio[11100].ncb == 1 && aborted_sqdel(&g_fio[11100].cpl));
	g_nvme_iau_drain_us = 2000;
	hfree(a);
	CHECK(abt_ok(26, 1));
	hfree(c);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	CHECK(pg_destroy() == 0);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

/* 111 (the P4.10a review's R13, m1: A4 as amended): an abort context ended with a control never acked reports what it
 * marked: a queued request matched (marked in software at the call), its control written but the device removed before
 * the ack: qpair_abort_reqs ends the context with cdw0 bit0 0 (marked 1), not 1 */
static void
case_abort_end_marked_pending(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint32_t i, cr;

	setup(NULL, false);
	qp = hcreate(1, 16, 64, false);
	CHECK(qp != NULL && hconnect(qp) == 0);
	henable(qp);
	iq = IQ(qp);
	g_abt_qp = qp;
	cr = iq->credits;
	mt_set_lat(1000000);
	for (i = 0; i < cr; i++) {
		CHECK(gen_submit(qp, 11200 + i) == 0);
	}
	CHECK(gen_submit(qp, 11230) == 0 && g_queued[1] == 1);
	step();
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_io[11230], abt_cb, (void *)27) == 0);
	CHECK(iq->ctrl_inflight == 1 && abort_q_len(iq) == 1 && TAILQ_FIRST(&iq->abort_q)->marked == 1);
	CHECK(TAILQ_FIRST(&iq->abort_q)->pending == 1);
	mt_vanish(1);
	g_pc->ctrlr.is_removed = true;
	g_pc->ctrlr.is_failed = true;
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == -ENXIO);
	CHECK(abt_ok(27, 0) && iq->ctrl_inflight == 0 && abort_q_len(iq) == 0);
	CHECK(g_io[11230].ncb == 1 && g_io[11230].cpl.status.sc == SPDK_NVME_SC_ABORTED_BY_REQUEST);
	g_hq = qp;
	hfree(qp);
	g_pc->ctrlr.is_removed = false;
	g_pc->ctrlr.is_failed = false;
	for (i = 0; i < cr; i++) {
		CHECK(g_io[11200 + i].ncb == 1 && aborted_sqdel(&g_io[11200 + i].cpl));
	}
}

/* 112 (the P4.10a review's R14, m6): abort by cid on a FLUSHING route (a group member disconnected with an IO still at the
 * SSD; the group passes keep consuming its records) is taken: rc 0, one ABORT_TAG written after the FLUSH; the engine
 * acks a route it is flushing with 0 (D7): the callback once, cdw0 bit0 1; the IO completes normally */
static void
case_abort_tag_flushing(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_qpair *iq;
	uint64_t w;
	uint32_t i;

	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	iq = IQ(a);
	g_abt_qp = a;
	CHECK(pg_poll() >= 0);
	mt_set_lat_id(11300, 300);
	CHECK(submit_io(a, 11300, K_READ) == 0);
	CHECK(pg_poll() >= 0);
	step();
	step();
	hdisconnect(a);
	CHECK(iq->state == NVME_IAU_RT_FLUSHING && nvme_qpair_get_state(a) == NVME_QPAIR_DISCONNECTED);
	w = iq->ring->d_written;
	CHECK(dkind(iq, w - 1) == IAU_TILE_K_FLUSH);
	CHECK(nvme_iau_ctrlr_cmd_abort(&g_pc->ctrlr, a, mt_seen(11300)->cid[0], abt_cb, (void *)28) == 0);
	CHECK(iq->ring->d_written == w + 1 && dkind(iq, w) == IAU_TILE_K_ABORT_TAG && iq->ctrl_inflight == 1);
	CHECK((uint16_t)dword(iq, w, 2) == mt_seen(11300)->cid[0]);
	for (i = 0; i < 400 && (g_abt[28].ncb == 0 || g_io[11300].ncb == 0); i++) {
		step();
		(void)pg_poll();
	}
	CHECK(abt_ok(28, 1) && mt_mstat(1, "aborts") == 1 && mt_mstat(1, "marked") == 0 && mt_mstat(1, "rec_ack") == 1);
	CHECK(iq->ctrl_inflight == 0 && g_io[11300].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[11300].cpl));
	hfree(a);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

/* 113 (P4.10a review I1, DV26): the nested re-deferral of case 102 is the group's own thread's: a deferred member
 * reconnected from another thread while the group's thread is inside a ring pass is refused as before (-EBUSY,
 * IAU_TILE_RESET_REFUSED reason=nested): no group state is touched off its thread (no attention list entry) */
static int g_113_rc = 1;

static void *
th_113(void *arg)
{
	struct spdk_nvme_qpair *qp = arg;
	bool async = qp->async;

	qp->async = false;
	g_113_rc = hconnect(qp);
	qp->async = async;
	return NULL;
}

static void
case_reset_redefer_owner_only(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_group *g;
	pthread_t th;

	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	g = GG(a);
	CHECK(pg_poll() >= 0 && nvme_qpair_get_state(a) == NVME_QPAIR_ENABLED);
	g_pc->ctrlr.is_resetting = true;
	g_97_qp[0] = a;
	g_97_qp[1] = b;
	CHECK(pthread_create(&th, NULL, th_reinit, NULL) == 0 && pthread_join(th, NULL) == 0);
	CHECK(g_97_rc[0] == 0 && IQ(a)->reset_deferred && a->transport_failure_reason == SPDK_NVME_QPAIR_FAILURE_RESET);
	g_pc->ctrlr.is_resetting = false;
	CHECK(!IQ(a)->in_attn);
	g->in_ring_poll = true;	/* the group's thread is inside a pass (white box) */
	CHECK(pthread_create(&th, NULL, th_113, a) == 0 && pthread_join(th, NULL) == 0);
	g->in_ring_poll = false;
	CHECK(g_113_rc == -EBUSY && !IQ(a)->in_attn && IQ(a)->st.rejoins == 0);
	CHECK(stderr_lines("IAU_TILE_RESET_DEFERRED", " nested=1", NULL) == 0);
	CHECK(stderr_lines("IAU_TILE_RESET_REFUSED qid=1 reason=nested", NULL) == 1);
	hfree(a);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && g_md_live_allocs == g_allocs_base);
}

/* ------------------------------------------------------------------ P4.10c: RAW payloads (plan cases 53-56) */

/* an SGL payload of up to 8 elements, iterated as the request layer's reset_sgl_fn / next_sge_fn are */
struct hsgl {
	uint32_t	n, pos, skip;		/* elements; the next one; bytes of it the reset offset consumed */
	uint32_t	resets, last_off;	/* reset_sgl_fn calls, the last one's offset */
	uint32_t	fail_at, fail_from;	/* next_sge_fn fails at element fail_at, from reset number fail_from on */
	struct {
		uint8_t		*va;
		uint32_t	len;
	} e[8];
};

static void
hsgl_reset(void *arg, uint32_t off)
{
	struct hsgl *s = arg;

	s->resets++;
	s->last_off = off;
	for (s->pos = 0; s->pos < s->n && off >= s->e[s->pos].len; s->pos++) {
		off -= s->e[s->pos].len;
	}
	s->skip = off;
}

static int
hsgl_next(void *arg, void **va, uint32_t *len)
{
	struct hsgl *s = arg;

	if (s->pos >= s->n || (s->pos == s->fail_at && s->resets >= s->fail_from)) {
		return -1;
	}
	*va = s->e[s->pos].va + s->skip;
	*len = s->e[s->pos].len - s->skip;
	s->skip = 0;
	s->pos++;
	return 0;
}

static void
hsgl_set(struct hsgl *s, uint32_t n, ...)
{
	va_list ap;
	uint32_t i;

	memset(s, 0, sizeof(*s));
	s->fail_at = UINT32_MAX;
	s->n = n;
	va_start(ap, n);
	for (i = 0; i < n; i++) {
		s->e[i].va = va_arg(ap, uint8_t *);
		s->e[i].len = va_arg(ap, uint32_t);
	}
	va_end(ap);
}

/* a READ of size bytes with payload p (SGL or contiguous), md / md_offset / payload_offset as the request layer sets
 * them on a (child) request; opc / cdw11 for the rev 1 extras; the model SSD keys by cdw10 = id */
static int
submit_pl(struct spdk_nvme_qpair *qp, uint32_t id, struct nvme_payload p, uint32_t size, uint32_t md_size,
	  uint32_t md_offset, uint32_t payload_offset, uint8_t opc)
{
	struct io_ctx *c = &g_io[id];
	struct nvme_request *req;
	int rc;

	CHECK(id < MAXIO && !c->submitted);
	req = nvme_allocate_request(qp, &p, size, md_size, io_cb, c);
	CHECK(req != NULL);
	req->md_offset = md_offset;
	req->payload_offset = payload_offset;
	req->cmd.opc = opc;
	req->cmd.nsid = 1;
	req->cmd.cdw10 = id;
	req->cmd.cdw12 = size / 512 - 1;
	memset(c, 0, sizeof(*c));
	c->req = req;
	c->qp = qp;
	c->kind = K_SGL;
	c->submitted = 1;
	rc = g_ops.qpair_submit_request(qp, req);
	if (rc != 0) {
		c->submitted = 0;
		nvme_free_request(req);
	} else {
		g_out[qp->id]++;
	}
	return rc;
}

static int
submit_sgl(struct spdk_nvme_qpair *qp, uint32_t id, struct hsgl *s, uint32_t size, uint8_t *md, uint32_t md_offset,
	   uint32_t payload_offset)
{
	return submit_pl(qp, id, NVME_PAYLOAD_SGL(hsgl_reset, hsgl_next, s, md), size, md != NULL ? 8 : 0, md_offset,
			 payload_offset, SPDK_NVME_OPC_READ);
}

/* the RAW of request id: its header in D (kind RAW, d5 / d6 = nvme_iau_req_done / the request) and the SQE in the next
 * slot as written; the list page of its in-flight index */
static void
raw_written(struct nvme_iau_qpair *iq, uint64_t pos, uint32_t id, struct spdk_nvme_cmd *sqe)
{
	struct nvme_iau_ring *r = iq->ring;

	CHECK(dkind(iq, pos) == IAU_TILE_K_RAW && dword(iq, pos, 5) == (uintptr_t)nvme_iau_req_done &&
	      dword(iq, pos, 6) == (uintptr_t)g_io[id].req);
	memcpy(sqe, r->d + (size_t)((pos + 1) % r->d_entries) * IAU_TILE_DESC_BYTES, sizeof(*sqe));
}

static uint64_t *
raw_list(struct spdk_nvme_qpair *qp, uint32_t id, uint64_t *iova)
{
	struct nvme_pcie_qpair *pq = nvme_pcie_qpair(qp);
	uint16_t idx = g_io[id].req->cmd.cid;

	*iova = pq->tr[idx].prp_sgl_bus_addr;
	return pq->prp_pool[idx].u.prp;
}

/* the SQE the SSD saw for id (its first execution), cid cleared */
static void
ssd_sqe(uint32_t id, struct spdk_nvme_cmd *c)
{
	memcpy(c, mt_seen(id)->sqe[0], sizeof(*c));
}

/* P4.10c case raw_sgl_prp (plan case 53; rev 1 cases 46-47): RAW payloads as stock's PRP path builds them
 * (nvme_pcie_qpair_build_prps_sgl_request() / build_contig_request() / nvme_pcie_prp_list_append() /
 * build_metadata()): an SGL of page-aligned elements becomes PRP1 + a PRP list in the index's list page (PRP2 its
 * address), two pages PRP2 = the second page, a first element at a dword-aligned offset and a short last one, a child
 * request's payload_offset (reset_sgl_fn at it), a metadata buffer (MPTR = md + md_offset) with an SGL and with a
 * contiguous payload, a contiguous RAW of 256 KiB (beyond an IO kind's 128 KiB) and 504 pages (PRP1 + 503 entries:
 * stock's limit, taken), a DSM with cdw11 attributes and ranges (an IO kind), a vendor opcode (RAW); the SSD gets the
 * SQE as built (cid = the engine's tag); each completes once */
static void
case_raw_sgl_prp(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	struct spdk_nvme_cmd sq, ss;
	struct hsgl s[6];
	uint64_t *list, liova, w;
	uint8_t *big;
	uint32_t base, i;

	setup(NULL, false);
	qp = make_qpair(1, true);
	iq = IQ(qp);
	big = aligned_alloc(4096, 505u * 4096u);
	CHECK(big != NULL);
	base = g_cb_total;
	/* (a) three page-aligned elements on non-adjacent pages: PRP1 + a 2-entry list */
	hsgl_set(&s[0], 3, g_buf, 4096u, g_buf + 8192, 4096u, g_buf + 16384, 4096u);
	w = iq->ring->d_written;
	CHECK(submit_sgl(qp, 11500, &s[0], 12288, NULL, 0, 0) == 0);
	CHECK(iq->ring->d_written == w + 2 && iq->st.sub_raw == 1 && s[0].resets == 1 && s[0].last_off == 0);
	raw_written(iq, w, 11500, &sq);
	list = raw_list(qp, 11500, &liova);
	CHECK(sq.psdt == SPDK_NVME_PSDT_PRP && sq.cid == 0 && sq.cdw10 == 11500 && sq.mptr == 0);
	CHECK(sq.dptr.prp.prp1 == (uintptr_t)g_buf && sq.dptr.prp.prp2 == liova && liova != 0);
	CHECK(list[0] == (uintptr_t)g_buf + 8192 && list[1] == (uintptr_t)g_buf + 16384);
	/* (b) two pages: PRP2 is the second page (the last element longer than what is left: cut to it) */
	hsgl_set(&s[1], 2, g_buf + 4096, 4096u, g_buf + 65536, 8192u);
	w = iq->ring->d_written;
	CHECK(submit_sgl(qp, 11501, &s[1], 8192, NULL, 0, 0) == 0);
	raw_written(iq, w, 11501, &sq);
	CHECK(sq.dptr.prp.prp1 == (uintptr_t)g_buf + 4096 && sq.dptr.prp.prp2 == (uintptr_t)g_buf + 65536);
	/* (c) a first element 512 B before a page end (PRP1 at its offset), a full page, a short last element */
	hsgl_set(&s[2], 3, g_buf + 4096 - 512, 512u, g_buf + 8192, 4096u, g_buf + 16384, 512u);
	w = iq->ring->d_written;
	CHECK(submit_sgl(qp, 11502, &s[2], 5120, NULL, 0, 0) == 0);
	raw_written(iq, w, 11502, &sq);
	list = raw_list(qp, 11502, &liova);
	CHECK(sq.dptr.prp.prp1 == (uintptr_t)g_buf + 3584 && sq.dptr.prp.prp2 == liova);
	CHECK(list[0] == (uintptr_t)g_buf + 8192 && list[1] == (uintptr_t)g_buf + 16384);
	/* (d) a child request 4 KiB into its SGL (payload_offset): reset_sgl_fn at 4096, the walk from the second element */
	hsgl_set(&s[3], 3, g_buf, 4096u, g_buf + 8192, 4096u, g_buf + 16384, 4096u);
	w = iq->ring->d_written;
	CHECK(submit_sgl(qp, 11503, &s[3], 8192, NULL, 0, 4096) == 0);
	CHECK(s[3].resets == 1 && s[3].last_off == 4096);
	raw_written(iq, w, 11503, &sq);
	CHECK(sq.dptr.prp.prp1 == (uintptr_t)g_buf + 8192 && sq.dptr.prp.prp2 == (uintptr_t)g_buf + 16384);
	/* (e) an SGL with a metadata buffer, 8 B into it (md_offset): MPTR = md + 8 */
	hsgl_set(&s[4], 2, g_buf, 4096u, g_buf + 8192, 4096u);
	w = iq->ring->d_written;
	CHECK(submit_sgl(qp, 11504, &s[4], 8192, g_mdbuf, 8, 0) == 0);
	raw_written(iq, w, 11504, &sq);
	CHECK(sq.mptr == (uintptr_t)g_mdbuf + 8 && sq.dptr.prp.prp1 == (uintptr_t)g_buf);
	/* (f) a contiguous payload with a metadata buffer (rev 1 case 47; until P4.10c -ENOTSUP) */
	w = iq->ring->d_written;
	CHECK(submit_io(qp, 11505, K_MD) == 0);
	raw_written(iq, w, 11505, &sq);
	CHECK(sq.mptr == (uintptr_t)g_mdbuf && sq.dptr.prp.prp1 == (uintptr_t)g_buf && sq.dptr.prp.prp2 == 0);
	/* (g) contiguous RAWs of 256 KiB (64 pages: a 63-entry list) and 504 pages (PRP1 + 503 entries, stock's limit) */
	w = iq->ring->d_written;
	CHECK(submit_pl(qp, 11506, NVME_PAYLOAD_CONTIG(g_buf, NULL), 262144, 0, 0, 0, SPDK_NVME_OPC_READ) == 0);
	raw_written(iq, w, 11506, &sq);
	list = raw_list(qp, 11506, &liova);
	CHECK(sq.dptr.prp.prp1 == (uintptr_t)g_buf && sq.dptr.prp.prp2 == liova);
	for (i = 0; i < 63; i++) {
		CHECK(list[i] == (uintptr_t)g_buf + 4096u * (i + 1));
	}
	w = iq->ring->d_written;
	CHECK(submit_pl(qp, 11507, NVME_PAYLOAD_CONTIG(big, NULL), 504u * 4096u, 0, 0, 0, SPDK_NVME_OPC_READ) == 0);
	raw_written(iq, w, 11507, &sq);
	list = raw_list(qp, 11507, &liova);
	CHECK(sq.dptr.prp.prp1 == (uintptr_t)big && sq.dptr.prp.prp2 == liova && list[502] == (uintptr_t)big + 503u * 4096u);
	/* (h) rev 1 case 47: a DSM with cdw11 attributes and 2 ranges is an IO kind; a vendor opcode goes RAW */
	w = iq->ring->d_written;
	{
		struct io_ctx *c = &g_io[11508];
		struct nvme_payload p = NVME_PAYLOAD_CONTIG(g_buf, NULL);
		struct nvme_request *req = nvme_allocate_request(qp, &p, 32, 0, io_cb, c);

		CHECK(req != NULL);
		req->cmd.opc = SPDK_NVME_OPC_DATASET_MANAGEMENT;
		req->cmd.nsid = 1;
		req->cmd.cdw10 = 1;		/* 2 ranges (the model SSD keys this one by cdw10: id 1) */
		req->cmd.cdw11 = SPDK_NVME_DSM_ATTR_DEALLOCATE;
		memset(c, 0, sizeof(*c));
		c->req = req;
		c->qp = qp;
		c->submitted = 1;
		CHECK(g_ops.qpair_submit_request(qp, req) == 0);
		g_out[qp->id]++;
	}
	CHECK(iq->ring->d_written == w + 1 && dkind(iq, w) == IAU_TILE_K_IO && iq->st.sub_req == 1);
	CHECK(dword(iq, w, 1) == (1ull | (uint64_t)SPDK_NVME_DSM_ATTR_DEALLOCATE << 32));
	w = iq->ring->d_written;
	CHECK(submit_pl(qp, 11509, NVME_PAYLOAD_CONTIG(g_buf, NULL), 4096, 0, 0, 0, 0xC2) == 0);
	CHECK(dkind(iq, w) == IAU_TILE_K_RAW && iq->st.sub_raw == 9);
	/* (i) a command without data (payload_size 0): nothing built, its dptr as the command has it (stock builds nothing
	 * for payload_size 0, :3787); psdt PRP */
	{
		struct io_ctx *c = &g_io[11510];
		struct nvme_payload p = NVME_PAYLOAD_CONTIG(NULL, NULL);
		struct nvme_request *req = nvme_allocate_request(qp, &p, 0, 0, io_cb, c);

		CHECK(req != NULL);
		req->cmd.opc = 0xC0;
		req->cmd.nsid = 1;
		req->cmd.cdw10 = 11510;
		req->cmd.dptr.prp.prp1 = 0x5000;
		req->cmd.dptr.prp.prp2 = 0x6000;
		memset(c, 0, sizeof(*c));
		c->req = req;
		c->qp = qp;
		c->submitted = 1;
		w = iq->ring->d_written;
		CHECK(g_ops.qpair_submit_request(qp, req) == 0);
		g_out[qp->id]++;
		raw_written(iq, w, 11510, &sq);
		CHECK(sq.dptr.prp.prp1 == 0x5000 && sq.dptr.prp.prp2 == 0x6000 && sq.psdt == SPDK_NVME_PSDT_PRP && sq.mptr == 0);
	}
	/* (j) one SGL element 512 B into a page over 12 KiB: PRP1 = its address (the first entry covers the 3584 B to the
	 * page end), then three page entries */
	hsgl_set(&s[5], 1, g_buf + 512, 12288u);
	w = iq->ring->d_written;
	CHECK(submit_sgl(qp, 11511, &s[5], 12288, NULL, 0, 0) == 0);
	raw_written(iq, w, 11511, &sq);
	list = raw_list(qp, 11511, &liova);
	CHECK(sq.dptr.prp.prp1 == (uintptr_t)g_buf + 512 && sq.dptr.prp.prp2 == liova);
	CHECK(list[0] == (uintptr_t)g_buf + 4096 && list[1] == (uintptr_t)g_buf + 8192 && list[2] == (uintptr_t)g_buf + 12288);
	pump(qp, base + 12);
	for (i = 11500; i < 11512; i++) {
		CHECK(g_io[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[i].cpl) && g_io[i].cpl.sqid == 0);
	}
	CHECK(g_io[11508].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[11508].cpl));
	/* the SSD saw each SQE as built, cid = the tag of its slot */
	for (i = 11500; i < 11512; i++) {
		if (i == 11508) {
			continue;
		}
		CHECK(mt_seen(i)->n == 1 && mt_seen(i)->cid[0] == g_io[i].cpl.cid);
	}
	ssd_sqe(11500, &ss);
	CHECK(ss.psdt == SPDK_NVME_PSDT_PRP && ss.dptr.prp.prp1 == (uintptr_t)g_buf && ss.cdw10 == 11500 && ss.opc == 2);
	ssd_sqe(11504, &ss);
	CHECK(ss.mptr == (uintptr_t)g_mdbuf + 8);
	ssd_sqe(11509, &ss);
	CHECK(ss.opc == 0xC2);
	ssd_sqe(11510, &ss);
	CHECK(ss.dptr.prp.prp1 == 0x5000 && ss.dptr.prp.prp2 == 0x6000);
	CHECK(mt_mstat(1, "raw_fetched") == 11 && mt_mstat(1, "rec_inval") == 0);
	check_idle(qp);
	finish(qp, 1);
	free(big);
}

/* P4.10c case raw_retry (plan case 54; DV2): a RAW (an SGL with a metadata buffer) whose first execution ends in an
 * error with DNR = 0 and retries left: RELEASE of its slot, then the host resubmits it from req->cmd (a new RAW, the
 * payload built again: reset_sgl_fn a second time), as stock re-submits the tracker (nvme_pcie_qpair_complete_tracker():
 * retry = error && nvme_completion_is_retry(cpl) && req->retries < retry_count); one callback, after the retry; the
 * SSD sees the same SQE twice but for the cid. An SGL that no longer builds at the retry (its iterator fails on the
 * second walk) is handed to the IAU to refuse: one callback, INVALID_FIELD with dnr */
static void
case_raw_retry(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	struct spdk_nvme_cmd a, b;
	struct hsgl s[2];
	const struct mt_seen *sn;
	uint32_t base;

	setup(NULL, false);
	qp = make_qpair(1, true);
	iq = IQ(qp);
	base = g_cb_total;
	hsgl_set(&s[0], 3, g_buf, 4096u, g_buf + 8192, 4096u, g_buf + 16384, 4096u);
	mt_plan(11600, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(submit_sgl(qp, 11600, &s[0], 12288, g_mdbuf, 16, 0) == 0);
	pump(qp, base + 1);
	CHECK(g_io[11600].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[11600].cpl) && g_io[11600].retries_cb == 1);
	CHECK(s[0].resets == 2 && iq->st.sub_raw == 2 && iq->st.retries == 1 && iq->st.releases == 1);
	sn = mt_seen(11600);
	CHECK(sn->n == 2 && sn->cid[0] != sn->cid[1]);
	memcpy(&a, sn->sqe[0], 64);
	memcpy(&b, sn->sqe[1], 64);
	CHECK(a.cid == sn->cid[0] && b.cid == sn->cid[1]);
	a.cid = b.cid = 0;
	CHECK(memcmp(&a, &b, 64) == 0 && a.mptr == (uintptr_t)g_mdbuf + 16 && a.dptr.prp.prp1 == (uintptr_t)g_buf);
	CHECK(dcount(iq, 0, iq->ring->d_written, IAU_TILE_K_RELEASE, sn->cid[0]) == 1);
	CHECK(dcount(iq, 0, iq->ring->d_written, IAU_TILE_K_RAW, 0xFFFF) == 2);
	CHECK(g_print_cmd == 1 && g_print_cpl == 1);	/* the retried error printed once (complete_tracker) */
	/* the retry's build fails (the iterator fails from its second reset on, at element 1) */
	hsgl_set(&s[1], 3, g_buf, 4096u, g_buf + 8192, 4096u, g_buf + 16384, 4096u);
	s[1].fail_at = 1;
	s[1].fail_from = 2;
	mt_plan(11601, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(submit_sgl(qp, 11601, &s[1], 12288, NULL, 0, 0) == 0);
	pump(qp, base + 2);
	CHECK(g_io[11601].ncb == 1 && g_io[11601].cpl.status.sct == SPDK_NVME_SCT_GENERIC &&
	      g_io[11601].cpl.status.sc == SPDK_NVME_SC_INVALID_FIELD && g_io[11601].cpl.status.dnr == 1);
	CHECK(s[1].resets == 2 && mt_seen(11601)->n == 1 && mt_mstat(1, "rec_inval") == 1);
	check_idle(qp);
	g_hq = qp;
	hfree(qp);
	CHECK(g_md_live_allocs == g_allocs_base && stderr_lines("IAU_TILE_STATS", " lost=0 ", NULL) == 1);
}

/* one refused RAW: rc 0, no callback in the submit, the command in flight (index, credit, iterate_requests), one
 * descriptor written: the IO kind the IAU refuses (opcode 0xFF, the broadcast nsid, d5 / d6 = nvme_iau_req_done / the
 * request), nothing for the SSD */
static int g_iter_n;
static struct nvme_request *g_iter_seen[256];
static int
iter_collect(struct nvme_request *req, void *arg)
{
	int stop = arg != NULL ? *(int *)arg : 0;

	if (g_iter_n < 256) {
		g_iter_seen[g_iter_n] = req;
	}
	g_iter_n++;
	return stop != 0 && g_iter_n == stop ? 7 : 0;
}

static bool
iter_has(struct nvme_request *req)
{
	int i;

	for (i = 0; i < g_iter_n && i < 256; i++) {
		if (g_iter_seen[i] == req) {
			return true;
		}
	}
	return false;
}

static void
refused_raw(struct spdk_nvme_qpair *qp, uint32_t id, uint64_t w)
{
	struct nvme_iau_qpair *iq = IQ(qp);

	CHECK(g_io[id].submitted && g_io[id].ncb == 0);
	CHECK(iq->ring->d_written == w + 1 && dkind(iq, w) == IAU_TILE_K_IO);
	CHECK(iau_tile_d0_opc(dword(iq, w, 0)) == 0xFF && (uint32_t)dword(iq, w, 4) == 0xFFFFFFFFu);
	CHECK(iau_tile_d0_route(dword(iq, w, 0)) == iq->route && iau_tile_d0_gen(dword(iq, w, 0)) == iq->gen);
	CHECK(dword(iq, w, 5) == (uintptr_t)nvme_iau_req_done && dword(iq, w, 6) == (uintptr_t)g_io[id].req);
	CHECK(iq->inflight[g_io[id].req->cmd.cid] == g_io[id].req);
	g_iter_n = 0;
	CHECK(g_ops.qpair_iterate_requests(qp, iter_collect, NULL) == 0 && iter_has(g_io[id].req));
}

static void
refused_cpl(uint32_t id, uint16_t route)
{
	CHECK(g_io[id].ncb == 1 && g_io[id].cpl.status.sct == SPDK_NVME_SCT_GENERIC &&
	      g_io[id].cpl.status.sc == SPDK_NVME_SC_INVALID_FIELD && g_io[id].cpl.status.dnr == 1);
	CHECK(g_io[id].cpl.sqid == route && g_io[id].cpl.cid == IAU_TILE_TAG_NONE && mt_seen(id)->n == 0);
}

static struct spdk_nvme_qpair *g_116_qp;
static struct hsgl g_116_sgl;
static uint32_t g_116_rc = 99, g_116_ncb_in_submit = 99;
static void
hook_116(struct io_ctx *c)
{
	if (c != &g_io[11720]) {
		return;
	}
	/* a bad RAW submitted from a callback (the qpair in its completion context): deferred as well (DV29) */
	g_116_rc = (uint32_t)submit_sgl(g_116_qp, 11721, &g_116_sgl, 8192, NULL, 0, 0);
	g_116_ncb_in_submit = g_io[11721].ncb;
}

/* P4.10c case raw_bad_payload (plan case 55): every payload stock's PRP path refuses (nvme_pcie_prp_list_append(),
 * build_prps_sgl_request(), build_metadata(): bad vtophys) fails as nvme_pcie_fail_request_bad_vtophys() fails it: the
 * submit returns 0, no callback in the submitter's context, the command in flight until a poll delivers INVALID_FIELD
 * with dnr (printed once), the SSD never sees it (has_pending_vtophys_failures semantics; DV29: the poll that consumes
 * the IAU's refusal, which the engine counts in rec_inval). P4.10f (the P4.10c/d/e review's I4): an empty element is
 * skipped as stock skips it (built, not refused), and a middle element not ending on a page boundary is no longer a tile
 * refusal (stock asserts it on this path; case 124 compares it with stock's release build). Also: from a completion
 * context (deferred too), on a shared group's member, and a disconnect before the IAU fetched it
 * (ABORTED_SQ_DELETION, once) */
static void
case_raw_bad_payload(void)
{
	struct spdk_nvme_qpair *qp, *a, *b;
	struct nvme_iau_qpair *iq;
	struct hsgl s[8];
	uint8_t *big;
	uint64_t w;
	uint32_t base, i, pc;

	setup(NULL, false);
	qp = make_qpair(1, true);
	iq = IQ(qp);
	big = aligned_alloc(4096, 506u * 4096u);
	CHECK(big != NULL);
	base = g_cb_total;
	pc = g_print_cmd;
	/* (1) a middle element that does not start on a page (PRP 1 not page aligned; it ends on one) */
	hsgl_set(&s[0], 3, g_buf, 4096u, g_buf + 8192 + 512, 3584u, g_buf + 16384, 4096u);
	/* (2) a second element not starting on a page (P4.10f: P4.10c's "middle element not ending on a page" refusal is
	 * gone; this one refuses as stock does: PRP 2 not page aligned) */
	hsgl_set(&s[1], 3, g_buf, 4096u, g_buf + 8192, 4096u, g_buf + 16384 + 2048, 2048u);
	/* (3) next_sge_fn fails */
	hsgl_set(&s[2], 2, g_buf, 4096u, g_buf + 8192, 4096u);
	s[2].fail_at = 1;
	s[2].fail_from = 1;
	/* (4) an element not dword aligned */
	hsgl_set(&s[3], 2, g_buf + 2, 4094u, g_buf + 8192, 4096u);
	/* (5) the iterator ends before payload_size is covered (next_sge_fn fails past its last element) */
	hsgl_set(&s[4], 2, g_buf, 4096u, g_buf + 8192, 4096u);
	/* (6) a metadata buffer not dword aligned */
	hsgl_set(&s[5], 1, g_buf, 4096u);
	for (i = 0; i < 6; i++) {
		static const uint32_t sz[6] = { 11776, 10240, 8192, 8190, 12288, 4096 };

		w = iq->ring->d_written;
		CHECK(submit_sgl(qp, 11700 + i, &s[i], sz[i], i == 5 ? g_mdbuf : NULL, i == 5 ? 2 : 0, 0) == 0);
		refused_raw(qp, 11700 + i, w);
	}
	/* (7) a contiguous payload not dword aligned (until P4.10c -EINVAL at the submit) */
	w = iq->ring->d_written;
	CHECK(submit_io(qp, 11706, K_UNAL) == 0);
	refused_raw(qp, 11706, w);
	/* (8) out of PRP entries: 505 pages (stock: PRP1 + at most 503 list entries) */
	w = iq->ring->d_written;
	CHECK(submit_pl(qp, 11707, NVME_PAYLOAD_CONTIG(big, NULL), 505u * 4096u, 0, 0, 0, SPDK_NVME_OPC_READ) == 0);
	refused_raw(qp, 11707, w);
	CHECK(qp->queue_depth == 8 && iq->st.sub_raw == 0 && g_cb_total == base);
	CHECK(stderr_lines("vtophys or other payload buffer related error", NULL) == 8);
	CHECK(stderr_lines("PRP 1 not page aligned", NULL) == 1 && stderr_lines("out of PRP entries", NULL) == 1);
	CHECK(stderr_lines("PRP 2 not page aligned", NULL) == 1 && stderr_lines("not dword aligned", NULL) == 3);
	CHECK(stderr_lines("next_sge_fn", NULL) == 0 && stderr_lines(": empty", NULL) == 0);	/* stock's messages only */
	pump(qp, base + 8);
	for (i = 11700; i < 11708; i++) {
		refused_cpl(i, iq->route);
	}
	CHECK(g_print_cmd == pc + 8 && mt_mstat(1, "rec_inval") == 8 && mt_mstat(1, "raw_fetched") == 0);
	/* (9) from a completion context: deferred too, delivered by a later poll */
	g_116_qp = qp;
	hsgl_set(&g_116_sgl, 2, g_buf, 4096u, g_buf + 8192 + 4, 4096u);
	g_cb_hook = hook_116;
	CHECK(submit_io(qp, 11720, K_READ) == 0);
	pump(qp, base + 9);
	g_cb_hook = NULL;
	CHECK(g_116_rc == 0 && g_116_ncb_in_submit == 0 && g_io[11721].ncb == 0);
	pump(qp, base + 10);
	refused_cpl(11721, iq->route);
	check_idle(qp);
	/* (10) the qpair freed before the IAU fetched it (delay_cmd_submit: not rung): the target's Delete I/O SQ detaches the
	 * member with its final fetch, which ends the descriptor as any unfetched IO, ABORTED_SQ_DELETION (dnr), once;
	 * nothing left */
	hsgl_set(&s[6], 2, g_buf, 4096u, g_buf + 8192 + 64, 4096u);
	w = iq->ring->d_written;
	CHECK(submit_sgl(qp, 11722, &s[6], 8192, NULL, 0, 0) == 0);
	refused_raw(qp, 11722, w);
	g_hq = qp;
	hfree(qp);
	CHECK(g_io[11722].ncb == 1 && aborted_sqdel(&g_io[11722].cpl) && g_io[11722].cpl.status.dnr == 1 &&
	      mt_seen(11722)->n == 0);
	CHECK(g_md_live_allocs == g_allocs_base && stderr_lines("IAU_TILE_STATS", " qid=1 ", " lost=0 ", NULL) == 1);
	/* (10b) a route that ends LOST at its drain bound (the target holds, Delete I/O SQ fails) before the IAU fetched it:
	 * the request ends there, ABORTED_SQ_DELETION once (route_lost() -> abort_leftovers(), inflight[]) */
	qp = make_qpair(2, true);
	iq = IQ(qp);
	mt_hold(true);
	hsgl_set(&s[6], 2, g_buf, 4096u, g_buf + 8192 + 64, 4096u);
	w = iq->ring->d_written;
	CHECK(submit_sgl(qp, 11723, &s[6], 8192, NULL, 0, 0) == 0);
	refused_raw(qp, 11723, w);
	mt_fail_next_delete_sq();
	g_nvme_iau_drain_us = 2000;
	g_hq = qp;
	hfree(qp);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	mt_vanish(2);
	CHECK(g_io[11723].ncb == 1 && aborted_sqdel(&g_io[11723].cpl) && mt_seen(11723)->n == 0);
	CHECK(stderr_lines("IAU_TILE_LOST qid=2 n=0 reason=drain", NULL) == 1);
	mt_hold(false);
	free(big);
	/* (11) a shared group's member: refused by the IAU on the shared ring, delivered by the group pass */
	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	base = g_cb_total;
	hsgl_set(&s[7], 2, g_buf, 4096u, g_buf + 8192 + 8, 4096u);
	w = IQ(b)->ring->d_written;
	CHECK(submit_sgl(b, 11730, &s[7], 8192, NULL, 0, 0) == 0);
	refused_raw(b, 11730, w);
	reads_on(a, 11731, 3, 0);
	gpump(base + 4);
	refused_cpl(11730, IQ(b)->route);
	CHECK(IQ(b)->route == 1 && g_io[11733].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[11733].cpl));
	hfree(a);
	hfree(b);
	CHECK(pg_destroy() == 0 && g_md_live_allocs == g_allocs_base);
}

/* P4.10c case iterate_requests (plan case 56): the transport's iterate op (stock vfio-user registers none; stock PCIe
 * walks the outstanding trackers, nvme_pcie_qpair_iterate_requests()) visits exactly the request-backed IO in flight:
 * request-backed IO kinds, RAW, a parked retry, a refused RAW awaiting its record; not request-free IO (no request)
 * nor requests the generic layer still queues; an iter_fn that returns non-zero stops the walk with that rc; the admin
 * queue's walk is its trackers' */
static void
case_iterate_requests(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	struct hsgl s;
	uint32_t i, base, n;
	int stop;

	setup_fast();
	CHECK(g_stock_ops.qpair_iterate_requests == NULL && g_ops.qpair_iterate_requests != NULL);
	qp = fast_qpair(1);
	iq = IQ(qp);
	base = g_cb_total + g_fcb_total;
	/* a parked retry: a request-backed read whose first execution fails with DNR = 0, its retry held long */
	mt_plan(11800, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(submit_io(qp, 11800, K_READ) == 0);
	host_poll(qp, 0);	/* rung */
	for (i = 0; i < 10 && mt_seen(11800)->n == 0; i++) {
		step();		/* the SSD fetches it with the default latency */
	}
	mt_set_lat_id(11800, 200);	/* its re-issue stays in flight */
	for (i = 0; i < 20 && iq->n_pend == 0; i++) {
		step();
		host_poll(qp, 0);
	}
	CHECK(iq->n_pend == 1);
	/* nothing below is rung before the walks (delay_cmd_submit): every command in flight, none fetched */
	for (i = 0; i < 3; i++) {
		CHECK(fread4k(qp, 11810 + i) == 0);			/* request-free: no request */
	}
	CHECK(submit_io(qp, 11801, K_READ) == 0 && submit_io(qp, 11802, K_READ) == 0);	/* IO kinds */
	CHECK(submit_io(qp, 11803, K_RAW) == 0);					/* RAW */
	hsgl_set(&s, 2, g_buf, 4096u, g_buf + 8192 + 4, 4096u);
	CHECK(submit_sgl(qp, 11804, &s, 8192, NULL, 0, 0) == 0);			/* refused, awaiting its record */
	g_iter_n = 0;
	CHECK(g_ops.qpair_iterate_requests(qp, iter_collect, NULL) == 0);
	CHECK(g_iter_n == 5);
	for (i = 11800; i < 11805; i++) {
		CHECK(iter_has(g_io[i].req));
	}
	for (i = 0, n = 0; i < iq->credits; i++) {
		n += iq->inflight[i] != NULL;
	}
	CHECK(n == 5 && qp->queue_depth == 8);	/* 5 requests + 3 request-free credits */
	/* an iter_fn that returns non-zero at its second call stops the walk with that rc */
	stop = 2;
	g_iter_n = 0;
	CHECK(g_ops.qpair_iterate_requests(qp, iter_collect, &stop) == 7 && g_iter_n == 2);
	/* the admin queue: its outstanding trackers (none here) */
	g_iter_n = 0;
	CHECK(g_ops.qpair_iterate_requests(&g_aq->qpair, iter_collect, NULL) == 0 && g_iter_n == 0);
	fpump(qp, base + 8);
	for (i = 11800; i < 11804; i++) {
		CHECK(g_io[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[i].cpl));
	}
	refused_cpl(11804, iq->route);
	for (i = 0; i < 3; i++) {
		CHECK(g_fio[11810 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[11810 + i].cpl));
	}
	g_iter_n = 0;
	CHECK(g_ops.qpair_iterate_requests(qp, iter_collect, NULL) == 0 && g_iter_n == 0);	/* nothing in flight */
	check_idle(qp);
	g_hq = qp;
	hfree(qp);
	/* every credit taken by a request (every in-flight index, the first and the last included): all visited */
	qp = make_qpair(2, true);
	iq = IQ(qp);
	base = g_cb_total + g_fcb_total;
	for (i = 0; i < iq->credits; i++) {
		CHECK(submit_io(qp, 11900 + i, K_READ) == 0);
	}
	CHECK(qp->queue_depth == iq->credits && iq->idx_top == 0);
	g_iter_n = 0;
	CHECK(g_ops.qpair_iterate_requests(qp, iter_collect, NULL) == 0 && g_iter_n == (int)iq->credits);
	for (i = 0; i < iq->credits; i++) {
		CHECK(iter_has(iq->inflight[i]));
	}
	fpump(qp, base + iq->credits);
	check_idle(qp);
	g_hq = qp;
	hfree(qp);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* ------------------------------------------------------------------ P4.10c: the host's GCB ctx region (A19 / A21) */

/* every byte of the region zero (IAU-owned, zeroed at the group's creation) */
static bool
ctx_zero(const struct nvme_iau_group *g)
{
	const uint8_t *p = g->ctx;
	uint32_t i;

	for (i = 0; i < g->ctx_bytes; i++) {
		if (p[i] != 0) {
			return false;
		}
	}
	return true;
}

/* the header as A21 has it: ctx_iova non-zero, 4 KiB aligned, the group's own allocation; ctx_bytes = want */
static void
ctx_check_published(const struct nvme_iau_group *g, uint64_t want)
{
	CHECK(g->ctx != NULL && g->ctx_iova == (uintptr_t)g->ctx && (g->ctx_iova & 4095) == 0);
	CHECK(g->gcb->ctx_iova == g->ctx_iova && g->gcb->ctx_bytes == g->ctx_bytes && g->ctx_bytes == want);
	CHECK(ctx_zero(g));
}

/* P4.10f (A23): a shared group's region for its one credit count c: sum over its K rings of n_k B(c), n_k =
 * min(floor(floor(min(d - 1, r) / 3) / (c + 1)), the ring's routes r < 256, r mod K == k) */
static uint64_t
a23_bytes(uint32_t k_rings, uint32_t e, uint32_t c)
{
	uint64_t sum = 0, n, routes;
	uint32_t k;

	for (k = 0; k < k_rings; k++) {
		routes = (IAU_TILE_MAX_ROUTES - 1u - k) / k_rings + 1u;
		n = ((uint64_t)(e - 1) / 3u) / (c + 1u);
		sum += (n < routes ? n : routes) * mt_ctx_private_bytes(c);
	}
	return sum;
}

/* P4.10c case ctx_region_sizes: the host's ctx_bytes for private groups is A21's, the target's formula
 * (iau_tile_ctx_private_bytes(), P4.10e: B(c), c = 1 .. 1536 credits); for shared groups (P4.10f) A23's, the group's one
 * credit count c (sum over K rings of n_k B(c)), never more than A21's credit-free bound (the target's
 * iau_tile_ctx_ring_bytes(), M(floor(min(d - 1, r) / 3)) per ring; K = 1..4, 64 .. 65535 entries; A23's example value
 * literally: 28 x 61,440 at 16384 entries and 192 credits); the region is published at the group's creation, before any
 * member's Create I/O SQ (the target's bind reads it), unchanged while the group lives, and freed with the group */
static void
case_ctx_sizes(void)
{
	static const uint32_t cr[] = { 1, 2, 3, 4, 5, 63, 64, 65, 191, 192 };
	/* nreq: the members' io_queue_requests (their credits = min(192, nreq) at QS); P4.10f adds three distinguishing
	 * points: 191 credits (B(c) has a pad), 16720 entries (floor(U / c) != floor(U / (c + 1))), 16212 entries (one route
	 * fewer than floor(e / 3) would admit) */
	static const struct { uint32_t k, e, nreq; } gs[] = { { 1, 64, 20 }, { 1, 2048, NREQ }, { 2, 2048, NREQ },
		{ 3, 1000, NREQ }, { 1, 16384, NREQ }, { 2, 16384, NREQ }, { 4, 65535, NREQ }, { 1, 2048, 191 },
		{ 1, 16720, NREQ }, { 1, 16212, NREQ }
	};
	struct spdk_nvme_qpair *qp, *b;
	struct nvme_iau_group *g;
	uint64_t want, iova, a21;
	uint32_t j, k;
	long base;

	setup(NULL, false);
	for (j = 0; j <= SPDK_COUNTOF(cr); j++) {
		uint32_t c = j < SPDK_COUNTOF(cr) ? cr[j] : 1536;

		base = g_md_live_allocs;
		qp = hcreate(1, j < SPDK_COUNTOF(cr) ? QS : 2048, c, true);	/* credits = min(entries - entries / 4, nreq) */
		CHECK(qp != NULL && hconnect(qp) == 0);
		henable(qp);
		g = IQ(qp)->g;
		CHECK(IQ(qp)->credits == c && g->is_private);
		want = mt_ctx_private_bytes(c);
		CHECK(want == 320ull * c + 64ull * ((4 - c % 4) % 4));	/* B(c), A21 */
		ctx_check_published(g, want);
		hfree(qp);
		CHECK(g_md_live_allocs == base);	/* the region went with the group */
	}
	CHECK(mt_ctx_private_bytes(192) == 61440);	/* A21's private example (d = r = 640) */
	for (j = 0; j < SPDK_COUNTOF(gs); j++) {
		uint32_t nreq = gs[j].nreq;	/* 64 entries: 20 credits (3 c + 3 <= 63) */

		setup_group(gs[j].k, gs[j].e);
		qp = hcreate(1, QS, nreq, true);
		CHECK(qp != NULL);
		nvme_qpair_set_state(qp, NVME_QPAIR_DISCONNECTED);
		CHECK(pg_add(qp) == 0);
		g = GG(qp);
		CHECK(g->credits == IQ(qp)->credits && IQ(qp)->credits == spdk_min(nreq, NTR));
		want = a23_bytes(gs[j].k, gs[j].e, IQ(qp)->credits);
		for (k = 0, a21 = 0; k < gs[j].k; k++) {
			a21 += mt_ctx_ring_bytes(gs[j].e, gs[j].e);
		}
		CHECK(want != 0 && want <= a21);
		ctx_check_published(g, want);	/* at the group's creation: before the first Create I/O SQ */
		CHECK(!mt_sq_exists(1) && mt_rings() == 0);
		if (gs[j].e == 16384) {
			/* A23: 28 routes of 192 credits per ring of 16384 entries (A21's credit-free M: 1,747,200 B) */
			CHECK(want == gs[j].k * 1720320ull && a21 == gs[j].k * 1747200ull);
		}
		if (gs[j].nreq == 191) {
			CHECK(want == 3 * 61184ull);	/* B(191) = 64 (955 + 1); floor(682 / 192) = 3 routes */
		} else if (gs[j].e == 16720) {
			CHECK(want == 28 * 61440ull);	/* floor(5573 / 193) = 28 (29 x 579 > 16719) */
		} else if (gs[j].e == 16212) {
			CHECK(want == 27 * 61440ull);	/* floor(5403 / 193) = 27 (28 x 579 = 16212 > 16211) */
		}
		iova = g->ctx_iova;
		CHECK(hconnect(qp) == 0);
		if (gs[j].e != 64) {
			b = gmember(NULL, 2, true);
			CHECK(GG(b) == g && g->gcb->ctx_iova == iova && g->gcb->ctx_bytes == want);	/* unchanged */
			hfree(b);
		}
		CHECK(g->gcb->ctx_iova == iova && g->gcb->ctx_bytes == want);
		hfree(qp);
		CHECK(pg_destroy() == 0);
		CHECK(g_md_live_allocs == g_allocs_base);	/* the region went with the group */
	}
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);
}

static uint64_t g_ctx_shrink_to;	/* the Create I/O SQ hook's white-box ctx_bytes (0: none) */
static uint16_t g_ctx_shrink_qid;

static void
hook_ctx_shrink(uint8_t opc, uint16_t qid)
{
	hook_admin(opc, qid);
	if (opc == SPDK_NVME_OPC_CREATE_IO_SQ && qid == g_ctx_shrink_qid && g_ctx_shrink_to != 0) {
		IQ(g_qps[qid])->g->gcb->ctx_bytes = (uint32_t)g_ctx_shrink_to;
	}
}

/* n members qid 1.. of the shared group (K = k), each bound with its ctx block; reads on each; the blocks by first
 * fit over the GCB's one map (equal credits, routes joined in order: route r at r x B(192)), every IO one slot-line
 * store at fetch and one load at completion */
static void
ctx_shared_set(uint32_t k, uint32_t n, uint32_t id0)
{
	struct spdk_nvme_qpair *m[64], *x;
	struct nvme_iau_group *g;
	uint64_t held, st, ld, want = a23_bytes(k, 16384, NTR);
	uint32_t i, off, sl, base;
	char q[64];

	setup_group(k, 16384);
	mt_spill(true);
	for (i = 0; i < n; i++) {
		m[i] = gmember(NULL, (uint16_t)(1 + i), true);
		CHECK(mt_bound((uint16_t)(1 + i)) && IQ(m[i])->route == i);
		CHECK(mt_ctx_block((uint16_t)(1 + i), &off, &sl) && sl == NTR && off == i * 61440u);
	}
	g = GG(m[0]);
	CHECK(g->ctx_bytes == want && mt_ctxgcbs() == 1);
	CHECK(want == k * 28 * 61440ull);	/* A23 */
	CHECK(mt_ctx_held(g->gcb_iova, &held) == n && held == n * 61440ull && held == want);	/* exact: the set fills it */
	/* the invariant's maximum: one more route of 192 credits does not fit any ring (the host refuses it at its join;
	 * the target never sees it) */
	x = hcreate((uint16_t)(1 + n), QS, NREQ, true);
	CHECK(x != NULL);
	nvme_qpair_set_state(x, NVME_QPAIR_DISCONNECTED);
	snprintf(q, sizeof(q), "IAU_TILE_JOIN_REFUSED qid=%u ", 1 + n);
	CHECK(pg_add(x) == -ENOSPC && stderr_lines(q, NULL) == 1);
	CHECK(hconnect(x) == 0 && IQ(x)->g->is_private);	/* it runs on its own private group instead */
	base = g_cb_total;
	for (i = 0; i < n; i++) {
		reads_on(m[i], id0 + i * 10, 10, 0);
	}
	gpump(base + n * 10);
	for (i = 0; i < n; i++) {
		CHECK(g_io[id0 + i * 10].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[id0 + i * 10 + 9].cpl));
		mt_spill_counts((uint16_t)(1 + i), &st, &ld);
		CHECK(st == 10 && ld == 10);
	}
	for (i = 0; i < n; i++) {
		hfree(m[i]);
	}
	CHECK(mt_rings() == 1);	/* x's private ring */
	hfree(x);
	CHECK(pg_destroy() == 0 && mt_ctxgcbs() == 0 && mt_rings() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* P4.10c case ctx_region_spill_e2e (the P4.10a/b review's end-to-end test, A21): with the target's IAU_TILE_CTX_SPILL=1
 * (mt_spill(), sq_eng6_attach()'s ctx path) the host-sized region passes the target's checks (region, sum, first fit,
 * lines, set_ctx) and binds at a private group (B(c)) and at shared groups at the ring invariant's maximum route set
 * (K = 1: 28 routes of 192 credits on a 16384-entry ring; K = 2: 56), the spill engine runs every IO; a region one byte
 * short of the set's blocks is refused at the last bind (CTX, nothing bound), so the check is live */
static void
case_ctx_spill_e2e(void)
{
	struct spdk_nvme_qpair *qp, *m[28], *y;
	uint64_t st, ld, held;
	uint32_t off, sl, i;

	/* (a) private: B(192) binds; 300 reads, each one store and one load; the map goes with the member */
	setup(NULL, false);
	mt_spill(true);
	qp = make_qpair(1, true);
	CHECK(mt_ctx_block(1, &off, &sl) && off == 0 && sl == NTR && IQ(qp)->g->ctx_bytes == mt_ctx_private_bytes(NTR));
	CHECK(mt_ctx_held(IQ(qp)->g->gcb_iova, &held) == 1 && held == mt_ctx_private_bytes(NTR));
	run_reads(qp, 11000, 300, 64, K_READ);
	mt_spill_counts(1, &st, &ld);
	CHECK(st == 300 && ld == 300);
	finish(qp, 1);
	CHECK(mt_ctxgcbs() == 0);
	/* (b) private, the region one byte short of B(192) (white box, before the Create I/O SQ): refused, nothing bound */
	g_ctx_shrink_qid = 2;
	g_ctx_shrink_to = mt_ctx_private_bytes(NTR) - 1;
	g_admin_hook = hook_ctx_shrink;
	qp = hcreate(2, QS, NREQ, true);
	CHECK(qp != NULL && hconnect(qp) != 0 && !mt_bound(2));
	CHECK(strstr(mt_last_refusal(), "IAU_ENGINE6_CTX_SPILL_REFUSED qid=2 ") != NULL &&
	      strstr(mt_last_refusal(), "cannot hold one 192-slot route block (61440 B)") != NULL);
	CHECK(mt_ctxgcbs() == 0);	/* the bind's reference dropped */
	hfree(qp);
	g_admin_hook = hook_admin;
	g_ctx_shrink_to = 0;
	CHECK(g_md_live_allocs == g_allocs_base);
	/* (c), (d) the maximum route sets */
	ctx_shared_set(1, 28, 13000);
	ctx_shared_set(2, 56, 13400);
	/* (e) K = 1, the region shrunk to the 28 blocks' need - 1 before the first bind: 27 bind, the 28th is refused by
	 * the sum check (CTX: the held blocks plus its own exceed the region), the map unchanged, the others unaffected */
	setup_group(1, 16384);
	mt_spill(true);
	g_ctx_shrink_qid = 1;
	g_ctx_shrink_to = 28 * 61440ull - 1;
	g_admin_hook = hook_ctx_shrink;
	for (i = 0; i < 27; i++) {
		m[i] = gmember(NULL, (uint16_t)(1 + i), true);
	}
	g_admin_hook = hook_admin;
	CHECK(GG(m[0])->gcb->ctx_bytes == 28 * 61440u - 1);
	y = hcreate(28, QS, NREQ, true);
	CHECK(y != NULL);
	nvme_qpair_set_state(y, NVME_QPAIR_DISCONNECTED);
	CHECK(pg_add(y) == 0 && hconnect(y) != 0 && !mt_bound(28));
	CHECK(strstr(mt_last_refusal(), "IAU_ENGINE6_CTX_SPILL_REFUSED qid=28 route=27 ") != NULL &&
	      strstr(mt_last_refusal(), "(CTX)") != NULL);
	CHECK(mt_ctx_held(GG(m[0])->gcb_iova, &held) == 27 && held == 27 * 61440ull);
	/* the failed connect leaves y DISCONNECTED on the connected list (hdisconnect() returns early): the poll group's
	 * disconnect moves it, as nvme_transport_connect_qpair_fail() -> nvme_poll_group_disconnect_qpair() */
	CHECK(nvme_qpair_get_state(y) == NVME_QPAIR_DISCONNECTED && y->poll_group_tailq_head == &g_tg->connected_qpairs);
	CHECK(g_ops.poll_group_disconnect_qpair(y) == 0);
	STAILQ_REMOVE(&g_tg->connected_qpairs, y, spdk_nvme_qpair, poll_group_stailq);
	g_tg->num_connected_qpairs--;
	STAILQ_INSERT_TAIL(&g_tg->disconnected_qpairs, y, poll_group_stailq);
	y->poll_group_tailq_head = &g_tg->disconnected_qpairs;
	i = g_cb_total;
	reads_on(m[26], 14000, 5, 0);
	gpump(i + 5);
	CHECK(g_io[14004].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[14004].cpl));
	hfree(y);
	for (i = 0; i < 27; i++) {
		hfree(m[i]);
	}
	CHECK(pg_destroy() == 0 && mt_ctxgcbs() == 0);
	CHECK(g_md_live_allocs == g_allocs_base && stderr_lines("IAU_TILE_LOST", NULL) == 0);
}

/* ------------------------------------------------------------------ P4.10f: the P4.10c/d/e review's fixes (cases 120-) */

/* the application frees its qpair from the first callback it gets (spdk_nvme_ctrlr_free_io_qpair(), supported from a
 * completion callback: deferred inside the qpair's completion context); in_connect: whether that callback ran inside the
 * connect op */
static int g_lf_n, g_lf_in_connect, g_lf_icc = -1, g_lf_connecting;

static void
hook_lost_free(struct io_ctx *c)
{
	if (g_lf_n++ == 0) {
		g_lf_in_connect = g_lf_connecting;
		g_lf_icc = c->qp->in_completion_context;
		hfree_api(c->qp);
	}
}

/* 120 (P4.10f, the P4.10c/d/e review's I1 and its scratch proof PX1): a private qpair's reconnect (the connect of
 * nvme_ctrlr_reinitialize_io_qpair(), as a controller reset runs it) whose drain ends at the bound: the engine dropped
 * the route without records (mt_vanish), an R_DETACHED without CLOSED made it GONE, two requests and a fetched
 * request-free read are in flight. The application frees the qpair from the first callback it gets. Until P4.10f that
 * callback ran inside the connect op (route_lost() -> abort_leftovers()), outside any completion context, so the free
 * destroyed the qpair under the walk: heap-use-after-free in abort_leftovers() (ASan), SIGSEGV (lean). Now the connect
 * op calls nothing back (-EIO, LOST, the end owed); a DISCONNECTED private qpair's generic poll stops before the
 * transport, so the end runs in the application's own free (the delete) under the completion-context guard: the
 * callback's free of the same qpair is deferred (delete_after_completion_context) inside the delete already under way;
 * each request once, the fetched read withheld (n=1), one transport delete */
static void
case_rejoin_lost_free_private(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	mt_set_lat(1000000);
	CHECK(fread4k(qp, 12000) == 0);
	(void)host_poll(qp, 0);
	step();
	step();
	mt_vanish(1);
	CHECK(submit_io(qp, 12003, K_READ) == 0 && submit_io(qp, 12004, K_READ) == 0);
	(void)host_poll(qp, 0);
	{
		struct nvme_iau_ring *r = iq->ring;

		iau_tile_rec_publish(&r->r[r->r_head], 0, 0, iau_tile_w2(0, IAU_TILE_R_DETACHED, 0, 0),
				   iau_tile_w3(0, iq->route, IAU_TILE_TAG_NONE, IAU_TILE_MARK_STATUS), r->r_phase);
	}
	CHECK(host_poll(qp, 0) == 0 && iq->state == NVME_IAU_RT_GONE && qp->queue_depth == 3);
	g_nvme_iau_drain_us = 2000;
	g_cb_hook = hook_lost_free;
	g_lf_connecting = 1;
	CHECK(hconnect(qp) == -EIO);	/* nvme_ctrlr_reinitialize_io_qpair()'s connect, and its failure path */
	g_lf_connecting = 0;
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	CHECK(g_lf_n == 0 && g_freed[1] == 0 && iq->state == NVME_IAU_RT_LOST && iq->lost_owed == 1);
	CHECK(g_io[12003].ncb == 0 && g_io[12004].ncb == 0 && qp->queue_depth == 3);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0 && stderr_lines("IAU_TILE_RESET_REFUSED qid=1 state=5 ", NULL) == 1);
	CHECK(nvme_qpair_get_state(qp) == NVME_QPAIR_DISCONNECTED);
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == -ENXIO && g_lf_n == 0);
	g_hq = qp;
	hfree(qp);	/* the application's free */
	g_cb_hook = NULL;
	CHECK(g_lf_n == 2 && !g_lf_in_connect && g_lf_icc == 1 && g_freed[1] == 1);
	CHECK(g_io[12003].ncb == 1 && aborted_sqdel(&g_io[12003].cpl) && g_io[12004].ncb == 1 &&
	      aborted_sqdel(&g_io[12004].cpl));
	CHECK(g_io[12003].cpl.status.dnr == 1 && g_io[12004].cpl.status.dnr == 1);	/* P4.11b: the LOST end's dnr */
	CHECK(g_fio[12000].ncb == 0);	/* fetched: withheld (DV19 case 2, DV5) */
	CHECK(stderr_lines("IAU_TILE_LOST qid=1 n=1 reason=rejoin", NULL) == 1 && stderr_lines("IAU_TILE_LOST", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=1 ", " lost=1 ", NULL) == 1);
	CHECK(g_md_live_allocs - g_allocs_base == 5);	/* the LOST route's GCB, D, R, echo, ctx are kept */
}

/* 121 (P4.10f, I1 on a shared ring, which the review suspected; P4.11b: the ends' dnr, and a record of A arriving between
 * the LOST mark and the owed end is a stray, MP02 / MP03): member A of a group with B; the engine drops A
 * (mt_vanish) and stops answering (a request and a request-free read written after that are never fetched), an
 * R_DETACHED without CLOSED makes A GONE (the attention pass disconnects it); the application
 * reconnects A on the group's thread (spdk_nvme_ctrlr_reconnect_io_qpair()) and its drain ends at the bound. Until
 * P4.10f A's callbacks ran inside that connect op and the free one of them asks for ran there too (the poll group not
 * in a pass): use-after-free. Now nothing is called back inside the connect op; the group's next attention pass runs A's
 * end under the guard (its never-fetched read by the walk, tag NONE; its request), carries out the free its callback
 * asked for (the destroy at the pass end), and B keeps running; A's fetched read is withheld (n=1) */
static void
case_rejoin_lost_free_shared(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_qpair *ia;
	struct nvme_iau_group *g;
	uint64_t stray0;
	uint32_t i, base;

	setenv("SPDK_IAU_FAST", "1", 1);
	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	ia = IQ(a);
	g = GG(a);
	CHECK(pg_poll() >= 0);
	mt_set_lat(1000000);
	CHECK(fread4k(a, 12100) == 0);
	CHECK(pg_poll() >= 0);
	step();
	step();
	CHECK(pg_poll() >= 0);
	mt_vanish(1);
	mt_hold(true);	/* the engine stops answering: nothing written from here on is fetched */
	CHECK(submit_io(a, 12103, K_READ) == 0 && fread4k(a, 12104) == 0);
	CHECK(pg_poll() >= 0);
	{
		struct nvme_iau_ring *r = ia->ring;

		iau_tile_rec_publish(&r->r[r->r_head], 0, 0, iau_tile_w2(0, IAU_TILE_R_DETACHED, 0, 0),
				   iau_tile_w3(0, ia->route, IAU_TILE_TAG_NONE, IAU_TILE_MARK_STATUS), r->r_phase);
	}
	for (i = 0; i < 4 && nvme_qpair_get_state(a) != NVME_QPAIR_DISCONNECTED; i++) {
		(void)pg_poll();	/* the R_DETACHED (GONE, FAILED), then the attention pass's disconnect */
	}
	CHECK(ia->state == NVME_IAU_RT_GONE && nvme_qpair_get_state(a) == NVME_QPAIR_DISCONNECTED && a->queue_depth == 3);
	g_nvme_iau_drain_us = 2000;
	g_cb_hook = hook_lost_free;
	g_fcb_hook = NULL;
	g_lf_connecting = 1;
	CHECK(hconnect(a) == -EIO);	/* the application's reconnect on the group's thread */
	g_lf_connecting = 0;
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	CHECK(g_lf_n == 0 && g_freed[1] == 0 && ia->state == NVME_IAU_RT_LOST && ia->lost_owed == 1 && ia->in_attn);
	CHECK(g_io[12103].ncb == 0 && g_fio[12104].ncb == 0 && stderr_lines("IAU_TILE_LOST", NULL) == 0);
	/* P4.11b (the P4.11 review's MP03; A24: an engine that comes back between the mark and the end): before the owed end
	 * runs, a record for A's never-fetched read arrives (its GCB d_head not published, so the end's walk still covers
	 * it): A's records stray from the mark on (route_qp cleared), so it is counted, never delivered; the walk ends the
	 * read once (tag NONE) */
	stray0 = g->stray;
	inject(g, ia->route % g->k, (uint64_t)(uintptr_t)fio_cb, (uint64_t)(uintptr_t)&g_fio[12104],
	       iau_tile_w2(mt_cdw0(0x0123), IAU_TILE_R_CPL, 0, 0), iau_tile_w3(0, ia->route, 0x0123, 0), 0);
	base = g->attn_calls;
	CHECK(pg_poll() >= 0);	/* the attention pass: A's owed end, then its free */
	g_cb_hook = NULL;
	CHECK(g_lf_n == 1 && !g_lf_in_connect && g_lf_icc == 1 && g_freed[1] == 1 && g->attn_calls > base);
	CHECK(g->stray == stray0 + 1);
	CHECK(g_io[12103].ncb == 1 && aborted_sqdel(&g_io[12103].cpl) && g_io[12103].cpl.status.dnr == 1);
	CHECK(g_fio[12104].ncb == 1 && aborted_sqdel(&g_fio[12104].cpl) && g_fio[12104].cpl.cid == IAU_TILE_TAG_NONE);
	CHECK(g_fio[12100].ncb == 0 && g->n_members == 1);
	CHECK(stderr_lines("IAU_TILE_LOST qid=1 n=1 reason=rejoin", NULL) == 1 && stderr_lines("IAU_TILE_LOST", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_STATS", " qid=1 ", " lost=1 ", NULL) == 1);
	mt_hold(false);
	base = g_cb_total;
	reads_on(b, 12110, 2, 2);
	gpump(base + 2);	/* B keeps running */
	CHECK(g_io[12110].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[12110].cpl) && g_io[12111].ncb == 1);
	hfree(b);
	CHECK(g->n_members == 0);
}

/* a shared group member of queue size qs and nreq requests (credits = min(qs - qs / 4 capped at 128, nreq)), added to
 * the poll group; returns pg_add()'s rc (connected only if 0) */
static int
gmember_qs(uint16_t qid, uint32_t qs, uint32_t nreq, struct spdk_nvme_qpair **out)
{
	struct spdk_nvme_qpair *qp = hcreate(qid, qs, nreq, true);
	int rc;

	CHECK(qp != NULL);
	nvme_qpair_set_state(qp, NVME_QPAIR_DISCONNECTED);
	rc = pg_add(qp);
	*out = qp;
	return rc;
}

/* 122 (P4.10f, the P4.10c/d/e review's I3; plan amendment A23, the equal-credit join rule): with the target's
 * IAU_TILE_CTX_SPILL=1 (BIND step 7 as the tile runs it), K = 1, 16384 entries. (a) The review's counterexample sequence
 * by queue size: five members of queue size 256 (routes 0-4), three of 1024 (routes 5-7), routes 1, 3 and 6 released
 * (deleted), then a member of 2048. Under the old rule their credits were 192, 896 and 1920, and the last bind hit
 * CTX_FRAG while the invariant and the A21 sum admitted it (reports/p4_10f.md; points/p410f/px3b.txt). Now the group's
 * credit count is its first member's, 192: the larger queues join with 192 (credits= 192 in IAU_TILE_QPAIR and the
 * target's BIND), every block is B(192) at a multiple of 61,440, the 2048 member binds (route 1, the freed block at
 * 61,440); no CTX_SPILL refusal; every member runs IO with one slot-line store and load per IO. (b) A member whose
 * queue holds fewer (queue size 128: 96 credits) is refused at its join (IAU_TILE_JOIN_REFUSED reason=credits, -EINVAL,
 * the target never sees it) and can run on a private group instead. (c) A23 is exact with cut members: the group filled
 * to the invariant's maximum (28 routes, mixed queue sizes) holds blocks equal to the whole region (28 x 61,440); the
 * 29th member is refused by the invariant (need_d), with the group's count, and keeps its own (P4.11b, m2: the cut runs
 * only once the route and ring fit; a private group then runs its 896). (d) A first member that does not fit a ring alone
 * creates no group */
static void
case_equal_credit_join(void)
{
	static const uint32_t qs3[3] = { 256, 1024, 2048 };
	struct spdk_nvme_qpair *m[29], *x;
	struct nvme_iau_group *g;
	uint64_t held, st, ld;
	uint32_t i, off, sl, base;
	char q[96];

	int rc;

	setup_group(1, 16384);
	mt_spill(true);
	for (i = 0; i < 8; i++) {
		CHECK(gmember_qs((uint16_t)(1 + i), i < 5 ? 256 : 1024, 4096, &m[i]) == 0);
		CHECK(hconnect(m[i]) == 0 && mt_bound((uint16_t)(1 + i)) && IQ(m[i])->route == i);
	}
	g = GG(m[0]);
	hfree(m[1]);
	hfree(m[3]);
	hfree(m[6]);
	CHECK(gmember_qs(30, 2048, 4096, &x) == 0);
	rc = hconnect(x);
	if (rc != 0) {
		fprintf(stderr, "case 122: the 2048 member's bind: %s\n", mt_last_refusal());	/* the old rule: CTX_FRAG */
	}
	CHECK(rc == 0 && mt_bound(30) && IQ(x)->route == 1 && IQ(x)->credits == NTR && IQ(x)->entries == 2048);
	CHECK(mt_ctx_block(30, &off, &sl) && sl == NTR && off == 61440u);
	CHECK(g->credits == NTR && g->ctx_bytes == 28 * 61440u);
	for (i = 0; i < 8; i++) {
		if (i != 1 && i != 3 && i != 6) {
			CHECK(IQ(m[i])->credits == NTR && mt_ctx_block((uint16_t)(1 + i), &off, &sl) && sl == NTR &&
			      off == i * 61440u);
		}
	}
	CHECK(IQ(m[5])->entries == 1024 && stderr_lines("IAU_TILE_QPAIR qid=6 ", " credits=192 ", NULL) == 1);
	CHECK(stderr_lines("IAU_ENGINE6_BIND ctrlr=0 qid=6 ", " credits=192 ", NULL) == 1);
	CHECK(stderr_lines("IAU_ENGINE6_CTX_SPILL_REFUSED", NULL) == 0 && strstr(mt_last_refusal(), "CTX") == NULL);
	CHECK(mt_ctx_held(g->gcb_iova, &held) == 6 && held == 6 * 61440ull);
	m[1] = x;
	base = g_cb_total;
	for (i = 0; i < 8; i++) {
		if (i != 3 && i != 6) {
			reads_on(m[i], 12200 + i * 10, 10, 0);
		}
	}
	gpump(base + 60);
	CHECK(g_io[12219].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[12219].cpl));
	mt_spill_counts(30, &st, &ld);
	CHECK(st == 10 && ld == 10);
	/* (b) a queue of 128 entries: 96 credits < the group's 192 */
	CHECK(gmember_qs(31, 128, 4096, &x) == -EINVAL && !mt_sq_exists(31) && IQ(x)->g == NULL);
	snprintf(q, sizeof(q), "IAU_TILE_JOIN_REFUSED qid=31 gid=%u reason=credits credits=96 group_credits=192 ", g->gid);
	CHECK(stderr_lines(q, NULL) == 1);
	CHECK(hconnect(x) == 0 && IQ(x)->g->is_private && IQ(x)->credits == 96);	/* it runs on its own private group */
	hfree(x);
	/* (c) fill to the invariant's maximum with mixed queue sizes: the blocks fill A23's region exactly */
	m[3] = m[6] = NULL;
	for (i = 0; g->n_members < 28; i++) {
		uint16_t qid = (uint16_t)(32 + i);

		CHECK(i < 22 && gmember_qs(qid, qs3[i % 3], 4096, &x) == 0 && hconnect(x) == 0 && IQ(x)->credits == NTR);
		CHECK(IQ(x)->route == (i == 0 ? 3u : i == 1 ? 6u : 6u + i));	/* the lowest free route first */
		m[IQ(x)->route] = x;
	}
	CHECK(i == 22 && mt_ctx_held(g->gcb_iova, &held) == 28 && held == g->ctx_bytes && held == 28 * 61440ull);
	CHECK(gmember_qs(60, 1024, 4096, &x) == -ENOSPC &&
	      stderr_lines("IAU_TILE_JOIN_REFUSED qid=60 ", " credits=192 need_d=", NULL) == 1);
	/* P4.11b (the P4.11 review's m2 and its proof PX5): the refused member keeps its own 896 credits (the group's count is
	 * taken only once the join fits) and runs them on a private group */
	CHECK(IQ(x)->g == NULL && IQ(x)->credits == 896 && IQ(x)->idx_top == 896 && IQ(x)->entries == 1024);
	CHECK(hconnect(x) == 0 && IQ(x)->g->is_private && IQ(x)->credits == 896);
	CHECK(stderr_lines("IAU_TILE_QPAIR qid=60 ", " credits=896 ", NULL) == 1);
	hfree(x);
	for (i = 0; i < 28; i++) {
		hfree(m[i]);
	}
	CHECK(pg_destroy() == 0 && mt_ctxgcbs() == 0 && g_md_live_allocs == g_allocs_base);
	CHECK(stderr_lines("IAU_ENGINE6_CTX_SPILL_REFUSED", NULL) == 0 && stderr_lines("IAU_TILE_LOST", NULL) == 0);
	/* (d) a first member that does not fit a ring alone (64 entries; 192 credits need 579 D entries) is refused without
	 * creating the group, so the group's count is always that of a member that joined: the next member (20 credits)
	 * creates it with 20 */
	setup_group(1, 64);
	i = (uint32_t)stderr_lines("IAU_TILE_GROUP ", " private=0", NULL);
	CHECK(gmember_qs(1, QS, NREQ, &x) == -ENOSPC && stderr_lines("IAU_TILE_JOIN_REFUSED qid=1 gid=none ", " credits=192 ", NULL) == 1);
	CHECK(stderr_lines("IAU_TILE_GROUP ", " private=0", NULL) == (int)i && IQ(x)->g == NULL);
	hfree(x);
	CHECK(gmember_qs(2, 64, 20, &x) == 0 && hconnect(x) == 0 && GG(x)->credits == 20 && IQ(x)->credits == 20);
	CHECK(stderr_lines("IAU_TILE_GROUP ", " private=0", NULL) == (int)i + 1 && GG(x)->ctx_bytes == mt_ctx_private_bytes(20));
	hfree(x);
	CHECK(pg_destroy() == 0);
}

/* 125 (P4.10f, I1): the owed end of a shared member's LOST rejoin ends everything of the route at the attention pass,
 * its abort contexts included (cdw0 bit0 1), with no free asked for: the member stays in its group, LOST, until the
 * application frees it, and its delete then ends nothing more */
static void
case_rejoin_lost_shared_owed(void)
{
	struct spdk_nvme_qpair *a, *b;
	struct nvme_iau_qpair *ia;
	struct nvme_iau_group *g;
	uint32_t i, base;

	setenv("SPDK_IAU_FAST", "1", 1);
	setup_group(1, 2048);
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	ia = IQ(a);
	g = GG(a);
	g_abt_qp = a;
	CHECK(pg_poll() >= 0);
	mt_set_lat(1000000);
	CHECK(fread4k(a, 12500) == 0);
	CHECK(pg_poll() >= 0);
	step();
	step();
	CHECK(pg_poll() >= 0);
	mt_vanish(1);
	mt_hold(true);
	CHECK(submit_io(a, 12503, K_READ) == 0 && fread4k(a, 12504) == 0);
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, a, (void *)0x125, abt_cb, (void *)31) == 0);
	CHECK(pg_poll() >= 0);
	{
		struct nvme_iau_ring *r = ia->ring;

		iau_tile_rec_publish(&r->r[r->r_head], 0, 0, iau_tile_w2(0, IAU_TILE_R_DETACHED, 0, 0),
				   iau_tile_w3(0, ia->route, IAU_TILE_TAG_NONE, IAU_TILE_MARK_STATUS), r->r_phase);
	}
	for (i = 0; i < 4 && nvme_qpair_get_state(a) != NVME_QPAIR_DISCONNECTED; i++) {
		(void)pg_poll();
	}
	CHECK(ia->state == NVME_IAU_RT_GONE && nvme_qpair_get_state(a) == NVME_QPAIR_DISCONNECTED);
	g_nvme_iau_drain_us = 2000;
	CHECK(hconnect(a) == -EIO && ia->state == NVME_IAU_RT_LOST && ia->lost_owed == 1);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	CHECK(g_abt[31].ncb == 0 && g_io[12503].ncb == 0 && g_fio[12504].ncb == 0);
	CHECK(pg_poll() >= 0);	/* the attention pass: the owed end */
	CHECK(abt_ok(31, 1) && abort_q_len(ia) == 0 && ia->ctrl_inflight == 0);
	CHECK(g_io[12503].ncb == 1 && aborted_sqdel(&g_io[12503].cpl) && g_fio[12504].ncb == 1 &&
	      aborted_sqdel(&g_fio[12504].cpl) && g_fio[12500].ncb == 0);
	CHECK(ia->lost_owed == 0 && g->n_members == 2 && g_freed[1] == 0);	/* still a member: no free was asked for */
	CHECK(stderr_lines("IAU_TILE_LOST qid=1 n=1 reason=rejoin", NULL) == 1);
	base = g_cb_total;
	hfree(a);
	CHECK(g_cb_total == base && g_freed[1] == 1 && stderr_lines("IAU_TILE_LOST", NULL) == 1);
	mt_hold(false);
	base = g_cb_total;
	reads_on(b, 12510, 2, 2);
	gpump(base + 2);
	CHECK(g_io[12511].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[12511].cpl));
	hfree(b);
	CHECK(g->n_members == 0);
}

/* ------------------------------------------------------------------ P4.10f I4: RAW payloads against stock itself */

/* stock as the oracle (the review's I4: the harness compares against stock behaviour): a stock PCIe IO qpair on the
 * same controller (nvme_pcie_ctrlr_create_io_qpair(), never connected; delay_cmd_submit, so no doorbell is written),
 * whose nvme_pcie_qpair_submit_request() builds a request exactly as stock does: its SQE in the qpair's SQ memory, its
 * list in the tracker's list page; a payload stock cannot describe marks the tracker bad_vtophys (outside a completion
 * context) and writes no SQE. Nothing completes on it */
static struct spdk_nvme_qpair *g_oq;
static struct spdk_nvme_pcie_stat g_oq_stat;

static void
oracle_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	CHECK(false);	/* the oracle never completes anything */
}

static void
oracle_setup(bool disable_merge)
{
	struct spdk_nvme_io_qpair_opts o;

	memset(&o, 0, sizeof(o));
	o.io_queue_size = QS;
	o.io_queue_requests = NREQ;
	o.delay_cmd_submit = true;
	o.disable_pcie_sgl_merge = disable_merge;
	g_oq = nvme_pcie_ctrlr_create_io_qpair(&g_pc->ctrlr, 64, &o);
	CHECK(g_oq != NULL && g_oq->iau_kind != NVME_IAU_KIND_TILE);
	nvme_pcie_qpair(g_oq)->stat = &g_oq_stat;
	g_allocs_base = g_md_live_allocs;	/* the oracle stays */
}

/* a generated SGL: element i at base + i * stride, len bytes (n of them), element sub replaced by (sub_va, sub_len) */
struct gsgl {
	uint8_t		*base, *sub_va;
	uint32_t	n, len, stride, sub, sub_len, pos, skip, resets, fail_at;
};

static void
gsgl_el(const struct gsgl *s, uint32_t i, uint8_t **va, uint32_t *len)
{
	*va = i == s->sub ? s->sub_va : s->base + (size_t)i * s->stride;
	*len = i == s->sub ? s->sub_len : s->len;
}

static void
gsgl_reset(void *arg, uint32_t off)
{
	struct gsgl *s = arg;
	uint8_t *va;
	uint32_t len;

	s->resets++;
	for (s->pos = 0; s->pos < s->n; s->pos++) {
		gsgl_el(s, s->pos, &va, &len);
		if (off < len) {
			break;
		}
		off -= len;
	}
	s->skip = off;
}

static int
gsgl_next(void *arg, void **va, uint32_t *len)
{
	struct gsgl *s = arg;
	uint8_t *v;
	uint32_t l;

	if (s->pos >= s->n || s->pos == s->fail_at) {
		return -1;
	}
	gsgl_el(s, s->pos, &v, &l);
	*va = (uint64_t)(uintptr_t)v == UINT64_MAX ? v : v + s->skip;	/* a bit bucket keeps its marker */
	*len = l - s->skip;
	s->skip = 0;
	s->pos++;
	return 0;
}

static void
gsgl_set(struct gsgl *s, uint8_t *base, uint32_t n, uint32_t len, uint32_t stride)
{
	memset(s, 0, sizeof(*s));
	s->base = base;
	s->n = n;
	s->len = len;
	s->stride = stride;
	s->sub = UINT32_MAX;
	s->fail_at = UINT32_MAX;
}

/* one payload built by both: tile's RAW on qp (request id) and stock's submit on the oracle (its own copy of the
 * iterator). They must agree: both refuse it (tile: the IAU-refused descriptor; stock: bad_vtophys, no SQE), or both build
 * the same SQE (cid aside; stock's list-page bus address mapped to the tile index's: PRP2, an SGL segment's address, the
 * metadata SGL's MPTR) and the same list page, byte for byte (both zeroed first). Returns 1 built, 0 refused, -1 on a
 * disagreement */
static int
raw_vs_stock(struct spdk_nvme_qpair *qp, uint32_t id, struct nvme_payload pv, struct nvme_payload ps, uint32_t size,
	     uint32_t md_size, uint32_t md_off, uint32_t pl_off, uint8_t opc)
{
	struct nvme_iau_qpair *iq = IQ(qp);
	struct nvme_pcie_qpair *opq = nvme_pcie_qpair(g_oq), *pq = nvme_pcie_qpair(qp);
	uint64_t w = iq->ring->d_written, obus, vbus, moff = offsetof(struct nvme_tracker_list_page, meta_sgl);
	struct spdk_nvme_cmd vs, ss;
	struct nvme_request *oreq;
	struct nvme_tracker *otr;
	bool v_ref, s_ref;
	uint16_t ot, idx;

	idx = iq->idx_stack[iq->idx_top - 1];	/* the index tile takes next */
	memset(pq->tr[idx].list_page, 0, sizeof(struct nvme_tracker_list_page));
	oreq = nvme_allocate_request(g_oq, &ps, size, md_size, oracle_cb, NULL);
	CHECK(oreq != NULL);
	oreq->md_offset = md_off;
	oreq->payload_offset = pl_off;
	oreq->cmd.opc = opc;
	oreq->cmd.nsid = 1;
	oreq->cmd.cdw10 = id;
	oreq->cmd.cdw12 = size / 512 - 1;
	otr = TAILQ_FIRST(&opq->free_tr);
	CHECK(otr != NULL);
	memset(otr->list_page, 0, sizeof(struct nvme_tracker_list_page));
	ot = opq->sq_tail;
	CHECK(nvme_pcie_qpair_submit_request(g_oq, oreq) == 0);
	CHECK(&opq->tr[oreq->cmd.cid] == otr);
	s_ref = otr->bad_vtophys;
	CHECK(s_ref == (opq->sq_tail == ot));	/* refused: no SQE written */
	CHECK(submit_pl(qp, id, pv, size, md_size, md_off, pl_off, opc) == 0);
	CHECK(g_io[id].req->cmd.cid == idx);
	v_ref = dkind(iq, w) == IAU_TILE_K_IO && iau_tile_d0_opc(dword(iq, w, 0)) == 0xFF;
	CHECK(v_ref == s_ref);
	if (v_ref != s_ref) {
		fprintf(stderr, "RAW_VS_STOCK id=%u v6 %s, stock %s\n", id, v_ref ? "refused" : "built", s_ref ? "refused" : "built");
		return -1;
	}
	if (v_ref) {
		return 0;
	}
	raw_written(iq, w, id, &vs);
	ss = opq->cmd[ot];
	obus = otr->prp_sgl_bus_addr;
	vbus = pq->tr[idx].prp_sgl_bus_addr;
	ss.cid = 0;
	if (ss.psdt == SPDK_NVME_PSDT_PRP) {
		if (ss.dptr.prp.prp2 == obus) {
			ss.dptr.prp.prp2 = vbus;
		}
	} else if (ss.dptr.sgl1.unkeyed.type == SPDK_NVME_SGL_TYPE_LAST_SEGMENT && ss.dptr.sgl1.address == obus) {
		ss.dptr.sgl1.address = vbus;
	}
	if (ss.psdt == SPDK_NVME_PSDT_SGL_MPTR_SGL && ss.mptr == obus + moff) {
		ss.mptr = vbus + moff;
	}
	CHECK(memcmp(&ss, &vs, sizeof(vs)) == 0 && vs.cdw10 == id);
	CHECK(memcmp(otr->list_page, pq->tr[idx].list_page, sizeof(struct nvme_tracker_list_page)) == 0);
	if (memcmp(&ss, &vs, sizeof(vs)) != 0) {
		fprintf(stderr, "RAW_VS_STOCK id=%u SQE differs: psdt %u/%u dptr %" PRIx64 ":%" PRIx64 " / %" PRIx64 ":%" PRIx64
			" mptr %" PRIx64 "/%" PRIx64 "\n", id, ss.psdt, vs.psdt, ss.dptr.prp.prp1, ss.dptr.prp.prp2,
			vs.dptr.prp.prp1, vs.dptr.prp.prp2, ss.mptr, vs.mptr);
		return -1;
	}
	return 1;
}

static int
gsgl_vs_stock(struct spdk_nvme_qpair *qp, uint32_t id, struct gsgl *s, uint32_t size, uint8_t *md, uint32_t md_off,
	      uint8_t opc)
{
	struct gsgl s2 = *s;

	return raw_vs_stock(qp, id, NVME_PAYLOAD_SGL(gsgl_reset, gsgl_next, s, md),
			    NVME_PAYLOAD_SGL(gsgl_reset, gsgl_next, &s2, md), size, md != NULL ? 8 : 0, md_off, 0, opc);
}

static int
contig_vs_stock(struct spdk_nvme_qpair *qp, uint32_t id, uint8_t *buf, uint32_t size, uint8_t *md, uint8_t opc)
{
	return raw_vs_stock(qp, id, NVME_PAYLOAD_CONTIG(buf, md), NVME_PAYLOAD_CONTIG(buf, md), size, md != NULL ? 8 : 0, 0, 0,
			    opc);
}

/* a private qpair's end after n_inval IAU-refused RAWs: idle, freed, nothing kept or lost */
static void
finish_refused(struct spdk_nvme_qpair *qp, uint16_t qid, uint32_t n_inval)
{
	CHECK(mt_mstat(qid, "rec_inval") == n_inval && mt_mstat(qid, "credit_stalls") == 0);
	check_idle(qp);
	g_hq = qp;
	hfree(qp);
	CHECK(!mt_sq_exists(qid) && !mt_cq_exists(qid) && g_md_live_allocs == g_allocs_base);
	CHECK(stderr_lines("IAU_TILE_STATS", " lost=0 ", " pend_left=0", NULL) == 1 && stderr_lines("IAU_TILE_LOST", NULL) == 0);
}

/* the SQE the model SSD saw for id equals the RAW as written but for the cid (the engine's tag) */
static void
raw_seen_as_written(struct spdk_nvme_qpair *qp, uint32_t id, uint64_t pos)
{
	struct spdk_nvme_cmd a, b;

	raw_written(IQ(qp), pos, id, &a);
	ssd_sqe(id, &b);
	CHECK(mt_seen(id)->n == 1 && b.cid == g_io[id].cpl.cid);
	b.cid = 0;
	CHECK(memcmp(&a, &b, sizeof(a)) == 0);
}

/* 123 (P4.10f, the P4.10c/d/e review's I4): RAW payloads on a controller that reports SGL support as the vfio-user
 * target does (sgls.supported = 1: SPDK_NVME_CTRLR_SGL_SUPPORTED, no dword alignment required, no MPTR SGL), each built
 * by tile and by stock itself (the oracle) and compared byte for byte (raw_vs_stock()). Stock builds a hardware SGL with
 * dword_aligned false, so payloads P4.10c refused now complete: a contiguous buffer not dword aligned and one of 4 MiB
 * (beyond 503 PRP entries) are one Data Block descriptor in SGL1; 512 B iovecs (merged when adjacent: one descriptor; 8
 * apart: a Last Segment of 8 in the index's list page); an empty middle element (skipped); a middle element not ending
 * on a page; one element of 4 MiB; 250 elements (the limit) and a bit bucket for a READ; metadata (MPTR its address, any
 * alignment). Refused by both (INVALID_FIELD dnr at a later poll): 251 elements ("Too many SGL entries"), a bit bucket in
 * a WRITE, a failing next_sge_fn. With disable_pcie_sgl_merge adjacent iovecs stay separate. payload_size 0 builds
 * nothing (psdt PRP, stock's default). Every built RAW reaches the SSD as written; every RAW completes once */
static void
case_raw_hw_sgl_vs_stock(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	struct gsgl s;
	uint64_t pos[24];
	uint32_t base, id, i, nb = 0, nr = 0;
	uint8_t *big, *far = (uint8_t *)(uintptr_t)0x7f0000000000ull;
	int r;

	setup(NULL, false);
	g_pc->ctrlr.flags |= SPDK_NVME_CTRLR_SGL_SUPPORTED;
	oracle_setup(false);
	qp = make_qpair(1, true);
	iq = IQ(qp);
	big = aligned_alloc(4096, 4u << 20);
	CHECK(big != NULL);
	base = g_cb_total;
	id = 12300;
#define VS(expr, want) do { pos[id - 12300] = iq->ring->d_written; r = (expr); CHECK(r == (want)); \
		if (r == 1) { nb++; } else if (r == 0) { nr++; } id++; } while (0)
	/* contiguous: not dword aligned (P4.10c: refused), 4 MiB (P4.10c: out of PRP entries) */
	VS(contig_vs_stock(qp, id, g_buf + 2, 4094, NULL, SPDK_NVME_OPC_READ), 1);
	VS(contig_vs_stock(qp, id, big, 4u << 20, NULL, SPDK_NVME_OPC_READ), 1);
	/* 16 adjacent 512 B iovecs: merged into one descriptor (SGL1 Data Block) */
	gsgl_set(&s, g_buf, 16, 512, 512);
	VS(gsgl_vs_stock(qp, id, &s, 8192, NULL, 0, SPDK_NVME_OPC_READ), 1);
	/* 8 iovecs of 512 B, 8 KiB apart (none page aligned at the end): a Last Segment of 8 */
	gsgl_set(&s, g_buf + 1024, 8, 512, 8192);
	VS(gsgl_vs_stock(qp, id, &s, 4096, NULL, 0, SPDK_NVME_OPC_READ), 1);
	/* an empty middle element (P4.10c: refused): skipped */
	gsgl_set(&s, g_buf, 3, 4096, 8192);
	s.sub = 1;
	s.sub_va = g_buf + 4096;
	s.sub_len = 0;
	VS(gsgl_vs_stock(qp, id, &s, 8192, NULL, 0, SPDK_NVME_OPC_READ), 1);
	/* a middle element that does not end on a page (P4.10c: refused) */
	gsgl_set(&s, g_buf, 3, 4096, 16384);
	s.sub = 1;
	s.sub_va = g_buf + 20480;
	s.sub_len = 2048;
	VS(gsgl_vs_stock(qp, id, &s, 10240, NULL, 0, SPDK_NVME_OPC_READ), 1);
	/* one element of 4 MiB (beyond 503 PRP entries) */
	gsgl_set(&s, big, 1, 4u << 20, 0);
	VS(gsgl_vs_stock(qp, id, &s, 4u << 20, NULL, 0, SPDK_NVME_OPC_READ), 1);
	/* 250 elements, none adjacent (addresses that are never dereferenced): the limit, a full segment */
	gsgl_set(&s, far, 250, 512, 1024);
	VS(gsgl_vs_stock(qp, id, &s, 250 * 512, NULL, 0, SPDK_NVME_OPC_READ), 1);
	/* 251: "Too many SGL entries", refused by both */
	gsgl_set(&s, far, 251, 512, 1024);
	VS(gsgl_vs_stock(qp, id, &s, 251 * 512, NULL, 0, SPDK_NVME_OPC_READ), 0);
	/* a bit bucket in a READ (a descriptor of its own), and in a WRITE (refused: only READ) */
	gsgl_set(&s, g_buf, 3, 4096, 4096);
	s.sub = 1;
	s.sub_va = (uint8_t *)(uintptr_t)UINT64_MAX;
	s.sub_len = 4096;
	VS(gsgl_vs_stock(qp, id, &s, 12288, NULL, 0, SPDK_NVME_OPC_READ), 1);
	VS(gsgl_vs_stock(qp, id, &s, 12288, NULL, 0, SPDK_NVME_OPC_WRITE), 0);
	/* next_sge_fn fails at element 1 */
	gsgl_set(&s, g_buf, 3, 4096, 4096);
	s.fail_at = 1;
	VS(gsgl_vs_stock(qp, id, &s, 12288, NULL, 0, SPDK_NVME_OPC_READ), 0);
	/* metadata: an SGL with md 8 B in (MPTR = md + 8), and a contiguous payload with an md buffer not dword aligned */
	gsgl_set(&s, g_buf, 2, 4096, 8192);
	VS(gsgl_vs_stock(qp, id, &s, 8192, g_mdbuf, 8, SPDK_NVME_OPC_READ), 1);
	VS(contig_vs_stock(qp, id, g_buf, 4096, g_mdbuf + 2, SPDK_NVME_OPC_WRITE), 1);
	/* a child request 4 KiB into an SGL of 512 B iovecs (payload_offset) */
	gsgl_set(&s, g_buf, 16, 512, 512);
	{
		struct gsgl s2 = s;

		pos[id - 12300] = iq->ring->d_written;
		r = raw_vs_stock(qp, id, NVME_PAYLOAD_SGL(gsgl_reset, gsgl_next, &s, NULL),
				 NVME_PAYLOAD_SGL(gsgl_reset, gsgl_next, &s2, NULL), 4096, 0, 0, 4096, SPDK_NVME_OPC_READ);
		CHECK(r == 1 && s.resets == 1 && s2.resets == 1);
		nb++;
		id++;
	}
	CHECK(id - 12300 == 15 && nb == 12 && nr == 3);
	CHECK(qp->queue_depth == 15 && g_cb_total == base);
	pump(qp, base + 15);
	for (i = 12300; i < id; i++) {
		CHECK(g_io[i].ncb == 1);
	}
	CHECK(mt_mstat(1, "rec_inval") == 3 && mt_mstat(1, "raw_fetched") == 12);
	for (i = 12300; i < id; i++) {
		struct spdk_nvme_cmd c;

		if (i == 12308 || i == 12310 || i == 12311) {
			CHECK(g_io[i].cpl.status.sc == SPDK_NVME_SC_INVALID_FIELD && g_io[i].cpl.status.dnr == 1 &&
			      mt_seen(i)->n == 0);
			continue;
		}
		CHECK(!spdk_nvme_cpl_is_error(&g_io[i].cpl));
		raw_seen_as_written(qp, i, pos[i - 12300]);
		raw_written(iq, pos[i - 12300], i, &c);
		CHECK(c.psdt == SPDK_NVME_PSDT_SGL_MPTR_CONTIG);	/* hardware SGL, every one */
	}
	{
		struct spdk_nvme_cmd c;

		raw_written(iq, pos[0], 12300, &c);	/* the unaligned contiguous buffer: one Data Block in SGL1 */
		CHECK(c.dptr.sgl1.unkeyed.type == SPDK_NVME_SGL_TYPE_DATA_BLOCK && c.dptr.sgl1.address == (uintptr_t)g_buf + 2 &&
		      c.dptr.sgl1.unkeyed.length == 4094);
		raw_written(iq, pos[1], 12301, &c);
		CHECK(c.dptr.sgl1.unkeyed.type == SPDK_NVME_SGL_TYPE_DATA_BLOCK && c.dptr.sgl1.unkeyed.length == (4u << 20));
		raw_written(iq, pos[2], 12302, &c);	/* merged */
		CHECK(c.dptr.sgl1.unkeyed.type == SPDK_NVME_SGL_TYPE_DATA_BLOCK && c.dptr.sgl1.unkeyed.length == 8192);
		raw_written(iq, pos[3], 12303, &c);
		CHECK(c.dptr.sgl1.unkeyed.type == SPDK_NVME_SGL_TYPE_LAST_SEGMENT && c.dptr.sgl1.unkeyed.length == 8 * 16);
		raw_written(iq, pos[7], 12307, &c);
		CHECK(c.dptr.sgl1.unkeyed.type == SPDK_NVME_SGL_TYPE_LAST_SEGMENT && c.dptr.sgl1.unkeyed.length == 250 * 16);
		raw_written(iq, pos[12], 12312, &c);
		CHECK(c.mptr == (uintptr_t)g_mdbuf + 8 && c.psdt == SPDK_NVME_PSDT_SGL_MPTR_CONTIG);
	}
	/* the same messages as stock (tile's qid 1, the oracle's qid 64) */
	CHECK(stderr_lines("qid:1,", "Too many SGL entries", NULL) == 1 && stderr_lines("qid:64,", "Too many SGL entries", NULL) == 1);
	CHECK(stderr_lines("qid:1,", "Only READ command can be supported", NULL) == 1 &&
	      stderr_lines("qid:64,", "Only READ command can be supported", NULL) == 1);
	check_idle(qp);
	/* payload_size 0: psdt PRP (stock's default), dptr as given */
	{
		struct nvme_payload p = NVME_PAYLOAD_CONTIG(NULL, NULL);
		struct nvme_request *rq = nvme_allocate_request(qp, &p, 0, 0, io_cb, &g_io[id]);
		struct nvme_request *oq = nvme_allocate_request(g_oq, &p, 0, 0, oracle_cb, NULL);
		struct spdk_nvme_cmd a, b;
		uint16_t ot = nvme_pcie_qpair(g_oq)->sq_tail;
		uint64_t w = iq->ring->d_written;

		CHECK(rq != NULL && oq != NULL);
		rq->cmd.opc = oq->cmd.opc = 0xC0;
		rq->cmd.nsid = oq->cmd.nsid = 1;
		rq->cmd.cdw10 = oq->cmd.cdw10 = id;
		rq->cmd.psdt = oq->cmd.psdt = SPDK_NVME_PSDT_SGL_MPTR_SGL;
		rq->cmd.dptr.prp.prp1 = oq->cmd.dptr.prp.prp1 = 0x5000;
		CHECK(nvme_pcie_qpair_submit_request(g_oq, oq) == 0);
		memset(&g_io[id], 0, sizeof(g_io[id]));
		g_io[id].req = rq;
		g_io[id].qp = qp;
		g_io[id].submitted = 1;
		CHECK(g_ops.qpair_submit_request(qp, rq) == 0);
		g_out[qp->id]++;
		raw_written(iq, w, id, &a);
		b = nvme_pcie_qpair(g_oq)->cmd[ot];
		b.cid = 0;
		CHECK(memcmp(&a, &b, sizeof(a)) == 0 && a.psdt == SPDK_NVME_PSDT_PRP && a.dptr.prp.prp1 == 0x5000);
		pump(qp, base + 16);
		CHECK(g_io[id].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[id].cpl));
		id++;
	}
	/* disable_pcie_sgl_merge (the qpair's option, white box on both): adjacent iovecs stay separate */
	nvme_pcie_qpair(qp)->flags.disable_pcie_sgl_merge = 1;
	nvme_pcie_qpair(g_oq)->flags.disable_pcie_sgl_merge = 1;
	gsgl_set(&s, g_buf, 16, 512, 512);
	pos[0] = iq->ring->d_written;
	CHECK(gsgl_vs_stock(qp, id, &s, 8192, NULL, 0, SPDK_NVME_OPC_READ) == 1);
	{
		struct spdk_nvme_cmd c;

		raw_written(iq, pos[0], id, &c);
		CHECK(c.dptr.sgl1.unkeyed.type == SPDK_NVME_SGL_TYPE_LAST_SEGMENT && c.dptr.sgl1.unkeyed.length == 16 * 16);
	}
	pump(qp, base + 17);
	CHECK(g_io[id].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[id].cpl));
#undef VS
	finish_refused(qp, 1, 3);
	free(big);
}

/* 124 (P4.10f, I4, the other controllers): (a) an SGL controller that requires dword alignment and supports MPTR SGL
 * (sgls.supported = 2, metadata_address): stock checks alignment there and puts the metadata in an SGL descriptor at the
 * list page's tail (MPTR = the page + its offset, psdt SGL_MPTR_SGL); a buffer not dword aligned is refused by both.
 * (b) No SGL support (the PRP path): an empty middle element is skipped as stock skips it (P4.10c refused it), 504
 * pages build and 505 are refused ("out of PRP entries"), a later element not page aligned and a buffer not dword
 * aligned are refused. (c) NVME_QUIRK_NO_SGL_FOR_DSM: a DSM RAW takes the PRP path on an SGL controller. (d) In an
 * NDEBUG build, a middle element not ending on a page on the PRP path builds what stock's release build builds (stock
 * only asserts it; the asserts-on builds skip (d), where both would abort) */
static void
case_raw_sgl_flags_vs_stock(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	struct gsgl s;
	uint32_t base, id = 12400, nr = 0, nb = 0;
	uint8_t *big;
	uint64_t w;
	int r;

	setup(NULL, false);
	g_pc->ctrlr.flags |= SPDK_NVME_CTRLR_SGL_SUPPORTED | SPDK_NVME_CTRLR_SGL_REQUIRES_DWORD_ALIGNMENT |
			     SPDK_NVME_CTRLR_MPTR_SGL_SUPPORTED;
	oracle_setup(false);
	qp = make_qpair(1, true);
	iq = IQ(qp);
	big = aligned_alloc(4096, 506u * 4096u);
	CHECK(big != NULL);
	base = g_cb_total;
#define VS(expr, want) do { r = (expr); CHECK(r == (want)); if (r == 1) { nb++; } else if (r == 0) { nr++; } id++; } while (0)
	/* (a) */
	gsgl_set(&s, g_buf, 2, 4096, 8192);
	w = iq->ring->d_written;
	VS(gsgl_vs_stock(qp, id, &s, 8192, g_mdbuf, 16, SPDK_NVME_OPC_READ), 1);
	{
		struct spdk_nvme_cmd c;
		struct nvme_pcie_qpair *pq = nvme_pcie_qpair(qp);
		uint16_t idx = g_io[id - 1].req->cmd.cid;

		raw_written(iq, w, id - 1, &c);
		CHECK(c.psdt == SPDK_NVME_PSDT_SGL_MPTR_SGL &&
		      c.mptr == pq->tr[idx].prp_sgl_bus_addr + offsetof(struct nvme_tracker_list_page, meta_sgl));
		CHECK(pq->tr[idx].list_page->meta_sgl.address == (uintptr_t)g_mdbuf + 16 &&
		      pq->tr[idx].list_page->meta_sgl.unkeyed.length == 8);
	}
	VS(contig_vs_stock(qp, id, g_buf + 2, 4094, NULL, SPDK_NVME_OPC_READ), 0);	/* dword alignment required */
	gsgl_set(&s, g_buf + 4, 2, 4092, 8192);
	s.sub = 0;
	s.sub_va = g_buf + 2;
	s.sub_len = 4094;
	VS(gsgl_vs_stock(qp, id, &s, 8186, NULL, 0, SPDK_NVME_OPC_READ), 0);
#ifdef NDEBUG
	VS(contig_vs_stock(qp, id, g_buf, 4096, g_mdbuf + 2, SPDK_NVME_OPC_READ), 0);	/* md not dword aligned */
#else
	/* md not dword aligned: stock's asserts-on build aborts here (build_metadata() returns -EINVAL and the submit
	 * asserts -EFAULT, nvme_pcie_common.c:3821-3823); its release build (the lean builds: NDEBUG) refuses it, as tile */
	w = iq->ring->d_written;
	CHECK(submit_pl(qp, id, NVME_PAYLOAD_CONTIG(g_buf, g_mdbuf + 2), 4096, 8, 0, 0, SPDK_NVME_OPC_READ) == 0);
	refused_raw(qp, id, w);
	nr++;
	id++;
#endif
	/* (c) the DSM quirk: PRP on this SGL controller */
	g_pc->ctrlr.quirks |= NVME_QUIRK_NO_SGL_FOR_DSM;
	gsgl_set(&s, g_buf, 1, 4096, 0);
	w = iq->ring->d_written;
	VS(gsgl_vs_stock(qp, id, &s, 4096, NULL, 0, SPDK_NVME_OPC_DATASET_MANAGEMENT), 1);
	{
		struct spdk_nvme_cmd c;

		raw_written(iq, w, id - 1, &c);
		CHECK(c.psdt == SPDK_NVME_PSDT_PRP && c.dptr.prp.prp1 == (uintptr_t)g_buf);
	}
	g_pc->ctrlr.quirks &= ~NVME_QUIRK_NO_SGL_FOR_DSM;
	/* (b) no SGL support: the PRP path */
	g_pc->ctrlr.flags &= ~(SPDK_NVME_CTRLR_SGL_SUPPORTED | SPDK_NVME_CTRLR_SGL_REQUIRES_DWORD_ALIGNMENT |
			       SPDK_NVME_CTRLR_MPTR_SGL_SUPPORTED);
	gsgl_set(&s, g_buf, 3, 4096, 8192);
	s.sub = 1;
	s.sub_va = g_buf + 4096;
	s.sub_len = 0;
	VS(gsgl_vs_stock(qp, id, &s, 8192, NULL, 0, SPDK_NVME_OPC_READ), 1);	/* the empty element skipped */
	VS(contig_vs_stock(qp, id, big, 504u * 4096u, NULL, SPDK_NVME_OPC_READ), 1);
	VS(contig_vs_stock(qp, id, big, 505u * 4096u, NULL, SPDK_NVME_OPC_READ), 0);
	gsgl_set(&s, g_buf, 3, 4096, 8192);
	s.sub = 1;
	s.sub_va = g_buf + 8192 + 512;
	s.sub_len = 3584;
	VS(gsgl_vs_stock(qp, id, &s, 11776, NULL, 0, SPDK_NVME_OPC_READ), 0);	/* PRP 1 not page aligned */
	VS(contig_vs_stock(qp, id, g_buf + 2, 4094, NULL, SPDK_NVME_OPC_READ), 0);	/* not dword aligned */
	gsgl_set(&s, g_buf, 2, 4096, 8192);
	VS(gsgl_vs_stock(qp, id, &s, 8192, g_mdbuf, 8, SPDK_NVME_OPC_READ), 1);	/* MPTR = md + 8, PRP */
#ifdef NDEBUG
	/* (d) */
	gsgl_set(&s, g_buf, 3, 4096, 16384);
	s.sub = 1;
	s.sub_va = g_buf + 20480;
	s.sub_len = 2048;
	VS(gsgl_vs_stock(qp, id, &s, 10240, NULL, 0, SPDK_NVME_OPC_READ), 1);
#endif
#undef VS
	CHECK(stderr_lines("qid:1,", "out of PRP entries", NULL) == 1 && stderr_lines("qid:64,", "out of PRP entries", NULL) == 1);
	CHECK(stderr_lines("qid:1,", "PRP 1 not page aligned", NULL) == 1 &&
	      stderr_lines("qid:64,", "PRP 1 not page aligned", NULL) == 1);
	pump(qp, base + (id - 12400));
	CHECK(mt_mstat(1, "rec_inval") == nr && mt_mstat(1, "raw_fetched") == nb);
	finish_refused(qp, 1, nr);
	free(big);
}

/* ------------------------------------------------------------------ P4.11: the S2 ablation (126-133) */

/* a case's start with SPDK_IAU_S2=1 (plan D15): the model target in mode 0 (no IAU; plain SQs on the host's own doorbells,
 * g_db) */
static void
setup_s2(void)
{
	unsetenv("SPDK_IAU_TILE");
	setenv("SPDK_IAU_S2", "1", 1);
	setup_ctrlr();
	mt_mode0(true);
	mt_ctl_doorbells(0, g_db);
	setup_ops();
	CHECK(g_nvme_iau_cfg.s2 == 1 && g_nvme_iau_cfg.tile == 0);
	CHECK(g_ops.qpair_process_completions != g_stock_ops.qpair_process_completions);
	g_admin_hook = NULL;	/* hook_admin() checks tile registrations */
	g_abt_qp = NULL;	/* abt_cb() reads a tile qpair's ring */
	g_allocs_base = g_md_live_allocs;
}

static struct nvme_iau_s2_qpair *
S2(struct spdk_nvme_qpair *qp)
{
	CHECK(qp->iau_kind == NVME_IAU_KIND_S2);
	return nvme_iau_s2_qp(qp);
}

/* an S2 IO qpair, connected and ENABLED */
static struct spdk_nvme_qpair *
s2_qpair(uint16_t qid, uint32_t qsize, bool delay)
{
	struct spdk_nvme_qpair *qp = hcreate(qid, qsize, NREQ, delay);

	CHECK(qp != NULL && qp->iau_kind == NVME_IAU_KIND_S2);
	CHECK(hconnect(qp) == 0);
	henable(qp);
	CHECK(nvme_qpair_get_state(qp) == NVME_QPAIR_ENABLED);
	return qp;
}

/* step + generic polls of qp until n callbacks in total (a retried CQE is consumed without a callback, so the poll's
 * return is not compared with the callbacks, as host_poll() does for tile) */
static void
s2_pump(struct spdk_nvme_qpair *qp, uint32_t n)
{
	uint32_t i;

	for (i = 0; g_fcb_total + g_cb_total < n; i++) {
		CHECK(i < 2000000);
		step();
		CHECK(spdk_nvme_qpair_process_completions(qp, 0) >= 0);
	}
}

/* the fast cid of the cookie whose cb_arg is arg (a busy one) */
static uint16_t
s2_cid_of(struct spdk_nvme_qpair *qp, void *arg)
{
	struct nvme_iau_s2_qpair *s = S2(qp);
	uint32_t cid, i;
	bool fr;

	for (cid = 0; cid < s->fast_cids; cid++) {
		for (i = 0, fr = false; i < s->cid_top && !fr; i++) {
			fr = s->cid_stack[i] == cid;
		}
		if (!fr && s->hot[cid].cb_arg == (uint64_t)(uintptr_t)arg) {
			return (uint16_t)cid;
		}
	}
	CHECK(0);
	return 0;
}

static bool
abrq(const struct spdk_nvme_cpl *c)
{
	return c->status.sct == SPDK_NVME_SCT_GENERIC && c->status.sc == SPDK_NVME_SC_ABORTED_BY_REQUEST;
}

/* P4.11b (the P4.11 review's I1): the free fast cids are on the stack once each, and exactly they carry the idle sentinel
 * in their hot cb_fn (NVME_IAU_S2_IDLE); a busy cid carries its cookie's cb_fn */
static void
s2_idle_check(struct spdk_nvme_qpair *qp)
{
	struct nvme_iau_s2_qpair *s = S2(qp);
	static uint8_t on[UINT16_MAX + 1];
	uint32_t i;

	CHECK(s->cid_top <= s->fast_cids);
	memset(on, 0, sizeof(on));
	for (i = 0; i < s->cid_top; i++) {
		CHECK(s->cid_stack[i] < s->fast_cids && on[s->cid_stack[i]] == 0);
		on[s->cid_stack[i]] = 1;
	}
	for (i = 0; i < s->fast_cids; i++) {
		CHECK((s->hot[i].cb_fn == NVME_IAU_S2_IDLE) == (on[i] == 1));
	}
}

/* the end of an S2 qpair: idle (every fast cid free, no tracker out, no mark, nothing owed), deleted (Delete I/O SQ and CQ),
 * its IAU_S2_STATS line ending nothing (no stray: P4.11b) */
static void
s2_finish(struct spdk_nvme_qpair *qp)
{
	struct nvme_iau_s2_qpair *s = S2(qp);
	uint16_t qid = qp->id;
	char want[64];

	CHECK(qp->queue_depth == 0 && qp->num_outstanding_reqs == 0 && s->cid_top == s->fast_cids && s->special == 0);
	CHECK(TAILQ_EMPTY(&nvme_pcie_qpair(qp)->outstanding_tr) && s->owed == 0 && TAILQ_EMPTY(&s->abort_done));
	s2_idle_check(qp);
	hfree(qp);
	CHECK(!mt_sq_exists(qid) && !mt_cq_exists(qid));
	snprintf(want, sizeof(want), "IAU_S2_STATS qid=%u ", qid);
	CHECK(stderr_lines(want, " stray=0 ended=0 lost=0 special=0", NULL) >= 1);
}

/* the SQE the model SSD saw for id equals the one stock builds for the same command (the oracle qpair's
 * nvme_pcie_qpair_submit_request(), its PRP path), the cid and a list's bus address aside; a list page equal too */
static void
s2_sqe_vs_stock(struct spdk_nvme_qpair *qp, uint32_t id, uint8_t opc, uint32_t n, uint32_t flags, void *buf)
{
	struct nvme_pcie_qpair *opq = nvme_pcie_qpair(g_oq), *pq = nvme_pcie_qpair(qp);
	struct nvme_payload p = NVME_PAYLOAD_CONTIG(buf, NULL);
	struct nvme_request *req = nvme_allocate_request(g_oq, &p, n * 512, 0, oracle_cb, NULL);
	struct spdk_nvme_cmd ss, vs;
	struct nvme_tracker *otr;
	uint16_t ot = opq->sq_tail;

	CHECK(req != NULL);
	req->cmd.opc = opc;
	req->cmd.nsid = 1;
	req->cmd.cdw10 = id;
	req->cmd.cdw12 = (n - 1) | flags;
	otr = TAILQ_FIRST(&opq->free_tr);
	CHECK(otr != NULL);
	memset(otr->list_page, 0, sizeof(struct nvme_tracker_list_page));
	CHECK(nvme_pcie_qpair_submit_request(g_oq, req) == 0 && opq->sq_tail != ot);
	ss = opq->cmd[ot];
	vs = seen_sqe(id, 0);
	CHECK(vs.cid < S2(qp)->fast_cids && ss.psdt == SPDK_NVME_PSDT_PRP);
	if (ss.dptr.prp.prp2 == otr->prp_sgl_bus_addr) {
		CHECK(vs.dptr.prp.prp2 == pq->tr[vs.cid].prp_sgl_bus_addr);
		CHECK(memcmp(otr->list_page, pq->tr[vs.cid].list_page, 8 * 32) == 0);
		ss.dptr.prp.prp2 = vs.dptr.prp.prp2;
	}
	ss.cid = vs.cid;
	CHECK(memcmp(&ss, &vs, sizeof(vs)) == 0);
}

/* an S2 request-free submit that must decline: nothing written (SQ tail, cids, credit, outstanding count, stats), the
 * stock body (the contig stub) called once with the twelve arguments, counted in declined */
static void
s2_declines(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qp, void *buf, void *md, uint64_t lba, uint32_t n,
	    uint32_t flags)
{
	struct nvme_iau_s2_qpair *s = S2(qp);
	struct nvme_pcie_qpair *pq = nvme_pcie_qpair(qp);
	uint64_t dec = s->st.declined, sub = s->st.sub_fast;
	uint32_t calls = g_contig_calls, qd = qp->queue_depth, nor = qp->num_outstanding_reqs;
	uint16_t tail = pq->sq_tail, top = s->cid_top;

	CHECK(nvme_iau_fast_rw(ns, qp, buf, md, lba, n, fio_cb, &g_fio[0], SPDK_NVME_OPC_WRITE, flags, 0x5a5a, 0xa5a5) ==
	      NVME_IAU_DECLINE);
	CHECK(s->st.declined == dec + 1 && s->st.sub_fast == sub && g_contig_calls == calls + 1);
	CHECK(pq->sq_tail == tail && s->cid_top == top && qp->queue_depth == qd && qp->num_outstanding_reqs == nor);
	CHECK(g_contig.ns == ns && g_contig.qpair == qp && g_contig.buffer == buf && g_contig.metadata == md);
	CHECK(g_contig.lba == lba && g_contig.lba_count == n && g_contig.cb_fn == fio_cb && g_contig.cb_arg == &g_fio[0]);
	CHECK(g_contig.opc == SPDK_NVME_OPC_WRITE && g_contig.io_flags == flags && g_contig.apptag_mask == 0x5a5a &&
	      g_contig.apptag == 0xa5a5);
}

/* 126 (plan 57, D15): S2 init. The configuration (S2 alone on Mode 0: not with tile, host Mode E, the engine, the 48 B
 * stride, RCONS, group rings or SPDK_IAU_FAST, tile knobs); the table (stock's with S2's qpair and poll-group ops, the
 * group's connect / disconnect / stats stock); IAU_S2_OPS once. A qpair's cid split: fast_cids F = num_trackers - 16,
 * free_tr holds only the 16 tracker cids (>= F), the hot cookie array of 16 B entries (64 B aligned) and the 32 B cold
 * entries, the first pops 0, 1, 2; IAU_S2_QPAIR at connect (fast=1). A request-free read: no request (free_req
 * unchanged), num_outstanding_reqs and queue_depth +1 then 0, the SSD sees stock's SQE for the command (the oracle; 1, 2,
 * 3 and 33 pages: PRP2 0, the next page, the list in the cid's tracker list page), one callback with the CQE (cid < F,
 * sqid = qid, the SSD's cdw0), the CQ-head doorbell written, the SQ doorbell at the poll with delay_cmd_submit and at the
 * submit without it. A queue of 16 trackers or fewer has no fast cids (fast=0, everything declines); a namespace with
 * metadata gets no fast path; refusals at create (not vfio-user, shadow doorbells); the iterate op walks the trackers'
 * requests only; IAU_S2_STATS at the delete. Every disqualifier (tile's D14) declines with nothing written and the twelve
 * arguments forwarded: a metadata buffer, io_flags outside {FUA, LR}, lba_count 0 and above fast_nlb, an unaligned
 * buffer, a foreign namespace, a stripe crossed (an IO ending at the stripe is taken), not ENABLED, a transport failure,
 * a failed controller, queued_req / err_cmd_head / err_req_head not empty; a NULL cb_fn completes with no call; a
 * disconnected qpair takes no request-free IO (iau_fast 0, re-latched at the next connect) */
static int
s2_iter(struct nvme_request *req, void *arg)
{
	(*(uint32_t *)arg)++;
	return 0;
}

static void
case_s2_init(void)
{
	struct spdk_nvme_qpair *qp, *small, *q3, *q4;
	struct nvme_pcie_qpair *pq;
	struct nvme_iau_s2_qpair *s;
	struct nvme_tracker *tr;
	uint32_t n, i, nfree, it = 0, mmio;
	char want[192];

	/* the configuration */
	CHECK(cfg_rc("SPDK_IAU_S2", "1", NULL, NULL) == 0 && g_nvme_iau_cfg.s2 == 1 && g_nvme_iau_cfg.tile == 0);
	CHECK(cfg_rc("SPDK_IAU_S2", "1", "SPDK_IAU_TILE", "1") == 1);
	CHECK(cfg_rc("SPDK_IAU_S2", "1", "SPDK_UNCORE_MODE_E", "1") == 1);
	CHECK(cfg_rc("SPDK_IAU_S2", "1", "SPDK_IAU_DESC_STRIDE", "48") == 1);
	CHECK(cfg_rc("SPDK_IAU_S2", "1", "SPDK_IAU_GROUP", "1") == 1);
	CHECK(cfg_rc("SPDK_IAU_S2", "1", "SPDK_IAU_FAST", "1") == 1);
	CHECK(cfg_rc("SPDK_IAU_S2", "1", "SPDK_IAU_RCONS", "1") == 1);
	unsetenv("SPDK_IAU_RCONS");
	CHECK(cfg_rc("SPDK_IAU_S2", "1", "SPDK_IAU_ENGINE", "1") == 1);
	unsetenv("SPDK_IAU_ENGINE");
	CHECK(cfg_rc("SPDK_IAU_S2", "1", "SPDK_IAU_DB_BATCH", "8") == 1);
	CHECK(cfg_rc("SPDK_IAU_S2", "1", "SPDK_IAU_DB_BATCH", "0") == 0 && g_nvme_iau_cfg.db_batch == 0);
	setup_s2();
	CHECK(stderr_lines("IAU_S2_OPS s2=1 tracker_cids=16 pg=1", NULL) == 1 && stderr_lines("IAU_TILE_OPS", NULL) == 0);
	/* the table: S2's qpair ops and poll-group ops over stock's */
	CHECK(g_ops.ctrlr_create_io_qpair != g_stock_ops.ctrlr_create_io_qpair);
	CHECK(g_ops.ctrlr_delete_io_qpair != g_stock_ops.ctrlr_delete_io_qpair);
	CHECK(g_ops.ctrlr_connect_qpair != g_stock_ops.ctrlr_connect_qpair);
	CHECK(g_ops.ctrlr_disconnect_qpair != g_stock_ops.ctrlr_disconnect_qpair);
	CHECK(g_ops.qpair_abort_reqs != g_stock_ops.qpair_abort_reqs && g_ops.qpair_iterate_requests != NULL);
	CHECK(g_ops.qpair_submit_request != g_stock_ops.qpair_submit_request);
	CHECK(g_ops.poll_group_create != g_stock_ops.poll_group_create && g_ops.poll_group_add != g_stock_ops.poll_group_add);
	CHECK(g_ops.poll_group_remove != g_stock_ops.poll_group_remove);
	CHECK(g_ops.poll_group_process_completions != g_stock_ops.poll_group_process_completions);
	CHECK(g_ops.poll_group_destroy != g_stock_ops.poll_group_destroy);
	CHECK(g_ops.poll_group_connect_qpair == g_stock_ops.poll_group_connect_qpair);
	CHECK(g_ops.poll_group_disconnect_qpair == g_stock_ops.poll_group_disconnect_qpair);
	CHECK(g_ops.qpair_reset == g_stock_ops.qpair_reset);
	oracle_setup(false);
	/* the cid split */
	qp = hcreate(1, QS, NREQ, true);
	CHECK(qp != NULL && qp->iau_kind == NVME_IAU_KIND_S2 && qp->iau_fast == 0);
	s = S2(qp);
	pq = nvme_pcie_qpair(qp);
	CHECK(s->fast_cids == NTR - NVME_IAU_S2_TRACKER_CIDS && s->cid_top == s->fast_cids && s->nsid == 1 && s->lba_shift == 9);
	CHECK(sizeof(struct nvme_iau_s2_hot) == 16 && sizeof(struct nvme_iau_s2_cold) == 32);
	CHECK(((uintptr_t)s->hot & 63) == 0 && ((uintptr_t)s->cold & 63) == 0);
	n = 0;
	TAILQ_FOREACH(tr, &pq->free_tr, tq_list) {
		CHECK(tr->cid >= s->fast_cids && tr->cid < NTR);
		n++;
	}
	CHECK(n == NVME_IAU_S2_TRACKER_CIDS);
	for (i = 0; i < 3; i++) {
		CHECK(s->cid_stack[s->cid_top - 1 - i] == i);	/* the first pops: 0, 1, 2 */
	}
	CHECK(hconnect(qp) == 0);
	henable(qp);
	snprintf(want, sizeof(want), "IAU_S2_QPAIR qid=1 fast_cids=%u trackers=16 nsid=1 fast=1 fast_nlb=256 tmo_us=0 pg=-1",
		 NTR - NVME_IAU_S2_TRACKER_CIDS);
	CHECK(stderr_lines(want, NULL) == 1 && qp->iau_fast == 1 && s->fast_nlb == 256 && s->stripe == 0);
	CHECK(mt_sq_exists(1) && mt_cq_exists(1) && !mt_bound(1));
	/* one request-free read: no request, the stock SQE, one callback */
	nfree = count_free(qp);
	mmio = pq->stat->sq_mmio_doorbell_updates;
	CHECK(fread4k(qp, 12600) == 0);
	CHECK(count_free(qp) == nfree && qp->num_outstanding_reqs == 1 && qp->queue_depth == 1 && s->cid_top == s->fast_cids - 1);
	CHECK(s->st.sub_fast == 1 && s->st.sub_tr == 0 && s->st.declined == 0 && pq->stat->submitted_requests == 1);
	CHECK(s->hot[0].cb_fn == (uintptr_t)fio_cb && s->hot[0].cb_arg == (uintptr_t)&g_fio[12600]);
	CHECK(s->cold[0].slba == 12600 && s->cold[0].buf == (uintptr_t)g_buf && s->cold[0].nlb_flags == 7);
	CHECK(s->cold[0].opc == SPDK_NVME_OPC_READ && s->cold[0].state == NVME_IAU_S2_BUSY && s->cold[0].retries == 0);
	CHECK(pq->sq_tail == 1 && g_db[2] == 0 && pq->stat->sq_mmio_doorbell_updates == mmio);	/* delay_cmd_submit */
	s2_pump(qp, 1);
	CHECK(g_db[2] == 1 && g_db[3] == 1);	/* the SQ doorbell at the poll, the CQ head after the CQE */
	CHECK(g_fio[12600].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[12600].cpl) && g_fio[12600].cpl.cid == 0);
	CHECK(g_fio[12600].cpl.sqid == 1 && g_fio[12600].cpl.cdw0 == mt_cdw0(0) && g_fio[12600].icc_cb == 1);
	CHECK(g_fio[12600].qd_cb == 0 && g_fio[12600].nor_cb == 0 && qp->num_outstanding_reqs == 0 && count_free(qp) == nfree);
	s2_sqe_vs_stock(qp, 12600, SPDK_NVME_OPC_READ, 8, 0, g_buf);
	/* 2, 3 and 33 pages (PRP2: the next page; the list), FUA / LR, a WRITE */
	CHECK(fio_sub(qp, 12601, 8, SPDK_NVME_OPC_WRITE, SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS, g_buf + 2048) == 0);
	CHECK(fio_sub(qp, 12602, 16, SPDK_NVME_OPC_READ, SPDK_NVME_IO_FLAGS_LIMITED_RETRY, g_buf + 512) == 0);
	CHECK(fio_sub(qp, 12603, 256, SPDK_NVME_OPC_READ, SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS |
		      SPDK_NVME_IO_FLAGS_LIMITED_RETRY, g_buf + 512) == 0);
	s2_pump(qp, 4);
	s2_sqe_vs_stock(qp, 12601, SPDK_NVME_OPC_WRITE, 8, SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS, g_buf + 2048);
	s2_sqe_vs_stock(qp, 12602, SPDK_NVME_OPC_READ, 16, SPDK_NVME_IO_FLAGS_LIMITED_RETRY, g_buf + 512);
	s2_sqe_vs_stock(qp, 12603, SPDK_NVME_OPC_READ, 256, SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS |
			SPDK_NVME_IO_FLAGS_LIMITED_RETRY, g_buf + 512);
	CHECK(seen_sqe(12601, 0).dptr.prp.prp2 == (uintptr_t)g_buf + 4096);
	CHECK(seen_sqe(12603, 0).dptr.prp.prp2 == pq->tr[seen_sqe(12603, 0).cid].prp_sgl_bus_addr);
	for (i = 12601; i <= 12603; i++) {
		CHECK(g_fio[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[i].cpl));
	}
	/* every disqualifier declines */
	{
		struct spdk_nvme_ns ns2 = g_ns;
		struct nvme_error_cmd ec;
		struct nvme_payload pl = NVME_PAYLOAD_CONTIG(g_buf, NULL);
		struct nvme_request *rq;

		s2_declines(&g_ns, qp, g_buf, g_mdbuf, 1, 8, 0);
		s2_declines(&g_ns, qp, g_buf, NULL, 1, 8, SPDK_NVME_IO_FLAGS_PRACT);
		s2_declines(&g_ns, qp, g_buf, NULL, 1, 8, SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS | (1u << 20));
		s2_declines(&g_ns, qp, g_buf, NULL, 1, 0, 0);
		s2_declines(&g_ns, qp, g_buf, NULL, 1, 257, 0);
		s2_declines(&g_ns, qp, g_buf + 2, NULL, 1, 8, 0);
		ns2.id = 2;
		s2_declines(&ns2, qp, g_buf, NULL, 1, 8, 0);
		s->stripe = 16;	/* white box: a namespace with driver-assisted striping */
		s2_declines(&g_ns, qp, g_buf, NULL, 15, 2, 0);
		CHECK(fio_sub_ns(&g_ns, qp, 12610, 16, 16, SPDK_NVME_OPC_READ, 0, g_buf, fio_cb) == 0);	/* ends at the stripe */
		s->stripe = 0;
		nvme_qpair_set_state(qp, NVME_QPAIR_CONNECTED);
		s2_declines(&g_ns, qp, g_buf, NULL, 1, 8, 0);
		nvme_qpair_set_state(qp, NVME_QPAIR_ENABLED);
		qp->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
		s2_declines(&g_ns, qp, g_buf, NULL, 1, 8, 0);
		qp->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_NONE;
		g_pc->ctrlr.is_failed = true;
		s2_declines(&g_ns, qp, g_buf, NULL, 1, 8, 0);
		g_pc->ctrlr.is_failed = false;
		rq = nvme_allocate_request(qp, &pl, 4096, 0, fio_cb, NULL);
		CHECK(rq != NULL);
		STAILQ_INSERT_TAIL(&qp->queued_req, rq, stailq);
		s2_declines(&g_ns, qp, g_buf, NULL, 1, 8, 0);
		STAILQ_REMOVE_HEAD(&qp->queued_req, stailq);
		STAILQ_INSERT_TAIL(&qp->err_req_head, rq, stailq);
		s2_declines(&g_ns, qp, g_buf, NULL, 1, 8, 0);
		STAILQ_REMOVE_HEAD(&qp->err_req_head, stailq);
		nvme_free_request(rq);
		memset(&ec, 0, sizeof(ec));
		TAILQ_INSERT_TAIL(&qp->err_cmd_head, &ec, link);
		s2_declines(&g_ns, qp, g_buf, NULL, 1, 8, 0);
		TAILQ_REMOVE(&qp->err_cmd_head, &ec, link);
		CHECK(s->st.declined == 14);
		/* the boundaries taken: FUA | LR, 256 blocks */
		CHECK(fio_sub(qp, 12611, 256, SPDK_NVME_OPC_WRITE, SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS |
			      SPDK_NVME_IO_FLAGS_LIMITED_RETRY, g_buf) == 0);
		s2_pump(qp, 6);
		CHECK(g_fio[12610].ncb == 1 && g_fio[12611].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[12611].cpl));
		CHECK(seen_sqe(12611, 0).cdw12 == (255u | SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS | SPDK_NVME_IO_FLAGS_LIMITED_RETRY));
		/* a NULL cb_fn: completed, nothing called */
		CHECK(fio_sub_ns(&g_ns, qp, 12612, 12612, 8, SPDK_NVME_OPC_READ, 0, g_buf, NULL) == 0);
		for (i = 0; qp->queue_depth != 0; i++) {
			CHECK(i < 100);
			step();
			CHECK(spdk_nvme_qpair_process_completions(qp, 0) >= 0);
		}
		CHECK(g_fio[12612].ncb == 0 && mt_seen(12612)->n == 1 && qp->num_outstanding_reqs == 0);
		/* max_completions 1: one CQE per poll */
		for (i = 0; i < 3; i++) {
			CHECK(fread4k(qp, 12613 + i) == 0);
		}
		CHECK(spdk_nvme_qpair_process_completions(qp, 1) == 0);	/* rings the SQ doorbell */
		for (i = 0; i < 4; i++) {
			step();
		}
		for (i = 0; i < 3; i++) {
			CHECK(spdk_nvme_qpair_process_completions(qp, 1) == 1 && g_fio[12613 + i].ncb == 1);
			CHECK(i == 2 || g_fio[12614 + i].ncb == 0);
		}
		CHECK(spdk_nvme_qpair_process_completions(qp, 1) == 0 && qp->queue_depth == 0);
	}
	/* the iterate op: a tracker request is walked, a request-free IO is not */
	mt_set_lat(100);
	CHECK(fread4k(qp, 12604) == 0 && submit_io(qp, 12605, K_READ) == 0);
	CHECK(g_ops.qpair_iterate_requests(qp, s2_iter, &it) == 0 && it == 1 && s->st.sub_tr == 1);
	s2_pump(qp, 11);
	CHECK(g_io[12605].ncb == 1 && g_io[12605].cpl.cid >= s->fast_cids && !spdk_nvme_cpl_is_error(&g_io[12605].cpl));
	it = 0;
	CHECK(g_ops.qpair_iterate_requests(qp, s2_iter, &it) == 0 && it == 0);
	mt_set_lat(2);
	/* without delay_cmd_submit: rung at the submit */
	q3 = s2_qpair(3, QS, false);
	mmio = nvme_pcie_qpair(q3)->stat->sq_mmio_doorbell_updates;
	CHECK(fread4k(q3, 12606) == 0 && g_db[6] == 1 && nvme_pcie_qpair(q3)->stat->sq_mmio_doorbell_updates == mmio + 1);
	s2_pump(q3, 12);
	CHECK(g_fio[12606].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[12606].cpl));
	/* a disconnected qpair takes no request-free IO; the next connect re-latches it */
	hdisconnect(q3);
	CHECK(q3->iau_fast == 0 && nvme_qpair_get_state(q3) == NVME_QPAIR_DISCONNECTED);
	s2_finish(q3);
	/* 16 trackers or fewer: no fast cids */
	small = hcreate(2, 16, NREQ, true);
	CHECK(small != NULL && S2(small)->fast_cids == 0);
	CHECK(hconnect(small) == 0);
	henable(small);
	CHECK(small->iau_fast == 0 && stderr_lines("IAU_S2_QPAIR qid=2 fast_cids=0 trackers=12 ", " fast=0 ", NULL) == 1);
	CHECK(submit_io(small, 12607, K_READ) == 0);
	s2_pump(small, 13);
	CHECK(g_io[12607].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[12607].cpl));
	/* the SQ tail laps the queue on tracker IO: S2's loop records no sqhd, and stock's "sq_tail is passing sq_head!"
	 * check (sq_head's only use) stays quiet (the cid count bounds the SQ) */
	for (i = 0; i < 17; i++) {
		CHECK(submit_io(small, 12610 + i, K_READ) == 0);
		s2_pump(small, 14 + i);
		CHECK(g_io[12610 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[12610 + i].cpl));
	}
	CHECK(nvme_pcie_qpair(small)->sq_tail == 2 && stderr_lines("sq_tail is passing sq_head", NULL) == 0);
	s2_finish(small);
	/* a namespace with metadata: no request-free path */
	g_ns.md_size = 8;
	q4 = s2_qpair(4, QS, true);
	CHECK(q4->iau_fast == 0 && stderr_lines("IAU_S2_QPAIR qid=4 ", " fast=0 ", NULL) == 1);
	g_ns.md_size = 0;
	s2_finish(q4);
	/* refusals at create */
	g_pc->ctrlr.trid.trtype = SPDK_NVME_TRANSPORT_PCIE;
	errno = 0;
	CHECK(hcreate(5, QS, NREQ, true) == NULL && errno == ENOTSUP);
	g_pc->ctrlr.trid.trtype = SPDK_NVME_TRANSPORT_VFIOUSER;
	g_pc->ctrlr.shadow_doorbell = g_shadow;
	CHECK(hcreate(5, QS, NREQ, true) == NULL);
	g_pc->ctrlr.shadow_doorbell = NULL;
	CHECK(stderr_lines("IAU_S2_REFUSED qid=5", NULL) == 2);
	s2_finish(qp);
	CHECK(stderr_lines("IAU_S2_STATS qid=1 ", " sub_fast=11 sub_tr=1 declined=14 cpl=12 ", NULL) == 1);
	CHECK(stderr_lines("does not map", NULL) == 0);
}

/* 127 (plan 58): fast reads through the S2 group poll. Members join at poll_group_add (a non-S2 qpair is refused,
 * IAU_S2_JOIN_REFUSED reason=not_s2); a connect puts the member on the attention list, whose generic call enables it.
 * 300 request-free reads over two members: one callback each, inside the tgroup's in_completion_context and NOT the
 * qpair's own (the group pass polls each ENABLED member directly, without the generic wrapper), a fast cid, sqid = qid.
 * The attention pass handles queued requests: a member's fast cids and its 16 trackers taken, 4 more requests queued by
 * the generic layer (-EAGAIN: the member goes on the attention list), resubmitted by the attention pass's generic calls
 * as trackers free (each completes once). Deferred deletes: a callback frees another member, then a callback frees its
 * own member; both deferred by the tgroup's in_completion_context and carried out by the attention pass; the group is
 * destroyed empty */
static struct spdk_nvme_qpair *g_127_victim;
static uint32_t g_127_trigger;
static bool g_127_disconnect;

static void
hook127(struct fio *f)
{
	struct spdk_nvme_qpair *v = g_127_victim;

	if (v != NULL && (uint32_t)(f - g_fio) == g_127_trigger) {
		g_127_victim = NULL;
		if (g_127_disconnect) {
			hdisconnect(v);	/* spdk_nvme_ctrlr_disconnect_io_qpair(): to the disconnected list */
		}
		hfree_api(v);
		CHECK(v->delete_after_completion_context == 1);	/* deferred: the group pass's completion context */
	}
}

static void
case_s2_group(void)
{
	struct spdk_nvme_io_qpair_opts o;
	struct spdk_nvme_qpair *a, *b, *x;
	uint32_t i, next, base;

	setup_s2();
	pg_create();
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	CHECK(S2(a)->pg != NULL && S2(a)->pg == S2(b)->pg && S2(a)->in_attn && S2(b)->in_attn);
	CHECK(nvme_qpair_get_state(a) == NVME_QPAIR_CONNECTED && nvme_qpair_get_state(b) == NVME_QPAIR_CONNECTED);
	CHECK(pg_poll() >= 0);
	CHECK(nvme_qpair_get_state(a) == NVME_QPAIR_ENABLED && nvme_qpair_get_state(b) == NVME_QPAIR_ENABLED);
	CHECK(stderr_lines("IAU_S2_QPAIR qid=1 ", " pg=0", NULL) == 1 && stderr_lines("IAU_S2_QPAIR qid=2 ", " pg=0", NULL) == 1);
	memset(&o, 0, sizeof(o));
	o.io_queue_size = QS;
	o.io_queue_requests = NREQ;
	o.delay_cmd_submit = true;
	x = nvme_pcie_ctrlr_create_io_qpair(&g_pc->ctrlr, 9, &o);
	CHECK(x != NULL && x->iau_kind == NVME_IAU_KIND_NONE);
	CHECK(g_ops.poll_group_add(g_tg, x) == -EINVAL && stderr_lines("IAU_S2_JOIN_REFUSED qid=9 reason=not_s2", NULL) == 1);
	nvme_pcie_qpair_destroy(x);
	/* 300 request-free reads, two members */
	base = g_fcb_total;
	for (i = 0, next = 13000; g_fcb_total < base + 300; i++) {
		CHECK(i < 2000000);
		while (next < 13300 && a->queue_depth + b->queue_depth < 48) {
			CHECK(fread4k(next % 2 ? b : a, next) == 0);
			next++;
		}
		step();
		CHECK(pg_poll() >= 0);
	}
	for (i = 13000; i < 13300; i++) {
		struct fio *f = &g_fio[i];

		CHECK(f->ncb == 1 && !spdk_nvme_cpl_is_error(&f->cpl) && f->tgicc_cb == 1 && f->icc_cb == 0);
		CHECK(f->cpl.cid < S2(f->qp)->fast_cids && f->cpl.sqid == f->qp->id && f->cpl.cid == mt_seen(i)->cid[0]);
	}
	CHECK(S2(a)->st.sub_fast + S2(b)->st.sub_fast == 300 && S2(a)->st.sub_tr == 0 && S2(a)->st.declined == 0);
	/* the request path past the fast cids, the generic queue, the attention pass's resubmission */
	mt_set_lat(20);
	for (i = 0; i < S2(a)->fast_cids; i++) {
		CHECK(fread4k(a, 13400 + i) == 0);
	}
	g_contig_calls = 0;
	CHECK(S2(a)->cid_top == 0 && fread4k(a, 13399) == NVME_IAU_DECLINE && S2(a)->st.declined == 1 && g_contig_calls == 1);
	CHECK(g_contig.qpair == a && g_contig.cb_arg == &g_fio[13399] && g_contig.lba == 13399 && g_contig.lba_count == 8);
	for (i = 0; i < 20; i++) {
		CHECK(gen_submit(a, 13700 + i) == 0);
	}
	CHECK(g_queued[1] == 4 && S2(a)->st.sub_tr == 16 && S2(a)->in_attn);
	base = g_fcb_total + g_cb_total;
	fgpump(base + S2(a)->fast_cids + 20);
	CHECK(g_queued[1] == 0 && S2(a)->st.sub_tr == 20 && a->queue_depth == 0);
	for (i = 0; i < 20; i++) {
		CHECK(g_io[13700 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[13700 + i].cpl));
		CHECK(g_io[13700 + i].cpl.cid >= S2(a)->fast_cids);
	}
	/* deferred deletes */
	mt_set_lat(2);
	g_fcb_hook = hook127;
	g_127_victim = b;
	g_127_trigger = 13990;
	base = g_fcb_total + g_cb_total;
	CHECK(fread4k(a, 13990) == 0);
	fgpump(base + 1);
	for (i = 0; i < 4 && g_freed[2] == 0; i++) {
		step();
		CHECK(pg_poll() >= 0);
	}
	CHECK(g_freed[2] == 1 && g_free_refused[2] == 0);
	g_127_victim = a;
	g_127_trigger = 13991;
	CHECK(fread4k(a, 13991) == 0);
	fgpump(base + 2);
	for (i = 0; i < 4 && g_freed[1] == 0; i++) {
		step();
		CHECK(pg_poll() >= 0);
	}
	CHECK(g_freed[1] == 1 && g_free_refused[1] == 0);
	/* a member disconnected and freed from another member's callback: the free deferred by the pass; on the disconnected
	 * list no direct poll sees it, the sweep puts it on the attention list, whose explicit free carries it out (its generic
	 * call would return -ENXIO before the wrapper's own deferred free) */
	a = gmember(NULL, 3, true);
	b = gmember(NULL, 4, true);
	CHECK(pg_poll() >= 0 && nvme_qpair_get_state(a) == NVME_QPAIR_ENABLED && nvme_qpair_get_state(b) == NVME_QPAIR_ENABLED);
	g_127_victim = b;
	g_127_trigger = 13992;
	g_127_disconnect = true;
	CHECK(fread4k(a, 13992) == 0);
	fgpump(base + 3);
	CHECK(nvme_qpair_get_state(b) == NVME_QPAIR_DISCONNECTED && g_freed[4] == 0);
	for (i = 0; i < 140 && g_freed[4] == 0; i++) {
		step();
		(void)pg_poll();	/* stock's disconnected loop reports b meanwhile */
	}
	CHECK(g_freed[4] == 1 && g_free_refused[4] == 0);
	g_127_disconnect = false;
	g_fcb_hook = NULL;
	hfree(a);
	CHECK(pg_destroy() == 0);
	CHECK(stderr_lines("IAU_S2_PG_END pg=0 ", NULL) == 4);
	CHECK(stderr_lines("IAU_S2_STATS qid=1 ", " ended=0 lost=0 special=0", NULL) == 1);
	CHECK(stderr_lines("IAU_S2_STATS qid=2 ", " ended=0 lost=0 special=0", NULL) == 1);
	CHECK(g_md_live_allocs == g_allocs_base && stderr_lines("does not map", NULL) == 0);
}

/* 128 (plan 59): a DNR = 0 error from the D19 device-model knob (every 5th command the SSD schedules completes NAMESPACE
 * NOT READY, dnr 0): retried on the same cid (the policy's rule, retries in the cold entry), the rebuilt SQE byte-equal
 * (every execution), no callback until the success, which comes once; each error printed (stock prints a retried
 * error). Retries exhausted (5 errors, retry_count 4): the error delivered once with its status after 4 retries. DNR = 1:
 * delivered at once. A 12 KiB FUA WRITE (a PRP list in the cid's tracker list page) retried: the same SQE, the same list.
 * A tracker request's retry is stock's (complete_tracker() -> submit_tracker(), the same tracker cid). P4.11b: a retry on a
 * qpair without delay_cmd_submit rings the SQ doorbell itself; a two-page read retried rebuilds the same SQE */
static void
case_s2_retry(void)
{
	struct spdk_nvme_qpair *qp, *q2;
	struct nvme_iau_s2_qpair *s;
	uint32_t i, next, nfail = 0, base, pr;
	uint16_t cid;

	setup_s2();
	qp = s2_qpair(1, QS, true);
	s = S2(qp);
	mt_fault_every(5, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	pr = g_print_cpl;
	base = g_fcb_total;
	for (i = 0, next = 14000; g_fcb_total < base + 40; i++) {
		CHECK(i < 2000000);
		while (next < 14040 && qp->queue_depth < 8) {
			CHECK(fread4k(qp, next) == 0);
			next++;
		}
		step();
		CHECK(spdk_nvme_qpair_process_completions(qp, 0) >= 0);
	}
	for (i = 14000; i < 14040; i++) {
		const struct mt_seen *m = mt_seen(i);

		CHECK(g_fio[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[i].cpl) && m->n >= 1 && m->n <= 3);
		CHECK(g_fio[i].cpl.cid == m->cid[m->n - 1] && m->cid[0] < s->fast_cids);
		if (m->n > 1) {
			nfail += m->n - 1;
			CHECK(m->cid[1] == m->cid[0] && (m->n < 3 || m->cid[2] == m->cid[0]));
			CHECK(memcmp(m->sqe[0], m->sqe[1], 64) == 0);	/* the rebuilt SQE */
		}
	}
	CHECK(nfail >= 8 && s->st.retries == nfail && s->st.err == 0 && g_print_cpl - pr == nfail);
	mt_fault_every(0, 0, 0, false);
	/* retries exhausted */
	mt_plan(14100, 5, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(fread4k(qp, 14100) == 0);
	cid = s->cid_stack[s->cid_top];
	s2_pump(qp, g_fcb_total + g_cb_total + 1);
	CHECK(mt_seen(14100)->n == 5 && g_fio[14100].ncb == 1 && g_fio[14100].cpl.cid == cid);
	CHECK(g_fio[14100].cpl.status.sc == SPDK_NVME_SC_NAMESPACE_NOT_READY && s->cold[cid].retries == 4 && s->st.err == 1);
	/* DNR = 1 */
	mt_plan(14101, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_INVALID_FIELD, true);
	CHECK(fread4k(qp, 14101) == 0);
	s2_pump(qp, g_fcb_total + g_cb_total + 1);
	CHECK(mt_seen(14101)->n == 1 && g_fio[14101].ncb == 1 && g_fio[14101].cpl.status.sc == SPDK_NVME_SC_INVALID_FIELD);
	CHECK(g_fio[14101].cpl.status.dnr == 1 && s->st.err == 2);
	/* a PRP list retried: the same SQE, the same list */
	mt_plan(14102, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(fio_sub(qp, 14102, 24, SPDK_NVME_OPC_WRITE, SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS, g_buf + 512) == 0);
	cid = s->cid_stack[s->cid_top];
	s2_pump(qp, g_fcb_total + g_cb_total + 1);
	CHECK(mt_seen(14102)->n == 2 && memcmp(mt_seen(14102)->sqe[0], mt_seen(14102)->sqe[1], 64) == 0);
	CHECK(seen_sqe(14102, 1).cid == cid && seen_sqe(14102, 1).cdw12 == (23u | SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS));
	CHECK(seen_sqe(14102, 1).dptr.prp.prp2 == nvme_pcie_qpair(qp)->tr[cid].prp_sgl_bus_addr);
	for (i = 0; i < 3; i++) {
		CHECK(nvme_pcie_qpair(qp)->tr[cid].list_page->u.prp[i] == (uintptr_t)g_buf + 4096 * (i + 1));
	}
	CHECK(g_fio[14102].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[14102].cpl));
	/* P4.11b: a two-page read retried (the submit's hot body built PRP2; the retry rebuilds it with s2_prp2()): the same SQE */
	mt_plan(14105, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(fio_sub(qp, 14105, 8, SPDK_NVME_OPC_READ, 0, g_buf + 2048) == 0);
	s2_pump(qp, g_fcb_total + g_cb_total + 1);
	CHECK(mt_seen(14105)->n == 2 && memcmp(mt_seen(14105)->sqe[0], mt_seen(14105)->sqe[1], 64) == 0);
	CHECK(seen_sqe(14105, 1).dptr.prp.prp2 == (uintptr_t)g_buf + 4096 && g_fio[14105].ncb == 1);
	/* the request path's retry (stock's) */
	mt_plan(14103, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(submit_io(qp, 14103, K_READ) == 0);
	s2_pump(qp, g_fcb_total + g_cb_total + 1);
	CHECK(mt_seen(14103)->n == 2 && mt_seen(14103)->cid[0] == mt_seen(14103)->cid[1]);
	CHECK(mt_seen(14103)->cid[0] >= s->fast_cids && g_io[14103].ncb == 1 && g_io[14103].retries_cb == 1);
	CHECK(!spdk_nvme_cpl_is_error(&g_io[14103].cpl));
	s2_finish(qp);
	CHECK(stderr_lines("IAU_S2_STATS qid=1 ", " err=2 ", NULL) == 1);
	/* P4.11b (the P4.11 review's MR07): without delay_cmd_submit the retry rings the SQ doorbell itself (the poll's tail
	 * rings it only with delay_cmd_submit): after the poll that consumed the error the doorbell holds the new tail */
	q2 = s2_qpair(2, QS, false);
	mt_plan(14104, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(fread4k(q2, 14104) == 0 && *nvme_pcie_qpair(q2)->sq_tdbl == 1);
	for (i = 0; S2(q2)->st.retries == 0; i++) {
		CHECK(i < 1000);
		step();
		CHECK(spdk_nvme_qpair_process_completions(q2, 0) >= 0);
	}
	CHECK(nvme_pcie_qpair(q2)->sq_tail == 2 && *nvme_pcie_qpair(q2)->sq_tdbl == 2 && g_fio[14104].ncb == 0);
	s2_pump(q2, g_fcb_total + g_cb_total + 1);
	CHECK(mt_seen(14104)->n == 2 && g_fio[14104].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[14104].cpl));
	s2_finish(q2);
}

/* 129 (plan 60, D9 as tile's): a cookie timeout. The timeout is latched at connect (IAU_S2_QPAIR tmo_us=50); the poll's
 * tail scans the busy fast cids: a read longer than the timeout gets timeout_cb once (this qpair, its fast cid), a fast
 * one none, a retried one once (its submit_tick and the notice kept); a tracker request once by stock's walk (its cid >=
 * F); a controller not READY: none; a qpair connected before the callback was registered: none for its request-free IO
 * (DV7, as tile). P4.11b: with the timeout latched the submit continues out of line (s2_fast_rw_call()): 1, 2 and 3 pages
 * build stock's SQE */
static void
case_s2_timeout(void)
{
	struct spdk_nvme_qpair *qp, *q2;
	struct nvme_iau_s2_qpair *s;
	uint16_t c0, c1, c3;
	uint32_t i, base, n;

	setup_s2();
	q2 = s2_qpair(2, QS, true);	/* connected before the timeout callback: not latched */
	CHECK(S2(q2)->tmo_on == 0);
	tmo_setup(50);
	qp = s2_qpair(1, QS, true);
	s = S2(qp);
	CHECK(s->tmo_on == 1 && s->tmo_us == 50 && stderr_lines("IAU_S2_QPAIR qid=1 ", " tmo_us=50 ", NULL) == 1);
	mt_set_lat_id(14200, 1000);
	mt_set_lat_id(14201, 1000);
	mt_set_lat_id(14202, 2);
	mt_set_lat_id(14203, 1000);
	mt_set_lat_id(14204, 1000);
	mt_set_lat_id(14207, 80);	/* just past the 50 us timeout */
	mt_plan(14203, 1, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);	/* retried */
	step();	/* the clock past 0 (a request's submit_tick 0 means "not stamped") */
	CHECK(fread4k(qp, 14200) == 0 && fread4k(qp, 14201) == 0 && fread4k(qp, 14202) == 0 && fread4k(qp, 14203) == 0);
	c0 = s2_cid_of(qp, &g_fio[14200]);
	c1 = s2_cid_of(qp, &g_fio[14201]);
	c3 = s2_cid_of(qp, &g_fio[14203]);
	CHECK(submit_io(qp, 14204, K_READ) == 0);
	g_io[14204].req->submit_tick = spdk_get_ticks();	/* as the generic submit stamps it (timeout_enabled) */
	base = g_fcb_total + g_cb_total;
	CHECK(fread4k(qp, 14207) == 0);
	s2_pump(qp, base + 1);	/* 14202 */
	s2_pump(qp, base + 2);	/* 14207, after its notice */
	CHECK(g_fio[14207].ncb == 1 && g_tmo_n >= 1);
	s2_pump(qp, base + 6);
	CHECK(g_tmo_n == 5 && s->st.timeouts == 4);
	for (i = 0; i < 5; i++) {
		CHECK(g_tmo[i].qp == qp && g_tmo[i].ctrlr == &g_pc->ctrlr);
	}
	for (i = 0, n = 0; i < 5; i++) {
		n += g_tmo[i].cid == c0;
		n += (g_tmo[i].cid == c1) << 4;
		n += (g_tmo[i].cid == c3) << 8;
		n += (g_tmo[i].cid == g_io[14204].cpl.cid) << 12;
	}
	CHECK(n == 0x1111 && g_io[14204].cpl.cid >= s->fast_cids);	/* once each (14207's cid is reused later) */
	CHECK(mt_seen(14203)->n == 2 && g_fio[14203].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[14203].cpl));
	/* not READY: no notice */
	g_pc->ctrlr.state = NVME_CTRLR_STATE_CHECK_EN;
	mt_set_lat_id(14205, 200);
	CHECK(fread4k(qp, 14205) == 0);
	s2_pump(qp, base + 7);
	CHECK(g_tmo_n == 5);
	g_pc->ctrlr.state = NVME_CTRLR_STATE_READY;
	/* not latched (DV7) */
	mt_set_lat_id(14206, 200);
	CHECK(fread4k(q2, 14206) == 0);
	s2_pump(q2, base + 8);
	CHECK(g_tmo_n == 5 && S2(q2)->st.timeouts == 0 && g_fio[14206].ncb == 1);
	/* a read submitted long after time 0 that completes within the timeout: no notice (its own submit_tick) */
	CHECK(spdk_get_ticks() > 10 * 50000 && fread4k(qp, 14208) == 0);
	mt_set_lat_id(14208, 30);
	s2_pump(qp, base + 9);
	CHECK(g_fio[14208].ncb == 1 && g_tmo_n == 5 && s->st.timeouts == 4);
	/* P4.11b: with the timeout latched the taken submit continues in s2_fast_rw_call() (submit_tick, then the SQE from the
	 * cold entry): 1, 2 and 3 pages build stock's SQE (PRP2 0, the next page, the list in the cid's list page) */
	oracle_setup(false);
	CHECK(fio_sub(qp, 14250, 8, SPDK_NVME_OPC_READ, 0, g_buf) == 0);
	CHECK(fio_sub(qp, 14251, 8, SPDK_NVME_OPC_WRITE, SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS, g_buf + 2048) == 0);
	CHECK(fio_sub(qp, 14252, 16, SPDK_NVME_OPC_READ, SPDK_NVME_IO_FLAGS_LIMITED_RETRY, g_buf + 512) == 0);
	for (i = 0; i < 3; i++) {
		CHECK(s->cold[s2_cid_of(qp, &g_fio[14250 + i])].submit_tick != 0);
	}
	s2_pump(qp, base + 12);
	s2_sqe_vs_stock(qp, 14250, SPDK_NVME_OPC_READ, 8, 0, g_buf);
	s2_sqe_vs_stock(qp, 14251, SPDK_NVME_OPC_WRITE, 8, SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS, g_buf + 2048);
	s2_sqe_vs_stock(qp, 14252, SPDK_NVME_OPC_READ, 16, SPDK_NVME_IO_FLAGS_LIMITED_RETRY, g_buf + 512);
	CHECK(seen_sqe(14251, 0).dptr.prp.prp2 == (uintptr_t)g_buf + 4096 && g_tmo_n == 5);
	s2_finish(qp);
	s2_finish(q2);
}

/* 130 (plan 61, D18): a controller reset, the real path as stock runs it (spdk_nvme_ctrlr_reset(): nvme_ctrlr_disconnect()
 * and nvme_ctrlr_fail_io_qpairs(), the resetting context's admin polls run the disable: CC.EN = 0 at the target, every
 * queue deleted, its scheduled commands dropped, CSTS.RDY = 0; nvme_ctrlr_disconnect_done(), the reconnect's enable,
 * the IO qpairs' reinitialize (a synchronous connect), the end of spdk_nvme_ctrlr_reconnect_poll_async()).
 * (tile) in a child process of its own: a private request-free route: the reconnect drains the disable's records (every
 * IO ends ABORTED_SQ_DELETION once; the never-rung ones by the CLOSED walk), rejoins with gen + 1, IO completes after.
 * (S2, private) the reconnect with commands in flight is a reset's: they are owed, nothing is called back inside the
 * connect op; the qpair's next poll (its completion context) ends each once (ABORTED_BY_REQUEST, abort_dnr: stock PCIe's
 * reset status), the request-free ones, the tracker request and one whose CQE the SSD posted before the disable (the
 * reconnect's CQ reset discards it, as stock PCIe); then IO completes. P4.11b (the P4.11 review's I2 and its proof PX4):
 * two tracker requests are in flight at the reset and the application submits a request while the qpair is CONNECTED
 * (the generic layer queues it, -EAGAIN); the qpair's first generic poll after the reset enables it and resubmits that
 * request (check_enabled()) BEFORE its transport poll runs the owed end, so the end stops at the snapshot of the reset's
 * trackers (owed_last): the two old trackers end once, the resubmitted request stays in flight and completes (an end
 * from the first tracker only would hang the second; an end past the snapshot would end the live request). (S2, a
 * poll-group member) its reinitialize on the resetting thread is deferred to its own poll (IAU_S2_RESET_DEFERRED:
 * FAILURE_RESET, CONNECTED, rc 0, nothing else touched); after the reset its group's polls reconnect it (rejoins 1) and
 * end its leftovers once: P4.11b, two trackers and a request queued while CONNECTED; check_enabled()'s resubmission of
 * it runs _nvme_qpair_submit_request()'s own check_enabled() first, which does the deferred reinitialize (the leftovers
 * owed) and leaves the qpair CONNECTED, so the request goes back to the queue and is resubmitted by the next generic
 * call, behind the snapshot: 6 leftovers end, the request completes. (S2) a reconnect outside a reset with a command in
 * flight is refused (IAU_S2_RESET_REFUSED, -EBUSY); its delete ends it once */
static void
s2_reset_tile_leg(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint8_t gen;
	uint32_t i;

	setup_fast();
	qp = fast_qpair(1);
	iq = IQ(qp);
	gen = iq->gen;
	mt_set_lat(1000000);
	for (i = 0; i < 4; i++) {
		CHECK(fread4k(qp, 15000 + i) == 0);
	}
	CHECK(submit_io(qp, 15006, K_READ) == 0);
	(void)host_poll(qp, 0);
	step();
	step();
	CHECK(fread4k(qp, 15004) == 0 && fread4k(qp, 15005) == 0);	/* never rung */
	reset_begin(g_pc, 2, 0);
	qp->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;	/* nvme_ctrlr_fail_io_qpairs() */
	reset_disable_wait(g_pc);
	CHECK(g_dis[0].en0 && !mt_bound(1) && g_fcb_total + g_cb_total == 0);
	reset_reconnect(g_pc);
	mt_set_lat(3);
	CHECK(hconnect(qp) == 0);	/* nvme_ctrlr_reinitialize_io_qpair() */
	g_pc->ctrlr.is_resetting = false;
	CHECK(iq->state == NVME_IAU_RT_ACTIVE && iq->gen == iau_tile_member_gen_next(gen) && iq->st.rejoins == 1);
	for (i = 0; i < 6; i++) {
		CHECK(g_fio[15000 + i].ncb == 1 && aborted_sqdel(&g_fio[15000 + i].cpl));
		CHECK((g_fio[15000 + i].cpl.cid == IAU_TILE_TAG_NONE) == (i >= 4));
	}
	CHECK(g_io[15006].ncb == 1 && aborted_sqdel(&g_io[15006].cpl));
	henable(qp);
	run_fast(qp, 15010, 20, 8);
	CHECK(stderr_lines("IAU_TILE_LOST", NULL) == 0);
	finish(qp, 1);
	check_locks_free();
}

static struct spdk_nvme_qpair *g_130_qp;
static int g_130_rc = -1;

static void *
th_reinit1(void *arg)
{
	bool async = g_130_qp->async;

	(void)arg;
	g_130_qp->async = false;	/* nvme_ctrlr_reinitialize_io_qpair(): a synchronous connect */
	g_130_rc = hconnect(g_130_qp);
	g_130_qp->async = async;
	return NULL;
}

static void
case_s2_reset(void)
{
	struct spdk_nvme_qpair *qp, *m, *q3;
	struct nvme_iau_s2_qpair *s, *sm;
	uint32_t i, n0;
	pthread_t th;
	pid_t pid;
	int st;

	pid = fork();
	CHECK(pid >= 0);
	if (pid == 0) {
		s2_reset_tile_leg();
		fflush(stdout);
		fflush(stderr);
		_exit(0);
	}
	CHECK(waitpid(pid, &st, 0) == pid && WIFEXITED(st) && WEXITSTATUS(st) == 0);
	CHECK(stderr_lines("IAU_TILE_QPAIR qid=1 ", NULL) == 2);	/* the tile leg's connect and its rejoin */
	/* S2, a private qpair */
	setup_s2();
	qp = s2_qpair(1, QS, true);
	s = S2(qp);
	mt_set_lat(1000000);
	for (i = 0; i < 4; i++) {
		CHECK(fread4k(qp, 15100 + i) == 0);
	}
	CHECK(submit_io(qp, 15106, K_READ) == 0);
	CHECK(submit_io(qp, 15108, K_READ) == 0);	/* P4.11b (PX4): a second tracker in flight at the reset */
	mt_set_lat_id(15104, 1);
	CHECK(fread4k(qp, 15104) == 0);
	s2_pump(qp, 1);
	CHECK(g_fio[15104].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[15104].cpl));
	mt_set_lat_id(15105, 1);
	CHECK(fread4k(qp, 15105) == 0);
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == 0);	/* rings the SQ doorbell */
	step();
	step();
	step();	/* 15105's CQE posted, not consumed */
	n0 = g_fcb_total + g_cb_total;
	reset_begin(g_pc, 2, 0);
	qp->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
	reset_disable_wait(g_pc);
	CHECK(g_dis[0].en0 && !mt_sq_exists(1) && !mt_cq_exists(1) && mt_dropped() == 6);
	reset_reconnect(g_pc);
	mt_set_lat(3);
	CHECK(hconnect(qp) == 0);
	CHECK(g_fcb_total + g_cb_total == n0 && s->owed == 5 && s->st.rejoins == 1);
	CHECK(s->owed_last != NULL && s->owed_last->req == g_io[15108].req);	/* the snapshot: the last tracker then */
	CHECK(nvme_qpair_get_state(qp) == NVME_QPAIR_CONNECTED && stderr_lines("IAU_S2_QPAIR qid=1 ", NULL) == 2);
	CHECK(qp->transport_failure_reason == SPDK_NVME_QPAIR_FAILURE_NONE && mt_sq_exists(1));
	CHECK(gen_submit(qp, 15107) == 0 && !STAILQ_EMPTY(&qp->queued_req));	/* PX4: queued while CONNECTED */
	g_pc->ctrlr.is_resetting = false;
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == 0 && nvme_qpair_get_state(qp) == NVME_QPAIR_ENABLED);
	CHECK(g_fcb_total + g_cb_total == n0 + 7 && s->owed == 0 && s->owed_last == NULL && s->st.leftovers == 7);
	for (i = 0; i < 6; i++) {
		if (i == 4) {
			continue;
		}
		CHECK(g_fio[15100 + i].ncb == 1 && abrq(&g_fio[15100 + i].cpl) && g_fio[15100 + i].cpl.status.dnr == qp->abort_dnr);
	}
	CHECK(g_io[15106].ncb == 1 && abrq(&g_io[15106].cpl) && g_io[15106].cpl.status.dnr == qp->abort_dnr);
	CHECK(g_io[15108].ncb == 1 && abrq(&g_io[15108].cpl) && g_io[15108].cpl.status.dnr == qp->abort_dnr);
	/* PX4: the request resubmitted by check_enabled() before the owed end is not ended by it: the only command in flight */
	CHECK(g_io[15107].ncb == 0 && STAILQ_EMPTY(&qp->queued_req) && s->cid_top == s->fast_cids);
	CHECK(TAILQ_FIRST(&nvme_pcie_qpair(qp)->outstanding_tr) != NULL &&
	      TAILQ_FIRST(&nvme_pcie_qpair(qp)->outstanding_tr)->req == g_io[15107].req &&
	      TAILQ_NEXT(TAILQ_FIRST(&nvme_pcie_qpair(qp)->outstanding_tr), tq_list) == NULL);
	for (i = 0; i < 20; i++) {
		CHECK(fread4k(qp, 15110 + i) == 0);
	}
	s2_pump(qp, n0 + 28);
	for (i = 0; i < 20; i++) {
		CHECK(g_fio[15110 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[15110 + i].cpl));
	}
	CHECK(g_io[15107].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[15107].cpl) && g_io[15107].cpl.cid >= s->fast_cids);
	CHECK(stderr_lines("does not map", NULL) == 0);
	s2_finish(qp);
	/* S2, a poll-group member: the reinitialize on the resetting thread is deferred to its own poll */
	pg_create();
	m = gmember(NULL, 2, true);
	sm = S2(m);
	CHECK(pg_poll() >= 0 && nvme_qpair_get_state(m) == NVME_QPAIR_ENABLED);
	mt_set_lat(1000000);
	for (i = 0; i < 4; i++) {
		CHECK(fread4k(m, 15200 + i) == 0);
	}
	CHECK(submit_io(m, 15206, K_READ) == 0 && submit_io(m, 15208, K_READ) == 0);	/* P4.11b: two trackers */
	CHECK(pg_poll() >= 0);
	step();
	n0 = g_fcb_total + g_cb_total;
	reset_begin(g_pc, 2, 0);
	m->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
	reset_disable_wait(g_pc);
	reset_reconnect(g_pc);
	mt_set_lat(3);
	g_130_qp = m;
	CHECK(pthread_create(&th, NULL, th_reinit1, NULL) == 0 && pthread_join(th, NULL) == 0);
	CHECK(g_130_rc == 0 && stderr_lines("IAU_S2_RESET_DEFERRED qid=2 pg=", NULL) == 1);
	CHECK(nvme_qpair_get_state(m) == NVME_QPAIR_CONNECTED && m->transport_failure_reason == SPDK_NVME_QPAIR_FAILURE_RESET);
	CHECK(sm->owed == 0 && sm->st.rejoins == 0 && g_fcb_total + g_cb_total == n0);
	CHECK(gen_submit(m, 15207) == 0 && !STAILQ_EMPTY(&m->queued_req));	/* P4.11b: queued while CONNECTED */
	g_pc->ctrlr.is_resetting = false;
	for (i = 0; i < 400 && !(nvme_qpair_get_state(m) == NVME_QPAIR_ENABLED && g_fcb_total + g_cb_total == n0 + 7); i++) {
		step();
		(void)pg_poll();	/* the member's generic reconnect returns -ENXIO once (reported, as tile's case 97) */
	}
	CHECK(nvme_qpair_get_state(m) == NVME_QPAIR_ENABLED && sm->st.rejoins == 1 && sm->st.leftovers == 6);
	CHECK(m->transport_failure_reason == SPDK_NVME_QPAIR_FAILURE_NONE && sm->owed == 0 && sm->reset_deferred == 0);
	CHECK(sm->owed_last == NULL && TAILQ_EMPTY(&nvme_pcie_qpair(m)->outstanding_tr) && sm->cid_top == sm->fast_cids);
	for (i = 0; i < 4; i++) {
		CHECK(g_fio[15200 + i].ncb == 1 && abrq(&g_fio[15200 + i].cpl));
	}
	CHECK(g_io[15206].ncb == 1 && abrq(&g_io[15206].cpl) && g_io[15208].ncb == 1 && abrq(&g_io[15208].cpl));
	CHECK(g_io[15207].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[15207].cpl) && g_io[15207].cpl.cid >= sm->fast_cids);
	CHECK(fread4k(m, 15210) == 0);
	fgpump(n0 + 8);
	CHECK(g_fio[15210].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[15210].cpl));
	hfree(m);
	CHECK(pg_destroy() == 0);
	/* S2, a reconnect outside a reset with a command in flight: refused; the delete ends it */
	q3 = s2_qpair(3, QS, true);
	mt_set_lat(1000000);
	CHECK(fread4k(q3, 15300) == 0);
	CHECK(spdk_nvme_qpair_process_completions(q3, 0) == 0);
	hdisconnect(q3);
	CHECK(hconnect(q3) == -EBUSY && stderr_lines("IAU_S2_RESET_REFUSED qid=3 inflight=1", NULL) == 1);
	CHECK(g_fio[15300].ncb == 0);
	hfree(q3);
	CHECK(g_fio[15300].ncb == 1 && abrq(&g_fio[15300].cpl) && g_fio[15300].cpl.status.dnr == 1);
	CHECK(stderr_lines("IAU_S2_STATS qid=3 ", " ended=1 lost=0 special=0", NULL) == 1);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 131 (plan 62, D7 / D10 as tile's): S2's late abort. abort_ext by cookie (a request-free IO's cb_arg) marks it in software:
 * rc 0, no NVMe Abort to the SSD, the callback from the next poll (cdw0 bit0 0: marked), and the command's own CQE is
 * delivered ABORTED_BY_REQUEST (dnr) once (the SSD ran it: a late abort). No match: rc 0 (DV6), bit0 1. Abort by cid
 * (a fast cid in flight: marked; a free cid: nothing); a tracker request matched by its cb_arg (nvme_request_abort_match()):
 * marked, its CQE ABORTED_BY_REQUEST; a second abort of a marked command marks nothing; a queued request matched:
 * aborted in software as stock (the generic poll completes it ABORTED_BY_REQUEST), counted as marked; a qpair that takes
 * no command: abort_ext -ENOENT, abort by cid -ENXIO. P4.11b: abort by an idle tracker cid marks nothing (bit0 1) */
static void
case_s2_late_abort(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_s2_qpair *s;
	uint32_t n, base, i;
	uint16_t c0, c1;

	setup_s2();
	qp = s2_qpair(1, QS, true);
	s = S2(qp);
	mt_set_lat(100);
	CHECK(fread4k(qp, 16000) == 0 && fread4k(qp, 16001) == 0 && submit_io(qp, 16002, K_READ) == 0);
	c0 = s2_cid_of(qp, &g_fio[16000]);
	c1 = s2_cid_of(qp, &g_fio[16001]);
	n = admin_subs();
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_fio[16000], abt_cb, (void *)0) == 0);
	CHECK(g_abt[0].ncb == 0 && s->special == 1 && (s->cold[c0].bits & NVME_IAU_S2_B_ABORT) != 0);
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, (void *)0x131, abt_cb, (void *)1) == 0);
	CHECK(nvme_iau_ctrlr_cmd_abort(&g_pc->ctrlr, qp, c1, abt_cb, (void *)2) == 0);
	CHECK(nvme_iau_ctrlr_cmd_abort(&g_pc->ctrlr, qp, 100, abt_cb, (void *)3) == 0);	/* a free cid */
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_io[16002], abt_cb, (void *)4) == 0);
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_fio[16000], abt_cb, (void *)5) == 0);	/* marked already */
	CHECK(s->special == 3 && s->st.marked == 3 && admin_subs() == n && g_abt[0].ncb + g_abt[5].ncb == 0);
	step();
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == 0);	/* the abort callbacks; no CQE yet */
	CHECK(abt_ok(0, 0) && abt_ok(1, 1) && abt_ok(2, 0) && abt_ok(3, 1) && abt_ok(4, 0) && abt_ok(5, 1));
	CHECK(g_abt[0].seq < g_abt[1].seq && g_abt[4].seq < g_abt[5].seq);	/* in order */
	base = g_fcb_total + g_cb_total;
	s2_pump(qp, base + 3);
	for (i = 0; i < 2; i++) {
		CHECK(g_fio[16000 + i].ncb == 1 && abrq(&g_fio[16000 + i].cpl) && g_fio[16000 + i].cpl.status.dnr == 1);
		CHECK(g_fio[16000 + i].cpl.cdw0 == 0 && mt_seen(16000 + i)->n == 1);	/* the SSD ran it */
	}
	CHECK(g_io[16002].ncb == 1 && abrq(&g_io[16002].cpl) && g_io[16002].cpl.status.dnr == 1 && mt_seen(16002)->n == 1);
	CHECK(s->special == 0 && s->st.aborted == 3 && admin_subs() == n && s->st.aborts == 6);
	/* the cid of an aborted delivery serves its next command normally (the mark is gone) */
	CHECK(fread4k(qp, 16003) == 0 && s2_cid_of(qp, &g_fio[16003]) == c1);
	CHECK(fread4k(qp, 16004) == 0 && s2_cid_of(qp, &g_fio[16004]) == c0);
	s2_pump(qp, base + 5);
	CHECK(g_fio[16003].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[16003].cpl));
	CHECK(g_fio[16004].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[16004].cpl));
	/* abort by a tracker cid (a request-backed command in flight) */
	CHECK(submit_io(qp, 16005, K_READ) == 0 && g_io[16005].req->cmd.cid >= s->fast_cids);
	CHECK(nvme_iau_ctrlr_cmd_abort(&g_pc->ctrlr, qp, g_io[16005].req->cmd.cid, abt_cb, (void *)9) == 0 && s->special == 1);
	s2_pump(qp, base + 6);
	CHECK(abt_ok(9, 0) && g_io[16005].ncb == 1 && abrq(&g_io[16005].cpl) && mt_seen(16005)->n == 1 && s->special == 0);
	/* P4.11b (the P4.11 review's MR08): abort by an idle tracker cid (no request on it) marks nothing */
	CHECK(TAILQ_EMPTY(&nvme_pcie_qpair(qp)->outstanding_tr));
	CHECK(nvme_iau_ctrlr_cmd_abort(&g_pc->ctrlr, qp, (uint16_t)(s->fast_cids + 1), abt_cb, (void *)10) == 0);
	CHECK(s->special == 0 && s->trk_mark[1] == 0 && s->st.marked == 4);
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == 0 && abt_ok(10, 1));
	/* a queued request matched (every tracker taken, the next request queued by the generic layer) */
	for (i = 0; i < NVME_IAU_S2_TRACKER_CIDS; i++) {
		CHECK(submit_io(qp, 16010 + i, K_READ) == 0);
	}
	CHECK(gen_submit(qp, 16030) == 0 && g_queued[1] == 1);
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_io[16030], abt_cb, (void *)6) == 0);
	CHECK(STAILQ_EMPTY(&qp->queued_req) && !STAILQ_EMPTY(&qp->aborting_queued_req));
	base = g_fcb_total + g_cb_total;
	s2_pump(qp, base + 17);
	CHECK(g_io[16030].ncb == 1 && abrq(&g_io[16030].cpl) && mt_seen(16030)->n == 0 && abt_ok(6, 0));
	/* a qpair that takes no command */
	hdisconnect(qp);
	CHECK(qp->iau_fast == 0);
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, (void *)0x131, abt_cb, (void *)7) == -ENOENT);
	CHECK(nvme_iau_ctrlr_cmd_abort(&g_pc->ctrlr, qp, 0, abt_cb, (void *)8) == -ENXIO);
	CHECK(g_abt[7].ncb == 0 && g_abt[8].ncb == 0);
	s2_finish(qp);
}

/* 132 (plan 63, D11-style as stock's delete): S2's delete with request-free IO in flight. Delete I/O SQ (the target drops
 * what it scheduled, F5), then the S2 poll consumes the CQEs posted before it (two successes, by cookie: no "does not
 * map"), Delete I/O CQ, then every command still in flight ends once with stock's abort_trackers() status
 * (ABORTED_BY_REQUEST, dnr 1, "aborting outstanding command" each): 8 request-free reads (one of them late-abort
 * marked), a tracker request; the abort's callback (marked 1); IAU_S2_STATS ended=9. A callback during the delete that
 * frees its own qpair is deferred by the delete's completion-context guard (one delete). A removed controller: no admin
 * command; qpair_abort_reqs ends every command once (a second call nothing), the delete nothing more. P4.11b: a marked
 * tracker request at the delete and at qpair_abort_reqs (its mark ends with it: special=0); 100 CQEs posted before a
 * delete (more than one poll's max_completions_cap) all complete with their status */
static struct spdk_nvme_qpair *g_132_free;

static void
hook132(struct fio *f)
{
	struct spdk_nvme_qpair *v = g_132_free;

	if (v != NULL && f->qp == v) {
		g_132_free = NULL;
		hfree_api(v);
		CHECK(v->delete_after_completion_context == 1);
	}
}

static void
case_s2_delete_inflight(void)
{
	struct spdk_nvme_qpair *qp, *q2, *q3, *q4, *q5;
	struct nvme_iau_s2_qpair *s;
	int dsq, dcq, c10, c00;
	uint32_t i, n;

	setup_s2();
	qp = s2_qpair(1, QS, true);
	s = S2(qp);
	mt_set_lat(1000000);
	for (i = 0; i < 8; i++) {
		CHECK(fread4k(qp, 17000 + i) == 0);
	}
	CHECK(submit_io(qp, 17008, K_READ) == 0);
	mt_set_lat_id(17010, 1);
	mt_set_lat_id(17011, 1);
	CHECK(fread4k(qp, 17010) == 0 && fread4k(qp, 17011) == 0);
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == 0);
	step();
	step();
	step();
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_fio[17000], abt_cb, (void *)0) == 0 && s->special == 1);
	/* P4.11b (the P4.11 review's MR04): the tracker request marked too; its mark ends with it (special=0) */
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_io[17008], abt_cb, (void *)4) == 0 && s->special == 2);
	g_hq = qp;
	hfree(qp);
	CHECK(g_fio[17010].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[17010].cpl));
	CHECK(g_fio[17011].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[17011].cpl));
	for (i = 0; i < 8; i++) {
		CHECK(g_fio[17000 + i].ncb == 1 && abrq(&g_fio[17000 + i].cpl) && g_fio[17000 + i].cpl.status.dnr == 1);
	}
	CHECK(g_io[17008].ncb == 1 && abrq(&g_io[17008].cpl) && g_io[17008].cpl.status.dnr == 1 && abt_ok(0, 0));
	CHECK(abt_ok(4, 0));
	dsq = ev_find(EV_DONE, SPDK_NVME_OPC_DELETE_IO_SQ, 1);
	dcq = ev_find(EV_SUB, SPDK_NVME_OPC_DELETE_IO_CQ, 1);
	c10 = ev_find(EV_CB, 1, 17010);
	c00 = ev_find(EV_CB, 1, 17000);
	CHECK(dsq >= 0 && dcq > dsq && c10 > dsq && c10 < dcq && c00 > dcq);	/* Delete SQ, the S2 poll, Delete CQ, the rest */
	CHECK(mt_dropped() == 9 && stderr_lines("does not map", NULL) == 0);
	CHECK(stderr_lines("IAU_S2_STATS qid=1 ", " ended=9 lost=0 special=0", NULL) == 1);
	CHECK(stderr_lines("aborting outstanding command", NULL) == 9);
	/* a callback during the delete frees its own qpair: deferred, one delete */
	mt_set_lat(1000000);
	q3 = s2_qpair(3, QS, true);
	mt_set_lat_id(17030, 1);
	CHECK(fread4k(q3, 17030) == 0 && fread4k(q3, 17031) == 0);
	CHECK(spdk_nvme_qpair_process_completions(q3, 0) == 0);
	step();
	step();
	step();
	g_fcb_hook = hook132;
	g_132_free = q3;
	hfree(q3);
	g_fcb_hook = NULL;
	CHECK(g_132_free == NULL && g_freed[3] == 1 && g_fio[17030].ncb == 1 && g_fio[17031].ncb == 1);
	CHECK(abrq(&g_fio[17031].cpl) && stderr_lines("IAU_S2_STATS qid=3 ", " ended=1 ", NULL) == 1);
	/* a delete during a controller reset (prepare_for_reset: no admin command, no poll): the command ends once and the
	 * abort's callback queued for the next poll runs at the delete */
	mt_set_lat(1000000);
	q4 = s2_qpair(4, QS, true);
	CHECK(fread4k(q4, 17040) == 0 && spdk_nvme_qpair_process_completions(q4, 0) == 0);
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, q4, &g_fio[17040], abt_cb, (void *)2) == 0 && g_abt[2].ncb == 0);
	g_pc->ctrlr.prepare_for_reset = true;
	n = admin_subs();
	hfree(q4);
	g_pc->ctrlr.prepare_for_reset = false;
	CHECK(mt_delete_sq(4) == 0 && mt_delete_cq(4) == 0);	/* the reset's disable deletes them at the target */
	CHECK(admin_subs() == n && abt_ok(2, 0) && g_fio[17040].ncb == 1 && abrq(&g_fio[17040].cpl));
	CHECK(stderr_lines("IAU_S2_STATS qid=4 ", " ended=1 lost=0 special=0", NULL) == 1);
	/* a removed controller */
	mt_set_lat(1000000);
	q2 = s2_qpair(2, QS, true);
	for (i = 0; i < 3; i++) {
		CHECK(fread4k(q2, 17020 + i) == 0);
	}
	CHECK(submit_io(q2, 17023, K_READ) == 0);
	CHECK(spdk_nvme_qpair_process_completions(q2, 0) == 0);
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, q2, &g_fio[17021], abt_cb, (void *)1) == 0 && g_abt[1].ncb == 0);
	/* P4.11b (MR04): a marked tracker request; the end clears its mark */
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, q2, &g_io[17023], abt_cb, (void *)5) == 0 && S2(q2)->special == 2);
	g_pc->ctrlr.is_removed = true;
	g_pc->ctrlr.is_failed = true;
	g_ops.qpair_abort_reqs(q2, 1);
	for (i = 0; i < 3; i++) {
		CHECK(g_fio[17020 + i].ncb == 1 && abrq(&g_fio[17020 + i].cpl) && g_fio[17020 + i].cpl.status.dnr == 1);
	}
	CHECK(g_io[17023].ncb == 1 && abrq(&g_io[17023].cpl) && g_io[17023].cpl.status.dnr == 1);
	CHECK(abt_ok(1, 0) && abt_ok(5, 0) && S2(q2)->special == 0);	/* the aborts' callbacks with what they marked */
	g_ops.qpair_abort_reqs(q2, 1);	/* every poll of a removed controller calls it: nothing more */
	CHECK(S2(q2)->st.leftovers == 4);
	n = admin_subs();
	hfree(q2);
	CHECK(admin_subs() == n && stderr_lines("IAU_S2_STATS qid=2 ", " leftovers=4 ", " ended=0 lost=0 special=0", NULL) == 1);
	CHECK(mt_delete_sq(2) == 0 && mt_delete_cq(2) == 0);	/* the removed device's queues gone with it */
	g_pc->ctrlr.is_removed = false;
	g_pc->ctrlr.is_failed = false;
	/* P4.11b (the P4.11 review's MR10): more CQEs posted before the delete than one poll takes (max_completions_cap 64):
	 * the delete's S2 poll runs until a poll takes fewer, so all 100 complete with their success and none ends */
	mt_set_lat(1);
	q5 = s2_qpair(5, QS, true);
	for (i = 0; i < 100; i++) {
		CHECK(fread4k(q5, 17100 + i) == 0);
	}
	CHECK(spdk_nvme_qpair_process_completions(q5, 0) == 0);	/* rings the SQ doorbell */
	step();
	step();
	step();
	CHECK(nvme_pcie_qpair(q5)->max_completions_cap == 64 && g_fio[17100].ncb == 0);
	hfree(q5);
	for (i = 0; i < 100; i++) {
		CHECK(g_fio[17100 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[17100 + i].cpl));
	}
	CHECK(stderr_lines("IAU_S2_STATS qid=5 ", " cpl=100 ", " stray=0 ended=0 lost=0 special=0", NULL) == 1);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 133 (plan 64, P4.13 Step 3): the microbench for the K artifact's analytic bound (polls/IO x the empty-ring check and
 * the doorbell): the cycles of one empty tile private poll (nvme_iau_qpair_process_completions() on an idle ring) and of
 * the doorbell sequence (doorbell()'s spdk_wmb() and d_tail store, into plain memory here: a lower bound of the MMIO
 * store), in a tile child process; and S2's empty poll. Its pass criterion is only that it runs and prints IAU_TILE_BENCH
 * empty_consume_cyc= doorbell_cyc= (rdtsc cycles, the build host's; not a measurement of record) */
static volatile uint32_t g_bench_db;

static void
case_bench(void)
{
	struct spdk_nvme_qpair *qp;
	uint64_t t0, t1, i, n = 200000;
	pid_t pid;
	int st;

	pid = fork();
	CHECK(pid >= 0);
	if (pid == 0) {
		double e, d;

		setup_fast();
		qp = fast_qpair(1);
		for (i = 0; i < 1000; i++) {
			(void)g_ops.qpair_process_completions(qp, 0);
		}
		t0 = __rdtsc();
		for (i = 0; i < n; i++) {
			(void)g_ops.qpair_process_completions(qp, 0);
		}
		t1 = __rdtsc();
		e = (double)(t1 - t0) / (double)n;
		t0 = __rdtsc();
		for (i = 0; i < n; i++) {
			spdk_wmb();
			g_bench_db = (uint32_t)i;
		}
		t1 = __rdtsc();
		d = (double)(t1 - t0) / (double)n;
		fprintf(stderr, "IAU_TILE_BENCH empty_consume_cyc=%.1f doorbell_cyc=%.1f n=%" PRIu64 "\n", e, d, n);
		printf("    IAU_TILE_BENCH empty_consume_cyc=%.1f doorbell_cyc=%.1f n=%" PRIu64 "\n", e, d, n);
		finish(qp, 1);
		check_locks_free();
		fflush(stdout);
		fflush(stderr);
		_exit(0);
	}
	CHECK(waitpid(pid, &st, 0) == pid && WIFEXITED(st) && WEXITSTATUS(st) == 0);
	CHECK(stderr_lines("IAU_TILE_BENCH empty_consume_cyc=", " doorbell_cyc=", NULL) == 1);
	setup_s2();
	qp = s2_qpair(1, QS, true);
	for (i = 0; i < 1000; i++) {
		(void)g_ops.qpair_process_completions(qp, 0);
	}
	t0 = __rdtsc();
	for (i = 0; i < n; i++) {
		(void)g_ops.qpair_process_completions(qp, 0);
	}
	t1 = __rdtsc();
	fprintf(stderr, "IAU_S2_BENCH empty_poll_cyc=%.1f n=%" PRIu64 "\n", (double)(t1 - t0) / (double)n, n);
	printf("    IAU_S2_BENCH empty_poll_cyc=%.1f n=%" PRIu64 "\n", (double)(t1 - t0) / (double)n, n);
	s2_finish(qp);
}

/* ------------------------------------------------------------------ P4.11b: the P4.11 / P4.10f review's fixes (134-) */

/* steps and polls of qp until its fast cids are all free (a NULL cb_fn IO calls nothing back) */
static void
s2_until_idle(struct spdk_nvme_qpair *qp)
{
	struct nvme_iau_s2_qpair *s = S2(qp);
	uint32_t i;

	for (i = 0; s->cid_top != s->fast_cids; i++) {
		CHECK(i < 100000);
		step();
		CHECK(spdk_nvme_qpair_process_completions(qp, 0) >= 0);
	}
}

/* 134 (P4.11b, the P4.11 review's I1 and its scratch proof PX6): a CQE for a fast cid that is not in flight (the device
 * posts a command's CQE twice, mt_dup(): a duplicate or replayed CQE) is a stray, as stock's "does not map" and the IAU's
 * stray record: logged with the CQE ("cpl does not map to outstanding cmd"), counted (IAU_S2_STATS stray=), nothing
 * pushed (the cid stack, the IO credit and the outstanding count unchanged) and nothing called back. Until P4.11b S2
 * pushed the cid a second time: with every fast cid free a write past the stack (ASan heap-buffer-overflow in
 * s2_free_cid()) and the previous command's callback a second time (fio_cb's exactly-once CHECK); with cids busy the cid
 * was on the stack twice (handed to two commands). The check is the hot line's idle sentinel (NVME_IAU_S2_IDLE in the
 * free cid's cb_fn, s2_idle_check()). Legs: (a) an idle qpair, a success copy (the hot path); (b) cids busy, then 300
 * reads (the SQ laps), each once; (c) an error-status copy (s2_cpl_cold(): no retry of the idle cid); (d) a copy while a late-abort
 * mark is pending (every CQE cold); (e) a NULL cb_fn IO (busy with cb_fn 0, its CQE frees it with no call; its copy a
 * stray); (f) a poll-group member (the group poll's inlined loop) */
static void
case_s2_stray_cqe(void)
{
	struct spdk_nvme_qpair *qp, *m;
	struct nvme_iau_s2_qpair *s;
	uint32_t i, base;
	uint16_t c;

	setup_s2();
	qp = s2_qpair(1, QS, true);
	s = S2(qp);
	s2_idle_check(qp);
	/* (a) */
	mt_set_lat(2);
	mt_dup(18000, 0, 0, false);
	CHECK(fread4k(qp, 18000) == 0);
	c = s2_cid_of(qp, &g_fio[18000]);
	CHECK(s->hot[c].cb_fn == (uint64_t)(uintptr_t)fio_cb);
	base = g_fcb_total + g_cb_total;
	s2_pump(qp, base + 1);
	for (i = 0; i < 4; i++) {
		step();
		CHECK(spdk_nvme_qpair_process_completions(qp, 0) >= 0);
	}
	CHECK(g_fio[18000].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[18000].cpl) && g_fcb_total + g_cb_total == base + 1);
	CHECK(s->cid_top == s->fast_cids && qp->queue_depth == 0 && qp->num_outstanding_reqs == 0);
	CHECK(stderr_lines("cpl does not map to outstanding cmd", NULL) == 1 && s->st.stray == 1 && s->st.cpl == 2);
	s2_idle_check(qp);
	/* (b) */
	mt_set_lat(50);
	for (i = 0; i < 6; i++) {
		CHECK(fread4k(qp, 18010 + i) == 0);
	}
	mt_set_lat_id(18016, 2);
	mt_dup(18016, 0, 0, false);
	CHECK(fread4k(qp, 18016) == 0);
	s2_pump(qp, base + 2);
	for (i = 0; i < 4; i++) {
		step();
		CHECK(spdk_nvme_qpair_process_completions(qp, 0) >= 0);
	}
	CHECK(g_fio[18016].ncb == 1 && s->st.stray == 2 && s->cid_top == s->fast_cids - 6 && qp->queue_depth == 6);
	s2_idle_check(qp);
	mt_set_lat(1);
	for (i = 0; i < 300; i++) {
		CHECK(fread4k(qp, 18100 + i) == 0);
		CHECK(nvme_pcie_qpair(qp)->sq_tail < nvme_pcie_qpair(qp)->num_entries);	/* the SQ laps (308 submits) */
		if (qp->queue_depth >= 64) {
			s2_pump(qp, g_fcb_total + g_cb_total + 1);
		}
	}
	s2_pump(qp, base + 2 + 6 + 300);
	for (i = 0; i < 300; i++) {
		CHECK(g_fio[18100 + i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[18100 + i].cpl));
	}
	CHECK(s->cid_top == s->fast_cids && qp->queue_depth == 0);
	s2_idle_check(qp);
	/* (c) */
	mt_set_lat(2);
	mt_dup(18020, SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_NAMESPACE_NOT_READY, false);
	CHECK(fread4k(qp, 18020) == 0);
	s2_pump(qp, g_fcb_total + g_cb_total + 1);
	s2_until_idle(qp);
	for (i = 0; i < 4; i++) {
		step();
		CHECK(spdk_nvme_qpair_process_completions(qp, 0) >= 0);
	}
	CHECK(g_fio[18020].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[18020].cpl) && mt_seen(18020)->n == 1);
	CHECK(s->st.stray == 3 && s->st.retries == 0 && s->cid_top == s->fast_cids && qp->queue_depth == 0);
	s2_idle_check(qp);
	/* (e) */
	CHECK(fio_sub_ns(&g_ns, qp, 18050, 18050, 8, SPDK_NVME_OPC_READ, 0, g_buf, NULL) == 0);
	c = s->cid_stack[s->cid_top];
	CHECK(s->hot[c].cb_fn == 0 && qp->queue_depth == 1);
	s2_idle_check(qp);
	mt_dup(18051, 0, 0, false);
	CHECK(fio_sub_ns(&g_ns, qp, 18051, 18051, 8, SPDK_NVME_OPC_READ, 0, g_buf, NULL) == 0);
	s2_until_idle(qp);
	for (i = 0; i < 4; i++) {
		step();
		CHECK(spdk_nvme_qpair_process_completions(qp, 0) >= 0);
	}
	CHECK(mt_seen(18050)->n == 1 && mt_seen(18051)->n == 1 && s->st.stray == 4 && qp->num_outstanding_reqs == 0);
	CHECK(s->hot[c].cb_fn == NVME_IAU_S2_IDLE);
	s2_idle_check(qp);
	/* (d) */
	mt_set_lat(1000000);
	CHECK(fread4k(qp, 18030) == 0);
	CHECK(nvme_iau_ctrlr_cmd_abort_ext(&g_pc->ctrlr, qp, &g_fio[18030], abt_cb, (void *)0) == 0 && s->special == 1);
	mt_set_lat_id(18031, 2);
	mt_dup(18031, 0, 0, false);
	CHECK(fread4k(qp, 18031) == 0);
	s2_pump(qp, g_fcb_total + g_cb_total + 1);
	for (i = 0; i < 4; i++) {
		step();
		CHECK(spdk_nvme_qpair_process_completions(qp, 0) >= 0);
	}
	CHECK(g_fio[18031].ncb == 1 && !spdk_nvme_cpl_is_error(&g_fio[18031].cpl) && abt_ok(0, 0));
	CHECK(s->st.stray == 5 && s->special == 1 && s->cid_top == s->fast_cids - 1 && qp->queue_depth == 1);
	s2_idle_check(qp);
	hfree(qp);	/* 18030 ends at the delete (its mark with it) */
	CHECK(g_fio[18030].ncb == 1 && abrq(&g_fio[18030].cpl));
	CHECK(stderr_lines("IAU_S2_STATS qid=1 ", " stray=5 ended=1 lost=0 special=0", NULL) == 1);
	CHECK(stderr_lines("cpl does not map to outstanding cmd", NULL) == 5);
	/* (f) */
	pg_create();
	m = gmember(NULL, 2, true);
	CHECK(pg_poll() >= 0 && nvme_qpair_get_state(m) == NVME_QPAIR_ENABLED);
	mt_set_lat(2);
	mt_dup(18040, 0, 0, false);
	CHECK(fread4k(m, 18040) == 0);
	fgpump(g_fcb_total + g_cb_total + 1);
	for (i = 0; i < 4; i++) {
		step();
		CHECK(pg_poll() >= 0);
	}
	CHECK(g_fio[18040].ncb == 1 && S2(m)->st.stray == 1 && S2(m)->cid_top == S2(m)->fast_cids && m->queue_depth == 0);
	s2_idle_check(m);
	hfree(m);
	CHECK(pg_destroy() == 0);
	CHECK(stderr_lines("IAU_S2_STATS qid=2 ", " stray=1 ended=0 lost=0 special=0", NULL) == 1);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 135 (P4.11b, the P4.11 review's MR12): a failure the group pass saw on a member (its direct poll -ENXIO: fail_report)
 * is reported by the attention pass only while the member is on the connected list. Here member A's poll fails
 * (pcie_state FAILED, set by the case) and member B's callback, in the same pass, disconnects A
 * (spdk_nvme_ctrlr_disconnect_io_qpair(): to the disconnected list), so the attention pass reports nothing (the poll
 * returns B's completion, not -ENXIO) and stock's disconnected loop reports A once at the next group poll; then once
 * per poll, as stock. A failure seen while A stays connected is reported once by the attention pass (-ENXIO) */
static struct spdk_nvme_qpair *g_135_a;

static void
hook135(struct fio *f)
{
	if (g_135_a != NULL && (uint32_t)(f - g_fio) == 18200) {
		hdisconnect(g_135_a);
		g_135_a = NULL;
	}
}

static void
case_s2_fail_report_once(void)
{
	struct spdk_nvme_qpair *a, *b;
	enum nvme_pcie_qpair_state ps;
	int64_t rc;

	setup_s2();
	pg_create();
	a = gmember(NULL, 1, true);
	b = gmember(NULL, 2, true);
	CHECK(pg_poll() >= 0 && nvme_qpair_get_state(a) == NVME_QPAIR_ENABLED && nvme_qpair_get_state(b) == NVME_QPAIR_ENABLED);
	CHECK(STAILQ_FIRST(&g_tg->connected_qpairs) == a && STAILQ_NEXT(a, poll_group_stailq) == b);	/* A polled first */
	/* a failure while A stays connected: reported once, -ENXIO */
	ps = nvme_pcie_qpair(a)->pcie_state;
	nvme_pcie_qpair(a)->pcie_state = NVME_PCIE_QPAIR_FAILED;
	CHECK(pg_poll() == -ENXIO && g_disc_cb_qid[1] == 1 && S2(a)->fail_report == 0);
	nvme_pcie_qpair(a)->pcie_state = ps;
	CHECK(pg_poll() >= 0 && g_disc_cb_qid[1] == 1);
	/* A fails and B's callback in the same pass moves it to the disconnected list */
	mt_set_lat(2);
	CHECK(fread4k(b, 18200) == 0);
	CHECK(pg_poll() >= 0);	/* rings B's doorbell */
	step();
	step();
	step();
	g_135_a = a;
	g_fcb_hook = hook135;
	nvme_pcie_qpair(a)->pcie_state = NVME_PCIE_QPAIR_FAILED;
	rc = pg_poll();
	g_fcb_hook = NULL;
	CHECK(g_135_a == NULL && g_fio[18200].ncb == 1 && a->poll_group_tailq_head == &g_tg->disconnected_qpairs);
	CHECK(rc == 1 && g_disc_cb_qid[1] == 1 && S2(a)->fail_report == 0 && !S2(a)->in_attn);
	CHECK(pg_poll() >= 0 && g_disc_cb_qid[1] == 2);	/* stock's disconnected loop, once per poll */
	CHECK(pg_poll() >= 0 && g_disc_cb_qid[1] == 3);
	nvme_pcie_qpair(a)->pcie_state = ps;
	hfree(a);
	hfree(b);
	CHECK(pg_destroy() == 0);
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* 136 (P4.11b, the P4.11 review's m7; as tile's reset_disable(), P4.10d / DV5): an S2 qpair freed during a controller reset
 * with commands in flight waits for the reset's disable before they end (no buffer back while the SSD may DMA): (a) the
 * disable not yet run: the delete's admin polls run it (CC.EN = 0 by the deleting thread, the SSD's queues gone, 5
 * commands dropped, RDY = 0 after 2 polls), IAU_S2_RESET_DISABLE done=1 polls=3, then the 4 request-free reads and the
 * tracker request end once (ABORTED_BY_REQUEST, dnr 1), every callback after CC.EN = 0; no admin command. (b) A qpair
 * with nothing in flight, freed before that: no wait (the disable not run). (c) A disable that never finishes (the target hangs): the delete waits the drain
 * bound, IAU_S2_RESET_DISABLE done=0, and the commands end anyway, as stock (S2 holds every cookie: nothing withheld,
 * lost=0; DV35) */
static uint32_t g_136_before;

static void
hook136(struct fio *f)
{
	g_136_before += g_dis[0].en0 == 0;
}

static void
hook136_io(struct io_ctx *c)
{
	g_136_before += g_dis[0].en0 == 0;
}

static void
case_s2_delete_reset_disable(void)
{
	struct spdk_nvme_qpair *qp, *q2, *q3;
	uint32_t i, n;

	setup_s2();
	qp = s2_qpair(1, QS, true);
	q2 = s2_qpair(2, QS, true);
	mt_set_lat(1000000);
	for (i = 0; i < 4; i++) {
		CHECK(fread4k(qp, 18300 + i) == 0);
	}
	CHECK(submit_io(qp, 18304, K_READ) == 0);
	CHECK(spdk_nvme_qpair_process_completions(qp, 0) == 0);	/* rings the SQ doorbell */
	step();
	step();
	reset_begin(g_pc, 2, 0);
	qp->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;	/* nvme_ctrlr_fail_io_qpairs() */
	q2->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
	n = admin_subs();
	/* (b) first: nothing in flight, no wait (the disable not run by this delete) */
	hfree(q2);
	CHECK(!g_dis[0].en0 && g_dis[0].polls == 0 && stderr_lines("IAU_S2_RESET_DISABLE qid=2 ", NULL) == 0);
	CHECK(admin_subs() == n && stderr_lines("IAU_S2_STATS qid=2 ", " ended=0 lost=0 special=0", NULL) == 1);
	g_fcb_hook = hook136;
	g_cb_hook = hook136_io;
	g_136_before = 0;
	hfree(qp);
	CHECK(g_dis[0].en0 && pthread_equal(g_dis[0].by, pthread_self()) && g_dis[0].polls == 3 && !mt_sq_exists(1));
	CHECK(nvme_qpair_get_state(g_pc->ctrlr.adminq) == NVME_QPAIR_DISCONNECTED && mt_dropped() == 5);
	for (i = 0; i < 4; i++) {
		CHECK(g_fio[18300 + i].ncb == 1 && abrq(&g_fio[18300 + i].cpl) && g_fio[18300 + i].cpl.status.dnr == 1);
	}
	CHECK(g_io[18304].ncb == 1 && abrq(&g_io[18304].cpl) && g_io[18304].cpl.status.dnr == 1 && g_136_before == 0);
	CHECK(stderr_lines("IAU_S2_RESET_DISABLE qid=1 done=1 polls=3", NULL) == 1 && admin_subs() == n);
	CHECK(stderr_lines("IAU_S2_STATS qid=1 ", " leftovers=5 ", " ended=5 lost=0 special=0", NULL) == 1);
	reset_disable_wait(g_pc);
	reset_reconnect(g_pc);
	g_pc->ctrlr.is_resetting = false;
	/* (c) */
	q3 = s2_qpair(3, QS, true);
	for (i = 0; i < 2; i++) {
		CHECK(fread4k(q3, 18310 + i) == 0);
	}
	CHECK(spdk_nvme_qpair_process_completions(q3, 0) == 0);
	reset_begin(g_pc, 2, 1);
	q3->transport_failure_reason = SPDK_NVME_QPAIR_FAILURE_LOCAL;
	g_nvme_iau_drain_us = 2000;
	hfree(q3);
	g_nvme_iau_drain_us = NVME_IAU_DRAIN_US;
	g_fcb_hook = NULL;
	g_cb_hook = NULL;
	CHECK(!g_dis[0].en0 && g_dis[0].polls > 1000);
	CHECK(g_fio[18310].ncb == 1 && abrq(&g_fio[18310].cpl) && g_fio[18311].ncb == 1 && abrq(&g_fio[18311].cpl));
	CHECK(stderr_lines("IAU_S2_RESET_DISABLE qid=3 done=0 ", NULL) == 1);
	CHECK(stderr_lines("IAU_S2_STATS qid=3 ", " ended=2 lost=0 special=0", NULL) == 1);
	g_dis[0].hang = 0;
	reset_disable_wait(g_pc);
	reset_reconnect(g_pc);
	g_pc->ctrlr.is_resetting = false;
	CHECK(g_md_live_allocs == g_allocs_base);
}

/* P14 Fix B (SPDK_IAU_CB_CACHE=1) */
static void
cbc_poison_cb(void *arg, const struct spdk_nvme_cpl *cpl)
{
	CHECK(0);	/* the request's own cb_fn, changed after the submit: the inline completion never reads it */
}

/* 137: an IO-kind descriptor carries d5 = NVME_IAU_W0_IDX | its in-flight index and cbs[index] the request's cb_fn /
 * cb_arg; the inline completion calls the callback from cbs[] (the request's cb_fn / cb_arg are poisoned after the
 * submit; without asserts its cid too), every callback once with its own argument, records == callbacks, no index
 * leaked */
static void
case_cb_cache_inline(void)
{
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_qpair *iq;
	uint64_t rec0;
	uint32_t i, want;

	setenv("SPDK_IAU_CB_CACHE", "1", 1);
	setup(NULL, false);
	CHECK(g_nvme_iau_cfg.cb_cache == 1 && stderr_lines("IAU_TILE_OPS tile=1 ", " cb_cache=1 ", NULL) == 1);
	qp = make_qpair(1, false);
	iq = IQ(qp);
	rec0 = iq->g->records;
	for (i = 0; i < 64; i++) {
		struct nvme_request *req;
		uint16_t idx;

		CHECK(submit_io(qp, i, K_READ) == 0);
		req = g_io[i].req;
		idx = req->cmd.cid;
		CHECK(idx < iq->credits && iq->inflight[idx] == req);
		CHECK(dword(iq, i, 5) == (NVME_IAU_W0_IDX | idx) && dword(iq, i, 6) == (uintptr_t)req);
		CHECK(iq->cbs[idx].cb_fn == io_cb && iq->cbs[idx].cb_arg == &g_io[i]);
		req->cb_fn = cbc_poison_cb;
		req->cb_arg = NULL;
#ifdef NDEBUG
		req->cmd.cid = UINT16_MAX;	/* the index comes from w0 (asserted == cid with asserts) */
#endif
	}
	want = g_cb_total + 64;
	for (i = 0; g_cb_total < want; i++) {
		CHECK(i < 100000);
		step();
		host_poll(qp, 0);
	}
	for (i = 0; i < 64; i++) {
		CHECK(g_io[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[i].cpl));
	}
	CHECK(iq->g->records - rec0 == 64 && g_cb_total == want);
	check_idle(qp);
	finish(qp, 1);
}

static void case_cb_cache_rerun(void);
static void case_desc_nt_rerun(void);

static const struct {
	const char *name;
	void (*fn)(void);
} g_cases[] = {
	{ "connect_registration", case_connect },
	{ "reads_128", case_reads },
	{ "credits_eagain", case_credits },
	{ "index_reuse", case_index_reuse },
	{ "error_dnr_release_first", case_error_dnr },
	{ "error_retry_pending", case_error_retry },
	{ "retries_exhausted", case_retries_exhausted },
	{ "print_disabled", case_print_disabled },
	{ "max_completions_1", case_maxc1 },
	{ "ring_wrap", case_ring_wrap },
	{ "delete_inflight", case_delete_inflight },
	{ "refusals_connect_guard", case_refusals_and_guard },
	{ "stride48", case_stride48 },
	{ "private_ring_sizes", case_ring_sizes },
	{ "parked_after_flush", case_parked_after_flush },
	{ "head_assert_long_run", case_head_assert },
	{ "group_k1_two_members", case_group_k1 },
	{ "group_k2_doorbells", case_group_k2 },
	{ "group_8_members_2_ctrlrs", case_group_8x2 },
	{ "group_join_enospc", case_group_enospc },
	{ "group_direct_poll_r3", case_group_direct },
	{ "group_nested_r3", case_group_nested },
	{ "group_attention_queued", case_group_queued },
	{ "group_deferred_self_delete", case_group_free_self },
	{ "group_free_other_sweep", case_group_free_other },
	{ "group_r4_failed_member", case_group_r4 },
	{ "group_remove_closed_ring", case_group_remove },
	{ "group_destroy_ebusy", case_group_destroy },
	{ "group_attn_local_list", case_group_attn_list },
	{ "group_direct_attention", case_group_direct_attn },
	{ "group_direct_self_delete", case_group_direct_self },
	{ "group_failed_deferred_delete", case_group_failed_deferred },
	{ "group_error_injection", case_group_inject },
	{ "group_held_route_tainted", case_group_held_tainted },
	{ "group_async_connect", case_group_async_connect },
	{ "group_direct_poll_failure", case_group_direct_failure },
	{ "group_deferred_other_paths", case_group_deferred_other_paths },
	{ "group_removed_self_free", case_group_removed_self_free },
	{ "group_removed_freed_by_other", case_group_removed_freed_by_other },
	{ "group_lost_ring_closes_later", case_group_lost_ring_closes_later },
	{ "group_free_inside_own_call", case_group_free_inside_own_call },
	{ "group_removed_ctrlr_abort", case_group_removed_ctrlr_abort_path },
	{ "group_nested_reconnect", case_group_nested_reconnect },
	{ "group_kept_leave_closed_ring", case_group_kept_leave_closed_ring },
	{ "group_removed_timeout_free", case_group_removed_timeout_free },
	{ "group_free_in_toplevel_drain", case_group_free_in_toplevel_drain },
	{ "group_reconnect_in_close_loop", case_group_reconnect_in_close_loop },
	{ "group_removed_reconnect_fail", case_group_removed_reconnect_fail },
	{ "group_rv46_flag_free_in_drain", case_group_rv46_flag_free_in_drain },
	{ "group_abba_trylock", case_group_abba_trylock },
	{ "group_db_mid_pass", case_group_db_mid_pass },
	{ "group_db_off", case_group_db_off },
	{ "group_db_burst_k2", case_group_db_burst_k2 },
	{ "group_db_exact", case_group_db_exact },
	{ "group_db_raw_flush_disp", case_group_db_raw_flush_disp },
	{ "group_lock_owner_dead", case_group_lock_owner_dead },
	{ "group_free_refused_flag_kept", case_group_free_refused_flag_kept },
	{ "group_db_round_robin", case_group_db_round_robin },
	{ "group_db_exact_counts", case_group_db_exact_counts },
	{ "group_db_exact_counts_k2", case_group_db_exact_counts_k2 },
	{ "group_db_budget_max", case_group_db_budget_max },
	{ "group_db_partial_round_ends", case_group_db_partial_round_ends },
	{ "group_db_end_once", case_group_db_end_once },
	{ "fast_read", case_fast_read },
	{ "fast_disqualifiers", case_fast_disqualifiers },
	{ "fast_mixed", case_fast_mixed },
	{ "fast_error_retry_echo", case_fast_error_retry },
	{ "fast_error_dnr_release", case_fast_error_dnr },
	{ "fast_fua_lr", case_fast_flags },
	{ "fast_prp_list", case_fast_prp_list },
	{ "fast_credits_queue", case_fast_credits },
	{ "fast_null_cb", case_fast_null_cb },
	{ "fast_closed_private_walk", case_fast_closed_private },
	{ "fast_closed_shared_walk", case_fast_closed_shared },
	{ "fast_removed_member", case_fast_removed_member },
	{ "fast_group_pass", case_fast_group_pass },
	{ "fast_lifecycle", case_fast_lifecycle },
	{ "fast_lost_dv19", case_fast_lost },
	{ "fast_closed_active_route", case_fast_closed_active_route },
	{ "fast_lba64", case_fast_lba64 },
	{ "fast_closed_flushing_route", case_fast_closed_flushing_route },
	{ "timeout_notice", case_timeout_notice },
	{ "timeout_after_connect", case_timeout_after_connect },
	{ "timeout_not_ready", case_timeout_not_ready },
	{ "abort_cookie_fast", case_abort_cookie_fast },
	{ "abort_request", case_abort_request },
	{ "abort_no_match", case_abort_no_match },
	{ "abort_queued", case_abort_queued },
	{ "abort_tag_from_timeout", case_abort_tag },
	{ "abort_control_credits", case_abort_credits },
	{ "disconnect_inflight", case_disconnect_inflight },
	{ "disconnect_parked", case_disconnect_parked },
	{ "detach_retry_pending", case_detach_retry_pending },
	{ "route_reuse_gen", case_route_reuse },
	{ "abort_reqs_removed", case_abort_reqs_removed },
	{ "closed_controls_shared", case_closed_controls_shared },
	{ "reset_group_deferred", case_reset_group_deferred },
	{ "reset_free_after_disable", case_reset_free_after_disable },
	{ "reset_free_after_disable_sh", case_reset_free_after_disable_shared },
	{ "reset_reconnect_private", case_reset_reconnect_private },
	{ "dv19_situations", case_dv19_situations },
	{ "reset_redefer_nested", case_reset_redefer_nested },
	{ "walk_clamp_stale_lap", case_walk_clamp },
	{ "dv19_drain_unfetched", case_dv19_drain_unfetched },
	{ "dv19_drain_unfetched_sh", case_dv19_drain_unfetched_shared },
	{ "dv19_rejoin_unfetched", case_dv19_rejoin_unfetched },
	{ "reset_free_before_disable", case_reset_free_before_disable },
	{ "reset_free_before_dis_sh", case_reset_free_before_disable_shared },
	{ "reset_free_residual", case_reset_free_residual },
	{ "abort_issue_gone_route", case_abort_issue_gone_route },
	{ "abort_end_marked_pending", case_abort_end_marked_pending },
	{ "abort_tag_flushing", case_abort_tag_flushing },
	{ "reset_redefer_owner_only", case_reset_redefer_owner_only },
	{ "raw_sgl_prp", case_raw_sgl_prp },
	{ "raw_retry", case_raw_retry },
	{ "raw_bad_payload", case_raw_bad_payload },
	{ "iterate_requests", case_iterate_requests },
	{ "ctx_region_sizes", case_ctx_sizes },
	{ "ctx_region_spill_e2e", case_ctx_spill_e2e },
	{ "rejoin_lost_free_private", case_rejoin_lost_free_private },
	{ "rejoin_lost_free_shared", case_rejoin_lost_free_shared },
	{ "equal_credit_join", case_equal_credit_join },
	{ "raw_hw_sgl_vs_stock", case_raw_hw_sgl_vs_stock },
	{ "raw_sgl_flags_vs_stock", case_raw_sgl_flags_vs_stock },
	{ "rejoin_lost_shared_owed", case_rejoin_lost_shared_owed },
	{ "s2_init", case_s2_init },
	{ "s2_group_poll", case_s2_group },
	{ "s2_retry_same_cid", case_s2_retry },
	{ "s2_cookie_timeout", case_s2_timeout },
	{ "s2_reset_real_path", case_s2_reset },
	{ "s2_late_abort", case_s2_late_abort },
	{ "s2_delete_inflight", case_s2_delete_inflight },
	{ "iau_tile_bench", case_bench },
	{ "s2_stray_cqe", case_s2_stray_cqe },
	{ "s2_fail_report_once", case_s2_fail_report_once },
	{ "s2_delete_reset_disable", case_s2_delete_reset_disable },
	{ "cb_cache_inline", case_cb_cache_inline },
	{ "cb_cache_rerun", case_cb_cache_rerun },
	{ "desc_nt_rerun", case_desc_nt_rerun },
};
#define NCASES ((int)(sizeof(g_cases) / sizeof(g_cases[0])))

/* 138: every tile case again with SPDK_IAU_CB_CACHE=1 (P14 Fix B), each in its own child (the library reads the env
 * once per process): the request-backed completions inline and cold (errors, retries, injection, RAW, groups), and
 * the abort, FLUSH / delete, R_DETACHED and CLOSED-walk paths that meet the index form; the same callbacks once each
 * with their own arguments (io_cb), the same counts, no index leaked (check_idle). Not knob cases: the configuration
 * rules' case, the S2 cases and the bench (cb_cache needs SPDK_IAU_TILE=1) and the Fix B cases themselves */
static void
case_cb_cache_rerun(void)
{
	int i, ran = 0, bad = 0;

	setenv("SPDK_IAU_CB_CACHE", "1", 1);
	for (i = 0; i < NCASES; i++) {
		const char *n = g_cases[i].name;

		if (strcmp(n, "refusals_connect_guard") == 0 || strcmp(n, "iau_tile_bench") == 0 ||
		    strncmp(n, "s2_", 3) == 0 || strncmp(n, "cb_cache_", 9) == 0) {
			continue;
		}
		ran++;
		if (run_child(g_cases[i].fn) != 0) {
			printf("    cb_cache: case %d %s FAIL\n", i + 1, n);
			bad++;
		}
	}
	printf("    cb_cache: %d cases rerun, %d failed\n", ran, bad);
	CHECK(bad == 0 && ran >= 120);
}

/* 139's first child: SPDK_IAU_DESC_NT=1 (and SPDK_IAU_FIX_FWD=1) install the levers' submit op, not the knob-off one,
 * and its IO-kind descriptors are Fix C's streaming stores: they write d3 / d7 (0), which the plain stores never
 * write (poisoned first) */
static void
desc_nt_stores(void)
{
	__typeof__(g_ops.qpair_submit_request) off;
	struct spdk_nvme_qpair *qp;
	struct nvme_iau_ring *r;
	uint64_t *s;
	uint32_t i, want;

	unsetenv("SPDK_IAU_DESC_NT");
	setup(NULL, false);
	off = g_ops.qpair_submit_request;
	setenv("SPDK_IAU_FIX_FWD", "1", 1);
	setup_ops();
	CHECK(g_nvme_iau_cfg.fix_fwd == 1 && g_ops.qpair_submit_request != off);
	unsetenv("SPDK_IAU_FIX_FWD");
	setenv("SPDK_IAU_DESC_NT", "1", 1);
	setup_ops();
	CHECK(g_nvme_iau_cfg.desc_nt == 1 && g_nvme_iau_cfg.fix_fwd == 0 && g_ops.qpair_submit_request != off);
	qp = make_qpair(1, false);
	r = IQ(qp)->ring;
	want = g_cb_total + 64;
	for (i = 0; i < 64; i++) {
		s = (uint64_t *)(r->d + (size_t)r->d_tail * r->stride);
		s[3] = s[7] = 0x5A5A5A5A5A5A5A5Aull;
		CHECK(submit_io(qp, i, K_READ) == 0);
		CHECK(s[3] == 0 && s[7] == 0 && s[6] == (uintptr_t)g_io[i].req);
	}
	pump(qp, want);
	for (i = 0; i < 64; i++) {
		CHECK(g_io[i].ncb == 1 && !spdk_nvme_cpl_is_error(&g_io[i].cpl));
	}
	check_idle(qp);
	finish(qp, 1);
}

/* 139: every tile case again with SPDK_IAU_DESC_NT=1 (P14 Fix C, streaming descriptor stores), each in its own child:
 * the descriptors read back identical to the plain path (the cases compare the engine's view), every IO completes once.
 * Not the 48 B case (the knob is refused there) */
static void
case_desc_nt_rerun(void)
{
	int i, ran = 0, bad = 0;

	setenv("SPDK_IAU_DESC_NT", "1", 1);
	CHECK(run_child(desc_nt_stores) == 0);
	for (i = 0; i < NCASES; i++) {
		const char *n = g_cases[i].name;

		if (strcmp(n, "refusals_connect_guard") == 0 || strcmp(n, "iau_tile_bench") == 0 ||
		    strcmp(n, "stride48") == 0 ||
		    strncmp(n, "s2_", 3) == 0 || strncmp(n, "cb_cache_", 9) == 0 || strncmp(n, "desc_nt_", 8) == 0) {
			continue;
		}
		ran++;
		if (run_child(g_cases[i].fn) != 0) {
			printf("    desc_nt: case %d %s FAIL\n", i + 1, n);
			bad++;
		}
	}
	printf("    desc_nt: %d cases rerun, %d failed\n", ran, bad);
	CHECK(bad == 0 && ran >= 120);
}

int
main(int argc, char **argv)
{
	int i, pass = 0, only = argc > 1 ? atoi(argv[1]) : 0;
	int ran = 0;

	setvbuf(stdout, NULL, _IOLBF, 0);
	printf("iau_tile_abi harness: %s build, asserts %s\n",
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
	printf("iau_tile_abi: %d/%d PASS\n", pass, ran);
	return pass == ran && ran > 0 ? 0 : 1;
}
