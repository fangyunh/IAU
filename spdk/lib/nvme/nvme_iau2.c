/*   SPDX-License-Identifier: BSD-3-Clause
 *   IAU2 host driver (nvme_iau2.h has the model; the contract is spdk/include/spdk_internal/iau2_abi.h): selection,
 *   drive numbering, window queues, attach and detach (Task 10), submit and poll (Task 11), the request path (Task 12).
 */

#include "nvme_iau2.h"
#include "nvme_iau.h"
#include "nvme_text_pad.h"
#include "spdk/vfio_user_pci.h"

NVME_TEXT_PAD64();	/* an object new to C_SRCS: everything linked after it keeps its 64 B phase */
#ifdef __CET__
#define NVME_IAU2_ENDBR	"\tendbr64\n"	/* the asm entries below */
#else
#define NVME_IAU2_ENDBR	""
#endif

uint32_t g_nvme_iau2_detach_us = NVME_IAU2_DETACH_US;
static struct spdk_nvme_transport_ops g_iau2_stock;	/* the table nvme_iau2_select_ops() replaced: forwarding */
/* drives and core ids of this process; taken inside a controller's lock (connect), never the other way round.
 * Recursive: a failure (nvme_ctrlr_fail()) can reach the admin hook from inside the window queue creation's admin wait,
 * which runs with it held (Task 12c review) */
static pthread_mutex_t g_iau2_lock = PTHREAD_RECURSIVE_MUTEX_INITIALIZER_NP;
static struct nvme_iau2_drive {
	struct spdk_nvme_ctrlr	*ctrlr;		/* NULL: removed */
	volatile uint8_t	*page;		/* BAR0 + IAU2_BAR0_PAGE_OFFSET */
	bool			queues;		/* its window queues are created (false again from a reset or failure) */
	uint32_t		nsid, bs;	/* the namespace it serves (0: none) and its block size */
	/* Task 12c (nvme_iau2.h): a controller reset or failure */
	uint16_t		qid[IAU2_QUEUES_PER_DRIVE];	/* its window queues' qids (0: never created), kept */
	uint8_t			rst;		/* IAU2_RST_*; read without the lock by the resends */
	uint8_t			todo;		/* IAU2_DO_*: drive commands to send */
	uint16_t		st_io, st_held;	/* native SPDK's statuses: IOs the IAU holds, IOs the host holds */
	struct nvme_iau2_att	*by;		/* where its DRIVE_DOWN went (the next command goes there too) */
	uint32_t		epoch;		/* follow-up commands so far: each attachment acts once per one */
	uint8_t			ekind;		/* the last one's IAU2_EK_* */
} g_iau2_drive[NVME_IAU2_DRIVES];
enum { IAU2_RST_UP, IAU2_RST_DOWN, IAU2_RST_DEAD };	/* a reset in progress: held; failed: ended */
#define IAU2_DO_DOWN	1u
#define IAU2_DO_FINAL	2u	/* DRIVE_RETRY_ALL / DRIVE_GIVEUP_ALL once the queues exist again; dead: GIVEUP_ALL */
#define IAU2_EK_GIVEUP	1u	/* a give-up: held IOs ended, queued requests aborted */
#define IAU2_EK_RESET	2u	/* after a reset: the qpairs' own (deleted) queues' trackers aborted, as PCIe's re-enable */
static uint32_t g_iau2_rst_gen;	/* moved at every reset event: the stock passes look */
#define IAU2_ST(sc, dnr)	((uint16_t)((sc) << 1 | (dnr) << 15))	/* a generic status field, phase clear */
/* shortcut: drive numbers are handed out once (construct order, never reused: the target keeps drive d's endpoint
 * for its life), so at most NVME_IAU2_DRIVES controller constructs per process, and a second host process against the
 * same target must list its controllers in the same order. With SPDK_IAU2_INSTANCES = m > 1 (Task 14d step 4) a
 * controller waits in g_iau2_pend until its first IAU2 connect numbers it (iau2_inst_drive()); then g_iau2_ndrives is
 * 1 + the highest number given (the numbers below it may be free) */
static uint32_t g_iau2_ndrives;
static struct {
	struct spdk_nvme_ctrlr	*ctrlr;	/* NULL: free */
	volatile uint8_t	*page;
} g_iau2_pend[NVME_IAU2_DRIVES];	/* m > 1: constructed controllers without a drive number yet */
static uint64_t g_iau2_dused;	/* m > 1: drive numbers given (bit d), never again */
static uint32_t g_iau2_cores;	/* core ids in use, bit n */
static struct nvme_iau2_att *g_iau2_att[IAU2_REG_MAX_CORES];	/* core id -> its attachment (its list callback's) */

/* a record's bytes 8-15 (cdw0, status, cb_idx, flags) as one word, the way the engine stores position 0 */
typedef uint64_t __attribute__((may_alias)) iau2_word;
#define IAU2_W_FLAGS(w)	((uint8_t)((w) >> 56))

SPDK_STATIC_ASSERT(offsetof(struct nvme_iau2_pg, pg.group) == 0, "the stock destroy frees the group");
SPDK_STATIC_ASSERT(IAU2_REG_MAX_CORES <= 32 && NVME_IAU2_DRIVES <= 64, "core and drive masks");
SPDK_STATIC_ASSERT(offsetof(struct iau2_rec, cdw0) == 8 && offsetof(struct iau2_rec, flags) == 15, "record word");
SPDK_STATIC_ASSERT(offsetof(struct nvme_iau2_att, rhead) < 64, "the submit and poll cursors share the first line");
/* nvme_iau2_rw(): op = 3 - opc for the entries' READ / WRITE, flags = io_flags >> 30 */
SPDK_STATIC_ASSERT(SPDK_NVME_OPC_READ == 2 && SPDK_NVME_OPC_WRITE == 1 && IAU2_OP_READ == 1 && IAU2_OP_WRITE == 2,
		   "op = 3 - opc");
SPDK_STATIC_ASSERT((uint32_t)IAU2_F_FUA << 30 == SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS &&
		   (uint32_t)IAU2_F_LIMITED_RETRY << 30 == SPDK_NVME_IO_FLAGS_LIMITED_RETRY, "flags = io_flags >> 30");
SPDK_STATIC_ASSERT(NVME_MAX_SGL_DESCRIPTORS <= NVME_IAU2_LIST_ENTRIES &&
		   NVME_IAU2_LIST_ENTRIES * sizeof(struct spdk_nvme_sgl_descriptor) == 4096, "a stock-split child fits a list page");
SPDK_STATIC_ASSERT((IAU2_REC_LINES & (IAU2_REC_LINES - 1)) == 0 && (IAU2_DESC_LINES & (IAU2_DESC_LINES - 1)) == 0,
		   "ring sizes: powers of two, so the 32-bit counts index them across their wrap");

/* as nvme_iau.c reads the old Mode C/D/E switches: a leading '1'; SPDK_IAU_ENGINE: exactly "1" */
static bool
iau2_env(const char *name, bool first_char)
{
	const char *v = getenv(name);

	return v != NULL && (first_char ? v[0] == '1' : strcmp(v, "1") == 0);
}

int
nvme_iau2_cfg_check(const struct nvme_iau_cfg *c, char *err, size_t errlen)
{
	const char *wg = getenv("SPDK_PERF_WORKER_GROUP");

	if (c->tile || c->s2) {
		snprintf(err, errlen, "SPDK_IAU2=1 excludes SPDK_IAU_TILE=1 and SPDK_IAU_S2=1 (the old IAU host interfaces)");
		return -EINVAL;
	}
	if (iau2_env("SPDK_UNCORE_MODE_C", true) || iau2_env("SPDK_UNCORE_MODE_D", true) ||
	    iau2_env("SPDK_UNCORE_MODE_E", true) || iau2_env("SPDK_IAU_ENGINE", false)) {
		snprintf(err, errlen, "SPDK_IAU2=1 runs alone: unset SPDK_UNCORE_MODE_C, SPDK_UNCORE_MODE_D, "
			 "SPDK_UNCORE_MODE_E and SPDK_IAU_ENGINE");
		return -EINVAL;
	}
	if (wg == NULL || wg[0] == '\0' || strtoll(wg, NULL, 10) != 1) {	/* as perf.c main() parses it */
		snprintf(err, errlen, "SPDK_IAU2=1 needs SPDK_PERF_WORKER_GROUP=1 (one IAU2 attachment per poll group, "
			 "one poll group per perf worker)");
		return -EINVAL;
	}
	return 0;
}

int
nvme_iau2_ctrlr_add(struct spdk_nvme_ctrlr *ctrlr, struct vfio_device *dev)
{
	volatile void *page;
	uint32_t d;
	int rc = 0;

	if (!g_nvme_iau_cfg.iau2) {
		return 0;
	}
	page = spdk_vfio_user_get_bar_addr(dev, 0, IAU2_BAR0_PAGE_OFFSET, IAU2_BAR0_PAGE_SIZE);
	if (page == NULL) {
		SPDK_ERRLOG("IAU2: %s: BAR0+0x%x (the IAU2 page) is not mappable: a target without IAU2?\n",
			    ctrlr->trid.traddr, IAU2_BAR0_PAGE_OFFSET);
		return -ENXIO;
	}
	pthread_mutex_lock(&g_iau2_lock);
	if (g_nvme_iau_cfg.iau2_instances > 1) {	/* numbered at its first IAU2 connect */
		for (d = 0; d < NVME_IAU2_DRIVES && g_iau2_pend[d].ctrlr != NULL; d++) {
		}
		if (d == NVME_IAU2_DRIVES) {
			SPDK_ERRLOG("IAU2: %s: %u controllers already wait for a drive number\n", ctrlr->trid.traddr,
				    NVME_IAU2_DRIVES);
			rc = -ENOSPC;
		} else {
			g_iau2_pend[d].ctrlr = ctrlr;
			g_iau2_pend[d].page = page;
		}
	} else if (g_iau2_ndrives == NVME_IAU2_DRIVES) {
		SPDK_ERRLOG("IAU2: %s: all %u drive numbers are taken\n", ctrlr->trid.traddr, NVME_IAU2_DRIVES);
		rc = -ENOSPC;
	} else {
		g_iau2_drive[g_iau2_ndrives].ctrlr = ctrlr;
		g_iau2_drive[g_iau2_ndrives].page = page;
		g_iau2_ndrives++;
	}
	pthread_mutex_unlock(&g_iau2_lock);
	return rc;
}

static struct nvme_iau2_drive *
iau2_drive_of(const struct spdk_nvme_ctrlr *ctrlr)
{
	uint32_t d;

	for (d = 0; d < g_iau2_ndrives; d++) {
		if (g_iau2_drive[d].ctrlr == ctrlr) {
			return &g_iau2_drive[d];
		}
	}
	return NULL;
}

void
nvme_iau2_ctrlr_remove(struct spdk_nvme_ctrlr *ctrlr)
{
	struct nvme_iau2_drive *dr;
	uint32_t d;

	pthread_mutex_lock(&g_iau2_lock);
	dr = iau2_drive_of(ctrlr);
	if (dr != NULL) {
		memset(dr, 0, sizeof(*dr));
	}
	for (d = 0; d < NVME_IAU2_DRIVES; d++) {
		if (g_iau2_pend[d].ctrlr == ctrlr) {
			g_iau2_pend[d].ctrlr = NULL;
		}
	}
	pthread_mutex_unlock(&g_iau2_lock);
}

/* one admin command through the stock path, waited for */
static int
iau2_admin(struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_cmd *cmd)
{
	struct nvme_completion_poll_status *st = calloc(1, sizeof(*st));
	int rc;

	if (st == NULL) {
		return -ENOMEM;
	}
	rc = spdk_nvme_ctrlr_cmd_admin_raw(ctrlr, cmd, NULL, 0, nvme_completion_poll_cb, st);
	if (rc == 0 && nvme_wait_for_adminq_completion(ctrlr, st, false) != 0) {
		SPDK_ERRLOG("IAU2: %s: admin opc 0x%x qid %u failed: sct %u sc %u%s\n", ctrlr->trid.traddr, cmd->opc,
			    cmd->cdw10_bits.create_io_q.qid, st->cpl.status.sct, st->cpl.status.sc,
			    st->timed_out ? " (timed out)" : "");
		rc = -EIO;
	}
	if (!st->timed_out) {
		free(st);
	}
	return rc;
}

/* The namespace drive d serves (the target's: the subsystem's first) is the drive's when a descriptor can carry its
 * IOs (no metadata, no protection information): the request path serves it; the request-free submit too when it has
 * no stripe to split at and a count that fits 16 bits. Read at every window queue creation, so again after a reset
 * (Task 12c); every active namespace's mark is cleared first. shortcut: a namespace changed without a reset (format,
 * AER) keeps it until the next one */
/* no namespace of the drive's controller marked, the drive serving none: its IOs take the stock bodies */
static void
iau2_unmark_ns(struct nvme_iau2_drive *dr)
{
	struct spdk_nvme_ns *ns;
	uint32_t nsid;

	dr->nsid = dr->bs = 0;
	for (nsid = spdk_nvme_ctrlr_get_first_active_ns(dr->ctrlr); nsid != 0;
	     nsid = spdk_nvme_ctrlr_get_next_active_ns(dr->ctrlr, nsid)) {
		ns = spdk_nvme_ctrlr_get_ns(dr->ctrlr, nsid);
		if (ns != NULL) {
			ns->iau2_drive1 = 0;
		}
	}
}

static void
iau2_mark_ns(struct nvme_iau2_drive *dr, uint32_t d)
{
	struct spdk_nvme_ns *ns;

	iau2_unmark_ns(dr);
	ns = spdk_nvme_ctrlr_get_ns(dr->ctrlr, spdk_nvme_ctrlr_get_first_active_ns(dr->ctrlr));
	if (ns == NULL || ns->md_size != 0 || ns->pi_type != 0 || ns->extended_lba_size != ns->sector_size) {
		SPDK_NOTICELOG("IAU2: %s: drive %u: no namespace, or it has metadata or protection: every IO takes the stock "
			       "path (declined=)\n", dr->ctrlr->trid.traddr, d);
		return;
	}
	dr->nsid = ns->id;
	dr->bs = ns->sector_size;
	if (ns->sectors_per_stripe != 0 || ns->sectors_per_max_io > 65536) {
		SPDK_NOTICELOG("IAU2: %s: drive %u: a stripe or a transfer beyond 65536 blocks: its reads and writes take the "
			       "request path (the stock split)\n", dr->ctrlr->trid.traddr, d);
		return;
	}
	ns->iau2_drive1 = (uint8_t)(d + 1);
}

/* Drive d's window queues (the target's iau2_face_check(): SQ and CQ of the same window queue, 512 entries, IEN=0,
 * one SQ on the CQ, both new). Their qids are taken once and kept (Task 12c): a reset's new free-qid table has them
 * free again, and the reconnect re-takes each active qpair's own qid, so the lowest free one could be a later
 * qpair's. shortcut: a failure leaves the drive without queues (the connect fails); deleting the queues it did
 * create is left to the controller's reset or teardown */
static int
iau2_drive_queues(struct nvme_iau2_drive *dr, uint32_t d)
{
	struct spdk_nvme_cmd cmd;
	uint32_t i, q;
	int32_t qid;
	int rc;

	for (i = 0; i < IAU2_QUEUES_PER_DRIVE; i++) {
		q = d * IAU2_QUEUES_PER_DRIVE + i;
		qid = dr->qid[i];
		if (qid == 0 && (qid = spdk_nvme_ctrlr_alloc_qid(dr->ctrlr)) < 0) {
			return -ENOSPC;
		}
		if (dr->qid[i] != 0 && dr->ctrlr->free_io_qids != NULL) {
			spdk_bit_array_clear(dr->ctrlr->free_io_qids, (uint32_t)qid);	/* taken again (past its end: a no-op) */
		}
		dr->qid[i] = (uint16_t)qid;
		memset(&cmd, 0, sizeof(cmd));
		cmd.opc = SPDK_NVME_OPC_CREATE_IO_CQ;
		cmd.cdw10_bits.create_io_q.qid = (uint16_t)qid;
		cmd.cdw10_bits.create_io_q.qsize = IAU2_QUEUE_POSITIONS - 1;
		cmd.cdw11_bits.create_io_cq.pc = 1;	/* ien 0: IAU2 queues run without interrupts */
		cmd.dptr.prp.prp1 = IAU2_CQ_ADDR(q, 0);
		rc = iau2_admin(dr->ctrlr, &cmd);
		if (rc == 0) {
			cmd.opc = SPDK_NVME_OPC_CREATE_IO_SQ;
			cmd.cdw11 = 0;
			cmd.cdw11_bits.create_io_sq.pc = 1;
			cmd.cdw11_bits.create_io_sq.cqid = (uint16_t)qid;
			cmd.dptr.prp.prp1 = IAU2_SQ_ADDR(q, 0);
			rc = iau2_admin(dr->ctrlr, &cmd);
		}
		if (rc != 0) {
			return rc;
		}
	}
	dr->queues = true;
	iau2_mark_ns(dr, d);
	return 0;
}

/* Native SPDK's statuses for the drive's IOs after a reset or (dead) a failure, read under its controller's lock
 * (nvme_iau2.h): DNR = abort_dnr (shortcut: one per drive, set when any of its qpairs has it), but 1 for an IO the IAU
 * holds on a failed controller that is not removed */
static void
iau2_rst_status(struct nvme_iau2_drive *dr, bool dead)
{
	const struct spdk_nvme_qpair *qp;
	uint8_t dnr = 0;

	TAILQ_FOREACH(qp, &dr->ctrlr->active_io_qpairs, tailq) {
		dnr |= qp->abort_dnr;
	}
	__atomic_store_n(&dr->st_io, IAU2_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, dead && !dr->ctrlr->is_removed ? 1 : dnr),
			 __ATOMIC_RELAXED);
	__atomic_store_n(&dr->st_held, IAU2_ST(SPDK_NVME_SC_ABORTED_SQ_DELETION, dnr), __ATOMIC_RELAXED);
}

/* a reset started, or (dead) the controller failed; under g_iau2_lock and the controller's lock: the drive down in the
 * host (its refused IOs held, or ended when dead), its queues to be created again, its commands to the stock passes.
 * Dead: its namespaces unmarked, so new IOs take the stock bodies, which refuse a failed controller (-ENXIO) as native
 * (Task 12c review; the next reset's re-creation marks them again) */
static void
iau2_rst_mark(struct nvme_iau2_drive *dr, bool dead)
{
	dr->queues = false;
	iau2_rst_status(dr, dead);
	if (dead) {
		iau2_unmark_ns(dr);
	}
	dr->todo = dead ? dr->todo | IAU2_DO_DOWN | IAU2_DO_FINAL : IAU2_DO_DOWN;	/* a reset's final: once re-created */
	__atomic_store_n(&dr->rst, dead ? IAU2_RST_DEAD : IAU2_RST_DOWN, __ATOMIC_RELEASE);
	__atomic_fetch_add(&g_iau2_rst_gen, 1, __ATOMIC_RELEASE);
}

static void
iau2_cb_nop(void *arg, const struct spdk_nvme_cpl *cpl)
{
}

/* the line of position pos is free or already open: the ring holds IAU2_DESC_LINES lines from the fetched count
 * (32-bit, as the engine's) */
static inline bool
iau2_room(const struct nvme_iau2_att *a)
{
	return (uint32_t)((uint32_t)(a->pos >> 1) - a->fetched) < IAU2_DESC_LINES;
}

/* record line h (a count of lines) of the ring */
static inline const struct iau2_rec *
iau2_line(const struct nvme_iau2_att *a, uint32_t h)
{
	return &a->rec[(size_t)(h % IAU2_REC_LINES) * 4];
}

/* line h is present: its position 0 VALID with the LAP of h's lap (0 on the first) */
static inline bool
iau2_present(uint64_t w, uint32_t h)
{
	return (IAU2_W_FLAGS(w) & (IAU2_RF_VALID | IAU2_RF_LAP)) ==
	       (IAU2_RF_VALID | ((h / IAU2_REC_LINES) & 1 ? IAU2_RF_LAP : 0));
}

/* The group's rings into block <core> of dr's IAU2 page, REGISTERED last (iau2_abi.h), then the probe: the target
 * refuses a bad block (core id beyond its cores, rings not mappable) without a word, so the zeroed ring's first line
 * (two empty descriptors) is announced and the core must answer with its FETCHED count in record line 0. d: dr's drive
 * number (NVME_IAU2_DRIVES: none yet). */
static int
iau2_attach(struct nvme_iau2_att *a, const struct nvme_iau2_drive *dr, uint32_t d)
{
	uint32_t c, i, m = g_nvme_iau_cfg.iau2_instances;
	volatile uint8_t *b;
	uint64_t w, end;

	for (c = 0; c < IAU2_REG_MAX_CORES && (g_iau2_cores & 1u << c); c++) {
	}
	if (m > 1 && d < NVME_IAU2_DRIVES) {	/* the lowest free id = d (mod m) first: a group made again keeps the drive's
						 * instance (Task 14d step 4 review) */
		for (i = d % m; i < IAU2_REG_MAX_CORES && (g_iau2_cores >> i & 1); i += m) {
		}
		c = i < IAU2_REG_MAX_CORES ? i : c;
	}
	if (c == IAU2_REG_MAX_CORES) {
		SPDK_ERRLOG("IAU2: all %u core ids are taken\n", IAU2_REG_MAX_CORES);
		return -EBUSY;
	}
	b = dr->page + (IAU2_REG_BASE - IAU2_BAR0_PAGE_OFFSET) + c * IAU2_REG_STRIDE;
	if (__atomic_load_n((volatile uint64_t *)(b + IAU2_REG_REGISTERED), __ATOMIC_ACQUIRE) != 0) {
		/* a live registration (another process) or one the engine has not cleared: never rewritten */
		SPDK_ERRLOG("IAU2: %s: registration block %u is in use (REGISTERED set); not attached\n",
			    dr->ctrlr->trid.traddr, c);
		return -EBUSY;
	}
	a->desc = spdk_zmalloc((size_t)IAU2_DESC_LINES * 64, 64, NULL, SPDK_ENV_NUMA_ID_ANY, SPDK_MALLOC_DMA);
	a->rec = spdk_zmalloc((size_t)IAU2_REC_LINES * 64, 64, NULL, SPDK_ENV_NUMA_ID_ANY, SPDK_MALLOC_DMA);
	a->lbuf = spdk_zmalloc((size_t)NVME_IAU2_LISTS * 4096, 4096, NULL, SPDK_ENV_NUMA_ID_ANY, SPDK_MALLOC_DMA);
	if (a->desc == NULL || a->rec == NULL || a->lbuf == NULL) {
		spdk_free(a->desc);
		spdk_free(a->rec);
		spdk_free(a->lbuf);
		a->desc = NULL;
		a->rec = NULL;
		a->lbuf = NULL;
		return -ENOMEM;
	}
	g_iau2_cores |= 1u << c;
	/* IOVA = VA on vfio-user (nvme_pcie_vtophys()) */
	*(volatile uint64_t *)(b + IAU2_REG_DESC_ADDR) = (uint64_t)(uintptr_t)a->desc;
	*(volatile uint64_t *)(b + IAU2_REG_REC_ADDR) = (uint64_t)(uintptr_t)a->rec;
	*(volatile uint32_t *)(b + IAU2_REG_DESC_LINES) = IAU2_DESC_LINES;
	*(volatile uint32_t *)(b + IAU2_REG_REC_LINES) = IAU2_REC_LINES;
	*(volatile uint32_t *)(b + IAU2_REG_CORE_ID) = c;
	*(volatile uint64_t *)(b + IAU2_REG_DOORBELL) = 0;	/* counts from 0 at each registration */
	__atomic_store_n((volatile uint64_t *)(b + IAU2_REG_REGISTERED), 1, __ATOMIC_RELEASE);
	__atomic_store_n((volatile uint64_t *)(b + IAU2_REG_DOORBELL), 2, __ATOMIC_RELEASE);	/* the probe */
	end = spdk_get_ticks() + (uint64_t)g_nvme_iau2_detach_us * spdk_get_ticks_hz() / SPDK_SEC_TO_USEC;
	while (!iau2_present(w = __atomic_load_n((iau2_word *)&a->rec[0].cdw0, __ATOMIC_ACQUIRE), 0)) {
		if (spdk_get_ticks() > end) {
			/* shortcut: the rings and the block are left as they are (an engine that maps them late must not
			 * write into freed memory); the core id stays taken, a later connect tries the next one */
			SPDK_ERRLOG("IAU2: %s: core %u: no FETCHED answer to its registration within %u us: the target refused "
				    "it (core id beyond its IAU2 cores, rings not mappable) or runs no IAU2 engine "
				    "(IAU_UNCORE_MODE=7); not attached\n", dr->ctrlr->trid.traddr, c, g_nvme_iau2_detach_us);
			spdk_free(a->lbuf);	/* no descriptor ever named it */
			a->desc = NULL;
			a->rec = NULL;
			a->lbuf = NULL;
			return -ENODEV;
		}
		spdk_delay_us(1);
	}
	if (!(IAU2_W_FLAGS(w) & IAU2_RF_FETCHED) || (uint32_t)w != 1) {
		SPDK_ERRLOG("IAU2: %s: core %u: the probe's answer is not FETCHED 1 (flags 0x%x cdw0 %u)\n",
			    dr->ctrlr->trid.traddr, c, IAU2_W_FLAGS(w), (uint32_t)w);
	}
	memset(&a->st, 0, sizeof(a->st));
	a->xinst = 0;
	a->reg = b;
	a->core = c;
	g_iau2_att[c] = a;
	a->pos = a->rung = 2;
	a->fetched = (uint32_t)w;
	a->rhead = 1;
	a->st.lines = 1;
	a->inflight = 0;
	a->ncb = 0;
	a->last_cb = iau2_cb_nop;	/* no caller passes it: the first IO looks its callback up */
	a->last_idx = 0;
	a->db_batch = g_nvme_iau_cfg.iau2_db_batch != 0 ? g_nvme_iau_cfg.iau2_db_batch : UINT32_MAX;
	a->detaching = false;
	a->req_idx1 = a->list_idx1 = 0;
	for (i = 0; i < NVME_IAU2_LISTS; i++) {
		a->lent[i] = (struct nvme_iau2_list) { .a = a, .next = i + 1 < NVME_IAU2_LISTS ? i + 2 : 0 };
	}
	a->lfree = 1;
	memset(a->lhash, 0, sizeof(a->lhash));
	a->rq.head = a->rq.n = a->wq.head = a->wq.n = 0;
	a->abort_idx1 = 0;
	memset(a->ab, 0, sizeof(a->ab));
	memset(&a->xs, 0, sizeof(a->xs));
	a->drv_idx1 = 0;
	a->in_stock = a->draining = 0;
	a->rst_gen = g_iau2_rst_gen - 1;	/* its first stock pass looks (the connect that attaches it may have just
						 * raised it; under g_iau2_lock, as every change of it and of the epochs) */
	for (i = 0; i < NVME_IAU2_DRIVES; i++) {
		a->epoch[i] = g_iau2_drive[i].epoch;	/* no IO of this core was held at the give-ups before */
	}
	return 0;
}

/* The doorbell: the line padded with an empty descriptor (the engine fetches whole lines; an announced line is never
 * written again), the cumulative position count, then the modelled cost c (SPDK_DB_COST_IAU_NS). */
static inline void
iau2_doorbell(struct nvme_iau2_att *a)
{
	uint64_t p = a->pos;

	if (p != a->rung) {
		if (p & 1) {
			a->desc[p % (2 * IAU2_DESC_LINES)].w0 = IAU2_OP_NONE;
			a->pos = ++p;
		}
		__atomic_store_n((volatile uint64_t *)(a->reg + IAU2_REG_DOORBELL), p, __ATOMIC_RELEASE);
		a->rung = p;
		a->st.doorbells++;
		nvme_db_cost(g_nvme_db_cost_iau_ticks);
	}
}

/* IAU2_STATS and DETACH (once), then the rings are freed when REGISTERED reads 0. -EBUSY: no free ring line for the
 * DETACH (nothing sent); -ETIMEDOUT: no 0 within g_nvme_iau2_detach_us, the rings are kept (a later call waits
 * again). */
static int
iau2_detach(struct nvme_iau2_att *a)
{
	uint64_t end;
	uint32_t d;

	if (!a->detaching) {
		if (!iau2_room(a)) {
			SPDK_ERRLOG("IAU2: core %u: no free descriptor line for the DETACH (%" PRIu64 " written, %u fetched)\n",
				    a->core, (a->pos + 1) / 2, a->fetched);
			return -EBUSY;
		}
		fprintf(stderr, "IAU2_STATS submitted=%" PRIu64 " records=%" PRIu64 " busy=%" PRIu64 " exc=%" PRIu64
			" doorbells=%" PRIu64 " lines=%" PRIu64 " cb_fallback=%" PRIu64 " core=%u declined=%" PRIu64 " req=%"
			PRIu64 " split_children=%" PRIu64 " fused=%" PRIu64 " resent=%" PRIu64 " retries=%" PRIu64
			" giveups=%" PRIu64 " aborts=%" PRIu64 " cancelled=%" PRIu64 " drvcmds=%" PRIu64 " ended=%" PRIu64
			" xinst=%" PRIu64 " refused_inflight=%" PRIu64 " refused_room=%" PRIu64 " queued_max=%" PRIu64 " refused_free=%" PRIu64 "\n",
			a->st.submitted, a->st.records, a->st.busy, a->st.exc, a->st.doorbells, a->st.lines, a->st.cb_fallback,
			a->core, a->st.declined, a->st.req, a->st.split_children, a->st.fused, a->xs.resent, a->xs.retries,
			a->xs.giveups, a->xs.aborts, a->xs.cancelled, a->xs.drvcmds, a->xs.ended, a->xinst,
			a->xs.refused_inflight, a->xs.refused_room, a->xs.queued_max, a->xs.refused_free);
		a->desc[a->pos++ % (2 * IAU2_DESC_LINES)] = (struct iau2_desc) { .w0 = IAU2_OP_DETACH };
		if (a->pos & 1) {
			a->desc[a->pos++ % (2 * IAU2_DESC_LINES)] = (struct iau2_desc) { .w0 = IAU2_OP_NONE };
		}
		__atomic_store_n((volatile uint64_t *)(a->reg + IAU2_REG_DOORBELL), a->pos, __ATOMIC_RELEASE);
		a->rung = a->pos;
		a->detaching = true;
	}
	end = spdk_get_ticks() + (uint64_t)g_nvme_iau2_detach_us * spdk_get_ticks_hz() / SPDK_SEC_TO_USEC;
	while (__atomic_load_n((volatile uint64_t *)(a->reg + IAU2_REG_REGISTERED), __ATOMIC_ACQUIRE) != 0) {
		if (spdk_get_ticks() > end) {
			SPDK_ERRLOG("IAU2: core %u: REGISTERED still set %u us after its DETACH; the rings are kept\n", a->core,
				    g_nvme_iau2_detach_us);
			return -ETIMEDOUT;
		}
		spdk_delay_us(1);
	}
	spdk_free(a->desc);
	spdk_free(a->rec);
	spdk_free(a->lbuf);
	a->desc = NULL;
	a->rec = NULL;
	a->lbuf = NULL;
	a->reg = NULL;
	a->detaching = false;
	g_iau2_att[a->core] = NULL;
	g_iau2_cores &= ~(1u << a->core);
	for (d = 0; d < NVME_IAU2_DRIVES; d++) {	/* its DRIVE_DOWNs were answered (no IO in flight): any core next */
		if (g_iau2_drive[d].by == a) {
			g_iau2_drive[d].by = NULL;
		}
	}
	return 0;
}

static struct spdk_nvme_transport_poll_group *
iau2_pg_create(void)
{
	struct nvme_iau2_pg *w = aligned_alloc(64, sizeof(*w));	/* free()d by the stock destroy */

	if (w == NULL) {
		return NULL;
	}
	memset(w, 0, sizeof(*w));
	return &w->pg.group;
}

/* SPDK_IAU2_INSTANCES = m > 1 (Task 14d step 4), under g_iau2_lock at an IAU2 connect on ctrlr (*dr: its drive, or
 * NULL while it waits for a number): the group attaches first (its core id, one = d (mod m) when the drive has its
 * number d and one is free), then the controller gets its drive
 * number at its first IAU2 connect, the lowest never given d = core (mod m), so the target's instance d mod m serves
 * both. 1: the drive is another instance's (a later group's qpair on it stays stock); 0 (*dr set; NULL: not a drive of
 * this process) or a negative errno. */
static int
iau2_inst_drive(struct nvme_iau2_att *a, struct spdk_nvme_ctrlr *ctrlr, struct nvme_iau2_drive **dr)
{
	uint32_t m = g_nvme_iau_cfg.iau2_instances, d, p;
	struct nvme_iau2_drive tmp = { .ctrlr = ctrlr };
	int rc;

	for (p = 0; *dr == NULL && p < NVME_IAU2_DRIVES && g_iau2_pend[p].ctrlr != ctrlr; p++) {
	}
	if (*dr == NULL && p == NVME_IAU2_DRIVES) {
		return 0;
	}
	tmp.page = *dr != NULL ? (*dr)->page : g_iau2_pend[p].page;
	if (a->desc == NULL &&
	    (rc = iau2_attach(a, &tmp, *dr != NULL ? (uint32_t)(*dr - g_iau2_drive) : NVME_IAU2_DRIVES)) != 0) {
		return rc;
	}
	if (*dr == NULL) {
		for (d = a->core % m; d < NVME_IAU2_DRIVES && (g_iau2_dused >> d & 1); d += m) {
		}
		if (d >= NVME_IAU2_DRIVES) {
			SPDK_ERRLOG("IAU2: %s: no drive number = core %u (mod %u) left\n", ctrlr->trid.traddr, a->core, m);
			return -ENOSPC;
		}
		g_iau2_dused |= 1ull << d;
		g_iau2_drive[d].ctrlr = ctrlr;
		g_iau2_drive[d].page = tmp.page;
		g_iau2_pend[p].ctrlr = NULL;
		g_iau2_ndrives = d + 1 > g_iau2_ndrives ? d + 1 : g_iau2_ndrives;
		*dr = &g_iau2_drive[d];
	}
	return (uint32_t)(*dr - g_iau2_drive) % m != a->core % m;
}

/* An IO qpair: its drive's window queues (first qpair of the controller), its group's attachment (the group's first),
 * then the stock connect (its own queue); IAU2 only once that succeeded. m > 1: iau2_inst_drive() first; a qpair of
 * another instance's drive is a stock qpair of the group (counted, xinst=). */
static int
iau2_connect_qpair(struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_qpair *qpair)
{
	struct nvme_iau2_att *a;
	struct nvme_iau2_drive *dr;
	uint32_t d = 0;
	int rc = 0;

	if (nvme_qpair_is_admin_queue(qpair)) {
		return g_iau2_stock.ctrlr_connect_qpair(ctrlr, qpair);
	}
	if (qpair->poll_group == NULL) {
		SPDK_ERRLOG("IAU2: %s: qpair %u is in no poll group (SPDK_IAU2=1 serves poll-group qpairs, "
			    "SPDK_PERF_WORKER_GROUP=1)\n", ctrlr->trid.traddr, qpair->id);
		return -EINVAL;
	}
	a = &SPDK_CONTAINEROF(qpair->poll_group, struct nvme_iau2_pg, pg.group)->att;
	pthread_mutex_lock(&g_iau2_lock);
	dr = iau2_drive_of(ctrlr);
	if (g_nvme_iau_cfg.iau2_instances > 1 && (rc = iau2_inst_drive(a, ctrlr, &dr)) > 0) {
		pthread_mutex_unlock(&g_iau2_lock);
		a->xinst++;
		a->stock = 1;	/* the stock pass completes its connect and its IOs */
		return g_iau2_stock.ctrlr_connect_qpair(ctrlr, qpair);
	}
	if (rc != 0) {
	} else if (dr == NULL) {
		SPDK_ERRLOG("IAU2: %s: not a drive of this process\n", ctrlr->trid.traddr);
		rc = -ENODEV;
	} else {
		d = (uint32_t)(dr - g_iau2_drive);
		if (!dr->queues && (rc = iau2_drive_queues(dr, d)) == 0 && dr->rst != IAU2_RST_UP) {
			/* a reset's reconnect (Task 12c): its final command can go (a DRIVE_DOWN first if its start was
			 * not seen, after a failure) */
			iau2_rst_status(dr, false);
			dr->todo |= (dr->rst == IAU2_RST_DEAD ? IAU2_DO_DOWN : 0) | IAU2_DO_FINAL;
			__atomic_store_n(&dr->rst, IAU2_RST_DOWN, __ATOMIC_RELEASE);
			__atomic_fetch_add(&g_iau2_rst_gen, 1, __ATOMIC_RELEASE);
		}
		if (rc == 0 && a->desc == NULL) {
			rc = iau2_attach(a, dr, d);
		}
	}
	pthread_mutex_unlock(&g_iau2_lock);
	if (rc == 0) {
		rc = g_iau2_stock.ctrlr_connect_qpair(ctrlr, qpair);
	}
	if (rc != 0) {
		return rc;
	}
	qpair->iau_kind = NVME_IAU_KIND_IAU2;
	qpair->iau2 = 1;
	a->stock = 1;	/* the stock pass completes the (async) connect */
	a->db_now |= !nvme_pcie_qpair(qpair)->flags.delay_cmd_submit;
	if (!(a->drives & 1ull << d)) {
		a->drives |= 1ull << d;
		/* its next stock pass looks: a drive command pending for d waits for an attachment using d */
		a->rst_gen = __atomic_load_n(&g_iau2_rst_gen, __ATOMIC_ACQUIRE) - 1;
		fprintf(stderr, "IAU2_ATTACH core=%u drives=%u\n", a->core, (unsigned)__builtin_popcountll(a->drives));
	}
	return 0;
}

static int iau2_rw_slow(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, void *metadata,
			uint64_t lba, uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t opc,
			uint32_t io_flags, uint16_t apptag_mask, uint16_t apptag);

static int __attribute__((noinline))
iau2_doorbell_now(struct nvme_iau2_att *a)
{
	iau2_doorbell(a);
	return 0;
}

/*
 * The submit (D-024): no request object. Taken at once when its namespace is its drive's, it has no metadata, only
 * FUA / LIMITED_RETRY flags, 1 to sectors_per_max_io blocks, a 4 B aligned buffer and the last callback (one test
 * of all); else iau2_rw_slow() (a sibcall: the callback table, or the stock body). -ENOMEM at the in-flight bound or
 * without ring room. Four stores; the doorbell waits for the batch end (the poll), unless a qpair of the group runs
 * without delay_cmd_submit. The checks only read, so the twelve arguments stay where the sibcall needs them.
 */
int
nvme_iau2_rw(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, void *metadata, uint64_t lba,
	     uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t opc, uint32_t io_flags,
	     uint16_t apptag_mask, uint16_t apptag)
{
	struct nvme_iau2_att *a = &SPDK_CONTAINEROF(qpair->poll_group, struct nvme_iau2_pg, pg.group)->att;
	uint32_t drive1 = ns->iau2_drive1;
	uint64_t pos;
	struct iau2_desc *d;

	if (spdk_unlikely((((uintptr_t)metadata | ((uintptr_t)buffer & 3) | (io_flags & ~NVME_IAU2_IO_FLAGS)) != 0) |
			  (drive1 == 0) | (lba_count - 1u >= ns->sectors_per_max_io) | (cb_fn != a->last_cb))) {
		return iau2_rw_slow(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags, apptag_mask,
				    apptag);
	}
	pos = a->pos;
	if (spdk_unlikely(a->inflight >= NVME_IAU2_MAX_INFLIGHT || !iau2_room(a))) {
		a->xs.refused_free++;
		return -ENOMEM;
	}
	d = &a->desc[pos % (2 * IAU2_DESC_LINES)];
	d->w0 = (uint64_t)(3 - opc) | (uint64_t)io_flags >> 22 | (uint64_t)(drive1 - 1) << 16 |
		(uint64_t)(lba_count - 1) << 24 | (uint64_t)a->last_idx << 40;
	d->lba = lba;
	d->buf = (uint64_t)(uintptr_t)buffer;
	d->cb_arg = (uint64_t)(uintptr_t)cb_arg;
	a->pos = pos + 1;
	a->inflight++;
	a->st.submitted++;
	if (spdk_unlikely(a->db_now)) {
		return iau2_doorbell_now(a);
	}
	return 0;
}

/* the index of callback fn in the table of IAU2_CB_TABLE (first come first served), IAU2_CB_TABLE when it is full */
static uint32_t
iau2_cb_find(struct nvme_iau2_att *a, spdk_nvme_cmd_cb fn)
{
	uint32_t i;

	for (i = 0; i < a->ncb && a->cb[i] != fn; i++) {
	}
	if (i == a->ncb && i < IAU2_CB_TABLE) {
		a->cb[a->ncb++] = fn;
	}
	return i;
}

/* nvme_iau2_rw()'s cold half: a new callback gets its index (NULL as iau2_cb_nop) and the IO goes back to
 * nvme_iau2_rw(); every other IO goes to the stock body, whose request (or the stock split's children) the request
 * path takes or counts. Both by a sibcall. */
static int __attribute__((noinline))
iau2_rw_slow(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, void *metadata, uint64_t lba,
	     uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t opc, uint32_t io_flags,
	     uint16_t apptag_mask, uint16_t apptag)
{
	struct nvme_iau2_att *a = &SPDK_CONTAINEROF(qpair->poll_group, struct nvme_iau2_pg, pg.group)->att;
	uint32_t i;

	if ((((uintptr_t)metadata | ((uintptr_t)buffer & 3) | (io_flags & ~NVME_IAU2_IO_FLAGS)) == 0) &&
	    ns->iau2_drive1 != 0 && lba_count - 1u < ns->sectors_per_max_io &&
	    (i = iau2_cb_find(a, cb_fn != NULL ? cb_fn : iau2_cb_nop)) < IAU2_CB_TABLE) {
		a->last_cb = cb_fn;
		a->last_idx = i;
		return nvme_iau2_rw(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags,
				    apptag_mask, apptag);
	}
	a->stock = 1;	/* a stock split's parent, a request the stock layer queues: the stock pass looks */
	return nvme_ns_cmd_rw_contig(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags,
				     apptag_mask, apptag);
}

/* ---- the request path (nvme_iau2.h) */

/* A request's final record: the stock completion (the request freed, then its callback; a split child's is
 * nvme_cb_complete_child(), so the parent gets native SPDK's status, CN-7). */
static void
iau2_req_done(void *arg, const struct spdk_nvme_cpl *cpl)
{
	struct nvme_request *req = arg;
	struct spdk_nvme_cpl c = *cpl;

	req->qpair->num_outstanding_reqs++;	/* off since the submit; nvme_complete_request() takes it off */
	nvme_complete_request(req->cb_fn, req->cb_arg, req->qpair, req, &c);
}

/* the final record of an IO with a pointer list: the list back to the pool, then the request's completion */
static void
iau2_list_done(void *arg, const struct spdk_nvme_cpl *cpl)
{
	struct nvme_iau2_list *e = arg;
	struct nvme_iau2_att *a = e->a;

	e->next = a->lfree;
	a->lfree = (uint32_t)(e - a->lent) + 1;
	iau2_req_done(e->req, cpl);
}

/* the SGEs of a scattered payload (from offset, cut to size bytes) as SGL Data Block descriptors in l: their count, 0
 * when the list cannot hold them (more than NVME_IAU2_LIST_ENTRIES, a bit bucket, an SGE the drive's dword rule
 * refuses, an SGE callback error; the stock path then has them) */
static uint32_t
iau2_sgl_fill(spdk_nvme_req_reset_sgl_cb reset_sgl_fn, spdk_nvme_req_next_sge_cb next_sge_fn, void *sgl_arg,
	      uint32_t offset, uint32_t size, struct spdk_nvme_sgl_descriptor *l, bool dword)
{
	uint32_t left = size, n = 0, len;
	void *va;

	reset_sgl_fn(sgl_arg, offset);
	while (left > 0) {
		if (n == NVME_IAU2_LIST_ENTRIES || next_sge_fn(sgl_arg, &va, &len) != 0 ||
		    (uint64_t)(uintptr_t)va == UINT64_MAX) {
			return 0;
		}
		len = spdk_min(len, left);
		if (dword && (((uintptr_t)va | len) & 3)) {
			return 0;
		}
		l[n++] = (struct spdk_nvme_sgl_descriptor) { .address = (uintptr_t)va, .unkeyed.length = len };
		left -= len;
	}
	return n;
}

/* The request path (nvme_iau2.h): one descriptor, the qpair's own queue (declined= / cb_fallback=), or -EAGAIN. */
static int
iau2_submit_request(struct spdk_nvme_qpair *qpair, struct nvme_request *req)
{
	struct spdk_nvme_cmd *c = &req->cmd;
	uint32_t len = req->payload_size, op, cnt, fl, n = 0, idx;
	bool list = len != 0 && req->payload.reset_sgl_fn != NULL;
	const struct nvme_iau2_drive *dr;
	struct nvme_iau2_list *e = NULL;
	struct spdk_nvme_sgl_descriptor *l;
	struct nvme_iau2_att *a;
	uint64_t lba, buf = 0, pos;
	uint16_t *idx1;
	struct iau2_desc *d;

	if (!qpair->iau2) {
		return g_iau2_stock.qpair_submit_request(qpair, req);
	}
	a = &SPDK_CONTAINEROF(qpair->poll_group, struct nvme_iau2_pg, pg.group)->att;
	dr = iau2_drive_of(qpair->ctrlr);	/* entries are written before any qpair of theirs connects */
	if (c->fuse != 0) {
		a->st.fused++;
		goto declined;
	}
	if (dr == NULL || __atomic_load_n(&dr->rst, __ATOMIC_ACQUIRE) == IAU2_RST_DEAD || req->payload.md != NULL ||
	    req->accel_sequence != NULL ||
	    (req->payload.opts != NULL && req->payload.opts->memory_domain != NULL)) {
		goto declined;
	}
	op = iau2_host_op(c, len, dr->nsid, dr->bs, &lba, &cnt, &fl);
	if (list) {
		if ((op != IAU2_OP_READ && op != IAU2_OP_WRITE && op != IAU2_OP_COMPARE) ||
		    !(qpair->ctrlr->flags & SPDK_NVME_CTRLR_SGL_SUPPORTED)) {
			goto declined;
		}
	} else if (len != 0) {
		buf = (uintptr_t)req->payload.contig_or_cb_arg + req->payload_offset;
		if ((buf & 3) != 0 || (op == IAU2_OP_PASSTHRU &&
				       !iau2_host_pt_dptr(c, buf, len, qpair->ctrlr->flags & SPDK_NVME_CTRLR_SGL_SUPPORTED))) {
			goto declined;
		}
	}
	if (spdk_unlikely(a->inflight >= NVME_IAU2_MAX_INFLIGHT || !iau2_room(a))) {
		a->inflight >= NVME_IAU2_MAX_INFLIGHT ? a->xs.refused_inflight++ : a->xs.refused_room++;
		a->stock = 1;	/* the stock layer queues it; the stock pass resubmits it */
		return -EAGAIN;
	}
	idx1 = list ? &a->list_idx1 : &a->req_idx1;
	if (*idx1 == 0 && (idx = iau2_cb_find(a, list ? iau2_list_done : iau2_req_done)) < IAU2_CB_TABLE) {
		*idx1 = (uint16_t)(idx + 1);
	}
	if (*idx1 == 0) {
		a->st.cb_fallback++;
		goto stock;
	}
	if (list) {
		assert(a->lfree != 0);	/* a list per IO in flight */
		e = &a->lent[a->lfree - 1];
		l = a->lbuf + (size_t)(a->lfree - 1) * NVME_IAU2_LIST_ENTRIES;
		n = iau2_sgl_fill(req->payload.reset_sgl_fn, req->payload.next_sge_fn, req->payload.contig_or_cb_arg,
				  req->payload_offset, len, l, qpair->ctrlr->flags & SPDK_NVME_CTRLR_SGL_REQUIRES_DWORD_ALIGNMENT);
		if (n == 0) {
			goto declined;
		}
		a->lfree = e->next;
		e->req = req;
		fl |= IAU2_F_LIST;
		buf = (uintptr_t)l;
	} else if (op == IAU2_OP_PASSTHRU) {
		buf = (uintptr_t)c;	/* read at intake (D-039); the request lives until its final record */
	}
	pos = a->pos;
	d = &a->desc[pos % (2 * IAU2_DESC_LINES)];
	d->w0 = iau2_host_w0(op, fl, (uint32_t)(dr - g_iau2_drive), cnt, *idx1 - 1u, n);
	d->lba = lba;
	d->buf = buf;
	d->cb_arg = e != NULL ? (uint64_t)(uintptr_t)e : (uint64_t)(uintptr_t)req;
	a->pos = pos + 1;
	a->inflight++;
	a->st.submitted++;
	a->st.req++;
	a->st.split_children += req->parent != NULL;
	qpair->num_outstanding_reqs--;	/* the IAU2 path holds it: the stock pass need not look (iau2_req_done()) */
	if (spdk_unlikely(a->db_now)) {
		iau2_doorbell(a);
	}
	return 0;
declined:
	a->st.declined++;
stock:
	a->stock = 1;	/* the stock pass polls the qpair's own queue */
	return g_iau2_stock.qpair_submit_request(qpair, req);
}

/* one request carries up to one IAU2 list of SGEs (the stock split cuts a longer one); vfio-user's own limit is 1 */
static uint16_t
iau2_max_sges(struct spdk_nvme_ctrlr *ctrlr)
{
	return NVME_MAX_SGL_DESCRIPTORS;
}

/* ---- the no-request entries (FN-1; nvme_iau2.h) */

#define IAU2_DECLINE	1	/* not an error: the stock body takes the IO */

static inline uint32_t
iau2_lhash(const void *arg)
{
	uintptr_t v = (uintptr_t)arg;

	return (uint32_t)(v >> 4 ^ v >> 13) & (NVME_IAU2_LHASH - 1);
}

/* the chain link that names the no-request list of cb_arg arg (*link 0: none) */
static uint32_t *
iau2_lfind(struct nvme_iau2_att *a, const void *arg)
{
	uint32_t *p = &a->lhash[iau2_lhash(arg)];

	while (*p != 0 && a->lent[*p - 1].arg != arg) {
		p = &a->lent[*p - 1].hnext;
	}
	return p;
}

/* a no-request IO's list at its final record (a records the core of the attachment being polled): back to the pool,
 * then the caller's callback */
static void
iau2_vlist_done(struct nvme_iau2_att *a, void *arg, const struct spdk_nvme_cpl *cpl)
{
	uint32_t *p = a != NULL ? iau2_lfind(a, arg) : NULL, i;
	spdk_nvme_cmd_cb fn;

	if (spdk_unlikely(p == NULL || *p == 0)) {
		fprintf(stderr, "IAU2: a list record for cb_arg %p without its list\n", arg);
		abort();
	}
	i = *p - 1;
	fn = a->lent[i].fn;
	*p = a->lent[i].hnext;
	a->lent[i].next = a->lfree;
	a->lfree = i + 1;
	if (fn != NULL) {
		fn(arg, cpl);
	}
}

/* the list callback of core c: the record's attachment is g_iau2_att[c] (iau2_records() polls it), whatever thread
 * polls it */
#define IAU2_VLD(c) static void iau2_vld##c(void *arg, const struct spdk_nvme_cpl *cpl) \
	{ iau2_vlist_done(g_iau2_att[c], arg, cpl); }
IAU2_VLD(0) IAU2_VLD(1) IAU2_VLD(2) IAU2_VLD(3) IAU2_VLD(4) IAU2_VLD(5) IAU2_VLD(6) IAU2_VLD(7) IAU2_VLD(8) IAU2_VLD(9)
IAU2_VLD(10) IAU2_VLD(11) IAU2_VLD(12) IAU2_VLD(13) IAU2_VLD(14) IAU2_VLD(15) IAU2_VLD(16) IAU2_VLD(17) IAU2_VLD(18)
IAU2_VLD(19) IAU2_VLD(20) IAU2_VLD(21) IAU2_VLD(22) IAU2_VLD(23) IAU2_VLD(24) IAU2_VLD(25) IAU2_VLD(26) IAU2_VLD(27)
IAU2_VLD(28) IAU2_VLD(29) IAU2_VLD(30) IAU2_VLD(31)
static const spdk_nvme_cmd_cb g_iau2_vld[IAU2_REG_MAX_CORES] = {
	iau2_vld0, iau2_vld1, iau2_vld2, iau2_vld3, iau2_vld4, iau2_vld5, iau2_vld6, iau2_vld7, iau2_vld8, iau2_vld9,
	iau2_vld10, iau2_vld11, iau2_vld12, iau2_vld13, iau2_vld14, iau2_vld15, iau2_vld16, iau2_vld17, iau2_vld18,
	iau2_vld19, iau2_vld20, iau2_vld21, iau2_vld22, iau2_vld23, iau2_vld24, iau2_vld25, iau2_vld26, iau2_vld27,
	iau2_vld28, iau2_vld29, iau2_vld30, iau2_vld31
};
SPDK_STATIC_ASSERT(IAU2_REG_MAX_CORES == 32, "one list callback per core id");
SPDK_STATIC_ASSERT(NVME_IAU2_LISTS >= NVME_IAU2_MAX_INFLIGHT, "a list per IO in flight");

/* the drive of namespace ns for these entries: its mark, else (a stripe, a long transfer) the drive serving it; -1 */
static int32_t
iau2_ns_drive(const struct spdk_nvme_ns *ns)
{
	const struct nvme_iau2_drive *dr;

	if (ns->iau2_drive1 != 0) {
		return ns->iau2_drive1 - 1;
	}
	dr = iau2_drive_of(ns->ctrlr);
	return dr != NULL && dr->nsid != 0 && dr->nsid == ns->id ? (int32_t)(dr - g_iau2_drive) : -1;
}

/* Every entry's checks: only FUA / LIMITED_RETRY, the namespace's drive (*d) and the index of callback fn (*idx), else
 * IAU2_DECLINE; the in-flight bound and ring room, else -ENOMEM; then 0 */
static int
iau2_e_check(struct nvme_iau2_att *a, const struct spdk_nvme_ns *ns, uint32_t io_flags, spdk_nvme_cmd_cb fn,
	     int32_t *d, uint32_t *idx)
{
	if ((io_flags & ~NVME_IAU2_IO_FLAGS) != 0 || (*d = iau2_ns_drive(ns)) < 0 ||
	    (*idx = fn == a->last_cb ? a->last_idx : iau2_cb_find(a, fn != NULL ? fn : iau2_cb_nop)) >= IAU2_CB_TABLE) {
		return IAU2_DECLINE;
	}
	if (spdk_unlikely(a->inflight >= NVME_IAU2_MAX_INFLIGHT || !iau2_room(a))) {
		a->xs.refused_free++;
		return -ENOMEM;
	}
	return 0;
}

/* a list for cb_arg (*e, not yet taken; iau2_e_check() passed, so the pool has one): IAU2_DECLINE when a list IO with
 * this cb_arg is in flight (its record could not tell them apart), else 0 */
static int
iau2_e_list(struct nvme_iau2_att *a, void *cb_arg, struct nvme_iau2_list **e)
{
	if (*iau2_lfind(a, cb_arg) != 0) {
		return IAU2_DECLINE;
	}
	assert(a->lfree != 0);
	*e = &a->lent[a->lfree - 1];
	return 0;
}

/* the descriptor; e (a list of the pool) taken and hashed by cb_arg */
static void
iau2_e_put(struct nvme_iau2_att *a, uint64_t w0, uint64_t lba, uint64_t buf, void *cb_arg, spdk_nvme_cmd_cb fn,
	   struct nvme_iau2_list *e)
{
	struct iau2_desc *d = &a->desc[a->pos % (2 * IAU2_DESC_LINES)];
	uint32_t h, i;

	if (e != NULL) {
		i = (uint32_t)(e - a->lent);
		h = iau2_lhash(cb_arg);
		a->lfree = e->next;
		*e = (struct nvme_iau2_list) { .a = a, .arg = cb_arg, .fn = fn, .hnext = a->lhash[h] };
		a->lhash[h] = i + 1;
	}
	d->w0 = w0;
	d->lba = lba;
	d->buf = buf;
	d->cb_arg = (uint64_t)(uintptr_t)cb_arg;
	a->pos++;
	a->inflight++;
	a->st.submitted++;
	if (spdk_unlikely(a->db_now)) {
		iau2_doorbell(a);
	}
}

#define IAU2_ATT(qpair)	(&SPDK_CONTAINEROF((qpair)->poll_group, struct nvme_iau2_pg, pg.group)->att)
#define IAU2_W0(op, fl, d, cnt, idx) iau2_host_w0(op, fl, (uint32_t)(d), cnt, idx, 0)

/* write zeroes, verify: no data pointer */
static int
iau2_e_blocks(uint32_t op, struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba, uint32_t lba_count,
	      spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags)
{
	struct nvme_iau2_att *a = IAU2_ATT(qpair);
	uint32_t idx;
	int32_t d;
	int rc = lba_count - 1u >= 65536 ? IAU2_DECLINE : iau2_e_check(a, ns, io_flags, cb_fn, &d, &idx);

	if (rc == 0) {
		iau2_e_put(a, IAU2_W0(op, io_flags >> 30, d, lba_count, idx), lba, 0, cb_arg, NULL, NULL);
	}
	return rc;
}

/* compare, contiguous: the IAU builds the data pointers (a buffer within the transfer limit, no stripe to cross) */
static int
iau2_e_cmp(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, void *metadata, uint64_t lba,
	   uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags, uint32_t apptag)
{
	struct nvme_iau2_att *a = IAU2_ATT(qpair);
	uint32_t idx;
	int32_t d;
	int rc = IAU2_DECLINE;

	if (metadata == NULL && apptag == 0 && ((uintptr_t)buffer & 3) == 0 && lba_count - 1u < 65536 &&
	    lba_count - 1u < ns->sectors_per_max_io && ns->sectors_per_stripe == 0 &&
	    (rc = iau2_e_check(a, ns, io_flags, cb_fn, &d, &idx)) == 0) {
		iau2_e_put(a, IAU2_W0(IAU2_OP_COMPARE, io_flags >> 30, d, lba_count, idx), lba, (uintptr_t)buffer, cb_arg,
			   NULL, NULL);
	}
	return rc;
}

/* readv, writev, comparev: IAU2_F_LIST, the SGEs in a list of the pool (D-036) */
static int
iau2_e_vec(uint32_t op, struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba, uint32_t lba_count,
	   spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags, spdk_nvme_req_reset_sgl_cb reset_sgl_fn,
	   spdk_nvme_req_next_sge_cb next_sge_fn, void *metadata, uint32_t apptag)
{
	struct nvme_iau2_att *a = IAU2_ATT(qpair);
	struct spdk_nvme_sgl_descriptor *l;
	struct nvme_iau2_list *e;
	uint32_t idx, n;
	int32_t d;
	int rc;

	if (metadata != NULL || apptag != 0 || reset_sgl_fn == NULL || next_sge_fn == NULL || lba_count - 1u >= 65536 ||
	    lba_count - 1u >= ns->sectors_per_max_io || ns->sectors_per_stripe != 0 ||
	    !(qpair->ctrlr->flags & SPDK_NVME_CTRLR_SGL_SUPPORTED)) {
		return IAU2_DECLINE;
	}
	if ((rc = iau2_e_check(a, ns, io_flags, g_iau2_vld[a->core], &d, &idx)) != 0 || (rc = iau2_e_list(a, cb_arg, &e)) != 0) {
		return rc;
	}
	l = a->lbuf + (size_t)(e - a->lent) * NVME_IAU2_LIST_ENTRIES;
	n = iau2_sgl_fill(reset_sgl_fn, next_sge_fn, cb_arg, 0, lba_count * ns->sector_size, l,
			  qpair->ctrlr->flags & SPDK_NVME_CTRLR_SGL_REQUIRES_DWORD_ALIGNMENT);
	if (n == 0) {
		return IAU2_DECLINE;
	}
	iau2_e_put(a, iau2_host_w0(op, io_flags >> 30 | IAU2_F_LIST, (uint32_t)d, lba_count, idx, n), lba,
		   (uintptr_t)l, cb_arg, cb_fn, e);
	return 0;
}

int
nvme_iau2_flush(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, spdk_nvme_cmd_cb cb_fn, void *cb_arg)
{
	struct nvme_iau2_att *a = IAU2_ATT(qpair);
	uint32_t idx;
	int32_t d;
	int rc = iau2_e_check(a, ns, 0, cb_fn, &d, &idx);

	if (rc == 0) {
		iau2_e_put(a, IAU2_W0(IAU2_OP_FLUSH, 0, d, 1, idx), 0, 0, cb_arg, NULL, NULL);
	}
	return rc != IAU2_DECLINE ? rc : nvme_ns_cmd_flush_stock(ns, qpair, cb_fn, cb_arg);
}

int
nvme_iau2_write_zeroes(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba, uint32_t lba_count,
		       spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags)
{
	int rc = iau2_e_blocks(IAU2_OP_WRITE_ZEROES, ns, qpair, lba, lba_count, cb_fn, cb_arg, io_flags);

	return rc != IAU2_DECLINE ? rc : nvme_ns_cmd_write_zeroes_stock(ns, qpair, lba, lba_count, cb_fn, cb_arg, io_flags);
}

int
nvme_iau2_verify(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba, uint32_t lba_count,
		 spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags)
{
	int rc = iau2_e_blocks(IAU2_OP_VERIFY, ns, qpair, lba, lba_count, cb_fn, cb_arg, io_flags);

	return rc != IAU2_DECLINE ? rc : nvme_ns_cmd_verify_stock(ns, qpair, lba, lba_count, cb_fn, cb_arg, io_flags);
}

int
nvme_iau2_compare(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, uint64_t lba,
		  uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags)
{
	int rc = iau2_e_cmp(ns, qpair, buffer, NULL, lba, lba_count, cb_fn, cb_arg, io_flags, 0);

	return rc != IAU2_DECLINE ? rc : nvme_ns_cmd_compare_stock(ns, qpair, buffer, lba, lba_count, cb_fn, cb_arg,
			io_flags);
}

int
nvme_iau2_compare_with_md(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, void *metadata,
			  uint64_t lba, uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags,
			  uint16_t apptag_mask, uint16_t apptag)
{
	int rc = iau2_e_cmp(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, io_flags,
			    (uint32_t)apptag_mask << 16 | apptag);

	return rc != IAU2_DECLINE ? rc : nvme_ns_cmd_compare_with_md_stock(ns, qpair, buffer, metadata, lba, lba_count,
			cb_fn, cb_arg, io_flags, apptag_mask, apptag);
}

#define IAU2_VEC_ENTRY(name, op) \
int \
nvme_iau2_##name(NVME_IAU2_VEC_ARGS) \
{ \
	int rc = iau2_e_vec(op, ns, qpair, lba, lba_count, cb_fn, cb_arg, io_flags, reset_sgl_fn, next_sge_fn, NULL, 0); \
\
	return rc != IAU2_DECLINE ? rc : nvme_ns_cmd_##name##_stock(ns, qpair, lba, lba_count, cb_fn, cb_arg, io_flags, \
			reset_sgl_fn, next_sge_fn); \
} \
\
int \
nvme_iau2_##name##_with_md(NVME_IAU2_VEC_ARGS, void *metadata, uint16_t apptag_mask, uint16_t apptag) \
{ \
	int rc = iau2_e_vec(op, ns, qpair, lba, lba_count, cb_fn, cb_arg, io_flags, reset_sgl_fn, next_sge_fn, metadata, \
			    (uint32_t)apptag_mask << 16 | apptag); \
\
	return rc != IAU2_DECLINE ? rc : nvme_ns_cmd_##name##_with_md_stock(ns, qpair, lba, lba_count, cb_fn, cb_arg, \
			io_flags, reset_sgl_fn, next_sge_fn, metadata, apptag_mask, apptag); \
}
IAU2_VEC_ENTRY(readv, IAU2_OP_READ)
IAU2_VEC_ENTRY(writev, IAU2_OP_WRITE)
IAU2_VEC_ENTRY(comparev, IAU2_OP_COMPARE)

/* deallocate: the ranges copied into a list of the pool (the caller may reuse its array at once), the attributes in
 * the starting block, ranges minus 1 in the count (D-036) */
int
nvme_iau2_dataset_management(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint32_t type,
			     const struct spdk_nvme_dsm_range *ranges, uint16_t num_ranges, spdk_nvme_cmd_cb cb_fn,
			     void *cb_arg)
{
	struct nvme_iau2_att *a = IAU2_ATT(qpair);
	struct spdk_nvme_sgl_descriptor *l;
	struct nvme_iau2_list *e;
	uint32_t idx;
	int32_t d;
	int rc = IAU2_DECLINE;

	if (num_ranges != 0 && num_ranges <= SPDK_NVME_DATASET_MANAGEMENT_MAX_RANGES && ranges != NULL && type <= 7 &&
	    (rc = iau2_e_check(a, ns, 0, g_iau2_vld[a->core], &d, &idx)) == 0 && (rc = iau2_e_list(a, cb_arg, &e)) == 0) {
		l = a->lbuf + (size_t)(e - a->lent) * NVME_IAU2_LIST_ENTRIES;
		memcpy(l, ranges, (size_t)num_ranges * sizeof(*ranges));
		iau2_e_put(a, IAU2_W0(IAU2_OP_DSM, 0, d, num_ranges, idx), type, (uintptr_t)l, cb_arg, cb_fn, e);
	}
	return rc != IAU2_DECLINE ? rc : nvme_ns_cmd_dataset_management_stock(ns, qpair, type, ranges, num_ranges, cb_fn,
			cb_arg);
}

/* the _ext entries: opts without a memory domain, an accel sequence or cdw13 (a field beyond opts->size counts as
 * absent) carry nothing a plain entry does not: read / write as nvme_iau2_rw() (its declines reach the stock contiguous
 * body, equal for such opts), readv / writev as the no-request list entries; else the stock _ext body */
static inline bool
iau2_ext_plain(const struct spdk_nvme_ns_cmd_ext_io_opts *o)
{
	return nvme_ns_cmd_get_ext_io_opt(o, memory_domain, NULL) == NULL &&
	       nvme_ns_cmd_get_ext_io_opt(o, accel_sequence, NULL) == NULL && nvme_ns_cmd_get_ext_io_opt(o, cdw13, 0) == 0;
}

#define IAU2_OPT(o, f) nvme_ns_cmd_get_ext_io_opt(o, f, 0)

int
nvme_iau2_read_ext(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *payload, uint64_t lba,
		   uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, struct spdk_nvme_ns_cmd_ext_io_opts *opts)
{
	if (!iau2_ext_plain(opts)) {
		return nvme_ns_cmd_read_ext_stock(ns, qpair, payload, lba, lba_count, cb_fn, cb_arg, opts);
	}
	return nvme_iau2_rw(ns, qpair, payload, IAU2_OPT(opts, metadata), lba, lba_count, cb_fn, cb_arg,
			    SPDK_NVME_OPC_READ, IAU2_OPT(opts, io_flags), IAU2_OPT(opts, apptag_mask), IAU2_OPT(opts, apptag));
}

int
nvme_iau2_write_ext(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *payload, uint64_t lba,
		    uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, struct spdk_nvme_ns_cmd_ext_io_opts *opts)
{
	if (!iau2_ext_plain(opts)) {
		return nvme_ns_cmd_write_ext_stock(ns, qpair, payload, lba, lba_count, cb_fn, cb_arg, opts);
	}
	return nvme_iau2_rw(ns, qpair, payload, IAU2_OPT(opts, metadata), lba, lba_count, cb_fn, cb_arg,
			    SPDK_NVME_OPC_WRITE, IAU2_OPT(opts, io_flags), IAU2_OPT(opts, apptag_mask), IAU2_OPT(opts, apptag));
}

#define IAU2_VEXT_ENTRY(name, op) \
int \
nvme_iau2_##name(NVME_IAU2_VEXT_ARGS) \
{ \
	int rc = !iau2_ext_plain(opts) ? IAU2_DECLINE : iau2_e_vec(op, ns, qpair, lba, lba_count, cb_fn, cb_arg, \
			IAU2_OPT(opts, io_flags), reset_sgl_fn, next_sge_fn, IAU2_OPT(opts, metadata), \
			(uint32_t)IAU2_OPT(opts, apptag_mask) << 16 | IAU2_OPT(opts, apptag)); \
\
	return rc != IAU2_DECLINE ? rc : nvme_ns_cmd_##name##_stock(ns, qpair, lba, lba_count, cb_fn, cb_arg, \
			reset_sgl_fn, next_sge_fn, opts); \
}
IAU2_VEXT_ENTRY(readv_ext, IAU2_OP_READ)
IAU2_VEXT_ENTRY(writev_ext, IAU2_OP_WRITE)

/* The public symbols of the entries above: endbr64 (with CET), a testb of qpair->iau2 (0x80 of byte 12; qpair is
 * every entry's second argument), a jne to nvme_iau2_<name>() and a jmp to the stock body, the arguments untouched
 * (tests/realcore/test_ns_cmd_hot_layout.sh checks each). */
#if defined(__x86_64__) && defined(__GNUC__) && !defined(__clang__)
#define NVME_IAU2_PUBLIC(name) \
	"\t.p2align 4\n\t.globl spdk_nvme_ns_cmd_" #name "\n\t.type spdk_nvme_ns_cmd_" #name ",@function\n" \
	"spdk_nvme_ns_cmd_" #name ":\n" NVME_IAU2_ENDBR "\ttestb $0x80, 12(%rsi)\n\tjne nvme_iau2_" #name "@PLT\n" \
	"\tjmp nvme_ns_cmd_" #name "_stock@PLT\n\t.size spdk_nvme_ns_cmd_" #name ", .-spdk_nvme_ns_cmd_" #name "\n"
__asm__(".pushsection .text,\"ax\",@progbits\n" NVME_IAU2_PUBLIC(flush) NVME_IAU2_PUBLIC(write_zeroes)
	NVME_IAU2_PUBLIC(verify) NVME_IAU2_PUBLIC(compare) NVME_IAU2_PUBLIC(compare_with_md) NVME_IAU2_PUBLIC(comparev)
	NVME_IAU2_PUBLIC(comparev_with_md) NVME_IAU2_PUBLIC(readv) NVME_IAU2_PUBLIC(readv_with_md)
	NVME_IAU2_PUBLIC(writev) NVME_IAU2_PUBLIC(writev_with_md) NVME_IAU2_PUBLIC(dataset_management)
	NVME_IAU2_PUBLIC(read_ext) NVME_IAU2_PUBLIC(write_ext) NVME_IAU2_PUBLIC(readv_ext) NVME_IAU2_PUBLIC(writev_ext)
	"\t.popsection");
#else
#define NVME_IAU2_PUBLIC(name, params, args) \
int spdk_nvme_ns_cmd_##name params { return qpair->iau2 ? nvme_iau2_##name args : nvme_ns_cmd_##name##_stock args; }
NVME_IAU2_PUBLIC(flush, (struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, spdk_nvme_cmd_cb cb_fn,
			 void *cb_arg), (ns, qpair, cb_fn, cb_arg))
NVME_IAU2_PUBLIC(write_zeroes, (struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba,
				uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags),
		 (ns, qpair, lba, lba_count, cb_fn, cb_arg, io_flags))
NVME_IAU2_PUBLIC(verify, (struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba, uint32_t lba_count,
			  spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags),
		 (ns, qpair, lba, lba_count, cb_fn, cb_arg, io_flags))
NVME_IAU2_PUBLIC(compare, (struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, uint64_t lba,
			   uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags),
		 (ns, qpair, buffer, lba, lba_count, cb_fn, cb_arg, io_flags))
NVME_IAU2_PUBLIC(compare_with_md, (struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer,
				   void *metadata, uint64_t lba, uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg,
				   uint32_t io_flags, uint16_t apptag_mask, uint16_t apptag),
		 (ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, io_flags, apptag_mask, apptag))
#define NVME_IAU2_VEC_ARGN ns, qpair, lba, lba_count, cb_fn, cb_arg, io_flags, reset_sgl_fn, next_sge_fn
NVME_IAU2_PUBLIC(comparev, (NVME_IAU2_VEC_ARGS), (NVME_IAU2_VEC_ARGN))
NVME_IAU2_PUBLIC(readv, (NVME_IAU2_VEC_ARGS), (NVME_IAU2_VEC_ARGN))
NVME_IAU2_PUBLIC(writev, (NVME_IAU2_VEC_ARGS), (NVME_IAU2_VEC_ARGN))
NVME_IAU2_PUBLIC(comparev_with_md, (NVME_IAU2_VEC_ARGS, void *metadata, uint16_t apptag_mask, uint16_t apptag),
		 (NVME_IAU2_VEC_ARGN, metadata, apptag_mask, apptag))
NVME_IAU2_PUBLIC(readv_with_md, (NVME_IAU2_VEC_ARGS, void *metadata, uint16_t apptag_mask, uint16_t apptag),
		 (NVME_IAU2_VEC_ARGN, metadata, apptag_mask, apptag))
NVME_IAU2_PUBLIC(writev_with_md, (NVME_IAU2_VEC_ARGS, void *metadata, uint16_t apptag_mask, uint16_t apptag),
		 (NVME_IAU2_VEC_ARGN, metadata, apptag_mask, apptag))
NVME_IAU2_PUBLIC(dataset_management, (struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint32_t type,
				      const struct spdk_nvme_dsm_range *ranges, uint16_t num_ranges,
				      spdk_nvme_cmd_cb cb_fn, void *cb_arg),
		 (ns, qpair, type, ranges, num_ranges, cb_fn, cb_arg))
#define NVME_IAU2_EXT_PARAMS (struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *payload, uint64_t lba, \
			      uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, \
			      struct spdk_nvme_ns_cmd_ext_io_opts *opts)
NVME_IAU2_PUBLIC(read_ext, NVME_IAU2_EXT_PARAMS, (ns, qpair, payload, lba, lba_count, cb_fn, cb_arg, opts))
NVME_IAU2_PUBLIC(write_ext, NVME_IAU2_EXT_PARAMS, (ns, qpair, payload, lba, lba_count, cb_fn, cb_arg, opts))
NVME_IAU2_PUBLIC(readv_ext, (NVME_IAU2_VEXT_ARGS), (ns, qpair, lba, lba_count, cb_fn, cb_arg, reset_sgl_fn,
		 next_sge_fn, opts))
NVME_IAU2_PUBLIC(writev_ext, (NVME_IAU2_VEXT_ARGS), (ns, qpair, lba, lba_count, cb_fn, cb_arg, reset_sgl_fn,
		 next_sge_fn, opts))
#endif

/* nvme_ns_cmd.c's four contiguous entries call this on iau_fast or iau2 (one testb of the qpair's byte 12). On
 * x86-64 it is endbr64 (with CET), a testb of iau2 (0x80 of byte 12), a jne and a jmp, the twelve arguments untouched:
 * an IAU2 qpair to nvme_iau2_rw(), a tile or S2 one to nvme_iau_fast_rw() (nvme_iau.c's dispatcher, unchanged);
 * nvme_iau2_select_ops() checks the bit's place. */
#if defined(__x86_64__) && defined(__GNUC__) && !defined(__clang__)
__asm__(".pushsection .text,\"ax\",@progbits\n\t.p2align 4\n\t.globl nvme_iau_hook_rw\n"
	"\t.type nvme_iau_hook_rw,@function\nnvme_iau_hook_rw:\n" NVME_IAU2_ENDBR
	"\ttestb $0x80, 12(%rsi)\n\tjne nvme_iau2_rw@PLT\n\tjmp nvme_iau_fast_rw@PLT\n"
	"\t.size nvme_iau_hook_rw, .-nvme_iau_hook_rw\n\t.popsection");
#else
int
nvme_iau_hook_rw(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, void *metadata, uint64_t lba,
		 uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t opc, uint32_t io_flags,
		 uint16_t apptag_mask, uint16_t apptag)
{
	if (qpair->iau2) {
		return nvme_iau2_rw(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags,
				    apptag_mask, apptag);
	}
	return nvme_iau_fast_rw(ns, qpair, buffer, metadata, lba, lba_count, cb_fn, cb_arg, opc, io_flags, apptag_mask,
				apptag);
}
#endif

static bool
iau2_bit_ok(void)
{
	struct spdk_nvme_qpair q;

	memset(&q, 0, sizeof(q));
	q.iau2 = 1;
	return ((const uint8_t *)&q)[12] == 0x80;
}

/* the IO's callback with its record's result word and status (w = the record's word); the completion in two stores:
 * cdw0 | 0, then status in bits 48-63 (sqhd, sqid and cid 0) */
static inline void
iau2_call(struct nvme_iau2_att *a, const struct iau2_rec *r, uint64_t w)
{
	union {
		struct spdk_nvme_cpl	cpl;
		uint64_t		q[2];
	} u;

	u.q[0] = (uint32_t)w;
	u.q[1] = w >> 32 << 48;
	a->inflight--;
	a->cb[(uint8_t)(w >> 48)]((void *)(uintptr_t)r->cb_arg, &u.cpl);
}

/* ---- the exception slow path (Task 12b) */

static inline void
iau2_rq_push(struct nvme_iau2_rq *q, const struct iau2_desc *d)
{
	if (spdk_unlikely(q->n == NVME_IAU2_RQ)) {	/* nvme_iau2.h: never in practice; never overwrite one */
		fprintf(stderr, "IAU2: %u descriptors held for a resend: the bound is broken\n", q->n);
		abort();
	}
	q->d[(q->head + q->n++) % NVME_IAU2_RQ] = *d;
}

/* a held IO descriptor ended in the host (an abort, a reset's give-up, a dead drive): its status in the count field */
static inline void
iau2_end_desc(struct iau2_desc *d, uint16_t status)
{
	d->w0 = (d->w0 & ~(0xFFull | 0xFFFFull << 24)) | NVME_IAU2_OP_CANCELLED | (uint64_t)status << 24;
}

/* such a descriptor's callback, with that status */
static void
iau2_cancelled_cb(struct nvme_iau2_att *a, const struct iau2_desc *d)
{
	struct spdk_nvme_cpl c;

	memset(&c, 0, sizeof(c));
	c.status_raw = (uint16_t)(d->w0 >> 24);
	a->inflight--;
	a->cb[(uint8_t)(d->w0 >> 40)]((void *)(uintptr_t)d->cb_arg, &c);
}

/* q's descriptors into the ring while it has room (the poll's doorbell announces them). wq (Task 12c): an IO or RETRY
 * of a drive whose reset is in progress waits (to the back), a dead drive's IO ends here; rq: one written leaves
 * inflight (a held answer counts there while it waits, nvme_iau2.h) */
static void
iau2_resend(struct nvme_iau2_att *a, struct nvme_iau2_rq *q)
{
	struct iau2_desc d;
	uint32_t k, op, dv;
	uint8_t rst;

	for (k = q->n; k != 0 && q->n != 0; k--) {	/* each held one looked at once */
		d = q->d[q->head];
		op = d.w0 & 0xFF;
		dv = d.w0 >> 16 & 0x7F;
		rst = q == &a->wq && (op <= IAU2_OP_PASSTHRU || op == IAU2_OP_RETRY) ?
		      __atomic_load_n(&g_iau2_drive[dv].rst, __ATOMIC_ACQUIRE) : IAU2_RST_UP;
		if (rst == IAU2_RST_DOWN) {
			q->head = (q->head + 1) % NVME_IAU2_RQ;
			q->d[(q->head + q->n - 1) % NVME_IAU2_RQ] = d;
			continue;
		}
		if (rst == IAU2_RST_DEAD && op <= IAU2_OP_PASSTHRU) {	/* a RETRY goes: the IAU frees or quarantines */
			iau2_end_desc(&d, __atomic_load_n(&g_iau2_drive[dv].st_held, __ATOMIC_RELAXED));
			op = NVME_IAU2_OP_CANCELLED;
			a->xs.ended++;
		}
		if (op != NVME_IAU2_OP_CANCELLED && !iau2_room(a)) {
			return;
		}
		q->head = (q->head + 1) % NVME_IAU2_RQ;
		q->n--;
		if (op == NVME_IAU2_OP_CANCELLED) {
			iau2_cancelled_cb(a, &d);	/* may submit or abort: q is consistent */
		} else {
			a->desc[a->pos++ % (2 * IAU2_DESC_LINES)] = d;
			a->xs.resent++;
			a->inflight -= q == &a->rq;
		}
	}
}

/* An answer (RETRY, GIVEUP) or drive command into the ring, or held for the next room (counted in inflight meanwhile) */
static void
iau2_put_answer(struct nvme_iau2_att *a, const struct iau2_desc *d)
{
	if (a->rq.n == 0 && iau2_room(a)) {
		a->desc[a->pos++ % (2 * IAU2_DESC_LINES)] = *d;
	} else {
		iau2_rq_push(&a->rq, d);
		a->inflight++;
		a->stock = 1;
	}
}

/* BUSY (slots or queue room short, or the drive not up): the descriptor at the position the exception names (the IAU
 * reports no FETCHED count covering it before this record, iau2_abi.h) is held and sent again at the next stock pass
 * (every NVME_IAU2_SWEEP polls at least, sooner when the stock pass has work): a back-off, so a refused IO does not
 * bounce at the engine's speed, and no deadlock when every IO of the core was refused (no record need come first) */
static void
iau2_busy(struct nvme_iau2_att *a, const struct iau2_exc *x)
{
	iau2_rq_push(&a->wq, &a->desc[(size_t)(x->line % IAU2_DESC_LINES) * 2 + (x->half & 1)]);
}

/* the qpair of drive dr's controller in a's group (a timeout callback's qpair argument) */
static struct spdk_nvme_qpair *
iau2_group_qpair(struct nvme_iau2_att *a, const struct spdk_nvme_ctrlr *ctrlr)
{
	struct nvme_iau2_pg *w = SPDK_CONTAINEROF(a, struct nvme_iau2_pg, att);
	struct spdk_nvme_qpair *qp;

	STAILQ_FOREACH(qp, &w->pg.group.connected_qpairs, poll_group_stailq) {
		if (qp->ctrlr == ctrlr) {
			return qp;
		}
	}
	return NULL;
}

/* An ERROR or TIMEOUT notice (w its word: the status and cdw0 the drive gave): SPDK's policy decides, the answer quotes
 * the slot. ERROR: retried (RETRY: the IAU resends it) while nvme_completion_is_retry() and the IO's error retries so
 * far (its ERROR notices before this one: notices - timeouts - 1) stay below the controller's transport_retry_count, as
 * nvme_pcie_qpair_complete_tracker() does; else GIVEUP with that status and cdw0, which the callback then gets once.
 * TIMEOUT: with a timeout callback registered, that callback once per IO (its first TIMEOUT; cid = the IAU's command
 * id, the slot), as stock SPDK, and RETRY (the timer restarts; stock keeps waiting too); else RETRY up to
 * transport_retry_count times, then GIVEUP with Command Abort Requested (DNR); while a qpair's disconnect drains the
 * group (Task 12c), GIVEUP at once. Always answered, also when the final record came first (D-038). */
static void
iau2_answer_notice(struct nvme_iau2_att *a, const struct iau2_exc *x, uint64_t w)
{
	struct spdk_nvme_ctrlr *ctrlr = x->drive < NVME_IAU2_DRIVES ? g_iau2_drive[x->drive].ctrlr : NULL;
	struct spdk_nvme_ctrlr_process *proc;
	struct spdk_nvme_cpl cpl;
	uint32_t lim = ctrlr != NULL ? ctrlr->opts.transport_retry_count : 0, done;
	struct iau2_desc d = { .lba = x->slot };
	bool retry;

	memset(&cpl, 0, sizeof(cpl));
	cpl.cdw0 = (uint32_t)w;
	cpl.status_raw = (uint16_t)(w >> 32);
	if (x->kind == IAU2_X_ERROR) {
		done = x->notices > x->timeouts + 1u ? x->notices - x->timeouts - 1u : 0;
		retry = nvme_completion_is_retry(&cpl) && done < lim;
	} else {
		proc = ctrlr != NULL && ctrlr->timeout_enabled ? nvme_ctrlr_get_current_process(ctrlr) : NULL;
		if (proc != NULL && proc->timeout_cb_fn != NULL) {
			if (x->timeouts == 1) {
				proc->timeout_cb_fn(proc->timeout_cb_arg, ctrlr, iau2_group_qpair(a, ctrlr),
						    (uint16_t)x->slot);
			}
			retry = true;
		} else {
			retry = x->timeouts <= lim;	/* timeouts - 1 retried so far */
		}
		retry &= !a->draining;	/* a qpair's disconnect waits: ended as its delete ends an outstanding command */
		memset(&cpl, 0, sizeof(cpl));
		cpl.status.sc = SPDK_NVME_SC_ABORTED_BY_REQUEST;
		cpl.status.dnr = 1;
	}
	d.w0 = (uint64_t)(retry ? IAU2_OP_RETRY : IAU2_OP_GIVEUP) | (uint64_t)x->drive << 16 |
	       (uint64_t)(retry ? 0 : cpl.status_raw) << 24;
	d.buf = retry ? 0 : cpl.cdw0;
	retry ? a->xs.retries++ : a->xs.giveups++;
	iau2_put_answer(a, &d);
}

/* ---- controller reset and failure (Task 12c; nvme_iau2.h) */

/* A drive command's answer (cb_arg: core << 16 | drive << 8 | op). A refused DRIVE_RETRY_ALL (the IAU did not see the
 * queue set created again) is followed by a dead drive's give-up from this core, so no IO stays parked. */
static void
iau2_drive_done(void *arg, const struct spdk_nvme_cpl *cpl)
{
	uintptr_t v = (uintptr_t)arg;
	uint32_t op = v & 0xFF, d = v >> 8 & 0xFF, c = (uint32_t)(v >> 16);
	struct nvme_iau2_drive *dr = &g_iau2_drive[d % NVME_IAU2_DRIVES];

	if (cpl->status_raw == 0) {
		return;
	}
	SPDK_ERRLOG("IAU2: core %u: drive %u refused drive command 0x%x (sct %u sc %u)%s\n", c, d, op, cpl->status.sct,
		    cpl->status.sc, op == IAU2_OP_DRIVE_RETRY_ALL ? ": its IOs are given up (dead until the next reset)" : "");
	if (op == IAU2_OP_DRIVE_RETRY_ALL && c < IAU2_REG_MAX_CORES) {
		pthread_mutex_lock(&g_iau2_lock);
		__atomic_store_n(&dr->st_io, IAU2_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 1), __ATOMIC_RELAXED);
		__atomic_store_n(&dr->rst, IAU2_RST_DEAD, __ATOMIC_RELEASE);
		dr->todo |= IAU2_DO_FINAL;
		dr->by = g_iau2_att[c];	/* the DRIVE_DOWN before is executed: from here */
		iau2_unmark_ns(dr);	/* the controller works: new IOs take the qpairs' own queues */
		__atomic_fetch_add(&g_iau2_rst_gen, 1, __ATOMIC_RELEASE);
		pthread_mutex_unlock(&g_iau2_lock);
	}
}

/* A drive command for drive d from a (st: DRIVE_GIVEUP_ALL's status) behind any held answer, so the ring order is the
 * order the commands were made in; its answer counts in inflight like an IO's final record. false: no callback index
 * (shortcut: the table never frees one, so a core whose 256 indexes went to callbacks before its first drive command
 * cannot send one; the command stays pending) */
static bool
iau2_drive_cmd(struct nvme_iau2_att *a, uint32_t op, uint32_t d, uint16_t st)
{
	struct iau2_desc x;
	uint32_t idx;

	if (a->drv_idx1 == 0 && (idx = iau2_cb_find(a, iau2_drive_done)) < IAU2_CB_TABLE) {
		a->drv_idx1 = (uint16_t)(idx + 1);
	}
	if (a->drv_idx1 == 0) {
		return false;
	}
	x = (struct iau2_desc) {
		.w0 = op | (uint64_t)d << 16 | (uint64_t)st << 24 | (uint64_t)(a->drv_idx1 - 1) << 40,
		.buf = (uint64_t)a->core << 16 | d << 8 | op
	};
	a->inflight++;
	a->xs.drvcmds++;
	iau2_put_answer(a, &x);
	return true;
}

/* q's IO descriptors of drive d ended in the host with status st (their callbacks at q's next resend) */
static uint32_t
iau2_rq_end(struct nvme_iau2_rq *q, uint32_t drive, uint16_t st)
{
	struct iau2_desc *d;
	uint32_t i, n = 0;

	for (i = 0; i < q->n; i++) {
		d = &q->d[(q->head + i) % NVME_IAU2_RQ];
		if ((d->w0 & 0xFF) <= IAU2_OP_PASSTHRU && (d->w0 >> 16 & 0x7F) == drive) {
			iau2_end_desc(d, st);
			n++;
		}
	}
	return n;
}

/* The reset work at a's stock pass (g_iau2_rst_gen moved): the drive commands it sends (the first attachment using the
 * drive to see one, Task 14d step 4: with instances only the drive's instance knows its IOs; the command after a
 * DRIVE_DOWN where the DRIVE_DOWN went, or from any attachment using the drive once that one detached), then, once per
 * give-up of a drive, its held IOs of the drive ended and its qpairs' queued requests to that controller aborted
 * (stock, after the lock: callbacks) */
static void
iau2_rst_poll(struct nvme_iau2_att *a, struct spdk_nvme_transport_poll_group *tg)
{
	uint32_t gen = __atomic_load_n(&g_iau2_rst_gen, __ATOMIC_ACQUIRE), d, op;
	struct spdk_nvme_qpair *qp, *tmp;
	struct nvme_iau2_drive *dr;
	uint64_t gave = 0, reset = 0, all;

	pthread_mutex_lock(&g_iau2_lock);
	for (d = 0; d < g_iau2_ndrives; d++) {
		dr = &g_iau2_drive[d];
		if ((dr->todo & IAU2_DO_DOWN) && (dr->by == NULL || dr->by == a) && (a->drives >> d & 1) &&
		    iau2_drive_cmd(a, IAU2_OP_DRIVE_DOWN, d, 0)) {
			dr->by = a;
			dr->todo &= ~IAU2_DO_DOWN;
		}
		op = dr->rst == IAU2_RST_DOWN && g_nvme_iau_cfg.iau2_reset ? IAU2_OP_DRIVE_RETRY_ALL : IAU2_OP_DRIVE_GIVEUP_ALL;
		/* todo FINAL alone: the DRIVE_DOWN went; by NULL: its sender detached after it was executed, so any
		 * attachment using the drive sends the follow-up (once: todo is cleared under the lock) */
		if (dr->todo == IAU2_DO_FINAL && (dr->by == a || (dr->by == NULL && (a->drives >> d & 1))) &&
		    iau2_drive_cmd(a, op, d, op == IAU2_OP_DRIVE_GIVEUP_ALL ? dr->st_io : 0)) {
			/* every attachment acts on it once: a give-up's held IOs and queued requests, a reset's trackers */
			dr->ekind = (op == IAU2_OP_DRIVE_GIVEUP_ALL ? IAU2_EK_GIVEUP : 0) |
				    (dr->rst == IAU2_RST_DOWN ? IAU2_EK_RESET : 0);
			dr->epoch++;
			__atomic_fetch_add(&g_iau2_rst_gen, 1, __ATOMIC_RELEASE);
			if (dr->rst == IAU2_RST_DOWN) {	/* the held IOs go (RETRY_ALL) or end (GIVEUP_ALL) */
				__atomic_store_n(&dr->rst, IAU2_RST_UP, __ATOMIC_RELEASE);
			}
			dr->todo = 0;
			dr->by = NULL;
		}
		if (a->epoch[d] != dr->epoch) {
			a->epoch[d] = dr->epoch;
			if (dr->ekind & IAU2_EK_GIVEUP) {
				a->xs.ended += iau2_rq_end(&a->wq, d, dr->st_held);
				gave |= 1ull << d;
			}
			reset |= (uint64_t)(dr->ekind & IAU2_EK_RESET ? 1 : 0) << d;
		}
	}
	pthread_mutex_unlock(&g_iau2_lock);
	a->rst_gen = gen;
	/* as PCIe's re-enable: queued requests, then trackers; only drives a uses (a stock qpair of another instance's
	 * drive, xinst, keeps the stock behaviour: it may have reconnected, its trackers live commands; Task 14d step 4
	 * review) */
	for (all = (gave | reset) & a->drives; all != 0; all &= all - 1) {
		d = (uint32_t)__builtin_ctzll(all);
		STAILQ_FOREACH_SAFE(qp, &tg->connected_qpairs, poll_group_stailq, tmp) {
			if (qp->ctrlr == g_iau2_drive[d].ctrlr) {
				if (gave & 1ull << d) {
					nvme_qpair_abort_all_queued_reqs(qp);	/* Aborted - SQ Deletion, its abort_dnr */
				}
				if (reset & 1ull << d) {	/* declined IOs on its own queue: Aborted - By Request */
					nvme_transport_qpair_abort_reqs(qp);
				}
			}
		}
	}
}

/* A FETCHED record (one position) or an exception (two) at position i, w its word: the positions taken, plus
 * IAU2_SLOW_CALLED when a callback ran. FETCHED frees ring room for held descriptors; BUSY holds its descriptor; ERROR
 * and TIMEOUT notices are answered; ABORTED and BAD_DESC are final (the callback with their status). */
#define IAU2_SLOW_CALLED	0x100u
static uint32_t __attribute__((noinline))
iau2_rec_slow(struct nvme_iau2_att *a, const struct iau2_rec *r, uint32_t i, uint64_t w)
{
	struct iau2_exc x;

	if (IAU2_W_FLAGS(w) & IAU2_RF_FETCHED) {
		a->fetched = (uint32_t)w;
		if (a->rq.n != 0) {
			iau2_resend(a, &a->rq);	/* before later callbacks of the pass take the room */
		}
		return 1;
	}
	a->st.records++;
	memset(&x, 0, sizeof(x));
	if (i < 3) {	/* the engine never splits one */
		memcpy(&x, &r[1], sizeof(x));
	}
	switch (x.kind) {
	case IAU2_X_BUSY:
		a->st.busy++;
		iau2_busy(a, &x);
		return 2;
	case IAU2_X_ERROR:
	case IAU2_X_TIMEOUT:
		a->st.exc++;
		iau2_answer_notice(a, &x, w);
		return 2;
	default:
		a->st.exc++;
		iau2_call(a, r, w);
		return 2 | IAU2_SLOW_CALLED;
	}
}

/* the abort's answer record (cb_arg = its table entry): cdw0 bit 0 = 0 when the IAU or the host cancelled an IO */
static void
iau2_abort_done(void *arg, const struct spdk_nvme_cpl *cpl)
{
	struct nvme_iau2_abort *e = arg;
	struct spdk_nvme_cpl c = *cpl;

	c.cdw0 = e->cancelled != 0 ? 0 : (cpl->cdw0 & 1);
	e->busy = false;
	if (e->fn != NULL) {
		e->fn(e->arg, &c);
	}
}

/* the held IO descriptors of q an abort by arg matches (as nvme_qpair_abort_queued_reqs_with_cbarg() does for queued
 * requests: the request path's by nvme_request_abort_match(), the others by their callback argument): ended, their
 * callbacks at the next resend of q */
static uint32_t
iau2_rq_cancel(struct nvme_iau2_att *a, struct nvme_iau2_rq *q, void *arg)
{
	uint32_t i, n = 0;
	struct iau2_desc *d;
	struct nvme_iau2_list *e;
	spdk_nvme_cmd_cb fn;
	bool m;

	for (i = 0; i < q->n; i++) {
		d = &q->d[(q->head + i) % NVME_IAU2_RQ];
		if ((d->w0 & 0xFF) == NVME_IAU2_OP_CANCELLED || (d->w0 & 0xFF) > IAU2_OP_PASSTHRU) {
			continue;	/* ended already, or an answer */
		}
		fn = a->cb[(uint8_t)(d->w0 >> 40)];
		e = (struct nvme_iau2_list *)(uintptr_t)d->cb_arg;
		m = fn == iau2_req_done ? nvme_request_abort_match((struct nvme_request *)(uintptr_t)d->cb_arg, arg) :
		    fn == iau2_list_done ? nvme_request_abort_match(e->req, arg) : d->cb_arg == (uint64_t)(uintptr_t)arg;
		if (m) {
			iau2_end_desc(d, IAU2_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 1));	/* the IAU's ABORTED status */
			n++;
		}
	}
	return n;
}

/* shortcut: the IAU's ABORT matches descriptors by their cb_arg, and a request-path IO's (a stock-split child, a
 * pass-through, a declined form) is its request or list entry, not the caller's argument: such IOs the IAU holds are
 * not cancelled (they run on, as announced IOs do; held ones after a BUSY are, iau2_rq_cancel()); upgrade with an
 * index of the requests the IAU2 path holds */
int
nvme_iau2_cmd_abort_ext(struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_qpair *qpair, void *cmd_cb_arg,
			spdk_nvme_cmd_cb cb_fn, void *cb_arg)
{
	struct nvme_iau2_att *a = IAU2_ATT(qpair);
	const struct nvme_iau2_drive *dr = iau2_drive_of(ctrlr);
	struct nvme_iau2_abort *e = NULL;
	uint32_t i, idx;

	if (!qpair->iau2 || a->desc == NULL || dr == NULL) {
		return -ENXIO;
	}
	for (i = 0; i < NVME_IAU2_ABORTS && e == NULL; i++) {
		e = a->ab[i].busy ? NULL : &a->ab[i];
	}
	if (a->abort_idx1 == 0 && (idx = iau2_cb_find(a, iau2_abort_done)) < IAU2_CB_TABLE) {
		a->abort_idx1 = (uint16_t)(idx + 1);
	}
	if (e == NULL || a->abort_idx1 == 0 || a->inflight >= NVME_IAU2_MAX_INFLIGHT || !iau2_room(a)) {
		return -ENOMEM;
	}
	*e = (struct nvme_iau2_abort) { .fn = cb_fn, .arg = cb_arg, .busy = true,
		.cancelled = iau2_rq_cancel(a, &a->rq, cmd_cb_arg) + iau2_rq_cancel(a, &a->wq, cmd_cb_arg) +
			     nvme_qpair_abort_queued_reqs_with_cbarg(qpair, cmd_cb_arg)
	};
	a->xs.cancelled += e->cancelled;
	a->stock |= e->cancelled != 0;	/* their callbacks at the next poll */
	a->desc[a->pos % (2 * IAU2_DESC_LINES)] = (struct iau2_desc) {
		.w0 = (uint64_t)IAU2_OP_ABORT | (uint64_t)(dr - g_iau2_drive) << 16 | (uint64_t)(a->abort_idx1 - 1) << 40,
		.buf = (uint64_t)(uintptr_t)e, .cb_arg = (uint64_t)(uintptr_t)cmd_cb_arg
	};
	a->pos++;
	a->inflight++;	/* its answer is a record like an IO's final one */
	a->xs.aborts++;
	if (spdk_unlikely(a->db_now)) {
		iau2_doorbell(a);
	}
	return 0;
}

/* The record lines while present, up to four records each, the next line prefetched, until budget callbacks; a
 * doorbell after every db_batch callbacks (the submits they made). Callbacks may submit, never consume
 * (spdk_nvme_poll_group_process_completions() refuses a nested call; a qpair's disconnect drains only outside a
 * pass, iau2_in_records()). Always inlined: the poll keeps its code although the drain calls it too. */
static inline __attribute__((always_inline)) uint32_t
iau2_records(struct nvme_iau2_att *a, uint32_t budget)
{
	uint32_t h = a->rhead, n = 0, lines = 0, recs = 0, next_db = a->db_batch, i, r;
	const struct iau2_rec *l;
	uint64_t w;

	for (;;) {
		l = iau2_line(a, h);
		w = __atomic_load_n((const iau2_word *)&l[0].cdw0, __ATOMIC_ACQUIRE);
		if (!iau2_present(w, h)) {
			break;
		}
		__builtin_prefetch(iau2_line(a, h + 1));
		for (i = 0;;) {
			if (spdk_likely(!(IAU2_W_FLAGS(w) & (IAU2_RF_EXC | IAU2_RF_FETCHED)))) {
				iau2_call(a, &l[i], w);
				recs++;
				n++;
				i++;
			} else {
				r = iau2_rec_slow(a, &l[i], i, w);
				i += r & 3;
				n += r / IAU2_SLOW_CALLED;
			}
			if (i >= 4) {
				break;
			}
			w = *(const volatile iau2_word *)&l[i].cdw0;
			if (!(IAU2_W_FLAGS(w) & IAU2_RF_VALID)) {
				break;
			}
		}
		a->rhead = ++h;
		lines++;
		if (n >= budget) {
			break;
		}
		if (spdk_unlikely(n >= next_db)) {
			iau2_doorbell(a);
			next_db = n + a->db_batch;
		}
	}
	a->st.records += recs;
	a->st.lines += lines;
	return n;
}

/* the stock pass: the qpairs' own queues (connect, declined IOs, failures, disconnect callbacks) and the requests the
 * request path refused (-EAGAIN; the stock layer resubmits only as many as a qpair's own queue completed); it runs
 * again at the next poll while a connected qpair is not enabled or has a request out.
 * shortcut: the refused requests are resubmitted after the record pass, whose callbacks may take the freed in-flight
 * room first, so with the bound held full by callback resubmits a stock-split child can wait long (no request is
 * lost); upgrade: reserve room for queued requests in the submit checks (a hot-path change) */
static int64_t __attribute__((noinline))
iau2_stock_pass(struct nvme_iau2_att *a, struct spdk_nvme_transport_poll_group *tg, uint32_t cpq,
		spdk_nvme_disconnected_qpair_cb cb)
{
	struct spdk_nvme_qpair *qp, *tmp;
	uint64_t held = 0;
	int64_t s;

	a->in_stock = 1;	/* a free in its callbacks may drain (nvme_iau2_defer_free()) */
	if (a->rst_gen != __atomic_load_n(&g_iau2_rst_gen, __ATOMIC_ACQUIRE)) {
		iau2_rst_poll(a, tg);	/* Task 12c: drive commands, give-ups */
	}
	iau2_resend(a, &a->rq);	/* held descriptors (Task 12b): answers without room */
	iau2_resend(a, &a->wq);	/* those a BUSY refused: at every stock pass (every NVME_IAU2_SWEEP polls at least) */
	s = g_iau2_stock.poll_group_process_completions(tg, cpq, cb);
	a->sweep = 0;
	a->stock = a->rq.n != 0;
	STAILQ_FOREACH(qp, &tg->connected_qpairs, poll_group_stailq) {
		held += qp->num_outstanding_reqs;	/* before the resubmits (queued_max=) */
		if (!STAILQ_EMPTY(&qp->queued_req) && nvme_qpair_get_state(qp) == NVME_QPAIR_ENABLED) {
			nvme_qpair_resubmit_requests(qp, UINT16_MAX);	/* until one is refused again */
		}
		if (nvme_qpair_get_state(qp) != NVME_QPAIR_ENABLED || qp->num_outstanding_reqs != 0) {
			a->stock = 1;
		}
	}
	a->xs.queued_max = spdk_max(a->xs.queued_max, held);
	/* frees deferred inside a record pass (nvme_iau2_defer_free()) that the stock poll did not run (a disconnected
	 * qpair, a failed controller's): here, outside it */
	STAILQ_FOREACH_SAFE(qp, &tg->connected_qpairs, poll_group_stailq, tmp) {
		if (qp->delete_after_completion_context) {
			spdk_nvme_ctrlr_free_io_qpair(qp);
		}
	}
	STAILQ_FOREACH_SAFE(qp, &tg->disconnected_qpairs, poll_group_stailq, tmp) {
		if (qp->delete_after_completion_context) {
			spdk_nvme_ctrlr_free_io_qpair(qp);
		}
	}
	a->in_stock = 0;
	return s;
}

/* The poll: the record pass, the stock pass when it may have work (else every NVME_IAU2_SWEEP polls), then the batch's
 * doorbell (also for the IOs the stock pass's callbacks and resubmits wrote). The callbacks' count, or the stock
 * pass's error. */
static int64_t
nvme_iau2_pg_process_completions(struct spdk_nvme_transport_poll_group *tg, uint32_t cpq,
				 spdk_nvme_disconnected_qpair_cb cb)
{
	struct nvme_iau2_att *a = &SPDK_CONTAINEROF(tg, struct nvme_iau2_pg, pg.group)->att;
	int64_t n = 0, s = 0;

	if (spdk_likely(a->rec != NULL)) {
		n = iau2_records(a, cpq != 0 ? cpq : NVME_IAU2_PASS_RECORDS);
	}
	if (spdk_unlikely(a->stock || ++a->sweep >= NVME_IAU2_SWEEP || !STAILQ_EMPTY(&tg->disconnected_qpairs))) {
		s = iau2_stock_pass(a, tg, cpq, cb);
	}
	if (spdk_likely(a->rec != NULL)) {
		iau2_doorbell(a);
	}
	return s < 0 ? s : n + s;
}

/* ---- IO qpair disconnect and free (Task 12c; nvme_iau2.h) */

/* inside one of the group's record passes: the poll's (before its stock pass) or a drain's */
static inline bool
iau2_in_records(const struct nvme_iau2_att *a, const struct spdk_nvme_transport_poll_group *tg)
{
	return a->draining || (tg->group != NULL && tg->group->in_process_completions && !a->in_stock);
}

/* one step of iau2_drain(): the records, the reset work, the held descriptors, the doorbell */
static void __attribute__((noinline))
iau2_drain_pass(struct nvme_iau2_att *a, struct spdk_nvme_transport_poll_group *tg)
{
	iau2_records(a, NVME_IAU2_PASS_RECORDS);
	if (a->rst_gen != __atomic_load_n(&g_iau2_rst_gen, __ATOMIC_ACQUIRE)) {
		iau2_rst_poll(a, tg);
	}
	iau2_resend(a, &a->rq);
	iau2_resend(a, &a->wq);
	iau2_doorbell(a);
}

/* Every IAU2 IO of a's group to its final record, the group's new IAU2 IOs refused meanwhile (the in-flight bound held
 * full: -ENOMEM; the request path -EAGAIN). The hot path keeps no IO's qpair, so a qpair's own IOs cannot be told
 * apart. A TIMEOUT meanwhile is given up (iau2_answer_notice()), so every IO ends once its drive answers or times out. */
static void
iau2_drain(struct nvme_iau2_att *a, struct spdk_nvme_transport_poll_group *tg)
{
	uint64_t warn = spdk_get_ticks() + (uint64_t)g_nvme_iau2_detach_us * spdk_get_ticks_hz() / SPDK_SEC_TO_USEC;

	a->draining = 1;
	a->inflight += NVME_IAU2_MAX_INFLIGHT;
	while (a->inflight != NVME_IAU2_MAX_INFLIGHT) {
		iau2_drain_pass(a, tg);
		if (warn != 0 && spdk_get_ticks() > warn) {
			SPDK_ERRLOG("IAU2: core %u: a qpair's disconnect still waits for %u IAU2 IOs of its group\n", a->core,
				    a->inflight - NVME_IAU2_MAX_INFLIGHT);
			warn = 0;
		}
	}
	a->inflight -= NVME_IAU2_MAX_INFLIGHT;
	a->draining = 0;
}

/* The drain of a free or a removal from the group. It waits for every IAU2 IO of the group, so a drive of the group
 * between a reset's start and its reconnect (queues not created again: a detach after spdk_nvme_ctrlr_disconnect(), a
 * controller deleted mid-reset, a failed reset the hook did not see) is given up first: its queues may never come back
 * and its parked and held IOs would wait for them. Status: DNR 1 for a controller failed or going away (its qpairs'
 * delete ends their commands so: prepare_for_reset, nvme_pcie_ctrlr_delete_io_qpair()), else the reset's own (Aborted
 * - By Request, abort_dnr: its qpairs run on, so retries stay possible). A later reconnect turns it into the reset's
 * follow-up (iau2_connect_qpair()) (Task 12c re-reviews) */
static void
iau2_free_drain(struct nvme_iau2_att *a, struct spdk_nvme_qpair *qpair)
{
	struct nvme_iau2_drive *dr;
	uint32_t d;

	pthread_mutex_lock(&g_iau2_lock);
	for (d = 0; d < g_iau2_ndrives; d++) {
		dr = &g_iau2_drive[d];
		if ((a->drives >> d & 1) && dr->ctrlr != NULL && dr->rst == IAU2_RST_DOWN && !dr->queues) {
			if (dr->ctrlr->is_failed || dr->ctrlr->is_destructed || dr->ctrlr->is_removed) {
				__atomic_store_n(&dr->st_io, IAU2_ST(SPDK_NVME_SC_ABORTED_BY_REQUEST, 1), __ATOMIC_RELAXED);
			}
			__atomic_store_n(&dr->rst, IAU2_RST_DEAD, __ATOMIC_RELEASE);
			dr->todo |= IAU2_DO_FINAL;
			__atomic_fetch_add(&g_iau2_rst_gen, 1, __ATOMIC_RELEASE);
		}
	}
	pthread_mutex_unlock(&g_iau2_lock);
	iau2_drain(a, qpair->poll_group);
}

/* spdk_nvme_ctrlr_free_io_qpair() of an IAU2 qpair (iau_kind; iau2 may be off already), at its start, where it holds
 * no lock: the group drained, so no record of its IOs (a request in its req_buf, a callback the caller expects before
 * the free returns) comes after; inside a record pass (which cannot drain) true: the free is deferred, and the stock
 * pass runs it (iau2_stock_pass()). One out of its group already was drained at the removal (iau2_pg_remove()). */
bool
nvme_iau2_defer_free(struct spdk_nvme_qpair *qpair)
{
	struct nvme_iau2_att *a;

	if (qpair->poll_group == NULL) {
		return false;
	}
	a = IAU2_ATT(qpair);
	if (a->inflight == 0) {
		return false;
	}
	if (iau2_in_records(a, qpair->poll_group)) {
		a->stock = 1;
		return true;
	}
	iau2_free_drain(a, qpair);
	return false;
}

/* The transport's removal from a group (nvme_transport_poll_group_remove(): a disconnected qpair, poll_group still
 * set, no lock held; spdk_nvme_poll_group_remove(), also inside the free): the group drained while the attachment is
 * known, since the free after a removal no longer knows it. shortcut: a removal inside one of the group's record passes
 * is not drained (its IOs' records may come after the qpair's memory went); upgrade with a deferral there */
static int
iau2_pg_remove(struct spdk_nvme_transport_poll_group *tg, struct spdk_nvme_qpair *qpair)
{
	struct nvme_iau2_att *a = &SPDK_CONTAINEROF(tg, struct nvme_iau2_pg, pg.group)->att;

	if (qpair->iau_kind == NVME_IAU_KIND_IAU2 && a->inflight != 0 && !iau2_in_records(a, tg)) {
		iau2_free_drain(a, qpair);
	}
	return g_iau2_stock.poll_group_remove(tg, qpair);
}

/* The transport's disconnect. An IO qpair (spdk_nvme_ctrlr_disconnect_io_qpair(), spdk_nvme_ctrlr_free_io_qpair(), a
 * stock pass after a reset set its failure reason): iau2 off (new IOs take the stock path, which refuses a disconnected
 * qpair), nothing more: it can run under the controller's lock while its IOs wait for a reset that needs that lock
 * (Task 12c review); its IOs complete through the group, the free drains them (nvme_iau2_defer_free()). The admin
 * queue: a reset's start (nvme_ctrlr_disconnect(): is_disconnecting) or a failure (nvme_ctrlr_fail(): is_failed)
 * of a drive whose window queues were created (the IAU knows it). shortcut: a reset that fails while its admin queue
 * is disconnected already is not seen (no admin connect fails on vfio-user); its drive stays down until a reset. */
static void
iau2_disconnect_qpair(struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_qpair *qpair)
{
	struct nvme_iau2_drive *dr;

	if (!nvme_qpair_is_admin_queue(qpair)) {
		qpair->iau2 = 0;
	} else if (ctrlr->is_failed || ctrlr->is_disconnecting) {
		pthread_mutex_lock(&g_iau2_lock);
		dr = iau2_drive_of(ctrlr);
		if (dr != NULL && dr->qid[0] != 0) {
			iau2_rst_mark(dr, ctrlr->is_failed);
		}
		pthread_mutex_unlock(&g_iau2_lock);
	}
	g_iau2_stock.ctrlr_disconnect_qpair(ctrlr, qpair);
}

/* -EBUSY while a qpair or an IAU2 IO is left (a DETACH would orphan it), else the detach (its -EBUSY / -ETIMEDOUT keep
 * the group) */
static int
iau2_pg_destroy(struct spdk_nvme_transport_poll_group *tg)
{
	struct nvme_iau2_att *a = &SPDK_CONTAINEROF(tg, struct nvme_iau2_pg, pg.group)->att;
	int rc = 0;

	if (!STAILQ_EMPTY(&tg->connected_qpairs) || !STAILQ_EMPTY(&tg->disconnected_qpairs) || a->inflight != 0) {
		return -EBUSY;
	}
	if (a->desc != NULL) {
		/* shortcut: the controller carrying the registration must outlive the group (perf destroys groups first) */
		pthread_mutex_lock(&g_iau2_lock);
		rc = iau2_detach(a);
		pthread_mutex_unlock(&g_iau2_lock);
	}

	return rc != 0 ? rc : g_iau2_stock.poll_group_destroy(tg);
}

void
nvme_iau2_select_ops(struct spdk_nvme_transport_ops *ops)
{
	if (!g_nvme_iau_cfg.iau2) {
		return;
	}
	if (!iau2_bit_ok()) {
		fprintf(stderr, "IAU_TILE_CONFIG_ERROR iau2 is not 0x80 of qpair byte 12 (nvme_iau_hook_rw())\n");
		abort();
	}
	g_iau2_stock = *ops;
	ops->ctrlr_connect_qpair = iau2_connect_qpair;
	ops->ctrlr_disconnect_qpair = iau2_disconnect_qpair;
	ops->poll_group_create = iau2_pg_create;
	ops->poll_group_process_completions = nvme_iau2_pg_process_completions;
	ops->poll_group_destroy = iau2_pg_destroy;
	ops->poll_group_remove = iau2_pg_remove;
	ops->qpair_submit_request = iau2_submit_request;
	ops->ctrlr_get_max_sges = iau2_max_sges;
	fprintf(stderr, "IAU2_OPS desc_lines=%u rec_lines=%u queues_per_drive=%u queue_positions=%u detach_us=%u "
		"db_batch=%u max_inflight=%u reset=%s instances=%u\n", IAU2_DESC_LINES, IAU2_REC_LINES, IAU2_QUEUES_PER_DRIVE,
		IAU2_QUEUE_POSITIONS, g_nvme_iau2_detach_us, g_nvme_iau_cfg.iau2_db_batch, NVME_IAU2_MAX_INFLIGHT,
		g_nvme_iau_cfg.iau2_reset ? "retry" : "giveup",
		g_nvme_iau_cfg.iau2_instances > 1 ? g_nvme_iau_cfg.iau2_instances : 1);
}
