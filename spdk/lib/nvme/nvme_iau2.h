/*   SPDX-License-Identifier: BSD-3-Clause
 *   IAU2 host driver (the contract: spdk/include/spdk_internal/iau2_abi.h). Task 10: selection, attach, detach.
 *   Task 11: submit and poll (D-024). Task 12 (first half): the request path for every other IO command.
 *
 *   Selection: SPDK_IAU2=1 (nvme_iau_cfg_load() calls nvme_iau2_cfg_check(); a bad combination aborts with
 *   IAU_TILE_CONFIG_ERROR) replaces the vfio-user transport's qpair connect and poll-group create / process / destroy
 *   (nvme_iau2_select_ops(), evidence line IAU2_OPS), the transport's request submit (the request path) and its SGE
 *   limit (NVME_MAX_SGL_DESCRIPTORS instead of 1: a scattered IO stays one request, one IAU2 list). Without it nothing
 *   changes (nvme_iau2_select_ops() and
 *   nvme_iau2_ctrlr_add() return at once).
 *   Drives: a controller is drive d in the order this process constructs them (nvme_vfio_user.c calls
 *   nvme_iau2_ctrlr_add(), which maps its IAU2 page, BAR0 + IAU2_BAR0_PAGE_OFFSET). Drive d's I/O queues are window
 *   queues d * IAU2_QUEUES_PER_DRIVE + i, created once, at the first IAU2 qpair connect of the controller, through the
 *   stock admin path: per window queue one qid, Create I/O CQ at IAU2_CQ_ADDR(q, 0) then Create I/O SQ at
 *   IAU2_SQ_ADDR(q, 0) on that CQ, IAU2_QUEUE_POSITIONS entries, physically contiguous, IEN=0 (the target's
 *   iau2_face_check()). Then the controller's first active namespace (the one the target's drive serves) gets
 *   iau2_drive1 = d + 1 when it has no metadata, no protection and no stripe (the request-free submit); without
 *   metadata and protection it is the drive's served namespace (nsid, block size: the request path, also with a
 *   stripe, whose splits the stock layer makes); IOs to any other namespace take the stock path.
 *   Attachment: one per poll group (SPDK_PERF_WORKER_GROUP=1: one per perf worker), a core of the IAU. Its rings
 *   (spdk_zmalloc) are registered at the group's first IAU2 qpair connect in block <core> of that qpair's
 *   controller's IAU2 page, core = the lowest id free in this process: ring fields, core id, doorbell 0, then
 *   REGISTERED = 1 (release store, last). The target refuses a bad block silently, so the attach probes it: the
 *   zeroed ring's first line (two empty descriptors) and doorbell 2; a mapped core answers with a FETCHED record in
 *   record line 0 within g_nvme_iau2_detach_us, else the connect fails (no IO is ever written to a refused core).
 *   Evidence IAU2_ATTACH core=<id> drives=<n> each time a connect gives the core a new drive.
 *   Submit (nvme_iau2_rw(), reached from the four contiguous entries of nvme_ns_cmd.c through nvme_iau_hook_rw() on
 *   qpair->iau2): no request object. An IO that it does not take (namespace not marked, metadata, io_flags other than
 *   FUA / LIMITED_RETRY, more blocks than the namespace's sectors_per_max_io, buffer not 4 B aligned, a 257th distinct
 *   callback) goes to the stock body (a sibcall of nvme_ns_cmd_rw_contig()), whose request (or the stock split's
 *   children, at the transfer limit and stripe boundaries) reaches the request path. -ENOMEM while NVME_IAU2_MAX_INFLIGHT IOs are in flight or the descriptor ring has no
 *   room (from the FETCHED counts). Else one descriptor (four stores), no doorbell (with delay_cmd_submit off on any of
 *   the group's qpairs: a doorbell per IO).
 *   Poll (nvme_iau2_pg_process_completions()): record lines while present (position 0 VALID with the lap's LAP),
 *   up to four records each, the next line prefetched; FETCHED records set the fetched count; a doorbell after every
 *   SPDK_IAU2_DB_BATCH records and at the pass end (the batch end of the submits the callbacks made), each followed by
 *   the c spin (SPDK_DB_COST_IAU_NS); then the stock pass (the qpairs' own queues) while they may have work (connect,
 *   declined IOs, a disconnect) and every NVME_IAU2_SWEEP polls.
 *   No-request entries (FN-1): flush, write zeroes, verify, compare (and _with_md), comparev, readv, writev (and their
 *   _with_md), dataset management, and read_ext / write_ext / readv_ext / writev_ext whose opts carry no memory domain,
 *   accel sequence or cdw13 (then the IOs of read / write / readv / writev). Their public symbols are nvme_iau2.o's: endbr64, a testb of qpair->iau2, a jne to
 *   nvme_iau2_<name>() and a jmp to the stock body (nvme_ns_cmd.c's weak definition, by its alias
 *   nvme_ns_cmd_<name>_stock), the arguments untouched. nvme_iau2_<name>() writes one descriptor without a request
 *   object, cb_arg the caller's (an ABORT by it matches): the callback's index (the caller's; for an IO with a list
 *   g_iau2_vld[core], which finds the list in the attachment being polled), the op, FUA / LIMITED_RETRY, the count, the starting block (deallocate: the attributes) and the
 *   buffer (scattered: IAU2_F_LIST and a list of SGL Data Block descriptors; deallocate: the ranges copied into a list;
 *   both from the attachment's pool, NVME_IAU2_LISTS = one list per IO the in-flight bound allows, so no IO ever finds
 *   it empty; found again at the final record by cb_arg in a hash, so a second list IO with a cb_arg already in flight
 *   goes to the stock body). -ENOMEM at the in-flight bound or without ring room, as nvme_iau2_rw(). The stock body
 *   takes what a descriptor cannot carry (metadata, an application tag,
 *   flags beyond FUA / LIMITED_RETRY, a buffer not dword aligned, a namespace not the drive's, more blocks than the
 *   transfer limit or 16 bits, a scattered or compare IO on a namespace with a stripe, a drive without SGL support,
 *   more SGEs than a list, deallocate with 0 or more than 256 ranges or other attribute bits, the callback table full;
 *   for an _ext entry opts with a memory domain, an accel sequence or cdw13); its request then meets the request path.
 *   Request path (iau2_submit_request(), the transport's qpair_submit_request for IAU2 qpairs): the request the stock
 *   layer built (the stock split's children, split_children=; the declines of the entries; the _ext forms; vendor and
 *   other IO commands through spdk_nvme_ctrlr_cmd_io_raw()) becomes one descriptor when the IAU can carry it: its own op when the IAU's command build gives exactly the request's
 *   command (READ / WRITE / COMPARE / WRITE_ZEROES / VERIFY with only FUA / LIMITED_RETRY in cdw12 and cdw13-15 zero;
 *   FLUSH with cdw10-15 zero; DSM with ranges minus 1 in the count and the attributes in the starting block, the
 *   buffer = the stock entry's copy of the range list; all for the drive's namespace: iau2_host_op(), shared with the
 *   model cross-check), else IAU2_OP_PASSTHRU (FN-5: also any command for another namespace) with buf = the request's own 64-byte
 *   command (the IAU copies it at intake, D-039; its data pointer set here: PRP up to two pages, else one SGL Data
 *   Block on a drive with SGL support). A scattered payload of READ / WRITE / COMPARE: IAU2_F_LIST, its SGEs as SGL
 *   Data Block descriptors in a list from the attachment's pool (NVME_IAU2_LISTS of NVME_IAU2_LIST_ENTRIES, DMA
 *   memory, allocated at attach; the list returns at the IO's final record), entries minus 1 in w0 bits 48-63 (D-036).
 *   The callback is the request path's own (iau2_req_done(), iau2_list_done() for a list; an index each in the
 *   callback table): the request is freed and its callback called as the stock completion does
 *   (nvme_complete_request(); a split parent completes once, with native SPDK's status: nvme_cb_complete_child()
 *   keeps the last failing child's, CN-7). The qpair's num_outstanding_reqs does not
 *   count a request the IAU2 path holds (as the request-free IOs), so the stock pass does not run for it. Else the
 *   qpair's own queue (the stock submit), counted declined= (metadata, fused (also fused=: a pair would need the IAU
 *   to put both halves on one queue, adjacent, in one announce), an accel sequence or memory domain, a buffer not dword aligned, a scattered IO on a drive without SGL support or beyond one list or with
 *   a bit bucket, a scattered pass-through, a pass-through above two pages without SGL) or cb_fallback= (the callback
 *   table has no index for the request path). -EAGAIN at the in-flight bound or without ring room (never for a list:
 *   the pool holds one per IO in flight; counted refused_inflight= / refused_room=): the stock layer queues the request (as for a PCIe queue without a free tracker) and the stock pass resubmits it,
 *   so a split parent never loses a child to a full ring (with -ENOMEM the stock layer would drop the remaining
 *   children and complete the parent from the submitted ones' status alone).
 *   Detach at poll-group destroy (no qpair left and no IO in flight, else -EBUSY): IAU2_STATS, a DETACH descriptor
 *   (the line padded with an empty one) and its doorbell, then the rings are freed once REGISTERED reads 0, waiting at
 *   most g_nvme_iau2_detach_us; on a timeout the rings are kept (the engine may still write them) and destroy returns
 *   -ETIMEDOUT (a later destroy waits again).
 *   Controller reset and failure (Task 12c), hooked at the admin queue's disconnect (the transport's
 *   ctrlr_disconnect_qpair): a reset's start (nvme_ctrlr_disconnect(): spdk_nvme_ctrlr_reset(), spdk_nvme_ctrlr_disconnect())
 *   marks the drive down; its window queues are created again (same qids, the namespace read again) at the first
 *   IAU2 qpair connect after it, i.e. in the reset's reconnect; a failure (nvme_ctrlr_fail(), also a reset that
 *   fails) marks it dead. The drive commands go from the stock pass of one attachment using the drive (the first that
 *   sees them; the command after a DRIVE_DOWN from the same one, so the IAU executes them in order, or from any
 *   attachment using the drive once that one detached: its DOWN was executed; the IAU's walk covers every core's
 *   IOs of the drive, the answer goes to the sender): a reset DRIVE_DOWN, then, once the queues exist again,
 *   DRIVE_GIVEUP_ALL (SPDK_IAU2_RESET=giveup, the default) or DRIVE_RETRY_ALL (=retry: the IOs survive the reset);
 *   a failure DRIVE_DOWN and the dead drive's DRIVE_GIVEUP_ALL. Statuses are native SPDK's (PCIe; CN-7): an IO the
 *   IAU holds ends as an outstanding tracker does (Aborted - By Request; DNR = the qpairs' abort_dnr after a reset
 *   (nvme_qpair_check_enabled() -> nvme_transport_qpair_abort_reqs()), 1 for a failed controller (its qpairs' delete,
 *   nvme_pcie_ctrlr_delete_io_qpair())); one the host holds (refused BUSY, never admitted) and the qpairs' queued
 *   requests as queued requests do (Aborted - SQ Deletion, abort_dnr; nvme_qpair_abort_queued_reqs()); after a reset
 *   (both modes) the IOs declined to the qpairs' own queues, which the reset deleted, as PCIe's re-enable aborts them
 *   (nvme_transport_qpair_abort_reqs(): Aborted - By Request, abort_dnr). While its drive is down the host holds a
 *   drive's refused descriptors (IOs, RETRYs; other drives' go); after a give-up it ends them and aborts its qpairs'
 *   queued requests, after RETRY_ALL it sends them; a dead drive's are ended when met, and its namespaces are unmarked
 *   (new IOs take the stock bodies: -ENXIO on a failed controller, as native). A refused RETRY_ALL (the IAU did not see
 *   the queues created again) is followed by a dead give-up.
 *   IO qpair disconnect (spdk_nvme_ctrlr_disconnect_io_qpair(), spdk_nvme_ctrlr_free_io_qpair(), a stock pass after a
 *   reset set its failure reason): iau2 off only (new IOs take the stock path, which refuses a disconnected qpair; no
 *   wait: it may hold the controller's lock that a reset its IOs wait for needs). The free drains at its start, where it
 *   holds no lock (nvme_iau2_defer_free(), called by nvme_ctrlr.c for iau_kind IAU2): the group's IAU2 IOs to their
 *   final records (iau2_drain(): the hot path does not record an IO's qpair, so all of the group's; its new IAU2 IOs
 *   refused meanwhile), so no record names a freed qpair's request; a free inside one of the group's record passes is
 *   deferred as stock defers one inside its completion context, and the stock pass runs it. A removal from the group
 *   (poll_group_remove, a disconnected qpair) drains the same way, since the free after it no longer knows the group.
 *   A free or removal gives every drive of the group that sits between a reset's start and its reconnect up first
 *   (dead: Aborted - By Request, DNR 1 for a controller failed or going away as its qpairs' delete ends commands, else
 *   the reset's abort_dnr), so the drain does not wait for queues that may never come back.
 *   Every IAU2 qpair keeps its stock queue (the declines use it); its iau_kind is NVME_IAU_KIND_IAU2 (3), which has
 *   NVME_IAU_KIND_S2's bit: nvme_iau_fast_rw() would route it to S2, so IAU2 qpairs keep iau_fast 0 and set iau2.
 */
#ifndef SPDK_NVME_IAU2_H
#define SPDK_NVME_IAU2_H

#include "spdk/stdinc.h"
#include "spdk_internal/iau2_abi.h"
#include "spdk_internal/iau2_host.h"
#include "nvme_internal.h"
#include "nvme_pcie_internal.h"

#define NVME_IAU2_DRIVES	(IAU2_WIN_QUEUES / IAU2_QUEUES_PER_DRIVE)
#define NVME_IAU2_DETACH_US	1000000u	/* the bound on an engine answer: the attach probe, REGISTERED 0 */
#define NVME_IAU2_DB_BATCH_DEFAULT	64u	/* SPDK_IAU2_DB_BATCH: records a pass consumes between doorbells */
/* IOs in flight per core (D-040, amended in the Task 12c review). The engine never learns how far the core read its
 * record ring, so the ring must hold every line it can write: two per IO in flight (a TIMEOUT notice and the late final
 * record, each alone in its line; an ERROR notice adds none, its final record follows the core's answer), one FETCHED
 * line per descriptor line not yet reported fetched (at most IAU2_DESC_LINES), and the answers of the drive commands a
 * reset pushes past the bound (at most two per drive: DRIVE_DOWN and its follow-up). An exception's two positions
 * never span lines. */
#define NVME_IAU2_MAX_INFLIGHT	((IAU2_REC_LINES - IAU2_DESC_LINES - 2 * NVME_IAU2_DRIVES) / 2)
SPDK_STATIC_ASSERT(NVME_IAU2_MAX_INFLIGHT >= 1024, "the headline cell's 1,024 IOs in flight per core fit");
#define NVME_IAU2_PASS_RECORDS	1024u	/* a pass's record budget when the caller gives none */
#define NVME_IAU2_SWEEP		64u	/* polls between stock passes while the stock path has no work */
#define NVME_IAU2_IO_FLAGS	(SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS | SPDK_NVME_IO_FLAGS_LIMITED_RETRY)
/* pointer lists per attachment: one per IO the in-flight bound allows (7.5 MiB DMA memory), so no list IO of up to
 * NVME_IAU2_LIST_ENTRIES SGEs or 256 ranges finds the pool empty */
#define NVME_IAU2_LISTS		NVME_IAU2_MAX_INFLIGHT
#define NVME_IAU2_LIST_ENTRIES	256u	/* SGL Data Block descriptors per list: one 4 KiB page */

struct nvme_iau2_stats {	/* IAU2_STATS */
	uint64_t	submitted;	/* IO descriptors written */
	uint64_t	records;	/* records consumed other than FETCHED (an exception once) */
	uint64_t	busy;		/* exception records of kind BUSY */
	uint64_t	exc;		/* other exception records */
	uint64_t	doorbells;	/* doorbell stores of the IO path */
	uint64_t	lines;		/* record lines consumed */
	uint64_t	cb_fallback;	/* IOs sent the stock way: the callback table was full */
	uint64_t	declined;	/* IOs sent the stock way: not an IAU2 IO */
	uint64_t	req;		/* IO descriptors of the request path (in submitted) */
	uint64_t	split_children;	/* of them: children of the stock split */
	uint64_t	fused;		/* fused commands (in declined: the stock queue) */
};

struct nvme_iau2_att;
struct nvme_iau2_list {		/* a pointer list of the pool: the IO it serves */
	struct nvme_request	*req;	/* the request path's; NULL: a no-request entry's */
	struct nvme_iau2_att	*a;
	void			*arg;	/* a no-request entry's: cb_arg (its descriptor's, the hash key) and callback */
	spdk_nvme_cmd_cb	fn;
	uint32_t		next;	/* free: the next free list's index + 1, 0 none */
	uint32_t		hnext;	/* in use by a no-request entry: the next in its hash chain, index + 1 */
};
#define NVME_IAU2_LHASH		2048u	/* hash chains of the no-request lists (by cb_arg) */
#define NVME_IAU2_ABORTS	64u	/* abort calls in flight per attachment */
#define NVME_IAU2_OP_CANCELLED	0xFFu	/* a held descriptor an abort ended (host-private op, never sent) */

/* descriptors the host sends again (Task 12b): wq the ones a BUSY refused (IOs, RETRYs), rq answers and drive commands
 * that found no ring room. wq: an IO's descriptor or its RETRY, one at a time, so at most twice the IOs in flight. rq:
 * an answer can outlive its IO's final record (a late completion went first; the slot stays held in the IAU until the
 * answer), so each held one counts in inflight while it waits (Task 12c: +1 at the hold, -1 when it goes into the
 * ring); new IOs stop at NVME_IAU2_MAX_INFLIGHT, so held answers <= inflight <= 2 x NVME_IAU2_MAX_INFLIGHT (plus a
 * reset's few drive commands), and the group's destroy waits for them. Both queues: twice the bound (an overflow
 * stops the process, it never overwrites) */
#define NVME_IAU2_RQ		(2 * NVME_IAU2_MAX_INFLIGHT)
struct nvme_iau2_rq {
	uint32_t		head, n;
	struct iau2_desc	d[NVME_IAU2_RQ];
};

struct nvme_iau2_abort {	/* spdk_nvme_ctrlr_cmd_abort_ext() on an IAU2 qpair, until its ABORT's answer */
	spdk_nvme_cmd_cb	fn;
	void			*arg;
	uint32_t		cancelled;	/* held descriptors (and queued requests) it ended in the host */
	bool			busy;
};

/* A core of the IAU: one per poll group. The submit fields share the first line. */
struct nvme_iau2_att {
	struct iau2_desc	*desc;		/* IAU2_DESC_LINES * 2 descriptors; NULL: not attached */
	uint64_t		pos;		/* descriptor positions written (the doorbell's unit) */
	uint64_t		rung;		/* the doorbell's value */
	uint32_t		fetched;	/* lines the engine reported fetched (FETCHED cdw0, 32 bits) */
	uint32_t		inflight;	/* IOs written whose final record is not consumed */
	spdk_nvme_cmd_cb	last_cb;	/* the callback last looked up (iau2_cb_nop: none yet) */
	uint32_t		last_idx;	/* its index */
	uint8_t			db_now;		/* a qpair without delay_cmd_submit: a doorbell at every submit */
	uint8_t			stock;		/* the stock pass runs at the next poll */
	bool			detaching;	/* DETACH sent, REGISTERED not yet read 0 */
	struct iau2_rec		*rec;		/* IAU2_REC_LINES * 4 records */
	uint32_t		rhead;		/* record lines consumed: line rhead % IAU2_REC_LINES, LAP its lap's parity */
	uint32_t		db_batch;	/* records between doorbells in a pass (UINT32_MAX: pass end only) */
	uint32_t		sweep;		/* polls since the last stock pass */
	uint32_t		ncb;		/* callbacks in cb */
	volatile uint8_t	*reg;		/* its registration block */
	uint32_t		core;
	uint64_t		drives;		/* bit d: a qpair of drive d connected in this group */
	struct nvme_iau2_stats	st;
	spdk_nvme_cmd_cb	cb[IAU2_CB_TABLE];	/* callback index -> function (a NULL callback: iau2_cb_nop) */
	uint16_t		req_idx1, list_idx1;	/* the request path's callback indexes + 1 (0: none yet) */
	uint32_t		lfree;		/* the first free list's index + 1, 0: none */
	struct spdk_nvme_sgl_descriptor	*lbuf;	/* NVME_IAU2_LISTS lists of NVME_IAU2_LIST_ENTRIES (DMA memory) */
	struct nvme_iau2_list	lent[NVME_IAU2_LISTS];
	uint32_t		lhash[NVME_IAU2_LHASH];	/* chain heads, list index + 1 */
	/* the exception slow path (Task 12b), after every field the submit and poll touch */
	struct nvme_iau2_rq	rq;		/* answers without ring room: at the next FETCHED record or poll */
	struct nvme_iau2_rq	wq;		/* descriptors a BUSY refused: at stock passes (a back-off) */
	uint16_t		abort_idx1;	/* iau2_abort_done()'s callback index + 1 (0: none yet) */
	struct nvme_iau2_abort	ab[NVME_IAU2_ABORTS];
	struct {
		uint64_t	resent;		/* descriptors sent again (after BUSY) */
		uint64_t	retries;	/* RETRY answers to notices */
		uint64_t	giveups;	/* GIVEUP answers to notices */
		uint64_t	aborts;		/* ABORT descriptors */
		uint64_t	cancelled;	/* held IO descriptors an abort ended in the host */
		uint64_t	drvcmds;	/* drive commands (DRIVE_DOWN, _RETRY_ALL, _GIVEUP_ALL; Task 12c) */
		uint64_t	ended;		/* held IO descriptors a reset's give-up or a dead drive ended in the host */
		/* plan 2026-12-21: request-path refusals (-EAGAIN) by cause, the in-flight bound first (a queued request
		 * refused again counts again), and the most requests the stock layer held on the group's qpairs at a
		 * stock pass (their num_outstanding_reqs: the queued ones, also declined ones in their own queues and
		 * split parents) */
		uint64_t	refused_inflight, refused_room, queued_max;
		uint64_t	refused_free;	/* request-free submits refused with -ENOMEM (nvme_iau2_rw, iau2_e_check) */
	} xs;
	/* controller reset, failure and qpair teardown (Task 12c) */
	uint16_t		drv_idx1;	/* iau2_drive_done()'s callback index + 1 (0: none yet) */
	uint8_t			in_stock;	/* iau2_stock_pass() runs (its callbacks may drain this attachment) */
	uint8_t			draining;	/* iau2_drain() runs */
	uint32_t		rst_gen;	/* the reset generation this attachment last acted on (g_iau2_rst_gen) */
	uint32_t		epoch[NVME_IAU2_DRIVES];	/* per drive: the last follow-up command it acted on */
	uint64_t		xinst;		/* Task 14d step 4: its qpairs of another instance's drive (stock) */
} __attribute__((aligned(64)));

struct nvme_iau2_pg {
	struct nvme_pcie_poll_group	pg;	/* first: the stock destroy frees the group */
	struct nvme_iau2_att		att;
};

struct nvme_iau_cfg;
struct vfio_device;
extern uint32_t g_nvme_iau2_detach_us;	/* NVME_IAU2_DETACH_US; only tests change it */

/* SPDK_IAU2=1 with the parsed configuration c: 0, or -EINVAL with err naming the offending variable or combination */
int nvme_iau2_cfg_check(const struct nvme_iau_cfg *c, char *err, size_t errlen);
/* ops = the vfio-user table; with SPDK_IAU2=1 its qpair connect and poll-group create / process / destroy become
 * IAU2's (prints IAU2_OPS), else nothing changes */
void nvme_iau2_select_ops(struct spdk_nvme_transport_ops *ops);
/* a constructed controller on vfio-user device dev: with SPDK_IAU2=1 its IAU2 page is mapped and it becomes the next
 * drive (-ENXIO: the page is not mappable; -ENOSPC: no drive number left), else 0 and nothing happens; with
 * SPDK_IAU2_INSTANCES > 1 it is numbered at its first IAU2 connect instead (the lowest free d = that group's core id
 * mod m, Task 14d step 4) */
int nvme_iau2_ctrlr_add(struct spdk_nvme_ctrlr *ctrlr, struct vfio_device *dev);
/* at the controller's destruct; its drive number is not reused */
void nvme_iau2_ctrlr_remove(struct spdk_nvme_ctrlr *ctrlr);
/* the IAU2 submit of a contiguous read / write (nvme_iau_hook_rw(), nvme_ns_cmd_rw_contig()'s arguments): 0, -ENOMEM,
 * or the stock body's result for an IO it declines */
int nvme_iau2_rw(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, void *metadata, uint64_t lba,
		 uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t opc, uint32_t io_flags,
		 uint16_t apptag_mask, uint16_t apptag);

/* the no-request entries (FN-1): the public entries' arguments; 0, -ENOMEM, or the stock body's result */
int nvme_iau2_flush(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, spdk_nvme_cmd_cb cb_fn, void *cb_arg);
int nvme_iau2_write_zeroes(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba, uint32_t lba_count,
			   spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags);
int nvme_iau2_verify(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba, uint32_t lba_count,
		     spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags);
int nvme_iau2_compare(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, uint64_t lba,
		      uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags);
int nvme_iau2_compare_with_md(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *buffer, void *metadata,
			      uint64_t lba, uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags,
			      uint16_t apptag_mask, uint16_t apptag);
#define NVME_IAU2_VEC_ARGS struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba, uint32_t lba_count, \
	spdk_nvme_cmd_cb cb_fn, void *cb_arg, uint32_t io_flags, spdk_nvme_req_reset_sgl_cb reset_sgl_fn, \
	spdk_nvme_req_next_sge_cb next_sge_fn
int nvme_iau2_comparev(NVME_IAU2_VEC_ARGS);
int nvme_iau2_readv(NVME_IAU2_VEC_ARGS);
int nvme_iau2_writev(NVME_IAU2_VEC_ARGS);
int nvme_iau2_comparev_with_md(NVME_IAU2_VEC_ARGS, void *metadata, uint16_t apptag_mask, uint16_t apptag);
int nvme_iau2_readv_with_md(NVME_IAU2_VEC_ARGS, void *metadata, uint16_t apptag_mask, uint16_t apptag);
int nvme_iau2_writev_with_md(NVME_IAU2_VEC_ARGS, void *metadata, uint16_t apptag_mask, uint16_t apptag);
int nvme_iau2_dataset_management(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint32_t type,
				 const struct spdk_nvme_dsm_range *ranges, uint16_t num_ranges, spdk_nvme_cmd_cb cb_fn,
				 void *cb_arg);
int nvme_iau2_read_ext(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *payload, uint64_t lba,
		       uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, struct spdk_nvme_ns_cmd_ext_io_opts *opts);
int nvme_iau2_write_ext(struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, void *payload, uint64_t lba,
			uint32_t lba_count, spdk_nvme_cmd_cb cb_fn, void *cb_arg, struct spdk_nvme_ns_cmd_ext_io_opts *opts);
#define NVME_IAU2_VEXT_ARGS struct spdk_nvme_ns *ns, struct spdk_nvme_qpair *qpair, uint64_t lba, uint32_t lba_count, \
	spdk_nvme_cmd_cb cb_fn, void *cb_arg, spdk_nvme_req_reset_sgl_cb reset_sgl_fn, \
	spdk_nvme_req_next_sge_cb next_sge_fn, struct spdk_nvme_ns_cmd_ext_io_opts *opts
int nvme_iau2_readv_ext(NVME_IAU2_VEXT_ARGS);
int nvme_iau2_writev_ext(NVME_IAU2_VEXT_ARGS);
/* spdk_nvme_ctrlr_cmd_abort_ext() on an IAU2 qpair (nvme_iau_ctrlr_cmd_abort_ext()): one ABORT by cmd_cb_arg for the
 * qpair's drive; cb_fn gets cdw0 bit 0 = 0 when an IO was cancelled. 0, -ENOMEM (no ring room, in-flight bound, abort
 * table or callback index), -ENXIO (not attached) */
int nvme_iau2_cmd_abort_ext(struct spdk_nvme_ctrlr *ctrlr, struct spdk_nvme_qpair *qpair, void *cmd_cb_arg,
			    spdk_nvme_cmd_cb cb_fn, void *cb_arg);
/* nvme_iau2_defer_free() (declared in nvme_internal.h for nvme_ctrlr.c): at spdk_nvme_ctrlr_free_io_qpair()'s start on
 * an IAU2 qpair (iau_kind), the group drained; true (the stock deferral, delete_after_completion_context, then run by
 * the stock pass) inside one of its group's record passes, which cannot drain, with IAU2 IOs of the group in flight */
/* nvme_ns_cmd.c's stock bodies of those entries (aliases of its weak definitions) */
#define NVME_IAU2_STOCK_DECL(name) extern __typeof__(spdk_nvme_ns_cmd_##name) nvme_ns_cmd_##name##_stock;
NVME_IAU2_STOCK_DECL(flush) NVME_IAU2_STOCK_DECL(write_zeroes) NVME_IAU2_STOCK_DECL(verify)
NVME_IAU2_STOCK_DECL(compare) NVME_IAU2_STOCK_DECL(compare_with_md) NVME_IAU2_STOCK_DECL(comparev)
NVME_IAU2_STOCK_DECL(comparev_with_md) NVME_IAU2_STOCK_DECL(readv) NVME_IAU2_STOCK_DECL(readv_with_md)
NVME_IAU2_STOCK_DECL(writev) NVME_IAU2_STOCK_DECL(writev_with_md) NVME_IAU2_STOCK_DECL(dataset_management)
NVME_IAU2_STOCK_DECL(read_ext) NVME_IAU2_STOCK_DECL(write_ext) NVME_IAU2_STOCK_DECL(readv_ext)
NVME_IAU2_STOCK_DECL(writev_ext)

#endif /* SPDK_NVME_IAU2_H */
