/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * IAU-next P4.5: the model target of the IAU tile host harness (iau_tile_target.c), seen from the host side
 * (iau_tile_harness.c).  Plain C types only: the target side includes the lib/nvmf headers, the host side the
 * lib/nvme ones, and the two define some IAU page macros with different spellings.
 *
 * The model is the vfio-user target in mode 5 serving tile queues, built from the real pieces: Create I/O SQ
 * runs iau_tile_queue_decide() on QCFG / QCFG2 of the IAU page, iau_tile_gcb_check() and (for a new ring)
 * iau_tile_gcb_fresh() on the host's GCB, iau_tile_ring_cfg() + iau_eng6_ring_init() and iau_tile_member_cfg() +
 * iau_eng6_member_init() + iau_eng6_member_add(), as sq_eng6_attach() does; Delete I/O SQ is
 * delete_sq_done(): the SSD stops (commands it scheduled but did not complete are dropped, F5), then
 * iau_eng6_member_detach(emit) and the ring unbind once its last member left; Delete I/O CQ releases the
 * route's reservation (iau_eng6_route_release(), the I2 trigger) when the ring still lives.  A model SSD
 * fetches SQEs up to its SQ doorbell and posts a CQE `lat` steps later, with a per-command status plan keyed
 * by cdw10 (the harness puts an IO id there).  One step = the SSD, then every engine ring.
 */
#ifndef IAU_TILE_MODEL_H
#define IAU_TILE_MODEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MT_MAXQ		65	/* qids 0..64 */
#define MT_MAXID	20000	/* io ids (cdw10) the SSD keeps a record of */

void mt_init(void *iau_page);	/* the 4 KiB IAU page (BAR0 0x5000) of controller 0; everything else reset */
/* P4.8: up to MT_MAXC controllers; their queues are their own, the engine rings the target's (keyed by the GCB
 * IOVA, shared). mt_select() names the controller the admin entry points and the per-qid accessors address. */
#define MT_MAXC	2
void mt_ctl_page(uint32_t c, void *iau_page);	/* controller c's IAU page (c 0 is mt_init()'s) */
void mt_select(uint32_t c);
uint32_t mt_selected(void);
/* admin commands as the target handles them: 0 = success, else the NVMe status word (sc << 1 | sct << 9) */
uint16_t mt_create_cq(uint16_t qid, uint64_t prp1, uint32_t entries);
uint16_t mt_create_sq(uint16_t qid, uint16_t cqid, uint64_t prp1, uint32_t entries);
uint16_t mt_delete_sq(uint16_t qid);
uint16_t mt_delete_cq(uint16_t qid);
/* V9: CC.EN 1 -> 0 (every member stops; then, as delete_sq_done() at disable: the SSD drops, detach(emit),
 * the rings unbind, the CQs go without a release) and the IAU page is zeroed (disable_ctrlr) */
void mt_disable(void);
/* the device disappears under queue qid (a hot removal): the member detaches without records (emit=false: no
 * access to the host's SQ, CQ or rings), the ring unbinds if it was the last, the SQ and CQ are gone */
void mt_vanish(uint16_t qid);
/* the next Create I/O SQ / Delete I/O SQ fails at the target (INVALID_FIELD; a failed Delete SQ leaves the SQ and
 * its member bound) */
void mt_fail_next_create_sq(void);
void mt_fail_next_delete_sq(void);
void mt_step(uint64_t now_us);		/* the SSD, then every engine ring */
/* P4.10d: the target stops answering (on): mt_step(), mt_ssd_step() and mt_engine_step() do nothing (no fetch, no
 * completion, no record) until mt_hold(false); its admin entry points still run */
void mt_hold(bool on);
void mt_ssd_step(void);			/* the SSD only (posted CQEs wait for the next engine poll) */
void mt_engine_step(uint64_t now_us);	/* the engine rings only */

/* SSD plan: the first fail_left executions of id complete with status (sc, sct, dnr); lat steps each */
void mt_plan(uint32_t id, uint8_t fail_left, uint8_t sct, uint8_t sc, bool dnr);
/* the cdw0 the SSD posts with a successful completion of SQE cid (the engine's tag): never 0, so a path that
 * drops cdw0 shows (P4.7e review m2); error completions post cdw0 = 0 */
static inline uint32_t mt_cdw0(uint16_t cid) { return 0xC0DE0000u | cid; }
void mt_set_lat(uint32_t lat);
void mt_set_lat_id(uint32_t id, uint32_t lat);	/* this id only (0 = the default) */
struct mt_seen {
	uint32_t	n;		/* executions fetched */
	uint16_t	cid[8];		/* the SQE cid of execution i (< 8) */
	uint8_t		sqe[2][64];	/* the first and the latest SQE */
};
const struct mt_seen *mt_seen(uint32_t id);
uint32_t mt_dropped(void);		/* SSD commands dropped at an SQ deletion */

/* target state */
bool mt_bound(uint16_t qid);		/* a tile member is bound to SQ qid */
bool mt_sq_exists(uint16_t qid);
bool mt_cq_exists(uint16_t qid);
uint32_t mt_rings(void);		/* engine rings bound */
uint32_t mt_releases(void);		/* route_release() calls that returned 0 */
const char *mt_last_refusal(void);	/* why the last Create I/O SQ failed ("" if none) */
/* a member STATS counter by key (IAU_ENG6_MEMBER_STATS), of the member bound to qid or, after its detach,
 * the last one detached from qid; a RING_END counter (IAU_ENG6_RING_STATS) of qid's ring likewise */
uint64_t mt_mstat(uint16_t qid, const char *key);
uint64_t mt_rstat(uint16_t qid, const char *key);
uint32_t mt_foreign_db(uint16_t qid);	/* host_ssd_db of qid's member (live or latched) */
uint8_t mt_member_gen(uint16_t qid);
/* P4.10a: the engine slots in use (busy + parked) of the member bound to qid (0 if none): equals the host's IO credits in
 * use (queue_depth) whenever no record is unconsumed and no descriptor unfetched (D13) */
uint32_t mt_inflight(uint16_t qid);
/* P4.10c: the target's IAU_TILE_CTX_SPILL=1 (P4.10b, P4.10e): Create I/O SQ checks the GCB's ctx region and carves the
 * route's block (s = credits) as sq_eng6_attach() does, before the member add (a refusal: Create I/O SQ fails with
 * mt_last_refusal() "IAU_ENGINE6_CTX_SPILL_REFUSED ... (CTX|CTX_FRAG|range)" or the region check's text, nothing
 * bound); such rings are polled by the spill engine (one 64 B slot-line store per fetch, one load per completion);
 * blocks are freed at the ring's unbind and the route's release, the map with its last reference */
void mt_spill(bool on);
uint64_t mt_ctx_private_bytes(uint32_t credits);			/* iau_tile_ctx_private_bytes(): A21, B(c) */
uint64_t mt_ctx_ring_bytes(uint32_t d_entries, uint32_t r_entries);	/* iau_tile_ctx_ring_bytes(): A21, M(U) */
uint32_t mt_ctxgcbs(void);			/* GCB ctx maps alive (references held) */
uint32_t mt_ctx_held(uint64_t gcb_iova, uint64_t *bytes);	/* blocks held in that GCB's map, their bytes */
bool mt_ctx_block(uint16_t qid, uint32_t *off, uint32_t *slots);	/* the bound member's block */
void mt_spill_counts(uint16_t qid, uint64_t *stores, uint64_t *loads);	/* live, or the last member detached */
/* P4.11 (S2): a mode 0 target (no IAU: plain SQs on the host's own doorbells, which mt_ctl_doorbells() names: SQ tail at
 * 2 q, CQ head at 2 q + 1, zeroed at a queue's create and at the disable); the D19 device-model error knob: every Nth
 * command an SQ schedules completes with (sct, sc, dnr) (0: off; a per-id mt_plan() status takes precedence) */
void mt_mode0(bool on);
void mt_ctl_doorbells(uint32_t c, volatile uint32_t *db);
void mt_fault_every(uint32_t every, uint8_t sct, uint8_t sc, bool dnr);
/* P4.11b (the P4.11 review's I1): a device that posts a CQE twice: the next execution of id completes with two CQEs back to
 * back (the same cid), the second with status (sct, sc, dnr) (0, 0, false: a success copy), before anything the SSD posts
 * later (used by the S2 cases, mode 0) */
void mt_dup(uint32_t id, uint8_t sct, uint8_t sc, bool dnr);

#endif /* IAU_TILE_MODEL_H */
