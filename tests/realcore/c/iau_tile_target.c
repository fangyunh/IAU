/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * IAU-next P4.5: the model vfio-user target (mode 5 serving IAU tile queues) and model SSD of the IAU tile host
 * harness.  iau_tile_model.h describes it; the decisions are the target's own code (vfio_user_iau_tile_bind.c) and
 * the engine is the real one (vfio_user_iau_tile.c), as sq_eng6_attach() / sq_eng6_detach() /
 * sq_eng6_cq_deleted() in spdk/lib/nvmf/vfio_user.c drive them. P4.10c: with mt_spill(true) the target's
 * IAU_TILE_CTX_SPILL=1 path too (P4.10b / P4.10e): the GCB ctx region checked and its route block carved by the glue
 * (iau_tile_gcb_ctx(), iau_tile_ctx_region_check(), iau_tile_ctxgcb_get(), iau_tile_ctx_alloc() + iau_tile_ctx_lines_check(),
 * iau_eng6_member_set_ctx() before the member add, iau_tile_ctx_undo() on a refusal), freed as vfio_user.c frees it
 * (gring_unlist()'s iau_tile_ctx_ring_free(), the release's iau_tile_ctx_free(), the member's iau_tile_ctxgcb_put()), and such a
 * ring polled by the spill copy of the engine (vfio_user_iau_tile_spill.c, iau_eng6_ring_poll_spill).
 * P4.11 (the S2 ablation): with mt_mode0(true) the target is mode 0 (no IAU): Create I/O SQ makes a plain SQ whose SQ tail
 * and CQ head doorbells are the host's own (mt_ctl_doorbells(), BAR0's doorbell area, which vfio-user maps into both
 * processes), zeroed at the queue's create and at the disable; the SSD fetches up to the host's SQ doorbell and posts
 * into the CQ while the host's CQ-head doorbell leaves room; mt_fault_every() is the D19 device-model error knob
 * (IAU_DEV_FAULT_ERR_EVERY: every Nth command an SQ schedules completes with the knob's status).
 */
#include "spdk/stdinc.h"
#include "spdk/nvme_spec.h"
#include "vfio_user_iau.h"
#include "vfio_user_iau_tile.h"
#include "vfio_user_iau_tile_bind.h"
#include "iau_tile_model.h"

#define MT_MAXPEND	4096

struct mt_cmd {
	uint16_t	cid;
	uint16_t	st;
	uint32_t	due;
};

struct mt_ring {
	bool			live;
	uint64_t		gcb_iova;
	struct iau_tile_gcb_view	view;
	struct iau_eng6_ring	ring;
	uint32_t		n_members;
	struct iau_tile_note	note[IAU_TILE_MAX_ROUTES];
	struct iau_tile_ctxgcb	*cg;	/* P4.10c: the GCB's ctx map with the knob on (no reference of its own, as gr->cg) */
};

struct mt_cq {
	bool				exists;
	volatile struct spdk_nvme_cpl	*cq;
	uint32_t			entries, db, tail, sq_ref;
	uint8_t				phase;
	volatile uint32_t		*dbp;	/* the CQ-head doorbell the SSD reads: &db (tile: the engine writes it) or the host's */
};

struct mt_sq {
	bool				exists;
	uint16_t			cqid;
	volatile struct spdk_nvme_cmd	*sq;
	uint32_t			entries, db, head;
	volatile uint32_t		*dbp;	/* the SQ-tail doorbell the SSD reads: &db (tile) or the host's (mode 0, P4.11) */
	uint32_t			fault_n;	/* P4.11: commands scheduled since the knob's last mark (D19) */
	struct mt_cmd			pend[MT_MAXPEND];
	uint32_t			np;
	struct iau_eng6_member		*m;
	struct mt_ring			*ring;
	/* after a detach: the member's and its ring's final counters */
	struct iau_eng6_mstats		last_m;
	struct iau_eng6_rstats		last_r;
	uint32_t			last_foreign;
	uint8_t				last_gen, has_last;
	/* P4.10c, the knob on: the member's reference to the GCB's ctx map, its block and slots */
	struct iau_tile_ctxgcb		*cg;
	uint32_t			ctx_off, ctx_s;
	uint64_t			last_spill_stores, last_spill_loads;
};

/* one controller of the target (P4.8: a poll group's members may come from two controllers; their rings are the
 * target's, keyed by the GCB IOVA, so shared across controllers) */
struct mt_ctl {
	volatile uint8_t	*page;
	volatile uint32_t	*hostdb;	/* P4.11: the host's doorbells (mode 0): SQ tail 2 q, CQ head 2 q + 1 */
	struct mt_cq		cq[MT_MAXQ];
	struct mt_sq		sq[MT_MAXQ];
};

static struct {
	struct mt_ctl		ctl[MT_MAXC];
	uint32_t		cur;		/* the controller the admin entry points and accessors address */
	struct mt_ring		*rings[16];
	uint32_t		step, lat, dropped, releases;
	uint8_t			fail_create_sq, fail_delete_sq;
	uint8_t			hold;		/* P4.10d: mt_hold() */
	uint8_t			spill;		/* P4.10c: mt_spill(), the target's IAU_TILE_CTX_SPILL=1 */
	uint8_t			mode0;		/* P4.11: mt_mode0(), a mode 0 target */
	struct {
		uint32_t	every;
		uint16_t	st;
	} fault;				/* P4.11: mt_fault_every(), the D19 knob */
	struct iau_tile_ctxgcb_list	ctxgcbs;	/* P4.10c: the GCB ctx maps (vt->ctxgcbs) */
	char			refusal[512];
	struct {
		uint8_t		fail_left, sct, sc, dnr;
		uint32_t	lat;
		uint8_t		dup;	/* P4.11b: mt_dup() armed */
		uint16_t	dup_st;	/* the copy's status */
	} plan[MT_MAXID];
	struct mt_seen		seen[MT_MAXID];
} g_mt;

#define C	(&g_mt.ctl[g_mt.cur])

static volatile uint64_t *
page64(uint32_t off)
{
	return (volatile uint64_t *)(C->page + (off - IAU_BAR0_UNCORE_PAGE_OFFSET));
}

static volatile uint32_t *
page32(uint32_t off)
{
	return (volatile uint32_t *)(C->page + (off - IAU_BAR0_UNCORE_PAGE_OFFSET));
}

void
mt_init(void *iau_page)
{
	uint32_t i, c;

	for (i = 0; i < 16; i++) {
		free(g_mt.rings[i]);
	}
	for (c = 0; c < MT_MAXC; c++) {
		for (i = 0; i < MT_MAXQ; i++) {
			if (g_mt.ctl[c].sq[i].m != NULL) {
				iau_eng6_member_fini(g_mt.ctl[c].sq[i].m);
				free(g_mt.ctl[c].sq[i].m);
			}
		}
	}
	memset(&g_mt, 0, sizeof(g_mt));
	TAILQ_INIT(&g_mt.ctxgcbs);
	g_mt.ctl[0].page = iau_page;
	g_mt.lat = 2;
}

void
mt_spill(bool on)
{
	g_mt.spill = on;
}

void
mt_mode0(bool on)
{
	g_mt.mode0 = on;
}

void
mt_ctl_doorbells(uint32_t c, volatile uint32_t *db)
{
	g_mt.ctl[c].hostdb = db;
}

void
mt_fault_every(uint32_t every, uint8_t sct, uint8_t sc, bool dnr)
{
	g_mt.fault.every = every;
	g_mt.fault.st = every != 0 ? iau_tile_status(sct, sc, dnr) : 0;
}

uint64_t
mt_ctx_private_bytes(uint32_t credits)
{
	return iau_tile_ctx_private_bytes(credits);
}

uint64_t
mt_ctx_ring_bytes(uint32_t d_entries, uint32_t r_entries)
{
	return iau_tile_ctx_ring_bytes(d_entries, r_entries);
}

uint32_t
mt_ctxgcbs(void)
{
	struct iau_tile_ctxgcb *cg;
	uint32_t n = 0;

	TAILQ_FOREACH(cg, &g_mt.ctxgcbs, link) {
		n++;
	}
	return n;
}

/* the route blocks held in the ctx map of GCB gcb_iova (0 if it has none) and their bytes */
uint32_t
mt_ctx_held(uint64_t gcb_iova, uint64_t *bytes)
{
	struct iau_tile_ctxgcb *cg;
	uint32_t n = 0, i;

	*bytes = 0;
	TAILQ_FOREACH(cg, &g_mt.ctxgcbs, link) {
		if (cg->gcb_iova != gcb_iova) {
			continue;
		}
		for (i = 0; i < IAU_TILE_MAX_ROUTES; i++) {
			if (cg->map.blk[i].len != 0) {
				n++;
				*bytes += cg->map.blk[i].len;
			}
		}
	}
	return n;
}

void
mt_ctl_page(uint32_t c, void *iau_page)
{
	g_mt.ctl[c].page = iau_page;
}

void
mt_select(uint32_t c)
{
	g_mt.cur = c < MT_MAXC ? c : 0;
}

uint32_t
mt_selected(void)
{
	return g_mt.cur;
}

static uint16_t
refuse(const char *why)
{
	snprintf(g_mt.refusal, sizeof(g_mt.refusal), "%s", why);
	fprintf(stderr, "MT_REFUSED %s\n", why);
	return iau_tile_status(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_INVALID_FIELD, true);
}

const char *
mt_last_refusal(void)
{
	return g_mt.refusal;
}

uint16_t
mt_create_cq(uint16_t qid, uint64_t prp1, uint32_t entries)
{
	struct mt_cq *c;

	if (qid == 0 || qid >= MT_MAXQ || C->cq[qid].exists) {
		return iau_tile_status(SPDK_NVME_SCT_COMMAND_SPECIFIC, SPDK_NVME_SC_INVALID_QUEUE_IDENTIFIER, true);
	}
	c = &C->cq[qid];
	memset(c, 0, sizeof(*c));
	c->exists = true;
	c->cq = (volatile struct spdk_nvme_cpl *)(uintptr_t)prp1;
	c->entries = entries;
	c->phase = 1;
	c->dbp = &c->db;
	if (g_mt.mode0 && C->hostdb != NULL) {
		c->dbp = &C->hostdb[2u * qid + 1];	/* mode 0: the host rings the CQ head (zeroed at the create) */
		*c->dbp = 0;
	}
	return 0;
}

static struct mt_ring *
ring_find(uint64_t gcb_iova, uint16_t k)
{
	uint32_t i;

	for (i = 0; i < 16; i++) {
		if (g_mt.rings[i] != NULL && g_mt.rings[i]->gcb_iova == gcb_iova && g_mt.rings[i]->view.k == k) {
			return g_mt.rings[i];
		}
	}
	return NULL;
}

uint16_t
mt_create_sq(uint16_t qid, uint16_t cqid, uint64_t prp1, uint32_t entries)
{
	struct mt_sq *s;
	struct mt_cq *c;
	struct iau_tile_qreg q;
	struct iau_tile_gcb_view v;
	struct iau_eng6_ring_cfg rc;
	struct iau_eng6_member_cfg mc;
	struct mt_ring *r;
	volatile struct iau_tile_gcb *gcb;
	char err[256], why[480], line[IAU_ENG6_LINE_MAX];
	struct iau_tile_ctx_region cr = { 0, 0 };
	struct iau_tile_ctxgcb *cg = NULL;
	struct iau_tile_ctx_undo cu = { 0 };
	uint32_t cs = 0, coff = 0;
	int d, i, cwhy = 0;

	g_mt.refusal[0] = '\0';
	if (g_mt.fail_create_sq) {
		g_mt.fail_create_sq = 0;
		return refuse("injected Create I/O SQ failure");
	}
	if (qid == 0 || qid >= MT_MAXQ || C->sq[qid].exists || cqid >= MT_MAXQ || !C->cq[cqid].exists) {
		return iau_tile_status(SPDK_NVME_SCT_COMMAND_SPECIFIC, SPDK_NVME_SC_INVALID_QUEUE_IDENTIFIER, true);
	}
	c = &C->cq[cqid];
	s = &C->sq[qid];
	if (g_mt.mode0) {
		/* P4.11: a mode 0 target (no IAU): a plain SQ on the host's doorbells */
		if (c->sq_ref != 0 || C->hostdb == NULL) {
			return refuse("mode 0: the CQ already has an SQ, or no host doorbells");
		}
		memset(s, 0, sizeof(*s));
		s->exists = true;
		s->cqid = cqid;
		s->sq = (volatile struct spdk_nvme_cmd *)(uintptr_t)prp1;
		s->entries = entries;
		s->dbp = &C->hostdb[2u * qid];
		*s->dbp = 0;
		c->sq_ref++;
		return 0;
	}
	/* sq_eng_connect(): QCFG2 picks the path (iau_tile_queue_decide()) */
	d = iau_tile_queue_decide(IAU_MODE_ENGINE, page64(IAU_QCFG_OFFSET)[qid], page64(IAU_QCFG2_OFFSET)[qid], &q);
	if (d != IAU_TILE_Q_TILE) {
		snprintf(why, sizeof(why), "qid %u: queue_decide %d (QCFG %#" PRIx64 " QCFG2 %#" PRIx64 ")", qid, d,
			 page64(IAU_QCFG_OFFSET)[qid], page64(IAU_QCFG2_OFFSET)[qid]);
		return refuse(why);
	}
	/* sq_eng6_attach(): BAR0 doorbells, a CQ of the SQ's own */
	if (c->sq_ref != 0) {
		return refuse("the CQ already has an SQ");
	}
	gcb = (volatile struct iau_tile_gcb *)(uintptr_t)q.gcb_iova;
	if (iau_tile_gcb_check(gcb, &q, qid, entries, &v, err, sizeof(err)) != 0) {
		snprintf(why, sizeof(why), "gcb_check: %s", err);
		return refuse(why);
	}
	if (g_mt.spill) {
		/* sq_eng6_attach()'s first section with the knob on: s = credits (the target's SLOT_POLICY), the region
		 * check, "this block alone fits", then the bind's reference to the GCB's map (P4.10e, I4) */
		cs = iau_tile_ctx_slots(IAU_TILE_SLOT_POLICY_TARGET, v.m_credits, v.m_entries);
		iau_tile_gcb_ctx(gcb, &cr);
		d = iau_tile_ctx_region_check(&cr, err, sizeof(err));
		if (d == 0 && cr.bytes < iau_tile_ctx_block_bytes(cs)) {
			snprintf(err, sizeof(err), "the region (%u B) cannot hold one %u-slot route block (%" PRIu64 " B)",
				 cr.bytes, cs, iau_tile_ctx_block_bytes(cs));
			d = -ENOSPC;
		}
		if (d == 0 && (cg = iau_tile_ctxgcb_get(&g_mt.ctxgcbs, q.gcb_iova, &cr, &d)) == NULL) {
			snprintf(err, sizeof(err), "%s", d == -EINVAL ? "the GCB is bound with another ctx region" :
				 "no memory for the GCB's ctx map");
		}
		if (d != 0) {
			snprintf(why, sizeof(why), "IAU_ENGINE6_CTX_SPILL_REFUSED qid=%u route=%u rc=%d: %s", qid, q.route, d,
				 err);
			return refuse(why);
		}
	}
	r = ring_find(q.gcb_iova, v.k);
	if (r != NULL && !iau_tile_gcb_same_ring(&r->view, &v)) {
		if (cg != NULL) {
			iau_tile_ctxgcb_put(&g_mt.ctxgcbs, cg);
		}
		return refuse("ring bound with another layout");
	}
	if (r == NULL) {
		if (iau_tile_gcb_fresh(gcb, &v, err, sizeof(err)) != 0) {
			snprintf(why, sizeof(why), "gcb_fresh: %s", err);
			return refuse(why);
		}
		for (i = 0; i < 16 && g_mt.rings[i] != NULL; i++) {
		}
		if (i == 16) {
			if (cg != NULL) {
				iau_tile_ctxgcb_put(&g_mt.ctxgcbs, cg);
			}
			return refuse("too many rings");
		}
		r = calloc(1, sizeof(*r));
		if (r == NULL) {
			if (cg != NULL) {
				iau_tile_ctxgcb_put(&g_mt.ctxgcbs, cg);
			}
			return refuse("ENOMEM");
		}
		r->gcb_iova = q.gcb_iova;
		r->view = v;
		r->cg = cg;	/* ng->cg = cg: the ring is polled by the spill copy */
		iau_tile_ring_cfg(&v, (volatile struct iau_tile_gcb *)gcb, (const volatile void *)(uintptr_t)v.d_iova,
			      (volatile void *)(uintptr_t)v.r_iova, &rc);
		if (iau_eng6_ring_init(&r->ring, &rc) != 0) {
			free(r);
			if (cg != NULL) {
				iau_tile_ctxgcb_put(&g_mt.ctxgcbs, cg);
			}
			return refuse("ring_init");
		}
		r->live = true;
		g_mt.rings[i] = r;
		iau_eng6_fmt_ring(line, sizeof(line), &r->ring, 0, 0);
		fprintf(stderr, "%s\n", line);
	}
	s->m = calloc(1, sizeof(*s->m));
	if (s->m == NULL) {
		snprintf(why, sizeof(why), "ENOMEM");
		goto unbind;
	}
	iau_tile_member_cfg(&v, &q, qid, (int)g_mt.cur, &mc);
	mc.ssd_sq = (volatile void *)(uintptr_t)prp1;
	mc.ssd_cq = c->cq;
	mc.sq_entries = entries;
	mc.cq_entries = c->entries;
	mc.ssd_sq_db = &s->db;
	mc.ssd_cq_db = &c->db;
	*page32(IAU_CQDB_SINK_OFFSET + 4u * qid) = 0;	/* the host's CQ-head doorbell lands here */
	mc.host_sink = page32(IAU_CQDB_SINK_OFFSET + 4u * qid);
	mc.echo = (volatile void *)(uintptr_t)v.m_echo_iova;
	if (iau_eng6_member_init(s->m, &mc) != 0) {
		free(s->m);
		s->m = NULL;
		snprintf(why, sizeof(why), "member_init credits=%u entries=%u cq_entries=%u nsid=%u lba_shift=%u gen=%u",
			 v.m_credits, v.m_entries, c->entries, v.m_nsid, v.m_lba_shift, v.m_gen);
		goto unbind;
	}
	if (cg != NULL) {
		/* sq_eng6_attach()'s second section: the route's block by iau_mmio's BIND step 7 with the member add, or
		 * nothing (the map as it was) */
		d = iau_tile_ctx_alloc(&cg->map, q.route, cs, &coff, &cu, &cwhy);
		if (d == 0 && iau_tile_ctx_lines_check(&cg->map, coff, cs) != 0) {
			d = -ERANGE;
		}
		if (d == 0) {
			d = iau_eng6_member_set_ctx(s->m, (uint8_t *)(uintptr_t)cr.iova + coff, (uint32_t)iau_tile_ctx_lines_bytes(cs),
						    cs);
		}
		if (d != 0) {
			iau_tile_ctx_undo(&cg->map, &cu);
			iau_eng6_member_fini(s->m);
			free(s->m);
			s->m = NULL;
			snprintf(why, sizeof(why), "IAU_ENGINE6_CTX_SPILL_REFUSED qid=%u route=%u rc=%d: no room for the route's "
				 "%u-slot block (%" PRIu64 " B) in the %u B region (%s)", qid, q.route, d, cs,
				 iau_tile_ctx_block_bytes(cs), cr.bytes, cwhy == IAU_TILE_CTX_R_SUM ? "CTX" : cwhy == IAU_TILE_CTX_R_FRAG ?
				 "CTX_FRAG" : "range");
			goto unbind;
		}
	}
	d = iau_eng6_member_add(&r->ring, s->m);
	if (d != 0) {
		if (cg != NULL) {
			iau_tile_ctx_undo(&cg->map, &cu);	/* the member is not in the ring: nothing spilled */
		}
		iau_eng6_member_fini(s->m);
		free(s->m);
		s->m = NULL;
		snprintf(why, sizeof(why), "IAU_ENGINE6_REFUSED qid=%u route=%u rc=%d", qid, q.route, d);
		goto unbind;
	}
	r->n_members++;
	iau_tile_note_bind(&r->note[q.route], 1 + (int)g_mt.cur, cqid, q.gen);
	iau_eng6_fmt_bind(line, sizeof(line), &r->ring, s->m, 0, 0);
	fprintf(stderr, "%s\n", line);
	s->exists = true;
	s->cqid = cqid;
	s->sq = (volatile struct spdk_nvme_cmd *)(uintptr_t)prp1;
	s->entries = entries;
	s->db = 0;
	s->dbp = &s->db;
	s->fault_n = 0;
	s->head = 0;
	s->np = 0;
	s->ring = r;
	s->has_last = 0;
	s->cg = cg;		/* the bind's reference is the member's now */
	s->ctx_off = coff;
	s->ctx_s = cs;
	c->sq_ref++;
	return 0;
unbind:
	if (r->n_members == 0) {
		for (i = 0; i < 16; i++) {
			if (g_mt.rings[i] == r) {
				g_mt.rings[i] = NULL;
			}
		}
		if (r->cg != NULL) {
			iau_tile_ctx_ring_free(&r->cg->map, r->view.nk, r->view.k);	/* gring_unlist() */
		}
		free(r);
	}
	if (cg != NULL) {
		iau_tile_ctxgcb_put(&g_mt.ctxgcbs, cg);	/* the bind's own reference */
	}
	return refuse(why);
}

/* sq_eng6_detach()'s end with the knob on: the ring's blocks go back when it leaves (gring_unlist()), then the
 * member's reference is dropped */
static void
ring_gone(struct mt_ring *r)
{
	uint32_t i;

	for (i = 0; i < 16; i++) {
		if (g_mt.rings[i] == r) {
			g_mt.rings[i] = NULL;
		}
	}
	if (r->cg != NULL) {
		iau_tile_ctx_ring_free(&r->cg->map, r->view.nk, r->view.k);
	}
	free(r);
}

static void
member_ctx_put(struct mt_sq *s)
{
	if (s->cg != NULL) {
		iau_tile_ctxgcb_put(&g_mt.ctxgcbs, s->cg);
		s->cg = NULL;
	}
}

/* delete_sq_done(): the SSD stopped serving the SQ (its scheduled commands are dropped, F5), then the member's
 * detach(emit) and, for the ring's last member, the unbind (RING_END) */
static void
sq_teardown(struct mt_sq *s, uint16_t qid)
{
	struct mt_ring *r = s->ring;
	char line[IAU_ENG6_LINE_MAX];

	g_mt.dropped += s->np;
	s->np = 0;
	if (s->m != NULL) {
		iau_eng6_member_detach(&r->ring, s->m, true);
		iau_eng6_fmt_stats(line, sizeof(line), &r->ring, s->m, 0);
		fprintf(stderr, "%s\n", line);
		s->last_m = s->m->st;
		s->last_foreign = iau_eng6_member_foreign_db(s->m);
		s->last_gen = s->m->gen;
		s->has_last = 1;
		iau_tile_note_detach(&r->note[s->m->route], false);
		s->last_spill_stores = s->m->spill_stores;
		s->last_spill_loads = s->m->spill_loads;
		iau_eng6_member_fini(s->m);
		free(s->m);
		s->m = NULL;
		s->last_r = r->ring.st;
		if (--r->n_members == 0) {
			iau_eng6_fmt_ring_end(line, sizeof(line), &r->ring, 0);
			fprintf(stderr, "%s\n", line);
			ring_gone(r);
		}
		member_ctx_put(s);
	}
	s->ring = NULL;
	C->cq[s->cqid].sq_ref--;
	s->exists = false;
}

void
mt_fail_next_create_sq(void)
{
	g_mt.fail_create_sq = 1;
}

void
mt_fail_next_delete_sq(void)
{
	g_mt.fail_delete_sq = 1;
}

uint16_t
mt_delete_sq(uint16_t qid)
{
	if (g_mt.fail_delete_sq) {
		g_mt.fail_delete_sq = 0;
		return iau_tile_status(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_INVALID_FIELD, true);
	}
	if (qid == 0 || qid >= MT_MAXQ || !C->sq[qid].exists) {
		return iau_tile_status(SPDK_NVME_SCT_COMMAND_SPECIFIC, SPDK_NVME_SC_INVALID_QUEUE_IDENTIFIER, true);
	}
	sq_teardown(&C->sq[qid], qid);
	return 0;
}

uint16_t
mt_delete_cq(uint16_t qid)
{
	uint32_t i, rt;
	uint8_t gen;

	if (qid == 0 || qid >= MT_MAXQ || !C->cq[qid].exists) {
		return iau_tile_status(SPDK_NVME_SCT_COMMAND_SPECIFIC, SPDK_NVME_SC_INVALID_QUEUE_IDENTIFIER, true);
	}
	if (C->cq[qid].sq_ref != 0) {
		return iau_tile_status(SPDK_NVME_SCT_COMMAND_SPECIFIC, SPDK_NVME_SC_INVALID_QUEUE_DELETION, true);
	}
	C->cq[qid].exists = false;
	/* host_delete_cq() -> sq_eng6_cq_deleted(): the reservation of the route bound to this CQ */
	for (i = 0; i < 16; i++) {
		struct mt_ring *r = g_mt.rings[i];

		for (rt = 0; r != NULL && rt < IAU_TILE_MAX_ROUTES; rt++) {
			if (iau_tile_note_cq_deleted(&r->note[rt], 1 + (int)g_mt.cur, qid, &gen) &&
			    iau_eng6_route_release(&r->ring, (uint16_t)rt, gen) == 0) {
				g_mt.releases++;
				if (r->cg != NULL) {
					iau_tile_ctx_free(&r->cg->map, (uint16_t)rt);	/* the reservation ended, so the block */
				}
			}
		}
	}
	return 0;
}

void
mt_disable(void)
{
	uint32_t q;

	for (q = 1; q < MT_MAXQ; q++) {
		if (C->sq[q].exists && C->sq[q].m != NULL) {
			iau_eng6_member_stop(&C->sq[q].ring->ring, C->sq[q].m);	/* V9 phase 1 */
		}
	}
	for (q = 1; q < MT_MAXQ; q++) {
		if (C->sq[q].exists) {
			sq_teardown(&C->sq[q], (uint16_t)q);	/* V9 phase 2 (target-internal: no release) */
		}
	}
	for (q = 1; q < MT_MAXQ; q++) {
		C->cq[q].exists = false;
	}
	memset((void *)C->page, 0, IAU_BAR0_UNCORE_PAGE_SIZE);	/* disable_ctrlr() */
	if (g_mt.mode0 && C->hostdb != NULL) {
		for (q = 2; q < 2 * MT_MAXQ; q++) {
			C->hostdb[q] = 0;	/* P4.11: the IO queues' doorbells reset with CC.EN = 0 */
		}
	}
}

void
mt_vanish(uint16_t qid)
{
	struct mt_sq *s;
	struct mt_ring *r;

	if (qid == 0 || qid >= MT_MAXQ || !C->sq[qid].exists) {
		return;
	}
	s = &C->sq[qid];
	r = s->ring;
	s->np = 0;
	if (s->m != NULL) {
		iau_eng6_member_detach(&r->ring, s->m, false);
		s->last_m = s->m->st;
		s->last_foreign = 0;
		s->last_gen = s->m->gen;
		s->has_last = 1;
		s->last_spill_stores = s->m->spill_stores;
		s->last_spill_loads = s->m->spill_loads;
		iau_eng6_member_fini(s->m);
		free(s->m);
		s->m = NULL;
		s->last_r = r->ring.st;
		if (--r->n_members == 0) {
			ring_gone(r);
		}
		member_ctx_put(s);
	}
	s->ring = NULL;
	C->cq[s->cqid].sq_ref--;
	C->cq[s->cqid].exists = false;
	s->exists = false;
}

static void ssd_step_ctl(void);

void
mt_hold(bool on)
{
	g_mt.hold = on;
}

void
mt_ssd_step(void)
{
	uint32_t c, cur = g_mt.cur;

	if (g_mt.hold) {
		return;
	}
	g_mt.step++;
	for (c = 0; c < MT_MAXC; c++) {
		g_mt.cur = c;
		if (C->page != NULL) {
			ssd_step_ctl();
		}
	}
	g_mt.cur = cur;
}

static void
ssd_step_ctl(void)
{
	uint32_t q, i;

	for (q = 1; q < MT_MAXQ; q++) {
		struct mt_sq *s = &C->sq[q];
		struct mt_cq *c;

		if (!s->exists) {
			continue;
		}
		c = &C->cq[s->cqid];
		/* post what is due, in fetch order, while the CQ has room */
		for (i = 0; i < s->np;) {
			volatile uint64_t *e;
			uint64_t hi;

			if (s->pend[i].due > g_mt.step) {
				i++;
				continue;
			}
			if ((c->tail + 1) % c->entries == *c->dbp) {
				break;
			}
			e = (volatile uint64_t *)&c->cq[c->tail];
			e[0] = s->pend[i].st == 0 ? mt_cdw0(s->pend[i].cid) : 0;	/* cdw0, cdw1 = 0 */
			hi = (uint64_t)s->head | ((uint64_t)q << 16) | ((uint64_t)s->pend[i].cid << 32) |
			     ((uint64_t)(s->pend[i].st | c->phase) << 48);
			__atomic_store_n(&e[1], hi, __ATOMIC_RELEASE);
			if (++c->tail == c->entries) {
				c->tail = 0;
				c->phase ^= 1;
			}
			memmove(&s->pend[i], &s->pend[i + 1], (s->np - i - 1) * sizeof(s->pend[0]));
			s->np--;
		}
		/* fetch up to the doorbell */
		while (s->head != __atomic_load_n(s->dbp, __ATOMIC_ACQUIRE) && s->np < MT_MAXPEND) {
			struct spdk_nvme_cmd cmd;
			uint32_t id, lat;

			memcpy(&cmd, (const void *)&s->sq[s->head], sizeof(cmd));
			id = cmd.cdw10 < MT_MAXID ? cmd.cdw10 : MT_MAXID - 1;
			if (g_mt.seen[id].n < 8) {
				g_mt.seen[id].cid[g_mt.seen[id].n] = cmd.cid;
			}
			memcpy(g_mt.seen[id].sqe[g_mt.seen[id].n == 0 ? 0 : 1], &cmd, 64);
			g_mt.seen[id].n++;
			s->pend[s->np].cid = cmd.cid;
			s->pend[s->np].st = 0;
			if (g_mt.plan[id].fail_left != 0) {
				g_mt.plan[id].fail_left--;
				s->pend[s->np].st = iau_tile_status(g_mt.plan[id].sct, g_mt.plan[id].sc, g_mt.plan[id].dnr);
			} else if (g_mt.fault.every != 0 && ++s->fault_n >= g_mt.fault.every) {
				s->fault_n = 0;	/* P4.11: the D19 knob marks every Nth scheduled command */
				s->pend[s->np].st = g_mt.fault.st;
			}
			lat = g_mt.plan[id].lat != 0 ? g_mt.plan[id].lat : g_mt.lat;
			s->pend[s->np].due = g_mt.step + lat;
			s->np++;
			if (g_mt.plan[id].dup && s->np < MT_MAXPEND) {
				g_mt.plan[id].dup = 0;	/* P4.11b: mt_dup(), a second CQE of the same cid right after */
				s->pend[s->np] = s->pend[s->np - 1];
				s->pend[s->np].st = g_mt.plan[id].dup_st;
				s->np++;
			}
			s->head = s->head + 1 == s->entries ? 0 : s->head + 1;
		}
	}
}

void
mt_engine_step(uint64_t now_us)
{
	uint32_t i;

	if (g_mt.hold) {
		return;
	}
	for (i = 0; i < 16; i++) {
		if (g_mt.rings[i] != NULL) {
			if (g_mt.rings[i]->cg != NULL) {
				iau_eng6_ring_poll_spill(&g_mt.rings[i]->ring, now_us);	/* the knob on (P4.10c) */
			} else {
				iau_eng6_ring_poll(&g_mt.rings[i]->ring, now_us);
			}
		}
	}
}

void
mt_step(uint64_t now_us)
{
	mt_ssd_step();
	mt_engine_step(now_us);
}

void
mt_plan(uint32_t id, uint8_t fail_left, uint8_t sct, uint8_t sc, bool dnr)
{
	if (id < MT_MAXID) {
		g_mt.plan[id].fail_left = fail_left;
		g_mt.plan[id].sct = sct;
		g_mt.plan[id].sc = sc;
		g_mt.plan[id].dnr = dnr;
	}
}

void
mt_dup(uint32_t id, uint8_t sct, uint8_t sc, bool dnr)
{
	if (id < MT_MAXID) {
		g_mt.plan[id].dup = 1;
		g_mt.plan[id].dup_st = (sct | sc) != 0 || dnr ? iau_tile_status(sct, sc, dnr) : 0;
	}
}

void
mt_set_lat(uint32_t lat)
{
	g_mt.lat = lat;
}

void
mt_set_lat_id(uint32_t id, uint32_t lat)
{
	if (id < MT_MAXID) {
		g_mt.plan[id].lat = lat;
	}
}

const struct mt_seen *
mt_seen(uint32_t id)
{
	return &g_mt.seen[id < MT_MAXID ? id : MT_MAXID - 1];
}

uint32_t
mt_dropped(void)
{
	return g_mt.dropped;
}

bool
mt_bound(uint16_t qid)
{
	return qid < MT_MAXQ && C->sq[qid].exists && C->sq[qid].m != NULL;
}

bool
mt_sq_exists(uint16_t qid)
{
	return qid < MT_MAXQ && C->sq[qid].exists;
}

bool
mt_cq_exists(uint16_t qid)
{
	return qid < MT_MAXQ && C->cq[qid].exists;
}

uint32_t
mt_rings(void)
{
	uint32_t i, n = 0;

	for (i = 0; i < 16; i++) {
		n += g_mt.rings[i] != NULL;
	}
	return n;
}

uint32_t
mt_releases(void)
{
	return g_mt.releases;
}

uint64_t
mt_mstat(uint16_t qid, const char *key)
{
	const struct iau_eng6_mstats *st;
	unsigned i;

	if (qid >= MT_MAXQ) {
		return UINT64_MAX;
	}
	st = C->sq[qid].m != NULL ? &C->sq[qid].m->st : C->sq[qid].has_last ? &C->sq[qid].last_m : NULL;
	for (i = 0; st != NULL && i < IAU_ENG6_MEMBER_NSTATS; i++) {
		if (strcmp(iau_eng6_member_stat_keys[i], key) == 0) {
			return iau_eng6_member_stat(st, i);
		}
	}
	return UINT64_MAX;
}

uint64_t
mt_rstat(uint16_t qid, const char *key)
{
	const struct iau_eng6_rstats *st;
	unsigned i;

	if (qid >= MT_MAXQ) {
		return UINT64_MAX;
	}
	st = C->sq[qid].ring != NULL ? &C->sq[qid].ring->ring.st : C->sq[qid].has_last ? &C->sq[qid].last_r : NULL;
	for (i = 0; st != NULL && i < IAU_ENG6_RING_NSTATS; i++) {
		if (strcmp(iau_eng6_ring_stat_keys[i], key) == 0) {
			return iau_eng6_ring_stat(st, i);
		}
	}
	return UINT64_MAX;
}

uint32_t
mt_foreign_db(uint16_t qid)
{
	if (qid >= MT_MAXQ) {
		return 1;
	}
	if (C->sq[qid].m != NULL) {
		return iau_eng6_member_foreign_db(C->sq[qid].m);
	}
	return C->sq[qid].has_last ? C->sq[qid].last_foreign : 0;
}

uint32_t
mt_inflight(uint16_t qid)
{
	return qid < MT_MAXQ && C->sq[qid].m != NULL ? iau_eng6_inflight(C->sq[qid].m) : 0;
}

uint8_t
mt_member_gen(uint16_t qid)
{
	if (qid >= MT_MAXQ) {
		return 0xFF;
	}
	return C->sq[qid].m != NULL ? C->sq[qid].m->gen : C->sq[qid].last_gen;
}

/* P4.10c: the ctx block of the member bound to qid (false if none or the knob off) and its spill counts (live, or the
 * last one detached from qid) */
bool
mt_ctx_block(uint16_t qid, uint32_t *off, uint32_t *slots)
{
	if (qid >= MT_MAXQ || C->sq[qid].m == NULL || C->sq[qid].cg == NULL) {
		return false;
	}
	*off = C->sq[qid].ctx_off;
	*slots = C->sq[qid].ctx_s;
	return true;
}

void
mt_spill_counts(uint16_t qid, uint64_t *stores, uint64_t *loads)
{
	*stores = *loads = 0;
	if (qid >= MT_MAXQ) {
		return;
	}
	if (C->sq[qid].m != NULL) {
		*stores = C->sq[qid].m->spill_stores;
		*loads = C->sq[qid].m->spill_loads;
	} else if (C->sq[qid].has_last) {
		*stores = C->sq[qid].last_spill_stores;
		*loads = C->sq[qid].last_spill_loads;
	}
}
