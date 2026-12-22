/* vfio_user_cqdma.h: IAU_CQ_DMA (plan docs/superpowers/plans/2026-12-02-iau2-timing-standin-dma.md, Task 6): the mode
 * 0 fast path's NVMe completion entries written through the delivery backend (vfio_user_dma.h) instead of by CPU
 * stores. Static inline, no SPDK runtime: vfio_user.c (cqdma_poll()) and tests/realcore/test_vfio_user_dma.c run the
 * same code. The CQ tail and phase stay the caller's (cq_tail_advance()); only the 16 bytes go through the backend,
 * which writes bytes 8-15 (sqhd, sqid, cid, status with the phase bit) last.
 */
#ifndef VFIO_USER_CQDMA_H
#define VFIO_USER_CQDMA_H

#include "spdk/nvme_spec.h"
#include "vfio_user_dma.h"
#include "vfio_user_fastpath.h"

/* The CQE post_completion() (vfio_user.c) stores, field by field; cdw1, which it leaves as the host zeroed it, is 0:
 * c is backend staging, which holds an older copy */
static inline void
vu_cqe_fill(struct spdk_nvme_cpl *c, uint32_t cdw0, uint16_t sqhd, uint16_t sqid, uint16_t cid, uint16_t sc,
	    uint16_t sct, bool phase)
{
	struct spdk_nvme_status st = { 0 };

	c->cdw0 = cdw0;
	c->cdw1 = 0;
	c->sqhd = sqhd;
	c->sqid = sqid;
	c->cid = cid;
	st.sct = sct;
	st.sc = sc;
	st.p = phase;
	c->status = st;
}

/* fp_pop_due()'s test: the earliest entry of q is due at now */
static inline bool
vu_fp_due(const struct fp_sq *q, uint64_t now)
{
	return q->n != 0 && q->heap[0].due_tsc <= now;
}

/* Post or defer the earliest entry of q (vu_fp_due() true): its successful completion is staged in d for the CQ slot
 * and the entry popped into *out (true); a full backend leaves q unchanged, the entry due (false). */
static inline bool
vu_cqdma_post(struct vu_dma *d, struct fp_sq *q, uint64_t now, struct spdk_nvme_cpl *slot, uint16_t sqhd,
	      uint16_t sqid, bool phase, struct fp_entry *out)
{
	struct spdk_nvme_cpl *c = vu_dma_alloc(d, slot, sizeof(*c));

	if (c == NULL) {
		return false;
	}
	vu_cqe_fill(c, 0, sqhd, sqid, q->slots[q->heap[0].slot].cid, SPDK_NVME_SC_SUCCESS, SPDK_NVME_SCT_GENERIC,
		    phase);
	fp_pop_due(q, now, out);
	return true;
}

#endif
