/* vfio_user_dma.h: completion delivery backend (plan docs/superpowers/plans/2026-12-02-iau2-timing-standin-dma.md,
 * Task 4). Pure C, no SPDK header: the IAU2 timing stand-in sends its 64 B record lines through it, the native arm
 * (IAU_CQ_DMA) its 16 B NVMe completion entries.
 *
 * One struct vu_dma per submitting thread (the caller embeds it: it is 64 B aligned, so a static object or
 * aligned_alloc, not plain malloc); an instance is used by one thread only. A copy is
 * 16 B (one CQE) or n x 64 B (n <= VU_DMA_MAX_LINES record lines at a 64 B aligned dst). Bytes 8-15 of the 16 B
 * entry, and of position 0 of each line, are the commit word: the reader polls it, so it is written last.
 *   alloc  staging for one copy to dst (the caller fills it); NULL when the staging ring is full (reap, then retry)
 *          or the copy is malformed (counted in err)
 *   flush  submits every copy allocated since the last flush; returns how many are still unsubmitted (a full DSA
 *          work queue or batch ring: call reap, then flush again; counted in full_waits once per episode)
 *   reap   counts finished copies (in submission order) and recycles their staging
 *   prefault  dsa only (a no-op for the CPU kinds): write-faults the page table entries of [addr, addr + len) in this
 *          process, once per CQ or record ring when it is mapped; with shared virtual memory and a work queue
 *          without block on fault a DSA write to a page not mapped here ends as a page fault and the copy is lost
 *   evidence  "kind=.. ops=.. batches=.. full_waits=.. err=.. lat_p50_ns=.. lat_p99_ns=.. split=.. wq_shared=..
 *          pf=.. leak=.."
 *          ops = copies submitted, batches = submissions (a store pass, a copier hand-over, a DSA batch or single
 *          descriptor), lat = submit -> completion seen by reap per submission (for store / cldemote: the copy
 *          loop), TSC ticks at 4 ns resolution, converted with the TSC rate measured against CLOCK_MONOTONIC_RAW
 *          once per process; err = malformed copies, failed DSA completions, untranslatable or moved pages;
 *          wq_shared = submissions to a work queue that other instances also use; pf = DSA page faults (also in
 *          err: a batch's per-descriptor error records are read); leak = dedicated queue slots still taken when
 *          close's drain timed out (a queue shared with other instances stays that much smaller). Valid after close.
 *
 * Kinds:
 *   store     flush copies staging -> dst on the calling thread: per line positions 1-3 (bytes 16-63), then bytes
 *             0-7, then bytes 8-15 by one 8-byte release store (the C model's iau2_line_store order); a 16 B entry
 *             bytes 0-7, then 8-15 the same way
 *   cldemote  store, then CLDEMOTE of every written line (in the NOP space: a NOP on CPUs without it, the lab's)
 *   swq       a software copier thread (started by open; it inherits the opener's CPU mask, re-pin it through
 *             d->copier) does the store copy asynchronously: tests and lab
 *   dsa       Intel DSA through the kernel idxd driver: wq_path = the work queue's character device
 *             (/dev/dsa/wqX.Y), its portal mapped as scripts/realcore/next/e3_dsa_bench.c does. One batch
 *             descriptor per flush of up to batch_max (default 32, at most VU_DMA_DESC_MAX and the queue's
 *             max_batch_size) memory moves with cache control (write to cache), one completion record per batch;
 *             a single move goes without a batch. The work queue's sysfs mode decides the submission: "dedicated"
 *             = MOVDIR64B with this process's in-flight count kept below the queue size (several instances may
 *             open the same dedicated queue: they share its one open and that count, wq_shared counts), "shared" =
 *             ENQCMD (the node set-up configures a shared queue only where cl_dsa.sh check passed), retry =
 *             full_waits. addr_phys=1: physical addresses through /proc/self/pagemap (root; work queue without
 *             PASID, IOMMU off), every page's frame re-checked at close (a moved page counts err); else the
 *             process's own addresses (shared virtual memory). split=1: bytes 16-63 of every line first, then
 *             the copies of bytes 0-15 behind one Fence on the first (default; relies on in-order batch dispatch)
 *             (a 16 B entry is one copy either way). split=2: same layout, Fence on every bytes 0-15 copy (conservative). batch_max, split
 *             and addr_phys are ignored by the CPU kinds (their stores are already in commit order).
 */
#ifndef VFIO_USER_DMA_H
#define VFIO_USER_DMA_H

#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define VU_DMA_LINES 2048u	/* staging, 64 B lines; a 16 B entry takes one */
#define VU_DMA_ENTRIES 1024u	/* copies between alloc and reap */
#define VU_DMA_BATCHES 32u	/* submissions in flight */
#define VU_DMA_DESC_MAX 64u	/* work descriptors per DSA batch: one 4 KiB page of them */
#define VU_DMA_MAX_LINES 8u	/* longest copy, 8 x 64 B */
#define VU_DMA_LAT_BINS 8192u	/* 4 ns bins: 0 to 32.8 us, the last bin holds everything longer */

enum vu_dma_kind { VU_DMA_STORE, VU_DMA_CLDEMOTE, VU_DMA_SWQ, VU_DMA_DSA };

struct vu_dma_cfg {
	enum vu_dma_kind kind;
	const char *wq_path;	/* dsa: /dev/dsa/wqX.Y */
	int addr_phys;		/* dsa: physical addresses (pagemap, root) */
	unsigned batch_max;	/* dsa: moves per batch, 0 = 32 */
	int split;		/* dsa: 0 off, 1 bytes 16-63 first then bytes 0-15 behind one fence, 2 fence on every bytes 0-15 copy */
	/* the caller's submit coalescing (vu_dma_flush_held(); IAU_CQ_DMA_FLUSH_MIN / _NS), not read by the backend:
	 * flush once flush_min copies are staged or the oldest is flush_ns old; flush_min <= 1: every pass */
	unsigned flush_min, flush_ns;
};

struct vu_dma_entry {
	uint8_t *dst;
	uint32_t len;
	uint32_t line;		/* first staging line */
	uint32_t lines;		/* staging lines taken, a skip at the ring end included */
	uint32_t pad;
};

struct vu_dma_batch {
	uint64_t t0;		/* TSC at submission */
	uint32_t end;		/* entry index after the submission's last copy */
	uint32_t nd;		/* dsa: work descriptors */
};

struct vu_dma_wq;
struct vu_dma_page;

struct vu_dma {
	struct vu_dma_cfg cfg;
	uint8_t *region;	/* staging lines, then (dsa) descriptor pages and completion records */
	size_t region_len;
	uint8_t *stage;
	/* free-running counters (power-of-two rings) */
	uint32_t e_head, e_sub, e_done;	/* copies allocated, submitted, recycled */
	uint32_t l_head, l_done;	/* staging lines */
	uint32_t b_head, b_done;	/* submissions */
	uint8_t full_alloc, full_flush;	/* in a full episode (counted once) */
	/* swq: each direction on its own cache line, away from the producer's counters */
	pthread_t copier;
	_Alignas(64) uint32_t sub_pub, stop;	/* producer -> copier */
	_Alignas(64) uint32_t done_pub;		/* copier -> producer */
	/* dsa */
	_Alignas(64) struct vu_dma_wq *wq;
	uint8_t *descs, *comps, *wrecs;		/* wrecs: 32 B error records, VU_DMA_DESC_MAX per batch slot */
	unsigned batch_max;
	uint32_t move_flags;
	struct vu_dma_page *pages;	/* addr_phys: page frame cache */
	int pagemap;
	/* evidence */
	uint64_t ops, batches, full_waits, err, wq_shared, lat_n, pf, leak;
	struct vu_dma_entry ent[VU_DMA_ENTRIES];
	struct vu_dma_batch bat[VU_DMA_BATCHES];
	uint32_t lat[VU_DMA_LAT_BINS];
};

int vu_dma_open(struct vu_dma *d, const struct vu_dma_cfg *c);	/* 0 or -errno */
void *vu_dma_alloc(struct vu_dma *d, void *dst, uint32_t len);
int vu_dma_flush(struct vu_dma *d);
unsigned vu_dma_reap(struct vu_dma *d);
int vu_dma_prefault(struct vu_dma *d, void *addr, size_t len);	/* 0 or -errno */
int vu_dma_evidence(const struct vu_dma *d, char *buf, size_t n);
void vu_dma_close(struct vu_dma *d);	/* drains (at most 1 s), stops the copier, unmaps; counters stay */
/* addr_phys (else 0): the cached page frames against pagemap, best while the pages are still mapped (drain time, before
 * the memory goes away; vu_dma_close runs it too). A present page on another frame: err + 1 (once; the cache drops
 * it); a page no longer present (unmapped by its owner): no error. Returns the moved pages. */
unsigned vu_dma_recheck(struct vu_dma *d);

/* A caller's once-per-pass flush with submit coalescing: the staged copies are flushed when at least min are staged
 * or the pass that first saw the oldest of them is ticks old (now: the caller's clock; *t_hold: that pass's tick + 1,
 * 0 none, the caller's per instance). min <= 1 flushes every pass. Returns vu_dma_flush()'s (held: the staged count). */
static inline int
vu_dma_flush_held(struct vu_dma *d, unsigned min, uint64_t ticks, uint64_t *t_hold, uint64_t now)
{
	uint32_t staged = d->e_head - d->e_sub;
	int left;

	if (staged == 0) {
		*t_hold = 0;
		return 0;
	}
	if (*t_hold == 0) {
		*t_hold = now + 1;
	}
	if (staged < min && now + 1 - *t_hold < ticks) {
		return (int)staged;
	}
	left = vu_dma_flush(d);
	*t_hold = left != 0 ? *t_hold : 0;	/* a full queue: the rest stays as old as it is */
	return left;
}

/* A dsa work queue list (IAU_CQ_DMA_WQS): nonempty, comma separated, no empty entry, each shorter than max */
static inline int
vu_dma_wqs_ok(const char *wqs, size_t max)
{
	size_t n;

	if (wqs == NULL || *wqs == '\0') {
		return 0;
	}
	for (;; wqs += n + 1) {
		n = strcspn(wqs, ",");
		if (n == 0 || n >= max) {
			return 0;
		}
		if (wqs[n] == '\0') {
			return 1;
		}
	}
}

#endif
