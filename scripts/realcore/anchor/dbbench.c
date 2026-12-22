/*   SPDX-License-Identifier: BSD-3-Clause
 *
 * dbbench (P7 F16): the cost of one NVMe doorbell write on a real drive.
 * Attaches one PCIe controller, creates one IO qpair, submits nothing and rewrites the
 * qpair's SQ tail and CQ head doorbells with their current values, so the drive gets no work.
 * Modes, ns per write:
 *   a  back-to-back writes (throughput cost)
 *   b  one write after ~200 ns of dependent integer work, minus the work alone (exposed stall)
 *   c  as b with spdk_wmb() (sfence) before each write (the stock submit pattern)
 * Usage: dbbench 'trtype:PCIe traddr:0000:c5:00.0' [core_mask] [n]
 */

#include "spdk/stdinc.h"
#include "spdk/env.h"
#include "spdk/nvme.h"
#include "nvme_internal.h"
#include "nvme_pcie_internal.h"

#define WORK_NS 200.0

static uint64_t g_n = 1000000;

static inline uint64_t
work(uint64_t x, uint64_t k)
{
	for (uint64_t i = 0; i < k; i++) {
		x = x * 6364136223846793005ULL + 1442695040888963407ULL;
		__asm__ volatile("" : "+r"(x));
	}
	return x;
}

/* kind 0: work only, 1: work + write, 2: work + sfence + write; returns ns per iteration */
static inline __attribute__((always_inline)) double
run(volatile uint32_t *db, uint32_t val, uint64_t k, int kind, uint64_t *sink)
{
	uint64_t x = *sink, t0 = spdk_get_ticks();

	for (uint64_t i = 0; i < g_n; i++) {
		x = work(x, k);
		if (kind == 2) {
			spdk_wmb();
		}
		if (kind != 0) {
			spdk_mmio_write_4(db, val);
		}
	}
	*sink = x;
	return (double)(spdk_get_ticks() - t0) * 1e9 / spdk_get_ticks_hz() / g_n;
}

static void
bench(const char *name, volatile uint32_t *db, uint32_t val, uint64_t k, uint64_t *sink)
{
	double a = run(db, val, 0, 1, sink);
	double w0 = run(db, val, k, 0, sink);
	double b = run(db, val, k, 1, sink);
	double c = run(db, val, k, 2, sink);
	double w1 = run(db, val, k, 0, sink);
	double w = (w0 + w1) / 2;

	printf("DBBENCH db=%s a_b2b_ns=%.2f b_exposed_ns=%.2f c_sfence_ns=%.2f work_ns=%.2f work_drift_ns=%.2f\n",
	       name, a, b - w, c - w, w, w1 - w0);
}

int
main(int argc, char **argv)
{
	struct spdk_env_opts opts;
	struct spdk_nvme_transport_id trid = {};
	struct spdk_nvme_ctrlr *ctrlr;
	struct spdk_nvme_qpair *qpair;
	struct nvme_pcie_qpair *pq;
	uint64_t k = 64, sink = 1;

	if (argc < 2 || spdk_nvme_transport_id_parse(&trid, argv[1]) != 0 ||
	    trid.trtype != SPDK_NVME_TRANSPORT_PCIE) {
		fprintf(stderr, "usage: %s 'trtype:PCIe traddr:<bdf>' [core_mask] [n]\n", argv[0]);
		return 2;
	}
	if (argc > 3) {
		g_n = strtoull(argv[3], NULL, 0);
	}
	opts.opts_size = sizeof(opts);
	spdk_env_opts_init(&opts);
	opts.name = "dbbench";
	opts.core_mask = argc > 2 ? argv[2] : "0x1";
	if (spdk_env_init(&opts) < 0) {
		fprintf(stderr, "spdk_env_init failed\n");
		return 1;
	}
	ctrlr = spdk_nvme_connect(&trid, NULL, 0);
	if (ctrlr == NULL) {
		fprintf(stderr, "connect %s failed\n", argv[1]);
		return 1;
	}
	qpair = spdk_nvme_ctrlr_alloc_io_qpair(ctrlr, NULL, 0);
	if (qpair == NULL) {
		fprintf(stderr, "alloc_io_qpair failed\n");
		return 1;
	}
	pq = nvme_pcie_qpair(qpair);
	if (pq->flags.has_shadow_doorbell) {
		printf("DBBENCH_NOTE shadow doorbells negotiated; the MMIO doorbell is still what is timed\n");
	}

	for (int i = 0; i < 3; i++) {	/* scale k so the work alone takes about WORK_NS */
		double w = run(pq->sq_tdbl, pq->sq_tail, k, 0, &sink);
		k = (uint64_t)(k * WORK_NS / w + 0.5);
	}
	printf("DBBENCH_CFG trid=\"%s\" core_mask=%s n=%" PRIu64 " k=%" PRIu64 " tsc_hz=%" PRIu64
	       " qid=%u sq_tail=%u cq_head=%u\n", argv[1], opts.core_mask, g_n, k, spdk_get_ticks_hz(),
	       qpair->id, pq->sq_tail, pq->cq_head);
	bench("sq", pq->sq_tdbl, pq->sq_tail, k, &sink);
	bench("cq", pq->cq_hdbl, pq->cq_head, k, &sink);
	printf("DBBENCH_SINK %" PRIu64 "\n", sink);

	spdk_nvme_ctrlr_free_io_qpair(qpair);
	spdk_nvme_detach(ctrlr);
	spdk_env_fini();
	return 0;
}
