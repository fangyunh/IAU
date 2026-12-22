/* IAU-next P4.2: contract test for spdk/include/spdk_internal/iau_tile_abi.h, the IAU host interface tile wire
 * formats shared by the host (lib/nvme) and the IAU engine (lib/nvmf). No SPDK runtime.
 * This test is authoritative for every layout offset (plan A9): the header's table follows it.
 * Covers: descriptor and record layout, the GCB and QCFG2 layouts (offsetof), d0 / w2 / w3 / QCFG2 pack and
 * unpack round trips, the ring invariant (A1: route_need_d = route_need_r = 3c + 1 + CTRL, private rings
 * round64(3c + 4)), gen tags and the 4095-slot cap (A15), PRP and SQE building, the host command -> IO
 * descriptor -> SQE round trip, replay rebuild (A15: replay has no nsid), record kinds and flags, the
 * MARK status fast filter and the kind-only dispatch rule (D6), and the record load / publish order
 * (two threads; run_c_tests.sh also runs it under ThreadSanitizer).
 * Run: bash tests/realcore/run_c_tests.sh tilecontract */
#include "spdk/stdinc.h"
#include "spdk_internal/iau_tile_abi.h"
#include "vfio_user_iau_record.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static uint64_t g_lcg = 0x9E3779B97F4A7C15ull;
static uint64_t
rnd(void)
{
	g_lcg = g_lcg * 6364136223846793005ull + 1442695040888963407ull;
	return g_lcg ^ (g_lcg >> 29);
}

static void
test_layout(void)
{
	/* descriptor and record */
	CHECK(sizeof(struct iau_tile_desc) == 64 && IAU_TILE_DESC_BYTES == 64 && IAU_TILE_DESC48_BYTES == 48);
	CHECK(sizeof(struct iau_tile_rec) == 32 && IAU_TILE_REC_BYTES == 32);
	CHECK(offsetof(struct iau_tile_rec, w0) == 0 && offsetof(struct iau_tile_rec, w1) == 8 &&
	      offsetof(struct iau_tile_rec, w2) == 16 && offsetof(struct iau_tile_rec, w3) == 24);	/* LOCKED */

	/* GCB header: 64 B with rsvd1[4] (A9) */
	CHECK(offsetof(struct iau_tile_gcb, magic) == 0);
	CHECK(offsetof(struct iau_tile_gcb, version) == 4);
	CHECK(offsetof(struct iau_tile_gcb, k) == 6);
	CHECK(offsetof(struct iau_tile_gcb, n_routes) == 8);
	CHECK(offsetof(struct iau_tile_gcb, gid) == 12);
	CHECK(offsetof(struct iau_tile_gcb, ctx_iova) == 16);
	CHECK(offsetof(struct iau_tile_gcb, ctx_bytes) == 24);
	CHECK(offsetof(struct iau_tile_gcb, flags) == 28 && sizeof(((struct iau_tile_gcb *)0)->flags) == 4);
	/* header flags: bit 0 RCONS; every other bit refused */
	CHECK(IAU_TILE_GCB_F_RCONS == 0x1 && IAU_TILE_GCB_F_KNOWN == 0x1);
	CHECK(iau_tile_gcb_flags_ok(0) && iau_tile_gcb_flags_ok(IAU_TILE_GCB_F_RCONS));
	CHECK(!iau_tile_gcb_flags_ok(0x2) && !iau_tile_gcb_flags_ok(0x80000000u) && !iau_tile_gcb_flags_ok(UINT32_MAX));
	CHECK(offsetof(struct iau_tile_gcb, rsvd1) == 32 && sizeof(((struct iau_tile_gcb *)0)->rsvd1) == 32);
	CHECK(offsetof(struct iau_tile_gcb, ring) == 64);
	CHECK(offsetof(struct iau_tile_gcb, db) == 320);
	CHECK(offsetof(struct iau_tile_gcb, member) == 576);
	CHECK(sizeof(struct iau_tile_gcb) == 576 + 64 * IAU_TILE_MAX_ROUTES && sizeof(struct iau_tile_gcb) == 16960);
	CHECK(IAU_TILE_GCB_BYTES == 20480 && IAU_TILE_GCB_BYTES % IAU_TILE_GCB_ALIGN == 0 &&
	      IAU_TILE_GCB_BYTES >= sizeof(struct iau_tile_gcb));
	CHECK(IAU_TILE_MAX_K == 4 && IAU_TILE_MAX_ROUTES == 256 && IAU_TILE_GCB_ALIGN == 4096);
	CHECK(IAU_TILE_GCB_MAGIC == 0x36554149u && memcmp(&(uint32_t) {IAU_TILE_GCB_MAGIC}, "IAU6", 4) == 0);
	CHECK(IAU_TILE_GCB_VERSION == 1);

	/* GCB ring line: host-written at group create; d_head is the engine's monotonic D head (A15) */
	CHECK(sizeof(struct iau_tile_gcb_ring) == 64);
	CHECK(offsetof(struct iau_tile_gcb_ring, d_iova) == 0);
	CHECK(offsetof(struct iau_tile_gcb_ring, r_iova) == 8);
	CHECK(offsetof(struct iau_tile_gcb_ring, d_entries) == 16);
	CHECK(offsetof(struct iau_tile_gcb_ring, r_entries) == 20);
	CHECK(offsetof(struct iau_tile_gcb_ring, d_stride) == 24);
	CHECK(offsetof(struct iau_tile_gcb_ring, rsvd0) == 28);
	CHECK(offsetof(struct iau_tile_gcb_ring, d_head) == 32 && sizeof(((struct iau_tile_gcb_ring *)0)->d_head) == 8);
	CHECK(offsetof(struct iau_tile_gcb_ring, r_consumed) == 40 && sizeof(((struct iau_tile_gcb_ring *)0)->r_consumed) == 8);
	CHECK(offsetof(struct iau_tile_gcb_ring, rsvd) == 48 && sizeof(((struct iau_tile_gcb_ring *)0)->rsvd) == 16);
	CHECK(offsetof(struct iau_tile_gcb, ring[2].r_consumed) == 64 + 2 * 64 + 40);
	CHECK(offsetof(struct iau_tile_gcb, ring[1].d_head) == 160);
	CHECK(offsetof(struct iau_tile_gcb, ring[3].d_head) == 64 + 3 * 64 + 32);

	/* doorbell line: one per ring, the host's only per-poll store */
	CHECK(sizeof(struct iau_tile_gcb_db) == 64 && offsetof(struct iau_tile_gcb_db, d_tail) == 0);
	CHECK(offsetof(struct iau_tile_gcb, db[3].d_tail) == 512);

	/* member line: gen at 33 (A9) */
	CHECK(sizeof(struct iau_tile_gcb_member) == 64);
	CHECK(offsetof(struct iau_tile_gcb_member, valid) == 0);
	CHECK(offsetof(struct iau_tile_gcb_member, ring) == 4);
	CHECK(offsetof(struct iau_tile_gcb_member, qid) == 6);
	CHECK(offsetof(struct iau_tile_gcb_member, credits) == 8);
	CHECK(offsetof(struct iau_tile_gcb_member, nsid) == 12);
	CHECK(offsetof(struct iau_tile_gcb_member, timeout_us) == 16);
	CHECK(offsetof(struct iau_tile_gcb_member, entries) == 20);
	CHECK(offsetof(struct iau_tile_gcb_member, echo_iova) == 24);
	CHECK(offsetof(struct iau_tile_gcb_member, lba_shift) == 32);
	CHECK(offsetof(struct iau_tile_gcb_member, gen) == 33);
	CHECK(offsetof(struct iau_tile_gcb_member, rsvd8) == 34 && sizeof(((struct iau_tile_gcb_member *)0)->rsvd8) == 6);
	CHECK(offsetof(struct iau_tile_gcb_member, rsvd) == 40);
	CHECK(offsetof(struct iau_tile_gcb, member[255].gen) == 576 + 255 * 64 + 33);
	CHECK(IAU_TILE_MEMBER_VALID == 1);
}

static void
test_d0(void)
{
	uint64_t d0;
	int k, i;

	d0 = iau_tile_d0(0x02, IAU_TILE_F_FUA | (IAU_TILE_K_IO << IAU_TILE_F_KIND_SHIFT), 7, 7, IAU_TILE_CF_TMO);
	CHECK(d0 == 0x0001000700070402ull);
	CHECK(iau_tile_d0_opc(d0) == 2 && iau_tile_d0_flags(d0) == IAU_TILE_F_FUA && iau_tile_d0_route(d0) == 7 &&
	      iau_tile_d0_nlb(d0) == 7 && iau_tile_d0_cflags(d0) == IAU_TILE_CF_TMO && iau_tile_d0_kind(d0) == IAU_TILE_K_IO);
	d0 = iau_tile_d0(0xFF, 0xFF, 0xFFFF, 0xFFFF, 0xFFFF);
	CHECK(d0 == UINT64_MAX && iau_tile_d0_kind(d0) == 0xF);
	for (i = 0; i < 1000; i++) {
		uint64_t r = rnd();
		uint8_t opc = (uint8_t)r, fl = (uint8_t)(r >> 8);
		uint16_t route = (uint16_t)(r >> 16), nlb = (uint16_t)(r >> 32), cf = (uint16_t)(r >> 48);

		d0 = iau_tile_d0(opc, fl, route, nlb, cf);
		CHECK(d0 == r);
		CHECK(iau_tile_d0_opc(d0) == opc && iau_tile_d0_flags(d0) == fl && iau_tile_d0_route(d0) == route &&
		      iau_tile_d0_nlb(d0) == nlb && iau_tile_d0_cflags(d0) == cf && iau_tile_d0_kind(d0) == (fl >> 4));
	}
	/* controls: kind, route and the member gen only */
	for (k = IAU_TILE_K_IO; k <= IAU_TILE_K_FLUSH; k++) {
		for (i = 0; i < 8; i++) {
			d0 = iau_tile_d0_ctrl((uint8_t)k, 0x1234, (uint8_t)i);
			CHECK(iau_tile_d0_kind(d0) == k && iau_tile_d0_route(d0) == 0x1234 && iau_tile_d0_opc(d0) == 0 &&
			      iau_tile_d0_nlb(d0) == 0 && iau_tile_d0_cflags(d0) == (uint16_t)(i << 13) && iau_tile_d0_gen(d0) == i &&
			      (iau_tile_d0_flags(d0) & ~IAU_TILE_F_KIND_MASK) == 0);
		}
	}
	CHECK(iau_tile_d0_ctrl(IAU_TILE_K_FLUSH, 9, 0) == 0x0000000000096000ull);	/* gen 0: the P4.2 encoding */
	CHECK(iau_tile_d0_ctrl(IAU_TILE_K_FLUSH, 9, 5) == 0xA000000000096000ull);
	CHECK(iau_tile_d0_ctrl(IAU_TILE_K_RELEASE, 9, 0xF) == iau_tile_d0_ctrl(IAU_TILE_K_RELEASE, 9, 7));	/* gen masked */
	/* cflags (H3): timeout class [3:0], member gen [15:13]; the builder masks both */
	CHECK(IAU_TILE_CF_GEN_SHIFT == 13 && IAU_TILE_CF_GEN_MASK == 0xE000 && (IAU_TILE_CF_GEN_MASK >> 13) == IAU_TILE_MEMBER_GEN_MASK);
	CHECK(iau_tile_cflags(0, 0) == 0 && iau_tile_cflags(IAU_TILE_CF_TMO, 0) == IAU_TILE_CF_TMO &&
	      iau_tile_cflags(IAU_TILE_CF_TMO, 7) == 0xE001 && iau_tile_cflags(0x1F, 0xF) == 0xE00F);
	for (i = 0; i < 8; i++) {
		d0 = iau_tile_d0(0x02, 0, 3, 7, iau_tile_cflags(IAU_TILE_CF_TMO, (uint8_t)i));
		CHECK(iau_tile_d0_gen(d0) == i && (iau_tile_d0_cflags(d0) & IAU_TILE_CF_TMO_MASK) == IAU_TILE_CF_TMO &&
		      iau_tile_d0_route(d0) == 3 && iau_tile_d0_nlb(d0) == 7);
	}
	/* a stale-gen descriptor: its gen (5) is not the route's member gen (4), which is how the engine tells an old
	 * incarnation's descriptor (H3); the gen never reaches the SSD: the SQE is the gen-0 descriptor's */
	{
		struct spdk_nvme_cmd c0, c5;
		const uint64_t dg0[8] = { iau_tile_d0(SPDK_NVME_OPC_READ, 0, 3, 7, iau_tile_cflags(IAU_TILE_CF_TMO, 0)), 0x99, 0x10000,
					  0, 0, 0xF1, 0xA1, 0
					};
		const uint64_t dg5[8] = { iau_tile_d0(SPDK_NVME_OPC_READ, 0, 3, 7, iau_tile_cflags(IAU_TILE_CF_TMO, 5)), 0x99, 0x10000,
					  0, 0, 0xF1, 0xA1, 0
					};

		CHECK(iau_tile_d0_gen(dg5[0]) == 5 && iau_tile_d0_gen(dg5[0]) != 4 && iau_tile_d0_gen(dg0[0]) == 0);
		CHECK(iau_tile_sqe_from_io(dg0, 0x12, 3, 9, NULL, 0, &c0) == 0 && iau_tile_sqe_from_io(dg5, 0x12, 3, 9, NULL, 0, &c5) == 0);
		CHECK(memcmp(&c0, &c5, sizeof(c0)) == 0);
	}
	CHECK(IAU_TILE_K_IO == 0 && IAU_TILE_K_RAW == 1 && IAU_TILE_K_REISSUE == 2 && IAU_TILE_K_RELEASE == 3 &&
	      IAU_TILE_K_ABORT_COOKIE == 4 && IAU_TILE_K_ABORT_TAG == 5 && IAU_TILE_K_FLUSH == 6);
	CHECK(IAU_TILE_F_FUSE_MASK == 0x03 && IAU_TILE_F_FUA == 0x04 && IAU_TILE_F_LR == 0x08 && IAU_TILE_F_KIND_SHIFT == 4 &&
	      IAU_TILE_F_KIND_MASK == 0xF0 && IAU_TILE_F_REPLAY_MASK == 0x0F);
	CHECK(IAU_TILE_CF_TMO == 0x1 && IAU_TILE_CF_TMO_MASK == 0xF);

	/* stride map: 64 B identity, 48 B packs d0 d1 d2 d4 d5 d6 (d3, d7 absent), anything else absent */
	{
		static const int w48[8] = { 0, 1, 2, -1, 3, 4, 5, -1 };

		for (i = 0; i < 8; i++) {
			CHECK(iau_tile_word(64, (unsigned)i) == i);
			CHECK(iau_tile_word(48, (unsigned)i) == w48[i]);
			CHECK(iau_tile_word(40, (unsigned)i) == -1 && iau_tile_word(0, (unsigned)i) == -1);
		}
		CHECK(iau_tile_word(64, 8) == -1 && iau_tile_word(48, 8) == -1 && iau_tile_word(64, 15) == -1);
		CHECK(iau_tile_stride_ok(64) && iau_tile_stride_ok(48) && !iau_tile_stride_ok(40) && !iau_tile_stride_ok(32) &&
		      !iau_tile_stride_ok(0) && !iau_tile_stride_ok(128));
	}
}

static void
test_prp(void)
{
	static const uint64_t lis[] = { 0xF000, 0xF000, 0xF000, 0, 0xF004, 0xFFF8, 0xFF00, 0xFF08 };
	uint64_t list[IAU_TILE_PRP_MAX + 1], p1, p2;
	unsigned i;

	CHECK(IAU_TILE_PAGE == 4096 && IAU_TILE_PRP_MAX == 32 && IAU_TILE_IO_MAX_BYTES == 128u * 1024);
	for (i = 0; i <= IAU_TILE_PRP_MAX; i++) { list[i] = 0xA5A5A5A5A5A5A5A5ull; }
	/* no data, one page, two pages: no list (list_iova not used, so 0 is fine), list untouched */
	CHECK(iau_tile_prp(0x10000, 0, list, 0xF000, &p1, &p2) == 0 && p1 == 0 && p2 == 0);
	CHECK(iau_tile_prp(0x10002, 0, list, 0, &p1, &p2) == 0 && p1 == 0 && p2 == 0);	/* no data: buffer ignored */
	CHECK(iau_tile_prp(0x10000, 512, list, 0, &p1, &p2) == 0 && p1 == 0x10000 && p2 == 0);
	CHECK(iau_tile_prp(0x10000, 4096, list, 0, &p1, &p2) == 0 && p1 == 0x10000 && p2 == 0);
	CHECK(iau_tile_prp(0x10800, 2048, list, 0, &p1, &p2) == 0 && p1 == 0x10800 && p2 == 0);
	CHECK(iau_tile_prp(0x10800, 4096, list, 0, &p1, &p2) == 0 && p1 == 0x10800 && p2 == 0x11000);
	CHECK(iau_tile_prp(0x10000, 8192, list, 0, &p1, &p2) == 0 && p1 == 0x10000 && p2 == 0x11000);
	CHECK(iau_tile_prp(0x10004, 512, list, 0, &p1, &p2) == 0 && p1 == 0x10004);	/* dword aligned is enough */
	CHECK(list[0] == 0xA5A5A5A5A5A5A5A5ull);
	CHECK(iau_tile_prp_entries(0x10000, 0) == 0 && iau_tile_prp_entries(0x10000, 8192) == 0 &&
	      iau_tile_prp_entries(0x10800, 4096) == 0);
	/* PRP1 must be dword aligned (stock nvme_pcie_prp_list_append refuses it): -EINVAL, outputs 0 */
	CHECK(iau_tile_prp(0x10002, 4096, list, 0xF000, &p1, &p2) == -EINVAL && p1 == 0 && p2 == 0);
	CHECK(iau_tile_prp(0x10001, 1, list, 0xF000, &p1, &p2) == -EINVAL);
	CHECK(iau_tile_prp(0x10803, 8192, list, 0xF000, &p1, &p2) == -EINVAL);
	/* three pages -> list */
	CHECK(iau_tile_prp(0x10800, 8192, list, 0xF000, &p1, &p2) == 0 && p1 == 0x10800 && p2 == 0xF000 &&
	      list[0] == 0x11000 && list[1] == 0x12000 && list[2] == 0xA5A5A5A5A5A5A5A5ull);
	CHECK(iau_tile_prp_entries(0x10800, 8192) == 2);
	/* 128 KiB: aligned 31 entries, misaligned 32 (the most a list holds) */
	CHECK(iau_tile_prp(0x10000, 128u * 1024, list, 0xF000, &p1, &p2) == 0 && p2 == 0xF000 && list[30] == 0x2F000 &&
	      iau_tile_prp_entries(0x10000, 128u * 1024) == 31);
	CHECK(iau_tile_prp(0x10800, 128u * 1024, list, 0xF000, &p1, &p2) == 0 && list[31] == 0x30000 &&
	      iau_tile_prp_entries(0x10800, 128u * 1024) == 32);
	CHECK(list[IAU_TILE_PRP_MAX] == 0xA5A5A5A5A5A5A5A5ull);
	/* beyond 128 KiB: refused whatever the offset (aligned 132 KiB would fit 32 entries), list untouched */
	for (i = 0; i <= IAU_TILE_PRP_MAX; i++) { list[i] = 0xA5A5A5A5A5A5A5A5ull; }
	CHECK(iau_tile_prp(0x10000, 128u * 1024 + 1, list, 0xF000, &p1, &p2) == -EINVAL && p1 == 0 && p2 == 0);
	CHECK(iau_tile_prp(0x10000, 33ull * 4096, list, 0xF000, &p1, &p2) == -EINVAL &&
	      iau_tile_prp_entries(0x10000, 33ull * 4096) == 32);
	CHECK(iau_tile_prp(0x10800, 33ull * 4096, list, 0xF000, &p1, &p2) == -EINVAL &&
	      iau_tile_prp_entries(0x10800, 33ull * 4096) == 33);
	CHECK(list[0] == 0xA5A5A5A5A5A5A5A5ull && list[IAU_TILE_PRP_MAX] == 0xA5A5A5A5A5A5A5A5ull);
	/* the engine's list: non-zero, 8 B aligned, not crossing a page (no chaining) */
	CHECK(iau_tile_prp(0x10800, 8192, list, 0, &p1, &p2) == -EINVAL && list[0] == 0xA5A5A5A5A5A5A5A5ull);
	CHECK(iau_tile_prp(0x10800, 8192, list, 0xF004, &p1, &p2) == -EINVAL && list[0] == 0xA5A5A5A5A5A5A5A5ull);
	CHECK(iau_tile_prp(0x10800, 8192, list, 0xFFF8, &p1, &p2) == -EINVAL && list[0] == 0xA5A5A5A5A5A5A5A5ull);
	CHECK(iau_tile_prp(0x10800, 8192, list, 0xFFF0, &p1, &p2) == 0 && p2 == 0xFFF0);	/* ends at the page end */
	CHECK(iau_tile_prp(0x10800, 128u * 1024, list, 0xFF00, &p1, &p2) == 0 && p2 == 0xFF00);	/* 32 x 8 B */
	CHECK(iau_tile_prp(0x10800, 128u * 1024, list, 0xFF08, &p1, &p2) == -EINVAL);
	/* the rules, over random buffers, lengths and list addresses */
	for (i = 0; i < 4000; i++) {
		uint64_t r = rnd(), buf = rnd() & 0xFFFFFFFFFFull, len = rnd() % (40u * 4096), li = lis[r % 8];
		uint32_t n, j;
		int rc, exp = 0;

		if (((r >> 8) & 7) != 0) { buf &= ~3ull; }
		n = iau_tile_prp_entries(buf, len);
		if (len != 0 && ((buf & 3) != 0 || len > IAU_TILE_IO_MAX_BYTES)) {
			exp = -EINVAL;
		} else if (len != 0 && n != 0 && (li == 0 || (li & 7) != 0 || (li & 4095) + 8ull * n > 4096)) {
			exp = -EINVAL;
		}
		for (j = 0; j <= IAU_TILE_PRP_MAX; j++) { list[j] = 0; }
		rc = iau_tile_prp(buf, len, list, li, &p1, &p2);
		CHECK(rc == exp);
		if (rc != 0) {
			CHECK(p1 == 0 && p2 == 0 && list[0] == 0);
			continue;
		}
		CHECK(n <= IAU_TILE_PRP_MAX);
		CHECK(p1 == (len != 0 ? buf : 0));
		{
			uint64_t first = 4096 - (buf & 4095);

			CHECK(p2 == (len <= first ? 0 : len <= first + 4096 ? buf + first : li));
		}
		for (j = 0; j < n; j++) {
			CHECK(list[j] == ((buf & ~4095ull) + 4096ull * (j + 1)));
		}
		CHECK(list[n] == 0);
	}
}

static void
test_io_len_and_sqe(void)
{
	struct spdk_nvme_cmd c;
	uint64_t d[8] = {0}, list[IAU_TILE_PRP_MAX];
	int k;

	/* IO lengths (D7): data commands by lba_shift, no-data commands 0, DSM by its range count */
	CHECK(iau_tile_io_len(SPDK_NVME_OPC_READ, 7, 0, 9) == 4096);
	CHECK(iau_tile_io_len(SPDK_NVME_OPC_WRITE, 0, 0, 12) == 4096);
	CHECK(iau_tile_io_len(SPDK_NVME_OPC_COMPARE, 1, 0, 9) == 1024);
	CHECK(iau_tile_io_len(SPDK_NVME_OPC_READ, 0xFFFF, 0, 12) == 65536ll * 4096);
	CHECK(iau_tile_io_len(SPDK_NVME_OPC_FLUSH, 0, 0, 9) == 0);
	CHECK(iau_tile_io_len(SPDK_NVME_OPC_WRITE_ZEROES, 7, 0, 9) == 0);
	CHECK(iau_tile_io_len(SPDK_NVME_OPC_WRITE_UNCORRECTABLE, 7, 0, 9) == 0);
	CHECK(iau_tile_io_len(SPDK_NVME_OPC_VERIFY, 7, 0, 9) == 0);
	CHECK(iau_tile_io_len(SPDK_NVME_OPC_DATASET_MANAGEMENT, 0, 3, 9) == 64);
	CHECK(iau_tile_io_len(SPDK_NVME_OPC_DATASET_MANAGEMENT, 0, 0x4000000FFull, 9) == 4096);
	CHECK(iau_tile_io_len(SPDK_NVME_OPC_DATASET_MANAGEMENT, 1, 0, 9) == -ENOTSUP);
	CHECK(iau_tile_io_len(0x7F, 0, 0, 9) == -ENOTSUP);
	CHECK(iau_tile_io_len(SPDK_NVME_OPC_RESERVATION_REGISTER, 0, 0, 9) == -ENOTSUP);
	CHECK(iau_tile_io_len(SPDK_NVME_OPC_READ, 0, 0, 32) == -EINVAL && iau_tile_io_len(SPDK_NVME_OPC_FLUSH, 0, 0, 32) == 0);

	/* READ, one page (8 x 512 B), FUA, d4 = 0 -> the route's nsid */
	d[0] = iau_tile_d0(SPDK_NVME_OPC_READ, IAU_TILE_F_FUA | (IAU_TILE_K_IO << IAU_TILE_F_KIND_SHIFT), 7, 7, IAU_TILE_CF_TMO);
	d[1] = 0x1122334455ull; d[2] = 0x10000; d[4] = 0; d[5] = 0x7F01; d[6] = 0x7F02;
	CHECK(iau_tile_sqe_from_io(d, 9, 3, 9, list, 0xF000, &c) == 0);
	CHECK(c.opc == 2 && c.fuse == 0 && c.rsvd1 == 0 && c.psdt == 0 && c.cid == 9 && c.nsid == 3 && c.rsvd2 == 0 &&
	      c.rsvd3 == 0 && c.mptr == 0 && c.cdw10 == 0x22334455 && c.cdw11 == 0x11 && c.cdw12 == (7u | (1u << 30)) &&
	      c.cdw13 == 0 && c.cdw14 == 0 && c.cdw15 == 0 && c.dptr.prp.prp1 == 0x10000 && c.dptr.prp.prp2 == 0);
	/* d4 = the route's nsid is the same command; a foreign nsid is not an IO kind (A15: replay has no nsid) */
	{
		struct spdk_nvme_cmd c2;

		d[4] = 3;
		CHECK(iau_tile_sqe_from_io(d, 9, 3, 9, list, 0xF000, &c2) == 0 && memcmp(&c, &c2, sizeof(c)) == 0);
		d[4] = 5;
		CHECK(iau_tile_sqe_from_io(d, 9, 3, 9, list, 0xF000, &c2) == -ENOTSUP);
		d[4] = 0;
	}
	/* LR, fuse and the gen tag pass through */
	d[0] = iau_tile_d0(SPDK_NVME_OPC_WRITE, IAU_TILE_F_LR | SPDK_NVME_CMD_FUSE_SECOND, 7, 7, 0);
	CHECK(iau_tile_sqe_from_io(d, 0x5123, 3, 9, list, 0xF000, &c) == 0 && c.opc == 1 &&
	      c.fuse == SPDK_NVME_CMD_FUSE_SECOND && c.cid == 0x5123 && c.cdw12 == (7u | (1u << 31)));
	/* no data: PRPs 0 whatever d2 says */
	d[0] = iau_tile_d0(SPDK_NVME_OPC_FLUSH, 0, 1, 0, 0); d[1] = 0; d[2] = 0x10000;
	CHECK(iau_tile_sqe_from_io(d, 1, 3, 9, list, 0, &c) == 0 && c.dptr.prp.prp1 == 0 && c.dptr.prp.prp2 == 0 &&
	      c.nsid == 3 && c.cdw12 == 0);
	/* DSM: 4 ranges = 64 B, cdw10/cdw11 from d1 */
	d[0] = iau_tile_d0(SPDK_NVME_OPC_DATASET_MANAGEMENT, 0, 1, 0, 0); d[1] = 3 | (4ull << 32); d[2] = 0x30000;
	CHECK(iau_tile_sqe_from_io(d, 2, 3, 9, list, 0, &c) == 0 && c.cdw10 == 3 && c.cdw11 == 4 && c.cdw12 == 0 &&
	      c.dptr.prp.prp1 == 0x30000 && c.dptr.prp.prp2 == 0);
	/* three pages via the engine's list */
	d[0] = iau_tile_d0(SPDK_NVME_OPC_READ, 0, 1, 15, 0); d[1] = 0x2000; d[2] = 0x10800;
	CHECK(iau_tile_sqe_from_io(d, 3, 3, 9, list, 0xF000, &c) == 0 && c.dptr.prp.prp1 == 0x10800 &&
	      c.dptr.prp.prp2 == 0xF000 && list[0] == 0x11000 && list[1] == 0x12000);
	/* beyond 128 KiB (any offset) or a PRP1 that is not dword aligned: -EINVAL; an unknown opcode or a non-IO
	 * kind: -ENOTSUP */
	d[0] = iau_tile_d0(SPDK_NVME_OPC_READ, 0, 1, 32, 0);	/* 33 x 4 KiB at an odd offset */
	CHECK(iau_tile_sqe_from_io(d, 3, 3, 12, list, 0xF000, &c) == -EINVAL);
	d[2] = 0x40000;						/* 33 x 4 KiB aligned */
	CHECK(iau_tile_sqe_from_io(d, 3, 3, 12, list, 0xF000, &c) == -EINVAL);
	d[0] = iau_tile_d0(SPDK_NVME_OPC_READ, 0, 1, 7, 0); d[2] = 0x10002;
	CHECK(iau_tile_sqe_from_io(d, 3, 3, 9, list, 0xF000, &c) == -EINVAL);
	d[0] = iau_tile_d0(SPDK_NVME_OPC_FLUSH, 0, 1, 0, 0);	/* no data: d2 ignored */
	CHECK(iau_tile_sqe_from_io(d, 3, 3, 9, list, 0, &c) == 0 && c.dptr.prp.prp1 == 0);
	d[0] = iau_tile_d0(0x7F, 0, 1, 0, 0);
	CHECK(iau_tile_sqe_from_io(d, 1, 3, 9, list, 0, &c) == -ENOTSUP);
	for (k = IAU_TILE_K_RAW; k <= 0xF; k++) {
		d[0] = iau_tile_d0(SPDK_NVME_OPC_READ, (uint8_t)(k << IAU_TILE_F_KIND_SHIFT), 1, 0, 0);
		CHECK(iau_tile_sqe_from_io(d, 1, 3, 9, list, 0, &c) == -ENOTSUP);
	}
}

static void
test_cmd_is_io(void)
{
	struct spdk_nvme_cmd c, b;
	const uint64_t buf = 0x10000;

	memset(&b, 0, sizeof(b));
	b.opc = SPDK_NVME_OPC_READ; b.nsid = 3; b.cdw12 = 7; b.cdw10 = 0x55; b.cid = 0x77;
	b.dptr.prp.prp1 = 0xDEAD000; b.dptr.prp.prp2 = 0xBEEF000;	/* host PRPs are irrelevant: d2 carries the buffer */
	CHECK(iau_tile_cmd_is_io(&b, buf, 9, 3));
	c = b; c.nsid = 5; CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));	/* foreign nsid -> RAW (A15) */
	c = b; c.nsid = 0; CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));	/* nsid 0 -> RAW: the SSD sees the stock SQE */
	c = b; c.nsid = 0; CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 0));	/* a route without an nsid has no IO kind */
	c = b; c.rsvd1 = 1; CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));
	c = b; c.psdt = 1; CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));
	c = b; c.rsvd2 = 1; CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));
	c = b; c.rsvd3 = 1; CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));
	c = b; c.mptr = 1; CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));
	c = b; c.cdw12 = 7 | (1u << 26); CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));	/* PRINFO */
	c = b; c.cdw12 = 7 | (1u << 29); CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));	/* PRINFO */
	c = b; c.cdw12 = 7 | (1u << 20); CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));	/* DTYPE */
	c = b; c.cdw12 = 7 | (1u << 16); CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));
	c = b; c.cdw13 = 1; CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));
	c = b; c.cdw14 = 1; CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));
	c = b; c.cdw15 = 1; CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));
	c = b; c.cdw12 = 7 | (1u << 30) | (1u << 31); CHECK(iau_tile_cmd_is_io(&c, buf, 9, 3));	/* FUA, LR */
	c = b; c.fuse = SPDK_NVME_CMD_FUSE_FIRST; CHECK(iau_tile_cmd_is_io(&c, buf, 9, 3));
	c = b; c.cdw12 = 31; CHECK(iau_tile_cmd_is_io(&c, buf, 12, 3));	/* 128 KiB */
	c = b; c.cdw12 = 31; CHECK(iau_tile_cmd_is_io(&c, buf + 0x800, 12, 3));	/* 128 KiB, 32 list entries */
	c = b; c.cdw12 = 32; CHECK(!iau_tile_cmd_is_io(&c, buf, 12, 3));	/* 132 KiB */
	/* the payload: PRP1 must be dword aligned, else RAW (whose stock PRP builder refuses it) */
	CHECK(!iau_tile_cmd_is_io(&b, buf + 2, 9, 3) && !iau_tile_cmd_is_io(&b, buf + 1, 9, 3));
	CHECK(iau_tile_cmd_is_io(&b, buf + 4, 9, 3));
	c = b; c.opc = 0x7F; CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));
	c = b; c.opc = SPDK_NVME_OPC_DATASET_MANAGEMENT; c.cdw12 = 0; c.cdw10 = 255; CHECK(iau_tile_cmd_is_io(&c, buf, 9, 3));
	c = b; c.opc = SPDK_NVME_OPC_DATASET_MANAGEMENT; c.cdw12 = 1; CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));
	c = b; c.opc = SPDK_NVME_OPC_WRITE_ZEROES; CHECK(iau_tile_cmd_is_io(&c, buf + 2, 9, 3));	/* no data */
	c = b; c.opc = SPDK_NVME_OPC_WRITE_ZEROES; c.cdw12 = 7 | (1u << 25); CHECK(!iau_tile_cmd_is_io(&c, buf, 9, 3));	/* DEAC */
	c = b; c.opc = SPDK_NVME_OPC_FLUSH; c.cdw12 = 0; CHECK(iau_tile_cmd_is_io(&c, 0x3, 9, 3));	/* no data */
	c = b; c.opc = SPDK_NVME_OPC_FLUSH; c.cdw12 = 0; c.nsid = 0xFFFFFFFFu; CHECK(!iau_tile_cmd_is_io(&c, 0, 9, 3));
}

/* host command -> IO descriptor (iau_tile_d0_from_cmd, d1 = cdw10 | cdw11 << 32, d2 = buffer, d4 = nsid)
 * -> engine SQE == the command with cid = tag and PRPs from the buffer, for every command iau_tile_cmd_is_io()
 * accepts; and the replay of the same slot rebuilds the same SQE and list (D17, A15) */
static void
test_cmd_roundtrip_and_replay(void)
{
	static const uint8_t opcs[] = { SPDK_NVME_OPC_READ, SPDK_NVME_OPC_WRITE, SPDK_NVME_OPC_COMPARE,
					SPDK_NVME_OPC_FLUSH, SPDK_NVME_OPC_WRITE_ZEROES, SPDK_NVME_OPC_WRITE_UNCORRECTABLE,
					SPDK_NVME_OPC_VERIFY, SPDK_NVME_OPC_DATASET_MANAGEMENT, 0x7F
				      };
	uint64_t list[IAU_TILE_PRP_MAX], list2[IAU_TILE_PRP_MAX], d[8];
	struct spdk_nvme_cmd c, out, exp, rep;
	uint32_t n_io = 0, n_raw = 0, i;

	for (i = 0; i < 20000; i++) {
		uint64_t r = rnd(), r2 = rnd(), buf = rnd() & 0xFFFFFFFFFFull;
		uint8_t shift = (r & 1) ? 12 : 9, fl;
		uint16_t tag = iau_tile_tag((uint8_t)(r >> 8), (uint16_t)((r >> 12) % IAU_TILE_MAX_SLOTS));
		uint64_t d0_tmpl = iau_tile_d0(0, 0, (uint16_t)(r >> 24) & 0xFF, 0, (r >> 32) & 1);
		int64_t len;
		int rc;

		memset(&c, 0, sizeof(c));
		c.opc = opcs[(r >> 40) % sizeof(opcs)];
		c.fuse = (r >> 44) & 3;
		c.nsid = (r >> 46) & 1 ? 3 : ((r >> 47) & 1 ? 0 : 4);
		c.cid = (uint16_t)r2;
		c.cdw10 = (uint32_t)(r2 >> 16);
		c.cdw11 = (r2 >> 48) & 1 ? (uint32_t)rnd() : 0;
		c.cdw12 = (uint32_t)((r2 >> 49) & 1 ? (rnd() & 0x3F) : (rnd() & 0xF));	/* nlb; > 31 at 4 KiB: RAW */
		if ((r2 >> 50) & 1) { c.cdw12 |= 1u << 30; }			/* FUA */
		if ((r2 >> 51) & 1) { c.cdw12 |= 1u << 31; }			/* LR */
		if (((r2 >> 52) & 7) == 0) { c.cdw12 |= 1u << (16 + ((r2 >> 55) % 14)); }	/* PI/DTYPE/rsvd: RAW */
		if (((r2 >> 59) & 7) == 0) { c.mptr = 0x1000; }
		if (((r2 >> 61) & 7) == 0) { c.cdw13 = 1; }
		c.dptr.prp.prp1 = rnd();
		if (((r2 >> 56) & 7) != 0) { buf &= ~3ull; }		/* 1 in 8 unaligned: RAW if it has data */
		if (!iau_tile_cmd_is_io(&c, buf, shift, 3)) {
			n_raw++;
			continue;
		}
		n_io++;
		CHECK(c.nsid == 3);
		d[0] = iau_tile_d0_from_cmd(&c, d0_tmpl);
		d[1] = iau_tile_d1_from_cmd(&c);
		d[2] = buf; d[3] = 0; d[4] = c.nsid; d[5] = rnd(); d[6] = rnd(); d[7] = 0;
		CHECK(iau_tile_d0_kind(d[0]) == IAU_TILE_K_IO && iau_tile_d0_route(d[0]) == iau_tile_d0_route(d0_tmpl) &&
		      iau_tile_d0_cflags(d[0]) == iau_tile_d0_cflags(d0_tmpl));
		fl = iau_tile_d0_flags(d[0]);
		CHECK((fl & IAU_TILE_F_FUSE_MASK) == c.fuse && ((fl & IAU_TILE_F_FUA) != 0) == ((c.cdw12 >> 30) & 1) &&
		      ((fl & IAU_TILE_F_LR) != 0) == ((c.cdw12 >> 31) & 1));
		len = iau_tile_io_len(c.opc, (uint16_t)c.cdw12, d[1], shift);
		rc = iau_tile_sqe_from_io(d, tag, 3, shift, list, 0xF000, &out);
		CHECK(rc == 0);
		if (rc != 0) { continue; }
		exp = c;
		exp.cid = tag;
		CHECK(iau_tile_prp(buf, (uint64_t)len, list2, 0xF000, &exp.dptr.prp.prp1, &exp.dptr.prp.prp2) == 0);
		CHECK(memcmp(&out, &exp, sizeof(out)) == 0);
		/* replay from the slot's fields (opc, flags, nlb, slba, buf; no nsid, no route) */
		memset(list2, 0, sizeof(list2));
		CHECK(iau_tile_replay_to_sqe(c.opc, fl, (uint16_t)c.cdw12, d[1], buf, 3, tag, shift, list2, 0xF000,
					   &rep) == 0);
		CHECK(memcmp(&rep, &out, sizeof(rep)) == 0);
		CHECK(memcmp(list2, list, sizeof(uint64_t) * iau_tile_prp_entries(buf, (uint64_t)len)) == 0);
	}
	CHECK(n_io > 2000 && n_raw > 2000);

	/* the plan's vector: {opc 2, flags FUA, nlb 7, slba, buf}, with a three-page list */
	d[0] = iau_tile_d0(SPDK_NVME_OPC_READ, IAU_TILE_F_FUA, 5, 15, IAU_TILE_CF_TMO);
	d[1] = 0xABCDEF012345ull; d[2] = 0x10800; d[3] = 0; d[4] = 0; d[5] = 1; d[6] = 2; d[7] = 0;
	memset(list, 0, sizeof(list)); memset(list2, 0, sizeof(list2));
	CHECK(iau_tile_sqe_from_io(d, 0x5123, 3, 9, list, 0xF000, &out) == 0);
	CHECK(iau_tile_replay_to_sqe(2, IAU_TILE_F_FUA, 15, 0xABCDEF012345ull, 0x10800, 3, 0x5123, 9, list2, 0xF000,
				   &rep) == 0);
	CHECK(memcmp(&rep, &out, sizeof(rep)) == 0 && memcmp(list, list2, sizeof(list)) == 0 && list[1] == 0x12000);
	/* replay keeps only fuse / FUA / LR of the slot's flags byte (bit 7 is the slot's RAW marker) */
	CHECK(iau_tile_replay_to_sqe(2, 0xF0 | IAU_TILE_F_FUA, 15, 0xABCDEF012345ull, 0x10800, 3, 0x5123, 9, list2,
				   0xF000, &rep) == 0 && memcmp(&rep, &out, sizeof(rep)) == 0);
	/* nlb 7 one page, as the plan states it */
	d[0] = iau_tile_d0(SPDK_NVME_OPC_READ, IAU_TILE_F_FUA, 5, 7, 0); d[2] = 0x10000;
	CHECK(iau_tile_sqe_from_io(d, 0x0042, 3, 9, list, 0xF000, &out) == 0);
	CHECK(iau_tile_replay_to_sqe(2, IAU_TILE_F_FUA, 7, 0xABCDEF012345ull, 0x10000, 3, 0x0042, 9, list2, 0xF000,
				   &rep) == 0 && memcmp(&rep, &out, sizeof(rep)) == 0);
	CHECK(iau_tile_replay_to_sqe(0x7F, 0, 0, 0, 0, 3, 1, 9, list2, 0xF000, &rep) == -ENOTSUP);
}

static void
test_records(void)
{
	struct spdk_nvme_status st;
	uint16_t s;
	uint8_t rec[32];
	uint64_t w[4], w2, w3;
	unsigned b;

	/* status words (phase bit 0 = 0) */
	memset(&st, 0, sizeof(st)); st.sct = 7; st.sc = 0xFE; memcpy(&s, &st, 2);
	CHECK(s == IAU_TILE_MARK_STATUS && IAU_TILE_MARK_STATUS == 0x0FFC && iau_tile_status(7, 0xFE, false) == 0x0FFC);
	memset(&st, 0, sizeof(st)); st.sc = SPDK_NVME_SC_ABORTED_BY_REQUEST; st.dnr = 1; memcpy(&s, &st, 2);
	CHECK(s == iau_tile_status(SPDK_NVME_SCT_GENERIC, SPDK_NVME_SC_ABORTED_BY_REQUEST, true) && s == 0x800E);
	memset(&st, 0, sizeof(st)); st.sct = SPDK_NVME_SCT_MEDIA_ERROR; st.sc = 0x81; memcpy(&s, &st, 2);
	CHECK(s == iau_tile_status(SPDK_NVME_SCT_MEDIA_ERROR, 0x81, false));
	CHECK(iau_tile_status(0, 0, false) == 0 && iau_tile_status(0xFF, 0xFF, true) == 0x8FFE);

	/* w2 = cdw0 | cdw1 << 32: rflags [47:40] (PARKED 40, ACK 41, CLOSED 42), retries [55:48], kind [63:56] */
	CHECK(IAU_TILE_W2_PARKED == 1ull << 40 && IAU_TILE_W2_ACK == 1ull << 41 && IAU_TILE_W2_CLOSED == 1ull << 42);
	CHECK(IAU_TILE_RF_PARKED == 0x01 && IAU_TILE_RF_ACK == 0x02 && IAU_TILE_RF_CLOSED == 0x04);
	CHECK((IAU_TILE_RF_CLOSED & (IAU_TILE_RF_PARKED | IAU_TILE_RF_ACK)) == 0);
	/* CLOSED (P4.5 fix round 2): a private ring's last R_DETACHED, after the final fetch; MARK, tag NONE, cold */
	w2 = iau_tile_w2(0, IAU_TILE_R_DETACHED, 0, IAU_TILE_RF_CLOSED);
	CHECK(w2 == (0x0300000000000000ull | IAU_TILE_W2_CLOSED) && w2 == 0x0300040000000000ull);
	CHECK(iau_tile_w2_kind(w2) == IAU_TILE_R_DETACHED && iau_tile_w2_rflags(w2) == IAU_TILE_RF_CLOSED &&
	      iau_tile_w2_retries(w2) == 0 && iau_tile_w2_cdw0(w2) == 0);
	CHECK((iau_tile_w2_rflags(iau_tile_w2(0, IAU_TILE_R_DETACHED, 0, 0)) & IAU_TILE_RF_CLOSED) == 0);	/* early DETACHED */
	CHECK(IAU_TILE_R_CPL == 0 && IAU_TILE_R_TIMEOUT == 1 && IAU_TILE_R_ABORTED == 2 && IAU_TILE_R_DETACHED == 3);
	CHECK(iau_tile_w2(0, IAU_TILE_R_CPL, 0, IAU_TILE_RF_PARKED) == IAU_TILE_W2_PARKED);
	CHECK(iau_tile_w2(3, IAU_TILE_R_CPL, 0, IAU_TILE_RF_ACK) == (3 | IAU_TILE_W2_ACK));
	w2 = iau_tile_w2(5, IAU_TILE_R_TIMEOUT, 2, 0);
	CHECK(w2 == 0x0102000000000005ull && iau_tile_w2_kind(w2) == 1 && iau_tile_w2_retries(w2) == 2 &&
	      iau_tile_w2_rflags(w2) == 0 && iau_tile_w2_cdw0(w2) == 5 && iau_tile_w2_cdw1(w2) == 0x01020000u);
	for (b = 0; b < 1000; b++) {
		uint64_t r = rnd();

		w2 = iau_tile_w2((uint32_t)r, (uint8_t)(r >> 32), (uint8_t)(r >> 40), (uint8_t)(r >> 48));
		CHECK(iau_tile_w2_cdw0(w2) == (uint32_t)r && iau_tile_w2_kind(w2) == (uint8_t)(r >> 32) &&
		      iau_tile_w2_retries(w2) == (uint8_t)(r >> 40) && iau_tile_w2_rflags(w2) == (uint8_t)(r >> 48));
		CHECK(((w2 >> 32) & 0xFF) == 0);	/* cdw1 [7:0] reserved, always 0 */
		CHECK((iau_tile_w2_cdw1(w2) == 0) == ((uint8_t)(r >> 32) == 0 && (uint8_t)(r >> 40) == 0 &&
						 (uint8_t)(r >> 48) == 0));
	}

	/* w3 = sqhd | route | tag | phase | status; status's own phase bit is dropped */
	w3 = iau_tile_w3(0x1234, 0x0007, 0x5123, 0x0FFC | 1);
	CHECK(w3 == 0x0FFC512300071234ull && iau_tile_w3_sqhd(w3) == 0x1234 && iau_tile_w3_route(w3) == 7 &&
	      iau_tile_w3_tag(w3) == 0x5123 && iau_tile_w3_status(w3) == 0x0FFC && iau_tile_w3_phase(w3) == 0);

	/* through the LOCKED packer: words at 0/8/16/24, ring phase at bit 48 */
	iau_pack_moded_record(1, 2, iau_tile_w2(5, 0, 0, 0), iau_tile_w3(3, 4, 6, iau_tile_status(0, 0, false)), 1, rec);
	memcpy(w, rec, 32);
	CHECK(w[0] == 1 && w[1] == 2 && w[2] == 5 && iau_tile_w3_sqhd(w[3]) == 3 && iau_tile_w3_route(w[3]) == 4 &&
	      iau_tile_w3_tag(w[3]) == 6 && iau_tile_w3_phase(w[3]) == 1 && iau_tile_w3_status(w[3]) == 0);
	{
		struct iau_tile_rec rr;

		memcpy(&rr, rec, sizeof(rr));
		CHECK(rr.w0 == w[0] && rr.w1 == w[1] && rr.w2 == w[2] && rr.w3 == w[3]);
	}

	/* the fast filter (D6): a plain first-issue success only; MARK alone and cdw1 alone each send a record cold */
#define PACKW3(st, ph) ({ iau_pack_moded_record(0, 0, 0, iau_tile_w3(1, 2, 3, (st)), (ph), rec); memcpy(w, rec, 32); w[3]; })
	w3 = PACKW3(0, 1);
	CHECK(iau_tile_rec_ready(w3, 1) && iau_tile_rec_fast(iau_tile_w2(0x1234, 0, 0, 0), w3, 1));
	CHECK(!iau_tile_rec_ready(w3, 0) && !iau_tile_rec_fast(0, w3, 0));
	w3 = PACKW3(0, 0);
	CHECK(iau_tile_rec_ready(w3, 0) && iau_tile_rec_fast(0, w3, 0) && !iau_tile_rec_ready(w3, 1) &&
	      !iau_tile_rec_fast(0, w3, 1));
	w3 = PACKW3(IAU_TILE_MARK_STATUS, 1);
	CHECK(iau_tile_rec_ready(w3, 1) && !iau_tile_rec_fast(iau_tile_w2(0, IAU_TILE_R_TIMEOUT, 0, 0), w3, 1));
	CHECK(!iau_tile_rec_fast(0, w3, 1));	/* MARK alone */
	w3 = PACKW3(0, 1);
	CHECK(!iau_tile_rec_fast(iau_tile_w2(0, IAU_TILE_R_TIMEOUT, 0, 0), w3, 1));	/* kind alone */
	CHECK(!iau_tile_rec_fast(iau_tile_w2(0, IAU_TILE_R_DETACHED, 0, 0), w3, 1));
	CHECK(!iau_tile_rec_fast(iau_tile_w2(0, 0, 1, 0), w3, 1));			/* retried */
	CHECK(!iau_tile_rec_fast(IAU_TILE_W2_PARKED, w3, 1) && !iau_tile_rec_fast(IAU_TILE_W2_ACK | 3, w3, 1));
	CHECK(!iau_tile_rec_fast(IAU_TILE_W2_CLOSED, w3, 1));				/* CLOSED alone */
	CHECK(iau_tile_rec_fast(0xFFFFFFFFu, w3, 1));				/* cdw0 is data */
	for (b = 1; b < 12; b++) {	/* every SC / SCT bit sends a record cold */
		w3 = PACKW3((uint16_t)(1u << b), 1);
		CHECK(iau_tile_rec_ready(w3, 1) && !iau_tile_rec_fast(0, w3, 1));
	}
	for (b = 12; b < 16; b++) {	/* CRD, M, DNR alone are not errors (spdk_nvme_cpl_is_error) */
		w3 = PACKW3((uint16_t)(1u << b), 1);
		CHECK(iau_tile_rec_fast(0, w3, 1));
	}
	CHECK(IAU_TILE_W3_FAST_MASK == 0x0FFF);
	/* the host dispatches on kind only, never on status == MARK: a CPL record whose (SSD) status is
	 * SCT 7 / SC 0xFE is an error completion, cold, delivered to its callback with cdw1 masked */
	{
		struct spdk_nvme_cpl cpl;

		w2 = iau_tile_w2(0x77, IAU_TILE_R_CPL, 0, 0);
		w3 = PACKW3(IAU_TILE_MARK_STATUS, 1);
		CHECK(!iau_tile_rec_fast(w2, w3, 1) && iau_tile_rec_ready(w3, 1) && iau_tile_w2_kind(w2) == IAU_TILE_R_CPL);
		iau_tile_rec_cpl(w2, w3, &cpl);
		CHECK(spdk_nvme_cpl_is_error(&cpl) && cpl.status.sct == 7 && cpl.status.sc == 0xFE && cpl.cdw0 == 0x77 &&
		      cpl.cdw1 == 0 && cpl.sqhd == 1 && cpl.sqid == 2 && cpl.cid == 3 && cpl.status.p == 1);
		/* cdw1 (kind, retries, rflags) never reaches the callback */
		iau_tile_rec_cpl(iau_tile_w2(5, IAU_TILE_R_ABORTED, 3, IAU_TILE_RF_PARKED | IAU_TILE_RF_ACK), PACKW3(0, 0), &cpl);
		CHECK(cpl.cdw0 == 5 && cpl.cdw1 == 0 && !spdk_nvme_cpl_is_error(&cpl) && cpl.status.p == 0);
		iau_tile_rec_cpl(iau_tile_w2(0, IAU_TILE_R_DETACHED, 0, IAU_TILE_RF_CLOSED), PACKW3(IAU_TILE_MARK_STATUS, 1), &cpl);
		CHECK(cpl.cdw1 == 0 && cpl.status.sct == 7 && cpl.status.sc == 0xFE);	/* CLOSED masked too */
	}
#undef PACKW3
}

/* load order (D6): the host loads w3 first with acquire semantics, then w2 / w0 / w1; the engine publishes
 * w0..w2 and then w3 with release semantics. iau_tile_rec_publish() writes the same 32 bytes as the LOCKED
 * packer. Single-thread values, then a two-thread ring stress (the producer reuses a slot only after the
 * consumer released it, as host credits do) that ThreadSanitizer checks for the stated ordering. */
#define ORD_RING 64u
#define ORD_N 100000u
static volatile struct iau_tile_rec g_ord_ring[ORD_RING] __attribute__((aligned(64)));
static uint32_t g_ord_consumed;

static void *
ord_producer(void *arg)
{
	uint32_t i;

	(void)arg;
	for (i = 0; i < ORD_N; i++) {
		while (i - __atomic_load_n(&g_ord_consumed, __ATOMIC_ACQUIRE) >= ORD_RING) {
		}
		iau_tile_rec_publish(&g_ord_ring[i % ORD_RING], 0x1000ull + i, ~(uint64_t)i,
				   iau_tile_w2(i, (uint8_t)(i & 3), 0, 0), iau_tile_w3((uint16_t)i, 1, (uint16_t)(i % 4095), 0),
				   (uint8_t)((i / ORD_RING + 1) & 1));
	}
	return NULL;
}

static void
test_rec_order(void)
{
	struct iau_tile_rec r;
	uint8_t rec[32];
	uint64_t w2, w3;
	pthread_t t;
	uint32_t i, bad = 0;

	memset(&r, 0, sizeof(r));
	iau_tile_rec_publish((volatile struct iau_tile_rec *)&r, 0x11, 0x22, iau_tile_w2(9, IAU_TILE_R_TIMEOUT, 2, 0),
			   iau_tile_w3(4, 5, 0x5123, IAU_TILE_MARK_STATUS | 1), 0);
	iau_pack_moded_record(0x11, 0x22, iau_tile_w2(9, IAU_TILE_R_TIMEOUT, 2, 0),
			      iau_tile_w3(4, 5, 0x5123, IAU_TILE_MARK_STATUS | 1), 0, rec);
	CHECK(memcmp(&r, rec, 32) == 0);
	iau_tile_rec_publish((volatile struct iau_tile_rec *)&r, 1, 2, 3, iau_tile_w3(4, 5, 6, 0), 1);
	iau_pack_moded_record(1, 2, 3, iau_tile_w3(4, 5, 6, 0), 1, rec);
	CHECK(memcmp(&r, rec, 32) == 0);
	w2 = 0;
	w3 = iau_tile_rec_peek((const volatile struct iau_tile_rec *)&r, &w2);
	CHECK(w3 == r.w3 && w2 == 3 && iau_tile_rec_ready(w3, 1) && iau_tile_w3_tag(w3) == 6);

	memset((void *)g_ord_ring, 0, sizeof(g_ord_ring));
	__atomic_store_n(&g_ord_consumed, 0, __ATOMIC_RELEASE);
	CHECK(pthread_create(&t, NULL, ord_producer, NULL) == 0);
	for (i = 0; i < ORD_N; i++) {
		const volatile struct iau_tile_rec *s = &g_ord_ring[i % ORD_RING];
		uint8_t phase = (uint8_t)((i / ORD_RING + 1) & 1);

		do {
			w3 = iau_tile_rec_peek(s, &w2);
		} while (!iau_tile_rec_ready(w3, phase));
		if (w2 != iau_tile_w2(i, (uint8_t)(i & 3), 0, 0) || s->w0 != 0x1000ull + i || s->w1 != ~(uint64_t)i ||
		    iau_tile_w3_sqhd(w3) != (uint16_t)i || iau_tile_w3_tag(w3) != (uint16_t)(i % 4095)) {
			bad++;
		}
		__atomic_store_n(&g_ord_consumed, i + 1, __ATOMIC_RELEASE);
	}
	CHECK(pthread_join(t, NULL) == 0);
	CHECK(bad == 0);
}

static void
test_tags(void)
{
	uint32_t g, sl;

	CHECK(iau_tile_tag(5, 0x123) == 0x5123 && iau_tile_tag_slot(0x5123) == 0x123 && iau_tile_tag_gen(0x5123) == 5);
	CHECK(iau_tile_tag(0x1F, 0x1123) == 0xF123);	/* fields masked */
	CHECK(IAU_TILE_TAG_SLOT_BITS == 12 && IAU_TILE_TAG_SLOT_MASK == 0xFFF && IAU_TILE_TAG_GEN_MASK == 0xF);
	CHECK(IAU_TILE_TAG_NONE == 0xFFFF && IAU_TILE_MAX_SLOTS == 4095);
	CHECK(iau_tile_tag(15, 4095) == IAU_TILE_TAG_NONE);	/* why the pool is capped at 4095 (A15) */
	for (g = 0; g < 16; g++) {
		for (sl = 0; sl < IAU_TILE_MAX_SLOTS; sl++) {
			uint16_t t = iau_tile_tag((uint8_t)g, (uint16_t)sl);

			if (t == IAU_TILE_TAG_NONE || iau_tile_tag_slot(t) != sl || iau_tile_tag_gen(t) != g) {
				CHECK(t != IAU_TILE_TAG_NONE && iau_tile_tag_slot(t) == sl && iau_tile_tag_gen(t) == g);
			}
		}
	}
	CHECK(iau_tile_gen_next(0) == 1 && iau_tile_gen_next(14) == 15 && iau_tile_gen_next(15) == 0);
	/* a slot's tags repeat only after 16 reuses */
	{
		uint8_t gen = 0;

		for (g = 1; g < 16; g++) {
			gen = iau_tile_gen_next(gen);
			CHECK(iau_tile_tag(gen, 7) != iau_tile_tag(0, 7));
		}
		CHECK(iau_tile_tag(iau_tile_gen_next(gen), 7) == iau_tile_tag(0, 7));
	}
}

static void
test_qcfg2(void)
{
	uint64_t q, gcb;
	uint16_t route;
	uint8_t gen;
	unsigned b;

	CHECK(IAU_QCFG2_OFFSET == 0x5A00 && IAU_TILE_QIDS == 64 && IAU_QCFG2_OFFSET + 8 * IAU_TILE_QIDS == 0x5C00);
	CHECK(IAU_QCFG2_GCB_MASK == 0xFFFFFFFFFFFFF000ull && IAU_QCFG2_TILE == 0x800 && IAU_QCFG2_GEN_SHIFT == 8 &&
	      IAU_QCFG2_GEN_MASK == 0x7 && IAU_QCFG2_ROUTE_MASK == 0xFF);
	CHECK((IAU_QCFG2_GCB_MASK ^ IAU_QCFG2_TILE ^ (IAU_QCFG2_GEN_MASK << IAU_QCFG2_GEN_SHIFT) ^
	       IAU_QCFG2_ROUTE_MASK) == UINT64_MAX &&
	      (IAU_QCFG2_GCB_MASK | IAU_QCFG2_TILE | (IAU_QCFG2_GEN_MASK << IAU_QCFG2_GEN_SHIFT) |
	       IAU_QCFG2_ROUTE_MASK) == UINT64_MAX);
	q = iau_tile_qcfg2_pack(0x7000, 9, 0);
	CHECK(q == 0x7809 && iau_tile_qcfg2_unpack(q, &gcb, &route, &gen) == 0 && gcb == 0x7000 && route == 9 && gen == 0);
	q = iau_tile_qcfg2_pack(0x7000, 9, 5);
	CHECK(q == 0x7D09 && iau_tile_qcfg2_unpack(q, &gcb, &route, &gen) == 0 && gcb == 0x7000 && route == 9 && gen == 5);
	q = iau_tile_qcfg2_pack(0x7FFFFFFFF000ull, 255, 7);
	CHECK(q == 0x7FFFFFFFFFFFull && iau_tile_qcfg2_unpack(q, &gcb, &route, &gen) == 0 &&
	      gcb == 0x7FFFFFFFF000ull && route == 255 && gen == 7);
	/* pack refuses a GCB IOVA that is 0 or not 4 KiB aligned, a route > 255 and a gen > 7: it returns
	 * IAU_QCFG2_INVALID, which unpack (the target) refuses with -EINVAL, never a silent 40 B binding */
	CHECK(IAU_QCFG2_INVALID == IAU_QCFG2_TILE);
	CHECK(iau_tile_qcfg2_pack(0x7123, 9, 0) == IAU_QCFG2_INVALID && iau_tile_qcfg2_pack(0x7008, 9, 0) == IAU_QCFG2_INVALID);
	CHECK(iau_tile_qcfg2_pack(0, 9, 0) == IAU_QCFG2_INVALID);
	CHECK(iau_tile_qcfg2_pack(0x7000, 0x100, 0) == IAU_QCFG2_INVALID && iau_tile_qcfg2_pack(0x7000, 9, 8) == IAU_QCFG2_INVALID);
	CHECK(iau_tile_qcfg2_unpack(IAU_QCFG2_INVALID, &gcb, &route, &gen) == -EINVAL);
	CHECK(iau_tile_qcfg2_unpack(0, &gcb, &route, &gen) == -ENOENT);
	CHECK(iau_tile_qcfg2_unpack(0x7009, &gcb, &route, &gen) == -EINVAL && gcb == 0x7000 && route == 9);	/* no TILE */
	CHECK(iau_tile_qcfg2_unpack(IAU_QCFG2_TILE | 9, &gcb, &route, &gen) == -EINVAL);	/* no GCB */
	CHECK(iau_tile_qcfg2_unpack(0x700, &gcb, &route, &gen) == -EINVAL);
	for (b = 0; b < 1000; b++) {
		uint64_t r = rnd();
		uint64_t ga = r & IAU_QCFG2_GCB_MASK;

		if (ga == 0) { continue; }
		q = iau_tile_qcfg2_pack(ga, (uint16_t)(r & 0xFF), (uint8_t)((r >> 8) & 7));
		CHECK(iau_tile_qcfg2_unpack(q, &gcb, &route, &gen) == 0 && gcb == ga && route == (r & 0xFF) &&
		      gen == ((r >> 8) & 7));
	}
	CHECK(IAU_TILE_MEMBER_GEN_MASK == 0x7 && iau_tile_member_gen_next(0) == 1 && iau_tile_member_gen_next(7) == 0);
}

static void
test_invariant(void)
{
	uint32_t c;

	CHECK(IAU_TILE_CTRL_CREDITS == 2);
	CHECK(iau_tile_route_need_d(896) == 2691 && iau_tile_route_need_r(896) == 2691);	/* A1 */
	CHECK(iau_tile_route_need_d(0) == 3 && iau_tile_route_need_r(1) == 6);
	CHECK(iau_tile_route_need_d(0xFFFFFFFFu) == 3ull * 0xFFFFFFFFu + 3);	/* no 32-bit overflow */
	CHECK(iau_tile_ring_fits(2 * 2691, 2 * 2691, 5383, 5382));
	CHECK(!iau_tile_ring_fits(2 * 2691, 2 * 2691, 5382, 5382));	/* the D ring keeps one slot empty */
	CHECK(!iau_tile_ring_fits(2 * 2691, 2 * 2691, 5383, 5381));
	CHECK(iau_tile_ring_fits(0, 0, 1, 0) && !iau_tile_ring_fits(0, 0, 0, 0));
	CHECK(iau_tile_ring_fits(UINT32_MAX - 1, UINT32_MAX, UINT32_MAX, UINT32_MAX) &&
	      !iau_tile_ring_fits(UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX) &&
	      !iau_tile_ring_fits(1ull << 40, 0, UINT32_MAX, UINT32_MAX));
	/* default group ring 16384: six routes of 896 credits fit, seven do not */
	CHECK(iau_tile_ring_fits(6 * iau_tile_route_need_d(896), 6 * iau_tile_route_need_r(896), 16384, 16384) &&
	      !iau_tile_ring_fits(7 * iau_tile_route_need_d(896), 7 * iau_tile_route_need_r(896), 16384, 16384));
	/* private group of one (D4, A1): D and R entries round64(3c + 4) */
	CHECK(iau_tile_private_entries(896) == 2752 && iau_tile_private_entries(1) == 64 &&
	      iau_tile_private_entries(20) == 64 && iau_tile_private_entries(21) == 128);
	CHECK(iau_tile_private_entries(4095) == 12352 && iau_tile_private_entries(4096) == 0 &&
	      iau_tile_private_entries(UINT32_MAX) == 0);	/* beyond the slot pool: 0, no ring fits */
	CHECK(!iau_tile_ring_fits(iau_tile_route_need_d(4096), iau_tile_route_need_r(4096), iau_tile_private_entries(4096),
				iau_tile_private_entries(4096)));
	for (c = 1; c <= IAU_TILE_MAX_SLOTS; c++) {
		uint32_t e = iau_tile_private_entries(c);

		if (!(e % 64 == 0 && e >= 3 * c + 4 && e < 3 * c + 4 + 64 &&
		      iau_tile_ring_fits(iau_tile_route_need_d(c), iau_tile_route_need_r(c), e, e))) {
			CHECK(0 && "private ring entries");
			break;
		}
	}
}

int
main(void)
{
	test_layout();
	test_d0();
	test_prp();
	test_io_len_and_sqe();
	test_cmd_is_io();
	test_cmd_roundtrip_and_replay();
	test_records();
	test_rec_order();
	test_tags();
	test_qcfg2();
	test_invariant();
	if (fails) {
		printf("test_iau_tile_contract: %d FAILURES\n", fails);
		return 1;
	}
	printf("test_iau_tile_contract: ALL PASS\n");
	return 0;
}
