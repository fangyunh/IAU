/* Unit test for spdk/lib/nvmf/vfio_user_iau.c (no SPDK runtime needed).
 * Build: gcc -std=gnu11 -O2 -Wall -Werror -I spdk/include -I spdk/lib/nvmf \
 *        spdk/lib/nvmf/vfio_user_iau.c tests/realcore/test_vfio_user_iau.c -o t && ./t
 */
#include "spdk/stdinc.h"
#include "vfio_user_iau.h"
#include "vfio_user_iau_record.h"

#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); return 1; } } while (0)
#define ENTRIES 16

static uint64_t page[512];
static struct iau_desc_d descs[ENTRIES];
static uint64_t recs[ENTRIES * 4];

static struct spdk_nvme_cpl
mkcpl(uint16_t cid, uint16_t sqid, uint16_t sqhd, uint32_t cdw0)
{
	struct spdk_nvme_cpl c;

	memset(&c, 0, sizeof(c));
	c.cdw0 = cdw0;
	c.sqhd = sqhd;
	c.sqid = sqid;
	c.cid = cid;
	return c;
}

/* The pre-P1.2 decode (memset, then fields): iau_decode_desc must give the same 64 bytes. */
static void
ref_decode(const struct iau_desc_d *d, struct spdk_nvme_cmd *cmd)
{
	memset(cmd, 0, sizeof(*cmd));
	cmd->opc = (uint8_t)(d->w0 >> 56);
	cmd->fuse = (uint8_t)((d->w0 >> 48) & 0x3u);
	cmd->cid = (uint16_t)(d->w0 >> 32);
	cmd->nsid = 1;
	cmd->cdw10 = (uint32_t)(d->w1 & 0xFFFFFFFFu);
	cmd->cdw11 = (uint32_t)(d->w1 >> 32);
	cmd->cdw12 = ((uint32_t)(uint16_t)d->w0 << 16) | (uint32_t)(uint16_t)(d->w0 >> 16);
}

static int
rec_equals(uint32_t slot, uint64_t fn, uint64_t arg, const struct spdk_nvme_cpl *c, uint8_t phase)
{
	uint8_t want[32];
	uint64_t lo, hi;

	memcpy(&lo, (const uint8_t *)c, 8);
	memcpy(&hi, (const uint8_t *)c + 8, 8);
	iau_pack_moded_record(fn, arg, lo, hi, phase, want);
	return memcmp(&recs[slot * 4], want, 32) == 0;
}

int
main(void)
{
	struct iau_ctx ctx;
	struct spdk_nvme_cmd cmd;
	uint64_t fn, arg;
	uint32_t i;

	setenv("IAU_UNCORE_MODE", "3", 1);
	CHECK(iau_ctx_init(&ctx, page, 1000000000ULL) == -EINVAL);
	setenv("IAU_UNCORE_MODE", "0", 1);
	CHECK(iau_ctx_init(&ctx, page, 1000000000ULL) == 0);
	CHECK(!iau_mode_d(&ctx));
	iau_ctx_fini(&ctx);
	/* P3: mode 5 (IAU engine, arm I1e) is accepted and is not Mode D; 6 is refused */
	setenv("IAU_UNCORE_MODE", "5", 1);
	CHECK(iau_ctx_init(&ctx, page, 1000000000ULL) == 0);
	CHECK(iau_mode_engine(&ctx) && !iau_mode_d(&ctx));
	iau_ctx_fini(&ctx);
	setenv("IAU_UNCORE_MODE", "6", 1);
	CHECK(iau_ctx_init(&ctx, page, 1000000000ULL) == -EINVAL);
	/* IAU2: mode 7 is accepted and is neither Mode D nor mode 5; 8 is refused */
	setenv("IAU_UNCORE_MODE", "7", 1);
	CHECK(iau_ctx_init(&ctx, page, 1000000000ULL) == 0);
	CHECK(ctx.mode == IAU_MODE_IAU2 && !iau_mode_engine(&ctx) && !iau_mode_d(&ctx));
	iau_ctx_fini(&ctx);
	setenv("IAU_UNCORE_MODE", "8", 1);
	CHECK(iau_ctx_init(&ctx, page, 1000000000ULL) == -EINVAL);

	setenv("IAU_UNCORE_MODE", "4", 1);
	setenv("IAU_CQ_BATCH_N", "8", 1);
	setenv("IAU_CQ_BATCH_T_NS", "4000", 1);
	page[(IAU_SQ_DESC_RING_IOVA_OFFSET - IAU_BAR0_UNCORE_PAGE_OFFSET) / 8 + 1] = 0x1000;
	page[(IAU_CQ_REC_RING_IOVA_OFFSET - IAU_BAR0_UNCORE_PAGE_OFFSET) / 8 + 1] = 0x2000;
	CHECK(iau_ctx_init(&ctx, page, 1000000000ULL) == 0);
	CHECK(iau_mode_d(&ctx));
	CHECK(ctx.batch_t_ticks == 4000);
	CHECK(iau_desc_ring_iova(&ctx, 1) == 0x1000);
	CHECK(iau_rec_ring_iova(&ctx, 1) == 0x2000);
	CHECK(iau_sq_attach(&ctx, 0, ENTRIES, descs, recs) == -EINVAL);
	CHECK(iau_sq_attach(&ctx, 1, ENTRIES, descs, recs) == 0);

	/* decode: opcode 0x02, flags 0, cid 0x50, nlb 7, control 0x4000, slba 0x1122334455667788 */
	for (i = 0; i < ENTRIES; i++) {
		descs[i].w0 = (0x02ULL << 56) | ((uint64_t)(0x50 + i) << 32) | (7ULL << 16) | 0x4000ULL;
		descs[i].w1 = 0x1122334455667788ULL;
		descs[i].w2 = 0xC00C1E00ULL + i;
		descs[i].w3 = 0xA0000000ULL + i;
		descs[i].w4 = 0xF0000000ULL + i;
	}
	/* P1.2: explicit decode == memset + fields over all 64 bytes, into a garbage-filled command */
	{
		static const uint64_t w0s[] = { 0, ~0ULL, 0x02FF123456789ABCULL, 0x0103BEEF00000000ULL,
						0x7F00FFFF0000FFFFULL, 0x80FC0001FFFF0001ULL };
		struct spdk_nvme_cmd want;
		uint64_t f2, a2;
		uint32_t k;

		for (k = 0; k < sizeof(w0s) / sizeof(w0s[0]); k++) {
			struct iau_desc_d dd = { w0s[k], ~w0s[k] ^ 0x1122334455667788ULL, 7, 8 + k, 9 + k };

			memset(&cmd, 0xA5, sizeof(cmd));
			iau_decode_desc(&dd, &cmd, &f2, &a2);
			ref_decode(&dd, &want);
			CHECK(memcmp(&cmd, &want, sizeof(cmd)) == 0);
			CHECK(f2 == 9 + k && a2 == 8 + k);
		}
	}
	memset(&cmd, 0x5A, sizeof(cmd));
	iau_fetch_one(&ctx, 1, &cmd, &fn, &arg);
	CHECK(cmd.opc == 0x02 && cmd.cid == 0x50 && cmd.nsid == 1);
	CHECK(cmd.cdw10 == 0x55667788u && cmd.cdw11 == 0x11223344u);
	CHECK(cmd.cdw12 == ((0x4000u << 16) | 7u));
	CHECK(cmd.dptr.prp.prp1 == 0 && cmd.dptr.prp.prp2 == 0);
	CHECK(arg == 0xA0000000ULL && fn == 0xF0000000ULL);
	for (i = 1; i < ENTRIES; i++) {
		iau_fetch_one(&ctx, 1, &cmd, &fn, &arg);
	}
	CHECK(ctx.sq[1].dev_tail == 0 && ctx.sq[1].fetched == ENTRIES);
	/* P1.2 compare-and-wrap: a non-power-of-two ring wraps like (dev_tail + 1) % entries */
	CHECK(iau_sq_attach(&ctx, 2, 3, descs, recs) == 0);
	for (i = 0; i < 7; i++) {
		CHECK(ctx.sq[2].dev_tail == i % 3);
		iau_fetch_one(&ctx, 2, &cmd, &fn, &arg);
		CHECK(cmd.cid == 0x50 + (i % 3) && arg == 0xA0000000ULL + (i % 3));
	}
	CHECK(ctx.sq[2].dev_tail == 7 % 3 && ctx.sq[2].fetched == 7);
	iau_sq_detach(&ctx, 2);

	/* P1.2: iau_cpl_hi_word == bytes [8:16) of a zeroed cpl with sqhd/sqid/cid/sct/sc set */
	{
		static const uint8_t scs[] = { 0, 1, 0x0B, 0x80, 0xFF };
		static const uint16_t v16[] = { 0, 1, 0x00FF, 0x8001, 0xFFFF };
		uint32_t a, b;
		uint8_t t;

		for (a = 0; a < 5; a++) {
			for (b = 0; b < 5; b++) {
				for (t = 0; t < 8; t++) {
					struct spdk_nvme_cpl c;
					uint64_t hi;

					memset(&c, 0, sizeof(c));
					c.sqhd = v16[a];
					c.sqid = v16[(a + b) % 5];
					c.cid = v16[b];
					c.status.sct = t;
					c.status.sc = scs[(a + t) % 5];
					memcpy(&hi, (const uint8_t *)&c + 8, 8);
					CHECK(iau_cpl_hi_word(v16[a], v16[(a + b) % 5], v16[b], t, scs[(a + t) % 5]) == hi);
				}
			}
		}
	}

	/* 7 completions stage, nothing published; the 8th flushes all 8 with phase 1.
	 * P1.2: odd ones go through iau_complete_words with the cpl's raw words. */
	for (i = 0; i < 7; i++) {
		struct spdk_nvme_cpl c = mkcpl(0x50 + i, 1, i, 0);

		if (i & 1) {
			uint64_t lo, hi;

			memcpy(&lo, &c, 8);
			memcpy(&hi, (const uint8_t *)&c + 8, 8);
			iau_complete_words(&ctx, 1, 0xF0000000ULL + i, 0xA0000000ULL + i, lo, hi, 100);
		} else {
			iau_complete(&ctx, 1, 0xF0000000ULL + i, 0xA0000000ULL + i, &c, 100);
		}
	}
	for (i = 0; i < ENTRIES * 4; i++) {
		CHECK(recs[i] == 0);
	}
	CHECK(ctx.sq[1].credits_in_use == 7);
	CHECK(iau_sq_has_staged(&ctx, 1));
	{
		struct spdk_nvme_cpl c = mkcpl(0x57, 1, 7, 0);
		iau_complete(&ctx, 1, 0xF0000007ULL, 0xA0000007ULL, &c, 100);
	}
	CHECK(ctx.sq[1].emitted == 8 && ctx.sq[1].credits_in_use == 0 && ctx.sq[1].flush_by_n == 1);
	CHECK(!iau_sq_has_staged(&ctx, 1));
	/* P1.2: with nothing staged the timer is a no-op whatever the tick (the poller skips the read) */
	iau_sq_poll_timer(&ctx, 1, UINT64_MAX);
	CHECK(ctx.sq[1].emitted == 8 && ctx.sq[1].flush_by_t == 0);
	for (i = 0; i < 8; i++) {
		struct spdk_nvme_cpl c = mkcpl(0x50 + i, 1, i, 0);
		CHECK(rec_equals(i, 0xF0000000ULL + i, 0xA0000000ULL + i, &c, 1));
	}

	/* timer flush: one staged at t=1000; not yet at t=4999; flushed at t=5000 */
	{
		struct spdk_nvme_cpl c = mkcpl(0x58, 1, 8, 0xDEADBEEFu);
		uint64_t lo, hi;

		memcpy(&lo, &c, 8);
		memcpy(&hi, (const uint8_t *)&c + 8, 8);
		iau_complete_words(&ctx, 1, 0xF0000008ULL, 0xA0000008ULL, lo, hi, 1000);
		iau_sq_poll_timer(&ctx, 1, 4999);
		CHECK(ctx.sq[1].emitted == 8);
		iau_sq_poll_timer(&ctx, 1, 5000);
		CHECK(ctx.sq[1].emitted == 9 && ctx.sq[1].flush_by_t == 1);
		CHECK(rec_equals(8, 0xF0000008ULL, 0xA0000008ULL, &c, 1));
	}

	/* wrap: 7 more fill slots 9..15 (phase 1); the 17th record lands in slot 0 with phase 0 */
	for (i = 9; i < 17; i++) {
		struct spdk_nvme_cpl c = mkcpl(0x50 + (i % ENTRIES), 1, (uint16_t)i, 0);
		iau_complete(&ctx, 1, 0xF0000000ULL + i, 0xA0000000ULL + i, &c, 2000);
	}
	CHECK(ctx.sq[1].emitted == 17 && ctx.sq[1].rec_tail == 1 && ctx.sq[1].rec_phase == 0);
	{
		struct spdk_nvme_cpl c = mkcpl(0x50, 1, 16, 0);
		CHECK(rec_equals(0, 0xF0000010ULL, 0xA0000010ULL, &c, 0));
	}
	iau_sq_detach(&ctx, 1);
	CHECK(!ctx.sq[1].active);
	iau_ctx_fini(&ctx);

	/* T6.4: per-SQ state is cache-line private */
	CHECK(iau_ctx_init(&ctx, page, 1000000000ULL) == 0);
	CHECK(((uintptr_t)&ctx.sq[1]) % IAU_SQ_ALIGN == 0);
	CHECK(((uintptr_t)&ctx.sq[2] - (uintptr_t)&ctx.sq[1]) == sizeof(struct iau_sq));
	CHECK(sizeof(struct iau_sq) >= IAU_SQ_ALIGN);
	iau_ctx_fini(&ctx);
	CHECK(ctx.sq == NULL);
	iau_ctx_fini(&ctx);
	CHECK(ctx.sq == NULL);

	/* F4: with IAU_CQ_BATCH_N unset the default is 1 (no coalescing). */
	unsetenv("IAU_CQ_BATCH_N");
	setenv("IAU_UNCORE_MODE", "4", 1);
	CHECK(iau_ctx_init(&ctx, page, 1000000000ULL) == 0);
	CHECK(ctx.batch_n == 1);
	iau_ctx_fini(&ctx);
	printf("test_vfio_user_iau: ALL PASS\n");
	return 0;
}
