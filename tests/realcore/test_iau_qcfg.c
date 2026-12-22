/* IAU-next P3.5: the QCFG[q] encoding, host == target (no SPDK runtime needed).
 * valid[0] | reserved[15:1] = 0 | credits[31:16] | nsid[63:32]. The host header's
 * nvme_pcie_iau_qcfg_pack() (test_iau_qcfg_host.c) must equal the target's iau_qcfg_pack(), and
 * iau_qcfg_unpack() must invert both and refuse an unregistered word or a set reserved bit.
 * Build: bash tests/realcore/run_c_tests.sh qcfg */
#include "spdk/stdinc.h"
#include "vfio_user_iau.h"

#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); return 1; } } while (0)

uint64_t host_qcfg_pack(uint16_t credits, uint32_t nsid);
uint64_t host_qcfg_field(int k);

int
main(void)
{
	static const uint16_t cr[] = { 0, 1, 2, 127, 128, 880, 896, 0x7FFF, 0x8000, 0xFFFE, 0xFFFF };
	static const uint32_t ns[] = { 0, 1, 2, 0xFFFF, 0x10000, 0x7FFFFFFFu, 0x80000000u, 0xFFFFFFFEu, 0xFFFFFFFFu };
	const uint64_t tgt[] = { IAU_QCFG_OFFSET, IAU_QCFG_VALID, IAU_QCFG_RSVD_MASK, IAU_QCFG_CREDITS_SHIFT,
				 IAU_QCFG_CREDITS_MASK, IAU_QCFG_NSID_SHIFT, IAU_QCFG_NSID_MASK
			       };
	uint32_t c, n, i, j, b;
	uint64_t q;

	/* the macros themselves, host == target */
	for (i = 0; i < sizeof(tgt) / sizeof(tgt[0]); i++) {
		CHECK(host_qcfg_field((int)i) == tgt[i]);
	}
	CHECK(host_qcfg_field((int)i) == UINT64_MAX);

	/* golden words: the check_l fixture's MD_ENGINE qcfg (credits 896, nsid 1), and the extremes */
	CHECK(iau_qcfg_pack(896, 1) == 0x0000000103800001ULL);
	CHECK(iau_qcfg_pack(0, 0) == IAU_QCFG_VALID);
	CHECK(iau_qcfg_pack(0xFFFF, 0xFFFFFFFFu) == 0xFFFFFFFFFFFF0001ULL);

	/* host pack == target pack; unpack inverts it; valid set, reserved [15:1] zero */
	for (i = 0; i < sizeof(cr) / sizeof(cr[0]); i++) {
		for (j = 0; j < sizeof(ns) / sizeof(ns[0]); j++) {
			q = iau_qcfg_pack(cr[i], ns[j]);
			CHECK(q == host_qcfg_pack(cr[i], ns[j]));
			CHECK((q & IAU_QCFG_VALID) != 0 && (q & IAU_QCFG_RSVD_MASK) == 0);
			c = n = 0xDEADBEEFu;
			CHECK(iau_qcfg_unpack(q, &c, &n) == 0);
			CHECK(c == cr[i] && n == ns[j]);
		}
	}

	/* an unregistered word (valid clear) is -ENOENT; any reserved bit is -EINVAL, with or without
	 * valid; the fields are decoded in every case */
	c = n = 7;
	CHECK(iau_qcfg_unpack(0, &c, &n) == -ENOENT && c == 0 && n == 0);
	q = iau_qcfg_pack(896, 1);
	CHECK(iau_qcfg_unpack(q & ~IAU_QCFG_VALID, &c, &n) == -ENOENT && c == 896 && n == 1);
	for (b = 1; b < 16; b++) {
		CHECK(iau_qcfg_unpack(q | (1ULL << b), &c, &n) == -EINVAL && c == 896 && n == 1);
		CHECK(iau_qcfg_unpack((q & ~IAU_QCFG_VALID) | (1ULL << b), &c, &n) == -EINVAL);
	}

	/* P3.9: what the target does with QCFG[q] when the host creates the I/O SQ (D5). Mode 5 binds a
	 * registered queue (credits/nsid decoded; their ranges are the engine's iau_eng_q_init() refusal) and
	 * refuses an unregistered one (-ENOENT) or a reserved bit (-EINVAL). Modes 0 and 4 run without an
	 * engine only on QCFG 0; a word the host wrote (an engine-bound host against a target without
	 * engines) is -EEXIST, a reserved bit -EINVAL. */
	c = n = 0;
	CHECK(iau_qcfg_decide(IAU_MODE_ENGINE, q, &c, &n) == IAU_QCFG_BIND && c == 896 && n == 1);
	CHECK(iau_qcfg_decide(IAU_MODE_ENGINE, iau_qcfg_pack(0, 1), &c, &n) == IAU_QCFG_BIND && c == 0 && n == 1);
	CHECK(iau_qcfg_decide(IAU_MODE_ENGINE, 0, &c, &n) == -ENOENT);
	CHECK(iau_qcfg_decide(IAU_MODE_ENGINE, q & ~IAU_QCFG_VALID, &c, &n) == -ENOENT);
	for (b = 1; b < 16; b++) {
		CHECK(iau_qcfg_decide(IAU_MODE_ENGINE, q | (1ULL << b), &c, &n) == -EINVAL);
	}
	{
		static const int no_engine[] = { IAU_MODE_BASELINE, IAU_MODE_D };

		for (i = 0; i < sizeof(no_engine) / sizeof(no_engine[0]); i++) {
			CHECK(iau_qcfg_decide(no_engine[i], 0, &c, &n) == IAU_QCFG_NONE);
			CHECK(iau_qcfg_decide(no_engine[i], q, &c, &n) == -EEXIST);
			CHECK(iau_qcfg_decide(no_engine[i], iau_qcfg_pack(0, 0), &c, &n) == -EEXIST);
			CHECK(iau_qcfg_decide(no_engine[i], q & ~IAU_QCFG_VALID, &c, &n) == -EEXIST);
			CHECK(iau_qcfg_decide(no_engine[i], q | 2, &c, &n) == -EINVAL);
			CHECK(iau_qcfg_decide(no_engine[i], 2, &c, &n) == -EINVAL);
		}
	}
	CHECK(IAU_QCFG_NONE == 0 && IAU_QCFG_BIND > 0);
	printf("test_iau_qcfg: ALL PASS\n");
	return 0;
}
