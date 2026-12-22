/* IAU2 host-engine contract: layout and registration-block placement (spdk/include/spdk_internal/iau2_abi.h). */
#include <stddef.h>
#include <stdio.h>
#include "spdk_internal/iau2_abi.h"

_Static_assert(sizeof(struct iau2_desc) == 32, "desc 32 B");
_Static_assert(sizeof(struct iau2_rec) == 16, "rec 16 B");
_Static_assert(sizeof(struct iau2_exc) == 16, "exc 16 B");
_Static_assert(offsetof(struct iau2_desc, cb_arg) == 24, "desc cb_arg at 24");
_Static_assert(offsetof(struct iau2_rec, cb_arg) == 0, "rec cb_arg at 0");
_Static_assert(offsetof(struct iau2_rec, cdw0) == 8, "rec cdw0 at 8");
_Static_assert(offsetof(struct iau2_rec, status) == 12, "rec status at 12");
_Static_assert(offsetof(struct iau2_rec, cb_idx) == 14, "rec cb_idx at 14");
_Static_assert(offsetof(struct iau2_rec, flags) == 15, "rec flags at 15");
/* Task 12b: a notice's count, a BUSY's descriptor position */
_Static_assert(offsetof(struct iau2_exc, slot) == 0 && offsetof(struct iau2_exc, kind) == 4 &&
	       offsetof(struct iau2_exc, drive) == 5 && offsetof(struct iau2_exc, notices) == 6 &&
	       offsetof(struct iau2_exc, half) == 7 && offsetof(struct iau2_exc, line) == 8 &&
	       offsetof(struct iau2_exc, timeouts) == 12, "exc fields");

/* The IAU2 page must not touch the old IAU page 0x5000-0x5FFF and must end inside BAR0 (0x8000 = NVME_REG_BAR0_SIZE, vfio_user.c). */
_Static_assert(IAU2_BAR0_PAGE_OFFSET >= 0x6000 && IAU2_BAR0_PAGE_OFFSET + IAU2_BAR0_PAGE_SIZE <= 0x8000, "IAU2 page outside old page, inside BAR0");
_Static_assert(IAU2_REG_BASE >= IAU2_BAR0_PAGE_OFFSET && IAU2_REG_END <= IAU2_BAR0_PAGE_OFFSET + IAU2_BAR0_PAGE_SIZE, "blocks fit the IAU2 page");
_Static_assert(IAU2_REG_BASE % 64 == 0 && IAU2_REG_STRIDE == 64, "one cache line per core");
_Static_assert(IAU2_REG_END == IAU2_REG_BASE + IAU2_REG_MAX_CORES * IAU2_REG_STRIDE, "end");
_Static_assert(IAU2_REG_DOORBELL + 8 <= IAU2_REG_STRIDE && IAU2_REG_REGISTERED + 8 <= IAU2_REG_STRIDE, "fields in block");

/* IAU2 window (spec 3c): goal-build sized, page lists page-aligned, 4 + 1 + 128 MiB, above 2^56 - 1 user addresses */
_Static_assert(IAU2_WIN_QUEUES >= 128 && IAU2_WIN_SLOTS >= 32768 && IAU2_WIN_SLOTS >= IAU2_SLOTS, "goal build");
_Static_assert(IAU2_WIN_SQ >= (1ull << 56) && IAU2_WIN_LIST % 4096 == 0, "placement");
_Static_assert(IAU2_WIN_END - IAU2_WIN_SQ == (4ull + 1 + 128) << 20, "size");

static int
dec(uint64_t addr, enum iau2_win_region r, uint32_t index, uint32_t entry)
{
	uint32_t i = ~0u, e = ~0u;

	return iau2_win_decode(addr, &i, &e) == r && (r == IAU2_WR_NONE || (i == index && e == entry));
}

int main(void)
{
	if (!dec(IAU2_SQ_ADDR(0, 0), IAU2_WR_SQ, 0, 0) || !dec(IAU2_SQ_ADDR(127, 511), IAU2_WR_SQ, 127, 511) ||
	    !dec(IAU2_CQ_ADDR(0, 0), IAU2_WR_CQ, 0, 0) || !dec(IAU2_CQ_ADDR(3, 5) + 8, IAU2_WR_CQ, 3, 5) ||
	    !dec(IAU2_CQ_ADDR(127, 511), IAU2_WR_CQ, 127, 511) || !dec(IAU2_LIST_ADDR(0), IAU2_WR_LIST, 0, 0) ||
	    !dec(IAU2_LIST_ADDR(32767) + 4095, IAU2_WR_LIST, 32767, 511) || !dec(IAU2_WIN_SQ - 1, IAU2_WR_NONE, 0, 0) ||
	    !dec(IAU2_WIN_END, IAU2_WR_NONE, 0, 0)) {
		printf("IAU2 ABI FAIL: window decode\n");
		return 1;
	}
	printf("IAU2 ABI OK: desc 32 rec 16 exc 16, reg block %#x +%d x %d cores, window %#llx..%#llx\n",
	       IAU2_REG_BASE, IAU2_REG_STRIDE, IAU2_REG_MAX_CORES, (unsigned long long)IAU2_WIN_SQ,
	       (unsigned long long)IAU2_WIN_END);
	return 0;
}
