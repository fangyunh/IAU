/* Host half of test_iau_qcfg.c: the host header's QCFG pack in its own translation unit (the host and
 * the target header both define the IAU_* page macros, so one file cannot include both). */
#include "spdk/stdinc.h"
#include "nvme_internal.h"
#include "nvme_pcie_internal.h"

uint64_t host_qcfg_pack(uint16_t credits, uint32_t nsid);
uint64_t host_qcfg_field(int k);

uint64_t
host_qcfg_pack(uint16_t credits, uint32_t nsid)
{
	return nvme_pcie_iau_qcfg_pack(credits, nsid);
}

/* The host's QCFG macros as values, in the order test_iau_qcfg.c compares them. */
uint64_t
host_qcfg_field(int k)
{
	static const uint64_t v[] = { IAU_QCFG_OFFSET, IAU_QCFG_VALID, IAU_QCFG_RSVD_MASK, IAU_QCFG_CREDITS_SHIFT,
				      IAU_QCFG_CREDITS_MASK, IAU_QCFG_NSID_SHIFT, IAU_QCFG_NSID_MASK
				    };

	return (k >= 0 && k < (int)(sizeof(v) / sizeof(v[0]))) ? v[k] : UINT64_MAX;
}
