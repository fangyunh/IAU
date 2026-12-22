/* IAU2 host encodings (iau2_abi.h's descriptor), shared by the host driver (spdk/lib/nvme/nvme_iau2.c) and its
 * cross-check through the model (tests/realcore/test_iau2_drive.c, run_host_xcheck()): one source, so the test checks
 * the formulas the driver runs. Pure C on spdk/nvme_spec.h. */
#ifndef SPDK_INTERNAL_IAU2_HOST_H
#define SPDK_INTERNAL_IAU2_HOST_H

#include <stdbool.h>
#include <stdint.h>
#include "spdk/nvme_spec.h"
#include "spdk_internal/iau2_abi.h"

#define IAU2_HOST_IO_FLAGS	(SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS | SPDK_NVME_IO_FLAGS_LIMITED_RETRY)

/* descriptor word 0: op, flags (IAU2_F_*), drive, count (>= 1: blocks, deallocate ranges), callback index, list entries
 * (IAU2_F_LIST; 0: none) */
static inline uint64_t
iau2_host_w0(uint32_t op, uint32_t flags, uint32_t drive, uint32_t count, uint32_t idx, uint32_t nent)
{
	return (uint64_t)op | (uint64_t)flags << 8 | (uint64_t)drive << 16 | (uint64_t)(count - 1) << 24 |
	       (uint64_t)idx << 40 | (uint64_t)(nent != 0 ? nent - 1 : 0) << 48;
}

/* The op whose command the IAU builds (vfio_user_iau2_core.c iau2_build()) exactly as stock SPDK's command c, with its
 * starting block, count and flags; else IAU2_OP_PASSTHRU (FN-5: also any command for another namespace than nsid, the
 * drive's, or for a drive serving none, nsid 0). len = the payload, bs = the drive's block size. */
static inline uint32_t
iau2_host_op(const struct spdk_nvme_cmd *c, uint32_t len, uint32_t nsid, uint32_t bs, uint64_t *lba, uint32_t *cnt,
	     uint32_t *fl)
{
	bool plain = (c->cdw12 & ~(0xFFFFu | IAU2_HOST_IO_FLAGS)) == 0 && (c->cdw13 | c->cdw14 | c->cdw15) == 0;
	bool data = len == (uint64_t)((c->cdw12 & 0xFFFF) + 1) * bs;
	uint32_t op = IAU2_OP_PASSTHRU;

	*lba = 0;
	*cnt = 1;
	*fl = 0;
	if (nsid == 0 || c->nsid != nsid) {
		return op;
	}
	switch (c->opc) {
	case SPDK_NVME_OPC_READ:
		op = plain && data ? IAU2_OP_READ : op;
		break;
	case SPDK_NVME_OPC_WRITE:
		op = plain && data ? IAU2_OP_WRITE : op;
		break;
	case SPDK_NVME_OPC_COMPARE:
		op = plain && data ? IAU2_OP_COMPARE : op;
		break;
	case SPDK_NVME_OPC_WRITE_ZEROES:
		op = plain && len == 0 ? IAU2_OP_WRITE_ZEROES : op;
		break;
	case SPDK_NVME_OPC_VERIFY:
		op = plain && len == 0 ? IAU2_OP_VERIFY : op;
		break;
	case SPDK_NVME_OPC_FLUSH:
		return (c->cdw10 | c->cdw11 | c->cdw12 | c->cdw13 | c->cdw14 | c->cdw15 | len) == 0 ? IAU2_OP_FLUSH : op;
	case SPDK_NVME_OPC_DATASET_MANAGEMENT:	/* D-036 */
		if (c->cdw10 <= 0xFF && c->cdw11 <= 7 && (c->cdw12 | c->cdw13 | c->cdw14 | c->cdw15) == 0 &&
		    len == 16 * (c->cdw10 + 1)) {
			*lba = c->cdw11;
			*cnt = c->cdw10 + 1;
			return IAU2_OP_DSM;
		}
		break;
	default:
		break;
	}
	if (op != IAU2_OP_PASSTHRU) {
		*lba = (uint64_t)c->cdw11 << 32 | c->cdw10;
		*cnt = (c->cdw12 & 0xFFFF) + 1;
		*fl = c->cdw12 >> 30;	/* FUA, LIMITED_RETRY */
	}
	return op;
}

/* a pass-through's data pointer (the IAU replaces only the command id): PRP up to two 4 KiB pages, else one SGL Data
 * Block on a drive with SGL support; false: neither */
static inline bool
iau2_host_pt_dptr(struct spdk_nvme_cmd *c, uint64_t b, uint32_t len, bool sgl)
{
	uint64_t first = b >> 12, last = (b + len - 1) >> 12;

	if (last - first <= 1) {
		c->psdt = SPDK_NVME_PSDT_PRP;
		c->dptr.prp.prp1 = b;
		c->dptr.prp.prp2 = last != first ? last << 12 : 0;
		return true;
	}
	if (!sgl) {
		return false;
	}
	c->psdt = SPDK_NVME_PSDT_SGL_MPTR_CONTIG;
	c->dptr.sgl1 = (struct spdk_nvme_sgl_descriptor) { .address = b, .unkeyed.length = len,
		.unkeyed.type = SPDK_NVME_SGL_TYPE_DATA_BLOCK
	};
	return true;
}

#endif
