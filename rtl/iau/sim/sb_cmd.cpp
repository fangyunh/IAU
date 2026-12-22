// sb_cmd.cpp: encode_cmd() and bad_cause() (see sb.h).
#include <cstring>

#include "coremem.h"
#include "sb.h"

namespace iau2 {

// ---------------------------------------------------------------- the expected command
// From the NVMe base specification (command dwords, PRP and SGL rules) and the NVM Command Set specification 1.0, with
// D-036 for lists, deallocate and pass-through; never from the RTL or the C model. Field positions from the layout,
// which check_layout.c ties to SPDK's struct spdk_nvme_cmd.
// NVM opcodes by IAU2 op (NVM Command Set 1.0 figure 18): read 02h, write 01h, flush 00h, write zeroes 08h,
// compare 05h, verify 0Ch, dataset management 09h.
static const uint8_t NVM_OPC[RTL_OP_DSM + 1] = {0, 0x02, 0x01, 0x00, 0x08, 0x05, 0x0C, 0x09};
// cdw12 of read, write, compare, write zeroes and verify: NLB bits 15:0 (0-based), FUA bit 30, LR bit 31.
static const unsigned CDW12_FUA = 30, CDW12_LR = 31;
// dataset management: NR is 8 bits (at most 256 ranges, D-037)
static const uint32_t DSM_MAX = 256;
static const uint64_t PAGE = 1ull << RTL_WIN_PAGE_LOG2;
static const uint64_t MAX_XFER = PAGE * (PAGE >> RTL_WIN_LENT_LOG2);  // one page-list page: 512 x 4 KiB (D-037)

static void data_ptr(uint8_t *c, uint64_t buf, uint64_t len, uint16_t cid)  // PRP rule (NVMe base, PRP lists)
{
	uint64_t pages = ((buf & (PAGE - 1)) + len + PAGE - 1) / PAGE;
	pb(c, FLD(NVC_PSDT), RTL_PSDT_PRP);
	pb(c, FLD(NVC_PRP1), buf);
	pb(c, FLD(NVC_PRP2), pages <= 1 ? 0 : pages == 2 ? (buf | (PAGE - 1)) + 1 : RTL_WIN_LIST + (uint64_t)cid * PAGE);
}

bool encode_cmd(const Desc &d, const DriveCfg &dc, uint16_t cid, const uint8_t *pt, uint8_t out[64])
{
	const uint8_t *x = d.data();
	uint32_t op = (uint32_t)gb(x, FLD(DESC_OP)), flags = (uint32_t)gb(x, FLD(DESC_FLAGS));
	uint32_t count = (uint32_t)gb(x, FLD(DESC_COUNT)), nent = (uint32_t)gb(x, FLD(DESC_NENT));
	uint64_t lba = gb(x, FLD(DESC_LBA)), buf = gb(x, FLD(DESC_BUF));
	memset(out, 0, 64);
	if (op == RTL_OP_PASSTHRU) {  // D-036: the host's 64 bytes, only the command id replaced
		if (pt == nullptr) {
			return false;
		}
		memcpy(out, pt, 64);
		pb(out, FLD(NVC_CID), cid);
		return true;
	}
	if (op < RTL_OP_READ || op > RTL_OP_DSM) {
		return false;
	}
	pb(out, FLD(NVC_OPC), NVM_OPC[op]);
	pb(out, FLD(NVC_CID), cid);
	pb(out, FLD(NVC_NSID), dc.nsid);
	if (op == RTL_OP_FLUSH) {
		return true;
	}
	if (op == RTL_OP_DSM) {  // D-036: cdw10 = ranges - 1, cdw11 = attributes, data pointer over 16 bytes per range
		pb(out, FLD(NVC_CDW10), count);
		pb(out, FLD(NVC_CDW11), lba & 7);
		data_ptr(out, buf, 16ull * (count + 1), cid);
		return true;
	}
	pb(out, FLD(NVC_CDW10), (uint32_t)lba);
	pb(out, FLD(NVC_CDW11), lba >> 32);
	pb(out, FLD(NVC_CDW12), count | (uint64_t)((flags & RTL_F_FUA) != 0) << CDW12_FUA |
					(uint64_t)((flags & RTL_F_LIMITED_RETRY) != 0) << CDW12_LR);
	if (op == RTL_OP_WRITE_ZEROES || op == RTL_OP_VERIFY) {  // no data pointer
		return true;
	}
	if (flags & RTL_F_LIST) {  // D-036: SGL1 = one Last Segment descriptor at buf, 16 bytes per list entry
		pb(out, FLD(NVC_PSDT), RTL_PSDT_SGL_MPTR_CONTIG);
		pb(out, FLD(NVC_PRP1), buf);
		pb(out, FLD(NVC_SGL_LEN), 16ull * (nent + 1));
		pb(out, FLD(NVC_SGL_TYPE), RTL_SGLT_LAST_SEGMENT);
		return true;
	}
	data_ptr(out, buf, (uint64_t)(count + 1) << dc.lba_shift, cid);
	return true;
}

// Intake's bad-descriptor checks in precedence order (D-035, D-037; design.md B-023..B-027).
uint16_t bad_cause(const Desc &d, const std::vector<DriveCfg> &dr, const CoreMem *mem)
{
	const uint8_t *x = d.data();
	uint32_t op = (uint32_t)gb(x, FLD(DESC_OP)), drive = (uint32_t)gb(x, FLD(DESC_DRIVE));
	uint32_t n = (uint32_t)gb(x, FLD(DESC_COUNT)) + 1, flags = (uint32_t)gb(x, FLD(DESC_FLAGS));
	uint64_t buf = gb(x, FLD(DESC_BUF));
	if (op > RTL_OP_PASSTHRU && (op < RTL_OP_RETRY || op > RTL_OP_SHUTDOWN)) {
		return RTL_STATUS_INVALID_OPCODE;
	}
	if (op == RTL_OP_NONE || op >= RTL_OP_RETRY) {
		return 0;
	}
	if (drive >= dr.size() || !dr[drive].attached) {
		return RTL_STATUS_INVALID_NAMESPACE_OR_FORMAT;
	}
	const DriveCfg &dc = dr[drive];
	if ((op == RTL_OP_READ || op == RTL_OP_WRITE || op == RTL_OP_COMPARE) &&
	    (n > dc.max_blocks || (!(flags & RTL_F_LIST) && ((uint64_t)n << dc.lba_shift) > MAX_XFER))) {
		return RTL_STATUS_INVALID_FIELD;
	}
	if (op == RTL_OP_DSM && n > DSM_MAX) {
		return RTL_STATUS_INVALID_FIELD;
	}
	if (op == RTL_OP_PASSTHRU &&
	    ((buf & 7) || (mem && (mem->err_lines.count(buf >> 6) || mem->err_lines.count((buf + 63) >> 6))))) {
		return RTL_STATUS_INVALID_FIELD;
	}
	return 0;
}

}  // namespace iau2
