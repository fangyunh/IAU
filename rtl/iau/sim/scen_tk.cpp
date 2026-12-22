// scen_tk.cpp: the toolkit's non-inline parts (scen_tk.h) and the start-up check of the NVMe literals.
#include "scen_tk.h"

#include "verilated.h"

namespace iau2 {

// Start-up check (static constructor, so every tile_tb run incl. --list): a literal that disagrees with the layout fails the run.
struct LiteralCheck {
	LiteralCheck()
	{
		bool bad = false;
		auto eq = [&](const char *n, uint32_t lit, const char *ln, uint32_t lay) {
			if (lit != lay) {
				for (FILE *f : {stdout, stderr}) fprintf(f, "SCEN FAIL literal %s = 0x%x (NVMe spec) != layout %s = 0x%x\n", n, lit, ln, lay);
				bad = true;
			}
		};
		eq("NVME_ST_INVALID_OPCODE", NVME_ST_INVALID_OPCODE, "RTL_STATUS_INVALID_OPCODE", RTL_STATUS_INVALID_OPCODE);
		eq("NVME_ST_INVALID_FIELD", NVME_ST_INVALID_FIELD, "RTL_STATUS_INVALID_FIELD", RTL_STATUS_INVALID_FIELD);
		eq("NVME_ST_INVALID_NS_FORMAT", NVME_ST_INVALID_NS_FORMAT, "RTL_STATUS_INVALID_NAMESPACE_OR_FORMAT", RTL_STATUS_INVALID_NAMESPACE_OR_FORMAT);
		eq("NVME_ST_NS_NOT_READY", NVME_ST_NS_NOT_READY, "RTL_STATUS_NAMESPACE_NOT_READY", RTL_STATUS_NAMESPACE_NOT_READY);
		eq("NVME_SGLT_DATA_BLOCK", NVME_SGLT_DATA_BLOCK, "RTL_SGLT_DATA_BLOCK", RTL_SGLT_DATA_BLOCK);
		eq("NVME_SGLT_LAST_SEGMENT", NVME_SGLT_LAST_SEGMENT, "RTL_SGLT_LAST_SEGMENT", RTL_SGLT_LAST_SEGMENT);
		if (bad) {
			exit(1);
		}
	}
} literal_check;

Exp mkexp(const F &f, uint32_t drive, bool list2)
{
	Exp x;
	pb(x.b, FLD(NVC_OPC), f.opc);
	pb(x.b, FLD(NVC_PSDT), f.psdt);
	pb(x.b, FLD(NVC_NSID), f.nsid);
	pb(x.b, FLD(NVC_PRP1), f.prp1);
	if (f.psdt == RTL_PSDT_PRP) {
		pb(x.b, FLD(NVC_PRP2), f.prp2);
	} else {
		pb(x.b, FLD(NVC_SGL_LEN), f.sgl_len);
		pb(x.b, FLD(NVC_SGL_TYPE), f.sgl_type);
	}
	pb(x.b, FLD(NVC_CDW10), f.cdw10);
	pb(x.b, FLD(NVC_CDW11), f.cdw11);
	pb(x.b, FLD(NVC_CDW12), f.cdw12);
	x.drive = drive;
	x.list2 = list2;
	return x;
}

// NVMe base 4.1.1 (PRP): the pages a transfer touches decide PRP2: none, the next page, or a page list.
uint64_t pages_of(uint64_t buf, uint64_t len) { return ((buf & (PAGE - 1)) + len + PAGE - 1) / PAGE; }
F rw_exp(uint32_t opc, uint32_t drive, uint64_t lba, uint32_t blocks, uint32_t flags, uint64_t buf, bool &list)
{
	F f;
	uint64_t pg = pages_of(buf, (uint64_t)blocks << 9);
	f.opc = opc;
	f.nsid = drive + 1;
	f.cdw10 = lba & 0xFFFFFFFFull;
	f.cdw11 = lba >> 32;
	f.cdw12 = (blocks - 1) | (uint64_t)((flags & RTL_F_FUA) != 0) << 30 | (uint64_t)((flags & RTL_F_LIMITED_RETRY) != 0) << 31;
	f.prp1 = buf;
	list = pg > 2;
	f.prp2 = pg == 2 ? (buf | (PAGE - 1)) + 1 : 0;
	return f;
}

uint64_t rdreg(Env &e, uint32_t addr)
{
	bool got = false;
	uint64_t v = ~0ull;
	e.bus.read(addr, [&](uint64_t x) {
		v = x;
		got = true;
	});
	e.run_until([&] { return got; }, e.cfg.max_cycles);
	return v;
}

void settle(Env &e, uint64_t n)
{
	for (uint64_t i = 0; i < n && !Verilated::gotFinish(); i++) {  // an SVA $stop ends every wait: the scenario then reports SCEN FAIL
		e.step();
	}
}

}  // namespace iau2
