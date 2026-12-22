// test_models.cpp: self-tests of the tile testbench models and the scoreboard, without the RTL (plan Task 17 part a).
// sim/build.sh builds it with test_models_{ssd,core,sb,sbfix,sbshare}.cpp and the models; pass line: MODELS PASS checks=<n>.
// Groups: here the encoder and core memory; the SSD, core driver, scoreboard and scoreboard-fix groups in their files.
#include "test_models.h"

int checks, fails;

// ---------------------------------------------------------------- encoder (S3's expected command)
// Native SPDK's commands, copied from tests/realcore/test_iau2_core.c:128-150: nsid 5, lba 0x123456789a, 512 B blocks;
// cid and the data pointer zero.
static const uint32_t golden[7][16] = {
	{0x00000002, 0x00000005, 0, 0, 0, 0, 0, 0, 0, 0, 0x3456789a, 0x00000012, 0xc0000007, 0, 0, 0},
	{0x00000001, 0x00000005, 0, 0, 0, 0, 0, 0, 0, 0, 0x3456789a, 0x00000012, 0x400000ff, 0, 0, 0},
	{0x00000005, 0x00000005, 0, 0, 0, 0, 0, 0, 0, 0, 0x3456789a, 0x00000012, 0x80000000, 0, 0, 0},
	{0x00000008, 0x00000005, 0, 0, 0, 0, 0, 0, 0, 0, 0x3456789a, 0x00000012, 0xc000ffff, 0, 0, 0},
	{0x0000000c, 0x00000005, 0, 0, 0, 0, 0, 0, 0, 0, 0x3456789a, 0x00000012, 0x0000012b, 0, 0, 0},
	{0x00000000, 0x00000005, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
	{0x00000009, 0x00000005, 0, 0, 0, 0, 0, 0, 0, 0, 0x00000002, 0x00000005, 0, 0, 0, 0},
};

void t_encode()
{
	DriveCfg dc;
	dc.nsid = 5;
	dc.lba_shift = 9;
	const uint64_t lba = 0x123456789aull;
	const Desc ds[7] = {
		mk_desc(RTL_OP_READ, RTL_F_FUA | RTL_F_LIMITED_RETRY, 0, 7, 0, 0, lba, 0x10000, 1),
		mk_desc(RTL_OP_WRITE, RTL_F_FUA, 0, 255, 0, 0, lba, 0x10000, 1),
		mk_desc(RTL_OP_COMPARE, RTL_F_LIMITED_RETRY, 0, 0, 0, 0, lba, 0x10000, 1),
		mk_desc(RTL_OP_WRITE_ZEROES, RTL_F_FUA | RTL_F_LIMITED_RETRY, 0, 65535, 0, 0, lba, 0, 1),
		mk_desc(RTL_OP_VERIFY, 0, 0, 299, 0, 0, lba, 0, 1),
		mk_desc(RTL_OP_FLUSH, 0, 0, 0, 0, 0, 0, 0, 1),
		mk_desc(RTL_OP_DSM, 0, 0, 2, 0, 0, 1 | 4 /* integral read, deallocate */, 0x10000, 1),
	};
	uint8_t c[64];
	for (int i = 0; i < 7; i++) {
		CHECK(encode_cmd(ds[i], dc, 0x1234, nullptr, c));
		CHECK(gb(c, FLD(NVC_CID)) == 0x1234);
		pb(c, FLD(NVC_CID), 0);
		memset(c + RTL_NVC_OFF_PRP1, 0, 16);
		CHECK(memcmp(c, golden[i], 64) == 0);
	}
	// data pointers: one page, two pages, more (the slot's page list in the IAU window, D-028)
	CHECK(encode_cmd(mk_desc(RTL_OP_READ, 0, 0, 7, 0, 0, 0, 0x10000, 1), dc, 7, nullptr, c));
	CHECK(gb(c, FLD(NVC_PRP1)) == 0x10000 && gb(c, FLD(NVC_PRP2)) == 0 && gb(c, FLD(NVC_PSDT)) == 0);
	CHECK(encode_cmd(mk_desc(RTL_OP_WRITE, 0, 0, 7, 0, 0, 0, 0x10200, 1), dc, 7, nullptr, c));
	CHECK(gb(c, FLD(NVC_PRP2)) == 0x11000);
	CHECK(encode_cmd(mk_desc(RTL_OP_READ, 0, 0, 15, 0, 0, 0, 0x10200, 1), dc, 7, nullptr, c));
	CHECK(gb(c, FLD(NVC_PRP2)) == IAU2_LIST_ADDR(7));
	// LIST (D-036): SGL Last Segment at buf, 16 bytes per entry, psdt = SGL
	CHECK(encode_cmd(mk_desc(RTL_OP_READ, RTL_F_LIST, 0, 7, 0, 2, 0, 0x5000, 1), dc, 7, nullptr, c));
	CHECK(gb(c, FLD(NVC_PSDT)) == 1 && gb(c, FLD(NVC_PRP1)) == 0x5000 && gb(c, FLD(NVC_SGL_LEN)) == 48 && c[39] == 0x30);
	// DSM: 16 bytes per range from buf (256 ranges from 0x10010 cross a page)
	CHECK(encode_cmd(mk_desc(RTL_OP_DSM, 0, 0, 255, 0, 0, 4, 0x10010, 1), dc, 7, nullptr, c));
	CHECK(gb(c, FLD(NVC_CDW10)) == 255 && gb(c, FLD(NVC_CDW11)) == 4 && gb(c, FLD(NVC_PRP2)) == 0x11000);
	// pass-through: the 64 bytes with the cid replaced
	uint8_t pt[64];
	for (int i = 0; i < 64; i++) {
		pt[i] = (uint8_t)(0xA0 + i);
	}
	CHECK(encode_cmd(mk_desc(RTL_OP_PASSTHRU, 0, 0, 0, 0, 0, 0, 0x5000, 1), dc, 0x55, pt, c));
	CHECK(gb(c, FLD(NVC_CID)) == 0x55 && c[0] == 0xA0 && c[4] == 0xA4 && c[63] == 0xA0 + 63);
	CHECK(!encode_cmd(mk_desc(9, 0, 0, 0, 0, 0, 0, 0, 1), dc, 1, nullptr, c));
	CHECK(!encode_cmd(mk_desc(RTL_OP_ABORT, 0, 0, 0, 0, 0, 0, 0, 1), dc, 1, nullptr, c));
}

// ---------------------------------------------------------------- core memory: latency, reorder, errors, masks
void t_coremem()
{
	CoreMem m(7);
	m.cfg.lat_lo = 10;
	m.cfg.lat_hi = 50;
	Ports p;
	for (uint64_t l = 0; l < 8; l++) {
		Line x;
		for (int k = 0; k < 64; k++) {
			x[k] = (uint8_t)(l * 64 + k);
		}
		m.write_be(0x1000 + l, x, ~0ull);
	}
	m.err_lines.insert(0x1003);
	std::map<int, uint64_t> issued, got;
	std::vector<int> order;
	int next = 0;
	for (uint64_t t = 0; t < 200; t++) {
		p.mr_valid = next < 8;  // the tile side: one request at a time, held until taken
		p.mr_line = 0x1000 + next;
		p.mr_tag = (uint8_t)next;
		if (p.mr_valid && p.mr_ready) {
			issued[next++] = t;
		}
		if (p.mrr_valid) {
			CHECK(!got.count(p.mrr_tag));
			got[p.mrr_tag] = t;
			order.push_back(p.mrr_tag);
			CHECK(p.mrr_err == (p.mrr_tag == 3));
			CHECK(p.mrr_data[5] == (p.mrr_tag == 3 ? 0 : (uint8_t)(p.mrr_tag * 64 + 5)));
		}
		m.tick(p, t);
	}
	CHECK(got.size() == 8 && m.outstanding() == 0);
	bool in_order = true;
	for (int i = 0; i < 8 && i < (int)order.size(); i++) {
		in_order &= order[i] == i;
		uint64_t lat = got[order[i]] - issued[order[i]];
		CHECK(lat >= 10 && lat <= 50 + 8);
	}
	CHECK(!in_order);  // random latencies reorder the tags (fixed seed)
	// masked writes through the port: write A leaves bytes 8-15, write B sets only them
	Line a, b2;
	a.fill(0x11);
	b2.fill(0x22);
	p.mr_valid = false;
	p.mw_valid = true;
	p.mw_line = 0x2000;
	p.mw_data = a;
	p.mw_be = BE_A;
	p.mw_ready = true;
	m.tick(p, 300);
	p.mw_data = b2;
	p.mw_be = BE_B;
	p.mw_ready = true;
	m.tick(p, 301);
	Line r = m.line(0x2000);
	CHECK(r[0] == 0x11 && r[7] == 0x11 && r[8] == 0x22 && r[15] == 0x22 && r[16] == 0x11 && m.n_writes == 2);
	// back-pressure
	p.mw_valid = false;
	m.cfg.mr_bp_pct = 50;
	int low = 0;
	for (uint64_t t = 400; t < 1400; t++) {
		m.tick(p, t);
		low += !p.mr_ready;
	}
	CHECK(low > 300 && low < 700);
}

int main()
{
	const struct {
		const char *name;
		void (*fn)();
	} groups[] = {{"encoder", t_encode},       {"coremem", t_coremem},     {"ssd", t_ssd},
		      {"ssd_lives", t_ssd_lives},  {"core_pad_busy", t_core_pad_busy}, {"core_policy", t_core_policy},
		      {"core_lap", t_core_lap},    {"sb_S0-S8", t_sb},         {"sb_cp6", t_sb_cp6},
		      {"sb_s2", t_sb_s2},          {"sb_detach", t_sb_detach}, {"sb_orphan_erase", t_sb_orphan_erase},
		      {"sb_narrow", t_sb_narrow}, {"sb_quality", t_sb_quality},
		      {"sb_share", t_sb_share},   {"sb_late", t_sb_late},     {"sb_reset", t_sb_reset},
		      {"flood_shape", t_flood_shape}};
	for (const auto &g : groups) {
		int c0 = checks, f0 = fails;
		g.fn();
		printf("  %-14s checks=%d fails=%d\n", g.name, checks - c0, fails - f0);
	}
	printf("MODELS %s checks=%d fails=%d\n", fails ? "FAIL" : "PASS", checks, fails);
	return fails != 0;
}