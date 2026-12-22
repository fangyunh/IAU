/* capture_cases.c: testbed streams on the C model for test_replay.py's Capture tests (rtl/iau/replay/capture.c, Task 22b).
 * Built with capture.c, the model core and capture.c's -Wl,--wrap= list; capture_cases <scenario> runs one stream on one
 * model instance (CAPTURE_PICK "1:<name>[:<max IOs>]"); exit 0 unless the stream itself went wrong (a CHK line on stderr). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "vfio_user_iau2_core.h"

static struct iau2 A;
static uint8_t H[64 * 4096] __attribute__((aligned(4096)));	/* host memory host_ptr answers from */
static uint32_t rdn[128];					/* commands the test drive read, per queue */
static int last_push;
static const char *scn;
#define HA(o) ((uint64_t)(uintptr_t)(H + (o)))
#define CHK(c) do { if (!(c)) { fprintf(stderr, "capture_cases %s: line %d: %s\n", scn, __LINE__, #c); return 1; } } while (0)
#define ST_XFER SPDK_NVME_SC_DATA_TRANSFER_ERROR

static void *hp(void *ctx, unsigned core, uint64_t addr, size_t len)
{
	(void)ctx;
	(void)core;
	return addr >= HA(0) && addr + len <= HA(sizeof(H)) ? (void *)(uintptr_t)addr : NULL;
}

static int up_cfg(uint32_t slots, unsigned cores, uint32_t guar, unsigned drives, unsigned queues, uint64_t tick)
{
	struct iau2_cfg cfg = { .slots = slots, .cores = cores, .guarantee = guar, .drives = drives, .queues_per_drive = 2,
				.positions = 512, .tick_ns = tick, .host_ptr = hp };
	struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 256, .queues = queues };
	unsigned d;

	if (iau2_init(&A, &cfg)) {
		return 1;
	}
	for (d = 0; d < drives; d++) {
		if (iau2_drive_attach(&A, d, &dc)) {
			return 1;
		}
	}
	return 0;
}
static int up(unsigned queues, uint64_t tick) { return up_cfg(64, 1, 64, 1, queues, tick); }

static uint64_t W(unsigned op, unsigned flags, unsigned blocks, unsigned nent)
{
	return op | (uint64_t)flags << 8 | (uint64_t)(blocks - 1) << 24 | (uint64_t)nent << 48;
}

/* admit as the glue does: a rejection goes to the mailbox at once (last_push its result) */
static enum iau2_admit_res adm(uint64_t w0, uint64_t lba, uint64_t buf, uint64_t cb)
{
	struct iau2_desc d = { .w0 = w0, .lba = lba, .buf = buf, .cb_arg = cb };
	struct iau2_rec out[2];
	enum iau2_admit_res r = iau2_admit(&A, 0, &d, out);

	if (r == IAU2_A_BUSY || r == IAU2_A_BAD) {
		last_push = iau2_reject_push(&A, 0, out);
	}
	return r;
}

/* the queue the last ADMITTED went to: the one whose appended count moved */
static int which(const uint32_t *before, unsigned nq)
{
	unsigned q;

	for (q = 0; q < nq; q++) {
		if (A.submit.appended[q] != before[q]) {
			return (int)q;
		}
	}
	return -1;
}

/* announce every queue; the drive reads up to n (0: all) announced commands of queue q from its read position */
static unsigned rd(unsigned q, unsigned n, uint16_t *cid)
{
	static struct spdk_nvme_cmd c[512];
	unsigned i, nq = A.cfg.drives * A.cfg.queues_per_drive, have;

	for (i = 0; i < nq; i++) {
		iau2_announce(&A, i);
	}
	have = A.submit.announced[q] - rdn[q];
	n = !n || n > have ? have : n;
	n = n > 512 - rdn[q] % 512 ? 512 - rdn[q] % 512 : n;
	if (!n || iau2_drive_read_sq(&A, q, rdn[q] % 512, n, c) != (int)n) {
		return 0;
	}
	for (i = 0; i < n; i++) {
		cid[i] = c[i].cid;
	}
	rdn[q] += n;
	return n;
}

static void drain(void)
{
	uint8_t line[64];

	while (iau2_control_poll(&A, 1, 64)) {
	}
	while (iau2_line_ready(&A, 0, 1, line) >= 0) {
	}
}

static void cpl(unsigned q, uint16_t cid, unsigned sc, uint32_t cdw0)
{
	struct spdk_nvme_cpl c = { .cdw0 = cdw0, .cid = cid, .sqid = (uint16_t)(q % 2 + 1), .sqhd = (uint16_t)(rdn[q] % 512) };

	c.status.sc = sc & 0xFF;
	iau2_drive_write_cpl(&A, q, &c);
	iau2_finish_poll(&A, q, 1);
	if (iau2_cq_doorbell(&A, q) >= 0) {
		iau2_cq_doorbell_done(&A, q);
	}
}

/* the drive reads and completes (status 0) every announced command, queue by queue */
static void serve_all(void)
{
	static uint16_t cid[512];
	unsigned q, i, n, nq = A.cfg.drives * A.cfg.queues_per_drive;

	for (q = 0; q < nq; q++) {
		while ((n = rd(q, 0, cid)) > 0) {
			for (i = 0; i < n; i++) {
				cpl(q, cid[i], 0, cid[i]);
			}
		}
	}
	drain();
}

/* a pass-through command (vendor opcode 0xC1, nsid 1) with a tag in cdw10 at host offset o */
static void ptcmd(size_t o, uint32_t tag)
{
	struct spdk_nvme_cmd c = { .opc = 0xC1, .nsid = 1, .cdw10 = tag };

	memcpy(H + o, &c, sizeof(c));
}

/* an SGL list of 3 Data Blocks at host offset o covering bytes (minus short) */
static void sgl(size_t o, uint32_t bytes, uint32_t short_)
{
	struct spdk_nvme_sgl_descriptor s[3] = { 0 };
	uint32_t len[3] = { bytes / 4, bytes / 2, bytes - bytes / 4 - bytes / 2 - short_ };
	unsigned i;

	for (i = 0; i < 3; i++) {
		s[i].address = 0x20000000ull + i * 0x100000;
		s[i].unkeyed.length = len[i];
		s[i].unkeyed.type = SPDK_NVME_SGL_TYPE_DATA_BLOCK;
	}
	memcpy(H + o, s, sizeof(s));
}

/* IOs A, B (cb_arg a0, b0) on queues 0, 1; the drive reads and completes B; C (c0) then goes to queue 0 in the testbed (its
 * room cache still shows both queues at 510) but to queue 1 in the replayers (live room: queue 1 has 511); the drive reads
 * A and C from queue 0, C fails, the host gives C up by its slot */
static int sc_conv(void)
{
	struct iau2_rec out[2];
	struct spdk_nvme_cmd b, ac[2];
	unsigned i;

	CHK(up(2, 0) == 0);
	for (i = 0; i < 3; i++) {
		struct iau2_desc d = { .w0 = W(IAU2_OP_READ, 0, 8, 0), .lba = i, .buf = 0x100000 + i * 4096, .cb_arg = 0xa0 + 16 * i };

		CHK(iau2_admit(&A, 0, &d, out) == IAU2_A_ADMITTED && iau2_announce(&A, i % 2) >= 0);
		if (i == 1) {	/* B */
			struct spdk_nvme_cpl c = { .cdw0 = 0x55, .sqhd = 1, .sqid = 2 };

			CHK(iau2_drive_read_sq(&A, 1, 0, 1, &b) == 1);
			c.cid = b.cid;
			iau2_drive_write_cpl(&A, 1, &c);
			iau2_finish_poll(&A, 1, 1);
		}
	}
	CHK(iau2_drive_read_sq(&A, 0, 0, 2, ac) == 2);	/* A, C: testbed queue 0 */
	for (i = 2; i-- > 0;) {
		struct spdk_nvme_cpl c = { .cdw0 = 0x66 + i, .sqhd = 2, .sqid = 1, .cid = ac[i].cid };

		c.status.sc = i ? ST_XFER : 0;
		iau2_drive_write_cpl(&A, 0, &c);
	}
	iau2_finish_poll(&A, 0, 2);
	CHK(adm(IAU2_OP_GIVEUP | (uint64_t)ST_XFER << 25, ac[1].cid, 0, 0) == IAU2_A_CONTROL);
	drain();
	return 0;
}

/* RETRY: A fails, the host sends it again; the re-append is read and completed */
static int sc_retry(void)
{
	uint16_t cid[4];
	unsigned q;

	CHK(up(2, 0) == 0);
	CHK(adm(W(IAU2_OP_READ, 0, 8, 0), 0, 0x100000, 0xa0) == IAU2_A_ADMITTED);
	CHK(rd(0, 0, cid) == 1);
	cpl(0, cid[0], ST_XFER, 0x11);
	drain();
	CHK(adm(IAU2_OP_RETRY, cid[0], 0, 0) == IAU2_A_CONTROL);
	drain();
	for (q = 0; q < 2 && rd(q, 0, cid) == 0; q++) {
	}
	CHK(q < 2);
	cpl(q, cid[0], 0, 0x22);
	drain();
	return 0;
}

/* FLUSH, DSM, PASSTHRU each behind a READ on the other queue: the testbed drive reads the alike one first */
static int sc_alike(void)
{
	static const unsigned ops[3] = { IAU2_OP_FLUSH, IAU2_OP_DSM, IAU2_OP_PASSTHRU };
	uint16_t cid[4];
	uint32_t b[2];
	unsigned r, i, n;
	int qr, qx;

	CHK(up(2, 0) == 0);
	ptcmd(0x1000, 7);
	memset(H + 0x2000, 0, 16);
	for (r = 0; r < 3; r++) {
		memcpy(b, A.submit.appended, sizeof(b));
		CHK(adm(W(IAU2_OP_READ, 0, 8, 0), r, 0x100000, 0x10 + r) == IAU2_A_ADMITTED);
		qr = which(b, 2);
		memcpy(b, A.submit.appended, sizeof(b));
		CHK(adm(W(ops[r], 0, 1, 0), 0, ops[r] == IAU2_OP_FLUSH ? 0 : HA(ops[r] == IAU2_OP_DSM ? 0x2000 : 0x1000), 0x20 + r) ==
		    IAU2_A_ADMITTED);
		qx = which(b, 2);
		CHK(qr >= 0 && qx >= 0 && qr != qx);
		CHK((n = rd((unsigned)qx, 0, cid)) == 1);	/* the alike one first */
		cpl((unsigned)qx, cid[0], 0, 0x30 + r);
		CHK((n = rd((unsigned)qr, 0, cid)) == 1);
		for (i = 0; i < n; i++) {
			cpl((unsigned)qr, cid[i], 0, 0x40 + r);
		}
		drain();
	}
	return 0;
}

/* MEM for a pass-through command and two SGL lists, one 512 bytes short (the testbed's wrong list) */
static int sc_sgl(void)
{
	CHK(up(2, 0) == 0);
	ptcmd(0x1000, 9);
	sgl(0x3000, 4 * 512, 0);
	sgl(0x3040, 4 * 512, 512);
	CHK(adm(W(IAU2_OP_PASSTHRU, 0, 1, 0), 0, HA(0x1000), 0x30) == IAU2_A_ADMITTED);
	CHK(adm(W(IAU2_OP_WRITE, IAU2_F_LIST, 4, 2), 0, HA(0x3000), 0x31) == IAU2_A_ADMITTED);
	CHK(adm(W(IAU2_OP_WRITE, IAU2_F_LIST, 4, 2), 8, HA(0x3040), 0x32) == IAU2_A_ADMITTED);
	serve_all();
	return 0;
}

/* an SGL list host_ptr cannot give (outside host memory), or one of more entries than the capture copies: INVALID */
static int sc_sgl_unread(void)
{
	CHK(up(2, 0) == 0);
	CHK(adm(W(IAU2_OP_WRITE, IAU2_F_LIST, 4, 2), 0, 0x7000000000ull, 0x33) == IAU2_A_ADMITTED);
	serve_all();
	return 0;
}
static int sc_sgl_long(void)
{
	CHK(up(2, 0) == 0);
	CHK(adm(W(IAU2_OP_WRITE, IAU2_F_LIST, 4, 39), 0, HA(0x4000), 0x34) == IAU2_A_ADMITTED);
	serve_all();
	return 0;
}

/* one-queue drive: 70 commands read at once (SQRD at most 64) */
static int sc_sqrd64(void)
{
	unsigned i;

	CHK(up_cfg(128, 1, 128, 1, 1, 0) == 0);
	for (i = 0; i < 70; i++) {
		CHK(adm(W(IAU2_OP_READ, 0, 8, 0), i, 0x100000, 0x100 + i) == IAU2_A_ADMITTED);
	}
	serve_all();
	return 0;
}

/* 508 IOs one at a time: the testbed alternates its queues (room cache), the replayers keep queue 0 (live room); then 10 at
 * once, 5 per queue: the testbed's 5 of queue 0 are replay queue 0 positions 508-512, read in one testbed read (SQRD never
 * past the queue end) */
static int sc_sqrdwrap(void)
{
	uint16_t cid[16];
	unsigned i, q, n;

	CHK(up(2, 0) == 0);
	for (i = 0; i < 508; i++) {
		CHK(adm(W(IAU2_OP_READ, 0, 8, 0), i, 0x100000, 0x1000 + i) == IAU2_A_ADMITTED);
		serve_all();
	}
	CHK(A.submit.appended[0] == 254 && A.submit.appended[1] == 254);
	for (i = 0; i < 10; i++) {
		CHK(adm(W(IAU2_OP_READ, 0, 8, 0), i, 0x100000, 0x2000 + i) == IAU2_A_ADMITTED);
	}
	CHK(A.submit.appended[0] == 259 && A.submit.appended[1] == 259);
	for (q = 0; q < 2; q++) {
		CHK((n = rd(q, 0, cid)) == 5);
		for (i = 0; i < n; i++) {
			cpl(q, cid[i], 0, cid[i]);
		}
	}
	drain();
	return 0;
}

/* no slot: BUSY dropped; a full mailbox refuses the 17th (taken again), accepted after the writer drained it */
static int sc_busy(void)
{
	unsigned i;

	CHK(up_cfg(2, 1, 2, 1, 2, 0) == 0);
	CHK(adm(W(IAU2_OP_READ, 0, 8, 0), 0, 0x100000, 0xa) == IAU2_A_ADMITTED);
	CHK(adm(W(IAU2_OP_READ, 0, 8, 0), 1, 0x100000, 0xb) == IAU2_A_ADMITTED);
	for (i = 0; i < IAU2_REJ_N; i++) {
		CHK(adm(W(IAU2_OP_READ, 0, 8, 0), 2, 0x100000, 0xc) == IAU2_A_BUSY && last_push == 0);
	}
	CHK(adm(W(IAU2_OP_READ, 0, 8, 0), 2, 0x100000, 0xc) == IAU2_A_BUSY && last_push != 0);
	drain();
	CHK(adm(W(IAU2_OP_READ, 0, 8, 0), 2, 0x100000, 0xc) == IAU2_A_BUSY && last_push == 0);
	serve_all();
	CHK(adm(W(IAU2_OP_READ, 0, 8, 0), 2, 0x100000, 0xc) == IAU2_A_ADMITTED);
	serve_all();
	return 0;
}

/* G: a BAD meets a full mailbox at its admission, the writer drains it before the push, the push is taken */
static int sc_rej_race(void)
{
	struct iau2_desc d = { .w0 = 0x7F };	/* an op above PASSTHRU: BAD */
	struct iau2_rec out[2];
	unsigned i;

	CHK(up(2, 0) == 0);
	for (i = 0; i < IAU2_REJ_N; i++) {
		d.cb_arg = 0x300 + i;
		CHK(iau2_admit(&A, 0, &d, out) == IAU2_A_BAD && iau2_reject_push(&A, 0, out) == 0);
	}
	d.cb_arg = 0x3FF;
	CHK(iau2_admit(&A, 0, &d, out) == IAU2_A_BAD);	/* the mailbox is full now */
	drain();					/* the writer role (2 or 3 roles) takes it meanwhile */
	CHK(iau2_reject_push(&A, 0, out) == 0);
	drain();
	return 0;
}

/* 5 IOs, the pick keeps the first 3 (CAPTURE_PICK 1:maxios:3) */
static int sc_maxios(void)
{
	unsigned i;

	CHK(up(2, 0) == 0);
	for (i = 0; i < 5; i++) {
		CHK(adm(W(IAU2_OP_READ, 0, 8, 0), i, 0x100000, 0x50 + i) == IAU2_A_ADMITTED);
	}
	serve_all();
	return 0;
}

/* ABORT of an announced IO (nothing cancelled), DETACH with nothing held, an IO after it (REG again) */
static int sc_abort_detach(void)
{
	uint16_t cid[4];

	CHK(up(2, 0) == 0);
	CHK(adm(W(IAU2_OP_READ, 0, 8, 0), 0, 0x100000, 0xa0) == IAU2_A_ADMITTED);
	CHK(rd(1, 0, cid) == 0);	/* announces it */
	CHK(adm(IAU2_OP_ABORT, 0, 0xc1, 0xa0) == IAU2_A_CONTROL);
	drain();
	serve_all();
	CHK(adm(IAU2_OP_DETACH, 0, 0xc2, 0) == IAU2_A_CONTROL);
	drain();
	CHK(adm(W(IAU2_OP_READ, 0, 8, 0), 1, 0x100000, 0xb0) == IAU2_A_ADMITTED);
	serve_all();
	return 0;
}

/* INVALID: an ABORT that cancels its batch's IO; a DETACH while an IO is held */
static int sc_abort_cancel(void)
{
	CHK(up(2, 0) == 0);
	CHK(adm(W(IAU2_OP_READ, 0, 8, 0), 0, 0x100000, 0xa0) == IAU2_A_ADMITTED);
	CHK(adm(IAU2_OP_ABORT, 0, 0xc1, 0xa0) == IAU2_A_CONTROL);
	drain();
	return 0;
}
static int sc_detach_held(void)
{
	uint16_t cid[4];

	CHK(up(2, 0) == 0);
	CHK(adm(W(IAU2_OP_READ, 0, 8, 0), 0, 0x100000, 0xa0) == IAU2_A_ADMITTED);
	CHK(rd(0, 0, cid) == 1);
	CHK(adm(IAU2_OP_DETACH, 0, 0xc2, 0) == IAU2_A_CONTROL);
	drain();
	return 0;
}

/* INVALID: the testbed's watchdog times an IO out */
static int sc_timeout(void)
{
	uint64_t t;
	int got = 0;

	CHK(up(2, 1000) == 0);
	CHK(adm(W(IAU2_OP_READ, 0, 8, 0), 0, 0x100000, 0xa0) == IAU2_A_ADMITTED);
	for (t = 1000; t <= 8000 && !got; t += 1000) {
		got = iau2_watchdog(&A, t, 64) > 0;
	}
	CHK(got);
	return 0;
}

/* 18 pass-through IOs held at once: the last 2 beyond PT_N are left out; one more after they all ended is captured */
static int sc_ptn(void)
{
	unsigned i;

	CHK(up(2, 0) == 0);
	ptcmd(0x1000, 5);
	for (i = 0; i < 18; i++) {
		CHK(adm(W(IAU2_OP_PASSTHRU, 0, 1, 0), 0, HA(0x1000), 0x100 + i) == IAU2_A_ADMITTED);
	}
	serve_all();
	CHK(adm(W(IAU2_OP_PASSTHRU, 0, 1, 0), 0, HA(0x1000), 0x200) == IAU2_A_ADMITTED);
	serve_all();
	return 0;
}

/* E: two pass-through IOs at one address, the host rewrote the command between them (one doorbell batch otherwise) */
static int sc_mem_batch(void)
{
	CHK(up(2, 0) == 0);
	ptcmd(0x1000, 0x1111);
	CHK(adm(W(IAU2_OP_PASSTHRU, 0, 1, 0), 0, HA(0x1000), 0x51) == IAU2_A_ADMITTED);
	ptcmd(0x1000, 0x2222);
	CHK(adm(W(IAU2_OP_PASSTHRU, 0, 1, 0), 0, HA(0x1000), 0x52) == IAU2_A_ADMITTED);
	serve_all();
	return 0;
}

/* slot accounting against the must build (A-24): 16 cores, core 0 takes its 256 and the whole pool, the next is BUSY
 * (pool: replays BUSY it too); with 1 core the testbed's pool is larger and admits it: the replay could not (INVALID) */
static int pool(unsigned cores)
{
	uint32_t n = IAU2_GUARANTEE + IAU2_SLOTS - 16 * IAU2_GUARANTEE, i;
	enum iau2_admit_res r;

	CHK(up_cfg(IAU2_SLOTS, cores, IAU2_GUARANTEE, 13, 2, 0) == 0);	/* 13 drives x 2 queues x 511 positions hold them */
	for (i = 0; i < n; i++) {
		CHK(adm(W(IAU2_OP_READ, 0, 8, 0) | (uint64_t)(i % 13) << 16, i, 0x100000, 0x10000 + i) == IAU2_A_ADMITTED);
	}
	r = adm(W(IAU2_OP_READ, 0, 8, 0) | 3ull << 16, n, 0x100000, 0x10000 + n);
	CHK(r == (cores == 16 ? IAU2_A_BUSY : IAU2_A_ADMITTED));
	serve_all();
	return 0;
}
static int sc_pool16(void) { return pool(16); }
static int sc_pool1(void) { return pool(1); }

int main(int argc, char **argv)
{
	static const struct { const char *n; int (*f)(void); } S[] = {
		{ "conv", sc_conv }, { "retry", sc_retry }, { "alike", sc_alike }, { "sgl", sc_sgl }, { "sgl_unread", sc_sgl_unread },
		{ "sgl_long", sc_sgl_long }, { "sqrd64", sc_sqrd64 }, { "sqrdwrap", sc_sqrdwrap }, { "busy", sc_busy },
		{ "rej_race", sc_rej_race }, { "maxios", sc_maxios }, { "abort_detach", sc_abort_detach },
		{ "abort_cancel", sc_abort_cancel }, { "detach_held", sc_detach_held }, { "timeout", sc_timeout }, { "ptn", sc_ptn },
		{ "mem_batch", sc_mem_batch }, { "pool16", sc_pool16 }, { "pool1", sc_pool1 },
	};
	unsigned i;
	int r;

	for (i = 0; argc == 2 && i < sizeof(S) / sizeof(S[0]); i++) {
		if (!strcmp(argv[1], S[i].n)) {
			scn = S[i].n;
			r = S[i].f();
			iau2_fini(&A);
			return r;
		}
	}
	fprintf(stderr, "usage: capture_cases <scenario>\n");
	return 2;
}
