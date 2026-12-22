/* IAU2 drive face, the drive's side (spdk/lib/nvmf/vfio_user_iau2.c: iau2_drive_xfer_len, iau2_drive_check_dptr and
 * the target's decisions iau2_face_*) with the model core: (1) the data-pointer rules case by case (PRP1/PRP2, PRP
 * lists in host memory, chained (the chain entry page-aligned), inside the IAU2 page-list region, SGL Data Block and
 * segment chains; misaligned, short, long, unreadable; a segment length changed by the host while it is checked).
 * (1b) the binding rules (iau2_face_check) and the fetch stage's edges: run split at the queue end, a bad command held
 * until the decode reaches it, a doorbell beyond the queue or naming unannounced positions, completions of another SQ
 * not forwarded. (2) through the model, one thread: all eight operations (read, write, flush, write zeroes, compare,
 * verify, dataset management, pass-through) go through the drive's fetch stage (iau2_face_fetch / bad / skip /
 * forward, as the target runs it) and a decode that completes what it hands on: one page, two pages, 128 KiB
 * contiguous (the computed page list), an SGL list and a PRP list in host memory, a DSM range list; wrong lists (too
 * short, too long, a misaligned entry) are counted in list_bad, come back as ERROR notices with the drive's status and
 * end with it after GIVEUP. (3) threads: host, one or two engine threads and a drive thread over the glue and the
 * fetch stage, a mix of every operation and size up to 256 KiB with bad lists among them, a drive attached queue by
 * queue by requests while the engines run: every IO's final record exactly once with the expected status. Also with 3
 * roles (Task 14d step 2: submit, finisher and record writer on their own threads) and, in 2 and 3 roles, at the exact
 * slot limit (as many slots as the host keeps IOs outstanding: a slot is free in the submit half's view before the line
 * reporting its free goes out, so no IO is ever BUSY); the glue's line hook checks the free counts at every line. */
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "spdk/nvme_spec.h"
#include "vfio_user_iau2.h"
#include "spdk_internal/iau2_host.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); __atomic_add_fetch(&fails, 1, __ATOMIC_RELAXED); } } while (0)
#define REQUIRE(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

#define PG 4096u
#define ST(sc) ((uint16_t)((sc) << 1))	/* record status field of a generic status code */

/* "Host memory": the drive reads lists and the IAU reads pass-through commands only here. */
static uint8_t mem[256 * PG] __attribute__((aligned(PG)));
#define HA(off) ((uint64_t)(uintptr_t)(mem + (off)))

static const void *
t_host(void *ctx, uint64_t addr, size_t len)
{
	(void)ctx;
	return addr >= HA(0) && addr + len <= HA(sizeof(mem)) && addr + len >= addr ? (const void *)(uintptr_t)addr : NULL;
}

static void *
t_host_ptr(void *ctx, unsigned core, uint64_t addr, size_t len)
{
	(void)core;
	return (void *)(uintptr_t)t_host(ctx, addr, len);
}

static struct spdk_nvme_cmd
prp(uint8_t opc, uint32_t nlb_or_nr, uint64_t p1, uint64_t p2)
{
	struct spdk_nvme_cmd c;

	memset(&c, 0, sizeof(c));
	c.opc = opc;
	c.nsid = 1;
	c.dptr.prp.prp1 = p1;
	c.dptr.prp.prp2 = p2;
	if (opc == SPDK_NVME_OPC_DATASET_MANAGEMENT) {
		c.cdw10 = nlb_or_nr;
	} else {
		c.cdw12 = nlb_or_nr;
	}
	return c;
}

static void
sgd(struct spdk_nvme_sgl_descriptor *d, uint8_t type, uint64_t addr, uint32_t len)
{
	memset(d, 0, sizeof(*d));
	d->address = addr;
	d->unkeyed.length = len;
	d->unkeyed.type = type & 0xF;
}

static struct spdk_nvme_cmd
sgl(uint8_t opc, uint32_t nlb, uint8_t type, uint64_t addr, uint32_t len)
{
	struct spdk_nvme_cmd c = prp(opc, nlb, 0, 0);

	c.psdt = SPDK_NVME_PSDT_SGL_MPTR_CONTIG;
	sgd(&c.dptr.sgl1, type, addr, len);
	return c;
}

/* (1) the rules one by one */
static void
run_rules(void)
{
	struct iau2_dptr_io io = { .host = t_host };
	struct iau2_drive_cfg dc = { .nsid = 1, .block_size = PG, .max_blocks = 512, .queues = 1 };
	struct iau2_cfg cfg = { .slots = 8, .cores = 1, .drives = 1, .queues_per_drive = 1, .positions = 8 };
	struct spdk_nvme_sgl_descriptor *s = (struct spdk_nvme_sgl_descriptor *)(void *)(mem + 8 * PG);
	uint64_t *l = (uint64_t *)(void *)(mem + 4 * PG), *l2 = (uint64_t *)(void *)(mem + 6 * PG);
	struct spdk_nvme_cmd c, built;
	struct iau2_desc d;
	struct iau2_rec out[2];
	struct iau2 a;
	unsigned i;

	c = prp(SPDK_NVME_OPC_READ, 7, 0, 0);
	CHECK(iau2_drive_xfer_len(&c, 512) == 4096);
	c = prp(SPDK_NVME_OPC_WRITE, 0xFFFF, 0, 0);
	CHECK(iau2_drive_xfer_len(&c, 4096) == 65536u * 4096);
	c = prp(SPDK_NVME_OPC_COMPARE, 1, 0, 0);
	CHECK(iau2_drive_xfer_len(&c, 512) == 1024);
	c = prp(SPDK_NVME_OPC_DATASET_MANAGEMENT, 255, 0, 0);
	CHECK(iau2_drive_xfer_len(&c, 512) == 4096);
	c = prp(SPDK_NVME_OPC_FLUSH, 0, 0, 0);
	CHECK(iau2_drive_xfer_len(&c, 512) == 0);
	c = prp(SPDK_NVME_OPC_WRITE_ZEROES, 9, 0, 0);
	CHECK(iau2_drive_xfer_len(&c, 512) == 0);
	c = prp(SPDK_NVME_OPC_VERIFY, 9, 0, 0);
	CHECK(iau2_drive_xfer_len(&c, 512) == 0);

	/* PRP1 alone, PRP1 + second page */
	c = prp(SPDK_NVME_OPC_READ, 0, 0x200000, 0xDEAD);
	CHECK(iau2_drive_check_dptr(&io, &c, PG) == 0);			/* PRP2 not looked at */
	c = prp(SPDK_NVME_OPC_READ, 0, 0x200802, 0);
	CHECK(iau2_drive_check_dptr(&io, &c, 512) == SPDK_NVME_SC_INVALID_PRP_OFFSET);	/* not dword aligned */
	c = prp(SPDK_NVME_OPC_READ, 0, 0, 0);
	CHECK(iau2_drive_check_dptr(&io, &c, 512) == SPDK_NVME_SC_DATA_TRANSFER_ERROR);
	c = prp(SPDK_NVME_OPC_READ, 0, 0x200800, 0x300000);
	CHECK(iau2_drive_check_dptr(&io, &c, PG) == 0);			/* offset 2 KiB: two pages */
	c.dptr.prp.prp2 = 0x300200;
	CHECK(iau2_drive_check_dptr(&io, &c, PG) == SPDK_NVME_SC_INVALID_PRP_OFFSET);
	c.dptr.prp.prp2 = 0;
	CHECK(iau2_drive_check_dptr(&io, &c, PG) == SPDK_NVME_SC_DATA_TRANSFER_ERROR);
	CHECK(io.list_reads == 0 && io.list_bad == 4);

	/* a PRP list in host memory: 5 pages after PRP1's */
	for (i = 0; i < 5; i++) {
		l[i] = 0x400000 + (uint64_t)i * PG;
	}
	c = prp(SPDK_NVME_OPC_WRITE, 0, 0x200000, HA(4 * PG));
	CHECK(iau2_drive_check_dptr(&io, &c, 6 * PG) == 0 && io.list_reads == 1);
	CHECK(iau2_drive_check_dptr(&io, &c, 7 * PG) == SPDK_NVME_SC_DATA_TRANSFER_ERROR);	/* too short: entry 0 */
	l[2] |= 0x100;
	CHECK(iau2_drive_check_dptr(&io, &c, 6 * PG) == SPDK_NVME_SC_INVALID_PRP_OFFSET);	/* misaligned entry */
	l[2] &= ~0x100ull;
	c.dptr.prp.prp2 = HA(4 * PG) + 4;
	CHECK(iau2_drive_check_dptr(&io, &c, 6 * PG) == SPDK_NVME_SC_INVALID_PRP_OFFSET);	/* list not qword aligned */
	c.dptr.prp.prp2 = 0x7000000;
	CHECK(iau2_drive_check_dptr(&io, &c, 6 * PG) == SPDK_NVME_SC_DATA_TRANSFER_ERROR);	/* list not readable */
	/* chained: the list starts two entries before its page's end, the last of them points at the next list page */
	{
		uint64_t *tail = (uint64_t *)(void *)(mem + 5 * PG) - 2;

		tail[0] = 0x500000;
		tail[1] = HA(6 * PG);
		for (i = 0; i < 3; i++) {
			l2[i] = 0x600000 + (uint64_t)i * PG;
		}
		c.dptr.prp.prp2 = HA(5 * PG) - 16;
		io.list_reads = 0;
		CHECK(iau2_drive_check_dptr(&io, &c, 5 * PG) == 0 && io.list_reads == 2);
		/* T9 review M1: the chain entry is a list page, page-aligned like every list entry */
		tail[1] = HA(6 * PG) + 8;
		CHECK(iau2_drive_check_dptr(&io, &c, 5 * PG) == SPDK_NVME_SC_INVALID_PRP_OFFSET);
		tail[1] = HA(6 * PG);
		io.list_bad--;
	}

	/* a list inside the IAU2 page-list region: computed from the slot's buffer by the model */
	CHECK(iau2_init(&a, &cfg) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
	io.a = &a;
	d = (struct iau2_desc) { .w0 = IAU2_OP_READ | (uint64_t)(32 - 1) << 24, .lba = 9, .buf = 0x800000, .cb_arg = 1 };
	CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED && iau2_announce(&a, 0) == 1);
	CHECK(iau2_drive_read_sq(&a, 0, 0, 1, &built) == 1 && built.dptr.prp.prp2 == IAU2_LIST_ADDR(built.cid));
	io.list_reads = 0;
	CHECK(iau2_drive_check_dptr(&io, &built, 32 * PG) == 0 && io.list_reads == 1);
	c = built;
	c.dptr.prp.prp2 = IAU2_LIST_ADDR(cfg.slots);	/* a slot the IAU does not have */
	CHECK(iau2_drive_check_dptr(&io, &c, 32 * PG) == SPDK_NVME_SC_DATA_TRANSFER_ERROR);
	c.dptr.prp.prp2 = IAU2_LIST_ADDR(built.cid) + 511 * 8;	/* runs past the one list page: chains into a data page */
	CHECK(iau2_drive_check_dptr(&io, &c, 32 * PG) == SPDK_NVME_SC_DATA_TRANSFER_ERROR);
	c.dptr.prp.prp2 = IAU2_SQ_ADDR(0, 0);	/* the IAU's queues are no list */
	CHECK(iau2_drive_check_dptr(&io, &c, 32 * PG) == SPDK_NVME_SC_DATA_TRANSFER_ERROR);
	iau2_fini(&a);
	io.a = NULL;

	/* SGL: one Data Block; a Last Segment of three; a Segment chaining to a Last Segment */
	io.list_bad = io.list_reads = 0;
	c = sgl(SPDK_NVME_OPC_READ, 1, SPDK_NVME_SGL_TYPE_DATA_BLOCK, 0x200000, 2 * PG);
	CHECK(iau2_drive_check_dptr(&io, &c, 2 * PG) == 0);
	CHECK(iau2_drive_check_dptr(&io, &c, 3 * PG) == SPDK_NVME_SC_DATA_SGL_LENGTH_INVALID);
	sgd(&s[0], SPDK_NVME_SGL_TYPE_DATA_BLOCK, 0x200000, 1000);
	sgd(&s[1], SPDK_NVME_SGL_TYPE_DATA_BLOCK, 0x300000, 3000);
	sgd(&s[2], SPDK_NVME_SGL_TYPE_DATA_BLOCK, 0x400000, 4192);
	c = sgl(SPDK_NVME_OPC_WRITE, 1, SPDK_NVME_SGL_TYPE_LAST_SEGMENT, HA(8 * PG), 48);
	CHECK(iau2_drive_check_dptr(&io, &c, 2 * PG) == 0 && io.list_reads == 1);
	CHECK(iau2_drive_check_dptr(&io, &c, 3 * PG) == SPDK_NVME_SC_DATA_SGL_LENGTH_INVALID);	/* too short */
	CHECK(iau2_drive_check_dptr(&io, &c, PG) == SPDK_NVME_SC_DATA_SGL_LENGTH_INVALID);	/* too long */
	c.dptr.sgl1.unkeyed.length = 40;
	CHECK(iau2_drive_check_dptr(&io, &c, 2 * PG) == SPDK_NVME_SC_INVALID_SGL_SEG_DESCRIPTOR);
	c.dptr.sgl1.unkeyed.length = 48;
	s[1].unkeyed.type = SPDK_NVME_SGL_TYPE_BIT_BUCKET;
	CHECK(iau2_drive_check_dptr(&io, &c, 2 * PG) == SPDK_NVME_SC_SGL_DESCRIPTOR_TYPE_INVALID);
	s[1].unkeyed.type = SPDK_NVME_SGL_TYPE_DATA_BLOCK;
	sgd(&s[3], SPDK_NVME_SGL_TYPE_DATA_BLOCK, 0x500000, 100);
	sgd(&s[4], SPDK_NVME_SGL_TYPE_LAST_SEGMENT, HA(8 * PG), 48);	/* back to s[0..2] */
	c = sgl(SPDK_NVME_OPC_WRITE, 1, SPDK_NVME_SGL_TYPE_SEGMENT, HA(8 * PG) + 48, 32);
	CHECK(iau2_drive_check_dptr(&io, &c, 2 * PG + 100) == 0);
	c.dptr.sgl1.unkeyed.type = SPDK_NVME_SGL_TYPE_LAST_SEGMENT;	/* a Last Segment does not chain */
	CHECK(iau2_drive_check_dptr(&io, &c, 2 * PG + 100) == SPDK_NVME_SC_INVALID_SGL_SEG_DESCRIPTOR);
	c = sgl(SPDK_NVME_OPC_WRITE, 1, SPDK_NVME_SGL_TYPE_LAST_SEGMENT, IAU2_LIST_ADDR(0), 48);
	CHECK(iau2_drive_check_dptr(&io, &c, 2 * PG) == SPDK_NVME_SC_DATA_TRANSFER_ERROR);	/* not host memory */
	c = sgl(SPDK_NVME_OPC_WRITE, 1, SPDK_NVME_SGL_TYPE_LAST_SEGMENT, HA(8 * PG), 48);
	c.psdt = 3;
	CHECK(iau2_drive_check_dptr(&io, &c, 2 * PG) == SPDK_NVME_SC_INVALID_FIELD);
	c = prp(SPDK_NVME_OPC_FLUSH, 0, 0, 0);
	CHECK(iau2_drive_check_dptr(&io, &c, 0) == 0);
	CHECK(io.list_bad == 8);
}

/* A drive as the target runs it: per queue the fetch stage (iau2_face_*: read, check, hold a bad command, forward)
 * and, standing in for the stock decode, a loop that completes every command handed on (cdw0 = opcode) into the
 * queue's CQ ring, and the held bad one with the check's status once its head reached it. */
struct drive {
	struct iau2 *a;
	struct iau2_face f[8];
	struct spdk_nvme_cmd sq[8][512];
	struct spdk_nvme_cpl cq[8][512];
	uint32_t head[8], cqt[8];	/* the decode's SQ head and CQ tail */
	uint32_t block_size, nsid;
	uint64_t cmds, by_opc[256];
};

static void
drive_init(struct drive *dv, struct iau2 *a, unsigned nq, unsigned qpd, uint32_t positions, uint32_t bs, uint32_t nsid)
{
	unsigned q;

	memset(dv, 0, sizeof(*dv));
	dv->a = a;
	dv->block_size = bs;
	dv->nsid = nsid;
	for (q = 0; q < nq; q++) {
		dv->f[q] = (struct iau2_face) { .io = { .a = a, .drive = q / qpd, .host = t_host }, .q = q, .size = positions,
						.block_size = bs, .sqid = (uint16_t)(q + 1) };
	}
}

static void
drive_cpl(struct drive *dv, unsigned q, uint16_t sc)
{
	struct spdk_nvme_cmd *cmd = &dv->sq[q][dv->head[q]];
	struct spdk_nvme_cpl *cpl = &dv->cq[q][dv->cqt[q]];
	uint32_t p = dv->f[q].size;

	CHECK(cmd->nsid == dv->nsid || cmd->opc == 0x99);	/* 0x99: the pass-through's own */
	dv->head[q] = (dv->head[q] + 1) % p;
	memset(cpl, 0, sizeof(*cpl));
	cpl->cid = cmd->cid;
	cpl->cdw0 = cmd->opc;
	cpl->sqid = dv->f[q].sqid;
	cpl->sqhd = (uint16_t)dv->head[q];
	cpl->status.sc = sc;
	dv->cqt[q] = (dv->cqt[q] + 1) % p;
	dv->cmds++;
	dv->by_opc[cmd->opc]++;
}

static unsigned
drive_serve(struct drive *dv, unsigned q, uint32_t tail, unsigned positions)
{
	struct iau2_face *f = &dv->f[q];
	unsigned done = 0;
	uint16_t sc;

	(void)positions;
	do {
		REQUIRE(iau2_face_fetch(f, tail, dv->sq[q]) >= 0);
		while (dv->head[q] != f->checked) {	/* the decode takes what was handed on */
			drive_cpl(dv, q, 0);
			done++;
		}
		if ((sc = iau2_face_bad(f, dv->head[q])) != 0) {
			drive_cpl(dv, q, sc);
			iau2_face_skip(f);
			done++;
		}
		iau2_face_forward(f, dv->cq[q], dv->cqt[q]);
	} while (f->fetched != tail || f->checked != f->fetched || f->bad_sc != 0);
	return done;
}

static uint64_t
drive_lists(const struct drive *dv, unsigned nq, int bad)
{
	uint64_t n = 0;
	unsigned q;

	for (q = 0; q < nq; q++) {
		n += bad ? dv->f[q].io.list_bad : dv->f[q].io.list_reads;
	}
	return n;
}

/* One expected outcome per callback argument. */
struct want {
	uint8_t op;	/* the drive's opcode (record cdw0) */
	uint16_t status;
	uint8_t notice;	/* an ERROR notice first */
	uint8_t got;
};

/* The records of one 64-byte line: final records checked against want[], ERROR notices answered with GIVEUP (its
 * status as the notice's). Returns the number of GIVEUP descriptors written to gv[]. */
static unsigned
parse_line(const uint8_t line[64], struct want *want, unsigned nwant, struct iau2_desc *gv, unsigned *finals)
{
	struct iau2_rec r;
	struct iau2_exc x;
	unsigned i, n = 0;

	for (i = 0; i < 4; i++) {
		memcpy(&r, line + 16 * i, 16);
		if (!(r.flags & IAU2_RF_VALID) || (r.flags & IAU2_RF_FETCHED)) {
			continue;
		}
		REQUIRE(r.cb_arg < nwant);
		if (r.flags & IAU2_RF_EXC) {
			REQUIRE(i < 3);
			memcpy(&x, line + 16 * ++i, 16);
			REQUIRE(x.kind == IAU2_X_ERROR);
			CHECK(want[r.cb_arg].notice && r.status == want[r.cb_arg].status);
			gv[n++] = (struct iau2_desc) { .w0 = IAU2_OP_GIVEUP | (uint64_t)r.status << 24 |
							     (uint64_t)r.cb_idx << 40, .lba = x.slot };
			continue;
		}
		CHECK(want[r.cb_arg].got++ == 0);
		CHECK(r.status == want[r.cb_arg].status);
		CHECK(r.status != 0 || r.cdw0 == want[r.cb_arg].op);
		(*finals)++;
	}
	return n;
}

/* (1b) the target's decisions: binding rules, the fetch stage's edges */
static void
run_face(void)
{
	struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 512, .max_blocks = 256, .queues = 1 }, got;
	struct iau2_cfg cfg = { .slots = 16, .cores = 1, .drives = 1, .queues_per_drive = 2, .positions = 8,
				.host_ptr = t_host_ptr };
	struct iau2_face_conn ok = { .sq_addr = IAU2_SQ_ADDR(5, 0), .cq_addr = IAU2_CQ_ADDR(5, 0), .sq_size = 512,
				     .cq_size = 512, .cq_ref = 1, .fast_path = 1, .block_size = 512, .max_io = 131072 }, c;
	static struct spdk_nvme_cmd sq[8];
	struct spdk_nvme_cpl ring[8];
	struct iau2_face f;
	struct iau2_rec out[2];
	struct iau2_desc d;
	struct iau2 a;
	uint32_t q;
	unsigned i;

	/* binding: the good case, then each rule */
	CHECK(iau2_face_check(&ok, &q, &got) == NULL && q == 5 && got.block_size == 512 && got.max_blocks == 256 &&
	      got.queues == IAU2_QUEUES_PER_DRIVE);
	c = ok;
	c.max_io = 100000;	/* 24 pages: MDTS 2^4 = 16 pages */
	CHECK(iau2_face_check(&c, &q, &got) == NULL && got.max_blocks == 128);
	c = ok;
	c.sq_addr = 0x100000;
	c.cq_addr = 0x200000;
	CHECK(iau2_face_check(&c, &q, &got) == NULL && q == IAU2_NONE);	/* host memory: the stock drive */
	c.cq_addr = IAU2_CQ_ADDR(5, 0);
	CHECK(iau2_face_check(&c, &q, &got) != NULL);	/* I2: a window CQ serves only its window queue's SQ */
	c = ok;
	c.cq_addr = IAU2_CQ_ADDR(6, 0);
	CHECK(iau2_face_check(&c, &q, &got) != NULL);
	c.cq_addr = 0x200000;
	CHECK(iau2_face_check(&c, &q, &got) != NULL);
	c = ok;
	c.sq_addr = IAU2_CQ_ADDR(5, 0);
	CHECK(iau2_face_check(&c, &q, &got) != NULL);	/* not an SQ address of the window */
#define REFUSED(field, v) do { c = ok; c.field = (v); CHECK(iau2_face_check(&c, &q, &got) != NULL); } while (0)
	REFUSED(sq_size, 256);
	REFUSED(cq_size, 1024);
	REFUSED(cq_ien, 1);
	REFUSED(cq_ref, 2);
	REFUSED(cq_shared, 1);	/* I2: another CQ maps the same window CQ */
	REFUSED(sq_head, 3);	/* M3: positions restart at 0 only for a new queue */
	REFUSED(cq_tail, 1);
	REFUSED(cq_head, 7);
	REFUSED(cq_outstanding, 1);
	REFUSED(fast_path, 0);
	REFUSED(block_size, 0);
	REFUSED(max_io, 2048);
	REFUSED(block_size, 1u << 20);	/* a transfer limit below one block */
#undef REFUSED

	/* fetch: 8 positions, 6 IOs on queue 0 from position 5 (wraps): runs [5, 8) and [0, 3); the third is bad */
	CHECK(iau2_init(&a, &cfg) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
	f = (struct iau2_face) { .io = { .a = &a, .drive = 0, .host = t_host }, .q = 0, .size = 8, .block_size = 512,
				 .sqid = 1, .fetched = 5, .checked = 5, .fwd = 5 };
	a.submit.appended[0] = a.submit.announced[0] = a.face[0].read_upto = 5;
	a.finish.sq_head[0] = a.finish.cq_reported[0] = 5;
	for (i = 0; i < 6; i++) {
		d = (struct iau2_desc) { .w0 = IAU2_OP_PASSTHRU, .buf = HA(16 * PG + i * 64), .cb_arg = i };
		*(struct spdk_nvme_cmd *)(void *)(mem + 16 * PG + i * 64) = prp(SPDK_NVME_OPC_READ, 0, 0x300000 + i * PG, 0);
		CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED);
	}
	((struct spdk_nvme_cmd *)(void *)(mem + 16 * PG))[2].dptr.prp.prp1 = 0;	/* too late: copied at intake */
	a.pt[2].dptr.prp.prp1 = 0x300002;	/* the third: a misaligned PRP1 */
	CHECK(iau2_announce(&a, 0) == 3);
	CHECK(iau2_face_fetch(&f, 9, sq) == -EINVAL && f.stalled);	/* beyond the queue: stops */
	f.stalled = 0;
	/* the first run read, checked up to the bad one, which stops the stage (nothing more read) */
	CHECK(iau2_face_fetch(&f, 3, sq) == 1 && f.fetched == 0 && f.cmds == 3 && f.checked == 7 &&
	      f.bad_sc == SPDK_NVME_SC_INVALID_PRP_OFFSET && a.face[0].read_upto == 8);
	CHECK(sq[5].cid == 0 && sq[7].cid == 2);
	CHECK(iau2_face_bad(&f, 6) == 0 && iau2_face_bad(&f, 7) == SPDK_NVME_SC_INVALID_PRP_OFFSET);
	CHECK(iau2_face_fetch(&f, 3, sq) == 0 && f.checked == 7);	/* held until skipped */
	iau2_face_skip(&f);
	CHECK(f.checked == 0 && f.bad_sc == 0 && iau2_face_fetch(&f, 3, sq) == 1 && f.checked == 3 && f.fetched == 3);
	CHECK(f.cmds == 6 && a.face[0].read_upto == 11 && sq[0].cid == 3 && sq[2].cid == 5);
	/* a doorbell beyond what the IAU announced: what was read is still checked and handed on, then the queue stops */
	*(struct spdk_nvme_cmd *)(void *)(mem + 16 * PG + 6 * 64) = prp(SPDK_NVME_OPC_READ, 0, 0x306000, 0);
	d = (struct iau2_desc) { .w0 = IAU2_OP_PASSTHRU, .buf = HA(16 * PG + 6 * 64), .cb_arg = 6 };
	CHECK(iau2_admit(&a, 0, &d, out) == IAU2_A_ADMITTED && iau2_announce(&a, 0) == 4);
	CHECK(iau2_face_fetch(&f, 6, sq) == -EIO && f.stalled && f.cmds == 7 && f.checked == 4 && sq[3].cid == 6);
	CHECK(iau2_face_fetch(&f, 6, sq) == 0 && f.checked == 4);
	/* forward: only this SQ's entries, across the CQ's end */
	memset(ring, 0, sizeof(ring));
	for (i = 5; i < 8 + 2; i++) {
		ring[i % 8] = (struct spdk_nvme_cpl) { .cid = (uint16_t)(i - 5), .sqid = i == 6 ? 2 : 1 };
	}
	CHECK(iau2_face_forward(&f, ring, 2) == 4 && f.foreign == 1 && f.fwd == 2 && a.face[0].cq_written == 4);
	iau2_fini(&a);
}

/* (1c) a segment length the host changes while the drive checks it (T9 review M1): the length the drive read the
 * segment with is the one it checked (each descriptor read once); not under TSan (the race is the test's) */
#ifndef __SANITIZE_THREAD__
static volatile uint32_t *flip_len;
static int flip_stop;
static size_t race_len;

static void *
flipper(void *arg)
{
	(void)arg;
	while (!__atomic_load_n(&flip_stop, __ATOMIC_RELAXED)) {
		*flip_len = 48;
		*flip_len = 32;
	}
	return NULL;
}

static const void *
t_host_len(void *ctx, uint64_t addr, size_t len)
{
	race_len = len;
	return t_host(ctx, addr, len);
}

static void
run_sgl_race(void)
{
	struct iau2_dptr_io io = { .host = t_host_len };
	struct spdk_nvme_sgl_descriptor *s = (struct spdk_nvme_sgl_descriptor *)(void *)(mem + 20 * PG);
	struct spdk_nvme_cmd c;
	unsigned i, bad = 0;
	pthread_t th;
	uint16_t sc;

	/* a Segment of one descriptor chaining to a Last Segment of three Data Blocks (48 B; with 32 B two) */
	sgd(&s[0], SPDK_NVME_SGL_TYPE_LAST_SEGMENT, HA(20 * PG) + 64, 48);
	sgd(&s[4], SPDK_NVME_SGL_TYPE_DATA_BLOCK, 0x200000, PG);
	sgd(&s[5], SPDK_NVME_SGL_TYPE_DATA_BLOCK, 0x300000, PG);
	sgd(&s[6], SPDK_NVME_SGL_TYPE_DATA_BLOCK, 0x400000, PG);
	c = sgl(SPDK_NVME_OPC_READ, 1, SPDK_NVME_SGL_TYPE_SEGMENT, HA(20 * PG), 16);
	flip_len = &s[0].unkeyed.length;
	flip_stop = 0;
	pthread_create(&th, NULL, flipper, NULL);
	for (i = 0; i < 2000000; i++) {
		sc = iau2_drive_check_dptr(&io, &c, 3 * PG);
		bad += sc == 0 && race_len != 48;	/* three blocks taken from a segment read as two */
	}
	__atomic_store_n(&flip_stop, 1, __ATOMIC_RELAXED);
	pthread_join(th, NULL);
	CHECK(bad == 0);
	printf("drive sgl race checks=%u inconsistent=%u\n", i, bad);
}
#else
static void
run_sgl_race(void)
{
}
#endif

/* (2) every operation through the model, one thread */
static void
run_ops(void)
{
	struct iau2_drive_cfg dc = { .nsid = 7, .block_size = 512, .max_blocks = 256, .queues = 2 };
	struct iau2_cfg cfg = { .slots = 64, .cores = 1, .guarantee = 64, .drives = 1, .queues_per_drive = 2,
				.positions = 512, .host_ptr = t_host_ptr };
	struct spdk_nvme_sgl_descriptor *good = (struct spdk_nvme_sgl_descriptor *)(void *)(mem + 10 * PG);
	struct spdk_nvme_sgl_descriptor *shortl = good + 4, *longl = good + 8;
	struct spdk_nvme_dsm_range *ranges = (struct spdk_nvme_dsm_range *)(void *)(mem + 11 * PG);
	struct spdk_nvme_cmd *pt = (struct spdk_nvme_cmd *)(void *)(mem + 12 * PG);	/* pass-through commands */
	uint64_t *plist = (uint64_t *)(void *)(mem + 13 * PG), *blist = (uint64_t *)(void *)(mem + 14 * PG);
	struct want want[16];
	struct iau2_desc d[16], gv[16];
	struct iau2_rec out[2];
	static struct drive dv;
	struct iau2 a;
	uint8_t line[64];
	unsigned i, n = 0, finals = 0, ngv, q, k;
	uint64_t now = 1;
	int t, idx;

	memset(want, 0, sizeof(want));
	CHECK(iau2_init(&a, &cfg) == 0 && iau2_drive_attach(&a, 0, &dc) == 0);
	drive_init(&dv, &a, 2, 2, 512, 512, 7);
	sgd(&good[0], SPDK_NVME_SGL_TYPE_DATA_BLOCK, 0x900000, 3 * PG);
	sgd(&good[1], SPDK_NVME_SGL_TYPE_DATA_BLOCK, 0xA00000, 512);
	sgd(&good[2], SPDK_NVME_SGL_TYPE_DATA_BLOCK, 0xB00800, PG - 512);
	memcpy(shortl, good, 3 * sizeof(*good));
	shortl[2].unkeyed.length -= 512;
	memcpy(longl, good, 3 * sizeof(*good));
	longl[1].unkeyed.length += 512;
	for (i = 0; i < 3; i++) {
		ranges[i] = (struct spdk_nvme_dsm_range) { .length = 8, .starting_lba = 100 * i };
		plist[i] = 0xC00000 + (uint64_t)i * PG;
		blist[i] = plist[i];
	}
	blist[1] |= 0x200;	/* misaligned */
	pt[0] = prp(SPDK_NVME_OPC_READ, 31, 0xD00000, HA(13 * PG));	/* 16 KiB, host PRP list */
	pt[0].nsid = 7;
	pt[1] = pt[0];
	pt[1].dptr.prp.prp2 = HA(14 * PG);
	pt[2] = prp(0x99, 0, 0, 0);	/* a vendor command: no data pointer the drive knows */
#define D(op, flags, cnt, L, B, nent) ((struct iau2_desc) { .w0 = (op) | (uint64_t)(flags) << 8 | \
	(uint64_t)((cnt) - 1) << 24 | (uint64_t)(nent) << 48, .lba = (L), .buf = (B), .cb_arg = n })
#define W(o, s, nt) (want[n++] = (struct want) { .op = (o), .status = (s), .notice = (nt) })
	d[n] = D(IAU2_OP_READ, 0, 8, 1, 0x100000, 0);			/* one page */
	W(SPDK_NVME_OPC_READ, 0, 0);
	d[n] = D(IAU2_OP_WRITE, 0, 8, 2, 0x200200, 0);			/* two pages */
	W(SPDK_NVME_OPC_WRITE, 0, 0);
	d[n] = D(IAU2_OP_READ, 0, 256, 3, 0x300000, 0);			/* 128 KiB: the computed page list */
	W(SPDK_NVME_OPC_READ, 0, 0);
	d[n] = D(IAU2_OP_FLUSH, 0, 1, 0, 0, 0);
	W(SPDK_NVME_OPC_FLUSH, 0, 0);
	d[n] = D(IAU2_OP_WRITE_ZEROES, 0, 100, 4, 0, 0);
	W(SPDK_NVME_OPC_WRITE_ZEROES, 0, 0);
	d[n] = D(IAU2_OP_COMPARE, 0, 16, 5, 0x400400, 0);		/* 8 KiB at offset 1 KiB: three pages */
	W(SPDK_NVME_OPC_COMPARE, 0, 0);
	d[n] = D(IAU2_OP_VERIFY, 0, 10, 6, 0, 0);
	W(SPDK_NVME_OPC_VERIFY, 0, 0);
	d[n] = D(IAU2_OP_DSM, 0, 3, 4, HA(11 * PG), 0);			/* 3 ranges, attributes: deallocate */
	W(SPDK_NVME_OPC_DATASET_MANAGEMENT, 0, 0);
	d[n] = D(IAU2_OP_PASSTHRU, 0, 1, 0, HA(12 * PG), 0);		/* a READ with a host PRP list */
	W(SPDK_NVME_OPC_READ, 0, 0);
	d[n] = D(IAU2_OP_PASSTHRU, 0, 1, 0, HA(12 * PG) + 128, 0);	/* a vendor command */
	W(0x99, 0, 0);
	d[n] = D(IAU2_OP_WRITE, IAU2_F_LIST, 32, 7, HA(10 * PG), 2);	/* an SGL list in host memory */
	W(SPDK_NVME_OPC_WRITE, 0, 0);
	d[n] = D(IAU2_OP_WRITE, IAU2_F_LIST, 32, 8, HA(10 * PG) + 64, 2);	/* too short */
	W(SPDK_NVME_OPC_WRITE, ST(SPDK_NVME_SC_DATA_SGL_LENGTH_INVALID), 1);
	d[n] = D(IAU2_OP_WRITE, IAU2_F_LIST, 32, 9, HA(10 * PG) + 128, 2);	/* too long */
	W(SPDK_NVME_OPC_WRITE, ST(SPDK_NVME_SC_DATA_SGL_LENGTH_INVALID), 1);
	d[n] = D(IAU2_OP_PASSTHRU, 0, 1, 0, HA(12 * PG) + 64, 0);	/* a misaligned PRP list entry */
	W(SPDK_NVME_OPC_READ, ST(SPDK_NVME_SC_INVALID_PRP_OFFSET), 1);
#undef W
#undef D
	for (i = 0; i < n; i++) {
		CHECK(iau2_admit(&a, 0, &d[i], out) == IAU2_A_ADMITTED);
	}
	for (q = 0; q < 2; q++) {
		if ((t = iau2_announce(&a, q)) >= 0) {
			drive_serve(&dv, q, (uint32_t)t, 512);
		}
	}
	/* T9 review I2: an entry another SQ wrote into the CQ is not handed to the IAU */
	dv.cq[0][dv.cqt[0]] = (struct spdk_nvme_cpl) { .cid = 3, .sqid = 9 };
	dv.cqt[0]++;
	CHECK(iau2_face_forward(&dv.f[0], dv.cq[0], dv.cqt[0]) == 0 && dv.f[0].foreign == 1);
	CHECK(dv.cmds == n);
	CHECK(dv.by_opc[SPDK_NVME_OPC_READ] == 4 && dv.by_opc[SPDK_NVME_OPC_WRITE] == 4 && dv.by_opc[0x99] == 1);
	CHECK(dv.by_opc[SPDK_NVME_OPC_FLUSH] == 1 && dv.by_opc[SPDK_NVME_OPC_WRITE_ZEROES] == 1);
	CHECK(dv.by_opc[SPDK_NVME_OPC_COMPARE] == 1 && dv.by_opc[SPDK_NVME_OPC_VERIFY] == 1);
	CHECK(dv.by_opc[SPDK_NVME_OPC_DATASET_MANAGEMENT] == 1);
	/* lists read: the computed ones (128 KiB, the compare's three pages), the two pass-through host PRP lists, the
	 * three SGL segments */
	CHECK(drive_lists(&dv, 2, 0) == 7 && drive_lists(&dv, 2, 1) == 3);
	/* the completion half as the glue runs it: each poll stops at a full staging line, sent before the next poll */
	for (k = 0; k < 64 && finals < n; k++) {
		ngv = 0;
		for (q = 0; q < 3; q++) {
			if (q < 2) {
				iau2_finish_poll(&a, q, now);
				if (iau2_cq_doorbell(&a, q) >= 0) {
					iau2_cq_doorbell_done(&a, q);
				}
			} else {
				iau2_control_poll(&a, now, 64);
			}
			while ((idx = iau2_line_ready(&a, 0, now, line)) >= 0) {
				ngv += parse_line(line, want, n, gv + ngv, &finals);
			}
		}
		for (i = 0; i < ngv; i++) {
			CHECK(iau2_admit(&a, 0, &gv[i], out) == IAU2_A_CONTROL);
		}
		now += 1000;
	}
	CHECK(finals == n);
	for (i = 0; i < n; i++) {
		CHECK(want[i].got == 1);
	}
	CHECK(a.finish.dropped == 0 && iau2_core_in_use(&a, 0) == 0);
	printf("drive ops=%u list_reads=%llu list_bad=%llu\n", n, (unsigned long long)drive_lists(&dv, 2, 0),
	       (unsigned long long)drive_lists(&dv, 2, 1));
	iau2_fini(&a);
}

/* (3) threads over the glue */
#define NIO 120000u
#define POS 512
#define QPD 2
#define NQ  4
#define OUTSTANDING 384u

static uint8_t page0[IAU2_BAR0_PAGE_SIZE] __attribute__((aligned(4096)));
static uint8_t descs[IAU2_DESC_LINES * 64] __attribute__((aligned(64)));
static uint8_t recs[IAU2_REC_LINES * 64] __attribute__((aligned(64)));
static struct iau2_glue G;
static uint32_t sq_tail[NQ];
static int stop;
static struct want *WANT;
static struct drive DV;
static uint64_t fin_stored;	/* line hook (writer's thread): final records in the lines stored */

static uint64_t
t_now(void *ctx)
{
	struct timespec ts;

	(void)ctx;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000000000u + (uint64_t)ts.tv_nsec;
}

static void *
t_map(void *ctx, void *page_ctx, uint64_t addr, size_t len, int write)
{
	(void)ctx;
	(void)page_ctx;
	if (!write && addr == (uintptr_t)descs && len == sizeof(descs)) {
		return descs;
	}
	return write && addr == (uintptr_t)recs && len == sizeof(recs) ? recs : NULL;
}

static void
t_sq_tail(void *ctx, unsigned q, unsigned tail)
{
	(void)ctx;
	__atomic_store_n(&sq_tail[q], tail, __ATOMIC_RELEASE);
}

/* Frees before lines (Task 14d step 2, design 1.2), on the thread that stores the line: every final record in it freed
 * its slot (a success, or a GIVEUP after an ERROR notice), and the counts published to the submit half cover them */
static void
t_line(void *ctx, unsigned core, const uint8_t *line)
{
	struct iau2_rec r;
	unsigned i;

	(void)ctx;
	for (i = 0; i < 4; i++) {
		memcpy(&r, line + 16 * i, 16);
		fin_stored += (r.flags & IAU2_RF_VALID) && !(r.flags & (IAU2_RF_FETCHED | IAU2_RF_EXC));
		i += (r.flags & IAU2_RF_EXC) != 0;
	}
	CHECK(core == 0 && __atomic_load_n(&G.a.finish.freed[0], __ATOMIC_ACQUIRE) >= fin_stored &&
	      __atomic_load_n(&G.a.finish.returned, __ATOMIC_ACQUIRE) >= fin_stored);
}

static const struct iau2_glue_hooks hooks = { .now_ns = t_now, .map = t_map, .sq_tail = t_sq_tail, .line = t_line };

/* the host's per-length SGL lists (3 blocks; the bad one 512 B short), written before the threads start */
#define SGL_AT(pages, bad) ((struct spdk_nvme_sgl_descriptor *)(void *)(mem + 32 * PG) + ((pages) * 2 + (bad)) * 4)

static struct iau2_desc
mix(uint32_t id, unsigned drive)
{
	unsigned kind = id % 9, pages = 1 + id % 64;
	struct iau2_desc d = { .lba = id, .buf = 0x10000000u + (uint64_t)(id % 1000) * PG, .cb_arg = id };
	uint64_t op, flags = 0, cnt = pages, nent = 0;
	struct want *w = &WANT[id];

	switch (kind) {
	case 0: op = IAU2_OP_READ; w->op = SPDK_NVME_OPC_READ; break;
	case 1: op = IAU2_OP_WRITE; w->op = SPDK_NVME_OPC_WRITE; d.buf += 512; cnt = pages > 63 ? 63 : pages; break;
	case 2: op = IAU2_OP_FLUSH; w->op = SPDK_NVME_OPC_FLUSH; cnt = 1; break;
	case 3: op = IAU2_OP_WRITE_ZEROES; w->op = SPDK_NVME_OPC_WRITE_ZEROES; break;
	case 4: op = IAU2_OP_COMPARE; w->op = SPDK_NVME_OPC_COMPARE; break;
	case 5: op = IAU2_OP_VERIFY; w->op = SPDK_NVME_OPC_VERIFY; break;
	case 6: op = IAU2_OP_DSM; w->op = SPDK_NVME_OPC_DATASET_MANAGEMENT; cnt = 3; d.buf = HA(11 * PG); break;
	case 7: op = IAU2_OP_PASSTHRU; w->op = SPDK_NVME_OPC_READ; cnt = 1; d.buf = HA(12 * PG); break;
	default:
		op = IAU2_OP_WRITE;
		w->op = SPDK_NVME_OPC_WRITE;
		flags = IAU2_F_LIST;
		nent = 2;
		d.buf = (uintptr_t)SGL_AT(pages, id % 97 == 8);
		if (id % 97 == 8) {
			w->status = ST(SPDK_NVME_SC_DATA_SGL_LENGTH_INVALID);
			w->notice = 1;
		}
	}
	d.w0 = op | flags << 8 | (uint64_t)drive << 16 | (cnt - 1) << 24 | (uint64_t)(id % 3) << 40 | nent << 48;
	return d;
}

static void *
host(void *arg)
{
	unsigned engines = (unsigned)(uintptr_t)arg, i, k, attached = 0, ngv;
	uint32_t written = 0, rung = 0, fetched = 0, idx = 0, next = 0, outstanding = 0, finals = 0, nbad = 0;
	struct iau2_desc d, gv[64], pending[256];
	unsigned npending = 0;
	uint8_t lap = 0;

	while (finals < NIO) {
		k = 1 + next % 7;
		for (i = 0; i < k && outstanding < OUTSTANDING && written / 2 - fetched < IAU2_DESC_LINES - 2; i++) {
			if (npending) {	/* GIVEUPs first */
				d = pending[--npending];
			} else if (next < NIO) {
				d = mix(next, attached ? next % 2 : 0);
				nbad += WANT[next].notice;
				next++;
				outstanding++;
			} else {
				break;
			}
			memcpy(descs + (size_t)(written / 2 % IAU2_DESC_LINES) * 64 + written % 2 * 32, &d, 32);
			written++;
		}
		if (written % 2) {
			memset(descs + (size_t)(written / 2 % IAU2_DESC_LINES) * 64 + 32, 0, 32);
			written++;
		}
		if (written != rung) {
			rung = written;
			__atomic_store_n((uint64_t *)(page0 + IAU2_REG_DOORBELL), (uint64_t)written, __ATOMIC_RELEASE);
		}
		for (;;) {	/* record lines present: position 0 VALID with this lap */
			uint8_t *L = recs + (size_t)idx * 64;
			uint64_t w = __atomic_load_n((uint64_t *)(L + 8), __ATOMIC_ACQUIRE);
			uint8_t f = (uint8_t)(w >> 56);
			unsigned before = finals;
			struct iau2_rec r0;

			if (!(f & IAU2_RF_VALID) || !!(f & IAU2_RF_LAP) != lap) {
				break;
			}
			for (i = 0; i < 4; i++) {
				memcpy(&r0, L + 16 * i, 16);
				if ((r0.flags & IAU2_RF_VALID) && (r0.flags & IAU2_RF_FETCHED)) {
					fetched = r0.cdw0;
				}
			}
			ngv = parse_line(L, WANT, NIO, gv, &finals);
			outstanding -= finals - before;
			REQUIRE(npending + ngv <= 256);
			memcpy(pending + npending, gv, ngv * sizeof(*gv));
			npending += ngv;
			if (++idx == IAU2_REC_LINES) {
				idx = 0;
				lap ^= 1;
			}
		}
		if (!attached && next >= NIO / 2) {	/* queue by queue, as the target binds them */
			struct iau2_glue_req r = { .kind = IAU2_GR_ATTACH, .drive = 1,
						   .dc = { .nsid = 7, .block_size = PG, .max_blocks = 64, .queues = QPD } };

			for (r.queue = 0; r.queue < QPD; r.queue++) {
				CHECK(iau2_glue_call(&G, &r, engines) == 0);
			}
			attached = 1;
		}
	}
	CHECK(nbad > 0 && outstanding == 0);
	__atomic_store_n(&stop, 1, __ATOMIC_RELEASE);
	return NULL;
}

static void *
drive_thread(void *arg)
{
	uint32_t t, q;

	(void)arg;
	while (!__atomic_load_n(&stop, __ATOMIC_ACQUIRE)) {
		for (q = 0; q < NQ; q++) {
			t = __atomic_load_n(&sq_tail[q], __ATOMIC_ACQUIRE);
			drive_serve(&DV, q, t, POS);
		}
	}
	return NULL;
}

static void *
engine(void *arg)
{
	unsigned e = (unsigned)(uintptr_t)arg >> 8, passes = (unsigned)(uintptr_t)arg & 0xFF;

	while (!__atomic_load_n(&stop, __ATOMIC_ACQUIRE)) {
		iau2_glue_run(&G, e, passes);
	}
	return NULL;
}

/* threads 1: one engine thread, 2 roles; 2: 2 roles on 2 threads; 3: 3 roles on 3 threads. slots: the model's (the
 * host keeps OUTSTANDING IOs: slots = OUTSTANDING is the exact limit, all of them the core's guarantee, so that a BUSY
 * can only be a free published too late; with a pool, a pool-charged slot stays so until freed, and a take while the
 * core is at its guarantee is refused once the pool's charge is full) */
static void
run_threads(unsigned threads, uint32_t slots)
{
	static const unsigned passes[3][3] = {
		{ IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE }, { IAU2_GLUE_SUBMIT, IAU2_GLUE_COMPLETE },
		{ IAU2_GLUE_SUBMIT, IAU2_GLUE_COMPLETE, IAU2_GLUE_WRITE },
	};
	struct iau2_cfg c = { .slots = slots, .cores = 1, .guarantee = slots < 256 * 2 ? slots : 256, .drives = 2,
			      .queues_per_drive = QPD,
			      .positions = POS, .hold_ns = 128, .tick_ns = 60000000000ull, .host_ptr = t_host_ptr,
			      .r_thread = threads == 3 };
	struct iau2_glue_req r = { .kind = IAU2_GR_ATTACH, .drive = 0,
				   .dc = { .nsid = 7, .block_size = PG, .max_blocks = 64, .queues = QPD } };
	uint64_t z = 0, one = 1, lines;
	pthread_t th[5];
	unsigned n = 0, p, i, bad = 0;

	WANT = calloc(NIO, sizeof(*WANT));
	REQUIRE(WANT != NULL);
	memset(page0, 0, sizeof(page0));
	memset(recs, 0, sizeof(recs));
	memset(sq_tail, 0, sizeof(sq_tail));
	stop = 0;
	fin_stored = 0;
	REQUIRE(iau2_glue_init(&G, &c, &hooks, 0) == 0 && iau2_glue_add_page(&G, page0, NULL) == 0);
	for (r.queue = 0; r.queue < QPD; r.queue++) {
		REQUIRE(iau2_glue_call(&G, &r, 0) == 0);	/* no engine runs yet: executed here */
	}
	drive_init(&DV, &G.a, NQ, QPD, POS, PG, 7);
	for (p = 1; p <= 64; p++) {
		for (i = 0; i < 2; i++) {
			struct spdk_nvme_sgl_descriptor *s = SGL_AT(p, i);

			sgd(&s[0], SPDK_NVME_SGL_TYPE_DATA_BLOCK, 0x20000000, p * PG / 2);
			sgd(&s[1], SPDK_NVME_SGL_TYPE_DATA_BLOCK, 0x30000000, p * PG / 4);
			sgd(&s[2], SPDK_NVME_SGL_TYPE_DATA_BLOCK, 0x40000000, p * PG - p * PG / 2 - p * PG / 4 - i * 512);
		}
	}
	for (i = 0; i < 3; i++) {
		((struct spdk_nvme_dsm_range *)(void *)(mem + 11 * PG))[i] =
			(struct spdk_nvme_dsm_range) { .length = 8, .starting_lba = 100 * i };
	}
	*(struct spdk_nvme_cmd *)(void *)(mem + 12 * PG) = prp(SPDK_NVME_OPC_READ, 0, 0xD00000, 0);
	((struct spdk_nvme_cmd *)(void *)(mem + 12 * PG))->nsid = 7;
	memcpy(page0 + IAU2_REG_DESC_ADDR, &(uint64_t) { (uintptr_t)descs }, 8);
	memcpy(page0 + IAU2_REG_REC_ADDR, &(uint64_t) { (uintptr_t)recs }, 8);
	memcpy(page0 + IAU2_REG_DESC_LINES, &(uint32_t) { IAU2_DESC_LINES }, 4);
	memcpy(page0 + IAU2_REG_REC_LINES, &(uint32_t) { IAU2_REC_LINES }, 4);
	memcpy(page0 + IAU2_REG_CORE_ID, &(uint32_t) { 0 }, 4);
	memcpy(page0 + IAU2_REG_DOORBELL, &z, 8);
	__atomic_store_n((uint64_t *)(page0 + IAU2_REG_REGISTERED), one, __ATOMIC_RELEASE);
	pthread_create(&th[n++], NULL, host, (void *)(uintptr_t)threads);
	pthread_create(&th[n++], NULL, drive_thread, NULL);
	for (i = 0; i < threads; i++) {
		pthread_create(&th[n++], NULL, engine, (void *)(uintptr_t)(i << 8 | passes[threads - 1][i]));
	}
	while (n > 0) {
		pthread_join(th[--n], NULL);
	}
	for (i = 0; i < NIO; i++) {
		CHECK(WANT[i].got == 1);
		bad += WANT[i].notice;
	}
	lines = G.wr.lines;
	/* engine cmds (announced to the drives) = drive cmds (read from the IAU2 queues): NIO plus no resend */
	CHECK(G.sub.cmds == NIO && DV.cmds == NIO && drive_lists(&DV, NQ, 1) == bad && G.a.finish.dropped == 0);
	CHECK(G.sub.admitted == NIO && G.sub.bad == 0 && G.sub.busy_recs == 0 && G.a.drive[1].attached &&
	      DV.by_opc[SPDK_NVME_OPC_FLUSH] > 0 && fin_stored == NIO);
	printf("drive threads=%u slots=%u ios=%u bad_lists=%u list_reads=%llu record_lines=%llu IAU2_DRIVE cmds=%llu\n",
	       threads, slots, NIO, bad, (unsigned long long)drive_lists(&DV, NQ, 0), (unsigned long long)lines,
	       (unsigned long long)DV.cmds);
	iau2_glue_fini(&G);
	free(WANT);
}

/* ---- the host's encodings through the model (12a review cross-check): each descriptor as nvme_iau2.c builds it from
 * stock SPDK's command, with the driver's own functions (spdk_internal/iau2_host.h), admitted, built by the model and
 * its data pointers checked; the built command's opc, nsid, cdw10-15 equal stock SPDK's (a pass-through's whole
 * command, the command id aside) */
static uint8_t xmem[64 * 4096] __attribute__((aligned(4096)));
#define XA(o) ((uint64_t)(uintptr_t)(xmem + (o)))
static struct iau2 XM;
static unsigned xpos;

static const void *
x_host(void *ctx, uint64_t addr, size_t len)
{
	(void)ctx;
	return addr >= XA(0) && addr + len <= XA(sizeof(xmem)) ? (const void *)(uintptr_t)addr : NULL;
}

static void *
x_host_ptr(void *ctx, unsigned core, uint64_t addr, size_t len)
{
	(void)core;
	return (void *)(uintptr_t)x_host(ctx, addr, len);
}

#define XCHECK(c) do { int f_ = fails; CHECK(c); if (fails != f_) { printf("  case %s\n", name); } } while (0)

/* stock command e with a payload of len bytes at buf (a list of nent SGL Data Blocks at buf when nent != 0); want =
 * the op the driver must choose */
static void
x_run(const char *name, struct spdk_nvme_cmd e, uint32_t len, uint64_t buf, uint32_t nent, uint32_t want)
{
	struct spdk_nvme_cmd b, *pt = (struct spdk_nvme_cmd *)(void *)(xmem + 10 * 4096 + (xpos % 64) * 64);
	struct iau2_dptr_io io = { .a = &XM, .drive = 0, .host = x_host };
	struct iau2_rec out[2];
	struct iau2_desc d;
	uint32_t cnt, fl, op;
	uint64_t lba;

	op = iau2_host_op(&e, len, 1, 4096, &lba, &cnt, &fl);
	XCHECK(op == want);
	if (op == IAU2_OP_PASSTHRU) {	/* the request's own command, its data pointer set by the host */
		*pt = e;
		XCHECK(len == 0 || iau2_host_pt_dptr(pt, buf, len, true));
		e = *pt;
		d = (struct iau2_desc) { iau2_host_w0(op, 0, 0, 1, 5, 0), 0, (uintptr_t)pt, 0x1a };
	} else {
		d = (struct iau2_desc) { iau2_host_w0(op, fl | (nent != 0 ? IAU2_F_LIST : 0), 0, cnt, 3, nent), lba, buf,
			0x11
		};
	}
	XCHECK(iau2_admit(&XM, 0, &d, out) == IAU2_A_ADMITTED);
	XCHECK(iau2_announce(&XM, 0) >= 0);
	XCHECK(iau2_drive_read_sq(&XM, 0, xpos % 64, 1, &b) == 1);
	xpos++;
	XCHECK(b.opc == e.opc && b.nsid == e.nsid && b.fuse == 0 && b.cdw10 == e.cdw10 && b.cdw11 == e.cdw11 &&
	       b.cdw12 == e.cdw12 && b.cdw13 == e.cdw13 && b.cdw14 == e.cdw14 && b.cdw15 == e.cdw15);
	if (op == IAU2_OP_PASSTHRU) {
		XCHECK(b.psdt == e.psdt && memcmp(&b.dptr, &e.dptr, sizeof(b.dptr)) == 0);
	}
	XCHECK(iau2_drive_check_dptr(&io, &b, iau2_drive_xfer_len(&b, 4096)) == 0);
}

static void
run_host_xcheck(void)
{
	struct iau2_cfg cfg = { .slots = 64, .cores = 1, .guarantee = 64, .drives = 1, .queues_per_drive = 1,
		       .positions = 64, .host_ptr = x_host_ptr
	};
	struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 4096, .max_blocks = 32, .queues = 1 };
	struct spdk_nvme_sgl_descriptor *l = (void *)(xmem + 8 * 4096);
	struct spdk_nvme_dsm_range *rg = (void *)(xmem + 9 * 4096);
	struct spdk_nvme_cmd e;
	const char *name = "setup";
	unsigned i;

#define XCMD(o, c10, c11, c12) (e = (struct spdk_nvme_cmd) { .opc = (o), .nsid = 1, .cdw10 = (c10), .cdw11 = (c11), \
							      .cdw12 = (c12) })
	XCHECK(iau2_init(&XM, &cfg) == 0 && iau2_drive_attach(&XM, 0, &dc) == 0);
	x_run("flush", XCMD(SPDK_NVME_OPC_FLUSH, 0, 0, 0), 0, 0, 0, IAU2_OP_FLUSH);
	x_run("wzeroes", XCMD(SPDK_NVME_OPC_WRITE_ZEROES, 0x23456789, 1, 7 | SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS), 0, 0,
	      0, IAU2_OP_WRITE_ZEROES);
	x_run("verify", XCMD(SPDK_NVME_OPC_VERIFY, 99, 0, 15 | SPDK_NVME_IO_FLAGS_LIMITED_RETRY), 0, 0, 0,
	      IAU2_OP_VERIFY);
	x_run("compare", XCMD(SPDK_NVME_OPC_COMPARE, 5, 0, 1), 2 * 4096, XA(0x200), 0, IAU2_OP_COMPARE);
	x_run("compare128k", XCMD(SPDK_NVME_OPC_COMPARE, 5, 0, 31), 32 * 4096, XA(0x200), 0, IAU2_OP_COMPARE);
	x_run("read", XCMD(SPDK_NVME_OPC_READ, 0x1000, 0, 7), 8 * 4096, XA(0x1000), 0, IAU2_OP_READ);
	x_run("writefua", XCMD(SPDK_NVME_OPC_WRITE, 3, 0, SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS |
			       SPDK_NVME_IO_FLAGS_LIMITED_RETRY), 4096, XA(0x3000), 0, IAU2_OP_WRITE);
	rg[0] = (struct spdk_nvme_dsm_range) { .starting_lba = 10, .length = 8 };
	rg[1] = (struct spdk_nvme_dsm_range) { .starting_lba = 100, .length = 1 };
	rg[2] = (struct spdk_nvme_dsm_range) { .starting_lba = 7, .length = 64 };
	x_run("dsm", XCMD(SPDK_NVME_OPC_DATASET_MANAGEMENT, 2, 5, 0), 3 * 16, (uintptr_t)rg, 0, IAU2_OP_DSM);
	x_run("dsm256", XCMD(SPDK_NVME_OPC_DATASET_MANAGEMENT, 255, 4, 0), 256 * 16, (uintptr_t)rg, 0, IAU2_OP_DSM);
	l[0] = (struct spdk_nvme_sgl_descriptor) { .address = XA(0x1000), .unkeyed.length = 4096 };
	l[1] = (struct spdk_nvme_sgl_descriptor) { .address = XA(0x5000), .unkeyed.length = 4096 };
	x_run("readv", XCMD(SPDK_NVME_OPC_READ, 77, 0, 1), 2 * 4096, (uintptr_t)l, 2, IAU2_OP_READ);
	x_run("writev", XCMD(SPDK_NVME_OPC_WRITE, 78, 0, 1 | SPDK_NVME_IO_FLAGS_FORCE_UNIT_ACCESS), 2 * 4096,
	      (uintptr_t)l, 2, IAU2_OP_WRITE);
	x_run("comparev", XCMD(SPDK_NVME_OPC_COMPARE, 79, 0, 1), 2 * 4096, (uintptr_t)l, 2, IAU2_OP_COMPARE);
	l[0].unkeyed.length = 508;
	l[1].unkeyed.length = 508;
	l[2] = (struct spdk_nvme_sgl_descriptor) { .address = XA(0x9000), .unkeyed.length = 8192 - 1016 };
	x_run("readv3", XCMD(SPDK_NVME_OPC_READ, 77, 0, 1), 2 * 4096, (uintptr_t)l, 3, IAU2_OP_READ);
	for (i = 0; i < 256; i++) {	/* a full list: 32 blocks in 256 SGEs */
		l[i] = (struct spdk_nvme_sgl_descriptor) { .address = XA(0x10000 + i * 512), .unkeyed.length = 512 };
	}
	x_run("readv256", XCMD(SPDK_NVME_OPC_READ, 7, 0, 31), 32 * 4096, (uintptr_t)l, 256, IAU2_OP_READ);
	/* pass-through: fields the IAU's own build does not carry (a protection bit, deallocate in write zeroes), a
	 * vendor command, three pages (one SGL Data Block) and FN-5: a plain read for another namespace */
	x_run("pt_prinfo", XCMD(SPDK_NVME_OPC_READ, 3, 0, 1 | 1u << 26), 2 * 4096, XA(0x3000), 0, IAU2_OP_PASSTHRU);
	x_run("pt_wz_deac", XCMD(SPDK_NVME_OPC_WRITE_ZEROES, 8, 0, 3 | 1u << 25), 0, 0, 0, IAU2_OP_PASSTHRU);
	XCMD(0xC1, 1, 2, 3);
	e.cdw13 = 4;
	e.cdw14 = 5;
	e.cdw15 = 6;
	x_run("pt_vendor", e, 0, 0, 0, IAU2_OP_PASSTHRU);
	x_run("pt_3pages", XCMD(SPDK_NVME_OPC_READ, 3, 0, 2 | 1u << 26), 3 * 4096, XA(0x5000), 0, IAU2_OP_PASSTHRU);
	XCMD(SPDK_NVME_OPC_READ, 3, 0, 1);
	e.nsid = 2;
	x_run("pt_nsid2", e, 2 * 4096, XA(0x3000), 0, IAU2_OP_PASSTHRU);
#undef XCMD
	printf("host cross-check: %u descriptors through the model\n", xpos);
}

int
main(void)
{
	run_rules();
	run_host_xcheck();
	run_face();
	run_sgl_race();
	run_ops();
	run_threads(1, IAU2_SLOTS);
	run_threads(2, IAU2_SLOTS);
	run_threads(3, IAU2_SLOTS);
	run_threads(2, OUTSTANDING);	/* the exact slot limit */
	run_threads(3, OUTSTANDING);
	if (fails) {
		printf("test_iau2_drive: %d FAILURES\n", fails);
		return 1;
	}
	printf("test_iau2_drive: ALL PASS\n");
	return 0;
}
