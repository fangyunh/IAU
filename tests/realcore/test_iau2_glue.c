/* IAU2 engine glue (spdk/lib/nvmf/vfio_user_iau2.c) against an in-process fake: a host thread writes registration
 * blocks, descriptor lines and doorbells and polls its record rings; a drive thread serves the IAU's queues through
 * iau2_drive_read_sq / iau2_drive_write_cpl, driven by the SQ-doorbell hook; the glue passes run on one thread, then
 * on two. (1) 1,000,000 IOs over 2 cores and 2 drives: every IO's callback record exactly once, the fetched count
 * reported back in full, bad registrations refused and never mapped. (2) a full rejection mailbox and a full control
 * queue stall a core and resume it: nothing lost, nothing repeated. (3) DETACH clears REGISTERED; the core registers
 * again. (4) the trust boundary: a doorbell backwards or beyond the ring, ring address 0 or unaligned, an unmappable ring
 * (write permission asked for the record ring only), a block rewritten without storing 0 first, a core registered on
 * another page, page slots reused; drive ATTACH / DOWN requests. (5) rings dropped mid-traffic (the host's memory goes
 * away without DETACH): the engine never touches them again, the other core loses nothing, the core registers again.
 * (6) a DROP range ends before its hi; a map that cannot be made now is tried again, not refused. (7) the target's
 * queues gate the drive: up only once all its queues are bound, down at a DOWN even with a bring-up pending, its queues
 * reset only when bound anew (else Command Sequence Error, the live queues untouched), no CQ head doorbell while
 * down. (8) a dead drive (D-039): DRIVE_GIVEUP_ALL without re-created queues delivers every callback once, resets
 * nothing, keeps the drive down and quarantines what may be at the drive (freed by its late completion, a decision
 * does not free a held one that may be there); queues re-created, RETRY_ALL or GIVEUP_ALL frees the rest. (10) Task 14d
 * step 2: DETACH and DROP while a core's records wait in its staging line and its finisher-to-writer queue. Tests (1),
 * (2), (3), (5) and (10) also run with 3 roles (cfg.r_thread: submit, finisher and record writer passes, on 3 threads
 * in (1) and (5)), and (1), (5) check at every line the writer stores that the slots of its final records are free in
 * the submit half's view (the glue's line hook). (11) Task 14d step 4: two model instances (see run_instances). (12) its
 * review: the instance of a page-list read's slot (see run_list_inst). (1) runs once more (2 threads) with the glue's
 * CLDEMOTE knob on (PF-1 testbed, IAU2_CLDEMOTE). */
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "spdk/nvme_spec.h"
#include "vfio_user_iau2.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)
#define REQUIRE(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

#define NIO     1000000u
#define CORES   2
#define DRIVES  2
#define QPD     2
#define NQ      (DRIVES * QPD)
#define POS     512
#define OUTSTANDING 512u	/* per core: below the drives' queue room, far below rec_lines - desc_lines */

static uint8_t pages[2][IAU2_BAR0_PAGE_SIZE] __attribute__((aligned(4096)));
static uint8_t descs[CORES][IAU2_DESC_LINES * 64] __attribute__((aligned(64)));
static uint8_t recs[CORES][IAU2_REC_LINES * 64] __attribute__((aligned(64)));
static struct iau2_glue G;
static unsigned map_calls, errs;	/* submit pass only */
static int map_refuse;			/* test (4): 1 refuse the descriptor ring, 2 the record ring; 3 AGAIN */
static int map_write[2];		/* test (4): write flag of the last descriptor / record ring map */
static char last_log[256];
static uint32_t sq_tail[NQ], sq_rung[NQ];	/* hook to drive thread */
static uint32_t cq_head[NQ], cq_rung;		/* completion pass only */
static int stop;
static uint64_t fake_ns;	/* tests (2), (3): 0 = real clock */
static uint8_t seen[NIO];
static unsigned g_roles = 2;	/* glue_up: 3 = cfg.r_thread (Task 14d step 2) */
static uint8_t g_cldemote;	/* run_io: the glue's CLDEMOTE knob (PF-1 testbed, IAU2_CLDEMOTE) */
static uint64_t fin_stored[CORES];	/* line hook: plain final records per core in the lines stored */
static int fin_check;		/* line hook: every final record freed its slot (no timeout, decision or detach in the test) */

static uint64_t
t_now(void *ctx)
{
	struct timespec ts;

	(void)ctx;
	if (fake_ns) {
		return fake_ns;
	}
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000000000u + (uint64_t)ts.tv_nsec;
}

static void *
t_map(void *ctx, void *page_ctx, uint64_t addr, size_t len, int write)
{
	unsigned c;

	(void)ctx;
	(void)page_ctx;
	map_calls++;
	for (c = 0; c < CORES; c++) {
		if (addr == (uintptr_t)descs[c] || addr == (uintptr_t)recs[c]) {
			map_write[addr == (uintptr_t)recs[c]] = write;
		}
	}
	if ((map_refuse == 1 && !write) || (map_refuse == 2 && write)) {
		return NULL;
	}
	if (map_refuse == 3) {
		return IAU2_MAP_AGAIN;
	}
	for (c = 0; c < CORES; c++) {
		if (!write && addr == (uintptr_t)descs[c] && len == sizeof(descs[c])) {
			return descs[c];
		}
		if (write && addr == (uintptr_t)recs[c] && len == sizeof(recs[c])) {
			return recs[c];
		}
	}
	return NULL;
}

static void
t_sq_tail(void *ctx, unsigned q, unsigned tail)
{
	(void)ctx;
	__atomic_store_n(&sq_tail[q], tail, __ATOMIC_RELEASE);
	sq_rung[q]++;
}

static void
t_cq_head(void *ctx, unsigned q, unsigned head)
{
	(void)ctx;
	CHECK(head < POS);
	cq_head[q] = head;
	cq_rung++;
}

static void
t_log(void *ctx, int err, const char *msg)
{
	(void)ctx;
	errs += err != 0;
	snprintf(last_log, sizeof(last_log), "%s", msg);
	if (getenv("IAU2_GLUE_VERBOSE")) {
		printf("%s %s\n", err ? "ERR" : "LOG", msg);
	}
}

/* Frees before lines (Task 14d step 2, design 1.2), on the thread that stores the line: the core's free count published
 * to the submit half covers every final record stored so far (each freed its slot before it was staged) */
static void
t_line(void *ctx, unsigned core, const uint8_t *line)
{
	struct iau2_rec r;
	unsigned i;

	(void)ctx;
	for (i = 0; i < 4 && core < CORES; i++) {
		memcpy(&r, line + 16 * i, 16);
		fin_stored[core] += (r.flags & IAU2_RF_VALID) && !(r.flags & (IAU2_RF_FETCHED | IAU2_RF_EXC)) && r.cb_arg < NIO;
		i += (r.flags & IAU2_RF_EXC) != 0;
	}
	if (fin_check && core < CORES) {
		CHECK(__atomic_load_n(&G.a.finish.freed[core], __ATOMIC_ACQUIRE) >= fin_stored[core]);
	}
}

static const struct iau2_glue_hooks hooks = {
	.now_ns = t_now, .map = t_map, .sq_tail = t_sq_tail, .cq_head = t_cq_head, .log = t_log, .line = t_line,
};

static void
reg_write(unsigned page, unsigned blk, uint64_t desc, uint64_t rec, uint32_t dl, uint32_t rl, uint32_t id)
{
	uint8_t *b = pages[page] + blk * IAU2_REG_STRIDE;
	uint64_t z = 0;

	memcpy(b + IAU2_REG_DESC_ADDR, &desc, 8);
	memcpy(b + IAU2_REG_REC_ADDR, &rec, 8);
	memcpy(b + IAU2_REG_DESC_LINES, &dl, 4);
	memcpy(b + IAU2_REG_REC_LINES, &rl, 4);
	memcpy(b + IAU2_REG_CORE_ID, &id, 4);
	memcpy(b + IAU2_REG_DOORBELL, &z, 8);
	__atomic_store_n((uint64_t *)(b + IAU2_REG_REGISTERED), 1, __ATOMIC_RELEASE);	/* last */
}

static uint64_t
reg_word(unsigned page, unsigned blk, unsigned off)
{
	return __atomic_load_n((uint64_t *)(pages[page] + blk * IAU2_REG_STRIDE + off), __ATOMIC_ACQUIRE);
}

static struct iau2_desc
dsc(uint8_t op, unsigned drive, uint64_t lba, uint64_t buf, uint64_t cb_arg)
{
	struct iau2_desc d = { .w0 = op | (uint64_t)drive << 16 | (uint64_t)(op % 3) << 40, .lba = lba, .buf = buf,
			       .cb_arg = cb_arg };

	return d;
}

/* The host side of one core: descriptor ring, doorbell, record ring. */
struct hcore {
	unsigned core, page;
	uint32_t written;	/* descriptors written (= doorbell after the pad) */
	uint32_t rung;
	uint32_t fetched;	/* lines, from FETCHED records */
	uint32_t idx;		/* record ring line read next */
	uint8_t lap;
	uint32_t outstanding, done, next, end;
	uint32_t retry[OUTSTANDING], nretry;
	uint64_t busy, bad, answers, plain;
	uint64_t bad_args[256], answer_args[256];
};

static int
h_room(const struct hcore *h)
{
	return h->written / 2 - h->fetched < IAU2_DESC_LINES;
}

static void
h_put(struct hcore *h, const struct iau2_desc *d)
{
	memcpy(descs[h->core] + (size_t)(h->written / 2 % IAU2_DESC_LINES) * 64 + h->written % 2 * 32, d, 32);
	h->written++;
}

/* Pad a half line with an empty descriptor, then the doorbell (release: the lines before it). */
static void
h_ring(struct hcore *h)
{
	static const struct iau2_desc empty;

	if (h->written % 2) {
		h_put(h, &empty);
	}
	if (h->written != h->rung) {
		h->rung = h->written;
		__atomic_store_n((uint64_t *)(pages[h->page] + h->core * IAU2_REG_STRIDE + IAU2_REG_DOORBELL),
				 (uint64_t)h->written, __ATOMIC_RELEASE);
	}
}

/* Consume present record lines: position 0 VALID with the expected LAP (one 8-byte acquire load), then positions
 * until one lacks VALID. Returns lines consumed. */
static unsigned
h_poll(struct hcore *h)
{
	unsigned lines = 0, i;

	for (;;) {
		uint8_t *L = recs[h->core] + (size_t)h->idx * 64;
		uint64_t w = __atomic_load_n((uint64_t *)(L + 8), __ATOMIC_ACQUIRE);
		uint8_t f = (uint8_t)(w >> 56);
		struct iau2_rec r;
		struct iau2_exc x;

		if (!(f & IAU2_RF_VALID) || !!(f & IAU2_RF_LAP) != h->lap) {
			return lines;
		}
		for (i = 0; i < 4; i++) {
			memcpy(&r, L + 16 * i, 16);
			if (!(r.flags & IAU2_RF_VALID)) {
				break;
			}
			CHECK(!!(r.flags & IAU2_RF_LAP) == h->lap);
			if (r.flags & IAU2_RF_FETCHED) {
				CHECK((int32_t)(r.cdw0 - h->fetched) >= 0 && r.cdw0 <= h->written / 2);
				h->fetched = r.cdw0;
			} else if (r.flags & IAU2_RF_EXC) {
				REQUIRE(i < 3);
				memcpy(&x, L + 16 * ++i, 16);
				if (x.kind == IAU2_X_BUSY) {
					struct iau2_desc o;

					/* Task 12b: the BUSY names its descriptor's ring position, which no FETCHED count read
					 * so far covers (the host has not reused it) */
					memcpy(&o, descs[h->core] + (size_t)(x.line % IAU2_DESC_LINES) * 64 + x.half * 32, 32);
					CHECK(x.half < 2 && (int32_t)(x.line - h->fetched) >= 0 && o.cb_arg == r.cb_arg);
					REQUIRE(r.cb_arg < NIO && h->nretry < OUTSTANDING);
					h->retry[h->nretry++] = (uint32_t)r.cb_arg;
					h->busy++;
				} else {
					REQUIRE(x.kind == IAU2_X_BAD_DESC && x.slot == IAU2_NONE);	/* else the host would hang */
					h->bad_args[h->bad++ % 256] = r.cb_arg;
				}
				h->outstanding--;
			} else if (r.cb_arg >= NIO) {	/* a control command's answer (test 2) */
				h->answer_args[h->answers++ % 256] = r.cb_arg;
			} else {
				CHECK(r.status == 0 && r.cdw0 == (uint32_t)r.cb_arg * 3);
				CHECK(seen[r.cb_arg]++ == 0);
				h->plain++;
				h->outstanding--;
				h->done++;
			}
		}
		lines++;
		if (++h->idx == IAU2_REC_LINES) {
			h->idx = 0;
			h->lap ^= 1;
		}
	}
}

static struct hcore H[CORES];
#define MARK 0x40000000u	/* lba of descriptors written to dropped rings: the drive must never see one */
static unsigned marker_cmds;	/* drive thread */
static uint32_t rnd_state = 12345;

static uint32_t
rnd(void)
{
	rnd_state = rnd_state * 1103515245u + 12345u;
	return rnd_state >> 8;
}

/* IO ids core x NIO / 2 .. ; drive = id % 2; the drive answers cdw0 = 3 x id (low 32 bits). */
static void *
host(void *arg)
{
	struct iau2_desc d;
	unsigned c, k, i, all = 0;
	uint32_t id;

	(void)arg;
	while (all < CORES) {
		all = 0;
		for (c = 0; c < CORES; c++) {
			struct hcore *h = &H[c];

			k = 1 + rnd() % 7;	/* batch sizes 1 .. 7: odd ones pad */
			for (i = 0; i < k && h->outstanding < OUTSTANDING && h_room(h); i++) {
				if (h->nretry) {
					id = h->retry[--h->nretry];
				} else if (h->next < h->end) {
					id = h->next++;
				} else {
					break;
				}
				d = dsc(IAU2_OP_READ, id % DRIVES, id, 0x100000u + (uint64_t)(id % 64) * 4096, id);
				h_put(h, &d);
				h->outstanding++;
			}
			h_ring(h);
			h_poll(h);
			all += h->done == h->end - c * (NIO / CORES) && h->fetched == h->written / 2;
		}
	}
	__atomic_store_n(&stop, 1, __ATOMIC_RELEASE);
	return NULL;
}

/* One thread for all queues: read what the SQ-doorbell hook announced, complete each in order. */
static void *
drive(void *arg)
{
	static struct spdk_nvme_cmd cmd[POS];
	uint32_t head[NQ] = { 0 }, t, n, j, q;
	struct spdk_nvme_cpl cpl;
	int got;

	(void)arg;
	while (!__atomic_load_n(&stop, __ATOMIC_ACQUIRE)) {
		for (q = 0; q < NQ; q++) {
			t = __atomic_load_n(&sq_tail[q], __ATOMIC_ACQUIRE);
			while (head[q] != t) {
				n = t > head[q] ? t - head[q] : POS - head[q];
				got = iau2_drive_read_sq(&G.a, q, head[q], n, cmd);
				REQUIRE(got == (int)n);
				for (j = 0; j < n; j++) {
					CHECK(cmd[j].opc == SPDK_NVME_OPC_READ && cmd[j].nsid == 1 + q / QPD &&
					      cmd[j].cdw10 % DRIVES == q / QPD);
					marker_cmds += cmd[j].cdw10 >= MARK;
					memset(&cpl, 0, sizeof(cpl));
					cpl.cid = cmd[j].cid;
					cpl.cdw0 = cmd[j].cdw10 * 3;
					cpl.sqid = (uint16_t)q;
					cpl.sqhd = (uint16_t)((head[q] + j + 1) % POS);
					REQUIRE(iau2_drive_write_cpl(&G.a, q, &cpl) == 0);
				}
				head[q] = (head[q] + n) % POS;
			}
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

/* threads engine threads: 1 runs both passes, 2 one each, 3 the 3 roles' passes (the glue set up with g_roles 3) */
static void
engines_start(pthread_t *th, unsigned *n, unsigned threads)
{
	static const unsigned passes[3][3] = {
		{ IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE }, { IAU2_GLUE_SUBMIT, IAU2_GLUE_COMPLETE },
		{ IAU2_GLUE_SUBMIT, IAU2_GLUE_COMPLETE, IAU2_GLUE_WRITE },
	};
	unsigned e;

	for (e = 0; e < threads; e++) {
		pthread_create(&th[(*n)++], NULL, engine, (void *)(uintptr_t)(e << 8 | passes[threads - 1][e]));
	}
}

static uint32_t guar = 256;	/* glue_up's per-core slot guarantee (run_review: 16, slots 64) */

static void
glue_up(uint32_t slots, uint32_t cores, uint32_t drives, uint64_t hold_ns, uint64_t tick_ns)
{
	struct iau2_cfg c = {
		.slots = slots, .cores = cores, .guarantee = guar, .drives = drives, .queues_per_drive = QPD,
		.positions = POS, .hold_ns = hold_ns, .tick_ns = tick_ns, .r_thread = g_roles == 3,
	};
	struct iau2_drive_cfg dc = { .block_size = 4096, .max_blocks = 64, .queues = QPD };
	unsigned d;

	memset(fin_stored, 0, sizeof(fin_stored));

	REQUIRE(iau2_glue_init(&G, &c, &hooks, 0) == 0);
	REQUIRE(iau2_glue_add_page(&G, pages[0], (void *)0x10) == 0 && iau2_glue_add_page(&G, pages[1], (void *)0x11) == 1);
	for (d = 0; d < drives; d++) {
		dc.nsid = 1 + d;
		REQUIRE(iau2_drive_attach(&G.a, d, &dc) == 0);
	}
	memset(pages, 0, sizeof(pages));
	memset(descs, 0, sizeof(descs));
	memset(recs, 0, sizeof(recs));
	memset(sq_tail, 0, sizeof(sq_tail));
	memset(sq_rung, 0, sizeof(sq_rung));
	memset(H, 0, sizeof(H));
	map_calls = errs = cq_rung = 0;
	map_refuse = 0;
	stop = 0;
}

/* (1) 1,000,000 IOs; threads = 1: one engine runs both passes, 2: one pass each, 3: one pass each with 3 roles. */
static void
run_io(unsigned threads)
{
	pthread_t th[5];
	char line[512];
	unsigned c, n = 0, e;
	uint64_t fetched = 0, busy = 0;
	uint32_t i, missing = 0;
	unsigned long long v[12];
	double b;

	g_roles = threads == 3 ? 3 : 2;
	glue_up(IAU2_SLOTS, CORES, DRIVES, 128, 60000000000ull);
	g_roles = 2;
	G.cldemote = g_cldemote;	/* before the engines start, as the target sets it */
	fin_check = 1;
	memset(seen, 0, sizeof(seen));
	/* refused, never mapped: core 1 with a short descriptor ring (page 0), core 0 again (page 1), a core id that is
	 * not its block's (page 1 block 2); accepted: core 0 on page 0, core 1 on page 1 */
	reg_write(0, 1, (uintptr_t)descs[1], (uintptr_t)recs[1], 128, IAU2_REC_LINES, 1);
	reg_write(1, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	reg_write(1, 2, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 5);
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	reg_write(1, 1, (uintptr_t)descs[1], (uintptr_t)recs[1], IAU2_DESC_LINES, IAU2_REC_LINES, 1);
	for (c = 0; c < CORES; c++) {
		H[c].core = c;
		H[c].page = c;
		H[c].next = c * (NIO / CORES);
		H[c].end = (c + 1) * (NIO / CORES);
	}
	pthread_create(&th[n++], NULL, host, NULL);
	pthread_create(&th[n++], NULL, drive, NULL);
	engines_start(th, &n, threads);
	while (n > 0) {
		pthread_join(th[--n], NULL);
	}
	fin_check = 0;
	for (i = 0; i < NIO; i++) {
		missing += seen[i] != 1;
	}
	for (c = 0; c < CORES; c++) {
		fetched += H[c].fetched;
		busy += H[c].busy;
		CHECK(H[c].fetched == H[c].written / 2 && H[c].bad == 0 && H[c].outstanding == 0);
	}
	CHECK(missing == 0);
	CHECK(G.sub.refused == 3 && errs == 3 && map_calls == 4);
	CHECK(G.sub.admitted == NIO && G.sub.busy_recs == busy && G.sub.bad == 0 && G.sub.cmds == NIO);
	CHECK(G.sub.fetched_lines == fetched && G.cpl.cpls == NIO && G.wr.records == NIO + busy);
	CHECK(G.a.finish.dropped == 0 && G.a.finish.quarantined == 0 && G.a.finish.timeouts == 0 && cq_rung > 0);
	CHECK(reg_word(0, 1, IAU2_REG_REGISTERED) == 1);	/* a refused block is left as the host wrote it */
	for (e = 0; e < threads; e++) {
		b = iau2_glue_busy(&G, e);
		CHECK(b > 0 && b <= 1 && iau2_glue_wbusy(&G, e) <= b);
	}
	iau2_glue_evidence(&G, threads, line, sizeof(line));
	CHECK(sscanf(line, "IAU2_ENGINE engines=%llu roles=%llu busy=%lf fetched_lines=%llu admitted=%llu busy_recs=%llu "
		     "bad=%llu cmds=%llu cpls=%llu dropped=%llu records=%llu lines=%llu quarantined=%llu", &v[0], &v[11], &b,
		     &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8], &v[9], &v[10]) == 13);
	CHECK(v[0] == threads && v[11] == (threads == 3 ? 3 : 2) && v[1] == fetched && v[2] == NIO && v[3] == busy &&
	      v[5] == NIO && v[6] == NIO && v[8] == NIO + busy && v[9] == G.wr.lines && v[10] == 0);
	CHECK(strstr(line, " wbusy0=") != NULL && (strstr(line, " wbusy1=") != NULL) == (threads >= 2) &&
	      (strstr(line, " wbusy2=") != NULL) == (threads == 3));
	CHECK(fin_stored[0] + fin_stored[1] == NIO);	/* the line hook saw every final record */
	printf("glue threads=%u cldemote=%u ios=%u busy_recs=%llu fetched_lines=%llu record_lines=%llu sq_doorbells=%u+%u+%u+%u\n%s\n",
	       threads, g_cldemote, NIO, (unsigned long long)busy, (unsigned long long)fetched, (unsigned long long)G.wr.lines,
	       sq_rung[0], sq_rung[1], sq_rung[2], sq_rung[3], line);
	iau2_glue_fini(&G);
}

/* Passes on this thread (fake clock) until neither did work; how many passes worked. */
static unsigned
settle(unsigned passes)
{
	unsigned n = 0;

	for (;;) {
		int w = 0;

		fake_ns += 1000;
		if (passes & IAU2_GLUE_SUBMIT) {
			w |= iau2_glue_submit_pass(&G, fake_ns);
		}
		if (passes & IAU2_GLUE_COMPLETE) {
			w |= iau2_glue_complete_pass(&G, fake_ns);
		}
		if ((passes & IAU2_GLUE_COMPLETE) && G.a.cfg.r_thread) {	/* 3 roles: the writer after the finisher */
			w |= iau2_glue_write_pass(&G, fake_ns);
		}
		if (!w) {
			return n;
		}
		n++;
	}
}

/* (2) 40 bad descriptors, 80 ABORTs, 40 bad: the mailbox (16) stalls the core at the 17th, the control queue (64) at
 * the 65th ABORT; each time it resumes at that descriptor. Every rejection and every answer once, in order. */
static void
run_mailbox(void)
{
	struct hcore *h = &H[0];
	struct iau2_desc d;
	uint32_t i, nb = 0, na = 0;
	uint64_t lines0;

	glue_up(1024, 1, 1, 0, 0);
	fake_ns = 1;
	h->core = 0;
	h->page = 0;
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	for (i = 0; i < 160; i++) {
		d = i < 40 || i >= 120 ? dsc(0x7F, 0, i, 0, NIO + i) : dsc(IAU2_OP_ABORT, 0, 0, 2 * NIO + i, 0xAB);
		h_put(h, &d);
	}
	h_ring(h);
	settle(IAU2_GLUE_SUBMIT);
	CHECK(G.sub.bad == IAU2_REJ_N && G.sub.fetched_lines == IAU2_REJ_N / 2 && G.core[0].half == 0);
	settle(IAU2_GLUE_COMPLETE);	/* drains the mailbox, no fetch: the core stays at the 17th */
	settle(IAU2_GLUE_SUBMIT);
	CHECK(G.sub.bad == 2 * IAU2_REJ_N && G.sub.fetched_lines == IAU2_REJ_N);
	settle(IAU2_GLUE_COMPLETE);
	settle(IAU2_GLUE_SUBMIT);	/* 8 bad left, then ABORTs until the control queue is full */
	CHECK(G.sub.bad == 40 && G.a.submit.ctl_pushed == IAU2_CTL_N && G.sub.fetched_lines == (40 + IAU2_CTL_N) / 2);
	lines0 = G.wr.lines;
	settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
	CHECK(G.wr.lines > lines0);
	while (h_poll(h)) {
	}
	CHECK(G.sub.bad == 80 && G.a.submit.ctl_pushed == 80 && G.sub.fetched_lines == 80 && G.sub.admitted == 0);
	CHECK(h->bad == 80 && h->answers == 80 && h->fetched == 80);
	for (i = 0; i < 160; i++) {
		if (i < 40 || i >= 120) {
			CHECK(h->bad_args[nb++] == NIO + i);
		} else {
			CHECK(h->answer_args[na++] == 2 * NIO + i);
		}
	}
	CHECK(G.wr.records == 160 && errs == 0);

	/* (3) DETACH: REGISTERED back to 0, the rings forgotten; then the core registers again with fresh rings */
	d = dsc(IAU2_OP_DETACH, 0, 0, 0, 0);
	h_put(h, &d);
	d = dsc(0x7F, 0, 0, 0, NIO + 999);	/* after the DETACH: never served */
	h_put(h, &d);
	h_ring(h);
	settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
	CHECK(reg_word(0, 0, IAU2_REG_REGISTERED) == 0 && G.core[0].state == IAU2_GC_FREE && G.active == 0);
	CHECK(G.sub.bad == 80 && G.a.submit.ctl_pushed == 81 && G.a.finish.ctl_taken == 81);
	memset(descs, 0, sizeof(descs));
	memset(recs, 0, sizeof(recs));
	memset(h, 0, sizeof(*h));
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	d = dsc(0x7F, 0, 0, 0, NIO + 7);
	h_put(h, &d);
	h_ring(h);
	settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
	while (h_poll(h)) {
	}
	CHECK(h->bad == 1 && h->bad_args[0] == NIO + 7 && h->fetched == 1 && h->idx >= 1 && map_calls == 4 && errs == 0);
	fake_ns = 0;
	iau2_glue_fini(&G);
}

static void
reg_clear(unsigned page, unsigned blk)
{
	__atomic_store_n((uint64_t *)(pages[page] + blk * IAU2_REG_STRIDE + IAU2_REG_REGISTERED), 0, __ATOMIC_RELEASE);
}

/* (4) the trust boundary, one thread, fake clock */
static void
run_trust(void)
{
	struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 4096, .max_blocks = 64, .queues = QPD };
	struct iau2_glue_req r = { .kind = IAU2_GR_ATTACH };
	struct hcore *h = &H[0];
	struct iau2_rec out[2];
	struct iau2_desc d;
	unsigned i, e0, m0;
	int p;

	glue_up(1024, CORES, 1, 0, 0);
	fake_ns = 1;
	/* ring address 0, unaligned ring: refused, never mapped */
	reg_write(0, 0, 0, (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	reg_write(0, 1, (uintptr_t)descs[1] + 8, (uintptr_t)recs[1], IAU2_DESC_LINES, IAU2_REC_LINES, 1);
	settle(IAU2_GLUE_SUBMIT);
	CHECK(G.sub.refused == 2 && map_calls == 0 && G.active == 0 && errs == 2);
	/* the descriptor ring, then the record ring cannot be mapped: refused; write permission for the record ring only */
	reg_clear(0, 0);
	reg_clear(0, 1);
	settle(IAU2_GLUE_SUBMIT);
	map_refuse = 1;
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	settle(IAU2_GLUE_SUBMIT);
	CHECK(G.sub.refused == 3 && map_calls == 1 && G.active == 0 && strstr(last_log, "not mappable") != NULL);
	reg_clear(0, 0);
	settle(IAU2_GLUE_SUBMIT);
	map_refuse = 2;
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	settle(IAU2_GLUE_SUBMIT);
	CHECK(G.sub.refused == 4 && map_calls == 3 && G.active == 0 && map_write[0] == 0 && map_write[1] == 1);
	reg_clear(0, 0);
	settle(IAU2_GLUE_SUBMIT);
	map_refuse = 0;
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	reg_write(0, 1, (uintptr_t)descs[1], (uintptr_t)recs[1], IAU2_DESC_LINES, IAU2_REC_LINES, 1);
	settle(IAU2_GLUE_SUBMIT);
	CHECK(G.sub.refused == 4 && map_calls == 7 && G.active == 3 && errs == 4);

	/* doorbell backwards (below the fetched lines), then beyond the ring: the core stalls, logged once */
	h->core = 0;
	h->page = 0;
	for (i = 0; i < 4; i++) {
		d = dsc(0x7F, 0, i, 0, NIO + i);
		h_put(h, &d);
	}
	h_ring(h);
	settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
	while (h_poll(h)) {
	}
	CHECK(h->bad == 4 && G.core[0].fetched == 2 && h->fetched == 2);
	e0 = errs;
	__atomic_store_n((uint64_t *)(pages[0] + IAU2_REG_DOORBELL), 2, __ATOMIC_RELEASE);
	settle(IAU2_GLUE_SUBMIT);
	settle(IAU2_GLUE_SUBMIT);
	CHECK(errs == e0 + 1 && strstr(last_log, "outside [fetched, fetched + 256]") != NULL && G.core[0].fetched == 2);
	__atomic_store_n((uint64_t *)(pages[0] + IAU2_REG_STRIDE + IAU2_REG_DOORBELL), 2 * 300, __ATOMIC_RELEASE);
	settle(IAU2_GLUE_SUBMIT);
	CHECK(errs == e0 + 2 && strstr(last_log, "core 1 doorbell 600") != NULL && G.core[1].fetched == 0);
	CHECK(G.sub.fetched_lines == 2 && G.sub.bad == 4);

	/* core 0's block rewritten without storing 0 first: its rings dropped, REGISTERED left as written and the block
	 * refused until it reads 0; descriptors written there are never fetched */
	__atomic_store_n((uint64_t *)(pages[0] + IAU2_REG_DOORBELL), 4, __ATOMIC_RELEASE);
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[1], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
	CHECK(G.sub.refused == 5 && G.core[0].state == IAU2_GC_FREE && reg_word(0, 0, IAU2_REG_REGISTERED) == 1);
	CHECK(G.active == 2 && strstr(last_log, "block rewritten: left as written") != NULL);
	memset(h, 0, sizeof(*h));
	d = dsc(0x7F, 0, 0, 0, NIO + 50);
	h_put(h, &d);
	h_ring(h);
	settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
	CHECK(G.sub.bad == 4 && G.sub.fetched_lines == 2);
	reg_clear(0, 0);
	settle(IAU2_GLUE_SUBMIT);
	m0 = map_calls;
	memset(recs[0], 0, sizeof(recs[0]));
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	memset(h, 0, sizeof(*h));
	h_put(h, &d);
	h_ring(h);
	settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
	while (h_poll(h)) {
	}
	CHECK(map_calls == m0 + 2 && G.active == 3 && h->bad == 1 && h->bad_args[0] == NIO + 50);

	/* a core registered on page 0 is refused on page 1 (already registered), checked again once it is free: it
	 * registers there without the host storing 0 */
	reg_write(1, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	settle(IAU2_GLUE_SUBMIT);
	CHECK(G.sub.refused == 6 && strstr(last_log, "core already registered") != NULL && G.core[0].page == 0);
	d = dsc(IAU2_OP_DETACH, 0, 0, 0, 0);
	h_put(h, &d);
	h_ring(h);
	settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
	settle(IAU2_GLUE_SUBMIT);
	CHECK(reg_word(0, 0, IAU2_REG_REGISTERED) == 0 && G.core[0].state == IAU2_GC_ACTIVE && G.core[0].page == 1);

	/* page slots: a page with a registered core is retired but kept until the core is gone (a DROP of the page),
	 * then freed and reused; a retired page is not scanned; 64 slots */
	CHECK(iau2_glue_remove_page(&G, 1) == 0 && G.page[1].dead && G.page[1].live);
	r.kind = IAU2_GR_DROP;
	r.ctx = (void *)0x11;	/* page 1's */
	CHECK(iau2_glue_call(&G, &r, 0) == 1 && G.core[0].state == IAU2_GC_DROPPED && G.core[0].rec == NULL);
	settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
	settle(IAU2_GLUE_SUBMIT);
	CHECK(G.core[0].state == IAU2_GC_FREE && reg_word(1, 0, IAU2_REG_REGISTERED) == 0);	/* same rings: cleared */
	CHECK(iau2_glue_remove_page(&G, 1) == 1 && !G.page[1].live);
	m0 = map_calls;
	reg_write(1, 3, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 3);
	settle(IAU2_GLUE_SUBMIT);
	CHECK(map_calls == m0 && G.page[1].seen == 0);
	CHECK(iau2_glue_add_page(&G, pages[1], (void *)0x12) == 1 && G.page[1].ctx == (void *)0x12);
	for (i = 2; i < IAU2_GLUE_MAX_PAGES; i++) {
		CHECK(iau2_glue_add_page(&G, pages[1], (void *)0x13) == (int)i);
	}
	CHECK(iau2_glue_add_page(&G, pages[1], (void *)0x13) == -ENOSPC);

	/* ATTACH the same configuration again: 0; another: -EEXIST; no such drive: -EINVAL. DOWN: intake answers busy
	 * (Namespace Not Ready) and nothing is announced */
	r.kind = IAU2_GR_ATTACH;
	r.drive = 0;
	r.dc = dc;
	CHECK(iau2_glue_call(&G, &r, 0) == 0);
	r.dc.max_blocks = 32;
	CHECK(iau2_glue_call(&G, &r, 0) == -EEXIST);
	r.drive = 5;
	CHECK(iau2_glue_call(&G, &r, 0) == -EINVAL);
	r.drive = 0;
	r.dc = dc;
	r.queue = QPD;	/* no such queue of the drive */
	CHECK(iau2_glue_call(&G, &r, 0) == -EINVAL);
	r.queue = 0;
	r.kind = IAU2_GR_DOWN;
	r.drive = 0;
	CHECK(iau2_glue_call(&G, &r, 0) == 0 && G.a.drive[0].up == 0);
	d = dsc(IAU2_OP_READ, 0, 0, 4096, 1);
	p = iau2_admit(&G.a, 1, &d, out);
	CHECK(p == IAU2_A_BUSY && out[0].status == (SPDK_NVME_SC_NAMESPACE_NOT_READY << 1));
	fake_ns = 0;
	iau2_glue_fini(&G);
}

/* (5) the host thread: core 0 runs NIO / 2 IOs; core 1's memory goes away mid-traffic (a DROP from this thread while
 * the engines run), then it registers again on the same block and runs DROP_M more */
#define DROP_K 60000u
#define DROP_M 20000u
static void *
host_drop(void *arg)
{
	struct iau2_glue_req r = { .kind = IAU2_GR_DROP };
	unsigned engines = (unsigned)(uintptr_t)arg, c, k, i, phase = 0;
	struct iau2_desc d;
	uint64_t t0 = t_now(NULL);
	uint32_t id;

	for (;;) {
		for (c = 0; c < CORES; c++) {
			struct hcore *h = &H[c];

			if (c == 1 && phase == 1) {
				continue;	/* gone */
			}
			k = 1 + rnd() % 7;
			for (i = 0; i < k && h->outstanding < OUTSTANDING && h_room(h); i++) {
				if (h->nretry) {	/* BUSY records: sent again */
					id = h->retry[--h->nretry];
				} else if (h->next < h->end) {
					id = h->next++;
				} else {
					break;
				}
				d = dsc(IAU2_OP_READ, id % DRIVES, id, 0x100000u + (uint64_t)(id % 64) * 4096, id);
				h_put(h, &d);
				h->outstanding++;
			}
			h_ring(h);
			h_poll(h);
		}
		if (phase == 0 && H[1].done >= DROP_K / 2) {
			r.lo = (uintptr_t)recs[1];
			r.hi = r.lo + sizeof(recs[1]);	/* [lo, hi) */
			CHECK(iau2_glue_call(&G, &r, engines) == 1);
			memset(recs[1], 0x5A, sizeof(recs[1]));	/* the memory is someone else's now */
			for (i = 0; i < 8; i++) {	/* and a stale doorbell over it: never fetched */
				d = dsc(IAU2_OP_READ, i % DRIVES, MARK + i, 0x100000u, NIO - 1);
				h_put(&H[1], &d);
			}
			h_ring(&H[1]);
			phase = 1;
		}
		if (phase == 1 && H[0].done == NIO / 2 && reg_word(1, 1, IAU2_REG_REGISTERED) == 0) {
			for (i = 0; i < sizeof(recs[1]) && recs[1][i] == 0x5A; i++) {
			}
			CHECK(i == sizeof(recs[1]));	/* nothing stored into the dropped record ring */
			memset(descs[1], 0, sizeof(descs[1]));
			memset(recs[1], 0, sizeof(recs[1]));
			memset(&H[1], 0, sizeof(H[1]));
			H[1].core = 1;
			H[1].page = 1;
			H[1].next = NIO / 2 + DROP_K;
			H[1].end = NIO / 2 + DROP_K + DROP_M;
			reg_write(1, 1, (uintptr_t)descs[1], (uintptr_t)recs[1], IAU2_DESC_LINES, IAU2_REC_LINES, 1);
			phase = 2;
		}
		if (phase == 2 && H[1].done == DROP_M && H[1].outstanding == 0 && H[1].nretry == 0) {
			break;
		}
		if (t_now(NULL) - t0 > 60000000000ull) {
			printf("stuck: phase %u core0 done %u out %u core1 done %u out %u reg %llu state %u ctl %u/%u\n",
			       phase, H[0].done, H[0].outstanding, H[1].done, H[1].outstanding,
			       (unsigned long long)reg_word(1, 1, IAU2_REG_REGISTERED), G.core[1].state,
			       __atomic_load_n(&G.a.finish.ctl_taken, __ATOMIC_RELAXED), G.a.submit.ctl_pushed);
			REQUIRE(0);
		}
	}
	__atomic_store_n(&stop, 1, __ATOMIC_RELEASE);
	return NULL;
}

static void
run_drop(unsigned threads)
{
	pthread_t th[5];
	unsigned n = 0;
	uint32_t i, missing = 0, twice = 0;

	g_roles = threads == 3 ? 3 : 2;
	glue_up(IAU2_SLOTS, CORES, DRIVES, 128, 60000000000ull);
	g_roles = 2;
	fin_check = 1;
	memset(seen, 0, sizeof(seen));
	marker_cmds = 0;
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	reg_write(1, 1, (uintptr_t)descs[1], (uintptr_t)recs[1], IAU2_DESC_LINES, IAU2_REC_LINES, 1);
	H[0].core = 0;
	H[0].page = 0;
	H[0].end = NIO / 2;
	H[1].core = 1;
	H[1].page = 1;
	H[1].next = NIO / 2;
	H[1].end = NIO / 2 + DROP_K;
	pthread_create(&th[n++], NULL, host_drop, (void *)(uintptr_t)threads);
	pthread_create(&th[n++], NULL, drive, NULL);
	engines_start(th, &n, threads);
	while (n > 0) {
		pthread_join(th[--n], NULL);
	}
	fin_check = 0;
	for (i = 0; i < NIO / 2; i++) {
		missing += seen[i] != 1;
	}
	for (i = NIO / 2; i < NIO / 2 + DROP_K; i++) {
		twice += seen[i] > 1;	/* orphans: at most once */
	}
	for (i = NIO / 2 + DROP_K; i < NIO / 2 + DROP_K + DROP_M; i++) {
		missing += seen[i] != 1;
	}
	CHECK(missing == 0 && twice == 0 && marker_cmds == 0 && H[0].outstanding == 0);
	CHECK(G.sub.refused == 0 && errs == 1 && G.a.finish.dropped == 0 && G.a.finish.quarantined == 0);
	CHECK(G.core[1].state == IAU2_GC_ACTIVE && G.active == 3);
	printf("glue drop threads=%u core0_ios=%u core1_before=%u core1_after=%u\n", threads, NIO / 2, DROP_K, DROP_M);
	iau2_glue_fini(&G);
}

/* (6) DROP ranges are [lo, hi) (T9 review M2); a map hook that cannot map now (AGAIN) is not a refusal (I4) */
static void
run_drop_range(void)
{
	struct iau2_glue_req r = { .kind = IAU2_GR_DROP };

	glue_up(1024, CORES, 1, 0, 0);
	fake_ns = 1;
	map_refuse = 3;
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	iau2_glue_submit_pass(&G, fake_ns += 1000);
	CHECK(G.core[0].state == IAU2_GC_FREE && G.sub.refused == 0 && errs == 0 && !(G.page[0].seen & 1));
	map_refuse = 0;
	iau2_glue_submit_pass(&G, fake_ns += 1000);	/* the next scan maps it, no 0 stored by the host */
	CHECK(G.core[0].state == IAU2_GC_ACTIVE && G.sub.refused == 0);
	reg_write(0, 1, (uintptr_t)descs[1], (uintptr_t)recs[1], IAU2_DESC_LINES, IAU2_REC_LINES, 1);
	settle(IAU2_GLUE_SUBMIT);
	CHECK(G.active == 3 && (uintptr_t)recs[1] == (uintptr_t)recs[0] + sizeof(recs[0]));
	/* a DMA region that ends where core 1's record ring starts: only core 0's ring lies in it */
	r.lo = (uintptr_t)recs[0];
	r.hi = r.lo + sizeof(recs[0]);
	CHECK(iau2_glue_call(&G, &r, 0) == 1 && G.core[0].state == IAU2_GC_DROPPED && G.core[1].state == IAU2_GC_ACTIVE);
	r.lo = r.hi = (uintptr_t)recs[1];	/* empty */
	CHECK(iau2_glue_call(&G, &r, 0) == 0 && G.core[1].state == IAU2_GC_ACTIVE);
	fake_ns = 0;
	iau2_glue_fini(&G);
}

/* (7) helpers: control descriptors executed, their answers collected (hold 0: every line due at once) */
static uint16_t ans_status[8];
static uint32_t ans_cdw0[8];
static uint8_t fin[64], ntc[64];	/* (8): final records and TIMEOUT notices per IO (cb_arg < 64) */
static uint16_t fin_st[64];
static uint32_t ntc_slot[64];

static void
ctl_settle(void)
{
	uint8_t line[64];
	struct iau2_rec r;
	unsigned i, more = 1;

	while (more) {
		more = iau2_control_poll(&G.a, fake_ns, 64) != 0;
		while (iau2_line_ready(&G.a, 0, fake_ns, line) >= 0) {
			more = 1;
			for (i = 0; i < 4; i++) {
				memcpy(&r, line + 16 * i, 16);
				if ((r.flags & IAU2_RF_VALID) && !(r.flags & (IAU2_RF_FETCHED | IAU2_RF_EXC)) && r.cb_arg >= 0xA0 &&
				    r.cb_arg < 0xA8) {
					ans_status[r.cb_arg - 0xA0] = r.status;
					ans_cdw0[r.cb_arg - 0xA0] = r.cdw0;
				} else if ((r.flags & IAU2_RF_VALID) && !(r.flags & (IAU2_RF_FETCHED | IAU2_RF_EXC)) && r.cb_arg < 64) {
					fin[r.cb_arg]++;
					fin_st[r.cb_arg] = r.status;
				} else if ((r.flags & IAU2_RF_EXC) && i < 3 && r.cb_arg < 64) {
					struct iau2_exc x;

					memcpy(&x, line + 16 * (i + 1), 16);
					ntc[r.cb_arg] += x.kind == IAU2_X_TIMEOUT;
					ntc_slot[r.cb_arg] = x.slot;
				}
				i += (r.flags & IAU2_RF_EXC) != 0;
			}
		}
	}
}

static void
ctl(uint8_t op, unsigned k)
{
	struct iau2_desc d = dsc(op, 0, 0, 0xA0 + k, 0);
	struct iau2_rec out[2];

	ans_status[k] = 0xFFFF;
	CHECK(iau2_admit(&G.a, 0, &d, out) == IAU2_A_CONTROL);
	ctl_settle();
	CHECK(ans_status[k] != 0xFFFF);
}

/* (7) the target's queues gate the drive (T9 review I1, M3) */
static void
run_gate(void)
{
	struct iau2_cfg c = { .slots = 64, .cores = 1, .drives = 1, .queues_per_drive = QPD, .positions = POS };
	struct iau2_glue_req r = { .kind = IAU2_GR_ATTACH,
				   .dc = { .nsid = 1, .block_size = 4096, .max_blocks = 64, .queues = QPD } };
	struct iau2_glue_req dn = { .kind = IAU2_GR_DOWN };
	const uint16_t seq_err = SPDK_NVME_SC_COMMAND_SEQUENCE_ERROR << 1 | 1 << 15;
	struct iau2 *a = &G.a;
	struct spdk_nvme_cmd cmd[4];
	struct spdk_nvme_cpl cpl;
	struct iau2_rec out[2];
	struct iau2_desc d;
	unsigned i, rung;

	REQUIRE(iau2_glue_init(&G, &c, &hooks, 0) == 0);
	memset(sq_rung, 0, sizeof(sq_rung));
	cq_rung = 0;
	fake_ns = 1;
	/* I1: one queue bound: attached but not up, nothing appended; both: up */
	r.queue = 0;
	CHECK(iau2_glue_call(&G, &r, 0) == 0 && a->drive[0].attached && a->drive[0].up == 0);
	d = dsc(IAU2_OP_READ, 0, 1, 0x100000, 1);
	CHECK(iau2_admit(a, 0, &d, out) == IAU2_A_BUSY && a->submit.appended[0] + a->submit.appended[1] == 0);
	r.queue = 1;
	CHECK(iau2_glue_call(&G, &r, 0) == 0 && a->drive[0].up == 1 && a->drive[0].gate == IAU2_GATE_RUN);
	for (i = 0; i < 4; i++) {
		d = dsc(IAU2_OP_READ, 0, i, 0x100000, 10 + i);
		CHECK(iau2_admit(a, 0, &d, out) == IAU2_A_ADMITTED);
	}
	CHECK(a->submit.appended[0] == 2 && a->submit.appended[1] == 2);
	iau2_glue_submit_pass(&G, fake_ns += 1000);
	CHECK(sq_rung[0] == 1 && sq_rung[1] == 1);
	CHECK(iau2_drive_read_sq(a, 0, 0, 2, cmd) == 2 && iau2_drive_read_sq(a, 1, 0, 2, cmd + 2) == 2);
	memset(&cpl, 0, sizeof(cpl));
	cpl.cid = cmd[0].cid;
	cpl.sqhd = 1;
	CHECK(iau2_drive_write_cpl(a, 0, &cpl) == 0);
	iau2_glue_complete_pass(&G, fake_ns += 1000);
	CHECK(cq_rung == 1);	/* up: the CQ head doorbell */

	/* M3: a RETRY_ALL on queues never re-created: Command Sequence Error, the live queue's words untouched */
	ctl(IAU2_OP_DRIVE_DOWN, 0);
	ctl(IAU2_OP_DRIVE_RETRY_ALL, 1);
	CHECK(ans_status[0] == 0 && ans_status[1] == seq_err && a->face[0].read_upto == 2 && a->face[0].cq_written == 1);
	CHECK(a->submit.appended[0] == 2 && a->drive[0].up == 0);

	/* a queue unbound: down, no CQ head doorbell; one queue bound again is not enough */
	dn.drive = 0;
	CHECK(iau2_glue_call(&G, &dn, 0) == 0 && a->drive[0].gate == IAU2_GATE_DOWN);
	cpl.cid = cmd[1].cid;
	cpl.sqhd = 2;
	CHECK(iau2_drive_write_cpl(a, 0, &cpl) == 0);
	rung = cq_rung;
	iau2_glue_complete_pass(&G, fake_ns += 1000);
	CHECK(cq_rung == rung);
	r.queue = 0;
	CHECK(iau2_glue_call(&G, &r, 0) == 0 && a->drive[0].gate == IAU2_GATE_DOWN);
	ctl(IAU2_OP_DRIVE_RETRY_ALL, 2);
	CHECK(ans_status[2] == seq_err && a->face[0].read_upto == 2);
	/* both bound anew: fresh; RETRY_ALL resets them and resends the three at the drive; then up */
	r.queue = 1;
	CHECK(iau2_glue_call(&G, &r, 0) == 0 && a->drive[0].gate == IAU2_GATE_FRESH && a->drive[0].up == 0);
	ctl(IAU2_OP_DRIVE_RETRY_ALL, 3);
	CHECK(ans_status[3] == 0 && ans_cdw0[3] == 3 && a->face[0].read_upto == 0 && a->face[1].read_upto == 0);
	CHECK(iau2_requeue_poll(a) > 0 && a->drive[0].gate == IAU2_GATE_RUN && a->drive[0].up == 1);
	CHECK(a->submit.appended[0] + a->submit.appended[1] == 3 && iau2_announce(a, 0) >= 0);
	ctl(IAU2_OP_DRIVE_DOWN, 4);
	ctl(IAU2_OP_DRIVE_RETRY_ALL, 5);	/* the same set again: no second reset */
	CHECK(ans_status[5] == seq_err && a->face[0].read_upto == 0);

	/* M3: a bring-up pending in the requeue ring when a queue goes away: the drive stays down, nothing re-appended */
	CHECK(iau2_glue_call(&G, &dn, 0) == 0);
	for (r.queue = 0; r.queue < QPD; r.queue++) {
		CHECK(iau2_glue_call(&G, &r, 0) == 0);
	}
	CHECK(a->drive[0].gate == IAU2_GATE_FRESH);
	ctl(IAU2_OP_DRIVE_RETRY_ALL, 6);
	CHECK(ans_status[6] == 0 && ans_cdw0[6] == 3);
	CHECK(iau2_glue_call(&G, &dn, 0) == 0);	/* before the submit half took the reset and the bring-up */
	iau2_requeue_poll(a);
	CHECK(a->drive[0].up == 0 && a->drive[0].gate == IAU2_GATE_DOWN && iau2_announce(a, 0) < 0 && iau2_announce(a, 1) < 0);
	CHECK(a->submit.appended[0] + a->submit.appended[1] == 0);
	d = dsc(IAU2_OP_READ, 0, 1, 0x100000, 20);
	CHECK(iau2_admit(a, 0, &d, out) == IAU2_A_BUSY);
	fake_ns = 0;
	iau2_glue_fini(&G);
}

/* (8) a dead drive (D-039) */
static void
dead_attach(struct iau2_glue_req *r)
{
	for (r->queue = 0; r->queue < QPD; r->queue++) {
		CHECK(iau2_glue_call(&G, r, 0) == 0);
	}
}

static void
dead_io(unsigned id, int ok)
{
	struct iau2_desc d = dsc(IAU2_OP_READ, 0, id, 0x100000, id);
	struct iau2_rec out[2];

	CHECK(iau2_admit(&G.a, 0, &d, out) == (ok ? IAU2_A_ADMITTED : IAU2_A_BUSY));
}

/* the drive reads its queues' announced positions once, then answers the IO with callback argument id */
static struct spdk_nvme_cmd dead_sq[QPD][16];

static void
dead_read(void)
{
	unsigned q;

	for (q = 0; q < QPD; q++) {
		CHECK(iau2_drive_read_sq(&G.a, q, 0, 16, dead_sq[q]) > 0);
	}
}

static void
dead_cpl(unsigned id)
{
	struct spdk_nvme_cmd *cmd;
	struct spdk_nvme_cpl cpl;
	unsigned q, i;

	for (q = 0; q < QPD; q++) {
		for (i = 0, cmd = dead_sq[q]; i < 16; i++) {
			if (cmd[i].opc != 0 && G.a.sl[cmd[i].cid].ret.cb_arg == id && G.a.sl[cmd[i].cid].in_use) {
				memset(&cpl, 0, sizeof(cpl));
				cpl.cid = cmd[i].cid;
				CHECK(iau2_drive_write_cpl(&G.a, q, &cpl) == 0);
				CHECK(iau2_finish_poll(&G.a, q, fake_ns) == 1);
				return;
			}
		}
	}
	CHECK(!"no such IO at the drive");
}

static void
dead_decide(uint32_t slot, uint16_t status)
{
	struct iau2_desc d = { .w0 = IAU2_OP_GIVEUP | (uint64_t)status << 24, .lba = slot };
	struct iau2_rec out[2];

	CHECK(iau2_admit(&G.a, 0, &d, out) == IAU2_A_CONTROL);
	ctl_settle();
}

static void
run_dead(void)
{
	struct iau2_cfg c = { .slots = 64, .cores = 1, .drives = 1, .queues_per_drive = QPD, .positions = POS,
			      .tick_ns = 4000 };	/* the floor at 64 slots */
	struct iau2_glue_req r = { .kind = IAU2_GR_ATTACH,
				   .dc = { .nsid = 1, .block_size = 4096, .max_blocks = 64, .queues = QPD } };
	struct iau2_glue_req dn = { .kind = IAU2_GR_DOWN };
	const uint16_t st = SPDK_NVME_SC_INTERNAL_DEVICE_ERROR << 1;
	struct iau2 *a = &G.a;
	struct iau2_desc d;
	struct iau2_rec out[2];
	unsigned i;

	fake_ns = 1;
	REQUIRE(iau2_glue_init(&G, &c, &hooks, 0) == 0);
	memset(fin, 0, sizeof(fin));
	memset(ntc, 0, sizeof(ntc));
	dead_attach(&r);
	/* IOs 0, 1 time out at the drive (notices), 2-7 at the drive, 8, 9 never announced (the drive went down first) */
	dead_io(0, 1);
	dead_io(1, 1);
	iau2_glue_submit_pass(&G, fake_ns);
	fake_ns += 12000;	/* three ticks */
	CHECK(iau2_watchdog(a, fake_ns, 64) == 2);
	ctl_settle();
	CHECK(ntc[0] == 1 && ntc[1] == 1);
	for (i = 2; i < 8; i++) {
		dead_io(i, 1);
	}
	iau2_glue_submit_pass(&G, fake_ns);
	dead_read();
	dead_io(8, 1);
	dead_io(9, 1);
	CHECK(iau2_glue_call(&G, &dn, 0) == 0);	/* a queue deleted, never created again */
	ctl(IAU2_OP_DRIVE_DOWN, 0);
	d = dsc(IAU2_OP_DRIVE_GIVEUP_ALL, 0, 0, 0xA1, 0);
	d.w0 |= (uint64_t)st << 24;
	ans_status[1] = 0xFFFF;
	CHECK(iau2_admit(a, 0, &d, out) == IAU2_A_CONTROL);
	ctl_settle();
	/* every callback once with the given status; nothing reset; the drive down; at the drive: quarantined (6) or
	 * held for the decision (the two noticed); never announced: freed */
	CHECK(ans_status[1] == 0 && ans_cdw0[1] == 10);
	for (i = 0; i < 10; i++) {
		CHECK(fin[i] == 1 && fin_st[i] == st);
	}
	CHECK(a->finish.quarantined == 6 && iau2_core_in_use(a, 0) == 8 && a->drive[0].up == 0);
	CHECK(a->submit.announced[0] + a->submit.announced[1] == 8 && a->finish.down[0] == 1);
	dead_io(10, 0);	/* still down */
	/* a held one that may be at the drive: the decision quarantines it; the other's late completion comes first, then
	 * its decision frees it; an at-drive one's late completion frees it; no callback twice */
	dead_decide(ntc_slot[0], st);
	CHECK(a->finish.quarantined == 7 && iau2_core_in_use(a, 0) == 8);
	dead_cpl(1);
	dead_decide(ntc_slot[1], st);
	CHECK(iau2_core_in_use(a, 0) == 7);
	dead_cpl(2);
	CHECK(a->finish.quarantined == 6 && iau2_core_in_use(a, 0) == 6 && a->finish.dropped == 0);
	ctl_settle();
	for (i = 0; i < 10; i++) {
		CHECK(fin[i] == 1);
	}
	/* queues created again, RETRY_ALL: the quarantined freed at the reset, nothing resent, the drive up */
	dead_attach(&r);
	ctl(IAU2_OP_DRIVE_RETRY_ALL, 2);
	CHECK(ans_status[2] == 0 && ans_cdw0[2] == 0 && a->finish.quarantined == 0 && iau2_core_in_use(a, 0) == 0);
	iau2_requeue_poll(a);
	CHECK(a->drive[0].up == 1 && a->drive[0].gate == IAU2_GATE_RUN);
	/* again, freed by a GIVEUP_ALL of the re-created queues instead (no DRIVE_DOWN between: the drive stayed down) */
	dead_io(11, 1);
	dead_io(12, 1);
	iau2_glue_submit_pass(&G, fake_ns);
	CHECK(iau2_glue_call(&G, &dn, 0) == 0);
	ctl(IAU2_OP_DRIVE_DOWN, 3);
	ctl(IAU2_OP_DRIVE_GIVEUP_ALL, 4);
	CHECK(ans_status[4] == 0 && ans_cdw0[4] == 2 && fin[11] == 1 && fin[12] == 1 && a->finish.quarantined == 2);
	dead_attach(&r);
	ctl(IAU2_OP_DRIVE_GIVEUP_ALL, 5);
	CHECK(ans_status[5] == 0 && ans_cdw0[5] == 0 && a->finish.quarantined == 0 && iau2_core_in_use(a, 0) == 0);
	iau2_requeue_poll(a);
	CHECK(a->drive[0].up == 1 && fin[11] == 1 && fin[12] == 1 && a->finish.dropped == 0);
	fake_ns = 0;
	iau2_glue_fini(&G);
}

/* (9) Task 14c review fixes: the watchdog's reservation, the sweep period, the cached doorbell, late cores / drives */
static void
fill_line(unsigned core, uint64_t tag)
{
	struct iau2_desc d;
	struct iau2_rec out[2];
	unsigned i;

	for (i = 0; i < 4; i++) {	/* four control answers fill the staging line */
		d = dsc(IAU2_OP_ABORT, 0, 0, tag + i, 0xAB);
		CHECK(iau2_admit(&G.a, core, &d, out) == IAU2_A_CONTROL);
	}
	iau2_control_poll(&G.a, fake_ns, 64);
	CHECK(G.a.stage[core].n == 4);
}

/* TIMEOUT notices in the first lines of core c's record ring */
static unsigned
timeouts_in(unsigned c, unsigned lines)
{
	unsigned l, i, n = 0;
	struct iau2_rec r;
	struct iau2_exc x;

	for (l = 0; l < lines; l++) {
		for (i = 0; i < 3; i++) {
			memcpy(&r, recs[c] + l * 64 + 16 * i, 16);
			memcpy(&x, recs[c] + l * 64 + 16 * (i + 1), 16);
			n += (r.flags & IAU2_RF_VALID) && (r.flags & IAU2_RF_EXC) && x.kind == IAU2_X_TIMEOUT;
			i += (r.flags & IAU2_RF_EXC) != 0;
		}
	}
	return n;
}

static void
run_review(void)
{
	struct iau2_cfg c = { .slots = 64, .cores = CORES, .drives = 2, .queues_per_drive = QPD, .positions = POS,
			      .tick_ns = 1000 };
	struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 4096, .max_blocks = 64, .queues = QPD };
	struct iau2_glue_req r = { .kind = IAU2_GR_ATTACH, .dc = { .nsid = 2, .block_size = 4096, .max_blocks = 64,
								  .queues = QPD } };
	struct spdk_nvme_cmd cmd[4];
	struct spdk_nvme_cpl cpl;
	struct iau2_rec out[2];
	struct iau2_desc d;
	struct hcore *h;
	unsigned i, j, slots;

	/* (b) the sweep period: tick / 16 for every slot count up to 64, tick * 4 / slots beyond; a tiny tick is raised */
	for (j = 0; j < 4; j++) {
		slots = (unsigned[]){ 32, 64, 128, 256 }[j];
		c.slots = slots;
		c.tick_ns = 160000;
		fake_ns = 1;
		REQUIRE(iau2_glue_init(&G, &c, &hooks, 0) == 0);
		CHECK(G.cpl.wd_period == 160000u * 64 / (slots > 64 ? slots : 64) / 16 && G.a.cfg.tick_ns == 160000);
		iau2_glue_fini(&G);
	}
	/* Task 14d: the floor is 4 us per sweep call (a rotation within a quarter tick while a pass takes under 1 us);
	 * a tick at or above it is kept */
	for (j = 0; j < 4; j++) {
		slots = (unsigned[]){ 64, 100, 256, IAU2_SLOTS }[j];
		c.slots = slots;
		c.tick_ns = 100;
		last_log[0] = '\0';
		REQUIRE(iau2_glue_init(&G, &c, &hooks, 0) == 0);
		CHECK(G.a.cfg.tick_ns == 4000ull * ((slots + 63) / 64) && strstr(last_log, "tick raised") != NULL);
		CHECK(G.cpl.wd_period == G.a.cfg.tick_ns * 64 / (slots > 64 ? slots : 64) / 16);
		iau2_glue_fini(&G);
		c.tick_ns = 4000ull * ((slots + 63) / 64);
		last_log[0] = '\0';
		REQUIRE(iau2_glue_init(&G, &c, &hooks, 0) == 0);
		CHECK(G.a.cfg.tick_ns == c.tick_ns && last_log[0] == '\0');
		iau2_glue_fini(&G);
	}

	/* (a) core 1's IO times out while core 0's and core 1's staging lines are full: the sweep stops at the slot, core
	 * 0's line goes out first and its watchdog call stops at the same slot again (zero slots visited); the call made
	 * after core 1's line must still run and stage the TIMEOUT, in the line after core 1's full one */
	c.slots = 64;
	c.tick_ns = 4000;	/* the floor at 64 slots */
	guar = 16;
	glue_up(64, CORES, 1, 0, 4000);
	guar = 256;
	fake_ns = 1;
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	reg_write(0, 1, (uintptr_t)descs[1], (uintptr_t)recs[1], IAU2_DESC_LINES, IAU2_REC_LINES, 1);
	settle(IAU2_GLUE_SUBMIT);
	CHECK(G.active == 3);
	d = dsc(IAU2_OP_READ, 0, 7, 0x100000, 7);
	for (i = 0; i < 5; i++) {	/* slots below the IO's: the sweep passes them, then stops at the IO's */
		CHECK(iau2_admit(&G.a, 0, &d, out) == IAU2_A_ADMITTED);
	}
	CHECK(iau2_admit(&G.a, 1, &d, out) == IAU2_A_ADMITTED);
	iau2_glue_submit_pass(&G, fake_ns);
	fake_ns = 14000;	/* three ticks past the stamp 0 the IOs got (the tick moves only in the watchdog): they time out */
	fill_line(0, 0x5000);
	fill_line(1, 0x6000);
	G.cpl.wd_due = 0;
	iau2_glue_complete_pass(&G, fake_ns);
	CHECK(timeouts_in(1, 2) >= 1);
	fake_ns = 0;
	iau2_glue_fini(&G);

	/* (c) the cached doorbell: 8 lines rung, the first pass takes 4 and keeps the reading (4 left); one more line rung;
	 * the second pass takes 4 from the old reading, the third reads again and takes the ninth */
	glue_up(1024, 1, 1, 0, 0);
	fake_ns = 1;
	h = &H[0];
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	settle(IAU2_GLUE_SUBMIT);
	for (i = 0; i < 16; i++) {
		d = dsc(0x7F, 0, i, 0, NIO + i);
		h_put(h, &d);
	}
	h_ring(h);
	iau2_glue_submit_pass(&G, fake_ns += 1000);
	CHECK(G.core[0].fetched == 4 && G.core[0].db == 16);
	d = dsc(0x7F, 0, 16, 0, NIO + 16);
	h_put(h, &d);
	d = dsc(0x7F, 0, 17, 0, NIO + 17);
	h_put(h, &d);
	h_ring(h);
	iau2_glue_submit_pass(&G, fake_ns += 1000);
	CHECK(G.core[0].fetched == 8 && G.core[0].db == 16);	/* still the old reading: left was 4 */
	settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
	while (h_poll(h)) {
	}
	CHECK(G.core[0].fetched == 9 && G.core[0].db == 18 && h->bad == 18 && h->fetched == 9);
	fake_ns = 0;
	iau2_glue_fini(&G);

	/* (d) a core registered, and a drive attached, after the passes started */
	c.slots = 64;
	c.tick_ns = 0;
	fake_ns = 1;
	REQUIRE(iau2_glue_init(&G, &c, &hooks, 0) == 0);
	REQUIRE(iau2_glue_add_page(&G, pages[0], (void *)0x10) == 0 && iau2_glue_add_page(&G, pages[1], (void *)0x11) == 1);
	REQUIRE(iau2_drive_attach(&G.a, 0, &dc) == 0);
	memset(pages, 0, sizeof(pages));
	memset(descs, 0, sizeof(descs));
	memset(recs, 0, sizeof(recs));
	memset(sq_tail, 0, sizeof(sq_tail));
	memset(H, 0, sizeof(H));
	memset(seen, 0, sizeof(seen));
	map_calls = errs = cq_rung = 0;
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
	CHECK(G.active == 1 && G.live == 1 && G.a.drives_hi == 1);
	reg_write(1, 1, (uintptr_t)descs[1], (uintptr_t)recs[1], IAU2_DESC_LINES, IAU2_REC_LINES, 1);
	r.drive = 1;
	for (i = 0; i < QPD; i++) {
		r.queue = i;
		CHECK(iau2_glue_call(&G, &r, 0) == 0);
	}
	CHECK(G.a.drives_hi == 2);
	h = &H[1];
	h->core = 1;
	h->page = 1;
	d = dsc(IAU2_OP_READ, 1, 9, 0x100000, 9);	/* core 1, drive 1 */
	h_put(h, &d);
	h_ring(h);
	settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
	CHECK(G.active == 3 && G.a.submit.announced[QPD] + G.a.submit.announced[QPD + 1] == 1);
	for (i = QPD; i < 2 * QPD; i++) {
		if (iau2_drive_read_sq(&G.a, i, 0, 1, cmd) == 1) {
			memset(&cpl, 0, sizeof(cpl));
			cpl.cid = cmd[0].cid;
			cpl.cdw0 = cmd[0].cdw10 * 3;
			cpl.sqhd = 1;
			CHECK(iau2_drive_write_cpl(&G.a, i, &cpl) == 0);
		}
	}
	settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
	while (h_poll(h)) {
	}
	CHECK(h->done == 1 && seen[9] == 1);
	fake_ns = 0;
	iau2_glue_fini(&G);
}

/* Task 14d work-time busy: a scripted clock (each pass reads it at its start and end) */
static uint64_t clk[32];
static unsigned clk_n;

static uint64_t
t_script(void *ctx)
{
	(void)ctx;
	return clk[clk_n++];
}

/* passes of the given durations back to back on engine e; work[i]: a request is waiting, so the pass does work */
static void
script_passes(unsigned e, const uint64_t *dur, const int *work, unsigned n)
{
	uint64_t t = clk_n ? clk[clk_n - 1] : 1000;
	unsigned i, k = clk_n;

	for (i = 0; i < n; i++) {
		clk[k + 2 * i] = t;
		clk[k + 2 * i + 1] = t += dur[i];
	}
	for (i = 0; i < n; i++) {
		if (work[i]) {
			G.req = (struct iau2_glue_req) { .kind = 0 };	/* answered -EINVAL: a pass with work */
			G.req_seq++;
		}
		CHECK(iau2_glue_run(&G, e, IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE) == work[i]);
	}
}

/* busy counts a pass with work whole; wbusy counts only its time beyond the shortest empty pass, over the same window */
static void
run_wbusy(void)
{
	struct iau2_cfg c = { .slots = 64, .cores = 1 };
	struct iau2_glue_hooks h = { .now_ns = t_script };
	static const uint64_t d1[5] = { 100, 120, 400, 1100, 100 }, d2[2] = { 300, 500 }, d3[2] = { 100, 50 };
	static const int w1[5] = { 0, 0, 1, 1, 0 }, w2[2] = { 1, 1 }, w3[2] = { 0, 1 };
	char line[512];

	clk_n = 0;
	REQUIRE(iau2_glue_init(&G, &c, &h, 0) == 0);
	script_passes(0, d1, w1, 5);
	CHECK(iau2_glue_busy(&G, 0) == 1500.0 / 1820 && iau2_glue_wbusy(&G, 0) == (1500.0 - 2 * 100) / 1820);
	script_passes(1, d2, w2, 2);	/* no empty pass: wbusy = busy */
	CHECK(iau2_glue_busy(&G, 1) == 1.0 && iau2_glue_wbusy(&G, 1) == 1.0);
	iau2_glue_evidence(&G, 2, line, sizeof(line));
	CHECK(strstr(line, " busy=1.000 ") != NULL && strstr(line, " wbusy0=0.714 wbusy1=1.000") != NULL);
	iau2_glue_evidence(&G, 1, line, sizeof(line));
	CHECK(strstr(line, " busy=0.824 ") != NULL && strstr(line, " wbusy0=0.714") != NULL && strstr(line, "wbusy1") == NULL);
	iau2_glue_fini(&G);
	clk_n = 0;
	REQUIRE(iau2_glue_init(&G, &c, &h, 0) == 0);
	script_passes(0, d3, w3, 2);	/* work shorter than the empty pass: 0, not negative */
	CHECK(iau2_glue_busy(&G, 0) == 50.0 / 150 && iau2_glue_wbusy(&G, 0) == 0.0);
	iau2_glue_fini(&G);
}

/* (10) the drive, one step on this thread: every announced command read and completed (cdw0 = 3 x its lba) */
static uint32_t step_head[NQ];

static void
drive_step(void)
{
	static struct spdk_nvme_cmd cmd[POS];
	struct spdk_nvme_cpl cpl;
	uint32_t q, t, n, j;

	for (q = 0; q < NQ; q++) {
		for (t = sq_tail[q]; step_head[q] != t; step_head[q] = (step_head[q] + n) % POS) {
			n = t > step_head[q] ? t - step_head[q] : POS - step_head[q];
			REQUIRE(iau2_drive_read_sq(&G.a, q, step_head[q], n, cmd) == (int)n);
			for (j = 0; j < n; j++) {
				memset(&cpl, 0, sizeof(cpl));
				cpl.cid = cmd[j].cid;
				cpl.cdw0 = cmd[j].cdw10 * 3;
				cpl.sqhd = (uint16_t)((step_head[q] + j + 1) % POS);
				REQUIRE(iau2_drive_write_cpl(&G.a, q, &cpl) == 0);
			}
		}
	}
}

/* (10) one read on each core (core 1's id c1), admitted, completed, and its record taken by the finisher */
static void
mid_io(uint32_t id0, uint32_t c1)
{
	struct iau2_desc d = dsc(IAU2_OP_READ, 0, id0, 0x100000, id0);

	h_put(&H[0], &d);
	H[0].outstanding++;
	d = dsc(IAU2_OP_READ, 0, c1, 0x100000, c1);
	h_put(&H[1], &d);
	H[1].outstanding++;
	h_ring(&H[0]);
	h_ring(&H[1]);
	settle(IAU2_GLUE_SUBMIT);
	drive_step();
	iau2_glue_complete_pass(&G, fake_ns += 1000);
}

/* (10) Task 14d step 2: DETACH (k = 0) and DROP (k = 1) of core 1 while two of its records wait (a 1 ms hold after a
 * first record, which goes at once: no line is due): the first staged with the FETCHED count, the second in its
 * finisher-to-writer queue (3 roles; 2 roles: also staged). None is stored, nothing goes into its rings afterwards,
 * core 0 loses nothing, and core 1 registers again: its first line at ring line 0, lap 0, with the new IO only. */
static void
run_midline(unsigned roles)
{
	struct iau2_glue_req r = { .kind = IAU2_GR_DROP, .ctx = (void *)0x11 };
	struct iau2_desc d = dsc(IAU2_OP_DETACH, 0, 0, 0, 0);
	static uint8_t snap[IAU2_REC_LINES * 64];
	uint32_t k, i, id = 0, c1 = 1000;

	g_roles = roles;
	glue_up(1024, CORES, 1, 1000000, 0);
	g_roles = 2;
	fake_ns = 1;
	memset(seen, 0, 2048);
	memset(step_head, 0, sizeof(step_head));
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	H[0].core = 0;
	H[0].page = 0;
	for (k = 0; k < 2; k++) {
		memset(descs[1], 0, sizeof(descs[1]));
		memset(recs[1], 0, sizeof(recs[1]));
		memset(&H[1], 0, sizeof(H[1]));
		H[1].core = 1;
		H[1].page = 1;
		reg_write(1, 1, (uintptr_t)descs[1], (uintptr_t)recs[1], IAU2_DESC_LINES, IAU2_REC_LINES, 1);
		settle(IAU2_GLUE_SUBMIT);
		CHECK(G.active == 3);
		mid_io(id++, c1++);	/* the first records: sent at once, then the send rule holds the next */
		settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
		CHECK(G.a.stage[1].n == 0 && G.wr.lines >= 2 * (k + 1));
		mid_io(id++, c1++);
		if (roles == 3) {	/* the writer stages the first with the count; the second stays in the queue */
			iau2_glue_write_pass(&G, fake_ns += 1000);
		}
		mid_io(id++, c1++);
		CHECK(G.a.stage[1].n == (roles == 3 ? 2 : 3) && G.a.fq_pushed[1] - G.a.fq_taken[1] == (roles == 3));
		memcpy(snap, recs[1], sizeof(snap));
		if (k == 0) {
			h_put(&H[1], &d);
			h_ring(&H[1]);
		} else {
			CHECK(iau2_glue_call(&G, &r, 0) == 1 && G.core[1].state == IAU2_GC_DROPPED);
			memset(recs[1], 0x5A, sizeof(recs[1]));	/* the memory is someone else's now */
		}
		settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
		CHECK(reg_word(1, 1, IAU2_REG_REGISTERED) == 0 && G.core[1].state == IAU2_GC_FREE && G.active == 1);
		CHECK(!G.a.finish.detached[1] && G.a.stage[1].n == 0 && G.a.fq_pushed[1] == G.a.fq_taken[1]);
		for (i = 0; i < sizeof(recs[1]) && recs[1][i] == (k ? 0x5A : snap[i]); i++) {
		}
		CHECK(i == sizeof(recs[1]));	/* no line of the held records stored, nor any after */
		fake_ns += 2000000;	/* core 0's held lines due */
		settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
		while (h_poll(&H[0])) {
		}
		CHECK(H[0].done == id && H[0].outstanding == 0);
	}
	/* core 1 again: line 0, lap 0, only the new IO (its old ones were orphans: never reported) */
	memset(descs[1], 0, sizeof(descs[1]));
	memset(recs[1], 0, sizeof(recs[1]));
	memset(&H[1], 0, sizeof(H[1]));
	H[1].core = 1;
	H[1].page = 1;
	reg_write(1, 1, (uintptr_t)descs[1], (uintptr_t)recs[1], IAU2_DESC_LINES, IAU2_REC_LINES, 1);
	settle(IAU2_GLUE_SUBMIT);
	mid_io(id++, c1++);
	settle(IAU2_GLUE_SUBMIT | IAU2_GLUE_COMPLETE);
	while (h_poll(&H[1])) {
	}
	CHECK(H[1].done == 1 && H[1].idx == 1 && seen[c1 - 1] == 1 && H[1].outstanding == 0);
	for (i = 1000; i < c1 - 1; i++) {
		CHECK(seen[i] == 0);
	}
	CHECK(G.a.finish.dropped == 0 && iau2_core_in_use(&G.a, 1) == 0);
	printf("glue midline roles=%u: DETACH and DROP with records staged%s, none stored\n", roles,
	       roles == 3 ? " and queued" : "");
	fake_ns = 0;
	iau2_glue_fini(&G);
}

/* (11) Task 14d step 4: two instances (I[0] cores and drives = 0 mod 2, I[1] = 1 mod 2) over the same two pages.
 * Each registers, maps and refuses only its own blocks (another instance's block is never scanned: not in its seen
 * mask, never mapped, never refused there); it announces only its own drives' commands (a command admitted to another
 * instance's drive in its model stays unannounced); ATTACH and DOWN reach the drive's instance alone, DROP every
 * instance; the summed IAU2_ENGINE line adds them up. */
static struct iau2_glue I[2];
static unsigned inst_maps[2], inst_tails[2];

static void *
t_map_inst(void *ctx, void *page_ctx, uint64_t addr, size_t len, int write)
{
	inst_maps[(struct iau2_glue *)ctx == &I[1]]++;
	return t_map(ctx, page_ctx, addr, len, write);
}

static void
t_sq_tail_inst(void *ctx, unsigned q, unsigned tail)
{
	(void)q;
	(void)tail;
	inst_tails[(struct iau2_glue *)ctx == &I[1]]++;
}

static void
run_instances(void)
{
	struct iau2_cfg c = { .slots = 64, .cores = 4, .drives = 2, .queues_per_drive = QPD, .positions = POS };
	struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 4096, .max_blocks = 64, .queues = QPD };
	struct iau2_glue *const gs[2] = { &I[0], &I[1] };
	struct iau2_glue_req r = { .kind = IAU2_GR_ATTACH, .drive = 1, .queue = 0, .dc = dc };
	struct iau2_desc d = dsc(IAU2_OP_READ, 1, 7, 0x100000, 7);
	struct iau2_rec out[2];
	char line[512];
	unsigned i, k;

	memset(pages, 0, sizeof(pages));
	memset(inst_maps, 0, sizeof(inst_maps));
	memset(inst_tails, 0, sizeof(inst_tails));
	errs = 0;
	for (i = 0; i < 2; i++) {
		struct iau2_glue_hooks h = { .now_ns = t_now, .map = t_map_inst, .sq_tail = t_sq_tail_inst, .log = t_log,
					     .ctx = &I[i] };

		REQUIRE(iau2_glue_init(&I[i], &c, &h, 0) == 0 && I[i].inst == 0 && I[i].ninst == 1);
		I[i].inst = (uint8_t)i;
		I[i].ninst = 2;
		REQUIRE(iau2_glue_add_page(&I[i], pages[0], (void *)0x10) == 0 &&
			iau2_glue_add_page(&I[i], pages[1], (void *)0x11) == 1);
	}
	reg_write(0, 0, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 0);
	reg_write(1, 1, (uintptr_t)descs[1], (uintptr_t)recs[1], IAU2_DESC_LINES, IAU2_REC_LINES, 1);
	reg_write(0, 3, (uintptr_t)descs[0], (uintptr_t)recs[0], IAU2_DESC_LINES, IAU2_REC_LINES, 9);	/* bad: id 9 */
	for (k = 0; k < 3; k++) {
		for (i = 0; i < 2; i++) {
			iau2_glue_submit_pass(&I[i], t_now(NULL));
		}
	}
	CHECK(I[0].core[0].state == IAU2_GC_ACTIVE && I[0].core[1].state == IAU2_GC_FREE && I[0].active == 1);
	CHECK(I[1].core[1].state == IAU2_GC_ACTIVE && I[1].core[0].state == IAU2_GC_FREE && I[1].active == 2);
	CHECK(I[0].page[0].seen == 1 && I[0].page[1].seen == 0 && I[1].page[0].seen == 1u << 3 && I[1].page[1].seen == 2);
	CHECK(inst_maps[0] == 2 && inst_maps[1] == 2);	/* each its own core's two rings */
	CHECK(I[0].sub.refused == 0 && I[1].sub.refused == 1 && errs == 1);	/* block 3 is instance 1's to refuse */
	/* ATTACH and DOWN on the drive's instance; drive 0 attached directly in instance 0, and (bogus) in instance 0 a
	 * command for drive 1: its walk skips drive 1, so nothing is announced there */
	REQUIRE(iau2_drive_attach(&I[0].a, 0, &dc) == 0);
	CHECK(iau2_glue_call_inst(gs, 2, &r, 0) == 0 && I[1].a.drive[1].attached && !I[0].a.drive[1].attached);
	r.queue = 1;
	CHECK(iau2_glue_call_inst(gs, 2, &r, 0) == 0 && I[1].a.drive[1].up == 1);
	REQUIRE(iau2_drive_attach(&I[0].a, 1, &dc) == 0);
	CHECK(iau2_admit(&I[0].a, 0, &d, out) == IAU2_A_ADMITTED);
	d.w0 &= ~(0x7Full << 16);	/* the same IO for drive 0: instance 0's own */
	CHECK(iau2_admit(&I[0].a, 0, &d, out) == IAU2_A_ADMITTED);
	iau2_glue_submit_pass(&I[0], t_now(NULL));
	CHECK(inst_tails[0] == 1 && I[0].sub.cmds == 1 && I[0].a.submit.announced[2] + I[0].a.submit.announced[3] == 0);
	r = (struct iau2_glue_req) { .kind = IAU2_GR_DOWN, .drive = 1 };
	CHECK(iau2_glue_call_inst(gs, 2, &r, 0) == 0 && I[1].a.drive[1].up == 0 && I[0].a.drive[1].up == 1);
	/* DROP: page 0's cores, page 1's, then a range over both record rings: every instance */
	r = (struct iau2_glue_req) { .kind = IAU2_GR_DROP, .ctx = (void *)0x10 };
	CHECK(iau2_glue_call_inst(gs, 2, &r, 0) == 1 && I[0].core[0].state == IAU2_GC_DROPPED &&
	      I[1].core[1].state == IAU2_GC_ACTIVE);
	r = (struct iau2_glue_req) { .kind = IAU2_GR_DROP, .lo = (uintptr_t)recs[0], .hi = (uintptr_t)recs[1] + 64 };
	CHECK(iau2_glue_call_inst(gs, 2, &r, 0) == 1 && r.rc == 1 && I[1].core[1].state == IAU2_GC_DROPPED);
	iau2_glue_evidence_all((const struct iau2_glue *const *)gs, 2, 2, line, sizeof(line));
	CHECK(strncmp(line, "IAU2_ENGINE engines=4 roles=2 ", 30) == 0 && strstr(line, " cmds=1 ") != NULL &&
	      strstr(line, " wbusy3=") != NULL && strstr(line, " instances=2") != NULL);
	iau2_glue_evidence(&I[0], 2, line, sizeof(line));
	CHECK(strstr(line, " engines=2 ") != NULL && strstr(line, "wbusy2") == NULL && strstr(line, "instances") == NULL);
	printf("glue instances: blocks, maps, refusals, announces and requests per instance (m = 2)\n");
	iau2_glue_fini(&I[0]);
	iau2_glue_fini(&I[1]);
	memset(pages, 0, sizeof(pages));
}

/* (12) Task 14d step 4 review, finding 4: the target's page-list read (iau2_win_map()) finds slot s's instance by the
 * endpoint's drives (iau2_glue_list_inst): an endpoint may own drives in two instances (a host controller made again
 * gets a new number), so another instance's slot s with a stale drive must not win: a slot free there, one quarantined
 * at a drive that went down (its endpoint left it), one at a drive never attached there, one at a drive not the
 * endpoint's */
static void
set_slot(unsigned i, unsigned s, uint8_t in_use, uint8_t drive)
{
	I[i].a.sl[s].ret.drive = drive;
	__atomic_store_n(&I[i].a.sl[s].in_use, in_use, __ATOMIC_RELEASE);
}

static void
run_list_inst(void)
{
	struct iau2_cfg c = { .slots = 64, .cores = 4, .drives = 4, .queues_per_drive = QPD, .positions = POS };
	struct iau2_drive_cfg dc = { .nsid = 1, .block_size = 4096, .max_blocks = 64, .queues = QPD };
	struct iau2_glue_hooks h = { .now_ns = t_now, .map = t_map, .log = t_log };
	struct iau2_glue *const gs[2] = { &I[0], &I[1] };
	struct iau2_glue_req r = { .kind = IAU2_GR_ATTACH, .dc = dc };
	unsigned i, d = 9, q;

	for (i = 0; i < 2; i++) {
		REQUIRE(iau2_glue_init(&I[i], &c, &h, 0) == 0);
		I[i].inst = (uint8_t)i;
		I[i].ninst = 2;
	}
	for (r.drive = 0; r.drive < 2; r.drive++) {	/* drives 0 and 1 bound in their instances */
		for (q = 0; q < QPD; q++) {
			r.queue = q;
			REQUIRE(iau2_glue_call_inst(gs, 2, &r, 0) == 0);
		}
	}
	REQUIRE(I[0].a.drive[0].gate == IAU2_GATE_RUN && I[1].a.drive[1].gate == IAU2_GATE_RUN);
	/* slot 5: instance 0's quarantined at drive 0, which then goes down; instance 1's in use at drive 1 */
	set_slot(0, 5, 1, 0);
	set_slot(1, 5, 1, 1);
	r = (struct iau2_glue_req) { .kind = IAU2_GR_DOWN, .drive = 0 };
	REQUIRE(iau2_glue_call_inst(gs, 2, &r, 0) == 0 && I[0].a.drive[0].gate == IAU2_GATE_DOWN);
	CHECK(iau2_glue_list_inst(gs, 2, 5, 3, &d) == 1 && d == 1);
	/* drive 0 bound anew (FRESH: not down); slot 6 free in instance 0 with a stale drive 0 */
	r = (struct iau2_glue_req) { .kind = IAU2_GR_ATTACH, .drive = 0, .dc = dc };
	for (q = 0; q < QPD; q++) {
		r.queue = q;
		REQUIRE(iau2_glue_call_inst(gs, 2, &r, 0) == 0);
	}
	REQUIRE(I[0].a.drive[0].gate == IAU2_GATE_FRESH);
	set_slot(0, 6, 0, 0);
	set_slot(1, 6, 1, 1);
	CHECK(iau2_glue_list_inst(gs, 2, 6, 3, &d) == 1 && d == 1);
	/* slot 7: instance 0's at drive 2 (the endpoint's number, never attached in instance 0) */
	set_slot(0, 7, 1, 2);
	set_slot(1, 7, 1, 1);
	CHECK(iau2_glue_list_inst(gs, 2, 7, 6, &d) == 1 && d == 1);
	/* slot 8: instance 0's at drive 0, not the endpoint's; instance 1's free: none. Slot 9 at drive 0: instance 0 */
	set_slot(0, 8, 1, 0);
	CHECK(iau2_glue_list_inst(gs, 2, 8, 2, &d) == -1);
	set_slot(0, 9, 1, 0);
	CHECK(iau2_glue_list_inst(gs, 2, 9, 1, &d) == 0 && d == 0);
	CHECK(iau2_glue_list_inst(gs, 2, 64, 3, &d) == -1);	/* beyond the slots */
	printf("glue list instance: free, quarantined at a down drive, never attached, not the endpoint's (m = 2)\n");
	for (i = 0; i < 2; i++) {
		for (q = 5; q < 10; q++) {
			set_slot(i, q, 0, 0);
		}
		iau2_glue_fini(&I[i]);
	}
}

int
main(void)
{
	struct iau2_cfg c = { .slots = 64, .cores = 1 };
	struct iau2_glue_hooks noclock = { .map = t_map };

	CHECK(iau2_glue_init(&G, &c, &noclock, 0) == -EINVAL);
	c.cores = 0;
	CHECK(iau2_glue_init(&G, &c, &hooks, 0) == -EINVAL);
	run_mailbox();
	g_roles = 3;
	run_mailbox();
	g_roles = 2;
	run_trust();
	run_drop(1);
	run_drop(2);
	run_drop(3);
	run_drop_range();
	run_gate();
	run_dead();
	run_review();
	run_wbusy();
	run_midline(2);
	run_midline(3);
	run_instances();
	run_list_inst();
	run_io(1);
	run_io(2);
	run_io(3);
	g_cldemote = 1;	/* (1) again with CLDEMOTE after every record line store: the same records, exactly once */
	run_io(2);
	g_cldemote = 0;
	if (fails) {
		printf("test_iau2_glue: %d FAILURES\n", fails);
		return 1;
	}
	printf("test_iau2_glue: ALL PASS\n");
	return 0;
}
