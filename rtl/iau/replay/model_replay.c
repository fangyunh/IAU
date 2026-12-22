/* model_replay.c: trace replay on the testbed C model (plan Task 22): model_replay <trace> <out>
 * Links spdk/lib/nvmf/vfio_user_iau2_core.c unchanged and plays the testbed glue's roles around it: per core a descriptor
 * ring fed by DESC / CTL events and a doorbell (DB pads a half line with op 0, as the bench core and the driver), the glue's
 * fetch (both halves of each rung line through iau2_admit, a BUSY's exc.line / half from the ring position, rejections
 * through iau2_reject_push, AGAIN / a full mailbox resumed in the next round, DETACH ends the core's service), and per queue
 * a drive that reads (SQRD, LIST) and completes (CPL) only when the trace says so. Trace format and outputs:
 * rtl/iau/replay/cmp_replay.py. host_ptr answers from MEM events (exact address, 64 bytes; NULL otherwise).
 * After every event but DESC, MEM and CTL (memory writes only) the model runs to idle, one round being: the glue's fetch of
 * every core (step 0), then plan Task 22's order: iau2_announce per queue, iau2_finish_poll per queue, iau2_control_poll until
 * 0, iau2_watchdog with the full budget, iau2_cq_doorbell + _done per queue, iau2_requeue_poll, iau2_line_ready per core;
 * rounds repeat until one changes nothing. The room cache (D-RC-1: not in the RTL) is refreshed from the live heads before
 * every fetch and requeue poll, so a queue pick sees live room as the RTL's does. ATTACH is iau2_drive_attach (gate NONE,
 * D-RC-3); a DRIVE_RETRY_ALL / GIVEUP_ALL after a DRIVE_DOWN of its drive first resets that drive's queues here (the drive
 * reset the C model's precondition names; the RTL replay deletes and creates its queues at the same point). Every number is
 * checked against the field widths of cmp_replay.py's WIDTH; the first error of any kind (a malformed event, a refusal, no
 * idle) writes ERR and END and exits 1. CPL / LIST of a command the drive does not hold, and an empty or oversized LIST,
 * write NOOP; LST is every page-list entry read; CNT the counters with the RTL's meaning (cmp_replay.py CNT_COMMON). */
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "iau2_layout_gen.h"
#include "vfio_user_iau2_core.h"

#define LINE (RTL_LINE_W / 8)	/* a descriptor or record line, a MEM payload */
#define RSZ (RTL_REC_BITS / 8)	/* a record position */
#define DSZ (RTL_DESC_BITS / 8)	/* a descriptor */
#define SQRD_MAX ((1u << (RTL_DQ_LEN_W - 1)) / (RTL_NVC_BITS / 8))	/* dq_len carries 4,096 bytes: 64 commands */
#define LIST_MAX (1u << (RTL_WIN_PAGE_LOG2 - RTL_WIN_LENT_LOG2))	/* entries of one slot's page list (D-037) */
#define DRIVE_OF(w0) ((w0) >> RTL_DESC_DRIVE_LSB & ((1u << RTL_DESC_DRIVE_W) - 1))

static struct iau2 A;
static FILE *out;
static unsigned long ev, nev, noops;
static const char *tname;
static uint64_t now_ns;

struct core {
	int reg, detaching;
	uint8_t ring[IAU2_DESC_LINES * LINE];
	uint64_t pos, db;
	uint32_t fetched, fet_seen, fet_out;
	unsigned half;
};
struct cmdk {
	uint16_t cid;
	uint8_t live;
};
struct drq {
	uint32_t tail, rd;
	uint64_t k;
	struct cmdk *c;
	size_t cap;
	int sq_set, cq_set;
	uint32_t sq_v, cq_v;
};
static struct core core[IAU2_REG_MAX_CORES];
static struct drq dq[IAU2_MAX_QUEUES];
static uint8_t down[IAU2_MAX_DRIVES];
static unsigned nq;

/* u64 -> u64 map, open addressing (MEM address -> index into mem_b; notice cb_arg -> slot) */
struct hmap {
	uint64_t *k, *v;
	uint8_t *u;
	size_t n, cap;
};
static void hput(struct hmap *h, uint64_t k, uint64_t v);
static int hget(const struct hmap *h, uint64_t k, uint64_t *v)
{
	size_t i;

	if (h->cap == 0) {
		return 0;
	}
	for (i = (k * 0x9E3779B97F4A7C15ull) >> 20 & (h->cap - 1); h->u[i]; i = (i + 1) & (h->cap - 1)) {
		if (h->k[i] == k) {
			*v = h->v[i];
			return 1;
		}
	}
	return 0;
}
static void hgrow(struct hmap *h)
{
	struct hmap o = *h;
	size_t i;

	h->cap = o.cap ? 2 * o.cap : 1024;
	h->n = 0;
	h->k = calloc(h->cap, 8);
	h->v = calloc(h->cap, 8);
	h->u = calloc(h->cap, 1);
	if (!h->k || !h->v || !h->u) {
		fprintf(stderr, "model_replay: out of memory\n");
		exit(2);
	}
	for (i = 0; i < o.cap; i++) {
		if (o.u[i]) {
			hput(h, o.k[i], o.v[i]);
		}
	}
	free(o.k);
	free(o.v);
	free(o.u);
}
static void hput(struct hmap *h, uint64_t k, uint64_t v)
{
	size_t i;

	if (2 * (h->n + 1) > h->cap) {
		hgrow(h);
	}
	for (i = (k * 0x9E3779B97F4A7C15ull) >> 20 & (h->cap - 1); h->u[i]; i = (i + 1) & (h->cap - 1)) {
		if (h->k[i] == k) {
			h->v[i] = v;
			return;
		}
	}
	h->u[i] = 1;
	h->k[i] = k;
	h->v[i] = v;
	h->n++;
}
static struct hmap memmap, notice;
static uint8_t (*mem_b)[LINE];
static size_t mem_n, mem_cap;

static void summary(int errors)
{
	fprintf(stderr, "model_replay %s: events=%lu errors=%d noops=%lu dropped=%u stale=%u late=%u timeouts=%u quarantined=%u\n",
		tname, nev, errors, noops, A.finish.dropped, A.submit.stale, A.finish.late, A.finish.timeouts, A.finish.quarantined);
}

/* the first error ends the replay: ERR, END, exit 1 */
static void stop(const char *fmt, ...) __attribute__((format(printf, 1, 2), noreturn));
static void stop(const char *fmt, ...)
{
	va_list ap;

	fprintf(out, "ERR %lu ", ev);
	va_start(ap, fmt);
	vfprintf(out, fmt, ap);
	va_end(ap);
	fprintf(out, "\nEND events=%lu\n", nev);
	fclose(out);
	summary(1);
	exit(1);
}

static void *host_ptr(void *ctx, unsigned c, uint64_t addr, size_t len)
{
	uint64_t i;

	(void)ctx;
	(void)c;
	return len == LINE && hget(&memmap, addr, &i) ? mem_b[i] : NULL;
}

static void hex(const uint8_t *b, size_t n)
{
	size_t i;

	for (i = 0; i < n; i++) {
		fprintf(out, "%02x", b[i]);
	}
}

/* A record line as the core reads it: positions in order until one lacks VALID; LAP masked in each record's flags. */
static void rec_line(unsigned c, const uint8_t line[LINE])
{
	uint8_t r[2 * RSZ];
	uint32_t v;
	unsigned i = 0, n;

	while (i < LINE / RSZ && (line[RSZ * i + RTL_REC_OFF_FLAGS] & IAU2_RF_VALID)) {
		uint8_t f = line[RSZ * i + RTL_REC_OFF_FLAGS];

		if (f & IAU2_RF_FETCHED) {
			memcpy(&v, line + RSZ * i + RTL_REC_OFF_CDW0, sizeof(v));
			core[c].fet_seen = v;
			i++;
			continue;
		}
		if ((f & IAU2_RF_EXC) && i == LINE / RSZ - 1) {
			stop("core %u: an exception in a line's last position", c);
		}
		n = (f & IAU2_RF_EXC) ? 2 * RSZ : RSZ;
		memcpy(r, line + RSZ * i, n);
		r[RTL_REC_OFF_FLAGS] &= (uint8_t)~IAU2_RF_LAP;
		fprintf(out, "REC %u %lu ", c, ev);
		hex(r, n);
		fputc('\n', out);
		if (f & IAU2_RF_EXC) {
			struct iau2_exc x;
			uint64_t cb;

			memcpy(&x, r + RSZ, sizeof(x));
			memcpy(&cb, r + RTL_REC_OFF_CB_ARG, sizeof(cb));
			if (x.kind == IAU2_X_ERROR || x.kind == IAU2_X_TIMEOUT) {
				hput(&notice, cb, x.slot);	/* the IO's last notice: what a later CTL names */
			}
			i += 2;
		} else {
			i++;
		}
	}
}

static void refresh_room(void)
{
	unsigned q;

	for (q = 0; q < nq; q++) {
		A.room.head[q] = A.finish.sq_head[q];
		A.room.cqr[q] = A.finish.cq_reported[q];
	}
}

/* The glue's fetch (vfio_user_iau2.c iau2_glue_fetch): every rung line, both halves admitted in ring order. */
static int fetch(unsigned c)
{
	struct core *k = &core[c];
	struct iau2_desc d[2];
	struct iau2_rec o[2];
	enum iau2_admit_res r;
	uint32_t f0 = k->fetched;
	int work = 0;

	if (!k->reg || k->detaching) {
		return 0;
	}
	while ((uint32_t)(k->db / 2) != k->fetched) {
		memcpy(d, k->ring + (size_t)(k->fetched % IAU2_DESC_LINES) * LINE, sizeof(d));
		for (; k->half < 2; k->half++) {
			r = iau2_admit(&A, c, &d[k->half], o);
			if (r == IAU2_A_BUSY) {	/* its ring position: the host sends it again from there */
				((struct iau2_exc *)&o[1])->line = k->fetched;
				((struct iau2_exc *)&o[1])->half = (uint8_t)k->half;
			}
			if (r == IAU2_A_AGAIN || ((r == IAU2_A_BUSY || r == IAU2_A_BAD) && iau2_reject_push(&A, c, o) != 0)) {
				goto stop;	/* taken again next round */
			}
			work = 1;
			if (r == IAU2_A_CONTROL && (d[k->half].w0 & 0xFF) == IAU2_OP_DETACH) {
				k->detaching = 1;	/* nothing of this core is served from here on; the model zeroed its count */
				return 1;
			}
		}
		k->half = 0;
		k->fetched++;
	}
stop:
	if (k->fetched != f0) {
		iau2_set_fetched(&A, c, k->fetched);
	}
	return work;
}

static void quiesce(void)
{
	uint8_t line[LINE] __attribute__((aligned(64)));
	unsigned c, q, rounds;
	int ch, t, i;

	for (rounds = 0;; rounds++) {
		if (rounds > 1000000) {
			stop("no idle after %u rounds", rounds);
		}
		ch = 0;
		refresh_room();
		for (c = 0; c < A.cfg.cores; c++) {
			ch |= fetch(c);
		}
		for (q = 0; q < nq; q++) {
			if (A.drive[q / A.cfg.queues_per_drive].attached && (t = iau2_announce(&A, q)) >= 0) {
				dq[q].tail = (uint32_t)t;
				dq[q].sq_set = 1;
				dq[q].sq_v = (uint32_t)t;
				ch = 1;
			}
		}
		for (q = 0; q < nq; q++) {
			if (A.drive[q / A.cfg.queues_per_drive].attached && iau2_finish_poll(&A, q, now_ns) > 0) {
				ch = 1;
			}
		}
		for (i = 0; iau2_control_poll(&A, now_ns, A.cfg.slots) != 0; i++) {
			ch = 1;
			if (i > 1000000) {
				stop("control poll does not end");
			}
		}
		if (iau2_watchdog(&A, now_ns, A.cfg.slots) > 0) {
			ch = 1;
		}
		for (q = 0; q < nq; q++) {
			if (A.drive[q / A.cfg.queues_per_drive].attached && (t = iau2_cq_doorbell(&A, q)) >= 0) {
				iau2_cq_doorbell_done(&A, q);
				dq[q].cq_set = 1;
				dq[q].cq_v = (uint32_t)t;
				ch = 1;
			}
		}
		refresh_room();
		if (iau2_requeue_poll(&A) > 0) {
			ch = 1;
		}
		for (c = 0; c < A.cfg.cores; c++) {
			while ((t = iau2_line_ready(&A, c, now_ns, line)) >= 0) {
				rec_line(c, line);
				ch = 1;
			}
		}
		if (!ch) {
			return;
		}
	}
}

static void put_desc(unsigned c, uint64_t w0, uint64_t lba, uint64_t buf, uint64_t cb)
{
	struct core *k = &core[c];
	struct iau2_desc d = { .w0 = w0, .lba = lba, .buf = buf, .cb_arg = cb };

	if ((uint32_t)(k->pos / 2) - k->fetched >= IAU2_DESC_LINES) {
		stop("core %u: no descriptor ring room", c);
	}
	memcpy(k->ring + (size_t)(k->pos % (2 * IAU2_DESC_LINES)) * DSZ, &d, DSZ);
	k->pos++;
}

static void drive_reset(unsigned d)
{
	unsigned q, i;

	for (q = d * A.cfg.queues_per_drive; q < (d + 1) * A.cfg.queues_per_drive; q++) {
		dq[q].tail = dq[q].rd = 0;
		for (i = 0; i < dq[q].k; i++) {
			dq[q].c[i].live = 0;
		}
	}
}

/* Field widths in bits per event: cmp_replay.py WIDTH (0 = MEM's 64-byte payload; CTL's fourth field may be '-') */
static const struct evt {
	const char *k;
	unsigned n;
	uint8_t w[7];
} EVT[] = {
	{"CFG", 7, {32, 32, 32, 32, 32, 32, 32}}, {"ATTACH", 5, {7, 32, 5, 17, 2}}, {"REG", 1, {8}}, {"MEM", 2, {64, 0}},
	{"DESC", 5, {8, 64, 64, 64, 64}}, {"DB", 1, {8}}, {"CTL", 6, {8, 8, 64, 64, 64, 64}}, {"SQRD", 2, {8, 16}},
	{"LIST", 4, {8, 64, 16, 16}}, {"CPL", 4, {8, 64, 16, 32}}, {"TIME", 1, {32}},
};

/* 1-16 hex digits whose value fits w bits; 0 if s is not one */
static int num(const char *s, unsigned w, uint64_t *v)
{
	size_t i, n = strlen(s);

	if (n == 0 || n > 16) {
		return 0;
	}
	for (i = 0; i < n; i++) {
		if (!((s[i] >= '0' && s[i] <= '9') || (s[i] >= 'a' && s[i] <= 'f') || (s[i] >= 'A' && s[i] <= 'F'))) {
			return 0;
		}
	}
	*v = strtoull(s, NULL, 16);
	return w >= 64 || *v >> w == 0;
}

static void counters(void)
{
	fprintf(out, "CNT dropped %u\nCNT late %u\nCNT quarantined %u\nCNT stale %u\nCNT timeouts %u\n", A.finish.dropped,
		A.finish.late, A.finish.quarantined, A.submit.stale, A.finish.timeouts);
}

int main(int argc, char **argv)
{
	char buf[512], *tok[9], *p;
	FILE *in;
	unsigned n, i, c;
	const struct evt *et;

	if (argc != 3 || !(in = fopen(argv[1], "r")) || !(out = fopen(argv[2], "w"))) {
		fprintf(stderr, "usage: model_replay <trace> <out>\n");
		return 2;
	}
	tname = argv[1];
	while (fgets(buf, sizeof(buf), in)) {
		uint64_t f[7] = {0};

		ev++;
		if (!strchr(buf, '\n') && !feof(in)) {
			nev++;
			stop("line longer than %zu characters", sizeof(buf) - 2);
		}
		if ((p = strchr(buf, '#'))) {
			*p = 0;
		}
		for (n = 0, p = strtok(buf, " \t\r\n"); p && n < 9; p = strtok(NULL, " \t\r\n")) {
			tok[n++] = p;
		}
		if (n == 0) {
			continue;
		}
		nev++;
		for (et = EVT; et < EVT + sizeof(EVT) / sizeof(EVT[0]) && strcmp(et->k, tok[0]); et++) {
		}
		if (et == EVT + sizeof(EVT) / sizeof(EVT[0]) || n != et->n + 1) {
			stop("unknown event or wrong field count: %s (%u fields)", tok[0], n - 1);
		}
		if ((nev == 1) != !strcmp(tok[0], "CFG")) {
			stop("CFG must be the first event and only once");
		}
		for (i = 0; i < et->n; i++) {
			if (et->w[i] == 0) {
				uint64_t b;
				char h[3] = {0};
				unsigned j;

				for (j = 0; j < 2 * LINE && tok[i + 1][j]; j++) {
				}
				if (j != 2 * LINE || tok[i + 1][j]) {
					stop("MEM needs 64 bytes of hex");
				}
				for (j = 0; j < LINE; j++) {
					memcpy(h, tok[i + 1] + 2 * j, 2);
					if (!num(h, 8, &b)) {
						stop("MEM needs 64 bytes of hex");
					}
				}
			} else if (!(!strcmp(tok[0], "CTL") && i == 3 && !strcmp(tok[i + 1], "-")) && !num(tok[i + 1], et->w[i], &f[i])) {
				stop("%s field %u '%s' is not a %u-bit hex number", tok[0], i + 1, tok[i + 1], et->w[i]);
			}
		}
		if (!strcmp(tok[0], "CFG")) {
			struct iau2_cfg cfg = { .slots = (uint32_t)f[0], .cores = (uint32_t)f[1], .guarantee = (uint32_t)f[2],
						.drives = (uint32_t)f[3], .queues_per_drive = (uint32_t)f[4],
						.positions = (uint32_t)f[5], .hold_ns = 0, .tick_ns = f[6], .host_ptr = host_ptr };
			if (iau2_init(&A, &cfg) != 0) {
				stop("iau2_init refused the CFG");
			}
			nq = cfg.drives * cfg.queues_per_drive;
			continue;
		}
		if (!strcmp(tok[0], "ATTACH")) {
			struct iau2_drive_cfg dc = { .nsid = (uint32_t)f[1], .max_blocks = (uint32_t)f[3], .queues = (uint32_t)f[4] };

			/* the shift range first: the RTL refuses a drive outside it (B-008) */
			if (f[2] < RTL_LBA_SHIFT_MIN || f[2] > RTL_LBA_SHIFT_MAX) {
				stop("drive %" PRIu64 ": lba_shift %" PRIu64 " outside %u..%u", f[0], f[2], RTL_LBA_SHIFT_MIN,
				     RTL_LBA_SHIFT_MAX);
			}
			dc.block_size = 1u << f[2];
			if (iau2_drive_attach(&A, (unsigned)f[0], &dc) != 0) {
				stop("iau2_drive_attach refused drive %" PRIu64, f[0]);
			}
		} else if (!strcmp(tok[0], "REG") && f[0] < A.cfg.cores) {
			struct core *k = &core[f[0]];

			memset(k->ring, 0, sizeof(k->ring));
			k->reg = 1;
			k->detaching = 0;
			k->pos = k->db = 2;	/* the probe: line 0 of the zeroed ring, two empty descriptors */
			k->fetched = 0;
			k->half = 0;
		} else if (!strcmp(tok[0], "MEM")) {
			uint64_t idx;

			if (!hget(&memmap, f[0], &idx)) {
				if (mem_n == mem_cap) {
					mem_cap = mem_cap ? 2 * mem_cap : 1024;
					mem_b = realloc(mem_b, mem_cap * LINE);
					if (!mem_b) {
						return 2;
					}
				}
				idx = mem_n++;
				hput(&memmap, f[0], idx);
			}
			for (i = 0; i < LINE; i++) {
				char h[3] = { tok[2][2 * i], tok[2][2 * i + 1], 0 };

				mem_b[idx][i] = (uint8_t)strtoul(h, NULL, 16);
			}
			continue;
		} else if (!strcmp(tok[0], "DESC") && f[0] < A.cfg.cores) {
			put_desc((unsigned)f[0], f[1], f[2], f[3], f[4]);
			continue;
		} else if (!strcmp(tok[0], "CTL") && f[0] < A.cfg.cores) {
			uint64_t slot = 0, d = DRIVE_OF(f[2]), op = f[1];

			if (strcmp(tok[4], "-") && !hget(&notice, f[3], &slot)) {
				slot = 0xFFFFFFFFu;	/* no notice of that IO: a slot no build has */
			}
			if (d < A.cfg.drives) {	/* a drive beyond the build: the model answers the descriptor, no drive state here */
				if (op == IAU2_OP_DRIVE_DOWN) {
					down[d] = 1;
				} else if ((op == IAU2_OP_DRIVE_RETRY_ALL || op == IAU2_OP_DRIVE_GIVEUP_ALL) && down[d]) {
					down[d] = 0;
					drive_reset((unsigned)d);
				}
			}
			put_desc((unsigned)f[0], f[2], slot, f[4], f[5]);
			continue;
		} else if (!strcmp(tok[0], "DB") && f[0] < A.cfg.cores) {
			struct core *k = &core[f[0]];

			if (k->pos & 1) {	/* the open half line gets an empty descriptor (w0 only) */
				memset(k->ring + (size_t)(k->pos % (2 * IAU2_DESC_LINES)) * DSZ, 0, sizeof(uint64_t));
				k->pos++;
			}
			k->db = k->pos;
		} else if (!strcmp(tok[0], "SQRD") && f[0] < nq && f[1] <= SQRD_MAX) {
			struct drq *x = &dq[f[0]];
			uint32_t pp = A.cfg.positions, m = (uint32_t)f[1], av = (x->tail - x->rd) & (pp - 1);
			struct spdk_nvme_cmd cmd[IAU2_QUEUE_POSITIONS];
			int got;

			m = m < av ? m : av;
			m = m < pp - x->rd ? m : pp - x->rd;	/* never past the queue end */
			if (m) {
				got = iau2_drive_read_sq(&A, (unsigned)f[0], x->rd, m, cmd);
				if (got != (int)m) {
					stop("queue %" PRIu64 ": read of %u announced entries built %d", f[0], m, got);
				}
				for (i = 0; i < m; i++) {
					if (x->k == x->cap) {
						x->cap = x->cap ? 2 * x->cap : 1024;
						x->c = realloc(x->c, x->cap * sizeof(*x->c));
						if (!x->c) {
							return 2;
						}
					}
					x->c[x->k] = (struct cmdk) { .cid = cmd[i].cid, .live = 1 };
					fprintf(out, "CMD %" PRIu64 " %" PRIu64 " ", f[0], x->k);
					hex((const uint8_t *)&cmd[i], sizeof(cmd[i]));
					fputc('\n', out);
					x->k++;
				}
				x->rd = (x->rd + m) & (pp - 1);
			}
		} else if (!strcmp(tok[0], "LIST") && f[0] < nq) {
			struct drq *x = &dq[f[0]];
			uint64_t e[LIST_MAX];

			if (f[1] >= x->k || !x->c[f[1]].live || f[3] == 0 || f[2] > LIST_MAX || f[3] > LIST_MAX - f[2]) {
				fprintf(out, "NOOP %lu LIST %" PRIu64 " %" PRIu64 " %" PRIu64 " %" PRIu64 "\n", ev, f[0], f[1], f[2], f[3]);
				noops++;
			} else if (iau2_drive_read_list(&A, (unsigned)(f[0] / A.cfg.queues_per_drive), x->c[f[1]].cid, (unsigned)f[2],
							(unsigned)f[3], e) != 0) {
				stop("queue %" PRIu64 " k %" PRIu64 ": page-list read refused", f[0], f[1]);
			} else {
				for (i = 0; i < f[3]; i++) {
					fprintf(out, "LST %" PRIu64 " %" PRIu64 " %lu %" PRIu64 " %" PRIx64 "\n", f[0], f[1], ev, f[2] + i, e[i]);
				}
			}
		} else if (!strcmp(tok[0], "CPL") && f[0] < nq) {
			struct drq *x = &dq[f[0]];

			if (f[1] >= x->k || !x->c[f[1]].live) {
				fprintf(out, "NOOP %lu CPL %" PRIu64 " %" PRIu64 "\n", ev, f[0], f[1]);
				noops++;
			} else {
				struct spdk_nvme_cpl cp;

				memset(&cp, 0, sizeof(cp));
				cp.cdw0 = (uint32_t)f[3];
				cp.sqhd = (uint16_t)x->rd;
				cp.sqid = (uint16_t)(f[0] % A.cfg.queues_per_drive + 1);
				cp.cid = x->c[f[1]].cid;
				cp.status_raw = (uint16_t)(f[2] & ~1u);
				x->c[f[1]].live = 0;
				if (iau2_drive_write_cpl(&A, (unsigned)f[0], &cp) != 0) {
					stop("queue %" PRIu64 ": completion refused", f[0]);
				}
			}
		} else if (!strcmp(tok[0], "TIME")) {
			now_ns += f[0];
		} else {
			stop("%s names no core or queue of the CFG, or an SQ read above %u", tok[0], SQRD_MAX);
		}
		quiesce();
		for (c = 0; c < A.cfg.cores; c++) {
			if (core[c].fet_seen != core[c].fet_out) {
				core[c].fet_out = core[c].fet_seen;
				fprintf(out, "FET %u %lu %u\n", c, ev, core[c].fet_out);
			}
		}
		for (i = 0; i < nq; i++) {
			if (dq[i].sq_set) {
				fprintf(out, "DBV %u sq %lu %u\n", i, ev, dq[i].sq_v);
			}
			if (dq[i].cq_set) {
				fprintf(out, "DBV %u cq %lu %u\n", i, ev, dq[i].cq_v);
			}
			dq[i].sq_set = dq[i].cq_set = 0;
		}
	}
	if (nev == 0) {
		stop("empty trace");
	}
	counters();
	fprintf(out, "END events=%lu\n", nev);
	summary(0);
	fclose(out);
	fclose(in);
	iau2_fini(&A);
	return 0;
}
