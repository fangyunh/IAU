/* capture.c: trace capture from the testbed's own C tests (plan Task 22b), no change under spdk/ or tests/.
 * Linked into a test (tests/realcore/test_iau2_{glue,drive}.c with the model core and the glue) with
 *   -Wl,--wrap=iau2_admit,--wrap=iau2_reject_push,--wrap=iau2_drive_read_sq,--wrap=iau2_drive_read_list,
 *    --wrap=iau2_drive_write_cpl,--wrap=iau2_watchdog,--wrap=iau2_line_ready,--wrap=iau2_control_poll,--wrap=iau2_drive_attach
 * Every wrapper takes one global mutex around the real call, so the wrapped calls form one sequential execution, and
 * appends the external events of the picked model instances in trace format v1 (rtl/iau/replay/cmp_replay.py).
 * Environment: CAPTURE_DIR (traces and <tag>.capture.log; unset: pass through), CAPTURE_TAG, CAPTURE_PICK =
 * "<ordinal>:<name>[:<max IOs>],..." (an instance is a struct iau2 whose first drive attaches; ordinals count from 1 per
 * process; every instance is listed in the log and marked "CAPTURE_INSTANCE <ordinal>" on stdout, so run_replay.sh can
 * check that the test case's own output line follows). A trace is written for the must build (CFG as gen_trace.py, tick 0:
 * the tests' 60 s tick and hold are not carried; a real timeout makes the trace INVALID); its last line is
 * "# CAPTURE <OK|DEVIATION|INVALID> ..." (run_replay.sh reads it).
 * Conversion. Descriptors: an ADMITTED or BAD descriptor becomes DESC (a pass-through's 64 bytes first as MEM, from
 * cfg.host_ptr; an SGL list's lines too, which the bench SSD reads to check that the list covers the transfer; a MEM whose
 * content changed rings the open batch first, so every DESC sees its own content), RETRY / GIVEUP / ABORT / DETACH a CTL
 * alone in its doorbell batch with the slot named by the noticed IO's cb_arg (a->sl[slot].ret.cb_arg, read before the
 * call); EMPTY and AGAIN write nothing; a BUSY or BAD is decided at its iau2_reject_push (or, if none follows, at the
 * core's next descriptor): refused (mailbox full, taken again) or a BUSY write nothing, so a BUSY is dropped (the host
 * sends it again from its ring position; the replay, with the must build's slots and run to idle, never refuses what the
 * testbed admitted, which the model below checks). REG precedes a core's first descriptor (and its first after a DETACH); a
 * core's descriptors are rung (DB) before any other event. Drive: cids -> (queue, k) in the replayers' coordinates. The
 * replayers pick queues on the live room after running to idle (the C glue on its room cache, D-RC-1), so a command's
 * queue there need not be the testbed's: the capture keeps gen_trace.py's model of the drive face (pick: most room, ties
 * to the lowest; room = P - 1 - (appended - min(sq head, completions)); A-24 guarantee and pool) and names every IO by
 * its cb_arg. When the testbed drive reads a command (cid = slot), the replay drive reads its queue up to it (SQRD, at most
 * 64, never past the queue end); a FLUSH, DSM or pass-through, whose commands of one drive are alike (the bench scoreboard
 * tells commands apart by content), only after every command of its drive admitted before it. LIST and CPL name the
 * IO's (queue, k); CPL carries the testbed's status (phase cleared), cdw0 and the comment "# io <core> <cb_arg>" (the
 * replayers ignore it; cmp_replay.py checks that a record of that event carries the cb_arg). A pass-through admitted while
 * PT_N captured ones hold slots is left out (the RTL's buffer would be full, D-RC-9): that IO and its later events vanish
 * from the trace, as a dropped BUSY does (pt_out counts them). Not modelled (INVALID, the trace is not used):
 * DRIVE_DOWN / RETRY_ALL / GIVEUP_ALL, a DETACH with captured IOs of its core held, an ABORT that cancelled IOs, a
 * decision for an IO with no open notice, a timeout, an SGL list the capture cannot read, a failed write. A pass-through
 * command address not 8-byte aligned is a DEVIATION (excluded by name). An SGL list that does not cover its transfer (the
 * testbed's wrong lists, which its drive answers with an error) is named "# S3 queue <q> k <k> cb <cb_arg>" at each append:
 * the bench SSD flags that command once (S3) when the replay drive reads it. With <max IOs>, IOs admitted after that many
 * are left out (with their drive events). */
#include <inttypes.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "iau2_layout_gen.h"
#include "vfio_user_iau2_core.h"

/* the must build (plan section 5, iau2_layout.py MUST_*; gen_trace.py and the RTL replay's CFG check use the same) */
#define M_CORES RTL_MUST_CORES
#define M_DRIVES RTL_MUST_DRIVES
#define M_QPD RTL_QPD
#define M_POS RTL_POS
#define M_NQ (M_DRIVES * M_QPD)
#define M_POOL (RTL_MUST_SLOTS - M_CORES * RTL_GUAR)
#define M_PT_N RTL_MUST_PT_N
#define LINE_B (RTL_LINE_W / 8)
#define SGL_PER_LINE (LINE_B / RTL_SGL_DESC_BYTES)
#define SQRD_MAX ((1u << (RTL_DQ_LEN_W - 1)) / (RTL_NVC_BITS / 8))	/* as model_replay.c: 64 commands per read */
#define CPL_P (1u << (RTL_CQE_P_LSB - RTL_CQE_STATUS_LSB))		/* phase tag in the status word */
#define MAX_CAPS 16
#define LIST_LN 8	/* host memory lines the capture copies: a pass-through's command or an SGL list */
#define DF(w, f) ((unsigned)((w) >> RTL_DESC_##f##_LSB & ((1ull << RTL_DESC_##f##_W) - 1)))	/* descriptor field */

enum iau2_admit_res __real_iau2_admit(struct iau2 *a, unsigned core, const struct iau2_desc *d, struct iau2_rec out[2]);
int __real_iau2_reject_push(struct iau2 *a, unsigned core, const struct iau2_rec rec[2]);
int __real_iau2_drive_read_sq(struct iau2 *a, unsigned queue, unsigned pos, unsigned n, struct spdk_nvme_cmd *out);
int __real_iau2_drive_read_list(struct iau2 *a, unsigned drive, unsigned slot, unsigned first, unsigned n, uint64_t *out);
int __real_iau2_drive_write_cpl(struct iau2 *a, unsigned queue, const struct spdk_nvme_cpl *cpl);
int __real_iau2_watchdog(struct iau2 *a, uint64_t now_ns, unsigned budget);
int __real_iau2_line_ready(struct iau2 *a, unsigned core, uint64_t now_ns, uint8_t line[64]);
int __real_iau2_control_poll(struct iau2 *a, uint64_t now_ns, unsigned budget);
int __real_iau2_drive_attach(struct iau2 *a, unsigned drive, const struct iau2_drive_cfg *dc);

struct io {
	uint64_t cb, seq;	/* seq: admission order (RETRY: its re-append) */
	uint64_t pos;		/* position count in its replay queue = k */
	uint8_t core, drive, q, st, pt, pool, alike;	/* st: 0 ended, 1 held, 2 ERROR notice open */
	uint8_t out, sgl;	/* out: left out of the trace (a pass-through beyond PT_N); sgl: its SGL list is wrong */
};
struct rq {
	uint64_t app, rd, head, cqr;
	uint32_t *fifo;		/* io index per position count */
	size_t cap;
};
struct hmem {		/* host memory the replay needs: LIST_LN lines from buf */
	unsigned n;	/* lines */
	uint8_t b[LIST_LN][LINE_B];
};
struct cap {
	struct iau2 *a;
	FILE *f;
	char name[64];
	unsigned ord, dead, dev;	/* dead: INVALID, nothing more written; dev: a design.md deviation */
	char why[200];
	unsigned long max_ios, ios, busy, again, retaken, notices, decisions, lists, lines, sgl_wrong, pt_out;
	struct io *io;
	size_t nio, cio;
	uint64_t *hk;		/* cb_arg -> io index + 1, open addressing */
	uint32_t *hv;
	size_t hn, hcap;
	int32_t *slot;		/* testbed slot -> io index while the testbed drive holds its command, -1 */
	struct rq q[M_NQ];
	uint8_t reg[M_CORES], qn[M_DRIVES], sh[M_DRIVES];
	int pc;			/* core whose descriptors are not rung yet, -1 */
	unsigned npend, sq_m;
	int sq_q;
	uint32_t guar[M_CORES], pooln, pt, pt_peak;
	uint64_t seq, bat;	/* bat: DB lines written, the number of the open batch */
	struct { uint64_t addr, bat; uint8_t b[LINE_B]; } mem[512];	/* last MEM per address (written again only if changed) */
	unsigned nmem;
	struct { int v; enum iau2_admit_res r; struct iau2_desc d; struct hmem hm; } rej[M_CORES];	/* awaiting its push */
};

static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static struct cap *caps[MAX_CAPS];
static unsigned ninst, started;
static const char *dir, *tag;
static FILE *cap_log;

static void die(const char *fmt, ...) __attribute__((format(printf, 1, 2), noreturn));
static void die(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	fputs("capture: ", stderr);
	vfprintf(stderr, fmt, ap);
	fputc('\n', stderr);
	va_end(ap);
	_exit(2);	/* also from the atexit handler */
}

static void logf_(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void logf_(const char *fmt, ...)
{
	va_list ap;
	int r;

	va_start(ap, fmt);
	r = vfprintf(cap_log, fmt, ap);
	va_end(ap);
	if (r < 0 || fflush(cap_log)) {
		die("write error on the capture log");
	}
}

static void finish(struct cap *c);
static void finish_all(void)
{
	unsigned i;

	pthread_mutex_lock(&mu);
	for (i = 0; i < MAX_CAPS; i++) {
		if (caps[i]) {
			finish(caps[i]);
		}
	}
	if (cap_log) {
		if (fclose(cap_log)) {
			die("write error on the capture log");
		}
		cap_log = NULL;
	}
	pthread_mutex_unlock(&mu);
}

static void start(void)
{
	char p[512];

	started = 1;
	dir = getenv("CAPTURE_DIR");
	tag = getenv("CAPTURE_TAG") ? getenv("CAPTURE_TAG") : "test";
	if (!dir) {
		return;
	}
	snprintf(p, sizeof(p), "%s/%s.capture.log", dir, tag);
	if (!(cap_log = fopen(p, "w"))) {
		die("cannot write %s", p);
	}
	atexit(finish_all);
}

static void *xrealloc(void *p, size_t n)
{
	if (!(p = realloc(p, n))) {
		die("out of memory");
	}
	return p;
}

static void invalid(struct cap *c, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void invalid(struct cap *c, const char *fmt, ...)
{
	va_list ap;

	if (c->dead) {
		return;
	}
	va_start(ap, fmt);
	vsnprintf(c->why, sizeof(c->why), fmt, ap);
	va_end(ap);
	c->dead = 1;
}

static void deviation(struct cap *c, const char *why)
{
	if (!c->dev && !c->dead) {
		snprintf(c->why, sizeof(c->why), "%s", why);
		c->dev = 1;
	}
}

/* a trace line; a write error is sticky (ferror) and fails the capture at finish */
static void put(struct cap *c, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void put(struct cap *c, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vfprintf(c->f, fmt, ap);
	va_end(ap);
	fputc('\n', c->f);
	c->lines++;
}

/* ---- cb_arg -> io index */
static int64_t hget(const struct cap *c, uint64_t k)
{
	size_t i;

	for (i = c->hcap ? (k * 0x9E3779B97F4A7C15ull) >> 20 & (c->hcap - 1) : 0; c->hcap && c->hv[i]; i = (i + 1) & (c->hcap - 1)) {
		if (c->hk[i] == k) {
			return (int64_t)c->hv[i] - 1;
		}
	}
	return -1;
}
static void hput(struct cap *c, uint64_t k, uint32_t v)
{
	size_t i;

	if (2 * (c->hn + 1) > c->hcap) {
		uint64_t *ok = c->hk;
		uint32_t *ov = c->hv;
		size_t oc = c->hcap, j;

		c->hcap = oc ? 2 * oc : 4096;
		c->hk = calloc(c->hcap, sizeof(*c->hk));
		c->hv = calloc(c->hcap, sizeof(*c->hv));
		if (!c->hk || !c->hv) {
			die("out of memory");
		}
		c->hn = 0;
		for (j = 0; j < oc; j++) {
			if (ov[j]) {
				hput(c, ok[j], ov[j] - 1);
			}
		}
		free(ok);
		free(ov);
	}
	for (i = (k * 0x9E3779B97F4A7C15ull) >> 20 & (c->hcap - 1); c->hv[i]; i = (i + 1) & (c->hcap - 1)) {
		if (c->hk[i] == k) {
			c->hv[i] = v + 1;
			return;
		}
	}
	c->hk[i] = k;
	c->hv[i] = v + 1;
	c->hn++;
}

/* ---- events */
static void flush_sq(struct cap *c)
{
	if (c->sq_m) {
		put(c, "SQRD %x %x", c->sq_q, c->sq_m);
		c->sq_m = 0;
	}
}
static void db(struct cap *c, unsigned core)
{
	put(c, "DB %x", core);
	c->bat++;
}
static void flush_db(struct cap *c)
{
	flush_sq(c);
	if (c->pc >= 0) {
		db(c, (unsigned)c->pc);
		c->pc = -1;
		c->npend = 0;
	}
}
static void reg(struct cap *c, unsigned core)
{
	if (!c->reg[core]) {
		flush_db(c);
		put(c, "REG %x", core);
		c->reg[core] = 1;
	}
}
static void mem(struct cap *c, uint64_t addr, const uint8_t *b)
{
	unsigned i, j, n = sizeof(c->mem) / sizeof(c->mem[0]);

	for (i = 0; i < c->nmem && c->mem[i].addr != addr; i++) {
	}
	if (i < c->nmem && !memcmp(c->mem[i].b, b, LINE_B)) {
		return;	/* the replay memory holds it already */
	}
	/* new content where a DESC of the open batch read the old (or an address the full cache cannot tell): ring that batch
	 * first, so each DESC sees its own content in both replayers (intake reads at the DB) */
	if (c->pc >= 0 && (i < c->nmem ? c->mem[i].bat == c->bat : c->nmem == n)) {
		flush_db(c);
	}
	if (i == c->nmem && c->nmem < n) {
		c->nmem++;
	}
	if (i < c->nmem) {
		c->mem[i].addr = addr;
		c->mem[i].bat = c->bat;
		memcpy(c->mem[i].b, b, LINE_B);
	}
	fprintf(c->f, "MEM %" PRIx64 " ", addr);
	for (j = 0; j < LINE_B; j++) {
		fprintf(c->f, "%02x", b[j]);
	}
	fputc('\n', c->f);
	c->lines++;
}

/* ---- the replayers' drive face (gen_trace.py Trace.pick / take / free; test_replay Pick cross-checks the copies) */
static int pick(struct cap *c, unsigned d)
{
	uint64_t best = 0, used;
	int qq = -1;
	unsigned i;

	for (i = d * M_QPD; i < d * M_QPD + c->qn[d]; i++) {
		used = c->q[i].app - (c->q[i].head < c->q[i].cqr ? c->q[i].head : c->q[i].cqr);
		if (used < M_POS - 1 && M_POS - 1 - used > best) {
			best = M_POS - 1 - used;
			qq = (int)i;
		}
	}
	return qq;
}
static void append(struct cap *c, uint32_t i, int q)
{
	struct rq *r = &c->q[q];
	struct io *x = &c->io[i];

	if (r->app == r->cap) {
		r->cap = r->cap ? 2 * r->cap : 1024;
		r->fifo = xrealloc(r->fifo, r->cap * sizeof(*r->fifo));
	}
	x->q = (uint8_t)q;
	x->pos = r->app;
	x->seq = ++c->seq;
	x->st = 1;
	r->fifo[r->app++] = i;
	if (x->sgl) {	/* the bench SSD flags this command once when the replay drive reads it (run_replay.sh compares) */
		c->sgl_wrong++;
		put(c, "# S3 queue %d k %" PRIu64 " cb %" PRIx64, q, x->pos, x->cb);
	}
}
static void io_free(struct cap *c, struct io *x)
{
	if (x->pool) {
		c->pooln--;
	} else {
		c->guar[x->core]--;
	}
	c->pt -= x->pt;
	x->st = 0;
}

/* one command of queue q read by the replay drive (gathered into SQRD events) */
static void read_one(struct cap *c, unsigned q)
{
	struct rq *r = &c->q[q];
	const struct io *y = &c->io[r->fifo[r->rd]];
	unsigned q2;

	if (y->alike) {	/* alike commands of a drive reach it in descriptor order */
		for (q2 = y->drive * M_QPD; q2 < y->drive * M_QPD + (unsigned)c->qn[y->drive]; q2++) {
			while (q2 != q && c->q[q2].rd < c->q[q2].app && c->io[c->q[q2].fifo[c->q[q2].rd]].seq < y->seq) {
				read_one(c, q2);
			}
		}
	}
	if (c->sq_m && c->sq_q != (int)q) {
		flush_sq(c);
	}
	c->sq_q = (int)q;
	c->sq_m++;
	r->rd++;
	if (c->sq_m == SQRD_MAX || r->rd % M_POS == 0) {
		flush_sq(c);
	}
}

static struct cap *cap_of(const struct iau2 *a)
{
	unsigned i;

	for (i = 0; i < MAX_CAPS; i++) {
		if (caps[i] && caps[i]->a == a && !caps[i]->dead) {
			return caps[i];
		}
	}
	return NULL;
}

/* the captured IO the testbed's slot holds, or -1 (an IO left out after max IOs) */
static int64_t io_of_slot(struct cap *c, unsigned slot)
{
	int64_t i;

	if (slot >= c->a->cfg.slots) {
		invalid(c, "slot %u beyond the testbed's %u", slot, c->a->cfg.slots);
		return -1;
	}
	i = hget(c, c->a->sl[slot].ret.cb_arg);
	if (i >= 0 && c->io[i].st != 1) {	/* an ended one with that cb_arg: the slot's IO was left out */
		i = -1;
	}
	if (i < 0 && c->ios < c->max_ios) {
		invalid(c, "slot %u holds cb_arg 0x%" PRIx64 ", which no captured IO held at the IAU has", slot,
			c->a->sl[slot].ret.cb_arg);
	}
	return i;
}

static void desc(struct cap *c, unsigned core, const struct iau2_desc *d, enum iau2_admit_res r, const struct hmem *hm);

/* a BUSY or BAD of the core: pushed (a BAD becomes DESC, a BUSY is dropped) or refused (mailbox full, taken again) */
static void rej_done(struct cap *c, unsigned core, int pushed)
{
	if (!c->rej[core].v) {
		return;
	}
	c->rej[core].v = 0;
	if (c->dead) {
		return;
	}
	if (!pushed) {
		c->retaken++;
	} else if (c->rej[core].r == IAU2_A_BAD) {
		desc(c, core, &c->rej[core].d, IAU2_A_BAD, c->rej[core].hm.n ? &c->rej[core].hm : NULL);
	} else {
		c->busy++;
	}
}

static void finish(struct cap *c)
{
	size_t i;
	unsigned long live = 0;
	unsigned k;
	const char *st;

	if (!c->dead) {
		for (k = 0; k < M_CORES; k++) {
			rej_done(c, k, 1);	/* no push followed: final */
		}
		flush_db(c);
		for (i = 0; i < c->nio; i++) {
			live += c->io[i].st != 0;
		}
		if (live) {
			invalid(c, "%lu captured IOs not ended at the end of the instance", live);
		}
	}
	st = c->dead ? "INVALID" : c->dev ? "DEVIATION" : "OK";
	fprintf(c->f, "# CAPTURE %s ios=%lu pt_out=%lu sgl_wrong=%lu%s%s\n", st, c->ios, c->pt_out, c->sgl_wrong,
		c->why[0] ? " why=" : "", c->why);
	if (ferror(c->f) | fclose(c->f)) {
		st = "INVALID";
		snprintf(c->why, sizeof(c->why), "write error on the trace");
	}
	logf_("CAPTURE %s ord=%u %s ios=%lu busy_dropped=%lu again=%lu retaken=%lu pt_peak=%u pt_out=%lu notices=%lu "
	      "decisions=%lu lists=%lu sgl_wrong=%lu lines=%lu%s%s\n", c->name, c->ord, st, c->ios, c->busy, c->again,
	      c->retaken, c->pt_peak, c->pt_out, c->notices, c->decisions, c->lists, c->sgl_wrong, c->lines,
	      c->why[0] ? " why=" : "", c->why);
	for (i = 0; i < M_NQ; i++) {
		free(c->q[i].fifo);
	}
	free(c->io);
	free(c->hk);
	free(c->hv);
	free(c->slot);
	for (i = 0; i < MAX_CAPS; i++) {
		if (caps[i] == c) {
			caps[i] = NULL;
		}
	}
	free(c);
}

/* a new instance: its ordinal, and a trace if CAPTURE_PICK names it */
static void instance(struct iau2 *a)
{
	const char *p = getenv("CAPTURE_PICK");
	char want[16], path[512];
	unsigned i, n;
	struct cap *c;

	for (i = 0; i < MAX_CAPS; i++) {	/* an older instance at this address ended */
		if (caps[i] && caps[i]->a == a) {
			finish(caps[i]);
		}
	}
	ninst++;
	if (printf("CAPTURE_INSTANCE %u\n", ninst) < 0) {	/* in the test's stdout, before the case's own lines */
		die("write error on stdout");
	}
	snprintf(want, sizeof(want), "%u:", ninst);
	logf_("INSTANCE %s %u cfg=slots %u cores %u guar %u drives %u qpd %u pos %u hold %" PRIu64 " tick %" PRIu64 " roles %u",
	      tag, ninst, a->cfg.slots, a->cfg.cores, a->cfg.guarantee, a->cfg.drives, a->cfg.queues_per_drive, a->cfg.positions,
	      a->cfg.hold_ns, a->cfg.tick_ns, a->cfg.r_thread ? 3 : 2);
	for (; p && *p; p += strcspn(p, ",") + (p[strcspn(p, ",")] == ',')) {
		if (!strncmp(p, want, strlen(want))) {
			break;
		}
	}
	if (!p || !*p) {
		logf_(" pick -\n");
		return;
	}
	for (i = 0; i < MAX_CAPS && caps[i]; i++) {
	}
	if (i == MAX_CAPS) {
		die("more than %u traces open at once", MAX_CAPS);
	}
	if (!(c = calloc(1, sizeof(*c))) || !(c->slot = malloc(a->cfg.slots * sizeof(*c->slot)))) {
		die("out of memory");
	}
	p += strlen(want);
	n = (unsigned)strcspn(p, ":,");
	snprintf(c->name, sizeof(c->name), "cap_%.*s", (int)(n < 50 ? n : 50), p);
	c->max_ios = p[n] == ':' ? strtoul(p + n + 1, NULL, 10) : 0;
	if (!c->max_ios) {
		c->max_ios = ~0ul;
	}
	logf_(" pick %s\n", c->name);
	snprintf(path, sizeof(path), "%s/%s.trace", dir, c->name);
	if (!(c->f = fopen(path, "w"))) {
		die("cannot write %s", path);
	}
	memset(c->slot, 0xFF, a->cfg.slots * sizeof(*c->slot));
	c->a = a;
	c->ord = ninst;
	c->pc = -1;
	caps[i] = c;
	put(c, "# captured by rtl/iau/replay/capture.c: test_iau2_%s instance %u; testbed cfg slots %u cores %u guar %u drives %u"
	    " qpd %u pos %u hold %" PRIu64 " tick %" PRIu64 " roles %u; replayed on the must build, tick 0", tag, ninst,
	    a->cfg.slots, a->cfg.cores, a->cfg.guarantee, a->cfg.drives, a->cfg.queues_per_drive, a->cfg.positions,
	    a->cfg.hold_ns, a->cfg.tick_ns, a->cfg.r_thread ? 3 : 2);
	put(c, "CFG %x %x %x %x %x %x 0", RTL_MUST_SLOTS, M_CORES, RTL_GUAR, M_DRIVES, M_QPD, M_POS);
}

/* ---- the wrappers */
int __wrap_iau2_drive_attach(struct iau2 *a, unsigned drive, const struct iau2_drive_cfg *dc);
int __wrap_iau2_drive_attach(struct iau2 *a, unsigned drive, const struct iau2_drive_cfg *dc)
{
	struct cap *c;
	int r;
	unsigned sh;

	pthread_mutex_lock(&mu);
	if (!started) {
		start();
	}
	if (dir && __atomic_load_n(&a->drives_hi, __ATOMIC_ACQUIRE) == 0) {
		instance(a);
	}
	r = __real_iau2_drive_attach(a, drive, dc);
	if (r == 0 && (c = cap_of(a))) {
		sh = (unsigned)__builtin_ctz(dc->block_size | 1u << 31);
		if (drive >= M_DRIVES || dc->queues < 1 || dc->queues > M_QPD || dc->block_size != 1u << sh ||
		    sh < RTL_LBA_SHIFT_MIN || sh > RTL_LBA_SHIFT_MAX || dc->max_blocks < 1 || dc->max_blocks > RTL_MAX_BLOCKS_MAX) {
			invalid(c, "drive %u (block size %u, %u queues, max %u blocks) is outside the must build", drive,
				dc->block_size, dc->queues, dc->max_blocks);
		} else {
			flush_db(c);
			put(c, "ATTACH %x %x %x %x %x", drive, dc->nsid, sh, dc->max_blocks, dc->queues);
			c->qn[drive] = (uint8_t)dc->queues;
			c->sh[drive] = (uint8_t)sh;
		}
	}
	pthread_mutex_unlock(&mu);
	return r;
}

static void ctl(struct cap *c, unsigned core, const struct iau2_desc *d, int64_t named, uint32_t cancels)
{
	unsigned op = DF(d->w0, OP);
	struct io *x = named >= 0 ? &c->io[named] : NULL;
	int q;

	if (op == IAU2_OP_RETRY || op == IAU2_OP_GIVEUP) {
		if (!x || x->st != 2) {
			if (c->ios < c->max_ios && !x) {
				invalid(c, "a decision names slot %" PRIu64 ", which holds no captured IO", d->lba);
			} else if (c->ios < c->max_ios) {
				invalid(c, "a decision for IO 0x%" PRIx64 " with no open notice", x->cb);
			}
			return;	/* after max IOs: an IO left out */
		}
		c->decisions++;
		if (x->out) {	/* its decision is left out too */
			x->st = op == IAU2_OP_GIVEUP ? 0 : 1;
			return;
		}
		if (op == IAU2_OP_GIVEUP) {
			io_free(c, x);
		} else if ((q = pick(c, x->drive)) < 0) {
			invalid(c, "RETRY of IO 0x%" PRIx64 " finds no queue room in the replay", x->cb);
			return;
		} else {
			append(c, (uint32_t)named, q);
		}
	} else if (c->ios >= c->max_ios) {
		return;	/* after max IOs: only decisions of captured IOs */
	} else if (op == IAU2_OP_ABORT && cancels) {
		invalid(c, "an ABORT cancelled %u IOs of its own batch (D-RC-17 class; the capture puts a control alone in its batch)",
			cancels);
		return;
	} else if (op == IAU2_OP_DETACH) {
		size_t i;

		for (i = 0; i < c->nio; i++) {
			if (c->io[i].st && !c->io[i].out && c->io[i].core == core) {
				invalid(c, "DETACH of core %u while it holds IO 0x%" PRIx64 " (orphans not modelled)", core, c->io[i].cb);
				return;
			}
		}
	} else if (op != IAU2_OP_ABORT) {
		invalid(c, "control op 0x%x (drive resets are not modelled by the capture)", op);
		return;
	}
	if (op != IAU2_OP_RETRY && op != IAU2_OP_GIVEUP && d->lba) {
		invalid(c, "control op 0x%x with lba 0x%" PRIx64 " (CTL carries the slot field only for RETRY / GIVEUP)", op, d->lba);
		return;
	}
	reg(c, core);
	flush_db(c);
	if (x) {
		put(c, "CTL %x %x %" PRIx64 " %" PRIx64 " %" PRIx64 " %" PRIx64, core, op, d->w0, x->cb, d->buf, d->cb_arg);
	} else {
		put(c, "CTL %x %x %" PRIx64 " - %" PRIx64 " %" PRIx64, core, op, d->w0, d->buf, d->cb_arg);
	}
	db(c, core);
	if (op == IAU2_OP_DETACH) {
		c->reg[core] = 0;
	}
}

static void desc(struct cap *c, unsigned core, const struct iau2_desc *d, enum iau2_admit_res r, const struct hmem *hm)
{
	unsigned op = DF(d->w0, OP), drive = DF(d->w0, DRIVE);
	int q = -1;

	if (c->ios >= c->max_ios) {
		return;
	}
	if (r == IAU2_A_ADMITTED) {
		int out = op == IAU2_OP_PASSTHRU && c->pt >= M_PT_N;	/* the RTL's PT buffer is full (D-RC-9): left out */
		int64_t old = hget(c, d->cb_arg);
		struct io *x;
		uint32_t i;

		if (old >= 0 && c->io[old].st) {
			invalid(c, "cb_arg 0x%" PRIx64 " admitted while an IO with it is held", d->cb_arg);
			return;
		}
		if (drive >= M_DRIVES || (!out && (q = pick(c, drive)) < 0)) {
			invalid(c, "IO 0x%" PRIx64 " to drive %u finds no queue room in the replay", d->cb_arg, drive);
			return;
		}
		if (c->nio == c->cio) {
			c->cio = c->cio ? 2 * c->cio : 4096;
			c->io = xrealloc(c->io, c->cio * sizeof(*c->io));
		}
		i = (uint32_t)c->nio++;
		x = &c->io[i];
		memset(x, 0, sizeof(*x));
		x->cb = d->cb_arg;
		x->core = (uint8_t)core;
		x->drive = (uint8_t)drive;
		if (out) {
			x->out = 1;
			x->st = 1;
			hput(c, d->cb_arg, i);
			c->pt_out++;
			return;
		}
		x->pt = op == IAU2_OP_PASSTHRU;
		x->alike = op == IAU2_OP_FLUSH || op == IAU2_OP_DSM || op == IAU2_OP_PASSTHRU;
		x->pool = c->guar[core] >= RTL_GUAR;
		if (x->pool && c->pooln >= M_POOL) {
			invalid(c, "IO 0x%" PRIx64 " finds no slot in the replay", d->cb_arg);
			return;
		}
		if (x->pool) {
			c->pooln++;
		} else {
			c->guar[core]++;
		}
		c->pt += x->pt;
		if (c->pt > c->pt_peak) {
			c->pt_peak = c->pt;
		}
		if (x->pt && (d->buf & 7)) {
			deviation(c, "D-RC-9 pass-through command address not 8-byte aligned (the RTL answers BAD, the C model admits)");
		}
		if (DF(d->w0, FLAGS) & IAU2_F_LIST) {	/* the bench SSD's check (ssd.cpp): Data Blocks whose lengths sum to the transfer */
			uint64_t sum = 0, len = (uint64_t)(DF(d->w0, COUNT) + 1) << c->sh[drive];
			unsigned e, ne = DF(d->w0, NENT) + 1, bad = 0;

			if (!hm || hm->n * SGL_PER_LINE < ne) {
				invalid(c, "the SGL list of IO 0x%" PRIx64 " (%u entries at 0x%" PRIx64 ") could not be read", d->cb_arg, ne,
					d->buf);
				return;
			}
			for (e = 0; !bad && e < ne; e++) {
				struct spdk_nvme_sgl_descriptor g;

				memcpy(&g, hm->b[e / SGL_PER_LINE] + RTL_SGL_DESC_BYTES * (e % SGL_PER_LINE), sizeof(g));
				sum += g.unkeyed.length;
				bad = g.unkeyed.type != SPDK_NVME_SGL_TYPE_DATA_BLOCK;
			}
			x->sgl = bad || sum != len;
		}
		hput(c, d->cb_arg, i);
		append(c, i, q);
		c->ios++;
	}
	reg(c, core);
	flush_sq(c);
	if (c->pc >= 0 && c->pc != (int)core) {
		flush_db(c);
	}
	for (unsigned l = 0; hm && l < hm->n; l++) {
		mem(c, d->buf + LINE_B * l, hm->b[l]);
	}
	put(c, "DESC %x %" PRIx64 " %" PRIx64 " %" PRIx64 " %" PRIx64, core, d->w0, d->lba, d->buf, d->cb_arg);
	c->pc = (int)core;
	if (++c->npend == 2 * SQRD_MAX) {	/* well inside the descriptor ring */
		flush_db(c);
	}
}

enum iau2_admit_res __wrap_iau2_admit(struct iau2 *a, unsigned core, const struct iau2_desc *d, struct iau2_rec out[2]);
enum iau2_admit_res __wrap_iau2_admit(struct iau2 *a, unsigned core, const struct iau2_desc *d, struct iau2_rec out[2])
{
	struct cap *c;
	enum iau2_admit_res r;
	unsigned op = DF(d->w0, OP);
	struct hmem hm = { 0 };
	int64_t named = -1;
	uint32_t cancel0;

	pthread_mutex_lock(&mu);
	if (!(c = cap_of(a)) || core >= a->cfg.cores) {
		r = __real_iau2_admit(a, core, d, out);
		pthread_mutex_unlock(&mu);
		return r;
	}
	if (core >= M_CORES) {
		invalid(c, "core %u is outside the must build", core);
	} else {
		rej_done(c, core, 1);	/* the core's last rejection had no push: final */
	}
	if ((op == IAU2_OP_RETRY || op == IAU2_OP_GIVEUP) && d->lba < a->cfg.slots) {
		named = hget(c, a->sl[d->lba].ret.cb_arg);	/* before the call: a GIVEUP frees the slot */
	}
	if (a->cfg.host_ptr && (op == IAU2_OP_PASSTHRU || (DF(d->w0, FLAGS) & IAU2_F_LIST))) {
		unsigned n = op == IAU2_OP_PASSTHRU ? 1 : ((DF(d->w0, NENT) + 1) * RTL_SGL_DESC_BYTES + LINE_B - 1) / LINE_B;
		const void *h = n <= LIST_LN ? a->cfg.host_ptr(a->cfg.host_ctx, core, d->buf, LINE_B * n) : NULL;

		if (h) {
			memcpy(hm.b, h, LINE_B * n);
			hm.n = n;
		}
	}
	cancel0 = a->submit.cancel_pushed;
	r = __real_iau2_admit(a, core, d, out);
	if (!c->dead) {
		switch (r) {
		case IAU2_A_EMPTY:
			break;
		case IAU2_A_AGAIN:
			c->again++;
			break;
		case IAU2_A_BUSY:
		case IAU2_A_BAD:	/* decided at its push: with 2 or 3 roles the mailbox may drain before it */
			if (core < M_CORES) {
				c->rej[core].v = 1;
				c->rej[core].r = r;
				c->rej[core].d = *d;
				c->rej[core].hm = hm;
			}
			break;
		case IAU2_A_ADMITTED:
			desc(c, core, d, r, hm.n ? &hm : NULL);
			break;
		case IAU2_A_CONTROL:
			ctl(c, core, d, named, a->submit.cancel_pushed - cancel0);
			break;
		}
	}
	pthread_mutex_unlock(&mu);
	return r;
}

int __wrap_iau2_reject_push(struct iau2 *a, unsigned core, const struct iau2_rec rec[2]);
int __wrap_iau2_reject_push(struct iau2 *a, unsigned core, const struct iau2_rec rec[2])
{
	struct cap *c;
	int r;

	pthread_mutex_lock(&mu);
	c = cap_of(a);
	r = __real_iau2_reject_push(a, core, rec);
	if (c && core < M_CORES) {
		rej_done(c, core, r == 0);
	}
	pthread_mutex_unlock(&mu);
	return r;
}

int __wrap_iau2_drive_read_sq(struct iau2 *a, unsigned queue, unsigned pos, unsigned n, struct spdk_nvme_cmd *out);
int __wrap_iau2_drive_read_sq(struct iau2 *a, unsigned queue, unsigned pos, unsigned n, struct spdk_nvme_cmd *out)
{
	struct cap *c;
	uint32_t upto, end, p;
	unsigned j;
	int r;

	pthread_mutex_lock(&mu);
	c = cap_of(a);
	upto = queue < IAU2_MAX_QUEUES ? a->face[queue].read_upto : 0;
	r = __real_iau2_drive_read_sq(a, queue, pos, n, out);
	if (c && r > 0) {
		p = a->cfg.positions;
		end = a->face[queue].read_upto - upto;	/* entries built: distance from the old read-up-to point below end */
		flush_db(c);
		for (j = 0; j < n && !c->dead; j++) {
			int64_t i;

			if (((pos + j - upto) & (p - 1)) >= end || (i = io_of_slot(c, out[j].cid)) < 0) {
				continue;
			}
			c->slot[out[j].cid] = (int32_t)i;
			while (!c->io[i].out && c->q[c->io[i].q].rd <= c->io[i].pos) {
				read_one(c, c->io[i].q);
			}
		}
		if (!c->dead) {
			flush_sq(c);
		}
	}
	pthread_mutex_unlock(&mu);
	return r;
}

int __wrap_iau2_drive_read_list(struct iau2 *a, unsigned drive, unsigned slot, unsigned first, unsigned n, uint64_t *out);
int __wrap_iau2_drive_read_list(struct iau2 *a, unsigned drive, unsigned slot, unsigned first, unsigned n, uint64_t *out)
{
	struct cap *c;
	int r;

	pthread_mutex_lock(&mu);
	c = cap_of(a);
	r = __real_iau2_drive_read_list(a, drive, slot, first, n, out);
	if (c && r == 0 && n > 0) {	/* a read of no entries changes nothing (the RTL refuses it, D-RC-16) */
		int32_t i = slot < a->cfg.slots ? c->slot[slot] : -1;

		if (i < 0) {
			if (c->ios < c->max_ios) {
				invalid(c, "page-list read of slot %u, whose command no captured IO's read gave", slot);
			}
		} else if (!c->io[i].out) {
			flush_db(c);
			put(c, "LIST %x %" PRIx64 " %x %x", c->io[i].q, c->io[i].pos, first, n);
			c->lists++;
		}
	}
	pthread_mutex_unlock(&mu);
	return r;
}

int __wrap_iau2_drive_write_cpl(struct iau2 *a, unsigned queue, const struct spdk_nvme_cpl *cpl);
int __wrap_iau2_drive_write_cpl(struct iau2 *a, unsigned queue, const struct spdk_nvme_cpl *cpl)
{
	struct cap *c;
	int r;
	uint16_t st = (uint16_t)(cpl->status_raw & ~CPL_P);

	pthread_mutex_lock(&mu);
	c = cap_of(a);
	r = __real_iau2_drive_write_cpl(a, queue, cpl);
	if (c && r == 0) {
		int32_t i = cpl->cid < a->cfg.slots ? c->slot[cpl->cid] : -1;

		if (i < 0) {
			if (c->ios < c->max_ios) {
				invalid(c, "completion of cid %u on queue %u, a command no captured IO's read gave", cpl->cid, queue);
			}
		} else {
			struct io *x = &c->io[i];

			c->slot[cpl->cid] = -1;
			if (!x->out) {
				flush_db(c);
				put(c, "CPL %x %" PRIx64 " %x %x # io %x %" PRIx64, x->q, x->pos, st, cpl->cdw0, x->core, x->cb);
				c->q[x->q].head = c->q[x->q].rd;
				c->q[x->q].cqr++;
			}
			if (spdk_nvme_cpl_is_error(cpl)) {	/* an ERROR notice */
				x->st = 2;
				c->notices++;
			} else if (x->out) {
				x->st = 0;
			} else {
				io_free(c, x);
			}
		}
	}
	pthread_mutex_unlock(&mu);
	return r;
}

int __wrap_iau2_watchdog(struct iau2 *a, uint64_t now_ns, unsigned budget);
int __wrap_iau2_watchdog(struct iau2 *a, uint64_t now_ns, unsigned budget)
{
	struct cap *c;
	int r;

	pthread_mutex_lock(&mu);
	c = cap_of(a);
	r = __real_iau2_watchdog(a, now_ns, budget);
	if (c && r > 0) {
		invalid(c, "%d timeouts in the testbed run (a real-time tick is not carried into the trace)", r);
	}
	pthread_mutex_unlock(&mu);
	return r;
}

int __wrap_iau2_line_ready(struct iau2 *a, unsigned core, uint64_t now_ns, uint8_t line[64]);
int __wrap_iau2_line_ready(struct iau2 *a, unsigned core, uint64_t now_ns, uint8_t line[64])
{
	int r;

	pthread_mutex_lock(&mu);
	r = __real_iau2_line_ready(a, core, now_ns, line);
	pthread_mutex_unlock(&mu);
	return r;
}

int __wrap_iau2_control_poll(struct iau2 *a, uint64_t now_ns, unsigned budget);
int __wrap_iau2_control_poll(struct iau2 *a, uint64_t now_ns, unsigned budget)
{
	int r;

	pthread_mutex_lock(&mu);
	r = __real_iau2_control_poll(a, now_ns, budget);
	pthread_mutex_unlock(&mu);
	return r;
}
