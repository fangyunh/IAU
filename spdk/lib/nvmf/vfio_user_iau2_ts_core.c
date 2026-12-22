/* SPDX-License-Identifier: BSD-3-Clause
 * IAU2 timing stand-in core (plan 2026-12-02 Task 3); the rules are in vfio_user_iau2_ts_core.h. */
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include "vfio_user_iau2_ts_core.h"
#include "vfio_user_text_pad.h"

VU_TEXT_PAD64();	/* in libspdk_nvmf (Task 5): the objects linked after this one keep their 64 B phase */

#define TS_NONE UINT32_MAX
/* record bytes 8-15 as one word (struct iau2_rec: cdw0, status, cb_idx, flags), as the C model's IAU2_W1 */
#define TS_W1(cb_idx, flags) ((uint64_t)(uint8_t)(cb_idx) << 48 | (uint64_t)(uint8_t)(flags) << 56)
#define TS_ROB_LEAD 2	/* cycles: a reorder line's next request goes out 2 cycles before its half 1's SQ doorbell */
#define TS_TAG_GAP  3	/* cycles: a tag's next request goes out 3 cycles after its line's return */

/* round to the nearest tick (x >= 0; no libm) */
static inline uint64_t
ts_round(double x)
{
	return (uint64_t)(x + 0.5);
}

static inline uint64_t
ts_max(uint64_t a, uint64_t b)
{
	return a > b ? a : b;
}

const struct iau2ts_lat_row *
iau2ts_lat_lookup(uint32_t k, double demand)
{
	const struct iau2ts_lat_row *p, *e = iau2ts_lat_rows + IAU2TS_LAT_NROWS, *best = NULL;
	uint32_t kk = e[-1].k;

	for (p = iau2ts_lat_rows; p < e; p++) {	/* rows sorted by k, then d */
		if (p->k >= k) {
			kk = p->k;
			break;
		}
	}
	for (p = iau2ts_lat_rows; p < e; p++) {
		if (p->k != kk || (p->d == 0 && demand > 0)) {
			continue;
		}
		best = p;
		if (p->d >= demand) {
			break;
		}
	}
	return best;
}

int
iau2ts_init(struct iau2ts *t, const struct iau2ts_cfg *c)
{
	const struct iau2ts_lat_row *d1 = iau2ts_lat_lookup(1, 0), *row;
	double cyc, step;
	unsigned i, s;

	if (t->live) {
		return -EBUSY;
	}
	if (c == NULL || c->hz == 0 || !(c->rtl_mhz > 0) || c->k < 1 || c->k > IAU2TS_MAX_CORES ||
	    !(c->cyc_per_io > 0 || c->tile_miops > 0) || d1 == NULL || d1->d != 0) {
		return -EINVAL;
	}
	row = c->lat != NULL ? c->lat : iau2ts_lat_lookup(c->k, 32.2);
	memset(t, 0, sizeof(*t));
	t->live = 1;
	t->cfg = *c;
	t->lat = row;
	cyc = (double)c->hz / (c->rtl_mhz * 1e6);	/* ticks per RTL cycle */
	t->l1 = ts_round(d1->q[0][IAU2TS_LAT_Q / 2] * cyc);	/* depth-1 constants (D1): 5 and 8 cycles */
	t->l2 = ts_round(d1->q[1][IAU2TS_LAT_Q / 2] * cyc);
	t->rob_lead = ts_round(TS_ROB_LEAD * cyc);
	t->tag_gap = ts_round(TS_TAG_GAP * cyc);
	t->req_gap = ts_round(c->k * cyc);	/* one request per cycle per tile */
	t->tags = IAU2TS_TAGS / c->k > 0 ? IAU2TS_TAGS / c->k : 1;
	t->share = IAU2_GUARANTEE + (IAU2_SLOTS - c->k * IAU2_GUARANTEE) / c->k;	/* CP-6, per-core share of the pool */
	t->fetch = ts_round((double)c->fetch_ns * (double)c->hz / 1e9);
	t->h_in = ts_round((double)c->ssd_in_ns * (double)c->hz / 1e9);
	t->h_out = ts_round((double)c->ssd_out_ns * (double)c->hz / 1e9);
	t->hold = ts_round((double)c->hold_ns * (double)c->hz / 1e9);
	step = c->tile_miops > 0 ? c->k * (double)c->hz / (c->tile_miops * 1e6) : c->k * c->cyc_per_io * cyc;
	t->step = (uint64_t)step;
	t->step_frac = (uint32_t)ts_round((step - (double)t->step) * 65536);
	if (t->step_frac >= 65536) {
		t->step++;
		t->step_frac = 0;
	}
	for (s = 0; s < 2; s++) {	/* L3, L4 in ticks; a constant row: its medians */
		for (i = 0; i < IAU2TS_LAT_Q; i++) {
			t->l34[s][i] = (uint32_t)ts_round(row->q[2 + s][row->constant ? IAU2TS_LAT_Q / 2 : i] * cyc);
		}
	}
	t->late_inv = 1e9 / ((double)c->hz * IAU2TS_LATE_NS);
	for (i = 0; i < c->k; i++) {
		t->core[i].s.rng = 0x9E3779B97F4A7C15ull * (i + 1);
		t->core[i].p.ring = t->core[i].c.ring = aligned_alloc(64, IAU2TS_RING * sizeof(struct iau2ts_io));
		if (t->core[i].p.ring == NULL) {
			iau2ts_fini(t);
			return -ENOMEM;
		}
	}
	return 0;
}

void
iau2ts_fini(struct iau2ts *t)
{
	unsigned i;

	for (i = 0; i < IAU2TS_MAX_CORES; i++) {
		free(t->core[i].p.ring);
		t->core[i].p.ring = t->core[i].c.ring = NULL;
	}
	t->live = 0;
}

int
iau2ts_core_reset(struct iau2ts *t, unsigned core)
{
	struct iau2ts_core *c = &t->core[core < IAU2TS_MAX_CORES ? core : 0];
	unsigned i;
	uint64_t rng;

	if (core >= t->cfg.k) {
		return -EINVAL;
	}
	rng = c->s.rng;
	memset(&c->s, 0, sizeof(c->s));
	c->s.rng = rng;
	memset(&c->f, 0, sizeof(c->f));
	atomic_store(&c->fetched, 0);
	atomic_store(&c->detached, 0);
	atomic_store(&c->p.tail, 0);
	atomic_store(&c->c.head, 0);
	c->p.head_seen = c->c.tail_seen = 0;
	for (i = 0; i < IAU2TS_MAX_DRIVES; i++) {
		if (t->drive[i].attached && t->drive[i].owner == core) {
			t->drive[i].issued = t->drive[i].done_seen = 0;
			atomic_store(&t->drive[i].done, 0);
		}
	}
	return 0;
}

int
iau2ts_drive_attach(struct iau2ts *t, unsigned drive, unsigned owner_core, uint32_t channels, uint64_t svc_ticks,
		    uint64_t lmin_ticks)
{
	struct iau2ts_drive *d;

	if (drive >= IAU2TS_MAX_DRIVES || owner_core >= t->cfg.k || channels < 1 || channels > IAU2TS_MAX_CHANNELS) {
		return -EINVAL;
	}
	d = &t->drive[drive];
	memset(d->nf, 0, sizeof(d->nf));
	d->svc = svc_ticks;
	d->lmin = lmin_ticks;
	d->channels = channels;
	d->ch_pow2 = (channels & (channels - 1)) == 0;
	d->owner = (uint8_t)owner_core;
	d->attached = 1;
	return 0;
}

/* the tile's rate (section 4): t_sq = max(ready, next_n), next_n = t_sq + step (its fraction carried in 1/65536) */
static inline uint64_t
ts_rate(const struct iau2ts *t, struct iau2ts_core *c, uint64_t ready)
{
	uint64_t tsq = ready;
	uint32_t acc;

	if (ready < c->s.next_n) {
		tsq = c->s.next_n;
	} else {
		c->s.frac = 0;
	}
	acc = c->s.frac + t->step_frac;
	c->s.next_n = tsq + t->step + (acc >> 16);
	c->s.frac = acc & 0xFFFF;
	return tsq;
}

/* CP-6 and the drive's queue room (2 x 511): counted, never refused; the done counts re-read only near the limit */
static inline int
ts_would_busy(const struct iau2ts *t, struct iau2ts_core *c, struct iau2ts_drive *d)
{
	const uint32_t room = IAU2_QUEUES_PER_DRIVE * (IAU2_QUEUE_POSITIONS - 1);
	int busy = 0;

	if (c->s.issued - c->s.done_seen >= t->share) {
		c->s.done_seen = atomic_load_explicit(&c->f.done, memory_order_acquire);
		busy = c->s.issued - c->s.done_seen >= t->share;
	}
	if (d->issued - d->done_seen >= room) {
		d->done_seen = atomic_load_explicit(&d->done, memory_order_acquire);
		busy |= d->issued - d->done_seen >= room;
	}
	return busy;
}

unsigned
iau2ts_take_line(struct iau2ts *t, unsigned core, const uint8_t line[64], uint64_t t_db, struct iau2ts_io out[2])
{
	struct iau2ts_core *c;
	struct iau2ts_drive *dr;
	struct iau2ts_io *io;
	struct iau2_desc d;
	uint32_t j, ti;
	uint64_t treq, tline, last, r;
	unsigned h, n = 0, op, drive;

	if (core >= t->cfg.k) {
		atomic_fetch_add_explicit(&t->bad_core, 1, memory_order_relaxed);
		return 0;
	}
	c = &t->core[core];
	j = c->s.lines;
	if (c->s.stopped) {
		return 0;
	}
	/* the fetch (D1): doorbell, request share, reorder line of line j - 4, tag share of line j - tags */
	ti = c->s.tagi;
	treq = ts_max(ts_max(t_db + t->l1, c->s.t_req + t->req_gap),
		      ts_max(c->s.rob[j & (IAU2TS_ROB - 1)], c->s.tag[ti]));
	tline = treq + t->fetch;
	c->s.t_req = treq;
	c->s.tag[ti] = tline + t->tag_gap;
	c->s.tagi = ti + 1 == t->tags ? 0 : ti + 1;
	last = tline + t->l2;	/* a line with no IO leaves intake at once */
	for (h = 0; h < 2; h++) {
		memcpy(&d, line + 32 * h, sizeof(d));
		op = d.w0 & 0xFF;
		if (op == IAU2_OP_NONE) {
			continue;
		}
		if (op == IAU2_OP_DETACH) {	/* no further descriptor of the core; its records are dropped */
			c->s.stopped = 1;
			atomic_store_explicit(&c->detached, 1, memory_order_release);
			break;
		}
		drive = d.w0 >> 16 & 0x7F;
		dr = &t->drive[drive];
		if ((op != IAU2_OP_READ && op != IAU2_OP_WRITE && op != IAU2_OP_FLUSH) || !dr->attached ||
		    dr->owner != core) {
			c->s.unsupported++;
			continue;
		}
		c->s.would_busy += ts_would_busy(t, c, dr);
		c->s.issued++;
		dr->issued++;
		r = c->s.rng;
		r ^= r << 13;
		r ^= r >> 7;
		r ^= r << 17;
		c->s.rng = r;
		io = &out[n++];
		io->cb_arg = d.cb_arg;
		io->t_db = t_db;
		io->t_req = treq;
		io->t_sq = last = ts_rate(t, c, tline + t->l2);
		io->t_cmd = io->t_sq + t->h_in + t->l34[0][r >> 59];	/* q[s][floor(32 u)], u = r / 2^64 */
		io->t_due = iau2ts_drive_due(dr, io->t_cmd, op == IAU2_OP_FLUSH ? 0 : d.lba);	/* built flush: slba 0 */
		io->t_rec = io->t_due + t->h_out + t->l34[1][r >> 54 & 31];
		io->line = j;
		io->cb_idx = (uint8_t)(d.w0 >> 40);
		io->core = (uint8_t)core;
		io->drive = (uint8_t)drive;
		io->half = (uint8_t)h;
	}
	c->s.rob[j & (IAU2TS_ROB - 1)] = last - t->rob_lead;
	c->s.ios += n;
	c->s.lines = j + 1;
	return n;
}

void
iau2ts_publish_fetched(struct iau2ts *t, unsigned core)
{
	if (core >= t->cfg.k) {
		atomic_fetch_add_explicit(&t->bad_core, 1, memory_order_relaxed);
		return;
	}
	atomic_store_explicit(&t->core[core].fetched, t->core[core].s.lines, memory_order_release);
}

int
iau2ts_push(struct iau2ts *t, unsigned core, const struct iau2ts_io *io)
{
	struct iau2ts_core *c = &t->core[core < IAU2TS_MAX_CORES ? core : 0];
	uint32_t tail = atomic_load_explicit(&c->p.tail, memory_order_relaxed);

	if (core >= t->cfg.k) {
		atomic_fetch_add_explicit(&t->bad_core, 1, memory_order_relaxed);
		return -EINVAL;
	}
	if (tail - c->p.head_seen == IAU2TS_RING &&
	    tail - (c->p.head_seen = atomic_load_explicit(&c->c.head, memory_order_acquire)) == IAU2TS_RING) {
		return -EAGAIN;
	}
	c->p.ring[tail & (IAU2TS_RING - 1)] = *io;
	atomic_store_explicit(&c->p.tail, tail + 1, memory_order_release);
	return 0;
}

unsigned
iau2ts_pull(struct iau2ts *t, unsigned core, struct iau2ts_io *out, unsigned max)
{
	struct iau2ts_core *c = &t->core[core < IAU2TS_MAX_CORES ? core : 0];
	uint32_t head = atomic_load_explicit(&c->c.head, memory_order_relaxed), n, i;

	if (core >= t->cfg.k) {
		atomic_fetch_add_explicit(&t->bad_core, 1, memory_order_relaxed);
		return 0;
	}
	if (head == c->c.tail_seen) {
		c->c.tail_seen = atomic_load_explicit(&c->p.tail, memory_order_acquire);
	}
	n = c->c.tail_seen - head < max ? c->c.tail_seen - head : max;
	for (i = 0; i < n; i++) {
		out[i] = c->c.ring[(head + i) & (IAU2TS_RING - 1)];
	}
	if (n) {
		atomic_store_explicit(&c->c.head, head + n, memory_order_release);
	}
	return n;
}

unsigned
iau2ts_pull_wheel(struct iau2ts_f *f, unsigned core, unsigned max)
{
	struct iau2ts *t = f->t;
	struct iau2ts_core *c = &t->core[core < IAU2TS_MAX_CORES ? core : 0];
	uint32_t head = atomic_load_explicit(&c->c.head, memory_order_relaxed), n, i;

	if (core >= t->cfg.k) {
		atomic_fetch_add_explicit(&t->bad_core, 1, memory_order_relaxed);
		return 0;
	}
	if (head == c->c.tail_seen) {
		c->c.tail_seen = atomic_load_explicit(&c->p.tail, memory_order_acquire);
	}
	n = c->c.tail_seen - head < max ? c->c.tail_seen - head : max;
	for (i = 0; i < n && iau2ts_wheel_put(f, &c->c.ring[(head + i) & (IAU2TS_RING - 1)]) == 0; i++) {
	}
	if (i) {
		atomic_store_explicit(&c->c.head, head + i, memory_order_release);
	}
	return i;
}

/* ---- the wheel ---- */
int
iau2ts_f_init(struct iau2ts_f *f, struct iau2ts *t, uint32_t cap, uint64_t now)
{
	const uint32_t nb = 1u << IAU2TS_WHEEL_LOG2;
	uint32_t i;

	memset(f, 0, sizeof(*f));
	f->t = t;
	while ((2ull << f->shift) <= t->cfg.hz / 125000000) {	/* buckets of 4-8 ns */
		f->shift++;
	}
	f->node = malloc((size_t)cap * sizeof(*f->node));
	f->next = malloc((size_t)cap * sizeof(*f->next));
	f->sort = malloc((size_t)cap * sizeof(*f->sort));
	f->head = malloc(nb * sizeof(*f->head));
	f->tail = malloc(nb * sizeof(*f->tail));
	f->bits = calloc(nb / 64, sizeof(*f->bits));
	if (cap == 0 || f->node == NULL || f->next == NULL || f->sort == NULL || f->head == NULL || f->tail == NULL ||
	    f->bits == NULL) {
		iau2ts_f_fini(f);
		return -ENOMEM;
	}
	for (i = 0; i < nb; i++) {
		f->head[i] = TS_NONE;
	}
	for (i = 0; i < cap; i++) {
		f->next[i] = i + 1 < cap ? i + 1 : TS_NONE;
	}
	f->cap = cap;
	f->free = 0;
	f->late_h = f->late_t = f->ovf = TS_NONE;
	f->ovf_min = UINT64_MAX;
	f->cur = now >> f->shift;
	return 0;
}

void
iau2ts_f_fini(struct iau2ts_f *f)
{
	free(f->node);
	free(f->next);
	free(f->sort);
	free(f->head);
	free(f->tail);
	free(f->bits);
	memset(f, 0, sizeof(*f));
}

static inline void
wh_append(struct iau2ts_f *f, uint32_t *head, uint32_t *tail, uint32_t i)
{
	f->next[i] = TS_NONE;
	if (*head == TS_NONE) {
		*head = i;
	} else {
		f->next[*tail] = i;
	}
	*tail = i;
}

/* entry i into its bucket (b < cur + buckets), or the overflow list */
static void
wh_place(struct iau2ts_f *f, uint32_t i)
{
	const uint64_t nb = 1ull << IAU2TS_WHEEL_LOG2;
	uint64_t b = f->node[i].t_rec >> f->shift;

	/* far entries, and (once the overflow holds some, see wh_migrate) any entry at or past its earliest: in put order
	 * (FIFO), so equal t_rec stay in put order */
	if (b >= f->cur + nb || (f->n_ovf && b >= f->ovf_min)) {
		wh_append(f, &f->ovf, &f->ovf_t, i);
		f->n_ovf++;
		f->ovf_min = b < f->ovf_min ? b : f->ovf_min;
		return;
	}
	b &= nb - 1;
	wh_append(f, &f->head[b], &f->tail[b], i);
	f->bits[b >> 6] |= 1ull << (b & 63);
	f->n++;
}

/* the first non-empty bucket in [from, to] (absolute; to - from < buckets), else to + 1. Words line up with absolute
 * bucket numbers mod 64 (the bucket count is a multiple of 64), so the walk wraps the array unchanged. */
static inline uint64_t
wh_next(const struct iau2ts_f *f, uint64_t from, uint64_t to)
{
	const uint64_t nb = 1ull << IAU2TS_WHEEL_LOG2;
	uint64_t w;

	while (from <= to) {
		w = f->bits[(from & (nb - 1)) >> 6] >> (from & 63);
		if (w != 0) {
			from += (uint64_t)__builtin_ctzll(w);
			return from <= to ? from : to + 1;
		}
		from = (from | 63) + 1;
	}
	return to + 1;
}

/* the overflow entries now inside the horizon into their buckets. Called when ovf_min < cur + nb / 2 (hysteresis:
 * every entry still waiting is then at least nb / 2 buckets away, so a rescan of the list happens at most once per
 * nb / 2 cursor steps instead of at every step once the earliest is within the horizon). */
static void
wh_migrate(struct iau2ts_f *f)
{
	uint32_t i = f->ovf, nx;

	f->ovf = TS_NONE;
	f->rescans += f->n_ovf;
	f->n_ovf = 0;
	f->ovf_min = UINT64_MAX;
	for (; i != TS_NONE; i = nx) {
		nx = f->next[i];
		wh_place(f, i);
	}
}

int
iau2ts_wheel_put(struct iau2ts_f *f, const struct iau2ts_io *io)
{
	uint32_t i = f->free;

	if (i == TS_NONE) {
		f->full++;
		return -ENOSPC;
	}
	f->free = f->next[i];
	f->node[i] = *io;
	if ((io->t_rec >> f->shift) < f->cur) {	/* behind the cursor: due now, leaves first in put order */
		wh_append(f, &f->late_h, &f->late_t, i);
	} else {
		wh_place(f, i);
	}
	return 0;
}

static inline void
wh_out(struct iau2ts_f *f, uint32_t i, struct iau2ts_io *out)
{
	*out = f->node[i];
	f->next[i] = f->free;
	f->free = i;
}

unsigned
iau2ts_wheel_pop(struct iau2ts_f *f, uint64_t now, struct iau2ts_io *out, unsigned max)
{
	const uint64_t nb = 1ull << IAU2TS_WHEEL_LOG2, nowb = now >> f->shift;
	unsigned got = 0;
	uint32_t i, m, k, *h, *tl;
	uint64_t key, lim, b;

	while (got < max && f->late_h != TS_NONE) {
		i = f->late_h;
		f->late_h = f->next[i];
		wh_out(f, i, &out[got++]);
	}
	while (got < max) {
		if (f->n == 0) {	/* nothing in the buckets: jump the cursor (to the overflow's first, at most now) */
			f->cur = ts_max(f->cur, f->ovf_min < nowb ? f->ovf_min : nowb);
			if (f->n_ovf && f->ovf_min < f->cur + nb / 2) {
				wh_migrate(f);
				continue;
			}
			break;
		}
		/* the empty buckets up to now are skipped at once, but never past the step that migrates the overflow
		 * (cur = ovf_min - nb / 2 + 1, as a one-bucket walk would): ovf_min >= cur + nb / 2 holds here */
		lim = ts_max(f->cur, nowb < f->cur + nb - 1 ? nowb : f->cur + nb - 1);	/* a clock behind cur: cur alone */
		lim = f->n_ovf && f->ovf_min - nb / 2 < lim ? f->ovf_min - nb / 2 : lim;
		b = wh_next(f, f->cur, lim);
		f->cur = b <= lim ? b : lim;
		if (b <= lim) {
			b &= nb - 1;
			h = &f->head[b];
			tl = &f->tail[b];
			/* the bucket in t_rec order (stable insertion sort; buckets are a few ns wide) */
			for (m = 0, i = *h; i != TS_NONE; i = f->next[i]) {
				key = f->node[i].t_rec;
				for (k = m++; k > 0 && f->node[f->sort[k - 1]].t_rec > key; k--) {
					f->sort[k] = f->sort[k - 1];
				}
				f->sort[k] = i;
			}
			*h = TS_NONE;
			for (k = 0; k < m; k++) {
				i = f->sort[k];
				if (got < max && f->node[i].t_rec <= now) {
					wh_out(f, i, &out[got++]);
					f->n--;
				} else {
					wh_append(f, h, tl, i);
				}
			}
			if (*h != TS_NONE) {
				break;	/* max reached, or the rest is not due */
			}
			f->bits[b >> 6] &= ~(1ull << (b & 63));
		}
		if (f->cur >= nowb) {
			break;
		}
		f->cur++;
		if (f->n_ovf && f->ovf_min < f->cur + nb / 2) {
			wh_migrate(f);
		}
	}
	return got;
}

/* ---- the record writer (the C model's rules for plain records and FETCHED, see the header) ---- */
static int
ts_rec(const struct iau2ts *t, struct iau2ts_core *c, uint64_t w0, uint64_t w1, uint64_t now)
{
	uint64_t due;

	if (c->f.n == 4) {
		return -1;
	}
	if (c->f.n == 0) {
		c->f.first = now;
	}
	/* the core's previous record more than hold ago (or none): at once; else hold after the line's first */
	due = !c->f.seen || now - c->f.last > t->hold ? now : c->f.first + t->hold;
	c->f.due = c->f.n == 0 || due < c->f.due ? due : c->f.due;
	c->f.pos[c->f.n][0] = w0;
	c->f.pos[c->f.n][1] = w1;
	c->f.n++;
	c->f.last = now;
	c->f.seen = 1;
	return 0;
}

/* the fetched count, when it moved since the last report and the line holds none */
static inline void
ts_side(const struct iau2ts *t, struct iau2ts_core *c, uint32_t fetched, uint64_t now)
{
	if (c->f.fpos == 0 && fetched != c->f.fetched_sent &&
	    ts_rec(t, c, 0, TS_W1(0, IAU2_RF_VALID | IAU2_RF_FETCHED), now) == 0) {
		c->f.fpos = c->f.n;
	}
}

int
iau2ts_stage(struct iau2ts_f *f, unsigned core, const struct iau2ts_io *io, uint64_t now)
{
	struct iau2ts *t = f->t;
	struct iau2ts_core *c = &t->core[core < IAU2TS_MAX_CORES ? core : 0];
	uint64_t late = now > io->t_rec ? now - io->t_rec : 0;
	double b = (double)late * t->late_inv;

	if (core >= t->cfg.k) {
		atomic_fetch_add_explicit(&t->bad_core, 1, memory_order_relaxed);
		return -EINVAL;
	}
	if (atomic_load_explicit(&c->detached, memory_order_acquire)) {
		c->f.dropped++;
	} else if (ts_rec(t, c, io->cb_arg, TS_W1(io->cb_idx, IAU2_RF_VALID), now) != 0) {
		return -1;
	} else {
		c->f.staged++;
	}
	c->f.late[b < IAU2TS_LATE_N ? (unsigned)b : IAU2TS_LATE_N - 1]++;
	c->f.late_max = late > c->f.late_max ? late : c->f.late_max;
	atomic_store_explicit(&c->f.done, atomic_load_explicit(&c->f.done, memory_order_relaxed) + 1,
			      memory_order_release);
	atomic_store_explicit(&t->drive[io->drive].done,
			      atomic_load_explicit(&t->drive[io->drive].done, memory_order_relaxed) + 1,
			      memory_order_release);
	return 0;
}

int
iau2ts_line_ready(struct iau2ts_f *f, unsigned core, uint64_t now, uint8_t line[64], uint32_t *ring_idx)
{
	struct iau2ts *t = f->t;
	struct iau2ts_core *c = &t->core[core < IAU2TS_MAX_CORES ? core : 0];
	uint32_t fetched, i;
	uint64_t w1;

	if (core >= t->cfg.k) {
		atomic_fetch_add_explicit(&t->bad_core, 1, memory_order_relaxed);
		return 0;
	}
	if (atomic_load_explicit(&c->detached, memory_order_acquire)) {
		return 0;
	}
	fetched = atomic_load_explicit(&c->fetched, memory_order_acquire);
	ts_side(t, c, fetched, now);
	if (c->f.n == 0 || (c->f.n < 4 && now < c->f.due)) {
		return 0;
	}
	if (c->f.fpos) {
		c->f.fetched_sent = fetched;
	}
	for (i = 0; i < 4; i++) {
		w1 = c->f.pos[i][1];
		if (w1 >> 56 & IAU2_RF_VALID) {
			w1 = i + 1 == c->f.fpos ? (w1 & ~(uint64_t)UINT32_MAX) | c->f.fetched_sent : w1;
			w1 |= c->f.lap ? (uint64_t)IAU2_RF_LAP << 56 : 0;
		}
		memcpy(line + 16 * i, &c->f.pos[i][0], 8);
		memcpy(line + 16 * i + 8, &w1, 8);
	}
	memset(c->f.pos, 0, sizeof(c->f.pos));
	c->f.n = 0;
	c->f.fpos = 0;
	*ring_idx = c->f.idx;
	if (++c->f.idx >= IAU2_REC_LINES) {
		c->f.idx = 0;
		c->f.lap ^= 1;
	}
	ts_side(t, c, fetched, now);	/* the next line opens with the count */
	return 1;
}

double
iau2ts_late_ns(const struct iau2ts *t, unsigned core, double q)
{
	const uint64_t *h = t->core[core].f.late;
	uint64_t n = 0, want, s = 0;
	unsigned i;

	for (i = 0; i < IAU2TS_LATE_N; i++) {
		n += h[i];
	}
	if (n == 0) {
		return 0;
	}
	want = (uint64_t)(q * (double)n);
	want += (double)want < q * (double)n || want == 0;	/* ceil, at least 1 */
	for (i = 0; i < IAU2TS_LATE_N && (s += h[i]) < want; i++) {
	}
	return (double)(i + 1) * IAU2TS_LATE_NS;
}
