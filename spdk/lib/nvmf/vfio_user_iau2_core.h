/* SPDX-License-Identifier: BSD-3-Clause
 * IAU2 model core: the in-flight state of the IAU (review/S3_microarchitecture/spec.md 3b), pure C.
 * All state lives in struct iau2 (no globals). The engine runs as one thread or as two halves:
 *  - submit half (intake, allocation, order lists, announce) writes only the `submit` group;
 *  - completion half (receiver, finisher, record writer, watchdog) writes only the `finish` group.
 * Crossings (spec 3f): the free list is a queue, the finisher appends at the tail and allocation takes at
 * the head (single producer, single consumer, release / acquire on `returned`); in-use bytes are set by
 * allocation and cleared by the finisher, never for the same slot at the same time; each counter is an
 * add word (submit half) and a subtract word (completion half), in use = added - freed.
 * A slot reaches the completion half only through a release / acquire handoff made after its allocation.
 * Order lists: allocation writes a queue position, then advances the queue's `appended` count (release);
 * a position is reused only after the completion half has reported it free (`sq_head`, `cq_reported`, acquire; the
 * submit half keeps a copy of both, `room`, and reads them again only when that copy shows little room).
 * Drive face (spec 3c): the submit half announces appended positions (`announced`, release); a drive thread, one per
 * queue, reads only announced positions (acquire) and is the only writer of the queue's `read_upto` word.
 * Completion queues (spec 3c, 3d) live in the IAU: the drive thread writes the next position of its queue, the status
 * word with the phase tag last (release), and is the only writer of `cq_written`; the completion half consumes the
 * entries in order by phase tag (acquire), as a host does. The drive never finds a queue full: intake keeps at most
 * P - 1 commands per queue beyond the completions the drive has been told of (D-035 amended): `cq_reported`, stored
 * (release) by iau2_cq_doorbell_done after the glue wrote the head to the drive's doorbell, read by intake (acquire).
 * Records (spec 3d): the completion half alone writes the per-core staging lines (`stage`). Intake rejections reach
 * them through a per-core single-producer single-consumer mailbox (`rej`, `rej_pushed` release, `rej_taken` acquire).
 * Watchdog and control (spec 3e): the return memory's state byte of an in-use slot is written by the completion half
 * only (release), and admission publishes a slot to the sweep by its in-use byte (release after the memories). Control
 * descriptors arrive at intake (submit half), which does their submit part at once and hands them on through the
 * control queue (`ctl`, SPSC): RETRY and GIVEUP are taken at intake (`decided` = `noticed`, release; RETRY re-appends
 * the slot there), ABORT compacts the unannounced tails and hands the cancelled slots on through the cancel ring,
 * DRIVE_DOWN stops intake and announce. The completion half executes them in order (records, frees, bounded walks);
 * DRIVE_RETRY_ALL / GIVEUP_ALL hand their queue reset, re-appends and bring-up back through the requeue ring (`app`).
 * Record writer on its own thread (Task 14d step 2, cfg.r_thread, design docs/superpowers/iau2/engine_scaling.md 1.2):
 * the completion half then splits into the finisher F (receiver, finisher, watchdog, control: everything above but the
 * staging lines) and the record writer R (iau2_line_ready: the staging lines, the send rule, FETCHED, the mailbox).
 * F's records reach R through a per-core single-producer single-consumer queue (`fq`): F writes them and releases them
 * (`fq_pushed`) only in iau2_publish, after the free counts, so a slot is free in the submit half's view before any line
 * reporting its free goes out; R takes them in order (`fq_taken`, release) and stages them as F staged them before. A
 * DETACH ends with a mark in the queue: R resets the core's record writer state there, and the DETACH counts as taken
 * only once R took the mark.
 */
#ifndef SPDK_VFIO_USER_IAU2_CORE_H
#define SPDK_VFIO_USER_IAU2_CORE_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "spdk/nvme_spec.h"
#include "spdk_internal/iau2_abi.h"

#define IAU2_NONE UINT32_MAX	/* no slot */
#define IAU2_MAX_DRIVES 128	/* 7-bit drive field */
#define IAU2_MAX_QUEUES 128	/* SSD queues per tile, goal build (spec 3f) */
#define IAU2_REJ_N 16		/* rejection mailbox per core, two-position exceptions (model only, power of two) */
#define IAU2_CTL_N 64		/* control queue, intake to completion half (model only) */
#define IAU2_ROOM_LOW 128	/* room cache: re-read below this (Task 14d; queues of 129 positions or fewer always re-read) */
#ifndef IAU2_FQ_N
#define IAU2_FQ_N 64		/* finisher-to-writer queue per core, record positions (a power of two; a test build shrinks it) */
#endif
#define IAU2_FQ_LOW 2		/* of those, the last positions only the watchdog and control fill (the line reservation's) */
#define IAU2_QF_LOW 0x40	/* queue entries only: the flags bit of a watchdog or control record (never in a line) */
_Static_assert((IAU2_FQ_N & (IAU2_FQ_N - 1)) == 0 && IAU2_FQ_N >= IAU2_FQ_LOW + 2, "an exception fits the finisher's part");

struct iau2_cfg {
	uint32_t slots;            /* 1 .. IAU2_SLOTS */
	uint32_t cores;            /* 1 .. IAU2_REG_MAX_CORES */
	uint32_t guarantee;        /* slots guaranteed per core; cores x guarantee <= slots, the rest is the shared pool */
	uint32_t drives;           /* 0 .. ; drives x queues_per_drive <= IAU2_MAX_QUEUES */
	uint32_t queues_per_drive; /* queue index = drive x queues_per_drive + i (fixed layout, spec 3b) */
	uint32_t positions;        /* per queue, a power of two, 2 .. IAU2_QUEUE_POSITIONS */
	uint64_t hold_ns;          /* partial record line hold time (spec 3d send rule), 0 = send at once */
	uint64_t tick_ns;          /* watchdog tick (spec 3b), 0 = no watchdog; an IO times out 1 to 3 ticks after admission */
	uint8_t r_thread;          /* 1: the record writer runs apart from the finisher (3 engine roles), see above */
	/* pass-through (D-036): host address of the 64-byte command of core `core` (through that core's endpoint) to a
	 * pointer the model can read, NULL if unmapped; called by intake only, which copies the command (T9 review: no
	 * drive thread reads host memory, so a core's drop covers every reader) */
	void *(*host_ptr)(void *ctx, unsigned core, uint64_t addr, size_t len);
	void *host_ctx;
};

/* Per drive (spec 3c, about 100 bits): set up before the engine runs. */
struct iau2_drive_cfg {
	uint32_t nsid;
	uint32_t block_size;       /* bytes */
	uint32_t max_blocks;       /* transfer limit in blocks, 1 .. 65,536 */
	uint32_t queues;           /* 1 .. cfg.queues_per_drive */
};
struct iau2_drive {
	struct iau2_drive_cfg cfg;
	uint8_t attached;          /* stored last by iau2_drive_attach (release): the completion half reads it (acquire) */
	uint8_t up;                /* 1 up; 0 after DRIVE_DOWN (busy at intake, no announce); 2 queues reset, re-appends
	                              under way (busy at intake, announce) until DRIVE_RETRY_ALL / GIVEUP_ALL is done */
	uint8_t gate;              /* IAU2_GATE_*, submit half (stores seq_cst: the completion pass reads it) */
	uint32_t fresh;            /* submit half: sets of fresh queues so far (gate FRESH) */
};
/* The drive's queues as the target binds them (the glue's ATTACH / DOWN requests; NONE: a drive attached without the
 * target, its queues always there). NEW: attached, not every queue bound yet; RUN: all bound, at the model's positions;
 * DOWN: a queue unbound since (positions stale); FRESH: every queue bound anew since, none sent a command. Only NONE and
 * RUN bring the drive up or take re-appends; a DRIVE_RETRY_ALL / GIVEUP_ALL resets the queues only of a FRESH set it
 * has not reset yet, and the reset makes the drive RUN. Without one (D-039): RETRY_ALL is answered Command Sequence
 * Error; GIVEUP_ALL gives every IO of the drive up with its status, resets nothing and leaves the drive down. */
enum { IAU2_GATE_NONE, IAU2_GATE_NEW, IAU2_GATE_RUN, IAU2_GATE_DOWN, IAU2_GATE_FRESH };
#define IAU2_GATE_OK(dr) ((dr)->gate == IAU2_GATE_NONE || (dr)->gate == IAU2_GATE_RUN)

/* Command memory (about 152 bits plus 3 flag bits): written at allocation, read when the drive fetches the command. */
struct iau2_cmd {
	uint64_t slba;
	uint64_t buf;
	uint16_t nlb;              /* block count minus 1 */
	uint8_t  op;
	uint8_t  flags;            /* IAU2_F_* */
	uint16_t nent;             /* with IAU2_F_LIST: list entries minus 1 (D-036) */
};

/* Return memory (about 96 bits): written at allocation, read when the completion arrives. */
struct iau2_ret {
	uint64_t cb_arg;
	uint8_t  cb_idx;
	uint8_t  core;
	uint8_t  drive;
	uint8_t  state;            /* IAU2_RS_* */
};
#define IAU2_RS_TICK   0x03	/* 2-bit tick stamp written at allocation, refreshed by RETRY */
#define IAU2_RS_PARKED 0x04	/* no timeout, completions not taken: awaiting the core's decision (with NOTICE) or the
				   drive's reset (without) */
#define IAU2_RS_POOL   0x08	/* the slot is charged to the shared pool, not to its core's guarantee */
#define IAU2_RS_NOTICE 0x10	/* an ERROR or TIMEOUT exception invited the core's RETRY or GIVEUP */
#define IAU2_RS_OUT    0x20	/* timed out, or resent by DRIVE_RETRY_ALL while its notice awaits the decision: the
				   drive may still hold the command */
#define IAU2_RS_CB     0x40	/* the callback record went out; without NOTICE quarantined (or orphaned): freed silently
				   at its completion or its drive's reset; with NOTICE done, freed by the decision (with
				   OUT too, a DRIVE_GIVEUP_ALL of a dead drive: quarantined by the decision, OUT cleared by
				   the late completion) */
#define IAU2_RS_WAIT   0x80	/* marked by a dead drive's DRIVE_GIVEUP_ALL: never announced, not at the drive */

/* A slot's memories in one 64-byte line (Task 14c): allocation writes them, the drive reads the command, the
 * completion half the return memory and the in-use byte. Slots come back in completion order, so in separate arrays
 * the neighbours of a slot belonged to other IOs and every access of another thread was a miss. */
struct iau2_slot {
	struct iau2_cmd cmd;
	struct iau2_ret ret;
	uint8_t in_use;            /* relaxed atomic stores */
} __attribute__((aligned(64)));

/* Control command, intake to completion half (spec 3e). */
struct iau2_ctl {
	uint64_t arg;              /* the answer record's callback argument (descriptor buf) */
	uint32_t n;                /* RETRY, GIVEUP: the slot; ABORT: IOs cancelled at intake, in the cancel ring;
	                              DRIVE_RETRY_ALL / GIVEUP_ALL: the fresh set seen at intake (0 gate NONE, IAU2_NONE
	                              not FRESH) */
	uint16_t status;           /* GIVEUP: the callback record's status */
	uint8_t op, core, drive, cb_idx;
	uint8_t ep;                /* RETRY, GIVEUP: the slot's exception count when taken (stale once it moved on) */
};
/* Requeue entry, completion half to submit half: a slot to re-append, or a drive's queue reset or bring-up. */
struct iau2_app {
	uint32_t slot;             /* IAU2_APP_SLOT */
	uint32_t gen;              /* the drive's DRIVE_DOWN count it belongs to: stale once intake took a newer one */
	uint8_t kind, drive;
};
enum { IAU2_APP_SLOT, IAU2_APP_RESET, IAU2_APP_UP };

/* Record writer state of one core (completion half): the staging line and its send-rule timer (spec 3d). */
struct iau2_stage {
	struct iau2_rec pos[4];    /* positions not staged are zero (padding) */
	uint8_t n;                 /* positions staged; 4 = full or closed */
	uint8_t fpos;              /* 1 + position of the staged FETCHED record, 0 = none */
	uint8_t lap;               /* record ring lap parity */
	uint8_t seen;              /* a record arrived before (last_ns valid) */
	uint8_t resv;            /* positions of this line the watchdog or control reserved: theirs did not fit the last */
	uint8_t resv_next;         /* the same for the next line (a reservation lasts one line) */
	uint32_t idx;              /* record ring line written next */
	uint32_t rec_lines;        /* the core's record ring size in lines, IAU2_REC_LINES unless registered otherwise */
	uint32_t fetched_sent;     /* fetched count last reported */
	uint32_t rej_taken;        /* mailbox entries drained */
	uint64_t first_ns;         /* the line's first record arrived */
	uint64_t last_ns;          /* the core's previous record arrived */
	uint64_t due_ns;           /* the line is sent at this time, or when full */
};

struct iau2 {
	struct iau2_cfg cfg;
	uint32_t pool_size;        /* slots - cores x guarantee */
	uint32_t drives_hi;        /* 1 + the highest drive attached (release by iau2_drive_attach): the passes' loop bound */
	struct iau2_slot *sl;      /* [slots] command, return memory, in-use byte */
	struct spdk_nvme_cmd *pt;  /* [slots] pass-through commands, copied at intake */
	uint16_t *list;            /* [slots] free list ring; not written before the first slot comes back */
	uint16_t *order;           /* [drives x queues_per_drive x positions] slot at each queue position */
	struct spdk_nvme_cpl *cq;  /* [drives x queues_per_drive x positions] the drives' completion queues */
	uint8_t *noticed;          /* [slots] ERROR and TIMEOUT exceptions of the slot, mod 256 (completion half) */
	uint8_t *decided;          /* [slots] = noticed when a RETRY or GIVEUP was taken for that exception (submit half) */
	uint8_t *notices;          /* [slots] notices since the slot's admission, saturating (completion half; exc.notices) */
	uint8_t *timeouts;         /* [slots] of those, TIMEOUTs (exc.timeouts) */
	uint16_t *cancel;          /* [slots] cancel ring: slots ABORT took out of the order lists (submit half) */
	struct iau2_app *app;      /* [slots] requeue ring (completion half) */
	struct iau2_ctl ctl[IAU2_CTL_N]; /* control queue (submit half) */
	struct iau2_drive drive[IAU2_MAX_DRIVES];
	struct {
		uint32_t fresh;    /* first pass: next never-used slot number */
		uint32_t head;     /* free list position to take next */
		uint32_t taken;    /* slots taken from the free list */
		uint32_t seen;     /* last value of finish.returned read */
		uint32_t pool_added;
		uint32_t added[IAU2_REG_MAX_CORES];	/* all takes of the core: a gauge for iau2_core_in_use, not read by iau2_take */
		uint32_t guar_added[IAU2_REG_MAX_CORES];	/* A-24: of added, the takes not charged to the pool */
		uint32_t appended[IAU2_MAX_QUEUES];  /* commands appended to the queue's order list */
		uint32_t announced[IAU2_MAX_QUEUES]; /* of those, announced to the drive (doorbell tail) */
		uint32_t fetched[IAU2_REG_MAX_CORES];    /* descriptor lines fetched, cumulative (spec 3a) */
		uint32_t rej_pushed[IAU2_REG_MAX_CORES]; /* rejections put in the core's mailbox */
		uint32_t ctl_pushed, cancel_pushed, app_taken;
		uint32_t stale;    /* RETRY or GIVEUP naming no slot whose exception awaits this core's decision */
		uint32_t downs[IAU2_MAX_DRIVES];     /* DRIVE_DOWN descriptors taken at intake */
	} submit __attribute__((aligned(64)));
	/* Task 14d room cache (submit half only): finish.sq_head and finish.cq_reported as intake last read them. Both are
	 * cumulative and only grow between resets, so the cached room is never above the live room; iau2_pick reads the
	 * live words again only when the drive's best cached room is below IAU2_ROOM_LOW (0 included: BUSY stays exact).
	 * A queue reset (IAU2_APP_RESET) zeroes it with the queue. */
	struct {
		uint32_t head[IAU2_MAX_QUEUES];
		uint32_t cqr[IAU2_MAX_QUEUES];
	} room __attribute__((aligned(64)));
	/* one line per queue: each queue's drive thread writes only its own (no false sharing between drive threads) */
	struct {
		uint32_t read_upto;  /* commands the drive has read from the queue */
		uint32_t cq_written; /* completions the drive has written to the queue */
	} face[IAU2_MAX_QUEUES] __attribute__((aligned(64)));
	/* Task 14c: the words the submit half reads (returned, guar_freed, pool_freed; tick and the control counters;
	 * sq_head, cq_reported; freed is published beside guar_freed for iau2_core_in_use only) sit apart from the per-IO
	 * words of the completion half, and the free counts are published once per completion-half call (iau2_publish), so
	 * the submit half's reads hit unless something changed */
	struct {
		uint32_t returned; /* slots appended to the free list, published */
		uint32_t pool_freed;
		uint32_t freed[IAU2_REG_MAX_CORES];	/* all frees of the core: a gauge for iau2_core_in_use, not read by iau2_take */
		uint32_t guar_freed[IAU2_REG_MAX_CORES];	/* A-24: of freed, the slots not charged to the pool */
		uint32_t tick __attribute__((aligned(64)));	/* watchdog tick number, stored when it changes */
		uint32_t ctl_taken, cancel_taken, app_pushed;
		/* DETACH under way (release): no records of the core; it may register again once clear (the writer reads it) */
		uint8_t detached[IAU2_REG_MAX_CORES];
		uint32_t tail __attribute__((aligned(64)));	/* free list position to append next (the half's own from here) */
		uint32_t returned_n, pool_freed_n, freed_n[IAU2_REG_MAX_CORES]; /* the counts, published by iau2_publish */
		uint32_t guar_freed_n[IAU2_REG_MAX_CORES];	/* the guar_freed counts, published with freed_n */
		uint32_t freed_mask;	/* cores whose freed_n and guar_freed_n are not published yet */
		uint32_t fq_n[IAU2_REG_MAX_CORES];	/* 3 roles: positions written to the core's queue */
		uint32_t fq_seen[IAU2_REG_MAX_CORES];	/* fq_taken as last read */
		uint32_t fq_mask;	/* cores with positions written and not yet released */
		uint32_t dropped;  /* completions for no slot in use at the queue's drive, duplicates, during a reset */
		uint32_t timeouts, late; /* late: completions after a timeout (delivered, or freeing a quarantined slot) */
		uint32_t quarantined;    /* slots with IAU2_RS_CB and no NOTICE, now */
		uint32_t sweep;    /* the watchdog's next slot */
		uint8_t wd_stopped; /* the last iau2_watchdog call with a budget stopped early (a full staging line) */
		uint32_t walk, wn; /* the current control command's next slot, slots it affected */
		uint16_t status;   /* its answer's status */
		uint8_t phase;     /* of the current walk command: 0 not started, 1 walking, 2 (3 roles, DETACH) the
				      writer has its mark to take, 3 only the answer left */
		uint8_t dead;      /* the current DRIVE_GIVEUP_ALL finds no fresh queue set: nothing reset (D-039) */
		uint8_t down[IAU2_MAX_DRIVES];       /* DRIVE_DOWN executed, no DRIVE_RETRY_ALL / GIVEUP_ALL since */
		uint32_t downs[IAU2_MAX_DRIVES];     /* DRIVE_DOWN executed */
		/* submission-queue head the drive last reported, cumulative (positions the drive passed since the queue's
		 * reset, mod 2^32), stored once per iau2_finish_poll; never beyond `announced` (a stale or stray sqhd is
		 * not taken) */
		uint32_t sq_head[IAU2_MAX_QUEUES] __attribute__((aligned(64)));
		uint32_t completed[IAU2_MAX_QUEUES]; /* completion queue entries consumed */
		uint32_t cq_rung[IAU2_MAX_QUEUES];     /* of those, in the head iau2_cq_doorbell last returned */
		/* Task 14d step 4: of the consumed entries, the dropped ones (strays, duplicates, a drive being reset):
		 * no command of the queue, so they free no room; and the commands' entries in cq_rung */
		uint32_t strays[IAU2_MAX_QUEUES], rung_cmds[IAU2_MAX_QUEUES];
		/* commands' entries (strays left out) in the head the glue has written to the drive: room at intake */
		uint32_t cq_reported[IAU2_MAX_QUEUES] __attribute__((aligned(64)));
		uint32_t reset[IAU2_MAX_DRIVES];     /* the fresh set the drive's last queue reset took */
	} finish __attribute__((aligned(64)));
	struct iau2_stage stage[IAU2_REG_MAX_CORES] __attribute__((aligned(64)));	/* record writer */
	struct iau2_rec rej[IAU2_REG_MAX_CORES][IAU2_REJ_N][2]; /* rejection mailboxes, written by the submit half */
	/* 3 roles: the finisher-to-writer queues. An entry is a record, an exception's two positions in turn; IAU2_QF_LOW
	 * in its flags for the watchdog's and control's; a position without IAU2_RF_VALID is a DETACH mark */
	struct iau2_rec fq[IAU2_REG_MAX_CORES][IAU2_FQ_N] __attribute__((aligned(64)));
	uint32_t fq_pushed[IAU2_REG_MAX_CORES] __attribute__((aligned(64)));	/* finisher: released (iau2_publish) */
	uint32_t fq_taken[IAU2_REG_MAX_CORES] __attribute__((aligned(64)));	/* writer: taken (release) */
};

/* CONTROL: a control descriptor taken (iau2_abi.h says which record answers it); AGAIN: the control queue is full,
 * nothing done, present the descriptor again later. */
enum iau2_admit_res { IAU2_A_ADMITTED, IAU2_A_BUSY, IAU2_A_BAD, IAU2_A_EMPTY, IAU2_A_CONTROL, IAU2_A_AGAIN };

/* 0, or -EINVAL for a bad config, -ENOMEM; reset state: nothing in use, counters zero, no drive attached. */
int iau2_init(struct iau2 *a, const struct iau2_cfg *cfg);
void iau2_fini(struct iau2 *a);
/* Set-up, or the submit half while the engine runs: 0 (the drive is attached and up) or -EINVAL. */
int iau2_drive_attach(struct iau2 *a, unsigned drive, const struct iau2_drive_cfg *dc);
/* Submit half. A slot from the core's guarantee or else from the shared pool; IAU2_NONE when neither has one. */
uint32_t iau2_slot_alloc(struct iau2 *a, unsigned core);
/* Completion half. The slot must be in use (the finisher validates before freeing). */
void iau2_slot_free(struct iau2 *a, uint32_t slot);
/* Submit half, spec 3a steps 5 and 6. ADMITTED: slot written and appended to a queue; BUSY / BAD: out[0..1] holds the
 * two-position exception, nothing else done (the caller passes it to iau2_reject_push); EMPTY (op NONE): nothing done.
 * Control ops (spec 3e): CONTROL, AGAIN, or BUSY for a RETRY that cannot re-append now (the slot in out[1]). */
enum iau2_admit_res iau2_admit(struct iau2 *a, unsigned core, const struct iau2_desc *d, struct iau2_rec out[2]);
/* Submit half, spec 3c doorbells: announce every appended command of the queue; the new submission-queue tail for the
 * drive's doorbell, or -1 when nothing is new or the drive is down. */
int iau2_announce(struct iau2 *a, unsigned queue);
/* Submit half, spec 3e: take the completion half's queue resets, re-appends and bring-ups (DRIVE_RETRY_ALL,
 * DRIVE_GIVEUP_ALL); call once per pass. Entries taken; stops at a re-append that finds no queue room yet. */
int iau2_requeue_poll(struct iau2 *a);
/* Completion half, spec 3e: execute the control commands in order; a walk (drive down, try all again, give all up,
 * detach) visits at most budget slots per call. Precondition of DRIVE_RETRY_ALL / GIVEUP_ALL that reset (a drive
 * without the target's gate, or with a FRESH set): the drive was reset after DRIVE_DOWN, before the command was sent, and
 * its thread touches none of that drive's queues from then until a
 * doorbell written after iau2_requeue_poll took the queue reset (IAU2_APP_RESET): the command zeroes the queue state,
 * the completion queues and the drive-face words. Precondition of DETACH: intake serves no descriptor of that core
 * from the DETACH until the core registers again (its record writer state, the mailbox's rej_taken included, is reset
 * by plain stores; 3 roles: by the writer, at a mark in the core's queue, before the DETACH counts as taken). Nonzero
 * when it did work; 0 when idle or waiting for a full staging line (send it; 3 roles: a full queue, or the writer to
 * take the mark) or the requeue ring. */
int iau2_control_poll(struct iau2 *a, uint64_t now_ns, unsigned budget);
/* Completion half, spec 3b / 3e: the tick number from now_ns, then the sweep visits at most budget slots; an in-use
 * slot neither parked nor with IAU2_RS_CB whose stamp is two ticks old is parked with a TIMEOUT exception (a detached
 * core's slot is quarantined silently). Every slot must be visited at least once per tick. Timeouts reported; the
 * sweep stops early at a full staging line (3 roles: a full queue). */
int iau2_watchdog(struct iau2 *a, uint64_t now_ns, unsigned budget);
/* Drive face, spec 3c: the drive reads n entries from position pos; each announced one is built from its slot (command
 * id = slot), the others come back zeroed; advances the queue's read_upto. Commands returned, or -EINVAL. */
int iau2_drive_read_sq(struct iau2 *a, unsigned queue, unsigned pos, unsigned n, struct spdk_nvme_cmd *out);
/* Drive face: entries first .. first + n - 1 of the slot's computed PRP list (buffer page + (entry + 1) x 4 KiB);
 * 0, or -EINVAL outside the slots or the one list page, or for a slot not in use at `drive` (spec 3e: an SSD reads
 * only the lists of slots sent to it). */
int iau2_drive_read_list(struct iau2 *a, unsigned drive, unsigned slot, unsigned first, unsigned n, uint64_t *out);
/* Drive face, spec 3d step 1: the drive writes its next completion to the queue's completion queue, phase tag set
 * here; 0, or -EINVAL for no such queue. */
int iau2_drive_write_cpl(struct iau2 *a, unsigned queue, const struct spdk_nvme_cpl *cpl);
/* Completion half, spec 3d steps 2-7: consume the queue's completions in order; how many. Stops early when a record
 * does not fit its core's staging line (3 roles: its queue): send that line (iau2_line_ready), then poll again. */
int iau2_finish_poll(struct iau2 *a, unsigned queue, uint64_t now_ns);
/* Completion half, a hint (Task 14c): the slot lines of the queue's next n completions fetched for writing, so a pass
 * that prefetches every queue first overlaps their misses; changes nothing. */
void iau2_finish_prefetch(struct iau2 *a, unsigned queue, unsigned n);
/* Completion half, spec 3c "completions consumed": the CQ head position for the drive's CQ head doorbell after
 * min(64, P / 2) unreported completions, or when the queue is idle with at least one unreported; -1 otherwise. */
int iau2_cq_doorbell(struct iau2 *a, unsigned queue);
/* Completion half: the glue has written the head iau2_cq_doorbell last returned to the drive's doorbell; only now do
 * those completions count as free room at intake (the drive's own view of its completion queue). */
void iau2_cq_doorbell_done(struct iau2 *a, unsigned queue);
/* Submit half: hand a rejection (iau2_admit's out[0..1]) to the core's record writer; 0, or -EAGAIN while the
 * mailbox is full (keep the answer and push it again; intake still never waits for a slot or a queue). */
int iau2_reject_push(struct iau2 *a, unsigned core, const struct iau2_rec rec[2]);
/* Record writer (completion half; 3 roles: the writer's thread, which first stages the finisher's queued records of the
 * core), spec 3d send rule: when a line is due, fill line[] (8-byte aligned; LAP stamped) and return the record ring
 * line to write it to (with iau2_line_store); -1 when none is due or the core is detaching. */
int iau2_line_ready(struct iau2 *a, unsigned core, uint64_t now_ns, uint8_t line[64]);

/* Submit half, spec 3a: the core's cumulative count of descriptor lines fetched (reported in FETCHED records). */
static inline void
iau2_set_fetched(struct iau2 *a, unsigned core, uint32_t lines)
{
	__atomic_store_n(&a->submit.fetched[core], lines, __ATOMIC_RELEASE);
}

/* Write a record line to the core's ring (iau2_abi.h rule): positions 1 to 3, position 0's first half, then its second
 * half (cdw0, status, cb_idx, flags) by one 8-byte release store. dst is 64-byte aligned. */
static inline void
iau2_line_store(void *dst, const uint8_t line[64])
{
	uint64_t w;
	unsigned i;

	/* 8-byte words (iau2_line_ready writes line so): a wider load of them would wait for the store buffer */
	for (i = 2; i < 8; i++) {
		memcpy(&w, line + 8 * i, 8);
		__atomic_store_n((uint64_t *)((uint8_t *)dst + 8 * i), w, __ATOMIC_RELAXED);
	}
	memcpy(&w, line, 8);
	__atomic_store_n((uint64_t *)dst, w, __ATOMIC_RELAXED);
	memcpy(&w, line + 8, 8);
	__atomic_store_n((uint64_t *)((uint8_t *)dst + 8), w, __ATOMIC_RELEASE);
}

/* All the core's slots in use, pool slots included: a gauge for the tests (test_iau2_core, test_iau2_drive, test_iau2_glue,
 * nvme_iau2_ut); iau2_take reads iau2_core_guar_in_use (A-24) */
static inline uint32_t
iau2_core_in_use(const struct iau2 *a, unsigned core)
{
	/* freed first: it never exceeds the added count read after it, so the difference cannot wrap */
	uint32_t freed = __atomic_load_n(&a->finish.freed[core], __ATOMIC_ACQUIRE);

	return __atomic_load_n(&a->submit.added[core], __ATOMIC_RELAXED) - freed;
}

/* A-24: the core's slots in use not charged to the pool; its guarantee is free while this is below cfg.guarantee */
static inline uint32_t
iau2_core_guar_in_use(const struct iau2 *a, unsigned core)
{
	/* freed first, as above */
	uint32_t freed = __atomic_load_n(&a->finish.guar_freed[core], __ATOMIC_ACQUIRE);

	return __atomic_load_n(&a->submit.guar_added[core], __ATOMIC_RELAXED) - freed;
}

static inline uint32_t
iau2_pool_in_use(const struct iau2 *a)
{
	/* freed first, as above */
	uint32_t freed = __atomic_load_n(&a->finish.pool_freed, __ATOMIC_ACQUIRE);

	return __atomic_load_n(&a->submit.pool_added, __ATOMIC_RELAXED) - freed;
}

#endif
