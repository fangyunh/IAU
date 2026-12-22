/* IAU2 host-engine contract: the single source for the host driver (lib/nvme) and the target engine (lib/nvmf).
 *
 * Rules.
 *  - The engine writes a record line's positions 1 to 3 first and position 0 last. The host treats a line as
 *    present when position 0 has VALID and the expected LAP, then consumes positions until one lacks VALID.
 *    Position 0's bytes 8-15 (cdw0, status, cb_idx, flags) are one 8-byte release store; the host tests them with one
 *    8-byte acquire load. LAP is 0 on the ring's first pass, 1 on the second, and so on.
 *  - The host doorbell is a store of the cumulative descriptor count to its registration block (IAU2_REG_DOORBELL)
 *    followed by the c ns spin.
 *  - The registration block lives in the IAU2 page of BAR0 (0x6000), next to the old IAU page; the target's
 *    sparse-mmap area must be extended to cover it (done in Task 8, spdk/lib/nvmf/vfio_user.c ~line 6010 iov_len).
 *    One 64 B block per core (32 cores), one cache line each, so doorbells of different cores never share a line.
 *    The host writes IAU2_REG_REGISTERED last; the engine maps the rings only once it is set. The doorbell counts
 *    from 0 at each registration. Block n is core n (IAU2_REG_CORE_ID = n); a bad block (core id, ring sizes not
 *    IAU2_DESC_LINES / IAU2_REC_LINES, ring address 0 or not 64-byte aligned, core already registered) is refused
 *    and never mapped until the host stores 0 there. Once the engine has executed a DETACH it stores 0 in
 *    IAU2_REG_REGISTERED; the host frees the rings or registers again only after it reads that 0.
 *  - Records. Every admitted IO gets exactly one final record: a plain one (status as the drive gave it, or as GIVEUP
 *    named it) or an exception of kind ABORTED; a descriptor that is not admitted gets one exception of kind BUSY
 *    (try again) or BAD_DESC. Exceptions of kind ERROR and TIMEOUT are notices, not callbacks: the slot is held and
 *    the core answers with RETRY or GIVEUP quoting the slot. The slot stays in use until that answer, also when the
 *    IO's final record goes out first (late completion, ABORT, DRIVE_GIVEUP_ALL; the answer then only frees it), so an
 *    answer never reaches a reused slot. IAU2_X_LATE is not sent (a late completion is counted). A notice carries
 *    the IO's notice count since admission (exc.notices: the retries a driver's policy bounds, without per-IO state).
 *  - BUSY names the refused descriptor's ring position (exc.line, exc.half; Task 12b): the host keeps no copy of a
 *    descriptor and sends it again from its ring. Rule: a FETCHED count covering that line is never reported before the
 *    BUSY record (a FETCHED record ahead of it, in an earlier line or earlier in its line, reports at most exc.line),
 *    so the host has not reused the position when it reads the BUSY.
 *  - Control descriptors (spec 3e), drive in w0 bits 16-22 where one is named, callback index in w0 bits 40-47:
 *    RETRY, GIVEUP: lba = the slot of a notice this core has not answered yet (else ignored and counted). RETRY
 *      resends the command when the drive no longer holds it, else (timed out) restarts its timer; its outcome comes
 *      later as usual. BUSY (exception slot = the slot) when the drive is not up (status Namespace Not Ready; Task
 *      12b) or has no queue room (status 0): send it again.
 *      GIVEUP: one final plain record, status = w0 bits 24-39 (the driver passes the ERROR notice's status, or
 *      Command Abort Requested for a timeout), cdw0 = buf bits 0-31 (the ERROR notice's cdw0; Task 12b). A timed-out
 *      slot stays out of use until its late completion or its drive's reset. A late completion that arrives before
 *      the answer is delivered at once as the final record (its real status, also an error: the driver's retry
 *      policy no longer applies to it); the answer then only frees the slot.
 *    ABORT: cb_arg = the argument to match. This core's IOs to that drive not yet announced to it get an ABORTED
 *      exception (Command Abort Requested, Do Not Retry); announced ones run on. One answer record follows.
 *    DRIVE_DOWN: intake answers that drive busy (Namespace Not Ready) and nothing more is announced to it; every IO
 *      waiting for or at it is parked. After the drive's reset, DRIVE_RETRY_ALL resends them all or DRIVE_GIVEUP_ALL
 *      ends each with an ABORTED exception, status = w0 bits 24-39 (Task 12c; the driver passes native SPDK's reset
 *      status, Aborted - By Request); quarantined slots are freed silently. Both also
 *      cover a slot whose notice awaits the answer: resent, it is then answered as a timed-out one; ended, the
 *      answer only frees it. D-039 (the target's drives): DRIVE_RETRY_ALL needs DRIVE_DOWN and every I/O queue of
 *      the drive deleted and created again since it last ran (else Command Sequence Error, nothing reset).
 *      DRIVE_GIVEUP_ALL needs DRIVE_DOWN only; with the queues created again it acts as above (reset, drive up);
 *      without, the drive is dead: every IO of it gets one final plain record with status = w0 bits 24-39 (as
 *      GIVEUP), the drive stays down, no queue state is reset; a slot that may still be at the drive stays out of
 *      use (quarantined; one whose notice awaits the answer: the answer quarantines it) until its late completion
 *      or a later reset of the drive. Answer cdw0 = IOs given up.
 *    DETACH: this core's IOs become orphans (no record, freed at completion; at a timeout quarantined); its record
 *      ring state is cleared so the core number can register again. No answer. The engine serves no further
 *      descriptor of that core until it registers again (the clearing takes no handshake with intake).
 *    Answer record (ABORT and the drive commands): plain, cb_arg = descriptor buf, cb_idx from w0, sent when the
 *      command is done. cdw0: ABORT bit 0 = 0 if an IO was cancelled, 1 if none (as NVMe Abort); drive commands the
 *      number of IOs parked, resent or ended. Status 0, Invalid Namespace or Format for a drive not attached, Command
 *      Sequence Error for RETRY_ALL / GIVEUP_ALL without a DRIVE_DOWN before, or (the target's drives) for RETRY_ALL
 *      before every one of the drive's I/O queues was deleted and created again since it last ran.
 */
#ifndef SPDK_INTERNAL_IAU2_ABI_H
#define SPDK_INTERNAL_IAU2_ABI_H

#include <stdint.h>

/* Descriptor, host to IAU: 32 bytes, two per 64-byte ring line. */
struct iau2_desc {
	uint64_t w0;      /* bits 0-7 op (0 = empty), 8-15 flags, 16-22 drive, 23 reserved,
	                     24-39 block count minus 1 (DSM: ranges minus 1; GIVEUP: the record's status), 40-47 callback
	                     index, 48-63 with IAU2_F_LIST: list entries minus 1, else reserved */
	uint64_t lba;     /* starting block; RETRY, GIVEUP: slot number; DSM: bits 0-2 attributes (cdw11) */
	uint64_t buf;     /* buffer address; with IAU2_F_LIST: address of a list of 16-byte SGL Data Block descriptors;
	                     DSM: address of the range list; PASSTHRU: address of a 64-byte command (read at intake);
	                     ABORT, drive commands: the answer record's callback argument; GIVEUP: the record's cdw0 */
	uint64_t cb_arg;  /* callback argument; ABORT: the argument to match */
};
enum iau2_op {
	IAU2_OP_NONE = 0, IAU2_OP_READ = 1, IAU2_OP_WRITE = 2, IAU2_OP_FLUSH = 3,
	IAU2_OP_WRITE_ZEROES = 4, IAU2_OP_COMPARE = 5, IAU2_OP_VERIFY = 6, IAU2_OP_DSM = 7,
	IAU2_OP_PASSTHRU = 8,
	IAU2_OP_RETRY = 0x80, IAU2_OP_GIVEUP = 0x81, IAU2_OP_ABORT = 0x82,
	IAU2_OP_DRIVE_DOWN = 0x83, IAU2_OP_DRIVE_RETRY_ALL = 0x84,
	IAU2_OP_DRIVE_GIVEUP_ALL = 0x85, IAU2_OP_DETACH = 0x86,
};
#define IAU2_F_FUA           0x01
#define IAU2_F_LIMITED_RETRY 0x02
#define IAU2_F_LIST          0x04

/* Record, IAU to host: 16 bytes, four per 64-byte ring line. */
struct iau2_rec {
	uint64_t cb_arg;
	uint32_t cdw0;    /* result word; FETCHED record: cumulative descriptor lines fetched */
	uint16_t status;  /* NVMe status field, phase bit clear */
	uint8_t  cb_idx;
	uint8_t  flags;
};
#define IAU2_RF_VALID   0x01
#define IAU2_RF_EXC     0x02   /* the next record position holds struct iau2_exc */
#define IAU2_RF_FETCHED 0x04   /* carries only the fetched count, no callback */
#define IAU2_RF_LAP     0x80   /* ring lap parity, toggles at every wrap */
struct iau2_exc {              /* second record position of an exception */
	uint32_t slot; uint8_t kind; uint8_t drive;
	uint8_t notices;   /* ERROR, TIMEOUT: the IO's notices since its admission, this one included (saturates at 255) */
	uint8_t half;      /* BUSY: the refused descriptor's half of its ring line (0, 1) */
	uint32_t line;     /* BUSY: its ring line, a cumulative count of lines as FETCHED counts them */
	uint8_t timeouts;  /* ERROR, TIMEOUT: of those notices, the TIMEOUTs (saturates at 255) */
	uint8_t pad[3];
};
enum iau2_exc_kind { IAU2_X_BUSY = 1, IAU2_X_ERROR = 2, IAU2_X_TIMEOUT = 3,
	IAU2_X_ABORTED = 4, IAU2_X_LATE = 5, IAU2_X_BAD_DESC = 6 };

#define IAU2_DESC_LINES      256    /* descriptor ring, per core */
#define IAU2_REC_LINES       4096   /* record ring, per core (D-040) */
#define IAU2_SLOTS           16384
#define IAU2_QUEUE_POSITIONS 512
#define IAU2_QUEUES_PER_DRIVE 2
#define IAU2_GUARANTEE       256
#define IAU2_CB_TABLE        256

/* Registration block of core n: IAU2_REG_BASE + n * IAU2_REG_STRIDE, offsets inside the block below. */
#define IAU2_BAR0_PAGE_OFFSET 0x6000u
#define IAU2_BAR0_PAGE_SIZE  0x1000u
#define IAU2_REG_BASE        IAU2_BAR0_PAGE_OFFSET
#define IAU2_REG_STRIDE      64u
#define IAU2_REG_MAX_CORES   32u
#define IAU2_REG_END         (IAU2_REG_BASE + IAU2_REG_MAX_CORES * IAU2_REG_STRIDE)
#define IAU2_REG_DESC_ADDR   0u    /* u64 descriptor ring address */
#define IAU2_REG_REC_ADDR    8u    /* u64 record ring address */
#define IAU2_REG_DESC_LINES  16u   /* u32 descriptor ring size in lines */
#define IAU2_REG_REC_LINES   20u   /* u32 record ring size in lines */
#define IAU2_REG_CORE_ID     24u   /* u32 core id */
#define IAU2_REG_DOORBELL    32u   /* u64 cumulative descriptor count */
#define IAU2_REG_REGISTERED  40u   /* u64 written last by the host; nonzero = rings valid */

/* IAU2 window: the addresses a drive uses for the queues and page lists inside the IAU (spec 3c), above every user
 * virtual address (also with 5-level paging), fixed layout sized for the goal build (128 queues, 32,768 slots):
 * submission queue q position p (64 B), completion queue q position p (16 B), page list of slot s (one 4 KiB page,
 * address space only; PRP2 of a buffer above two pages). */
#define IAU2_WIN_QUEUES      128u
#define IAU2_WIN_SLOTS       32768u
#define IAU2_WIN_SQ          (1ull << 56)
#define IAU2_WIN_CQ          (IAU2_WIN_SQ + (uint64_t)IAU2_WIN_QUEUES * IAU2_QUEUE_POSITIONS * 64)
#define IAU2_WIN_LIST        (IAU2_WIN_CQ + (uint64_t)IAU2_WIN_QUEUES * IAU2_QUEUE_POSITIONS * 16)
#define IAU2_WIN_END         (IAU2_WIN_LIST + (uint64_t)IAU2_WIN_SLOTS * 4096)
#define IAU2_SQ_ADDR(q, p)   (IAU2_WIN_SQ + ((uint64_t)(q) * IAU2_QUEUE_POSITIONS + (p)) * 64)
#define IAU2_CQ_ADDR(q, p)   (IAU2_WIN_CQ + ((uint64_t)(q) * IAU2_QUEUE_POSITIONS + (p)) * 16)
#define IAU2_LIST_ADDR(s)    (IAU2_WIN_LIST + (uint64_t)(s) * 4096)

enum iau2_win_region { IAU2_WR_NONE, IAU2_WR_SQ, IAU2_WR_CQ, IAU2_WR_LIST };
/* Region of a drive address; *index = queue or slot, *entry = queue position or 8-byte list entry. */
static inline enum iau2_win_region
iau2_win_decode(uint64_t addr, uint32_t *index, uint32_t *entry)
{
	uint64_t o;

	if (addr >= IAU2_WIN_SQ && addr < IAU2_WIN_CQ) {
		o = (addr - IAU2_WIN_SQ) / 64;
	} else if (addr >= IAU2_WIN_CQ && addr < IAU2_WIN_LIST) {
		o = (addr - IAU2_WIN_CQ) / 16;
	} else if (addr >= IAU2_WIN_LIST && addr < IAU2_WIN_END) {
		*index = (uint32_t)((addr - IAU2_WIN_LIST) / 4096);
		*entry = (uint32_t)((addr - IAU2_WIN_LIST) % 4096 / 8);
		return IAU2_WR_LIST;
	} else {
		return IAU2_WR_NONE;
	}
	*index = (uint32_t)(o / IAU2_QUEUE_POSITIONS);
	*entry = (uint32_t)(o % IAU2_QUEUE_POSITIONS);
	return addr < IAU2_WIN_CQ ? IAU2_WR_SQ : IAU2_WR_CQ;
}

_Static_assert(sizeof(struct iau2_desc) == 32, "iau2_desc is 32 B");
_Static_assert(sizeof(struct iau2_rec) == 16, "iau2_rec is 16 B");
_Static_assert(sizeof(struct iau2_exc) == 16, "iau2_exc is 16 B");
_Static_assert(IAU2_REG_END <= IAU2_BAR0_PAGE_OFFSET + IAU2_BAR0_PAGE_SIZE, "registration blocks inside the IAU2 page");

#endif
