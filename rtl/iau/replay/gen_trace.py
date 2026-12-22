#!/usr/bin/env python3
"""Trace generator of the replay (plan Task 22): gen_trace.py --out DIR [--func] [--seeds A-B] [--ios N]

Writes DIR/<name>.trace in format v1 (cmp_replay.py) for the must build: with --func the function-row traces (F1-F4, FN-5,
F6-F11 equivalents under the ATTACH gate NONE semantics of D-RC-3), the slot-exhaustion trace `exhaust` (CP-6, A-24) and the
two probe traces of bench scoreboard limits (probe_pt_rewrite, probe_orphan_resend: run_replay.sh tolerates their scoreboard
class there only); with --seeds the random traces rand_s<seed> of --ios IOs each (default 5,000); the seeds timed(seed) picks
carry a watchdog tick and TIME events (timeouts, late completions, quarantine). No selection flag: --func --seeds 1-50.
Op codes, flags, sizes and tile status codes come from rtl/iau/layout/iau2_layout.py.

The generator keeps a model of the drive face only, enough to name the k-th command of a queue: the queue pick (most room,
ties to the lowest; room = P - 1 - (appended - min(sq head, completions reported)), every completion reported at once since
the replayers run to idle after each event), the per-core guarantee and the shared pool (A-24), the drives' up state and
the ABORT cancel of a batch's unannounced IOs, and with a tick the watchdog (an IO in use, not parked, not called back, times
out 2 ticks after its stamp: admission, a RETRY, a DRIVE_RETRY_ALL resend). Records are not modelled: the replayers are
compared with each other.
Rules every trace keeps so that both replayers see one sequential execution:
  - a control descriptor is alone in its doorbell batch: its frees never race a later take of the batch, and an ABORT never
    meets IOs of its own batch (announced or not is timing in the RTL; f8_abort_batch shows it and is excluded); a RETRY or
    GIVEUP names an IO whose notice came;
  - at most PT_N pass-through IOs hold slots at once (D-RC-9), every pass-through command address is 8-byte aligned and given
    by a MEM event (except the one unreadable case of fn5_pt);
  - the commands a DRIVE_RETRY_ALL resent are completed with status 0 and get no page-list read (their slot order is not
    modelled);
  - with a watchdog tick, every event sits at least a quarter tick from a tick boundary (f7_timeout, f11_share_detach:
    TIME steps of half a tick) or the trace steps whole ticks from an eighth of a tick on, at most TIME_EVERY lines apart (timed
    random traces), so the tile's cycles never reach the next boundary (replay.cpp's drift check);
  - bench scoreboard limits (the scoreboard tells commands apart by their content and holds no orphan past its core's DETACH):
    several FLUSHes of one drive in flight only on a drive of one queue, and no DRIVE_DOWN while two are in flight (read in
    the order the scoreboard saw their descriptors, as every batch's DESC lines come just before its DB; two queues, or a
    DRIVE_RETRY_ALL's resends in slot order, may read them in another); a scratch page (SGL list, DSM ranges, pass-through
    command) is not reused while an IO holds it; no DETACH while a RETRY_ALL's resends wait. The probe traces show the last
    two (their records and commands compare equal).
"""
import argparse
import os
import random
import sys
from collections import deque

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "layout"))
import iau2_layout as L  # noqa: E402  (python -I: the layout directory is not on the path)

POS, QPD, GUAR = L.const("POS"), L.const("QPD"), L.const("GUAR")
SLOTS, CORES, DRIVES, PT_N = (L.const("MUST_" + n) for n in ("SLOTS", "CORES", "DRIVES", "PT_N"))  # the must build (plan 5)
POOL = SLOTS - CORES * GUAR
CORE_BASE, CORE_STRIDE, SCR_OFF, DATA_BASE = 0x100000000, 0x1000000, 0x800000, 0x400000000000  # sim/env.h amap
PAGE = 1 << L.const("WIN_PAGE_LOG2")
OP_NAME = dict(WZ="WRITE_ZEROES", PT="PASSTHRU", DOWN="DRIVE_DOWN", RETRY_ALL="DRIVE_RETRY_ALL", GIVEUP_ALL="DRIVE_GIVEUP_ALL")
OP = {k: L.const("OP_" + OP_NAME.get(k, k)) for k in ("NONE", "READ", "WRITE", "FLUSH", "WZ", "COMPARE", "VERIFY", "DSM", "PT",
                                                      "RETRY", "GIVEUP", "ABORT", "DOWN", "RETRY_ALL", "GIVEUP_ALL", "DETACH")}
F_FUA, F_LR, F_LIST = L.const("F_FUA"), L.const("F_LIMITED_RETRY"), L.const("F_LIST")
DESC_F = {n: (lsb, w) for n, lsb, w, _ in next(f for nm, _, _, f in L.LAYOUTS if nm == "DESC")}
# NVMe status field values as the drive reports them (SC << 1, DNR bit 15; phase clear): the tile's codes from the layout,
# two the drive alone reports (Data Transfer Error SC 04h, a path-related error SCT 3)
ST_NS_NOT_READY = L.status_word(L.const("SC_NAMESPACE_NOT_READY"), 0)
ST_INV_FIELD = L.status_word(L.const("SC_INVALID_FIELD"), 1)
ST_ABORT_REQ = L.status_word(L.const("SC_ABORTED_BY_REQUEST"), 1)
ST_ABORTED = L.status_word(L.const("SC_ABORTED_BY_REQUEST"), 0)
ST_XFER, ST_PATH = 0x04 << 1, 3 << 9
ERRS = (ST_NS_NOT_READY, ST_XFER, ST_INV_FIELD, ST_PATH)
TICK = 700000  # watchdog tick of the timeout traces, ns = cycles at 1 GHz (>= TICK_CYC_MIN 655,360 of the must build)
# commands per SQ read: the drive face carries at most 4,096 bytes per read (dq_len, design.md 1.1), 64-byte entries
SQRD_MAX = (1 << (L.const("DQ_LEN_W") - 1)) >> L.const("WIN_SQ_ESZ_LOG2")
TIME_EVERY = 4000  # timed random traces: trace lines between whole-tick TIME steps at most (about 0.6 tick of tile cycles)


def w0(**kv):
    """A descriptor's word 0 from its fields (OP, FLAGS, DRIVE, COUNT, CB_IDX, NENT), each cut to its width."""
    return sum((v & ((1 << DESC_F[n][1]) - 1)) << DESC_F[n][0] for n, v in kv.items())


def timed(seed):
    """The random seeds with a watchdog tick and TIME events."""
    return seed % 5 == 0


class IO:
    def __init__(s, **kv):
        s.page = None
        s.__dict__.update(kv)
        s.st = "new"          # new, bad, busy, adm (holds a slot), done
        s.at = None           # (queue, k) while the drive holds its command
        s.notice = None       # "err" or "tmo" while a notice awaits the decision
        s.final = False       # its final record went out while the notice awaits (the decision only frees)
        s.pool = False
        s.listed = False
        s.quar = False        # given up while the drive may hold it: freed by its late completion
        s.orphan = False      # its core DETACHed while it held a slot
        s.resent = False      # a DRIVE_RETRY_ALL resent it; its resend not completed yet
        s.stamp = 0           # watchdog tick of its admission, RETRY or resend
        s.hold = 0            # random traces: the drive completes it from this tick on (timed traces withhold a few)


class Q:
    def __init__(s):
        s.reset()

    def reset(s):
        s.app = s.head = s.cqr = s.rd = 0
        s.fifo = deque()


class Trace:
    def __init__(s, name, tick_ns=0, seed=0):
        s.name, s.tick, s.rng = name, tick_ns, random.Random(seed)
        s.lines = []
        s.q = [Q() for _ in range(DRIVES * QPD)]
        s.k = [0] * (DRIVES * QPD)
        s.cmds = [dict() for _ in range(DRIVES * QPD)]
        s.drv = {}
        s.reg_ = {}           # core -> registered (True) / detached (False)
        s.stage = {c: [] for c in range(CORES)}
        s.guar, s.pooln, s.seq, s.ncookie, s.now = [0] * CORES, 0, 0, 0, 0
        s.pg = {}
        s.ios = []
        s.resent = []
        s.emit(f"CFG {SLOTS:x} {CORES:x} {GUAR:x} {DRIVES:x} {QPD:x} {POS:x} {tick_ns:x}")

    def emit(s, line):
        s.lines.append(line)

    def comment(s, text):
        s.emit("# " + text)

    def write(s, d):
        with open(os.path.join(d, s.name + ".trace"), "w") as f:
            f.write("\n".join(s.lines) + "\n")

    # ---- setup
    def attach(s, d, queues=QPD, max_blocks=0x10000, lba_shift=9):
        s.drv[d] = dict(queues=queues, max_blocks=max_blocks, lba_shift=lba_shift, up=1)
        s.emit(f"ATTACH {d:x} {d + 1:x} {lba_shift:x} {max_blocks:x} {queues:x}")

    def reg(s, c):
        s.reg_[c] = True
        s.emit(f"REG {c:x}")

    def mem(s, addr, data):
        data = bytes(data) + bytes(-len(data) % 64)
        for i in range(0, len(data), 64):
            s.emit(f"MEM {addr + i:x} {data[i:i + 64].hex()}")

    def tick_no(s):
        return s.now // s.tick if s.tick else 0

    def time(s, ns):
        """TIME: with a tick, the watchdog at each tick boundary passed: an IO in use, not parked (no notice), not called back
        (quarantined, an orphan) times out 2 ticks after its stamp."""
        t0 = s.tick_no()
        s.now += ns
        s.emit(f"TIME {ns:x}")
        for tk in range(t0 + 1, s.tick_no() + 1):
            for x in s.ios:
                if x.kind == "io" and x.st == "adm" and not x.notice and not x.orphan and (tk - x.stamp) % 4 >= 2:
                    x.notice = "tmo"

    # ---- descriptors
    def scr(s, c, page, off=0):
        return CORE_BASE + c * CORE_STRIDE + SCR_OFF + (page % 2048) * PAGE + off

    def page(s, c):
        """A scratch page of core c that no IO in flight holds (an SGL list is read by the drive at its SQ read)."""
        held = {x.page for x in s.ios if x.kind == "io" and x.c == c and x.page is not None and
                x.st not in ("done", "bad", "busy", "ignored")}
        p = s.pg.get(c, 0)
        while p % 2048 in held:
            p += 1
        s.pg[c] = p + 1
        return p % 2048

    def io(s, c, op="READ", drive=0, blocks=8, off=0, flags=0, sgl=0, ranges=1, attr=0, bad=False, pt_mem=True, buf=None,
           cb=None):
        """Stage one IO descriptor of core c (written at once, admitted at the next db(c))."""
        s.seq += 1
        n = s.seq
        cb = cb if cb is not None else (c + 1) << 48 | n
        o = OP[op]
        lba, count, nent = (c << 40 | n << 12), blocks - 1, 0
        b = buf if buf is not None else DATA_BASE + (c << 36) + ((n % 1024) << 22) + off
        pg = None
        if op == "FLUSH":
            lba = b = count = 0
        elif op in ("WZ", "VERIFY"):
            b = 0
        elif op == "DSM":
            pg = s.page(c)
            count, lba, b = ranges - 1, attr, s.scr(c, pg)
        elif op == "PT":
            pg = s.page(c)
            b = s.scr(c, pg, 8 * (n % 8))
            if pt_mem:
                cmd = bytearray(64)
                cmd[0] = 0xC1                                  # vendor-specific I/O opcode
                cmd[2:4] = (0xFFFF).to_bytes(2, "little")      # cid: replaced by the slot
                cmd[4:8] = (drive + 1).to_bytes(4, "little")   # nsid
                cmd[40:48] = n.to_bytes(8, "little")           # cdw10-11: a tag
                cmd[48:52] = s.rng.getrandbits(32).to_bytes(4, "little")
                s.mem(b, cmd)
            lba = count = 0
        elif sgl:                                              # SGL Data Block descriptors over the transfer (D-036)
            ln = blocks << (s.drv[drive]["lba_shift"] if drive in s.drv else 9)
            ents = bytearray()
            for i in range(sgl):
                chunk = ln // sgl + (ln % sgl if i + 1 == sgl else 0)
                ents += (b + (ln // sgl) * i).to_bytes(8, "little") + chunk.to_bytes(4, "little") + bytes(4)
            pg = s.page(c)
            b = s.scr(c, pg)
            s.mem(b, ents)
            flags |= F_LIST
            nent = sgl - 1
        w = w0(OP=o, FLAGS=flags, DRIVE=drive, COUNT=count, CB_IDX=n, NENT=nent)
        x = IO(kind="io", c=c, op=op, drive=drive, blocks=blocks, w0=w, lba=lba, buf=b, cb=cb, bad=bad, page=pg,
               pt=op == "PT", lent=s.list_entries(op, drive, blocks, b, flags))
        s.ios.append(x)
        s.stage[c].append(x)
        s.emit(f"DESC {c:x} {w:x} {lba:x} {b:x} {cb:x}")
        return x

    def list_entries(s, op, drive, blocks, buf, flags):
        if op not in ("READ", "WRITE", "COMPARE") or flags & F_LIST or drive not in s.drv:
            return 0
        pages = ((buf & (PAGE - 1)) + (blocks << s.drv[drive]["lba_shift"]) + PAGE - 1) // PAGE
        return pages - 1 if pages > 2 else 0

    def ctl(s, c, op, drive=0, io=None, status=0, buf=None, cb=0):
        """Stage one control descriptor; a RETRY / GIVEUP names io (its notice). Returns the answer cookie."""
        s.ncookie += 1
        o = OP[op]
        cookie = 0xC0 << 56 | c << 32 | s.ncookie
        b = buf if buf is not None else (cookie if op not in ("RETRY", "GIVEUP") else 0)
        w = w0(OP=o, DRIVE=drive, COUNT=status, CB_IDX=s.ncookie)  # a control descriptor's status rides in COUNT
        x = IO(kind="ctl", c=c, op=op, drive=drive, io=io, status=status, buf=b, cb=cb, w0=w)
        s.stage[c].append(x)
        s.emit(f"CTL {c:x} {o:x} {w:x} {('%x' % io.cb) if io is not None else '-'} {b:x} {cb:x}")
        return cookie

    # ---- the model
    def pick(s, d):
        best, qq = 0, None
        for i in range(d * QPD, d * QPD + s.drv[d]["queues"]):
            x = s.q[i]
            used = x.app - min(x.head, x.cqr)
            if used < POS - 1 and POS - 1 - used > best:
                best, qq = POS - 1 - used, i
        return qq

    def take(s, x):
        pool = s.guar[x.c] >= GUAR
        if pool and s.pooln >= POOL:
            return False
        x.pool = pool
        if pool:
            s.pooln += 1
        else:
            s.guar[x.c] += 1
        return True

    def free(s, x):
        if x.pool:
            s.pooln -= 1
        else:
            s.guar[x.c] -= 1
        x.st = "done"

    def db(s, c):
        """Doorbell of core c: the staged descriptors are admitted in ring order (the model of intake)."""
        s.emit(f"DB {c:x}")
        batch, s.stage[c] = s.stage[c], []
        fresh = []
        for x in batch:
            if not s.reg_.get(c):
                x.st = "ignored"
                continue
            if x.kind == "ctl":
                s.control(x, fresh)
                if x.op == "DETACH":
                    for y in batch[batch.index(x) + 1:]:
                        y.st = "ignored"
                    break
                continue
            dr = s.drv.get(x.drive)
            if x.bad or dr is None:
                x.st = "bad"
            elif dr["up"] != 1:
                x.st = "busy"
            else:
                qi = s.pick(x.drive)
                if qi is None or not s.take(x):
                    x.st = "busy"
                else:
                    x.st = "adm"
                    x.stamp = s.tick_no()
                    s.q[qi].app += 1
                    s.q[qi].fifo.append(x)
                    fresh.append(x)

    def inflight(s, d):
        return [x for x in s.ios if x.kind == "io" and x.st == "adm" and x.drive == d]

    def control(s, e, fresh):
        d, dr = e.drive, s.drv.get(e.drive)
        if e.op == "RETRY":
            x = e.io
            if x.notice == "err" and not x.final:
                qi = s.pick(x.drive)
                assert qi is not None and dr["up"] == 1, "a RETRY the generator cannot place"
                s.q[qi].app += 1
                s.q[qi].fifo.append(x)
            if x.final:
                s.free(x)
            x.notice = None
            x.stamp = s.tick_no()                 # resent at intake, or left at the drive (TIMEOUT): a fresh stamp
        elif e.op == "GIVEUP":
            x = e.io
            if x.final or x.notice == "err":
                s.free(x)
            elif x.notice == "tmo":
                x.quar = True
                x.st = "quar"
            x.notice = None
        elif e.op == "ABORT":
            if dr and dr["up"] == 1:      # IOs of this core to the drive appended in this batch: not announced yet
                for qi in range(d * QPD, d * QPD + dr["queues"]):
                    keep = deque()
                    for y in s.q[qi].fifo:
                        if y in fresh and y.c == e.c and y.cb == e.cb:
                            s.q[qi].app -= 1
                            s.free(y)
                        else:
                            keep.append(y)
                    s.q[qi].fifo = keep
        elif e.op == "DOWN":
            if dr:
                dr["up"] = 0
        elif e.op in ("RETRY_ALL", "GIVEUP_ALL"):
            if not dr or dr["up"] != 0:
                return                     # Command Sequence Error: nothing done
            for qi in range(d * QPD, (d + 1) * QPD):
                for k in list(s.cmds[qi]):
                    s.cmds[qi][k].at = None
                s.cmds[qi].clear()
                s.q[qi].reset()
            ios = s.inflight(d) + [x for x in s.ios if x.kind == "io" and x.st == "quar" and x.drive == d]
            n = 0
            for x in ios:
                if x.st == "quar" or x.orphan:
                    s.free(x)          # called back (quarantined) or an orphan: the reset frees it
                    continue
                if e.op == "GIVEUP_ALL":
                    if x.notice:
                        x.final = True
                    else:
                        s.free(x)
                    continue
                n += 1
                if x.notice:
                    x.final = True     # resent; its completion is the final record, the decision then frees
                x.resent = True
                x.stamp = s.tick_no()
            for _ in range(n if e.op == "RETRY_ALL" else 0):  # re-appends in slot order (not modelled): placeholders
                qi = s.pick(d)
                s.q[qi].app += 1
                s.q[qi].fifo.append(None)
            if e.op == "RETRY_ALL":
                s.resent = [x for x in ios if x.resent and x.st == "adm"]
            dr["up"] = 1
        elif e.op == "DETACH":
            s.reg_[e.c] = False
            for x in s.ios:
                if x.kind == "io" and x.c == e.c and x.st == "adm":
                    x.orphan = True
                    if x.notice and (x.notice == "err" or x.final):  # NOTICE without OUT: freed by the walk
                        s.free(x)
                    x.notice = None         # else (a TIMEOUT's OUT, or none) quarantined: freed at its completion

    def read(s, qi, n=POS):
        """The drive reads up to n commands of queue qi: SQ reads of at most SQRD_MAX, never past the queue end."""
        x = s.q[qi]
        got = []
        while n > 0:
            m = min(n, SQRD_MAX, x.app - x.rd, POS - x.rd % POS)
            if m <= 0:
                break
            s.emit(f"SQRD {qi:x} {m:x}")
            for _ in range(m):
                y = x.fifo.popleft()
                k = s.k[qi]
                s.k[qi] += 1
                s.cmds[qi][k] = y if y is not None else ("R", qi)
                if y is not None:
                    y.at = (qi, k)
                    got.append(y)
            x.rd += m
            n -= m
        return got

    def read_drive(s, d, n=POS):
        got = []
        for qi in range(d * QPD, d * QPD + s.drv[d]["queues"]):
            got += s.read(qi, n)
        return got

    def plist(s, x, chunk=None, first=0, end=None):
        """Page-list reads of entries first..end (default all) of x's command, chunk entries each (default one read)."""
        qi, k = x.at
        end = x.lent if end is None else end
        while first < end:
            n = min(end - first, chunk or end)
            s.emit(f"LIST {qi:x} {k:x} {first:x} {n:x}")
            first += n
        x.listed = True

    def cpl(s, x, st=0, cdw0=None):
        qi, k = x.at
        cdw0 = s.rng.getrandbits(32) if cdw0 is None else cdw0
        # the IO's record goes out in this event (hold 0) unless its drive is down or it is quarantined or an orphan: name it
        # (cmp_replay.py checks it, as for captured traces; a pick or slot model that drifts from the replayers' fails there)
        rec = s.drv[x.drive]["up"] == 1 and x.st != "quar" and not x.orphan
        s.emit(f"CPL {qi:x} {k:x} {st:x} {cdw0:x}" + (f" # io {x.c:x} {x.cb:x}" if rec else ""))
        del s.cmds[qi][k]
        x.at = None
        q = s.q[qi]
        if s.drv[x.drive]["up"] != 1:
            return                          # parked by DRIVE_DOWN: dropped, the drive's reset resends or ends it
        q.head, q.cqr = q.rd, q.cqr + 1
        if x.st == "quar" or x.orphan:
            if x.st != "done":
                s.free(x)
        elif x.final:
            pass                            # resent with its notice open: final now, the decision frees
        elif x.notice == "tmo":
            x.final = True                  # a timed-out IO's late completion: its final record, the decision frees
        elif st == 0:
            s.free(x)
        else:
            x.notice = "err"

    def settle_resent(s):
        """Complete (status 0) every command a DRIVE_RETRY_ALL resent that the drive has read; once none is left in a queue
        or at a drive, the resent IOs have ended."""
        for qi in range(len(s.q)):
            for k in sorted(k for k, v in s.cmds[qi].items() if isinstance(v, tuple)):
                s.emit(f"CPL {qi:x} {k:x} 0 {s.rng.getrandbits(32):x}")
                del s.cmds[qi][k]
                s.q[qi].head, s.q[qi].cqr = s.q[qi].rd, s.q[qi].cqr + 1
        if not any(y is None for q in s.q for y in q.fifo):
            for x in s.resent:
                if x.st == "adm" and not x.final:
                    s.free(x)
                x.resent = False
            s.resent = []

    def cpl_resent(s, d):
        for qi in range(d * QPD, d * QPD + s.drv[d]["queues"]):
            s.read(qi)
        s.settle_resent()

    def finish(s, x, st=0):
        """Read, list and complete one IO (it must be in a queue or at the drive)."""
        if x.at is None:
            qi = next(i for i in range(len(s.q)) if x in s.q[i].fifo)
            while x.at is None:
                s.read(qi)
        if x.lent and not x.listed:
            s.plist(x)
        s.cpl(x, st)

    def drain(s):
        """Every admitted IO read and completed (status 0), every open notice given up."""
        for _ in range(1000):
            for x in [x for x in s.ios if x.kind == "io" and x.notice and s.reg_.get(x.c)]:
                s.ctl(x.c, "GIVEUP", x.drive, io=x, status=ST_XFER, buf=0)
                s.db(x.c)
            for qi in range(len(s.q)):
                s.read(qi)
            for x in [x for x in s.ios if x.kind == "io" and x.at is not None]:
                if x.lent and not x.listed:
                    s.plist(x)
                s.cpl(x)
            s.settle_resent()
            if not [x for x in s.ios if x.kind == "io" and x.st in ("adm", "quar")]:
                return
        raise RuntimeError(f"{s.name}: drain does not end")


# ---- function-row traces -----------------------------------------------------------------------------------------------
def f1_rw():
    t = Trace("f1_rw", seed=1)
    for d in range(4):
        t.attach(d)
    t.reg(0)
    t.reg(1)
    t.comment("depth 1: one 4 KiB IO at a time, reads and writes on 4 drives")
    for i in range(8):
        x = t.io(0, "READ" if i % 3 else "WRITE", drive=i % 4)
        t.db(0)
        t.finish(x)
    for depth in (32, 128):
        t.comment(f"depth {depth}: 70/30 read/write mix, both cores")
        for c in (0, 1):
            for _ in range(depth):
                t.io(c, "READ" if t.rng.random() < 0.7 else "WRITE", drive=t.rng.randrange(4))
            t.db(c)
        for d in range(4):
            t.read_drive(d, t.rng.choice((1, 7, 64)))
        live = [x for x in t.ios if x.at]
        t.rng.shuffle(live)
        for x in live:
            t.cpl(x)
        t.drain()
    return t


def f2_sizes():
    t = Trace("f2_sizes", seed=2)
    t.attach(0)
    t.attach(1, queues=1)
    t.reg(0)
    t.comment("8, 16, 64, 128 KiB with and without offset: PRP2 rules, page-list reads")
    for i, kib in enumerate((4, 8, 16, 64, 128)):
        for off in (0, 512, 3584):
            x = t.io(0, t.rng.choice(("READ", "WRITE")), drive=i % 2, blocks=kib * 2, off=off)
            t.db(0)
            t.finish(x)
    t.comment("2 MiB contiguous (511 and, with offset, 512 list entries) pass; 2 MiB + 1 block is BAD Invalid Field")
    for off in (0, 1024):
        x = t.io(0, "READ", drive=0, blocks=4096, off=off)
        t.db(0)
        t.read_drive(0)
        t.plist(x, chunk=200)
        t.cpl(x)
    t.io(0, "WRITE", drive=0, blocks=4097, bad=True)
    t.db(0)
    t.comment("a page list read in parts, the command completed before its list (the drive's choice)")
    x = t.io(0, "READ", drive=1, blocks=256, off=512)
    t.db(0)
    t.read_drive(1)
    t.plist(x, first=0x10, end=0x18)
    t.cpl(x)
    t.drain()
    return t


def f3_list():
    t = Trace("f3_list", seed=3)
    t.attach(0)
    t.reg(0)
    t.comment("SGL lists of 1, 3 and 8 Data Block descriptors (D-036): Last Segment, length 16 x entries")
    v = [t.io(0, op, drive=0, blocks=b, sgl=n) for op, b, n in (("READ", 8, 1), ("WRITE", 64, 3), ("COMPARE", 256, 8),
                                                                ("READ", 1, 1), ("WRITE", 4096, 8))]
    t.db(0)
    t.read_drive(0)
    for x in v:
        t.cpl(x)
    t.drain()
    return t


def f4_ops():
    t = Trace("f4_ops", seed=4)
    t.attach(0)
    t.attach(3, queues=1, lba_shift=12, max_blocks=64)
    t.reg(0)
    t.comment("flush, write zeroes, verify, compare, deallocate (DSM cdw10, cdw11), FUA and limited retry")
    v = [t.io(0, "FLUSH", drive=0), t.io(0, "WZ", drive=0, blocks=128, flags=F_FUA), t.io(0, "VERIFY", drive=0, blocks=7),
         t.io(0, "COMPARE", drive=0, blocks=16, flags=F_LR), t.io(0, "DSM", drive=0, ranges=1, attr=4),
         t.io(0, "DSM", drive=0, ranges=256, attr=7), t.io(0, "WRITE", drive=0, blocks=8, flags=F_FUA | F_LR),
         t.io(0, "READ", drive=3, blocks=64), t.io(0, "WRITE", drive=3, blocks=3, off=2048), t.io(0, "WZ", drive=3, blocks=64),
         t.io(0, "FLUSH", drive=3)]
    t.db(0)
    t.comment("bad: DSM of 257 ranges, 65 blocks over a 64-block limit, WZ over the limit stays (no data moved)")
    t.io(0, "DSM", drive=0, ranges=257, bad=True)
    t.io(0, "READ", drive=3, blocks=65, bad=True)
    t.db(0)
    t.read_drive(0)
    t.read_drive(3)
    for x in v:
        if x.lent:
            t.plist(x)
        t.cpl(x)
    t.drain()
    return t


def fn5_pt():
    t = Trace("fn5_pt", seed=5)
    t.attach(0)
    t.attach(1)
    t.reg(0)
    t.reg(1)
    t.comment("pass-through: the 64-byte command read at intake, cid replaced; PT_N commands in flight; unreadable is BAD")
    v = [t.io(c, "PT", drive=i % 2) for i in range(PT_N // 2) for c in (0, 1)]
    t.db(0)
    t.db(1)
    t.read_drive(0, 3)
    t.read_drive(1)
    t.read_drive(0)
    for x in v[::-1]:
        t.cpl(x)
    t.io(0, "PT", drive=0, pt_mem=False, bad=True)
    x = t.io(0, "PT", drive=1)
    t.db(0)
    t.finish(x, st=ST_XFER)
    t.ctl(0, "GIVEUP", 1, io=x, status=ST_XFER, buf=0x1234)
    t.db(0)
    t.drain()
    return t


def bad_desc():
    t = Trace("bad_desc", seed=6)
    t.attach(0, max_blocks=128)
    t.attach(1)
    t.reg(0)
    t.comment("each BAD cause with its status (DNR): invalid opcode, drive not attached, over MDTS, over 2 MiB, DSM ranges")
    for op in (OP["PT"] + 1, OP["RETRY"] - 1, L.const("OP_SHUTDOWN") + 8):  # beyond PASSTHRU, below and beyond the control range
        t.seq += 1                                              # (0x87 is the RTL's SHUTDOWN: D-RC-13)
        cb = 1 << 48 | t.seq
        t.emit(f"DESC 0 {w0(OP=op, CB_IDX=1):x} 0 0 {cb:x}")
        t.stage[0].append(IO(kind="io", c=0, op="X", drive=0, bad=True, w0=w0(OP=op, CB_IDX=1), cb=cb))
    t.io(0, "READ", drive=5, bad=True)
    t.io(0, "READ", drive=0, blocks=129, bad=True)
    t.io(0, "WRITE", drive=1, blocks=4097, bad=True)
    t.io(0, "COMPARE", drive=1, blocks=4096, sgl=2)           # a list descriptor: no 2 MiB bound
    t.io(0, "DSM", drive=1, ranges=257, bad=True)
    t.io(0, "WZ", drive=0, blocks=129, bad=False)             # no data moved: MDTS does not apply
    t.db(0)
    t.comment("bad before busy: a down drive answers BAD for a bad descriptor and BUSY Namespace Not Ready for a good one")
    t.ctl(0, "DOWN", 1)
    t.db(0)
    t.io(0, "WRITE", drive=1, blocks=4097, bad=True)
    t.io(0, "READ", drive=1)
    t.db(0)
    t.ctl(0, "RETRY_ALL", 1)
    t.db(0)
    t.cpl_resent(1)
    t.drain()
    return t


def f6_error():
    t = Trace("f6_error", seed=7)
    t.attach(0)
    t.attach(1, queues=1)
    t.reg(0)
    t.comment("ERROR notice, RETRY, success; ERROR, GIVEUP with status and cdw0 from the descriptor; notices count")
    a, b, c = t.io(0, "READ", drive=0), t.io(0, "WRITE", drive=1), t.io(0, "READ", drive=0, blocks=64)
    t.db(0)
    t.read_drive(0)
    t.read_drive(1)
    t.plist(c)
    for x, st in ((a, ST_NS_NOT_READY), (b, ST_XFER), (c, ST_PATH)):
        t.cpl(x, st, cdw0=0xDEAD0000 | x.drive)
    t.ctl(0, "RETRY", 0, io=a)
    t.db(0)
    t.finish(a, st=ST_NS_NOT_READY)
    t.ctl(0, "RETRY", 0, io=a)
    t.db(0)
    t.finish(a)
    t.ctl(0, "GIVEUP", 1, io=b, status=ST_XFER, buf=0xDEAD0001)
    t.db(0)
    t.comment("a stale decision: the same notice answered twice (counted, no record); a decision of no notice")
    t.ctl(0, "GIVEUP", 1, io=b, status=ST_XFER, buf=1)
    t.db(0)
    t.ctl(0, "RETRY", 0, io=a)
    t.db(0)
    t.ctl(0, "RETRY", 0, io=c)
    t.db(0)
    c.listed = False
    t.finish(c, st=ST_INV_FIELD)
    t.ctl(0, "GIVEUP", 0, io=c, status=ST_INV_FIELD, buf=0x77)
    t.db(0)
    t.drain()
    return t


def f7_timeout():
    t = Trace("f7_timeout", tick_ns=TICK, seed=8)
    q4 = TICK // 4
    t.time(q4)                         # events at k ticks + a quarter or three quarters
    t.attach(0)
    t.reg(0)
    t.comment("withheld: TIMEOUT notice after 2 ticks, RETRY (no resend, timer restart), late completion delivered")
    a, b, c = t.io(0, "READ", drive=0), t.io(0, "WRITE", drive=0), t.io(0, "READ", drive=0)
    t.db(0)
    t.read_drive(0)
    t.cpl(c)
    for _ in range(4):                 # 2 ticks: a and b time out (tick 0 stamp, age 2)
        t.time(TICK // 2)
    assert a.notice == b.notice == "tmo" and c.notice is None
    t.ctl(0, "RETRY", 0, io=a)
    t.db(0)
    t.ctl(0, "GIVEUP", 0, io=b, status=ST_ABORT_REQ, buf=0)
    t.db(0)
    t.time(TICK // 2)
    t.cpl(a)                           # late completion after the RETRY: the final record
    t.cpl(b)                           # late completion of a given-up IO: freed, no record
    t.comment("a second timeout after RETRY (notices 2, timeouts 2), then GIVEUP; an ERROR then a TIMEOUT of one IO")
    d, e = t.io(0, "READ", drive=0), t.io(0, "READ", drive=0)
    t.db(0)
    t.read_drive(0)
    t.cpl(e, ST_NS_NOT_READY)
    t.ctl(0, "RETRY", 0, io=e)
    t.db(0)
    t.read_drive(0)
    for _ in range(5):
        t.time(TICK // 2)
    assert d.notice == e.notice == "tmo"
    t.ctl(0, "RETRY", 0, io=d)
    t.db(0)
    for _ in range(5):
        t.time(TICK // 2)
    assert d.notice == "tmo"
    t.ctl(0, "GIVEUP", 0, io=d, status=ST_ABORT_REQ, buf=0)
    t.db(0)
    t.ctl(0, "GIVEUP", 0, io=e, status=ST_ABORT_REQ, buf=0)
    t.db(0)
    t.cpl(e)
    t.cpl(d)
    t.time(TICK // 2)
    t.drain()
    return t


def f8_abort():
    t = Trace("f8_abort", seed=9)
    t.attach(0)
    t.attach(1)
    t.reg(0)
    t.reg(1)
    t.comment("IOs of core 0 with one cb_arg on two drives, read by the drives")
    tag = 1 << 48 | 0xAB
    v = [t.io(0, "READ", drive=0, cb=tag), t.io(0, "READ", drive=0), t.io(0, "WRITE", drive=1, cb=tag),
         t.io(0, "READ", drive=0, cb=tag)]
    t.db(0)
    t.read_drive(0)
    t.read_drive(1)
    t.comment("ABORT, each alone in its batch: of announced IOs none is cancelled, they run on (answer cdw0 bit 0 = 1, the "
              "only form compared; the cancel path is f8_abort_batch, excluded by D-RC-17); of another core's: none; of a drive "
              "not attached: status")
    t.ctl(0, "ABORT", 0, cb=tag)
    t.db(0)
    t.ctl(1, "ABORT", 1, cb=tag)
    t.db(1)
    t.ctl(0, "ABORT", 9, cb=tag)
    t.db(0)
    for x in v:
        if x.at:
            t.cpl(x)
    t.drain()
    return t


def f8_abort_batch():
    """ABORT behind its own IOs in one doorbell batch: whether they are announced when the ABORT is taken is timing (the C glue
    announces after its fetch pass, so it cancels them; the RTL announces each within cycles of its admission). Excluded from
    the compare (run_replay.sh EXCLUDE), kept to show the difference."""
    t = Trace("f8_abort_batch", seed=14)
    t.attach(0)
    t.attach(1)
    t.reg(0)
    t.comment("ABORT in the same batch behind two of its IOs (C: neither announced yet)")
    tag2 = 1 << 48 | 0xAC
    for op, d, cb in (("READ", 0, tag2), ("WRITE", 0, None), ("READ", 1, tag2), ("READ", 0, tag2)):
        t.io(0, op, drive=d, cb=cb)
    t.ctl(0, "ABORT", 0, cb=tag2)
    t.db(0)
    t.drain()
    return t


def f9_reset():
    t = Trace("f9_reset", seed=10)
    t.attach(0)
    t.attach(1)
    t.reg(0)
    t.reg(1)
    for form in ("RETRY_ALL", "GIVEUP_ALL"):
        t.comment(f"DRIVE_DOWN with IOs queued, at the drive and one notice open; reset; {form}")
        v = [t.io(c, t.rng.choice(("READ", "WRITE")), drive=0, blocks=t.rng.choice((8, 64))) for c in (0, 1) for _ in range(6)]
        w = t.io(0, "READ", drive=1)
        t.db(0)
        t.db(1)
        t.read(0, 3)
        t.read(1, 2)
        t.read_drive(1)
        at = [x for x in v if x.at]
        t.cpl(at[0], ST_NS_NOT_READY)          # an ERROR notice the core has not answered
        t.cpl(w)
        t.ctl(1, "DOWN", 0)
        t.db(1)
        t.io(0, "READ", drive=0)               # BUSY Namespace Not Ready
        t.db(0)
        t.cpl(at[1], 0, cdw0=1)                # a parked IO's completion before the reset: dropped
        t.ctl(0, form, 0, status=ST_ABORTED)
        t.db(0)
        if form == "RETRY_ALL":
            t.cpl_resent(0)
        t.ctl(0, "GIVEUP", 0, io=at[0], status=ST_NS_NOT_READY, buf=5)   # the open notice: the decision only frees
        t.db(0)
        t.drain()
    t.comment("RETRY_ALL and GIVEUP_ALL without a DRIVE_DOWN: Command Sequence Error; DOWN of a drive not attached")
    t.ctl(0, "RETRY_ALL", 1)
    t.db(0)
    t.ctl(1, "GIVEUP_ALL", 1, status=ST_ABORTED)
    t.db(1)
    t.ctl(0, "DOWN", 7)
    t.db(0)
    t.drain()
    return t


def f10_room():
    t = Trace("f10_room", seed=11)
    t.attach(0, queues=1)
    t.attach(1)
    t.reg(0)
    t.comment("queue room: 511 of 512 positions, the next BUSY status 0 (nothing lost: resent after room comes back)")
    v = [t.io(0, "READ", drive=0) for _ in range(POS)]
    t.db(0)
    busy = [x for x in v if x.st == "busy"]
    assert len(busy) == 1
    t.read(0, 100)
    for x in [x for x in v if x.at][:10]:
        t.cpl(x)
    t.io(0, "READ", drive=0, cb=busy[0].cb)
    t.db(0)
    t.comment("two queues: the pick fills both to 511, the next BUSY")
    v = []
    for i in range(2 * POS - 1):
        v.append(t.io(0, "WRITE", drive=1))
        if (i + 1) % 500 == 0 or i + 1 == 2 * POS - 1:
            t.db(0)
    assert [x.st for x in v].count("busy") == 1
    t.drain()
    return t


def f11_share_detach():
    t = Trace("f11_share_detach", tick_ns=TICK, seed=12)
    t.time(TICK // 4)
    t.attach(0)
    t.reg(0)
    t.reg(1)
    t.comment("two cores on one drive; core 1 DETACHes with IOs queued and at the drive, one notice open: no records for it")
    a = [t.io(0, "READ", drive=0) for _ in range(4)]
    b = [t.io(1, "WRITE", drive=0) for _ in range(6)]
    t.db(0)
    t.db(1)
    t.read(0, 4)
    t.read(1, 2)
    t.cpl(b[0], ST_XFER)
    t.ctl(1, "DETACH")
    t.db(1)
    t.read_drive(0)
    for x in a + b[1:4]:
        t.cpl(x)
    t.comment("an orphan at the drive past its timeout: quarantined, no record; its late completion frees it")
    for _ in range(5):
        t.time(TICK // 2)
    for x in b[4:]:
        t.cpl(x)
    t.comment("core 1 registers again: counts from 0")
    t.reg(1)
    for _ in range(3):
        t.io(1, "READ", drive=0)
    t.db(1)
    t.time(TICK // 2)
    t.drain()
    return t


def exhaust():
    t = Trace("exhaust", seed=13)
    nd = (GUAR + POOL) // (QPD * (POS - 1)) + 1
    for d in range(nd + 1):
        t.attach(d)
    for c in range(4):
        t.reg(c)
    t.comment(f"core 0 takes its {GUAR} guaranteed slots and the whole pool ({POOL}) on drives 0-{nd - 1}")
    held = []
    for i in range(GUAR + POOL):
        held.append(t.io(0, "READ", drive=i // (QPD * (POS - 1))))
        if (i + 1) % 500 == 0 or i + 1 == GUAR + POOL:
            t.db(0)
    assert all(x.st == "adm" for x in held), "exhaust: an unplanned BUSY"
    assert t.pooln == POOL and t.guar[0] == GUAR
    t.comment("pool full: core 0 is BUSY (status 0); core 1 under its guarantee is admitted, its 257th BUSY")
    x0 = t.io(0, "READ", drive=nd)
    t.db(0)
    assert x0.st == "busy"
    v1 = [t.io(1, "WRITE", drive=nd) for _ in range(GUAR + 1)]
    t.db(1)
    assert [x.st for x in v1].count("busy") == 1
    t.comment("A-24: core 0 frees one guaranteed slot while it holds pool slots: its next IO takes the guarantee")
    g = held[0]
    t.finish(g)
    x1 = t.io(0, "READ", drive=nd, cb=x0.cb)
    t.db(0)
    assert x1.st == "adm" and not x1.pool
    x2 = t.io(0, "READ", drive=nd)
    t.db(0)
    assert x2.st == "busy"
    t.comment("a pool slot freed: the first IO that asks takes it (core 2 still has its guarantee)")
    p = next(x for x in held if x.pool)
    t.finish(p)
    x3 = t.io(2, "READ", drive=nd)
    t.db(2)
    assert x3.st == "adm" and not x3.pool
    x4 = t.io(1, "READ", drive=nd, cb=v1[-1].cb)
    t.db(1)
    assert x4.st == "adm" and x4.pool
    x5 = t.io(3, "READ", drive=nd)
    t.db(3)
    assert x5.st == "adm" and not x5.pool
    t.comment("drain")
    t.drain()
    return t


def probe_pt_rewrite():
    """A pass-through command page rewritten after intake, before the drive reads the command: both replayers send the
    64 bytes intake read; the bench scoreboard expects the page's new content (run_replay.sh tolerates its class here only)."""
    t = Trace("probe_pt_rewrite", seed=15)
    t.attach(0)
    t.reg(0)
    t.comment("PT admitted, its page rewritten, then read by the drive")
    x = t.io(0, "PT", drive=0)
    t.db(0)
    cmd = bytearray(64)
    cmd[0], cmd[4:8], cmd[40:48] = 0xC2, (1).to_bytes(4, "little"), (0x5EED).to_bytes(8, "little")
    t.mem(x.buf, cmd)
    t.read_drive(0)
    t.cpl(x)
    t.drain()
    return t


def probe_orphan_resend():
    """An orphan's DRIVE_RETRY_ALL resend read after its core's DETACH: both replayers send and free it; the bench scoreboard
    released the orphan at the DETACH (sb_slot.cpp detached()) and finds no IO for the resend (tolerated here only)."""
    t = Trace("probe_orphan_resend", seed=16)
    t.attach(0)
    t.reg(0)
    t.reg(1)
    t.comment("core 1's IOs at drive 0; DRIVE_DOWN, DRIVE_RETRY_ALL (resends queued), core 1 DETACHes, the resends read")
    v = [t.io(1, "READ", drive=0) for _ in range(2)]
    t.db(1)
    t.read_drive(0)
    t.ctl(0, "DOWN", 0)
    t.db(0)
    t.ctl(0, "RETRY_ALL", 0, status=ST_ABORTED)
    t.db(0)
    assert all(x.resent for x in v)
    t.ctl(1, "DETACH")
    t.db(1)
    t.cpl_resent(0)
    t.drain()
    return t


FUNC = (f1_rw, f2_sizes, f3_list, f4_ops, fn5_pt, bad_desc, f6_error, f7_timeout, f8_abort, f8_abort_batch, f9_reset, f10_room,
        f11_share_detach, exhaust, probe_pt_rewrite, probe_orphan_resend)


# ---- random traces -----------------------------------------------------------------------------------------------------
def rand_trace(seed, nios):
    tick = TICK if timed(seed) else 0
    t = Trace(f"rand_s{seed}", tick_ns=tick, seed=seed)
    R = t.rng
    if tick:
        t.time(tick // 8)  # whole-tick steps from here on: every event an eighth of a tick past a boundary
    last_time = len(t.lines)
    ndr, ncore = R.randint(1, 4), R.randint(1, 4)
    drives = R.sample(range(DRIVES), ndr)
    for d in drives:
        t.attach(d, queues=R.choice((1, 2, 2)), max_blocks=R.choice((256, 0x10000)))
    cores = R.sample(range(CORES), ncore)
    for c in cores:
        t.reg(c)
    pe, pl, pt = R.choice((0, 3, 10)), R.choice((0, 10, 30)), R.choice((0, 2, 8))
    ops = ("READ", "READ", "READ", "WRITE", "WRITE", "FLUSH", "WZ", "COMPARE", "VERIFY", "DSM", "PT")
    issued = 0

    def resends_wait():  # a DRIVE_RETRY_ALL's resends not read or not completed yet
        return any(isinstance(v, tuple) for q in t.cmds for v in q.values()) or any(y is None for q in t.q for y in q.fifo)

    for _ in range(60 * nios):
        live = [x for x in t.ios if x.kind == "io" and x.st == "adm"]
        if issued >= nios and not live and not [x for x in t.ios if x.kind == "io" and x.notice]:
            break
        if tick and len(t.lines) - last_time >= TIME_EVERY:
            t.time(tick)
            last_time = len(t.lines)
        a = R.random()
        if a < 0.30 and issued < nios:
            c = R.choice([c for c in cores if t.reg_.get(c)] or [None])
            if c is None:
                continue
            nb = min(R.choice((1, 2, 3, 8, 16, 40)), nios - issued)
            pts = sum(1 for x in live if x.pt)
            for _ in range(nb):
                if sum(1 for x in live if x.c == c) + len(t.stage[c]) >= GUAR - 2:
                    break
                d = R.choice(drives)
                op = R.choice(ops)
                if op == "PT" and (R.randrange(100) >= pt or pts >= PT_N):
                    op = "READ"
                if op == "FLUSH" and t.drv[d]["queues"] != 1 and any(
                        x.op == "FLUSH" and x.drive == d and x.st in ("adm", "new") for x in live + t.stage[c]):
                    op = "READ"  # several FLUSHes of a drive in flight only on a drive of one queue (header rules)
                pts += op == "PT"
                lim = t.drv[d]["max_blocks"]
                blocks = R.choice((1, 8, 8, 16, 64, 256, 1024))
                kw = dict(drive=d, op=op, blocks=blocks)
                if op in ("READ", "WRITE", "COMPARE"):
                    kw["off"] = R.choice((0, 0, 512, 2048))
                    if R.randrange(100) < pl:
                        kw["sgl"] = R.randint(1, 8)
                    if blocks > lim:
                        kw["bad"] = True
                    kw["flags"] = R.choice((0, 0, F_FUA, F_LR))
                elif op == "DSM":
                    kw["ranges"] = R.choice((1, 4, 256, 257))
                    kw["attr"] = R.randrange(8)
                    kw["bad"] = kw["ranges"] > 256
                elif op in ("WZ", "VERIFY"):
                    kw["blocks"] = min(blocks, 0x10000)
                elif op == "FLUSH":
                    kw["blocks"] = 1
                if R.randrange(200) == 0:
                    kw.update(op="READ", drive=31 if 31 not in drives else 30, bad=True, blocks=8)  # not attached
                    kw.pop("sgl", None)
                x = t.io(c, **kw)
                if tick and R.randrange(100) < 3:
                    x.hold = t.tick_no() + R.choice((2, 3, 4))  # the drive withholds it past its timeout
                issued += 1
            t.db(c)
        elif a < 0.50:
            qs = [qi for qi in range(len(t.q)) if t.q[qi].app > t.q[qi].rd]
            if qs:
                t.read(R.choice(qs), R.choice((1, 2, 5, 64, POS)))
        elif a < 0.82 or a >= 0.975:  # the walks (DOWN, DETACH) are rare: each visits every slot
            at = [x for x in t.ios if x.kind == "io" and x.at is not None]
            ready = [x for x in at if x.hold <= t.tick_no()]
            if ready:
                x = R.choice(ready)
                if x.lent and not x.listed:
                    t.plist(x, chunk=R.choice((None, 3, 64)))
                st = R.choice(ERRS) if R.randrange(100) < pe and not x.quar and not x.orphan else 0
                t.cpl(x, st)
            elif at and issued >= nios:
                t.time(tick)  # only withheld IOs left: let their time come
                last_time = len(t.lines)
            t.settle_resent()
        elif a < 0.94:
            nt = [x for x in t.ios if x.kind == "io" and x.notice and t.reg_.get(x.c)]
            if nt:
                x = R.choice(nt)
                place = x.notice == "tmo" or (t.drv[x.drive]["up"] == 1 and t.pick(x.drive) is not None)
                if R.random() < 0.7 and place and not x.final:  # a TIMEOUT's RETRY leaves it at the drive (no resend)
                    t.ctl(x.c, "RETRY", x.drive, io=x)
                else:
                    t.ctl(x.c, "GIVEUP", x.drive, io=x, status=R.choice(ERRS), buf=R.getrandbits(32))
                t.db(x.c)
        elif a < 0.97:
            c = R.choice(cores)
            if t.reg_.get(c):
                mine = [x for x in live if x.c == c]
                cb = R.choice(mine).cb if mine else 7
                t.ctl(c, "ABORT", R.choice(drives + [31]), cb=cb)
                t.db(c)
        elif a < 0.9725:
            d = R.choice(drives)
            c = R.choice([c for c in cores if t.reg_.get(c)] or [None])
            # no open notice; no withheld IO a reset would end; at most one FLUSH (the resends go out in slot order)
            quiet = not any(x.notice and x.drive == d for x in t.ios if x.kind == "io") and not any(
                x.hold > t.tick_no() and x.drive == d for x in live) and sum(x.op == "FLUSH" and x.drive == d for x in live) < 2
            if c is not None and not resends_wait() and quiet:
                t.ctl(c, "DOWN", d)
                t.db(c)
                if R.random() < 0.5:
                    t.io(c, "READ", drive=d)            # BUSY Namespace Not Ready
                    t.db(c)
                t.ctl(c, R.choice(("RETRY_ALL", "GIVEUP_ALL")), d, status=ST_ABORTED)
                t.db(c)
        else:
            c = R.choice(cores)
            # not while a RETRY_ALL's resends wait: the bench scoreboard loses an orphan whose resend is read after its DETACH
            # (probe_orphan_resend); nor of a core with a withheld IO (it would be quarantined, not time out)
            held = any(x.hold > t.tick_no() and x.c == c for x in live)
            if t.reg_.get(c) and R.random() < 0.5 and len([1 for c2 in cores if t.reg_.get(c2)]) > 1 and not resends_wait() \
                    and not held:
                t.ctl(c, "DETACH")
                t.db(c)
            elif t.reg_.get(c) is False:
                t.reg(c)
    for c in cores:
        if t.reg_.get(c) is False:
            t.reg(c)
    t.drain()
    return t


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", required=True)
    ap.add_argument("--func", action="store_true")
    ap.add_argument("--seeds", default=None, metavar="A-B")
    ap.add_argument("--ios", type=int, default=5000)
    a = ap.parse_args(argv)
    if not a.func and a.seeds is None:
        a.func, a.seeds = True, "1-50"
    os.makedirs(a.out, exist_ok=True)
    n = 0
    if a.func:
        for f in FUNC:
            f().write(a.out)
            n += 1
    if a.seeds:
        lo, _, hi = a.seeds.partition("-")
        for s in range(int(lo), int(hi or lo) + 1):
            rand_trace(s, a.ios).write(a.out)
            n += 1
    print(f"GEN traces={n} dir={a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
