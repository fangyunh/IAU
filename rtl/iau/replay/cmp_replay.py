#!/usr/bin/env python3
"""Trace replay compare (plan Task 22): the C-model replay (model_replay.c) against the RTL replay (tile_tb --mode replay).

  cmp_replay.py --traces DIR --out DIR [--exclude NAME=DEVIATION ...] [--wall S] [--min-records N]
  cmp_replay.py --traces DIR --check        every trace through parse_trace only: TRACES OK|BAD traces=<n> (exit 0 only OK)

For every DIR/<name>.trace (parsed first: a malformed trace fails), OUT/<name>.model.out is compared with
OUT/<name>.rtl.out and both replayers' exit codes OUT/<name>.{model,rtl}.rc must read 0; prints one CMP line per trace, the
first differences, REPLAY CNT (counters compared, and those only one side has), and REPLAY PASS|FAIL traces=<n>
records=<r> cmds=<c> lst=<l> cnt=<k> attributed=<a> mismatches=<m> [excluded=<x>] [wall=<s>] (records, cmds, lst: REC, CMD
and LST lines of the model outputs compared; cnt: counter values compared; attributed: CPL events whose intended IO was
checked). Exit 0 only with mismatches=0, at least one trace compared and at least --min-records records (default 0). A trace
with neither records nor commands fails; an excluded trace is named with its deviation and not compared; an --exclude that
names no trace fails. A CPL line may carry the comment "# io <core> <cb_arg>" (capture.c, gen_trace.py): the IO the trace
writer meant; a record of that core and event in both outputs must carry that cb_arg (bytes 0-7), else a mismatch.

Trace format v1 (parse_trace; numbers 1-16 hex digits within the field width WIDTH, event number = line number, '#'
comments and blank lines allowed):
  CFG <slots> <cores> <guar> <drives> <qpd> <pos> <tick_ns>   first line
  ATTACH <drive> <nsid> <lba_shift> <max_blocks> <queues>
  REG <core>
  MEM <addr> <64 bytes>
  DESC <core> <w0> <lba> <buf> <cb_arg>
  DB <core>
  CTL <core> <op> <w0> <cb_arg of the noticed IO, or -> <buf> <cb_arg>
  SQRD <queue> <n>
  LIST <queue> <k> <first> <n>
  CPL <queue> <k> <status> <cdw0>
  TIME <ns>
Replayer output (parse_out; indices decimal, payload hex):
  REC <core> <event> <16-byte record, LAP masked>[<16-byte exception position>]
  FET <core> <event> <count>      the core's FETCHED count, printed when it changed during the event
  CMD <queue> <k> <64 bytes>      the k-th command the drive read from the queue
  LST <queue> <k> <event> <i> <entry>  page-list entry i of the k-th command, read in the event (entry hex)
  DBV <queue> sq|cq <event> <value>   the last doorbell value of the event
  NOOP <event> <text>             a CPL or LIST that names no command the drive holds, or an empty or oversized list read
  CNT <name> <value>              a tile counter at the end
  ERR <event> <text>              a replayer error (counts as a mismatch)
  END events=<n>                  last line
Compare: records per (core, event) and LST entries as multisets, bit-exact; CMD, FET and DBV equal; counters both sides
have equal (CNT_COMMON must be on both); END equal in both; every NOOP and ERR line is a mismatch.
"""
import argparse
import os
import re
import sys
from collections import Counter

# Field widths in bits per event (model_replay.c and replay.cpp check the same table); MEM's payload is 64 bytes of hex
# and CTL's fourth field may be '-' (no noticed IO)
WIDTH = {"CFG": (32,) * 7, "ATTACH": (7, 32, 5, 17, 2), "REG": (8,), "MEM": (64, None), "DESC": (8, 64, 64, 64, 64),
         "DB": (8,), "CTL": (8, 8, 64, 64, 64, 64), "SQRD": (8, 16), "LIST": (8, 64, 16, 16), "CPL": (8, 64, 16, 32),
         "TIME": (32,)}
HEX = re.compile(r"^[0-9a-fA-F]+$")
NUM = re.compile(r"^[0-9a-fA-F]{1,16}$")
# counters with one meaning in both replayers (C model: submit.stale, finish.{dropped,late,timeouts,quarantined})
CNT_COMMON = ("dropped", "late", "quarantined", "stale", "timeouts")


def cb_of(rec):
    """The cb_arg of a REC payload (its bytes 0-7, little endian)."""
    return int.from_bytes(bytes.fromhex(rec[:16]), "little")


def cpl_attrib(lines):
    """[(event, core, cb_arg)] of the CPL lines with an "# io <core> <cb_arg>" comment; ValueError on a malformed one."""
    at = []
    for n, raw in enumerate(lines, 1):
        if not raw.startswith("CPL ") or "#" not in raw:
            continue
        c = raw.split("#", 1)[1].split()
        if not c or c[0] != "io":
            continue
        if len(c) != 3 or not all(NUM.match(x) for x in c[1:]):
            raise ValueError(f"line {n}: {raw!r}: the CPL comment must be io <core> <cb_arg>")
        at.append((n, int(c[1], 16), int(c[2], 16)))
    return at


def parse_trace(lines):
    """Events [(line number, kind, fields)] of a v1 trace; ValueError on a malformed line."""
    ev = []
    for n, raw in enumerate(lines, 1):
        s = raw.split("#", 1)[0].split()
        if not s:
            continue
        k, f = s[0], s[1:]
        if k not in WIDTH or len(f) != len(WIDTH[k]):
            raise ValueError(f"line {n}: {raw!r}: unknown event or wrong field count")
        if (k == "CFG") != (not ev):
            raise ValueError(f"line {n}: CFG must be the first event and only once")
        for i, (x, w) in enumerate(zip(f, WIDTH[k])):
            if w is None:
                if len(x) != 128 or not HEX.match(x):
                    raise ValueError(f"line {n}: MEM needs 64 bytes of hex")
            elif not (k == "CTL" and i == 3 and x == "-") and not (NUM.match(x) and int(x, 16) >> w == 0):
                raise ValueError(f"line {n}: field {i + 1} {x!r} is not a {w}-bit hex number")
        if k == "CTL" and int(f[2], 16) & 0xFF != int(f[1], 16):
            raise ValueError(f"line {n}: CTL op differs from w0 bits 0-7")
        ev.append((n, k, f))
    if not ev:
        raise ValueError("empty trace")
    return ev


class Out:
    def __init__(self):
        self.rec, self.fet, self.cmd, self.dbv, self.cnt = {}, {}, {}, {}, {}
        self.lst, self.err, self.noop, self.events = Counter(), [], [], None


def parse_out(lines):
    """A replayer output; ValueError on a malformed or repeated line."""
    o = Out()

    def once(d, key, v, what):
        if key in d:
            raise ValueError(f"{what} twice")
        d[key] = v

    for n, raw in enumerate(lines, 1):
        s = raw.split()
        if not s:
            continue
        k = s[0]
        try:
            if k == "REC" and len(s) == 4 and len(s[3]) in (32, 64) and HEX.match(s[3]):
                o.rec.setdefault((int(s[1]), int(s[2])), Counter())[s[3].lower()] += 1
            elif k == "FET" and len(s) == 4:
                once(o.fet, (int(s[1]), int(s[2])), int(s[3]), "FET")
            elif k == "CMD" and len(s) == 4 and len(s[3]) == 128 and HEX.match(s[3]):
                once(o.cmd, (int(s[1]), int(s[2])), s[3].lower(), "CMD")
            elif k == "LST" and len(s) == 6 and NUM.match(s[5]):
                o.lst[(int(s[1]), int(s[2]), int(s[3]), int(s[4]), int(s[5], 16))] += 1
            elif k == "DBV" and len(s) == 5 and s[2] in ("sq", "cq"):
                once(o.dbv, (int(s[1]), s[2], int(s[3])), int(s[4]), "DBV")
            elif k == "CNT" and len(s) == 3:
                once(o.cnt, s[1], int(s[2]), "CNT")
            elif k == "NOOP" and len(s) >= 3:
                o.noop.append(raw.strip())
            elif k == "ERR":
                o.err.append(raw.strip())
            elif k == "END" and len(s) == 2 and s[1].startswith("events="):
                o.events = int(s[1][7:])
            else:
                raise ValueError("unknown line")
        except ValueError as e:
            raise ValueError(f"line {n}: {raw.strip()!r}: {e}") from None
    return o


def compare(m, r, show=10, attrib=()):
    """(mismatches, notes): m the model output, r the RTL output, attrib cpl_attrib() of the trace."""
    notes = []
    bad = 0

    def note(s):
        if len(notes) < show:
            notes.append(s)

    if m.events is None or r.events is None or m.events != r.events:
        bad += 1
        note(f"END events model {m.events} rtl {r.events} (missing END: a replayer stopped early)")
    for who, o in (("model", m), ("rtl", r)):
        for e in o.err + o.noop:
            bad += 1
            note(f"{who}: {e}")
        for c in CNT_COMMON:
            if c not in o.cnt:
                bad += 1
                note(f"{who}: no CNT {c}")
    for key in sorted(set(m.rec) | set(r.rec)):
        a, b = m.rec.get(key, Counter()), r.rec.get(key, Counter())
        if a != b:
            for x, c in (a - b).items():
                bad += c
                note(f"REC core {key[0]} event {key[1]}: model only {x} x{c}")
            for x, c in (b - a).items():
                bad += c
                note(f"REC core {key[0]} event {key[1]}: rtl only {x} x{c}")
    for who, d in (("model", m.lst - r.lst), ("rtl", r.lst - m.lst)):
        for (q, k, ev, i, e), c in sorted(d.items()):
            bad += c
            note(f"LST queue {q} k {k} event {ev} entry {i}: {who} only {e:x} x{c}")
    for ev, core, cb in attrib:
        for who, o in (("model", m), ("rtl", r)):
            if not any(cb_of(x) == cb for x in o.rec.get((core, ev), ())):
                bad += 1
                note(f"CPL event {ev}: {who} has no record of core {core} with the intended cb_arg {cb:x}")
    both = set(m.cnt) & set(r.cnt)
    for name, da, db in (("CMD", m.cmd, r.cmd), ("FET", m.fet, r.fet), ("DBV", m.dbv, r.dbv),
                         ("CNT", {k: m.cnt[k] for k in both}, {k: r.cnt[k] for k in both})):
        for key in sorted(set(da) | set(db)):
            if da.get(key) != db.get(key):
                bad += 1
                note(f"{name} {key}: model {da.get(key)} rtl {db.get(key)}")
    return bad, notes


def read_rc(path):
    """A replayer's exit code file: the code, or a text saying why there is none."""
    try:
        with open(path) as f:
            return int(f.read().strip())
    except (OSError, ValueError) as e:
        return f"no exit code ({e.__class__.__name__})"


def trace_names(d):
    return sorted(f[:-6] for f in os.listdir(d) if f.endswith(".trace"))


def parse_file(path):
    """(events, CPL attributions) of a trace file."""
    with open(path) as f:
        lines = f.read().splitlines()
    return parse_trace(lines), cpl_attrib(lines)


def check(traces):
    names, bad = trace_names(traces), 0
    for name in names:
        try:
            parse_file(os.path.join(traces, name + ".trace"))
        except (OSError, ValueError) as e:
            bad += 1
            print(f"TRACE BAD {name} {e}")
    ok = bad == 0 and names
    print(f"TRACES {'OK' if ok else 'BAD'} traces={len(names)} bad={bad}")
    return 0 if ok else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--traces", required=True)
    ap.add_argument("--out")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--exclude", action="append", default=[], metavar="NAME=DEVIATION")
    ap.add_argument("--wall", type=int, default=None)
    ap.add_argument("--show", type=int, default=10)
    ap.add_argument("--min-records", type=int, default=0)
    a = ap.parse_args(argv)
    if a.check:
        return check(a.traces)
    if not a.out:
        ap.error("--out is required unless --check")
    excl = {}
    for x in a.exclude:
        name, sep, why = x.partition("=")
        if not sep or not why.strip():
            ap.error(f"--exclude {x!r}: NAME=DEVIATION")
        excl[name] = why.strip()
    names = trace_names(a.traces)
    traces = records = cmds = lst = cnt = total = attributed = 0
    one = {"model": set(), "rtl": set()}
    compared = set()
    for name in names:
        if name in excl:
            print(f"REPLAY EXCLUDED {name} {excl[name]}")
            continue
        traces += 1
        try:
            _, attrib = parse_file(os.path.join(a.traces, name + ".trace"))
        except (OSError, ValueError) as e:
            total += 1
            print(f"CMP {name} FAIL trace: {e}")
            continue
        try:
            outs = []
            for side in ("model", "rtl"):
                with open(os.path.join(a.out, f"{name}.{side}.out")) as f:
                    outs.append(parse_out(f.read().splitlines()))
        except (OSError, ValueError) as e:
            total += 1
            print(f"CMP {name} FAIL output: {e}")
            continue
        bad, notes = compare(outs[0], outs[1], a.show, attrib)
        for side in ("model", "rtl"):
            rc = read_rc(os.path.join(a.out, f"{name}.{side}.rc"))
            if rc != 0:
                bad += 1
                notes.insert(0, f"{side} exit code {rc}")
        nrec = sum(sum(c.values()) for c in outs[0].rec.values())
        if nrec == 0 and not outs[0].cmd:
            bad += 1
            notes.insert(0, "no records and no commands compared")
        both = set(outs[0].cnt) & set(outs[1].cnt)
        compared |= both
        one["model"] |= set(outs[0].cnt) - both
        one["rtl"] |= set(outs[1].cnt) - both
        nlst = sum(outs[0].lst.values())
        records += nrec
        cmds += len(outs[0].cmd)
        lst += nlst
        cnt += len(both)
        attributed += len(attrib)
        total += bad
        print(f"CMP {name} {'PASS' if bad == 0 else 'FAIL'} records={nrec} cmds={len(outs[0].cmd)} lst={nlst} "
              f"attributed={len(attrib)} mismatches={bad}")
        for s in notes[:a.show]:
            print(f"  {s}")
    unused = sorted(set(excl) - set(names))
    if unused:
        print(f"REPLAY ERROR --exclude names no trace: {' '.join(unused)}")
        total += len(unused)
    print(f"REPLAY CNT compared={','.join(sorted(compared)) or '-'} model_only={','.join(sorted(one['model'])) or '-'} "
          f"rtl_only={','.join(sorted(one['rtl'])) or '-'}")
    if records < a.min_records:
        print(f"REPLAY ERROR records={records} below the floor --min-records {a.min_records}")
    ok = total == 0 and traces > 0 and records >= a.min_records
    tail = (f" excluded={len(excl)}" if excl else "") + (f" wall={a.wall}" if a.wall is not None else "")
    print(f"REPLAY {'PASS' if ok else 'FAIL'} traces={traces} records={records} cmds={cmds} lst={lst} cnt={cnt} "
          f"attributed={attributed} mismatches={total}{tail}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
