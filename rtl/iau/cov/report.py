#!/usr/bin/env python3
"""IAU2 tile coverage report (plan Task 20): report.py COVDIR --exclusions FILE [--expect-files N] [--root DIR] [--max-holes N]

Merges every COVDIR/**/*.dat (except COVDIR/merged.dat) with `verilator_coverage --write COVDIR/merged.dat` ($VERILATOR_COVERAGE
overrides the tool) and prints, for the RTL (files under rtl/iau/src/; a .dat source path is cut to its rtl/iau/src/ part, so
"./rtl/..." or an absolute path from another cwd or a clean-tree export counts the same):
  LINE    source lines (the S line ranges of the line and branch points) with a hit; a line counts as excluded when every
          point on it is excluded;
  BLOCK   line and branch points hit (Verilator's basic blocks and if/else, case and ?: arms);
  TOGGLE  bits that went both 0->1 and 1->0, control and data apart. Rule: a CONTROL signal is 1 bit wide (valid,
          ready, enable, strobe, flag, select); every wider signal is DATA (payload, address, index, counter and state
          code buses). State codes are gated per state by the c_fsm_* cover points (C4.5) instead, ring indices by the
          c_ring_* wraps. The width is the number of distinct bit indices of the signal in its scope (coverage.dat
          carries no width);
  EXPR    expression terms hit (reported, not gated: the Task 20 pass list has no expression criterion);
  COVER   user cover points (every `cover property`, iau2_cover.sv and the block *_sva.sv), keyed on the h field;
then every HOLE not in the exclusions: an unhit block point, an unhit cover point, an untoggled control bit.
Points of rtl/iau/src/iau2_defs.vh are summed over the modules that include it: it is one generated header in every
module (C4.9), so a function a module never calls is no hardware there, and the header counts as one source.
Ids (what an exclusion matches): `block <file>:<line>:<col> <type>:<label> <h>`, `cover <h>`, `toggle <file> <h> <signal>`
(a scalar) or `toggle <file> <h> <signal>[<bit>]`.
Exclusion file: one `<kind> <pattern> [@ <anchor>] | <reason>` per line (kind block, cover or toggle; `#` comments). In a
pattern `*` matches any text, `?` one character and `{a,b}` one of the listed texts, all else is literal; a toggle pattern may
end in ` rise` or ` fall`: the entry excludes only that missing direction (0->1 or 1->0), so a bit that also lacks the other
direction stays a hole (a HOLE line names the missing directions not excluded). A block pattern that cites source lines
(`<file>:<line>:` or `<file>:{<l1>,<l2>}:`) needs an anchor: text that each cited line of <file> (under --root, default the
repo of this script) must contain, so a line that moved (an edit, a --gen of iau2_defs.vh) fails loudly instead of excluding
another point. Exclusions are matched against holes only, so an entry whose points were all hit (or that names nothing) is
reported stale.
Exit 0: no hole left (COV PASS); 1: holes (COV FAIL); 2: bad input (no .dat, a .dat count other than --expect-files,
verilator_coverage failed, no line or block point under rtl/iau/src/, an exclusion line without a reason, of an unknown kind,
with a missing or moved anchor, or that matches no hole); 3: an internal error (a traceback; not a coverage verdict).
"""
import argparse, collections, os, re, subprocess, sys, traceback

CTRL_W = 1   # control = 1-bit signals (see TOGGLE above)
RTL = "rtl/iau/src/"
DEFS = RTL + "iau2_defs.vh"
REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))


def die(msg):
    print(f"COV ERROR {msg}")
    sys.exit(2)


def points(path):
    """(key dict, count) per point of a coverage.dat."""
    with open(path, encoding="latin-1") as f:
        for line in f:
            if not line.startswith("C '"):
                continue
            body, cnt = line[3:].rsplit("' ", 1)
            yield dict(p.split("\x02", 1) for p in body.split("\x01") if "\x02" in p), int(cnt)


def src_of(f):
    """the rtl/iau/src/... part of a .dat source path, or None outside the RTL"""
    m = re.search(r"(?:^|/)(" + re.escape(RTL) + r".*)$", os.path.normpath(f).replace(os.sep, "/"))
    return m.group(1) if m else None


def glob_re(pat):
    out, i = "", 0
    while i < len(pat):
        c = pat[i]
        j = pat.find("}", i) if c == "{" else -1
        if j > i:                                  # {a,b,c}: one of the literal alternatives
            out += "(?:" + "|".join(re.escape(x) for x in pat[i + 1:j].split(",")) + ")"
            i = j + 1
            continue
        out += ".*" if c == "*" else "." if c == "?" else re.escape(c)
        i += 1
    return re.compile(out + r"\Z")


def check_anchor(path, n, pat, anchor, root):
    """a block pattern citing <file>:<line>: (or :{l1,l2}:) needs an anchor found on each cited line of the source"""
    m = re.match(r"(\S+?):(\d+|\{[\d,]+\}):", pat)
    if not m:
        if anchor:
            die(f"{path}:{n}: an anchor needs a block pattern that cites source lines")
        return
    if not anchor:
        die(f"{path}:{n}: a line-keyed block exclusion needs an anchor ('@ <text of the line>')")
    try:
        with open(os.path.join(root, m.group(1)), encoding="latin-1") as f:
            src = f.read().split("\n")
    except OSError as err:
        die(f"{path}:{n}: cannot read the cited source: {err}")
    for ln in (int(x) for x in m.group(2).strip("{}").split(",")):
        if not 1 <= ln <= len(src) or anchor not in src[ln - 1]:
            die(f"{path}:{n}: {m.group(1)}:{ln} does not contain the anchor '{anchor}' (the line moved?)")


def load_excl(path, root):
    out = []
    with open(path) as f:
        for n, raw in enumerate(f, 1):
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            spec, _, reason = line.partition("|")
            spec, _, anchor = spec.partition(" @ ")
            parts = spec.split(None, 1)
            if len(parts) != 2 or parts[0] not in ("block", "cover", "toggle") or not reason.strip():
                die(f"{path}:{n}: want '<block|cover|toggle> <pattern> [@ <anchor>] | <reason>': {line}")
            kind, pat, anchor = parts[0], parts[1].strip(), anchor.strip()
            if kind == "block":
                check_anchor(path, n, pat, anchor, root)
            elif anchor:
                die(f"{path}:{n}: an anchor needs a block pattern that cites source lines")
            dr = None
            m = re.match(r"(.*) (rise|fall)$", pat) if kind == "toggle" else None
            if m:
                pat, dr = m.group(1), {"rise": "0->1", "fall": "1->0"}[m.group(2)]
            out.append({"kind": kind, "re": glob_re(f"{kind} {pat}"), "dir": dr, "line": n, "text": line, "used": 0})
    return out


def excluded(ex, kind, pid, bit=None, d=None):
    """pid is matched whole (bit None: a scalar, else '<pid>[<bit>]'); d: the missing toggle direction asked about (an entry
    with a direction matches only that one)."""
    for e in ex:
        if e["kind"] != kind or (e.get("dir") and e["dir"] != d):
            continue
        if e["re"].match(pid if bit is None else f"{pid}[{bit}]"):
            e["used"] += 1
            return True
    return False


def lines_of(k):
    s = k.get("S") or k["l"]
    out = []
    for part in s.split(","):
        a, _, b = part.partition("-")
        out.extend(range(int(a), int(b or a) + 1))
    return out


def pct(h, t):
    return f"{100.0 * h / t:.2f}" if t else "100.00"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("covdir")
    ap.add_argument("--exclusions", required=True)
    ap.add_argument("--max-holes", type=int, default=400, help="hole lines printed (all are counted)")
    ap.add_argument("--expect-files", type=int, help="the number of .dat files the runs wrote (run_regress.sh)")
    ap.add_argument("--root", default=REPO, help="the tree the exclusion anchors are read from (default: this script's repo)")
    a = ap.parse_args()
    merged = os.path.join(a.covdir, "merged.dat")
    dats = sorted(os.path.join(r, f) for r, _, fs in os.walk(a.covdir) for f in fs
                  if f.endswith(".dat") and os.path.join(r, f) != merged)
    if not dats:
        die(f"no .dat files under {a.covdir}")
    if a.expect_files is not None and len(dats) != a.expect_files:
        die(f"{len(dats)} .dat files under {a.covdir}, the runs wrote {a.expect_files}")
    ex = load_excl(a.exclusions, a.root)
    tool = os.environ.get("VERILATOR_COVERAGE", "verilator_coverage")
    try:
        r = subprocess.run([tool, "--write", merged] + dats, capture_output=True, text=True)
    except OSError as err:
        die(f"{tool}: {err}")
    if r.returncode != 0:
        die(f"{tool} exited {r.returncode}: {r.stderr.strip()[-300:]}")

    blocks = collections.Counter()   # id -> hits
    blines = {}                      # id -> source lines
    expr = collections.Counter()
    covers = collections.Counter()
    tog = collections.defaultdict(lambda: collections.defaultdict(lambda: [0, 0]))  # (file, h, signal) -> bit -> [up, down]
    for k, c in points(merged):
        t, f = k.get("t"), src_of(k.get("f", ""))
        if t == "user":
            covers["cover " + k["h"]] += c
            continue
        if f is None:
            continue
        h = "*" if f == DEFS else k.get("h", "")
        if t in ("line", "branch"):
            pid = f"block {f}:{k['l']}:{k.get('n', '0')} {t}:{k.get('o', '')} {h}"
            blocks[pid] += c
            blines[pid] = [(f, x) for x in lines_of(k)]
        elif t == "expr":
            expr[f"expr {f}:{k['l']}:{k.get('n', '0')} {k.get('o', '')} {h}"] += c
        elif t == "toggle":
            name, _, d = k["o"].rpartition(":")
            m = re.match(r"(.*)\[(\d+)\]$", name)
            sig, bit = (m.group(1), int(m.group(2))) if m else (name, None)
            tog[(f, h, sig)][bit][0 if d == "0->1" else 1] += c

    holes = []
    # blocks and lines
    bx = {p: not blocks[p] and excluded(ex, "block", p) for p in blocks}
    holes += [p for p in blocks if not blocks[p] and not bx[p]]
    lstat = collections.defaultdict(lambda: [False, True])  # (file, line) -> [hit, all excluded]
    for p, ls in blines.items():
        for fl in ls:
            lstat[fl][0] |= blocks[p] > 0
            lstat[fl][1] &= bx[p]
    nl = len(lstat)
    nl_hit = sum(1 for v in lstat.values() if v[0])
    nl_in = sum(1 for v in lstat.values() if not v[1] or v[0])
    nb, nb_hit = len(blocks), sum(1 for v in blocks.values() if v)
    nb_in = sum(1 for p in blocks if blocks[p] or not bx[p])
    if nb == 0 or nl == 0:
        die(f"no line or block point under {RTL} in {merged} (lines {nl}, block points {nb}): wrong source paths?")
    # covers
    cx = {p: not covers[p] and excluded(ex, "cover", p) for p in covers}
    holes += [p for p in covers if not covers[p] and not cx[p]]
    nc, nc_hit = len(covers), sum(1 for v in covers.values() if v)
    nc_in = sum(1 for p in covers if covers[p] or not cx[p])
    # toggles
    n = {"control": [0, 0, 0], "data": [0, 0, 0]}   # bits, toggled, excluded untoggled
    tholes = collections.defaultdict(list)
    for (f, h, sig), bits in tog.items():
        cls = "control" if len(bits) <= CTRL_W else "data"
        pid = f"toggle {f} {h} {sig}"
        for b, (u, dn) in sorted(bits.items(), key=lambda x: -1 if x[0] is None else x[0]):
            n[cls][0] += 1
            miss = [d for d, c in (("0->1", u), ("1->0", dn)) if not c]
            rem = [d for d in miss if not excluded(ex, "toggle", pid, b, d)]   # missing and not excluded
            if not miss:
                n[cls][1] += 1
            elif not rem:
                n[cls][2] += 1
            elif cls == "control":
                tholes[pid].append((b, rem))
    ne, ne_hit = len(expr), sum(1 for v in expr.values() if v)

    print(f"COV files={len(dats)} merged={merged} exclusions={len(ex)} ({a.exclusions})")
    print(f"LINE lines {nl_hit}/{nl} {pct(nl_hit, nl)} %; after exclusions {nl_hit}/{nl_in} {pct(nl_hit, nl_in)} %")
    print(f"BLOCK points {nb_hit}/{nb} {pct(nb_hit, nb)} %; after exclusions {nb_hit}/{nb_in} {pct(nb_hit, nb_in)} %")
    for cls in ("control", "data"):
        b, tg, xu = n[cls]
        print(f"TOGGLE {cls} bits {tg}/{b} {pct(tg, b)} %; after exclusions {tg}/{b - xu} {pct(tg, b - xu)} %"
              + (" (rule: 1-bit signals)" if cls == "control" else " (rule: wider signals; not gated)"))
    print(f"EXPR terms {ne_hit}/{ne} {pct(ne_hit, ne)} % (reported, not gated)")
    print(f"COVER points {nc_hit}/{nc} hit; after exclusions {nc_hit}/{nc_in} {pct(nc_hit, nc_in)} %")
    stale = [e for e in ex if not e["used"]]
    for e in stale:
        print(f"COV ERROR exclusion line {e['line']} matches no hole: {e['text']}")
    nh = len(holes) + sum(len(v) for v in tholes.values())
    shown = 0
    for p in holes:
        if shown < a.max_holes:
            print(f"HOLE {p}")
        shown += 1
    for pid, bs in sorted(tholes.items()):
        if shown < a.max_holes:
            no = "/".join(sorted({d for _, m in bs for d in m}))
            print(f"HOLE {pid} (no {no})" if bs[0][0] is None else
                  f"HOLE {pid}[{','.join(str(b) for b, _ in bs)}] ({len(bs)} bits; no {no})")
        shown += 1
    if stale:
        sys.exit(2)
    print(f"COV {'PASS' if nh == 0 else 'FAIL'} holes={nh} (block {sum(1 for p in holes if p.startswith('block'))}, "
          f"cover {sum(1 for p in holes if p.startswith('cover'))}, toggle control bits {nh - len(holes)})")
    sys.exit(0 if nh == 0 else 1)


if __name__ == "__main__":
    try:
        main()
    except SystemExit:
        raise
    except BaseException:  # a crash is no coverage verdict: rc 3, never the holes code 1
        traceback.print_exc()
        print("COV ERROR internal error (traceback above)")
        sys.exit(3)
