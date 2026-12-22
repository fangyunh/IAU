#!/usr/bin/env python3
"""SCP stage cycles (plan docs/superpowers/plans/2026-11-01-stage-cycle-profile.md).
Host cycles of the perf process split into I/O-lifecycle stages from a PERFDIAG=lbr record (cycles:u, LBR call stacks).
Each sample's period goes to the first stage_map.csv rule hit walking its frames leaf -> root (callers at return address
- 1) and, inside each frame, the addr2line -i inline chain inner -> outer, a line rule before a function rule. A sample
whose leaf is nvme_db_cost_spin (the modelled doorbell cost c) skips the leaf, so it takes its caller's stage, and also
counts in that stage's model column. cycles/IO = perf-stat cycles / (IOPS x task-clock s), as p14_ctr_table.py. Doorbells
are normalized per doorbell and empty polls bounded with the run's own pcie_stats counters (plan section 2).
  stage_cycles.py frames CAMPAIGN ARM   leaf inline frames by share of cycles (to write stage_map.csv)
  stage_cycles.py attr CAMPAIGN OUTDIR  OUTDIR/stage_points.csv (point x stage) and OUTDIR/stage_gates.csv (point)
  stage_cycles.py table OUTDIR          medians, depth / arm / anchor verdicts and gates (markdown on stdout)
  stage_cycles.py attr-drv DIR OUTDIR   drive_point.sh --profile output (IAU2 fxd Part 2): DIR/manifest.csv (tag,setup,qd,run_id) +
                                        run_TAG.log, perfwin_TAG.txt, perfwin_TAG.rec.data; the S0n rules; arm = setup, cell = d<qd>;
                                        stage_gates.csv gets an extra iops column
  stage_cycles.py table-drv OUTDIR      per setup x depth: stage cycles/IO, completions per poll, doorbells per IO, empty-poll share, IOPS"""
import csv, glob, math, os, re, statistics as S, subprocess, sys
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "inv"))
sys.path.insert(0, os.path.join(HERE, ".."))
import analyze as an  # noqa: E402
import check_l  # noqa: E402

MAP = os.environ.get("STAGE_MAP") or os.path.join(HERE, "stage_map.csv")
PERF = os.environ.get("PERFDIAG_PERF", "/usr/lib/linux-tools-5.15.0-198/perf")
SPIN = "nvme_db_cost_spin"
DB_COST_NS = 130.0
# loop: perf's poll loop and its two tick reads, split out of the approved app stage (app + loop = app) to
# correct the waiting share (rev 2.2)
STAGES = ["req", "cmd", "cid", "sq", "sqdb", "poll", "cpl", "cqdb", "app", "loop", "unattr"]
if os.environ.get("STAGE_MAP"):   # P16: the chase is its own stage; SCP's frozen map and tables keep their columns
    STAGES.insert(STAGES.index("unattr"), "chase")
PER_IO = ["req", "cmd", "cid", "sq", "poll_prod", "cpl"]  # the figure's per-IO I/O-stack work
METRICS = STAGES + ["empty_ub", "poll_prod", "wait", "poll_idle", "stack", "total",
                    "sqdb_1", "sqdb_1m", "sqdb_1x", "cqdb_1", "cqdb_1m", "cqdb_1x"]
CELLS = ["nzq4d32", "nzq4d64", "nzq4d128", "nzq4d512", "g6q4d512"]
if os.environ.get("STAGE_MAP"):
    CELLS = ["nzq4d128_p0", "nzq4d512_p0", "g6q4d512_p0", "g6q4d512_p2", "g6q4d512_p3"]
if os.environ.get("STAGE_CELLS"):   # T1: the cell list of the campaign (comma list), beats both defaults
    CELLS = [c for c in os.environ["STAGE_CELLS"].split(",") if c]
FRM = re.compile(r"^([0-9a-f]+) (\S+?)(?:\+0x([0-9a-f]+))? \((.*)\)$")
PCIE = re.compile(r"pcie_stats: polls=(\d+) completions=(\d+) sq_mmio=(\d+) cq_mmio=(\d+)")
IDLE = re.compile(r"^\s*idle_polls:\s+(\d+)\s*$")


def _frame(text):
    m = FRM.match(text.strip())
    return (m.group(2), int(m.group(3), 16) if m.group(3) else None, m.group(4)) if m else None


def parse_script(lines):
    """perf script -F period,ip,sym,symoff,dso -> [(period, [(sym, off or None, dso), ...] leaf first)]."""
    out = []
    for ln in lines:
        if not ln.strip():
            continue
        if ln.startswith("\t"):
            f = _frame(ln)
            if f and out:
                out[-1][1].append(f)
            continue
        head, _, rest = ln.strip().partition(" ")
        out.append((int(head), []))
        f = _frame(rest)
        if f:
            out[-1][1].append(f)
    return out


def parse_a2l(lines):
    """addr2line -a -i -f output -> {addr: [(function, file basename, line), ...] inner -> outer}."""
    res, cur, i = {}, None, 0
    while i < len(lines):
        if lines[i].startswith("0x"):
            cur = int(lines[i], 16)
            res[cur] = []
            i += 1
            continue
        f, _, l = lines[i + 1].rpartition(":")
        l = l.split(" ")[0]
        res[cur].append((lines[i], os.path.basename(f), int(l) if l.isdigit() else 0))
        i += 2
    return res


def counters(hlines):
    """polls, completions, sq / cq doorbells and idle polls summed over the perf host log's PCIE transport blocks."""
    c = defaultdict(int)
    for x in hlines:
        m = PCIE.search(x)
        if m:
            for k, v in zip(("polls", "completions", "sq_db", "cq_db"), m.groups()):
                c[k] += int(v)
        m = IDLE.match(x)
        if m:
            c["idle_polls"] += int(m.group(1))
    return c


def nm_table(binary):
    t = {}
    r = subprocess.run(["nm", "--defined-only", binary], capture_output=True, text=True)
    for ln in r.stdout.splitlines():
        x = ln.split()
        if len(x) == 3 and x[1] in "tTwW":
            a = int(x[0], 16)
            t[x[2]] = a if t.get(x[2], a) == a else None  # a name defined twice cannot be resolved by name
    return t


def resolve(samples):
    """(chains, ok): per sample, per frame (leaf first), the inline chain inner -> outer (unresolved frames keep their
    symbol); ok[i] = leaf resolved via addr2line (True), failed with a symbol table (False), no symbols (None)."""
    nms, want, keyed = {}, defaultdict(set), []  # LBR caller frames are call-instruction addresses: no - 1
    for _, fr in samples:
        k = []
        for sym, off, dso in fr:
            if dso not in nms:
                nms[dso] = nm_table(dso) if os.path.isfile(dso) else {}
            base = nms[dso].get(sym)
            a = None if base is None or off is None else base + off
            if a is not None:
                want[dso].add(a)
            k.append((dso, a, sym))
        keyed.append(k)
    lines = {}
    for dso, addrs in want.items():
        out = subprocess.run(["addr2line", "-a", "-i", "-f", "-e", dso], input="\n".join("0x%x" % a for a in sorted(addrs)),
                             capture_output=True, text=True, check=True).stdout.splitlines()
        lines[dso] = parse_a2l(out)
    res, oks = [], []
    for k in keyed:
        chains, hit = [], []
        for dso, a, sym in k:
            c = lines[dso].get(a) if a is not None else None
            hit.append(bool(c and c[0][0] != "??"))
            chains.append(c if hit[-1] else [(sym, "", 0)])
        res.append(chains)
        oks.append(None if not k else (True if hit[0] else (False if nms[k[0][0]] or (k[0][0].startswith("/") and not os.path.isfile(k[0][0])) else None)))
    return res, oks


def load_map(path, arm):
    """stage_map.csv rows arm,match,stage; arm '*' = every arm; match 'fn:NAME' or 'line:FILE:LO-HI'."""
    fn, line = {}, []
    with open(path) as fh:
        rows = list(csv.DictReader(fh))
    for r in rows:
        if r["arm"] not in ("*", arm):
            continue
        assert r["stage"] in STAGES[:-1], r
        kind, _, v = r["match"].partition(":")
        if kind == "fn":
            assert v not in fn, ("mapped twice", v)
            fn[v] = r["stage"]
        else:
            f, _, rg = v.rpartition(":")
            lo, _, hi = rg.partition("-")
            line.append((f, int(lo), int(hi), r["stage"]))
    return fn, line


def classify(chains, rules):
    fn, line = rules
    for chain in chains:
        for f, file, ln in chain:
            for lf, lo, hi, st in line:
                if lf == file and lo <= ln <= hi:
                    return st
            if f in fn:
                return fn[f]
    return "unattr"


def attribute(samples, chains, rules):
    per, model = defaultdict(float), defaultdict(float)
    for (period, fr), ch in zip(samples, chains):
        j = next((i for i, f in enumerate(fr) if f[0] == SPIN), None)
        st = classify(ch if j is None else ch[j + 1:], rules)
        per[st] += period
        if j is not None:
            model[st] += period
    return per, model


def points(camp):
    with open(os.path.join(camp, "points.csv")) as fh:
        pts = {r["point_id"]: r for r in csv.DictReader(fh)}
    with open(os.path.join(camp, "ledger.csv")) as fh:
        led = list(csv.DictReader(fh))
    for l in led:
        if l["status"] == "ok":
            yield pts[l["point_id"]], l


def stat_window(run_dir, run_id):
    w = glob.glob(os.path.join(run_dir, "logs", "perfwin_*_r%s.txt" % run_id))
    assert len(w) == 1, (run_dir, run_id, w)
    return read_stat(w[0])


def read_stat(path):
    """(perf.data path, cycles, task-clock seconds) of a perfwin_*.txt (perf stat -x ';' output)."""
    w = [path]
    c = {}
    with open(w[0]) as fh:
        for ln in fh:
            x = ln.strip().split(";")
            if len(x) >= 3 and not ln.startswith("#"):
                c[x[2]] = float(x[0])
    return w[0][:-4] + ".rec.data", c["cycles"], c["task-clock"] / 1000.0


def merge_ip(ips, chains):
    """LBR callchains start at the current function's entry (lbr entries[0].to), so the sampled IP comes from a
    perf script -G pass: it replaces the leaf when both name the same function, else it is prepended (tail call)."""
    assert len(ips) == len(chains) and all(a[0] == b[0] for a, b in zip(ips, chains)), "perf script passes differ"
    out = []
    for (period, g), (_, fr) in zip(ips, chains):
        if not g:
            out.append((period, fr))
            continue
        out.append((period, [g[0]] + (fr[1:] if fr and fr[0][0] == g[0][0] else fr)))
    return out


def perf_samples(rec):
    def run(*extra):
        return subprocess.run([PERF, "script", "-i", rec, "-F", "period,ip,sym,symoff,dso", *extra], capture_output=True,
                              text=True, check=True).stdout.splitlines()
    return merge_ip(parse_script(run("-G")), parse_script(run()))


def frames(camp, arm, top=60):
    fn, ln, tot = defaultdict(float), defaultdict(float), 0.0
    for p, l in points(camp):
        if p["arm"] != arm:
            continue
        samples = perf_samples(stat_window(l["run_dir"], p["run_id"])[0])
        for (period, _), ch in zip(samples, resolve(samples)[0]):
            if not ch:
                continue
            f, file, line = ch[0][0]
            fn[(f, ch[0][-1][0])] += period
            ln[(f, file, line)] += period
            tot += period
    for (f, outer), v in sorted(fn.items(), key=lambda x: -x[1])[:top]:
        print("fn %6.2f%% %s (in %s)" % (100 * v / tot, f, outer))
    for (f, file, line), v in sorted(ln.items(), key=lambda x: -x[1])[:top]:
        print("ln %6.2f%% %s %s:%d" % (100 * v / tot, f, file, line))


GATE_COLS = ["point_id", "arm", "cell", "run_id", "ghz", "cyc_per_io", "ledger_cyc_per_io", "samples", "closure",
             "unattr", "resolved", "polls", "idle_polls", "completions", "sq_db_per_io", "cq_db_per_io", "idle_time_frac"]


def emit_point(P, G, pid, arm, cell, run_id, rec, cyc, tc, iops, kapp, ledger_cpio, hl, map_arm, extra=()):
    """One point's stage rows (P) and gate row (G); cyc and tc are summed over the k app threads, IOPS is the total:
    cycles per IO per core = k x."""
    samples = perf_samples(rec)
    chains, ok = resolve(samples)
    per, model = attribute(samples, chains, load_map(MAP, map_arm))
    tot = sum(per.values())
    assert tot > 0, (pid, "no samples")
    den = sum(pe for (pe, _), o in zip(samples, ok) if o is not None)
    res = "%.4f" % (sum(pe for (pe, _), o in zip(samples, ok) if o) / den) if den else ""
    cpio, ghz = kapp * cyc / (iops * tc), cyc / tc / 1e9
    c = counters(hl)
    itf = check_l.perf_idle_time_frac(hl) if hl else None
    n = c["completions"]
    for s in STAGES:
        P.writerow([pid, arm, cell, run_id, s, "%.3f" % (cpio * per[s] / tot), "%.3f" % (cpio * model[s] / tot)])
    G.writerow([pid, arm, cell, run_id, "%.4f" % ghz, "%.3f" % cpio, ledger_cpio, len(samples), "%.4f" % (tot / cyc),
                "%.4f" % (per["unattr"] / tot), res, c["polls"], c["idle_polls"], n,
                "%.6f" % (c["sq_db"] / n) if n else "", "%.6f" % (c["cq_db"] / n) if n else "",
                "%.4f" % itf if itf is not None else ""] + list(extra))


def attr(camp, outdir):
    os.makedirs(outdir, exist_ok=True)
    with open(os.path.join(outdir, "stage_points.csv"), "w", newline="") as fp, \
         open(os.path.join(outdir, "stage_gates.csv"), "w", newline="") as fg:
        P, G = csv.writer(fp), csv.writer(fg)
        P.writerow(["point_id", "arm", "cell", "run_id", "stage", "cyc_per_io", "model_cyc_per_io"])
        G.writerow(GATE_COLS)
        for p, l in points(camp):
            rec, cyc, tc = stat_window(l["run_dir"], p["run_id"])
            emit_point(P, G, p["point_id"], p["arm"], p["cell"], p["run_id"], rec, cyc, tc, float(l["iops"]),
                       len(p["app_cpus"].split("+")), l.get("cycles_per_io", ""), an.host_lines(p, l) or [],
                       re.sub(r"i\d+$", "", p["arm"]))


def cyc_per_ref(path):
    """cycles / ref-cycles of a perfwin_*.txt (perf stat -x ';'), '' without a ref-cycles line; x the TSC GHz = the core clock."""
    c = {}
    for ln in open(path):
        x = ln.strip().split(";")
        if len(x) >= 3 and not ln.startswith("#"):
            c[x[2].split(":")[0]] = float(x[0])
    return "%.5f" % (c["cycles"] / c["ref-cycles"]) if c.get("ref-cycles") and c.get("cycles") else ""


def attr_drv(d, outdir):
    """drive_point.sh --profile folder D (manifest.csv: tag,setup,qd,run_id; one app core, the S0n stage rules)."""
    import make_row
    os.makedirs(outdir, exist_ok=True)
    with open(os.path.join(d, "manifest.csv")) as fh:
        man = list(csv.DictReader(fh))
    with open(os.path.join(outdir, "stage_points.csv"), "w", newline="") as fp, \
         open(os.path.join(outdir, "stage_gates.csv"), "w", newline="") as fg:
        P, G = csv.writer(fp), csv.writer(fg)
        P.writerow(["point_id", "arm", "cell", "run_id", "stage", "cyc_per_io", "model_cyc_per_io"])
        G.writerow(GATE_COLS + ["iops", "cyc_per_ref"])
        skipped = 0
        for m in man:
            log = os.path.join(d, "run_%s.log" % m["tag"])
            if not os.path.isfile(os.path.join(d, "perfwin_%s.txt" % m["tag"])):
                print("WARN no perfwin %s" % m["tag"], file=sys.stderr)   # a manifest row whose point has not run or has no profile
                skipped += 1
                continue
            rec, cyc, tc = read_stat(os.path.join(d, "perfwin_%s.txt" % m["tag"]))
            if not os.path.isfile(rec) or os.path.getsize(rec) == 0:
                print("WARN empty or missing %s, skipping %s" % (rec, m["tag"]), file=sys.stderr)
                skipped += 1
                continue
            try:
                iops = make_row.parse_iops(open(log).read())
                emit_point(P, G, m["tag"], m["setup"], "d" + m["qd"], m["run_id"], rec, cyc, tc, iops, 1, "",
                           check_l.read_lines(log), "S0n", ["%.0f" % iops, cyc_per_ref(os.path.join(d, "perfwin_%s.txt" % m["tag"]))])
            except Exception as e:   # an unreadable rec.data (perf script fails) must not kill the pass
                print("WARN %s skipped: %s" % (m["tag"], e), file=sys.stderr)
                skipped += 1
        if skipped:
            print("WARN attr-drv skipped %d of %d manifest rows" % (skipped, len(man)), file=sys.stderr)


def _f(x, k):
    return float(x[k]) if x.get(k) not in (None, "") else 0.0


def derive(d, x):
    """d: one point's stage cycles/IO (and model_<stage>); x: its stage_gates row. Adds the plan section 2 metrics. poll_prod = poll minus
    the zero-completion passes (poll_idle: the measured PERF_IDLE_TIME share less its loop part, within 0 and poll);
    empty_ub (empty queue checks, an upper bound) is only reported."""
    polls = _f(x, "polls")
    d["empty_ub"] = d["poll"] * (_f(x, "idle_polls") / polls if polls else 0.0)
    d["wait"] = _f(x, "idle_time_frac") * _f(x, "cyc_per_io") if x.get("idle_time_frac") not in (None, "") else math.nan
    # wait is the whole of every idle loop iteration (perf.c tick read to tick read), so the idle iterations' poll
    # is wait minus their share of the loop; idle_polls / polls is the idle share of IAU group polls (S0n counts
    # qpair polls, an approximation, but its wait is 0 in every cell)
    loop_idle = d["loop"] * (_f(x, "idle_polls") / polls if polls else 0.0)
    d["poll_idle"] = min(max(d["wait"] - loop_idle, 0.0), d["poll"]) if not math.isnan(d["wait"]) else math.nan
    d["poll_prod"] = d["poll"] - d["poll_idle"]
    d["stack"] = sum(d[s] for s in PER_IO)
    d["total"] = sum(d[s] for s in STAGES)
    for k in ("sqdb", "cqdb"):
        n = _f(x, k[:2] + "_db_per_io")
        d[k + "_1"] = d[k] / n if n else math.nan
        d[k + "_1m"] = (d[k] - d["model_" + k]) / n if n else math.nan
        d[k + "_1x"] = d["model_" + k] / n if n else math.nan
    d["_g"] = x
    return d


def grouped(outdir):
    """{(arm, cell): [per point dict of METRICS]} from OUTDIR/stage_points.csv and OUTDIR/stage_gates.csv."""
    with open(os.path.join(outdir, "stage_gates.csv")) as fh:
        gates = {r["point_id"]: r for r in csv.DictReader(fh)}
    with open(os.path.join(outdir, "stage_points.csv")) as fh:
        rows = list(csv.DictReader(fh))
    pt = defaultdict(lambda: defaultdict(float))
    for r in rows:
        d = pt[(r["arm"], r["cell"], r["point_id"])]
        d[r["stage"]] = float(r["cyc_per_io"])
        d["model_" + r["stage"]] = float(r["model_cyc_per_io"])
    g = defaultdict(list)
    for (arm, cell, pid), d in sorted(pt.items()):
        g[(arm, cell)].append(derive(d, gates[pid]))
    return g


def med_spread(ds, m):
    x = [d[m] for d in ds]
    if any(math.isnan(v) for v in x):
        return math.nan, math.nan
    return S.median(x), max(x) - min(x)


def _v(a, b):
    """b - a, real if |b - a| > max(10 cycles, 2 x the larger spread)."""
    if math.isnan(a[0]) or math.isnan(b[0]):
        return "n/a"
    d = b[0] - a[0]
    return "%+.1f %s" % (d, "real" if abs(d) > max(10.0, 2 * max(a[1], b[1])) else "nr")


def _ms(ms):
    return "n/a" if math.isnan(ms[0]) else "%.1f (%.1f)" % ms


def medians_md(g):
    L = []
    for arm in sorted({a for a, _ in g}):
        cells = [c for c in CELLS if (arm, c) in g]
        L += ["", "%s: median cycles (spread); per IO except *_1* = per doorbell; n = %s" % (
            arm, ", ".join(str(len(g[(arm, c)])) for c in cells)), "",
            "| metric | " + " | ".join(cells) + " |", "|---" * (len(cells) + 1) + "|"]
        for m in METRICS:
            L.append("| %s | " % m + " | ".join(_ms(med_spread(g[(arm, c)], m)) for c in cells) + " |")
        for k in ("sq_db_per_io", "cq_db_per_io"):
            L.append("| %s | " % k + " | ".join("%.4f" % S.median(_f(d["_g"], k) for d in g[(arm, c)]) for c in cells) + " |")
    return "\n".join(L)


def depth_verdicts(g):
    L = ["| arm | metric | d64 - d32 | d128 - d32 | d512 - d32 |", "|---|---|---|---|---|"]
    for arm in sorted({a for a, _ in g}):
        if (arm, "nzq4d32") not in g:
            continue
        for m in METRICS:
            row = [_v(med_spread(g[(arm, "nzq4d32")], m), med_spread(g[(arm, c)], m)) if (arm, c) in g else ""
                   for c in ("nzq4d64", "nzq4d128", "nzq4d512")]
            L.append("| " + " | ".join([arm, m] + row) + " |")
    return "\n".join(L)


def pair_verdicts(g):
    L = ["| metric | " + " | ".join("IAUf - S0n %s" % c for c in CELLS) + " | S0n Gen6 - nz d512 | IAUf Gen6 - nz d512 |",
         "|---" * (len(CELLS) + 3) + "|"]
    for m in METRICS:
        row = [_v(med_spread(g[("S0n", c)], m), med_spread(g[("IAUf", c)], m)) if ("S0n", c) in g and ("IAUf", c) in g
               else "" for c in CELLS]
        row += [_v(med_spread(g[(a, "nzq4d512")], m), med_spread(g[(a, "g6q4d512")], m))
                if (a, "nzq4d512") in g and (a, "g6q4d512") in g else "" for a in ("S0n", "IAUf")]
        L.append("| " + " | ".join([m] + row) + " |")
    return "\n".join(L)


def gates_md(g):
    pts = [d for ds in g.values() for d in ds]
    ghz = S.median(float(d["_g"]["ghz"]) for d in pts)
    L = ["| point | arm | cell | run | GHz | cycles/IO | samples | closure | unattr | SQ db model/exp | CQ db model/exp "
         "| pooled | flags |", "|---" * 13 + "|"]
    for d in sorted(pts, key=lambda d: d["_g"]["point_id"]):
        x, f, r3 = d["_g"], [], []
        if float(x["unattr"]) > 0.03:
            f.append("G1")
        if abs(float(x["closure"]) - 1) > 0.05:
            f.append("G2")
        exp = DB_COST_NS * float(x["ghz"])
        for k in ("sqdb", "cqdb"):
            r = d[k + "_1x"] / exp if not math.isnan(d[k + "_1x"]) else math.nan
            r3.append("n/a" if math.isnan(r) else "%.3f" % r)
        # G3 (rev 2.2, from the pilot): one doorbell type alone has ~330 spin samples (+-5.5 %) and the spin overruns
        # 130 ns by part of a spdk_get_ticks() iteration, so the length test pools both types (0.90-1.25) and a
        # separate test checks that no spin cycles reach a stage other than the doorbells (<= 1 %)
        n = _f(x, "sq_db_per_io") + _f(x, "cq_db_per_io")
        r = (d["model_sqdb"] + d["model_cqdb"]) / n / exp if n else math.nan
        r3.append("n/a" if math.isnan(r) else "%.3f" % r)
        if not math.isnan(r) and not 0.90 <= r <= 1.25:
            f.append("G3")
        spin = sum(d["model_" + st] for st in STAGES)
        if spin and 1 - (d["model_sqdb"] + d["model_cqdb"]) / spin > 0.01:
            f.append("G3leak")
        if x.get("resolved") not in (None, "") and float(x["resolved"]) < 0.99:
            f.append("G6")
        if abs(float(x["ghz"]) / ghz - 1) > 0.01:
            f.append("G4")
        if x["ledger_cyc_per_io"] and abs(float(x["cyc_per_io"]) / float(x["ledger_cyc_per_io"]) - 1) > 0.005:
            f.append("G5")
        if x.get("idle_time_frac") in (None, ""):
            f.append("idle")
        if int(x["samples"]) < 20000:
            f.append("samples")
        if not _f(x, "completions"):
            f.append("counters")
        L.append("| " + " | ".join([x["point_id"], x["arm"], x["cell"], x["run_id"], x["ghz"], x["cyc_per_io"],
                                    x["samples"], x["closure"], x["unattr"]] + r3 + [" ".join(f) or "ok"]) + " |")
    return "\n".join(L)


def table_drv(outdir):
    """Per setup x depth medians over the repeats: stage cycles/IO and totals, plus the load seen by the polling loop."""
    g = grouped(outdir)
    cols = ["n", "iops", "GHz", "cpl/poll", "db/IO", "empty polls", "total cyc/IO", "stack", "poll_prod", "poll_idle", "closure", "unattr"]
    L = ["| setup | depth | " + " | ".join(cols + STAGES) + " |", "|---" * (2 + len(cols) + len(STAGES)) + "|"]
    for (setup, cell), ds in sorted(g.items(), key=lambda k: (k[0][0], int(k[0][1][1:]))):
        def med(f):
            v = [f(d) for d in ds]
            return S.median(v) if v and not any(math.isnan(x) for x in v) else math.nan
        tsc = float(os.environ.get("STAGE_TSC_GHZ", "2.1"))
        row = [str(len(ds)), "%.0f" % med(lambda d: _f(d["_g"], "iops")),
               "%.3f" % med(lambda d: _f(d["_g"], "cyc_per_ref") * tsc if d["_g"].get("cyc_per_ref") else math.nan),
               "%.3f" % med(lambda d: _f(d["_g"], "completions") / _f(d["_g"], "polls") if _f(d["_g"], "polls") else math.nan),
               "%.4f" % med(lambda d: _f(d["_g"], "sq_db_per_io") + _f(d["_g"], "cq_db_per_io")),
               "%.3f" % med(lambda d: _f(d["_g"], "idle_polls") / _f(d["_g"], "polls") if _f(d["_g"], "polls") else math.nan),
               "%.1f" % med(lambda d: d["total"]), "%.1f" % med(lambda d: d["stack"]), "%.1f" % med(lambda d: d["poll_prod"]),
               "%.1f" % med(lambda d: d["poll_idle"]), "%.4f" % med(lambda d: _f(d["_g"], "closure")),
               "%.4f" % med(lambda d: _f(d["_g"], "unattr"))]
        L.append("| " + " | ".join([setup, cell[1:]] + row + ["%.1f" % med(lambda d, s=s: d[s]) for s in STAGES]) + " |")
    print("\n".join(L))


def table(outdir):
    g = grouped(outdir)
    print("\n\n".join(["## 1. Median host cycles by stage", medians_md(g),
                       "## 2. Depth against d = 32 (near-zero drive)", depth_verdicts(g),
                       "## 3. IAU against native SPDK per cell; Gen6 against near-zero at d = 512", pair_verdicts(g),
                       "## 4. Gates per point", gates_md(g)]))


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "frames":
        frames(sys.argv[2], sys.argv[3])
    elif len(sys.argv) == 4 and sys.argv[1] == "attr":
        attr(sys.argv[2], sys.argv[3])
    elif len(sys.argv) == 4 and sys.argv[1] == "attr-drv":
        attr_drv(sys.argv[2], sys.argv[3])
    elif len(sys.argv) == 3 and sys.argv[1] == "table-drv":
        table_drv(sys.argv[2])
    elif len(sys.argv) == 3 and sys.argv[1] == "table":
        table(sys.argv[2])
    else:
        sys.exit(__doc__)
