#!/usr/bin/env python3
"""t1_table.py [--csv OUT] [--pf5 K1DIR,K2DIR,...] [--pf5-cell C1,C2] CAMPAIGN_DIR... : the per-workload results table of the IAU2 TS plan (TSd against S0nd, plus continuity arms).

Per cell (arm ids lose a k-form suffix i<k>): ns/IO = app cores x 1e9 / IOPS, cycles/IO (ledger cycles_per_io, cycles mode),
IOPS per app core; for the pair TSd vs S0nd: gain % = IOPS ratio - 1, delta (TSd - S0nd) in ns and cycles, threshold
max(2.5 ns, 2 x the larger per-arm spread) in ns and max(2.5 ns x median GHz, 2 x the larger spread) in cycles (GHz = ledger ghz
of both arms' points; absent -> cycles rule n/a), real_ns, real_cyc (yes/no/n/a), real = both rules where both apply (cycles n/a -> ns alone), and a label:
  not CPU-bound      an arm's median idle_time_frac > 0.05
  model-limited      the native arm is labelled (device busy > 0.70 or CQDMA gates)
  lower bound + gate the TSd arm has a point labelled lower bound (stand-in busy / DMA full_waits / p50 gate, check_l ts_label)
  judged             none of the above
Labels read <dir>/check_l.csv (check_l.py --out); a dir without it gives "unchecked"; points whose verdict is FAIL are dropped
(the cell is labelled "check_l FAIL (n dropped)"); fewer than 5 repeats in an arm gives "n<5 repeats", a missing idle or busy gives
"unchecked"; a cell whose check_l ts_dma_rule says "not applied" gets "; DMA p50 rule not applied" appended. A (cell, arm, k) found
in more than one dir is never pooled: one row per dir plus a stderr warning. A stage campaign adds the per-stage
delta (TSd - S0nd cycles/IO) from <dir>/stage_points.csv or <dir>/stage/stage_points.csv (stage_cycles.py attr; with its
stage_gates.csv beside it also wait, poll_idle, stack and total by stage_cycles.derive). Labels list every one that applies.
Further sections: native delivery S0nd - S0nt per cell (same effect rule); PF-6 at cells with a TSd0 arm (ledger p50/p99 us,
delta against S0nd); PF-5 (--pf5, the first dir is k = 1, as docs/superpowers/iau2/cl_r2/c6620/pf5.py): delta_k / delta_1 in
cycles, paired range by run_id, GHz per arm and the clock gap, and the ns ratio beside it. --csv writes the main table."""
import argparse
import csv
import os
import re
import statistics as S
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "inv"))
sys.path.insert(0, HERE)
import invstats as st  # noqa: E402

NATIVE, JUDGED = "S0nd", "TSd"
CONT = ("S0n", "S0nt", "IAU2t")      # continuity arms, listed without a delta
IDLE_MAX, BUSY_MAX, NS_FLOOR = 0.05, 0.70, 2.5
STAGES = ["req", "cmd", "cid", "sq", "sqdb", "poll", "cpl", "cqdb", "app", "loop", "unattr"]
DERIVED = ["wait", "poll_idle", "stack", "total"]   # stage_cycles.derive, only with stage_gates.csv
MIN_REPS = 5
NAN = float("nan")


def fnum(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return NAN


def read(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def ncpus(s):
    n = 0
    for x in s.split("+"):
        a, _, b = x.partition("-")
        n += int(b) - int(a) + 1 if b else 1
    return n


def load(d):
    pts = {r["point_id"]: r for r in read(os.path.join(d, "points.csv"))}
    cl = os.path.join(d, "check_l.csv")
    chk = {r["point_id"]: r for r in read(cl)} if os.path.isfile(cl) else None
    out = []
    for l in read(os.path.join(d, "ledger.csv")):
        if l["status"] != "ok":
            continue
        p = pts[l["point_id"]]
        c = chk.get(l["point_id"]) if chk is not None else None
        out.append(dict(dir=d, fail=bool(c) and c.get("verdict") == "FAIL",
                        norule=bool(c) and (c.get("ts_dma_rule") or "").startswith("not applied"), arm=re.sub(r"i\d+$", "", p["arm"]), cell=p["cell"], iops=float(l["iops"]), k=ncpus(p["app_cpus"]),
                        cyc=fnum(l.get("cycles_per_io")), ghz=fnum(l.get("ghz")), busy=fnum(l.get("busy_max")),
                        run=p.get("run_id"), p50=fnum(l.get("p50_us")), p99=fnum(l.get("p99_us")),
                        idle=fnum(c.get("idle_time_frac")) if c else NAN, tsl=(c.get("ts_label") or "") if c else None))
    return out


def stages(d):
    for sub in ("", "stage", "analysis"):
        f = os.path.join(d, sub, "stage_points.csv")
        if os.path.isfile(f):
            g = {}
            if os.path.isfile(os.path.join(d, sub, "stage_gates.csv")):
                import stage_cycles as sc   # noqa: E402 (late: only stage campaigns need it)
                for (arm, cell), pts in sc.grouped(os.path.join(d, sub)).items():
                    for m in STAGES + DERIVED:
                        g[(cell, re.sub(r"i\d+$", "", arm), m)] = [x[m] for x in pts]
                return g
            for r in read(f):
                g.setdefault((r["cell"], re.sub(r"i\d+$", "", r["arm"]), r["stage"]), []).append(float(r["cyc_per_io"]))
            return g
    return {}


def finite(v):
    return [x for x in v if x == x]


def med(v):
    v = finite(v)
    return S.median(v) if v else NAN


def spread(v):
    v = finite(v)
    return max(v) - min(v) if v else 0.0


def label(n, t):
    if any(r["tsl"] is None for r in n + t):
        return "unchecked"
    if len(n) < MIN_REPS or len(t) < MIN_REPS:
        return "n<5 repeats"
    if any(x != x for r in n + t for x in (r["idle"], r["busy"])):
        return "unchecked"
    L = []
    if any(finite([r["idle"] for r in a]) and med([r["idle"] for r in a]) > IDLE_MAX for a in (n, t)):
        L.append("not CPU-bound")
    if any(r["tsl"] for r in n) or any(r["busy"] > BUSY_MAX for r in n):
        L.append("model-limited")
    if any(r["tsl"] for r in t):
        L.append("lower bound + gate")
    return "; ".join(L) or "judged"


def nsl(rs):
    return [st.ns_per_io(r["iops"], r["k"]) for r in rs]


def cyl(rs):
    return [r["cyc"] for r in rs]


def pair(n, t):
    """t - n by the plan section 2 effect rule (ns and cycles)."""
    dn = med(nsl(t)) - med(nsl(n))
    th = max(NS_FLOOR, 2 * max(spread(nsl(n)), spread(nsl(t))))
    dc = med(cyl(t)) - med(cyl(n))
    ghz = med([r["ghz"] for r in n + t])
    thc = max(NS_FLOOR * ghz, 2 * max(spread(cyl(n)), spread(cyl(t)))) if ghz == ghz else NAN
    rn = abs(dn) > th
    rc = "n/a" if thc != thc or dc != dc else "yes" if abs(dc) > thc else "no"
    return dict(dn=dn, th=th, dc=dc, thc=thc, rn=rn, rc=rc, real=rn and rc != "no",
                gain=(med([r["iops"] for r in t]) / med([r["iops"] for r in n]) - 1) * 100)


def fmt(x, f="%.2f"):
    return "n/a" if x != x else f % x


def table(dirs, pf5=(), rows_out=None, pf5_cells=()):
    rows, stg = [], {}
    for d in dirs:
        rows += load(d)
        stg.update(stages(d))
    g, drop, norule, seen = {}, {}, set(), {}
    for r in rows:
        key = (r["cell"], r["k"], r["dir"])
        seen.setdefault((r["cell"], r["arm"], r["k"]), set()).add(r["dir"])
        if r["fail"]:
            drop[key] = drop.get(key, 0) + 1
            continue
        if r["norule"]:
            norule.add(key)
        g.setdefault(key + (r["arm"],), []).append(r)
    for (c, a, k), ds in sorted(seen.items()):
        if len(ds) > 1:
            print("warning: (cell %s, arm %s, k %d) is in more than one campaign dir (%s); not pooled" % (c, a, k, ", ".join(sorted(ds))),
                  file=sys.stderr)
    ks = {}
    for c, k, _ in {kk[:3] for kk in g} | set(drop):
        ks.setdefault(c, set()).add(k)
    nd = len(dirs)
    L = ["| cell | arm | n | ns/IO | cycles/IO | GHz | IOPS per core | gain % | delta ns | delta cycles | threshold ns | real_ns | real_cyc | real | label |",
         "|" + "---|" * 15]
    if rows_out is not None:
        rows_out.append(["dir", "cell", "arm", "k", "n", "ns_io", "cyc_io", "ghz", "iops_core", "gain_pct", "delta_ns", "delta_cyc",
                         "thr_ns", "real_ns", "real_cyc", "real", "label"])
    for key in sorted({kk[:3] for kk in g} | set(drop)):
        cell = key[0] + (" k=%d" % key[1] if len(ks[key[0]]) > 1 else "") + (" [%s]" % os.path.basename(os.path.abspath(key[2])) if nd > 1 else "")
        extra = "; DMA p50 rule not applied" if key in norule else ""
        for arm in (*CONT[:2], NATIVE, JUDGED, CONT[2]):
            rs = g.get(key + (arm,))
            if not rs:
                continue
            cells = [cell, arm, str(len(rs)), fmt(med(nsl(rs))), fmt(med(cyl(rs)), "%.1f"), fmt(med([r["ghz"] for r in rs]), "%.3f"),
                     fmt(med([r["iops"] / r["k"] for r in rs]), "%.0f")]
            if arm == JUDGED and (key + (NATIVE,)) in g:
                n = g[key + (NATIVE,)]
                p = pair(n, rs)
                cells += [fmt(p["gain"], "%+.1f"), fmt(p["dn"], "%+.2f"), fmt(p["dc"], "%+.1f"), fmt(p["th"]),
                          "yes" if p["rn"] else "no", p["rc"], "yes" if p["real"] else "no",
                          ("check_l FAIL (%d dropped)" % drop[key] if key in drop else label(n, rs)) + extra]
            else:
                cells += [""] * 7 + ["check_l FAIL (%d dropped)" % drop[key] if arm == JUDGED and key in drop else ""]
            L.append("| " + " | ".join(cells) + " |")
            if rows_out is not None:
                rows_out.append([os.path.basename(os.path.abspath(key[2])), key[0], arm, key[1]] + cells[2:])
    nat = [kk for kk in sorted({kk[:3] for kk in g}) if kk + ("S0nt",) in g and kk + (NATIVE,) in g]
    if nat:
        L += ["", "Native delivery (S0nd - S0nt; effect rule as above):", "",
              "| cell | delta ns | delta cycles | threshold ns | real_ns | real_cyc | real |", "|" + "---|" * 7]
        for kk in nat:
            p = pair(g[kk + ("S0nt",)], g[kk + (NATIVE,)])
            L.append("| %s | %s | %s | %s | %s | %s | %s |" % (kk[0] + ("" if nd == 1 else " [%s]" % os.path.basename(os.path.abspath(kk[2]))),
                     fmt(p["dn"], "%+.2f"), fmt(p["dc"], "%+.1f"), fmt(p["th"]), "yes" if p["rn"] else "no", p["rc"],
                     "yes" if p["real"] else "no"))
    d1 = [kk for kk in sorted({kk[:3] for kk in g}) if kk + ("TSd0",) in g]
    if d1:
        L += ["", "PF-6 (depth-1 latency: medians of the ledger p50 / p99 us over repeats; delta against %s):" % NATIVE, "",
              "| cell | arm | n | p50 us (spread) | p99 us | delta p50 | delta p99 |", "|" + "---|" * 7]
        for kk in d1:
            n = g.get(kk + (NATIVE,))
            for arm in ("S0nt", NATIVE, "TSd0", JUDGED):
                rs = g.get(kk + (arm,))
                if not rs:
                    continue
                p50, p99 = [r["p50"] for r in rs], [r["p99"] for r in rs]
                dd = ["", ""] if arm == NATIVE or not n else [fmt(med(p50) - med([r["p50"] for r in n]), "%+.3f"),
                                                               fmt(med(p99) - med([r["p99"] for r in n]), "%+.3f")]
                L.append("| %s | %s | %d | %s (%s) | %s | %s | %s |" % (kk[0], arm, len(rs), fmt(med(p50), "%.3f"),
                         fmt(spread(p50), "%.3f"), fmt(med(p99), "%.3f"), *dd))
    if pf5:
        for c in (pf5_cells or [None]):
            L += pf5_md(pf5, c)
    pairs = sorted({c for (c, a, s) in stg if a == JUDGED and (c, NATIVE, s) in stg})
    if pairs:
        M = STAGES + DERIVED
        L += ["", "Stage cycles/IO (median (spread); %s - %s of medians):" % (JUDGED, NATIVE), "",
              "| cell | row | " + " | ".join(M) + " |", "|" + "---|" * (len(M) + 2)]
        for c in pairs:
            for a in ("S0nt", NATIVE, JUDGED):
                if any((c, a, s) in stg for s in M):
                    L.append("| %s | %s | " % (c, a) + " | ".join("%s (%s)" % (fmt(med(stg[(c, a, s)]), "%.1f"), fmt(spread(stg[(c, a, s)]), "%.1f"))
                                                         if (c, a, s) in stg else "n/a" for s in M) + " |")
            L.append("| %s | %s - %s | " % (c, JUDGED, NATIVE) + " | ".join(
                fmt(med(stg[(c, JUDGED, s)]) - med(stg[(c, NATIVE, s)]), "%+.1f")
                if (c, JUDGED, s) in stg and (c, NATIVE, s) in stg else "n/a" for s in M) + " |")
    return "\n".join(L)


def pf5_md(dirs, cell=None):
    """PF-5(k) = (TSd - S0nd cycles/IO at k) / (the same at the first dir), as cl_r2/c6620/pf5.py; one cell per dir.
    cell: only rows whose cell, less a trailing k<n>, equals it (one section per cell of a multi-cell campaign)."""
    L = ["", "PF-5%s (cycles/IO per app core; PF-5 = delta_k / delta_1; paired by run_id; GHz = ledger perf-stat clock of the app cores):" % (" cell " + cell if cell else ""), "",
         "| campaign | cell | k | S0nd cyc/IO (spread) | TSd cyc/IO (spread) | delta cyc | threshold cyc | real | PF-5 (paired range) | "
         "GHz S0nd / TSd (gap %) | delta ns | PF-5 ns | label |", "|" + "---|" * 13]
    d1 = None
    for d in dirs:
        rs = [r for r in load(d) if not r["fail"] and (cell is None or re.sub(r"k\d+$", "", r["cell"]) == cell)]
        n, t = [r for r in rs if r["arm"] == NATIVE], [r for r in rs if r["arm"] == JUDGED]
        if not n or not t:
            L.append("| %s | n/a (no %s / %s pair) |" % (os.path.basename(os.path.abspath(d)), NATIVE, JUDGED) + " |" * 11)
            continue
        p = pair(n, t)
        if d1 is None:
            d1 = p
        nr = {r["run"]: r["cyc"] for r in n}
        paired = [(r["cyc"] - nr[r["run"]]) / d1["dc"] for r in t if r["run"] in nr]
        gn, gt = med([r["ghz"] for r in n]), med([r["ghz"] for r in t])
        L.append("| %s | %s | %d | %s (%s) | %s (%s) | %s | %s | %s | %s (%s) | %s / %s (%s) | %s | %s | %s |" % (
            os.path.basename(os.path.abspath(d)), t[0]["cell"], t[0]["k"], fmt(med(cyl(n)), "%.1f"), fmt(spread(cyl(n)), "%.1f"),
            fmt(med(cyl(t)), "%.1f"), fmt(spread(cyl(t)), "%.1f"), fmt(p["dc"], "%+.1f"), fmt(p["thc"], "%.1f"), p["rc"],
            fmt(p["dc"] / d1["dc"], "%.3f"),
            "%.3f-%.3f" % (min(paired), max(paired)) if paired else "n/a", fmt(gn, "%.3f"), fmt(gt, "%.3f"),
            fmt((gt - gn) / gn * 100, "%+.1f"), fmt(p["dn"], "%+.2f"), fmt(p["dn"] / d1["dn"], "%.3f"), label(n, t)))
    return L


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dirs", nargs="+")
    ap.add_argument("--csv", help="write the main table to this CSV")
    ap.add_argument("--pf5", default="", help="comma list of PF-5 campaign dirs, k = 1 first")
    ap.add_argument("--pf5-cell", default="", help="comma list of cells (trailing k<n> dropped): one PF-5 section per cell")
    a = ap.parse_args()
    out = [] if a.csv else None
    print(table(a.dirs, pf5=[x for x in a.pf5.split(",") if x], rows_out=out,
               pf5_cells=[x for x in a.pf5_cell.split(",") if x]))
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            csv.writer(f).writerows(out)
