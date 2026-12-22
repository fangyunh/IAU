#!/usr/bin/env python3
"""Real-drive summary (CL4): median [range] per point group of drive_point.sh and dbbench folders, IIO IOMMU counters per
IO (perf stat -a files iommu_<tag>.txt), and test-vs-base deltas with the CL rule (real iff |delta| > 2 x the larger range).
Usage: drive_sum.py DIR [DIR ...] [--vs BASE_DIR] [--iommu-window 18]
A group is a point tag without its _r<repeat> suffix (S1d1_r3 -> S1d1); dbbench groups are dbbench_sq / dbbench_cq."""
import argparse
import glob
import os
import re
import statistics

NUM = re.compile(r"-?[0-9]+(\.[0-9]+)?([eE][-+]?[0-9]+)?$")
FIRST = ["iops", "ns_per_io", "p50_us", "p99_us", "db_per_cpl", "idle_poll_frac", "cycles_per_io", "ipc",
         "a_b2b_ns", "b_exposed_ns", "c_sfence_ns", "work_ns", "work_drift_ns"]
VS = ["iops", "p50_us", "p99_us", "cycles_per_io"]


def kvs(line):
    return dict(re.findall(r"(\w+)=([^\s\"]+)", line))


def groups(d, win):
    by = {}
    for f in sorted(glob.glob(os.path.join(d, "point_*.txt"))):
        for line in open(f):
            if not line.startswith("DRIVE_POINT"):
                continue
            kv = kvs(line)
            r = {k: float(v) for k, v in kv.items() if k != "tag" and NUM.match(v)}
            io = os.path.join(d, "iommu_%s.txt" % kv["tag"])
            if os.path.exists(io) and r.get("iops"):
                for x in (l.strip().split(";") for l in open(io)):
                    if len(x) > 2 and x[0] and x[0][0].isdigit():
                        r[x[2].split(":")[0].replace(".", "_") + "_per_io"] = float(x[0]) / (r["iops"] * win)
            by.setdefault(re.sub(r"_r\d+$", "", kv["tag"]), []).append(r)
    for f in sorted(glob.glob(os.path.join(d, "run_r*.log"))):
        for line in open(f):
            if line.startswith("DBBENCH db="):
                kv = kvs(line)
                by.setdefault("dbbench_" + kv["db"], []).append({k: float(v) for k, v in kv.items() if k != "db" and NUM.match(v)})
    return by


def stat(rows, k):
    v = [r[k] for r in rows if k in r]
    return (statistics.median(v), max(v) - min(v), len(v)) if v else None


def delta(base, test):
    db, dt = statistics.median(base), statistics.median(test)
    thr = 2 * max(max(base) - min(base), max(test) - min(test))
    return {"delta": dt - db, "pct": 100.0 * (dt - db) / db if db else float("nan"), "thr": thr, "real": abs(dt - db) > thr}


def fmt(x):
    return "%.0f" % x if abs(x) >= 1000 else "%.3f" % x


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dirs", nargs="+")
    ap.add_argument("--vs")
    ap.add_argument("--iommu-window", type=float, default=18.0)
    a = ap.parse_args()
    base = groups(a.vs, a.iommu_window) if a.vs else {}
    for d in a.dirs:
        by = groups(d, a.iommu_window)
        if not by:
            continue
        keys = sorted({k for rs in by.values() for r in rs for k in r}, key=lambda k: (k not in FIRST, FIRST.index(k) if k in FIRST else 0, k))
        print("## %s\n" % os.path.basename(d.rstrip("/")))
        print("| group | n | " + " | ".join(keys) + " |")
        print("|---|---|" + "---|" * len(keys))
        for g, rs in sorted(by.items()):
            cells = []
            for k in keys:
                s = stat(rs, k)
                cells.append("%s [%s]" % (fmt(s[0]), fmt(s[1])) if s else "-")
            print("| %s | %d | %s |" % (g, len(rs), " | ".join(cells)))
        if a.vs and os.path.abspath(d) != os.path.abspath(a.vs):
            print("\n%s vs %s (CL rule: real iff |delta| > 2 x the larger range)\n" % (os.path.basename(d.rstrip("/")), os.path.basename(a.vs.rstrip("/"))))
            print("| group | metric | base | test | delta | delta % | threshold | real |")
            print("|---|---|---|---|---|---|---|---|")
            for g in sorted(set(by) & set(base)):
                for k in VS:
                    b, t = [r[k] for r in base[g] if k in r], [r[k] for r in by[g] if k in r]
                    if b and t:
                        e = delta(b, t)
                        print("| %s | %s | %s | %s | %+.3f | %+.2f | %.3f | %s |" % (g, k, fmt(statistics.median(b)), fmt(statistics.median(t)),
                                                                              e["delta"], e["pct"], e["thr"], "yes" if e["real"] else "no"))
        print()


if __name__ == "__main__":
    main()
