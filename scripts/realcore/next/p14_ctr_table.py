"""P14 counter table: per-IO perf-stat counters of a campaign (perfwin files), medians over the repeats of each arm-cell (mechanism only).
per IO = window count / (IOPS x task-clock seconds); same formula that reproduces p14_diag_stalls.md."""
import csv, glob, os, sys

camp = sys.argv[1]
root = os.path.join("results/iau_next/realcore/p14_native", camp)
pts = {r["point_id"]: r for r in csv.DictReader(open(os.path.join(root, "points.csv")))}
led = {r["point_id"]: r for r in csv.DictReader(open(os.path.join(root, "ledger.csv"))) if r["status"] == "ok"}
EV = ["cycles", "instructions", "ld_blocks.store_forward", "mem_load_retired.l2_miss", "mem_load_retired.l3_miss",
      "resource_stalls.sb"]
print("| cell | arm | ns/IO | cycles | instructions | IPC | store-forward blocks/IO | L2-miss loads/IO | "
      "L3-miss loads/IO | store-buffer stall cyc/IO |")
print("|---|---|---|---|---|---|---|---|---|---|")
rows = []
for pid, l in led.items():
    p = pts[pid]
    run = l["run_dir"]
    f = sorted(glob.glob(os.path.join(run, "logs", "perfwin_*_r%s.txt" % p["run_id"])))
    assert len(f) == 1, (pid, f)
    c, tc = {}, None
    for line in open(f[0]):
        x = line.strip().split(";")
        if len(x) < 3 or line.startswith("#"):
            continue
        if x[2] == "task-clock":
            tc = float(x[0]) / 1000.0
        elif x[2] in EV:
            c[x[2]] = float(x[0])
    iops = float(l["iops"])
    io = iops * tc
    v = {e: c[e] / io for e in EV}
    rows.append((p["cell"], p["arm"], 1e9 / iops, v))
import statistics as S
g = {}
for cell, arm, ns, v in rows:
    g.setdefault((cell, arm), []).append((ns, v))
rows = [(c, a, S.median(x[0] for x in rs), {e: S.median(x[1][e] for x in rs) for e in EV}) for (c, a), rs in g.items()]
for cell, arm, ns, v in sorted(rows):
    print("| %s | %s | %.3f | %.3f | %.3f | %.3f | %.3f | %.3f | %.3f | %.3f |" % (
        cell, arm, ns, v["cycles"], v["instructions"], v["instructions"] / v["cycles"], v["ld_blocks.store_forward"],
        v["mem_load_retired.l2_miss"], v["mem_load_retired.l3_miss"], v["resource_stalls.sb"]))
