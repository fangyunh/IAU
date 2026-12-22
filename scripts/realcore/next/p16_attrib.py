#!/usr/bin/env python3
"""P16 attribution: share of sampled loads per region, with and without the chase (spec 5.5). Classes (correction C8):
l2, l3 from the retired-miss events; lat30 (every latency sample), lat150 (weight at least 150 cycles) from the latency event.
Usage: p16_attrib.py CAMPAIGN_DIR > attr.csv. Regions from the run log's P16_ADDR lines, samples from *.pebs.data.
A point whose log names neither d_ring and r_ring nor sq and cq stops the run: its samples would all read as other."""
import bisect
import csv
import glob
import os
import re
import subprocess
import sys

PERF = os.environ.get("PERFDIAG_PERF", "/usr/lib/linux-tools-5.15.0-198/perf")
ADDR = re.compile(r"P16_ADDR (\w+) base=(0x[0-9a-f]+) bytes=(\d+)")
SAMPLE = re.compile(r"(?:mem_load_retired\.(l[23])_miss|mem-loads)\S*:\s+([0-9a-f]+)\s+(\d+)\s*$")
CLASSES = ("l2", "l3", "lat30", "lat150")
LAT_L3 = 150  # cycles: L3-miss-like, between the est. L3 hit of 80 and DRAM of 300 (C8)


def regions(lines):
    out = []
    for x in lines:
        m = ADDR.search(x)
        if m:
            b = int(m.group(2), 16)
            out.append((b, b + int(m.group(3)), m.group(1)))
    return sorted(set(out))


def count(lines, regs):
    starts = [r[0] for r in regs]
    c = {k: {} for k in CLASSES}
    for x in lines:
        m = SAMPLE.search(x)
        if not m:
            continue
        a = int(m.group(2), 16)
        i = bisect.bisect_right(starts, a) - 1
        name = regs[i][2] if i >= 0 and a < regs[i][1] else "other"
        for k in [m.group(1)] if m.group(1) else ["lat30", "lat150"] if int(m.group(3)) >= LAT_L3 else ["lat30"]:
            c[k][name] = c[k].get(name, 0) + 1
    return c


def shares(d, exclude=None):
    kept = {k: v for k, v in d.items() if k != exclude}
    tot = sum(kept.values())
    return {k: v / tot for k, v in kept.items()} if tot else {}


def main(camp):
    pts = {r["point_id"]: r for r in csv.DictReader(open(os.path.join(camp, "points.csv")))}
    w = csv.writer(sys.stdout)
    w.writerow(["arm", "cell", "event", "region", "samples", "share", "share_no_chase"])
    for l in csv.DictReader(open(os.path.join(camp, "ledger.csv"))):
        if l["status"] != "ok":
            continue
        p = pts[l["point_id"]]
        logs = glob.glob(os.path.join(l["run_dir"], "logs", "run_*_r%s.log" % p["run_id"]))
        data = glob.glob(os.path.join(l["run_dir"], "logs", "perfwin_*_r%s.pebs.data" % p["run_id"]))
        assert len(logs) == 1 and len(data) == 1, (l["point_id"], logs, data)
        regs = regions(open(logs[0], errors="replace"))
        names = {r[2] for r in regs}
        if not ({"d_ring", "r_ring"} <= names or {"sq", "cq"} <= names):
            sys.exit("p16_attrib: %s: %s has no d_ring and r_ring, or sq and cq, P16_ADDR lines" % (l["point_id"], logs[0]))
        out = subprocess.run([PERF, "script", "-i", data[0], "-F", "event,addr,weight"], capture_output=True, text=True, check=True)
        c = count(out.stdout.splitlines(), regs)
        for ev in CLASSES:
            a, b = shares(c[ev]), shares(c[ev], exclude="chase")
            for k in sorted(c[ev]):
                w.writerow([p["arm"], p["cell"], ev, k, c[ev][k], "%.4f" % a[k], "%.4f" % b[k] if k in b else ""])


if __name__ == "__main__":
    main(sys.argv[1])
