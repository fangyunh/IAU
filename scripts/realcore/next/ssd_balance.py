#!/usr/bin/env python3
"""Per-SSD IOPS balance of perf runs. Usage: ssd_balance.py DIR... [--csv OUT]
DIR = campaign tag dir(s) (results/realcore/<tag>_<arm>_<cell>) or any dir holding logs/run_*_r<N>.log.
Prints campaign, arm, cell, repeat, n_ssd, min, max, min/max; flags min/max < 0.9."""
import re, sys, glob, os, csv
LINE = re.compile(r'NSID \d+ from core\s+\d+:\s+([0-9.]+)')
TAG = re.compile(r'^(.*?)_((?:S0|TS)[^_]*)_(.*)$')

def rows(d):
    d = d.rstrip('/')
    name = os.path.basename(d)
    m = TAG.match(name)
    camp, arm, cell = m.groups() if m else (name, '?', '?')
    for log in sorted(glob.glob(d + '/**/run_*_r*.log', recursive=True)):
        v = [float(x) for x in LINE.findall(open(log, errors='replace').read())]
        if not v:
            continue
        rep = re.search(r'_r(\d+)\.log$', log).group(1)
        lo, hi = min(v), max(v)
        yield [camp, arm, cell, rep, len(v), lo, hi, round(lo / hi, 3) if hi else 0.0]

def main(a):
    out = None
    if '--csv' in a:
        i = a.index('--csv'); out = a[i + 1]; a = a[:i] + a[i + 2:]
    allr = [r for d in a for r in rows(d)]
    for r in allr:
        print(*r, 'UNBALANCED' if r[7] < 0.9 else '')
    if out:
        with open(out, 'w', newline='') as f:
            w = csv.writer(f); w.writerow('campaign arm cell repeat n_ssd min max ratio'.split()); w.writerows(allr)
    return allr

if __name__ == '__main__':
    main(sys.argv[1:])
