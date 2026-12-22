"""Tables of the IAU2 tile performance bench (plan Task 21): summarize.py DIR [--rate-basis 150,250].

Reads the PERF line (written by tile_tb --mode perf, rtl/iau/sim/perf.cpp) of every *.log in DIR and in its direct
subdirectories (perf.cpp writes DIR/<kind>/<point>.log; nothing deeper is read, so a sibling run is never merged) and prints,
as Markdown: CP-1 rate per clock and variant with its binding resource and port use, CP-4 slots in flight beside the
Little's-law bound, CP-2 cores served per (clock, demand) beside tile rate / demand and the per-core share (B-147), PF-6
stage cycles with their sum in cycles and ns and the hops outside the tile, and LAT per-IO stage cycles under cp2 pacing
(rtl/iau/perf/lat_table.py turns those into the timing stand-in's header).
Exit 0 with a closing "PERF SUMMARY" line; 1 if a point saw a scoreboard error, did not finish (ok != 1, or a log without a
PERF line) or appears twice (same kind, variant, clock, demand, cores and hold: a second run in DIR); 2 if DIR holds no log.
"""
import argparse
import glob
import os
import sys

MEMS = ("cmd", "ret", "st", "ord", "fl")
SPEC_3F = (18, 20)      # spec 3f cycles inside the IAU per IO
DESIGN_6 = (27, 30)     # design.md section 6 after A-22
KEY = ("kind", "var", "f", "d", "k", "hold_ns")   # the point tag of perf.cpp
WRITES_PER_LINE = 2     # a record line is write A then write B on the mw port (A-11)


def parse(line):
    p = {}
    for kv in line.split()[1:]:
        k, _, v = kv.partition("=")
        try:
            p[k] = float(v)
        except ValueError:
            p[k] = v
    return p


def load(root):
    """(logs, points, logs without a PERF line, duplicate points as 'first second')."""
    logs = sorted(glob.glob(os.path.join(root, "*.log")) + glob.glob(os.path.join(root, "*", "*.log")))
    pts, missing, dup, seen = [], [], [], {}
    for path in logs:
        with open(path, errors="replace") as fh:
            found = [parse(x) for x in fh if x.startswith("PERF kind=")]
        if not found:
            missing.append(path)
        for p in found:
            key = tuple(p.get(k) for k in KEY)
            if key in seen:
                dup.append(f"{seen[key]} {path}")
            else:
                seen[key] = path
                pts.append(p)
    return logs, pts, missing, dup


def vals(rows, key, scale=1.0):
    return ", ".join(f"{v:g}" for v in sorted({p[key] * scale for p in rows}))


def use(p):
    """Utilization of every resource that can bind the rate (1.0 = every cycle of its kind)."""
    u = {f"{m.upper()} {ph}": p.get(f"{m}_{ph[0]}", 0.0) for m in MEMS for ph in ("write", "read")}
    u.update({"fetch tags all out": p["tags_full"], "mr port": p["mr"], "mw port": p["mw"], "dq port": p["dqr"] + p["dqw"],
              "dp port": p["dp"], "db port": p["dbs"] + p["dbc"], "rg port": p["rg"]})
    return u


def binding(p, n=1):
    top = sorted(use(p).items(), key=lambda kv: -kv[1])[:n]
    return ", ".join(f"{k} {v:.3f}" for k, v in top)


def rate_at(pts, f):
    r = [p for p in pts if p["kind"] == "cp1" and p["var"] == "read" and p["f"] == f]
    return r[0]["miops"] if r else None


def halves(p, key, fmt):
    return f"{p[key + '_h1']:{fmt}} / {p[key + '_h2']:{fmt}}" if p.get(key + "_h1") else "-"


def fmt_mm(p, s):
    lo, med, hi = int(p[s + "_min"]), int(p[s + "_med"]), int(p[s + "_max"])
    return f"{lo}" if lo == hi else f"{lo}-{hi} ({med})"


def cp1(pts, out):
    rows = sorted((p for p in pts if p["kind"] == "cp1"), key=lambda p: (p["f"], p["var"]))
    if not rows:
        return
    out.append(f"## CP-1 tile rate ({vals(rows, 'k')} saturated cores, 4 KiB reads, L = {vals(rows, 'lat_ns', 1e-3)} us, line "
               "fetch 100 ns; w50 50 % writes, err1 1 % errors, tmin TICK_CYC_MIN, p4 16 KiB reads, h0 HOLD 0)\n")
    out.append("| f MHz | variant | tick cycles | cycles/IO | MIOPS | clock/2 MIOPS | vs clock/2 | cycles/IO halves | MIOPS halves | "
               "busy | error notices | binding (top 3 use) | sb errors |")
    out.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for p in rows:
        half = p["f"] / 2
        out.append(f"| {p['f']:g} | {p['var']} | {int(p['tick_cyc'])} | {p['cpio']:.3f} | {p['miops']:.1f} | {half:.0f} | "
                   f"{100 * (p['miops'] / half - 1):+.1f} % | {halves(p, 'cpio', '.3f')} | {halves(p, 'miops', '.1f')} | "
                   f"{int(p['busy'])} | {int(p['errs'])} | {binding(p, 3)} | {int(p['sb_errors'])} |")
    out.append("\nPort use (per cycle; memories: share of write / read cycles enabled; tags: mean, max, share of cycles at "
               "FETCH_TILE out):\n")
    out.append("| f | variant | CMD w/r | RET w/r | ST w/r | ORDER w/r | FL w/r | mr | tags | fetch per core min-max | "
               "mw (record lines/IO) | dq rd/wr | RQB mean/max | dp | db SQ/CQ | rg | mean slots |")
    out.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for p in rows:
        m = " | ".join(f"{p[x + '_w']:.3f}/{p[x + '_r']:.3f}" for x in MEMS)
        out.append(f"| {p['f']:g} | {p['var']} | {m} | {p['mr']:.3f} | {p['tags']:.1f}, {int(p['tags_max'])}, "
                   f"{100 * p['tags_full']:.1f} % | {int(p['fetch_min'])}-{int(p['fetch_max'])} | {p['mw']:.3f} "
                   f"({p['mw'] / WRITES_PER_LINE * p['cpio']:.3f}) | {p['dqr']:.3f}/{p['dqw']:.3f} | {p['rqb']:.2f}/{int(p['rqb_max'])} | "
                   f"{p['dp']:.3f} | {p['dbs']:.3f}/{p['dbc']:.3f} | {p['rg']:.4f} | {p['mean_slots']:.0f} |")
    out.append("\nMemory accesses per IO (write cycles / read cycles, B-065):\n")
    out.append("| f | variant | " + " | ".join(x.upper() for x in MEMS) + " |")
    out.append("|---|---|" + "---|" * len(MEMS))
    for p in rows:
        n = max(p["ios"], 1)
        out.append(f"| {p['f']:g} | {p['var']} | " + " | ".join(
            f"{p[x + '_w'] * p['ph_w'] / n:.3f} / {p[x + '_r'] * p['ph_r'] / n:.3f}" for x in MEMS) + " |")
    out.append("")


def pf6_path(pts, f):
    """Cycles of a depth-1 IO beside its SSD latency at clock f (PF-6 stage sum and hops, lowest hold), or None."""
    r = sorted((p for p in pts if p["kind"] == "pf6" and p["f"] == f), key=lambda p: p["hold_ns"])
    if not r:
        return None
    p = r[0]
    return int(p["sum_med"] + p["hop_fetch_med"] + p["hop_sqrd_med"] + p["hop_ssd_med"]) - round(p["lat_ns"] * f / 1000)


def usable(p):
    """Slots the point's k active cores can hold at once: min(SLOTS, pool + k x GUAR) (A-24: the guarantee counts non-POOL
    slots); a log without slots= is from D-034, which capped the slots in use at the pool SLOTS - CORES x GUAR."""
    if "slots" not in p:
        return p["pool"]
    # shortcut: a log without guar= (before it was printed) ran cp4 with k = CORES only, where pool + k x GUAR = SLOTS
    guar = p.get("guar", (p["slots"] - p["pool"]) / p["k"])
    return min(p["slots"], p["pool"] + p["k"] * guar)


def cp4(pts, out):
    rows = sorted((p for p in pts if p["kind"] == "cp4"), key=lambda p: p["f"])
    if not rows:
        return
    out.append(f"## CP-4 slots in flight (cp1 reads at L = {vals(rows, 'lat_ns', 1e-3)} us)\n")
    out.append("| f MHz | L us | cycles/IO | MIOPS | cycles/IO halves | MIOPS halves | CP-1 reads MIOPS | ratio | peak slots | "
               "mean slots | status-0 BUSY | sb errors |")
    out.append("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for p in rows:
        r = rate_at(pts, p["f"])
        rs, ratio = ("-", "-") if not r else (f"{r:.1f}", f"{p['miops'] / r:.3f}")
        out.append(f"| {p['f']:g} | {p['lat_ns'] / 1000:g} | {p['cpio']:.3f} | {p['miops']:.1f} | {halves(p, 'cpio', '.3f')} | "
                   f"{halves(p, 'miops', '.1f')} | {rs} | {ratio} | {int(p['peak_slots'])} | {p['mean_slots']:.0f} | "
                   f"{int(p['busy0'])} | {int(p['sb_errors'])} |")
    out.append("\nLittle's-law bound with every usable slot in use (A-24: min(SLOTS, pool + k x GUAR) for k active cores, the "
               "guarantee counts non-POOL slots; a log without slots= is from D-034: the pool SLOTS - CORES x GUAR): slots / "
               "(L + depth-1 path of PF-6 at the same clock):\n")
    out.append("| f MHz | slots | L + path cycles | bound cycles/IO | bound MIOPS | bound / CP-1 reads | measured / bound |")
    out.append("|---|---|---|---|---|---|---|")
    for p in rows:
        path, r = pf6_path(pts, p["f"]), rate_at(pts, p["f"])
        if path is None:
            out.append(f"| {p['f']:g} | {int(usable(p))} | - (no pf6 point) | - | - | - | - |")
            continue
        lat = round(p["lat_ns"] * p["f"] / 1000)
        bc = (lat + path) / usable(p)
        bm = p["f"] / bc
        out.append(f"| {p['f']:g} | {int(usable(p))} | {lat} + {path} | {bc:.3f} | {bm:.1f} | {'-' if not r else f'{bm / r:.3f}'} | "
                   f"{p['miops'] / bm:.3f} |")
    out.append("")


def served(g):
    """The largest k with every k' = 1..k present and passing."""
    by = {int(p["k"]): p for p in g}
    k = 0
    while k + 1 in by and by[k + 1]["pass"] == 1:
        k += 1
    return k


def cp2(pts, out, basis):
    rows = [p for p in pts if p["kind"] == "cp2"]
    if not rows:
        return
    tdb = ", ".join(f"{t:g}" for t in sorted({round(p.get("tdb_ns", 0)) for p in rows}))
    out.append(f"## CP-2 saturated cores served (k = 1..{int(max(p['k'] for p in rows))}, pass = delivered >= 0.99 k d, no "
               f"status-0 BUSY; doorbell at 64 pending, a full ring or t_db ns in {{{tdb}}})\n")
    out.append("| f MHz | d MIOPS | interval cycles | cores served | k failing | top k delivered/offered | status-0 BUSY | "
               "tile rate / d (CP-1 reads) | " + " | ".join(f"{b:g} / d" for b in basis) + " |")
    out.append("|---|---|---|---|---|---|---|---|" + "---|" * len(basis))
    groups = []
    for f in sorted({p["f"] for p in rows}):
        for d in sorted({p["d"] for p in rows if p["f"] == f}):
            g = sorted((p for p in rows if p["f"] == f and p["d"] == d), key=lambda p: p["k"])
            groups.append((f, d, g))
            failing = ",".join(str(int(p["k"])) for p in g if p["pass"] != 1) or "none"
            top = g[-1]
            r = rate_at(pts, f)
            rd = "-" if r is None else f"{r / d:.1f}"
            out.append(f"| {f:g} | {d:g} | {f / d:.2f} | {served(g)} | {failing} | {top['delivered'] / top['offered']:.3f} "
                       f"(k={int(top['k'])}) | {int(sum(p['busy0'] for p in g))} | {rd} | "
                       + " | ".join(f"{b / d:.1f}" for b in basis) + " |")
    out.append("\nPer-core share of the window IOs (B-147, round robin): at the top k, and the lowest min / mean over k >= 2:\n")
    out.append("| f MHz | d MIOPS | k | per-core IOs min-max | mean | min/mean | max/mean | lowest min/mean (k) |")
    out.append("|---|---|---|---|---|---|---|---|")
    share = lambda p: p["core_min"] * p["k"] / max(p["ios"], 1)
    for f, d, g in groups:
        top = g[-1]
        mean = top["ios"] / top["k"]
        low = min((p for p in g if p["k"] >= 2), key=share, default=top)
        out.append(f"| {f:g} | {d:g} | {int(top['k'])} | {int(top['core_min'])}-{int(top['core_max'])} | {mean:.0f} | "
                   f"{share(top):.3f} | {top['core_max'] / mean:.3f} | {share(low):.3f} (k={int(low['k'])}) |")
    out.append("")


def pf6(pts, out):
    rows = sorted((p for p in pts if p["kind"] == "pf6"), key=lambda p: (p["f"], p["hold_ns"]))
    if not rows:
        return
    out.append("## PF-6 cycles per stage at depth 1 (1 core, doorbell per IO, quiet core)\n")
    out.append("| f MHz | hold ns | IOs | doorbell -> fetch req | line -> SQ doorbell | SQ read -> 1st beat | CQE -> write B | sum cycles | "
               f"sum ns | spec 3f {SPEC_3F[0]}-{SPEC_3F[1]} | design 6 {DESIGN_6[0]}-{DESIGN_6[1]} |")
    out.append("|---|---|---|---|---|---|---|---|---|---|---|")
    for p in rows:
        ns = 1000.0 / p["f"]
        lo, hi = p["sum_min"], p["sum_max"]
        out.append(f"| {p['f']:g} | {p['hold_ns']:g} | {int(p['n'])} | " + " | ".join(fmt_mm(p, s) for s in ("s1", "s2", "s3", "s4"))
                   + f" | {fmt_mm(p, 'sum')} | {lo * ns:.1f}-{hi * ns:.1f} | {lo - SPEC_3F[1]:+.0f}..{hi - SPEC_3F[0]:+.0f} | "
                   f"{'inside' if DESIGN_6[0] <= lo and hi <= DESIGN_6[1] else 'outside'} |")
    out.append("\nHops outside the tile (bench models, assumptions; cycles): line fetch, SQ doorbell -> SQ read, first beat -> CQE\n")
    out.append("| f MHz | hold ns | fetch | SQ read | SSD latency |")
    out.append("|---|---|---|---|---|")
    for p in rows:
        out.append(f"| {p['f']:g} | {p['hold_ns']:g} | {fmt_mm(p, 'hop_fetch')} | {fmt_mm(p, 'hop_sqrd')} | {fmt_mm(p, 'hop_ssd')} |")
    out.append("")


def lat(pts, out):
    rows = sorted((p for p in pts if p["kind"] == "lat"), key=lambda p: (p["f"], p["hold_ns"], p["k"], p["d"]))
    if not rows:
        return
    st = ("s1", "s2", "s3", "s4")
    out.append("## LAT stage cycles under load (cp2 pacing, doorbell at 64; d = 0: depth 1 as pf6; every IO whose record write B "
               "falls in the window; cap: delivered < 0.99 k d)\n")
    out.append("| f MHz | hold ns | k | d MIOPS | offered | delivered | cap | IOs | doorbell -> fetch req | line -> SQ doorbell | "
               "SQ read -> beat | CQE -> write B | unmatched | sb errors |")
    out.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for p in rows:
        load = p["d"] > 0
        cap = "-" if not load else "capped" if p["delivered"] < 0.99 * p["offered"] else "served"
        dv = f"{p['offered']:.1f} | {p['delivered']:.1f}" if load else "- | -"
        out.append(f"| {p['f']:g} | {p['hold_ns']:g} | {int(p['k'])} | {p['d']:g} | {dv} | {cap} | {int(p['s1_n'])} | "
                   + " | ".join("/".join(str(int(p[f"{s}_{m}"])) for m in ("p1", "p50", "p99", "max")) for s in st)
                   + f" | {int(p['lat_bad'])} | {int(p['sb_errors'])} |")
    out.append("")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--rate-basis", default="150,250", help="tile rates (MIOPS) for the plan section 4 cores-per-tile columns")
    a = ap.parse_args()
    logs, pts, missing, dup = load(a.dir)
    if not logs:
        print(f"PERF SUMMARY no PERF line under {a.dir}")
        return 2
    out = []
    cp1(pts, out)
    cp4(pts, out)
    cp2(pts, out, [float(x) for x in a.rate_basis.split(",")])
    pf6(pts, out)
    lat(pts, out)
    out += [f"PERF MISSING {m}: no PERF line" for m in missing] + [f"PERF DUPLICATE {x}" for x in dup]
    errs = int(sum(p.get("sb_errors", 0) for p in pts))
    bad = sum(1 for p in pts if p.get("ok") != 1) + len(missing)
    print("\n".join(out))
    print(f"PERF SUMMARY points={len(pts)} sb_errors={errs} unfinished={bad} duplicates={len(dup)}")
    return 1 if errs or bad or dup else 0


if __name__ == "__main__":
    sys.exit(main())
