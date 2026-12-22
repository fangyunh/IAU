#!/usr/bin/env python3
"""CPU layouts and cells/arms for the IAU2 multi-core run on a CloudLab node (IAU2 plan Task 25).

  cl_layout.py layout --topo T [--ks 1,4,8] [--kcap 14]
  cl_layout.py emit   --topo T --cells CELLS.csv --arms ARMS.csv --outdir D [--ks 1,4,8] [--kcap 14] [--name N] [--dpa 4]

T is the output of `lscpu -p=CPU,CORE,SOCKET,NODE` (comment lines start with '#'; only the first three columns are read).
One IAU2 instance per app core (D-044): 1 app thread + 2 engine threads (S, F) + 4 drive threads, 7 threads on 7 distinct
CPUs. Apps and engines (3 per instance, instance after instance) are filled first on physical cores, socket 0 first, then
socket 1, then the HT siblings (socket 0, then 1); the drive threads take the CPUs after them, so the drives are the ones that
spill to socket 1 and to HT siblings. The OS core (the core of the lowest CPU, normally CPU 0, with its sibling) is never used: tools,
rsync and IRQs go there. A layout is CLEAN when it uses one socket and no HT sibling; otherwise it is a BRACKET
(placement label cross-socket, ht-sibling or cross-socket-ht-sibling). Engine lists are S0,F0,S1,F1,... (instance i takes
CPUs 2i and 2i+1 of IAU_ENGINE_CPUS, the target's rule). Which app core registers as which instance is the host's order
of first connect, so the pairing of an app core with "its" engines is not controlled (a limit).
`emit` writes D/layout.txt, D/layout.csv and for every feasible k D/<name>cells_k<k>.csv and D/<name>arms_k<k>.csv
(cells: controllers scale with k, a cell that needs more than 64 drives (the window) is skipped; arms: mode 7 arms get
SPDK_IAU2_INSTANCES = IAU2_INSTANCES = k and the id suffix i<k> for k > 1; stand-in arms (IAU2_TS=1) keep the suffix
but get no instances knob: one tile, 2k engine CPUs; --dpa N sets the drive threads per app core). Feed those to gen_inv_points.py.
"""
import argparse
import csv
import os
import sys

APC, EPA, DPA = 1, 2, 4      # app, engine, drive threads per app core (the plan's 7 threads per instance)
MAX_DRIVES = 64              # an endpoint's drives (window 128 queues / 2 per drive, vfio_user.c IAU2_DRIVES)
LCORE_MAX = 128              # CONFIG_MAX_LCORES of the built SPDK (spdk/CONFIG:235): CPU ids >= 128 cannot be reactors
ENGINE_K_MAX = 8             # IAU_ENGINE_MAX 16 / 2 engine threads (vfio_user.c:1296) until the target is patched


def parse_topo(text):
    rows = []
    for ln in text.splitlines():
        ln = ln.strip()
        if not ln or ln.startswith("#"):
            continue
        f = ln.split(",")
        rows.append((int(f[0]), int(f[1]), int(f[2])))
    if not rows:
        raise SystemExit("empty topology")
    return rows


def cores_of(rows):
    """{socket: [[cpu, sibling, ...] per physical core, ordered by lowest cpu]}, cpus ascending inside a core."""
    by = {}
    for cpu, core, sock in rows:
        by.setdefault((sock, core), []).append(cpu)
    out = {}
    for (sock, _), cpus in sorted(by.items(), key=lambda kv: min(kv[1])):
        out.setdefault(sock, []).append(sorted(cpus))
    return out


def pool(rows):
    """CPUs in allocation order: [(cpu, socket, thread_index)], OS core excluded; plus the OS core's CPUs."""
    socks = cores_of(rows)
    first = min(c for c, _, _ in rows)
    os_cpus = next(c for ss in socks.values() for c in ss if first in c)
    order = sorted(socks)
    out = []
    for t in range(max(len(c) for ss in socks.values() for c in ss)):
        for s in order:
            for c in socks[s]:
                if c is os_cpus or len(c) <= t:
                    continue
                out.append((c[t], s, t))
    return out, os_cpus


def layout(rows, k, dpa=DPA, app_excl=False):
    """Layout of k instances or None when the node has too few CPUs.
    app_excl: no other thread on an app core's physical core (its HT siblings stay idle); engines and drives may share
    cores with each other (placement ht-support); None if that cannot be met."""
    cpus, os_cpus = pool(rows)
    need = k * (APC + EPA + dpa)
    if need > len(cpus):
        return None
    head, rest = cpus[:3 * k], cpus[3 * k:]   # apps and engines first (instance after instance), the drive threads take what is left
    app = [head[i * 3][0] for i in range(k)]
    eng = [x[0] for i in range(k) for x in head[i * 3 + 1:i * 3 + 3]]
    if app_excl:   # an app core's HT siblings stay idle: only the app CPUs are measured; support threads may share cores
        core = {c: cs for ss in cores_of(rows).values() for cs in ss for c in cs}
        mine = {c for a in app for c in core[a]}
        rest = [x for x in rest if x[0] not in mine]
        if len(rest) < dpa * k:
            return None
    sel = head + rest[:dpa * k]
    drv = [x[0] for x in rest[:dpa * k]]
    if app_excl and any(c != a and c in set(app + eng + drv) for a in app for c in core[a]):
        return None
    ht = any(t > 0 for _, _, t in sel)
    cross = len({s for _, s, _ in sel}) > 1
    place = "same-socket" if not (ht or cross) else "-".join(
        p for p, on in (("cross-socket", cross), ("ht-support" if app_excl else "ht-sibling", ht)) if on)
    allc = app + eng + drv
    notes = []
    if max(allc) >= LCORE_MAX:
        notes.append("cpu id >= %d: needs CONFIG_MAX_LCORES > %d (blocker B3)" % (LCORE_MAX, LCORE_MAX))
    if k > ENGINE_K_MAX:
        notes.append("k > %d: needs IAU_ENGINE_MAX 32 (blocker B1)" % ENGINE_K_MAX)
    return dict(k=k, app=app, engines=eng, drives=drv, bracket=place != "same-socket", placement=place,
                max_cpu=max(allc), notes=notes, os_cpus=os_cpus)


def split_layout(rows, k, dpa, npg=2):
    """Per-arm layout (fx plan, Task A6): the app CPUs of layout(..., app_excl=True), their HT siblings idle; a stand-in
    arm (mode 7) gets its 2k engines plus npg poll-group CPUs (its drive threads are idle: the stand-in models the SSD
    in its S/F threads); a native arm gets dpa * k drive CPUs on the non-app CPUs in pool order (the engine slots, the
    other physical cores, then their HT siblings). Placement per arm: ht-support when it uses an HT sibling, else
    same-socket. None if it does not fit."""
    lay = layout(rows, k, 0, app_excl=True)
    if lay is None:
        return None
    cpus = pool(rows)[0]
    core = {c: cs for ss in cores_of(rows).values() for cs in ss for c in cs}
    mine = {c for a in lay["app"] for c in core[a]}
    free = [c for c, _, _ in cpus if c not in mine]
    pg = [c for c in free if c not in lay["engines"]][:npg]
    drv = free[:dpa * k]
    if len(pg) < npg or len(drv) < dpa * k:
        return None
    phys = {c for c, _, t in cpus if t == 0}
    # shortcut: no cross-socket label (the c6620 has one socket); add it before using split on a 2-socket node
    place = lambda cs: "ht-support" if set(cs) - phys else "same-socket"
    return dict(k=k, app=lay["app"], engines=lay["engines"], ts_dev=pg, native_dev=drv,
                ts_place=place(lay["engines"] + pg), native_place=place(drv))


def split_points(rows, path, dpa, npg):
    """Rewrite a points CSV in place with split_layout: mode 7 rows get the engines and npg poll-group CPUs, every other
    row the native drive CPUs and no engine CPUs; k = the row's app CPU count, whose list must equal split_layout's."""
    fields, pts = read_csv(path)
    for p in pts:
        k = len(p["app_cpus"].split("+"))
        s = split_layout(rows, k, dpa, npg)
        if s is None or p["app_cpus"] != lst(sorted(s["app"])):
            raise SystemExit("split: point %s (k=%d) does not fit or its app CPUs %s are not %s"
                             % (p["point_id"], k, p["app_cpus"], s and lst(sorted(s["app"]))))
        ts = p["mode"] == "7"
        p.update(dev_cpus=lst(s["ts_dev"] if ts else s["native_dev"]), engine_cpus=lst(s["engines"]) if ts else "",
                 placement=s["ts_place"] if ts else s["native_place"])
    write_csv(path, fields, pts)
    print("SPLIT %s points=%d dpa=%d npg=%d" % (path, len(pts), dpa, npg))
    return 0


def max_k(rows, kcap, dpa=DPA, app_excl=False):
    """Largest feasible k per level: clean (one socket, physical cores), no HT (both sockets), any (HT too)."""
    best = {"clean": 0, "cross-socket": 0, "any": 0}
    for k in range(1, kcap + 1):
        lay = layout(rows, k, dpa, app_excl)
        if lay is None:
            break
        best["any"] = k
        if "ht-sibling" not in lay["placement"]:
            best["cross-socket"] = k
        if not lay["bracket"]:
            best["clean"] = k
    return best


def pick_ks(rows, ks, kcap, dpa=DPA, app_excl=False):
    top = max_k(rows, kcap, dpa, app_excl)["any"]
    out = [k for k in ks if k <= top]
    if top and top not in out:
        out.append(top)
    return sorted(set(out))


def lst(c):
    return "+".join(str(x) for x in c)


def write_csv(path, fields, rows):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def cell_rows(template, lay):
    k, out, skipped = lay["k"], [], []
    for r in template:
        n = int(r["controllers"]) * k
        if n > MAX_DRIVES:
            skipped.append(r["cell_id"])
            continue
        r = dict(r)
        cid = r["cell_id"]
        base = cid[:-2] if cid.endswith("k1") else cid
        r["cell_id"] = base + ("k%d" % k if k > 1 or cid.endswith("k1") else "")
        r.update(app_cpus=lst(sorted(lay["app"])), dev_cpus=lst(lay["drives"]), engine_cpus=lst(lay["engines"]),
                 controllers=n, placement=lay["placement"])
        out.append(r)
    return out, skipped


def arm_rows(template, k):  # stand-in arms (IAU2_TS=1): 2k engine CPUs come from the layout, no instances knob, id suffix kept
    out = []
    for r in template:
        r = dict(r)
        if r["mode"] == "7" and k > 1:
            r["arm_id"] += "i%d" % k
            if "IAU2_TS=1" not in r["env"].split(";"):
                r["env"] += ";SPDK_IAU2_INSTANCES=%d;IAU2_INSTANCES=%d" % (k, k)
        out.append(r)
    return out


def read_csv(path):
    with open(path, newline="") as f:
        rd = csv.DictReader(f)
        return rd.fieldnames, list(rd)


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=("layout", "emit", "split"))
    ap.add_argument("--topo", required=True)
    ap.add_argument("--ks", default="1,4,8")
    ap.add_argument("--kcap", type=int, default=14)
    ap.add_argument("--cells")
    ap.add_argument("--arms")
    ap.add_argument("--outdir")
    ap.add_argument("--name", default="")
    ap.add_argument("--dpa", type=int, default=DPA, help="drive threads per app core (default 4)")
    ap.add_argument("--app-excl", action="store_true", help="keep every app core's HT siblings idle (support threads may share cores)")
    ap.add_argument("--points", help="split: points CSV rewritten in place with per-arm CPU lists")
    ap.add_argument("--npg", type=int, default=2, help="split: poll-group CPUs of a stand-in (mode 7) arm")
    a = ap.parse_args(argv)
    with open(a.topo) as f:
        rows = parse_topo(f.read())
    if a.cmd == "split":
        if not a.points:
            raise SystemExit("split needs --points")
        return split_points(rows, a.points, a.dpa, a.npg)
    ks = pick_ks(rows, [int(x) for x in a.ks.split(",")], a.kcap, a.dpa, a.app_excl)
    mk = max_k(rows, a.kcap, a.dpa, a.app_excl)
    head = ["os core (tools, IRQs) %s" % lst(pool(rows)[1]),
            "max k (cap %d): clean (one socket, physical cores) %d, cross-socket %d, with HT siblings %d"
            % (a.kcap, mk["clean"], mk["cross-socket"], mk["any"])]
    lines = list(head)
    csv_rows = []
    for k in ks:
        lay = layout(rows, k, a.dpa, a.app_excl)
        if lay is None:
            raise SystemExit("k=%d does not fit this node (dpa %d, app-excl %s)" % (k, a.dpa, a.app_excl))
        lines.append("k=%d %s app=%s engines=%s drives=%s%s" % (
            k, lay["placement"], lst(sorted(lay["app"])), lst(lay["engines"]), lst(lay["drives"]),
            "".join("  NOTE: " + n for n in lay["notes"])))
        csv_rows.append(dict(k=k, placement=lay["placement"], app=lst(sorted(lay["app"])), engines=lst(lay["engines"]),
                             drives=lst(lay["drives"]), max_cpu=lay["max_cpu"], notes=" | ".join(lay["notes"])))
    print("\n".join(lines))
    if a.cmd == "layout":
        return 0
    if not (a.cells and a.arms and a.outdir):
        raise SystemExit("emit needs --cells, --arms and --outdir")
    os.makedirs(a.outdir, exist_ok=True)
    cf, ct = read_csv(a.cells)
    af, at = read_csv(a.arms)
    with open(os.path.join(a.outdir, "layout.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")
    write_csv(os.path.join(a.outdir, "layout.csv"), list(csv_rows[0]), csv_rows)
    for k in ks:
        lay = layout(rows, k, a.dpa, a.app_excl)
        cr, skipped = cell_rows(ct, lay)
        if skipped:
            print("k=%d: skipped (more than %d drives): %s" % (k, MAX_DRIVES, " ".join(skipped)))
        if cr:
            write_csv(os.path.join(a.outdir, "%scells_k%d.csv" % (a.name, k)), cf, cr)
            write_csv(os.path.join(a.outdir, "%sarms_k%d.csv" % (a.name, k)), af, arm_rows(at, k))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
