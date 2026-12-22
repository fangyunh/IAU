#!/usr/bin/env python3
"""Check the fetched ASAP7 libraries: SRAM area rule, bank table, corners, SS/TT derate.
Usage: python3 -I lib_check.py <asap7_dir> --out <dir>   (reads data only, runs yosys/sta on it)"""
import argparse, csv, glob, os, re, subprocess, sys

class G:
    def __init__(s, name, args):
        s.name, s.args, s.attrs, s.kids = name, args, {}, []

def parse_lib(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S).replace("\\\n", " ")
    root = G("root", ""); st = [root]
    for tok in re.finditer(r"[^{};]+|[{};]", text):
        t = tok.group().strip()
        if not t: continue
        if t == "{":
            g = st[-1].kids[-1]; st.append(g)   # header was queued as a kid by the statement below
        elif t == "}":
            st.pop()
        elif t == ";":
            pass
        else:
            m = re.match(r"([\w.]+)\s*\((.*)\)$", t, re.S)
            if m: g = G(m.group(1), m.group(2).strip()); st[-1].kids.append(g); g.attrs["_raw"] = m.group(2)
            else:
                k, _, v = t.partition(":"); st[-1].attrs[k.strip()] = v.strip().strip('"')
    return root

def find(g, name):
    out = []
    for k in g.kids:
        if k.name == name: out.append(k)
        out += find(k, name)
    return out

def table(g):
    rows = re.findall(r'"([^"]*)"', g.attrs.get("_raw", "")) or [g.attrs.get("_raw", "")]
    vg = [k for k in g.kids if k.name == "values"]
    rows = re.findall(r'"([^"]*)"', vg[0].attrs["_raw"]) if vg else rows
    return [[float(x) for x in r.split(",")] for r in rows]

def lef_size(path):
    m = re.search(r"SIZE\s+([\d.]+)\s+BY\s+([\d.]+)", open(path).read())
    return float(m.group(1)), float(m.group(2))

def area_ok(lib_area, w, h):
    return abs(w * h - lib_area) <= 1e-3 * lib_area

def mid(t):  # timing columns use the middle table point (fixed slew and load); minimum_period is the table max
    return t[len(t) // 2][len(t[0]) // 2]

def pin_named(cell, name):
    return [p for p in find(cell, "pin") if p.args == name]

def bank_row(name, lib, lefpath):
    cell = find(lib, "cell")[0]
    d, w = re.match(r"srambank_(\d+)x4x(\d+)_", name).groups()
    area = float(cell.attrs["area"]); lw, lh = lef_size(lefpath)
    if not area_ok(area, lw, lh): raise ValueError(f"{name}: lib area {area} != LEF {lw}x{lh}={lw*lh:.5f}")
    do = [p for p in find(cell, "bus") if p.args == "dataout"][0]  # timing sits on the bus
    c2q = max(mid(table(t)) for tm in find(do, "timing") for t in tm.kids if t.name in ("cell_rise", "cell_fall"))
    addr = [p for p in find(cell, "bus") if p.args == "ADDRESS"][0]
    # ADDRESS setup/hold: max over the bus arcs (rise and fall) at the middle table index
    def con(tt):
        v = [mid(table(t)) for tm in find(addr, "timing") if tm.attrs.get("timing_type") == tt
             for t in tm.kids if t.name in ("rise_constraint", "fall_constraint")]
        return max(v) if v else float("nan")
    minper = max([max(max(r) for r in table(t)) for tm in find(cell, "timing")
                  if tm.attrs.get("timing_type") == "minimum_period" for t in tm.kids if t.name.endswith("constraint")] or [0])
    pp = sorted({re.sub(r"\[\d+\]", "", p.args) for p in find(cell, "pin") + find(cell, "bus") if find(p, "internal_power")})
    return dict(name=name, words=int(d) * 4, bits=int(w), area_um2=area, um2_per_bit=area / (int(d) * 4 * int(w)),
                clk_to_dataout_ns=c2q, addr_setup_ns=con("setup_rising"), addr_hold_ns=con("hold_rising"),
                leakage_nw=float(cell.attrs.get("cell_leakage_power", 0)), minimum_period_ns=minper,
                power_pins="+".join(pp))

def c2q(path):
    cell = [c for c in find(parse_lib(open(path).read()), "cell") if c.args == "DFFHQNx1_ASAP7_75t_R"][0]
    qn = pin_named(cell, "QN")[0]
    v = [mid(table(t)) for tm in find(qn, "timing") if tm.attrs.get("timing_type") == "rising_edge"
         for t in tm.kids if t.name in ("cell_rise", "cell_fall")]
    return sum(v) / len(v)

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("dir"); ap.add_argument("--out", required=True)
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
    sta = os.environ.get("STA", "/home/fangy6/tools/OpenSTA/build/sta")
    rows = []
    for lib in sorted(glob.glob(f"{a.dir}/sram/lib/*.lib")):
        n = os.path.basename(lib)[:-4]
        rows.append(bank_row(n, parse_lib(open(lib).read()), f"{a.dir}/sram/lef/{n}.lef"))
    with open(f"{a.out}/bank_table.csv", "w", newline="") as f:
        w = csv.DictWriter(f, rows[0].keys()); w.writeheader(); w.writerows(rows)
    cr = []
    for k in ("tt", "ss", "ff"):
        lib = glob.glob(f"{a.dir}/{k}/*SEQ*.lib")[0]; g = parse_lib(open(lib).read())
        oc = find(g, "operating_conditions")[0]
        cr.append(dict(corner=k, cond=oc.args, process=oc.attrs["process"], temp_c=oc.attrs["temperature"],
                       volt=oc.attrs["voltage"], dffhqnx1_c2q_ps=c2q(lib)))
    with open(f"{a.out}/corners.csv", "w", newline="") as f:
        w = csv.DictWriter(f, cr[0].keys()); w.writeheader(); w.writerows(cr)
    derate = cr[1]["dffhqnx1_c2q_ps"] / cr[0]["dffhqnx1_c2q_ps"]
    libs = sorted(glob.glob(f"{a.dir}/[tsf][tsf]/*.lib")) + sorted(glob.glob(f"{a.dir}/sram/lib/*.lib"))
    tcl = f"{a.out}/read_all.tcl"
    open(tcl, "w").write("".join(f"read_liberty {l}\n" for l in libs) + "exit\n")
    r = subprocess.run([sta, "-no_init", "-no_splash", "-exit", tcl], capture_output=True, text=True)
    if r.returncode or re.search(r"\bError\b", r.stdout + r.stderr): sys.exit("STA read_liberty failed:\n" + (r.stdout + r.stderr)[-2000:])
    patched = []  # 128-deep banks declare bit_width 8 for a 9-bit ADDRESS; yosys rejects that
    ys = f"{a.out}/read_all.ys"
    for l in libs:
        r = subprocess.run(["yosys", "-q", "-p", f"read_liberty -lib {l}"], capture_output=True, text=True)
        if r.returncode == 0: continue
        if "Incompatible array type" not in r.stdout + r.stderr: sys.exit(f"yosys read_liberty failed on {l}:\n" + (r.stdout + r.stderr)[-1500:])
        txt = re.sub(r"bit_width : \d+;(\s*bit_from\s*:\s*(\d+);\s*bit_to\s*:\s*(\d+);)",
                     lambda m: f"bit_width : {int(m.group(2)) - int(m.group(3)) + 1};" + m.group(1), open(l).read())
        os.makedirs(f"{a.dir}/sram/lib_yosys", exist_ok=True)
        q = f"{a.dir}/sram/lib_yosys/{os.path.basename(l)}"; open(q, "w").write(txt)
        r = subprocess.run(["yosys", "-q", "-p", f"read_liberty -lib {q}"], capture_output=True, text=True)
        if r.returncode: sys.exit(f"patched {q} still fails:\n" + (r.stdout + r.stderr)[-1500:])
        patched.append(os.path.basename(l))
    open(f"{a.out}/yosys_patched_libs.txt", "w").write("\n".join(patched) + "\n")
    print(f"LIBCHECK PASS banks={len(rows)} derate_ss={derate:.4f} yosys_patched={len(patched)}")

if __name__ == "__main__":
    main()
