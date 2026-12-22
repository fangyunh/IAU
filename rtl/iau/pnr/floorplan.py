"""floorplan.py --netlist <pnr_in.v> --lef-dir <legal> --area <syn area.rpt> --util 0.60 --growth 0.15 --halo 2 --out <work>
  [--channel <um>]

Deterministic macro grid (plan 2026-12-02 sections 5.4, 6, Task 4): bank instances grouped by the scope before
`.g_banked` (u_st.u_cmd, u_st.u_ret, u_st.u_st, u_st.u_ord, u_sl.u_fl, u_ct.u_cn; any other scope is its own group),
stacked in columns of their group (column height <= H), half the columns in a left band, half in a right band, the
logic band in the middle sized std_area x (1 + growth) / util / H (at least the IO pins' width). H is the core height
of the squarest core within 10 % of the least core area (the least alone is a flat strip of one-bank columns). x snaps to 0.432 um, y to 1.08 um (die origin); 10 um core-to-die margin for pins.
--channel (fix-round lever, Task 6; default 0 = none): a std-cell channel of that width (snapped up to 0.432 um) on the
outer side of every 2nd column counted from the band, so each column touches the band or a channel (repeaters and clock
leaf buffers next to every bank).
Writes <out>/{fp.mk,mpl.tcl,io.tcl}; prints FP <tag> core_um=<w>x<h> core_mm2= die_mm2= cols= macros= logic_band_um=."""
import argparse
import math
import os
import re
import sys

SX, SY = 0.432, 1.08            # LCM(site 0.054, M5 pitch 0.048); 4 rows = the banks' M4 PG rail pitch
MARGIN = 10.0                   # core to die, room for the IO pins
PIN_PITCH = 0.144               # 3 M5 tracks per IO pin on the top/bottom edges
CLK_SLOT = 2.0                  # half width of the clk/rst_n slot at the top centre
AREA_TOL = 1.10                 # core height: the squarest core whose area is within 10 % of the least
ORDER = ['u_st.u_cmd', 'u_st.u_ret', 'u_st.u_st', 'u_st.u_ord', 'u_sl.u_fl', 'u_ct.u_cn']
MEM_FACE = ('mr_', 'mrr_', 'mw_')   # bottom edge; every other port on the top edge


def up(v, g):
    return math.ceil(v / g - 1e-9) * g


def natkey(s):
    return [int(t) if t.isdigit() else t for t in re.split(r'(\d+)', s)]


def group_of(name):
    m = re.match(r'(.*?)\.?g_banked\.', name)
    if m:
        return m.group(1) or 'top'
    return name.rsplit('.', 1)[0] if '.' in name else 'top'


def odb_name(vname):
    """Verilog escaped identifier -> the name OpenROAD's flat link gives the instance (brackets escaped)."""
    return re.sub(r'([\[\]])', r'\\\1', vname.lstrip('\\'))


def read_netlist(path):
    ports, banks, top = [], [], None
    rx_port = re.compile(r'^\s*(input|output)\s+(?:\[(\d+):(\d+)\]\s+)?(\S+?)\s*;')
    rx_bank = re.compile(r'^\s*(srambank_\S+)\s+(\S+)\s*\(')
    with open(path) as f:
        for line in f:
            if line.startswith('module '):
                if top is not None:
                    sys.exit('FP FAIL: more than one module (flat netlist expected)')
                top = line.split()[1].split('(')[0]
            m = rx_port.match(line)
            if m:
                k, msb, lsb, n = m.groups()
                if msb is None:
                    ports.append((k, n, [n]))
                else:
                    lo, hi = sorted((int(msb), int(lsb)))
                    ports.append((k, n, ['%s[%d]' % (n, i) for i in range(lo, hi + 1)]))
                continue
            m = rx_bank.match(line)
            if m:
                banks.append((m.group(2), m.group(1)))
    return ports, banks


def lef_size(lef_dir, master):
    t = open(os.path.join(lef_dir, master + '.lef')).read()
    m = re.search(r'SIZE\s+([\d.]+)\s+BY\s+([\d.]+)', t)
    if not m:
        sys.exit('FP FAIL: no SIZE in %s.lef' % master)
    return float(m.group(1)), float(m.group(2))


def columns(groups, slot_h, H):
    """Stack each group's banks bottom-up; a new column when the next slot would exceed H."""
    cols = []
    for g in groups:
        col, used = [], 0.0
        for b in groups[g]:
            if col and used + slot_h[b[1]] > H + 1e-9:
                cols.append((g, col))
                col, used = [], 0.0
            col.append(b)
            used += slot_h[b[1]]
        if col:
            cols.append((g, col))
    return cols


def main():
    ap = argparse.ArgumentParser()
    for a in ('--netlist', '--lef-dir', '--area', '--out'):
        ap.add_argument(a, required=True)
    for a in ('--util', '--growth', '--halo'):
        ap.add_argument(a, type=float, required=True)
    ap.add_argument('--channel', type=float, default=0.0)
    a = ap.parse_args()
    ports, banks = read_netlist(a.netlist)
    if not banks:
        sys.exit('FP FAIL: no srambank_ instances in %s' % a.netlist)
    size = {m: lef_size(a.lef_dir, m) for m in sorted({m for _, m in banks})}
    chip = re.search(r'Chip area for module .*?:\s*([\d.]+)', open(a.area).read())
    if not chip:
        sys.exit('FP FAIL: no Chip area line in %s' % a.area)
    std = float(chip.group(1)) - sum(size[m][0] * size[m][1] for _, m in banks)
    if std <= 0:
        sys.exit('FP FAIL: std-cell area %.2f <= 0' % std)

    groups = {}
    for n, m in sorted(banks, key=lambda b: natkey(b[0])):
        groups.setdefault(group_of(n.lstrip('\\')), []).append((n, m))
    groups = {g: groups[g] for g in sorted(groups, key=lambda g: (ORDER.index(g) if g in ORDER else len(ORDER), g))}
    slot_w = {m: up(w + 2 * a.halo, SX) for m, (w, h) in size.items()}
    slot_h = {m: up(h + 2 * a.halo, SY) for m, (w, h) in size.items()}
    ch = up(a.channel, SX) if a.channel > 0 else 0.0
    # channels: side with m columns gets m // 2 (left half (n + 1) // 2 columns, right the rest)
    nch = lambda n: (n + 1) // 2 // 2 + (n - (n + 1) // 2) // 2

    bits = [(p, b) for _, p, bl in ports for b in bl]
    special = [b for _, b in bits if b in ('clk', 'rst_n')]
    bottom = [b for p, b in bits if p.startswith(MEM_FACE)]
    top = [b for p, b in bits if not p.startswith(MEM_FACE) and b not in special]
    pin_w = max(len(top) * PIN_PITCH + 2 * CLK_SLOT, len(bottom) * PIN_PITCH)

    cand = []
    H = max(slot_h.values())
    total = sum(slot_h[m] for _, m in banks)
    while H <= total + 1e-9:
        cols = columns(groups, slot_h, H)
        band = up(max(std * (1 + a.growth) / a.util / H, pin_w), SX)
        width = sum(max(slot_w[b[1]] for b in c) for _, c in cols) + band + nch(len(cols)) * ch
        cand.append((width * H, H, cols, band, width))
        H = round(H + SY, 6)
    # the bare least area is a flat strip (one bank per column, H = one slot); the squarest core within AREA_TOL of it
    amin = min(c[0] for c in cand)
    _, H, cols, band, width = min((c for c in cand if c[0] <= amin * AREA_TOL), key=lambda c: abs(math.log(c[4] / c[1])))
    nl = (len(cols) + 1) // 2

    x0, y0 = up(MARGIN, SX), up(MARGIN, SY)
    core = (x0, y0, x0 + width, y0 + H)
    die = (0.0, 0.0, core[2] + x0, core[3] + y0)
    place, x = [], x0
    for i, (g, col) in enumerate(cols):
        if i == nl:
            bx0 = x
            x += band
        if i < nl and (nl - i) % 2 == 0:    # left: channel outside the 2nd, 4th, ... column from the band
            x += ch
        cw = max(slot_w[b[1]] for b in col)
        y = y0
        for n, m in col:
            place.append((odb_name(n), x + up(a.halo, SX), y + up(a.halo, SY)))
            y += slot_h[m]
        x += cw
        if i >= nl and (i - nl + 1) % 2 == 0:  # right: the same, mirrored
            x += ch
    if nl == len(cols):
        bx0 = x
    bx1 = bx0 + band

    os.makedirs(a.out, exist_ok=True)
    f = lambda v: '%.3f' % v
    with open(os.path.join(a.out, 'fp.mk'), 'w') as o:
        o.write('# written by rtl/iau/pnr/floorplan.py\n')
        o.write('export DIE_AREA = %s\n' % ' '.join(map(f, die)))
        o.write('export CORE_AREA = %s\n' % ' '.join(map(f, core)))
        o.write('export PLACE_DENSITY = %.2f\n' % a.util)
        o.write('export IAU2_BANKS = %s\n' % ' '.join(size))
        o.write('export IAU2_LOGIC_BAND = %s %s\n' % (f(bx0), f(bx1)))
    with open(os.path.join(a.out, 'mpl.tcl'), 'w') as o:
        # -exact: the bank pins on M3 (RIGHTWAYONGRIDONLY) are not on one 0.036 um grid, so mpl cannot align them (MPL-0005)
        for n, px, py in place:
            o.write('place_macro -macro_name {%s} -location {%s %s} -orientation R0 -exact\n' % (n, f(px), f(py)))
    c = (bx0 + bx1) / 2
    half = (len(top) + 1) // 2
    with open(os.path.join(a.out, 'io.tcl'), 'w') as o:
        cons = [(special, 'top', c - CLK_SLOT, c + CLK_SLOT), (top[:half], 'top', bx0, c - CLK_SLOT),
                (top[half:], 'top', c + CLK_SLOT, bx1), (bottom, 'bottom', bx0, bx1)]
        for names, edge, lo, hi in cons:
            if names:
                o.write('set_io_pin_constraint -pin_names {%s} -region %s:%s-%s\n' % (' '.join(names), edge, f(lo), f(hi)))
    tag = os.path.basename(os.path.normpath(a.out))
    print('FP %s core_um=%.3fx%.3f core_mm2=%.4f die_mm2=%.4f cols=%d macros=%d logic_band_um=%.3f' % (
        tag, width, H, width * H / 1e6, die[2] * die[3] / 1e6, len(cols), len(place), band))


if __name__ == '__main__':
    main()
