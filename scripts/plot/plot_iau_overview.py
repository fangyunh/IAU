#!/usr/bin/env python3
"""Overview figures for paper section 3.1, drawn as icons. figures/iau_flow.{svg,pdf,png} is the paper's
figure (user, 2026-12-19): one I/O's life cycle with IAU, one column wide. figures/iau_overview.{svg,pdf,png}
is the earlier full-width version, native SPDK (left) beside IAU (right), kept for reference.

Style follows the old figures/iau_block.png (plot_iau_block.py): serif text, greys,
one blue accent (#2b5f8a) for IAU. Badge fill says who does a step: dark = core,
blue = IAU, white = SSD. Steps of native SPDK are lettered (a-h), steps with IAU numbered (1-9).
Every step has its own one-way arrow. Dashed arrows are
uncached MMIO doorbell writes. Subfigure labels sit under the panels, the legend on top.
Both panels draw the rings inside the on-die caches (cacheable memory, backed by DRAM
through the memory controller): in (a) the SSD reaches them through PCIe, in (b) IAU on the die.

Run: python3 scripts/plot/plot_iau_overview.py   (needs rsvg-convert for pdf/png)
"""
import base64
import shutil
import subprocess
from pathlib import Path

ACCENT, ACCENT_T, ACCENT_L = "#2b5f8a", "#d6e3f1", "#eaf1f8"
G_DARK, G_MED, G_LIGHT, G_LL = "#3f3f3f", "#707070", "#a8a8a8", "#e9e9e9"
TEXT, DIE = "#1a1a1a", "#fbfbfb"
FONT = "Liberation Serif, Times New Roman, Times, serif"
W, H = 524, 203          # points; full text width of a two-column IEEE page
PW = 250                 # panel width

out = []


def e(s):
    out.append(s)


def text(x, y, s, size=6.5, color=TEXT, weight="normal", style="normal", anchor="middle", rot=None):
    tr = f' transform="rotate({rot} {x} {y})"' if rot else ""
    e(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{color}" font-weight="{weight}" '
      f'font-style="{style}" text-anchor="{anchor}"{tr}>{s}</text>')


def rect(x, y, w, h, fill="none", edge=G_DARK, lw=0.8, rx=0, dash=None):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    e(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{rx}" fill="{fill}" '
      f'stroke="{edge}" stroke-width="{lw}"{d}/>')


def chip(x, y, s, fill, edge, label, lcolor=TEXT, lsize=7, lw=0.9):
    """Processor icon: body with pins on all four sides."""
    p = s * 0.16
    for i in range(4):
        t = p + (s - 2 * p) * (i + 0.5) / 4
        for x1, y1, x2, y2 in ((x + t, y, x + t, y + p), (x + t, y + s - p, x + t, y + s),
                               (x, y + t, x + p, y + t), (x + s - p, y + t, x + s, y + t)):
            e(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{edge}" stroke-width="1.1"/>')
    rect(x + p, y + p, s - 2 * p, s - 2 * p, fill=fill, edge=edge, lw=lw, rx=2)
    text(x + s / 2, y + s / 2 + lsize * 0.35, label, size=lsize, color=lcolor, weight="bold")


def cores(x, y, s):
    for k in (2, 1):
        chip(x + 4 * k, y - 4 * k, s, "#f4f4f4", G_LIGHT, "", lw=0.7)
    chip(x, y, s, G_LL, G_DARK, "Core")


def ssd(x, y, w, h, name, nsize=6, label_w=0.42, packages=3):
    """2.5-inch NVMe drive: body, label strip, flash packages, connector."""
    rect(x, y, w, h, fill="#dcdcdc", edge=G_DARK, lw=0.8, rx=2)
    rect(x + 2, y + 2, w * label_w, h - 4, fill="#f6f6f6", edge=G_MED, lw=0.4, rx=1)
    text(x + 2 + w * label_w / 2, y + h / 2 + nsize * 0.36, name, size=nsize, weight="bold")
    for i in range(packages):
        rect(x + w * (label_w + 0.08) + i * w * 0.16, y + h * 0.25, w * 0.12, h * 0.5, fill=G_DARK, edge=G_DARK, lw=0.3, rx=0.5)
    rect(x - 2.5, y + h * 0.3, 2.5, h * 0.4, fill=G_MED, edge=G_MED, lw=0.3)


def dimm(x, y, w, h):
    rect(x, y, w, h, fill="#e2e8d8", edge=G_DARK, lw=0.7, rx=1)
    for i in range(4):
        rect(x + 3 + i * (w - 6) / 4, y + 2.5, (w - 6) / 4 - 2, h * 0.45, fill=G_DARK, edge=G_DARK, lw=0.3)
    for i in range(int(w / 2.4)):
        xi = x + 1.5 + i * 2.4
        if abs(xi - (x + w * 0.6)) > 2:
            e(f'<line x1="{xi:.1f}" y1="{y + h - 3.5:.1f}" x2="{xi:.1f}" y2="{y + h - 0.6:.1f}" stroke="#b8962e" stroke-width="1.2"/>')


def ring(cx, cy, r, color, used, label, sub=None, lsize=6.2):
    """Circular queue: segmented donut, the first `used` of 8 slots filled."""
    c = 2 * 3.14159 * r
    seg = c / 8
    e(f'<circle cx="{cx}" cy="{cy}" r="{r}" fill="none" stroke="{G_LL}" stroke-width="{r * 0.55:.1f}" '
      f'stroke-dasharray="{seg - 1:.2f},1"/>')
    e(f'<circle cx="{cx}" cy="{cy}" r="{r}" fill="none" stroke="{color}" stroke-width="{r * 0.55:.1f}" '
      f'stroke-dasharray="{" ".join(f"{seg - 1:.2f},1" for _ in range(used))},{c:.1f}" transform="rotate(-90 {cx} {cy})"/>')
    e(f'<circle cx="{cx}" cy="{cy}" r="{r * 1.28:.1f}" fill="none" stroke="{G_DARK}" stroke-width="0.4"/>')
    e(f'<circle cx="{cx}" cy="{cy}" r="{r * 0.72:.1f}" fill="none" stroke="{G_DARK}" stroke-width="0.4"/>')
    text(cx, cy + r + 8.5, label, size=lsize)
    if sub:
        text(cx, cy + r + 14.5, sub, size=5.4, color=G_MED, style="italic")


def pages(x, y):
    for k in (2, 1, 0):
        px, py = x + 3 * k, y - 3 * k
        e(f'<path d="M{px},{py} h10 l4,4 v14 h-14 z" fill="white" stroke="{G_DARK}" stroke-width="0.6"/>')
    for i in range(3):
        e(f'<line x1="{x + 3}" y1="{y + 7 + 3 * i}" x2="{x + 11}" y2="{y + 7 + 3 * i}" stroke="{G_LIGHT}" stroke-width="0.8"/>')


def bell(x, y, s=1.0, color=G_DARK):
    e(f'<g transform="translate({x} {y}) scale({s})"><path d="M-3.2,2.2 C-3.2,-1 -2.6,-3.6 0,-3.6 '
      f'C2.6,-3.6 3.2,-1 3.2,2.2 L4.2,3.2 L-4.2,3.2 Z" fill="{color}"/>'
      f'<circle cx="0" cy="4.3" r="1" fill="{color}"/><circle cx="0" cy="-4.1" r="0.8" fill="{color}"/></g>')


def badge(x, y, n, who, r=4.3, fs=5.8):
    fill, ink, edge = {"core": (G_DARK, "white", G_DARK), "iau": (ACCENT, "white", ACCENT),
                       "ssd": ("white", TEXT, G_DARK)}[who]
    e(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{fill}" stroke="{edge}" stroke-width="0.7"/>')
    dy = (1.4 if str(n) in "aceg" else 2.1) * fs / 5.8   # x-height letters sit higher to look centred
    text(x, y + dy, str(n), size=fs, color=ink, weight="bold")


def path(pts, color=G_DARK, lw=1.0, dash=None, head="end"):
    d = " ".join(("M" if i == 0 else "L") + f"{x:.1f},{y:.1f}" for i, (x, y) in enumerate(pts))
    mk = "B" if color == ACCENT else "G"
    m = (f' marker-end="url(#ah{mk})"' if head in ("end", "both") else "") + \
        (f' marker-start="url(#as{mk})"' if head == "both" else "")
    ds = f' stroke-dasharray="{dash}"' if dash else ""
    e(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{lw}" stroke-linejoin="round"{ds}{m}/>')


def iau_symbol(x, y, w, h):
    """IAU symbol: the picture figures/iau_symbol.png (make_iau_symbol.py), embedded so the SVG stands alone."""
    png = Path(__file__).resolve().parents[2] / "figures" / "iau_symbol.png"
    b64 = base64.b64encode(png.read_bytes()).decode()
    e(f'<image x="{x}" y="{y}" width="{w}" height="{h}" preserveAspectRatio="xMidYMid meet" '
      f'xlink:href="data:image/png;base64,{b64}"/>')


def frame(ox):
    rect(ox, 14, 176, 168, fill=DIE, edge=G_MED, lw=0.9, rx=6, dash="3,2")
    text(ox + 5, 23, "CPU die", size=6.2, color=G_MED, style="italic", anchor="start")
    cores(ox + 8, 40, 32)
    rect(ox + 170, 22, 12, 80, fill=G_LL, edge=G_DARK, lw=0.7, rx=2)          # PCIe root complex on the die edge
    text(ox + 178.3, 76, "PCIe", size=6, weight="bold", rot=-90)
    # the rings live in cacheable memory, so their lines in use sit in the on-die caches (both panels);
    # the block is centred on the ring pair (x 112) and labelled at its top left, like the die
    rect(ox + 68, 104, 88, 75, fill="white", edge=G_MED, lw=0.8, rx=4)
    text(ox + 73, 113, "Caches", size=6.2, color=G_MED, style="italic", anchor="start")
    # caches -> memory controller on the die edge -> DRAM in host memory
    e(f'<line x1="{ox + 156}" y1="142" x2="{ox + 170}" y2="142" stroke="{G_DARK}" stroke-width="1.6"/>')
    rect(ox + 170, 110, 12, 64, fill=G_LL, edge=G_DARK, lw=0.7, rx=2)
    text(ox + 178.3, 142, "Memory ctrl.", size=5.8, weight="bold", rot=-90)
    e(f'<line x1="{ox + 182}" y1="162" x2="{ox + 196}" y2="162" stroke="{G_DARK}" stroke-width="1.6"/>')
    text(ox + 223, 17.5, "NVMe SSDs", size=6.4, weight="bold")
    for i, n in enumerate(("SSD 1", "SSD 2", "SSD N")):
        ssd(ox + 198, SSD_Y[i], 50, SSD_H, n)
    rect(ox + 190, 106, 60, 76, fill="white", edge=G_MED, lw=0.9, rx=5)
    text(ox + 194, 178, "Host memory", size=6.2, color=G_MED, style="italic", anchor="start")
    dimm(ox + 196, 156, 34, 12)
    pages(ox + 224, 122)
    text(ox + 234, 149, "I/O buffers", size=6.2)


SSD_Y, SSD_H = (22, 42, 62), 17
RY = 139                 # ring centre height
YR = RY + 28             # the core's poll path runs under the rings
T = dict(size=5.4, color=G_DARK, style="italic")
TB = dict(size=5.4, color=ACCENT, style="italic")


def fan(ox, x0, y, color, dy):
    """A doorbell write leaves the root complex once per SSD."""
    path([(x0, y), (ox + 189, y)], color=color, dash="2.2,1.6", lw=1.0, head="none")
    for yi in SSD_Y:
        yt = yi + SSD_H / 2 + dy
        path([(ox + 189, y), (ox + 191, yt), (ox + 195, yt)], color=color, dash="2.2,1.6", lw=0.8)


def core_rings(ox, n_out, tag_out, n_in, tag_in, tags_in):
    """Core writes into the left ring (n_out) and polls the right ring (n_in): two one-way arrows."""
    path([(ox + 42, 66), (ox + 64, 66), (ox + 64, RY), (ox + 89, RY)], lw=1.0)
    badge(ox + 64, 96, n_out, "core")
    text(ox + 70, 98, tag_out, **T, anchor="start")
    path([(ox + 131.5, RY + 7.5), (ox + 140, RY + 14), (ox + 140, YR), (ox + 58, YR), (ox + 58, 70), (ox + 43, 70)], lw=1.0)
    badge(ox + 78, YR, n_in, "core")
    text(ox + 84, YR + 8.5, tags_in, **T, anchor="start")


def native(ox):
    frame(ox)
    text(ox + 28, 82, "app + SPDK driver", size=5.8, color=G_DARK, style="italic")
    # a: the per-I/O state and command the driver builds on the core
    e(f'<path d="M{ox + 44},{40} l12,-5 v-15 a2.5,2.5 0 0 1 2.5,-2.5 h101 a2.5,2.5 0 0 1 2.5,2.5 v16 '
      f'a2.5,2.5 0 0 1 -2.5,2.5 h-101 a2.5,2.5 0 0 1 -2.5,-2.5 z" fill="white" stroke="{G_DARK}" stroke-width="0.6"/>')
    badge(ox + 62, 23, "a", "core")
    text(ox + 68, 25.1, "Driver builds, per I/O:", size=5.8, anchor="start", weight="bold")
    text(ox + 59, 33.8, "request, tracker, SQE, command ID", size=5.6, anchor="start")
    # c: SQ doorbell, h: CQ doorbell; each is one uncached write per SSD
    fan(ox, ox + 42, 46, G_DARK, -3)
    fan(ox, ox + 42, 56, G_DARK, 3)
    badge(ox + 76, 46, "c", "core")
    badge(ox + 76, 56, "h", "core")
    bell(ox + 150, 45.5, 0.8)
    bell(ox + 150, 55.5, 0.8)
    text(ox + 84, 43.5, "SQ doorbell per SSD", **T, anchor="start")
    text(ox + 84, 64, "CQ doorbell per SSD", **T, anchor="start")
    # b: write the SQE into the SSD's SQ ring; g: poll the CQ ring
    ring(ox + 100, RY, 8, G_MED, 5, "SQ")
    ring(ox + 124, RY, 8, G_MED, 3, "CQ")
    text(ox + 112, RY + 23, "one pair per SSD", size=5.4, color=G_MED, style="italic")
    core_rings(ox, "b", "write SQE", "g", None, "poll CQ, parse CQE, callback")
    # d: the SSD fetches the SQE and f: writes the CQE, both through PCIe; e: the SSD writes the data
    path([(ox + 100, RY - 10.5), (ox + 100, 90), (ox + 206, 90), (ox + 206, 80)], lw=1.0)
    badge(ox + 100, 122, "d", "ssd")
    text(ox + 94, 124, "fetch SQE", **T, anchor="end")
    path([(ox + 214, 80), (ox + 214, 97), (ox + 124, 97), (ox + 124, RY - 10.5)], lw=1.0)
    badge(ox + 124, 122, "f", "ssd")
    text(ox + 130, 124, "write CQE", **T, anchor="start")
    path([(ox + 236, 80), (ox + 236, 115)], lw=1.0)
    badge(ox + 236, 95, "e", "ssd")
    text(ox + 230, 97, "data", **T, anchor="end")


def iau(ox):
    frame(ox)
    text(ox + 28, 82, "app + thin driver", size=5.8, color=G_DARK, style="italic")
    iau_symbol(ox + 88, 22, 42, 40)
    # tags read like (a): a verb and what moves
    # 2: doorbell to IAU
    path([(ox + 42, 46), (ox + 87.5, 46)], dash="2.2,1.6", lw=1.0)
    badge(ox + 58, 46, 2, "core")
    bell(ox + 73, 40, 0.8)
    text(ox + 73, 55, "doorbell", **T)
    # 1: write a descriptor into the core's ring; 9: poll the core's record ring
    ring(ox + 100, RY, 8, G_MED, 5, "Desc.")
    ring(ox + 124, RY, 8, ACCENT, 3, "Rec.")
    text(ox + 112, RY + 23, "one pair per core", size=5.4, color=G_MED, style="italic")
    core_rings(ox, 1, "write desc.", 9, None, "poll records, callback")
    # 3: IAU fetches descriptors; 8: IAU writes records
    path([(ox + 100, RY - 10.5), (ox + 100, 62.6)], color=ACCENT, lw=1.1)
    badge(ox + 100, 80, 3, "iau")
    text(ox + 94, 82, "fetch desc.", **TB, anchor="end")
    path([(ox + 124, 62), (ox + 124, RY - 10.5)], color=ACCENT, lw=1.1)
    badge(ox + 124, 88, 8, "iau")
    text(ox + 130, 90, "write records", **TB, anchor="start")
    # 4: IAU writes the SSD doorbells
    fan(ox, ox + 130, 32, ACCENT, -4.5)
    badge(ox + 140, 32, 4, "iau")
    bell(ox + 156, 31.5, 0.8, ACCENT)
    text(ox + 150, 26, "SSD doorbells", **TB)
    # 5: the SSD fetches each command, which IAU builds as it is read; 7: the SSD writes the completion to IAU
    y5, y7 = SSD_Y[1] + 8.5, SSD_Y[1] + 14
    path([(ox + 130, y5), (ox + 195, y5)], lw=1.0)
    badge(ox + 139, y5, 5, "ssd")
    text(ox + 134, y5 - 5.5, "fetch SQE", **T, anchor="start")
    path([(ox + 195, y7), (ox + 130.6, y7)], lw=1.0)
    badge(ox + 160, y7, 7, "ssd")
    text(ox + 131, y7 + 10.5, "write CQE", **T, anchor="start")
    # 6: the SSD writes the data, without IAU
    path([(ox + 236, 80), (ox + 236, 115)], lw=1.0)
    badge(ox + 236, 95, 6, "ssd")
    text(ox + 230, 97, "data", **T, anchor="end")


# Times advance widths (em) of the characters in the legend; Liberation Serif shares these metrics
EM = dict(zip("abcdeghilnorstwyADIMOSU() p:", (.444, .5, .444, .5, .444, .5, .5, .278, .278, .5, .5, .333, .389, .278,
                                              .722, .5, .722, .722, .333, .889, .722, .556, .722, .333, .333, .25, .5, .278)))


def tw(s, size):
    return sum(EM[c] for c in s) * size


def legend(y, fig_w, size=6.2, gap=22, door="doorbell write (MMIO)"):
    """Four keys centred on the figure with equal gaps: three badge colours and the doorbell line."""
    keys = [("badge", w, s) for w, s in (("core", "done by the core"), ("iau", "done by IAU"), ("ssd", "done by the SSD"))]
    keys.append(("door", None, door))
    widths = [(11.3 if k == "badge" else 22) + tw(s, size) for k, _, s in keys]
    x = (fig_w - sum(widths) - gap * (len(keys) - 1)) / 2
    for (k, who, s), wd in zip(keys, widths):
        if k == "badge":
            badge(x + 4.3, y, "", who)   # colour only: letters and numbers both mean steps
            text(x + 11.3, y + 2.1, s, size=size, anchor="start")
        else:
            path([(x, y), (x + 18, y)], dash="2.2,1.6", lw=1.0)
            text(x + 22, y + 2.1, s, size=size, anchor="start")
        x += wd + gap


def render(name, w, h, body, print_w=None):
    """Write figures/<name>.{svg,pdf,png}: a w x h drawing, printed print_w pt wide (default: 1 unit = 1 pt)."""
    out.clear()
    k = (print_w or w) / w
    e(f'<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" width="{w * k:g}pt" '
      f'height="{h * k:g}pt" viewBox="0 0 {w} {h}" font-family="{FONT}">')
    e('<defs>')
    for k, c in (("G", G_DARK), ("B", ACCENT)):
        e(f'<marker id="ah{k}" viewBox="0 0 6 6" refX="5.2" refY="3" markerWidth="4.4" markerHeight="4.4" '
          f'markerUnits="userSpaceOnUse" orient="auto"><path d="M0,0 L6,3 L0,6 z" fill="{c}"/></marker>')
    e('</defs>')
    e(f'<rect width="{w}" height="{h}" fill="white"/>')
    body()
    e('</svg>')
    svg = "\n".join(out)
    assert svg.count("<svg") == 1 and svg.endswith("</svg>")  # self-check: one well-formed document
    root = Path(__file__).resolve().parents[2] / "figures"
    (root / f"{name}.svg").write_text(svg)
    rsvg = shutil.which("rsvg-convert")
    if rsvg:
        subprocess.run([rsvg, "-f", "pdf", "-o", str(root / f"{name}.pdf"), str(root / f"{name}.svg")], check=True)
        subprocess.run([rsvg, "-f", "png", "-z", "4", "-o", str(root / f"{name}.png"), str(root / f"{name}.svg")], check=True)
    print("wrote", root / f"{name}.svg", "(pdf/png too)" if rsvg else "(no rsvg-convert: svg only)")


def both_panels():
    legend(7, W)
    e('<g transform="translate(0 8)">')
    native(4)
    iau(4 + PW + 12)
    e('</g>')
    mid = 4 + PW + 6
    e(f'<line x1="{mid}" y1="18" x2="{mid}" y2="{H - 4}" stroke="{G_LIGHT}" stroke-width="0.8" stroke-dasharray="3,2.5"/>')
    text(4 + PW / 2, H - 4, "(a) Native SPDK", size=7.5)
    text(4 + PW + 12 + PW / 2, H - 4, "(b) With IAU", size=7.5)


# ---- the paper's one-column figure: the IAU panel alone, laid out tighter than in the two-panel figure, so that
# drawn at \columnwidth (252 pt) its text prints about 1.12x the size given here (tags 6.9 pt, labels 7.1 pt)
VW, VH = 226, 151
BR, BF = 4.6, 6.2                                   # badge radius and digit size
FT = dict(size=6.2, color=G_DARK, style="italic")   # tags, as T and TB above
FB = dict(size=6.2, color=ACCENT, style="italic")
F_SSD_Y, F_SSD_H = (22, 40, 58), 15
F_RY = 104                                          # ring centre height
F_YR = F_RY + 29                                    # the core's poll path runs under the rings


def flow_legend(y, size=6.0):
    """One row: 'Step done by:' and the three badge colours, then the doorbell line."""
    items = [("lead", None, "Step done by:"), ("badge", "core", "core"), ("badge", "iau", "IAU"),
             ("badge", "ssd", "SSD"), ("door", None, "doorbell (MMIO)")]
    pre = {"lead": 0, "badge": 11.6, "door": 21}
    gaps = (4, 7, 7, 16)
    widths = [pre[k] + tw(t, size) for k, _, t in items]
    x = (VW - sum(widths) - sum(gaps)) / 2
    for (k, who, t), wd, g in zip(items, widths, gaps + (0,)):
        if k == "badge":
            badge(x + BR, y, "", who, r=BR)
        elif k == "door":
            path([(x, y), (x + 17, y)], dash="2.2,1.6", lw=1.0)
        text(x + pre[k], y + 2.1, t, size=size, anchor="start")
        x += wd + g


def flow():
    flow_legend(6)
    # die with PCIe and the memory controller on its right edge
    rect(2, 14, 166, 134, fill=DIE, edge=G_MED, lw=0.9, rx=6, dash="3,2")
    text(7, 144, "CPU die", size=6.4, color=G_MED, style="italic", anchor="start")   # bottom left: arrow 9 enters the core from below
    rect(162, 20, 12, 64, fill=G_LL, edge=G_DARK, lw=0.7, rx=2)
    text(170.4, 72, "PCIe", size=6.4, weight="bold", rot=-90)
    rect(162, 88, 12, 58, fill=G_LL, edge=G_DARK, lw=0.7, rx=2)
    text(170.4, 117, "Memory ctrl.", size=6.2, weight="bold", rot=-90)
    # caches, centred on the ring pair (x 100), labelled at the top left; wired to the memory controller and DRAM
    rect(56, 85, 88, 61, fill="white", edge=G_MED, lw=0.8, rx=4)
    text(61, 93.5, "Caches", size=6.4, color=G_MED, style="italic", anchor="start")
    e(f'<line x1="144" y1="116" x2="162" y2="116" stroke="{G_DARK}" stroke-width="1.6"/>')
    e(f'<line x1="174" y1="133" x2="183" y2="133" stroke="{G_DARK}" stroke-width="1.6"/>')
    # SSDs and host memory on the right
    text(204, 18.5, "NVMe SSDs", size=6.6, weight="bold")
    for y, n in zip(F_SSD_Y, ("SSD 1", "SSD 2", "SSD N")):
        ssd(184, y, 40, F_SSD_H, n, nsize=6.0, label_w=0.55, packages=2)
    rect(179, 86, 45, 62, fill="white", edge=G_MED, lw=0.9, rx=5)
    pages(199, 98)
    text(206.5, 124.5, "I/O buffers", size=6.0)
    dimm(183, 127, 32, 11)
    text(182.5, 145, "Host memory", size=6.4, color=G_MED, style="italic", anchor="start")
    # core and IAU
    cores(9, 34, 28)
    text(7, 22.5, "app + thin driver", size=6.0, color=G_DARK, style="italic", anchor="start")
    iau_symbol(76, 24, 42, 40)
    # 2: doorbell to IAU (the dashed line and the legend say "doorbell", so no tag)
    path([(47, 44), (75.5, 44)], dash="2.2,1.6", lw=1.0)
    badge(55, 44, 2, "core", r=BR, fs=BF)
    bell(67.5, 38.5, 0.8)
    # 1: write a descriptor into the core's ring; 9: poll the core's record ring
    ring(88, F_RY, 8, G_MED, 5, "Desc.", lsize=6.4)
    ring(112, F_RY, 8, ACCENT, 3, "Rec.", lsize=6.4)
    text(100, F_RY + 23.5, "one pair per core", size=5.9, color=G_MED, style="italic")
    path([(39, 56), (44, 56), (44, F_RY), (77, F_RY)], lw=1.0)
    badge(44, 70, 1, "core", r=BR, fs=BF)
    text(50, 72.2, "write desc.", **FT, anchor="start")
    path([(119.5, F_RY + 7.5), (128, F_RY + 14), (128, F_YR), (23, F_YR), (23, 64.5)], lw=1.0)   # into the core's bottom
    badge(66, F_YR, 9, "core", r=BR, fs=BF)
    text(72.5, F_YR + 9, "poll records, callback", **FT, anchor="start")
    # 3: IAU fetches descriptors; 8: IAU writes records
    path([(88, F_RY - 10.5), (88, 64.6)], color=ACCENT, lw=1.1)
    badge(88, 79, 3, "iau", r=BR, fs=BF)   # clear of the arrowhead at IAU
    text(82, 81.2, "fetch desc.", **FB, anchor="end")
    path([(112, 64), (112, F_RY - 10.5)], color=ACCENT, lw=1.1)
    badge(112, 79, 8, "iau", r=BR, fs=BF)
    text(118, 81.2, "write records", **FB, anchor="start")
    # 4: IAU writes the SSD doorbells, one per SSD (no tag, as for 2)
    path([(118.5, 30), (177, 30)], color=ACCENT, dash="2.2,1.6", lw=1.0, head="none")
    for y in F_SSD_Y:
        path([(177, 30), (178.5, y + 1.5), (181.5, y + 1.5)], color=ACCENT, dash="2.2,1.6", lw=0.8)
    badge(128, 30, 4, "iau", r=BR, fs=BF)
    bell(152, 29.5, 0.8, ACCENT)
    # 5: the SSD fetches each command, which IAU builds as it is read; 7: the SSD writes the completion to IAU
    y5, y7 = F_SSD_Y[1] + 6, F_SSD_Y[1] + 12.5
    path([(118.5, y5), (181, y5)], lw=1.0)       # the SSD reads; IAU builds each command as it is read
    badge(127, y5, 5, "ssd", r=BR, fs=BF)
    text(122, y5 - 6, "fetch SQE", **FT, anchor="start")
    path([(181, y7), (119.1, y7)], lw=1.0)
    badge(148, y7, 7, "ssd", r=BR, fs=BF)
    text(119, y7 + 11, "write CQE", **FT, anchor="start")
    # 6: the SSD writes the data, without IAU
    path([(209, F_SSD_Y[2] + F_SSD_H + 0.5), (209, 91)], lw=1.0)
    badge(209, 81, 6, "ssd", r=BR, fs=BF)
    text(203, 83.2, "data", **FT, anchor="end")


if __name__ == "__main__":   # plot_iau_internals.py imports the helpers above
    render("iau_overview", W, H, both_panels)
    render("iau_flow", VW, VH, flow, print_w=252)   # 252 pt = IEEE column width
