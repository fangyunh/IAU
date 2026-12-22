#!/usr/bin/env python3
"""IAU symbol for the overview figure: the name in the middle of a light blue tile, decorated with
faint circuit traces. Writes figures/iau_symbol.{svg,png}; plot_iau_overview.py embeds the PNG, so
any other picture saved as figures/iau_symbol.png replaces it.

Run: python3 scripts/plot/make_iau_symbol.py   (needs rsvg-convert)
"""
import shutil
import subprocess
from pathlib import Path

ACCENT, ACCENT_T = "#2b5f8a", "#d6e3f1"
TRACE = "#a7bfd8"
FONT = "Liberation Serif, Times New Roman, Times, serif"
W, H = 105, 100                       # same aspect as its place in the figure (42 x 40 pt)

# Board-style traces: mostly horizontal runs from the side edges with one small vertical step,
# ending on a pad; a few short traces float between two pads. The middle band (the name) stays clear.
# Each entry: (points, pad at start?)
TRACES = (
    (((3, 16), (19, 16), (19, 21), (33, 21)), False),
    (((102, 16), (86, 16), (86, 21), (72, 21)), False),
    (((42, 11), (51, 11), (51, 15), (63, 15)), True),
    (((3, 50), (14, 50)), False),
    (((102, 50), (91, 50)), False),
    (((3, 83), (20, 83), (20, 78), (34, 78)), False),
    (((102, 83), (85, 83), (85, 78), (71, 78)), False),
    (((42, 89), (54, 89), (54, 85), (63, 85)), True),
)


def traces():
    s = ""
    for pts, pad0 in TRACES:
        d = "M" + " L".join(f"{x},{y}" for x, y in pts)
        s += f'<path d="{d}" fill="none" stroke="{TRACE}" stroke-width="1.3" stroke-linejoin="round" stroke-linecap="round"/>'
        for x, y in ((pts[0], pts[-1]) if pad0 else (pts[-1],)):
            s += f'<circle cx="{x}" cy="{y}" r="1.9" fill="#f4f8fb" stroke="{TRACE}" stroke-width="1.2"/>'
    return s


svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" font-family="{FONT}">'
       f'<defs><linearGradient id="t" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#f6f9fc"/>'
       f'<stop offset="1" stop-color="{ACCENT_T}"/></linearGradient></defs>'
       f'<rect x="1.8" y="1.8" width="{W - 3.6}" height="{H - 3.6}" rx="11" fill="url(#t)" stroke="{ACCENT}" stroke-width="3.2"/>'
       + traces() +
       f'<text x="{W / 2}" y="61" font-size="30" font-weight="bold" fill="{ACCENT}" text-anchor="middle">IAU</text>'
       '</svg>')
assert svg.count("<svg") == 1 and svg.endswith("</svg>")
root = Path(__file__).resolve().parents[2] / "figures"
(root / "iau_symbol.svg").write_text(svg)
subprocess.run([shutil.which("rsvg-convert"), "-w", str(W * 8), "-f", "png", "-o", str(root / "iau_symbol.png"),
                str(root / "iau_symbol.svg")], check=True)
print("wrote", root / "iau_symbol.png")
