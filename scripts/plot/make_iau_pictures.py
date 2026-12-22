#!/usr/bin/env python3
"""Pictures for the components of the IAU internals figure, each drawn for what the component does:

  iau_pic_control    control unit: two meshing gears, the usual sign for control
  iau_pic_doorbell   doorbell unit: a ringing bell
  iau_pic_responder  command responder: the three fields of the I/O's entry fill their places in a 64-Byte NVMe
                     command (16 words)
  iau_pic_completion completion unit: a 16-Byte completion comes in; out go a record (up, to the record writer) and
                     a freed entry (white)
  iau_pic_recwriter  record writer: 16-Byte records fill a 64-Byte staging line (four places); the whole line leaves

All are written to figures/<name>.{svg,png}; plot_iau_internals.py embeds the PNGs (pure pictures, no text; the
labels stay in the figure's own SVG). Colours are the figure's: ACCENT blue, its tint, greys, the entry-state colours;
the ticks are the one green.

Run: python3 scripts/plot/make_iau_pictures.py   (needs rsvg-convert)
"""
import math
import shutil
import subprocess
from pathlib import Path

ACCENT, ACCENT_T = "#2b5f8a", "#d6e3f1"
EDGE = "#5a6470"                           # outline of drawn objects
FIELD = ("#2b5f8a", "#6f95bb", "#a9c3dd")  # three field colours: the card rows and their places in the command
OUT = Path(__file__).resolve().parents[2] / "figures"
SCALE = 4                                  # PNG pixels per picture unit

DEFS = f'''<defs>
<filter id="sh" x="-20%" y="-20%" width="140%" height="150%">
  <feDropShadow dx="1.4" dy="2" stdDeviation="1.6" flood-color="#000" flood-opacity="0.26"/></filter>
<linearGradient id="paper" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#ffffff"/>
  <stop offset="1" stop-color="#eef1f5"/></linearGradient>
<linearGradient id="line" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#eef2f6"/>
  <stop offset="1" stop-color="#d9e0e8"/></linearGradient>
<linearGradient id="blue" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#3e7bab"/>
  <stop offset="1" stop-color="{ACCENT}"/></linearGradient>
<linearGradient id="rec" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#e6eff9"/>
  <stop offset="1" stop-color="#c3d6eb"/></linearGradient>
<linearGradient id="ok" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#4fb173"/>
  <stop offset="1" stop-color="#2f8a50"/></linearGradient>
<linearGradient id="d_at" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#3e7bab"/>
  <stop offset="1" stop-color="#244f72"/></linearGradient>
<linearGradient id="d_wait" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#e8f0f9"/>
  <stop offset="1" stop-color="#c4d6ea"/></linearGradient>
<linearGradient id="d_free" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#ffffff"/>
  <stop offset="1" stop-color="#eceff2"/></linearGradient>
<linearGradient id="d_park" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#bdbdbd"/>
  <stop offset="1" stop-color="#959595"/></linearGradient>
<marker id="ah" viewBox="0 0 6 6" refX="0.2" refY="3" markerWidth="3.2" markerHeight="3.2" orient="auto">
  <path d="M0,0 L6,3 L0,6 z" fill="{ACCENT}"/></marker>
<marker id="m0" viewBox="0 0 6 6" refX="0.2" refY="3" markerWidth="3.2" markerHeight="3.2" orient="auto">
  <path d="M0,0 L6,3 L0,6 z" fill="#2b5f8a"/></marker>
<marker id="m1" viewBox="0 0 6 6" refX="0.2" refY="3" markerWidth="3.2" markerHeight="3.2" orient="auto">
  <path d="M0,0 L6,3 L0,6 z" fill="#6f95bb"/></marker>
<marker id="m2" viewBox="0 0 6 6" refX="0.2" refY="3" markerWidth="3.2" markerHeight="3.2" orient="auto">
  <path d="M0,0 L6,3 L0,6 z" fill="#a9c3dd"/></marker>
<marker id="ahg" viewBox="0 0 6 6" refX="0.2" refY="3" markerWidth="3.2" markerHeight="3.2" orient="auto">
  <path d="M0,0 L6,3 L0,6 z" fill="#4a535c"/></marker>
</defs>'''

# entry boxes per state: fill, edge (the figure's key uses the same colours)
SLOT = {"at": ("url(#d_at)", "#1f4766"), "wait": ("url(#d_wait)", ACCENT), "free": ("url(#d_free)", "#8a95a1"),
        "park": ("url(#d_park)", "#6c6c6c")}


def arrow(pts, w=5, color="accent"):
    """A straight or bent arrow; the head adds about 3.2 * w beyond the last point."""
    d = "M" + " L".join(f"{x},{y}" for x, y in pts)
    c, m = (ACCENT, "ah") if color == "accent" else ("#4a535c", "ahg")
    return f'<path d="{d}" fill="none" stroke="{c}" stroke-width="{w}" stroke-linejoin="round" marker-end="url(#{m})"/>'


def tick(cx, cy, r=7.2):
    return (f'<circle cx="{cx}" cy="{cy}" r="{r}" fill="url(#ok)" stroke="#ffffff" stroke-width="1.2"/>'
            f'<path d="M{cx - r / 2},{cy + 0.2} L{cx - r * 0.15},{cy + r * 0.4} L{cx + r * 0.53},{cy - r * 0.39}" '
            f'fill="none" stroke="#ffffff" stroke-width="{r * 0.29:.2f}" stroke-linecap="round" stroke-linejoin="round"/>')


def card(x, y, w, h, rows, hd=11, rh=9, bars=None):
    """A descriptor card: paper with a blue header band and field rows (a dark name stub and a value bar, grey or
    in the given colours)."""
    r = min(6, hd / 2)
    s = f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="url(#paper)" stroke="{EDGE}" ' \
        f'stroke-width="1.5" filter="url(#sh)"/>'
    s += f'<path d="M{x + r},{y} H{x + w - r} Q{x + w},{y} {x + w},{y + r} V{y + hd} H{x} V{y + r} Q{x},{y} {x + r},{y} Z" ' \
         f'fill="{ACCENT_T}" stroke="{EDGE}" stroke-width="1.5"/>'
    s += f'<circle cx="{x + 8}" cy="{y + hd / 2}" r="{hd * 0.2:.1f}" fill="{ACCENT}"/>'
    gap = (h - hd) / (len(rows) + 1)
    for i, vw in enumerate(rows):
        cy = y + hd + gap * (i + 1)
        s += f'<rect x="{x + 8}" y="{cy - rh / 2}" width="{w * 0.16}" height="{rh}" rx="{rh / 3}" fill="#6b7682"/>'
        s += f'<rect x="{x + 11 + w * 0.16}" y="{cy - rh / 2}" width="{w * vw}" height="{rh}" rx="{rh / 3}" ' \
             f'fill="{bars[i] if bars else "#cfd6de"}"/>'
    return s


def slot(x, y, w, h, st):
    f, k = SLOT[st]
    return f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="4" fill="{f}" stroke="{k}" stroke-width="2.2" filter="url(#sh)"/>'


def strip(x, y, w, h, fills, edge=EDGE, shadow=True):
    """A row of equal words (a command, a completion, a record), each word filled with its colour."""
    n = len(fills)
    s = f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="4" fill="#ffffff" stroke="{edge}" stroke-width="1.5"' \
        + (' filter="url(#sh)"/>' if shadow else '/>')
    for i, f in enumerate(fills):
        if f:
            s += f'<rect x="{x + 2 + i * (w - 4) / n + 0.8}" y="{y + 2.5}" width="{(w - 4) / n - 1.6}" height="{h - 5}" ' \
                 f'rx="1.5" fill="{f}"/>'
    for i in range(1, n):
        xi = x + 2 + i * (w - 4) / n
        s += f'<line x1="{xi}" y1="{y + 2}" x2="{xi}" y2="{y + h - 2}" stroke="#b7c0ca" stroke-width="0.8"/>'
    return s


def gear(cx, cy, r_out, r_in, n, fill, edge, hole, turn=0.0):
    """A gear of n teeth; turn rotates it by that fraction of a tooth pitch."""
    pts = []
    for i in range(n):
        a = 2 * math.pi * (i + turn) / n
        for da, r in ((-0.30, r_in), (-0.17, r_out), (0.17, r_out), (0.30, r_in)):
            t = a + da * 2 * math.pi / n
            pts.append(f"{cx + r * math.cos(t):.2f},{cy + r * math.sin(t):.2f}")
    s = f'<polygon points="{" ".join(pts)}" fill="{fill}" stroke="{edge}" stroke-width="1.8" stroke-linejoin="round" ' \
        f'filter="url(#sh)"/>'
    return s + f'<circle cx="{cx}" cy="{cy}" r="{hole}" fill="#ffffff" stroke="{edge}" stroke-width="1.8"/>'


def control():
    """106 x 90: a large blue gear meshing with a small grey one."""
    big = (40, 52, 34, 27)
    small_r_out, small_r_in = 20, 15
    d = (big[2] + big[3]) / 2 + (small_r_out + small_r_in) / 2 - 1     # centre distance: pitch circles touch
    a = math.radians(-38)
    sx, sy = big[0] + d * math.cos(a), big[1] + d * math.sin(a)
    return 106, 90, (gear(sx, sy, small_r_out, small_r_in, 6, "url(#d_park)", "#5c5c5c", 6, turn=0.5)
                     + gear(*big, 10, "url(#blue)", "#1f4766", 10))


def bell(cx, cy, k):
    s = f'<g transform="translate({cx} {cy}) scale({k})"><path d="M-13,9 C-13,-4 -10.5,-14.5 0,-14.5 C10.5,-14.5 13,-4 13,9 ' \
        f'L17,13 L-17,13 Z" fill="url(#blue)" stroke="#1f4766" stroke-width="1.2"/>' \
        f'<circle cx="0" cy="17.5" r="4" fill="{ACCENT}"/><circle cx="0" cy="-16.5" r="3.2" fill="{ACCENT}"/></g>'
    for i, rr in enumerate((24, 33)):
        for sgn in (-1, 1):
            s += f'<path d="M{cx + sgn * rr * 0.62},{cy - rr * 0.78} A{rr},{rr} 0 0 {1 if sgn > 0 else 0} ' \
                 f'{cx + sgn * rr * 0.95},{cy + rr * 0.1}" fill="none" stroke="{ACCENT}" stroke-width="{3 - i}" ' \
                 f'stroke-linecap="round" opacity="{0.9 - 0.35 * i}"/>'
    return s


def doorbell():
    """72 x 72: a ringing bell, cropped close so it fills its box."""
    return 72, 72, bell(36, 38, 1.5)


def responder():
    """330 x 92: the entry's three fields (on its card) go to their places in the 64-Byte command (16 words): top row
    to the LBA, middle row to the buffer address, bottom row to the opcode and command ID. The paths nest, so none
    cross."""
    s = card(6, 2, 92, 56, (0.40, 0.30, 0.44), hd=10, rh=6.5, bars=FIELD)
    places = ((10, 11), (6, 7, 8, 9), (0, 1))
    x0, w, y0 = 112, 212, 68
    fills = [None] * 16
    for f, ws in zip(FIELD, places):
        for wi in ws:
            fills[wi] = f
    s += strip(x0, y0, w, 22, fills)
    for i, ws in enumerate(places):
        ry = 2 + 10 + 11.5 * (i + 1)
        wx = x0 + 2 + (sum(ws) / len(ws) + 0.5) * (w - 4) / 16
        s += f'<path d="M100,{ry} H{wx} V{y0 - 10}" fill="none" stroke="{FIELD[i]}" stroke-width="3" ' \
             f'stroke-linejoin="round" marker-end="url(#m{i})"/>'
    return 330, 92, s


def completion():
    """260 x 90: a 16-Byte completion (4 words) comes in; a record goes up, the slot is freed."""
    s = strip(6, 33, 74, 26, ("#cfd6de", "#cfd6de", "#cfd6de", "#8b96a2"))
    s += arrow([(84, 46), (104, 46), (114, 24), (126, 24)], w=4)
    s += arrow([(104, 46), (114, 68), (126, 68)], w=4, color="grey")
    s += strip(146, 8, 108, 30, ("url(#rec)",) * 4, edge=ACCENT)
    s += tick(240, 12, r=8)
    s += slot(146, 52, 108, 32, "free")
    return 260, 90, s


def recwriter():
    """260 x 90: a 64-Byte staging line with four record places, three filled, the fourth record dropping in;
    the full line leaves upward."""
    s = '<rect x="6" y="40" width="190" height="44" rx="8" fill="url(#line)" stroke="#5a6470" stroke-width="1.6" filter="url(#sh)"/>'
    for i in range(4):
        x = 12 + i * 45.5
        if i < 3:
            s += strip(x, 47, 41, 30, ("url(#rec)",) * 4, edge=ACCENT, shadow=False)   # 16 Bytes = 4 words
        else:
            s += f'<rect x="{x}" y="47" width="41" height="30" rx="4" fill="none" stroke="{ACCENT}" stroke-width="1.5" ' \
                 f'stroke-dasharray="4,3"/>'
    s += strip(148.5, 2, 41, 24, ("url(#rec)",) * 4, edge=ACCENT)
    s += arrow([(169, 27), (169, 31)], w=3)
    s += arrow([(228, 82), (228, 26)], w=8)
    return 260, 90, s


def write(name, picture):
    w, h, body = picture()
    svg = f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">{DEFS}{body}</svg>\n'
    assert svg.count("<svg") == 1 and "</svg>" in svg
    (OUT / f"{name}.svg").write_text(svg)
    subprocess.run([shutil.which("rsvg-convert") or "rsvg-convert", "-w", str(w * SCALE), "-o",
                    str(OUT / f"{name}.png"), str(OUT / f"{name}.svg")], check=True)
    print(f"wrote {OUT / name}.svg (png too)")


PICTURES = {"iau_pic_control": control, "iau_pic_doorbell": doorbell,
            "iau_pic_responder": responder, "iau_pic_completion": completion, "iau_pic_recwriter": recwriter}

if __name__ == "__main__":
    for name, fn in PICTURES.items():
        write(name, fn)
