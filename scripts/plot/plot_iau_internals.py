#!/usr/bin/env python3
"""Internal diagram of IAU for paper section 3.2: the components of one IAU tile and how one I/O passes through them.
Writes figures/iau_internals.{svg,pdf,png}, one IEEE column wide.

Top-down layout. On the CPU die (dashed frame, as in iau_flow): the cores and the caches with one descriptor ring and
one record ring per core on top, IAU below them. Off the die: the NVMe SSDs at the bottom. Inside IAU the blocks are
placed by what they face and sized by their role: the host-facing units on the top row (descriptor decoder, control
unit, record writer), the per-I/O state in the middle (queue pair table, and the largest block, the I/O context table),
the SSD-facing units on the bottom row (doorbell unit, SQE builder, completion unit). An I/O goes down the left
(decoder, queue pair table, doorbell unit) and comes back up the right (completion unit, record writer). The two
tables are drawn as tables (a header band, then rows); the units are plain boxes, each with a picture of its job
(make_iau_pictures.py). The context table has one row per entry state (Free, Wait, Work, Parked; user names, 2026-12-20), and its
columns sit over the units that read them: SQE fields over the SQE builder, return fields over the completion unit.
Terms (user, 2026-12-20): descriptor (core to IAU), I/O entry (inside IAU), SQE (IAU to SSD), CQE (SSD to IAU),
record (IAU to core). The queue pair table keeps, per SSD queue pair, the SQ tail (advanced by the decoder), the SQ
head (reported in each CQE) and the CQ head (advanced by the completion unit); the doorbell unit writes the SQ tail
and CQ head doorbells from it. Which entry sits at each queue position is kept with the entries (iau2_store ORDER),
so the queue pair table shows positions, not entries. The completion unit's report to the queue pair table must cross
the I/O context table's path to the SQE builder (with the external faces, no drawing of these paths is planar), so it
hops over it.
RTL modules (rtl/iau/src): descriptor decoder = iau2_regs doorbells + iau2_fetch + iau2_intake; queue pair table =
iau2_qtable; I/O context table = iau2_store (one 32-Byte entry per in-flight I/O, 243 bits used, iau2_defs.vh, and
the queue order) + iau2_slots free list; control unit = iau2_ctl; doorbell unit = iau2_doorbell; SQE builder =
iau2_responder; completion unit = iau2_cpl; record writer = iau2_recw.
No indices: the text of 3.2 explains the paths (user, 2026-12-20). The arrows that cross IAU's edge keep the
styles of figures/iau_flow (dashed for doorbells, blue when IAU acts, dark when the core or the SSD acts).

Run: python3 scripts/plot/make_iau_pictures.py, then python3 scripts/plot/plot_iau_internals.py (needs rsvg-convert)
"""
import base64
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from plot_iau_overview import (ACCENT, ACCENT_T, DIE, G_DARK, G_LIGHT, G_LL, G_MED, TEXT, chip, e,  # noqa: E402
                               path, rect, render, ring, ssd, text)

FIG = Path(__file__).resolve().parents[2] / "figures"
VW, VH = 226, 210
TS = 6.4                                # block names
TINT = "#f2f6fb"                        # IAU's fill
STATE = {"Free": ("white", "#8a95a1"), "Wait": (ACCENT_T, ACCENT), "Work": (ACCENT, "#1f4766"),
         "Parked": (G_LIGHT, G_MED)}    # in lifecycle order; the pictures use the same colours
R1, R2, R3 = (44, 74), (82, 126), (138, 168)       # rows; the wider gap above R3 lets the hop cross a shaft
DEC, CTL, REC = (8, 90), (100, 146), (156, 218)    # top row, x extents
QT, CT = (8, 64), (72, 196)                        # middle row
DB, RSP, CPL = (8, 64), (72, 138), (146, 218)      # bottom row
X2, X3 = 20, 52                                    # where the doorbell (2) and the descriptor lines (3) enter


def mid(c):
    return (c[0] + c[1]) / 2


def picture(name, x, y, w, h):
    """A picture from make_iau_pictures.py, embedded so the SVG stands alone."""
    b64 = base64.b64encode((FIG / f"{name}.png").read_bytes()).decode()
    e(f'<image x="{x}" y="{y}" width="{w}" height="{h}" preserveAspectRatio="xMidYMid meet" '
      f'xlink:href="data:image/png;base64,{b64}"/>')


def unit(c, r, title, pic=None):
    """A unit: white box, bold name, and a picture of its job centred below the name."""
    rect(c[0], r[0], c[1] - c[0], r[1] - r[0], fill="white", edge=G_DARK, lw=0.8, rx=3)
    text(mid(c), r[0] + 8.4, title, size=TS, weight="bold")
    if pic:
        picture(pic, c[0] + 3, r[0] + 11, c[1] - c[0] - 6, r[1] - r[0] - 12.5)


def table(c, r, title):
    """A table: white box with a grey header band holding its name."""
    x, y, w = c[0], r[0], c[1] - c[0]
    rect(x, y, w, r[1] - y, fill="white", edge=G_DARK, lw=0.8, rx=3)
    e(f'<path d="M{x + 3},{y} H{x + w - 3} Q{x + w},{y} {x + w},{y + 3} V{y + 10} H{x} V{y + 3} Q{x},{y} {x + 3},{y} Z" '
      f'fill="{G_LL}" stroke="{G_DARK}" stroke-width="0.8"/>')
    text(mid(c), y + 7.4, title, size=TS, weight="bold")


def note(x, y, s, size=4.8):
    text(x, y, s, size=size, color=G_MED, style="italic")


def cells(x, y, n, w, h, fill="white", edge=G_DARK, labels=(), size=5.0):
    for i in range(n):
        rect(x + i * w, y, w, h, fill=fill, edge=edge, lw=0.5)
    for i, s in enumerate(labels):
        text(x + (i + 0.5) * w, y + h / 2 + size * 0.36, s, size=size)


def entry(y, st):
    """One context-table row: SQE fields, return fields, then the entry's state."""
    used = st != "Free"
    for x, w in ((76, 14), (90, 20), (110, 18), (131, 24)):      # SQE fields x 76..128, return fields 131..155
        rect(x, y, w, 5, fill=G_LL if used else "white", edge=G_LIGHT, lw=0.4, dash=None if used else "1,0.8")
    f, k = STATE[st]
    rect(159, y, 33, 5, fill=f, edge=k, lw=0.5, rx=1.2)
    text(175.5, y + 3.8, st, size=4.6, color="white" if st == "Work" else TEXT)


def arrow(pts):
    path(pts, color=G_DARK, lw=0.9)


def internals():
    # the CPU die holds the cores, the caches and IAU; the SSDs sit off the die, below it
    rect(1, 1, 224, 179, fill=DIE, edge=G_MED, lw=0.9, rx=6, dash="3,2")
    text(7, 178.7, "CPU die", size=6.2, color=G_MED, style="italic", anchor="start")
    rect(4, 4, 32, 18, fill=G_LL, edge=G_DARK, lw=0.7, rx=2)
    chip(6, 8.5, 9, "white", G_DARK, "", lw=0.6)
    text(16.5, 15.4, "Cores", size=6.6, weight="bold", anchor="start")
    rect(40, 4, 182, 18, fill="white", edge=G_MED, lw=0.8, rx=4)   # caches, one ring pair per core, as in iau_flow
    ring(X3, 13, 5.5, G_MED, 5, "")
    text(X3 + 10, 15.4, "Desc. ring", size=6.4, anchor="start")
    ring(mid(REC), 13, 5.5, ACCENT, 3, "")
    text(mid(REC) - 10, 15.4, "Record ring", size=6.4, anchor="end")
    note(117, 15.4, "Caches", size=6.4)
    rect(8, 190, 210, 18, fill=G_LL, edge=G_DARK, lw=0.7, rx=2)
    text(13, 201.4, "NVMe SSDs", size=6.6, weight="bold", anchor="start")
    for x in (80, 122, 164):
        ssd(x, 193.5, 32, 11, "", label_w=0.36, packages=2)

    # IAU
    rect(4, 35, 218, 138, fill=TINT, edge=ACCENT, lw=1.2, rx=6)
    text(113, 41.6, "IAU", size=7, color=ACCENT, weight="bold")

    # host side
    unit(DEC, R1, "Descriptor decoder")
    cells(mid(DEC) - 20, 57, 2, 20, 7.4, fill=G_LL, edge=G_MED, labels=("desc.", "desc."))
    note(mid(DEC), 71, "64-Byte line", size=5.4)
    unit(CTL, R1, "Control unit", "iau_pic_control")
    unit(REC, R1, "Record writer", "iau_pic_recwriter")

    # per-I/O state
    table(QT, R2, "Queue pair table")
    note(24.25, 96.6, "SQ", size=4.6)                            # two header lines: queue, then pointer
    note(54, 96.6, "CQ", size=4.6)
    for cx, lab in ((17.5, "tail"), (31, "head"), (54, "head")):  # a wide gap, not a line, parts SQ from CQ
        note(cx, 101.6, lab, size=4.6)
        for i in range(3):
            rect(cx - 6.5, 104 + i * 6.6, 13, 5.2, fill=G_LL, edge=G_LIGHT, lw=0.4)
    table(CT, R2, "I/O context table")
    note(102, 98, "SQE fields")
    note(143, 98, "return fields")
    note(175.5, 98, "state")
    for i, st in enumerate(STATE):
        entry(100.5 + i * 6.2, st)

    # SSD side
    unit(DB, R3, "Doorbell unit", "iau_pic_doorbell")
    unit(RSP, R3, "SQE builder", "iau_pic_responder")
    unit(CPL, R3, "Completion unit", "iau_pic_completion")

    # data paths inside IAU
    arrow([(DEC[1], 64), (CTL[0] - 0.4, 64)])                         # decoder -> control unit: control descriptors
    arrow([(CTL[1], 64), (REC[0] - 0.4, 64)])                         # control unit -> record writer: error records
    arrow([(80, R1[1]), (80, R2[0] - 0.4)])                           # decoder -> context table: write the entry
    arrow([(mid(QT), R1[1]), (mid(QT), R2[0] - 0.4)])                 # decoder -> queue pair table: SQ tail
    arrow([(mid(CTL), R1[1]), (mid(CTL), R2[0] - 0.4)])               # control unit -> context table: park, resend
    arrow([(mid(QT), R2[1]), (mid(QT), R3[0] - 0.4)])                 # queue pair table -> doorbell unit: SQ tail and CQ head doorbells
    arrow([(100, R2[1]), (100, R3[0] - 0.4)])                         # SQE fields (and the queue order) -> SQE builder
    arrow([(150, R2[1]), (150, R3[0] - 0.4)])                         # return fields -> completion unit
    # completion unit -> queue pair table: SQ head and CQ head; it hops over the SQE builder's path at x 100
    e(f'<path d="M{CPL[0]},144 H142 V131 H102.2 A2.2,2.2 0 0 0 97.8,131 H48 V{R2[1] + 0.4}" fill="none" '
      f'stroke="{G_DARK}" stroke-width="0.9" stroke-linejoin="round" marker-end="url(#ahG)"/>')
    arrow([(207, R3[0]), (207, R1[1] + 0.4)])                         # completion unit -> record writer: the record

    # crossings of IAU's edge
    path([(X2, 22), (X2, R1[0] - 0.4)], color=G_DARK, dash="2.2,1.6", lw=1.0)
    path([(X3, 20.2), (X3, R1[0] - 0.4)], color=ACCENT, lw=1.1)
    path([(mid(REC), R1[0]), (mid(REC), 20.4)], color=ACCENT, lw=1.1)
    path([(mid(DB), R3[1]), (mid(DB), 189.6)], color=ACCENT, dash="2.2,1.6", lw=1.0)
    path([(mid(RSP), R3[1]), (mid(RSP), 189.6)], color=G_DARK, lw=1.0)   # the SSD reads its commands
    path([(mid(CPL), 190), (mid(CPL), R3[1] + 0.4)], color=G_DARK, lw=1.0)

if __name__ == "__main__":
    render("iau_internals", VW, VH, internals, print_w=252)   # 252 pt = IEEE column width
