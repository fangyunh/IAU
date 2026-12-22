#!/usr/bin/env python3
"""
Per-I/O cost breakdown of native SPDK and IAU across queue depth (paper Figure 1).

Two stacked bars per queue depth per SSD (32 to 256; 512 is loaded and checked, not drawn): native SPDK (arm S0nd)
and IAU (arm TSd, the IAU driver with the IAU stand-in) cycles per I/O on one
5th-generation Xeon core pinned at 2.1 GHz, issuing the 4 KB reads of the
DiskANN BigANN trace to four emulated SSDs. For IAU the stage probes sit in the
IAU driver ("SQE write" is its descriptor write); at depth 32 its polling and
loop include idle waiting for the stand-in, which is saturated (fxd_stage.md). The IAU bar of each pair
(right) has a strong blue frame; a key above the plot names the two arms.
Stages are stacked bottom to top in I/O lifecycle order; the per-poll stages
(doorbells, completion polling) are in blue, the per-command stages in grey,
and spdk_nvme_perf's own work on top.

Data: results/realcore/fxd_stage_groups.csv (column cyc_med = median of 5
repeats), produced from results/realcore/fxd_stage by stage_cycles.py; report
docs/superpowers/iau2/fxd/reports/fxd_stage.md. The perf main loop (0.2-0.6
cycles per I/O) is folded into the application segment.

Usage
-----
    python3 scripts/plot/plot_cycle_breakdown.py
    # writes figures/cycle_breakdown.pdf and figures/cycle_breakdown.png
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import numpy as np


DEPTHS = [32, 64, 128, 256, 512]
SHOWN = 4                                       # Figure 1 draws depths 32-256

# (legend label, csv groups summed, color, hatch), bottom to top.
GREY_DARK    = "#3f3f3f"
GREY_MEDIUM  = "#707070"
GREY_LIGHT   = "#a8a8a8"
GREY_LIGHTER = "#cccccc"
ACCENT       = "#2b5f8a"
ACCENT_LIGHT = "#8fb3d1"
IAU_FRAME    = "#1565c0"   # strong blue: as dark as ACCENT but far more saturated, so it reads apart from the stage blues

STAGES = [
    ("Request setup",          ["request setup"],         GREY_DARK,    "////"),
    ("Command preparation",    ["command construction"],  GREY_MEDIUM,  "\\\\\\\\"),
    ("Command ID assignment",  ["CID"],                   GREY_LIGHT,   ""),
    ("SQE write",              ["SQE write"],             GREY_MEDIUM,  "xxxx"),
    ("SQ + CQ doorbells",      ["doorbells"],             ACCENT,       ""),
    ("Completion polling",     ["completion detection"],  ACCENT_LIGHT, ""),
    ("CQE parsing + callback", ["completion processing"], GREY_LIGHTER, ".."),
    ("Application",               ["app", "loop"],           "white",      ""),
]


def load(csv_path: Path, arm: str = "S0nd") -> np.ndarray:
    """Return a (stage, depth) array of median cycles per I/O."""
    cyc = {}
    with open(csv_path, newline="") as f:
        for r in csv.DictReader(f):
            if r["arm"] == arm:
                cyc[(r["group"], int(r["qd"]))] = float(r["cyc_med"])
    return np.array([[sum(cyc[(g, d)] for g in groups) for d in DEPTHS]
                     for _, groups, _, _ in STAGES])


def configure_style() -> None:
    plt.rcParams.update({
        "font.family": "serif",
        "font.serif": ["Times New Roman", "Times", "DejaVu Serif"],
        "font.size": 9,
        "axes.labelsize": 9,
        "axes.titlesize": 10,
        "xtick.labelsize": 9,
        "ytick.labelsize": 8,
        "legend.fontsize": 7.5,
        "axes.linewidth": 0.8,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "xtick.major.width": 0.8,
        "ytick.major.width": 0.8,
        "xtick.direction": "out",
        "ytick.direction": "out",
        "pdf.fonttype": 42,
        "ps.fonttype": 42,
    })


def plot(arms: list, out_prefix: Path) -> None:
    configure_style()
    arms = [a[:, :SHOWN] for a in arms]
    x = np.arange(SHOWN)
    width, off = 0.38, 0.23                       # two bars per depth: native left, IAU right

    fig = plt.figure(figsize=(3.4, 3.45))
    ax = fig.add_axes([0.17, 0.34, 0.80, 0.57])
    tops = []
    for data, dx in zip(arms, (-off, off)):
        bottoms = np.zeros(SHOWN)
        for (label, _, color, hatch), row in zip(STAGES, data):
            ax.bar(x + dx, row, width, bottom=bottoms, color=color, edgecolor="black",
                   linewidth=0.6, hatch=hatch, label=label if dx < 0 else None)
            bottoms += row
        tops.append(bottoms)
    ax.bar(x + off, tops[1], width, fill=False, edgecolor=IAU_FRAME, linewidth=2.8)   # IAU frame
    bottoms = np.maximum(*tops)

    ax.set_xticks(x)
    ax.set_xticklabels([str(d) for d in DEPTHS[:SHOWN]])
    ax.set_xlim(x[0] - 0.6, x[-1] + 0.6)
    ax.set_xlabel("Queue depth per SSD", labelpad=2)
    ax.set_ylabel("Cycles per I/O")
    ax.set_ylim(0, bottoms.max() * 1.06)
    ax.yaxis.grid(True, linestyle=":", linewidth=0.5, color="#cccccc")
    ax.set_axisbelow(True)

    fig.legend([Patch(facecolor="white", edgecolor="black", linewidth=0.6),
                Patch(facecolor="white", edgecolor=IAU_FRAME, linewidth=2.8)],
               ["Native SPDK", "IAU"], loc="lower center", bbox_to_anchor=(0.57, 0.915),
               frameon=False, ncol=2, handlelength=1.6, handletextpad=0.5, columnspacing=1.5, borderaxespad=0.0)
    handles, labels = ax.get_legend_handles_labels()
    # Column-major fill: stages 1-4 left, 5-7 and Application right.
    fig.legend(handles, labels, loc="upper center", bbox_to_anchor=(0.55, 0.235),
               frameon=False, ncol=2, handlelength=1.6, handletextpad=0.5,
               columnspacing=1.0, borderaxespad=0.0)

    out_prefix.parent.mkdir(parents=True, exist_ok=True)
    for ext, kw in ((".pdf", {}), (".png", {"dpi": 300})):
        path = out_prefix.with_suffix(ext)
        fig.savefig(path, bbox_inches="tight", pad_inches=0.05, **kw)
        print(f"wrote {path}")
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", default="results/realcore/fxd_stage_groups.csv")
    parser.add_argument("--out", default="figures/cycle_breakdown",
                        help="output path prefix without extension")
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parents[2]
    data = load(repo_root / args.data)
    iau = load(repo_root / args.data, "TSd")
    assert np.allclose(iau.sum(axis=0), [176.7, 131.4, 129.9, 157.6, 213.6], atol=1.0), iau.sum(axis=0)
    totals = data.sum(axis=0)
    driver = data[:-1].sum(axis=0)
    # Self-check against the fxd report (D5 table); a bar is a sum of stage
    # medians, the report total a median of sums, so they differ by < 1 cycle.
    assert np.allclose(totals, [245.9, 233.3, 251.8, 272.8, 272.6], atol=1.0), totals
    assert np.allclose(driver, [179.5, 167.7, 185.3, 208.2, 207.2], atol=1.0), driver
    for d, t, dr in zip(DEPTHS, totals, driver):
        print(f"depth {d}: total {t:.1f} cycles/IO, driver {dr:.1f} ({100 * dr / t:.1f} %)")
    plot([data, iau], (repo_root / args.out).resolve())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
