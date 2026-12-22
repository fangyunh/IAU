#!/usr/bin/env python3
"""
Evaluation figures (paper Section 4), in the style of Figure 1 (plot_cycle_breakdown.py).

eval_depth: IOPS per core of native SPDK (arm S0nd) and IAU (arm TSd) against queue depth per SSD (32-128;
    256 left out, its IAU runs are refusal-limited, project note 2026-12-21), one core, BigANN trace, four emulated SSDs (fxd ledger results/realcore/fxd_stage/ledger.csv, medians of 5,
    c6620 er063 pinned at 2.1 GHz; the same runs as Figure 1's stage bars). IAU values are lower bounds:
    the stand-in thread is busy 1.0 at depth 32-128, 0.90 at 256 and 0.72 at 512 (fxd_stage.md).
eval_speedup and eval_scaling (Figure 5 (a) and (b), side by side as two subfloats inside ONE column; both are
    1.7 x 1.45 in, drawn with 6.5-7 pt text so they print at about full size, with the same bottom and top margins
    and saved without a tight bounding box so their x-axes line up):
    (a) IOPS per core of IAU over native SPDK per workload (BigANN from the fxd depth-128 runs, as Figure 4,
    which carry stage profiling; the other rows from fx, results/realcore/fx_table.csv, er037 pinned at 2.1 GHz; four SSDs per core, depth 128, no compute); "≥" marks lower bounds (the IAU
    stand-in thread saturates at zero compute); (b) total IOPS against application cores at zero compute
    (BigANN trace, four SSDs per core; results/realcore/fx_scaling.csv). The compute rows (fx_comp) are left
    out: their IAU runs starved half the SSDs (driver retry order, plan 2026-12-21-iau2-retry-fix.md).

Usage: python3 scripts/plot/plot_eval.py   (writes figures/eval_depth.*, figures/eval_speedup.*, figures/eval_scaling.*)
"""

from __future__ import annotations

import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from plot_cycle_breakdown import ACCENT, DEPTHS, GREY_LIGHT, GREY_MEDIUM, SHOWN, configure_style

ROOT = Path(__file__).resolve().parents[2]
TEXT = "#222222"

# Figure 5a rows: (label, fx_table dir, cell, lower bound)
WORKLOADS = [
    ("BigANN reads",      "fx_head", "nzq4d128",   True),
    ("Random reads",      "fx_wr",   "nzq4d128rd", True),
    ("Random writes",     "fx_wr",   "nzq4d128wr", True),
    ("70/30 read/write",  "fx_wr",   "nzq4d128mx", True),
]


def save(fig, name: str, tight: bool = True) -> None:
    for ext, kw in ((".pdf", {}), (".png", {"dpi": 300})):
        p = ROOT / "figures" / (name + ext)
        fig.savefig(p, **(dict(bbox_inches="tight", pad_inches=0.04) if tight else {}), **kw)
        print(f"wrote {p}")
    plt.close(fig)


def fxd_runs() -> dict:
    """(arm, depth) -> IOPS per core in millions, one per repeat (fxd ledger, the runs behind Figures 1 and 4)."""
    runs = {}
    with open(ROOT / "results/realcore/fxd_stage/ledger.csv", newline="") as f:
        for r in csv.DictReader(f):
            arm, cell = Path(r["run_dir"]).parent.name.split("_")[2:4]          # fxd_stage_<arm>_nzq4d<qd>
            runs.setdefault((arm, int(cell[len("nzq4d"):])), []).append(float(r["iops"]) / 1e6)
    return runs


def depth() -> None:
    """IOPS per core against queue depth per SSD (fxd ledger, median of 5 per arm and depth)."""
    runs = fxd_runs()
    depths = DEPTHS[:SHOWN - 1]                                                 # 32-128 (Figure 1 also shows 256)
    nat = np.array([np.median(runs[("S0nd", d)]) for d in depths])
    iau = np.array([np.median(runs[("TSd", d)]) for d in depths])
    # fxd_stage.md throughput row: 8.43 8.89 8.22 and 11.81 15.87 16.06 MIOPS
    assert depths == [32, 64, 128] and np.allclose(nat, [8.43, 8.89, 8.22], atol=0.06) and \
        np.allclose(iau, [11.81, 15.87, 16.06], atol=0.06), (nat, iau)
    fig, ax = plt.subplots(figsize=(3.4, 2.2))
    x, w = np.arange(len(depths)), 0.36
    ax.bar(x - w / 2, nat, w, color=GREY_LIGHT, edgecolor="black", linewidth=0.6, label="Native SPDK")
    ax.bar(x + w / 2, iau, w, color=ACCENT, edgecolor="black", linewidth=0.6, label="IAU")
    ratio = iau / nat
    assert np.allclose(ratio, [1.40, 1.79, 1.95], atol=0.006), ratio             # as quoted in Section 4.2
    for xi, v, r in zip(x, iau, ratio):                                          # IAU over native SPDK
        ax.text(xi + w / 2, v + 0.3, f"{r:.2f}$\\times$", ha="center", va="bottom", fontsize=7.5, color=TEXT)
    ax.set_xticks(x)
    ax.set_xticklabels([str(d) for d in depths])
    ax.set_xlabel("Queue depth per SSD", labelpad=2)
    ax.set_ylabel("IOPS per core (millions)")
    ax.set_ylim(0, 20.5)
    ax.yaxis.grid(True, linestyle=":", linewidth=0.5, color="#cccccc")
    ax.set_axisbelow(True)
    ax.legend(loc="upper left", frameon=False, ncol=2, handlelength=1.4, columnspacing=1.0, borderaxespad=0.1)
    save(fig, "eval_depth")


def fx_ratios(rows):
    iops = {}
    with open(ROOT / "results/realcore/fx_table.csv", newline="") as f:
        for r in csv.DictReader(f):
            iops[(r["dir"], r["cell"], r["arm"])] = float(r["iops_core"])
    return [iops[(d, c, "TSd")] / iops[(d, c, "S0nd")] for _, d, c, _ in rows]


PAIR_SIZE = (1.7, 1.45)                    # Figure 5 (a) and (b): half a column each, same bottom and top margins
PAIR_BOTTOM, PAIR_TOP = 0.25, 0.97
SMALL = {"font.size": 6.5, "axes.labelsize": 7, "xtick.labelsize": 6.5, "ytick.labelsize": 6.5,
         "legend.fontsize": 6.5, "axes.linewidth": 0.6, "xtick.major.width": 0.6, "ytick.major.width": 0.6,
         "xtick.major.size": 2.5, "ytick.major.size": 2.5}


def speedup() -> None:
    rw = fx_ratios(WORKLOADS)
    assert abs(rw[0] - 1.912) < 0.002, rw
    # BigANN bar from the fxd runs, so it matches Figure 4 at depth 128 (user, 2026-12-21); the other rows stay fx
    runs = fxd_runs()
    rw[0] = np.median(runs[("TSd", 128)]) / np.median(runs[("S0nd", 128)])
    assert abs(rw[0] - 1.954) < 0.003, rw
    plt.rcParams.update(SMALL)
    fig, a = plt.subplots(figsize=PAIR_SIZE)
    fig.subplots_adjust(left=0.335, right=0.98, bottom=PAIR_BOTTOM, top=PAIR_TOP)
    y = -np.arange(len(WORKLOADS), dtype=float)
    for yi, row, v in zip(y, WORKLOADS, rw):
        a.barh(yi, v - 1, left=1, height=0.62, color=ACCENT, edgecolor="black", linewidth=0.5)
        a.text(v + 0.03, yi, ("$\\geq$" if row[3] else "") + f"{v:.2f}$\\times$", va="center", fontsize=6,
               color=TEXT)
    a.set_yticks(y)
    a.set_yticklabels([r[0].replace(" ", "\n", 1) for r in WORKLOADS], linespacing=0.95)   # two lines each
    a.axvline(1.0, color="black", linewidth=0.6)
    a.set_xlim(1.0, 2.45)
    a.set_xticks([1.0, 1.5, 2.0])
    a.set_ylim(y[-1] - 0.6, 0.6)
    a.set_xlabel("IAU / native SPDK", labelpad=2)
    a.xaxis.grid(True, linestyle=":", linewidth=0.5, color="#cccccc")
    a.set_axisbelow(True)
    save(fig, "eval_speedup", tight=False)


def scaling() -> None:
    k, nat, iau = [], [], []
    with open(ROOT / "results/realcore/fx_scaling.csv", newline="") as f:
        for r in csv.DictReader(f):
            if r["cell"] == "nzq4d128":
                (nat if r["arm"] == "S0nd" else iau).append(int(r["k"]) * float(r["iops_core"]))
                if r["arm"] == "S0nd":
                    k.append(int(r["k"]))
    assert k == [1, 2, 3, 4, 8] and abs(iau[-1] - 130.0) < 0.1, (k, iau)
    plt.rcParams.update(SMALL)
    fig, b = plt.subplots(figsize=PAIR_SIZE)
    fig.subplots_adjust(left=0.27, right=0.96, bottom=PAIR_BOTTOM, top=PAIR_TOP)
    b.plot(k, nat, color=GREY_MEDIUM, linewidth=1.1, marker="o", markersize=3, markeredgecolor="black",
           markeredgewidth=0.4, markerfacecolor=GREY_LIGHT, label="Native SPDK")
    b.plot(k, iau, color=ACCENT, linewidth=1.1, marker="s", markersize=3, markeredgecolor="black",
           markeredgewidth=0.4, label="IAU")
    b.set_xticks(k)
    b.set_xlim(0.6, 8.4)
    b.set_ylim(0, 145)
    b.legend(loc="upper left", frameon=False, handlelength=1.5, handletextpad=0.4, borderaxespad=0.1)
    b.set_xlabel("Application cores", labelpad=2)
    b.set_ylabel("Total IOPS (millions)")
    b.yaxis.grid(True, linestyle=":", linewidth=0.5, color="#cccccc")
    b.set_axisbelow(True)
    save(fig, "eval_scaling", tight=False)


if __name__ == "__main__":
    configure_style()
    depth()
    speedup()
    scaling()
