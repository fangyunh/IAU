#!/usr/bin/env python3
"""Repro of the IAU2 RTL results table (plan Task 29, S6.15), called as run_regress.sh --repro list|<id>|<group>|all [--from-results].

Every row of docs/superpowers/iau2/rtl/RESULTS.md is one id = one number. Its group is the step that produced it (perf bench,
scenario runs, STA on the stored netlist, STA power on the stored VCD, synthesis, gate replay, regression, exhaustive search,
mutation set); one rerun of a group serves all of its ids. Layers: synthesis makes the netlist that STA times, the gate replay
makes the VCD that the power STA reads; an id reruns its own layer on the stored input of the layer below.
  list            one REPRO_GROUP line per group (estimated wall s, what, then "cmd:" and the commands to the end of the line)
                  and one REPRO_ID line per id
  <id|group|all>  rerun each group named once (outputs under results/iau_rtl/repro/ and results/iau_rtl/syn/repro_*, each
                  group's outputs removed first; the stored results are never written), then extract:
                  REPRO <id> <value> <unit> source=<file>[,<file>] and REPRO_CMP <id> stored=<value> same|DIFF
                  (REPRO_CMP <id> parameter for a build parameter that a passing scenario asserts: a rerun cannot differ;
                  REPRO_CMP <id> stored=<value> varies for a count that depends on thread timing in the run: shown, not compared)
  --from-results  extract from the stored result files only (no run)
Last line REPRO DONE ids=<n> failed=<f> diff=<d>; exit 1 if an id failed (missing file or line, failed run) or differed;
the guard's code (64 off CPUs 8-15, 75 beside a campaign) if it refuses a rerun.
"""
import csv
import os
import re
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "../.."))
sys.path.insert(0, os.path.join(REPO, "rtl/iau/perf"))
import summarize  # noqa: E402  (PERF line parser and cores-served rule of the bench)

R = "results/iau_rtl"
RP = R + "/repro"
TB = ".build/iau_rtl/sim/repro/tile_tb"
BUILD_TB = "bash rtl/iau/sim/build.sh --build must --out .build/iau_rtl/sim/repro"
# Gate 5 (reports/gate5_regress.md), copied out of .build so a clean-up there keeps --from-results working: run 1 (0c5d0efb --full
# --clean-tree) = .build/iau_rtl/gate5_full.log and its export's results/iau_rtl/sim/regress_*_s1.log; run 2 (ddd60f37 --cov-only)
# = its export's results/iau_rtl/sim/cov/must.report.txt (run 1's coverage report failed on stale exclusion lines)
G5 = R + "/gate5/run1_0c5d0efb"
G5COV = R + "/gate5/run2_ddd60f37/must.report.txt"
BANKS = R + "/lib/bank_table.csv"   # SRAM bank .lib areas (name, area_um2), so area() needs no kit under .build

CPIO_NOMINAL = 2.0       # CP-1 vplan reference rate: clock / 2 cycles per IO
UTIL = 0.65              # logic footprint utilization (D-010 B6 assumption)
AREA_BUDGET_MM2 = 1.00   # D-010 B3 tile area bound
POWER_BUDGET_W = 0.80    # D-010 B5 tile power bound at full load

GROUPS = {}   # name -> (estimated wall s, [shell commands], what)
IDS = {}      # id -> (group, unit, [(stored path, rerun path or None)], fn(*paths) -> str)
PARAMS = set()   # ids whose value is a build parameter that a passing scenario asserts: printed, never compared
RUNDEP = {"ver_replay_records"}   # value depends on thread timing in the run (captured threaded streams, D-RC-9 pt_out drop count): printed, never compared


def group(name, est, what, out, *cmds):
    """out: the group's repro outputs; the first command removes them, so a step that exits 0 without writing leaves no stale file."""
    GROUPS[name] = (est, [f"rm -rf {' '.join(out)}", *cmds], what)


def rid(i, g, unit, files, fn):
    assert i not in IDS and g in GROUPS and " " not in unit, i
    IDS[i] = (g, unit, files, fn)


class Miss(Exception):
    pass


def text(path):
    if not os.path.isfile(path):
        raise Miss(f"no file {path}")
    with open(path, errors="replace") as fh:
        return fh.read()


def grab(path, pat):
    m = re.search(pat, text(path), re.M)
    if not m:
        raise Miss(f"{path}: no match for {pat}")
    return m.group(1)


# ---- extractors
def perf(path):
    pts = [summarize.parse(x) for x in text(path).splitlines() if x.startswith("PERF kind=")]
    if not pts or pts[-1].get("ok") != 1 or pts[-1].get("sb_errors") != 0:
        raise Miss(f"{path}: no finished PERF line with sb_errors=0")
    return pts[-1]


def served(root, f, d):
    """CP-2 cores served (summarize.served: largest k with 1..k all passing) at clock f and demand d."""
    _, pts, _, _ = summarize.load(root)
    g = [p for p in pts if p["kind"] == "cp2" and p["f"] == f and p["d"] == d]
    if not g:
        raise Miss(f"{root}: no cp2 point at f={f} d={d}")
    return str(summarize.served(g))


def sta(path):
    t = text(path)
    s = {}
    for k, pat in (("wns", r"^worst slack max (\S+)"), ("whs", r"^worst slack min (\S+)")):
        m = re.search(pat, t, re.M)
        if not m:
            raise Miss(f"{path}: no '{pat}'")
        s[k] = float(m.group(1))
    for m in re.finditer(r"^group (reg2reg|in2reg|reg2out) (\S+)", t, re.M):
        s[m.group(1)] = float(m.group(2))
    m = re.search(r"^Endpoint: (\S+)", t, re.M)   # first report_checks: the worst setup path
    s["end"] = m.group(1) if m else None
    return s


def ps(v):
    return f"{v:+.2f}"


def area(path):
    """area.rpt of run_syn.sh: Chip area (exact), flop rows, bank rows; macro area = count x bank .lib area (as run_syn.sh)."""
    t = text(path)
    lib = {r["name"]: float(r["area_um2"]) for r in csv.DictReader(text(BANKS).splitlines())}
    a = {"chip": float(grab(path, r"Chip area for module .*: ([0-9.]+)")),
         "seq": float(grab(path, r"used for sequential elements: ([0-9.]+)")),
         "flops": sum(int(n) for n, c in re.findall(r"^\s+(\d+)\s+\S+\s+(DFF\S+)$", t, re.M)), "macros": 0, "macro_um2": 0.0,
         "bits": 0}
    for n, b in re.findall(r"^\s+(\d+)\s+\S+\s+(srambank_\S+)$", t, re.M):
        ar = lib[b]
        d, w = re.match(r"srambank_(\d+)x4x(\d+)_6t122", b).groups()
        a["macros"] += int(n)
        a["macro_um2"] += int(n) * ar
        a["bits"] += int(n) * int(d) * 4 * int(w)
    if not a["macros"] or not a["flops"]:
        raise Miss(f"{path}: no bank or flop rows")
    a["cells"] = a["chip"] - a["macro_um2"]   # exact; the SYN line sums the 3-digit rows of stat
    a["fp_mm2"] = a["cells"] / UTIL / 1e6
    a["mem_mm2"] = a["macro_um2"] / 1e6
    a["tile_mm2"] = a["fp_mm2"] + a["mem_mm2"]
    a["MB"] = a["bits"] / 8 / 1e6
    return a


W_PER_MB = 0.2          # D-010 B5 memory estimate (UpDown)
FULL = 1 / CPIO_NOMINAL  # IO per cycle at full load
# gate6.md's T26 stimulus figure, kept as the scale divisor; it counts record-line writes per cycle, while the recording carried at
# least 0.267 IO per cycle (RESULTS.md K9), so the FULL / STIM rows are over-estimates (upper rows), not measurements
STIM = 0.115


def power(path):
    t = text(path)
    rows = {g: float(v) for g, v in re.findall(r"^(Sequential|Combinational|Macro|Total)\s+\S+\s+\S+\s+\S+\s+(\S+)", t, re.M)}
    if "Sequential" not in rows or "Combinational" not in rows:
        raise Miss(f"{path}: no power group rows")
    sec = re.search(r"== activity(.*?)== power", t, re.S)
    v = re.search(r"^\s*vcd\s+(\d+)", sec.group(1), re.M) if sec else None
    u = re.search(r"^\s*unannotated\s+(\d+)", sec.group(1), re.M) if sec else None
    rows["annot"] = 100.0 * int(v.group(1)) / (int(v.group(1)) + int(u.group(1))) if v and u else None
    rows["logic"] = rows["Sequential"] + rows["Combinational"]
    return rows


def scen(path, name):
    t = text(path)
    if not re.search(rf"^SCEN PASS {name} seed=1 .*sb_errors=0", t, re.M):
        raise Miss(f"{path}: no SCEN PASS {name}")
    return t


def bparam(k):
    return grab("rtl/iau/sim/build.sh", rf"must\) bparams=\"[^\"]*\b{k}=(\d+)")


EXH_PASS = r"^EXH PASS {conf} .*violations=0 deadlocks=0 purposes=(\d+)/(\d+)$"   # summary.txt verdict: purposes reached/all
EXH_ROUND = r"^EXH {conf} round depth={depth} states=(\d+) "                       # distinct states at that complete depth


def exh(path, conf, depth):
    t = text(path)
    m = re.search(EXH_PASS.format(conf=conf), t, re.M)
    if not m or m.group(1) != m.group(2):
        raise Miss(f"{path}: no EXH PASS {conf} with 0 violations, 0 deadlocks and every purpose reached")
    return grab(path, EXH_ROUND.format(conf=conf, depth=depth))


def mut(path):
    rows = [x.split() for x in text(path).splitlines() if x.strip()]
    return {"n": len(rows), "killed": sum(r[4] == "killed_by" for r in rows), "equiv": sum(r[4] == "EQUIV" for r in rows),
            "surv": sum(r[4] == "SURVIVED" for r in rows)}


def gate(path, run):
    return grab(path, rf"^GATE PASS {run} cycles=(\d+) mismatches=0 x_outputs=0$")


# ---- groups and ids
def perf_group(kind, est, clocks):
    group(f"perf_{kind}", est, f"perf bench {kind} at {clocks} MHz (tile_tb --mode perf, must build)", [f"{RP}/perf/{kind}"],
          BUILD_TB, f"{TB} --mode perf --perf {kind} --clock-mhz {clocks} --out-dir {RP}/perf")


# est_wall_s of the cheap groups: measured 2026-12-01 beside each other on CPUs 8-15, rounded up
perf_group("cp1", 200, "300,500,1000")
perf_group("cp2", 200, "300")
perf_group("cp4", 100, "300")
perf_group("pf6", 100, "300")


def pf(kind, name):
    return [(f"{R}/sim/perf/{kind}/{name}.log", f"{RP}/perf/{kind}/{name}.log")]


def cp1(var, f, hold=128):
    return pf("cp1", f"cp1_{var}_f{f}_d0_k16_h{hold}")


for f in (300, 500, 1000):
    rid(f"cp1_cpio_{f}", "perf_cp1", "cycles/IO", cp1("read", f), lambda p: f"{perf(p)['cpio']:.3f}")
rid("cp1_miops_300", "perf_cp1", "MIOPS", cp1("read", 300), lambda p: f"{perf(p)['miops']:.1f}")
rid("cp1_w50_cpio_300", "perf_cp1", "cycles/IO", cp1("w50", 300), lambda p: f"{perf(p)['cpio']:.3f}")
rid("cp1_h0_cpio_300", "perf_cp1", "cycles/IO", cp1("h0", 300, 0), lambda p: f"{perf(p)['cpio']:.3f}")
for var in ("err1", "tmin"):
    rid(f"cp1_{var}_cpio_300", "perf_cp1", "cycles/IO", cp1(var, 300), lambda p: f"{perf(p)['cpio']:.3f}")
    rid(f"cp1_{var}_miops_300", "perf_cp1", "MIOPS", cp1(var, 300), lambda p: f"{perf(p)['miops']:.1f}")
    for f in (300, 500):
        rid(f"cp1_{var}_dev_{f}", "perf_cp1", "%", cp1(var, f), lambda p: f"{(CPIO_NOMINAL / perf(p)['cpio'] - 1) * 100:+.1f}")
for d in (4.73, 15.0, 17.7, 32.2):
    rid(f"cp2_cores_300_d{d:g}", "perf_cp2", "cores", [(f"{R}/sim/perf", f"{RP}/perf")], lambda p, d=d: served(p, 300.0, d))
CP4 = pf("cp4", "cp4_read_f300_d0_k16_h128")
rid("cp4_peak_slots", "perf_cp4", "slots", CP4, lambda p: f"{int(perf(p)['peak_slots'])}")
rid("cp4_cpio", "perf_cp4", "cycles/IO", CP4, lambda p: f"{perf(p)['cpio']:.3f}")
rid("cp4_busy0", "perf_cp4", "records", CP4, lambda p: f"{int(perf(p)['busy0'])}")
PF6, PF6H = pf("pf6", "pf6_read_f300_d0_k1_h0"), pf("pf6", "pf6_read_f300_d0_k1_h128")
for s in (1, 2, 3, 4):
    rid(f"pf6_s{s}", "perf_pf6", "cycles", PF6, lambda p, s=s: f"{int(perf(p)[f's{s}_med'])}")
rid("pf6_sum", "perf_pf6", "cycles", PF6, lambda p: f"{int(perf(p)['sum_med'])}")
rid("pf6_sum_h128", "perf_pf6", "cycles", PF6H, lambda p: f"{int(perf(p)['sum_med'])}")
rid("pf6_ns_300", "perf_pf6", "ns", PF6, lambda p: f"{perf(p)['sum_med'] / perf(p)['f'] * 1e3:.1f}")
rid("pf6_fetch_ns_300", "perf_pf6", "ns", PF6, lambda p: f"{(perf(p)['sum_med'] + perf(p)['hop_fetch_med']) / perf(p)['f'] * 1e3:.1f}")

SCENS = ("cp3_cp5", "cp4_full", "f10_exhaust")
group("scen", 200, "directed scenarios cp3_cp5, cp4_full, f10_exhaust, seed 1 (tile_tb --mode scen, must build)", [f"{RP}/scen"],
      BUILD_TB, f"mkdir -p {RP}/scen",
      *[f"{TB} --mode scen --scen {n} --seed 1 > {RP}/scen/regress_{n}_s1.log 2>&1" for n in SCENS])


def sc(n):
    return [(f"{G5}/regress_{n}_s1.log", f"{RP}/scen/regress_{n}_s1.log"), ("rtl/iau/sim/build.sh", None)]


def passed(name, then):
    """The scenario passed in log p, then the value: a must-build parameter that the scenario asserts, or a count of its run."""
    return lambda p, b: (scen(p, name), then(p))[1]


rid("cp3_cores", "scen", "cores", sc("cp3_cp5"), passed("cp3_cp5", lambda p: bparam("CORES")))
rid("cp5_queues", "scen", "queues", sc("cp3_cp5"), passed("cp3_cp5", lambda p: bparam("NQ")))
# cp4_full passes only with peak (commands read - completions posted) == SLOTS (scen_d.cpp c4_run); its log prints no peak
rid("cp4_slots_in_flight", "scen", "slots", sc("cp4_full"), passed("cp4_full", lambda p: bparam("SLOTS")))
rid("cp6_f10_exhaust", "scen", "verdict", sc("f10_exhaust"), passed("f10_exhaust", lambda p: "PASS"))
PARAMS.update(("cp3_cores", "cp5_queues", "cp4_slots_in_flight"))

STA_RUNS = {"must_3333": "tt ss", "must_2000": "tt ss", "must_1000": "tt ss ff", "goal_3333": "tt ss", "goal_2000": "tt ss",
            "goal_1000": "tt"}


def linked(tag, kind):
    """A repro tag whose netlist.v is a symlink to the stored one (run_sta.sh reads results/iau_rtl/syn/<tag>/netlist.v)."""
    d = f"{R}/syn/repro_{kind}_{tag}"
    return d, [f"mkdir -p {d}", f"ln -sfn ../{tag}/netlist.v {d}/netlist.v"]


for tag, corners in STA_RUNS.items():
    d, pre = linked(tag, "sta")
    per = int(tag.split("_")[1])
    par = ("pids=(); for c in " + corners + f"; do bash rtl/iau/syn/run_sta.sh --tag repro_sta_{tag} --corner $c --period {per} "
           "> /dev/null & pids+=($!); done; rc=0; for p in \"${pids[@]}\"; do wait $p || rc=1; done; exit $rc")
    group(f"sta_{tag}", 450 if tag.startswith("goal") else 300, f"OpenSTA on the stored {tag} netlist, corners {corners}", [d], *pre,
          par)
    for c in corners.split():
        files = [(f"{R}/syn/{tag}/sta_{c}.log", f"{d}/sta_{c}.log")]
        rid(f"wns_{tag}_{c}", f"sta_{tag}", "ps", files, lambda p: ps(sta(p)["wns"]))
        if tag == "must_3333" or (tag, c) == ("must_1000", "ff"):
            rid(f"whs_{tag}_{c}", f"sta_{tag}", "ps", files, lambda p: ps(sta(p)["whs"]))
for g in ("reg2reg", "in2reg", "reg2out"):
    rid(f"{g}_must_3333_tt", "sta_must_3333", "ps", [(f"{R}/syn/must_3333/sta_tt.log", f"{R}/syn/repro_sta_must_3333/sta_tt.log")],
        lambda p, g=g: ps(sta(p)[g]))
rid("crit_end_must_3333_tt", "sta_must_3333", "endpoint", [(f"{R}/syn/must_3333/sta_tt.log", f"{R}/syn/repro_sta_must_3333/sta_tt.log")],
    lambda p: sta(p)["end"] or "")

pd, pre = linked("must_3333", "pow")
group("power_must_3333", 400, "OpenSTA report_power on the stored must_3333 netlist with the stored T26 VCD (cycles 15,000-20,000)",
      [pd], *pre, f"bash rtl/iau/syn/run_sta.sh --tag repro_pow_must_3333 --corner tt --period 3333 "
      f"--vcd {R}/gate/must_3333/perf.vcd --scope tb/dut > /dev/null")
POW = [(f"{R}/syn/must_3333/power_tt.log", f"{pd}/power_tt.log")]
POWA = POW + [(f"{R}/syn/must_3333/area.rpt", None)]
rid("pwr_annot_pct", "power_must_3333", "%", POW, lambda p: f"{power(p)['annot']:.2f}")
rid("pwr_logic_w", "power_must_3333", "W", POW, lambda p: f"{power(p)['logic']:.4f}")
rid("pwr_logic_full_upper_w", "power_must_3333", "W", POW, lambda p: f"{power(p)['logic'] * FULL / STIM:.4f}")
rid("pwr_total_w", "power_must_3333", "W", POWA, lambda p, a: f"{power(p)['logic'] + W_PER_MB * area(a)['MB']:.4f}")
rid("pwr_total_upper_w", "power_must_3333", "W", POWA,
    lambda p, a: f"{power(p)['logic'] * FULL / STIM + W_PER_MB * area(a)['MB']:.4f}")
rid("pwr_left_w", "power_must_3333", "W", POWA, lambda p, a: f"{POWER_BUDGET_W - power(p)['logic'] - W_PER_MB * area(a)['MB']:.4f}")
rid("pwr_left_upper_w", "power_must_3333", "W", POWA,
    lambda p, a: f"{POWER_BUDGET_W - power(p)['logic'] * FULL / STIM - W_PER_MB * area(a)['MB']:.4f}")

for b in ("must", "goal"):
    group(f"syn_{b}_3333", 6600 if b == "must" else 23400, f"Yosys synthesis of the {b} build at 3,333 ps (flat)",
          [f"{R}/syn/repro_syn_{b}_3333"],
          f"bash rtl/iau/syn/run_syn.sh --top iau2_tile --build {b} --period 3333 --tag repro_syn_{b}_3333")
    A = [(f"{R}/syn/{b}_3333/area.rpt", f"{R}/syn/repro_syn_{b}_3333/area.rpt")]
    p = "" if b == "must" else "goal_"
    rid(f"{p}area_cells_um2", f"syn_{b}_3333", "um2", A, lambda a: f"{area(a)['cells']:.2f}")
    rid(f"{p}area_macros_n", f"syn_{b}_3333", "macros", A, lambda a: f"{area(a)['macros']}")
    rid(f"{p}area_macros_um2", f"syn_{b}_3333", "um2", A, lambda a: f"{area(a)['macro_um2']:.2f}")
    rid(f"{p}area_chip_um2", f"syn_{b}_3333", "um2", A, lambda a: f"{area(a)['chip']:.2f}")
    rid(f"{p}area_flops_n", f"syn_{b}_3333", "flops", A, lambda a: f"{area(a)['flops']}")
    rid(f"{p}area_logic_fp_mm2", f"syn_{b}_3333", "mm2", A, lambda a: f"{area(a)['fp_mm2']:.4f}")
    rid(f"{p}area_mem_mm2", f"syn_{b}_3333", "mm2", A, lambda a: f"{area(a)['mem_mm2']:.4f}")
    rid(f"{p}area_tile_mm2", f"syn_{b}_3333", "mm2", A, lambda a: f"{area(a)['tile_mm2']:.4f}")
    rid(f"{p}mem_sram_bits", f"syn_{b}_3333", "bits", A, lambda a: f"{area(a)['bits']}")
    rid(f"{p}mem_sram_MB", f"syn_{b}_3333", "MB", A, lambda a: f"{area(a)['MB']:.4f}")
rid("area_seq_um2", "syn_must_3333", "um2", [(f"{R}/syn/must_3333/area.rpt", f"{R}/syn/repro_syn_must_3333/area.rpt")],
    lambda a: f"{area(a)['seq']:.2f}")
rid("area_left_mm2", "syn_must_3333", "mm2", [(f"{R}/syn/must_3333/area.rpt", f"{R}/syn/repro_syn_must_3333/area.rpt")],
    lambda a: f"{AREA_BUDGET_MM2 - area(a)['tile_mm2']:.4f}")
rid("mem_sram_MiB", "syn_must_3333", "MiB", [(f"{R}/syn/must_3333/area.rpt", f"{R}/syn/repro_syn_must_3333/area.rpt")],
    lambda a: f"{area(a)['bits'] / 8 / 2**20:.4f}")
rid("pwr_mem_est_w", "syn_must_3333", "W", [(f"{R}/syn/must_3333/area.rpt", f"{R}/syn/repro_syn_must_3333/area.rpt")],
    lambda a: f"{W_PER_MB * area(a)['MB']:.4f}")

gd, pre = linked("must_3333", "gate")
group("gate_must_3333", 8100, "record the T26 ports (smoke; cp1 at 1 GHz settings, L = 2 us, 20,000 cycles), then the 4-state gate "
      "replay of the stored must_3333 netlist (compile about 27 min, smoke about 38 min, perf about 68 min)",
      [f"{RP}/gate", gd, f"{R}/gate/repro_gate_must_3333"], BUILD_TB, f"mkdir -p {RP}/gate",
      f"{TB} --mode scen --scen smoke --dump {RP}/gate/smoke.ports > {RP}/gate/rec_smoke.out 2>&1",
      f"{TB} --mode ports --perf cp1 --clock-mhz 1000 --ssd-ns 2000 --cycles 20000 --dump {RP}/gate/perf.ports > {RP}/gate/rec_perf.out 2>&1",
      *pre, f"bash rtl/iau/syn/run_gate.sh --tag repro_gate_must_3333 --ports {RP}/gate/smoke.ports > {RP}/gate/run_3333_smoke.out 2>&1",
      f"bash rtl/iau/syn/run_gate.sh --tag repro_gate_must_3333 --ports {RP}/gate/perf.ports > {RP}/gate/run_3333_perf.out 2>&1")
rid("gate_smoke_3333", "gate_must_3333", "cycles", [(f"{R}/gate/run_3333_smoke_fix.out", f"{RP}/gate/run_3333_smoke.out")],
    lambda p: gate(p, "smoke"))
rid("gate_perf_3333", "gate_must_3333", "cycles", [(f"{R}/gate/run_3333_perf.out", f"{RP}/gate/run_3333_perf.out")],
    lambda p: gate(p, "perf"))

group("regress_full", 16200, "run_regress.sh --full --clean-tree on HEAD (Gate 5 V5.2: lint, unit, inj, tests, scenarios, rand 1-203, "
      "replay full, coverage); the tree under the exported paths must be clean",
      [f"{RP}/regress_full.log"], f"mkdir -p {RP}", f"bash rtl/iau/run_regress.sh --full --clean-tree > {RP}/regress_full.log 2>&1")
RG = [(f"{G5}/gate5_full.log", f"{RP}/regress_full.log")]
CV = [(G5COV, f"{RP}/regress_full.log")]
for i, unit, pat in (("ver_unit_passes", "runs", r"^unit all: (\d+) passes"), ("ver_inj_cases", "cases", r"^inj: INJ ALL PASS (\d+)"),
                     ("ver_scen_runs", "runs", r"^scenarios: (\d+) runs"), ("ver_rand_seeds", "seeds", r"^rand: (\d+ of \d+) seeds RAND PASS"),
                     ("ver_replay_traces", "traces", r"^replay \(full\): REPLAY PASS traces=(\d+) "),
                     ("ver_replay_records", "records", r"^replay \(full\): REPLAY PASS .*records=(\d+) "),
                     ("ver_replay_mismatches", "mismatches", r"^replay \(full\): REPLAY PASS .*mismatches=(\d+) ")):
    rid(i, "regress_full", unit, RG, lambda p, pat=pat: grab(p, pat).replace(" of ", "/"))
for i, unit, pat in (("ver_cov_line", "lines", r"^LINE lines \S+ \S+ %; after exclusions (\d+/\d+) "),
                     ("ver_cov_line_raw", "lines", r"^LINE lines (\d+/\d+) "),
                     ("ver_cov_block", "points", r"^BLOCK points \S+ \S+ %; after exclusions (\d+/\d+) "),
                     ("ver_cov_toggle_ctl", "bits", r"^TOGGLE control bits \S+ \S+ %; after exclusions (\d+/\d+) "),
                     ("ver_cov_cover", "points", r"^COVER points (\d+/\d+) hit")):
    rid(i, "regress_full", unit, CV, lambda p, pat=pat: grab(p, pat))

EXH = {"E1": (13, 4251), "E1b": (13, 2818), "E2": (12, 3118), "E3": (11, 1806), "E4": (10, 6660), "E5": (10, 2418), "E6": (11, 3843)}
for c, (dep, wall) in EXH.items():
    # one build dir per config: the seven groups run in parallel, and a shared dir races (cp onto a running exh binary)
    group(f"exh_{c}", wall + 600, f"exhaustive small build, config {c}, to depth {dep} (no time stop; wall from T23 at 7 in parallel)",
          [f"{RP}/exh/{c}"], f"bash rtl/iau/exh/build.sh --out .build/iau_rtl/exh_repro/{c}",
          f".build/iau_rtl/exh_repro/{c}/exh --config {c} --max-depth {dep} --max-sec 86400 --out {RP}/exh/{c}")
    rid(f"exh_{c}_states", f"exh_{c}", "states", [(f"{R}/exh/{c}/summary.txt", f"{RP}/exh/{c}/summary.txt")],
        lambda p, c=c, dep=dep: exh(p, c, dep))

group("mut", 6400, "mutation set, 124 mutants, --jobs 4 (rtl/iau/mut/mutants.py)", [f"{RP}/mut"],
      f"python3 -I rtl/iau/mut/mutants.py --ids all --jobs 4 --out {RP}/mut --work .build/iau_rtl/mut_repro")
MU = [(f"{R}/mut/results.txt", f"{RP}/mut/results.txt")]
rid("mut_killed", "mut", "mutants", MU, lambda p: f"{mut(p)['killed']}/{mut(p)['n']}")
rid("mut_equiv", "mut", "mutants", MU, lambda p: f"{mut(p)['equiv']}")
rid("mut_survived", "mut", "mutants", MU, lambda p: f"{mut(p)['surv']}")


# ---- driver
def extract(i, rerun):
    g, unit, files, fn = IDS[i]
    paths = [r if (rerun and r) else s for s, r in files]
    try:
        v = fn(*paths)
        if not v:
            raise Miss("empty value")
        return v, unit, paths, None
    except (Miss, KeyError, TypeError, ValueError) as e:   # one bad id is a miss; the other ids still extract
        return None, unit, paths, f"{type(e).__name__}: {e}"


def guard():
    return subprocess.run(["bash", "-c", "source rtl/iau/scripts/guard.sh"]).returncode


def main(argv):
    if not argv or argv[0] in ("-h", "--help"):
        print(__doc__)
        return 2
    os.chdir(REPO)
    what, from_results = argv[0], "--from-results" in argv[1:]
    if any(a != "--from-results" for a in argv[1:]):
        print(f"repro: unknown argument in {argv[1:]}", file=sys.stderr)
        return 2
    if what == "list":
        for g, (est, cmds, desc) in GROUPS.items():
            n = sum(1 for v in IDS.values() if v[0] == g)
            print(f"REPRO_GROUP {g} est_wall_s={est} ids={n} what=\"{desc}\" cmd: {' && '.join(cmds)}")
        for i, (g, unit, files, _) in IDS.items():
            print(f"REPRO_ID {i} group={g} unit={unit} est_wall_s={GROUPS[g][0]} source={','.join(s for s, _ in files)}")
        return 0
    if what == "all":
        ids = list(IDS)
    elif what in GROUPS:
        ids = [i for i, v in IDS.items() if v[0] == what]
    elif what in IDS:
        ids = [what]
    else:
        print(f"repro: no id or group '{what}' (see --repro list)", file=sys.stderr)
        return 2
    failed, diff, bad_groups = 0, 0, set()
    if not from_results:
        rc = guard()
        if rc:
            return rc
        for g in dict.fromkeys(IDS[i][0] for i in ids):
            est, cmds, desc = GROUPS[g]
            os.makedirs(RP, exist_ok=True)
            print(f"REPRO_RUN {g} (estimated {est} s): {desc}", flush=True)
            for c in cmds:
                if subprocess.run(["bash", "-c", "set -o pipefail; " + c]).returncode:
                    print(f"REPRO_RUN {g} FAILED at: {c}", flush=True)
                    bad_groups.add(g)
                    break
    for i in ids:
        v, unit, paths, err = extract(i, not from_results)
        if err or IDS[i][0] in bad_groups:
            print(f"REPRO FAIL {i} {err or 'group run failed'}")
            failed += 1
            continue
        print(f"REPRO {i} {v} {unit} source={','.join(paths)}")
        if i in PARAMS and not from_results:
            print(f"REPRO_CMP {i} parameter")
        elif i in RUNDEP and not from_results:
            sv, _, _, serr = extract(i, False)
            print(f"REPRO_CMP {i} stored={sv if not serr else 'missing'} varies")
        elif not from_results:
            sv, _, _, serr = extract(i, False)
            same = sv == v
            diff += not same
            print(f"REPRO_CMP {i} stored={sv if not serr else 'missing'} {'same' if same else 'DIFF'}")
    print(f"REPRO DONE ids={len(ids)} failed={failed} diff={diff}")
    return 1 if failed or diff else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
