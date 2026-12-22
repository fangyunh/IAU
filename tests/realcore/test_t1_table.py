"""t1_table.py on canned ledgers (synthetic numbers): pair gain, thresholds, labels, stage delta; STAGE_CELLS; stage map rows."""
import csv
import importlib.util
import os
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
_s = importlib.util.spec_from_file_location("t1_table", os.path.join(ROOT, "scripts/realcore/next/t1_table.py"))
t1 = importlib.util.module_from_spec(_s)
_s.loader.exec_module(t1)


def campaign(d, pts, chk=True, stage=None, ghz=None, cpus="0", lat=None, gates=None):
    """pts: [(arm, cell, iops, cycles, idle, tsl)]; run_id = i % 5 + 1; lat: {arm: (p50_us, p99_us)}; ghz: number or {arm: GHz}"""
    with open(os.path.join(d, "points.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["point_id", "arm", "cell", "app_cpus", "run_id"])
        w.writerows(("p%d" % i, p[0], p[1], cpus, i % 5 + 1) for i, p in enumerate(pts))
    g = (lambda a: ghz.get(a)) if isinstance(ghz, dict) else (lambda a: ghz)
    with open(os.path.join(d, "ledger.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["point_id", "status", "iops", "busy_max", "cycles_per_io", "p50_us", "p99_us"] + (["ghz"] if ghz else []))
        w.writerows(("p%d" % i, "ok", p[2], 0.3, p[3]) + (lat or {}).get(p[0], ("", "")) + ((g(p[0]),) if ghz else ())
                    for i, p in enumerate(pts))
    if chk:
        with open(os.path.join(d, "check_l.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["point_id", "idle_time_frac", "ts_label"])
            w.writerows(("p%d" % i, p[4], p[5]) for i, p in enumerate(pts))
    if stage:
        with open(os.path.join(d, "stage_points.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["point_id", "arm", "cell", "run_id", "stage", "cyc_per_io", "model_cyc_per_io"])
            w.writerows(("p0", a, c, 1, s, v, 0) for a, c, s, v in stage)
    if gates:   # stage_gates.csv rows for p0: {column: value}
        with open(os.path.join(d, "stage_gates.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=["point_id"] + list(gates))
            w.writeheader()
            w.writerow(dict(point_id="p0", **gates))


def campaign_v(d, pts, verdicts, rules=None):
    """campaign() plus verdict / ts_dma_rule columns in check_l.csv"""
    campaign(d, pts)
    rows = read_csv(os.path.join(d, "check_l.csv"))
    with open(os.path.join(d, "check_l.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["point_id", "verdict", "idle_time_frac", "ts_label", "ts_dma_rule"])
        for i, r in enumerate(rows):
            w.writerow([r["point_id"], verdicts[i], r["idle_time_frac"], r["ts_label"], (rules or {}).get(i, "p50 1 <= 2 x 5")])


def read_csv(p):
    return list(csv.DictReader(open(p, newline="")))


def reps(arm, cell, iops, cyc, idle=0.01, tsl="", n=5, jit=0.0):
    return [(arm, cell, iops * (1 + jit * ((i % 3) - 1)), cyc, idle, tsl) for i in range(n)]


class T1Table(unittest.TestCase):
    def tab(self, pts, **kw):
        with tempfile.TemporaryDirectory() as d:
            campaign(d, pts, **kw)
            return t1.table([d]).splitlines()

    def ts(self, L, cell="c"):
        return next(l for l in L if l.startswith("| %s | TSd |" % cell))

    def test_pair_gain_and_judged(self):
        L = self.tab(reps("S0nd", "nz", 10e6, 300) + reps("TSd", "nz", 20e6, 150) + reps("S0n", "nz", 9e6, 310))
        r = self.ts(L, "nz").split(" | ")
        self.assertEqual((r[3], r[4], r[7], r[8], r[9]), ("50.00", "150.0", "+100.0", "-50.00", "-150.0"))
        self.assertTrue(self.ts(L, "nz").endswith("| yes | judged |"))
        self.assertTrue(any(l.startswith("| nz | S0n |") for l in L))

    def test_not_real_inside_threshold(self):
        L = self.tab(reps("S0nd", "c", 10e6, 300, jit=0.05) + reps("TSd", "c", 10.1e6, 299, jit=0.05))
        self.assertIn("| no | judged |", self.ts(L))

    def test_ns_floor_2p5(self):
        # 10 M vs 9.8 M IOPS on 1 core = 100.0 vs 102.04 ns: delta 2.04 < 2.5 floor (was real under 1 ns)
        L = self.tab(reps("S0nd", "c", 10e6, 300) + reps("TSd", "c", 9.8e6, 100))
        self.assertIn("| no | n/a | no | judged |", self.ts(L))

    def test_cycles_floor_follows_ghz(self):
        for dc, want in ((6, "| yes | yes | yes |"), (4, "| yes | no | no |")):
            with tempfile.TemporaryDirectory() as d:
                campaign(d, reps("S0nd", "c", 10e6, 300) + reps("TSd", "c", 20e6, 300 - dc), ghz=2.0)
                self.assertIn(want, self.ts(t1.table([d]).splitlines()))

    def test_labels(self):
        self.assertTrue(self.ts(self.tab(reps("S0nd", "c", 10e6, 300) + reps("TSd", "c", 20e6, 150, tsl="lower bound")))
                        .endswith("lower bound + gate |"))
        self.assertTrue(self.ts(self.tab(reps("S0nd", "c", 10e6, 300, tsl="labelled") + reps("TSd", "c", 20e6, 150)))
                        .endswith("model-limited |"))
        self.assertTrue(self.ts(self.tab(reps("S0nd", "c", 10e6, 300) + reps("TSd", "c", 20e6, 150, idle=0.2)))
                        .endswith("not CPU-bound |"))

    def tabv(self, pts, verdicts, rules=None):
        with tempfile.TemporaryDirectory() as d:
            campaign_v(d, pts, verdicts, rules)
            return t1.table([d]).splitlines()

    def test_fail_points_dropped(self):
        pts = reps("S0nd", "c", 10e6, 300) + reps("TSd", "c", 20e6, 150)
        v = ["ok"] * 10
        v[7] = "FAIL"
        L = self.tabv(pts, v)
        self.assertTrue(self.ts(L).endswith("check_l FAIL (1 dropped) |"), self.ts(L))
        self.assertIn("| TSd | 4 |", self.ts(L))

    def test_few_repeats_not_judged(self):
        L = self.tab(reps("S0nd", "c", 10e6, 300) + reps("TSd", "c", 20e6, 150, n=4))
        self.assertTrue(self.ts(L).endswith("n<5 repeats |"), self.ts(L))
        L = self.tab(reps("S0nd", "c", 10e6, 300, n=3) + reps("TSd", "c", 20e6, 150))
        self.assertTrue(self.ts(L).endswith("n<5 repeats |"), self.ts(L))

    def test_nan_idle_or_busy_unchecked(self):
        L = self.tab(reps("S0nd", "c", 10e6, 300) + reps("TSd", "c", 20e6, 150, idle=float("nan")))
        self.assertTrue(self.ts(L).endswith("unchecked |"), self.ts(L))

    def test_duplicate_dirs_not_pooled(self):
        import io
        import contextlib
        pts = reps("S0nd", "c", 10e6, 300) + reps("TSd", "c", 20e6, 150)
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            campaign(a, pts)
            campaign(b, pts)
            err = io.StringIO()
            with contextlib.redirect_stderr(err):
                L = t1.table([a, b]).splitlines()
        self.assertEqual(sum(" TSd |" in l and l.startswith("| c [") for l in L), 2)
        self.assertIn("more than one", err.getvalue())

    def test_dma_rule_not_applied_label(self):
        pts = reps("S0nd", "c", 10e6, 300) + reps("TSd", "c", 20e6, 150)
        L = self.tabv(pts, ["ok"] * 10, {3: "not applied (T1_GATE_F_P50_NS unset)"})
        self.assertTrue(self.ts(L).endswith("judged; DMA p50 rule not applied |"), self.ts(L))

    def test_unchecked_without_check_l(self):
        L = self.tab(reps("S0nd", "c", 10e6, 300) + reps("TSd", "c", 20e6, 150), chk=False)
        self.assertTrue(self.ts(L).endswith("unchecked |"))

    def test_suffix_stripped_and_stage_delta(self):
        st = [("S0nd", "c", "poll", 100.0), ("TSdi3", "c", "poll", 60.0), ("S0nd", "c", "req", 50.0), ("TSdi3", "c", "req", 50.0)]
        L = self.tab(reps("S0nd", "c", 10e6, 300) + reps("TSdi3", "c", 20e6, 150), stage=st)
        self.ts(L)
        hdr = next(i for i, l in enumerate(L) if l.startswith("| cell | row | req"))
        delta = next(l for l in L[hdr:] if l.startswith("| c | TSd - S0nd |"))
        self.assertIn("-40.0", delta)
        self.assertIn("| c | TSd | 50.0 (0.0) | n/a |", "\n".join(L))

    def test_ghz_column(self):
        L = self.tab(reps("S0nd", "c", 10e6, 300) + reps("TSd", "c", 20e6, 150), ghz={"S0nd": 3.6, "TSd": 3.0})
        self.assertIn("| GHz |", L[0])
        self.assertEqual(self.ts(L).split(" | ")[5], "3.000")

    def test_all_labels_listed(self):
        L = self.tab(reps("S0nd", "c", 10e6, 300, tsl="labelled") + reps("TSd", "c", 20e6, 150, idle=0.2, tsl="lower bound"))
        self.assertTrue(self.ts(L).endswith("| not CPU-bound; model-limited; lower bound + gate |"), self.ts(L))

    def test_native_delivery_pair(self):
        L = self.tab(reps("S0nt", "c", 10e6, 300) + reps("S0nd", "c", 9e6, 333))
        hdr = next(i for i, l in enumerate(L) if l.startswith("Native delivery"))
        row = next(l for l in L[hdr:] if l.startswith("| c |"))
        self.assertIn("| +11.11 | +33.0 | 2.50 | yes |", row)

    def test_pf5(self):
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            campaign(a, reps("S0nd", "c", 10e6, 300) + reps("TSd", "c", 20e6, 150), ghz=3.7)
            campaign(b, reps("S0nd", "ck2", 20e6, 300) + reps("TSdi2", "ck2", 40e6, 165), ghz={"S0nd": 3.6, "TSdi2": 3.0}, cpus="0+1")
            L = t1.table([a, b], pf5=[a, b]).splitlines()
        hdr = next(i for i, l in enumerate(L) if l.startswith("PF-5"))
        rows = L[hdr + 4:hdr + 6]
        self.assertIn("| 1.000 (1.000-1.000) |", rows[0])
        self.assertIn("| 0.900 (0.900-0.900) |", rows[1])
        self.assertIn("| 3.600 / 3.000 (-16.7) |", rows[1])

    def test_pf5_cell(self):
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            campaign(a, reps("S0nd", "x", 10e6, 300) + reps("TSd", "x", 20e6, 150)
                     + reps("S0nd", "yk1", 10e6, 300) + reps("TSd", "yk1", 20e6, 200), ghz=2.1)
            campaign(b, reps("S0nd", "xk2", 20e6, 300) + reps("TSdi2", "xk2", 40e6, 165)
                     + reps("S0nd", "yk2", 20e6, 300) + reps("TSdi2", "yk2", 40e6, 250), ghz=2.1, cpus="0+1")
            L = t1.table([a, b], pf5=[a, b], pf5_cells=["x", "y"]).splitlines()
        hx = next(i for i, l in enumerate(L) if l.startswith("PF-5 cell x "))
        hy = next(i for i, l in enumerate(L) if l.startswith("PF-5 cell y "))
        self.assertIn("| 0.900 (0.900-0.900) |", L[hx + 5])   # x: -135 / -150
        self.assertIn("| 0.500 (0.500-0.500) |", L[hy + 5])   # y: -50 / -100

    def test_pf6(self):
        lat = {"S0nt": (1.5, 4.0), "S0nd": (2.0, 4.0), "TSd0": (2.05, 4.0), "TSd": (2.07, 4.1)}
        L = self.tab(reps("S0nt", "knd1", 6e5, 6000) + reps("S0nd", "knd1", 5e5, 7000) + reps("TSd0", "knd1", 5e5, 7000)
                     + reps("TSd", "knd1", 5e5, 7000), lat=lat)
        hdr = next(i for i, l in enumerate(L) if l.startswith("PF-6"))
        sec = "\n".join(L[hdr:])
        self.assertIn("| knd1 | TSd0 | 5 | 2.050 (0.000) | 4.000 | +0.050 | +0.000 |", sec)
        self.assertIn("| knd1 | TSd | 5 | 2.070 (0.000) | 4.100 | +0.070 | +0.100 |", sec)

    def test_stage_derived_stack(self):
        st = [(a, "c", s, v) for a in ("S0nd", "TSd") for s, v in
              (("req", 10.0), ("cmd", 1.0), ("cid", 1.0), ("sq", 1.0), ("sqdb", 5.0), ("poll", 4.0), ("cpl", 2.0), ("cqdb", 1.0),
               ("app", 50.0), ("loop", 0.0), ("unattr", 0.0))]
        gates = dict(polls=100, idle_polls=0, idle_time_frac=0.0, cyc_per_io=75, sq_db_per_io=0.01, cq_db_per_io=0.01)
        L = self.tab(reps("S0nd", "c", 10e6, 300) + reps("TSd", "c", 20e6, 150), stage=st, gates=gates)
        self.assertIn("| c | TSd | 10.0 (0.0) |", "\n".join(L))
        row = next(l for l in L if l.startswith("| c | TSd |") and "(0.0)" in l)
        self.assertIn("| 19.0 (0.0) | 75.0 (0.0) |", row)   # stack = req+cmd+cid+sq+poll_prod+cpl, total

    def test_csv_rows(self):
        out = []
        with tempfile.TemporaryDirectory() as d:
            campaign(d, reps("S0nd", "c", 10e6, 300) + reps("TSd", "c", 20e6, 150))
            t1.table([d], rows_out=out)
        self.assertEqual(out[0][:3], ["dir", "cell", "arm"])
        self.assertEqual([r[2] for r in out[1:]], ["S0nd", "TSd"])
        self.assertEqual(out[-1][-1], "judged")

    def test_stage_cells_env(self):
        code = "import sys; sys.path.insert(0, %r); import stage_cycles as s; print(','.join(s.CELLS))" % (
            os.path.join(ROOT, "scripts/realcore/next"))
        for env, want in (({"STAGE_CELLS": "nzq4d128,bigg5x8"}, "nzq4d128,bigg5x8"),
                          ({"STAGE_CELLS": "x", "STAGE_MAP": "/dev/null"}, "x"),
                          ({}, "nzq4d32,nzq4d64,nzq4d128,nzq4d512,g6q4d512")):
            e = {k: v for k, v in os.environ.items() if k not in ("STAGE_CELLS", "STAGE_MAP")}
            e.update(env)
            out = subprocess.run([sys.executable, "-c", code], env=e, capture_output=True, text=True, check=True).stdout.strip()
            self.assertEqual(out, want)

    def test_arms_and_cells_generate(self):
        gen = os.path.join(ROOT, "scripts/realcore/inv/gen_inv_points.py")
        arms, cells = os.path.join(ROOT, "scripts/realcore/next/arms"), os.path.join(ROOT, "scripts/realcore/next/cells")

        def run(a, c):
            return subprocess.run([sys.executable, gen, "--arms", a, "--cells", os.path.join(cells, c), "--repeats", "1",
                                   "--prefix", "t"], capture_output=True, text=True)
        for a in ("t1_lab_arms.csv", "t1_gate_arms.csv"):
            for c in ("t1_d1_cells.csv", "t1_mc_cells.csv"):
                self.assertEqual(run(os.path.join(arms, a), c).returncode, 0)
        r = run(os.path.join(arms, "t1_arms.csv"), "t1_d1_cells.csv")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("unsubstituted placeholder", r.stderr)
        with tempfile.TemporaryDirectory() as d:
            f = os.path.join(d, "a.csv")
            with open(f, "w") as o:
                o.write(open(os.path.join(arms, "t1_arms.csv")).read().replace("@WQS@", "/dev/dsa/wq0.0+/dev/dsa/wq2.0")
                        .replace("@ADDR@", "svm"))
            r = run(f, "t1_mc_cells.csv")
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertIn("IAU_CQ_DMA_WQS=/dev/dsa/wq0.0+/dev/dsa/wq2.0", r.stdout)

    def test_stage_map_rows(self):
        by = {}
        for r in csv.DictReader(open(os.path.join(ROOT, "scripts/realcore/next/t1_stage_map.csv"))):
            by.setdefault(r["arm"], set()).add((r["match"], r["stage"]))
        for a in ("S0nt", "S0nd"):
            self.assertEqual(by[a], by["S0n"])
        for a in ("TSd", "TSc", "TSs", "IAU2t"):
            self.assertEqual(by[a], by["IAU2"])


if __name__ == "__main__":
    unittest.main()
