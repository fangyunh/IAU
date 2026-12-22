import csv
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(os.path.dirname(os.path.dirname(HERE)), "scripts", "realcore", "inv", "analyze.py")
PCOLS = "point_id,tag,variant,mode,app_cpus,dev_cpus,qd,qpairs,bdev,lat_us,placement,compute,run_id,warmup,time,lat,env,controllers,tgt_variant,trace,arm,cell"
LCOLS = "point_id,status,iops,busy_max,p50_us,p99_us,mmio_per_io,run_dir,finished_at,cycles_per_io,ghz"


def write_campaign(d, rows):
    """rows: (arm, cell, mode, app_cpus, iops, ghz)"""
    with open(os.path.join(d, "points.csv"), "w") as p, open(os.path.join(d, "ledger.csv"), "w") as l:
        p.write(PCOLS + "\n"); l.write(LCOLS + "\n")
        for i, (arm, cell, mode, app, iops, ghz) in enumerate(rows):
            pid = "p%05d" % i
            p.write("%s,t_%s_%s,inv-base,%s,%s,4,128,1,fastpath,1,same-socket,0,1,5,20,1,,1,inv-base,,%s,%s\n"
                    % (pid, arm, cell, mode, app, arm, cell))
            cyc = 1e9 / iops * ghz
            l.write("%s,ok,%s,0.5,10,20,0.05,d,x,%.2f,%s\n" % (pid, iops, cyc, ghz))
        l.write("pfail,fail_rc1,,,,,,,x,,\n")


sys.path.insert(0, os.path.dirname(SCRIPT))
import analyze  # noqa: E402

SCOLS = "variant,mode,app_cpus,dev_cpus,qd,qpairs,placement,compute,bdev,lat,app_cores,n,iops_med,iops_q1,iops_q3,busy_max,mmio_med,p50_med,p99_med,ns_per_io,ns_per_io_corr,iops_corr"


def run(*args):
    r = subprocess.run([sys.executable, "-I", SCRIPT, *args], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return r


class CpuCountTest(unittest.TestCase):
    def test_cpu_count(self):
        for s, n in (("0", 1), ("4+5", 2), ("4-7", 4), ("0-3+16-19", 8)):
            self.assertEqual(analyze.cpu_count(s), n)
        for s in ("", "7-4"):
            with self.assertRaises(ValueError):
                analyze.cpu_count(s)


class AnalyzeTest(unittest.TestCase):
    def _ci_campaign(self, d):
        rows = [("base", "A", "0", "0", i, 3.2) for i in (1e7, 1.01e7, 0.99e7, 1.005e7, 0.995e7)]
        rows += [("test", "A", "4", "0", i, 3.2) for i in (1.1e7, 1.11e7, 1.09e7, 1.105e7, 1.095e7)]
        write_campaign(d, rows)
        return os.path.join(d, "cmp.csv")

    def test_compare_ci_columns(self):
        with tempfile.TemporaryDirectory() as d:
            out = self._ci_campaign(d)
            run("compare", d, "--base", "base", "--test", "test", "--ci", "--out", out)
            r = list(csv.DictReader(open(out)))[0]
            self.assertLessEqual(float(r["ci_lo_ns"]), float(r["delta_ns"]))
            self.assertGreaterEqual(float(r["ci_hi_ns"]), float(r["delta_ns"]))
            self.assertLess(float(r["ci_lo_ns"]), float(r["ci_hi_ns"]))
            self.assertLess(float(r["ci_hi_ns"]), 0.0)

    def test_compare_without_ci_keeps_old_columns(self):
        with tempfile.TemporaryDirectory() as d:
            out = self._ci_campaign(d)
            run("compare", d, "--base", "base", "--test", "test", "--out", out)
            self.assertEqual(next(csv.reader(open(out))),
                             ["base", "test", "cell", "n_base", "n_test", "base_ns", "test_ns", "delta_ns",
                              "spread_ns", "real", "gain_pct", "delta_cyc"])

    def test_cells_and_compare(self):
        with tempfile.TemporaryDirectory() as d:
            rows = []
            for iops in (1e7, 1.01e7, 0.99e7):
                rows.append(("base", "A", "0", "0", iops, 3.2))
            for iops in (1.1e7, 1.11e7, 1.09e7):
                rows.append(("test", "A", "4", "0", iops, 3.2))
            write_campaign(d, rows)
            out = os.path.join(d, "cells.csv")
            run("cells", d, "--out", out)
            c = {(r["arm"], r["cell"]): r for r in csv.DictReader(open(out))}
            self.assertEqual(int(c[("base", "A")]["n"]), 3)
            self.assertAlmostEqual(float(c[("base", "A")]["ns_med"]), 100.0)
            cmp_out = os.path.join(d, "cmp.csv")
            run("compare", d, "--base", "base", "--test", "test", "--out", cmp_out)
            r = list(csv.DictReader(open(cmp_out)))[0]
            self.assertAlmostEqual(float(r["delta_ns"]), 1e9 / 1.1e7 - 100.0, places=3)
            self.assertEqual(r["real"], "True")
            self.assertAlmostEqual(float(r["gain_pct"]), 10.0, places=3)

    def test_cpubound(self):
        with tempfile.TemporaryDirectory() as d:
            rows = []
            lv = {"ch32": 8.0e6, "ch64": 9.0e6, "ch64t": 9.02e6, "ch64tt": 9.03e6}
            for name, iops in lv.items():
                rows += [("m0_%s" % name, "q128p2", "0", "0", iops, 3.2)] * 3
            # spin: s32 -> 1e9/iops = base + 10 ns ; s64 -> base + 20 ns (slope 1 with spin_cpi 1)
            base_ns = 1e9 / 9.02e6
            rows += [("m0_s32", "q128p2", "0", "0", 1e9 / (base_ns + 10), 3.2)] * 3
            rows += [("m0_s64", "q128p2", "0", "0", 1e9 / (base_ns + 20), 3.2)] * 3
            write_campaign(d, rows)
            out = os.path.join(d, "map.csv")
            run("cpubound", d, "--spin-cpi", "1.0", "--out", out)
            r = list(csv.DictReader(open(out)))[0]
            self.assertEqual(r["verdict_ch32"], "device-limited")
            self.assertEqual(r["verdict_ch64"], "cpu-bound")
            self.assertAlmostEqual(float(r["slope"]), 1.0, places=2)

    def test_published(self):
        with tempfile.TemporaryDirectory() as d:
            mp = os.path.join(d, "map.csv")
            with open(mp, "w") as f:
                f.write("cell,mode,verdict_ch32\nq128p1,0,cpu-bound\n")
            sc = os.path.join(d, "cells.csv")
            with open(sc, "w") as f:
                f.write(SCOLS + "\n")
                # matched in map
                f.write("v,0,0,4,128,1,same-socket,0,fastpath,1,1,3,5e6,0,0,0.5,0.05,10,20,200,200,5e6\n")
                # unmatched, high util (7e6/8e6 = 0.875)
                f.write("v,4,0,4,64,1,same-socket,0,fastpath,1,1,3,7e6,0,0,0.5,0.05,10,20,143,143,7e6\n")
                # unmatched, low util (2e6/8e6 = 0.25)
                f.write("v,4,0,4,32,2,same-socket,0,fastpath,1,1,3,2e6,0,0,0.5,0.05,10,20,500,500,2e6\n")
            out = os.path.join(d, "pub.csv")
            run("published", "--map", mp, "--stage-cells", sc, "--out", out)
            with open(out) as f:
                r = list(csv.DictReader(f))
            self.assertEqual((r[0]["label"], r[0]["basis"]), ("cpu-bound", "measured"))
            self.assertEqual((r[1]["label"], r[1]["basis"]), ("device-limited", "predicted"))
            self.assertEqual((r[2]["label"], r[2]["basis"]), ("cpu-bound", "predicted"))

    def test_retried_point(self):
        with tempfile.TemporaryDirectory() as d:
            write_campaign(d, [("base", "A", "0", "0", 1e7, 3.2)])
            with open(os.path.join(d, "ledger.csv"), "a") as f:
                f.write("p00000,fail_rc1,,,,,,,x,,\n")
                f.write("p00000,ok,1e7,0.5,10,20,0.05,d,x,320.00,3.2\n")
            out = os.path.join(d, "cells.csv")
            run("cells", d, "--out", out)
            with open(out) as f:
                r = list(csv.DictReader(f))
            self.assertEqual(int(r[0]["n"]), 1)

    def test_compare_noise(self):
        with tempfile.TemporaryDirectory() as d:
            rows = [("base", "A", "0", "0", i, 3.2) for i in (1e7, 0.9e7, 1.1e7)]
            rows += [("test", "A", "4", "0", i, 3.2) for i in (1.02e7, 0.92e7, 1.12e7)]
            write_campaign(d, rows)
            out = os.path.join(d, "cmp.csv")
            run("compare", d, "--base", "base", "--test", "test", "--out", out)
            with open(out) as f:
                r = list(csv.DictReader(f))[0]
            self.assertEqual(r["real"], "False")
            self.assertGreater(float(r["spread_ns"]), 0)

    def _ns_campaign(self, d, factor):
        x = {20: 26.86, 40: 47.96}
        rows = []
        for name, iops in {"ch32": 8.0e6, "ch64": 9.0e6, "ch64t": 9.02e6, "ch64tt": 9.03e6}.items():
            rows += [("m0_%s" % name, "q128p2", "0", "0", iops, 3.2)] * 3
        base_ns = 1e9 / 9.02e6
        for k in (20, 40):
            rows += [("m0_sn%d" % k, "q128p2", "0", "0", 1e9 / (base_ns + factor * x[k]), 3.2)] * 3
        write_campaign(d, rows)
        out = os.path.join(d, "map.csv")
        run("cpubound", d, "--out", out)
        with open(out) as f:
            return list(csv.DictReader(f))[0]

    def test_cpubound_ns_levels(self):
        with tempfile.TemporaryDirectory() as d:
            r = self._ns_campaign(d, 1.0)
            self.assertEqual(r["slope_kind"], "ns")
            self.assertAlmostEqual(float(r["slope"]), 1.0, places=2)
            self.assertEqual(r["verdict_ch32"], "device-limited")
            self.assertEqual(r["verdict_ch64"], "cpu-bound")
            self.assertEqual(r["ghz"], "")
            self.assertNotEqual(r["ns_sn20"], "")
            self.assertAlmostEqual(float(r["rise20"]), 1.0, places=3)
            self.assertAlmostEqual(float(r["rise40"]), 1.0, places=3)

    def _noise_campaign(self, d, ch_iops):
        """ch_iops: per-level list of 3 repeat IOPS; spin levels give slope exactly 1."""
        rows = []
        for name, reps in ch_iops.items():
            rows += [("m0_%s" % name, "q128p2", "0", "0", i, 3.2) for i in reps]
        import statistics
        base_ns = statistics.median(1e9 / i for i in ch_iops["ch64t"])
        for k, x in ((20, 26.86), (40, 47.96)):
            rows += [("m0_sn%d" % k, "q128p2", "0", "0", 1e9 / (base_ns + x), 3.2)] * 3
        write_campaign(d, rows)
        out = os.path.join(d, "map.csv")
        run("cpubound", d, "--out", out)
        with open(out) as f:
            return list(csv.DictReader(f))[0]

    def test_cpubound_headroom_within_noise(self):
        with tempfile.TemporaryDirectory() as d:
            # ch32 -> ch64 median +1.9% but within-arm spread (~8% of ns) swamps the delta
            r = self._noise_campaign(d, {"ch32": [8.8e6, 9.0e6, 9.2e6], "ch64": [9.0e6, 9.17e6, 9.4e6],
                                         "ch64t": [9.0e6, 9.17e6, 9.4e6], "ch64tt": [9.0e6, 9.17e6, 9.4e6]})
            self.assertGreaterEqual(float(r["headroom_32to64"]), 0.01)
            self.assertEqual(r["real_32to64"], "False")
            self.assertEqual(r["verdict_ch32"], "cpu-bound")

    def test_cpubound_headroom_real(self):
        with tempfile.TemporaryDirectory() as d:
            r = self._noise_campaign(d, {"ch32": [8.0e6] * 3, "ch64": [8.24e6] * 3,
                                         "ch64t": [8.24e6] * 3, "ch64tt": [8.24e6] * 3})
            self.assertEqual(r["real_32to64"], "True")
            self.assertEqual(r["verdict_ch32"], "device-limited")
            self.assertEqual(r["verdict_ch64"], "cpu-bound")

    def test_cpubound_ns_half_slope(self):
        with tempfile.TemporaryDirectory() as d:
            r = self._ns_campaign(d, 0.5)
            self.assertAlmostEqual(float(r["slope"]), 0.5, places=2)
            self.assertAlmostEqual(float(r["rise20"]), 0.5, places=3)
            self.assertEqual(r["verdict_ch64"], "inconclusive")

    def test_cells_idle_med_and_bound(self):
        """A16 host-bound rule: idle_med = median over repeats of perf idle_polls / polls (read from each ok point's
        host log), idle_n = repeats with poll counts, bound = host if the UNROUNDED median <= 0.05 else latency,
        unknown when idle_n == 0. SYNTHETIC logs."""
        with tempfile.TemporaryDirectory() as d:
            rows, idle = [], {}
            for arm, fr in (("h", (0.01, 0.03, 0.02)), ("l", (0.10, 0.20, 0.06)), ("e", (0.05, 0.05, 0.04)),
                            ("n", (None, None, None)), ("u", (0.05004, 0.05004, 0.06)), ("p", (0.01, None, None))):
                for i, f in enumerate(fr):
                    idle[len(rows)] = f
                    rows.append((arm, "A", "6", "0", 1e7 + i, 3.2))
            write_campaign(d, rows)
            led = open(os.path.join(d, "ledger.csv")).read().splitlines()
            out = [led[0]]
            for line in led[1:]:
                pid = line.split(",")[0]
                if pid.startswith("p0") and idle.get(int(pid[1:])) is not None:
                    rd = os.path.join(d, "run_" + pid)
                    os.makedirs(os.path.join(rd, "logs"))
                    polls = 100000
                    with open(os.path.join(rd, "logs", "run_s4096_q128_r1.log"), "w") as f:
                        f.write("PCIE transport:\n\tpolls:               %d\n\tidle_polls:          %d\n"
                                % (polls, round(idle[int(pid[1:])] * polls)))
                    line = line.replace(",d,x,", ",%s,x," % rd)
                out.append(line)
            open(os.path.join(d, "ledger.csv"), "w").write("\n".join(out) + "\n")
            o = os.path.join(d, "cells.csv")
            run("cells", d, "--out", o)
            c = {r["arm"]: r for r in csv.DictReader(open(o))}
            g = lambda a: (c[a]["idle_med"], c[a]["idle_n"], c[a]["bound"])
            self.assertEqual(g("h"), ("0.02", "3", "host"))
            self.assertEqual(g("l"), ("0.1", "3", "latency"))
            self.assertEqual(g("e"), ("0.05", "3", "host"))
            self.assertEqual(g("n"), ("", "0", "unknown"))
            self.assertEqual(g("u"), ("0.05", "3", "latency"))     # M5: the unrounded 0.05004 > 0.05 decides
            self.assertEqual(g("p"), ("0.01", "1", "host"))        # one repeat with a log
            self.assertEqual(next(csv.reader(open(o)))[-5:], ["idle_med", "idle_n", "bound", "idle_time_med",
                                                              "idle_src"])
            self.assertEqual(set(c[a]["idle_src"] for a in c), {"poll-count"})

    def test_cells_idle_time_source(self):
        """P4.12 (A16's source refinement): a worker-group arm-cell whose repeats carry perf's PERF_IDLE_TIME lines is
        labelled by the median idle_time_frac (idle_src time); one without them keeps the poll-count label, marked
        "poll-count (pre-P4.12)"; a non-worker-group arm-cell is poll-count. SYNTHETIC logs."""
        with tempfile.TemporaryDirectory() as d:
            pts, led = [PCOLS], [LCOLS]
            # arm: (env, [(poll idle, time idle or None)] per repeat)
            arms = {"wt": ("SPDK_PERF_WORKER_GROUP=1", [(0.01, 0.20), (0.02, 0.30), (0.01, 0.25)]),   # time: latency
                    "wh": ("SPDK_PERF_WORKER_GROUP=1", [(0.30, 0.01), (0.40, 0.05), (0.35, 0.02)]),   # time: host
                    "wp": ("SPDK_PERF_WORKER_GROUP=1", [(0.01, None), (0.02, None), (0.03, None)]),   # pre-P4.12
                    "np": ("", [(0.10, None), (0.20, None), (0.30, None)])}                          # poll-count
            i = 0
            for arm, (env, reps) in sorted(arms.items()):
                for pi, ti in reps:
                    pid = "p%05d" % i
                    rd = os.path.join(d, "run_" + pid)
                    os.makedirs(os.path.join(rd, "logs"))
                    with open(os.path.join(rd, "logs", "run_s4096_q128_r1.log"), "w") as f:
                        f.write("PCIE transport:\n\tpolls:               100000\n\tidle_polls:          %d\n"
                                % round(pi * 100000))
                        if ti is not None:
                            f.write("PERF_IDLE_TIME lcore=0 idle_tsc=%d window_tsc=1000000 idle_time_frac=%.4f\n"
                                    % (round(ti * 1000000), ti))
                    pts.append("%s,t,inv-base,0,0,4,128,1,fastpath,1,same-socket,0,1,5,20,1,%s,1,inv-base,,%s,A"
                               % (pid, env, arm))
                    led.append("%s,ok,1000000,0.5,10,20,0.05,%s,x,3200,3.2" % (pid, rd))
                    i += 1
            open(os.path.join(d, "points.csv"), "w").write("\n".join(pts) + "\n")
            open(os.path.join(d, "ledger.csv"), "w").write("\n".join(led) + "\n")
            o = os.path.join(d, "cells.csv")
            run("cells", d, "--out", o)
            c = {r["arm"]: r for r in csv.DictReader(open(o))}
            g = lambda a: (c[a]["idle_src"], c[a]["idle_time_med"], c[a]["idle_med"], c[a]["bound"])
            self.assertEqual(g("wt"), ("time", "0.25", "0.01", "latency"))
            self.assertEqual(g("wh"), ("time", "0.02", "0.35", "host"))
            self.assertEqual(g("wp"), ("poll-count (pre-P4.12)", "", "0.02", "host"))
            self.assertEqual(g("np"), ("poll-count", "", "0.2", "latency"))

    def test_cpubound_missing_level(self):
        with tempfile.TemporaryDirectory() as d:
            rows = [("m0_%s" % n, "q128p2", "0", "0", 9e6, 3.2) for n in ("ch32", "ch64", "ch64t")] * 3
            write_campaign(d, rows)
            out = os.path.join(d, "map.csv")
            r = run("cpubound", d, "--out", out)
            with open(out) as f:
                self.assertEqual(list(csv.DictReader(f)), [])
            self.assertIn("missing levels", r.stderr)


if __name__ == "__main__":
    unittest.main()
