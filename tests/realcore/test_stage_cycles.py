"""SCP stage_cycles.py: parsers, classification order, spin rule, map, derived metrics, depth verdict."""
import importlib.util, math, os, shutil, subprocess, sys, tempfile, unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
_s = importlib.util.spec_from_file_location("stage_cycles", os.path.join(ROOT, "scripts/realcore/next/stage_cycles.py"))
sc = importlib.util.module_from_spec(_s)
_s.loader.exec_module(sc)

D = "/x/spdk_nvme_perf"
FIX = ("    1000 \n"
       "\t    55555555a000 nvme_db_cost_spin+0x0 (/x/spdk_nvme_perf)\n"
       "\t    55555555b200 nvme_pcie_qpair_process_completions+0x200 (/x/spdk_nvme_perf)\n"
       "\n"
       "    2000      55555555c030 submit_single_io+0x30 (/x/spdk_nvme_perf)\n"
       "     500      7f0000001000 [unknown] (/lib/libc.so.6)\n")
A2L = ["0x0000000000001234", "nvme_pcie_qpair_ring_sq_doorbell", "/a/nvme_pcie_internal.h:270",
       "nvme_pcie_qpair_process_completions", "/a/nvme_pcie_common.c:1033 (discriminator 2)",
       "0x0000000000005678", "??", "??:0"]
HOSTLOG = ["PCIE transport:", "\tpolls:               47330759", "\tidle_polls:          9934661",
           "\tpcie_stats: polls=47330759 completions=102116389 sq_mmio=37396098 cq_mmio=37396098"]
RULES = ({"nvme_pcie_qpair_ring_sq_doorbell": "sqdb", "nvme_pcie_qpair_ring_cq_doorbell": "cqdb",
          "nvme_pcie_qpair_process_completions": "poll", "submit_single_io": "app"},
         [("nvme_pcie_common.c", 1004, 1022, "cpl")])
GATE_HDR = ("point_id,arm,cell,run_id,ghz,cyc_per_io,ledger_cyc_per_io,samples,closure,unattr,resolved,polls,idle_polls,"
            "completions,sq_db_per_io,cq_db_per_io,idle_time_frac\n")


class StageCycles(unittest.TestCase):
    def test_parse_script(self):
        self.assertEqual(sc.parse_script(FIX.splitlines()), [
            (1000, [("nvme_db_cost_spin", 0x0, D), ("nvme_pcie_qpair_process_completions", 0x200, D)]),
            (2000, [("submit_single_io", 0x30, D)]),
            (500, [("[unknown]", None, "/lib/libc.so.6")])])

    def test_parse_a2l(self):
        self.assertEqual(sc.parse_a2l(A2L), {
            0x1234: [("nvme_pcie_qpair_ring_sq_doorbell", "nvme_pcie_internal.h", 270),
                     ("nvme_pcie_qpair_process_completions", "nvme_pcie_common.c", 1033)],
            0x5678: [("??", "??", 0)]})

    def test_counters(self):
        self.assertEqual(dict(sc.counters(HOSTLOG)), {"polls": 47330759, "completions": 102116389, "sq_db": 37396098,
                                                      "cq_db": 37396098, "idle_polls": 9934661})

    def test_classify_order(self):
        inl = [[("nvme_pcie_qpair_ring_sq_doorbell", "nvme_pcie_internal.h", 270),
                ("nvme_pcie_qpair_process_completions", "nvme_pcie_common.c", 1033)]]
        self.assertEqual(sc.classify(inl, RULES), "sqdb")  # inner inline frame wins
        self.assertEqual(sc.classify([[("nvme_pcie_qpair_process_completions", "nvme_pcie_common.c", 1010)]], RULES),
                         "cpl")  # line rule beats function rule at the same level
        self.assertEqual(sc.classify([[("memset", "", 0)], [("submit_single_io", "perf.c", 1802)]], RULES), "app")
        self.assertEqual(sc.classify([[("foo", "", 0)]], RULES), "unattr")

    def test_spin_takes_caller_stage_and_counts_as_model(self):
        rules = (dict(RULES[0], spdk_get_ticks="app"), RULES[1])
        samples = [(1000, [("spdk_get_ticks", 0x8, D), ("nvme_db_cost_spin", 0x1d, D),
                           ("nvme_pcie_qpair_process_completions", 0x2, D)]),
                   (3000, [("submit_single_io", 0x30, D)])]
        chains = [[[("spdk_get_ticks", "env.c", 300)], [("nvme_db_cost_spin", "nvme_pcie_common.c", 32)],
                   [("nvme_pcie_qpair_ring_cq_doorbell", "nvme_pcie_internal.h", 300),
                    ("nvme_pcie_qpair_process_completions", "nvme_pcie_common.c", 1026)]],
                  [[("submit_single_io", "perf.c", 1802)]]]
        per, model = sc.attribute(samples, chains, rules)
        self.assertEqual(dict(per), {"cqdb": 1000, "app": 3000})
        self.assertEqual(dict(model), {"cqdb": 1000})

    def test_merge_ip(self):
        ips = [(1000, [("nvme_db_cost_spin", 0x1a, D)]), (2000, [("spin_tail", 0x5, D)])]
        chains = [(1000, [("nvme_db_cost_spin", 0x0, D), ("caller", 0x40, D)]),
                  (2000, [("submit_tracker", 0x0, D), ("caller", 0x80, D)])]
        self.assertEqual(sc.merge_ip(ips, chains), [
            (1000, [("nvme_db_cost_spin", 0x1a, D), ("caller", 0x40, D)]),
            (2000, [("spin_tail", 0x5, D), ("submit_tracker", 0x0, D), ("caller", 0x80, D)])])
        self.assertRaises(AssertionError, sc.merge_ip, ips[:1], chains)

    def test_resolve_real_elf(self):
        if not shutil.which("gcc") or not shutil.which("addr2line"):
            self.skipTest("no gcc/addr2line")
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, "t.c"), "w") as f:
                f.write("static inline __attribute__((always_inline)) int inner(int x) { return x * 3 + 1; }\n"
                        "__attribute__((noinline)) int outer(int x) { return inner(x) + 2; }\n"
                        "int main(int c, char **v) { (void)v; return outer(c); }\n")
            exe = os.path.join(d, "t")
            subprocess.run(["gcc", "-g", "-O2", "-o", exe, os.path.join(d, "t.c")], check=True)
            ch, ok = sc.resolve([(1, [("outer", 0, exe), ("main", 0, exe)]), (1, [("nosuch", 0, "/nonexistent/bin")]),
                                  (1, [("x", 0, "[kernel.kallsyms]")])])
            self.assertEqual(ch[0][0][-1][0], "outer")
            self.assertEqual(ch[0][0][-1][1], "t.c")
            self.assertEqual(ch[0][1][-1][0], "main")
            self.assertEqual(ch[1], [[("nosuch", "", 0)]])
            self.assertEqual(ok, [True, False, None])

    def test_load_map(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "m.csv")
            with open(p, "w") as f:
                f.write("arm,match,stage\n*,fn:submit_single_io,app\nS0n,line:nvme_pcie_common.c:1734-1750,cid\n")
            self.assertEqual(sc.load_map(p, "S0n"), ({"submit_single_io": "app"}, [("nvme_pcie_common.c", 1734, 1750, "cid")]))
            self.assertEqual(sc.load_map(p, "IAUf"), ({"submit_single_io": "app"}, []))
            with open(p, "a") as f:
                f.write("S0n,fn:x,bogus\n")
            self.assertRaises(AssertionError, sc.load_map, p, "S0n")

    def test_derive(self):
        d = {s: 0.0 for s in sc.STAGES}
        d.update(poll=100.0, sqdb=600.0, model_sqdb=480.0, model_cqdb=0.0, req=50.0, loop=5.0)
        x = dict(polls="10", idle_polls="2", sq_db_per_io="1.0", cq_db_per_io="0", idle_time_frac="0.01",
                 cyc_per_io="1000")
        sc.derive(d, x)
        self.assertAlmostEqual(d["empty_ub"], 20.0)
        self.assertAlmostEqual(d["wait"], 10.0)
        # the idle iterations' poll = wait minus their share of perf's loop (loop x idle_polls / polls = 1)
        self.assertAlmostEqual(d["poll_idle"], 9.0)
        self.assertAlmostEqual(d["poll_prod"], 91.0)
        self.assertAlmostEqual(d["stack"], 141.0)  # req 50 + poll_prod 91; doorbells are not in the per-IO stack
        self.assertAlmostEqual(d["sqdb_1"], 600.0)
        self.assertAlmostEqual(d["sqdb_1m"], 120.0)
        self.assertAlmostEqual(d["sqdb_1x"], 480.0)
        self.assertTrue(math.isnan(d["cqdb_1"]))
        d2 = {s: 0.0 for s in sc.STAGES}
        d2.update(poll=100.0, model_sqdb=0.0, model_cqdb=0.0)
        sc.derive(d2, dict(x, idle_time_frac="0.5"))
        self.assertAlmostEqual(d2["poll_prod"], 0.0)
        d3 = {s: 0.0 for s in sc.STAGES}
        d3.update(poll=100.0, model_sqdb=0.0, model_cqdb=0.0)
        sc.derive(d3, dict(x, idle_time_frac=""))
        self.assertTrue(math.isnan(d3["poll_prod"]))

    def test_depth_verdict(self):
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, "stage_points.csv"), "w") as w, open(os.path.join(d, "stage_gates.csv"), "w") as v:
                w.write("point_id,arm,cell,run_id,stage,cyc_per_io,model_cyc_per_io\n")
                v.write(GATE_HDR)
                for i, (cell, app) in enumerate([("nzq4d32", 100), ("nzq4d32", 102), ("nzq4d512", 150), ("nzq4d512", 151)]):
                    for s in sc.STAGES:
                        w.write("p%d,S0n,%s,%d,%s,%s,0\n" % (i, cell, i, s, app if s == "app" else 0))
                    v.write("p%d,S0n,%s,%d,3.69,%d,,30000,1.0,0,1.0,100,0,100,0.5,0.5,0\n" % (i, cell, i, app))
            md = sc.depth_verdicts(sc.grouped(d))
            self.assertIn("| S0n | app |  |  | +49.5 real |", md)
            self.assertIn("| S0n | stack |  |  | +0.0 nr |", md)

    def test_g3_pools_both_doorbells_and_catches_spin_leaks(self):
        # p0: SQ 1.25 and CQ 0.83 of 130 ns alone, pooled 1.04: ok; p1: 5 % of the spin outside the doorbells;
        # p2: pooled 3.1 x 130 ns
        pts = {"p0": dict(sqdb=12, cqdb=8), "p1": dict(sqdb=10, cqdb=10, poll=1), "p2": dict(sqdb=30, cqdb=30)}
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, "stage_points.csv"), "w") as w, open(os.path.join(d, "stage_gates.csv"), "w") as v:
                w.write("point_id,arm,cell,run_id,stage,cyc_per_io,model_cyc_per_io\n")
                v.write(GATE_HDR)
                for i, (pid, m) in enumerate(sorted(pts.items())):
                    for st in sc.STAGES:
                        w.write("%s,S0n,nzq4d32,%d,%s,%s,%s\n" % (pid, i, st, m.get(st, 0), m.get(st, 0)))
                    v.write("%s,S0n,nzq4d32,%d,3.7,300,,30000,1.0,0,1.0,100,0,100,0.02,0.02,0\n" % (pid, i))
            md = sc.gates_md(sc.grouped(d)).splitlines()
            flags = {l.split(" | ")[0][2:]: l.split(" | ")[-1][:-2] for l in md[2:]}
            self.assertEqual(flags, {"p0": "ok", "p1": "G3leak", "p2": "G3"})


class DriveMode(unittest.TestCase):
    """attr-drv / table-drv on a synthetic drive_point folder (perf_samples and resolve are stubbed: no perf, no addr2line)."""

    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.d)
        man = ["tag,setup,qd,run_id"]
        for tag, setup, qd, run, cpl in [("emu_d32_r1", "emu", 32, 1, 100), ("emu_d32_r2", "emu", 32, 2, 100),
                                         ("real_d32_r1", "real", 32, 1, 400)]:
            man.append("%s,%s,%d,%d" % (tag, setup, qd, run))
            with open(os.path.join(self.d, "perfwin_%s.txt" % tag), "w") as f:   # 1e9 cycles, task-clock 500 ms
                f.write("1000000000;;cycles;500000000;100.00;;\n500000000;;ref-cycles;500000000;100.00;;\n500.0;msec;task-clock;500000000;100.00;;\n")
            with open(os.path.join(self.d, "perfwin_%s.rec.data" % tag), "w") as f:
                f.write("x")
            with open(os.path.join(self.d, "run_%s.log" % tag), "w") as f:
                f.write("Total  :   2000000.00  7812.50  2.00  1.0  2.0  3.0\nPERF_IDLE_TIME lcore=1 idle_tsc=10 window_tsc=100 idle_time_frac=0.1000\n"
                        "\tpcie_stats: polls=1000 completions=%d sq_mmio=50 cq_mmio=25\n\tidle_polls: 200\n" % (cpl * 10))
        with open(os.path.join(self.d, "manifest.csv"), "w") as f:
            f.write("\n".join(man) + "\n")
        mp = os.path.join(self.d, "map.csv")
        with open(mp, "w") as f:
            f.write("arm,match,stage\nS0n,fn:poll_fn,poll\nS0n,fn:app_fn,app\n")
        self.old = (sc.MAP, sc.perf_samples, sc.resolve)
        sc.MAP = mp
        sc.perf_samples = lambda rec: [(750000000, [("poll_fn", 0, D)]), (250000000, [("app_fn", 0, D)])]
        sc.resolve = lambda samples: ([[[(fr[0][0], "", 0)] for fr in [f]] for _, f in samples], [True] * len(samples))
        self.addCleanup(lambda: (setattr(sc, "MAP", self.old[0]), setattr(sc, "perf_samples", self.old[1]),
                                 setattr(sc, "resolve", self.old[2])))
        self.out = os.path.join(self.d, "analysis")

    def test_attr_drv_rows_and_gates(self):
        sc.attr_drv(self.d, self.out)
        g = {r["point_id"]: r for r in __import__("csv").DictReader(open(os.path.join(self.out, "stage_gates.csv")))}
        self.assertEqual(sorted(g), ["emu_d32_r1", "emu_d32_r2", "real_d32_r1"])
        x = g["real_d32_r1"]
        # 1e9 cycles / (2e6 IOPS x 0.5 s) = 1000 cycles per IO, split 75 / 25
        self.assertEqual((x["arm"], x["cell"], x["iops"], x["cyc_per_io"], x["closure"]), ("real", "d32", "2000000", "1000.000", "1.0000"))
        self.assertEqual((x["polls"], x["idle_polls"], x["completions"], x["idle_time_frac"]), ("1000", "200", "4000", "0.1000"))
        self.assertEqual(x["sq_db_per_io"], "0.012500")
        by = sc.grouped(self.out)
        d = by[("real", "d32")][0]
        self.assertAlmostEqual(d["poll"], 750.0)
        self.assertAlmostEqual(d["app"], 250.0)
        self.assertAlmostEqual(d["poll_idle"], 100.0)   # wait = 0.1 x 1000 cycles, no loop stage

    def test_attr_drv_skips_points_that_have_not_run(self):
        with open(os.path.join(self.d, "manifest.csv"), "a") as f:
            f.write("real_d64_r1,real,64,1\n")
        sc.attr_drv(self.d, self.out)
        self.assertNotIn("real_d64_r1", open(os.path.join(self.out, "stage_gates.csv")).read())

    def test_attr_drv_skips_empty_rec_data_and_warns(self):
        import contextlib, io
        open(os.path.join(self.d, "perfwin_emu_d32_r2.rec.data"), "w").close()
        with open(os.path.join(self.d, "manifest.csv"), "a") as f:
            f.write("real_d64_r1,real,64,1\n")
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            sc.attr_drv(self.d, self.out)
        g = open(os.path.join(self.out, "stage_gates.csv")).read()
        self.assertNotIn("emu_d32_r2", g)
        self.assertIn("emu_d32_r1", g)
        self.assertIn("WARN no perfwin real_d64_r1", err.getvalue())
        self.assertIn("skipped 2 of 4", err.getvalue())

    def test_table_drv_columns(self):
        import contextlib, io
        sc.attr_drv(self.d, self.out)
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            sc.table_drv(self.out)
        rows = [l.split(" | ") for l in buf.getvalue().splitlines()]
        hdr = [c.strip("| ") for c in rows[0]]
        r = {l[0].strip("| "): [c.strip("| ") for c in l] for l in rows[2:]}
        v = dict(zip(hdr, r["real"]))
        self.assertEqual((v["n"], v["iops"], v["cpl/poll"], v["db/IO"], v["empty polls"], v["total cyc/IO"], v["poll"]),
                         ("1", "2000000", "4.000", "0.0188", "0.200", "1000.0", "750.0"))
        self.assertEqual(dict(zip(hdr, r["emu"]))["n"], "2")
        self.assertEqual(v["GHz"], "4.200")   # cycles / ref-cycles = 2 x 2.1 GHz TSC


class P16Map(unittest.TestCase):
    def test_chase_stage_only_with_the_p16_map(self):
        code = "import sys; sys.path.insert(0, %r); import stage_cycles as s; print('chase' in s.STAGES, s.STAGES[-1], s.MAP)"
        nx = os.path.join(ROOT, "scripts", "realcore", "next")
        off = subprocess.run([sys.executable, "-c", code % nx], capture_output=True, text=True, env={**os.environ, "STAGE_MAP": ""})
        self.assertEqual(off.stdout.split()[:2], ["False", "unattr"])
        self.assertTrue(off.stdout.strip().endswith("stage_map.csv"))
        m = os.path.join(nx, "stage_map_p16.csv")
        on = subprocess.run([sys.executable, "-c", code % nx], capture_output=True, text=True, env={**os.environ, "STAGE_MAP": m})
        self.assertEqual(on.stdout.split(), ["True", "unattr", m])

    def test_p16_map_covers_the_new_arm(self):
        sys.path.insert(0, os.path.join(ROOT, "scripts", "realcore", "next"))
        os.environ["STAGE_MAP"] = os.path.join(ROOT, "scripts", "realcore", "next", "stage_map_p16.csv")
        import importlib
        import stage_cycles as s
        importlib.reload(s)
        try:
            fn, line = s.load_map(os.environ["STAGE_MAP"], "IAUf_nt")
            self.assertEqual(fn["nvme_iau_qpair_submit_request_lev"], "cmd")
            self.assertEqual(fn["d_store_io"], "sq")
            self.assertEqual(fn["chase_kernel"], "chase")
            self.assertEqual(fn["chase_kernel_on"], "chase")
            self.assertIn(("nvme_iau.c", 2068, 2080, "cid"), line)
            self.assertIn("g6q4d512_p3", s.CELLS)
        finally:
            del os.environ["STAGE_MAP"]
            importlib.reload(s)


if __name__ == "__main__":
    unittest.main()
