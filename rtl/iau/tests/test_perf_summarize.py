import os, subprocess, sys, tempfile, unittest
HERE = os.path.dirname(os.path.abspath(__file__))
SUM = os.path.normpath(os.path.join(HERE, "..", "perf", "summarize.py"))
MEMS = ("cmd", "ret", "st", "ord", "fl")


def use(**over):
    u = dict(ph_w=100000, ph_r=100000, mr=0.25, mr_st=0, tags=8, tags_max=16, tags_full=0.1, fetch_min=3120, fetch_max=3130,
             mw=0.4, mw_st=0, dqr=0.05, dqw=0.5, dq_st=0, rqb=0.1, rqb_max=2, dp=0.5, dbs=0.01, dbc=0.01, db_st=0, rg=0.002,
             mean_slots=1500, desc_lines_per_io=0.5, mw_per_io=0.8)
    u.update({f"{m}_{p}": 0.5 for m in MEMS for p in "wr"})
    u.update(over)
    return u


def line(**kv):
    base = dict(kind="cp1", var="read", f=300, k=16, d=0, hold_ns=128, lat_ns=10000, tdb_ns=256, tick_cyc=600000000, hold_cyc=38,
                fetch_tile=16, pool=12288, slots=16384, cycles=300000, sb_errors=0, busy=0, busy0=0, busy_cnt=0, errs=0, retries=0, peak_slots=1600,
                warm=20000, win=200000, ios=100000, cpio=2.0, miops=150.0, cpio_h1=2.0, cpio_h2=2.0, miops_h1=150.0, miops_h2=150.0,
                core_min=6250, core_max=6250, ok=1)
    base.update(kv)
    return "PERF " + " ".join(f"{k}={v}" for k, v in base.items() if v is not None) + "\n"   # None: the field left out


def pf6(**kv):
    p = dict(kind="pf6", var="read", f=1000, k=1, d=0, hold_ns=0, lat_ns=10000, sb_errors=0, n=64, ok=1)
    for s, v in dict(s1=5, s2=8, s3=6, s4=9, hop_fetch=100, hop_sqrd=2, hop_ssd=10000).items():
        p.update({f"{s}_min": v, f"{s}_med": v, f"{s}_max": v + (1 if s == "s2" else 0)})
    p.update(sum_min=28, sum_med=28, sum_max=29)
    p.update(kv)
    return "PERF " + " ".join(f"{k}={v}" for k, v in p.items()) + "\n"


def run(d):
    return subprocess.run([sys.executable, "-I", SUM, d], capture_output=True, text=True)


class T(unittest.TestCase):
    def put(self, rel, text):
        path = os.path.join(self.d, rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write(text)

    def cp2(self, passes, shares):
        for k, (ok, (lo, hi)) in enumerate(zip(passes, shares), 1):
            self.put(f"cp2/k{k}.log", line(kind="cp2", d=50, k=k, offered=50 * k, delivered=min(50 * k, 120), core_min=lo,
                                           core_max=hi, **{"pass": ok}, **use()))

    def cp4(self, **kv):
        self.put("cp4/a.log", line(**{**dict(kind="cp4", lat_ns=100000, cpio=2.471, miops=121.4, cpio_h1=2.557, cpio_h2=2.390,
                                            miops_h1=117.3, miops_h2=125.5, peak_slots=15009, busy0=11015), **kv},
                                   **use(mean_slots=12287)))

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.d = self.tmp.name
        self.put("cp1/a.log", "noise\n" + line(**use(cmd_w=1.0)))   # allocation in every write cycle: the binding resource
        # cores served = 2 at d = 50 (CP-1 rate 150 / 50 = 3.0); per-core window IOs (B-147)
        self.cp2((1, 1, 0), ((100000, 100000), (49000, 51000), (33000, 34000)))
        self.cp4()
        self.put("pf6.log", pf6())
        # 300 MHz depth-1 path outside L: 28 + 30 + 1 + (3001 - 3000) = 60 cycles
        self.put("pf6/f300.log", pf6(f=300, **{f"{s}_{m}": v for s, v in dict(hop_fetch=30, hop_sqrd=1, hop_ssd=3001).items()
                                               for m in ("min", "med", "max")}))

    def tearDown(self):
        self.tmp.cleanup()

    def test_tables(self):
        r = run(self.d)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        o = r.stdout
        self.assertIn("## CP-1 tile rate (16 saturated cores, 4 KiB reads, L = 10 us,", o)   # k and L from the PERF lines
        self.assertIn("| 300 | read | 600000000 | 2.000 | 150.0 | 150 | +0.0 % | 2.000 / 2.000 | 150.0 / 150.0 |", o)
        self.assertIn("CMD write 1.000", o)                       # binding resource named first
        # port use: memories w/r, mr, tags, fetch per core, mw (record lines per IO = mw / 2 x cycles per IO), dq, RQB, dp, db, rg
        self.assertIn("| 300 | read | 1.000/0.500 | 0.500/0.500 | 0.500/0.500 | 0.500/0.500 | 0.500/0.500 | 0.250 | 8.0, 16, 10.0 % | "
                      "3120-3130 | 0.400 (0.400) | 0.050/0.500 | 0.10/2 | 0.500 | 0.010/0.010 | 0.0020 | 1500 |", o)
        self.assertIn("1.000 / 0.500", o)                         # CMD accesses per IO: 1.0 x 100,000 write cycles / 100,000 IOs
        self.assertIn("## CP-2 saturated cores served (k = 1..3,", o)
        self.assertIn("| 300 | 50 | 6.00 | 2 | 3 | 0.800 (k=3) | 0 | 3.0 | 3.0 | 5.0 |", o)
        self.assertIn("| 300 | 50 | 3 | 33000-34000 | 33333 | 0.990 | 1.020 | 0.980 (k=2) |", o)   # per-core share
        self.assertIn("| 300 | 100 | 2.471 | 121.4 | 2.557 / 2.390 | 117.3 / 125.5 | 150.0 | 0.809 | 15009 | 12287 | 11015 | 0 |", o)
        # Little's law (A-24, k = CORES, no guar= field: every slot usable): 16,384 slots over 30,000 + 60 cycles = 1.835
        # cycles per IO, 163.5 MIOPS
        self.assertIn("| 300 | 16384 | 30000 + 60 | 1.835 | 163.5 | 1.090 | 0.742 |", o)
        self.assertIn("| 1000 | 0 | 64 | 5 | 8-9 (8) | 6 | 9 | 28-29 (28) | 28.0-29.0 | +8..+11 | inside |", o)
        self.assertIn("| 1000 | 0 | 100 | 2 | 10000 |", o)           # PF-6 hops
        self.assertIn("| 300 | 0 | 30 | 1 | 3001 |", o)
        self.assertIn("PERF SUMMARY points=7 sb_errors=0 unfinished=0 duplicates=0", o)

    def test_cp4_bound_k_below_cores(self):
        self.cp4(k=8, guar=256)   # 8 active cores: min(16,384, 12,288 + 8 x 256) = 14,336 slots over 30,060 cycles
        r = run(self.d)
        self.assertEqual(r.returncode, 0, r.stdout)
        self.assertIn("| 300 | 14336 | 30000 + 60 | 2.097 | 143.1 | 0.954 | 0.849 |", r.stdout)

    def test_cp4_bound_pre_a24_log(self):
        self.cp4(slots=None)      # a D-034 log has no slots=: the bound over the pool, 12,288 slots
        r = run(self.d)
        self.assertEqual(r.returncode, 0, r.stdout)
        self.assertIn("| 300 | 12288 | 30000 + 60 | 2.446 | 122.6 | 0.818 | 0.990 |", r.stdout)

    def test_scoreboard_error_fails(self):
        self.put("bad.log", line(var="w50", sb_errors=2, **use()))
        r = run(self.d)
        self.assertEqual(r.returncode, 1)
        self.assertIn("sb_errors=2", r.stdout)

    def test_unfinished_fails(self):
        self.put("bad.log", line(var="err1", ok=0, **use()))
        self.assertEqual(run(self.d).returncode, 1)

    def test_log_without_perf_line_fails(self):
        self.put("cp1/crashed.log", "SCEN FAIL perf seed=1 signal=11\n")
        r = run(self.d)
        self.assertEqual(r.returncode, 1)
        self.assertIn("PERF MISSING", r.stdout)
        self.assertIn("unfinished=1", r.stdout)

    def test_duplicate_point_fails(self):
        self.put("cp1/b.log", line(tdb_ns=512, **use()))   # same point at another t_db: a second run merged in
        r = run(self.d)
        self.assertEqual(r.returncode, 1)
        self.assertIn("PERF DUPLICATE", r.stdout)
        self.assertIn("duplicates=1", r.stdout)

    def test_deeper_run_not_read(self):
        self.put("old/cp1/a.log", line(sb_errors=5, **use()))   # a sibling run below DIR/<kind>/ stays out
        r = run(self.d)
        self.assertEqual(r.returncode, 0, r.stdout)
        self.assertIn("points=7 sb_errors=0", r.stdout)

    def test_gap_in_passing_k(self):
        self.cp2((1, 0, 1), ((100000, 100000), (49000, 51000), (33000, 34000)))   # k = 3 passes after k = 2 failed
        r = run(self.d)
        self.assertEqual(r.returncode, 0, r.stdout)
        self.assertIn("| 300 | 50 | 6.00 | 1 | 2 |", r.stdout)

    def test_empty_dir(self):
        e = os.path.join(self.d, "empty")
        os.makedirs(e)
        r = run(e)
        self.assertEqual(r.returncode, 2)
        self.assertIn("no PERF line", r.stdout)


if __name__ == "__main__":
    unittest.main()
