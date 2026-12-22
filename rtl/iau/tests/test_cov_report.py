import os, subprocess, sys, tempfile, unittest
HERE = os.path.dirname(os.path.abspath(__file__))
REPORT = os.path.normpath(os.path.join(HERE, "..", "cov", "report.py"))
A = "rtl/iau/src/iau2_a.v"
D = "rtl/iau/src/iau2_defs.vh"


def pt(cnt, **kv):
    return "C '" + "".join(f"\x01{k}\x02{v}" for k, v in kv.items()) + f"' {cnt}\n"


def dat(path, *lines):
    with open(path, "w", encoding="latin-1") as f:
        f.write("# SystemC::Coverage-3\n" + "".join(lines))


def run(covdir, excl_text, *extra, env=None):
    ex = os.path.join(covdir, "..", "excl.txt")
    with open(ex, "w") as f:
        f.write(excl_text)
    root = os.path.join(covdir, "..", "root")   # the sources the anchors are read from
    return subprocess.run([sys.executable, "-I", REPORT, covdir, "--exclusions", ex, "--root", root, *extra],
                          capture_output=True, text=True, env=env)


class T(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.cov = os.path.join(self.tmp.name, "cov")
        os.makedirs(os.path.join(self.cov, "s"))
        os.makedirs(os.path.join(self.tmp.name, "root", os.path.dirname(A)))
        with open(os.path.join(self.tmp.name, "root", A), "w") as f:   # line n reads "line n", line 12 the anchored text
            f.write("".join(f"line {n}\n" if n != 12 else "    default: s_d = S_IDLE;\n" for n in range(1, 15)))
        blk = dict(f=A, l=10, n=3, t="branch", page="v_branch/a", o="if", S="10-11", h="TOP.t.u_a")
        cov = dict(f="rtl/iau/sva/c.sv", l=5, n=1, t="user", page="v_user/c", o="c_x", h="TOP.t.u_cov.c_x")
        # run 1: branch taken, scalar a up only, data bus never; run 2: a down, scalar b never
        dat(os.path.join(self.cov, "r1.dat"), pt(2, **blk), pt(0, **cov),
            pt(1, f=A, l=3, n=1, t="toggle", page="v_toggle/a", o="a:0->1", h="TOP.t.u_a"),
            pt(0, f=A, l=3, n=1, t="toggle", page="v_toggle/a", o="a:1->0", h="TOP.t.u_a"),
            pt(1, f=D, l=7, n=2, t="line", page="v_line/a", o="block", S="7", h="TOP.t.u_a"),
            pt(0, f=D, l=7, n=2, t="line", page="v_line/b", o="block", S="7", h="TOP.t.u_b"),
            *[pt(0, f=A, l=4, n=1, t="toggle", page="v_toggle/a", o=f"bus[{b}]:{d}", h="TOP.t.u_a")
              for b in range(2) for d in ("0->1", "1->0")])
        dat(os.path.join(self.cov, "s", "r2.dat"),
            pt(0, f=A, l=3, n=1, t="toggle", page="v_toggle/a", o="a:0->1", h="TOP.t.u_a"),
            pt(3, f=A, l=3, n=1, t="toggle", page="v_toggle/a", o="a:1->0", h="TOP.t.u_a"),
            pt(0, f=A, l=3, n=1, t="toggle", page="v_toggle/a", o="b:0->1", h="TOP.t.u_a"),
            pt(0, f=A, l=3, n=1, t="toggle", page="v_toggle/a", o="b:1->0", h="TOP.t.u_a"))

    def tearDown(self):
        self.tmp.cleanup()

    def test_holes_fail(self):
        r = run(self.cov, "")
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        self.assertIn("HOLE cover TOP.t.u_cov.c_x", r.stdout)
        self.assertIn(f"HOLE toggle {A} TOP.t.u_a b (no 0->1/1->0)\n", r.stdout)
        self.assertNotIn("bus", r.stdout.split("COVER")[1])          # data bits are not holes
        self.assertIn("TOGGLE control bits 1/2", r.stdout)            # a merged over both runs
        self.assertIn("TOGGLE data bits 0/2", r.stdout)               # a 2-bit bus is data
        self.assertIn("BLOCK points 2/2", r.stdout)                   # iau2_defs.vh summed over its two modules
        self.assertIn("COV FAIL holes=2", r.stdout)

    def test_exclusions_pass(self):
        r = run(self.cov, "# reasons\ncover *.u_{cov,x}.c_x | never reached at test parameters\n"
                          f"toggle {A} TOP.t.u_a b | tied off in this test\n")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("COV PASS holes=0", r.stdout)
        self.assertIn("COVER points 0/1 hit; after exclusions 0/0", r.stdout)

    def test_direction(self):
        # c rose once and never fell: a "fall" entry excludes it; a "rise" entry does not, and b (never toggled) keeps its rise hole
        dat(os.path.join(self.cov, "r3.dat"),
            pt(1, f=A, l=3, n=1, t="toggle", page="v_toggle/a", o="c:0->1", h="TOP.t.u_a"),
            pt(0, f=A, l=3, n=1, t="toggle", page="v_toggle/a", o="c:1->0", h="TOP.t.u_a"))
        cov = "cover *.c_x | never reached at test parameters\n"
        r = run(self.cov, cov + f"toggle {A} TOP.t.u_a c fall | c only rises\ntoggle {A} TOP.t.u_a b | tied off\n")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        r = run(self.cov, cov + f"toggle {A} TOP.t.u_a c fall | c only rises\ntoggle {A} TOP.t.u_a b fall | b also never rose\n")
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        self.assertIn(f"HOLE toggle {A} TOP.t.u_a b (no 0->1)\n", r.stdout)
        self.assertNotIn("u_a c", r.stdout)
        r = run(self.cov, cov + f"toggle {A} TOP.t.u_a c rise | c rose: matches no hole\ntoggle {A} TOP.t.u_a b | tied off\n")
        self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
        self.assertIn(f"HOLE toggle {A} TOP.t.u_a c (no 1->0)\n", r.stdout)

    def test_bad_exclusions(self):
        self.assertEqual(run(self.cov, "cover *.c_x\n").returncode, 2)               # no reason
        self.assertEqual(run(self.cov, "cover *.c_y | typo\n").returncode, 2)        # matches nothing
        self.assertEqual(run(self.cov, "line *.c_x | wrong kind\n").returncode, 2)
        r = run(self.cov, f"block {A}:10:* @ line 10 | the point is hit: stale\n")
        self.assertEqual(r.returncode, 2)
        self.assertIn("matches no hole", r.stdout)
        self.assertEqual(run(self.cov, f"toggle {A} TOP.t.u_a b[0:0] | no range syntax: literal, matches nothing\n").returncode, 2)

    def unhit_case(self):
        # a case arm on line 12 never taken: its line holds only that point
        dat(os.path.join(self.cov, "r4.dat"), pt(0, f=A, l=12, n=5, t="line", page="v_line/a", o="case", S="12", h="TOP.t.u_a"))
        return "cover *.c_x | never reached\n" + f"toggle {A} TOP.t.u_a b | tied off\n"

    def test_block_exclusion(self):
        base = self.unhit_case()
        r = run(self.cov, base)
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        self.assertIn(f"HOLE block {A}:12:5 line:case TOP.t.u_a", r.stdout)
        r = run(self.cov, base + f"block {A}:{{11,12}}:* line:case * @ line | no: line 12 lacks the anchor\n")
        self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
        self.assertIn(f"{A}:12 does not contain the anchor", r.stdout)
        r = run(self.cov, base + f"block {A}:12:* line:case * | no anchor\n")
        self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
        self.assertIn("needs an anchor", r.stdout)
        r = run(self.cov, base + f"block {A}:12:* line:case * @ s_d = S_IDLE; | default arm: unreachable\n")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("COV PASS holes=0", r.stdout)
        # LINE: line 12's only point is excluded, so the line leaves the denominator (lines 7 and 10-11 stay, all hit)
        self.assertIn("LINE lines 3/4 75.00 %; after exclusions 3/3 100.00 %", r.stdout)
        self.assertIn("BLOCK points 2/3 66.67 %; after exclusions 2/2 100.00 %", r.stdout)   # the defs line is one point

    def test_source_prefix(self):
        # the same point under "./rtl/..." and an absolute path of another tree is the one RTL point
        for f in ("./" + A, "/elsewhere/export/" + A):
            dat(os.path.join(self.cov, "r5.dat"), pt(1, f=f, l=12, n=5, t="line", page="v_line/a", o="case", S="12", h="TOP.t.u_a"))
            r = run(self.cov, "")
            self.assertIn("BLOCK points 3/3", r.stdout, f)

    def test_die(self):
        empty = os.path.join(self.tmp.name, "empty")
        os.makedirs(empty)
        r = run(empty, "")
        self.assertEqual(r.returncode, 2)
        self.assertIn("no .dat files", r.stdout)
        r = run(self.cov, "", "--expect-files", "3")
        self.assertEqual(r.returncode, 2)
        self.assertIn("2 .dat files", r.stdout)
        self.assertNotEqual(run(self.cov, "", "--expect-files", "2").returncode, 2)
        for tool in ("false", os.path.join(self.tmp.name, "no_such_tool")):
            r = run(self.cov, "", env=dict(os.environ, VERILATOR_COVERAGE=tool))
            self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
            self.assertIn("COV ERROR", r.stdout)
        users = os.path.join(self.tmp.name, "users")   # only user covers: no RTL source point
        os.makedirs(users)
        dat(os.path.join(users, "u.dat"), pt(1, f="rtl/iau/sva/c.sv", l=5, n=1, t="user", page="v_user/c", o="c_x", h="TOP.c_x"),
            pt(1, f="rtl/elsewhere/x.v", l=3, n=1, t="line", page="v_line/x", o="block", S="3", h="TOP.x"))
        r = run(users, "")
        self.assertEqual(r.returncode, 2, r.stdout + r.stderr)
        self.assertIn("no line or block point", r.stdout)


if __name__ == "__main__":
    unittest.main()
