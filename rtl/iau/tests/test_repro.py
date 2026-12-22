"""run_regress.sh --repro (plan Task 29): the id list parses, a rerun that differs fails, and --from-results gives every value of the
results table exactly.

The table (docs/superpowers/iau2/rtl/RESULTS.md) and the stored results are local, never committed: the table test skips, with a
NOTE line on stderr, where the table is absent (a git archive export, Gate 5 --clean-tree)."""
import contextlib, io, os, re, subprocess, sys, tempfile, unittest

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
TABLE = os.path.join(REPO, "docs/superpowers/iau2/rtl/RESULTS.md")
sys.path.insert(0, os.path.join(REPO, "rtl/iau"))
import repro as rp  # noqa: E402  (the module; repro() below runs the command)


def repro(*args):
    return subprocess.run(["bash", "rtl/iau/run_regress.sh", "--repro", *args], cwd=REPO, capture_output=True, text=True)


class T(unittest.TestCase):
    def test_list_parses(self):
        r = repro("list")
        self.assertEqual(r.returncode, 0, r.stderr)
        groups, ids = {}, {}
        for line in r.stdout.splitlines():
            m = re.fullmatch(r'REPRO_GROUP (\S+) est_wall_s=(\d+) ids=(\d+) what="[^"]+" cmd: (.+)', line)
            if m:
                groups[m.group(1)] = int(m.group(3))
                self.assertTrue(m.group(4).startswith("rm -rf results/iau_rtl/"), line)   # outputs cleared before a rerun
                continue
            m = re.fullmatch(r"REPRO_ID (\S+) group=(\S+) unit=(\S+) est_wall_s=(\d+) source=(\S+)", line)
            self.assertTrue(m, f"unparsed line: {line}")
            self.assertNotIn(m.group(1), ids)
            ids[m.group(1)] = m.group(2)
        self.assertTrue(ids and groups)
        for g, n in groups.items():
            self.assertEqual(n, sum(v == g for v in ids.values()), g)
        self.assertEqual(set(ids.values()), set(groups))

    def test_unknown_id_refused(self):
        self.assertEqual(repro("no_such_id", "--from-results").returncode, 2)

    def test_rerun_diff_stale_and_miss(self):
        """A fresh value unlike the stored one prints DIFF and exits 1; the group's old output is removed before the rerun (a step
        that writes nothing fails the id instead of reading a stale file); a KeyError in one id is a miss, and the rest still run."""
        cwd, guard = os.getcwd(), rp.guard
        with tempfile.TemporaryDirectory() as d:
            stored, out = os.path.join(d, "stored"), os.path.join(d, "out")
            os.makedirs(out)
            for path in (stored, os.path.join(out, "stale")):
                with open(path, "w") as fh:
                    fh.write("1\n")
            val = lambda p: rp.text(p).strip()
            rp.group("t_syn", 1, "synthetic", [out], f"mkdir -p {out}", f"echo 2 > {out}/fresh")
            rp.rid("t_diff", "t_syn", "n", [(stored, f"{out}/fresh")], val)
            rp.rid("t_stale", "t_syn", "n", [(stored, f"{out}/stale")], val)
            rp.rid("t_key", "t_syn", "n", [(stored, f"{out}/fresh")], lambda p: {}["x"])
            rp.guard, buf = (lambda: 0), io.StringIO()
            try:
                with contextlib.redirect_stdout(buf):
                    rc = rp.main(["t_syn"])
            finally:
                rp.guard = guard
                os.chdir(cwd)
                for i in ("t_diff", "t_stale", "t_key"):
                    del rp.IDS[i]
                del rp.GROUPS["t_syn"]
        o = buf.getvalue()
        self.assertEqual(rc, 1, o)
        self.assertIn("REPRO_CMP t_diff stored=1 DIFF", o)
        self.assertRegex(o, r"REPRO FAIL t_stale Miss: no file \S+/stale")
        self.assertIn("REPRO FAIL t_key KeyError", o)
        self.assertIn("REPRO DONE ids=3 failed=2 diff=1", o)

    def test_run_dependent_varies(self):
        """A RUNDEP id with a rerun value unlike the stored one prints varies and does not count as a diff."""
        cwd, guard = os.getcwd(), rp.guard
        with tempfile.TemporaryDirectory() as d:
            stored, out = os.path.join(d, "stored"), os.path.join(d, "out")
            with open(stored, "w") as fh:
                fh.write("1\n")
            rp.group("t_rd", 1, "synthetic", [out], f"mkdir -p {out}", f"echo 2 > {out}/fresh")
            rp.rid("t_var", "t_rd", "n", [(stored, f"{out}/fresh")], lambda p: rp.text(p).strip())
            rp.RUNDEP.add("t_var")
            rp.guard, buf = (lambda: 0), io.StringIO()
            try:
                with contextlib.redirect_stdout(buf):
                    rc = rp.main(["t_rd"])
            finally:
                rp.guard = guard
                os.chdir(cwd)
                rp.RUNDEP.discard("t_var")
                del rp.IDS["t_var"], rp.GROUPS["t_rd"]
        self.assertEqual(rc, 0, buf.getvalue())
        self.assertIn("REPRO_CMP t_var stored=1 varies", buf.getvalue())
        self.assertIn("diff=0", buf.getvalue())

    def test_from_results_equals_table(self):
        if not os.path.isfile(TABLE):
            print(f"NOTE test_repro: no results table at {TABLE} (local document): table check skipped", file=sys.stderr)
            self.skipTest("no results table here (local document)")
        rows = {}
        with open(TABLE) as fh:
            for line in fh:
                c = [x.strip() for x in line.split("|")]
                if len(c) > 4 and re.fullmatch(r"`[A-Za-z0-9_.]+`", c[1]):
                    self.assertNotIn(c[1], rows)
                    rows[c[1].strip("`")] = (c[3].strip("`"), c[4])
        r = repro("all", "--from-results")
        self.assertEqual(r.returncode, 0, r.stdout[-2000:] + r.stderr)
        got = {}
        for line in r.stdout.splitlines():
            m = re.fullmatch(r"REPRO (\S+) (\S+) (\S+) source=\S+", line)
            if m:
                got[m.group(1)] = (m.group(2), m.group(3))
        self.assertEqual(sorted(got), sorted(rows), "table ids and repro ids differ")
        for i, (v, u) in got.items():
            self.assertEqual(rows[i], (v, u), i)


if __name__ == "__main__":
    unittest.main()
