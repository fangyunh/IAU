import importlib.util, os, re, shutil, subprocess, sys, tempfile, unittest
HERE = os.path.dirname(os.path.abspath(__file__))
RDIR = os.path.normpath(os.path.join(HERE, "..", "replay"))
REPO = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
CMP = os.path.join(RDIR, "cmp_replay.py")
GEN = os.path.join(RDIR, "gen_trace.py")
sys.path.insert(0, os.path.join(HERE, "..", "layout"))
import iau2_layout as L


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


cmp = load(CMP, "cmp_replay")
gen = load(GEN, "gen_trace")
R1 = "00" * 8 + "11223344" + "0000" + "05" + "01"        # plain record: cb_arg 0, cdw0, status 0, cb_idx 5, VALID
R2 = "aa" * 8 + "00000000" + "0000" + "06" + "03" + "bb" * 16  # an exception: record (VALID | EXC) + its second position
CMD = "02" + "00" * 63
CNT = "".join(f"CNT {n} 0\n" for n in cmp.CNT_COMMON)
OUT = f"""FET 0 3 1
REC 0 7 {R1}
REC 0 7 {R2}
REC 1 9 {R1}
CMD 0 0 {CMD}
LST 0 0 8 0 400000001000
LST 0 0 8 1 400000002000
DBV 0 sq 5 1
DBV 0 cq 9 1
{CNT}END events=12
"""
TRACE = ["CFG 4000 10 100 20 2 200 0", "ATTACH 0 1 9 10000 2", "REG 0", "MEM 100800000 " + "00" * 64,
         "DESC 0 701000001 0 400000000000 10001", "DB 0", "CTL 0 80 80 10001 0 0", "CTL 0 83 83 - 0 c0", "SQRD 0 40",
         "LIST 0 0 0 4", "CPL 0 0 0 0", "TIME f4240", "# comment", ""]


def mutate(text, old, new, count=1):
    assert old in text
    return text.replace(old, new, count)


class Parse(unittest.TestCase):
    def test_out(self):
        o = cmp.parse_out(OUT.splitlines())
        self.assertEqual(o.events, 12)
        self.assertEqual(sum(sum(c.values()) for c in o.rec.values()), 3)
        self.assertEqual(o.rec[(0, 7)][R2], 1)
        self.assertEqual(o.fet, {(0, 3): 1})
        self.assertEqual(o.cmd, {(0, 0): CMD})
        self.assertEqual(o.dbv, {(0, "sq", 5): 1, (0, "cq", 9): 1})
        self.assertEqual(sum(o.lst.values()), 2)
        self.assertEqual(o.cnt, {n: 0 for n in cmp.CNT_COMMON})
        self.assertEqual(o.err, [])
        self.assertEqual(o.noop, [])

    def test_bad_lines(self):
        for bad in ("REC 0 7 12", "XYZ 1", "CMD 0 0 00", "DBV 0 xx 1 1", "FET 0 1", "LST 0 0 1 2", "LST 0 0 1 2 zz",
                    "CNT dropped", "CNT dropped x", "NOOP"):
            with self.assertRaises(ValueError, msg=bad):
                cmp.parse_out([bad, "END events=1"])

    def test_duplicates_raise(self):
        for dup in ("FET 0 3 1", "DBV 0 sq 5 1", f"CMD 0 0 {CMD}", "CNT dropped 0"):
            with self.assertRaises(ValueError, msg=dup):
                cmp.parse_out(OUT.replace("END", dup + "\nEND").splitlines())

    def test_trace(self):
        ev = cmp.parse_trace(TRACE)
        self.assertEqual(ev[0][1], "CFG")
        self.assertEqual(len(ev), 12)
        self.assertEqual(ev[-1][0], 12)          # event number = line number
        h = TRACE[:1]
        for bad in (["REG 0"], h + ["DB"], h + ["CTL 0 80 81 - 0 0"], h + ["MEM 0 00"], h + ["NOPE 1"],
                    h + ["CFG 1 1 1 1 1 1 1"], h + ["SQRD 0 zz"], h + ["SQRD 0 -1"], h + ["SQRD 0 0x4"],
                    h + ["MEM 0 " + "zz" * 64], h + ["MEM 0 " + "00" * 63], h + ["MEM 0 " + "00" * 65],
                    h + ["TIME ffffffffff"], h + ["CPL 0 0 10000 0"], h + ["ATTACH 0 1 9 10000 4"],
                    h + ["ATTACH 80 1 9 10000 2"], h + ["DESC 0 1 0 0 11223344556677889"], h + ["CTL 0 80 80 10001 - 0"],
                    h + ["DB -"], []):
            with self.assertRaises(ValueError, msg=str(bad)):
                cmp.parse_trace(bad)


class Compare(unittest.TestCase):
    def mm(self, a, b):
        return cmp.compare(cmp.parse_out(a.splitlines()), cmp.parse_out(b.splitlines()))[0]

    def test_equal(self):
        self.assertEqual(self.mm(OUT, OUT), 0)

    def test_order_inside_an_event(self):
        swapped = OUT.replace(f"REC 0 7 {R1}\nREC 0 7 {R2}", f"REC 0 7 {R2}\nREC 0 7 {R1}")
        self.assertNotEqual(swapped, OUT)
        self.assertEqual(self.mm(OUT, swapped), 0)

    def test_changed_record_fails(self):
        self.assertGreater(self.mm(OUT, mutate(OUT, f"REC 0 7 {R1}", "REC 0 7 " + R1[:-2] + "03")), 0)

    def test_record_in_another_event_fails(self):
        self.assertGreater(self.mm(OUT, mutate(OUT, f"REC 1 9 {R1}", f"REC 1 10 {R1}")), 0)

    def test_record_of_another_core_fails(self):
        self.assertGreater(self.mm(OUT, mutate(OUT, f"REC 1 9 {R1}", f"REC 2 9 {R1}")), 0)

    def test_duplicate_record_fails(self):
        self.assertGreater(self.mm(OUT, OUT.replace("END", f"REC 1 9 {R1}\nEND")), 0)

    def test_cmd_fet_dbv_end_err(self):
        for a, b in ((f"CMD 0 0 {CMD}", "CMD 0 0 " + CMD[:-2] + "01"), (f"CMD 0 0 {CMD}", f"CMD 0 1 {CMD}"),
                     ("FET 0 3 1", "FET 0 3 2"), ("FET 0 3 1", "FET 0 4 1"), ("DBV 0 sq 5 1", "DBV 0 sq 5 2"),
                     ("DBV 0 cq 9 1", "DBV 1 cq 9 1"), ("END events=12", "END events=11"), ("END events=12\n", "")):
            self.assertGreater(self.mm(OUT, mutate(OUT, a, b)), 0, f"{a} -> {b}")
        self.assertGreater(self.mm(OUT, OUT.replace("END", "ERR 4 model: something\nEND")), 0)

    def test_dbv_sq_cq_swap_fails(self):
        swapped = OUT.replace("DBV 0 sq 5 1\nDBV 0 cq 9 1", "DBV 0 cq 5 1\nDBV 0 sq 9 1")
        self.assertNotEqual(swapped, OUT)
        self.assertGreater(self.mm(OUT, swapped), 0)

    def test_list_entries(self):
        for a, b in (("LST 0 0 8 1 400000002000", "LST 0 0 8 1 400000003000"),   # content
                     ("LST 0 0 8 1 400000002000", "LST 0 0 9 1 400000002000"),   # event
                     ("LST 0 0 8 1 400000002000", "LST 0 1 8 1 400000002000"),   # command
                     ("LST 0 0 8 1 400000002000\n", "")):                        # missing
            self.assertGreater(self.mm(OUT, mutate(OUT, a, b)), 0, f"{a} -> {b}")

    def test_counters(self):
        self.assertGreater(self.mm(OUT, mutate(OUT, "CNT late 0", "CNT late 1")), 0)
        self.assertGreater(self.mm(OUT, mutate(OUT, "CNT stale 0\n", "")), 0)   # a common counter missing on one side
        one = OUT.replace("END", "CNT busy 7\nEND")                           # one side only: listed, not compared
        self.assertEqual(self.mm(OUT, one), 0)

    def test_attribution(self):
        o = cmp.parse_out(OUT.splitlines())
        self.assertEqual(cmp.compare(o, o, attrib=[(7, 0, 0), (9, 1, 0)])[0], 0)       # R1: cb_arg 0
        self.assertEqual(cmp.compare(o, o, attrib=[(7, 0, 0xaaaaaaaaaaaaaaaa)])[0], 0)  # R2's
        self.assertEqual(cmp.compare(o, o, attrib=[(7, 0, 5)])[0], 2)                  # neither side has it
        self.assertEqual(cmp.compare(o, o, attrib=[(8, 0, 0)])[0], 2)                  # another event
        self.assertEqual(cmp.cpl_attrib(["CPL 0 0 0 0 # io 1 ab", "CPL 0 1 0 0", "CPL 0 2 0 0 # x"]), [(1, 1, 0xab)])
        with self.assertRaises(ValueError):
            cmp.cpl_attrib(["CPL 0 0 0 0 # io zz"])

    def test_noop_fails(self):
        n = OUT.replace("END", "NOOP 11 CPL 0 5\nEND")
        self.assertGreater(self.mm(n, n), 0)


class Cli(unittest.TestCase):
    def write(self, d, n, model, rtl, rc=("0", "0"), trace="CFG 4000 10 100 20 2 200 0\n"):
        with open(os.path.join(d, n + ".trace"), "w") as f:
            f.write(trace)
        for side, text, code in (("model", model, rc[0]), ("rtl", rtl, rc[1])):
            with open(os.path.join(d, f"{n}.{side}.out"), "w") as f:
                f.write(text)
            if code is not None:
                with open(os.path.join(d, f"{n}.{side}.rc"), "w") as f:
                    f.write(code + "\n")

    def run_cmp(self, d, *extra):
        return subprocess.run([sys.executable, "-I", CMP, "--traces", d, "--out", d, *extra], capture_output=True, text=True)

    def run_dir(self, model, rtl, *extra, rc=("0", "0")):
        with tempfile.TemporaryDirectory() as d:
            self.write(d, "t1", model, model)
            self.write(d, "t2", model, rtl, rc)
            return self.run_cmp(d, *extra)

    def test_pass(self):
        r = self.run_dir(OUT, OUT, "--wall", "7")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn(f"REPLAY PASS traces=2 records=6 cmds=2 lst=4 cnt={2 * len(cmp.CNT_COMMON)} attributed=0 mismatches=0 "
                      "wall=7", r.stdout)

    def test_min_records(self):  # the record floor (run_replay.sh --min-records)
        r = self.run_dir(OUT, OUT, "--min-records", "7")
        self.assertEqual(r.returncode, 1, r.stdout)
        self.assertIn("below the floor --min-records 7", r.stdout)
        self.assertEqual(self.run_dir(OUT, OUT, "--min-records", "6").returncode, 0)

    def test_cpl_attribution(self):  # a CPL's intended IO must be in a record of that event
        for cb, rc in (("0", 0), ("5", 1)):
            with tempfile.TemporaryDirectory() as d:
                tr = "CFG 4000 10 100 20 2 200 0\n" + "\n" * 5 + f"CPL 0 0 0 0 # io 0 {cb}\n"   # event 7
                self.write(d, "t1", OUT, OUT, trace=tr)
                r = self.run_cmp(d)
                self.assertEqual(r.returncode, rc, r.stdout)
                self.assertIn("attributed=1", r.stdout)

    def test_changed_record_fails(self):
        r = self.run_dir(OUT, mutate(OUT, f"REC 0 7 {R2}", "REC 0 7 " + R2.replace("bb", "bc", 1)))
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        self.assertIn("REPLAY FAIL traces=2 records=6 cmds=2", r.stdout)
        self.assertIn("mismatches=2", r.stdout)
        self.assertIn("CMP t2 FAIL", r.stdout)

    def test_exit_codes(self):
        for rc in (("1", "0"), ("0", "139"), ("0", None), ("x", "0")):
            r = self.run_dir(OUT, OUT, rc=rc)
            self.assertEqual(r.returncode, 1, f"{rc}: {r.stdout}")
            self.assertIn("CMP t2 FAIL", r.stdout)

    def test_counters_one_side_listed(self):
        r = self.run_dir(OUT, OUT.replace("END", "CNT busy 3\nEND"))
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("rtl_only=busy", r.stdout)

    def test_no_records_no_cmds_fails(self):
        empty = CNT + "END events=1\n"
        r = self.run_dir(empty, empty)
        self.assertEqual(r.returncode, 1, r.stdout)
        self.assertIn("no records and no commands", r.stdout)

    def test_exclusion_is_named(self):
        r = self.run_dir(OUT, "", "--exclude", "t2=D-RC-9 PT_N bound")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("REPLAY EXCLUDED t2 D-RC-9 PT_N bound", r.stdout)
        self.assertIn("REPLAY PASS traces=1 records=3 cmds=1", r.stdout)
        self.assertIn("excluded=1", r.stdout)

    def test_unused_exclusion_fails(self):
        r = self.run_dir(OUT, OUT, "--exclude", "t9=none")
        self.assertEqual(r.returncode, 1, r.stdout)
        self.assertIn("--exclude names no trace: t9", r.stdout)

    def test_all_excluded_fails(self):
        r = self.run_dir(OUT, OUT, "--exclude", "t1=a", "--exclude", "t2=b")
        self.assertEqual(r.returncode, 1, r.stdout)
        self.assertIn("REPLAY FAIL traces=0", r.stdout)

    def test_missing_output_fails(self):
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, "t1.trace"), "w") as f:
                f.write("CFG 4000 10 100 20 2 200 0\n")
            r = self.run_cmp(d)
            self.assertEqual(r.returncode, 1)
            self.assertIn("REPLAY FAIL traces=1", r.stdout)

    def test_malformed_trace_fails(self):
        with tempfile.TemporaryDirectory() as d:
            self.write(d, "t1", OUT, OUT, trace="CFG 4000 10 100 20 2 200 0\nSQRD 0 -1\n")
            r = self.run_cmp(d)
            self.assertEqual(r.returncode, 1, r.stdout)
            self.assertIn("CMP t1 FAIL trace", r.stdout)
            c = self.run_cmp(d, "--check")
            self.assertEqual(c.returncode, 1, c.stdout)
            self.assertIn("TRACE BAD t1", c.stdout)
            self.write(d, "t1", OUT, OUT)
            c = self.run_cmp(d, "--check")
            self.assertEqual(c.returncode, 0, c.stdout)
            self.assertIn("TRACES OK traces=1", c.stdout)


@unittest.skipUnless(shutil.which("gcc"), "gcc not found")
class ModelReplay(unittest.TestCase):
    """model_replay.c under ASan and UBSan: bounds, validation, stop rules, outputs (S1, S2, S5, M1, M2)."""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.bin = os.path.join(cls.tmp.name, "model_replay")
        r = subprocess.run(["gcc", "-std=gnu11", "-D_GNU_SOURCE", "-Wall", "-Wextra", "-Werror", "-O1", "-g",
                            "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-I", os.path.join(REPO, "spdk/include"),
                            "-I", os.path.join(REPO, "spdk/lib/nvmf"), "-I", os.path.join(REPO, "rtl/iau/layout"),
                            os.path.join(RDIR, "model_replay.c"), os.path.join(REPO, "spdk/lib/nvmf/vfio_user_iau2_core.c"),
                            "-o", cls.bin], capture_output=True, text=True)
        assert r.returncode == 0, r.stderr

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def play(self, lines):
        t = os.path.join(self.tmp.name, "t.trace")
        o = os.path.join(self.tmp.name, "t.out")
        with open(t, "w") as f:
            f.write("\n".join(lines) + "\n")
        r = subprocess.run([self.bin, t, o], capture_output=True, text=True)
        self.assertNotIn("runtime error", r.stderr)
        self.assertNotIn("AddressSanitizer", r.stderr)
        with open(o) as f:
            return r.returncode, cmp.parse_out(f.read().splitlines())

    HEAD = ["CFG 4000 10 100 20 2 200 0", "ATTACH 0 1 9 10000 2", "REG 0"]

    def test_ctl_drive_beyond_drives(self):  # M1: CTL DOWN / DRIVE_RETRY_ALL of drive 0x7f
        ctl = []
        for i, op in enumerate((0x83, 0x84, 0x83, 0x85)):
            ctl += [f"CTL 0 {op:x} {op | 0x7F << 16:x} - 0 {0xc0 + i:x}", "DB 0"]
        rc, o = self.play(self.HEAD + ctl)
        self.assertEqual((rc, o.err), (0, []))
        self.assertEqual(o.events, 11)

    def test_malformed_stops(self):  # S1: ERR, END, exit 1 at the first malformed event
        for bad in ("SQRD 0 -1", "MEM 0 " + "zz" * 64, "MEM 0 " + "00" * 63, "TIME ffffffffff", "ATTACH 1 2 1f 10 2",
                    "CPL 0 0 10000 0", "DB x", "NOPE 1", "CFG 4000 10 100 20 2 200 0"):
            rc, o = self.play(self.HEAD + [bad, "DB 0"])
            self.assertEqual(rc, 1, bad)
            self.assertEqual(len(o.err), 1, bad)
            self.assertEqual(o.events, 4, bad)   # stopped there: DB 0 after it not counted

    def test_noops_and_counters(self):  # S5, S2
        rc, o = self.play(self.HEAD + ["CPL 0 5 0 0", "LIST 0 0 0 1"])
        self.assertEqual(rc, 0)
        self.assertEqual(len(o.noop), 2)
        self.assertEqual(set(cmp.CNT_COMMON), set(o.cnt))

    def test_list_entries(self):  # S2: LST per page-list entry of a 16 KiB read (3 entries)
        rc, o = self.play(self.HEAD + ["DESC 0 1f000001 0 400000000000 10001", "DB 0", "SQRD 0 1", "LIST 0 0 0 3",
                                       "CPL 0 0 0 0"])
        self.assertEqual((rc, o.err, o.noop), (0, [], []))
        self.assertEqual(sorted((q, k, ev, i) for q, k, ev, i, _ in o.lst), [(0, 0, 7, 0), (0, 0, 7, 1), (0, 0, 7, 2)])
        self.assertEqual(sorted(e for *_, e in o.lst), [0x400000001000, 0x400000002000, 0x400000003000])


RUN_REPLAY = os.path.join(RDIR, "run_replay.sh")
with open(RUN_REPLAY) as _f:   # the wrap list of run_replay.sh (one source)
    _m = re.search(r"^WRAPS=\(([^)]*)\)", _f.read(), re.M)
WRAPS = tuple(_m.group(1).split())
INC = ["-I", os.path.join(REPO, "spdk/include"), "-I", os.path.join(REPO, "spdk/lib/nvmf"), "-I",
       os.path.join(REPO, "rtl/iau/layout")]
CORE = os.path.join(REPO, "spdk/lib/nvmf/vfio_user_iau2_core.c")
SAN = ["-O1", "-g", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"]


def no_wrap_cross(tc, lines):
    """Every SQRD reads at most 64 commands and never past its queue's end (positions per queue counted)."""
    pos = {}
    for ln in lines:
        s = ln.split("#", 1)[0].split()
        if s and s[0] == "SQRD":
            q, n = int(s[1], 16), int(s[2], 16)
            tc.assertTrue(1 <= n <= gen.SQRD_MAX and pos.get(q, 0) % gen.POS + n <= gen.POS, ln)
            pos[q] = pos.get(q, 0) + n


def model_replay_bin(d, san=False):
    exe = os.path.join(d, "model_replay")
    r = subprocess.run(["gcc", "-std=gnu11", "-D_GNU_SOURCE", "-Wall", "-Wextra", "-Werror", *(SAN if san else ["-O2"]), *INC,
                        os.path.join(RDIR, "model_replay.c"), CORE, "-o", exe], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return exe


@unittest.skipUnless(shutil.which("gcc"), "gcc not found")
class Capture(unittest.TestCase):
    """capture.c on testbed streams of the C model (tests/capture_cases.c, ASan + UBSan): conversion to the replayers'
    coordinates, every rule the capture applies, and the model replay of each trace (no ERR or NOOP, every CPL's
    intended IO in its record: cmp_replay.py's standing attribution check, which also cross-checks capture.c's pick
    against the C model's)."""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.exe = os.path.join(cls.tmp.name, "capture_cases")
        r = subprocess.run(["gcc", "-std=gnu11", "-D_GNU_SOURCE", "-Wall", "-Wextra", "-Werror", *SAN, *INC,
                            os.path.join(HERE, "capture_cases.c"), os.path.join(RDIR, "capture.c"), CORE,
                            "-Wl," + ",".join("--wrap=" + w for w in WRAPS), "-o", cls.exe], capture_output=True, text=True)
        assert r.returncode == 0, r.stderr
        cls.mr = model_replay_bin(cls.tmp.name)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def cap(self, scen, name=None, maxios=None, prep=None, rc=0):
        """(log fields of the CAPTURE line, trace lines, run) of one scenario."""
        d = tempfile.mkdtemp(dir=self.tmp.name)
        name = name or scen
        if prep:
            prep(d)
        env = dict(os.environ, CAPTURE_DIR=d, CAPTURE_TAG="unit", CAPTURE_PICK=f"1:{name}" + (f":{maxios}" if maxios else ""))
        r = subprocess.run([self.exe, scen], env=env, capture_output=True, text=True)
        self.assertEqual(r.returncode, rc, r.stdout + r.stderr)
        if rc:
            return None, None, r
        with open(os.path.join(d, "unit.capture.log")) as f:
            line = next(x for x in f.read().splitlines() if x.startswith(f"CAPTURE cap_{name} "))
        head, _, why = line.partition(" why=")
        tok = head.split()
        log = dict(x.split("=", 1) for x in tok if "=" in x)
        log["status"], log["why"] = tok[3], why
        self.assertIn("CAPTURE_INSTANCE 1", r.stdout)
        if os.path.islink(os.path.join(d, f"cap_{name}.trace")):
            return log, None, r                  # the trace went to /dev/full (reading it never ends)
        with open(os.path.join(d, f"cap_{name}.trace")) as f:
            lines = f.read().splitlines()
        self.assertTrue(lines[-1].startswith(f"# CAPTURE {log['status']} "), lines[-1])
        return log, lines, r

    def replay(self, lines):
        """The model replay of a trace: clean, every CPL attributed; its output."""
        cmp.parse_trace(lines)
        no_wrap_cross(self, lines)
        t = os.path.join(tempfile.mkdtemp(dir=self.tmp.name), "t.trace")
        with open(t, "w") as f:
            f.write("\n".join(lines) + "\n")
        r = subprocess.run([self.mr, t, t + ".out"], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        with open(t + ".out") as f:
            o = cmp.parse_out(f.read().splitlines())
        self.assertEqual((o.err, o.noop), ([], []))
        at = cmp.cpl_attrib(lines)
        self.assertEqual(len(at), sum(1 for x in lines if x.startswith("CPL ")))
        bad, notes = cmp.compare(o, o, attrib=at)
        self.assertEqual(bad, 0, notes)
        return o

    @staticmethod
    def ev(lines, kind=None):
        e = [x for x in lines if x and not x.startswith("#")]
        return [x for x in e if x.split()[0] == kind] if kind else e

    def descs(self, lines):
        return [int(x.split()[5], 16) for x in self.ev(lines, "DESC")]

    def test_cid_and_slot_conversion(self):
        log, lines, _ = self.cap("conv", "unit")
        self.assertEqual((log["status"], log["ios"]), ("OK", "3"))
        st = f"{L.status_word(0x04, 0):x}"                 # Data Transfer Error, phase clear
        self.assertEqual(self.ev(lines), ["CFG 4000 10 100 20 2 200 0", "ATTACH 0 1 9 100 2", "REG 0",
                                          "DESC 0 7000001 0 100000 a0", "DESC 0 7000001 1 101000 b0", "DB 0",
                                          "SQRD 1 1", "CPL 1 0 0 55 # io 0 b0",          # B: queue 1, k 0
                                          "DESC 0 7000001 2 102000 c0", "DB 0",
                                          "SQRD 0 1", "SQRD 1 1",                         # A on queue 0; C from queue 1
                                          f"CPL 1 1 {st} 67 # io 0 c0", "CPL 0 0 0 66 # io 0 a0",  # C: replay queue 1, k 1
                                          f"CTL 0 81 {0x81 | 0x04 << 25:x} c0 0 0", "DB 0"])  # GIVEUP names C's cb_arg
        out = self.replay(lines)
        self.assertEqual(len(out.cmd), 3)
        recs = [x for c in out.rec.values() for x in c.elements()]
        self.assertEqual(len(recs), 4)                     # A, B, C's ERROR notice (two positions), C's GIVEUP record
        self.assertEqual(sum(len(x) == 64 for x in recs), 1)

    def test_retry_reappend(self):
        log, lines, _ = self.cap("retry")
        e = self.ev(lines)
        i = e.index("CTL 0 80 80 a0 0 0")
        self.assertEqual(e[i - 2:i + 4], ["SQRD 0 1", "CPL 0 0 8 11 # io 0 a0", "CTL 0 80 80 a0 0 0", "DB 0", "SQRD 0 1",
                                          "CPL 0 1 0 22 # io 0 a0"])  # resent: replay queue 0, k 1
        self.assertEqual((log["status"], log["notices"], log["decisions"]), ("OK", "1", "1"))
        self.assertEqual(len(self.replay(lines).cmd), 2)

    def test_alike_order(self):  # FLUSH, DSM, PASSTHRU reach the replay drive after the READ admitted before them
        log, lines, _ = self.cap("alike")
        self.assertEqual(log["status"], "OK")
        self.assertEqual(self.ev(lines, "SQRD"), ["SQRD 0 1", "SQRD 1 1"] * 3)
        e = self.ev(lines)
        for r in range(3):
            i = e.index(next(x for x in e if x.startswith("DESC") and x.endswith(f" {0x20 + r:x}")))
            self.assertEqual(e[i + 1:i + 4], ["DB 0", "SQRD 0 1", "SQRD 1 1"])
        self.assertEqual(len(self.ev(lines, "MEM")), 1)   # the pass-through's command
        self.assertEqual(len(self.replay(lines).cmd), 6)

    def test_mem_and_sgl_by_io(self):  # MEM for a pass-through and SGL lists; the wrong list named by its IO (F)
        log, lines, _ = self.cap("sgl")
        self.assertEqual((log["status"], log["sgl_wrong"]), ("OK", "1"))
        mem = {int(x.split()[1], 16): bytes.fromhex(x.split()[2]) for x in self.ev(lines, "MEM")}
        self.assertEqual(len(mem), 3)
        e = self.ev(lines)
        for x in self.ev(lines, "DESC"):
            buf = int(x.split()[4], 16)
            self.assertIn(buf, mem)
            self.assertLess(e.index(next(m for m in e if m.startswith(f"MEM {buf:x} "))), e.index(x))
        lists = sorted(b for b in mem if b != min(mem))
        self.assertEqual([sum(int.from_bytes(mem[b][16 * i + 8:16 * i + 12], "little") for i in range(3)) for b in lists],
                         [2048, 1536])
        s3 = [x.split() for x in lines if x.startswith("# S3 ")]
        self.assertEqual([x[7] for x in s3], ["32"])                       # the wrong list's IO, not only a count
        q, k = int(s3[0][3]), int(s3[0][5])
        self.assertTrue(next(x for x in lines if x.endswith("# io 0 32")).startswith(f"CPL {q:x} {k:x} 0 "))
        self.replay(lines)

    def test_sgl_unreadable_invalid(self):  # F: a list host_ptr cannot give, or longer than the capture copies
        for scen in ("sgl_unread", "sgl_long"):
            log, lines, _ = self.cap(scen)
            self.assertEqual(log["status"], "INVALID", scen)
            self.assertIn("could not be read", log["why"])

    def test_sqrd_split(self):
        log, lines, _ = self.cap("sqrd64")
        self.assertEqual(self.ev(lines, "SQRD"), ["SQRD 0 40", "SQRD 0 6"])
        self.assertEqual(len(self.replay(lines).cmd), 70)
        log, lines, _ = self.cap("sqrdwrap")     # testbed queue 0 positions 254-258 = replay queue 0 positions 508-512
        sq = self.ev(lines, "SQRD")
        self.assertEqual(sq[-3:], ["SQRD 0 4", "SQRD 0 1", "SQRD 1 5"])
        self.assertEqual(sq[:-3], ["SQRD 0 1"] * 508)
        self.assertEqual(len(self.replay(lines).cmd), 518)

    def test_busy_drop_and_retake(self):
        log, lines, _ = self.cap("busy")
        self.assertEqual((log["status"], log["ios"], log["busy_dropped"], log["retaken"]), ("OK", "3", "17", "1"))
        self.assertEqual(self.descs(lines), [0xa, 0xb, 0xc])
        self.replay(lines)

    def test_rejection_decided_at_push(self):  # G: the mailbox drained between the admission and the push
        log, lines, _ = self.cap("rej_race")
        self.assertEqual((log["status"], log["retaken"]), ("OK", "0"))
        self.assertEqual(self.descs(lines), [0x300 + i for i in range(16)] + [0x3FF])
        out = self.replay(lines)
        self.assertEqual(sum(sum(c.values()) for c in out.rec.values()), 17)

    def test_max_ios(self):
        log, lines, _ = self.cap("maxios", maxios=3)
        self.assertEqual((log["status"], log["ios"]), ("OK", "3"))
        self.assertEqual(self.descs(lines), [0x50, 0x51, 0x52])
        self.assertEqual(len(self.ev(lines, "CPL")), 3)
        self.replay(lines)

    def test_abort_detach(self):
        log, lines, _ = self.cap("abort_detach")
        self.assertEqual(log["status"], "OK")
        e = self.ev(lines)
        self.assertIn("CTL 0 82 82 - c1 a0", e)
        i = e.index("CTL 0 86 86 - c2 0")
        self.assertEqual(e[i + 1:i + 4], ["DB 0", "REG 0", "DESC 0 7000001 1 100000 b0"])
        self.replay(lines)
        for scen, why in (("abort_cancel", "an ABORT cancelled 1 IOs"), ("detach_held", "DETACH of core 0 while it holds IO 0xa0")):
            log, _, _ = self.cap(scen)
            self.assertEqual(log["status"], "INVALID", scen)
            self.assertIn(why, log["why"])

    def test_timeout_invalid(self):
        log, lines, _ = self.cap("timeout")
        self.assertEqual(log["status"], "INVALID")
        self.assertIn("timeouts in the testbed run", log["why"])

    def test_pt_above_ptn_left_out(self):  # A: pass-throughs beyond PT_N held leave the trace, every other IO stays
        log, lines, _ = self.cap("ptn")
        self.assertEqual((log["status"], log["pt_out"], log["pt_peak"], log["ios"]), ("OK", "2", str(gen.PT_N), "17"))
        self.assertEqual(self.descs(lines), [0x100 + i for i in range(gen.PT_N)] + [0x200])
        self.assertEqual(len(self.ev(lines, "CPL")), 17)
        self.assertEqual(len(self.replay(lines).cmd), 17)

    def test_mem_rewrite_rings_batch(self):  # E: each pass-through sees its own command
        log, lines, _ = self.cap("mem_batch")
        e = self.ev(lines)
        i = next(j for j, x in enumerate(e) if x.startswith("MEM "))
        self.assertEqual([x.split()[0] for x in e[i:i + 6]], ["MEM", "DESC", "DB", "MEM", "DESC", "DB"])
        self.assertEqual(e[i].split()[1], e[i + 3].split()[1])
        out = self.replay(lines)
        for cb, tag in ((0x51, "11110000"), (0x52, "22220000")):
            q, k = (int(x, 16) for x in next(x for x in lines if x.endswith(f"# io 0 {cb:x}")).split()[1:3])
            self.assertEqual(out.cmd[(q, k)][80:88], tag, cb)

    def test_write_errors_fail(self):  # I: a failed trace write is INVALID; a failed log write ends the test (exit 2)
        full = "/dev/full"
        if not os.path.exists(full):
            self.skipTest("no /dev/full")
        log, _, _ = self.cap("conv", "werr", prep=lambda d: os.symlink(full, os.path.join(d, "cap_werr.trace")))
        self.assertEqual((log["status"], log["why"]), ("INVALID", "write error on the trace"))
        _, _, r = self.cap("conv", "werr", prep=lambda d: os.symlink(full, os.path.join(d, "unit.capture.log")), rc=2)
        self.assertIn("write error on the capture log", r.stderr)

    def test_slot_model_against_must_build(self):  # J: capture.c's guarantee and pool against the C model's (must cfg)
        log, lines, _ = self.cap("pool16")      # core 0: 256 + the pool; the next is BUSY in the testbed as in the replay
        self.assertEqual((log["status"], log["ios"], log["busy_dropped"]), ("OK", "12544", "1"))
        self.assertEqual(len(self.replay(lines).cmd), 12544)
        log, _, _ = self.cap("pool1")           # a testbed of 1 core admits one more: the replay could not
        self.assertEqual(log["status"], "INVALID")
        self.assertIn("finds no slot in the replay", log["why"])


@unittest.skipUnless(shutil.which("gcc"), "gcc not found")
class Pick(unittest.TestCase):
    """gen_trace.py's queue pick and slot model against the C model's (live room, as model_replay.c refreshes it): every
    CPL the generator names lands on its IO (the attribution check fails at the first divergence; capture.c: Capture)."""

    def test_generated_attribution(self):
        with tempfile.TemporaryDirectory() as d:
            mr = model_replay_bin(d)
            r = subprocess.run([sys.executable, "-I", GEN, "--out", d, "--func", "--seeds", "1-3", "--ios", "1500"],
                               capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            for t in ("rand_s1", "rand_s2", "rand_s3", "exhaust", "f6_drive_down"):
                t = os.path.join(d, t + ".trace")
                if not os.path.exists(t):
                    continue
                r = subprocess.run([mr, t, t + ".out"], capture_output=True, text=True)
                self.assertEqual(r.returncode, 0, r.stderr)
                with open(t) as f:
                    lines = f.read().splitlines()
                with open(t + ".out") as f:
                    o = cmp.parse_out(f.read().splitlines())
                at = cmp.cpl_attrib(lines)
                self.assertGreater(len(at), 0, t)
                bad, notes = cmp.compare(o, o, attrib=at)
                self.assertEqual(bad, 0, notes)


class RunReplayCli(unittest.TestCase):
    """run_replay.sh option and capture-judging rules that fail before any build."""

    def run_rr(self, *args):
        return subprocess.run(["taskset", "-c", "8-15", "bash", RUN_REPLAY, *args], capture_output=True, text=True)

    def test_drop_needs_gen(self):
        r = self.run_rr("--all", "--drop", "x")
        self.assertEqual(r.returncode, 2)
        self.assertIn("--drop needs --gen", r.stderr)

    def test_stale_captures_judged_by_last_line(self):  # --all without --capture: each cap_* trace by its own last line
        head = "CFG 4000 10 100 20 2 200 0\nATTACH 0 1 9 10000 2\nREG 0\n"
        for name, last, want in (("cap_x", "# CAPTURE INVALID ios=0 pt_out=0 sgl_wrong=0 why=t", "capture cap_x: # CAPTURE INVALID"),
                                 ("cap_x", "DB 0", "capture cap_x: DB 0"),
                                 ("cap_glue_x", "# CAPTURE OK ios=0 pt_out=0 sgl_wrong=0", "no run_threads stream"),
                                 ("cap_drive_t9", "# CAPTURE DEVIATION ios=0 pt_out=0 sgl_wrong=0 why=x", "no run_threads stream")):
            with tempfile.TemporaryDirectory() as d:
                os.mkdir(os.path.join(d, "traces"))
                with open(os.path.join(d, "traces", name + ".trace"), "w") as f:
                    f.write(head + last + "\n")
                r = self.run_rr("--all", "--dir", d)
                self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
                self.assertIn(want, r.stdout)


class Gen(unittest.TestCase):
    def gen(self, d, *args):
        r = subprocess.run([sys.executable, "-I", GEN, "--out", d, *args], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    def test_traces_parse_and_repeat(self):
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            self.gen(a, "--func", "--seeds", "1-2", "--ios", "300")
            self.gen(b, "--func", "--seeds", "1-2", "--ios", "300")
            names = sorted(os.listdir(a))
            for n in ("rand_s1.trace", "exhaust.trace", "probe_pt_rewrite.trace", "probe_orphan_resend.trace"):
                self.assertIn(n, names)
            self.assertGreaterEqual(len(names), 14)
            for n in names:
                with open(os.path.join(a, n)) as f:
                    text = f.read()
                with open(os.path.join(b, n)) as f:
                    self.assertEqual(text, f.read(), n)     # deterministic
                ev = cmp.parse_trace(text.splitlines())
                kinds = {e[1] for e in ev}
                self.assertTrue({"CFG", "REG", "DESC", "DB"} <= kinds, n)
            with open(os.path.join(a, "rand_s1.trace")) as f, open(os.path.join(a, "rand_s2.trace")) as g:
                self.assertNotEqual(f.read(), g.read())

    def test_timed_random_seed(self):  # S4: part of the seeds carry a watchdog tick and TIME events
        timed = [s for s in range(1, 51) if gen.timed(s)]
        self.assertTrue(0 < len(timed) < 50)
        with tempfile.TemporaryDirectory() as d:
            self.gen(d, "--seeds", f"{timed[0]}", "--ios", "1500")
            with open(os.path.join(d, f"rand_s{timed[0]}.trace")) as f:
                ev = cmp.parse_trace(f.read().splitlines())
            self.assertNotEqual(int(ev[0][2][6], 16), 0)
            self.assertGreater(sum(1 for e in ev if e[1] == "TIME"), 2)

    def test_layout_constants(self):  # S6: codes from iau2_layout, not retyped
        for k, v in gen.OP.items():
            self.assertEqual(v, L.const("OP_" + gen.OP_NAME.get(k, k)), k)
        self.assertEqual((gen.F_FUA, gen.F_LR, gen.F_LIST), (L.const("F_FUA"), L.const("F_LIMITED_RETRY"), L.const("F_LIST")))
        self.assertEqual((gen.POS, gen.QPD, gen.GUAR), (L.const("POS"), L.const("QPD"), L.const("GUAR")))
        self.assertEqual(gen.ST_NS_NOT_READY, L.status_word(L.const("SC_NAMESPACE_NOT_READY"), 0))
        self.assertEqual(gen.SQRD_MAX, 64)


if __name__ == "__main__":
    unittest.main()
