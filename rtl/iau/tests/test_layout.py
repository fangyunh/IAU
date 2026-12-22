import os, re, shutil, subprocess, sys, tempfile, unittest
HERE = os.path.dirname(os.path.abspath(__file__))
RTL = os.path.normpath(os.path.join(HERE, ".."))
REPO = os.path.normpath(os.path.join(RTL, "..", ".."))
SRC = os.path.join(RTL, "layout", "iau2_layout.py")
ABI = os.path.join(REPO, "spdk", "include", "spdk_internal", "iau2_abi.h")
sys.path.insert(0, os.path.join(RTL, "layout"))
import iau2_layout as L

# testbed BAR0 placement (the tile map starts at 0, design.md section 2) and a build parameter (SLOTS)
ABI_NOT_LAYOUT = {"IAU2_BAR0_PAGE_OFFSET", "IAU2_BAR0_PAGE_SIZE", "IAU2_REG_BASE", "IAU2_REG_END", "IAU2_SLOTS"}

def rd(p):
    with open(p) as f:
        return f.read()

def wr(p, text):
    with open(p, "w") as f:
        f.write(text)

def run(*a):
    return subprocess.run([sys.executable, "-I", *a], capture_output=True, text=True)

class T(unittest.TestCase):
    def test_check_passes(self):
        r = run(SRC, "--check")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("LAYOUT CHECK PASS", r.stdout)

    def test_changed_width_fails(self):
        with tempfile.TemporaryDirectory() as d:
            src = rd(SRC)
            old = '("DRIVE", 16, 7, None)'
            self.assertIn(old, src)
            cp = os.path.join(d, "iau2_layout.py")
            wr(cp, src.replace(old, '("DRIVE", 16, 8, None)', 1))
            r = run(cp, "--check", "--rtl", RTL)
            self.assertNotEqual(r.returncode, 0, r.stdout)
            self.assertIn("LAYOUT CHECK FAIL", r.stdout)

    def test_overlap_rejected(self):
        with self.assertRaises(AssertionError):
            L.check_fields("T", 16, [("A", 0, 8, None), ("B", 4, 8, None)])
        with self.assertRaises(AssertionError):
            L.check_fields("T", 16, [("A", 0, 8, None), ("B", 0, 8, None)])  # same bits, two names
        L.check_fields("T", 16, [("W", 0, 16, None), ("A", 0, 8, None), ("B", 8, 8, None)])  # W contains A, B

    def test_every_abi_constant_is_paired(self):
        text = rd(ABI)
        names = set(re.findall(r"^#define (IAU2_[A-Z0-9_]+)\s", text, re.M))
        for body in re.findall(r"enum iau2_\w+ \{(.*?)\}", text, re.S):
            names |= set(re.findall(r"\b(IAU2_[A-Z0-9_]+)\b", body))
        paired = {a for _, a in L.abi_pairs() + L.op_pairs()}
        self.assertEqual(sorted(names - ABI_NOT_LAYOUT - paired), [])

    def test_every_abi_member_is_paired(self):
        text = rd(ABI)
        have = {(t, m) for _, _, t, m in L.field_pairs()}
        for s in ("desc", "rec", "exc"):
            body = re.search(r"struct iau2_%s \{(.*?)\};" % s, text, re.S).group(1)
            body = re.sub(r"/\*.*?\*/", "", body, flags=re.S)
            for m in re.findall(r"\b(\w+)(?:\[\d+\])?;", body):
                if m != "pad":
                    self.assertIn(("struct iau2_" + s, m), have)

    def test_status_macro_is_the_model_copy(self):
        line = "#define IAU2_STATUS(sc, dnr) ((uint16_t)((sc) << 1 | (dnr) << 15))"
        self.assertIn(line, rd(os.path.join(REPO, "spdk", "lib", "nvmf", "vfio_user_iau2_core.c")))
        self.assertIn(line, rd(os.path.join(RTL, "layout", "check_layout.c")))

    def test_vh_reads_in_all_three_tools(self):
        wrap = ("`default_nettype none\nmodule w(input wire [63:0] a, output wire [25:0] d, output wire [15:0] s);\n"
                '`include "iau2_defs.vh"\nassign d = iau2_win_decode(a);\n'
                "assign s = iau2_status(IAU2_SC_INVALID_FIELD, 1'b1);\nendmodule\n`default_nettype wire\n")
        inc = os.path.join(RTL, "src")
        with tempfile.TemporaryDirectory() as d:
            v = os.path.join(d, "w.v")
            wr(v, wrap)
            for cmd in (["iverilog", "-g2005", "-I", inc, "-o", os.path.join(d, "w.vvp"), v],
                        ["yosys", "-q", "-p", "read_verilog -I%s %s; hierarchy -top w; proc; check -assert" % (inc, v)],
                        ["verilator", "--lint-only", "-Wall", "-Wno-UNUSEDPARAM", "-I" + inc, v]):
                if shutil.which(cmd[0]) is None:
                    self.skipTest(cmd[0] + " not installed")
                r = subprocess.run(cmd, capture_output=True, text=True, cwd=d)
                self.assertEqual(r.returncode, 0, " ".join(cmd) + "\n" + r.stdout + r.stderr)

if __name__ == "__main__":
    unittest.main()
