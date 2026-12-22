import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(os.path.dirname(os.path.dirname(HERE)), "scripts", "realcore", "inv", "perfstat_window.py")
SAMPLE = ("# started on Tue Oct 13 10:00:00 2026\n\n"
          "57600000000;;cycles;18000000000;100.00;;\n"
          "115200000000;;instructions;18000000000;100.00;2.00;insn per cycle\n"
          "18000.00;msec;task-clock;18000000000;100.00;1.000;CPUs utilized\n")


class PerfstatWindowTest(unittest.TestCase):
    def run_it(self, text, iops="10000000", win="18"):
        with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False) as fh:
            fh.write(text)
        try:
            return subprocess.run([sys.executable, "-I", SCRIPT, fh.name, "--iops", iops, "--window-s", win],
                                  capture_output=True, text=True)
        finally:
            os.unlink(fh.name)

    def test_values(self):
        r = self.run_it(SAMPLE)
        self.assertEqual(r.returncode, 0, r.stderr)
        kv = dict(x.split("=") for x in r.stdout.split())
        self.assertAlmostEqual(float(kv["cycles_per_io"]), 320.0)   # 5.76e10 / (1e7 * 18)
        self.assertAlmostEqual(float(kv["ghz"]), 3.2)                # 5.76e10 / (18000 ms * 1e6)
        self.assertAlmostEqual(float(kv["ipc"]), 2.0)

    def test_not_counted(self):
        r = self.run_it("<not counted>;;cycles;0;0.00;;\n18000.00;msec;task-clock;1;100.00;;\n")
        self.assertEqual(r.returncode, 0)
        self.assertIn("cycles_per_io=NA", r.stdout)
        self.assertIn("ghz=NA", r.stdout)
        self.assertIn("ipc=NA", r.stdout)

    def test_modifier_event_name(self):
        r = self.run_it(SAMPLE.replace(";cycles;", ";cycles:u;"))
        kv = dict(x.split("=") for x in r.stdout.split())
        self.assertAlmostEqual(float(kv["cycles_per_io"]), 320.0)

    def test_instructions_not_supported(self):
        r = self.run_it(SAMPLE.replace("115200000000;;instructions", "<not supported>;;instructions"))
        self.assertEqual(r.returncode, 0, r.stderr)
        kv = dict(x.split("=") for x in r.stdout.split())
        self.assertEqual(kv["ipc"], "NA")
        self.assertAlmostEqual(float(kv["cycles_per_io"]), 320.0)

    def test_missing_file(self):
        r = subprocess.run([sys.executable, "-I", SCRIPT, "/nonexistent/perfwin.txt", "--iops", "1", "--window-s", "1"],
                           capture_output=True, text=True)
        self.assertNotEqual(r.returncode, 0)


if __name__ == "__main__":
    unittest.main()
