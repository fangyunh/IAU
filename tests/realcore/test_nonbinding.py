import os
import subprocess
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SCRIPT = os.path.join(ROOT, "scripts", "realcore", "nonbinding.py")


def run(*args):
    return subprocess.run([sys.executable, "-I", SCRIPT, *args], capture_output=True, text=True)


class NonBindingTest(unittest.TestCase):
    def test_point(self):
        r = run("point", "--busy", "0.69"); self.assertEqual(r.returncode, 0); self.assertIn("NONBINDING_POINT=PASS", r.stdout)
        r = run("point", "--busy", "0.70"); self.assertEqual(r.returncode, 1); self.assertIn("NONBINDING_POINT=FAIL", r.stdout)
        r = run("point", "--busy", "0.5", "--limit", "0.4"); self.assertEqual(r.returncode, 1)

    def test_thread(self):
        r = run("thread", "--iops", "6500000", "--active-pg", "1"); self.assertEqual(r.returncode, 0); self.assertIn("NONBINDING_THREAD=PASS", r.stdout)
        r = run("thread", "--iops", "12000000", "--active-pg", "1"); self.assertEqual(r.returncode, 1); self.assertIn("NONBINDING_THREAD=FAIL", r.stdout)
        r = run("thread", "--iops", "12000000", "--active-pg", "2"); self.assertEqual(r.returncode, 0)
        r = run("thread", "--iops", "12000000", "--active-pg", "0"); self.assertEqual(r.returncode, 1)

    def test_plus1(self):
        r = run("plus1", "--iops-n", "1000000", "--iops-n1", "1015000"); self.assertEqual(r.returncode, 0); self.assertIn("NONBINDING_PLUS1=PASS", r.stdout)
        r = run("plus1", "--iops-n", "1000000", "--iops-n1", "1030000"); self.assertEqual(r.returncode, 1)
        r = run("plus1", "--iops-n", "1000000", "--iops-n1", "970000"); self.assertEqual(r.returncode, 1)


if __name__ == "__main__":
    unittest.main()
