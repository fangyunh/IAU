import os
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.join(os.path.dirname(os.path.dirname(HERE)), "scripts", "realcore", "lib.sh")


def stat(busy):
    """busy = {cpu: busy jiffies out of 100}; fields user nice sys idle iowait ..."""
    return "".join("cpu%d %d 0 0 %d 0 0 0 0 0 0\n" % (c, busy.get(c, 0), 100 - busy.get(c, 0))
                   for c in list(range(8)) + list(range(16, 24)))


class HostCheckTest(unittest.TestCase):
    def run_check(self, cpus, second):
        with tempfile.TemporaryDirectory() as tmp:
            a, b = os.path.join(tmp, "a"), os.path.join(tmp, "b")
            open(a, "w").write(stat({}))
            # second snapshot = first + 100 jiffies per CPU, `second` of them busy
            open(b, "w").write("".join(
                "cpu%d %d 0 0 %d 0 0 0 0 0 0\n" % (c, second.get(c, 0), 100 + 100 - second.get(c, 0))
                for c in list(range(8)) + list(range(16, 24))))
            env = dict(os.environ, RC_PROC_STAT="%s:%s" % (a, b), RC_RUNTIME=tmp, RC_RESULTS=tmp)
            return subprocess.run(["bash", "-c", '. "%s"; rc_host_check "%s"' % (LIB, cpus)],
                                  capture_output=True, text=True, env=env)

    def test_logs_all_measurement_cpus_and_ignores_cotenants(self):
        r = self.run_check("0-1", {5: 50, 17: 8})
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        lines = [l for l in r.stdout.splitlines() if l.startswith("HOST_QUIET cpu=")]
        self.assertEqual(len(lines), 16)
        self.assertIn("HOST_QUIET cpu=5 util=50.0", lines)
        self.assertIn("HOST_QUIET cpu=17 util=8.0", lines)
        self.assertIn("HOST_QUIET cpu=0 util=0.0", lines)

    def test_busy_point_cpu_fails(self):
        r = self.run_check("0-1", {1: 20})
        self.assertEqual(r.returncode, 1)
        self.assertIn("HOST_BUSY cpu1=20%", r.stdout)
        self.assertIn("HOST_QUIET cpu=1 util=20.0", r.stdout)


if __name__ == "__main__":
    unittest.main()
