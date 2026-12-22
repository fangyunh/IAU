"""SCP: PERFDIAG=lbr adds an LBR call-stack cycles:u record next to the harness's perf stat window."""
import os, subprocess, tempfile, time, unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


class PerfdiagLbr(unittest.TestCase):
    def test_lbr_records_call_stacks_and_keeps_the_stat_call(self):
        with tempfile.TemporaryDirectory() as d:
            log, stub = os.path.join(d, "log"), os.path.join(d, "perf")
            with open(stub, "w") as f:
                f.write('#!/bin/sh\necho "$@ | $(awk \'/Cpus_allowed_list/ {print $2}\' /proc/$$/status)" >> %s\n' % log)
            os.chmod(stub, 0o755)
            out = os.path.join(d, "perfwin_x_r1.txt")
            env = dict(os.environ, PERFDIAG="lbr", PERFDIAG_PERF=stub)
            subprocess.run(["bash", os.path.join(ROOT, "scripts/realcore/next/perfdiag.sh"), "stat", "-x", ";", "-e",
                            "cycles", "-p", "123", "-o", out, "--", "sleep", "1"], env=env, check=True)
            for _ in range(100):
                if os.path.exists(log) and len(open(log).read().splitlines()) >= 2:
                    break
                time.sleep(0.05)
            lines = open(log).read().splitlines()
            rec = os.path.join(d, "perfwin_x_r1.rec.data")
            # the recorder stays off the measurement CPUs; the window adds ref-cycles (true clock = cycles / ref-cycles)
            self.assertIn("record -q -e cycles:u --call-graph lbr -F 1999 -p 123 -o %s -- sleep 1 | 8-15" % rec, lines)
            self.assertTrue(any(l.startswith("stat -e ref-cycles -x ; -e cycles -p 123 -o %s -- sleep 1 | " % out)
                                for l in lines), lines)

    def _run(self, mode):
        d = tempfile.mkdtemp()
        log, stub = os.path.join(d, "log"), os.path.join(d, "perf")
        with open(stub, "w") as f:
            f.write('#!/bin/sh\necho "$@ | $(awk \'/Cpus_allowed_list/ {print $2}\' /proc/$$/status)" >> %s\n' % log)
        os.chmod(stub, 0o755)
        out = os.path.join(d, "perfwin_x_r1.txt")
        env = dict(os.environ, PERFDIAG=mode, PERFDIAG_PERF=stub)
        subprocess.run(["bash", os.path.join(ROOT, "scripts/realcore/next/perfdiag.sh"), "stat", "-x", ";", "-e",
                        "cycles", "-p", "123", "-o", out, "--", "sleep", "1"], env=env, check=True)
        for _ in range(100):
            if os.path.exists(log) and open(log).read():
                break
            time.sleep(0.05)
        time.sleep(0.2)
        return open(log).read().splitlines(), d

    def test_p16c_adds_the_counters(self):
        lines, _ = self._run("p16c")
        self.assertEqual(len(lines), 1)
        for ev in ("mem_load_retired.l2_miss", "mem_load_retired.l3_miss", "resource_stalls.sb",
                   "dtlb_load_misses.walk_completed", "l2_rqsts.all_rfo", "l2_rqsts.rfo_miss"):
            self.assertIn(ev, lines[0])

    def test_pebsd_samples_data_addresses_off_the_measurement_cpus(self):
        lines, d = self._run("pebsd")
        rec = os.path.join(d, "perfwin_x_r1.pebs.data")
        want = ("record -q -d -W -e mem_load_retired.l2_miss:upp,mem_load_retired.l3_miss:upp,"
                "cpu/mem-loads,ldlat=30,period=101/upp -c 2003 -p 123 -o %s -- sleep 1 | 8-15" % rec)
        self.assertIn(want, lines)


if __name__ == "__main__":
    unittest.main()
