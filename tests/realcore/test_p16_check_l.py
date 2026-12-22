"""P16: check_l's chase and flush rules (SYNTHETIC lines, made-up numbers, not measurements)."""
import os
import sys
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "scripts", "realcore", "inv"))
import check_l  # noqa: E402
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_inv_check_l as base  # noqa: E402

ON = {"SPDK_CHASE_KB": "2048", "SPDK_CHASE_PER_IO": "4"}


def chase(ops, per_io, calls, kb, cycle):
    return ["\tchase_stats: chase_ops=%d chase_per_io=%d chase_calls=%d chase_kb=%d chase_cycle=%d" % (ops, per_io, calls, kb, cycle)]


class Chase(unittest.TestCase):
    def test_ok(self):
        self.assertEqual(check_l.check_chase(chase(4000, 4, 1000, 2048, 32768), ON), [])

    def test_off_clean(self):
        self.assertEqual(check_l.check_chase(chase(0, 0, 0, 0, 0), {}), [])
        self.assertEqual(check_l.check_chase([], {}), [])     # an older perf prints no line

    def test_knob_did_not_switch_on(self):
        self.assertIn("did not switch on", check_l.check_chase([], ON)[0])
        self.assertTrue(check_l.check_chase(chase(0, 0, 0, 0, 0), ON))

    def test_on_silently(self):
        self.assertTrue(check_l.check_chase(chase(4000, 4, 1000, 2048, 32768), {}))

    def test_lost_ops_and_short_cycle(self):
        self.assertTrue(check_l.check_chase(chase(3999, 4, 1000, 2048, 32768), ON))
        self.assertTrue(check_l.check_chase(chase(4000, 4, 1000, 2048, 32767), ON))
        self.assertTrue(check_l.check_chase(chase(0, 4, 0, 2048, 32768), ON))   # no call ran it

    def test_lines_must_agree(self):
        self.assertTrue(check_l.check_chase(chase(4000, 4, 1000, 2048, 32768) + chase(4004, 4, 1001, 2048, 32768), ON))


def flush_end(d, df, r, rf):
    return "x IAU_ENGINE6_FLUSH_END gid=0 ring=0 desc_fetched=%d desc_flushes=%d records_emitted=%d rec_flushes=%d" % (d, df, r, rf)


class Flush(unittest.TestCase):
    def test_off_clean(self):
        self.assertEqual(check_l.check_flush(["unrelated"], {}), [])

    def test_engine_on(self):
        env = {"IAU_ENG_REC_FLUSH": "1"}
        good = ["IAU_ENGINE6_FLUSH desc=0 rec=1", flush_end(100, 0, 100, 50)]
        self.assertEqual(check_l.check_flush(good, env), [])
        self.assertTrue(check_l.check_flush(["IAU_ENGINE6_FLUSH desc=0 rec=1", flush_end(100, 0, 100, 40)], env))
        self.assertTrue(check_l.check_flush(["IAU_ENGINE6_FLUSH desc=1 rec=1", flush_end(100, 0, 100, 50)], env))
        self.assertTrue(check_l.check_flush([flush_end(100, 0, 100, 50)], env))
        self.assertTrue(check_l.check_flush(["IAU_ENGINE6_FLUSH desc=0 rec=1"], env))

    def test_descriptor_on(self):
        env = {"IAU_ENG_DESC_FLUSH": "1"}
        self.assertEqual(check_l.check_flush(["IAU_ENGINE6_FLUSH desc=1 rec=0", flush_end(100, 100, 100, 0)], env), [])
        self.assertTrue(check_l.check_flush(["IAU_ENGINE6_FLUSH desc=1 rec=0", flush_end(100, 99, 100, 0)], env))

    def test_engine_on_silently(self):
        self.assertTrue(check_l.check_flush(["IAU_ENGINE6_FLUSH desc=1 rec=0"], {}))

    def test_cqe(self):
        env = {"IAU_DEV_CQE_FLUSH": "1"}
        good = ["DEV_CQE_FLUSH ctrlr=0", "DEV_CQE_FLUSH_END ctrlr=0 qid=1 cqes=400 flushes=100"]
        self.assertEqual(check_l.check_flush(good, env), [])
        self.assertTrue(check_l.check_flush(["DEV_CQE_FLUSH ctrlr=0", "DEV_CQE_FLUSH_END ctrlr=0 qid=1 cqes=400 flushes=90"], env))
        self.assertTrue(check_l.check_flush(["DEV_CQE_FLUSH_END ctrlr=0 qid=1 cqes=0 flushes=0", "DEV_CQE_FLUSH ctrlr=0"], env))
        self.assertTrue(check_l.check_flush([], env))
        self.assertTrue(check_l.check_flush(good, {}))


class ThroughCheckLog(base.T):
    """The rules must be called by check_log: a point with the knob and no evidence FAILs naming P16."""
    def test_wired(self):
        self.add("chase", base.CLEAN, env="SPDK_CHASE_KB=2048;SPDK_CHASE_PER_IO=4")
        self.add("cqe", base.CLEAN, env="IAU_DEV_CQE_FLUSH=1")
        self.add("plain", base.CLEAN)
        r, o = self.run_check()
        for p in ("chase", "cqe"):
            self.assertEqual(o[p]["verdict"], "FAIL", (p, o[p]))
            self.assertIn("P16", o[p]["reason"])
        self.assertEqual(o["plain"]["verdict"], "ok", o["plain"])


if __name__ == "__main__":
    unittest.main()
