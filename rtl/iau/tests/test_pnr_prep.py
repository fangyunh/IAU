import os
import re
import subprocess
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
FIX = os.path.join(os.path.dirname(__file__), 'fixtures', 'pnr_prep_in.v')


BAD = os.path.join(os.path.dirname(__file__), 'fixtures', 'pnr_prep_bad.v')


def prep(fix, out):
    env = dict(os.environ, IN=fix, OUT=out, TOP='tiny', ASAP7_DIR=os.path.join(ROOT, '.build/asap7'))
    return subprocess.run(['yosys', '-c', os.path.join(ROOT, 'rtl/iau/pnr/prep_netlist.tcl')],
                          cwd=ROOT, env=env, capture_output=True, text=True)


class T(unittest.TestCase):
    def test_residual_x_fails(self):
        with tempfile.TemporaryDirectory() as d:
            self.assertNotEqual(prep(BAD, os.path.join(d, 'out.v')).returncode, 0)

    def test_prep(self):
        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, 'out.v')
            r = prep(FIX, out)
            self.assertEqual(r.returncode, 0, r.stdout[-800:] + r.stderr[-800:])
            t = open(out).read()
            self.assertNotRegex(t, r'\bassign\b')
            self.assertEqual(len(re.findall(r'^\s*TIELOx1_ASAP7_75t_R\b', t, re.M)), 1)
            self.assertEqual(len(re.findall(r'^\s*TIEHIx1_ASAP7_75t_R\b', t, re.M)), 0)
            # insbuf: one per output-port alias (y_assign, y_alias) and one between the shared tie net and y_zero
            self.assertEqual(len(re.findall(r'^\s*BUFx2_ASAP7_75t_R\b', t, re.M)), 3)


if __name__ == '__main__':
    unittest.main()
