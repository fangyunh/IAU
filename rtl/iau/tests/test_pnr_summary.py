import os
import shutil
import subprocess
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
SUM = os.path.join(ROOT, 'rtl/iau/pnr/summary.py')
FIX = os.path.join(os.path.dirname(__file__), 'fixtures', 'pnr_metrics')
# fixture: trimmed copy of the pnr_trial34_3333 outputs (Task 4 trial)
FULL = ('PNR pnr_fix stage=finish core_mm2=0.0088 die_mm2=0.0139 util=0.6276 cells=919 drc=0 antenna=0 grt_overflow=0 '
        'pg_unconnected=0 lec_rsz=pass lec_final=pass setup_ws_orfs=800.92 hold_ws_orfs=252.03 ir_drop_mv=0.87 wall_s=126')


def run(d):
    r = subprocess.run(['python3', '-I', SUM, d, 'pnr_fix'], capture_output=True, text=True)
    return r.returncode, r.stdout.strip()


def kv_of(d, edit):
    """Copy the fixture, apply edit(dir), return the PNR line's key/value dict."""
    with tempfile.TemporaryDirectory() as t:
        o = os.path.join(t, 'o')
        shutil.copytree(FIX, o)
        edit(o)
        rc, line = run(o)
        assert rc == 0, line
        return dict(w.split('=', 1) for w in line.split()[2:])


def append(o, f, txt):
    with open(os.path.join(o, f), 'a') as fh:
        fh.write(txt)


def rewrite(o, f, fn):
    p = os.path.join(o, f)
    t = open(p).read()
    open(p, 'w').write(fn(t))


class T(unittest.TestCase):
    def test_full(self):
        self.assertEqual(run(FIX), (0, FULL))

    def test_no_metrics(self):
        with tempfile.TemporaryDirectory() as d:
            t = os.path.join(d, 'o')
            shutil.copytree(FIX, t)
            for f in os.listdir(t):
                if f.endswith('.json'):
                    os.remove(os.path.join(t, f))
            rc, line = run(t)
            self.assertEqual(rc, 0)
            kv = dict(w.split('=', 1) for w in line.split()[2:])
            for k in ('core_mm2', 'die_mm2', 'util', 'cells', 'drc', 'setup_ws_orfs', 'hold_ws_orfs'):
                self.assertEqual(kv[k], 'NA', k)
            self.assertEqual(kv['lec_final'], 'pass')

    def test_fixture_no_fmax(self):
        # plan section 2: never an Fmax (the ORFS flow runs with platform.tcl, which disables it)
        for f in os.listdir(FIX):
            self.assertNotRegex(open(os.path.join(FIX, f)).read(), 'fmax|period_min', f)

    def test_lec_difference_fails(self):
        with tempfile.TemporaryDirectory() as d:
            t = os.path.join(d, 'o')
            shutil.copytree(FIX, t)
            open(os.path.join(t, '6_final_lec_check.log'), 'a').write('Found difference\n')
            self.assertIn(' lec_final=FAIL ', run(t)[1])

    def test_lec_needs_kepler_verdict(self):
        # ORFS's stage-log message alone is no pass: kepler's own 'No difference was found' must be in its log
        kv = kv_of(FIX, lambda o: rewrite(o, '4_rsz_lec.log', lambda t: t.replace('No difference was found.', 'done')))
        self.assertEqual((kv['lec_rsz'], kv['lec_final']), ('NA', 'pass'))
        kv = kv_of(FIX, lambda o: os.remove(os.path.join(o, '6_final_lec.log')))
        self.assertEqual((kv['lec_rsz'], kv['lec_final']), ('pass', 'NA'))

    def test_lec_rsz_needs_4_setup_lec(self):
        # post_cts.tcl's setup step (IAU2_CTS_SETUP_PHASES) has its own LEC: once it ran it is part of lec_rsz
        ok = lambda o: (append(o, '4_1_cts.log', 'Global output passed lec test\n'),
                        append(o, '4_setup_lec.log', 'No difference was found.\n'), append(o, '4_setup_lec_check.log', ''))
        self.assertEqual(kv_of(FIX, ok)['lec_rsz'], 'pass')
        self.assertEqual(kv_of(FIX, lambda o: append(o, '4_setup_lec.log', 'done\n'))['lec_rsz'], 'NA')
        self.assertEqual(kv_of(FIX, lambda o: (ok(o), append(o, '4_setup_lec_check.log', 'Found difference\n')))['lec_rsz'],
                         'FAIL')

    def test_lec_rsz_needs_5_eco_lec(self):
        # post_grt.tcl's repair on routed parasitics (Task 7) has its own LEC: once it ran it is part of lec_rsz
        ok = lambda o: (append(o, '5_1_grt.log', 'Global output passed lec test\n'),
                        append(o, '5_eco_lec.log', 'No difference was found.\n'), append(o, '5_eco_lec_check.log', ''))
        self.assertEqual(kv_of(FIX, ok)['lec_rsz'], 'pass')
        self.assertEqual(kv_of(FIX, lambda o: append(o, '5_eco_lec.log', 'No difference was found.\n'))['lec_rsz'], 'NA')
        self.assertEqual(kv_of(FIX, lambda o: (ok(o), append(o, '5_eco_lec_check.log', 'Found difference\n')))['lec_rsz'],
                         'FAIL')

    def test_failed_target_not_a_stage(self):
        # a failed resume after a good finish: stage stays the last rc=0 target, walls add up
        kv = kv_of(FIX, lambda o: append(o, 'rtl_sha.txt', 'TARGET finish rc=1 levers=none resume=1 head=x wall_s=4\n'))
        self.assertEqual((kv['stage'], kv['wall_s']), ('finish', '130'))
        kv = kv_of(FIX, lambda o: rewrite(o, 'rtl_sha.txt', lambda t: t.replace(' rc=0 ', ' rc=2 ')))
        self.assertEqual((kv['stage'], kv['wall_s']), ('NA', '126'))

    def test_export_missing_or_one_net(self):
        kv = kv_of(FIX, lambda o: os.remove(os.path.join(o, 'export.log')))
        self.assertEqual((kv['antenna'], kv['pg_unconnected']), ('NA', 'NA'))
        kv = kv_of(FIX, lambda o: rewrite(o, 'export.log', lambda t: t.replace('EXPORT pg net=VSS unconnected=0\n', '')))
        self.assertEqual((kv['antenna'], kv['pg_unconnected']), ('0', 'NA'))

    def test_no_grt_log(self):
        self.assertEqual(kv_of(FIX, lambda o: os.remove(os.path.join(o, '5_1_grt.log')))['grt_overflow'], 'NA')

    def test_ir_only_from_the_vdd_block(self):
        # a VDD block without its IR line must not take the VSS block's value
        kv = kv_of(FIX, lambda o: rewrite(o, '6_report.log', lambda t: t.replace('Worstcase IR drop: 8.70e-04 V', '', 1)))
        self.assertEqual(kv['ir_drop_mv'], 'NA')


if __name__ == '__main__':
    unittest.main()
