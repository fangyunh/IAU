"""run_sta.sh --spef/--sdc parse (Task 4 review fixes) in a throwaway root: the STA binary is a stub printing a canned
log (the sections of a real pnr_trial34_3333 sta_tt.log), so no OpenSTA runs. Covers: both report_parasitic_annotation
counts required, skew = setup skew minus clock uncertainty, NA without launch/capture paths, the bank clk slew line,
unc_setup_ps with --sdc and equal to the clock uncertainty the SDC applied (report_clock_skew), --spef refused without
--sdc, pass lines as before without --spef/--sdc, and no SPEF/SDC/DERATE_FF/VCD/SCOPE/IAU2_UNC_SETUP from the caller's
environment reaching sta.tcl."""
import os
import shutil
import subprocess
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
STUB = r'''#!/bin/bash
env > "$OUT/stub_env"
echo "sram_cells 1"
if [ -n "${SPEF:-}" ]; then
  echo "== spef"; echo "Found 3 unannotated drivers."
  [ -n "$FAKE_ONE_COUNT" ] || echo "Found 2 partially unannotated drivers."
  echo "== end spef"; echo "== skew"; echo "Clock clk"
  if [ -n "$FAKE_NO_PATHS" ]; then echo "No launch/capture paths found."; else
    printf ' 101.71 source latency u_a/CLK ^\n -90.00 target latency u_b/CLK ^\n%7.2f clock uncertainty\n  -4.75 CRPR\n' \
      "${FAKE_UNC:-$IAU2_UNC_SETUP}"
    printf -- '--------------\n  26.96 setup skew\n'; fi
  echo; echo "== end skew"
  [ -n "$FAKE_NO_SLEW" ] || echo "bank_clk_slew_max_ps 45.48 pins 1 worst u_bank/clk"
fi
printf '== check_setup\n== end check_setup\ntns max 0.00\nworst slack max 800.92\nworst slack min 252.02\n'
printf '== groups\ngroup reg2reg 3005.69\ngroup in2reg 1173.78\ngroup reg2out 800.92\ngroup in2out NA\n== end groups\n'
'''
GROUPS = 'STA_GROUPS pnr_s tt 3333 reg2reg=3005.69 in2reg=1173.78 reg2out=800.92 in2out=NA in2out_delay_ps=NA'
BASE = 'STA pnr_s tt 3333 wns_ps=800.92 tns_ps=0.00 whs_ps=252.02 unconstrained=0 unclocked=0'
CALLER = {'SPEF': '/no/spef', 'SDC': '/no/sdc', 'DERATE_FF': '9', 'VCD': '/no/vcd', 'SCOPE': 'x', 'IAU2_UNC_SETUP': '50'}


class T(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        r = self.root = os.path.join(self.d, 'root')
        for sub in ('rtl/iau/syn', 'rtl/iau/scripts', 'results/iau_rtl/lib', 'results/iau_rtl/syn/pnr_s'):
            os.makedirs(os.path.join(r, sub))
        shutil.copy(os.path.join(ROOT, 'rtl/iau/syn/run_sta.sh'), os.path.join(r, 'rtl/iau/syn'))
        shutil.copy(os.path.join(ROOT, 'results/iau_rtl/lib/corners.csv'), os.path.join(r, 'results/iau_rtl/lib'))
        open(os.path.join(r, 'rtl/iau/scripts/guard.sh'), 'w').write('')
        self.out = os.path.join(r, 'results/iau_rtl/syn/pnr_s')
        open(os.path.join(self.out, 'netlist.v'), 'w').write('module toy (clk);\nendmodule\n')
        self.sta = os.path.join(self.d, 'sta')
        open(self.sta, 'w').write(STUB)
        os.chmod(self.sta, 0o755)
        for f in ('routed.spef', 'p.sdc'):
            open(os.path.join(self.d, f), 'w').write('\n')
        env = {k: v for k, v in os.environ.items() if k not in CALLER}
        self.env = dict(env, STA=self.sta)

    def tearDown(self):
        shutil.rmtree(self.d)

    def run_sta(self, signoff=True, **env):
        cmd = ['bash', os.path.join(self.root, 'rtl/iau/syn/run_sta.sh'), '--tag', 'pnr_s', '--corner', 'tt', '--period', '3333']
        if signoff:
            cmd += ['--spef', os.path.join(self.d, 'routed.spef'), '--sdc', os.path.join(self.d, 'p.sdc')]
        r = subprocess.run(cmd, capture_output=True, text=True, env=dict(self.env, **env))
        p = os.path.join(self.out, 'sta_tt.pass')
        return r.returncode, (open(p).read().splitlines() if os.path.exists(p) else None)

    def stub_env(self):
        return dict(ln.rstrip('\n').split('=', 1) for ln in open(os.path.join(self.out, 'stub_env')) if '=' in ln)

    def test_without_new_options_as_before(self):
        # the caller's exported variables select no branch of sta.tcl: same pass lines as with a clean environment
        want = [BASE, GROUPS, 'STA_CHECK pnr_s tt 3333 sram_cells=1']
        self.assertEqual(self.run_sta(signoff=False), (0, want))
        self.assertEqual(self.run_sta(signoff=False, **CALLER), (0, want))
        self.assertFalse(set(CALLER) & set(self.stub_env()))

    def test_signoff_lines(self):
        rc, lines = self.run_sta()
        self.assertEqual(rc, 0)
        self.assertEqual(lines, [BASE + ' spef_unannotated=5 skew_ps=6.96', GROUPS,
                                 'STA_CHECK pnr_s tt 3333 sram_cells=1 bank_clk_slew_ps=45.48 unc_setup_ps=20'])
        self.assertEqual(self.stub_env()['IAU2_UNC_SETUP'], '20')
        # the sensitivity row (caller's IAU2_UNC_SETUP) is named on the line; the caller's SPEF/SDC/VCD/SCOPE are not used
        rc, lines = self.run_sta(**CALLER)
        self.assertEqual((rc, lines[2]), (0, 'STA_CHECK pnr_s tt 3333 sram_cells=1 bank_clk_slew_ps=45.48 unc_setup_ps=50'))
        e = self.stub_env()
        self.assertEqual((e['SPEF'], e['SDC'], e['IAU2_UNC_SETUP']),
                         (os.path.join(self.d, 'routed.spef'), os.path.join(self.d, 'p.sdc'), '50'))
        self.assertFalse({'VCD', 'SCOPE'} & set(e))
        self.assertEqual(self.run_sta(IAU2_UNC_SETUP='5O')[0], 2)

    def test_unc_applied_by_sdc(self):
        # an SDC that ignores IAU2_UNC_SETUP (applies 50 while 20 was passed): no pass line naming 20
        self.assertEqual(self.run_sta(FAKE_UNC='50'), (1, None))

    def test_spef_needs_sdc(self):
        # the routed netlist is never timed against the pre-CTS iau2.sdc (skew in its 50 ps, ideal reset)
        cmd = ['bash', os.path.join(self.root, 'rtl/iau/syn/run_sta.sh'), '--tag', 'pnr_s', '--corner', 'tt', '--period',
               '3333', '--spef', os.path.join(self.d, 'routed.spef')]
        self.assertEqual(subprocess.run(cmd, capture_output=True, env=self.env).returncode, 2)
        self.assertFalse(os.path.exists(os.path.join(self.out, 'stub_env')))

    def test_no_paths_skew_na(self):
        rc, lines = self.run_sta(FAKE_NO_PATHS='1')
        self.assertEqual((rc, lines[0]), (0, BASE + ' spef_unannotated=5 skew_ps=NA'))

    def test_missing_figures_fail(self):
        for k in ('FAKE_ONE_COUNT', 'FAKE_NO_SLEW'):
            self.assertEqual(self.run_sta(**{k: '1'}), (1, None), k)


if __name__ == '__main__':
    unittest.main()
