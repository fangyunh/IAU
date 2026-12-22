"""fpcheck.sh (Task 5 review fixes) in a throwaway root with a stub docker: refuses a tag without a 2_4 odb, runs the
committed fpcheck.tcl in the pinned image under the container rules, exit code follows the FPCHECK verdict line, keeps
earlier fpcheck_r* files."""
import os
import shutil
import subprocess
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
DOCKER = '''#!/bin/bash
printf '%s\\n' "$@" > "$FAKE_ARGS"
for a in "$@"; do case $a in OUT=*) echo stub > "${a#OUT=}/placement.rpt";; esac; done
echo "FPCHECK verdict=$FAKE_VERDICT"
'''


class T(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        r = self.root = os.path.join(self.d, 'root')
        os.makedirs(os.path.join(r, 'rtl/iau/pnr'))
        os.makedirs(os.path.join(r, 'rtl/iau/scripts'))
        shutil.copy(os.path.join(ROOT, 'rtl/iau/pnr/fpcheck.sh'), os.path.join(r, 'rtl/iau/pnr'))
        open(os.path.join(r, 'rtl/iau/scripts/guard.sh'), 'w').write('')
        self.R = os.path.join(r, 'results/iau_rtl/pnr/pnr_t')
        self.odb = os.path.join(r, '.build/iau2_pnr/pnr_t/results/asap7/toy/base/2_4_floorplan_pdn.odb')
        os.makedirs(self.R)
        open(os.path.join(self.R, 'rtl_sha.txt'), 'w').write('period_ps 3333\ntop toy\n')
        open(os.path.join(self.R, 'fpcheck_r1.log'), 'w').write('kept\n')
        g = ['git', '-C', r, '-c', 'user.name=t', '-c', 'user.email=t@t']
        subprocess.run(g + ['init', '-q'], check=True)
        subprocess.run(g + ['add', 'rtl'], check=True)
        subprocess.run(g + ['commit', '-qm', 'x'], check=True)
        b = os.path.join(self.d, 'bin')
        os.makedirs(b)
        open(os.path.join(b, 'docker'), 'w').write(DOCKER)
        os.chmod(os.path.join(b, 'docker'), 0o755)
        self.env = dict(os.environ, PATH=b + ':' + os.environ['PATH'], FAKE_ARGS=os.path.join(self.d, 'args'))

    def tearDown(self):
        shutil.rmtree(self.d)

    def run_(self, verdict='pass'):
        return subprocess.run(['bash', os.path.join(self.root, 'rtl/iau/pnr/fpcheck.sh'), '--tag', 'pnr_t'],
                              env=dict(self.env, FAKE_VERDICT=verdict), capture_output=True, text=True)

    def test_no_odb_refused(self):
        p = self.run_()
        self.assertEqual(p.returncode, 64, p.stderr)
        self.assertFalse(os.path.exists(self.env['FAKE_ARGS']))

    def test_verdict_and_container_rules(self):
        os.makedirs(os.path.dirname(self.odb))
        open(self.odb, 'w').write('odb\n')
        p = self.run_('pass')
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        a = open(self.env['FAKE_ARGS']).read().split('\n')
        for want in ('iau2pnr_pnr_t_fpcheck', '8-15', '%s:%s:ro' % (self.root, self.root), 'ODB=' + self.odb,
                     'openroad/orfs@sha256:e979db8b56ed03b9a3c1407e9e6d2aae6b63a670193778676ff004b7ab446301'):
            self.assertIn(want, a)
        log = open(os.path.join(self.R, 'fpcheck.log')).read()
        self.assertIn('FPCHECK verdict=pass', log)
        self.assertIn('FPCHECK_RUN tag=pnr_t', log)
        self.assertTrue(os.path.exists(os.path.join(self.R, 'fpcheck_placement.rpt')))
        self.assertEqual(self.run_('fail (pins)').returncode, 1)
        self.assertEqual(open(os.path.join(self.R, 'fpcheck_r1.log')).read(), 'kept\n')


if __name__ == '__main__':
    unittest.main()
