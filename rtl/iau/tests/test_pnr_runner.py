"""run_pnr.sh control flow (Task 4 review fixes) in a throwaway root: guard, docker and floorplan.py are stubs, so no
P&R runs; the real run_pnr.sh and summary.py are copied in. Covers: pnr.pass only on rc 0 (else pnr.fail, no link),
the Fmax-hit branch, a new run clears every non-prep output and rebuilds the floorplan, a resume keeps it and refuses
other levers or changed flow files (also after a runner killed during make, which leaves no TARGET line), levers only
under rtl/iau/pnr/levers/ (no extra mount), one runner per tag (run.lock), a finish needs every PNR key, routed.spef and
netlist.v, pnr.pass and syn/<tag> are gone while make runs, prep is refused on a tag with P&R outputs and drops levers.id,
--netlist/--period/--top must match the prep, a real syn/<tag> directory is never replaced, no syn/<tag> link when
summary.py fails. The make stub copies the summary fixture (fixtures/pnr_metrics) as the ORFS logs."""
import fcntl
import hashlib
import os
import shutil
import subprocess
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
DOCKER = r'''#!/bin/bash
a=("$@"); while [ "$1" != --name ]; do shift; done; t=${2##*_}
printf '%s\n' "${a[@]}" > "$FAKE_W/args_$t"
case $t in lec) echo 'No difference was found'; exit 0;; link) echo 'LINK insts=1 macros=0 unresolved=0'; exit 0;;
  export) grep '^EXPORT' "$FAKE_FIX/export.log"; mkdir -p "$FAKE_W/export"; echo 'module toy; endmodule' > "$FAKE_W/export/netlist.v"
    exit 0;; esac
ls "$FAKE_R" "$FAKE_R/../../syn" > "$FAKE_W/r_at_$t"  # what the results dir offers while make runs
[ -z "$FAKE_COMMIT" ] || git -C "$FAKE_COMMIT" -c user.name=t -c user.email=t@t commit -q --allow-empty -m during
b=$FAKE_W/logs/asap7/toy/base; q=$FAKE_W/results/asap7/toy/base; mkdir -p "$b" "$q"
cp "$FAKE_FIX"/*.log "$FAKE_FIX"/*.json "$b/"; rm -f "$b/export.log" ${FAKE_DROP:+"$b/$FAKE_DROP"}
touch "$q/6_final.odb"; [ -n "$FAKE_NOSPEF" ] || echo '*SPEF stub' > "$q/6_final.spef"
[ -z "$FAKE_FMAX" ] || echo 'fmax planted by test_pnr_runner' > "$b/planted.log"
[ -z "$FAKE_BADJSON" ] || echo '{"finish__design__core__area": "x"}' > "$b/6_report.json"  # summary.py crashes
exit ${FAKE_RC:-0}
'''
YOSYS = '#!/bin/bash\nprintf "module toy;\\nendmodule\\n" > "$OUT"\n'
FIX = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'fixtures', 'pnr_metrics')
FLOW = ('config.mk', 'iau2_pnr.sdc', 'pdn.tcl', 'post_cts.tcl', 'post_resize.tcl', 'pre_grt.tcl', 'post_grt.tcl', 'platform.tcl',
        'lec_stubs.v')
FLOORPLAN = '''import sys
out = sys.argv[sys.argv.index('--out') + 1]
open(out + '/fp_calls', 'a').write(' '.join(sys.argv[1:]) + '\\n')
open(out + '/fp.mk', 'w').write('# stub\\n')
print('FP stub')
'''


class T(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        r = self.root = os.path.join(self.d, 'root')
        pnr = os.path.join(r, 'rtl/iau/pnr')
        os.makedirs(pnr)
        os.makedirs(os.path.join(r, 'rtl/iau/scripts'))
        for f in ('run_pnr.sh', 'summary.py'):
            shutil.copy(os.path.join(ROOT, 'rtl/iau/pnr', f), pnr)
        open(os.path.join(pnr, 'floorplan.py'), 'w').write(FLOORPLAN)
        open(os.path.join(pnr, 'legalize_lef.py'), 'w').write('print("LEF stub")\n')
        for f in FLOW:
            open(os.path.join(pnr, f), 'w').write('# stub %s\n' % f)
        os.makedirs(os.path.join(pnr, 'levers'))
        for f, v in (('a.mk', 1), ('b.mk', 2)):
            open(os.path.join(pnr, 'levers', f), 'w').write('export A = %d\n' % v)
        open(os.path.join(r, 'rtl/iau/scripts/guard.sh'), 'w').write('')
        bin_ = os.path.join(self.d, 'bin')
        os.makedirs(bin_)
        for f, t in (('docker', DOCKER), ('yosys', YOSYS)):
            open(os.path.join(bin_, f), 'w').write(t)
            os.chmod(os.path.join(bin_, f), 0o755)
        for s in ('syn_t', 'syn_u'):
            os.makedirs(os.path.join(r, 'results/iau_rtl/syn', s))
            open(os.path.join(r, 'results/iau_rtl/syn', s, 'netlist.v'), 'w').write('module %s;\nendmodule\n' % s)
        self.R = os.path.join(r, 'results/iau_rtl/pnr/pnr_t')
        self.W = os.path.join(r, '.build/iau2_pnr/pnr_t')
        self.link = os.path.join(r, 'results/iau_rtl/syn/pnr_t')
        os.makedirs(self.R)
        sha = hashlib.sha256(open(os.path.join(r, 'results/iau_rtl/syn/syn_t/netlist.v'), 'rb').read()).hexdigest()
        self.prep = {'pnr_in.v': 'module toy;\nendmodule\n', 'prep.pass': 'PREP pnr_t\n', 'prep.log': 'p\n',
                     'lec_prep.log': 'No difference was found\n', 'link.log': 'LINK\n',
                     'rtl_sha.txt': 'syn_netlist_sha256 %s\nperiod_ps 3333\ntop toy\n' % sha}
        for f, t in self.prep.items():
            open(os.path.join(self.R, f), 'w').write(t)
        g = ['git', '-C', r, '-c', 'user.name=t', '-c', 'user.email=t@t']
        subprocess.run(g + ['init', '-q'], check=True)
        subprocess.run(g + ['add', 'rtl'], check=True)
        subprocess.run(g + ['commit', '-qm', 'stub'], check=True)
        self.env = dict(os.environ, PATH=bin_ + os.pathsep + os.environ['PATH'], FAKE_W=self.W, FAKE_R=self.R, FAKE_FIX=FIX)

    def tearDown(self):
        shutil.rmtree(self.d)

    def run_pnr(self, *args, net='syn_t', top='toy', period='3333', **env):
        cmd = ['bash', os.path.join(self.root, 'rtl/iau/pnr/run_pnr.sh'), '--tag', 'pnr_t', '--netlist', net, '--top', top,
               '--period', period] + list(args)
        return subprocess.run(cmd, capture_output=True, text=True, env=dict(self.env, **env)).returncode

    def has(self, f):
        return os.path.exists(os.path.join(self.R, f))

    def targets(self):
        with open(os.path.join(self.R, 'rtl_sha.txt')) as f:
            return [ln for ln in f if ln.startswith('TARGET ')]

    def lev(self, f):
        return os.path.join(self.root, 'rtl/iau/pnr/levers', f)

    def at_make(self, t):
        with open(os.path.join(self.W, 'r_at_' + t)) as f:
            return f.read().split()

    def fp_calls(self):
        with open(os.path.join(self.W, 'fp_calls')) as f:
            return len(f.readlines())

    def test_flow(self):
        # stale outputs of an earlier run, incl. a sign-off file, a copied report log and a replay subdir
        for f in ('drt_antennas.log', 'sta_tt.pass', 'pnr.fail'):
            open(os.path.join(self.R, f), 'w').write('old\n')
        os.makedirs(os.path.join(self.R, 'gate'))
        self.assertEqual(self.run_pnr('--to', 'finish', '--levers', self.lev('a.mk')), 0)
        self.assertEqual(sorted(os.listdir(self.R)), sorted(list(self.prep) + [f for f in os.listdir(FIX) if f != 'rtl_sha.txt'] + [
            'fp.log', 'make_finish.log', 'pnr.pass', 'stage_times.txt', 'routed.spef', 'netlist.v']))
        self.assertTrue(os.path.islink(self.link))
        self.assertRegex(self.targets()[-1], r'^TARGET finish rc=0 levers=rtl/iau/pnr/levers/a\.mk@[0-9a-f]{16} resume=0 ')
        # the levers file is read from the read-only repo mount: no mount of its own
        args = open(os.path.join(self.W, 'args_finish')).read().split('\n')
        self.assertEqual(args.count('-v'), 2)
        self.assertIn(' IAU2_LEVERS=%s ' % self.lev('a.mk'), args[-2] + ' ')
        self.assertEqual(self.fp_calls(), 1)
        # prep on a tag with P&R outputs: refused, nothing deleted
        before = sorted(os.listdir(self.R))
        self.assertEqual(self.run_pnr('--to', 'prep'), 64)
        self.assertEqual(sorted(os.listdir(self.R)), before)
        # another syn netlist than the prep's, a resume with other levers (or none): refused
        self.assertEqual(self.run_pnr('--to', 'finish', '--resume', net='syn_u'), 64)
        self.assertEqual(self.run_pnr('--to', 'finish', '--resume', '--levers', self.lev('b.mk')), 64)
        self.assertEqual(self.run_pnr('--to', 'finish', '--resume'), 64)
        # resume with the same levers and an Fmax line in the outputs: rc 1, pnr.fail, no pnr.pass, no link
        self.assertEqual(self.run_pnr('--to', 'finish', '--resume', '--levers', self.lev('a.mk'), FAKE_FMAX='1'), 1)
        self.assertTrue(self.has('pnr.fail') and not self.has('pnr.pass') and not os.path.lexists(self.link))
        # the earlier run's pnr.pass and syn/<tag> link were gone while make ran
        self.assertFalse({'pnr.pass', 'pnr_t'} & set(self.at_make('finish')))
        self.assertRegex(self.targets()[-1], r'^TARGET finish rc=1 .* resume=1 ')
        self.assertEqual(self.fp_calls(), 1)  # a resume keeps the floorplan
        # a new run with a failing make: rc kept, pnr.fail, TARGET lines of the earlier run gone, floorplan rebuilt
        self.assertEqual(self.run_pnr('--to', 'finish', FAKE_RC='2'), 2)
        self.assertTrue(self.has('pnr.fail') and not self.has('pnr.pass') and not os.path.lexists(self.link))
        self.assertFalse(self.has('planted.log'))
        self.assertEqual(len(self.targets()), 1)
        self.assertEqual(self.fp_calls(), 2)

    def test_head_at_start(self):
        # a commit landing while make runs (r4: six unrelated commits): head= names the commit the run started on
        h = subprocess.run(['git', '-C', self.root, 'rev-parse', '--short', 'HEAD'], capture_output=True, text=True).stdout.strip()
        self.assertEqual(self.run_pnr('--to', 'finish', '--levers', self.lev('a.mk'), FAKE_COMMIT=self.root), 0)
        self.assertIn(' head=%s ' % h, self.targets()[-1])

    def test_floorplan_channel_lever(self):
        # a lever file's IAU2_FP_CHANNEL reaches floorplan.py (--channel); no levers: --channel 0
        c = self.lev('c.mk')
        open(c, 'w').write('export CTS_ARGS = x\nexport IAU2_FP_CHANNEL = 8.64\n')
        self.assertEqual(self.run_pnr('--to', 'cts', '--levers', c), 0)
        self.assertEqual(self.run_pnr('--to', 'cts'), 0)
        with open(os.path.join(self.W, 'fp_calls')) as f:
            calls = [ln.split() for ln in f]
        self.assertEqual([a[a.index('--channel') + 1] if '--channel' in a else None for a in calls], ['8.64', '0'])

    def test_floorplan_growth_lever(self):
        # a lever file's IAU2_FP_GROWTH reaches floorplan.py (--growth); no levers or no growth line: --growth 0.15
        g, c = self.lev('g.mk'), self.lev('c.mk')
        open(g, 'w').write('export IAU2_FP_GROWTH = 0.50\nexport IAU2_FP_CHANNEL = 8.64\n')
        open(c, 'w').write('export IAU2_FP_CHANNEL = 8.64\n')
        for a in (('--levers', g), (), ('--levers', c)):
            self.assertEqual(self.run_pnr('--to', 'cts', *a), 0)
        with open(os.path.join(self.W, 'fp_calls')) as f:
            calls = [ln.split() for ln in f]
        self.assertEqual([a[a.index('--growth') + 1] for a in calls], ['0.50', '0.15', '0.15'])

    def test_floorplan_lever_other_forms(self):
        # make accepts these forms, the runner's parse does not: refused (64) before any change, not a silent default
        before = sorted(os.listdir(self.R))
        x = self.lev('x.mk')
        for t in ('export IAU2_FP_GROWTH := 0.50', 'override export IAU2_FP_GROWTH = 0.50', 'IAU2_FP_GROWTH = 0.50',
                  'export IAU2_FP_GROWTH = 0.50 # note', 'export IAU2_FP_CHANNEL := 8.64',
                  'export IAU2_FP_CHANEL = 8.64'):  # a misspelled name: make takes it, the floorplan would stay default
            open(x, 'w').write('export A = 1\n%s\n' % t)
            self.assertEqual(self.run_pnr('--to', 'cts', '--levers', x), 64, t)
        self.assertEqual(sorted(os.listdir(self.R)), before)
        self.assertFalse(os.path.exists(os.path.join(self.W, 'fp_calls')))
        # a comment that names a lever is no lever
        open(x, 'w').write('# IAU2_FP_GROWTH := 0.3 was tried\nexport IAU2_FP_GROWTH = 0.50\n')
        self.assertEqual(self.run_pnr('--to', 'cts', '--levers', x), 0)
        with open(os.path.join(self.W, 'fp_calls')) as f:
            self.assertIn('--growth 0.50 ', f.read())

    def test_resume_after_killed_run(self):
        a, b = self.lev('a.mk'), self.lev('b.mk')
        self.assertEqual(self.run_pnr('--to', 'cts', '--levers', a), 0)
        # the runner killed during make: the earlier TARGET lines are deleted and its own is never written
        p = os.path.join(self.R, 'rtl_sha.txt')
        keep = [ln for ln in open(p) if not ln.startswith('TARGET ')]
        open(p, 'w').writelines(keep)
        self.assertEqual(self.run_pnr('--to', 'finish', '--resume', '--levers', b), 64)
        self.assertEqual(self.run_pnr('--to', 'finish', '--resume'), 64)
        self.assertEqual(self.targets(), [])
        self.assertEqual(self.run_pnr('--to', 'finish', '--resume', '--levers', a), 0)
        # ORFS dirs without the levers record of their run: refused
        os.remove(os.path.join(self.W, 'levers.id'))
        self.assertEqual(self.run_pnr('--to', 'finish', '--resume', '--levers', a), 64)

    def test_resume_refuses_changed_flow(self):
        # a flow file make reads at a later stage changed since the ORFS dirs started: no resume (post_resize.tcl: the
        # POST_RESIZE_TCL hook a lever file names, Task 6 r4; post_grt.tcl, Task 7 r1; pre_grt.tcl, Task 7 r2)
        for f in ('pdn.tcl', 'post_resize.tcl', 'pre_grt.tcl', 'post_grt.tcl'):
            self.assertEqual(self.run_pnr('--to', 'cts', '--levers', self.lev('a.mk')), 0, f)
            open(os.path.join(self.root, 'rtl/iau/pnr', f), 'a').write('# changed\n')
            self.assertEqual(self.run_pnr('--to', 'finish', '--resume', '--levers', self.lev('a.mk')), 64, f)

    def test_levers_only_from_lever_dir(self):
        c = os.path.join(self.d, 'c.mk')
        open(c, 'w').write('export A = 3\n')
        before = sorted(os.listdir(self.R))
        for f in (c, self.lev('none.mk'), os.path.join(self.root, 'rtl/iau/pnr/config.mk')):
            self.assertEqual(self.run_pnr('--to', 'finish', '--levers', f), 64, f)
        self.assertEqual(sorted(os.listdir(self.R)), before)

    def test_lock(self):
        os.makedirs(self.W)
        with open(os.path.join(self.W, 'run.lock'), 'w') as f:
            fcntl.flock(f, fcntl.LOCK_EX)
            before = sorted(os.listdir(self.R))
            self.assertEqual(self.run_pnr('--to', 'finish'), 75)
            self.assertEqual(sorted(os.listdir(self.R)), before)
        self.assertEqual(self.run_pnr('--to', 'finish'), 0)

    def test_finish_needs_every_key(self):
        # make rc 0 but a reached key prints NA or a sign-off input is missing: pnr.fail, TARGET rc=1, no link
        for env in ({'FAKE_NOSPEF': '1'}, {'FAKE_DROP': '5_2_route.json'}):
            self.assertEqual(self.run_pnr('--to', 'finish', **env), 1, env)
            self.assertTrue(self.has('pnr.fail') and not self.has('pnr.pass') and not os.path.lexists(self.link), env)
            self.assertRegex(self.targets()[-1], r'^TARGET finish rc=1 ')
        self.assertEqual(self.run_pnr('--to', 'finish'), 0)

    def test_prep_drops_levers_id(self):
        # the results dir is lost, the ORFS dirs of that run stay: a new prep must not let them be resumed
        self.assertEqual(self.run_pnr('--to', 'cts', '--levers', self.lev('a.mk')), 0)
        shutil.rmtree(self.R)
        self.assertEqual(self.run_pnr('--to', 'prep'), 0)
        self.assertTrue(self.has('prep.pass'))
        self.assertFalse(os.path.exists(os.path.join(self.W, 'levers.id')))
        self.assertEqual(self.run_pnr('--to', 'finish', '--resume', '--levers', self.lev('a.mk')), 64)

    def test_summary_crash_no_link(self):
        # make and export pass, summary.py stops the script: no pnr.pass, no syn/<tag>
        self.assertNotEqual(self.run_pnr('--to', 'finish', FAKE_BADJSON='1'), 0)
        self.assertFalse(self.has('pnr.pass') or os.path.lexists(self.link))

    def test_refusals_before_any_change(self):
        before = sorted(os.listdir(self.R))
        self.assertEqual(self.run_pnr('--to', 'finish', period='2000'), 64)
        self.assertEqual(self.run_pnr('--to', 'finish', top='other'), 64)
        # syn/<tag> as a real directory (a synthesis result): refused, left as it is
        os.makedirs(self.link)
        open(os.path.join(self.link, 'netlist.v'), 'w').write('keep\n')
        self.assertEqual(self.run_pnr('--to', 'finish'), 64)
        self.assertFalse(os.path.islink(self.link))
        self.assertEqual(os.listdir(self.link), ['netlist.v'])
        self.assertEqual(sorted(os.listdir(self.R)), before)


if __name__ == '__main__':
    unittest.main()
