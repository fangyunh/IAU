"""summary.py <outdir> <tag>: the PNR line from the ORFS outputs run_pnr.sh copied to <outdir>.
Every key comes from one named file and key; a missing file or key prints NA, never a guess:
  6_report.json  finish__design__core__area, __die__area, __instance__utilization, __instance__count__stdcell,
                 finish__timing__setup__ws, __hold__ws (ps)
  5_2_route.json detailedroute__route__drc_errors
  5_1_grt.log    total overflow of the last congestion table ("Total ... maxH / maxV / total")
  4_1_cts.log    "Repair timing output passed lec test"; 6_report.log "Global output passed lec test" and the VDD
                 "Worstcase IR drop" (V); a LEC pass also needs kepler's "No difference was found" in 4_rsz_lec.log
                 / 6_final_lec.log (as the prep LEC); *_lec_check.log "Found difference" makes the LEC result FAIL
                 lec_rsz also covers the post-CTS setup step's LEC (post_cts.tcl, IAU2_CTS_SETUP_PHASES) once a
                 4_setup_lec{,_check}.log exists: "Global output passed lec test" in 4_1_cts.log + 4_setup_lec.log verdict
                 and the post-GRT repair's LEC (post_grt.tcl) once a 5_eco_lec{,_check}.log exists: the same message
                 in 5_1_grt.log + 5_eco_lec.log verdict
  export.log     EXPORT antenna_violations=<n>, EXPORT pg net=<n> unconnected=<n> (sum of VDD and VSS)
  rtl_sha.txt    TARGET <t> rc=<rc> ... wall_s=<s> lines: stage = last target with rc=0, wall_s = sum"""
import json
import os
import re
import sys


def text(out, f):
    try:
        with open(os.path.join(out, f)) as fh:
            return fh.read()
    except OSError:
        return None


def jget(out, f, key, fmt=lambda v: v):
    t = text(out, f)
    try:
        v = json.loads(t)[key] if t else None
    except (ValueError, KeyError):
        v = None
    return 'NA' if v is None else fmt(v)


def lec(out, log, ok, kep, check):
    t, k, d = text(out, log), text(out, kep), text(out, check)
    if d and 'Found difference' in d:
        return 'FAIL'
    # a kepler run that compared nothing has no positive verdict: never a pass on ORFS's stage message alone
    return 'pass' if t and ok in t and k and 'No difference was found' in k else 'NA'


def lec_rsz(out):
    v = [lec(out, '4_1_cts.log', 'Repair timing output passed lec test', '4_rsz_lec.log', '4_rsz_lec_check.log')]
    if text(out, '4_setup_lec.log') is not None or text(out, '4_setup_lec_check.log') is not None:
        v.append(lec(out, '4_1_cts.log', 'Global output passed lec test', '4_setup_lec.log', '4_setup_lec_check.log'))
    if text(out, '5_eco_lec.log') is not None or text(out, '5_eco_lec_check.log') is not None:
        v.append(lec(out, '5_1_grt.log', 'Global output passed lec test', '5_eco_lec.log', '5_eco_lec_check.log'))
    return 'FAIL' if 'FAIL' in v else 'NA' if 'NA' in v else 'pass'


def grt(out):
    t = text(out, '5_1_grt.log')
    tot = [ln.replace('/', ' ').split()[-1] for ln in (t or '').splitlines() if ln.startswith('Total') and '/' in ln]
    return tot[-1] if tot else 'NA'


def ir(out):
    # tempered: the match may not run past the next 'Net :' header into the VSS block
    m = re.search(r'^Net\s*:\s*VDD\b(?:(?!^Net\s*:).)*?^Worstcase IR drop\s*:\s*(\S+)\s*V', text(out, '6_report.log') or '',
                  re.S | re.M)
    return '%.2f' % (float(m.group(1)) * 1000) if m else 'NA'


def export(out):
    t = text(out, 'export.log') or ''
    a = re.search(r'^EXPORT antenna_violations=(\d+)', t, re.M)
    pg = re.findall(r'^EXPORT pg net=(VDD|VSS) unconnected=(\d+)', t, re.M)
    return (a.group(1) if a else 'NA'), (str(sum(int(n) for _, n in pg)) if len(pg) == 2 else 'NA')


def targets(out):
    rows = re.findall(r'^TARGET (\S+) rc=(\d+)\b.*?\bwall_s=(\d+)', text(out, 'rtl_sha.txt') or '', re.M)
    ok = [t for t, rc, _ in rows if rc == '0']
    return (ok[-1] if ok else 'NA'), (str(sum(int(w) for _, _, w in rows)) if rows else 'NA')


def main(argv):
    if len(argv) != 3:
        sys.stderr.write(__doc__ + '\n')
        return 2
    out, tag = argv[1:]
    r = '6_report.json'
    mm2 = lambda v: '%.4f' % (v / 1e6)
    ps = lambda v: '%.2f' % v
    stage, wall = targets(out)
    ant, pgu = export(out)
    kv = [('stage', stage), ('core_mm2', jget(out, r, 'finish__design__core__area', mm2)),
          ('die_mm2', jget(out, r, 'finish__design__die__area', mm2)),
          ('util', jget(out, r, 'finish__design__instance__utilization', lambda v: '%.4f' % v)),
          ('cells', jget(out, r, 'finish__design__instance__count__stdcell')),
          ('drc', jget(out, '5_2_route.json', 'detailedroute__route__drc_errors')),
          ('antenna', ant), ('grt_overflow', grt(out)), ('pg_unconnected', pgu),
          ('lec_rsz', lec_rsz(out)),
          ('lec_final', lec(out, '6_report.log', 'Global output passed lec test', '6_final_lec.log', '6_final_lec_check.log')),
          ('setup_ws_orfs', jget(out, r, 'finish__timing__setup__ws', ps)),
          ('hold_ws_orfs', jget(out, r, 'finish__timing__hold__ws', ps)), ('ir_drop_mv', ir(out)), ('wall_s', wall)]
    print('PNR %s %s' % (tag, ' '.join('%s=%s' % kv_ for kv_ in kv)))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
