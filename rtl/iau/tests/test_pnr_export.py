"""export.tcl in tclsh with OpenROAD stubbed: routing obstructions (pre_grt.tcl, Task 7 r2) are removed in memory before
check_power_grid, which (as PSM-0069 in route r2) fails while any obstruction overlaps a PG shape; EXPORT lines."""
import os
import subprocess
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
EXPORT = os.path.join(ROOT, 'rtl/iau/pnr/export.tcl')
STUB = r'''
set ::log {}; set ::obs {%s}
proc rec {args} { lappend ::log $args }
proc mkobj {n body} { proc $n {cmd args} "switch \$cmd { $body default { error \"$n: \$cmd\" } }" }
proc read_db {f} { rec read_db $f }
proc write_verilog {args} { rec write_verilog {*}$args }
proc check_antennas {} { return 0 }
proc report_design_area {} {}
proc check_power_grid {args} {
  set f [lindex $args [expr {[lsearch $args -error_file] + 1}]]
  if {[llength $::obs]} { set h [open $f w]; puts $h "violation type: Shorts"; close $h; error PSM-0069 }
  rec check_power_grid [lindex $args 1] }
namespace eval ord { proc get_db_block {} { return blk }; proc get_db {} { return db } }
namespace eval odb { proc dbObstruction_destroy {o} { rec destroy $o; set ::obs [lsearch -all -inline -not $::obs $o] } }
mkobj db { getLibs { return {lib} } }
mkobj lib { getMasters { return {} } }
mkobj blk { getObstructions { return $::obs } getDbUnitsPerMicron { return 1000 } getInsts { return {} } }
set rc [catch {source %s} e]
foreach c $::log { puts "CALL $c" }
if {$rc} { puts stderr $e; exit 1 }
'''


def run(obs='o1 o2'):
    with tempfile.TemporaryDirectory() as out:
        env = dict(os.environ, ODB='/x/6_final.odb', OUT=out)
        r = subprocess.run(['tclsh'], input=STUB % (obs, EXPORT), capture_output=True, text=True, env=env)
    lines = r.stdout.split('\n')
    return r.returncode, r.stderr, [ln[5:] for ln in lines if ln.startswith('CALL ')], [ln for ln in lines if ln.startswith('EXPORT')]


class T(unittest.TestCase):
    def test_obstructions_removed_before_pg_check(self):
        rc, err, calls, out = run()
        self.assertEqual(rc, 0, err)
        self.assertEqual(calls[-4:], ['destroy o1', 'destroy o2', 'check_power_grid VDD', 'check_power_grid VSS'])
        self.assertEqual(out[:4], ['EXPORT antenna_violations=0', 'EXPORT obstructions_removed=2',
                                   'EXPORT pg net=VDD unconnected=0', 'EXPORT pg net=VSS unconnected=0'])

    def test_no_obstructions(self):
        rc, err, calls, out = run('')
        self.assertEqual(rc, 0, err)
        self.assertEqual(calls[-2:], ['check_power_grid VDD', 'check_power_grid VSS'])
        self.assertIn('EXPORT obstructions_removed=0', out)


if __name__ == '__main__':
    unittest.main()
