#!/usr/bin/env bash
# Hermetic: rc_cpuset_to_mask keeps every mask below CPU 64 and is right above it (CL4 r650 layout uses CPUs up to 68).
set -u
T="${TMPDIR:-/tmp}/lcm.$$"; mkdir -p "$T"; trap 'rm -rf "$T"' EXIT
export RC_RUNTIME="$T/run" RC_RESULTS="$T/results"
LIB="$(cd "$(dirname "$0")/../../scripts/realcore" && pwd)/lib.sh"
fail=0
chk() { local got; got="$( . "$LIB"; rc_cpuset_to_mask "$1")"; [ "$got" = "$2" ] || { echo "FAIL $1: got '$got' want '$2'"; fail=1; }; }
chk 0 0x1
chk 0,1 0x3
chk 4-7 0xf0
chk 2,4,6,8 0x154
chk 2,2,4 0x14
chk 63 0x8000000000000000
chk 64 0x10000000000000000
chk 2,68 0x100000000000000004
chk 50-52 0x1c000000000000
[ "$fail" = 0 ] && echo "test_lib_cpuset_mask OK"
exit "$fail"
