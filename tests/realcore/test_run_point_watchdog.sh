#!/usr/bin/env bash
# Functional test of rc_wait_perf extracted from run_point.sh; uses sleep as a fake perf.
set -u
SRC="$(dirname "$0")/../../scripts/realcore/run_point.sh"
T="${TMPDIR:-/tmp}/wd.$$"; mkdir -p "$T"; trap 'rm -rf "$T"' EXIT
sed -n '/^# >>> rc_wait_perf/,/^# <<< rc_wait_perf/p' "$SRC" > "$T/fn.sh"
[ -s "$T/fn.sh" ] || { echo "FAIL: function not found"; exit 1; }
. "$T/fn.sh"
sleep 1 & p=$!; rc_wait_perf $p 10 $SECONDS "$T/l"; rc=$?
[ $rc -eq 0 ] || { echo "FAIL normal rc=$rc"; exit 1; }
bash -c 'sleep 1; exit 7' & p=$!; rc_wait_perf $p 10 $SECONDS "$T/l"; rc=$?
[ $rc -eq 7 ] || { echo "FAIL passthrough rc=$rc"; exit 1; }
sleep 100 & p=$!; rc_wait_perf $p 2 $SECONDS "$T/l" 2> "$T/err"; rc=$?
[ $rc -eq 124 ] || { echo "FAIL timeout rc=$rc"; exit 1; }
kill -0 $p 2>/dev/null && { echo "FAIL still alive"; exit 1; }
grep -q "^PERF_WATCHDOG timeout pid=$p after=" "$T/err" && grep -q PERF_WATCHDOG "$T/l" || { echo "FAIL msg"; exit 1; }
# SIGTERM-ignoring child -> SIGKILL path
bash -c 'trap "" TERM; while :; do sleep 1; done' & p=$!; sleep 0.3
rc_wait_perf $p 1 $SECONDS "$T/l" 2>/dev/null; rc=$?
[ $rc -eq 124 ] || { echo "FAIL kill rc=$rc"; exit 1; }
kill -0 $p 2>/dev/null && { echo "FAIL survived KILL"; exit 1; }
echo "PASS watchdog"
