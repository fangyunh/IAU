#!/usr/bin/env bash
# Hermetic (CL5): rc_split_status splits `rpc.py --server` replies into one file per controller; rc_wait_io returns when
# the poll groups hold the wanted IO qpairs, at its timeout, or at once when perf is gone; rc_left counts down a window.
set -u
T="${TMPDIR:-/tmp}/lwin.$$"; mkdir -p "$T"; trap 'kill "${P:-}" 2>/dev/null; rm -rf "$T"' EXIT
export RC_RUNTIME="$T/run" RC_RESULTS="$T/results"
. "$(cd "$(dirname "$0")/../../scripts/realcore" && pwd)/lib.sh"
fail=0
printf '[\n  {\n    "qid": 1\n  }\n]\n**STATUS=0\nboom\n**STATUS=1\n[]\n**STATUS=0\n' | rc_split_status "$T/q_c"
[ "$(python3 -c 'import json, sys; print(json.load(open(sys.argv[1]))[0]["qid"])' "$T/q_c1.json")" = 1 ] || { echo "FAIL c1"; fail=1; }
{ [ -f "$T/q_c2.json" ] && [ ! -s "$T/q_c2.json" ]; } || { echo "FAIL c2: a failed reply leaves an empty file"; fail=1; }
[ "$(cat "$T/q_c3.json")" = "[]" ] || { echo "FAIL c3"; fail=1; }
[ ! -e "$T/q_c4.json" ] || { echo "FAIL c4 exists"; fail=1; }
echo 0 > "$T/n"
rc_rpc() {   # fake nvmf_get_stats: 2 IO qpairs per call made so far, over two poll groups
  local c=$(( $(cat "$T/n") + 1 )); echo "$c" > "$T/n"
  printf '{"poll_groups": [{"current_io_qpairs": %d}, {"current_io_qpairs": %d}]}\n' "$c" "$c"
}
sleep 600 & P=$!
got=$(rc_wait_io 6 30 "$P")
{ [ "$(cat "$T/n")" = 3 ] && [ "$got" -le 2 ]; } || { echo "FAIL wait: calls $(cat "$T/n") waited $got"; fail=1; }
rc_rpc() { echo '{"poll_groups": []}'; }
got=$(rc_wait_io 1 1 "$P"); [ "$got" -ge 1 ] && [ "$got" -le 3 ] || { echo "FAIL timeout: waited $got"; fail=1; }
kill "$P"; wait "$P" 2>/dev/null
got=$(rc_wait_io 1 30 "$P"); [ "$got" = 0 ] || { echo "FAIL perf gone: waited $got"; fail=1; }
l=$(rc_left "$(date +%s.%N)" 5); python3 -c 'import sys; assert 4.5 < float(sys.argv[1]) <= 5.0' "$l" || { echo "FAIL rc_left $l"; fail=1; }
[ "$(rc_left 0 5)" = 0.000 ] || { echo "FAIL rc_left floor"; fail=1; }
[ "$fail" -eq 0 ] && echo "test_lib_window OK" || { echo "test_lib_window FAIL"; exit 1; }
