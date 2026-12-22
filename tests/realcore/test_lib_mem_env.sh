#!/usr/bin/env bash
# Hermetic (CL5): the memory mode as an arm env entry. RC_HUGE 0|1 and RC_PERF_EXTRA empty|-g are exported on any mode and
# reach rc_mem_args; any other RC_* entry or value is refused (rc 2).
set -u
T="${TMPDIR:-/tmp}/lme.$$"; mkdir -p "$T"; trap 'rm -rf "$T"' EXIT
export RC_RUNTIME="$T/run" RC_RESULTS="$T/results"
LIB="$(cd "$(dirname "$0")/../../scripts/realcore" && pwd)/lib.sh"
fail=0
try() { ( unset RC_HUGE RC_PERF_EXTRA; . "$LIB"; rc_export_inv_env "$1" "$2" 2>/dev/null; rc=$?; echo "$rc $RC_HUGE [$RC_PERF_EXTRA] $(rc_mem_args 2048)" ); }
chk() { local got; got="$(try "$1" "$2")"; [ "$got" = "$3" ] || { echo "FAIL spec '$1' mode $2: got '$got' want '$3'"; fail=1; }; }
chk "RC_HUGE=1;RC_PERF_EXTRA=-g" 0 "0 1 [-g] --iova-mode va -s 2048"
chk "SPDK_PERF_WORKER_GROUP=1;RC_HUGE=1;RC_PERF_EXTRA=-g" 6 "0 1 [-g] --iova-mode va -s 2048"
chk "RC_PERF_EXTRA=-O 4096" 0 "0 0 [-O 4096] --no-huge -s 2048"   # Task 16a: scattered buffers
chk "RC_HUGE=0" 6 "0 0 [] --no-huge -s 2048"
chk "" 0 "0 0 [] --no-huge -s 2048"
chk "RC_HUGE=2" 0 "2 0 [] --no-huge -s 2048"
chk "RC_PERF_EXTRA=--foo" 0 "2 0 [] --no-huge -s 2048"
chk "RC_TGT_EXTRA=-g" 0 "2 0 [] --no-huge -s 2048"
[ "$fail" -eq 0 ] && echo "test_lib_mem_env OK" || { echo "test_lib_mem_env FAIL"; exit 1; }
