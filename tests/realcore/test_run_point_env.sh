#!/usr/bin/env bash
# Hermetic (IAU-next P4.6 M6): run_point.sh's host-env block (# >>> rc_point_env ... # <<< rc_point_env) unsets every
# inherited SPDK_IAU_* / SPDK_UNCORE_* BEFORE the point's env column (checked against the mode) and the mode's own
# switches (rc_host_mode_env, after the target starts), so a caller's exported knob never leaks into a point. The
# block is extracted and run with lib.sh (as test_run_point_watchdog.sh does with rc_wait_perf); its position in
# run_point.sh is checked too. Nothing is started.
set -u
SRC="$(cd "$(dirname "$0")/../../scripts/realcore" && pwd)"
RP="$SRC/run_point.sh"; LIB="$SRC/lib.sh"
T="$(mktemp -d "${TMPDIR:-/tmp}/rpe.XXXXXX")"; trap 'rm -rf "$T"' EXIT
export RC_RUNTIME="$T/run" RC_RESULTS="$T/results"
fail=0
sed -n '/^# >>> rc_point_env/,/^# <<< rc_point_env/p' "$RP" > "$T/blk.sh"
[ -s "$T/blk.sh" ] || { echo "FAIL rc_point_env block not found in run_point.sh"; exit 1; }
b=$(grep -n '^# >>> rc_point_env' "$RP" | cut -d: -f1)
s=$(grep -n 'start_target.sh" --dev-cpus' "$RP" | cut -d: -f1)
h=$(grep -n '^rc_host_mode_env "\$MODE"' "$RP" | cut -d: -f1)
x=$(grep -n '^rc_export_inv_env\|rc_export_inv_env "\$ENV_SPEC"' "$RP" | cut -d: -f1 | tr '\n' ' ')
{ [ -n "$b" ] && [ -n "$s" ] && [ -n "$h" ] && [ "$b" -lt "$s" ] && [ "$s" -lt "$h" ]; } \
  || { echo "FAIL order: block $b, target launch $s, rc_host_mode_env $h"; fail=1; }
[ "$(echo $x | wc -w)" -eq 1 ] && [ "$x" -gt "$b" ] && [ "$x" -lt "$s" ] \
  || { echo "FAIL rc_export_inv_env must run once, inside the block (lines: $x)"; fail=1; }
probe() {   # mode env_spec -> the point's SPDK_IAU_* / SPDK_UNCORE_* after the block and rc_host_mode_env, then rc=
  ( export SPDK_IAU_GROUP=1 SPDK_IAU_TILE=1 SPDK_IAU_DESC_STRIDE=40 SPDK_IAU_FUTURE=1 SPDK_UNCORE_MODE_D=1 \
           SPDK_UNCORE_MODE_E=1 SPDK_UNCORE_FUTURE=1 SPDK_INV_THIN=0
    . "$LIB"; MODE="$1"; ENV_SPEC="$2"
    . "$T/blk.sh" 2> /dev/null
    rc_host_mode_env "$MODE"
    env | grep -E '^(SPDK_IAU_|SPDK_UNCORE_|SPDK_INV_THIN=)' | LC_ALL=C sort | tr '\n' ' ' ); echo "rc=$?"
}
chk() { local got; got="$(probe "$1" "$2")"; [ "$got" = "$3" ] || { echo "FAIL mode $1 env '$2': got '$got' want '$3'"; fail=1; }; }
chk 0 "" "SPDK_INV_THIN=0 rc=0"
chk 4 "" "SPDK_INV_THIN=0 SPDK_UNCORE_MODE_C=1 SPDK_UNCORE_MODE_D=1 rc=0"
chk 5 "" "SPDK_IAU_ENGINE=1 SPDK_INV_THIN=0 SPDK_UNCORE_MODE_C=1 SPDK_UNCORE_MODE_D=1 rc=0"
chk 6 "" "SPDK_IAU_TILE=1 SPDK_INV_THIN=0 rc=0"
chk 6 "SPDK_IAU_DESC_STRIDE=48" "SPDK_IAU_DESC_STRIDE=48 SPDK_IAU_TILE=1 SPDK_INV_THIN=0 rc=0"
chk 0 "SPDK_IAU_S2=1" "SPDK_IAU_S2=1 SPDK_INV_THIN=0 rc=0"
chk 4 "SPDK_IAU_DESC_STRIDE=48" "rc=2"
chk 0 "SPDK_IAU_RCONS=1" "rc=2"
chk 6 "SPDK_IAU_S2=1" "rc=2"
# P4.8b: a mode 6 group-ring point's env column (SPDK_IAU_GROUP=1, SPDK_IAU_RINGS=2 and perf's SPDK_PERF_WORKER_GROUP=1)
# passes the block's checks and reaches perf; the caller's SPDK_IAU_DESC_STRIDE=40 does not; mode 5 refuses it
chk 6 "SPDK_IAU_GROUP=1;SPDK_PERF_WORKER_GROUP=1;SPDK_IAU_RINGS=2" "SPDK_IAU_GROUP=1 SPDK_IAU_RINGS=2 SPDK_IAU_TILE=1 SPDK_INV_THIN=0 rc=0"
chk 5 "SPDK_IAU_GROUP=1;SPDK_PERF_WORKER_GROUP=1;SPDK_IAU_RINGS=2" "rc=2"
# P4.8e: SPDK_IAU_DB_BATCH (the group pass's doorbell policy) is a mode 6 knob like the other tile ones
chk 6 "SPDK_IAU_GROUP=1;SPDK_IAU_DB_BATCH=16" "SPDK_IAU_DB_BATCH=16 SPDK_IAU_GROUP=1 SPDK_IAU_TILE=1 SPDK_INV_THIN=0 rc=0"
chk 4 "SPDK_IAU_DB_BATCH=16" "rc=2"
chk 0 "SPDK_IAU_DB_BATCH=16" "rc=2"
got="$( ( . "$LIB"; MODE=6; ENV_SPEC="SPDK_IAU_GROUP=1;SPDK_PERF_WORKER_GROUP=1;SPDK_IAU_RINGS=2"
          . "$T/blk.sh" 2> /dev/null; echo "wg=${SPDK_PERF_WORKER_GROUP:-unset}" ) )"
[ "$got" = "wg=1" ] || { echo "FAIL mode 6 group env: SPDK_PERF_WORKER_GROUP $got"; fail=1; }
# P14 Task 4: the target's max queue depth comes from RC_TGT_QDEPTH, default 1024 (start_target.sh's own default)
sed -n '/start_target.sh" --dev-cpus/,/target_start_/p' "$RP" | grep -qF -- '--qdepth "${RC_TGT_QDEPTH:-1024}"' \
  || { echo "FAIL run_point.sh must pass --qdepth \"\${RC_TGT_QDEPTH:-1024}\" to start_target.sh"; fail=1; }
[ "$fail" -eq 0 ] && echo "PASS run_point env" || exit 1
