#!/usr/bin/env bash
# Hermetic: rc_host_mode_env sets/unsets the host mode switches; rc_select_variant refuses ut-* trees. Sourcing lib.sh only defines variables and
# functions (no side effects: no mkdir, no process), and RC_RUNTIME/RC_RESULTS point at a temp dir anyway.
set -u
T="${TMPDIR:-/tmp}/lme.$$"; mkdir -p "$T"; trap 'rm -rf "$T"' EXIT
export RC_RUNTIME="$T/run" RC_RESULTS="$T/results"
LIB="$(cd "$(dirname "$0")/../../scripts/realcore" && pwd)/lib.sh"
fail=0
probe() {   # mode -> "C D ENGINE V6" values ("-" = unset); the v6 knobs of an env column survive every mode
  ( . "$LIB"
    export SPDK_IAU_ENGINE=stale SPDK_UNCORE_MODE_C=stale SPDK_UNCORE_MODE_D=stale SPDK_IAU_TILE=stale SPDK_IAU_DESC_STRIDE=48
    rc_host_mode_env "$1"
    echo "${SPDK_UNCORE_MODE_C:--} ${SPDK_UNCORE_MODE_D:--} ${SPDK_IAU_ENGINE:--} ${SPDK_IAU_TILE:--} ${SPDK_IAU_DESC_STRIDE:--}" )
}
chk() { local got; got="$(probe "$1")"; [ "$got" = "$2" ] || { echo "FAIL mode $1: got '$got' want '$2'"; fail=1; }; }
chk 0 "- - - - 48"
chk 4 "1 1 - - 48"
chk 5 "1 1 1 - 48"
chk 7 "- - - - 48"   # IAU2 (Task 13): SPDK_IAU2=1 alone, checked below
chk 6 "- - - 1 48"    # IAU-next P4.6: mode 6 = host SPDK_IAU_TILE=1 alone (no Mode C/D, no SPDK_IAU_ENGINE)
# the target runs mode 5 for a mode 6 point (run_point.sh); other modes unchanged; anything else is refused
for mt in 0:0 4:4 5:5 6:5 7:7; do
  got="$( . "$LIB"; rc_target_mode "${mt%:*}" )"
  [ "$got" = "${mt#*:}" ] || { echo "FAIL rc_target_mode ${mt%:*}: got '$got' want '${mt#*:}'"; fail=1; }
done
( . "$LIB"; rc_target_mode 8 ) > /dev/null 2>&1 && { echo "FAIL rc_target_mode accepted 8"; fail=1; }
# IAU2: mode 7 sets SPDK_IAU2=1 (and every other mode unsets a stale one); IAU2 knobs only on mode 7; SPDK_IAU2 itself is the mode's
[ "$( . "$LIB"; export SPDK_IAU2=stale; rc_host_mode_env 7; echo "$SPDK_IAU2" )" = 1 ] || { echo "FAIL mode 7 SPDK_IAU2"; fail=1; }
[ -z "$( . "$LIB"; export SPDK_IAU2=1; rc_host_mode_env 0; echo "${SPDK_IAU2:-}" )" ] || { echo "FAIL mode 0 kept SPDK_IAU2"; fail=1; }
[ "$( . "$LIB"; rc_export_inv_env "SPDK_IAU2_DB_BATCH=8;IAU2_SLOTS=4" 7 && echo "$SPDK_IAU2_DB_BATCH $IAU2_SLOTS" )" = "8 4" ] || { echo "FAIL IAU2 knobs on mode 7"; fail=1; }
( . "$LIB"; rc_export_inv_env "SPDK_IAU2_DB_BATCH=8" 0 ) > /dev/null 2>&1 && { echo "FAIL IAU2 knob accepted on mode 0"; fail=1; }
( . "$LIB"; rc_export_inv_env "SPDK_IAU2=1" 7 ) > /dev/null 2>&1 && { echo "FAIL SPDK_IAU2=1 accepted in an env column"; fail=1; }
[ -z "$( . "$LIB"; export SPDK_IAU2=1 SPDK_IAU2_RESET=1; rc_scrub_host_env; echo "${SPDK_IAU2:-}${SPDK_IAU2_RESET:-}" )" ] || { echo "FAIL scrub left SPDK_IAU2*"; fail=1; }
# rc_export_inv_env SPEC MODE: the tile host knobs (exact names) only with mode 6, SPDK_IAU_S2 only with mode 0,
# IAU_ENG_FAULT_* any mode; SPDK_IAU_TILE / SPDK_IAU_ENGINE (the mode sets them) and other SPDK_IAU_ names are refused
# with rc 2; without a mode the mode-bound knobs are refused
clean_env() { for _n in $(compgen -e); do case "$_n" in SPDK_IAU_*|IAU_ENG_FAULT_*|IAU_DEV_FAULT_*) unset "$_n" ;; esac; done; }
got="$( clean_env; . "$LIB"; rc_export_inv_env "SPDK_IAU_GROUP=1;SPDK_IAU_FAST=1;SPDK_IAU_RINGS=2;SPDK_IAU_RING_ENTRIES=4096;SPDK_IAU_DESC_STRIDE=48;SPDK_IAU_RCONS=1;SPDK_IAU_DB_BATCH=16;IAU_ENG_FAULT_ERR_EVERY=9;IAU_DEV_FAULT_ERR_EVERY_C0=5" 6 \
        && env | grep -E '^(SPDK_IAU_|IAU_ENG_FAULT_|IAU_DEV_FAULT_)' | LC_ALL=C sort | tr '\n' ' ' )"
want="IAU_DEV_FAULT_ERR_EVERY_C0=5 IAU_ENG_FAULT_ERR_EVERY=9 SPDK_IAU_DB_BATCH=16 SPDK_IAU_DESC_STRIDE=48 SPDK_IAU_FAST=1 SPDK_IAU_GROUP=1 SPDK_IAU_RCONS=1 SPDK_IAU_RINGS=2 SPDK_IAU_RING_ENTRIES=4096 "
[ "$got" = "$want" ] || { echo "FAIL rc_export_inv_env v6 names (mode 6): got '$got'"; fail=1; }
got="$( clean_env; . "$LIB"; rc_export_inv_env "SPDK_IAU_S2=1;IAU_ENG_FAULT_ERR_EVERY=9" 0 && env | grep -E '^(SPDK_IAU_|IAU_ENG_)' | LC_ALL=C sort | tr '\n' ' ' )"
[ "$got" = "IAU_ENG_FAULT_ERR_EVERY=9 SPDK_IAU_S2=1 " ] || { echo "FAIL rc_export_inv_env S2 on mode 0: got '$got'"; fail=1; }
refuse() {   # spec mode message
  local out rc
  out="$( clean_env; . "$LIB"; rc_export_inv_env "IAU_DEV_CHANNELS=64;$1" "$2" 2>&1 )"; rc=$?
  { [ "$rc" -eq 2 ] && [[ "$out" == *"$3"* ]]; } || { echo "FAIL rc_export_inv_env '$1' mode '$2': rc=$rc out='$out'"; fail=1; }
}
for bad in SPDK_IAU_TILE=1 SPDK_IAU_ENGINE=1; do refuse "$bad" 6 "is set by the mode"; done
for bad in SPDK_IAU_RINGSX=2 SPDK_IAU_OTHER=1 IAU_ENG_X=1; do refuse "$bad" 6 "env entry not allowed: $bad"; done
for m in 0 4 5 ""; do
  for k in SPDK_IAU_GROUP SPDK_IAU_FAST SPDK_IAU_RINGS SPDK_IAU_RING_ENTRIES SPDK_IAU_DESC_STRIDE SPDK_IAU_RCONS SPDK_IAU_DB_BATCH; do
    refuse "$k=1" "$m" "a v6 knob on a mode ${m:-?} point"
  done
done
for m in 4 5 6 ""; do refuse SPDK_IAU_S2=1 "$m" "S2 is a mode 0 knob"; done
# rc_scrub_host_env (M6): every inherited SPDK_IAU_* and SPDK_UNCORE_* is unset, nothing else
got="$( export SPDK_IAU_GROUP=1 SPDK_IAU_TILE=1 SPDK_IAU_FUTURE=1 SPDK_UNCORE_MODE_D=1 SPDK_UNCORE_FUTURE=1 SPDK_INV_THIN=1 IAU_DEV_CHANNELS=64
        . "$LIB"; rc_scrub_host_env; env | grep -E '^(SPDK_IAU_|SPDK_UNCORE_|SPDK_INV_THIN|IAU_DEV_CHANNELS)' | LC_ALL=C sort | tr '\n' ' ' )"
[ "$got" = "IAU_DEV_CHANNELS=64 SPDK_INV_THIN=1 " ] || { echo "FAIL rc_scrub_host_env: got '$got'"; fail=1; }
[ ! -e "$T/run" ] && [ ! -e "$T/results" ] || { echo "FAIL lib.sh created directories"; fail=1; }
# rc_select_variant refuses ut-* (unit-test trees are never measurement binaries), both as a call and via RC_VARIANT
# at source time (start_target.sh / stop_target.sh select the target build that way); other variants still select.
( . "$LIB"; rc_select_variant ut-base ) 2>/dev/null && { echo "FAIL rc_select_variant accepted ut-base"; fail=1; }
RC_VARIANT=ut-base bash -c '. "$1"' _ "$LIB" 2>/dev/null && { echo "FAIL lib.sh accepted RC_VARIANT=ut-base"; fail=1; }
got="$( . "$LIB"; rc_select_variant nx-p3a; echo "$RC_BIN" )"
[ "$got" = "$(cd "$(dirname "$LIB")/../.." && pwd)/.build/spdk-host-nx-p3a/src/spdk/build/bin" ] || { echo "FAIL nx-p3a: $got"; fail=1; }
got="$( clean_env; . "$LIB"; rc_export_inv_env "SPDK_CHASE_KB=2048;SPDK_CHASE_PER_IO=4" 0 && env | grep -E '^SPDK_CHASE_' | LC_ALL=C sort | tr '\n' ' ' )"
[ "$got" = "SPDK_CHASE_KB=2048 SPDK_CHASE_PER_IO=4 " ] || { echo "FAIL rc_export_inv_env chase: got '$got'"; fail=1; }
got="$( clean_env; . "$LIB"; rc_export_inv_env "IAU_ENG_DESC_FLUSH=1;IAU_ENG_REC_FLUSH=1" 6 && env | grep -E '^IAU_ENG_' | LC_ALL=C sort | tr '\n' ' ' )"
[ "$got" = "IAU_ENG_DESC_FLUSH=1 IAU_ENG_REC_FLUSH=1 " ] || { echo "FAIL rc_export_inv_env flush: got '$got'"; fail=1; }
[ "$fail" -eq 0 ] && echo "PASS lib mode env" || exit 1
