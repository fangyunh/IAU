#!/usr/bin/env bash
# Hermetic (IAU-next P4.10b): rc_export_inv_env and the target ctx-spill knob IAU_TILE_CTX_SPILL (A19). 1 is exported only
# for harness mode 6 (target mode 5 with tile queues); 0 and empty on any mode; anything else is refused (rc 2).
set -u
T="${TMPDIR:-/tmp}/lcs.$$"; mkdir -p "$T"; trap 'rm -rf "$T"' EXIT
export RC_RUNTIME="$T/run" RC_RESULTS="$T/results"
LIB="$(cd "$(dirname "$0")/../../scripts/realcore" && pwd)/lib.sh"
fail=0
try() {   # spec mode -> "<rc> <exported value or ->"
  ( unset IAU_TILE_CTX_SPILL; . "$LIB"; rc_export_inv_env "$1" "$2" 2>/dev/null; rc=$?; echo "$rc ${IAU_TILE_CTX_SPILL-unset}" )
}
chk() { local got; got="$(try "$1" "$2")"; [ "$got" = "$3" ] || { echo "FAIL spec '$1' mode $2: got '$got' want '$3'"; fail=1; }; }
chk "IAU_TILE_CTX_SPILL=1" 6 "0 1"
chk "IAU_TILE_CTX_SPILL=1;IAU_ENG_FAULT_ERR_EVERY=9" 6 "0 1"
chk "IAU_TILE_CTX_SPILL=1" 5 "2 unset"
chk "IAU_TILE_CTX_SPILL=1" 4 "2 unset"
chk "IAU_TILE_CTX_SPILL=1" 0 "2 unset"
chk "IAU_TILE_CTX_SPILL=1" "" "2 unset"
chk "IAU_TILE_CTX_SPILL=0" 0 "0 0"
chk "IAU_TILE_CTX_SPILL=0" 6 "0 0"
chk "IAU_TILE_CTX_SPILL=" 5 "0 "
chk "IAU_TILE_CTX_SPILL=2" 6 "2 unset"
chk "IAU_TILE_CTX_SPILL=yes" 6 "2 unset"
chk "IAU_TILE_CTX_SPILL=01" 6 "2 unset"
[ "$fail" -eq 0 ] && echo "test_lib_ctx_spill_env OK" || { echo "test_lib_ctx_spill_env FAIL"; exit 1; }
