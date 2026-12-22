#!/usr/bin/env bash
# Hermetic (T1 Task 7): IAU_CQ_DMA_WQS is written with '+' in an arm (the points CSV allows no commas) and exported with ','.
set -u
T="${TMPDIR:-/tmp}/lcw.$$"; mkdir -p "$T"; trap 'rm -rf "$T"' EXIT
export RC_RUNTIME="$T/run" RC_RESULTS="$T/results"
LIB="$(cd "$(dirname "$0")/../../scripts/realcore" && pwd)/lib.sh"
got="$( unset IAU_CQ_DMA_WQS; . "$LIB"; rc_export_inv_env "IAU_CQ_DMA=dsa;IAU_CQ_DMA_WQS=/dev/dsa/wq0.0+/dev/dsa/wq2.0;IAU_CQ_DMA_ADDR=svm" 0; echo "$? $IAU_CQ_DMA_WQS $IAU_CQ_DMA_ADDR" )"
[ "$got" = "0 /dev/dsa/wq0.0,/dev/dsa/wq2.0 svm" ] || { echo "test_lib_cqdma_wqs FAIL: '$got'"; exit 1; }
echo "test_lib_cqdma_wqs OK"
