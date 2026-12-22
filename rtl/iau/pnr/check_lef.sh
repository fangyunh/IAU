#!/bin/bash
# read_lef check of the legal bank LEFs in the pinned image; log results/iau_rtl/pnr/lef_check/read_lef.log
set -eu
ROOT=$(cd "$(dirname "$0")/../../.." && pwd); source "$ROOT/rtl/iau/scripts/guard.sh"
LEF=$ROOT/.build/iau2_pnr/lef; OUT=$ROOT/results/iau_rtl/pnr/lef_check; mkdir -p "$OUT"
docker run --rm --name iau2pnr_lef_check --cpuset-cpus 8-15 -u "$(id -u):$(id -g)" -e HOME=/tmp -e LEF_DIR=$LEF \
  -v $ROOT:$ROOT:ro -v $OUT:$OUT openroad/orfs@sha256:e979db8b56ed03b9a3c1407e9e6d2aae6b63a670193778676ff004b7ab446301 \
  bash -c "source /OpenROAD-flow-scripts/env.sh; openroad -no_splash -exit $ROOT/rtl/iau/pnr/check_lef.tcl" 2>&1 | tee "$OUT/read_lef.log"
grep -q 'LEFCHECK libs=6 masters=217' "$OUT/read_lef.log" && ! grep -q ERROR "$OUT/read_lef.log"
