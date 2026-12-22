#!/bin/bash
# Floorplan checks (plan 2026-12-02 Task 5): fpcheck.sh --tag pnr_<t> runs fpcheck.tcl on the tag's
# 2_4_floorplan_pdn.odb in the pinned image (read-only: nothing is written to the odb). ORFS runs neither check_placement
# nor check_power_grid at floorplan and places the IO pins only in 3_2, so this is where those floorplan checks come from.
# Output: results/iau_rtl/pnr/<tag>/fpcheck.log (FPCHECK lines), fpcheck_<report> files; exit 0 only on FPCHECK verdict=pass.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd); source "$ROOT/rtl/iau/scripts/guard.sh"
IMG=openroad/orfs@sha256:e979db8b56ed03b9a3c1407e9e6d2aae6b63a670193778676ff004b7ab446301
[ "${1:-}" = --tag ] && [[ ${2:-} =~ ^pnr_[A-Za-z0-9._-]+$ ]] || { echo "usage: fpcheck.sh --tag pnr_T" >&2; exit 64; }
tag=$2; W=$ROOT/.build/iau2_pnr/$tag; R=$ROOT/results/iau_rtl/pnr/$tag
top=$(awk '$1 == "top" {print $2}' "$R/rtl_sha.txt" 2>/dev/null || true); ODB=$W/results/asap7/$top/base/2_4_floorplan_pdn.odb
[ -n "$top" ] && [ -f "$ODB" ] || { echo "fpcheck.sh: no 2_4_floorplan_pdn.odb for $tag (run_pnr.sh --to floorplan first)" >&2; exit 64; }
rm -rf "$W/fpcheck"; mkdir -p "$W/fpcheck"
rm -f "$R/fpcheck.log" "$R"/fpcheck_pg_*.rpt "$R/fpcheck_placement.rpt"  # earlier fpcheck_r* evidence stays
echo "FPCHECK_RUN tag=$tag head=$(git -C "$ROOT" rev-parse --short HEAD) flow_dirty=$(git -C "$ROOT" status --porcelain -- rtl/iau/pnr | wc -l) odb=$ODB" > "$R/fpcheck.log"
docker run --rm --name "iau2pnr_${tag}_fpcheck" --cpuset-cpus 8-15 -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$ROOT:$ROOT:ro" -v "$W:$W" -e "ODB=$ODB" -e "IO=$W/io.tcl" -e "OUT=$W/fpcheck" "$IMG" \
  bash -c "source /OpenROAD-flow-scripts/env.sh >/dev/null 2>&1; openroad -no_splash -exit $ROOT/rtl/iau/pnr/fpcheck.tcl" \
  >> "$R/fpcheck.log" 2>&1 || true
for f in "$W"/fpcheck/*; do if [ -f "$f" ]; then cp "$f" "$R/fpcheck_$(basename "$f")"; fi; done
# summary lines only; per-object failure lines stay in the log
grep '^FPCHECK' "$R/fpcheck.log" | grep -vE '^FPCHECK (pin_outside|macro_overlap|macro_outside|macro_status|pin_no_constraint) '
grep -q '^FPCHECK verdict=pass$' "$R/fpcheck.log"
