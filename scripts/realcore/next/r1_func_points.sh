#!/usr/bin/env bash
# Points of campaign r1_func_1 (Task 16a): cells/r1_func_cells.csv x arms/r1_func_arms.csv by group, stdout = one points CSV.
# Usage: r1_func_points.sh [prefix=r1f] | then: scripts/realcore/campaign.sh points.csv r1_func_1
set -euo pipefail
D=$(cd "$(dirname "$0")" && pwd); G=$D/../inv/gen_inv_points.py; P=${1:-r1f}
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
C=$D/cells/r1_func_cells.csv; A=$D/arms/r1_func_arms.csv
cells() { { head -1 "$C"; grep -E "^($1)," "$C"; } > "$T/c.csv"; }
arms() { { head -1 "$A"; grep -E "^($1)," "$A"; } > "$T/a.csv"; }
gen() { python3 "$G" --arms "$T/a.csv" --cells "$T/c.csv" --prefix "$P$1" "${@:2}"; }
{
  arms 'S0n|IAU2'; cells 'f1_.*|f2_.*|f3_.*|f5_.*|f6_.*'; gen m --repeats 1 --time 12
  arms 'S0n|IAU2|IAU2s256|IAU2s64'; cells 'f10_q128'; gen s --repeats 1 --time 20
  arms 'S0n|IAU2'; cells 'f12_q128'; gen k --repeats 3 --time 120
} | awk -F, -v OFS=, 'NR==1 || !/^point_id,/ { if (NR > 1) $1 = sprintf("p%05d", NR - 2); print }'   # one numbering: the groups' own ids collide
