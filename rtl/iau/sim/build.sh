#!/usr/bin/env bash
# C++ tile testbench build (plan Task 17): build.sh --build must|small [--cov] [--inj] --out DIR
# --cov: Verilator line (with branch), toggle, user and expression coverage; cov/cov.vlt keeps the SRAM bank models out.
# --inj adds sim/iau2_inj.sv, the forced-violation injector of Task 19 (cases by +inj=<case>, sim/run_inj.sh).
# First builds and runs test_models (the model and scoreboard self-tests, no RTL): it must print MODELS PASS. Then Verilates
# iau2_tile with the build parameters of plan section 5, the SVA filelist and --assert, and links tile_tb with the models.
# The parameter strings below must equal the build lists of rtl/iau/run_lint.sh (single-source carry to Task 25, Gate 6).
# No -Wno-* flags are needed: both builds are warning-free at Verilator defaults (so no lint_off in tile_tb.vlt, no -Wno-fatal).
# randReset(0) (tile_tb.cpp) zeroes the 2-state initial values; run_unit's --x-assign/--x-initial unique is not used here
# because this tb checks function with a defined start; the 4-state/X view is Task 26.
set -euo pipefail
cd "$(dirname "$0")/../../.."
source rtl/iau/scripts/guard.sh
ASAP7_DIR=${ASAP7_DIR:-.build/asap7}
usage() { echo "usage: $0 --build must|small [--cov] [--inj] --out DIR" >&2; exit 2; }
build=""; out=""; cov=""; inj=""
while [ $# -gt 0 ]; do
    case $1 in
        --build) [ $# -ge 2 ] || usage; build=$2; shift 2 ;;
        --out) [ $# -ge 2 ] || usage; out=$2; shift 2 ;;
        --cov) cov="--coverage-line --coverage-toggle --coverage-user --coverage-expr rtl/iau/cov/cov.vlt"; shift ;;
        --inj) inj=rtl/iau/sim/iau2_inj.sv; shift ;;
        *) usage ;;
    esac
done
[ -n "$out" ] || usage
case $build in
    must) bparams="SLOTS=16384 NQ=64 QPD=2 CORES=16 POS=512 GUAR=256 DESC_LINES=256 REC_LINES=4096 FETCH_TILE=16 FETCH_CORE=4 PT_N=16" ;;
    small) bparams="SLOTS=4 NQ=2 QPD=2 CORES=2 POS=4 GUAR=1 DESC_LINES=2 REC_LINES=8 FETCH_TILE=2 FETCH_CORE=1 PT_N=1" ;;
    *) usage ;;
esac
ROOT=$PWD
SIM=$ROOT/rtl/iau/sim
mkdir -p "$out"
out=$(cd "$out" && pwd)
INC="-I$ROOT/rtl/iau/layout -I$ROOT/spdk/include -I$SIM"
MODELS="$SIM/coremem.cpp $SIM/ssd.cpp $SIM/core.cpp $SIM/sb.cpp $SIM/sb_cmd.cpp $SIM/sb_slot.cpp $SIM/sb_ctl.cpp"

# 1. model self-tests first
g++ -std=c++17 -O2 -Wall -Wextra -Werror $INC "$SIM"/test_models*.cpp $MODELS -o "$out/test_models"
"$out/test_models" | tee "$out/test_models.log" | tail -1
grep -q '^MODELS PASS' "$out/test_models.log" || { echo "BUILD FAIL: models self-test" >&2; exit 1; }

# 2. the Verilated tile with the C++ testbench
gparams=""
for kv in $bparams; do gparams="$gparams -G$kv"; done
files=$(grep -vE '^\s*(//.*)?$' rtl/iau/filelist.f | tr '\n' ' ')
svafiles=$(grep -vE '^\s*(//.*)?$' rtl/iau/sva/filelist_sva.f | tr '\n' ' ')
BDEF=$([ "$build" = small ] && echo -DTB_BUILD_SMALL || echo -DTB_BUILD_MUST)
if ! verilator --cc --exe --build -j 8 -O2 --assert $cov \
        -Irtl/iau/src -y "$ASAP7_DIR/sram/v" --top-module iau2_tile $gparams \
        -Mdir "$out/obj" -o tile_tb \
        -CFLAGS "-std=c++17 -O2 $INC $BDEF" \
        "$SIM/tile_tb.vlt" $files $svafiles $inj \
        "$SIM/tile_tb.cpp" "$SIM/env.cpp" "$SIM"/scen*.cpp "$SIM/rand.cpp" "$SIM/perf.cpp" "$SIM/replay.cpp" $MODELS >"$out/build.log" 2>&1; then
    grep -E '^%(Error|Warning)|error:' "$out/build.log" | head -20
    echo "BUILD FAIL ($out/build.log)" >&2
    exit 1
fi
cp "$out/obj/tile_tb" "$out/tile_tb"
echo "BUILD PASS $build $out/tile_tb"
