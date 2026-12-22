#!/usr/bin/env bash
# The exhaustive small-build checker (plan Task 23): build.sh --out DIR -> DIR/exh. The small build of sim/build.sh (its parameter
# list is read from there, one source) with every bound SVA, Verilated --savable: the tile state is saved to and restored from memory
# (exh.cpp). savable.h adds the serializers Verilator lacks for the SVA's queues and structs. OPT_FAST=-O2 through -MAKEFLAGS, not
# -CFLAGS: an -O2 in CFLAGS lands after the PCH's -Os on the user files and gcc rejects the precompiled header (savable.h makes the
# user files use it).
set -euo pipefail
cd "$(dirname "$0")/../../.."
source rtl/iau/scripts/guard.sh
ASAP7_DIR=${ASAP7_DIR:-.build/asap7}
out=""
while [ $# -gt 0 ]; do
    case $1 in
        --out) [ $# -ge 2 ] || { echo "usage: $0 --out DIR" >&2; exit 2; }; out=$2; shift 2 ;;
        *) echo "usage: $0 --out DIR" >&2; exit 2 ;;
    esac
done
[ -n "$out" ] || { echo "usage: $0 --out DIR" >&2; exit 2; }
bparams=$(sed -n 's/^ *small) bparams="\([^"]*\)".*/\1/p' rtl/iau/sim/build.sh)
[ -n "$bparams" ] || { echo "BUILD FAIL: no small parameter list in rtl/iau/sim/build.sh" >&2; exit 1; }
ROOT=$PWD
SIM=$ROOT/rtl/iau/sim
mkdir -p "$out"
out=$(cd "$out" && pwd)
gparams=""
for kv in $bparams; do gparams="$gparams -G$kv"; done
files=$(grep -vE '^\s*(//.*)?$' rtl/iau/filelist.f | tr '\n' ' ')
svafiles=$(grep -vE '^\s*(//.*)?$' rtl/iau/sva/filelist_sva.f | tr '\n' ' ')
MODELS="$SIM/env.cpp $SIM/coremem.cpp $SIM/ssd.cpp $SIM/core.cpp $SIM/sb.cpp $SIM/sb_cmd.cpp $SIM/sb_slot.cpp $SIM/sb_ctl.cpp"
if ! verilator --cc --exe --build -j 8 -O2 --assert --savable --compiler-include "$ROOT/rtl/iau/exh/savable.h" \
        -Irtl/iau/src -y "$ASAP7_DIR/sram/v" --top-module iau2_tile $gparams \
        -Mdir "$out/obj" -o exh -MAKEFLAGS OPT_FAST=-O2 \
        -CFLAGS "-std=c++20 -I$ROOT/rtl/iau/layout -I$ROOT/spdk/include -I$SIM -DTB_BUILD_SMALL" \
        "$SIM/tile_tb.vlt" rtl/iau/exh/exh.vlt $files $svafiles "$ROOT/rtl/iau/exh/exh.cpp" $MODELS >"$out/build.log" 2>&1; then
    grep -E '^%(Error|Warning)|error:' "$out/build.log" | head -20
    echo "BUILD FAIL ($out/build.log)" >&2
    exit 1
fi
cp "$out/obj/exh" "$out/exh"
echo "BUILD PASS small $out/exh"
