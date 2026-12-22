#!/usr/bin/env bash
# Unit testbenches (plan section 8): run_unit.sh <block>|all [--seeds A-B]   (default seeds 1-3)
# <block> names rtl/iau/tb/unit/tb_<block>.sv or tb_iau2_<block>.sv. Each tb is built once with Verilator against
# filelist.f and sva/filelist_sva.f, with X values randomized (--x-assign/--x-initial unique, +verilator+rand+reset+2),
# then run per seed; every seed must print "TB PASS <block> seed=<s> checks=<n>". The ASAP7 bank models come from
# $ASAP7_DIR/sram/v through -y (simulation only). The defs tb first runs check_layout, which writes its vectors.
set -euo pipefail
cd "$(dirname "$0")/../.."
source rtl/iau/scripts/guard.sh
ASAP7_DIR=${ASAP7_DIR:-.build/asap7}
TB=rtl/iau/tb/unit

usage() { echo "usage: $0 <block>|all [--seeds A-B]" >&2; exit 2; }
[ $# -ge 1 ] || usage
blk=$1; shift
seeds=1-3
while [ $# -gt 0 ]; do
    case $1 in
        --seeds) [ $# -ge 2 ] || usage; seeds=$2; shift 2 ;;
        *) usage ;;
    esac
done

if [ "$blk" = all ]; then
    tbs=$(ls $TB/tb_*.sv)
elif [ -f "$TB/tb_$blk.sv" ]; then
    tbs=$TB/tb_$blk.sv
elif [ -f "$TB/tb_iau2_$blk.sv" ]; then
    tbs=$TB/tb_iau2_$blk.sv
else
    echo "no tb for block $blk" >&2; exit 2
fi

for tb in $tbs; do
    top=$(basename "$tb" .sv)
    if [ "$top" = tb_iau2_defs ]; then
        mkdir -p .build/iau_rtl results/iau_rtl/layout
        gcc -std=gnu11 -Wall -Wextra -Werror -Ispdk/include -Irtl/iau/layout rtl/iau/layout/check_layout.c \
            -o .build/iau_rtl/check_layout
        .build/iau_rtl/check_layout results/iau_rtl/layout/win_vectors.hex
    fi
    # the PASS line names the module under test when src/ has it (iau2_fifo), else the short block name (defs)
    name=${top#tb_}
    [ -f "rtl/iau/src/$name.v" ] || name=${name#iau2_}
    mdir=.build/iau_rtl/unit/$top
    mkdir -p "$mdir"
    # -fno-life: Verilator's dead-store pass drops a time-0 store in an initial block when only a loop with timing
    # controls lies before the next store to that variable (x = 0; repeat (N) @(posedge clk); x = 1;), so the
    # variable keeps its random x-initial value (an unreset DUT under the usual reset idiom).
    if ! verilator --binary --timing --assert --x-assign unique --x-initial unique -fno-life --timescale 1ns/1ps -j 8 \
            -Irtl/iau/src -I$TB -y "$ASAP7_DIR/sram/v" -f rtl/iau/filelist.f -f rtl/iau/sva/filelist_sva.f \
            "$tb" --top-module "$top" -Mdir "$mdir" -o "$top" >"$mdir/build.log" 2>&1; then
        grep -E '^%(Error|Warning)' "$mdir/build.log" | head -20
        echo "TB FAIL $top build ($mdir/build.log)"
        exit 1
    fi
    for s in $(seq "${seeds%-*}" "${seeds#*-}"); do
        rc=0
        "$mdir/$top" +seed="$s" +verilator+seed+"$s" +verilator+rand+reset+2 >"$mdir/run_s$s.log" 2>&1 || rc=$?
        if [ "$rc" != 0 ] || ! grep -E "^TB PASS $name seed=$s checks=[0-9]+$" "$mdir/run_s$s.log"; then
            tail -5 "$mdir/run_s$s.log"
            echo "TB FAIL $name seed=$s exit=$rc ($mdir/run_s$s.log)"
            exit 1
        fi
    done
done
