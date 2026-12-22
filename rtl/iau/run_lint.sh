#!/usr/bin/env bash
# Lint (plan section 8): run_lint.sh <module>|all [--build must|goal|small] [--params "K=V ..."]
# Per module of rtl/iau/src, with the module as top:
#  - Verilator --lint-only -Wall with lint/waivers.vlt: no warning may remain; warnings_waived = the warnings of
#    the same run without the waiver file;
#  - Yosys read_verilog -defer, hierarchy -check, proc, check -assert (bank models read as blackboxes; -defer
#    elaborates only the module's tree with the build parameters, not every module at its defaults, T16);
#  - Icarus -g2005 elaboration;
#  - the section 6 convention greps (see conv below).
# --build sets the build parameters the module declares and fails on a primary parameter no list names; --params sets any parameter (both go to all three tools).
# Prints "LINT PASS <module> warnings_waived=<n>" per module.
set -euo pipefail
cd "$(dirname "$0")/../.."
source rtl/iau/scripts/guard.sh
ASAP7_DIR=${ASAP7_DIR:-.build/asap7}
SRC=rtl/iau/src
LOG=.build/iau_rtl/lint

usage() { echo "usage: $0 <module>|all [--build must|goal|small] [--params \"K=V ...\"]" >&2; exit 2; }
[ $# -ge 1 ] || usage
target=$1; shift
build=""; params=""
while [ $# -gt 0 ]; do
    case $1 in
        --build) [ $# -ge 2 ] || usage; build=$2; shift 2 ;;
        --params) [ $# -ge 2 ] || usage; params=$2; shift 2 ;;
        *) usage ;;
    esac
done
case $build in   # plan section 5
    "") bparams="" ;;
    must) bparams="SLOTS=16384 NQ=64 QPD=2 NDRIVE=32 CORES=16 POS=512 GUAR=256 DESC_LINES=256 REC_LINES=4096 FETCH_TILE=16 FETCH_CORE=4 PT_N=16" ;;
    goal) bparams="SLOTS=32768 NQ=128 QPD=2 NDRIVE=64 CORES=32 POS=512 GUAR=256 DESC_LINES=256 REC_LINES=4096 FETCH_TILE=16 FETCH_CORE=4 PT_N=16" ;;
    small) bparams="SLOTS=4 NQ=2 QPD=2 NDRIVE=1 CORES=2 POS=4 GUAR=1 DESC_LINES=2 REC_LINES=8 FETCH_TILE=2 FETCH_CORE=1 PT_N=1" ;;
    *) usage ;;
esac
bnames=$(for kv in $bparams; do echo -n "${kv%%=*} "; done)
derived="CW DW SW PW QW PTW"        # widths derived from the build parameters, set in the module's own defaults
generic="AW WIDTH DEPTH NR BANK_D BANK_W"   # leaf-block shape parameters, set by the instantiating module
files=$(grep -vE '^\s*(//.*)?$' rtl/iau/filelist.f | tr '\n' ' ')
banks=$(ls "$ASAP7_DIR"/sram/v/srambank_*.v | tr '\n' ' ')
mkdir -p "$LOG"

fail() { echo "LINT FAIL $1: $2"; exit 1; }

# sized hex literals, normalized: lower case, no underscores, no leading zeros
hexlits() { grep -oiE "[0-9]+'h[0-9a-f_]+" | tr A-F a-f | sed -E "s/_//g; s/'h0+([0-9a-f])/'h\1/" | sort -u || true; }

# Section 6 conventions, on the module file. The literal check: no sized hex literal of value >= 0x10 that
# iau2_defs.vh defines (op codes, statuses, register offsets, window bases) may be written out in a module.
conv() {
    local m=$1 f=$SRC/$1.v code lits hit
    code=$(sed 's://.*$::' "$f")
    [ "$(grep -vE '^\s*(//.*)?$' "$f" | head -1)" = '`default_nettype none' ] || fail "$m" "first line is not \`default_nettype none"
    [ "$(grep -vE '^\s*(//.*)?$' "$f" | tail -1)" = '`default_nettype wire' ] || fail "$m" "last line is not \`default_nettype wire"
    [ "$(grep -cE '^\s*module\b' <<<"$code")" = 1 ] && grep -qE "^\s*module\s+$m\b" <<<"$code" \
        || fail "$m" "not exactly one module named $m"
    [ "$(wc -l <"$f")" -le 800 ] || fail "$m" "more than 800 lines"
    if grep -nE '\binitial\b|\$display|\$fatal|\bassert\b' <<<"$code" || grep -niE 'translate_(on|off)' "$f"; then
        fail "$m" "simulation-only construct in src"
    fi
    hit=$(grep -l 'srambank_' $SRC/*.v $SRC/*.vh | grep -vE '/(iau2_sram_sp\.v|iau2_sram_banks\.vh)$' || true)
    [ -z "$hit" ] || fail "$m" "srambank_ outside iau2_sram_sp.v / iau2_sram_banks.vh: $hit"
    # every SRAM instance is a row of the tile SVA's memory table (a_mem_phase, design.md 5.1), and no row is stale
    nsp=$(cat $SRC/*.v | grep -cE '^\s*iau2_sram_sp\b' || true)
    nrow=$(grep -cE '^\s*`m\(' rtl/iau/sva/iau2_tile_sva.sv || true)
    [ "$nsp" = "$nrow" ] || fail "$m" "$nsp iau2_sram_sp instances in $SRC, $nrow rows in the iau2_tile_sva.sv memory table"
    lits=$(hexlits <$SRC/iau2_defs.vh | grep -E "'h[0-9a-f]{2,}$" || true)
    hit=$(hexlits <<<"$code" | grep -xF -f <(echo "$lits") || true)
    [ -z "$hit" ] || fail "$m" "layout constant written as a literal: $hit (use iau2_defs.vh)"
}

lint_one() {
    local m=$1 f=$SRC/$1.v kv k v waived
    local -a vg=() yg=() ig=()
    [ -f "$f" ] || fail "$m" "no $f"
    # a primary parameter that no build list sets and no list below excuses would lint at its default (the NDRIVE bug)
    if [ -n "$build" ]; then
        for k in $(sed -nE 's/^\s*parameter\s+(integer\s+)?(\[[^]]*\]\s*)?([A-Za-z_0-9]+).*/\3/p' "$f"); do
            case " $bnames $derived $generic " in *" $k "*) ;; *) fail "$m" "parameter $k is in no build list (add it to the plan section 5 lists or to derived/generic in run_lint.sh)" ;; esac
        done
    fi
    for kv in $bparams; do
        k=${kv%%=*}
        grep -qE "parameter[^;]*\b$k\b" "$f" && params="$params $kv"
    done
    for kv in $params; do
        k=${kv%%=*}; v=${kv#*=}
        vg+=("-G$k=$v"); yg+=(-chparam "$k" "$v"); ig+=("-P$m.$k=$v")
    done
    if ! verilator --lint-only -Wall -I$SRC -y "$ASAP7_DIR/sram/v" --top-module "$m" "${vg[@]}" \
            rtl/iau/lint/waivers.vlt $files >"$LOG/$m.vl.log" 2>&1; then
        grep -E '^%' "$LOG/$m.vl.log" | head -20
        fail "$m" "verilator ($LOG/$m.vl.log)"
    fi
    waived=$(verilator --lint-only -Wall -Wno-fatal -I$SRC -y "$ASAP7_DIR/sram/v" --top-module "$m" "${vg[@]}" \
            $files 2>&1 | grep -c '^%Warning' || true)
    if ! yosys -q -l "$LOG/$m.ys.log" -p "read_verilog -defer -I$SRC $files; read_verilog -lib $banks;
            hierarchy -check -top $m ${yg[*]}; proc; check -assert" >/dev/null 2>&1; then
        grep -iE 'error|warning' "$LOG/$m.ys.log" | head -20
        fail "$m" "yosys ($LOG/$m.ys.log)"
    fi
    if ! iverilog -g2005 -o /dev/null -I$SRC -y "$ASAP7_DIR/sram/v" -s "$m" "${ig[@]}" $files \
            >"$LOG/$m.iv.log" 2>&1 || [ -s "$LOG/$m.iv.log" ]; then
        head -20 "$LOG/$m.iv.log"
        fail "$m" "iverilog ($LOG/$m.iv.log)"
    fi
    conv "$m"
    echo "LINT PASS $m warnings_waived=$waived"
}

if [ "$target" = all ]; then
    base=$params
    for f in $SRC/*.v; do params=$base; lint_one "$(basename "$f" .v)"; done
else
    lint_one "$target"
fi
