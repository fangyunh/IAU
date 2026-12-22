#!/usr/bin/env bash
# test_pcie_hot_layout.sh: compile-only layout guard for spdk/lib/nvme/nvme_pcie_common.c (IAU-next
# P3.10 review I-2).  Compiles the file at BASE (default eb544174 = P3_BASE, the source of snapshot
# nx-p2) and in the worktree with the lean host build's flags (scripts/realcore/next/md_poll_asm.sh
# --revs) and fails unless
#   - every per-IO function below (and its .cold part) prints addr=X/X diff=0: same normalized
#     instructions at the same section offset as nx-p2;
#   - nvme_pcie_qpair_construct stays at nx-p2's offset with a size in (0x1cf0, 0x1d30]: inside that
#     window the 16 B-aligned construct/admin functions after it move by 0..0x30 and the 64 B-aligned
#     nvme_pcie_qpair_submit_tracker (0x3400, the first per-IO function after construct) stays put;
#     the slack left in both directions is printed;
#   - .text.nvme_pcie_construct_ool (the construct-time hooks), rounded to 16 B, is a multiple of
#     64 B, so the objects linked after this one keep their 64 B alignment;
#   - .text, .text.hot, .text.unlikely, .data and .bss keep nx-p2's sizes.
# IAU-next P4.5 (P4.4 review I1 and its re-review: nvmf_tgt links libspdk_nvme BEFORE the reactor, thread and bdev
# code, so a host object that changes size re-phases the target's poll loops too), over EVERY lib/nvme object of
# the lean build (compiled at BASE and in the worktree with the lean flags and the build image's include search
# path: no /usr/local/include):
#   - lib/nvme/Makefile's C_SRCS (+ the C_SRCS-y the lean config enables) are exactly HOBJS, in that order;
#   - every existing object keeps its .text footprint modulo 64 (the size rounded up to the section alignment,
#     16; raw sizes if an alignment is not 2**4), and every other main-group .text.<name> section likewise; an
#     object new to C_SRCS (nvme_iau.o, nvme_iau_s2.o) is size 0 at BASE, so its footprint must be 0 mod 64 at
#     alignment 16 (nvme_text_pad.h); "new" means not in BASE's C_SRCS (+ the C_SRCS-y the lean config enables,
#     P4.7, P4.4 re-review R4; at_base below), so a source that exists at BASE but is not built there is new, and
#     only BASE's C_SRCS objects are compiled at BASE (their special groups alone make BASE's sums); P4.10c: a new
#     object listed in PINNED64 (nvme_iau.o, whose tile hot functions are pinned at 64 B starts) may have a 64 B-aligned
#     .text instead: the linker then fills from its link phase (computed from the objects after nvme_pcie_common.o,
#     whose .text is 64 B aligned, and equal to the declared phase) to the next 64 B boundary, and that fill plus its
#     .text must be a multiple of 64;
#   - the special groups the default linker script places before every object's .text (.text.unlikely*,
#     .text.exit*, .text.startup*, .text.hot*) keep their summed footprint (each section rounded up to its
#     alignment) modulo 64 across the host objects;
#   - the reference lean tree (PCIE_LAYOUT_LEAN, default .build/spdk-host-lean/src/spdk) is not configured with
#     CONFIG_LTO=y or built with -ffunction-sections / -flto (fingerprint extra_cflags; no .gnu.lto_* section and no
#     .text.<function> section in its lib/nvme and lib/nvmf objects; the named sections the tree defines itself,
#     .text.nvme_pcie_construct_ool, .text.nvme_iau_hook (P4.9, nvme_ns_cmd.o) and .text.vfio_user_*, are allowed):
#     the pads need one .text per object.
#   The object rules are the proxy; scripts/realcore/next/nm_phase.sh on the linked perf / nvmf_tgt is the final word.
# Usage: bash tests/realcore/test_pcie_hot_layout.sh [BASE]   (outside campaigns: exit 75 while one runs)
# Output: one PCIE_LAYOUT line per check, then "test_pcie_hot_layout OK" (exit 0) or "... FAIL" (exit 1).
# Test hooks (the P4.5 object rules only): PCIE_LAYOUT_SRC=<dir> overlays its *.[ch] and Makefile on a copy of the
# worktree's spdk/lib/nvme; PCIE_LAYOUT_LEAN=<tree> names the reference lean tree; PCIE_LAYOUT_BASE_SRC=<dir>
# overlays its *.[ch] (and Makefile, if any) on BASE's spdk/lib/nvme (R4 self-test,
# tests/realcore/test_layout_guard_new_objs.sh); PCIE_LAYOUT_OUT=<dir> is the work directory (default
# .build/tmp/pcie_hot_layout; removed and re-created).
set -u
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
BASE="${1:-eb5441742c706860d06cb28d25b0f19e4009c4a5}"
OUT="${PCIE_LAYOUT_OUT:-$ROOT/.build/tmp/pcie_hot_layout}"
pgrep -f 'scripts/realcore/[c]ampaign\.sh' >/dev/null && { echo "WAIT: a campaign is running" >&2; exit 75; }
SYMS=(nvme_pcie_md_poll nvme_pcie_md_submit nvme_pcie_qpair_process_completions_stock
      nvme_pcie_qpair_submit_request_stock nvme_pcie_qpair_process_completions nvme_pcie_qpair_submit_request
      nvme_pcie_qpair_submit_tracker nvme_pcie_qpair_complete_tracker)
WIN_LO=$((0x1cf0)); WIN_HI=$((0x1d30))	# construct size window (WIN_LO, WIN_HI]
fail=0
bad() { echo "PCIE_LAYOUT FAIL $*"; fail=1; }
args=(); for s in "${SYMS[@]}"; do args+=(--sym "$s"); done
rm -rf "$OUT"
if ! out=$(taskset -c 8-15 bash "$ROOT/scripts/realcore/next/md_poll_asm.sh" --revs "$BASE" WORKTREE --out "$OUT" \
           "${args[@]}" 2>&1); then
  echo "$out"; bad "md_poll_asm.sh failed"; echo "test_pcie_hot_layout FAIL"; exit 1
fi
echo "$out"
for s in "${SYMS[@]}"; do
  echo "$out" | grep -q "^MD_POLL_ASM sym=$s " || bad "no MD_POLL_ASM line for $s"
done
while IFS= read -r l; do
  case "$l" in MD_POLL_ASM*) ;; *) continue ;; esac
  echo "$l" | grep -qE ' addr=(0x[0-9a-f]+)/\1 diff=0$' || bad "per-IO layout changed: $l"
done <<< "$out"
OA="$OUT/before/nvme_pcie_common.o"; OB="$OUT/after/nvme_pcie_common.o"
sym() {  # $1 = object, $2 = symbol -> "<offset> <size>" in decimal (empty if missing)
  objdump -t "$1" | awk -v s="$2" '$NF == s && / F / { printf "%d %d\n", strtonum("0x" $1), strtonum("0x" $(NF-1)); exit }'
}
read -r ca cs <<< "$(sym "$OA" nvme_pcie_qpair_construct)"
read -r cb cz <<< "$(sym "$OB" nvme_pcie_qpair_construct)"
if [ -z "${cz:-}" ] || [ -z "${ca:-}" ]; then
  bad "nvme_pcie_qpair_construct missing"
else
  printf 'PCIE_LAYOUT construct addr=0x%x/0x%x size=0x%x/0x%x window=(0x%x,0x%x] grow_slack=%d shrink_slack=%d\n' \
    "$ca" "$cb" "$cs" "$cz" "$WIN_LO" "$WIN_HI" $((WIN_HI - cz)) $((cz - WIN_LO - 1))
  [ "$ca" -eq "$cb" ] || bad "construct moved: 0x$(printf %x "$ca") -> 0x$(printf %x "$cb")"
  { [ "$cz" -gt "$WIN_LO" ] && [ "$cz" -le "$WIN_HI" ]; } || bad "construct size 0x$(printf %x "$cz") outside the window"
fi
secsize() {  # $1 = object, $2 = section -> size in decimal (empty if missing)
  objdump -h "$1" | awk -v s="$2" '$2 == s { printf "%d\n", strtonum("0x" $3); exit }'
}
ool=$(secsize "$OB" .text.nvme_pcie_construct_ool)
if [ -z "$ool" ]; then
  echo "PCIE_LAYOUT construct_ool none"
else
  r16=$(( (ool + 15) / 16 * 16 ))
  printf 'PCIE_LAYOUT construct_ool size=0x%x rounded16=0x%x mod64=%d\n' "$ool" "$r16" $((r16 % 64))
  [ $((r16 % 64)) -eq 0 ] || bad ".text.nvme_pcie_construct_ool rounded to 16 B (0x$(printf %x "$r16")) is not a multiple of 64"
fi
for sec in .text .text.hot .text.unlikely .data .bss; do
  a=$(secsize "$OA" "$sec"); b=$(secsize "$OB" "$sec")
  printf 'PCIE_LAYOUT section %s size=0x%x/0x%x\n' "$sec" "${a:-0}" "${b:-0}"
  [ "${a:-0}" = "${b:-0}" ] || bad "section $sec size changed"
done

# ---- IAU-next P4.5: every host object ----
HOBJS=(nvme_ctrlr_cmd nvme_ctrlr nvme_fabric nvme_ns_cmd nvme_ns nvme_pcie_common nvme_pcie nvme_qpair nvme
  nvme_quirks nvme_transport nvme_discovery nvme_ctrlr_ocssd_cmd nvme_ns_ocssd_cmd nvme_tcp nvme_opal nvme_io_msg
  nvme_poll_group nvme_zns nvme_stubs nvme_auth nvme_util nvme_iau nvme_iau_s2 nvme_iau2 nvme_vfio_user)
LEAN="${PCIE_LAYOUT_LEAN:-$ROOT/.build/spdk-host-lean/src/spdk}"
secalign() {  # $1 = object, $2 = section -> alignment in bytes (empty if missing)
  objdump -h "$1" | awk -v s="$2" '$2 == s { a = $7; sub(/^2\*\*/, "", a); printf "%d\n", 2 ^ a; exit }'
}
# (d) the lean configuration keeps one .text per object
lcfg="$LEAN/mk/config.mk"
if [ ! -f "$lcfg" ]; then
  bad "no lean tree config $lcfg"
else
  if grep -qE '^CONFIG_LTO\??=y' "$lcfg"; then bad "the lean tree is configured with CONFIG_LTO=y (the 64 B pads need one .text per object)"; fi
  fp="$(dirname "$(dirname "$LEAN")")/fingerprint.txt"
  if [ -f "$fp" ] && grep -E '^extra_cflags=' "$fp" | grep -qE -- '-ffunction-sections|-flto([^=]|$)|-flto='; then
    bad "the lean tree was built with -ffunction-sections or -flto ($(grep -E '^extra_cflags=' "$fp"))"
  fi
  nobj=0; badsec=""
  for o in "$LEAN"/lib/nvme/*.o "$LEAN"/lib/nvmf/*.o; do
    [ -f "$o" ] || continue
    nobj=$((nobj + 1))
    while read -r sname; do
      case "$sname" in
        .text.unlikely|.text.hot|.text.startup|.text.exit|.text.nvme_pcie_construct_ool|.text.nvme_iau_hook) ;;
        .text.vfio_user_*) ;;
        .gnu.lto_*|.text.*) badsec="$badsec $(basename "$o"):$sname" ;;
      esac
    done < <(objdump -h "$o" | awk '$2 ~ /^\.text\./ || $2 ~ /^\.gnu\.lto_/ { print $2 }')
  done
  printf 'PCIE_LAYOUT lean_config tree=%s objects=%d lto=%s function_sections=%s\n' "$LEAN" "$nobj" \
    "$(grep -E '^CONFIG_LTO' "$lcfg" | head -1)" "${badsec:-none}"
  [ "$nobj" -gt 0 ] || bad "no lib/nvme or lib/nvmf objects in the lean tree $LEAN"
  [ -z "$badsec" ] || bad "lean objects have per-function or LTO sections (-ffunction-sections / -flto):$badsec"
fi
# (a) C_SRCS == HOBJS
mkc="${PCIE_LAYOUT_SRC:+$PCIE_LAYOUT_SRC/Makefile}"; [ -n "$mkc" ] && [ -f "$mkc" ] || mkc="$ROOT/spdk/lib/nvme/Makefile"
yes_cfg() { grep -qE "^$1\\??=y" "$lcfg" 2>/dev/null; }
nvme_srcs() {  # $1 = lib/nvme Makefile -> C_SRCS + the C_SRCS-y of the lean config, object names, space-separated
  local srcs v
  srcs=$(awk '/^C_SRCS = / { c = 1 } c { print; if ($0 !~ /\\$/) exit }' "$1" | sed 's/^C_SRCS = //')
  for v in CONFIG_NVME_CUSE CONFIG_VFIO_USER CONFIG_RDMA; do
    if yes_cfg "$v"; then srcs="$srcs $(sed -n "s/^C_SRCS-\$($v) += //p" "$1")"; fi
  done
  echo "$srcs" | tr ' \t\\' '\n\n\n' | sed -n 's/\.c$//p' | tr '\n' ' '
}
mk_objs=$(nvme_srcs "$mkc")
echo "PCIE_LAYOUT c_srcs $mk_objs"
[ "$mk_objs" = "${HOBJS[*]} " ] || bad "lib/nvme/Makefile C_SRCS ($mk_objs) differ from HOBJS (${HOBJS[*]})"
# compile every host object at BASE and in the worktree (lean flags; the image's include search path)
HO="$OUT/hobj"
mkdir -p "$HO/before/o" "$HO/after/o" "$HO/cfg/spdk"
git -C "$ROOT" archive "$BASE" spdk/include spdk/lib/nvme | tar -x -C "$HO/before" || bad "cannot archive $BASE"
if [ -n "${PCIE_LAYOUT_BASE_SRC:-}" ]; then
  cp "$PCIE_LAYOUT_BASE_SRC"/*.[ch] "$HO/before/spdk/lib/nvme/" 2>/dev/null
  [ -f "$PCIE_LAYOUT_BASE_SRC/Makefile" ] && cp "$PCIE_LAYOUT_BASE_SRC/Makefile" "$HO/before/spdk/lib/nvme/"
fi
BASE_SRCS=" $(nvme_srcs "$HO/before/spdk/lib/nvme/Makefile")"
echo "PCIE_LAYOUT base_c_srcs$BASE_SRCS"
at_base() { case "$BASE_SRCS" in *" $1 "*) return 0 ;; esac; return 1; }	# R4: built at BASE = in BASE's C_SRCS
BOBJS=(); for f in "${HOBJS[@]}"; do at_base "$f" && BOBJS+=("$f"); done
SRC_AFTER="$ROOT"
if [ -n "${PCIE_LAYOUT_SRC:-}" ]; then
  mkdir -p "$HO/after/spdk/lib"
  cp -r "$ROOT/spdk/include" "$HO/after/spdk/include"
  cp -r "$ROOT/spdk/lib/nvme" "$HO/after/spdk/lib/nvme"
  cp "$PCIE_LAYOUT_SRC"/*.[ch] "$HO/after/spdk/lib/nvme/" 2>/dev/null
  [ -f "$PCIE_LAYOUT_SRC/Makefile" ] && cp "$PCIE_LAYOUT_SRC/Makefile" "$HO/after/spdk/lib/nvme/"
  SRC_AFTER="$HO/after"
fi
cp "$(ls "$ROOT/.build/spdk-host-lean/src/spdk/include/spdk/config.h" "$ROOT/spdk/include/spdk/config.h" 2>/dev/null | head -1)" \
  "$HO/cfg/spdk/config.h"
GI="$(gcc -print-file-name=include)"
hcc() {  # $1 = tree (has spdk/include, spdk/lib/nvme), $2 = object dir, $3 = name
  [ -f "$1/spdk/lib/nvme/$3.c" ] || return 0
  taskset -c 8-15 gcc -nostdinc -isystem "$GI" -isystem /usr/include/x86_64-linux-gnu -isystem /usr/include \
    -DSPDK_NVME_IO_CYCLE_OFF -g -fno-strict-aliasing -march=native -mno-avx512f -fno-lto -D_GNU_SOURCE -fPIC \
    -fstack-protector -fno-common -DNDEBUG -O2 -U_FORTIFY_SOURCE -D_FORTIFY_SOURCE=2 -pthread -std=gnu11 -w \
    -I"$HO/cfg" -I"$1/spdk/include" -I"$1/spdk/lib/nvme" -c "$1/spdk/lib/nvme/$3.c" -o "$2/$3.o"
}
export -f hcc; export HO GI
if ! { printf '%s\n' "${BOBJS[@]}" | xargs -P 8 -I{} bash -c 'hcc "$0" "$1" {}' "$HO/before" "$HO/before/o" &&
       printf '%s\n' "${HOBJS[@]}" | xargs -P 8 -I{} bash -c 'hcc "$0" "$1" {}' "$SRC_AFTER" "$HO/after/o"; }; then
  bad "host object compile failed"
fi
fpr() {  # $1 = object, $2 = section -> footprint (size rounded up to its alignment); empty if missing
  local z a
  z=$(secsize "$1" "$2"); a=$(secalign "$1" "$2")
  [ -n "$z" ] || return 0
  echo $(( (z + a - 1) / a * a ))
}
declare -A GB GA
for g in unlikely exit startup hot; do GB[$g]=0; GA[$g]=0; done
group() {  # $1 = section name -> its special group (unlikely, exit, startup, hot), or empty for the main group
  case "$1" in
    .text.unlikely*) echo unlikely ;; .text.exit*) echo exit ;; .text.startup*) echo startup ;; .text.hot*) echo hot ;;
  esac
}
tsecs() {  # $1 = object -> its .text and .text.* section names (none if the object is missing)
  [ -f "$1" ] && objdump -h "$1" | awk '$2 ~ /^\.text($|\.)/ { print $2 }'
}
# P4.10c: new objects whose .text is 64 B aligned (hot functions pinned with aligned(64)) and the phase at which they
# started 16 B aligned, which their NVME_TEXT_PHASE64 pads to (nvme_iau.c: 16; nx-p4a4's perf and nvmf_tgt start that
# object at 16 mod 64). P4.11: nvme_iau_s2.o too (the S2 ablation's hot functions; linked after nvme_iau.o, which ends
# at phase 16, so its computed link phase is 16 as well)
declare -A PINNED64=([nvme_iau]=16 [nvme_iau_s2]=16)
# ... and the functions each pins (NVME_IAU_HOT_ALIGN, NVME_IAU_S2_HOT_ALIGN): each must carry aligned(64) (its DWARF
# DW_AT_alignment) and start at a multiple of 64 in the object (so at phase 0 in the link); with PINNED_ASM (P4.11: the
# x86-64 fast-path dispatcher nvme_iau_fast_rw, top-level asm after .p2align 6, which has no DWARF) the start alone; the
# same lists as scripts/realcore/next/nm_phase.sh's --set perf --pin0 set
declare -A PINNED_FUNCS=([nvme_iau]="nvme_iau_qpair_submit_request nvme_iau_qpair_submit_request48 submit_other submit_full
  tile_fast_rw nvme_iau_qpair_process_completions nvme_iau_pg_process_completions shared_poll slow_record
  nvme_iau_req_done" [nvme_iau_s2]="nvme_iau_s2_fast_rw nvme_iau_s2_qpair_submit_request nvme_iau_s2_process_completions
  nvme_iau_s2_pg_process_completions s2_cpl_cold s2_cpl_tracker")
declare -A PINNED_ASM=([nvme_iau]="nvme_iau_fast_rw")
dw_align() {  # $1 = object, $2 = function -> the DW_AT_alignment of its DIE (empty if none: no aligned attribute)
  readelf --debug-dump=info "$1" 2>/dev/null | awk -v f="$2" '
    /^ *<[0-9]+><[0-9a-f]+>: Abbrev Number/ { if (sp && nm == f && al != "") { done = 1; exit }
      sp = ($0 ~ /DW_TAG_subprogram/); nm = ""; al = ""; next }
    sp && /DW_AT_name/ { nm = $NF }
    sp && /DW_AT_alignment/ { al = $NF }
    END { if (sp && nm == f && al != "") print al }'	# exit runs END: done or not, it prints the match once
}
link_end() {  # $1 = object name -> the phase (mod 64) at which the objects linked before it end: the main-group sections
  # (.text and .text.<name>; ld keeps one object's together, in section order) of the objects before it in HOBJS order,
  # counted from nvme_pcie_common.o's .text, which is 64 B aligned (NVME_PCIE_HOT_ALIGN) and so starts at phase 0
  local f sname z a ph=0 on=0
  for f in "${HOBJS[@]}"; do
    [ "$f" = "$1" ] && break
    [ "$f" = nvme_pcie_common ] && on=1
    [ "$on" -eq 1 ] || continue
    while read -r sname; do
      [ -n "$sname" ] && [ -z "$(group "$sname")" ] || continue
      z=$(secsize "$HO/after/o/$f.o" "$sname"); a=$(secalign "$HO/after/o/$f.o" "$sname")
      ph=$(( ((ph + a - 1) / a * a + z) % 64 ))
    done < <(tsecs "$HO/after/o/$f.o")
  done
  echo "$ph"
}
for f in "${HOBJS[@]}"; do
  ob="$HO/before/o/$f.o"; oa="$HO/after/o/$f.o"
  [ -f "$oa" ] || { bad "$f.o did not compile in the worktree"; continue; }
  if ! at_base "$f"; then	# new to C_SRCS (R4: not in BASE's C_SRCS): BASE size 0
    b=$(secsize "$oa" .text); ab=$(secalign "$oa" .text); pb=$(( (${b:-0} + 15) / 16 * 16 ))
    if [ "${ab:-0}" = 64 ] && [ -n "${PINNED64[$f]:-}" ]; then
      # P4.10c: an object whose hot functions are pinned at 64 B starts (aligned(64)): the linker starts its .text on
      # the next 64 B boundary instead of the next 16 B one. The objects before it end at raw phase re; at 16 B
      # alignment it started at lp = re rounded up to 16 and, its size a multiple of 64, ended at lp. At 64 B it starts
      # at phase 0, so its size must be lp mod 64 for it to end at lp, where everything after it keeps its phase
      re=$(link_end "$f"); lp=$(( (re + 15) / 16 * 16 % 64 ))
      printf 'PCIE_LAYOUT obj %s.o new text=0x%x align=64 link_end=%d link_phase=%d declared=%d size_mod64=%d\n' \
        "$f" "${b:-0}" "$re" "$lp" "${PINNED64[$f]}" $(( ${b:-0} % 64 ))
      [ "$(secalign "$HO/after/o/nvme_pcie_common.o" .text)" = 64 ] || bad "nvme_pcie_common.o .text is not 64 B aligned (the link_end anchor)"
      [ "$lp" -eq "${PINNED64[$f]}" ] || bad "$f.o links at phase $lp, not the declared ${PINNED64[$f]} (its NVME_TEXT_PHASE64)"
      [ $(( ${b:-0} % 64 )) -eq "$lp" ] || bad "$f.o is new and 64 B aligned, and its .text size (0x$(printf %x "${b:-0}")) is not $lp mod 64: the objects after it change phase"
      for fn in ${PINNED_ASM[$f]:-}; do
        fo=$(objdump -t "$oa" | awk -v s="$fn" '/ F / && $4 == ".text" && $NF == s { print strtonum("0x" $1); exit }')
        if [ -z "$fo" ]; then bad "$f.o has no pinned asm function $fn"; continue; fi
        printf 'PCIE_LAYOUT pinned %s.o %s off=0x%x mod64=%d asm\n' "$f" "$fn" "$fo" $((fo % 64))
        [ $((fo % 64)) -eq 0 ] || bad "$f.o pinned asm function $fn starts at 0x$(printf %x "$fo"), not a multiple of 64"
      done
      for fn in ${PINNED_FUNCS[$f]:-}; do
        fo=$(objdump -t "$oa" | awk -v s="$fn" '/ F / && $4 == ".text" && ($NF == s || index($NF, s ".") == 1) && $NF !~ /\.cold$/ {
          print strtonum("0x" $1); exit }')
        if [ -z "$fo" ]; then bad "$f.o has no pinned function $fn"; continue; fi
        da=$(dw_align "$oa" "$fn")
        printf 'PCIE_LAYOUT pinned %s.o %s off=0x%x mod64=%d dw_alignment=%s\n' "$f" "$fn" "$fo" $((fo % 64)) "${da:--}"
        [ $((fo % 64)) -eq 0 ] || bad "$f.o pinned function $fn starts at 0x$(printf %x "$fo"), not a multiple of 64"
        # the attribute itself (DWARF DW_AT_alignment of its definition): a function that lands on 64 B only because
        # the pinned function before it happens to end there is not pinned
        [ "${da:-}" = 64 ] || bad "$f.o pinned function $fn has no aligned(64) (DW_AT_alignment ${da:-none})"
      done
    else
      printf 'PCIE_LAYOUT obj %s.o new text=0x%x align=%s footprint=0x%x mod64=%d\n' "$f" "${b:-0}" "${ab:-?}" "$pb" $((pb % 64))
      [ "${ab:-0}" = 16 ] || bad "$f.o .text alignment ${ab:-?} is not 16"
      [ $((pb % 64)) -eq 0 ] || bad "$f.o is new and its .text footprint (0x$(printf %x "$pb")) is not a multiple of 64"
    fi
  elif [ ! -f "$ob" ]; then
    bad "$f.o is in BASE's C_SRCS but has no BASE object"; continue
  fi
  while read -r sname; do
    [ -n "$sname" ] || continue
    g=$(group "$sname")
    if [ -n "$g" ]; then	# special groups: summed over every object below
      GB[$g]=$(( GB[$g] + $(fpr "$ob" "$sname" 2>/dev/null || true) + 0 ))
      GA[$g]=$(( GA[$g] + $(fpr "$oa" "$sname" 2>/dev/null || true) + 0 ))
      continue
    fi
    [ -f "$ob" ] || [ "$sname" != .text ] || continue	# a new object's .text: checked above
    a=$(secsize "$ob" "$sname" 2>/dev/null || true); b=$(secsize "$oa" "$sname")
    aa=$(secalign "$ob" "$sname" 2>/dev/null || true); ab=$(secalign "$oa" "$sname")
    if [ "${aa:-16}" = 16 ] && [ "${ab:-16}" = 16 ]; then
      pa=$(( (${a:-0} + 15) / 16 * 16 )); pb=$(( (${b:-0} + 15) / 16 * 16 ))
    else
      pa=${a:-0}; pb=${b:-0}
    fi
    if [ "$pa" != "$pb" ] || [ "$f" = nvme_vfio_user ]; then
      printf 'PCIE_LAYOUT obj %s.o %s size=0x%x/0x%x align=%s/%s footprint=0x%x/0x%x mod64=%d/%d\n' "$f" "$sname" \
        "${a:-0}" "${b:-0}" "${aa:-?}" "${ab:-?}" "$pa" "$pb" $((pa % 64)) $((pb % 64))
    fi
    [ $((pa % 64)) -eq $((pb % 64)) ] || bad "$f.o $sname footprint changed by a non-multiple of 64 (0x$(printf %x "$pa") -> 0x$(printf %x "$pb"))"
  done < <({ tsecs "$ob"; tsecs "$oa"; } | sort -u)
done
for g in unlikely exit startup hot; do
  printf 'PCIE_LAYOUT group .text.%s sum=0x%x/0x%x mod64=%d/%d\n' "$g" "${GB[$g]}" "${GA[$g]}" $((GB[$g] % 64)) $((GA[$g] % 64))
  [ $((GB[$g] % 64)) -eq $((GA[$g] % 64)) ] || bad "the .text.$g group across the host objects changed by a non-multiple of 64"
done
if [ "$fail" -eq 0 ]; then echo "test_pcie_hot_layout OK"; else echo "test_pcie_hot_layout FAIL"; exit 1; fi
