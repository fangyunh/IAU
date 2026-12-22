#!/usr/bin/env bash
# test_nvmf_hot_layout.sh: compile-only layout guard for the target's hot path in
# spdk/lib/nvmf/vfio_user.c (IAU-next P3.9 follow-up; the target twin of test_pcie_hot_layout.sh).
# Compiles vfio_user.c and the vfio_user_*.c objects it links with at BASE (default 246f532f = P3.8,
# the last revision whose mode 0/4 hot path the P3.9 engine code must not disturb; override with $1
# or NVMF_LAYOUT_BASE) and in the worktree, with the lean host build's code-generation flags
# (the ones scripts/realcore/next/md_poll_asm.sh uses for nvme_pcie_common.c, plus the include paths
# of libvfio-user and lib/nvmf taken from the lean tree .build/spdk-host-lean/src/spdk), and fails unless
#   - nvmf_vfio_user_sq_poll, nvmf_vfio_user_poll_group_poll, post_completion, handle_cmd_req and
#     iau_stage_cpl (the symbol name incl. .constprop/.isra suffixes is looked up with nm in the BASE
#     object and must be the same in the worktree object) are instruction-identical after
#     md_poll_asm.sh normalisation (diff=0), and each (and its .cold part) sits at an offset in .text
#     whose value mod 64 equals the base's;
#   - .text.vfio_user_iau_engine in vfio_user.o, and every other .text.vfio_user_* section of these objects
#     (P4.4: .text.vfio_user_fp_fault in vfio_user_fastpath.o), is a multiple of 64 B and aligned to at most
#     16 B (the sections pad themselves, so the objects linked after them keep their 64 B phase, and no larger
#     alignment re-phases them);
#   - every vfio_user*.o keeps its .text footprint modulo 64: the size rounded up to the section alignment, 16
#     (P4.4: the next input section starts at that rounded end, so a change inside the last 16 B slot moves
#     nothing; the alignment itself must stay 2**4, else the raw sizes are compared). An object new to C_SRCS
#     (P4.4 review I1: vfio_user_iau_tile_lnk.o, vfio_user_iau_tile_bind.o; P4.10b: vfio_user_iau_tile_spill.o, the ctx-spill copy of the engine) counts as size 0 at BASE, so its footprint
#     must be a multiple of 64 (vfio_user_text_pad.h); every vfio-user object of lib/nvmf/Makefile's C_SRCS must
#     be in OBJS. Objects only grow by whole lines. "New" means not in BASE's vfio-user C_SRCS (P4.7, P4.4
#     re-review R4; at_base below): a source that exists at BASE but is not built there (vfio_user_iau_tile.c is
#     only #included by vfio_user_iau_tile_lnk.c) is new, and only BASE's C_SRCS objects are compiled at BASE.
# Documented re-baselines (plan D16 / D19, P4.4): a guarded function listed in REBASE has a reviewed change
# against BASE; its normalized diff (md_poll_asm.sh) must equal tests/realcore/nvmf_layout_rebase/<sym>.diff
# exactly (any other change still fails), and its 64 B phase is checked as for the others. P4.4 lists
# nvmf_vfio_user_sq_poll, four hunks: the mode-0 error knob's two bind-time call pointers (fp_sched, fp_pop: D19 /
# A12, an indirect call each instead of a direct one, no instruction added); the host Delete I/O CQ hook
# (host_delete_cq(): the inlined delete_cq_done() body becomes one OOL call; the I2 reap trigger) with its
# register rename (the CQ pointer of handle_del_io_q() is now loaded into %rsi, the call's second argument,
# instead of %r8); and the calloc size of the grown struct fp_sq. S1 vs S1p3 arbitrates (G-cont).
# LIMIT: the 64 B phase of a function in the FINAL linked binary depends on the linker's placement of
# the whole .text of every object before it, which objects alone cannot show.  The per-function offsets
# mod 64 inside each object and the object .text sizes mod 64 are the object-level proxy: if they equal
# the base's and the linked order is unchanged, the linked phases are unchanged.
# Usage: bash tests/realcore/test_nvmf_hot_layout.sh [BASE]   (exit 75 while a campaign runs)
# Output: one NVMF_LAYOUT line per check, then "test_nvmf_hot_layout OK" (exit 0) or "... FAIL" (exit 1).
# NVMF_LAYOUT_SRC=<dir> (test hook) takes the "worktree" spdk/lib/nvmf *.c/*.h from <dir> instead of the repo.
# Test hooks for tests/realcore/test_layout_guard_new_objs.sh (R4): NVMF_LAYOUT_BASE_SRC=<dir> overlays its *.[ch]
# (and Makefile, if any) on BASE's spdk/lib/nvmf; NVMF_LAYOUT_OUT=<dir> is the work directory (default
# .build/tmp/nvmf_hot_layout; removed and re-created).
set -u
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
BASE="${1:-${NVMF_LAYOUT_BASE:-246f532f}}"
OUT="${NVMF_LAYOUT_OUT:-$ROOT/.build/tmp/nvmf_hot_layout}"
pgrep -f 'scripts/realcore/[c]ampaign\.sh' >/dev/null && { echo "WAIT: a campaign is running" >&2; exit 75; }
LEAN="$ROOT/.build/spdk-host-lean/src/spdk"
SYMS=(nvmf_vfio_user_sq_poll nvmf_vfio_user_poll_group_poll post_completion handle_cmd_req iau_stage_cpl)
OBJS=(vfio_user vfio_user_iau vfio_user_devtrace vfio_user_fastpath vfio_user_devcfg vfio_user_iau_engine
  vfio_user_iau_tile_lnk vfio_user_iau_tile_spill vfio_user_iau_tile_bind vfio_user_iau2_core vfio_user_iau2
  vfio_user_dma vfio_user_iau2_ts_core vfio_user_iau2_ts)
REBASE_DIR="$ROOT/tests/realcore/nvmf_layout_rebase"
REBASE=(nvmf_vfio_user_sq_poll)
fail=0
bad() { echo "NVMF_LAYOUT FAIL $*"; fail=1; }
finish() { if [ "$fail" -eq 0 ]; then echo "test_nvmf_hot_layout OK"; exit 0; else echo "test_nvmf_hot_layout FAIL"; exit 1; fi; }
[ -d "$LEAN/build/libvfio-user/usr/local/include" ] || { echo "no libvfio-user headers in the lean tree $LEAN" >&2; exit 2; }
rm -rf "$OUT"; mkdir -p "$OUT/before" "$OUT/after"
# Stage the sources: BASE from git (spdk/include + spdk/lib/nvmf); the worktree in place.
git -C "$ROOT" archive "$BASE" spdk/include spdk/lib/nvmf | tar -x -C "$OUT/before" || { echo "cannot archive $BASE" >&2; exit 2; }
if [ -n "${NVMF_LAYOUT_BASE_SRC:-}" ]; then
  cp "$NVMF_LAYOUT_BASE_SRC"/*.[ch] "$OUT/before/spdk/lib/nvmf/" 2>/dev/null
  [ -f "$NVMF_LAYOUT_BASE_SRC/Makefile" ] && cp "$NVMF_LAYOUT_BASE_SRC/Makefile" "$OUT/before/spdk/lib/nvmf/"
fi
vu_srcs() {  # $1 = lib/nvmf Makefile -> the vfio-user C_SRCS object names, space-separated, in order
  awk '/^ifeq \(\$\(CONFIG_VFIO_USER\), y\)/ { f = 1; next } f && /^C_SRCS/ { c = 1 } c { print; if ($0 !~ /\\$/) exit }' \
    "$1" | tr ' \t\\' '\n\n\n' | sed -n 's/\.c$//p' | tr '\n' ' '
}
BASE_SRCS=" $(vu_srcs "$OUT/before/spdk/lib/nvmf/Makefile")"
echo "NVMF_LAYOUT base_c_srcs$BASE_SRCS"
at_base() { case "$BASE_SRCS" in *" $1 "*) return 0 ;; esac; return 1; }	# R4: built at BASE = in BASE's C_SRCS
SRC_AFTER="$ROOT"
if [ -n "${NVMF_LAYOUT_SRC:-}" ]; then
  mkdir -p "$OUT/after/spdk/lib"
  cp -r "$ROOT/spdk/include" "$OUT/after/spdk/include"
  cp -r "$ROOT/spdk/lib/nvmf" "$OUT/after/spdk/lib/nvmf"
  cp "$NVMF_LAYOUT_SRC"/*.[ch] "$OUT/after/spdk/lib/nvmf/"
  SRC_AFTER="$OUT/after"
fi
build() {  # $1 = tree root (has spdk/include, spdk/lib/nvmf), $2 = object dir, $3 = base (only BASE's C_SRCS)
  local f r=0
  mkdir -p "$2"
  for f in "${OBJS[@]}"; do
    [ "${3:-}" != base ] || at_base "$f" || continue
    [ -f "$1/spdk/lib/nvmf/$f.c" ] || continue
    taskset -c 8-15 gcc -DSPDK_NVME_IO_CYCLE_OFF -g -fno-strict-aliasing -march=native -mno-avx512f -fno-lto \
      -D_GNU_SOURCE -fPIC -fstack-protector -fno-common -DNDEBUG -O2 -U_FORTIFY_SOURCE \
      -D_FORTIFY_SOURCE=2 -pthread -std=gnu11 -w \
      -I"$LEAN/include" -I"$1/spdk/include" -I"$LEAN/build/libvfio-user/usr/local/include/vfio-user" \
      -I"$LEAN/build/libvfio-user/usr/local/include" -I"$1/spdk/lib/nvmf" -I"$1/spdk/lib" \
      -c "$1/spdk/lib/nvmf/$f.c" -o "$2/$f.o" || r=1
  done
  return $r
}
{ build "$OUT/before" "$OUT/before/o" base && build "$SRC_AFTER" "$OUT/after/o"; } || { bad "compile failed"; finish; }
OA="$OUT/before/o/vfio_user.o"; OB="$OUT/after/o/vfio_user.o"
resolve() {  # $1 = object, $2 = base name -> the function symbol with its .constprop/.isra suffixes
  nm "$1" | awk -v s="$2" '$2 ~ /^[tT]$/ && ($3 == s || index($3, s ".") == 1) && $3 !~ /\.cold$/ { print $3; exit }'
}
args=(); names=()
for s in "${SYMS[@]}"; do
  na=$(resolve "$OA" "$s"); nb=$(resolve "$OB" "$s")
  if [ -z "$na" ] || [ "$na" != "${nb:-}" ]; then bad "symbol $s: base '${na:-none}' vs worktree '${nb:-none}'"; continue; fi
  echo "NVMF_LAYOUT symbol $s -> $na"; args+=(--sym "$na"); names+=("$na")
done
[ "${#names[@]}" -eq "${#SYMS[@]}" ] || finish
if ! out=$(taskset -c 8-15 bash "$ROOT/scripts/realcore/next/md_poll_asm.sh" --objs "$OA" "$OB" --out "$OUT/asm" "${args[@]}" 2>&1); then
  echo "$out"; bad "md_poll_asm.sh failed"; finish
fi
echo "$out"
for n in "${names[@]}"; do
  echo "$out" | grep -q "^MD_POLL_ASM sym=$n " || bad "no MD_POLL_ASM line for $n"
done
rebased() { local r; for r in "${REBASE[@]}"; do [ "$1" = "$r" ] && return 0; done; return 1; }
while IFS= read -r l; do
  case "$l" in MD_POLL_ASM*) ;; *) continue ;; esac
  sym=$(echo "$l" | sed 's/MD_POLL_ASM sym=\([^ ]*\) .*/\1/')
  if rebased "$sym" && [ -f "$REBASE_DIR/$sym.diff" ]; then
    if sed '1,2d' "$OUT/asm/$sym.diff" | cmp -s - "$REBASE_DIR/$sym.diff"; then
      echo "NVMF_LAYOUT rebaselined $sym: diff matches tests/realcore/nvmf_layout_rebase/$sym.diff"
    else
      bad "instructions of re-baselined $sym differ from tests/realcore/nvmf_layout_rebase/$sym.diff: $l"
    fi
  else
    echo "$l" | grep -qE ' diff=0$' || bad "instructions changed: $l"
  fi
  ad=$(echo "$l" | sed -n 's/.* addr=\([^ ]*\) .*/\1/p'); ab=${ad%%/*}; aa=${ad##*/}
  if [ "$ab" = - ] || [ "$aa" = - ]; then
    [ "$ab" = "$aa" ] || bad "part missing in one object: $l"
    continue
  fi
  printf 'NVMF_LAYOUT offset %s base=%s/mod64=%d worktree=%s/mod64=%d\n' "$(echo "$l" | sed 's/MD_POLL_ASM sym=\([^ ]*\) .*/\1/')" \
    "$ab" $((ab % 64)) "$aa" $((aa % 64))
  [ $((ab % 64)) -eq $((aa % 64)) ] || bad "64 B phase changed: $l"
done <<< "$out"
secsize() {  # $1 = object, $2 = section -> size in decimal (empty if missing)
  objdump -h "$1" | awk -v s="$2" '$2 == s { printf "%d\n", strtonum("0x" $3); exit }'
}
secalign() {  # $1 = object, $2 = section -> alignment in bytes (empty if missing)
  objdump -h "$1" | awk -v s="$2" '$2 == s { a = $7; sub(/^2\*\*/, "", a); printf "%d\n", 2 ^ a; exit }'
}
eng=$(secsize "$OB" .text.vfio_user_iau_engine)
if [ -z "$eng" ]; then
  echo "NVMF_LAYOUT engine_section none"
else
  printf 'NVMF_LAYOUT engine_section size=0x%x mod64=%d\n' "$eng" $((eng % 64))
  [ $((eng % 64)) -eq 0 ] || bad ".text.vfio_user_iau_engine (0x$(printf %x "$eng")) is not a multiple of 64"
fi
# every vfio-user object the library links is guarded (OBJS), in the Makefile's order
mk_objs=$(vu_srcs "$SRC_AFTER/spdk/lib/nvmf/Makefile")
echo "NVMF_LAYOUT c_srcs $mk_objs"
[ "$mk_objs" = "${OBJS[*]} " ] || bad "lib/nvmf/Makefile vfio-user C_SRCS ($mk_objs) differ from OBJS (${OBJS[*]})"
for f in "${OBJS[@]}"; do
  [ -f "$OUT/after/o/$f.o" ] || continue
  while read -r sec; do
    z=$(secsize "$OUT/after/o/$f.o" "$sec"); al=$(secalign "$OUT/after/o/$f.o" "$sec")
    [ "$sec" = .text.vfio_user_iau_engine ] && [ "$f" = vfio_user ] || \
      printf 'NVMF_LAYOUT section %s.o %s size=0x%x align=%s mod64=%d\n' "$f" "$sec" "$z" "$al" $((z % 64))
    [ $((z % 64)) -eq 0 ] || bad "$f.o $sec (0x$(printf %x "$z")) is not a multiple of 64"
    [ "${al:-0}" -le 16 ] || bad "$f.o $sec is aligned to $al B (more than 16 re-phases what follows)"
  done < <(objdump -h "$OUT/after/o/$f.o" | awk '$2 ~ /^\.text\.vfio_user_/ { print $2 }')
done
for f in "${OBJS[@]}"; do
  [ -f "$OUT/after/o/$f.o" ] || continue
  if ! at_base "$f"; then	# new to C_SRCS (R4: not in BASE's C_SRCS): BASE size 0, so the footprint must be 0 mod 64
    b=$(secsize "$OUT/after/o/$f.o" .text); ab=$(secalign "$OUT/after/o/$f.o" .text)
    pb=$(( (${b:-0} + 15) / 16 * 16 ))
    printf 'NVMF_LAYOUT text %s.o new size=0x%x align=%s footprint=0x%x mod64=%d\n' "$f" "${b:-0}" "${ab:-?}" "$pb" $((pb % 64))
    [ "${ab:-0}" = 16 ] || bad "$f.o .text alignment ${ab:-?} is not 16"
    [ $((pb % 64)) -eq 0 ] || bad "$f.o is new and its .text footprint (0x$(printf %x "$pb")) is not a multiple of 64"
    continue
  fi
  [ -f "$OUT/before/o/$f.o" ] || { bad "$f.o is in BASE's C_SRCS but has no BASE object"; continue; }
  a=$(secsize "$OUT/before/o/$f.o" .text); b=$(secsize "$OUT/after/o/$f.o" .text)
  aa=$(secalign "$OUT/before/o/$f.o" .text); ab=$(secalign "$OUT/after/o/$f.o" .text)
  if [ "${aa:-0}" = 16 ] && [ "${ab:-0}" = 16 ]; then
    pa=$(( (${a:-0} + 15) / 16 * 16 )); pb=$(( (${b:-0} + 15) / 16 * 16 ))
  else
    pa=${a:-0}; pb=${b:-0}
  fi
  printf 'NVMF_LAYOUT text %s.o size=0x%x/0x%x align=%s/%s footprint=0x%x/0x%x mod64=%d/%d\n' "$f" "${a:-0}" "${b:-0}" \
    "${aa:-?}" "${ab:-?}" "$pa" "$pb" $((pa % 64)) $((pb % 64))
  [ $((pa % 64)) -eq $((pb % 64)) ] || bad "$f.o .text footprint changed by a non-multiple of 64"
done
finish
