#!/usr/bin/env bash
# test_ns_cmd_hot_layout.sh: compile-only layout guard for spdk/lib/nvme/nvme_ns_cmd.c (IAU-next P4.9, plan D16; the
# twin of test_pcie_hot_layout.sh for the object that carries the request-free entry test; P4.9b: the tail-call
# design of the P4.9 review, I2). Compiles the file at BASE (default a328f513 = P4_BASE; override with $1 or
# NS_LAYOUT_BASE) and in the worktree with the lean host build's flags (scripts/realcore/next/md_poll_asm.sh --file
# nvme_ns_cmd.c --revs) and fails unless
#   - every function of the BASE object other than the four contiguous entries is instruction-identical after
#     md_poll_asm.sh normalisation (diff=0) and sits at an offset whose value mod 64 equals the base's (its 64 B
#     phase: the entries may grow only by multiples of 64 B in footprint);
#   - each entry (spdk_nvme_ns_cmd_{read,write}{,_with_md}) keeps its phase, has the size pinned in ENTRY_SIZE below
#     (P4.9's, dc8ff160: the tail-call design keeps every entry's size and stock path), its normalized diff equals
#     the reviewed re-baseline tests/realcore/ns_layout_rebase/<sym>.diff exactly, and it has exactly one hook test
#     (testb $0x90 of the qpair's byte 12: iau_fast 0x10 and IAU2's iau2 0x80, the bits nvme_internal.h puts in its
#     spare bits; Task 11 re-baselined it from $0x10, so IAU2 costs the stock path nothing) with a jne to an
#     out-of-line call block, which pushes the six stack arguments and calls nvme_iau_hook_rw() (exactly one call of
#     it; GCC cannot tail-call there: the stock body takes the address of its locals, so the entry's stock path pays
#     the test and the jne, which S1 vs S1p3 arbitrates), plus the register allocation that moved with it (the same
#     instruction count on the stock path: +2 there, the test and the jne);
#   - no function was added to .text (the stock-body copy nvme_ns_cmd_rw_contig is in .text.nvme_iau_hook), and
#     .text.nvme_iau_hook exists, holds exactly that one function, is a multiple of 64 B and aligned to at most 16 B
#     (NVME_TEXT_PAD64_SEC);
#   - .text keeps its footprint modulo 64 (the size rounded up to its 16 B alignment; NVME_TEXT_PAD64);
#   - the worktree's spdk/lib/nvme/nvme_iau.c, compiled the same way, reaches nvme_ns_cmd_rw_contig() from
#     the tile fast path only by a jmp (the decline's sibcall; no call of it, so a declined IO runs the stock body with
#     the entry's own return address and argument area). P4.11 (the S2 ablation): nvme_iau_fast_rw() is the
#     dispatcher, exactly endbr64 (with CET), testb $0x40 of the qpair's byte 12 (iau_kind's S2 bit), a jne to
#     nvme_iau_s2_fast_rw and a jmp to tile_fast_rw (the P4.9b body, which holds the tile decline's sibcall); and
#     spdk/lib/nvme/nvme_iau_s2.c's nvme_iau_s2_fast_rw() reaches nvme_ns_cmd_rw_contig() only by one jmp too.
#     IAU2 (Task 11): spdk/lib/nvme/nvme_iau2.c's nvme_iau_hook_rw() is exactly endbr64 (with CET), testb $0x80 of the
#     qpair's byte 12, a jne to nvme_iau2_rw and a jmp to nvme_iau_fast_rw (the old dispatcher, unchanged);
#     nvme_iau2_rw() calls nothing (a leaf; its slow half by a jmp to iau2_rw_slow) and iau2_rw_slow() reaches
#     nvme_ns_cmd_rw_contig() only by one jmp.
#   - IAU2 Task 12a (FN-1): sixteen other entries (STOCKS) are weak bodies, each with a global alias
#     nvme_ns_cmd_<name>_stock at its address and size (no code added); the comparisons run on a copy without the
#     aliases (objdump would label a body by its alias), so each body must be instruction-identical in its phase like
#     any other function; and nvme_iau2.c's public spdk_nvme_ns_cmd_<name> is exactly endbr64 (with CET), testb $0x80
#     of the qpair's byte 12, a jne to nvme_iau2_<name> and a jmp to nvme_ns_cmd_<name>_stock.
# Output: NS_LAYOUT lines, then "test_ns_cmd_hot_layout OK" (exit 0) or "... FAIL" (exit 1); exit 75 while a campaign
# runs. NS_LAYOUT_OUT=<dir> is the work directory (default .build/tmp/ns_cmd_hot_layout; removed and re-created).
# The object rules are the proxy; scripts/realcore/next/nm_phase.sh on the linked spdk_nvme_perf is the final word.
set -u
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
BASE="${1:-${NS_LAYOUT_BASE:-a328f513d0ec34e2030e94dc188d1a5218eb5ac2}}"
OUT="${NS_LAYOUT_OUT:-$ROOT/.build/tmp/ns_cmd_hot_layout}"
REBASE_DIR="$ROOT/tests/realcore/ns_layout_rebase"
ENTRIES=(spdk_nvme_ns_cmd_read spdk_nvme_ns_cmd_read_with_md spdk_nvme_ns_cmd_write spdk_nvme_ns_cmd_write_with_md)
HOOKS=(nvme_ns_cmd_rw_contig)
# the entries' sizes (P4.9 dc8ff160 = P4.9b: the out-of-line call block grows read / write by 56 B and the _with_md
# twins by 64 B against P4_BASE, 0x13b / 0x14b)
declare -A ENTRY_SIZE=([spdk_nvme_ns_cmd_read]=0x173 [spdk_nvme_ns_cmd_read_with_md]=0x18b
                       [spdk_nvme_ns_cmd_write]=0x173 [spdk_nvme_ns_cmd_write_with_md]=0x18b)
pgrep -f 'scripts/realcore/[c]ampaign\.sh' >/dev/null && { echo "WAIT: a campaign is running" >&2; exit 75; }
fail=0
bad() { echo "NS_LAYOUT FAIL $*"; fail=1; }
rm -rf "$OUT"; mkdir -p "$OUT"
# the BASE object first (its function list names the symbols)
if ! taskset -c 8-15 bash "$ROOT/scripts/realcore/next/md_poll_asm.sh" --file nvme_ns_cmd.c --revs "$BASE" WORKTREE \
     --out "$OUT/probe" --sym spdk_nvme_ns_cmd_read > "$OUT/probe.txt" 2>&1; then
  cat "$OUT/probe.txt"; bad "md_poll_asm.sh failed"; echo "test_ns_cmd_hot_layout FAIL"; exit 1
fi
OA="$OUT/probe/before/nvme_ns_cmd.o"; OB="$OUT/probe/after/nvme_ns_cmd.o"
STOCKS=(flush write_zeroes verify compare compare_with_md comparev comparev_with_md readv readv_with_md writev
        writev_with_md dataset_management read_ext write_ext readv_ext writev_ext)
symat() { objdump -t "$1" | awk -v s="$2" '$NF == s && / F / { print $1 "/" $(NF-1) "/" $2; exit }'; }
strip=()
for n in "${STOCKS[@]}"; do
  b=$(symat "$OB" "spdk_nvme_ns_cmd_$n"); al=$(symat "$OB" "nvme_ns_cmd_${n}_stock")
  echo "NS_LAYOUT iau2 stock $n body=$b alias=$al"
  { [ "${b##*/}" = w ] && [ -n "$al" ] && [ "${b%/*}" = "${al%/*}" ]; } ||
    bad "spdk_nvme_ns_cmd_$n: not a weak body with the alias nvme_ns_cmd_${n}_stock at its address and size"
  strip+=("--strip-symbol=nvme_ns_cmd_${n}_stock")
done
objcopy "${strip[@]}" "$OB" "$OUT/probe/after/nvme_ns_cmd.noalias.o" || bad "objcopy of the aliases failed"
OB="$OUT/probe/after/nvme_ns_cmd.noalias.o"
funcs() {  # $1 = object, $2 = section -> its function symbols (no .cold parts), sorted
  objdump -t "$1" | awk -v s="$2" '/ F / && $4 == s { print $NF }' | grep -v '\.cold$' | sort -u
}
args=(); for s in $(funcs "$OA" .text); do args+=(--sym "$s"); done
out=$(taskset -c 8-15 bash "$ROOT/scripts/realcore/next/md_poll_asm.sh" --objs "$OA" "$OB" --out "$OUT/asm" "${args[@]}" 2>&1) || {
  echo "$out"; bad "md_poll_asm.sh --objs failed"; echo "test_ns_cmd_hot_layout FAIL"; exit 1; }
is_entry() { local e; for e in "${ENTRIES[@]}"; do [ "$1" = "$e" ] && return 0; done; return 1; }
n=0
while IFS= read -r l; do
  case "$l" in MD_POLL_ASM*) ;; *) continue ;; esac
  sym=$(echo "$l" | sed -n 's/^MD_POLL_ASM sym=\([^ ]*\) .*/\1/p')
  a=$(echo "$l" | sed -n 's/.* addr=\([^/]*\)\/\([^ ]*\) .*/\1/p'); b=$(echo "$l" | sed -n 's/.* addr=\([^/]*\)\/\([^ ]*\) .*/\2/p')
  d=$(echo "$l" | sed -n 's/.* diff=\([0-9]*\)$/\1/p')
  n=$((n + 1))
  if [ "$a" = - ] || [ "$b" = - ]; then
    phase=missing
  elif [ $(( a % 64 )) -eq $(( b % 64 )) ]; then
    phase=ok
  else
    phase=CHANGED
  fi
  if is_entry "$sym"; then
    golden=missing
    if [ -f "$REBASE_DIR/$sym.diff" ]; then
      if sed '1,2d' "$OUT/asm/$sym.diff" | cmp -s - "$REBASE_DIR/$sym.diff"; then golden=ok; else golden=DIFFERS; fi
    fi
    sz=$(objdump -t "$OB" | awk -v s="$sym" '$NF == s && / F / { printf "0x%x\n", strtonum("0x" $(NF-1)); exit }')
    echo "NS_LAYOUT entry $sym addr=$a/$b phase=$phase diff=$d golden=$golden size=$sz/${ENTRY_SIZE[$sym]}"
    [ "$golden" = ok ] || bad "$sym: its diff is not the reviewed re-baseline $REBASE_DIR/$sym.diff"
    [ "$sz" = "${ENTRY_SIZE[$sym]}" ] || bad "$sym: size $sz, pinned ${ENTRY_SIZE[$sym]}"
    [ "$(grep -cE '^testb +\$0x90,0xc\(%r[a-z0-9]+\)$' "$OUT/asm/$sym.after.s")" = 1 ] ||
      bad "$sym: not exactly one hook test (testb \$0x90 of the qpair's byte 12)"
    [ "$(grep -cE '^  reloc R_X86_64_PLT32 nvme_iau_hook_rw-0x4$' "$OUT/asm/$sym.after.s")" = 1 ] &&
      [ "$(grep -cE '^call +<reloc>$' "$OUT/asm/$sym.after.s")" = "$(grep -cE '^call +<reloc>$' "$OUT/asm/$sym.before.s" | awk '{ print $1 + 1 }')" ] ||
      bad "$sym: not exactly one call of nvme_iau_hook_rw (and no other new call)"
  else
    [ "$d" = 0 ] || bad "$sym changed: $l"
  fi
  [ "$phase" = ok ] || bad "$sym 64 B phase: $l"
done <<< "$out"
echo "NS_LAYOUT functions=$n"
[ "$n" -gt 0 ] || bad "no function compared"
for e in "${ENTRIES[@]}"; do echo "$out" | grep -q "^MD_POLL_ASM sym=$e " || bad "no MD_POLL_ASM line for $e"; done
# no new .text function; the hooks in their section
new=$(comm -13 <(funcs "$OA" .text) <(funcs "$OB" .text) | tr '\n' ' ')
echo "NS_LAYOUT text_new_functions=${new:-none}"
[ -z "$new" ] || bad "functions added to .text: $new"
hk=$(funcs "$OB" .text.nvme_iau_hook | tr '\n' ' ')
want=$(printf '%s\n' "${HOOKS[@]}" | sort | tr '\n' ' ')
echo "NS_LAYOUT hook_functions=${hk:-none}"
[ "$hk" = "$want" ] || bad ".text.nvme_iau_hook holds '$hk', expected '$want'"
secsize() { objdump -h "$1" | awk -v s="$2" '$2 == s { printf "%d\n", strtonum("0x" $3); exit }'; }
secalign() { objdump -h "$1" | awk -v s="$2" '$2 == s { a = $7; sub(/^2\*\*/, "", a); printf "%d\n", 2 ^ a; exit }'; }
hs=$(secsize "$OB" .text.nvme_iau_hook); ha=$(secalign "$OB" .text.nvme_iau_hook)
if [ -z "$hs" ]; then
  bad "no .text.nvme_iau_hook section"
else
  printf 'NS_LAYOUT hook_section size=0x%x align=%s mod64=%d\n' "$hs" "$ha" $((hs % 64))
  [ $((hs % 64)) -eq 0 ] || bad ".text.nvme_iau_hook (0x$(printf %x "$hs")) is not a multiple of 64 B"
  [ "${ha:-99}" -le 16 ] || bad ".text.nvme_iau_hook alignment $ha > 16"
fi
ta=$(secsize "$OA" .text); tb=$(secsize "$OB" .text)
pa=$(( (ta + 15) / 16 * 16 )); pb=$(( (tb + 15) / 16 * 16 ))
printf 'NS_LAYOUT text size=0x%x/0x%x footprint=0x%x/0x%x mod64=%d/%d\n' "$ta" "$tb" "$pa" "$pb" $((pa % 64)) $((pb % 64))
[ $((pa % 64)) -eq $((pb % 64)) ] || bad ".text footprint changed by a non-multiple of 64"
# the decline's sibcall (nvme_iau.c and nvme_iau_s2.c, worktree): $1 = the .after.s of a fast path
sibcall() {
  local fr="$1" nj nr
  nj=$(grep -B1 -E '^  reloc R_X86_64_PLT32 nvme_ns_cmd_rw_contig-0x4$' "$fr" | grep -cE '^jmp +<reloc>$')
  nr=$(grep -cE '^  reloc R_X86_64_[A-Z0-9_]+ nvme_ns_cmd_rw_contig' "$fr")
  echo "NS_LAYOUT $(basename "$fr" .after.s) sibcall jmp=$nj refs=$nr"
  { [ "$nj" = 1 ] && [ "$nr" = 1 ]; } || bad "$(basename "$fr" .after.s) reaches nvme_ns_cmd_rw_contig other than by one jmp (sibcall)"
}
if ! taskset -c 8-15 bash "$ROOT/scripts/realcore/next/md_poll_asm.sh" --file nvme_iau.c --revs WORKTREE WORKTREE \
     --out "$OUT/iau" --sym nvme_iau_fast_rw --sym tile_fast_rw > "$OUT/iau.txt" 2>&1; then
  cat "$OUT/iau.txt"; bad "md_poll_asm.sh --file nvme_iau.c failed"
else
  sibcall "$OUT/iau/tile_fast_rw.after.s"
  # P4.11: the dispatcher, exactly its four instructions (three without CET)
  disp=$(grep -vE '^endbr64$' "$OUT/iau/nvme_iau_fast_rw.after.s" | tr '\n' ';' | tr -s ' ')
  echo "NS_LAYOUT fast_rw dispatcher: $disp"
  [ "$disp" = 'testb $0x40,0xc(%rsi);jne <reloc>; reloc R_X86_64_PLT32 nvme_iau_s2_fast_rw-0x4;jmp <tile_fast_rw>;' ] ||
    bad "nvme_iau_fast_rw is not the dispatcher (testb of the S2 bit, jne nvme_iau_s2_fast_rw, jmp tile_fast_rw)"
fi
if ! taskset -c 8-15 bash "$ROOT/scripts/realcore/next/md_poll_asm.sh" --file nvme_iau_s2.c --revs WORKTREE WORKTREE \
     --out "$OUT/s2" --sym nvme_iau_s2_fast_rw > "$OUT/s2.txt" 2>&1; then
  cat "$OUT/s2.txt"; bad "md_poll_asm.sh --file nvme_iau_s2.c failed"
else
  sibcall "$OUT/s2/nvme_iau_s2_fast_rw.after.s"
fi
if ! taskset -c 8-15 bash "$ROOT/scripts/realcore/next/md_poll_asm.sh" --file nvme_iau2.c --revs WORKTREE WORKTREE \
     --out "$OUT/iau2" --sym nvme_iau_hook_rw --sym nvme_iau2_rw --sym iau2_rw_slow \
     $(printf -- '--sym spdk_nvme_ns_cmd_%s ' "${STOCKS[@]}") > "$OUT/iau2.txt" 2>&1; then
  cat "$OUT/iau2.txt"; bad "md_poll_asm.sh --file nvme_iau2.c failed"
else
  disp=$(grep -vE '^endbr64$' "$OUT/iau2/nvme_iau_hook_rw.after.s" | tr '\n' ';' | tr -s ' ')
  echo "NS_LAYOUT iau2 hook: $disp"
  [ "$disp" = 'testb $0x80,0xc(%rsi);jne <reloc>; reloc R_X86_64_PLT32 nvme_iau2_rw-0x4;jmp <reloc>; reloc R_X86_64_PLT32 nvme_iau_fast_rw-0x4;' ] ||
    bad "nvme_iau_hook_rw is not the hook (testb of iau2, jne nvme_iau2_rw, jmp nvme_iau_fast_rw)"
  nc=$(grep -cE '^call ' "$OUT/iau2/nvme_iau2_rw.after.s")
  echo "NS_LAYOUT nvme_iau2_rw calls=$nc"
  [ "$nc" = 0 ] || bad "nvme_iau2_rw calls a function (its slow half and the doorbell are jumps)"
  sibcall "$OUT/iau2/iau2_rw_slow.after.s"
  for n in "${STOCKS[@]}"; do
    disp=$(grep -vE '^endbr64$' "$OUT/iau2/spdk_nvme_ns_cmd_$n.after.s" | tr '\n' ';' | tr -s ' ')
    [ "$disp" = "testb \$0x80,0xc(%rsi);jne <reloc>; reloc R_X86_64_PLT32 nvme_iau2_$n-0x4;jmp <reloc>; reloc R_X86_64_PLT32 nvme_ns_cmd_${n}_stock-0x4;" ] ||
      bad "spdk_nvme_ns_cmd_$n (nvme_iau2.c) is not the entry (testb of iau2, jne nvme_iau2_$n, jmp its stock body): $disp"
  done
  echo "NS_LAYOUT iau2 entries=${#STOCKS[@]} checked"
fi
if [ "$fail" -eq 0 ]; then echo "test_ns_cmd_hot_layout OK"; else echo "test_ns_cmd_hot_layout FAIL"; exit 1; fi
