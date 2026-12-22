#!/usr/bin/env bash
# test_nm_phase.sh: hermetic test of scripts/realcore/next/nm_phase.sh (IAU-next P4.4 review I1) on tiny binaries
# built here: the same binary passes, a function moved by 16 B fails (CHANGED), by 64 B passes, a symbol missing
# from one binary fails, a symbol missing from both is only reported; P4.10c: --pin0 (phase 0 in the new binary, the
# base only printed) and --set perf / nvmf_tgt; P4.10f: a pinned function's split (NAME.part.N) is checked too. Builds
# on CPUs 8-15; own temp dir, removed.
set -u
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
T=$(mktemp -d "${TMPDIR:-/tmp}/nm_phase_test.XXXXXX") || exit 1
trap 'rm -rf "${T:?}"' EXIT
fail=0
chk() { if eval "$2"; then :; else echo "FAIL: $1"; fail=1; fi; }
mk() {  # $1 = out, $2 = bytes of padding before hot_a (a multiple of 16), $3 = extra C
  cat > "$T/$1.c" <<C
__attribute__((noinline, aligned(16))) void pad_fn(void) { __asm__ volatile(".skip $2, 0x90"); }
__attribute__((noinline, aligned(16))) int hot_a(int x) { return x * 7 + 1; }
__attribute__((noinline, aligned(16))) int hot_b(int x) { return x * 5 + 3; }
$3
int main(int c, char **v) { (void)v; pad_fn(); return hot_a(c) + hot_b(c); }
C
  taskset -c 8-15 gcc -O1 -fno-reorder-functions -o "$T/$1" "$T/$1.c" || { echo "cannot build $1"; exit 1; }
}
mk base 64 ""
mk same 64 ""
mk m16 80 ""
mk m64 128 ""
mk extra 64 "__attribute__((noinline)) int only_here(int x) { return x + 1; }"
S="$ROOT/scripts/realcore/next/nm_phase.sh"
out=$(bash "$S" "$T/base" "$T/same" --sym hot_a --sym hot_b 2>&1); rc=$?
chk "same binary passes" '[ $rc -eq 0 ] && echo "$out" | grep -q "^NM_PHASE OK"'
chk "line per symbol" '[ "$(echo "$out" | grep -c "^NM_PHASE sym=")" -eq 2 ]'
out=$(bash "$S" "$T/base" "$T/m16" --sym hot_a 2>&1); rc=$?
chk "16 B move fails" '[ $rc -eq 1 ] && echo "$out" | grep -q "sym=hot_a .* CHANGED" && echo "$out" | grep -q "^NM_PHASE FAIL"'
out=$(bash "$S" "$T/base" "$T/m64" --sym hot_a --sym hot_b 2>&1); rc=$?
chk "64 B move passes" '[ $rc -eq 0 ]'
out=$(bash "$S" "$T/base" "$T/extra" --sym only_here 2>&1); rc=$?
chk "missing from one fails" '[ $rc -eq 1 ] && echo "$out" | grep -q "sym=only_here .* MISSING"'
out=$(bash "$S" "$T/base" "$T/same" --sym hot_a --sym nowhere 2>&1); rc=$?
chk "missing from both is reported, not failed" '[ $rc -eq 0 ] && echo "$out" | grep -q "sym=nowhere .* absent"'
out=$(bash "$S" "$T/base" 2>&1); rc=$?
chk "usage" '[ $rc -eq 2 ]'
# P4.10c: --pin0 (absolute phase 0 in NEW, base informational, may be absent there) and --set
mk pin 64 "__attribute__((noinline, aligned(64))) void anchor(void) { __asm__ volatile(\".skip 15, 0x90\"); }
__attribute__((noinline, aligned(16))) int after16(int x) { return x - 9; }
__attribute__((noinline, aligned(64))) int pinned(int x) { return x ^ 5; }"
out=$(bash "$S" "$T/pin" "$T/pin" --pin0 pinned --pin0 anchor 2>&1); rc=$?
chk "pin0 at a 64 B start passes" '[ $rc -eq 0 ] && [ "$(echo "$out" | grep -c " pin0 ok$")" -eq 2 ]'
out=$(bash "$S" "$T/pin" "$T/pin" --pin0 after16 2>&1); rc=$?
chk "pin0 off a 64 B start fails" '[ $rc -eq 1 ] && echo "$out" | grep -qE "sym=after16 .* new=0x[0-9a-f]+/(16|32|48) PIN0 CHANGED"'
out=$(bash "$S" "$T/base" "$T/pin" --pin0 pinned 2>&1); rc=$?
chk "pin0 absent from base is only printed" '[ $rc -eq 0 ] && echo "$out" | grep -q "sym=pinned base=-/- new=.* pin0 ok$"'
out=$(bash "$S" "$T/pin" "$T/base" --pin0 pinned 2>&1); rc=$?
chk "pin0 missing from new fails" '[ $rc -eq 1 ] && echo "$out" | grep -q "sym=pinned .* pin0 MISSING"'
# P4.10f (m8): a pinned function split by GCC (NAME.part.N) is checked too: the part off a 64 B start fails, at one passes
mk split 64 "__attribute__((noinline, aligned(64))) int pinned(int x) { return x ^ 5; }
__attribute__((noinline, aligned(16))) int pinned_part(int x) __asm__(\"pinned.part.0\");
__attribute__((noinline, aligned(16))) int pinned_part(int x) { return x ^ 6; }
__attribute__((noinline, aligned(64))) int good(int x) { return x ^ 7; }
__attribute__((noinline, aligned(64))) int good_part(int x) __asm__(\"good.part.0\");
__attribute__((noinline, aligned(64))) int good_part(int x) { return x ^ 8; }"
out=$(bash "$S" "$T/split" "$T/split" --pin0 pinned 2>&1); rc=$?
chk "a split's part off a 64 B start fails" '[ $rc -eq 1 ] && echo "$out" | grep -q "sym=pinned base=.* pin0 ok$" &&
  echo "$out" | grep -qE "sym=pinned part=pinned.part.0 new=0x[0-9a-f]+/(16|32|48) PIN0 CHANGED"'
out=$(bash "$S" "$T/split" "$T/split" --pin0 good 2>&1); rc=$?
chk "a split's part at a 64 B start passes" '[ $rc -eq 0 ] && echo "$out" | grep -q "sym=good part=good.part.0 new=.* pin0 ok$"'
out=$(bash "$S" "$T/base" "$T/same" --set perf 2>&1); rc=$?
chk "set perf = 30 relative + 17 pinned symbols (P4.11: + the dispatcher body and 6 S2)" '[ $rc -eq 1 ] &&
  [ "$(echo "$out" | grep -c "^NM_PHASE sym=")" -eq 47 ] &&
  [ "$(echo "$out" | grep -c " pin0 MISSING$")" -eq 17 ] && [ "$(echo "$out" | grep -c " absent$")" -eq 30 ]'
out=$(bash "$S" "$T/base" "$T/same" --set nvmf_tgt 2>&1); rc=$?
chk "set nvmf_tgt = the default 13" '[ $rc -eq 0 ] && [ "$(echo "$out" | grep -c "^NM_PHASE sym=")" -eq 13 ]'
out=$(bash "$S" "$T/base" "$T/same" --set nope 2>&1); rc=$?
chk "unknown set" '[ $rc -eq 2 ]'
if [ "$fail" -eq 0 ]; then echo "test_nm_phase OK"; else echo "test_nm_phase FAIL"; exit 1; fi
