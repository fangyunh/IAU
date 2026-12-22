#!/usr/bin/env bash
# test_layout_guard_new_objs.sh: self-test of the layout guards' "new object" rule (IAU-next P4.7, P4.4 re-review
# R4) in tests/realcore/test_pcie_hot_layout.sh and tests/realcore/test_nvmf_hot_layout.sh. An object is new when it
# is not in BASE's Makefile C_SRCS (at_base()), not when its source file is missing at BASE. Each guard runs with a
# stray source at BASE (a file that exists there but is not in BASE's C_SRCS: the *_LAYOUT_BASE_SRC hook overlays it,
# BASE's Makefile stays) and so does an "old rule" mutant, a copy whose at_base() is the pre-R4 test (the source file
# exists at BASE); the guards' BASE is not moved:
#   T0 no stray file: the mutant passes like the guard (it differs only where R4 matters);
#   T1 the same unpadded stray source at BASE and in the worktree (.text footprint not 0 mod 64): the object is new
#      and re-phases every object linked after it, so the guard FAILs ("is new and its .text footprint ... is not a
#      multiple of 64"); the old rule compares it with the unbuilt BASE copy and passes (a false OK);
#   T2 the unpadded stray source at BASE, the real padded object in the worktree: the guard passes; the old rule
#      FAILs spuriously (a footprint change against an object BASE never linked).
# P4.10c (host guard only): T3 nvme_iau.c with NVME_TEXT_PAD64() instead of NVME_TEXT_PHASE64(16) (its 64 B-aligned
# .text a multiple of 64 B: everything after it would move by 16 B) FAILs; T4 a 64 B-aligned new object outside
# PINNED64 FAILs; T5 the real tree reports the computed link phase 16 and a size of 16 mod 64.
# P4.11 (nvme_iau_s2.o joins PINNED64): T4 runs a guard copy whose PINNED64 lacks nvme_iau_s2 (the stray 64 B-aligned
# nvme_iau_s2.c is then outside it); T6 the real nvme_iau_s2.o reports link phase 16 (after nvme_iau.o) and size 16 mod
# 64; T7 nvme_iau_s2.c with NVME_TEXT_PAD64() FAILs as T3; T8 an S2 hot function without its pin (aligned(64)) FAILs; T9
# the x86-64 dispatcher (nvme_iau_fast_rw, asm) moved off its 64 B start FAILs.
# The stray objects are nvme_iau_s2 (host) and vfio_user_iau_tile_bind (target), both new to C_SRCS since BASE.
# Usage: bash tests/realcore/test_layout_guard_new_objs.sh   (exit 75 while a campaign runs; compiles on CPUs 8-15)
# Output: one line per check, then "test_layout_guard_new_objs OK" (exit 0) or "... FAIL" (exit 1). Work directory
# .build/layout_r4.XXXXXX (two levels below the repo, so the mutants resolve the same ROOT), removed on exit.
set -u
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
pgrep -f 'scripts/realcore/[c]ampaign\.sh' >/dev/null && { echo "WAIT: a campaign is running" >&2; exit 75; }
mkdir -p "$ROOT/.build"
W=$(mktemp -d "$ROOT/.build/layout_r4.XXXXXX") || exit 1
trap 'rm -rf "${W:?}"' EXIT
fail=0
chk() { if eval "$2"; then echo "ok: $1"; else echo "FAIL: $1"; fail=1; fi; }
P="$ROOT/tests/realcore/test_pcie_hot_layout.sh"; N="$ROOT/tests/realcore/test_nvmf_hot_layout.sh"
NEW_RULE='at_base() { case "$BASE_SRCS" in *" $1 "*) return 0 ;; esac; return 1; }'
mutate() {  # $1 = guard, $2 = old-rule at_base() body, $3 = mutant path
  awk -v new="$NEW_RULE" -v old="$2" 'index($0, new) == 1 { print old "	# R4 mutant: the pre-R4 rule"; n++; next }
    { print } END { exit n == 1 ? 0 : 1 }' "$1" > "$3"
}
mutate "$P" 'at_base() { [ -f "$HO/before/spdk/lib/nvme/$1.c" ]; }' "$W/test_pcie_hot_layout_old.sh"; mp=$?
chk "pcie mutant built (one at_base line replaced)" '[ $mp -eq 0 ] && ! cmp -s "$P" "$W/test_pcie_hot_layout_old.sh"'
mutate "$N" 'at_base() { [ -f "$OUT/before/spdk/lib/nvmf/$1.c" ]; }' "$W/test_nvmf_hot_layout_old.sh"; mn=$?
chk "nvmf mutant built (one at_base line replaced)" '[ $mn -eq 0 ] && ! cmp -s "$N" "$W/test_nvmf_hot_layout_old.sh"'
mkdir -p "$W/sp" "$W/sn"
printf '%s\n' '/* R4 self-test: a stray source at BASE, not in its C_SRCS, not padded (.text footprint 0x30) */' \
  '__attribute__((noinline)) void r4_stray(void) { __asm__ volatile(".skip 40, 0x90"); }' > "$W/sp/nvme_iau_s2.c"
cp "$W/sp/nvme_iau_s2.c" "$W/sn/vfio_user_iau_tile_bind.c"
run() {  # $1 = label, $2 = guard script, then VAR=value hooks -> sets rc, out
  local l="$1" g="$2"; shift 2
  out=$(env "$@" taskset -c 8-15 bash "$g" 2>&1); rc=$?
  echo "$out" > "$W/$l.out"
}
# ---- host guard (BASE eb544174, stray nvme_iau_s2.c) ----
G="$W/test_pcie_hot_layout_old.sh"
run p_t0_old "$G" PCIE_LAYOUT_OUT="$W/o_p0o"
chk "pcie T0 old rule passes on the real tree" '[ $rc -eq 0 ] && echo "$out" | grep -q "^test_pcie_hot_layout OK"'
run p_t1_new "$P" PCIE_LAYOUT_OUT="$W/o_p1n" PCIE_LAYOUT_BASE_SRC="$W/sp" PCIE_LAYOUT_SRC="$W/sp"
chk "pcie T1 stray is not in BASE's C_SRCS" 'echo "$out" | grep "^PCIE_LAYOUT base_c_srcs " | grep -qv " nvme_iau_s2 "'
chk "pcie T1 stray footprint is not 0 mod 64" 'echo "$out" | grep -qE "^PCIE_LAYOUT obj nvme_iau_s2.o new .* mod64=[1-9]"'
chk "pcie T1 guard FAILs the unpadded new object" '[ $rc -eq 1 ] &&
  echo "$out" | grep -q "^PCIE_LAYOUT FAIL nvme_iau_s2.o is new and its .text footprint" &&
  [ "$(echo "$out" | grep -c "^PCIE_LAYOUT FAIL")" -eq 1 ]'
run p_t1_old "$G" PCIE_LAYOUT_OUT="$W/o_p1o" PCIE_LAYOUT_BASE_SRC="$W/sp" PCIE_LAYOUT_SRC="$W/sp"
chk "pcie T1 old rule passes it (false OK)" '[ $rc -eq 0 ] && echo "$out" | grep -q "^test_pcie_hot_layout OK"'
run p_t2_new "$P" PCIE_LAYOUT_OUT="$W/o_p2n" PCIE_LAYOUT_BASE_SRC="$W/sp"
chk "pcie T2 guard passes the padded new object (P4.11: pinned, its link phase)" '[ $rc -eq 0 ] &&
  echo "$out" | grep -q "^test_pcie_hot_layout OK" &&
  echo "$out" | grep -qE "^PCIE_LAYOUT obj nvme_iau_s2.o new .* (mod64=0|link_phase=16 declared=16 size_mod64=16)$"'
run p_t2_old "$G" PCIE_LAYOUT_OUT="$W/o_p2o" PCIE_LAYOUT_BASE_SRC="$W/sp"
chk "pcie T2 old rule FAILs it (spurious)" '[ $rc -eq 1 ] &&
  echo "$out" | grep -q "^PCIE_LAYOUT FAIL nvme_iau_s2.o .text footprint changed by a non-multiple of 64"'
# ---- P4.10c: the host guard's PINNED64 rule (nvme_iau.o's .text is 64 B aligned; its size must be its link phase,
# 16, modulo 64; no other new object may be 64 B aligned) ----
mkdir -p "$W/s3" "$W/s4"
sed 's/^NVME_TEXT_PHASE64(16);/NVME_TEXT_PAD64();/' "$ROOT/spdk/lib/nvme/nvme_iau.c" > "$W/s3/nvme_iau.c"
chk "pcie T3 mutant pads nvme_iau.o to 0 mod 64 (one line changed)" \
  '[ "$(diff "$ROOT/spdk/lib/nvme/nvme_iau.c" "$W/s3/nvme_iau.c" | grep -c "^>")" -eq 1 ]'
run p_t3 "$P" PCIE_LAYOUT_OUT="$W/o_p3" PCIE_LAYOUT_SRC="$W/s3"
chk "pcie T3 guard FAILs a pinned object padded to 0 mod 64 (the objects after it would move by 16; P4.11: so does
  nvme_iau_s2.o, linked after it, and nothing else)" '[ $rc -eq 1 ] &&
  echo "$out" | grep -q "^PCIE_LAYOUT FAIL nvme_iau.o is new and 64 B aligned, and its .text size" &&
  echo "$out" | grep -q "^PCIE_LAYOUT FAIL nvme_iau_s2.o links at phase 0, not the declared 16" &&
  [ "$(echo "$out" | grep "^PCIE_LAYOUT FAIL" | grep -cvE "^PCIE_LAYOUT FAIL nvme_iau(_s2)?\.o ")" -eq 0 ]'
printf '%s\n' '/* P4.10c self-test: a new object outside PINNED64 with a 64 B-aligned function */' \
  '__attribute__((noinline, aligned(64))) void t4_stray(void) { __asm__ volatile(".skip 59, 0x90"); }' > "$W/s4/nvme_iau_s2.c"
sed 's/^declare -A PINNED64=(\[nvme_iau\]=16 \[nvme_iau_s2\]=16)$/declare -A PINNED64=([nvme_iau]=16)/' "$P" > "$W/test_pcie_hot_layout_t4.sh"
chk "pcie T4 guard copy without nvme_iau_s2 in PINNED64 (one line changed)" \
  '[ "$(diff "$P" "$W/test_pcie_hot_layout_t4.sh" | grep -c "^>")" -eq 1 ]'
run p_t4 "$W/test_pcie_hot_layout_t4.sh" PCIE_LAYOUT_OUT="$W/o_p4" PCIE_LAYOUT_SRC="$W/s4"
chk "pcie T4 guard FAILs a 64 B-aligned new object outside PINNED64" '[ $rc -eq 1 ] &&
  echo "$out" | grep -q "^PCIE_LAYOUT FAIL nvme_iau_s2.o .text alignment 64 is not 16"'
run p_t5 "$P" PCIE_LAYOUT_OUT="$W/o_p5"
chk "pcie T5 the real nvme_iau.o: link phase 16 computed, size 16 mod 64" '[ $rc -eq 0 ] &&
  echo "$out" | grep -qE "^PCIE_LAYOUT obj nvme_iau.o new text=0x[0-9a-f]+ align=64 link_end=[0-9]+ link_phase=16 declared=16 size_mod64=16$"'
chk "pcie T6 the real nvme_iau_s2.o: link phase 16 after nvme_iau.o, size 16 mod 64, 6 pins" '[ $rc -eq 0 ] &&
  echo "$out" | grep -qE "^PCIE_LAYOUT obj nvme_iau_s2.o new text=0x[0-9a-f]+ align=64 link_end=16 link_phase=16 declared=16 size_mod64=16$" &&
  [ "$(echo "$out" | grep -cE "^PCIE_LAYOUT pinned nvme_iau_s2.o .* mod64=0 dw_alignment=64$")" -eq 6 ] &&
  echo "$out" | grep -qE "^PCIE_LAYOUT pinned nvme_iau.o nvme_iau_fast_rw off=0x0 mod64=0 asm$"'
mkdir -p "$W/s7" "$W/s8" "$W/s9"
sed 's/^NVME_TEXT_PHASE64(16);/NVME_TEXT_PAD64();/' "$ROOT/spdk/lib/nvme/nvme_iau_s2.c" > "$W/s7/nvme_iau_s2.c"
chk "pcie T7 mutant pads nvme_iau_s2.o to 0 mod 64 (one line changed)" \
  '[ "$(diff "$ROOT/spdk/lib/nvme/nvme_iau_s2.c" "$W/s7/nvme_iau_s2.c" | grep -c "^>")" -eq 1 ]'
run p_t7 "$P" PCIE_LAYOUT_OUT="$W/o_p7" PCIE_LAYOUT_SRC="$W/s7"
chk "pcie T7 guard FAILs nvme_iau_s2.o padded to 0 mod 64" '[ $rc -eq 1 ] &&
  echo "$out" | grep -q "^PCIE_LAYOUT FAIL nvme_iau_s2.o is new and 64 B aligned, and its .text size"'
sed 's/^static void __attribute__((noinline)) NVME_IAU_S2_HOT_ALIGN$/static void __attribute__((noinline))/' \
  "$ROOT/spdk/lib/nvme/nvme_iau_s2.c" > "$W/s8/nvme_iau_s2.c"
chk "pcie T8 mutant unpins the S2 out-of-line completion paths" \
  '[ "$(diff "$ROOT/spdk/lib/nvme/nvme_iau_s2.c" "$W/s8/nvme_iau_s2.c" | grep -c "^>")" -eq 2 ]'
run p_t8 "$P" PCIE_LAYOUT_OUT="$W/o_p8" PCIE_LAYOUT_SRC="$W/s8"
chk "pcie T8 guard FAILs an S2 hot function without its pin" '[ $rc -eq 1 ] &&
  echo "$out" | grep -qE "^PCIE_LAYOUT FAIL nvme_iau_s2.o pinned function s2_cpl_(cold|tracker) "'
sed 's/^__asm__(".pushsection .text,\\"ax\\",@progbits\\n\\t.p2align 6\\n\\t.globl nvme_iau_fast_rw\\n"$/__asm__(".pushsection .text,\\"ax\\",@progbits\\n\\t.p2align 6\\n\\t.skip 16, 0xcc\\n\\t.globl nvme_iau_fast_rw\\n"/' \
  "$ROOT/spdk/lib/nvme/nvme_iau.c" > "$W/s9/nvme_iau.c"
chk "pcie T9 mutant moves the dispatcher 16 B off its start (one line changed)" \
  '[ "$(diff "$ROOT/spdk/lib/nvme/nvme_iau.c" "$W/s9/nvme_iau.c" | grep -c "^>")" -eq 1 ]'
run p_t9 "$P" PCIE_LAYOUT_OUT="$W/o_p9" PCIE_LAYOUT_SRC="$W/s9"
chk "pcie T9 guard FAILs the dispatcher off its 64 B start" '[ $rc -eq 1 ] &&
  echo "$out" | grep -q "^PCIE_LAYOUT FAIL nvme_iau.o pinned asm function nvme_iau_fast_rw starts at 0x10"'
# ---- target guard (BASE 246f532f, stray vfio_user_iau_tile_bind.c) ----
G="$W/test_nvmf_hot_layout_old.sh"
run n_t0_old "$G" NVMF_LAYOUT_OUT="$W/o_n0o"
chk "nvmf T0 old rule passes on the real tree" '[ $rc -eq 0 ] && echo "$out" | grep -q "^test_nvmf_hot_layout OK"'
run n_t1_new "$N" NVMF_LAYOUT_OUT="$W/o_n1n" NVMF_LAYOUT_BASE_SRC="$W/sn" NVMF_LAYOUT_SRC="$W/sn"
chk "nvmf T1 stray is not in BASE's C_SRCS" 'echo "$out" | grep "^NVMF_LAYOUT base_c_srcs " | grep -qv " vfio_user_iau_tile_bind "'
chk "nvmf T1 stray footprint is not 0 mod 64" 'echo "$out" | grep -qE "^NVMF_LAYOUT text vfio_user_iau_tile_bind.o new .* mod64=[1-9]"'
chk "nvmf T1 guard FAILs the unpadded new object" '[ $rc -eq 1 ] &&
  echo "$out" | grep -q "^NVMF_LAYOUT FAIL vfio_user_iau_tile_bind.o is new and its .text footprint" &&
  [ "$(echo "$out" | grep -c "^NVMF_LAYOUT FAIL")" -eq 1 ]'
run n_t1_old "$G" NVMF_LAYOUT_OUT="$W/o_n1o" NVMF_LAYOUT_BASE_SRC="$W/sn" NVMF_LAYOUT_SRC="$W/sn"
chk "nvmf T1 old rule passes it (false OK)" '[ $rc -eq 0 ] && echo "$out" | grep -q "^test_nvmf_hot_layout OK"'
run n_t2_new "$N" NVMF_LAYOUT_OUT="$W/o_n2n" NVMF_LAYOUT_BASE_SRC="$W/sn"
chk "nvmf T2 guard passes the padded new object" '[ $rc -eq 0 ] && echo "$out" | grep -q "^test_nvmf_hot_layout OK" &&
  echo "$out" | grep -qE "^NVMF_LAYOUT text vfio_user_iau_tile_bind.o new .* mod64=0$"'
run n_t2_old "$G" NVMF_LAYOUT_OUT="$W/o_n2o" NVMF_LAYOUT_BASE_SRC="$W/sn"
chk "nvmf T2 old rule FAILs it (spurious)" '[ $rc -eq 1 ] &&
  echo "$out" | grep -q "^NVMF_LAYOUT FAIL vfio_user_iau_tile_bind.o .text footprint changed by a non-multiple of 64"'
if [ "$fail" -eq 0 ]; then echo "test_layout_guard_new_objs OK"; else
  for f in "$W"/*.out; do echo "--- $(basename "$f")"; grep -E 'FAIL|OK$|base_c_srcs| new ' "$f" | head -8; done
  echo "test_layout_guard_new_objs FAIL"; exit 1
fi
