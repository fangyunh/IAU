#!/usr/bin/env bash
# run_c_tests.sh — build and run the target-side pure-C unit tests (no SPDK runtime) with host gcc on
# the build cores: each at -O0 and -O2 with -Werror, then at -O1 with ASan + UBSan; the engine test
# (its two-thread bind/unbind handshake race), the tile contract test (its two-thread record load /
# publish order) and the tile engine test (host / engine / SSD threads) also at -O1 with ThreadSanitizer,
# skipped with a printed note when TSan cannot build or run a threaded program on this host.
# Usage: bash tests/realcore/run_c_tests.sh [name...]   (default: every name below)
# "layout" is not a unit test but the compile-only per-IO layout guard of the host lib
# (tests/realcore/test_pcie_hot_layout.sh: md_poll_asm.sh vs nx-p2, construct window, section sizes).
# "nvmf_layout" is the same for the target (tests/realcore/test_nvmf_hot_layout.sh: vfio_user.c hot path
# vs 246f532f, the documented re-baselines in tests/realcore/nvmf_layout_rebase/ (P4.4: nvmf_vfio_user_sq_poll),
# every .text.vfio_user_* section a multiple of 64 B).
# "ns_layout" is the same for spdk/lib/nvme/nvme_ns_cmd.c (tests/realcore/test_ns_cmd_hot_layout.sh, P4.9 / P4.9b:
# every function vs P4_BASE diff=0 at its 64 B phase except the four contiguous entries, whose diffs are the
# re-baselines in tests/realcore/ns_layout_rebase/ and whose sizes are pinned; the stock-body copy alone in
# .text.nvme_iau_hook, a multiple of 64 B; nvme_iau.c's decline reaches it by a sibcall).
# "tilecontract" is the IAU tile wire contract shared by host and target (spdk/include/spdk_internal/iau_tile_abi.h).
# "engine6" is the IAU tile engine core (spdk/lib/nvmf/vfio_user_iau_tile.c, plus its ctx-spill copy
# vfio_user_iau_tile_spill.c, P4.10b, case "spill"); its case z runs host, engine and SSD
# on three threads, so it also gets the TSan pass.
# "iau2core" is the IAU2 model core (spdk/lib/nvmf/vfio_user_iau2_core.c); its two-thread alloc / free test gets the TSan pass;
# the glue (vfio_user_iau2.c) is linked for the gated random run (the target's ATTACH / DOWN requests).
# "iau2fq4" is the same test built with a 4-position finisher-to-writer queue (-DIAU2_FQ_N=4, Task 14d step 2): the
# 3-role cases, the random runs among them, then meet a full queue all the time.
# "iau2glue" is the IAU2 engine glue (spdk/lib/nvmf/vfio_user_iau2.c) with the model core: host, drive and one or two
# engine threads over an in-process fake (TSan pass too).
# "iau2drive" is the IAU2 drive face's drive side (iau2_drive_check_dptr and the target's decisions iau2_face_* in
# spdk/lib/nvmf/vfio_user_iau2.c) with the model core and the glue: data-pointer rules, binding rules, the fetch stage,
# all eight operations through it, wrong lists, and host, engine and drive threads (TSan pass too).
# "vudma" is the completion delivery backend (spdk/lib/nvmf/vfio_user_dma.c): store, cldemote, swq and dsa through a
# fake device (-DVU_DMA_TEST_FAKE); its reader / copier threads get the TSan pass; real DSA: t_vudma --dsa <wq> (node).
# It also runs IAU_CQ_DMA's post-or-defer helper (vfio_user_cqdma.h) over a fake CQ with the drive model (vfio_user_fastpath.c).
# "iau2ts" is the IAU2 timing stand-in core (spdk/lib/nvmf/vfio_user_iau2_ts_core.c) with the C model as its oracle
# (record lines equal byte for byte) and the drive model (fp_schedule); its S -> F handoff test gets the TSan pass.
# It also runs the stand-in's threads (spdk/lib/nvmf/vfio_user_iau2_ts.c, Task 5) against a fake host: one thread with
# the store backend, then S, F of two cores and two hosts on threads with the swq backend (TSan pass too).
# "bind6" is the P4.4 glue (spdk/lib/nvmf/vfio_user_iau_tile_bind.c) with real engine rings; its case i runs the V9
# two-phase detach over the P3 handshake on three threads (TSan pass too); its case o (P4.10e, review I4) races binds
# of one GCB on two and three threads.
# Refuses with exit 75 while a campaign runs (no compile of any kind during a campaign).
set -u
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
OUT="$ROOT/.build/tmp/ctests"; mkdir -p "$OUT"
N="$ROOT/spdk/lib/nvmf"; T="$ROOT/tests/realcore"
pgrep -f 'scripts/realcore/[c]ampaign\.sh' >/dev/null && { echo "WAIT: a campaign is running" >&2; exit 75; }
declare -A SRCS=(
  [fastpath]="$N/vfio_user_fastpath.c $T/test_vfio_user_fastpath.c"
  [iau]="$N/vfio_user_iau.c $T/test_vfio_user_iau.c"
  [devcfg]="$N/vfio_user_devcfg.c $T/test_vfio_user_devcfg.c"
  [engine]="$N/vfio_user_iau.c $N/vfio_user_iau_engine.c $T/test_vfio_user_iau_engine.c"
  [qcfg]="$T/test_iau_qcfg.c $T/test_iau_qcfg_host.c"
  [tilecontract]="$T/test_iau_tile_contract.c"
  [engine6]="$N/vfio_user_iau_tile.c $N/vfio_user_iau_tile_spill.c $T/test_vfio_user_iau_tile.c"
  [bind6]="$N/vfio_user_iau_tile.c $N/vfio_user_iau_tile_bind.c $T/test_vfio_user_iau_tile_bind.c"
  [iau2abi]="$T/test_iau2_abi.c"
  [iau2core]="$N/vfio_user_iau2_core.c $N/vfio_user_iau2.c $T/test_iau2_core.c"
  [iau2fq4]="$N/vfio_user_iau2_core.c $N/vfio_user_iau2.c $T/test_iau2_core.c"
  [iau2glue]="$N/vfio_user_iau2_core.c $N/vfio_user_iau2.c $T/test_iau2_glue.c"
  [iau2drive]="$N/vfio_user_iau2_core.c $N/vfio_user_iau2.c $T/test_iau2_drive.c"
  [vudma]="$N/vfio_user_dma.c $N/vfio_user_fastpath.c $T/test_vfio_user_dma.c"
  [iau2ts]="$N/vfio_user_iau2_ts_core.c $N/vfio_user_iau2_ts.c $N/vfio_user_dma.c $N/vfio_user_iau2_core.c $N/vfio_user_fastpath.c $T/test_iau2_ts.c"
)
declare -A WARN=(
  [fastpath]="-Wall -Wextra -Werror"
  [iau]="-Wall -Werror"
  [devcfg]="-Wall -Wextra -Werror"
  [engine]="-Wall -Wextra -Werror -Wno-unused-parameter"
  [qcfg]="-Wall -Wextra -Werror -Wno-unused-parameter -Wno-missing-field-initializers"
  [tilecontract]="-Wall -Wextra -Werror -Wno-missing-field-initializers"
  [engine6]="-Wall -Wextra -Werror -Wno-missing-field-initializers"
  [bind6]="-Wall -Wextra -Werror -Wno-missing-field-initializers"
  [iau2abi]="-Wall -Wextra -Werror"
  [iau2core]="-Wall -Wextra -Werror"
  [iau2fq4]="-Wall -Wextra -Werror"
  [iau2glue]="-Wall -Wextra -Werror"
  [iau2drive]="-Wall -Wextra -Werror"
  [vudma]="-Wall -Wextra -Werror"
  [iau2ts]="-Wall -Wextra -Werror"
)
# Tests that include a lib/nvme header (qcfg: the host half of the QCFG contract) also need spdk/config.h:
# the lean host build's, else spdk/include's (as tests/realcore/c/Makefile), staged alone in $OUT/cfg.
declare -A EXTRA=(
  [qcfg]="-I $OUT/cfg -I $ROOT/spdk/lib/nvme"
  [engine6]="-DIAU_TILE_TEST_FLUSH_LOG"	# P16: the test defines iau_clflushopt() and checks flush addresses
  [iau2fq4]="-DIAU2_FQ_N=4"
  [vudma]="-DVU_DMA_TEST_FAKE"
)
declare -A LIBS=(	# after the sources (the linker resolves left to right)
  [iau2ts]="-lm"
)
CFG_H="$(ls "$ROOT/.build/spdk-host-lean/src/spdk/include/spdk/config.h" "$ROOT/spdk/include/spdk/config.h" 2>/dev/null | head -1)"
if [ -n "$CFG_H" ]; then mkdir -p "$OUT/cfg/spdk" && cp "$CFG_H" "$OUT/cfg/spdk/config.h"; fi
ORDER=(fastpath iau devcfg engine qcfg tilecontract engine6 bind6 iau2abi iau2core iau2fq4 iau2glue iau2drive vudma iau2ts layout nvmf_layout
  ns_layout)
NAMES=("$@"); [ ${#NAMES[@]} -gt 0 ] || NAMES=("${ORDER[@]}")
fail=0
TSAN_STATE=""	# "", ok, or the reason TSan is unavailable (probed once)
tsan_ok() {
  if [ -z "$TSAN_STATE" ]; then
    printf '%s\n' '#include <pthread.h>' 'static int x;' \
      'static void *f(void *a) { (void)a; __atomic_store_n(&x, 1, __ATOMIC_RELEASE); return 0; }' \
      'int main(void) { pthread_t t; pthread_create(&t, 0, f, 0); pthread_join(t, 0); return x != 1; }' \
      > "$OUT/tsan_probe.c"
    if ! taskset -c 8-15 gcc -fsanitize=thread -O1 "$OUT/tsan_probe.c" -o "$OUT/tsan_probe" 2> "$OUT/tsan_probe.err"; then
      TSAN_STATE="gcc -fsanitize=thread does not build ($(head -1 "$OUT/tsan_probe.err"))"
    elif ! taskset -c 8-15 "$OUT/tsan_probe" > "$OUT/tsan_probe.out" 2>&1; then
      TSAN_STATE="a TSan binary does not run ($(head -1 "$OUT/tsan_probe.out"))"
    else
      TSAN_STATE=ok
    fi
  fi
  [ "$TSAN_STATE" = ok ]
}
for t in "${NAMES[@]}"; do
  if [ "$t" = layout ] || [ "$t" = nvmf_layout ] || [ "$t" = ns_layout ]; then
    case "$t" in layout) lt=test_pcie_hot_layout.sh ;; ns_layout) lt=test_ns_cmd_hot_layout.sh ;;
      *) lt=test_nvmf_hot_layout.sh ;; esac
    if bash "$T/$lt" > "$OUT/t_$t.out" 2>&1; then
      echo "C_TEST $t: $(tail -1 "$OUT/t_$t.out")"
    else
      echo "RUN FAIL $t"; grep -E 'FAIL|WAIT' "$OUT/t_$t.out" | tail -20; fail=1
    fi
    continue
  fi
  [ -n "${SRCS[$t]:-}" ] || { echo "unknown test $t" >&2; exit 2; }
  opts=(-O0 -O2 san); case "$t" in engine|tilecontract|engine6|bind6|iau2core|iau2glue|iau2drive|vudma|iau2ts) opts+=(tsan) ;; esac
  for opt in "${opts[@]}"; do
    flags="$opt"
    case "$opt" in
      san) flags="-O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all" ;;
      tsan) flags="-O1 -g -fsanitize=thread"
            tsan_ok || { echo "C_TEST $t tsan: SKIP (ThreadSanitizer unavailable: $TSAN_STATE)"; continue; } ;;
    esac
    # shellcheck disable=SC2086
    if ! taskset -c 8-15 gcc -std=gnu11 -D_GNU_SOURCE ${WARN[$t]} $flags ${EXTRA[$t]:-} -I "$ROOT/spdk/include" -I "$N" \
         ${SRCS[$t]} ${LIBS[$t]:-} -o "$OUT/t_$t" 2> "$OUT/t_$t.err"; then
      echo "BUILD FAIL $t $opt"; cat "$OUT/t_$t.err"; fail=1; continue
    fi
    if ! TSAN_OPTIONS="halt_on_error=1" taskset -c 8-15 "$OUT/t_$t" > "$OUT/t_$t.out" 2>&1; then
      echo "RUN FAIL $t $opt"; tail -20 "$OUT/t_$t.out"; fail=1; continue
    fi
    echo "C_TEST $t $opt: $(tail -1 "$OUT/t_$t.out")"
  done
done
if [ "$fail" -eq 0 ]; then echo "C_TESTS OK"; else echo "C_TESTS FAIL"; exit 1; fi
