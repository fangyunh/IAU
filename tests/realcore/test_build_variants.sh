#!/usr/bin/env bash
# test_build_variants.sh: argument validation and the snapshot guard of build_spdk_host.sh (no build runs).
# Hermetic: a stub `docker` first on PATH fails loudly (rc 97), so a guard regression can never start a build, and a
# stub `pgrep` answers the campaign guard (STUB_PGREP_RC, default 1 = no campaign) whatever runs on the host.
set -u
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"; B="$ROOT/scripts/image/build_spdk_host.sh"; fail=0
STUB="$(mktemp -d)"; printf '#!/bin/sh\necho "STUB docker called: $*" >&2; exit 97\n' > "$STUB/docker"
printf '#!/bin/sh\nexit "${STUB_PGREP_RC:-1}"\n' > "$STUB/pgrep"
chmod +x "$STUB/docker" "$STUB/pgrep"; export PATH="$STUB:$PATH"
G="$ROOT/.build/spdk-host-nx-guardtest"; G2="$ROOT/.build/spdk-host-ut-guardtest"
trap 'rm -rf "$G" "$G2" "$STUB"' EXIT
expect() { local want=$1; shift; "$@" >/dev/null 2>&1; local rc=$?
  if [ "$rc" -ne "$want" ]; then echo "FAIL rc=$rc want=$want: $*"; fail=1; fi; }
expect 2 "$B" --variant nx-Bad_Name
expect 2 "$B" --variant upstream-x                     # needs --src
expect 2 "$B" --variant nx-x --src /tmp                # --src only with upstream variants
expect 2 "$B" --variant lean --extra-cflags            # missing value
expect 2 "$B" --variant upstream-Bad_Name --src /tmp
expect 2 "$B" --variant ut-Bad_Name                    # name rule as nx-*
expect 2 "$B" --variant ut-x --src /tmp                # --src only with upstream variants
expect 2 "$B" --variant ut-x --patch "$B"              # --patch only with inv-*
mkdir -p "$G"; echo variant=nx-guardtest > "$G/fingerprint.txt"
expect 3 "$B" --variant nx-guardtest                   # immutable snapshot
expect 3 "$B" --variant nx-guardtest --clean           # guard wins over --clean
expect 3 env UT_DRYRUN=1 "$B" --variant nx-guardtest   # the ut dry run never bypasses the snapshot guard
expect 3 env STUB_PGREP_RC=0 "$B" --variant nx-guardtest   # the ut campaign guard does not change nx-* behaviour
rm -rf "$G"; mkdir -p "$G/src/spdk/build/bin"; : > "$G/src/spdk/build/bin/nvmf_tgt"
expect 3 "$B" --variant nx-guardtest                   # binaries present, fingerprint deleted
[ -e "$G/src/spdk/build/bin/nvmf_tgt" ] || { echo "FAIL: --clean path destroyed snapshot"; fail=1; }
# ut-<name> trees are mutable (never measurement snapshots): an existing fingerprint must not trip the guard.
mkdir -p "$G2"; echo variant=ut-guardtest > "$G2/fingerprint.txt"
out="$(UT_DRYRUN=1 "$B" --variant ut-guardtest 2>&1)"; rc=$?
[ "$rc" -eq 0 ] && [[ "$out" == *"UT_DRYRUN ok"* ]] || { echo "FAIL ut variant guarded rc=$rc"; fail=1; }
# ut trees build like upstream CI (debug, asserts on) and compile the lean code paths (probes out).
for w in --enable-unit-tests --enable-debug -DSPDK_NVME_IO_CYCLE_OFF realcore-spdk-ut:22.04; do
  [[ "$out" == *"$w"* ]] || { echo "FAIL ut dry run lacks $w: $out"; fail=1; }
done
[[ "$out" == *--disable-unit-tests* ]] && { echo "FAIL ut dry run disables unit tests: $out"; fail=1; }
[ -f "$G2/fingerprint.txt" ] || { echo "FAIL: ut dry run touched the tree"; fail=1; }
expect 75 env STUB_PGREP_RC=0 UT_DRYRUN=1 "$B" --variant ut-guardtest   # ut builds refuse while a campaign runs
[ -f "$G2/fingerprint.txt" ] || { echo "FAIL: ut campaign refusal touched the tree"; fail=1; }
[ "$fail" -eq 0 ] && echo "test_build_variants OK"; exit "$fail"
