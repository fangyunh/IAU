#!/usr/bin/env bash
# build_iau2_func.sh: build the Task 16b function program (spdk/test/nvme/iau2_func, the repo's current source) against a
# built variant's SPDK tree, read only (snapshots stay untouched), in the build image on CPUs 8-15.
# Usage: scripts/realcore/next/build_iau2_func.sh VARIANT [OUTTAG]   (e.g. nx-r1k, upstream-harness-p14)
# Output: .build/iau2_func/VARIANT/iau2_func + fingerprint.txt (source sha256 and the variant's fingerprint).
# Refuses with exit 75 while a campaign runs (no build during a measurement).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
V="${1:?usage: build_iau2_func.sh VARIANT [OUTTAG]}"
TAG="${2:-}"   # output dir suffix (e.g. -mix): keeps the existing build of the same variant
TREE="$ROOT/.build/spdk-host-$V/src/spdk"
OUT="$ROOT/.build/iau2_func/$V$TAG"
SRC="$ROOT/spdk/test/nvme/iau2_func"
[ -f "$TREE/build/lib/libspdk_nvme.a" ] || { echo "no built tree for $V ($TREE)" >&2; exit 1; }
pgrep -f 'scripts/realcore/[c]ampaign\.sh' >/dev/null && { echo "WAIT: a campaign is running" >&2; exit 75; }
rm -rf "$OUT"; mkdir -p "$OUT"
cp "$SRC/iau2_func.c" "$SRC/Makefile" "$OUT/"
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp --cpuset-cpus "8-15,24-31" \
  -e CFLAGS="-DSPDK_NVME_IO_CYCLE_OFF" -v "$TREE":/spdk:ro -v "$OUT":/out -w /out realcore-spdk-build:22.04 \
  make -j8 SPDK_ROOT_DIR=/spdk > "$OUT/build.log" 2>&1 || { tail -30 "$OUT/build.log" >&2; exit 1; }
[ -x "$OUT/iau2_func" ] || { echo "no binary: $OUT/build.log" >&2; exit 1; }
{ echo "variant=$V"; echo "repo_head=$(git -C "$ROOT" rev-parse HEAD)"
  echo "src_sha256=$(cat "$SRC/iau2_func.c" "$SRC/Makefile" | sha256sum | cut -d' ' -f1)"
  echo "bin_sha256=$(sha256sum "$OUT/iau2_func" | cut -d' ' -f1)"
  sed 's/^/tree_/' "$ROOT/.build/spdk-host-$V/fingerprint.txt"; } > "$OUT/fingerprint.txt"
echo "BUILD_IAU2_FUNC_OK variant=$V bin=$OUT/iau2_func"
