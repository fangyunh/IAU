#!/usr/bin/env bash
# make_s0_tree.sh: pristine upstream SPDK + the shared perf harness -> .build/spdk-upstream-harness (gitignored).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
UP="${S0_UP:-$ROOT/.build/spdk-upstream}"; OUT="${S0_OUT:-$ROOT/.build/spdk-upstream-harness}"
# CloudLab (Task 25): S0_PERF_C = the perf.c of the P14 tree (sha 49e712f8), S0_PATCHES = the patches P14 used (s0_dbcost only); defaults as before
PERF_C="${S0_PERF_C:-$ROOT/spdk/app/spdk_nvme_perf/perf.c}"; WANT_PATCHES="${S0_PATCHES:-s0_perf_compat s0_dbcost s0_sqcopy s0_p16addr}"
[ "$(git -C "$UP" rev-parse --short=8 HEAD)" = 08e30b18 ] || { echo "upstream checkout is not 08e30b18" >&2; exit 1; }
[ -z "$(git -C "$UP" status --porcelain --untracked-files=no)" ] || { echo "upstream checkout is dirty" >&2; exit 1; }
rm -rf "$OUT"; mkdir -p "$OUT"
rsync -a --exclude .git "$UP/" "$OUT/"
cp "$PERF_C" "$OUT/app/spdk_nvme_perf/perf.c"
if [ -f "$ROOT/scripts/realcore/next/s0_perf_compat.patch" ] && [[ " $WANT_PATCHES " == *" s0_perf_compat "* ]]; then
  patch -p1 -d "$OUT" --batch -s -i "$ROOT/scripts/realcore/next/s0_perf_compat.patch"
fi
if [ -f "$ROOT/scripts/realcore/next/s0_dbcost.patch" ] && [[ " $WANT_PATCHES " == *" s0_dbcost "* ]]; then
  patch -p1 -d "$OUT" --batch -s -i "$ROOT/scripts/realcore/next/s0_dbcost.patch"
fi
if [ -f "$ROOT/scripts/realcore/next/s0_sqcopy.patch" ] && [[ " $WANT_PATCHES " == *" s0_sqcopy "* ]]; then
  patch -p1 -d "$OUT" --batch -s -i "$ROOT/scripts/realcore/next/s0_sqcopy.patch"
fi
if [ -f "$ROOT/scripts/realcore/next/s0_p16addr.patch" ] && [[ " $WANT_PATCHES " == *" s0_p16addr "* ]]; then
  patch -p1 -d "$OUT" --batch -s -i "$ROOT/scripts/realcore/next/s0_p16addr.patch"
fi
sha256sum "$PERF_C" "$OUT/app/spdk_nvme_perf/perf.c"
{
  echo "upstream_commit=$(git -C "$UP" rev-parse HEAD)"
  echo "upstream_dir=$UP"
  echo "harness_perf_c_sha256=$(sha256sum "$OUT/app/spdk_nvme_perf/perf.c" | cut -d' ' -f1)"
  if [ -f "$ROOT/scripts/realcore/next/s0_perf_compat.patch" ]; then
    echo "compat_patch=$(sha256sum "$ROOT/scripts/realcore/next/s0_perf_compat.patch" | cut -d' ' -f1)"
  else
    echo "compat_patch=none"
  fi
  echo "dbcost_patch=$(sha256sum "$ROOT/scripts/realcore/next/s0_dbcost.patch" | cut -d' ' -f1)"
  echo "sqcopy_patch=$(sha256sum "$ROOT/scripts/realcore/next/s0_sqcopy.patch" | cut -d' ' -f1)"
  echo "p16addr_patch=$(sha256sum "$ROOT/scripts/realcore/next/s0_p16addr.patch" | cut -d' ' -f1)"
} > "$OUT/PROVENANCE"
