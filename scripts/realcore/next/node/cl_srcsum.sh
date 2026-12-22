#!/usr/bin/env bash
# cl_srcsum.sh DIR: digest of the build-relevant sources of an SPDK tree (E4's rule: .c/.h/Makefile/.mk/.map under lib app module include).
# DIR is an spdk/ tree or .build/spdk-host-<variant>/src/spdk (the configure-generated config.h and version.h are left out).
set -euo pipefail
list=0; [ "${1:-}" = -l ] && { list=1; shift; }
cd "$1"
l=$(find lib app module include -type f \( -name '*.c' -o -name '*.h' -o -name Makefile -o -name '*.mk' -o -name '*.map' \) ! -path include/spdk/config.h ! -path include/spdk/version.h -print0 | LC_ALL=C sort -z | xargs -0 sha256sum)
if [ $list = 1 ]; then echo "$l"; else echo "$l" | sha256sum | cut -d' ' -f1; fi
