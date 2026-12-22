#!/bin/bash
# Fetch pinned ASAP7 libraries (data only; nothing is executed from the download dir).
# Usage: fetch_asap7.sh [--verify]
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
cd "$ROOT"
STD_REPO=The-OpenROAD-Project/asap7sc7p5t_28
STD_SHA=97f13d43256d3c43e76688d90e6d4f708669351c
SRAM_REPO=The-OpenROAD-Project/asap7_sram_0p0
SRAM_SHA=c578d6cf358145705c6dda52320cec1668ce1f0c
OUT=.build/asap7
MAN=rtl/iau/syn/asap7_manifest.txt
SEVENZ=${SEVENZ:-7z}   # from p7zip

if [ "${1:-}" = "--verify" ]; then
  [ -f "$MAN" ] || { echo "FETCH VERIFY FAIL manifest $MAN missing"; exit 1; }
  n=0
  while IFS=$'\t' read -r p repo sha h; do
    case "$p" in '#'*|'') continue;; esac
    [ -e "$OUT/dl/$p" ] || { echo "FETCH VERIFY FAIL missing file $p (run fetch without --verify first)"; exit 1; }
    [ "$(sha256sum "$OUT/dl/$p" | cut -d' ' -f1)" = "$h" ] || { echo "FETCH VERIFY FAIL $p"; exit 1; }
    n=$((n+1))
  done < "$MAN"
  echo "FETCH VERIFY OK files=$n"; exit 0
fi

[ ! -e "$OUT/dl" ] || { echo "$OUT/dl exists; remove it first (fresh directory required)"; exit 1; }
mkdir -p "$OUT/dl"
files=()  # "repo sha path"
for c in SIMPLE_RVT_%_nldm_211120 INVBUF_RVT_%_nldm_220122 AO_RVT_%_nldm_211120 OA_RVT_%_nldm_211120 SEQ_RVT_%_nldm_220123; do
  for k in TT SS FF; do files+=("$STD_REPO $STD_SHA LIB/NLDM/asap7sc7p5t_${c/\%/$k}.lib.7z"); done
done
for m in AO OA; do files+=("$STD_REPO $STD_SHA Verilog/asap7sc7p5t_${m}_RVT_TT_201020.v"); done
for d in 64 128 256; do for w in 16 18 20 32 34 36 40 48 64 72 74 80; do
  b=srambank_${d}x4x${w}_6t122
  files+=("$SRAM_REPO $SRAM_SHA generated/LIB/$b.lib" "$SRAM_REPO $SRAM_SHA generated/LEF/$b.lef" "$SRAM_REPO $SRAM_SHA generated/verilog/$b.v")
done; done
{ echo "# path<TAB>repo<TAB>sha<TAB>sha256 (paths relative to $OUT/dl; repo name prefixes the dir)"; } > "$MAN.tmp"
for f in "${files[@]}"; do
  set -- $f
  dest="$OUT/dl/$(basename "$1")/$3"; mkdir -p "$(dirname "$dest")"
  curl -fsSL --retry 3 -o "$dest" "https://raw.githubusercontent.com/$1/$2/$3"
  printf '%s\t%s\t%s\t%s\n' "$(basename "$1")/$3" "$1" "$2" "$(sha256sum "$dest" | cut -d' ' -f1)" >> "$MAN.tmp"
done
if [ -f "$MAN" ]; then
  cmp -s "$MAN" "$MAN.tmp" || { echo "FETCH FAIL: sha256 values differ from existing $MAN (new list kept in $MAN.tmp)"; exit 1; }
  rm "$MAN.tmp"
else mv "$MAN.tmp" "$MAN"; fi
for k in tt ss ff; do
  mkdir -p "$OUT/$k"
  for z in "$OUT"/dl/asap7sc7p5t_28/LIB/NLDM/*_"${k^^}"_*.lib.7z; do "$SEVENZ" x -y -o"$OUT/$k" "$z" >/dev/null; done
done
mkdir -p "$OUT/sram"/{lib,lef,v} "$OUT/verilog"
cp "$OUT"/dl/asap7_sram_0p0/generated/LIB/*.lib "$OUT/sram/lib/"
cp "$OUT"/dl/asap7_sram_0p0/generated/LEF/*.lef "$OUT/sram/lef/"
cp "$OUT"/dl/asap7_sram_0p0/generated/verilog/*.v "$OUT/sram/v/"
cp "$OUT"/dl/asap7sc7p5t_28/Verilog/*.v "$OUT/verilog/"
echo "FETCH OK files=${#files[@]}"
