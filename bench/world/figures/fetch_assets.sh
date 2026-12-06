#!/usr/bin/env bash
# Fetch the third-party data the figures track needs, checked by sha256.
#
#   bench/world/figures/fetch_assets.sh [DEST]
#
# DEST defaults to $FORMA_FIGURE_ASSETS, else ~/.cache/forma-figure. Nothing fetched here is
# committed to the repository.
#
# 1. MakeHuman 1.2.0 CC0 assets (base mesh hm08, default skeleton and weights, the adult
#    macro targets and the baby (1 y) macro targets, the 40 measure targets, 18 regional
#    fat targets (buttocks, upper/lower leg, upper/lower arm), 4 thigh-depth and 2 hip-depth targets, 47 head and
#    face targets, the high-poly eye proxy) from the public git
#    host at the commit tagged v1.2.0. Every file carries the CC0 header of September 2020.
#    -> DEST/mh-1.2.0/<path>
# 2. ANSUR II public anthropometric survey (US Army, 2012, public 2017), male and female
#    CSVs from the Open Design Lab mirror. -> DEST/ansur2/<file>
# 3. CDC 2000 growth charts (US public domain), LMS tables of stature/length and weight for
#    age, 0-20 years. -> DEST/cdc2000/<file>
#
# Exit status is non-zero if any file is missing or fails its checksum.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
dest="${1:-${FORMA_FIGURE_ASSETS:-$HOME/.cache/forma-figure}}"
mh_commit="c28443c2af7e6b6e9367a3c6ee76f090c81796fd" # tag v1.2.0
mh_base="https://raw.githubusercontent.com/makehumancommunity/makehuman/${mh_commit}/makehuman/data"
ansur_base="https://tools.openlab.psu.edu/publicData"
cdc_base="https://www.cdc.gov/growthcharts/data/zscore"

fetch() { # url out
  local url="$1" out="$2" n
  mkdir -p "$(dirname "$out")"
  for n in 1 2 3 4; do
    if curl -sSfL --max-time 120 -o "$out.part" "$url"; then
      mv "$out.part" "$out"
      return 0
    fi
    sleep $((n * 2))
  done
  echo "fetch failed: $url" >&2
  return 1
}

check() { # sha path
  local want="$1" path="$2" got
  got="$(sha256sum "$path" | cut -d' ' -f1)"
  [ "$got" = "$want" ]
}

bad=0
mh="$dest/mh-1.2.0"
while read -r sha path; do
  [ -z "$sha" ] && continue
  out="$mh/$path"
  if [ -f "$out" ] && check "$sha" "$out"; then continue; fi
  fetch "$mh_base/$path" "$out" || { bad=1; continue; }
  check "$sha" "$out" || { echo "sha256 mismatch: $path" >&2; bad=1; }
done < "$here/assets.sha256"

while read -r sha path; do
  [ -z "$sha" ] && continue
  out="$dest/$path"
  if [ -f "$out" ] && check "$sha" "$out"; then continue; fi
  fetch "$ansur_base/$(basename "$path")" "$out" || { bad=1; continue; }
  check "$sha" "$out" || { echo "sha256 mismatch: $path" >&2; bad=1; }
done < "$here/survey.sha256"

while read -r sha path; do
  [ -z "$sha" ] && continue
  out="$dest/$path"
  if [ -f "$out" ] && check "$sha" "$out"; then continue; fi
  fetch "$cdc_base/$(basename "$path")" "$out" || { bad=1; continue; }
  check "$sha" "$out" || { echo "sha256 mismatch: $path" >&2; bad=1; }
done < "$here/growth.sha256"

if [ "$bad" -ne 0 ]; then
  echo "FAIL: some assets are missing or corrupt" >&2
  exit 1
fi
n_mh=$(grep -c . "$here/assets.sha256")
n_sv=$(grep -c . "$here/survey.sha256")
n_gr=$(grep -c . "$here/growth.sha256")
echo "OK $n_mh MakeHuman files in $mh, $n_sv survey files in $dest/ansur2, $n_gr growth tables in $dest/cdc2000"
echo "export FORMA_FIGURE_ASSETS=$dest"
