#!/usr/bin/env bash
# soft2 baselines: our solver and Blender's cloth on the same scenes, scored by the same referee.
#
#   FORMA_BLENDER_PY=<venv>/bin/python bench/world/soft2/run_baselines.sh <scratch-dir>
#
# Writes OBJ frame sequences and logs under <scratch-dir> (outside the repository) and a summary
# to bench/world/soft2/results/baselines.txt. Blender runs from the scratch directory.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/../../.." && pwd)"
OUT="${1:?scratch directory}"
PY="${FORMA_BLENDER_PY:?set FORMA_BLENDER_PY to a Python with bpy}"
mkdir -p "$OUT"
cd "$REPO"
cargo build --release -p forma-soft --example referee >/dev/null 2>&1
cargo build --release -p forma-soft >/dev/null 2>&1
BENCH="$REPO/target/release/soft2-bench"
REF="$REPO/target/release/examples/referee"
SUM="$REPO/bench/world/soft2/results/baselines.txt"
{
  echo "# soft2 baselines $(date -u +%FT%TZ); $(nproc) cores; load before: $(cut -d' ' -f1-3 /proc/loadavg)"
  # scene  n  frames
  for spec in "drape_sphere 61 120" "drape_box 61 180" "tablecloth 73 120" "flag 31 120" "stack 31 120"; do
    set -- $spec
    sc=$1; n=$2; fr=$3
    echo "## $sc n=$n frames=$fr"
    "$BENCH" "$sc" --n "$n" --frames "$fr" --quiet --obj "$OUT/ours_$sc" | grep -E "summary|profile"
    "$REF" "$sc" "$OUT/ours_$sc" | tail -1
    (cd "$OUT" && "$PY" "$REPO/bench/world/soft2/blender_cloth.py" --scene "$sc" --n "$n" \
        --frames "$fr" --quality 5 --out "$OUT/blender5_$sc" 2>/dev/null | tail -1)
    "$REF" "$sc" "$OUT/blender5_$sc" | tail -1
  done
  echo "## speed at 20k vertices: drape_sphere n=141 (self-collision on)"
  "$BENCH" drape_sphere --n 141 --frames 30 --quiet | grep -E "summary|profile"
  "$BENCH" drape_sphere --n 141 --frames 30 --quiet --no-self | grep -E "summary|profile"
  for q in 5 15; do
    (cd "$OUT" && "$PY" "$REPO/bench/world/soft2/blender_cloth.py" --scene drape_sphere --n 141 \
        --frames 30 --quality $q --out "$OUT/blender${q}_ds141" 2>/dev/null | tail -1)
    "$REF" drape_sphere "$OUT/blender${q}_ds141" | tail -1
  done
  echo "# load after: $(cut -d' ' -f1-3 /proc/loadavg)"
} 2>&1 | tee "$SUM"
