#!/usr/bin/env bash
# Material corpus (deliverable 6): Cycles at two seeds (reference + noise floor) and the engine
# through the bridge (studio_bench), then per-material metrics and contact sheets.
#   FORMA_BLENDER_PY=... FLIP_PY=... BENCH=studio_bench SCENES=dir OUT=dir SPP=1024 run_corpus.sh [scene...]
# SCENES holds the .blend + .json written by corpus.py. Every timing is logged with the load.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
PY=${FORMA_BLENDER_PY:?}
FPY=${FLIP_PY:?}
BENCH=${BENCH:?studio_bench binary}
SCENES=${SCENES:?}
OUT=${OUT:?}
SPP=${SPP:-1024}
NAMES=("$@")
[[ ${#NAMES[@]} -gt 0 ]] || NAMES=(sweep_hdri sweep_area cc0_hdri)
for s in "${NAMES[@]}"; do
  D=$OUT/$s
  mkdir -p "$D"
  B=$SCENES/$s.blend
  if [[ ! -f $D/cycles_seed2.exr ]]; then
    printf '{"blend": "%s", "frame": 1, "out_dir": "%s", "percentage": 100, "samples": %s, "seed": 1, "configs": [["cycles", []]]}' "$B" "$D" "$SPP" > "$D/req1.json"
    printf '{"blend": "%s", "frame": 1, "out_dir": "%s", "percentage": 100, "samples": %s, "seed": 2, "configs": [["cycles_seed2", []]]}' "$B" "$D" "$SPP" > "$D/req2.json"
    (cd "$HERE" && "$PY" -I cycles_toggle.py "$D/req1.json" && "$PY" -I cycles_toggle.py "$D/req2.json") 2>&1 | grep -E "^cycles|Error|error" || true
  fi
  echo "engine $s start load $(cut -d' ' -f1 /proc/loadavg)"
  "$BENCH" engine --blend "$B" --frame 1 --pct 100 --spp "$SPP" --denoise none --reps 1 --tag engine --out "$D/engine" 2>&1 | grep -E "^engine|panic|rror" || true
  echo "engine $s end load $(cut -d' ' -f1 /proc/loadavg)"
  "$FPY" -I "$HERE/corpus_cmp.py" "$SCENES/$s.json" "$D/engine/engine_${SPP}_raw.exr" "$D/cycles.exr" \
    --floor "$D/cycles_seed2.exr" --json "$D/cmp.json" --sheet "$D/sheet.png" --scale 2 | tail -1
done
