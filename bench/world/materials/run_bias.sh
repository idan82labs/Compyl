#!/usr/bin/env bash
# Bias bisection (deliverable 0): every one-feature scene rendered by Cycles as saved (its
# defaults), by Cycles at a second seed (noise floor), by Cycles with the engine's former
# conventions ("enginelike": box 1 px, 16 bounces of every kind, no clamp, no filter glossy,
# Mix(Diffuse, GGX) instead of Principled), and by the engine through the bridge (studio_bench).
#   FORMA_BLENDER_PY=... BENCH=path/to/studio_bench OUT=dir SPP=1024 run_bias.sh [scene...]
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
PY=${FORMA_BLENDER_PY:?}
BENCH=${BENCH:?studio_bench binary}
OUT=${OUT:?}
SPP=${SPP:-1024}
TAG=${TAG:-engine}
SCENES=("$@")
[[ ${#SCENES[@]} -gt 0 ]] || SCENES=(plane_area plane_sun plane_point plane_point_soft plane_spot world_only glossy_sphere metal_rough corner area_tinted)
for s in "${SCENES[@]}"; do
  D=$OUT/$s
  B=$D/scene.blend
  if [[ -z "${ENGINE_ONLY:-}" ]]; then
    printf '{"blend": "%s", "frame": 1, "out_dir": "%s", "percentage": 100, "samples": %s, "seed": 1, "configs": [["cycles", []], ["enginelike", ["box","bounces16","noclamp","noblur","mix"]]]}' "$B" "$D" "$SPP" > "$D/req1.json"
    printf '{"blend": "%s", "frame": 1, "out_dir": "%s", "percentage": 100, "samples": %s, "seed": 2, "configs": [["cycles_seed2", []]]}' "$B" "$D" "$SPP" > "$D/req2.json"
    (cd "$HERE" && "$PY" -I cycles_toggle.py "$D/req1.json" && "$PY" -I cycles_toggle.py "$D/req2.json") 2>&1 | grep -E "^cycles|Error|error" || true
  fi
  "$BENCH" engine --blend "$B" --frame 1 --pct 100 --spp "$SPP" --denoise none --reps 1 --tag "$TAG" --out "$D/$TAG" 2>&1 | grep -E "^engine|panic|rror" || true
  echo "done $s load $(cut -d' ' -f1 /proc/loadavg)"
done
