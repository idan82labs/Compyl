#!/usr/bin/env bash
# Regenerates every number and image in docs/world/evidence/studio/ (T8 speed, T11 renderer):
# the engine (forma-studio / forma-render) against Cycles on World-Bench scenes pulled through
# the bridge from real .blend files.
#
#   FORMA_BLENDER_PY=/path/to/python-with-bpy [OIDN_DIR=...] bench/world/render/run_speed.sh
#
# Env: FORMA_BLENDER_PY (required), OIDN_DIR (a directory with lib/libOpenImageDenoise.so;
# Blender's bpy wheel ships one: link bpy/lib/libOpenImageDenoise.so.2 as
# $OIDN_DIR/lib/libOpenImageDenoise.so; without it the engine's denoised curve is skipped),
# CARGO_TARGET_DIR (honoured), OUT (work dir, default /tmp/forma-studio-bench), REPS (3), PCT (resolution %, 50),
# RESUME (set: skip scenes already measured), REF_SPP (reference samples, 1024), SPP ("1,4,16,64,256"), SIDE_SPP (64), FLIP_PY (a Python
# with numpy, OpenEXR and flip-evaluator; default: a venv made under $OUT with pip).
#
# Cycles is measured three ways: "fixed" (fixed samples, no adaptive sampling, no denoiser:
# the raw convergence curve), "tuned" (as a competent user sets a final: adaptive sampling at
# a noise threshold, light tree, CPU path guiding, OIDN with albedo + normal and the Accurate
# prefilter) and "default" (Blender's factory final settings: 4096 max samples, adaptive
# 0.01, light tree, OIDN, no guiding).
#
# Every timing is repeated REPS times and reported as the median with the 1-minute load
# average at each run; a number taken above load 4 is labelled provisional.
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
PY=${FORMA_BLENDER_PY:?set FORMA_BLENDER_PY to a Python with bpy}
OUT=${OUT:-/tmp/forma-studio-bench}
REPS=${REPS:-3}
PCT=${PCT:-50}
REF_SPP=${REF_SPP:-1024}
SPP=${SPP:-1,4,16,64,256}
SIDE_SPP=${SIDE_SPP:-64}
EVID=$ROOT/docs/world/evidence/studio
mkdir -p "$OUT" "$EVID"

if [[ -z "${FLIP_PY:-}" ]]; then
  if [[ ! -x "$OUT/flipenv/bin/python" ]]; then
    python3 -m venv "$OUT/flipenv"
    "$OUT/flipenv/bin/pip" install -q numpy OpenEXR flip-evaluator
  fi
  FLIP_PY=$OUT/flipenv/bin/python
fi

FEAT=()
if [[ -n "${OIDN_DIR:-}" ]]; then
  FEAT=(--features oidn)
  OIDN_REAL=$(dirname "$(readlink -f "$OIDN_DIR/lib/libOpenImageDenoise.so")")
  export LD_LIBRARY_PATH="$OIDN_DIR/lib:$OIDN_REAL:${LD_LIBRARY_PATH:-}"
fi
cd "$ROOT"
cargo build --release -p forma-studio "${FEAT[@]}" --bin forma-studio --example studio_bench
BIN=${CARGO_TARGET_DIR:-$ROOT/target}/release
BENCH=$BIN/examples/studio_bench
export FORMA_STUDIO_BIN=$BIN/forma-studio
"$BIN/forma-studio" doctor --json > "$OUT/doctor.json"
"$BIN/forma-studio" doctor > "$OUT/doctor.txt"

# Scenes: the mixamo rig, three scenarios, and S7 turned into an interior with area lights.
if [[ ! -f "$OUT/scenes/S7_interior/scene.blend" ]]; then
  (cd bench/world
   "$PY" rigs/build_rig.py --style mixamo --out "$OUT/rigs"
   for s in S1_flat_walk S9_push_crate S7_reach_cup; do
     "$PY" scenarios/build.py --scenario "$s" --rig mixamo --seed 0 \
       --rigs-dir "$OUT/rigs" --out "$OUT/scenes"
   done
   "$PY" render/interior.py --blend "$OUT/scenes/S7_reach_cup__mixamo__s0/scene.blend" \
     --out "$OUT/scenes/S7_interior/scene.blend")
fi
SCENES=(S1_flat_walk__mixamo__s0 S9_push_crate__mixamo__s0 S7_interior)
FRAME=1

ref() { # ref NAME JSON
  printf '%s' "$2" > "$OUT/$1.req.json"
  "$PY" -I blender/tests/studio_ref.py "$OUT/$1.req.json"
}

RUNS='[{"tag": "fixed_1", "samples": 1}, {"tag": "fixed_4", "samples": 4},
  {"tag": "fixed_16", "samples": 16}, {"tag": "fixed_64", "samples": 64},
  {"tag": "fixed_256", "samples": 256},
  {"tag": "tuned_0.1", "samples": 4096, "adaptive": 0.1, "guiding": true, "denoise": true},
  {"tag": "tuned_0.03", "samples": 4096, "adaptive": 0.03, "guiding": true, "denoise": true},
  {"tag": "tuned_0.01", "samples": 4096, "adaptive": 0.01, "guiding": true, "denoise": true},
  {"tag": "default", "samples": 4096, "adaptive": 0.01, "denoise": true}]'

for sc in "${SCENES[@]}"; do
  B=$OUT/scenes/$sc/scene.blend
  D=$OUT/$sc
  mkdir -p "$D"
  if [[ -n "${RESUME:-}" && -f "$D/metrics_flip.json" ]]; then continue; fi
  echo "== $sc (load $(cut -d' ' -f1 /proc/loadavg))"
  [[ -f "$D/ref.exr" ]] || ref "$sc.ref" "{\"job\": \"cycles\", \"blend\": \"$B\", \"frame\": $FRAME,
    \"out\": \"$D/ref.exr\", \"samples\": $REF_SPP, \"percentage\": $PCT, \"seed\": 7}"
  ref "$sc.configs" "{\"job\": \"configs\", \"blend\": \"$B\", \"frame\": $FRAME,
    \"out_dir\": \"$D\", \"runs\": $RUNS, \"reps\": $REPS, \"percentage\": $PCT}"
  [[ -f "$D/engine_${REF_SPP}_raw.exr" ]] || "$BENCH" engine --blend "$B" --frame $FRAME \
    --pct "$PCT" --spp "$REF_SPP" --denoise none --reps 1 --tag own_ref --out "$D"
  "$BENCH" engine --blend "$B" --frame $FRAME --pct "$PCT" --spp "$SPP" --denoise none \
    --reps "$REPS" --out "$D"
  if [[ -n "${OIDN_DIR:-}" ]]; then
    "$BENCH" engine --blend "$B" --frame $FRAME --pct "$PCT" --spp "$SPP" --denoise oidn \
      --reps "$REPS" --out "$D"
  fi
  TESTS=("$D"/engine_*.exr "$D"/cycles_*.exr)
  "$BENCH" compare --ref "$D/ref.exr" --out "$D/metrics.json" "${TESTS[@]}"
  (cd / && "$FLIP_PY" -I "$ROOT/bench/world/render/flip_metrics.py" --out "$D/metrics_flip.json" \
    --ref "cycles=$D/ref.exr" --ref "engine=$D/engine_${REF_SPP}_raw.exr" "${TESTS[@]}")
  "$BENCH" side --ours "$D/engine_${SIDE_SPP}_raw.exr" --ref "$D/ref.exr" \
    --out "$EVID/${sc%%__*}_engine${SIDE_SPP}_vs_cycles${REF_SPP}.png"
  if [[ -f "$D/engine_${SIDE_SPP}_dn.exr" ]]; then
    "$BENCH" side --ours "$D/engine_${SIDE_SPP}_dn.exr" --ref "$D/ref.exr" \
      --out "$EVID/${sc%%__*}_engine${SIDE_SPP}oidn_vs_cycles${REF_SPP}.png"
  fi
done

# Where the time goes, cold and resident: Blender (interpreter, import bpy, .blend load,
# sync + BVH, render) and the engine (process, worker + .blend + ingest, pull, BVH, render),
# plus the engine's label passes at 720p.
P=$OUT/scenes/S7_interior/scene.blend
mkdir -p "$OUT/phases"
for k in $(seq 1 "$REPS"); do
  ref "phases_$k" "{\"job\": \"phases\", \"blend\": \"$P\", \"frame\": $FRAME,
    \"out_dir\": \"$OUT/phases/blender_$k\", \"spawn_t\": $(date +%s.%N), \"samples\": 16,
    \"width\": 320, \"denoise\": true}"
done
"$BENCH" phases --blend "$OUT/scenes/S7_interior/scene.blend" --frame $FRAME --reps "$REPS" \
  --out "$OUT/phases"

# Proof-tier latency through the tool (cold process / warm session), engine and Blender.
for rd in engine blender; do
  "$BENCH" proof --blend "$OUT/scenes/S7_interior/scene.blend" --renderer $rd --reps "$REPS" \
    --out "$OUT/proof"
done

# Clip: 24 frames of a baked walk. Engine: BVH refit between frames vs a rebuild per frame.
# Cycles: the same baked clip with and without Persistent Data.
"$BENCH" clip --blend "$OUT/scenes/S1_flat_walk__mixamo__s0/scene.blend" --frames 1-24 \
  --pct "$PCT" --spp 16 --reps "$REPS" --out "$OUT/clip" \
  --act "CharacterRig: walk(to=goal_marker) force"
for pd in false true; do
  ref "clip_$pd" "{\"job\": \"clip\", \"blend\": \"$OUT/clip/clip_job/session/work.blend\",
    \"frames\": [1, 24], \"out_dir\": \"$OUT/clip\", \"samples\": 16, \"percentage\": $PCT,
    \"persistent\": $pd}"
done

"$PY" -I bench/world/render/studio_report.py --work "$OUT" --evidence "$EVID" \
  --ref-spp "$REF_SPP" --side-spp "$SIDE_SPP" --scenes "${SCENES[@]}"
echo "wrote $EVID/RESULTS.md"
