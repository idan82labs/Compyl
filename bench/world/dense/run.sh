#!/usr/bin/env bash
# T36: export the three seeded scenes, run ours (flat, two-level, two-level + LOD) and Cycles
# CPU on the same exports, one process per run, sequentially (the machine must be idle).
#
#   bench/world/dense/run.sh <work_dir> [scene ...]
#
# Needs: a release build of dense-bench (cargo build --release in this directory) and
# FORMA_BLENDER_PY = a Python with bpy (Blender as a module). Results: <work_dir>/results.jsonl,
# images under <work_dir>/img. Run from any directory outside the repository.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
work="${1:?work dir}"
shift || true
scenes=("$@")
[ ${#scenes[@]} -eq 0 ] && scenes=(machine warehouse street)
bin="$here/target/release/dense-bench"
py="${FORMA_BLENDER_PY:?set FORMA_BLENDER_PY to a Python with bpy}"
mkdir -p "$work/img"
cd "$work"
common=(--spp 16 --bounces 4 --frames 100 --anim-spp 1 --ref-spp 1024)
for s in "${scenes[@]}"; do
  "$bin" export "$s" "$work/exp_$s" --frames 100 >/dev/null
  for mode in flat two lod; do
    extra=()
    [ "$mode" = lod ] && extra=(--lod-eval)
    "$bin" ours "$work/exp_$s" --mode "$mode" "${common[@]}" "${extra[@]}" \
      --img "$work/img/${s}_${mode}" --out "$work/results.jsonl" \
      | sed "s/^{/{\"scene\":\"$s\",/" >> "$work/results_ours_$s.jsonl"
  done
  "$py" "$here/cycles_dense.py" "$work/exp_$s" "$work/results_cycles_$s.jsonl" "${common[@]}" \
    --img "$work/img/${s}_cycles" > "$work/cycles_$s.log" 2>&1
done
echo done
