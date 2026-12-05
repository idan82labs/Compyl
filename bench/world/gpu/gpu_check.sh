#!/usr/bin/env bash
# GPU check kit: run on a machine with a real GPU (macOS/Metal first; also Linux/Windows with an
# RTX card through Vulkan or DX12). It builds the engine's renderer with its GPU backend, records
# what the adapter supports, runs the CPU-vs-GPU agreement tests on the real adapter, and times
# CPU, GPU compute and GPU hardware ray queries on the built-in scenes.
#
#   usage: bench/world/gpu/gpu_check.sh [out_dir]        (run from the repository root)
#
# Needs: a Rust toolchain >= 1.90 (https://rustup.rs). Nothing is installed by this script and
# nothing leaves the machine. Output: <out_dir>/ (default gpu_report/) with one JSON or log per
# step and SUMMARY.txt. Send that folder back.
#
# Status: written on a machine without a GPU. Every step below has run only on a software
# adapter; real-hardware results are exactly what this kit is for.
set -u
OUT="${1:-gpu_report}"; mkdir -p "$OUT"
say() { printf '%s\n' "$*" | tee -a "$OUT/SUMMARY.txt"; }
: > "$OUT/SUMMARY.txt"

say "== machine"
{ uname -a
  if [ "$(uname)" = "Darwin" ]; then
    sw_vers; sysctl -n machdep.cpu.brand_string; sysctl -n hw.ncpu hw.memsize
    system_profiler SPDisplaysDataType 2>/dev/null | grep -E "Chipset|Metal|Cores|VRAM|Model"
    # model and chip only (no serial number or hardware id): the chassis size decides throttling
    system_profiler SPHardwareDataType 2>/dev/null | grep -E "Model Name|Model Identifier|Chip|Memory:"
    pmset -g 2>/dev/null | grep -iE "powermode|lowpowermode"; pmset -g batt 2>/dev/null | head -1
  else
    (command -v nvidia-smi >/dev/null && nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv) || true
    (command -v vulkaninfo >/dev/null && vulkaninfo --summary 2>/dev/null | head -40) || true
    nproc 2>/dev/null
  fi
  rustc --version; cargo --version
} > "$OUT/machine.txt" 2>&1
head -12 "$OUT/machine.txt" | tee -a "$OUT/SUMMARY.txt"

say "== build (release, gpu + hardware ray queries)"
if ! cargo build --release -p forma-render --features gpu,hw-rt > "$OUT/build.log" 2>&1; then
  say "BUILD FAILED - see $OUT/build.log"; tail -20 "$OUT/build.log"; exit 1
fi
BIN=target/release/forma-render
[ -x "$BIN" ] || BIN=target/release/forma-render.exe

say "== adapter report"
"$BIN" info > "$OUT/info.json" 2> "$OUT/info.err" || say "info failed - see $OUT/info.err"
grep -o '"name":"[^"]*"\|"api":"[^"]*"\|"device_type":"[^"]*"\|"ray_query":[a-z]*\|"software":[a-z]*\|"backend":"[^"]*"' "$OUT/info.json" | head -24 | tr '\n' ' ' | tee -a "$OUT/SUMMARY.txt"; echo

say "== agreement tests on the real adapter (CPU vs GPU, hardware vs software traversal)"
cargo test --release -p forma-render --features gpu,hw-rt --test gpu -- --nocapture --test-threads 1 \
  > "$OUT/tests_gpu.log" 2>&1
say "gpu tests exit $? : $(grep '^test result' "$OUT/tests_gpu.log" | tail -1)"
grep -E "^test .*(FAILED|ignored)|skipp|no adapter|software" "$OUT/tests_gpu.log" | head -12 | tee -a "$OUT/SUMMARY.txt"

say "== timings (1280x720, 64 samples, no denoise; milliseconds are in each JSON line)"
: > "$OUT/bench.jsonl"
for scene in cornell character area world; do
  for backend in cpu gpu gpu-ray-query; do
    for rep in 1 2 3; do
      line=$("$BIN" bench --scene "$scene" --backend "$backend" --size 1280x720 --spp 64 --frames 12 2>>"$OUT/bench.err" | head -1)
      [ -n "$line" ] && printf '{"scene":"%s","asked":"%s","rep":%s,"out":%s}\n' "$scene" "$backend" "$rep" "$line" >> "$OUT/bench.jsonl" \
                     || printf '{"scene":"%s","asked":"%s","rep":%s,"out":null}\n' "$scene" "$backend" "$rep" >> "$OUT/bench.jsonl"
    done
  done
done
say "bench lines: $(wc -l < "$OUT/bench.jsonl") (failures logged in $OUT/bench.err: $(wc -l < "$OUT/bench.err" 2>/dev/null || echo 0) lines)"

# Sustained load: a laptop may slow down as it heats. Same job repeated for SUSTAIN_S seconds
# (default 300; set SUSTAIN_S=0 to skip); the first and last lines are compared afterwards.
SUSTAIN_S="${SUSTAIN_S:-300}"
if [ "$SUSTAIN_S" -gt 0 ]; then
  say "== sustained load (${SUSTAIN_S}s, gpu backend, scene world)"
  : > "$OUT/sustained.jsonl"; t0=$(date +%s); n=0
  while [ $(( $(date +%s) - t0 )) -lt "$SUSTAIN_S" ]; do
    line=$("$BIN" bench --scene world --backend gpu --size 1280x720 --spp 64 --frames 12 2>>"$OUT/bench.err" | head -1)
    [ -n "$line" ] || { say "sustained run stopped: bench failed"; break; }
    printf '{"t":%s,"out":%s}\n' "$(( $(date +%s) - t0 ))" "$line" >> "$OUT/sustained.jsonl"; n=$((n+1))
  done
  say "sustained lines: $n"
fi

say "== one picture per backend (to compare by eye and by number)"
for backend in cpu gpu gpu-ray-query; do
  "$BIN" demo character --backend "$backend" --size 1280x720 --spp 256 --denoise none --out "$OUT/character_$backend" \
    > "$OUT/demo_$backend.json" 2> "$OUT/demo_$backend.err" || say "demo $backend failed - see $OUT/demo_$backend.err"
done
ls "$OUT" | tr '\n' ' ' | tee -a "$OUT/SUMMARY.txt"; echo
say "== done. Send back the folder: $OUT"
