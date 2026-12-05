#!/usr/bin/env bash
# Rebuild every physics-referee result and figure from seeds. Deterministic: the scene
# generator, the engine (fixed seeds, single thread) and MuJoCo are all deterministic.
#   bench/world/physics/run_all.sh [t1|t2|t3|findings|all]
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../../.." && pwd)"
PY="${PY:-/tmp/claude-0/s/929233847937/scratchpad/work/baseline/venv/bin/python}"
RAW="${RAW:-/tmp/claude-0/s/929233847937/scratchpad/work/referee/raw}"
TRACK="${1:-all}"
BIN="$ROOT/target/release/examples/bench_physics"
mkdir -p "$RAW"

(cd "$ROOT" && cargo build --release -q -p forma-world --example bench_physics)
want() { [[ "$TRACK" == all || "$TRACK" == "$1" ]]; }

if want t1; then
  "$BIN" t1 --out "$RAW/t1.jsonl"
  (cd "$HERE" && "$PY" t1.py "$RAW/t1.jsonl")
fi
if want t2; then
  "$BIN" t2 --out "$RAW/t2.jsonl"
  "$BIN" t2 --no-sleep --out "$RAW/t2_nosleep.jsonl"   # diagnostic only, not gated
  (cd "$HERE" && "$PY" t2.py "$RAW/t2.jsonl" && "$PY" t2.py "$RAW/t2_nosleep.jsonl" --diagnostic nosleep)
fi
if want t3; then
  [[ -f "$RAW/t1.jsonl" ]] || "$BIN" t1 --out "$RAW/t1.jsonl"
  [[ -f "$RAW/t2.jsonl" ]] || "$BIN" t2 --out "$RAW/t2.jsonl"
  "$BIN" t3mass --out "$RAW/t3a.jsonl"
  "$BIN" t3stab --out "$RAW/t3b.jsonl"
  "$BIN" t3prov --out "$RAW/t3c.jsonl"
  (cd "$HERE" && "$PY" t3.py "$RAW/t3a.jsonl" "$RAW/t3b.jsonl" "$RAW/t3c.jsonl" "$RAW/t1.jsonl" "$RAW/t2.jsonl")
fi
if want findings; then
  "$BIN" repro-sleep --out "$RAW/repro_sleep.jsonl"
  "$BIN" repro-graze --out "$RAW/repro_graze.jsonl"
  for s in 11 16 17 43; do "$BIN" diag-ensemble --family 1 --seed "$s" --out "$RAW/diag_ensemble_$s.jsonl"; done
  (cd "$HERE" && "$PY" findings.py "$RAW")
fi
du -sh "$HERE/evidence" "$HERE/results"
