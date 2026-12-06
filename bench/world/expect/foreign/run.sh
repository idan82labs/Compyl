#!/usr/bin/env bash
# Scripted set-query reference on the foreign development split: for every world, the four
# set questions (expect_bench foreign), the claims they give, and the author's scorer on them
# (detection only: the result world is the given world, unedited).
#   bench/world/expect/foreign/run.sh FOREIGN_DIR EXPECT_BENCH_BIN OUT_DIR
set -euo pipefail
src=$1; bin=$2; out=$3
mkdir -p "$out"
for w in "$src"/worlds/*.json; do
  case "$w" in *.clean.json|*.truth.json) continue;; esac
  b=$(basename "$w" .json)
  stats=$("$bin" foreign "$w" "$out/$b.claims")
  sum=$(python3 -I "$src/scorer/score_heldout.py" --clean "${w%.json}.clean.json" \
        --truth "${w%.json}.truth.json" --result "$w" --claims "$out/$b.claims" \
        --json "$out/$b.score.json" --quiet)
  echo "$b $stats $sum"
done
