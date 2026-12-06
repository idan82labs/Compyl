#!/usr/bin/env bash
# Verifier: incremental re-check property tests, re-check cost and query scaling (track expect).
#   bench/world/expect/verify/incremental/run.sh OUT_DIR
set -uo pipefail
out=${1:-/tmp/verify_inc}; mkdir -p "$out"
export CARGO_PROFILE_DEV_DEBUG=0 CARGO_PROFILE_TEST_DEBUG=0 CARGO_PROFILE_RELEASE_DEBUG=0 CARGO_INCREMENTAL=0
cargo test --release -p forma-world --test expect_incremental -- --nocapture > "$out/builder_gate.txt" 2>&1
VERIFY_EDITS=400 cargo test --release -p forma-world --test expect_verify_incremental -- --nocapture --test-threads 1 > "$out/verify_incremental.txt" 2>&1
VERIFY_SIZES=100,1000,10000,100000 cargo test --release -p forma-world --test expect_verify_incremental verify_recheck_cost -- --nocapture > "$out/recheck_cost.txt" 2>&1
VERIFY_OUT="$out/q" VERIFY_SIZES=100,1000,10000,100000 cargo test --release -p forma-world --test expect_verify_scale -- --nocapture > "$out/query_scale.txt" 2>&1
cargo build --release -p forma-world --example expect_bench && target/release/examples/expect_bench scale 100000 > "$out/bench_scale.txt"
python3 "$(dirname "$0")/count_tokens.py" "$out/q" > "$out/tokens.txt"
grep -h "GATE\|VERIFY incremental\|SCALE\|test result" "$out"/*.txt
