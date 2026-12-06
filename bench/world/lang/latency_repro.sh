#!/usr/bin/env bash
# One command: latency of a one-node edit at 10^2..10^5 things (apartments, seed 31, 60 edits
# per size), through lang (with its phases: lower+apply, refresh+findings, reply) and through
# the graph session alone on the same edits. The growth is in refresh+findings (the graph memo
# layer re-deriving ~20 nodes), not in lang. Usage: bench/world/lang/latency_repro.sh [MAX]
set -euo pipefail
cd "$(dirname "$0")/../../.."
export CARGO_PROFILE_RELEASE_DEBUG=0
MAX="${1:-100000}"
cargo build -q --release -p forma-world --example lang_bench
echo "## through lang"
./target/release/examples/lang_bench latency --max "$MAX"
echo
echo "## graph session only"
./target/release/examples/lang_bench latency-graph --max "$MAX"
