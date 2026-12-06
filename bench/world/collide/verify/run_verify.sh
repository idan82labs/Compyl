#!/usr/bin/env bash
# Reproduce the red-team verification of forma-collide (docs/world/evidence/collide/VERIFY.md).
#
#   bench/world/collide/verify/run_verify.sh VENV SCRATCH
#
# VENV: python venv with `pip install mujoco==4.1.0 numpy scipy mpmath`; SCRATCH: a directory
# outside the repository. Run the track's own gates first (bench/world/collide/run_gates.sh VENV
# SCRATCH): this script reuses its fetched models and oracle files under SCRATCH/out.
set -euo pipefail
VENV=${1:?usage: run_verify.sh VENV SCRATCH}
S=${2:?usage: run_verify.sh VENV SCRATCH}
V=$(cd "$(dirname "$0")" && pwd)
P="$VENV/bin/python -I"
export CARGO_PROFILE_RELEASE_DEBUG=0 CARGO_INCREMENTAL=0
(cd "$V" && cargo build --release)
CV="$V/target/release/collide-verify"
mkdir -p "$S/verify" && cd "$S/verify"

echo "== failing tests (defects; these fail at 2ff12a2)"
(cd "$V" && cargo test --release || true)

echo "== claim 1: candidate pairs on independent random scenes"
$P "$V/py/scenes.py" gen 300 2026 scenes
pass=0; fail=0
for i in $(seq 0 299); do
  $P "$V/py/scenes.py" mj scenes/s$i.xml scenes/s$i.mj
  "$CV" pairs scenes/s$i.xml "$(cat scenes/s$i.flags)" > scenes/s$i.ours
  if diff <(sort scenes/s$i.mj) <(sort scenes/s$i.ours) > /dev/null; then pass=$((pass+1)); else fail=$((fail+1)); fi
done
echo "scenes: $pass pass, $fail fail"

echo "== claim 2: 40-digit closed forms, degenerate regimes"
$P "$V/py/closed.py" gen 1000 7 cl0.poses
$P "$V/py/closed.py" exact cl0.poses cl0.exact
$P "$V/py/closed.py" touch cl0.poses cl0.exact cl.poses
$P "$V/py/closed.py" exact cl.poses cl.exact
"$CV" narrow cl.poses > cl.ours
$P "$V/py/analyze.py" cl.poses cl.ours cl.exact

echo "== claim 3: analytic colliders vs MuJoCo near feature switches"
$P "$V/py/analytic.py" gen 1000 31 an.poses
$P "$V/py/mjpose.py" an.poses an_mj
"$CV" narrow an_mj.poses > an.ours
$P "$V/py/analytic.py" compare an_mj an.ours an.poses.regime

echo "== claim 4: MuJoCo settings vs the certified referee (the track's own poses)"
for t in ellipsoid-ellipsoid sphere-ellipsoid capsule-ellipsoid capsule-cylinder ellipsoid-cylinder ellipsoid-box cylinder-cylinder cylinder-box; do
  $P "$V/py/dat2rec.py" "$S/out/pairs/$t.dat" c4_$t.poses
  $P "$V/py/mjpose.py" c4_$t.poses c4_$t.s0
  $P "$V/py/mjpose.py" c4_$t.poses c4_$t.s4 ccd_iterations=1000
  $P "$V/py/mjpose.py" c4_$t.poses c4_$t.s1 ccd_tolerance=1e-12 ccd_iterations=1000
  "$CV" referee c4_$t.s0.poses 1e-10 1000000 > c4_$t.ref
  "$CV" narrow c4_$t.s0.poses > c4_$t.ours
  echo "=== $t"; $P "$V/py/claim4.py" c4_$t.ref c4_$t.ours "c4_$t.s0:default" "c4_$t.s4:tol 1e-6, 1000 it" "c4_$t.s1:tol 1e-12, 1000 it"
done
echo "== claim 4: certificate fuzz, 2 x 50,000 pairs"
"$CV" fuzz 50000 11 fuzz11_bad.txt | tail -1
"$CV" fuzz 50000 12 fuzz12_bad.txt | tail -1

echo "== claim 5: resting contacts (centre of pressure, support polygon)"
$P "$V/py/claim5.py" gen 150 5 c5.poses
$P "$V/py/mjpose.py" c5.poses c5_mj
"$CV" narrow c5_mj.poses > c5.ours
$P "$V/py/claim5.py" eval c5_mj c5.ours c5.poses.kind

echo "== claim 7: parameter mixing, extreme values"
$P "$V/py/mixing.py" 2000 99 mix "$CV"

echo "== claim 8: rays and time of impact"
$P "$V/py/rays.py" 3000 3 rays "$CV"
"$CV" toi

echo "== claims 9-10: allocations, determinism, loaders"
M="$S/models/menagerie"
for x in "$M/unitree_g1/_collide_scene_g1.xml" "$M/franka_emika_panda/_collide_scene_panda.xml" "$M/boston_dynamics_spot/_collide_scene_spot.xml"; do
  "$CV" alloc "$x" 100 5
  "$CV" dump "$x" 30 9
done
(cd "$V" && cargo build && target/debug/collide-verify dump "$M/unitree_g1/_collide_scene_g1.xml" 30 9)
