#!/usr/bin/env bash
# Reproduce every forma-collide gate and timing table (bench/world/collide/RESULTS.md).
#
#   bench/world/collide/run_gates.sh VENV SCRATCH
#
# VENV    : a Python venv with `pip install mujoco==4.1.0 numpy scipy mpmath` (outside the repo)
# SCRATCH : a scratch directory outside the repository; models are fetched there and MuJoCo
#           runs only there.
set -euo pipefail
VENV=${1:?usage: run_gates.sh VENV SCRATCH}
S=${2:?usage: run_gates.sh VENV SCRATCH}
REPO=$(cd "$(dirname "$0")/../../.." && pwd)
P="$VENV/bin/python -I $REPO/bench/world/collide/oracle.py"
B="$REPO/target/release/examples/collide"
export CARGO_PROFILE_RELEASE_DEBUG=0 CARGO_INCREMENTAL=0
(cd "$REPO" && cargo build --release -p forma-collide --example collide)
mkdir -p "$S/out/scenes" "$S/out/pairs" "$S/out/robots" "$S/out/big"
[ -d "$S/models/menagerie" ] || bash "$REPO/bench/world/dyncore/fetch_models.sh" "$S/models"
"$REPO/bench/world/collide/build_timing.sh" "$VENV" "$S/mjtiming"
M="$S/models"
ROBOTS="mujoco/model/humanoid/humanoid.xml menagerie/unitree_g1/g1.xml menagerie/unitree_go2/go2.xml \
menagerie/anybotics_anymal_c/anymal_c.xml menagerie/franka_emika_panda/panda.xml \
menagerie/unitree_h1/h1.xml menagerie/boston_dynamics_spot/spot.xml"
ALL="$ROBOTS menagerie/agility_cassie/cassie.xml menagerie/shadow_hand/right_hand.xml \
menagerie/kuka_iiwa_14/iiwa14.xml menagerie/universal_robots_ur5e/ur5e.xml"

echo "== D2 candidate pairs: models"
cd "$S/out"
for x in $ALL; do n=$(basename "$x" .xml); $P probe "$M/$x" "$n.probe" > /dev/null; "$B" probe "$M/$x" "$n.probe"; done
echo "== D2 candidate pairs: 200 random scenes"
cd "$S/out/scenes"
pass=0; fail=0
for i in $(seq 0 199); do
  $P scene "$i" 1 "s$i.xml"; $P probe "s$i.xml" "s$i.probe" > /dev/null
  if "$B" probe "s$i.xml" "s$i.probe" > "s$i.txt"; then pass=$((pass+1)); else fail=$((fail+1)); cat "s$i.txt"; fi
done
echo "random scenes: $pass pass, $fail fail"

echo "== D4 contact parameter mixing (random parameters and options)"
cd "$S/out"
$P mixing 2000 5 mixing.dat
"$B" mixing mixing.dat || true

echo "== D4 closed forms (independent of any engine)"
"$B" closed 10000 1 || true

echo "== D4 pair types against MuJoCo (1,000 poses each) and the high-precision referee"
cd "$S/out/pairs"
T="plane sphere capsule ellipsoid cylinder box mesh"; i=0
for a in $T; do j=0; for b in $T; do
  if [ $j -ge $i ] && [ "$b" != plane ]; then
    $P pairs "$a" "$b" 1000 7 "$a-$b.dat" > /dev/null
    case "$a-$b" in plane-*|sphere-sphere|sphere-capsule|sphere-cylinder|sphere-box|capsule-capsule|capsule-box|box-box) ;;
      *) [ -f "$a-$b.dat.ref" ] || $P referee "$a-$b.dat" 100 "$a-$b.dat.ref" ;;
    esac
    "$B" pairs "$a-$b.dat" || true
  fi; j=$((j+1)); done; i=$((i+1)); done

echo "== S2-B wrench equivalence (shallow resting poses and the D4 pose sets) and temporal coherence"
mkdir -p "$S/out/shallow"; cd "$S/out/shallow"
for pr in plane-box plane-cylinder plane-capsule plane-mesh plane-ellipsoid box-box capsule-box sphere-box \
  cylinder-box box-mesh mesh-mesh cylinder-cylinder capsule-capsule ellipsoid-box; do
  $P pairs "${pr%-*}" "${pr#*-}" 300 21 "$pr.dat" 0.005 > /dev/null
  "$B" wrench "$pr.dat" || true
  "$B" wrench "$S/out/pairs/$pr.dat" || true
done
"$B" coherence 10000 || true

echo "== S2-C beyond the reference: CCD, height fields, SDFs, triangle meshes, decomposition"
"$B" ccd 10000 || true
"$B" hfield 4000 || true
"$B" sdf 2000 || true
"$B" trimesh 10000 || true
"$B" decompose || true

echo "== D4/D5 robots on a plane and four boxes (keyframes, qpos0, 200 random configurations)"
cd "$S/out/robots"
for x in $ROBOTS; do
  n=$(basename "$x" .xml); sc=$(dirname "$M/$x")/_collide_scene_$n.xml
  $P contacts "$M/$x" 200 11 "$n.contacts" floor > /dev/null
  $P meshes "$sc" "$n.meshes"
  "$B" robot "$sc" "$n.contacts" "$n.meshes" || true
  "$B" timing "$sc" "$n.contacts" "$n.meshes"
  COLLIDE_TOL=1e-9 "$B" timing "$sc" "$n.contacts" "$n.meshes" | tail -1 | sed 's/^/fast mode: /'
  "$S/mjtiming" "$sc" "$n.contacts" 7
done
echo "== S2-D batched G1 environments"
n=g1; sc=$(dirname "$M/menagerie/unitree_g1/g1.xml")/_collide_scene_$n.xml
"$B" batch "$sc" "$n.contacts" "$n.meshes" || true

echo "== D3/D5 large scenes of mixed primitives"
cd "$S/out/big"
for n in 1000 10000; do
  $P bigscene "$n" 3 "big$n.xml"; $P contacts "big$n.xml" 0 3 "big$n.contacts" > /dev/null; $P meshes "big$n.xml" "big$n.meshes"
  "$B" robot "big$n.xml" "big$n.contacts" "big$n.meshes" || true
  "$B" timing "big$n.xml" "big$n.contacts" "big$n.meshes"
  "$S/mjtiming" "big$n.xml" "big$n.contacts" 5
done
cat /proc/loadavg
