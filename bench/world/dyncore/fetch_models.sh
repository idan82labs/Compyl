#!/usr/bin/env bash
# Fetch the gate and held-out models at pinned revisions and verify the model files by sha256.
#
#   bench/world/dyncore/fetch_models.sh DEST
#
# DEST/menagerie : mujoco_menagerie at MENAGERIE_COMMIT (sparse: the robots below, with assets,
#                  which MuJoCo needs to compile the oracle models)
# DEST/mujoco    : the MuJoCo repository at tag 4.1.0 (sparse: model/humanoid)
# The test URDF lives in this directory (models/test_arm.urdf) and needs no download.
set -euo pipefail
DEST=${1:?usage: fetch_models.sh DEST}
MENAGERIE_COMMIT=526cc497b73413ecd990200b926be9357c6e6b26
MUJOCO_COMMIT=86d5b4407bb22242dfed458c1be8d7e0997ed492 # tag 4.1.0
ROBOTS="agility_cassie anybotics_anymal_c franka_emika_panda unitree_g1 unitree_go2 \
        unitree_h1 boston_dynamics_spot kuka_iiwa_14 universal_robots_ur5e shadow_hand"

mkdir -p "$DEST"
cd "$DEST"
if [ ! -d menagerie ]; then
  git clone --filter=blob:none --no-checkout https://github.com/google-deepmind/mujoco_menagerie.git menagerie
fi
git -C menagerie sparse-checkout set $ROBOTS
git -C menagerie checkout -q "$MENAGERIE_COMMIT"
if [ ! -d mujoco ]; then
  git clone --filter=blob:none --no-checkout https://github.com/google-deepmind/mujoco.git mujoco
fi
git -C mujoco sparse-checkout set model/humanoid
git -C mujoco checkout -q "$MUJOCO_COMMIT"

sha256sum -c - <<'SUMS'
acc9167550bf20580717a551467e6e8d0d03d1916d24bbe4b734ce11afb99406  mujoco/model/humanoid/humanoid.xml
106adfe8ad759da081d4eaef3a34fc28d6c4c99f3c7f4a385decbac402a51489  menagerie/unitree_g1/g1.xml
50adb09a4365293e2acdaf2010ae35a82b0f09fea18ae51806fef91e310ed04a  menagerie/unitree_go2/go2.xml
c047a49f3c770ff2393e2a74f7e0fbd9d99080a305407254f8ff53ac053cde3b  menagerie/franka_emika_panda/panda.xml
ff3ac0a60c8d132e57fcb2afbb5b1210e36ab1341f28e3d86f891aefe0477a64  menagerie/anybotics_anymal_c/anymal_c.xml
ee650a1f643b3aaee11f8ee31e4abf4765d2488f9e5d7bf4dc2c59b5aab0ddcd  menagerie/agility_cassie/cassie.xml
2a39649d2f9a9016d9bab321dd003979f5a1ca52f341490d35fbffd6d53d05a8  menagerie/unitree_h1/h1.xml
8bf1a321f1f88d5f3f8bfc3d30db75d198d6e0da8b101bdbce3eccb39240d495  menagerie/boston_dynamics_spot/spot.xml
14f76300c04ebb55765f47819a68b1243c0122903727b3de6de2317c2f62b517  menagerie/kuka_iiwa_14/iiwa14.xml
2311486b7d013caa5db76d0abe46b5b235642c7baf3b91fbb7dbd93048774fa5  menagerie/universal_robots_ur5e/ur5e.xml
ac14d09dd12b62c3ca62233d0ac646101cc718146dda76e26d0b993a91abf399  menagerie/shadow_hand/right_hand.xml
SUMS
