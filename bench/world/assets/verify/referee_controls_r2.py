#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Round 2, claim 9: ten fresh rooms (one positive) for the rebuilt referee, aimed at its new
relation, enclosure and door-height checks, plus one fairness case (the positive room with
the chair's rotation applied to its mesh: same geometry, identity transform).

    python referee_controls_r2.py --out DIR
"""
import argparse, json, math, os, sys
import bpy
from mathutils import Matrix

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import referee  # noqa: E402
import referee_controls as rc  # noqa: E402

BRIEF = {
    "room": {"w": 4.0, "d": 4.0, "h": 2.6, "doors": [{"wall": "s", "offset": 0.0, "width": 0.9}]},
    "walkway_min": 0.6,
    "required": [{"role": "desk", "min": 1, "reachable": True}, {"role": "chair", "min": 1},
                 {"role": "mug", "min": 1}, {"role": "cabinet", "min": 1}, {"role": "bowl", "min": 1},
                 {"role": "fruit", "min": 1}],
    "sizes": {"desk": {"dim": "height", "lo": 0.62, "hi": 0.85}, "chair": {"dim": "height", "lo": 0.7, "hi": 1.25},
              "mug": {"dim": "max", "lo": 0.07, "hi": 0.18}, "cabinet": {"dim": "height", "lo": 0.4, "hi": 2.4},
              "bowl": {"dim": "max", "lo": 0.1, "hi": 0.4}, "fruit": {"dim": "max", "lo": 0.03, "hi": 0.3},
              "crate": {"dim": "max", "lo": 0.1, "hi": 1.5}, "shelf": {"dim": "max", "lo": 0.1, "hi": 2.0}},
    "relations": [{"type": "facing", "role": "chair", "target": "desk", "tol_deg": 60},
                  {"type": "near", "role": "chair", "target": "desk", "max": 0.5},
                  {"type": "on", "role": "mug", "target": "desk"},
                  {"type": "on", "role": "bowl", "target": "desk"},
                  {"type": "inside", "role": "fruit", "target": "bowl"},
                  {"type": "against_wall", "role": "cabinet", "max_gap": 0.05}],
}
KINDS = ("penetrations", "floating", "tipping", "door_blocked", "unreachable", "count_fail",
         "scale_errors", "enclosed", "relation_fail")


def boxc(name, c, s, rz=0.0, bake=False):
    me = bpy.data.meshes.new(name)
    hx, hy, hz = s[0] / 2, s[1] / 2, s[2] / 2
    vs = [(x, y, z) for z in (0, 2 * hz) for y in (-hy, hy) for x in (-hx, hx)]
    faces = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (1, 3, 7, 5), (3, 2, 6, 7), (2, 0, 4, 6)]
    me.from_pydata(vs, [], faces)
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    M = Matrix.Translation((c[0], c[1], c[2])) @ Matrix.Rotation(rz, 4, "Z")
    if bake:
        me.transform(M)
    else:
        ob.matrix_world = M
    return ob


def room(name):
    rc.base_room()
    chair_rz, bake = math.pi, False          # chair at y=0.9 faces +Y (front = local -Y)
    mug = (0.1, 1.6, 0.75); fruit = (-0.3, 1.7, 0.755); cab = (1.75, 0.0, 0.0)
    if name == "chair_facing_away":
        chair_rz = 0.0
    if name == "chair_rotation_baked":
        bake = True
    if name == "mug_on_floor":
        mug = (1.0, -0.5, 0.0)
    if name == "cabinet_20cm_off_wall":
        cab = (1.55, 0.0, 0.0)
    if name == "fruit_beside_bowl":
        fruit = (0.3, 1.7, 0.75)
    boxc("desk", (0, 1.7, 0), (1.2, 0.6, 0.75))
    boxc("chair", (0, 0.9, 0), (0.5, 0.5, 0.9), chair_rz, bake)
    mz = 0.748 if name == "mug_2mm_into_desk" else mug[2]
    ms = (0.3, 0.3, 0.3) if name == "mug_x3" else (0.08, 0.08, 0.1)
    boxc("mug_1", (mug[0], mug[1], mz), ms)
    boxc("bowl", (-0.3, 1.7, 0.75), (0.25, 0.25, 0.005))   # a flat tray-like bowl base
    boxc("fruit_1", fruit, (0.07, 0.07, 0.07))
    boxc("cabinet", cab, (0.5, 0.8, 1.0))
    if name == "shelf_1_95m_in_door_zone":
        boxc("shelf", (0.0, -1.875, 1.93), (0.8, 0.25, 0.02))
    if name == "crate_enclosed_in_cabinet":
        bpy.data.objects.remove(bpy.data.objects["cabinet"], do_unlink=True)
        boxc("cabinet", cab, (0.5, 0.8, 1.0))
        boxc("crate", (cab[0], cab[1], 0.2), (0.3, 0.3, 0.3))


EXPECT = {"positive": None, "chair_rotation_baked": None, "chair_facing_away": "relation_fail",
          "mug_on_floor": "relation_fail", "cabinet_20cm_off_wall": "relation_fail",
          "fruit_beside_bowl": "relation_fail", "mug_2mm_into_desk": "penetrations",
          "shelf_1_95m_in_door_zone": "door_blocked", "crate_enclosed_in_cabinet": "enclosed",
          "mug_x3": "scale_errors"}


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    out = []
    for n, kind in EXPECT.items():
        room(n)
        referee.MATS.clear()  # the referee caches matrices per name across calls
        rep = referee.referee(BRIEF)
        flagged = [k for k in KINDS if rep.get(k)]
        ok = rep["valid"] if kind is None else ((not rep["valid"]) and kind in flagged)
        out.append({"room": n, "expected": kind or "valid", "valid": rep["valid"], "flagged": flagged,
                    "correct": ok, "detail": {k: rep[k] for k in flagged}})
        print(json.dumps(out[-1])[:420], flush=True)
    json.dump(out, open(os.path.join(a.out, "referee_controls_r2.json"), "w"), indent=1)
    print("correct", sum(x["correct"] for x in out), "/", len(out))


if __name__ == "__main__":
    main()
