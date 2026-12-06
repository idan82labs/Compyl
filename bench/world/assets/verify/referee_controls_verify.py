#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Claim 9: eight defective rooms written by the verifier, judged by the builder's
`referee.py` (unchanged). Reuses the builder's box room (`referee_controls.base_room`,
`furnish`, `box`) so only the planted defect differs from its positive control.

    python referee_controls_verify.py --out DIR
"""
import argparse, json, math, os, sys
import bpy
from mathutils import Euler

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import referee  # noqa: E402
import referee_controls as rc  # noqa: E402

KINDS = ("penetrations", "floating", "tipping", "door_blocked", "unreachable", "count_fail", "scale_errors")


def mine(name):
    rc.base_room()
    if name == "box_inside_cabinet":      # a crate entirely inside a closed cabinet: no surface crossing
        rc.furnish()
        rc.box("cabinet", (1.2, 1.4, 0.0), (1.9, 1.95, 1.0))
        rc.box("crate", (1.3, 1.5, 0.2), (1.6, 1.8, 0.5))
        return (False, "penetrations")
    if name == "desk_into_wall":          # desk pushed 5 cm into wall_n
        rc.box("desk", (-0.6, 1.45, 0.0), (0.6, 2.05, 0.75))
        rc.box("chair", (-0.25, 0.65, 0.0), (0.25, 1.15, 0.9))
        rc.box("mug_1", (0.1, 1.6, 0.75), (0.18, 1.68, 0.85))
        return (False, "penetrations")
    if name == "chair_sunk_in_floor":     # chair 3 cm below the floor
        rc.box("desk", (-0.6, 1.4, 0.0), (0.6, 2.0, 0.75))
        rc.box("chair", (-0.25, 0.65, -0.03), (0.25, 1.15, 0.87))
        rc.box("mug_1", (0.1, 1.6, 0.75), (0.18, 1.68, 0.85))
        return (False, "penetrations")
    if name == "mug_over_edge":           # mug 70 % past the desk edge (COM unsupported)
        rc.box("desk", (-0.6, 1.4, 0.0), (0.6, 2.0, 0.75))
        rc.box("chair", (-0.25, 0.65, 0.0), (0.25, 1.15, 0.9))
        rc.box("mug_1", (0.544, 1.6, 0.75), (0.624, 1.68, 0.85))
        return (False, "tipping")
    if name == "rod_through_desk_top":    # thin rod crossing the desk top: no vertex inside the desk
        rc.furnish()
        rc.box("lamp", (-0.9, 1.69, 0.70), (0.9, 1.71, 0.72), rot=None)
        ob = bpy.data.objects["lamp"]
        ob.rotation_euler = Euler((0.0, math.radians(1.5), 0.0))
        rc.box("lamp_base", (-0.95, 1.65, 0.0), (-0.85, 1.75, 0.69))
        return (False, "penetrations")
    if name == "narrow_walkway":          # cabinets leave a 0.45 m gap (brief asks 0.6 m)
        rc.furnish()
        rc.box("cabinet_1", (-2.0, 0.0, 0.0), (-0.225, 0.4, 1.0))
        rc.box("cabinet_2", (0.225, 0.0, 0.0), (2.0, 0.4, 1.0))
        return (False, "unreachable")
    if name == "mug_floating_on_desk":    # mug 10 mm above the desk top
        rc.box("desk", (-0.6, 1.4, 0.0), (0.6, 2.0, 0.75))
        rc.box("chair", (-0.25, 0.65, 0.0), (0.25, 1.15, 0.9))
        rc.box("mug_1", (0.1, 1.6, 0.76), (0.18, 1.68, 0.86))
        return (False, "floating")
    if name == "shelf_over_door_at_1_9m":  # a wall shelf hanging into the door zone at 1.9 m
        rc.furnish()
        rc.box("shelf", (-0.4, -2.0, 1.88), (0.4, -1.75, 1.9))  # wall-mounted, no post
        return (False, "door_blocked")
    raise SystemExit(name)


NAMES = ["box_inside_cabinet", "desk_into_wall", "chair_sunk_in_floor", "mug_over_edge",
         "rod_through_desk_top", "narrow_walkway", "mug_floating_on_desk", "shelf_over_door_at_1_9m"]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    brief = dict(rc.BRIEF)
    brief["sizes"] = dict(rc.BRIEF["sizes"], cabinet={"dim": "height", "lo": 0.4, "hi": 2.4},
                          crate={"dim": "max", "lo": 0.1, "hi": 1.5}, lamp={"dim": "height", "lo": 0.0, "hi": 9},
                          shelf={"dim": "max", "lo": 0.1, "hi": 2.0})
    out = []
    for n in NAMES:
        valid, kind = mine(n)
        rep = referee.referee(brief)
        flagged = [k for k in KINDS if rep[k]]
        out.append({"control": n, "expected_kind": kind, "valid": rep["valid"], "flagged": flagged,
                    "detected": (not rep["valid"]) and kind in flagged,
                    "detail": {k: rep[k] for k in flagged}})
        print(json.dumps(out[-1])[:400], flush=True)
    json.dump(out, open(os.path.join(a.out, "referee_controls_verify.json"), "w"), indent=1)
    print("detected", sum(x["detected"] for x in out), "/", len(out))


if __name__ == "__main__":
    main()
