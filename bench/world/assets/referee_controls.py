#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Positive and negative controls for the room referee: small rooms built from boxes in
Blender, each with one planted defect (or none), checked by ``referee.py``. Every control
must produce exactly the expected verdict and finding kind.

    python referee_controls.py --out DIR
"""

import argparse
import json
import math
import os
import sys

import bpy
from mathutils import Euler

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import referee  # noqa: E402

BRIEF = {
    "room": {"w": 4.0, "d": 4.0, "h": 2.6, "doors": [{"wall": "s", "offset": 0.0, "width": 0.9}]},
    "walkway_min": 0.6,
    "required": [{"role": "desk", "min": 1, "reachable": True}, {"role": "chair", "min": 1}],
    "sizes": {"desk": {"dim": "height", "lo": 0.62, "hi": 0.85},
              "chair": {"dim": "height", "lo": 0.7, "hi": 1.25},
              "mug": {"dim": "max", "lo": 0.05, "hi": 0.45}},
}


def box(name, lo, hi, rot=None):
    me = bpy.data.meshes.new(name)
    vs = [(x, y, z) for z in (lo[2], hi[2]) for y in (lo[1], hi[1]) for x in (lo[0], hi[0])]
    faces = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (1, 3, 7, 5), (3, 2, 6, 7), (2, 0, 4, 6)]
    me.from_pydata(vs, [], faces)
    ob = bpy.data.objects.new(name, me)
    if rot is not None:
        ob.rotation_euler = Euler(rot)
    bpy.context.scene.collection.objects.link(ob)
    return ob


def base_room():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    box("floor", (-2.1, -2.1, -0.1), (2.1, 2.1, 0.0))
    box("wall_n", (-2.1, 2.0, 0.0), (2.1, 2.1, 2.6))
    box("wall_e", (2.0, -2.0, 0.0), (2.1, 2.0, 2.6))
    box("wall_w", (-2.1, -2.0, 0.0), (-2.0, 2.0, 2.6))
    box("wall_s_0", (-2.1, -2.1, 0.0), (-0.45, -2.0, 2.6))
    box("wall_s_1", (0.45, -2.1, 0.0), (2.1, -2.0, 2.6))


def furnish(desk_lift=0.0, chair_y=0.9):
    box("desk", (-0.6, 1.4, desk_lift), (0.6, 2.0, 0.75 + desk_lift))
    box("chair", (-0.25, chair_y - 0.25, 0.0), (0.25, chair_y + 0.25, 0.9))
    box("mug_1", (0.1, 1.6, 0.75 + desk_lift), (0.18, 1.68, 0.85 + desk_lift))


def control(name):
    base_room()
    if name == "positive":
        furnish()
    elif name == "floating":
        furnish(desk_lift=0.05)
    elif name == "penetrating":
        furnish(chair_y=1.4 - 0.25 + 0.03)  # chair 3 cm into the desk
    elif name == "door_blocked":
        furnish()
        box("crate", (-0.25, -1.9, 0.0), (0.25, -1.4, 0.5))
    elif name == "walkway_blocked":
        furnish()
        for i in range(8):
            box(f"cabinet_{i}", (-2.0 + i * 0.5, 0.0, 0.0), (-1.5 + i * 0.5, 0.4, 1.0))
    elif name == "scale_error":
        furnish()
        box("mug_2", (1.0, 0.0, 0.0), (1.8, 0.8, 0.8))
    elif name == "missing_chair":
        furnish()
        bpy.data.objects.remove(bpy.data.objects["chair"], do_unlink=True)
    elif name == "tipping":
        furnish()
        # A 1.6 m post leaning 20 degrees, standing on one edge.
        h, t = 1.6, 0.1
        # Rotated about +Y by -20 deg around its origin edge: that edge stays on the floor,
        # the post leans towards -X and its centre of mass is outside the edge contact.
        ob = box("lamp", (0.0, 0.0, 0.0), (t, t, h), rot=(0.0, math.radians(-20), 0.0))
        ob.location = (1.2, -0.5, 0.0)
    else:
        raise SystemExit(f"unknown control {name}")


EXPECT = {
    "positive": (True, None),
    "floating": (False, "floating"),
    "penetrating": (False, "penetrations"),
    "door_blocked": (False, "door_blocked"),
    "walkway_blocked": (False, "unreachable"),
    "scale_error": (False, "scale_errors"),
    "missing_chair": (False, "count_fail"),
    "tipping": (False, "tipping"),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    results = []
    for name, (valid, kind) in EXPECT.items():
        control(name)
        path = os.path.join(a.out, f"control_{name}.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        rep = referee.referee(BRIEF)
        flagged = [k for k in ("penetrations", "floating", "tipping", "door_blocked",
                               "unreachable", "count_fail", "scale_errors") if rep[k]]
        ok = rep["valid"] == valid and (kind is None or kind in flagged)
        results.append({"control": name, "expected_valid": valid, "expected_kind": kind,
                        "valid": rep["valid"], "flagged": flagged, "correct": ok,
                        "detail": {k: rep[k] for k in flagged}})
        os.remove(path)
    json.dump(results, open(os.path.join(a.out, "referee_controls.json"), "w"), indent=1)
    print(json.dumps([{k: r[k] for k in ("control", "valid", "flagged", "correct")}
                      for r in results], indent=1))
    return 0 if all(r["correct"] for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
