"""Build one World-Bench scenario instance: <out>/<scenario>__<rig>__s<seed>/{scene.blend, task.json}.

Usage: python scenarios/build.py --scenario S1_flat_walk --rig mixamo --seed 0 --rigs-dir DIR --out DIR

The scene holds simple but real geometry (every object is a union of closed convex pieces), the
character appended from the rig fixture and placed at the start pose, a scene camera and a sun.
task.json is the ONLY input later given to an engine arm or an LLM-agent arm; it is engine-agnostic.
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import bpy  # noqa: E402
import mathutils  # noqa: E402
from mathutils import Vector  # noqa: E402

from common import bpyutil  # noqa: E402
from scenarios import specs  # noqa: E402

RIG_INFO = {  # declared character facts that a user could state; height/mass of the fixture
    "mixamo": (1.75, 73.0), "rigify": (1.75, 73.0), "unreal": (1.75, 73.0), "generic": (1.75, 73.0),
    "mixamo_child": (1.20, 23.0),
}


def floor_tiles(xr, yr, tile=1.0, thick=0.5):
    """Collision floor = one slab (top at z=0). The checker pattern is a separate zero-thickness decal
    0.2 mm above it, flagged `wb_marker` so the verifier ignores it as geometry."""
    import bmesh
    x0, x1 = math.floor(xr[0]), math.ceil(xr[1])
    y0, y1 = math.floor(yr[0]), math.ceil(yr[1])
    ob = bpyutil.boxes_object("floor", [(((x0 + x1) / 2, (y0 + y1) / 2, -thick / 2), (x1 - x0, y1 - y0, thick))],
                              bpyutil.material("floor_a", (0.72, 0.72, 0.7, 1)))
    bm = bmesh.new()
    for i in range(x0, x1):
        for j in range(y0, y1):
            if (i + j) % 2:
                vs = [bm.verts.new((i + a, j + b, 0.0002)) for a, b in ((0, 0), (tile, 0), (tile, tile), (0, tile))]
                bm.faces.new(vs)
    dec = bpyutil._bm_to_object(bm, "floor_pattern", bpyutil.material("floor_b", (0.5, 0.52, 0.55, 1)))
    dec["wb_marker"] = True
    return ob


def append_character(rig_blend):
    with bpy.data.libraries.load(rig_blend, link=False) as (src, dst):
        dst.objects = [n for n in src.objects if n in ("CharacterRig", "CharacterBody")]
    for o in dst.objects:
        bpy.context.scene.collection.objects.link(o)
    return bpy.data.objects["CharacterRig"], bpy.data.objects["CharacterBody"]


def place_camera(sc, pts, height):
    """3/4 view from the front-right of the main path; distance chosen so every bound corner is in frame."""
    import numpy as np

    from common import camproj
    P = [Vector((p[0], p[1], 0.0)) for p in pts]
    lo = Vector((min(p.x for p in P) - 0.5, min(p.y for p in P) - 0.5, 0.0))
    hi = Vector((max(p.x for p in P) + 0.5, max(p.y for p in P) + 0.5, height))
    c = (lo + hi) / 2
    path = P[1] - P[0] if len(P) > 1 and (P[1] - P[0]).length > 1e-6 else Vector((0, -1, 0))
    fwd = path.normalized()
    right = Vector((-fwd.y, fwd.x, 0.0)) * -1.0  # character's right when facing fwd (fwd x up)
    right = fwd.cross(Vector((0, 0, 1)))
    view = (right + fwd * 0.55).normalized()
    view.z = 0.36
    view.normalize()
    cd = bpy.data.cameras.new("Camera")
    cd.lens = 35.0
    cam = bpy.data.objects.new("Camera", cd)
    sc.collection.objects.link(cam)
    sc.camera = cam
    corners = np.array([[x, y, z] for x in (lo.x, hi.x) for y in (lo.y, hi.y) for z in (0.0, hi.z)])
    W, Hh = sc.render.resolution_x, sc.render.resolution_y
    dist = 2.0
    for _ in range(200):
        cam.location = c + view * dist
        bpyutil.look_at(cam, c)
        bpy.context.view_layer.update()
        uv, dep = camproj.project(corners, camproj.camera_params(cam, sc))
        m = 0.06
        if (dep > 0).all() and (uv[:, 0] > m * W).all() and (uv[:, 0] < (1 - m) * W).all() and \
                (uv[:, 1] > m * Hh).all() and (uv[:, 1] < (1 - m) * Hh).all():
            break
        dist *= 1.05
    return cam


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--rig", default="mixamo")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--rigs-dir", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    S = specs.spec(a.scenario, a.seed)
    inst = f"{a.scenario}__{a.rig}__s{a.seed}"
    out = os.path.join(a.out, inst)
    os.makedirs(out, exist_ok=True)
    sc = bpyutil.reset()
    sc.render.fps = S["fps"]
    sc.render.fps_base = 1.0
    sc.frame_start = 1
    sc.frame_end = 1 + int(round(S["duration_hint_s"] * S["fps"]))
    sc.gravity = S["gravity"]
    sc.use_gravity = True
    sc.render.resolution_x, sc.render.resolution_y = 960, 540
    world = bpy.data.worlds.new("World")
    world.color = (0.55, 0.6, 0.68)
    try:
        world.use_nodes = True
        bg = world.node_tree.nodes.get("Background")
        bg.inputs[0].default_value = (0.55, 0.6, 0.68, 1.0)
        bg.inputs[1].default_value = 0.8
    except (AttributeError, TypeError):
        pass
    sc.world = world
    pts = [p for p in S["path"]] + [S["start"]["position"][:2], S["goal"].get("position", [0, 0])[:2]]
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    floor_tiles((min(xs) - 3, max(xs) + 3), (min(ys) - 3, max(ys) + 3))
    objects = {"floor": {"role": "ground", "static": True, "friction": 0.8,
                         "info": {"top_height_m": 0.0, "note": "1 m checker tiles, top surface at z = 0"}}}
    for o in S["objects"]:
        mat = bpyutil.material(o["name"] + "_mat", tuple(o["color"]))
        if o["kind"] == "boxes":
            ob = bpyutil.boxes_object(o["name"], o["boxes"], mat)
        else:
            ob = bpyutil.cylinder_object(o["name"], o["p0"], o["p1"], o["radius"], mat, segments=24)
        # origin at the bottom centre of the bounding box (natural pivot for props)
        bb = [ob.matrix_world @ Vector(v) for v in ob.bound_box]
        bpyutil.set_origin_world(ob, ((min(v.x for v in bb) + max(v.x for v in bb)) / 2,
                                      (min(v.y for v in bb) + max(v.y for v in bb)) / 2, min(v.z for v in bb)))
        e = {k: o[k] for k in ("role", "static", "friction", "info") if k in o}
        if "mass_kg" in o:
            e["mass_kg"] = o["mass_kg"]
        objects[o["name"]] = e
    for name, e in objects.items():
        ob = bpy.data.objects[name]
        bb = [ob.matrix_world @ Vector(v) for v in ob.bound_box]
        e["bbox_world"] = [[round(min(v[i] for v in bb), 4) for i in range(3)], [round(max(v[i] for v in bb), 4) for i in range(3)]]
        e["origin_world"] = [round(x, 4) for x in ob.matrix_world.translation]
    # goal marker: a 1 mm inlay, flagged so the verifier ignores it as geometry
    gp = S["goal"].get("position")
    if gp is not None:
        mk = bpyutil.cylinder_object("goal_marker", (gp[0], gp[1], gp[2] - 0.0015), (gp[0], gp[1], gp[2] + 0.0005),
                                     0.12, bpyutil.material("marker", (0.9, 0.2, 0.15, 1)), segments=32)
        mk["wb_marker"] = True
    rig_blend = os.path.join(a.rigs_dir, f"rig_{a.rig}.blend")
    rig, body = append_character(rig_blend)
    st = S["start"]
    rig.location = st["position"]
    rig.rotation_euler = (0.0, 0.0, st["heading_rad"])
    H, mass = RIG_INFO[a.rig]
    place_camera(sc, pts + [[o["origin_world"][0], o["origin_world"][1]] for o in objects.values() if o["role"] != "ground"], H + 0.3)
    sun_d = bpy.data.lights.new("Sun", "SUN")
    sun_d.energy = 3.5
    sun_d.angle = math.radians(8)
    sun = bpy.data.objects.new("Sun", sun_d)
    sun.rotation_euler = (math.radians(40), math.radians(10), math.radians(30))
    sc.collection.objects.link(sun)
    bpy.context.view_layer.update()
    blend = os.path.join(out, "scene.blend")
    bpy.ops.wm.save_as_mainfile(filepath=blend, compress=False)
    task = {
        "schema": "forma-world-bench/task@1",
        "instance": inst, "scenario": a.scenario, "seed": a.seed,
        "description": S["description"],
        "scene_blend": "scene.blend",
        "units": {"length": "m", "mass": "kg", "time": "s", "angle": "rad"}, "up_axis": "Z",
        "world": {"gravity": S["gravity"], "fps": S["fps"], "frame_start": 1},
        "character": {
            "armature_object": "CharacterRig", "mesh_object": "CharacterBody", "rig_fixture": a.rig,
            "declared_height_m": H, "declared_mass_kg": mass, "rest_facing": "-Y",
            "start": {"position": st["position"], "heading_rad": st["heading_rad"], "pose": "standing, rest pose of the rig"},
        },
        "objects": objects,
        "decor_objects": {"floor_pattern": "checker decal 0.2 mm above the floor, visual only",
                          "goal_marker": "goal disc inlaid in the floor (top 0.5 mm above it), visual only"},
        "goal": S["goal"],
        "duration_hint_s": S["duration_hint_s"],
        "deliverable": ("Animate the character (and any prop the task moves) in this .blend; keep object names; set "
                        "scene.frame_start/frame_end to the clip. Graded by bench/world/verify_blend.py."),
    }
    with open(os.path.join(out, "task.json"), "w") as f:
        json.dump(task, f, indent=1)
    print("SCENE", inst, blend)


if __name__ == "__main__":
    main()
