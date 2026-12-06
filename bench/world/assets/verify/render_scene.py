#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Render chosen items of an engine scene with Blender's own importers (not the bridge):
each asset base-centred by our own bounds, posed by the scene's [x y z qx qy qz qw].
python render_scene.py --scene asset_scene.json --items a,b --cache DIR --out x.png [--view side|iso]"""
import argparse, json, math, os, sys
import bpy
from mathutils import Vector, Quaternion, Matrix
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import render_views as rv  # noqa

ap = argparse.ArgumentParser()
ap.add_argument("--scene"); ap.add_argument("--items"); ap.add_argument("--cache"); ap.add_argument("--out")
ap.add_argument("--view", default="side"); ap.add_argument("--size", type=int, default=700)
a = ap.parse_args()
sc = json.load(open(a.scene))
L = rv.lock()
rv.clear()
s = bpy.context.scene
s.render.engine = "CYCLES"; s.cycles.device = "CPU"; s.cycles.samples = 24
s.render.resolution_x = s.render.resolution_y = a.size
want = a.items.split(",")
lo_all, hi_all = Vector((1e9,) * 3), Vector((-1e9,) * 3)
for it in sc["items"]:
    if it["name"] not in want:
        continue
    objs = rv.import_asset(os.path.join(a.cache, "models", it["asset"], L[it["asset"]]["main"]))
    lo, hi = rv.bounds(objs)
    off = Vector(((lo.x + hi.x) / 2, (lo.y + hi.y) / 2, lo.z))
    p = it["pose"]
    M = Matrix.Translation(Vector(p[:3])) @ Quaternion((p[6], p[3], p[4], p[5])).to_matrix().to_4x4() @ Matrix.Translation(-off)
    for o in objs:
        if o.parent is None:
            o.matrix_world = M @ o.matrix_world
    bpy.context.view_layer.update()
    l2, h2 = rv.bounds(objs)
    lo_all = Vector(map(min, lo_all, l2)); hi_all = Vector(map(max, hi_all, h2))
c = (lo_all + hi_all) / 2; R = max(hi_all - lo_all)
w = bpy.data.worlds.new("w"); s.world = w; w.use_nodes = True
w.node_tree.nodes["Background"].inputs["Color"].default_value = (0.9, 0.9, 0.95, 1)
bpy.ops.object.light_add(type="SUN", rotation=(0.5, -0.3, 0.2)); bpy.context.object.data.energy = 3
loc = c + (Vector((0, -2.2 * R, 0.25 * R)) if a.view == "side" else Vector((-1.2 * R, -1.6 * R, 1.3 * R)))
rot = (c - loc).to_track_quat("-Z", "Y").to_euler()
bpy.ops.object.camera_add(location=loc, rotation=rot); s.camera = bpy.context.object
s.render.filepath = a.out
bpy.ops.render.render(write_still=True)
