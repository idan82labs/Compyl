#!/usr/bin/env python3
"""Negative controls for check_blend.py, made from a valid figure .blend:

    <python-with-bpy> make_controls.py valid.blend out_dir

writes out_dir/broken_rig.blend (armature modifier removed and parent cleared: the mesh is
not driven), out_dir/unweighted.blend (the hand and finger vertex groups of one side
deleted), out_dir/wrong_scale.blend (mesh and armature scaled ×100 and applied: centimetres
read as metres). The checker must flag each and pass the original.
"""
import os
import sys

import bpy


def load(p):
    bpy.ops.wm.open_mainfile(filepath=p, load_ui=False, use_scripts=False)
    m = max((o for o in bpy.data.objects if o.type == "MESH"), key=lambda o: len(o.data.vertices))
    a = next(o for o in bpy.data.objects if o.type == "ARMATURE")
    return m, a


def save(p):
    bpy.ops.wm.save_as_mainfile(filepath=p, copy=True)


src, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)

m, a = load(src)
for md in list(m.modifiers):
    if md.type == "ARMATURE":
        m.modifiers.remove(md)
mw = m.matrix_world.copy()
m.parent = None
m.matrix_world = mw
save(os.path.join(out, "broken_rig.blend"))

m, a = load(src)
gone = [g for g in m.vertex_groups if g.name.endswith(".L") and (g.name.startswith("wrist") or g.name.startswith("finger") or g.name.startswith("metacarpal"))]
for g in gone:
    m.vertex_groups.remove(g)
save(os.path.join(out, "unweighted.blend"))

m, a = load(src)
for o in (a, m):
    o.scale = (100.0, 100.0, 100.0)
bpy.context.view_layer.update()
for o in (a, m):
    for s in bpy.context.selected_objects:
        s.select_set(False)
    o.select_set(True)
    bpy.context.view_layer.objects.active = o
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
save(os.path.join(out, "wrong_scale.blend"))
print("controls written to", out)
