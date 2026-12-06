#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Independent views of assets (Blender as a module, Cycles CPU): each asset is imported
with Blender's own importer, put base-centred on a 10 cm checker floor, with a red arrow
on the floor pointing along the declared front (-Y), seen from front-left-above. Used for
mis-scale judgement (the checker is the ruler), front direction, and surfaces.

    python render_views.py --ids a,b --cache DIR --out DIR [--view iso|top|front] [--size 360]
"""
import argparse, math, os, sys
import bpy
from mathutils import Vector


def lock():
    import json
    here = os.path.dirname(os.path.abspath(__file__))
    return {e["id"]: e for e in json.load(open(os.path.join(here, "..", "assets.lock.json")))["entries"]}


def clear():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def import_asset(path):
    before = set(bpy.data.objects)
    if path.endswith((".gltf", ".glb")):
        bpy.ops.import_scene.gltf(filepath=path)
    else:
        bpy.ops.wm.obj_import(filepath=path, up_axis="Z", forward_axis="Y")
    objs = [o for o in bpy.data.objects if o not in before]
    return objs


def bounds(objs):
    dg = bpy.context.evaluated_depsgraph_get()
    lo, hi = Vector((1e9,) * 3), Vector((-1e9,) * 3)
    for o in objs:
        if o.type != "MESH":
            continue
        oe = o.evaluated_get(dg)
        for v in oe.data.vertices:
            w = oe.matrix_world @ v.co
            lo = Vector(map(min, lo, w)); hi = Vector(map(max, hi, w))
    return lo, hi


def checker_mat():
    m = bpy.data.materials.new("chk"); m.use_nodes = True
    nt = m.node_tree; b = nt.nodes["Principled BSDF"]
    c = nt.nodes.new("ShaderNodeTexChecker"); c.inputs["Scale"].default_value = 1.0
    tc = nt.nodes.new("ShaderNodeTexCoord"); mp = nt.nodes.new("ShaderNodeMapping")
    mp.inputs["Scale"].default_value = (10, 10, 10)  # 10 cm squares in object (= world) units
    nt.links.new(tc.outputs["Object"], mp.inputs["Vector"]); nt.links.new(mp.outputs["Vector"], c.inputs["Vector"])
    c.inputs["Color1"].default_value = (0.8, 0.8, 0.8, 1); c.inputs["Color2"].default_value = (0.35, 0.35, 0.35, 1)
    nt.links.new(c.outputs["Color"], b.inputs["Base Color"])
    return m


def red():
    m = bpy.data.materials.new("red"); m.use_nodes = True
    m.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.9, 0.05, 0.05, 1)
    return m


def render(aid, e, cache, out, view, size, samples):
    clear()
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"; sc.cycles.device = "CPU"; sc.cycles.samples = samples
    sc.render.resolution_x = sc.render.resolution_y = size
    objs = import_asset(os.path.join(cache, "models", aid, e["main"]))
    lo, hi = bounds(objs)
    off = Vector(((lo.x + hi.x) / 2, (lo.y + hi.y) / 2, lo.z))
    for o in objs:
        if o.parent is None:
            o.location -= off
    ext = hi - lo
    R = max(ext.x, ext.y, ext.z, 0.05)
    bpy.ops.mesh.primitive_plane_add(size=max(4 * R, 0.6), location=(0, 0, 0))
    bpy.context.object.data.materials.append(checker_mat())
    # front arrow on the floor along -Y
    L = max(0.25 * R, 0.04)
    bpy.ops.mesh.primitive_cone_add(radius1=L * 0.35, depth=L, location=(0, -ext.y / 2 - L * 0.9, L * 0.2),
                                    rotation=(math.pi / 2, 0, 0))
    bpy.context.object.data.materials.append(red())
    w = bpy.data.worlds.new("w"); sc.world = w; w.use_nodes = True
    w.node_tree.nodes["Background"].inputs["Strength"].default_value = 1.0
    w.node_tree.nodes["Background"].inputs["Color"].default_value = (0.9, 0.9, 0.95, 1)
    bpy.ops.object.light_add(type="SUN", rotation=(0.6, -0.4, 0.3)); bpy.context.object.data.energy = 3
    d = 1.9 * R
    if view == "top":
        loc, rot = (0, 0, 2.2 * R + 0.2), (0, 0, 0)
    elif view == "front":
        loc, rot = (0, -2.4 * R, ext.z / 2), (math.pi / 2, 0, 0)
    else:
        loc = (-0.8 * d, -1.4 * d, 0.9 * d + ext.z / 2)
        dirv = Vector((0, 0, ext.z / 3)) - Vector(loc)
        rot = dirv.to_track_quat("-Z", "Y").to_euler()
    bpy.ops.object.camera_add(location=loc, rotation=rot); sc.camera = bpy.context.object
    sc.camera.data.lens = 40
    sc.render.filepath = os.path.join(out, f"{aid}_{view}.png")
    bpy.ops.render.render(write_still=True)
    return [round(x, 4) for x in ext]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ids", required=True); ap.add_argument("--cache", required=True)
    ap.add_argument("--out", required=True); ap.add_argument("--view", default="iso")
    ap.add_argument("--size", type=int, default=360); ap.add_argument("--samples", type=int, default=12)
    a = ap.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else None)
    os.makedirs(a.out, exist_ok=True)
    L = lock()
    for aid in a.ids.split(","):
        try:
            ext = render(aid, L[aid], a.cache, a.out, a.view, a.size, a.samples)
            print(aid, ext, flush=True)
        except Exception as x:  # noqa
            print(aid, "ERROR", x, flush=True)


if __name__ == "__main__":
    main()
