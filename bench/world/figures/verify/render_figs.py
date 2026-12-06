"""Render engine-built figures in Blender Cycles (CPU) for the verifier's visual critique.

    python -I render_figs.py <jobs.json> <out_dir>

jobs.json: [{"fig": "<fig.json>", "label": "...", "views": ["front", "side", "threeq"],
             "pose": {bone: [ax, ay, az, deg]} | null}, ...]

The mesh, armature, weights and skin material come from the exchange file exactly as the
bridge would build them (Principled BSDF with the file's base colour, roughness and
subsurface); smooth shading, no subdivision, no textures (the figure has none). Poses are
applied with Blender's own armature deformation (preserve volume on, as the bridge sets it).
"""
import json
import math
import os
import sys

import bpy
from mathutils import Quaternion, Vector


def srgb_to_lin(c):
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.cycles.device = "CPU"
    sc.cycles.samples = 32
    sc.cycles.use_denoising = True
    sc.render.resolution_x = 820
    sc.render.resolution_y = 1100
    sc.render.film_transparent = False
    sc.view_settings.view_transform = "AgX"
    w = bpy.data.worlds.new("w")
    sc.world = w
    w.use_nodes = True
    w.node_tree.nodes["Background"].inputs[0].default_value = (0.62, 0.64, 0.68, 1)
    w.node_tree.nodes["Background"].inputs[1].default_value = 0.35
    return sc


def build(doc):
    me = bpy.data.meshes.new("fig")
    me.from_pydata([tuple(v) for v in doc["vertices"]], [], [tuple(f) for f in doc["faces"]])
    me.update()
    for p in me.polygons:
        p.use_smooth = True
    obj = bpy.data.objects.new("fig", me)
    bpy.context.scene.collection.objects.link(obj)
    m = doc["materials"][0]
    mat = bpy.data.materials.new("skin")
    mat.use_nodes = True
    b = mat.node_tree.nodes["Principled BSDF"]
    rgb = [srgb_to_lin(c) for c in m["base_color"]]
    b.inputs["Base Color"].default_value = (*rgb, 1)
    b.inputs["Roughness"].default_value = m.get("roughness", 0.5)
    b.inputs["Subsurface Weight"].default_value = m.get("subsurface_weight", 0.0)
    b.inputs["Subsurface Radius"].default_value = m.get("subsurface_radius", [1, 0.2, 0.1])
    b.inputs["Subsurface Scale"].default_value = m.get("subsurface_scale", 0.01)
    me.materials.append(mat)
    arm_d = bpy.data.armatures.new("rig")
    arm = bpy.data.objects.new("rig", arm_d)
    bpy.context.scene.collection.objects.link(arm)
    bpy.context.view_layer.objects.active = arm
    bpy.ops.object.mode_set(mode="EDIT")
    eb = {}
    for bd in doc["bones"]:
        e = arm_d.edit_bones.new(bd["name"])
        e.head, e.tail = Vector(bd["head"]), Vector(bd["tail"])
        e.align_roll(Vector(bd["z_axis"]))
        eb[bd["name"]] = e
    for bd in doc["bones"]:
        if bd["parent"]:
            eb[bd["name"]].parent = eb[bd["parent"]]
    bpy.ops.object.mode_set(mode="OBJECT")
    obj.parent = arm
    mod = obj.modifiers.new("Armature", "ARMATURE")
    mod.object = arm
    mod.use_deform_preserve_volume = True
    for g, lst in doc["weights"].items():
        vg = obj.vertex_groups.new(name=g)
        for v, w in lst:
            vg.add([int(v)], float(w), "REPLACE")
    return obj, arm


def pose(arm, p):
    for bn, (ax, ay, az, deg) in (p or {}).items():
        pb = arm.pose.bones[bn]
        pb.rotation_mode = "QUATERNION"
        rest = pb.bone.matrix_local.to_quaternion()
        pb.rotation_quaternion = rest.inverted() @ Quaternion(Vector((ax, ay, az)).normalized(), math.radians(deg)) @ rest


def lights_and_floor(h):
    for name, loc, energy, size in (("key", (-2.0, -3.0, 3.0), 900, 2.0), ("fill", (2.5, -2.0, 1.5), 300, 3.0),
                                    ("rim", (0.5, 3.0, 2.5), 500, 1.5)):
        ld = bpy.data.lights.new(name, "AREA")
        ld.energy = energy * (h / 1.7) ** 2
        ld.size = size
        lo = bpy.data.objects.new(name, ld)
        lo.location = loc
        d = Vector((0, 0, h * 0.55)) - Vector(loc)
        lo.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
        bpy.context.scene.collection.objects.link(lo)
    bpy.ops.mesh.primitive_plane_add(size=20)
    fl = bpy.context.active_object
    fm = bpy.data.materials.new("floor")
    fm.use_nodes = True
    fm.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.5, 0.5, 0.52, 1)
    fl.data.materials.append(fm)


def camera(view, h, target_z, close=None):
    cd = bpy.data.cameras.new("cam")
    cd.lens = 85
    cam = bpy.data.objects.new("cam", cd)
    bpy.context.scene.collection.objects.link(cam)
    dist = 5.4 * h / 1.7
    ang = {"front": -90.0, "side": 0.0, "threeq": -45.0, "back": 90.0}[view]
    a = math.radians(ang)
    tgt = Vector((0, 0, target_z))
    if close:  # {"target": [x, y, z], "dist": metres}
        tgt = Vector(close["target"])
        dist = close["dist"]
    cam.location = (tgt.x + dist * math.cos(a), tgt.y + dist * math.sin(a), tgt.z + (0.1 if not close else 0.0))
    d = tgt - cam.location
    cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
    bpy.context.scene.camera = cam
    return cam


def main():
    jobs = json.load(open(sys.argv[1]))
    out = sys.argv[2]
    os.makedirs(out, exist_ok=True)
    for j in jobs:
        doc = json.load(open(j["fig"]))
        h = max(v[2] for v in doc["vertices"])
        for view in j["views"]:
            sc = reset()
            obj, arm = build(doc)
            pose(arm, j.get("pose"))
            lights_and_floor(h)
            camera(view, h, h * 0.52, j.get("close"))
            sc.render.filepath = os.path.join(out, f"{j['label']}_{view}.png")
            bpy.ops.render.render(write_still=True)
            print("wrote", sc.render.filepath, flush=True)


if __name__ == "__main__":
    main()
