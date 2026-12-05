# SPDX-License-Identifier: GPL-3.0-or-later
"""Fixture scenes built by script: a 1.75 m box-man (20-bone armature + skinned body)
on a floor, with a crate prop, a camera, a sun and a grey world."""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))  # blender/ -> forma_bridge package

import bpy  # noqa: E402  (bpy first: it makes bmesh importable)
import bmesh  # noqa: E402,I001
from mathutils import Matrix, Vector  # noqa: E402

BONES = {
    "root": ((0, 0, 0.0), (0, 0, 0.15), None),
    "pelvis": ((0, 0, 0.95), (0, 0, 1.05), "root"),
    "spine": ((0, 0, 1.05), (0, 0, 1.25), "pelvis"),
    "chest": ((0, 0, 1.25), (0, 0, 1.45), "spine"),
    "neck": ((0, 0, 1.45), (0, 0, 1.55), "chest"),
    "head": ((0, 0, 1.55), (0, 0, 1.75), "neck"),
    "shoulder.L": ((0.03, 0, 1.42), (0.18, 0, 1.42), "chest"),
    "upper_arm.L": ((0.18, 0, 1.42), (0.22, 0, 1.12), "shoulder.L"),
    "forearm.L": ((0.22, 0, 1.12), (0.24, 0, 0.85), "upper_arm.L"),
    "hand.L": ((0.24, 0, 0.85), (0.25, 0, 0.75), "forearm.L"),
    "shoulder.R": ((-0.03, 0, 1.42), (-0.18, 0, 1.42), "chest"),
    "upper_arm.R": ((-0.18, 0, 1.42), (-0.22, 0, 1.12), "shoulder.R"),
    "forearm.R": ((-0.22, 0, 1.12), (-0.24, 0, 0.85), "upper_arm.R"),
    "hand.R": ((-0.24, 0, 0.85), (-0.25, 0, 0.75), "forearm.R"),
    "thigh.L": ((0.1, 0, 0.95), (0.1, 0, 0.52), "pelvis"),
    "shin.L": ((0.1, 0, 0.52), (0.1, 0, 0.08), "thigh.L"),
    "foot.L": ((0.1, 0, 0.08), (0.1, -0.15, 0.0), "shin.L"),
    "thigh.R": ((-0.1, 0, 0.95), (-0.1, 0, 0.52), "pelvis"),
    "shin.R": ((-0.1, 0, 0.52), (-0.1, 0, 0.08), "thigh.R"),
    "foot.R": ((-0.1, 0, 0.08), (-0.1, -0.15, 0.0), "shin.R"),
}
THICK = {"pelvis": 0.30, "spine": 0.30, "chest": 0.36, "head": 0.20, "neck": 0.10}


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    from forma_bridge import devices

    devices.reset_cache()
    from forma_bridge import preflight

    preflight._LAST["args"] = None


def material(name, rgb, emit=0.0):
    m = bpy.data.materials.new(name)
    try:
        m.use_nodes = True
    except (AttributeError, TypeError):
        pass
    p = m.node_tree.nodes.get("Principled BSDF")
    p.inputs["Base Color"].default_value = (*rgb, 1)
    p.inputs["Roughness"].default_value = 0.8
    return m


def box(name, size, loc, mat=None, coll=None):
    me = bpy.data.meshes.new(name)
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=size, verts=bm.verts)
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(name, me)
    ob.location = loc
    (coll or bpy.context.scene.collection).objects.link(ob)
    if mat:
        me.materials.append(mat)
    return ob


def humanoid(name="hero", loc=(0, 0, 0), mat=None):
    sc = bpy.context.scene
    ad = bpy.data.armatures.new(name + "_arm")
    rig = bpy.data.objects.new(name, ad)
    sc.collection.objects.link(rig)
    rig.location = loc
    bpy.context.view_layer.objects.active = rig
    bpy.ops.object.mode_set(mode="EDIT")
    for n, (h, t, _p) in BONES.items():
        eb = ad.edit_bones.new(n)
        eb.head, eb.tail = h, t
    for n, (_h, _t, p) in BONES.items():
        if p:
            ad.edit_bones[n].parent = ad.edit_bones[p]
    bpy.ops.object.mode_set(mode="OBJECT")
    bm = bmesh.new()
    owner = []
    for n, (h, t, _p) in BONES.items():
        if n == "root":
            continue
        hv, tv = Vector(h), Vector(t)
        L = (tv - hv).length
        w = THICK.get(n, 0.09)
        res = bmesh.ops.create_cube(bm, size=1.0)
        rot = (tv - hv).to_track_quat("Z", "Y").to_matrix().to_4x4()
        M = Matrix.Translation((hv + tv) / 2) @ rot @ Matrix.Diagonal((w, w * 0.7, L * 1.05, 1))
        bmesh.ops.transform(bm, matrix=M, verts=res["verts"])
        owner += [n] * len(res["verts"])
    me = bpy.data.meshes.new(name + "_body")
    bm.to_mesh(me)
    bm.free()
    body = bpy.data.objects.new(name + "_body", me)
    sc.collection.objects.link(body)
    for n in BONES:
        if n != "root":
            body.vertex_groups.new(name=n)
    for i, n in enumerate(owner):
        body.vertex_groups[n].add([i], 1.0, "REPLACE")
    body.parent = rig
    mod = body.modifiers.new("Armature", "ARMATURE")
    mod.object = rig
    if mat:
        me.materials.append(mat)
    return rig, body


def look_at(ob, target):
    d = Vector(target) - ob.location
    ob.rotation_mode = "XYZ"
    ob.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()


def add_camera(name="Camera", loc=(0, -7, 1.0), target=(0, 0, 0.9), lens=50):
    cd = bpy.data.cameras.new(name)
    cd.lens = lens
    ob = bpy.data.objects.new(name, cd)
    ob.location = loc
    bpy.context.scene.collection.objects.link(ob)
    look_at(ob, target)
    return ob


def add_sun(strength=2.0, elev=50, az=-120):
    ld = bpy.data.lights.new("Sun", "SUN")
    ld.energy = strength
    ob = bpy.data.objects.new("Sun", ld)
    bpy.context.scene.collection.objects.link(ob)
    a, e = math.radians(az), math.radians(elev)
    ob.location = (5 * math.cos(e) * math.cos(a), 5 * math.cos(e) * math.sin(a), 5 * math.sin(e))
    look_at(ob, (0, 0, 0))
    return ob


def set_world(strength=0.05):
    w = bpy.data.worlds.new("World")
    try:
        w.use_nodes = True
    except (AttributeError, TypeError):
        pass
    bg = next(n for n in w.node_tree.nodes if n.type == "BACKGROUND")
    bg.inputs[0].default_value = (1, 1, 1, 1)
    bg.inputs[1].default_value = strength
    bpy.context.scene.world = w
    return w


def walk(rig, x0=-1.5, x1=1.5, f0=1, f1=48, y=0.0):
    """Root motion along +X with swinging thighs (character faces -Y)."""
    rig.rotation_euler = (0, 0, 0)
    for f in range(f0, f1 + 1, 4):
        a = (f - f0) / max(1, f1 - f0)
        rig.location = (x0 + (x1 - x0) * a, y, 0)
        rig.keyframe_insert("location", frame=f)
        for side, sgn in (("L", 1), ("R", -1)):
            pb = rig.pose.bones["thigh." + side]
            pb.rotation_mode = "XYZ"
            pb.rotation_euler = (0.4 * sgn * math.sin(a * 4 * math.pi), 0, 0)
            pb.keyframe_insert("rotation_euler", frame=f)


def base_scene(walking=False, camera=True, light=True, res=(640, 360)):
    """The 'good' scene: everything sensible, preflight (final) should be quiet."""
    reset()
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.cycles.samples = 64
    sc.cycles.use_adaptive_sampling = True
    sc.cycles.use_denoising = True
    sc.render.resolution_x, sc.render.resolution_y = res
    sc.render.resolution_percentage = 100
    sc.frame_start, sc.frame_end = 1, 48
    sc.render.use_persistent_data = True
    grey = material("skin", (0.6, 0.5, 0.45))
    box("floor", (12, 12, 0.1), (0, 0, -0.05), material("floor_mat", (0.45, 0.45, 0.45)))
    box("crate", (0.5, 0.5, 0.5), (1.4, 0.8, 0.25), material("wood", (0.4, 0.25, 0.12)))
    rig, body = humanoid("hero", mat=grey)
    if walking:
        walk(rig)
    if camera:
        sc.camera = add_camera()
    if light:
        add_sun()
    set_world(0.05)
    sc.frame_set(1)
    return rig
