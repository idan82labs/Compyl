# SPDX-License-Identifier: GPL-3.0-or-later
"""Build the bridge test fixtures (.blend) by script; no binary assets are committed.

    python fixtures.py OUT_DIR [name ...]
    blender -b --factory-startup --python fixtures.py -- OUT_DIR [name ...]

Writes OUT_DIR/<name>.blend and OUT_DIR/fixtures.json (what each file contains)."""

import json
import math
import os
import sys

import bpy  # noqa: I001  (bpy first: in module mode it provides bmesh/mathutils)
import bmesh
from mathutils import Euler, Matrix, Vector

# Mixamo-style humanoid, metres, facing -Y, left = +X. name: (head, tail, parent, connect)
HUMANOID = [
    ("Hips", (0, 0, 1.00), (0, 0, 1.10), None, False),
    ("Spine", (0, 0, 1.10), (0, 0, 1.22), "Hips", True),
    ("Spine1", (0, 0, 1.22), (0, 0, 1.34), "Spine", True),
    ("Spine2", (0, 0, 1.34), (0, 0, 1.46), "Spine1", True),
    ("Neck", (0, 0, 1.46), (0, 0, 1.56), "Spine2", True),
    ("Head", (0, 0, 1.56), (0, 0, 1.76), "Neck", True),
    ("LeftShoulder", (0.04, 0, 1.42), (0.17, 0, 1.43), "Spine2", False),
    ("LeftArm", (0.17, 0, 1.43), (0.44, 0, 1.42), "LeftShoulder", True),
    ("LeftForeArm", (0.44, 0, 1.42), (0.69, -0.01, 1.42), "LeftArm", True),
    ("LeftHand", (0.69, -0.01, 1.42), (0.79, -0.01, 1.42), "LeftForeArm", True),
    ("RightShoulder", (-0.04, 0, 1.42), (-0.17, 0, 1.43), "Spine2", False),
    ("RightArm", (-0.17, 0, 1.43), (-0.44, 0, 1.42), "RightShoulder", True),
    ("RightForeArm", (-0.44, 0, 1.42), (-0.69, -0.01, 1.42), "RightArm", True),
    ("RightHand", (-0.69, -0.01, 1.42), (-0.79, -0.01, 1.42), "RightForeArm", True),
    ("LeftUpLeg", (0.10, 0, 0.98), (0.10, 0.01, 0.54), "Hips", False),
    ("LeftLeg", (0.10, 0.01, 0.54), (0.10, 0.03, 0.09), "LeftUpLeg", True),
    ("LeftFoot", (0.10, 0.03, 0.09), (0.10, -0.10, 0.02), "LeftLeg", True),
    ("LeftToeBase", (0.10, -0.10, 0.02), (0.10, -0.17, 0.02), "LeftFoot", True),
    ("RightUpLeg", (-0.10, 0, 0.98), (-0.10, 0.01, 0.54), "Hips", False),
    ("RightLeg", (-0.10, 0.01, 0.54), (-0.10, 0.03, 0.09), "RightUpLeg", True),
    ("RightFoot", (-0.10, 0.03, 0.09), (-0.10, -0.10, 0.02), "RightLeg", True),
    ("RightToeBase", (-0.10, -0.10, 0.02), (-0.10, -0.17, 0.02), "RightFoot", True),
]
ROLLS = {"LeftArm": 0.6, "LeftForeArm": -0.4, "RightArm": -0.6, "RightForeArm": 0.4,
         "Spine1": 0.2, "LeftUpLeg": 0.3, "RightUpLeg": -0.3, "Head": 0.1}
WIDTH = {"Hips": 0.30, "Spine": 0.28, "Spine1": 0.30, "Spine2": 0.34, "Head": 0.18,
         "Neck": 0.10, "LeftUpLeg": 0.16, "RightUpLeg": 0.16, "LeftLeg": 0.12,
         "RightLeg": 0.12}


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.fps = 24
    sc.frame_start, sc.frame_end = 1, 48
    return sc


def link(ob, coll=None):
    (coll or bpy.context.scene.collection).objects.link(ob)
    return ob


def build_armature(name, bones, unit=1.0, prefix="", basis=Matrix.Identity(4), rolls=None):
    """bones in metres (character space); stored in armature space = basis @ (p / unit)."""
    rolls = rolls or {}
    arm = bpy.data.armatures.new(name + "_data")
    ob = link(bpy.data.objects.new(name, arm))
    bpy.context.view_layer.objects.active = ob
    bpy.ops.object.mode_set(mode='EDIT')
    tf = lambda p: basis @ (Vector(p) / unit)  # noqa: E731
    for n, h, t, _p, _c in bones:
        eb = arm.edit_bones.new(prefix + n)
        eb.head = tf(h)
        eb.tail = tf(t)
        eb.roll = rolls.get(n, 0.0)
    for n, _h, _t, p, c in bones:
        if p:
            eb = arm.edit_bones[prefix + n]
            eb.parent = arm.edit_bones[prefix + p]
            eb.use_connect = c
    bpy.ops.object.mode_set(mode='OBJECT')
    return ob


def box_skin(name, arm_ob, bone_names, width=None, min_z_bones=()):
    """One box per bone, rigidly weighted, in armature space; a few blended verts at joints."""
    width = width or {}
    bm = bmesh.new()
    owners = []
    arm = arm_ob.data
    for bn in bone_names:
        b = arm.bones[bn]
        hv, tv = b.head_local.copy(), b.tail_local.copy()
        L = (tv - hv).length
        w = width.get(bn.split(":")[-1], 0.07) * (L / max(L, 1e-9))
        unit = arm_ob.get("_unit", 1.0)
        w = w / unit
        res = bmesh.ops.create_cube(bm, size=1.0)
        rot = (tv - hv).to_track_quat('Z', 'Y').to_matrix().to_4x4()
        M = Matrix.Translation((hv + tv) / 2) @ rot @ Matrix.Diagonal((w, w * 0.8, L, 1))
        bmesh.ops.transform(bm, matrix=M, verts=res["verts"])
        owners += [(v, bn) for v in res["verts"]]
    bm.verts.ensure_lookup_table()
    bm.verts.index_update()
    pairs = [(v.index, bn) for v, bn in owners]
    me = bpy.data.meshes.new(name + "_mesh")
    bm.to_mesh(me)
    bm.free()
    ob = link(bpy.data.objects.new(name, me))
    for bn in bone_names:
        ob.vertex_groups.new(name=bn)
    for i, bn in pairs:
        ob.vertex_groups[bn].add([i], 1.0, 'REPLACE')
    # Blend the first two vertices of every box 30 % into the parent bone (soft joints).
    seen = {}
    for i, bn in pairs:
        seen.setdefault(bn, []).append(i)
    for bn, vs in seen.items():
        par = arm.bones[bn].parent
        if par is not None and par.name in ob.vertex_groups:
            ob.vertex_groups[bn].add(vs[:2], 0.7, 'REPLACE')
            ob.vertex_groups[par.name].add(vs[:2], 0.3, 'REPLACE')
    ob.parent = arm_ob
    ob.matrix_parent_inverse = Matrix.Identity(4)
    md = ob.modifiers.new("Armature", 'ARMATURE')
    md.object = arm_ob
    return ob


def add_camera(sc, loc=(3.5, -4.0, 1.8), target=(0, 0, 1.0), lens=50.0, animate=False):
    cd = bpy.data.cameras.new("CAM_main")
    cam = link(bpy.data.objects.new("CAM_main", cd))
    cam.location = loc
    d = Vector(target) - Vector(loc)
    cam.rotation_euler = d.to_track_quat('-Z', 'Y').to_euler()
    cd.lens = lens
    cd.sensor_fit = 'HORIZONTAL'
    cd.shift_x = 0.05
    sc.camera = cam
    if animate:
        cam.keyframe_insert("location", frame=sc.frame_start)
        cam.location = (loc[0] - 1.0, loc[1], loc[2] + 0.5)
        cam.keyframe_insert("location", frame=sc.frame_end)
        cd.keyframe_insert("lens", frame=sc.frame_start)
        cd.lens = lens * 1.5
        cd.keyframe_insert("lens", frame=sc.frame_end)
    return cam


def add_light():
    ld = bpy.data.lights.new("KEY", 'AREA')
    ld.energy = 300.0
    ld.size = 1.0
    lo = link(bpy.data.objects.new("KEY", ld))
    lo.location = (2.0, -2.0, 3.0)
    return lo


def floor(name="floor", size=6.0):
    bpy.ops.mesh.primitive_plane_add(size=size, location=(0, 0, 0))
    ob = bpy.context.active_object
    ob.name = name
    return ob


def humanoid_bones():
    return [b for b in HUMANOID]


def mixamo(scaled=False):
    sc = reset()
    sc.unit_settings.system = 'METRIC'
    if scaled:
        # FBX-style: centimetre bones, armature object scaled 0.01, rotated from Y-up.
        basis = Matrix.Rotation(-math.pi / 2, 4, 'X')  # character +Z up -> armature +Y up
        rig = build_armature("Armature", HUMANOID, unit=0.01, prefix="mixamorig:",
                             basis=basis, rolls=ROLLS)
        rig["_unit"] = 0.01
        rig.scale = (0.01, 0.01, 0.01)
        rig.rotation_euler = Euler((math.pi / 2, 0, math.radians(30)), 'XYZ')
        rig.location = (0.4, -0.3, 0.0)
    else:
        rig = build_armature("Armature", HUMANOID, prefix="mixamorig:", rolls=ROLLS)
    names = [ "mixamorig:" + n for n, *_ in HUMANOID]
    body = box_skin("Body", rig, names, width=WIDTH)
    if scaled:
        del rig["_unit"]
    floor()
    add_camera(sc)
    add_light()
    return {"armature": "Armature", "mesh": "Body", "bones": names, "scaled": scaled,
            "skinned": [body.name]}


def rotmodes():
    sc = reset()
    sc.unit_settings.system = 'METRIC'
    empty = link(bpy.data.objects.new("RigParent", None))
    empty.location = (0.5, 0.2, 0.1)
    empty.rotation_euler = (0.0, 0.0, math.radians(20))
    rig = build_armature("Armature", HUMANOID, prefix="", rolls=ROLLS)
    rig.parent = empty
    rig.scale = (1.3, 1.3, 1.3)
    modes = {"Hips": 'QUATERNION', "Spine": 'XYZ', "Spine1": 'ZXY', "Spine2": 'YXZ',
             "Neck": 'AXIS_ANGLE', "Head": 'ZYX', "LeftArm": 'AXIS_ANGLE', "LeftForeArm": 'YZX',
             "LeftHand": 'XZY', "RightArm": 'XYZ', "RightForeArm": 'QUATERNION',
             "LeftUpLeg": 'ZXY', "LeftLeg": 'XYZ', "RightUpLeg": 'AXIS_ANGLE',
             "RightLeg": 'YZX', "LeftFoot": 'ZYX'}
    for n, m in modes.items():
        rig.pose.bones[n].rotation_mode = m
    rig.data.bones["LeftShoulder"].use_local_location = False
    rig.data.bones["RightHand"].use_inherit_rotation = False
    rig.data.bones["LeftHand"].inherit_scale = 'NONE'
    rig.data.bones["RightForeArm"].inherit_scale = 'ALIGNED'
    rig.data.bones["Neck"].inherit_scale = 'AVERAGE'
    names = [n for n, *_ in HUMANOID]
    box_skin("Body", rig, names, width=WIDTH)
    floor()
    return {"armature": "Armature", "mesh": "Body", "bones": names, "modes": modes,
            "parent": "RigParent"}


def user_anim():
    info = mixamo(False)
    sc = bpy.context.scene
    rig = bpy.data.objects["Armature"]
    pb = rig.pose.bones["mixamorig:Spine"]
    pb.rotation_mode = 'XYZ'
    for f, a in [(1, 0.0), (12, 0.3), (24, -0.2), (48, 0.0)]:
        pb.rotation_euler = (a, 0, 0)
        pb.keyframe_insert("rotation_euler", frame=f, group="mixamorig:Spine")
    hp = rig.pose.bones["mixamorig:Hips"]
    for f, z in [(1, 0.0), (24, 0.05), (48, 0.0)]:
        hp.location = (0, z, 0)
        hp.keyframe_insert("location", frame=f)
    ad = rig.animation_data
    user_act = ad.action
    user_act.name = "UserWalk"
    # A second action on an NLA strip, and a muted track.
    idle = bpy.data.actions.new("UserIdle")
    tmp = ad.action
    ad.action = idle
    lp = rig.pose.bones["mixamorig:LeftArm"]
    for f, a in [(1, 0.0), (20, 0.5)]:
        lp.rotation_quaternion = Euler((0, 0, a)).to_quaternion()
        lp.keyframe_insert("rotation_quaternion", frame=f)
    ad.action = None
    tr = ad.nla_tracks.new()
    tr.name = "UserBase"
    st = tr.strips.new("idle", 1, idle)
    st.blend_type = 'REPLACE'
    tr2 = ad.nla_tracks.new()
    tr2.name = "UserMuted"
    tr2.strips.new("idle2", 30, idle)
    tr2.mute = True
    ad.action = tmp
    if hasattr(ad, "action_slot") and tmp.slots:
        ad.action_slot = tmp.slots[0]
    info.update({"user_action": "UserWalk", "user_tracks": ["UserBase", "UserMuted"]})
    return info


def rigify():
    sc = reset()
    sc.unit_settings.system = 'METRIC'
    bpy.ops.preferences.addon_enable(module="rigify")
    bpy.ops.object.armature_basic_human_metarig_add()
    meta = bpy.context.active_object
    meta.name = "metarig"
    bpy.ops.pose.rigify_generate()
    rig = next(o for o in bpy.data.objects if o.type == 'ARMATURE' and o is not meta)
    rig.name = "rig"
    meta.hide_render = True
    meta.hide_viewport = True
    bpy.context.view_layer.objects.active = rig
    defs = [b.name for b in rig.data.bones if b.use_deform]
    box_skin("Body", rig, defs)
    floor()
    add_camera(sc)
    return {"armature": "rig", "mesh": "Body", "bones": defs, "metarig": "metarig",
            "control_rig": True}


def physics():
    sc = reset()
    us = sc.unit_settings
    us.system = 'METRIC'
    us.scale_length = 0.01  # 1 BU = 1 cm
    sc.gravity = (0.0, 0.0, -981.0)  # BU/s^2 = 9.81 m/s^2 at 0.01 m/BU
    mat_r = bpy.data.materials.new("red")
    mat_r.diffuse_color = (0.8, 0.1, 0.1, 1.0)
    mat_g = bpy.data.materials.new("green_nodes")
    if mat_g.node_tree is None:
        mat_g.use_nodes = True
    p = next(n for n in mat_g.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
    p.inputs["Base Color"].default_value = (0.1, 0.7, 0.2, 1.0)
    p.inputs["Roughness"].default_value = 0.3
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, 0, 200.0))
    cube = bpy.context.active_object
    cube.name = "unit_cube"
    cube.data.materials.append(mat_r)
    bpy.ops.mesh.primitive_cube_add(size=40.0, location=(150.0, 0, 100.0))
    crate = bpy.context.active_object
    crate.name = "crate"
    crate.rotation_euler = (0.2, 0.1, 0.5)
    crate.data.materials.append(mat_g)
    bpy.ops.mesh.primitive_plane_add(size=1000.0, location=(0, 0, 0))
    fl = bpy.context.active_object
    fl.name = "floor"
    for ob, kind in [(fl, 'PASSIVE'), (cube, 'ACTIVE'), (crate, 'ACTIVE')]:
        bpy.ops.object.select_all(action='DESELECT')
        ob.select_set(True)
        bpy.context.view_layer.objects.active = ob
        bpy.ops.rigidbody.object_add()
        ob.rigid_body.type = kind
    cube.rigid_body.mass = 2.0
    cube.rigid_body.friction = 0.7
    cube.rigid_body.restitution = 0.1
    crate.rigid_body.mass = 5.0
    # Collection instance: a "chair" collection instanced twice.
    chair = bpy.data.collections.new("chair_src")
    bpy.ops.mesh.primitive_cube_add(size=45.0, location=(0, 0, 22.5))
    seat = bpy.context.active_object
    seat.name = "chair_seat"
    for c in list(seat.users_collection):
        c.objects.unlink(seat)
    chair.objects.link(seat)
    bpy.ops.mesh.primitive_cylinder_add(radius=3.0, depth=45.0, location=(0, 0, 45.0 + 22.5))
    back = bpy.context.active_object
    back.name = "chair_back"
    for c in list(back.users_collection):
        c.objects.unlink(back)
    chair.objects.link(back)
    for i, x in enumerate((-200.0, -300.0)):
        e = link(bpy.data.objects.new(f"chair_inst_{i}", None))
        e.instance_type = 'COLLECTION'
        e.instance_collection = chair
        e.location = (x, 100.0, 0.0)
        e.rotation_euler = (0, 0, 0.3 * i)
    gn_ok = False
    try:
        bpy.ops.mesh.primitive_plane_add(size=100.0, location=(0, -300.0, 0))
        scat = bpy.context.active_object
        scat.name = "gn_scatter"
        ng = bpy.data.node_groups.new("scatter", 'GeometryNodeTree')
        ng.interface.new_socket("Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
        ng.interface.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
        nin = ng.nodes.new('NodeGroupInput')
        nout = ng.nodes.new('NodeGroupOutput')
        line = ng.nodes.new('GeometryNodeMeshLine')
        line.inputs["Count"].default_value = 3
        line.inputs["Offset"].default_value = (30.0, 0.0, 0.0)
        ico = ng.nodes.new('GeometryNodeMeshIcoSphere')
        ico.inputs["Radius"].default_value = 5.0
        iop = ng.nodes.new('GeometryNodeInstanceOnPoints')
        ng.links.new(line.outputs["Mesh"], iop.inputs["Points"])
        ng.links.new(ico.outputs["Mesh"], iop.inputs["Instance"])
        ng.links.new(iop.outputs["Instances"], nout.inputs[0])
        md = scat.modifiers.new("GN", 'NODES')
        md.node_group = ng
        gn_ok = True
        _ = nin
    except Exception as e:  # noqa: BLE001
        print("GN instances unavailable:", e, file=sys.stderr)
    add_camera(sc, loc=(600.0, -700.0, 300.0), target=(0, 0, 50.0), animate=True)
    add_light()
    return {"unit_cube": "unit_cube", "bu_to_m": 0.01, "rigid": ["unit_cube", "crate", "floor"],
            "collection_instances": 2, "gn_instances": 3 if gn_ok else 0}


def parts_glb(out):
    """A small GLB of new parts (metres, glTF Y-up) for parts.push."""
    reset()
    bpy.ops.mesh.primitive_cube_add(size=0.3, location=(0.0, 0.0, 0.15))
    bpy.context.active_object.name = "part_box"
    bpy.ops.mesh.primitive_cylinder_add(radius=0.04, depth=0.1, location=(0.5, 0.0, 0.05))
    bpy.context.active_object.name = "part_mug"
    path = os.path.join(out, "parts.glb")
    bpy.ops.export_scene.gltf(filepath=path, export_format='GLB')
    return path


BUILDERS = {
    "mixamo": lambda: mixamo(False),
    "mixamo_scaled": lambda: mixamo(True),
    "rotmodes": rotmodes,
    "user_anim": user_anim,
    "rigify": rigify,
    "physics": physics,
}


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    out = os.path.abspath(argv[0])
    names = argv[1:] or list(BUILDERS)
    os.makedirs(out, exist_ok=True)
    meta_path = os.path.join(out, "fixtures.json")
    meta = json.load(open(meta_path)) if os.path.exists(meta_path) else {}
    for n in names:
        info = BUILDERS[n]()
        path = os.path.join(out, n + ".blend")
        bpy.ops.wm.save_as_mainfile(filepath=path, compress=False)
        info["path"] = path
        info["blender_version"] = list(bpy.app.version)
        meta[n] = info
        print("fixture", n, "->", path, file=sys.stderr)
    meta["parts_glb"] = parts_glb(out)
    with open(meta_path, "w") as f:
        json.dump(meta, f, indent=1, sort_keys=True)


if __name__ == "__main__":
    main()
