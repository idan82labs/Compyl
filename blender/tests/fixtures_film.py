# SPDX-License-Identifier: GPL-3.0-or-later
"""Fixtures for the film (snapshot) tests, built by script; no binary assets committed.

    python fixtures_film.py OUT_DIR [name ...]

Names:
  film_smooth   UE-style humanoid (root control bone, deform twist bones that map to no
                role), smooth capsule skin with distance weights (up to 8 influences),
                an unweighted badge, armature rotated/translated/scaled 1.1, mesh object
                with its own offset; two materials, mixed smooth/flat shading.
  film_dq       film_smooth with "Preserve Volume" (dual quaternion) on the modifier.
  film_big      film_smooth at ~240k triangles (timing).
  film_scene    a shot: floor, metal crate, emissive shade, textured box, keyed ball,
                mirrored object, hidden and collection-excluded objects, a collection
                instance, all four light kinds (+ a hidden one), a world, an animated
                camera, and the film_smooth character with keyed bones.
Writes OUT_DIR/<name>.blend and merges OUT_DIR/fixtures_film.json."""

import json
import math
import os
import sys

import bpy  # noqa: I001
from mathutils import Euler, Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fixtures as fx  # noqa: E402

UE = {"Hips": "pelvis", "Spine": "spine_01", "Spine1": "spine_02", "Spine2": "spine_03",
      "Neck": "neck_01", "Head": "head", "LeftShoulder": "clavicle_l",
      "LeftArm": "upperarm_l", "LeftForeArm": "lowerarm_l", "LeftHand": "hand_l",
      "RightShoulder": "clavicle_r", "RightArm": "upperarm_r", "RightForeArm": "lowerarm_r",
      "RightHand": "hand_r", "LeftUpLeg": "thigh_l", "LeftLeg": "calf_l",
      "LeftFoot": "foot_l", "LeftToeBase": "ball_l", "RightUpLeg": "thigh_r",
      "RightLeg": "calf_r", "RightFoot": "foot_r", "RightToeBase": "ball_r"}
TWIST = {"upperarm_twist_01_l": "upperarm_l", "lowerarm_twist_01_l": "lowerarm_l",
         "upperarm_twist_01_r": "upperarm_r", "lowerarm_twist_01_r": "lowerarm_r",
         "thigh_twist_01_l": "thigh_l", "thigh_twist_01_r": "thigh_r"}
RADIUS = {"pelvis": 0.13, "spine_01": 0.12, "spine_02": 0.13, "spine_03": 0.14,
          "neck_01": 0.05, "head": 0.09, "clavicle_l": 0.05, "clavicle_r": 0.05,
          "upperarm_l": 0.045, "upperarm_r": 0.045, "lowerarm_l": 0.038,
          "lowerarm_r": 0.038, "hand_l": 0.035, "hand_r": 0.035, "thigh_l": 0.075,
          "thigh_r": 0.075, "calf_l": 0.055, "calf_r": 0.055, "foot_l": 0.04,
          "foot_r": 0.04, "ball_l": 0.03, "ball_r": 0.03}


def ue_bones():
    """(name, head, tail, parent, connect) in character metres."""
    out = [("root", (0, 0, 0), (0, 0.25, 0), None, False)]
    for n, h, t, p, c in fx.HUMANOID:
        out.append((UE[n], h, t, UE[p] if p else "root", c))
    pos = {b[0]: b for b in out}
    for tw, par in TWIST.items():
        _n, h, t, _p, _c = pos[par]
        mid = tuple((a + b) / 2 for a, b in zip(h, t))
        out.append((tw, mid, t, par, False))
    return out


def capsule(bm_verts, bm_faces, a, b, r, seg, rings, caps=4):
    """Append a capsule mesh (lists of verts/faces) around segment a-b, radius r."""
    a, b = Vector(a), Vector(b)
    axis = b - a
    L = axis.length
    q = axis.to_track_quat('Z', 'Y')
    rows = []
    # Bottom cap, cylinder rings, top cap: (z along axis, radius).
    for i in range(caps - 1, 0, -1):
        th = (math.pi / 2) * i / caps
        rows.append((-r * math.sin(th), r * math.cos(th)))
    for i in range(rings + 1):
        rows.append((L * i / rings, r))
    for i in range(1, caps):
        th = (math.pi / 2) * i / caps
        rows.append((L + r * math.sin(th), r * math.cos(th)))
    base = len(bm_verts)
    bm_verts.append(a + q @ Vector((0, 0, -r)))
    for z, rr in rows:
        for k in range(seg):
            ang = 2 * math.pi * k / seg
            bm_verts.append(a + q @ Vector((rr * math.cos(ang), rr * math.sin(ang), z)))
    bm_verts.append(a + q @ Vector((0, 0, L + r)))
    top = len(bm_verts) - 1
    first = base + 1
    for k in range(seg):
        bm_faces.append((base, first + (k + 1) % seg, first + k))
    for i in range(len(rows) - 1):
        r0 = first + i * seg
        r1 = r0 + seg
        for k in range(seg):
            k1 = (k + 1) % seg
            bm_faces.append((r0 + k, r0 + k1, r1 + k1, r1 + k))
    last = first + (len(rows) - 1) * seg
    for k in range(seg):
        bm_faces.append((last + k, last + (k + 1) % seg, top))


def seg_dist(p, a, b):
    ab = b - a
    t = max(0.0, min(1.0, (p - a).dot(ab) / max(ab.length_squared, 1e-12)))
    return (p - (a + ab * t)).length


def smooth_character(name="Armature", seg=20, rings=6, preserve_volume=False,
                     arm_loc=(0.3, -0.2, 0.05), arm_rot_z=25.0, arm_scale=1.1):
    bones = ue_bones()
    rig = fx.build_armature(name, bones)
    arm = rig.data
    arm.bones["root"].use_deform = False
    deform = [b.name for b in arm.bones if b.use_deform]
    verts, faces, owner = [], [], []
    for bn in deform:
        b = arm.bones[bn]
        if bn in TWIST:
            continue  # twist bones get weights only, no geometry of their own
        r = RADIUS.get(bn, 0.04)
        n0 = len(verts)
        capsule(verts, faces, b.head_local, b.tail_local, r, seg, rings)
        owner += [bn] * (len(verts) - n0)
    n_body = len(verts)
    n_body_faces = len(faces)
    # Unweighted badge on the chest (vertices with no deform weight).
    capsule(verts, faces, (0.0, -0.16, 1.36), (0.0, -0.16, 1.40), 0.025, 8, 1, caps=2)
    me = bpy.data.meshes.new("Body_mesh")
    me.from_pydata([tuple(v) for v in verts], [], faces)
    me.update()
    ob = fx.link(bpy.data.objects.new("Body", me))
    groups = {bn: ob.vertex_groups.new(name=bn) for bn in deform}
    segs = {bn: (arm.bones[bn].head_local.copy(), arm.bones[bn].tail_local.copy())
            for bn in deform}
    for vi in range(n_body):
        p = Vector(verts[vi])
        ws = []
        for bn in deform:
            d = seg_dist(p, *segs[bn])
            ws.append((1.0 / (d + 0.01) ** 4, bn))
        ws.sort(key=lambda t: (-t[0], t[1]))
        tot = sum(w for w, _ in ws[:8])
        for w, bn in ws[:8]:
            w = w / tot
            if w >= 0.004:
                groups[bn].add([vi], w, 'REPLACE')
    # Materials: skin + emissive badge; body smooth, badge flat.
    skin = bpy.data.materials.new("skin")
    if skin.node_tree is None:
        skin.use_nodes = True
    p = next(n for n in skin.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
    p.inputs["Base Color"].default_value = (0.8, 0.55, 0.45, 1.0)
    p.inputs["Roughness"].default_value = 0.6
    badge = bpy.data.materials.new("badge")
    if badge.node_tree is None:
        badge.use_nodes = True
    p = next(n for n in badge.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
    p.inputs["Base Color"].default_value = (0.1, 0.1, 0.9, 1.0)
    p.inputs["Emission Color"].default_value = (0.2, 0.4, 1.0, 1.0)
    p.inputs["Emission Strength"].default_value = 3.0
    me.materials.append(skin)
    me.materials.append(badge)
    for i, poly in enumerate(me.polygons):
        body = i < n_body_faces
        poly.material_index = 0 if body else 1
        poly.use_smooth = body
    ob.parent = rig
    ob.matrix_parent_inverse = Matrix.Identity(4)
    # Mesh object with its own offset; compensate the vertices so the body stays put.
    off = Matrix.Translation((0.0, 0.02, -0.01)) @ Matrix.Rotation(0.05, 4, 'Z')
    me.transform(off.inverted())
    ob.matrix_basis = off
    md = ob.modifiers.new("Armature", 'ARMATURE')
    md.object = rig
    md.use_deform_preserve_volume = preserve_volume
    rig.location = arm_loc
    rig.rotation_euler = (0.0, 0.0, math.radians(arm_rot_z))
    rig.scale = (arm_scale,) * 3
    return rig, ob


def film_smooth(preserve_volume=False, seg=20, rings=6):
    sc = fx.reset()
    sc.unit_settings.system = 'METRIC'
    rig, ob = smooth_character(seg=seg, rings=rings, preserve_volume=preserve_volume)
    fx.floor()
    fx.add_camera(sc)
    fx.add_light()
    nt = sum(len(p.vertices) - 2 for p in ob.data.polygons)
    return {"armature": rig.name, "mesh": ob.name, "n_tris": nt,
            "preserve_volume": preserve_volume, "twist_bones": sorted(TWIST),
            "unweighted": "badge"}


def principled(name, base, rough=0.5, metal=0.0, emit=None, strength=0.0):
    m = bpy.data.materials.new(name)
    if m.node_tree is None:
        m.use_nodes = True
    p = next(n for n in m.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
    p.inputs["Base Color"].default_value = (*base, 1.0)
    p.inputs["Roughness"].default_value = rough
    p.inputs["Metallic"].default_value = metal
    if emit is not None:
        p.inputs["Emission Color"].default_value = (*emit, 1.0)
        p.inputs["Emission Strength"].default_value = strength
    return m


def cube(name, size, loc, mat=None, rot=(0, 0, 0), scale=(1, 1, 1)):
    bpy.ops.mesh.primitive_cube_add(size=size, location=loc, rotation=rot)
    ob = bpy.context.active_object
    ob.name = name
    ob.scale = scale
    if mat is not None:
        ob.data.materials.append(mat)
    return ob


def film_scene():
    sc = fx.reset()
    sc.unit_settings.system = 'METRIC'
    sc.frame_start, sc.frame_end = 1, 24
    sc.render.resolution_x, sc.render.resolution_y = 480, 270
    rig, body = smooth_character()
    # Keyed bones (so the pulled bone samples drive the character).
    for bn, axis, amp in [("lowerarm_l", 'X', 1.2), ("upperarm_r", 'Z', -0.8),
                          ("calf_l", 'X', -1.4), ("spine_02", 'Y', 0.4)]:
        pb = rig.pose.bones[bn]
        pb.rotation_mode = 'QUATERNION'
        for f, a in [(1, 0.0), (12, amp), (24, amp * 0.3)]:
            pb.rotation_quaternion = Euler(tuple(a if ax == axis else 0.0 for ax in "XYZ")
                                           ).to_quaternion()
            pb.keyframe_insert("rotation_quaternion", frame=f)
    fl = fx.floor(size=8.0)
    fl.data.materials.append(principled("floor_mat", (0.5, 0.5, 0.45), rough=0.8))
    cube("crate", 0.5, (1.2, 0.8, 0.25), principled("metal", (0.9, 0.6, 0.3), 0.2, 1.0),
         rot=(0, 0, 0.4))
    shade = principled("shade_glow", (0.9, 0.9, 0.8), emit=(1.0, 0.8, 0.5), strength=5.0)
    bpy.ops.mesh.primitive_uv_sphere_add(radius=0.15, location=(-1.0, 0.9, 1.2))
    sh = bpy.context.active_object
    sh.name = "lamp_shade"
    sh.data.materials.append(shade)
    bpy.ops.object.shade_smooth()
    # Emission-shader material on a small panel.
    em = bpy.data.materials.new("panel_emit")
    if em.node_tree is None:
        em.use_nodes = True
    nt = em.node_tree
    for n in list(nt.nodes):
        if n.type == 'BSDF_PRINCIPLED':
            nt.nodes.remove(n)
    e = nt.nodes.new('ShaderNodeEmission')
    e.inputs["Color"].default_value = (0.2, 1.0, 0.3, 1.0)
    e.inputs["Strength"].default_value = 2.0
    out = next(n for n in nt.nodes if n.type == 'OUTPUT_MATERIAL')
    nt.links.new(e.outputs[0], out.inputs["Surface"])
    cube("panel", 0.3, (-1.4, -0.6, 0.6), em, scale=(1.0, 0.1, 1.0))
    # Textured box (image texture into Base Color: approximated).
    tex = principled("textured", (0.3, 0.3, 0.3))
    img = bpy.data.images.new("checker", 16, 16, alpha=False)
    img.generated_type = 'COLOR_GRID'
    tn = tex.node_tree.nodes.new('ShaderNodeTexImage')
    tn.image = img
    pb = next(n for n in tex.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
    tex.node_tree.links.new(tn.outputs["Color"], pb.inputs["Base Color"])
    cube("textured_box", 0.35, (0.9, -0.9, 0.175), tex)
    # Keyed ball.
    bpy.ops.mesh.primitive_ico_sphere_add(radius=0.12, subdivisions=2, location=(-0.8, -0.4, 0.12))
    ball = bpy.context.active_object
    ball.name = "ball"
    ball.data.materials.append(principled("ball_red", (0.8, 0.05, 0.05), 0.4))
    for f, loc in [(1, (-0.8, -0.4, 0.12)), (12, (-0.2, -0.6, 0.9)), (24, (0.5, -0.8, 0.12))]:
        ball.location = loc
        ball.rotation_euler = (0.0, f * 0.1, f * 0.05)
        ball.keyframe_insert("location", frame=f)
        ball.keyframe_insert("rotation_euler", frame=f)
    # Mirrored object (negative scale), no material.
    cube("mirrored", 0.3, (-1.5, 1.4, 0.15), None, scale=(-1.0, 1.5, 1.0))
    # Hidden from render, and excluded via a render-disabled collection.
    cube("hidden_box", 0.3, (0.0, 1.6, 0.15)).hide_render = True
    coll = bpy.data.collections.new("no_render")
    sc.collection.children.link(coll)
    coll.hide_render = True
    ex = cube("excluded_box", 0.3, (0.4, 1.6, 0.15))
    for c in list(ex.users_collection):
        c.objects.unlink(ex)
    coll.objects.link(ex)
    # Collection instance of a pot.
    pot = bpy.data.collections.new("pot_src")
    bpy.ops.mesh.primitive_cylinder_add(radius=0.1, depth=0.2, location=(0, 0, 0.1))
    pc = bpy.context.active_object
    pc.name = "pot"
    pc.data.materials.append(principled("pot_clay", (0.6, 0.3, 0.15), 0.9))
    for c in list(pc.users_collection):
        c.objects.unlink(pc)
    pot.objects.link(pc)
    inst = fx.link(bpy.data.objects.new("pot_inst", None))
    inst.instance_type = 'COLLECTION'
    inst.instance_collection = pot
    inst.location = (1.6, -0.2, 0.0)
    # Lights.
    def light(name, kind, loc, rot=(0, 0, 0), **kw):
        ld = bpy.data.lights.new(name, kind)
        for k, v in kw.items():
            setattr(ld, k, v)
        lo = fx.link(bpy.data.objects.new(name, ld))
        lo.location = loc
        lo.rotation_euler = rot
        return lo
    light("sun", 'SUN', (0, 0, 5), (0.6, 0.2, 0.8), energy=3.0, angle=0.05,
          color=(1.0, 0.95, 0.9))
    light("bulb", 'POINT', (-1.0, 0.9, 1.6), energy=500.0, shadow_soft_size=0.1,
          use_temperature=True, temperature=3200.0)
    light("spot", 'SPOT', (2.0, -2.0, 2.5), (0.9, 0.0, 0.7), energy=800.0,
          spot_size=math.radians(50.0), spot_blend=0.3, shadow_soft_size=0.05)
    a = light("softbox", 'AREA', (-2.0, -1.5, 2.0), (0.8, 0.0, -0.9), energy=200.0,
              shape='RECTANGLE', size=1.0, size_y=0.5, exposure=1.0)
    a.scale = (1.5, 1.5, 1.0)
    light("disk", 'AREA', (0.0, 2.0, 2.5), (-0.7, 0.0, 0.0), energy=50.0, shape='DISK',
          size=0.4, normalize=False)
    light("hidden_light", 'POINT', (0, 0, 3), energy=1000.0).hide_render = True
    # World.
    w = bpy.data.worlds.new("World")
    sc.world = w
    if w.node_tree is None:
        w.use_nodes = True
    bg = next(n for n in w.node_tree.nodes if n.type == 'BACKGROUND')
    bg.inputs["Color"].default_value = (0.05, 0.07, 0.1, 1.0)
    bg.inputs["Strength"].default_value = 1.5
    # Animated camera: vertical fit, shift, keyed location and lens.
    cam = fx.add_camera(sc, loc=(3.0, -4.5, 1.7), target=(0.2, 0.0, 0.9), lens=40.0,
                        animate=True)
    cam.data.sensor_fit = 'VERTICAL'
    cam.data.shift_y = -0.05
    sc.frame_set(1)
    return {"armature": rig.name, "mesh": body.name, "frames": [1, 24]}


BUILDERS = {
    "film_smooth": lambda: film_smooth(False),
    "film_dq": lambda: film_smooth(True),
    "film_big": lambda: film_smooth(False, seg=96, rings=50),
    "film_scene": film_scene,
}


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    out = os.path.abspath(argv[0])
    names = argv[1:] or list(BUILDERS)
    os.makedirs(out, exist_ok=True)
    meta_path = os.path.join(out, "fixtures_film.json")
    meta = json.load(open(meta_path)) if os.path.exists(meta_path) else {}
    for n in names:
        info = BUILDERS[n]()
        path = os.path.join(out, n + ".blend")
        bpy.ops.wm.save_as_mainfile(filepath=path, compress=False)
        info["path"] = path
        meta[n] = info
        print("fixture", n, "->", path, file=sys.stderr)
    with open(meta_path, "w") as f:
        json.dump(meta, f, indent=1, sort_keys=True)


if __name__ == "__main__":
    main()
