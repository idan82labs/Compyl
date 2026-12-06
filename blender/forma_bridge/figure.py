# SPDX-License-Identifier: GPL-3.0-or-later
"""figure: create an engine-built human figure in Blender from data, and read it back.

Fixed commands only; no code from the request is executed.

* ``figure.create`` reads a ``forma-figure/1`` exchange file (JSON, metres, Z up, facing −Y;
  format in ``docs/world/figures.md`` §7) and builds, under one collection named after the
  figure: an armature (one edit bone per bone: head, tail, and roll from the bone's Z axis;
  parents as given; ``use_deform`` as given), a mesh object (quads, one UV layer, material
  slots with Principled BSDF settings from the file) parented to the armature with an
  Armature modifier, and one vertex group per weighted bone. Optionally saves a ``.blend``.
* For a ``forma-figure/2`` file (a whole person) it also builds: one skin material per region
  with the baked albedo, roughness and height (bump) maps when the file names them, a
  render-only Mask modifier for the skin under garments, the eyes, mouth and garments as
  skinned meshes (garment drape data kept as the object property ``forma_drape``), the hair
  as a Curves object with a Principled Hair BSDF (melanin parametrisation) following the head
  bone, and the expression poses as keyframes on the armature, one frame per pose, with
  timeline markers named after them.
* ``figure.sample`` returns positions of the evaluated (deformed) mesh at a frame for listed
  vertices, so poses can be checked against the engine.
* ``figure.pull`` writes, for a figure created here (or any armature-skinned mesh), the
  mesh vertex positions, vertex-group weights and bone heads, tails and Z axes back to a
  JSON file, so the round trip can be checked against the engine's data.
"""

import json
import os

import bpy
from mathutils import Matrix, Vector

from .core import CTX, BridgeError, check_args

FORMAT = "forma-figure/1"
FORMATS = ("forma-figure/1", "forma-figure/2")


def _srgb_to_linear(c):
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def _load(path):
    real = CTX.jail.read_path(path, "path")
    with open(real, "r", encoding="utf-8") as f:
        doc = json.load(f)
    if doc.get("format") not in FORMATS:
        raise BridgeError("BAD_FORMAT", f"expected format {FORMATS}", got=str(doc.get("format")))
    return doc, os.path.dirname(path)


def _material(spec, prefix="figure", maps=None):
    name = f"{prefix}_{spec['name']}"
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf is None:
        bsdf = mat.node_tree.nodes.new("ShaderNodeBsdfPrincipled")
    rgb = [_srgb_to_linear(float(c)) for c in spec.get("base_color", [0.7, 0.7, 0.7])]
    bsdf.inputs["Base Color"].default_value = (rgb[0], rgb[1], rgb[2], 1.0)
    bsdf.inputs["Roughness"].default_value = float(spec.get("roughness", 0.5))
    sw = float(spec.get("subsurface_weight", 0.0))
    if "Subsurface Weight" in bsdf.inputs:
        bsdf.inputs["Subsurface Weight"].default_value = sw
    if sw > 0.0:
        r = spec.get("subsurface_radius", [1.0, 0.2, 0.1])
        if "Subsurface Radius" in bsdf.inputs:
            bsdf.inputs["Subsurface Radius"].default_value = (float(r[0]), float(r[1]), float(r[2]))
        if "Subsurface Scale" in bsdf.inputs:
            bsdf.inputs["Subsurface Scale"].default_value = float(spec.get("subsurface_scale", 0.01))
    tw = float(spec.get("transmission", 0.0))
    if tw > 0.0 and "Transmission Weight" in bsdf.inputs:
        bsdf.inputs["Transmission Weight"].default_value = tw
    if "IOR" in bsdf.inputs and "ior" in spec:
        bsdf.inputs["IOR"].default_value = float(spec["ior"])
    if maps:
        nt = mat.node_tree
        img = nt.nodes.new("ShaderNodeTexImage")
        img.image = maps["albedo"]
        nt.links.new(img.outputs["Color"], bsdf.inputs["Base Color"])
        rough = nt.nodes.new("ShaderNodeTexImage")
        rough.image = maps["roughness"]
        nt.links.new(rough.outputs["Color"], bsdf.inputs["Roughness"])
        height = nt.nodes.new("ShaderNodeTexImage")
        height.image = maps["height"]
        bump = nt.nodes.new("ShaderNodeBump")
        bump.inputs["Distance"].default_value = float(maps["bump_distance"])
        nt.links.new(height.outputs["Color"], bump.inputs["Height"])
        nt.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    return mat


def _skin_maps(doc, base_dir):
    info = (doc.get("skin") or {}).get("maps")
    if not info:
        return None
    out = {"bump_distance": float(info.get("bump_distance", 0.0004))}
    for key, colour in (("albedo", "sRGB"), ("roughness", "Non-Color"), ("height", "Non-Color")):
        rel = os.path.join(base_dir, str(info[key]))
        real = CTX.jail.read_path(rel, key)
        img = bpy.data.images.load(real, check_existing=True)
        img.colorspace_settings.name = colour
        out[key] = img
    return out


def _skinned_mesh(name, coll, arm, verts, faces, weights, materials, face_material, prefix):
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(v) for v in verts], [], [tuple(f) for f in faces])
    for spec in materials:
        me.materials.append(_material(spec, prefix))
    if len(face_material) == len(me.polygons):
        me.polygons.foreach_set("material_index", face_material)
    me.update(calc_edges=True)
    obj = bpy.data.objects.new(name, me)
    coll.objects.link(obj)
    obj.parent = arm
    mod = obj.modifiers.new("Armature", "ARMATURE")
    mod.object = arm
    mod.use_deform_preserve_volume = True
    for bone, pairs in weights.items():
        vg = obj.vertex_groups.new(name=bone)
        for vi, w in pairs:
            vg.add([int(vi)], float(w), "REPLACE")
    return obj


def _hair(doc, name, coll, arm):
    h = doc.get("hair")
    if not h or not h.get("strands"):
        return None
    strands = [s for s in h["strands"] if len(s) >= 2]
    curves = bpy.data.hair_curves.new(name + "_hair")
    curves.add_curves([len(s) for s in strands])
    flat = [c for s in strands for p in s for c in p]
    curves.position_data.foreach_set("vector", flat)
    r0, r1 = float(h["root_radius"]), float(h["tip_radius"])
    radii = []
    for s in strands:
        n = len(s)
        radii.extend(r0 + (r1 - r0) * i / (n - 1) for i in range(n))
    attr = curves.attributes.get("radius") or curves.attributes.new("radius", "FLOAT", "POINT")
    attr.data.foreach_set("value", radii)
    mat = bpy.data.materials.new(name + "_hair")
    mat.use_nodes = True
    nt = mat.node_tree
    for node in list(nt.nodes):
        if node.type != "OUTPUT_MATERIAL":
            nt.nodes.remove(node)
    out = next(n for n in nt.nodes if n.type == "OUTPUT_MATERIAL")
    hb = nt.nodes.new("ShaderNodeBsdfHairPrincipled")
    hb.parametrization = "MELANIN"
    hb.inputs["Melanin"].default_value = float(h["melanin"])
    hb.inputs["Melanin Redness"].default_value = float(h["redness"])
    nt.links.new(hb.outputs[0], out.inputs["Surface"])
    curves.materials.append(mat)
    obj = bpy.data.objects.new(name + "_hair", curves)
    coll.objects.link(obj)
    bone = h.get("bone", "head")
    if bone in arm.data.bones:
        obj.parent = arm
        obj.parent_type = "BONE"
        obj.parent_bone = bone
        bpy.context.view_layer.update()
        obj.matrix_world = Matrix.Identity(4)
    return obj


def _poses(doc, arm):
    poses = doc.get("poses") or []
    if not poses:
        return 0
    scene = bpy.context.scene
    arm.animation_data_create()
    for pb in arm.pose.bones:
        pb.rotation_mode = "QUATERNION"
    for pose in poses:
        frame = int(pose["frame"])
        for pb in arm.pose.bones:
            q = pose["bones"].get(pb.name)
            pb.rotation_quaternion = tuple(q) if q else (1.0, 0.0, 0.0, 0.0)
            pb.keyframe_insert("rotation_quaternion", frame=frame)
        scene.timeline_markers.new(str(pose["name"]), frame=frame)
    scene.frame_start = 1
    scene.frame_end = max(int(p["frame"]) for p in poses)
    scene.frame_set(1)
    return len(poses)


def cmd_create(args):
    check_args(args, required={"path": "str"}, optional={"name": "str", "save": "str",
                                                         "overwrite": "bool"})
    doc, base_dir = _load(args["path"])
    name = args.get("name") or doc.get("name") or "figure"
    if bpy.data.objects.get(name) or bpy.data.objects.get(name + "_rig"):
        raise BridgeError("EXISTS", "an object with this figure name exists", name=name)
    verts = doc["vertices"]
    faces = doc["faces"]
    bones = doc["bones"]

    coll = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(coll)

    # Armature.
    arm_data = bpy.data.armatures.new(name + "_rig")
    arm = bpy.data.objects.new(name + "_rig", arm_data)
    coll.objects.link(arm)
    bpy.context.view_layer.objects.active = arm
    bpy.ops.object.mode_set(mode="EDIT")
    eb = arm_data.edit_bones
    made = {}
    for b in bones:
        e = eb.new(b["name"])
        e.head = Vector(b["head"])
        e.tail = Vector(b["tail"])
        e.align_roll(Vector(b["z_axis"]))
        e.use_deform = bool(b.get("deform", True))
        made[b["name"]] = e
    for b in bones:
        if b.get("parent"):
            made[b["name"]].parent = made[b["parent"]]
            made[b["name"]].use_connect = False
    bpy.ops.object.mode_set(mode="OBJECT")

    # Mesh.
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(v) for v in verts], [], [tuple(f) for f in faces])
    uvs = doc.get("uvs") or []
    face_uvs = doc.get("face_uvs") or []
    if uvs and len(face_uvs) == len(faces):
        layer = me.uv_layers.new(name="UVMap")
        k = 0
        for poly, fu in zip(me.polygons, face_uvs):
            for j, li in enumerate(poly.loop_indices):
                u, v = uvs[fu[j]]
                layer.data[li].uv = (u, v)
            k += 1
    maps = _skin_maps(doc, base_dir)
    for spec in doc.get("materials", []):
        me.materials.append(_material(spec, "figure", maps))
    fm = doc.get("face_material") or []
    if len(fm) == len(me.polygons):
        me.polygons.foreach_set("material_index", fm)
    me.update(calc_edges=True)
    obj = bpy.data.objects.new(name, me)
    coll.objects.link(obj)
    obj.parent = arm
    mod = obj.modifiers.new("Armature", "ARMATURE")
    mod.object = arm
    mod.use_deform_preserve_volume = True  # dual-quaternion, matching the engine's DQS
    for bone, pairs in doc.get("weights", {}).items():
        vg = obj.vertex_groups.new(name=bone)
        for vi, w in pairs:
            vg.add([int(vi)], float(w), "REPLACE")

    hidden = doc.get("hidden_faces") or []
    if hidden:
        # Skin under garments: masked at render time only (vertex indices stay intact).
        hid = set(int(i) for i in hidden)
        shown = set()
        for i, f in enumerate(faces):
            if i not in hid:
                shown.update(f)
        under = sorted({v for i in hid for v in faces[i]} - shown)
        vg = obj.vertex_groups.new(name="garment_hidden")
        vg.add(under, 1.0, "REPLACE")
        mask = obj.modifiers.new("garment_hidden", "MASK")
        mask.vertex_group = "garment_hidden"
        mask.invert_vertex_group = True
        mask.show_viewport = False
    parts = []
    for p in doc.get("parts") or []:
        po = _skinned_mesh(f"{name}_{p['name']}", coll, arm, p["vertices"], p["faces"],
                           p.get("weights", {}), p.get("materials", []),
                           p.get("face_material", []), f"{name}_{p['name']}")
        if p.get("drape") is not None:
            po["forma_drape"] = json.dumps(p["drape"])
        parts.append(po.name)
    hair = _hair(doc, name, coll, arm)
    n_poses = _poses(doc, arm)

    out = {"mesh": obj.name, "armature": arm.name, "collection": coll.name,
           "parts": parts, "hair": hair.name if hair else None, "poses": n_poses,
           "vertices": len(me.vertices), "faces": len(me.polygons), "bones": len(arm_data.bones),
           "vertex_groups": len(obj.vertex_groups), "materials": len(me.materials)}
    if args.get("save"):
        p = CTX.jail.write_path(args["save"], "save")
        if not p.lower().endswith(".blend"):
            raise BridgeError("BAD_ARGS", "save must end in .blend")
        if os.path.exists(p) and not args.get("overwrite", False):
            raise BridgeError("EXISTS", "save target exists; pass overwrite: true")
        os.makedirs(os.path.dirname(p), exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=p, copy=True)
        CTX.artifact(p, "blend")
        out["saved"] = CTX.jail.rel(p)
    return out


def cmd_pull(args):
    check_args(args, required={"name": "str", "out": "str"})
    obj = bpy.data.objects.get(args["name"])
    if obj is None or obj.type != "MESH":
        raise BridgeError("NOT_FOUND", "no mesh object with that name", name=args["name"])
    arm = obj.parent if obj.parent is not None and obj.parent.type == "ARMATURE" else None
    if arm is None:
        raise BridgeError("NOT_FOUND", "the mesh has no armature parent")
    me = obj.data
    verts = [list(v.co) for v in me.vertices]
    names = {vg.index: vg.name for vg in obj.vertex_groups}
    weights = {}
    for v in me.vertices:
        for g in v.groups:
            weights.setdefault(names[g.group], []).append([v.index, g.weight])
    bones = []
    for b in arm.data.bones:
        m = b.matrix_local
        bones.append({"name": b.name, "parent": b.parent.name if b.parent else None,
                      "head": list(b.head_local), "tail": list(b.tail_local),
                      "z_axis": [m[0][2], m[1][2], m[2][2]], "deform": b.use_deform})
    p = CTX.jail.write_path(args["out"], "out")
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p, "w", encoding="utf-8") as f:
        json.dump({"format": FORMAT + "+pull", "vertices": verts, "bones": bones,
                   "weights": weights, "faces": [list(pl.vertices) for pl in me.polygons]}, f)
    CTX.artifact(p, "json")
    return {"out": CTX.jail.rel(p), "vertices": len(verts), "bones": len(bones)}


def cmd_sample(args):
    check_args(args, required={"name": "str", "frame": "int", "vertices": "any"})
    if not isinstance(args["vertices"], list) or not all(
            isinstance(i, int) and not isinstance(i, bool) for i in args["vertices"]):
        raise BridgeError("BAD_ARGS", "vertices must be a list of integers")
    obj = bpy.data.objects.get(args["name"])
    if obj is None or obj.type != "MESH":
        raise BridgeError("NOT_FOUND", "no mesh object with that name", name=args["name"])
    ids = [int(i) for i in args["vertices"]]
    if any(i < 0 or i >= len(obj.data.vertices) for i in ids):
        raise BridgeError("BAD_ARGS", "vertex index out of range")
    bpy.context.scene.frame_set(int(args["frame"]))
    dg = bpy.context.evaluated_depsgraph_get()
    ev = obj.evaluated_get(dg)
    me = ev.to_mesh()
    try:
        mw = obj.matrix_world
        pts = [list(mw @ me.vertices[i].co) for i in ids]
    finally:
        ev.to_mesh_clear()
    return {"frame": int(args["frame"]), "positions": pts}


COMMANDS = {"figure.create": cmd_create, "figure.pull": cmd_pull, "figure.sample": cmd_sample}
