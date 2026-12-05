# SPDX-License-Identifier: GPL-3.0-or-later
"""figure: create an engine-built human figure in Blender from data, and read it back.

Fixed commands only; no code from the request is executed.

* ``figure.create`` reads a ``forma-figure/1`` exchange file (JSON, metres, Z up, facing −Y;
  format in ``docs/world/figures.md`` §7) and builds, under one collection named after the
  figure: an armature (one edit bone per bone: head, tail, and roll from the bone's Z axis;
  parents as given; ``use_deform`` as given), a mesh object (quads, one UV layer, material
  slots with Principled BSDF settings from the file) parented to the armature with an
  Armature modifier, and one vertex group per weighted bone. Optionally saves a ``.blend``.
* ``figure.pull`` writes, for a figure created here (or any armature-skinned mesh), the
  mesh vertex positions, vertex-group weights and bone heads, tails and Z axes back to a
  JSON file, so the round trip can be checked against the engine's data.
"""

import json
import os

import bpy
from mathutils import Vector

from .core import CTX, BridgeError, check_args

FORMAT = "forma-figure/1"


def _srgb_to_linear(c):
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def _load(path):
    real = CTX.jail.read_path(path, "path")
    with open(real, "r", encoding="utf-8") as f:
        doc = json.load(f)
    if doc.get("format") != FORMAT:
        raise BridgeError("BAD_FORMAT", f"expected format {FORMAT}", got=str(doc.get("format")))
    return doc


def _material(spec):
    name = f"figure_{spec['name']}"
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
    return mat


def cmd_create(args):
    check_args(args, required={"path": "str"}, optional={"name": "str", "save": "str",
                                                         "overwrite": "bool"})
    doc = _load(args["path"])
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
    for spec in doc.get("materials", []):
        me.materials.append(_material(spec))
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

    out = {"mesh": obj.name, "armature": arm.name, "collection": coll.name,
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


COMMANDS = {"figure.create": cmd_create, "figure.pull": cmd_pull}
