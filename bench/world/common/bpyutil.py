"""Small bpy helpers (Blender 5.x). Only imported inside a bpy process."""
import math

import bpy  # noqa: I001 (bpy must be imported before bmesh)
import bmesh
import mathutils


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.unit_settings.system = "METRIC"
    sc.unit_settings.scale_length = 1.0
    return sc


def material(name, rgba, roughness=0.6):
    m = bpy.data.materials.get(name)
    if m is None:
        m = bpy.data.materials.new(name)
        m.diffuse_color = rgba
        m.use_nodes = True
        bsdf = m.node_tree.nodes.get("Principled BSDF")
        if bsdf is not None:
            bsdf.inputs["Base Color"].default_value = rgba
            bsdf.inputs["Roughness"].default_value = roughness
    return m


def _bm_to_object(bm, name, mat=None, collection=None):
    me = bpy.data.meshes.new(name + "_mesh")
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(name, me)
    (collection or bpy.context.scene.collection).objects.link(ob)
    if mat is not None:
        me.materials.append(mat)
    return ob


def add_box(bm, center, size, rot_z=0.0):
    """Append an axis-aligned (optionally z-rotated) closed box to a bmesh; returns its verts."""
    res = bmesh.ops.create_cube(bm, size=1.0)
    M = (
        mathutils.Matrix.Translation(center)
        @ mathutils.Matrix.Rotation(rot_z, 4, "Z")
        @ mathutils.Matrix.Diagonal((size[0], size[1], size[2], 1.0))
    )
    bmesh.ops.transform(bm, matrix=M, verts=res["verts"])
    return res["verts"]


def add_cylinder(bm, p0, p1, radius, segments=24):
    """Closed convex cylinder between p0 and p1."""
    p0 = mathutils.Vector(p0)
    p1 = mathutils.Vector(p1)
    d = p1 - p0
    res = bmesh.ops.create_cone(
        bm, cap_ends=True, cap_tris=False, segments=segments, radius1=radius, radius2=radius, depth=d.length
    )
    rot = d.to_track_quat("Z", "Y").to_matrix().to_4x4()
    M = mathutils.Matrix.Translation((p0 + p1) / 2) @ rot
    bmesh.ops.transform(bm, matrix=M, verts=res["verts"])
    return res["verts"]


def boxes_object(name, boxes, mat=None, collection=None):
    """One mesh object made of several closed convex boxes (loose parts). boxes: [(center, size[, rot_z])]."""
    bm = bmesh.new()
    for b in boxes:
        add_box(bm, *b)
    return _bm_to_object(bm, name, mat, collection)


def cylinder_object(name, p0, p1, radius, mat=None, segments=24, collection=None):
    bm = bmesh.new()
    add_cylinder(bm, p0, p1, radius, segments)
    return _bm_to_object(bm, name, mat, collection)


def set_origin_world(ob, point):
    """Move object origin to `point` (world) without moving geometry."""
    point = mathutils.Vector(point)
    off = ob.matrix_world.inverted() @ point
    ob.data.transform(mathutils.Matrix.Translation(-off))
    ob.matrix_world = ob.matrix_world @ mathutils.Matrix.Translation(off)


def look_at(ob, target, up="Y"):
    d = mathutils.Vector(target) - ob.location
    ob.rotation_euler = d.to_track_quat("-Z", up).to_euler()


def fcurves_of(obj):
    """All F-curves of the object's action (Blender 5 layered-action API, legacy fallback)."""
    ad = obj.animation_data
    if ad is None or ad.action is None:
        return []
    act = ad.action
    legacy = getattr(act, "fcurves", None)
    if legacy is not None and len(legacy):
        return list(legacy)
    out = []
    slot = ad.action_slot
    for layer in act.layers:
        for strip in layer.strips:
            cb = strip.channelbag(slot)
            if cb:
                out += list(cb.fcurves)
    return out


def set_linear(obj):
    for fc in fcurves_of(obj):
        for k in fc.keyframe_points:
            k.interpolation = "LINEAR"


def mat_to_list(M):
    return [[float(x) for x in row] for row in M]


def yaw_matrix(yaw):
    return mathutils.Matrix.Rotation(yaw, 4, "Z")


def heading_yaw(direction_xy):
    """Object yaw so that a character facing -Y at rest faces `direction_xy`."""
    dx, dy = direction_xy
    return math.atan2(dx, -dy)
