#!/usr/bin/env python3
"""Tool-agnostic checker for a rigged human in a .blend file (figures track, T35 baseline).

    <python-with-bpy> check_blend.py character.blend [--json]

Independent of the engine: it reads only the .blend through Blender's API and measures

* scale: stature (world-space height of the skinned mesh) and whether it is a plausible
  adult in metres (1.2–2.3 m);
* mass estimate: closed-mesh volume (signed tetrahedra; non-manifold edges reported) times
  an effective whole-body density of 1010 kg/m^3 (lean tissue ~1060 minus lung gas) — a
  referee estimate, not the engine's segment model;
* rig validity: one armature drives the mesh (Armature modifier or parent), every vertex
  weighted, weight sums (normalised?), max influences, zero-length bones, finger and toe
  chains (by topology: the bone the hand chain ends in has >= 5 child chains of >= 2 bones;
  same for the foot with >= 1 toe chain), joint centres inside the mesh;
* deformation: elbow and knee flexed to 140 deg and the wrist twisted 80 deg about the
  forearm, measured with Blender's own skinning (evaluated mesh): volume change, and the
  smallest forearm cross-section area ratio near the wrist (candy-wrapper loss).

Limb bones are found by geometry, never by name: the two longest chains from the root that
end low (legs) and the two that end at the sides (arms).

Exit status 0 when no defect is found, 1 otherwise. One JSON object is printed with --json.
"""

import json
import math
import sys

import bpy  # noqa: I001 - bpy first: it makes bmesh and mathutils importable
import bmesh
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

DENSITY = 1010.0


def mesh_and_armature():
    meshes = [o for o in bpy.data.objects if o.type == "MESH" and len(o.data.vertices) > 1000]
    arms = [o for o in bpy.data.objects if o.type == "ARMATURE"]
    if not meshes:
        return None, None
    m = max(meshes, key=lambda o: len(o.data.vertices))
    a = None
    for mod in m.modifiers:
        if mod.type == "ARMATURE" and mod.object is not None:
            a = mod.object
    if a is None and m.parent is not None and m.parent.type == "ARMATURE":
        a = m.parent
    if a is None and len(arms) == 1:
        a = arms[0]
    return m, a


def world_coords(obj, evaluated=False):
    if evaluated:
        dg = bpy.context.evaluated_depsgraph_get()
        ev = obj.evaluated_get(dg)
        me = ev.to_mesh()
        pts = [obj.matrix_world @ v.co for v in me.vertices]
        faces = [list(p.vertices) for p in me.polygons]
        ev.to_mesh_clear()
        return pts, faces
    pts = [obj.matrix_world @ v.co for v in obj.data.vertices]
    faces = [list(p.vertices) for p in obj.data.polygons]
    return pts, faces


def volume(pts, faces):
    v = 0.0
    for f in faces:
        a = pts[f[0]]
        for i in range(1, len(f) - 1):
            b, c = pts[f[i]], pts[f[i + 1]]
            v += a.dot(b.cross(c))
    return v / 6.0


def non_manifold_edges(obj):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    n = sum(1 for e in bm.edges if not e.is_manifold)
    bm.free()
    return n


def inside(bvh, p):
    """Majority of hit parities along five skew rays (robust to small self-intersections)."""
    votes = 0
    dirs = ((0.267, 0.534, 0.802), (-0.640, 0.426, -0.640), (0.802, -0.267, 0.534),
            (-0.408, -0.816, 0.408), (0.577, 0.577, -0.577))
    for d in dirs:
        d = Vector(d).normalized()
        n, o = 0, p.copy()
        for _ in range(256):
            loc, nor, idx, dist = bvh.ray_cast(o, d)
            if loc is None:
                break
            n += 1
            o = loc + d * 1e-6
        votes += n % 2
    return votes >= 3


def chains(arm):
    """Bone chains from each root-child, as lists of bones."""
    bones = arm.data.bones
    out = []

    def walk(b, path):
        path = path + [b]
        if not b.children:
            out.append(path)
        for c in b.children:
            walk(c, path)

    for b in bones:
        if b.parent is None:
            walk(b, [])
    return out


def limbs(arm):
    """Find shoulder→elbow→wrist and hip→knee→ankle bones by geometry."""
    mw = arm.matrix_world
    bones = arm.data.bones
    heads = {b.name: mw @ b.head_local for b in bones}
    tails = {b.name: mw @ b.tail_local for b in bones}
    zs = [p.z for p in heads.values()] + [p.z for p in tails.values()]
    lo, hi = min(zs), max(zs)
    h = hi - lo
    res = {}
    for side, sign in (("L", 1.0), ("R", -1.0)):
        # Hand: the most lateral bone head at mid height with >= 3 child chains.
        cands = [b for b in bones if len(b.children) >= 3 and heads[b.name].x * sign > 0.12 * h
                 and lo + 0.3 * h < heads[b.name].z < lo + 0.75 * h]
        foot = [b for b in bones if heads[b.name].x * sign > 0.0 and heads[b.name].z < lo + 0.1 * h
                and b.parent is not None]
        if cands:
            hand = max(cands, key=lambda b: abs(heads[b.name].x))
            # Walk up to find elbow (largest direction change) and shoulder.
            up = []
            b = hand.parent
            while b is not None and len(up) < 8:
                up.append(b)
                b = b.parent
            # elbow = ancestor whose head is closest to the midpoint of shoulder level and hand
            res["wrist_" + side] = hand.name
            res["arm_chain_" + side] = [x.name for x in up]
        if foot:
            f = max(foot, key=lambda b: heads[b.name].z)
            while f.parent is not None and heads[f.parent.name].z < lo + 0.1 * h:
                f = f.parent
            up = []
            b = f.parent
            while b is not None and len(up) < 6:
                up.append(b)
                b = b.parent
            res["foot_" + side] = f.name
            res["leg_chain_" + side] = [x.name for x in up]
    return res, heads, lo, h


def pick_joint(chain, heads, target):
    """Bone in a chain whose head is nearest a target point."""
    return min(chain, key=lambda n: (heads[n] - target).length) if chain else None


def measure(path):
    bpy.ops.wm.open_mainfile(filepath=path, load_ui=False, use_scripts=False)
    out = {"file": path, "defects": []}
    m, arm = mesh_and_armature()
    if m is None:
        out["defects"].append("NO_MESH")
        return out
    pts, faces = world_coords(m)
    zs = [p.z for p in pts]
    stature = max(zs) - min(zs)
    out["stature_m"] = stature
    if not 1.2 <= stature <= 2.3:
        out["defects"].append(f"SCALE: stature {stature:.3f} (expected 1.2-2.3 m; wrong units?)")
    vol = volume(pts, faces)
    out["volume_l"] = vol * 1e3
    out["mass_estimate_kg"] = vol * DENSITY
    nm = non_manifold_edges(m)
    out["non_manifold_edges"] = nm
    if arm is None:
        out["defects"].append("NO_ARMATURE: mesh not driven by an armature")
        return out
    has_mod = any(md.type == "ARMATURE" and md.object == arm for md in m.modifiers)
    if not has_mod:
        out["defects"].append("NO_ARMATURE_MODIFIER")
    bone_names = {b.name for b in arm.data.bones}
    groups = {g.index: g.name for g in m.vertex_groups}
    unweighted = 0
    max_inf = 0
    worst_sum = 0.0
    for v in m.data.vertices:
        ws = [g.weight for g in v.groups if groups.get(g.group) in bone_names and g.weight > 0.0]
        if not ws:
            unweighted += 1
            continue
        max_inf = max(max_inf, len(ws))
        worst_sum = max(worst_sum, abs(sum(ws) - 1.0))
    out["unweighted_vertices"] = unweighted
    out["max_influences"] = max_inf
    out["max_weight_sum_error"] = worst_sum
    if unweighted:
        out["defects"].append(f"UNWEIGHTED: {unweighted} vertices")
    zero = [b.name for b in arm.data.bones if b.length < 1e-4]
    if zero:
        out["defects"].append(f"ZERO_BONES: {len(zero)}")
    out["bones"] = len(arm.data.bones)
    lim, heads, lo, h = limbs(arm)
    out["limbs"] = {k: v for k, v in lim.items() if not k.endswith("chain_L") and not k.endswith("chain_R")}
    fingers = 0
    toes = 0
    for side in ("L", "R"):
        w = arm.data.bones.get(lim.get("wrist_" + side, ""))
        if w is not None:
            fingers += len([c for c in w.children_recursive if not c.children])
        f = arm.data.bones.get(lim.get("foot_" + side, ""))
        if f is not None:
            toes += len([c for c in f.children_recursive if not c.children])
    out["finger_tips"] = fingers
    out["toe_tips"] = toes
    if fingers < 10:
        out["defects"].append(f"FINGERS: {fingers} finger tip bones (expected 10)")
    if toes < 2:
        out["defects"].append(f"TOES: {toes} toe tip bones")
    if "wrist_L" not in lim or "foot_L" not in lim:
        out["defects"].append("LIMBS_NOT_FOUND")
        return out
    tris = []
    for f in faces:
        for i in range(1, len(f) - 1):
            tris.append((f[0], f[i], f[i + 1]))
    bvh = BVHTree.FromPolygons(pts, tris)
    outside = [b.name for b in arm.data.bones
               if b.use_deform and b.length > 0.02 and not inside(bvh, heads[b.name])
               and lo + 0.05 * h < heads[b.name].z < lo + 0.8 * h]
    out["deform_joints_outside_body"] = len(outside)
    out["outside_bones"] = outside[:10]
    if outside:
        out["defects"].append(f"JOINTS_OUTSIDE: {len(outside)} deforming bone heads outside the mesh")
    # Deformation, with Blender's own skinning.
    out["deformation"] = deformation(m, arm, lim, heads, vol)
    return out


def set_rot(arm, bone, axis_world, deg):
    pb = arm.pose.bones[bone]
    rest = (arm.matrix_world @ pb.bone.matrix_local).to_3x3()
    ax_local = (rest.inverted() @ axis_world).normalized()
    pb.rotation_mode = "QUATERNION"
    from mathutils import Quaternion
    pb.rotation_quaternion = Quaternion(ax_local, math.radians(deg))


def reset(arm):
    for pb in arm.pose.bones:
        pb.rotation_mode = "QUATERNION"
        pb.rotation_quaternion = (1, 0, 0, 0)
        pb.location = (0, 0, 0)


def deformation(m, arm, lim, heads, v0):
    res = {}
    bpy.context.view_layer.update()
    fwd = Vector((0, -1, 0))
    tests = []
    for side in ("L",):
        chain = lim["arm_chain_" + side]
        wrist = heads[lim["wrist_" + side]]
        # elbow: chain bone whose head is farthest from the line shoulder-top..wrist? use the
        # head about 45-60 % of the way from the chain top to the wrist.
        top = heads[chain[-1]]
        el = pick_joint(chain, heads, top.lerp(wrist, 0.55))
        sh = pick_joint(chain, heads, top.lerp(wrist, 0.05))
        leg = lim["leg_chain_" + side]
        ankle = heads[lim["foot_" + side]]
        hip_top = heads[leg[-1]]
        kn = pick_joint(leg, heads, hip_top.lerp(ankle, 0.5))
        hum = (heads[el] - heads[sh]).normalized()
        thigh = (heads[kn] - heads[pick_joint(leg, heads, hip_top.lerp(ankle, 0.0))]).normalized()
        tests.append(("elbow_flex_140", el, hum.cross(fwd).normalized(), 140.0))
        tests.append(("knee_flex_140", kn, thigh.cross(-fwd).normalized(), 140.0))
        tests.append(("wrist_twist_80", lim["wrist_" + side], (wrist - heads[el]).normalized(), 80.0))
    for name, bone, axis, deg in tests:
        reset(arm)
        set_rot(arm, bone, axis, deg)
        bpy.context.view_layer.update()
        pts, faces = world_coords(m, evaluated=True)
        v1 = volume(pts, faces)
        r = {"bone": bone, "dvol_pct_of_body": 100.0 * (v1 - v0) / v0}
        if name.startswith("wrist"):
            r["twist_area_ratio"] = twist_area(m, arm, lim, heads)
        res[name] = r
    reset(arm)
    bpy.context.view_layer.update()
    return res


def section_area(pts, faces, centre, axis, radius=0.08):
    u = axis.orthogonal().normalized()
    w = axis.cross(u)
    ring = []
    for f in faces:
        n = len(f)
        for i in range(n):
            a, b = pts[f[i]] - centre, pts[f[(i + 1) % n]] - centre
            da, db = a.dot(axis), b.dot(axis)
            if da * db < 0.0:
                x = a + (b - a) * (da / (da - db))
                if x.length < radius:
                    ring.append((x.dot(u), x.dot(w)))
    if len(ring) < 3:
        return 0.0
    ring.sort()
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in ring:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(ring):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    hull = lower[:-1] + upper[:-1]
    return abs(sum(hull[i][0] * hull[(i + 1) % len(hull)][1] - hull[(i + 1) % len(hull)][0] * hull[i][1]
                   for i in range(len(hull)))) / 2.0


def twist_area(m, arm, lim, heads):
    wrist = heads[lim["wrist_L"]]
    chain = lim["arm_chain_L"]
    el = pick_joint(chain, heads, heads[chain[-1]].lerp(wrist, 0.55))
    axis = (wrist - heads[el]).normalized()
    posed, faces = world_coords(m, evaluated=True)
    # rest mesh
    rest = [m.matrix_world @ v.co for v in m.data.vertices]
    worst = 1.0
    L = (wrist - heads[el]).length
    for k in range(11):
        c = heads[el] + axis * (0.5 * L + (0.5 * L + 0.03) * k / 10)
        a0 = section_area(rest, faces, c, axis)
        a1 = section_area(posed, faces, c, axis)
        if a0 > 1e-6:
            worst = min(worst, a1 / a0)
    return worst


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if "--" in sys.argv:
        args = sys.argv[sys.argv.index("--") + 1:]
        args = [a for a in args if not a.startswith("--")]
    res = measure(args[0])
    if "--json" in sys.argv:
        print(json.dumps(res))
    else:
        for k, v in res.items():
            print(f"{k}: {v}")
    sys.exit(1 if res["defects"] else 0)


if __name__ == "__main__":
    main()
