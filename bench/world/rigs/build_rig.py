"""Build a humanoid rig fixture (.blend + truth .json) in headless Blender.

Usage: python rigs/build_rig.py --style mixamo|rigify|unreal|generic [--variant adult|child] --out DIR

Styles (R3 §9.10 rig zoo, reduced):
  mixamo  - plain deform rig, Mixamo bone names (mixamorig:Hips ...), T-pose, scale 1
  rigify  - Rigify rig generated from the bundled human metarig; body bound to DEF bones
  unreal  - UE-style names, a `root` bone at the origin, twist bones, A-pose arms
  generic - same topology as mixamo with meaningless names (Bone, Bone.001, ...) and random rolls

The truth file is consumed ONLY by the verifier (bench/world/verifier); baselines must not read it.
"""
import argparse
import json
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import bpy  # noqa: E402  (bpy before bmesh)
import bmesh  # noqa: E402
import mathutils  # noqa: E402
from mathutils import Vector  # noqa: E402

from common import bpyutil  # noqa: E402
from rigs import anthro  # noqa: E402

RIG_NAME = "CharacterRig"
BODY_NAME = "CharacterBody"

MIXAMO = {
    "pelvis": "Hips", "spine": "Spine", "spine1": "Spine1", "chest": "Spine2", "neck": "Neck", "head": "Head",
    "shoulder": "{S}Shoulder", "upper_arm": "{S}Arm", "forearm": "{S}ForeArm", "hand": "{S}Hand",
    "thigh": "{S}UpLeg", "shin": "{S}Leg", "foot": "{S}Foot", "toe": "{S}ToeBase",
}
UNREAL = {
    "pelvis": "pelvis", "spine": "spine_01", "spine1": "spine_02", "chest": "spine_03", "neck": "neck_01",
    "head": "head", "shoulder": "clavicle_{s}", "upper_arm": "upperarm_{s}", "forearm": "lowerarm_{s}",
    "hand": "hand_{s}", "thigh": "thigh_{s}", "shin": "calf_{s}", "foot": "foot_{s}", "toe": "ball_{s}",
}


def topology(J):
    """Canonical bone list: (key, head, tail, parent_key, role)."""
    B = [
        ("pelvis", "midhip", "omphalion", None, "pelvis"),
        ("spine", "omphalion", "spine_mid", "pelvis", "spine"),
        ("spine1", "spine_mid", "xiphoid", "spine", "spine"),
        ("chest", "xiphoid", "c7", "spine1", "chest"),
        ("neck", "c7", "neck_top", "chest", "neck"),
        ("head", "neck_top", "vertex", "neck", "head"),
    ]
    for s in "LR":
        B += [
            (f"shoulder.{s}", f"clav.{s}", f"shoulder.{s}", "chest", f"shoulder.{s}"),
            (f"upper_arm.{s}", f"shoulder.{s}", f"elbow.{s}", f"shoulder.{s}", f"upper_arm.{s}"),
            (f"forearm.{s}", f"elbow.{s}", f"wrist.{s}", f"upper_arm.{s}", f"forearm.{s}"),
            (f"hand.{s}", f"wrist.{s}", f"mcp.{s}", f"forearm.{s}", f"hand.{s}"),
            (f"thigh.{s}", f"hip.{s}", f"knee.{s}", "pelvis", f"thigh.{s}"),
            (f"shin.{s}", f"knee.{s}", f"ankle.{s}", f"thigh.{s}", f"shin.{s}"),
            (f"foot.{s}", f"ankle.{s}", f"ball.{s}", f"shin.{s}", f"foot.{s}"),
            (f"toe.{s}", f"ball.{s}", f"toe.{s}", f"foot.{s}", f"toe.{s}"),
        ]
    return B


def style_name(style, key, rng_names=None):
    base, _, side = key.partition(".")
    if style == "mixamo":
        t = MIXAMO[base]
        return "mixamorig:" + t.format(S={"L": "Left", "R": "Right"}.get(side, ""))
    if style == "unreal":
        return UNREAL[base].format(s={"L": "l", "R": "r"}.get(side, ""))
    if style == "generic":
        return rng_names[key]
    raise ValueError(style)


def build_armature(style, J, seed=7):
    """Procedural armature for mixamo / unreal / generic styles. Returns (rig, role->deform bones)."""
    arm = bpy.data.armatures.new(RIG_NAME + "_data")
    rig = bpy.data.objects.new(RIG_NAME, arm)
    bpy.context.scene.collection.objects.link(rig)
    bpy.context.view_layer.objects.active = rig
    topo = topology(J)
    rng = random.Random(seed)
    names = None
    if style == "generic":
        keys = [k for k, *_ in topo]
        order = keys[:]
        rng.shuffle(order)
        names = {k: ("Bone" if i == 0 else f"Bone.{i:03d}") for i, k in enumerate(order)}
    bpy.ops.object.mode_set(mode="EDIT")
    eb = arm.edit_bones
    role_bones = {}
    created = {}
    if style == "unreal":
        r = eb.new("root")
        r.head = (0, 0, 0)
        r.tail = (0, 0.25, 0)
        created["root"] = r
    for key, h, t, parent, role in topo:
        nm = style_name(style, key, names)
        b = eb.new(nm)
        b.head = J[h]
        b.tail = J[t]
        if style == "generic":
            b.roll = rng.uniform(-math.pi, math.pi)
        created[key] = b
        if parent:
            b.parent = created[parent]
        elif style == "unreal":
            b.parent = created["root"]
        role_bones.setdefault(role, []).append(nm)
        if style == "unreal" and key.split(".")[0] in ("thigh", "upper_arm"):
            s = key.split(".")[1].lower()
            tw = eb.new(("thigh" if key.startswith("thigh") else "upperarm") + f"_twist_01_{s}")
            mid = (Vector(J[h]) + Vector(J[t])) / 2
            tw.head = mid
            tw.tail = Vector(J[t])
            tw.parent = b
            role_bones[role].append(tw.name)
    if style == "unreal":
        created["root"].use_deform = False
    bpy.ops.object.mode_set(mode="OBJECT")
    return rig, role_bones


def build_rigify(H=1.75):
    """Generate a Rigify rig from the bundled human metarig; returns (rig, role->DEF bones, joints)."""
    bpy.ops.preferences.addon_enable(module="rigify")
    bpy.ops.object.armature_human_metarig_add()
    mr = bpy.context.active_object
    top = max(b.tail_local.z for b in mr.data.bones if b.name == "spine.006")
    s = H / top
    mr.scale = (s, s, s)
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    bpy.ops.object.mode_set(mode="EDIT")
    eb = mr.data.edit_bones
    face = eb.get("face")
    if face is not None:
        doomed = [face] + list(face.children_recursive)
        for b in doomed:
            eb.remove(b)
    bpy.ops.object.mode_set(mode="OBJECT")
    MB = {b.name: b for b in mr.data.bones}

    def hd(n):
        return tuple(MB[n].head_local)

    def tl(n):
        return tuple(MB[n].tail_local)

    J = {
        "omphalion": hd("spine.001"), "spine_mid": hd("spine.002"), "xiphoid": hd("spine.003"),
        "c7": hd("spine.004"), "neck_top": hd("spine.006"), "vertex": tl("spine.006"),
    }
    for sd in "LR":
        J[f"hip.{sd}"] = hd(f"thigh.{sd}")
        J[f"knee.{sd}"] = hd(f"shin.{sd}")
        J[f"ankle.{sd}"] = hd(f"foot.{sd}")
        J[f"ball.{sd}"] = hd(f"toe.{sd}")
        J[f"toe.{sd}"] = tl(f"toe.{sd}")
        hx = (MB[f"heel.02.{sd}"].head_local + MB[f"heel.02.{sd}"].tail_local) / 2
        J[f"heel.{sd}"] = (J[f"ankle.{sd}"][0], hx.y, 0.0)
        J[f"clav.{sd}"] = hd(f"shoulder.{sd}")
        J[f"shoulder.{sd}"] = hd(f"upper_arm.{sd}")
        J[f"elbow.{sd}"] = hd(f"forearm.{sd}")
        J[f"wrist.{sd}"] = hd(f"hand.{sd}")
        J[f"mcp.{sd}"] = tl(f"hand.{sd}")
        ft = f"f_middle.03.{sd}"
        J[f"fingertip.{sd}"] = tl(ft) if ft in MB else tuple(
            Vector(hd(f"hand.{sd}")) + 2.2 * (Vector(tl(f"hand.{sd}")) - Vector(hd(f"hand.{sd}"))))
    J["midhip"] = tuple((Vector(J["hip.L"]) + Vector(J["hip.R"])) / 2)
    bpy.ops.pose.rigify_generate()
    rig = [o for o in bpy.data.objects if o.type == "ARMATURE" and o is not mr][0]
    bpy.data.objects.remove(mr, do_unlink=True)
    rig.name = RIG_NAME
    rb = {
        "pelvis": ["DEF-spine"], "spine": ["DEF-spine.001", "DEF-spine.002"], "chest": ["DEF-spine.003"],
        "neck": ["DEF-spine.004", "DEF-spine.005"], "head": ["DEF-spine.006"],
    }
    for sd in "LR":
        rb.update({
            f"shoulder.{sd}": [f"DEF-shoulder.{sd}"],
            f"upper_arm.{sd}": [f"DEF-upper_arm.{sd}", f"DEF-upper_arm.{sd}.001"],
            f"forearm.{sd}": [f"DEF-forearm.{sd}", f"DEF-forearm.{sd}.001"],
            f"hand.{sd}": [f"DEF-hand.{sd}"],
            f"thigh.{sd}": [f"DEF-thigh.{sd}", f"DEF-thigh.{sd}.001"],
            f"shin.{sd}": [f"DEF-shin.{sd}", f"DEF-shin.{sd}.001"],
            f"foot.{sd}": [f"DEF-foot.{sd}"], f"toe.{sd}": [f"DEF-toe.{sd}"],
        })
    for role, bl in rb.items():
        for b in bl:
            assert b in rig.data.bones, (role, b)
    return rig, rb, J


# ----------------------------------------------------------------------------------------- body mesh
def _frame(d, yhint):
    z = d.normalized()
    y = Vector(yhint) - Vector(yhint).dot(z) * z
    if y.length < 1e-6:
        y = Vector((0, 1, 0)) - Vector((0, 1, 0)).dot(z) * z
    y.normalize()
    x = y.cross(z)
    return mathutils.Matrix((x, y, z)).transposed()


def capsule(bm, p0, p1, r0, r1, yscale=1.0, yhint=(0, 1, 0), useg=12, vseg=8):
    """Tapered capsule (closed) from p0 (radius r0) to p1 (radius r1); local y radius scaled by yscale."""
    p0, p1 = Vector(p0), Vector(p1)
    d = p1 - p0
    if d.length < 1e-6:
        d = Vector((0, 0, 1e-3))
    res = bmesh.ops.create_uvsphere(bm, u_segments=useg, v_segments=vseg, radius=1.0)
    R = _frame(d, yhint)
    L = d.length
    for v in res["verts"]:
        x, y, z = v.co
        top = z >= -1e-6
        r = r1 if top else r0
        local = Vector((x * r, y * r * yscale, z * r + (L if top else 0.0)))
        v.co = p0 + R @ local
    return res["verts"]


def box(bm, lo, hi):
    lo, hi = Vector(lo), Vector(hi)
    res = bmesh.ops.create_cube(bm, size=1.0)
    for v in res["verts"]:
        v.co = Vector(((lo.x if v.co.x < 0 else hi.x), (lo.y if v.co.y < 0 else hi.y), (lo.z if v.co.z < 0 else hi.z)))
    return res["verts"]


def body_parts(J, H, w):
    """List of (part, role, builder) closures. All radii proportional to H (x width factor w)."""
    V = {k: Vector(v) for k, v in J.items()}
    k = H * w
    P = []
    hipw = abs(V["hip.L"].x - V["hip.R"].x) / 2
    P.append(("pelvis", "pelvis", lambda bm: capsule(
        bm, V["midhip"] + Vector((-0.55 * hipw, 0.01 * H, 0.03 * H)),
        V["midhip"] + Vector((0.55 * hipw, 0.01 * H, 0.03 * H)), 0.07 * k, 0.07 * k, 0.78)))
    P.append(("abdomen", "spine", lambda bm: capsule(
        bm, V["omphalion"] - Vector((0, 0, 0.02 * H)), V["xiphoid"], 0.083 * k, 0.088 * k, 0.68)))
    P.append(("chest", "chest", lambda bm: capsule(
        bm, V["xiphoid"], V["c7"] - Vector((0, 0, 0.035 * H)), 0.092 * k, 0.1 * k, 0.62)))
    P.append(("neck", "neck", lambda bm: capsule(bm, V["c7"] - Vector((0, 0, 0.02 * H)), V["neck_top"], 0.03 * k, 0.03 * k)))
    hc = V["vertex"] - Vector((0, 0.0, 0.066 * H * (1.0 if H > 1.5 else 1.25)))
    hr = 0.066 * H * (1.0 if H > 1.5 else 1.25)
    P.append(("head", "head", lambda bm: capsule(bm, hc - Vector((0, 0, 0.012 * H)), hc + Vector((0, 0, 0.0)), hr * 0.82, hr, 1.05)))
    for s in "LR":
        P.append((f"upper_arm.{s}", f"upper_arm.{s}", lambda bm, s=s: capsule(bm, V[f"shoulder.{s}"], V[f"elbow.{s}"], 0.027 * k, 0.023 * k)))
        P.append((f"forearm.{s}", f"forearm.{s}", lambda bm, s=s: capsule(bm, V[f"elbow.{s}"], V[f"wrist.{s}"], 0.022 * k, 0.017 * k)))
        P.append((f"hand.{s}", f"hand.{s}", lambda bm, s=s: capsule(
            bm, V[f"wrist.{s}"], V[f"fingertip.{s}"] - (V[f"fingertip.{s}"] - V[f"wrist.{s}"]).normalized() * 0.02 * H,
            0.022 * k, 0.02 * k, 0.45, yhint=(0, 0, 1))))
        P.append((f"thigh.{s}", f"thigh.{s}", lambda bm, s=s: capsule(bm, V[f"hip.{s}"], V[f"knee.{s}"], 0.045 * k, 0.031 * k)))
        P.append((f"shin.{s}", f"shin.{s}", lambda bm, s=s: capsule(bm, V[f"knee.{s}"], V[f"ankle.{s}"] + Vector((0, 0, 0.01 * H)), 0.03 * k, 0.021 * k)))
        # shoe: rear block (foot bone) + front block (toe bone) + sole slabs with a visible sole
        hw = 0.029 * k
        ax = V[f"ankle.{s}"].x
        sole_t = 0.011 * H
        heel_y, ball_y, toe_y = V[f"heel.{s}"].y, V[f"ball.{s}"].y, V[f"toe.{s}"].y
        P.append((f"shoe_rear.{s}", f"foot.{s}", lambda bm, ax=ax, hw=hw, heel_y=heel_y, ball_y=ball_y, s=s: box(
            bm, (ax - hw, ball_y, sole_t), (ax + hw, heel_y, V[f"ankle.{s}"].z + 0.012 * H))))
        P.append((f"shoe_front.{s}", f"toe.{s}", lambda bm, ax=ax, hw=hw, ball_y=ball_y, toe_y=toe_y: box(
            bm, (ax - hw, toe_y, sole_t), (ax + hw, ball_y, sole_t + 0.022 * H))))
        P.append((f"sole_rear.{s}", f"foot.{s}", lambda bm, ax=ax, hw=hw, heel_y=heel_y, ball_y=ball_y: box(
            bm, (ax - hw * 1.04, ball_y, 0.0), (ax + hw * 1.04, heel_y, sole_t))))
        P.append((f"sole_front.{s}", f"toe.{s}", lambda bm, ax=ax, hw=hw, ball_y=ball_y, toe_y=toe_y: box(
            bm, (ax - hw * 1.04, toe_y, 0.0), (ax + hw * 1.04, ball_y, sole_t))))
    return P


def nearest_bone(p, bones, arm_bones):
    best, bd = None, 1e9
    for b in bones:
        h, t = arm_bones[b].head_local, arm_bones[b].tail_local
        d = t - h
        u = max(0.0, min(1.0, (p - h).dot(d) / max(d.length_squared, 1e-12)))
        dist = (h + u * d - p).length
        if dist < bd:
            best, bd = b, dist
    return best


def build_body(rig, role_bones, J, H, w):
    bm = bmesh.new()
    parts = []
    made = []
    for part, role, fn in body_parts(J, H, w):
        made.append((part, role, list(fn(bm))))
    bm.verts.index_update()  # bmesh ops recycle freed slots: index by identity, not creation order
    for part, role, verts in made:
        parts.append((part, role, sorted(v.index for v in verts)))
    me = bpy.data.meshes.new(BODY_NAME + "_mesh")
    bm.to_mesh(me)
    bm.free()
    body = bpy.data.objects.new(BODY_NAME, me)
    bpy.context.scene.collection.objects.link(body)
    skin = bpyutil.material("skin", (0.78, 0.6, 0.5, 1.0))
    cloth = bpyutil.material("cloth", (0.22, 0.35, 0.6, 1.0))
    shoe = bpyutil.material("shoe", (0.55, 0.42, 0.3, 1.0))
    sole = bpyutil.material("sole", (0.05, 0.05, 0.05, 1.0))
    for m in (skin, cloth, shoe, sole):
        me.materials.append(m)
    mat_of = {"head": 0, "neck": 0, "hand": 0, "forearm": 0}
    part_of_vert = []
    for part, role, idx in parts:
        base = part.split(".")[0]
        mi = 3 if base.startswith("sole") else 2 if base.startswith("shoe") else mat_of.get(base, 1)
        part_of_vert.append((part, mi))
    # assign materials per polygon from vertex ranges
    vmat = [0] * len(me.vertices)
    for (part, role, idx), (_, mi) in zip(parts, part_of_vert):
        for i in idx:
            vmat[i] = mi
    for poly in me.polygons:
        poly.material_index = vmat[poly.vertices[0]]
    for poly in me.polygons:
        poly.use_smooth = True
    ab = rig.data.bones
    for part, role, idx in parts:
        for i in idx:
            b = nearest_bone(me.vertices[i].co, role_bones[role], ab)
            vg = body.vertex_groups.get(b) or body.vertex_groups.new(name=b)
            vg.add([i], 1.0, "REPLACE")
    body.parent = rig
    mod = body.modifiers.new("Armature", "ARMATURE")
    mod.object = rig
    return body, parts


# ----------------------------------------------------------------------------------------- truth
def truth_for(style, variant, rig, body, parts, role_bones, J, H, mass):
    me = body.data
    ab = rig.data.bones
    segs = anthro.segment_table(J, mass, variant)
    for s in segs:
        p = Vector(s["com_rest"])
        b = nearest_bone(p, role_bones[s["role"]], ab)
        s["bone"] = b
        s["com_local"] = list(ab[b].matrix_local.inverted() @ p)
        s["com_rest"] = list(s["com_rest"])
    rng = {p: idx for p, r, idx in parts}
    sole = {}
    for sd in "LR":
        pts = {"heel": [], "ball": [], "toe": []}
        for part in (f"sole_rear.{sd}", f"sole_front.{sd}"):
            for i in rng[part]:
                co = me.vertices[i].co
                if co.z > 1e-6:
                    continue
                if abs(co.y - J[f"heel.{sd}"][1]) < 1e-4:
                    pts["heel"].append(i)
                elif abs(co.y - J[f"toe.{sd}"][1]) < 1e-4:
                    pts["toe"].append(i)
                else:
                    pts["ball"].append(i)
        pts["all"] = pts["heel"] + pts["ball"] + pts["toe"]
        sole[sd] = pts
    hands = {}
    for sd in "LR":
        hands[sd] = list(rng[f"hand.{sd}"])
    pel = rng["pelvis"]
    zs = [me.vertices[i].co.z for i in pel]
    zmin = min(zs)
    seat = [i for i in pel if me.vertices[i].co.z < zmin + 0.25 * (max(zs) - zmin)]
    com = [sum(s["mass_kg"] * s["com_rest"][i] for s in segs) / mass for i in range(3)]
    sole_z = min(me.vertices[i].co.z for sd in "LR" for i in sole[sd]["all"])
    return {
        "schema": "forma-world-bench/rig-truth@1",
        "note": "Ground truth for the independent verifier only. Baselines and engines must not read this file.",
        "style": style, "variant": variant, "rig_object": RIG_NAME, "body_object": BODY_NAME,
        "height_m": H, "mass_kg": mass, "facing_at_rest": "-Y", "left_side": "+X",
        "roles": role_bones,
        "segments": segs,
        "sole_vertices": sole, "hand_vertices": hands, "seat_vertices": seat,
        "parts": [{"part": p, "role": r, "vertices": idx} for p, r, idx in parts],
        "vertex_count": len(me.vertices),
        "rest": {
            "hip_height_m": J["midhip"][2], "leg_length_m": J["midhip"][2],
            "com_height_m": com[2], "com": com,
            "sole_z_m": sole_z, "ankle_height_m": J["ankle.L"][2],
            "foot_length_m": abs(J["heel.L"][1] - J["toe.L"][1]),
            "shoulder_height_m": J["shoulder.L"][2],
            "arm_length_m": (Vector(J["fingertip.L"]) - Vector(J["shoulder.L"])).length,
        },
        "joints_rest": {k: list(v) for k, v in J.items()},
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--style", required=True, choices=["mixamo", "rigify", "unreal", "generic"])
    ap.add_argument("--variant", default="adult", choices=["adult", "child"])
    ap.add_argument("--out", required=True)
    a = ap.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else None)
    os.makedirs(a.out, exist_ok=True)
    bpyutil.reset()
    P = anthro.VARIANTS[a.variant]
    if a.style == "rigify":
        if a.variant != "adult":
            raise SystemExit("rigify fixture is adult only")
        rig, role_bones, J = build_rigify(P["H"])
    else:
        J = anthro.joints(a.variant, arm_pose="A" if a.style == "unreal" else "T")
        rig, role_bones = build_armature(a.style, J)
    body, parts = build_body(rig, role_bones, J, P["H"], P["width"])
    truth = truth_for(a.style, a.variant, rig, body, parts, role_bones, J, P["H"], P["mass"])
    tag = a.style + ("" if a.variant == "adult" else "_" + a.variant)
    truth["fixture"] = tag
    bpy.context.view_layer.update()
    path = os.path.join(a.out, f"rig_{tag}.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path, compress=False)
    with open(os.path.join(a.out, f"rig_{tag}.truth.json"), "w") as f:
        json.dump(truth, f, indent=1)
    print("RIG", tag, path, "bones", len(rig.data.bones), "verts", truth["vertex_count"])


if __name__ == "__main__":
    main()
