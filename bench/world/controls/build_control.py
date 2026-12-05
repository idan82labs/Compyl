"""Stage 3 (bpy): turn one prepared CMU clip into a referee-ready scene on its OWN skeleton (no retargeting).

  python -I build_control.py --prep WORK/prep/<clip> --floor A|B --fps 120|24 --out DIR

Writes DIR/control.blend, DIR/truth.json (bench rig-truth@1 format) and DIR/task.json (bench task@1 format).

* Armature: one bone per ASF bone (+ a 10 cm `root` bone carrying the root motion). Rest = ASF rest pose.
  Per frame the pose-bone basis is solved exactly from the FK world rotations/positions; keys are LINEAR.
  24 fps = every 5th 120 Hz frame (plain decimation, no prefilter): what a 24 fps key stream of this motion is.
* Body: capsules on each segment (radii as bench/world/rigs/build_rig.py, scaled by this subject's stature) and
  shoes made of a rear block + rear sole slab on the foot bone and a front block + front sole slab on the toe bone,
  rigidly skinned. Sole geometry from prep.py.
* Floor: condition A = level slab at the median stationary sole height; condition B = slab tilted to the fitted
  plane, each side's sole shifted by -+ half the fitted left/right offset (prep.fit_floor). Motion is identical in
  A and B.
* Segment masses: de Leva 1996 (R3 §3.1) on CMU landmarks: midhip = mean femur heads, omphalion = lowerback end,
  xiphoid = upperback end, C7 = thorax end, vertex = C7 + 0.1347 H along the neck, mcp = hand end,
  foot = sole heel -> sole toe. Total mass 22 H^2 (only ratios matter: every judged quantity is in BW or metres).
"""
import argparse
import json
import math
import os
import sys

BENCH = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, BENCH)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import bpy  # noqa: E402
import bmesh  # noqa: E402
import mathutils  # noqa: E402
import numpy as np  # noqa: E402

from common import bpyutil  # noqa: E402
from rigs import anthro  # noqa: E402
from rigs.build_rig import capsule  # noqa: E402

import prep as P  # noqa: E402

RIG, BODY = "CharacterRig", "CharacterBody"
ROLE_BONES = {"pelvis": ["root"], "spine": ["lowerback", "upperback"], "chest": ["thorax"], "neck": ["lowerneck", "upperneck"],
              "head": ["head"]}
for _s, _c in (("L", "l"), ("R", "r")):
    ROLE_BONES.update({f"shoulder.{_s}": [_c + "clavicle"], f"upper_arm.{_s}": [_c + "humerus"],
                       f"forearm.{_s}": [_c + "radius"], f"hand.{_s}": [_c + "hand", _c + "wrist"],
                       f"thigh.{_s}": [_c + "femur"], f"shin.{_s}": [_c + "tibia"], f"foot.{_s}": [_c + "foot"],
                       f"toe.{_s}": [_c + "toes"]})


def quat_from_mats(R):
    out = np.zeros((len(R), 4))
    for t, M in enumerate(R):
        q = mathutils.Matrix(M.tolist()).to_quaternion()
        out[t] = (q.w, q.x, q.y, q.z)
        if t and np.dot(out[t], out[t - 1]) < 0:
            out[t] = -out[t]
    return out


def bulk_keys(obj, channels, f0):
    fcs = {(fc.data_path, fc.array_index): fc for fc in bpyutil.fcurves_of(obj)}
    for key, vals in channels.items():
        fc = fcs[key]
        fc.keyframe_points.clear()
        n = len(vals)
        fc.keyframe_points.add(n)
        co = np.empty(2 * n)
        co[0::2] = f0 + np.arange(n)
        co[1::2] = vals
        fc.keyframe_points.foreach_set("co", co)
        fc.keyframe_points.foreach_set("interpolation", [1] * n)
        fc.update()


def add_poly_box(bm, corners):
    """corners: 8 points, bottom 4 then top 4 in the same order."""
    vs = [bm.verts.new(tuple(c)) for c in corners]
    for f in ((0, 1, 2, 3), (7, 6, 5, 4), (0, 4, 5, 1), (1, 5, 6, 2), (2, 6, 7, 3), (3, 7, 4, 0)):
        try:
            bm.faces.new([vs[i] for i in f])
        except ValueError:
            pass
    return vs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--prep", required=True)
    ap.add_argument("--floor", default="B", choices=["A", "B"])
    ap.add_argument("--fps", type=int, default=120)
    ap.add_argument("--out", required=True)
    ap.add_argument("--camera", action="store_true")
    a = ap.parse_args()
    info = json.load(open(os.path.join(a.prep, "prep.json")))
    Z = np.load(os.path.join(a.prep, "fk.npz"))
    names = [str(n) for n in Z["names"]]
    parent = Z["parent"]
    step = int(round(120 / a.fps))
    sel = np.arange(0, len(Z["head"]), step)
    head, rot = Z["head"][sel], Z["rot"][sel]
    rh, rt = Z["rest_head"].copy(), Z["rest_tail"].copy()
    rt[0] = rh[0] + np.array([0, 0, 0.1])
    sm = info["sole"]
    H = sm["H"]
    idx = names.index
    os.makedirs(a.out, exist_ok=True)

    sc = bpyutil.reset()
    sc.render.fps = a.fps
    sc.render.fps_base = 1.0
    sc.frame_start = 1
    sc.frame_end = len(sel)
    sc.gravity = (0.0, 0.0, -9.81)
    sc.use_gravity = True
    sc.render.resolution_x, sc.render.resolution_y = 960, 540

    # ---------------------------------------------------------------- armature
    arm = bpy.data.armatures.new(RIG + "_data")
    rig = bpy.data.objects.new(RIG, arm)
    sc.collection.objects.link(rig)
    bpy.context.view_layer.objects.active = rig
    bpy.ops.object.mode_set(mode="EDIT")
    eb = {}
    for i, n in enumerate(names):
        b = arm.edit_bones.new(n)
        b.head = rh[i]
        b.tail = rt[i]
        b.roll = 0.0
        if parent[i] >= 0:
            b.parent = eb[names[parent[i]]]
        eb[n] = b
    bpy.ops.object.mode_set(mode="OBJECT")
    Brest = np.array([np.array(arm.bones[n].matrix_local) for n in names])
    T = len(sel)
    nb = len(names)
    Bpose = np.zeros((T, nb, 4, 4))
    Bpose[:, :, :3, :3] = np.einsum("tnij,njk->tnik", rot, Brest[:, :3, :3])
    Bpose[:, :, :3, 3] = head
    Bpose[:, :, 3, 3] = 1.0
    chans = {}
    for i, n in enumerate(names):
        pb = rig.pose.bones[n]
        pb.rotation_mode = "QUATERNION"
        if parent[i] < 0:
            basis = np.linalg.inv(Brest[i])[None] @ Bpose[:, i]
        else:
            p = parent[i]
            basis = (np.linalg.inv(Brest[i]) @ Brest[p])[None] @ np.linalg.inv(Bpose[:, p]) @ Bpose[:, i]
        q = quat_from_mats(basis[:, :3, :3])
        loc = basis[:, :3, 3]
        pb.location = loc[0]
        pb.rotation_quaternion = q[0]
        pb.keyframe_insert("location", frame=1)
        pb.keyframe_insert("rotation_quaternion", frame=1)
        for j in range(3):
            chans[(f'pose.bones["{n}"].location', j)] = loc[:, j]
        for j in range(4):
            chans[(f'pose.bones["{n}"].rotation_quaternion', j)] = q[:, j]
    bulk_keys(rig, chans, 1)

    # ---------------------------------------------------------------- body
    k = H
    bm = bmesh.new()
    made = []

    def part(name, bone, verts, role):
        made.append((name, role, bone, list(verts)))

    V = lambda n: mathutils.Vector(rh[idx(n)])  # noqa: E731
    Vt = lambda n: mathutils.Vector(rt[idx(n)])  # noqa: E731
    hipL, hipR = V("lfemur"), V("rfemur")
    hipw = (hipL - hipR).length / 2
    mid = (hipL + hipR) / 2
    lat = (hipL - hipR).normalized()
    part("pelvis", "root", capsule(bm, mid - lat * 0.55 * hipw + mathutils.Vector((0, 0, 0.03 * H)),
                                   mid + lat * 0.55 * hipw + mathutils.Vector((0, 0, 0.03 * H)), 0.07 * k, 0.07 * k, 0.78), "pelvis")
    part("abdomen", "lowerback", capsule(bm, V("lowerback"), Vt("upperback"), 0.083 * k, 0.088 * k, 0.68), "spine")
    part("chest", "thorax", capsule(bm, V("thorax"), Vt("thorax") - mathutils.Vector((0, 0, 0.035 * H)), 0.092 * k, 0.1 * k, 0.62), "chest")
    part("neck", "lowerneck", capsule(bm, V("lowerneck"), Vt("upperneck"), 0.03 * k, 0.03 * k), "neck")
    c7 = Vt("thorax")
    ndir = (Vt("head") - c7).normalized()
    vertex = c7 + ndir * 0.1347 * H
    hr = 0.066 * H
    hc = vertex - ndir * hr
    part("head", "head", capsule(bm, hc - ndir * 0.012 * H, hc, hr * 0.82, hr, 1.05), "head")
    for s, c in (("L", "l"), ("R", "r")):
        part(f"upper_arm.{s}", c + "humerus", capsule(bm, V(c + "humerus"), Vt(c + "humerus"), 0.027 * k, 0.023 * k), f"upper_arm.{s}")
        part(f"forearm.{s}", c + "radius", capsule(bm, V(c + "radius"), Vt(c + "radius"), 0.022 * k, 0.017 * k), f"forearm.{s}")
        part(f"hand.{s}", c + "hand", capsule(bm, V(c + "wrist"), Vt(c + "fingers"), 0.022 * k, 0.02 * k, 0.45, yhint=(0, 0, 1)), f"hand.{s}")
        part(f"thigh.{s}", c + "femur", capsule(bm, V(c + "femur"), Vt(c + "femur"), 0.045 * k, 0.031 * k), f"thigh.{s}")
        S = sm["sides"][s]
        n = np.array(S["n_foot"])
        ank = rh[idx(c + "foot")]
        part(f"shin.{s}", c + "tibia", capsule(bm, V(c + "tibia"), mathutils.Vector(ank - n * 0.01 * H), 0.03 * k, 0.021 * k), f"shin.{s}")
    sole_ids = {}
    ff = info.get("floor_fit") or {}
    for s, c in (("L", "l"), ("R", "r")):
        S = sm["sides"][s]
        n, nt = np.array(S["n_foot"]), np.array(S["n_toe"])
        shift = 0.0
        if a.floor == "B" and ff:
            shift = (0.5 if s == "L" else -0.5) * ff["side_offset_m"]   # move this sole down by `shift`
        rear, front = P.sole_corners_rest(sm, s)
        rear = rear + shift * n
        front = front + shift * nt
        t = sm["thickness"]
        hw_in = sm["half_width"] / 1.04
        ank = rh[idx(c + "foot")]
        top_h = (ank - rear[0]) @ (-n) + 0.012 * H        # block top at ankle + 0.012 H
        rv = add_poly_box(bm, np.r_[rear, rear - t * n])
        fv = add_poly_box(bm, np.r_[front, front - t * nt])
        # shoe blocks (slightly narrower), above the soles
        def shrink(Q, nn, w_from, w_to):
            ctr = Q.mean(axis=0)
            latv = Q[1] - Q[0]
            latv /= np.linalg.norm(latv)
            out = Q.copy()
            for kk in range(4):
                off = (Q[kk] - ctr) @ latv
                out[kk] = Q[kk] - off * latv + np.sign(off) * w_to * latv
            return out
        rb = shrink(rear, n, sm["half_width"], hw_in) - t * n
        fb = shrink(front, nt, sm["half_width"], hw_in) - t * nt
        rbv = add_poly_box(bm, np.r_[rb, rb - (top_h - t) * n])
        fbv = add_poly_box(bm, np.r_[fb, fb - 0.022 * H * nt])
        part(f"sole_rear.{s}", c + "foot", rv, f"foot.{s}")
        part(f"sole_front.{s}", c + "toes", fv, f"toe.{s}")
        part(f"shoe_rear.{s}", c + "foot", rbv, f"foot.{s}")
        part(f"shoe_front.{s}", c + "toes", fbv, f"toe.{s}")
        sole_ids[s] = (rv, fv)
    bm.verts.index_update()
    parts = [(nm, role, bone, sorted(v.index for v in vs)) for nm, role, bone, vs in made]
    sole_idx = {s: ([v.index for v in rv], [v.index for v in fv]) for s, (rv, fv) in sole_ids.items()}
    me = bpy.data.meshes.new(BODY + "_mesh")
    bm.to_mesh(me)
    bm.free()
    body = bpy.data.objects.new(BODY, me)
    sc.collection.objects.link(body)
    me.materials.append(bpyutil.material("cloth", (0.22, 0.35, 0.6, 1.0)))
    me.materials.append(bpyutil.material("sole", (0.05, 0.05, 0.05, 1.0)))
    for poly in me.polygons:
        poly.use_smooth = True
    for nm, role, bone, ids in parts:
        vg = body.vertex_groups.get(bone) or body.vertex_groups.new(name=bone)
        vg.add(ids, 1.0, "REPLACE")
        if nm.startswith("sole"):
            for poly in me.polygons:
                if poly.vertices[0] in set(ids):
                    poly.material_index = 1
    body.parent = rig
    mod = body.modifiers.new("Armature", "ARMATURE")
    mod.object = rig

    # ---------------------------------------------------------------- floor
    pel = head[:, 0]
    lo, hi = pel[:, :2].min(axis=0) - 3.0, pel[:, :2].max(axis=0) + 3.0
    if a.floor == "A" or not ff:
        fz = info["floor"]["floor_z"]
        floor = bpyutil.boxes_object("floor", [(((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, fz - 0.25), (hi[0] - lo[0], hi[1] - lo[1], 0.5))],
                                     bpyutil.material("floor_a", (0.72, 0.72, 0.7, 1)))
        floor_desc = {"type": "level", "top_z_m": fz}
    else:
        x0 = np.array(ff["x0"])
        az = ff["a"]
        b = np.array(ff["slope"])
        ctr = (lo + hi) / 2
        floor = bpyutil.boxes_object("floor", [((ctr[0] - x0[0], ctr[1] - x0[1], -0.25), (hi[0] - lo[0], hi[1] - lo[1], 0.5))],
                                     bpyutil.material("floor_a", (0.72, 0.72, 0.7, 1)))
        nrm = mathutils.Vector((-b[0], -b[1], 1.0)).normalized()
        q = mathutils.Vector((0, 0, 1)).rotation_difference(nrm)
        floor.matrix_world = mathutils.Matrix.Translation((x0[0], x0[1], az)) @ q.to_matrix().to_4x4()
        floor_desc = {"type": "fitted plane", "point": [x0[0], x0[1], az], "normal": list(nrm), "slope_deg": ff["slope_deg"],
                      "side_offset_m": ff["side_offset_m"]}
    floor["note"] = "estimated floor"

    if a.camera:
        from scenarios.build import place_camera
        ends = [pel[0, :2].tolist(), pel[-1, :2].tolist(), pel[len(pel) // 2, :2].tolist()]
        place_camera(sc, ends, H + 0.3)
        sun_d = bpy.data.lights.new("Sun", "SUN")
        sun_d.energy = 3.5
        sun = bpy.data.objects.new("Sun", sun_d)
        sun.rotation_euler = (math.radians(40), math.radians(10), math.radians(30))
        sc.collection.objects.link(sun)
    bpy.context.view_layer.update()
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(a.out, "control.blend"), compress=False)

    # ---------------------------------------------------------------- truth
    J = {"midhip": np.array(mid), "omphalion": rt[idx("lowerback")], "xiphoid": rt[idx("upperback")], "c7": rt[idx("thorax")],
         "vertex": np.array(vertex)}
    for s, c in (("L", "l"), ("R", "r")):
        rear, front = P.sole_corners_rest(sm, s)
        J.update({f"shoulder.{s}": rh[idx(c + "humerus")], f"elbow.{s}": rh[idx(c + "radius")], f"wrist.{s}": rt[idx(c + "radius")],
                  f"mcp.{s}": rt[idx(c + "hand")], f"hip.{s}": rh[idx(c + "femur")], f"knee.{s}": rh[idx(c + "tibia")],
                  f"ankle.{s}": rh[idx(c + "foot")], f"heel.{s}": rear[:2].mean(axis=0), f"toe.{s}": front[2:].mean(axis=0)})
    J = {kk: tuple(float(x) for x in v) for kk, v in J.items()}
    mass = 22.0 * H * H
    owner = {"head_neck": "head", "upper_trunk": "thorax", "mid_trunk": "upperback", "lower_trunk": "root"}
    for s, c in (("L", "l"), ("R", "r")):
        owner.update({f"upper_arm.{s}": c + "humerus", f"forearm.{s}": c + "radius", f"hand.{s}": c + "hand",
                      f"thigh.{s}": c + "femur", f"shank.{s}": c + "tibia", f"foot.{s}": c + "foot"})
    segs = anthro.segment_table(J, mass)
    for sg in segs:
        b = owner[sg["name"]]
        sg["bone"] = b
        sg["com_local"] = (np.linalg.inv(Brest[idx(b)]) @ np.r_[sg["com_rest"], 1.0])[:3].tolist()
        sg["com_rest"] = list(sg["com_rest"])
        sg["source"] += "; CMU landmark mapping [estimate, see build_control.py]"
    sole = {}
    for s in "LR":
        rv, fv = sole_idx[s]
        sole[s] = {"heel": rv[0:2], "ball": rv[2:4] + fv[0:2], "toe": fv[2:4]}
        sole[s]["all"] = sole[s]["heel"] + sole[s]["ball"] + sole[s]["toe"]
    pv = {nm: ids for nm, role, bone, ids in parts}
    co = np.array([v.co[:] for v in me.vertices])
    pz = co[pv["pelvis"], 2]
    seat = [i for i in pv["pelvis"] if co[i, 2] < pz.min() + 0.25 * np.ptp(pz)]
    leg = 0.5308 * H
    truth = {
        "schema": "forma-world-bench/rig-truth@1",
        "note": "Control fixture built from CMU mocap on its own skeleton (bench/world/controls). Verifier-only.",
        "style": "cmu_own_skeleton", "variant": "adult", "rig_object": RIG, "body_object": BODY,
        "height_m": H, "mass_kg": mass, "roles": ROLE_BONES, "segments": segs, "sole_vertices": sole,
        "hand_vertices": {"L": pv["hand.L"], "R": pv["hand.R"]}, "seat_vertices": seat,
        "parts": [{"part": nm, "role": role, "vertices": ids} for nm, role, bone, ids in parts],
        "vertex_count": len(me.vertices),
        "rest": {"hip_height_m": leg, "leg_length_m": leg, "sole_z_m": None, "ankle_height_m": sm["ankle_height"],
                 "foot_length_m": sm["sides"]["L"]["foot_length_m"]},
        "fixture": "cmu_" + info["clip"]["id"], "floor": floor_desc,
    }
    json.dump(truth, open(os.path.join(a.out, "truth.json"), "w"), indent=1)
    fz_end = float(floor.matrix_world.translation.z) if a.floor == "B" and ff else info["floor"]["floor_z"]
    task = {
        "schema": "forma-world-bench/task@1", "instance": f"CTRL_{info['clip']['id']}_{a.floor}_{a.fps}",
        "scenario": "CTRL_" + info["clip"]["kind"], "seed": 0,
        "description": f"CMU mocap control {info['clip']['id']} ({info['clip']['desc']}), own skeleton, floor {a.floor}, {a.fps} fps",
        "units": {"length": "m", "mass": "kg", "time": "s", "angle": "rad"}, "up_axis": "Z",
        "world": {"gravity": [0.0, 0.0, -9.81], "fps": a.fps, "frame_start": 1},
        "character": {"armature_object": RIG, "mesh_object": BODY, "declared_height_m": H, "declared_mass_kg": mass},
        "objects": {"floor": {"role": "ground", "static": True, "friction": 0.8, "info": floor_desc}},
        "goal": {"type": "walk_to", "position": [float(pel[-1, 0]), float(pel[-1, 1]), fz_end], "tolerance_m": 0.25,
                 "support": "floor", "post_hoc": True,
                 "note": "post-hoc goal = the clip's own end point (M13 only checks the end stance)"},
    }
    json.dump(task, open(os.path.join(a.out, "task.json"), "w"), indent=1)
    print("BUILT", task["instance"], "frames", T, "verts", len(me.vertices))


if __name__ == "__main__":
    main()
