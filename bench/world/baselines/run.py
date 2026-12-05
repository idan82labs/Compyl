"""Apply a naive baseline to a scenario instance and save the animated .blend.

Usage: python baselines/run.py --scene DIR(with scene.blend, task.json) --mode B0|B1|B0DEF --out DIR

  B0    R3 §6 B0 on the rig controls (Rigify: FK controls with the IK/FK switch set to FK)
  B1    B0 + per-frame foot ray-cast IK onto the scene with pelvis lowering (R3 §6 B1)
  B0DEF Rigify only: B0 keys written straight onto the DEF bones (R3 §9.10 failure)
  HOLD  null control: idle pose at the start for 3 s (shows the verifier can PASS; not a baseline)
  CLIP  clip control: the canned walk at its own speed, whole cycles, no mismatch (clip quality; not a baseline)
B1 (typical engine set-up): during locomotion segments the character capsule follows the static ground under
the root (ray cast, smoothed step with tau = 0.08 s); per foot, ground offset = ray hit height - (authored
ground + capsule offset); pelvis lowered by min(0, offsets); analytic two-bone IK. Authored ground = the start
height for walks, the landing height after a jump's landing key; foot IK is off for airborne key intervals.
Movable task objects (props) are not traced.
Deterministic: no randomness is used.
"""
import argparse
import json
import math
import os
import shutil
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import bpy  # noqa: E402
import mathutils  # noqa: E402
import numpy as np  # noqa: E402
from mathutils.bvhtree import BVHTree  # noqa: E402

from baselines import b0, canon  # noqa: E402


CAPSULE_TAU_S = 0.08   # B1 capsule step smoothing time constant


def scene_bvh(exclude):
    verts, polys = [], []
    dg = bpy.context.evaluated_depsgraph_get()
    for ob in bpy.context.scene.objects:
        if ob.type != "MESH" or ob.name in exclude or ob.get("wb_marker"):
            continue
        oe = ob.evaluated_get(dg)
        me = oe.to_mesh()
        off = len(verts)
        verts += [ob.matrix_world @ v.co for v in me.vertices]
        polys += [[off + i for i in p.vertices] for p in me.polygons]
        oe.to_mesh_clear()
    return BVHTree.FromPolygons(verts, polys)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--mode", default="B0", choices=["B0", "B1", "B0DEF", "HOLD", "CLIP"])
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    t0 = time.time()
    task = json.load(open(os.path.join(a.scene, "task.json")))
    bpy.ops.wm.open_mainfile(filepath=os.path.join(a.scene, "scene.blend"))
    sc = bpy.context.scene
    rig = bpy.data.objects[task["character"]["armature_object"]]
    body = bpy.data.objects[task["character"]["mesh_object"]]
    rolemap, source = canon.guess_roles(rig, a.mode)
    if source == "rigify" and a.mode != "B0DEF":
        for n in ("thigh_parent.L", "thigh_parent.R", "upper_arm_parent.L", "upper_arm_parent.R"):
            if n in rig.pose.bones and "IK_FK" in rig.pose.bones[n].keys():
                rig.pose.bones[n]["IK_FK"] = 1.0
    model = canon.CanonRig(rig, rolemap)
    M = np.array(rig.matrix_world)
    Minv = np.linalg.inv(M)
    obj_yaw = rig.matrix_world.to_euler().z
    obj_z = float(M[2, 3])
    if a.mode == "HOLD":
        frames, prop_rules = b0.hold(task, float(model.rest_midhip[2]))
    elif a.mode == "CLIP":
        frames, prop_rules = b0.clip_control(task, float(model.rest_midhip[2]))
    else:
        frames, prop_rules = b0.plan(task, float(model.rest_midhip[2]))
    movable = {n for n, o in task["objects"].items() if not o.get("static", True) or o.get("role") == "prop"}
    bvh = scene_bvh({rig.name, body.name} | movable) if a.mode == "B1" else None
    targets, ik_err, hand_w, plan_log, capsule_log = [], [], [], [], []
    cap = 0.0                                   # B1 capsule height offset over B0's authored ground
    k_cap = 1.0 - math.exp(-1.0 / (task["world"]["fps"] * CAPSULE_TAU_S))
    for st in frames:
        root_w = np.array([st["xy"][0], st["xy"][1], st["z"], 1.0])
        root = (Minv @ root_w)[:3]
        yaw = st["yaw"] - obj_yaw
        A, p = model.fk(root, yaw, st["Q"])
        if a.mode == "B1" and st.get("ground", obj_z) is None:
            ik_err.append(0.0)   # airborne key interval: foot IK off (as a game foot-IK node is when not grounded)
            capsule_log.append(cap)
            if cap:
                A, p = model.fk(root + np.array([0, 0, cap]), yaw, st["Q"])
        elif a.mode == "B1":
            ground_ref = st.get("ground", obj_z)   # support height the B0 animation is authored against
            if st.get("loco", False):
                # character capsule follows the walkable ground under the root (smoothed step-up/down)
                hit = bvh.ray_cast(mathutils.Vector((st["xy"][0], st["xy"][1], ground_ref + cap + 1.0)),
                                   mathutils.Vector((0, 0, -1)), 5.0)
                if hit[0] is not None:
                    cap += k_cap * ((hit[0].z - ground_ref) - cap)
            capsule_log.append(cap)
            gref = ground_ref + cap
            offs = {}
            for side in "LR":
                ank_w = M[:3, :3] @ p[f"foot.{side}"] + M[:3, 3]
                hit = bvh.ray_cast(mathutils.Vector((ank_w[0], ank_w[1], st["z"] + cap + 0.6)), mathutils.Vector((0, 0, -1)), 5.0)
                gz = hit[0].z if hit[0] is not None else gref
                offs[side] = gz - gref
            delta = min(0.0, offs["L"], offs["R"])
            anim = {s_: p[f"foot.{s_}"] + np.array([0.0, 0.0, cap]) for s_ in "LR"}
            A, p = model.fk(root + np.array([0, 0, cap + delta]), yaw, st["Q"])
            err = 0.0
            for side in "LR":
                tgt = anim[side] + np.array([0.0, 0.0, offs[side]])
                err = max(err, model.two_bone_ik(A, p, side, tgt))
            ik_err.append(err)
        T = model.targets(A, p)
        targets.append(T)
        hr = T.get("hand.R")
        hand_w.append(M @ hr if hr is not None else None)
        plan_log.append(st["tags"])
    sc.frame_start = 1
    sc.frame_end = len(frames)
    canon.bake_targets(rig, model, targets)
    # props (B0 rule 5)
    for name, rule in prop_rules.items():
        ob = bpy.data.objects[name]
        W0 = np.array(ob.matrix_world)
        mats = []
        attach_ref = None
        for i, st in enumerate(frames):
            tag = st["tags"].get(rule["tag"])
            if rule["rule"] == "lockstep":
                if tag is not None:
                    d = np.array(st["xy"]) - np.array(tag)
                    cur = W0.copy()
                    cur[:2, 3] += d
                    last = cur
                else:
                    last = mats[-1] if mats else W0
                    cur = last
                mats.append(cur)
            else:  # parent to the right hand at grasp; released where it is
                if tag is not None:
                    if attach_ref is None:
                        prev = mats[-1] if mats else W0
                        attach_ref = np.linalg.inv(hand_w[i]) @ prev
                    mats.append(hand_w[i] @ attach_ref)
                else:
                    mats.append(mats[-1] if mats else W0)
        canon.key_object_matrices(ob, mats, sc.frame_start)
    # read-back check of what the keys produce (baseline's own bookkeeping; not a metric)
    pos_err, ang_err = 0.0, 0.0
    for i in range(0, len(frames), max(1, len(frames) // 12)):
        sc.frame_set(sc.frame_start + i)
        for r, bname in model.map.items():
            Mb = np.array(rig.pose.bones[bname].matrix)
            Tt = targets[i][r]
            pos_err = max(pos_err, float(np.linalg.norm(Mb[:3, 3] - Tt[:3, 3])))
            R = Mb[:3, :3] @ np.linalg.inv(Tt[:3, :3])
            ang_err = max(ang_err, math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))))
    sc.frame_set(sc.frame_start)
    os.makedirs(a.out, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(a.out, "run.blend"), compress=False)
    shutil.copy(os.path.join(a.scene, "task.json"), os.path.join(a.out, "task.json"))
    log = {"mode": a.mode, "instance": task["instance"], "role_source": source, "rolemap": rolemap,
           "frames": len(frames), "fps": task["world"]["fps"], "duration_s": round((len(frames) - 1) / task["world"]["fps"], 3),
           "keying_readback_max_pos_err_m": round(pos_err, 5), "keying_readback_max_ang_err_deg": round(ang_err, 3),
           "b1_ik_unreached_max_m": round(max(ik_err), 4) if ik_err else None,
           "b1_capsule_offset_range_m": [round(min(capsule_log), 4), round(max(capsule_log), 4)] if capsule_log else None,
           "props": prop_rules,
           "seconds": round(time.time() - t0, 2)}
    json.dump(log, open(os.path.join(a.out, "baseline.json"), "w"), indent=1)
    print("BASELINE", a.mode, task["instance"], json.dumps({k: log[k] for k in ("role_source", "frames", "keying_readback_max_pos_err_m",
                                                                                "keying_readback_max_ang_err_deg", "b1_ik_unreached_max_m", "seconds")}))


if __name__ == "__main__":
    main()
