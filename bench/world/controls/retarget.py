"""Stage 8 (secondary, lower confidence): retarget three CMU walks onto bench rig (a), `mixamo`, and re-judge.

  python -I retarget.py --scratch SCRATCH [--clips 16_15,35_01,07_01]

Method (contact-preserving, no tuning to the verdicts):
  * rig (a) is built fresh with rigs/build_rig.py --style mixamo (1.75 m, 73 kg, T-pose, sole at z = 0).
  * Orientation transfer through the baselines' canonical model (baselines/canon.py CanonRig): for every role the
    CMU world bone rotation (ASF rest = identity frame) is expressed as a canonical absolute rotation
    A = R_cmu * align_cmu^-1, where align_cmu takes the CMU rest bone direction to the canonical direction
    (limbs) or is identity (trunk/head/feet); rig (a) gets A * align_a * Rrest_a, i.e. the same canonical pose.
    Roles: pelvis=root, spine=lowerback, chest=thorax, neck=lowerneck, head=head, shoulder=clavicle,
    upper_arm=humerus, forearm=radius, hand=hand, thigh=femur, shin=tibia, foot=foot, toe=toes.
  * Positions: one affine map per foot, x' = s x, y' = s y, z' = h_a + s (z - floor_side(x, y) - h_cmu), with
    s = leg_a / leg_cmu (thigh+shin), h = ankle height above the sole, floor_side = the fitted floor (condition B)
    under that foot. The mid-hip goes through the same map with the mean floor. Two-bone IK then puts each ankle
    exactly on its mapped target (knee kept in its plane), so a CMU foot that is planted (flat at ankle height
    h_cmu above the fitted floor) lands flat at h_a above rig (a)'s level floor: contacts are preserved to the
    extent the CMU contacts were planted; the fitted slope (<= 1 deg) is removed from heights only, not from
    orientations.
  * Keys are written with canon.bake_targets (the baselines' own keyer); a read-back check is logged.
  * Floor: a level box with its top at z = 0; task.json as for the own-skeleton controls (M13 post-hoc, N/A).
Run at 24 fps (every 5th frame, as the own-skeleton controls) and 120 fps, then verify_blend.py on each.
"""
import argparse
import json
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BENCH = os.path.dirname(HERE)
sys.path.insert(0, BENCH)
sys.path.insert(0, HERE)

import bpy  # noqa: E402
import numpy as np  # noqa: E402
from scipy.spatial.transform import Rotation as Rot  # noqa: E402

from baselines import canon  # noqa: E402
from baselines.clip import between  # noqa: E402
from common import bpyutil  # noqa: E402

PY = sys.executable
CLIPS = ["16_15", "35_01", "07_01"]
CMU = {"pelvis": "root", "spine": "lowerback", "chest": "thorax", "neck": "lowerneck", "head": "head"}
MIX = {"pelvis": "Hips", "spine": "Spine", "chest": "Spine2", "neck": "Neck", "head": "Head"}
for _s, _c, _S in (("L", "l", "Left"), ("R", "r", "Right")):
    CMU.update({f"shoulder.{_s}": _c + "clavicle", f"upper_arm.{_s}": _c + "humerus", f"forearm.{_s}": _c + "radius",
                f"hand.{_s}": _c + "hand", f"thigh.{_s}": _c + "femur", f"shin.{_s}": _c + "tibia",
                f"foot.{_s}": _c + "foot", f"toe.{_s}": _c + "toes"})
    MIX.update({f"shoulder.{_s}": _S + "Shoulder", f"upper_arm.{_s}": _S + "Arm", f"forearm.{_s}": _S + "ForeArm",
                f"hand.{_s}": _S + "Hand", f"thigh.{_s}": _S + "UpLeg", f"shin.{_s}": _S + "Leg",
                f"foot.{_s}": _S + "Foot", f"toe.{_s}": _S + "ToeBase"})
MIX = {r: "mixamorig:" + b for r, b in MIX.items()}


def build(scratch, rigdir, cid, fps, out):
    K = np.load(os.path.join(scratch, "prep", cid, "fk.npz"))
    info = json.load(open(os.path.join(scratch, "prep", cid, "prep.json")))
    names = [str(n) for n in K["names"]]
    ix = {n: i for i, n in enumerate(names)}
    step = int(round(info["fps"] / fps))
    fr = np.arange(0, K["head"].shape[0], step)
    rot, head = K["rot"][fr], K["head"][fr]
    # sanity: ASF rest frame is identity, so bone vectors are rot @ rest vectors
    i = ix["ltibia"]
    err = np.abs(np.einsum("tij,j->ti", rot[:, i], K["rest_tail"][i] - K["rest_head"][i]) - (K["tail"][fr, i] - head[:, i])).max()
    assert err < 1e-6, err
    align_c = {}
    for r in canon.ROLES:
        if r in canon.CANON_DIR:
            b = ix[CMU[r]]
            align_c[r] = between(K["rest_tail"][b] - K["rest_head"][b], canon.CANON_DIR[r]).as_matrix()
        else:
            align_c[r] = np.eye(3)
    leg_c = sum(float(np.linalg.norm(K["rest_tail"][ix[b]] - K["rest_head"][ix[b]])) for b in ("lfemur", "ltibia"))

    bpy.ops.wm.open_mainfile(filepath=os.path.join(rigdir, "rig_mixamo.blend"))
    sc = bpy.context.scene
    arm = bpy.data.objects["CharacterRig"]
    model = canon.CanonRig(arm, MIX)
    assert len(model.map) == len(canon.ROLES)
    Mw = np.array(arm.matrix_world)
    Minv = np.linalg.inv(Mw)
    truth = json.load(open(os.path.join(rigdir, "rig_mixamo.truth.json")))
    h_a = truth["rest"]["ankle_height_m"]          # rig (a) ankle above its sole (sole at z = 0)
    h_c = info["sole"]["ankle_height"]             # CMU ankle above its modelled sole
    s = (model.len_thigh + model.len_shin) / leg_c
    ff = info["floor_fit"]
    x0, b, a0, d = np.array(ff["x0"]), np.array(ff["slope"]), ff["a"], ff["side_offset_m"]

    def floor_z(xy, side):
        off = {"L": 0.5 * d, "R": -0.5 * d, None: 0.0}[side]
        return a0 + off + b @ (xy - x0)

    def mp(P, side):
        return np.array([s * P[0], s * P[1], h_a + s * (P[2] - floor_z(P[:2], side) - h_c)])

    targets, ik_err = [], []
    for t in range(len(fr)):
        A = {r: rot[t, ix[CMU[r]]] @ align_c[r].T for r in canon.ROLES}
        Q = {}
        for r in canon.ROLES:
            par = canon.ROLE_PARENT[r]
            Q[r] = Rot.from_matrix(A[r] if par is None else A[par].T @ A[r])
        mid = (head[t, ix["lfemur"]] + head[t, ix["rfemur"]]) / 2
        root = (Minv @ np.r_[mp(mid, None), 1.0])[:3]
        A2, p = model.fk(root, 0.0, Q)
        e = 0.0
        for side, c in (("L", "l"), ("R", "r")):
            tgt = (Minv @ np.r_[mp(head[t, ix[c + "foot"]], side), 1.0])[:3]
            e = max(e, model.two_bone_ik(A2, p, side, tgt))
        ik_err.append(e)
        targets.append(model.targets(A2, p))
    sc.render.fps, sc.render.fps_base = fps, 1.0
    sc.frame_start, sc.frame_end = 1, len(targets)
    canon.bake_targets(arm, model, targets)
    pos_err = 0.0
    for k in range(0, len(targets), max(1, len(targets) // 12)):
        sc.frame_set(1 + k)
        for r, bn in model.map.items():
            pos_err = max(pos_err, float(np.linalg.norm(np.array(arm.pose.bones[bn].matrix)[:3, 3] - targets[k][r][:3, 3])))
    # level floor, top at z = 0, under the whole path
    sc.frame_set(1)
    allx = np.array([(Mw @ targets[k]["pelvis"])[:2, 3] for k in range(len(targets))])
    lo, hi = allx.min(axis=0) - 1.5, allx.max(axis=0) + 1.5
    bpyutil.boxes_object("floor", [(((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, -0.25), (hi[0] - lo[0], hi[1] - lo[1], 0.5))],
                         bpyutil.material("floor_a", (0.72, 0.72, 0.7, 1)))
    os.makedirs(out, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out, "control.blend"), compress=False)
    end = (Mw @ targets[-1]["pelvis"])[:3, 3]
    task = {
        "schema": "forma-world-bench/task@1", "instance": f"CTRL_RT_{cid}_{fps}", "scenario": "CTRL_walk", "seed": 0,
        "description": f"CMU mocap control {cid} retargeted onto rig (a) mixamo, level floor, {fps} fps",
        "units": {"length": "m", "mass": "kg", "time": "s", "angle": "rad"}, "up_axis": "Z",
        "world": {"gravity": [0.0, 0.0, -9.81], "fps": fps, "frame_start": 1},
        "character": {"armature_object": "CharacterRig", "mesh_object": "CharacterBody",
                      "declared_height_m": truth["height_m"], "declared_mass_kg": truth["mass_kg"]},
        "objects": {"floor": {"role": "ground", "static": True, "friction": 0.8, "info": {"type": "level", "top_z_m": 0.0}}},
        "goal": {"type": "walk_to", "position": [float(end[0]), float(end[1]), 0.0], "tolerance_m": 0.25, "support": "floor",
                 "post_hoc": True, "note": "post-hoc goal = the clip's own end point (M13 only checks the end stance)"},
    }
    json.dump(task, open(os.path.join(out, "task.json"), "w"), indent=1)
    json.dump(truth, open(os.path.join(out, "truth.json"), "w"), indent=1)
    return {"scale": s, "frames": len(targets), "ik_unreached_max_m": float(max(ik_err)),
            "keying_readback_max_pos_err_m": pos_err, "h_cmu": h_c, "h_a": h_a}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scratch", required=True)
    ap.add_argument("--clips", default=",".join(CLIPS))
    a = ap.parse_args()
    rigdir = os.path.join(a.scratch, "retarget", "rig")
    if not os.path.exists(os.path.join(rigdir, "rig_mixamo.blend")):
        subprocess.run([PY, "-I", os.path.join(BENCH, "rigs", "build_rig.py"), "--style", "mixamo", "--out", rigdir],
                       check=True, capture_output=True)
    res = {"schema": "forma-world-bench/controls-retarget@1", "rig": "a (mixamo, build_rig.py)", "runs": {}}
    for cid in a.clips.split(","):
        for fps in (24, 120):
            out = os.path.join(a.scratch, "retarget", f"{cid}_{fps}")
            log = build(a.scratch, rigdir, cid, fps, out)
            r = subprocess.run([PY, "-I", os.path.join(BENCH, "verify_blend.py"), "--blend", os.path.join(out, "control.blend"),
                                "--truth", os.path.join(out, "truth.json"), "--task", os.path.join(out, "task.json"),
                                "--out", os.path.join(out, "verify"), "--label", f"{cid} retarget mixamo {fps} fps"],
                               capture_output=True, text=True)
            mpath = os.path.join(out, "verify", "metrics.json")
            log["referee"] = json.load(open(mpath)) if os.path.exists(mpath) else {"error": r.stderr[-600:]}
            if "blend" in log["referee"]:
                log["referee"]["blend"] = os.path.relpath(log["referee"]["blend"], a.scratch)   # no machine paths
            res["runs"][f"{cid}_{fps}"] = log
            print("RETARGET", cid, fps, {k: v for k, v in log.items() if k != "referee"}, flush=True)
    json.dump(res, open(os.path.join(HERE, "results", "retarget.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
