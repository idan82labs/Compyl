"""Stage 7: run the engine's own motion lint on the same control clips (floor B, 120 and 24 fps).

  python -I lint.py --scratch SCRATCH [--runner PATH]

The lint is reached through its public library API by `lint_runner/` (a separate crate depending on
crates/forma-world by path; no engine file is edited): rig dump -> rig::map_roles (roles given as overrides) ->
rig::build_character -> rig::from_bone_keys -> lint::lint_clip with SourceMode::Imported. This script exports the
rig dump and the per-frame pose-bone keys from the referee's control .blend (the same motion the referee judged),
runs the runner and writes bench/world/controls/results/lint.json.

Two variants are run:
  fallback  - the rig exactly as built (ASF rest pose). The CMU rest pose has the legs abducted ~20 deg, so the
              sole slabs are rolled in rest; the engine's sole detection (lowest 8 mm band) then rejects them and
              uses its proportional default contacts (note SOLE_FALLBACK). This is what any imported CMU clip gets.
  flatsole  - the same posed geometry with the foot and toe REST frames re-parametrised: both are rotated about the
              ankle by the minimal rotation W that makes the rest sole plane horizontal, the sole points with them,
              and every key is conjugated (basis' = D^-1 basis D, D = Rest^-1 Wa Rest) so the posed bone matrices and
              vertices are unchanged. The engine then takes its contacts from the same sole slabs the referee uses.
              Joint-limit readings (M9) at the ankle are rest-relative and shift with W; read M9 from `fallback`.

Known approximation of this path (engine behaviour, reported, not changed): the engine keeps only role bones and
holds unmapped in-between bones at rest. Of the CMU bones, `upperneck` (between Neck and Head) and `lwrist/rwrist`
(between LowerArm and Hand) are therefore frozen; `lhipjoint/rhipjoint` have no DoF anyway.
"""
import argparse
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

import bpy  # noqa: E402
import numpy as np  # noqa: E402

from clips import CLIPS  # noqa: E402

ROLES = {"Hips": "root", "Spine": "lowerback", "Chest": "upperback", "UpperChest": "thorax", "Neck": "lowerneck",
         "Head": "head"}
for S, c in (("Left", "l"), ("Right", "r")):
    ROLES.update({f"{S}Shoulder": c + "clavicle", f"{S}UpperArm": c + "humerus", f"{S}LowerArm": c + "radius",
                  f"{S}Hand": c + "hand", f"{S}UpperLeg": c + "femur", f"{S}LowerLeg": c + "tibia",
                  f"{S}Foot": c + "foot", f"{S}Toes": c + "toes"})


def tq(M):
    M = np.asarray(M)
    import mathutils
    q = mathutils.Matrix(M[:3, :3].tolist()).to_quaternion()
    return {"t": M[:3, 3].tolist(), "q": [q.x, q.y, q.z, q.w]}


def sole_rotation(P):
    """Minimal rotation taking the fitted plane normal of points P (n,3) to +Z."""
    from scipy.spatial.transform import Rotation as Rot
    c = P.mean(axis=0)
    n = np.linalg.svd(P - c)[2][2]
    n = n if n[2] > 0 else -n
    ax = np.cross(n, [0, 0, 1.0])
    s_ = np.linalg.norm(ax)
    if s_ < 1e-9:
        return np.eye(3)
    return Rot.from_rotvec(ax / s_ * np.arctan2(s_, n[2])).as_matrix()


def export(run_dir, out_json, variant="fallback"):
    bpy.ops.wm.open_mainfile(filepath=os.path.join(run_dir, "control.blend"))
    truth = json.load(open(os.path.join(run_dir, "truth.json")))
    sc = bpy.context.scene
    rig = bpy.data.objects["CharacterRig"]
    body = bpy.data.objects["CharacterBody"]
    bones = []
    for b in rig.data.bones:
        bones.append({"name": b.name, "parent": b.parent.name if b.parent else None, "head": list(b.head_local),
                      "tail": list(b.tail_local), "rest": tq(np.array(b.matrix_local))})
    me = body.data
    sole = []
    for p in truth["parts"]:
        if p["part"].startswith("sole_"):
            bone = ROLES[("Left" if p["part"].endswith(".L") else "Right") + ("Foot" if "rear" in p["part"] else "Toes")]
            for i in truth["sole_vertices"]["L" if p["part"].endswith(".L") else "R"]["all"]:
                if i in p["vertices"]:
                    sole.append([bone, list(me.vertices[i].co)])
    D = {}       # bone -> 4x4 local re-parametrisation (flatsole variant)
    if variant == "flatsole":
        rest = {b.name: np.array(b.matrix_local) for b in rig.data.bones}
        for c in "lr":
            pts = np.array([p for b, p in sole if b in (c + "foot", c + "toes")])
            W = sole_rotation(pts)
            Wa = np.eye(4)
            Wa[:3, :3] = W
            ank = np.array(rig.data.bones[c + "foot"].head_local)
            Wa[:3, 3] = ank - W @ ank
            for bn in (c + "foot", c + "toes"):
                D[bn] = np.linalg.inv(rest[bn]) @ Wa @ rest[bn]
                for e in bones:
                    if e["name"] == bn:
                        e["head"] = (Wa[:3, :3] @ e["head"] + Wa[:3, 3]).tolist()
                        e["tail"] = (Wa[:3, :3] @ e["tail"] + Wa[:3, 3]).tolist()
                        e["rest"] = tq(Wa @ rest[bn])
            for k, (b, p) in enumerate(sole):
                if b in (c + "foot", c + "toes"):
                    sole[k] = [b, (W @ np.array(p) + Wa[:3, 3]).tolist()]
    f0, f1 = sc.frame_start, sc.frame_end
    tracks = {b.name: {"bone": b.name, "rot": [], "loc": []} for b in rig.pose.bones}
    obj = []
    for f in range(f0, f1 + 1):
        sc.frame_set(f)
        obj.append(tq(np.array(rig.matrix_world)))
        for pb in rig.pose.bones:
            if pb.name in D:
                Bm = np.array(pb.matrix_basis)
                Bn = np.linalg.inv(D[pb.name]) @ Bm @ D[pb.name]
                e = tq(Bn)
                tracks[pb.name]["rot"].append(e["q"])
                tracks[pb.name]["loc"].append(e["t"])
                continue
            q = pb.rotation_quaternion
            tracks[pb.name]["rot"].append([q.x, q.y, q.z, q.w])
            tracks[pb.name]["loc"].append(list(pb.location))
    fl = bpy.data.objects["floor"]
    V = np.array([v.co[:] for v in fl.data.vertices])
    lo, hi = V.min(axis=0), V.max(axis=0)
    M = np.array(fl.matrix_world)
    C = np.eye(4)
    C[:3, 3] = (lo + hi) / 2
    floor = tq(M @ C)
    floor["half"] = ((hi - lo) / 2).tolist()
    data = {"fps": sc.render.fps / sc.render.fps_base, "frame_start": f0, "gravity": [0.0, 0.0, -9.81],
            "mass_kg": truth["mass_kg"], "armature": rig.name, "roles": ROLES, "bones": bones, "sole_points": sole,
            "object": obj, "tracks": list(tracks.values()), "floor": floor}
    json.dump(data, open(out_json, "w"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scratch", required=True)
    ap.add_argument("--runner", default=None)
    a = ap.parse_args()
    runner = a.runner or os.path.join(a.scratch, "target", "release", "control-lint-runner")
    out = {"schema": "forma-world-bench/controls-lint@2", "path": "rig::from_bone_keys -> lint::lint_clip (Imported)",
           "variants": {"fallback": {}, "flatsole": {}}}
    ld = os.path.join(a.scratch, "lint")
    os.makedirs(ld, exist_ok=True)
    for variant, c, fps in [(v, c, f) for v in ("fallback", "flatsole") for c in CLIPS for f in (120, 24)]:
            runs = out["variants"][variant]
            name = f"{c['id']}_B_{fps}"
            inp = os.path.join(ld, f"{name}_{variant}.in.json")
            res = os.path.join(ld, f"{name}_{variant}.out.json")
            export(os.path.join(a.scratch, "runs", name), inp, variant)
            r = subprocess.run([runner, inp, res], capture_output=True, text=True)
            if r.returncode != 0:
                runs[name] = {"error": r.stderr[-500:]}
                continue
            runs[name] = json.load(open(res))
            os.remove(inp)
            fs = runs[name].get("findings", [])
            worst = {}
            for f in fs:
                fam = f["code"].split("_")[0]
                order = {"Pass": 0, "Warn": 1, "Fail": 2}
                if fam not in worst or order.get(f["severity"], 0) > order.get(worst[fam], 0):
                    worst[fam] = f["severity"]
            print(variant, name, runs[name].get("error", ""), runs[name].get("character", {}).get("notes", "")[-3:], " ".join(f"{k}:{v[0]}" for k, v in sorted(worst.items())), flush=True)
    json.dump(out, open(os.path.join(HERE, "results", "lint.json"), "w"), indent=0)


if __name__ == "__main__":
    main()
