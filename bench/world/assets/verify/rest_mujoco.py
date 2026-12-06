#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Claim 5: resting poses re-derived in MuJoCo (not the engine's Rapier, not Bullet).

Per asset: own loading and frame (vlib), own centre of mass (exact or voxel fill), convex
hull collision (as the engine and Blender use), uniform density about our COM. N drops
from uniformly random orientations (seeded), released 5 cm above (the default pose 1 deg off upright, as the engine confirms it) a plane with zero
velocity, 6 s at 1 ms, friction 0.5. A drop's result is the body-frame down direction;
results are matched to the engine's poses by angle (< 15 deg; rolls within 25 deg), else
clustered as "unmatched". Stable set = poses reached by >= 5 % of drops.

    FORMA_ASSET_CACHE=... FORMA_ASSET_LIB=... python rest_mujoco.py --ids a,b,... --drops 40 --out rest.json
"""
import argparse, json, math, os, sys
import numpy as np
import mujoco
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlib  # noqa


def xml_for(hull, com, mass, inertia, quat, pos):
    verts = " ".join(f"{x:.6f}" for x in hull.vertices.ravel())
    return f"""<mujoco><option timestep="0.001" gravity="0 0 -9.81"/>
<asset><mesh name="h" vertex="{verts}"/></asset>
<worldbody><geom type="plane" size="20 20 0.1" friction="0.5 0.005 0.0001"/>
<body name="b" pos="{pos[0]} {pos[1]} {pos[2]}" quat="{quat[3]} {quat[0]} {quat[1]} {quat[2]}"><freejoint/>
<inertial pos="{com[0]} {com[1]} {com[2]}" mass="{mass}" fullinertia="{inertia[0,0]} {inertia[1,1]} {inertia[2,2]} {inertia[0,1]} {inertia[0,2]} {inertia[1,2]}"/>
<geom type="mesh" mesh="h" friction="0.5 0.005 0.0001" contype="1" conaffinity="1"/></body></worldbody></mujoco>"""


def run(aid, cache, lib, drops, seed):
    L = vlib.lock()
    m, _ = vlib.normalise(vlib.load_source(cache, L[aid]))
    com, vol, how = vlib.com_and_volume(m)
    hull = m.convex_hull
    rec = json.load(open(os.path.join(lib, aid + ".json")))
    mass = max(rec["mass"]["value"], 1e-3)
    # inertia of the hull at uniform density (about its own COM), moved to our COM (parallel axis)
    hi = hull.copy()
    hi.density = mass / max(hull.volume, 1e-9)
    I = np.asarray(hi.moment_inertia) + mass * (np.dot(hi.center_mass - com, hi.center_mass - com) * np.eye(3)
                                               - np.outer(hi.center_mass - com, hi.center_mass - com))
    ev = np.linalg.eigvalsh(I)
    if ev.min() <= 0:
        I = I + np.eye(3) * (abs(ev.min()) + 1e-6 * mass)
    rng = np.random.default_rng(seed)
    downs, tilts = [], []
    for k in range(drops + 1):
        if k == 0:  # default pose, released 1 deg off upright about a seeded horizontal axis
            ax = rng.normal(size=3); ax[2] = 0; ax /= np.linalg.norm(ax)
            q = R.from_rotvec(ax * math.radians(1.0)).as_quat()
        else:
            q = R.random(random_state=rng.integers(1 << 31)).as_quat()
        rot = R.from_quat(q)
        lowest = rot.apply(hull.vertices)[:, 2].min()
        pos = [0, 0, 0.05 - lowest]
        model = mujoco.MjModel.from_xml_string(xml_for(hull, com, mass, I, q, pos))
        data = mujoco.MjData(model)
        for _ in range(6000):
            mujoco.mj_step(model, data)
        qw = data.qpos[3:7]
        rq = R.from_quat([qw[1], qw[2], qw[3], qw[0]])
        down = rq.inv().apply([0, 0, -1.0])
        downs.append(down)
        if k == 0:
            tilts.append(math.degrees(math.acos(np.clip(rq.apply([0, 0, 1])[2], -1, 1))))
    poses = rec["rest"]["poses"]
    eng = [(p["name"], np.asarray(p["down"], float) / np.linalg.norm(p["down"])) for p in poses]
    def match(d):
        best = min(eng, key=lambda e: math.acos(np.clip(np.dot(e[1], d), -1, 1)))
        ang = math.degrees(math.acos(np.clip(np.dot(best[1], d), -1, 1)))
        return best[0] if ang < 15 else None, ang
    res = {}
    unmatched = []
    for d in downs[1:]:
        nm, ang = match(d)
        if nm is None:
            unmatched.append(d)
            nm = "unmatched"
        res[nm] = res.get(nm, 0) + 1
    # cluster unmatched (20 deg)
    clusters = []
    for d in unmatched:
        for c in clusters:
            if math.degrees(math.acos(np.clip(np.dot(c[0], d), -1, 1))) < 20:
                c[1] += 1
                break
        else:
            clusters.append([d, 1])
    share = {k: v / drops for k, v in res.items()}
    eng_share = {p["name"]: p["drop_share"] for p in poses}
    stable_mj = {k for k, v in share.items() if v >= 0.05 and k != "unmatched"}
    default_mj = math.degrees(math.acos(np.clip(np.dot(downs[0], [0, 0, -1]), -1, 1)))
    return {"id": aid, "category": rec["category"], "com_how": how, "mass": mass,
            "engine_default_stable": rec["rest"]["default_stable"],
            "engine_poses": [p["name"] for p in poses],
            "mj_default_tilt_deg": round(default_mj, 2), "mj_default_stable": default_mj <= 2.0,
            "mj_share": share, "engine_share": eng_share,
            "unmatched_clusters": [{"down": [round(x, 3) for x in c[0]], "n": c[1]} for c in clusters],
            "mj_stable_set": sorted(stable_mj),
            "engine_poses_never_reached": sorted(set(eng_share) - set(res) - {"default"}),
            "tv_distance": round(0.5 * sum(abs(share.get(k, 0) - eng_share.get(k, 0)) for k in set(share) | set(eng_share)), 3)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ids", required=True)
    ap.add_argument("--drops", type=int, default=40)
    ap.add_argument("--seed", type=int, default=11)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    cache, lib = os.environ["FORMA_ASSET_CACHE"], os.environ["FORMA_ASSET_LIB"]
    out = []
    for aid in a.ids.split(","):
        try:
            r = run(aid, cache, lib, a.drops, a.seed)
        except Exception as x:  # noqa
            r = {"id": aid, "error": repr(x)}
        out.append(r)
        print(json.dumps({k: r.get(k) for k in ("id", "mj_default_tilt_deg", "engine_default_stable", "mj_stable_set", "engine_poses", "tv_distance", "error")}), flush=True)
        json.dump(out, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
