"""Claim 8 (rays): ours vs MuJoCo's mj_ray vs a bisection referee on the solid's inside test.

    python -I rays.py N SEED DIR CV

Shapes: sphere, capsule, ellipsoid, cylinder, box, convex point cloud (MuJoCo: the hull of the
inline vertices), at random poses; rays start outside the solid (MuJoCo's mj_ray returns the
exit point from inside, ours returns 0 by design, so inside origins are not compared), aimed at a
random point inside the shape's bounding sphere (hits) or anywhere (mostly misses), including
grazing rays aimed at the silhouette. MuJoCo's poses are used for everyone. The referee scans
t on a 20,000-step grid for the first inside sample and bisects 200 times (it can miss a hit
thinner than the grid: those poses are counted, not compared).
"""
import os
import subprocess
import sys

import numpy as np
import mujoco
from scipy.spatial import ConvexHull

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from records import fmt  # noqa: E402
from mjpose import build, mat2quat  # noqa: E402

TYPES = [2, 3, 4, 5, 6, 7]
NAMES = {2: "sphere", 3: "capsule", 4: "ellipsoid", 5: "cylinder", 6: "box", 7: "mesh"}


def inside_fn(g):
    R = np.array(g["mat"]).reshape(3, 3)
    p = np.array(g["pos"])
    s = g["size"]
    t = g["t"]
    if t == 7:
        eq = ConvexHull(np.array(g["pts"])).equations

    def f(X):
        X = np.atleast_2d(X)
        Q = (X - p) @ R  # rows: R^T (x - p)
        if t == 2:
            return np.sum(Q * Q, 1) <= s[0] ** 2
        if t == 3:
            z = np.clip(Q[:, 2], -s[1], s[1])
            return Q[:, 0] ** 2 + Q[:, 1] ** 2 + (Q[:, 2] - z) ** 2 <= s[0] ** 2
        if t == 4:
            return np.sum((Q / np.array(s)) ** 2, 1) <= 1
        if t == 5:
            return (Q[:, 0] ** 2 + Q[:, 1] ** 2 <= s[0] ** 2) & (np.abs(Q[:, 2]) <= s[1])
        if t == 6:
            return np.all(np.abs(Q) <= np.array(s), 1)
        return np.all(Q @ eq[:, :3].T + eq[:, 3] <= 0, 1)
    return f


def main(n, seed, out, cv):
    os.makedirs(out, exist_ok=True)
    rng = np.random.default_rng(seed)
    recs, rays, meta = [], [], []
    for _ in range(n):
        t = TYPES[int(rng.integers(0, 6))]
        sz = list(rng.uniform(0.05, 0.5, 3))
        g = dict(t=t, size=sz, pos=rng.uniform(-1, 1, 3).tolist(), mat=np.eye(3).ravel().tolist(), pts=[])
        if t == 7:
            g["pts"] = (rng.normal(size=(int(rng.integers(8, 30)), 3)) * rng.uniform(0.05, 0.4, 3)).tolist()
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        w, x, y, z = q
        g["mat"] = [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z),
                    1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x),
                    1 - 2 * (x * x + y * y)]
        dummy = dict(t=2, size=[0.01, 0, 0], pos=[100, 100, 100], mat=np.eye(3).ravel().tolist(), pts=[])
        m = build(g, dummy, {}, 0.0)
        d = mujoco.MjData(m)
        d.qpos[0:3] = g["pos"]
        d.qpos[3:7] = mat2quat(g["mat"])
        d.qpos[7:10] = dummy["pos"]
        d.qpos[10:14] = [1, 0, 0, 0]
        mujoco.mj_forward(m, d)
        h = dict(g)
        h["pos"] = d.geom_xpos[0].tolist()
        h["mat"] = d.geom_xmat[0].tolist()
        if t == 7:
            mid = m.geom_dataid[0]
            h["pts"] = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]].astype(float).tolist()
        inside = inside_fn(h)
        rb = float(m.geom_rbound[0])
        c = np.array(h["pos"])
        while True:
            o = c + rng.normal(size=3) / np.sqrt(3) * 3 * rb
            if not inside(o)[0]:
                break
        kind = rng.uniform()
        if kind < 0.6:
            tgt = c + rng.uniform(-1, 1, 3) * rb
        else:
            tgt = c + rng.normal(size=3) * 2 * rb
        dvec = tgt - o
        dvec /= np.linalg.norm(dvec)
        gid = np.zeros(1, dtype=np.int32)
        nrm = np.zeros(3)
        tm = mujoco.mj_ray(m, d, o, dvec, None, 1, -1, gid, nrm)
        if tm >= 0 and gid[0] != 0:
            tm = -1
        # referee
        L = 3 * rb + np.linalg.norm(o - c) + rb
        ts = np.linspace(0, L, 20001)
        tr = None
        ins = inside(o + ts[:, None] * dvec)
        if ins.any():
            k = int(np.argmax(ins))
            lo, hi = ts[k - 1], ts[k]
            for _ in range(200):
                mid_ = 0.5 * (lo + hi)
                if inside(o + mid_ * dvec)[0]:
                    hi = mid_
                else:
                    lo = mid_
            tr = hi
        recs.append(fmt(h) + " " + fmt(dummy) + " 0.0")
        rays.append(" ".join(repr(float(x)) for x in [*o, *dvec]))
        meta.append((t, tm, nrm.copy(), tr, L / 20000))
    open(os.path.join(out, "rays.poses"), "w").write("\n".join(recs) + "\n")
    open(os.path.join(out, "rays.txt"), "w").write("\n".join(rays) + "\n")
    r = subprocess.run([cv, "rays", os.path.join(out, "rays.poses"), os.path.join(out, "rays.txt")],
                       capture_output=True, text=True, check=True)
    ours = r.stdout.strip().split("\n")
    tab = {}
    for (t, tm, nm, tr, step), o in zip(meta, ours):
        e = tab.setdefault(NAMES[t], dict(n=0, hits_ref=0, ours_vs_ref=[], mj_vs_ref=[], n_ours_mj=[],
                                          miss_ours=0, miss_mj=0, extra_ours=0, extra_mj=0))
        e["n"] += 1
        to = None if o == "none" else float(o.split()[0])
        no = None if o == "none" else np.array([float(x) for x in o.split()[1:4]])
        tmj = None if tm < 0 else tm
        if tr is None:
            e["extra_ours"] += to is not None
            e["extra_mj"] += tmj is not None
            continue
        e["hits_ref"] += 1
        if to is None:
            e["miss_ours"] += 1
        else:
            e["ours_vs_ref"].append(abs(to - tr))
        if tmj is None:
            e["miss_mj"] += 1
        else:
            e["mj_vs_ref"].append(abs(tmj - tr))
        if to is not None and tmj is not None:
            e["n_ours_mj"].append(float(np.max(np.abs(no - nm))))
    print(f"{'shape':<10}{'rays':>6}{'hits':>6}{'|ours-ref|':>12}{'|mj-ref|':>12}{'|n ours-mj|':>13}{'ours miss':>10}{'mj miss':>9}{'ours extra':>11}{'mj extra':>10}")
    for k, e in tab.items():
        mx = lambda v: max(v) if v else 0.0  # noqa: E731
        print(f"{k:<10}{e['n']:>6}{e['hits_ref']:>6}{mx(e['ours_vs_ref']):>12.2e}{mx(e['mj_vs_ref']):>12.2e}{mx(e['n_ours_mj']):>13.2e}"
              f"{e['miss_ours']:>10}{e['miss_mj']:>9}{e['extra_ours']:>11}{e['extra_mj']:>10}")


if __name__ == "__main__":
    main(int(sys.argv[1]), int(sys.argv[2]), sys.argv[3], sys.argv[4])
