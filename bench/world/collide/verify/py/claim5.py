"""Claim 5: are the manifolds good enough to stand on? Static analysis of resting contacts.

    python -I claim5.py gen N SEED OUT.poses
    python -I claim5.py eval MJPREFIX OURS      (after mjpose.py and `collide-verify narrow`)

Configurations: an upper shape U resting on a lower shape L (a big box, or a plane), tilted by
0..3 deg, penetrating 0.2..3 mm, offset so that the patch may hang over L's edge:
  box-on-box (analytic box collider), mesh-on-box and mesh-on-mesh (convex path, multiccd),
  mesh-on-plane (plane–convex), cylinder-on-box (convex path), capsule-on-box (two points).
U meshes are box-like hulls with extra points on the faces (as robot feet are).

Dense reference: the Winkler (elastic-foundation) patch: on a 400x400 grid under U's footprint,
the depth of U's lowest point below L's top surface (clipped to L's top face extent); pressure
proportional to depth. Reported per engine: centre of pressure error (weights = penetration of
each contact point, as a penalty/soft solver weights them), and the support polygon (convex hull
of the active points, projected on L's top plane) — its area against the true patch area and its
stability margin: the smallest distance from the true CoP to the polygon boundary (negative: the
true CoP is outside the engine's polygon, so the engine cannot support the true load moment).
"""
import sys

import numpy as np
from scipy.spatial import ConvexHull

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from records import fmt, parse  # noqa: E402


def rot(axis, ang):
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


def foot_points(rng, h):
    c = np.array([[sx * h[0], sy * h[1], sz * h[2]] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    extra = []
    for _ in range(int(rng.integers(4, 20))):
        k = int(rng.integers(0, 3))
        p = rng.uniform(-1, 1, 3) * h
        p[k] = h[k] * (1 if rng.uniform() < 0.5 else -1)
        extra.append(p)
    # a chamfer on the sole: cut corners slightly (mesh feet are rarely perfect boxes)
    pts = np.vstack([c, extra])
    if rng.uniform() < 0.5:
        pts[(pts[:, 2] < 0) & (np.abs(pts[:, 0]) > 0.99 * h[0])] *= [0.9, 1, 1]
    return pts


KINDS = ["boxbox", "meshbox", "meshmesh", "meshplane", "cylbox", "capbox"]


def gen(n, seed, out):
    rng = np.random.default_rng(seed)
    lines, kinds = [], []
    for kind in KINDS:
        for _ in range(n):
            h = np.array([rng.uniform(0.05, 0.12), rng.uniform(0.03, 0.06), rng.uniform(0.01, 0.03)])
            tilt = np.radians(rng.uniform(0, 3)) if rng.uniform() < 0.8 else 0.0
            R = rot([*rng.normal(size=2), 0], tilt) @ rot([0, 0, 1], rng.uniform(0, 2 * np.pi))
            pen = rng.uniform(0.2e-3, 3e-3)
            Lh = np.array([0.3, 0.3, 0.1])
            # where U's lowest point sits: depth pen below z = 0 (L's top)
            if kind in ("boxbox", "meshbox", "meshmesh", "meshplane"):
                pts = foot_points(rng, h)
                low = np.min((R @ pts.T)[2])
                U = dict(t=6 if kind == "boxbox" else 7, size=list(h) if kind == "boxbox" else [0, 0, 0],
                         pts=[] if kind == "boxbox" else pts.tolist())
                if kind == "boxbox":
                    low = np.min((R @ np.array([[sx * h[0], sy * h[1], sz * h[2]] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]).T)[2])
            elif kind == "cylbox":
                r, hl = rng.uniform(0.03, 0.08), rng.uniform(0.02, 0.06)
                U = dict(t=5, size=[r, hl, 0], pts=[])
                ax = R[:, 2]
                low = -hl * abs(ax[2]) - r * np.sqrt(max(0, 1 - ax[2] ** 2))
            else:
                r, hl = rng.uniform(0.01, 0.03), rng.uniform(0.04, 0.1)
                R = R @ rot([1, 0, 0], np.pi / 2)  # lying
                U = dict(t=3, size=[r, hl, 0], pts=[])
                ax = R[:, 2]
                low = -hl * abs(ax[2]) - r
            xy = rng.uniform(-0.2, 0.2, 2) if rng.uniform() < 0.7 else rng.uniform(0.2, 0.33, 2) * np.sign(rng.normal(size=2))
            U["pos"] = [xy[0], xy[1], -pen - low]
            U["mat"] = R.ravel().tolist()
            if kind == "meshplane":
                L = dict(t=0, size=[0, 0, 1], pos=[0, 0, 0], mat=np.eye(3).ravel().tolist(), pts=[])
            elif kind == "meshmesh":
                L = dict(t=7, size=[0, 0, 0], pos=[0, 0, -Lh[2]], mat=np.eye(3).ravel().tolist(),
                         pts=foot_points(rng, Lh).tolist())
                # keep L's top face flat: replace extra points by points strictly inside / on faces
                P = np.array(L["pts"])
                P[:, 2] = np.clip(P[:, 2], -Lh[2], Lh[2])
                L["pts"] = P.tolist()
            else:
                L = dict(t=6, size=Lh.tolist(), pos=[0, 0, -Lh[2]], mat=np.eye(3).ravel().tolist(), pts=[])
            a, b = (L, U) if L["t"] <= U["t"] else (U, L)
            lines.append(fmt(a) + " " + fmt(b) + " 0.0")
            kinds.append(f"{kind}:{0 if a is U else 1}")
    open(out, "w").write("\n".join(lines) + "\n")
    open(out + ".kind", "w").write("\n".join(kinds) + "\n")


def hull_planes(g):
    R = np.array(g["mat"]).reshape(3, 3)
    p = np.array(g["pos"])
    if g["t"] == 6:
        h = np.array(g["size"])
        pts = np.array([[sx * h[0], sy * h[1], sz * h[2]] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    elif g["t"] == 7:
        pts = np.array(g["pts"])
    elif g["t"] == 5:
        r, hl = g["size"][:2]
        a = np.linspace(0, 2 * np.pi, 720, endpoint=False)
        pts = np.vstack([np.c_[r * np.cos(a), r * np.sin(a), np.full_like(a, s * hl)] for s in (-1, 1)])
    elif g["t"] == 3:
        r, hl = g["size"][:2]
        u = np.random.default_rng(0).normal(size=(6000, 3))
        u /= np.linalg.norm(u, axis=1)[:, None]
        pts = np.vstack([u * r + [0, 0, hl], u * r - [0, 0, hl]])
    W = (R @ pts.T).T + p
    hull = ConvexHull(W)
    return hull.equations  # n·x + d <= 0 inside


def surface_points(g, n=600000, rng=np.random.default_rng(1)):
    """Dense uniform samples of U's surface (world)."""
    R = np.array(g["mat"]).reshape(3, 3)
    p = np.array(g["pos"])
    t = g["t"]
    if t in (6, 7):
        if t == 6:
            h = np.array(g["size"])
            pts = np.array([[sx * h[0], sy * h[1], sz * h[2]] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
        else:
            pts = np.array(g["pts"])
        hull = ConvexHull(pts)
        tri = pts[hull.simplices]
        ar = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
        k = rng.choice(len(tri), n, p=ar / ar.sum())
        u, v = rng.uniform(size=(2, n))
        m = u + v > 1
        u[m], v[m] = 1 - u[m], 1 - v[m]
        X = tri[k, 0] + u[:, None] * (tri[k, 1] - tri[k, 0]) + v[:, None] * (tri[k, 2] - tri[k, 0])
    elif t == 5:
        r, hl = g["size"][:2]
        a = rng.uniform(0, 2 * np.pi, n)
        cap = rng.uniform(size=n) < r / (r + 2 * hl)
        rr = np.where(cap, r * np.sqrt(rng.uniform(size=n)), r)
        z = np.where(cap, np.sign(rng.uniform(-1, 1, n)) * hl, rng.uniform(-hl, hl, n))
        X = np.c_[rr * np.cos(a), rr * np.sin(a), z]
    else:
        r, hl = g["size"][:2]
        u = rng.normal(size=(n, 3))
        u /= np.linalg.norm(u, axis=1)[:, None]
        side = rng.uniform(size=n) < hl / (hl + r)
        a = rng.uniform(0, 2 * np.pi, n)
        X = np.where(side[:, None], np.c_[r * np.cos(a), r * np.sin(a), rng.uniform(-hl, hl, n)],
                     u * r + np.c_[np.zeros(n), np.zeros(n), np.sign(u[:, 2]) * hl])
    return X @ R.T + p


def patch(U, L, cell=0.5e-3):
    """Winkler patch of U pressing into L's top (z = 0, clipped to L's top face): per grid cell
    the deepest surface sample below z = 0."""
    X = surface_points(U)
    X = X[X[:, 2] < 0]
    if L["t"] != 0:
        Lh = np.array(L["size"]) if L["t"] == 6 else np.array([0.3, 0.3])
        Lc = np.array(L["pos"])
        X = X[(np.abs(X[:, 0] - Lc[0]) <= Lh[0]) & (np.abs(X[:, 1] - Lc[1]) <= Lh[1])]
    if len(X) == 0:
        return None
    ij = np.floor(X[:, :2] / cell).astype(np.int64)
    uniq, inv = np.unique(ij, axis=0, return_inverse=True)
    zmin = np.full(len(uniq), np.inf)
    np.minimum.at(zmin, inv.ravel(), X[:, 2])
    depth = -zmin
    cx = (uniq[:, 0] + 0.5) * cell
    cy = (uniq[:, 1] + 0.5) * cell
    w = depth
    cop = np.array([np.sum(w * cx), np.sum(w * cy)]) / w.sum()
    return cop, len(uniq) * cell * cell, np.c_[cx, cy]


def margin(poly_pts, q):
    """Signed distance from q to the boundary of the convex hull of poly_pts (positive inside)."""
    if len(poly_pts) < 3:
        return -np.inf if len(poly_pts) == 0 else -np.min(np.linalg.norm(poly_pts - q, axis=1))
    try:
        h = ConvexHull(poly_pts)
    except Exception:
        return -np.inf
    return -np.max(h.equations[:, :2] @ q + h.equations[:, 2])


def area(pts):
    if len(pts) < 3:
        return 0.0
    try:
        return ConvexHull(pts).volume
    except Exception:
        return 0.0


def ev(prefix, ours):
    P = [l for l in open(prefix + ".poses") if l.strip()]
    MJ = [l.split() for l in open(prefix + ".mj") if l.strip()]
    O = [l.split() for l in open(ours) if l.strip()]
    kinds = open(sys.argv[4]).read().split()
    rows = {}
    for kk, l, mj, o in zip(kinds, P, MJ, O):
        kind, ui = kk.split(":")
        a, b, _ = parse(l)
        U, L = (a, b) if ui == "0" else (b, a)
        ref = patch(U, L)
        if ref is None:
            continue
        cop, A, cells = ref
        Rz = np.abs(np.array(U["mat"]).reshape(3, 3)[2])
        if Rz.max() > 1 - 1e-12 and kind not in ("capbox",):
            kind = kind + "/flat"
        res = rows.setdefault(kind, {"n": 0, "mj": [], "ours": []})
        res["n"] += 1
        for name, toks, off in (("mj", mj, 2), ("ours", o, 1)):
            n = int(toks[0])
            pts, w = [], []
            for k in range(n):
                c = [float(x) for x in toks[off + 7 * k: off + 7 * k + 7]]
                if c[0] < 0:
                    pts.append(c[1:3])
                    w.append(-c[0])
            pts, w = np.array(pts).reshape(-1, 2), np.array(w)
            if len(w) == 0:
                res[name].append((np.inf, 0.0, -np.inf, 0))
                continue
            ecop = (w[:, None] * pts).sum(0) / w.sum()
            res[name].append((np.linalg.norm(ecop - cop), area(pts) / A, margin(pts, cop), len(w)))
    print(f"{'config':<10}{'n':>5} | {'engine':<5}{'CoP err med':>12}{'CoP err p95':>12}{'CoP err max':>12}{'area ratio med':>15}{'true CoP outside polygon':>26}{'no contact':>11}")
    for kind in [k for kk in KINDS for k in (kk, kk + "/flat")]:
        if kind not in rows:
            continue
        r = rows[kind]
        for name in ("mj", "ours"):
            v = np.array([x[:3] for x in r[name]])
            fin = np.isfinite(v[:, 0])
            e = v[fin, 0]
            print(f"{kind:<10}{r['n']:>5} | {name:<5}{np.median(e) * 1e3:>10.2f}mm{np.percentile(e, 95) * 1e3:>10.2f}mm{e.max() * 1e3:>10.2f}mm"
                  f"{np.median(v[fin, 1]):>15.2f}{np.sum(v[:, 2] < -1e-4):>26}{np.sum(~fin):>11}  pts/patch med {np.median([x[3] for x in r[name]]):.0f}")


if __name__ == "__main__":
    if sys.argv[1] == "gen":
        gen(int(sys.argv[2]), int(sys.argv[3]), sys.argv[4])
    else:
        ev(sys.argv[2], sys.argv[3])
