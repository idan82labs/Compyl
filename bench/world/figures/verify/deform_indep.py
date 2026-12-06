"""Verifier's own skinning and deformation metrics (no track code).

    python -I deform_indep.py compare <fig.json> <poses.json> <engine_posed.json> <blender_posed.json>
    python -I deform_indep.py metrics <fig.json> <poses.json> <out.csv> <label>

Skinning: linear blend and dual-quaternion (Kavan et al. 2008, antipodality resolved against
each vertex's largest influence), written from the papers.

Metrics, per pose (own definitions):
  dV_local   change of the volume enclosed between the skin patch within R of the posed joint
             and the joint centre (signed tetra fan), % of its rest value (R = 0.6 × the
             longer adjacent bone)
  dV_total   whole-body volume change, %
  depth      deepest posed vertex that is inside the body (winding > 0.5) but was outside at
             rest: distance to the posed surface, excluding triangles within 3 cm of it at
             rest, mm
  twist      smallest ratio posed/rest of the true (shoelace, not convex-hull) area of the
             forearm cross-section loop at 25 %, 50 %, 75 %, 95 % of the forearm
  flipped    triangles near the joint whose normal turned by more than 120° relative to the
             rigid rotation of their dominant bone (inverted geometry)
"""
import csv
import json
import sys

import numpy as np


def qmul(a, b):
    w1, x1, y1, z1 = a[..., 0], a[..., 1], a[..., 2], a[..., 3]
    w2, x2, y2, z2 = b[..., 0], b[..., 1], b[..., 2], b[..., 3]
    return np.stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2], axis=-1)


def axis_angle_q(ax, deg):
    ax = np.asarray(ax, float)
    ax = ax / np.linalg.norm(ax)
    t = np.radians(deg) / 2
    return np.array([np.cos(t), *(ax * np.sin(t))])


def q_to_m(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class Rig:
    def __init__(self, doc):
        self.V = np.asarray(doc["vertices"], float)
        q = np.asarray(doc["faces"], np.int64)
        self.T = np.concatenate([q[:, [0, 1, 2]], q[:, [0, 2, 3]]])
        self.bones = doc["bones"]
        self.idx = {b["name"]: i for i, b in enumerate(self.bones)}
        self.head = np.array([b["head"] for b in self.bones], float)
        self.parent = [self.idx[b["parent"]] if b["parent"] else -1 for b in self.bones]
        nv = len(self.V)
        K = 8
        self.bi = np.zeros((nv, K), np.int64)
        self.bw = np.zeros((nv, K))
        cnt = np.zeros(nv, np.int64)
        for g, lst in doc["weights"].items():
            b = self.idx[g]
            for v, w in lst:
                k = cnt[v]
                self.bi[v, k] = b
                self.bw[v, k] = w
                cnt[v] += 1
        self.count = cnt
        order = np.argsort(-self.bw, axis=1)
        self.bi = np.take_along_axis(self.bi, order, 1)
        self.bw = np.take_along_axis(self.bw, order, 1)

    def matrices(self, pose):
        """Per bone (R, t) with posed = R p + t; parents first (exchange order is parents-first)."""
        n = len(self.bones)
        R = np.zeros((n, 3, 3))
        t = np.zeros((n, 3))
        Q = np.zeros((n, 4))
        for i in range(n):
            if self.bones[i]["name"] in pose:
                ax, ay, az, d = pose[self.bones[i]["name"]]
                q = axis_angle_q([ax, ay, az], d)
            else:
                q = np.array([1.0, 0, 0, 0])
            Rl = q_to_m(q)
            tl = self.head[i] - Rl @ self.head[i]
            p = self.parent[i]
            assert p < i, "parents-first order"
            if p < 0:
                R[i], t[i], Q[i] = Rl, tl, q
            else:
                R[i] = R[p] @ Rl
                t[i] = R[p] @ tl + t[p]
                Q[i] = qmul(Q[p], q)
        return R, t, Q

    def lbs(self, pose):
        R, t, _ = self.matrices(pose)
        out = np.zeros_like(self.V)
        for k in range(self.bi.shape[1]):
            b = self.bi[:, k]
            w = self.bw[:, k][:, None]
            out += w * (np.einsum("nij,nj->ni", R[b], self.V) + t[b])
        return out

    def dqs(self, pose):
        R, t, Q = self.matrices(pose)
        # dual part: 0.5 * (0, t) * q
        tq = np.concatenate([np.zeros((len(t), 1)), t], 1)
        D = 0.5 * qmul(tq, Q)
        b0 = self.bi[:, 0]
        qr = np.zeros((len(self.V), 4))
        qd = np.zeros((len(self.V), 4))
        for k in range(self.bi.shape[1]):
            b = self.bi[:, k]
            w = self.bw[:, k]
            s = np.sign(np.einsum("ni,ni->n", Q[b], Q[b0]))
            s[s == 0] = 1
            qr += (w * s)[:, None] * Q[b]
            qd += (w * s)[:, None] * D[b]
        nrm = np.linalg.norm(qr, axis=1)[:, None]
        qr /= nrm
        qd /= nrm
        # rotate + translate: p' = R(qr) p + 2 (qd * conj(qr)).xyz
        conj = qr * np.array([1, -1, -1, -1])
        tt = 2 * qmul(qd, conj)[:, 1:]
        w, x, y, z = qr.T
        v = self.V
        uv = np.cross(qr[:, 1:], v)
        uuv = np.cross(qr[:, 1:], uv)
        return v + 2 * (w[:, None] * uv + uuv) + tt


def winding(P, V, T, chunk=256):
    """Generalised winding number (Jacobson et al. 2013) of points P w.r.t. the triangle mesh."""
    A, B, C = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    out = np.zeros(len(P))
    for s in range(0, len(P), chunk):
        p = P[s:s + chunk][:, None, :]
        a, b, c = A[None] - p, B[None] - p, C[None] - p
        la, lb, lc = (np.linalg.norm(x, axis=2) for x in (a, b, c))
        det = np.einsum("pti,pti->pt", a, np.cross(b, c))
        den = la * lb * lc + np.einsum("pti,pti->pt", a, b) * lc + np.einsum("pti,pti->pt", b, c) * la \
            + np.einsum("pti,pti->pt", c, a) * lb
        out[s:s + chunk] = np.arctan2(det, den).sum(1) / (2 * np.pi)
    return out


def point_tri_dist(p, A, B, C):
    """Distance from point p to each triangle (vectorised, Ericson §5.1.5 via clamped barycentrics)."""
    ab, ac, ap = B - A, C - A, p - A
    # Project onto the plane; inside the triangle use the plane distance, else the nearest edge.
    n = np.cross(ab, ac)
    nn = np.einsum("ij,ij->i", n, n)
    nn[nn == 0] = 1e-30
    s = np.einsum("ij,ij->i", ap, n) / nn
    q = p - s[:, None] * n
    # barycentric of q
    v0, v1, v2 = ab, ac, q - A
    d00 = np.einsum("ij,ij->i", v0, v0); d01 = np.einsum("ij,ij->i", v0, v1)
    d11 = np.einsum("ij,ij->i", v1, v1); d20 = np.einsum("ij,ij->i", v2, v0)
    d21 = np.einsum("ij,ij->i", v2, v1)
    den = d00 * d11 - d01 * d01
    den[den == 0] = 1e-30
    v = (d11 * d20 - d01 * d21) / den
    w = (d00 * d21 - d01 * d20) / den
    u = 1 - v - w
    inside = (u >= 0) & (v >= 0) & (w >= 0)
    dist = np.where(inside, np.abs(s) * np.sqrt(nn), np.inf)

    def seg(a, b):
        ab_ = b - a
        t = np.clip(np.einsum("ij,ij->i", p - a, ab_) / np.maximum(np.einsum("ij,ij->i", ab_, ab_), 1e-30), 0, 1)
        return np.linalg.norm(p - (a + t[:, None] * ab_), axis=1)

    return np.minimum(dist, np.minimum(seg(A, B), np.minimum(seg(B, C), seg(C, A))))


def tet_volume(V, T, o):
    a, b, c = V[T[:, 0]] - o, V[T[:, 1]] - o, V[T[:, 2]] - o
    return np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0


def loops_area(V, T, origin, axis, max_r=0.09):
    """True area of the section loop(s) of plane (origin, axis) within max_r of the origin."""
    d = (V - origin) @ axis
    e = np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]])
    m = d[e[:, 0]] * d[e[:, 1]] < 0
    ee = e[m]
    key = np.sort(ee, 1)
    s = d[ee[:, 0]] / (d[ee[:, 0]] - d[ee[:, 1]])
    pts = V[ee[:, 0]] + (V[ee[:, 1]] - V[ee[:, 0]]) * s[:, None]
    # triangles crossing: each gives a segment between its two crossing edges
    tri_of = np.concatenate([np.arange(len(T))] * 3)[m]
    keys = [tuple(k) for k in key]
    seg = {}
    for t_, k in zip(tri_of, keys):
        seg.setdefault(t_, []).append(k)
    P = {k: p for k, p in zip(keys, pts)}
    adj = {}
    for ks in seg.values():
        if len(ks) == 2:
            adj.setdefault(ks[0], []).append(ks[1])
            adj.setdefault(ks[1], []).append(ks[0])
    u = np.cross(axis, [1.0, 0, 0] if abs(axis[0]) < 0.9 else [0, 1.0, 0])
    u /= np.linalg.norm(u)
    w = np.cross(axis, u)
    seen = set()
    total = 0.0
    for st in adj:
        if st in seen:
            continue
        # walk the loop in order
        loop = [st]
        seen.add(st)
        prev, cur = None, st
        while True:
            nxt = [x for x in adj[cur] if x != prev and x not in seen]
            if not nxt:
                break
            prev, cur = cur, nxt[0]
            seen.add(cur)
            loop.append(cur)
        pl = np.array([P[k] for k in loop]) - origin
        if np.linalg.norm(pl, axis=1).max() > max_r or np.linalg.norm(pl.mean(0)) > max_r * 0.6:
            continue
        x, y = pl @ u, pl @ w
        total += abs(0.5 * np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))
    return total


JOINT = {"elbow_flex": ("lowerarm01.L", ["upperarm01.L", "lowerarm01.L"]),
         "knee_flex": ("lowerleg01.L", ["upperleg01.L", "lowerleg01.L"]),
         "shoulder_abd": ("upperarm01.L", ["upperarm01.L", "clavicle.L"]),
         "hip_flex": ("upperleg01.L", ["upperleg01.L", "lowerleg01.L"]),
         "wrist_twist": ("wrist.L", ["lowerarm01.L", "wrist.L"])}


def metrics(rig, poses, label):
    V, T = rig.V, rig.T
    out = []
    vol0 = tet_volume(V, T, np.zeros(3)).sum()
    for name, pose in poses.items():
        motion = name.rsplit("_", 1)[0]
        angle = float(name.rsplit("_", 1)[1])
        jb, adj = JOINT[motion]
        c = rig.head[rig.idx[jb]]
        L = max(np.linalg.norm(np.asarray(rig.bones[rig.idx[b]]["tail"]) - rig.head[rig.idx[b]]) for b in adj)
        if motion in ("elbow_flex", "wrist_twist"):
            L = np.linalg.norm(rig.head[rig.idx["wrist.L"]] - rig.head[rig.idx["lowerarm01.L"]])
        R = 0.6 * max(L, 0.2)
        tri_c = V[T].mean(1)
        near_t = np.linalg.norm(tri_c - c, axis=1) < R
        for method in ("lbs", "dqs"):
            P = rig.lbs(pose) if method == "lbs" else rig.dqs(pose)
            v0 = tet_volume(V, T[near_t], c).sum()
            v1 = tet_volume(P, T[near_t], c).sum()
            vt = tet_volume(P, T, np.zeros(3)).sum()
            # inverted triangles: normal vs rigidly rotated rest normal of the dominant bone
            Rm, tm, _ = rig.matrices(pose)
            n0 = np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]])
            n1 = np.cross(P[T[:, 1]] - P[T[:, 0]], P[T[:, 2]] - P[T[:, 0]])
            dom = rig.bi[T[:, 0], 0]
            n0r = np.einsum("nij,nj->ni", Rm[dom], n0)
            cosang = np.einsum("ij,ij->i", n0r, n1) / np.maximum(np.linalg.norm(n0r, axis=1) * np.linalg.norm(n1, axis=1), 1e-30)
            flipped = int(((cosang < -0.5) & near_t).sum())
            # penetration depth and overlap volume near the joint
            vnear = np.nonzero(np.linalg.norm(V - c, axis=1) < R)[0]
            nrm = np.zeros_like(P)
            np.add.at(nrm, T[:, 0], n1); np.add.at(nrm, T[:, 1], n1); np.add.at(nrm, T[:, 2], n1)
            nrm /= np.maximum(np.linalg.norm(nrm, axis=1)[:, None], 1e-30)
            nrm0 = np.zeros_like(V)
            np.add.at(nrm0, T[:, 0], n0); np.add.at(nrm0, T[:, 1], n0); np.add.at(nrm0, T[:, 2], n0)
            nrm0 /= np.maximum(np.linalg.norm(nrm0, axis=1)[:, None], 1e-30)
            wp = winding(P[vnear] + 1e-3 * nrm[vnear], P, T)
            w0 = winding(V[vnear] + 1e-3 * nrm0[vnear], V, T)
            inside = vnear[(wp > 0.5) & (w0 < 0.5)]
            depth = 0.0
            A, Bv, C = P[T[:, 0]], P[T[:, 1]], P[T[:, 2]]
            tri_rest_c = tri_c
            for v in inside:
                far = np.linalg.norm(tri_rest_c - V[v], axis=1) > 0.03
                d = point_tri_dist(P[v], A[far], Bv[far], C[far]).min()
                depth = max(depth, d)
            out.append({"label": label, "pose": name, "motion": motion, "angle": angle, "method": method,
                        "dV_local_pct": 100 * (v1 - v0) / v0, "dV_total_pct": 100 * (vt - vol0) / vol0,
                        "depth_mm": 1e3 * depth, "inside_vertices": len(inside), "flipped_tris": flipped})
        if motion == "wrist_twist":
            el, wr = rig.head[rig.idx["lowerarm01.L"]], rig.head[rig.idx["wrist.L"]]
            ax = (wr - el) / np.linalg.norm(wr - el)
            for row, method in zip(out[-2:], ("lbs", "dqs")):
                P = rig.lbs(pose) if method == "lbs" else rig.dqs(pose)
                ratios = []
                for f in (0.25, 0.5, 0.75, 0.95, 1.05):
                    o = el + (wr - el) * f
                    a0 = loops_area(V, T, o, ax)
                    a1 = loops_area(P, T, o, ax)
                    if a0 > 0:
                        ratios.append(a1 / a0)
                row["twist_area_min"] = min(ratios) if ratios else float("nan")
    return out


def main():
    cmd = sys.argv[1]
    doc = json.load(open(sys.argv[2]))
    rig = Rig(doc)
    poses = json.load(open(sys.argv[3]))
    if cmd == "compare":
        eng = json.load(open(sys.argv[4]))
        bl = json.load(open(sys.argv[5]))
        for name, pose in poses.items():
            e_d = np.asarray(eng[name]["dqs"]); e_l = np.asarray(eng[name]["lbs"])
            b = np.asarray(bl[name])
            m_d = rig.dqs(pose); m_l = rig.lbs(pose)
            moved = np.linalg.norm(e_d - rig.V, axis=1)
            f = lambda a, c: (np.linalg.norm(a - c, axis=1).max(), np.percentile(np.linalg.norm(a - c, axis=1), 99))
            print(json.dumps({"pose": name, "max_moved_m": float(moved.max()),
                              "blender_vs_engine_dqs_max_p99_m": f(b, e_d), "blender_vs_engine_lbs_max_p99_m": f(b, e_l),
                              "own_dqs_vs_engine_dqs_max_p99_m": f(m_d, e_d), "own_lbs_vs_engine_lbs_max_p99_m": f(m_l, e_l),
                              "blender_vs_own_dqs_max_p99_m": f(b, m_d)}))
    else:
        rows = metrics(rig, poses, sys.argv[5])
        keys = sorted({k for r in rows for k in r}, key=lambda k: list(rows[0].keys()).index(k) if k in rows[0] else 99)
        with open(sys.argv[4], "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)
        for r in rows:
            print(r)


if __name__ == "__main__":
    main()
