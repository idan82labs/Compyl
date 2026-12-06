"""Independent ruler for engine-built figures (verifier's own code; imports nothing from the track).

Reads a `forma-figure/1` exchange file (mesh, skeleton, weights) and measures, with landmark
definitions written from the ANSUR II measurement descriptions (Gordon et al. 2014 / Hotzman
et al. 2011), not from the track's `measure.rs`:

  stature            floor (lowest vertex) to vertex of the head (highest vertex)
  crotch_height      upward rays along the mid-sagittal line x = 0: lowest first hit = crotch
  biacromial         straight distance between left and right "shoulder points": in the
                     coronal slab through the shoulder joint, the skin vertex that maximises
                     (lateral + up) — the superolateral corner of the shoulder (ISO 8559-style
                     shoulder point; expected a little lateral of the bony acromion)
  hip_breadth        widest x-extent of the section loop that encloses the body's midline, over
                     sections from crotch height to crotch + 20 cm (arms and hands are separate
                     loops)
  foot_length        per side, skin below 4.5 % of stature, extent along its own principal axis
  acromion_radiale   shoulder point -> radiale (lateral-most skin point in the ring normal to
                     the upper arm at the elbow joint)
  radiale_stylion    radiale -> stylion (the wrist ring point farthest toward the thumb)
  chest_circ         convex perimeter of the trunk loop at the level of the most anterior chest
                     point (bust/nipple level)
  waist_circ         smallest convex perimeter of the trunk loop between crotch + 10 cm and the
                     chest level − 8 cm (natural waist; ANSUR's is at the omphalion)
  volume_div         divergence theorem on the triangulated quads
  volume_vox         voxel counting: parity fill of z-columns on a 2.5 mm grid
  closed             every edge shared by exactly two faces, one component

Usage: python -I measure_indep.py <fig.json> [--json]
"""
import json
import sys

import numpy as np


def tris_of(quads):
    q = np.asarray(quads, dtype=np.int64)
    return np.concatenate([q[:, [0, 1, 2]], q[:, [0, 2, 3]]])


def closed_check(quads):
    q = np.asarray(quads, dtype=np.int64)
    e = np.stack([q, np.roll(q, -1, axis=1)], axis=2).reshape(-1, 2)
    e.sort(axis=1)
    _, counts = np.unique(e, axis=0, return_counts=True)
    bad = int((counts != 2).sum())
    # components via union-find over quads
    parent = np.arange(q.max() + 1)

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for f in q:
        r0 = find(f[0])
        for v in f[1:]:
            r = find(v)
            if r != r0:
                parent[r] = r0
    roots = {find(v) for v in np.unique(q)}
    return bad, len(roots)


def volume_div(V, T):
    a, b, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    return float(np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6.0)


def volume_vox(V, T, h=0.0025):
    lo = V.min(0) - h
    hi = V.max(0) + h
    nx = int(np.ceil((hi[0] - lo[0]) / h))
    ny = int(np.ceil((hi[1] - lo[1]) / h))
    hits = [[] for _ in range(nx * ny)]
    P = V[T]
    for t in P:
        x0, y0 = t[:, 0].min(), t[:, 1].min()
        x1, y1 = t[:, 0].max(), t[:, 1].max()
        i0 = int(np.ceil((x0 - lo[0]) / h - 0.5)); i1 = int(np.floor((x1 - lo[0]) / h - 0.5))
        j0 = int(np.ceil((y0 - lo[1]) / h - 0.5)); j1 = int(np.floor((y1 - lo[1]) / h - 0.5))
        if i1 < i0 or j1 < j0:
            continue
        a, b, c = t
        den = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(den) < 1e-18:
            continue
        for i in range(i0, i1 + 1):
            px = lo[0] + (i + 0.5) * h
            for j in range(j0, j1 + 1):
                py = lo[1] + (j + 0.5) * h
                l1 = ((b[1] - c[1]) * (px - c[0]) + (c[0] - b[0]) * (py - c[1])) / den
                l2 = ((c[1] - a[1]) * (px - c[0]) + (a[0] - c[0]) * (py - c[1])) / den
                l3 = 1 - l1 - l2
                if l1 < 0 or l2 < 0 or l3 < 0:
                    continue
                hits[i * ny + j].append(l1 * a[2] + l2 * b[2] + l3 * c[2])
    n_in = 0
    odd = 0
    for zs in hits:
        if not zs:
            continue
        zs = np.sort(np.asarray(zs))
        if len(zs) % 2:
            odd += 1
            zs = zs[:-1]
        # voxel centres between entry/exit pairs
        for k in range(0, len(zs), 2):
            k0 = np.ceil((zs[k] - lo[2]) / h - 0.5)
            k1 = np.floor((zs[k + 1] - lo[2]) / h - 0.5)
            if k1 >= k0:
                n_in += int(k1 - k0 + 1)
    return n_in * h ** 3, odd


class Slicer:
    def __init__(self, V, T):
        self.V, self.T = V, T
        z = V[T][:, :, 2]
        self.zmin, self.zmax = z.min(1), z.max(1)

    def loops(self, z):
        """Section at height z: list of loops, each an (n,2) array of points (ordered by edges)."""
        idx = np.nonzero((self.zmin < z) & (self.zmax > z))[0]
        seg_edges = []
        pts = {}
        for t in self.T[idx]:
            ends = []
            for k in range(3):
                i, j = t[k], t[(k + 1) % 3]
                a, b = self.V[i], self.V[j]
                if (a[2] - z) * (b[2] - z) < 0:
                    key = (min(i, j), max(i, j))
                    if key not in pts:
                        s = (z - a[2]) / (b[2] - a[2])
                        pts[key] = a[:2] + (b[:2] - a[:2]) * s
                    ends.append(key)
            if len(ends) == 2:
                seg_edges.append(ends)
        adj = {}
        for a, b in seg_edges:
            adj.setdefault(a, []).append(b)
            adj.setdefault(b, []).append(a)
        seen = set()
        loops = []
        for start in adj:
            if start in seen:
                continue
            comp = []
            stack = [start]
            while stack:
                u = stack.pop()
                if u in seen:
                    continue
                seen.add(u)
                comp.append(pts[u])
                stack.extend(adj[u])
            loops.append(np.array(comp))
        return loops

    @staticmethod
    def hull_perimeter(p):
        if len(p) < 3:
            return 0.0
        p = p[np.lexsort((p[:, 1], p[:, 0]))]

        def cr(o, a, b):
            return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

        def half(pts):
            h = []
            for q in pts:
                while len(h) >= 2 and cr(h[-2], h[-1], q) <= 0:
                    h.pop()
                h.append(q)
            return h

        lower = half(p)
        upper = half(p[::-1])
        hull = np.array(lower[:-1] + upper[:-1])
        return float(np.linalg.norm(np.roll(hull, -1, 0) - hull, axis=1).sum())

    def midline_loop(self, z, ymid=None):
        """The section loop that crosses the mid-sagittal plane (x = 0); the largest such loop
        if several (arms, hands and legs are separate loops at trunk levels)."""
        best = None
        for L in self.loops(z):
            if L[:, 0].min() < 0 < L[:, 0].max():
                if best is None or len(L) > len(best):
                    best = L
        return best


def ray_up_hits(V, T, x, y):
    """z of every triangle hit by the vertical line through (x, y)."""
    P = V[T]
    a, b, c = P[:, 0], P[:, 1], P[:, 2]
    den = (b[:, 1] - c[:, 1]) * (a[:, 0] - c[:, 0]) + (c[:, 0] - b[:, 0]) * (a[:, 1] - c[:, 1])
    ok = np.abs(den) > 1e-18
    l1 = ((b[:, 1] - c[:, 1]) * (x - c[:, 0]) + (c[:, 0] - b[:, 0]) * (y - c[:, 1])) / np.where(ok, den, 1)
    l2 = ((c[:, 1] - a[:, 1]) * (x - c[:, 0]) + (a[:, 0] - c[:, 0]) * (y - c[:, 1])) / np.where(ok, den, 1)
    l3 = 1 - l1 - l2
    m = ok & (l1 >= 0) & (l2 >= 0) & (l3 >= 0)
    return l1[m] * a[m, 2] + l2[m] * b[m, 2] + l3[m] * c[m, 2]


def measure(doc):
    V = np.asarray(doc["vertices"], dtype=float)
    T = tris_of(doc["faces"])
    bones = {b["name"]: b for b in doc["bones"]}
    H = lambda n: np.asarray(bones[n]["head"], dtype=float)
    lo, hi = V[:, 2].min(), V[:, 2].max()
    stature = hi - lo
    out = {"stature": stature}
    bad_edges, comps = closed_check(doc["faces"])
    out["open_edges"] = bad_edges
    out["components"] = comps
    sl = Slicer(V, T)

    # Crotch: upward rays on x = 0 across the body depth.
    ys = np.linspace(V[:, 1].min(), V[:, 1].max(), 121)
    lows = []
    for y in ys:
        z = ray_up_hits(V, T, 0.0, y)
        z = z[(z > lo + 0.3 * stature) & (z < lo + 0.6 * stature)]
        if len(z):
            lows.append(z.min())
    out["crotch_height"] = (min(lows) - lo) if lows else float("nan")

    # Shoulder points.
    sp = []
    sp30 = []
    for s, sign in (("L", 1.0), ("R", -1.0)):
        gh = H(f"upperarm01.{s}")
        m = (np.abs(V[:, 1] - gh[1]) < 0.02) & (V[:, 2] > gh[2]) & (V[:, 2] < gh[2] + 0.10) & (V[:, 0] * sign > 0.5 * abs(gh[0]))
        idx = np.nonzero(m)[0]
        score = V[idx, 0] * sign + V[idx, 2]
        sp.append(V[idx[np.argmax(score)]])
        # Variant: the point whose outward normal is 30° from vertical (more medial).
        score30 = V[idx, 0] * sign * 0.5 + V[idx, 2] * 0.8660254
        sp30.append(V[idx[np.argmax(score30)]])
    out["biacromial"] = float(np.linalg.norm(sp[0] - sp[1]))
    out["biacromial_30"] = float(np.linalg.norm(sp30[0] - sp30[1]))

    # Hip breadth: widest midline loop from crotch to crotch + 20 cm.
    ymid = float(np.median(V[np.abs(V[:, 0]) < 0.01, 1]))
    zc = lo + out["crotch_height"]
    best = 0.0
    for z in np.linspace(zc + 0.005, zc + 0.20, 40):
        L = sl.midline_loop(z, ymid)
        if L is not None:
            best = max(best, L[:, 0].max() - L[:, 0].min())
    out["hip_breadth"] = best

    # Foot length per side.
    fl = []
    for sign in (1.0, -1.0):
        P = V[(V[:, 2] < lo + 0.045 * stature) & (V[:, 0] * sign > 0.02)][:, :2]
        c = P - P.mean(0)
        w, U = np.linalg.eigh(c.T @ c)
        ax = U[:, -1]
        s_ = c @ ax
        fl.append(s_.max() - s_.min())
    out["foot_length"] = float(np.mean(fl))

    # Radiale, stylion, segment lengths.
    ar, ar30, rs, ub, fb = [], [], [], [], []
    for k, (s, sign) in enumerate((("L", 1.0), ("R", -1.0))):
        gh, el, wr = H(f"upperarm01.{s}"), H(f"lowerarm01.{s}"), H(f"wrist.{s}")
        a = (el - gh) / np.linalg.norm(el - gh)
        lat = np.cross(a, np.array([0, 1.0, 0]))
        lat /= np.linalg.norm(lat)
        if lat[0] * sign < 0:
            lat = -lat
        d = V - el
        ring = np.nonzero((np.abs(d @ a) < 0.01) & (np.linalg.norm(d, axis=1) < 0.08))[0]
        radiale = V[ring[np.argmax(d[ring] @ lat)]]
        f = (wr - el) / np.linalg.norm(wr - el)
        thumb = H(f"finger1-1.{s}") - wr
        thumb -= f * (thumb @ f)
        thumb /= np.linalg.norm(thumb)
        d = V - wr
        ring = np.nonzero((np.abs(d @ f) < 0.01) & (np.linalg.norm(d, axis=1) < 0.06))[0]
        stylion = V[ring[np.argmax(d[ring] @ thumb)]]
        ar.append(np.linalg.norm(sp[k] - radiale))
        ar30.append(np.linalg.norm(sp30[k] - radiale))
        rs.append(np.linalg.norm(radiale - stylion))
        ub.append(np.linalg.norm(el - gh))
        fb.append(np.linalg.norm(wr - el))
    out["acromion_radiale"] = float(np.mean(ar))
    out["acromion_radiale_30"] = float(np.mean(ar30))
    out["radiale_stylion"] = float(np.mean(rs))
    out["upperarm_bone"] = float(np.mean(ub))
    out["forearm_bone"] = float(np.mean(fb))
    out["arm_lr_asym"] = float(abs(ar[0] - ar[1]))

    # Chest at the most anterior chest point; natural waist.
    band = (V[:, 2] > lo + 0.66 * stature) & (V[:, 2] < lo + 0.78 * stature) & (np.abs(V[:, 0]) > 0.02) & (np.abs(V[:, 0]) < 0.16)
    idx = np.nonzero(band)[0]
    zb = float(V[idx[np.argmin(V[idx, 1])], 2])
    L = sl.midline_loop(zb, ymid)
    out["chest_circ"] = Slicer.hull_perimeter(L) if L is not None else float("nan")
    out["chest_loop_width"] = float(L[:, 0].max() - L[:, 0].min()) if L is not None else float("nan")
    w = float("inf")
    for z in np.linspace(zc + 0.10, zb - 0.08, 40):
        L = sl.midline_loop(z, ymid)
        if L is not None:
            w = min(w, Slicer.hull_perimeter(L))
    out["waist_circ"] = w
    out["volume_div"] = volume_div(V, T)
    vv, odd = volume_vox(V, T)
    out["volume_vox"] = vv
    out["vox_odd_columns"] = odd
    return out


if __name__ == "__main__":
    doc = json.load(open(sys.argv[1]))
    print(json.dumps(measure(doc), indent=1))
