"""Scene geometry for the verifier: every object is split into connected components; each component
is treated as a closed convex polytope described by its face planes (exact for the benchmark scenes,
which are built from boxes and cylinders). A non-convex component is replaced by its convex hull and
flagged `hull_approx` (reported in metrics.json, never silently).

All queries are vectorised numpy:
  signed_gap(points)   inside -> -penetration depth (exact); outside -> max plane distance, a lower
                       bound of the true distance that is exact in face regions (used only for
                       "within 5 mm" contact tests).
  ray_down(points, u)  distance along -u to the first surface below (Cyrus-Beck clipping).
"""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import ConvexHull


class Component:
    def __init__(self, verts_local, obj_name, hull_approx=False):
        hull = ConvexHull(verts_local)
        eq = hull.equations  # n.x + d <= 0 inside, n outward unit
        # merge coplanar facets
        keep = []
        for e in eq:
            if not any(np.allclose(e, k, atol=1e-7) for k in keep):
                keep.append(e)
        self.planes = np.array(keep)
        self.verts = verts_local[hull.vertices]
        self.obj = obj_name
        self.hull_approx = hull_approx
        vol = hull.volume
        self.volume = vol
        # volume centroid of the convex polytope
        c0 = verts_local.mean(axis=0)
        tot, acc = 0.0, np.zeros(3)
        for s in hull.simplices:
            a, b, c = verts_local[s]
            v = abs(np.dot(a - c0, np.cross(b - c0, c - c0))) / 6.0
            tot += v
            acc += v * (a + b + c + c0) / 4.0
        self.centroid = acc / tot if tot > 0 else c0
        self.lo = self.verts.min(axis=0)
        self.hi = self.verts.max(axis=0)


def split_components(verts, faces, obj_name, tol=1e-6):
    """faces: list of index lists. Returns convex Components (local coordinates)."""
    n = len(verts)
    rows, cols = [], []
    for f in faces:
        for i in range(len(f)):
            rows.append(f[i])
            cols.append(f[(i + 1) % len(f)])
    A = coo_matrix((np.ones(len(rows)), (rows, cols)), shape=(n, n))
    k, lab = connected_components(A, directed=False)
    comps = []
    for c in range(k):
        idx = np.where(lab == c)[0]
        if len(idx) < 4:
            continue
        V = verts[idx]
        comp = Component(V, obj_name)
        # convexity check: every vertex must lie on or inside every hull plane (it always does);
        # and every vertex must lie ON the hull boundary (otherwise the component has dents).
        d = V @ comp.planes[:, :3].T + comp.planes[:, 3]
        on_boundary = (np.abs(d) < 1e-5).any(axis=1)
        if not on_boundary.all():
            comp.hull_approx = True
        comps.append(comp)
    return comps


class SceneGeom:
    """Holds components with a per-frame world matrix per object."""

    def __init__(self):
        self.objects = {}  # name -> dict(components, matrices (T,4,4), static bool)

    def add(self, name, verts, faces, mats):
        comps = split_components(np.asarray(verts, float), faces, name)
        mats = np.asarray(mats, float)
        static = bool(np.allclose(mats, mats[0], atol=1e-7))
        self.objects[name] = {"components": comps, "mats": mats, "static": static}

    def names(self, static=None):
        return [n for n, o in self.objects.items() if static is None or o["static"] == static]

    def hull_approx(self):
        return sorted({n for n, o in self.objects.items() if any(c.hull_approx for c in o["components"])})

    def _local(self, name, t, P):
        M = self.objects[name]["mats"][t]
        Mi = np.linalg.inv(M)
        return P @ Mi[:3, :3].T + Mi[:3, 3], M

    def signed_gap(self, P, t, names=None, return_obj=False, margin=0.05):
        """Per point: min over components of signed gap (inside -> -depth; outside -> the largest face-plane
        distance, a lower bound on the Euclidean gap). Assumes rigid, unscaled objects.

        Points farther than `margin` outside a component's AABB skip it (np.inf) -- a speed filter: contact
        and penetration tests only need gaps near zero. Pass margin=np.inf where a distance is reported."""
        P = np.asarray(P, float)
        best = np.full(len(P), np.inf)
        who = np.full(len(P), -1)
        names = list(self.objects) if names is None else names
        for oi, name in enumerate(names):
            L, _ = self._local(name, t, P)
            for c in self.objects[name]["components"]:
                m = ((L > c.lo - margin) & (L < c.hi + margin)).all(axis=1)
                if not m.any():
                    continue
                d = (L[m] @ c.planes[:, :3].T + c.planes[:, 3]).max(axis=1)
                sel = np.where(m)[0]
                better = d < best[sel]
                best[sel[better]] = d[better]
                who[sel[better]] = oi
        if return_obj:
            return best, who, names
        return best

    def ray_down(self, P, t, up, names=None, max_dist=50.0):
        """Distance from each point along -up to the first surface (np.inf if none); points inside an
        object return 0 (callers use signed_gap for depth). Also returns the object index hit."""
        P = np.asarray(P, float)
        names = list(self.objects) if names is None else names
        best = np.full(len(P), np.inf)
        who = np.full(len(P), -1)
        for oi, name in enumerate(names):
            L, M = self._local(name, t, P)
            dl = np.linalg.inv(M)[:3, :3] @ (-np.asarray(up, float))
            for c in self.objects[name]["components"]:
                n = c.planes[:, :3]
                dd = c.planes[:, 3]
                num = -(L @ n.T + dd)          # n.(x + s dir) + d <= 0  <=>  s * (n.dir) <= num
                den = n @ dl
                with np.errstate(divide="ignore", invalid="ignore"):
                    s = num / den
                enter = np.where(den < -1e-12, s, -np.inf).max(axis=1)
                exit_ = np.where(den > 1e-12, s, np.inf).min(axis=1)
                par_out = ((np.abs(den) <= 1e-12) & (num < 0)).any(axis=1)
                ok = (enter <= exit_) & (exit_ >= 0) & ~par_out
                dist = np.where(ok, np.maximum(enter, 0.0), np.inf)
                dist = np.where(dist <= max_dist, dist, np.inf)
                better = dist < best
                best[better] = dist[better]
                who[better] = oi
        return best, who, names

    def centroid_world(self, name, t):
        o = self.objects[name]
        tot = sum(c.volume for c in o["components"])
        loc = sum(c.volume * c.centroid for c in o["components"]) / tot
        M = o["mats"][t]
        return M[:3, :3] @ loc + M[:3, 3]

    def verts_world(self, name, t):
        o = self.objects[name]
        V = np.concatenate([c.verts for c in o["components"]])
        M = o["mats"][t]
        return V @ M[:3, :3].T + M[:3, 3]
