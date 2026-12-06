"""Independent geometry for the verifier (numpy + scipy only; nothing from the engine).
Boxes are oriented boxes: world point = position + R(q) @ (scale * local).
Distances: bounded-variable least squares (scipy lsq_linear 'bvls'), an active-set QP on the
box parameters -- a different algorithm from the engine's SAT/GJK and from its tests' triangle pairs.
Intersection with margin: linear programming feasibility (scipy linprog / HiGHS)."""
import math, re
import numpy as np
from scipy.optimize import lsq_linear, linprog
from scipy.spatial import ConvexHull

def qmat(q):
    x, y, z, w = q
    n = math.sqrt(x*x + y*y + z*z + w*w); x, y, z, w = x/n, y/n, z/n, w/n
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def qz(deg):
    a = math.radians(deg) / 2
    return (0.0, 0.0, math.sin(a), math.cos(a))

def qaxis(axis, deg):
    a = np.asarray(axis, float); a = a / np.linalg.norm(a); s = math.sin(math.radians(deg) / 2)
    return (a[0]*s, a[1]*s, a[2]*s, math.cos(math.radians(deg) / 2))

class OBB:
    def __init__(self, node):
        lo = np.array(node["box_min"], float); hi = np.array(node["box_max"], float)
        s = node.get("scale", 1.0)
        self.R = qmat(node.get("rotation_xyzw", (0, 0, 0, 1)))
        self.c = np.array(node.get("position", (0, 0, 0)), float) + self.R @ (s * (lo + hi) / 2)
        self.h = np.abs(s * (hi - lo) / 2)
        self.path = node["path"]; self.node = node
    def corners(self):
        out = []
        for k in range(8):
            u = np.array([(1 if k & 1 else -1), (1 if k & 2 else -1), (1 if k & 4 else -1)]) * self.h
            out.append(self.c + self.R @ u)
        return np.array(out)
    def aabb(self):
        e = np.abs(self.R) @ self.h
        return self.c - e, self.c + e
    def volume(self):
        return float(8 * np.prod(self.h))
    def halfspaces(self, grow=0.0):
        """A p <= b for the box grown (or shrunk, grow<0) by `grow`."""
        A = np.vstack([self.R.T, -self.R.T]); hh = self.h + grow
        b = np.concatenate([self.R.T @ self.c + hh, -(self.R.T @ self.c) + hh])
        return A, b

def dist(a, b):
    """Exact minimum distance between two oriented boxes (0 when they meet), witness points."""
    A = np.hstack([a.R, -b.R]); rhs = b.c - a.c
    lb = np.concatenate([-a.h, -b.h]); ub = np.concatenate([a.h, b.h])
    # bvls needs lb < ub strictly: widen degenerate (zero-size) axes by a hair.
    ub = np.where(ub - lb < 1e-15, lb + 1e-15, ub)
    r = lsq_linear(A, rhs, bounds=(lb, ub), method="bvls", tol=1e-14, max_iter=2000)
    x = r.x
    pa = a.c + a.R @ x[:3]; pb = b.c + b.R @ x[3:]
    return float(np.linalg.norm(pa - pb)), pa, pb

def meets(hs_list, grow_each=0.0):
    """Whether the intersection of the convex sets given as (A, b) is non-empty (LP)."""
    A = np.vstack([h[0] for h in hs_list]); b = np.concatenate([h[1] for h in hs_list])
    r = linprog(np.zeros(3), A_ub=A, b_ub=b, bounds=[(None, None)] * 3, method="highs")
    return r.status == 0

def hull_halfspaces(points, grow=0.0):
    h = ConvexHull(points)
    A = h.equations[:, :3]; b = -h.equations[:, 3] + grow
    return A, b

def poly_area_clip(P, Q):
    """Area of the intersection of two convex polygons (CCW lists of 2-d points), Sutherland-Hodgman."""
    def inside(p, a, b):
        return (b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0]) >= -1e-15
    def inter(p, q, a, b):
        x1, y1 = p; x2, y2 = q; x3, y3 = a; x4, y4 = b
        d = (x1-x2)*(y3-y4) - (y1-y2)*(x3-x4)
        if abs(d) < 1e-18: return q
        t = ((x1-x3)*(y3-y4) - (y1-y3)*(x3-x4)) / d
        return (x1 + t*(x2-x1), y1 + t*(y2-y1))
    out = list(P)
    for i in range(len(Q)):
        a, b = Q[i], Q[(i+1) % len(Q)]
        inp = out; out = []
        if not inp: break
        for j in range(len(inp)):
            p, q = inp[j-1], inp[j]
            if inside(q, a, b):
                if not inside(p, a, b): out.append(inter(p, q, a, b))
                out.append(q)
            elif inside(p, a, b): out.append(inter(p, q, a, b))
    if len(out) < 3: return 0.0
    s = 0.0
    for i in range(len(out)):
        s += out[i][0]*out[(i+1) % len(out)][1] - out[(i+1) % len(out)][0]*out[i][1]
    return abs(s) / 2

def footprint(o):
    """CCW xy polygon of a box whose local z is world z (yaw-only rotation)."""
    cs = o.corners()[:4, :2]  # k=0..3: z = -h
    ctr = cs.mean(axis=0)
    ang = np.arctan2(cs[:, 1]-ctr[1], cs[:, 0]-ctr[0])
    return [tuple(cs[i]) for i in np.argsort(ang)]

# ---------------------------------------------------------------- reply parsing
NUM = r"(-?\d+(?:\.\d+)?(?:e-?\d+)?)"
def parse_len(s):
    """'1.227 m' / '0.4 mm' -> (metres, print tolerance)."""
    m = re.match(NUM + r"\s*(mm|m)\b", s.strip())
    if not m: raise ValueError(s)
    v = float(m.group(1))
    if m.group(2) == "mm":
        return v / 1000, (0.5e-6 if abs(v) < 1 else 0.5e-4) + 1e-9
    return v, 0.5e-3 + 1e-9
