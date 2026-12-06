"""Extended-precision closed-form signed distances (40 significant digits, mpmath), written for
the verification and independent of both engines.

    python -I exact.py POSES.txt OUT.txt

For each pose record (see records.py) prints `sd nx ny nz` (normal from shape 1 towards shape 2;
"nan" components where the normal is not unique) or `skip` for pair types without a closed form.

The f64 inputs are taken as exact: shape k occupies p + M·X where X is the canonical shape and M
the given (nearly orthonormal) matrix; radii are measured in world units; a plane's normal is
M's z column. Pair types: plane–{sphere, capsule, box, cylinder, ellipsoid},
sphere–{sphere, capsule, box, cylinder, ellipsoid}, capsule–{capsule, box}, box–box.
"""
import sys
from itertools import product

import mpmath as mp

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from records import parse  # noqa: E402

mp.mp.dps = 40
M = mp.mpf


def vec(a):
    return mp.matrix([M(x) for x in a])


def mat(a):
    return mp.matrix([[M(a[3 * i + j]) for j in range(3)] for i in range(3)])


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def norm(a):
    return mp.sqrt(dot(a, a))


def col(m, k):
    return mp.matrix([m[0, k], m[1, k], m[2, k]])


def unit(a):
    n = norm(a)
    if n == 0:
        return None  # direction not defined (coincident points)
    return a / n


def seg_point(a, b, p):
    d = b - a
    dd = dot(d, d)
    if dd == 0:
        return a
    t = min(max(dot(p - a, d) / dd, 0), 1)
    return a + d * t


def seg_seg(a, b, c, d):
    """Closest points of two segments: interior stationary point and endpoint candidates."""
    best = None

    def consider(p, q):
        nonlocal best
        dd = norm(p - q)
        if best is None or dd < best[0]:
            best = (dd, p, q)
    u = b - a
    v = d - c
    w = a - c
    aa, bb, cc, dd_, ee = dot(u, u), dot(u, v), dot(v, v), dot(u, w), dot(v, w)
    den = aa * cc - bb * bb
    if den > 0:
        s = (bb * ee - cc * dd_) / den
        t = (aa * ee - bb * dd_) / den
        if 0 <= s <= 1 and 0 <= t <= 1:
            consider(a + u * s, c + v * t)
    consider(a, seg_point(c, d, a))
    consider(b, seg_point(c, d, b))
    consider(seg_point(a, b, c), c)
    consider(seg_point(a, b, d), d)
    return best


def box_local(p, bp, bm):
    # local coordinates through the inverse of bm (exact linear solve at 40 digits)
    return mp.lu_solve(bm, p - bp)


def point_box(p, bp, bm, h):
    """Signed distance and outward normal (world) of a point to a box p + M[-h, h]."""
    q = box_local(p, bp, bm)
    out = mp.matrix([0, 0, 0])
    inside = True
    for k in range(3):
        if q[k] > h[k]:
            out[k] = q[k] - h[k]; inside = False
        elif q[k] < -h[k]:
            out[k] = q[k] + h[k]; inside = False
    if not inside:
        w = bm * out
        return norm(w), unit(w)
    best = None
    for k in range(3):
        for s in (-1, 1):
            # distance to the face plane along that face's world normal
            nrm = unit(face_normal(bm, k, s))
            face_pt = bp + col(bm, k) * (s * h[k])
            dd = dot(face_pt - p, nrm)
            if best is None or dd < best[0]:
                best = (dd, nrm)
    return -best[0], best[1]


def face_normal(bm, k, s):
    # outward normal of face k (sign s) of the parallelepiped: cross of the other two columns
    i, j = (k + 1) % 3, (k + 2) % 3
    n = mp.matrix([col(bm, i)[1] * col(bm, j)[2] - col(bm, i)[2] * col(bm, j)[1],
                   col(bm, i)[2] * col(bm, j)[0] - col(bm, i)[0] * col(bm, j)[2],
                   col(bm, i)[0] * col(bm, j)[1] - col(bm, i)[1] * col(bm, j)[0]])
    if dot(n, col(bm, k)) < 0:
        n = -n
    return n * s


def corners(bp, bm, h):
    return [bp + bm * mp.matrix([sx * h[0], sy * h[1], sz * h[2]])
            for sx, sy, sz in product((-1, 1), repeat=3)]


def edges(bp, bm, h):
    cs = corners(bp, bm, h)
    out = []
    for i in range(8):
        for k in range(3):
            j = i ^ (1 << (2 - k))
            if i < j:
                out.append((cs[i], cs[j]))
    return out


def cross(a, b):
    return mp.matrix([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def sat_depth(axes, supA, supB):
    """Minimum overlap over candidate axes (penetration depth of polytopes) and its axis."""
    best = None
    for ax in axes:
        n = norm(ax)
        if n < M(10) ** -30:
            continue
        u = ax / n
        # overlap along u: A's max·u − B's min·u, and the other way
        for s in (1, -1):
            w = u * s
            ov = supA(w) + supB(-w)  # h_A(w) + h_B(-w): overlap when > 0 along w
            if best is None or ov < best[0]:
                best = (ov, w)
    return best


def sup_box(bp, bm, h):
    def f(w):
        return dot(w, bp) + sum(abs(dot(w, col(bm, k))) * h[k] for k in range(3))
    return f


def sup_seg(a, b):
    return lambda w: max(dot(w, a), dot(w, b))


def box_box(p1, m1, h1, p2, m2, h2):
    # intersecting iff no separating axis among the 15
    axes = [col(m1, k) for k in range(3)] + [col(m2, k) for k in range(3)] + \
           [cross(col(m1, i), col(m2, j)) for i in range(3) for j in range(3)]
    best = sat_depth(axes, sup_box(p1, m1, h1), sup_box(p2, m2, h2))
    if best[0] >= 0:
        # penetrating (or touching): depth = min overlap; normal = from 1 to 2 = the axis w
        # along which A's max meets B's min, i.e. w itself
        return -best[0], best[1]
    # separated: vertex–box and edge–edge
    cand = []
    for c in corners(p1, m1, h1):
        d, n = point_box(c, p2, m2, h2)
        cand.append((d, -n))
    for c in corners(p2, m2, h2):
        d, n = point_box(c, p1, m1, h1)
        cand.append((d, n))
    for e1 in edges(p1, m1, h1):
        for e2 in edges(p2, m2, h2):
            d, x, y = seg_seg(e1[0], e1[1], e2[0], e2[1])
            cand.append((d, unit(y - x) if d > 0 else None))
    return min(cand, key=lambda t: t[0])


def seg_box(a, b, bp, bm, h):
    """Signed distance segment–box and normal from segment to box."""
    axes = [col(bm, k) for k in range(3)] + [cross(b - a, col(bm, k)) for k in range(3)]
    best = sat_depth(axes, sup_seg(a, b), sup_box(bp, bm, h))
    if best[0] >= 0:
        return -best[0], best[1]
    cand = []
    for c in (a, b):
        d, n = point_box(c, bp, bm, h)
        cand.append((d, -n))
    for e in edges(bp, bm, h):
        d, x, y = seg_seg(a, b, e[0], e[1])
        cand.append((d, unit(y - x) if d > 0 else None))
    return min(cand, key=lambda t: t[0])


def point_cyl(p, cp, cm, r, hl):
    """Signed distance and outward normal of a point to a solid cylinder."""
    q = box_local(p, cp, cm)
    rho = mp.sqrt(q[0] ** 2 + q[1] ** 2)
    z = q[2]
    if rho <= r and abs(z) <= hl:
        dside, dcap = r - rho, hl - abs(z)
        if dside < dcap:
            return -dside, unit(cm * mp.matrix([q[0], q[1], 0])) if rho > 0 else None
        return -dcap, unit(col(cm, 2) * (1 if z >= 0 else -1))
    cr = min(rho, r)
    cz = min(max(z, -hl), hl)
    cl = mp.matrix([q[0] / rho * cr, q[1] / rho * cr, cz]) if rho > 0 else mp.matrix([0, 0, cz])
    w = cm * (q - cl)
    return norm(w), unit(w)


def point_ellipsoid(p, ep, em, r):
    """Signed distance of a point to an ellipsoid (Eberly's robust bisection, both sides)."""
    y = box_local(p, ep, em)
    e = [M(x) for x in r]
    yy = [abs(y[k]) for k in range(3)]
    inside = sum((yy[k] / e[k]) ** 2 for k in range(3)) <= 1
    if inside and any(yy[k] == 0 for k in range(3)):
        return None  # degenerate interior case (closest point off the root branch): no closed form here
    # closest point x_k = e_k² y_k / (t + e_k²) with F(t) = Σ (e_k y_k / (t + e_k²))² − 1 = 0
    emax = max(e)
    def F(t):
        return sum((e[k] * yy[k] / (t + e[k] ** 2)) ** 2 for k in range(3)) - 1
    emin2 = min(x ** 2 for x in e)
    if inside:
        # root in (−emin², 0]: F decreasing there
        lo, hi = -emin2, M(0)
        # bring lo inside the domain where F > 0
        if any(yy[k] == 0 for k in range(3)):
            # degenerate axis: shrink towards the singular end only as far as F stays finite
            lo = -emin2 * (1 - M(10) ** -30)
    else:
        lo = M(0)
        hi = emax * norm(y)
    for _ in range(400):
        mid = (lo + hi) / 2
        f = F(mid)
        if f > 0:
            lo = mid
        else:
            hi = mid
    t = (lo + hi) / 2
    x = mp.matrix([e[k] ** 2 * y[k] / (t + e[k] ** 2) for k in range(3)])
    w = em * (y - x)
    d = norm(w)
    if inside:
        # inside with a degenerate axis the bisection may miss the true root (the closest point
        # is then on the axis plane); fall back to the generic minimum over axis candidates
        return -d, (unit(-w) if d > 0 else None)
    return d, unit(w)


def plane_sd(pp, pm, g):
    n = unit(col(pm, 2))
    t = g["t"]
    p = vec(g["pos"]); m = mat(g["mat"]); s = [M(x) for x in g["size"]]
    if t == 2:
        return dot(n, p - pp) - s[0], n
    if t == 3:
        ax = col(m, 2)
        return min(dot(n, p + ax * s[1] - pp), dot(n, p - ax * s[1] - pp)) - s[0], n
    if t == 6:
        return min(dot(n, c - pp) for c in corners(p, m, s)), n
    if t == 5:
        ax = col(m, 2)
        na = dot(n, ax)
        # lowest point: −hl·|n·a| along the axis, −r·|n − (n·a)a|/|a| radially
        # support of the canonical cylinder in direction Mᵀn (support of M·X in −n)
        d = m.T * n
        rad = mp.sqrt(d[0] ** 2 + d[1] ** 2)
        return dot(n, p - pp) - s[1] * abs(d[2]) - s[0] * rad, n
    if t == 4:
        d = m.T * n
        return dot(n, p - pp) - mp.sqrt(sum((s[k] * d[k]) ** 2 for k in range(3))), n
    return None


def sd(a, b):
    ta, tb = a["t"], b["t"]
    if ta > tb:
        r = sd(b, a)
        if r is None:
            return None
        return r[0], (None if r[1] is None else -r[1])
    pa, ma, sa = vec(a["pos"]), mat(a["mat"]), [M(x) for x in a["size"]]
    pb, mb, sb = vec(b["pos"]), mat(b["mat"]), [M(x) for x in b["size"]]
    if ta == 0:
        return plane_sd(pa, ma, b)
    if ta == 2:
        if tb == 2:
            d = pb - pa
            return norm(d) - sa[0] - sb[0], unit(d)
        if tb == 3:
            ax = col(mb, 2)
            q = seg_point(pb - ax * sb[1], pb + ax * sb[1], pa)
            d = q - pa
            return norm(d) - sa[0] - sb[0], unit(d)
        if tb == 6:
            d, n = point_box(pa, pb, mb, sb)
            return d - sa[0], -n
        if tb == 5:
            d, n = point_cyl(pa, pb, mb, sb[0], sb[1])
            return d - sa[0], (None if n is None else -n)
        if tb == 4:
            r = point_ellipsoid(pa, pb, mb, sb)
            if r is None:
                return None
            d, n = r
            return d - sa[0], (None if n is None else -n)
        return None
    if ta == 3 and tb == 3:
        a1, a2 = col(ma, 2), col(mb, 2)
        d, x, y = seg_seg(pa - a1 * sa[1], pa + a1 * sa[1], pb - a2 * sb[1], pb + a2 * sb[1])
        return d - sa[0] - sb[0], (unit(y - x) if d > 0 else None)
    if ta == 3 and tb == 6:
        a1 = col(ma, 2)
        d, n = seg_box(pa - a1 * sa[1], pa + a1 * sa[1], pb, mb, sb)
        return d - sa[0], n
    if ta == 6 and tb == 6:
        return box_box(pa, ma, sa, pb, mb, sb)
    return None


def main():
    out = []
    for line in open(sys.argv[1]):
        if not line.strip():
            continue
        a, b, _ = parse(line)
        r = sd(a, b)
        if r is None:
            out.append("skip")
            continue
        d, n = r
        ns = " ".join("nan" if n is None else mp.nstr(n[k], 25) for k in range(3))
        out.append(f"{mp.nstr(d, 30)} {ns}")
    open(sys.argv[2], "w").write("\n".join(out) + "\n")


if __name__ == "__main__":
    main()
