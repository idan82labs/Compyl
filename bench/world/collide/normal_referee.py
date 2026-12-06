"""Extended-precision referee for the closed-form normal misses (RESULTS.md, D4 closed forms).

    python3 bench/world/collide/normal_referee.py      (needs mpmath only)

For each pose in cases/normal_misses.jsonl (written by `collide closed N SEED` with
COLLIDE_DUMP=1), the exact closest points are found at 40 significant digits by enumerating the
features of the convex pair — every vertex against the other solid (exact point–box distance by
clamping), and every edge pair (segment–segment, golden-section search on one parameter with the
exact point–segment distance on the other, to 1e-35) — and the normal is their normalised
difference. Prints the error of our f64 normal and of the harness's f64 closed form.
"""
import json
import os

import mpmath as mp

mp.mp.dps = 40
here = os.path.dirname(os.path.abspath(__file__))


def M(m):
    return [[mp.mpf(m[3 * i + j]) for j in range(3)] for i in range(3)]


def mv(R, v):
    return [sum(R[i][j] * v[j] for j in range(3)) for i in range(3)]


def mtv(R, v):
    return [sum(R[j][i] * v[j] for j in range(3)) for i in range(3)]


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def add(a, b):
    return [a[i] + b[i] for i in range(3)]


def norm(a):
    return mp.sqrt(sum(x * x for x in a))


def box_closest(p, c, R, h):
    q = mtv(R, sub(p, c))
    cl = [min(max(q[k], -h[k]), h[k]) for k in range(3)]
    return add(mv(R, cl), c)


def seg_closest(p, a, b):
    d = sub(b, a)
    t = sum((p[i] - a[i]) * d[i] for i in range(3)) / sum(x * x for x in d)
    t = min(max(t, mp.mpf(0)), mp.mpf(1))
    return [a[i] + t * d[i] for i in range(3)]


def golden(f, lo, hi):
    g = (mp.sqrt(5) - 1) / 2
    a, b = mp.mpf(lo), mp.mpf(hi)
    c, d = b - g * (b - a), a + g * (b - a)
    fc, fd = f(c), f(d)
    while b - a > mp.mpf("1e-35"):
        if fc < fd:
            b, d, fd = d, c, fc
            c = b - g * (b - a)
            fc = f(c)
        else:
            a, c, fc = c, d, fd
            d = a + g * (b - a)
            fd = f(d)
    return (a + b) / 2


def corners(c, R, h):
    out = []
    for i in range(8):
        l = [h[0] if i & 1 else -h[0], h[1] if i & 2 else -h[1], h[2] if i & 4 else -h[2]]
        out.append(add(mv(R, l), c))
    return out


def edges(cs):
    return [(cs[i], cs[i | (1 << k)]) for i in range(8) for k in range(3) if not i & (1 << k)]


def seg_seg(a, b, c, d):
    """Closest points of two segments (exact up to the golden-section tolerance)."""
    f = lambda t: norm(sub(seg_closest([a[i] + t * (b[i] - a[i]) for i in range(3)], c, d),
                           [a[i] + t * (b[i] - a[i]) for i in range(3)]))
    t = golden(f, 0, 1)
    p = [a[i] + t * (b[i] - a[i]) for i in range(3)]
    return p, seg_closest(p, c, d)


for line in open(os.path.join(here, "cases", "normal_misses.jsonl")):
    case = json.loads(line)
    p2, R2, h2 = [mp.mpf(x) for x in case["p2"]], M(case["m2"]), [mp.mpf(x) for x in case["h2"]]
    R1, p1 = M(case["m1"]), [mp.mpf(x) for x in case["p1"]]
    cands = []
    if case["pair"] == "capsule-box":
        ax = [R1[i][2] for i in range(3)]
        l = mp.mpf(case["l1"][0])
        a = [p1[i] - l * ax[i] for i in range(3)]
        b = [p1[i] + l * ax[i] for i in range(3)]
        # segment endpoints against the box, segment against the box edges
        for e in (a, b):
            cands.append((e, box_closest(e, p2, R2, h2)))
        for (c, d) in edges(corners(p2, R2, h2)):
            cands.append(seg_seg(a, b, c, d))
    else:
        h1 = [mp.mpf(x) for x in case["h1"]]
        c1, c2 = corners(p1, R1, h1), corners(p2, R2, h2)
        for v in c1:
            cands.append((v, box_closest(v, p2, R2, h2)))
        for v in c2:
            cands.append((box_closest(v, p1, R1, h1), v))
        for (a, b) in edges(c1):
            for (c, d) in edges(c2):
                cands.append(seg_seg(a, b, c, d))
    x, y = min(cands, key=lambda q: norm(sub(q[1], q[0])))
    dvec = sub(y, x)
    dist = norm(dvec)
    n = [v / dist for v in dvec]
    e_ours = max(abs(n[i] - case["ours"][i]) for i in range(3))
    e_cf = max(abs(n[i] - case["closed_f64"][i]) for i in range(3))
    print(f"{case['pair']}: core distance {mp.nstr(dist, 6)} m; |ours - exact| {mp.nstr(e_ours, 3)}, "
          f"|f64 closed form - exact| {mp.nstr(e_cf, 3)}")
