#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Round 2: a third measurement for a disputed penetration between two placed items A, B.

(1) vertical: A's vertices over B's top within B's outline, depth below B's top surface
    (first hit of a ray cast up from below B) — the builder's measurement, redone;
(2) generalized winding number (Jacobson 2013; solid angles summed over all triangles) of
    sample points of each item w.r.t. the other: robust inside test for open meshes; depth =
    distance to the other surface of points with w > 0.5;
(3) the round-1 closest-face sign test, for comparison.
    FORMA_ASSET_CACHE=... python pen_third.py SCENE.json A B"""
import json, os, sys
import numpy as np
import trimesh
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import verify_scenes as vs  # noqa


def winding(points, m, chunk=2000):
    tri = m.triangles
    out = np.zeros(len(points))
    for s in range(0, len(points), chunk):
        p = points[s:s + chunk][:, None, :]
        a, b, c = tri[None, :, 0] - p, tri[None, :, 1] - p, tri[None, :, 2] - p
        la, lb, lc = (np.linalg.norm(x, axis=2) for x in (a, b, c))
        det = np.einsum("ijk,ijk->ij", a, np.cross(b, c))
        den = la * lb * lc + np.einsum("ijk,ijk->ij", a, b) * lc + np.einsum("ijk,ijk->ij", b, c) * la + np.einsum("ijk,ijk->ij", c, a) * lb
        out[s:s + chunk] = (2 * np.arctan2(det, den)).sum(1) / (4 * np.pi)
    return out


def main():
    sc = json.load(open(sys.argv[1])); A, B = sys.argv[2], sys.argv[3]
    it = {i["name"]: i for i in sc["items"]}
    ma, _, _ = vs.posed(it[A]); mb, _, _ = vs.posed(it[B])
    lo = np.maximum(ma.bounds[0], mb.bounds[0]) - 0.01; hi = np.minimum(ma.bounds[1], mb.bounds[1]) + 0.01
    res = {"A": A, "B": B, "A_asset": it[A]["asset"], "B_asset": it[B]["asset"],
           "A_watertight": bool(ma.is_watertight), "B_watertight": bool(mb.is_watertight)}
    # (1) vertical: rays up from far below through B, first hit = B's underside; rays down from above give the top
    va = ma.vertices[np.all((ma.vertices[:, :2] >= lo[:2]) & (ma.vertices[:, :2] <= hi[:2]), 1)]
    org = np.c_[va[:, :2], np.full(len(va), mb.bounds[1][2] + 0.5)]
    loc, ri, _ = mb.ray.intersects_location(org, np.tile([0, 0, -1.0], (len(org), 1)), multiple_hits=False)
    top = np.full(len(va), -np.inf); top[ri] = loc[:, 2]
    below = top - va[:, 2]
    res["vertical_max_below_top_mm"] = round(1000 * float(below[np.isfinite(below)].max()), 3) if np.isfinite(below).any() else None
    res["A_lowest_minus_B_top_mm"] = round(1000 * float(va[:, 2].min() - top[np.isfinite(top)].max()), 3) if np.isfinite(top).any() else None
    # (2) winding number both ways
    for x, y, nm in ((ma, mb, "A_in_B"), (mb, ma, "B_in_A")):
        pts = np.vstack([x.vertices, x.sample(6000)])
        pts = pts[np.all((pts >= lo) & (pts <= hi), 1)]
        if len(pts) > 6000:
            pts = pts[np.linspace(0, len(pts) - 1, 6000).astype(int)]
        w = winding(pts, y) if len(pts) else np.zeros(0)
        inside = pts[w > 0.5]
        d = trimesh.proximity.closest_point(y, inside)[1] if len(inside) else np.zeros(0)
        res[nm + "_points"] = int(len(pts)); res[nm + "_inside"] = int(len(inside))
        res[nm + "_max_depth_mm"] = round(1000 * float(d.max()), 3) if len(d) else 0.0
        res[nm + "_p99_depth_mm"] = round(1000 * float(np.percentile(d, 99)), 3) if len(d) else 0.0
    # (3) round-1 sign test
    res["round1_sign_test_mm"] = round(1000 * vs.pair_depth(ma, mb)[0], 3)
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
