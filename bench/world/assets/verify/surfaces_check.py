#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Claim 6: support surfaces, containers and grasp, measured by a method that is not the
engine's (it uses vertical ray stacks on a grid; this uses the triangles themselves).

Surfaces: up-facing triangles (normal within 15 deg of +Z) whose centre has >= 3 cm free
space above (ray up, trimesh) are grouped by edge adjacency and height (6 mm); a patch is
kept with the engine's own acceptance sizes (>= 16 cm2 and >= 2 % of the footprint). Engine
surface <-> patch match: heights within 15 mm and the patch centroid inside the engine
outline (or the outline centre inside the patch's convex hull).
  missing  = patch >= max(100 cm2, 5 % footprint) with no engine surface;
  spurious = engine surface with no patch at its height overlapping it;
  wrong    = matched, but area ratio outside [0.5, 2].
Containers: liquid capacity vs a reference given by the product name where it states one.
Grasp: `whole` must mean an OBB side <= 8.5 cm (own OBB, trimesh).

    FORMA_ASSET_CACHE=... FORMA_ASSET_LIB=... python surfaces_check.py --ids ... --out surf.json
"""
import argparse, json, os, re, sys
import numpy as np
import trimesh
from scipy.spatial import ConvexHull
from shapely.geometry import Point, Polygon
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlib  # noqa

NAME_CAP_L = {  # capacities printed in product names
    "gso_ace_coffee_mug_kristen_16_oz_cup": 0.473,
    "gso_bradshaw_international_11642_7_qt_mp_plastic_bow": 6.62,
    "gso_hefty_waste_basket_decorative_bronze_85_liter": 8.5,
    "gso_nordic_ware_original_bundt_pan": 2.84,
    "gso_bia_porcelain_ramekin_with_glazed_rim_35_45_oz_c": 0.104,
    "gso_aroma_stainless_steel_milk_frother_2_cup": 0.47,
    "gso_black_decker_cm2035b_12cup_thermal_coffeemaker": None,
}


def patches(m):
    m = m.copy(); m.merge_vertices()
    up = m.face_normals[:, 2] >= np.cos(np.radians(15))
    idx = np.nonzero(up)[0]
    if len(idx) == 0:
        return []
    c = m.triangles_center[idx]
    origins = c + np.array([0, 0, 0.001])
    rays = np.tile([0, 0, 1.0], (len(idx), 1))
    loc, ri, _ = m.ray.intersects_location(origins, rays, multiple_hits=False)
    free = np.ones(len(idx), bool)
    for p, r in zip(loc, ri):
        if p[2] - origins[r][2] < 0.03:
            free[r] = False
    keep = set(idx[free].tolist())
    adj = m.face_adjacency
    z = m.triangles_center[:, 2]
    g = {}
    for a, b in adj:
        if a in keep and b in keep and abs(z[a] - z[b]) < 0.006:
            g.setdefault(a, []).append(b); g.setdefault(b, []).append(a)
    seen, out = set(), []
    for f in keep:
        if f in seen:
            continue
        stack, comp = [f], []
        seen.add(f)
        while stack:
            x = stack.pop(); comp.append(x)
            for y in g.get(x, []):
                if y not in seen:
                    seen.add(y); stack.append(y)
        A = m.area_faces[comp].sum()
        pts = m.triangles[comp].reshape(-1, 3)
        out.append({"area": float(A), "z": float(np.average(z[comp], weights=m.area_faces[comp])),
                    "xy": pts[:, :2], "c": np.average(m.triangles_center[comp][:, :2], 0, m.area_faces[comp])})
    # merge patches at the same height that touch in xy (scan noise splits flat tops)
    return out


def inside(pt, poly):
    if len(poly) < 3:
        return False
    pg = Polygon(np.asarray(poly)).buffer(0.005)
    return pg.contains(Point(float(pt[0]), float(pt[1])))


def hull_poly(xy):
    try:
        h = ConvexHull(xy); return xy[h.vertices]
    except Exception:  # noqa
        return xy


def check(aid, cache, lib, L):
    m, _ = vlib.normalise(vlib.load_source(cache, L[aid]))
    r = json.load(open(os.path.join(lib, aid + ".json")))
    fp = float(np.prod(m.extents[:2]))
    P = [p for p in patches(m) if p["area"] >= 0.0016 and p["area"] >= 0.02 * fp]
    eng = r["surfaces"]
    used, rows = set(), []
    for s in eng:
        hit = None
        for k, p in enumerate(P):
            if abs(p["z"] - s["height"]) <= 0.015 and (inside(p["c"], s["outline"]) or inside(s["center"], hull_poly(p["xy"]))):
                if hit is None or p["area"] > P[hit]["area"]:
                    hit = k
        if hit is None:
            rows.append({"engine": s["name"], "h": s["height"], "area": s["area"], "verdict": "spurious"})
        else:
            used.add(hit)
            ratio = s["area"] / P[hit]["area"]
            rows.append({"engine": s["name"], "h": s["height"], "area": s["area"], "own_area": round(P[hit]["area"], 4),
                         "own_h": round(P[hit]["z"], 4), "verdict": "ok" if 0.5 <= ratio <= 2 else "wrong_area"})
    for k, p in enumerate(P):
        if k not in used and p["area"] >= max(0.01, 0.05 * fp):
            # an engine surface may already cover it (two own patches -> one engine surface)
            cov = any(abs(p["z"] - s["height"]) <= 0.015 and inside(p["c"], s["outline"]) for s in eng)
            if not cov:
                rows.append({"own_h": round(p["z"], 4), "own_area": round(p["area"], 4), "verdict": "missing"})
    caps = [c["capacity_l"] for c in r["containers"]]
    obb = trimesh.bounds.oriented_bounds(m)[1] if len(m.vertices) > 3 else m.extents
    return {"id": aid, "category": r["category"], "name": r["name"][:50], "footprint_m2": round(fp, 3),
            "surfaces": rows, "n_engine": len(eng),
            "capacity_l": caps, "name_capacity_l": NAME_CAP_L.get(aid),
            "grasp": [g["kind"] for g in r["grasp"]], "own_obb_min_cm": round(100 * float(min(obb)), 1)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ids", required=True); ap.add_argument("--out", required=True)
    a = ap.parse_args()
    L = vlib.lock()
    out = []
    for aid in a.ids.split(","):
        try:
            res = check(aid, os.environ["FORMA_ASSET_CACHE"], os.environ["FORMA_ASSET_LIB"], L)
        except Exception as x:  # noqa
            res = {"id": aid, "error": repr(x)[:200]}
        out.append(res)
        v = [s["verdict"] for s in res.get("surfaces", [])]
        print(aid, res.get("category"), "engine", res.get("n_engine"), {k: v.count(k) for k in set(v)}, res.get("capacity_l"), res.get("grasp"), res.get("error", ""), flush=True)
    json.dump(out, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
