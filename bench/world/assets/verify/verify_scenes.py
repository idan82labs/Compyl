#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Claim 8: independent geometric check of placed scenes (not the engine's code).

Meshes are loaded from the cache with trimesh (vlib; same asset frame as the engine,
checked to <= 1 mm on all 615) and posed with the scene's [x y z qx qy qz qw].

* item-item penetration: FCL triangle-triangle collision (BVH); for colliding pairs the depth
  is the largest distance to the other surface of points (vertices + 4000 area samples in
  the overlap box) that lie behind it (closest-face normal), both ways;
* room: depth below the floor and beyond each wall plane (door openings excepted);
* support: rays straight down from the item's points within 4 mm of its lowest point; a
  point is a contact when the first surface below (any other item or the floor) is <= 4 mm
  away; supported = >= 1 contact and our own COM (exact or voxel fill) inside the convex
  hull of the contacts (5 mm margin); gap = smallest distance below;
* doors: any part below 2.0 m inside the 0.9 m x door-width zone in front of a door;
* relations from the statement text: against (back gap error, front within 30 deg of the
  inward normal), facing (front within 30 deg of the direction to the target), near
  (footprint gap <= max, default 0.5 m), on / inside (contacts land on the named item),
  row (centres collinear within 2 cm, footprint spacing within 5 mm), centred (5 cm).

    FORMA_ASSET_CACHE=... python verify_scenes.py --scenes DIR --out scenes.json
"""
import argparse, glob, json, math, os, re, sys
import numpy as np
import trimesh
import fcl
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation as R
from shapely.geometry import Point, Polygon, MultiPoint
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlib  # noqa

L = vlib.lock()
CACHE = os.environ["FORMA_ASSET_CACHE"]
_mesh, _com = {}, {}


def asset(aid):
    if aid not in _mesh:
        m, _ = vlib.normalise(vlib.load_source(CACHE, L[aid]))
        m.merge_vertices()
        _mesh[aid] = m
        _com[aid] = vlib.com_and_volume(m)[0]
    return _mesh[aid], _com[aid]


def posed(it):
    m, com = asset(it["asset"])
    p = it["pose"]
    rot = R.from_quat(p[3:7])
    T = np.eye(4); T[:3, :3] = rot.as_matrix(); T[:3, 3] = p[:3]
    w = m.copy(); w.apply_transform(T)
    return w, rot.apply(com) + p[:3], rot


def fcl_obj(m):
    b = fcl.BVHModel(); b.beginModel(len(m.vertices), len(m.faces))
    b.addSubModel(np.asarray(m.vertices, float), np.asarray(m.faces, np.int32)); b.endModel()
    return fcl.CollisionObject(b, fcl.Transform())


def behind_depth(pts, other):
    if len(pts) == 0:
        return 0.0
    q, d, tri = trimesh.proximity.closest_point(other, pts)
    n = other.face_normals[tri]
    s = np.einsum("ij,ij->i", pts - q, n)
    inside = s < -1e-6
    return float(d[inside].max()) if inside.any() else 0.0


def pair_depth(a, b):
    lo = np.maximum(a.bounds[0], b.bounds[0]) - 0.002
    hi = np.minimum(a.bounds[1], b.bounds[1]) + 0.002
    if np.any(lo > hi):
        return 0.0, False
    req = fcl.CollisionRequest(num_max_contacts=1, enable_contact=False)
    res = fcl.CollisionResult()
    hit = fcl.collide(fcl_obj(a), fcl_obj(b), req, res) > 0
    if not hit:
        return 0.0, False
    dep = 0.0
    for x, y in ((a, b), (b, a)):
        pts = x.vertices[np.all((x.vertices >= lo) & (x.vertices <= hi), 1)]
        smp = x.sample(4000)
        smp = smp[np.all((smp >= lo) & (smp <= hi), 1)]
        dep = max(dep, behind_depth(np.vstack([pts, smp]) if len(pts) else smp, y))
    return dep, True


def footprint(m):
    try:
        return MultiPoint(m.vertices[:, :2]).convex_hull
    except Exception:  # noqa
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenes", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--limit", type=int, default=0)
    a = ap.parse_args()
    files = sorted(glob.glob(os.path.join(a.scenes, "scene_*", "asset_scene.json")))
    if a.limit:
        files = files[: a.limit]
    rows = []
    for f in files:
        sc = json.load(open(f))
        room = sc["room"]; items = sc["items"]
        W = {it["name"]: posed(it) for it in items}
        names = list(W)
        hw, hd = room["w"] / 2, room["d"] / 2
        walls = {"wall_n": (np.array([0, 1.0]), hd), "wall_s": (np.array([0, -1.0]), hd),
                 "wall_e": (np.array([1.0, 0]), hw), "wall_w": (np.array([-1.0, 0]), hw)}
        doors = room.get("doors", [])
        # pairwise
        pen = {n: (0.0, None) for n in names}
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                d, hit = pair_depth(W[names[i]][0], W[names[j]][0])
                for x, y in ((names[i], names[j]), (names[j], names[i])):
                    if d > pen[x][0]:
                        pen[x] = (d, y)
        statics = {n: W[n][0] for n in names}
        for it in items:
            n = it["name"]; m, com, rot = W[n]
            v = m.vertices
            r = {"scene": os.path.basename(os.path.dirname(f)), "name": n, "asset": it["asset"], "how": it["how"],
                 "pen_item_mm": round(1000 * pen[n][0], 2), "pen_with": pen[n][1]}
            # room
            floor = float(max(0.0, -v[:, 2].min()))
            wall = 0.0
            for wn, (nrm, off) in walls.items():
                u = v[:, :2] @ nrm - off
                mask = (u > 0) & (v[:, 2] > 0) & (v[:, 2] < room["h"])
                for dd in doors:
                    if "wall_" + dd["wall"] == wn:
                        along = v[:, 0] if dd["wall"] in "ns" else v[:, 1]
                        mask &= ~((np.abs(along - dd["offset"]) < dd["width"] / 2) & (v[:, 2] < dd["height"]))
                if mask.any():
                    wall = max(wall, float(u[mask].max()))
            r["pen_floor_mm"] = round(1000 * floor, 2); r["pen_wall_mm"] = round(1000 * wall, 2)
            # support: rays down
            zlow = v[:, 2].min()
            cand = v[v[:, 2] <= zlow + 0.004]
            if len(cand) > 400:
                cand = cand[np.linspace(0, len(cand) - 1, 400).astype(int)]
            gaps = np.full(len(cand), cand[:, 2].copy())  # floor at z = 0
            owner = np.array(["floor"] * len(cand), dtype=object)
            for o in names:
                if o == n:
                    continue
                om = statics[o]
                if om.bounds[0][2] > zlow + 0.004 or np.any(om.bounds[1][:2] < cand[:, :2].min(0)) or np.any(om.bounds[0][:2] > cand[:, :2].max(0)):
                    continue
                loc, ri, _ = om.ray.intersects_location(cand + [0, 0, 0.0005], np.tile([0, 0, -1.0], (len(cand), 1)), multiple_hits=False)
                for p, k in zip(loc, ri):
                    g = cand[k][2] - p[2]
                    if -0.002 <= g < gaps[k]:
                        gaps[k] = g; owner[k] = o
            con = cand[gaps <= 0.004]
            r["support_gap_mm"] = round(1000 * float(gaps.min()), 2) if len(gaps) else None
            owners = sorted(set(owner[gaps <= 0.004]))
            r["rests_on"] = owners
            ok = False
            if len(con) >= 3:
                try:
                    hull = Polygon(con[ConvexHull(con[:, :2]).vertices][:, :2])
                    ok = hull.buffer(0.005).contains(Point(com[0], com[1]))
                except Exception:  # noqa  (collinear contacts)
                    ok = False
            r["supported"] = bool(ok)
            r["tilt_deg"] = round(math.degrees(math.acos(np.clip(rot.apply([0, 0, 1])[2], -1, 1))), 2)
            # doors
            blocked = False
            for dd in doors:
                nrm, off = walls["wall_" + dd["wall"]]
                u = v[:, :2] @ nrm - off  # <= 0 inside
                along = v[:, 0] if dd["wall"] in "ns" else v[:, 1]
                if np.any((u > -0.9) & (u <= 0) & (np.abs(along - dd["offset"]) < dd["width"] / 2) & (v[:, 2] < 2.0)):
                    blocked = True
            r["in_door_zone"] = blocked
            # relations
            how = it["how"]; rel = {}
            front = rot.apply([0, -1.0, 0])[:2]
            mA = re.search(r"against (wall_[nesw])(?: gap=([\d.]+)(cm|mm|m))?", how)
            if mA:
                nrm, off = walls[mA.group(1)]
                g = float(mA.group(2)) * {"cm": 0.01, "mm": 0.001, "m": 1}[mA.group(3)] if mA.group(2) else 0.0
                back = off - float((v[:, :2] @ nrm).max())
                rel["against_gap_err_mm"] = round(1000 * abs(back - g), 1)
                rel["against_front_deg"] = round(math.degrees(math.acos(np.clip(np.dot(front, -nrm) / np.linalg.norm(front), -1, 1))), 1)
            mF = re.search(r"facing (\w+)", how)
            if mF and mF.group(1) in W:
                tc = W[mF.group(1)][0].bounds.mean(0)
                d = tc[:2] - m.bounds.mean(0)[:2]
                rel["facing_deg"] = round(math.degrees(math.acos(np.clip(np.dot(front, d) / (np.linalg.norm(front) * np.linalg.norm(d) + 1e-12), -1, 1))), 1)
            mN = re.search(r"near (\w+)(?: max=([\d.]+)m)?", how)
            if mN and mN.group(1) in W:
                fa, fb = footprint(m), footprint(W[mN.group(1)][0])
                rel["near_gap_m"] = round(fa.distance(fb), 3)
                rel["near_max_m"] = float(mN.group(2)) if mN.group(2) else 0.5
            mO = re.search(r"\b(on|inside) (\w+)(?:\.(\w+))?", how)
            if mO and mO.group(2) != "floor":
                rel["on_target"] = mO.group(2); rel["on_ok"] = mO.group(2) in owners
            if "centred" in how:
                c = m.bounds.mean(0)
                rel["centred_err_m"] = round(float(np.hypot(c[0], c[1])), 3)
            r["rel"] = rel
            rows.append(r)
        # rows: collinearity and spacing
        for it in items:
            mR = re.search(r"as (\w+) .*row=(\d+) spacing=([\d.]+)m", it["how"])
            if mR and it["name"].endswith("_1"):
                base, k, sp = mR.group(1), int(mR.group(2)), float(mR.group(3))
                ms = [W[f"{base}_{i}"][0] for i in range(1, k + 1) if f"{base}_{i}" in W]
                cs = np.array([x.bounds.mean(0)[:2] for x in ms])
                if len(cs) >= 2:
                    dirv = cs[-1] - cs[0]; dirv /= np.linalg.norm(dirv) + 1e-12
                    off = np.abs((cs - cs[0]) @ np.array([-dirv[1], dirv[0]]))
                    gaps = [footprint(ms[i]).distance(footprint(ms[i + 1])) for i in range(len(ms) - 1)]
                    for row in rows:
                        if row["scene"] == os.path.basename(os.path.dirname(f)) and row["name"] == it["name"]:
                            row["rel"]["row_offaxis_m"] = round(float(off.max()), 3)
                            row["rel"]["row_spacing_err_mm"] = round(1000 * max(abs(g - sp) for g in gaps), 1)
        print(f, len(items), flush=True)
    json.dump(rows, open(a.out, "w"), indent=0)


if __name__ == "__main__":
    main()
