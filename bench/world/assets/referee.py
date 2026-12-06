#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Room-trial referee: reads a finished ``.blend`` and a brief, reports physical validity.

Tool-agnostic: it does not import the engine and does not trust any engine-written
property. It only uses Blender's evaluated geometry (``bpy`` + ``mathutils``) and the
brief. Conventions both arms are given in the brief: room surfaces are objects named
``floor*``, ``wall*`` or ``ceiling*``; every placed object's name starts with its role word
(``desk``, ``chair_2``, ``mug_1``); collection instances count as their instancer.

Checks (tolerances fixed in ``TOL`` before any result was seen):

* **penetration**: for object pairs whose bounds overlap, Blender BVH trees find
  intersecting triangles; the depth is the largest distance to the other surface over
  vertices, and points spread over the intersecting triangles, that lie inside the other
  object (inside = odd ray-crossing count along +X, +Y
  and +Z, majority of three). Pairs deeper than ``pen`` fail.
* **support**: the object's lowest vertices (within 3 mm of its minimum height) are
  ray-cast downwards; the gap to the first surface below must be ≤ ``float``. Then the
  centre of mass proxy (projected) must lie inside the convex hull of its
  contact vertices (those within ``contact`` of a surface below), else it tips; the centre
  of mass proxy is the area-weighted surface centroid (a uniform shell).
* **door clearance**: no object part below the door's height (``door_h``, 2.0 m unless the
  brief gives one) inside the ``door_depth`` × door width zone in front of each door — every
  part, including those above the walkway height.
* **enclosed**: an object whose sampled points all lie inside another object (a crate shut
  in a cabinet) fails — nothing could have been put there.
* **relations** from the brief (``relations``): ``on`` (lowest points rest on the target's
  geometry), ``inside`` (rests on the target and its centre is over the target's
  footprint), ``against_wall`` (footprint within ``max_gap`` of a wall), ``near`` (footprint
  within ``max`` of the target's), ``facing`` (the object's front — local −Y, the glTF
  +Z front as imported — within ``tol_deg`` of the direction to the nearest target).
* **walkway and reachability**: the floor is rasterised at 5 cm; cells under any object
  part between 0.05 m and 1.8 m are occupied; free space is eroded by half the walkway
  width; cells reachable from the door zones form the walkway. A role marked reachable
  passes when some walkway cell lies within ``reach`` of its footprint.
* **counts** per role and **scale**: each object's height (or largest extent) against the
  size range the brief gives for its role (ranges from cited sources in the brief, not from
  the engine's priors).

    python referee.py --blend room.blend --brief brief.json --out report.json
"""

import argparse
import json
import math
import os
import sys

import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

TOL = {
    "pen": 0.001,       # m, interpenetration allowed (touching contact)
    "float": 0.003,     # m, gap under the lowest points
    "contact": 0.004,   # m, vertex counts as a contact point
    "door_depth": 0.9,  # m, clear zone in front of a door
    "reach": 0.6,       # m, forward arm reach of a standing adult (5th pct, ~0.65 m)
    "walk_max_h": 1.8,  # m, parts above this do not block walking
    "door_h": 2.0,      # m, door clearance height unless the brief gives one
    "cell": 0.05,       # m, floor raster
}


MATS = {}


def objects():
    """World-space meshes per top-level object name: {name: (verts, tris)}; also records
    each top-level object's world matrix in ``MATS`` (for its front direction)."""
    dg = bpy.context.evaluated_depsgraph_get()
    out = {}
    for inst in dg.object_instances:
        ob = inst.object
        if ob.type != "MESH":
            continue
        owner = inst.parent.original.name if inst.is_instance and inst.parent else ob.original.name
        if owner not in MATS:
            src = inst.parent.original if inst.is_instance and inst.parent else ob.original
            MATS[owner] = src.matrix_world.copy()
        me = ob.to_mesh()
        mw = inst.matrix_world.copy()
        vs = [mw @ v.co for v in me.vertices]
        tris = []
        me.calc_loop_triangles()
        for t in me.loop_triangles:
            tris.append(tuple(t.vertices))
        ob.to_mesh_clear()
        v0, t0 = out.get(owner, ([], []))
        base = len(v0)
        v0.extend(vs)
        t0.extend((a + base, b + base, c + base) for a, b, c in tris)
        out[owner] = (v0, t0)
    return out


def is_room(name):
    n = name.lower()
    return n.startswith(("floor", "wall", "ceiling", "room"))


def role_of(name):
    base = name.lower().split(".")[0]
    while base and (base[-1].isdigit() or base[-1] == "_"):
        base = base[:-1]
    return base


def bbox(vs):
    lo = Vector((min(v.x for v in vs), min(v.y for v in vs), min(v.z for v in vs)))
    hi = Vector((max(v.x for v in vs), max(v.y for v in vs), max(v.z for v in vs)))
    return lo, hi


def inside(bvh, p, span):
    votes = 0
    for d in (Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1))):
        n, o = 0, p.copy()
        for _ in range(64):
            hit = bvh.ray_cast(o, d, span)
            if hit[0] is None:
                break
            n += 1
            o = hit[0] + d * 1e-6
        votes += n % 2
    return votes >= 2


def hull2(pts):
    pts = sorted(set((round(p[0], 6), round(p[1], 6)) for p in pts))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def in_hull(p, h, margin=0.0):
    if len(h) < 3:
        return False
    for i in range(len(h)):
        a, b = h[i], h[(i + 1) % len(h)]
        ex, ey = b[0] - a[0], b[1] - a[1]
        l = math.hypot(ex, ey) or 1.0
        if (ex * (p[1] - a[1]) - ey * (p[0] - a[0])) / l < -margin:
            return False
    return True


def referee(brief):
    room = brief["room"]
    objs = objects()
    things = {n: g for n, g in objs.items() if not is_room(n) and g[0]}
    statics = {n: g for n, g in objs.items() if is_room(n) and g[0]}
    trees = {n: BVHTree.FromPolygons(v, t, epsilon=0.0) for n, (v, t) in objs.items() if v and t}
    boxes = {n: bbox(v) for n, (v, _) in objs.items() if v}
    report = {"objects": len(things), "tolerances": TOL, "penetrations": [], "floating": [],
              "tipping": [], "door_blocked": [], "unreachable": [], "count_fail": [],
              "scale_errors": [], "enclosed": [], "relation_fail": []}
    # Penetration.
    names = sorted(objs)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if is_room(a) and is_room(b):
                continue
            (la, ha), (lb, hb) = boxes[a], boxes[b]
            if any(la[k] > hb[k] or lb[k] > ha[k] for k in range(3)):
                continue
            pairs = trees[a].overlap(trees[b])
            if not pairs:
                continue
            depth = 0.0
            # Samples: vertices of each object inside the other's bounds, plus points spread
            # over the triangles that actually intersect (catches edge-through-face cases).
            tri_a = sorted({p[0] for p in pairs})
            tri_b = sorted({p[1] for p in pairs})
            for x, y, tri_x in ((a, b, tri_a), (b, a, tri_b)):
                span = (boxes[y][1] - boxes[y][0]).length * 2 + 1
                ly, hy = boxes[y]
                vs, ts = objs[x]
                step = max(1, len(vs) // 4000)
                pts = [v for v in vs[::step]]
                tstep = max(1, len(tri_x) // 400)
                for ti in tri_x[::tstep]:
                    p0, p1, p2 = (vs[k] for k in ts[ti])
                    for u in range(1, 6):
                        for w in range(1, 6 - u):
                            pts.append(p0 + (p1 - p0) * (u / 6) + (p2 - p0) * (w / 6))
                for v in pts:
                    if any(v[k] < ly[k] or v[k] > hy[k] for k in range(3)):
                        continue
                    if inside(trees[y], v, span):
                        loc = trees[y].find_nearest(v)[0]
                        if loc is not None:
                            depth = max(depth, (loc - v).length)
            if depth > TOL["pen"]:
                report["penetrations"].append({"a": a, "b": b, "depth_mm": round(depth * 1000, 2)})
    # Support.
    others_all = list(trees.items())
    for n, (vs, _) in sorted(things.items()):
        zmin = min(v.z for v in vs)
        low = [v for v in vs if v.z <= zmin + 0.003]
        step = max(1, len(low) // 200)
        best = math.inf
        for v in low[::step]:
            o = v + Vector((0, 0, 1e-4))
            for m, t in others_all:
                if m == n:
                    continue
                hit = t.ray_cast(o, Vector((0, 0, -1)), 5.0)
                if hit[0] is not None:
                    best = min(best, hit[3] - 1e-4)
        if best > TOL["float"]:
            report["floating"].append({"name": n, "gap_mm": None if best == math.inf else round(best * 1000, 2)})
            continue
        contacts = []
        for v in vs[:: max(1, len(vs) // 3000)]:
            o = v + Vector((0, 0, 1e-4))
            for m, t in others_all:
                if m == n:
                    continue
                hit = t.ray_cast(o, Vector((0, 0, -1)), TOL["contact"] + 1e-4)
                if hit[0] is not None:
                    contacts.append((v.x, v.y))
                    break
        # Centre of mass proxy: area-weighted centroid of the surface (robust to uneven
        # vertex density in scans; uniform shell assumption, independent of the engine).
        tris = things[n][1]
        acc, area = Vector(), 0.0
        for t in tris:
            a, b, c3 = vs[t[0]], vs[t[1]], vs[t[2]]
            w = (b - a).cross(c3 - a).length * 0.5
            acc += (a + b + c3) / 3.0 * w
            area += w
        c = acc / area if area > 0 else sum(vs, Vector()) / len(vs)
        if not in_hull((c.x, c.y), hull2(contacts), margin=0.005):
            report["tipping"].append({"name": n, "contacts": len(contacts)})
    # Door zones and walkway raster.
    hw, hd = room["w"] / 2, room["d"] / 2
    zones = []
    for d in room.get("doors", []):
        off, wd, dep = d.get("offset", 0.0), d.get("width", 0.9), TOL["door_depth"]
        zh = d.get("height", TOL["door_h"])
        if d["wall"] == "n":
            zones.append(((off - wd / 2, hd - dep, off + wd / 2, hd), zh))
        elif d["wall"] == "s":
            zones.append(((off - wd / 2, -hd, off + wd / 2, -hd + dep), zh))
        elif d["wall"] == "e":
            zones.append(((hw - dep, off - wd / 2, hw, off + wd / 2), zh))
        else:
            zones.append(((-hw, off - wd / 2, -hw + dep, off + wd / 2), zh))
    cell = TOL["cell"]
    nx, ny = int(room["w"] / cell), int(room["d"] / cell)
    occ = [[None] * ny for _ in range(nx)]
    for n, (vs, tris) in sorted(things.items()):
        for t in tris:
            p = [vs[i] for i in t]
            x0, x1 = min(q.x for q in p), max(q.x for q in p)
            y0, y1 = min(q.y for q in p), max(q.y for q in p)
            for z, zh in zones:
                if x1 > z[0] and x0 < z[2] and y1 > z[1] and y0 < z[3] and min(q.z for q in p) < zh:
                    if n not in [b["name"] for b in report["door_blocked"]]:
                        report["door_blocked"].append({"name": n})
            if max(q.z for q in p) < 0.05 or min(q.z for q in p) > TOL["walk_max_h"]:
                continue
            for i in range(max(0, int((x0 + hw) / cell)), min(nx, int((x1 + hw) / cell) + 1)):
                for j in range(max(0, int((y0 + hd) / cell)), min(ny, int((y1 + hd) / cell) + 1)):
                    occ[i][j] = n
    r_cells = int(math.ceil(brief.get("walkway_min", 0.6) / 2 / cell))
    free = [[occ[i][j] is None for j in range(ny)] for i in range(nx)]
    walk = [[False] * ny for _ in range(nx)]
    for i in range(nx):
        for j in range(ny):
            ok = True
            for di in range(-r_cells, r_cells + 1):
                for dj in range(-r_cells, r_cells + 1):
                    if di * di + dj * dj > r_cells * r_cells:
                        continue
                    a, b = i + di, j + dj
                    if 0 <= a < nx and 0 <= b < ny and not free[a][b]:
                        ok = False
            walk[i][j] = ok
    seen = [[False] * ny for _ in range(nx)]
    stack = []
    for z, _ in zones:
        for i in range(nx):
            for j in range(ny):
                x, y = -hw + (i + 0.5) * cell, -hd + (j + 0.5) * cell
                if z[0] <= x <= z[2] and z[1] <= y <= z[3] and walk[i][j]:
                    seen[i][j] = True
                    stack.append((i, j))
    while stack:
        i, j = stack.pop()
        for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if 0 <= a < nx and 0 <= b < ny and walk[a][b] and not seen[a][b]:
                seen[a][b] = True
                stack.append((a, b))
    reach_cells = int(math.ceil(TOL["reach"] / cell))
    roles = {}
    for n in things:
        roles.setdefault(role_of(n), []).append(n)
    for req in brief.get("required", []):
        got = roles.get(req["role"], [])
        if len(got) < req.get("min", 1):
            report["count_fail"].append({"role": req["role"], "need": req.get("min", 1), "have": len(got)})
        if req.get("reachable"):
            for n in got:
                cells = [(i, j) for i in range(nx) for j in range(ny) if occ[i][j] == n]
                ok = any(seen[a][b] for (i, j) in cells
                         for a in range(max(0, i - reach_cells), min(nx, i + reach_cells + 1))
                         for b in range(max(0, j - reach_cells), min(ny, j + reach_cells + 1)))
                if not ok:
                    report["unreachable"].append({"name": n})
    # Enclosed: every sampled point of the object inside one other object.
    for n, (vs, _) in sorted(things.items()):
        pts = vs[:: max(1, len(vs) // 40)]
        for m, t in trees.items():
            if m == n or is_room(m):
                continue
            (lm, hm) = boxes[m]
            if any(p[k] < lm[k] or p[k] > hm[k] for p in pts for k in range(3)):
                continue
            span = (hm - lm).length * 2 + 1
            if all(inside(t, p, span) for p in pts):
                report["enclosed"].append({"name": n, "in": m})
                # A body wholly inside a closed solid is a volume interpenetration too.
                lo_n, hi_n = boxes[n]
                report["penetrations"].append({"a": n, "b": m, "enclosed": True,
                                               "depth_mm": round(min(hi_n - lo_n) * 500, 2)})
                break
    relations(brief, things, trees, boxes, roles, report)
    sizes = brief.get("sizes", {})
    for n, (vs, _) in sorted(things.items()):
        s = sizes.get(role_of(n))
        if not s:
            continue
        lo, hi = bbox(vs)
        e = hi - lo
        v = e.z if s["dim"] == "height" else max(e)
        if v < s["lo"] / 1.5 or v > s["hi"] * 1.5:
            report["scale_errors"].append({"name": n, "value_m": round(v, 3), "range": [s["lo"], s["hi"]]})
    report["counts"] = {k: len(v) for k, v in sorted(roles.items())}
    report["walkway_cells"] = sum(sum(r) for r in seen)
    report["valid"] = not any(report[k] for k in ("penetrations", "floating", "tipping",
                                                   "door_blocked", "unreachable", "count_fail",
                                                   "scale_errors", "enclosed", "relation_fail"))
    return report


def footprint(vs):
    return hull2([(v.x, v.y) for v in vs[:: max(1, len(vs) // 3000)]])


def poly_dist(a, b):
    """Distance between two convex polygons (0 when they overlap)."""
    if any(in_hull(p, b) for p in a) or any(in_hull(p, a) for p in b):
        return 0.0

    def seg(p, q, r):
        dx, dy = r[0] - q[0], r[1] - q[1]
        l2 = dx * dx + dy * dy or 1e-12
        t = max(0.0, min(1.0, ((p[0] - q[0]) * dx + (p[1] - q[1]) * dy) / l2))
        return math.hypot(p[0] - q[0] - t * dx, p[1] - q[1] - t * dy)
    best = math.inf
    for P, Q in ((a, b), (b, a)):
        for p in P:
            for i in range(len(Q)):
                best = min(best, seg(p, Q[i], Q[(i + 1) % len(Q)]))
    return best


def relations(brief, things, trees, boxes, roles, report):
    """Checks the brief's relations on every object of the role; each failure is listed."""
    room = brief["room"]
    hw, hd = room["w"] / 2, room["d"] / 2
    for rel in brief.get("relations", []):
        kind, role = rel["type"], rel["role"]
        targets = roles.get(rel.get("target"), [])
        for n in roles.get(role, []):
            vs = things[n][0]
            fp = footprint(vs)
            ok, why = True, ""
            if kind in ("on", "inside"):
                zmin = min(v.z for v in vs)
                low = [v for v in vs if v.z <= zmin + 0.003][::5] or vs[:1]
                hit_t = None
                for v in low:
                    o = v + Vector((0, 0, 1e-4))
                    best = (math.inf, None)
                    for m, t in trees.items():
                        if m == n:
                            continue
                        h = t.ray_cast(o, Vector((0, 0, -1)), 5.0)
                        if h[0] is not None and h[3] < best[0]:
                            best = (h[3], m)
                    if best[1] in targets and best[0] <= 0.004:
                        hit_t = best[1]
                        break
                ok = hit_t is not None
                why = f"not resting on any {rel.get('target')}"
                if ok and kind == "inside":
                    c = sum(vs, Vector()) / len(vs)
                    ok = in_hull((c.x, c.y), footprint(things[hit_t][0]))
                    why = f"not over the footprint of {hit_t}"
            elif kind == "against_wall":
                gaps = [min(p[0] + hw, hw - p[0], p[1] + hd, hd - p[1]) for p in fp]
                g = min(gaps) if gaps else math.inf
                ok = g <= rel.get("max_gap", 0.05)
                why = f"{g:.3f} m from the nearest wall"
            elif kind == "near":
                d = min((poly_dist(fp, footprint(things[t][0])) for t in targets), default=math.inf)
                ok = d <= rel.get("max", 0.6)
                why = f"{d:.2f} m from the nearest {rel.get('target')}"
            elif kind == "facing":
                m = MATS.get(n)
                if m is None or not targets:
                    ok, why = False, "no orientation or no target"
                else:
                    f = m.to_3x3() @ Vector((0, -1, 0))
                    c = sum(vs, Vector()) / len(vs)
                    best = math.inf
                    for t in targets:
                        tc = sum(things[t][0], Vector()) / len(things[t][0])
                        dx, dy = tc.x - c.x, tc.y - c.y
                        ang = abs(math.degrees(math.atan2(f.x * dy - f.y * dx, f.x * dx + f.y * dy)))
                        best = min(best, ang)
                    ok = best <= rel.get("tol_deg", 45)
                    why = f"front {best:.0f} deg from the nearest {rel.get('target')}"
            if not ok:
                report["relation_fail"].append({"name": n, "relation": kind,
                                                "target": rel.get("target"), "why": why})


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--blend", required=True)
    ap.add_argument("--brief", required=True)
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a.blend), load_ui=False)
    brief = json.load(open(a.brief))
    rep = referee(brief)
    rep["blend"] = os.path.basename(a.blend)
    text = json.dumps(rep, indent=1)
    if a.out:
        with open(a.out, "w") as f:
            f.write(text)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
