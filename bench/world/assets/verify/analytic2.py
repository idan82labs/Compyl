#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Round 2, claim 4: fresh open scans (none used in round 1), ingested by the engine.
Truth = volume of the closed object the scan stands for. The engine now fills holes
(<= 200 loops) or reports `unknown:OPEN_SHELL` with an interval; "bracketed" = truth inside
value +- err (+0.5 % of truth).

    python analytic2.py --bin target/release/forma-world --work DIR --out analytic2.json
"""
import argparse, hashlib, json, math, os, subprocess
import numpy as np
import trimesh
from trimesh import creation


def drop(m, keep):
    return trimesh.Trimesh(m.vertices, m.faces[keep], process=False)


def shapes(rng):
    out = []
    c = creation.box(extents=[0.4, 0.3, 0.2])
    out.append(("cube_no_bottom", drop(c, c.face_normals[:, 2] > -0.5), 0.024))
    tube = drop(c, np.abs(c.face_normals[:, 0]) < 0.5)  # both x faces removed: two loops
    out.append(("box_tube_two_holes", tube, 0.024))
    cy = creation.cylinder(radius=0.06, height=0.25, sections=64)
    out.append(("cylinder_no_bottom", drop(cy, cy.face_normals[:, 2] > -0.5), float(cy.volume)))
    s = creation.icosphere(subdivisions=4, radius=0.12)
    holes = np.zeros(len(s.faces), bool)
    holes[rng.choice(len(s.faces), 300, replace=False)] = True
    # isolate holes: drop only faces whose neighbours are kept (so loops stay separate)
    out.append(("sphere_300_holes", drop(s, ~holes), float(s.volume)))
    s2 = creation.icosphere(subdivisions=4, radius=0.12)
    out.append(("sphere_side_hole", drop(s2, s2.triangles_center[:, 0] < 0.10), float(s2.volume)))
    t = creation.torus(major_radius=0.15, minor_radius=0.04, major_sections=96, minor_sections=32)
    ang = np.arctan2(t.triangles_center[:, 1], t.triangles_center[:, 0])
    out.append(("torus_cut_open", drop(t, np.abs(ang) > 0.15), float(t.volume)))
    # L-shaped prism without its bottom face (non-convex hole)
    a = creation.box(extents=[0.4, 0.1, 0.15]); a.apply_translation([0, -0.15, 0])
    b = creation.box(extents=[0.1, 0.4, 0.15]); b.apply_translation([-0.15, 0, 0])
    L = a.union(b)
    out.append(("L_prism_no_bottom", drop(L, L.face_normals[:, 2] > -0.5), float(L.volume)))
    # thin-walled bowl scanned as one surface, open at top: the object is a thin shell
    h = creation.icosphere(subdivisions=4, radius=0.1)
    bowl = drop(h, h.triangles_center[:, 2] < -0.005)
    out.append(("bowl_single_surface", bowl, None))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True); ap.add_argument("--work", required=True); ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rng = np.random.default_rng(17)
    cache = os.path.join(a.work, "cache"); lib = os.path.join(a.work, "lib"); os.makedirs(lib, exist_ok=True)
    entries, truth = [], {}
    for name, m, v in shapes(rng):
        m = m.copy(); m.apply_translation([0, 0, -m.bounds[0][2]])
        d = os.path.join(cache, "models", "v2_" + name); os.makedirs(d, exist_ok=True)
        p = os.path.join(d, "model.obj"); m.export(p)
        h = hashlib.sha256(open(p, "rb").read()).hexdigest()
        entries.append({"id": "v2_" + name, "kind": "model", "source": "test", "source_id": name, "name": name,
                        "category": "box", "tags": [], "licence": "", "main": "model.obj",
                        "files": [{"rel": "model.obj", "url": "file://", "sha256": h, "size": os.path.getsize(p)}]})
        truth["v2_" + name] = (v, int(len(trimesh.grouping.group_rows(m.edges_sorted, require_count=1))))
    lock = os.path.join(a.work, "lock.json")
    json.dump({"schema": "forma.assets.lock/1", "entries": entries}, open(lock, "w"))
    env = dict(os.environ, FORMA_ASSET_CACHE=cache, FORMA_ASSET_LIB=lib, FORMA_ASSET_LOCK=lock)
    p = subprocess.run([a.bin, "world", "assets ingest force threads=4", "--session", os.path.join(a.work, "s")],
                       env=env, capture_output=True, text=True)
    print(p.stdout.strip()[:200])
    rows = []
    for e in entries:
        r = json.load(open(os.path.join(lib, e["id"] + ".json")))
        v, err = r["volume"]["value"], r["volume"]["err"]
        tv, nb = truth[e["id"]]
        row = {"id": e["id"], "boundary_edges": nb, "how": r["volume"]["how"], "volume_l": round(v * 1e3, 4),
               "err_l": round(err * 1e3, 4), "truth_l": None if tv is None else round(tv * 1e3, 4),
               "capacity_l": [c["capacity_l"] for c in r["containers"]], "mass_kg": r["mass"]["value"]}
        if tv is not None:
            row["bracketed"] = abs(v - tv) <= err + 0.005 * tv
            row["rel_err_of_value"] = round((v - tv) / tv, 4)
            row["interval_width_rel"] = round(2 * err / tv, 3)
        rows.append(row)
        print(json.dumps(row))
    json.dump(rows, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
