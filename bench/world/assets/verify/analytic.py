#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Claims 4 and 6 (volume bounds, liquid capacity): meshes with known volume and capacity,
built here (trimesh + manifold booleans), written as Z-up OBJ into a private cache with
their own lock, ingested by the engine CLI, and compared.

Reference volume = the solid the mesh stands for (for an open scan: the closed object).
A bound "brackets" when |value - ref| <= err (+0.5 % of ref for facet rounding).

    python analytic.py --bin target/release/forma-world --work DIR --out analytic.json
"""
import argparse, hashlib, json, math, os, subprocess
import numpy as np
import trimesh
from trimesh import creation


def cup(ri, depth, wall, base):
    outer = creation.cylinder(radius=ri + wall, height=depth + base, sections=96)
    outer.apply_translation([0, 0, (depth + base) / 2])
    inner = creation.cylinder(radius=ri, height=depth + 0.01, sections=96)
    inner.apply_translation([0, 0, base + (depth + 0.01) / 2])
    return outer.difference(inner)


def bowl(R, t):
    o = creation.icosphere(subdivisions=5, radius=R)
    i = creation.icosphere(subdivisions=5, radius=R - t)
    half = creation.box(extents=[3 * R, 3 * R, 1.5 * R]); half.apply_translation([0, 0, -0.75 * R])
    b = o.difference(i).intersection(half)
    b.apply_translation([0, 0, R])
    return b


def tray(L, W, H, t):
    o = creation.box(extents=[L, W, H]); o.apply_translation([0, 0, H / 2])
    i = creation.box(extents=[L - 2 * t, W - 2 * t, H]); i.apply_translation([0, 0, t + H / 2])
    return o.difference(i)


def shapes():
    out = []
    b = creation.box(extents=[0.3, 0.2, 0.1])
    out.append(("box_closed", b, {"volume": 0.006, "capacity": 0.0, "kind": "closed"}))
    s = creation.icosphere(subdivisions=4, radius=0.1)
    out.append(("sphere_closed", s, {"volume": float(s.volume), "capacity": 0.0, "kind": "closed"}))
    tor = creation.torus(major_radius=0.1, minor_radius=0.03, major_sections=96, minor_sections=48)
    out.append(("torus_closed", tor, {"volume": float(tor.volume), "capacity": 0.0, "kind": "closed, genus 1"}))
    a = creation.box(extents=[0.2, 0.2, 0.2]); c = creation.box(extents=[0.2, 0.2, 0.2]); c.apply_translation([0.1, 0, 0])
    ov = trimesh.util.concatenate([a, c])
    out.append(("two_boxes_overlap", ov, {"volume": 0.012, "capacity": 0.0, "kind": "self-intersecting (union 12 L, signed sum 16 L)"}))
    cu = cup(0.04, 0.09, 0.005, 0.005)
    out.append(("cup_thick", cu, {"volume": float(cu.volume), "capacity": math.pi * 0.04 ** 2 * 0.09, "kind": "closed solid with cavity open at top"}))
    bw = bowl(0.1, 0.005)
    out.append(("bowl_hemi", bw, {"volume": float(bw.volume), "capacity": 2 / 3 * math.pi * 0.095 ** 3, "kind": "closed solid hemispherical bowl"}))
    tr = tray(0.4, 0.3, 0.06, 0.01)
    out.append(("tray_thick", tr, {"volume": float(tr.volume), "capacity": 0.38 * 0.28 * 0.05, "kind": "closed solid tray"}))
    # open scans: a sphere missing its bottom cap, an uncapped cylinder (both should read as the closed object)
    s2 = creation.icosphere(subdivisions=4, radius=0.1)
    keep = s2.triangles_center[:, 2] > -0.085
    sp = trimesh.Trimesh(s2.vertices, s2.faces[keep], process=False)
    out.append(("sphere_open_hole", sp, {"volume": float(s2.volume), "capacity": None, "kind": "open scan (bottom cap missing)"}))
    cy = creation.cylinder(radius=0.05, height=0.2, sections=96)
    side = np.abs(cy.face_normals[:, 2]) < 0.5
    cyo = trimesh.Trimesh(cy.vertices, cy.faces[side], process=False)
    out.append(("cylinder_open_ends", cyo, {"volume": float(cy.volume), "capacity": None, "kind": "open scan (no caps)"}))
    # sealed hollow box (nested shells, inner reversed): not a container
    o = creation.box(extents=[0.3, 0.3, 0.3]); i = creation.box(extents=[0.28, 0.28, 0.28]); i.invert()
    hol = trimesh.util.concatenate([o, i])
    out.append(("box_hollow_sealed", hol, {"volume": 0.3 ** 3 - 0.28 ** 3, "capacity": 0.0, "kind": "closed, sealed void"}))
    # an open bucket shell of zero thickness (scan of a bucket): capacity analytic
    cyl = creation.cylinder(radius=0.12, height=0.25, sections=96); cyl.apply_translation([0, 0, 0.125])
    keep = cyl.face_normals[:, 2] < 0.5  # drop the top cap
    bk = trimesh.Trimesh(cyl.vertices, cyl.faces[keep], process=False)
    out.append(("bucket_open_shell", bk, {"volume": None, "capacity": math.pi * 0.12 ** 2 * 0.25, "kind": "open shell, zero thickness"}))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True); ap.add_argument("--work", required=True); ap.add_argument("--out", required=True)
    a = ap.parse_args()
    cache = os.path.join(a.work, "cache"); lib = os.path.join(a.work, "lib")
    os.makedirs(lib, exist_ok=True)
    entries, refs = [], {}
    for name, m, ref in shapes():
        m = m.copy()
        lo = m.bounds[0]; m.apply_translation([0, 0, -lo[2]])
        d = os.path.join(cache, "models", "t_" + name); os.makedirs(d, exist_ok=True)
        p = os.path.join(d, "model.obj"); m.export(p)
        h = hashlib.sha256(open(p, "rb").read()).hexdigest()
        entries.append({"id": "t_" + name, "kind": "model", "source": "test", "source_id": name, "name": name,
                        "category": "box", "tags": [], "licence": "", "main": "model.obj",
                        "files": [{"rel": "model.obj", "url": "file://", "sha256": h, "size": os.path.getsize(p)}]})
        refs["t_" + name] = ref
    lock = os.path.join(a.work, "lock.json")
    json.dump({"schema": "forma.assets.lock/1", "entries": entries}, open(lock, "w"))
    env = dict(os.environ, FORMA_ASSET_CACHE=cache, FORMA_ASSET_LIB=lib, FORMA_ASSET_LOCK=lock)
    p = subprocess.run([a.bin, "world", "assets ingest force threads=4", "--session", os.path.join(a.work, "s")],
                       env=env, capture_output=True, text=True)
    print(p.stdout.strip())
    rows = []
    for e in entries:
        r = json.load(open(os.path.join(lib, e["id"] + ".json")))
        ref = refs[e["id"]]
        v, err = r["volume"]["value"], r["volume"]["err"]
        cap = max([c["capacity_l"] for c in r["containers"]] or [0.0]) / 1000
        cerr = max([c.get("err_l", 0) for c in r["containers"]] or [0.0]) / 1000
        row = {"id": e["id"], "kind": ref["kind"], "how": r["volume"]["how"], "watertight": r["mesh"]["watertight"],
               "volume_l": round(v * 1000, 4), "err_l": round(err * 1000, 4),
               "ref_volume_l": None if ref["volume"] is None else round(ref["volume"] * 1000, 4),
               "capacity_l": round(cap * 1000, 4), "cap_err_l": round(cerr * 1000, 4),
               "ref_capacity_l": None if ref["capacity"] is None else round(ref["capacity"] * 1000, 4),
               "mass_kg": r["mass"]["value"], "findings": [f["code"] for f in r["findings"]]}
        if ref["volume"] is not None:
            row["vol_rel_err"] = round((v - ref["volume"]) / ref["volume"], 4)
            row["vol_bracketed"] = abs(v - ref["volume"]) <= err + 0.005 * ref["volume"]
        if ref["capacity"] is not None:
            row["cap_rel_err"] = None if ref["capacity"] == 0 else round((cap - ref["capacity"]) / ref["capacity"], 4)
            row["cap_bracketed"] = (cap == 0) if ref["capacity"] == 0 else abs(cap - ref["capacity"]) <= cerr + 0.005 * ref["capacity"]
        rows.append(row)
        print(json.dumps(row))
    json.dump(rows, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
