# SPDX-License-Identifier: GPL-3.0-or-later
"""Build the surface test fixtures (.blend) by script; no binary assets are committed.

    python fixtures_surface.py OUT_DIR
    blender -b --factory-startup --python fixtures_surface.py -- OUT_DIR

Writes OUT_DIR/surface_table.blend (floor, table, mug, a book overhanging the table edge by
60 %, a lamp, a Mixamo-style rig with camera and light) and OUT_DIR/surface_room.blend (the
same with fourteen rigid bodies), plus OUT_DIR/fixtures_surface.json."""

import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import bpy  # noqa: E402,I001
import bmesh  # noqa: E402

import fixtures  # noqa: E402


def box(name, size, loc, material=None, open_top=False):
    """Box with its origin at the base centre, unit object scale (sizes in the mesh)."""
    sx, sy, sz = size
    bm = bmesh.new()
    res = bmesh.ops.create_cube(bm, size=1.0)
    for v in res["verts"]:
        v.co.x *= sx
        v.co.y *= sy
        v.co.z = (v.co.z + 0.5) * sz
    if open_top:
        top = [f for f in bm.faces if f.calc_center_median().z > sz * 0.99]
        bmesh.ops.delete(bm, geom=top, context='FACES_ONLY')
    me = bpy.data.meshes.new(name + "_mesh")
    bm.to_mesh(me)
    bm.free()
    ob = fixtures.link(bpy.data.objects.new(name, me))
    ob.location = loc
    if material:
        ob.data.materials.append(bpy.data.materials.get(material)
                                 or bpy.data.materials.new(material))
    return ob


def table_scene():
    info = fixtures.mixamo(False)
    rig = bpy.data.objects[info["armature"]]
    rig.location = (-1.5, -1.0, 0.0)
    box("table", (1.2, 0.8, 0.75), (0.0, 0.0, 0.0), material="wood")
    box("mug", (0.08, 0.08, 0.1), (0.2, 0.1, 0.75), material="ceramic")
    # 0.3 m long, 60 % past the +X edge at x = 0.6: centre at 0.6 + 0.3 * (0.6 - 0.5).
    box("book", (0.3, 0.2, 0.04), (0.63, -0.15, 0.75), material="paper")
    box("lamp", (0.15, 0.15, 0.4), (-0.45, 0.25, 0.75), material="metal")
    return {"bodies": ["floor", "table", "mug", "book", "lamp"], "rig": info["armature"],
            "overhang": "book", "camera": "CAM_main"}


def room_scene():
    info = table_scene()
    box("wall_north", (8.0, 0.1, 2.5), (0.0, 4.0, 0.0), material="concrete")
    box("wall_east", (0.1, 8.0, 2.5), (4.0, 0.0, 0.0), material="concrete")
    box("chair", (0.45, 0.45, 0.45), (0.0, -0.8, 0.0), material="wood")
    box("shelf", (1.0, 0.3, 1.8), (2.0, 3.5, 0.0), material="wood")
    box("plate", (0.25, 0.25, 0.02), (-0.1, -0.2, 0.75), material="ceramic")
    box("book_b", (0.25, 0.18, 0.04), (2.0, 3.5, 1.8), material="paper")
    box("vase", (0.12, 0.12, 0.3), (2.3, 3.5, 1.8), material="glass")
    box("crate", (0.4, 0.4, 0.4), (1.5, 0.0, 0.0), material="wood", open_top=True)
    box("Cube.001", (0.2, 0.2, 0.2), (-1.5, 1.0, 0.0))
    info["bodies"] += ["wall_north", "wall_east", "chair", "shelf", "plate", "book_b", "vase",
                       "crate", "Cube.001"]
    return info


BUILDERS = {"surface_table": table_scene, "surface_room": room_scene}


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    out = os.path.abspath(argv[0])
    os.makedirs(out, exist_ok=True)
    meta = {}
    for n, build in BUILDERS.items():
        info = build()
        path = os.path.join(out, n + ".blend")
        bpy.ops.wm.save_as_mainfile(filepath=path, compress=False)
        info["path"] = path
        meta[n] = info
        print("fixture", n, "->", path, file=sys.stderr)
    with open(os.path.join(out, "fixtures_surface.json"), "w") as f:
        json.dump(meta, f, indent=1, sort_keys=True)


if __name__ == "__main__":
    main()
