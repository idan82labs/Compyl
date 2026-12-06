"""Minimal variant of bench/world/scale/export_blend.py for large worlds: identical
objects, collections, shared meshes, materials and custom properties, but no rigid-body
settings (adding them one operator call per object is quadratic; at 10^4 objects the
original ran > 15 min). The edit-suite truth checks read geometry and materials only.
Also: absent rotation/scale default to identity/1 (worlds by other authors omit them),
nodes below a library container are library, and every library mesh is tagged with its
part path (`part_path`), which dump_blend.py reports as `part`.

Original docstring:
Writes a graph export (schema forma.graph-export/1, from `graph_scale --export DIR`) as a
.blend file, so baselines that work on Blender scenes get the identical world.

usage: python export_blend.py WORLD.json OUT.blend   (Python with the `bpy` module, 4.x/5.x)

Mapping: containers -> nested collections and things -> objects, both named by their full
graph path (Blender names are global; the session mirror nests `a/b/c` back under `a/b`);
library parts -> shared mesh datablocks (uses are linked duplicates: instancing is
preserved); objects at `position` / `rotation_xyzw` / `scale`, with an object-linked material
slot, and the custom properties `role` and `graph_path`. Dynamic things get an ACTIVE rigid
body with `mass_kg`, static ones PASSIVE, so the ingest reads the same roles and masses. The
check rules (`reach_m`, ...) are scene custom properties; today's ingest does not read them
(a mirror of the .blend uses the default reach 2.1 m). Geometry is the box `box_min..box_max`
in the part's frame (the generator's parts are boxes).
"""
import json
import sys

import bpy


def box_mesh(name, lo, hi):
    me = bpy.data.meshes.new(name)
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
         (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    f = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    me.from_pydata(v, [], f)
    me.update()
    return me


def main(src, out):
    w = json.load(open(src))
    assert w["schema"] == "forma.graph-export/1", w["schema"]
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.name = w["title"]
    bpy.ops.rigidbody.world_add()
    for k, v in w.get("rules", {}).items():
        scene["forma_" + k] = v
    cols = {"": scene.collection}
    meshes = {}
    mats = {}

    def collection(path):
        if path in cols:
            return cols[path]
        parent, _, name = path.rpartition("/")
        c = bpy.data.collections.new(path)
        collection(parent).children.link(c)
        cols[path] = c
        return c

    def material(name):
        if name not in mats:
            mats[name] = bpy.data.materials.get(name) or bpy.data.materials.new(name)
        return mats[name]

    nodes = w["nodes"]
    for n in nodes:
        if n.get("library") and "box_min" in n:
            meshes[n["path"]] = box_mesh(n["path"].rpartition("/")[2], n["box_min"], n["box_max"])
            meshes[n["path"]]["part_path"] = n["path"]
    for n in nodes:
        if n["kind"] in ("place", "group") and not n.get("library"):
            collection(n["path"])
    libs = [n["path"] + "/" for n in nodes if n.get("library")]
    for n in nodes:
        if n.get("library") or "position" not in n or any(n["path"].startswith(l) for l in libs):
            continue
        parent, _, name = n["path"].rpartition("/")
        if "part" in n:
            me = meshes[n["part"]]
        else:
            me = box_mesh(name, n["box_min"], n["box_max"])
        ob = bpy.data.objects.new(n["path"], me)
        collection(parent).objects.link(ob)
        ob.location = n["position"]
        x, y, z, qw = n.get("rotation_xyzw", [0, 0, 0, 1])
        ob.rotation_mode = "QUATERNION"
        ob.rotation_quaternion = (qw, x, y, z)
        ob.scale = (n.get("scale", 1.0),) * 3
        if n.get("material"):
            # Object-linked slot: instances share mesh data but keep their own material.
            if not me.materials:
                me.materials.append(None)
            ob.material_slots[0].link = "OBJECT"
            ob.material_slots[0].material = material(n["material"])
        ob["role"] = n.get("role") or "static"
        if "mass_kg" in n:
            ob["mass_kg"] = n["mass_kg"]
        ob["graph_path"] = n["path"]
    bpy.ops.wm.save_as_mainfile(filepath=out)
    print(f"wrote {out}: {sum(1 for o in bpy.data.objects)} objects, {len(meshes)} shared meshes")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
