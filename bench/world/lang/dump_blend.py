"""Dumps the open .blend as forma.graph-export/1-like records for the truth checks: every
mesh object with its graph path, location, quaternion, per-axis scale, material and its own
local box (from the mesh vertices); `part` names the library mesh (`lib/<mesh>`)."""
import bpy


def dump():
    # World matrices are recomputed only on a depsgraph update (after a script moved things).
    bpy.context.view_layer.update()
    nodes = []
    for ob in bpy.data.objects:
        if ob.type != "MESH":
            continue
        me = ob.data
        vs = [v.co for v in me.vertices]
        lo = [min(v[i] for v in vs) for i in range(3)] if vs else [0, 0, 0]
        hi = [max(v[i] for v in vs) for i in range(3)] if vs else [0, 0, 0]
        q = ob.matrix_world.to_quaternion()
        loc = ob.matrix_world.to_translation()
        sc = ob.matrix_world.to_scale()
        mat = None
        if ob.material_slots and ob.material_slots[0].material:
            mat = ob.material_slots[0].material.name
        n = {
            "path": ob.get("graph_path", ob.name),
            "kind": "use",
            "position": [loc.x, loc.y, loc.z],
            "rotation_xyzw": [q.x, q.y, q.z, q.w],
            "scale": [sc.x, sc.y, sc.z],
            "box_min": lo,
            "box_max": hi,
            "material": mat,
        }
        # The exporter names library meshes by the part's name; the generated worlds hold
        # only uses of library parts, so every mesh is one.
        n["part"] = "lib/" + me.name
        nodes.append(n)
    return {"schema": "forma.graph-export/1", "nodes": nodes}
