# SPDX-License-Identifier: GPL-3.0-or-later
"""Blender's own per-corner surface data (the reference for tests/materials_pull.rs):
for every mesh object, per evaluated loop-triangle corner, the render UV, the MikkTSpace
tangent from ``Mesh.calc_tangents`` carried to world space as Cycles does (object matrix,
normalised; bitangent sign negated for mirrored objects) and the render colour attribute.

    $FORMA_BLENDER_PY -I blender_truth.py SCENE.blend OUT.json
"""
import json
import sys

import numpy as np

import bpy


def main():
    blend, out = sys.argv[-2], sys.argv[-1]
    bpy.ops.wm.open_mainfile(filepath=blend)
    dg = bpy.context.evaluated_depsgraph_get()
    res = {}
    for ob in sorted(bpy.context.scene.objects, key=lambda o: o.name):
        if ob.type != "MESH":
            continue
        ev = ob.evaluated_get(dg)
        me = ev.to_mesh()
        me.calc_loop_triangles()
        nt, nl = len(me.loop_triangles), len(me.loops)
        loops = np.empty(nt * 3, np.int32)
        me.loop_triangles.foreach_get("loops", loops)
        entry = {"det": float(np.linalg.det(np.array(ob.matrix_world)[:3, :3]))}
        uvl = [u for u in me.uv_layers if u.active_render] or list(me.uv_layers)
        if uvl:
            uv = np.empty(nl * 2, np.float32)
            uvl[0].uv.foreach_get("vector", uv)
            entry["uv"] = uv.reshape(-1, 2)[loops].tolist()
            me.calc_tangents(uvmap=uvl[0].name)
            t = np.empty(nl * 3, np.float32)
            me.loops.foreach_get("tangent", t)
            s = np.empty(nl, np.float32)
            me.loops.foreach_get("bitangent_sign", s)
            m3 = np.array(ob.matrix_world)[:3, :3]
            tw = t.reshape(-1, 3).astype(np.float64) @ m3.T
            tw /= np.linalg.norm(tw, axis=1, keepdims=True)
            sign = s * (-1.0 if entry["det"] < 0 else 1.0)
            entry["tangent"] = np.concatenate([tw, sign[:, None]], 1)[loops].tolist()
        ca = me.color_attributes
        if len(ca):
            a = ca[ca.render_color_index]
            col = np.empty(len(a.data) * 4, np.float32)
            a.data.foreach_get("color", col)
            col = col.reshape(-1, 4)
            if a.domain == "POINT":
                lv = np.empty(nl, np.int32)
                me.loops.foreach_get("vertex_index", lv)
                col = col[lv]
            entry["color"] = col[loops].tolist()
        ev.to_mesh_clear()
        res[ob.name] = entry
    with open(out, "w") as f:
        json.dump(res, f)


main()
