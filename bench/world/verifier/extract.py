"""Read EVALUATED data from a .blend: steps frames with scene.frame_set and records the skinned body
vertices (depsgraph), deform-bone world matrices, segment CoMs and object world matrices.
Runs inside bpy. Uses only the truth file and task.json, never anything from the engine under test."""
import numpy as np

import bpy


def extract(blend, truth, task):
    bpy.ops.wm.open_mainfile(filepath=blend)
    sc = bpy.context.scene
    rig = bpy.data.objects[truth["rig_object"]]
    body = bpy.data.objects[truth["body_object"]]
    f0, f1 = sc.frame_start, sc.frame_end
    frames = list(range(f0, f1 + 1))
    T = len(frames)
    nv = len(body.data.vertices)
    roles = truth["roles"]
    role_names = sorted(roles)
    seg = truth["segments"]
    seg_bone = [s["bone"] for s in seg]
    seg_local = np.array([s["com_local"] + [1.0] for s in seg])
    excl = {rig.name, body.name}
    def skinned_to_rig(o):
        return any(m.type == "ARMATURE" and m.object is rig for m in o.modifiers)

    scene_objs = [o for o in sc.objects if o.type == "MESH" and o.name not in excl and not o.get("wb_marker")
                  and not o.hide_render and not skinned_to_rig(o)]
    geom_src = {}
    dg = bpy.context.evaluated_depsgraph_get()
    sc.frame_set(f0)
    for o in scene_objs:
        oe = o.evaluated_get(dg)
        me = oe.to_mesh()
        V = np.array([v.co[:] for v in me.vertices])
        F = [list(p.vertices) for p in me.polygons]
        oe.to_mesh_clear()
        geom_src[o.name] = {"verts": V, "faces": F, "mats": np.zeros((T, 4, 4))}
    out = {
        "frames": np.array(frames), "fps": sc.render.fps / sc.render.fps_base,
        "scene_gravity": np.array(sc.gravity), "use_gravity": bool(sc.use_gravity),
        "verts": np.zeros((T, nv, 3), np.float64),
        "role_names": role_names,
        "role_mats": np.zeros((T, len(role_names), 4, 4)),
        "seg_com": np.zeros((T, len(seg), 3)),
        "seg_mass": np.array([s["mass_kg"] for s in seg]),
        "rig_mats": np.zeros((T, 4, 4)),
    }
    co = np.zeros(nv * 3)
    for i, f in enumerate(frames):
        sc.frame_set(f)
        dg = bpy.context.evaluated_depsgraph_get()
        be = body.evaluated_get(dg)
        me = be.to_mesh()
        me.vertices.foreach_get("co", co)
        Mb = np.array(be.matrix_world)
        be.to_mesh_clear()
        V = co.reshape(-1, 3)
        out["verts"][i] = V @ Mb[:3, :3].T + Mb[:3, 3]
        Mr = np.array(rig.matrix_world)
        out["rig_mats"][i] = Mr
        pb = rig.pose.bones
        for k, r in enumerate(role_names):
            out["role_mats"][i, k] = Mr @ np.array(pb[roles[r][0]].matrix)
        for k, b in enumerate(seg_bone):
            out["seg_com"][i, k] = (Mr @ np.array(pb[b].matrix) @ seg_local[k])[:3]
        for name, g in geom_src.items():
            g["mats"][i] = np.array(bpy.data.objects[name].matrix_world)
    out["geom_src"] = geom_src
    return out
