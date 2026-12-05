# SPDX-License-Identifier: GPL-3.0-or-later
"""Fixed commands the engine renderer (``forma-studio``) needs from Blender.

``studio.view {}``
    The scene's colour management (view transform, look, exposure, gamma, curves, display),
    film and output settings, and every scene feature the engine renderer cannot draw
    (volumes, hair and curves objects, displacement, depth of field, motion blur, the
    compositor, light node trees, instanced geometry), each as ``{code, subject, value}``.

``studio.display {items: [[in_exr, out_png], ...], view?: {view_transform, look}}``
    Converts scene-linear EXR images to display-referred 8-bit PNGs with the scene's own
    colour management (``Image.save_render``), exactly as a Blender render would be saved.
    ``view`` temporarily sets the view transform and look first (a final uses the
    ``final_cycles`` preset's AgX, as a Cycles final does). Paths are confined to the job
    directory; every setting changed for the conversion is restored.

``studio.exposure {ev, L_subject?}``
    Sets ``view_settings.exposure`` as a revertible know-how push (kind ``exposure``), as
    ``render.proof`` does when it applies its suggestion.

``studio.proof_record {record}``
    Stores a proof record in ``forma_last_proof`` (what ``render.proof`` stores) so
    ``preflight.run`` reports EXPOSURE / BLACK_FRAME / CLIPPED_HIGHLIGHTS for an engine
    proof too.

No command evaluates text: arguments are numbers, names and job-directory paths.
"""

import os

import bpy

from . import exposure, presets
from .core import CTX, BridgeError, check_args
from .fixes import Push, _undo


def _visible_objects(scene):
    vl = bpy.context.view_layer
    in_vl = {o.name for o in vl.objects if o is not None}
    return [ob for ob in scene.objects if ob.name in in_vl and not ob.hide_render]


def _output_input_linked(tree, kind, socket):
    if tree is None:
        return False
    for nd in tree.nodes:
        if nd.type == kind and getattr(nd, "is_active_output", True):
            s = nd.inputs.get(socket)
            if s is not None and s.is_linked:
                return True
    return False


# Compositor nodes that pass the render through unchanged.
_PASSTHROUGH = ("R_LAYERS", "COMPOSITE", "GROUP_OUTPUT", "GROUP_INPUT", "VIEWER", "REROUTE",
                "FRAME")


def _light_nodes_change(tree):
    """A light node tree that is more than Blender's default (white Emission, strength 1)."""
    if tree is None:
        return False
    for nd in tree.nodes:
        if nd.type in ("OUTPUT_LIGHT", "FRAME", "REROUTE"):
            continue
        if nd.type != "EMISSION":
            return True
        for sk in nd.inputs:
            if sk.is_linked:
                return True
        col = nd.inputs.get("Color")
        st = nd.inputs.get("Strength")
        if col is not None and any(abs(c - 1.0) > 1e-6 for c in tuple(col.default_value)[:3]):
            return True
        if st is not None and abs(float(st.default_value) - 1.0) > 1e-6:
            return True
    return False


def _features(scene):
    """Scene features outside the engine renderer's subset (they change the picture)."""
    out = []
    obs = _visible_objects(scene)
    mats = {}
    for ob in obs:
        for slot in getattr(ob, "material_slots", []):
            if slot.material is not None:
                mats.setdefault(slot.material.name, slot.material)
        kind = ob.type
        if kind in ("CURVES", "VOLUME", "POINTCLOUD", "GREASEPENCIL", "GPENCIL"):
            out.append({"code": f"OBJECT_{kind}", "subject": ob.name, "value": 1})
        for md in getattr(ob, "modifiers", []):
            if not md.show_render:
                continue
            if md.type == "SUBSURF" and md.levels != md.render_levels:
                out.append({"code": "SUBDIV_VIEWPORT_LEVELS", "subject": ob.name,
                            "value": int(md.render_levels)})
            elif md.type == "MULTIRES" and md.levels != md.render_levels:
                out.append({"code": "SUBDIV_VIEWPORT_LEVELS", "subject": ob.name,
                            "value": int(md.render_levels)})
        for ps in getattr(ob, "particle_systems", []):
            st = ps.settings
            if st is not None and st.type == "HAIR" and st.render_type == "PATH":
                out.append({"code": "HAIR_PARTICLES", "subject": ob.name,
                            "value": int(st.count)})
    for name, m in sorted(mats.items()):
        tree = m.node_tree if getattr(m, "use_nodes", True) else None
        if _output_input_linked(tree, "OUTPUT_MATERIAL", "Volume"):
            out.append({"code": "VOLUME_MATERIAL", "subject": name, "value": 1})
        if _output_input_linked(tree, "OUTPUT_MATERIAL", "Displacement"):
            out.append({"code": "DISPLACEMENT", "subject": name, "value": 1})
    w = scene.world
    if w is not None and _output_input_linked(w.node_tree, "OUTPUT_WORLD", "Volume"):
        out.append({"code": "VOLUME_WORLD", "subject": w.name, "value": 1})
    cam = scene.camera
    if cam is not None and cam.type == "CAMERA" and cam.data.dof.use_dof:
        out.append({"code": "DEPTH_OF_FIELD", "subject": cam.name,
                    "value": float(cam.data.dof.aperture_fstop)})
    if scene.render.use_motion_blur:
        out.append({"code": "MOTION_BLUR", "subject": "scene",
                    "value": float(scene.render.motion_blur_shutter)})
    comp = getattr(scene, "compositing_node_group", None)
    if comp is None and getattr(scene, "node_tree", None) is not None:
        comp = scene.node_tree
    if comp is not None and scene.render.use_compositing:
        n = sum(1 for nd in comp.nodes if nd.type not in _PASSTHROUGH)
        if n:
            out.append({"code": "COMPOSITOR", "subject": "scene", "value": n})
    for ob in obs:
        if ob.type == "LIGHT" and _light_nodes_change(ob.data.node_tree):
            out.append({"code": "LIGHT_NODES", "subject": ob.name, "value": 1})
    dg = bpy.context.evaluated_depsgraph_get()
    n_inst = 0
    for inst in dg.object_instances:
        if inst.is_instance:
            n_inst += 1
    if n_inst:
        out.append({"code": "INSTANCES_NOT_PULLED", "subject": "scene", "value": n_inst})
    return out


def cmd_view(args):
    check_args(args)
    sc = bpy.context.scene
    vs, ds, r = sc.view_settings, sc.display_settings, sc.render
    return {
        "view_transform": vs.view_transform,
        "look": vs.look,
        "exposure": float(vs.exposure),
        "gamma": float(vs.gamma),
        "use_curve_mapping": bool(vs.use_curve_mapping),
        "display_device": ds.display_device,
        "film_transparent": bool(r.film_transparent),
        "engine": r.engine,
        "resolution": [int(r.resolution_x), int(r.resolution_y)],
        "resolution_percentage": int(r.resolution_percentage),
        "fps": float(r.fps) / float(r.fps_base),
        "frame_range": [int(sc.frame_start), int(sc.frame_end)],
        "camera": sc.camera.name if sc.camera else None,
        "cycles_samples": int(sc.cycles.samples) if hasattr(sc, "cycles") else None,
        "unsupported": _features(sc),
    }


_VIEWS = ("Standard", "AgX", "Filmic", "Khronos PBR Neutral", "ACES 1.3", "ACES 2.0", "Raw",
          "False Color")


def cmd_display(args):
    check_args(args, required={"items": "any"}, optional={"view": "dict"})
    view = args.get("view") or {}
    check_args(view, optional={"view_transform": _VIEWS, "look": "str"})
    items = args["items"]
    if not isinstance(items, list) or not items or len(items) > 100000:
        raise BridgeError("BAD_ARGS", "items must be a non-empty list of [in_exr, out_png]")
    pairs = []
    for it in items:
        if not (isinstance(it, list) and len(it) == 2 and all(isinstance(x, str) for x in it)):
            raise BridgeError("BAD_ARGS", "each item is [in_exr, out_png]")
        src = CTX.jail.read_path(it[0], "in_exr")
        dst = CTX.jail.write_path(it[1], "out_png")
        if not src.lower().endswith(".exr") or not dst.lower().endswith(".png"):
            raise BridgeError("BAD_ARGS", "items convert .exr to .png")
        pairs.append((src, dst))
    sc = bpy.context.scene
    tmp = Push("temp")
    done = 0
    try:
        if "view_transform" in view:
            tmp.set(sc, "view_settings.view_transform", view["view_transform"])
        if "look" in view:
            tmp.try_set(sc, "view_settings.look", view["look"])
        presets.set_output(tmp, sc, "PNG", "8", None, "RGB")
        for src, dst in pairs:
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            exposure.save_display_png(src, dst, sc)
            done += 1
    finally:
        for op in reversed(tmp.ops):
            _undo(op, [])
    return {"converted": done, "view_transform": view.get("view_transform",
                                                           sc.view_settings.view_transform),
            "exposure": float(sc.view_settings.exposure)}


_RECORD_KEYS = {"camera": "any", "subject": "any", "frames": "any", "L_subject": "any",
                "black_frames": "any", "clipped_pct_max": "num", "renderer": "str",
                "exposure_at_render": "num"}


def cmd_exposure(args):
    check_args(args, required={"ev": "num"}, optional={"L_subject": "any"})
    sc = bpy.context.scene
    old = float(sc.view_settings.exposure)
    ep = Push("exposure", {"L_subject": args.get("L_subject")})
    ep.set(sc, "view_settings.exposure", round(float(args["ev"]), 3))
    return {"push_id": ep.commit(), "old": old, "new": float(sc.view_settings.exposure)}


def cmd_proof_record(args):
    check_args(args, required={"record": "dict"})
    rec = dict(args["record"])
    check_args(rec, optional=_RECORD_KEYS)
    sc = bpy.context.scene
    rec.setdefault("exposure_at_render", float(sc.view_settings.exposure))
    rec["exposure_display"] = float(sc.view_settings.exposure)
    exposure.store_last(sc, rec)
    return {"stored": True, "exposure": float(sc.view_settings.exposure)}


COMMANDS = {
    "studio.view": cmd_view,
    "studio.display": cmd_display,
    "studio.exposure": cmd_exposure,
    "studio.proof_record": cmd_proof_record,
}
