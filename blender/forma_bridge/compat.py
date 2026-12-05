# SPDX-License-Identifier: GPL-3.0-or-later
"""Every Blender-version branch lives here. Other modules call these helpers and never
test ``bpy.app.version`` themselves.

Branches (feature-detected first, version only as documentation):

* Actions: >= 4.4 slotted/layered actions (slots -> layers -> strips -> channelbags);
  < 4.4 legacy ``action.fcurves`` (removed in 5.0).
* Channelbag F-curves: 5.0+ ``fcurves.ensure(path, index=, group_name=)``;
  4.4/4.5 ``fcurves.find/new`` and manual groups.
* NLA strips: >= 4.4 need ``strip.action_slot``.
* EEVEE engine id: ``BLENDER_EEVEE_NEXT`` on 4.2-4.5, ``BLENDER_EEVEE`` on 5.0+.
* Bone collections: ``collections_all`` (4.1+), else ``collections``.

Tested branches: see docs/world/schema/scene_manifest.md "Version coverage".
"""

import numpy as np

import bpy

V = tuple(bpy.app.version)

_ACTION_PROPS = bpy.types.Action.bl_rna.properties
SLOTTED = "slots" in _ACTION_PROPS and "layers" in _ACTION_PROPS
LEGACY_FCURVES = "fcurves" in _ACTION_PROPS
try:
    from bpy_extras.anim_utils import action_ensure_channelbag_for_slot as _ensure_cb  # 5.0+
except ImportError:  # 4.4 / 4.5 / legacy
    _ensure_cb = None
_STRIP_HAS_SLOT = "action_slot" in bpy.types.NlaStrip.bl_rna.properties
_KF_INTERP = {e.identifier: e.value
              for e in bpy.types.Keyframe.bl_rna.properties["interpolation"].enum_items}


def capabilities():
    engines = [e.identifier for e in bpy.types.RenderSettings.bl_rna.properties["engine"].enum_items]
    try:
        import gpu  # noqa: F401
        has_gpu_init = hasattr(gpu, "init")
    except Exception:
        has_gpu_init = False
    return {
        "slotted_actions": SLOTTED,
        "legacy_action_fcurves": LEGACY_FCURVES,
        "channelbag_ensure": _ensure_cb is not None,
        "nla_strip_action_slot": _STRIP_HAS_SLOT,
        "eevee_id": eevee_engine_id(),
        "render_engines": engines,
        "gpu_init": has_gpu_init,
        "convert_rotation_mode": hasattr(bpy.types.PoseBone, "convert_rotation_mode"),
        "libraries_write": hasattr(bpy.data.libraries, "write"),
    }


def eevee_engine_id():
    ids = [e.identifier for e in bpy.types.RenderSettings.bl_rna.properties["engine"].enum_items]
    if "BLENDER_EEVEE" in ids:
        return "BLENDER_EEVEE"
    if "BLENDER_EEVEE_NEXT" in ids:
        return "BLENDER_EEVEE_NEXT"
    return None


# --------------------------------------------------------------------------------------
# Actions
# --------------------------------------------------------------------------------------

def new_action(name, owner):
    """Create an empty Action ready to animate ``owner`` (an ID). Returns (action, slot)."""
    act = bpy.data.actions.new(name)
    act.use_fake_user = True
    slot = None
    if SLOTTED:
        slot = act.slots.new(id_type=owner.id_type, name=owner.name)
    return act, slot


def action_slot_for(act, owner):
    if not SLOTTED:
        return None
    for s in act.slots:
        if s.target_id_type == owner.id_type:
            return s
    return act.slots.new(id_type=owner.id_type, name=owner.name)


def channelbag(act, slot):
    if not SLOTTED:
        return None
    if _ensure_cb is not None:
        return _ensure_cb(act, slot)
    layer = act.layers[0] if len(act.layers) else act.layers.new("Layer")
    strip = layer.strips[0] if len(layer.strips) else layer.strips.new(type='KEYFRAME')
    return strip.channelbag(slot, ensure=True)


def ensure_fcurve(act, cb, path, index, group):
    if cb is not None:
        if hasattr(cb.fcurves, "ensure"):  # 5.0+
            return cb.fcurves.ensure(path, index=index, group_name=group or "")
        fc = cb.fcurves.find(path, index=index)
        if fc is None:
            fc = cb.fcurves.new(path, index=index)
        if group and fc.group is None:
            g = cb.groups.get(group) if hasattr(cb.groups, "get") else None
            if g is None:
                g = cb.groups.new(group)
            fc.group = g
        return fc
    fc = act.fcurves.find(path, index=index)
    if fc is None:
        fc = act.fcurves.new(path, index=index, action_group=group or "")
    return fc


def clear_action(act):
    """Remove every F-curve from an action (used when refilling an idempotent action)."""
    for _slot, fc, owner in list(iter_action_fcurves(act, with_owner=True)):
        owner.remove(fc)


def iter_action_fcurves(act, with_owner=False):
    """Yield (slot_identifier_or_None, fcurve) for every F-curve of an action."""
    if SLOTTED:
        for layer in act.layers:
            for strip in layer.strips:
                for cb in getattr(strip, "channelbags", []):
                    ident = cb.slot.identifier if cb.slot else None
                    for fc in list(cb.fcurves):
                        yield (ident, fc, cb.fcurves) if with_owner else (ident, fc)
        # 4.4/4.5 convert legacy actions to layered ones on load, and their legacy
        # ``action.fcurves`` only aliases the first slot's channelbag: nothing else to visit.
        return
    for fc in list(act.fcurves):
        yield (None, fc, act.fcurves) if with_owner else (None, fc)


def write_keys(fc, frames, values, interpolation="LINEAR"):
    """Bulk-write keyframes: O(1) Python calls per curve."""
    n = len(frames)
    kp = fc.keyframe_points
    if len(kp):
        kp.clear()
    kp.add(n)
    co = np.empty(2 * n, np.float32)
    co[0::2] = frames
    co[1::2] = values
    kp.foreach_set("co", co)
    ival = _KF_INTERP[interpolation]
    try:
        kp.foreach_set("interpolation", np.full(n, ival, np.int32))
    except (TypeError, ValueError, AttributeError):
        for k in kp:
            k.interpolation = interpolation
    fc.update()


# --------------------------------------------------------------------------------------
# NLA
# --------------------------------------------------------------------------------------

def new_strip(track, name, frame_start, act, slot):
    strip = track.strips.new(name, int(frame_start), act)
    if _STRIP_HAS_SLOT and slot is not None:
        strip.action_slot = slot
    return strip


def strip_slot_identifier(strip):
    if _STRIP_HAS_SLOT and strip.action_slot is not None:
        return strip.action_slot.identifier
    return None


def active_slot_identifier(ad):
    if ad is None:
        return None
    s = getattr(ad, "action_slot", None)
    return s.identifier if s is not None else None


# --------------------------------------------------------------------------------------
# Armatures and misc
# --------------------------------------------------------------------------------------

def bone_collections(arm):
    colls = getattr(arm, "collections_all", None)
    if colls is None:
        colls = getattr(arm, "collections", None)
    if colls is None:
        return []
    out = []
    for c in colls:
        out.append({"name": c.name, "bones": sorted(b.name for b in c.bones),
                    "visible": bool(getattr(c, "is_visible", True))})
    return sorted(out, key=lambda c: c["name"])


def bone_collection_names(bone):
    return sorted(c.name for c in getattr(bone, "collections", []))


def libraries_write(path, ids):
    bpy.data.libraries.write(path, set(ids), path_remap='RELATIVE_ALL', fake_user=True)


def import_gltf(path):
    bpy.ops.import_scene.gltf(filepath=path)


def open_mainfile(path):
    # use_scripts=False: never run Python embedded in the user's file.
    bpy.ops.wm.open_mainfile(filepath=path, load_ui=False, use_scripts=False)


def save_copy(path):
    bpy.ops.wm.save_as_mainfile(filepath=path, copy=True, compress=False)


def save_in_place(path):
    bpy.ops.wm.save_as_mainfile(filepath=path, copy=False, compress=False)


def cycles_devices():
    """List Cycles devices without changing any scene or preference setting."""
    rep = {"types": {}, "cpu": [], "compute_device_type": None}
    try:
        prefs = bpy.context.preferences.addons["cycles"].preferences
    except Exception as e:  # cycles add-on missing
        rep["error"] = f"{type(e).__name__}"
        return rep
    try:
        prefs.refresh_devices()
    except AttributeError:
        try:
            prefs.get_devices()
        except Exception:
            pass
    for t in ("OPTIX", "CUDA", "HIP", "ONEAPI", "METAL"):
        try:
            rep["types"][t] = [d.name for d in prefs.get_devices_for_type(t) if d.type == t]
        except Exception:
            rep["types"][t] = None  # unsupported in this build
    try:
        rep["cpu"] = [d.name for d in prefs.get_devices_for_type("CPU")]
    except Exception:
        pass
    rep["compute_device_type"] = getattr(prefs, "compute_device_type", None)
    rep["gpu_found"] = any(v for v in rep["types"].values() if v)
    return rep
