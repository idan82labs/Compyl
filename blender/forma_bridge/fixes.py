# SPDX-License-Identifier: GPL-3.0-or-later
"""Know-how fixes: the revert ledger shared by every know-how command, the safe and
consent fixes for preflight issues, and the commands ``preflight.fix`` and
``preflight.revert``.

Ledger: every know-how change (preflight fixes, presets, auto-framing, lighting, applied
exposure) records old -> new values, and the objects it created, in the scene custom
property ``forma_knowhow_pushes`` (a JSON string). Ops are a closed vocabulary of data;
reverting never evaluates anything. Values are addressed by RNA paths resolved with
``ID.path_resolve`` on a named datablock, so the same code works on every supported
Blender version.

Fixes are idempotent: a fix re-checks its condition and records nothing when the scene is
already fine.
"""

import json

import bpy

LEDGER_KEY = "forma_knowhow_pushes"
_ID_COLLS = (
    "objects",
    "cameras",
    "lights",
    "worlds",
    "collections",
    "actions",
    "scenes",
    "materials",
    "images",
    "libraries",
    "armatures",
    "meshes",
)


# --------------------------------------------------------------------------------------
# compat helpers (version-dependent access; move to compat.py at merge)
# --------------------------------------------------------------------------------------


def _cycles_prefs():
    """Cycles add-on preferences, or None when Cycles is not available."""
    try:
        return bpy.context.preferences.addons["cycles"].preferences
    except (KeyError, AttributeError):
        return None


def _bake_rigidbody(scene):
    """Bake the scene rigid-body cache (consent fix). Operator call is internal and fixed."""
    with bpy.context.temp_override(scene=scene):
        bpy.ops.ptcache.bake_all(bake=True)


def _free_rigidbody(scene):
    with bpy.context.temp_override(scene=scene):
        bpy.ops.ptcache.free_bake_all()


# --------------------------------------------------------------------------------------
# Value (de)serialisation
# --------------------------------------------------------------------------------------

try:  # inside the bridge worker: reply as a command error
    from .core import BridgeError as _ErrorBase
except ImportError:  # standalone (tests): same constructor shape

    class _ErrorBase(Exception):
        def __init__(self, code, message, retryable=False, **details):
            super().__init__(message)
            self.code, self.message, self.retryable, self.details = (
                code,
                message,
                retryable,
                details,
            )


class KnowhowError(_ErrorBase):
    """Error with a stable code; the worker turns it into an error reply."""

    def __init__(self, code, message):
        super().__init__(code, message)


def _coll_of(idb):
    for c in _ID_COLLS:
        if isinstance(idb, getattr(bpy.types, _ID_TYPE.get(c, ""), ())):
            return c
    return None


_ID_TYPE = {
    "objects": "Object",
    "cameras": "Camera",
    "lights": "Light",
    "worlds": "World",
    "collections": "Collection",
    "actions": "Action",
    "scenes": "Scene",
    "materials": "Material",
    "images": "Image",
    "libraries": "Library",
    "armatures": "Armature",
    "meshes": "Mesh",
}


def to_json(v):
    if v is None or isinstance(v, (bool, int, float, str)):
        return v
    if isinstance(v, bpy.types.ID):
        return {"__id__": _coll_of(v), "name": v.name}
    if isinstance(v, (set, frozenset)):
        return {"__set__": sorted(v)}
    try:
        return [to_json(x) for x in v]
    except TypeError:
        return str(v)


def from_json(v):
    if isinstance(v, dict):
        if "__id__" in v:
            coll = getattr(bpy.data, v["__id__"], None)
            return coll.get(v["name"]) if coll is not None else None
        if "__set__" in v:
            return set(v["__set__"])
    return v


def _split(attr):
    """'a.b["x"].c' -> ('a.b["x"]', 'c')."""
    depth = 0
    for i in range(len(attr) - 1, -1, -1):
        ch = attr[i]
        if ch == "]":
            depth += 1
        elif ch == "[":
            depth -= 1
        elif ch == "." and depth == 0:
            return attr[:i], attr[i + 1 :]
    return "", attr


def _owner(idb, attr):
    parent, leaf = _split(attr)
    owner = idb.path_resolve(parent) if parent else idb
    return owner, leaf


def get_value(idb, attr):
    owner, leaf = _owner(idb, attr)
    return to_json(getattr(owner, leaf))


def _id(coll, name):
    c = getattr(bpy.data, coll, None)
    return c.get(name) if c is not None else None


def same(a, b, tol=1e-6):
    if isinstance(a, float) or isinstance(b, float):
        try:
            return abs(float(a) - float(b)) <= tol * max(1.0, abs(float(a)))
        except (TypeError, ValueError):
            return False
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(same(x, y, tol) for x, y in zip(a, b, strict=True))
    return a == b


# --------------------------------------------------------------------------------------
# Ledger
# --------------------------------------------------------------------------------------


def _scene():
    return bpy.context.scene


def load_ledger(scene=None):
    sc = scene or _scene()
    raw = sc.get(LEDGER_KEY)
    if not raw:
        return {"version": 1, "seq": 0, "pushes": []}
    try:
        led = json.loads(str(raw))
    except ValueError:
        raise KnowhowError("LEDGER_CORRUPT", "know-how revert ledger is not valid JSON") from None
    led.setdefault("seq", 0)
    led.setdefault("pushes", [])
    return led


def save_ledger(led, scene=None):
    sc = scene or _scene()
    if not led["pushes"]:
        if LEDGER_KEY in sc:
            del sc[LEDGER_KEY]
        return
    sc[LEDGER_KEY] = json.dumps(led, separators=(",", ":"), sort_keys=True)


class Push:
    """Collects reversible ops of one know-how change; persisted by ``commit``."""

    def __init__(self, kind, meta=None):
        self.kind = kind
        self.meta = dict(meta or {})
        self.ops = []
        self.changes = []

    # -- property writes -------------------------------------------------------------
    def set(self, idb, attr, value, label=None):
        """Set ``idb.<attr> = value`` if different; record old -> new. Returns True if changed."""
        owner, leaf = _owner(idb, attr)
        old = to_json(getattr(owner, leaf))
        if same(old, to_json(value)):
            return False
        setattr(owner, leaf, value)
        new = to_json(getattr(owner, leaf))
        if same(old, new):
            return False
        coll = _coll_of(idb)
        self.ops.append(
            {"op": "set", "coll": coll, "name": idb.name, "attr": attr, "old": old, "new": new}
        )
        self.changes.append({"what": label or f"{idb.name}.{attr}", "old": old, "new": new})
        return True

    def remember(self, idb, attr):
        """Record the current value so revert restores it even when another write changes
        it implicitly (e.g. colour depth when the file format changes)."""
        try:
            val = get_value(idb, attr)
        except (AttributeError, ValueError, KeyError):
            return
        self.ops.append(
            {"op": "restore", "coll": _coll_of(idb), "name": idb.name, "attr": attr, "old": val}
        )

    def try_set(self, idb, attr, value, label=None):
        """Version guard: skip silently (return None) if the property does not exist or
        does not accept the value on this Blender version."""
        try:
            owner, leaf = _owner(idb, attr)
            if not hasattr(owner, leaf):
                return None
            return self.set(idb, attr, value, label)
        except (AttributeError, TypeError, ValueError, KeyError):
            return None

    def prefs_set(self, attr, value):
        cp = _cycles_prefs()
        if cp is None or not hasattr(cp, attr):
            return False
        old = getattr(cp, attr)
        if old == value:
            return False
        setattr(cp, attr, value)
        self.ops.append({"op": "prefs", "attr": attr, "old": old, "new": value})
        self.changes.append({"what": f"cycles_prefs.{attr}", "old": old, "new": value})
        return True

    def prefs_device_use(self, dev, use):
        if bool(dev.use) == bool(use):
            return False
        old = bool(dev.use)
        dev.use = bool(use)
        self.ops.append(
            {
                "op": "prefs_device",
                "id": getattr(dev, "id", dev.name),
                "type": dev.type,
                "old": old,
                "new": bool(use),
            }
        )
        self.changes.append(
            {"what": f"device[{dev.name}|{dev.type}].use", "old": old, "new": bool(use)}
        )
        return True

    # -- creation --------------------------------------------------------------------
    def created(self, idb):
        self.ops.append({"op": "created", "coll": _coll_of(idb), "name": idb.name})
        self.changes.append(
            {
                "what": f"created {_ID_TYPE.get(_coll_of(idb), '?')} {idb.name}",
                "old": None,
                "new": idb.name,
            }
        )

    def baked(self, scene):
        self.ops.append({"op": "rb_baked", "scene": scene.name})
        self.changes.append({"what": "rigidbody cache baked", "old": False, "new": True})

    def commit(self, scene=None):
        """Persist; returns the push id, or None when nothing changed."""
        if not any(o["op"] != "restore" for o in self.ops):
            return None
        led = load_ledger(scene)
        led["seq"] += 1
        pid = f"kh-{self.kind}-{led['seq']}"
        led["pushes"].append(
            {"push_id": pid, "kind": self.kind, "meta": self.meta, "ops": self.ops}
        )
        save_ledger(led, scene)
        return pid


def _undo(op, warnings):
    kind = op["op"]
    if kind == "set":
        idb = _id(op["coll"], op["name"])
        if idb is None:
            warnings.append({"code": "REVERT_TARGET_MISSING", "msg": f"{op['name']} is gone"})
            return False
        cur = get_value(idb, op["attr"])
        if not same(cur, op["new"]):
            warnings.append(
                {
                    "code": "REVERT_VALUE_CHANGED",
                    "msg": f"{op['name']}.{op['attr']} changed since; restoring",
                }
            )
        owner, leaf = _owner(idb, op["attr"])
        setattr(owner, leaf, from_json(op["old"]))
        return True
    if kind == "restore":
        idb = _id(op["coll"], op["name"])
        if idb is None:
            return False
        try:
            owner, leaf = _owner(idb, op["attr"])
            setattr(owner, leaf, from_json(op["old"]))
        except (TypeError, ValueError, AttributeError):
            return False
        return True
    if kind == "created":
        coll = getattr(bpy.data, op["coll"], None)
        idb = coll.get(op["name"]) if coll is not None else None
        if idb is None:
            return False
        if op["coll"] == "objects":
            coll.remove(idb, do_unlink=True)
        else:
            coll.remove(idb)
        return True
    if kind == "prefs":
        cp = _cycles_prefs()
        if cp is not None:
            setattr(cp, op["attr"], op["old"])
        return True
    if kind == "prefs_device":
        cp = _cycles_prefs()
        for d in (cp.devices if cp is not None else []):
            if getattr(d, "id", d.name) == op["id"] and d.type == op["type"]:
                d.use = op["old"]
                return True
        return False
    if kind == "rb_baked":
        sc = bpy.data.scenes.get(op["scene"])
        if sc is not None:
            _free_rigidbody(sc)
        return True
    warnings.append({"code": "REVERT_UNKNOWN_OP", "msg": str(kind)})
    return False


def revert(push_id, scene=None):
    led = load_ledger(scene)
    idx = [i for i, p in enumerate(led["pushes"]) if p["push_id"] == push_id]
    if not idx:
        raise KnowhowError("UNKNOWN_PUSH", f"no know-how push {push_id!r}")
    rec = led["pushes"][idx[0]]
    warnings = []
    later = [p["push_id"] for p in led["pushes"][idx[0] + 1 :]]
    if later:
        warnings.append(
            {"code": "REVERT_NOT_LATEST", "msg": f"later pushes exist: {','.join(later[:4])}"}
        )
    n = 0
    # created datablocks: objects first, then their data, after property restores
    for op in reversed(rec["ops"]):
        if op["op"] != "created":
            n += bool(_undo(op, warnings))
    # dependent enums (e.g. colour depth valid only for some file formats): settle by
    # re-applying any value that a later restore disturbed
    for _ in range(2):
        for op in rec["ops"]:
            if op["op"] not in ("set", "restore"):
                continue
            idb = _id(op["coll"], op["name"])
            if idb is not None and not same(get_value(idb, op["attr"]), op["old"]):
                try:
                    owner, leaf = _owner(idb, op["attr"])
                    setattr(owner, leaf, from_json(op["old"]))
                except (TypeError, ValueError, AttributeError):
                    pass
    order = {"objects": 0, "collections": 1}
    for op in sorted(
        (o for o in rec["ops"] if o["op"] == "created"), key=lambda o: order.get(o["coll"], 2)
    ):
        n += bool(_undo(op, warnings))
    led = load_ledger(scene)
    led["pushes"] = [p for p in led["pushes"] if p["push_id"] != push_id]
    save_ledger(led, scene)
    return {"push_id": push_id, "kind": rec["kind"], "reverted_ops": n}, warnings


def latest_push(kind, scene=None):
    for p in reversed(load_ledger(scene)["pushes"]):
        if p["kind"] == kind:
            return p
    return None


# --------------------------------------------------------------------------------------
# Fixes (one function per fix id; each idempotent; returns nothing, records into push)
# --------------------------------------------------------------------------------------


def _fx_device(ctx, push, issue):
    from . import devices

    devices.select(push=push, scenes=[ctx.scene], probe=False)


def _fx_denoise_gpu(ctx, push, issue):
    push.try_set(ctx.scene, "cycles.denoising_use_gpu", True)


def _fx_denoise_on(ctx, push, issue):
    sc = ctx.scene
    push.set(sc, "cycles.use_denoising", True)
    push.try_set(sc, "cycles.denoiser", "OPENIMAGEDENOISE")


def _fx_samples(ctx, push, issue):
    from . import presets

    vals = presets.sampling_for(ctx.preset)
    sc = ctx.scene
    push.set(sc, "cycles.samples", vals["samples"])
    push.set(sc, "cycles.use_adaptive_sampling", True)
    push.set(sc, "cycles.adaptive_threshold", vals["adaptive_threshold"])


def _fx_pick_camera(ctx, push, issue):
    sc = ctx.scene
    if sc.camera is not None:
        return
    cams = [o for o in sc.objects if o.type == "CAMERA"]
    if not cams:
        raise KnowhowError("NO_CAMERA_OBJECT", "no camera object exists; run camera.push")

    def rank(o):
        n = o.name.lower()
        return (0 if n.startswith("cam") else 1 if "camera" in n else 2, o.name)

    push.set(sc, "camera", sorted(cams, key=rank)[0])


def _fx_clip(ctx, push, issue):
    from . import shotcheck

    sc = ctx.scene
    cam = sc.camera
    if cam is None or ctx.subject is None:
        return
    want = shotcheck.clip_recommendation(sc, cam, ctx.subject, ctx.frames)
    if want is None:
        return
    if cam.data.clip_start > want["max_start"]:
        push.set(cam.data, "clip_start", want["start"])
    if cam.data.clip_end < want["min_end"]:
        push.set(cam.data, "clip_end", want["end"])


def _fx_agx(ctx, push, issue):
    push.set(ctx.scene, "view_settings.view_transform", "AgX")
    push.try_set(ctx.scene, "view_settings.look", "None")


def _fx_film_alpha(ctx, push, issue):
    im = ctx.scene.render.image_settings
    if im.file_format in ("PNG", "OPEN_EXR", "OPEN_EXR_MULTILAYER", "TIFF", "TARGA"):
        push.set(ctx.scene, "render.image_settings.color_mode", "RGBA")
    else:
        push.set(ctx.scene, "render.film_transparent", False)


def _fx_output_seq(ctx, push, issue):
    from . import presets

    presets.set_output(push, ctx.scene, "PNG")


def _fx_frame_range(ctx, push, issue):
    from . import preflight

    rng = preflight.animation_range(ctx.scene)
    if rng is None:
        return
    sc = ctx.scene
    push.set(sc, "frame_start", int(rng[0]))
    push.set(sc, "frame_end", int(rng[1]))
    push.set(sc, "render.frame_map_old", 100)
    push.set(sc, "render.frame_map_new", 100)


def _fx_motion_blur(ctx, push, issue):
    push.set(ctx.scene, "render.use_motion_blur", bool(ctx.want_motion_blur))


def _fx_dof(ctx, push, issue):
    from . import shotcheck

    cam = ctx.scene.camera
    if cam is None or ctx.subject is None or not cam.data.dof.use_dof:
        return
    tgt, bone = shotcheck.focus_target(ctx.subject)
    push.set(cam.data, "dof.focus_object", tgt)
    if bone and hasattr(cam.data.dof, "focus_subtarget"):
        push.set(cam.data, "dof.focus_subtarget", bone)


def _fx_persistent(ctx, push, issue):
    push.set(ctx.scene, "render.use_persistent_data", True)


def _fx_simplify_off(ctx, push, issue):
    push.set(ctx.scene, "render.use_simplify", False)


def _fx_res100(ctx, push, issue):
    push.set(ctx.scene, "render.resolution_percentage", 100)


def _fx_rest(ctx, push, issue):
    arm = bpy.data.objects.get(issue["subject"])
    if arm is not None and arm.type == "ARMATURE":
        push.set(arm.data, "pose_position", "POSE")


def _fx_rot_mode(ctx, push, issue):
    from . import preflight

    arm = bpy.data.objects.get(issue["subject"].split(":")[0])
    if arm is None:
        return
    for bone, mode in preflight.rotation_mode_mismatches(arm):
        push.set(arm, f'pose.bones["{bone}"].rotation_mode', mode)


def _fx_abs_paths(ctx, push, issue):
    if not bpy.data.filepath:
        return
    for img in bpy.data.images:
        p = img.filepath
        if p and not p.startswith("//") and img.source in {"FILE", "SEQUENCE", "MOVIE"}:
            try:
                rel = bpy.path.relpath(p)
            except ValueError:
                continue  # other drive (Windows)
            push.set(img, "filepath", rel)


def _fx_missing_files(ctx, push, issue):
    import os
    from . import preflight

    root = os.path.dirname(bpy.path.abspath("//")) if bpy.data.filepath else None
    if root is None:
        return
    for img, path in preflight.missing_images():
        base = os.path.basename(path)
        for dirpath, _dirs, files in _walk_limited(root, 3):
            if base in files:
                push.set(img, "filepath", bpy.path.relpath(os.path.join(dirpath, base)))
                break


def _walk_limited(root, depth):
    import os

    base = root.rstrip(os.sep).count(os.sep)
    for dirpath, dirs, files in os.walk(root):
        if dirpath.count(os.sep) - base >= depth:
            dirs[:] = []
        yield dirpath, dirs, files


def _fx_rb_bake(ctx, push, issue):
    rbw = ctx.scene.rigidbody_world
    if rbw is None or rbw.point_cache.is_baked:
        return
    _bake_rigidbody(ctx.scene)
    push.baked(ctx.scene)


def _fx_eevee_glass(ctx, push, issue):
    from . import preflight

    for mat in preflight.glass_materials_without_refraction():
        for attr in ("use_raytrace_refraction", "use_screen_refraction"):
            if push.try_set(mat, attr, True) is not None:
                break


def _fx_proof_cycles(ctx, push, issue):
    push.set(ctx.scene, "render.engine", "CYCLES")


def _fx_exposure(ctx, push, issue):
    ev = issue.get("value_suggest")
    if ev is None:
        from . import exposure

        ev = exposure.last_suggestion(ctx.scene)
    if ev is not None:
        push.set(ctx.scene, "view_settings.exposure", float(ev))


def _fx_black_frame(ctx, push, issue):
    raise KnowhowError("NEEDS_COMMAND", "run lighting.apply {rig:'studio_soft'} for this fix")


FIXES = {
    "DEV_CPU_SILENT": _fx_device,
    "DENOISE_CPU": _fx_denoise_gpu,
    "DENOISE_OFF": _fx_denoise_on,
    "SAMPLES_ABSURD": _fx_samples,
    "NO_CAMERA": _fx_pick_camera,
    "CLIP_PLANES": _fx_clip,
    "COLOR_VIEW_STANDARD": _fx_agx,
    "FILM_TRANSPARENT": _fx_film_alpha,
    "OUTPUT_FORMAT": _fx_output_seq,
    "FRAME_RANGE": _fx_frame_range,
    "MOTION_BLUR_DEFAULT": _fx_motion_blur,
    "DOF_UNFOCUSED": _fx_dof,
    "PERSISTENT_DATA": _fx_persistent,
    "SIMPLIFY_LEFT_ON": _fx_simplify_off,
    "RES_PERCENT": _fx_res100,
    "REST_POSITION_ON": _fx_rest,
    "ROT_MODE_MISMATCH": _fx_rot_mode,
    "ABS_PATHS": _fx_abs_paths,
    "MISSING_FILES": _fx_missing_files,
    "RB_CACHE_NOT_BAKED": _fx_rb_bake,
    "EEVEE_GLASS_BLACK": _fx_eevee_glass,
    "HEADLESS_EEVEE_SOFTWARE": _fx_proof_cycles,
    "EXPOSURE": _fx_exposure,
    "BLACK_FRAME": _fx_black_frame,
}


# --------------------------------------------------------------------------------------
# Commands
# --------------------------------------------------------------------------------------


def cmd_fix(args):
    """``preflight.fix {fix_ids:[...] | "all_safe", preset?, subject?, frames?}``"""
    from . import preflight

    want = args.get("fix_ids", "all_safe")
    ctx = preflight.make_context(args, reuse_last=True)
    issues = preflight.run_checks(ctx)
    if want == "all_safe":
        chosen = [i for i in issues if i.get("fix_id") and i["safe"]]
    elif isinstance(want, list):
        wanted = set(want)
        chosen = [i for i in issues if i.get("fix_id") in wanted]
        unknown = wanted - {i.get("fix_id") for i in issues}
    else:
        raise KnowhowError("BAD_ARGS", "fix_ids must be a list or 'all_safe'")
    warnings = []
    # A proof-based EXPOSURE fix is only valid for the scene that proof saw: defer it when
    # other fixes in this batch change the shot, or when the camera changed since.
    proof_based = [i for i in chosen if i["id"] == "EXPOSURE"]
    others = [i for i in chosen if i["id"] != "EXPOSURE"]
    if proof_based and (others or proof_based[0].get("stale")):
        chosen = others
        warnings.append({"code": "EXPOSURE_DEFERRED",
                         "msg": "scene changed since the proof: run render.proof again"})
    push = Push("preflight_fix", {"fix_ids": [i["fix_id"] for i in chosen]})
    applied, failed = [], []
    seen = set()
    for iss in chosen:
        if iss["fix_id"] in seen:
            continue
        seen.add(iss["fix_id"])
        fn = FIXES.get(iss["id"])
        if "." in iss["fix_id"]:
            failed.append(
                {
                    "fix_id": iss["fix_id"],
                    "code": "NEEDS_COMMAND",
                    "msg": f"run {iss['fix_id']} (needs shot intent)",
                }
            )
            continue
        if fn is None:
            failed.append({"fix_id": iss["fix_id"], "code": "NO_AUTOFIX"})
            continue
        n0 = len(push.changes)
        f0 = ctx.scene.frame_current
        try:
            fn(ctx, push, iss)
        except KnowhowError as e:
            failed.append({"fix_id": iss["fix_id"], "code": e.code, "msg": e.message[:80]})
            continue
        finally:
            if ctx.scene.frame_current != f0:
                ctx.scene.frame_set(f0)
        applied.append({"fix_id": iss["fix_id"], "changes": push.changes[n0:]})
    if isinstance(want, list):
        for u in sorted(unknown):
            warnings.append({"code": "FIX_NOT_APPLICABLE", "msg": f"{u}: no open issue"})
    pid = push.commit()
    after = preflight.run_checks(preflight.make_context(args, reuse_last=True))
    still = sorted({i["fix_id"] for i in after if i.get("fix_id") in seen})
    return {
        "push_id": pid,
        "applied": applied,
        "failed": failed,
        "still_open": still,
        "warnings": warnings,
    }


def cmd_revert(args):
    pid = args.get("push_id")
    if not isinstance(pid, str):
        raise KnowhowError("BAD_ARGS", "push_id (string) is required")
    data, warnings = revert(pid)
    data["warnings"] = warnings
    return data


def cmd_list(args):
    return {
        "pushes": [
            {"push_id": p["push_id"], "kind": p["kind"], "n_ops": len(p["ops"])}
            for p in load_ledger()["pushes"]
        ]
    }


COMMANDS = {
    "preflight.fix": cmd_fix,
    "preflight.revert": cmd_revert,
    "preflight.pushes": cmd_list,
}
