# SPDX-License-Identifier: GPL-3.0-or-later
"""Render presets (R7 §9.2): ``proof``, ``preview``, ``final_cycles``, ``final_eevee``.

A preset is a table of (RNA path, value) rows on the scene. Rows whose property does not
exist on the running Blender version are skipped and reported (version guard), never
guessed. Applying a preset records old -> new values in the know-how ledger (revertible
with ``preflight.revert``); applying it twice changes nothing the second time.

Command: ``render.preset {name}`` -> ``{push_id, changed:[{what, old, new}], skipped:[...]}``.
"""

import bpy

PRESETS = ("proof", "preview", "final_cycles", "final_eevee")
PROOF_MAX_WIDTH = 640


# --------------------------------------------------------------------------------------
# compat helpers (version-dependent access; move to compat.py at merge)
# --------------------------------------------------------------------------------------


def eevee_id():
    """EEVEE engine identifier: ``BLENDER_EEVEE_NEXT`` on 4.2-4.5, ``BLENDER_EEVEE`` 5.0+."""
    return "BLENDER_EEVEE" if bpy.app.version >= (5, 0, 0) else "BLENDER_EEVEE_NEXT"


def set_output(push, scene, fmt, depth=None, codec=None, color_mode=None):
    """Set the output image format. On 5.0+ ``media_type`` must be set before
    ``file_format``; multilayer EXR is ``media_type='MULTI_LAYER_IMAGE'`` there and
    ``file_format='OPEN_EXR_MULTILAYER'`` before."""
    im = "render.image_settings"
    has_media = hasattr(scene.render.image_settings, "media_type")
    for dep in ("color_depth", "color_mode", "exr_codec"):
        push.remember(scene, f"{im}.{dep}")  # implicitly changed by the format
    if fmt == "OPEN_EXR_MULTILAYER" and has_media:
        push.set(scene, f"{im}.media_type", "MULTI_LAYER_IMAGE")
        if push.try_set(scene, f"{im}.file_format", "OPEN_EXR_MULTILAYER") is None:
            push.set(scene, f"{im}.file_format", "OPEN_EXR")
    else:
        if has_media:
            push.set(scene, f"{im}.media_type", "VIDEO" if fmt == "FFMPEG" else "IMAGE")
        push.set(scene, f"{im}.file_format", fmt)
    if color_mode:
        push.try_set(scene, f"{im}.color_mode", color_mode)
    if depth:
        push.try_set(scene, f"{im}.color_depth", depth)
    if codec:
        push.try_set(scene, f"{im}.exr_codec", codec)


# --------------------------------------------------------------------------------------
# Table
# --------------------------------------------------------------------------------------


def sampling_for(preset):
    return {
        "proof": {"samples": 16, "adaptive_threshold": 0.1},
        "preview": {"samples": 64, "adaptive_threshold": 0.05},
        "final": {"samples": 256, "adaptive_threshold": 0.02},
        "final_cycles": {"samples": 256, "adaptive_threshold": 0.02},
        "final_eevee": {"samples": 256, "adaptive_threshold": 0.02},
    }.get(preset, {"samples": 256, "adaptive_threshold": 0.02})


def gpu_available():
    from . import devices

    return bool(devices.last_report().get("gpu_found"))


def proof_engine():
    """EEVEE where a real GPU exists; Cycles low-spp otherwise (software GL EEVEE is
    ~60 s/frame, R6)."""
    from . import devices

    if gpu_available() and not devices.gpu_backend_info().get("software"):
        return eevee_id()
    return "CYCLES"


def rows(name, scene):
    """The preset table as a list of (path, value). Pure data, computed per scene."""
    gpu = gpu_available()
    cm = [("view_settings.view_transform", "AgX"), ("view_settings.look", "None")]
    if name == "proof":
        eng = proof_engine()
        pct = max(1, min(33, (PROOF_MAX_WIDTH * 100) // max(1, scene.render.resolution_x)))
        r = [("render.engine", eng), ("render.resolution_percentage", pct)]
        if eng == "CYCLES":
            s = sampling_for("proof")
            r += [
                ("cycles.samples", s["samples"]),
                ("cycles.use_adaptive_sampling", True),
                ("cycles.adaptive_threshold", s["adaptive_threshold"]),
                ("cycles.use_denoising", True),
                ("cycles.denoiser", "OPENIMAGEDENOISE"),
                ("cycles.denoising_prefilter", "FAST"),
            ]
        else:
            r += [("eevee.taa_render_samples", 8), ("eevee.use_raytracing", False)]
        r += [
            ("render.use_simplify", True),
            ("render.simplify_subdivision_render", 1),
            ("render.simplify_child_particles_render", 0.2),
            ("cycles.texture_limit_render", "512"),
            ("cycles.texture_resolution_render", 0.25),
            ("render.use_motion_blur", False),
        ]
        return r + cm + [("__output__", ("PNG", "8", None, "RGB"))]
    if name == "preview":
        eng = proof_engine()
        r = [("render.engine", eng), ("render.resolution_percentage", 50)]
        if eng == "CYCLES":
            s = sampling_for("preview")
            r += [
                ("cycles.samples", s["samples"]),
                ("cycles.use_adaptive_sampling", True),
                ("cycles.adaptive_threshold", s["adaptive_threshold"]),
                ("cycles.use_denoising", True),
                ("cycles.denoiser", "OPENIMAGEDENOISE"),
            ]
        else:
            r += [
                ("eevee.taa_render_samples", 32),
                ("eevee.use_raytracing", True),
                ("eevee.ray_tracing_method", "SCREEN"),
            ]
        r += [
            ("render.use_simplify", True),
            ("render.simplify_subdivision_render", 2),
            ("cycles.texture_limit_render", "1024"),
            ("cycles.texture_resolution_render", 0.5),
            ("render.use_motion_blur", False),
        ]
        return r + cm + [("__output__", ("PNG", "8", None, "RGB"))]
    if name == "final_cycles":
        s = sampling_for("final")
        r = [
            ("render.engine", "CYCLES"),
            ("render.resolution_percentage", 100),
            ("cycles.samples", s["samples"]),
            ("cycles.use_adaptive_sampling", True),
            ("cycles.adaptive_threshold", s["adaptive_threshold"]),
            ("cycles.adaptive_min_samples", 0),
            ("cycles.use_denoising", True),
            ("cycles.denoiser", "OPENIMAGEDENOISE"),
            ("cycles.denoising_input_passes", "RGB_ALBEDO_NORMAL"),
            ("cycles.denoising_prefilter", "ACCURATE"),
            ("cycles.denoising_quality", "HIGH"),
            ("cycles.denoising_use_gpu", bool(gpu)),
            ("cycles.use_light_tree", True),
            ("cycles.use_animated_seed", True),
            ("render.use_persistent_data", True),
            ("render.use_simplify", False),
            ("cycles.texture_limit_render", "OFF"),
        ]
        if gpu:
            r.append(("cycles.use_guiding", False))  # path guiding is CPU-only
        return r + cm + [("__output__", ("OPEN_EXR_MULTILAYER", "16", "DWAA", "RGBA"))]
    if name == "final_eevee":
        r = [
            ("render.engine", eevee_id()),
            ("render.resolution_percentage", 100),
            ("eevee.taa_render_samples", 64),
            ("eevee.use_raytracing", True),
            ("eevee.ray_tracing_method", "SCREEN"),
            ("eevee.use_fast_gi", True),
            ("render.use_simplify", False),
        ]
        return r + cm + [("__output__", ("OPEN_EXR", "16", "DWAA", "RGBA"))]
    from .fixes import KnowhowError

    raise KnowhowError("UNKNOWN_PRESET", f"preset must be one of {', '.join(PRESETS)}")


def apply(name, scene=None, push=None, include_color=True, include_output=True):
    """Apply preset rows; returns (changes, skipped)."""
    from .fixes import Push

    scene = scene or bpy.context.scene
    own = push is None
    push = push or Push("preset", {"name": name})
    n0 = len(push.changes)
    skipped = []
    for path, val in rows(name, scene):
        if path == "__output__":
            if include_output:
                fmt, depth, codec, mode = val
                set_output(push, scene, fmt, depth, codec, mode)
            continue
        if not include_color and path.startswith("view_settings"):
            continue
        if path == "render.engine":
            push.set(scene, path, val)  # engine must exist: fail loudly
            continue
        if push.try_set(scene, path, val) is None:
            skipped.append(path)
    changes = push.changes[n0:]
    return changes, skipped, (push if own else None)


def read_back(name, scene=None):
    """Compare the scene against the preset table; returns rows that differ."""
    from .fixes import get_value, same, to_json

    scene = scene or bpy.context.scene
    diff = []
    for path, val in rows(name, scene):
        if path == "__output__":
            continue
        try:
            cur = get_value(scene, path)
        except (AttributeError, ValueError, KeyError):
            continue
        if not same(cur, to_json(val)):
            diff.append({"what": path, "want": val, "have": cur})
    return diff


def cmd_preset(args):
    name = args.get("name")
    changes, skipped, push = apply(name)
    pid = push.commit() if push else None
    out = {"preset": name, "push_id": pid, "changed": changes, "skipped": skipped}
    if name in ("final_eevee",) or rows(name, bpy.context.scene)[0][1] != "CYCLES":
        from . import devices

        gl = devices.gpu_backend_info()
        if gl.get("software"):
            out["warnings"] = [
                {
                    "code": "HEADLESS_EEVEE_SOFTWARE",
                    "msg": f"EEVEE on software GL ({gl.get('renderer', '?')[:30]})",
                }
            ]
    return out


COMMANDS = {"render.preset": cmd_preset}
