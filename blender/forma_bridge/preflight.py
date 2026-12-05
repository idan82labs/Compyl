# SPDX-License-Identifier: GPL-3.0-or-later
"""Deterministic preflight (R7 §10.1): scene-data checks that catch what agents and
non-experts get wrong in headless Blender, before any render.

Each issue: ``{id, severity, subject, msg (<= 80 chars), fix_id?, safe}`` plus the measured
``value``/``limit`` where there is one. ``safe`` fixes are applied by
``preflight.fix all_safe``; the others need the caller to name the fix id (consent).
Checks that need a proof frame (EXPOSURE, BLACK_FRAME) are produced by ``render.proof``
(``exposure.py``); preflight repeats the last proof's findings when they exist.

Command: ``preflight.run {preset, frames?, checks?, subject?, motion_blur?, expected_fps?}``.
"""

import os
import sys

import bpy

SEV_WEIGHT = {"error": 25, "warn": 8, "info": 1}
_LAST = {"args": None}


# --------------------------------------------------------------------------------------
# compat helpers (version-dependent access; move to compat.py at merge)
# --------------------------------------------------------------------------------------


def iter_fcurves(action):
    """F-curves of an action: slotted layered actions (4.4+, only API on 5.0+) or the
    legacy ``action.fcurves``."""
    seen = False
    layers = getattr(action, "layers", None)
    if layers is not None:
        for layer in layers:
            for strip in layer.strips:
                for cb in getattr(strip, "channelbags", []):
                    for fc in cb.fcurves:
                        seen = True
                        yield fc
    if not seen and hasattr(action, "fcurves"):
        try:
            for fc in action.fcurves:
                yield fc
        except (AttributeError, RuntimeError):
            return


def _eevee_ids():
    return {"BLENDER_EEVEE", "BLENDER_EEVEE_NEXT"}


def _material_transmission(mat):
    """Principled transmission weight (4.0+ 'Transmission Weight', older 'Transmission')."""
    nt = getattr(mat, "node_tree", None)
    if nt is None:
        return 0.0
    for n in nt.nodes:
        if n.type == "BSDF_PRINCIPLED":
            for key in ("Transmission Weight", "Transmission"):
                s = n.inputs.get(key)
                if s is not None and not s.is_linked:
                    return float(s.default_value)
                if s is not None and s.is_linked:
                    return 1.0
        if n.type in ("BSDF_GLASS", "BSDF_REFRACTION"):
            return 1.0
    return 0.0


def _material_refraction_on(mat):
    for attr in ("use_raytrace_refraction", "use_screen_refraction"):
        if hasattr(mat, attr):
            return bool(getattr(mat, attr))
    return True


def _world_strength(world):
    """Approximate world emission: Background node colour x strength (or world.color)."""
    if world is None:
        return 0.0
    nt = getattr(world, "node_tree", None)
    if nt is not None and getattr(world, "use_nodes", True):
        out = [n for n in nt.nodes if n.type == "OUTPUT_WORLD"]
        bg = [n for n in nt.nodes if n.type == "BACKGROUND"]
        if not out or not out[0].inputs[0].is_linked:
            return 0.0
        tot = 0.0
        for n in bg:
            c, s = n.inputs[0], n.inputs[1]
            col = 1.0 if c.is_linked else max(c.default_value[:3])
            st = 1.0 if s.is_linked else float(s.default_value)
            tot += col * st
        return tot
    return max(world.color)


# --------------------------------------------------------------------------------------
# Context
# --------------------------------------------------------------------------------------


class Ctx:
    def __init__(self, scene, preset, frames, subject, checks, want_motion_blur, fps):
        self.scene = scene
        self.preset = preset
        self.frames = frames
        self.subject = subject
        self.checks = checks
        self.want_motion_blur = want_motion_blur
        self.expected_fps = fps
        self._shot = None

    @property
    def final(self):
        return self.preset in ("final", "final_cycles", "final_eevee")

    def shot(self):
        """shot.check result for the active camera (cached)."""
        if self._shot is None and self.scene.camera is not None and self.subject is not None:
            from . import shotcheck

            f0 = self.scene.frame_current
            try:
                fr = self.frames
                if len(fr) > 12:
                    import numpy as np

                    fr = sorted({fr[i] for i in np.linspace(0, len(fr) - 1, 12).astype(int)})
                self._shot = shotcheck.check_shot(self.scene, self.scene.camera, self.subject, fr)
            finally:
                self.scene.frame_set(f0)
        return self._shot


def make_context(args, reuse_last=False):
    from . import shotcheck
    from .fixes import KnowhowError

    if reuse_last and _LAST["args"] is not None:
        merged = dict(_LAST["args"])
        merged.update({k: v for k, v in args.items() if k != "fix_ids"})
        args = merged
    scene = bpy.context.scene
    preset = args.get("preset", "final")
    if preset not in ("proof", "preview", "final", "final_cycles", "final_eevee"):
        raise KnowhowError(
            "BAD_ARGS", "preset must be proof|preview|final|final_cycles|final_eevee"
        )
    frames = shotcheck.frames_from_spec(scene, args.get("frames", "auto"))
    spec = args.get("subject") or shotcheck.auto_subject(scene)
    subj = None
    if spec:
        try:
            subj = shotcheck.Subject(spec)
        except KnowhowError:
            subj = None
    ctx = Ctx(
        scene,
        preset,
        frames,
        subj,
        args.get("checks"),
        args.get("motion_blur", False),
        args.get("expected_fps"),
    )
    return ctx


# --------------------------------------------------------------------------------------
# Helpers used by checks and fixes
# --------------------------------------------------------------------------------------


def animation_range(scene):
    """Union of frame ranges of actions and NLA strips on objects in the scene."""
    lo, hi = None, None
    for ob in scene.objects:
        ad = ob.animation_data
        if ad is None:
            continue
        rngs = []
        if ad.action is not None:
            rngs.append(tuple(ad.action.frame_range))
        for tr in ad.nla_tracks:
            if tr.mute:
                continue
            for st in tr.strips:
                if not st.mute:
                    rngs.append((st.frame_start, st.frame_end))
        for a, b in rngs:
            lo = a if lo is None else min(lo, a)
            hi = b if hi is None else max(hi, b)
    if lo is None:
        return None
    return int(round(lo)), int(round(hi))


def rotation_mode_mismatches(arm):
    """(bone, mode_to_set) for pose bones whose keyed rotation channel does not match
    their rotation_mode (keys have no effect)."""
    ad = arm.animation_data
    acts = []
    if ad is not None:
        if ad.action is not None:
            acts.append(ad.action)
        for tr in ad.nla_tracks:
            for st in tr.strips:
                if st.action is not None:
                    acts.append(st.action)
    keyed = {}
    for act in acts:
        for fc in iter_fcurves(act):
            p = fc.data_path
            if not p.startswith('pose.bones["'):
                continue
            bone = p[len('pose.bones["') : p.index('"]')]
            ch = p.rsplit(".", 1)[-1]
            keyed.setdefault(bone, set()).add(ch)
    out = []
    for bone, chans in sorted(keyed.items()):
        pb = arm.pose.bones.get(bone)
        if pb is None:
            continue
        mode = pb.rotation_mode
        if "rotation_mode" in chans:
            continue
        if (
            mode == "QUATERNION"
            and "rotation_euler" in chans
            and "rotation_quaternion" not in chans
        ):
            out.append((bone, "XYZ"))
        elif (
            mode not in ("QUATERNION", "AXIS_ANGLE")
            and "rotation_quaternion" in chans
            and "rotation_euler" not in chans
        ):
            out.append((bone, "QUATERNION"))
        elif (
            mode == "AXIS_ANGLE"
            and "rotation_axis_angle" not in chans
            and chans & {"rotation_quaternion", "rotation_euler"}
        ):
            out.append((bone, "QUATERNION" if "rotation_quaternion" in chans else "XYZ"))
    return out


def missing_images():
    out = []
    for img in bpy.data.images:
        if (
            img.source not in {"FILE", "SEQUENCE", "MOVIE"}
            or img.packed_file is not None
            or img.users == 0
        ):
            continue
        if not img.filepath:
            continue
        path = bpy.path.abspath(img.filepath, library=img.library)
        if not os.path.exists(path):
            out.append((img, path))
    return out


def glass_materials_without_refraction():
    out = []
    for mat in bpy.data.materials:
        if mat.users and _material_transmission(mat) > 0 and not _material_refraction_on(mat):
            out.append(mat)
    return out


def light_budget(scene):
    """Rough count of light sources that will reach the render."""
    n = 0
    for ob in scene.objects:
        if (
            ob.type == "LIGHT"
            and not ob.hide_render
            and ob.data.energy > 0
            and any(c > 0 for c in ob.data.color)
        ):
            n += 1
    emissive = 0
    for mat in bpy.data.materials:
        nt = getattr(mat, "node_tree", None)
        if not mat.users or nt is None:
            continue
        for nd in nt.nodes:
            if nd.type == "EMISSION" or nd.type == "BSDF_PRINCIPLED":
                s = (
                    nd.inputs.get("Emission Strength")
                    if nd.type == "BSDF_PRINCIPLED"
                    else nd.inputs.get("Strength")
                )
                c = (
                    nd.inputs.get("Emission Color")
                    if nd.type == "BSDF_PRINCIPLED"
                    else nd.inputs.get("Color")
                )
                if (
                    s is not None
                    and c is not None
                    and (s.is_linked or s.default_value > 0)
                    and (c.is_linked or max(c.default_value[:3]) > 0)
                ):
                    emissive += 1
    return n, emissive, _world_strength(scene.world)


# --------------------------------------------------------------------------------------
# Checks
# --------------------------------------------------------------------------------------


def _iss(id_, sev, subject, msg, fix=True, safe=True, value=None, limit=None, fix_id=None):
    d = {"id": id_, "severity": sev, "subject": subject, "msg": msg[:80], "safe": bool(safe)}
    if fix:
        d["fix_id"] = fix_id or id_
    if value is not None:
        d["value"] = value
    if limit is not None:
        d["limit"] = limit
    return d


def _cycles(ctx):
    return ctx.scene.render.engine == "CYCLES"


def c_dev_cpu_silent(ctx):
    from . import devices

    if not _cycles(ctx):
        return []
    rep = devices.last_report()
    if not rep.get("gpu_found"):
        return []
    used = devices.device_used(ctx.scene)
    if used["device"] == "CPU":
        gpus = ",".join(rep["available"])
        return [
            _iss(
                "DEV_CPU_SILENT",
                "error",
                "scene",
                f"GPU present ({gpus}) but Cycles " "renders on CPU",
            )
        ]
    return []


def c_denoise_cpu(ctx):
    from . import devices

    sc = ctx.scene
    if (
        not _cycles(ctx)
        or not sc.cycles.use_denoising
        or not hasattr(sc.cycles, "denoising_use_gpu")
    ):
        return []
    if sc.cycles.denoising_use_gpu or not devices.last_report().get("gpu_found"):
        return []
    return [_iss("DENOISE_CPU", "warn", "scene", "OIDN denoises on CPU although a GPU exists")]


def c_denoise_off(ctx):
    sc = ctx.scene
    if not _cycles(ctx) or sc.cycles.use_denoising or sc.cycles.samples >= 1024:
        return []
    sev = "warn" if ctx.final else "info"
    return [
        _iss(
            "DENOISE_OFF",
            sev,
            "scene",
            f"denoiser off at {sc.cycles.samples} spp",
            value=sc.cycles.samples,
            limit=1024,
        )
    ]


def c_samples(ctx):
    sc = ctx.scene
    if not _cycles(ctx):
        return []
    s = sc.cycles.samples
    if s > 1024 and not sc.cycles.use_adaptive_sampling:
        return [
            _iss(
                "SAMPLES_ABSURD",
                "warn",
                "scene",
                f"{s} spp without adaptive sampling",
                value=s,
                limit=1024,
            )
        ]
    if s <= 1 and ctx.preset != "proof":
        return [
            _iss(
                "SAMPLES_ABSURD",
                "warn",
                "scene",
                f"{s} spp: frame will be pure noise",
                value=s,
                limit=2,
            )
        ]
    return []


def c_no_camera(ctx):
    sc = ctx.scene
    if sc.camera is not None:
        return []
    cams = [o for o in sc.objects if o.type == "CAMERA"]
    if cams:
        return [_iss("NO_CAMERA", "error", "scene", "no active camera; a camera object exists")]
    return [
        _iss(
            "NO_CAMERA",
            "error",
            "scene",
            "no camera at all: run camera.push",
            fix_id="camera.push",
            safe=False,
        )
    ]


def c_framing(ctx):
    sh = ctx.shot()
    if sh is None:
        return []
    s = sh["summary"]
    out = []
    bad = [i for i in sh["issues"] if i["id"] == "SUBJECT_CENTRE_OUT"]
    cov = s["coverage_min"]
    if bad or (cov is not None and (cov < 0.05 or s["coverage_mean"] > 0.95)):
        msg = "subject outside frame" if bad else f"subject covers {cov:.1%} of frame"
        out.append(
            _iss(
                "CAM_NOT_FRAMING",
                "error",
                ctx.subject.spec,
                msg,
                fix_id="camera.push",
                safe=False,
                value=cov,
                limit=0.05,
            )
        )
    return out


def c_occluded(ctx):
    sh = ctx.shot()
    if sh is None:
        return []
    occ = sh["summary"]["occlusion_max"]
    if occ is not None and occ > 0.5:
        return [
            _iss(
                "CAM_OCCLUDED",
                "error",
                ctx.subject.spec,
                f"subject {occ:.0%} hidden behind geometry",
                fix_id="camera.push",
                safe=False,
                value=occ,
                limit=0.5,
            )
        ]
    return []


def c_clip(ctx):
    from . import shotcheck

    cam = ctx.scene.camera
    if cam is None or ctx.subject is None or cam.data.type == "ORTHO":
        return []
    rec = shotcheck.clip_recommendation(ctx.scene, cam, ctx.subject, ctx.frames)
    if rec is None:
        return []
    out = []
    cs, ce = cam.data.clip_start, cam.data.clip_end
    if cs > rec["max_start"]:
        out.append(
            _iss(
                "CLIP_PLANES",
                "error",
                cam.name,
                f"near clip {cs:.2f}m cuts subject at {rec['max_start'] * 2:.2f}m",
                value=cs,
                limit=rec["max_start"],
            )
        )
    if ce < rec["min_end"]:
        out.append(
            _iss(
                "CLIP_PLANES",
                "warn",
                cam.name,
                f"far clip {ce:.1f}m cuts set (extent {rec['min_end']:.1f}m)",
                value=ce,
                limit=rec["min_end"],
            )
        )
    if len(out) == 2:
        out = [dict(out[0], msg=(out[0]["msg"][:50] + "; far clip cuts set")[:80])]
    return out


def c_view_transform(ctx):
    vt = ctx.scene.view_settings.view_transform
    if vt == "AgX":
        return []
    if vt == "Standard" and ctx.scene.render.film_transparent:
        return [
            _iss(
                "COLOR_VIEW_STANDARD",
                "info",
                "scene",
                "Standard view with transparent film (compositing?)",
                safe=False,
            )
        ]
    return [
        _iss(
            "COLOR_VIEW_STANDARD",
            "warn",
            "scene",
            f"view transform '{vt}' clips highlights; AgX recommended",
            safe=False,
        )
    ]


def c_film_transparent(ctx):
    r = ctx.scene.render
    if not r.film_transparent:
        return []
    im = r.image_settings
    alpha_fmt = im.file_format in (
        "PNG",
        "OPEN_EXR",
        "OPEN_EXR_MULTILAYER",
        "TIFF",
        "TARGA",
        "WEBP",
    )
    if alpha_fmt and im.color_mode == "RGBA":
        return []
    return [
        _iss(
            "FILM_TRANSPARENT",
            "warn",
            "scene",
            f"transparent film but {im.file_format} {im.color_mode} drops alpha",
            safe=False,
        )
    ]


def c_output_format(ctx):
    r = ctx.scene.render
    n = ctx.scene.frame_end - ctx.scene.frame_start + 1
    if r.image_settings.file_format == "FFMPEG" and n > 50:
        return [
            _iss(
                "OUTPUT_FORMAT",
                "warn",
                "scene",
                f"movie output for {n} frames: no resume; render a sequence",
            )
        ]
    return []


def c_frame_range(ctx):
    sc = ctx.scene
    out = []
    rng = animation_range(sc)
    r = sc.render
    if r.frame_map_old != r.frame_map_new:
        out.append(f"time remap {r.frame_map_old}:{r.frame_map_new}")
    if rng is not None and (sc.frame_start > rng[0] or sc.frame_end < rng[1]):
        out.append(f"range {sc.frame_start}-{sc.frame_end} vs anim {rng[0]}-{rng[1]}")
    if sc.frame_start == 0 and rng is not None and rng[0] >= 1:
        out.append("range starts at 0")
    if not out:
        return []
    return [_iss("FRAME_RANGE", "warn", "scene", "; ".join(out), safe=False)]


def c_fps(ctx):
    if ctx.expected_fps is None:
        return []
    sc = ctx.scene
    fps = sc.render.fps / sc.render.fps_base
    if abs(fps - float(ctx.expected_fps)) > 1e-3:
        return [
            _iss(
                "FPS_MISMATCH",
                "error",
                "scene",
                f"scene {fps:g} fps, motion {float(ctx.expected_fps):g} fps; "
                "resample engine-side",
                fix=False,
                safe=False,
                value=fps,
                limit=float(ctx.expected_fps),
            )
        ]
    return []


def c_motion_blur(ctx):
    on = ctx.scene.render.use_motion_blur
    want = bool(ctx.want_motion_blur) if ctx.final else False
    if on == want:
        return []
    return [
        _iss(
            "MOTION_BLUR_DEFAULT",
            "info",
            "scene",
            f"motion blur {'on' if on else 'off'}, shot wants {'on' if want else 'off'}",
        )
    ]


def c_dof(ctx):
    from . import shotcheck

    cam = ctx.scene.camera
    if cam is None or not cam.data.dof.use_dof or ctx.subject is None:
        return []
    sh = ctx.shot()
    s = sh["summary"] if sh else {}
    coc = s.get("coc_px_max")
    if cam.data.dof.focus_object is None or (coc is not None and coc > shotcheck.COC_FAIL_PX):
        # distance check per R7 plus the CoC test of R5 §3.2 #8
        pts = shotcheck.subject_points(ctx.subject, ctx.scene, ctx.scene.frame_current, cap=50)
        import numpy as np

        cw = np.array(cam.matrix_world)
        eye = pts[int(np.argmax(pts[:, 2]))] if len(pts) else cw[:3, 3]
        d = float(abs(np.dot(eye - cw[:3, 3], -cw[:3, 2])))
        fd = shotcheck.focus_distance(cam, cw[:3, 3])
        if abs(fd - d) > 0.2 * d or (coc is not None and coc > shotcheck.COC_FAIL_PX):
            return [
                _iss(
                    "DOF_UNFOCUSED",
                    "error",
                    cam.name,
                    f"focus at {fd:.1f}m, subject at {d:.1f}m (blur {coc or 0:.0f}px)",
                    value=fd,
                    limit=d,
                )
            ]
    return []


def c_persistent(ctx):
    sc = ctx.scene
    if not ctx.final or not _cycles(ctx) or sc.frame_end <= sc.frame_start:
        return []
    if sc.render.use_persistent_data:
        return []
    return [_iss("PERSISTENT_DATA", "info", "scene", "animation render without persistent data")]


def c_simplify(ctx):
    if not ctx.final or not ctx.scene.render.use_simplify:
        return []
    return [_iss("SIMPLIFY_LEFT_ON", "warn", "scene", "simplify is on for a final render")]


def c_res_percent(ctx):
    p = ctx.scene.render.resolution_percentage
    if not ctx.final or p == 100:
        return []
    return [
        _iss(
            "RES_PERCENT",
            "warn",
            "scene",
            f"resolution at {p}% for a final render",
            value=p,
            limit=100,
        )
    ]


def c_missing_files(ctx):
    miss = missing_images()
    libs = [lib for lib in bpy.data.libraries if not os.path.exists(bpy.path.abspath(lib.filepath))]
    if not miss and not libs:
        return []
    names = [i.name for i, _ in miss] + [lib.name for lib in libs]
    return [
        _iss(
            "MISSING_FILES",
            "error",
            ",".join(names[:3])[:40],
            f"{len(names)} missing file(s): renders pink/black",
            safe=False,
        )
    ]


def c_abs_paths(ctx):
    bad = [
        i.name
        for i in bpy.data.images
        if i.filepath
        and not i.filepath.startswith("//")
        and i.source in {"FILE", "SEQUENCE", "MOVIE"}
        and i.packed_file is None
        and i.users
    ]
    bad += [lib.name for lib in bpy.data.libraries if not lib.filepath.startswith("//")]
    if not bad:
        return []
    return [
        _iss(
            "ABS_PATHS",
            "info",
            ",".join(bad[:3])[:40],
            f"{len(bad)} absolute path(s) break relocation",
            fix=bool(bpy.data.filepath),
            safe=True,
        )
    ]


def c_scale(ctx):
    out = []
    sc = ctx.scene
    if abs(sc.unit_settings.scale_length - 1.0) > 1e-6:
        out.append(
            _iss(
                "SCALE_0_01",
                "warn",
                "scene",
                f"unit scale_length {sc.unit_settings.scale_length:g}",
                fix=False,
                safe=False,
            )
        )
    for ob in sc.objects:
        skinned = ob.type == "MESH" and any(m.type == "ARMATURE" for m in ob.modifiers)
        if ob.type != "ARMATURE" and not skinned:
            continue
        s = ob.scale
        if any(abs(abs(c) - 1.0) > 1e-3 for c in s):
            out.append(
                _iss(
                    "SCALE_0_01",
                    "warn",
                    ob.name,
                    f"{ob.type.lower()} scale {s[0]:g},{s[1]:g},{s[2]:g} (FBX cm?)",
                    fix=False,
                    safe=False,
                )
            )
    return out


def c_units_physics(ctx):
    sc = ctx.scene
    if sc.rigidbody_world is None or abs(sc.unit_settings.scale_length - 1.0) < 1e-6:
        return []
    return [
        _iss(
            "UNITS_SCALED_PHYSICS",
            "warn",
            "scene",
            "rigid bodies with scale_length != 1",
            fix=False,
            safe=False,
        )
    ]


def c_rot_mode(ctx):
    out = []
    for ob in ctx.scene.objects:
        if ob.type == "ARMATURE":
            mm = rotation_mode_mismatches(ob)
            if mm:
                out.append(
                    _iss(
                        "ROT_MODE_MISMATCH",
                        "error",
                        ob.name,
                        f"{len(mm)} bone(s) keyed in wrong rotation mode ({mm[0][0]})",
                        fix_id=f"ROT_MODE_MISMATCH:{ob.name}",
                    )
                )
    return out


def c_rest(ctx):
    return [
        _iss(
            "REST_POSITION_ON",
            "error",
            ob.name,
            "armature in Rest Position: no pose",
            fix_id=f"REST_POSITION_ON:{ob.name}",
        )
        for ob in ctx.scene.objects
        if ob.type == "ARMATURE" and ob.data.pose_position == "REST"
    ]


_ROT_CONSTRAINTS = {
    "IK",
    "COPY_ROTATION",
    "TRACK_TO",
    "DAMPED_TRACK",
    "LOCKED_TRACK",
    "COPY_TRANSFORMS",
    "CHILD_OF",
    "ARMATURE",
    "STRETCH_TO",
    "SPLINE_IK",
}


def c_ik_fights(ctx):
    out = []
    for ob in ctx.scene.objects:
        if ob.type != "ARMATURE" or ob.animation_data is None:
            continue
        keyed = set()
        ad = ob.animation_data
        acts = ([ad.action] if ad.action else []) + [
            s.action for t in ad.nla_tracks for s in t.strips if s.action
        ]
        for a in acts:
            for fc in iter_fcurves(a):
                if fc.data_path.startswith('pose.bones["') and "rotation" in fc.data_path:
                    keyed.add(fc.data_path[12 : fc.data_path.index('"]')])
        fights = []
        for pb in ob.pose.bones:
            if pb.name in keyed and any(
                c.enabled if hasattr(c, "enabled") else not c.mute
                for c in pb.constraints
                if c.type in _ROT_CONSTRAINTS and c.influence > 0
            ):
                fights.append(pb.name)
        # IK on a child chain overrides keys up the chain too
        for pb in ob.pose.bones:
            for c in pb.constraints:
                if c.type == "IK" and c.influence > 0 and not getattr(c, "mute", False):
                    p, n = pb, c.chain_count or 255
                    while p is not None and n > 0:
                        if p.name in keyed and p.name not in fights:
                            fights.append(p.name)
                        p, n = p.parent, n - 1
        if fights:
            out.append(
                _iss(
                    "IK_FIGHTS_KEYS",
                    "warn",
                    ob.name,
                    f"constraints override keys on {len(fights)} bone(s) ({fights[0]})",
                    fix=False,
                    safe=False,
                )
            )
    return out


def c_nla(ctx):
    out = []
    for ob in ctx.scene.objects:
        ad = ob.animation_data
        if ad is None or not len(ad.nla_tracks):
            continue
        has_strips = any(len(t.strips) for t in ad.nla_tracks)
        if not has_strips:
            continue
        if not ad.use_nla:
            out.append("NLA disabled")
        elif ad.action is not None and not getattr(ad, "use_tweak_mode", False):
            out.append(f"action '{ad.action.name}' overrides NLA")
        elif all(t.mute for t in ad.nla_tracks):
            out.append("all NLA tracks muted")
        if out:
            return [
                _iss(
                    "NLA_ACTIVE_OVERRIDES",
                    "warn",
                    ob.name,
                    f"{out[0]} on {ob.name}",
                    fix=False,
                    safe=False,
                )
            ]
    return []


def c_rb_cache(ctx):
    rbw = ctx.scene.rigidbody_world
    if rbw is None or not rbw.enabled or rbw.collection is None or not len(rbw.collection.objects):
        return []
    baked = rbw.point_cache.is_baked
    out = []
    if not baked:
        out.append(
            _iss(
                "RB_CACHE_NOT_BAKED",
                "warn",
                "scene",
                "rigid-body sim not baked: re-simulates per render process",
                safe=False,
            )
        )
    else:
        keyed = [
            o.name
            for o in rbw.collection.objects
            if o.rigid_body
            and o.rigid_body.type == "ACTIVE"
            and not o.rigid_body.kinematic
            and o.animation_data
            and (o.animation_data.action or len(o.animation_data.nla_tracks))
        ]
        if keyed:
            out.append(
                _iss(
                    "RB_CACHE_BAKED_CONFLICT",
                    "warn",
                    keyed[0],
                    "baked sim and keyed transforms both drive objects",
                    fix=False,
                    safe=False,
                )
            )
    return out


def c_modifier_order(ctx):
    out = []
    for ob in ctx.scene.objects:
        if ob.type != "MESH":
            continue
        types = [m.type for m in ob.modifiers if m.show_render]
        if "ARMATURE" in types and any(
            t in types[: types.index("ARMATURE")] for t in ("SUBSURF", "MULTIRES")
        ):
            out.append(
                _iss(
                    "MODIFIER_ORDER",
                    "warn",
                    ob.name,
                    "subdivision before armature: slow, wrong deformation",
                    fix=False,
                    safe=False,
                )
            )
        for m in ob.modifiers:
            if (
                m.type == "SUBSURF"
                and m.show_render
                and m.render_levels >= 3
                and len(ob.data.vertices) > 10000
            ):
                out.append(
                    _iss(
                        "SUBDIV_RENDER_HIGH",
                        "info",
                        ob.name,
                        f"render subdivision {m.render_levels} on "
                        f"{len(ob.data.vertices)} verts",
                        fix=False,
                        safe=False,
                    )
                )
    return out


def c_scripted_drivers(ctx):
    n, first = 0, None
    for coll in (
        bpy.data.objects,
        bpy.data.armatures,
        bpy.data.meshes,
        bpy.data.shape_keys,
        bpy.data.materials,
    ):
        for idb in coll:
            ad = getattr(idb, "animation_data", None)
            if ad is None:
                continue
            for fc in ad.drivers:
                d = fc.driver
                if d.type == "SCRIPTED" and not getattr(d, "is_simple_expression", False):
                    n += 1
                    first = first or idb.name
    if n and not _autoexec_enabled():
        return [
            _iss(
                "SCRIPTED_DRIVERS",
                "warn",
                first,
                f"{n} Python driver(s) stay static without autoexec",
                fix=False,
                safe=False,
            )
        ]
    return []


def _autoexec_enabled():
    try:
        return bool(bpy.context.preferences.filepaths.use_scripts_auto_execute)
    except AttributeError:
        return False


def c_addon_dep(ctx):
    import addon_utils

    out = []
    for arm in bpy.data.armatures:
        if arm.users and "rig_id" in arm.keys():
            enabled = addon_utils.check("rigify")[1]
            if not enabled:
                out.append(
                    _iss(
                        "ADDON_DEPENDENCY",
                        "info",
                        arm.name,
                        "Rigify rig: start worker with --addons rigify for rig UI",
                        fix=False,
                        safe=False,
                    )
                )
    return out


def c_eevee_glass(ctx):
    if ctx.scene.render.engine not in _eevee_ids():
        return []
    mats = glass_materials_without_refraction()
    if not mats:
        return []
    return [
        _iss(
            "EEVEE_GLASS_BLACK",
            "warn",
            mats[0].name,
            f"{len(mats)} glass material(s) without refraction render black",
            safe=False,
        )
    ]


def c_headless_eevee(ctx):
    from . import devices

    if ctx.scene.render.engine not in _eevee_ids():
        return []
    win = sys.platform.startswith("win") and bpy.app.background
    gl = devices.gpu_backend_info()
    if win or gl.get("software") or gl.get("error"):
        why = "headless Windows" if win else (gl.get("renderer") or "no GPU context")[:28]
        safe = ctx.preset in ("proof", "preview")
        return [
            _iss(
                "HEADLESS_EEVEE_SOFTWARE",
                "error" if gl.get("error") else "warn",
                "scene",
                f"EEVEE on {why}: very slow; use Cycles",
                safe=safe,
                fix=True,
            )
        ]
    return []


def c_no_light(ctx):
    n, emissive, world = light_budget(ctx.scene)
    if n == 0 and emissive == 0 and world < 1e-4:
        d = _iss(
            "NO_LIGHT_SOURCES",
            "error",
            "scene",
            "no enabled light, emitter or world light: black frame",
            fix_id="lighting.apply",
            safe=False,
        )
        d["fix_args"] = {"rig": "studio_soft"}
        return [d]
    return []


def c_proof_findings(ctx):
    """EXPOSURE and BLACK_FRAME from the last ``render.proof`` (if any, same camera)."""
    from . import exposure

    return exposure.issues_from_last_proof(ctx.scene)


CHECKS = [
    ("DEV_CPU_SILENT", c_dev_cpu_silent),
    ("DENOISE_CPU", c_denoise_cpu),
    ("DENOISE_OFF", c_denoise_off),
    ("SAMPLES_ABSURD", c_samples),
    ("NO_CAMERA", c_no_camera),
    ("CAM_NOT_FRAMING", c_framing),
    ("CAM_OCCLUDED", c_occluded),
    ("CLIP_PLANES", c_clip),
    ("COLOR_VIEW_STANDARD", c_view_transform),
    ("FILM_TRANSPARENT", c_film_transparent),
    ("OUTPUT_FORMAT", c_output_format),
    ("FRAME_RANGE", c_frame_range),
    ("FPS_MISMATCH", c_fps),
    ("MOTION_BLUR_DEFAULT", c_motion_blur),
    ("DOF_UNFOCUSED", c_dof),
    ("PERSISTENT_DATA", c_persistent),
    ("SIMPLIFY_LEFT_ON", c_simplify),
    ("RES_PERCENT", c_res_percent),
    ("MISSING_FILES", c_missing_files),
    ("ABS_PATHS", c_abs_paths),
    ("SCALE_0_01", c_scale),
    ("UNITS_SCALED_PHYSICS", c_units_physics),
    ("ROT_MODE_MISMATCH", c_rot_mode),
    ("REST_POSITION_ON", c_rest),
    ("IK_FIGHTS_KEYS", c_ik_fights),
    ("NLA_ACTIVE_OVERRIDES", c_nla),
    ("RB_CACHE", c_rb_cache),
    ("MODIFIER_ORDER", c_modifier_order),
    ("SCRIPTED_DRIVERS", c_scripted_drivers),
    ("ADDON_DEPENDENCY", c_addon_dep),
    ("EEVEE_GLASS_BLACK", c_eevee_glass),
    ("HEADLESS_EEVEE_SOFTWARE", c_headless_eevee),
    ("NO_LIGHT_SOURCES", c_no_light),
    ("PROOF_FINDINGS", c_proof_findings),
]
# Not implemented (need data a headless worker does not have; see docs/world/knowhow.md):
# GPU_SHARED_WITH_VIEWPORT (interactive add-on heartbeat), FILE_OPEN_ELSEWHERE (save.py).

_CAMERA_CHECKS = {"CAM_NOT_FRAMING", "CAM_OCCLUDED", "CLIP_PLANES", "DOF_UNFOCUSED"}


def run_checks(ctx):
    f0 = ctx.scene.frame_current
    try:
        return _run_checks(ctx)
    finally:
        if ctx.scene.frame_current != f0:
            ctx.scene.frame_set(f0)


def _run_checks(ctx):
    issues = []
    want = set(ctx.checks) if ctx.checks else None
    for cid, fn in CHECKS:
        if (
            want is not None
            and cid not in want
            and not (cid == "RB_CACHE" and want & {"RB_CACHE_NOT_BAKED", "RB_CACHE_BAKED_CONFLICT"})
            and not (cid == "PROOF_FINDINGS" and want & {"EXPOSURE", "BLACK_FRAME"})
        ):
            continue
        try:
            issues.extend(fn(ctx))
        except Exception as e:  # one broken check must not hide the others
            issues.append(
                {
                    "id": "CHECK_FAILED",
                    "severity": "info",
                    "subject": cid,
                    "msg": f"{cid}: {type(e).__name__}: {e}"[:80],
                    "safe": False,
                }
            )
    order = {"error": 0, "warn": 1, "info": 2}
    issues.sort(key=lambda i: (order.get(i["severity"], 3), i["id"]))
    return issues


def score(issues):
    return max(0, 100 - sum(SEV_WEIGHT.get(i["severity"], 0) for i in issues))


def cmd_run(args):
    ctx = make_context(args)
    _LAST["args"] = {k: v for k, v in args.items()}
    f0 = ctx.scene.frame_current
    try:
        issues = run_checks(ctx)
    finally:
        ctx.scene.frame_set(f0)
    out = {
        "preset": ctx.preset,
        "subject": ctx.subject.spec if ctx.subject else None,
        "issues": issues,
        "score": score(issues),
        "n_safe_fixes": sum(1 for i in issues if i.get("fix_id") and i["safe"]),
    }
    if ctx.subject is None:
        out["warnings"] = [{"code": "NO_SUBJECT", "msg": "framing checks skipped: no subject"}]
    return out


COMMANDS = {"preflight.run": cmd_run}
