# SPDX-License-Identifier: GPL-3.0-or-later
"""Proof and final renders.

``render.proof {frames:"auto"|spec, preset:"proof", out, subject?, width?, samples?,
apply_exposure?}`` renders low-resolution proof frames with temporary settings (the scene
is left exactly as it was, except the exposure when ``apply_exposure`` is true, which is a
revertible push), writes PNGs and a labelled contact sheet, and returns exposure,
clipping, black-frame, coverage and occlusion metrics plus the device actually used.

Engine for proofs: EEVEE where a real GPU exists, Cycles low-spp otherwise (on software
GL, EEVEE costs ~60 s per frame; R6).

``render.final {frames, preset, out, container:"png_seq"|"exr_seq"|"mp4", budget_s?}``
renders a frame sequence in-process with resume (existing frames are skipped), per-frame
timing in ``<out>/forma_job.json``; with ``budget_s`` it returns after that many seconds
so the worker stays responsive, and the next ``render.final`` with the same ``out``
resumes. mp4 is encoded from the PNG sequence with ffmpeg at the end, when ffmpeg exists.
``job.status {job_id | out}`` reads the job file.
"""

import hashlib
import json
import os
import shutil
import subprocess
import time

import bpy
import numpy as np

from . import devices, exposure, presets, shotcheck
from .fixes import KnowhowError, Push, _undo

_JOBS = {}


# --------------------------------------------------------------------------------------
# compat helpers (version-dependent access; move to compat.py at merge)
# --------------------------------------------------------------------------------------


def out_dir(path, what="out"):
    """Resolve an output directory. Inside the bridge worker this goes through the job
    jail (realpath prefix check); imported directly it is just made absolute."""
    if not isinstance(path, str) or not path:
        raise KnowhowError("BAD_ARGS", f"{what} (directory path) is required")
    from .core import CTX

    if CTX.jail is not None:
        # Inside the worker: the jail is installed before any command is dispatched.
        real = CTX.jail.write_path(path, what)
    else:
        # Module imported directly (unit tests): no worker, no jail.
        real = os.path.realpath(path)
    os.makedirs(real, exist_ok=True)
    return real


def _register_artifact(path, kind):
    from .core import CTX

    if CTX.jail is not None:
        CTX.artifact(path, kind)


def _render_still(scene):
    bpy.ops.render.render(write_still=False, scene=scene.name)


def _save_result(scene, path, fmt, depth, push):
    """Save the Render Result with temporary image settings recorded in ``push``."""
    presets.set_output(
        push,
        scene,
        fmt,
        depth,
        "ZIP" if fmt == "OPEN_EXR" else None,
        "RGBA" if fmt == "OPEN_EXR" else "RGB",
    )
    bpy.data.images["Render Result"].save_render(filepath=path, scene=scene)


def _temp_restore(push):
    for op in reversed(push.ops):
        _undo(op, [])


# --------------------------------------------------------------------------------------
# Proof
# --------------------------------------------------------------------------------------


def auto_frames(scene, n=6):
    a, b = scene.frame_start, scene.frame_end
    if b <= a:
        return [a]
    return sorted({int(round(x)) for x in np.linspace(a, b, min(n, b - a + 1))})


def proof(args):
    scene = bpy.context.scene
    cam = scene.camera
    if cam is None:
        raise KnowhowError("NO_CAMERA", "no active camera: run preflight.fix or camera.push")
    out = out_dir(args.get("out"))
    fr = args.get("frames", "auto")
    frames = auto_frames(scene) if fr == "auto" else shotcheck.frames_from_spec(scene, fr, cap=24)
    spec = args.get("subject") or shotcheck.auto_subject(scene)
    subj = shotcheck.Subject(spec) if spec else None
    width = int(min(max(int(args.get("width", 320)), 64), 640))
    samples = int(args.get("samples", 16))
    tag = args.get("tag", "proof")
    f0 = scene.frame_current
    tmp = Push("temp")
    tiles, labels, per = [], [], []
    try:
        # temporary proof settings (colour management is left as the final will see it)
        presets.apply("proof", scene, push=tmp, include_color=False, include_output=False)
        pct = max(1, min(100, int(round(100.0 * width / max(1, scene.render.resolution_x)))))
        tmp.set(scene, "render.resolution_percentage", pct)
        if scene.render.engine == "CYCLES":
            tmp.set(scene, "cycles.samples", samples)
            if args.get("seed") is not None:
                tmp.set(scene, "cycles.seed", int(args["seed"]))
            if scene.cycles.device == "GPU" and devices.device_used(scene)["device"] == "CPU":
                tmp.set(scene, "cycles.device", "CPU")
        w = scene.render.resolution_x * pct // 100
        h = scene.render.resolution_y * pct // 100
        used = devices.device_used(scene)
        t_all = time.perf_counter()
        for f in frames:
            scene.frame_set(f)
            t0 = time.perf_counter()
            _render_still(scene)
            dt = time.perf_counter() - t0
            exr = os.path.join(out, f"{tag}_{f:04d}.exr")
            _save_result(scene, exr, "OPEN_EXR", "32", tmp)
            lin = exposure.read_image(exr)
            hh, ww = lin.shape[:2]
            mask = (
                exposure.subject_mask(scene, cam, subj, ww, hh)
                if subj
                else np.zeros((hh, ww), bool)
            )
            lm = exposure.linear_metrics(lin, mask)
            m = {"frame": f, "seconds": round(dt, 3), **lm}
            if subj is not None:
                fm, _pts, _scr = shotcheck.frame_metrics(scene, cam, subj, f)
                m["coverage"] = fm["coverage"]
                m["in_frame"] = fm["in_frame"]
                m["occlusion"] = fm.get("occlusion")
            m["_mask"] = mask
            m["_exr"] = exr
            per.append(m)
        L_all = exposure.combine_L([p["L_subject"] for p in per])
        ev_suggest = exposure.ev_for(L_all)
        applied = None
        if args.get("apply_exposure") and ev_suggest is not None:
            ep = Push("exposure", {"L_subject": L_all})
            old = scene.view_settings.exposure
            ep.set(scene, "view_settings.exposure", round(ev_suggest, 3))
            applied = {"push_id": ep.commit(), "old": old, "new": scene.view_settings.exposure}
        black, clip_max, clip_subj_max = [], 0.0, 0.0
        # display-referred PNGs: the scene's output format decides what save_render writes
        presets.set_output(tmp, scene, "PNG", "8", None, "RGB")
        for p in per:
            png = p["_exr"][:-4] + ".png"
            exposure.save_display_png(p["_exr"], png, scene)
            disp = exposure.read_image(png)
            dm = exposure.display_metrics(disp, p["_mask"])
            p.update(dm)
            p["black"] = exposure.is_black(p, dm, scene.view_settings.exposure)
            if p["black"]:
                black.append(p["frame"])
            clip_max = max(clip_max, dm["clipped_pct"])
            if dm["clipped_subject_pct"] is not None:
                clip_subj_max = max(clip_subj_max, dm["clipped_subject_pct"])
            tiles.append(disp[::-1])
            Le = (p["L_subject"] or 0) * 2**scene.view_settings.exposure
            labels.append(
                f"F{p['frame']} K{Le:.2f} C{dm['clipped_pct']:.1f}%"
                + (" BLACK" if p["black"] else "")
            )
            p["png"] = png
            if not args.get("keep_exr", False):
                os.remove(p["_exr"])
        sheet = exposure.contact_sheet(tiles, labels, os.path.join(out, f"{tag}_sheet.png"))
        total = time.perf_counter() - t_all
    finally:
        _temp_restore(tmp)
        scene.frame_set(f0)
    rec = {
        "camera": cam.name,
        "subject": spec,
        "frames": frames,
        "L_subject": L_all,
        "black_frames": black,
        "clipped_pct_max": clip_max,
        "exposure_at_render": scene.view_settings.exposure if applied is None else applied["old"],
        "exposure_display": scene.view_settings.exposure,
    }
    exposure.store_last(scene, rec)
    Le = None if L_all is None else L_all * 2**scene.view_settings.exposure
    for p in per:
        p.pop("_mask", None)
        p.pop("_exr", None)
    images = [p["png"] for p in per]
    for i in images:
        _register_artifact(i, "image/png")
    if sheet:
        _register_artifact(sheet, "image/png")
    covs = [p["coverage"] for p in per if p.get("coverage") is not None]
    occs = [p["occlusion"] for p in per if p.get("occlusion") is not None]
    warnings = []
    if subj is None:
        warnings.append({"code": "NO_SUBJECT", "msg": "no subject: luminance is whole-frame"})
    if L_all is None and subj is not None:
        warnings.append({"code": "SUBJECT_NOT_VISIBLE", "msg": "subject not in any proof frame"})
    return {
        "images": images,
        "contact_sheet": sheet,
        "resolution": [w, h],
        "engine": used["engine"],
        "device_used": used,
        "seconds_total": round(total, 2),
        "metrics": {
            "subject_key": None if Le is None else round(Le, 4),
            "subject_L_linear": None if L_all is None else round(L_all, 5),
            "exposure": scene.view_settings.exposure,
            "exposure_ev_suggest": None if ev_suggest is None else round(ev_suggest, 3),
            "exposure_ok": None if Le is None else bool(exposure.KEY / 2 <= Le <= exposure.KEY * 2),
            "clipped_pct": round(clip_max, 3),
            "clipped_subject_pct": round(clip_subj_max, 3),
            "black_frames": black,
            "subject_coverage": None if not covs else round(min(covs), 4),
            "subject_occluded": None if not occs else round(max(occs), 3),
        },
        "exposure_applied": applied,
        "per_frame": [
            {
                k: (round(v, 4) if isinstance(v, float) else v)
                for k, v in p.items()
                if k
                in (
                    "frame",
                    "seconds",
                    "L_subject",
                    "clipped_pct",
                    "black",
                    "coverage",
                    "occlusion",
                    "display_mean",
                    "mask_frac",
                )
            }
            for p in per
        ],
        "warnings": warnings,
    }


# --------------------------------------------------------------------------------------
# Final
# --------------------------------------------------------------------------------------


def _job_id(out):
    return "job-" + hashlib.sha256(out.encode()).hexdigest()[:12]


def _write_job(path, job):
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(job, fh, indent=1, sort_keys=True)
    os.replace(tmp, path)


def _status_view(job):
    pf = job.get("per_frame_s", {})
    times = list(pf.values())
    left = job["frames_total"] - job["frames_done"]
    mean = float(np.mean(times)) if times else None
    return {
        "job_id": job["job_id"],
        "state": job["state"],
        "frames_done": job["frames_done"],
        "frames_total": job["frames_total"],
        "frames_skipped_existing": job.get("skipped", 0),
        "per_frame_s": None if mean is None else round(mean, 3),
        "last_frame_s": round(times[-1], 3) if times else None,
        "eta_s": None if mean is None else round(mean * left, 1),
        "device_used": job.get("device_used"),
        "errors": job.get("errors", [])[-5:],
        "outputs": job.get("outputs", {}),
        "out": job["out"],
    }


def _frames_final(scene, spec):
    if spec in (None, "all", "dirty"):
        return list(range(scene.frame_start, scene.frame_end + 1))
    return shotcheck.frames_from_spec(scene, spec, cap=10**6)


def final(args):
    scene = bpy.context.scene
    if scene.camera is None:
        raise KnowhowError("NO_CAMERA", "no active camera")
    out = out_dir(args.get("out"))
    container = args.get("container", "png_seq")
    if container not in ("png_seq", "exr_seq", "mp4"):
        raise KnowhowError("BAD_ARGS", "container must be png_seq|exr_seq|mp4")
    preset = args.get("preset", "final_cycles")
    if preset not in ("final_cycles", "final_eevee"):
        raise KnowhowError("BAD_ARGS", "preset must be final_cycles|final_eevee")
    jpath = os.path.join(out, "forma_job.json")
    job = None
    if os.path.exists(jpath):
        with open(jpath) as fh:
            job = json.load(fh)
    frames = _frames_final(scene, args.get("frames", "all"))
    warnings = []
    if args.get("frames") == "dirty":
        warnings.append(
            {"code": "DIRTY_UNTRACKED", "msg": "no dirty-range tracking here: rendering all frames"}
        )
    if job is None or job.get("frames") != frames or job.get("container") != container:
        push = Push("final_setup", {"preset": preset, "out": out})
        presets.apply(preset, scene, push=push, include_output=False)
        if scene.render.engine == "CYCLES":
            rep = devices.select(push=push, scenes=[scene], probe=True)
            warnings += rep.get("warnings", [])
        job = {
            "job_id": _job_id(out),
            "out": out,
            "frames": frames,
            "container": container,
            "preset": preset,
            "state": "running",
            "frames_total": len(frames),
            "frames_done": 0,
            "per_frame_s": {},
            "errors": [],
            "skipped": 0,
            "setup_push_id": push.commit(),
            "settings_changed": len(push.changes),
        }
    job["device_used"] = devices.device_used(scene)
    job["state"] = "running"
    _JOBS[job["job_id"]] = out
    ext = "exr" if container == "exr_seq" else "png"
    budget = args.get("budget_s")
    t_start = time.perf_counter()
    f0 = scene.frame_current
    tmp = Push("temp")
    done = set(int(k) for k in job["per_frame_s"])
    rendered_now = 0  # always make progress: at least one frame per call
    try:
        for f in frames:
            path = os.path.join(out, f"frame_{f:04d}.{ext}")
            if os.path.exists(path) and os.path.getsize(path) > 0:
                if f not in done:
                    job["skipped"] += 1
                    done.add(f)
                continue
            if (
                budget is not None
                and rendered_now
                and time.perf_counter() - t_start > float(budget)
            ):
                job["state"] = "paused"
                break
            scene.frame_set(f)
            t0 = time.perf_counter()
            try:
                _render_still(scene)
                if ext == "exr":
                    _save_result(scene, path, "OPEN_EXR", "16", tmp)
                else:
                    _save_result(scene, path, "PNG", "8", tmp)
            except Exception as e:
                job["errors"].append({"frame": f, "error": f"{type(e).__name__}: {e}"[:160]})
                continue
            job["per_frame_s"][str(f)] = round(time.perf_counter() - t0, 3)
            rendered_now += 1
            done.add(f)
            job["frames_done"] = len(done)
            _write_job(jpath, job)
        job["frames_done"] = len(done)
        if job["state"] == "running":
            job["state"] = "done" if not job["errors"] else "done_with_errors"
            if container == "mp4" and len(done) == len(frames):
                job["outputs"] = _encode_mp4(scene, out, frames)
                if not job["outputs"].get("mp4"):
                    warnings.append(
                        {"code": "ENCODE_SKIPPED", "msg": job["outputs"].get("reason", "?")[:80]}
                    )
    finally:
        _temp_restore(tmp)
        scene.frame_set(f0)
        _write_job(jpath, job)
    rep = _status_view(job)
    rep["setup_push_id"] = job.get("setup_push_id")
    rep["warnings"] = warnings
    return rep


def _encode_mp4(scene, out, frames):
    ff = shutil.which("ffmpeg")
    if ff is None:
        return {"mp4": None, "reason": "ffmpeg not found; PNG sequence kept"}
    fps = scene.render.fps / scene.render.fps_base
    mp4 = os.path.join(out, "video.mp4")
    contiguous = frames == list(range(frames[0], frames[-1] + 1))
    if contiguous:
        cmd = [
            ff,
            "-y",
            "-loglevel",
            "error",
            "-framerate",
            f"{fps:g}",
            "-start_number",
            str(frames[0]),
            "-i",
            os.path.join(out, "frame_%04d.png"),
        ]
    else:
        lst = os.path.join(out, "frames.txt")
        with open(lst, "w") as fh:
            for f in frames:
                fh.write(f"file 'frame_{f:04d}.png'\nduration {1.0 / fps:.6f}\n")
        cmd = [ff, "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", lst]
    cmd += [
        "-c:v",
        "libx264",
        "-pix_fmt",
        "yuv420p",
        "-crf",
        "18",
        "-vf",
        "pad=ceil(iw/2)*2:ceil(ih/2)*2",
        mp4,
    ]
    try:
        r = subprocess.run(cmd, capture_output=True, timeout=3600)
    except (OSError, subprocess.TimeoutExpired) as e:
        return {"mp4": None, "reason": f"ffmpeg failed: {type(e).__name__}"}
    if r.returncode != 0 or not os.path.exists(mp4):
        return {"mp4": None, "reason": r.stderr.decode("utf-8", "replace")[-160:]}
    _register_artifact(mp4, "video/mp4")
    return {"mp4": mp4, "bytes": os.path.getsize(mp4)}


def status(args):
    out = args.get("out")
    if out is None:
        jid = args.get("job_id")
        out = _JOBS.get(jid)
        if out is None:
            raise KnowhowError("UNKNOWN_JOB", f"unknown job {jid!r}; pass out:")
    else:
        out = out_dir(out)
    jpath = os.path.join(out, "forma_job.json")
    if not os.path.exists(jpath):
        raise KnowhowError("UNKNOWN_JOB", "no forma_job.json in out")
    with open(jpath) as fh:
        return _status_view(json.load(fh))


COMMANDS = {"render.proof": proof, "render.final": final, "job.status": status}
