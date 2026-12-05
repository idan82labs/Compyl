# SPDX-License-Identifier: GPL-3.0-or-later
"""Auto-framing (R7 §10.2): ``camera.push {shot:{subject, size, angle, lens_mm?, side?}}``.

Creates a new camera ``FORMA_cam`` (never edits a user camera), makes it the scene
camera and records everything in the know-how ledger, so ``preflight.revert`` restores
the previous camera exactly.

Method (deterministic, no render):
1. Sample subject points over the shot's frame range (mesh vertices + bones).
2. Shot size -> the span from the top of the head down to a body level (feet / hips /
   chest / chin, from named bones or default proportions) must fill a fixed share of the
   frame height (wide 50 %, others 85 %), with headroom above the head.
3. Direction: the subject's facing (-Y of the object) rotated by ``side``; pitch by angle
   (eye 0 deg, low -18 deg, high +25 deg). Distance and aim height are solved by fixed-point
   iteration on the camera's own projection matrix.
4. A subject whose centroid moves more than 15 % of its height gets a tracking camera
   (location keys every frame, constant orientation, smoothed path) with lead room
   (subject at x = 0.42 of the width when moving right, 0.58 when moving left).
5. Occlusion (ray casts to subject points) and camera-inside-geometry are validated; if
   blocked, the azimuth orbits in 15 deg steps (up to +-90 deg) and the clearest view wins.
6. Clip planes are set from the subject depth and the visible set extent.
"""

import math

import bpy
import numpy as np
from mathutils import Matrix, Vector

from . import shotcheck
from .fixes import KnowhowError, Push, latest_push, revert

# side: which side of the subject the camera sees ("left" = the subject's own left)
SIDES = {
    "front": 0.0,
    "three_quarter_left": 35.0,
    "three_quarter_right": -35.0,
    "left": 90.0,
    "right": -90.0,
    "back": 180.0,
}
ANGLES = {"eye": 0.0, "low": -18.0, "high": 25.0}
ORBIT = (0, 15, -15, 30, -30, 45, -45, 60, -60, 75, -75, 90, -90)
OCC_ACCEPT = 0.10
LEAD_X = 0.42


# --------------------------------------------------------------------------------------
# compat helpers (version-dependent access; move to compat.py at merge)
# --------------------------------------------------------------------------------------


def _new_camera(scene, name, lens):
    cd = bpy.data.cameras.new(name)
    cd.lens = lens
    cd.sensor_fit = "AUTO"
    ob = bpy.data.objects.new(name, cd)
    scene.collection.objects.link(ob)
    return ob


def _key_location(ob, frame):
    ob.keyframe_insert("location", frame=frame)


def _set_linear(ob):
    """Linear interpolation on our own camera's location keys (layered or legacy)."""
    from .preflight import iter_fcurves

    ad = ob.animation_data
    if ad is None or ad.action is None:
        return
    for fc in iter_fcurves(ad.action):
        for kp in fc.keyframe_points:
            kp.interpolation = "LINEAR"


# --------------------------------------------------------------------------------------
# Solver
# --------------------------------------------------------------------------------------


def _facing_xy(subj):
    ob = subj.armature or subj.objects[0]
    f = ob.matrix_world.to_3x3() @ Vector((0, -1, 0))
    v = np.array([f.x, f.y])
    n = np.linalg.norm(v)
    return v / n if n > 1e-6 else np.array([0.0, -1.0])


def _rot2(v, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def _look_matrix(pos, u):
    """World matrix of a camera at ``pos`` looking along -u, world Z up, no roll."""
    q = Vector((-u[0], -u[1], -u[2])).to_track_quat("-Z", "Y")
    m = q.to_matrix().to_4x4()
    m.translation = Vector(pos)
    return np.array(m)


def _smooth(path, win=9):
    if len(path) < 3:
        return path
    k = min(win, len(path) | 1)
    pad = k // 2
    p = np.pad(path, ((pad, pad), (0, 0)), mode="edge")
    ker = np.ones(k) / k
    return np.stack([np.convolve(p[:, i], ker, mode="valid") for i in range(path.shape[1])], 1)


class Sample:
    def __init__(self, frame, pts):
        self.frame = frame
        self.pts = pts
        self.c = pts.mean(axis=0)
        self.top = float(pts[:, 2].max())
        self.bot = float(pts[:, 2].min())


def solve(scene, subj, cam_ob, samples, size, angle_deg, az_xy, tracking, H, cut, path_xy):
    """Returns dict(D, aim_z, lead_shift, el, per-frame camera matrices for samples)."""
    cfg = shotcheck.SHOT_SIZES[size]
    target, headroom = cfg["frac"], cfg["headroom"]
    dg = bpy.context.evaluated_depsgraph_get()
    P = shotcheck._projection(cam_ob, dg, scene)
    el = math.radians(angle_deg)
    top0 = max(s.top for s in samples)
    floor = min(s.bot for s in samples)
    aim_z = top0 - 0.5 * cut * H
    D = 3.0 * H
    lead = 0.0
    vel = path_xy[-1] - path_xy[0] if len(path_xy) > 1 else np.zeros(2)
    for _outer in range(4):
        for _ in range(30):
            u = np.array([math.cos(el) * az_xy[0], math.cos(el) * az_xy[1], math.sin(el)])
            right = np.array([-u[1], u[0], 0.0])  # camera +X = cross(-u, Z)
            right /= max(np.linalg.norm(right), 1e-9)
            fr_top, fr_cut, xs_c, ys_top, x_ext = [], [], [], [], []
            mats = []
            for i, s in enumerate(samples):
                axy = path_xy[i] if tracking else path_xy.mean(axis=0)
                A = np.array([axy[0], axy[1], aim_z]) + right * lead
                M = _look_matrix(A + D * u, u)
                mats.append(M)
                scr = shotcheck.project(s.pts, M, P)
                cutp = np.array([[s.c[0], s.c[1], s.top - cut * H]])
                yc = shotcheck.project(cutp, M, P)[0, 1]
                yt = float(scr[:, 1].max())
                fr_top.append(yt)
                fr_cut.append(yc)
                ys_top.append(yt)
                xs_c.append(float(scr[:, 0].mean()))
                keep = s.pts[:, 2] >= s.top - cut * H - 1e-6
                if keep.any():
                    x_ext.append((float(scr[keep, 0].min()), float(scr[keep, 0].max())))
            frac = max(t - c for t, c in zip(fr_top, fr_cut, strict=True))
            if frac <= 1e-6:
                D *= 0.5
                continue
            newD = D * frac / target
            err_top = (1.0 - headroom) - max(ys_top)
            dz = err_top * 2.0 * D / P[1][1]
            dlead = 0.0
            if tracking and np.linalg.norm(vel) > 1e-6:
                sgn = 1.0 if float(np.dot(np.r_[vel, 0.0], right)) > 0 else -1.0
                want_x = LEAD_X if sgn > 0 else 1.0 - LEAD_X
                dlead = (float(np.mean(xs_c)) - want_x) * 2.0 * D / P[0][0]
            aim_z -= dz * 0.9  # head too low in frame -> aim lower
            lead += dlead * 0.9
            conv = abs(newD - D) < 1e-4 * D and abs(dz) < 1e-4 * H and abs(dlead) < 1e-4 * H
            D = newD
            if conv:
                break
        # horizontal containment for whole-body sizes
        widen = 1.0
        if x_ext:
            lo = min(a for a, _ in x_ext)
            hi = max(b for _, b in x_ext)
            margin = 0.03
            need = (
                max((0.5 - lo) / (0.5 - margin), (hi - 0.5) / (0.5 - margin), 1.0)
                if size in ("wide", "full")
                else 1.0
            )
            widen = need
        cam_z = aim_z + D * math.sin(el)
        low_bad = el < 0 and cam_z < floor + 0.08 * H
        if widen > 1.0005:
            target = target / widen
        elif low_bad:
            el = math.asin(max(-0.99, min(0.0, (floor + 0.08 * H - aim_z) / D)))
        else:
            break
    return {
        "D": D,
        "aim_z": aim_z,
        "lead": lead,
        "el": el,
        "mats": mats,
        "P": P,
        "frac": frac,
        "target": target,
    }


def _occlusion(scene, subj, samples, mats, n_frames=6):
    idx = np.linspace(0, len(samples) - 1, min(n_frames, len(samples))).astype(int)
    occ, inside = 0.0, None
    for i in sorted(set(idx.tolist())):
        s = samples[i]
        scene.frame_set(s.frame)
        dg = bpy.context.evaluated_depsgraph_get()
        pos = mats[i][:3, 3]
        o, _n = shotcheck.occlusion_fraction(scene, dg, pos, s.pts, subj.names)
        occ = max(occ, o)
        ins, name = shotcheck.inside_geometry(scene, dg, pos, exclude=subj.names)
        if ins:
            inside = name
    return occ, inside


def push_camera(args):
    scene = bpy.context.scene
    shot = args.get("shot")
    if not isinstance(shot, dict):
        raise KnowhowError("BAD_ARGS", "camera.push needs shot:{subject,size,angle}")
    spec = shot.get("subject") or shotcheck.auto_subject(scene)
    if not spec:
        raise KnowhowError("SUBJECT_REQUIRED", "shot.subject is required")
    size = shot.get("size", "medium")
    if size not in shotcheck.SHOT_SIZES:
        raise KnowhowError("BAD_ARGS", "size must be wide|full|medium|close|ecu")
    angle = shot.get("angle", "eye")
    angle_deg = ANGLES.get(angle) if isinstance(angle, str) else float(angle)
    if angle_deg is None:
        raise KnowhowError("BAD_ARGS", "angle must be eye|low|high or degrees")
    side = shot.get("side", "front")
    side_deg = SIDES.get(side) if isinstance(side, str) else float(side)
    if side_deg is None:
        raise KnowhowError("BAD_ARGS", f"side must be one of {', '.join(SIDES)} or degrees")
    lens = float(shot.get("lens_mm") or shotcheck.SHOT_SIZES[size]["lens"])
    subj = shotcheck.Subject(spec)
    f0 = scene.frame_current
    warnings = []

    replaced = None
    prev = latest_push("camera", scene)
    if prev is not None and args.get("replace_previous", True):
        cam_prev = bpy.data.objects.get(prev["meta"].get("camera", ""))
        if cam_prev is not None and scene.camera == cam_prev:
            _d, w = revert(prev["push_id"], scene)
            replaced = prev["push_id"]
            warnings += w

    push = Push("camera", {"subject": spec, "size": size})
    try:
        frames_all = list(range(scene.frame_start, scene.frame_end + 1))
        if args.get("frames") not in (None, "auto"):
            frames_all = shotcheck.frames_from_spec(scene, args["frames"], cap=10**6)
        sample_frames = shotcheck.frames_from_spec(scene, frames_all, cap=24)
        samples = [
            Sample(f, shotcheck.subject_points(subj, scene, f, cap=300)) for f in sample_frames
        ]
        if any(len(s.pts) == 0 for s in samples):
            raise KnowhowError("SUBJECT_NO_GEOMETRY", "subject has no points to frame")
        H = max(s.top - s.bot for s in samples)
        lv, lv_src = shotcheck.body_levels(subj, samples[0].pts)
        cut = shotcheck.cut_fraction(size, lv)
        cxy = np.array([[s.c[0], s.c[1]] for s in samples])
        extent = float(np.max(np.linalg.norm(cxy - cxy[0], axis=1)))
        tracking = extent > 0.15 * H and len(frames_all) > 1
        path = _smooth(cxy, 5) if tracking else cxy
        facing = _facing_xy(subj)

        cam = _new_camera(scene, "FORMA_cam", lens)
        push.created(cam)
        push.created(cam.data)
        push.meta["camera"] = cam.name

        tried = []
        best = None
        for off in ORBIT:
            az = _rot2(facing, side_deg + off)
            sol = solve(scene, subj, cam, samples, size, angle_deg, az, tracking, H, cut, path)
            occ, inside = _occlusion(scene, subj, samples, sol["mats"])
            tried.append({"azimuth_offset": off, "occlusion": round(occ, 3), "inside": inside})
            key = (inside is not None, occ, abs(off))
            if best is None or key < best[0]:
                best = (key, off, az, sol, occ, inside)
            if occ <= OCC_ACCEPT and inside is None:
                break
            if not args.get("orbit", True):
                break
        _key, off, az, sol, occ, inside = best
        if off != 0:
            warnings.append({"code": "ORBITED", "msg": f"orbited {off:+d} deg to clear view"})
        if occ > OCC_ACCEPT:
            warnings.append(
                {"code": "STILL_OCCLUDED", "msg": f"best view still {occ:.0%} occluded"}
            )

        # ---- write the camera ----
        el = sol["el"]
        u = np.array([math.cos(el) * az[0], math.cos(el) * az[1], math.sin(el)])
        M0 = Matrix(sol["mats"][0].tolist())
        cam.matrix_world = M0
        if tracking:
            # aim path for every frame, smoothed; constant orientation
            right = np.array(sol["mats"][0])[:3, 0]
            allc = []
            for f in frames_all:
                p = shotcheck.subject_points(subj, scene, f, cap=120)
                allc.append(p.mean(axis=0)[:2])
            win = {"wide": 9, "full": 9, "medium": 7, "close": 5, "ecu": 3}[size]
            allp = _smooth(np.array(allc), win)
            for f, axy in zip(frames_all, allp, strict=True):
                A = np.array([axy[0], axy[1], sol["aim_z"]]) + right * sol["lead"]
                cam.location = Vector((A + sol["D"] * u).tolist())
                _key_location(cam, f)
            _set_linear(cam)
            if cam.animation_data and cam.animation_data.action:
                push.created(cam.animation_data.action)
        # clip planes from depth and set extent
        scene.frame_set(frames_all[0])
        near = float("inf")
        for i, s in enumerate(samples):
            scr = shotcheck.project(s.pts, sol["mats"][i], sol["P"])
            near = min(near, float(scr[:, 2].min()))
        cam.data.clip_start = max(0.001, min(0.1, 0.01 * near))
        dg = bpy.context.evaluated_depsgraph_get()
        cam.data.clip_end = max(100.0, 2.0 * shotcheck.visible_extent(scene, cam, dg))
        push.set(scene, "camera", cam)

        # ---- validate over the whole range ----
        chk_frames = shotcheck.frames_from_spec(scene, frames_all, cap=48)
        rep = shotcheck.check_shot(scene, cam, subj, chk_frames, size)
        fr_frac = []
        for f in chk_frames[:: max(1, len(chk_frames) // 12)]:
            pts = shotcheck.subject_points(subj, scene, f, cap=300)
            dg = bpy.context.evaluated_depsgraph_get()
            cw = np.array(cam.evaluated_get(dg).matrix_world)
            P = shotcheck._projection(cam, dg, scene)
            top = float(shotcheck.project(pts, cw, P)[:, 1].max())
            c = pts.mean(axis=0)
            yc = shotcheck.project(np.array([[c[0], c[1], pts[:, 2].max() - cut * H]]), cw, P)[0, 1]
            fr_frac.append(top - yc)
    except Exception:
        # leave nothing half-made behind
        from .fixes import _undo

        for op in reversed(push.ops):
            _undo(op, [])
        scene.frame_set(f0)
        raise
    pid = push.commit()
    scene.frame_set(f0)
    s = rep["summary"]
    return {
        "push_id": pid,
        "camera": cam.name,
        "replaced": replaced,
        "lens_mm": lens,
        "distance_m": round(sol["D"], 3),
        "azimuth_offset_deg": off,
        "elevation_deg": round(math.degrees(el), 2),
        "tracking": tracking,
        "levels_from": lv_src,
        "subject_height_m": round(H, 3),
        "framing": {
            "size_target": size,
            "size_class": s["size_class"],
            "span_frac_target": round(sol["target"], 3),
            "span_frac": [round(min(fr_frac), 3), round(max(fr_frac), 3)],
            "coverage": round(s["coverage_min"] or 0.0, 4),
            "in_frame_min": round(s["in_frame_min"] or 0.0, 4),
            "occluded": round(s["occlusion_max"] or 0.0, 3),
            "issues": [i["id"] for i in rep["issues"]],
        },
        "orbit_tried": tried,
        "clip": [round(cam.data.clip_start, 4), round(cam.data.clip_end, 1)],
        "warnings": warnings,
    }


COMMANDS = {"camera.push": push_camera}
