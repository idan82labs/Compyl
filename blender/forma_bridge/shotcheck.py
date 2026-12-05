# SPDX-License-Identifier: GPL-3.0-or-later
"""Render-free shot checks (R5 §3.2) and the subject geometry shared by auto-framing,
lighting and proof metering.

Everything here reads evaluated scene data only: projection uses the camera's own
projection matrix (``Object.calc_matrix_camera``), occlusion uses ``Scene.ray_cast``.
No render is needed.

Command: ``shot.check {camera?, subject, frames?}``.
"""

import math

import bpy
import numpy as np
from mathutils import Vector

# Thresholds (R5 §3.2; [E] = engineering encodings, tune per show)
OCCL_WARN, OCCL_FAIL = 0.25, 0.60  # occluded fraction of sampled subject points
INFRAME_WARN = 0.95
HEADROOM_MAX = 0.25
ROLL_WARN_DEG = 1.0
SPEED_WARN_FRAC = 0.05  # of image width per frame, motion blur off
BLUR_WARN_FRAC = 0.03
COC_FAIL_PX = 2.0

# Shot-size conventions. ``cut``: fraction of subject height, measured from the top, that
# must be in frame; ``frac``: share of frame height that span should occupy.
SHOT_SIZES = {
    "wide": {"cut": 1.00, "frac": 0.50, "headroom": 0.20, "lens": 35.0},
    "full": {"cut": 1.00, "frac": 0.85, "headroom": 0.07, "lens": 50.0},
    "medium": {"cut": None, "frac": 0.85, "headroom": 0.07, "lens": 50.0},  # hips
    "close": {"cut": None, "frac": 0.85, "headroom": 0.06, "lens": 85.0},  # chest
    "ecu": {"cut": None, "frac": 0.85, "headroom": 0.03, "lens": 100.0},  # chin
}
# Default body proportions (fraction from the top of the head) when no named bone exists.
DEFAULT_LEVELS = {"hips": 0.48, "shoulders": 0.18, "chin": 0.12}


# --------------------------------------------------------------------------------------
# compat helpers (version-dependent access; move to compat.py at merge)
# --------------------------------------------------------------------------------------


def _depsgraph():
    return bpy.context.evaluated_depsgraph_get()


def _ray_cast(scene, dg, origin, direction, distance):
    """Scene.ray_cast takes a depsgraph since 2.91; returns (hit, loc, normal, obj)."""
    r = scene.ray_cast(dg, Vector(origin), Vector(direction), distance=distance)
    return r[0], r[1], r[2], r[4]


def _projection(cam_ob, dg, scene):
    r = scene.render
    return np.array(
        cam_ob.calc_matrix_camera(
            dg,
            x=r.resolution_x,
            y=r.resolution_y,
            scale_x=r.pixel_aspect_x,
            scale_y=r.pixel_aspect_y,
        )
    )


# --------------------------------------------------------------------------------------
# Subject
# --------------------------------------------------------------------------------------


class Subject:
    """What the shot is about: an armature (plus the meshes it deforms), a mesh/other
    object, or a collection."""

    def __init__(self, spec):
        self.spec = spec
        self.armature = None
        self.objects = []
        ob = bpy.data.objects.get(spec) if isinstance(spec, str) else None
        if isinstance(spec, str) and spec.startswith("collection:"):
            ob = None
            coll = bpy.data.collections.get(spec[len("collection:") :])
            if coll is None:
                raise _err("SUBJECT_NOT_FOUND", f"no collection {spec[11:]!r}")
            self._from_collection(coll)
        elif ob is not None:
            if ob.type == "ARMATURE":
                self.armature = ob
                self.objects = [ob] + bound_meshes(ob)
            else:
                self.objects = [ob] + [c for c in ob.children_recursive if c.type == "MESH"]
        else:
            coll = bpy.data.collections.get(spec) if isinstance(spec, str) else None
            if coll is None:
                raise _err("SUBJECT_NOT_FOUND", f"no object or collection {spec!r}")
            self._from_collection(coll)
        self.names = {o.name for o in self.objects}
        self.kind = (
            "armature"
            if self.armature
            else (
                "collection"
                if len(self.objects) > 1
                and self.armature is None
                and bpy.data.objects.get(spec) is None
                else "object"
            )
        )
        if not any(
            o.type in ("MESH", "ARMATURE", "CURVE", "SURFACE", "META", "FONT") for o in self.objects
        ):
            raise _err("SUBJECT_NO_GEOMETRY", f"subject {spec!r} has no geometry")

    def _from_collection(self, coll):
        obs = list(coll.all_objects)
        arms = [o for o in obs if o.type == "ARMATURE"]
        if len(arms) == 1:
            self.armature = arms[0]
        self.objects = [o for o in obs if o.type in ("MESH", "ARMATURE")]


def _err(code, msg):
    from .fixes import KnowhowError

    return KnowhowError(code, msg)


def bound_meshes(arm):
    out = []
    for o in bpy.data.objects:
        if o.type != "MESH":
            continue
        if any(m.type == "ARMATURE" and m.object == arm for m in o.modifiers) or (o.parent == arm):
            out.append(o)
    return out


def auto_subject(scene):
    """Best guess when the caller named none: the only armature, else the largest mesh
    that is not a floor-like slab. Returns a name or None."""
    arms = [o for o in scene.objects if o.type == "ARMATURE" and not o.hide_render]
    if len(arms) == 1:
        return arms[0].name
    best, score = None, 0.0
    for o in scene.objects:
        if o.type != "MESH" or o.hide_render:
            continue
        dims = o.dimensions
        if min(dims) < 1e-6 or dims.z < 0.05 * max(dims.x, dims.y):
            continue  # flat slab: floor / wall-like
        s = dims.x * dims.y * dims.z
        if s > score:
            best, score = o.name, s
    return best


def _mesh_points(ob, dg, cap):
    ev = ob.evaluated_get(dg)
    try:
        me = ev.to_mesh()
    except RuntimeError:
        return np.zeros((0, 3))
    try:
        n = len(me.vertices)
        if n == 0:
            return np.zeros((0, 3))
        co = np.empty(n * 3, np.float64)
        me.vertices.foreach_get("co", co)
        co = co.reshape(-1, 3)
    finally:
        ev.to_mesh_clear()
    if n > cap:
        co = co[np.linspace(0, n - 1, cap).astype(int)]
    m = np.array(ev.matrix_world)
    return co @ m[:3, :3].T + m[:3, 3]


def _bone_points(arm):
    m = np.array(arm.matrix_world)
    pts = []
    for pb in arm.pose.bones:
        pts.append(pb.head)
        pts.append(pb.tail)
    p = np.array(pts, dtype=np.float64).reshape(-1, 3)
    return p @ m[:3, :3].T + m[:3, 3]


def subject_points(subj, scene, frame, cap=400, dg=None):
    """World-space points on the subject at ``frame`` (sets the scene frame)."""
    if scene.frame_current != frame:
        scene.frame_set(frame)
    dg = dg or _depsgraph()
    chunks = []
    for o in subj.objects:
        if o.type == "MESH":
            chunks.append(_mesh_points(o, dg, cap))
        elif o.type == "ARMATURE":
            chunks.append(_bone_points(o))
    pts = np.concatenate([c for c in chunks if len(c)] or [np.zeros((0, 3))])
    return pts


def _bone_level(arm, words):
    """World z of the head of the first pose bone whose name contains one of ``words``."""
    m = arm.matrix_world
    for w in words:
        for pb in arm.pose.bones:
            if w in pb.name.lower():
                return (m @ pb.head).z
    return None


def body_levels(subj, pts):
    """Fractions from the top for hips / shoulders / chin, from named bones when the
    subject is an armature, else default human proportions."""
    top, bot = float(pts[:, 2].max()), float(pts[:, 2].min())
    h = max(top - bot, 1e-6)
    lv = dict(DEFAULT_LEVELS)
    src = "proportions"
    if subj.armature is not None:
        a = subj.armature
        z_hips = _bone_level(a, ("hips", "pelvis", "spine"))
        z_sh = _bone_level(a, ("upper_arm", "upperarm", "shoulder", "clavicle", "arm"))
        z_head = _bone_level(a, ("head",))
        if z_hips is not None:
            lv["hips"] = (top - z_hips) / h
            src = "bones"
        if z_sh is not None:
            lv["shoulders"] = (top - z_sh) / h
        if z_head is not None:
            lv["chin"] = (top - z_head) / h
    for k, v in lv.items():
        lv[k] = float(min(max(v, 0.03), 0.97))
    return lv, src


def cut_fraction(size, levels):
    s = SHOT_SIZES[size]
    if s["cut"] is not None:
        return s["cut"]
    if size == "medium":
        return min(levels["hips"] + 0.05, 1.0)
    if size == "close":
        return min(levels["shoulders"] + 0.12, 1.0)
    return min(levels["chin"] + 0.01, 1.0)


def focus_target(subj):
    """(object, bone_name or None) to focus on: the head bone for armatures."""
    if subj.armature is not None:
        for pb in subj.armature.pose.bones:
            if "head" in pb.name.lower():
                return subj.armature, pb.name
        return subj.armature, None
    return subj.objects[0], None


# --------------------------------------------------------------------------------------
# Projection and per-frame metrics
# --------------------------------------------------------------------------------------


def project(points, cam_world, proj):
    """World points -> (x, y, depth) in normalised frame coords (0..1, y up) like
    ``world_to_camera_view``. ``cam_world`` is the camera's 4x4 world matrix."""
    if len(points) == 0:
        return np.zeros((0, 3))
    view = np.linalg.inv(np.asarray(cam_world))
    ph = np.c_[points, np.ones(len(points))]
    pc = ph @ view.T
    clip = pc @ np.asarray(proj).T
    w = clip[:, 3:4]
    w = np.where(np.abs(w) < 1e-12, 1e-12, w)
    ndc = clip[:, :3] / w
    out = np.empty((len(points), 3))
    out[:, 0] = (ndc[:, 0] + 1) * 0.5
    out[:, 1] = (ndc[:, 1] + 1) * 0.5
    out[:, 2] = -pc[:, 2]  # depth along view axis
    return out


def hull_area(xy):
    """Area of the 2-D convex hull (monotone chain)."""
    p = np.unique(np.round(xy, 9), axis=0)
    if len(p) < 3:
        return 0.0
    p = p[np.lexsort((p[:, 1], p[:, 0]))]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for q in p:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], q) <= 0:
            lower.pop()
        lower.append(q)
    for q in p[::-1]:
        while len(upper) >= 2 and cross(upper[-2], upper[-1], q) <= 0:
            upper.pop()
        upper.append(q)
    h = np.array(lower[:-1] + upper[:-1])
    x, y = h[:, 0], h[:, 1]
    return 0.5 * abs(np.dot(x, np.roll(y, 1)) - np.dot(y, np.roll(x, 1)))


def occlusion_fraction(scene, dg, cam_pos, pts, subject_names, n=24):
    """Fraction of up to ``n`` subject points whose line of sight from the camera is
    blocked by geometry that is not the subject."""
    if len(pts) == 0:
        return 0.0, 0
    idx = np.linspace(0, len(pts) - 1, min(n, len(pts))).astype(int)
    blocked = 0
    cam = np.asarray(cam_pos, dtype=np.float64)
    for p in pts[idx]:
        d = p - cam
        dist = float(np.linalg.norm(d))
        if dist < 1e-6:
            continue
        lim = dist - max(0.02, 0.005 * dist)
        if lim <= 0:
            continue
        hit, _loc, _nrm, obj = _ray_cast(scene, dg, cam, d / dist, lim)
        if hit and obj is not None and obj.name not in subject_names:
            blocked += 1
    return blocked / len(idx), len(idx)


def inside_geometry(scene, dg, pos, exclude=()):
    """True when ``pos`` lies inside a closed mesh: rays in 6 directions mostly hit back
    faces. Returns (inside, object_name)."""
    back, hits, name = 0, 0, None
    for d in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)):
        hit, _loc, nrm, obj = _ray_cast(scene, dg, pos, d, 1e4)
        if not hit or (obj is not None and obj.name in exclude):
            continue
        hits += 1
        if Vector(nrm).dot(Vector(d)) > 0:
            back += 1
            name = obj.name if obj is not None else None
    return (back >= 4, name)


def frame_metrics(
    scene, cam_ob, subj, frame, dg=None, proj=None, cam_world=None, with_occlusion=True
):
    pts = subject_points(subj, scene, frame)
    dg = dg or _depsgraph()
    cam_ev = cam_ob.evaluated_get(dg)
    cw = np.array(cam_world if cam_world is not None else cam_ev.matrix_world)
    pr = proj if proj is not None else _projection(cam_ob, dg, scene)
    scr = project(pts, cw, pr)
    m = _metrics_from_projection(scr, pts, subj)
    m["frame"] = frame
    m["centroid"] = pts.mean(axis=0).tolist() if len(pts) else [0, 0, 0]
    if with_occlusion:
        vis = (
            (scr[:, 2] > 0)
            & (scr[:, 0] >= 0)
            & (scr[:, 0] <= 1)
            & (scr[:, 1] >= 0)
            & (scr[:, 1] <= 1)
        )
        occ, n = occlusion_fraction(scene, dg, cw[:3, 3], pts[vis], subj.names)
        m["occlusion"] = occ if n else None
    return m, pts, scr


def _metrics_from_projection(scr, pts, subj):
    if len(scr) == 0:
        return {"in_frame": 0.0, "coverage": 0.0, "centre_in": False}
    front = scr[:, 2] > 0
    inside = front & (scr[:, 0] >= 0) & (scr[:, 0] <= 1) & (scr[:, 1] >= 0) & (scr[:, 1] <= 1)
    xy = np.clip(scr[front][:, :2], 0, 1) if front.any() else np.zeros((0, 2))
    cov = hull_area(xy) if len(xy) >= 3 else 0.0
    # composition anchor (R5 §3.2 #1-2): the head for characters, the centroid for props
    anchor = front.copy()
    if subj.armature is not None:
        top_z, bot_z = pts[:, 2].max(), pts[:, 2].min()
        head = (top_z - pts[:, 2]) <= 0.12 * max(top_z - bot_z, 1e-6)
        if (head & front).any():
            anchor = head & front
    c = scr[anchor][:, :2].mean(axis=0) if anchor.any() else np.array([-1.0, -1.0])
    top_i = int(np.argmax(pts[:, 2]))
    lv, _ = body_levels(subj, pts)
    return {
        "in_frame": float(inside.mean()),
        "coverage": float(cov),
        "centre": [float(c[0]), float(c[1])],
        "centre_in": bool(0 <= c[0] <= 1 and 0 <= c[1] <= 1),
        "top_y": float(scr[top_i, 1]) if scr[top_i, 2] > 0 else None,
        "depth_min": float(scr[:, 2].min()),
        "depth_max": float(scr[:, 2].max()),
        "size_class": classify_size(scr, pts, lv),
        "headroom": float(1.0 - scr[top_i, 1]) if scr[top_i, 2] > 0 else None,
    }


def classify_size(scr, pts, levels):
    """Shot size from the lowest in-frame body level (Christie 2008 classes mapped onto
    wide|full|medium|close|ecu)."""
    top, bot = pts[:, 2].max(), pts[:, 2].min()
    h = max(top - bot, 1e-6)
    t = (top - pts[:, 2]) / h
    vis = (
        (scr[:, 2] > 0) & (scr[:, 0] >= 0) & (scr[:, 0] <= 1) & (scr[:, 1] >= 0) & (scr[:, 1] <= 1)
    )
    if not vis.any():
        return "none"
    if vis.all() or t[vis].max() > 0.95:
        span = scr[vis, 1].max() - scr[vis, 1].min()
        return "wide" if span < 0.65 else "full"
    lowest = t[vis].max()
    if lowest >= levels["hips"]:
        return "medium"
    if lowest >= levels["shoulders"] + 0.04:
        return "close"
    return "ecu"


def camera_roll_deg(cam_world):
    m = np.asarray(cam_world)
    right = m[:3, 0] / max(np.linalg.norm(m[:3, 0]), 1e-12)
    return math.degrees(math.asin(max(-1.0, min(1.0, float(right[2])))))


def focus_distance(cam_ob, cam_pos):
    """Effective focus distance: to the focus object (or its bone) when set."""
    dof = cam_ob.data.dof
    fo = dof.focus_object
    if fo is None:
        return float(dof.focus_distance)
    p = fo.matrix_world.translation
    sub = getattr(dof, "focus_subtarget", "")
    if sub and fo.type == "ARMATURE" and sub in fo.pose.bones:
        p = fo.matrix_world @ fo.pose.bones[sub].head
    # Blender focuses on the distance along the view axis
    fwd = -np.asarray(cam_ob.matrix_world)[:3, 2]
    return float(abs(np.dot(np.asarray(p) - np.asarray(cam_pos), fwd)))


def coc_px(cam_data, scene, dist, focus_dist):
    """Thin-lens circle of confusion of a point at ``dist`` in pixels at final res."""
    dof = cam_data.dof
    f = cam_data.lens / 1000.0
    n = max(dof.aperture_fstop, 1e-3)
    s = max(focus_dist, 1e-4)
    a = f / n
    coc = a * f * abs(s - dist) / max(dist * (s - f), 1e-9)
    r = scene.render
    sensor = cam_data.sensor_width / 1000.0
    w = r.resolution_x if cam_data.sensor_fit != "VERTICAL" else r.resolution_y
    if cam_data.sensor_fit == "VERTICAL":
        sensor = cam_data.sensor_height / 1000.0
    return coc / sensor * w


def frames_from_spec(scene, spec, cap=48):
    a, b = scene.frame_start, scene.frame_end
    if spec in (None, "auto", "all"):
        fr = list(range(a, b + 1))
    elif isinstance(spec, list):
        fr = [int(x) for x in spec]
    elif isinstance(spec, str):
        fr = []
        for part in spec.split(","):
            part = part.strip()
            step = 1
            if "x" in part:
                part, st = part.split("x")
                step = max(1, int(st))
            if "-" in part[1:]:
                i = part.index("-", 1)
                lo, hi = int(part[:i]), int(part[i + 1 :])
                fr.extend(range(lo, hi + 1, step))
            elif part:
                fr.append(int(part))
    else:
        raise _err("BAD_ARGS", "frames must be 'auto', 'a-b[xN]', or a list")
    fr = sorted(set(fr))
    if len(fr) > cap:
        idx = np.linspace(0, len(fr) - 1, cap).round().astype(int)
        fr = sorted({fr[i] for i in idx})
    return fr


def clip_recommendation(scene, cam_ob, subj, frames):
    """Return {start, end, max_start, min_end} or None, from the subject depth range and
    the farthest visible renderable bounding-box corner over ``frames``."""
    if not frames:
        frames = [scene.frame_current]
    near, far = float("inf"), 0.0
    for f in frames[:: max(1, len(frames) // 8)]:
        pts = subject_points(subj, scene, f, cap=200)
        dg = _depsgraph()
        cw = np.array(cam_ob.evaluated_get(dg).matrix_world)
        scr = project(pts, cw, _projection(cam_ob, dg, scene))
        if len(scr):
            near = min(near, float(scr[:, 2].min()))
        far = max(far, visible_extent(scene, cam_ob, dg))
    if not math.isfinite(near) or near <= 0:
        return None
    start = max(0.001, min(0.1, 0.01 * near))
    return {"start": start, "max_start": 0.5 * near, "end": max(2.0 * far, 100.0), "min_end": far}


def visible_extent(scene, cam_ob, dg):
    """Distance to the farthest bounding-box corner of renderable objects that projects
    inside the frame (sideways extent is ignored)."""
    cw = np.array(cam_ob.evaluated_get(dg).matrix_world)
    pr = _projection(cam_ob, dg, scene)
    far = 0.0
    for o in scene.objects:
        if o.type not in ("MESH", "CURVE", "SURFACE", "META", "FONT") or o.hide_render:
            continue
        ev = o.evaluated_get(dg)
        mw = np.array(ev.matrix_world)
        bb = np.array([list(c) for c in ev.bound_box])
        corners = bb @ mw[:3, :3].T + mw[:3, 3]
        # sample the box densely enough that a big floor's in-view part counts
        g = np.linspace(0, 1, 5)
        lo, hi = bb.min(axis=0), bb.max(axis=0)
        grid = np.array(
            [
                [
                    lo[0] + (hi[0] - lo[0]) * a,
                    lo[1] + (hi[1] - lo[1]) * b,
                    lo[2] + (hi[2] - lo[2]) * c,
                ]
                for a in g
                for b in g
                for c in (0, 1)
            ]
        )
        pts = np.vstack([corners, grid @ mw[:3, :3].T + mw[:3, 3]])
        scr = project(pts, cw, pr)
        ok = (
            (scr[:, 2] > 0)
            & (scr[:, 0] >= -0.05)
            & (scr[:, 0] <= 1.05)
            & (scr[:, 1] >= -0.05)
            & (scr[:, 1] <= 1.05)
        )
        if ok.any():
            far = max(far, float(scr[ok, 2].max()))
    return far


# --------------------------------------------------------------------------------------
# Shot check
# --------------------------------------------------------------------------------------


def check_shot(scene, cam_ob, subj, frames, intent_size=None):
    dg = _depsgraph()
    proj = _projection(cam_ob, dg, scene)
    per = []
    issues = []
    prev_scr_c = None
    W = scene.render.resolution_x
    mb = scene.render.use_motion_blur
    shutter = scene.render.motion_blur_shutter if mb else 0.0
    cd = cam_ob.data
    near_hits = []
    for f in frames:
        m, pts, scr = frame_metrics(scene, cam_ob, subj, f, proj=proj)
        dg = _depsgraph()
        cw = np.array(cam_ob.evaluated_get(dg).matrix_world)
        m["roll_deg"] = camera_roll_deg(cw)
        inside, inside_obj = inside_geometry(scene, dg, cw[:3, 3], exclude=subj.names)
        m["cam_inside"] = inside_obj if inside else None
        if cd.type != "ORTHO" and len(scr):
            if m["depth_min"] < cd.clip_start:
                near_hits.append(f)
            m["clip_ok"] = bool(m["depth_min"] >= cd.clip_start and m["depth_max"] <= cd.clip_end)
        c = np.array(m["centre"])
        if prev_scr_c is not None:
            spd = float(np.linalg.norm(c - prev_scr_c)) * W
            m["speed_px"] = spd
            m["blur_px"] = spd * shutter
            m["moving_dir_x"] = float(np.sign(c[0] - prev_scr_c[0]))
        prev_scr_c = c
        if cd.dof.use_dof:
            eye = pts[np.argmax(pts[:, 2])] if len(pts) else cw[:3, 3]
            d = float(abs(np.dot(eye - cw[:3, 3], -cw[:3, 2])))
            cpx = coc_px(cd, scene, d, focus_distance(cam_ob, cw[:3, 3]))
            m["focus_m"] = focus_distance(cam_ob, cw[:3, 3])
            m["subject_m"] = d
            m["coc_px"] = cpx
        per.append(m)

    # ---- aggregate ----
    def worst(key, fn=min):
        vals = [(p[key], p["frame"]) for p in per if p.get(key) is not None]
        return fn(vals) if vals else (None, None)

    cov_min, cov_f = worst("coverage")
    inf_min, inf_f = worst("in_frame")
    occ_max, occ_f = worst("occlusion", max)
    sizes = [p["size_class"] for p in per]
    size_mode = max(set(sizes), key=sizes.count) if sizes else None
    summary = {
        "frames_checked": len(per),
        "coverage_min": cov_min,
        "coverage_mean": float(np.mean([p["coverage"] for p in per])) if per else None,
        "in_frame_min": inf_min,
        "occlusion_max": occ_max,
        "size_class": size_mode,
        "headroom": [
            min((p["headroom"] for p in per if p.get("headroom") is not None), default=None),
            max((p["headroom"] for p in per if p.get("headroom") is not None), default=None),
        ],
        "roll_deg": per[0]["roll_deg"] if per else None,
        "speed_px_max": max((p.get("speed_px", 0.0) for p in per), default=0.0),
    }

    def add(id_, sev, msg, frames_=None, value=None, limit=None):
        issues.append(
            {
                "id": id_,
                "severity": sev,
                "msg": msg[:80],
                "frames": frames_,
                "value": value,
                "limit": limit,
            }
        )

    out_frames = [p["frame"] for p in per if not p["centre_in"]]
    if out_frames:
        add("SUBJECT_CENTRE_OUT", "error", "subject centre outside frame", _ranges(out_frames))
    tight = intent_size in ("close", "ecu")
    if (
        inf_min is not None
        and inf_min < INFRAME_WARN
        and not tight
        and size_mode not in ("medium", "close", "ecu")
    ):
        add(
            "SUBJECT_CROPPED",
            "warn",
            f"only {inf_min:.0%} of subject in frame",
            _ranges([p["frame"] for p in per if p["in_frame"] < INFRAME_WARN]),
            inf_min,
            INFRAME_WARN,
        )
    if intent_size and size_mode != intent_size:
        add("SHOT_SIZE", "warn", f"shot reads as {size_mode}, intent {intent_size}")
    if occ_max is not None and occ_max > OCCL_WARN:
        sev = "error" if occ_max > OCCL_FAIL else "warn"
        add(
            "SUBJECT_OCCLUDED",
            sev,
            f"subject {occ_max:.0%} occluded",
            _ranges([p["frame"] for p in per if (p.get("occlusion") or 0) > OCCL_WARN]),
            occ_max,
            OCCL_WARN,
        )
    hr = [p for p in per if p.get("headroom") is not None]
    if hr and size_mode in ("wide", "full", "medium"):
        cut = [p["frame"] for p in hr if p["headroom"] < 0]
        if cut:
            add("HEADROOM_CUT", "warn", "top of head cropped", _ranges(cut))
    if hr and size_mode in ("medium", "close"):
        big = [p["frame"] for p in hr if p["headroom"] > HEADROOM_MAX]
        if big:
            add("HEADROOM_LARGE", "warn", "too much headroom", _ranges(big))
    lead_bad = [
        p["frame"]
        for p in per
        if p.get("moving_dir_x")
        and p.get("speed_px", 0) > 0.002 * W
        and (
            (p["moving_dir_x"] > 0 and p["centre"][0] > 0.55)
            or (p["moving_dir_x"] < 0 and p["centre"][0] < 0.45)
        )
    ]
    if lead_bad and len(lead_bad) > len(per) // 2:
        add("LEAD_ROOM", "warn", "subject leads into the near frame edge", _ranges(lead_bad))
    cam_in = [p["frame"] for p in per if p.get("cam_inside")]
    if cam_in:
        add(
            "CAM_INSIDE_GEOMETRY",
            "error",
            f"camera inside {per[[p['frame'] for p in per].index(cam_in[0])]['cam_inside']}",
            _ranges(cam_in),
        )
    if near_hits:
        add(
            "NEAR_CLIP_SLICES_SUBJECT",
            "error",
            "near clip plane cuts the subject",
            _ranges(near_hits),
            None,
            cd.clip_start,
        )
    far_bad = [p["frame"] for p in per if p.get("clip_ok") is False and p["frame"] not in near_hits]
    if far_bad:
        add("FAR_CLIP_CUTS_SUBJECT", "error", "subject beyond far clip", _ranges(far_bad))
    if summary["roll_deg"] is not None and abs(summary["roll_deg"]) > ROLL_WARN_DEG:
        add(
            "HORIZON_ROLL",
            "warn",
            f"camera rolled {summary['roll_deg']:.1f} deg",
            value=summary["roll_deg"],
            limit=ROLL_WARN_DEG,
        )
    cocs = [p for p in per if p.get("coc_px") is not None]
    if cocs:
        worst_coc = max(cocs, key=lambda p: p["coc_px"])
        summary["coc_px_max"] = worst_coc["coc_px"]
        if worst_coc["coc_px"] > COC_FAIL_PX:
            add(
                "FOCUS_OFF_SUBJECT",
                "error",
                f"subject blur {worst_coc['coc_px']:.1f}px (focus off subject)",
                _ranges([p["frame"] for p in cocs if p["coc_px"] > COC_FAIL_PX]),
                worst_coc["coc_px"],
                COC_FAIL_PX,
            )
    fast = [p["frame"] for p in per if p.get("speed_px", 0) > SPEED_WARN_FRAC * W]
    if fast and not mb:
        add("SCREEN_SPEED", "warn", "fast screen motion with motion blur off", _ranges(fast))
    blur = [p["frame"] for p in per if p.get("blur_px", 0) > BLUR_WARN_FRAC * W]
    if blur:
        add("MOTION_BLUR_LONG", "warn", "motion blur streak > 3% of width", _ranges(blur))

    worst_frames = sorted(
        per, key=lambda p: (-(p.get("occlusion") or 0), p["in_frame"], p["coverage"])
    )[:3]
    return {
        "camera": cam_ob.name,
        "subject": subj.spec,
        "summary": summary,
        "issues": issues,
        "worst_frames": [
            {
                k: _round(p.get(k))
                for k in (
                    "frame",
                    "coverage",
                    "in_frame",
                    "occlusion",
                    "headroom",
                    "size_class",
                    "centre",
                )
            }
            for p in worst_frames
        ],
    }


def _round(v):
    if isinstance(v, float):
        return round(v, 4)
    if isinstance(v, list):
        return [_round(x) for x in v]
    return v


def _ranges(frames):
    frames = sorted(frames)
    out = []
    for f in frames:
        if out and f == out[-1][1] + 1:
            out[-1][1] = f
        else:
            out.append([f, f])
    return [r[0] if r[0] == r[1] else r for r in out][:8]


def cmd_shot_check(args):
    scene = bpy.context.scene
    cam_name = args.get("camera")
    cam = bpy.data.objects.get(cam_name) if cam_name else scene.camera
    if cam is None or cam.type != "CAMERA":
        raise _err("NO_CAMERA", "no camera to check (scene has no active camera)")
    spec = args.get("subject") or auto_subject(scene)
    if spec is None:
        raise _err("SUBJECT_REQUIRED", "name a subject (object or collection)")
    subj = Subject(spec)
    frames = frames_from_spec(scene, args.get("frames", "auto"))
    f0 = scene.frame_current
    try:
        return check_shot(scene, cam, subj, frames, args.get("size"))
    finally:
        scene.frame_set(f0)


COMMANDS = {"shot.check": cmd_shot_check}
