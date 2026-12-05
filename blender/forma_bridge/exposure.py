# SPDX-License-Identifier: GPL-3.0-or-later
"""Proof-frame metering (R7 §10.2 auto-exposure, R5 §3.3 one-proof-frame checks).

Reads the scene-linear EXR of a proof frame and its display-referred PNG (written with
the scene's view transform and exposure), masks the subject by rasterising its evaluated
triangles with the camera's own projection, and computes:

* subject log-average luminance ``L = exp(mean(log(eps + Y)))`` over the mask (Reinhard key)
* suggested absolute exposure ``EV = clamp(log2(0.18 / L), -4, +4)``
* clipped pixels: share of display pixels with any channel >= 0.99 (frame and subject)
* black frame: display mean luma < 0.03 or p99 < 0.08 (R5), or linear mean < 1e-4 (R7)

Also draws the labelled contact sheet with a built-in 5x7 bitmap font (no PIL inside
Blender). The last proof's findings are stored in the scene property ``forma_last_proof``
so ``preflight.run`` can report EXPOSURE and BLACK_FRAME and ``preflight.fix`` can apply
the exposure without another render.
"""

import json
import math

import bpy
import numpy as np

from . import shotcheck

KEY = 0.18
EV_CLAMP = 4.0
EPS = 1e-4
LAST_KEY = "forma_last_proof"
BLACK_MEAN, BLACK_P99, BLACK_LINEAR = 0.03, 0.08, 1e-4
CLIP_LEVEL = 0.99
CLIP_WARN_PCT = 1.0


# --------------------------------------------------------------------------------------
# compat helpers (version-dependent access; move to compat.py at merge)
# --------------------------------------------------------------------------------------


def read_image(path):
    """Pixels of an image file as float32 (h, w, 4), row 0 at the bottom (Blender order).
    ``bpy.data.images.load(...).pixels`` works on every supported version; 5.2+ could use
    the imbuf buffer protocol and 5.3 the OpenEXR module for speed."""
    im = bpy.data.images.load(path, check_existing=False)
    try:
        w, h = im.size
        a = np.empty(w * h * 4, np.float32)
        im.pixels.foreach_get(a)
        return a.reshape(h, w, 4)
    finally:
        bpy.data.images.remove(im)


def save_display_png(exr_path, png_path, scene):
    """Write the display-referred PNG of a linear EXR with the scene's view transform and
    exposure (``Image.save_render`` applies scene colour management). The caller must
    have set the scene output format to PNG: save_render writes the scene's format."""
    im = bpy.data.images.load(exr_path, check_existing=False)
    try:
        im.save_render(filepath=png_path, scene=scene)
    finally:
        bpy.data.images.remove(im)


def write_png(path, rgba):
    """Write float RGBA (h, w, 4), row 0 at the top, as an 8-bit PNG via bpy."""
    h, w = rgba.shape[:2]
    im = bpy.data.images.new("FORMA_sheet_tmp", w, h, alpha=True)
    try:
        im.pixels.foreach_set(np.ascontiguousarray(rgba[::-1]).astype(np.float32).ravel())
        im.filepath_raw = path
        im.file_format = "PNG"
        im.save()
    finally:
        bpy.data.images.remove(im)


def _loop_tris(ob, dg):
    ev = ob.evaluated_get(dg)
    me = ev.to_mesh()
    try:
        me.calc_loop_triangles()
        nv, nt = len(me.vertices), len(me.loop_triangles)
        co = np.empty(nv * 3, np.float64)
        me.vertices.foreach_get("co", co)
        tri = np.empty(nt * 3, np.int64)
        me.loop_triangles.foreach_get("vertices", tri)
    finally:
        ev.to_mesh_clear()
    m = np.array(ev.matrix_world)
    co = co.reshape(-1, 3) @ m[:3, :3].T + m[:3, 3]
    return co, tri.reshape(-1, 3)


# --------------------------------------------------------------------------------------
# Subject mask
# --------------------------------------------------------------------------------------


def subject_mask(scene, cam_ob, subj, w, h, max_tris=20000):
    """Boolean (h, w) mask, row 0 at the bottom, of the subject's projected triangles
    (subject silhouette; occluders are not removed)."""
    dg = bpy.context.evaluated_depsgraph_get()
    cw = np.array(cam_ob.evaluated_get(dg).matrix_world)
    P = shotcheck._projection(cam_ob, dg, scene)
    mask = np.zeros((h, w), bool)
    any_mesh = False
    for ob in subj.objects:
        if ob.type != "MESH":
            continue
        co, tri = _loop_tris(ob, dg)
        if not len(tri):
            continue
        any_mesh = True
        stride = max(1, len(tri) // max_tris)
        tri = tri[::stride]
        scr = shotcheck.project(co, cw, P)
        xs, ys, zs = scr[:, 0] * w, scr[:, 1] * h, scr[:, 2]
        for a, b, c in tri:
            if zs[a] <= 0 or zs[b] <= 0 or zs[c] <= 0:
                continue
            _raster_tri(mask, (xs[a], ys[a]), (xs[b], ys[b]), (xs[c], ys[c]))
        if stride > 1:
            mask = _dilate(mask)
    if not any_mesh:  # bones only: dilated hull box of bone points
        pts = shotcheck.subject_points(subj, scene, scene.frame_current)
        scr = shotcheck.project(pts, cw, P)
        ok = scr[:, 2] > 0
        if ok.any():
            x0, x1 = np.clip([scr[ok, 0].min() * w, scr[ok, 0].max() * w], 0, w)
            y0, y1 = np.clip([scr[ok, 1].min() * h, scr[ok, 1].max() * h], 0, h)
            mask[int(y0) : int(math.ceil(y1)), int(x0) : int(math.ceil(x1))] = True
    return mask


def _raster_tri(mask, p0, p1, p2):
    h, w = mask.shape
    x0 = max(int(math.floor(min(p0[0], p1[0], p2[0]))), 0)
    x1 = min(int(math.ceil(max(p0[0], p1[0], p2[0]))), w - 1)
    y0 = max(int(math.floor(min(p0[1], p1[1], p2[1]))), 0)
    y1 = min(int(math.ceil(max(p0[1], p1[1], p2[1]))), h - 1)
    if x1 < x0 or y1 < y0:
        return
    gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
    d = (p1[1] - p2[1]) * (p0[0] - p2[0]) + (p2[0] - p1[0]) * (p0[1] - p2[1])
    if abs(d) < 1e-12:
        return
    l0 = ((p1[1] - p2[1]) * (gx - p2[0]) + (p2[0] - p1[0]) * (gy - p2[1])) / d
    l1 = ((p2[1] - p0[1]) * (gx - p2[0]) + (p0[0] - p2[0]) * (gy - p2[1])) / d
    l2 = 1 - l0 - l1
    inside = (l0 >= -1e-9) & (l1 >= -1e-9) & (l2 >= -1e-9)
    mask[y0 : y1 + 1, x0 : x1 + 1] |= inside


def _dilate(m):
    o = m.copy()
    o[1:] |= m[:-1]
    o[:-1] |= m[1:]
    o[:, 1:] |= m[:, :-1]
    o[:, :-1] |= m[:, 1:]
    return o


# --------------------------------------------------------------------------------------
# Metrics
# --------------------------------------------------------------------------------------


def luminance(rgb):
    return 0.2126 * rgb[..., 0] + 0.7152 * rgb[..., 1] + 0.0722 * rgb[..., 2]


def log_average(y):
    return float(math.exp(float(np.mean(np.log(EPS + np.maximum(y, 0.0))))))


def ev_for(L):
    if L is None or L <= 0:
        return None
    return float(max(-EV_CLAMP, min(EV_CLAMP, math.log2(KEY / L))))


def linear_metrics(lin, mask):
    y = luminance(lin[..., :3])
    out = {
        "linear_mean": float(y.mean()),
        "mask_px": int(mask.sum()),
        "mask_frac": float(mask.mean()),
    }
    if mask.sum() >= 4:
        out["L_subject"] = log_average(y[mask])
    else:
        out["L_subject"] = None
    out["L_frame"] = log_average(y)
    return out


def display_metrics(disp, mask):
    rgb = disp[..., :3]
    yd = luminance(rgb)
    clip = (rgb >= CLIP_LEVEL).any(axis=-1)
    out = {
        "display_mean": float(yd.mean()),
        "display_p99": float(np.percentile(yd, 99)),
        "clipped_pct": float(clip.mean() * 100.0),
        "clipped_subject_pct": float(clip[mask].mean() * 100.0) if mask.sum() else None,
        "subject_display_median": float(np.median(yd[mask])) if mask.sum() else None,
    }
    return out


def is_black(lm, dm, exposure_ev=0.0):
    """Black = nothing to recover: linear mean < 1e-4 (R7), or a dark display frame (R5:
    mean < 0.03 or p99 < 0.08) that even +4 EV of exposure would not bring to the key.
    A dark frame that exposure can fix is reported as EXPOSURE instead."""
    if lm["linear_mean"] < BLACK_LINEAR:
        return True
    dark = dm["display_mean"] < BLACK_MEAN or dm["display_p99"] < BLACK_P99
    if not dark:
        return False
    L = (lm.get("L_frame") or 0.0) * 2.0**exposure_ev
    return L <= 0 or math.log2(KEY / L) > EV_CLAMP


def combine_L(values):
    v = [x for x in values if x is not None and x > 0]
    if not v:
        return None
    return float(math.exp(np.mean(np.log(v))))


# --------------------------------------------------------------------------------------
# Last proof memory (for preflight)
# --------------------------------------------------------------------------------------


def store_last(scene, rec):
    scene[LAST_KEY] = json.dumps(rec, separators=(",", ":"), sort_keys=True)


def load_last(scene):
    raw = scene.get(LAST_KEY)
    if not raw:
        return None
    try:
        return json.loads(str(raw))
    except ValueError:
        return None


def last_suggestion(scene):
    rec = load_last(scene)
    return ev_for(rec.get("L_subject")) if rec else None


def effective_L(scene, rec):
    if rec is None or rec.get("L_subject") is None:
        return None
    return rec["L_subject"] * (2.0**scene.view_settings.exposure)


def issues_from_last_proof(scene):
    rec = load_last(scene)
    if rec is None:
        return []
    out = []
    cam = scene.camera.name if scene.camera else None
    stale = rec.get("camera") != cam
    Le = effective_L(scene, rec)
    if Le is not None and not (KEY / 2 <= Le <= KEY * 2) and not rec.get("black_frames"):
        ev = ev_for(rec["L_subject"])
        word = "dark" if Le < KEY / 2 else "bright"
        out.append(
            {
                "id": "EXPOSURE",
                "severity": "warn",
                "subject": rec.get("subject") or "scene",
                "msg": f"subject too {word}: key {Le:.3f} vs 0.18; set exposure {ev:+.2f}"[:80],
                "fix_id": "EXPOSURE",
                "safe": True,
                "value": Le,
                "limit": [KEY / 2, KEY * 2],
                "value_suggest": ev,
                "stale": stale,
            }
        )
        need = math.log2(KEY / Le) + scene.view_settings.exposure
        if abs(need) > EV_CLAMP and not rec.get("black_frames"):
            out.append(
                {
                    "id": "EXPOSURE_OUT_OF_RANGE",
                    "severity": "error",
                    "subject": "scene",
                    "msg": (
                        f"lights ~{2 ** abs(need):.0f}x too "
                        f"{'weak' if need > 0 else 'strong'}; exposure cannot fix it"
                    )[:80],
                    "fix_id": "lighting.apply",
                    "safe": False,
                    "value": need,
                    "limit": EV_CLAMP,
                    "stale": stale,
                    "fix_args": {"rig": "studio_soft", "user_lights": "hide"},
                }
            )
    if rec.get("black_frames"):
        out.append(
            {
                "id": "BLACK_FRAME",
                "severity": "error",
                "subject": "scene",
                "msg": f"black proof frame(s) {rec['black_frames'][:4]}"[:80],
                "fix_id": "lighting.apply",
                "safe": False,
                "stale": stale,
                "fix_args": {"rig": "studio_soft"},
            }
        )
    same_exposure = abs(scene.view_settings.exposure - rec.get("exposure_display", 0.0)) < 1e-6
    if rec.get("clipped_pct_max", 0) > CLIP_WARN_PCT and same_exposure:
        out.append(
            {
                "id": "CLIPPED_HIGHLIGHTS",
                "severity": "warn",
                "subject": "scene",
                "msg": f"{rec['clipped_pct_max']:.1f}% pixels clipped; AgX or less light"[:80],
                "fix_id": "COLOR_VIEW_STANDARD",
                "safe": False,
                "stale": stale,
            }
        )
    return out


# --------------------------------------------------------------------------------------
# Contact sheet with a 5x7 bitmap font
# --------------------------------------------------------------------------------------

_FONT = {
    "0": "01110 10001 10011 10101 11001 10001 01110",
    "1": "00100 01100 00100 00100 00100 00100 01110",
    "2": "01110 10001 00001 00010 00100 01000 11111",
    "3": "11110 00001 00001 01110 00001 00001 11110",
    "4": "00010 00110 01010 10010 11111 00010 00010",
    "5": "11111 10000 11110 00001 00001 10001 01110",
    "6": "00110 01000 10000 11110 10001 10001 01110",
    "7": "11111 00001 00010 00100 01000 01000 01000",
    "8": "01110 10001 10001 01110 10001 10001 01110",
    "9": "01110 10001 10001 01111 00001 00010 01100",
    "A": "01110 10001 10001 11111 10001 10001 10001",
    "B": "11110 10001 10001 11110 10001 10001 11110",
    "C": "01110 10001 10000 10000 10000 10001 01110",
    "D": "11110 10001 10001 10001 10001 10001 11110",
    "E": "11111 10000 10000 11110 10000 10000 11111",
    "F": "11111 10000 10000 11110 10000 10000 10000",
    "G": "01110 10001 10000 10111 10001 10001 01111",
    "H": "10001 10001 10001 11111 10001 10001 10001",
    "I": "01110 00100 00100 00100 00100 00100 01110",
    "K": "10001 10010 10100 11000 10100 10010 10001",
    "L": "10000 10000 10000 10000 10000 10000 11111",
    "M": "10001 11011 10101 10101 10001 10001 10001",
    "N": "10001 11001 10101 10011 10001 10001 10001",
    "O": "01110 10001 10001 10001 10001 10001 01110",
    "P": "11110 10001 10001 11110 10000 10000 10000",
    "R": "11110 10001 10001 11110 10100 10010 10001",
    "S": "01111 10000 10000 01110 00001 00001 11110",
    "T": "11111 00100 00100 00100 00100 00100 00100",
    "U": "10001 10001 10001 10001 10001 10001 01110",
    "V": "10001 10001 10001 10001 10001 01010 00100",
    "W": "10001 10001 10001 10101 10101 10101 01010",
    "X": "10001 10001 01010 00100 01010 10001 10001",
    "Y": "10001 10001 01010 00100 00100 00100 00100",
    "Z": "11111 00001 00010 00100 01000 10000 11111",
    "+": "00000 00100 00100 11111 00100 00100 00000",
    "-": "00000 00000 00000 11111 00000 00000 00000",
    ".": "00000 00000 00000 00000 00000 01100 01100",
    "%": "11001 11010 00010 00100 01000 01011 10011",
    ":": "00000 01100 01100 00000 01100 01100 00000",
    "/": "00001 00010 00010 00100 01000 01000 10000",
    "=": "00000 00000 11111 00000 11111 00000 00000",
    " ": "00000 00000 00000 00000 00000 00000 00000",
    "_": "00000 00000 00000 00000 00000 00000 11111",
}


def draw_text(img, text, x, y, scale=2, color=(1, 1, 1)):
    """Draw upper-case ``text`` into float RGBA ``img`` (row 0 at top) at (x, y)."""
    for ch in text.upper():
        g = _FONT.get(ch, _FONT[" "]).split()
        for r, row in enumerate(g):
            for c, bit in enumerate(row):
                if bit == "1":
                    y0, x0 = y + r * scale, x + c * scale
                    img[y0 : y0 + scale, x0 : x0 + scale, :3] = color
                    img[y0 : y0 + scale, x0 : x0 + scale, 3] = 1.0
        x += 6 * scale
    return x


def contact_sheet(tiles, labels, path, cols=None, bar=20):
    """tiles: list of float RGBA arrays (row 0 at top), same size."""
    if not tiles:
        return None
    n = len(tiles)
    cols = cols or min(4, n)
    rows = (n + cols - 1) // cols
    th, tw = tiles[0].shape[:2]
    gap = 4
    W = cols * tw + (cols + 1) * gap
    H = rows * (th + bar) + (rows + 1) * gap
    sheet = np.zeros((H, W, 4), np.float32)
    sheet[..., :3] = 0.08
    sheet[..., 3] = 1
    for i, (t, lab) in enumerate(zip(tiles, labels, strict=True)):
        r, c = divmod(i, cols)
        x = gap + c * (tw + gap)
        y = gap + r * (th + bar + gap)
        draw_text(sheet, lab[: max(1, (tw - 4) // 12)], x + 2, y + 3, scale=2)
        sheet[y + bar : y + bar + th, x : x + tw] = t
    write_png(path, sheet)
    return path


COMMANDS = {}
