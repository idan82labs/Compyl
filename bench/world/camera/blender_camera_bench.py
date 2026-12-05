# SPDX-License-Identifier: GPL-3.0-or-later
"""World-Bench T7 (camera = Blender camera): the Blender side.

    python blender_camera_bench.py REQUEST.json        (a Python with bpy)

The Rust driver (`crates/forma-world/tests/film_camera.rs`) generates the seeded cameras and
our own projections; this script only measures what Blender does:

job ``measure``: build a scene of small spheres at the given world points, and for every
camera (Blender parameters: pose, PERSP/ORTHO, lens, sensor, fit, shift, clip, resolution,
pixel aspect)
  (a) project each centre with ``bpy_extras.object_utils.world_to_camera_view`` (→ pixels,
      x right, y down, pixel (0,0) the top-left corner);
  (b) render the spheres (Workbench, flat object colour, transparent film, 32 AA samples,
      Raw view transform, 16-bit PNG read back as non-colour data) and measure each sphere's coverage-weighted centroid (alpha-weighted
      pixel centres; the sphere is identified by its unpremultiplied colour).
  Writes ``measure.json``.

job ``evidence``: overlay crosses at our projected points on chosen renders, tile them, and
draw a histogram of the per-sphere errors (PNG files).
"""

import json
import math
import os
import sys

import numpy as np

import bpy  # noqa: I001
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Matrix, Vector

PALETTE = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), (1.0, 1.0, 0.0), (1.0, 0.0, 1.0),
           (0.0, 1.0, 1.0), (1.0, 0.5, 0.0), (0.5, 0.0, 1.0), (1.0, 1.0, 1.0)]


def setup_scene(points, radius):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.unit_settings.system = 'METRIC'
    obs = []
    for i, p in enumerate(points):
        bpy.ops.mesh.primitive_uv_sphere_add(segments=128, ring_count=64, radius=radius,
                                             location=p)
        ob = bpy.context.active_object
        ob.name = f"S{i}"
        ob.color = (*PALETTE[i % len(PALETTE)], 1.0)
        obs.append(ob)
    cd = bpy.data.cameras.new("BENCH_CAM")
    cam = bpy.data.objects.new("BENCH_CAM", cd)
    sc.collection.objects.link(cam)
    sc.camera = cam
    sc.render.engine = 'BLENDER_WORKBENCH'
    sh = sc.display.shading
    sh.light = 'FLAT'
    sh.color_type = 'OBJECT'
    sh.show_shadows = False
    sh.show_cavity = False
    sh.show_object_outline = False
    sh.show_specular_highlight = False
    sc.display.render_aa = '32'
    sc.render.film_transparent = True
    sc.render.dither_intensity = 0.0
    # Raw output: AA blending stays linear, so an edge pixel keeps its sphere's hue.
    sc.view_settings.view_transform = 'Raw'
    sc.view_settings.look = 'None'
    s = sc.render.image_settings
    s.file_format = 'PNG'
    s.color_mode = 'RGBA'
    s.color_depth = '16'
    sc.render.use_compositing = False
    sc.render.use_sequencer = False
    return sc, cam, obs


def set_camera(sc, cam, c):
    M = Matrix([c["matrix_world"][i * 4:(i + 1) * 4] for i in range(4)])
    cam.matrix_world = M
    cd = cam.data
    cd.type = c["type"]
    cd.lens = c["lens_mm"]
    cd.sensor_width, cd.sensor_height = c["sensor_mm"]
    cd.sensor_fit = c["fit"]
    cd.shift_x, cd.shift_y = c["shift"]
    cd.clip_start, cd.clip_end = c["clip_m"]
    if c["type"] == "ORTHO":
        cd.ortho_scale = c["ortho_scale_m"]
    r = sc.render
    r.resolution_x, r.resolution_y = c["resolution"]
    r.resolution_percentage = 100
    r.pixel_aspect_x, r.pixel_aspect_y = c["pixel_aspect"]


def load_rgba(path):
    img = bpy.data.images.load(path, check_existing=False)
    img.colorspace_settings.name = 'Non-Color'  # read the stored values as they are
    w, h = img.size
    px = np.empty(w * h * 4, np.float32)
    img.pixels.foreach_get(px)
    bpy.data.images.remove(img)
    return px.reshape(h, w, 4)[::-1]  # top row first


def centroids(rgba, n, centres, win):
    """Coverage-weighted centroid per sphere, using only pixels within ``win[i]`` pixels of
    Blender's own projection of the centre (``centres[i]``, from world_to_camera_view), so
    stray AA pixels where two other spheres overlap cannot leak in."""
    h, w, _ = rgba.shape
    a = rgba[..., 3].astype(np.float64)
    rgb = rgba[..., :3].astype(np.float64)
    # Edge pixels are blended toward the transparent black background, so classify by
    # colour direction: scale every pixel so its largest channel is 1 (every palette colour
    # has a channel at 1), then take the nearest palette colour.
    pal = np.array(PALETTE[:n], np.float64)
    mx = rgb.max(-1, keepdims=True)
    nrm = rgb / np.maximum(mx, 1e-12)
    d = ((nrm[..., None, :] - pal[None, None, :, :]) ** 2).sum(-1)
    lab = np.where(mx[..., 0] > 1e-4, d.argmin(-1), -1)
    ys, xs = np.mgrid[0:h, 0:w]
    out = []
    for i in range(n):
        cx, cy = centres[i][0], centres[i][1]
        near = ((xs + 0.5 - cx) ** 2 + (ys + 0.5 - cy) ** 2) <= win[i] ** 2
        m = (lab == i) & (a > 0.0) & near
        wgt = a * m
        s = wgt.sum()
        if s <= 0:
            out.append(None)
            continue
        out.append([float((wgt * (xs + 0.5)).sum() / s), float((wgt * (ys + 0.5)).sum() / s),
                    float(s)])
    return out


def job_measure(req):
    sc, cam, obs = setup_scene(req["points"], req["radius"])
    out = req["out_dir"]
    os.makedirs(out, exist_ok=True)
    res = []
    for k, c in enumerate(req["cameras"]):
        set_camera(sc, cam, c)
        bpy.context.view_layer.update()
        W, H = c["resolution"]
        w2cv = []
        for p in req["points"]:
            v = world_to_camera_view(sc, cam, Vector(p))
            w2cv.append([v.x * W, (1.0 - v.y) * H, v.z])
        entry = {"w2cv": w2cv}
        if req.get("render", True):
            path = os.path.join(out, f"cam_{k:02d}.png")
            sc.render.filepath = path
            bpy.ops.render.render(write_still=True)
            rgba = load_rgba(path)
            assert rgba.shape[0] == H and rgba.shape[1] == W, (rgba.shape, W, H)
            entry["render"] = path
            entry["centroids"] = centroids(rgba, len(req["points"]), w2cv, c["window_px"])
        res.append(entry)
    with open(os.path.join(out, "measure.json"), "w") as f:
        json.dump({"cameras": res, "blender_version": list(bpy.app.version)}, f, indent=1)


def _save_rgb(arr, path):
    h, w, _ = arr.shape
    img = bpy.data.images.new("ev", w, h, alpha=True)
    rgba = np.concatenate([arr, np.ones((h, w, 1), np.float32)], axis=-1)
    img.pixels.foreach_set(rgba[::-1].astype(np.float32).ravel())
    img.filepath_raw = path
    img.file_format = 'PNG'
    img.save()
    bpy.data.images.remove(img)


def _cross(arr, x, y, col, size=6):
    h, w, _ = arr.shape
    xi, yi = int(math.floor(x)), int(math.floor(y))
    for d in range(-size, size + 1):
        for (u, v) in ((xi + d, yi), (xi, yi + d)):
            if 0 <= u < w and 0 <= v < h:
                arr[v, u] = col


def job_evidence(req):
    tiles = []
    for t in req["overlays"]:
        rgba = load_rgba(t["render"])
        # Composite on dark grey so the spheres are visible.
        a = rgba[..., 3:4]
        rgb = rgba[..., :3] * a + 0.12 * (1.0 - a)
        for x, y in t["ours_px"]:
            _cross(rgb, x, y, (1.0, 1.0, 1.0))
            _cross(rgb, x + 1, y + 1, (0.0, 0.0, 0.0))
        tiles.append(rgb)
    # Tile at a common height.
    th = 240
    row = []
    for t in tiles:
        h, w, _ = t.shape
        nw = max(1, int(round(w * th / h)))
        yi = (np.arange(th) * h / th).astype(int)
        xi = (np.arange(nw) * w / nw).astype(int)
        row.append(np.pad(t[yi][:, xi], ((4, 4), (4, 4), (0, 0)), constant_values=1.0))
    cols = req.get("columns", 4)
    lines = [row[i:i + cols] for i in range(0, len(row), cols)]
    width = max(sum(r.shape[1] for r in ln) for ln in lines)
    out_rows = []
    for ln in lines:
        cat = np.concatenate(ln, axis=1)
        out_rows.append(np.pad(cat, ((0, 0), (0, width - cat.shape[1]), (0, 0)),
                               constant_values=1.0))
    _save_rgb(np.concatenate(out_rows, axis=0).astype(np.float32), req["overlay_png"])
    # Histograms: one panel per error series, bars in px.
    series = req["histograms"]
    W, Hh = 900, 260 * len(series)
    img = np.ones((Hh, W, 3), np.float32)
    for si, s in enumerate(series):
        vals = np.array(s["values"], np.float64)
        top = si * 260
        lo, hi = 0.0, max(s["max_px"], float(vals.max()) if len(vals) else 1.0)
        bins = np.linspace(lo, hi, 41)
        cnt, _ = np.histogram(vals, bins)
        x0, y0, pw, ph = 60, top + 220, 800, 180
        img[y0, x0:x0 + pw] = 0.0
        img[top + 30:y0, x0] = 0.0
        cmax = max(1, cnt.max())
        bw = pw / 40
        for i, c in enumerate(cnt):
            hgt = int(ph * c / cmax)
            xa = int(x0 + i * bw + 1)
            xb = int(x0 + (i + 1) * bw - 1)
            img[y0 - hgt:y0, xa:xb] = (0.25, 0.45, 0.85)
        gx = int(x0 + pw * (s["gate_px"] - lo) / (hi - lo)) if hi > lo else x0
        if x0 <= gx < x0 + pw:
            img[top + 30:y0, gx:gx + 2] = (0.85, 0.1, 0.1)
    _save_rgb(img, req["histogram_png"])
    with open(req["histogram_png"] + ".txt", "w") as f:
        for s in series:
            v = np.array(s["values"])
            f.write(f"{s['label']}: n={len(v)} rms={np.sqrt(np.mean(v ** 2)):.6f} px "
                    f"max={v.max():.6f} px; x axis 0..{max(s['max_px'], v.max()):.4f} px, "
                    f"red line = gate {s['gate_px']} px\n")


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    with open(argv[0]) as f:
        req = json.load(f)
    {"measure": job_measure, "evidence": job_evidence}[req["job"]](req)


if __name__ == "__main__":
    main()
