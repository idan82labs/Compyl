"""Evidence rendering for any animated .blend (Workbench for speed, Cycles CPU for hero frames).

  python render/evidence.py --blend run.blend --task task.json --out DIR --label "B0 | mixamo | S1"
         [--overlay verify/overlay.npz] [--no-mp4] [--hero F1,F2] [--res 640x360]

Writes DIR/sheet.jpg (3x2 frames from the scene camera, frame + time burnt in), DIR/strobe.jpg (side-view
onion skin, orthographic), DIR/clip.mp4 (every frame), DIR/hero_fNNN.jpg (Cycles). With --overlay:
sole contact points (green = planted, red = sliding, from the verifier's own contact labels) and body
vertices inside scene geometry (red). Projection of 3D points is done by hand (common/camproj.py).
"""
import argparse
import json
import math
import os
import shutil
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import bpy  # noqa: E402
import mathutils  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

from common import camproj  # noqa: E402

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONTB = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


def font(sz, bold=False):
    try:
        return ImageFont.truetype(FONTB if bold else FONT, sz)
    except OSError:
        return ImageFont.load_default()


def setup_workbench(sc, w, h):
    sc.render.engine = "BLENDER_WORKBENCH"
    sc.render.resolution_x, sc.render.resolution_y = w, h
    sc.render.resolution_percentage = 100
    sh = sc.display.shading
    sh.light = "STUDIO"
    sh.color_type = "MATERIAL"
    sh.show_shadows = True
    sh.shadow_intensity = 0.45
    sh.show_cavity = False
    sc.render.film_transparent = False
    sc.render.image_settings.file_format = "PNG"


def body_verts(body):
    dg = bpy.context.evaluated_depsgraph_get()
    be = body.evaluated_get(dg)
    me = be.to_mesh()
    co = np.zeros(len(me.vertices) * 3)
    me.vertices.foreach_get("co", co)
    M = np.array(be.matrix_world)
    be.to_mesh_clear()
    V = co.reshape(-1, 3)
    return V @ M[:3, :3].T + M[:3, 3]


def burn(img, label, frame, fps, f0):
    d = ImageDraw.Draw(img)
    W, H = img.size
    fs = max(12, H // 24)
    t = (frame - f0) / fps
    txt = f"f{frame}  t={t:5.2f}s"
    for (x, y), s, b in (((8, 6), label, True), ((W - 8, 6), txt, False)):
        f = font(fs, b)
        bb = d.textbbox((0, 0), s, font=f)
        w = bb[2] - bb[0]
        xx = x if x < W / 2 else x - w
        d.rectangle([xx - 4, y - 2, xx + w + 4, y + (bb[3] - bb[1]) + 6], fill=(0, 0, 0, 160))
        d.text((xx, y), s, fill=(255, 255, 255), font=f)


def draw_overlay(img, cp, sole_pts, sole_state, pen_pts):
    d = ImageDraw.Draw(img)
    r = max(2, img.size[1] // 140)
    if pen_pts is not None and len(pen_pts):
        uv, dep = camproj.project(pen_pts, cp)
        for (x, y), z in zip(uv, dep):
            if z > 0:
                d.ellipse([x - r, y - r, x + r, y + r], fill=(230, 20, 20))
    if sole_pts is not None:
        uv, dep = camproj.project(sole_pts, cp)
        for (x, y), z, s in zip(uv, dep, sole_state):
            if z <= 0 or s == 0:
                continue
            col = (30, 210, 60) if s == 1 else (235, 30, 30)
            d.ellipse([x - r - 1, y - r - 1, x + r + 1, y + r + 1], fill=col, outline=(0, 0, 0))


def render_png(path):
    bpy.context.scene.render.filepath = path
    bpy.ops.render.render(write_still=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--blend", required=True)
    ap.add_argument("--task", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--label", default="")
    ap.add_argument("--overlay", default=None)
    ap.add_argument("--res", default="640x360")
    ap.add_argument("--no-mp4", action="store_true")
    ap.add_argument("--hero", default="")
    ap.add_argument("--strobe-n", type=int, default=9)
    a = ap.parse_args()
    task = json.load(open(a.task))
    W, H = (int(x) for x in a.res.split("x"))
    os.makedirs(a.out, exist_ok=True)
    tmp = os.path.join(a.out, "_frames")
    os.makedirs(tmp, exist_ok=True)
    bpy.ops.wm.open_mainfile(filepath=a.blend)
    sc = bpy.context.scene
    setup_workbench(sc, W, H)
    body = bpy.data.objects[task["character"]["mesh_object"]]
    f0, f1 = sc.frame_start, sc.frame_end
    frames = list(range(f0, f1 + 1))
    fps = sc.render.fps / sc.render.fps_base
    ov = np.load(a.overlay) if a.overlay else None
    cp = camproj.camera_params(sc.camera, sc)
    paths = []
    for k, f in enumerate(frames):
        sc.frame_set(f)
        p = os.path.join(tmp, f"f_{k:05d}.png")
        render_png(p)
        img = Image.open(p).convert("RGB")
        if ov is not None:
            i = k if k < len(ov["frames"]) else None
            pen = body_verts(body)[ov["pen_mask"][i]] if i is not None else None
            draw_overlay(img, cp, ov["sole_pts"][i], ov["sole_state"][i], pen)
        burn(img, a.label, f, fps, f0)
        img.save(p)
        paths.append(p)
    # contact sheet 3x2
    pick = [round(i * (len(paths) - 1) / 5) for i in range(6)]
    sheet = Image.new("RGB", (W * 3, H * 2), "white")
    for j, i in enumerate(pick):
        sheet.paste(Image.open(paths[i]), ((j % 3) * W, (j // 3) * H))
    sheet.save(os.path.join(a.out, "sheet.jpg"), quality=85)
    if not a.no_mp4:
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps), "-i", os.path.join(tmp, "f_%05d.png"),
                        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "27", "-preset", "medium",
                        os.path.join(a.out, "clip.mp4")], check=True)
    strobe(sc, body, task, frames, fps, a, W, H, ov)
    if a.hero:
        hero(sc, [int(x) for x in a.hero.split(",") if x], a, W, H, fps, f0)
    shutil.rmtree(tmp)
    print("EVIDENCE", a.out)


def strobe(sc, body, task, frames, fps, a, W, H, ov):
    """Side view (orthographic), onion skin of N evenly spaced frames over one background frame."""
    n = max(2, min(a.strobe_n, len(frames)))
    pick = [frames[round(i * (len(frames) - 1) / (n - 1))] for i in range(n)]
    pts = []
    for f in pick:
        sc.frame_set(f)
        pts.append(body_verts(body))
    allp = np.concatenate(pts)
    up = np.array([0, 0, 1.0])
    st = task["character"]["start"]
    yaw = st["heading_rad"]
    fwd = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    c0 = pts[0].mean(axis=0)
    c1 = pts[-1].mean(axis=0)
    disp = (c1 - c0) * np.array([1, 1, 0])
    axis = disp / np.linalg.norm(disp) if np.linalg.norm(disp) > 0.3 else fwd
    side = np.cross(up, axis)          # camera on the character's left of travel, looking right
    lo, hi = allp.min(axis=0), allp.max(axis=0)
    ext_ax = float((allp @ axis).max() - (allp @ axis).min()) + 1.0
    zlo, zhi = min(-0.15, lo[2] - 0.1), hi[2] + 0.2
    ctr = (lo + hi) / 2
    ctr[2] = (zlo + zhi) / 2
    cd = bpy.data.cameras.new("StrobeCam")
    cd.type = "ORTHO"
    cd.ortho_scale = max(ext_ax, (zhi - zlo) * W / H)
    cam = bpy.data.objects.new("StrobeCam", cd)
    sc.collection.objects.link(cam)
    cam.location = mathutils.Vector(ctr + side * 15.0)
    cam.rotation_euler = mathutils.Vector(-side).to_track_quat("-Z", "Y").to_euler()
    cd.clip_end = 100
    sc.camera = cam
    bpy.context.view_layer.update()
    cp = camproj.camera_params(cam, sc)
    tmp = os.path.join(a.out, "_strobe")
    os.makedirs(tmp, exist_ok=True)
    others = [o for o in sc.objects if o.type in ("MESH",) and o is not body]
    body.hide_render = True
    sc.frame_set(pick[len(pick) // 2])
    render_png(os.path.join(tmp, "bg.png"))
    body.hide_render = False
    saved = {o.name: o.hide_render for o in others}
    for o in others:
        o.hide_render = True
    sc.render.film_transparent = True
    layers = []
    for k, f in enumerate(pick):
        sc.frame_set(f)
        p = os.path.join(tmp, f"c_{k}.png")
        render_png(p)
        layers.append((f, p))
    for o in others:
        o.hide_render = saved[o.name]
    sc.render.film_transparent = False
    out = Image.open(os.path.join(tmp, "bg.png")).convert("RGBA")
    d = ImageDraw.Draw(out)
    fnt = font(max(11, H // 30))
    for k, (f, p) in enumerate(layers):
        lay = Image.open(p).convert("RGBA")
        alpha = 0.3 + 0.7 * k / max(1, len(layers) - 1)
        arr = np.array(lay)
        arr[..., 3] = (arr[..., 3] * alpha).astype(np.uint8)
        out = Image.alpha_composite(out, Image.fromarray(arr))
        d = ImageDraw.Draw(out)
        top = pts[k][np.argmax(pts[k][:, 2])] + np.array([0, 0, 0.08])
        uv, _ = camproj.project(top[None], cp)
        d.text((uv[0, 0] - 10, uv[0, 1] - 14), f"f{f}", fill=(20, 20, 20, 255), font=fnt)
        if ov is not None:
            i = frames.index(f)
            pen = pts[k][ov["pen_mask"][i]]
            if len(pen):
                uvp, _ = camproj.project(pen, cp)
                for x, y in uvp:
                    d.ellipse([x - 2, y - 2, x + 2, y + 2], fill=(230, 20, 20, 255))
    out = out.convert("RGB")
    burn(out, a.label + "  side strobe", pick[-1], fps, frames[0])
    out.save(os.path.join(a.out, "strobe.jpg"), quality=85)
    shutil.rmtree(tmp)
    bpy.data.objects.remove(cam, do_unlink=True)


def hero(sc, hero_frames, a, W, H, fps, f0):
    cam = bpy.data.objects.get("Camera")
    if cam is not None:
        sc.camera = cam
    sc.render.engine = "CYCLES"
    sc.cycles.device = "CPU"
    sc.cycles.samples = 16
    sc.cycles.use_denoising = True
    sc.render.resolution_x, sc.render.resolution_y = W, H
    for f in hero_frames:
        sc.frame_set(f)
        p = os.path.join(a.out, f"hero_f{f:03d}.png")
        render_png(p)
        img = Image.open(p).convert("RGB")
        burn(img, a.label + "  (Cycles CPU 16spp, denoised)", f, fps, f0)
        img.save(p.replace(".png", ".jpg"), quality=88)
        os.remove(p)


if __name__ == "__main__":
    main()
