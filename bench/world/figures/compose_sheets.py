#!/usr/bin/env python3
"""Lay out the figures evidence sheets from the rendered panels (Pillow).

    python compose_sheets.py <panels_dir> <out_dir>

people.png      8 sampled people, front and side; engine path tracer (top two rows) and
                Cycles (bottom two rows) when the cycles_* panels exist
densities.png   one figure at base, level-2 and level-3 subdivision
poses.png       standard poses, LBS (top) and DQS (bottom)
walk.png        walking strobe (eight frames of a planned 6 m walk)
"""
import os
import sys

from PIL import Image, ImageDraw

src, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)


def label(im, text):
    d = ImageDraw.Draw(im)
    d.rectangle([0, 0, 8 + 6 * len(text), 14], fill=(255, 255, 255))
    d.text((4, 2), text, fill=(0, 0, 0))
    return im


def grid(rows, path):
    rows = [[c for c in r if c is not None] for r in rows]
    rows = [r for r in rows if r]
    w = max(sum(c.size[0] for c in r) for r in rows)
    h = sum(max(c.size[1] for c in r) for r in rows)
    sheet = Image.new("RGB", (w, h), "white")
    y = 0
    for r in rows:
        x = 0
        for c in r:
            sheet.paste(c, (x, y))
            x += c.size[0]
        y += max(c.size[1] for c in r)
    sheet.save(path, optimize=True)
    print(path, sheet.size)


def load(name, text=None):
    p = os.path.join(src, name)
    if not os.path.exists(p):
        return None
    im = Image.open(p).convert("RGB")
    return label(im, text) if text else im


rows = []
for kind, prefix in (("engine", ""), ("cycles", "cycles_")):
    for view in ("front", "side"):
        rows.append([load(f"{prefix}person_{i}_{view}.png", f"{kind} {i} {view}") for i in range(8)])
grid(rows, os.path.join(out, "people.png"))
grid([[load(f"density_{k}.png", t) for k, t in ((0, "26,756 tris"), (2, "428,096 tris"), (3, "1,712,384 tris"))]],
     os.path.join(out, "densities.png"))
poses = [("elbow_flex", 0), ("elbow_flex", 140), ("knee_flex", 140), ("shoulder_abd", 150), ("hip_flex", 110),
         ("wrist_twist", 80), ("wrist_twist", -80)]
grid([[load(f"pose_{m}_{a}_{meth}.png", f"{meth} {m} {a}") for m, a in poses] for meth in ("lbs", "dqs")],
     os.path.join(out, "poses.png"))
grid([[load("walk_strobe.png", "planned 6 m walk, 8 frames")]], os.path.join(out, "walk.png"))
