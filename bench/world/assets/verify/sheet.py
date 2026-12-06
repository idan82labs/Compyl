#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Contact sheet of rendered views with a caption per tile.  python sheet.py --dir D --ids a,b --view iso --cols 6 --out x.jpg [--caption file.json]"""
import argparse, json, os
from PIL import Image, ImageDraw

ap = argparse.ArgumentParser()
ap.add_argument("--dir"); ap.add_argument("--ids"); ap.add_argument("--view", default="iso")
ap.add_argument("--cols", type=int, default=6); ap.add_argument("--out"); ap.add_argument("--caption")
a = ap.parse_args()
cap = json.load(open(a.caption)) if a.caption else {}
ids = a.ids.split(",")
tiles = []
for i in ids:
    p = os.path.join(a.dir, f"{i}_{a.view}.png")
    im = Image.open(p).convert("RGB") if os.path.exists(p) else Image.new("RGB", (360, 360), "white")
    W, H = im.size
    t = Image.new("RGB", (W, H + 34), "white"); t.paste(im, (0, 0))
    d = ImageDraw.Draw(t); d.text((4, H + 2), i[:44], fill="black"); d.text((4, H + 17), cap.get(i, "")[:58], fill="black")
    tiles.append(t)
W, H = tiles[0].size
rows = (len(tiles) + a.cols - 1) // a.cols
S = Image.new("RGB", (W * a.cols, H * rows), "white")
for k, t in enumerate(tiles):
    S.paste(t, ((k % a.cols) * W, (k // a.cols) * H))
S.save(a.out, quality=85)
