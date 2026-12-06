#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Top-down plots for claim 6: mesh triangles shaded by height (grey), engine support
surfaces (green outlines, name and height), own patches the engine lacks (red hulls) and
engine surfaces with no geometry (orange).  python surfaces_plot.py surf.json out.jpg"""
import json, os, sys
import numpy as np
from PIL import Image, ImageDraw
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlib  # noqa
import surfaces_check as sc  # noqa

res = json.load(open(sys.argv[1]))
L = vlib.lock()
lib, cache = os.environ["FORMA_ASSET_LIB"], os.environ["FORMA_ASSET_CACHE"]
tiles = []
for r in res:
    if "error" in r:
        continue
    m, _ = vlib.normalise(vlib.load_source(cache, L[r["id"]]))
    rec = json.load(open(os.path.join(lib, r["id"] + ".json")))
    W = 300
    lo, hi = m.bounds[0][:2], m.bounds[1][:2]
    s = (W - 20) / max(hi - lo)
    f = lambda p: (10 + (p[0] - lo[0]) * s, W - 10 - (p[1] - lo[1]) * s)
    im = Image.new("RGB", (W, W + 30), "white"); d = ImageDraw.Draw(im)
    zmax = max(m.bounds[1][2], 1e-6)
    order = np.argsort(m.triangles_center[:, 2])
    for k in order[:: max(1, len(order) // 40000)]:
        t = m.triangles[k]
        g = int(230 - 150 * m.triangles_center[k, 2] / zmax)
        d.polygon([f(p) for p in t[:, :2]], fill=(g, g, g))
    for x in r["surfaces"]:
        if x["verdict"] == "missing":
            for p in sc.patches(m):
                if abs(p["z"] - x["own_h"]) < 1e-3 and abs(p["area"] - x["own_area"]) < 1e-3:
                    hp = sc.hull_poly(p["xy"])
                    d.polygon([f(q) for q in hp], outline=(220, 0, 0), width=2)
    for s_ in rec["surfaces"]:
        bad = any(x.get("engine") == s_["name"] and x["verdict"] == "spurious" for x in r["surfaces"])
        col = (255, 140, 0) if bad else (0, 170, 0)
        d.polygon([f(q) for q in s_["outline"]], outline=col, width=2)
        d.text(f(s_["center"]), f'{s_["name"]} {s_["height"]:.2f}', fill=col)
    d.text((4, W + 2), r["id"][:46], fill="black")
    v = [x["verdict"] for x in r["surfaces"]]
    d.text((4, W + 15), f'eng {r["n_engine"]} ok {v.count("ok")} miss {v.count("missing")} spur {v.count("spurious")} area {v.count("wrong_area")}', fill="black")
    tiles.append(im)
cols = 8
rows = (len(tiles) + cols - 1) // cols
S = Image.new("RGB", (300 * cols, 330 * rows), "white")
for k, t in enumerate(tiles):
    S.paste(t, ((k % cols) * 300, (k // cols) * 330))
S.save(sys.argv[2], quality=85)
