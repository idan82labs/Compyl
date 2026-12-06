#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Static stability of the default pose, by our own geometry: COM (exact or voxel fill, vlib)
projected onto the floor, distance inside the convex hull of the points within 1 mm of the
lowest point (negative = outside, tips).  python static_margin.py id,id,...  (env FORMA_ASSET_CACHE)"""
import json, os, sys
import numpy as np
from scipy.spatial import ConvexHull
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlib  # noqa

L = vlib.lock()
out = []
for aid in sys.argv[1].split(","):
    m, _ = vlib.normalise(vlib.load_source(os.environ["FORMA_ASSET_CACHE"], L[aid]))
    com, vol, how = vlib.com_and_volume(m)
    h = m.convex_hull.vertices
    base = h[h[:, 2] <= 0.001][:, :2]
    if len(base) < 3:
        out.append({"id": aid, "margin_mm": None, "contacts": len(base)}); continue
    hull = ConvexHull(base)
    d = min(-(eq[:2] @ com[:2] + eq[2]) for eq in hull.equations)  # inside distance
    out.append({"id": aid, "com_how": how, "com": [round(x, 4) for x in com], "margin_mm": round(1000 * d, 1)})
print(json.dumps(out, indent=0))
