"""Targeted: `ask on T` / `ask supported X` for yawed boxes near a yawed table's corner.
Reference: exact footprint polygons (both boxes are yaw-only), contact when X's bottom is at
T's top (|dz| <= 2 mm) and the footprints overlap with area > 1 mm^2.
usage: python3 on_yaw.py [N] OUT_JSON"""
import os
import json, math, os, random, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fq import world, run, part
from refgeo import OBB, dist, footprint, poly_area_clip, qz

N = int(sys.argv[1]) if len(sys.argv) > 1 else 300
OUT = sys.argv[2] if len(sys.argv) > 2 else None
r = random.Random(int(os.environ.get("SEED", 7)))
nodes = [{"path": "site", "kind": "place"}]
cases = []
for k in range(N):
    ox = (k % 20) * 5.0; oy = (k // 20) * 5.0
    tw, td, th = r.uniform(0.8, 1.6), r.uniform(0.6, 1.0), r.uniform(0.6, 0.9)
    ty = r.uniform(0, 45)
    T = part(f"site/c{k}/table", (-tw/2, -td/2, 0), (tw/2, td/2, th), (ox, oy, 0), rot=qz(ty), role="static", mass=30)
    a, b, c = r.uniform(0.05, 0.3), r.uniform(0.05, 0.3), r.uniform(0.05, 0.3)
    iy = r.uniform(0, 90)
    # a point near a corner of the table, in table coordinates
    u = (tw/2 + r.uniform(-0.1, 0.25)) * r.choice([-1, 1]); v = (td/2 + r.uniform(-0.1, 0.25)) * r.choice([-1, 1])
    ct, st = math.cos(math.radians(ty)), math.sin(math.radians(ty))
    X = part(f"site/c{k}/item", (-a/2, -b/2, 0), (a/2, b/2, c), (ox + ct*u - st*v, oy + st*u + ct*v, th), rot=qz(iy), mass=1)
    nodes += [{"path": f"site/c{k}", "kind": "group"}, T, X]
    area = poly_area_clip(footprint(OBB(X)), footprint(OBB(T)))
    gap = dist(OBB(X), OBB(T))[0]
    cases.append((k, area, gap))
stmts = []
for k, _, _ in cases:
    stmts += [f"ask on site/c{k}/table", f"ask supported site/c{k}/item"]
reps = run(world(nodes), stmts)
res = {"agree": 0, "false_on": 0, "missed_on": 0, "band": 0}
bad = []
for (k, area, gap), ron, rsup in zip(cases, reps[0::2], reps[1::2]):
    eng = "item" in ron.splitlines()[1]
    ref = area > 1e-6
    if 0 < area <= 1e-6:
        res["band"] += 1; continue
    if eng == ref:
        res["agree"] += 1
    elif eng and not ref:
        res["false_on"] += 1
        bad.append({"case": k, "gap_m": round(gap, 4), "on": ron.splitlines()[1].strip(), "supported": rsup.splitlines()[1].strip()})
    else:
        res["missed_on"] += 1
        bad.append({"case": k, "area": area, "on": ron.splitlines()[1].strip(), "supported": rsup.splitlines()[1].strip()})
res["max_gap_of_false_on_m"] = max([b.get("gap_m", 0) for b in bad] or [0])
res["false_on_called_stable"] = sum(1 for b in bad if "gap_m" in b and "stable" in b["supported"] and "NOT" not in b["supported"])
print(json.dumps(res)); print(json.dumps(bad[:3]))
if OUT:
    json.dump({"summary": res, "disagreements": bad}, open(OUT, "w"), indent=1)
