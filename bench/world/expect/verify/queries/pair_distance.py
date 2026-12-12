"""Targeted: `ask distance A to B` for box pairs of very unequal size (a wall 8 x 0.1 x 2.6 m and
a small box, random orientation), against the bounded least-squares reference, and against the
distance between the engine's own printed witness points.
usage: python3 pair_distance.py [N] OUT_JSON"""
import os
import json, math, os, random, re, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fq import world, run, part
from refgeo import OBB, dist, parse_len, qaxis, qz

N = int(sys.argv[1]) if len(sys.argv) > 1 else 400
OUT = sys.argv[2] if len(sys.argv) > 2 else None
r = random.Random(int(os.environ.get("SEED", 3)))
nodes = [{"path": "s", "kind": "place"}]; cases = []
for k in range(N):
    ox = (k % 20) * 20.0; oy = (k // 20) * 20.0
    wall = part(f"s/c{k}/wall", (-4, -0.05, 0), (4, 0.05, 2.6), (ox, oy, 0), role="static", mass=500)
    a, b, c = r.uniform(0.1, 1.2), r.uniform(0.1, 1.2), r.uniform(0.1, 1.2)
    kind = k % 4
    if kind == 0:   q = (0, 0, 0, 1)
    elif kind == 1: q = qz(r.uniform(-180, 180))
    else:           q = qaxis((r.gauss(0, 1), r.gauss(0, 1), r.gauss(0, 1)), r.uniform(0, 180))
    x = ox + r.uniform(-5, 5); y = oy + r.choice([-1, 1]) * r.uniform(0.3, 2.0); z = r.uniform(0, 2.5)
    box = part(f"s/c{k}/box", (-a/2, -b/2, -c/2), (a/2, b/2, c/2), (x, y, z), rot=q, mass=1)
    nodes += [{"path": f"s/c{k}", "kind": "group"}, wall, box]
    d0, _, _ = dist(OBB(box), OBB(wall))
    cases.append((k, kind, d0))
reps = run(world(nodes), [f"ask distance s/c{k}/box to s/c{k}/wall" for k, _, _ in cases])
out = {"cases": 0, "agree": 0, "overlap_ref": 0, "wrong_value": 0, "witness_inconsistent": 0, "by_kind_wrong": [0, 0, 0, 0]}
bad = []
for (k, kind, d0), rep in zip(cases, reps):
    m = re.search(r": (gap|overlap) ([^ ]+ m+) exact at \(([-\d.e]+),([-\d.e]+),([-\d.e]+)\) -> \(([-\d.e]+),([-\d.e]+),([-\d.e]+)\)", rep)
    out["cases"] += 1
    if d0 < 1e-9:
        out["overlap_ref"] += 1; continue
    v, tol = parse_len(m.group(2)); v = -v if m.group(1) == "overlap" else v
    pa = np.array([float(m.group(i)) for i in (3, 4, 5)]); pb = np.array([float(m.group(i)) for i in (6, 7, 8)])
    wd = float(np.linalg.norm(pa - pb))
    ok = abs(v - d0) <= tol + 1e-6
    out["agree"] += ok
    if not ok:
        out["wrong_value"] += 1; out["by_kind_wrong"][kind] += 1
        if abs(wd - d0) < 2e-3: out["witness_inconsistent"] += 1
        bad.append({"case": k, "kind": ["aligned", "yaw", "tilt", "tilt"][kind], "ref": round(d0, 5), "engine": v, "witness_dist": round(wd, 4), "reply": rep})
out["worst_abs_err_m"] = max([abs(b["engine"] - b["ref"]) for b in bad] or [0])
out["engine_larger_than_ref"] = sum(b["engine"] > b["ref"] for b in bad)
print(json.dumps(out)); print(json.dumps(bad[:3]))
if OUT: json.dump({"summary": out, "disagreements": bad}, open(OUT, "w"), indent=1)
