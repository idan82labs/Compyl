"""Targeted edge classes (each 100 cases): (1) `inside X` for a thing resting on another
(exact face contact) -- reference: no containment (only boundary points shared);
(2) set clearance whose nearest neighbour is a zero-size thing (a point / a flat sheet) --
reference: exact distance; (3) `inside X` when X sits geometrically in room B but is listed
under room A; (4) `on G` / `touching G` asked of an object made of parts (a group);
(5) huge things (1 km slab) next to small ones: distance and clearance.
usage: python3 edge_cases.py OUT_JSON"""
import os
import json, os, random, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fq import world, run, part
from refgeo import OBB, dist, parse_len, qz
import re
OUT = sys.argv[1]
r = random.Random(int(os.environ.get("SEED", 11)))
res = {}
# (1) resting contact read as containment
nodes = [{"path": "s", "kind": "place"}]; st = []
for k in range(100):
    a = r.uniform(0.3, 1.0); b = r.uniform(0.05, 0.25)
    nodes += [part(f"s/c{k}/block", (-a/2, -a/2, 0), (a/2, a/2, a), (k * 3.0, 0, 0), role="static", mass=10),
              part(f"s/c{k}/cup", (-b/2, -b/2, 0), (b/2, b/2, b), (k * 3.0 + r.uniform(-0.1, 0.1), r.uniform(-0.1, 0.1), a), mass=0.3)]
    st.append(f"ask inside s/c{k}/cup")
reps = run(world(nodes), st)
res["resting_reported_inside"] = sum("inside block" in x or "inside c" in x.split("\n", 2)[-1] for x in reps)
res["resting_reported_inside_example"] = reps[0]
# (2) zero-size nearest neighbour in set clearance
nodes = [{"path": "s", "kind": "place"}]; st = []; ref = []
for k in range(100):
    a = r.uniform(0.2, 0.6); ox = k * 10.0
    dz = r.uniform(0.3, 1.0); dfar = dz + r.uniform(0.3, 1.0)
    zero = (0.0, 0.0, 0.0) if k % 2 == 0 else (0.3, 0.2, 0.0)
    nodes += [part(f"s/c{k}/box", (-a/2, -a/2, 0), (a/2, a/2, a), (ox, 0, 0), mass=5),
              part(f"s/c{k}/zero", tuple(-x/2 for x in zero), tuple(x/2 for x in zero), (ox + a/2 + dz, 0, a/2), mass=0.01),
              part(f"s/c{k}/far", (-0.1, -0.1, 0), (0.1, 0.1, 0.2), (ox - a/2 - dfar - 0.1, 0, 0), mass=1)]
    st.append(f"ask clearance s/c{k}/box"); ref.append(("zero", dz if k % 2 == 0 else dz - 0.15))
reps = run(world(nodes), st)
res["zero_nearest_found"] = sum(" to zero:" in x or "zero:" in x.splitlines()[1] for x in reps)
res["zero_nearest_cases"] = len(reps)
res["zero_example"] = reps[0]
# (3) hierarchy vs geometry for `inside`
nodes = [{"path": "s", "kind": "place"}]; st = []
for k in range(50):
    ox = k * 20.0
    for room, x0 in (("room_a", 0.0), ("room_b", 6.0)):
        nodes += [{"path": f"s/c{k}/{room}", "kind": "place"},
                  part(f"s/c{k}/{room}/floor", (0, 0, -0.2), (5, 5, 0), (ox + x0, 0, 0), role="static", mass=1000),
                  part(f"s/c{k}/{room}/wall", (0, 0, 0), (5, 0.1, 2.5), (ox + x0, -0.1, 0), role="static", mass=100)]
    nodes.append(part(f"s/c{k}/room_a/chair", (-0.2, -0.2, 0), (0.2, 0.2, 0.9), (ox + 8.5, 2.5, 0), mass=5))
    st.append(f"ask inside s/c{k}/room_a/chair")
reps = run(world(nodes), st)
res["moved_chair_says_room_b"] = sum("room_b" in x for x in reps)
res["moved_chair_says_room_a"] = sum("within room_a" in x or "< room_a" in x for x in reps)
res["moved_chair_cases"] = len(reps); res["moved_chair_example"] = reps[0]
# (4) relations asked of an object made of parts (desk group: top on legs, a mug on the top)
nodes = [{"path": "s", "kind": "place"}, part("s/floor", (-50, -50, -0.2), (50, 50, 0), (0, 0, 0), role="static", mass=1e5)]; st = []
for k in range(50):
    ox = -45 + k * 1.8
    nodes += [{"path": f"s/desk_{k}", "kind": "group"},
              part(f"s/desk_{k}/leg_1", (-0.02, -0.3, 0), (0.02, 0.3, 0.7), (ox - 0.6, 0, 0), mass=3),
              part(f"s/desk_{k}/leg_2", (-0.02, -0.3, 0), (0.02, 0.3, 0.7), (ox + 0.6, 0, 0), mass=3),
              part(f"s/desk_{k}/top", (-0.7, -0.4, 0), (0.7, 0.4, 0.03), (ox, 0, 0.7), mass=15),
              part(f"s/mug_{k}", (-0.04, -0.04, 0), (0.04, 0.04, 0.1), (ox, 0, 0.73), mass=0.3)]
    st += [f"ask on s/desk_{k}", f"ask touching s/desk_{k}"]
reps = run(world(nodes), st)
res["on_group_finds_mug"] = sum("mug" in x for x in reps[0::2]); res["on_group_cases"] = len(reps) // 2
res["touching_group_finds_floor_or_mug"] = sum(("floor" in x or "mug" in x) for x in reps[1::2])
res["group_example"] = reps[0] + " || " + reps[1]
# (5) huge: 1 km slab, small things on and near it
nodes = [{"path": "s", "kind": "place"}, part("s/slab", (-500, -500, -1), (500, 500, 0), (0, 0, 0), role="static", mass=1e9)]
st = []; refs = []
for k in range(100):
    a = r.uniform(0.01, 0.5); x, y = r.uniform(-499, 499), r.uniform(-499, 499); h = r.uniform(0.001, 3.0)
    p = part(f"s/t{k}", (-a/2, -a/2, 0), (a/2, a/2, a), (x, y, h), mass=1)
    nodes.append(p); st.append(f"ask distance s/t{k} to s/slab"); refs.append(h)
reps = run(world(nodes), st)
errs = []
for x, h in zip(reps, refs):
    m = re.search(r"gap ([^ ]+ m+)", x)
    v, tol = parse_len(m.group(1)) if m else (float("nan"), 0)
    errs.append(abs(v - h) - tol)
res["huge_distance_cases"] = len(errs); res["huge_distance_beyond_print_tol"] = sum(e > 1e-9 for e in errs)
res["huge_distance_worst_excess_m"] = max(errs)
print(json.dumps({k: v for k, v in res.items() if "example" not in k}))
json.dump(res, open(OUT, "w"), indent=1)
