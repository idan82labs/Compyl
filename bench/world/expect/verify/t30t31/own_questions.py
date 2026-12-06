"""20 spatial questions of the verifier's own on the T30 world (occlusion, behind/under, fits,
blocks, between), truth from this file's own geometry (no engine code), answered by a scripted
reference through the engine's `ask` surface with the fewest calls we could find.

usage: python3 own_questions.py T30_DIR OUT_JSON   (T30_DIR = expect_bench package OUT/t30)
"""
import json, math, os, re, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "queries"))
from fq import run
from refgeo import OBB, dist, meets, qmat, qz, parse_len
import tiktoken

ENC = tiktoken.get_encoding("o200k_base")
D = sys.argv[1]; OUT = sys.argv[2]
W = json.load(open(os.path.join(D, "world.json")))
QS = json.load(open(os.path.join(D, "questions.json")))

# ---- resolve uses to oriented boxes (world = position + R (scale * local))
nodes = {n["path"]: n for n in W["nodes"]}
B = {}
for p, n in nodes.items():
    if n.get("library") or p.startswith("lib/"):
        continue
    if n.get("kind") == "use":
        lib = nodes[n["part"]]
        m = dict(n); m["box_min"] = lib["box_min"]; m["box_max"] = lib["box_max"]
        B[p] = OBB(m)
    elif n.get("kind") == "part" and "box_min" in n:
        B[p] = OBB(n)

def mat2q(m):
    t = m[0, 0] + m[1, 1] + m[2, 2]
    s = math.sqrt(t + 1) * 2
    if s > 1e-6:
        return [(m[2, 1]-m[1, 2])/s, (m[0, 2]-m[2, 0])/s, (m[1, 0]-m[0, 1])/s, 0.25*s]
    raise ValueError("degenerate")

# cameras of questions.json as camera nodes (look-at, Blender convention: -Z forward, +Y up)
cams = {}
for c in QS["cameras"]:
    e = np.array(c["eye"], float); t = np.array(c["target"], float)
    f = t - e; f /= np.linalg.norm(f); r = np.cross(f, [0, 0, 1]); r /= np.linalg.norm(r); u = np.cross(r, f)
    q = mat2q(np.column_stack([r, u, -f]))
    node = {"path": "cams/" + c["name"], "kind": "camera", "position": list(e), "rotation_xyzw": q,
            "props": {"lens_mm": c["lens_mm"], "sensor_mm": c["sensor_mm"], "res": "1920x1080"}}
    W["nodes"].append(node); cams[c["name"]] = node

def ray_ids(cam, w=320):
    R = qmat(cam["rotation_xyzw"]); o = np.array(cam["position"], float)
    lens = cam["props"]["lens_mm"]; h = round(w * 1080 / 1920); pp = (36.0 / lens) / w
    xs = (np.arange(w) + 0.5 - w/2) * pp; ys = (h/2 - (np.arange(h) + 0.5)) * pp
    X, Y = np.meshgrid(xs, ys)
    d = np.stack([X, Y, -np.ones_like(X)], -1) @ R.T; d /= np.linalg.norm(d, axis=-1, keepdims=True)
    fwd = R @ np.array([0, 0, -1.0])
    best = np.full(X.shape, np.inf); ids = np.full(X.shape, -1); names = list(B)
    first = {}  # per thing: its own depth map (for "behind" questions)
    for k, p in enumerate(names):
        b = B[p]; lo_ = b.R.T @ (o - b.c); dl = d @ b.R
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (-b.h - lo_) / dl; t2 = (b.h - lo_) / dl
        tmin = np.nanmax(np.minimum(t1, t2), -1); tmax = np.nanmin(np.maximum(t1, t2), -1)
        hit = (tmax >= tmin) & (tmax > 0); t = np.where(tmin > 0, tmin, tmax); z = t * (d @ fwd)
        ok = hit & (z > 0.01)
        if ok.any(): first[p] = np.where(ok, z, np.inf)
        upd = ok & (z < best); best = np.where(upd, z, best); ids = np.where(upd, k, ids)
    return ids, names, first

A2 = "building_1/floor_2/apt_2"; A3 = "building_1/floor_2/apt_3"; M2 = "workshop/machine_2"
leaf = lambda p: p.rsplit("/", 1)[1]

def rests_on(x, tol=0.005):
    bx = B[x]; lo, hi = bx.aabb(); out = []
    for p, b in B.items():
        if p == x: continue
        l2, h2 = b.aabb()
        if abs(h2[2] - lo[2]) <= tol and min(hi[0], h2[0]) - max(lo[0], l2[0]) > 1e-3 and min(hi[1], h2[1]) - max(lo[1], l2[1]) > 1e-3:
            out.append(p)
    return out

def resting_on(y, tol=0.005):
    return [p for p in B if p != y and y in rests_on(p, tol)]

cam_l, cam_w = cams["cam_living"], cams["cam_workshop"]
ids_l, names_l, first_l = ray_ids(cam_l)
ids_w, names_w, first_w = ray_ids(cam_w)

def occluders(ids, names, first, subj):
    """Share of subj's own pixels covered by each nearer thing."""
    own = first.get(subj)
    if own is None: return {}, 0
    mask = np.isfinite(own); n = mask.sum(); occ = {}
    for k in np.unique(ids[mask]):
        if k < 0 or names[k] == subj: continue
        occ[names[k]] = float(((ids == k) & mask).sum()) / n
    return occ, n

def behind(ids, names, first, subj):
    """Things whose surfaces lie behind subj on some of subj's visible pixels."""
    vis = ids == names.index(subj)
    out = set()
    for p, dep in first.items():
        if p == subj: continue
        if (np.isfinite(dep) & vis & (dep > first[subj])).any(): out.add(p)
    return out

Q = []  # (id, question, truth, statements, answer_fn, kind)
def add(q, truth, stmts, fn, kind):
    Q.append({"id": len(Q) + 1, "q": q, "truth": truth, "stmts": stmts, "fn": fn, "kind": kind})

names_of = lambda line: [x.strip() for x in line.split(",")]
def parse_supp(rep):
    m = re.search(r"\n\s*1: (.*)", rep)
    return [re.sub(r" [\d.]+ kg.*", "", x).strip() for x in m.group(1).split(", ")] if m else []

# 1-3, 16, 19: what is directly under X
for x in [f"{A2}/living/vase", f"{A3}/living/vase", f"{A2}/living/book_3", f"{M2}/lid", f"{A2}/bedroom/lamp_l"]:
    tr = sorted(leaf(p) for p in rests_on(x))
    add(f"What is directly under {x} (what does it stand on)? (empty if nothing)", tr,
        [f"supported {x}"], lambda r: sorted(leaf(n) for n in parse_supp(r[0]) if "rests on nothing" not in r[0]), "under")
# 4: occlusion: which thing hides most of A3 table from cam_living
occ, n = occluders(ids_l, names_l, first_l, f"{A3}/living/table")
tr = leaf(max(occ, key=occ.get)) if occ else None
def a_hides(r):
    m = re.search(r"hidden by: ([^ ,]+)", r[0]); return m.group(1).split("/")[-1] if m else None
add(f"From camera cam_living, which thing hides the largest part of {A3}/living/table?", tr,
    [f"hides {A3}/living/table from cams/cam_living"], a_hides, "occlusion")
# 5: visible fraction of the table
vis = float((ids_l == names_l.index(f"{A3}/living/table")).sum()) / max(1, np.isfinite(first_l[f"{A3}/living/table"]).sum())
def a_visfrac(r):
    m = re.search(r"visible ([\d.]+)%", r[0]); return float(m.group(1)) / 100 if m else None
add(f"What fraction of {A3}/living/table is visible from cam_living (0-1)?", round(vis, 3),
    [f"visible {A3}/living/table in cams/cam_living"], a_visfrac, "occlusion")
# 6: what is behind the table from cam_living (no verb: the scripted reference has nothing to call)
tr = sorted(leaf(p) for p in behind(ids_l, names_l, first_l, f"{A3}/living/table"))
add(f"Seen from cam_living, which things lie behind {A3}/living/table (farther away, on the table's visible pixels)?",
    tr, [], lambda r: None, "behind")
# 7: what rests on the counter (on) -- 'above'
tr = sorted(leaf(p) for p in resting_on(f"{A2}/kitchen/counter"))
def a_on(r):
    m = re.search(r"on \S+: (.*) \(\d+\)", r[0]); return sorted(x.split("/")[-1] for x in names_of(m.group(1))) if m else []
add(f"Which things stand on {A2}/kitchen/counter?", tr, [f"on {A2}/kitchen/counter budget=400"], a_on, "under")
# 8: door swing obstruction in apt_2 bedroom (truth: own sweep of the leaf, 0.5 deg)
def swing_blockers(door, ang_max=90):
    Dd = B[door]; rest = {p for p in B if p != door and dist(Dd, B[p])[0] <= 0.01}
    near = [p for p in B if p != door and p not in rest and dist(Dd, B[p])[0] < 1.2]
    out = set()
    ax = Dd.R[:, 0]; th = Dd.R[:, 1]
    for hs in (1, -1):
        for side in (1, -1):
            origin = Dd.c + ax * hs * Dd.h[0]; free = -ax * hs; want = th * side
            sgn = 1 if np.dot(np.cross([0, 0, 1], free), want) >= 0 else -1
            for k in range(0, 181):
                Rz = qmat(qz(math.degrees(sgn * math.radians(ang_max) * k / 180)))
                L = OBB({"path": "l", "box_min": list(-Dd.h), "box_max": list(Dd.h),
                         "position": list(origin + Rz @ (Dd.c - origin)), "rotation_xyzw": mat2q(Rz @ Dd.R)})
                for p in near:
                    if p not in out and meets([L.halfspaces(-0.001), B[p].halfspaces(-0.001)]): out.add(p)
    return sorted(leaf(p) for p in out)
for door in [f"{A2}/bedroom/door", f"building_1/floor_3/apt_1/living/door"]:
    tr = swing_blockers(door)
    def a_door(r):
        s = set()
        for line in r[0].splitlines()[2:]:
            m = re.match(r"\s*hinge . opens .: (.*)", line)
            if m and m.group(1) != "clear":
                for seg in m.group(1).split("; "): s.add(seg.split()[0].split("/")[-1])
        return sorted(s)
    add(f"Which things would {door} hit when it swings open 90 degrees either way (any hinge side)?", tr,
        [f"in way of {door}"], a_door, "blocks")
# 10: corridor from living door to sofa, 0.9 m wide
def corridor_hits(a, b, wd):
    pa = []
    for e in (a, b):
        lo, hi = B[e].aabb(); pa.append(np.array([(lo[0]+hi[0])/2, (lo[1]+hi[1])/2, lo[2]]))
    z0 = min(pa[0][2], pa[1][2]); dv = pa[1][:2] - pa[0][:2]; L = np.linalg.norm(dv)
    axv = np.array([dv[0]/L, dv[1]/L, 0]); sd = np.array([-axv[1], axv[0], 0])
    mid = np.array([(pa[0][0]+pa[1][0])/2, (pa[0][1]+pa[1][1])/2, z0 + 1.02])
    C = OBB({"path": "c", "box_min": [-L/2, -wd/2, -1], "box_max": [L/2, wd/2, 1], "position": list(mid),
             "rotation_xyzw": mat2q(np.column_stack([axv, sd, [0, 0, 1]]))})
    return sorted(leaf(p) for p in B if p not in (a, b) and meets([C.halfspaces(-0.001), B[p].halfspaces(-0.001)]))
tr = corridor_hits(f"{A2}/living/door", f"{A2}/living/sofa", 0.9)
def a_corr(r):
    return sorted(l.split()[0].split("/")[-1] for l in r[0].splitlines()[2:] if l.strip())
add(f"Is a straight 0.9 m wide, 2 m high walkway from {A2}/living/door to {A2}/living/sofa blocked, and by what?", tr,
    [f"in way of corridor from {A2}/living/door to {A2}/living/sofa width=0.9m"], a_corr, "blocks")
# 11: does the fridge fit (footprint) in the gap between stool_3 and wall_e of A2 kitchen (along x)?
s3 = B[f"{A2}/kitchen/stool_3"].aabb(); we = B[f"{A2}/kitchen/wall_e"].aabb(); fr = B[f"{A2}/kitchen/fridge"]
gap = we[0][0] - s3[1][0]; tr = bool(min(2 * fr.h[0], 2 * fr.h[1]) <= gap)
def a_fit(r):
    m = re.search(r"gap ([^ ]+ m+)", r[0]); g = parse_len(m.group(1))[0] if m else None
    m2 = re.search(r"own frame ([\d.]+)x([\d.]+)x", r[1]); s = min(float(m2.group(1)), float(m2.group(2))) if m2 else None
    return None if g is None or s is None else bool(s <= g)
add(f"Would {A2}/kitchen/fridge fit, standing, in the free gap between {A2}/kitchen/stool_3 and {A2}/kitchen/wall_e?",
    tr, [f"distance {A2}/kitchen/stool_3 to {A2}/kitchen/wall_e", f"size {A2}/kitchen/fridge"], a_fit, "fits")
# 12: nearest thing to the living table that does not touch it
t = f"{A2}/living/table"
ds = sorted((dist(B[t], B[p])[0], p) for p in B if p != t)
ds = [x for x in ds if x[0] > 0.005]
tr = leaf(ds[0][1])
def a_clear(r):
    m = re.search(r"clearance \S+ to (\S+):", r[0]); return m.group(1).split("/")[-1] if m else None
add(f"Which thing not touching {t} is nearest to it?", tr, [f"clearance {t}"], a_clear, "near")
# 13: between bed and wardrobe of A2 bedroom
def between(a, b):
    from refgeo import hull_halfspaces
    pts = np.vstack([B[a].corners(), B[b].corners()]); H = hull_halfspaces(pts)
    return sorted(leaf(p) for p in B if p not in (a, b) and min(B[p].h) > 0.001 and meets([(H[0], H[1] - 0.001), B[p].halfspaces(-0.001)]))
tr = between(f"{A2}/bedroom/bed", f"{A2}/bedroom/wardrobe")
def a_betw(r):
    return sorted(l.split()[0].split("/")[-1] for l in r[0].splitlines()[2:] if l.strip())
add(f"What lies between {A2}/bedroom/bed and {A2}/bedroom/wardrobe?", tr,
    [f"between {A2}/bedroom/bed and {A2}/bedroom/wardrobe budget=600"], a_betw, "between")
# 14: reach: person standing in the living doorway reaching book_5 on the wall shelf
dl, dh = B[f"{A2}/living/door"].aabb()
rect = OBB({"path": "r", "box_min": [dl[0], dl[1], dl[2] + 1.45], "box_max": [dh[0], dh[1], dl[2] + 1.45], "position": [0, 0, 0]})
tr = bool(0.7 - dist(rect, B[f"{A2}/living/book_5"])[0] >= 0)
add(f"Can a person standing in {A2}/living/door (arm 0.7 m, shoulder 1.45 m) reach {A2}/living/book_5?", tr,
    [f"reach {A2}/living/book_5 from {A2}/living/door"], lambda r: ("can reach" in r[0]) if "reach" in r[0] else None, "reach")
# 15: taller of bookcase and wardrobe (heights)
hb = 2 * B[f"{A2}/living/bookcase"].h[2]; hw = 2 * B[f"{A2}/bedroom/wardrobe"].h[2]
tr = "bookcase" if hb > hw else "wardrobe"
def a_tall(r):
    a = float(re.search(r"x([\d.]+) m exact", r[0]).group(1)); b = float(re.search(r"x([\d.]+) m exact", r[1]).group(1))
    return "bookcase" if a > b else "wardrobe"
add(f"Which is taller, {A2}/living/bookcase or {A2}/bedroom/wardrobe?", tr,
    [f"size {A2}/living/bookcase", f"size {A2}/bedroom/wardrobe"], a_tall, "compare")
# 17: occluder of the can from cam_workshop
M3 = "workshop/machine_3"  # the machine cam_workshop looks at
occ, n = occluders(ids_w, names_w, first_w, f"{M3}/can")
tr = leaf(max(occ, key=occ.get)) if occ else None
add(f"From cam_workshop, which thing hides most of {M3}/can?", tr, [f"hides {M3}/can from cams/cam_workshop"], a_hides, "occlusion")
# 18: is the can behind the lid seen from cam_workshop (lid hides any of it)?
tr = bool(occ.get(f"{M3}/side_l", 0) > 0)
add(f"Seen from cam_workshop, is {M3}/can (partly) behind {M3}/side_l?", tr,
    [f"hides {M3}/can from cams/cam_workshop"], lambda r: ("side_l" in r[0].split("hidden by")[-1]) if "hidden by" in r[0] else None, "behind")
# 20: if the sofa moved 0.5 m towards -y, would it hit the table?
s = B[f"{A2}/living/sofa"].aabb(); tb = B[f"{A2}/living/table"].aabb()
xo = min(s[1][0], tb[1][0]) - max(s[0][0], tb[0][0]) > 0
tr = bool(xo and (s[0][1] - tb[1][1]) < 0.5)
def a_move(r):
    m = re.search(r"gap ([^ ]+ m+) exact at \(([-\d.]+),([-\d.]+),[-\d.]+\) -> \(([-\d.]+),([-\d.]+),", r[0])
    if not m: return None
    # gap along y only if the witness points share x (overlap in x); the reference reads the witnesses
    g = parse_len(m.group(1))[0]; same_x = abs(float(m.group(2)) - float(m.group(4))) < 1e-3
    return bool(same_x and g < 0.5)
add(f"If {A2}/living/sofa were moved 0.5 m in -y, would it hit {A2}/living/table?", tr,
    [f"distance {A2}/living/sofa to {A2}/living/table"], a_move, "what-if")
# 21 (replaces none): which room is chair_4 of apt_2 living geometrically in (by floor footprint)
assert len(Q) == 20, len(Q)

stmts = []
for q in Q:
    q["ix"] = list(range(len(stmts), len(stmts) + len(q["stmts"])))
    stmts += ["ask " + s for s in q["stmts"]]
path = "/tmp/claude-0/s/410392369794/scratchpad/q/t30_with_cams.json"
reps = run(W, stmts, path=path)
res = []
for q in Q:
    r = [reps[i] for i in q["ix"]]
    try:
        a = q["fn"](r) if q["stmts"] else None
    except Exception as ex:
        a = f"parse error {ex!r}"
    ok = bool(q["stmts"]) and (abs(a - q["truth"]) <= 0.05 if isinstance(q["truth"], float) and a is not None else a == q["truth"])
    tok_out = sum(len(ENC.encode(x)) for x in r); tok_in = sum(len(ENC.encode(s)) for s in q["stmts"])
    res.append({"id": q["id"], "kind": q["kind"], "question": q["q"], "truth": q["truth"], "answer": a,
                "correct": ok, "calls": len(q["stmts"]), "verb": bool(q["stmts"]), "tokens_in": tok_in,
                "tokens_out": tok_out, "replies": r})
for x in res: x["correct"] = bool(x["correct"])
summary = {"correct": sum(x["correct"] for x in res), "of": len(res), "no_verb": sum(not x["verb"] for x in res),
           "calls": sum(x["calls"] for x in res), "tokens_o200k": sum(x["tokens_in"] + x["tokens_out"] for x in res),
           "wrong": [(x["id"], x["kind"], x["truth"], x["answer"]) for x in res if not x["correct"]]}
json.dump({"summary": summary, "results": res}, open(OUT, "w"), indent=1, default=str)
print(json.dumps(summary, default=str))
