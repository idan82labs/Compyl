"""Verifier's own references for the engine's query verbs on worlds generated here.

usage: python3 ref_verbs.py [N_SCENES] [OUT_JSON]
Each scene is a room (randomly yawed: a rotated room), L-shaped (non-convex) by its walls,
with tables, things resting on them at random yaw, tilted things, a nested assembly
(group/group/group), exactly touching pairs, zero-size things, sometimes a 1 km ground,
a door in a wall, an actor and a camera. Every verb is asked through the engine's text
surface (`ask ...`), every answer is graded against geometry computed here (refgeo.py).
"""
import json, math, random, re, sys, os, collections
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fq import world, run, part
from refgeo import (OBB, dist, meets, hull_halfspaces, poly_area_clip, footprint, qmat, qz,
                    qaxis, parse_len)

N = int(sys.argv[1]) if len(sys.argv) > 1 else 220
OUT = sys.argv[2] if len(sys.argv) > 2 else None
TOL_C = 0.002  # contact_tol_m
PEN = 0.001

def qmul(a, b):
    x1, y1, z1, w1 = a; x2, y2, z2, w2 = b
    return (w1*x2 + x1*w2 + y1*z2 - z1*y2, w1*y2 - x1*z2 + y1*w2 + z1*x2,
            w1*z2 + x1*y2 - y1*x2 + z1*w2, w1*w2 - x1*x2 - y1*y2 - z1*z2)

def mat2q(m):
    t = m[0, 0] + m[1, 1] + m[2, 2]
    if t > 0:
        s = math.sqrt(t + 1) * 2
        return ((m[2, 1]-m[1, 2])/s, (m[0, 2]-m[2, 0])/s, (m[1, 0]-m[0, 1])/s, 0.25*s)
    i = int(np.argmax([m[0, 0], m[1, 1], m[2, 2]]))
    if i == 0:
        s = math.sqrt(1 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        return (0.25*s, (m[0, 1]+m[1, 0])/s, (m[0, 2]+m[2, 0])/s, (m[2, 1]-m[1, 2])/s)
    if i == 1:
        s = math.sqrt(1 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        return ((m[0, 1]+m[1, 0])/s, 0.25*s, (m[1, 2]+m[2, 1])/s, (m[0, 2]-m[2, 0])/s)
    s = math.sqrt(1 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
    return ((m[0, 2]+m[2, 0])/s, (m[1, 2]+m[2, 1])/s, 0.25*s, (m[1, 0]-m[0, 1])/s)

class Scene:
    """Builds nodes in a room frame, then yaws the whole room by `yaw` about the origin."""
    def __init__(self, rnd, yaw):
        self.r = rnd; self.yaw = yaw; self.q0 = qz(yaw); self.R0 = qmat(self.q0)
        self.nodes = [{"path": "site", "kind": "place"}, {"path": "site/room", "kind": "place"}]
        self.parts = {}
    def add(self, path, dims, pos, q=(0, 0, 0, 1), role="dynamic", mass=None, base=True, **kw):
        dx, dy, dz = dims
        lo = (-dx/2, -dy/2, 0.0 if base else -dz/2); hi = (dx/2, dy/2, dz if base else dz/2)
        p = self.R0 @ np.array(pos, float)
        n = part(path, lo, hi, tuple(p), rot=qmul(self.q0, q), role=role,
                 mass=mass if mass is not None else round(max(dx*dy*dz, 1e-6) * 500, 6), **kw)
        self.nodes.append(n); self.parts[path] = n
        return n
    def free(self, n, ignore=()):
        """True when the new node's AABB keeps 1 cm from every other part (except `ignore`)."""
        lo, hi = OBB(n).aabb()
        for p, m in self.parts.items():
            if p == n["path"] or p in ignore or p.startswith("site/hall/floor") or p in ("site/room/floor", "site/ground"):
                continue
            a, b = OBB(m).aabb()
            if np.all(lo < b + 0.01) and np.all(a < hi + 0.01):
                return False
        return True
    def drop(self, path):
        self.nodes = [n for n in self.nodes if n.get("path") != path]; del self.parts[path]
    def group(self, path):
        self.nodes.append({"path": path, "kind": "group"})

def build(seed):
    r = random.Random(seed)
    yaw = r.choice([0.0, r.uniform(-180, 180)])
    s = Scene(r, yaw)
    huge = seed % 7 == 0
    if huge:
        s.add("site/ground", (1000.0, 1000.0, 1.0), (0, 0, -1.2), role="static", mass=1e9)
    s.add("site/room/floor", (8.0, 6.0, 0.2), (0, 0, -0.2), role="static", mass=8000)
    # L-shaped room: walls on three sides and a notch (non-convex).
    s.add("site/room/wall_s", (8.0, 0.1, 2.6), (0, -3.05, 0), role="static", mass=500)
    s.add("site/room/wall_w", (0.1, 6.0, 2.6), (-4.05, 0, 0), role="static", mass=500)
    s.add("site/room/notch_a", (3.0, 0.1, 2.6), (2.5, 1.0, 0), role="static", mass=200)
    s.add("site/room/notch_b", (0.1, 2.0, 2.6), (1.0, 2.0, 0), role="static", mass=200)
    things = []
    tables = []
    for t in range(r.randint(1, 3)):
        w, d, h = r.uniform(0.8, 1.6), r.uniform(0.6, 1.0), r.uniform(0.6, 0.9)
        x, y = -3.0 + 1.9 * t, r.uniform(-2.2, -0.6)
        ty = r.choice([0.0, 0.0, r.uniform(-40, 40)])
        n = s.add(f"site/room/table_{t+1}", (w, d, h), (x, y, 0), qz(ty), role=r.choice(["static", "dynamic"]))
        tables.append((n, (x, y, h, w, d, ty)))
        things.append(n["path"])
        # things resting on the table, some near the edge or corner (yawed).
        for k in range(r.randint(1, 4)):
            a, b, c = r.uniform(0.05, 0.35), r.uniform(0.05, 0.35), r.uniform(0.02, 0.4)
            iy = r.uniform(-90, 90)
            # local position on the table top (may overhang the edge or miss it at a corner)
            u = r.uniform(-0.7, 0.7) * w; v = r.uniform(-0.7, 0.7) * d
            if r.random() < 0.3:  # corner case: diagonal near a corner
                u = (w/2 + r.uniform(-0.05, 0.2)) * r.choice([-1, 1]); v = (d/2 + r.uniform(-0.05, 0.2)) * r.choice([-1, 1])
                iy = 45 + r.uniform(-5, 5)
            ct, st = math.cos(math.radians(ty)), math.sin(math.radians(ty))
            px, py = x + ct*u - st*v, y + st*u + ct*v
            on_floor_if_missed = h
            n2 = s.add(f"site/room/table_{t+1}_item_{k+1}", (a, b, c), (px, py, on_floor_if_missed), qz(ty + iy))
            if not s.free(n2, ignore=[n["path"]]):
                s.drop(n2["path"]); continue
            things.append(n2["path"])
    # Free things on the floor, some tilted (rotation about a horizontal axis), some touching.
    for k in range(r.randint(3, 7)):
        a, b, c = r.uniform(0.1, 0.8), r.uniform(0.1, 0.8), r.uniform(0.1, 1.2)
        x, y = r.uniform(-3.5, 3.5), r.uniform(-2.5, 0.8)
        if r.random() < 0.3:
            ax = (math.cos(r.uniform(0, 6.28)), math.sin(r.uniform(0, 6.28)), 0)
            q = qmul(qz(r.uniform(-180, 180)), qaxis(ax, r.uniform(5, 60)))
            n = s.add(f"site/room/crate_{k+1}", (a, b, c), (x, y, max(a, b, c) * 0.8), q, base=False)
        else:
            n = s.add(f"site/room/crate_{k+1}", (a, b, c), (x, y, 0), qz(r.uniform(-180, 180)))
        if not s.free(n):
            s.drop(n["path"]); continue
        things.append(n["path"])
    # Exactly touching pair: shared face (and sometimes only an edge) on the floor.
    a = r.uniform(0.2, 0.5); x0, y0 = r.uniform(-3.0, 3.0), r.uniform(-2.4, 0.4)
    for _ in range(50):
        n = s.add("site/room/pair_a", (2*a, a, a), (x0 + a/2, y0 + a/2, 0))
        ok = s.free(n); s.drop("site/room/pair_a")
        if ok: break
        x0, y0 = r.uniform(-3.0, 3.0), r.uniform(-2.4, 0.4)
    s.add("site/room/pair_a", (a, a, a), (x0, y0, 0))
    if r.random() < 0.5:
        s.add("site/room/pair_b", (a, a, a), (x0 + a, y0, 0))  # shared face
    else:
        s.add("site/room/pair_b", (a, a, a), (x0 + a, y0 + a, 0))  # shared edge only
    things += ["site/room/pair_a", "site/room/pair_b"]
    # Zero-size things: a flat sheet (zero height) on the floor, a point.
    for nm, dims, z in (("sheet", (0.3, 0.2, 0.0), 0.0), ("point", (0.0, 0.0, 0.0), r.uniform(0.5, 2.0))):
        for _ in range(50):
            n = s.add(f"site/room/{nm}", dims, (r.uniform(-3, 3), r.uniform(-2.5, 0.5), z), mass=0.01)
            if s.free(n): break
            s.drop(n["path"])
    # Nested assembly: rig/frame/arm/{seg_1,seg_2}, rig/frame/base, rig/lamp
    for p in ["site/room/rig", "site/room/rig/frame", "site/room/rig/frame/arm"]:
        s.group(p)
    rx, ry = r.uniform(2.0, 3.4), r.uniform(1.4, 2.4)  # inside the notch's far side (x > 1, y > 1)
    s.add("site/room/rig/frame/base", (0.4, 0.4, 0.1), (rx, ry, 0), mass=r.uniform(5, 15))
    s.add("site/room/rig/frame/arm/seg_1", (0.05, 0.05, 0.8), (rx, ry, 0.1), mass=r.uniform(0.5, 2))
    s.add("site/room/rig/frame/arm/seg_2", (0.6, 0.05, 0.05), (rx + 0.275, ry, 0.9), mass=r.uniform(0.5, 2))
    s.add("site/room/rig/lamp", (0.2, 0.2, 0.15), (rx + 0.5, ry, 0.95), mass=r.uniform(0.5, 3))
    # A cylinder (24-sided prism in the engine), far away, used for volume only.
    s.add("site/store/can", (r.uniform(0.05, 0.6), r.uniform(0.05, 0.6), r.uniform(0.1, 1.0)), (60, 60, 0), mass=1.0, shape="cylinder")
    # A solid vault box with a gem fully inside and a pin half in.
    vx, vy = r.uniform(-3.0, 0.0), r.uniform(1.4, 2.4)
    s.add("site/room/vault", (0.6, 0.6, 0.6), (vx, vy, 0), qz(r.uniform(-90, 90)))
    s.add("site/room/vault_gem", (0.1, 0.1, 0.1), (vx + r.uniform(-0.15, 0.15), vy + r.uniform(-0.15, 0.15), 0.25))
    s.add("site/room/vault_pin", (0.04, 0.04, 0.4), (vx, vy, 0.5))
    # Door leaf in the south wall gap and obstacles near it (separate area: x in 5.5..9).
    s.add("site/hall/floor", (4.0, 4.0, 0.2), (7.5, -3.0, -0.2), role="static", mass=3000)
    s.add("site/hall/wall_a", (1.0, 0.1, 2.4), (6.0, -3.0, 0), role="static")
    s.add("site/hall/wall_b", (1.5, 0.1, 2.4), (8.25, -3.0, 0), role="static")
    s.add("site/hall/door_1", (0.9, 0.04, 2.1), (7.0, -3.0, 0.005), role="static")
    for k in range(3):
        a, b, c = r.uniform(0.1, 0.5), r.uniform(0.1, 0.5), r.uniform(0.2, 1.0)
        x = r.uniform(5.9, 8.2); y = -3.0 + r.choice([-1, 1]) * r.uniform(0.1, 1.2)
        if abs(y + 3.0) < b/2 + 0.07:
            y = -3.0 + math.copysign(b/2 + 0.08, y + 3.0)
        n = s.add(f"site/hall/thing_{k+1}", (a, b, c), (x, y, 0), qz(r.uniform(-90, 90)))
        if not s.free(n): s.drop(n["path"])
    # Actor and camera.
    ax_, ay_ = r.uniform(-3, 3), r.uniform(-2.5, 0.5)
    s.nodes.append({"path": "site/room/ann", "kind": "actor",
                    "position": list(s.R0 @ np.array([ax_, ay_, 0.0]))})
    eye = np.array([r.uniform(-3.5, 3.5), r.uniform(-2.8, -1.5), r.uniform(1.2, 2.4)])
    tgt = np.array([r.uniform(-2, 2), r.uniform(-1, 1), r.uniform(0.2, 0.8)])
    eye_w = s.R0 @ eye; tgt_w = s.R0 @ tgt
    f = tgt_w - eye_w; f /= np.linalg.norm(f)
    rt = np.cross(f, [0, 0, 1]); rt /= np.linalg.norm(rt); up = np.cross(rt, f)
    m = np.column_stack([rt, up, -f])
    lens = r.choice([24.0, 35.0, 50.0])
    s.nodes.append({"path": "site/room/cam", "kind": "camera", "position": list(eye_w),
                    "rotation_xyzw": list(mat2q(m)), "props": {"lens_mm": lens}})
    return s, things, tables

# ---------------------------------------------------------------- grading helpers
def short_to_path(name, paths):
    c = [p for p in paths if p == name or p.endswith("/" + name)]
    return c[0] if len(c) == 1 else None

def things_of(s):
    return {p: OBB(n) for p, n in s.parts.items()}

def ray_cast(cam_node, obbs, w=160):
    """Own ray caster, Blender camera model: looks along local -Z, +Y up; sensor 36 mm fitted to
    the wider image axis (sensor_fit AUTO); pixel centres; resolution 1920x1080 -> 160x90."""
    R = qmat(cam_node["rotation_xyzw"]); o = np.array(cam_node["position"], float)
    lens = float(cam_node["props"].get("lens_mm", 50.0)); h = round(w * 1080 / 1920)
    pp = (36.0 / lens) / w
    xs = (np.arange(w) + 0.5 - w/2) * pp; ys = (h/2 - (np.arange(h) + 0.5)) * pp
    X, Y = np.meshgrid(xs, ys)
    d = np.stack([X, Y, -np.ones_like(X)], -1) @ R.T
    d /= np.linalg.norm(d, axis=-1, keepdims=True)
    depth = np.full(X.shape, np.inf); ids = np.full(X.shape, -1)
    fwd = R @ np.array([0, 0, -1.0])
    names = list(obbs)
    for k, p in enumerate(names):
        b = obbs[p]
        lo_ = (b.R.T @ (o - b.c)); dl = d @ b.R  # local origin and directions
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (-b.h - lo_) / dl; t2 = (b.h - lo_) / dl
        tmin = np.nanmax(np.minimum(t1, t2), axis=-1); tmax = np.nanmin(np.maximum(t1, t2), axis=-1)
        # degenerate axes (zero size): slab of zero width is hit only at its plane
        hit = (tmax >= tmin) & (tmax > 0)
        t = np.where(tmin > 0, tmin, tmax)
        z = t * (d @ fwd)  # depth along the view axis (near clip 0.01)
        ok = hit & (z > 0.01) & (z < depth)
        depth = np.where(ok, z, depth); ids = np.where(ok, k, ids)
    return ids, names

def main():
    stats = collections.defaultdict(lambda: collections.Counter())
    worst = collections.defaultdict(float)
    fails = collections.defaultdict(list)
    edge = collections.defaultdict(lambda: collections.Counter())
    seeds = [int(x) for x in os.environ["SEEDS"].split(",")] if os.environ.get("SEEDS") else range(N)
    for seed in seeds:
        s, things, tables = build(seed)
        w = world(s.nodes, title=f"verify_q_{seed}")
        ob = things_of(s)
        paths = list(s.parts)
        allp = paths + ["site/room/ann", "site/room/cam"]
        r = random.Random(1000 + seed)
        Q = []; G = []  # statements and graders
        def ask(stmt, grader, tag=None):
            Q.append("ask " + stmt); G.append((grader, tag, stmt))
        room_things = [p for p in paths if p.startswith("site/room/") and "floor" not in p and "wall" not in p and "notch" not in p]
        paths_geo = paths
        # 1 distance (random pair, including zero-size and touching)
        a, b = r.sample(room_things, 2)
        def g_dist(rep, a=a, b=b):
            m = re.search(r": (gap|overlap) ([^ ]+ m+)", rep)
            if not m: return False, f"unparsed {rep!r}"
            v, tol = parse_len(m.group(2)); v = -v if m.group(1) == "overlap" else v
            d0, _, _ = dist(ob[a], ob[b])
            if d0 < 1e-9:  # overlapping or touching: engine gives depth; only check sign/zero
                return v <= tol + 1e-6, f"ref meets, engine {v}"
            return abs(v - d0) <= tol + 1e-6, f"ref {d0:.6f} engine {v:.6f}"
        ask(f"distance {a} to {b}", g_dist, edge_tag(a, b))
        # 2 clearance of a thing against everything (excluding resting contacts)
        a = r.choice([p for p in room_things if "vault" not in p])
        def g_clear(rep, a=a):
            m = re.search(r"clearance (\S+) to (\S+): (gap|overlap) ([^ ]+ m+)", rep)
            if not m: return False, f"unparsed {rep!r}"
            v, tol = parse_len(m.group(4)); v = -v if m.group(3) == "overlap" else v
            ds = []
            for o in paths:
                if o == a: continue
                d0, _, _ = dist(ob[a], ob[o])
                if d0 <= TOL_C: continue  # touching / resting contact is excluded
                ds.append((d0, o))
            if not ds: return False, "ref: nothing"
            d0, o = min(ds)
            okv = abs(v - d0) <= tol + 1e-6
            other = short_to_path(m.group(2), paths)
            # ties: accept any other at the same distance
            same = [p for dd, p in ds if abs(dd - d0) <= tol + 1e-6]
            return okv and other in same, f"ref {d0:.6f} to {o}, engine {v:.6f} to {other}"
        ask(f"clearance {a}", g_clear, edge_tag(a))
        # 3 touching
        a = r.choice(room_things + ["site/room/pair_a", "site/room/pair_b"])
        def g_touch(rep, a=a):
            got = set()
            for line in rep.splitlines()[2:]:
                nm = line.split()[0] if line.split() else ""
                p = short_to_path(nm, allp)
                if p: got.add(p)
            ref = set(); band = set()
            for o in paths:
                if o == a: continue
                d0, _, _ = dist(ob[a], ob[o])
                if d0 <= TOL_C - 1e-6: ref.add(o)
                elif d0 <= TOL_C + 1e-6: band.add(o)
            ok = (ref <= got) and (got <= ref | band)
            return ok, f"ref {sorted(ref)} engine {sorted(got)}"
        ask(f"touching {a} budget=4000", g_touch, edge_tag(a))
        # 4 on (who rests on a table / the floor) -- exact footprints (all yaw-only here)
        tb = r.choice([t[0]["path"] for t in tables])
        def g_on(rep, tb=tb):
            got = set()
            m = re.search(r"on \S+: (.*) \(\d+\)$", rep.splitlines()[1] if len(rep.splitlines()) > 1 else "")
            if m:
                for nm in m.group(1).split(", "):
                    p = short_to_path(nm, allp)
                    got.add(p or nm)
            T = ob[tb]; top = T.aabb()[1][2]
            ref = set(); band = set()
            for o in paths:
                if o == tb: continue
                B = ob[o]; bot = B.aabb()[0][2]
                if abs(bot - top) > TOL_C or not np.allclose(B.R[:, 2], [0, 0, 1], atol=1e-9):
                    continue
                area = poly_area_clip(footprint(B), footprint(T))
                if area > 1e-6: ref.add(o)   # > 1 mm^2... (1e-6 m^2)
                elif area > 0: band.add(o)
            ok = (ref <= got) and (got <= ref | band)
            return ok, f"ref {sorted(ref)} engine {sorted(got)}"
        ask(f"on {tb}", g_on, "on")
        # 5 reach by the actor
        tgt = r.choice(room_things)
        def g_reach(rep, tgt=tgt):
            m = re.search(r"(can|cannot) reach \S+: margin ([^ ]+ m+)", rep)
            if not m: return False, f"unparsed {rep!r}"
            v, tol = parse_len(m.group(2))
            ap = np.array([n for n in s.nodes if n["path"] == "site/room/ann"][0]["position"])
            rect = OBB({"path": "x", "box_min": [-0.3, -0.3, 0], "box_max": [0.3, 0.3, 0],
                        "position": list(ap + [0, 0, 1.45])})
            d0, _, _ = dist(rect, ob[tgt])
            ref = 0.7 - d0
            return abs(v - ref) <= tol + 1e-6 and ((m.group(1) == "can") == (v >= 0)), f"ref {ref:.6f} engine {v:.6f}"
        ask(f"reach {tgt} by ann", g_reach, edge_tag(tgt))
        # 6 size (world box and own frame)
        a = r.choice(room_things)
        def g_size(rep, a=a):
            m = re.search(r"world box ([\d.e-]+)x([\d.e-]+)x([\d.e-]+) m", rep)
            if not m: return False, f"unparsed {rep!r}"
            lo, hi = ob[a].aabb(); d = hi - lo
            got = np.array([float(m.group(i)) for i in (1, 2, 3)])
            return bool(np.all(np.abs(got - d) <= 0.5e-4 + 1e-9)), f"ref {d} engine {got}"
        ask(f"size {a}", g_size, edge_tag(a))
        # 7 volume / mass / com of the nested assembly (and of a single cylinder)
        sub = r.choice(["site/room/rig", "site/room/rig/frame", "site/room/rig/frame/arm", "site/store/can"])
        mem = [p for p in paths if p == sub or p.startswith(sub + "/")]
        def vol_of(p):
            n = s.parts[p]; o = ob[p]
            if n.get("shape") == "cylinder":
                rx, ry = o.h[0], o.h[1]
                return 0.5 * 24 * rx * ry * math.sin(2 * math.pi / 24) * 2 * o.h[2]
            return o.volume()
        def g_vol(rep, mem=mem):
            m = re.search(r"volume .*: ([\d.e-]+) m3", rep)
            if not m: return False, f"unparsed {rep!r}"
            ref = sum(vol_of(p) for p in mem)
            return abs(float(m.group(1)) - ref) <= 0.5e-6 + 1e-12, f"ref {ref:.7f} engine {m.group(1)}"
        def g_mass(rep, mem=mem):
            m = re.search(r"mass .*: ([\d.e-]+) kg", rep)
            if not m: return False, f"unparsed {rep!r}"
            ref = sum(s.parts[p]["mass_kg"] for p in mem)
            return abs(float(m.group(1)) - ref) <= 0.006 + 1e-9, f"ref {ref:.4f} engine {m.group(1)}"
        def g_com(rep, mem=mem):
            m = re.search(r"com .*: \(([-\d.e]+),([-\d.e]+),([-\d.e]+)\)", rep)
            if not m: return False, f"unparsed {rep!r}"
            ms = np.array([s.parts[p]["mass_kg"] for p in mem])
            cs = []
            for p in mem:
                o = ob[p]
                cs.append(o.c)  # box centroid; the prism's centroid is its box centre too
            ref = (ms[:, None] * np.array(cs)).sum(0) / ms.sum()
            got = np.array([float(m.group(i)) for i in (1, 2, 3)])
            return bool(np.all(np.abs(got - ref) <= 0.5e-3 + 1e-9)), f"ref {ref} engine {got}"
        ask(f"volume {sub}", g_vol, "nested"); ask(f"mass {sub}", g_mass, "nested"); ask(f"com {sub}", g_com, "nested")
        # 8 contents of the solid vault / inside of the gem
        def g_contents(rep):
            V = ob["site/room/vault"]; A, bb = V.halfspaces()
            ref = set()
            for o in paths:
                if o == "site/room/vault": continue
                if all(np.all(A @ c <= bb + 1e-9) for c in ob[o].corners()): ref.add(o)
            got = set()
            m = re.search(r"inside \S+: (.*)$", rep.splitlines()[1])
            if m and m.group(1) != "nothing":
                got = {short_to_path(x, allp) or x for x in m.group(1).split(", ")}
            return got == ref, f"ref {sorted(ref)} engine {sorted(got)}"
        ask("contents site/room/vault", g_contents, "inside")
        # 9 between two floor things
        fl = [p for p in room_things if ob[p].aabb()[0][2] < 0.01 and "sheet" not in p]
        a, b = r.sample(fl, 2)
        def g_between(rep, a=a, b=b):
            got = set()
            for line in rep.splitlines()[2:]:
                p = short_to_path(line.split()[0], allp) if line.split() else None
                if p: got.add(p)
            pts = np.vstack([ob[a].corners(), ob[b].corners()])
            ref = set(); band = set()
            try:
                H = hull_halfspaces(pts)
            except Exception:
                return True, "degenerate hull (skipped)"
            for o in paths:
                if o in (a, b): continue
                # in: hull and thing both eroded by 1 mm still meet -> penetration >= 2 mm > 1 mm
                Hs = (H[0], H[1] - 0.001); Os = ob[o].halfspaces(-0.001)
                if min(ob[o].h) > 0.001 and meets([Hs, Os]): ref.add(o)
                elif meets([(H[0], H[1] + 0.0005), ob[o].halfspaces(0.0005)]): band.add(o)
            ok = ref <= got and got <= ref | band
            return ok, f"ref {sorted(ref)} band {sorted(band)} engine {sorted(got)}"
        ask(f"between {a} and {b} budget=4000", g_between, edge_tag(a, b))
        # 10 corridor from one floor thing to another (width 0.6-1.2 m)
        a, b = r.sample(fl, 2); wd = round(r.uniform(0.6, 1.2), 2)
        def g_corr(rep, a=a, b=b, wd=wd):
            got = set()
            for line in rep.splitlines()[2:]:
                p = short_to_path(line.split()[0], allp) if line.split() else None
                if p: got.add(p)
            pa = []; z0 = None
            for e in (a, b):
                lo, hi = ob[e].aabb(); pa.append(np.array([(lo[0]+hi[0])/2, (lo[1]+hi[1])/2, lo[2]]))
            z0 = min(pa[0][2], pa[1][2])
            dv = pa[1][:2] - pa[0][:2]; L = np.linalg.norm(dv)
            if L < 1e-9: return True, "zero-length leg (skipped)"
            ax = np.array([dv[0]/L, dv[1]/L, 0]); sd = np.array([-ax[1], ax[0], 0])
            mid = np.array([(pa[0][0]+pa[1][0])/2, (pa[0][1]+pa[1][1])/2, z0 + 1.0 + 0.02])
            C = OBB({"path": "c", "box_min": [-L/2, -wd/2, -1.0], "box_max": [L/2, wd/2, 1.0],
                     "position": list(mid), "rotation_xyzw": list(mat2q(np.column_stack([ax, sd, [0, 0, 1]])))})
            ref = set(); band = set()
            for o in paths:
                if o in (a, b): continue
                if min(ob[o].h) > 0.0005 and meets([C.halfspaces(-0.0005), ob[o].halfspaces(-0.0005)]): ref.add(o)
                elif meets([C.halfspaces(0.0005), ob[o].halfspaces(0.0005)]): band.add(o)
            ok = ref <= got and got <= ref | band
            return ok, f"ref {sorted(ref)} band {sorted(band)} engine {sorted(got)}"
        ask(f"in way of corridor from {a} to {b} width={wd}m budget=4000", g_corr, edge_tag(a, b))
        # 11 door swing (4 ways) in the hall
        def g_door(rep):
            lines = rep.splitlines()[2:]
            D = ob["site/hall/door_1"]
            rest = {o for o in paths if o != "site/hall/door_1" and dist(D, ob[o])[0] <= 0.01}
            res = []
            for line in lines:
                m = re.match(r"\s*hinge ([+-]) opens ([+-]): (.*)", line)
                if not m: return False, f"unparsed {line!r}"
                hp, sp = m.group(1) == "+", m.group(2) == "+"
                got = set()
                if m.group(3) != "clear":
                    for seg in m.group(3).split("; "):
                        p = short_to_path(seg.split()[0], allp); got.add(p or seg.split()[0])
                ax_w = D.R[:, 0]; th = D.R[:, 1]
                hs = 1 if hp else -1
                origin = D.c + ax_w * hs * D.h[0]
                free = -ax_w * hs; want = th * (1 if sp else -1)
                sgn = 1 if np.dot(np.cross([0, 0, 1], free), want) >= 0 else -1
                ref = set(); band = set()
                for o in paths:
                    if o == "site/hall/door_1" or o in rest or not o.startswith("site/hall"): continue
                    hitc = False; hitg = False
                    # the swept quarter disc lies in the box hinge +- (leaf width + thickness)
                    Q = OBB({"path": "q", "box_min": [-0.95, -0.95, -0.01], "box_max": [0.95, 0.95, 2.2],
                             "position": list(origin - np.array([0, 0, D.h[2]]))})
                    if dist(Q, ob[o])[0] > 0.005:
                        continue
                    for k in range(0, 181):
                        ang = sgn * math.radians(90) * k / 180
                        Rz = qmat(qz(math.degrees(ang)))
                        L = OBB({"path": "l", "box_min": list(-D.h), "box_max": list(D.h),
                                 "position": list(origin + Rz @ (D.c - origin)),
                                 "rotation_xyzw": list(mat2q(Rz @ D.R))})
                        if not hitc and meets([L.halfspaces(-0.002), ob[o].halfspaces(-0.002)]): hitc = True
                        if not hitg and meets([L.halfspaces(0.003), ob[o].halfspaces(0.003)]): hitg = True
                        if hitc: break
                    if hitc: ref.add(o)
                    elif hitg: band.add(o)
                res.append(ref <= got and got <= ref | band)
                if not res[-1]:
                    return False, f"{line.strip()}: ref {sorted(ref)} band {sorted(band)}"
            return len(res) == 4 and all(res), "4 swings"
        ask("in way of site/hall/door_1 budget=4000", g_door, "door")
        # 12 view: sees and visible
        cam = [n for n in s.nodes if n["path"] == "site/room/cam"][0]
        ids, names = ray_cast(cam, ob)
        tot = ids.size
        share = {names[k]: float((ids == k).sum()) / tot for k in range(len(names))}
        def g_sees(rep):
            lines = rep.splitlines()[2:]
            got = {}
            for line in lines:
                m = re.match(r"\s*(\S+) ([\d.]+)% ±([\d.]+)%", line)
                if not m: return False, f"unparsed {line!r}"
                got[short_to_path(m.group(1), allp)] = (float(m.group(2))/100, float(m.group(3))/100)
            bad = []
            for p in set(got) | {p for p, v in share.items() if v > 0}:
                e, er = got.get(p, (0.0, 0.0))
                mine = share.get(p, 0.0)
                # 1 px of slack when the engine reports no boundary (tiny/absent things)
                if abs(e - mine) > er + 0.0005 + 1.0 / tot:
                    bad.append(f"{p}: ref {mine:.4f} engine {e:.4f} ±{er:.4f}")
            return not bad, "; ".join(bad[:3])
        ask("sees site/room/cam budget=4000", g_sees, "view")
        vis_t = r.choice(room_things)
        def g_vis(rep, p=vis_t):
            m = re.search(r": ([\d.]+)% of frame ±([\d.]+)%", rep)
            if not m: return False, f"unparsed {rep!r}"
            e, er = float(m.group(1))/100, float(m.group(2))/100
            mine = share.get(p, 0.0)
            return abs(e - mine) <= er + 0.0005 + 1.0 / tot, f"ref {mine:.4f} engine {e:.4f} ±{er:.4f}"
        ask(f"visible {vis_t} in site/room/cam", g_vis, edge_tag(vis_t))
        # 13 top / agg over the room
        def g_top(rep):
            lines = rep.splitlines()[2:]
            got = []
            for line in lines:
                nm, v = line.split()[0], float(line.split()[1])
                got.append((short_to_path(nm, allp), v))
            mem = [p for p in paths if p.startswith("site/room/")]
            ms = sorted((s.parts[p]["mass_kg"] for p in mem), reverse=True)[:5]
            ok = len(got) == min(5, len(mem)) and all(abs(g[1] - m) <= 0.5e-4 * max(1, m) for g, m in zip(got, ms))
            ok = ok and all(abs(s.parts[g[0]]["mass_kg"] - g[1]) <= 0.5e-4 * max(1, g[1]) for g in got if g[0])
            return ok, f"ref {ms} engine {got}"
        ask("top 5 site/room by mass", g_top, "agg")
        def g_agg(rep):
            m = re.search(r"\n\s*all ([\d.e-]+) \(n=(\d+)\)", rep)
            if not m: return False, f"unparsed {rep!r}"
            mem = [p for p in paths if p.startswith("site/room/")]
            ref = sum(s.parts[p]["mass_kg"] for p in mem)
            return abs(float(m.group(1)) - ref) <= 0.5e-4 * max(1, ref) and int(m.group(2)) == len(mem), f"ref {ref} n={len(mem)} engine {m.group(1)} n={m.group(2)}"
        ask("agg sum mass of site/room", g_agg, "agg")
        reps = run(w, Q)
        for (grader, tag, stmt), rep in zip(G, reps):
            verb = stmt.split()[0] if not stmt.startswith("in way of corridor") else "corridor"
            if stmt.startswith("in way of site"): verb = "door"
            try:
                ok, why = grader(rep)
            except Exception as ex:
                ok, why = False, f"grader error {ex!r} on {rep!r}"
            stats[verb]["ok" if ok else "bad"] += 1
            if tag: edge[f"{verb}:{tag}"]["ok" if ok else "bad"] += 1
            if seed % 7 == 0: edge[f"{verb}:huge"]["ok" if ok else "bad"] += 1
            if not ok:
                fails[verb].append({"seed": seed, "stmt": stmt, "why": why, "reply": rep})
    summary = {v: dict(c) for v, c in stats.items()}
    print(json.dumps(summary, indent=None))
    for v, f in fails.items():
        print(f"--- {v}: {len(f)} disagreements; first: {json.dumps(f[:2])[:1200]}")
    print("edge:", json.dumps({k: dict(c) for k, c in edge.items() if any(x in k for x in ("zero", "touch", "huge", "tilt"))}))
    if OUT:
        json.dump({"summary": summary, "fails": fails, "edge": {k: dict(c) for k, c in edge.items()}}, open(OUT, "w"), indent=1)

HUGE = set()
def edge_tag(*ps):
    t = []
    for p in ps:
        if p in ("site/room/sheet", "site/room/point"): t.append("zero")
        if p in ("site/room/pair_a", "site/room/pair_b"): t.append("touch")
        if p.startswith("site/room/crate"): t.append("tilt?")
    return ",".join(sorted(set(t))) or None

if __name__ == "__main__":
    main()
