"""Independent checker for articulated-assembly trials (tool-agnostic: reads a .blend or .glb plus
the entrant's assembly.json; knows nothing about how the model was built).

usage: python -I check_assembly.py --in model.blend|model.glb --manifest assembly.json
                                   [--out report.json] [--engine] [--pen-stride 4]

Generic checks (from the manifest's joints, sampled at every frame):
  revolute   the joint origin, carried by the parent and by the child, stays one point
             (attachment error, mm), and the child turns about the declared axis only
  prismatic  the child keeps its orientation relative to the parent and moves along the axis only
  fixed      the child does not move relative to the parent
  coupling   child angle / parent angle equals the declared ratio
  rigidity   no part changes size while it moves (a stretching rod hides a wrong mechanism)
Interpenetration: every pair with at least one moving part, at every `pen-stride`-th frame;
depth = how far vertices of one part sit inside the other (closed, outward-facing meshes);
"inside" is decided by the generalized winding number on Blender's own triangulation.
--engine adds the inline-four checks: crank speed, slider-crank piston law from the declared
crank radius and rod length, cam at half crank speed, valve events.

Tolerances were fixed before any entrant was looked at:
  attachment 0.10 mm · off-axis slide 0.05 mm · stray rotation 0.05 deg · piston law 0.10 mm
  crank speed 0.05 deg/frame · ratio 0.1 % · penetration 0.20 mm (jointed pairs reported apart)
"""
import argparse, json, math, sys, time
import bpy
import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

TOL = dict(attach_mm=0.10, slide_mm=0.05, rot_deg=0.05, piston_mm=0.10, crank_deg=0.05,
           ratio_rel=1e-3, pen_mm=0.20, closed_mm=0.05)

p = argparse.ArgumentParser()
p.add_argument("--in", dest="src", required=True)
p.add_argument("--manifest", required=True)
p.add_argument("--out", default="")
p.add_argument("--engine", action="store_true")
p.add_argument("--pen-stride", type=int, default=4)
a = p.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:])
t0 = time.time()

if a.src.endswith(".blend"):
    bpy.ops.wm.open_mainfile(filepath=a.src)
else:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=a.src)
scene = bpy.context.scene
man = json.load(open(a.manifest))
f0, f1 = man.get("frames", [scene.frame_start, scene.frame_end])
frames = list(range(int(f0), int(f1) + 1))
findings, report = [], {"tolerances": TOL, "frames": [f0, f1]}

def fail(code, msg):
    findings.append({"level": "FAIL", "code": code, "msg": msg})
def warn(code, msg):
    findings.append({"level": "WARN", "code": code, "msg": msg})

# ---- parts -------------------------------------------------------------------------------
parts = {}
for q in man.get("parts", []):
    ob = bpy.data.objects.get(q.get("object", q["name"]))
    if ob is None:
        fail("PART_MISSING", f"part {q['name']}: object {q.get('object')!r} is not in the file")
        continue
    parts[q["name"]] = ob
mesh_obs = [o for o in scene.objects if o.type == "MESH"]

# ---- sample transforms -------------------------------------------------------------------
track = {o.name: [] for o in mesh_obs}
for o in parts.values():
    track.setdefault(o.name, [])
names = list(track)
for f in frames:
    scene.frame_set(f)
    dg = bpy.context.evaluated_depsgraph_get()
    for n in names:
        track[n].append(bpy.data.objects[n].evaluated_get(dg).matrix_world.copy())

def moved(n):
    m0 = track[n][0]
    return any(max(abs(m[i][j] - m0[i][j]) for i in range(3) for j in range(4)) > 1e-6 for m in track[n])
moving = {n for n in names if moved(n)}
declared_moving = {parts[q["name"]].name for q in man.get("parts", []) if q.get("moving") and q["name"] in parts}
for n in sorted(n for n in moving if bpy.data.objects[n].type == "MESH" and n not in {o.name for o in parts.values()}):
    warn("UNLISTED_MOVING", f"object {n} moves but is not in the manifest")
for n in sorted(declared_moving - moving):
    fail("DECLARED_NOT_MOVING", f"object {n} is declared moving but never moves")

MAIN = {"crankshaft", "camshaft"} | {f"{b}_{k}" for b in ("piston", "rod", "valve_in", "valve_ex") for k in range(1, 5)}
for q in man.get("parts", []):
    if q["name"] not in parts or parts[q["name"]].name not in moving:
        continue
    ms = track[parts[q["name"]].name]
    s0 = [ms[0].col[c].to_3d().length for c in range(3)]
    dev = max(abs(m.col[c].to_3d().length / s0[c] - 1.0) for m in ms for c in range(3) if s0[c] > 0)
    if dev > 1e-4:
        (fail if a.engine and q["name"] in MAIN else warn)(
            "NOT_RIGID", f"part {q['name']} changes size by {dev*100:.2f} % during the motion (rigid parts must not stretch)")

def M(part, i):
    return track[parts[part].name][i]

def rot_angle_axis(R):
    """Angle (rad) and unit axis of a 3x3 rotation."""
    U, _, Vt = np.linalg.svd(np.array(R.to_3x3() if len(R) == 4 else R, dtype=np.float64))
    Rp = U @ Vt  # nearest rotation (polar factor): a part that stretches along a tilted axis has not turned
    if np.linalg.det(Rp) < 0:
        U[:, -1] *= -1; Rp = U @ Vt
    q = Matrix(Rp.tolist()).to_quaternion()
    ang = 2 * math.atan2(Vector((q.x, q.y, q.z)).length, q.w)
    ax = Vector((q.x, q.y, q.z))
    if ax.length < 1e-12:
        return 0.0, Vector((0, 0, 1))
    if ang > math.pi:
        ang -= 2 * math.pi
    return ang, ax.normalized()

def signed_angle_about(R, axis):
    """Signed rotation of R about `axis`, radians, and the angle of what is left over."""
    ang, ax = rot_angle_axis(R)
    s = 1.0 if ax.dot(axis) >= 0 else -1.0
    twist = s * ang
    left = (Matrix.Rotation(-twist, 3, axis) @ R)
    stray, _ = rot_angle_axis(left)
    return twist, abs(stray)

def unwrap(xs):
    out = [xs[0]]
    for x in xs[1:]:
        d = x - out[-1]
        d = (d + math.pi) % (2 * math.pi) - math.pi
        out.append(out[-1] + d)
    return out

def rel(parent, child, i):
    """Motion of child relative to parent since the first frame, as a world-space matrix at frame 1."""
    D = M(child, i) @ M(child, 0).inverted()
    return (M(parent, 0) @ M(parent, i).inverted() @ D) if parent else D

def world_angle(part, axis):
    xs = [signed_angle_about((M(part, i) @ M(part, 0).inverted()).to_3x3(), axis)[0] for i in range(len(frames))]
    return unwrap(xs)

# ---- joints ------------------------------------------------------------------------------
jrep = []
for j in man.get("joints", []):
    name, typ = j.get("name", "?"), j.get("type")
    par, ch = j.get("parent"), j.get("child")
    if ch not in parts or (par and par not in parts and par not in ("world", "ground", "")):
        fail("JOINT_PART", f"joint {name}: parent/child not found among parts")
        continue
    par = par if par in parts else None
    axis = Vector(j.get("axis", [0, 0, 1])); axis = axis.normalized() if axis.length > 0 else Vector((0, 0, 1))
    row = {"name": name, "type": typ}
    if typ == "revolute":
        o = Vector(j.get("origin", [0, 0, 0]))
        err = stray = 0.0
        for i in range(len(frames)):
            D = rel(par, ch, i)
            err = max(err, ((D @ o) - o).length)
            stray = max(stray, signed_angle_about(D.to_3x3(), axis)[1])
        row.update(attach_mm=err * 1000, stray_deg=math.degrees(stray))
        if err * 1000 > TOL["attach_mm"]:
            fail("JOINT_DETACHED", f"revolute {name}: {ch} leaves {par or 'world'} by {err*1000:.3f} mm at the joint")
        if math.degrees(stray) > TOL["rot_deg"]:
            fail("JOINT_OFF_AXIS", f"revolute {name}: {ch} turns {math.degrees(stray):.3f} deg off its axis")
    elif typ == "prismatic":
        off = stray = 0.0; travel = []
        for i in range(len(frames)):
            D = rel(par, ch, i)
            t = D.to_translation() + (D.to_3x3() @ Vector(M(ch, 0).to_translation())) - Vector(M(ch, 0).to_translation())
            travel.append(t.dot(axis)); off = max(off, (t - axis * t.dot(axis)).length)
            stray = max(stray, abs(rot_angle_axis(D.to_3x3())[0]))
        row.update(off_axis_mm=off * 1000, stray_deg=math.degrees(stray), travel_mm=(max(travel) - min(travel)) * 1000)
        if off * 1000 > TOL["slide_mm"]:
            fail("SLIDE_OFF_AXIS", f"prismatic {name}: {ch} drifts {off*1000:.3f} mm off its axis")
        if math.degrees(stray) > TOL["rot_deg"]:
            fail("SLIDE_ROTATES", f"prismatic {name}: {ch} rotates {math.degrees(stray):.3f} deg")
    elif typ == "fixed":
        d = 0.0
        for i in range(len(frames)):
            D = rel(par, ch, i)
            c0 = Vector(M(ch, 0).to_translation())
            d = max(d, ((D @ c0) - c0).length + abs(rot_angle_axis(D.to_3x3())[0]) * 0.05)
        row.update(drift_mm=d * 1000)
        if d * 1000 > TOL["attach_mm"]:
            fail("FIXED_MOVES", f"fixed {name}: {ch} moves {d*1000:.3f} mm relative to {par or 'world'}")
    elif typ == "coupling":
        ax_c = axis
        ax_p = Vector(j["parent_axis"]).normalized() if "parent_axis" in j else axis
        ap, ac = world_angle(par, ax_p), world_angle(ch, ax_c)
        span = ap[-1] - ap[0]
        got = (ac[-1] - ac[0]) / span if abs(span) > 1e-9 else float("nan")
        want = float(j.get("ratio", 1.0))
        dev = max(abs((ac[i] - ac[0]) - want * (ap[i] - ap[0])) for i in range(len(frames)))
        row.update(ratio=got, want=want, max_phase_error_deg=math.degrees(dev))
        if not (abs(got - want) <= TOL["ratio_rel"] * max(1.0, abs(want))) or math.degrees(dev) > 10 * TOL["rot_deg"]:
            fail("COUPLING_RATIO", f"coupling {name}: ratio {got:.5f}, declared {want}; phase error {math.degrees(dev):.3f} deg")
    else:
        warn("JOINT_TYPE", f"joint {name}: unknown type {typ!r}")
    jrep.append(row)
report["joints"] = jrep

# ---- engine-specific ---------------------------------------------------------------------
if a.engine:
    P = man.get("params", {}); eng = {}
    X, Z = Vector((1, 0, 0)), Vector((0, 0, 1))
    need = ["crankshaft", "camshaft"] + [f"piston_{k}" for k in range(1, 5)] + [f"rod_{k}" for k in range(1, 5)] \
        + [f"valve_{s}_{k}" for s in ("in", "ex") for k in range(1, 5)]
    missing = [n for n in need if n not in parts]
    for n in missing:
        fail("ENGINE_PART", f"required part {n} is not in the manifest/file")
    if "crankshaft" in parts:
        th = world_angle("crankshaft", X)
        step = [math.degrees(th[i + 1] - th[i]) for i in range(len(th) - 1)]
        sgn = 1.0 if sum(step) >= 0 else -1.0
        dev = max(abs(sgn * s - 7.5) for s in step) if step else float("nan")
        eng["crank_total_deg"] = math.degrees(th[-1] - th[0]); eng["crank_step_dev_deg"] = dev
        if dev > TOL["crank_deg"]:
            fail("CRANK_SPEED", f"crank step deviates {dev:.3f} deg from 7.5 deg/frame (total {eng['crank_total_deg']:.1f} deg)")
        theta = [sgn * (t - th[0]) for t in th]
        r, l = P.get("crank_radius"), P.get("rod_length")
        phase = {1: 0.0, 2: math.pi, 3: math.pi, 4: 0.0}
        if r and l:
            for k in range(1, 5):
                n = f"piston_{k}"
                if n not in parts:
                    continue
                z = [M(n, i).to_translation().z for i in range(len(frames))]
                law = [r * math.cos(t + phase[k]) + math.sqrt(l * l - (r * math.sin(t + phase[k])) ** 2) for t in theta]
                off = sum(z[i] - law[i] for i in range(len(z))) / len(z)
                e = max(abs(z[i] - law[i] - off) for i in range(len(z))) * 1000
                eng[f"piston_{k}_law_mm"] = e; eng[f"piston_{k}_stroke_mm"] = (max(z) - min(z)) * 1000
                if e > TOL["piston_mm"]:
                    fail("PISTON_LAW", f"piston_{k}: {e:.3f} mm off the slider-crank law (stroke measured {(max(z)-min(z))*1000:.2f} mm, declared {2*r*1000:.2f})")
        else:
            fail("ENGINE_PARAMS", "crank_radius and rod_length must be declared")
        if "camshaft" in parts:
            tc = world_angle("camshaft", X)
            ratio = (tc[-1] - tc[0]) / (th[-1] - th[0]) if abs(th[-1] - th[0]) > 1e-9 else float("nan")
            eng["cam_ratio"] = ratio
            if not abs(abs(ratio) - 0.5) <= TOL["ratio_rel"]:
                fail("CAM_RATIO", f"camshaft turns {ratio:.5f} per crank turn, must be 0.5 in magnitude")
        # valves: one opening per cycle, closed otherwise, order follows the firing order
        centre = {}
        for s in ("in", "ex"):
            for k in range(1, 5):
                n = f"valve_{s}_{k}"
                if n not in parts:
                    continue
                pos = [M(n, i).to_translation() for i in range(len(frames))]
                d = [(q - pos[0]).length for q in pos]
                # the closed position is the most common one: take the frame at the median distance
                base = pos[sorted(range(len(d)), key=lambda i: d[i])[len(d) // 2]]
                lift = [(q - base).length for q in pos]
                opened = [x * 1000 > TOL["closed_mm"] for x in lift[:-1]]   # frame 97 repeats frame 1
                N = len(opened)
                runs = sum(1 for i in range(N) if opened[i] and not opened[i - 1])
                frac = sum(opened) / N
                mx = max(lift) * 1000
                eng[n] = {"max_lift_mm": mx, "open_fraction": frac, "openings": runs}
                if runs != 1:
                    fail("VALVE_EVENTS", f"{n}: opens {runs} times in one cycle, must be once")
                if not 0.15 <= frac <= 0.45:
                    warn("VALVE_DURATION", f"{n}: open {frac*100:.0f} % of the cycle (typical 30-37 %)")
                want = P.get("valve_lift_max")
                if want and abs(mx - want * 1000) > 0.2 * want * 1000:
                    warn("VALVE_LIFT", f"{n}: max lift {mx:.2f} mm, declared {want*1000:.2f} mm")
                if runs == 1:
                    ang = [2 * math.pi * i / N for i in range(N) if opened[i]]
                    cx = sum(math.cos(x) for x in ang); cy = sum(math.sin(x) for x in ang)
                    centre[(s, k)] = (math.degrees(math.atan2(cy, cx)) % 360) * 2   # crank degrees in 0..720
        order = P.get("firing_order", [1, 3, 4, 2])
        for s in ("in", "ex"):
            if all((s, k) in centre for k in order):
                for i in range(4):
                    k0, k1 = order[i], order[(i + 1) % 4]
                    gap = (centre[(s, k1)] - centre[(s, k0)]) % 720
                    eng[f"{s}_gap_{k0}_{k1}_deg"] = gap
                    if abs(gap - 180) > 15:
                        fail("FIRING_ORDER", f"valve_{s}: cylinder {k1} follows {k0} by {gap:.0f} crank deg, must be 180")
        for k in range(1, 5):
            if ("in", k) in centre and ("ex", k) in centre:
                sep = (centre[("in", k)] - centre[("ex", k)]) % 720
                eng[f"lobe_separation_{k}_deg"] = sep
                if not 150 <= sep <= 290:
                    fail("VALVE_TIMING", f"cylinder {k}: intake centre follows exhaust centre by {sep:.0f} crank deg (expected about 200-240)")
    report["engine"] = eng

# ---- density -----------------------------------------------------------------------------
dg = bpy.context.evaluated_depsgraph_get()
tris = 0; uniq = {}
for o in mesh_obs:
    me = o.evaluated_get(dg).to_mesh()
    n = sum(len(poly.vertices) - 2 for poly in me.polygons)
    tris += n; uniq.setdefault(o.data.name, n)
    o.evaluated_get(dg).to_mesh_clear()
report["density"] = {"mesh_objects": len(mesh_obs), "moving_objects": len([n for n in moving if bpy.data.objects[n].type == "MESH"]),
                     "manifest_parts": len(man.get("parts", [])), "joints": len(man.get("joints", [])),
                     "triangles_total": tris, "triangles_unique_meshes": sum(uniq.values()),
                     "shared_mesh_objects": len(mesh_obs) - len(uniq)}

# ---- interpenetration --------------------------------------------------------------------
jointed = set()
for j in man.get("joints", []):
    if j.get("parent") in parts and j.get("child") in parts:
        jointed.add(frozenset((parts[j["parent"]].name, parts[j["child"]].name)))

def geom(o, dg):
    ev = o.evaluated_get(dg); me = ev.to_mesh(); mw = ev.matrix_world
    vs = [mw @ v.co for v in me.vertices]
    # Blender's own triangulation: BVHTree.FromPolygons fans n-gons, which closes the holes of a
    # concave face (a cutaway deck with its bores) with surface that is not there
    me.calc_loop_triangles()
    ps = [tuple(t.vertices) for t in me.loop_triangles]
    ev.to_mesh_clear()
    arr = np.array([tuple(v) for v in vs], dtype=np.float64).reshape(-1, 3)
    return vs, ps, arr.min(axis=0), arr.max(axis=0), arr, np.array(ps, dtype=np.int64).reshape(-1, 3)

def winding(P, V, T):
    """Generalized winding number of points P about the triangle mesh (V, T): 1 inside a closed,
    outward-facing mesh, 0 outside; unaffected by how a ray happens to graze edges."""
    out = np.zeros(len(P))
    step = max(1, int(2_000_000 // max(1, len(T))))
    for s0 in range(0, len(P), step):
        p = P[s0:s0 + step, None, :]
        a = V[T[:, 0]][None] - p; b = V[T[:, 1]][None] - p; c = V[T[:, 2]][None] - p
        la, lb, lc = (np.linalg.norm(x, axis=2) for x in (a, b, c))
        num = np.einsum("ijk,ijk->ij", a, np.cross(b, c))
        den = (la * lb * lc + np.einsum("ijk,ijk->ij", a, b) * lc
               + np.einsum("ijk,ijk->ij", b, c) * la + np.einsum("ijk,ijk->ij", c, a) * lb)
        out[s0:s0 + step] = (2 * np.arctan2(num, den)).sum(axis=1) / (4 * math.pi)
    return out

MAX_CONFIRM = 2048  # deepest candidates confirmed per ordered pair and frame
MAX_PROBE = 20000
pen = {}
static_cache = {}
pen_frames = frames[:-1:max(1, a.pen_stride)]
mov_mesh = [o for o in mesh_obs if o.name in moving]
sta_mesh = [o for o in mesh_obs if o.name not in moving]
for f in pen_frames:
    scene.frame_set(f); dg = bpy.context.evaluated_depsgraph_get()
    G = {}
    def get(o):
        if o.name in moving:
            if o.name not in G:
                vs, ps, lo, hi, arr, tri = geom(o, dg); G[o.name] = (vs, BVHTree.FromPolygons(vs, ps), lo, hi, arr, tri)
            return G[o.name]
        if o.name not in static_cache:
            vs, ps, lo, hi, arr, tri = geom(o, dg); static_cache[o.name] = (vs, BVHTree.FromPolygons(vs, ps), lo, hi, arr, tri)
        return static_cache[o.name]
    def depth(A, B):
        """Deepest vertex of A inside B (m); at most MAX_PROBE vertices of A are tried (evenly thinned).
        A vertex counts when it lies behind the nearest face of B by more than the tolerance and the
        winding number of B about it says inside."""
        vsA, _, _, _, arrA, _ = A; _, tB, loB, hiB, arrB, triB = B
        idx = np.nonzero(np.all((arrA >= loB) & (arrA <= hiB), axis=1))[0]
        if len(idx) > MAX_PROBE:
            idx = idx[:: int(math.ceil(len(idx) / MAX_PROBE))]
        cand = []
        for ii in idx:
            v = vsA[int(ii)]
            loc, nor, _, dist = tB.find_nearest(v)
            if loc is not None and dist * 1000 > TOL["pen_mm"] and (v - loc).dot(nor) < 0:
                cand.append((dist, int(ii)))
        if not cand:
            return 0.0
        cand.sort(reverse=True); cand = cand[:MAX_CONFIRM]
        for s0 in range(0, len(cand), 64):
            chunk = cand[s0:s0 + 64]
            w = winding(arrA[[i for _, i in chunk]], arrB, triB)
            for (dist, _), wi in zip(chunk, w):
                if abs(wi) > 0.5:
                    return dist
        return 0.0
    for i, A in enumerate(mov_mesh):
        for B in mov_mesh[i + 1:] + sta_mesh:
            ga, gb = get(A), get(B)
            if any(ga[2][c] > gb[3][c] or gb[2][c] > ga[3][c] for c in range(3)):
                continue
            d = max(depth(ga, gb), depth(gb, ga)) * 1000
            key = (A.name, B.name)
            if d > pen.get(key, (0.0, f))[0]:
                pen[key] = (d, f)
rows = sorted(({"a": k[0], "b": k[1], "depth_mm": v[0], "frame": v[1], "jointed": frozenset(k) in jointed}
               for k, v in pen.items() if v[0] > TOL["pen_mm"]), key=lambda r: -r["depth_mm"])
report["penetration"] = {"frames_checked": len(pen_frames), "max_probe_vertices_per_pair": MAX_PROBE, "inside_test": "generalized winding number on Blender loop triangles", "pairs_over_tolerance": len(rows),
                         "unjointed_pairs": len([r for r in rows if not r["jointed"]]), "worst": rows[:20]}
for r in [r for r in rows if not r["jointed"]][:12]:
    fail("PENETRATION", f"{r['a']} passes {r['depth_mm']:.2f} mm into {r['b']} at frame {r['frame']}")
for r in [r for r in rows if r["jointed"]][:6]:
    warn("JOINT_BY_OVERLAP", f"{r['a']} and {r['b']} share a joint and overlap by {r['depth_mm']:.2f} mm (no bore modelled?)")

report["findings"] = findings
report["summary"] = {"fail": len([x for x in findings if x["level"] == "FAIL"]),
                     "warn": len([x for x in findings if x["level"] == "WARN"]), "seconds": round(time.time() - t0, 1)}
if a.out:
    json.dump(report, open(a.out, "w"), indent=1)
d = report["density"]
print(f"CHECK parts {d['mesh_objects']} (moving {d['moving_objects']}) joints {d['joints']} triangles {d['triangles_total']} "
      f"(unique {d['triangles_unique_meshes']})  FAIL {report['summary']['fail']} WARN {report['summary']['warn']}  {report['summary']['seconds']} s")
for x in findings[:40]:
    print(f" {x['level']} {x['code']} {x['msg']}")
if "engine" in report:
    e = report["engine"]
    print(" ENGINE " + " ".join(f"{k}={v:.4g}" for k, v in e.items() if isinstance(v, float)))
