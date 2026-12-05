"""Cutaway inline-4, SOHC 2V (rocker arms), timing chain.  Blender bpy, headless.
Builds geometry procedurally, bakes kinematics to linear keyframes (frames 1..97),
writes engine.blend + assembly.json.   run:  python -I build_engine.py
"""
import bpy, bmesh, math, json, os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
T0 = time.time()
def log(*a):
    print(f"[{time.time()-T0:7.1f}s]", *a, flush=True)

PI = math.pi
# ------------------------------------------------------------------ parameters
BORE = 0.080; RB = BORE / 2; STROKE = 0.086; R = STROKE / 2; LROD = 0.145; SP = 0.090
ZC = 0.150                      # crank axis height
CH = 0.0305                     # piston compression height (pin -> crown)
XC = [-1.5 * SP, -0.5 * SP, 0.5 * SP, 1.5 * SP]   # cyl 1 at -X (timing end)
XM = [-0.18, -0.09, 0.0, 0.09, 0.18]               # main bearings
ZD = ZC + R + LROD + CH + 0.0005                   # deck
GASK = 0.0012; ZH = ZD + GASK                      # head face
DELTA = {1: 0.0, 2: PI, 3: PI, 4: 0.0}             # crank-pin phase
OFF = {1: 0.0, 2: 540.0, 3: 180.0, 4: 360.0}       # cycle offset, firing 1-3-4-2
TV = math.radians(20.0); HC = 0.016; VY = 0.019; VXO = 0.008
LMAX = 0.0089; EX_C = 250.0; IN_C = 470.0; HALF_DUR = 130.0
RHO_V = 0.010                    # adjuster dome radius
NF = 97; DEG_PER_F = 7.5
XCH = -0.225                     # chain plane
CUT_Y = -0.0003

# ------------------------------------------------------------------ scene
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.fps = 24; scene.frame_start = 1; scene.frame_end = NF
bpy.context.preferences.edit.keyframe_new_interpolation_type = 'LINEAR'
COL_MOV = bpy.data.collections.new("moving"); scene.collection.children.link(COL_MOV)
COL_STA = bpy.data.collections.new("static"); scene.collection.children.link(COL_STA)
COL_TMP = bpy.data.collections.new("_tmp"); scene.collection.children.link(COL_TMP)

# ------------------------------------------------------------------ materials
def material(name, col, metal=0.0, rough=0.5, coat=0.0, aniso=0.0, grain=None):
    m = bpy.data.materials.new(name)
    try: m.use_nodes = True
    except Exception: pass
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*col, 1)
    b.inputs["Metallic"].default_value = metal
    b.inputs["Roughness"].default_value = rough
    if coat: b.inputs["Coat Weight"].default_value = coat; b.inputs["Coat Roughness"].default_value = 0.15
    if aniso: b.inputs["Anisotropic"].default_value = aniso
    m.diffuse_color = (*col, 1)
    if grain:
        # sand-cast / wrinkle surface: fine procedural noise -> bump + slight roughness variation
        nt = m.node_tree; sc_, st_ = grain
        tc = nt.nodes.new("ShaderNodeTexCoord"); nz = nt.nodes.new("ShaderNodeTexNoise")
        nz.inputs["Scale"].default_value = sc_; nz.inputs["Detail"].default_value = 6.0
        nt.links.new(tc.outputs["Object"], nz.inputs["Vector"])
        bp = nt.nodes.new("ShaderNodeBump"); bp.inputs["Strength"].default_value = st_; bp.inputs["Distance"].default_value = 0.0004
        nt.links.new(nz.outputs["Fac"], bp.inputs["Height"]); nt.links.new(bp.outputs["Normal"], b.inputs["Normal"])
        mr = nt.nodes.new("ShaderNodeMapRange")
        mr.inputs["To Min"].default_value = rough * 0.85; mr.inputs["To Max"].default_value = min(1.0, rough * 1.2)
        nt.links.new(nz.outputs["Fac"], mr.inputs["Value"]); nt.links.new(mr.outputs["Result"], b.inputs["Roughness"])
    return m
M = dict(
    alu=material("cast_aluminium", (0.62, 0.63, 0.65), 1.0, 0.42, grain=(900.0, 0.25)),
    alu_head=material("cast_aluminium_head", (0.66, 0.66, 0.67), 1.0, 0.38, grain=(900.0, 0.22)),
    piston=material("piston_aluminium", (0.83, 0.83, 0.84), 1.0, 0.22),
    steel=material("polished_steel", (0.80, 0.80, 0.82), 1.0, 0.12, aniso=0.3),
    forged=material("forged_steel", (0.42, 0.43, 0.45), 1.0, 0.33),
    dark=material("dark_steel", (0.22, 0.22, 0.24), 1.0, 0.28),
    honed=material("honed_iron", (0.62, 0.62, 0.64), 1.0, 0.16, aniso=0.4),
    cut=material("cutaway_red", (0.62, 0.05, 0.035), 0.0, 0.42, coat=0.3),
    black=material("black_paint", (0.025, 0.025, 0.03), 0.0, 0.40, coat=0.5),
    spring=material("spring_paint", (0.08, 0.22, 0.70), 0.3, 0.30, coat=0.6),
    zinc=material("zinc_plated", (0.78, 0.76, 0.68), 1.0, 0.28),
    blackox=material("black_oxide", (0.06, 0.06, 0.065), 0.8, 0.32),
    bronze=material("bearing_bronze", (0.86, 0.62, 0.36), 1.0, 0.22),
    rubber=material("rubber", (0.02, 0.02, 0.02), 0.0, 0.65),
    ceramic=material("ceramic", (0.92, 0.92, 0.90), 0.0, 0.18),
    gasket=material("gasket_steel", (0.50, 0.50, 0.52), 0.7, 0.45),
    sprocket=material("sprocket_steel", (0.58, 0.58, 0.60), 1.0, 0.22),
    chain=material("chain_steel", (0.48, 0.48, 0.50), 1.0, 0.25),
    guide=material("guide_nylon", (0.12, 0.10, 0.09), 0.0, 0.35),
    copper=material("copper", (0.85, 0.45, 0.28), 1.0, 0.25),
    wrinkle=material("cover_wrinkle", (0.03, 0.03, 0.035), 0.2, 0.62, grain=(350.0, 0.6)),
)

# ------------------------------------------------------------------ mesh data container
class MD:
    def __init__(s, V=None, F=None, Mi=None):
        s.V = np.zeros((0, 3)) if V is None else np.asarray(V, float).reshape(-1, 3)
        s.F = [] if F is None else F
        s.Mi = [0] * len(s.F) if Mi is None else Mi
    def __add__(a, b):
        off = len(a.V)
        return MD(np.vstack([a.V, b.V]), a.F + [[i + off for i in f] for f in b.F], a.Mi + b.Mi)
    def tf(s, Rm=None, t=(0, 0, 0)):
        V = s.V if Rm is None else s.V @ np.asarray(Rm).T
        return MD(V + np.asarray(t, float), s.F, list(s.Mi))
    def mat(s, i):
        return MD(s.V, s.F, [i] * len(s.F))

def join(*mds):
    out = MD()
    for m in mds: out = out + m
    return out

ZX = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)   # (x,y,z)->(z,x,y): Z-axis builds -> X axis
def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
def rot_z_to(v):
    v = np.asarray(v, float); v = v / np.linalg.norm(v)
    z = np.array([0, 0, 1.0]); c = z @ v
    if c > 1 - 1e-12: return np.eye(3)
    if c < -1 + 1e-12: return np.diag([1, -1, -1.0])
    ax = np.cross(z, v); s = np.linalg.norm(ax); ax /= s
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + K * s + K @ K * (1 - c)

def lathe(prof, seg=64, closed=False, a0=None, a1=None):
    full = a0 is None
    angs = np.linspace(0, 2 * PI, seg, endpoint=False) if full else np.linspace(a0, a1, seg + 1)
    na = len(angs); ca, sa = np.cos(angs), np.sin(angs)
    V = []; rings = []
    for (r, z) in prof:
        if r <= 1e-9 and full:
            rings.append(('p', len(V))); V.append((0.0, 0.0, z))
        else:
            rings.append(('r', len(V)))
            V.extend(zip(r * ca, r * sa, [z] * na))
    F = []; m = len(prof)
    idx = list(range(m - 1)) + ([m - 1] if closed else [])
    nk = na if full else na - 1
    for i in idx:
        j = (i + 1) % m
        ti, si = rings[i]; tj, sj = rings[j]
        if ti == 'p' and tj == 'p': continue
        for k in range(nk):
            k2 = (k + 1) % na
            if ti == 'p': F.append([si, sj + k, sj + k2])
            elif tj == 'p': F.append([si + k, si + k2, sj])
            else: F.append([si + k, si + k2, sj + k2, sj + k])
    if not full and closed:
        F.append([rings[i][1] for i in range(m)])
        F.append([rings[i][1] + na - 1 for i in range(m)][::-1])
    return MD(V, F)

def poly_area(P):
    x, y = P[:, 0], P[:, 1]
    return 0.5 * np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y)

def offset_poly(P, d):
    e_prev = P - np.roll(P, 1, axis=0); e_next = np.roll(P, -1, axis=0) - P
    def nrm(e):
        n = np.stack([e[:, 1], -e[:, 0]], 1); return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-15)
    n1, n2 = nrm(e_prev), nrm(e_next)
    dot = np.sum(n1 * n2, 1, keepdims=True)
    m = (n1 + n2) / np.maximum(1 + dot, 0.3)
    return P + d * m

def dedup_poly(P, tol=1e-7):
    keep = [0]
    for i in range(1, len(P)):
        if np.linalg.norm(P[i] - P[keep[-1]]) > tol: keep.append(i)
    P = P[keep]
    if np.linalg.norm(P[0] - P[-1]) <= tol: P = P[:-1]
    return P

def prism(outline, z0, z1, rad=0.0, nr=3):
    P = dedup_poly(np.asarray(outline, float))
    if poly_area(P) < 0: P = P[::-1]
    layers = []
    if rad > 0:
        for k in range(nr + 1):
            t = (PI / 2) * k / nr; layers.append((-rad * (1 - math.sin(t)), z0 + rad * (1 - math.cos(t))))
        for k in range(nr + 1):
            t = (PI / 2) * (nr - k) / nr; layers.append((-rad * (1 - math.sin(t)), z1 - rad * (1 - math.cos(t))))
    else:
        layers = [(0.0, z0), (0.0, z1)]
    n = len(P); V = []
    for (d, z) in layers:
        Q = offset_poly(P, d) if d != 0 else P
        V.extend([(q[0], q[1], z) for q in Q])
    F = []
    for l in range(len(layers) - 1):
        a, b = l * n, (l + 1) * n
        for k in range(n):
            k2 = (k + 1) % n
            F.append([a + k, a + k2, b + k2, b + k])
    F.append(list(range(n))[::-1])
    F.append([(len(layers) - 1) * n + k for k in range(n)])
    return MD(V, F)

def circ(cx, cy, r, n=48, a0=0.0):
    a = a0 + np.linspace(0, 2 * PI, n, endpoint=False)
    return np.stack([cx + r * np.cos(a), cy + r * np.sin(a)], 1)

def rrect(x0, x1, y0, y1, rc, n=6):
    rc = min(rc, (x1 - x0) / 2 * 0.999, (y1 - y0) / 2 * 0.999)
    pts = []
    for (cx, cy, a0) in [(x1 - rc, y0 + rc, -PI / 2), (x1 - rc, y1 - rc, 0), (x0 + rc, y1 - rc, PI / 2), (x0 + rc, y0 + rc, PI)]:
        for k in range(n + 1):
            a = a0 + (PI / 2) * k / n; pts.append((cx + rc * math.cos(a), cy + rc * math.sin(a)))
    return np.array(pts)

def fillet_poly(P, r, n=6):
    P = np.asarray(P, float)
    if poly_area(P) < 0: P = P[::-1]
    out = []; N = len(P)
    for i in range(N):
        p0, p1, p2 = P[i - 1], P[i], P[(i + 1) % N]
        u = (p0 - p1) / np.linalg.norm(p0 - p1); v = (p2 - p1) / np.linalg.norm(p2 - p1)
        ang = math.acos(max(-1, min(1, u @ v)))
        if ang > PI - 1e-3: out.append(p1); continue
        t = r / math.tan(ang / 2)
        t = min(t, 0.45 * np.linalg.norm(p0 - p1), 0.45 * np.linalg.norm(p2 - p1))
        rr = t * math.tan(ang / 2)
        a, b = p1 + u * t, p1 + v * t
        bis = (u + v) / np.linalg.norm(u + v); c = p1 + bis * (rr / math.sin(ang / 2))
        a0 = math.atan2(*(a - c)[::-1]); a1 = math.atan2(*(b - c)[::-1])
        da = (a1 - a0 + PI) % (2 * PI) - PI
        for k in range(n + 1):
            aa = a0 + da * k / n; out.append(c + rr * np.array([math.cos(aa), math.sin(aa)]))
    return np.array(out)

def hull2d(pts):
    pts = sorted(set(map(tuple, np.round(np.asarray(pts), 10))))
    def cross(o, a, b): return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0: lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0: up.pop()
        up.append(p)
    return np.array(lo[:-1] + up[:-1])

def sweep(C, radii, nseg=24, cap=True):
    C = np.asarray(C, float); n = len(C); radii = np.broadcast_to(np.asarray(radii, float), (n,))
    T = np.gradient(C, axis=0); T /= np.linalg.norm(T, axis=1, keepdims=True)
    a = np.array([0, 0, 1.0]) if abs(T[0][2]) < 0.9 else np.array([1.0, 0, 0])
    N = np.cross(T[0], a); N /= np.linalg.norm(N)
    V = []; ph = np.linspace(0, 2 * PI, nseg, endpoint=False)
    for i in range(n):
        N = N - (N @ T[i]) * T[i]; N /= np.linalg.norm(N); Bv = np.cross(T[i], N)
        for p in ph: V.append(C[i] + radii[i] * (math.cos(p) * N + math.sin(p) * Bv))
    F = []
    for i in range(n - 1):
        for k in range(nseg):
            k2 = (k + 1) % nseg
            F.append([i * nseg + k, i * nseg + k2, (i + 1) * nseg + k2, (i + 1) * nseg + k])
    if cap:
        F.append(list(range(nseg))[::-1]); F.append([(n - 1) * nseg + k for k in range(nseg)])
    return MD(V, F)

def bez(P, n):
    P = np.asarray(P, float); t = np.linspace(0, 1, n)[:, None]; k = len(P) - 1
    return sum(math.comb(k, i) * (1 - t) ** (k - i) * t ** i * P[i] for i in range(k + 1))

def cyl(r, z0, z1, seg=48, ch=0.0):
    if ch > 0:
        return lathe([(0, z0), (r - ch, z0), (r, z0 + ch), (r, z1 - ch), (r - ch, z1), (0, z1)], seg)
    return lathe([(0, z0), (r, z0), (r, z1), (0, z1)], seg)

def tube(ri, ro, z0, z1, seg=48, ch=0.0):
    c = ch
    return lathe([(ri + c, z0), (ro - c, z0), (ro, z0 + c), (ro, z1 - c), (ro - c, z1), (ri + c, z1), (ri, z1 - c), (ri, z0 + c)], seg, closed=True)

def cyl_axis(r, p0, p1, seg=48, ch=0.0):
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float); d = p1 - p0; L = np.linalg.norm(d)
    return cyl(r, 0, L, seg, ch).tf(rot_z_to(d), p0)

def box(x0, x1, y0, y1, z0, z1, rc=0.0, rad=0.0):
    if rc > 0: o = rrect(x0, x1, y0, y1, rc)
    else: o = np.array([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
    return prism(o, z0, z1, rad)

def hexagon(rc, n=6, a0=PI / 6):
    return circ(0, 0, rc, n, a0)

# ------------------------------------------------------------------ blender object helpers
PARTS = []; JOINTS = []; ANIM = {}
def to_mesh(name, md, mats):
    me = bpy.data.meshes.new(name)
    me.from_pydata(md.V.tolist(), [], [list(map(int, f)) for f in md.F])
    for m in mats: me.materials.append(m)
    if len(md.F): me.polygons.foreach_set("material_index", np.asarray(md.Mi, np.int32))
    me.validate(); me.update()
    bm = bmesh.new(); bm.from_mesh(me)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(me); bm.free()
    return me

def shade(me, ang=35):
    me.shade_smooth()
    me.set_sharp_from_angle(angle=math.radians(ang))

def new_obj(name, md, mats, moving=False, ang=35, me=None):
    if me is None:
        me = to_mesh(name, md, mats); shade(me, ang)
    ob = bpy.data.objects.new(name, me)
    (COL_MOV if moving else COL_STA).objects.link(ob)
    return ob

def n_bad_faces(me):
    # n-gons whose triangulation covers more area than the polygon (self-overlapping / folded faces)
    me.calc_loop_triangles(); n = len(me.loop_triangles)
    if n == 0: return 0
    ta = np.zeros(n); me.loop_triangles.foreach_get("area", ta)
    tp = np.zeros(n, np.int32); me.loop_triangles.foreach_get("polygon_index", tp)
    pa = np.zeros(len(me.polygons)); me.polygons.foreach_get("area", pa)
    ns = np.zeros(len(pa), np.int32); me.polygons.foreach_get("loop_total", ns)
    return int(np.sum((np.bincount(tp, ta, len(pa)) > pa * 1.001 + 1e-10) & (ns > 4)))

def bool_op(ob, cutters, op='DIFFERENCE', solver='MANIFOLD'):
    if not cutters: return ob
    t0 = time.time(); nv0 = len(ob.data.vertices); backup = ob.data.copy()
    nb0 = n_bad_faces(ob.data)
    res = _bool_op(ob, cutters, op, solver)
    nb1 = n_bad_faces(ob.data) if solver == 'MANIFOLD' else 0
    if solver == 'MANIFOLD' and (len(ob.data.vertices) == nv0 or len(ob.data.polygons) == 0 or nb1 > nb0):
        log(f"  manifold boolean no-op/fail/bad-ngons({nb0}->{nb1}) on {ob.name}, retry EXACT")
        bad = ob.data; ob.data = backup; backup = None
        if bad.users == 0: bpy.data.meshes.remove(bad)
        solver = 'EXACT'
        res = _bool_op(ob, cutters, op, 'EXACT')
    if backup is not None and backup.users == 0: bpy.data.meshes.remove(backup)
    log(f"  bool {op[:4]} {ob.name} x{len(cutters)} {solver} {time.time()-t0:.1f}s -> {len(ob.data.polygons)} faces")
    return res

def _bool_op(ob, cutters, op, solver):
    coll = bpy.data.collections.new("_bc"); COL_TMP.children.link(coll)
    objs = []
    for c in cutters:
        if isinstance(c, MD): c = (c, [ob.data.materials[0] if len(ob.data.materials) else M['alu']])
        md, mats = c
        o = bpy.data.objects.new("_cut", to_mesh("_cut", md, mats)); coll.objects.link(o); objs.append(o)
    mw = ob.matrix_world.copy(); ob.matrix_world = __import__('mathutils').Matrix.Identity(4)
    mod = ob.modifiers.new("B", "BOOLEAN"); mod.operation = op; mod.operand_type = 'COLLECTION'
    mod.collection = coll; mod.solver = solver
    try: mod.material_mode = 'TRANSFER'
    except Exception: pass
    if solver == 'EXACT':
        try: mod.use_self = True; mod.use_hole_tolerant = True
        except Exception: pass
    dg = bpy.context.evaluated_depsgraph_get()
    me_new = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    ob.modifiers.remove(mod)
    old = ob.data; ob.data = me_new
    if old.users == 0: bpy.data.meshes.remove(old)
    for o in objs:
        m = o.data; bpy.data.objects.remove(o); bpy.data.meshes.remove(m)
    bpy.data.collections.remove(coll)
    ob.matrix_world = mw
    shade(ob.data)
    return ob

def solid(name, mds, mats, moving=False, ang=35):
    ob = new_obj(name, mds[0], mats, moving, ang)
    if len(mds) > 1: bool_op(ob, list(mds[1:]), 'UNION')
    return ob

def mat_slot(ob, mat):
    mats = list(ob.data.materials)
    if mat in mats: return mats.index(mat)
    ob.data.materials.append(mat); return len(ob.data.materials) - 1

def face_arrays(me):
    n = len(me.polygons)
    c = np.zeros(n * 3); nn = np.zeros(n * 3)
    me.polygons.foreach_get("center", c); me.polygons.foreach_get("normal", nn)
    return c.reshape(-1, 3), nn.reshape(-1, 3)

def assign_where(ob, mat, pred):
    me = ob.data; c, n = face_arrays(me)
    sel = pred(c, n)
    if not np.any(sel): return 0
    idx = mat_slot(ob, mat)
    mi = np.zeros(len(me.polygons), np.int32); me.polygons.foreach_get("material_index", mi)
    mi[sel] = idx; me.polygons.foreach_set("material_index", mi); me.update()
    return int(sel.sum())

# ------------------------------------------------------------------ cutaway
CUTBOXES = [  # (x0,x1,y0,y1,z0,z1)
    (-0.165, 0.165, -1.0, CUT_Y, -1.0, ZH + 0.040),
    (-0.165, 0.165, -1.0, -0.040, ZH + 0.040, 1.0),
]
def world_bounds(ob):
    V = np.zeros(len(ob.data.vertices) * 3); ob.data.vertices.foreach_get("co", V); V = V.reshape(-1, 3)
    Mw = np.array(ob.matrix_world)
    W = V @ Mw[:3, :3].T + Mw[:3, 3]
    return W.min(0), W.max(0), W

def box_md(b, pad=0.0):
    x0, x1, y0, y1, z0, z1 = b
    return box(x0, x1, y0, y1, z0, z1)

def paint_cut_faces(ob, boxes):
    Mw = np.array(ob.matrix_world)
    def pred(c, n):
        cw = c @ Mw[:3, :3].T + Mw[:3, 3]; nw = n @ Mw[:3, :3].T
        sel = np.zeros(len(c), bool)
        for b in boxes:
            lo = np.array([b[0], b[2], b[4]]); hi = np.array([b[1], b[3], b[5]])
            for k in range(3):
                for side, v in ((0, lo[k]), (1, hi[k])):
                    d = np.zeros(3); d[k] = 1.0 if side == 0 else -1.0
                    on = np.abs(cw[:, k] - v) < 3e-6
                    al = (nw @ d) > 0.95
                    inside = np.ones(len(c), bool)
                    for j in range(3):
                        if j == k: continue
                        inside &= (cw[:, j] >= lo[j] - 1e-6) & (cw[:, j] <= hi[j] + 1e-6)
                    sel |= on & al & inside
        return sel
    return assign_where(ob, M['cut'], pred)

def apply_cut(ob, boxes=CUTBOXES):
    lo, hi, W = world_bounds(ob)
    hit = []
    for b in boxes:
        if (lo[0] < b[1] and hi[0] > b[0] and lo[1] < b[3] and hi[1] > b[2] and lo[2] < b[5] and hi[2] > b[4]):
            hit.append(b)
    if not hit: return ob
    inside = np.zeros(len(W), bool)
    for b in boxes:
        inside |= (W[:, 0] > b[0]) & (W[:, 0] < b[1]) & (W[:, 1] > b[2]) & (W[:, 1] < b[3]) & (W[:, 2] > b[4]) & (W[:, 2] < b[5])
    if inside.all():
        me = ob.data; bpy.data.objects.remove(ob)
        if me.users == 0: bpy.data.meshes.remove(me)
        return None
    if ob.data.users > 1: ob.data = ob.data.copy()
    # cutters are in world space; bool_op works at identity, so express boxes in object local space
    Mw = np.array(ob.matrix_world); Mi = np.linalg.inv(Mw)
    cut = []
    for b in hit:
        md = box_md(b); Vw = md.V
        cut.append((MD(Vw @ Mi[:3, :3].T + Mi[:3, 3], md.F), [M['cut']]))
    bool_op(ob, cut, 'DIFFERENCE')
    paint_cut_faces(ob, hit)
    return ob

def part(ob, name=None, moving=False):
    PARTS.append(dict(name=name or ob.name, object=ob.name, moving=moving))
    return ob

def joint(name, typ, parent, child, axis=(1, 0, 0), origin=(0, 0, 0), ratio=None):
    j = dict(name=name, type=typ, parent=parent, child=child,
             axis=[round(float(a), 7) for a in axis], origin=[round(float(o), 7) for o in origin])
    if ratio is not None: j["ratio"] = ratio
    JOINTS.append(j)

def animate(ob, locs, rots, scales=None):
    ANIM[ob.name] = (np.asarray(locs, float), np.asarray(rots, float), None if scales is None else np.asarray(scales, float))

# ------------------------------------------------------------------ kinematics
FR = np.arange(1, NF + 1)
TH = np.radians((FR - 1) * DEG_PER_F)           # crank angle (rad)
THD = (FR - 1) * DEG_PER_F

def pin_pos(i, th):
    a = th + DELTA[i]
    return np.stack([np.full_like(a, XC[i - 1]), -R * np.sin(a), ZC + R * np.cos(a)], -1)
def wrist_z(i, th):
    a = th + DELTA[i]
    return ZC + R * np.cos(a) + np.sqrt(LROD ** 2 - (R * np.sin(a)) ** 2)

def gpoly(v):
    return 1 - 1.25 * v - 2.25 * v ** 2 + 4.25 * v ** 3 - 1.75 * v ** 4
def valve_lift(i, kind, thdeg):
    phi = (np.asarray(thdeg, float) - OFF[i]) % 720.0
    c = IN_C if kind == 'in' else EX_C
    d = ((phi - c + 360.0) % 720.0) - 360.0
    u = d / HALF_DUR
    v = np.clip(u * u, 0, 1)
    return np.where(np.abs(u) < 1, LMAX * np.clip(gpoly(v), 0, None), 0.0)

def vgeom(i, kind):
    sg = 1.0 if kind == 'in' else -1.0
    xv = XC[i - 1] + (-VXO if kind == 'in' else VXO)
    a = np.array([0.0, sg * math.sin(TV), math.cos(TV)])
    c = np.array([xv, sg * VY, ZH + HC - VY * math.tan(TV)])
    return xv, a, c, sg

# rocker geometry (YZ plane) per side
def rocker_geom(sg):
    a2 = np.array([sg * math.sin(TV), math.cos(TV)])
    c2 = np.array([sg * VY, ZH + HC - VY * math.tan(TV)])
    Q0 = c2 + (0.100 + RHO_V + 0.00002) * a2
    perp = np.array([sg * math.cos(TV), -math.sin(TV)])
    P = Q0 - 0.028 * perp
    d = np.array([-sg * 0.85, -0.53]); d /= np.linalg.norm(d)
    F0 = P + 0.026 * d
    B = Q0 + 0.016 * a2
    return dict(a2=a2, c2=c2, Q0=Q0, P=P, F0=F0, B=B)
RG = {1.0: rocker_geom(1.0), -1.0: rocker_geom(-1.0)}
ZCAM = RG[1.0]['F0'][1] - math.sqrt(0.025 ** 2 - RG[1.0]['F0'][0] ** 2)
for sg in (1.0, -1.0):
    g = RG[sg]
    g['outline'] = hull2d(np.vstack([circ(*g['P'], 0.0145, 64), circ(*g['F0'], 0.010, 96), circ(*g['B'], 0.008, 64)]))
    # dense outline for cam derivation
    O = g['outline']; dense = []
    for k in range(len(O)):
        p0, p1 = O[k], O[(k + 1) % len(O)]
        n = max(2, int(np.linalg.norm(p1 - p0) / 0.00004))
        t = np.linspace(0, 1, n, endpoint=False)[:, None]
        dense.append(p0 + (p1 - p0) * t)
    g['dense'] = np.vstack(dense)
    # lift -> rocker angle table
    ph = np.linspace(0, -sg * 0.8, 4001)
    QP = g['Q0'] - g['P']
    Qy = g['P'][0] + QP[0] * np.cos(ph) - QP[1] * np.sin(ph)
    Qz = g['P'][1] + QP[0] * np.sin(ph) + QP[1] * np.cos(ph)
    f = (Qy - g['Q0'][0]) * g['a2'][0] + (Qz - g['Q0'][1]) * g['a2'][1]   # decreasing from 0
    g['tab_f'] = f[::-1]; g['tab_phi'] = ph[::-1]
def rocker_angle(sg, lift):
    g = RG[sg]
    return np.interp(-np.asarray(lift), g['tab_f'], g['tab_phi'])
log("ZD", ZD, "ZH", ZH, "ZCAM", ZCAM, "P_in", RG[1.0]['P'], "F0", RG[1.0]['F0'])

# ------------------------------------------------------------------ cam lobe derivation (envelope of moving rocker)
NA = 1440; NB = 2880; NOUT = 1440; MARGIN = 0.00003
def derive_lobe(i, kind):
    xv, a, c, sg = vgeom(i, kind); g = RG[sg]
    al = np.arange(NA) * 2 * PI / NA
    lifts = valve_lift(i, kind, np.degrees(2 * al))
    phis = rocker_angle(sg, lifts)
    O = g['dense'] - g['P']
    prof = np.full(NB, np.inf)
    for s in range(0, NA, 120):
        ph = phis[s:s + 120][:, None]; alc = al[s:s + 120][:, None]
        wy = g['P'][0] + O[None, :, 0] * np.cos(ph) - O[None, :, 1] * np.sin(ph)
        wz = g['P'][1] + O[None, :, 0] * np.sin(ph) + O[None, :, 1] * np.cos(ph) - ZCAM
        ly = wy * np.cos(-alc) - wz * np.sin(-alc)
        lz = wy * np.sin(-alc) + wz * np.cos(-alc)
        gam = np.arctan2(-ly, lz) % (2 * PI)
        rho = np.hypot(ly, lz)
        b = (gam / (2 * PI) * NB).astype(int) % NB
        np.minimum.at(prof, b.ravel(), rho.ravel())
    for _ in range(20):
        bad = ~np.isfinite(prof)
        if not bad.any(): break
        prof[bad] = np.minimum(np.roll(prof, 1), np.roll(prof, -1))[bad]
    out = np.minimum(prof[0::2], prof[1::2]) - MARGIN
    gam_out = (np.arange(NOUT) + 0.5) * 2 * PI / NOUT
    # contact check: per sample, minimum gap rocker->cam
    gaps = np.zeros(NA)
    gx = np.concatenate([gam_out - 2 * PI, gam_out, gam_out + 2 * PI]); px = np.concatenate([out, out, out])
    for s in range(0, NA, 120):
        ph = phis[s:s + 120][:, None]; alc = al[s:s + 120][:, None]
        wy = g['P'][0] + O[None, :, 0] * np.cos(ph) - O[None, :, 1] * np.sin(ph)
        wz = g['P'][1] + O[None, :, 0] * np.sin(ph) + O[None, :, 1] * np.cos(ph) - ZCAM
        ly = wy * np.cos(-alc) - wz * np.sin(-alc); lz = wy * np.sin(-alc) + wz * np.cos(-alc)
        gam = np.arctan2(-ly, lz) % (2 * PI); rho = np.hypot(ly, lz)
        gaps[s:s + 120] = (rho - np.interp(gam, gx, px)).min(1)
    return gam_out, out, gaps, lifts

# ------------------------------------------------------------------ chain geometry
D_CC = ZCAM - ZC
def chain_len(p):
    R1 = 21 * p / (2 * PI); R2 = 42 * p / (2 * PI); dR = R2 - R1
    gt = math.acos(-dR / D_CC); Ls = math.sqrt(D_CC ** 2 - dR ** 2)
    return R1 * (2 * PI - 2 * gt) + 2 * Ls + 2 * R2 * gt
NLINK = int(round(chain_len(0.009525) / 0.009525));
if NLINK % 2: NLINK += 1
lo_, hi_ = 0.0088, 0.0102
for _ in range(80):
    mid = 0.5 * (lo_ + hi_)
    if chain_len(mid) - NLINK * mid > 0: lo_ = mid
    else: hi_ = mid
PCH = 0.5 * (lo_ + hi_)
R1C = 21 * PCH / (2 * PI); R2C = 42 * PCH / (2 * PI); dRc = R2C - R1C
GT = math.acos(-dRc / D_CC); LS = math.sqrt(D_CC ** 2 - dRc ** 2)
LA = R1C * (2 * PI - 2 * GT); LB = LS; LC = 2 * R2C * GT; LTOT = LA + LB + LC + LS
C1 = np.array([0.0, ZC]); C2 = np.array([0.0, ZCAM])
def nvec(g): return np.stack([-np.sin(g), np.cos(g)], -1)
def chain_pos(u):
    u = np.asarray(u, float) % LTOT; out = np.zeros(u.shape + (2,))
    m = u < LA; out[m] = C1 + R1C * nvec(GT + u[m] / R1C)
    m = (u >= LA) & (u < LA + LB); t = ((u[m] - LA) / LB)[:, None]
    s0 = C1 + R1C * nvec(np.array(2 * PI - GT)); s1 = C2 + R2C * nvec(np.array(2 * PI - GT)); out[m] = s0 + (s1 - s0) * t
    m = (u >= LA + LB) & (u < LA + LB + LC); out[m] = C2 + R2C * nvec(2 * PI - GT + (u[m] - LA - LB) / R2C)
    m = u >= LA + LB + LC; t = ((u[m] - LA - LB - LC) / LS)[:, None]
    s0 = C2 + R2C * nvec(np.array(GT)); s1 = C1 + R1C * nvec(np.array(GT)); out[m] = s0 + (s1 - s0) * t
    return out
K0 = math.ceil((LA + LB) / PCH)
CRANK_GAP0 = GT
CAM_GAP0 = 2 * PI - GT + (K0 * PCH - LA - LB) / R2C
log(f"chain: {NLINK} links, pitch {PCH*1000:.4f} mm, R1 {R1C*1000:.3f} R2 {R2C*1000:.3f}")

def sprocket_outline(Rp, nt, gap0, ns_per=48, rs=0.0034, tipd=0.0028, beta=math.radians(22)):
    ns = nt * ns_per
    g = np.arange(ns) * 2 * PI / ns
    gaps = gap0 + np.arange(nt) * 2 * PI / nt
    rho = np.full(ns, Rp + tipd)
    tb = math.tan(beta)
    for gj in gaps:
        dlt = (g - gj + PI) % (2 * PI) - PI
        disc = rs ** 2 - (Rp * np.sin(dlt)) ** 2
        rs_ = np.where((disc >= 0) & (np.cos(dlt) > 0), Rp * np.cos(dlt) - np.sqrt(np.maximum(disc, 0)), np.inf)
        den = np.cos(dlt) * tb - np.abs(np.sin(dlt))
        with np.errstate(divide='ignore', invalid='ignore'):
            rf = np.where(den > 0, np.maximum(Rp / np.cos(dlt), (Rp * tb - rs) / den), np.inf)
        rho = np.minimum(rho, np.minimum(rs_, rf))
    return np.stack([-rho * np.sin(g), rho * np.cos(g)], 1)   # (Y,Z) in our angle convention

# ================================================================== BUILD
log("building moving parts")
# ---------------- crankshaft (local: origin on axis, x along axis)
def web_outline(sgn):
    pin = np.array([0, sgn * R])
    cw_dir = -sgn
    pts = [circ(pin[0], pin[1], 0.031, 64)]
    for a in np.linspace(-58, 58, 60):
        aa = math.radians(a)
        pts.append(np.array([[0.068 * math.sin(aa), cw_dir * 0.068 * math.cos(aa)]]))
    for a in (-62, 62):
        aa = math.radians(a)
        pts.append(circ(0.060 * math.sin(aa), cw_dir * 0.060 * math.cos(aa), 0.008, 24))
    return hull2d(np.vstack(pts))
crank = MD()
# snout + front journal
crank += lathe([(0, -0.270), (0.0175, -0.270), (0.019, -0.2685), (0.019, -0.2005), (0.0225, -0.2002), (0.027, -0.1995), (0.027, -0.1655), (0.029, -0.1640), (0, -0.1640)], 96).tf(ZX)
for k in range(1, 4):
    xm = XM[k]
    crank += lathe([(0, xm - 0.0160), (0.0290, xm - 0.0160), (0.0270, xm - 0.0145), (0.0270, xm + 0.0145), (0.0290, xm + 0.0160), (0, xm + 0.0160)], 96).tf(ZX)
crank += lathe([(0, 0.1640), (0.029, 0.1640), (0.027, 0.1655), (0.027, 0.1998), (0.0282, 0.2006), (0, 0.2006)], 96).tf(ZX)
crank += lathe([(0, 0.2008), (0.0445, 0.2008), (0.0460, 0.2018), (0.0460, 0.2108), (0.0448, 0.2120), (0.0160, 0.2120), (0.0150, 0.2135), (0, 0.2135)], 96).tf(ZX)
for i in (1, 2, 3, 4):
    xc = XC[i - 1]; sgn = 1.0 if DELTA[i] == 0 else -1.0
    pinp = np.array([0, 0, sgn * R])
    crank += lathe([(0, xc - 0.0131), (0.0262, xc - 0.0131), (0.0240, xc - 0.0115), (0.0240, xc + 0.0115), (0.0262, xc + 0.0131), (0, xc + 0.0131)], 96).tf(ZX, pinp)
    wo = web_outline(sgn)
    for (x0, x1) in ((xc - 0.030, xc - 0.012), (xc + 0.012, xc + 0.030)):
        crank += prism(wo, x0, x1, rad=0.0018, nr=3).tf(ZX)
crank_ob = part(new_obj("crankshaft", crank, [M['steel']], True), "crankshaft", True)
crank_ob.location = (0, 0, ZC)
animate(crank_ob, np.tile([0, 0, ZC], (NF, 1)), np.stack([TH, 0 * TH, 0 * TH], 1))
joint("main_bearings", "revolute", "block", "crankshaft", (1, 0, 0), (0, 0, ZC))
CRANK_ROT = np.stack([TH, 0 * TH, 0 * TH], 1)
def rigid_with_crank(name, md, mats, parent="crankshaft"):
    ob = part(new_obj(name, md, mats, True), name, True)
    ob.location = (0, 0, ZC)
    animate(ob, np.tile([0, 0, ZC], (NF, 1)), CRANK_ROT)
    joint(name + "_fix", "fixed", parent, name, (1, 0, 0), (0, 0, ZC))
    return ob

# flywheel (local around crank axis)
fw = lathe([(0.0160, 0.2125), (0.0480, 0.2125), (0.0520, 0.2140), (0.1210, 0.2140), (0.1225, 0.2150), (0.1225, 0.2380),
            (0.1150, 0.2380), (0.1130, 0.2372), (0.0720, 0.2372), (0.0700, 0.2290), (0.0500, 0.2290), (0.0480, 0.2300),
            (0.0160, 0.2300)], 160, closed=True).tf(ZX)
fw_ob = rigid_with_crank("flywheel", fw, [M['steel']])
holes = [cyl_axis(0.0056, (0.205, 0.030 * math.cos(k * PI / 3), 0.030 * math.sin(k * PI / 3)), (0.240, 0.030 * math.cos(k * PI / 3), 0.030 * math.sin(k * PI / 3)), 24) for k in range(6)]
holes += [cyl_axis(0.011, (0.205, 0.095 * math.cos(k * PI / 3 + PI / 6), 0.095 * math.sin(k * PI / 3 + PI / 6)), (0.245, 0.095 * math.cos(k * PI / 3 + PI / 6), 0.095 * math.sin(k * PI / 3 + PI / 6)), 40) for k in range(6)]
bool_op(fw_ob, holes)
# ring gear
NT_RG = 110; RPG = 0.1320
g = np.linspace(0, 2 * PI, NT_RG * 12, endpoint=False)
ph = (g * NT_RG / (2 * PI)) % 1.0
prof = np.interp(ph, [0, 0.12, 0.38, 0.62, 0.88, 1.0], [0.1290, 0.1290, 0.1344, 0.1344, 0.1290, 0.1290])
rg_out = np.stack([prof * np.cos(g), prof * np.sin(g)], 1)
rg = prism(rg_out, 0.2262, 0.2380, rad=0.0005, nr=2).tf(ZX)
rg_ob = rigid_with_crank("ring_gear", rg, [M['dark']], "flywheel")
bool_op(rg_ob, [cyl(0.12265, -1, 1, 160).tf(ZX)])
fbolt = join(prism(hexagon(0.0072), 0.0, 0.0055, rad=0.0006, nr=2), lathe([(0, -0.003), (0.0050, -0.003), (0.0050, 0.0003), (0.0082, 0.0003), (0.0082, 0.0012), (0, 0.0012)], 32))
for k in range(6):
    yy, zz = 0.030 * math.cos(k * PI / 3), 0.030 * math.sin(k * PI / 3)
    md = fbolt.tf(rot_z_to((1, 0, 0)), (0.23005, yy, zz))
    rigid_with_crank(f"flywheel_bolt_{k+1}", md, [M['blackox']], "flywheel")

# crank sprocket (21T)
so = sprocket_outline(R1C, 21, CRANK_GAP0)
# prism outline is in (X,Y) = (Y_world, Z_world) then mapped by ZX: (x,y,z)<-(Z,X,Y)
csp_ob = rigid_with_crank("crank_sprocket", prism(so, XCH - 0.00265, XCH + 0.00265).tf(ZX), [M['sprocket']])
bool_op(csp_ob, [tube(0.0150, 0.0262, XCH - 0.0065, XCH + 0.0065, 96, 0.0006).tf(ZX)], 'UNION')
bool_op(csp_ob, [cyl(0.0191, -1, 1, 96).tf(ZX)])
# crank pulley / damper
pul_hub = lathe([(0.0191, -0.2405), (0.0300, -0.2405), (0.0300, -0.2470), (0.0480, -0.2470), (0.0480, -0.2520), (0.0300, -0.2520), (0.0300, -0.2700), (0.0191, -0.2700)], 96, closed=True).tf(ZX)
rigid_with_crank("crank_pulley_hub", pul_hub, [M['dark']])
rub = tube(0.0482, 0.0538, -0.2715, -0.2445, 96, 0.0004).tf(ZX)
rigid_with_crank("damper_rubber", rub, [M['rubber']])
pr = [(0.0540, -0.2445)]
xs = np.linspace(-0.2700, -0.2480, 7)
pr += [(0.0660, -0.2445), (0.0660, -0.2470)]
for k in range(6):
    xa, xb = xs[k], xs[k + 1]
    pr += [(0.0685, xb - 0.0003), (0.0705, (xa + xb) / 2), (0.0685, xa + 0.0003)][::1]
pr = [(0.0540, -0.2445), (0.0660, -0.2445), (0.0672, -0.2465), (0.0690, -0.2480)]
for k in range(6):
    xa = -0.2480 - k * 0.0037
    pr += [(0.0705, xa - 0.00185), (0.0690, xa - 0.0037)]
pr += [(0.0672, -0.2717), (0.0640, -0.2717), (0.0540, -0.2717)]
rim = lathe(pr, 160, closed=True).tf(ZX)
rigid_with_crank("damper_ring", rim, [M['dark']])
pbolt = join(prism(hexagon(0.0110), 0.0026, 0.0111, rad=0.0008, nr=2), lathe([(0, 0.0), (0.0150, 0.0), (0.0150, 0.0027), (0, 0.0027)], 48))
rigid_with_crank("crank_pulley_bolt", pbolt.tf(rot_z_to((-1, 0, 0)), (-0.27005, 0, 0)), [M['blackox']])

# ---------------- connecting rods, caps, bolts, pistons, pins, rings, clips
ROD_W = 0.011
def prismYZ(outline, x0, x1, rad=0.0, nr=2):
    return prism(outline, x0, x1, rad, nr).tf(ZX)   # outline (Y,Z), extrude along X

def build_rod():
    big = hull2d(np.vstack([circ(0, 0, 0.0335, 96), rrect(-0.0375, 0.0375, -0.0005, 0.0150, 0.004)]))
    big = big[big[:, 1] >= -1e-9]
    big = hull2d(np.vstack([big, np.array([[-0.0375, 0.0], [0.0375, 0.0]])]))
    shank = np.array([[-0.0125, 0.010], [0.0125, 0.010], [0.0085, LROD - 0.012], [-0.0085, LROD - 0.012]])
    small = hull2d(np.vstack([circ(0, LROD, 0.0165, 64), circ(0, LROD - 0.024, 0.0090, 32)]))
    return [prismYZ(big, -ROD_W, ROD_W, 0.0012), prismYZ(shank, -0.0095, 0.0095, 0.0010), prismYZ(small, -0.0100, 0.0100, 0.0012)]
def build_cap():
    lower = hull2d(np.vstack([circ(0, 0, 0.0335, 96), rrect(-0.0375, 0.0375, -0.0275, 0.0005, 0.004)]))
    lower = lower[lower[:, 1] <= 1e-9]
    lower = hull2d(np.vstack([lower, np.array([[-0.0375, 0.0], [0.0375, 0.0]])]))
    return prismYZ(lower, -ROD_W, ROD_W, 0.0012)
ROD_BOLT_Y = 0.0300
rod_cutters = [cyl(0.0242, -1, 1, 128).tf(ZX), cyl(0.0112, -1, 1, 64).tf(ZX, (0, 0, LROD)),
               box(-1, 1, -1, 1, -1, 0.00003)]
for yb in (-ROD_BOLT_Y, ROD_BOLT_Y):
    rod_cutters.append(cyl(0.0045, -0.05, 0.012, 32).tf(None, (0, yb, 0)))
# I-beam pockets
pock = np.array([[-0.0085, 0.040], [0.0085, 0.040], [0.0055, LROD - 0.034], [-0.0055, LROD - 0.034]])
pock = fillet_poly(pock, 0.003, 4)
rod_cutters += [prismYZ(pock, 0.0065, 0.02), prismYZ(pock, -0.02, -0.0065)]
cap_cutters = [cyl(0.0242, -1, 1, 128).tf(ZX), box(-1, 1, -1, 1, -0.00003, 1)]
for yb in (-ROD_BOLT_Y, ROD_BOLT_Y):
    cap_cutters.append(cyl(0.0045, -0.05, 0.05, 32).tf(None, (0, yb, 0)))
    cap_cutters.append(cyl(0.0068, -0.1, -0.0240, 32).tf(None, (0, yb, 0)))
rbolt = join(lathe([(0, -0.0300), (0.0050, -0.0300), (0.0058, -0.0293), (0.0058, -0.02405), (0.0042, -0.02405), (0.0042, 0.0100), (0.0036, 0.0105), (0, 0.0105)], 32))
rbolt_head = prism(circ(0, 0, 0.0058, 12, PI / 12) * 1.0, -0.0300, -0.02405, 0.0004, 1)
# template meshes (shared between the four rods)
tmp_rod = solid("_rod_tpl", build_rod(), [M['forged']], True); bool_op(tmp_rod, rod_cutters)
tmp_cap = new_obj("_cap_tpl", build_cap(), [M['forged']], True); bool_op(tmp_cap, cap_cutters)

def build_piston():
    prof = [(0, -0.0280), (0.0392, -0.0280), (0.0398, -0.0272), (0.0398, 0.0105), (0.0395, 0.0108), (0.0355, 0.0108),
            (0.0355, 0.0142), (0.0394, 0.0142), (0.0394, 0.0180), (0.0355, 0.0180), (0.0355, 0.0193), (0.0394, 0.0193),
            (0.0394, 0.0235), (0.0355, 0.0235), (0.0355, 0.0248), (0.0393, 0.0248), (0.0393, 0.0300), (0.0388, 0.0305), (0, 0.0305)]
    body = lathe(prof, 128)
    return body
pist_cut = [lathe([(0, -0.0300), (0.0365, -0.0300), (0.0365, -0.0060), (0.0320, 0.0060), (0.0300, 0.0150), (0.0250, 0.0185), (0, 0.0190)], 96)]
pist_add = [cyl(0.0165, 0.0115, 0.0370, 64).tf(ZX), cyl(0.0165, -0.0370, -0.0115, 64).tf(ZX)]
tmp_pis = new_obj("_pis_tpl", build_piston(), [M['piston']], True)
bool_op(tmp_pis, pist_cut)
bool_op(tmp_pis, pist_add, 'UNION')
bool_op(tmp_pis, [tube(0.03975, 0.060, -0.050, 0.0106, 128), tube(0.03545, 0.060, 0.01075, 0.01425, 128)])
pc = [cyl(0.01110, -0.05, 0.05, 64).tf(ZX)]
for sx in (-1, 1):
    pc.append(cyl(0.0122, 0.0338, 0.0352, 64).tf(ZX if sx > 0 else ZX, (0 if sx > 0 else -0.0352 - 0.0338, 0, 0)))
    pc.append(box(0.0300, 0.0600, -0.0500, 0.0500, -0.0600, -0.0080).tf(np.diag([sx, 1, 1]) if sx < 0 else None))
for k in range(10):
    aa = 2 * PI * (k + 0.5) / 10
    pc.append(cyl_axis(0.0009, (0.030 * math.cos(aa), 0.030 * math.sin(aa), 0.0125), (0.041 * math.cos(aa), 0.041 * math.sin(aa), 0.0125), 12))
# valve reliefs (relative to cylinder axis; same for each cylinder)
for kind in ('in', 'ex'):
    xv, a, c, sg = vgeom(1, kind)
    cc = np.array([xv - XC[0], c[1], 0.0305 + 0.0])
    # relief: cylinder along valve axis, floor 1.0 mm below crown at valve centre
    p0 = np.array([cc[0], c[1], 0.0305 - 0.0010]); pc.append(cyl_axis(0.0190, p0, p0 + 0.03 * a, 64))
bool_op(tmp_pis, pc)
pin_md = lathe([(0.0062, -0.0332), (0.0104, -0.0332), (0.0110, -0.0326), (0.0110, 0.0326), (0.0104, 0.0332), (0.0062, 0.0332), (0.0062, -0.0332)][:-1], 64, closed=True).tf(ZX)
clip_md = lathe(list(zip(0.0113 + 0.0006 * np.cos(np.linspace(0, 2 * PI, 10, endpoint=False)), 0.0345 + 0.0006 * np.sin(np.linspace(0, 2 * PI, 10, endpoint=False)))), 48, closed=True, a0=0.3, a1=2 * PI - 0.3).tf(ZX)
def ring_md(z0, z1, kind):
    if kind == 'oil':
        p = [(0.0361, z0), (0.0399, z0), (0.0399, z0 + 0.00065), (0.0388, z0 + 0.00065), (0.0388, z1 - 0.00065), (0.0399, z1 - 0.00065), (0.0399, z1), (0.0361, z1)]
    elif kind == 'second':
        p = [(0.0361, z0), (0.0399, z0), (0.0399, z0 + 0.0003), (0.0396, z1), (0.0361, z1)]
    else:
        p = [(0.0361, z0), (0.0398, z0), (0.0399, z0 + 0.0003), (0.0399, z1 - 0.0003), (0.0398, z1), (0.0361, z1)]
    return lathe(p, 128, closed=True, a0=0.007, a1=2 * PI - 0.007)
RINGS = [(0.02355, 0.02475, 'top'), (0.01805, 0.01925, 'second'), (0.01085, 0.01415, 'oil')]

for i in (1, 2, 3, 4):
    xc = XC[i - 1]
    pins = pin_pos(i, TH); wz = wrist_z(i, TH)
    wr = np.stack([np.full(NF, xc), np.zeros(NF), wz], 1)
    d = wr - pins; beta = np.arctan2(-d[:, 1], d[:, 2])
    rod_rot = np.stack([beta, 0 * beta, 0 * beta], 1)
    rod = part(new_obj(f"rod_{i}", None, None, True, me=tmp_rod.data), f"rod_{i}", True)
    animate(rod, pins, rod_rot)
    cap = part(new_obj(f"rod_cap_{i}", None, None, True, me=tmp_cap.data), f"rod_cap_{i}", True)
    animate(cap, pins, rod_rot)
    joint(f"crankpin_{i}", "revolute", "crankshaft", f"rod_{i}", (1, 0, 0), pins[0])
    joint(f"rod_cap_{i}_fix", "fixed", f"rod_{i}", f"rod_cap_{i}", (1, 0, 0), pins[0])
    for kb, yb in enumerate((-ROD_BOLT_Y, ROD_BOLT_Y)):
        nm = f"rod_bolt_{i}_{kb+1}"
        ob = part(new_obj(nm, join(rbolt, rbolt_head).tf(None, (0, yb, 0)), [M['blackox']], True), nm, True)
        animate(ob, pins, rod_rot); joint(nm + "_fix", "fixed", f"rod_cap_{i}", nm, (1, 0, 0), pins[0])
    pis = part(new_obj(f"piston_{i}", None, None, True, me=tmp_pis.data), f"piston_{i}", True)
    animate(pis, wr, np.zeros((NF, 3)))
    joint(f"bore_{i}", "prismatic", "block", f"piston_{i}", (0, 0, 1), wr[0])
    joint(f"wristpin_{i}", "revolute", f"piston_{i}", f"rod_{i}", (1, 0, 0), wr[0])
    for nm, md, mt in [(f"wrist_pin_{i}", pin_md, M['steel']), (f"circlip_{i}_1", clip_md, M['blackox']),
                       (f"circlip_{i}_2", clip_md.tf(np.diag([-1.0, 1, 1])), M['blackox'])] + \
                      [(f"ring_{i}_{k+1}", ring_md(z0, z1, kd), M['dark'] if kd != 'top' else M['steel']) for k, (z0, z1, kd) in enumerate(RINGS)]:
        ob = part(new_obj(nm, md, [mt], True), nm, True)
        animate(ob, wr, np.zeros((NF, 3))); joint(nm + "_fix", "fixed", f"piston_{i}", nm, (0, 0, 1), wr[0])
for t in (tmp_rod, tmp_cap, tmp_pis):
    bpy.data.objects.remove(t)
log("crank/rods/pistons done")

# ---------------- camshaft with derived lobes
cam = lathe([(0, XCH - 0.0060), (0.0150, XCH - 0.0060), (0.0160, XCH - 0.0050), (0.0160, -0.1905), (0.0185, -0.1900), (0.0185, -0.1700),
             (0.0125, -0.1690), (0.0125, 0.1840), (0.0115, 0.1855), (0, 0.1855)], 96).tf(ZX)
for xm in XM[1:]:
    cam += lathe([(0, xm - 0.0095), (0.0175, xm - 0.0095), (0.0185, xm - 0.0085), (0.0185, xm + 0.0085), (0.0175, xm + 0.0095), (0, xm + 0.0095)], 96).tf(ZX)
LOBES = {}
lobe_report = []
for i in (1, 2, 3, 4):
    for kind in ('in', 'ex'):
        gam, rho, gaps, lifts = derive_lobe(i, kind)
        xv = vgeom(i, kind)[0]
        LOBES[(i, kind)] = (gam, rho)
        outline = np.stack([-rho * np.sin(gam), rho * np.cos(gam)], 1)
        cam += prism(outline, xv - 0.0060, xv + 0.0060, rad=0.0006, nr=2).tf(ZX)
        opn = lifts > 1e-5
        lobe_report.append((i, kind, float(rho.min()), float(rho.max()), float(gaps.min()), float(gaps.max()), float(gaps[opn].max()) if opn.any() else 0))
for r_ in lobe_report:
    log("lobe cyl%d %s base %.4f nose %.4f gap min %.6f max %.6f max-while-open %.6f" % r_)
cam_ob = part(new_obj("camshaft", cam, [M['dark']], True), "camshaft", True)
cam_ob.location = (0, 0, ZCAM)
CAM_ROT = np.stack([TH / 2, 0 * TH, 0 * TH], 1)
animate(cam_ob, np.tile([0, 0, ZCAM], (NF, 1)), CAM_ROT)
joint("cam_bearings", "revolute", "cylinder_head", "camshaft", (1, 0, 0), (0, 0, ZCAM))
joint("timing_chain", "coupling", "crankshaft", "camshaft", (1, 0, 0), (0, 0, ZCAM), ratio=0.5)
def rigid_with_cam(name, md, mats):
    ob = part(new_obj(name, md, mats, True), name, True)
    animate(ob, np.tile([0, 0, ZCAM], (NF, 1)), CAM_ROT)
    joint(name + "_fix", "fixed", "camshaft", name, (1, 0, 0), (0, 0, ZCAM))
    return ob
so2 = sprocket_outline(R2C, 42, CAM_GAP0, 40)
cs2_ob = rigid_with_cam("cam_sprocket", prism(so2, XCH - 0.00265, XCH + 0.00265).tf(ZX), [M['sprocket']])
bool_op(cs2_ob, [tube(0.0120, 0.0300, XCH - 0.0070, XCH + 0.0065, 96, 0.0006).tf(ZX), tube(0.0520, 0.0560, XCH - 0.0040, XCH + 0.0040, 160, 0.0005).tf(ZX)], 'UNION')
lh = [cyl(0.0161, -1, 1, 96).tf(ZX)]
for k in range(5):
    aa = 2 * PI * k / 5 + 0.3
    lh.append(cyl_axis(0.0105, (-0.3, 0.041 * math.cos(aa), 0.041 * math.sin(aa)), (0.3, 0.041 * math.cos(aa), 0.041 * math.sin(aa)), 48))
lh.append(cyl_axis(0.0012, (-0.3, 0, 0.056), (XCH - 0.0018, 0, 0.056), 16))   # timing mark dimple
bool_op(cs2_ob, lh)
cbolt = join(prism(hexagon(0.0100), 0.0026, 0.0101, rad=0.0008, nr=2), lathe([(0, 0.0), (0.0140, 0.0), (0.0140, 0.0027), (0, 0.0027)], 48))
rigid_with_cam("cam_sprocket_bolt", cbolt.tf(rot_z_to((-1, 0, 0)), (XCH - 0.00705, 0, 0)), [M['blackox']])
joint("chain_sprockets", "coupling", "crank_sprocket", "cam_sprocket", (1, 0, 0), (XCH, 0, ZCAM), ratio=0.5)
log("camshaft done")

# ---------------- valves, springs, retainers, keepers, rockers
valve_prof = [(0, -0.0040), (0.0150, -0.0037), (0.0170, -0.0034), (0.0170, -0.0028), (0.01435, -0.0004),
              (0.0122, 0.0008), (0.0090, 0.0030), (0.0062, 0.0065), (0.0045, 0.0110), (0.0036, 0.0170), (0.0035, 0.0200),
              (0.0035, 0.0885), (0.0031, 0.0890), (0.0031, 0.0905), (0.0035, 0.0910), (0.0035, 0.0925), (0.0031, 0.0930),
              (0.0031, 0.0945), (0.0035, 0.0950), (0.0035, 0.0995), (0.0031, 0.1000), (0, 0.1000)]
def valve_md(kind):
    s = 1.0 if kind == 'in' else 0.86
    p = [(r * s if (r > 0.0036) else r, z) for (r, z) in valve_prof]
    return lathe(p, 96)
S_SEAT = 0.0500; S_RET = 0.0880; H0 = S_RET - (S_SEAT + 0.0009) - 0.0001
def spring_md():
    rm, rw = 0.0120, 0.00175
    turns = 7.0; n = int(turns * 64)
    t = np.linspace(0, turns, n)
    # closed ends: first & last turn pitch = wire dia
    zs = np.interp(t, [0, 1, turns - 1, turns], [rw, rw + 2 * rw * 1.02, H0 - rw - 2 * rw * 1.02, H0 - rw])
    C = np.stack([rm * np.cos(2 * PI * t), rm * np.sin(2 * PI * t), zs], 1)
    return sweep(C, rw, 16)
SPRING = spring_md()
retainer = lathe([(0.0061, 0.0855), (0.0098, 0.0855), (0.0100, 0.0880 - 0.00005), (0.0150, 0.0880), (0.0150, 0.0905), (0.0140, 0.0915),
                  (0.0073, 0.0915), (0.0061, 0.0855)][:-1], 96, closed=True)
keepers = lathe([(0.00365, 0.0865), (0.0059, 0.0865), (0.0071, 0.0925), (0.0071, 0.0950), (0.00365, 0.0950)], 48, closed=True)
guide_md = join(tube(0.0037, 0.0060, 0.040, 0.066, 48, 0.0003), lathe([(0.0037, 0.060), (0.0072, 0.060), (0.0075, 0.068), (0.0062, 0.0715), (0.0037, 0.0715)], 48, closed=True))
seat_washer = tube(0.0062, 0.0150, S_SEAT, S_SEAT + 0.0008, 64, 0.0002)

def screw_parts(sg):
    g = RG[sg]; a3 = np.array([0, *g['a2']]); Q = np.array([0, *g['Q0']])
    dome_r = RHO_V; cap_h = dome_r - math.sqrt(dome_r ** 2 - 0.0035 ** 2)
    prof = [(0, -dome_r)]
    for t in np.linspace(0, 1, 8)[1:]:
        r_ = 0.0035 * t; prof.append((r_, -math.sqrt(dome_r ** 2 - r_ ** 2)))
    zz = -math.sqrt(dome_r ** 2 - 0.0035 ** 2)
    k = 0
    z = zz + 0.002
    prof.append((0.0035, z))
    while z < 0.0330:
        prof += [(0.0031, z + 0.0004), (0.0035, z + 0.0008)]; z += 0.0008
    prof += [(0.0032, 0.0340), (0.0010, 0.0340), (0.0010, 0.0332), (0, 0.0332)]
    scr = lathe(prof, 32)
    nut = prism(hexagon(0.0063), 0.0241, 0.0300, rad=0.0006, nr=2)
    return scr, nut, a3, Q
NUT_ME = {}

rocker_tpl = {}
for sg in (1.0, -1.0):
    g = RG[sg]
    mds = [prism(g['outline'], -0.0060, 0.0060, rad=0.0010, nr=2).tf(ZX), prismYZ(circ(*g['P'], 0.0145, 64), -0.0070, 0.0070, 0.0010)]
    a3 = np.array([0, *g['a2']]); Q = np.array([0, *g['Q0']])
    cuts = [cyl(0.0092, -1, 1, 64).tf(ZX, (0, *g['P'])), cyl_axis(0.0037, Q - 0.05 * a3, Q + 0.06 * a3, 32)]
    tmp = solid("_rk", mds, [M['forged']], True); bool_op(tmp, cuts)
    rocker_tpl[sg] = tmp

for i in (1, 2, 3, 4):
    for kind in ('in', 'ex'):
        xv, a, c, sg = vgeom(i, kind)
        lifts = valve_lift(i, kind, THD)
        beta = -sg * TV
        vrot = np.tile([beta, 0, 0], (NF, 1))
        vloc = c[None, :] - lifts[:, None] * a[None, :]
        nm = f"valve_{kind}_{i}"
        vob = part(new_obj(nm, valve_md(kind), [M['steel']], True), nm, True)
        animate(vob, vloc, vrot)
        joint(f"valve_guide_{kind}_{i}", "prismatic", "cylinder_head", nm, -a, c)
        for nm2, md, mt in [(f"retainer_{kind}_{i}", retainer, M['steel']), (f"keepers_{kind}_{i}", keepers, M['dark'])]:
            ob = part(new_obj(nm2, md, [mt], True), nm2, True); animate(ob, vloc, vrot)
            joint(nm2 + "_fix", "fixed", nm, nm2, -a, c)
        sp_base = c + (S_SEAT + 0.0009) * a
        nm2 = f"spring_{kind}_{i}"
        ob = part(new_obj(nm2, SPRING, [M['spring']], True, ang=60), nm2, True)
        animate(ob, np.tile(sp_base, (NF, 1)), vrot, np.stack([np.ones(NF), np.ones(NF), (H0 - lifts) / H0], 1))
        joint(nm2 + "_compress", "prismatic", "cylinder_head", nm2, -a, sp_base)
        # static valve-train bits in head
        for nm3, md, mt in [(f"valve_guide_{kind}_{i}", guide_md, M['bronze']), (f"spring_seat_{kind}_{i}", seat_washer, M['steel'])]:
            ob = new_obj(nm3, md.tf(rot_z_to(a), c), [mt], False)
            ob = apply_cut(ob)
            if ob: part(ob, nm3, False)
        # rocker
        g = RG[sg]; P3 = np.array([xv, *g['P']])
        phis = rocker_angle(sg, lifts)
        rrot = np.stack([phis, 0 * phis, 0 * phis], 1)
        nm4 = f"rocker_{kind}_{i}"
        rk = part(new_obj(nm4, None, None, True, me=rocker_tpl[sg].data.copy()), nm4, True)
        # mesh is in world-rest YZ coords with x centred at 0: shift to pivot-local
        rk.data.transform(__import__('mathutils').Matrix.Translation((0, -g['P'][0], -g['P'][1])))
        animate(rk, np.tile(P3, (NF, 1)), rrot)
        joint(f"rocker_shaft_{kind}_{i}", "revolute", f"rocker_shaft_{kind}", nm4, (1, 0, 0), P3)
        scr, nut, a3, Q = screw_parts(sg)
        R3 = rot_z_to(a3)
        for nm5, md, mt in [(f"adjuster_{kind}_{i}", scr, M['steel']), (f"locknut_{kind}_{i}", nut, M['zinc'])]:
            mdw = md.tf(R3, Q - np.array([0, *g['P']]))
            ob = part(new_obj(nm5, mdw, [mt], True), nm5, True)
            if nm5.startswith("locknut"):
                bool_op(ob, [cyl_axis(0.00365, Q - np.array([0, *g['P']]), Q - np.array([0, *g['P']]) + 0.04 * a3, 32)])
            animate(ob, np.tile(P3, (NF, 1)), rrot)
            joint(nm5 + "_fix", "fixed", nm4, nm5, (1, 0, 0), P3)
for t in rocker_tpl.values():
    bpy.data.objects.remove(t)
log("valvetrain done")

# ---------------- timing chain links
def plate_outline(he, hw):
    pts = []
    for a in np.linspace(PI / 2, 3 * PI / 2, 24):
        pts.append((he * math.cos(a), he * math.sin(a)))
    for y in np.linspace(0, PCH, 30)[1:-1]:
        pts.append((y, -(0.5 * (he + hw) + 0.5 * (he - hw) * math.cos(2 * PI * y / PCH))))
    for a in np.linspace(-PI / 2, PI / 2, 24):
        pts.append((PCH + he * math.cos(a), he * math.sin(a)))
    for y in np.linspace(PCH, 0, 30)[1:-1]:
        pts.append((y, (0.5 * (he + hw) + 0.5 * (he - hw) * math.cos(2 * PI * y / PCH))))
    return np.array(pts)
# link-local: x across chain, y along pitch, z normal; prism outline is (y,z) extruded along x
inner = MD()
for yy in (0.0, PCH):
    inner += tube(0.0026, 0.003175, -0.00275, 0.00275, 32, 0.0002).tf(ZX, (0, yy, 0))
    inner += tube(0.0017, 0.0025, -0.00405, 0.00405, 24, 0.0).tf(ZX, (0, yy, 0))
po = plate_outline(0.0043, 0.0035)
tmpi = new_obj("_inner_plates", join(prismYZ(po, 0.00285, 0.00405, 0.0003, 1), prismYZ(po, -0.00405, -0.00285, 0.0003, 1)), [M['chain']], True)
bool_op(tmpi, [cyl(0.0017, -1, 1, 24).tf(ZX), cyl(0.0017, -1, 1, 24).tf(ZX, (0, PCH, 0))])
po2 = plate_outline(0.0044, 0.0036)
outer = join(prismYZ(po2, 0.00415, 0.00535, 0.0003, 1), prismYZ(po2, -0.00535, -0.00415, 0.0003, 1))
for yy in (0.0, PCH):
    outer += lathe([(0, -0.0062), (0.0012, -0.0062), (0.0018, -0.0058), (0.0018, -0.00545), (0.00159, -0.00545), (0.00159, 0.00545),
                    (0.0018, 0.00545), (0.0018, 0.0058), (0.0012, 0.0062), (0, 0.0062)], 24).tf(ZX, (0, yy, 0))
inner_full = join(MD(np.array([v.co[:] for v in tmpi.data.vertices]), [list(p.vertices) for p in tmpi.data.polygons]), inner)
bpy.data.objects.remove(tmpi)
inner_me = to_mesh("chain_inner_link", inner_full, [M['chain']]); shade(inner_me)
outer_me = to_mesh("chain_outer_link", outer, [M['chain']]); shade(outer_me)
sshift = R1C * TH
uk0 = np.arange(NLINK) * PCH
for k in range(NLINK):
    u = uk0[k] + sshift
    p0 = chain_pos(u); p1 = chain_pos(u + PCH)
    d = p1 - p0; beta = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    loc = np.stack([np.full(NF, XCH), p0[:, 0], p0[:, 1]], 1)
    nm = f"chain_link_{k+1:03d}"
    ob = part(new_obj(nm, None, None, True, me=(inner_me if k % 2 == 0 else outer_me)), nm, True)
    animate(ob, loc, np.stack([beta, 0 * beta, 0 * beta], 1))
    prev = f"chain_link_{(k - 1) % NLINK + 1:03d}"
    joint(f"chain_pin_{k+1:03d}", "revolute", prev, nm, (1, 0, 0), loc[0])
log("chain done")

# ================================================================== STATIC STRUCTURE
log("building block")
blk_out = np.array([(-0.104, ZC - 0.035), (0.104, ZC - 0.035), (0.104, ZC - 0.027), (0.100, ZC - 0.024), (0.100, ZC + 0.060),
                    (0.075, ZC + 0.105), (0.075, ZD), (-0.075, ZD), (-0.075, ZC + 0.105), (-0.100, ZC + 0.060), (-0.100, ZC - 0.024), (-0.104, ZC - 0.027)])
block = new_obj("block", prismYZ(fillet_poly(blk_out, 0.004, 4), -0.200, 0.200, 0.0025, 3), [M['alu']])
adds = []
for xm in XM:   # ribs on back and on the bulkhead line of the skirt
    for sy in (1,):
        adds.append(prismYZ(np.array([(0.070, ZC + 0.100), (0.099, ZC + 0.058), (0.104, ZC - 0.020), (0.096, ZC - 0.020), (0.094, ZC + 0.056), (0.068, ZC + 0.096)]) * np.array([sy, 1]), xm - 0.004, xm + 0.004, 0.0012))
for xs in (-0.135, 0.135):
    adds.append(box(xs - 0.006, xs + 0.006, 0.073, 0.079, ZC + 0.110, ZD - 0.012, 0.002, 0.0015))
adds.append(cyl_axis(0.030, (0.06, 0.095, ZC + 0.040), (0.06, 0.112, ZC + 0.030), 64, 0.002))   # oil filter boss
for yy in (-0.045, 0.045):   # front bosses for guides
    pass
bool_op(block, adds, 'UNION')
jacket = box(-0.183, 0.183, -0.060, 0.060, ZD - 0.100, ZD - 0.007, 0.012, 0.003)
bool_op(block, [jacket])
bool_op(block, [cyl(0.0455, ZD - 0.1060, ZD - 0.0060, 128).tf(None, (xc, 0, 0)) for xc in XC], 'UNION')
bc = []
for xc in XC:
    bc.append((cyl(RB, ZC + 0.068, ZD + 0.010, 192).tf(None, (xc, 0, 0)), [M['honed']]))
    bc.append(box(xc - 0.033, xc + 0.033, -0.092, 0.092, ZC - 0.10, ZC + 0.090, 0.006))
    for (dx, dy) in ((0.0, 0.052), (0.0, -0.052)):
        bc.append(cyl(0.0040, ZD - 0.020, ZD + 0.010, 24).tf(None, (xc + dx, dy, 0)))
bc.append(box(-0.192, 0.192, -0.092, 0.092, ZC - 0.10, ZC, 0.0))
bc.append((cyl(0.0285, -0.25, 0.25, 128).tf(ZX, (0, 0, ZC)), [M['honed']]))
for xm in XM:
    for yy in (-0.047, 0.047):
        bc.append(cyl(0.0052, ZD - 0.080, ZD + 0.010, 24).tf(None, (xm, yy, 0)))
    for yy in (-0.034, 0.034):
        bc.append(cyl(0.0046, ZC - 0.010, ZC + 0.050, 24).tf(None, (xm, yy, 0)))
bc.append(cyl_axis(0.0045, (-0.21, 0.066, ZC + 0.072), (0.21, 0.066, ZC + 0.072), 24))   # main oil gallery
bool_op(block, bc)
part(apply_cut(block), "block", False)
log("block done")

# gasket
gk = new_obj("head_gasket", box(-0.200, 0.200, -0.075, 0.075, ZD, ZH, 0.006), [M['gasket']])
gc = [cyl(0.0405, ZD - 0.01, ZH + 0.01, 128).tf(None, (xc, 0, 0)) for xc in XC]
gc += [cyl(0.0058, ZD - 0.01, ZH + 0.01, 24).tf(None, (xm, yy, 0)) for xm in XM for yy in (-0.047, 0.047)]
gc += [cyl(0.0040, ZD - 0.01, ZH + 0.01, 24).tf(None, (xc, yy, 0)) for xc in XC for yy in (-0.052, 0.052)]
bool_op(gk, gc)
for xc in XC:   # fire rings
    pass
part(apply_cut(gk), "head_gasket", False)

# ---------------- cylinder head
log("building head")
RAIL_TOP = 0.455
head = new_obj("cylinder_head", box(-0.200, 0.200, -0.078, 0.078, ZH, RAIL_TOP, 0.006, 0.0025), [M['alu_head']])
hc = [box(-0.190, 0.190, -0.068, 0.068, ZH + 0.060, 0.60, 0.010)]
def chamber_md(xc):
    n = 128; ang = np.linspace(0, 2 * PI, n, endpoint=False)
    r = 0.0390; y = r * np.sin(ang); x = xc + r * np.cos(ang)
    zt = ZH + HC - np.abs(y) * math.tan(TV)
    zb = ZH - 0.003
    V = [(x[k], y[k], zb) for k in range(n)] + [(x[k], y[k], zt[k]) for k in range(n)]
    F = [[k, (k + 1) % n, n + (k + 1) % n, n + k] for k in range(n)]
    F.append(list(range(n))[::-1])
    half = n // 2   # y>=0 for k in [0, n/2], y<=0 for k in [n/2, n]
    F.append([n + k for k in range(0, half + 1)])
    F.append([n + (k % n) for k in range(half, n + 1)])
    return MD(V, F)
for i in (1, 2, 3, 4):
    xc = XC[i - 1]
    hc.append((chamber_md(xc), [M['alu']]))
    for kind in ('in', 'ex'):
        xv, a, c, sg = vgeom(i, kind)
        hc.append(cyl_axis(0.0037, c, c + 0.090 * a, 24))                     # guide bore
        hc.append(cyl_axis(0.0162, c + S_SEAT * a, c + 0.140 * a, 64))          # spring pocket
        Pp = bez([c - 0.001 * a, c + 0.024 * a, np.array([xv, sg * 0.060, ZH + 0.030]), np.array([xv, sg * 0.100, ZH + 0.030])], 40)
        ks = 1.0 if kind == 'in' else 0.86
        hc.append((sweep(Pp, ks * np.linspace(0.0148, 0.0135, 40), 40), [M['alu']]))   # port
    # spark plug bore (intake side)
    pp = np.array([xc + 0.022, 0.012, ZH + HC - 0.012 * math.tan(TV)]); b = np.array([0, math.sin(math.radians(55)), math.cos(math.radians(55))])
    hc.append(cyl_axis(0.0070, pp - 0.004 * b, pp + 0.022 * b, 32))
    hc.append(cyl_axis(0.0115, pp + 0.020 * b, pp + 0.140 * b, 48))
for xm in XM:
    for yy in (-0.047, 0.047):
        hc.append(cyl(0.0056, ZH - 0.01, 0.60, 24).tf(None, (xm, yy, 0)))
hc.append(cyl(0.0188, -0.25, 0.25, 96).tf(ZX, (0, 0, ZCAM)))
bool_op(head, hc)
# exhaust port studs / flanges on front face for the uncut ends (decor)
part(apply_cut(head), "cylinder_head", False)
log("head done")

# cam towers and caps (bearing caps double as rocker shaft holders), head bolts
for k, xm in enumerate(XM):
    tw = new_obj(f"cam_tower_{k+1}", box(xm - 0.010, xm + 0.010, -0.058, 0.058, ZH + 0.058, ZCAM, 0.004, 0.0012), [M['alu_head']])
    bool_op(tw, [cyl(0.0187, -1, 1, 96).tf(ZX, (0, 0, ZCAM))])
    tw = apply_cut(tw)
    if tw: part(tw, f"cam_tower_{k+1}")
    cp = new_obj(f"cam_cap_{k+1}", prismYZ(fillet_poly(np.array([(-0.058, ZCAM + 0.00005), (0.058, ZCAM + 0.00005), (0.058, 0.505), (0.054, 0.509), (-0.054, 0.509), (-0.058, 0.505)]), 0.004, 4), xm - 0.010, xm + 0.010, 0.0012), [M['alu_head']])
    bool_op(cp, [cyl(0.0187, -1, 1, 96).tf(ZX, (0, 0, ZCAM)), cyl(0.0091, -1, 1, 64).tf(ZX, (0, *RG[1.0]['P'])), cyl(0.0091, -1, 1, 64).tf(ZX, (0, *RG[-1.0]['P']))])
    cp = apply_cut(cp)
    if cp: part(cp, f"cam_cap_{k+1}")
for sg in (1.0, -1.0):
    nm = "rocker_shaft_" + ("in" if sg > 0 else "ex")
    rs = new_obj(nm, lathe([(0, -0.193), (0.0085, -0.193), (0.0090, -0.1925), (0.0090, 0.1925), (0.0085, 0.193), (0, 0.193)], 64).tf(ZX, (0, *RG[sg]['P'])), [M['steel']])
    part(rs, nm)

def bolt_md(d, L, head_h=None, flange=True, thread=None, across=None):
    s = across or 1.5 * d; rc = s / math.sqrt(3)
    hh = head_h or 0.7 * d
    md = prism(hexagon(rc), 0.0, hh, rad=0.08 * d, nr=2)
    if flange:
        md += lathe([(0, -0.0002), (0.62 * s + 0.0006, -0.0002), (0.62 * s + 0.0006, 0.12 * d), (0.5 * s, 0.18 * d), (0, 0.18 * d)], 48)
    thread = thread or min(L, 4 * d)
    prof = [(0, -L), (0.40 * d, -L), (0.5 * d, -L + 0.1 * d)]
    z = -L + 0.1 * d; pitch = 0.15 * d
    while z < -L + thread - pitch:
        prof += [(0.44 * d, z + pitch / 2), (0.5 * d, z + pitch)]; z += pitch
    prof += [(0.5 * d, 0.0), (0, 0.0)]
    md += lathe(prof, 24)
    return md
BOLT_CACHE = {}
def place_bolt(name, d, L, pos, direction, mat=None, **kw):
    key = (d, L, (mat or M['zinc']).name, tuple(sorted(kw.items())))
    if key not in BOLT_CACHE:
        me = to_mesh("bolt_%g_%g" % (d * 1000, L * 1000), bolt_md(d, L, **kw), [mat or M['zinc']]); shade(me)
        BOLT_CACHE[key] = me
    me = BOLT_CACHE[key]
    ob = bpy.data.objects.new(name, me); COL_STA.objects.link(ob)
    Rm = rot_z_to(direction)
    import mathutils
    m4 = mathutils.Matrix(np.block([[Rm, np.asarray(pos, float).reshape(3, 1)], [np.zeros((1, 3)), np.ones((1, 1))]]).tolist())
    ob.matrix_world = m4
    ob = apply_cut(ob)
    if ob: part(ob, name)
    return ob
nb = 0
for k, xm in enumerate(XM):
    for yy in (-0.047, 0.047):
        nb += 1; place_bolt(f"head_bolt_{nb:02d}", 0.010, 0.509 - (ZD - 0.075), (xm, yy, 0.509), (0, 0, 1), M['blackox'], thread=0.030, across=0.014)
    for yy in (-0.034, 0.034):
        place_bolt(f"main_cap_bolt_{k+1}_{'f' if yy < 0 else 'r'}", 0.009, 0.075, (xm, yy, ZC - 0.040), (0, 0, -1), M['zinc'])
log("bolts placed")

# main caps + bearing shells
for k, xm in enumerate(XM):
    mc = new_obj(f"main_cap_{k+1}", prismYZ(fillet_poly(np.array([(-0.046, ZC - 0.00005), (0.046, ZC - 0.00005), (0.046, ZC - 0.028), (0.030, ZC - 0.040), (-0.030, ZC - 0.040), (-0.046, ZC - 0.028)]), 0.004, 4), xm - 0.0125, xm + 0.0125, 0.0012), [M['alu']])
    bool_op(mc, [cyl(0.0285, -1, 1, 128).tf(ZX, (0, 0, ZC))] + [cyl(0.0046, ZC - 0.1, ZC + 0.01, 24).tf(None, (xm, yy, 0)) for yy in (-0.034, 0.034)])
    mc = apply_cut(mc)
    if mc: part(mc, f"main_cap_{k+1}")
    sh = new_obj(f"main_bearing_shell_{k+1}", tube(0.0272, 0.0285, xm - 0.0115, xm + 0.0115, 128, 0.0003).tf(ZX, (0, 0, ZC)), [M['bronze']])
    sh = apply_cut(sh)
    if sh: part(sh, f"main_bearing_shell_{k+1}")

# ---------------- oil pan
log("building pan")
pan_out = fillet_poly(np.array([(-0.084, 0.0), (0.084, 0.0), (0.098, 0.092), (0.098, 0.1075), (-0.098, 0.1075), (-0.098, 0.092)]), 0.010, 5)
pan = new_obj("oil_pan", prismYZ(pan_out, -0.190, 0.190, 0.005, 3), [M['black']])
fl = box(-0.1985, 0.1985, -0.106, 0.106, ZC - 0.043, ZC - 0.035, 0.008, 0.0015)
ribs = [fl]
for xx in np.linspace(-0.15, 0.15, 7):
    for sy in (-1, 1):
        ribs.append(prismYZ(np.array([(0.084, 0.004), (0.0905, 0.004), (0.1010, 0.090), (0.0960, 0.090)]) * np.array([sy, 1]), xx - 0.0025, xx + 0.0025, 0.0008))
bool_op(pan, ribs, 'UNION')
pan_in = fillet_poly(np.array([(-0.0815, 0.0035), (0.0815, 0.0035), (0.0950, 0.092), (0.0950, 0.200), (-0.0950, 0.200), (-0.0950, 0.092)]), 0.008, 5)
bool_op(pan, [prismYZ(pan_in, -0.1870, 0.1870, 0.006, 3)])
part(apply_cut(pan), "oil_pan", False)
for k, xx in enumerate(np.linspace(-0.180, 0.180, 7)):
    for sy in (-1, 1):
        place_bolt(f"pan_bolt_{k+1}_{'f' if sy < 0 else 'r'}", 0.006, 0.014, (xx, sy * 0.1005, ZC - 0.0432), (0, 0, -1), M['zinc'])
for sx in (-1, 1):
    for yy in (-0.06, 0.06):
        place_bolt(f"pan_bolt_end_{'f' if sx < 0 else 'r'}_{yy:+.2f}", 0.006, 0.014, (sx * 0.1945, yy, ZC - 0.0432), (0, 0, -1), M['zinc'])
place_bolt("oil_drain_plug", 0.014, 0.012, (0.1900, 0.0, 0.022), (1, 0, 0), M['zinc'], across=0.017)

# ---------------- valve cover (cut away)
log("building cover")
cov = new_obj("valve_cover", box(-0.200, 0.200, -0.081, 0.081, RAIL_TOP, 0.548, 0.012, 0.008), [M['wrinkle']])
fins = [box(xx - 0.020, xx + 0.020, yy - 0.0025, yy + 0.0025, 0.546, 0.552, 0.0025, 0.0012) for xx in (-0.15, -0.10, -0.05, 0.0, 0.05, 0.16) for yy in (0.024, 0.036, 0.048)]
bool_op(cov, fins, 'UNION')
bool_op(cov, [box(-0.192, 0.192, -0.0775, 0.0775, 0.40, 0.543, 0.008)])
covcut = [(-1.0, 0.0, -1.0, 1.0, -1.0, 1.0), (-1.0, 1.0, -1.0, 0.012, -1.0, 1.0)]
cov = apply_cut(cov, covcut)
part(cov, "valve_cover")
fc = new_obj("oil_filler_cap", join(lathe([(0, 0.548), (0.022, 0.548), (0.024, 0.550), (0.024, 0.560), (0.022, 0.562), (0, 0.562)], 64),
                                    box(-0.003, 0.003, -0.018, 0.018, 0.561, 0.568, 0.002, 0.001)).tf(None, (0.115, 0.042, 0)), [M['black']])
part(fc, "oil_filler_cap")
for k, xx in enumerate((0.03, 0.17)):
    place_bolt(f"cover_bolt_{k+1}", 0.006, 0.020, (xx, 0.063, 0.5481), (0, 0, 1), M['zinc'])

# ---------------- spark plugs + boots (intake side)
log("plugs, manifold, accessories")
b55 = np.array([0, math.sin(math.radians(55)), math.cos(math.radians(55))])
plug_prof = [(0, -0.0045), (0.0009, -0.0045), (0.0009, -0.0012), (0.0030, -0.0010), (0.0036, 0.0)]
z = 0.0005
while z < 0.0185:
    plug_prof += [(0.0063, z), (0.0069, z + 0.0006)]; z += 0.00125
plug_prof += [(0.0069, 0.0190), (0.0085, 0.0192), (0.0085, 0.0210), (0.0050, 0.0212)]
for zz in np.linspace(0.033, 0.066, 8):
    plug_prof += [(0.0052, zz), (0.0058, zz + 0.0015), (0.0052, zz + 0.003)]
plug_prof += [(0.0045, 0.070), (0.0030, 0.071), (0.0030, 0.080), (0, 0.080)]
ins = [(0, -0.0045), (0.0009, -0.0045), (0.0009, -0.0012), (0.0030, -0.0010), (0.0034, 0.0), (0.0040, 0.0300)] + plug_prof[plug_prof.index((0.0050, 0.0212)) + 1:]
shell = [(0.0036, -0.0002)] + [p for p in plug_prof[5:plug_prof.index((0.0050, 0.0212))]] + [(0.0060, 0.0212), (0.0042, 0.0212)]
plug = join(lathe(ins, 48).mat(1), lathe(shell, 48, closed=True).mat(0), prism(hexagon(0.0092), 0.0210, 0.0315, rad=0.0006, nr=2).mat(0), cyl(0.0012, -0.0058, -0.0045, 12).mat(0))
boot = lathe([(0, 0.058), (0.0098, 0.058), (0.0105, 0.061), (0.0105, 0.090), (0.0120, 0.093), (0.0120, 0.105), (0.0080, 0.112), (0.0045, 0.140), (0, 0.140)], 48)
for i in (1, 2, 3, 4):
    xc = XC[i - 1]
    pp = np.array([xc + 0.022, 0.012, ZH + HC - 0.012 * math.tan(TV)])
    ob = new_obj(f"spark_plug_{i}", plug.tf(rot_z_to(b55), pp), [M['zinc'], M['ceramic']])
    part(ob, f"spark_plug_{i}")
    ob = new_obj(f"plug_boot_{i}", boot.tf(rot_z_to(b55), pp), [M['rubber']])
    part(ob, f"plug_boot_{i}")

# ---------------- intake manifold
PLY, PLZ = 0.158, 0.492
im = []
for i in (1, 2, 3, 4):
    xv = XC[i - 1] - VXO
    C = bez([np.array([xv, 0.0745, ZH + 0.030]), np.array([xv, 0.130, ZH + 0.030]), np.array([xv, PLY + 0.005, ZH + 0.065]), np.array([xv, PLY, PLZ])], 48)
    im.append(sweep(C, np.linspace(0.0155, 0.0170, 48), 40))
    im.append(prismYZ(rrect(0.0780, 0.0880, ZH + 0.008, ZH + 0.052, 0.003), xv - 0.019, xv + 0.019, 0.0015))
im.insert(0, lathe([(0, -0.190), (0.030, -0.190), (0.036, -0.184), (0.036, 0.184), (0.030, 0.190), (0, 0.190)], 96).tf(ZX, (0, PLY, PLZ)))
im.append(lathe([(0, -0.262), (0.024, -0.262), (0.026, -0.258), (0.026, -0.205), (0.034, -0.203), (0.034, -0.193), (0.028, -0.189), (0, -0.189)], 96).tf(ZX, (0, PLY, PLZ)))
imo = solid("intake_manifold", im, [M['alu']])
bool_op(imo, [cyl(0.0205, -0.270, -0.215, 64).tf(ZX, (0, PLY, PLZ))])
part(imo, "intake_manifold")
tb = join(cyl(0.0010, -0.0205, 0.0205, 16).tf(None, (0, 0, 0)), box(-0.0006, 0.0006, -0.0204, 0.0204, -0.0204, 0.0204))
tbo = new_obj("throttle_plate", join(lathe([(0, -0.0006), (0.0203, -0.0006), (0.0203, 0.0006), (0, 0.0006)], 64).tf(rot_z_to((1, 0.0, 0.25))), cyl(0.0016, -0.026, 0.026, 16).tf(rot_z_to((0, 1, 0)))).tf(None, (-0.240, PLY, PLZ)), [M['zinc']])
part(tbo, "throttle_plate")
part(new_obj("throttle_lever", join(box(-0.0015, 0.0015, 0.0, 0.030, -0.006, 0.006, 0.004), cyl(0.004, -0.003, 0.003, 24).tf(rot_z_to((1, 0, 0)), (0, 0.028, 0))).tf(None, (-0.236, PLY + 0.026, PLZ)), [M['zinc']]), "throttle_lever")
for i in (1, 2, 3, 4):
    xv = XC[i - 1] - VXO
    for dz in (-0.016, 0.016):
        place_bolt(f"intake_nut_{i}_{'l' if dz < 0 else 'u'}", 0.008, 0.018, (xv + (0.012 if dz < 0 else -0.012), 0.0882, ZH + 0.030 + dz), (0, 1, 0), M['zinc'])

# ---------------- oil filter
of_dir = np.array([0, 0.70, -0.30]); of_dir /= np.linalg.norm(of_dir)
of0 = np.array([0.06, 0.110, ZC + 0.032])
ofp = [(0, 0.0), (0.033, 0.0), (0.038, 0.004), (0.038, 0.006)]
for zz in np.linspace(0.008, 0.070, 32):
    ofp += [(0.0385, zz), (0.0380, zz + 0.001)]
ofp += [(0.038, 0.080), (0.033, 0.086), (0.010, 0.088), (0, 0.088)]
part(new_obj("oil_filter", lathe(ofp, 96).tf(rot_z_to(of_dir), of0), [M['spring']]), "oil_filter")

# ---------------- timing chain guide + tensioner (static)
def span_frame(side):
    gg = GT if side < 0 else 2 * PI - GT
    p_c = C1 + R1C * nvec(np.array(gg)); p_m = C2 + R2C * nvec(np.array(gg))
    t = (p_m - p_c); Ls = np.linalg.norm(t); t /= Ls
    n = nvec(np.array(gg))
    return p_c, t, n, Ls
def shoe(side, f0, f1, d0, d1):
    p_c, t, n, Ls = span_frame(side)
    pts = []
    for (f, d) in [(f0, d0 + 0.002), (f0 + 0.03, d0), (f1 - 0.03, d0), (f1, d0 + 0.002), (f1, d1), (f0, d1)]:
        pts.append(p_c + t * Ls * f + n * d)
    return fillet_poly(np.array(pts), 0.0015, 3), p_c, t, n, Ls
gpts, p_c, t, n, Ls = shoe(-1, 0.22, 0.86, 0.0050, 0.0105)
gd = prismYZ(gpts, XCH - 0.0075, XCH + 0.0075, 0.0008)
bpts = [p_c + t * Ls * f + n * d for (f, d) in [(0.30, 0.0102), (0.80, 0.0102), (0.80, 0.0190), (0.30, 0.0190)]]
gd += prismYZ(fillet_poly(np.array(bpts), 0.003, 3), XCH + 0.0060, -0.2002, 0.0008)
part(new_obj("chain_guide", gd, [M['guide']]), "chain_guide")
for k, f in enumerate((0.38, 0.72)):
    pt = p_c + t * Ls * f + n * 0.0150
    place_bolt(f"guide_bolt_{k+1}", 0.008, 0.040, (XCH + 0.0060, pt[0], pt[1]), (-1, 0, 0), M['zinc'])
tpts, p_c, t, n, Ls = shoe(1, 0.12, 0.80, 0.0050, 0.0110)
td = prismYZ(tpts, XCH - 0.0075, XCH + 0.0075, 0.0008)
piv = p_c + t * Ls * 0.10 + n * 0.0165
td += prismYZ(circ(piv[0], piv[1], 0.0085, 32), XCH - 0.0075, XCH + 0.0075, 0.0008)
part(new_obj("tensioner_arm", td, [M['guide']]), "tensioner_arm")
place_bolt("tensioner_pivot_bolt", 0.008, 0.040, (XCH - 0.0076, piv[0], piv[1]), (-1, 0, 0), M['zinc'])
tp = p_c + t * Ls * 0.62 + n * 0.0112
tbody = cyl_axis(0.0095, np.array([XCH, *(tp + n * 0.004)]), np.array([XCH, *(tp + n * 0.040)]), 48, 0.0015)
part(new_obj("chain_tensioner", tbody, [M['dark']]), "chain_tensioner")
part(new_obj("tensioner_plunger", cyl_axis(0.0045, np.array([XCH, *(tp + n * 0.0001)]), np.array([XCH, *(tp + n * 0.006)]), 32, 0.0006), [M['steel']]), "tensioner_plunger")

# ---------------- accessory drive: crank pulley -> alternator + water pump, static ribbed belt
log("accessory drive")
VAL = [-0.2480 - k * 0.0037 for k in range(7)]          # groove valleys on all pulleys
def vpulley_prof(rp, rin):
    pr = [(rin, -0.2445), (rp - 0.0033, -0.2445), (rp - 0.0015, -0.2465), (rp - 0.0015, -0.2480)]
    for k in range(6):
        xa = -0.2480 - k * 0.0037
        pr += [(rp, xa - 0.00185), (rp - 0.0015, xa - 0.0037)]
    pr += [(rp - 0.0033, -0.2717), (rin, -0.2717)]
    return pr
WP_C = np.array([0.0, 0.305]); ALT_C = np.array([0.150, 0.270])
RP_WP, RP_ALT, RP_CR = 0.0505, 0.0305, 0.0705
def spinning(name, md, mats, centre, ratio, parent_joint=True):
    ob = part(new_obj(name, md, mats, True), name, True)
    ang = ratio * TH
    animate(ob, np.tile([0, centre[0], centre[1]], (NF, 1)), np.stack([ang, 0 * ang, 0 * ang], 1))
    return ob
r_wp = (RP_CR + 0.0018) / (RP_WP + 0.0018); r_alt = (RP_CR + 0.0018) / (RP_ALT + 0.0018)
wpp = spinning("water_pump_pulley", lathe(vpulley_prof(RP_WP, 0.0), 128, closed=True).tf(ZX), [M['dark']], WP_C, r_wp)
bool_op(wpp, [cyl_axis(0.0085, (-0.30, 0.027 * math.cos(k * PI / 2), 0.027 * math.sin(k * PI / 2)), (-0.20, 0.027 * math.cos(k * PI / 2), 0.027 * math.sin(k * PI / 2)), 40) for k in range(4)]
        + [tube(0.0, 0.0420, -0.2700, -0.2620, 96)])
for k in range(4):
    a_ = k * PI / 2 + PI / 4
    md = bolt_md(0.006, 0.004, across=0.010).tf(rot_z_to((-1, 0, 0)), (-0.26205, 0.016 * math.cos(a_), 0.016 * math.sin(a_)))
    ob = spinning(f"water_pump_pulley_bolt_{k+1}", md, [M['zinc']], WP_C, r_wp)
    joint(f"water_pump_pulley_bolt_{k+1}_fix", "fixed", "water_pump_pulley", ob.name, (1, 0, 0), (0, *WP_C))
joint("water_pump_bearing", "revolute", "block", "water_pump_pulley", (1, 0, 0), (0, *WP_C))
joint("belt_water_pump", "coupling", "crankshaft", "water_pump_pulley", (1, 0, 0), (0, *WP_C), ratio=round(r_wp, 6))
altp = spinning("alternator_pulley", lathe(vpulley_prof(RP_ALT, 0.0), 96, closed=True).tf(ZX), [M['zinc']], ALT_C, r_alt)
nut_alt = prism(hexagon(0.0110), 0.0, 0.0070, rad=0.0008, nr=2).tf(rot_z_to((-1, 0, 0)), (-0.27175, 0, 0))
ob = spinning("alternator_pulley_nut", nut_alt, [M['zinc']], ALT_C, r_alt)
joint("alternator_pulley_nut_fix", "fixed", "alternator_pulley", ob.name, (1, 0, 0), (0, *ALT_C))
fan = [lathe([(0, -0.2435), (0.020, -0.2435), (0.020, -0.2405), (0, -0.2405)], 64).tf(ZX)]
for k in range(11):
    a_ = 2 * PI * k / 11
    blade = prismYZ(np.array([(0.018, -0.002), (0.046, -0.0045), (0.047, 0.0045), (0.018, 0.002)]), -0.2440, -0.2380, 0.0004, 1)
    fan.append(blade.tf(rx(a_)))
fan_ob = solid("alternator_fan", fan, [M['dark']], True)
ang = r_alt * TH
animate(fan_ob, np.tile([0, *ALT_C], (NF, 1)), np.stack([ang, 0 * ang, 0 * ang], 1)); part(fan_ob, "alternator_fan", True)
joint("alternator_fan_fix", "fixed", "alternator_pulley", "alternator_fan", (1, 0, 0), (0, *ALT_C))
joint("alternator_bearing", "revolute", "block", "alternator_pulley", (1, 0, 0), (0, *ALT_C))
joint("belt_alternator", "coupling", "crankshaft", "alternator_pulley", (1, 0, 0), (0, *ALT_C), ratio=round(r_alt, 6))
# static: water pump body, alternator body + bracket
wpb = lathe([(0, -0.2002), (0.0450, -0.2002), (0.0450, -0.2075), (0.0320, -0.2085), (0.0300, -0.2120), (0.0300, -0.2330),
             (0.0160, -0.2350), (0.0120, -0.2360), (0.0120, -0.2440), (0, -0.2440)], 96).tf(ZX, (0, *WP_C))
wpb_ob = new_obj("water_pump", wpb, [M['alu']])
part(wpb_ob, "water_pump")
for k in range(4):
    a_ = k * PI / 2 + PI / 4
    place_bolt(f"water_pump_bolt_{k+1}", 0.007, 0.020, (-0.2077, 0.038 * math.cos(a_), WP_C[1] + 0.038 * math.sin(a_)), (-1, 0, 0), M['zinc'])
altp_prof = [(0, -0.2360), (0.0440, -0.2360), (0.0520, -0.2330), (0.0550, -0.2280)]
for xx in np.linspace(-0.2260, -0.1520, 24):
    altp_prof += [(0.0550, xx), (0.0520, xx + 0.0010), (0.0520, xx + 0.0020), (0.0550, xx + 0.0030)]
altp_prof += [(0.0550, -0.1440), (0.0500, -0.1400), (0, -0.1400)]
alt = lathe(altp_prof, 128).tf(ZX, (0, *ALT_C))
alt_ob = solid("alternator", [alt, lathe([(0, -0.2380), (0.0120, -0.2380), (0.0120, -0.2355), (0, -0.2355)], 48).tf(ZX, (0, *ALT_C)),
                              box(-0.200, -0.180, ALT_C[0] - 0.085, ALT_C[0] - 0.035, ALT_C[1] - 0.010, ALT_C[1] + 0.010, 0.004, 0.0012),
                              box(-0.160, -0.140, ALT_C[0] - 0.085, ALT_C[0] - 0.035, ALT_C[1] - 0.010, ALT_C[1] + 0.010, 0.004, 0.0012)], [M['alu']])
part(alt_ob, "alternator")
part(new_obj("alternator_terminal_cap", cyl_axis(0.010, (-0.150, ALT_C[0] + 0.050, ALT_C[1] + 0.018), (-0.150, ALT_C[0] + 0.064, ALT_C[1] + 0.024), 32, 0.002), [M['black']]), "alternator_terminal_cap")
place_bolt("alternator_bolt", 0.010, 0.060, (-0.2001, ALT_C[0] - 0.060, ALT_C[1]), (-1, 0, 0), M['zinc'])
# belt: hull of three pulleys, ribbed cross-section swept round the closed path (static)
circs = [(np.array([0.0, ZC]), RP_CR + 0.0003), (ALT_C, RP_ALT + 0.0003), (WP_C, RP_WP + 0.0003)]
hp = hull2d(np.vstack([circ(c_[0], c_[1], r_, 720) for c_, r_ in circs]))
if poly_area(hp) < 0: hp = hp[::-1]
# resample to <=1.5 mm spacing
seg = []
for k in range(len(hp)):
    p0, p1 = hp[k], hp[(k + 1) % len(hp)]
    n = max(1, int(np.linalg.norm(p1 - p0) / 0.0015))
    seg.append(p0 + (p1 - p0) * (np.arange(n) / n)[:, None])
hp = np.vstack(seg)
tg = np.roll(hp, -1, 0) - np.roll(hp, 1, 0); tg /= np.linalg.norm(tg, axis=1, keepdims=True)
nrm = np.stack([tg[:, 1], -tg[:, 0]], 1)        # outward for CCW
prof = [(-0.2695, 0.0003)]
for xv in sorted(VAL[1:-1]):
    prof += [(xv - 0.00155, 0.0003), (xv, -0.0012), (xv + 0.00155, 0.0003)]
prof += [(-0.2487, 0.0003), (-0.2487, 0.0030), (-0.2492, 0.0035), (-0.2690, 0.0035), (-0.2695, 0.0030)]
npf = len(prof); V = []; F = []
for k in range(len(hp)):
    for (xx, dn) in prof:
        q = hp[k] + nrm[k] * dn; V.append((xx, q[0], q[1]))
nk = len(hp)
for k in range(nk):
    k2 = (k + 1) % nk
    for j in range(npf):
        j2 = (j + 1) % npf
        F.append([k * npf + j, k * npf + j2, k2 * npf + j2, k2 * npf + j])
part(new_obj("accessory_belt", MD(V, F), [M['rubber']], ang=50), "accessory_belt")
log("static done")

# ================================================================== animation bake
log("baking keys")
for name, (locs, rots, scales) in ANIM.items():
    ob = bpy.data.objects[name]
    for fi in range(NF):
        f = int(FR[fi])
        ob.location = locs[fi]; ob.rotation_euler = rots[fi]
        ob.keyframe_insert("location", frame=f); ob.keyframe_insert("rotation_euler", frame=f)
        if scales is not None:
            ob.scale = scales[fi]; ob.keyframe_insert("scale", frame=f)
scene.frame_set(1)

# ================================================================== manifest + save
moving = set(n for n in ANIM)
tri = 0
for o in scene.objects:
    if o.type == 'MESH':
        o.data.calc_loop_triangles(); tri += len(o.data.loop_triangles)
params = dict(bore=BORE, stroke=STROKE, crank_radius=R, rod_length=LROD, cylinder_spacing=SP, deck_height=round(ZD - ZC, 6),
              valve_lift_max=LMAX, firing_order=[1, 3, 4, 2], crank_axis_z=ZC, cam_axis_z=round(ZCAM, 6), compression_height=CH,
              valve_angle_deg=20.0, intake_centerline_deg=IN_C, exhaust_centerline_deg=EX_C, valve_duration_deg=2 * HALF_DUR,
              chain_pitch=round(PCH, 7), chain_links=NLINK, crank_sprocket_teeth=21, cam_sprocket_teeth=42)
for p_ in PARTS:
    p_["moving"] = p_["object"] in moving
names = set(o.name for o in scene.objects)
missing = [p_["object"] for p_ in PARTS if p_["object"] not in names]
pn = set(p_["name"] for p_ in PARTS)
missing += [("joint-ref", j_["name"]) for j_ in JOINTS if j_["parent"] not in pn or j_["child"] not in pn]
man = dict(units="m", fps=24, frames=[1, NF], crank_deg_per_frame=DEG_PER_F, params=params, parts=PARTS, joints=JOINTS,
           stats=dict(parts=len(PARTS), moving=len([p for p in PARTS if p["moving"]]), joints=len(JOINTS), triangles=tri))
with open(os.path.join(HERE, "assembly.json"), "w") as fh:
    json.dump(man, fh, indent=1)
for c in list(COL_TMP.children): bpy.data.collections.remove(c)
bpy.data.collections.remove(COL_TMP)
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(HERE, "engine.blend"), compress=True)
log(f"SAVED parts={len(PARTS)} moving={man['stats']['moving']} joints={len(JOINTS)} tris={tri} missing={missing}")
