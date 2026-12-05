"""Classic 3-cup stovetop moka pot, built with bpy only.
Units: metres (dimensions below written in mm, converted by MM). Z up, stands on z=0,
handle toward +X, spout toward -X."""
import math, os, sys
import bpy, bmesh
from mathutils import Vector, Matrix

MM = 0.001
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pot.blend")
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene

# ---------------------------------------------------------------- profile helpers (2D: a, z in mm)
def fillet(pts, cyclic=False, segs=6):
    """pts: list of (a, z, r). Rounds each vertex with radius r (0 = sharp)."""
    out = []
    n = len(pts)
    for i in range(n):
        a, z, r = pts[i]
        P = Vector((a, z))
        if r <= 0 or (not cyclic and (i == 0 or i == n - 1)):
            out.append(P); continue
        A = Vector(pts[i - 1][:2]); B = Vector(pts[(i + 1) % n][:2])
        u = (A - P).normalized(); v = (B - P).normalized()
        th = math.acos(max(-1, min(1, u.dot(v))))
        if th < 1e-3 or th > math.pi - 1e-3:
            out.append(P); continue
        d = r / math.tan(th / 2)
        d = min(d, 0.45 * (A - P).length, 0.45 * (B - P).length)
        re = d * math.tan(th / 2)
        C = P + (u + v).normalized() * (re / math.sin(th / 2))
        T1 = P + u * d; T2 = P + v * d
        a1 = math.atan2(T1.y - C.y, T1.x - C.x); a2 = math.atan2(T2.y - C.y, T2.x - C.x)
        da = (a2 - a1 + math.pi) % (2 * math.pi) - math.pi
        for k in range(segs + 1):
            t = a1 + da * k / segs
            out.append(C + Vector((math.cos(t), math.sin(t))) * re)
    return out

def resample(pts, step=2.0, cyclic=False):
    out = []
    n = len(pts)
    m = n if cyclic else n - 1
    for i in range(m):
        A = pts[i]; B = pts[(i + 1) % n]
        L = (B - A).length
        k = max(1, int(math.ceil(L / step)))
        for j in range(k):
            out.append(A.lerp(B, j / k))
    if not cyclic:
        out.append(pts[-1])
    return out

N_ARC, N_FLAT = 7, 7
C225 = math.cos(math.radians(22.5))
def ring_oct(a, rc):
    rc = min(rc, a * 0.6)
    pts = []
    for k in range(8):
        phi = math.radians(22.5 + 45 * k)
        cd = (a - rc) / C225
        cx, cy = cd * math.cos(phi), cd * math.sin(phi)
        for j in range(N_ARC):
            psi = math.radians(45 * k + 45 * j / (N_ARC - 1))
            pts.append((cx + rc * math.cos(psi), cy + rc * math.sin(psi)))
        # flat interior points up to the next corner's arc start
        end = pts[-1]
        phn = math.radians(22.5 + 45 * (k + 1)); cdn = cd
        nx, ny = cdn * math.cos(phn) + rc * math.cos(math.radians(45 * (k + 1))), \
                 cdn * math.sin(phn) + rc * math.sin(math.radians(45 * (k + 1)))
        for j in range(1, N_FLAT + 1):
            t = j / (N_FLAT + 1)
            pts.append((end[0] + (nx - end[0]) * t, end[1] + (ny - end[1]) * t))
    return pts

def ring_circle(a, rc=None, n=64):
    return [(a * math.cos(2 * math.pi * i / n), a * math.sin(2 * math.pi * i / n)) for i in range(n)]

def loft(name, prof, ring, rc_of, cyclic=False, deform=None, mat=None):
    """prof: list of Vector(a, z) in mm. a == 0 at an open end makes a pole."""
    bm = bmesh.new()
    rings = []
    for p in prof:
        a, z = p.x, p.y
        if a < 1e-4:
            v = bm.verts.new((0, 0, z * MM)); rings.append([v]); continue
        r = []
        for (x, y) in ring(a, rc_of(a, z)):
            X, Y, Z = x, y, z
            if deform: X, Y, Z = deform(X, Y, Z)
            r.append(bm.verts.new((X * MM, Y * MM, Z * MM)))
        rings.append(r)
    m = len(rings) if cyclic else len(rings) - 1
    for i in range(m):
        A = rings[i]; B = rings[(i + 1) % len(rings)]
        if len(A) == 1 and len(B) == 1: continue
        if len(A) == 1:
            for j in range(len(B)):
                bm.faces.new((A[0], B[(j + 1) % len(B)], B[j]))
        elif len(B) == 1:
            for j in range(len(A)):
                bm.faces.new((A[j], A[(j + 1) % len(A)], B[0]))
        else:
            for j in range(len(A)):
                bm.faces.new((A[j], A[(j + 1) % len(A)], B[(j + 1) % len(B)], B[j]))
    bm.normal_update()
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free()
    for f in me.polygons: f.use_smooth = True
    ob = bpy.data.objects.new(name, me); scene.collection.objects.link(ob)
    if mat: me.materials.append(mat)
    return ob

# ---------------------------------------------------------------- materials
def mat_noise(nt, scale, detail=6.0):
    tc = nt.nodes.new("ShaderNodeTexCoord")
    nz = nt.nodes.new("ShaderNodeTexNoise")
    nz.inputs["Scale"].default_value = scale; nz.inputs["Detail"].default_value = detail
    nt.links.new(tc.outputs["Object"], nz.inputs["Vector"])
    return nz

def make_mat(name, color, metallic, rough, rough_var, bump_scale, bump_str, coat=0.0, wave=0.0):
    m = bpy.data.materials.new(name)
    nt = m.node_tree
    b = nt.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*color, 1)
    b.inputs["Metallic"].default_value = metallic
    # roughness variation (large blotches) + fine bump (cast / moulded grain)
    big = mat_noise(nt, 35.0, 4.0)
    mr = nt.nodes.new("ShaderNodeMapRange")
    mr.inputs["To Min"].default_value = rough - rough_var
    mr.inputs["To Max"].default_value = rough + rough_var
    nt.links.new(big.outputs["Fac"], mr.inputs["Value"])
    nt.links.new(mr.outputs["Result"], b.inputs["Roughness"])
    fine = mat_noise(nt, bump_scale, 8.0)
    bp = nt.nodes.new("ShaderNodeBump")
    bp.inputs["Strength"].default_value = bump_str
    bp.inputs["Distance"].default_value = 0.00005
    nt.links.new(fine.outputs["Fac"], bp.inputs["Height"])
    if wave:  # medium-scale waviness of a cast / moulded surface, breaks up reflections
        med = mat_noise(nt, 260.0, 3.0)
        bw = nt.nodes.new("ShaderNodeBump")
        bw.inputs["Strength"].default_value = wave
        bw.inputs["Distance"].default_value = 0.00004
        nt.links.new(med.outputs["Fac"], bw.inputs["Height"])
        nt.links.new(bw.outputs["Normal"], bp.inputs["Normal"])
    nt.links.new(bp.outputs["Normal"], b.inputs["Normal"])
    if coat:
        b.inputs["Coat Weight"].default_value = coat
        b.inputs["Coat Roughness"].default_value = 0.25
    return m

ALU = make_mat("cast_aluminium", (0.74, 0.74, 0.73), 1.0, 0.28, 0.10, 2500.0, 0.35, wave=0.6)
BAKE = make_mat("black_phenolic", (0.016, 0.016, 0.017), 0.0, 0.42, 0.06, 1800.0, 0.12, coat=0.15, wave=0.3)
BRASS = make_mat("brass", (0.86, 0.64, 0.34), 1.0, 0.24, 0.05, 3000.0, 0.08)
STEEL = make_mat("steel_pin", (0.62, 0.62, 0.64), 1.0, 0.22, 0.03, 3000.0, 0.05)

def oct_rc(rc):
    return lambda a, z: rc

# ---------------------------------------------------------------- boiler (bottom half)
B_SH = 55.5          # boiler shoulder height, where the upper collar sits
boiler_prof = [
    (0, 0, 0), (44.0, 0, 2.0), (46.0, 1.2, 1.0), (46.0, 5.0, 2.5), (36.2, 54.8, 1.2),
    (35.0, 55.5, 0.4), (35.0, 64.0, 0.6), (0, 64.0, 0)]
prof = resample(fillet(boiler_prof, segs=6), 2.0)
boiler = loft("boiler", prof, ring_oct, oct_rc(3.2), mat=ALU)

# ---------------------------------------------------------------- upper chamber with spout
Z_TOP = 140.0
def spout(x, y, z, amp=17.0, rise=3.0):
    ang = math.degrees(math.atan2(y, x))
    d = 180 - abs(ang)                   # angular distance from -X
    wa = max(0.0, 1 - d / 34.0) ** 1.5
    t = max(0.0, min(1.0, (z - 88.0) / (Z_TOP - 88.0)))
    wz = t * t * (3 - 2 * t)
    wz = wz ** 1.8
    w = wa * wz
    return x - amp * w, y, z + rise * w * t

up_prof = [
    # outer
    (37.3, B_SH + 0.1, 0.7), (37.3, 66.0, 1.2), (36.0, 68.6, 1.5), (44.6, Z_TOP, 0.8),
    # lip, inner wall
    (42.4, Z_TOP, 0.8), (34.0, 71.0, 1.5), (33.9, 69.0, 0.8),
    # inner of collar (threads hidden), back down to the bottom edge
    (35.6, 67.5, 0.5), (35.6, B_SH + 0.1, 0.4)]
prof = resample(fillet(up_prof, cyclic=True, segs=6), 2.0, cyclic=True)
upper = loft("upper_chamber", prof, ring_oct,
             lambda a, z: 3.0 if a > 35.8 or z < 68 else 2.0,
             cyclic=True, deform=spout, mat=ALU)

# interior: filter-plate floor + central delivery column (seen through the spout)
floor = loft("chamber_floor", [Vector((0, 70.2)), Vector((34.2, 70.2)), Vector((34.2, 72.0)),
                               Vector((0, 72.0))], ring_oct, oct_rc(2.0), mat=ALU)
col_prof = resample(fillet([(4.0, 71.0, 0), (5.6, 72.0, 1.0), (5.6, 116.0, 0.8), (6.4, 118.0, 0.6),
                            (4.6, 118.0, 0.5), (4.0, 110.0, 0), (4.0, 71.0, 0)], segs=4), 2.0)
column = loft("column", col_prof, ring_circle, lambda a, z: a, cyclic=True, mat=ALU)

# ---------------------------------------------------------------- lid
lid_prof = [
    (0, 153.4, 0), (10.0, 153.4, 1.5), (42.5, 143.6, 2.2), (45.7, 142.3, 1.0),
    (45.7, 139.0, 0.6), (44.95, 139.0, 0.4), (44.95, 140.05, 0.3), (42.0, 140.05, 0.8),
    (10.0, 151.4, 1.0), (0, 151.4, 0)]
prof = resample(fillet(lid_prof, segs=6), 2.0)
lid = loft("lid", prof, ring_oct, lambda a, z: min(3.2, max(1.0, a * 0.08)),
           deform=lambda x, y, z: spout(x, y, z, amp=1.5, rise=0.0) if z > 0 else (x, y, z), mat=ALU)

# knob: black phenolic, short stem + softened cap
knob_prof = resample(fillet([(0, 153.0, 0), (4.2, 153.0, 0), (4.2, 155.6, 1.2), (7.6, 157.4, 2.0),
                             (7.2, 163.0, 2.6), (0, 164.6, 0)], segs=6), 0.8)
knob = loft("knob", knob_prof, ring_circle, lambda a, z: a, mat=BAKE)

# ---------------------------------------------------------------- bevelled block helper
def block(name, x0, x1, y0, y1, z0, z1, bevel, mat, segs=4):
    me = bpy.data.meshes.new(name)
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    for v in bm.verts:
        v.co = Vector(((x0 + x1) / 2 + v.co.x * (x1 - x0), (y0 + y1) / 2 + v.co.y * (y1 - y0),
                       (z0 + z1) / 2 + v.co.z * (z1 - z0))) * MM
    bm.to_mesh(me); bm.free()
    ob = bpy.data.objects.new(name, me); scene.collection.objects.link(ob)
    md = ob.modifiers.new("bevel", "BEVEL"); md.width = bevel * MM; md.segments = segs
    md.limit_method = "NONE"; md.harden_normals = True
    for f in me.polygons: f.use_smooth = True
    me.materials.append(mat)
    return ob

def cylinder(name, r, length, loc, axis, mat, verts=32, bevel=0.4, segs=3):
    me = bpy.data.meshes.new(name)
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=verts, radius1=r * MM, radius2=r * MM,
                          depth=length * MM)
    bm.to_mesh(me); bm.free()
    ob = bpy.data.objects.new(name, me); scene.collection.objects.link(ob)
    ob.location = Vector(loc) * MM
    ob.rotation_euler = Vector(axis).to_track_quat("Z", "Y").to_euler()
    md = ob.modifiers.new("bevel", "BEVEL"); md.width = bevel * MM; md.segments = segs
    md.limit_method = "ANGLE"; md.harden_normals = True
    for f in me.polygons: f.use_smooth = True
    me.materials.append(mat)
    return ob

# handle brackets cast with the upper chamber (+X facet)
top_lug = block("lug_top", 41.0, 62.0, -6.0, 6.0, 126.5, 137.0, 1.6, ALU)
bot_lug = block("lug_bottom", 35.0, 68.0, -6.0, 6.0, 75.0, 85.0, 1.8, ALU)

# hinge: lid tab + knuckle + pin
lid_tab = block("lid_tab", 43.5, 57.0, -6.5, 6.5, 139.6, 142.4, 1.0, ALU)
knuckle = cylinder("hinge_knuckle", 3.0, 13.0, (56.0, 0, 139.8), (0, 1, 0), ALU, bevel=0.6)
pin = cylinder("hinge_pin", 1.25, 14.6, (56.0, 0, 139.8), (0, 1, 0), STEEL, bevel=0.3, segs=2)

# ---------------------------------------------------------------- handle: swept rounded section
def catmull(pts, n=12):
    P = [pts[0]] + pts + [pts[-1]]
    out = []
    for i in range(1, len(P) - 2):
        p0, p1, p2, p3 = P[i - 1], P[i], P[i + 1], P[i + 2]
        for k in range(n):
            t = k / n
            out.append(0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t
                              + (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3))
    out.append(pts[-1])
    return out

def superellipse(hw, hh, e=3.2, n=40):
    pts = []
    for i in range(n):
        t = 2 * math.pi * i / n
        c, s = math.cos(t), math.sin(t)
        pts.append((hw * math.copysign(abs(c) ** (2 / e), c), hh * math.copysign(abs(s) ** (2 / e), s)))
    return pts

def sweep(name, path, hw, hh, mat, cap=6):
    path = [Vector(p) for p in path]
    bm = bmesh.new()
    L = [0.0]
    for i in range(1, len(path)): L.append(L[-1] + (path[i] - path[i - 1]).length)
    rings = []
    def frame(i):
        t = (path[min(i + 1, len(path) - 1)] - path[max(i - 1, 0)]).normalized()
        yv = Vector((0, 1, 0)); nv = yv.cross(t).normalized()
        return t, nv, yv
    sec = superellipse(hw, hh)
    # end caps: shrink section over the last few mm with a quarter-circle profile
    def add_ring(p, t, nv, yv, s, off):
        r = []
        for (u, w) in sec:
            q = p + t * off + yv * (u * s) + nv * (w * s)
            r.append(bm.verts.new(q * MM))
        rings.append(r)
    t0, n0, y0 = frame(0)
    capr = min(hw, hh) * 0.9
    for k in range(cap, 0, -1):
        ang = math.pi / 2 * k / cap
        add_ring(path[0], t0, n0, y0, max(math.cos(ang), 0.05), -capr * math.sin(ang))
    for i, p in enumerate(path):
        t, nv, yv = frame(i)
        tt = L[i] / L[-1]
        s = 1.0 - 0.10 * math.sin(math.pi * tt) ** 2 + 0.06 * tt  # slight waist, fuller grip end
        add_ring(p, t, nv, yv, s, 0)
    t1, n1, y1 = frame(len(path) - 1)
    for k in range(1, cap + 1):
        ang = math.pi / 2 * k / cap
        add_ring(path[-1], t1, n1, y1, 1.06 * max(math.cos(ang), 0.05), capr * math.sin(ang))
    for i in range(len(rings) - 1):
        A, B = rings[i], rings[i + 1]
        for j in range(len(A)):
            bm.faces.new((A[j], A[(j + 1) % len(A)], B[(j + 1) % len(B)], B[j]))
    for R in (rings[0], rings[-1]):
        bm.faces.new(R if R is rings[-1] else list(reversed(R)))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free()
    for f in me.polygons: f.use_smooth = True
    ob = bpy.data.objects.new(name, me); scene.collection.objects.link(ob)
    me.materials.append(mat)
    return ob

hpath = catmull([Vector(p) for p in [(53.0, 0, 131.5), (62.0, 0, 134.0), (70.0, 0, 128.0),
                                      (74.5, 0, 112.0), (75.5, 0, 92.0), (73.5, 0, 74.0),
                                      (70.0, 0, 62.0)]], n=10)
handle = sweep("handle", hpath, 7.2, 7.8, BAKE)

# ---------------------------------------------------------------- brass safety valve on the front facet
tilt = math.atan2(46.0 - 36.2, 54.8 - 5.0)           # boiler facet leans inward going up
zc = 27.0
a_at = 46.0 - (zc - 5.0) * (46.0 - 36.2) / (54.8 - 5.0)
nrm = Vector((0, -math.cos(tilt), math.sin(tilt)))
base = Vector((0, -a_at, zc))
def at(d): return base + nrm * d
hexnut = cylinder("valve_hex", 6.2, 4.2, at(1.6), nrm, BRASS, verts=6, bevel=0.5, segs=2)
hexnut.rotation_euler = (nrm.to_track_quat("Z", "Y") @
                         Matrix.Rotation(math.radians(30), 4, "Z").to_quaternion()).to_euler()
seat = cylinder("valve_seat", 4.6, 2.4, at(4.6), nrm, BRASS, bevel=0.5)
cap_prof = resample(fillet([(0, 0, 0), (4.3, 0, 0), (4.3, 1.4, 1.6), (2.0, 3.6, 1.0),
                            (1.6, 3.7, 0), (1.6, 5.0, 0.5), (0, 5.0, 0)], segs=6), 0.5)
vcap = loft("valve_cap", cap_prof, ring_circle, lambda a, z: a, mat=BRASS)
vcap.location = at(5.6) * MM
vcap.rotation_euler = nrm.to_track_quat("Z", "Y").to_euler()

# ---------------------------------------------------------------- report & save
dg = bpy.context.evaluated_depsgraph_get()
lo = Vector((1e9,) * 3); hi = Vector((-1e9,) * 3)
for o in scene.objects:
    e = o.evaluated_get(dg); m = e.to_mesh()
    for v in m.vertices:
        w = e.matrix_world @ v.co
        lo = Vector(map(min, lo, w)); hi = Vector(map(max, hi, w))
    e.to_mesh_clear()
print("BBOX mm", [round(v * 1000, 1) for v in lo], [round(v * 1000, 1) for v in hi])
bpy.ops.wm.save_as_mainfile(filepath=OUT)
print("saved", OUT)
