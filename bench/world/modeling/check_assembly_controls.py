"""Controls for check_assembly.py: a box-and-cylinder inline four with exact baked keys (must pass)
and seeded broken variants (each must be caught by the named check).

usage: python -I check_assembly_controls.py --out DIR --variant ok|rod|cam|valve_twice|order|crash|detach|ngon|ngon_crash|stretch

ngon: a static deck whose faces are concave n-gons (boolean output, as real cutaway blocks are) with the
pistons running in its bores at 0.5 mm clearance - must pass; ngon_crash: bores 2 mm too small - must be
caught; stretch: springs that shorten along a tilted axis - a size-change warning, not a rotation failure.
"""
import argparse, json, math, os, sys
import bpy, bmesh
from mathutils import Matrix, Vector

p = argparse.ArgumentParser(); p.add_argument("--out", required=True); p.add_argument("--variant", default="ok")
a = p.parse_args(sys.argv[1:]); V = a.variant
bpy.ops.wm.read_factory_settings(use_empty=True); sc = bpy.context.scene
sc.frame_start, sc.frame_end = 1, 97; sc.render.fps = 24
R, L, BORE, SP, LIFT = 0.043, 0.140, 0.080, 0.092, 0.009
CRANK_Z = 0.12
parts, joints = [], []

def add(name, mesh_fn, moving=True):
    me = bpy.data.meshes.new(name); bm = bmesh.new(); mesh_fn(bm); bm.to_mesh(me); bm.free()
    ob = bpy.data.objects.new(name, me); sc.collection.objects.link(ob)
    ob.rotation_mode = "XYZ"
    parts.append({"name": name, "object": name, "moving": moving}); return ob
def box(sx, sy, sz, off=(0, 0, 0)):
    def f(bm):
        bmesh.ops.create_cube(bm, size=1.0, matrix=Matrix.Translation(off) @ Matrix.Diagonal((sx, sy, sz, 1)))
    return f
def cyl(r, h, axis="Z", off=(0, 0, 0)):
    def f(bm):
        rot = Matrix.Rotation(math.pi / 2, 4, "Y") if axis == "X" else Matrix.Identity(4)
        bmesh.ops.create_cone(bm, cap_ends=True, segments=32, radius1=r, radius2=r, depth=h, matrix=Matrix.Translation(off) @ rot)
    return f
def key(ob, f):
    ob.keyframe_insert("location", frame=f); ob.keyframe_insert("rotation_euler", frame=f)

xs = [SP * (k - 2.5) for k in range(1, 5)]
phase = {1: 0.0, 2: math.pi, 3: math.pi, 4: 0.0}
crank = add("crankshaft", cyl(0.02, 4.4 * SP, "X")); crank.location = (0, 0, CRANK_Z)
cam = add("camshaft", cyl(0.012, 4.4 * SP, "X")); cam.location = (0, 0, CRANK_Z + R + L + 0.14)
joints += [{"name": "crank_main", "type": "revolute", "parent": "", "child": "crankshaft", "axis": [1, 0, 0], "origin": [0, 0, CRANK_Z]},
           {"name": "cam_main", "type": "revolute", "parent": "", "child": "camshaft", "axis": [1, 0, 0], "origin": list(cam.location)},
           {"name": "timing", "type": "coupling", "parent": "crankshaft", "child": "camshaft", "axis": [1, 0, 0], "ratio": 0.5}]
pist, rods, valves = {}, {}, {}
Lk = L + (0.002 if V == "rod" else 0.0)          # rod: pistons keyed with a rod 2 mm longer than declared
for k in range(1, 5):
    pist[k] = add(f"piston_{k}", cyl(BORE / 2 - 0.0005, 0.05, "Z", (0, 0, 0.01)))
    rods[k] = add(f"rod_{k}", box(0.018, 0.012, 1.0))      # unit-length box along local Z, centred; scaled below
    rods[k].scale = (1, 1, L)
    joints += [{"name": f"cyl_{k}", "type": "prismatic", "parent": "", "child": f"piston_{k}", "axis": [0, 0, 1]},
               {"name": f"wrist_{k}", "type": "revolute", "parent": f"piston_{k}", "child": f"rod_{k}", "axis": [1, 0, 0],
                "origin": [xs[k - 1], 0, CRANK_Z + R * math.cos(phase[k]) + math.sqrt(L * L - (R * math.sin(phase[k])) ** 2)]},
               {"name": f"big_end_{k}", "type": "revolute", "parent": "crankshaft", "child": f"rod_{k}", "axis": [1, 0, 0],
                "origin": [xs[k - 1], -R * math.sin(phase[k]), CRANK_Z + R * math.cos(phase[k])]}]
    for s, dy in (("in", -0.02), ("ex", 0.02)):
        v = add(f"valve_{s}_{k}", cyl(0.014, 0.004, "Z"))
        valves[(s, k)] = (v, Vector((xs[k - 1], dy, CRANK_Z + R + L + 0.06 + (-0.03 if V == "crash" and s == "in" else 0.0))))
        joints.append({"name": f"guide_{s}_{k}", "type": "prismatic", "parent": "", "child": f"valve_{s}_{k}", "axis": [0, 0, -1]})

springs = []
if V in ("ngon", "ngon_crash"):
    rb = BORE / 2 - (0.002 if V == "ngon_crash" else 0.0)
    deck = add("deck", box(4.6 * SP, 0.12, 0.14, (0, 0, 0.27)), moving=False)
    cme = bpy.data.meshes.new("cut"); cbm = bmesh.new()
    for x in xs:
        bmesh.ops.create_cone(cbm, cap_ends=True, segments=32, radius1=rb, radius2=rb, depth=0.3, matrix=Matrix.Translation((x, 0, 0.27)))
    cbm.to_mesh(cme); cbm.free(); cut = bpy.data.objects.new("cut", cme); sc.collection.objects.link(cut)
    m = deck.modifiers.new("b", "BOOLEAN"); m.operation = "DIFFERENCE"; m.solver = "EXACT"; m.object = cut
    me = bpy.data.meshes.new_from_object(deck.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    deck.modifiers.clear(); deck.data = me; bpy.data.objects.remove(cut)
    print("CONTROL deck polygons", len(me.polygons), "largest polygon", max(len(q.vertices) for q in me.polygons), "vertices")
if V == "stretch":
    tilt = math.radians(20.0); axis = Vector((0, -math.sin(tilt), math.cos(tilt)))
    for k in range(1, 5):
        sp = add(f"spring_{k}", cyl(0.012, 0.04, "Z")); sp.rotation_euler = (tilt, 0, 0)
        springs.append((sp, Vector((xs[k - 1], 0.06, CRANK_Z + R + L + 0.20)), axis))
        joints.append({"name": f"spring_{k}_compress", "type": "prismatic", "parent": "", "child": f"spring_{k}", "axis": list(axis)})

# firing order 1-3-4-2: power TDC of cylinder k at crank angle fire[k]
fire = {1: 0.0, 3: 180.0, 4: 360.0, 2: 540.0}
if V == "order":
    fire = {1: 0.0, 2: 180.0, 4: 360.0, 3: 540.0}
def lift(s, k, deg):
    c = fire[k] + (250.0 if s == "ex" else 470.0)            # centre of the event, crank degrees after firing TDC
    x = ((deg - c + 360.0) % 720.0) - 360.0
    v = LIFT * math.cos(math.pi * x / 240.0) ** 2 if abs(x) < 120.0 else 0.0
    if V == "valve_twice" and s == "in" and k == 2:
        x2 = ((deg - c - 360.0 + 360.0) % 720.0) - 360.0
        v = max(v, LIFT * math.cos(math.pi * x2 / 240.0) ** 2 if abs(x2) < 120.0 else 0.0)
    return v
for f in range(1, 98):
    deg = 7.5 * (f - 1); th = math.radians(deg)
    crank.rotation_euler = (th, 0, 0); key(crank, f)
    cam.rotation_euler = (th * (0.51 if V == "cam" else 0.5), 0, 0); key(cam, f)
    for sp, base, axis in springs:                       # shortens by up to 24 % about its fixed lower end
        c = 0.12 * (1 - math.cos(2 * th))
        sp.scale = (1, 1, 1 - c); sp.location = base - axis * (0.02 * c); key(sp, f); sp.keyframe_insert("scale", frame=f)
    for k in range(1, 5):
        t = th + phase[k]
        # crank pin (rotation about +X by th carries (0,0,R) to (0,-R sin, R cos))
        py, pz = -R * math.sin(t), CRANK_Z + R * math.cos(t)
        wz = CRANK_Z + R * math.cos(t) + math.sqrt(Lk * Lk - (R * math.sin(t)) ** 2)
        pist[k].location = (xs[k - 1], 0, wz); key(pist[k], f)
        # rod: from the crank pin to the wrist pin
        d = Vector((0, 0 - py, wz - pz)); ang = math.atan2(-d.y, d.z)
        mid = Vector((xs[k - 1], py, pz)) + d * 0.5
        if V == "detach":
            mid = mid + Vector((0, 0.0005, 0))
        rods[k].scale = (1, 1, d.length); rods[k].location = mid; rods[k].rotation_euler = (ang, 0, 0); key(rods[k], f)
        rods[k].keyframe_insert("scale", frame=f)
        for s in ("in", "ex"):
            v, base = valves[(s, k)]
            v.location = base - Vector((0, 0, lift(s, k, deg))); key(v, f)
for ob in sc.objects:
    if ob.animation_data and ob.animation_data.action:
        act = ob.animation_data.action
        fcs = act.fcurves if hasattr(act, "fcurves") and len(getattr(act, "fcurves", [])) else [fc for l in act.layers for st in l.strips for cb in st.channelbags for fc in cb.fcurves]
        for fc in fcs:
            for kp in fc.keyframe_points:
                kp.interpolation = "LINEAR"
os.makedirs(a.out, exist_ok=True)
man = {"units": "m", "fps": 24, "frames": [1, 97], "crank_deg_per_frame": 7.5,
       "params": {"bore": BORE, "stroke": 2 * R, "crank_radius": R, "rod_length": L, "cylinder_spacing": SP,
                  "valve_lift_max": LIFT, "firing_order": [1, 3, 4, 2]}, "parts": parts, "joints": joints}
json.dump(man, open(os.path.join(a.out, f"{V}.json"), "w"), indent=1)
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(a.out, f"{V}.blend"))
print("CONTROL", V, "written")
