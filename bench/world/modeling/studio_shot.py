"""Fixed product-shot studio for the modelling trial. Same backdrop, lights, camera rule and
render settings for every entrant; only the model and its materials differ.

usage: python -I studio_shot.py --in model.glb|scene.blend --out DIR [--name hero] [--spp 192]
                                [--views hero,front,right,back,top] [--res 1280x720]
                                [--frames 1,25,49]   (animated scenes: one image per view and frame)
Conventions for the model: metres, Z up, resting on z = lowest point, front facing -Y.
"""
import argparse, math, os, sys, time
import bpy
from mathutils import Vector

p = argparse.ArgumentParser()
p.add_argument("--in", dest="src", required=True)
p.add_argument("--out", required=True)
p.add_argument("--name", default="shot")
p.add_argument("--spp", type=int, default=192)
p.add_argument("--views", default="hero")
p.add_argument("--res", default="1280x720")
p.add_argument("--frames", default="", help="comma-separated frame numbers; default: the first frame")
a = p.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:])
os.makedirs(a.out, exist_ok=True)
t0 = time.time()

if a.src.lower().endswith(".blend"):
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(a.src))
    for o in list(bpy.data.objects):
        if o.type in {"CAMERA", "LIGHT"}:
            bpy.data.objects.remove(o, do_unlink=True)
else:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=os.path.abspath(a.src))
scene = bpy.context.scene
meshes = [o for o in scene.objects if o.type == "MESH" and not o.hide_render]
if not meshes:
    sys.exit("no mesh objects to shoot")
dg = bpy.context.evaluated_depsgraph_get()
lo = Vector((1e9,) * 3); hi = Vector((-1e9,) * 3); tris = 0
for o in meshes:
    e = o.evaluated_get(dg); m = e.to_mesh()
    m.calc_loop_triangles(); tris += len(m.loop_triangles)
    for v in m.vertices:
        w = e.matrix_world @ v.co
        lo = Vector(map(min, lo, w)); hi = Vector(map(max, hi, w))
    e.to_mesh_clear()
c = (lo + hi) / 2; size = hi - lo; R = max(size.length / 2, 1e-4)
print(f"STUDIO model bbox {size.x*1000:.1f} x {size.y*1000:.1f} x {size.z*1000:.1f} mm, "
      f"{len(meshes)} object(s), {tris} triangles, {len(bpy.data.materials)} material(s)")

# Backdrop: floor sweeping up into a wall behind the model (cyclorama).
def backdrop():
    prof = [(-10 * R, 0.0)]
    y0, r = 3.0 * R, 3.0 * R
    for i in range(0, 17):
        t = math.pi / 2 * i / 16
        prof.append((y0 + r * math.sin(t), r - r * math.cos(t)))
    prof.append((y0 + r, 14 * R))
    vs, fs = [], []
    for (y, z) in prof:
        vs += [(-16 * R, y, z), (16 * R, y, z)]
    for i in range(len(prof) - 1):
        fs.append((2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2))
    me = bpy.data.meshes.new("studio_backdrop"); me.from_pydata(vs, [], fs)
    for f in me.polygons: f.use_smooth = True
    ob = bpy.data.objects.new("studio_backdrop", me); scene.collection.objects.link(ob)
    ob.location = (c.x, c.y, lo.z)
    mat = bpy.data.materials.new("studio_backdrop"); mat.use_nodes = True
    b = mat.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (0.62, 0.61, 0.60, 1); b.inputs["Roughness"].default_value = 0.55
    me.materials.append(mat)
    return ob
BACKDROP = backdrop()

def area(name, pos, size_m, watts_per_m2, color=(1, 1, 1)):
    L = bpy.data.lights.new(name, "AREA"); L.shape = "RECTANGLE"
    L.size = size_m[0]; L.size_y = size_m[1]
    d = (Vector(pos) - c).length
    L.energy = watts_per_m2 * d * d; L.color = color
    o = bpy.data.objects.new(name, L); scene.collection.objects.link(o)
    o.location = pos
    o.rotation_euler = (c - Vector(pos)).to_track_quat("-Z", "Y").to_euler()
area("key",  c + Vector((-4.5 * R, -4.0 * R, 5.0 * R)), (5 * R, 5 * R), 9.0, (1.0, 0.97, 0.93))
area("fill", c + Vector((5.5 * R, -3.0 * R, 1.5 * R)), (6 * R, 6 * R), 2.0, (0.93, 0.96, 1.0))
area("rim",  c + Vector((2.5 * R, 4.5 * R, 4.5 * R)), (3 * R, 3 * R), 6.0)
area("top",  c + Vector((0.0, 0.0, 7.0 * R)), (8 * R, 8 * R), 1.0)
w = bpy.data.worlds.new("studio"); w.use_nodes = True
bg = w.node_tree.nodes["Background"]; bg.inputs[0].default_value = (0.75, 0.78, 0.82, 1); bg.inputs[1].default_value = 0.25
scene.world = w

W, H = (int(x) for x in a.res.lower().split("x"))
scene.render.engine = "CYCLES"; scene.cycles.device = "CPU"
scene.cycles.samples = a.spp; scene.cycles.use_adaptive_sampling = True; scene.cycles.adaptive_threshold = 0.02
scene.cycles.use_denoising = True
scene.render.resolution_x = W; scene.render.resolution_y = H; scene.render.resolution_percentage = 100
scene.render.image_settings.file_format = "PNG"; scene.render.film_transparent = False
scene.view_settings.view_transform = "AgX"; scene.view_settings.look = "None"
scene.frame_set(scene.frame_start)

cam_d = bpy.data.cameras.new("studio_cam"); cam_d.lens = 85; cam_d.sensor_width = 36
cam = bpy.data.objects.new("studio_cam", cam_d); scene.collection.objects.link(cam); scene.camera = cam
VIEWS = {"hero": (-35, 16), "front": (0, 4), "right": (90, 4), "back": (180, 4), "left": (-90, 4),
         "top": (-35, 62), "low": (-25, -4)}
def shoot(view, tag):
    az, el = VIEWS[view]; az, el = math.radians(az), math.radians(el)
    # The wall stays opposite the camera: side and back views turn the backdrop (the lights stay
    # put), views within 45 degrees of the front leave it where it is.
    BACKDROP.rotation_euler = (0.0, 0.0, az if abs(az) > math.pi / 4 else 0.0)
    fov = 2 * math.atan(min(36, 36 * H / W) / 2 / cam_d.lens)
    d = R / math.sin(fov / 2) * 1.12
    dirv = Vector((math.sin(az) * math.cos(el), -math.cos(az) * math.cos(el), math.sin(el)))
    cam.location = c + dirv * d
    cam.rotation_euler = (-dirv).to_track_quat("-Z", "Y").to_euler()
    cam_d.dof.use_dof = view == "hero"; cam_d.dof.focus_distance = d - 0.35 * R; cam_d.dof.aperture_fstop = 11
    cam_d.clip_start = d * 0.01; cam_d.clip_end = d * 100
    out = os.path.join(a.out, f"{a.name}_{tag}.png")
    scene.render.filepath = out
    t = time.time(); bpy.ops.render.render(write_still=True)
    print(f"STUDIO wrote {out} ({W}x{H}, {a.spp} spp max, {time.time()-t:.1f} s)")
frames = [int(f) for f in a.frames.split(",") if f.strip()]
for v in a.views.split(","):
    if not frames:
        shoot(v.strip(), v.strip())
    for f in frames:
        scene.frame_set(f); shoot(v.strip(), f"{v.strip()}_f{f:04d}")
print(f"STUDIO done in {time.time()-t0:.1f} s")
