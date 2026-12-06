"""Side-by-side strobe sheets: our solver (top row) and Blender cloth (bottom row).

    $FORMA_BLENDER_PY bench/world/soft2/render_compare.py --scene drape_sphere \
        --rows ours=/tmp/out/ours_drape_sphere blender=/tmp/out/blender5_drape_sphere \
        --frames 0 15 45 119 --out docs/world/evidence/soft2/drape_sphere.png

Each cell is a Cycles CPU render (32 samples, 480x360) of one OBJ frame with the scene's
obstacles drawn from the same dimensions the solvers use. Labels name the solver and time.
Run from a scratch directory outside the repository.
"""
import argparse
import math
import os
import tempfile

import bpy
from PIL import Image, ImageDraw


def read_obj(path):
    """Vertices, cloth faces, rope segments, and faces of an object named "body" (drawn grey)."""
    verts, faces, lines, body = [], [], [], []
    in_body = False
    with open(path) as f:
        for l in f:
            p = l.split()
            if not p:
                continue
            if p[0] == "o":
                in_body = len(p) > 1 and p[1] == "body"
            elif p[0] == "v":
                verts.append(tuple(float(x) for x in p[1:4]))
            elif p[0] == "f":
                face = tuple(int(x.split("/")[0]) - 1 for x in p[1:])
                (body if in_body else faces).append(face)
            elif p[0] == "l":
                lines.append(tuple(int(x) - 1 for x in p[1:3]))
    return verts, faces, lines, body


def mat(name, rgb, rough=0.8):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*rgb, 1.0)
    b.inputs["Roughness"].default_value = rough
    return m


def add_mesh(name, verts, faces, material):
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts, [], faces)
    me.update()
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    ob.data.materials.append(material)
    for p in me.polygons:
        p.use_smooth = True
    sol = ob.modifiers.new("solid", "SOLIDIFY")
    sol.thickness = 0.002
    return ob


def add_ropes(verts, lines, material, radius=0.005):
    """One beveled poly spline per chain of consecutive segments."""
    chains, cur = [], []
    for a, b in lines:
        if cur and cur[-1] == a:
            cur.append(b)
        else:
            if cur:
                chains.append(cur)
            cur = [a, b]
    if cur:
        chains.append(cur)
    cu = bpy.data.curves.new("ropes", "CURVE")
    cu.dimensions = "3D"
    cu.bevel_depth = radius
    cu.bevel_resolution = 3
    for ch in chains:
        sp = cu.splines.new("POLY")
        sp.points.add(len(ch) - 1)
        for k, vi in enumerate(ch):
            x, y, z = verts[vi]
            sp.points[k].co = (x, y, z, 1.0)
    ob = bpy.data.objects.new("ropes", cu)
    bpy.context.scene.collection.objects.link(ob)
    ob.data.materials.append(material)
    return ob


def scene_props(scene, grey):
    if scene in ("drape_sphere",):
        bpy.ops.mesh.primitive_uv_sphere_add(radius=0.299, location=(0, 0, 0.3), segments=64, ring_count=32)
        bpy.ops.object.shade_smooth()
        bpy.context.active_object.data.materials.append(grey)
    if scene in ("drape_box",):
        bpy.ops.mesh.primitive_cube_add(size=0.498, location=(0, 0, 0.25))
        bpy.context.active_object.data.materials.append(grey)
    if scene == "stack":
        bpy.ops.mesh.primitive_cube_add(size=0.398, location=(0, 0, 0.2))
        bpy.context.active_object.data.materials.append(grey)
    if scene == "tablecloth":
        bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, 0, 0.73))
        t = bpy.context.active_object
        t.scale = (1.2, 0.8, 0.04)
        t.data.materials.append(grey)
        for sx in (-0.55, 0.55):
            for sy in (-0.35, 0.35):
                bpy.ops.mesh.primitive_cylinder_add(radius=0.03, depth=0.71, location=(sx, sy, 0.355))
                bpy.context.active_object.data.materials.append(grey)
    if scene == "flag":
        bpy.ops.mesh.primitive_cylinder_add(radius=0.02, depth=3.2, location=(-0.025, 0, 1.6))
        bpy.context.active_object.data.materials.append(grey)
    if scene == "hanging_sign":
        bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, 0, 2.02))
        b = bpy.context.active_object
        b.scale = (0.8, 0.06, 0.04)
        b.data.materials.append(grey)
    if scene != "flag":
        bpy.ops.mesh.primitive_plane_add(size=8, location=(0, 0, -0.001))
        bpy.context.active_object.data.materials.append(mat("floor", (0.55, 0.55, 0.52), 0.9))


CAMS = {
    "drape_sphere": ((1.9, -1.9, 1.5), (0, 0, 0.35)),
    "drape_box": ((1.9, -1.9, 1.5), (0, 0, 0.3)),
    "tablecloth": ((2.6, -2.4, 2.0), (0, 0, 0.6)),
    "flag": ((1.2, -4.2, 2.6), (0.75, 0, 2.5)),
    "stack": ((1.5, -1.5, 1.3), (0, 0, 0.35)),
    "hanging_sign": ((1.4, -2.0, 1.9), (0, 0, 1.6)),
    "box_on_held_cloth": ((1.6, -1.8, 1.8), (0, 0, 0.85)),
    "walking_figure": ((2.2, -1.6, 1.3), (0, 0, 0.85)),
}


def render_cell(scene, obj_path, bodies, out_png, scale=1):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    s = bpy.context.scene
    s.render.engine = "CYCLES"
    s.cycles.device = "CPU"
    s.cycles.samples = 32
    s.render.resolution_x = 480 * scale
    s.render.resolution_y = 360 * scale
    s.render.film_transparent = False
    world = bpy.data.worlds.new("w")
    s.world = world
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs[0].default_value = (0.8, 0.85, 0.9, 1)
    world.node_tree.nodes["Background"].inputs[1].default_value = 0.6
    grey = mat("grey", (0.35, 0.37, 0.4), 0.5)
    cloth = mat("cloth", (0.75, 0.25, 0.2), 0.85)
    rope = mat("rope", (0.85, 0.8, 0.6), 0.8)
    scene_props(scene, grey)
    verts, faces, lines, body = read_obj(obj_path)
    if faces:
        add_mesh("cloth", verts, faces, cloth)
    if body:
        add_mesh("body", verts, body, grey)
    if lines:
        add_ropes(verts, lines, rope)
    for (name, p, q, h) in bodies:
        bpy.ops.mesh.primitive_cube_add(size=1.0, location=p)
        b = bpy.context.active_object
        b.rotation_mode = "QUATERNION"
        b.rotation_quaternion = q
        b.scale = h
        b.data.materials.append(grey)
    bpy.ops.object.light_add(type="SUN", location=(0, 0, 5), rotation=(0.6, 0.2, 0.8))
    bpy.context.active_object.data.energy = 3.0
    cam_loc, target = CAMS.get(scene, ((2, -2, 1.5), (0, 0, 0.4)))
    bpy.ops.object.camera_add(location=cam_loc)
    cam = bpy.context.active_object
    d = [target[i] - cam_loc[i] for i in range(3)]
    yaw = math.atan2(d[1], d[0]) - math.pi / 2
    pitch = math.atan2(math.hypot(d[0], d[1]), -d[2])
    cam.rotation_euler = (pitch, 0, yaw)
    s.camera = cam
    s.render.filepath = out_png
    bpy.ops.render.render(write_still=True)


BODY_HALF = {"sign": (0.6, 0.02, 0.4), "box": (0.15, 0.15, 0.15), "mass": (0.1, 0.1, 0.1), "bar": (0.04, 1.2, 0.04)}


def bodies_of(obj_path):
    out = []
    with open(obj_path) as f:
        for l in f:
            if l.startswith("# body"):
                p = l.split()
                name = p[2]
                v = [float(x) for x in p[3:10]]
                out.append((name, tuple(v[0:3]), tuple(v[3:7]), BODY_HALF.get(name, (0.1, 0.1, 0.1))))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--rows", nargs="+", required=True, help="label=dir")
    ap.add_argument("--frames", nargs="+", type=int, required=True)
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--scale", type=int, default=1, help="2 = contact sheet at 2x (960x720 cells)")
    a = ap.parse_args()
    tmp = tempfile.mkdtemp()
    cells = []
    for row in a.rows:
        label, d = row.split("=", 1)
        line = []
        for f in a.frames:
            obj = os.path.join(d, f"f{f:04d}.obj")
            png = os.path.join(tmp, f"{label}_{f}.png")
            render_cell(a.scene, obj, bodies_of(obj), png, a.scale)
            im = Image.open(png).convert("RGB")
            dr = ImageDraw.Draw(im)
            dr.rectangle([0, 0, 480 * a.scale - 1, 22 * a.scale], fill=(255, 255, 255))
            dr.text((6 * a.scale, 5 * a.scale), f"{label}  t = {f / a.fps:.2f} s", fill=(0, 0, 0))
            line.append(im)
        cells.append(line)
    W, H = 480 * a.scale, 360 * a.scale
    sheet = Image.new("RGB", (W * len(a.frames), H * len(cells)), (255, 255, 255))
    for r, line in enumerate(cells):
        for c, im in enumerate(line):
            sheet.paste(im, (c * W, r * H))
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    sheet.save(a.out, optimize=True)
    print("wrote", a.out)


main()
