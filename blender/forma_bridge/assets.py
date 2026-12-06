# SPDX-License-Identifier: GPL-3.0-or-later
"""Asset scenes: build a room of library assets, light it with an HDRI and render it with
Cycles; and independent measurements of single assets (dimensions, rigid-body settle) used
to check the engine's own facts.

Fixed commands (JSON in, JSON out; no code is ever evaluated):

``assets.build {statics:[{name,lo,hi,material}], items:[{name,path,up,offset,pose}],
materials?:{floor,wall}, out_blend?}``
    Empties the scene, adds the room boxes (PBR material sets from folders with
    ``color``/``normal_gl``/``roughness`` maps, box-projected), imports each distinct asset
    once into a hidden collection (glTF through Blender's importer, which converts +Y up
    to +Z up exactly as the engine does; OBJ with Z up kept) and instances it per item at
    ``pose · translate(offset)``. Returns each item's world bounding box.
``assets.render {out, hdri?, strength?, samples?, width?, height?, camera?, cutaway?}``
    Cycles (CPU here), the HDRI as world light, Filmic/AgX view transform, OIDN when
    available. ``camera`` is ``{loc, target, lens}`` or omitted (a corner view of the
    room). With ``cutaway`` the walls between the camera and the room centre are hidden
    from the camera only (they still cast shadows and bounce light).
``assets.measure {path, up, offset}``
    Imports one asset into an empty scene and returns the bounding box of its evaluated
    mesh objects in the asset frame (offset applied): Blender's own dimensions.
``assets.settle {path, up, offset, quat, mass, frames?, substeps?}``
    Blender rigid-body test: the asset (joined, convex-hull collision shape, the given
    mass) starts in rest orientation ``quat`` 2 mm above a passive ground plane and is
    simulated for ``frames`` at 24 fps; returns the final rotation and the tilt of the
    asset's down axis.
"""

import math
import os

import bpy
from mathutils import Matrix, Quaternion, Vector

from .core import CTX, BridgeError, check_args


def _read(path, what):
    if CTX.jail is not None:
        return CTX.jail.read_path(path, what)
    return os.path.realpath(path)


def _write(path, what):
    if CTX.jail is not None:
        return CTX.jail.write_path(path, what)
    real = os.path.realpath(path)
    os.makedirs(os.path.dirname(real) or ".", exist_ok=True)
    return real


def _empty_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    return bpy.context.scene


def _import(path, up):
    """Imports one file; returns the new objects."""
    before = set(bpy.data.objects)
    ext = os.path.splitext(path)[1].lower()
    if ext in (".gltf", ".glb"):
        bpy.ops.import_scene.gltf(filepath=path, merge_vertices=False)
    elif ext == ".obj":
        if up == "z":
            bpy.ops.wm.obj_import(filepath=path, up_axis="Z", forward_axis="Y")
        else:
            bpy.ops.wm.obj_import(filepath=path)
    else:
        raise BridgeError("BAD_ARGS", f"unsupported asset file {ext}")
    _relink_images(os.path.dirname(os.path.dirname(path)) if ext == ".obj" else
                   os.path.dirname(path))
    return [o for o in bpy.data.objects if o not in before]


def _relink_images(root):
    """Points images whose file is missing at a file of the same name under ``root`` (scan
    packages keep textures in a sibling folder the OBJ's material file does not name)."""
    missing = [im for im in bpy.data.images
               if im.source == "FILE" and im.filepath
               and not os.path.exists(bpy.path.abspath(im.filepath))]
    if not missing:
        return
    found = {}
    for d, _, files in os.walk(root):
        for f in files:
            found.setdefault(f, os.path.join(d, f))
    for im in missing:
        name = os.path.basename(bpy.path.abspath(im.filepath))
        if name in found:
            im.filepath = found[name]
            im.reload()


def _mesh_bbox(objs, offset):
    dg = bpy.context.evaluated_depsgraph_get()
    lo = Vector((math.inf,) * 3)
    hi = Vector((-math.inf,) * 3)
    n = 0
    for o in objs:
        if o.type != "MESH":
            continue
        ev = o.evaluated_get(dg)
        me = ev.to_mesh()
        mw = o.matrix_world
        for v in me.vertices:
            w = mw @ v.co
            lo = Vector((min(lo.x, w.x), min(lo.y, w.y), min(lo.z, w.z)))
            hi = Vector((max(hi.x, w.x), max(hi.y, w.y), max(hi.z, w.z)))
            n += 1
        ev.to_mesh_clear()
    off = Vector(offset)
    return [list(lo + off), list(hi + off)], n


def _pbr_material(name, folder):
    mat = bpy.data.materials.new(name)
    try:
        mat.use_nodes = True
    except (AttributeError, TypeError):
        pass
    nt = mat.node_tree
    bsdf = next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED")
    if not folder:
        return mat
    folder = _read(folder, "material folder")
    files = os.listdir(folder)

    def find(*keys):
        for f in sorted(files):
            fl = f.lower()
            if any(k in fl for k in keys) and fl.endswith((".jpg", ".png")):
                return os.path.join(folder, f)
        return None

    coord = nt.nodes.new("ShaderNodeTexCoord")
    mapping = nt.nodes.new("ShaderNodeMapping")
    mapping.inputs["Scale"].default_value = (1.0, 1.0, 1.0)
    nt.links.new(coord.outputs["Object"], mapping.inputs["Vector"])

    def tex(path, colour):
        t = nt.nodes.new("ShaderNodeTexImage")
        t.image = bpy.data.images.load(path, check_existing=True)
        t.projection = "BOX"
        t.projection_blend = 0.2
        if not colour:
            t.image.colorspace_settings.name = "Non-Color"
        nt.links.new(mapping.outputs["Vector"], t.inputs["Vector"])
        return t

    c = find("color", "diff", "albedo")
    if c:
        nt.links.new(tex(c, True).outputs["Color"], bsdf.inputs["Base Color"])
    r = find("rough")
    if r:
        nt.links.new(tex(r, False).outputs["Color"], bsdf.inputs["Roughness"])
    nrm = find("normal_gl", "nor_gl", "normalgl")
    if nrm:
        nm = nt.nodes.new("ShaderNodeNormalMap")
        nt.links.new(tex(nrm, False).outputs["Color"], nm.inputs["Color"])
        nt.links.new(nm.outputs["Normal"], bsdf.inputs["Normal"])
    return mat


def _box(name, lo, hi, mat):
    lo, hi = Vector(lo), Vector(hi)
    me = bpy.data.meshes.new(name)
    vs = [(x, y, z) for z in (lo.z, hi.z) for y in (lo.y, hi.y) for x in (lo.x, hi.x)]
    faces = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (1, 3, 7, 5), (3, 2, 6, 7), (2, 0, 4, 6)]
    me.from_pydata(vs, [], faces)
    me.update()
    ob = bpy.data.objects.new(name, me)
    ob.data.materials.append(mat)
    bpy.context.scene.collection.objects.link(ob)
    return ob


def _pose_matrix(pose, offset):
    x, y, z, qx, qy, qz, qw = pose
    m = Matrix.Translation((x, y, z)) @ Quaternion((qw, qx, qy, qz)).to_matrix().to_4x4()
    return m @ Matrix.Translation(Vector(offset))


def cmd_build(args):
    check_args(args, {"statics": "list", "items": "list"},
               {"materials": "dict", "out_blend": "str"})
    scene = _empty_scene()
    mats = args.get("materials") or {}
    mat_cache = {}
    for st in args["statics"]:
        kind = st.get("material", "wall")
        if kind not in mat_cache:
            mat_cache[kind] = _pbr_material("FORMA_" + kind, mats.get(kind))
        ob = _box(st["name"], st["lo"], st["hi"], mat_cache[kind])
        ob["forma_static"] = True
    lib = bpy.data.collections.new("FORMA_assets")
    scene.collection.children.link(lib)
    lay = bpy.context.view_layer.layer_collection.children[lib.name]
    lay.exclude = True
    colls = {}
    out = []
    for it in args["items"]:
        path = _read(it["path"], "asset path")
        key = path
        if key not in colls:
            c = bpy.data.collections.new("asset_" + os.path.basename(os.path.dirname(path))[:40])
            lib.children.link(c)
            objs = _import(path, it.get("up", "y"))
            for o in objs:
                for uc in list(o.users_collection):
                    uc.objects.unlink(o)
                c.objects.link(o)
            colls[key] = (c, objs)
        c, objs = colls[key]
        inst = bpy.data.objects.new(it["name"], None)
        inst.instance_type = "COLLECTION"
        inst.instance_collection = c
        inst.matrix_world = _pose_matrix(it["pose"], it.get("offset", [0, 0, 0]))
        inst["forma_asset"] = it.get("asset", "")
        scene.collection.objects.link(inst)
        bb, _ = _mesh_bbox(objs, [0, 0, 0])
        m = inst.matrix_world
        corners = [m @ Vector((a, b, cc)) for a in (bb[0][0], bb[1][0])
                   for b in (bb[0][1], bb[1][1]) for cc in (bb[0][2], bb[1][2])]
        out.append({"name": it["name"],
                    "lo": [min(p[i] for p in corners) for i in range(3)],
                    "hi": [max(p[i] for p in corners) for i in range(3)]})
    if args.get("out_blend"):
        real = _write(args["out_blend"], "out_blend")
        bpy.ops.wm.save_as_mainfile(filepath=real, copy=False)
        if CTX.jail is not None:
            CTX.artifact(real, "blend")
    return {"items": out, "statics": len(args["statics"])}


def _world_hdri(path, strength):
    w = bpy.data.worlds.new("FORMA_hdri")
    try:
        w.use_nodes = True
    except (AttributeError, TypeError):
        pass
    nt = w.node_tree
    bg = next(n for n in nt.nodes if n.type == "BACKGROUND")
    env = nt.nodes.new("ShaderNodeTexEnvironment")
    env.image = bpy.data.images.load(path, check_existing=True)
    nt.links.new(env.outputs["Color"], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = strength
    bpy.context.scene.world = w


def _scene_bounds():
    lo = Vector((math.inf,) * 3)
    hi = Vector((-math.inf,) * 3)
    for o in bpy.context.scene.objects:
        if o.get("forma_static") and o.type == "MESH":
            for c in o.bound_box:
                w = o.matrix_world @ Vector(c)
                lo = Vector((min(lo.x, w.x), min(lo.y, w.y), min(lo.z, w.z)))
                hi = Vector((max(hi.x, w.x), max(hi.y, w.y), max(hi.z, w.z)))
    if not math.isfinite(lo.x):
        lo, hi = Vector((-1, -1, 0)), Vector((1, 1, 1))
    return lo, hi


def cmd_render(args):
    check_args(args, {"out": "str"},
               {"hdri": "str", "strength": "num", "samples": "int", "width": "int",
                "height": "int", "camera": "dict", "cutaway": "bool", "exposure": "num"})
    scene = bpy.context.scene
    if args.get("hdri"):
        _world_hdri(_read(args["hdri"], "hdri"), float(args.get("strength", 1.0)))
    lo, hi = _scene_bounds()
    cam_args = args.get("camera") or {}
    centre = (lo + hi) * 0.5
    if "loc" in cam_args:
        loc = Vector(cam_args["loc"])
        target = Vector(cam_args.get("target", list(centre)))
    else:
        # Corner view from the south-west, eye height a little above a standing adult.
        loc = Vector((lo.x + 0.25, lo.y + 0.25, min(hi.z - 0.1, 2.3)))
        target = Vector((centre.x + 0.3, centre.y + 0.3, 0.6))
    cam_data = bpy.data.cameras.new("FORMA_cam")
    cam_data.lens = float(cam_args.get("lens", 16.0))
    cam = bpy.data.objects.new("FORMA_cam", cam_data)
    scene.collection.objects.link(cam)
    cam.location = loc
    d = target - loc
    cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
    scene.camera = cam
    if args.get("cutaway", True):
        for o in scene.objects:
            if o.get("forma_static") and o.name.startswith("wall"):
                c = o.matrix_world @ (sum((Vector(b) for b in o.bound_box), Vector()) / 8.0)
                # Hide walls whose centre is on the camera's side of the room centre.
                if (c - centre).xy.dot((loc - centre).xy) > 0.0 and \
                        (c - centre).xy.length > 0.3 * (hi - lo).xy.length * 0.5:
                    o.visible_camera = False
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = int(args.get("samples", 64))
    try:
        scene.cycles.use_denoising = True
        scene.cycles.denoiser = "OPENIMAGEDENOISE"
    except (AttributeError, TypeError):
        pass
    try:
        scene.view_settings.view_transform = "AgX"
    except TypeError:
        scene.view_settings.view_transform = "Filmic"
    scene.view_settings.exposure = float(args.get("exposure", 0.0))
    scene.render.resolution_x = int(args.get("width", 960))
    scene.render.resolution_y = int(args.get("height", 640))
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    real = _write(args["out"], "out")
    scene.render.filepath = real
    bpy.ops.render.render(write_still=True)
    if CTX.jail is not None:
        CTX.artifact(real, "image")
    return {"out": real, "samples": scene.cycles.samples, "device": "CPU",
            "camera": {"loc": list(loc), "target": list(target), "lens": cam_data.lens}}


def cmd_measure(args):
    check_args(args, {"path": "str"}, {"up": ("y", "z"), "offset": "list"})
    _empty_scene()
    objs = _import(_read(args["path"], "path"), args.get("up", "y"))
    bb, n = _mesh_bbox(objs, args.get("offset", [0, 0, 0]))
    dims = [bb[1][i] - bb[0][i] for i in range(3)]
    return {"lo": bb[0], "hi": bb[1], "dims": dims, "vertices": n,
            "objects": sum(1 for o in objs if o.type == "MESH")}


def cmd_settle(args):
    check_args(args, {"path": "str", "quat": "list", "mass": "num"},
               {"up": ("y", "z"), "offset": "list", "frames": "int", "substeps": "int"})
    scene = _empty_scene()
    objs = [o for o in _import(_read(args["path"], "path"), args.get("up", "y"))
            if o.type == "MESH"]
    if not objs:
        raise BridgeError("EMPTY", "asset has no mesh objects")
    # Bake transforms into one mesh in the asset frame.
    dg = bpy.context.evaluated_depsgraph_get()
    import bmesh
    bm = bmesh.new()
    off = Matrix.Translation(Vector(args.get("offset", [0, 0, 0])))
    for o in objs:
        ev = o.evaluated_get(dg)
        me = ev.to_mesh()
        me.transform(off @ o.matrix_world)
        bm.from_mesh(me)
        ev.to_mesh_clear()
    me = bpy.data.meshes.new("asset")
    bm.to_mesh(me)
    bm.free()
    for o in objs:
        bpy.data.objects.remove(o, do_unlink=True)
    ob = bpy.data.objects.new("asset", me)
    scene.collection.objects.link(ob)
    qx, qy, qz, qw = args["quat"]
    rot = Quaternion((qw, qx, qy, qz))
    me.transform(rot.to_matrix().to_4x4())
    low = min(v.co.z for v in me.vertices)
    # Origin at the centre of mass of the hull is set by Blender's rigid body (centre of
    # mass = origin); put the origin at the bounds centre and record the rotation separately.
    ob.location = (0.0, 0.0, -low + 0.002)
    # Blender's rigid body treats the origin as the centre of mass: put it at Blender's own
    # centre of mass of the surface (independent of the engine's voxel solid).
    bpy.context.view_layer.objects.active = ob
    ob.select_set(True)
    bpy.ops.object.origin_set(type="ORIGIN_CENTER_OF_MASS", center="MEDIAN")
    ob.select_set(False)
    ground = bpy.data.meshes.new("ground")
    ground.from_pydata([(-20, -20, 0), (20, -20, 0), (20, 20, 0), (-20, 20, 0)], [],
                       [(0, 1, 2, 3)])
    g = bpy.data.objects.new("ground", ground)
    scene.collection.objects.link(g)
    bpy.ops.rigidbody.world_add()
    rw = scene.rigidbody_world
    rw.substeps_per_frame = int(args.get("substeps", 10))
    rw.solver_iterations = 20
    bpy.context.view_layer.objects.active = g
    g.select_set(True)
    bpy.ops.rigidbody.object_add(type="PASSIVE")
    g.select_set(False)
    bpy.context.view_layer.objects.active = ob
    ob.select_set(True)
    bpy.ops.rigidbody.object_add(type="ACTIVE")
    ob.rigid_body.collision_shape = "CONVEX_HULL"
    ob.rigid_body.mass = float(args["mass"])
    ob.rigid_body.friction = 0.5
    ob.rigid_body.collision_margin = 0.0
    frames = int(args.get("frames", 72))
    scene.frame_start = 1
    scene.frame_end = frames
    rw.point_cache.frame_end = frames
    for f in range(1, frames + 1):
        scene.frame_set(f)
    mw = ob.matrix_world
    q = mw.to_quaternion()
    down0 = Vector((0, 0, -1))
    # The asset's down axis in rest orientation is world -Z at the start; after settling it
    # is q applied to it.
    d = q @ down0
    tilt = math.degrees(d.angle(down0)) if d.length > 0 else 0.0
    return {"quat": [q.x, q.y, q.z, q.w], "tilt_deg": tilt,
            "location": list(mw.translation), "frames": frames}


COMMANDS = {
    "assets.build": cmd_build,
    "assets.render": cmd_render,
    "assets.measure": cmd_measure,
    "assets.settle": cmd_settle,
}
