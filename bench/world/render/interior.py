"""Turn a World-Bench scenario into an interior lit by area lights (render benchmark scene).

  python render/interior.py --blend scenes/S7_reach_cup__mixamo__s0/scene.blend --out DIR/scene.blend

Encloses the floor and the scene camera in a closed room (four walls, a floor slab under the
scenario's floor and a ceiling at 3.6 m),
removes the sun, sets the world to black (no environment light) and adds two rectangular
area lights on the ceiling (2 x 1 m at 450 W, 1 x 1 m at 180 W). Materials are plain
Principled BSDFs, so the engine renders every material exactly.
"""
import argparse
import os

import bpy
import bmesh


def principled(name, base, rough):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    b.inputs["Base Color"].default_value = (*base, 1.0)
    b.inputs["Roughness"].default_value = rough
    return m


def slab(name, lo, hi, mat):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    for v in bm.verts:
        for i in range(3):
            v.co[i] = lo[i] + (v.co[i] + 0.5) * (hi[i] - lo[i])
    me = bpy.data.meshes.new(name + "_mesh")
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    ob.data.materials.append(mat)
    return ob


def area(name, loc, size, power, color=(1.0, 0.95, 0.88)):
    d = bpy.data.lights.new(name, "AREA")
    d.shape = "RECTANGLE"
    d.size, d.size_y = size
    d.energy = power
    d.color = color
    ob = bpy.data.objects.new(name, d)
    ob.location = loc
    bpy.context.scene.collection.objects.link(ob)
    return ob


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--blend", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    bpy.ops.wm.open_mainfile(filepath=a.blend)
    sc = bpy.context.scene
    for ob in list(sc.objects):
        if ob.type == "LIGHT":
            bpy.data.objects.remove(ob)
    if sc.world is not None:
        sc.world.use_nodes = True
        bg = next((n for n in sc.world.node_tree.nodes if n.type == "BACKGROUND"), None)
        if bg is not None:
            bg.inputs["Color"].default_value = (0.0, 0.0, 0.0, 1.0)
            bg.inputs["Strength"].default_value = 0.0
    cam = sc.camera.location
    x0, x1 = min(-3.0, cam.x - 0.6), max(3.0, cam.x + 0.6)
    y0, y1 = min(-5.0, cam.y - 0.6), max(3.0, cam.y + 0.6)
    h, t = 3.6, 0.1
    wall = principled("wall_paint", (0.62, 0.6, 0.56), 0.85)
    ceil = principled("ceiling_paint", (0.8, 0.8, 0.78), 0.9)
    slab("wall_w", (x0 - t, y0 - t, 0), (x0, y1 + t, h), wall)
    slab("wall_e", (x1, y0 - t, 0), (x1 + t, y1 + t, h), wall)
    slab("wall_s", (x0, y0 - t, 0), (x1, y0, h), wall)
    slab("wall_n", (x0, y1, 0), (x1, y1 + t, h), wall)
    slab("ceiling", (x0 - t, y0 - t, h), (x1 + t, y1 + t, h + t), ceil)
    # Room floor under the scenario's floor tiles (closes the gap around the camera).
    slab("room_floor", (x0 - t, y0 - t, -0.11), (x1 + t, y1 + t, -0.01), wall)
    area("ceiling_light_main", (0.0, -1.6, h - 0.02), (2.0, 1.0), 450.0)
    area("ceiling_light_fill", (-2.5, -3.5, h - 0.02), (1.0, 1.0), 180.0)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(a.out), compress=False)


if __name__ == "__main__":
    main()
