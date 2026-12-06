"""Blender cloth baselines for the soft2 scenes (run with Blender as a Python module, `bpy`).

    $FORMA_BLENDER_PY bench/world/soft2/blender_cloth.py --scene drape_sphere --n 141 \
        --quality 5 --frames 90 --out /tmp/out

Builds the same scene as `forma-soft::scenes` (sizes, heights, obstacles), runs Blender's
cloth solver frame by frame with self-collision on, writes every frame as an OBJ in the same
format as `soft2-bench --obj` (one `o` per cloth, `# body` lines for nothing), and prints one
JSON line: wall time per frame (excluding scene setup), settings, vertex count.

Settings: Blender's "Cotton" cloth preset unchanged (quality 5, tension/compression/shear 15,
bending 0.5, air damping 1, vertex mass 0.3) — with our real areal density instead, Blender's
air damping dominates the light vertices and the cloth floats down; `--quality` sets the
solver steps per frame (Blender default 5; 15 used as "high"); collision distance 1 mm on
obstacles, self-collision distance 1 mm. Run from a scratch directory outside the repository.
"""
import argparse
import json
import math
import os
import time

import bpy
import bmesh

AREAL_DENSITY = 0.120  # kg/m2, forma-soft cotton (HAPTEX sample 2)


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    s = bpy.context.scene
    s.render.fps = 30
    s.frame_start = 1
    return s


def grid(name, size_u, size_v, nu, nv, origin, vertical=False):
    me = bpy.data.meshes.new(name)
    bm = bmesh.new()
    verts = []
    for j in range(nv):
        for i in range(nu):
            u = size_u * i / (nu - 1)
            v = size_v * j / (nv - 1)
            if vertical:
                co = (origin[0] + u, origin[1], origin[2] - v)
            else:
                co = (origin[0] + u, origin[1] + v, origin[2])
            verts.append(bm.verts.new(co))
    bm.verts.ensure_lookup_table()
    for j in range(nv - 1):
        for i in range(nu - 1):
            a = verts[j * nu + i]
            b = verts[j * nu + i + 1]
            c = verts[(j + 1) * nu + i + 1]
            d = verts[(j + 1) * nu + i]
            if (i + j) % 2 == 0:
                bm.faces.new((a, b, c))
                bm.faces.new((a, c, d))
            else:
                bm.faces.new((a, b, d))
                bm.faces.new((b, c, d))
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    return ob


def collider(ob, friction=0.4):
    m = ob.modifiers.new("Collision", "COLLISION")
    ob.collision.thickness_outer = 0.001
    ob.collision.cloth_friction = 5.0 * friction  # Blender's friction scale is 0-80, default 5
    return m


def sphere(r, loc):
    bpy.ops.mesh.primitive_uv_sphere_add(radius=r, location=loc, segments=64, ring_count=32)
    ob = bpy.context.active_object
    bpy.ops.object.shade_smooth()
    collider(ob)
    return ob


def box(h, loc):
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=loc)
    ob = bpy.context.active_object
    ob.scale = (2 * h[0], 2 * h[1], 2 * h[2])
    bpy.ops.object.transform_apply(scale=True)
    collider(ob)
    return ob


def ground():
    bpy.ops.mesh.primitive_plane_add(size=20.0, location=(0, 0, 0))
    collider(bpy.context.active_object, 0.5)


def cloth(ob, quality, area, pin_group=None):
    m = ob.modifiers.new("Cloth", "CLOTH")
    st = m.settings
    # Blender "Cotton" preset
    st.quality = quality
    st.tension_stiffness = 15
    st.compression_stiffness = 15
    st.shear_stiffness = 15
    st.bending_stiffness = 0.5
    st.air_damping = 1
    # preset vertex mass kept (0.3): with our real areal density (1e-4 kg per vertex at 41x41)
    # Blender's air damping dominates and the cloth floats down; the default is the baseline
    _ = area
    cs = m.collision_settings
    cs.collision_quality = 2
    cs.distance_min = 0.001
    cs.use_self_collision = True
    cs.self_distance_min = 0.001
    if pin_group is not None:
        st.vertex_group_mass = pin_group
    m.point_cache.frame_end = 100000
    return m


def pin(ob, idx, name="pin"):
    g = ob.vertex_groups.new(name=name)
    g.add(idx, 1.0, "REPLACE")
    return name


def build(scene, n):
    if scene == "drape_sphere":
        c = grid("cloth", 1.2, 1.2, n, n, (-0.6, -0.6, 0.66))
        sphere(0.3, (0, 0, 0.3))
        ground()
        return [c], 1.44, None
    if scene == "drape_box":
        c = grid("cloth", 1.2, 1.2, n, n, (-0.6, -0.6, 0.56))
        box((0.25, 0.25, 0.25), (0, 0, 0.25))
        ground()
        return [c], 1.44, None
    if scene == "tablecloth":
        nv = round(n * 1.4 / 1.8)
        c = grid("cloth", 1.8, 1.4, n, nv, (-0.9, -0.7, 0.80))
        box((0.6, 0.4, 0.02), (0, 0, 0.73))
        ground()
        return [c], 1.8 * 1.4, None
    if scene == "flag":
        nv = max(2, round(n / 1.5))
        c = grid("cloth", 1.5, 1.0, n, nv, (0.0, 0.0, 3.0), vertical=True)
        idx = [j * n for j in range(nv)]
        g = pin(c, idx)
        bpy.ops.object.effector_add(type="WIND", location=(-1, 0, 2.5), rotation=(0, math.pi / 2, 0))
        bpy.context.active_object.field.strength = 60.0
        return [c], 1.5, g
    if scene == "stack":
        obs = []
        for k in range(5):
            c = grid(f"sheet{k}", 0.8, 0.8, n, n, (-0.4, -0.4, 0.44 + 0.03 * k))
            c.rotation_euler[2] = 0.15 * k
            obs.append(c)
        box((0.2, 0.2, 0.2), (0, 0, 0.2))
        ground()
        return obs, 0.64, None
    raise SystemExit(f"unknown scene {scene}")


def write_obj(path, cloths):
    dg = bpy.context.evaluated_depsgraph_get()
    with open(path, "w") as f:
        base = 1
        lines_f = []
        for ob in cloths:
            ev = ob.evaluated_get(dg)
            me = ev.to_mesh()
            mw = ev.matrix_world
            for v in me.vertices:
                co = mw @ v.co
                f.write(f"v {co.x:.6f} {co.y:.6f} {co.z:.6f}\n")
            lines_f.append(f"o {ob.name}\n")
            for p in me.polygons:
                lines_f.append("f " + " ".join(str(base + i) for i in p.vertices) + "\n")
            base += len(me.vertices)
            ev.to_mesh_clear()
        f.writelines(lines_f)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default="drape_sphere")
    ap.add_argument("--n", type=int, default=141)
    ap.add_argument("--quality", type=int, default=5)
    ap.add_argument("--frames", type=int, default=90)
    ap.add_argument("--out", default=None)
    ap.add_argument("--every", type=int, default=1)
    a = ap.parse_args()
    s = reset()
    cloths, area, group = build(a.scene, a.n)
    for c in cloths:
        cloth(c, a.quality, area, group)
    s.frame_end = a.frames + 1
    if a.out:
        os.makedirs(a.out, exist_ok=True)
    times = []
    for f in range(1, a.frames + 2):
        t = time.perf_counter()
        s.frame_set(f)
        times.append(time.perf_counter() - t)
        if a.out and (f - 1) % a.every == 0:
            write_obj(os.path.join(a.out, f"f{f - 1:04d}.obj"), cloths)
    ms = [1e3 * t for t in times[1:]]
    nverts = sum(len(c.data.vertices) for c in cloths)
    print(json.dumps({
        "scene": a.scene, "solver": "blender-cloth", "blender": bpy.app.version_string,
        "quality": a.quality, "vertices": nverts, "frames": a.frames,
        "mean_ms": sum(ms) / len(ms), "median_ms": sorted(ms)[len(ms) // 2], "max_ms": max(ms),
        "threads": bpy.context.scene.render.threads,
    }))


main()
