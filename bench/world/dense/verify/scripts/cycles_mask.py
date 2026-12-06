"""Coverage mask of every instance of one mesh in the T36 Cycles scene (cycles_dense.py build):
all other objects held out, transparent film, 16 spp, alpha written as PFM.
usage: cycles_mask.py <export_dir> <mesh_index> <out.pfm>"""
import os
import sys

import bpy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
import cycles_dense as cd  # noqa: E402

exp, k, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]
sc, W, H, dense, holders, statics, movers, anim = cd.build(exp)
keep = {f"inst{k}"}
src_name = None
for ob in sc.objects:
    if ob.type == "MESH" and ob.name.endswith(f"_{k}"):
        src_name = ob.name
for ob in sc.objects:
    if ob.type != "MESH":
        continue
    mine = ob.name in keep or (ob.name == src_name and not ob.hide_render) or (
        ob.data is not None and src_name is not None and ob.name.startswith("mv")
        and ob.data == bpy.data.objects[src_name].data)
    ob.is_holdout = not mine
sc.render.film_transparent = True
cd.settings(sc, 16, 0, 1, 4)
_, px = cd.render(sc, os.path.join(os.getcwd(), f"mask_{os.getpid()}.exr"), W, H)
cd.cr.write_pfm(out, np.repeat(px[:, :, 3:4], 3, axis=2))
print("mask written", out, "coverage", float(px[:, :, 3].mean()))
