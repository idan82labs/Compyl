"""T36 warehouse in Cycles with the bolt instancers hidden (meshes named bolt*).
usage: cycles_nobolts.py <export_dir> <out.pfm> <spp> <bounces>"""
import os
import sys

import bpy  # noqa: F401

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
import cycles_dense as cd  # noqa: E402
import json  # noqa: E402

exp, out, spp, bounces = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
names = [m["name"] for m in json.load(open(os.path.join(exp, "scene.json")))["meshes"]]
sc, W, H, *_ = cd.build(exp)
for k, n in enumerate(names):
    if n.startswith("bolt"):
        for ob in sc.objects:
            if ob.name == f"inst{k}":
                ob.hide_render = True
cd.settings(sc, spp, bounces, 1, 4)
_, px = cd.render(sc, os.path.join(os.getcwd(), f"nb_{os.getpid()}.exr"), W, H)
cd.cr.write_pfm(out, px[:, :, :3])
