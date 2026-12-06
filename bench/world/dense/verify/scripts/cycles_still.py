"""Render one still of a dense-bench export with Cycles (cycles_dense.py scene and settings).
usage: cycles_still.py <export_dir> <out.pfm> <spp> <bounces> [seed]"""
import os
import sys

import bpy  # noqa: F401

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
import cycles_dense as cd  # noqa: E402

exp, out, spp, bounces = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
seed = int(sys.argv[5]) if len(sys.argv) > 5 else 1
sc, W, H, *_ = cd.build(exp)
cd.settings(sc, spp, bounces, seed, 4)
_, px = cd.render(sc, os.path.join(os.getcwd(), f"still_{os.getpid()}.exr"), W, H)
cd.cr.write_pfm(out, px[:, :, :3])
