"""Cycles with every material replaced by a white Lambert (Diffuse BSDF, colour 1), sun only,
0 bounces: pixel = E·cos θ·V/π. With --no-shadow every object stops casting shadows (V = 1).
usage: cycles_lambert.py <export_dir> <out.pfm> <spp> [--no-shadow]"""
import os
import sys

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
import cycles_dense as cd  # noqa: E402

exp, out, spp = sys.argv[1], sys.argv[2], int(sys.argv[3])
sc, W, H, *_ = cd.build(exp)
cd.settings(sc, spp, 0, 1, 4)
for mat in bpy.data.materials:
    nt = mat.node_tree
    for n in list(nt.nodes):
        nt.nodes.remove(n)
    d = nt.nodes.new("ShaderNodeBsdfDiffuse")
    d.inputs["Color"].default_value = (1, 1, 1, 1)
    o = nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(d.outputs[0], o.inputs["Surface"])
if "--no-shadow" in sys.argv:
    for ob in sc.objects:
        if ob.type == "MESH":
            ob.visible_shadow = False
_, px = cd.render(sc, os.path.join(os.getcwd(), f"lam_{os.getpid()}.exr"), W, H)
cd.cr.write_pfm(out, px[:, :, :3])
