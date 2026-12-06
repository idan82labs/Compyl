"""Diagnose Cycles' shading normals in a dense-bench export: every material becomes an
emission of max(N·L, 0) with N = Geometry "Normal" (shading) or "True Normal", L = the sun
direction; 0 bounces, so each pixel is that dot product.
usage: cycles_normals.py <export_dir> <out_prefix> [spp]"""
import json
import os
import sys

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
import cycles_dense as cd  # noqa: E402

exp, out = sys.argv[1], sys.argv[2]
spp = int(sys.argv[3]) if len(sys.argv) > 3 else 16
meta = json.load(open(os.path.join(exp, "scene.json")))
L = meta["lights"][0]["direction"]
sc, W, H, *_ = cd.build(exp)
cd.settings(sc, spp, 0, 1, 4)
sc.world.use_nodes = True
for which in ("Normal", "True Normal"):
    for mat in bpy.data.materials:
        nt = mat.node_tree
        for n in list(nt.nodes):
            nt.nodes.remove(n)
        geo = nt.nodes.new("ShaderNodeNewGeometry")
        dot = nt.nodes.new("ShaderNodeVectorMath")
        dot.operation = "DOT_PRODUCT"
        dot.inputs[1].default_value = L
        nt.links.new(geo.outputs[which], dot.inputs[0])
        mx = nt.nodes.new("ShaderNodeMath")
        mx.operation = "MAXIMUM"
        mx.inputs[1].default_value = 0.0
        nt.links.new(dot.outputs["Value"], mx.inputs[0])
        em = nt.nodes.new("ShaderNodeEmission")
        nt.links.new(mx.outputs[0], em.inputs["Strength"])
        em.inputs["Color"].default_value = (1, 1, 1, 1)
        o = nt.nodes.new("ShaderNodeOutputMaterial")
        nt.links.new(em.outputs[0], o.inputs["Surface"])
    for ob in bpy.data.objects:
        if ob.type == "LIGHT":
            ob.hide_render = True
    _, px = cd.render(sc, os.path.join(os.getcwd(), f"nrm_{os.getpid()}.exr"), W, H)
    cd.cr.write_pfm(f"{out}_{which.replace(' ', '_')}.pfm", px[:, :, :3])
print("done")
