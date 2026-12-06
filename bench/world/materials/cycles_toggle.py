# SPDX-License-Identifier: GPL-3.0-or-later
"""Cycles renders of a .blend with integrator settings toggled one at a time (bias bisection).

    python -I cycles_toggle.py REQUEST.json

Request: {"blend", "frame", "out_dir", "percentage", "samples", "seed", "configs": [[tag, [toggles]]]}
Toggles (each moves one Cycles default toward what forma-render does):
  box        pixel filter Box, width 1 px            (default Blackman-Harris 1.5 px)
  bounces16  max/diffuse/glossy/transmission = 16    (default 12/4/4/12)
  noclamp    sample_clamp_indirect = 0               (default 10)
  nothresh   light_sampling_threshold = 0            (default 0.01)
  noblur     blur_glossy (Filter Glossy) = 0         (default 1)
  nolighttree use_light_tree = False
  noterm     shadow terminator geometry offset 0 on every object (default 0.1)
  mix        Principled BSDF -> the engine's Mix(Diffuse, GGX) model (crates/forma-render/tools/cycles_ref.py)
Writes out_dir/<tag>.exr (scene-linear RGB float32) and out_dir/<tag>.json (time, load).
No agent-written code is executed: the toggles are this fixed list.
"""
import json
import math
import os
import sys
import time

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "crates", "forma-render", "tools"))
from cycles_ref import fresnel_nodes  # noqa: E402

MIN_ALPHA = 1e-3


def to_mix(mat):
    nt = mat.node_tree
    if nt is None:
        return
    p = next((n for n in nt.nodes if n.type == "BSDF_PRINCIPLED"), None)
    if p is None:
        return
    base = tuple(p.inputs["Base Color"].default_value)[:3]
    metallic = p.inputs["Metallic"].default_value
    r = p.inputs["Roughness"].default_value
    rough = math.sqrt(max(r * r, MIN_ALPHA))
    em = tuple(p.inputs["Emission Color"].default_value)[:3]
    es = p.inputs["Emission Strength"].default_value
    for n in list(nt.nodes):
        nt.nodes.remove(n)
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    dif = nt.nodes.new("ShaderNodeBsdfDiffuse")
    dif.inputs["Color"].default_value = (*base, 1)
    dif.inputs["Roughness"].default_value = 0.0
    spec = nt.nodes.new("ShaderNodeBsdfGlossy")
    spec.distribution = "GGX"
    spec.inputs["Color"].default_value = (1, 1, 1, 1)
    spec.inputs["Roughness"].default_value = rough
    metal = nt.nodes.new("ShaderNodeBsdfGlossy")
    metal.distribution = "GGX"
    metal.inputs["Color"].default_value = (*base, 1)
    metal.inputs["Roughness"].default_value = rough
    mix1 = nt.nodes.new("ShaderNodeMixShader")
    nt.links.new(fresnel_nodes(nt), mix1.inputs["Fac"])
    nt.links.new(dif.outputs[0], mix1.inputs[1])
    nt.links.new(spec.outputs[0], mix1.inputs[2])
    mix2 = nt.nodes.new("ShaderNodeMixShader")
    mix2.inputs["Fac"].default_value = metallic
    nt.links.new(mix1.outputs[0], mix2.inputs[1])
    nt.links.new(metal.outputs[0], mix2.inputs[2])
    surf = mix2.outputs[0]
    if es > 0 and max(em) > 0:
        e = nt.nodes.new("ShaderNodeEmission")
        e.inputs["Color"].default_value = (*em, 1)
        e.inputs["Strength"].default_value = es
        add = nt.nodes.new("ShaderNodeAddShader")
        nt.links.new(surf, add.inputs[0])
        nt.links.new(e.outputs[0], add.inputs[1])
        surf = add.outputs[0]
    nt.links.new(surf, out.inputs["Surface"])


def apply(sc, toggles):
    cy = sc.cycles
    for t in toggles:
        if t == "box":
            cy.pixel_filter_type = "BOX"
            cy.filter_width = 1.0
        elif t == "bounces16":
            cy.max_bounces = cy.diffuse_bounces = cy.glossy_bounces = cy.transmission_bounces = 16
        elif t == "noclamp":
            cy.sample_clamp_indirect = 0.0
            cy.sample_clamp_direct = 0.0
        elif t == "nothresh":
            cy.light_sampling_threshold = 0.0
        elif t == "noblur":
            cy.blur_glossy = 0.0
        elif t == "nolighttree":
            cy.use_light_tree = False
        elif t == "noterm":
            for ob in sc.objects:
                if hasattr(ob, "shadow_terminator_geometry_offset"):
                    ob.shadow_terminator_geometry_offset = 0.0
                if hasattr(ob, "shadow_terminator_shading_offset"):
                    ob.shadow_terminator_shading_offset = 0.0
        elif t == "mix":
            for m in bpy.data.materials:
                if m.users:
                    to_mix(m)
        else:
            raise SystemExit(f"unknown toggle {t}")


def main():
    req = json.load(open(sys.argv[1]))
    os.makedirs(req["out_dir"], exist_ok=True)
    for tag, toggles in req["configs"]:
        out = os.path.join(req["out_dir"], tag + ".exr")
        if os.path.exists(out) and not req.get("force"):
            continue
        bpy.ops.wm.open_mainfile(filepath=req["blend"])
        sc = bpy.context.scene
        sc.frame_set(int(req.get("frame", 1)))
        sc.render.engine = "CYCLES"
        cy = sc.cycles
        cy.device = "CPU"
        cy.samples = int(req["samples"])
        cy.use_adaptive_sampling = False
        cy.use_denoising = False
        cy.time_limit = 0.0
        cy.seed = int(req.get("seed", 0))
        cy.use_animated_seed = False
        apply(sc, toggles)
        sc.render.resolution_percentage = int(req.get("percentage", 100))
        if "resolution" in req:
            sc.render.resolution_x, sc.render.resolution_y = req["resolution"]
        st = sc.render.image_settings
        st.file_format = "OPEN_EXR"
        st.color_mode = "RGB"
        st.color_depth = "32"
        sc.render.filepath = out
        load = os.getloadavg()[0]
        t0 = time.perf_counter()
        bpy.ops.render.render(write_still=True)
        dt = time.perf_counter() - t0
        json.dump({"tag": tag, "toggles": toggles, "seconds": dt, "load": load,
                   "samples": req["samples"], "seed": req.get("seed", 0)},
                  open(os.path.join(req["out_dir"], tag + ".json"), "w"))
        print("cycles", tag, round(dt, 1), "s load", load, file=sys.stderr, flush=True)


if __name__ == "__main__":
    main()
