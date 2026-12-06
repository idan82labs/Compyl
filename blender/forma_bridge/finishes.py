# SPDX-License-Identifier: GPL-3.0-or-later
"""Node graphs for named finishes (used by ``model.build``).

The finish table lives in Rust (``forma_core::finishes``); the payload carries a finish's
name and its numeric parameters (base colour, metallic, roughness and its span, IOR,
transmission, coat, grain kind, edge radius) plus the agent's knob values (0..1) and a
seed. This module turns those into a Principled BSDF graph with micro-structure: roughness
variation, casting pits, brushing grain (linear or circular), oak grain, paint orange peel,
wear on edges, fingerprints, and a shading bevel of the process's edge radius. Graphs are
built here only; nothing in the payload is evaluated as code. Lengths are metres.
"""

import math

import bpy

from .core import BridgeError


def _n(nt, kind, loc, **inputs):
    node = nt.nodes.new(kind)
    node.location = loc
    for k, v in inputs.items():
        node.inputs[k].default_value = v
    return node


def _noise(nt, coord, scale, detail, seed, loc, rough=0.5):
    n = _n(nt, "ShaderNodeTexNoise", loc)
    n.noise_dimensions = "4D"
    nt.links.new(coord, n.inputs["Vector"])
    n.inputs["Scale"].default_value = scale
    n.inputs["Detail"].default_value = detail
    n.inputs["Roughness"].default_value = rough
    n.inputs["W"].default_value = (seed % 9973) * 0.137
    return n


def _range(nt, src, lo, hi, loc, from_lo=0.3, from_hi=0.7):
    m = _n(nt, "ShaderNodeMapRange", loc)
    nt.links.new(src, m.inputs["Value"])
    m.inputs["From Min"].default_value = from_lo
    m.inputs["From Max"].default_value = from_hi
    m.inputs["To Min"].default_value = lo
    m.inputs["To Max"].default_value = hi
    return m


def _math(nt, op, a, b, loc):
    m = _n(nt, "ShaderNodeMath", loc)
    m.operation = op
    for i, v in enumerate((a, b)):
        if isinstance(v, (int, float)):
            m.inputs[i].default_value = v
        else:
            nt.links.new(v, m.inputs[i])
    return m.outputs[0]


def build(name, f, knobs, seed, color=None, extent=None):
    """A material for finish ``f`` (dict from the payload). ``extent`` is the part's
    ``(lo, hi)`` in object coordinates (metres); wood runs its fibres along the longest side."""
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    for nd in list(nt.nodes):
        nt.nodes.remove(nd)
    out = _n(nt, "ShaderNodeOutputMaterial", (900, 0))
    b = _n(nt, "ShaderNodeBsdfPrincipled", (600, 0))
    nt.links.new(b.outputs[0], out.inputs["Surface"])
    base = list(color if color is not None else f["base_color"])
    b.inputs["Base Color"].default_value = (*base, 1.0)
    b.inputs["Metallic"].default_value = f["metallic"]
    b.inputs["IOR"].default_value = f["ior"]
    b.inputs["Transmission Weight"].default_value = f["transmission"]
    b.inputs["Coat Weight"].default_value = f["coat"]
    b.inputs["Coat Roughness"].default_value = 0.03
    tc = _n(nt, "ShaderNodeTexCoord", (-1400, 0))
    obj = tc.outputs["Object"]
    wear = float(knobs.get("wear", 0.0))
    prints = float(knobs.get("fingerprints", 0.0))
    lo, hi = f["roughness_span"]
    r_mean = f["roughness"]
    # Roughness: low-frequency mottling (≈ 8 mm features) inside the finish's span.
    mott = _noise(nt, obj, 1.0 / 0.008, 4.0, seed, (-1000, 200))
    r = _range(nt, mott.outputs["Fac"], r_mean - 0.35 * (r_mean - lo), r_mean + 0.35 * (hi - r_mean), (-800, 200)).outputs[0]
    bump_h = None
    grain = f["grain"]
    if grain == "linear" or grain == "circular":
        # Brushing: noise stretched along the brush direction (x for linear, around z for
        # circular): fine lines ≈ 20 µm across, 5 mm long.
        if grain == "linear":
            mp = _n(nt, "ShaderNodeMapping", (-1200, -200))
            nt.links.new(obj, mp.inputs["Vector"])
            mp.inputs["Scale"].default_value = (1.0 / 0.005, 1.0 / 0.00002, 1.0 / 0.00002)
            vec = mp.outputs[0]
        else:
            sep = _n(nt, "ShaderNodeSeparateXYZ", (-1250, -200))
            nt.links.new(obj, sep.inputs[0])
            rad = _math(nt, "SQRT", _math(nt, "ADD", _math(nt, "MULTIPLY", sep.outputs[0], sep.outputs[0], (-1150, -150)), _math(nt, "MULTIPLY", sep.outputs[1], sep.outputs[1], (-1150, -250)), (-1100, -200)), 0.0, (-1050, -200))
            comb = _n(nt, "ShaderNodeCombineXYZ", (-1000, -200))
            nt.links.new(_math(nt, "MULTIPLY", rad, 1.0 / 0.00002, (-1020, -150)), comb.inputs[0])
            nt.links.new(_math(nt, "MULTIPLY", sep.outputs[2], 1.0 / 0.00002, (-1020, -250)), comb.inputs[1])
            vec = comb.outputs[0]
        g = _noise(nt, vec, 1.0, 2.0, seed + 1, (-900, -200))
        amp = float(knobs.get("grain", 0.6))
        r = _math(nt, "ADD", r, _math(nt, "MULTIPLY", _math(nt, "SUBTRACT", g.outputs["Fac"], 0.5, (-750, -200)), 0.25 * amp, (-700, -200)), (-650, 100))
        bump_h = (g.outputs["Fac"], 0.00002 * amp)
    elif grain == "wood":
        # Oak: growth rings (wave texture, ≈ 3 mm spacing) distorted by noise, darker late wood,
        # open pores as fine dark streaks.
        # Rings are cylinders about a pith parallel to the part's longest side, set 0.12 m
        # off the part (a flat-sawn board), so faces show long stripes along the fibres.
        lo, hi = extent if extent is not None else ((-0.05,) * 3, (0.05,) * 3)
        ext = [hi[i] - lo[i] for i in range(3)]
        k = max(range(3), key=lambda i: ext[i])
        short = min((i for i in range(3) if i != k), key=lambda i: ext[i])
        pith = [(lo[i] + hi[i]) * 0.5 for i in range(3)]
        pith[short] -= 0.12
        sub = _n(nt, "ShaderNodeVectorMath", (-1250, -300))
        sub.operation = "SUBTRACT"
        nt.links.new(obj, sub.inputs[0])
        sub.inputs[1].default_value = pith
        mp = _n(nt, "ShaderNodeMapping", (-1150, -300))
        nt.links.new(sub.outputs[0], mp.inputs["Vector"])
        mp.inputs["Scale"].default_value = tuple(0.03 if i == k else 1.0 for i in range(3))
        wv = _n(nt, "ShaderNodeTexWave", (-1000, -300))
        wv.wave_type = "RINGS"
        nt.links.new(mp.outputs[0], wv.inputs["Vector"])
        wv.inputs["Scale"].default_value = 1.0 / 0.003 / 6.283
        wv.inputs["Distortion"].default_value = 6.0 + 4.0 * float(knobs.get("figure", 0.5))
        wv.inputs["Detail"].default_value = 3.0
        ramp = _n(nt, "ShaderNodeValToRGB", (-750, -300))
        nt.links.new(wv.outputs["Fac"], ramp.inputs[0])
        c0 = [x * 0.55 for x in base]
        ramp.color_ramp.elements[0].color = (*c0, 1.0)
        ramp.color_ramp.elements[1].color = (*base, 1.0)
        nt.links.new(ramp.outputs[0], b.inputs["Base Color"])
        bump_h = (wv.outputs["Fac"], 0.00005)
    if f.get("pits", None) is not None or "pits" in knobs:
        amt = float(knobs.get("pits", 0.5))
        vo = _n(nt, "ShaderNodeTexVoronoi", (-1000, -500))
        nt.links.new(obj, vo.inputs["Vector"])
        vo.voronoi_dimensions = "4D"
        vo.inputs["Scale"].default_value = 1.0 / 0.0006
        vo.inputs["W"].default_value = (seed % 997) * 0.71
        pit = _range(nt, vo.outputs["Distance"], 1.0, 0.0, (-800, -500), 0.0, 0.18).outputs[0]
        r = _math(nt, "ADD", r, _math(nt, "MULTIPLY", pit, 0.25 * amt, (-650, -450)), (-600, 50))
        bump_h = (pit, -0.00008 * amt)
    if "orange_peel" in knobs or f["process"] == "painted":
        amt = float(knobs.get("orange_peel", 0.4))
        op = _noise(nt, obj, 1.0 / 0.0015, 1.0, seed + 3, (-1000, -700))
        bump_h = (op.outputs["Fac"], 0.00002 * amt)
    if wear > 0.0:
        # Use polishes exposed edges (pointiness) and dulls flats with fine scratches.
        geo = _n(nt, "ShaderNodeNewGeometry", (-1000, 450))
        edge = _range(nt, geo.outputs["Pointiness"], 0.0, 1.0, (-800, 450), 0.5, 0.56).outputs[0]
        scr = _noise(nt, obj, 1.0 / 0.0003, 1.0, seed + 5, (-1000, 650))
        r = _math(nt, "ADD", r, _math(nt, "MULTIPLY", _math(nt, "SUBTRACT", scr.outputs["Fac"], 0.5, (-800, 650)), 0.2 * wear, (-700, 650)), (-560, 300))
        r = _math(nt, "SUBTRACT", r, _math(nt, "MULTIPLY", edge, 0.35 * wear, (-650, 450)), (-520, 350))
    if prints > 0.0:
        fpn = _noise(nt, obj, 1.0 / 0.012, 2.0, seed + 7, (-1000, 850))
        blob = _range(nt, fpn.outputs["Fac"], 0.0, 1.0, (-800, 850), 0.62, 0.7).outputs[0]
        r = _math(nt, "ADD", r, _math(nt, "MULTIPLY", blob, 0.25 * prints, (-650, 850)), (-480, 400))
    clamp = _n(nt, "ShaderNodeClamp", (300, 200))
    nt.links.new(r, clamp.inputs["Value"])
    nt.links.new(clamp.outputs[0], b.inputs["Roughness"])
    # Normal: process edge radius as a shading bevel, plus any micro-relief bump.
    nrm = None
    er = float(f.get("edge_radius_m", 0.0))
    if er > 0.0:
        bev = _n(nt, "ShaderNodeBevel", (100, -300))
        bev.samples = 8
        bev.inputs["Radius"].default_value = er
        nrm = bev.outputs[0]
    if bump_h is not None:
        bp = _n(nt, "ShaderNodeBump", (300, -300))
        nt.links.new(bump_h[0], bp.inputs["Height"])
        bp.inputs["Distance"].default_value = abs(bump_h[1])
        bp.invert = bump_h[1] < 0
        if nrm is not None:
            nt.links.new(nrm, bp.inputs["Normal"])
        nrm = bp.outputs[0]
    if nrm is not None:
        nt.links.new(nrm, b.inputs["Normal"])
    if f["transmission"] > 0.5:
        mat.surface_render_method = "DITHERED"
    return mat


def check_finish(f):
    need = {"name": str, "base_color": list, "metallic": (int, float), "roughness": (int, float),
            "roughness_span": list, "ior": (int, float), "transmission": (int, float),
            "coat": (int, float), "grain": str, "process": str, "edge_radius_m": (int, float)}
    if not isinstance(f, dict):
        raise BridgeError("BAD_ARGS", "finish must be an object")
    for k, t in need.items():
        if k not in f or not isinstance(f[k], t) or isinstance(f[k], bool):
            raise BridgeError("BAD_ARGS", f"finish.{k} missing or wrong type")
    if f["grain"] not in ("none", "linear", "circular", "wood"):
        raise BridgeError("BAD_ARGS", "finish.grain must be none, linear, circular or wood")
    for k in ("metallic", "roughness", "transmission", "coat"):
        if not 0.0 <= float(f[k]) <= 1.0 or math.isnan(float(f[k])):
            raise BridgeError("BAD_ARGS", f"finish.{k} must be in 0..1")
    for k in f:
        if k not in need and k != "pits":
            raise BridgeError("BAD_ARGS", f"finish has unknown field '{k}'")
