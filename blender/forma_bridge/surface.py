# SPDX-License-Identifier: GPL-3.0-or-later
"""Surface data for film/2 (materials track): what ``scene.pull`` adds so the renderer can
shade textured materials and an HDRI world the way Cycles does.

Everything here is read-only over the open file and deterministic. Added to the pull:

* ``meshes[i].corners``: per loop-triangle corner UV maps (render-active first), Blender's
  MikkTSpace tangents for the render UV map (``Mesh.calc_tangents``) and the render colour
  attribute, as buffers in ``buffers/surface.bin``;
* ``surface``: schema ``forma.surface/1`` with the Cycles integrator settings
  (``render_hints``), the image list (texels in ``images/<sha256>.bin``, content addressed),
  one entry per material (classification, OpenPBR-named inputs as constants or texture
  references, machine-coded reasons for everything not imported exactly) and the world's
  environment texture.

Docs: docs/world/materials.md (mapping table, codes).
"""

import hashlib
import json
import os

import numpy as np

import bpy

SURFACE_SCHEMA = "forma.surface/1"

# --------------------------------------------------------------------------------------
# Render settings
# --------------------------------------------------------------------------------------


def render_hints(sc):
    """Cycles integrator settings that change the converged image."""
    cy = getattr(sc, "cycles", None)
    if cy is None:
        return None
    return {
        "engine": sc.render.engine,
        "max_bounces": int(cy.max_bounces), "diffuse_bounces": int(cy.diffuse_bounces),
        "glossy_bounces": int(cy.glossy_bounces),
        "transmission_bounces": int(cy.transmission_bounces),
        "transparent_bounces": int(cy.transparent_max_bounces),
        "clamp_direct": float(cy.sample_clamp_direct),
        "clamp_indirect": float(cy.sample_clamp_indirect),
        "filter_glossy": float(cy.blur_glossy),
        "pixel_filter": str(cy.pixel_filter_type), "filter_width": float(cy.filter_width),
        "caustics_reflective": bool(cy.caustics_reflective),
        "caustics_refractive": bool(cy.caustics_refractive),
        "light_tree": bool(getattr(cy, "use_light_tree", True)),
        "light_sampling_threshold": float(getattr(cy, "light_sampling_threshold", 0.0)),
    }


# --------------------------------------------------------------------------------------
# Per-corner mesh attributes
# --------------------------------------------------------------------------------------


def _render_uv_index(me):
    for i, uv in enumerate(me.uv_layers):
        if getattr(uv, "active_render", False):
            return i
    return 0 if len(me.uv_layers) else -1


def corner_attrs(me):
    """Per loop-triangle corner attributes of an evaluated mesh (``calc_loop_triangles``
    already called). Returns None when the mesh has no UV map and no colour attribute."""
    nt = len(me.loop_triangles)
    if nt == 0:
        return None
    loops = np.empty(nt * 3, np.int32)
    me.loop_triangles.foreach_get("loops", loops)
    nl = len(me.loops)
    out = {"uv": [], "tangent": None, "color": None, "codes": []}
    ri = _render_uv_index(me)
    order = ([ri] if ri >= 0 else []) + [i for i in range(len(me.uv_layers)) if i != ri]
    for i in order:
        layer = me.uv_layers[i]
        uv = np.empty(nl * 2, np.float32)
        layer.uv.foreach_get("vector", uv)
        out["uv"].append((layer.name, uv.reshape(-1, 2)[loops]))
    if ri >= 0:
        try:
            me.calc_tangents(uvmap=me.uv_layers[ri].name)
            t = np.empty(nl * 3, np.float32)
            me.loops.foreach_get("tangent", t)
            s = np.empty(nl, np.float32)
            me.loops.foreach_get("bitangent_sign", s)
            tan = np.concatenate([t.reshape(-1, 3), s.reshape(-1, 1)], axis=1)
            out["tangent"] = tan[loops]
            me.free_tangents()
        except RuntimeError:
            out["codes"].append("TANGENTS_UNAVAILABLE")
    ca = getattr(me, "color_attributes", None)
    if ca is not None and len(ca):
        idx = getattr(ca, "render_color_index", 0)
        if 0 <= idx < len(ca):
            a = ca[idx]
            n = len(a.data)
            col = np.empty(n * 4, np.float32)
            a.data.foreach_get("color", col)
            col = col.reshape(-1, 4)
            if a.domain == "CORNER":
                out["color"] = col[loops]
            elif a.domain == "POINT":
                lv = np.empty(nl, np.int32)
                me.loops.foreach_get("vertex_index", lv)
                out["color"] = col[lv[loops]]
            else:
                out["codes"].append("COLOR_ATTRIBUTE_DOMAIN:" + a.domain)
    if not out["uv"] and out["color"] is None:
        return None
    return out


def attrs_digest(attrs):
    if attrs is None:
        return b""
    h = hashlib.sha256()
    for name, uv in attrs["uv"]:
        h.update(name.encode() + uv.tobytes())
    for k in ("tangent", "color"):
        if attrs[k] is not None:
            h.update(k.encode() + attrs[k].tobytes())
    return h.digest()


def put_corners(bufs, attrs):
    return {
        "uv": [{"name": n, "data": bufs.put("surface", uv, "<f4")} for n, uv in attrs["uv"]],
        "tangent": (bufs.put("surface", attrs["tangent"], "<f4")
                    if attrs["tangent"] is not None else None),
        "color": (bufs.put("surface", attrs["color"], "<f4")
                  if attrs["color"] is not None else None),
        "space": "object", "codes": attrs["codes"],
    }


# --------------------------------------------------------------------------------------
# Images
# --------------------------------------------------------------------------------------

_LINEAR_SPACES = {"Linear Rec.709", "Linear", "Linear CIE-XYZ E", "Linear CIE-XYZ D65",
                  "Linear Rec.2020", "Linear FilmLight E-Gamut", "Linear ACES", "Linear ACEScg"}


class ImageTable:
    """Images referenced by materials and the world, written once each to
    ``<out>/images/<sha256>.bin`` (raw texels, row 0 at the bottom, interleaved channels:
    ``u8`` for byte images, little-endian ``f32`` for float images)."""

    def __init__(self, out_dir):
        self.dir = os.path.join(out_dir, "images")
        self.entries = []
        self.by_name = {}

    def add(self, img):
        """Index of ``img`` in the table, or (None, code)."""
        if img.name in self.by_name:
            return self.by_name[img.name]
        res = self._add(img)
        self.by_name[img.name] = res
        return res

    def _add(self, img):
        if img.source not in ("FILE", "GENERATED"):
            return None, "IMAGE_SOURCE_UNSUPPORTED:" + img.source
        w, h = int(img.size[0]), int(img.size[1])
        if w == 0 or h == 0:
            return None, "IMAGE_MISSING"
        ch = int(img.channels)
        px = np.empty(w * h * ch, np.float32)
        img.pixels.foreach_get(px)
        cs_name = img.colorspace_settings.name
        codes = []
        if cs_name == "Non-Color":
            cs = "non_color"
        elif cs_name == "sRGB":
            cs = "srgb"
        elif cs_name in _LINEAR_SPACES:
            cs = "linear"
            if cs_name not in ("Linear Rec.709", "Linear"):
                codes.append("IMAGE_COLORSPACE_PRIMARIES:" + cs_name)
        else:
            cs = "srgb"
            codes.append("IMAGE_COLORSPACE_UNSUPPORTED:" + cs_name)
        if img.is_float:
            data = px.astype("<f4")
            dtype = "f32"
            if cs == "srgb":
                # Blender converts float buffers to scene linear when it loads them.
                cs = "linear"
        else:
            data = np.clip(np.rint(px * 255.0), 0, 255).astype(np.uint8)
            dtype = "u8"
        grey = bool(ch >= 3 and np.array_equal(data.reshape(-1, ch)[:, 0],
                                              data.reshape(-1, ch)[:, 1])
                    and np.array_equal(data.reshape(-1, ch)[:, 0], data.reshape(-1, ch)[:, 2]))
        raw = data.tobytes()
        head = json.dumps([w, h, ch, cs, dtype, img.alpha_mode], separators=(",", ":"))
        sha = hashlib.sha256(head.encode() + raw).hexdigest()
        os.makedirs(self.dir, exist_ok=True)
        path = os.path.join(self.dir, sha + ".bin")
        if not os.path.exists(path):
            tmp = path + ".tmp"
            with open(tmp, "wb") as f:
                f.write(raw)
            os.replace(tmp, path)
        idx = len(self.entries)
        self.entries.append({
            "id": img.name, "width": w, "height": h, "channels": ch, "color_space": cs,
            "dtype": dtype, "alpha_mode": str(img.alpha_mode), "grey": grey,
            "file": "images/" + sha + ".bin", "sha256": sha, "bytes": len(raw),
            "source_colorspace": cs_name, "codes": codes})
        return idx, None


class ScanImages:
    """Stand-in for :class:`ImageTable` that classifies without writing texels."""

    def __init__(self):
        self.entries = []
        self.by_name = {}

    def add(self, img):
        if img.name in self.by_name:
            return self.by_name[img.name]
        cs = img.colorspace_settings.name
        self.entries.append({"codes": [], "grey": False, "channels": int(img.channels),
                             "color_space": {"Non-Color": "non_color", "sRGB": "srgb"}
                             .get(cs, "linear")})
        self.by_name[img.name] = (len(self.entries) - 1, None)
        return self.by_name[img.name]


# --------------------------------------------------------------------------------------
# Content digests (materials.bake cache keys; checked again at pull time)
# --------------------------------------------------------------------------------------

_SKIP_PROPS = {"rna_type", "name", "label", "location", "width", "height", "width_hidden",
               "select", "show_options", "show_preview", "hide", "mute", "show_texture",
               "use_custom_color", "color", "dimensions", "parent", "bl_idname", "bl_label",
               "bl_description", "bl_icon", "bl_static_type", "bl_width_default",
               "bl_width_min", "bl_width_max", "bl_height_default", "bl_height_min",
               "bl_height_max", "type", "internal_links", "inputs", "outputs",
               "location_absolute", "warning_propagation", "color_tag"}
_IMG_DIGEST = {}


def image_digest(img):
    """sha256 of an image's pixels and colour space (memoised per process by name/size)."""
    key = (img.name, tuple(img.size), img.colorspace_settings.name, img.filepath_raw,
           img.packed_file.size if img.packed_file else 0, bool(img.is_dirty))
    if key not in _IMG_DIGEST:
        h = hashlib.sha256(json.dumps(key[1:4]).encode())
        if img.size[0] and img.size[1]:
            px = np.empty(int(img.size[0]) * int(img.size[1]) * int(img.channels), np.float32)
            img.pixels.foreach_get(px)
            h.update(px.tobytes())
        _IMG_DIGEST[key] = h.hexdigest()
    return _IMG_DIGEST[key]


def _props(idb, depth=0):
    out = {}
    for p in idb.bl_rna.properties:
        k = p.identifier
        if k in _SKIP_PROPS or k.startswith("show_"):
            continue
        try:
            v = getattr(idb, k)
        except AttributeError:
            continue
        if p.type in ("BOOLEAN", "INT", "FLOAT", "STRING", "ENUM"):
            if isinstance(v, set):
                v = sorted(v)
            elif getattr(p, "is_array", False):
                v = list(v)
            if isinstance(v, list):
                v = [round(x, 7) if isinstance(x, float) else x for x in v]
            elif isinstance(v, float):
                v = round(v, 7)
            out[k] = v
        elif p.type == "POINTER" and v is not None:
            if isinstance(v, bpy.types.Image):
                out[k] = "image:" + image_digest(v)
            elif isinstance(v, bpy.types.NodeTree):
                out[k] = "tree:" + graph_digest(v)
            elif depth < 1 and not isinstance(v, bpy.types.ID):
                out[k] = _props(v, depth + 1)
    return out


def _sock_default(sk):
    v = getattr(sk, "default_value", None)
    if v is None:
        return None
    try:
        return [round(float(x), 7) for x in v]
    except TypeError:
        return round(float(v), 7) if isinstance(v, (int, float)) else str(v)


def graph_digest(tree):
    """sha256 over a node tree's nodes (type, settings, unlinked input values, referenced
    images by content, node groups recursively) and links; positions/UI state excluded."""
    nodes = []
    for n in sorted(tree.nodes, key=lambda n: n.name):
        nodes.append([n.name, n.bl_idname, _props(n),
                      [[sk.identifier, _sock_default(sk)] for sk in n.inputs
                       if not sk.is_linked]])
    links = sorted([lk.from_node.name, lk.from_socket.identifier, lk.to_node.name,
                    lk.to_socket.identifier, bool(getattr(lk, "is_muted", False))]
                   for lk in tree.links)
    return hashlib.sha256(json.dumps([nodes, links], sort_keys=True, default=str)
                          .encode()).hexdigest()


def mesh_digest(ob):
    """sha256 of an object's evaluated mesh as baking sees it: positions, triangles and the
    render UV map (object space: procedural Object/Generated coordinates are covered)."""
    dg = bpy.context.evaluated_depsgraph_get()
    ev = ob.evaluated_get(dg)
    me = ev.to_mesh()
    try:
        me.calc_loop_triangles()
        h = hashlib.sha256()
        co = np.empty(len(me.vertices) * 3, np.float32)
        me.vertices.foreach_get("co", co)
        h.update(co.tobytes())
        tri = np.empty(len(me.loop_triangles) * 3, np.int32)
        me.loop_triangles.foreach_get("loops", tri)
        h.update(tri.tobytes())
        ri = _render_uv_index(me)
        if ri >= 0:
            uv = np.empty(len(me.loops) * 2, np.float32)
            me.uv_layers[ri].uv.foreach_get("vector", uv)
            h.update(me.uv_layers[ri].name.encode() + uv.tobytes())
        return h.hexdigest()
    finally:
        ev.to_mesh_clear()


def stored_bake(mat):
    """The ``materials.bake`` entry recorded on the material (custom property
    ``forma_bake``: key, graph and mesh digests, resolution, packed image per input)."""
    raw = mat.get("forma_bake")
    if not raw:
        return None
    try:
        e = json.loads(str(raw))
    except ValueError:
        return None
    return e if isinstance(e, dict) else None


# --------------------------------------------------------------------------------------
# Material graphs
# --------------------------------------------------------------------------------------

# Principled BSDF input -> (OpenPBR name, kind). kind: rgb | float.
PRINCIPLED = [
    ("Base Color", "base_color", "rgb"),
    ("Metallic", "base_metalness", "float"),
    ("Roughness", "specular_roughness", "float"),
    ("IOR", "specular_ior", "float"),
    ("Alpha", "opacity", "float"),
    ("Specular IOR Level", "specular_ior_level", "float"),
    ("Specular Tint", "specular_color", "rgb"),
    ("Coat Weight", "coat_weight", "float"),
    ("Coat Roughness", "coat_roughness", "float"),
    ("Coat IOR", "coat_ior", "float"),
    ("Coat Tint", "coat_color", "rgb"),
    ("Sheen Weight", "fuzz_weight", "float"),
    ("Sheen Roughness", "fuzz_roughness", "float"),
    ("Sheen Tint", "fuzz_color", "rgb"),
    ("Emission Color", "emission_color", "rgb"),
    ("Emission Strength", "emission_luminance", "float"),
]
# Inputs the renderer does not model yet: any non-default value is a coded approximation.
UNMODELLED = [
    ("Subsurface Weight", 0.0, "SUBSURFACE"), ("Transmission Weight", 0.0, "TRANSMISSION"),
    ("Anisotropic", 0.0, "ANISOTROPY"), ("Thin Film Thickness", 0.0, "THIN_FILM"),
    ("Diffuse Roughness", 0.0, "DIFFUSE_ROUGHNESS"),
]
# Inputs whose value depends on the view or the lighting: cannot be baked to a UV texture.
VIEW_DEPENDENT = {"FRESNEL", "LAYER_WEIGHT", "LIGHT_PATH", "AMBIENT_OCCLUSION", "BEVEL",
                  "CAMERA", "WIREFRAME", "PARTICLE_INFO", "HAIR_INFO", "LIGHT_FALLOFF",
                  "SCRIPT", "OBJECT_INFO", "POINT_INFO"}


def _val(sock, default=0.0):
    if sock is None:
        return default
    v = sock.default_value
    try:
        return [float(x) for x in v][:3]
    except TypeError:
        return float(v)


def _link(sock):
    if sock is None or not sock.is_linked:
        return None
    lk = sock.links[0]
    if not lk.is_valid or getattr(lk, "is_muted", False):
        return None
    return lk


def _upstream_types(node, seen=None):
    seen = set() if seen is None else seen
    if node.name in seen:
        return seen, set()
    seen.add(node.name)
    types = {node.type}
    for s in node.inputs:
        lk = _link(s)
        if lk is not None:
            _, t = _upstream_types(lk.from_node, seen)
            types |= t
    return seen, types


class _NotExact(Exception):
    def __init__(self, code):
        super().__init__(code)
        self.code = code


def _uv_source(sock):
    """UV map name ("" = the mesh's render UV map) and mapping (offset, scale, rotation) for
    an Image Texture Vector input."""
    xf = {"offset": [0.0, 0.0], "scale": [1.0, 1.0], "rotation": 0.0}
    lk = _link(sock)
    if lk is None:
        return "", xf
    n = lk.from_node
    if n.type == "MAPPING":
        if n.vector_type != "POINT":
            raise _NotExact("MAPPING_TYPE:" + n.vector_type)
        for s in ("Location", "Rotation", "Scale"):
            if _link(n.inputs.get(s)) is not None:
                raise _NotExact("MAPPING_LINKED")
        loc = _val(n.inputs.get("Location"), [0, 0, 0])
        rot = _val(n.inputs.get("Rotation"), [0, 0, 0])
        sc = _val(n.inputs.get("Scale"), [1, 1, 1])
        if abs(rot[0]) > 1e-7 or abs(rot[1]) > 1e-7:
            raise _NotExact("MAPPING_3D_ROTATION")
        xf = {"offset": loc[:2], "scale": sc[:2], "rotation": rot[2]}
        lk = _link(n.inputs.get("Vector"))
        if lk is None:
            # A Mapping node with an unlinked vector maps (0, 0, 0): a constant lookup.
            raise _NotExact("MAPPING_UNLINKED_VECTOR")
        n = lk.from_node
    if n.type == "UVMAP":
        return n.uv_map, xf
    if n.type == "TEX_COORD" and lk.from_socket.name == "UV":
        return "", xf
    raise _NotExact("TEXCOORD_" + n.type + ("_" + lk.from_socket.name.upper()
                                           if n.type == "TEX_COORD" else ""))


def _tex_ref(node, out_name, kind, images, codes):
    """A reference into an Image Texture node's output, or raise _NotExact."""
    if node.type != "TEX_IMAGE":
        raise _NotExact("NODE:" + node.type)
    if node.image is None:
        raise _NotExact("IMAGE_NONE")
    if node.projection != "FLAT":
        raise _NotExact("TEX_PROJECTION:" + node.projection)
    idx, code = images.add(node.image)
    if idx is None:
        raise _NotExact(code)
    img = images.entries[idx]
    codes.extend(img["codes"])
    uv, xf = _uv_source(node.inputs.get("Vector"))
    interp = node.interpolation
    if interp in ("Cubic", "Smart"):
        codes.append("TEX_INTERPOLATION_CUBIC")
        interp = "Linear"
    if out_name == "Alpha":
        channel = "A"
    elif kind == "rgb":
        channel = "RGB"
    else:
        # Colour into a float socket: Blender converts with the scene's luminance weights.
        channel = "R" if (img["grey"] or img["channels"] == 1) else "LUMINANCE"
    return dict(image=idx, uv_map=uv, channel=channel, extension=node.extension,
                interpolation=interp, mul=1.0, add=0.0, **xf)


def _input_chain(sock, kind, images, codes):
    """Principled input -> {"const": v} or {"tex": ref}; raise _NotExact otherwise."""
    lk = _link(sock)
    if lk is None:
        return {"const": _val(sock)}
    n, out = lk.from_node, lk.from_socket.name
    if n.type in ("SEPARATE_COLOR", "SEPRGB"):
        if n.type == "SEPARATE_COLOR" and n.mode != "RGB":
            raise _NotExact("SEPARATE_COLOR_MODE:" + n.mode)
        ch = {"Red": "R", "Green": "G", "Blue": "B", "R": "R", "G": "G", "B": "B"}[out]
        lk2 = _link(n.inputs[0])
        if lk2 is None:
            return {"const": _val(n.inputs[0], [0, 0, 0])["RGB".index(ch)]}
        ref = _tex_ref(lk2.from_node, lk2.from_socket.name, "rgb", images, codes)
        ref["channel"] = ch
        return {"tex": ref}
    return {"tex": _tex_ref(n, out, kind, images, codes)}


def _normal_chain(sock, images, codes):
    lk = _link(sock)
    if lk is None:
        return None
    n = lk.from_node
    if n.type != "NORMAL_MAP":
        raise _NotExact("NORMAL_NODE:" + n.type)
    if n.space != "TANGENT":
        raise _NotExact("NORMAL_MAP_SPACE:" + n.space)
    if _link(n.inputs.get("Strength")) is not None:
        raise _NotExact("NORMAL_STRENGTH_LINKED")
    if n.uv_map:
        # Tangents come from the render UV map only.
        codes.append("NORMAL_MAP_NAMED_UV")
    lk2 = _link(n.inputs.get("Color"))
    if lk2 is None:
        return None
    ref = _tex_ref(lk2.from_node, lk2.from_socket.name, "rgb", images, codes)
    img = images.entries[ref["image"]]
    if img["color_space"] == "srgb":
        codes.append("NORMAL_MAP_SRGB")
    return {"tex": ref, "strength": float(_val(n.inputs.get("Strength"), 1.0))}


def _output_surface(tree, kind):
    outs = [n for n in tree.nodes if n.type == kind]
    act = [n for n in outs if getattr(n, "is_active_output", False)] or outs
    act = sorted(act, key=lambda n: (getattr(n, "target", "ALL") not in ("ALL", "CYCLES"),
                                      n.name))
    if not act:
        return None
    lk = _link(act[0].inputs.get("Surface"))
    return None if lk is None else lk.from_node


def _baked_ref(baked, key, images):
    """Texture reference to the baked texture of input ``key``, or None."""
    if not baked or key not in baked.get("inputs", {}):
        return None
    e = baked["inputs"][key]
    img = bpy.data.images.get(e.get("image", ""))
    if img is None:
        return None
    idx, code = images.add(img)
    if idx is None:
        return None
    return dict(image=idx, uv_map=baked.get("uv_map", ""),
                channel="R" if e["channels"] == 1 else "RGB", extension="EXTEND",
                interpolation="Linear", mul=1.0, add=0.0, offset=[0.0, 0.0],
                scale=[1.0, 1.0], rotation=0.0)


def bake_entry_valid(mat, baked):
    """A bake index entry still describes ``mat``: same graph, object and mesh."""
    if not baked or mat.node_tree is None:
        return False
    if baked.get("graph") != graph_digest(mat.node_tree):
        return False
    ob = bpy.data.objects.get(baked.get("object", ""))
    if ob is None or ob.type != "MESH":
        return False
    return baked.get("mesh") == mesh_digest(ob)


def material_graph(mat, images, baked=None):
    """Classify one material and read its inputs.

    ``class``: ``pass_through`` (every input is a constant or a supported texture chain),
    ``bakeable`` (a Principled BSDF whose unsupported input chains are UV-space functions,
    so ``materials.bake`` can turn them into textures) or ``not_bakeable``. ``codes`` name
    every approximation; the renderer reports them as Estimated provenance."""
    out = {"name": mat.name, "class": "pass_through", "codes": [], "inputs": {},
           "normal": None, "thin_walled": False, "bake_inputs": []}
    tree = mat.node_tree
    if tree is None or not getattr(mat, "use_nodes", True):
        out["codes"].append("NO_NODES")
        return out
    sn = _output_surface(tree, "OUTPUT_MATERIAL")
    if sn is None:
        out["class"] = "not_bakeable"
        out["codes"].append("NO_SURFACE")
        return out
    if sn.type != "BSDF_PRINCIPLED":
        _, types = _upstream_types(sn)
        out["class"] = "not_bakeable"
        out["codes"].append("SURFACE_NODE:" + sn.type)
        out["node_types"] = sorted(types)
        return out
    codes = out["codes"]
    if baked is not None and not bake_entry_valid(mat, baked):
        codes.append("BAKE_STALE")
        baked = None
    if baked is not None:
        out["baked"] = {"bake_id": baked["key"], "resolution": int(baked["resolution"]),
                        "object": baked["object"]}
        codes.extend(baked.get("codes", []))
    mo = [n for n in tree.nodes if n.type == "OUTPUT_MATERIAL"]
    for n in mo[:1]:
        if _link(n.inputs.get("Displacement")) is not None:
            codes.append("NOT_BAKEABLE:DISPLACEMENT")
        if _link(n.inputs.get("Volume")) is not None:
            codes.append("NOT_BAKEABLE:VOLUME")
    for sock_name, key, kind in PRINCIPLED:
        sock = sn.inputs.get(sock_name)
        if sock is None:
            continue
        try:
            out["inputs"][key] = _input_chain(sock, kind, images, codes)
        except _NotExact as e:
            lk = _link(sock)
            _, types = _upstream_types(lk.from_node)
            view = sorted(types & VIEW_DEPENDENT)
            fallback = _val(sock)
            out["inputs"][key] = {"const": fallback, "unresolved": e.code}
            if view:
                codes.append(f"VIEW_DEPENDENT:{key}:{','.join(view)}")
                out["class"] = "not_bakeable"
            else:
                out["bake_inputs"].append(key)
                if out["class"] == "pass_through":
                    out["class"] = "bakeable"
                ref = _baked_ref(baked, key, images)
                if ref is not None:
                    out["inputs"][key] = {"tex": ref}
                    codes.append(f"BAKED:{key}@{int(baked['resolution'])}")
                else:
                    codes.append(f"GRAPH:{key}:{e.code}")
    try:
        out["normal"] = _normal_chain(sn.inputs.get("Normal"), images, codes)
    except _NotExact as e:
        out["bake_inputs"].append("normal")
        if out["class"] == "pass_through":
            out["class"] = "bakeable"
        ref = _baked_ref(baked, "normal", images)
        if ref is not None:
            out["normal"] = {"tex": ref, "strength": 1.0}
            codes.append(f"BAKED:normal@{int(baked['resolution'])}")
        else:
            codes.append("GRAPH:normal:" + e.code)
    # The renderer applies Cycles' bump shadowing term with bump map correction on (the
    # Blender default); a material that turns it off is approximated.
    cyc = getattr(mat, "cycles", None)
    if out.get("normal") and cyc is not None and not getattr(cyc, "use_bump_map_correction", True):
        codes.append("BUMP_MAP_CORRECTION_OFF")
    for sock_name, default, code in UNMODELLED:
        sock = sn.inputs.get(sock_name)
        if sock is None:
            continue
        if _link(sock) is not None or abs(float(_val(sock, default)) - default) > 1e-6:
            codes.append("UNMODELLED:" + code)
    for sock_name in ("Coat Normal", "Tangent"):
        if _link(sn.inputs.get(sock_name)) is not None:
            codes.append("UNMODELLED:" + sock_name.upper().replace(" ", "_"))
    tw = sn.inputs.get("Thin Wall") if hasattr(sn, "inputs") else None
    out["thin_walled"] = bool(_val(tw, 0.0)) if tw is not None else False
    out["distribution"] = getattr(sn, "distribution", "")
    out["subsurface_method"] = getattr(sn, "subsurface_method", "")
    if out["distribution"] not in ("MULTI_GGX", ""):
        codes.append("DISTRIBUTION:" + out["distribution"])
    return out


# --------------------------------------------------------------------------------------
# World
# --------------------------------------------------------------------------------------


def environment(sc, images):
    """World Background fed by an equirectangular Environment Texture, or None + code."""
    w = sc.world
    if w is None or w.node_tree is None or not getattr(w, "use_nodes", True):
        return None
    sn = _output_surface(w.node_tree, "OUTPUT_WORLD")
    if sn is None or sn.type != "BACKGROUND":
        return None
    lk = _link(sn.inputs.get("Color"))
    if lk is None:
        return None
    if _link(sn.inputs.get("Strength")) is not None:
        return {"codes": ["WORLD_STRENGTH_LINKED"]}
    n = lk.from_node
    if n.type != "TEX_ENVIRONMENT":
        return {"codes": ["WORLD_COLOR_NODE:" + n.type]}
    if n.image is None:
        return {"codes": ["IMAGE_NONE"]}
    if n.projection != "EQUIRECTANGULAR":
        return {"codes": ["ENV_PROJECTION:" + n.projection]}
    codes = []
    rot = [0.0, 0.0, 0.0]
    vlk = _link(n.inputs.get("Vector"))
    if vlk is not None:
        m = vlk.from_node
        if m.type == "MAPPING" and m.vector_type in ("POINT", "VECTOR"):
            if any(_link(m.inputs.get(s)) is not None for s in ("Location", "Rotation",
                                                                 "Scale")):
                return {"codes": ["MAPPING_LINKED"]}
            sc_ = _val(m.inputs.get("Scale"), [1, 1, 1])
            if any(abs(x - 1.0) > 1e-6 for x in sc_):
                codes.append("ENV_MAPPING_SCALE")
            rot = _val(m.inputs.get("Rotation"), [0, 0, 0])
            src = _link(m.inputs.get("Vector"))
            if src is None or src.from_node.type != "TEX_COORD" or \
                    src.from_socket.name != "Generated":
                return {"codes": ["ENV_VECTOR_SOURCE"]}
        elif m.type == "TEX_COORD" and vlk.from_socket.name == "Generated":
            pass
        else:
            return {"codes": ["ENV_VECTOR_NODE:" + m.type]}
    idx, code = images.add(n.image)
    if idx is None:
        return {"codes": [code]}
    interp = n.interpolation
    if interp in ("Cubic", "Smart"):
        codes.append("TEX_INTERPOLATION_CUBIC")
        interp = "Linear"
    strength = float(_val(sn.inputs.get("Strength"), 1.0))
    return {"image": idx, "strength": strength, "rotation": [float(x) for x in rot],
            "interpolation": interp, "codes": codes + images.entries[idx]["codes"]}


def section(sc, out_dir, materials):
    """The ``surface`` manifest section. ``materials``: bpy materials used by pulled objects."""
    images = ImageTable(out_dir)
    mats = {}
    for m in sorted(materials, key=lambda m: m.name):
        mats[m.name] = material_graph(m, images, stored_bake(m))
    env = environment(sc, images)
    return {"schema": SURFACE_SCHEMA, "render_hints": render_hints(sc),
            "materials": mats, "environment": env, "images": images.entries,
            "color_management": {"view_transform": sc.view_settings.view_transform,
                                 "look": sc.view_settings.look,
                                 "exposure": float(sc.view_settings.exposure),
                                 "gamma": float(sc.view_settings.gamma)},
            "units": {"rotation": "radians"}}

