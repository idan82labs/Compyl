# SPDX-License-Identifier: GPL-3.0-or-later
"""Small helpers for the know-how tests: settings snapshots for exact-revert checks and a
mocked Cycles preferences object (clearly labelled: no real GPU is involved)."""

import bpy

SCRATCH = "/tmp/claude-0/s/929233847937/scratchpad/work/knowhow"


def _props(struct, prefix, out, depth=0):
    for p in struct.bl_rna.properties:
        k = p.identifier
        if k in ("rna_type",) or p.type == "COLLECTION":
            continue
        try:
            v = getattr(struct, k)
        except Exception:
            continue
        if p.type == "POINTER":
            if isinstance(v, bpy.types.ID):
                out[prefix + k] = ("ID", v.name)
            elif v is None:
                out[prefix + k] = None
            elif depth < 2 and k in (
                "image_settings",
                "dof",
                "view_settings",
                "display_settings",
                "cycles",
                "eevee",
                "render",
                "unit_settings",
            ):
                _props(v, prefix + k + ".", out, depth + 1)
            continue
        try:
            out[prefix + k] = tuple(v) if hasattr(v, "__len__") and not isinstance(v, str) else v
        except TypeError:
            out[prefix + k] = str(v)


def snapshot():
    """Every scalar RNA setting the know-how code may touch, plus datablock inventories."""
    sc = bpy.context.scene
    out = {}
    _props(sc, "scene.", out)
    for o in sc.objects:
        for k in ("location", "rotation_euler", "scale", "hide_render"):
            out[f"ob.{o.name}.{k}"] = tuple(getattr(o, k)) if k != "hide_render" else o.hide_render
        if o.type == "CAMERA":
            _props(o.data, f"cam.{o.name}.", out)
        if o.type == "ARMATURE":
            out[f"arm.{o.name}.pose_position"] = o.data.pose_position
            for pb in o.pose.bones:
                out[f"arm.{o.name}.{pb.name}.rotation_mode"] = pb.rotation_mode
        if o.type == "LIGHT":
            out[f"light.{o.name}.energy"] = o.data.energy
    for coll in ("objects", "cameras", "lights", "worlds", "collections", "actions", "meshes"):
        out[f"inv.{coll}"] = tuple(sorted(i.name for i in getattr(bpy.data, coll)))
    for img in bpy.data.images:
        if img.type in ("RENDER_RESULT", "COMPOSITING"):
            continue  # created by any render; not user data
        out[f"img.{img.name}.filepath"] = img.filepath
    for mat in bpy.data.materials:
        for a in ("use_raytrace_refraction",):
            if hasattr(mat, a):
                out[f"mat.{mat.name}.{a}"] = getattr(mat, a)
    cp = bpy.context.preferences.addons["cycles"].preferences
    out["prefs.compute_device_type"] = cp.compute_device_type
    out.pop("scene.forma_knowhow_pushes", None)
    out.pop("scene.forma_last_proof", None)
    return out


def diff(a, b):
    keys = sorted(set(a) | set(b))
    out = []
    for k in keys:
        va, vb = a.get(k, "<missing>"), b.get(k, "<missing>")
        if va != vb:
            if isinstance(va, float) and isinstance(vb, float) and abs(va - vb) < 1e-9:
                continue
            out.append((k, va, vb))
    return out


# ---------------------------------------------------------------- mocked devices -------
class MockDevice:
    def __init__(self, name, type_, id_=None):
        self.name, self.type, self.id, self.use = name, type_, id_ or f"{type_}_{name}", False


class MockPrefs:
    """Stands in for ``addons['cycles'].preferences``. MOCKED: no hardware involved."""

    def __init__(self, backends, unsupported=()):
        self.compute_device_type = "NONE"
        self.unsupported = set(unsupported)
        self.devices = [MockDevice("Mock CPU", "CPU")]
        for t, names in backends.items():
            for n in names:
                self.devices.append(MockDevice(n, t))
        self.refreshed = 0

    def refresh_devices(self):
        self.refreshed += 1

    def get_devices_for_type(self, t):
        if t in self.unsupported:
            raise ValueError(f"{t} not in this build")
        return [d for d in self.devices if d.type == t]

    def has_active_device(self):
        return any(d.use and d.type == self.compute_device_type for d in self.devices)


def ids(issues):
    return sorted({i["id"] for i in issues})
