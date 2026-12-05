# SPDX-License-Identifier: GPL-3.0-or-later
"""Cycles render-device discovery and selection (R7 §9.1), background-safe.

Under ``--factory-startup`` (and in the ``bpy`` module) user preferences are not loaded,
so no GPU is enabled even on a machine that has one: Cycles silently renders on the CPU.
This module discovers devices in the order OPTIX -> CUDA -> HIP -> ONEAPI -> METAL -> CPU,
enables exactly the chosen set, sets ``scene.cycles.device`` and, when a GPU was chosen,
confirms with a tiny timed test render in a throw-away scene. Preferences are never saved.

Command: ``render.devices {prefer?, gpu_index?, allow_cpu_mix?, probe?}``.
"""

import os
import tempfile
import time

import bpy

GPU_ORDER = ("OPTIX", "CUDA", "HIP", "ONEAPI", "METAL")
# Strings Cycles prints when a GPU device could not be used (scanned in probe output).
_FAIL_MARKERS = (
    "cuda error",
    "optix error",
    "hip error",
    "oneapi error",
    "metal error",
    "failed to create",
    "out of memory",
    "falling back",
    "fallback to cpu",
    "no compatible",
    "kernel compilation failed",
    "device not found",
)

_STATE = {"report": None}


# --------------------------------------------------------------------------------------
# compat helpers (version-dependent access; move to compat.py at merge)
# --------------------------------------------------------------------------------------


def _prefs():
    """Cycles add-on preferences or None. Tests replace this to mock device lists."""
    try:
        return bpy.context.preferences.addons["cycles"].preferences
    except (KeyError, AttributeError):
        return None


def _refresh(cp):
    try:
        cp.refresh_devices()  # 3.x+
    except AttributeError:
        try:
            cp.get_devices()  # older form
        except Exception:
            pass


def _devices_of_type(cp, t):
    """Device list for one backend; raises ValueError/TypeError if the build lacks it."""
    return [d for d in cp.get_devices_for_type(t) if d.type == t]


def _has_active_device(cp):
    fn = getattr(cp, "has_active_device", None)
    try:
        return bool(fn()) if fn else None
    except Exception:
        return None


def _set_denoise_gpu(push, sc, value):
    if hasattr(sc.cycles, "denoising_use_gpu"):  # 4.1+
        if push is not None:
            push.set(sc, "cycles.denoising_use_gpu", value)
        else:
            sc.cycles.denoising_use_gpu = value


def _set_scene_device(push, sc, value):
    if push is not None:
        push.set(sc, "cycles.device", value)
    else:
        sc.cycles.device = value


def _set_prefs(push, cp, attr, value):
    if push is not None and cp is _prefs_real():
        push.prefs_set(attr, value)
    else:
        setattr(cp, attr, value)


def _set_use(push, cp, d, use):
    if push is not None and cp is _prefs_real():
        push.prefs_device_use(d, use)
    else:
        d.use = use


def _prefs_real():
    try:
        return bpy.context.preferences.addons["cycles"].preferences
    except (KeyError, AttributeError):
        return None


# --------------------------------------------------------------------------------------
# Discovery and selection
# --------------------------------------------------------------------------------------


def discover(cp=None):
    """List devices per backend without changing anything."""
    cp = cp if cp is not None else _prefs()
    rep = {"tried": [], "available": {}, "cpu": []}
    if cp is None:
        rep["error"] = "CYCLES_UNAVAILABLE"
        return rep
    _refresh(cp)
    for t in GPU_ORDER:
        try:
            devs = _devices_of_type(cp, t)
        except (ValueError, TypeError):
            rep["tried"].append([t, "unsupported_build"])
            continue
        rep["tried"].append([t, len(devs)])
        if devs:
            rep["available"][t] = [d.name for d in devs]
    try:
        rep["cpu"] = [d.name for d in _devices_of_type(cp, "CPU")]
    except (ValueError, TypeError):
        pass
    rep["gpu_found"] = bool(rep["available"])
    return rep


def select(
    prefer=None, gpu_index=None, allow_cpu_mix=False, push=None, scenes=None, probe=True, cp=None
):
    """Choose and enable a device set. Returns the report (also cached for preflight)."""
    cp = cp if cp is not None else _prefs()
    scenes = list(scenes) if scenes is not None else list(bpy.data.scenes)
    rep = {"tried": [], "chosen": "CPU", "devices": [], "confidence": 1.0, "warnings": []}
    if cp is None:
        rep.update(chosen="NONE", confidence=0.0)
        rep["warnings"].append({"code": "CYCLES_UNAVAILABLE", "msg": "Cycles add-on missing"})
        _STATE["report"] = rep
        return rep
    _refresh(cp)
    order = ([prefer] if prefer in GPU_ORDER else []) + [x for x in GPU_ORDER if x != prefer]
    for t in order:
        try:
            devs = _devices_of_type(cp, t)
        except (ValueError, TypeError):
            rep["tried"].append([t, "unsupported_build"])
            continue
        if not devs:
            rep["tried"].append([t, "none"])
            continue
        rep["tried"].append([t, len(devs)])
        _set_prefs(push, cp, "compute_device_type", t)
        chosen = [devs[gpu_index]] if gpu_index is not None and 0 <= gpu_index < len(devs) else devs
        chosen_ids = {id(d) for d in chosen}
        names = {(d.name, d.type) for d in chosen}
        for d in list(cp.devices):
            on = (
                (d.name, d.type) in names
                or id(d) in chosen_ids
                or (allow_cpu_mix and d.type == "CPU")
            )
            _set_use(push, cp, d, on)
        for sc in scenes:
            _set_scene_device(push, sc, "GPU")
            _set_denoise_gpu(push, sc, True)
        rep.update(chosen=t, devices=[d.name for d in chosen], confidence=0.9)
        if probe:
            rep["probe"] = probe_render(scenes[0] if scenes else None)
            if rep["probe"].get("ok") and not rep["probe"].get("suspect"):
                rep["confidence"] = 1.0
            else:
                rep["confidence"] = 0.3
                rep["warnings"].append(
                    {
                        "code": "GPU_PROBE_SUSPECT",
                        "msg": "GPU test render failed or hinted CPU fallback",
                    }
                )
        _STATE["report"] = rep
        return rep
    for sc in scenes:
        _set_scene_device(push, sc, "CPU")
    try:
        rep["devices"] = [d.name for d in _devices_of_type(cp, "CPU")]
    except (ValueError, TypeError):
        rep["devices"] = []
    rep["warnings"].append(
        {
            "code": "NO_GPU_FOUND_RENDERING_ON_CPU",
            "msg": "no GPU device found; Cycles renders on CPU",
        }
    )
    if probe:
        rep["probe"] = probe_render(scenes[0] if scenes else None)
    _STATE["report"] = rep
    return rep


def last_report(cp=None, refresh=False):
    """Cached discovery for preflight (does not change any setting)."""
    if refresh or _STATE.get("discovery") is None or cp is not None:
        d = discover(cp)
        if cp is None:
            _STATE["discovery"] = d
        return d
    return _STATE["discovery"]


def reset_cache():
    _STATE["report"] = None
    _STATE["discovery"] = None


class _CaptureFds:
    """Capture C-level stdout/stderr (Cycles logs) into a temp file."""

    def __enter__(self):
        self.tmp = tempfile.TemporaryFile(mode="w+b")
        self.saved = [os.dup(1), os.dup(2)]
        for fd in (1, 2):
            try:
                os.fsync(fd)
            except OSError:
                pass
        os.dup2(self.tmp.fileno(), 1)
        os.dup2(self.tmp.fileno(), 2)
        return self

    def __exit__(self, *exc):
        os.dup2(self.saved[0], 1)
        os.dup2(self.saved[1], 2)
        for fd in self.saved:
            os.close(fd)
        self.tmp.seek(0)
        self.text = self.tmp.read().decode("utf-8", "replace")
        self.tmp.close()
        return False


def probe_render(like_scene=None, size=64):
    """Render a 64x64, 1-sample Cycles frame of a tiny throw-away scene using the device
    settings of ``like_scene``; report timing and any failure text Cycles printed."""
    src = like_scene or bpy.context.scene
    sc = bpy.data.scenes.new("FORMA_device_probe")
    made = []
    out = {"ok": False}
    try:
        sc.render.engine = "CYCLES"
        sc.cycles.device = src.cycles.device
        sc.cycles.samples = 1
        sc.cycles.use_denoising = False
        sc.render.resolution_x = sc.render.resolution_y = size
        sc.render.resolution_percentage = 100
        me = bpy.data.meshes.new("FORMA_probe_mesh")
        me.from_pydata([(-1, -1, 0), (1, -1, 0), (1, 1, 0), (-1, 1, 0)], [], [(0, 1, 2, 3)])
        ob = bpy.data.objects.new("FORMA_probe_plane", me)
        cd = bpy.data.cameras.new("FORMA_probe_cam")
        co = bpy.data.objects.new("FORMA_probe_cam", cd)
        co.location = (0, 0, 3)
        made += [ob, co, me, cd]
        sc.collection.objects.link(ob)
        sc.collection.objects.link(co)
        sc.camera = co
        fd, png = tempfile.mkstemp(suffix=".png", prefix="forma_probe_")
        os.close(fd)
        os.remove(png)
        sc.render.filepath = png
        sc.render.image_settings.file_format = "PNG"
        t0 = time.perf_counter()
        with _CaptureFds() as cap:
            bpy.ops.render.render(scene=sc.name, write_still=True)
        out["seconds"] = round(time.perf_counter() - t0, 3)
        out["image_ok"] = os.path.exists(png) and os.path.getsize(png) > 0
        if os.path.exists(png):
            os.remove(png)
        low = cap.text.lower()
        hits = sorted({m for m in _FAIL_MARKERS if m in low})
        out["ok"] = bool(out["image_ok"])
        out["device_setting"] = sc.cycles.device
        out["suspect"] = bool(hits) and sc.cycles.device == "GPU"
        if hits:
            out["log_markers"] = hits
        cp = _prefs()
        if cp is not None and sc.cycles.device == "GPU":
            out["has_active_device"] = _has_active_device(cp)
            if out["has_active_device"] is False:
                out["suspect"] = True
    except Exception as e:  # report, never crash the worker
        out["error"] = f"{type(e).__name__}: {str(e)[:120]}"
    finally:
        for idb in made:
            for coll in (bpy.data.objects, bpy.data.meshes, bpy.data.cameras):
                if idb.name in coll and coll[idb.name] == idb:
                    coll.remove(idb)
                    break
        bpy.data.scenes.remove(sc)
    return out


def device_used(scene):
    """Truthful description of what a render of ``scene`` will use right now."""
    eng = scene.render.engine
    if eng != "CYCLES":
        gl = gpu_backend_info()
        return {
            "engine": eng,
            "device": "GPU-backend",
            "renderer": gl.get("renderer"),
            "software": gl.get("software"),
        }
    cp = _prefs()
    if scene.cycles.device == "GPU" and cp is not None:
        t = getattr(cp, "compute_device_type", "NONE")
        used = [d.name for d in cp.devices if d.use and d.type == t]
        if t != "NONE" and used:
            return {"engine": eng, "device": t, "names": used}
        return {"engine": eng, "device": "CPU", "note": "GPU set but no GPU device enabled"}
    try:
        cpu = [d.name for d in cp.get_devices_for_type("CPU")] if cp else []
    except (ValueError, TypeError):
        cpu = []
    return {"engine": eng, "device": "CPU", "names": cpu}


def gpu_backend_info():
    """Name of the GPU backend used by EEVEE/Workbench; flags software rasterisers."""
    if "gl" in _STATE:
        return _STATE["gl"]
    info = {}
    try:
        import gpu

        if hasattr(gpu, "init"):  # 5.2+: initialise the GPU module in background
            try:
                gpu.init()
            except Exception:
                pass
        info["renderer"] = gpu.platform.renderer_get()
        info["vendor"] = gpu.platform.vendor_get()
        try:
            info["backend"] = gpu.platform.backend_type_get()
        except Exception:
            pass
    except Exception as e:
        info["error"] = type(e).__name__
    r = (info.get("renderer") or "").lower()
    info["software"] = any(
        k in r for k in ("llvmpipe", "softpipe", "swiftshader", "lavapipe", "software")
    )
    _STATE["gl"] = info
    return info


def cmd_devices(args):
    from .fixes import Push

    push = Push("devices")
    rep = select(
        prefer=args.get("prefer"),
        gpu_index=args.get("gpu_index"),
        allow_cpu_mix=bool(args.get("allow_cpu_mix", False)),
        push=push,
        probe=bool(args.get("probe", True)),
    )
    rep["push_id"] = push.commit()
    rep["changes"] = push.changes
    rep["device_used"] = device_used(bpy.context.scene)
    return rep


COMMANDS = {"render.devices": cmd_devices}
