# SPDX-License-Identifier: GPL-3.0-or-later
"""Device discovery. The real test runs on this GPU-less machine; every GPU backend path
is exercised only with a MOCKED device list (test names say so). No GPU code path has
run on real hardware here."""

import bpy

import fixtures as fx
from kh_testlib import MockPrefs, diff, snapshot
from forma_bridge import devices, fixes

_REAL = devices._prefs


def _with_mock(m):
    devices._prefs = lambda: m
    devices.reset_cache()


def _restore():
    devices._prefs = _REAL
    devices.reset_cache()


def test_real_machine_reports_cpu_and_no_gpu():
    fx.base_scene()
    r = devices.cmd_devices({})
    assert r["chosen"] == "CPU", r
    assert all(n in ("none", "unsupported_build") for _t, n in r["tried"]), r["tried"]
    assert [t for t, _ in r["tried"]] == ["OPTIX", "CUDA", "HIP", "ONEAPI", "METAL"]
    assert any(w["code"] == "NO_GPU_FOUND_RENDERING_ON_CPU" for w in r["warnings"])
    assert bpy.context.scene.cycles.device == "CPU"
    assert r["device_used"]["device"] == "CPU"
    assert r["probe"]["ok"], r["probe"]
    d = devices.discover()
    assert d["gpu_found"] is False and d["cpu"], d


def test_gpu_setting_without_gpu_is_reported_as_cpu():
    fx.base_scene()
    bpy.context.scene.cycles.device = "GPU"  # what a careless script would do
    u = devices.device_used(bpy.context.scene)
    assert u["device"] == "CPU" and "note" in u, u


def _mocked_backend(backend, others=()):
    fx.base_scene()
    m = MockPrefs(
        {backend: [f"Mock {backend} 0", f"Mock {backend} 1"], **{o: [f"Mock {o}"] for o in others}}
    )
    _with_mock(m)
    try:
        r = devices.select(probe=False)
        assert r["chosen"] == backend, r
        assert m.compute_device_type == backend
        on = sorted(d.name for d in m.devices if d.use)
        assert on == [f"Mock {backend} 0", f"Mock {backend} 1"], on  # exactly the set
        sc = bpy.context.scene
        assert sc.cycles.device == "GPU" and sc.cycles.denoising_use_gpu is True
        assert devices.device_used(sc)["device"] == backend
        return m
    finally:
        _restore()


def test_mocked_optix_preferred_over_cuda():
    _mocked_backend("OPTIX", others=("CUDA",))


def test_mocked_cuda():
    _mocked_backend("CUDA")


def test_mocked_hip():
    _mocked_backend("HIP")


def test_mocked_oneapi():
    _mocked_backend("ONEAPI")


def test_mocked_metal():
    _mocked_backend("METAL")


def test_mocked_order_cuda_before_hip():
    fx.base_scene()
    m = MockPrefs({"HIP": ["Mock HIP"], "CUDA": ["Mock CUDA"]})
    _with_mock(m)
    try:
        assert devices.select(probe=False)["chosen"] == "CUDA"
    finally:
        _restore()


def test_mocked_prefer_gpu_index_cpu_mix():
    fx.base_scene()
    m = MockPrefs({"OPTIX": ["Mock A", "Mock B"], "HIP": ["Mock H"]})
    _with_mock(m)
    try:
        r = devices.select(prefer="HIP", probe=False)
        assert r["chosen"] == "HIP" and [d.name for d in m.devices if d.use] == ["Mock H"]
        r = devices.select(gpu_index=1, allow_cpu_mix=True, probe=False)
        assert r["chosen"] == "OPTIX"
        assert sorted(d.name for d in m.devices if d.use) == ["Mock B", "Mock CPU"]
    finally:
        _restore()


def test_mocked_unsupported_build_falls_through():
    fx.base_scene()
    m = MockPrefs({"HIP": ["Mock H"]}, unsupported=("OPTIX", "CUDA"))
    _with_mock(m)
    try:
        r = devices.select(probe=False)
        assert ["OPTIX", "unsupported_build"] in r["tried"] and r["chosen"] == "HIP", r
    finally:
        _restore()


def test_mocked_select_is_revertible():
    fx.base_scene()
    before = snapshot()
    m = MockPrefs({"OPTIX": ["Mock A"]})
    _with_mock(m)
    try:
        r = devices.cmd_devices({"probe": False})
        assert r["push_id"] and bpy.context.scene.cycles.device == "GPU"
        fixes.cmd_revert({"push_id": r["push_id"]})
        d = diff(before, snapshot())
        assert not d, d
    finally:
        _restore()


def test_probe_render_does_not_leave_data():
    fx.base_scene()
    n_sc, n_ob = len(bpy.data.scenes), len(bpy.data.objects)
    p = devices.probe_render(bpy.context.scene)
    assert p["ok"] and p["seconds"] >= 0, p
    assert len(bpy.data.scenes) == n_sc and len(bpy.data.objects) == n_ob
