# SPDX-License-Identifier: GPL-3.0-or-later
"""Presets: applying then reading back matches the table; applying twice is a no-op;
revert is exact."""

import bpy

import fixtures as fx
from kh_testlib import diff, snapshot
from forma_bridge import fixes, presets


def _check(name):
    fx.base_scene()
    sc = bpy.context.scene
    sc.render.resolution_percentage = 77
    sc.render.use_simplify = name in ("final_cycles", "final_eevee")
    sc.view_settings.view_transform = "Standard"
    before = snapshot()
    r = presets.cmd_preset({"name": name})
    assert r["push_id"] and r["changed"], r
    back = presets.read_back(name)
    assert back == [], back
    for path in r["skipped"]:
        assert path.startswith(("cycles.texture_resolution", "eevee.")), r["skipped"]
    r2 = presets.cmd_preset({"name": name})
    assert r2["push_id"] is None and r2["changed"] == [], r2
    fixes.cmd_revert({"push_id": r["push_id"]})
    d = diff(before, snapshot())
    assert not d, d[:6]
    return r


def test_preset_proof():
    r = _check("proof")
    sc = bpy.context.scene
    whats = {c["what"].split(".", 1)[1]: c["new"] for c in r["changed"]}
    assert sc.render.engine == "CYCLES"  # no GPU here -> Cycles low-spp proof
    assert "render.engine" not in whats  # base scene is already Cycles
    assert whats["render.resolution_percentage"] == 33
    assert whats["cycles.samples"] == 16
    assert sc.render.resolution_x * 33 // 100 <= presets.PROOF_MAX_WIDTH


def test_preset_preview():
    r = _check("preview")
    whats = {c["what"].split(".", 1)[1]: c["new"] for c in r["changed"]}
    assert whats["render.resolution_percentage"] == 50


def test_preset_final_cycles():
    r = _check("final_cycles")
    whats = {c["what"].split(".", 1)[1]: c["new"] for c in r["changed"]}
    assert (
        whats["cycles.adaptive_threshold"] == 0.019999999552965164
        or abs(whats["cycles.adaptive_threshold"] - 0.02) < 1e-6
    )
    assert whats["render.resolution_percentage"] == 100
    assert whats["render.use_simplify"] is False
    assert whats["view_settings.view_transform"] == "AgX"
    sc = bpy.context.scene
    assert sc.cycles.denoising_use_gpu is False  # no GPU here: honest setting


def test_preset_final_eevee():
    r = _check("final_eevee")
    whats = {c["what"].split(".", 1)[1]: c["new"] for c in r["changed"]}
    assert whats["render.engine"] == presets.eevee_id()
    assert any(w["code"] == "HEADLESS_EEVEE_SOFTWARE" for w in r.get("warnings", [])), r


def test_unknown_preset_errors():
    fx.base_scene()
    try:
        presets.cmd_preset({"name": "ultra"})
    except fixes.KnowhowError as e:
        assert e.code == "UNKNOWN_PRESET"
    else:
        raise AssertionError("expected error")
