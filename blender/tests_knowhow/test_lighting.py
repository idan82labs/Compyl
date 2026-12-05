# SPDX-License-Identifier: GPL-3.0-or-later
"""Lighting rigs: placement relative to subject and camera, revert, user lights kept."""

import math

import bpy

import fixtures as fx
from kh_testlib import diff, snapshot
from forma_bridge import fixes, lighting


def _apply(rig, **kw):
    a = {"rig": rig, "subject": "hero"}
    a.update(kw)
    return lighting.apply_rig(a)


def test_three_point_layout_and_revert():
    fx.base_scene()
    before = snapshot()
    r = _apply("three_point")
    names = sorted(l_["name"] for l_ in r["lights"])
    assert names == ["FORMA_fill", "FORMA_key", "FORMA_rim"], names
    coll = bpy.data.collections["FORMA_lights"]
    assert {o.name for o in coll.objects} == set(names)
    H = r["subject_height_m"]
    key = bpy.data.objects["FORMA_key"]
    tgt = (0.0, 0.0, 0.6 * H)
    d = math.dist(key.location, tgt)
    assert abs(d - 2 * H) < 0.05 * H, d
    assert abs(key.data.size - 0.5 * H) < 1e-3
    fill, rim = bpy.data.objects["FORMA_fill"].data, bpy.data.objects["FORMA_rim"].data
    # irradiance ratios: energy / distance^2
    k = key.data.energy / d**2
    f = fill.energy / math.dist(bpy.data.objects["FORMA_fill"].location, tgt) ** 2
    assert abs(f / k - 0.4) < 0.02
    rr = rim.energy / math.dist(bpy.data.objects["FORMA_rim"].location, tgt) ** 2
    assert abs(rr / k - 0.75) < 0.02
    # key sits 45 deg from the camera direction, camera at -Y
    cam = bpy.context.scene.camera.location
    a_cam = math.atan2(cam.y, cam.x)
    a_key = math.atan2(key.location.y, key.location.x)
    off = (math.degrees(a_key - a_cam) + 180) % 360 - 180
    assert abs(off - 45) < 2, off
    assert bpy.data.objects["Sun"].hide_render is False  # user light untouched
    fixes.cmd_revert({"push_id": r["push_id"]})
    dd = diff(before, snapshot())
    assert not dd, dd[:5]


def test_hide_user_lights_recorded():
    fx.base_scene()
    before = snapshot()
    r = _apply("studio_soft", user_lights="hide")
    assert r["hidden_user_lights"] == ["Sun"] and bpy.data.objects["Sun"].hide_render
    assert len(r["lights"]) == 3
    fixes.cmd_revert({"push_id": r["push_id"]})
    assert not diff(before, snapshot())
    assert "Sun" in bpy.data.objects  # never deleted


def test_overcast_and_keep():
    fx.base_scene()
    r = _apply("overcast")
    assert [l_["type"] for l_ in r["lights"]] == ["SUN"]
    assert 1.0 <= r["lights"][0]["energy"] <= 3.0  # R7 range for overcast
    before = snapshot()
    k = _apply("keep")
    assert k["push_id"] is None and not diff(before, snapshot())


def test_replace_previous_rig():
    fx.base_scene()
    r1 = _apply("three_point")
    r2 = _apply("studio_soft")
    assert r2["replaced"] == r1["push_id"]
    assert sum(1 for c in bpy.data.collections if c.name.startswith("FORMA_lights")) == 1


def test_shadow_catcher_when_transparent():
    fx.base_scene()
    bpy.context.scene.render.film_transparent = True
    _apply("three_point")
    sc_ob = bpy.data.objects["FORMA_shadow_catcher"]
    assert sc_ob.is_shadow_catcher
