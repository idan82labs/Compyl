# SPDX-License-Identifier: GPL-3.0-or-later
"""Render-free shot checks (R5 §3.2)."""

import math

import bpy
import numpy as np
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Vector

import fixtures as fx
from forma_bridge import shotcheck


def _issues(r):
    return sorted(i["id"] for i in r["issues"])


def check(**kw):
    a = {"subject": "hero"}
    a.update(kw)
    return shotcheck.cmd_shot_check(a)


def test_projection_matches_world_to_camera_view():
    fx.base_scene()
    sc = bpy.context.scene
    cam = sc.camera
    rng = np.random.default_rng(3)
    pts = rng.uniform([-3, -3, 0], [3, 3, 3], size=(200, 3))
    cases = [
        ("AUTO", 0, 0, (640, 360), "PERSP"),
        ("HORIZONTAL", 0.1, -0.05, (640, 360), "PERSP"),
        ("VERTICAL", -0.1, 0.2, (360, 640), "PERSP"),
        ("AUTO", 0, 0, (360, 640), "PERSP"),
        ("AUTO", 0.05, 0.05, (640, 480), "ORTHO"),
    ]
    worst = 0.0
    for fit, sx, sy, res, typ in cases:
        cam.data.sensor_fit, cam.data.shift_x, cam.data.shift_y, cam.data.type = fit, sx, sy, typ
        sc.render.resolution_x, sc.render.resolution_y = res
        dg = bpy.context.evaluated_depsgraph_get()
        ours = shotcheck.project(
            pts, np.array(cam.matrix_world), shotcheck._projection(cam, dg, sc)
        )
        ref = np.array([list(world_to_camera_view(sc, cam, Vector(p))) for p in pts])
        front = ref[:, 2] > 0.2
        err = np.abs(ours[front, :2] - ref[front, :2]).max() * max(res)
        worst = max(worst, err)
        assert np.allclose(ours[front, 2], ref[front, 2], atol=1e-6)
    assert worst < 0.01, f"max px error {worst}"


def test_good_shot_is_clean():
    fx.base_scene()
    r = check()
    assert _issues(r) == [], r["issues"]
    s = r["summary"]
    assert s["in_frame_min"] == 1.0 and s["occlusion_max"] == 0.0 and s["size_class"] == "wide"


def test_occluder_measured():
    fx.base_scene()
    fx.box("wall", (4, 0.2, 3), (0, -3.5, 1.5))
    r = check()
    assert r["summary"]["occlusion_max"] > 0.9
    assert "SUBJECT_OCCLUDED" in _issues(r)


def test_partial_occluder_fraction():
    fx.base_scene()
    fx.box("low_wall", (4, 0.2, 0.9), (0, -3.5, 0.45))  # hides legs only
    occ = check()["summary"]["occlusion_max"]
    assert 0.2 < occ < 0.8, occ


def test_out_of_frame_and_cropped():
    fx.base_scene()
    fx.look_at(bpy.context.scene.camera, (2.5, 0, 0.9))  # subject across the left edge
    r = check()
    assert r["summary"]["in_frame_min"] < 0.95
    fx.look_at(bpy.context.scene.camera, (12, 0, 0.9))
    assert "SUBJECT_CENTRE_OUT" in _issues(check())


def test_near_clip_slicing_and_far_clip():
    fx.base_scene()
    bpy.context.scene.camera.data.clip_start = 6.95
    assert "NEAR_CLIP_SLICES_SUBJECT" in _issues(check())
    fx.base_scene()
    bpy.context.scene.camera.data.clip_end = 6.5
    assert "FAR_CLIP_CUTS_SUBJECT" in _issues(check())


def test_camera_inside_geometry():
    fx.base_scene()
    fx.box("pillar", (1, 1, 3), (0, -7, 1.5))  # encloses the camera
    r = check()
    assert "CAM_INSIDE_GEOMETRY" in _issues(r), r["issues"]


def test_focus_and_coc():
    fx.base_scene()
    cd = bpy.context.scene.camera.data
    cd.dof.use_dof, cd.dof.aperture_fstop = True, 1.4
    cd.dof.focus_distance = 25.0
    r = check()
    assert "FOCUS_OFF_SUBJECT" in _issues(r) and r["summary"]["coc_px_max"] > 2
    cd.dof.focus_distance = 7.0
    r = check()
    assert "FOCUS_OFF_SUBJECT" not in _issues(r), r["summary"]
    # thin-lens value check against a hand computation
    f, N, s, d = 0.05, 1.4, 25.0, 7.0
    coc = (f / N) * f * abs(s - d) / (d * (s - f))
    px = coc / 0.036 * 640
    cd.dof.focus_distance = 25.0
    got = shotcheck.coc_px(cd, bpy.context.scene, d, 25.0)
    assert abs(got - px) < 1e-6 * px


def test_horizon_roll():
    fx.base_scene()
    cam = bpy.context.scene.camera
    cam.rotation_euler[1] += math.radians(4)
    r = check()
    assert "HORIZON_ROLL" in _issues(r) and abs(r["summary"]["roll_deg"]) > 3


def test_screen_speed_with_motion_blur_off():
    fx.base_scene(walking=True)
    rig = bpy.data.objects["hero"]
    rig.animation_data.action = None
    for f, x in ((1, -3.0), (5, 3.0)):
        rig.location = (x, 0, 0)
        rig.keyframe_insert("location", frame=f)
    r = check(frames="1-5")
    assert "SCREEN_SPEED" in _issues(r), r["issues"]
    bpy.context.scene.render.use_motion_blur = True
    r = check(frames="1-5")
    assert "SCREEN_SPEED" not in _issues(r) and "MOTION_BLUR_LONG" in _issues(r)


def test_frames_spec():
    fx.base_scene()
    sc = bpy.context.scene
    assert shotcheck.frames_from_spec(sc, "1-9x4") == [1, 5, 9]
    assert shotcheck.frames_from_spec(sc, "3,7,10-12") == [3, 7, 10, 11, 12]
    assert len(shotcheck.frames_from_spec(sc, "auto", cap=10)) == 10


def test_subject_kinds():
    fx.base_scene()
    s = shotcheck.Subject("hero")
    assert s.armature is not None and "hero_body" in s.names
    s = shotcheck.Subject("crate")
    assert s.armature is None and s.names == {"crate"}
    c = bpy.data.collections.new("props")
    bpy.context.scene.collection.children.link(c)
    c.objects.link(bpy.data.objects["crate"])
    s = shotcheck.Subject("collection:props")
    assert s.names == {"crate"}
    try:
        shotcheck.Subject("nobody")
    except Exception as e:
        assert getattr(e, "code", "") == "SUBJECT_NOT_FOUND"
    else:
        raise AssertionError
    assert shotcheck.auto_subject(bpy.context.scene) == "hero"
