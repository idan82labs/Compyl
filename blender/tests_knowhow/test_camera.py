# SPDX-License-Identifier: GPL-3.0-or-later
"""Auto-framing. Framing is measured independently of the solver: Blender's own
``world_to_camera_view`` on every evaluated body vertex, per frame."""

import bpy
import numpy as np
from bpy_extras.object_utils import world_to_camera_view

import fixtures as fx
from kh_testlib import diff, snapshot
from forma_bridge import camera, fixes, shotcheck

CONV = {"wide": 0.50, "full": 0.85, "medium": 0.85, "close": 0.85, "ecu": 0.85}


def _verts_world(ob):
    dg = bpy.context.evaluated_depsgraph_get()
    ev = ob.evaluated_get(dg)
    me = ev.to_mesh()
    pts = [ev.matrix_world @ v.co for v in me.vertices]
    ev.to_mesh_clear()
    return pts


def _measure(frame, size):
    """Projected (top of head) - (cut level) as a share of frame height, Blender's own
    projection; plus the share of body vertices inside the frame."""
    sc = bpy.context.scene
    sc.frame_set(frame)
    cam = sc.camera
    body = bpy.data.objects["hero_body"]
    pts = _verts_world(body)
    scr = np.array([list(world_to_camera_view(sc, cam, p)) for p in pts])
    zs = np.array([p.z for p in pts])
    top, bot = zs.max(), zs.min()
    H = top - bot
    rig = bpy.data.objects["hero"]
    lv = {
        "hips": (top - (rig.matrix_world @ rig.pose.bones["pelvis"].head).z) / H,
        "shoulders": (top - (rig.matrix_world @ rig.pose.bones["upper_arm.L"].head).z) / H,
        "chin": (top - (rig.matrix_world @ rig.pose.bones["head"].head).z) / H,
    }
    cut = {
        "wide": 1.0,
        "full": 1.0,
        "medium": lv["hips"] + 0.05,
        "close": lv["shoulders"] + 0.12,
        "ecu": lv["chin"] + 0.01,
    }[size]
    c = np.mean([[p.x, p.y] for p in pts], axis=0)
    from mathutils import Vector

    yc = world_to_camera_view(sc, cam, Vector((c[0], c[1], top - cut * H))).y
    inside = ((scr[:, 0] >= 0) & (scr[:, 0] <= 1) & (scr[:, 1] >= 0) & (scr[:, 1] <= 1)).mean()
    return scr[:, 1].max() - yc, inside, scr[:, 1].max()


def _push(size, **kw):
    shot = {"subject": "hero", "size": size}
    shot.update(kw)
    return camera.push_camera({"shot": shot})


def _sizes(walking):
    fails = []
    for size, conv in CONV.items():
        fx.base_scene(walking=walking)
        r = _push(size)
        sc = bpy.context.scene
        for f in (1, 12, 24, 36, 48):
            frac, inside, top_y = _measure(f, size)
            if abs(frac - conv) > 0.10 * conv:
                fails.append((size, f, round(frac, 3)))
            if size in ("wide", "full") and inside < 1.0:
                fails.append((size, f, "in_frame", inside))
            if top_y > 1.0:
                fails.append((size, f, "head cropped", top_y))
        assert r["framing"]["size_class"] == size, (size, r["framing"])
        assert r["tracking"] is walking
        assert sc.camera.name.startswith("FORMA_cam")
    assert not fails, fails


def test_shot_sizes_static_subject():
    _sizes(False)


def test_shot_sizes_moving_subject_stays_framed():
    _sizes(True)


def test_moving_subject_tracking_has_lead_room():
    fx.base_scene(walking=True)
    r = _push("full")
    assert r["tracking"]
    assert "LEAD_ROOM" not in r["framing"]["issues"], r["framing"]


def test_wall_triggers_orbit():
    fx.base_scene()
    fx.box("wall", (3.0, 0.2, 3.0), (0, -2.0, 1.5))
    r = _push("full")
    assert len(r["orbit_tried"]) > 1 and r["azimuth_offset_deg"] != 0, r["orbit_tried"]
    assert r["framing"]["occluded"] <= 0.1, r["framing"]
    assert r["orbit_tried"][0]["occlusion"] > 0.5


def test_user_camera_never_modified_and_revert_exact():
    fx.base_scene(walking=True)
    before = snapshot()
    cam = bpy.data.objects["Camera"]
    m0 = [list(r) for r in cam.matrix_world]
    r = _push("medium")
    assert bpy.context.scene.camera.name == r["camera"] != "Camera"
    assert [list(r_) for r_ in cam.matrix_world] == m0
    fixes.cmd_revert({"push_id": r["push_id"]})
    d = diff(before, snapshot())
    assert not d, d[:5]
    assert "FORMA_cam" not in bpy.data.objects


def test_second_push_replaces_first():
    fx.base_scene()
    r1 = _push("full")
    r2 = _push("close")
    assert r2["replaced"] == r1["push_id"]
    assert sum(o.name.startswith("FORMA_cam") for o in bpy.data.objects) == 1


def test_angles():
    fx.base_scene()
    lo = _push("full", angle="low")
    assert lo["elevation_deg"] < 0
    assert bpy.context.scene.camera.location.z > 0.0  # never under the floor
    hi = _push("full", angle="high")
    assert hi["elevation_deg"] > 20
    assert hi["framing"]["size_class"] == "full"


def test_lens_and_side():
    fx.base_scene()
    r = _push("medium", lens_mm=35, side="three_quarter_left")
    assert r["lens_mm"] == 35 and bpy.context.scene.camera.data.lens == 35
    v = bpy.context.scene.camera.location
    assert v.x > 0.5  # subject faces -Y; its left side (.L bones) is +X


def test_mesh_and_collection_subjects():
    fx.base_scene()
    r = camera.push_camera({"shot": {"subject": "crate", "size": "full"}})
    assert r["framing"]["in_frame_min"] == 1.0
    c = bpy.data.collections.new("props")
    bpy.context.scene.collection.children.link(c)
    c.objects.link(bpy.data.objects["crate"])
    c.objects.link(bpy.data.objects["hero_body"])
    r = camera.push_camera({"shot": {"subject": "collection:props", "size": "wide"}})
    assert r["framing"]["in_frame_min"] == 1.0, r["framing"]


def test_clip_planes_valid():
    fx.base_scene()
    r = _push("ecu")
    cd = bpy.context.scene.camera.data
    rec = shotcheck.clip_recommendation(
        bpy.context.scene, bpy.context.scene.camera, shotcheck.Subject("hero"), [1]
    )
    assert cd.clip_start <= rec["max_start"] and cd.clip_end >= rec["min_end"], (r["clip"], rec)
