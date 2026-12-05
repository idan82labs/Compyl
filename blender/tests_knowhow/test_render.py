# SPDX-License-Identifier: GPL-3.0-or-later
"""Proof renders, metering, proof-based checks (EXPOSURE, BLACK_FRAME, CLIPPED_HIGHLIGHTS)
and the final job (resume, budget, mp4). Real Cycles CPU renders at small sizes."""

import json
import os
import shutil

import bpy

import fixtures as fx
from kh_testlib import SCRATCH, diff, snapshot
from forma_bridge import exposure, fixes, preflight, render

OUT = os.path.join(SCRATCH, "render_tests")


def _out(name):
    p = os.path.join(OUT, name)
    shutil.rmtree(p, ignore_errors=True)
    return p


def _proof(name, **kw):
    a = {"out": _out(name), "subject": "hero", "frames": "1", "width": 160, "samples": 8}
    a.update(kw)
    return render.proof(a)


def test_proof_leaves_scene_untouched():
    fx.base_scene()
    before = snapshot()
    r = _proof("untouched", frames="auto")
    assert not diff(before, snapshot())
    assert len(r["images"]) == 6 and os.path.exists(r["contact_sheet"])
    assert r["device_used"]["device"] == "CPU" and r["engine"] == "CYCLES"
    assert r["resolution"] == [160, 90]
    m = r["metrics"]
    assert m["subject_coverage"] > 0.02 and m["subject_occluded"] == 0.0
    assert m["black_frames"] == []


def test_exposure_issue_fix_and_revert():
    fx.base_scene()
    bpy.data.objects["Sun"].data.energy = 0.25  # ~3 EV too dark: exposure can fix it
    bpy.context.scene.world.node_tree.nodes["Background"].inputs[1].default_value = 0.002
    r = _proof("dark")
    assert r["metrics"]["exposure_ok"] is False and r["metrics"]["exposure_ev_suggest"] > 1
    iss = preflight.cmd_run({"preset": "final", "subject": "hero"})["issues"]
    ex = [i for i in iss if i["id"] == "EXPOSURE"]
    assert ex and ex[0]["safe"], iss
    before = snapshot()
    f = fixes.cmd_fix({"fix_ids": "all_safe"})
    assert f["push_id"] and "EXPOSURE" not in f["still_open"]
    r2 = _proof("dark_fixed")
    key = r2["metrics"]["subject_key"]
    assert 0.09 <= key <= 0.36, key  # re-rendered, not assumed
    fixes.cmd_revert({"push_id": f["push_id"]})
    assert not diff(before, snapshot())


def test_apply_exposure_in_proof():
    fx.base_scene()
    bpy.data.objects["Sun"].data.energy = 20.0  # far too bright
    r = _proof("bright", apply_exposure=True)
    ap = r["exposure_applied"]
    assert ap and ap["new"] < -1, ap
    assert ap["new"] >= -4.0  # clamp of R7 §10.2
    L = r["metrics"]["subject_L_linear"]
    import math

    if math.log2(0.18 / L) > -4:
        assert abs(r["metrics"]["subject_key"] - 0.18) < 0.02
    fixes.cmd_revert({"push_id": ap["push_id"]})
    assert bpy.context.scene.view_settings.exposure == 0.0


def test_black_frame_detected():
    fx.base_scene()
    bpy.data.objects["Sun"].hide_render = True
    bpy.context.scene.world.node_tree.nodes["Background"].inputs[1].default_value = 0.0
    r = _proof("black")
    assert r["metrics"]["black_frames"] == [1]
    iss = preflight.cmd_run({"preset": "final", "subject": "hero"})["issues"]
    b = [i for i in iss if i["id"] == "BLACK_FRAME"]
    assert b and not b[0]["safe"] and b[0]["fix_id"] == "lighting.apply"


def test_not_black_on_good_scene():
    fx.base_scene()
    r = _proof("notblack")
    assert r["metrics"]["black_frames"] == [] and r["metrics"]["exposure_ok"] is True, r["metrics"]
    iss = preflight.cmd_run({"preset": "final", "subject": "hero"})["issues"]
    assert not [i for i in iss if i["id"] in ("EXPOSURE", "BLACK_FRAME", "CLIPPED_HIGHLIGHTS")], iss


def test_clipped_highlights_standard_view():
    fx.base_scene()
    sc = bpy.context.scene
    sc.view_settings.view_transform = "Standard"
    fx.box("white_card", (2, 0.05, 1.2), (-1.5, 0.5, 0.8), fx.material("white", (0.95, 0.95, 0.95)))
    bpy.data.objects["Sun"].data.energy = 9.0
    r = _proof("clip")
    assert r["metrics"]["clipped_pct"] > 1.0, r["metrics"]


def test_mask_matches_projection():
    fx.base_scene()
    sc = bpy.context.scene
    m = exposure.subject_mask(
        sc, sc.camera, __import__("forma_bridge.shotcheck").shotcheck.Subject("hero"), 640, 360
    )
    frac = m.mean()
    assert 0.02 < frac < 0.08, frac  # thin 1.75 m box-man at 7 m
    assert m[180:, 300:340].any()  # torso around the centre


def test_contact_sheet_font():
    import numpy as np

    img = np.zeros((20, 200, 4), np.float32)
    exposure.draw_text(img, "F12 K0.18", 2, 2)
    assert img[..., 0].sum() > 50


def test_final_job_resume_budget_and_mp4():
    fx.base_scene(walking=True)
    sc = bpy.context.scene
    sc.render.resolution_x, sc.render.resolution_y = 96, 64
    sc.cycles.samples = 2
    out = _out("final")
    r = render.final({"out": out, "frames": "1-6", "container": "mp4", "budget_s": 0.0})
    assert r["state"] == "paused" and r["frames_done"] == 1, r
    st = render.status({"job_id": r["job_id"]})
    assert st["frames_done"] == 1 and st["eta_s"] is not None
    r = render.final({"out": out, "frames": "1-6", "container": "mp4"})
    assert r["state"] == "done" and r["frames_done"] == 6, r
    assert r["device_used"]["device"] == "CPU"
    if shutil.which("ffmpeg"):
        assert r["outputs"]["mp4"] and os.path.getsize(r["outputs"]["mp4"]) > 0, r
    # resume: delete one frame, re-run renders only that one
    os.remove(os.path.join(out, "frame_0003.png"))
    with open(os.path.join(out, "forma_job.json")) as fh:
        job = json.load(fh)
    job["per_frame_s"].pop("3")
    with open(os.path.join(out, "forma_job.json"), "w") as fh:
        json.dump(job, fh)
    r = render.final({"out": out, "frames": "1-6", "container": "png_seq"})
    # container changed -> new job; existing frames are skipped
    assert r["frames_skipped_existing"] == 5 and r["frames_done"] == 6, r
    assert sc.render.resolution_percentage == 100
    fixes.cmd_revert({"push_id": r["setup_push_id"]}) if r.get("setup_push_id") else None


def test_all_replies_are_strict_json():
    """Every command reply must survive the worker's json.dumps(allow_nan=False)."""
    from forma_bridge import camera, devices, lighting, presets, shotcheck

    fx.base_scene(walking=True)
    a = {"preset": "final", "subject": "hero"}
    replies = [
        preflight.cmd_run(a),
        fixes.cmd_fix({"fix_ids": "all_safe", **a}),
        fixes.cmd_list({}),
        devices.cmd_devices({}),
        presets.cmd_preset({"name": "proof"}),
        shotcheck.cmd_shot_check({"subject": "hero"}),
        camera.push_camera({"shot": {"subject": "hero", "size": "medium"}}),
        lighting.apply_rig({"rig": "three_point", "subject": "hero"}),
        _proof("json", frames="1,24"),
    ]
    for r in replies:
        json.dumps(r, allow_nan=False)


def test_command_tables():
    from forma_bridge import camera, devices, lighting, presets, shotcheck

    names = set()
    for mod in (preflight, fixes, presets, devices, camera, lighting, render, shotcheck, exposure):
        for k, v in mod.COMMANDS.items():
            assert callable(v) and k not in names
            names.add(k)
    assert {
        "preflight.run",
        "preflight.fix",
        "preflight.revert",
        "render.preset",
        "render.devices",
        "camera.push",
        "lighting.apply",
        "render.proof",
        "render.final",
        "job.status",
        "shot.check",
    } <= names
    assert not any("exec" in n or "eval" in n for n in names)


def test_unrecoverably_dark_is_black_not_exposure():
    fx.base_scene()
    bpy.data.objects["Sun"].data.energy = 0.05  # ~5 EV too dark: beyond the +-4 EV clamp
    bpy.context.scene.world.node_tree.nodes["Background"].inputs[1].default_value = 0.002
    r = _proof("too_dark")
    assert r["metrics"]["black_frames"] == [1], r["metrics"]
    iss = {i["id"] for i in preflight.cmd_run({"preset": "final", "subject": "hero"})["issues"]}
    assert "BLACK_FRAME" in iss and "EXPOSURE" not in iss, iss
