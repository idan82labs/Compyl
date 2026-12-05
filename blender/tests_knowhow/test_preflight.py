# SPDX-License-Identifier: GPL-3.0-or-later
"""Every preflight check: a fixture that triggers it and one that does not; every fix
makes its check pass, is idempotent, and ``preflight.revert`` restores the exact prior
values (full settings snapshot). Proof-frame checks (EXPOSURE, BLACK_FRAME,
CLIPPED_HIGHLIGHTS) are in test_render.py."""

import math
import os
import shutil

import bpy

import fixtures as fx
from kh_testlib import SCRATCH, MockPrefs, diff, ids, snapshot
from forma_bridge import devices, fixes, preflight

ARGS = {"preset": "final", "subject": "hero"}


def run(args=None):
    a = dict(ARGS)
    a.update(args or {})
    return preflight.cmd_run(a)["issues"]


# ---------------------------------------------------------------- setups ---------------
def _mock_gpu():
    m = MockPrefs({"OPTIX": ["Mock RTX (MOCKED)"], "CUDA": ["Mock RTX (MOCKED)"]})
    devices._prefs = lambda: m
    devices.reset_cache()
    return m


def _unmock():
    devices._prefs = _REAL_PREFS
    devices.reset_cache()


_REAL_PREFS = devices._prefs


def t_dev_cpu():
    _mock_gpu()  # MOCKED GPU list; scene stays on CPU


def t_denoise_cpu():
    m = _mock_gpu()
    sc = bpy.context.scene
    sc.cycles.device = "GPU"
    m.compute_device_type = "OPTIX"
    m.devices[1].use = True
    sc.cycles.denoising_use_gpu = False


def n_denoise_cpu():
    m = _mock_gpu()
    sc = bpy.context.scene
    sc.cycles.device = "GPU"
    m.compute_device_type = "OPTIX"
    m.devices[1].use = True
    sc.cycles.denoising_use_gpu = True


def t_denoise_off():
    bpy.context.scene.cycles.use_denoising = False


def t_samples():
    sc = bpy.context.scene
    sc.cycles.samples = 4096
    sc.cycles.use_adaptive_sampling = False


def n_samples():
    sc = bpy.context.scene
    sc.cycles.samples = 4096
    sc.cycles.use_adaptive_sampling = True


def t_no_camera():
    bpy.context.scene.camera = None


def t_no_camera_none():
    cam = bpy.context.scene.camera
    bpy.context.scene.camera = None
    bpy.data.objects.remove(cam)


def t_framing():
    fx.look_at(bpy.context.scene.camera, (12, -7, 1.0))


def t_occluded():
    fx.box("wall", (4, 0.2, 3), (0, -3.5, 1.5))


def n_occluded():
    fx.box("wall", (4, 0.2, 3), (6, -3.5, 1.5))  # beside, not between


def t_clip_near():
    bpy.context.scene.camera.data.clip_start = 5.0


def t_clip_far():
    bpy.context.scene.camera.data.clip_end = 8.0


def t_view():
    bpy.context.scene.view_settings.view_transform = "Standard"


def t_film():
    r = bpy.context.scene.render
    r.film_transparent = True
    r.image_settings.file_format = "JPEG"


def n_film():
    r = bpy.context.scene.render
    r.film_transparent = True
    r.image_settings.file_format = "PNG"
    r.image_settings.color_mode = "RGBA"


def t_output():
    sc = bpy.context.scene
    sc.frame_end = 60
    try:
        sc.render.image_settings.media_type = "VIDEO"
    except AttributeError:
        pass
    sc.render.image_settings.file_format = "FFMPEG"


def _walking():
    fx.walk(bpy.data.objects["hero"])


def t_range():
    _walking()
    bpy.context.scene.frame_end = 30


def n_range():
    _walking()


def t_mblur():
    bpy.context.scene.render.use_motion_blur = True


def t_dof():
    cd = bpy.context.scene.camera.data
    cd.dof.use_dof = True
    cd.dof.focus_distance = 20.0
    cd.dof.aperture_fstop = 1.4


def n_dof():
    cd = bpy.context.scene.camera.data
    cd.dof.use_dof = True
    cd.dof.focus_distance = 7.0
    cd.dof.aperture_fstop = 8.0


def t_persist():
    bpy.context.scene.render.use_persistent_data = False


def t_simplify():
    bpy.context.scene.render.use_simplify = True


def t_res():
    bpy.context.scene.render.resolution_percentage = 50


def _image(path):
    img = bpy.data.images.new("tex", 4, 4)
    img.source = "FILE"
    img.filepath = path
    mat = bpy.data.materials["skin"]
    node = mat.node_tree.nodes.new("ShaderNodeTexImage")
    node.image = img
    return img


def _saved_blend():
    d = os.path.join(SCRATCH, "blendfiles", "pf")
    shutil.rmtree(d, ignore_errors=True)
    os.makedirs(os.path.join(d, "textures"))
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(d, "shot.blend"))
    return d


def t_missing():
    d = _saved_blend()
    open(os.path.join(d, "textures", "skin.png"), "wb").write(b"\x89PNG")
    _image(os.path.join(d, "old_location", "skin.png"))  # moved: file is in textures/


def n_missing():
    d = _saved_blend()
    open(os.path.join(d, "textures", "skin.png"), "wb").write(b"\x89PNG")
    _image("//textures/skin.png")


def t_abs():
    d = _saved_blend()
    p = os.path.join(d, "textures", "skin.png")
    open(p, "wb").write(b"\x89PNG")
    _image(p)


def t_scale():
    bpy.data.objects["hero"].scale = (0.01, 0.01, 0.01)


def _rigid():
    sc = bpy.context.scene
    crate = bpy.data.objects["crate"]
    with bpy.context.temp_override(scene=sc):
        bpy.ops.rigidbody.world_add()
    sc.rigidbody_world.collection = bpy.data.collections.new("RigidBodyWorld")
    sc.rigidbody_world.collection.objects.link(crate)
    bpy.context.view_layer.update()
    crate.rigid_body.type = "ACTIVE"
    return sc.rigidbody_world


def t_units_phys():
    _rigid()
    bpy.context.scene.unit_settings.scale_length = 0.01


def t_rot_mode():
    rig = bpy.data.objects["hero"]
    pb = rig.pose.bones["upper_arm.L"]
    pb.rotation_mode = "XYZ"
    pb.rotation_quaternion = (0.9, 0.3, 0, 0)
    pb.keyframe_insert("rotation_quaternion", frame=1)


def n_rot_mode():
    rig = bpy.data.objects["hero"]
    pb = rig.pose.bones["upper_arm.L"]
    pb.rotation_mode = "QUATERNION"
    pb.rotation_quaternion = (0.9, 0.3, 0, 0)
    pb.keyframe_insert("rotation_quaternion", frame=1)


def t_rest():
    bpy.data.objects["hero"].data.pose_position = "REST"


def t_ik():
    _walking()
    rig = bpy.data.objects["hero"]
    c = rig.pose.bones["foot.L"].constraints.new("IK")
    c.chain_count = 3
    c.target = bpy.data.objects["crate"]


def t_nla():
    rig = bpy.data.objects["hero"]
    _walking()
    act = rig.animation_data.action
    tr = rig.animation_data.nla_tracks.new()
    tr.strips.new("walk", 1, act)
    other = act.copy()
    rig.animation_data.action = other


def n_nla():
    rig = bpy.data.objects["hero"]
    _walking()
    act = rig.animation_data.action
    tr = rig.animation_data.nla_tracks.new()
    tr.strips.new("walk", 1, act)
    rig.animation_data.action = None


def t_rb_unbaked():
    _rigid()


def t_rb_conflict():
    rbw = _rigid()
    sc = bpy.context.scene
    rbw.point_cache.frame_end = 48
    with bpy.context.temp_override(scene=sc):
        bpy.ops.ptcache.bake_all(bake=True)
    crate = bpy.data.objects["crate"]
    crate.keyframe_insert("location", frame=1)


def t_mod_order():
    body = bpy.data.objects["hero_body"]
    sub = body.modifiers.new("Subsurf", "SUBSURF")
    with bpy.context.temp_override(object=body):
        bpy.ops.object.modifier_move_to_index(modifier=sub.name, index=0)


def n_mod_order():
    body = bpy.data.objects["hero_body"]
    body.modifiers.new("Subsurf", "SUBSURF")  # after armature: fine


def t_subdiv():
    me = bpy.data.meshes.new("dense")
    n = 110
    verts = [(i * 0.01, j * 0.01, 0) for i in range(n) for j in range(n)]
    faces = [
        (i * n + j, i * n + j + 1, (i + 1) * n + j + 1, (i + 1) * n + j)
        for i in range(n - 1)
        for j in range(n - 1)
    ]
    me.from_pydata(verts, [], faces)
    ob = bpy.data.objects.new("dense", me)
    ob.location = (3, 3, 0)
    bpy.context.scene.collection.objects.link(ob)
    m = ob.modifiers.new("Subsurf", "SUBSURF")
    m.render_levels = 3


def t_drivers():
    crate = bpy.data.objects["crate"]
    fc = crate.driver_add("location", 2)
    fc.driver.type = "SCRIPTED"
    fc.driver.expression = "max([frame, 1]) * 0.0"


def n_drivers():
    crate = bpy.data.objects["crate"]
    fc = crate.driver_add("location", 2)
    fc.driver.type = "SCRIPTED"
    fc.driver.expression = "frame * 0.0 + 0.25"  # simple expression: no Python needed


def t_addon():
    bpy.data.objects["hero"].data["rig_id"] = "abc123"


def t_glass():
    sc = bpy.context.scene
    sc.render.engine = fx_eevee()
    m = bpy.data.materials["wood"]
    m.node_tree.nodes["Principled BSDF"].inputs["Transmission Weight"].default_value = 1.0
    m.use_raytrace_refraction = False


def n_glass():
    t_glass()
    bpy.data.materials["wood"].use_raytrace_refraction = True


def fx_eevee():
    from forma_bridge import presets

    return presets.eevee_id()


def t_headless_eevee():
    bpy.context.scene.render.engine = fx_eevee()


def t_no_light():
    bpy.data.objects["Sun"].hide_render = True
    w = bpy.context.scene.world
    next(n for n in w.node_tree.nodes if n.type == "BACKGROUND").inputs[1].default_value = 0.0


def n_no_light():
    bpy.data.objects["Sun"].hide_render = True  # world still lights the scene


# id, trigger, non-trigger (None = base scene), fix kind, extra run args
CASES = [
    ("DEV_CPU_SILENT", t_dev_cpu, None, "safe", {}),
    ("DENOISE_CPU", t_denoise_cpu, n_denoise_cpu, "safe", {}),
    ("DENOISE_OFF", t_denoise_off, None, "safe", {}),
    ("SAMPLES_ABSURD", t_samples, n_samples, "safe", {}),
    ("NO_CAMERA", t_no_camera, None, "safe", {}),
    ("CAM_NOT_FRAMING", t_framing, None, "command", {}),
    ("CAM_OCCLUDED", t_occluded, n_occluded, "command", {}),
    ("CLIP_PLANES", t_clip_near, None, "safe", {}),
    ("CLIP_PLANES", t_clip_far, None, "safe", {}),
    ("COLOR_VIEW_STANDARD", t_view, None, "consent", {}),
    ("FILM_TRANSPARENT", t_film, n_film, "consent", {}),
    ("OUTPUT_FORMAT", t_output, None, "safe", {}),
    ("FRAME_RANGE", t_range, n_range, "consent", {}),
    ("FPS_MISMATCH", lambda: None, lambda: {"expected_fps": 24}, "none", {"expected_fps": 30}),
    ("MOTION_BLUR_DEFAULT", t_mblur, None, "safe", {}),
    ("DOF_UNFOCUSED", t_dof, n_dof, "safe", {}),
    ("PERSISTENT_DATA", t_persist, None, "safe", {}),
    ("SIMPLIFY_LEFT_ON", t_simplify, None, "safe", {}),
    ("RES_PERCENT", t_res, None, "safe", {}),
    ("MISSING_FILES", t_missing, n_missing, "consent", {}),
    ("ABS_PATHS", t_abs, n_missing, "safe", {}),
    ("SCALE_0_01", t_scale, None, "none", {}),
    ("UNITS_SCALED_PHYSICS", t_units_phys, None, "none", {}),
    ("ROT_MODE_MISMATCH", t_rot_mode, n_rot_mode, "safe", {}),
    ("REST_POSITION_ON", t_rest, None, "safe", {}),
    ("IK_FIGHTS_KEYS", t_ik, n_range, "none", {}),
    ("NLA_ACTIVE_OVERRIDES", t_nla, n_nla, "none", {}),
    ("RB_CACHE_NOT_BAKED", t_rb_unbaked, None, "consent", {}),
    ("RB_CACHE_BAKED_CONFLICT", t_rb_conflict, None, "none", {}),
    ("MODIFIER_ORDER", t_mod_order, n_mod_order, "none", {}),
    ("SUBDIV_RENDER_HIGH", t_subdiv, None, "none", {}),
    ("SCRIPTED_DRIVERS", t_drivers, n_drivers, "none", {}),
    ("ADDON_DEPENDENCY", t_addon, None, "none", {}),
    ("EEVEE_GLASS_BLACK", t_glass, n_glass, "consent", {"checks": ["EEVEE_GLASS_BLACK"]}),
    ("HEADLESS_EEVEE_SOFTWARE", t_headless_eevee, None, "safe", {"preset": "proof"}),
    ("NO_LIGHT_SOURCES", t_no_light, n_no_light, "command", {}),
]


def _issue(issues, cid):
    return [i for i in issues if i["id"] == cid]


def _case_test(cid, trig, non, kind, extra, tag):
    def test():
        try:
            # non-trigger
            fx.base_scene()
            over = non() if non else None
            iss = run(dict(extra, **(over or {})))
            assert not _issue(iss, cid), f"{cid} fired on non-trigger fixture: {_issue(iss, cid)}"
            # trigger
            fx.base_scene()
            trig()
            iss = run(extra)
            hit = _issue(iss, cid)
            assert hit, f"{cid} did not fire; got {ids(iss)}"
            for i in iss:
                assert len(i["msg"]) <= 80, i
                assert {"id", "severity", "subject", "msg", "safe"} <= set(i), i
            h = hit[0]
            if kind == "safe":
                assert h["safe"] and h.get("fix_id"), h
                before = snapshot()
                r = fixes.cmd_fix({"fix_ids": "all_safe", **ARGS, **extra})
                assert r["push_id"], r
                assert not _issue(run(extra), cid), f"{cid} still open after fix: {r}"
                r2 = fixes.cmd_fix({"fix_ids": "all_safe", **ARGS, **extra})
                assert r2["push_id"] is None, f"second all_safe changed something: {r2}"
                fixes.cmd_revert({"push_id": r["push_id"]})
                d = diff(before, snapshot())
                assert not d, f"revert not exact: {d[:5]}"
                assert _issue(run(extra), cid), "check did not come back after revert"
            elif kind == "consent":
                assert not h["safe"], h
                r = fixes.cmd_fix({"fix_ids": "all_safe", **ARGS, **extra})
                assert _issue(run(extra), cid), "consent fix applied by all_safe"
                if r["push_id"]:
                    fixes.cmd_revert({"push_id": r["push_id"]})
                before = snapshot()
                r = fixes.cmd_fix({"fix_ids": [h["fix_id"]], **ARGS, **extra})
                assert r["push_id"], r
                assert not _issue(run(extra), cid), f"{cid} still open after consent fix {r}"
                r2 = fixes.cmd_fix({"fix_ids": [h["fix_id"]], **ARGS, **extra})
                assert r2["push_id"] is None, r2
                fixes.cmd_revert({"push_id": r["push_id"]})
                d = diff(before, snapshot())
                assert not d, f"revert not exact: {d[:5]}"
            elif kind == "command":
                assert not h["safe"] and "." in h.get("fix_id", ""), h
            else:
                assert not h["safe"], h
        finally:
            _unmock()

    test.__name__ = f"test_check_{tag}"
    return test


_seen = {}
for _c in CASES:
    _tag = _c[0].lower()
    _seen[_tag] = _seen.get(_tag, 0) + 1
    if _seen[_tag] > 1:
        _tag += f"_{_seen[_tag]}"
    globals()[f"test_check_{_tag}"] = _case_test(*_c, _tag)


def test_base_scene_is_clean():
    fx.base_scene()
    iss = run()
    assert iss == [], ids(iss)
    fx.base_scene(walking=True)
    assert run() == [], ids(run())


def test_no_camera_object_needs_camera_push():
    fx.base_scene()
    t_no_camera_none()
    h = _issue(run(), "NO_CAMERA")[0]
    assert h["fix_id"] == "camera.push" and not h["safe"]


def test_unknown_push_revert_is_an_error():
    fx.base_scene()
    try:
        fixes.cmd_revert({"push_id": "kh-nope-1"})
    except fixes.KnowhowError as e:
        assert e.code == "UNKNOWN_PUSH"
    else:
        raise AssertionError("expected UNKNOWN_PUSH")


def test_checks_filter():
    fx.base_scene()
    t_res()
    t_simplify()
    iss = run({"checks": ["RES_PERCENT"]})
    assert ids(iss) == ["RES_PERCENT"], ids(iss)


def test_score_drops_with_errors():
    fx.base_scene()
    assert preflight.cmd_run(ARGS)["score"] == 100
    t_rest()
    assert preflight.cmd_run(ARGS)["score"] < 100


def test_ledger_survives_save_reload():
    fx.base_scene()
    t_res()
    r = fixes.cmd_fix({"fix_ids": "all_safe", **ARGS})
    d = os.path.join(SCRATCH, "blendfiles")
    os.makedirs(d, exist_ok=True)
    p = os.path.join(d, "ledger.blend")
    bpy.ops.wm.save_as_mainfile(filepath=p)
    bpy.ops.wm.open_mainfile(filepath=p, load_ui=False)
    fixes.cmd_revert({"push_id": r["push_id"]})
    assert bpy.context.scene.render.resolution_percentage == 50
    assert math.isfinite(1.0)
