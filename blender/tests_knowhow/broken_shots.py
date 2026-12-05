# SPDX-License-Identifier: GPL-3.0-or-later
"""Broken-shot evaluation: 15 deliberately misconfigured scenes go through

    preflight.run -> preflight.fix all_safe -> camera.push / lighting.apply only where an
    open issue names that command -> render.proof (apply_exposure) -> a fresh proof

and are measured before vs after: subject coverage, occlusion, subject log-average
luminance (pass: within +-1 EV of 0.18), clipped pixels (pass: < 1 %), black frame, and
whether the scenario's own check is closed. Failures are reported as failures.

    $VENV/bin/python -I blender/tests_knowhow/broken_shots.py

Writes evidence/<scenario>.png (before | after), evidence/broken_shots.json and .md.
"""

import json
import math
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))

import bpy  # noqa: E402

import fixtures as fx  # noqa: E402
from kh_testlib import SCRATCH  # noqa: E402
from forma_bridge import camera, fixes, lighting, preflight, render  # noqa: E402

EVID = os.path.join(HERE, "evidence")
WORK = os.path.join(SCRATCH, "broken")
FRAMES = "1,24,48"
SIZE = "full"  # the intent the harness states when a check asks for camera.push


def s_no_camera():
    cam = bpy.context.scene.camera
    bpy.context.scene.camera = None
    bpy.data.objects.remove(cam)


def s_out_of_frame():
    fx.look_at(bpy.context.scene.camera, (9, -2, 2.5))


def s_occluded():
    fx.box("wall", (4, 0.2, 3), (0, -3.5, 1.5), fx.material("wall", (0.5, 0.5, 0.55)))


def s_near_clip():
    bpy.context.scene.camera.data.clip_start = 6.9


def s_far_clip():
    bpy.context.scene.camera.data.clip_end = 6.0


def s_lights_off():
    bpy.data.objects["Sun"].hide_render = True
    bpy.context.scene.world.node_tree.nodes["Background"].inputs[1].default_value = 0.0


def s_lights_100x():
    bpy.data.objects["Sun"].data.energy *= 100
    bpy.context.scene.world.node_tree.nodes["Background"].inputs[1].default_value *= 100


def s_standard_blown():
    sc = bpy.context.scene
    sc.view_settings.view_transform = "Standard"
    bpy.data.objects["Sun"].data.energy = 12.0


def s_rest_position():
    bpy.data.objects["hero"].data.pose_position = "REST"


def s_res_50():
    bpy.context.scene.render.resolution_percentage = 50


def s_simplify():
    sc = bpy.context.scene
    sc.render.use_simplify = True
    sc.render.simplify_subdivision_render = 0


def s_samples():
    sc = bpy.context.scene
    sc.cycles.samples = 8192
    sc.cycles.use_adaptive_sampling = False


def s_dof_far():
    cd = bpy.context.scene.camera.data
    cd.dof.use_dof = True
    cd.dof.focus_distance = 40.0
    cd.dof.aperture_fstop = 1.2


def s_frame_range():
    bpy.context.scene.frame_end = 20


def s_denoise_off():
    sc = bpy.context.scene
    sc.cycles.samples = 16
    sc.cycles.use_denoising = False


SCENARIOS = [
    ("no_camera", s_no_camera, "NO_CAMERA"),
    ("subject_out_of_frame", s_out_of_frame, "CAM_NOT_FRAMING"),
    ("occluded_by_wall", s_occluded, "CAM_OCCLUDED"),
    ("near_clip_slices_subject", s_near_clip, "CLIP_PLANES"),
    ("far_clip_cuts_set", s_far_clip, "CLIP_PLANES"),
    ("lights_disabled_black", s_lights_off, "NO_LIGHT_SOURCES"),
    ("lights_100x_too_bright", s_lights_100x, "EXPOSURE"),
    ("standard_view_blown", s_standard_blown, "COLOR_VIEW_STANDARD"),
    ("armature_rest_position", s_rest_position, "REST_POSITION_ON"),
    ("resolution_50pct", s_res_50, "RES_PERCENT"),
    ("simplify_left_on", s_simplify, "SIMPLIFY_LEFT_ON"),
    ("absurd_samples_no_adaptive", s_samples, "SAMPLES_ABSURD"),
    ("dof_focused_far_behind", s_dof_far, "DOF_UNFOCUSED"),
    ("frame_range_short", s_frame_range, "FRAME_RANGE"),
    ("denoiser_off_low_samples", s_denoise_off, "DENOISE_OFF"),
]


def measure(tag, out):
    if bpy.context.scene.camera is None:
        return None
    # a different sampling seed than the metering render: an independent re-render
    r = render.proof(
        {
            "out": out,
            "subject": "hero",
            "frames": FRAMES,
            "width": 256,
            "samples": 16,
            "tag": tag,
            "seed": 7 if tag == "after" else 0,
        }
    )
    m = r["metrics"]
    return {
        "coverage": m["subject_coverage"],
        "occlusion": m["subject_occluded"],
        "key": m["subject_key"],
        "ev_off": None if not m["subject_key"] else round(math.log2(m["subject_key"] / 0.18), 2),
        "clipped_pct": m["clipped_pct"],
        "black": bool(m["black_frames"]),
        "sheet": r["contact_sheet"],
        "images": r["images"],
    }


def passes(m):
    if m is None:
        return False
    return bool(
        m["coverage"]
        and m["coverage"] > 0.005
        and (m["occlusion"] or 0) <= 0.25
        and m["key"] is not None
        and abs(m["ev_off"]) <= 1.0
        and m["clipped_pct"] < 1.0
        and not m["black"]
    )


def run_one(name, setup, target):
    fx.base_scene(walking=True)
    setup()
    out = os.path.join(WORK, name)
    shutil.rmtree(out, ignore_errors=True)
    rec = {"scenario": name, "target_check": target, "steps": []}
    rec["before"] = measure("before", out)
    args = {"preset": "final", "subject": "hero"}
    iss = preflight.cmd_run(args)["issues"]
    rec["found"] = sorted({i["id"] for i in iss})
    fx_r = fixes.cmd_fix({"fix_ids": "all_safe", **args})
    rec["steps"].append(
        {"preflight.fix": [a["fix_id"] for a in fx_r["applied"]], "failed": fx_r["failed"]}
    )
    iss = preflight.cmd_run(args)["issues"]
    cmds = {}
    for i in iss:
        if i.get("fix_id") in ("camera.push", "lighting.apply"):
            cmds.setdefault(i["fix_id"], i.get("fix_args") or {})
    if "camera.push" in cmds:
        r = camera.push_camera({"shot": {"subject": "hero", "size": SIZE}})
        rec["steps"].append(
            {"camera.push": {"push_id": r["push_id"], "orbit": r["azimuth_offset_deg"]}}
        )
    if "lighting.apply" in cmds:
        a = {"subject": "hero", "rig": "studio_soft"}
        a.update(cmds["lighting.apply"])
        r = lighting.apply_rig(a)
        rec["steps"].append(
            {
                "lighting.apply": {
                    "push_id": r["push_id"],
                    "rig": a["rig"],
                    "user_lights": a.get("user_lights", "keep"),
                }
            }
        )
    if bpy.context.scene.camera is not None:
        r = render.proof(
            {
                "out": out,
                "subject": "hero",
                "frames": FRAMES,
                "width": 256,
                "samples": 16,
                "apply_exposure": True,
                "tag": "meter",
            }
        )
        rec["steps"].append({"auto_exposure": r["exposure_applied"]})
    rec["after"] = measure("after", out)
    left = preflight.cmd_run(args)["issues"]
    rec["open_after"] = sorted({i["id"] for i in left})
    rec["target_closed"] = target not in rec["open_after"]
    rec["found_target"] = target in rec["found"]
    rec["pass_before"] = passes(rec["before"])
    rec["pass_after"] = passes(rec["after"]) and rec["target_closed"]
    return rec


def side_by_side(rec, path):
    from PIL import Image, ImageDraw

    tiles = []
    for key in ("before", "after"):
        m = rec[key]
        if m is None or not m["images"]:
            im = Image.new("RGB", (256, 144), (40, 0, 0))
            ImageDraw.Draw(im).text((10, 60), "NO CAMERA: cannot render", fill=(255, 255, 255))
        else:
            im = Image.open(m["images"][len(m["images"]) // 2]).convert("RGB")
        lab = Image.new("RGB", (im.width, 16), (0, 0, 0))
        txt = key.upper()
        if m is not None:
            txt += (
                f"  key {m['key'] if m['key'] is None else round(m['key'], 3)}"
                f" clip {m['clipped_pct']:.1f}% occ {m['occlusion']}"
            )
        ImageDraw.Draw(lab).text((3, 2), txt, fill=(255, 255, 255))
        canvas = Image.new("RGB", (im.width, im.height + 16))
        canvas.paste(lab, (0, 0))
        canvas.paste(im, (0, 16))
        tiles.append(canvas)
    h = max(t.height for t in tiles)
    out = Image.new("RGB", (sum(t.width for t in tiles) + 6, h + 18), (25, 25, 25))
    ImageDraw.Draw(out).text((3, 2), rec["scenario"], fill=(255, 220, 120))
    x = 0
    for t in tiles:
        out.paste(t, (x, 18))
        x += t.width + 6
    out.save(path, optimize=True)


def fmt(m, k):
    if m is None:
        return "n/a"
    v = m[k]
    if v is None:
        return "none"
    if isinstance(v, bool):
        return "yes" if v else "no"
    return f"{v:.3f}" if isinstance(v, float) else str(v)


def main():
    os.makedirs(EVID, exist_ok=True)
    os.makedirs(WORK, exist_ok=True)
    recs = []
    for name, setup, target in SCENARIOS:
        try:
            rec = run_one(name, setup, target)
        except Exception as e:  # a crash is a failure, reported as such
            import traceback

            rec = {
                "scenario": name,
                "target_check": target,
                "error": f"{type(e).__name__}: {e}",
                "trace": traceback.format_exc(limit=5),
                "pass_after": False,
                "before": None,
                "after": None,
            }
        recs.append(rec)
        if "error" not in rec:
            side_by_side(rec, os.path.join(EVID, f"{name}.png"))
        print(
            name,
            "PASS" if rec["pass_after"] else "FAIL",
            rec.get("error", ""),
            file=sys.__stderr__,
            flush=True,
        )
    for r in recs:
        for k in ("before", "after"):
            if r.get(k):
                r[k].pop("images", None)
                r[k].pop("sheet", None)
    with open(os.path.join(EVID, "broken_shots.json"), "w") as fh:
        json.dump(recs, fh, indent=1, default=str)
    lines = [
        "| scenario | target check found | coverage b->a | occlusion b->a | key (0.18) b->a |"
        " EV off a | clipped % b->a | black b->a | target closed | actions | after pass |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for r in recs:
        if "error" in r:
            lines.append(f"| {r['scenario']} | ERROR {r['error'][:60]} | | | | | | | | | FAIL |")
            continue
        b, a = r["before"], r["after"]
        acts = []
        for st in r["steps"]:
            for k, v in st.items():
                if k == "preflight.fix" and v:
                    acts.append("fix:" + ",".join(x.split(":")[0] for x in v))
                elif k in ("camera.push", "lighting.apply"):
                    acts.append(k)
                elif k == "auto_exposure" and v:
                    acts.append(f"EV {v['new']:+.2f}")
        lines.append(
            f"| {r['scenario']} | {'yes' if r['found_target'] else 'NO'} | {fmt(b, 'coverage')} -> "
            f"{fmt(a, 'coverage')} | {fmt(b, 'occlusion')} -> {fmt(a, 'occlusion')} | "
            f"{fmt(b, 'key')} -> {fmt(a, 'key')} | {fmt(a, 'ev_off')} | "
            f"{fmt(b, 'clipped_pct')} -> {fmt(a, 'clipped_pct')} | {fmt(b, 'black')} -> "
            f"{fmt(a, 'black')} | {'yes' if r['target_closed'] else 'NO'} | {'; '.join(acts)} | "
            f"{'PASS' if r['pass_after'] else 'FAIL'} |"
        )
    n = sum(r["pass_after"] for r in recs)
    lines.append(
        f"\n{n}/{len(recs)} scenarios pass after the pipeline "
        f"({sum(bool(r.get('pass_before')) for r in recs)}/{len(recs)} passed before)."
    )
    with open(os.path.join(EVID, "broken_shots.md"), "w") as fh:
        fh.write("\n".join(lines) + "\n")
    print("\n".join(lines), file=sys.__stderr__)
    return 0


if __name__ == "__main__":
    sys.exit(main())
