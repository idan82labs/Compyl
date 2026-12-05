"""Calibrate the referee on synthetic motions with known answers (run inside bpy).

  python verifier/calibrate.py --rigs-dir DIR --out results/   (writes calibration.json / .md)

Each case keys a rig fixture (mixamo adult) in a minimal scene (floor slab top at z=0, optional cup),
runs the full verifier path (Blender evaluation -> extract -> metrics) and compares one number with
its analytic value computed independently here from the motion definition and the fixture's rest mesh.
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import bpy  # noqa: E402
import numpy as np  # noqa: E402

from common import bpyutil  # noqa: E402
from verifier import extract, metrics  # noqa: E402

FPS = 30


def base_scene(rigs_dir, g=9.81, cup=None):
    sc = bpyutil.reset()
    sc.render.fps = FPS
    sc.gravity = (0, 0, -g)
    bpyutil.boxes_object("floor", [((0, 0, -0.25), (20, 20, 0.5))])
    objs = {"floor": {"role": "ground", "static": True, "friction": 0.8}}
    if cup is not None:
        bpyutil.cylinder_object("cup", cup, (cup[0], cup[1], cup[2] + 0.1), 0.04)
        objs["cup"] = {"role": "prop", "static": False, "mass_kg": 0.3, "friction": 0.5}
    with bpy.data.libraries.load(os.path.join(rigs_dir, "rig_mixamo.blend"), link=False) as (src, dst):
        dst.objects = ["CharacterRig", "CharacterBody"]
    for o in dst.objects:
        sc.collection.objects.link(o)
    rig = bpy.data.objects["CharacterRig"]
    task = {"scenario": "calibration", "world": {"gravity": [0, 0, -g], "fps": FPS}, "objects": objs,
            "goal": {"type": "walk_to", "position": [0, 0, 0], "tolerance_m": 0.25, "support": "floor"}}
    return sc, rig, task


def key_rig(sc, rig, locs, bone_rots=None):
    """locs: (T,3) rig object locations per frame. bone_rots: {bone: (T,4) quaternions}."""
    T = len(locs)
    sc.frame_start, sc.frame_end = 1, T
    for i, l in enumerate(locs):
        rig.location = l
        rig.keyframe_insert("location", frame=1 + i)
    for b, qs in (bone_rots or {}).items():
        pb = rig.pose.bones[b]
        pb.rotation_mode = "QUATERNION"
        for i, q in enumerate(qs):
            pb.rotation_quaternion = q
            pb.keyframe_insert("rotation_quaternion", frame=1 + i)
    bpyutil.set_linear(rig)


def run_case(sc, task, truth, tmp, name):
    p = os.path.join(tmp, f"calib_{name}.blend")
    bpy.ops.wm.save_as_mainfile(filepath=p, compress=False)
    X = extract.extract(p, truth, task)
    ms, ov, series, info = metrics.evaluate(X, truth, task, "planned")
    return {m["id"]: m for m in ms}, series


def rest_mesh(truth_rigs_dir):
    bpy.ops.wm.open_mainfile(filepath=os.path.join(truth_rigs_dir, "rig_mixamo.blend"))
    me = bpy.data.objects["CharacterBody"].data
    return np.array([v.co[:] for v in me.vertices])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rigs-dir", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--tmp", default=None)
    a = ap.parse_args()
    tmp = a.tmp or os.path.join(a.rigs_dir, "_calib")
    os.makedirs(tmp, exist_ok=True)
    truth = json.load(open(os.path.join(a.rigs_dir, "rig_mixamo.truth.json")))
    V0 = rest_mesh(a.rigs_dir)
    segs = truth["segments"]
    com0 = np.sum([np.array(s["com_rest"]) * s["mass_kg"] for s in segs], axis=0) / truth["mass_kg"]
    rows = []

    def add(case, metric, expected, measured, unit, tol, note=""):
        err = None if (expected is None or measured is None) else abs(measured - expected)
        ok = (err is not None and err <= tol)
        rows.append({"case": case, "metric": metric, "expected": expected, "measured": measured, "abs_error": err,
                     "unit": unit, "tolerance": tol, "ok": bool(ok), "note": note})
        print(f"CAL {case:<34s} {metric:<16s} expected {expected!s:>12} measured {measured!s:>12} {unit} "
              f"err {err!s} -> {'ok' if ok else 'MISS'}")

    dt = 1.0 / FPS
    # C1 exact free fall (Earth and Moon): residual must be ~0
    for g in (9.81, 1.62):
        sc, rig, task = base_scene(a.rigs_dir, g)
        t = np.arange(31) * dt
        z = 2.0 + 1.5 * t - 0.5 * g * t * t
        key_rig(sc, rig, np.stack([np.zeros_like(t), np.zeros_like(t), z], 1))
        M, S = run_case(sc, task, truth, tmp, f"freefall_{g}")
        add(f"C1 free fall g={g}", "M4 residual", 0.0, M["M4_ballistic"]["value"], "BW", 0.005,
            "rigid body on an exact parabola; no contact")
    # C2 eased jump in the air: smoothstep up 0.5 m in 0.3 s then down
    sc, rig, task = base_scene(a.rigs_dir, 9.81)
    n = 9
    s = np.linspace(0, 1, n + 1)
    up = 2.0 + 0.5 * (3 * s ** 2 - 2 * s ** 3)
    z = np.concatenate([np.full(5, 2.0), up[1:], up[::-1][1:], np.full(5, 2.0)])
    key_rig(sc, rig, np.stack([np.zeros_like(z), np.zeros_like(z), z], 1))
    acc = (z[2:] - 2 * z[1:-1] + z[:-2]) / dt ** 2
    exp_cd = float(np.max(np.abs(acc[:] + 9.81)) / 9.81)
    # judge v2 estimator, recomputed here from its definition: interior flight frames 1..T-2, curvature of the
    # least-squares quadratic over interior frames within +-0.1 s
    idx = np.arange(1, len(z) - 1)
    hw = max(2, int(round(0.1 * FPS)))
    res = []
    for t0 in idx:
        w = idx[np.abs(idx - t0) <= hw]
        tt = (w - t0) * dt
        c2 = np.polyfit(tt, z[w], 2)[0] * 2.0
        res.append(abs(c2 + 9.81) / 9.81)
    exp = float(max(res))
    M, S = run_case(sc, task, truth, tmp, "eased_jump")
    add("C2 eased 'jump' (smoothstep, 0.5 m)", "M4 residual", round(exp, 4), M["M4_ballistic"]["value"], "BW", 0.01,
        f"v2 estimator (local quadratic, +-0.1 s) on the exact keyed curve; per-frame central differences give "
        f"{exp_cd:.2f} (v1); whole clip airborne")
    # C3 planted foot translated 5 cm at 0.05 m/s (whole body slides; both feet planted)
    sc, rig, task = base_scene(a.rigs_dir)
    x = np.concatenate([np.zeros(15), np.linspace(0, 0.05, 31)[1:], np.full(30, 0.05)])
    key_rig(sc, rig, np.stack([x, np.zeros_like(x), np.zeros_like(x)], 1))
    M, S = run_case(sc, task, truth, tmp, "skate5")
    add("C3 foot slid 5 cm while planted", "M1 drift", 0.05, M["M1_skate"]["value"], "m", 0.001)
    add("C3 foot slid 5 cm while planted", "M1 mean", round(0.05 / (len(x) - 1) * 1000, 4),
        M["M1_skate"]["details"]["mean_mm_per_frame_30fps"], "mm/frame", 0.01)
    # C3b fast slide 0.13 m/s for 0.6 s: R3 strict label (v<=0.1) is blind to it
    sc, rig, task = base_scene(a.rigs_dir)
    x = np.concatenate([np.zeros(15), np.linspace(0, 0.078, 19)[1:], np.full(20, 0.078)])
    key_rig(sc, rig, np.stack([x, np.zeros_like(x), np.zeros_like(x)], 1))
    M, S = run_case(sc, task, truth, tmp, "skate_fast")
    add("C3b slide 7.8 cm at 0.13 m/s", "M1 drift", 0.078, M["M1_skate"]["value"], "m", 0.001,
        "pivot faster than 0.1 m/s during the slide (sliding fraction %s); the planted interval runs from the first to "
        "the last slow frame" % M["M1_skate"]["details"]["sliding_fraction_of_contact_frames"])
    # C4 body sunk 3 cm
    sc, rig, task = base_scene(a.rigs_dir)
    key_rig(sc, rig, np.tile([0, 0, -0.03], (20, 1)))
    M, S = run_case(sc, task, truth, tmp, "sunk3")
    pct = float((V0[:, 2] - 0.03 < -0.001).mean() * 100)
    add("C4 body sunk 3 cm", "M2 max depth", 0.03, M["M2_penetration"]["value"], "m", 0.0005)
    add("C4 body sunk 3 cm", "M2 % inside", round(pct, 3), M["M2_penetration"]["details"]["max_pct_vertices_inside"], "%", 0.01)
    # C5 body floating 2 cm for 1 s
    sc, rig, task = base_scene(a.rigs_dir)
    key_rig(sc, rig, np.tile([0, 0, 0.02], (31, 1)))
    M, S = run_case(sc, task, truth, tmp, "float2")
    add("C5 body raised 2 cm, held 1 s", "M3 gap", 0.02, M["M3_float"]["value"], "m", 0.0005, "verdict " + M["M3_float"]["verdict"])
    # C6 static stance: ZMP = CoM projection; margin from rest geometry
    from scipy.spatial import ConvexHull
    sole = np.concatenate([truth["sole_vertices"][s_]["all"] for s_ in "LR"])
    P2 = V0[sole][:, :2]
    hull = ConvexHull(P2)
    eq = hull.equations
    exp_margin = float(-(eq[:, :2] @ com0[:2] + eq[:, 2]).max())
    sc, rig, task = base_scene(a.rigs_dir)
    key_rig(sc, rig, np.zeros((20, 3)))
    M, S = run_case(sc, task, truth, tmp, "static")
    add("C6 static stance", "M5 margin", round(exp_margin, 5), M["M5_zmp"]["value"], "m", 0.0005, "CoM over the sole hull")
    add("C6 static stance", "M8 GRF", 1.0, M["M8_grf"]["value"], "BW", 0.001)
    # C6b constant horizontal acceleration 1 m/s^2 along -Y (feet slide along): ZMP shifts +Y by z_c*a/g
    sc, rig, task = base_scene(a.rigs_dir)
    t = np.arange(31) * dt
    y = -0.5 * 1.0 * t * t
    key_rig(sc, rig, np.stack([np.zeros_like(t), y, np.zeros_like(t)], 1))
    M, S = run_case(sc, task, truth, tmp, "accel")
    # independent: point-mass ZMP with every segment at acceleration a -> p = c_xy - (sum m z / M) * a/g
    shift = com0[2] * (-1.0) / 9.81
    zmp_y = com0[1] - shift
    ymin, ymax = P2[:, 1].min(), P2[:, 1].max()
    exp_m = float(min(zmp_y - ymin, ymax - zmp_y, com0[0] - P2[:, 0].min(), P2[:, 0].max() - com0[0]))
    add("C6b accel 1 m/s^2 (ZMP shift)", "M5 margin", round(exp_m, 5), M["M5_zmp"]["value"], "m", 0.001,
        f"expected ZMP shift {abs(shift) * 100:.2f} cm toward the heels")
    # C7 vertical oscillation within the contact band -> GRF
    sc, rig, task = base_scene(a.rigs_dir)
    t = np.arange(61) * dt
    A, f = 0.004, 3.0
    z = -A * (1 - np.cos(2 * np.pi * f * t)) / 2
    key_rig(sc, rig, np.stack([np.zeros_like(t), np.zeros_like(t), z], 1))
    # analytic: a(t) = A/2 (2 pi f)^2 cos(2 pi f t) passed through the judge's zero-lag low-pass, whose amplitude gain
    # at f is 1 / (1 + (f / fd)^4) with fd = 6 / 0.802 Hz (2nd-order Butterworth, forward + backward)
    gain = 1.0 / (1.0 + (f / (metrics.FC_HZ / 0.802)) ** 4)
    M, S = run_case(sc, task, truth, tmp, "osc")
    add("C7 vertical oscillation (3 Hz, 4 mm)", "M8 peak GRF", round(float(1 + gain * A / 2 * (2 * np.pi * f) ** 2 / 9.81), 5),
        M["M8_grf"]["value"], "BW", 0.002, f"6 Hz filter gain at 3 Hz = {gain:.4f}")
    # C8 single-frame pop vs smooth raise
    import mathutils
    sc, rig, task = base_scene(a.rigs_dir)
    T = 40
    q = np.tile([1.0, 0, 0, 0], (T, 1))
    pop = mathutils.Quaternion((0, 0, 1), math.radians(90))
    q[20] = pop[:]
    key_rig(sc, rig, np.zeros((T, 3)), {"mixamorig:LeftForeArm": q})
    M, S = run_case(sc, task, truth, tmp, "pop")
    d11 = M["M11_pops"]["details"]
    ev = d11["first_events"]
    add("C8 one-frame 90 deg forearm pop", "M11 worst frame", 21, d11["worst_rotation_frame"], "frame", 0,
        f"verdict {M['M11_pops']['verdict']}, {M['M11_pops']['value']} deg unexplained; {d11['spikes']} flagged samples "
        f"(frames {ev[0][1]}-{ev[-1][1]}: the 6 Hz trend spreads a 90 deg spike onto its neighbours)" if ev else "")
    sc, rig, task = base_scene(a.rigs_dir)
    q = np.array([mathutils.Quaternion((0, 0, 1), math.radians(90) * (3 * s_ ** 2 - 2 * s_ ** 3))[:] for s_ in np.linspace(0, 1, T)])
    key_rig(sc, rig, np.zeros((T, 3)), {"mixamorig:LeftForeArm": q})
    M, S = run_case(sc, task, truth, tmp, "smooth")
    add("C8b smooth 90 deg raise over 1.3 s", "M11 spikes", 0, M["M11_pops"]["details"]["spikes"], "count", 0,
        f"max unexplained rotation {M['M11_pops']['value']} deg in one frame")
    # C9 props: teleport, unsupported, resting
    for case, cup, jump in (("C9 cup resting on floor", (1.0, 0.0, 0.0), None),
                            ("C9b cup teleports 10 cm", (1.0, 0.0, 0.0), 0.10),
                            ("C9c cup floating 5 cm", (1.0, 0.0, 0.05), None)):
        sc, rig, task = base_scene(a.rigs_dir, cup=cup)
        key_rig(sc, rig, np.zeros((20, 3)))
        cupo = bpy.data.objects["cup"]
        if jump:
            for i in range(20):
                cupo.location = (jump if i >= 10 else 0.0, 0, 0)
                cupo.keyframe_insert("location", frame=1 + i)
            bpyutil.set_linear(cupo)
        M, S = run_case(sc, task, truth, tmp, case.split()[0])
        exp = {"C9": "PASS", "C9b": "FAIL", "C9c": "FAIL"}[case.split()[0]]
        rows.append({"case": case, "metric": "M15 verdict", "expected": exp, "measured": M["M15_props"]["verdict"],
                     "abs_error": None, "unit": "", "tolerance": None, "ok": exp == M["M15_props"]["verdict"],
                     "note": M["M15_props"]["message"]})
        print("CAL", case, exp, M["M15_props"]["verdict"], M["M15_props"]["message"])
    # C10 touch distance: cup surface exactly 3 cm beyond the right fingertip (+x of the fingertip is -X side)
    hand = V0[truth["hand_vertices"]["R"]]
    tip = hand[np.argmin(hand[:, 0])]
    cx = tip[0] - 0.03 - 0.04
    sc, rig, task = base_scene(a.rigs_dir, cup=(cx, tip[1], tip[2] - 0.05))
    task["goal"] = {"type": "touch", "effector": "right_hand", "object": "cup", "tolerance_m": 0.02}
    key_rig(sc, rig, np.zeros((10, 3)))
    M, S = run_case(sc, task, truth, tmp, "touch")
    add("C10 hand 3 cm from cup", "M13 hand gap", 0.03, M["M13_task"]["value"], "m", 0.002,
        "24-gon cylinder: true surface within 0.3 mm of the polygon")
    # C11 Froude: rigid glide at 1.35 m/s under lunar gravity
    sc, rig, task = base_scene(a.rigs_dir, 1.62)
    t = np.arange(91) * dt
    key_rig(sc, rig, np.stack([np.zeros_like(t), -1.35 * t, np.zeros_like(t)], 1))
    M, S = run_case(sc, task, truth, tmp, "froude")
    L = truth["rest"]["leg_length_m"]
    add("C11 glide 1.35 m/s, g=1.62", "M14 Fr", round(1.35 ** 2 / (1.62 * L), 4), M["M14_gait_gravity"]["value"], "", 0.03,
        "mean pelvis speed over locomotion frames (0.5 s smoothing window includes the clip ends)")
    os.makedirs(a.out, exist_ok=True)
    json.dump(rows, open(os.path.join(a.out, "calibration.json"), "w"), indent=1,
              default=lambda o: o.item() if hasattr(o, "item") else str(o))
    with open(os.path.join(a.out, "calibration.md"), "w") as f:
        f.write("# Verifier calibration (synthetic motions with known answers)\n\n"
                f"Judge v{metrics.JUDGE_VERSION} (planned profile). "
                "Generated by `verifier/calibrate.py` on the mixamo adult fixture; every number goes through the full "
                "Blender evaluation -> extract -> metrics path.\n\n| case | metric | expected | measured | abs error | tolerance | ok | note |\n"
                "|---|---|---|---|---|---|---|---|\n")
        for r in rows:
            f.write(f"| {r['case']} | {r['metric']} | {r['expected']} {r['unit']} | {r['measured']} | "
                    f"{'' if r['abs_error'] is None else '%.2g' % r['abs_error']} | {r['tolerance']} | {'yes' if r['ok'] else '**NO**'} | {r['note']} |\n")
    print("CALIBRATION", sum(r["ok"] for r in rows), "/", len(rows), "ok")


if __name__ == "__main__":
    main()
