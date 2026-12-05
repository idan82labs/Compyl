"""T2: engine vs MuJoCo outcome agreement on 60 seeded scenes (+6 perturbed variants each).

Usage: python t2.py RAW/t2.jsonl [RAW/t2_bullet.json]
Writes results/t2.json, evidence/t2/disagree_*.png and evidence/t2/agree_grid.png.
Outcome classes and thresholds: see README (fixed before the runs).
"""

from __future__ import annotations

import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from common import (  # noqa: E402
    EVIDENCE,
    RESULTS,
    angle_between,
    classify_scene,
    draw_scene,
    engine_final,
    load_jsonl,
    lowest_point,
    pool_map,
    quat_to_mat,
    run_mujoco,
    scene_bounds,
    write_json,
)

OUT = EVIDENCE / "t2"


def _mj(doc):
    r = run_mujoco(doc)
    return {"final": r["final"], "nan": r["nan"]}


def body_numbers(doc, name, final):
    b = next(x for x in doc["bodies"] if x["name"] == name)
    p0 = np.asarray(b["pose"]["p"], float)
    p1 = np.asarray(final["p"], float)
    R0, R1 = quat_to_mat(b["pose"]["q"]), quat_to_mat(final["q"])
    k = int(np.argmax(np.abs(R0[2, :])))
    u0 = R0[:, k] * np.sign(R0[2, k])
    u1 = R1 @ (R0.T @ u0)
    return {
        "horiz_disp_m": float(np.hypot(*(p1[:2] - p0[:2]))),
        "drop_m": float(p0[2] - p1[2]),
        "up_axis_tilt_deg": float(np.degrees(angle_between(u1, [0, 0, 1]))),
        "lowest_point_m": lowest_point(b["shape"], p1, final["q"]),
        "final_p": [round(float(x), 4) for x in p1],
    }


def main(path, bullet_path=None, diag=None):
    docs = load_jsonl(path)
    print(f"{len(docs)} engine runs; running MuJoCo …")
    mj = pool_map(_mj, docs)
    by_scene = defaultdict(dict)
    for d, m in zip(docs, mj):
        ce = classify_scene(d, engine_final(d))
        cm = classify_scene(d, m["final"])
        by_scene[d["id"]][d["variant"]] = {"doc": d, "eng": ce, "mj": cm, "mj_final": m["final"], "mj_nan": m["nan"]}

    bullet = {}
    if bullet_path and Path(bullet_path).exists():
        bullet = json.load(open(bullet_path))

    scenes = []
    body_total = body_agree = 0
    disagreements = []
    for sid in sorted(by_scene, key=lambda s: (s.split("_")[0], s)):
        vs = by_scene[sid]
        nom = vs[0]
        d = nom["doc"]
        names = list(nom["eng"])
        # marginality: any body's class not unanimous across variants, in either engine
        marg_bodies = {}
        for n in names:
            e_set = Counter(vs[v]["eng"][n] for v in vs)
            m_set = Counter(vs[v]["mj"][n] for v in vs)
            if len(e_set) > 1 or len(m_set) > 1:
                marg_bodies[n] = {"engine": dict(e_set), "mujoco": dict(m_set)}
        agree_bodies = [n for n in names if nom["eng"][n] == nom["mj"][n]]
        body_total += len(names)
        body_agree += len(agree_bodies)
        agree = len(agree_bodies) == len(names)
        # agreement of the outcome *distributions* over the 7 runs (secondary)
        var_agree = sum(1 for v in vs if vs[v]["eng"] == vs[v]["mj"]) / len(vs)
        row = {
            "id": sid,
            "family": d["family"],
            "bodies": len(names),
            "agree": agree,
            "engine": nom["eng"],
            "mujoco": nom["mj"],
            "marginal": bool(marg_bodies),
            "marginal_bodies": marg_bodies,
            "variant_scene_agreement": var_agree,
            "engine_wall_ms": d["engine"]["wall_ms"],
            "engine_provenance": d["engine"]["provenance"],
            "mujoco_nan": nom["mj_nan"],
        }
        if sid in bullet:
            row["bullet"] = bullet[sid]["classes"]
            row["bullet_agree_engine"] = bullet[sid]["classes"] == nom["eng"]
            row["bullet_agree_mujoco"] = bullet[sid]["classes"] == nom["mj"]
        if not agree:
            det = {}
            for n in names:
                if nom["eng"][n] != nom["mj"][n]:
                    det[n] = {
                        "engine": nom["eng"][n],
                        "mujoco": nom["mj"][n],
                        "engine_numbers": body_numbers(d, n, engine_final(d)[n]),
                        "mujoco_numbers": body_numbers(d, n, nom["mj_final"][n]),
                        "marginal": n in marg_bodies,
                        "variant_classes": marg_bodies.get(n),
                    }
            row["disagreeing_bodies"] = det
            row["verdict"] = "expected chaos (marginal)" if all(v["marginal"] for v in det.values()) else "SUSPECT (clear-cut scene)"
            disagreements.append(row)
        scenes.append(row)

    n = len(scenes)
    n_agree = sum(r["agree"] for r in scenes)
    clear = [r for r in scenes if not r["marginal"]]
    fam_stats = {}
    for fam in sorted({r["family"] for r in scenes}):
        rs = [r for r in scenes if r["family"] == fam]
        fam_stats[fam] = {
            "scenes": len(rs),
            "agree": sum(r["agree"] for r in rs),
            "marginal": sum(r["marginal"] for r in rs),
            "clear_cut_disagreements": sum(1 for r in rs if not r["agree"] and not r["marginal"]),
            "class_counts_engine": dict(Counter(c for r in rs for c in r["engine"].values())),
            "class_counts_mujoco": dict(Counter(c for r in rs for c in r["mujoco"].values())),
        }
    summary = {
        "scenes": n,
        "scene_agreement": n_agree / n,
        "scenes_agreeing": n_agree,
        "body_agreement": body_agree / body_total,
        "bodies": body_total,
        "gate": ">= 95 % scene-level outcome agreement with MuJoCo",
        "pass": n_agree / n >= 0.95,
        "marginal_scenes": sum(r["marginal"] for r in scenes),
        "clear_cut_scenes": len(clear),
        "clear_cut_agreement": (sum(r["agree"] for r in clear) / len(clear)) if clear else None,
        "suspect_disagreements": [r["id"] for r in disagreements if r["verdict"].startswith("SUSPECT")],
        "all_runs_scene_agreement": sum(r["variant_scene_agreement"] for r in scenes) / n,
        "families": fam_stats,
    }
    if bullet:
        bs = [r for r in scenes if "bullet" in r]
        summary["bullet_report_only"] = {
            "scenes": len(bs),
            "agree_with_engine": sum(r["bullet_agree_engine"] for r in bs),
            "agree_with_mujoco": sum(r["bullet_agree_mujoco"] for r in bs),
        }
    print(json.dumps({k: v for k, v in summary.items() if k != "families"}, indent=1))
    for fam, st in fam_stats.items():
        print(fam, st)

    if diag:
        write_json(RESULTS / f"t2_diag_{diag}.json", {"summary": summary, "disagreements": disagreements, "scenes": scenes})
        return
    # ---------------------------------------------------------------- evidence
    OUT.mkdir(parents=True, exist_ok=True)
    for old in OUT.glob("disagree_*.png"):
        old.unlink()
    for r in disagreements:
        vs = by_scene[r["id"]]
        nom = vs[0]
        d = nom["doc"]
        ef = engine_final(d)
        bounds = scene_bounds(d, [ef, nom["mj_final"]])
        hl = set(r["disagreeing_bodies"])
        fig = plt.figure(figsize=(12, 4.6), dpi=90)
        ax = fig.add_subplot(1, 3, 1, projection="3d")
        draw_scene(ax, d, None, title="initial", bounds=bounds)
        ax = fig.add_subplot(1, 3, 2, projection="3d")
        draw_scene(ax, d, ef, title="ours (forma-world), t = 8 s", highlight=hl, bounds=bounds)
        ax = fig.add_subplot(1, 3, 3, projection="3d")
        draw_scene(ax, d, nom["mj_final"], title="MuJoCo 4.1, t = 8 s", highlight=hl, bounds=bounds)
        lines = []
        for bn, det in r["disagreeing_bodies"].items():
            en, mn = det["engine_numbers"], det["mujoco_numbers"]
            lines.append(
                f"{bn} (red): ours {det['engine']} [disp {en['horiz_disp_m']:.2f} m, tilt {en['up_axis_tilt_deg']:.0f}°, low {en['lowest_point_m']:.2f} m]"
                f"  vs  MuJoCo {det['mujoco']} [disp {mn['horiz_disp_m']:.2f} m, tilt {mn['up_axis_tilt_deg']:.0f}°, low {mn['lowest_point_m']:.2f} m]"
                + ("\n    marginal, classes over 7 runs: " + str(det["variant_classes"]) if det["marginal"] else "\n    NOT marginal")
            )
        fig.suptitle(f"{r['id']} — {r['verdict']}", fontsize=11, x=0.01, ha="left")
        fig.text(0.01, 0.02, "\n".join(lines), fontsize=7, family="monospace", va="bottom")
        fig.subplots_adjust(left=0.0, right=1.0, top=0.86, bottom=0.14, wspace=0.02)
        fig.savefig(OUT / f"disagree_{r['id']}.png")
        plt.close(fig)

    # 12 representative agreeing scenes: prefer clear-cut, spread over families and classes
    agreeing = [r for r in scenes if r["agree"]]
    picks = []
    for fam in ["stack", "topple", "ramp", "tray", "shelf"]:
        cand = sorted(
            [r for r in agreeing if r["family"] == fam],
            key=lambda r: (r["marginal"], -len(set(r["engine"].values())), r["id"]),
        )
        picks.extend(cand[: 3 if fam in ("stack", "ramp") else 2])
    picks = picks[:12]
    fig = plt.figure(figsize=(18, 13), dpi=75)
    for i, r in enumerate(picks):
        nom = by_scene[r["id"]][0]
        d = nom["doc"]
        ef = engine_final(d)
        bounds = scene_bounds(d, [ef, nom["mj_final"]])
        for j, (fin, lab) in enumerate([(ef, "ours"), (nom["mj_final"], "MuJoCo")]):
            ax = fig.add_subplot(4, 6, 2 * i + j + 1, projection="3d")
            cls = Counter(r["engine"].values())
            draw_scene(ax, d, fin, title=f"{r['id']} {lab}" + (f"\n{dict(cls)}" if j == 0 else ""), bounds=bounds)
    fig.suptitle("T2: 12 agreeing scenes, final poses at t = 8 s (each pair: ours left, MuJoCo right)", fontsize=13, y=0.995)
    fig.subplots_adjust(left=0, right=1, top=0.94, bottom=0, wspace=0.02, hspace=0.3)
    fig.savefig(OUT / "agree_grid.png")
    plt.close(fig)

    write_json(RESULTS / "t2.json", {"summary": summary, "disagreements": disagreements, "scenes": scenes})


if __name__ == "__main__":
    args = sys.argv[1:]
    diag = None
    if "--diagnostic" in args:
        i = args.index("--diagnostic")
        diag = args[i + 1]
        del args[i : i + 2]
    main(args[0], args[1] if len(args) > 1 else None, diag)
