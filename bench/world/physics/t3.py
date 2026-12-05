"""T3: oracle correctness — (a) mass properties vs trimesh + tetrahedra, (b) stability oracles
vs MuJoCo ground truth, (c) provenance tags.

Usage: python t3.py RAW/t3a.jsonl RAW/t3b.jsonl RAW/t3c.jsonl [RAW/t1.jsonl RAW/t2.jsonl]
Writes results/t3.json and evidence/t3/*.png.
"""

from __future__ import annotations

import json
import sys
from collections import Counter, defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import trimesh  # noqa: E402
from fractions import Fraction  # noqa: E402

from common import EVIDENCE, RESULTS, draw_scene, load_jsonl, pool_map, run_mujoco, scene_bounds, unstable, write_json  # noqa: E402

OUT = EVIDENCE / "t3"
GATE_MASS = 1e-6


# ---------------------------------------------------------------- (a) mass properties

def tet_reference(V, F, rho):
    """Signed-tetrahedron integration (independent of the engine's surface integrals)."""
    o = 0.5 * (V.min(0) + V.max(0))
    C0 = np.array([[2, 1, 1], [1, 2, 1], [1, 1, 2]]) / 120.0
    vol = 0.0
    m1 = np.zeros(3)
    C = np.zeros((3, 3))
    for f in F:
        A = np.c_[V[f[0]] - o, V[f[1]] - o, V[f[2]] - o]
        d = np.linalg.det(A)
        vol += d / 6.0
        m1 += d / 24.0 * A.sum(1)
        C += d * A @ C0 @ A.T
    if vol < 0:
        vol, m1, C = -vol, -m1, -C
    c = m1 / vol
    Cc = C - vol * np.outer(c, c)
    I = np.trace(Cc) * np.eye(3) - Cc
    return rho * vol, vol, c + o, rho * I


def exact_reference(V, F, rho):
    """Exact rational signed-tetrahedron integration (fractions.Fraction; float inputs are exact
    binary rationals, so the only rounding is the final conversion to float). Adjudicator added
    after the first run showed trimesh itself losing ~4e-6 to cancellation on a far-translated box."""
    Vq = [[Fraction(float(x)) for x in v] for v in V]
    vol = Fraction(0)
    m1 = [Fraction(0)] * 3
    C = [[Fraction(0)] * 3 for _ in range(3)]
    for f in F:
        a, b, c = Vq[f[0]], Vq[f[1]], Vq[f[2]]
        d = (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0]))
        vol += d / 6
        for i in range(3):
            m1[i] += d * (a[i] + b[i] + c[i]) / 24
        s_ = [a[i] + b[i] + c[i] for i in range(3)]
        for i in range(3):
            for j in range(3):
                C[i][j] += d * (s_[i] * s_[j] + a[i] * a[j] + b[i] * b[j] + c[i] * c[j]) / 120
    if vol < 0:
        vol, m1, C = -vol, [-x for x in m1], [[-x for x in r] for r in C]
    com = [x / vol for x in m1]
    Cc = [[C[i][j] - vol * com[i] * com[j] for j in range(3)] for i in range(3)]
    tr = Cc[0][0] + Cc[1][1] + Cc[2][2]
    rq = Fraction(float(rho))
    I = [[rq * ((tr if i == j else 0) - Cc[i][j]) for j in range(3)] for i in range(3)]
    return float(rq * vol), float(vol), np.array([float(x) for x in com]), np.array([[float(x) for x in r] for r in I])


def mass_case(rec):
    V = np.asarray(rec["mesh"]["verts"], float)
    F = np.asarray(rec["mesh"]["tris"], int)
    rho = rec["density"]
    eng = rec["engine"]
    tm = trimesh.Trimesh(V, F, process=False)
    if tm.volume < 0:
        tm.invert()
    tm.density = rho
    ref = {"mass": tm.mass, "volume": tm.volume, "com": np.asarray(tm.center_mass), "I": np.asarray(tm.moment_inertia)}
    tmass, tvol, tcom, tI = tet_reference(V, F, rho)
    diag = float(np.linalg.norm(V.max(0) - V.min(0)))
    ecom = np.asarray(eng["com"], float)
    eI = np.asarray(eng["inertia_about_com_mesh_axes"], float)

    def errs(r_mass, r_vol, r_com, r_I):
        return {
            "mass_rel": abs(eng["mass"] - r_mass) / abs(r_mass),
            "volume_rel": abs(eng["volume"] - r_vol) / abs(r_vol),
            "com_rel_bbox": float(np.linalg.norm(ecom - r_com) / diag),
            "inertia_rel_fro": float(np.linalg.norm(eI - r_I) / np.linalg.norm(r_I)),
        }

    e_tm = errs(ref["mass"], ref["volume"], ref["com"], ref["I"])
    e_tet = errs(tmass, tvol, tcom, tI)
    xmass, xvol, xcom, xI = exact_reference(V, F, rho)
    e_exact = errs(xmass, xvol, xcom, xI)
    diagq = diag

    def ref_err(r_com, r_I):
        return {
            "com_rel_bbox": float(np.linalg.norm(r_com - xcom) / diagq),
            "inertia_rel_fro": float(np.linalg.norm(r_I - xI) / np.linalg.norm(xI)),
        }

    worst = max(max(e_tm.values()), max(e_tet.values()))
    worst_exact = max(e_exact.values())
    tm_proc = trimesh.Trimesh(V, F, process=True)
    return {
        "id": rec["id"],
        "triangles": len(F),
        "density": rho,
        "engine_how": eng["how"],
        "trimesh_watertight": bool(tm_proc.is_watertight),
        "err_vs_trimesh": e_tm,
        "err_vs_tetrahedra": e_tet,
        "err_vs_exact_rational": e_exact,
        "reference_err_vs_exact": {"trimesh": ref_err(ref["com"], ref["I"]), "tetrahedra_float": ref_err(tcom, tI)},
        "worst": worst,
        "pass": worst <= GATE_MASS,
        "worst_vs_exact": worst_exact,
        "pass_adjudicated": worst_exact <= GATE_MASS,
        "frame": "inertia about the COM, mesh axes; COM in mesh coordinates",
    }


# ---------------------------------------------------------------- (b) stability

def _gt(doc):
    r = run_mujoco(doc, duration=doc["duration"], sample_fps=2.0)
    u, m = unstable(doc, r["final"])
    return {"unstable": u, "moved": m, "final": r["final"]}


FAIL_STATIC = {"TOPPLES", "SLIDES", "FLOATING", "UNSUPPORTED", "PENETRATES"}
DYN_UNSTABLE = {"SIM_SLIDES", "SIM_TOPPLES", "SIM_FALLS", "SIM_UNSETTLED"}


def confusion(pred, truth):
    tp = sum(p and t for p, t in zip(pred, truth))
    fp = sum(p and not t for p, t in zip(pred, truth))
    fn = sum((not p) and t for p, t in zip(pred, truth))
    tn = sum((not p) and (not t) for p, t in zip(pred, truth))
    prec = tp / (tp + fp) if tp + fp else None
    rec = tp / (tp + fn) if tp + fn else None
    return {"tp": tp, "fp": fp, "fn": fn, "tn": tn, "precision": prec, "recall": rec, "n": len(pred)}


def plot_confusion(ax, c, title):
    M = np.array([[c["tp"], c["fn"]], [c["fp"], c["tn"]]])
    ax.imshow(M, cmap="Blues", vmin=0, vmax=max(1, M.max()))
    for i in range(2):
        for j in range(2):
            ax.text(j, i, str(M[i, j]), ha="center", va="center", fontsize=16, color="white" if M[i, j] > M.max() * 0.6 else "#111")
    ax.set_xticks([0, 1])
    ax.set_xticklabels(["pred unstable", "pred stable"])
    ax.set_yticks([0, 1])
    ax.set_yticklabels(["MuJoCo unstable", "MuJoCo stable"])
    p = "n/a" if c["precision"] is None else f"{c['precision']:.3f}"
    r = "n/a" if c["recall"] is None else f"{c['recall']:.3f}"
    ok = c["precision"] is not None and c["recall"] is not None and c["precision"] >= 0.95 and c["recall"] >= 0.95
    ax.set_title(f"{title}\nprecision {p}  recall {r}  (gate ≥ 0.95: {'PASS' if ok else 'FAIL'})", fontsize=9)


# ---------------------------------------------------------------- (c) provenance

def mesh_may_be_exact(V, F):
    tm = trimesh.Trimesh(np.asarray(V, float), np.asarray(F, int), process=True)
    return bool(tm.is_watertight and tm.is_winding_consistent and abs(tm.volume) > 1e-12)


def main(pa, pb, pc, p1=None, p2=None):
    OUT.mkdir(parents=True, exist_ok=True)
    # (a)
    recs = load_jsonl(pa)
    mrows = [mass_case(r) for r in recs]
    worst = max(r["worst"] for r in mrows)
    a_summary = {
        "meshes": len(mrows),
        "worst_error": worst,
        "worst_case": max(mrows, key=lambda r: r["worst"])["id"],
        "gate": "every error <= 1e-6 (mass, volume, COM/bbox, inertia Frobenius)",
        "pass": all(r["pass"] for r in mrows),
        "gate_as_preregistered": "max over trimesh and float-tetrahedra references",
        "adjudicated": {
            "rule_added_after_first_run": "engine compared with an exact rational (Fraction) integration of the same mesh; "
            "added because the strict failure is trimesh's own cancellation error, see reference_err_vs_exact",
            "worst_error_vs_exact": max(r["worst_vs_exact"] for r in mrows),
            "worst_case": max(mrows, key=lambda r: r["worst_vs_exact"])["id"],
            "pass": all(r["pass_adjudicated"] for r in mrows),
            "worst_trimesh_error_vs_exact": max(max(r["reference_err_vs_exact"]["trimesh"].values()) for r in mrows),
        },
        "strict_failures": [r["id"] for r in mrows if not r["pass"]],
        "all_tagged_exact": all(r["engine_how"]["tag"] == "exact" for r in mrows),
    }
    print("T3a", a_summary)
    fig, ax = plt.subplots(figsize=(9, 4.6), dpi=100)
    xs = np.arange(len(mrows))
    for k, (key, col, mk) in enumerate([("mass_rel", "#257de0", "o"), ("com_rel_bbox", "#f47230", "s"), ("inertia_rel_fro", "#00b894", "^")]):
        ys = [max(r["err_vs_trimesh"][key], r["err_vs_tetrahedra"][key], 1e-18) for r in mrows]
        ax.semilogy(xs, ys, mk, ms=5, color=col, mfc="none", label=key.replace("_", " ") + " vs trimesh/float tets (pre-registered)")
        ye = [max(r["err_vs_exact_rational"][key], 1e-18) for r in mrows]
        ax.semilogy(xs, ye, mk, ms=4, color=col, label=key.replace("_", " ") + " vs exact rational")
    ax.axhline(GATE_MASS, color="#c62828", ls="--", lw=1.5, label="gate 1e-6")
    ax.set_xticks(xs)
    ax.set_xticklabels([r["id"] for r in mrows], rotation=75, fontsize=6)
    ax.set_ylabel("relative error of engine")
    adj = a_summary["adjudicated"]
    ax.set_title(
        f"T3a mass properties, {len(mrows)} closed meshes. Pre-registered (vs trimesh / float tets): worst {worst:.1e} "
        f"{'PASS' if a_summary['pass'] else 'FAIL'} ({', '.join(a_summary['strict_failures']) or 'none'})\n"
        f"Adjudicated vs exact rational integration: worst {adj['worst_error_vs_exact']:.1e} {'PASS' if adj['pass'] else 'FAIL'}; "
        f"trimesh's own error vs exact up to {adj['worst_trimesh_error_vs_exact']:.1e}",
        fontsize=9, loc="left")
    ax.grid(True, color="#e6e6e6", lw=0.6)
    ax.legend(fontsize=7, loc="upper center", ncol=3, framealpha=0.95)
    ax.set_ylim(1e-18, 1e1)
    fig.tight_layout()
    fig.savefig(OUT / "mass_errors.png")
    plt.close(fig)

    # (b)
    docs = load_jsonl(pb)
    print(f"T3b: {len(docs)} MuJoCo rollouts …")
    gts = pool_map(_gt, docs)
    groups = defaultdict(dict)
    for d, g in zip(docs, gts):
        groups[d["id"]][d["variant"]] = (d, g)
    rows = []
    for sid in sorted(groups, key=lambda s: s):
        vs = groups[sid]
        d, g = vs[0]
        eng = d["engine"]
        st_codes = [f["code"] for f in eng["static"]["findings"] if f["severity"] == "fail"]
        warn_codes = [f["code"] for f in eng["static"]["findings"] if f["severity"] != "fail"]
        dyn_codes = [f["code"] for f in eng["dynamic"]["findings"]]
        truth_all = [vs[v][1]["unstable"] for v in sorted(vs)]
        rows.append(
            {
                "id": sid,
                "family": d["family"],
                "meta": d["meta"],
                "truth_unstable": g["unstable"],
                "truth_moved": g["moved"],
                "marginal": len(set(truth_all)) > 1,
                "truth_variants_unstable": sum(truth_all),
                "static_pred_unstable": any(c in FAIL_STATIC for c in st_codes),
                "static_fail_codes": st_codes,
                "static_warn_codes": warn_codes,
                "static_undetermined": "STATIC_UNDETERMINED" in warn_codes,
                "static_details": eng["static"]["details"],
                "dynamic_pred_unstable": any(c in DYN_UNSTABLE for c in dyn_codes),
                "dynamic_codes": dyn_codes,
                "dynamic_ensemble": eng["dynamic"]["ensemble"],
                "dynamic_nominal": eng["dynamic"]["nominal"],
                "static_ms": eng["static"]["wall_ms"],
                "dynamic_ms": eng["dynamic"]["wall_ms"],
            }
        )
    truth = [r["truth_unstable"] for r in rows]
    c_static = confusion([r["static_pred_unstable"] for r in rows], truth)
    c_dyn = confusion([r["dynamic_pred_unstable"] for r in rows], truth)
    clear = [r for r in rows if not r["marginal"]]
    ct = [r["truth_unstable"] for r in clear]
    c_static_clear = confusion([r["static_pred_unstable"] for r in clear], ct)
    c_dyn_clear = confusion([r["dynamic_pred_unstable"] for r in clear], ct)

    def gate(c):
        return c["precision"] is not None and c["recall"] is not None and c["precision"] >= 0.95 and c["recall"] >= 0.95

    fam = {}
    for f_ in sorted({r["family"] for r in rows}):
        rs = [r for r in rows if r["family"] == f_]
        tr = [r["truth_unstable"] for r in rs]
        fam[f_] = {
            "n": len(rs),
            "truth_unstable": sum(tr),
            "marginal": sum(r["marginal"] for r in rs),
            "static": confusion([r["static_pred_unstable"] for r in rs], tr),
            "dynamic": confusion([r["dynamic_pred_unstable"] for r in rs], tr),
        }
    b_summary = {
        "placements": len(rows),
        "truth_unstable": sum(truth),
        "marginal": sum(r["marginal"] for r in rows),
        "static": {**c_static, "pass": gate(c_static), "undetermined_abstentions": sum(r["static_undetermined"] for r in rows)},
        "dynamic": {**c_dyn, "pass": gate(c_dyn)},
        "static_clear_cut_only": c_static_clear,
        "dynamic_clear_cut_only": c_dyn_clear,
        "families": fam,
        "static_ms_median": float(np.median([r["static_ms"] for r in rows])),
        "dynamic_ms_median": float(np.median([r["dynamic_ms"] for r in rows])),
    }
    print("T3b static", b_summary["static"])
    print("T3b dynamic", b_summary["dynamic"])
    print("T3b clear-cut static", c_static_clear, "dynamic", c_dyn_clear)
    for f_, v in fam.items():
        print(f_, "n", v["n"], "unstable", v["truth_unstable"], "marg", v["marginal"], "static", {k: v["static"][k] for k in ("tp", "fp", "fn", "tn")}, "dyn", {k: v["dynamic"][k] for k in ("tp", "fp", "fn", "tn")})

    fig, axs = plt.subplots(2, 2, figsize=(10, 8.6), dpi=100)
    plot_confusion(axs[0, 0], c_static, "stable_static (all 200)")
    plot_confusion(axs[0, 1], c_dyn, "dynamic stable() (all 200)")
    plot_confusion(axs[1, 0], c_static_clear, f"stable_static (clear-cut {len(clear)})")
    plot_confusion(axs[1, 1], c_dyn_clear, f"dynamic stable() (clear-cut {len(clear)})")
    fig.suptitle("T3b: stability oracles vs MuJoCo 5 s rollout (positive = unstable: moved > 1 cm or rotated > 0.1 rad)", fontsize=10)
    fig.tight_layout()
    fig.savefig(OUT / "confusion.png")
    plt.close(fig)

    # gallery of misclassified placements
    for old in OUT.glob("misclassified_*.png"):
        old.unlink()
    wrong = []
    for r in rows:
        for which in ("static", "dynamic"):
            if r[f"{which}_pred_unstable"] != r["truth_unstable"]:
                wrong.append((which, r))
    for which in ("static", "dynamic"):
        ws = [r for w, r in wrong if w == which]
        per = 10
        for page in range(0, len(ws), per):
            chunk = ws[page : page + per]
            nrow = (len(chunk) + 1) // 2
            fig = plt.figure(figsize=(20, 3.3 * nrow + 0.6), dpi=70)
            gs = fig.add_gridspec(nrow, 6, width_ratios=[1, 1, 1.9, 1, 1, 1.9], wspace=0.02, hspace=0.15)
            for i, r in enumerate(chunk):
                d, g = groups[r["id"]][0]
                bd = scene_bounds(d, [g["final"]])
                row, col = i // 2, 3 * (i % 2)
                ax = fig.add_subplot(gs[row, col], projection="3d")
                draw_scene(ax, d, None, title=f"{r['id']}: placement", bounds=bd)
                ax = fig.add_subplot(gs[row, col + 1], projection="3d")
                draw_scene(ax, d, g["final"], title="MuJoCo after 5 s", bounds=bd)
                mv = max(r["truth_moved"].values(), key=lambda t: t[0])
                lines = [
                    f"{r['id']}  [{'MARGINAL: ' + str(r['truth_variants_unstable']) + '/7 variants unstable' if r['marginal'] else 'clear-cut'}]",
                    f"MuJoCo: {'UNSTABLE' if r['truth_unstable'] else 'stable'} (max disp {mv[0] * 100:.1f} cm, rot {np.degrees(mv[1]):.1f}°)",
                    f"stable_static: {'unstable' if r['static_pred_unstable'] else 'stable'} {r['static_fail_codes'] + r['static_warn_codes']}",
                ]
                for x in r["static_details"]:
                    m = ("%.1f mm" % (1e3 * x["margin"])) if x["margin"] is not None else "none"
                    sl = f", slope {x['slope_deg']:.1f}°, μ {x['mu']:.2f}" if x["slope_deg"] > 0.5 and x["mu"] is not None else ""
                    lines.append(f"   {x['body']}: margin {m}{sl}")
                lines.append(f"stable(): {'unstable' if r['dynamic_pred_unstable'] else 'stable'} (64-rollout majority per body)")
                for e in r["dynamic_ensemble"]:
                    cnt = ", ".join(f"{k} {c}" for k, c in zip(["rests", "slides", "topples", "falls", "moving"], e["counts"]) if c)
                    lines.append(f"   {e['body']}: {e['majority']} ({cnt})")
                tax = fig.add_subplot(gs[row, col + 2])
                tax.axis("off")
                tax.text(0.0, 0.92, "\n".join(lines), fontsize=8, family="monospace", va="top", transform=tax.transAxes)
            fig.suptitle(
                f"T3b placements misclassified by {'stable_static' if which == 'static' else 'dynamic stable()'} "
                f"(positive = unstable: moved > 1 cm or rotated > 0.1 rad in MuJoCo within 5 s)",
                fontsize=12, x=0.01, ha="left", y=0.995)
            fig.subplots_adjust(left=0.0, right=1.0, top=1 - 0.5 / (3.3 * nrow + 0.6), bottom=0.0)
            fig.savefig(OUT / f"misclassified_{which}_{page // per + 1}.png")
            plt.close(fig)

    # (c) provenance
    checks = []

    def chk(kind, ident, tag, must_not_exact, ok_extra=True, note=""):
        has = tag in ("exact", "simulated", "estimated")
        ok = has and not (must_not_exact and tag == "exact") and ok_extra
        checks.append({"kind": kind, "id": ident, "tag": tag, "must_not_be_exact": must_not_exact, "ok": ok, "note": note})

    for rec in recs:
        ex = mesh_may_be_exact(rec["mesh"]["verts"], rec["mesh"]["tris"])
        chk("mass_answer", rec["id"], rec["engine"]["how"]["tag"], not ex)
    observations = []
    for rec in load_jsonl(pc):
        if "mesh" in rec:
            ex = mesh_may_be_exact(rec["mesh"]["verts"], rec["mesh"]["tris"])
            tag = rec["engine"]["how"]["tag"]
            note = rec.get("class", "")
            chk("mass_answer", rec["id"], tag, not ex, note=note)
            for q in ("mass", "com", "inertia"):
                chk(f"oracle_{q}", rec["id"], rec["oracle_answers"][q]["tag"], not ex, ok_extra=rec["oracle_answers"][q]["tag"] == tag)
            if rec.get("class") == "self_intersecting":
                V = np.asarray(rec["mesh"]["verts"], float)
                F = np.asarray(rec["mesh"]["tris"], int)
                observations.append(
                    {
                        "id": rec["id"],
                        "what": "two overlapping closed boxes in one mesh: tagged exact, volume is the sum of both shells (overlap counted twice); true solid volume differs. Documented in world/mass.rs ('Self-intersection is not detected'), not caught by the tag.",
                        "engine_volume": rec["engine"]["volume"],
                        "true_union_volume": 0.4 * 0.4 * 0.6,
                        "trimesh_is_watertight": bool(trimesh.Trimesh(V, F, process=True).is_watertight),
                    }
                )
            if rec.get("class") == "closed" and tag != "exact":
                observations.append({"id": rec["id"], "what": "closed mesh not tagged exact (over-conservative)", "tag": tag})
        else:
            for f in rec.get("static_findings", []):
                must = rec.get("mass_how", {}).get("tag", "exact") != "exact"
                chk("static_finding", f"{rec['id']}:{f['code']}", f["how"]["tag"], must)
            for f in rec.get("dynamic_findings", []):
                chk("dynamic_finding", f"{rec['id']}:{f['code']}", f["how"]["tag"], True, ok_extra=f["how"]["tag"] == "simulated")
            if rec["id"] == "silent_stable_scene":
                observations.append(
                    {
                        "id": rec["id"],
                        "what": "a clearly stable scene: stable_static and stable() return an empty Report — the 'stable' answer itself carries no provenance (Report has no provenance field; only findings do). The underlying settle/ensemble reports are tagged simulated.",
                        "static_findings": len(rec["static_findings"]),
                        "dynamic_findings": len(rec["dynamic_findings"]),
                    }
                )
    for r, (sid) in zip(rows, [r["id"] for r in rows]):
        d, _ = groups[sid][0]
        mass_tag = {b["name"]: b["mass_how"]["tag"] for b in d["bodies"]}
        for f in d["engine"]["static"]["findings"]:
            chk("static_finding", f"{sid}:{f['code']}:{f['subject']}", f["how"]["tag"], mass_tag.get(f["subject"], "exact") != "exact")
        for f in d["engine"]["dynamic"]["findings"]:
            chk("dynamic_finding", f"{sid}:{f['code']}:{f['subject']}", f["how"]["tag"], True, ok_extra=f["how"]["tag"] == "simulated")
        for det in d["engine"]["static"]["details"]:
            chk("static_body_analysis", f"{sid}:{det['body']}", det["how"]["tag"], mass_tag.get(det["body"], "exact") != "exact")
        chk("settle_report", sid, d["engine"]["dynamic"]["nominal_how"]["tag"], True, ok_extra=d["engine"]["dynamic"]["nominal_how"]["tag"] == "simulated")
        chk("ensemble_report", sid, d["engine"]["dynamic"]["ensemble_how"]["tag"], True, ok_extra=d["engine"]["dynamic"]["ensemble_how"]["tag"] == "simulated")
    for path, kind in ((p1, "t1_trajectory"), (p2, "t2_trajectory")):
        if path:
            for d in load_jsonl(path):
                pv = d["engine"]["provenance"]
                chk(kind, f"{d['id']}#{d['variant']}", pv["tag"] if pv else None, True, ok_extra=bool(pv) and pv["tag"] == "simulated")
    nok = [c for c in checks if not c["ok"]]
    c_summary = {
        "answers_checked": len(checks),
        "labelled": sum(c["tag"] in ("exact", "simulated", "estimated") for c in checks),
        "violations": len(nok),
        "violation_list": nok[:50],
        "by_kind": dict(Counter(c["kind"] for c in checks)),
        "tags": dict(Counter(c["tag"] for c in checks)),
        "gate": "100 % labelled and no non-exact answer tagged exact",
        "pass": not nok,
        "observations": observations,
    }
    print("T3c", {k: v for k, v in c_summary.items() if k not in ("violation_list", "observations")})
    for o in observations:
        print("  obs:", o["id"], o["what"][:90])

    write_json(
        RESULTS / "t3.json",
        {"a_mass_properties": {"summary": a_summary, "rows": mrows}, "b_stability": {"summary": b_summary, "rows": rows}, "c_provenance": c_summary},
    )


if __name__ == "__main__":
    main(*sys.argv[1:])
