"""T36 report: summary table, time to equal noise, silhouette check and pictures from a run.sh
work directory.

usage: report.py <work_dir> <evidence_dir>     (a Python with numpy and Pillow)

Time to equal noise (stated metric): noise = RMS over pixels and channels of (A - B)/sqrt(2)
for two renders at the same spp with different seeds, divided by the mean pixel value (an
estimate of one image's relative per-pixel standard deviation; bias-free). The target is
Cycles' noise at its spp; each renderer needs spp_k = spp * (noise / target)^2 samples, and
time = build/sync + spp_k * ms_per_spp, where build/sync is our build time and, for Cycles,
its first 1-spp render minus one sample's time (scene sync + BVH build).

Equal error (run.sh --ref-spp R: every renderer and mode also writes a converged image at R
spp). Seed-to-seed noise ignores bias, so two further rows:
* own reference: each renderer's 16-spp image against its own converged image; ours needs
  n = 16·(e_ours / e_cycles)² spp to reach Cycles' 16-spp error;
* common reference (Cycles' converged image): ours' error at n spp is
  sqrt(σ²/n + bias² + r²) with σ its per-sample noise, bias the systematic difference of the
  two converged images (their own residual noise removed) and r the reference's noise; n is
  solved for Cycles' 16-spp error, or reported unreachable when the bias alone exceeds it.
The converged images' mean ratio and per-quadrant ratios are reported for the bias.
"""
import json
import os
import sys

import numpy as np
from PIL import Image, ImageDraw


def pfm(p):
    with open(p, "rb") as f:
        f.readline()
        w, h = map(int, f.readline().split())
        s = float(f.readline())
        a = np.frombuffer(f.read(), dtype="<f4").reshape(h, w, 3)
    return a[::-1] if s < 0 else a


def srgb(a):
    a = np.clip(a, 0.0, 1.0)
    return np.where(a <= 0.0031308, 12.92 * a, 1.055 * np.power(a, 1 / 2.4) - 0.055)


def png(a):
    return Image.fromarray((srgb(a) * 255 + 0.5).astype(np.uint8))


def label(img, text):
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, 8 * len(text) + 8, 16], fill=(0, 0, 0))
    d.text((4, 2), text, fill=(255, 255, 255))
    return img


def rows(path):
    out = []
    if os.path.exists(path):
        for line in open(path):
            line = line.strip()
            if line.startswith("{"):
                out.append(json.loads(line))
    return out


def main():
    work, ev = sys.argv[1], sys.argv[2]
    os.makedirs(ev, exist_ok=True)
    summary = {}
    for s in ["machine", "warehouse", "street"]:
        ours = {r["mode"]: r for r in rows(os.path.join(work, f"results_ours_{s}.jsonl"))}
        cyc = rows(os.path.join(work, f"results_cycles_{s}.jsonl"))
        cyc = cyc[-1] if cyc else None
        if not ours and not cyc:
            continue
        entry = {"ours": ours, "cycles": cyc}
        if cyc:
            target = cyc["noise_rel"]
            cyc_build = cyc["first_render_ms"] - cyc["ms_per_spp"]
            entry["target_noise"] = target
            entry["cycles_time_to_noise_ms"] = cyc_build + cyc["spp"] * cyc["ms_per_spp"]
            entry["cycles_build_ms"] = cyc_build
            for mode, r in ours.items():
                if "noise_rel" not in r:
                    continue
                spp_k = r["spp"] * (r["noise_rel"] / target) ** 2
                r["time_to_noise_ms"] = r["build_ms"] + spp_k * r["ms_per_spp"]
                r["spp_to_noise"] = spp_k
        # Equal error against converged references (own and common).
        cref_p = os.path.join(work, "img", f"{s}_cycles_ref.pfm")
        c16_p = os.path.join(work, "img", f"{s}_cycles.pfm")
        if cyc and os.path.exists(cref_p) and os.path.exists(c16_p):
            cref, c16 = pfm(cref_p).astype(np.float64), pfm(c16_p).astype(np.float64)
            R = cyc["ref_spp"]
            m = cref.mean()
            rel = lambda a, b: float(np.sqrt(np.mean((a - b) ** 2)) / m)  # noqa: E731
            sig_c = cyc["noise_rel"] * np.sqrt(cyc["spp"])
            nref_c = sig_c / np.sqrt(R)
            e_c = rel(c16, cref)
            entry["cycles_err16_vs_own_ref"] = e_c
            cyc_t = entry["cycles_time_to_noise_ms"]
            refs = {}
            for mode, r in ours.items():
                o16_p = os.path.join(work, "img", f"{s}_{mode}.pfm")
                oref_p = os.path.join(work, "img", f"{s}_{mode}_ref.pfm")
                if "noise_rel" not in r or not (os.path.exists(o16_p) and os.path.exists(oref_p)):
                    continue
                o16, oref = pfm(o16_p).astype(np.float64), pfm(oref_p).astype(np.float64)
                if np.mean((oref - cref[::-1]) ** 2) < np.mean((oref - cref) ** 2):
                    raise SystemExit(f"{s}: image orientation differs between renderers")
                refs[mode] = oref
                sig_o = r["noise_rel"] * np.sqrt(r["spp"])
                nref_o = sig_o / np.sqrt(r["ref_spp"])
                e_o_own = rel(o16, oref)
                n_own = r["spp"] * (e_o_own / e_c) ** 2
                bias2 = max(rel(oref, cref) ** 2 - nref_c**2 - nref_o**2, 0.0)
                room = e_c**2 - bias2 - nref_c**2
                n_common = sig_o**2 / room if room > 0 else None
                h, w = cref.shape[:2]
                quads = {
                    q: float(oref[sl].mean() / cref[sl].mean())
                    for q, sl in [
                        ("upper-left", np.s_[: h // 2, : w // 2]),
                        ("upper-right", np.s_[: h // 2, w // 2:]),
                        ("lower-left", np.s_[h // 2:, : w // 2]),
                        ("lower-right", np.s_[h // 2:, w // 2:]),
                    ]
                }
                r["converged_mean_ratio"] = float(oref.mean() / m)
                r["converged_quadrant_ratio"] = quads
                r["converged_rms_rel"] = rel(oref, cref)
                r["bias_rms_rel"] = float(np.sqrt(bias2))
                r["err16_vs_own_ref"] = e_o_own
                r["spp_to_err_own"] = n_own
                r["time_to_err_own_ms"] = r["build_ms"] + n_own * r["ms_per_spp"]
                r["ratio_own"] = cyc_t / r["time_to_err_own_ms"]
                r["spp_to_err_common"] = n_common
                if n_common is not None:
                    r["time_to_err_common_ms"] = r["build_ms"] + n_common * r["ms_per_spp"]
                    r["ratio_common"] = cyc_t / r["time_to_err_common_ms"]
            # LOD: noise-free error of the LOD image (independent converged images; flat and
            # two-level converge to the same image, so their difference is the noise floor).
            if all(k in refs for k in ("flat", "two", "lod")):
                mse = lambda a, b: float(np.mean((a - b) ** 2))  # noqa: E731
                floor = mse(refs["flat"], refs["two"])
                lm = mse(refs["lod"], refs["two"])
                entry["lod_converged_mse"] = max(lm - floor, 0.0)
                entry["lod_converged_loss_db"] = float(10 * np.log10(lm / floor))
        # Silhouette: moving-part masks, ours two-level vs Cycles (16-spp alpha, 0.5 threshold).
        mo = os.path.join(work, "img", f"{s}_two_mask.pfm")
        mc = os.path.join(work, "img", f"{s}_cycles_mask.pfm")
        if os.path.exists(mo) and os.path.exists(mc):
            a = pfm(mo)[:, :, 0] > 0.5
            b = pfm(mc)[:, :, 0] > 0.5
            entry["silhouette_disagree_frac"] = float(np.mean(a != b))
            entry["silhouette_iou"] = float(np.sum(a & b) / max(np.sum(a | b), 1))
        # Pictures: ours (two-level) | Cycles, and the LOD view.
        po = os.path.join(work, "img", f"{s}_two.pfm")
        pc = os.path.join(work, "img", f"{s}_cycles.pfm")
        if os.path.exists(po) and os.path.exists(pc):
            a, b = pfm(po), pfm(pc)
            side = Image.new("RGB", (a.shape[1] * 2 + 4, a.shape[0]), (255, 255, 255))
            side.paste(label(png(a), f"ours two-level {ours.get('two', {}).get('spp', '')} spp"), (0, 0))
            side.paste(label(png(b), f"Cycles CPU {cyc['spp'] if cyc else ''} spp"), (a.shape[1] + 4, 0))
            side.save(os.path.join(ev, f"{s}_ours_vs_cycles.png"))
        lod = os.path.join(work, "img", f"{s}_lod_lod.png")
        if os.path.exists(lod):
            Image.open(lod).save(os.path.join(ev, f"{s}_lod_levels.png"))
        summary[s] = entry
    json.dump(summary, open(os.path.join(ev, "summary.json"), "w"), indent=1)
    # Markdown table.
    lines = [
        "| scene | renderer | load ms | build ms | peak RSS MB | TTFP ms | ms/spp | noise@16 | time to Cycles' noise ms | anim frame ms (mean) | accel share |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    f = lambda x, d=1: "—" if x is None else (f"{x:.{d}f}" if isinstance(x, (int, float)) else str(x))
    for s, e in summary.items():
        for mode in ["flat", "two", "lod"]:
            r = e["ours"].get(mode)
            if not r:
                continue
            if "skipped" in r:
                lines.append(f"| {s} | ours {mode} | skipped: {r['skipped']} | | | | | | | | |")
                continue
            lines.append(
                f"| {s} | ours {mode} | {f(r.get('load_ms'))} | {f(r.get('build_ms'))} | {f(r.get('peak_rss_mb'), 0)} | {f(r.get('ttfp_ms'))} | {f(r.get('ms_per_spp'))} | {f(r.get('noise_rel'), 4)} | {f(r.get('time_to_noise_ms'), 0)} | {f(r.get('anim_frame_ms_mean'))} | {f(r.get('anim_accel_share'), 4)} |"
            )
        c = e.get("cycles")
        if c:
            lines.append(
                f"| {s} | Cycles CPU | {f(c.get('load_ms'))} | {f(e.get('cycles_build_ms'))} (sync+BVH) | {f(c.get('peak_rss_mb'), 0)} | {f(c.get('ttfp_ms'))} | {f(c.get('ms_per_spp'))} | {f(c.get('noise_rel'), 4)} | {f(e.get('cycles_time_to_noise_ms'), 0)} | {f(c.get('anim_frame_ms_mean'))} | — |"
            )
    lines += [
        "",
        "Equal error against converged references (16 spp, Cycles' error as the target):",
        "",
        "| scene | ours mode | converged mean ratio ours/Cycles | systematic RMS (rel.) | spp to Cycles' error (own ref) | ratio (own ref) | spp to Cycles' error (Cycles ref) | ratio (Cycles ref) |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for s, e in summary.items():
        for mode in ["flat", "two", "lod"]:
            r = e["ours"].get(mode)
            if not r or "converged_mean_ratio" not in r:
                continue
            nc = r.get("spp_to_err_common")
            lines.append(
                f"| {s} | {mode} | {r['converged_mean_ratio']:.4f} | {r['bias_rms_rel']:.4f} | {r['spp_to_err_own']:.1f} | {r['ratio_own']:.2f}× | {'unreachable (bias)' if nc is None else f'{nc:.1f}'} | {'—' if nc is None else format(r['ratio_common'], '.2f') + '×'} |"
            )
        if "lod_converged_loss_db" in e:
            lines.append(
                f"| {s} | lod (converged) | noise-free LOD MSE {e['lod_converged_mse']:.2e}, loss at the reference spp {e['lod_converged_loss_db']:.2f} dB | | | | | |"
            )
    open(os.path.join(ev, "summary.md"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
