"""T36 report: summary table, time to equal noise, silhouette check and pictures from a run.sh
work directory.

usage: report.py <work_dir> <evidence_dir>     (a Python with numpy and Pillow)

Time to equal noise (stated metric): noise = RMS over pixels and channels of (A - B)/sqrt(2)
for two renders at the same spp with different seeds, divided by the mean pixel value (an
estimate of one image's relative per-pixel standard deviation; bias-free). The target is
Cycles' noise at its spp; each renderer needs spp_k = spp * (noise / target)^2 samples, and
time = build/sync + spp_k * ms_per_spp, where build/sync is our build time and, for Cycles,
its first 1-spp render minus one sample's time (scene sync + BVH build).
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
    open(os.path.join(ev, "summary.md"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
