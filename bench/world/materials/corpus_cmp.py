# SPDX-License-Identifier: GPL-3.0-or-later
"""Per-material metrics of a corpus grid (``corpus.py``) against Cycles, plus a contact sheet.

    python -I corpus_cmp.py LAYOUT.json OURS.exr CYCLES.exr [--floor CYCLES_SEED2.exr]
                            [--json OUT.json] [--sheet OUT.png] [--scale N]

For every ball (pixels inside its circle shrunk by 1.5 px, so silhouette pixels where the
pixel filter mixes in the background are excluded): luminance ratio ours/Cycles (the bias),
FLIP (LDR, flip-evaluator) and PSNR on sRGB display values, both images with the same display
gain (key 0.18 over all ball pixels of the Cycles image, no exposure matching), and the same
FLIP for a second Cycles seed (the noise floor) when given. The sheet is [ours | Cycles |
FLIP error map] of the whole frame with that gain.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from contact import png  # noqa: E402
from imgcmp import lum, oetf, read  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layout")
    ap.add_argument("ours")
    ap.add_argument("ref")
    ap.add_argument("--floor")
    ap.add_argument("--json")
    ap.add_argument("--sheet")
    ap.add_argument("--scale", type=int, default=1)
    a = ap.parse_args()
    import flip_evaluator as flip

    balls = json.load(open(a.layout))["balls"]
    ours, ref = read(a.ours), read(a.ref)
    floor = read(a.floor) if a.floor else None
    h, w, _ = ref.shape
    yy, xx = np.mgrid[0:h, 0:w] + 0.5
    masks = [((xx - b["x"]) ** 2 + (yy - b["y"]) ** 2) < (b["r"] - 1.5) ** 2 for b in balls]
    allm = np.any(masks, axis=0)
    gain = 0.18 / max(float(lum(ref)[allm].mean()), 1e-30)
    disp = lambda img: oetf(img * gain).astype(np.float32)  # noqa: E731
    dref = disp(ref)
    err = np.asarray(flip.evaluate(dref, disp(ours), "LDR")[0], np.float32)
    ferr = np.asarray(flip.evaluate(dref, disp(floor), "LDR")[0], np.float32) if floor is not None else None
    rows = []
    for b, m in zip(balls, masks):
        lo, lr = float(lum(ours)[m].mean()), float(lum(ref)[m].mean())
        d = (np.clip(disp(ours)[m], 0, 1) - np.clip(dref[m], 0, 1)) ** 2
        mse = float(d.mean())
        row = {
            "material": b["material"],
            "lum_ratio": lo / max(lr, 1e-30),
            "flip": float(err[m].mean()),
            "psnr": 10 * math.log10(1.0 / mse) if mse > 0 else float("inf"),
            "pixels": int(m.sum()),
        }
        if ferr is not None:
            row["flip_floor"] = float(ferr[m].mean())
        rows.append(row)
    flips = [r["flip"] for r in rows]
    summary = {
        "mean_flip": float(np.mean(flips)),
        "median_flip": float(np.median(flips)),
        "max_flip": float(np.max(flips)),
        "mean_lum_ratio": float(np.mean([r["lum_ratio"] for r in rows])),
        "frame_lum_ratio": float(lum(ours)[allm].mean() / lum(ref)[allm].mean()),
    }
    if ferr is not None:
        summary["mean_flip_floor"] = float(np.mean([r["flip_floor"] for r in rows]))
    for r in rows:
        fl = f" floor {r['flip_floor']:.4f}" if "flip_floor" in r else ""
        print(f"{r['material']:22s} lum {r['lum_ratio']:.4f} FLIP {r['flip']:.4f}{fl} "
              f"PSNR {r['psnr']:.1f}")
    print(json.dumps(summary))
    if a.json:
        json.dump({"summary": summary, "materials": rows}, open(a.json, "w"), indent=1)
    if a.sheet:
        e = np.repeat(err[..., None], 3, axis=2) if err.ndim == 2 else err
        gap = np.ones((h, 4, 3), np.float32)
        img = np.concatenate([np.clip(disp(ours), 0, 1), gap, np.clip(dref, 0, 1), gap,
                              np.clip(e, 0, 1)], axis=1)
        if a.scale > 1:
            img = img.repeat(a.scale, 0).repeat(a.scale, 1)
        png(a.sheet, (img * 255 + 0.5).astype(np.uint8))


if __name__ == "__main__":
    main()
