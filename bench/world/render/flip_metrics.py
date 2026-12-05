"""FLIP (LDR) and PSNR of render EXRs against reference EXRs, on exposure-matched sRGB display
values (the test image is scaled to the reference's mean linear luminance, then both get the
same display gain, sRGB OETF and clipping), as forma_render::metrics::compare does for PSNR.

  python flip_metrics.py --out metrics_flip.json --ref NAME=REF.exr [--ref NAME2=REF2.exr] TEST.exr...

Needs numpy, OpenEXR and flip-evaluator (NVIDIA FLIP); run_speed.sh makes a venv with them.
"""
import argparse
import json
import math

import numpy as np
import OpenEXR
import flip_evaluator as flip


def read(p):
    ch = OpenEXR.File(p).channels()
    if "RGB" in ch:
        return ch["RGB"].pixels.astype(np.float64)
    return np.stack([ch[c].pixels for c in ("R", "G", "B")], axis=-1).astype(np.float64)


def lum(a):
    return float((a[..., 0] * 0.2126 + a[..., 1] * 0.7152 + a[..., 2] * 0.0722).mean())


def oetf(x):
    x = np.clip(x, 0.0, 1.0)
    return np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.power(x, 1 / 2.4) - 0.055)


def display(test, ref):
    s = lum(ref) / max(lum(test), 1e-30)
    gain = 0.18 / max(lum(ref), 1e-30)
    return oetf(test * s * gain).astype(np.float32), oetf(ref * gain).astype(np.float32), 1 / s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--ref", action="append", required=True)
    ap.add_argument("tests", nargs="+")
    a = ap.parse_args()
    refs = {}
    for r in a.ref:
        name, path = r.split("=", 1)
        refs[name] = read(path)
    rows = []
    for t in a.tests:
        img = read(t)
        row = {"exr": t}
        for name, ref in refs.items():
            if img.shape != ref.shape:
                continue
            dt, dr, ratio = display(img, ref)
            mse = float(((dt.astype(np.float64) - dr) ** 2).mean())
            _, mean_flip, _ = flip.evaluate(dr, dt, "LDR")
            row[name] = {"flip": float(mean_flip),
                         "psnr_db": 99.0 if mse == 0 else 10 * math.log10(1 / mse),
                         "lum_ratio": ratio}
        rows.append(row)
    with open(a.out, "w") as f:
        json.dump(rows, f, indent=1)


if __name__ == "__main__":
    main()
