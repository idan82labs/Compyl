# SPDX-License-Identifier: GPL-3.0-or-later
"""Compare linear renders (EXR or PFM) against a reference: bias first, then FLIP/PSNR.

    python -I imgcmp.py --ref REF.exr TEST.exr... [--json out.json] [--crop x0,y0,x1,y1]

Per test: mean-luminance ratio test/ref (no exposure matching: this is the bias), per-channel
ratios, FLIP (LDR, NVIDIA flip-evaluator) and PSNR on sRGB display values with the reference's
display gain (key 0.18) applied to both images *without* matching exposure ("raw"), and after
scaling the test to the reference's mean luminance ("matched", as the studio report does).
Needs numpy, OpenEXR, flip-evaluator (the studio flip venv has them).
"""
import argparse
import json
import math

import numpy as np


def read(p):
    if p.endswith(".pfm"):
        with open(p, "rb") as f:
            hdr = f.readline().strip()
            w, h = map(int, f.readline().split())
            scale = float(f.readline())
            data = np.frombuffer(f.read(), dtype="<f4" if scale < 0 else ">f4")
        ch = 3 if hdr == b"PF" else 1
        a = data.reshape(h, w, ch)[::-1].astype(np.float64)  # PFM is bottom row first
        return a if ch == 3 else np.repeat(a, 3, axis=2)
    import OpenEXR
    ch = OpenEXR.File(p).channels()
    if "RGB" in ch:
        return ch["RGB"].pixels.astype(np.float64)
    return np.stack([ch[c].pixels for c in ("R", "G", "B")], axis=-1).astype(np.float64)


def lum(a):
    return a[..., 0] * 0.2126 + a[..., 1] * 0.7152 + a[..., 2] * 0.0722


def oetf(x):
    x = np.clip(x, 0.0, 1.0)
    return np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.power(x, 1 / 2.4) - 0.055)


def metrics(test, ref):
    import flip_evaluator as flip
    lr = float(lum(ref).mean())
    lt = float(lum(test).mean())
    gain = 0.18 / max(lr, 1e-30)
    out = {"lum_ratio": lt / max(lr, 1e-30),
           "rgb_ratio": [float(test[..., c].mean() / max(ref[..., c].mean(), 1e-30)) for c in range(3)]}
    dr = oetf(ref * gain).astype(np.float32)
    for tag, s in (("raw", 1.0), ("matched", lr / max(lt, 1e-30))):
        dt = oetf(test * s * gain).astype(np.float32)
        mse = float(((dt.astype(np.float64) - dr) ** 2).mean())
        _, f, _ = flip.evaluate(dr, dt, "LDR")
        out[tag] = {"flip": float(f), "psnr": 99.0 if mse == 0 else 10 * math.log10(1 / mse)}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ref", required=True)
    ap.add_argument("--json")
    ap.add_argument("--crop")
    ap.add_argument("tests", nargs="+")
    a = ap.parse_args()
    ref = read(a.ref)
    if a.crop:
        x0, y0, x1, y1 = map(int, a.crop.split(","))
        ref = ref[y0:y1, x0:x1]
    rows = []
    for t in a.tests:
        img = read(t)
        if a.crop:
            img = img[y0:y1, x0:x1]
        if img.shape != ref.shape:
            print(f"{t}: shape {img.shape} != {ref.shape}")
            continue
        m = metrics(img, ref)
        m["test"] = t
        rows.append(m)
        print(f"{t.split('/')[-1]:40s} lum {m['lum_ratio']:.4f} rgb {m['rgb_ratio'][0]:.4f} "
              f"{m['rgb_ratio'][1]:.4f} {m['rgb_ratio'][2]:.4f} | raw FLIP {m['raw']['flip']:.4f} "
              f"PSNR {m['raw']['psnr']:.2f} | matched FLIP {m['matched']['flip']:.4f} "
              f"PSNR {m['matched']['psnr']:.2f}")
    if a.json:
        json.dump(rows, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
