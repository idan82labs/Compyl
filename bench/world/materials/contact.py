# SPDX-License-Identifier: GPL-3.0-or-later
"""Contact sheet PNG: rows of [ours | Cycles | FLIP error map] (display: the reference's
key-0.18 gain on both, sRGB OETF; FLIP map in the flip-evaluator's magma colours).

    python -I contact.py OUT.png LABEL:OURS.exr:CYCLES.exr [...] [--scale N]

Needs numpy, OpenEXR, flip-evaluator (the studio flip venv). Writes PNG with zlib only.
"""
import struct
import sys
import zlib

import os

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imgcmp import lum, oetf, read  # noqa: E402


def png(path, rgb8):
    h, w, _ = rgb8.shape
    raw = b"".join(b"\x00" + rgb8[y].tobytes() for y in range(h))

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)

    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n")
        f.write(chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)))
        f.write(chunk(b"IDAT", zlib.compress(raw, 9)))
        f.write(chunk(b"IEND", b""))


def row(ours, ref):
    import flip_evaluator as flip
    gain = 0.18 / max(float(lum(ref).mean()), 1e-30)
    a = oetf(ours * gain).astype(np.float32)
    b = oetf(ref * gain).astype(np.float32)
    err, mean, _ = flip.evaluate(b, a, "LDR")
    e = np.asarray(err, np.float32)
    if e.ndim == 2:
        e = np.repeat(e[..., None], 3, axis=2)
    gap = np.ones((a.shape[0], 4, 3), np.float32)
    return np.concatenate([a, gap, b, gap, np.clip(e, 0, 1)], axis=1), mean


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    scale = 1
    if "--scale" in sys.argv:
        scale = int(sys.argv[sys.argv.index("--scale") + 1])
        args = [a for a in args if a != str(scale)]
    out, items = args[0], args[1:]
    rows = []
    for it in items:
        label, ours, ref = it.split(":")
        r, m = row(read(ours), read(ref))
        print(f"{label}: FLIP {m:.4f}")
        rows.append(r)
        rows.append(np.ones((4, r.shape[1], 3), np.float32))
    w = max(r.shape[1] for r in rows)
    rows = [np.pad(r, ((0, 0), (0, w - r.shape[1]), (0, 0)), constant_values=1.0) for r in rows]
    img = np.concatenate(rows, axis=0)
    if scale > 1:
        img = img.repeat(scale, 0).repeat(scale, 1)
    png(out, (np.clip(img, 0, 1) * 255 + 0.5).astype(np.uint8))


if __name__ == "__main__":
    main()
