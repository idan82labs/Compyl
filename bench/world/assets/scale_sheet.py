#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Pictures with a common scale reference: every tile shows the asset on a 10 cm checker
(dark/light squares) beside a 1.80 m figure (a 0.45 x 0.25 x 1.80 m block) and a 10 cm cube,
so a mis-scaled asset is visible at a glance. Captions carry only the id and a running
number (no engine verdict), so the sheet can be labelled blind.

    FORMA_ASSET_CACHE=... python scale_sheet.py --ids a,b,c --out DIR [--per 8]
    FORMA_ASSET_CACHE=... python scale_sheet.py --sample labels --out DIR   # labelling sample
    FORMA_ASSET_CACHE=... python scale_sheet.py --sample sheet24 --out DIR  # the asset sheet

``--sample labels``: every asset with sha256(id)[0] % 4 == 1 (a fixed rule, ~1/4 of the
library), for blind scale labels written to ``scale_labels.json`` before the engine's
verdicts are run on them.
"""

import argparse
import hashlib
import json
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "blender"))

CELL = 0.1


def statics_for(d):
    """Checker squares, the figure and the cube for an asset of AABB size d (x, y, z)."""
    half = max(d[0], d[1]) * 0.5 + 0.35
    n = min(int(math.ceil(half / CELL)), 30)
    out = []
    for i in range(-n, n):
        for j in range(-n, n):
            out.append({"name": f"sq_{i}_{j}", "lo": [i * CELL, j * CELL, -0.01],
                        "hi": [(i + 1) * CELL, (j + 1) * CELL, 0.0],
                        "material": "dark" if (i + j) % 2 else "light"})
    fx = max(d[0] * 0.5 + 0.15, 0.2)
    out.append({"name": "figure_180cm", "lo": [fx, 0.05, 0.0], "hi": [fx + 0.45, 0.30, 1.80],
                "material": "figure"})
    cx = -(d[0] * 0.5 + 0.15)
    out.append({"name": "cube_10cm", "lo": [cx - 0.1, -0.05, 0.0], "hi": [cx, 0.05, 0.1],
                "material": "figure"})
    return out, fx


def render_one(A, rec, cache, hdri, path, size, samples):
    d = rec["dims"]["aabb"]
    statics, fx = statics_for(d)
    A.cmd_build({
        "statics": statics,
        "items": [{"name": "obj", "path": os.path.join(cache, "models", rec["id"], rec["main"]),
                   "up": rec["frame"]["up_from"], "offset": rec["frame"]["offset"],
                   "pose": [0, 0, 0, 0, 0, 0, 1]}],
        "materials": {"dark": os.path.join(cache, "materials", "mat_acg_asphalt033")},
    })
    # Frame the asset and the cube; the figure is in frame when the asset is large enough.
    m = max(d[0], d[1], d[2], 0.25)
    target = [0.0, 0.0, d[2] * 0.4]
    az, el = math.radians(-30), math.radians(25)
    dist = 2.2 * m + 0.3
    loc = [-dist * math.sin(az) * math.cos(el) * -1, -dist * math.cos(az) * math.cos(el),
           target[2] + dist * math.sin(el)]
    A.cmd_render({"out": path, "hdri": hdri, "samples": samples, "width": size,
                  "height": size, "camera": {"loc": loc, "target": target, "lens": 50.0},
                  "cutaway": False})


def pick(lib, sample):
    ids = sorted(f[:-5] for f in os.listdir(lib)
                 if f.endswith(".json") and f not in ("ingest_rows.json", "index.json", "front.json"))
    if sample == "labels":
        return [i for i in ids if hashlib.sha256(i.encode()).digest()[0] % 4 == 1]
    if sample == "labels3":
        # Third blind sample, drawn after the planted-error round had used the second.
        return [i for i in ids if hashlib.sha256(i.encode()).digest()[0] % 4 == 0]
    if sample == "labels2":
        # Second blind sample, drawn after the first had been used to fix the verdict.
        return [i for i in ids if hashlib.sha256(i.encode()).digest()[0] % 4 == 2]
    if sample == "sheet24":
        sys.path.insert(0, HERE)
        import pictures
        return [r["id"] for r in pictures.pick(lib)]
    raise SystemExit(f"unknown sample {sample}")


def main():
    from PIL import Image, ImageDraw, ImageFont
    from forma_bridge import assets as A
    ap = argparse.ArgumentParser()
    ap.add_argument("--ids")
    ap.add_argument("--sample")
    ap.add_argument("--out", required=True)
    ap.add_argument("--per", type=int, default=8)
    ap.add_argument("--size", type=int, default=240)
    ap.add_argument("--samples", type=int, default=16)
    ap.add_argument("--captions", choices=["id", "measured"], default="id")
    a = ap.parse_args()
    cache = os.environ.get("FORMA_ASSET_CACHE", os.path.expanduser("~/.cache/forma-assets"))
    lib = os.environ.get("FORMA_ASSET_LIB", os.path.join(cache, "library"))
    lock = json.load(open(os.path.join(HERE, "assets.lock.json")))
    hd = next(e for e in lock["entries"] if e["kind"] == "hdri" and e["category"] == "outdoor")
    hdri = os.path.join(cache, "hdris", hd["id"], hd["main"])
    ids = a.ids.split(",") if a.ids else pick(lib, a.sample)
    os.makedirs(a.out, exist_ok=True)
    json.dump(ids, open(os.path.join(a.out, "ids.json"), "w"), indent=0)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 12)
    except OSError:
        font = ImageFont.load_default()
    cols = 4
    tmp = tempfile.mkdtemp()
    for s0 in range(0, len(ids), a.per):
        chunk = ids[s0:s0 + a.per]
        rows = math.ceil(len(chunk) / cols)
        img = Image.new("RGB", (cols * a.size, rows * (a.size + 34)), (250, 250, 248))
        dr = ImageDraw.Draw(img)
        for k, aid in enumerate(chunk):
            rec = json.load(open(os.path.join(lib, aid + ".json")))
            p = os.path.join(tmp, f"{aid}.png")
            render_one(A, rec, cache, hdri, p, a.size, a.samples)
            x, y = (k % cols) * a.size, (k // cols) * (a.size + 34)
            img.paste(Image.open(p).convert("RGB"), (x, y))
            dr.text((x + 4, y + a.size + 2), f"{s0 + k + 1:03d} {aid[:34]}", fill=(20, 20, 20),
                    font=font)
            if a.captions == "measured":
                o = rec["dims"]["obb"]
                dr.text((x + 4, y + a.size + 17),
                        f"{o[0]:.2f} x {o[1]:.2f} x {o[2]:.2f} m  {rec['mass']['value']:.1f} kg~",
                        fill=(60, 60, 60), font=font)
            else:
                dr.text((x + 4, y + a.size + 17), "squares 10 cm, figure 1.80 m",
                        fill=(90, 90, 90), font=font)
        img.save(os.path.join(a.out, f"scale_{s0 // a.per:02d}.jpg"), quality=85)
        print(f"sheet {s0 // a.per}", file=sys.stderr)


if __name__ == "__main__":
    main()
