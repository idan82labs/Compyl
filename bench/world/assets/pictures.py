#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Evidence pictures: a sheet of 24 ingested assets rendered with Cycles under an HDRI, each
labelled with the engine's measured dimensions and mass (text drawn from the sidecar,
not from the picture).

    FORMA_ASSET_CACHE=... python pictures.py sheet --out sheet.png
"""

import argparse
import json
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "blender"))

from forma_bridge import assets as A  # noqa: E402

SHEET_CATS = ["chair", "sofa", "stool", "dining_table", "desk", "shelving", "cabinet", "lamp",
              "tableware", "cookware", "produce", "baked_food", "electronics", "clock",
              "hand_tool", "power_tool", "planter", "potted_plant", "vase", "basket", "box",
              "toy", "shoe", "can_bottle", "bench", "ottoman", "appliance"]


def pick(lib):
    recs = []
    for f in sorted(os.listdir(lib)):
        if f.endswith(".json") and f not in ("ingest_rows.json", "index.json"):
            recs.append(json.load(open(os.path.join(lib, f))))
    out = []
    for c in SHEET_CATS:
        cands = [r for r in recs if r["category"] == c and r["scale"]["verdict"] == "ok"
                 and r["rest"]["default_stable"]]
        if cands:
            # Middle of the id-sorted list: deterministic, not cherry-picked by look.
            out.append(cands[len(cands) // 2])
    return out[:24]


def render_one(rec, cache, hdri, path, size, samples):
    d = rec["dims"]["aabb"]
    m = max(d)
    A.cmd_build({
        "statics": [{"name": "floor", "lo": [-3 * m - 1, -3 * m - 1, -0.02],
                     "hi": [3 * m + 1, 3 * m + 1, 0.0], "material": "floor"}],
        "items": [{"name": "obj", "path": os.path.join(cache, "models", rec["id"], rec["main"]),
                   "up": rec["frame"]["up_from"], "offset": rec["frame"]["offset"],
                   "pose": [0, 0, 0, 0, 0, 0, 1]}],
        "materials": {},
    })
    az, el = math.radians(-35), math.radians(22)
    dist = 1.9 * m / math.tan(math.radians(20)) * 0.55 + 0.2
    target = [0, 0, d[2] * 0.45]
    loc = [target[0] + dist * math.sin(az) * math.cos(el) * -1,
           target[1] - dist * math.cos(az) * math.cos(el),
           target[2] + dist * math.sin(el)]
    A.cmd_render({"out": path, "hdri": hdri, "samples": samples, "width": size,
                  "height": size, "camera": {"loc": loc, "target": target, "lens": 50.0},
                  "cutaway": False})


def sheet(a):
    from PIL import Image, ImageDraw, ImageFont
    cache = os.environ.get("FORMA_ASSET_CACHE", os.path.expanduser("~/.cache/forma-assets"))
    lib = os.environ.get("FORMA_ASSET_LIB", os.path.join(cache, "library"))
    lock = json.load(open(os.path.join(HERE, "assets.lock.json")))
    hd = next(e for e in lock["entries"] if e["kind"] == "hdri" and e["category"] == "outdoor")
    hdri = os.path.join(cache, "hdris", hd["id"], hd["main"])
    recs = pick(lib)
    cols, size = 6, 320
    rows = math.ceil(len(recs) / cols)
    img = Image.new("RGB", (cols * size, rows * (size + 44)), (250, 250, 248))
    draw = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 13)
    except OSError:
        font = ImageFont.load_default()
    tmp = tempfile.mkdtemp()
    meta = []
    for k, r in enumerate(recs):
        p = os.path.join(tmp, f"{k}.png")
        render_one(r, cache, hdri, p, size, a.samples)
        tile = Image.open(p).convert("RGB")
        x, y = (k % cols) * size, (k // cols) * (size + 44)
        img.paste(tile, (x, y))
        d = r["dims"]["obb"]
        draw.text((x + 6, y + size + 3), r["id"][:44], fill=(20, 20, 20), font=font)
        draw.text((x + 6, y + size + 21),
                  f"{d[0]:.3f} x {d[1]:.3f} x {d[2]:.3f} m   {r['mass']['value']:.2f} kg~",
                  fill=(60, 60, 60), font=font)
        meta.append({"id": r["id"], "category": r["category"], "obb_m": d,
                     "mass_kg": r["mass"]["value"], "mass_how": r["mass"]["how"]})
    img.save(a.out)
    json.dump({"hdri": hd["id"], "samples": a.samples, "assets": meta},
              open(os.path.splitext(a.out)[0] + ".json", "w"), indent=1)
    print(a.out)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("sheet")
    s.add_argument("--out", required=True)
    s.add_argument("--samples", type=int, default=48)
    a = ap.parse_args()
    if a.cmd == "sheet":
        sheet(a)


if __name__ == "__main__":
    main()
