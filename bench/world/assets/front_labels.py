#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Front-direction labels for 100 assets, made by looking at pictures, to measure the
engine's front-direction finder (which never reads the source's axes).

``render`` draws, for 100 library assets picked by a fixed rule (every k-th id, sorted),
five Cycles views of the asset in its engine frame (Z up): from +X, −X, +Y, −Y (camera on
that side, looking back at the asset, 15° above horizontal) and from the top (+Y up in
the picture). Six assets per sheet. A person then writes, per asset, which side is the
front (``+x``/``-x``/``+y``/``-y``) or ``none`` (no front: round, symmetric or loose
items) into ``labels.json``; nothing from the engine's sidecar but its frame is shown.

    FORMA_ASSET_CACHE=... python front_labels.py render --out DIR
"""

import argparse
import json
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "blender"))

VIEWS = [("+x", (1, 0)), ("-x", (-1, 0)), ("+y", (0, 1)), ("-y", (0, -1)), ("top", None)]


def pick(lib, n, offset=0):
    ids = sorted(f[:-5] for f in os.listdir(lib)
                 if f.endswith(".json") and f not in ("ingest_rows.json", "index.json", "front.json"))
    step = len(ids) / n
    return [ids[(int(k * step) + offset) % len(ids)] for k in range(n)]


def render(a):
    from PIL import Image, ImageDraw, ImageFont
    from forma_bridge import assets as A
    cache = os.environ.get("FORMA_ASSET_CACHE", os.path.expanduser("~/.cache/forma-assets"))
    lib = os.environ.get("FORMA_ASSET_LIB", os.path.join(cache, "library"))
    lock = json.load(open(os.path.join(HERE, "assets.lock.json")))
    hd = next(e for e in lock["entries"] if e["kind"] == "hdri" and e["category"] == "outdoor")
    hdri = os.path.join(cache, "hdris", hd["id"], hd["main"])
    os.makedirs(a.out, exist_ok=True)
    ids = pick(lib, a.n, a.offset)
    json.dump(ids, open(os.path.join(a.out, "picked.json"), "w"), indent=0)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 13)
    except OSError:
        font = ImageFont.load_default()
    tile, per = a.size, 6
    tmp = tempfile.mkdtemp()
    for s0 in range(0, len(ids), per):
        chunk = ids[s0:s0 + per]
        img = Image.new("RGB", (len(VIEWS) * tile, len(chunk) * (tile + 20)), (250, 250, 248))
        draw = ImageDraw.Draw(img)
        for row, aid in enumerate(chunk):
            rec = json.load(open(os.path.join(lib, aid + ".json")))
            d = rec["dims"]["aabb"]
            m = max(d)
            A.cmd_build({
                "statics": [{"name": "floor", "lo": [-4 * m - 1, -4 * m - 1, -0.02],
                             "hi": [4 * m + 1, 4 * m + 1, 0.0], "material": "floor"}],
                "items": [{"name": "obj",
                           "path": os.path.join(cache, "models", aid, rec["main"]),
                           "up": rec["frame"]["up_from"], "offset": rec["frame"]["offset"],
                           "pose": [0, 0, 0, 0, 0, 0, 1]}],
                "materials": {},
            })
            target = [0.0, 0.0, d[2] * 0.5]
            dist = 1.6 * math.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2) + 0.1
            y0 = row * (tile + 20)
            for k, (name, dirn) in enumerate(VIEWS):
                if dirn is None:
                    loc = [0.0, -1e-3, d[2] + dist]
                else:
                    el = math.radians(15)
                    loc = [dirn[0] * dist * math.cos(el), dirn[1] * dist * math.cos(el),
                           target[2] + dist * math.sin(el)]
                p = os.path.join(tmp, f"{aid}_{k}.png")
                A.cmd_render({"out": p, "hdri": hdri, "samples": a.samples, "width": tile,
                              "height": tile, "camera": {"loc": loc, "target": target,
                                                         "lens": 50.0}, "cutaway": False})
                img.paste(Image.open(p).convert("RGB"), (k * tile, y0))
                draw.text((k * tile + 4, y0 + 2), f"from {name}", fill=(200, 0, 0), font=font)
            draw.text((4, y0 + tile + 3), f"{s0 + row + 1:03d} {aid}", fill=(20, 20, 20),
                      font=font)
        img.save(os.path.join(a.out, f"sheet_{s0 // per:02d}.jpg"), quality=85)
        print(f"sheet {s0 // per}", file=sys.stderr)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("render")
    r.add_argument("--out", required=True)
    r.add_argument("--n", type=int, default=100)
    r.add_argument("--offset", type=int, default=0,
                   help="second sample: --offset 3 (every k-th id shifted by 3)")
    r.add_argument("--size", type=int, default=200)
    r.add_argument("--samples", type=int, default=12)
    a = ap.parse_args()
    if a.cmd == "render":
        render(a)


if __name__ == "__main__":
    main()
