#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Hand labels of usable surfaces on furniture, to measure the engine's surface finder
(vertical ray stacks, `facts::surfaces`) against what a person sees.

``render`` draws every library asset of a furniture category from four sides (camera on
+X, −X, +Y, −Y, 25° above horizontal), four tiles per row, five assets per sheet, captioned
with a running number and the id only (no engine output). A person then writes, per asset,
into ``docs/world/evidence/assets/surfaces/labels.json`` (convention in LABELS.md there):

* ``seat``: 1 if it has a place to sit (seating categories), else 0;
* ``top``: 1 if its highest part has a flat area a small object can stand on, else 0;
* ``levels``: number of further heights below the top, reachable from outside, where an
  object can be put (open shelves, a bed's mattress counts as the top, not a level);
* ``compartments``: number of separate open places at those levels (a 3x3 cube organiser
  under a top: levels 3, compartments 9).

``score`` compares the labels with the sidecars' ``surfaces``.

    FORMA_ASSET_CACHE=... python surface_labels.py render --out DIR
    FORMA_ASSET_LIB=... python surface_labels.py score --labels L.json --out S.json
"""

import argparse
import json
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "blender"))

FURNITURE = ("chair", "sofa", "stool", "bench", "ottoman", "cabinet", "shelving", "rack",
             "dining_table", "coffee_table", "side_table", "desk", "bed", "cart")
SEATING = ("chair", "sofa", "stool", "bench", "ottoman")
VIEWS = [("+x", (1, 0)), ("-x", (-1, 0)), ("+y", (0, 1)), ("-y", (0, -1))]


def records(lib):
    out = []
    for f in sorted(os.listdir(lib)):
        if not f.endswith(".json") or f in ("ingest_rows.json", "index.json", "front.json"):
            continue
        r = json.load(open(os.path.join(lib, f)))
        if r.get("category") in FURNITURE:
            out.append(r)
    return out


def render(a):
    from PIL import Image, ImageDraw, ImageFont
    from forma_bridge import assets as A
    cache = os.environ.get("FORMA_ASSET_CACHE", os.path.expanduser("~/.cache/forma-assets"))
    lib = os.environ.get("FORMA_ASSET_LIB", os.path.join(cache, "library"))
    lock = json.load(open(os.path.join(HERE, "assets.lock.json")))
    hd = next(e for e in lock["entries"] if e["kind"] == "hdri" and e["category"] == "outdoor")
    hdri = os.path.join(cache, "hdris", hd["id"], hd["main"])
    os.makedirs(a.out, exist_ok=True)
    recs = records(lib)
    json.dump([r["id"] for r in recs], open(os.path.join(a.out, "picked.json"), "w"), indent=0)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 13)
    except OSError:
        font = ImageFont.load_default()
    tile, per = a.size, 5
    tmp = tempfile.mkdtemp()
    for s0 in range(0, len(recs), per):
        chunk = recs[s0:s0 + per]
        img = Image.new("RGB", (len(VIEWS) * tile, len(chunk) * (tile + 20)), (250, 250, 248))
        draw = ImageDraw.Draw(img)
        for row, rec in enumerate(chunk):
            d = rec["dims"]["aabb"]
            m = max(d)
            A.cmd_build({
                "statics": [{"name": "floor", "lo": [-4 * m - 1, -4 * m - 1, -0.02],
                             "hi": [4 * m + 1, 4 * m + 1, 0.0], "material": "floor"}],
                "items": [{"name": "obj",
                           "path": os.path.join(cache, "models", rec["id"], rec["main"]),
                           "up": rec["frame"]["up_from"], "offset": rec["frame"]["offset"],
                           "pose": [0, 0, 0, 0, 0, 0, 1]}],
                "materials": {},
            })
            target = [0.0, 0.0, d[2] * 0.5]
            dist = 1.5 * math.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2) + 0.1
            y0 = row * (tile + 20)
            for k, (name, (dx, dy)) in enumerate(VIEWS):
                el = math.radians(25)
                # A little off-axis so the side faces are visible too.
                az = math.atan2(dy, dx) + math.radians(20)
                loc = [dist * math.cos(el) * math.cos(az), dist * math.cos(el) * math.sin(az),
                       target[2] + dist * math.sin(el)]
                p = os.path.join(tmp, f"{rec['id']}_{k}.png")
                A.cmd_render({"out": p, "hdri": hdri, "samples": a.samples, "width": tile,
                              "height": tile, "camera": {"loc": loc, "target": target,
                                                         "lens": 50.0}, "cutaway": False})
                img.paste(Image.open(p).convert("RGB"), (k * tile, y0))
                draw.text((k * tile + 4, y0 + 2), f"from {name}", fill=(200, 0, 0), font=font)
            draw.text((4, y0 + tile + 3), f"{s0 + row + 1:03d} {rec['id']}", fill=(20, 20, 20),
                      font=font)
        img.save(os.path.join(a.out, f"sheet_{s0 // per:02d}.jpg"), quality=85)
        print(f"sheet {s0 // per}", file=sys.stderr)


def engine(rec):
    s = rec.get("surfaces") or []
    names = [x["name"] for x in s]
    seat = any(n.startswith("seat") for n in names)
    top = any(n.startswith("top") for n in names)
    tops = [x["height"] for x in s if x["name"].startswith("top")]
    ztop = max(tops) if tops else None
    below = [x for x in s if not x["name"].startswith(("top", "seat", "inside"))
             and (ztop is None or x["height"] < ztop - 0.03)]
    levels = []
    for h in sorted(x["height"] for x in below):
        if not levels or h - levels[-1] > 0.05:
            levels.append(h)
    return {"seat": int(seat), "top": int(top), "levels": len(levels), "compartments": len(below)}


def engine_with_insides(rec):
    """Open containers (`inside*`: a lift-top box, a cart's rimmed tray, a niche with a
    lip) are also places an object can be put (`in`): the highest is the top when there is
    no `top`, the others count as levels and compartments."""
    e = engine(rec)
    ins = sorted((x for x in rec.get("surfaces") or [] if x["name"].startswith("inside")),
                 key=lambda x: -x["height"])
    if not e["top"] and ins:
        e["top"] = 1
        ins = ins[1:]
    e["compartments"] += len(ins)
    e["levels"] += len({round(x["height"], 2) for x in ins})
    return e


def adjust(L, e):
    """A backless seat (stool, ottoman) is also its top: the engine names it `seat` only."""
    e = dict(e)
    if L["seat"] and L["top"] and e["seat"] and not e["top"]:
        e["top"] = 1
    return e


def score(a):
    lib = os.environ["FORMA_ASSET_LIB"]
    lab = json.load(open(a.labels))["labels"]
    rows, tot = [], {}
    by_cat = {}
    for L in lab:
        rec = json.load(open(os.path.join(lib, L["id"] + ".json")))
        e = adjust(L, engine(rec))
        rows.append({"id": L["id"], "category": rec["category"], "label": L, "engine": e})
        c = by_cat.setdefault(rec["category"], {})
        for k in ("seat", "top", "levels", "compartments"):
            t, g = L[k], e[k]
            for acc in (tot, c):
                x = acc.setdefault(k, {"truth": 0, "found": 0, "engine": 0, "assets": 0,
                                       "assets_all_found": 0})
                x["truth"] += t
                x["engine"] += g
                x["found"] += min(t, g)
                if t:
                    x["assets"] += 1
                    x["assets_all_found"] += g >= t

    def fin(acc):
        for k, x in acc.items():
            x["recall"] = round(x["found"] / x["truth"], 3) if x["truth"] else None
            x["precision"] = round(x["found"] / x["engine"], 3) if x["engine"] else None
        return acc
    tot2 = {}
    for L in lab:
        rec = json.load(open(os.path.join(lib, L["id"] + ".json")))
        e = adjust(L, engine_with_insides(rec))
        for k in ("seat", "top", "levels", "compartments"):
            x = tot2.setdefault(k, {"truth": 0, "found": 0, "engine": 0})
            x["truth"] += L[k]
            x["engine"] += e[k]
            x["found"] += min(L[k], e[k])
    out = {"n": len(rows), "overall": fin(tot), "overall_with_insides": fin(tot2),
           "by_category": {c: fin(v) for c, v in sorted(by_cat.items())},
           "misses": [r for r in rows if any(r["engine"][k] < r["label"][k]
                                             for k in ("seat", "top", "levels", "compartments"))],
           "extras": [r for r in rows if any(r["engine"][k] > r["label"][k]
                                             for k in ("seat", "top", "levels", "compartments"))]}
    json.dump(out, open(a.out, "w"), indent=1)
    print(json.dumps({k: out[k] for k in ("n", "overall", "overall_with_insides")}, indent=1))


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("render")
    r.add_argument("--out", required=True)
    r.add_argument("--size", type=int, default=220)
    r.add_argument("--samples", type=int, default=12)
    s = sub.add_parser("score")
    s.add_argument("--labels", required=True)
    s.add_argument("--out", required=True)
    a = ap.parse_args()
    render(a) if a.cmd == "render" else score(a)


if __name__ == "__main__":
    main()
