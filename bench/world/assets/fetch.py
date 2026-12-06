#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Fetch and cache public 3D assets, HDRIs and PBR material sets for Forma World.

Raw assets never enter the repository. This script owns two things:

* ``lock``  - query the public catalogues, select assets by the fixed rules below, download
  every file once, hash it (sha256) and write the pinned list ``assets.lock.json`` (committed);
* ``fetch`` - read the pinned list and download exactly those files into a local cache,
  verifying sha256; resumable (complete files are skipped, partial ``.part`` files resume with
  an HTTP Range request) and polite (one connection, a pause between requests, a generic
  client name, nothing about the user or project in any request).

Usage::

    python3 fetch.py fetch [--cache DIR] [--kind model|hdri|material] [--limit N]
    python3 fetch.py verify [--cache DIR]
    python3 fetch.py stats [--cache DIR]
    python3 fetch.py lock  [--cache DIR]       # re-select and re-pin (maintainers only)

The cache defaults to ``$FORMA_ASSET_CACHE`` or ``~/.cache/forma-assets``. Layout::

    <cache>/models/<id>/...      glTF/GLB/OBJ and their textures, as published
    <cache>/hdris/<id>.hdr
    <cache>/materials/<id>/...   colour, normal (OpenGL), roughness, AO/ARM, displacement maps

Only the Python standard library is used. Sources that need an account are not fetched
(see ``docs/world/assets.md`` for the survey).
"""

import argparse
import gzip
import hashlib
import json
import os
import re
import sys
import time
import urllib.error
import urllib.request
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
LOCK = os.path.join(HERE, "assets.lock.json")
UA = "asset-fetch/1.0"
PAUSE = 0.15  # seconds between requests (one connection at a time)
SCHEMA = "forma.assets.lock/1"


def cache_dir(arg):
    return os.path.abspath(arg or os.environ.get("FORMA_ASSET_CACHE")
                           or os.path.expanduser("~/.cache/forma-assets"))


# --------------------------------------------------------------------------------------
# HTTP
# --------------------------------------------------------------------------------------

def _req(url, headers=None):
    h = {"User-Agent": UA}
    h.update(headers or {})
    return urllib.request.Request(url, headers=h)


def get_bytes(url, tries=4):
    for k in range(tries):
        try:
            time.sleep(PAUSE)
            with urllib.request.urlopen(_req(url), timeout=60) as r:
                return r.read()
        except (urllib.error.URLError, TimeoutError, ConnectionError) as e:
            if isinstance(e, urllib.error.HTTPError) and e.code in (400, 403, 404, 410):
                raise
            time.sleep(2 ** k)
    raise RuntimeError(f"failed after {tries} tries: {url}")


def get_json(url):
    return json.loads(get_bytes(url))


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def download(url, dest, sha256=None, size=None, tries=5):
    """Download ``url`` to ``dest`` (resumable). Returns (sha256, bytes, fetched?)."""
    if os.path.exists(dest):
        if sha256 is None or sha256_file(dest) == sha256:
            return sha256_file(dest), os.path.getsize(dest), False
        os.remove(dest)
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    part = dest + ".part"
    for k in range(tries):
        have = os.path.getsize(part) if os.path.exists(part) else 0
        headers = {"Range": f"bytes={have}-"} if have else {}
        try:
            time.sleep(PAUSE)
            with urllib.request.urlopen(_req(url, headers), timeout=120) as r:
                mode = "ab" if (have and r.status == 206) else "wb"
                with open(part, mode) as f:
                    while True:
                        chunk = r.read(1 << 20)
                        if not chunk:
                            break
                        f.write(chunk)
        except urllib.error.HTTPError as e:
            if e.code == 416:  # already complete
                pass
            elif e.code in (400, 403, 404, 410):
                raise
            else:
                time.sleep(2 ** k)
                continue
        except (urllib.error.URLError, TimeoutError, ConnectionError):
            time.sleep(2 ** k)
            continue
        if size is not None and os.path.getsize(part) < size:
            continue
        digest = sha256_file(part)
        if sha256 is not None and digest != sha256:
            os.remove(part)
            raise RuntimeError(f"sha256 mismatch for {url}: {digest} != {sha256}")
        os.replace(part, dest)
        return digest, os.path.getsize(dest), True
    raise RuntimeError(f"download failed: {url}")


# --------------------------------------------------------------------------------------
# Category taxonomy: source category -> engine category (see docs/world/assets.md)
# --------------------------------------------------------------------------------------

# Poly Haven hierarchical category prefix -> engine category. First match wins; None = skip.
PH_MAP = [
    ("Furniture/Seating/Chairs", "chair"),
    ("Furniture/Seating/Sofas", "sofa"),
    ("Furniture/Seating/Stools", "stool"),
    ("Furniture/Seating/Benches", "bench"),
    ("Furniture/Seating/Ottomans", "ottoman"),
    ("Furniture/Seating/Outdoor", "chair"),
    ("Furniture/Beds", "bed"),
    ("Furniture/Tables/Coffee", "coffee_table"),
    ("Furniture/Tables/Side", "side_table"),
    ("Furniture/Tables/Console", "side_table"),
    ("Furniture/Tables/Desks", "desk"),
    ("Furniture/Tables", "dining_table"),
    ("Furniture/Storage Furniture/Shelving", "shelving"),
    ("Furniture/Storage Furniture/Carts", "cart"),
    ("Furniture/Storage Furniture", "cabinet"),
    ("Lighting/Floor & Desk", "lamp"),
    ("Lighting/Ceiling", "ceiling_light"),
    ("Lighting/Wall", "wall_light"),
    ("Lighting/Street", "street_light"),
    ("Lighting/Bulbs", "small_light"),
    ("Lighting/Portable", "small_light"),
    ("Food & Kitchen/Cookware", "cookware"),
    ("Food & Kitchen/Tableware", "tableware"),
    ("Food & Kitchen/Utensils", "utensil"),
    ("Food & Kitchen/Drinks", "bottle"),
    ("Food & Kitchen/Produce", "produce"),
    ("Food & Kitchen/Prepared Food", "baked_food"),
    ("Food & Kitchen/Packaged", "packaged_food"),
    ("Electronics & Appliances/Home Appliances", "appliance"),
    ("Electronics & Appliances/Audio & Video", "electronics"),
    ("Electronics & Appliances/Computing", "electronics"),
    ("Electronics & Appliances/Clocks & Timepieces/Grandfather", "floor_clock"),
    ("Electronics & Appliances/Clocks", "clock"),
    ("Electronics & Appliances/Devices", "electronics"),
    ("Tools & Equipment/Hand Tools", "hand_tool"),
    ("Tools & Equipment/Power Tools", "power_tool"),
    ("Tools & Equipment/Workshop Equipment/Ladders", "ladder"),
    ("Tools & Equipment/Workshop Equipment", "workshop"),
    ("Tools & Equipment/Garden Tools/Planters", "planter"),
    ("Tools & Equipment/Garden Tools", "garden_tool"),
    ("Containers & Storage/Boxes & Crates/Planter", "planter"),
    ("Containers & Storage/Boxes & Crates", "box"),
    ("Containers & Storage/Barrels", "barrel"),
    ("Containers & Storage/Baskets", "basket"),
    ("Containers & Storage/Bags", "bag"),
    ("Containers & Storage/Cans, Tins & Bottles/Trash", "bin"),
    ("Containers & Storage/Cans", "can_bottle"),
    ("Containers & Storage/Tanks", "can_bottle"),
    ("Decor & Art/Vases", "vase"),
    ("Decor & Art/Wall Decor", "wall_decor"),
    ("Decor & Art/Sculptures", "figurine"),
    ("Decor & Art/Ornaments/Cushions", "pillow"),
    ("Decor & Art/Ornaments/Room Dividers", "screen"),
    ("Decor & Art/Ornaments", "figurine"),
    ("Office & Stationery/Books", "book"),
    ("Office & Stationery", "stationery"),
    ("Leisure/Games & Toys", "toy"),
    ("Leisure/Sports", "sports"),
    ("Leisure/Musical", "instrument"),
    ("Apparel & Personal Items/Clothing & Footwear/Footwear", "shoe"),
    ("Apparel & Personal Items/Mobility & Medical/Wheelchairs", "chair"),
    ("Apparel & Personal Items", "personal_item"),
    ("Nature/Plants/Potted", "potted_plant"),
    ("Nature/Plants/Succulents", "potted_plant"),
    ("Nature/Plants", "plant"),
    ("Nature/Trees/Saplings", "plant"),
    ("Nature/Trees", None),
    ("Nature", None),
    ("Architecture/Doors", "door"),
    ("Architecture/Windows", "window"),
    ("Architecture/Fences", "fence"),
    ("Architecture/Gates", "fence"),
    ("Architecture/Outdoor Structures/Fire Pits", "outdoor_prop"),
    ("Architecture", None),
    ("Industrial & Infrastructure/Traffic", "outdoor_prop"),
    ("Industrial & Infrastructure/Electrical/Utility Poles", None),
    ("Industrial & Infrastructure", "outdoor_prop"),
    ("Vehicles & Transport/Road Vehicles", "vehicle"),
    ("Vehicles & Transport/Parts", "wheel"),
    ("Vehicles & Transport/Watercraft/Buoys", "outdoor_prop"),
    ("Vehicles & Transport", None),
    ("Weapons", None),
]

# Google Scanned Objects: name keyword -> engine category (first match wins).
GSO_RULES = [
    (r"shoe|boot|flats|sneaker|slipper|sandal|loafer|chukka|moccasin|oxford|runner|ugg|tieks|asics|reebok|timberland", "shoe", 10),
    (r"mug|cup(?!cake)|bowl|saucer|plate|dish(?!towel)|porcelain|teapot|pitcher", "tableware", 14),
    (r"pan\b|pot\b|skillet|kettle|wok|baking", "cookware", 6),
    (r"ecoforms|planter|plant_pot|garden_pot|flowerpot", "planter", 8),
    (r"lego|schleich|figure|dollhouse|toy|blocks|melissa|fisher|vtech|playmobil|mario|animal|dinosaur|truck|car_|train|dog|cat_|horse", "toy", 14),
    (r"game", "toy", 4),
    (r"cereal|chocolate|snack|protein|nestle|cookie|cracker|soup|coffee|tea_|oatmeal|pasta", "packaged_food", 10),
    (r"bottle|jar|shampoo|lotion|spray|soap|cleaner", "can_bottle", 8),
    (r"basket", "basket", 5),
    (r"pencil|crayola|stapler|marker|office|calculator|tape", "stationery", 6),
    (r"lunch|container|box|case|bin", "box", 6),
    (r"headphone|mouse|keyboard|speaker|camera|razer|logitech|remote|charger|router", "electronics", 6),
]

# Amazon Berkeley Objects: product type -> (engine category, count)
ABO_RULES = [
    ("CHAIR", "chair", 10), ("SOFA", "sofa", 8), ("TABLE", "dining_table", 8),
    ("DESK", "desk", 6), ("STOOL_SEATING", "stool", 5), ("OTTOMAN", "ottoman", 4),
    ("BED", "bed", 3), ("BED_FRAME", "bed", 2), ("CABINET", "cabinet", 5),
    ("DRESSER", "cabinet", 3), ("SHELF", "shelving", 5), ("LAMP", "lamp", 8),
    ("LIGHT_FIXTURE", "ceiling_light", 3), ("RUG", "rug", 4), ("PLANTER", "planter", 4),
    ("VASE", "vase", 4), ("BENCH", "bench", 3), ("PILLOW", "pillow", 3),
    ("HOME_MIRROR", "wall_decor", 3), ("ELECTRIC_FAN", "appliance", 3),
    ("CLOCK", "clock", 2), ("STORAGE_BOX", "box", 3), ("CLOTHES_RACK", "rack", 2),
    ("BEAN_BAG_CHAIR", "ottoman", 2), ("LADDER", "ladder", 2),
    ("SAUTE_FRY_PAN", "cookware", 2), ("CANDLE_HOLDER", "small_light", 2),
]

HDRI_COUNT = 40
PH_TEX_COUNT = 52
ACG_COUNT = 14


def _ph_category(path):
    for prefix, cat in PH_MAP:
        if path.startswith(prefix):
            return cat
    return None


# --------------------------------------------------------------------------------------
# Selection (used by `lock`)
# --------------------------------------------------------------------------------------

def select_polyhaven_models():
    assets = get_json("https://api.polyhaven.com/assets?t=models")
    out = []
    for aid in sorted(assets):
        a = assets[aid]
        cat = _ph_category(a.get("category", ""))
        if cat is None or "rigged" in a.get("categories", []):
            continue
        dims = a.get("dimensions")
        out.append({
            "id": "ph_" + aid.lower(),
            "source": "polyhaven",
            "source_id": aid,
            "kind": "model",
            "name": a.get("name", aid),
            "category": cat,
            "source_category": a.get("category", ""),
            "tags": sorted(set(a.get("tags", []) + a.get("categories", []))),
            "licence": "CC0-1.0",
            "source_dims_m": [round(d / 1000.0, 5) for d in dims] if dims else None,
            "source_dims_note": "Poly Haven 'dimensions' (mm, x/y/z of the published model)",
            "polycount": a.get("polycount"),
        })
    return out


def files_polyhaven_model(aid, res="1k"):
    f = get_json(f"https://api.polyhaven.com/files/{aid}")
    g = f.get("gltf", {})
    if not g:
        raise ValueError("no glTF build published")
    if res not in g:
        res = sorted(g, key=lambda r: int(r[:-1]))[0]
    e = g[res]["gltf"]
    files = [{"rel": f"{aid}.gltf", "url": e["url"]}]
    for rel, inc in sorted(e.get("include", {}).items()):
        files.append({"rel": rel, "url": inc["url"]})
    return files, f"{aid}.gltf", res


def select_gso():
    lst = []
    for p in range(1, 30):
        try:
            d = get_json(f"https://fuel.gazebosim.org/1.0/GoogleResearch/models?per_page=100&page={p}")
        except urllib.error.HTTPError:
            break
        if not d:
            break
        lst += d
    names = sorted(x["name"] for x in lst)
    taken = {}
    out = []
    used = set()
    for rx, cat, cap in GSO_RULES:
        r = re.compile(rx, re.I)
        for n in names:
            if n in used or not r.search(n):
                continue
            key = (rx, cat)
            if taken.get(key, 0) >= cap:
                break
            taken[key] = taken.get(key, 0) + 1
            used.add(n)
            out.append({
                "id": "gso_" + re.sub(r"[^a-z0-9]+", "_", n.lower()).strip("_")[:48],
                "source": "gso",
                "source_id": n,
                "kind": "model",
                "name": n.replace("_", " "),
                "category": cat,
                "source_category": "Google Scanned Objects",
                "tags": [t for t in re.split(r"[_\W]+", n.lower()) if t],
                "licence": "CC-BY-4.0",
                "source_dims_m": None,
                "source_dims_note": "none published; scanned at true scale (metres)",
            })
    return out


def files_gso(name):
    url = f"https://fuel.gazebosim.org/1.0/GoogleResearch/models/{name}.zip"
    return [{"rel": "model.zip", "url": url, "unzip": True}], "meshes/model.obj", None


def _abo_listings(cache):
    tar = os.path.join(cache, "_meta", "abo-listings.tar")
    download("https://amazon-berkeley-objects.s3.amazonaws.com/archives/abo-listings.tar", tar)
    import tarfile
    rows = {}
    with tarfile.open(tar) as t:
        for m in t.getmembers():
            if not m.name.endswith(".json.gz"):
                continue
            with gzip.open(t.extractfile(m), "rt", encoding="utf-8") as f:
                for line in f:
                    d = json.loads(line)
                    if d.get("3dmodel_id"):
                        rows.setdefault(d["3dmodel_id"], d)
    return rows


def _en(d, key):
    for v in d.get(key, []) or []:
        if str(v.get("language_tag", "")).startswith("en"):
            return v.get("value")
    return None


UNIT_M = {"inches": 0.0254, "centimeters": 0.01, "millimeters": 0.001, "meters": 1.0,
          "feet": 0.3048}


def _metres(dim):
    if not dim:
        return None
    nv = dim.get("normalized_value") or dim
    v, u = nv.get("value"), nv.get("unit", "")
    if v is None or u not in UNIT_M:
        return None
    return round(v * UNIT_M[u], 4)


def select_abo(cache):
    meta = get_bytes("https://amazon-berkeley-objects.s3.amazonaws.com/3dmodels/metadata/3dmodels.csv.gz")
    lines = gzip.decompress(meta).decode().splitlines()
    head = lines[0].split(",")
    m3d = {}
    for ln in lines[1:]:
        r = dict(zip(head, ln.split(",")))
        m3d[r["3dmodel_id"]] = r
    rows = _abo_listings(cache)
    out = []
    for ptype, cat, cap in ABO_RULES:
        cands = []
        for mid in sorted(rows):
            d = rows[mid]
            if d["product_type"][0]["value"] != ptype or mid not in m3d:
                continue
            r = m3d[mid]
            name = _en(d, "item_name")
            if not name or int(r["image_width_max"] or 0) > 2048 or int(r["faces"] or 0) > 200000:
                continue
            cands.append((mid, d, r, name))
        for mid, d, r, name in cands[:cap]:
            dims = d.get("item_dimensions") or {}
            weight = None
            for w in d.get("item_weight", []) or []:
                nv = w.get("normalized_value") or w
                if nv.get("unit") == "pounds":
                    weight = round(nv["value"] * 0.45359237, 3)
                elif nv.get("unit") == "kilograms":
                    weight = nv["value"]
                break
            out.append({
                "id": "abo_" + mid.lower(),
                "source": "abo",
                "source_id": mid,
                "kind": "model",
                "name": name[:120],
                "category": cat,
                "source_category": "ABO " + ptype,
                "tags": sorted(set(t for t in re.split(r"[^a-z]+", name.lower()) if len(t) > 2)),
                "licence": "CC-BY-4.0",
                "source_dims_m": [round(float(r["extent_x"]), 5), round(float(r["extent_y"]), 5),
                                  round(float(r["extent_z"]), 5)],
                "source_dims_note": "ABO 3dmodels.csv extents (m, glTF axes x/y/z)",
                "listing_dims_m": {k: _metres(dims.get(k)) for k in ("length", "width", "height")}
                if dims else None,
                "listing_mass_kg": weight,
                "glb_path": r["path"],
            })
    return out


def files_abo(e):
    url = "https://amazon-berkeley-objects.s3.amazonaws.com/3dmodels/original/" + e["glb_path"]
    return [{"rel": "model.glb", "url": url}], "model.glb", None


def select_hdris():
    a = get_json("https://api.polyhaven.com/assets?t=hdris")
    by_cat = {}
    for aid in sorted(a):
        cats = a[aid].get("categories", [])
        key = "indoor" if "indoor" in cats else ("studio" if "studio" in cats else
                                                ("urban" if "urban" in cats else "outdoor"))
        by_cat.setdefault(key, []).append(aid)
    quota = {"indoor": 16, "studio": 8, "urban": 8, "outdoor": 8}
    out = []
    for key, ids in sorted(by_cat.items()):
        step = max(1, len(ids) // quota.get(key, 4))
        for aid in ids[::step][:quota.get(key, 4)]:
            out.append({"id": "hdri_" + aid, "source": "polyhaven", "source_id": aid,
                        "kind": "hdri", "name": a[aid]["name"], "category": key,
                        "tags": a[aid].get("tags", []), "licence": "CC0-1.0"})
    return out[:HDRI_COUNT]


def files_hdri(aid, res="1k"):
    f = get_json(f"https://api.polyhaven.com/files/{aid}")
    e = f["hdri"][res]["hdr"]
    return [{"rel": f"{aid}_{res}.hdr", "url": e["url"]}], f"{aid}_{res}.hdr", res


TEX_KINDS = ["wood", "floor", "fabric", "metal", "plaster", "tiles", "brick", "concrete",
             "rock", "leather", "plastic", "terrazzo", "marble", "carpet", "paint"]


def select_ph_textures():
    a = get_json("https://api.polyhaven.com/assets?t=textures")
    out, seen = [], set()
    per = max(1, PH_TEX_COUNT // len(TEX_KINDS) + 1)
    for kind in TEX_KINDS:
        ids = [k for k in sorted(a) if kind in a[k].get("categories", []) + a[k].get("tags", [])]
        n = 0
        for aid in ids[:: max(1, len(ids) // per)]:
            if aid in seen or n >= per:
                continue
            seen.add(aid)
            n += 1
            out.append({"id": "mat_" + aid, "source": "polyhaven", "source_id": aid,
                        "kind": "material", "name": a[aid]["name"], "category": kind,
                        "tags": a[aid].get("tags", []), "licence": "CC0-1.0"})
    return out[:PH_TEX_COUNT]


def files_ph_texture(aid, res="1k"):
    f = get_json(f"https://api.polyhaven.com/files/{aid}")
    files = []
    for key, rel in (("Diffuse", "color"), ("nor_gl", "normal_gl"), ("Rough", "roughness"),
                     ("arm", "arm"), ("AO", "ao"), ("Displacement", "displacement"),
                     ("Metal", "metallic")):
        if key in f and res in f[key] and "jpg" in f[key][res]:
            e = f[key][res]["jpg"]
            files.append({"rel": f"{rel}.jpg", "url": e["url"]})
        elif key in f and res in f[key] and "png" in f[key][res]:
            e = f[key][res]["png"]
            files.append({"rel": f"{rel}.png", "url": e["url"]})
    return files, "color.jpg", res


def select_ambientcg():
    d = get_json("https://ambientcg.com/api/v2/full_json?type=Material&limit=400&sort=Popular"
                 "&include=downloadData")
    out, cats = [], {}
    for a in d["foundAssets"]:
        cat = a.get("displayCategory") or a.get("category") or "misc"
        if cats.get(cat, 0) >= 2:
            continue
        dl = a["downloadFolders"]["default"]["downloadFiletypeCategories"].get("zip", {})
        link = [x for x in dl.get("downloads", []) if x["attribute"] == "1K-JPG"]
        if not link:
            continue
        cats[cat] = cats.get(cat, 0) + 1
        out.append({"id": "mat_acg_" + a["assetId"].lower(), "source": "ambientcg",
                    "source_id": a["assetId"], "kind": "material", "name": a["assetId"],
                    "category": cat.lower(), "tags": a.get("tags", []), "licence": "CC0-1.0",
                    "_zip": link[0]["downloadLink"]})
        if len(out) >= ACG_COUNT:
            break
    return out


# --------------------------------------------------------------------------------------
# Cache paths
# --------------------------------------------------------------------------------------

def entry_dir(cache, e):
    sub = {"model": "models", "hdri": "hdris", "material": "materials"}[e["kind"]]
    return os.path.join(cache, sub, e["id"])


def _unzip(path, dest):
    with zipfile.ZipFile(path) as z:
        for m in z.infolist():
            name = os.path.normpath(m.filename)
            if name.startswith("..") or os.path.isabs(name):
                continue  # never write outside the entry directory
            target = os.path.join(dest, name)
            if m.is_dir():
                os.makedirs(target, exist_ok=True)
                continue
            os.makedirs(os.path.dirname(target), exist_ok=True)
            if not os.path.exists(target) or os.path.getsize(target) != m.file_size:
                with z.open(m) as src, open(target, "wb") as out:
                    out.write(src.read())


def fetch_entry(cache, e):
    d = entry_dir(cache, e)
    total, new = 0, 0
    for f in e["files"]:
        dest = os.path.join(d, f["rel"])
        digest, size, fetched = download(f["url"], dest, f.get("sha256"), f.get("size"))
        f["sha256"], f["size"] = digest, size
        total += size
        new += size if fetched else 0
        if f.get("unzip"):
            _unzip(dest, d)
    return total, new


# --------------------------------------------------------------------------------------
# Commands
# --------------------------------------------------------------------------------------

def cmd_lock(args):
    cache = cache_dir(args.cache)
    entries = []
    print("selecting ...", file=sys.stderr)
    for e in select_polyhaven_models():
        try:
            files, main, res = files_polyhaven_model(e["source_id"])
        except ValueError as x:
            print(f"  skip {e['id']}: {x}", file=sys.stderr)
            continue
        e.update(files=files, main=main, res=res)
        entries.append(e)
    for e in select_gso():
        files, main, res = files_gso(e["source_id"])
        e.update(files=files, main=main, res=res)
        entries.append(e)
    for e in select_abo(cache):
        files, main, res = files_abo(e)
        e.update(files=files, main=main, res=res)
        entries.append(e)
    for e in select_hdris():
        files, main, res = files_hdri(e["source_id"])
        e.update(files=files, main=main, res=res)
        entries.append(e)
    for e in select_ph_textures():
        files, main, res = files_ph_texture(e["source_id"])
        e.update(files=files, main=main, res=res)
        entries.append(e)
    for e in select_ambientcg():
        e.update(files=[{"rel": "maps.zip", "url": e.pop("_zip"), "unzip": True}],
                 main="maps.zip", res="1k")
        entries.append(e)
    print(f"{len(entries)} entries; downloading and hashing ...", file=sys.stderr)
    ok = []
    for i, e in enumerate(entries):
        try:
            fetch_entry(cache, e)
            ok.append(e)
        except Exception as x:  # a missing upstream file drops the entry, it is not pinned
            print(f"  skip {e['id']}: {x}", file=sys.stderr)
        if i % 25 == 0:
            print(f"  {i}/{len(entries)}", file=sys.stderr)
    ok.sort(key=lambda e: (e["kind"], e["id"]))
    lock = {"schema": SCHEMA, "client": UA, "entries": ok}
    with open(LOCK, "w") as f:
        json.dump(lock, f, indent=1, sort_keys=True)
        f.write("\n")
    print(f"pinned {len(ok)} entries -> {LOCK}", file=sys.stderr)


def load_lock():
    with open(LOCK) as f:
        lock = json.load(f)
    if lock.get("schema") != SCHEMA:
        raise SystemExit(f"unknown lock schema {lock.get('schema')}")
    return lock["entries"]


def cmd_fetch(args):
    cache = cache_dir(args.cache)
    entries = [e for e in load_lock() if not args.kind or e["kind"] == args.kind]
    if args.limit:
        entries = entries[: args.limit]
    total = new = fails = 0
    t0 = time.time()
    for i, e in enumerate(entries):
        try:
            t, n = fetch_entry(cache, e)
            total += t
            new += n
        except Exception as x:
            fails += 1
            print(f"FAIL {e['id']}: {x}", file=sys.stderr)
        if i % 50 == 0:
            print(f"  {i}/{len(entries)} {total / 1e6:.0f} MB", file=sys.stderr)
    print(json.dumps({"entries": len(entries), "failed": fails, "bytes_total": total,
                      "bytes_downloaded": new, "seconds": round(time.time() - t0, 1),
                      "cache": cache}))
    return 1 if fails else 0


def cmd_verify(args):
    cache = cache_dir(args.cache)
    bad = 0
    for e in load_lock():
        for f in e["files"]:
            p = os.path.join(entry_dir(cache, e), f["rel"])
            if not os.path.exists(p) or sha256_file(p) != f["sha256"]:
                bad += 1
                print(f"BAD {e['id']}/{f['rel']}")
    print(f"verify: {bad} bad files")
    return 1 if bad else 0


def cmd_stats(args):
    entries = load_lock()
    by = {}
    for e in entries:
        k = by.setdefault(e["kind"], {"n": 0, "bytes": 0, "categories": {}, "sources": {}})
        k["n"] += 1
        k["bytes"] += sum(f["size"] for f in e["files"])
        k["categories"][e["category"]] = k["categories"].get(e["category"], 0) + 1
        k["sources"][e["source"]] = k["sources"].get(e["source"], 0) + 1
    for k in by.values():
        k["n_categories"] = len(k["categories"])
    print(json.dumps(by, indent=1, sort_keys=True))


def cmd_published(args):
    """Each pinned model's source-published metadata (no engine measurement) as one plain
    JSON for the Blender-Python arm of the room trial: name, our category and the source's,
    published dimensions with their axis convention, listing dimensions and weight where the
    source has them (ABO), tags, licence. Written into the cache (third-party data stays out
    of the repository)."""
    cache = cache_dir(args.cache)
    out = []
    for e in load_lock():
        if e["kind"] != "model":
            continue
        out.append({
            "id": e["id"], "name": e.get("name"), "source": e["source"],
            "source_id": e.get("source_id"), "licence": e.get("licence"),
            "category": e["category"], "source_category": e.get("source_category"),
            "path": os.path.join("models", e["id"], e["main"]),
            "source_dims_m": e.get("source_dims_m"), "source_dims_note": e.get("source_dims_note"),
            "listing_dims_m": e.get("listing_dims_m"), "listing_mass_kg": e.get("listing_mass_kg"),
            "tags": e.get("tags", []),
        })
    path = os.path.join(cache, "published_metadata.json")
    with open(path, "w") as f:
        json.dump({"schema": "published-metadata/1",
                   "note": "as published by each source; not measured", "models": out},
                  f, indent=1)
    n_dims = sum(1 for m in out if m["source_dims_m"] or m["listing_dims_m"])
    n_mass = sum(1 for m in out if m["listing_mass_kg"])
    print(f"published: {len(out)} models, {n_dims} with dimensions, {n_mass} with weight -> {path}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("lock", "fetch", "verify", "stats", "published"):
        p = sub.add_parser(name)
        p.add_argument("--cache")
        if name == "fetch":
            p.add_argument("--kind", choices=["model", "hdri", "material"])
            p.add_argument("--limit", type=int)
    a = ap.parse_args()
    return {"lock": cmd_lock, "fetch": cmd_fetch, "verify": cmd_verify,
            "stats": cmd_stats, "published": cmd_published}[a.cmd](a) or 0


if __name__ == "__main__":
    sys.exit(main())
