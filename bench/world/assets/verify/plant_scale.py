#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Round 2, scale detector: planted mis-scaled copies of real assets.

Bases: assets whose library verdict is `ok`, not from ABO (no listing to lean on), one per
category, chosen by a seed among categories, fewest library peers first. Each copy keeps the
original name, tags and category (a mis-exported file of the same object) and is scaled by
one of: x1000 (mm read as m), x0.001, x39.37 (m read as inch), x0.0254, x100, x0.01,
x2, x0.5, per-axis z*2, per-axis x*0.5. Unscaled copies of the same bases are the controls.
Recall = planted copies flagged `wrong_scale` (or `suspect`, counted separately); false
flags = controls not `ok`. Written as Z-up OBJ into a private cache with its own lock and
ingested by the engine CLI.

    FORMA_ASSET_CACHE=<real cache> FORMA_ASSET_LIB=<real library> \
      python plant_scale.py --bin target/release/forma-world --work DIR --out plant.json
"""
import argparse, collections, hashlib, json, os, random, subprocess, sys
import numpy as np
import trimesh
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlib  # noqa

T = [("x1000", (1000, 1000, 1000)), ("x0.001", (1e-3,) * 3), ("x39.37", (39.37,) * 3),
     ("x0.0254", (0.0254,) * 3), ("x100", (100,) * 3), ("x0.01", (0.01,) * 3),
     ("x2", (2, 2, 2)), ("x0.5", (0.5, 0.5, 0.5)), ("z*2", (1, 1, 2)), ("x*0.5", (0.5, 1, 1))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True); ap.add_argument("--work", required=True)
    ap.add_argument("--out", required=True); ap.add_argument("--n", type=int, default=40)
    ap.add_argument("--seed", type=int, default=13); ap.add_argument("--exclude", default="")
    a = ap.parse_args()
    cache, lib = os.environ["FORMA_ASSET_CACHE"], os.environ["FORMA_ASSET_LIB"]
    L = vlib.lock()
    priors = json.load(open(os.path.join(os.path.dirname(__file__), "../../../../crates/forma-world/src/assets/priors.json")))["categories"]
    excl = set(a.exclude.split(",")) if a.exclude else set()
    recs = {}
    for f in sorted(os.listdir(lib)):
        if f.endswith(".json") and f not in ("ingest_rows.json", "index.json"):
            r = json.load(open(os.path.join(lib, f)))
            if r["scale"]["verdict"] == "ok" and r["source"] != "abo" and r["mesh"]["tris"] < 150000 and r["id"] not in excl:
                recs[r["id"]] = r
    by = collections.defaultdict(list)
    for i, r in recs.items():
        by[r["category"]].append(i)
    rng = random.Random(a.seed)
    cats = sorted(by, key=lambda c: (priors.get(c, {}).get("n", 0), c))[: a.n]
    bases = [rng.choice(sorted(by[c])) for c in cats]
    ccache = os.path.join(a.work, "cache"); clib = os.path.join(a.work, "lib")
    os.makedirs(clib, exist_ok=True)
    entries, meta = [], {}
    for k, bid in enumerate(bases):
        m, _ = vlib.normalise(vlib.load_source(cache, L[bid]))
        tname, f = T[k % len(T)]
        for kind, fac in (("plant", f), ("control", (1, 1, 1))):
            pid = f"{kind}_{k:02d}_{bid}"[:60]
            mm = trimesh.Trimesh(m.vertices * np.array(fac), m.faces, process=False)
            d = os.path.join(ccache, "models", pid); os.makedirs(d, exist_ok=True)
            p = os.path.join(d, "model.obj"); mm.export(p)
            h = hashlib.sha256(open(p, "rb").read()).hexdigest()
            e = L[bid]
            entries.append({"id": pid, "kind": "model", "source": "planted", "source_id": bid, "name": e["name"],
                            "category": e["category"], "tags": e.get("tags", []), "licence": "", "main": "model.obj",
                            "files": [{"rel": "model.obj", "url": "file://", "sha256": h, "size": os.path.getsize(p)}]})
            meta[pid] = {"base": bid, "kind": kind, "transform": tname if kind == "plant" else "none",
                         "category": e["category"], "name": e["name"], "peers_n": priors.get(e["category"], {}).get("n", 0)}
    lock = os.path.join(a.work, "lock.json")
    json.dump({"schema": "forma.assets.lock/1", "entries": entries}, open(lock, "w"))
    env = dict(os.environ, FORMA_ASSET_CACHE=ccache, FORMA_ASSET_LIB=clib, FORMA_ASSET_LOCK=lock)
    crashes = {}
    for pid in meta:  # one process per asset: an abort must not take the others with it
        try:
            p = subprocess.run([a.bin, "world", f"assets ingest force threads=1 only={pid}", "--session",
                                os.path.join(a.work, "s")], env=env, capture_output=True, text=True, timeout=900)
            if not os.path.exists(os.path.join(clib, pid + ".json")):
                crashes[pid] = (p.returncode, (p.stderr or p.stdout).strip().splitlines()[0][:160] if (p.stderr or p.stdout).strip() else "")
        except subprocess.TimeoutExpired:
            crashes[pid] = ("timeout", "")
    rows = []
    for pid, mt in meta.items():
        if pid in crashes:
            rows.append(dict(mt, id=pid, verdict="CRASH", factor=None, basis=[str(crashes[pid])])); continue
        r = json.load(open(os.path.join(clib, pid + ".json")))
        sv = r["scale"]
        rows.append(dict(mt, id=pid, verdict=sv["verdict"], factor=(sv.get("likely_factor") or [None])[0],
                         basis=[ev.get("kind") or ev.get("source") for ev in sv.get("evidence", [])][:4]))
    pl = [x for x in rows if x["kind"] == "plant"]; co = [x for x in rows if x["kind"] == "control"]
    byt = collections.defaultdict(lambda: collections.Counter())
    for x in pl:
        byt[x["transform"]][x["verdict"]] += 1
    res = {"bases": len(bases), "plants": len(pl), "flag_wrong_scale": sum(x["verdict"] == "wrong_scale" for x in pl),
           "flag_suspect": sum(x["verdict"] == "suspect" for x in pl),
           "controls_not_ok": [x for x in co if x["verdict"] != "ok"],
           "crashes": {k: v for k, v in crashes.items()},
           "by_transform": {k: dict(v) for k, v in byt.items()},
           "factor_named_correctly": sum(1 for x in pl if x["factor"] and x["transform"].startswith("x")
                                         and abs(np.log(x["factor"] * float(x["transform"][1:]))) < 0.05),
           "rows": rows}
    json.dump(res, open(a.out, "w"), indent=1)
    print(json.dumps({k: v for k, v in res.items() if k != "rows"}, indent=1))


if __name__ == "__main__":
    main()
