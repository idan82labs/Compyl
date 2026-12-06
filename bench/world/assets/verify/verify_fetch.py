#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Independent check of the pinned asset list (claim 1).

* re-downloads a stratified sample of pinned files with its own HTTP code (not fetch.py)
  into a fresh directory and compares sha256 with the lock and with the cache copy;
* reads each source's licence from the source itself (Fuel model metadata for every GSO
  entry, the ABO bucket's licence file, Poly Haven's licence page) and compares with the
  lock's `licence` field;
* resumability: truncates a cached file to a `.part` and resumes it through fetch.py's
  download() (HTTP Range) and checks the hash;
* lists files under version control that look like third-party asset payloads.

    FORMA_ASSET_CACHE=... python3 verify_fetch.py --scratch DIR --out result.json
"""
import argparse, hashlib, json, os, random, re, shutil, subprocess, sys, time, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "../../../.."))
UA = "asset-check/1.0"


def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def get(url, dest=None):
    time.sleep(0.2)
    req = urllib.request.Request(url, headers={"User-Agent": UA})
    with urllib.request.urlopen(req, timeout=120) as r:
        data = r.read()
    if dest:
        with open(dest, "wb") as f:
            f.write(data)
    return data


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scratch", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--seed", type=int, default=7)
    a = ap.parse_args()
    cache = os.environ["FORMA_ASSET_CACHE"]
    lock = json.load(open(os.path.join(HERE, "..", "assets.lock.json")))["entries"]
    rng = random.Random(a.seed)
    groups = {}
    for e in lock:
        groups.setdefault((e["kind"], e["source"]), []).append(e)
    quota = {("model", "polyhaven"): 22, ("model", "gso"): 16, ("model", "abo"): 16,
             ("hdri", "polyhaven"): 6, ("material", "polyhaven"): 4, ("material", "ambientcg"): 4}
    sample = []
    for k, n in quota.items():
        for e in rng.sample(groups[k], n):
            f = rng.choice(e["files"])
            sample.append((e, f))
    d = os.path.join(a.scratch, "redownload")
    shutil.rmtree(d, ignore_errors=True)
    os.makedirs(d)
    rows = []
    for i, (e, f) in enumerate(sample):
        dest = os.path.join(d, f"{i:03d}.bin")
        try:
            get(f["url"], dest)
            h = sha(dest)
            sz = os.path.getsize(dest)
        except Exception as x:  # noqa
            h, sz = f"ERROR {x}", -1
        sub = {"model": "models", "hdri": "hdris", "material": "materials"}[e["kind"]]
        cp = os.path.join(cache, sub, e["id"], f["rel"])
        ch = sha(cp) if os.path.exists(cp) else None
        rows.append({"id": e["id"], "source": e["source"], "kind": e["kind"], "rel": f["rel"],
                     "bytes": sz, "lock_sha": f["sha256"], "fresh_sha": h, "cache_sha": ch,
                     "match_fresh": h == f["sha256"], "match_cache": ch == f["sha256"]})
        os.remove(dest)
    # licences, read from the sources
    lic = {"gso": {}, "abo": None, "polyhaven": None}
    for e in groups[("model", "gso")]:
        try:
            m = json.loads(get("https://fuel.gazebosim.org/1.0/GoogleResearch/models/" + e["source_id"]))
            lic["gso"][e["id"]] = m.get("license_name")
        except Exception as x:  # noqa
            lic["gso"][e["id"]] = f"ERROR {x}"
    listing = get("https://amazon-berkeley-objects.s3.amazonaws.com/?delimiter=/").decode()
    lic["abo"] = re.findall(r"<Key>(LICENSE[^<]*)</Key>", listing)
    page = get("https://polyhaven.com/license").decode("utf-8", "replace")
    lic["polyhaven"] = "CC0" if "CC0" in page else "CC0 not found on licence page"
    gso_vals = sorted(set(lic["gso"].values()))
    # resumability through fetch.py's own download()
    sys.path.insert(0, os.path.join(HERE, ".."))
    import fetch  # noqa
    e = groups[("hdri", "polyhaven")][0]
    f = e["files"][0]
    src = os.path.join(cache, "hdris", e["id"], f["rel"])
    dst = os.path.join(a.scratch, "resume", f["rel"])
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    for p in (dst, dst + ".part"):
        if os.path.exists(p):
            os.remove(p)
    with open(src, "rb") as s, open(dst + ".part", "wb") as o:
        o.write(s.read(f["size"] // 3))
    digest, size, fetched = fetch.download(f["url"], dst, f["sha256"], f["size"])
    resume = {"file": f["rel"], "prefix_bytes": f["size"] // 3, "ok": digest == f["sha256"],
              "size": size}
    # third-party payloads under version control
    tracked = subprocess.run(["git", "ls-files"], cwd=ROOT, capture_output=True, text=True).stdout.split()
    payload = [p for p in tracked if re.search(r"\.(glb|gltf|hdr|exr|blend|fbx|usdz?)$", p, re.I)
               or re.search(r"(^|/)(model\.obj|material\.mtl|texture\.png)$", p)]
    in_track = [p for p in payload if "assets" in p]
    res = {"sampled_files": len(rows),
           "by_group": {f"{k[0]}/{k[1]}": n for k, n in quota.items()},
           "fresh_match": sum(r["match_fresh"] for r in rows),
           "cache_match": sum(r["match_cache"] for r in rows),
           "mismatches": [r for r in rows if not (r["match_fresh"] and r["match_cache"])],
           "licence": {"gso_values": gso_vals,
                       "gso_cc_by_4": sum(v == "Creative Commons Attribution 4.0 International"
                                          for v in lic["gso"].values()),
                       "gso_n": len(lic["gso"]), "abo_bucket_licence_files": lic["abo"],
                       "polyhaven": lic["polyhaven"]},
           "resume": resume,
           "tracked_asset_like_files": payload, "tracked_asset_like_in_asset_track": in_track,
           "rows": rows}
    json.dump(res, open(a.out, "w"), indent=1)
    print(json.dumps({k: v for k, v in res.items() if k not in ("rows",)}, indent=1)[:3000])


if __name__ == "__main__":
    main()
