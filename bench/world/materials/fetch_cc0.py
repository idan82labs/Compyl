# SPDX-License-Identifier: GPL-3.0-or-later
"""Fetch the CC0 material corpus (deliverable 6b) into a cache directory and verify it.

    python3 -I fetch_cc0.py CACHE_DIR

Downloads 14 ambientCG materials (1K JPG sets, CC0 1.0) and one Poly Haven HDRI (CC0),
checks every file against the sha256 below and extracts only the maps the corpus uses
(Color, Roughness, Metalness, NormalGL, Opacity) into CACHE_DIR/<id>/. Nothing else from the
archives is extracted or opened (they also contain .blend/.usdc/.mtlx files; ignored). The raw
assets are not committed. Requests carry no identifying data: plain GETs to public URLs with
a generic user agent. Already-present files with the right hash are not downloaded again.
Proxy and CA settings come from the environment (HTTPS_PROXY, SSL_CERT_FILE).
"""
import hashlib
import os
import ssl
import sys
import urllib.request
import zipfile

AMBIENTCG = "https://ambientcg.com/get?file={id}_1K-JPG.zip"
# id -> sha256 of {id}_1K-JPG.zip (fetched 2026-12-05).
MATERIALS = {
    "Bricks076C": "1e6e40cbadaf97d0be6cc0b1dd973feadf6f005192cb9f2e36470e1ef1458f0f",
    "Concrete034": "5839d284d94ffb8d2a56df742ec522b13dd311c52dbd42b8fd33f0409ceedb81",
    "Fabric030": "82d4d00ccf901cf4707c5489005945ab8574933fc60437e26c6737f0436699e0",
    "Fence006": "83cfa08955c1d3bb1df128044691adafe9db7be306e1060d08483cc77007637c",
    "Ground054": "b325ec2f167dce95a0fabc61a2104641288cf20915419578c3efdb46200c563e",
    "Leather037": "7ec86a1e5e4a1a8ddf1db9bf999dd3f495eaa109b72406d7ff2eb65f1b6775fc",
    "Marble006": "21328b7123f40fd49842d8f8934048033445ac248ec60fe75ccb5eae3b3ea774",
    "Metal032": "9e4f363905a647958c273154fa125d2a6440892d0e583f9b3af24bb08b5afc3c",
    "Metal046A": "9b6ce754393bc7dd7899ce3874576ad504d33aa380098aa2751ce1f6e4981b37",
    "PavingStones092": "4e2fb75243e38de8c23cc7740f2ef34ff933f30994590b221631b13167feedf5",
    "Planks021": "9a593ffe4194132bd8c881558b47107f2c3c739018bbdad12fca5d877c90746a",
    "Rock030": "2fd0bc2d214e2487c19062ed0798a85dd135b41cfc12bbaed42d5acae238f989",
    "Tiles074": "28a40cb36d3c265f17c798c52aa3ea7cdcb8c949b80c49692b0a855e9637c677",
    "Wood049": "74ec51bcf5ddfc2e9af6205dc5cbcc90ad51c22117e013ff8b1c7258f8ecbc69",
}
HDRI = (
    "studio_small_09_1k.hdr",
    "https://dl.polyhaven.org/file/ph-assets/HDRIs/hdr/1k/studio_small_09_1k.hdr",
    "e7cfda5f4e98e623db12b8bfd0184e048488e4855d9c83e2751fb44a32e80c45",
)
MAPS = ("Color", "Roughness", "Metalness", "NormalGL", "Opacity")


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def fetch(url, path, digest):
    if os.path.exists(path) and sha256(path) == digest:
        return
    ctx = ssl.create_default_context(cafile=os.environ.get("SSL_CERT_FILE"))
    req = urllib.request.Request(url, headers={"User-Agent": "asset-fetch/1"})
    tmp = path + ".part"
    with urllib.request.urlopen(req, context=ctx, timeout=300) as r, open(tmp, "wb") as f:
        while True:
            b = r.read(1 << 20)
            if not b:
                break
            f.write(b)
    got = sha256(tmp)
    if got != digest:
        os.remove(tmp)
        sys.exit(f"sha256 mismatch for {url}: {got}")
    os.replace(tmp, path)


def main():
    cache = os.path.abspath(sys.argv[1])
    dl = os.path.join(cache, "dl")
    os.makedirs(dl, exist_ok=True)
    for mid, digest in MATERIALS.items():
        z = os.path.join(dl, f"{mid}_1K-JPG.zip")
        fetch(AMBIENTCG.format(id=mid), z, digest)
        out = os.path.join(cache, mid)
        os.makedirs(out, exist_ok=True)
        with zipfile.ZipFile(z) as zf:
            for m in MAPS:
                name = f"{mid}_1K-JPG_{m}.jpg"
                if name in zf.namelist():
                    with zf.open(name) as src, open(os.path.join(out, f"{m}.jpg"), "wb") as dst:
                        dst.write(src.read())
        print(mid, sorted(os.listdir(out)))
    name, url, digest = HDRI
    fetch(url, os.path.join(cache, name), digest)
    print(name, "ok")


if __name__ == "__main__":
    main()
