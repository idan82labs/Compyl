"""Stage 1: download the control clips from the CMU Graphics Lab Motion Capture Database and check sha256.

  python -I fetch.py --out RAW_DIR      (RAW_DIR must be empty or hold only previously fetched files)

Source: CMU Graphics Lab Motion Capture Database, http://mocap.cs.cmu.edu/ ("The data used in this project was
obtained from mocap.cs.cmu.edu. The database was created with funding from NSF EIA-0196217."). The site's terms
allow free use, including derivative work; raw files are NOT committed, only this list and derived numbers.
The site serves plain HTTP (its HTTPS certificate chain did not verify through our proxy), so integrity rests on
the pinned sha256 below. Downloads are untrusted data: only parsed as text by asfamc.py.
"""
import argparse
import hashlib
import os
import sys
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from clips import BASE_URL, CLIPS  # noqa: E402

SHA256 = {
    "02.asf": "c9f5ff45b4437b279f58b95dacf017afd3135373096274df69436a9354d796cf",
    "07.asf": "c29414591d76a34885bff0b04a2666bf9659f869751a2549591c55277cf95b04",
    "08.asf": "bcef1f4ec4741c1790ad488504fb0d46f2bf8409f75c7b9c88955f03c39852c9",
    "113.asf": "7787c299639b95360a6469542d6543002b0b2d2d1cb6866c20bc11651ea74d63",
    "118.asf": "b52dcebf210444bda1809bf5a35604c07bfcdd4eacdd6210febf3f7f7f765375",
    "140.asf": "13d3c7488671d3902c0ea7faa672e1c79465c034c050de88668ace164e519a37",
    "16.asf": "2323f876564610f84bfbec9b90b8ebffb57515673b7f4a45b0fb0849af465bdb",
    "35.asf": "2a8e2eda3c0d7d828566b2a9a8ab36b2b8b3864110574e8b73c8f069fded416c",
    "69.asf": "c3019031ae5789b1d43d3bba424229ac544ccc68bb8c06e7d67bf75b1c41605f",
    "91.asf": "de06a1ee5d917e4bd23461e22e49b43591ed8d9bd84a92d6b6927f423a972b30",
    "02_01.amc": "1503c481f4726e640c77888f0c841dd3be0694684bcd32296cf53685c6fc1492",
    "07_01.amc": "3ca8e8b834481c97c32e9dd555f8c9023e33b6c52d93c9d556c83570204bf3f2",
    "07_12.amc": "f017a78b4431e73ade6cd20d0d2323fc6e451dd4e43c247ddb19a19e6a2df6f2",
    "08_01.amc": "419bd4d87d873de13a57791f12008b107acc4a24abbc678332423390921d082c",
    "08_04.amc": "518cf5b5e4815fe2f8e7a6f464dc8d362331994973ec27be2a3e11516c8da926",
    "113_21.amc": "44fcfef5adbb5f6497c7878576aa9f3b4ad085ec3e9e797cff695d63a839acfc",
    "118_10.amc": "1fb349f6691ebc789eece827e5203b414448bc61467b78ec75969bba9bd992c8",
    "140_06.amc": "c3964ee9fc83bf1c92de5f0f413e47cf5fe50569774541b9615b60ffffbb30f9",
    "140_07.amc": "543b7172ddd9ef6dc11b2d50920647151c9626da4081f9c70448cf00f8499426",
    "16_01.amc": "88cb269478dc81ada9645965b034c596731794ed266a8d58828271ed45e1ea7a",
    "16_05.amc": "6467f78aad0529d2b9eb6f2f2633b518c299da66959a2171ec73ba40e017787f",
    "16_15.amc": "0873a7753a04c34de2a94dc768b61ef4ed8395f0bd351c2019864b16883b0f89",
    "16_17.amc": "a59f9c90eb2af8197c6390edddbcf761bbec1cf03b6907128212102fe2123a2c",
    "16_21.amc": "351283886a5fcc555f187068955472b284f00c51df44d612a1a21da271f1ad92",
    "16_35.amc": "28e83b8ee8ff46e15cb7d41d5e77faaefe3e06cf165f05fb18dd348457bdf387",
    "35_01.amc": "0743f4ea48e7e199cd56b2810b5ce81f8ede08d32ff79aa4e363c44cc4fe33aa",
    "35_02.amc": "c2573ac32712c503d0d957a4708e0f3488348269485cdc7b00266b44d116c903",
    "35_17.amc": "8096cd53878242dbc35e987288cef6ae81d4e1c0e207086639bbed5cc06c8fee",
    "69_20.amc": "501274874f64a754d93c50e25053860920dbd20edb1cb1d30e96d30a5da05d91",
    "91_39.amc": "edd8b3457e4d1b666ba154046f07b0cabc7d7c59530eca4e3a69b707e8d086f1",
}


def url_of(fname):
    subj = fname.split("_")[0].split(".")[0]
    return f"{BASE_URL}/{int(subj):02d}/{fname}"


def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    want = set()
    for c in CLIPS:
        want.add(c["id"].split("_")[0] + ".asf")
        want.add(c["id"] + ".amc")
    bad = []
    for fn in sorted(want):
        p = os.path.join(a.out, fn)
        if not (os.path.exists(p) and sha(p) == SHA256[fn]):
            req = urllib.request.Request(url_of(fn), headers={"User-Agent": "mocap-fetch/1.0"})
            with urllib.request.urlopen(req, timeout=120) as r, open(p + ".part", "wb") as f:
                f.write(r.read())
            os.replace(p + ".part", p)
        ok = sha(p) == SHA256[fn]
        print(("OK  " if ok else "BAD ") + fn)
        if not ok:
            bad.append(fn)
    if bad:
        raise SystemExit(f"sha256 mismatch: {bad}")


if __name__ == "__main__":
    main()
