"""Crop and round exported CMU control clips into the lint's test fixtures.

Usage: python make_fixtures.py <export_dir> <fixtures_dir>

Reads `<id>_B_24_fallback.json` (written by `lint.py export`, the study's 24 fps clips with
the proportional sole fallback) and writes `<id>_24.json` with frames cropped to the
range below and floats rounded to 5 decimals (0.01 mm / 1e-5 in quaternion components).
"""

import json
import sys
from pathlib import Path

# id -> (first frame index, frame count); None = whole clip.
CLIPS = {
    "140_07": (0, 72),  # stand
    "16_15": (0, None),  # walk
    "16_01": (0, None),  # jump
    "16_35": (0, None),  # run
    "16_17": (0, None),  # walk turn
}


def rnd(v):
    if isinstance(v, float):
        return round(v, 5)
    if isinstance(v, list):
        return [rnd(x) for x in v]
    if isinstance(v, dict):
        return {k: rnd(x) for k, x in v.items()}
    return v


def main():
    src, dst = Path(sys.argv[1]), Path(sys.argv[2])
    dst.mkdir(parents=True, exist_ok=True)
    for cid, (a, n) in CLIPS.items():
        d = json.loads((src / f"{cid}_B_24_fallback.json").read_text())
        b = len(d["object"]) if n is None else a + n
        d["object"] = d["object"][a:b]
        for t in d["tracks"]:
            for k in ("rot", "loc"):
                if k in t and t[k]:
                    t[k] = t[k][a:b]
        d["frame_start"] = d.get("frame_start", 1) + a
        out = dst / f"{cid}_24.json"
        out.write_text(json.dumps(rnd(d), separators=(",", ":")))
        print(out, out.stat().st_size, b - a, "frames")


if __name__ == "__main__":
    main()
