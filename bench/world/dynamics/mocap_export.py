"""Export a prepared CMU mocap clip (`prep/<id>/fk.npz` + `prep.json`) as plain JSON for the
projection's mocap test (`crates/forma-world/tests/wbto_mocap.rs`), which retargets it onto
the mannequin.

The prepared arrays are world-space forward kinematics at 120 fps, Z up, metres: per bone
`head`, `tail` and `rot` (the world rotation taking the rest bone to the posed bone,
`tail - head = rot @ (rest_tail - rest_head)`), plus the rest pose and hierarchy. This script
only resamples (every `120 / fps`-th frame, no filtering), trims, subtracts the fitted floor
height (`prep.json: floor.floor_z`) and passes on the prep's rest sole frames (`sole`); it
does no retargeting.

Usage: mocap_export.py --prep DIR --out FILE.json [--fps 24] [--start-s 0] [--seconds S]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--prep", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--fps", type=float, default=24.0)
    ap.add_argument("--start-s", type=float, default=0.0)
    ap.add_argument("--seconds", type=float, default=None)
    args = ap.parse_args()
    d = Path(args.prep)
    z = np.load(d / "fk.npz")
    info = json.loads((d / "prep.json").read_text())
    src_fps = float(info.get("fps", 120.0))
    step = int(round(src_fps / args.fps))
    if step < 1 or abs(src_fps / step - args.fps) > 1e-9:
        raise SystemExit(f"cannot resample {src_fps} fps to {args.fps} fps by decimation")
    n = z["head"].shape[0]
    trim = info.get("clip", {}).get("trim") or info.get("trim")
    lo, hi = (int(trim[0]), int(trim[1])) if trim else (0, n)
    lo += int(round(args.start_s * src_fps))
    if args.seconds is not None:
        hi = min(hi, lo + int(round(args.seconds * src_fps)) + 1)
    idx = np.arange(lo, hi, step)
    floor = float(info["floor"]["floor_z"])
    head = z["head"][idx].copy()
    tail = z["tail"][idx].copy()
    head[..., 2] -= floor
    tail[..., 2] -= floor
    out = {
        "schema": "forma-world-bench/mocap@1",
        "id": info["clip"]["id"],
        "kind": info["clip"]["kind"],
        "desc": info["clip"]["desc"],
        "fps": args.fps,
        "source_fps": src_fps,
        "source_frames": [int(idx[0]), int(idx[-1])],
        "floor_z_removed": floor,
        "names": [str(x) for x in z["names"]],
        "parent": [int(x) for x in z["parent"]],
        "rest_head": z["rest_head"].tolist(),
        "rest_tail": z["rest_tail"].tolist(),
        "head": head.round(6).tolist(),
        "tail": tail.round(6).tolist(),
        "rot": z["rot"][idx].reshape(len(idx), -1, 9).round(9).tolist(),
        # Sole frames of the rest pose (prep's fit): downward sole normal and forward
        # direction of foot and toes, world axes of the rest pose.
        "sole": {
            side: {k: info["sole"]["sides"][side][k] for k in ("n_foot", "fwd", "n_toe", "fwd_toe")}
            for side in ("L", "R")
        },
    }
    Path(args.out).write_text(json.dumps(out))
    print(json.dumps({"id": out["id"], "frames": len(idx), "seconds": (len(idx) - 1) / args.fps}))


if __name__ == "__main__":
    main()
