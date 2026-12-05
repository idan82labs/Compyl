# SPDX-License-Identifier: GPL-3.0-or-later
"""Test-side writer/reader helpers for bake packages and scene manifests (numpy only).

Mirrors docs/world/schema/bake_package.md; the Rust writer is crates/forma-world/src/bridge/bake.rs."""

import hashlib
import json
import math
import os

import numpy as np


class BufWriter:
    def __init__(self):
        self.b = bytearray()

    def put(self, arr, dtype):
        a = np.ascontiguousarray(np.asarray(arr).astype(np.dtype(dtype).newbyteorder("<")))
        self.b.extend(b"\0" * ((-len(self.b)) % 8))
        off = len(self.b)
        self.b.extend(a.tobytes())
        return {"buf": "keys.bin", "offset": off, "dtype": a.dtype.str, "shape": list(a.shape)}


def write_bake(out_dir, fps, armatures=(), objects=None, events=(), seed=0):
    """armatures: [{object, take, bones, frames, rot[F,B,4] wxyz, loc[F,B,3] m, root?}],
    objects: {names, frames, matrices[F,N,4,4]}."""
    os.makedirs(out_dir, exist_ok=True)
    w = BufWriter()
    arms = []
    for a in armatures:
        e = {"object": a["object"], "take": a.get("take", "take"), "bones": list(a["bones"]),
             "frames": w.put(np.asarray(a["frames"], np.int32), "<i4"),
             "rotation": w.put(a["rot"], "<f8"), "location": w.put(a["loc"], "<f8"),
             "root": w.put(a["root"], "<f8") if a.get("root") is not None else None}
        if a.get("rest_fingerprint"):
            e["rest_fingerprint"] = a["rest_fingerprint"]
        arms.append(e)
    objs = None
    if objects is not None:
        objs = {"names": list(objects["names"]),
                "frames": w.put(np.asarray(objects["frames"], np.int32), "<i4"),
                "matrices": w.put(objects["matrices"], "<f8")}
    data = bytes(w.b)
    with open(os.path.join(out_dir, "keys.bin"), "wb") as f:
        f.write(data)
    m = {"schema": "forma.bake/1", "fps": float(fps),
         "frame_start": int(min([a["frames"][0] for a in armatures]
                                + ([objects["frames"][0]] if objects else []))),
         "provenance": {"engine": "python-test-writer", "seed": seed, "lint": None},
         "buffers": [{"name": "keys.bin", "bytes": len(data),
                      "sha256": hashlib.sha256(data).hexdigest()}],
         "armatures": arms, "objects": objs, "events": list(events)}
    with open(os.path.join(out_dir, "bake.json"), "w") as f:
        json.dump(m, f, separators=(",", ":"))
    return out_dir


def load_manifest(pull_dir):
    m = json.load(open(os.path.join(pull_dir, "scene.json")))
    bufs = {b["name"]: open(os.path.join(pull_dir, "buffers", b["name"]), "rb").read()
            for b in m["buffers"]}

    def arr(ref):
        dt = np.dtype(ref["dtype"])
        n = int(np.prod(ref["shape"]))
        return np.frombuffer(bufs[ref["buf"]], dtype=dt, count=n,
                             offset=ref["offset"]).reshape(ref["shape"])
    return m, arr


def mat(m16):
    return np.array(m16, dtype=np.float64).reshape(4, 4)


def quat_from_mat(R):
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q)


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def axis_angle_quat(axis, ang):
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    return np.concatenate([[math.cos(ang / 2)], axis * math.sin(ang / 2)])


def smooth_motion(bones, frames, seed, amp_deg=35.0, loc_bones=(), loc_amp_m=0.05):
    """Random smooth rotations (sum of sines about random axes) and optional translations."""
    rng = np.random.default_rng(seed)
    F, B = len(frames), len(bones)
    rot = np.zeros((F, B, 4))
    loc = np.zeros((F, B, 3))
    t = np.asarray(frames, float)
    for bi, name in enumerate(bones):
        axes = rng.normal(size=(3, 3))
        freqs = rng.uniform(0.02, 0.12, size=3)
        phases = rng.uniform(0, 2 * math.pi, size=3)
        amps = np.radians(amp_deg) * rng.uniform(0.3, 1.0, size=3)
        for fi in range(F):
            q = np.array([1.0, 0, 0, 0])
            for j in range(3):
                q = quat_mul(q, axis_angle_quat(axes[j], amps[j] * math.sin(freqs[j] * t[fi]
                                                                             + phases[j])))
            rot[fi, bi] = q
        if name in loc_bones:
            lf = rng.uniform(0.03, 0.1, size=3)
            lp = rng.uniform(0, 2 * math.pi, size=3)
            for fi in range(F):
                loc[fi, bi] = loc_amp_m * np.sin(lf * t[fi] + lp)
    return rot, loc
