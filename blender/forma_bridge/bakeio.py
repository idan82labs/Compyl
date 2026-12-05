# SPDX-License-Identifier: GPL-3.0-or-later
"""Reader for bake packages (schema ``forma.bake/1``, docs/world/schema/bake_package.md).

A package is a directory with ``bake.json`` and the ``.bin`` buffers it names. Every buffer
is checked against its recorded size and sha256 and must sit inside the package directory;
every array reference is bounds- and dtype-checked; every value must be finite."""

import hashlib
import json
import os

import numpy as np

from .core import CTX, BridgeError

SCHEMA = "forma.bake/1"
_DTYPES = {"<f8", "<f4", "<i4"}
MAX_BYTES = 2 * 1024 ** 3


class ArmatureKeys:
    def __init__(self, object, take, bones, frames, rot, loc, root, rest_fingerprint):
        self.object = object
        self.take = take
        self.bones = bones
        self.frames = frames
        self.rot = rot
        self.loc = loc
        self.root = root
        self.rest_fingerprint = rest_fingerprint


class ObjectTracks:
    def __init__(self, names, frames, matrices):
        self.names = names
        self.frames = frames
        self.matrices = matrices


class Package:
    def __init__(self):
        self.sha256 = None
        self.dir = None
        self.fps = None
        self.frame_start = None
        self.provenance = {}
        self.armatures = []
        self.objects = None
        self.events = []


def _bad(msg, **kw):
    return BridgeError("BAKE_INVALID", msg, **kw)


def load(path):
    """``path`` is the package directory or its ``bake.json`` (already jail-checked)."""
    mpath = os.path.join(path, "bake.json") if os.path.isdir(path) else path
    if not os.path.isfile(mpath):
        raise BridgeError("NOT_FOUND", "bake.json not found", path=CTX.jail.rel(mpath))
    pdir = os.path.dirname(mpath)
    raw = open(mpath, "rb").read()
    try:
        m = json.loads(raw)
    except ValueError as e:
        raise _bad(f"bake.json is not valid JSON: {e}")
    if not isinstance(m, dict) or m.get("schema") != SCHEMA:
        raise _bad(f"schema must be {SCHEMA!r}", got=m.get("schema") if isinstance(m, dict) else None)
    pkg = Package()
    pkg.sha256 = hashlib.sha256(raw).hexdigest()
    pkg.dir = pdir
    pkg.fps = _num(m.get("fps"), "fps")
    pkg.frame_start = m.get("frame_start")
    pkg.provenance = m.get("provenance") or {}
    bufs = {}
    for b in m.get("buffers") or []:
        name = b.get("name")
        if not isinstance(name, str) or not name or os.path.basename(name) != name \
                or name in (".", ".."):
            raise _bad("buffer names must be plain file names", name=name)
        real = os.path.realpath(os.path.join(pdir, name))
        if os.path.dirname(real) != os.path.realpath(pdir):
            raise _bad("buffer escapes the package directory", name=name)
        CTX.jail.read_path(real, "buffer")
        size = os.path.getsize(real)
        if size != b.get("bytes") or size > MAX_BYTES:
            raise _bad("buffer size mismatch", name=name, expected=b.get("bytes"), got=size)
        data = open(real, "rb").read()
        if hashlib.sha256(data).hexdigest() != b.get("sha256"):
            raise _bad("buffer sha256 mismatch", name=name)
        bufs[name] = data

    def arr(ref, what, shape_tail=None):
        if not isinstance(ref, dict):
            raise _bad(f"{what} must be an array reference")
        data = bufs.get(ref.get("buf"))
        if data is None:
            raise _bad(f"{what} names an unknown buffer", buf=ref.get("buf"))
        dt = ref.get("dtype")
        if dt not in _DTYPES:
            raise _bad(f"{what}: dtype must be one of {sorted(_DTYPES)}")
        shape = ref.get("shape")
        if (not isinstance(shape, list) or not shape
                or not all(isinstance(x, int) and x >= 0 for x in shape)):
            raise _bad(f"{what}: bad shape")
        off = ref.get("offset", 0)
        n = int(np.prod(shape))
        nbytes = n * np.dtype(dt).itemsize
        if not isinstance(off, int) or off < 0 or off + nbytes > len(data):
            raise _bad(f"{what}: reference out of bounds")
        a = np.frombuffer(data, dtype=np.dtype(dt), count=n, offset=off).reshape(shape)
        if a.dtype.kind == "f" and not np.all(np.isfinite(a)):
            raise _bad(f"{what}: non-finite values")
        if shape_tail is not None and tuple(shape[1:]) != tuple(shape_tail):
            raise _bad(f"{what}: expected shape [*, {', '.join(map(str, shape_tail))}]", shape=shape)
        return a.astype(np.float64) if a.dtype.kind == "f" else a.astype(np.int64)

    for i, e in enumerate(m.get("armatures") or []):
        what = f"armatures[{i}]"
        bones = e.get("bones")
        if not isinstance(bones, list) or not all(isinstance(b, str) for b in bones):
            raise _bad(f"{what}.bones must be a list of names")
        if len(set(bones)) != len(bones):
            raise _bad(f"{what}.bones has duplicates")
        frames = _frames(arr(e.get("frames"), what + ".frames"), what)
        nb, nf = len(bones), len(frames)
        rot = arr(e.get("rotation"), what + ".rotation", (nb, 4))
        loc = arr(e.get("location"), what + ".location", (nb, 3))
        if rot.shape[0] != nf or loc.shape[0] != nf:
            raise _bad(f"{what}: frame count mismatch")
        norms = np.linalg.norm(rot, axis=-1)
        if np.any(np.abs(norms - 1.0) > 1e-3):
            raise _bad(f"{what}.rotation: quaternions must be unit length (|q|-1 <= 1e-3)",
                       worst=float(np.max(np.abs(norms - 1.0))))
        rot = rot / norms[..., None]
        root = None
        if e.get("root") is not None:
            root = arr(e["root"], what + ".root", (4, 4))
            if root.shape[0] != nf:
                raise _bad(f"{what}.root: frame count mismatch")
            _check_rigid(root, what + ".root")
        if not isinstance(e.get("object"), str):
            raise _bad(f"{what}.object must be a string")
        pkg.armatures.append(ArmatureKeys(e["object"], str(e.get("take") or "take"), bones,
                                          frames, rot, loc, root, e.get("rest_fingerprint")))
    o = m.get("objects")
    if o is not None:
        names = o.get("names")
        if not isinstance(names, list) or not all(isinstance(n, str) for n in names) \
                or len(set(names)) != len(names):
            raise _bad("objects.names must be unique strings")
        frames = _frames(arr(o.get("frames"), "objects.frames"), "objects")
        mats = arr(o.get("matrices"), "objects.matrices", (len(names), 4, 4))
        if mats.shape[0] != len(frames):
            raise _bad("objects.matrices: frame count mismatch")
        _check_rigid(mats.reshape(-1, 4, 4), "objects.matrices")
        pkg.objects = ObjectTracks(names, frames, mats)
    for i, ev in enumerate(m.get("events") or []):
        if not isinstance(ev, dict) or not isinstance(ev.get("name"), str) \
                or not isinstance(ev.get("frame"), int) or isinstance(ev.get("frame"), bool):
            raise _bad(f"events[{i}] needs a string name and an integer frame")
        pkg.events.append({"name": ev["name"], "frame": ev["frame"],
                           "subject": ev.get("subject")})
    return pkg


def _num(v, what):
    if not isinstance(v, (int, float)) or isinstance(v, bool) or not np.isfinite(v) or v <= 0:
        raise _bad(f"{what} must be a positive number")
    return float(v)


def _frames(a, what):
    if a.ndim != 1 or len(a) == 0:
        raise _bad(f"{what}.frames must be a non-empty 1-D array")
    if np.any(np.diff(a) <= 0):
        raise _bad(f"{what}.frames must be strictly increasing")
    return [int(x) for x in a]


def _check_rigid(M, what):
    R = M[..., :3, :3]
    err = np.abs(np.swapaxes(R, -1, -2) @ R - np.eye(3)).max() if len(M) else 0.0
    bottom = np.abs(M[..., 3, :] - np.array([0, 0, 0, 1.0])).max() if len(M) else 0.0
    if err > 1e-5 or bottom > 1e-9 or (len(M) and np.min(np.linalg.det(R)) < 0):
        raise _bad(f"{what}: matrices must be rigid (orthonormal rotation + translation)",
                   max_orthonormal_error=float(err))
