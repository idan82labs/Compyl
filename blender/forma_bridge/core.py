# SPDX-License-Identifier: GPL-3.0-or-later
"""Shared worker plumbing: errors, the job-directory jail, per-request context, argument
checking and small helpers. Imports nothing from Blender so it can be unit-tested alone."""

import hashlib
import math
import os


class BridgeError(Exception):
    """A command failure with a stable machine code."""

    def __init__(self, code, message, retryable=False, **details):
        super().__init__(message)
        self.code = code
        self.message = message
        self.retryable = retryable
        self.details = details

    def to_json(self):
        out = {"code": self.code, "message": self.message, "retryable": self.retryable}
        if self.details:
            out["details"] = self.details
        return out


# --------------------------------------------------------------------------------------
# Path jail
# --------------------------------------------------------------------------------------

class Jail:
    """Every path a command touches must resolve (realpath) inside the job directory.

    ``read_roots`` are extra directories from which ``scene.open`` and imports may *read*.
    Writes are only ever allowed inside the job directory."""

    def __init__(self, job_dir, read_roots=()):
        if not job_dir:
            raise BridgeError("BAD_START", "--job-dir is required")
        os.makedirs(job_dir, exist_ok=True)
        self.root = os.path.realpath(job_dir)
        self.read_roots = [os.path.realpath(r) for r in read_roots if r]

    @staticmethod
    def _inside(path, root):
        try:
            return os.path.commonpath([path, root]) == root
        except ValueError:
            return False

    def _clean(self, path, what):
        if not isinstance(path, str) or not path:
            raise BridgeError("BAD_ARGS", f"{what} must be a non-empty string path")
        if "\x00" in path or len(path) > 4096:
            raise BridgeError("BAD_ARGS", f"{what} contains an invalid character or is too long")
        if path.startswith("//"):
            raise BridgeError("BAD_ARGS", f"{what}: Blender '//' relative paths are not accepted")
        if not os.path.isabs(path):
            path = os.path.join(self.root, path)
        return os.path.realpath(path)

    def write_path(self, path, what="path"):
        real = self._clean(path, what)
        if not self._inside(real, self.root):
            raise BridgeError("PATH_OUTSIDE_JOB", f"{what} resolves outside the job directory",
                              path=str(path))
        return real

    def read_path(self, path, what="path", must_exist=True):
        real = self._clean(path, what)
        roots = [self.root] + self.read_roots
        if not any(self._inside(real, r) for r in roots):
            raise BridgeError("PATH_OUTSIDE_JOB", f"{what} resolves outside the job directory",
                              path=str(path))
        if must_exist and not os.path.exists(real):
            raise BridgeError("NOT_FOUND", f"{what} does not exist", path=self.rel(real))
        return real

    def rel(self, real):
        """Path relative to the job directory when inside it (for replies)."""
        if self._inside(real, self.root):
            return os.path.relpath(real, self.root)
        return real


# --------------------------------------------------------------------------------------
# Per-request context
# --------------------------------------------------------------------------------------

class Context:
    def __init__(self):
        self.jail = None
        self.warnings = []
        self.artifacts = []
        self.blend_path = None  # realpath of the opened .blend, or None
        self.state = {}

    def begin_request(self):
        self.warnings = []
        self.artifacts = []

    def warn(self, code, message="", **fields):
        w = {"code": code}
        if message:
            w["message"] = message
        w.update(fields)
        if w not in self.warnings:
            self.warnings.append(w)

    def artifact(self, real_path, kind):
        entry = {"path": self.jail.rel(real_path), "kind": kind, "sha256": sha256_file(real_path)}
        self.artifacts.append(entry)
        return entry


CTX = Context()


# --------------------------------------------------------------------------------------
# Argument checking
# --------------------------------------------------------------------------------------

_TYPES = {
    "str": str,
    "bool": bool,
    "dict": dict,
    "list": list,
}


def check_args(args, required=None, optional=None):
    """Validate an argument dict: required/optional maps of key -> type name or tuple of
    allowed string values. Unknown keys are rejected so typos fail loudly."""
    required = required or {}
    optional = optional or {}
    if not isinstance(args, dict):
        raise BridgeError("BAD_ARGS", "args must be a JSON object")
    for k in args:
        if k not in required and k not in optional:
            allowed = sorted(list(required) + list(optional))
            raise BridgeError("BAD_ARGS", f"unknown argument '{k}'", allowed=allowed)
    for k, spec in list(required.items()) + list(optional.items()):
        if k not in args:
            if k in required:
                raise BridgeError("BAD_ARGS", f"missing argument '{k}'")
            continue
        _check_value(k, args[k], spec)
    return args


def _check_value(k, v, spec):
    if isinstance(spec, tuple):
        if v not in spec:
            raise BridgeError("BAD_ARGS", f"argument '{k}' must be one of {list(spec)}")
        return
    if spec == "int":
        if not isinstance(v, int) or isinstance(v, bool):
            raise BridgeError("BAD_ARGS", f"argument '{k}' must be an integer")
        return
    if spec == "num":
        if not isinstance(v, (int, float)) or isinstance(v, bool) or not math.isfinite(v):
            raise BridgeError("BAD_ARGS", f"argument '{k}' must be a finite number")
        return
    if spec == "strlist":
        if not isinstance(v, list) or not all(isinstance(x, str) for x in v):
            raise BridgeError("BAD_ARGS", f"argument '{k}' must be a list of strings")
        return
    if spec == "any":
        return
    t = _TYPES[spec]
    if not isinstance(v, t) or (t is not bool and isinstance(v, bool)):
        raise BridgeError("BAD_ARGS", f"argument '{k}' must be of type {spec}")


# --------------------------------------------------------------------------------------
# Helpers
# --------------------------------------------------------------------------------------

def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def sha256_bytes(b):
    return hashlib.sha256(b).hexdigest()


def json_safe(value, depth=0):
    """Reduce a custom-property value to JSON-safe data (no NaN/inf, bounded depth)."""
    if depth > 4:
        return None
    if isinstance(value, bool) or value is None or isinstance(value, str):
        return value
    if isinstance(value, int):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(k): json_safe(v, depth + 1) for k, v in value.items()}
    if hasattr(value, "bl_rna") and hasattr(value, "name"):
        # ID pointer property: reference by type and name (a repr carries a memory address).
        return {"id_type": type(value).__name__, "name": str(value.name)}
    if hasattr(value, "to_dict"):
        try:
            return json_safe(value.to_dict(), depth + 1)
        except Exception:
            return None
    if hasattr(value, "to_list"):
        try:
            return json_safe(value.to_list(), depth + 1)
        except Exception:
            return None
    if isinstance(value, (list, tuple)):
        return [json_safe(v, depth + 1) for v in value]
    try:
        return [json_safe(v, depth + 1) for v in value]
    except TypeError:
        return type(value).__name__


def custom_props(idblock):
    """JSON-safe user custom properties, excluding Blender/add-on internal ones."""
    out = {}
    try:
        keys = list(idblock.keys())
    except Exception:
        return out
    for k in sorted(keys):
        if k.startswith("_") or k in ("cycles", "rigify_parameters"):
            continue
        try:
            out[k] = json_safe(idblock[k])
        except Exception:
            continue
    return out
