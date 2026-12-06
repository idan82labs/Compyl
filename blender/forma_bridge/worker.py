# SPDX-License-Identifier: GPL-3.0-or-later
"""Forma bridge worker: a long-lived JSON-lines command loop inside Blender.

Run either way:

    blender -b --factory-startup -Y --python-exit-code 1 --python worker.py -- --job-dir DIR
    python worker.py --job-dir DIR          # with the ``bpy`` module installed

Protocol (one JSON object per line, UTF-8):

    request : {"id": str|int, "cmd": str, "args": {...}}
    reply   : {"id", "ok", "data", "warnings": [{code,...}], "artifacts": [{path,kind,sha256}],
               "error"?: {"code", "message", "retryable"}}

Before the first request the worker writes one ready line with id ``"__ready__"``. Nothing
else is written to stdout: the process' file descriptor 1 is redirected to stderr, so
Blender's own prints never corrupt the stream.

Security: there is no exec/eval command. Every path is confined to the job directory
(realpath prefix check); ``.blend`` files are opened with scripts disabled. Commands come
from a fixed registry: each module listed in ``MODULES`` exposes
``COMMANDS = {"name": callable(args: dict) -> dict}``; absent modules are skipped.
"""

import json
import os
import sys
import time
import traceback


def _take_stdout():
    """Keep the real stdout for the protocol and send fd 1 (C and Python prints) to stderr."""
    try:
        sys.stdout.flush()
    except Exception:
        pass
    proto_fd = os.dup(1)
    os.dup2(2, 1)
    sys.stdout = sys.stderr
    return os.fdopen(proto_fd, "w", encoding="utf-8", buffering=1)


_PROTO = _take_stdout()

_PKG_PARENT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PKG_PARENT not in sys.path:
    sys.path.insert(0, _PKG_PARENT)

import importlib  # noqa: E402

from forma_bridge import PROTOCOL, WORKER_NAME, __version__  # noqa: E402
from forma_bridge.core import CTX, BridgeError, Jail, check_args  # noqa: E402

# Order matters only for duplicate detection. Modules owned by other tracks are optional.
MODULES = [
    "pull", "push_anim", "push_physics", "parts", "save", "ids", "revert",
    "preflight", "fixes", "presets", "devices", "render", "camera", "lighting", "shotcheck",
    "transform", "studio", "model", "assembly", "materials",
]
MAX_LINE = 64 * 1024 * 1024
REGISTRY = {}
LOADED = []
MISSING = []
_SHUTDOWN = [False]


def _parse_argv(argv):
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    else:
        argv = argv[1:]
    opts = {"job_dir": None, "read_roots": []}
    i = 0
    while i < len(argv):
        a = argv[i]
        if a == "--job-dir" and i + 1 < len(argv):
            opts["job_dir"] = argv[i + 1]
            i += 2
        elif a == "--read-root" and i + 1 < len(argv):
            opts["read_roots"].append(argv[i + 1])
            i += 2
        else:
            raise SystemExit(f"forma worker: unknown argument {a!r}")
    return opts


# --------------------------------------------------------------------------------------
# Built-in commands
# --------------------------------------------------------------------------------------

def cmd_ping(args):
    check_args(args, optional={"sleep_s": "num"})
    s = float(args.get("sleep_s", 0.0))
    if s > 0:
        time.sleep(min(s, 60.0))
    return {"pong": True}


def cmd_shutdown(args):
    check_args(args)
    _SHUTDOWN[0] = True
    return {"bye": True}


def cmd_hello(args):
    check_args(args, optional={"devices": "bool"})
    import platform

    import bpy

    from forma_bridge import compat
    data = {
        "worker": WORKER_NAME,
        "protocol": PROTOCOL,
        "blender_version": list(bpy.app.version),
        "blender_version_string": bpy.app.version_string,
        "build_hash": (bpy.app.build_hash.decode() if isinstance(bpy.app.build_hash, bytes)
                       else str(bpy.app.build_hash)),
        "python": platform.python_version(),
        "os": {"system": platform.system(), "release": platform.release(),
               "machine": platform.machine()},
        "mode": "blender" if bpy.app.binary_path else "bpy_module",
        "background": bool(bpy.app.background),
        "capabilities": compat.capabilities(),
        "commands": sorted(REGISTRY),
        "modules": {"loaded": LOADED, "absent": MISSING},
        "job_dir": CTX.jail.root,
    }
    if args.get("devices", True):
        data["render_devices"] = compat.cycles_devices()
        if not data["render_devices"].get("gpu_found"):
            CTX.warn("NO_GPU_FOUND", "no GPU render device found; Cycles would render on CPU")
    return data


BUILTINS = {"ping": cmd_ping, "shutdown": cmd_shutdown, "bridge.hello": cmd_hello}


def _load_registry():
    REGISTRY.update(BUILTINS)
    for name in MODULES:
        full = "forma_bridge." + name
        try:
            mod = importlib.import_module(full)
        except ModuleNotFoundError as e:
            if e.name == full:
                MISSING.append(name)
                continue
            raise
        cmds = getattr(mod, "COMMANDS", {})
        for cname, fn in cmds.items():
            if cname in REGISTRY:
                raise RuntimeError(f"duplicate command {cname!r} in module {name}")
            if not callable(fn):
                raise RuntimeError(f"command {cname!r} in module {name} is not callable")
            REGISTRY[cname] = fn
        LOADED.append(name)


# --------------------------------------------------------------------------------------
# Request handling
# --------------------------------------------------------------------------------------

def _reply(rid, ok, data=None, error=None):
    out = {"id": rid, "ok": ok, "data": data if data is not None else {},
           "warnings": list(CTX.warnings), "artifacts": list(CTX.artifacts)}
    if error is not None:
        out["error"] = error
    return out


def handle_line(line):
    CTX.begin_request()
    rid = None
    try:
        if len(line) > MAX_LINE:
            raise BridgeError("BAD_REQUEST", "request line too long")
        try:
            req = json.loads(line)
        except ValueError as e:
            raise BridgeError("BAD_REQUEST", f"request is not valid JSON: {e}")
        if not isinstance(req, dict):
            raise BridgeError("BAD_REQUEST", "request must be a JSON object")
        rid = req.get("id")
        if not isinstance(rid, (str, int)) or isinstance(rid, bool):
            rid = None
            raise BridgeError("BAD_REQUEST", "request 'id' must be a string or integer")
        extra = set(req) - {"id", "cmd", "args"}
        if extra:
            raise BridgeError("BAD_REQUEST", f"unknown request fields {sorted(extra)}")
        cmd = req.get("cmd")
        if not isinstance(cmd, str):
            raise BridgeError("BAD_REQUEST", "request 'cmd' must be a string")
        args = req.get("args", {})
        if args is None:
            args = {}
        if not isinstance(args, dict):
            raise BridgeError("BAD_ARGS", "request 'args' must be a JSON object")
        fn = REGISTRY.get(cmd)
        if fn is None:
            raise BridgeError("UNKNOWN_COMMAND", f"unknown command {cmd!r}",
                              known=sorted(REGISTRY))
        data = fn(args)
        return _reply(rid, True, data)
    except BridgeError as e:
        return _reply(rid, False, error=e.to_json())
    except Exception as e:  # a bug or a Blender error: report, keep serving
        traceback.print_exc(file=sys.stderr)
        return _reply(rid, False, error={"code": "INTERNAL",
                                          "message": f"{type(e).__name__}: {e}"[:500],
                                          "retryable": False})


def _emit(obj):
    try:
        text = json.dumps(obj, separators=(",", ":"), allow_nan=False)
    except (ValueError, TypeError) as e:
        text = json.dumps({"id": obj.get("id"), "ok": False, "data": {}, "warnings": [],
                           "artifacts": [], "error": {"code": "INTERNAL",
                                                      "message": f"unserialisable reply: {e}",
                                                      "retryable": False}})
    _PROTO.write(text + "\n")
    _PROTO.flush()


def main(argv=None):
    opts = _parse_argv(list(sys.argv if argv is None else argv))
    CTX.jail = Jail(opts["job_dir"], opts["read_roots"])
    t0 = time.perf_counter()
    import bpy  # noqa: F401  (module mode: the import itself starts Blender)
    _load_registry()
    _emit({"id": "__ready__", "ok": True,
           "data": {"worker": WORKER_NAME, "protocol": PROTOCOL, "version": __version__,
                    "pid": os.getpid(), "startup_s": round(time.perf_counter() - t0, 4),
                    "commands": sorted(REGISTRY)},
           "warnings": [], "artifacts": []})
    stdin = sys.stdin
    while not _SHUTDOWN[0]:
        line = stdin.readline()
        if not line:
            break
        line = line.strip()
        if not line:
            continue
        _emit(handle_line(line))
    _PROTO.flush()


if __name__ == "__main__":
    main()
