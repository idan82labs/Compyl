# SPDX-License-Identifier: GPL-3.0-or-later
"""Run the know-how tests inside one bpy process (the bpy module holds one .blend and
cannot be reloaded, so pytest-style test functions are collected and run here).

    $VENV/bin/python -I blender/tests_knowhow/run_tests.py [module ...] [-k substring]

Test functions are plain ``test_*`` functions using ``assert`` (pytest-compatible style).
"""

import importlib
import json
import os
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))

MODULES = [
    "test_preflight",
    "test_devices",
    "test_presets",
    "test_shotcheck",
    "test_camera",
    "test_lighting",
    "test_render",
]


def main(argv):
    mods, sub = [], None
    i = 0
    while i < len(argv):
        if argv[i] == "-k":
            sub = argv[i + 1]
            i += 2
            continue
        mods.append(argv[i])
        i += 1
    mods = mods or MODULES
    results = []
    for m in mods:
        mod = importlib.import_module(m)
        for name in sorted(n for n in dir(mod) if n.startswith("test_")):
            if sub and sub not in name:
                continue
            fn = getattr(mod, name)
            t0 = time.perf_counter()
            try:
                fn()
                ok, err = True, None
            except Exception as e:  # noqa: BLE001 - report every failure
                ok, err = False, f"{type(e).__name__}: {e}\n{traceback.format_exc(limit=4)}"
            dt = time.perf_counter() - t0
            results.append({"test": f"{m}.{name}", "ok": ok, "s": round(dt, 2), "err": err})
            print(
                ("PASS " if ok else "FAIL ") + f"{m}.{name} ({dt:.2f}s)",
                file=sys.__stderr__,
                flush=True,
            )
            if err:
                print("     " + err.replace("\n", "\n     ")[:1500], file=sys.__stderr__)
    n_ok = sum(r["ok"] for r in results)
    print(f"\n{n_ok}/{len(results)} passed", file=sys.__stderr__)
    out = "/tmp/claude-0/s/929233847937/scratchpad/work/knowhow/test_results.json"
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as fh:
        json.dump(results, fh, indent=1)
    return 0 if n_ok == len(results) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
