# SPDX-License-Identifier: GPL-3.0-or-later
"""Minimal Python client for the bridge worker, used by the Python tests.

The worker runs either with this Python's ``bpy`` module or, if ``FORMA_BLENDER`` is set,
inside that Blender binary. Helper scripts (fixtures, inspection) run the same way."""

import json
import os
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
WORKER = os.path.join(REPO, "blender", "forma_bridge", "worker.py")


def blender_bin():
    return os.environ.get("FORMA_BLENDER") or None


def script_cmd(script, args):
    b = blender_bin()
    if b:
        return [b, "-b", "--factory-startup", "-Y", "-q", "--python-exit-code", "1",
                "--python", script, "--"] + list(args)
    py = os.environ.get("FORMA_BLENDER_PY") or sys.executable
    return [py, "-I", script] + list(args)


def run_script(script, args, timeout=600):
    p = subprocess.run(script_cmd(script, args), stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                       timeout=timeout, text=True)
    if p.returncode != 0:
        raise RuntimeError(f"{os.path.basename(script)} failed rc={p.returncode}\n"
                           f"{p.stderr[-4000:]}")
    return p


class Worker:
    def __init__(self, job_dir, read_roots=()):
        args = ["--job-dir", job_dir]
        for r in read_roots:
            args += ["--read-root", r]
        self.t0 = time.perf_counter()
        self.proc = subprocess.Popen(script_cmd(WORKER, args), stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                                     bufsize=1)
        self.stderr = []
        self._t = threading.Thread(target=self._drain, daemon=True)
        self._t.start()
        self.noise = []
        self.ready = self._read_ready()
        self.cold_start_s = time.perf_counter() - self.t0
        self.n = 0

    def _drain(self):
        for line in self.proc.stderr:
            self.stderr.append(line)

    def _read_ready(self):
        while True:
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError("worker exited before ready:\n" + "".join(self.stderr[-50:]))
            try:
                msg = json.loads(line)
            except ValueError:
                self.noise.append(line)  # banner printed by a Blender binary before our script
                continue
            if msg.get("id") == "__ready__":
                return msg

    def raw(self, line):
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()
        out = self.proc.stdout.readline()
        if not out:
            raise RuntimeError("worker died:\n" + "".join(self.stderr[-50:]))
        return json.loads(out)

    def call(self, cmd, args=None, check=True):
        self.n += 1
        rid = f"r{self.n}"
        rep = self.raw(json.dumps({"id": rid, "cmd": cmd, "args": args or {}}))
        assert rep["id"] == rid, rep
        if check and not rep["ok"]:
            raise RuntimeError(f"{cmd} failed: {rep['error']}")
        return rep

    def close(self):
        try:
            if self.proc.poll() is None:
                self.call("shutdown")
                self.proc.wait(timeout=30)
        except Exception:
            self.proc.kill()
        finally:
            for s in (self.proc.stdin, self.proc.stdout):
                try:
                    s.close()
                except Exception:
                    pass

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()
