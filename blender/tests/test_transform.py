# SPDX-License-Identifier: GPL-3.0-or-later
"""transform.set / transform.snapshot / scene.frame_range tests. Run with a Python that has
``bpy`` (or set FORMA_BLENDER to run the worker in a Blender binary):

    python blender/tests/test_transform.py

The fixture is built by this file itself (``--build OUT``), in centimetre units with Euler
and quaternion objects, a parent with children, an animated object and an armature."""

import hashlib
import json
import math
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

ROOT = os.environ.get("FORMA_TEST_DIR") or tempfile.mkdtemp(prefix="forma_transform_")
FIX = os.path.join(ROOT, "tf_fixture")


def build(out):
    import bpy
    from mathutils import Euler

    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.unit_settings.system = "METRIC"
    sc.unit_settings.scale_length = 0.01  # 1 BU = 1 cm
    sc.frame_start, sc.frame_end = 1, 48

    def cube(name, loc, size=20.0):
        bpy.ops.mesh.primitive_cube_add(size=size, location=loc)
        ob = bpy.context.active_object
        ob.name = name
        return ob

    crate = cube("crate", (150.0, 20.0, 10.0))
    crate.rotation_euler = (0.2, 0.1, 0.5)
    crate.scale = (1.0, 2.0, 0.5)
    q = cube("quat_box", (-80.0, 30.0, 15.0))
    q.rotation_mode = "QUATERNION"
    q.rotation_quaternion = Euler((0.1, -0.3, 1.2)).to_quaternion()
    parent = cube("table", (0.0, -100.0, 40.0), size=60.0)
    parent.rotation_euler = (0.0, 0.0, 0.3)
    for i, x in enumerate((-15.0, 15.0)):
        c = cube(f"plate_{i}", (x, -100.0, 75.0), size=8.0)
        c.parent = parent
        c.matrix_parent_inverse = parent.matrix_world.inverted()
    anim = cube("ball", (0.0, 200.0, 10.0), size=10.0)
    for f, z in [(1, 10.0), (24, 60.0), (48, 10.0)]:
        anim.location = (0.0, 200.0, z)
        anim.keyframe_insert("location", frame=f)
    bpy.ops.object.armature_add(location=(0.0, 0.0, 0.0))
    arm = bpy.context.active_object
    arm.name = "Armature"
    sc.frame_set(1)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out, "tf.blend"), compress=False)


if __name__ == "__main__" and "--build" in sys.argv:
    build(sys.argv[sys.argv.index("--build") + 1])
    sys.exit(0)

from client import Worker, run_script  # noqa: E402


def sha_file(p):
    with open(p, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def setUpModule():
    if not os.path.exists(os.path.join(FIX, "tf.blend")):
        os.makedirs(FIX, exist_ok=True)
        run_script(os.path.abspath(__file__), ["--build", FIX])


def job(name):
    d = os.path.join(ROOT, "jobs", name)
    if os.path.exists(d):
        shutil.rmtree(d)
    os.makedirs(d)
    shutil.copy(os.path.join(FIX, "tf.blend"), os.path.join(d, "tf.blend"))
    return d


def pull(w, d, out):
    w.call("scene.pull", {"out": out, "detail": "physics"})
    with open(os.path.join(d, out, "scene.json")) as f:
        return json.load(f)


def obj_matrix(m, name):
    o = next(o for o in m["objects"] if o["name"] == name)
    return np.array(o["matrix_world"], dtype=np.float64).reshape(4, 4)


def load_samples(w, d, out):
    """Sampled world positions [F,3] of the ball over frames 1-48."""
    w.call("scene.pull", {"out": out, "detail": "physics",
                          "samples": {"frames": [1, 48], "objects": ["ball"]}})
    with open(os.path.join(d, out, "scene.json")) as f:
        m = json.load(f)
    s = next(x for x in m["samples"] if x["kind"] == "object_matrix_world")
    ref = s["data"]
    raw = open(os.path.join(d, out, "buffers", ref["buf"]), "rb").read()
    a = np.frombuffer(raw, dtype=ref["dtype"], offset=ref["offset"],
                      count=int(np.prod(ref["shape"]))).reshape(ref["shape"])
    return a[:, 0, :3, 3].copy()


def comparable(m):
    """Manifest without the provenance block (file hash, dirty flag, pull id)."""
    m = dict(m)
    m.pop("source", None)
    return json.dumps(m, sort_keys=True)


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rigid(R, t):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = t
    return M


def unit_rot(M):
    A = M[:3, :3]
    return A / np.linalg.norm(A, axis=0, keepdims=True)


class TransformTests(unittest.TestCase):
    def test_set_repull_revert_identical(self):
        d = job("set_revert")
        orig = sha_file(os.path.join(d, "tf.blend"))
        with Worker(d) as w:
            w.call("scene.open", {"blend": "tf.blend"})
            p0 = pull(w, d, "p0")
            for name, R, t in [("crate", rot_z(0.7), [0.3, -0.4, 0.25]),
                               ("quat_box", rot_z(-2.0) @ unit_rot(obj_matrix(p0, "quat_box")),
                                [-1.0, 0.5, 0.4])]:
                W = rigid(R, t)
                r = w.call("transform.set", {"object": name,
                                             "matrix": [float(x) for x in W.flatten()]})
                self.assertTrue(r["data"]["changed"])
                self.assertLess(r["data"]["error"]["pos_mm"], 1e-3)
                p1 = pull(w, d, "p1_" + name)
                got = obj_matrix(p1, name)
                self.assertLess(float(np.abs(got[:3, 3] - W[:3, 3]).max()), 1e-6, name)
                self.assertLess(float(np.abs(unit_rot(got) - R).max()), 1e-6, name)
                # The object's scale is kept.
                s0 = np.linalg.norm(obj_matrix(p0, name)[:3, :3], axis=0)
                s1 = np.linalg.norm(got[:3, :3], axis=0)
                self.assertLess(float(np.abs(s0 - s1).max()), 1e-6)
            pushes = [p["push_id"] for p in w.call("undo.list")["data"]["pushes"]]
            self.assertEqual(len(pushes), 2)
            for pid in reversed(pushes):
                w.call("undo.revert", {"push_id": pid})
            p2 = pull(w, d, "p2")
            self.assertEqual(comparable(p0), comparable(p2))
        self.assertEqual(sha_file(os.path.join(d, "tf.blend")), orig)

    def test_keep_children_and_default(self):
        d = job("children")
        with Worker(d) as w:
            w.call("scene.open", {"blend": "tf.blend"})
            p0 = pull(w, d, "p0")
            W = rigid(rot_z(1.0), [0.5, -0.5, 0.4])
            m = [float(x) for x in W.flatten()]
            r = w.call("transform.set", {"object": "table", "matrix": m, "keep_children": True})
            self.assertEqual(r["data"]["children_moved"], [])
            self.assertLess(r["data"]["children_max_pos_mm"], 1e-3)
            p1 = pull(w, d, "p1")
            for c in ("plate_0", "plate_1"):
                self.assertLess(float(np.abs(obj_matrix(p1, c) - obj_matrix(p0, c)).max()), 1e-6)
            w.call("undo.revert", {"push_id": r["data"]["push_id"]})
            self.assertEqual(comparable(pull(w, d, "p2")), comparable(p0))
            r = w.call("transform.set", {"object": "table", "matrix": m})
            self.assertEqual(r["data"]["children_moved"], ["plate_0", "plate_1"])
            p3 = pull(w, d, "p3")
            moved = obj_matrix(p3, "plate_0")[:3, 3] - obj_matrix(p0, "plate_0")[:3, 3]
            self.assertGreater(float(np.linalg.norm(moved)), 0.1)

    def test_animated_policies(self):
        d = job("animated")
        with Worker(d) as w:
            w.call("scene.open", {"blend": "tf.blend"})
            p0 = pull(w, d, "p0")
            W0 = obj_matrix(p0, "ball")
            W = rigid(unit_rot(W0), W0[:3, 3] + [0.5, 0.0, 0.0])
            m = [float(x) for x in W.flatten()]
            r = w.call("transform.set", {"object": "ball", "matrix": m}, check=False)
            self.assertFalse(r["ok"])
            self.assertEqual(r["error"]["code"], "ANIMATED_TRANSFORM")
            self.assertEqual(w.call("undo.list")["data"]["pushes"], [])
            # offset: the whole animation shifts by +0.5 m in x.
            r = w.call("transform.set", {"object": "ball", "matrix": m, "policy": "offset"})
            self.assertLess(r["data"]["error"]["pos_mm"], 1e-3)
            pa = load_samples(w, d, "pa")
            w.call("undo.revert", {"push_id": r["data"]["push_id"]})
            pb = load_samples(w, d, "pb")
            self.assertLess(float(np.abs(pa - pb - [0.5, 0.0, 0.0]).max()), 1e-6)
            self.assertGreater(float(pb[:, 2].max() - pb[:, 2].min()), 0.4)
            # override: held at the new pose over the whole range.
            r = w.call("transform.set", {"object": "ball", "matrix": m, "policy": "override"})
            self.assertLess(r["data"]["error"]["pos_mm"], 1e-3)
            po = load_samples(w, d, "po")
            self.assertLess(float(np.abs(po - W[:3, 3]).max()), 1e-6)
            w.call("undo.revert", {"push_id": r["data"]["push_id"]})
            self.assertEqual(comparable(pull(w, d, "p2")), comparable(p0))
            # rotation with offset is refused and changes nothing.
            W2 = rigid(rot_z(0.4), W0[:3, 3])
            r = w.call("transform.set", {"object": "ball", "policy": "offset",
                                         "matrix": [float(x) for x in W2.flatten()]},
                       check=False)
            self.assertEqual(r["error"]["code"], "UNSUPPORTED")
            self.assertEqual(comparable(pull(w, d, "p3")), comparable(p0))

    def test_snapshot_and_frame_range(self):
        d = job("snapshot")
        with Worker(d) as w:
            w.call("scene.open", {"blend": "tf.blend"})
            p0 = pull(w, d, "p0")
            s = w.call("transform.snapshot", {"objects": ["ball"], "armatures": ["Armature"]})
            fr = w.call("scene.frame_range", {"start": 1, "end": 100})
            self.assertTrue(fr["data"]["changed"])
            # Evaluate another frame: the animated ball's channels now hold other values.
            w.call("scene.pull", {"out": "pm", "detail": "physics",
                                  "samples": {"frames": [20, 24], "objects": ["ball"]}})
            self.assertNotEqual(comparable(pull(w, d, "px")), comparable(p0))
            for pid in (fr["data"]["push_id"], s["data"]["push_id"]):
                w.call("undo.revert", {"push_id": pid})
            self.assertEqual(comparable(pull(w, d, "p1")), comparable(p0))

    def test_bad_args_rejected(self):
        d = job("bad")
        with Worker(d) as w:
            w.call("scene.open", {"blend": "tf.blend"})
            sheared = np.eye(4)
            sheared[0, 1] = 0.3
            for args, code in [({"object": "nope", "matrix": [0.0] * 16}, "NOT_FOUND"),
                               ({"object": "crate", "matrix": [1.0] * 3}, "BAD_ARGS"),
                               ({"object": "crate",
                                 "matrix": [float(x) for x in sheared.flatten()]}, "BAD_ARGS"),
                               ({"object": "crate", "matrix": [0.0] * 16, "exec": "x"},
                                "BAD_ARGS")]:
                r = w.call("transform.set", args, check=False)
                self.assertFalse(r["ok"])
                self.assertEqual(r["error"]["code"], code, args)


if __name__ == "__main__":
    unittest.main(verbosity=2)
