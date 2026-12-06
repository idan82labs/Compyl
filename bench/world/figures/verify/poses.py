"""Pose definitions shared by the verifier's checks (engine skinning, Blender, own numpy skinning).

A pose maps bone name -> [ax, ay, az, angle_deg]: a rotation in armature space about the bone's
rest head, applied on top of the parent's motion (the track's `skin::Pose` convention, which is
also what Blender's pose bones compose to when the local rotation is rest⁻¹·R·rest).

Anatomical axes are derived here from the exported skeleton (verifier's own definitions):
figure faces −Y, Z up, left side +X.
"""
import json
import sys

import numpy as np


def _n(v):
    v = np.asarray(v, dtype=float)
    return v / np.linalg.norm(v)


def axes(doc):
    B = {b["name"]: b for b in doc["bones"]}
    H = lambda n: np.asarray(B[n]["head"], dtype=float)
    fwd = np.array([0.0, -1.0, 0.0])
    up_arm = _n(H("lowerarm01.L") - H("upperarm01.L"))
    fore = _n(H("wrist.L") - H("lowerarm01.L"))
    thigh = _n(H("lowerleg01.L") - H("upperleg01.L"))
    # Elbow flexion: the forearm swings toward the front (−Y); axis ⟂ upper arm and forward.
    elbow = _n(np.cross(up_arm, fwd))
    # Knee flexion: the shank swings backward (+Y).
    knee = _n(np.cross(thigh, -fwd))
    # Hip flexion: the thigh swings forward.
    hip = _n(np.cross(thigh, fwd))
    # Shoulder abduction (left arm up and out): about −Y.
    abd = np.array([0.0, -1.0, 0.0])
    return {"elbow": elbow, "knee": knee, "hip": hip, "abd": abd, "twist": fore,
            "spine_fwd": np.array([1.0, 0.0, 0.0]) * -1.0, "yaw": np.array([0.0, 0.0, 1.0])}


def check_direction(doc):
    """Sanity: elbow flexion by +90° moves the wrist forward (−Y); knee by +90° moves the ankle back."""
    a = axes(doc)
    B = {b["name"]: b for b in doc["bones"]}
    H = lambda n: np.asarray(B[n]["head"], dtype=float)

    def rot(axis, deg, v):
        axis = _n(axis)
        t = np.radians(deg)
        return v * np.cos(t) + np.cross(axis, v) * np.sin(t) + axis * (axis @ v) * (1 - np.cos(t))

    w = rot(a["elbow"], 90, H("wrist.L") - H("lowerarm01.L"))
    k = rot(a["knee"], 90, H("foot.L") - H("lowerleg01.L"))
    h = rot(a["hip"], 60, H("lowerleg01.L") - H("upperleg01.L"))
    return {"wrist_dy": float(w[1]), "ankle_dy": float(k[1]), "knee_dy": float(h[1])}


def standard(doc):
    a = axes(doc)
    P = lambda ax, d: [float(ax[0]), float(ax[1]), float(ax[2]), float(d)]
    poses = {}
    for d in (35, 70, 105, 140):
        poses[f"elbow_flex_{d}"] = {"lowerarm01.L": P(a["elbow"], d)}
        poses[f"knee_flex_{d}"] = {"lowerleg01.L": P(a["knee"], d)}
    for d in (50, 100):
        poses[f"shoulder_abd_{d}"] = {"upperarm01.L": P(a["abd"], d)}
    for d in (55, 110):
        poses[f"hip_flex_{d}"] = {"upperleg01.L": P(a["hip"], d)}
    for d in (-80, -40, 40, 80):
        poses[f"wrist_twist_{d}"] = {"wrist.L": P(a["twist"], d)}
    return poses


def roundtrip(doc):
    """Three poses for the engine-vs-Blender comparison, including a multi-bone chain."""
    a = axes(doc)
    P = lambda ax, d: [float(ax[0]), float(ax[1]), float(ax[2]), float(d)]
    return {
        "elbow_90": {"lowerarm01.L": P(a["elbow"], 90)},
        "knee_90_hip_45": {"upperleg01.L": P(a["hip"], 45), "lowerleg01.L": P(a["knee"], 90)},
        "chain": {"spine05": P(a["spine_fwd"], 15), "neck01": P(a["yaw"], 25),
                  "upperarm01.L": P(a["abd"], 60), "lowerarm01.L": P(a["elbow"], 70),
                  "wrist.L": P(a["twist"], 60), "upperleg01.R": P(a["hip"], 30),
                  "lowerleg01.R": P(a["knee"], 50)},
    }


if __name__ == "__main__":
    doc = json.load(open(sys.argv[1]))
    which = sys.argv[2]
    print(json.dumps(check_direction(doc)), file=sys.stderr)
    json.dump(standard(doc) if which == "standard" else roundtrip(doc), open(sys.argv[3], "w"))
