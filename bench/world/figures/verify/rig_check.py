"""Verifier's own rig checks on exported figures (no track code).

    python -I rig_check.py <out.csv> <fig_dir>...      (each dir holds fig.json, their.json)

Per figure:
  weights     vertices with no weight, max |Σw − 1|, max influences, negative/non-finite
  order       every parent listed before its child
  joints      every deforming bone head (bones with a vertex group) tested with the generalised
              winding number against the skin: count outside (w < 0.5); and depth (distance to
              the skin) of the shallowest major joint (spine, neck, clavicle, shoulder, arm,
              wrist, pelvis, leg, foot) and of the shallowest digit joint
  limits      the six major joints of each side carry a stated range (their.json)
  symmetry    max |len(L) − len(R)| / len(L) over mirrored bone pairs
  roll        max angle between a left bone's Z axis mirrored in x = 0 and its right partner's
              (sign-agnostic); and max change of the Z axis about the bone between consecutive
              bones of the arm and leg chains (a roll jump in a twist chain)
"""
import csv
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from deform_indep import Rig, point_tri_dist, winding  # noqa: E402

MAJOR = ("spine", "neck", "clavicle", "shoulder", "upperarm", "lowerarm", "wrist", "pelvis",
         "upperleg", "lowerleg", "foot")
CHAINS = [["upperarm01", "upperarm02", "lowerarm01", "lowerarm02", "wrist"],
          ["upperleg01", "upperleg02", "lowerleg01", "lowerleg02", "foot"]]


def check(d):
    doc = json.load(open(os.path.join(d, "fig.json")))
    their = json.load(open(os.path.join(d, "their.json")))
    rig = Rig(doc)
    V, T = rig.V, rig.T
    r = {"dir": d, "statement": their["statement"]}
    s = rig.bw.sum(1)
    r["unweighted"] = int((rig.count == 0).sum())
    r["max_sum_err"] = float(np.abs(s[rig.count > 0] - 1).max())
    r["max_influences"] = int(rig.count.max())
    r["bad_weights"] = int((~np.isfinite(rig.bw) | (rig.bw < 0)).sum())
    r["parent_order_bad"] = int(sum(1 for i, p in enumerate(rig.parent) if p >= i))
    roots = sum(1 for p in rig.parent if p < 0)
    r["roots"] = roots
    deform = [b["name"] for b in doc["bones"] if b["name"] in doc["weights"]]
    H = np.array([rig.head[rig.idx[n]] for n in deform])
    w = winding(H, V, T, chunk=32)
    out = [n for n, x in zip(deform, w) if x < 0.5]
    r["deform_bones"] = len(deform)
    r["joints_outside"] = len(out)
    r["joints_outside_names"] = " ".join(out[:12])
    A, B, C = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    shallow_major, shallow_digit = (np.inf, ""), (np.inf, "")
    for n, x, p in zip(deform, w, H):
        base = n.split(".")[0]
        if x < 0.5:
            continue
        if base.startswith(MAJOR):
            dist = point_tri_dist(p, A, B, C).min()
            if dist < shallow_major[0]:
                shallow_major = (dist, n)
        elif base.startswith(("finger", "toe", "metacarpal")):
            dist = point_tri_dist(p, A, B, C).min()
            if dist < shallow_digit[0]:
                shallow_digit = (dist, n)
    r["shallowest_major_mm"] = 1e3 * shallow_major[0]
    r["shallowest_major"] = shallow_major[1]
    r["shallowest_digit_mm"] = 1e3 * shallow_digit[0]
    r["shallowest_digit"] = shallow_digit[1]
    lim = " ".join(their["limits"])
    r["limits_missing"] = " ".join(f"{b}.{s}" for b in ("upperarm01", "lowerarm01", "wrist", "upperleg01", "lowerleg01", "foot")
                                   for s in "LR" if f'bone: "{b}.{s}"' not in lim)
    sym, roll = 0.0, 0.0
    by = {b["name"]: b for b in doc["bones"]}
    for n, b in by.items():
        if not n.endswith(".L"):
            continue
        m = by.get(n[:-2] + ".R")
        if m is None:
            continue
        lL = np.linalg.norm(np.subtract(b["tail"], b["head"]))
        lR = np.linalg.norm(np.subtract(m["tail"], m["head"]))
        if lL > 1e-4:
            sym = max(sym, abs(lL - lR) / lL)
        zl = np.array(b["z_axis"]) * np.array([-1, 1, 1])
        zr = np.array(m["z_axis"])
        roll = max(roll, np.degrees(np.arccos(min(1.0, abs(zl @ zr)))))
    r["lr_length_asym"] = sym
    r["lr_roll_mirror_deg"] = roll
    jump = 0.0
    for ch in CHAINS:
        for s in "LR":
            for a, b in zip(ch, ch[1:]):
                ba, bb = by[f"{a}.{s}"], by[f"{b}.{s}"]
                ya = np.subtract(ba["tail"], ba["head"]); ya = ya / np.linalg.norm(ya)
                za, zb = np.array(ba["z_axis"]), np.array(bb["z_axis"])
                # rotate za into bb's direction (minimal rotation) and compare with zb
                yb = np.subtract(bb["tail"], bb["head"]); yb = yb / np.linalg.norm(yb)
                v = np.cross(ya, yb); c = ya @ yb
                if np.linalg.norm(v) > 1e-9:
                    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
                    Rm = np.eye(3) + K + K @ K * (1 / (1 + c))
                    za = Rm @ za
                jump = max(jump, np.degrees(np.arccos(np.clip(za @ zb, -1, 1))))
    r["chain_roll_jump_deg"] = jump
    r["their_defects"] = len(their["defects"])
    return r


def main():
    rows = [check(d) for d in sys.argv[2:]]
    with open(sys.argv[1], "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    num = lambda k: np.array([r[k] for r in rows], float)
    print(f"figures {len(rows)}")
    for k in ("unweighted", "max_sum_err", "max_influences", "bad_weights", "parent_order_bad", "roots",
              "joints_outside", "shallowest_major_mm", "shallowest_digit_mm", "lr_length_asym",
              "lr_roll_mirror_deg", "chain_roll_jump_deg", "their_defects"):
        v = num(k)
        print(f"{k:24s} min {v.min():.4g} median {np.median(v):.4g} max {v.max():.4g}")
    print("limits missing in", sum(1 for r in rows if r["limits_missing"]), "figures")
    names = {}
    for r in rows:
        for n in r["joints_outside_names"].split():
            names[n] = names.get(n, 0) + 1
    print("joints outside (bone: figures):", dict(sorted(names.items(), key=lambda x: -x[1])[:20]))
    sm = {}
    for r in rows:
        sm[r["shallowest_major"]] = sm.get(r["shallowest_major"], 0) + 1
    print("shallowest major joint:", sm)


if __name__ == "__main__":
    main()
