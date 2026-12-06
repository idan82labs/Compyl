# SPDX-License-Identifier: GPL-3.0-or-later
"""Shared helpers for the independent asset checks: load a pinned model from the cache
with trimesh (not the engine's reader), put it in the engine's documented asset frame
(Z up, base centred, lowest point z = 0) with our own code, and measure it."""
import json, os
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))


def lock():
    return {e["id"]: e for e in json.load(open(os.path.join(HERE, "..", "assets.lock.json")))["entries"]}


def load_source(cache, e):
    """Concatenated world-space triangles of the source file in Z-up metres."""
    path = os.path.join(cache, "models", e["id"], e["main"])
    sc = trimesh.load(path, force="scene", process=False)
    m = sc.dump(concatenate=True) if hasattr(sc, "dump") else sc
    if isinstance(m, list):
        m = trimesh.util.concatenate(m)
    v = np.asarray(m.vertices, dtype=float)
    if path.endswith((".gltf", ".glb")):
        v = np.stack([v[:, 0], -v[:, 2], v[:, 1]], 1)  # glTF Y-up -> Z-up, front -Y
    return trimesh.Trimesh(v, np.asarray(m.faces), process=False)


def normalise(m):
    lo, hi = m.bounds
    off = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]])
    return trimesh.Trimesh(m.vertices - off, m.faces, process=False), off


def com_and_volume(m, n=96):
    """Our own centre of mass: exact for watertight meshes, else a filled voxel solid."""
    mm = m.copy()
    mm.merge_vertices()
    if mm.is_watertight and mm.volume > 0:
        return np.asarray(mm.center_mass), float(mm.volume), "exact"
    pitch = float(max(m.extents)) / n
    vg = m.voxelized(pitch).fill()
    pts = vg.points
    if len(pts) == 0:
        return np.asarray(m.centroid), 0.0, "none"
    return pts.mean(0), float(len(pts) * pitch ** 3), "voxel"
