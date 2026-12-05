# SPDX-License-Identifier: GPL-3.0-or-later
"""Matrix/quaternion helpers on numpy float64 arrays (row-major 4x4, column vectors).

Quaternions are (w, x, y, z), Blender order."""

import math

import numpy as np


def m16(m):
    """mathutils.Matrix (4x4) -> row-major flat list of Python floats."""
    return [float(m[i][j]) for i in range(4) for j in range(4)]


def np44(m):
    return np.array([[float(m[i][j]) for j in range(4)] for i in range(4)], dtype=np.float64)


def scale_translation(M, k):
    out = np.array(M, dtype=np.float64, copy=True)
    out[..., :3, 3] *= k
    return out


def quat_to_mat3(q):
    """q[..., 4] (w,x,y,z) -> [..., 3, 3]. Normalises."""
    q = np.asarray(q, dtype=np.float64)
    n = np.linalg.norm(q, axis=-1, keepdims=True)
    q = q / np.where(n == 0, 1.0, n)
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    out = np.empty(q.shape[:-1] + (3, 3))
    out[..., 0, 0] = 1 - 2 * (y * y + z * z)
    out[..., 0, 1] = 2 * (x * y - z * w)
    out[..., 0, 2] = 2 * (x * z + y * w)
    out[..., 1, 0] = 2 * (x * y + z * w)
    out[..., 1, 1] = 1 - 2 * (x * x + z * z)
    out[..., 1, 2] = 2 * (y * z - x * w)
    out[..., 2, 0] = 2 * (x * z - y * w)
    out[..., 2, 1] = 2 * (y * z + x * w)
    out[..., 2, 2] = 1 - 2 * (x * x + y * y)
    return out


def mat3_to_quat(R):
    """Rotation matrix [3,3] -> (w,x,y,z) with w >= 0 (Shepperd)."""
    R = np.asarray(R, dtype=np.float64)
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
    q /= np.linalg.norm(q)
    if q[0] < 0:
        q = -q
    return q


def trs(loc, q):
    """loc[...,3], q[...,4] -> [...,4,4] = T(loc) @ R(q)."""
    loc = np.asarray(loc, dtype=np.float64)
    R = quat_to_mat3(q)
    out = np.zeros(R.shape[:-2] + (4, 4))
    out[..., :3, :3] = R
    out[..., :3, 3] = loc
    out[..., 3, 3] = 1.0
    return out


def orthonormal(M3):
    """Closest rotation (polar decomposition via SVD) of a 3x3, and the scale/det info."""
    U, S, Vt = np.linalg.svd(M3)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    return R, S


def decompose(M):
    """4x4 -> (translation[3], rotation 3x3 (orthonormal), scale[3]) like Blender's
    Matrix.decompose (column norms; sign folded into the first axis on negative det)."""
    M = np.asarray(M, dtype=np.float64)
    A = M[:3, :3]
    s = np.linalg.norm(A, axis=0)
    if np.linalg.det(A) < 0:
        s[0] = -s[0]
    with np.errstate(divide="ignore", invalid="ignore"):
        R = A / np.where(s == 0, 1.0, s)
    R, _ = orthonormal(R)
    return M[:3, 3].copy(), R, s


def rot_angle_deg(Ra, Rb):
    """Angle (deg) of Ra^T Rb for [...,3,3] arrays of (near-)rotations."""
    Ra = np.asarray(Ra)
    Rb = np.asarray(Rb)
    rel = np.swapaxes(Ra, -1, -2) @ Rb
    tr = np.clip((np.trace(rel, axis1=-2, axis2=-1) - 1.0) / 2.0, -1.0, 1.0)
    # acos is ill-conditioned near 0: use the antisymmetric part for small angles.
    ax = np.stack([rel[..., 2, 1] - rel[..., 1, 2], rel[..., 0, 2] - rel[..., 2, 0],
                   rel[..., 1, 0] - rel[..., 0, 1]], axis=-1)
    s = np.linalg.norm(ax, axis=-1) / 2.0
    return np.degrees(np.arctan2(s, tr))


def normalize_rot(M):
    """Rotation part of [...,4,4] with each column normalised (removes uniform scale)."""
    A = np.asarray(M)[..., :3, :3]
    n = np.linalg.norm(A, axis=-2, keepdims=True)
    return A / np.where(n == 0, 1.0, n)


def quat_continuity(q):
    """q[F, ..., 4]: flip signs so consecutive frames have non-negative dot products."""
    q = np.array(q, dtype=np.float64, copy=True)
    for f in range(1, q.shape[0]):
        d = np.sum(q[f] * q[f - 1], axis=-1)
        q[f][d < 0] *= -1.0
    return q
