"""Blender camera projection done by hand (numpy only), used for framing and evidence overlays.

Blender cameras look down their local -Z axis with +Y up. With sensor_fit AUTO the sensor width maps to
the larger image dimension. Image coordinates: origin top-left, v down. Shift is assumed zero.
"""
import numpy as np


def camera_params(cam_obj, scene):
    cd = cam_obj.data
    return {
        "matrix_world": np.array(cam_obj.matrix_world, dtype=float),
        "type": cd.type, "lens": cd.lens, "sensor_width": cd.sensor_width, "sensor_height": cd.sensor_height,
        "sensor_fit": cd.sensor_fit, "ortho_scale": cd.ortho_scale,
        "res_x": scene.render.resolution_x * scene.render.resolution_percentage // 100,
        "res_y": scene.render.resolution_y * scene.render.resolution_percentage // 100,
    }


def project(points, cp):
    """points (N,3) world -> (N,2) pixel coords and (N,) depth (positive in front of the camera)."""
    P = np.asarray(points, dtype=float).reshape(-1, 3)
    M = np.linalg.inv(cp["matrix_world"])
    pc = P @ M[:3, :3].T + M[:3, 3]
    depth = -pc[:, 2]
    W, H = cp["res_x"], cp["res_y"]
    fit = cp["sensor_fit"]
    horiz = (fit == "HORIZONTAL") or (fit == "AUTO" and W >= H)
    if cp["type"] == "ORTHO":
        s = (W if horiz else H) / cp["ortho_scale"]
        x, y = pc[:, 0] * s, pc[:, 1] * s
    else:
        sensor = cp["sensor_width"] if (fit != "VERTICAL") else cp["sensor_height"]
        f = cp["lens"] / sensor * (W if horiz else H)
        d = np.where(np.abs(depth) < 1e-9, 1e-9, depth)
        x, y = f * pc[:, 0] / d, f * pc[:, 1] / d
    uv = np.stack([W / 2 + x, H / 2 - y], axis=1)
    return uv, depth
