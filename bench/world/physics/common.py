"""Shared helpers for the physics referee: scene JSON, MuJoCo builder, outcome classes, drawing.

Scene JSON is written by `crates/forma-world/examples/bench_physics.rs`. Every function here
reads only that JSON; nothing regenerates a scene.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results"
EVIDENCE = HERE / "evidence"


def load_jsonl(path):
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


def write_json(path, obj):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w") as f:
        json.dump(obj, f, indent=1, sort_keys=False, default=float)
        f.write("\n")


# ---------------------------------------------------------------- rotations (q = w, x, y, z)

def quat_to_mat(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ]
    )


def quat_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def quat_angle(q):
    v = math.sqrt(q[1] ** 2 + q[2] ** 2 + q[3] ** 2)
    return 2.0 * math.atan2(v, abs(q[0]))


def angle_between(a, b):
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    return math.atan2(np.linalg.norm(np.cross(a, b)), float(np.dot(a, b)))


# ---------------------------------------------------------------- shapes

def shape_points(shape, p, q, n_sphere=0):
    """World points that bound a primitive at pose (p, q): box corners; sphere/capsule
    centres are handled by `lowest_point`."""
    R = quat_to_mat(q)
    c = np.asarray(shape.get("center", [0, 0, 0]), float)
    if shape["type"] == "box":
        h = np.asarray(shape["half"], float)
        corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * h
        return (R @ (corners + c).T).T + np.asarray(p, float)
    raise ValueError(shape["type"])


def lowest_point(shape, p, q):
    R = quat_to_mat(q)
    p = np.asarray(p, float)
    c = R @ np.asarray(shape.get("center", [0, 0, 0]), float) + p
    t = shape["type"]
    if t == "box":
        return float(shape_points(shape, p, q)[:, 2].min())
    if t == "sphere":
        return float(c[2] - shape["r"])
    if t == "capsule":
        a = R @ np.asarray(shape["axis"], float)
        e1 = c + a * shape["half_height"]
        e2 = c - a * shape["half_height"]
        return float(min(e1[2], e2[2]) - shape["r"])
    raise ValueError(t)


def shape_extent(shape):
    t = shape["type"]
    if t == "box":
        return 2.0 * float(np.linalg.norm(shape["half"]))
    if t == "sphere":
        return 2.0 * shape["r"]
    return 2.0 * (shape["half_height"] + shape["r"])


# ---------------------------------------------------------------- MuJoCo

def pair_mu(a, b):
    return math.sqrt(max(a["friction"], 0.0) * max(b["friction"], 0.0))


def _fmt(v):
    return " ".join(f"{float(x):.17g}" for x in v)


def _geom_xml(name, shape, extra=""):
    t = shape["type"]
    c = shape.get("center", [0, 0, 0])
    if t == "box":
        size = _fmt(shape["half"])
        return f'<geom name="{name}" type="box" size="{size}" pos="{_fmt(c)}" {extra}/>'
    if t == "sphere":
        return f'<geom name="{name}" type="sphere" size="{shape["r"]:.17g}" pos="{_fmt(c)}" {extra}/>'
    if t == "capsule":
        ax = np.asarray(shape["axis"], float)
        # MuJoCo capsules lie along local z; rotate z onto the axis.
        z = np.array([0.0, 0.0, 1.0])
        v = np.cross(z, ax)
        s = np.linalg.norm(v)
        if s < 1e-12:
            quat = [1.0, 0, 0, 0] if ax[2] > 0 else [0.0, 1.0, 0, 0]
        else:
            ang = math.atan2(s, float(np.dot(z, ax)))
            v = v / s
            quat = [math.cos(ang / 2), *(v * math.sin(ang / 2))]
        return (
            f'<geom name="{name}" type="capsule" size="{shape["r"]:.17g} {shape["half_height"]:.17g}" '
            f'pos="{_fmt(c)}" quat="{_fmt(quat)}" {extra}/>'
        )
    raise ValueError(t)


def mjcf(doc, timestep=None):
    """MJCF for a scene document. Every geom has contype = conaffinity = 0; collisions come
    only from explicit pairs carrying the engine's pair friction (geometric mean)."""
    g = doc["gravity"]
    h = timestep if timestep is not None else doc["profile"]["h"]
    lines = [
        "<mujoco>",
        f'<option timestep="{h:.17g}" gravity="{_fmt(g)}" integrator="implicitfast" '
        'cone="elliptic" impratio="10"/>',
        "<worldbody>",
    ]
    bodies = doc["bodies"]
    geoms = []
    for i, b in enumerate(bodies):
        gname = f"g{i}"
        geoms.append((gname, b))
        extra = 'contype="0" conaffinity="0" condim="3"'
        if b["kind"] == "static":
            p = b["pose"]["p"]
            q = b["pose"]["q"]
            lines.append(f'<body name="b{i}" pos="{_fmt(p)}" quat="{_fmt(q)}">')
            lines.append(_geom_xml(gname, b["shape"], extra))
            lines.append("</body>")
        elif b["kind"] == "dynamic":
            p = b["pose"]["p"]
            q = b["pose"]["q"]
            I = np.asarray(b["inertia_local"], float)
            fi = [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]
            lines.append(f'<body name="b{i}" pos="{_fmt(p)}" quat="{_fmt(q)}">')
            lines.append("<freejoint/>")
            lines.append(
                f'<inertial pos="{_fmt(b["com_local"])}" mass="{b["mass"]:.17g}" fullinertia="{_fmt(fi)}"/>'
            )
            lines.append(_geom_xml(gname, b["shape"], extra + ' density="0"'))
            lines.append("</body>")
        else:
            raise ValueError("kinematic bodies are not supported in the MuJoCo builder")
    lines.append("</worldbody>")
    lines.append("<contact>")
    for a in range(len(geoms)):
        for bidx in range(a + 1, len(geoms)):
            ba, bb = geoms[a][1], geoms[bidx][1]
            if ba["kind"] == "static" and bb["kind"] == "static":
                continue
            mu = pair_mu(ba, bb)
            lines.append(
                f'<pair geom1="{geoms[a][0]}" geom2="{geoms[bidx][0]}" condim="3" '
                f'friction="{mu:.17g} {mu:.17g} 0.005 0.0001 0.0001"/>'
            )
    lines.append("</contact>")
    lines.append("</mujoco>")
    return "\n".join(lines)


def run_mujoco(doc, duration=None, sample_fps=10.0, timestep=None):
    """Roll the scene out in MuJoCo. Returns {name: {"p": [...], "q": [...]}} trajectories of
    the dynamic bodies sampled at `sample_fps` (frame 0 = t 0) and the final poses."""
    import mujoco

    model = mujoco.MjModel.from_xml_string(mjcf(doc, timestep))
    data = mujoco.MjData(model)
    for iv in doc.get("initial", []):
        names = [b["name"] for b in doc["bodies"]]
        i = names.index(iv["body"])
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"b{i}")
        adr = model.jnt_dofadr[model.body_jntadr[bid]]
        q = doc["bodies"][i]["pose"]["q"]
        R = quat_to_mat(q)
        data.qvel[adr : adr + 3] = iv["linvel"]
        data.qvel[adr + 3 : adr + 6] = R.T @ np.asarray(iv["angvel"], float)
    mujoco.mj_forward(model, data)
    dur = duration if duration is not None else doc["duration"]
    h = model.opt.timestep
    n_total = int(round(dur / h))
    per = int(round(1.0 / (sample_fps * h)))
    dyn = [(i, b["name"]) for i, b in enumerate(doc["bodies"]) if b["kind"] == "dynamic"]
    bids = {name: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"b{i}") for i, name in dyn}
    traj = {name: {"p": [], "q": []} for _, name in dyn}

    def sample():
        for name, bid in bids.items():
            traj[name]["p"].append(data.xpos[bid].copy().tolist())
            traj[name]["q"].append(data.xquat[bid].copy().tolist())

    sample()
    done = 0
    while done < n_total:
        k = min(per, n_total - done)
        mujoco.mj_step(model, data, nstep=k)
        done += k
        if done % per == 0 or done == n_total:
            sample()
    final = {name: {"p": t["p"][-1], "q": t["q"][-1]} for name, t in traj.items()}
    unstable = bool(np.any(~np.isfinite(data.qpos)))
    return {"traj": traj, "final": final, "nan": unstable, "fps": sample_fps}


def engine_final(doc):
    return {f["name"]: {"p": f["pose"]["p"], "q": f["pose"]["q"]} for f in doc["engine"]["final"]}


# ---------------------------------------------------------------- outcome classes (T2)

FLOOR_Z = 0.0
FELL_START = 0.05
FELL_END = 0.02
TOPPLE_DEG = 45.0
SLID_M = 0.10
CLASSES = ["rests", "slid", "toppled", "fell"]


def up_axis_index(q):
    R = quat_to_mat(q)
    return int(np.argmax(np.abs(R[2, :])))


def classify_body(b, final, meta=None, family=None):
    """Outcome class of one dynamic body from its initial pose (JSON) and a final pose."""
    shape = b["shape"]
    p0 = np.asarray(b["pose"]["p"], float)
    q0 = np.asarray(b["pose"]["q"], float)
    p1 = np.asarray(final["p"], float)
    q1 = np.asarray(final["q"], float)
    low0 = lowest_point(shape, p0, q0)
    low1 = lowest_point(shape, p1, q1)
    R0 = quat_to_mat(q0)
    R1 = quat_to_mat(q1)
    c0 = R0 @ np.asarray(shape.get("center", [0, 0, 0]), float) + p0
    c1 = R1 @ np.asarray(shape.get("center", [0, 0, 0]), float) + p1
    if low0 > FLOOR_Z + FELL_START and low1 < FLOOR_Z + FELL_END:
        return "fell"
    if family == "tray":
        ti = meta["tray_inner"]
        inside = (
            ti["x"][0] <= c1[0] <= ti["x"][1]
            and ti["y"][0] <= c1[1] <= ti["y"][1]
            and c1[2] <= ti["z_rim"] + 0.25
        )
        return "rests" if inside else "slid"
    if shape["type"] == "capsule":
        ax = np.asarray(shape["axis"], float)
        e0 = math.degrees(math.asin(min(1.0, abs((R0 @ ax)[2]))))
        e1 = math.degrees(math.asin(min(1.0, abs((R1 @ ax)[2]))))
        toppled = abs(e1 - e0) > TOPPLE_DEG
    elif shape["type"] == "sphere":
        toppled = False
    else:
        k = up_axis_index(q0)
        u0 = R0[:, k] * np.sign(R0[2, k])
        u1 = R1 @ (R0.T @ u0)
        toppled = math.degrees(angle_between(u1, [0, 0, 1])) > TOPPLE_DEG
    if toppled:
        return "toppled"
    if math.hypot(c1[0] - c0[0], c1[1] - c0[1]) > SLID_M:
        return "slid"
    return "rests"


def classify_scene(doc, finals):
    out = {}
    for b in doc["bodies"]:
        if b["kind"] != "dynamic":
            continue
        out[b["name"]] = classify_body(b, finals[b["name"]], doc.get("meta"), doc["family"])
    return out


# ---------------------------------------------------------------- stability ground truth (T3b)

GT_DISP = 0.01
GT_ROT = 0.1


def moved(doc, finals):
    """Per dynamic body: (COM displacement, rotation angle) between start and final."""
    res = {}
    for b in doc["bodies"]:
        if b["kind"] != "dynamic":
            continue
        f = finals[b["name"]]
        q0 = np.asarray(b["pose"]["q"], float)
        q1 = np.asarray(f["q"], float)
        R0, R1 = quat_to_mat(q0), quat_to_mat(q1)
        com = np.asarray(b["com_local"], float)
        c0 = R0 @ com + np.asarray(b["pose"]["p"], float)
        c1 = R1 @ com + np.asarray(f["p"], float)
        res[b["name"]] = (float(np.linalg.norm(c1 - c0)), quat_angle(quat_mul(quat_conj(q0), q1)))
    return res


def unstable(doc, finals):
    m = moved(doc, finals)
    return any(d > GT_DISP or r > GT_ROT for d, r in m.values()), m


# ---------------------------------------------------------------- drawing

def prim_mesh(shape, p, q, n=14):
    """Triangles (k, 3, 3) of a primitive at pose (p, q), for drawing."""
    R = quat_to_mat(q)
    p = np.asarray(p, float)
    c = np.asarray(shape.get("center", [0, 0, 0]), float)
    t = shape["type"]
    if t == "box":
        h = np.asarray(shape["half"], float)
        v = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * h + c
        faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        tris = []
        for f in faces:
            tris.append([v[f[0]], v[f[1]], v[f[2]]])
            tris.append([v[f[0]], v[f[2]], v[f[3]]])
        tris = np.array(tris)
    else:
        r = shape["r"]
        hh = shape.get("half_height", 0.0)
        u = np.linspace(0, 2 * np.pi, n + 1)
        th = np.linspace(0, np.pi, n // 2 + 1)
        pts = []
        for j, a in enumerate(th):
            row = []
            zoff = hh if a <= np.pi / 2 else -hh
            for b_ in u:
                row.append([r * math.sin(a) * math.cos(b_), r * math.sin(a) * math.sin(b_), r * math.cos(a) + zoff])
            pts.append(row)
        if hh > 0:
            mid = len(pts) // 2
            ring_top = [[x, y, hh] for x, y, _ in pts[mid]]
            ring_bot = [[x, y, -hh] for x, y, _ in pts[mid]]
            pts = pts[:mid] + [ring_top, ring_bot] + pts[mid + 1 :]
        pts = np.array(pts)
        if t == "capsule":
            ax = np.asarray(shape["axis"], float)
            z = np.array([0.0, 0.0, 1.0])
            v = np.cross(z, ax)
            s = np.linalg.norm(v)
            if s > 1e-12:
                ang = math.atan2(s, float(np.dot(z, ax)))
                k = v / s
                K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
                Ra = np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K
                pts = pts @ Ra.T
        pts = pts + c
        tris = []
        for i in range(pts.shape[0] - 1):
            for j in range(pts.shape[1] - 1):
                a, b_, cc, d = pts[i, j], pts[i + 1, j], pts[i + 1, j + 1], pts[i, j + 1]
                tris.append([a, b_, cc])
                tris.append([a, cc, d])
        tris = np.array(tris)
    return tris @ R.T + p


def scene_bounds(doc, finals_list=()):
    """View box shared by all panels of one scene: non-floor statics, initial poses, and final
    poses that stay within 1.5 m of that box (anything further is reported as off-frame)."""
    pts = []
    for b in doc["bodies"]:
        if b["name"] == "floor":
            continue
        pts.append(prim_mesh(b["shape"], b["pose"]["p"], b["pose"]["q"]).reshape(-1, 3))
    pts = np.concatenate(pts)
    lo, hi = pts.min(0), pts.max(0)
    for finals in finals_list:
        for b in doc["bodies"]:
            f = finals.get(b["name"]) if finals and b["kind"] != "static" else None
            if f is None:
                continue
            p = np.asarray(f["p"], float)
            if np.all(p > lo - 1.5) and np.all(p < hi + 1.5):
                q = prim_mesh(b["shape"], f["p"], f["q"]).reshape(-1, 3)
                lo, hi = np.minimum(lo, q.min(0)), np.maximum(hi, q.max(0))
    lo[2] = min(lo[2], 0.0)
    return lo, hi


def draw_scene(ax, doc, finals=None, title=None, highlight=None, elev=22, azim=-60, statics_alpha=0.18, bounds=None):
    """Draw statics (grey) and dynamic bodies at `finals` (or initial poses). Bodies outside
    `bounds` are listed in the title as off-frame."""
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    import matplotlib.colors as mc

    palette = ["#2a6fdb", "#e07b39", "#3aa76d", "#8e44ad", "#d4ac0d", "#16a085", "#e84393", "#7f8c8d", "#5d4037"]
    lo, hi = bounds if bounds is not None else scene_bounds(doc, [finals] if finals else [])
    ctr = (lo + hi) / 2
    span = max((hi - lo).max(), 0.3) / 2 * 1.08
    zlo = max(ctr[2] - span, -0.02)
    light = np.array([0.3, -0.4, 0.86])
    light /= np.linalg.norm(light)
    off = []
    k = 0
    for b in doc["bodies"]:
        if b["kind"] == "static":
            if b["name"] == "floor":
                continue
            tris = prim_mesh(b["shape"], b["pose"]["p"], b["pose"]["q"])
            col = np.array([0.6, 0.6, 0.62])
            alpha = statics_alpha
        else:
            pose = (finals or {}).get(b["name"]) or {"p": b["pose"]["p"], "q": b["pose"]["q"]}
            col = np.array(mc.to_rgb(palette[k % len(palette)]))
            if highlight is not None and b["name"] in highlight:
                col = np.array(mc.to_rgb("#d01010"))
            k += 1
            p = np.asarray(pose["p"], float)
            if np.any(np.abs(p[:2] - ctr[:2]) > span) or p[2] > zlo + 2 * span or p[2] < -0.5:
                off.append(b["name"])
                continue
            tris = prim_mesh(b["shape"], pose["p"], pose["q"])
            alpha = 0.95
        nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        nl = np.linalg.norm(nrm, axis=1, keepdims=True)
        nl[nl == 0] = 1
        shade = 0.45 + 0.55 * np.clip((nrm / nl) @ light, 0, 1)
        fc = np.clip(col[None, :] * shade[:, None], 0, 1)
        pc = Poly3DCollection(tris, facecolors=np.c_[fc, np.full(len(fc), alpha)], edgecolors="none")
        ax.add_collection3d(pc)
    ax.set_xlim(ctr[0] - span, ctr[0] + span)
    ax.set_ylim(ctr[1] - span, ctr[1] + span)
    ax.set_zlim(zlo, zlo + 2 * span)
    gx = np.linspace(ctr[0] - span, ctr[0] + span, 5)
    gy = np.linspace(ctr[1] - span, ctr[1] + span, 5)
    for x in gx:
        ax.plot([x, x], [gy[0], gy[-1]], [0, 0], color="#bbbbbb", lw=0.5)
    for y in gy:
        ax.plot([gx[0], gx[-1]], [y, y], [0, 0], color="#bbbbbb", lw=0.5)
    ax.view_init(elev=elev, azim=azim)
    ax.set_box_aspect((1, 1, 1))
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_zticks([])
    if title or off:
        t = title or ""
        if off:
            t += "\noff-frame: " + ", ".join(off[:3]) + (" …" if len(off) > 3 else "")
        ax.set_title(t, fontsize=7)


def pool_map(fn, items, procs=None):
    import multiprocessing as mp

    procs = procs or max(1, (os.cpu_count() or 2))
    with mp.get_context("fork").Pool(procs) as pool:
        return pool.map(fn, items, chunksize=1)
