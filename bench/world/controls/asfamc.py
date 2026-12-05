"""Acclaim ASF/AMC reader and forward kinematics (pure numpy; no bpy).

Downloaded files are untrusted data: they are parsed as text tokens only (floats and names), never
evaluated. Run scripts that call this with `python -I`.

Conventions of the CMU Graphics Lab files (mocap.cs.cmu.edu, VICON BodyBuilder export):
  * `:units length 0.45` -> file length unit = (1/0.45) inch, i.e. 0.0254/0.45 m. [CMU FAQ convention]
  * Y up. We convert to the bench frame (Z up, metres) with p_bench = (x, -z, y).
  * Bone `axis a b c XYZ`: C = Rz(c) Ry(b) Rx(a) (fixed-axis X then Y then Z).
  * AMC per bone rotation in its `dof` order (rx, ry, rz subset): M = Rz Ry Rx (missing dofs = 0).
  * Root: `order TX TY TZ RX RY RZ`, `axis XYZ`.
  * World rotation L_b = L_parent C_b M_b C_b^-1;  end_b = end_parent + length_b L_b dir_b.
"""
import numpy as np

LENGTH_TO_M = 0.0254 / 0.45
Y_UP_TO_Z_UP = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])


def _rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def euler_xyz(ax, ay, az):
    """Fixed-axis X, then Y, then Z (degrees) -> Rz Ry Rx."""
    return _rz(np.radians(az)) @ _ry(np.radians(ay)) @ _rx(np.radians(ax))


def euler_xyz_batch(A):
    """A: (T, 3) degrees -> (T, 3, 3) Rz Ry Rx."""
    a = np.radians(A)
    cx, sx = np.cos(a[:, 0]), np.sin(a[:, 0])
    cy, sy = np.cos(a[:, 1]), np.sin(a[:, 1])
    cz, sz = np.cos(a[:, 2]), np.sin(a[:, 2])
    T = len(A)
    Rx = np.zeros((T, 3, 3)); Rx[:, 0, 0] = 1; Rx[:, 1, 1] = cx; Rx[:, 1, 2] = -sx; Rx[:, 2, 1] = sx; Rx[:, 2, 2] = cx
    Ry = np.zeros((T, 3, 3)); Ry[:, 1, 1] = 1; Ry[:, 0, 0] = cy; Ry[:, 0, 2] = sy; Ry[:, 2, 0] = -sy; Ry[:, 2, 2] = cy
    Rz = np.zeros((T, 3, 3)); Rz[:, 2, 2] = 1; Rz[:, 0, 0] = cz; Rz[:, 0, 1] = -sz; Rz[:, 1, 0] = sz; Rz[:, 1, 1] = cz
    return Rz @ Ry @ Rx


def parse_asf(path):
    lines = [ln.split("#")[0].strip() for ln in open(path, encoding="ascii", errors="replace").read().splitlines()]
    bones = {}
    order = []
    hierarchy = {}
    units_len = 0.45
    root_order = ["TX", "TY", "TZ", "RX", "RY", "RZ"]
    root_axis = (0.0, 0.0, 0.0)
    sec = None
    cur = None
    i = 0
    while i < len(lines):
        ln = lines[i]
        i += 1
        if not ln:
            continue
        if ln.startswith(":"):
            sec = ln.split()[0][1:]
            continue
        tok = ln.split()
        if sec == "units" and tok[0] == "length":
            units_len = float(tok[1])
        elif sec == "root":
            if tok[0] == "order":
                root_order = [t.upper() for t in tok[1:]]
            elif tok[0] == "orientation":
                root_axis = tuple(float(x) for x in tok[1:4])
        elif sec == "bonedata":
            if tok[0] == "begin":
                cur = {"dof": []}
            elif tok[0] == "end":
                bones[cur["name"]] = cur
                order.append(cur["name"])
                cur = None
            elif cur is not None:
                if tok[0] == "name":
                    cur["name"] = tok[1]
                elif tok[0] == "direction":
                    cur["direction"] = np.array([float(x) for x in tok[1:4]])
                elif tok[0] == "length":
                    cur["length"] = float(tok[1])
                elif tok[0] == "axis":
                    if tok[4].upper() != "XYZ":
                        raise ValueError(f"unsupported axis order {tok[4]}")
                    cur["axis"] = tuple(float(x) for x in tok[1:4])
                elif tok[0] == "dof":
                    cur["dof"] = [t.lower() for t in tok[1:]]
        elif sec == "hierarchy":
            if tok[0] in ("begin", "end"):
                continue
            hierarchy[tok[0]] = tok[1:]
    parent = {}
    for p, cs in hierarchy.items():
        for c in cs:
            parent[c] = p
    scale = 0.0254 / units_len
    for b in bones.values():
        b["parent"] = parent.get(b["name"], "root")
        b["C"] = euler_xyz(*b["axis"])
    # parents-first order
    topo, seen = [], {"root"}
    while len(topo) < len(bones):
        for n in order:
            if n not in seen and bones[n]["parent"] in seen:
                topo.append(n)
                seen.add(n)
    return {"bones": bones, "order": topo, "root_order": root_order, "root_axis": root_axis, "scale": scale}


def parse_amc(path, asf):
    frames = []
    cur = None
    for raw in open(path, encoding="ascii", errors="replace"):
        ln = raw.strip()
        if not ln or ln.startswith("#") or ln.startswith(":"):
            continue
        tok = ln.split()
        if len(tok) == 1 and tok[0].isdigit():
            cur = {}
            frames.append(cur)
            continue
        if cur is None:
            continue
        cur[tok[0]] = np.array([float(x) for x in tok[1:]])
    T = len(frames)
    root = np.array([f["root"] for f in frames])
    dofs = {}
    for n in asf["order"]:
        b = asf["bones"][n]
        A = np.zeros((T, 3))
        if b["dof"]:
            vals = np.array([f.get(n, np.zeros(len(b["dof"]))) for f in frames])
            for k, d in enumerate(b["dof"]):
                A[:, "xyz".index(d[1])] = vals[:, k]
        dofs[n] = A
    return root, dofs


def fk(asf, root, dofs):
    """World joint positions and rotations in the bench frame (Z up, metres).

    Returns dict: names (['root'] + bones), parent index, rest head/tail (T-pose, root at origin),
    pos_head (T,n,3), pos_tail (T,n,3), rot (T,n,3,3) = world rotation of each segment relative to rest."""
    T = len(root)
    s = asf["scale"]
    ro = asf["root_order"]
    tr = np.stack([root[:, ro.index(k)] for k in ("TX", "TY", "TZ")], axis=1) * s
    ang = np.stack([root[:, ro.index(k)] for k in ("RX", "RY", "RZ")], axis=1)
    Croot = euler_xyz(*asf["root_axis"])
    Lroot = Croot @ euler_xyz_batch(ang) @ Croot.T
    names = ["root"] + asf["order"]
    idx = {n: i for i, n in enumerate(names)}
    n = len(names)
    L = np.zeros((T, n, 3, 3))
    head = np.zeros((T, n, 3))
    tail = np.zeros((T, n, 3))
    rest_head = np.zeros((n, 3))
    rest_tail = np.zeros((n, 3))
    L[:, 0] = Lroot
    head[:, 0] = tr
    tail[:, 0] = tr
    parent = [-1]
    for nm in asf["order"]:
        b = asf["bones"][nm]
        i = idx[nm]
        p = idx[b["parent"]]
        parent.append(p)
        C = b["C"]
        M = euler_xyz_batch(dofs[nm])
        L[:, i] = L[:, p] @ C @ M @ C.T
        head[:, i] = tail[:, p]
        tail[:, i] = head[:, i] + b["length"] * s * np.einsum("tij,j->ti", L[:, i], b["direction"])
        rest_head[i] = rest_tail[p]
        rest_tail[i] = rest_head[i] + b["length"] * s * b["direction"]
    R = Y_UP_TO_Z_UP
    conv = lambda X: X @ R.T  # noqa: E731
    return {
        "names": names, "parent": np.array(parent),
        "rest_head": conv(rest_head), "rest_tail": conv(rest_tail),
        "head": conv(head), "tail": conv(tail),
        "rot": np.einsum("ij,tnjk,lk->tnil", R, L, R),
        "rest_dir": {nm: R @ asf["bones"][nm]["direction"] for nm in asf["order"]},
    }
