"""Third referee for the T36 warehouse discrepancy (ours vs Cycles): direct sun light only.

Intersection and visibility come from Mitsuba 3 (`scalar_rgb`, pip `mitsuba`), an engine that
shares no code with forma-render or Cycles; the BSDF is forma-render's documented model
(`src/shading/bsdf.rs`, identical to the Cycles node tree of `tools/cycles_ref.py`),
re-implemented here from its formula. With a delta sun (angle 0), no world light and no
bounces, a pixel-centre sample is exactly L = f(wo, wi)·cos θi·E·V, so the referee needs no
Monte Carlo at all.

usage: referee_direct.py <export_dir> <out_prefix> [--step K] [--no-bolts]
  export_dir: a dense-bench export whose scene.json has the sun angle set to 0 and the world
              radiance set to 0 (see prepare step in VERIFY.md).
Writes <out_prefix>_ref.pfm (pixel-centre radiance, every K-th pixel in x and y, others NaN)
and <out_prefix>_cls.npy (mesh index hit per pixel, −1 = background, −2 = not evaluated).
Run from a scratch directory outside the repository.
"""
import json
import math
import os
import sys
import time

import numpy as np
import mitsuba as mi

mi.set_variant("scalar_rgb")


def arg(name, default=None, cast=str):
    if name in sys.argv:
        return cast(sys.argv[sys.argv.index(name) + 1])
    return default


def write_ply(path, v, f, n=None):
    nv, nf = len(v), len(f)
    with open(path, "wb") as fh:
        hdr = ["ply", "format binary_little_endian 1.0", f"element vertex {nv}",
               "property float x", "property float y", "property float z"]
        if n is not None:
            hdr += ["property float nx", "property float ny", "property float nz"]
        hdr += [f"element face {nf}", "property list uchar int vertex_indices", "end_header"]
        fh.write(("\n".join(hdr) + "\n").encode())
        vv = v.astype("<f4") if n is None else np.hstack([v, n]).astype("<f4")
        fh.write(vv.tobytes())
        ff = np.zeros(nf, dtype=[("n", "u1"), ("i", "<i4", 3)])
        ff["n"] = 3
        ff["i"] = f.astype("<i4")
        fh.write(ff.tobytes())


def fresnel(c, eta=1.5):
    c = abs(c)
    g = eta * eta - 1.0 + c * c
    if g <= 0:
        return 1.0
    g = math.sqrt(g)
    a = (g - c) / (g + c)
    b = (c * (g + c) - 1.0) / (c * (g - c) + 1.0)
    return 0.5 * a * a * (1.0 + b * b)


def f_cos(mat, n, wo, wi):
    """forma-render BSDF value times cos θi (src/shading/bsdf.rs `eval`), shading normal n."""
    co, ci = float(np.dot(n, wo)), float(np.dot(n, wi))
    if co <= 0 or ci <= 0:
        return np.zeros(3)
    base = np.array(mat["base"], dtype=np.float64)
    met = mat["metallic"]
    F = fresnel(co)
    kd = base * (1 - met) * (1 - F)
    ks = np.full(3, (1 - met) * F) + base * met
    alpha = max(mat["roughness"] ** 2, 1e-3)
    a2 = alpha * alpha
    h = wo + wi
    h /= np.linalg.norm(h)
    ch = float(np.dot(n, h))
    dd = ch * ch * (a2 - 1) + 1
    D = a2 / (math.pi * dd * dd)

    def lam(c):
        t2 = max((1 - c * c) / (c * c), 0.0)
        return 0.5 * (-1 + math.sqrt(1 + a2 * t2))

    spec = D / ((1 + lam(co) + lam(ci)) * 4 * co)
    return kd * ci / math.pi + ks * spec


def main():
    exp, out = sys.argv[1], sys.argv[2]
    step = arg("--step", 4, int)
    no_bolts = "--no-bolts" in sys.argv
    meta = json.load(open(os.path.join(exp, "scene.json")))
    raw = open(os.path.join(exp, "scene.bin"), "rb").read()
    tmp = os.path.join(os.getcwd(), "referee_ply")
    os.makedirs(tmp, exist_ok=True)
    mats = meta["materials"]
    tri_mat = []
    sd = {"type": "scene"}
    for k, mm in enumerate(meta["meshes"]):
        nv, nt = mm["nverts"], mm["ntris"]
        v = np.frombuffer(raw, "<f4", nv * 3, mm["pos_off"]).reshape(nv, 3)
        f = np.frombuffer(raw, "<u4", nt * 3, mm["tri_off"]).reshape(nt, 3)
        tm = np.frombuffer(raw, "<u4", nt, mm["mat_off"])
        n = None
        if mm["nrm_off"] is not None:
            n = np.frombuffer(raw, "<f4", nv * 3, mm["nrm_off"]).reshape(nv, 3)
        tri_mat.append(tm.copy())
        p = os.path.join(tmp, f"m{k}.ply")
        write_ply(p, v, f, n)
        sd[f"g{k}"] = {"type": "shapegroup",
                       f"mesh{k}": {"type": "ply", "filename": p, "face_normals": n is None}}
    ib = np.fromfile(os.path.join(exp, "instances.bin"), dtype="<u4").reshape(-1, 14)
    names = [m["name"] for m in meta["meshes"]]
    ninst = 0
    for i, row in enumerate(ib):
        k = int(row[0])
        if no_bolts and names[k].startswith("bolt"):
            continue
        m = row[2:14].view("<f4").reshape(3, 4).astype(np.float64)
        m4 = np.eye(4)
        m4[:3, :4] = m
        sd[f"i{i}"] = {"type": "instance", "shapegroup": {"type": "ref", "id": f"g{k}"},
                       "to_world": mi.ScalarTransform4f(m4.tolist())}
        ninst += 1
    t = time.time()
    scene = mi.load_dict(sd)
    print(f"mitsuba scene: {ninst} instances, built in {time.time() - t:.1f} s", flush=True)
    sky_n = arg("--sky", 0, int)  # > 0: constant-sky mode with this many samples per pixel
    sun = meta["lights"][0]
    if sky_n:
        Lenv = np.array(meta["world"], dtype=np.float64)
        rng = np.random.default_rng(7)
    else:
        assert sun["type"] == "sun" and sun["angle"] == 0.0, "set the sun angle to 0"
        assert max(meta["world"]) == 0.0, "set the world radiance to 0"
    wi = np.array(sun["direction"], dtype=np.float64)
    wi /= np.linalg.norm(wi)
    E = np.array(sun["irradiance"], dtype=np.float64)
    cam = meta["camera"]
    M = np.array(cam["matrix"], dtype=np.float64)
    W, H = cam["resolution"]
    assert cam["type"] == "persp" and cam["fit"] == "AUTO" and W >= H
    unit = (cam["sensor_w"] / cam["lens"]) / W
    o = M[:3, 3]
    img = np.full((H, W, 3), np.nan, dtype=np.float32)
    cls = np.full((H, W), -2, dtype=np.int32)
    cosv = np.full((H, W, 2), np.nan, dtype=np.float32)  # (cos θi on the viewer side, V)
    t = time.time()
    for py in range(0, H, step):
        for px in range(0, W, step):
            x = (px + 0.5 - 0.5 * W) * unit
            y = (0.5 * H - (py + 0.5)) * unit
            d = M[:3, :3] @ np.array([x, y, -1.0])
            d /= np.linalg.norm(d)
            ray = mi.Ray3f(mi.ScalarPoint3f(*o), mi.ScalarVector3f(*d))
            si = scene.ray_intersect(ray)
            if not si.is_valid():
                img[py, px] = 0.0
                cls[py, px] = -1
                continue
            k = int(si.shape.id()[4:])  # "meshK"
            cls[py, px] = k
            tm = tri_mat[k]
            mat = mats[int(tm[si.prim_index] if len(tm) > 1 else tm[0])]
            wo = -d
            ng = np.array([si.n[0], si.n[1], si.n[2]])
            if np.dot(ng, wo) < 0:
                ng = -ng
            ns = np.array([si.sh_frame.n[0], si.sh_frame.n[1], si.sh_frame.n[2]])
            # forma-render `normals`: shading normal on the geometric side, used only if it
            # faces the viewer; otherwise the geometric normal.
            if np.dot(ns, ng) < 0:
                ns = -ns
            if not (np.dot(ns, wo) > 0):
                ns = ng
            if sky_n:
                # cosine-weighted directions about ng; estimator f·cos/pdf = f·π
                t1 = np.cross(ng, [1.0, 0, 0] if abs(ng[0]) < 0.9 else [0, 1.0, 0])
                t1 /= np.linalg.norm(t1)
                t2 = np.cross(ng, t1)
                acc = np.zeros(3)
                for _ in range(sky_n):
                    u1, u2 = rng.random(), rng.random()
                    r, ph = math.sqrt(u1), 2 * math.pi * u2
                    w = t1 * r * math.cos(ph) + t2 * r * math.sin(ph) + ng * math.sqrt(max(1 - u1, 0))
                    c = float(np.dot(w, ng))
                    if c <= 1e-6:
                        continue
                    if scene.ray_test(si.spawn_ray(mi.ScalarVector3f(*w))):
                        continue
                    acc += f_cos(mat, ns, wo, w) * math.pi / c
                img[py, px] = (Lenv * acc / sky_n).astype(np.float32)
                continue
            cosv[py, px, 0] = max(float(np.dot(wi, ng)), 0.0)
            if np.dot(wi, ng) <= 0:
                img[py, px] = 0.0
                cosv[py, px, 1] = 0.0
                continue
            shadow = si.spawn_ray(mi.ScalarVector3f(*wi))
            if scene.ray_test(shadow):
                img[py, px] = 0.0
                cosv[py, px, 1] = 0.0
                continue
            cosv[py, px, 1] = 1.0
            img[py, px] = (f_cos(mat, ns, wo, wi) * E).astype(np.float32)
    print(f"referee: {np.count_nonzero(cls != -2)} pixel centres in {time.time() - t:.1f} s", flush=True)
    with open(out + "_ref.pfm", "wb") as fh:
        fh.write(f"PF\n{W} {H}\n-1.0\n".encode())
        fh.write(np.nan_to_num(img[::-1], nan=-1.0).astype("<f4").tobytes())
    np.save(out + "_cls.npy", cls)
    np.save(out + "_cosv.npy", cosv)


if __name__ == "__main__":
    main()
