"""Build the evidence images in docs/world/evidence/render/.

For each scene: ours vs Cycles at equal samples (top row) and at equal render time (bottom
row), each with a difference image and the metrics printed on the image; plus one CPU-vs-GPU
difference image. Needs numpy + Pillow here, a built `forma-render` binary (with `gpu` for the
CPU/GPU image) and a Python with `bpy` for Cycles.

usage: evidence.py --bin target/release/forma-render --py /path/to/bpy/python
                   --out docs/world/evidence/render --work /scratch/dir [--only cornell,...]
"""
import argparse
import json
import os
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))

# name, width, height, bounces, equal-quality spp, equal-time seconds
SCENES = [
    ("cornell", 480, 270, 16, 1024, 8.0),
    ("character", 480, 270, 16, 1024, 8.0),
    ("sun", 480, 270, 8, 1024, 4.0),
    ("point", 480, 270, 8, 1024, 4.0),
    ("spot", 480, 270, 8, 1024, 4.0),
    ("area", 480, 270, 8, 1024, 4.0),
    ("ellipse", 480, 270, 8, 1024, 4.0),
]


def loadavg():
    return open("/proc/loadavg").read().split()[0]


def last_json(text):
    for line in reversed(text.splitlines()):
        if line.startswith("{"):
            return json.loads(line)
    raise RuntimeError("no JSON in output:\n" + text)


def run(cmd, env=None):
    p = subprocess.run(cmd, capture_output=True, text=True, env=env)
    if p.returncode != 0:
        raise RuntimeError(f"{cmd[0]} failed:\n{p.stderr}")
    return last_json(p.stdout)


def read_pfm(path):
    with open(path, "rb") as f:
        assert f.readline().strip() == b"PF"
        w, h = map(int, f.readline().split())
        scale = float(f.readline())
        a = np.frombuffer(f.read(), dtype="<f4" if scale < 0 else ">f4").reshape(h, w, 3)
    return a[::-1].astype(np.float64)


def srgb(x):
    x = np.clip(x, 0.0, 1.0)
    return np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.power(x, 1 / 2.4) - 0.055)


def to_img(lin):
    return Image.fromarray((srgb(lin) * 255 + 0.5).astype(np.uint8))


def diff_img(a, b, gain):
    """|display(a) - display(b)| luminance × gain, as a black→orange→white ramp."""
    d = np.abs(srgb(a) - srgb(b)) @ np.array([0.2126, 0.7152, 0.0722]) * gain
    d = np.clip(d, 0.0, 1.0)
    rgb = np.stack([np.clip(2 * d, 0, 1), np.clip(2 * d - 0.5, 0, 1), np.clip(2 * d - 1, 0, 1)], -1)
    return Image.fromarray((rgb * 255 + 0.5).astype(np.uint8))


def labelled(panels, lines, w, h):
    """Row of panels with a caption above each and a text strip below."""
    cap = 16
    strip = 16 * len(lines) + 6
    img = Image.new("RGB", (w * len(panels), cap + h + strip), (16, 16, 16))
    d = ImageDraw.Draw(img)
    for i, (title, p) in enumerate(panels):
        img.paste(p, (i * w, cap))
        d.text((i * w + 4, 2), title, fill=(235, 235, 235))
    for k, line in enumerate(lines):
        d.text((4, cap + h + 3 + 16 * k), line, fill=(235, 235, 235))
    return img


def ours(args, name, w, h, b, stem, spp=None, seconds=None, backend="cpu", env=None):
    cmd = [args.bin, "demo", name, "--backend", backend, "--size", f"{w}x{h}", "--bounces", str(b),
           "--seed", "1", "--denoise", "none", "--out", stem]
    if seconds is not None:
        cmd += ["--time", str(seconds), "--spp", "1000000"]
    else:
        cmd += ["--spp", str(spp)]
    return run(cmd, env)


def cycles(args, export, b, out, spp=None, seconds=None):
    cmd = [args.py, os.path.join(HERE, "cycles_ref.py"), "render", export, out, "--bounces", str(b)]
    if seconds is not None:
        cmd += ["--time-limit", str(seconds), "--spp", "1000000"]
    else:
        cmd += ["--spp", str(spp)]
    return run(cmd)


def compare(args, a, b):
    return run([args.bin, "compare", a, b])


def scene_figure(args, name, w, h, b, spp, secs):
    wd = os.path.join(args.work, name)
    os.makedirs(wd, exist_ok=True)
    export = os.path.join(wd, "export")
    subprocess.run([args.bin, "export", name, export, "--size", f"{w}x{h}"], check=True,
                   capture_output=True)
    rows = []
    for label, kw in [("equal samples", {"spp": spp}), ("equal time", {"seconds": secs})]:
        tag = "eq_spp" if "spp" in kw else "eq_time"
        l0 = loadavg()
        o = ours(args, name, w, h, b, os.path.join(wd, f"ours_{tag}"), **kw)
        c = cycles(args, export, b, os.path.join(wd, f"cycles_{tag}.pfm"), **kw)
        m = compare(args, os.path.join(wd, f"ours_{tag}.pfm"), os.path.join(wd, f"cycles_{tag}.pfm"))
        a = read_pfm(os.path.join(wd, f"ours_{tag}.pfm"))
        r = read_pfm(os.path.join(wd, f"cycles_{tag}.pfm"))
        panels = [
            (f"forma-render CPU: {o['spp']} spp, {o['render_s']:.1f} s", to_img(a)),
            (f"Cycles CPU: {c['spp'] if 'spp' in kw else 'time-limited'} spp, {c['render_s']:.1f} s", to_img(r)),
            ("|difference| (display luminance x4)", diff_img(a, r, 4.0)),
        ]
        line = (f"{name} {w}x{h}, {label}, max bounces {b}: mean-lum ratio {m['lum_ratio']:.4f}, "
                f"PSNR {m['psnr_db']:.1f} dB, SSIM {m['ssim']:.4f} (exposure-matched sRGB); "
                f"loadavg {l0} -> {loadavg()}, 4 threads")
        rows.append(labelled(panels, [line], w, h))
        rec = {"scene": name, "mode": tag, "ours": o, "cycles": c, "metrics": m}
        with open(os.path.join(args.out, "evidence_log.jsonl"), "a") as f:
            f.write(json.dumps(rec) + "\n")
        print(json.dumps({"scene": name, "mode": tag, **m, "ours_s": o["render_s"],
                          "ours_spp": o["spp"], "cycles_s": c["render_s"]}), flush=True)
    fig = Image.new("RGB", (rows[0].width, sum(r.height for r in rows)))
    y = 0
    for r in rows:
        fig.paste(r, (0, y))
        y += r.height
    fig.save(os.path.join(args.out, f"{name}_vs_cycles.jpg"), quality=88, optimize=True)


def cpu_gpu(args):
    wd = os.path.join(args.work, "cpu_gpu")
    os.makedirs(wd, exist_ok=True)
    w, h, spp = 320, 180, 256
    l0 = loadavg()
    oc = ours(args, "cornell", w, h, 16, os.path.join(wd, "cpu"), spp=spp)
    og = ours(args, "cornell", w, h, 16, os.path.join(wd, "gpu"), spp=spp, backend="gpu")
    m = compare(args, os.path.join(wd, "gpu.pfm"), os.path.join(wd, "cpu.pfm"))
    a = read_pfm(os.path.join(wd, "cpu.pfm"))
    g = read_pfm(os.path.join(wd, "gpu.pfm"))
    rel = np.abs(a - g) / np.maximum(np.maximum(np.abs(a), np.abs(g)), 1e-6)
    n3 = int((rel.max(-1) > 1e-3).sum())
    d = np.abs(a - g).max(-1)
    heat = np.clip(d * 1e4, 0, 1)
    heat_img = Image.fromarray((np.stack([heat, heat * 0.6, heat * 0.2], -1) * 255 + 0.5).astype(np.uint8))
    panels = [
        (f"CPU (rayon): {oc['render_s']:.1f} s", to_img(a)),
        (f"GPU compute ({og['adapter']}, {og['api']}): {og['render_s']:.1f} s", to_img(g)),
        ("|CPU - GPU| linear x10000", heat_img),
    ]
    lines = [
        f"cornell {w}x{h}, {spp} spp, seed 1, 16 bounces: linear PSNR {m['psnr_linear_db']:.1f} dB, "
        f"{n3}/{w * h} px beyond 1e-3 relative; max |diff| {d.max():.2e}",
        f"GPU = software adapter (llvmpipe through wgpu GL): proves the shader computes the same image, "
        f"NOT GPU speed. loadavg {l0}",
    ]
    labelled(panels, lines, w, h).save(os.path.join(args.out, "cpu_vs_gpu_cornell.png"), optimize=True)
    print(json.dumps({"cpu_vs_gpu": m, "px_beyond_1e-3": n3, "backend": og["backend"]}), flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--py", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--work", required=True)
    ap.add_argument("--only", default="")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    only = set(filter(None, args.only.split(",")))
    for name, w, h, b, spp, secs in SCENES:
        if not only or name in only:
            scene_figure(args, name, w, h, b, spp, secs)
    if not only or "cpu_gpu" in only:
        cpu_gpu(args)


if __name__ == "__main__":
    sys.exit(main())
