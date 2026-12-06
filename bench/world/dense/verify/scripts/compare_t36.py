"""Bias and equal-noise comparison for T36 (claim 6), from images made by `run_fair.sh`:
ours at 16 spp (dense-bench `--img`), ours at 1024 spp, Cycles at 16 spp (two seeds) and
Cycles at 1024 spp — all at the scene's first frame, 4 bounces.

usage: compare_t36.py <t36_dir> <scene> [ours16.pfm]
"""
import sys

import numpy as np


def read_pfm(path):
    with open(path, "rb") as f:
        hdr = f.readline().strip()
        assert hdr == b"PF", hdr
        w, h = map(int, f.readline().split())
        scale = float(f.readline())
        data = np.fromfile(f, dtype="<f4" if scale < 0 else ">f4")
    return data.reshape(h, w, 3).astype(np.float64)


def lum(x):
    return x.mean(axis=2)


def main():
    d, s = sys.argv[1], sys.argv[2]
    o16 = read_pfm(sys.argv[3] if len(sys.argv) > 3 else f"{d}/img/{s}_two.pfm")
    oref = read_pfm(f"{d}/oursref_{s}.pfm")
    c16a = read_pfm(f"{d}/fair_{s}_cyc16_s1.pfm")
    c16b = read_pfm(f"{d}/fair_{s}_cyc16_s2.pfm")
    cref = read_pfm(f"{d}/fair_{s}_cycref.pfm")
    # Orientation: forma-render and cycles_ref PFM writers may store rows differently.
    flip = lambda x: x[::-1]  # noqa: E731
    e_same = np.mean((oref - cref) ** 2)
    e_flip = np.mean((oref - flip(cref)) ** 2)
    if e_flip < e_same:
        c16a, c16b, cref = flip(c16a), flip(c16b), flip(cref)
    m = cref.mean()
    rel = lambda a, b: np.sqrt(np.mean((a - b) ** 2)) / m  # noqa: E731
    # Per-sample noise (relative RMS at 1 spp) from each renderer's two estimates.
    sig_c = np.sqrt(np.mean((c16a - c16b) ** 2) / 2.0) / m * np.sqrt(16)
    sig_o16 = np.sqrt(max(np.mean((o16 - oref) ** 2) / m**2 - (sig_c / 32) ** 2 * 0, 0.0))
    # Residual noise of the 1024-spp references themselves.
    nref_c = sig_c / 32.0
    nref_o = (rel(o16, oref)) * np.sqrt(16) / 32.0
    bias_rms = np.sqrt(max(rel(oref, cref) ** 2 - nref_c**2 - nref_o**2, 0.0))
    print(f"T36 {s}: image {cref.shape[1]}x{cref.shape[0]}, orientation flipped: {e_flip < e_same}")
    print(
        f"  mean radiance: ours(1024) {oref.mean():.5f}, Cycles(1024) {cref.mean():.5f}, ratio {oref.mean() / cref.mean():.4f}"
    )
    h, w = cref.shape[:2]
    for name, sl in [
        ("upper-left", np.s_[: h // 2, : w // 2]),
        ("upper-right", np.s_[: h // 2, w // 2:]),
        ("lower-left", np.s_[h // 2:, : w // 2]),
        ("lower-right", np.s_[h // 2:, w // 2:]),
    ]:
        print(f"    quadrant {name}: ours/Cycles mean ratio {oref[sl].mean() / cref[sl].mean():.4f}")
    print(
        f"  RMS(ours1024 - cyc1024)/mean = {rel(oref, cref):.4f}; expected from the references' own noise ≈ {np.hypot(nref_c, nref_o):.4f}; systematic part ≈ {bias_rms:.4f}"
    )
    # 16-spp error against a common referee (Cycles 1024) and against each own reference.
    e_o_c = rel(o16, cref)
    e_c_c = rel(c16a, cref)
    e_o_o = rel(o16, oref)
    print(
        f"  16-spp error vs Cycles-1024: ours {e_o_c:.4f}, Cycles {e_c_c:.4f}; vs own 1024 reference: ours {e_o_o:.4f}, Cycles {e_c_c:.4f}"
    )
    print(f"  per-sample relative noise (1 spp): ours {e_o_o * 4:.3f}, Cycles {sig_c:.3f}")
    # Spp ours needs to reach Cycles' 16-spp error against the common referee (Cycles 1024),
    # error²(n) = (ours per-sample noise)²/n + bias² + referee noise².
    target2 = e_c_c**2
    floor2 = bias_rms**2 + nref_c**2
    if target2 <= floor2:
        print("  ours cannot reach Cycles' 16-spp error against the Cycles referee: its bias exceeds it")
    else:
        n = (e_o_o * 4) ** 2 / (target2 - floor2)
        print(f"  ours needs ≈ {n:.1f} spp to match Cycles' 16-spp error against the Cycles referee (vs {16 * (e_o_o / e_c_c) ** 2:.1f} spp by the builder's own-noise metric)")


if __name__ == "__main__":
    main()
