"""Image metrics: mean-luminance ratio, PSNR and SSIM after exposure matching.
usage: python compare.py test ref [label]   (each .pfm or .npy, linear RGB)"""
import sys, json
import numpy as np

def load(p):
    if p.endswith(".npy"):
        return np.load(p).astype(np.float64)
    with open(p, "rb") as f:
        assert f.readline().strip() == b"PF"
        w, h = map(int, f.readline().split())
        scale = float(f.readline())
        a = np.frombuffer(f.read(), dtype="<f4" if scale < 0 else ">f4").reshape(h, w, 3)
    return a[::-1].astype(np.float64)

def lum(a):
    return a[..., 0] * 0.2126 + a[..., 1] * 0.7152 + a[..., 2] * 0.0722

def disp(a):
    a = np.clip(a, 0, 1)
    return np.where(a <= 0.0031308, 12.92 * a, 1.055 * np.power(np.maximum(a, 0.0031308), 1 / 2.4) - 0.055)

def gauss_filter(x, sigma=1.5, r=5):
    k = np.exp(-0.5 * (np.arange(-r, r + 1) / sigma) ** 2); k /= k.sum()
    y = np.apply_along_axis(lambda v: np.convolve(v, k, mode="same"), 0, x)
    return np.apply_along_axis(lambda v: np.convolve(v, k, mode="same"), 1, y)

def ssim(a, b):
    C1, C2 = 0.01 ** 2, 0.03 ** 2
    mu_a, mu_b = gauss_filter(a), gauss_filter(b)
    saa = gauss_filter(a * a) - mu_a ** 2
    sbb = gauss_filter(b * b) - mu_b ** 2
    sab = gauss_filter(a * b) - mu_a * mu_b
    m = ((2 * mu_a * mu_b + C1) * (2 * sab + C2)) / ((mu_a ** 2 + mu_b ** 2 + C1) * (saa + sbb + C2))
    return float(m[5:-5, 5:-5].mean())

def metrics(test, ref):
    ratio = lum(test).mean() / lum(ref).mean()
    t = test / ratio
    dt, dr = disp(t), disp(ref)
    mse = ((dt - dr) ** 2).mean()
    psnr = 10 * np.log10(1.0 / mse) if mse > 0 else 99.0
    return {"lum_ratio": round(float(ratio), 4), "psnr_db": round(float(psnr), 2),
            "ssim": round(ssim(lum(dt), lum(dr)), 4), "rmse_disp": round(float(np.sqrt(mse)), 4)}

if __name__ == "__main__":
    t, r = load(sys.argv[1]), load(sys.argv[2])
    out = metrics(t, r)
    out["test"], out["ref"] = sys.argv[1].split("/")[-1], sys.argv[2].split("/")[-1]
    if len(sys.argv) > 3: out["label"] = sys.argv[3]
    print(json.dumps(out))
