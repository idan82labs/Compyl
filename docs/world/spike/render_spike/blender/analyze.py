"""Analyse out/sweep: metrics vs 4096-spp references, equal-noise timing, side-by-sides.
usage: python analyze.py   (run from render_spike/)"""
import json, os, sys
import numpy as np
from PIL import Image, ImageDraw
sys.path.insert(0, os.path.dirname(__file__))
from compare import load, metrics, lum, disp

S = "out/sweep"; R = "out/ref"
log = [json.loads(l) for l in open(f"{S}/log.jsonl") if l.startswith("{")]

def t_of(engine, sc, w, spp, dn=False):
    for e in log:
        if engine == "pt" and e.get("scene") == sc and e.get("w") == w and e.get("spp") == spp and "mrays_per_s" in e:
            return e
        if engine == "cy" and e.get("engine") == "cycles_cpu" and e.get("w") == w and e.get("spp") == spp \
                and e.get("denoise") == dn and e.get("scene") == sc:
            return e
def oidn_t(sc, w, spp):
    for e in log:
        if e.get("stem") == f"pt_{sc}_{w}_{spp}": return e

def down2(a):
    return a.reshape(a.shape[0] // 2, 2, a.shape[1] // 2, 2, 3).mean(axis=(1, 3))

def noise_rmse(a, ref):  # linear-luminance RMSE relative to mean (bias removed by exposure match)
    la, lr = lum(a), lum(ref)
    la = la * lr.mean() / la.mean()
    return float(np.sqrt(((la - lr) ** 2).mean()) / lr.mean())

rows = []
for sc in ["cornell", "character"]:
    cyref = load(f"{R}/cy_{sc}_4096.npy"); ptref = load(f"{R}/pt_{sc}_4096.pfm")
    rows.append({"kind": "ref_agreement", "scene": sc, **metrics(ptref, cyref)})
    for w, spps in [(640, [1, 4, 16, 64, 256]), (1280, [4, 16, 64])]:
        for spp in spps:
            f = (lambda a: a) if w == 640 else down2
            pt = f(load(f"{S}/pt_{sc}_{w}_{spp}.pfm")); cy = f(load(f"{S}/cy_{sc}_{w}_{spp}.npy"))
            tp, tc = t_of("pt", sc, w, spp), t_of("cy", sc, w, spp)
            r = {"kind": "spp", "scene": sc, "w": w, "spp": spp,
                 "pt_render_s": tp["render_s"], "pt_build_s": tp["bvh_build_s"], "pt_mrays": tp["mrays_per_s"],
                 "pt_rss_mb": tp["peak_rss_mb"], "pt_atrous_s": tp["denoise_s"],
                 "cy_render_s": tc["render_s"], "cy_setup_s": tc["setup_s"],
                 "pt_noise": noise_rmse(pt, ptref), "cy_noise": noise_rmse(cy, cyref),
                 "pt_vs_cyref": metrics(pt, cyref), "cy_vs_cyref": metrics(cy, cyref)}
            o = oidn_t(sc, w, spp)
            if o:
                r["pt_oidn_s"] = o["oidn_filter_s"]
                r["pt_oidn_vs_cyref"] = metrics(f(load(f"{S}/pt_{sc}_{w}_{spp}_oidn.pfm")), cyref)
                r["pt_atrous_vs_cyref"] = metrics(f(load(f"{S}/pt_{sc}_{w}_{spp}_atrous.pfm")), cyref)
            cd = t_of("cy", sc, w, spp, dn=True)
            if cd:
                r["cyd_render_s"] = cd["render_s"]
                r["cyd_vs_cyref"] = metrics(f(load(f"{S}/cyd_{sc}_{w}_{spp}.npy")), cyref)
            rows.append(r)
    # equal-noise: fit noise = k/sqrt(spp) on 640 rows (spp>=4), time = c*spp
    sub = [r for r in rows if r.get("kind") == "spp" and r["scene"] == sc and r["w"] == 640 and r["spp"] >= 4]
    kp = np.median([r["pt_noise"] * np.sqrt(r["spp"]) for r in sub]); kc = np.median([r["cy_noise"] * np.sqrt(r["spp"]) for r in sub])
    cp = np.median([r["pt_render_s"] / r["spp"] for r in sub]); cc = np.median([r["cy_render_s"] / r["spp"] for r in sub])
    eq = {"kind": "equal_noise", "scene": sc, "pt_k": round(float(kp), 3), "cy_k": round(float(kc), 3),
          "pt_s_per_spp": round(float(cp), 4), "cy_s_per_spp": round(float(cc), 4),
          "pt_spp_for_cy_noise_ratio": round(float((kp / kc) ** 2), 2)}
    for target in [0.10, 0.05, 0.02]:
        eq[f"t_to_noise_{target}"] = {"pt_s": round(float(cp * (kp / target) ** 2), 2), "cy_s": round(float(cc * (kc / target) ** 2), 2)}
    eq["time_ratio_equal_noise_pt_over_cy"] = round(float(cp * kp ** 2 / (cc * kc ** 2)), 2)
    rows.append(eq)

with open(f"{S}/metrics.jsonl", "w") as fo:
    for r in rows: fo.write(json.dumps(r) + "\n")

def tile(a, label):
    im = Image.fromarray((disp(a) * 255 + 0.5).astype(np.uint8))
    d = ImageDraw.Draw(im); d.rectangle([0, 0, 8 + 7 * len(label), 14], fill=(0, 0, 0)); d.text((4, 2), label, fill=(255, 255, 255))
    return im
def sbs(paths_labels, out, scale_to=None):
    ims = []
    for p, lab in paths_labels:
        a = load(p)
        ims.append(tile(a, lab))
    W = sum(i.width for i in ims); H = max(i.height for i in ims)
    can = Image.new("RGB", (W, H)); x = 0
    for i in ims: can.paste(i, (x, 0)); x += i.width
    can.save(out); print(out)

for sc in ["cornell", "character"]:
    sbs([(f"{S}/pt_{sc}_640_16.pfm", "ours 16spp"), (f"{S}/cy_{sc}_640_16.npy", "Cycles 16spp"),
         (f"{R}/cy_{sc}_4096.npy", "Cycles 4096 ref")], f"{S}/sbs_{sc}_640_16spp.png")
    sbs([(f"{S}/pt_{sc}_640_16_atrous.pfm", "ours 16 a-trous"), (f"{S}/pt_{sc}_640_16_oidn.pfm", "ours 16 OIDN"),
         (f"{S}/cyd_{sc}_640_16.npy", "Cycles 16 OIDN"), (f"{R}/pt_{sc}_4096.pfm", "ours 4096 ref")], f"{S}/sbs_{sc}_640_16spp_denoised.png")
    sbs([(f"{S}/pt_{sc}_1280_16.pfm", "ours 720p 16spp"), (f"{S}/cy_{sc}_1280_16.npy", "Cycles 720p 16spp")], f"{S}/sbs_{sc}_1280_16spp.png")
    sbs([(f"{S}/pt_{sc}_1280_16_oidn.pfm", "ours 720p 16 OIDN"), (f"{S}/cyd_{sc}_1280_16.npy", "Cycles 720p 16 OIDN")], f"{S}/sbs_{sc}_1280_16spp_oidn.png")
