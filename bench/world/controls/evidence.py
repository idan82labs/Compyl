"""Stage 6: evidence images.

  python -I evidence.py --scratch SCRATCH

* timelines_<clip>.png for two walks and one jump: referee ZMP margin, vertical GRF estimate and sole speed while in
  contact, at 120 and 24 fps, thresholds drawn.
* pops_<clip>.png: pelvis/hand acceleration and joint angular velocity of real walking against the M11 limits, with
  heel strikes marked.
* m5_sensitivity.png: share of evaluated frames with ZMP margin < -2 cm per estimator variant (median over clips).
* strobe_<kind>.jpg / sheet_<kind>.jpg: the referee's own renderer (render/evidence.py) on one clip per action type.
"""
import argparse
import json
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BENCH = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

PY = sys.executable
C24, C120, C3 = "#257de0", "#f47230", "#00b894"
INK, INK2, CRIT, WARNC = "#191919", "#666666", "#dc3c3d", "#f2a600"
TIMELINES = ["16_15", "35_01", "16_05"]
POPS = "16_15"
STROBES = {"walk": "16_15", "turn": "16_17", "jump": "16_05", "stand": "140_07", "run": "16_35"}


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.grid(axis="y", color="#e6e6e6", lw=0.6)
    ax.set_axisbelow(True)


def hline(ax, y, lab, col=INK2, ls="--"):
    ax.axhline(y, color=col, lw=1, ls=ls)
    ax.text(1.0, y, " " + lab, transform=ax.get_yaxis_transform(), va="center", ha="left", fontsize=7, color=INK2)


def load(ana, name):
    return dict(np.load(os.path.join(ana, name + ".series.npz")))


def heel_strikes(s):
    out = []
    for side in "LR":
        js = [i for i, c in enumerate(s["sole_cls"]) if c == side + "heel"]
        near = (s["sole_h"][:, js] <= 0.005).any(axis=1)
        for t in range(1, len(near)):
            if near[t] and not near[max(0, t - int(0.1 * s["fps"])):t].any():
                out.append(t / s["fps"])
    return sorted(out)


def shade_flight(ax, s):
    fl = s["flight"]
    t = np.arange(len(fl)) / s["fps"]
    for i in np.where(fl)[0]:
        ax.axvspan(t[i] - 0.5 / s["fps"], t[i] + 0.5 / s["fps"], color="#eeeeee", lw=0)


def timelines(ana, out, cid, info):
    s120, s24 = load(ana, f"{cid}_B_120"), load(ana, f"{cid}_B_24")
    fig, axs = plt.subplots(3, 1, figsize=(10, 8.2), sharex=True)
    for s, col, lab, lw in ((s120, C120, "120 fps", 0.8), (s24, C24, "24 fps (decimated keys)", 1.6)):
        t = np.arange(len(s["margin"])) / s["fps"]
        ok = ~s["impact"]
        m = np.where(ok, s["margin"], np.nan) * 100
        axs[0].plot(t, np.clip(m, -30, 15), color=col, lw=lw, label=f"referee, {lab}")
        g = np.where(ok, s["grf"], np.nan)
        axs[1].plot(t, np.clip(g, -0.5, 6), color=col, lw=lw, label=lab)
    t24 = np.arange(len(s24["margin"])) / s24["fps"]
    axs[0].plot(t24, np.clip(s24["margin_sg_generous"] * 100, -30, 15), color=C3, lw=1.6,
                label="24 fps, SG 5-frame smoothing + whole-sole polygon of feet within 2 cm")
    shade_flight(axs[0], s24)
    hline(axs[0], 1, "PASS >= +1 cm")
    hline(axs[0], -2, "WARN >= -2 cm", WARNC)
    hline(axs[0], -5, "FAIL < -5 cm", CRIT)
    axs[0].set_ylabel("ZMP margin (cm, + inside)\nclipped to [-30, 15]", fontsize=8, color=INK2)
    axs[0].set_ylim(-31, 16)
    hline(axs[1], 1.6, "walk/stand limit 1.6 BW", WARNC)
    hline(axs[1], 4.5, "landing limit 4.5 BW", WARNC)
    hline(axs[1], 0.0, "unilateral (<= 0 FAIL)", CRIT, ":")
    axs[1].set_ylabel("vertical GRF estimate (BW)\nclipped to [-0.5, 6]", fontsize=8, color=INK2)
    # sole speed while in contact (lowest point of each foot, when within 5 mm)
    for s, col, lab, lw in ((s120, C120, "120 fps", 0.8), (s24, C24, "24 fps", 1.6)):
        t = np.arange(len(s["margin"])) / s["fps"]
        for k, side in enumerate("LR"):
            js = [i for i, c in enumerate(s["sole_cls"]) if c[0] == side]
            h = s["sole_h"][:, js]
            j = np.argmin(h, axis=1)
            sp = s["sole_spd"][:, js][np.arange(len(j)), j]
            sp = np.where(h.min(axis=1) <= 0.005, sp, np.nan)
            axs[2].plot(t, np.clip(sp, 0, 1.0), color=col, lw=lw, ls="-" if side == "L" else "--",
                        label=f"{lab}, {'left' if side == 'L' else 'right'} foot")
    hline(axs[2], 0.1, "planted <= 0.1 m/s")
    axs[2].set_ylabel("lowest sole point speed\nwhile within 5 mm (m/s)", fontsize=8, color=INK2)
    axs[2].set_xlabel("time (s)", fontsize=8, color=INK2)
    for hs in heel_strikes(s24):
        for ax in axs:
            ax.axvline(hs, color="#bbbbbb", lw=0.6, ls=":")
    for ax in axs:
        style(ax)
        ax.legend(fontsize=7, frameon=True, facecolor="white", framealpha=0.9, edgecolor="none", loc="lower left", ncol=2)
    fig.suptitle(f"CMU {cid} ({info['desc']}), own skeleton, fitted floor: real motion against referee thresholds\n"
                 "dotted verticals = heel strikes (24 fps), grey bands = frames the referee calls flight",
                 fontsize=10, color=INK, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0, 0.93, 0.95))
    fig.savefig(os.path.join(out, f"timelines_{cid}.png"), dpi=110)
    plt.close(fig)


def pops(ana, out, cid, info):
    s120, s24 = load(ana, f"{cid}_B_120"), load(ana, f"{cid}_B_24")
    fig, axs = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True)
    for s, col, lab, lw in ((s120, C120, "120 fps", 0.8), (s24, C24, "24 fps", 1.6)):
        ta = (np.arange(len(s["acc_pelvis"])) + 1) / s["fps"]
        axs[0].plot(ta, s["acc_pelvis"], color=col, lw=lw, label=f"pelvis, {lab}")
        axs[1].plot(ta, s["acc_handL"], color=col, lw=lw, label=f"left hand, {lab}")
        tw = (np.arange(len(s["w_toeL"])) + 0.5) / s["fps"]
        axs[2].plot(tw, s["w_toeL"], color=col, lw=lw, label=f"left toe joint, {lab}")
    tw = (np.arange(len(s24["w_shinL"])) + 0.5) / s24["fps"]
    axs[2].plot(tw, s24["w_shinL"], color=C3, lw=1.4, label="left knee, 24 fps")
    for ax in axs[:2]:
        hline(ax, 15, "M11 limit 15 m/s^2", CRIT)
        ax.set_ylabel("|finite-difference\nacceleration| (m/s^2)", fontsize=8, color=INK2)
        ax.set_yscale("log")
        ax.set_ylim(0.3, 300)
    hline(axs[2], 8, "spike floor 8 rad/s (and > 6x rolling median)", WARNC)
    hline(axs[2], 25, "hard limit 25 rad/s", CRIT)
    axs[2].set_ylabel("relative joint angular\nvelocity (rad/s)", fontsize=8, color=INK2)
    axs[2].set_xlabel("time (s)", fontsize=8, color=INK2)
    for hs in heel_strikes(s24):
        for ax in axs:
            ax.axvline(hs, color="#bbbbbb", lw=0.6, ls=":")
    for ax in axs:
        style(ax)
        ax.legend(fontsize=7, frameon=False, loc="upper left", ncol=3)
    fig.suptitle(f"M11 pops on real walking (CMU {cid}): heel strikes (dotted) against the pop limits",
                 fontsize=10, color=INK, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0, 0.9, 0.96))
    fig.savefig(os.path.join(out, f"pops_{cid}.png"), dpi=110)
    plt.close(fig)


def m5_chart(res, out):
    d = json.load(open(os.path.join(HERE, "results", "controls.json")))
    rows = []
    for fps in ("120", "24"):
        keys = list(next(iter(d["clips"].values()))["runs"]["B_" + fps]["m5_sensitivity"].keys())
        for k in keys:
            v = [c["runs"]["B_" + fps]["m5_sensitivity"][k]["frac_below_-2cm"] for c in d["clips"].values()
                 if c["kind"] in ("walk", "turn")]
            v = [x for x in v if x is not None]
            rows.append((fps, k, float(np.median(v)), float(np.min(v)), float(np.max(v))))
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.6), sharex=True)
    for ax, fps, col in ((axs[0], "120", C120), (axs[1], "24", C24)):
        R = [r for r in rows if r[0] == fps]
        y = np.arange(len(R))
        ax.hlines(y, [r[3] for r in R], [r[4] for r in R], color="#cccccc", lw=2)
        ax.plot([r[2] for r in R], y, "o", color=col, ms=7)
        ax.set_yticks(y)
        ax.set_yticklabels([r[1] for r in R], fontsize=7)
        ax.invert_yaxis()
        ax.set_title(f"{fps} fps", fontsize=9, color=INK)
        ax.set_xlim(0, 1)
        style(ax)
        ax.grid(axis="x", color="#e6e6e6", lw=0.6)
        ax.set_xlabel("share of evaluated frames with ZMP margin < -2 cm\n(dot = median, bar = range over 11 walks/turns)",
                      fontsize=8, color=INK2)
    fig.suptitle("M5 on real walking: which estimator change moves the result (one factor at a time; 'referee' = as shipped)",
                 fontsize=10, color=INK, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(os.path.join(out, "m5_sensitivity.png"), dpi=110)
    plt.close(fig)


def strobes(scratch, out):
    for kind, cid in STROBES.items():
        d = os.path.join(scratch, "runs", f"{cid}_B_24")
        ed = os.path.join(scratch, "evid", kind)
        os.makedirs(ed, exist_ok=True)
        # the renderer reads character.start.heading_rad (only used when the clip travels < 0.3 m); control
        # tasks have no planned start, so a copy with a nominal heading is passed to it
        t = json.load(open(os.path.join(d, "task.json")))
        t["character"].setdefault("start", {"heading_rad": 0.0})
        tp = os.path.join(ed, "task_for_render.json")
        json.dump(t, open(tp, "w"))
        r = subprocess.run([PY, "-I", os.path.join(BENCH, "render", "evidence.py"), "--blend", os.path.join(d, "control.blend"),
                            "--task", tp, "--out", ed, "--label", f"CMU {cid} ({kind}) own skeleton",
                            "--overlay", os.path.join(d, "verify", "overlay.npz"), "--no-mp4"], capture_output=True, text=True)
        if r.returncode != 0:
            print("strobe failed", kind, r.stderr[-800:])
            continue
        for f in ("strobe.jpg", "sheet.jpg"):
            if os.path.exists(os.path.join(ed, f)):
                shutil.copy(os.path.join(ed, f), os.path.join(out, f"{f.split('.')[0]}_{kind}_{cid}.jpg"))
        print("evidence", kind, cid)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scratch", required=True)
    ap.add_argument("--no-render", action="store_true")
    ap.add_argument("--strobes-only", action="store_true")
    a = ap.parse_args()
    ana = os.path.join(a.scratch, "analysis")
    out = os.path.join(HERE, "evidence")
    os.makedirs(out, exist_ok=True)
    if a.strobes_only:
        strobes(a.scratch, out)
        return
    d = json.load(open(os.path.join(HERE, "results", "controls.json")))
    for cid in TIMELINES:
        timelines(ana, out, cid, d["clips"][cid])
    pops(ana, out, POPS, d["clips"][POPS])
    m5_chart(d, out)
    if not a.no_render:
        strobes(a.scratch, out)


if __name__ == "__main__":
    main()
