"""Tables and curves from graph_scale results (one or more results.jsonl).

usage: python curves.py OUT_DIR results.jsonl [more.jsonl ...]
Writes OUT_DIR/curves.png (small multiples, log-log, one axis each) and prints Markdown
tables. Needs matplotlib for the figure; the tables need nothing.
"""
import json
import sys
from collections import defaultdict

out = sys.argv[1]
rows = [json.loads(l) for p in sys.argv[2:] for l in open(p)]
rows.sort(key=lambda r: (r["theme"], r["things"]))
THEMES = ["warehouse", "apartments", "factory"]
COL = {"warehouse": "#257de0", "apartments": "#f47230", "factory": "#00b894"}


def q(r, name, key="ms"):
    return next(x[key] for x in r["queries"] if x["name"] == name)


def mean(v):
    return sum(v) / max(len(v), 1)


print("| theme | things | load ms | peak MB | outline ms | brief ms | where ms | find ms | scan ms | T28 ok | calls | tok/task (max) | edit nodes mean/max | edit ms mean/max | budget overruns | loadavg |")
print("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|")
for r in rows:
    t = r["tasks"]
    tok = [x["tokens_in"] + x["tokens_out"] for x in t]
    en = [e["recomputed"] for e in r["edits"]]
    em = [e["ms"] for e in r["edits"]]
    print(f"| {r['theme']} | {r['things']} | {r['load_ms']:.0f} | {r.get('peak_kb', 0) / 1024:.0f} | "
          f"{q(r, 'outline'):.2f} | {q(r, 'brief'):.2f} | {q(r, 'where'):.2f} | {q(r, 'find'):.2f} | {q(r, 'scan'):.2f} | "
          f"{sum(x['success'] for x in t)}/{len(t)} | {sum(x['calls'] for x in t)} | {mean(tok):.0f} ({max(tok)}) | "
          f"{mean(en):.1f}/{max(en)} | {mean(em):.2f}/{max(em):.2f} | {r['budget_over']} | {r['loadavg']} |")

print("\nReply size (estimated tokens) against budget, max over themes and sizes:")
sweep = defaultdict(int)
for r in rows:
    for s in r["budget_sweep"]:
        k = (s["budget"], s["text"].split(" budget=")[0].split()[0])
        sweep[k] = max(sweep[k], s["est"])
bs = sorted({k[0] for k in sweep})
verbs = sorted({k[1] for k in sweep})
print("| budget | " + " | ".join(verbs) + " |")
print("|---:|" + "---:|" * len(verbs))
for b in bs:
    print(f"| {b} | " + " | ".join(str(sweep[(b, v)]) for v in verbs) + " |")

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    sys.exit(0)
panels = [
    ("T28 tokens per task (agent in + out)", lambda r: mean([x["tokens_in"] + x["tokens_out"] for x in r["tasks"]])),
    ("ask outline latency, ms", lambda r: q(r, "outline")),
    ("ask brief latency, ms", lambda r: q(r, "brief")),
    ("T29 nodes recomputed per edit (mean)", lambda r: mean([e["recomputed"] for e in r["edits"]])),
    ("load (memo build), ms", lambda r: r["load_ms"]),
    ("peak memory, MB", lambda r: r.get("peak_kb", 0) / 1024),
]
fig, axs = plt.subplots(2, 3, figsize=(13, 7.5))
for ax, (title, f) in zip(axs.flat, panels):
    for th in THEMES:
        rr = [r for r in rows if r["theme"] == th]
        if not rr:
            continue
        xs = [r["things"] for r in rr]
        ys = [max(f(r), 1e-3) for r in rr]
        ax.plot(xs, ys, color=COL[th], lw=2, marker="o", ms=5, label=th)
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_title(title, fontsize=10, color="#191919", loc="left")
    ax.set_xlabel("things in the world", fontsize=9, color="#666666")
    ax.grid(True, which="major", color="#e6e6e6", lw=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.tick_params(colors="#666666", labelsize=8)
axs.flat[0].legend(frameon=False, fontsize=9)
fig.suptitle("World Graph slice 1 - scale curves (T28/T29), log-log", fontsize=12, color="#191919", x=0.01, ha="left")
fig.tight_layout()
fig.savefig(f"{out}/curves.png", dpi=110, facecolor="#ffffff")
print(f"\nwrote {out}/curves.png")
