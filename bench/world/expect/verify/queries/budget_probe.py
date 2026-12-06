"""Claim 8 (reply side): every query asked at budgets 24..400 and at 4000 (uncut).
A reply is over budget when its tokens (the engine's estimator, ported here, and o200k_base)
exceed the budget; a cut is SILENT when the uncut reply has lines the cut one lacks and the cut
reply carries no marker ("more", "->", "+N") telling the agent so.
usage: budget_probe.py OUT_JSON WORLD_JSON [WORLD_JSON...]
"""
import json, os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fq import run
import tiktoken
ENC = tiktoken.get_encoding("o200k_base")

def estimate(s):
    """Port of graph::tokens::estimate (crates/forma-world/src/graph/tokens.rs)."""
    n = 0; i = 0; L = len(s)
    while i < L:
        ch = s[i]
        if ch.isascii() and ch.isalpha():
            st = i; up = 0
            while i < L and s[i].isascii() and s[i].isalpha():
                up += s[i].isupper(); i += 1
            ln = i - st
            n += 1 + ln // 3 if up > 1 else 1 + max(ln - 1, 0) // 6
        elif ch.isascii() and ch.isdigit():
            st = i
            while i < L and s[i].isascii() and s[i].isdigit(): i += 1
            n += -(-(i - st) // 3)
        elif ch == " ":
            st = i
            while i < L and s[i] == " ": i += 1
            if i - st > 1 or (i < L and s[i].isascii() and s[i].isdigit()): n += 1
        elif ch.isascii():
            n += 1; i += 1
        else:
            n += 2; i += 1
    return n

BUDGETS = [24, 32, 48, 64, 100, 200, 400]
MARK = re.compile(r"more|->|\+\d+|also |cut")

def probe(world_path, templates):
    w = json.load(open(world_path))
    stmts = []
    for t in templates:
        for b in BUDGETS + [4000]:
            stmts.append(f"ask {t} budget={b}")
    reps = run(w, stmts, path=world_path + ".probe.json")
    rows = []; k = 0
    for t in templates:
        full = reps[k + len(BUDGETS)]
        full_lines = [l for l in full.splitlines()[1:] if l.strip()]
        for b in BUDGETS:
            rep = reps[k]; k += 1
            body = "\n".join(rep.splitlines()[1:])  # the 'ASK rN' line is the session's own
            est = estimate(body + "\n"); o2 = len(ENC.encode(body))
            lines = [l for l in rep.splitlines()[1:] if l.strip()]
            cut = len(lines) < len(full_lines) or any(l not in full_lines for l in lines if not MARK.search(l))
            missing = [l for l in full_lines if l not in lines]
            marked = any(MARK.search(l) for l in lines if l not in full_lines) or any("more" in l for l in lines)
            silent = bool(missing) and not marked
            rows.append({"q": t, "budget": b, "est": est, "o200k": o2, "over_est": est > b, "over_o200k": o2 > b,
                         "lines": len(lines), "full_lines": len(full_lines), "missing": len(missing),
                         "silent": silent, "empty": len(lines) == 0, "reply": rep})
        k += 1
    return rows

T30 = [
    "supported building_1/floor_2/apt_2/living/vase", "on building_1/floor_2/slab",
    "touching building_1/floor_2/apt_2/living/table tol=0.5m", "between building_1/floor_2/apt_2/living/sofa and building_1/floor_2/apt_2/living/door",
    "sees cams/cam_living", "hides building_1/floor_2/apt_3/living/table from cams/cam_living",
    "depends building_1/floor_2/slab", "in way of corridor from building_1/floor_2/apt_2/living/door to building_1/floor_2/apt_2/living/sofa width=0.9m",
    "in way of building_1/floor_3/apt_1/living/door", "top 40 building_1 by mass", "agg mean mass of building_1 by kind",
    "outliers", "outliers building_1/floor_2", "attachments", "loads", "entry", "compare building_1/floor_2/apt_2 with building_1/floor_2/apt_3",
    "clearance building_1/floor_2/apt_2/living/table", "size building_1", "mass building_1",
]
FOREIGN = ["outliers", "attachments", "loads", "entry", "top 60 site by mass", "agg count mass of site by parent",
           "on site/office_1/office/floor"]

if __name__ == "__main__":
    out = sys.argv[1]; rows = []
    for wp in sys.argv[2:]:
        tl = T30 if "t30" in wp else FOREIGN
        if "workshop" in wp or "office" in wp:
            w = json.load(open(wp)); floor = next((n["path"] for n in w["nodes"] if n["path"].endswith("/floor") or n["path"].endswith("floor_slab")), None)
            tl = [t for t in FOREIGN if not t.startswith("on ")] + ([f"on {floor}", f"depends {floor}"] if floor else [])
        for r in probe(wp, tl):
            r["world"] = os.path.basename(wp); rows.append(r)
    s = {"replies": len(rows), "over_budget_est": sum(r["over_est"] for r in rows),
         "over_budget_o200k": sum(r["over_o200k"] for r in rows), "cut": sum(r["missing"] > 0 for r in rows),
         "silent_cuts": sum(r["silent"] for r in rows), "empty": sum(r["empty"] for r in rows)}
    print(json.dumps(s))
    for r in rows:
        if r["silent"] or r["over_est"] or r["over_o200k"] or r["empty"]:
            print(json.dumps({k: r[k] for k in ("world", "q", "budget", "est", "o200k", "lines", "full_lines", "silent", "empty")}), "|", r["reply"][:240].replace("\n", " / "))
    json.dump({"summary": s, "rows": rows}, open(out, "w"), indent=1)
