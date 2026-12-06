#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Claim 7 helpers.

  aliases   : alias -> id map rebuilt from the sidecars by the documented rule
              (`<category>_<k>`, k by id order within the category, from 1)
  blind     : for a sheet (CSV with query, asset alias), print every distinct (query, asset)
              pair with the asset's name, category and size, in a seeded shuffled order
              within each query (rank hidden), for labelling
  run       : run queries through the engine and write a sheet
  score     : precision@1/@5, recall@5 against labels + relevant sets, and hard-filter audit
"""
import argparse, csv, json, os, random, re, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))


def records(lib):
    out = {}
    for f in sorted(os.listdir(lib)):
        if f.endswith(".json") and f not in ("ingest_rows.json", "index.json"):
            r = json.load(open(os.path.join(lib, f)))
            out[r["id"]] = r
    return out


def aliases(recs):
    by = {}
    for i in sorted(recs):
        by.setdefault(recs[i]["category"], []).append(i)
    return {f"{c}_{k + 1}": i for c, ids in by.items() for k, i in enumerate(ids)}


def describe(r):
    a = r["dims"]["aabb"]
    cap = r["containers"][0]["capacity_l"] if r["containers"] else 0
    return f'{r["category"]:13s} {r["name"][:70]:70s} {a[0]:.2f}x{a[1]:.2f}x{a[2]:.2f}m {r["mass"]["value"]:.1f}kg cap{cap:.1f}L'


def run_queries(binary, queries, session, al):
    rows = []
    for qi, q in enumerate(queries):
        p = subprocess.run([binary, "ask", f"assets {q}", "--session", session], capture_output=True, text=True)
        body = p.stdout.rstrip("\n").splitlines()[1:]
        res = [t for t in (l.strip().split(" ")[0] for l in body[1:]) if t in al]
        rows.append({"q": qi + 1, "query": q, "results": res, "reply": "\n".join(body), "rc": p.returncode})
    return rows


FIELD = {"height": lambda r: r["dims"]["obb"][2], "length": lambda r: r["dims"]["obb"][0],
         "width": lambda r: r["dims"]["obb"][1], "depth": lambda r: r["dims"]["obb"][1],
         "size": lambda r: max(r["dims"]["aabb"]), "mass": lambda r: r["mass"]["value"],
         "capacity": lambda r: max([c["capacity_l"] for c in r["containers"]] or [0]) / 1000,
         "volume": lambda r: r["volume"]["value"]}
UNIT = {"m": 1, "cm": 0.01, "mm": 0.001, "kg": 1, "g": 0.001, "l": 0.001}


def filters(q):
    m = re.search(r"\bwhere\b(.*)", q)
    out = []
    if not m:
        return out
    for f, op, v, u in re.findall(r"(\w+)\s*(<=|>=|<|>|=)\s*([\d.]+)\s*([a-z]*)", m.group(1)):
        if f in FIELD:
            out.append((f, op, float(v) * UNIT.get(u, 1)))
    return out


def ok(val, op, v):
    return {"<": val < v, "<=": val <= v, ">": val > v, ">=": val >= v, "=": abs(val - v) < 1e-9}[op]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd")
    ap.add_argument("--lib", default=os.environ.get("FORMA_ASSET_LIB"))
    ap.add_argument("--sheet"); ap.add_argument("--queries"); ap.add_argument("--bin")
    ap.add_argument("--out"); ap.add_argument("--labels"); ap.add_argument("--seed", type=int, default=3)
    a = ap.parse_args()
    recs = records(a.lib)
    al = aliases(recs)
    if a.cmd == "aliases":
        json.dump(al, open(a.out, "w"), indent=0)
    elif a.cmd == "run":
        qs = [l.strip() for l in open(a.queries) if l.strip() and not l.startswith("#")]
        rows = run_queries(a.bin, qs, os.path.join(os.path.dirname(a.out), "sq"), al)
        json.dump(rows, open(a.out, "w"), indent=1)
    elif a.cmd == "blind":
        rows = json.load(open(a.sheet))
        rng = random.Random(a.seed)
        for r in rows:
            res = list(dict.fromkeys(r["results"]))
            rng.shuffle(res)
            print(f'## Q{r["q"]}: {r["query"]}')
            for x in res:
                print(f'   {x:16s} {describe(recs[al[x]])}')
    elif a.cmd == "score":
        rows = json.load(open(a.sheet))
        lab = json.load(open(a.labels))
        per, p1, p5, rec, fviol, fchecked = [], [], [], [], [], 0
        for r in rows:
            L = lab[str(r["q"])]
            rel = set(L.get("relevant", []))
            res = r["results"][:5]
            ids = [al[x] for x in res]
            for x, i in zip(res, ids):
                for f, op, v in filters(r["query"]):
                    fchecked += 1
                    if not ok(FIELD[f](recs[i]), op, v):
                        fviol.append({"q": r["q"], "query": r["query"], "asset": x, "field": f, "value": FIELD[f](recs[i])})
            hits = [i in rel for i in ids]
            if res:
                p1.append(hits[0]); p5.append(sum(hits) / len(res))
            else:
                p1.append(False); p5.append(0.0)
            pool = set(L.get("pool", [])) | rel  # every relevant asset in the library
            if pool:
                rec.append(sum(i in pool for i in ids) / min(5, len(pool)))
            per.append({"q": r["q"], "query": r["query"], "results": res, "hits": hits,
                        "pool": len(pool), "note": L.get("note", "")})
        n = len(rows)
        res = {"queries": n, "p_at_1": round(sum(p1) / n, 3), "p_at_5": round(sum(p5) / n, 3),
               "recall_at_5_where_category_exists": round(sum(rec) / max(1, len(rec)), 3),
               "n_with_relevant_in_library": len(rec), "empty": sum(not r["results"] for r in rows),
               "filter_checks": fchecked, "filter_violations": fviol, "per_query": per}
        json.dump(res, open(a.out, "w"), indent=1)
        print(json.dumps({k: v for k, v in res.items() if k != "per_query"}, indent=1))


if __name__ == "__main__":
    main()
