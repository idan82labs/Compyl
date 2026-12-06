"""Aggregates score_places.py output: recall / precision / wrong kind / decoy and clean-world
claims per kind, size, magnitude; reliability of the stated confidence; reply tokens.
usage: report_places.py score_bare.json [score_annotated.json ...]"""
import collections
import json
import sys

CUT = 0.6


def pct(a, b):
    return f"{a}/{b} ({a / b:.2f})" if b else f"{a}/0"


for f in sys.argv[1:]:
    rows = json.load(open(f))
    style = rows[0]["style"]
    print(f"\n######## {style}  ({f})")
    det_k, tot_k = collections.Counter(), collections.Counter()
    det_s, tot_s = collections.Counter(), collections.Counter()
    det_l, tot_l = collections.Counter(), collections.Counter()
    det_t, tot_t = collections.Counter(), collections.Counter()
    res = collections.Counter()
    res_size = collections.defaultdict(collections.Counter)
    clean_claims = collections.Counter()
    decoy_by = collections.Counter()
    fp_by = collections.Counter()
    tok = collections.defaultdict(list)
    rel = collections.defaultdict(lambda: [0, 0])  # conf bin -> [n, correct]
    rel_attr = collections.defaultdict(lambda: [0, 0])
    for r in rows:
        claims = [c for c in r["claims"] if c["conf"] >= CUT]
        hit = {c["defect"] for c in claims if c["res"] == "TP"}
        for d in r["defects"]:
            ok = d["id"] in hit
            det_k[d["kind"]] += ok; tot_k[d["kind"]] += 1
            det_s[r["size"]] += ok; tot_s[r["size"]] += 1
            det_l[d["level"]] += ok; tot_l[d["level"]] += 1
            det_t[r["theme"]] += ok; tot_t[r["theme"]] += 1
        for c in claims:
            res[c["res"]] += 1
            res_size[r["size"]][c["res"]] += 1
            if not r["defects"]:
                clean_claims[(r["size"], c["res"])] += 1
            if c["res"] == "DECOY":
                decoy_by[c["defect"]] += 1
            if c["res"] == "FP":
                fp_by[(c["attr"], c["path"].rsplit("/", 1)[-1].split(".")[0].split("_")[0])] += 1
        for c in r["claims"]:
            b = min(int(c["conf"] * 10), 9) / 10
            rel[b][0] += 1
            rel[b][1] += c["res"] == "TP"
            rel_attr[c["attr"]][0] += 1
            rel_attr[c["attr"]][1] += c["res"] == "TP"
        if r["defects"]:
            tok[r["size"]].append(r["tokens_o200k"])
        else:
            tok[(r["size"], "clean")].append(r["tokens_o200k"])
    n_def = sum(tot_k.values())
    print(f"defects {n_def}; recall at conf>={CUT}: {pct(sum(det_k.values()), n_def)}")
    print("claims:", dict(res), " precision (TP/claims):",
          f"{res['TP'] / max(1, sum(res.values())):.3f}", " wrong-kind rate:", f"{res['WRONG_KIND'] / max(1, sum(res.values())):.3f}")
    print("per kind:", {k: pct(det_k[k], tot_k[k]) for k in tot_k})
    print("per size:", {k: pct(det_s[k], tot_s[k]) for k in sorted(tot_s)})
    print("per magnitude:", {k: pct(det_l[k], tot_l[k]) for k in ("blatant", "clear", "marginal")})
    print("per theme:", {k: pct(det_t[k], tot_t[k]) for k in tot_t})
    for s in sorted(res_size):
        c = res_size[s]
        print(f"  size {s}: claims {sum(c.values())} TP {c['TP']} WK {c['WRONG_KIND']} DECOY {c['DECOY']} FP {c['FP']}"
              f" precision {c['TP'] / max(1, sum(c.values())):.3f}")
    print("claims on clean worlds (size, result):", dict(clean_claims))
    print("claims on decoys by class:", dict(decoy_by))
    print("false claims by (attr, name stem):", dict(fp_by.most_common(12)))
    print("reply tokens o200k (min/median/max):", {str(k): (min(v), sorted(v)[len(v) // 2], max(v)) for k, v in sorted(tok.items(), key=lambda x: str(x[0]))})
    print("reliability (all reply lines, stated conf bin -> n, share that is a true finding of the right kind):")
    for b in sorted(rel):
        n, k = rel[b]
        print(f"   conf {b:.1f}-{b + .1:.1f}: n={n} true={k} ({k / n:.2f})")
    print("by attribute (all lines): ", {a: f"{v[1]}/{v[0]}" for a, v in sorted(rel_attr.items())})
