"""Checks graph::tokens::estimate against o200k_base / cl100k_base (tiktoken, offline) on the
replies a graph_scale run records.  usage: tokenizer_check.py transcripts.jsonl [...]"""
import json, sys
import tiktoken
E = {n: tiktoken.get_encoding(n) for n in ["o200k_base", "cl100k_base"]}
rows = []
for p in sys.argv[1:]:
    for line in open(p):
        r = json.loads(line)
        t = r.get("reply")
        if not t:
            continue
        rows.append((r, t, {n: len(e.encode(t)) for n, e in E.items()}))
print(f"replies: {len(rows)}")
for n in E:
    ratios = [c[n] / r["est"] for r, t, c in rows if r["est"]]
    over = [(c[n], r["est"], t[:120]) for r, t, c in rows if c[n] > r["est"]]
    tot_t = sum(c[n] for _, _, c in rows); tot_e = sum(r["est"] for r, _, _ in rows)
    q4 = sum(len(t) / 4 for _, t, _ in rows)
    ratios.sort()
    print(f"{n}: real/est mean {tot_t/tot_e:.3f} median {ratios[len(ratios)//2]:.3f} max {ratios[-1]:.3f} "
          f"min {ratios[0]:.3f}; replies where real > est: {len(over)}; chars/4 vs real: {q4/tot_t:.3f}")
    for o in over[:5]:
        print("   OVER", o)
# by kind
kinds = {}
for r, t, c in rows:
    k = r.get("kind")
    a = kinds.setdefault(k, [0, 0, 0, 0])
    a[0] += 1; a[1] += r["est"]; a[2] += c["o200k_base"]; a[3] += c["cl100k_base"]
for k, a in kinds.items():
    print(f"  {k:<7} n={a[0]:>5} est={a[1]:>7} o200k={a[2]:>7} cl100k={a[3]:>7}")
