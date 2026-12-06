"""Counts reply tokens with tiktoken o200k_base (offline once the encoding is cached) for the
replies the verifier's scaling test dumps (VERIFY_OUT=DIR ... --test expect_verify_scale).
usage: python3 count_tokens.py DIR"""
import collections, glob, json, sys
import tiktoken

E = tiktoken.get_encoding("o200k_base")
for f in sorted(glob.glob(sys.argv[1] + "/replies_*.jsonl"),
                key=lambda x: int(x.rsplit("_", 1)[1].split(".")[0])):
    rows = [json.loads(l) for l in open(f)]
    agg = collections.OrderedDict()
    for r in rows:
        q = r["q"].split(" building")[0]
        t = len(E.encode(r["reply"]))
        a = agg.setdefault(q, [0, 0, 0, 0.0])
        a[0] += 1; a[1] = max(a[1], t); a[2] = max(a[2], r["est"]); a[3] = max(a[3], r["ms"])
    print(f"{f}: things={rows[0]['n']}")
    for q, (c, m, est, ms) in agg.items():
        print(f"  {q[:45]:45s} asks={c:2d} o200k_max={m:4d} estimator_max={est:4d} ms_max={ms:9.3f}")
