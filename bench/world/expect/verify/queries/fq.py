"""Helpers: write a forma.graph-export/1 world, run statements through the engine binary
(expect_bench foreign with FOREIGN_Q), return the replies. Independent of the engine's code."""
import json, os, subprocess, tempfile
BIN = os.environ.get("EXPECT_BENCH", "/home/user/Compyl/target/release/examples/expect_bench")

def world(nodes, title="w", rules=None, gravity=(0, 0, -9.80665)):
    return {"schema": "forma.graph-export/1", "title": title, "units": "m, kg",
            "gravity": list(gravity),
            "rules": rules or {"reach_m": 2.0, "door_clear_m": 0.9, "contact_tol_m": 0.002,
                               "penetration_tol_m": 0.001},
            "nodes": nodes}

def run(w, stmts, path=None):
    """stmts: list of 'ask ...' / 'world ...' strings (no ';' inside). Returns list of reply texts."""
    for s in stmts:
        assert ";" not in s, s
    if path is None:
        fd, path = tempfile.mkstemp(suffix=".json", dir=os.environ.get("FQ_TMP", "/tmp/claude-0/s/410392369794/scratchpad/q"))
        os.close(fd)
    json.dump(w, open(path, "w"))
    out = []
    CH = 400
    for i in range(0, len(stmts), CH):
        env = dict(os.environ, FOREIGN_Q=";".join(stmts[i:i + CH]))
        r = subprocess.run([BIN, "foreign", path, "/dev/null"], env=env, capture_output=True, text=True)
        if r.returncode != 0:
            raise RuntimeError(r.stderr[-2000:])
        parts = r.stdout.split("\n> ")
        parts[0] = parts[0][2:] if parts[0].startswith("> ") else parts[0]
        for p in parts:
            head, _, body = p.partition("\n")
            out.append(body.rstrip("\n"))
    assert len(out) == len(stmts), (len(out), len(stmts))
    return out

def part(path, lo, hi, pos=(0, 0, 0), rot=None, role="dynamic", mass=None, mat=None, shape=None, props=None, scale=None):
    n = {"path": path, "kind": "part", "box_min": list(lo), "box_max": list(hi), "position": list(pos), "role": role}
    if rot is not None: n["rotation_xyzw"] = list(rot)
    if mass is not None: n["mass_kg"] = mass
    if mat: n["material"] = mat
    if shape: n["shape"] = shape
    if props: n["props"] = props
    if scale is not None: n["scale"] = scale
    return n
