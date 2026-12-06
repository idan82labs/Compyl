"""Independent truth checks of the edit suite (docs/world/lang.md §9.1).

Written against the exported world only (schema forma.graph-export/1, or the same records
dumped from a .blend by dump_blend.py). Nothing here calls the engine or shares code with
the reference solutions in edit_suite.py.
"""
import math

REST_TOL = 0.005  # a thing rests on another when its bottom is within 5 mm of the top


def quat_rot(q, v):
    x, y, z, w = q
    # v' = q v q*
    ix = w * v[0] + y * v[2] - z * v[1]
    iy = w * v[1] + z * v[0] - x * v[2]
    iz = w * v[2] + x * v[1] - y * v[0]
    iw = -x * v[0] - y * v[1] - z * v[2]
    return [
        ix * w + iw * -x + iy * -z - iz * -y,
        iy * w + iw * -y + iz * -x - ix * -z,
        iz * w + iw * -z + ix * -y - iy * -x,
    ]


def records(world):
    """path -> record with the world-axis bounds of every placed thing."""
    nodes = {n["path"]: n for n in world["nodes"]}
    libs = [p + "/" for p, n in nodes.items() if n.get("library")]
    out = {}
    for p, n in nodes.items():
        if "position" not in n or n.get("library") or any(p.startswith(l) for l in libs):
            continue
        box = n if "box_min" in n else nodes.get(n.get("part", ""), {})
        if "box_min" not in box:
            continue
        sc0 = n.get("scale", 1.0)
        sc = sc0 if isinstance(sc0, list) else [sc0] * 3
        lo, hi = [math.inf] * 3, [-math.inf] * 3
        for k in range(8):
            c = [
                (box["box_max"] if k & 1 else box["box_min"])[0] * sc[0],
                (box["box_max"] if k & 2 else box["box_min"])[1] * sc[1],
                (box["box_max"] if k & 4 else box["box_min"])[2] * sc[2],
            ]
            w = quat_rot(n.get("rotation_xyzw", [0, 0, 0, 1]), c)
            for i in range(3):
                v = w[i] + n["position"][i]
                lo[i] = min(lo[i], v)
                hi[i] = max(hi[i], v)
        out[p] = {
            "lo": lo,
            "hi": hi,
            "pos": n["position"],
            "material": n.get("material"),
            "part": n.get("part"),
            "role": n.get("role"),
        }
    return out


def stem(name):
    t = name.rstrip("0123456789")
    if t == name or not t:
        return name
    return t.rstrip("_.-")


def overlap2(a, b, eps=1e-6):
    return min(a["hi"][0], b["hi"][0]) - max(a["lo"][0], b["lo"][0]) > eps and min(
        a["hi"][1], b["hi"][1]
    ) - max(a["lo"][1], b["lo"][1]) > eps


def overlap3(a, b, eps=1e-3):
    return all(min(a["hi"][i], b["hi"][i]) - max(a["lo"][i], b["lo"][i]) > eps for i in range(3))


def resting_on(rec, base_path):
    """Things resting on base_path, transitively."""
    out, todo = set(), [base_path]
    while todo:
        b = rec[todo.pop()]
        for p, r in rec.items():
            if p in out or p == base_path:
                continue
            if abs(r["lo"][2] - b["hi"][2]) <= REST_TOL and overlap2(r, b):
                out.add(p)
                todo.append(p)
    return out


def same(a, b, tol):
    if a["material"] != b["material"] or a["part"] != b["part"]:
        return False
    return all(abs(a[k][i] - b[k][i]) <= tol for k in ("lo", "hi") for i in range(3))


def check(task, base, after, tol):
    """(ok, reason). `tol` is the length tolerance of untouched objects (1e-9 for JSON,
    1e-4 m for a .blend: Blender stores float32)."""
    s = task["spec"]
    cls = task["class"]
    B, A = records(base), records(after)
    addressed = set()
    new_ok = set()
    reason = []

    def fail(m):
        reason.append(m)

    if cls == "move":
        t = s["target"]
        moved = {t} | resting_on(B, t)
        addressed = moved
        d = s["delta"]
        for p in moved:
            if p not in A:
                fail(f"{p} missing")
                continue
            for i in range(3):
                if abs(A[p]["lo"][i] - (B[p]["lo"][i] + d[i])) > 1e-3:
                    fail(f"{p} not moved by {d}")
                    break
    elif cls == "retarget":
        x, y = s["target"], s["support"]
        addressed = {x} | resting_on(B, x)
        if x not in A:
            fail("target missing")
        else:
            a, sup = A[x], A[y]
            if abs(a["lo"][2] - sup["hi"][2]) > 0.002:
                fail(f"bottom {a['lo'][2]:.4f} not on top {sup['hi'][2]:.4f}")
            if a["lo"][0] < sup["lo"][0] - 1e-3 or a["hi"][0] > sup["hi"][0] + 1e-3 or a["lo"][1] < sup["lo"][1] - 1e-3 or a["hi"][1] > sup["hi"][1] + 1e-3:
                fail("footprint not on the support's top")
            for i in range(3):
                if abs((a["hi"][i] - a["lo"][i]) - (B[x]["hi"][i] - B[x]["lo"][i])) > 1e-3:
                    fail("size changed")
                    break
            for p, r in A.items():
                if p != x and overlap3(a, r):
                    fail(f"overlaps {p}")
                    break
    elif cls == "resize":
        t = s["target"]
        addressed = {t}
        a, b = A.get(t), B[t]
        if a is None:
            fail("missing")
        else:
            if abs((a["hi"][2] - a["lo"][2]) - s["height"]) > 1e-3:
                fail(f"height {(a['hi'][2] - a['lo'][2]):.4f} != {s['height']}")
            if abs(a["lo"][2] - b["lo"][2]) > 1e-3:
                fail("base moved")
            for i in (0, 1):
                if abs((a["lo"][i] + a["hi"][i]) - (b["lo"][i] + b["hi"][i])) > 2e-3:
                    fail("plan centre moved")
                if abs((a["hi"][i] - a["lo"][i]) - (b["hi"][i] - b["lo"][i])) > 1e-3:
                    fail("plan size changed")
        # Things standing on it may move with its top; they are not checked.
        addressed |= resting_on(B, t)
    elif cls == "replace":
        t = s["target"]
        addressed = {t}
        a = A.get(t)
        if a is None:
            fail("missing")
        else:
            if a["part"] != s["part"]:
                fail(f"part {a['part']} != {s['part']}")
            if "base" in s:  # same bottom centre
                bc = [(a["lo"][0] + a["hi"][0]) / 2, (a["lo"][1] + a["hi"][1]) / 2, a["lo"][2]]
                if any(abs(bc[i] - s["base"][i]) > 2e-3 for i in range(3)):
                    fail(f"bottom centre {bc} != {s['base']}")
            else:
                for i in range(3):
                    if abs(a["pos"][i] - B[t]["pos"][i]) > 1e-3:
                        fail("not at the same place")
                        break
    elif cls in ("bulk", "conditional"):
        sc = s["scope"] + "/"
        for p, r in B.items():
            if p.startswith(sc) and stem(p.rsplit("/", 1)[1]) == s["stem"]:
                if cls == "conditional" and not r["lo"][2] > s["zmin"]:
                    continue
                addressed.add(p)
        if not addressed:
            fail("nothing addressed")
        for p in addressed:
            if p not in A or A[p]["material"] != s["material"]:
                fail(f"{p} material {A.get(p, {}).get('material')}")
                break
            if not all(abs(A[p][k][i] - B[p][k][i]) <= tol for k in ("lo", "hi") for i in range(3)):
                fail(f"{p} moved")
                break
    elif cls == "add":
        p, y = s["path"], s["support"]
        new_ok = {p}
        a = A.get(p)
        if a is None:
            fail("not added")
        else:
            sup = A[y]
            if "copy_of" in s:
                src = B[s["copy_of"]]
                if any(abs((a["hi"][i] - a["lo"][i]) - (src["hi"][i] - src["lo"][i])) > 1e-3 for i in range(3)):
                    fail("not the same size as its source")
                if a["part"] != src["part"] or a["material"] != src["material"]:
                    fail("not a copy of its source")
            elif a["part"] != s["part"]:
                fail(f"part {a['part']}")
            if abs(a["lo"][2] - sup["hi"][2]) > 0.002:
                fail("not on the support's top")
            if a["lo"][0] < sup["lo"][0] - 1e-3 or a["hi"][0] > sup["hi"][0] + 1e-3 or a["lo"][1] < sup["lo"][1] - 1e-3 or a["hi"][1] > sup["hi"][1] + 1e-3:
                fail("footprint not on the support's top")
            for q, r in A.items():
                if q != p and overlap3(a, r):
                    fail(f"overlaps {q}")
                    break
    elif cls == "remove":
        t = s["target"]
        gone = {t} | resting_on(B, t)
        addressed = gone
        for p in gone:
            if p in A:
                fail(f"{p} still there")
                break
    # Collateral: everything else unchanged, nothing else added or removed.
    for p, r in B.items():
        if p in addressed:
            continue
        if p not in A:
            fail(f"collateral: {p} removed")
            break
        if not same(r, A[p], tol):
            fail(f"collateral: {p} changed")
            break
    extra = set(A) - set(B) - new_ok - (addressed if cls == "replace" else set())
    if extra:
        fail(f"collateral: added {sorted(extra)[:2]}")
    return (not reason, "; ".join(reason[:2]))
