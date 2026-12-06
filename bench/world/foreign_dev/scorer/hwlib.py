"""Geometry + physical checks shared by gen_heldout.py and score_heldout.py.

Independent implementation (held-out red-team set). Plain Python 3 + numpy.

Conventions: metres, kilograms, Z up. Every geometric object is an oriented box
(cylinders are checked as their bounding box). An object record ("Obj") is a dict:

  path, parent, name, shape ('box' | 'cylinder' | 'group'),
  pos  : world-space centre of the geometry [x, y, z]
  rot  : unit quaternion [x, y, z, w]
  size : full extents in the object's local frame AFTER scale [sx, sy, sz]
  material, mass, attrs (dict)

attrs keys used by the checks (all optional):
  structural : bool  (floor slab, wall, ceiling, column: exempt from support)
  mounted_on : path  (supported by face contact with that object, e.g. shelf on panel)
  hangs_from : path  (supported from above, e.g. pendant lamp from ceiling)
"""
import math
import numpy as np

TOL_CONTACT = 0.002      # gap/penetration accepted as "touching" (m)
TOL_PEN = 0.001          # interpenetration deeper than this is a problem (m)
TOL_ROOM = 0.001


def quat_to_mat(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def quat_yaw(yaw):
    return [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz]


def quat_axis_angle(axis, ang):
    ax = np.asarray(axis, float)
    ax = ax / np.linalg.norm(ax)
    s = math.sin(ang / 2)
    return [ax[0] * s, ax[1] * s, ax[2] * s, math.cos(ang / 2)]


def corners(o):
    R = quat_to_mat(o['rot'])
    h = np.asarray(o['size'], float) / 2.0
    signs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float)
    return np.asarray(o['pos'], float) + (signs * h) @ R.T


def aabb(o):
    c = corners(o)
    return c.min(0), c.max(0)


def is_geom(o):
    return o.get('shape') in ('box', 'cylinder')


def up_axis(o):
    """World direction of the object's local +Z."""
    return quat_to_mat(o['rot'])[:, 2]


def obb_penetration(a, b):
    """Minimum overlap along the 15 SAT axes (>0 means interpenetration depth)."""
    Ra, Rb = quat_to_mat(a['rot']), quat_to_mat(b['rot'])
    ha, hb = np.asarray(a['size'], float) / 2, np.asarray(b['size'], float) / 2
    t = np.asarray(b['pos'], float) - np.asarray(a['pos'], float)
    axes = [Ra[:, i] for i in range(3)] + [Rb[:, i] for i in range(3)]
    for i in range(3):
        for j in range(3):
            c = np.cross(Ra[:, i], Rb[:, j])
            n = np.linalg.norm(c)
            if n > 1e-6:
                axes.append(c / n)
    best = 1e9
    for L in axes:
        ra = np.sum(ha * np.abs(Ra.T @ L))
        rb = np.sum(hb * np.abs(Rb.T @ L))
        ov = ra + rb - abs(t @ L)
        if ov < best:
            best = ov
            if best <= 0:
                return best
    return best


def axis_aligned(o, tol=1e-4):
    R = quat_to_mat(o['rot'])
    return np.all((np.abs(R) < tol) | (np.abs(np.abs(R) - 1) < tol))


def penetration(a, b, bb_a=None, bb_b=None):
    if bb_a is None:
        bb_a = aabb(a)
    if bb_b is None:
        bb_b = aabb(b)
    ov = np.minimum(bb_a[1], bb_b[1]) - np.maximum(bb_a[0], bb_b[0])
    m = float(ov.min())
    if m <= 0:
        return m
    if axis_aligned(a) and axis_aligned(b):
        return m
    return float(obb_penetration(a, b))


# ---------------------------------------------------------------- 2D polygons
def poly_area(p):
    if len(p) < 3:
        return 0.0
    x = np.array([q[0] for q in p])
    y = np.array([q[1] for q in p])
    return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def convex_hull(pts):
    pts = sorted(set((round(p[0], 7), round(p[1], 7)) for p in pts))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return lo[:-1] + hi[:-1]


def clip_convex(subject, clip):
    """Sutherland-Hodgman: intersection of two convex CCW polygons."""
    def inside(p, a, b):
        return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) >= -1e-12

    def inter(p1, p2, a, b):
        x1, y1 = p1
        x2, y2 = p2
        x3, y3 = a
        x4, y4 = b
        den = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
        if abs(den) < 1e-15:
            return p2
        t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / den
        return (x1 + t * (x2 - x1), y1 + t * (y2 - y1))
    out = list(subject)
    n = len(clip)
    for i in range(n):
        a, b = clip[i], clip[(i + 1) % n]
        inp = out
        out = []
        if not inp:
            break
        s = inp[-1]
        for e in inp:
            if inside(e, a, b):
                if not inside(s, a, b):
                    out.append(inter(s, e, a, b))
                out.append(e)
            elif inside(s, a, b):
                out.append(inter(s, e, a, b))
            s = e
    return out


def point_in_convex(pt, hull, margin=0.0):
    """Signed: True if pt inside hull shrunk by -margin (margin>0 tolerates outside)."""
    if len(hull) < 3:
        return False
    n = len(hull)
    for i in range(n):
        a, b = hull[i], hull[(i + 1) % n]
        ex, ey = b[0] - a[0], b[1] - a[1]
        L = math.hypot(ex, ey)
        if L < 1e-12:
            continue
        d = (ex * (pt[1] - a[1]) - ey * (pt[0] - a[0])) / L
        if d < -margin:
            return False
    return True


def dist_outside_convex(pt, hull):
    """Max signed distance of pt outside the hull edges (<=0 inside)."""
    n = len(hull)
    worst = -1e9
    for i in range(n):
        a, b = hull[i], hull[(i + 1) % n]
        ex, ey = b[0] - a[0], b[1] - a[1]
        L = math.hypot(ex, ey)
        if L < 1e-12:
            continue
        d = -(ex * (pt[1] - a[1]) - ey * (pt[0] - a[0])) / L
        worst = max(worst, d)
    return worst


def face_poly(o, which):
    """xy polygon (CCW hull) of the object's lowest ('bottom') or highest ('top') corners."""
    c = corners(o)
    z = c[:, 2]
    if which == 'bottom':
        sel = c[z <= z.min() + TOL_CONTACT]
    else:
        sel = c[z >= z.max() - TOL_CONTACT]
    return convex_hull([(p[0], p[1]) for p in sel])




# ================================================================ world records
def is_structural(r):
    return (r.get('props') or {}).get('category') == 'structure'


def load_world(doc):
    """Turn a forma.graph-export/1 document into (records, containers).

    records: path -> record for every non-library thing (part/use/body)
    containers: path -> node for place/group nodes (and other non-thing kinds)
    """
    nodes = doc['nodes']
    by = {n['path']: n for n in nodes}
    lib_prefixes = [n['path'] + '/' for n in nodes if n.get('library') and n['kind'] in ('place', 'group')]

    def is_lib(n):
        if n.get('library'):
            return True
        p = n['path'] + '/'
        return any(p.startswith(q) for q in lib_prefixes)
    recs, conts = {}, {}
    for n in nodes:
        if is_lib(n):
            continue
        k = n['kind']
        if k not in ('part', 'use', 'body'):
            conts[n['path']] = n
            continue
        bmin, bmax, mat = n.get('box_min'), n.get('box_max'), n.get('material')
        if k == 'use' and (bmin is None):
            p = by.get(n.get('part'))
            if p is None:
                print('warning: use %s has no part %r; skipped' % (n['path'], n.get('part')), file=__import__('sys').stderr)
                continue
            bmin, bmax = p['box_min'], p['box_max']
            if mat is None:
                mat = p.get('material')
        elif k == 'use' and mat is None and n.get('part') in by:
            mat = by[n['part']].get('material')
        recs[n['path']] = make_record(n, bmin, bmax, mat)
    return recs, conts


def make_record(n, bmin, bmax, mat):
    q = n.get('rotation_xyzw') or [0, 0, 0, 1]
    s = float(n.get('scale', 1.0))
    R = quat_to_mat(q)
    bmin = np.asarray(bmin, float)
    bmax = np.asarray(bmax, float)
    pos = np.asarray(n.get('position') or [0, 0, 0], float)
    centre = pos + R @ (s * (bmin + bmax) / 2)
    path = n['path']
    return {
        'path': path,
        'parent': path.rsplit('/', 1)[0] if '/' in path else '',
        'name': path.rsplit('/', 1)[-1],
        'kind': n['kind'],
        'shape': n.get('shape', 'box'),
        'pos': centre,
        'size': s * (bmax - bmin),
        'rot': list(q),
        'material': mat,
        'mass': n.get('mass_kg'),
        'role': n.get('role'),
        'props': n.get('props') or {},
    }


# ---------------------------------------------------------------- spatial index
class Grid:
    def __init__(self, recs, cell=2.0):
        self.cell = cell
        self.cells = {}
        self.bb = {}
        self.rec = {}
        for r in recs:
            self.insert(r)

    def _keys(self, lo, hi):
        c = self.cell
        i0, j0 = int(math.floor(lo[0] / c)), int(math.floor(lo[1] / c))
        i1, j1 = int(math.floor(hi[0] / c)), int(math.floor(hi[1] / c))
        if (i1 - i0 + 1) * (j1 - j0 + 1) > 200000:
            raise ValueError('object too large for grid: %s' % ((lo, hi),))
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                yield (i, j)

    def insert(self, r):
        lo, hi = aabb(r)
        p = r['path']
        self.bb[p] = (lo, hi)
        self.rec[p] = r
        for k in self._keys(lo, hi):
            self.cells.setdefault(k, {})[p] = r

    def remove(self, p):
        if p not in self.bb:
            return
        lo, hi = self.bb.pop(p)
        self.rec.pop(p)
        for k in self._keys(lo, hi):
            d = self.cells.get(k)
            if d is not None:
                d.pop(p, None)

    def query(self, lo, hi, pad=0.0):
        lo = np.asarray(lo, float) - pad
        hi = np.asarray(hi, float) + pad
        seen = {}
        for k in self._keys(lo, hi):
            for p, r in self.cells.get(k, {}).items():
                if p in seen:
                    continue
                blo, bhi = self.bb[p]
                if np.all(blo <= hi) and np.all(bhi >= lo):
                    seen[p] = r
        return list(seen.values())


# ---------------------------------------------------------------- physical checks
def room_of(path, rooms):
    p = path
    while True:
        if p in rooms:
            return p
        if '/' not in p:
            return None
        p = p.rsplit('/', 1)[0]


def support_info(o, grid):
    """(status, detail): ok | float | topple | fixed_ok | fixed_lost (detail: magnitude or supporters)."""
    pr = o.get('props') or {}
    anchor = pr.get('hangs_from') or pr.get('fixed_to')
    if anchor:
        b = grid.rec.get(anchor)
        if b is None:
            return 'fixed_lost', None
        pen = penetration(o, b, grid.bb[o['path']], grid.bb[anchor])
        if pen >= -TOL_CONTACT:
            return 'fixed_ok', [anchor]
        return 'fixed_lost', -pen
    lo, hi = grid.bb[o['path']]
    bottom = lo[2]
    cand = grid.query([lo[0], lo[1], bottom - TOL_CONTACT], [hi[0], hi[1], bottom + 0.5])
    foot = face_poly(o, 'bottom')
    contact_pts, supporters = [], []
    for b in cand:
        if b['path'] == o['path']:
            continue
        blo, bhi = grid.bb[b['path']]
        top = bhi[2]
        lim = bottom + (0.5 if is_structural(b) else TOL_CONTACT)
        if top < bottom - TOL_CONTACT or top > lim:
            continue
        if top > bottom + TOL_CONTACT and blo[2] > bottom:
            continue
        inter = clip_convex(foot, face_poly(b, 'top'))
        if poly_area(inter) > 1e-7:
            contact_pts.extend(inter)
            supporters.append(b['path'])
    if not supporters:
        below = grid.query([lo[0], lo[1], bottom - 5.0], [hi[0], hi[1], bottom])
        gaps = [bottom - grid.bb[b['path']][1][2] for b in below
                if b['path'] != o['path'] and grid.bb[b['path']][1][2] <= bottom + TOL_CONTACT]
        return 'float', (min(gaps) if gaps else None)
    hull = convex_hull(contact_pts)
    if len(hull) < 3:
        return 'topple', 0.0
    d = dist_outside_convex((o['pos'][0], o['pos'][1]), hull)
    if d > 0.0005:
        return 'topple', d
    return 'ok', supporters


def egress_free_width(eg, grid, skip=()):
    """Minimum over stations of the widest free span across the egress zone."""
    lo, hi = np.asarray(eg['zone'][0], float), np.asarray(eg['zone'][1], float)
    ax = 0 if eg['axis'] == 'x' else 1
    cx = 1 - ax
    objs = [r for r in grid.query(lo, hi, pad=-TOL_PEN)
            if not is_structural(r) and r['path'] not in skip]
    if not objs:
        return float(hi[cx] - lo[cx]), []
    worst, blockers = 1e9, set()
    n = max(2, int((hi[ax] - lo[ax]) / 0.05) + 1)
    for t in np.linspace(lo[ax], hi[ax], n):
        iv = []
        hit = []
        for r in objs:
            blo, bhi = grid.bb[r['path']]
            if blo[ax] <= t <= bhi[ax] and blo[2] < hi[2] and bhi[2] > lo[2]:
                iv.append((max(blo[cx], lo[cx]), min(bhi[cx], hi[cx])))
                hit.append(r['path'])
        if not iv:
            free = hi[cx] - lo[cx]
        else:
            iv.sort()
            free, cur = 0.0, lo[cx]
            for a, b in iv:
                free = max(free, a - cur)
                cur = max(cur, b)
            free = max(free, hi[cx] - cur)
        if free < worst:
            worst = free
        if free < eg['min_width'] - TOL_PEN:
            blockers.update(hit)
    return float(worst), sorted(blockers)


def reach_limit(path, ctx):
    rp = room_of(path, ctx['rooms'])
    if rp is None:
        return None, None
    rm = ctx['rooms'][rp]
    return rm.get('floor_z', 0.0), rm.get('reach_m', ctx.get('reach_m'))


def physical_problems(recs, ctx, only=None, grid=None):
    """Independent physical/rule checks.

    recs: path -> record (things). ctx: {'rooms': {path: {bounds, floor_z, ceiling_z, reach_m?}},
    'doors': [{'path', 'zone'}], 'egress': [{'path','zone','axis','min_width'}], 'reach_m'}.
    Returns list of (kind, path, other, magnitude):
      unsupported, unstable, interpenetration, out_of_room, door_blocked, egress_narrow, out_of_reach
    """
    if grid is None:
        grid = Grid(recs.values())
    rooms = ctx.get('rooms', {})
    probs = []
    subj = list(recs.values()) if only is None else [recs[p] for p in only if p in recs]
    pairs = set()
    for o in subj:
        p = o['path']
        st = is_structural(o)
        lo, hi = grid.bb[p]
        if not st:
            s, det = support_info(o, grid)
            if s in ('float', 'fixed_lost'):
                probs.append(('unsupported', p, None, det))
            elif s == 'topple':
                probs.append(('unstable', p, None, det))
        for b in grid.query(lo, hi, pad=-TOL_PEN):
            q = b['path']
            if q == p:
                continue
            key = (p, q) if p < q else (q, p)
            if key in pairs or (st and is_structural(b)):
                continue
            pen = penetration(o, b, (lo, hi), grid.bb[q])
            if pen > TOL_PEN:
                pairs.add(key)
                probs.append(('interpenetration', key[0], key[1], pen))
        if not st:
            rp = room_of(o['parent'], rooms)
            if rp:
                rm = rooms[rp]
                bx = rm['bounds']
                out = max(bx[0] - lo[0], bx[1] - lo[1], hi[0] - bx[2], hi[1] - bx[3],
                          rm.get('floor_z', 0.0) - 0.5 - lo[2], hi[2] - rm.get('ceiling_z', 1e9))
                if out > TOL_ROOM:
                    probs.append(('out_of_room', p, rp, out))
                if o.get('role') == 'dynamic':
                    fz, reach = reach_limit(o['parent'], ctx)
                    if reach is not None and lo[2] - fz > reach + TOL_ROOM:
                        probs.append(('out_of_reach', p, rp, lo[2] - fz - reach))
    onlyset = None if only is None else set(only)
    for d in ctx.get('doors', []):
        zlo, zhi = np.asarray(d['zone'][0]), np.asarray(d['zone'][1])
        for b in grid.query(zlo, zhi, pad=-TOL_PEN):
            if is_structural(b) or (onlyset is not None and b['path'] not in onlyset):
                continue
            blo, bhi = grid.bb[b['path']]
            ov = np.minimum(bhi, zhi) - np.maximum(blo, zlo)
            if ov.min() > TOL_PEN:
                probs.append(('door_blocked', b['path'], d['path'], float(ov.min())))
    for eg in ctx.get('egress', []):
        w, bl = egress_free_width(eg, grid)
        for b in bl:
            if onlyset is None or b in onlyset:
                probs.append(('egress_narrow', b, eg['path'], w))
    return probs


# ================================================================ state + predicates
class State:
    """A world state for predicate evaluation: records + grid + containers + ctx."""

    def __init__(self, recs, conts, ctx, grid=None):
        self.recs = recs
        self.conts = conts
        self.ctx = ctx
        self.grid = grid if grid is not None else Grid(recs.values())

    @classmethod
    def from_doc(cls, doc, ctx):
        recs, conts = load_world(doc)
        return cls(recs, conts, ctx)


def _bb(state, p):
    return state.grid.bb[p]


def _dist_point_box(pt, lo, hi):
    d = np.maximum(np.maximum(lo - pt, 0), pt - hi)
    return float(np.linalg.norm(d))


def resting_on(state, base, transitive=True):
    """Things whose support (transitively) includes `base`."""
    out = set()
    frontier = [base]
    while frontier:
        b = frontier.pop()
        lo, hi = state.grid.bb[b]
        for r in state.grid.query([lo[0], lo[1], hi[2] - TOL_CONTACT], [hi[0], hi[1], hi[2] + TOL_CONTACT]):
            p = r['path']
            if p == b or p in out or is_structural(r):
                continue
            st, sup = support_info(r, state.grid)
            if st in ('ok', 'fixed_ok') and b in sup:
                out.add(p)
                if transitive:
                    frontier.append(p)
    return out


def sorted_dims(r):
    lo, hi = aabb(r)
    return sorted((hi - lo).tolist())


def matches_clean(state, p, cr, tol, mass=False):
    r = state.recs.get(p)
    if r is None:
        return False
    lo, hi = state.grid.bb[p]
    clo, chi = aabb(cr)
    if np.max(np.abs(lo - clo)) > tol or np.max(np.abs(hi - chi)) > tol:
        return False
    if r.get('material') != cr.get('material'):
        return False
    if float(np.dot(up_axis(r), up_axis(cr))) < math.cos(math.radians(10)):
        return False
    if mass and cr.get('mass') and r.get('mass'):
        if abs(r['mass'] - cr['mass']) > 0.05 * cr['mass']:
            return False
    return True


def evaluate(pred, state, clean):
    """Evaluate an acceptance predicate (dict) on `state`; `clean` is the clean State."""
    k, v = next(iter(pred.items())) if len(pred) == 1 else (None, None)
    if 'all' in pred:
        return all(evaluate(q, state, clean) for q in pred['all'])
    if 'any' in pred:
        return any(evaluate(q, state, clean) for q in pred['any'])
    if 'not' in pred:
        return not evaluate(pred['not'], state, clean)
    tol = pred.get('tol', 0.01)
    if 'restored' in pred:
        for p in pred['restored']:
            cr = clean.recs.get(p)
            if cr is None:
                if p in state.recs:
                    return False
                continue
            if not matches_clean(state, p, cr, tol, mass=True):
                return False
        return True
    if 'exists' in pred:
        return pred['exists'] in state.recs
    if 'absent' in pred:
        p = pred['absent']
        return p not in state.recs and not any(q.startswith(p + '/') for q in state.recs)
    if 'rests' in pred:
        p = pred['rests']
        if p not in state.recs:
            return False
        st, _ = support_info(state.recs[p], state.grid)
        return st in ('ok', 'fixed_ok')
    if 'no_overlap' in pred:
        p = pred['no_overlap']
        if p not in state.recs:
            return False
        lim = pred.get('tol', 0.002)
        lo, hi = state.grid.bb[p]
        o = state.recs[p]
        others = pred.get('with')
        for b in state.grid.query(lo, hi, pad=-lim):
            if b['path'] == p or (others and b['path'] not in others):
                continue
            if penetration(o, b, (lo, hi), state.grid.bb[b['path']]) > lim:
                return False
        return True
    if 'in_room' in pred:
        p = pred['in_room']
        if p not in state.recs:
            return False
        rm = state.ctx['rooms'][pred['room']]
        bx = rm['bounds']
        lo, hi = state.grid.bb[p]
        t = 0.002
        return lo[0] >= bx[0] - t and lo[1] >= bx[1] - t and hi[0] <= bx[2] + t and hi[1] <= bx[3] + t
    if 'zone_clear' in pred:
        zlo, zhi = np.asarray(pred['zone_clear'][0]), np.asarray(pred['zone_clear'][1])
        for p in pred['of']:
            if p not in state.recs:
                continue
            lo, hi = state.grid.bb[p]
            if (np.minimum(hi, zhi) - np.maximum(lo, zlo)).min() > 0.002:
                return False
        return True
    if 'below_reach' in pred:
        p = pred['below_reach']
        if p not in state.recs:
            return False
        lo, _ = state.grid.bb[p]
        return lo[2] - pred['floor_z'] <= pred['reach_m'] + 0.002
    if 'one_of' in pred:
        cr = clean.recs[pred['like']]
        there = [p for p in pred['one_of'] if p in state.recs]
        return len(there) == 1 and matches_clean(state, there[0], cr, tol)
    if 'filled' in pred:
        cr = clean.recs[pred['filled']]
        pre = pred['in'] + '/'
        lo, hi = aabb(cr)
        for r in state.grid.query(lo, hi, pad=tol):
            if r['path'].startswith(pre) and matches_clean(state, r['path'], cr, tol, mass=pred.get('mass', False)):
                return True
        return False
    if 'present_like' in pred:
        cr = clean.recs[pred['present_like']]
        pre = pred['in'] + '/'
        want = sorted_dims(cr)
        for p, r in state.recs.items():
            if not p.startswith(pre) or r.get('material') != cr.get('material'):
                continue
            d = sorted_dims(r)
            if max(abs(a - b) / max(b, 1e-6) for a, b in zip(d, want)) > 0.02:
                continue
            st, _ = support_info(r, state.grid)
            if st not in ('ok', 'fixed_ok'):
                continue
            if evaluate({'in_room': p, 'room': pred['room']}, state, clean):
                return True
        return False
    if 'size_like' in pred:
        p = pred['size_like']
        if p not in state.recs:
            return False
        cr = clean.recs[pred.get('ref', p)]
        a, b = sorted_dims(state.recs[p]), sorted_dims(cr)
        return max(abs(x - y) / max(y, 1e-6) for x, y in zip(a, b)) <= pred.get('rel', 0.01)
    if 'material_is' in pred:
        p = pred['material_is']
        return p in state.recs and state.recs[p].get('material') == pred['material']
    if 'mass_ok' in pred:
        p = pred['mass_ok']
        if p not in state.recs or state.recs[p].get('mass') is None:
            return False
        return abs(state.recs[p]['mass'] - pred['mass']) <= pred.get('rel', 0.05) * pred['mass']
    if 'upright' in pred:
        p = pred['upright']
        if p not in state.recs:
            return False
        return float(up_axis(state.recs[p])[2]) >= math.cos(math.radians(pred.get('tol_deg', 10)))
    if 'mirror' in pred:
        p, q = pred['mirror'], pred['partner']
        if p not in state.recs or q not in state.recs:
            return False
        a, c = (0 if pred['axis'] == 'x' else 1), pred['c']
        pp, qq = np.array(state.recs[p]['pos']), np.array(state.recs[q]['pos'])
        img = qq.copy()
        img[a] = 2 * c - qq[a]
        if np.linalg.norm(pp - img) > tol:
            return False
        Rp, Rq = quat_to_mat(state.recs[p]['rot']), quat_to_mat(state.recs[q]['rot'])
        M = np.eye(3)
        M[a, a] = -1
        Rm = M @ Rq
        # compare the horizontal axes up to box symmetry: angle of local x axes mod 180
        ang = []
        for i in range(2):
            u, v = Rp[:, i], Rm[:, i]
            ang.append(abs(float(np.dot(u, v))))
        return min(ang) >= math.cos(math.radians(pred.get('yaw_tol_deg', 5)))
    if 'faces' in pred:
        s, b = pred['faces'], pred['back']
        if s not in state.recs or b not in state.recs:
            return False
        sp, bp = np.array(state.recs[s]['pos'][:2]), np.array(state.recs[b]['pos'][:2])
        t = np.array(pred['target'])
        f = sp - bp
        g = t - sp
        if np.linalg.norm(f) < 1e-6 or np.linalg.norm(g) < 1e-6:
            return False
        return float(f @ g / np.linalg.norm(f) / np.linalg.norm(g)) >= math.cos(math.radians(pred.get('tol_deg', 45)))
    if 'load_ok' in pred:
        b = pred['load_ok']
        if b not in state.recs:
            return False
        load = sum(state.recs[p].get('mass') or 0.0 for p in resting_on(state, b))
        return load <= pred['capacity_kg'] + 1e-6
    if 'top_load_ok' in pred:
        b = pred['top_load_ok']
        if b not in state.recs:
            return False
        load = sum(state.recs[p].get('mass') or 0.0 for p in resting_on(state, b))
        return load <= pred['max_kg'] + 1e-6
    if 'egress_ok' in pred:
        eg = pred['egress_ok']
        w, _ = egress_free_width(eg, state.grid)
        return w >= eg['min_width'] - 0.002
    if 'attached' in pred:
        p = pred['attached']
        if p not in state.recs:
            return False
        r = state.recs[p]
        R = quat_to_mat(r['rot'])
        i = int(np.argmax(r['size']))
        e1 = np.asarray(r['pos']) + R[:, i] * r['size'][i] / 2
        e2 = np.asarray(r['pos']) - R[:, i] * r['size'][i] / 2
        a, b = pred['to']
        if a not in state.recs or b not in state.recs:
            return False
        A, B = state.grid.bb[a], state.grid.bb[b]
        t = pred.get('tol', 0.03)
        ok1 = _dist_point_box(e1, *A) <= t and _dist_point_box(e2, *B) <= t
        ok2 = _dist_point_box(e2, *A) <= t and _dist_point_box(e1, *B) <= t
        return ok1 or ok2
    raise ValueError('unknown predicate %r' % (pred,))
