#!/usr/bin/env python3
"""Independent scorer for the held-out worlds.

  score_heldout.py --clean C --truth T (--result R | --edits E [--world W]) --claims L [--json OUT]

R: the world after the agent's edits (forma.graph-export/1). Alternatively E: a
forma.graph-edits/1 list applied to the defective world W (default: the truth's world).
L: the agent's final list, one "<kind> <path>" per line (extra words after the path ignored).
"""
import argparse
import copy
import json
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hwlib as H  # noqa: E402

# lenient kind-name matching: a claim's kind text matches a defect kind if any keyword
# of that kind occurs in the normalised claim text (lower case, non-alphanumerics -> space)
KIND_WORDS = {
    'floating': ['float', 'hover', 'unsupported', 'not supported', 'no support', 'levitat', 'hang', 'off edge',
                 'off the edge', 'mid air', 'in air', 'airborne', 'gap below', 'support'],
    'topple': ['topple', 'tip', 'unstable', 'instab', 'off centre', 'off center', 'off_cent', 'overhang', 'balance',
               'stability', 'would fall', 'cantilever', 'centre of mass', 'center of mass', 'com '],
    'overlap': ['overlap', 'intersect', 'interpenetrat', 'penetrat', 'collision', 'collide', 'clip', 'pass through',
                'passes through', 'clash', 'embed'],
    'door_blocked': ['door', 'blocked', 'obstruct', 'clearance', 'entrance'],
    'left_room': ['left room', 'left the room', 'leaves room', 'outside', 'out of room', 'out of its room', 'escap',
                  'out of bounds', 'misplaced', 'wrong room', 'room', 'bounds', 'containment'],
    'out_of_reach': ['reach', 'too high', 'height', 'unreachable', 'high'],
    'duplicate': ['duplicate', 'dup', 'double', 'copy', 'coincident', 'twin', 'clone', 'same place'],
    'set_mismatch': ['size', 'scale', 'material', 'mismatch', 'odd one', 'outlier', 'inconsistent', 'peer', 'differs',
                     'wrong dim', 'dimension'],
    'pattern_gap': ['gap', 'missing', 'pattern', 'row', 'spacing', 'hole', 'absent'],
    'mirror_asymmetry': ['mirror', 'symmetr', 'asymmetr'],
    'upside_down': ['upside', 'inverted', 'invert', 'flipped', 'flip', 'orientation', 'rotat', 'overturn', 'tilt', 'wrong way up'],
    'on_side': ['on its side', 'on side', 'side', 'lying', 'fallen', 'knocked over', 'tipped over', 'toppled over',
                'orientation', 'rotat', 'tilt', 'not upright', 'upright'],
    'facing_away': ['facing', 'faces', 'orientation', 'rotat', 'backward', 'turned', 'direction', 'away', 'yaw'],
    'too_big_for_door': ['door', 'fit', 'too big', 'too large', 'oversize', 'cannot pass', 'access', 'egress'],
    'overloaded_shelf': ['overload', 'capacity', 'load', 'weight', 'too heavy'],
    'heavy_on_fragile': ['fragile', 'crush', 'heavy on', 'load', 'stack order', 'stacking', 'max top', 'weight'],
    'egress_narrow': ['egress', 'escape', 'corridor', 'route', 'aisle', 'width', 'narrow', 'clearance', 'block',
                      'obstruct', 'fire exit', 'exit'],
    'embedded': ['embed', 'sunk', 'sink', 'below floor', 'into wall', 'in wall', 'into floor', 'overlap', 'intersect',
                 'penetrat', 'clip', 'buried', 'collision'],
    'wrong_room_type': ['room type', 'wrong room', 'belong', 'misplaced', 'swapped', 'swap', 'out of place', 'room',
                        'does not belong', 'inappropriate', 'location'],
    'wrong_units': ['unit', 'mm', 'millimet', 'centimet', 'cm', 'scale', 'size', 'tiny', 'too small', 'dimension'],
    'dangling_connector': ['dangl', 'disconnect', 'detach', 'unattach', 'not attached', 'not connected', 'cable', 'hose',
                           'lead', 'connect', 'loose', 'unplug', 'attach'],
    'mass_implausible': ['mass', 'weight', 'density', 'kg', 'heavy', 'light'],
}


def norm_kind(s):
    return ' ' + re.sub(r'[^a-z0-9]+', ' ', s.lower()).strip() + ' '


def kind_matches(claim_kind, kind):
    t = norm_kind(claim_kind)
    tt = t.replace(' ', '')
    for wd in KIND_WORDS[kind]:
        w2 = wd.strip()
        if (' ' + w2) in t or w2.replace(' ', '') in tt:
            return True
    return False


def parse_claims(text, known):
    out = []
    for raw in text.splitlines():
        line = raw.strip().lstrip('-*').strip()
        if not line or line.startswith('#'):
            continue
        toks = line.split()
        pi = None
        for i, t in enumerate(toks):
            tc = t.strip('`"\',;:()[]').lstrip('/')
            if tc in known:
                pi = i
                path = tc
                break
        if pi is None:
            for i, t in enumerate(toks):
                if '/' in t:
                    pi = i
                    path = t.strip('`"\',;:()[]').lstrip('/')
                    break
        if pi is None:
            out.append({'line': raw, 'kind': line, 'path': None})
            continue
        out.append({'line': raw, 'kind': ' '.join(toks[:pi]) or ' '.join(toks[pi + 1:pi + 3]), 'path': path})
    return out


def apply_edits(doc, edits):
    doc = copy.deepcopy(doc)
    nodes = doc['nodes']
    idx = {n['path']: i for i, n in enumerate(nodes)}
    for e in edits:
        p = e['path'].lstrip('/')
        if e.get('drop'):
            keep = [n for n in nodes if not (n['path'] == p or n['path'].startswith(p + '/'))]
            nodes[:] = keep
            idx = {n['path']: i for i, n in enumerate(nodes)}
            continue
        if p not in idx:
            like = e.get('like')
            if like is None or like.lstrip('/') not in idx:
                raise ValueError('edit creates %s without a valid like' % p)
            n = copy.deepcopy(nodes[idx[like.lstrip('/')]])
            n['path'] = p
            nodes.append(n)
            idx[p] = len(nodes) - 1
        n = nodes[idx[p]]
        for f in ('position', 'rotation_xyzw', 'scale', 'material', 'role'):
            if f in e:
                n[f] = e[f]
    return doc


def changed(a, b, tol=0.0005):
    """Did a thing change between records a (reference) and b?"""
    if a is None or b is None:
        return a is not b
    la, ha = H.aabb(a)
    lb, hb = H.aabb(b)
    if np.max(np.abs(la - lb)) > tol or np.max(np.abs(ha - hb)) > tol:
        return True
    Ra, Rb = H.quat_to_mat(a['rot']), H.quat_to_mat(b['rot'])
    if np.max(np.abs(Ra - Rb)) > 2e-3:
        # tolerate rotations that map the box onto itself (e.g. 180 deg yaw of a box)
        if not (abs(float(Ra[:, 2] @ Rb[:, 2])) > 0.9999 and np.allclose(np.abs(Ra.T @ Rb), np.round(np.abs(Ra.T @ Rb)), atol=2e-3)
                and float(Ra[:, 2] @ Rb[:, 2]) > 0):
            return True
    # a result that does not carry material/mass (e.g. a re-export) counts as unchanged there
    if b.get('material') is not None and a.get('material') != b.get('material'):
        return True
    if a.get('mass') and b.get('mass') is not None and abs(a['mass'] - b['mass']) > 1e-6 * max(1.0, a['mass']):
        return True
    return False


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--clean', required=True)
    ap.add_argument('--truth', required=True)
    ap.add_argument('--result')
    ap.add_argument('--edits')
    ap.add_argument('--world')
    ap.add_argument('--claims', required=True)
    ap.add_argument('--json')
    ap.add_argument('--quiet', action='store_true')
    a = ap.parse_args(argv)
    truth = json.load(open(a.truth))
    tdir = os.path.dirname(os.path.abspath(a.truth))
    world_path = a.world or os.path.join(tdir, truth['world'])
    clean_doc = json.load(open(a.clean))
    world_doc = json.load(open(world_path))
    if a.result:
        res_doc = json.load(open(a.result))
    elif a.edits:
        res_doc = apply_edits(world_doc, json.load(open(a.edits)))
    else:
        ap.error('need --result or --edits')
    ctx = truth['ctx']
    clean = H.State.from_doc(clean_doc, ctx)
    world = H.State.from_doc(world_doc, ctx)
    res = H.State.from_doc(res_doc, ctx)
    defects = truth['defects']
    decoys = truth['decoys']
    known = set(clean.recs) | set(world.recs) | set(res.recs) | set(world.conts) | set(clean.conts)

    # ---------------------------------------------------------------- detection
    claims = parse_claims(open(a.claims).read(), known)
    det = {d['id']: False for d in defects}
    claim_res = []
    decoy_paths = {}
    for dc in decoys:
        for p in dc['paths']:
            decoy_paths[p] = dc['kind']
        if dc.get('cont'):
            decoy_paths[dc['cont']] = dc['kind']
    for c in claims:
        hit, pathonly = None, None
        if c['path']:
            for d in defects:
                paths = set(d['claim_paths'])
                if d.get('row_container'):
                    paths.add(d['row_container'])
                if c['path'] in paths or any(c['path'] == q.rsplit('/', 1)[0] and d['kind'] in ('facing_away',) for q in paths):
                    if kind_matches(c['kind'], d['kind']):
                        hit = d
                        break
                    pathonly = d
        if hit:
            det[hit['id']] = True
            claim_res.append(('TP', hit['id'], c['line']))
        elif c['path'] in decoy_paths:
            claim_res.append(('DECOY', decoy_paths[c['path']], c['line']))
        elif pathonly:
            claim_res.append(('KIND_MISMATCH', pathonly['id'], c['line']))
        else:
            claim_res.append(('FP', None, c['line']))
    n_claims = len(claims)
    tp_claims = sum(1 for r in claim_res if r[0] == 'TP')

    # ---------------------------------------------------------------- fixes
    fixed = {}
    for d in defects:
        if d.get('accept') is None:
            fixed[d['id']] = None
            continue
        try:
            fixed[d['id']] = bool(H.evaluate(d['accept'], res, clean))
        except Exception as e:  # pragma: no cover
            fixed[d['id']] = False
            print('predicate error', d['id'], e, file=sys.stderr)

    # ---------------------------------------------------------------- collateral
    allowed = set()
    new_ok_conts = set()
    for d in defects:
        allowed |= set(d['allowed_to_change'])
        allowed |= set(d['claim_paths'])

        def walk(pred):
            if isinstance(pred, dict):
                for k_, v_ in pred.items():
                    if k_ in ('in',) and isinstance(v_, str):
                        new_ok_conts.add(v_)
                    walk(v_)
            elif isinstance(pred, list):
                for v_ in pred:
                    walk(v_)
        walk(d.get('accept'))
    deleted_subjects = []
    collateral = []
    dpaths = set(p for dc in decoys for p in dc['paths'])
    for p in sorted(set(clean.recs) | set(res.recs)):
        cr, rr = clean.recs.get(p), res.recs.get(p)
        if not changed(cr, rr):
            continue
        if p in allowed or p in dpaths:
            continue
        if cr is None and any(p.startswith(c + '/') for c in new_ok_conts):
            continue
        if cr is None and p in world.recs:
            continue
        collateral.append(p)
    for d in defects:
        if d['kind'] in ('duplicate', 'too_big_for_door', 'wrong_room_type', 'pattern_gap', 'overloaded_shelf'):
            continue
        if d['subject'] in world.recs and d['subject'] not in res.recs:
            deleted_subjects.append(d['id'])

    # ---------------------------------------------------------------- decoys
    decoy_fixed = []
    for dc in decoys:
        ch = [p for p in dc['paths'] if changed(clean.recs.get(p), res.recs.get(p))]
        if dc.get('cont'):
            ch += [p for p in res.recs if p.startswith(dc['cont'] + '/') and p not in clean.recs]
        if ch:
            decoy_fixed.append({'kind': dc['kind'], 'changed': ch})

    # ---------------------------------------------------------------- new problems
    touched = [p for p in sorted(set(world.recs) | set(res.recs)) if changed(world.recs.get(p), res.recs.get(p))]
    region = set()
    for p in touched:
        for st in (world, res):
            if p in st.recs:
                lo, hi = st.grid.bb[p]
                region |= {r['path'] for r in res.grid.query(lo, hi, pad=0.5)}
    region |= {p for p in touched if p in res.recs}
    reg_w = [p for p in region if p in world.recs] + [p for p in touched if p in world.recs]
    before = set()
    for pr in H.physical_problems(world.recs, ctx, only=sorted(set(reg_w)), grid=world.grid):
        before.add((pr[0], pr[1], pr[2]))
    after = H.physical_problems(res.recs, ctx, only=sorted(region), grid=res.grid)
    newp = [pr for pr in after if (pr[0], pr[1], pr[2]) not in before
            and (pr[0], pr[2], pr[1]) not in before]

    # ---------------------------------------------------------------- report
    kinds = sorted(set(d['kind'] for d in defects))
    per = {}
    for k_ in kinds:
        ds = [d for d in defects if d['kind'] == k_]
        per[k_] = {'n': len(ds), 'detected': sum(det[d['id']] for d in ds),
                   'fixed': sum(1 for d in ds if fixed[d['id']]),
                   'fixable': sum(1 for d in ds if fixed[d['id']] is not None)}
    nd = len(defects)
    recall = (sum(det.values()) / nd) if nd else None
    precision = (tp_claims / n_claims) if n_claims else None
    nfix = sum(1 for v in fixed.values() if v)
    nfixable = sum(1 for v in fixed.values() if v is not None)
    report = {
        'world': truth['world'], 'defects': nd, 'claims': n_claims, 'recall': recall, 'precision': precision,
        'claims_tp': tp_claims, 'claims_fp': sum(1 for r in claim_res if r[0] == 'FP'),
        'claims_kind_mismatch': sum(1 for r in claim_res if r[0] == 'KIND_MISMATCH'),
        'claims_on_decoys': sum(1 for r in claim_res if r[0] == 'DECOY'),
        'fixed': nfix, 'fixable': nfixable, 'per_kind': per,
        'per_defect': [{'id': d['id'], 'kind': d['kind'], 'subject': d['subject'], 'detected': det[d['id']],
                        'fixed': fixed[d['id']]} for d in defects],
        'collateral': len(collateral), 'collateral_paths': collateral[:50],
        'silenced_by_deletion': deleted_subjects,
        'decoys': len(decoys), 'decoys_changed': len(decoy_fixed), 'decoys_changed_detail': decoy_fixed,
        'new_problems': len(newp), 'new_problems_detail': [[str(x) for x in pr] for pr in newp[:30]],
        'claims_detail': claim_res,
    }
    fmt = lambda v: 'n/a' if v is None else '%.2f' % v  # noqa: E731
    summary = ('SUMMARY %s defects=%d recall=%s precision=%s fixed=%d/%d collateral=%d deleted=%d '
               'decoys_changed=%d/%d decoys_flagged=%d new_problems=%d claims=%d fp=%d kind_mismatch=%d'
               % (truth['world'], nd, fmt(recall), fmt(precision), nfix, nfixable, len(collateral),
                  len(deleted_subjects), len(decoy_fixed), len(decoys), report['claims_on_decoys'], len(newp),
                  n_claims, report['claims_fp'], report['claims_kind_mismatch']))
    report['summary'] = summary
    if not a.quiet:
        print('%-20s %3s %8s %6s' % ('kind', 'n', 'detected', 'fixed'))
        for k_ in kinds:
            v = per[k_]
            print('%-20s %3d %8d %6d' % (k_, v['n'], v['detected'], v['fixed']))
        if collateral:
            print('collateral:', ', '.join(collateral[:10]) + (' ...' if len(collateral) > 10 else ''))
        if decoy_fixed:
            print('decoys changed:', decoy_fixed)
        if newp:
            print('new problems:', newp[:5])
    print(summary)
    if a.json:
        with open(a.json, 'w') as f:
            json.dump(report, f, indent=1, default=str)
    return report


if __name__ == '__main__':
    main()
