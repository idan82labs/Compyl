// Two-level software traversal (src/accel/tlas.rs): a TLAS over instance bounds, rays moved
// into instance space (o' = M⁻¹o, d' = L⁻¹d, t unchanged), one BLAS per unique mesh; ties on
// t go to the lower (instance id, local primitive id), as on the CPU.
@group(0) @binding(6) var<storage, read> tlas: array<Node>;
const STACK: u32 = 64u;
fn safe_inv(d: vec3f) -> vec3f {
    let e = 1e-9;
    let dd = select(d, select(vec3f(-e), vec3f(e), d >= vec3f(0.0)), abs(d) < vec3f(e));
    return 1.0 / dd;
}
fn ray_aabb(o: vec3f, inv: vec3f, bmin: vec3f, bmax: vec3f, tmax: f32) -> f32 {
    let t1 = (bmin - o) * inv;
    let t2 = (bmax - o) * inv;
    let tn3 = min(t1, t2);
    let tf3 = max(t1, t2);
    let tn = max(max(max(tn3.x, tn3.y), tn3.z), 0.0);
    let tf = min(min(min(tf3.x, tf3.y), tf3.z), tmax);
    return select(BIG, tn, tn <= tf);
}
fn tri_hit_rec(tr: Tri, o: vec3f, d: vec3f) -> vec3f {
    let miss = vec3f(BIG, 0.0, 0.0);
    let h = cross(d, tr.e2);
    let det = dot(tr.e1, h);
    if (abs(det) < 1e-12) { return miss; }
    let inv = 1.0 / det;
    let s = o - tr.v0;
    let u = dot(s, h) * inv;
    if (u < 0.0 || u > 1.0) { return miss; }
    let q = cross(s, tr.e1);
    let v = dot(d, q) * inv;
    if (v < 0.0 || u + v > 1.0) { return miss; }
    let t = dot(tr.e2, q) * inv;
    if (t > T_MIN) { return vec3f(t, u, v); }
    return miss;
}
fn traverse(o: vec3f, d: vec3f, tmax: f32, anyhit: bool) -> Hit {
    var best = Hit(tmax, NO_HIT, 0.0, 0.0, NO_HIT);
    var best_id = NO_HIT;
    var best_prim = NO_HIT;
    if (P.n_tris == 0u) { return best; }
    let inv = safe_inv(d);
    if (ray_aabb(o, inv, tlas[0].bmin, tlas[0].bmax, tmax) == BIG) { return best; }
    var stack: array<u32, STACK>;
    var bstack: array<u32, STACK>;
    var sp = 0u;
    var ni = 0u;
    loop {
        let n = tlas[ni];
        if (n.count > 0u) {
            for (var k = n.left_first; k < n.left_first + n.count; k++) {
                let r = insts[k];
                var lo = o;
                var ld = d;
                var linv = inv;
                if ((r.flags & INST_IDENTITY) == 0u) {
                    lo = xf_point(r.r0, r.r1, r.r2, o);
                    ld = xf_vec(r.r0, r.r1, r.r2, d);
                    linv = safe_inv(ld);
                }
                let bo = imeta[0] + 4u * r.blas;
                let noff = imeta[bo];
                let toff = imeta[bo + 1u];
                let ch = imeta[bo + 2u];
                if (ray_aabb(lo, linv, nodes[noff].bmin, nodes[noff].bmax, cull(best.t)) == BIG) { continue; }
                var bsp = 0u;
                var bni = 0u;
                loop {
                    let bn = nodes[noff + bni];
                    if (bn.count > 0u) {
                        for (var i = bn.left_first; i < bn.left_first + bn.count; i++) {
                            let tr = tri_at(ch, toff + i);
                            let hr = tri_hit_rec(tr, lo, ld);
                            let prim = tr.flags & ~SMOOTH_BIT;
                            let tie = hr.x == best.t && hr.x < tmax
                                && (r.id < best_id || (r.id == best_id && prim < best_prim));
                            if (hr.x < best.t || tie) {
                                best = Hit(hr.x, i, hr.y, hr.z, k);
                                best_id = r.id;
                                best_prim = prim;
                                if (anyhit) { return best; }
                            }
                        }
                        if (bsp == 0u) { break; }
                        bsp -= 1u;
                        bni = bstack[bsp];
                        continue;
                    }
                    var a = bn.left_first;
                    var b = bn.left_first + 1u;
                    var d1 = ray_aabb(lo, linv, nodes[noff + a].bmin, nodes[noff + a].bmax, cull(best.t));
                    var d2 = ray_aabb(lo, linv, nodes[noff + b].bmin, nodes[noff + b].bmax, cull(best.t));
                    if (d1 > d2) { let tt = d1; d1 = d2; d2 = tt; let ta = a; a = b; b = ta; }
                    if (d1 == BIG) {
                        if (bsp == 0u) { break; }
                        bsp -= 1u;
                        bni = bstack[bsp];
                    } else {
                        bni = a;
                        if (d2 != BIG && bsp < STACK) { bstack[bsp] = b; bsp += 1u; }
                    }
                }
            }
            if (sp == 0u) { break; }
            sp -= 1u;
            ni = stack[sp];
            continue;
        }
        var a = n.left_first;
        var b = n.left_first + 1u;
        var d1 = ray_aabb(o, inv, tlas[a].bmin, tlas[a].bmax, cull(best.t));
        var d2 = ray_aabb(o, inv, tlas[b].bmin, tlas[b].bmax, cull(best.t));
        if (d1 > d2) { let tt = d1; d1 = d2; d2 = tt; let ta = a; a = b; b = ta; }
        if (d1 == BIG) {
            if (sp == 0u) { break; }
            sp -= 1u;
            ni = stack[sp];
        } else {
            ni = a;
            if (d2 != BIG && sp < STACK) { stack[sp] = b; sp += 1u; }
        }
    }
    return best;
}
fn trace_closest(o: vec3f, d: vec3f, tmax: f32) -> Hit { return traverse(o, d, tmax, false); }
fn trace_any(o: vec3f, d: vec3f, tmax: f32) -> bool { return traverse(o, d, tmax, true).tri != NO_HIT; }
