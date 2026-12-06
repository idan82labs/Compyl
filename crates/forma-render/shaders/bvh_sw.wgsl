// Software BVH2 traversal: runs on every compute-capable adapter (Vulkan, Metal, DX12, GL).
// Same algorithm as src/accel/trace.rs: 64-entry stack, near child first, primitive-id
// tie-break on equal distances.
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
fn tri_hit(i: u32, o: vec3f, d: vec3f) -> vec3f {
    let v0 = tris[i].v0;
    let e1 = tris[i].e1;
    let e2 = tris[i].e2;
    let miss = vec3f(BIG, 0.0, 0.0);
    let h = cross(d, e2);
    let det = dot(e1, h);
    if (abs(det) < 1e-12) { return miss; }
    let inv = 1.0 / det;
    let s = o - v0;
    let u = dot(s, h) * inv;
    if (u < 0.0 || u > 1.0) { return miss; }
    let q = cross(s, e1);
    let v = dot(d, q) * inv;
    if (v < 0.0 || u + v > 1.0) { return miss; }
    let t = dot(e2, q) * inv;
    if (t > T_MIN) { return vec3f(t, u, v); }
    return miss;
}
fn traverse(o: vec3f, d: vec3f, tmax: f32, anyhit: bool) -> Hit {
    let inv = safe_inv(d);
    var best = Hit(tmax, NO_HIT, 0.0, 0.0, NO_HIT);
    var best_prim = NO_HIT;
    if (P.n_tris == 0u || ray_aabb(o, inv, nodes[0].bmin, nodes[0].bmax, tmax) == BIG) { return best; }
    var stack: array<u32, STACK>;
    var sp = 0u;
    var ni = 0u;
    loop {
        let n = nodes[ni];
        if (n.count > 0u) {
            for (var i = n.left_first; i < n.left_first + n.count; i++) {
                let r = tri_hit(i, o, d);
                let prim = tris[i].flags & ~SMOOTH_BIT;
                if (r.x < best.t || (r.x == best.t && r.x < tmax && prim < best_prim)) {
                    best = Hit(r.x, i, r.y, r.z, NO_HIT);
                    best_prim = prim;
                    if (anyhit) { return best; }
                }
            }
            if (sp == 0u) { break; }
            sp -= 1u;
            ni = stack[sp];
            continue;
        }
        var a = n.left_first;
        var b = n.left_first + 1u;
        var d1 = ray_aabb(o, inv, nodes[a].bmin, nodes[a].bmax, cull(best.t));
        var d2 = ray_aabb(o, inv, nodes[b].bmin, nodes[b].bmax, cull(best.t));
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
fn hit_tri(h: Hit) -> Tri { return tris[h.tri]; }
fn light_tri(i: u32) -> Tri { return tris[i]; }
