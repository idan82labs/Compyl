// Software BVH2 traversal (works on any compute-capable adapter). Short fixed stack.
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
    let tn = max(max(tn3.x, tn3.y), max(tn3.z, 0.0));
    let tf = min(min(tf3.x, tf3.y), min(tf3.z, tmax));
    return select(BIG, tn, tn <= tf);
}
fn tri_hit(tr: Tri, o: vec3f, d: vec3f, tmax: f32) -> f32 {
    let h = cross(d, tr.e2);
    let det = dot(tr.e1, h);
    if (abs(det) < 1e-12) { return BIG; }
    let inv = 1.0 / det;
    let s = o - tr.v0;
    let u = dot(s, h) * inv;
    if (u < 0.0 || u > 1.0) { return BIG; }
    let q = cross(s, tr.e1);
    let v = dot(d, q) * inv;
    if (v < 0.0 || u + v > 1.0) { return BIG; }
    let t = dot(tr.e2, q) * inv;
    return select(BIG, t, t > 1e-4 && t < tmax);
}
fn traverse(o: vec3f, d: vec3f, tmax: f32, anyhit: bool) -> Hit {
    let inv = safe_inv(d);
    var stack: array<u32, 32>;
    var sp = 0u;
    var best = Hit(tmax, NO_HIT);
    if (ray_aabb(o, inv, nodes[0].bmin, nodes[0].bmax, tmax) == BIG) { return best; }
    var ni = 0u;
    loop {
        let n = nodes[ni];
        if (n.count > 0u) {
            for (var i = n.left_first; i < n.left_first + n.count; i++) {
                let t = tri_hit(tris[i], o, d, best.t);
                if (t < best.t) {
                    best = Hit(t, i);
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
        var d1 = ray_aabb(o, inv, nodes[a].bmin, nodes[a].bmax, best.t);
        var d2 = ray_aabb(o, inv, nodes[b].bmin, nodes[b].bmax, best.t);
        if (d1 > d2) { let tt = d1; d1 = d2; d2 = tt; let ta = a; a = b; b = ta; }
        if (d1 == BIG) {
            if (sp == 0u) { break; }
            sp -= 1u;
            ni = stack[sp];
        } else {
            ni = a;
            if (d2 != BIG && sp < 32u) { stack[sp] = b; sp += 1u; }
        }
    }
    return best;
}
fn trace_closest(o: vec3f, d: vec3f, tmax: f32) -> Hit { return traverse(o, d, tmax, false); }
fn trace_any(o: vec3f, d: vec3f, tmax: f32) -> bool { return traverse(o, d, tmax, true).tri != NO_HIT; }
