// Hardware path: inline ray queries against a TLAS/BLAS built by the driver from the triangle
// array in the same (BVH) order, so primitive_index == index into `tris`. Barycentrics follow
// the Möller–Trumbore convention (weights of vertex 1 and vertex 2).
@group(0) @binding(5) var tlas: acceleration_structure;
// Rays are forced non-opaque: the hardware proposes candidates and `mt_hit` decides them with
// the software kernel's arithmetic, so self-hits are rejected as on the CPU (the error-bounded
// offset covers that test, not the driver's).
fn rq_trace(o: vec3f, d: vec3f, tmax: f32, anyhit: bool) -> Hit {
    var best = Hit(tmax, NO_HIT, 0.0, 0.0, NO_HIT);
    var best_prim = NO_HIT;
    if (P.n_tris == 0u) { return best; }
    var rq: ray_query;
    rayQueryInitialize(&rq, tlas, RayDesc(0x2u, 0xffu, T_MIN, min(tmax, 1e30), o, d));
    while (rayQueryProceed(&rq)) {
        let c = rayQueryGetCandidateIntersection(&rq);
        if (c.kind != RAY_QUERY_INTERSECTION_TRIANGLE) { continue; }
        let i = c.primitive_index;
        let hr = mt_hit(tris[i], o, d);
        let prim = tris[i].flags & ~SMOOTH_BIT;
        if (hr.x < best.t || (hr.x == best.t && hr.x < tmax && prim < best_prim)) {
            best = Hit(hr.x, i, hr.y, hr.z, NO_HIT);
            best_prim = prim;
            rayQueryConfirmIntersection(&rq);
            if (anyhit) { rayQueryTerminate(&rq); }
        }
    }
    return best;
}
fn trace_closest(o: vec3f, d: vec3f, tmax: f32) -> Hit { return rq_trace(o, d, tmax, false); }
fn trace_any(o: vec3f, d: vec3f, tmax: f32) -> bool { return rq_trace(o, d, tmax, true).tri != NO_HIT; }
fn hit_tri(h: Hit) -> Tri { return tris[h.tri]; }
fn light_tri(i: u32) -> Tri { return tris[i]; }
fn hit_point(h: Hit, tr: Tri, o: vec3f, d: vec3f) -> HitPoint {
    var hp = plane_point(tr, o, d, h.t);
    hp.e = hp.e + vec3f(mt_bound(tr));
    return hp;
}
