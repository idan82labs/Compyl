// Hardware path: inline ray queries against a TLAS/BLAS built by the driver from the triangle
// array in the same (BVH) order, so primitive_index == index into `tris`. Barycentrics follow
// the Möller–Trumbore convention (weights of vertex 1 and vertex 2).
@group(0) @binding(5) var tlas: acceleration_structure;
fn trace_closest(o: vec3f, d: vec3f, tmax: f32) -> Hit {
    if (P.n_tris == 0u) { return Hit(tmax, NO_HIT, 0.0, 0.0); }
    var rq: ray_query;
    rayQueryInitialize(&rq, tlas, RayDesc(0x1u, 0xffu, T_MIN, min(tmax, 1e30), o, d));
    rayQueryProceed(&rq);
    let x = rayQueryGetCommittedIntersection(&rq);
    if (x.kind == RAY_QUERY_INTERSECTION_NONE) { return Hit(tmax, NO_HIT, 0.0, 0.0); }
    return Hit(x.t, x.primitive_index, x.barycentrics.x, x.barycentrics.y);
}
fn trace_any(o: vec3f, d: vec3f, tmax: f32) -> bool {
    if (P.n_tris == 0u) { return false; }
    var rq: ray_query;
    rayQueryInitialize(&rq, tlas, RayDesc(0x1u | 0x4u, 0xffu, T_MIN, min(tmax, 1e30), o, d));
    rayQueryProceed(&rq);
    let x = rayQueryGetCommittedIntersection(&rq);
    return x.kind != RAY_QUERY_INTERSECTION_NONE;
}
