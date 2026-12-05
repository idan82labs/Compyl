// Two-level hardware path: one driver-built BLAS per unique mesh (its triangles in BVH leaf
// order, so primitive_index is the BLAS slot) and a TLAS whose instances carry the
// world_from_local transform and, as custom data, the instance's slot in `insts`.
@group(0) @binding(5) var acc: acceleration_structure;
fn trace_closest(o: vec3f, d: vec3f, tmax: f32) -> Hit {
    if (P.n_tris == 0u) { return Hit(tmax, NO_HIT, 0.0, 0.0, NO_HIT); }
    var rq: ray_query;
    rayQueryInitialize(&rq, acc, RayDesc(0x1u, 0xffu, T_MIN, min(tmax, 1e30), o, d));
    rayQueryProceed(&rq);
    let x = rayQueryGetCommittedIntersection(&rq);
    if (x.kind == RAY_QUERY_INTERSECTION_NONE) { return Hit(tmax, NO_HIT, 0.0, 0.0, NO_HIT); }
    return Hit(x.t, x.primitive_index, x.barycentrics.x, x.barycentrics.y, x.instance_custom_data);
}
fn trace_any(o: vec3f, d: vec3f, tmax: f32) -> bool {
    if (P.n_tris == 0u) { return false; }
    var rq: ray_query;
    rayQueryInitialize(&rq, acc, RayDesc(0x1u | 0x4u, 0xffu, T_MIN, min(tmax, 1e30), o, d));
    rayQueryProceed(&rq);
    let x = rayQueryGetCommittedIntersection(&rq);
    return x.kind != RAY_QUERY_INTERSECTION_NONE;
}
