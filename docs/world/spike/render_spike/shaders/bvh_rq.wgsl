// Hardware path: inline ray queries against a TLAS/BLAS built by the driver from the same
// triangle order, so primitive_index == index into `tris`.
@group(0) @binding(6) var tlas: acceleration_structure;
fn trace_closest(o: vec3f, d: vec3f, tmax: f32) -> Hit {
    var rq: ray_query;
    rayQueryInitialize(&rq, tlas, RayDesc(0x1u, 0xffu, 1e-4, min(tmax, 1e30), o, d));
    rayQueryProceed(&rq);
    let x = rayQueryGetCommittedIntersection(&rq);
    if (x.kind == RAY_QUERY_INTERSECTION_NONE) { return Hit(tmax, NO_HIT); }
    return Hit(x.t, x.primitive_index);
}
fn trace_any(o: vec3f, d: vec3f, tmax: f32) -> bool {
    var rq: ray_query;
    rayQueryInitialize(&rq, tlas, RayDesc(0x1u | 0x4u, 0xffu, 1e-4, min(tmax, 1e30), o, d));
    rayQueryProceed(&rq);
    let x = rayQueryGetCommittedIntersection(&rq);
    return x.kind != RAY_QUERY_INTERSECTION_NONE;
}
