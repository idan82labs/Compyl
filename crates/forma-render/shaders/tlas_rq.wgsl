// Two-level hardware path: one driver-built BLAS per unique mesh (its triangles in BVH leaf
// order, so primitive_index is the BLAS slot) and a TLAS whose instances carry the
// world_from_local transform and, as custom data, the instance's slot in `insts`.
//
// The hardware only proposes candidates (rays are forced non-opaque); each candidate is
// decided by `mt_hit` in instance space with the software kernel's arithmetic (rebased
// inverse, same Möller–Trumbore rounding, same tie-break), so a ray spawned with the
// error-bounded offset (`offset_by`) is rejected on its own triangle exactly as on the CPU.
// The driver's watertight test has a different `t` error that our offset bound does not cover.
@group(0) @binding(5) var acc: acceleration_structure;
const RQ_NO_OPAQUE: u32 = 0x2u;
fn rq_trace(o: vec3f, d: vec3f, tmax: f32, anyhit: bool) -> Hit {
    var best = Hit(tmax, NO_HIT, 0.0, 0.0, NO_HIT);
    var best_id = NO_HIT;
    var best_prim = NO_HIT;
    if (P.n_tris == 0u) { return best; }
    var rq: ray_query;
    rayQueryInitialize(&rq, acc, RayDesc(RQ_NO_OPAQUE, 0xffu, T_MIN, min(tmax, 1e30), o, d));
    while (rayQueryProceed(&rq)) {
        let c = rayQueryGetCandidateIntersection(&rq);
        if (c.kind != RAY_QUERY_INTERSECTION_TRIANGLE) { continue; }
        let k = c.instance_custom_data;
        let r = insts[k];
        var lo = o;
        var ld = d;
        if ((r.flags & INST_IDENTITY) == 0u) {
            lo = xf_vec(r.r0, r.r1, r.r2, o - vec3f(r.r0.w, r.r1.w, r.r2.w));
            ld = xf_vec(r.r0, r.r1, r.r2, d);
        }
        let bo = imeta[0] + 4u * r.blas;
        let i = c.primitive_index;
        let tr = tri_at(imeta[bo + 2u], imeta[bo + 1u] + i);
        let hr = mt_hit(tr, lo, ld);
        let prim = tr.flags & ~SMOOTH_BIT;
        let tie = hr.x == best.t && hr.x < tmax
            && (r.id < best_id || (r.id == best_id && prim < best_prim));
        if (hr.x < best.t || tie) {
            best = Hit(hr.x, i, hr.y, hr.z, k);
            best_id = r.id;
            best_prim = prim;
            rayQueryConfirmIntersection(&rq);
            if (anyhit) { rayQueryTerminate(&rq); }
        }
    }
    return best;
}
fn trace_closest(o: vec3f, d: vec3f, tmax: f32) -> Hit { return rq_trace(o, d, tmax, false); }
fn trace_any(o: vec3f, d: vec3f, tmax: f32) -> bool { return rq_trace(o, d, tmax, true).tri != NO_HIT; }
