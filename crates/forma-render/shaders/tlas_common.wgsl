// Two-level scenes, shared by tlas_sw.wgsl and tlas_rq.wgsl: instance records, the metadata
// table, BLAS triangle chunks and the world-space reconstruction of a hit triangle. Mirrors
// src/accel/tlas.rs (`TwoLevel::world_tri`) so CPU and GPU images agree.
//
// imeta (u32) layout: [0] blas_info offset, [1] cold offset, [2] fwd offset, [3] bindings
// offset, [4] light_map offset; blas_info = 4 u32 per BLAS (node offset, triangle offset in its
// chunk, chunk, normal offset in f32 words (4 per vertex) or NO_HIT); cold = 4 u32 per instance id (object id,
// binding, light map, -); fwd = 12 f32 (bits) per instance id, row-major world_from_local.
// r0..r2: rebased inverse — L⁻¹ in xyz, the forward translation T in w (x ↦ L⁻¹·(x − T)).
struct Inst { r0: vec4f, r1: vec4f, r2: vec4f, blas: u32, id: u32, flags: u32, pad: u32 }
@group(0) @binding(7) var<storage, read> insts: array<Inst>;
@group(0) @binding(8) var<storage, read> imeta: array<u32>;
@group(0) @binding(9) var<storage, read> nrms: array<f32>;
@group(0) @binding(10) var<storage, read> lrecs: array<Tri>;
// BLAS triangles beyond the first storage binding (chunk 0 is `tris`, binding 1): each BLAS
// lives in one chunk, so no binding exceeds the adapter's limit (4 GiB at most on any backend).
@group(0) @binding(11) var<storage, read> tris1: array<Tri>;
@group(0) @binding(12) var<storage, read> tris2: array<Tri>;
@group(0) @binding(13) var<storage, read> tris3: array<Tri>;
@group(0) @binding(14) var<storage, read> tris4: array<Tri>;
@group(0) @binding(15) var<storage, read> tris5: array<Tri>;
@group(0) @binding(16) var<storage, read> tris6: array<Tri>;
@group(0) @binding(17) var<storage, read> tris7: array<Tri>;
const INST_IDENTITY: u32 = 1u;

fn tri_at(c: u32, i: u32) -> Tri {
    switch c {
        case 1u: { return tris1[i]; }
        case 2u: { return tris2[i]; }
        case 3u: { return tris3[i]; }
        case 4u: { return tris4[i]; }
        case 5u: { return tris5[i]; }
        case 6u: { return tris6[i]; }
        case 7u: { return tris7[i]; }
        default: { return tris[i]; }
    }
}
fn xf_point(a: vec4f, b: vec4f, c: vec4f, p: vec3f) -> vec3f {
    return vec3f(a.x * p.x + a.y * p.y + a.z * p.z + a.w,
                 b.x * p.x + b.y * p.y + b.z * p.z + b.w,
                 c.x * p.x + c.y * p.y + c.z * p.z + c.w);
}
fn xf_vec(a: vec4f, b: vec4f, c: vec4f, p: vec3f) -> vec3f {
    return vec3f(a.x * p.x + a.y * p.y + a.z * p.z,
                 b.x * p.x + b.y * p.y + b.z * p.z,
                 c.x * p.x + c.y * p.y + c.z * p.z);
}
// Lᵀ·v for the linear part of (a, b, c) rows.
fn xf_tvec(a: vec4f, b: vec4f, c: vec4f, p: vec3f) -> vec3f {
    return vec3f(a.x * p.x + b.x * p.y + c.x * p.z,
                 a.y * p.x + b.y * p.y + c.y * p.z,
                 a.z * p.x + b.z * p.y + c.z * p.z);
}
// src/math.rs `oct_encode`.
fn oct_encode(n: vec3f) -> u32 {
    let l1 = abs(n.x) + abs(n.y) + abs(n.z);
    var x = 0.0;
    var y = 0.0;
    if (l1 > 0.0) { x = n.x / l1; y = n.y / l1; }
    if (n.z < 0.0) {
        let ox = x;
        let oy = y;
        x = (1.0 - abs(oy)) * select(-1.0, 1.0, ox >= 0.0);
        y = (1.0 - abs(ox)) * select(-1.0, 1.0, oy >= 0.0);
    }
    return pack2x16snorm(vec2f(x, y));
}
fn fwd_row(fo: u32, r: u32) -> vec4f {
    let k = fo + 4u * r;
    return vec4f(bitcast<f32>(imeta[k]), bitcast<f32>(imeta[k + 1u]), bitcast<f32>(imeta[k + 2u]), bitcast<f32>(imeta[k + 3u]));
}
// Vertex normals: 4 words per vertex (x, y, z, CPU oct encoding as bits); identity instances
// take the CPU encoding so their normals are bit-identical to the flat path.
fn smooth_n(r: Inst, no: u32, idx: u32, ident: bool) -> u32 {
    let k = no + 4u * idx;
    if (ident) { return bitcast<u32>(nrms[k + 3u]); }
    let v = vec3f(nrms[k], nrms[k + 1u], nrms[k + 2u]);
    return oct_encode(nrm(nrm(xf_tvec(r.r0, r.r1, r.r2, v))));
}
fn hit_tri(h: Hit) -> Tri {
    let r = insts[h.inst];
    let bo = imeta[0] + 4u * r.blas;
    var t = tri_at(imeta[bo + 2u], imeta[bo + 1u] + h.tri);
    let co = imeta[1] + 4u * r.id;
    let local = t.flags & ~SMOOTH_BIT;
    let ident = (r.flags & INST_IDENTITY) != 0u;
    if (!ident) {
        let fo = imeta[2] + 12u * r.id;
        let f0 = fwd_row(fo, 0u);
        let f1 = fwd_row(fo, 1u);
        let f2 = fwd_row(fo, 2u);
        t.v0 = xf_point(f0, f1, f2, t.v0);
        t.e1 = xf_vec(f0, f1, f2, t.e1);
        t.e2 = xf_vec(f0, f1, f2, t.e2);
    }
    if ((t.flags & SMOOTH_BIT) != 0u) {
        let no = imeta[bo + 3u];
        t.n0 = smooth_n(r, no, t.n0, ident);
        t.n1 = smooth_n(r, no, t.n1, ident);
        t.n2 = smooth_n(r, no, t.n2, ident);
    }
    let binding = imeta[co + 1u];
    if (binding != NO_HIT) { t.mat = imeta[imeta[3] + binding + t.mat]; }
    t.obj = imeta[co];
    let lm = imeta[co + 2u];
    t.light = NO_HIT;
    if (lm != NO_HIT) { t.light = imeta[imeta[4] + lm + local]; }
    return t;
}
fn light_tri(i: u32) -> Tri { return lrecs[i]; }
// Hit point plus the instance transform's rounding (src/accel/tlas.rs `instance_error`).
fn absm(a: vec4f, b: vec4f, c: vec4f, v: vec3f) -> vec3f {
    return vec3f(dot(abs(a.xyz), v), dot(abs(b.xyz), v), dot(abs(c.xyz), v));
}
fn hit_point(h: Hit, tr: Tri, o: vec3f, d: vec3f) -> HitPoint {
    var hp = plane_point(tr, o, d, h.t);
    let r = insts[h.inst];
    if ((r.flags & INST_IDENTITY) != 0u) {
        hp.e = hp.e + vec3f(mt_bound(tr));
        return hp;
    }
    let bo = imeta[0] + 4u * r.blas;
    let lt = tri_at(imeta[bo + 2u], imeta[bo + 1u] + h.tri);
    let xl = abs(lt.v0) + abs(lt.e1 * h.u) + abs(lt.e2 * h.v);
    let fo = imeta[2] + 12u * r.id;
    let f0 = fwd_row(fo, 0u);
    let f1 = fwd_row(fo, 1u);
    let f2 = fwd_row(fo, 2u);
    let g = gamma(3.0);
    let fwd = (absm(f0, f1, f2, xl) + abs(vec3f(f0.w, f1.w, f2.w))) * g;
    let loc = absm(r.r0, r.r1, r.r2, abs(hp.p - vec3f(r.r0.w, r.r1.w, r.r2.w))) * gamma(4.0);
    let back = absm(f0, f1, f2, loc) * 2.0;
    // The test runs in instance space: its error carried to world by |L| (as on the CPU).
    let mt = absm(f0, f1, f2, vec3f(mt_bound(lt)));
    hp.e = hp.e + fwd + back + mt;
    return hp;
}
