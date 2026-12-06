// forma-soft GPU kernels: the small-step XPBD substep, line by line the same maths as
// `xpbd.rs` (frozen, linearised directions) and `world.rs` (prediction, obstacle contact with
// Coulomb friction, velocity update). One dispatch per graph colour; a colour never holds two
// elements that share a particle, so there are no write conflicts and no atomics.
//
// Layout limits honoured (R20 §1): 13 bindings (≤ 29), 1-D index from a 2-D dispatch grid
// (≤ 65,535 workgroups per dimension), every buffer far below the 4 GiB binding limit at
// 100k vertices.

struct Sim {
    h: vec4<f32>,          // h, 1/h, 1/h², n_particles (as f32)
    g: vec4<f32>,          // gravity
    sphere: vec4<f32>,     // centre xyz, radius (radius < 0: none)
    mu: vec4<f32>,         // sphere μs, μk, plane μs, μk
    plane: vec4<f32>,      // plane height z, enabled (>0)
};

struct Range {
    start: u32,
    count: u32,
    stride: u32,           // threads per row of the 2-D grid
    pad: u32,
};

@group(0) @binding(0) var<storage, read_write> x: array<f32>;
@group(0) @binding(1) var<storage, read_write> xp: array<f32>;
@group(0) @binding(2) var<storage, read_write> v: array<f32>;
@group(0) @binding(3) var<storage, read> w: array<f32>;
@group(0) @binding(4) var<storage, read> mem_u: array<u32>;   // stride 4: a, b, c, -
@group(0) @binding(5) var<storage, read> mem_f: array<f32>;   // stride 10: c[3][2], α[3], β
@group(0) @binding(6) var<storage, read> hin_u: array<u32>;   // stride 4
@group(0) @binding(7) var<storage, read> hin_f: array<f32>;   // stride 6: k[4], α, β
@group(0) @binding(8) var<storage, read> dis_u: array<u32>;   // stride 4: a, b, unilateral, -
@group(0) @binding(9) var<storage, read> dis_f: array<f32>;   // stride 4: rest, α, β, -
@group(0) @binding(10) var<uniform> sim: Sim;
@group(0) @binding(11) var<storage, read> pmat: array<f32>;   // stride 3: radius, μs, μk
@group(0) @binding(12) var<uniform> range: Range;

fn ld(i: u32) -> vec3<f32> { return vec3<f32>(x[3u * i], x[3u * i + 1u], x[3u * i + 2u]); }
fn st(i: u32, p: vec3<f32>) { x[3u * i] = p.x; x[3u * i + 1u] = p.y; x[3u * i + 2u] = p.z; }
fn ldp(i: u32) -> vec3<f32> { return vec3<f32>(xp[3u * i], xp[3u * i + 1u], xp[3u * i + 2u]); }
fn ldv(i: u32) -> vec3<f32> { return vec3<f32>(v[3u * i], v[3u * i + 1u], v[3u * i + 2u]); }
fn stv(i: u32, p: vec3<f32>) { v[3u * i] = p.x; v[3u * i + 1u] = p.y; v[3u * i + 2u] = p.z; }

fn item(gid: vec3<u32>) -> i32 {
    let k = gid.x + gid.y * range.stride;
    if (k >= range.count) { return -1; }
    return i32(range.start + k);
}

const EPS: f32 = 1e-7;

// ---- CPU-identical f32 arithmetic ---------------------------------------------------------
// WGSL does not require correctly rounded division or square root (Vulkan allows 2.5 ulp), and
// built-in dot/cross/length may sum in another order. To run in lockstep with the f32 CPU
// shadow, dot/cross are written in the CPU's order and / and sqrt are corrected to the
// correctly rounded result with error-free transformations (Dekker two-product, Knuth
// two-sum) and an exact sign test at the midpoint between neighbouring floats.
override exact_math: bool = true;

fn dot3(a: vec3<f32>, b: vec3<f32>) -> f32 { return a.x * b.x + a.y * b.y + a.z * b.z; }
fn cross3(a: vec3<f32>, b: vec3<f32>) -> vec3<f32> {
    return vec3<f32>(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
fn split_hi(a: f32) -> f32 { let c = 4097.0 * a; return c - (c - a); }
// exact error of the rounded product p = a*b: a*b = p + e
fn prod_err(a: f32, b: f32, p: f32) -> f32 {
    let ah = split_hi(a); let al = a - ah;
    let bh = split_hi(b); let bl = b - bh;
    return ((ah * bh - p) + ah * bl + al * bh) + al * bl;
}
// sign of the exact sum of five floats (Shewchuk grow-expansion with two-sum)
fn sign_sum5(t0: f32, t1: f32, t2: f32, t3: f32, t4: f32) -> f32 {
    var e = array<f32, 5>(0.0, 0.0, 0.0, 0.0, 0.0);
    var terms = array<f32, 5>(t0, t1, t2, t3, t4);
    var m = 0u;
    for (var k = 0u; k < 5u; k = k + 1u) {
        var q = terms[k];
        for (var i = 0u; i < m; i = i + 1u) {
            let s = q + e[i];
            let bv = s - q;
            let err = (q - (s - bv)) + (e[i] - bv);
            e[i] = err;
            q = s;
        }
        e[m] = q;
        m = m + 1u;
    }
    // most significant nonzero component carries the sign
    for (var i = 4; i >= 0; i = i - 1) {
        if (e[i] != 0.0) { return sign(e[i]); }
    }
    return 0.0;
}
fn next_up(q: f32) -> f32 { return bitcast<f32>(bitcast<u32>(q) + 1u); }      // q > 0
fn next_down(q: f32) -> f32 { return bitcast<f32>(bitcast<u32>(q) - 1u); }    // q > 0
fn is_even(q: f32) -> bool { return (bitcast<u32>(q) & 1u) == 0u; }
// correctly rounded a / b for finite normal operands
fn cdiv(a: f32, b: f32) -> f32 {
    if (!exact_math) { return a / b; }
    var q0 = a / b;
    if (a == 0.0 || b == 0.0 || q0 == 0.0) { return q0; }
    let sg = sign(a) * sign(b);
    let aa = abs(a); let bb = abs(b);
    var q = abs(q0);
    // bracket: q·b ≤ a < next_up(q)·b (exact signs of a − q b)
    for (var k = 0; k < 4; k = k + 1) {
        let p = q * bb;
        if (sign_sum5(aa, -p, -prod_err(q, bb, p), 0.0, 0.0) < 0.0) { q = next_down(q); } else { break; }
    }
    for (var k = 0; k < 4; k = k + 1) {
        let qu = next_up(q);
        let p = qu * bb;
        if (sign_sum5(aa, -p, -prod_err(qu, bb, p), 0.0, 0.0) >= 0.0) { q = qu; } else { break; }
    }
    // midpoint m = q + u/2: sign of a − q b − (u/2) b
    let u = next_up(q) - q;
    let p = q * bb;
    let s = sign_sum5(aa, -p, -prod_err(q, bb, p), -(0.5 * u) * bb, 0.0);
    var r = q;
    if (s > 0.0 || (s == 0.0 && !is_even(q))) { r = next_up(q); }
    return sg * r;
}
// correctly rounded sqrt(x) for x ≥ 0
fn csqrt(x: f32) -> f32 {
    if (!exact_math) { return sqrt(x); }
    var s = sqrt(x);
    if (x <= 0.0 || s == 0.0) { return s; }
    for (var k = 0; k < 4; k = k + 1) {
        let p = s * s;
        if (sign_sum5(x, -p, -prod_err(s, s, p), 0.0, 0.0) < 0.0) { s = next_down(s); } else { break; }
    }
    for (var k = 0; k < 4; k = k + 1) {
        let su = next_up(s);
        let p = su * su;
        if (sign_sum5(x, -p, -prod_err(su, su, p), 0.0, 0.0) >= 0.0) { s = su; } else { break; }
    }
    // midpoint m = s + u/2: m² = s² + s u + u²/4 (s u and u²/4 are exact: u is a power of 2)
    let u = next_up(s) - s;
    let p = s * s;
    let sgn = sign_sum5(x, -p, -prod_err(s, s, p), -(s * u), -(0.25 * u * u));
    if (sgn > 0.0) { return next_up(s); }
    return s;
}
fn len3(a: vec3<f32>) -> f32 { return csqrt(dot3(a, a)); }


fn dlambda(c: f32, alpha: f32, beta: f32, lam: f32, wgg: f32, gdx: f32) -> f32 {
    let at = alpha * sim.h.z;
    let gamma = beta * sim.h.y;
    let den = (1.0 + gamma) * wgg + at;
    if (den <= 0.0) { return 0.0; }
    return cdiv(-(c + at * lam + gamma * gdx), den);
}

fn agree(a: vec3<f32>, b: vec3<f32>) -> bool {
    let d = dot3(a, b);
    return d > 0.0 && d * d >= 0.9025 * dot3(a, a) * dot3(b, b);
}

@compute @workgroup_size(64)
fn predict(@builtin(global_invocation_id) gid: vec3<u32>) {
    let k = item(gid);
    if (k < 0) { return; }
    let i = u32(k);
    let p = ld(i);
    xp[3u * i] = p.x; xp[3u * i + 1u] = p.y; xp[3u * i + 2u] = p.z;
    if (w[i] > 0.0) {
        let vv = ldv(i) + sim.g.xyz * sim.h.x;
        stv(i, vv);
        st(i, p + vv * sim.h.x);
    } else {
        stv(i, vec3<f32>(0.0));
    }
}

@compute @workgroup_size(64)
fn membrane(@builtin(global_invocation_id) gid: vec3<u32>) {
    let k = item(gid);
    if (k < 0) { return; }
    let e = u32(k);
    let id = vec3<u32>(mem_u[4u * e], mem_u[4u * e + 1u], mem_u[4u * e + 2u]);
    let wv = vec3<f32>(w[id.x], w[id.y], w[id.z]);
    if (wv.x + wv.y + wv.z <= 0.0) { return; }
    var c: array<vec2<f32>, 3>;
    for (var i = 0u; i < 3u; i++) {
        c[i] = vec2<f32>(mem_f[10u * e + 2u * i], mem_f[10u * e + 2u * i + 1u]);
    }
    let alpha = vec3<f32>(mem_f[10u * e + 6u], mem_f[10u * e + 7u], mem_f[10u * e + 8u]);
    let beta = mem_f[10u * e + 9u];
    var p = array<vec3<f32>, 3>(ld(id.x), ld(id.y), ld(id.z));
    let q = array<vec3<f32>, 3>(ldp(id.x), ldp(id.y), ldp(id.z));
    let f0r = q[0] * c[0].x + q[1] * c[1].x + q[2] * c[2].x;
    let f1r = q[0] * c[0].y + q[1] * c[1].y + q[2] * c[2].y;
    let l0r = len3(f0r);
    let l1r = len3(f1r);
    if (l0r <= EPS || l1r <= EPS) { return; }
    let n0 = f0r * cdiv(1.0, l0r);
    let n1 = f1r * cdiv(1.0, l1r);
    let cr = dot3(n0, n1);
    let gs0 = (n1 - n0 * cr) * cdiv(1.0, l0r);
    let gs1 = (n0 - n1 * cr) * cdiv(1.0, l1r);
    let base = vec3<f32>(l0r - 1.0, l1r - 1.0, cr);
    for (var part = 0u; part < 3u; part++) {
        var a = vec3<f32>(0.0);
        var b = vec3<f32>(0.0);
        if (part == 0u) { a = n0; }
        if (part == 1u) { b = n1; }
        if (part == 2u) { a = gs0; b = gs1; }
        var g: array<vec3<f32>, 3>;
        for (var i = 0u; i < 3u; i++) { g[i] = a * c[i].x + b * c[i].y; }
        let gdx = dot3(g[0], p[0] - q[0]) + dot3(g[1], p[1] - q[1]) + dot3(g[2], p[2] - q[2]);
        let cval = base[part] + gdx;
        let wgg = wv.x * dot3(g[0], g[0]) + wv.y * dot3(g[1], g[1]) + wv.z * dot3(g[2], g[2]);
        let dl = dlambda(cval, alpha[part], beta, 0.0, wgg, gdx);
        for (var i = 0u; i < 3u; i++) { p[i] = p[i] + g[i] * (wv[i] * dl); }
    }
    if (wv.x > 0.0) { st(id.x, p[0]); }
    if (wv.y > 0.0) { st(id.y, p[1]); }
    if (wv.z > 0.0) { st(id.z, p[2]); }
}

@compute @workgroup_size(64)
fn hinge(@builtin(global_invocation_id) gid: vec3<u32>) {
    let k = item(gid);
    if (k < 0) { return; }
    let e = u32(k);
    let id = vec4<u32>(hin_u[4u * e], hin_u[4u * e + 1u], hin_u[4u * e + 2u], hin_u[4u * e + 3u]);
    let kk = vec4<f32>(hin_f[6u * e], hin_f[6u * e + 1u], hin_f[6u * e + 2u], hin_f[6u * e + 3u]);
    let alpha = hin_f[6u * e + 4u];
    let beta = hin_f[6u * e + 5u];
    let wv = vec4<f32>(w[id.x], w[id.y], w[id.z], w[id.w]);
    let q = array<vec3<f32>, 4>(ldp(id.x), ldp(id.y), ldp(id.z), ldp(id.w));
    let cp = ld(id.x) * kk.x + ld(id.y) * kk.y + ld(id.z) * kk.z + ld(id.w) * kk.w;
    let cq = q[0] * kk.x + q[1] * kk.y + q[2] * kk.z + q[3] * kk.w;
    let dq = q[1] - q[0];
    let floor = dot3(dq, dq) * 1e-12;
    let tiny = dot3(cq, cq) <= floor || dot3(cp, cp) <= floor;
    var d: vec3<f32>;
    if (dot3(cq, cq) > 0.0 && (tiny || agree(cq, cp))) { d = cq; } else { d = cp; }
    let dn = len3(d);
    if (dn > EPS * EPS) {
        d = d * cdiv(1.0, dn);
    } else {
        let cn = len3(cp);
        if (cn <= EPS * EPS) { return; }
        d = cp * cdiv(1.0, cn);
    }
    let c = dot3(d, cp);
    let wgg = wv.x * kk.x * kk.x + wv.y * kk.y * kk.y + wv.z * kk.z * kk.z + wv.w * kk.w * kk.w;
    let gdx = dot3(d, cp - cq);
    let dl = dlambda(c, alpha, beta, 0.0, wgg, gdx);
    if (dl == 0.0) { return; }
    for (var i = 0u; i < 4u; i++) {
        let vi = id[i];
        if (wv[i] > 0.0 && kk[i] != 0.0) {
            st(vi, ld(vi) + d * (wv[i] * kk[i] * dl));
        }
    }
}

fn dist_one(e: u32) {
    let a = dis_u[4u * e];
    let b = dis_u[4u * e + 1u];
    let uni = dis_u[4u * e + 2u] != 0u;
    let rest = dis_f[4u * e];
    let alpha = dis_f[4u * e + 1u];
    let beta = dis_f[4u * e + 2u];
    let wa = w[a];
    let wb = w[b];
    if (wa + wb <= 0.0) { return; }
    let pa = ld(a);
    let pb = ld(b);
    let ev = pa - pb;
    let l = len3(ev);
    if (l <= EPS) { return; }
    if (uni && l <= rest) { return; }
    let ep = ldp(a) - ldp(b);
    let lp = len3(ep);
    var n: vec3<f32>;
    var c: f32;
    if (lp > EPS) { n = ep * cdiv(1.0, lp); c = dot3(n, ev) - rest; } else { n = ev * cdiv(1.0, l); c = l - rest; }
    let gdx = dot3(n, (pa - ldp(a)) - (pb - ldp(b)));
    var dl = dlambda(c, alpha, beta, 0.0, wa + wb, gdx);
    if (uni) { dl = min(dl, 0.0); }
    if (wa > 0.0) { st(a, pa + n * (wa * dl)); }
    if (wb > 0.0) { st(b, pb - n * (wb * dl)); }
}

@compute @workgroup_size(64)
fn dist(@builtin(global_invocation_id) gid: vec3<u32>) {
    let k = item(gid);
    if (k < 0) { return; }
    dist_one(u32(k));
}

@compute @workgroup_size(64)
fn dist_unilateral(@builtin(global_invocation_id) gid: vec3<u32>) {
    let k = item(gid);
    if (k < 0) { return; }
    let e = u32(k);
    if (dis_u[4u * e + 2u] != 0u) { dist_one(e); }
}

@compute @workgroup_size(64)
fn obstacles(@builtin(global_invocation_id) gid: vec3<u32>) {
    let k = item(gid);
    if (k < 0) { return; }
    let i = u32(k);
    if (w[i] <= 0.0) { return; }
    let r = pmat[3u * i];
    let pms = pmat[3u * i + 1u];
    let pmk = pmat[3u * i + 2u];
    var p = ld(i);
    let q = ldp(i);
    var touched = false;
    // sphere
    if (sim.sphere.w > 0.0) {
        let d = p - sim.sphere.xyz;
        let l = len3(d);
        var n = vec3<f32>(0.0, 0.0, 1.0);
        if (l > EPS) { n = d * cdiv(1.0, l); }
        let phi = l - sim.sphere.w;
        if (phi < r && l <= sim.sphere.w + r + 0.01) {
            touched = true;
            let depth = r - phi;
            p = p + n * depth;
            let rel = p - q;
            let tan = rel - n * dot3(rel, n);
            let tl = len3(tan);
            if (tl > EPS * EPS) {
                let ms = 0.5 * (sim.mu.x + pms);
                let mk = 0.5 * (sim.mu.y + pmk);
                if (tl < ms * depth) { p = p - tan; } else { p = p - tan * min(cdiv(mk * depth, tl), 1.0); }
            }
        }
    }
    // plane z = height
    if (sim.plane.y > 0.0) {
        let phi = p.z - sim.plane.x;
        if (phi < r) {
            touched = true;
            let n = vec3<f32>(0.0, 0.0, 1.0);
            let depth = r - phi;
            p = p + n * depth;
            let rel = p - q;
            let tan = rel - n * dot3(rel, n);
            let tl = len3(tan);
            if (tl > EPS * EPS) {
                let ms = 0.5 * (sim.mu.z + pms);
                let mk = 0.5 * (sim.mu.w + pmk);
                if (tl < ms * depth) { p = p - tan; } else { p = p - tan * min(cdiv(mk * depth, tl), 1.0); }
            }
        }
    }
    if (touched) { st(i, p); }
}

@compute @workgroup_size(64)
fn velocity(@builtin(global_invocation_id) gid: vec3<u32>) {
    let k = item(gid);
    if (k < 0) { return; }
    let i = u32(k);
    if (w[i] > 0.0) {
        stv(i, (ld(i) - ldp(i)) * sim.h.y);
    } else {
        stv(i, vec3<f32>(0.0));
    }
}
