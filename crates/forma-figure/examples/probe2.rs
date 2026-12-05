use forma_figure::figure::Prep;
use forma_figure::math::V3;
use forma_figure::FigureSpec;

fn wn(p: V3, pos: &[V3], tris: &[[u32; 3]]) -> f64 {
    let mut s = 0.0;
    for t in tris {
        let a = pos[t[0] as usize] - p;
        let b = pos[t[1] as usize] - p;
        let c = pos[t[2] as usize] - p;
        let (la, lb, lc) = (a.length(), b.length(), c.length());
        let num = a.dot(b.cross(c));
        let den = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
        s += 2.0 * num.atan2(den);
    }
    s / (4.0 * std::f64::consts::PI)
}

fn main() {
    let prep = Prep::load_default().expect("assets");
    let f = forma_figure::build(
        &prep,
        &FigureSpec::parse("female age=34 height=1.68m mass=62kg seed=3").expect("spec"),
    )
    .expect("build");
    let tris = f.tris();
    for b in ["spine02", "spine03", "spine01", "neck01", "head"] {
        let bone = f.skeleton.bone(b).expect("bone");
        println!("{b} wn {:.3}", wn(bone.head, &f.positions, &tris));
    }
    let n = forma_figure::skin::normals(&f.positions, &tris);
    let mut bad = Vec::new();
    for (i, p) in f.positions.iter().enumerate() {
        if p.z > 1.2 || p.z < 0.6 {
            continue;
        }
        let w = wn(*p + n[i] * 1e-3, &f.positions, &tris);
        if w > 0.5 {
            bad.push((i, *p, w));
        }
    }
    println!(
        "{} verts in 0.6..1.2 m with outward offset inside (wn>0.5)",
        bad.len()
    );
    for b in bad.iter().take(10) {
        println!("{:?}", b);
    }
}
