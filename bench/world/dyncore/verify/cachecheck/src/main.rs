// Verifier (dyn round 3): `cachecheck MODEL STATES.bin mj-pyr|mj-ell|forma-pyr|forma-ell` — contact-solve
// accuracy at the default tolerance against the optimum (tolerance 0) on recorded states (raw
// little-endian qpos‖qvel rows), and how often the friction fixed point stops at its cap.
// Accuracy of the contact solve at the default tolerance against the optimum (accuracy mode,
// tolerance 0), on recorded humanoid-fall and box-pile states, for one build of forma-dyn.
use forma_dyn::contact::reference::ReferenceContacts;
use forma_dyn::model::{Cone, ContactProfile};
use forma_dyn::{forward, mjcf, Data};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let (xml, states, prof) = (&a[1], &a[2], a[3].as_str());
    let p = match prof {
        "forma-pyr" => ContactProfile {
            cone: Cone::Pyramidal,
            ..ContactProfile::forma()
        },
        "forma-ell" => ContactProfile::forma(),
        "mj-pyr" => ContactProfile::mujoco_defaults(),
        _ => ContactProfile {
            cone: Cone::Elliptic,
            ..ContactProfile::mujoco_defaults()
        },
    };
    let m = mjcf::load_file_with(xml, &p).unwrap();
    let mut macc = m.clone();
    macc.opt.tolerance = 0.0;
    macc.opt.iterations = 1000;
    macc.opt.ls_iterations = 100;
    let raw = std::fs::read(states).unwrap();
    let v: Vec<f64> = raw
        .chunks(8)
        .map(|c| f64::from_le_bytes(c.try_into().unwrap()))
        .collect();
    let (nq, nv) = (m.nq, m.nv);
    let n = v.len() / (nq + nv);
    let mut errs = Vec::new();
    let (mut solves20, mut rank1) = (0usize, 0usize);
    for k in 0..n {
        let st = &v[k * (nq + nv)..(k + 1) * (nq + nv)];
        let mut d = Data::new(&m);
        d.qpos.copy_from_slice(&st[..nq]);
        d.qvel.copy_from_slice(&st[nq..]);
        d.warm_valid = false;
        forward::forward_with(&m, &mut d, &mut ReferenceContacts::new()).unwrap();
        let mut r = Data::new(&macc);
        r.qpos.copy_from_slice(&st[..nq]);
        r.qvel.copy_from_slice(&st[nq..]);
        r.warm_valid = false;
        forward::forward_with(&macc, &mut r, &mut ReferenceContacts::new()).unwrap();
        let sc = r.qacc.iter().fold(1.0f64, |x, y| x.max(y.abs()));
        errs.push(
            d.qacc
                .iter()
                .zip(&r.qacc)
                .fold(0.0f64, |x, (a, b)| x.max((a - b).abs()))
                / sc,
        );
        solves20 += usize::from(d.efc.stats.solves >= 20);
        rank1 += d.efc.stats.rank1;
    }
    errs.sort_by(f64::total_cmp);
    println!("{prof} {xml}: {n} states; qacc at default tolerance vs optimum: median {:.2e}, p90 {:.2e}, max {:.2e}; fixed point at its cap (20 solves) on {solves20} states; rank-one updates {rank1}",
        errs[n / 2], errs[n * 9 / 10], errs[n - 1]);
}
