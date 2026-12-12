// Verifier diagnostic (dyn re-verification): `loopdiag [h] [full|vel|none] [steps] [watch-step]`
// decomposes the free-floating parallelogram momentum drift under RK4 into the RK4 update and the
// post-step projections; `loopdiag sweep` evaluates the constrained acceleration as the crank
// approaches the dead centre.
// Localise the free-floating loop momentum drift under RK4: per step, the momentum change
// of the RK4 update (forward + rk4) and of the post-step projections, with the crank angle.
use forma_dyn::constraint::{self, Constraint};
use forma_dyn::model::{Integrator, Projection};
use forma_dyn::{energy, forward, mjcf, smooth, Data, Model};
const L: f64 = 0.5;
const A: f64 = 0.3;
const MC: f64 = 0.4;
const MK: f64 = 1.5;
const CX: f64 = 0.12;
const CZ: f64 = 0.05;
fn model(pin: bool) -> Model {
    let xml = format!(
        r#"<mujoco><option gravity="0 0 0"/><worldbody><body name="base" pos="0 0 0"><freejoint/><inertial pos="0.15 0 0.05" mass="3" diaginertia="0.05 0.08 0.06"/>
  <body name="crank1"><joint type="hinge" axis="0 1 0"/><inertial pos="0 0 {}" mass="{MC}" diaginertia="0.01 0.01 0.01"/>
    <body name="coupler" pos="0 0 {}"><joint type="hinge" axis="0 1 0"/><inertial pos="{CX} 0 {CZ}" mass="{MK}" diaginertia="0.02 0.03 0.02"/></body></body>
  <body name="crank2" pos="{A} 0 0"><joint type="hinge" axis="0 1 0"/><inertial pos="0 0 {}" mass="{MC}" diaginertia="0.01 0.01 0.01"/></body></body>
  </worldbody></mujoco>"#,
        -L / 2.0,
        -L,
        -L / 2.0
    );
    let mut m = mjcf::load_str(&xml).unwrap();
    if pin {
        let c = Constraint::connect(&m, "pin", 4, 3, &[A, 0.0, -L]);
        m.add_constraint(c).unwrap();
    }
    m
}
fn mom(m: &Model, d: &mut Data) -> ([f64; 3], [f64; 3]) {
    smooth::fwd_position(m, d);
    smooth::com_vel(m, d);
    energy::momentum(m, d)
}
fn n3(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}
fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.get(1).map(String::as_str) == Some("sweep") {
        for free in [true, false] {
            let mut m = model(true);
            if !free {
                // pin the base: zero its velocity every evaluation (same model)
            }
            m.opt.integrator = Integrator::Rk4;
            let mut d = Data::new(&m);
            for k in 0..9 {
                let delta = [1e-2, 1e-3, 1e-4, 3e-5, 1e-5, 1e-6, 1e-8, 0.0, -1e-5][k];
                let th = std::f64::consts::FRAC_PI_2 - delta;
                d.qpos.copy_from_slice(&m.qpos0);
                d.qpos[7..10].copy_from_slice(&[th, -th, th]);
                d.qvel.fill(0.0);
                if free {
                    d.qvel[..6].copy_from_slice(&[0.1, -0.05, 0.2, 0.3, -0.2, 0.1]);
                }
                d.qvel[6..9].copy_from_slice(&[2.0, -2.0, 2.0]);
                forward::forward(&m, &mut d);
                let fc = d.qfrc_constraint.iter().fold(0.0f64, |a, x| a.max(x.abs()));
                let qa = d.qacc.iter().fold(0.0f64, |a, x| a.max(x.abs()));
                println!("free base {free}: crank π/2 − {delta:.0e}: max |qfrc_constraint| {fc:.4e}, max |qacc| {qa:.4e}, qacc[6..9] {:.4?}", &d.qacc[6..9]);
            }
        }
        return;
    }
    let h: f64 = args.get(1).map_or(1e-3, |s| s.parse().unwrap());
    let proj = args.get(2).map_or("full", String::as_str).to_string();
    let n: usize = args.get(3).map_or(100_000, |s| s.parse().unwrap());
    let mut m = model(true);
    m.opt.integrator = Integrator::Rk4;
    m.opt.timestep = h;
    m.opt.projection = match proj.as_str() {
        "vel" => Projection::VelocityOnly,
        "none" => Projection::None,
        _ => Projection::Full,
    };
    let mut d = Data::new(&m);
    d.qpos[7..10].copy_from_slice(&[0.6, -0.6, 0.6]);
    d.qvel[..6].copy_from_slice(&[0.1, -0.05, 0.2, 0.3, -0.2, 0.1]);
    d.qvel[6..9].copy_from_slice(&[2.0, -2.0, 2.0]);
    forward::step(&m, &mut d);
    let (p0, l0) = mom(&m, &mut d);
    let (np, nl) = (
        (p0[0] * p0[0] + p0[1] * p0[1] + p0[2] * p0[2]).sqrt(),
        (l0[0] * l0[0] + l0[1] * l0[1] + l0[2] * l0[2]).sqrt(),
    );
    let (mut sum_int_p, mut sum_proj_p, mut sum_int_l, mut sum_proj_l) = (0.0, 0.0, 0.0, 0.0);
    let mut top: Vec<(f64, usize, f64, f64, usize, (usize, usize))> = Vec::new();
    let mut sub = 0usize;
    let watch: usize = args.get(4).map_or(usize::MAX, |s| s.parse().unwrap());
    for k in 0..n {
        if k + 3 >= watch && k <= watch + 3 {
            forward::forward(&m, &mut d);
            let fc = d.qfrc_constraint.iter().fold(0.0f64, |a, x| a.max(x.abs()));
            let qa = d.qacc.iter().fold(0.0f64, |a, x| a.max(x.abs()));
            println!("  watch step {k}: crank θ mod π {:.6}, max |qfrc_constraint| {fc:.3e}, max |qacc| {qa:.3e}, rank {:?}", d.qpos[7].rem_euclid(std::f64::consts::PI), d.con.rank);
        }
        let (pa, la) = mom(&m, &mut d);
        forward::forward(&m, &mut d);
        forward::rk4(&m, &mut d);
        let (pb, lb) = mom(&m, &mut d);
        constraint::post_step(&m, &mut d);
        let (pc, lc) = mom(&m, &mut d);
        let (ip, pp, il, pl) = (
            n3(pb, pa) / np,
            n3(pc, pb) / np,
            n3(lb, la) / nl,
            n3(lc, lb) / nl,
        );
        sum_int_p += ip;
        sum_proj_p += pp;
        sum_int_l += il;
        sum_proj_l += pl;
        // crank angle relative to the line of pivots: dead centre when the crank is along x
        let th = d.qpos[7];
        top.push((
            ip,
            k,
            th,
            il,
            d.con.proj_iters,
            d.con.rank.unwrap_or((0, 0)),
        ));
        sub += d.substeps;
    }
    let (pf, lf) = mom(&m, &mut d);
    top.sort_by(|a, b| b.0.total_cmp(&a.0));
    println!(
        "h={h} projection={proj} n={n}: final |Δp|/|p| {:.3e}, |ΔL|/|L| {:.3e}",
        n3(pf, p0) / np,
        n3(lf, l0) / nl
    );
    println!("  sum over steps |Δp|: RK4 update {sum_int_p:.3e}, projections {sum_proj_p:.3e}; |ΔL|: RK4 {sum_int_l:.3e}, projections {sum_proj_l:.3e}");
    for t in top.iter().take(5) {
        let thm = t.2.rem_euclid(std::f64::consts::PI);
        println!("  step {:6}: RK4 update |Δp|/|p| {:.3e} |ΔL|/|L| {:.3e}  crank θ {:.4} (mod π {:.4}; π/2 = dead centre)", t.1, t.0, t.3, t.2, thm);
    }
    let _ = sub;
    let tot: f64 = top.iter().map(|t| t.0).sum();
    let top10: f64 = top.iter().take(10).map(|t| t.0).sum();
    let near: f64 = top
        .iter()
        .filter(|t| {
            (t.2.rem_euclid(std::f64::consts::PI) - std::f64::consts::FRAC_PI_2).abs() < 0.05
        })
        .map(|t| t.0)
        .sum();
    println!("  RK4-update |Δp| share: top 10 steps {:.1} %, steps within 0.05 rad of dead centre {:.1} %", 100.0 * top10 / tot, 100.0 * near / tot);
}
