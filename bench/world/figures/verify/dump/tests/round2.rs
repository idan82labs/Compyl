//! Second verification round (figures @ cd1ce1e): failing checks on fresh inputs. Needs the
//! figure assets (`bench/world/figures/fetch_assets.sh`, `FORMA_FIGURE_ASSETS`).
//!
//! 1. The 3-SD refusal covers circumferences only: a stated length or breadth several survey
//!    SDs out is built without refusal (legs 0.95 m on a 1.75 m man: crotch height / stature
//!    0.543, ANSUR II men p95 0.506).
//! 2. The skin does not pass through the survey's own acromion point: at x = biacromial / 2
//!    (where the track's landmark sits by construction) the top of the shoulder is ≈ 2 cm above
//!    the person's acromial height (fresh rows: women +2.4 cm, men +1.9 cm median). Row used:
//!    ANSUR II female, odd id, not in the builder's held-out set.
//! 3. The shipping deformation (dual quaternion + contact pass) inverts skin at 140° elbow
//!    flexion: triangles whose normal turns more than 120° away from their bone's rotation.

use forma_figure::figure::{Figure, Prep};
use forma_figure::math::V3;
use forma_figure::quality::{self, Deformer, Method, Motion};
use forma_figure::FigureSpec;

fn prep() -> Prep {
    Prep::load_default().expect("figure assets missing: run bench/world/figures/fetch_assets.sh")
}

fn build(p: &Prep, s: &str) -> forma_figure::Result<Figure> {
    forma_figure::build(p, &FigureSpec::parse(s).expect("spec"))
}

#[test]
fn a_stated_length_five_sd_out_is_refused() {
    let p = prep();
    let r = build(&p, "male height=1.75m mass=80kg legs=0.95m");
    assert!(r.is_err(), "built without refusal: crotch height 0.95 m on a 1.75 m man (ratio 0.543)");
}

#[test]
fn shoulder_skin_passes_through_the_survey_acromion() {
    let p = prep();
    // Fresh ANSUR II row (female, 1.594 m): biacromial 0.375 m, acromial height 1.292 m (subject 15163).
    let stmt = "female age=24 height=1.5940m mass=50.5kg shoulders=0.3750m hips=0.3360m legs=0.7590m arms=0.3010m feet=0.2290m seed=1";
    let (biac, acromial_height) = (0.375, 1.292);
    let f = build(&p, stmt).expect("build");
    let sole = f.positions.iter().map(|q| q.z).fold(f64::INFINITY, f64::min);
    let mut worst: f64 = 0.0;
    for (side, sign) in [("L", 1.0), ("R", -1.0)] {
        let gh = f.skeleton.bone(&format!("upperarm01.{side}")).expect("bone").head;
        let x = biac / 2.0;
        let top = f
            .positions
            .iter()
            .filter(|q| (q.y - gh.y).abs() < 0.015 && (q.x * sign - x).abs() < 0.003)
            .map(|q| q.z)
            .fold(f64::NEG_INFINITY, f64::max);
        worst = worst.max((top - sole - acromial_height).abs());
    }
    assert!(worst <= 0.01, "skin top at the acromion x is {:.1} cm off the acromial height", worst * 100.0);
}

#[test]
fn shipping_skin_does_not_invert_at_140_deg_elbow() {
    let p = prep();
    let f = build(&p, "male age=24 height=1.92m mass=63kg").expect("build");
    let pose = quality::pose_for(&f, Motion::ElbowFlexion, 140.0);
    let el = f.skeleton.bone("lowerarm01.L").expect("bone").head;
    let posed = Deformer::new(&f).deform(&pose, Method::Contact, el);
    let mats = forma_figure::skin::matrices(&f.skeleton, &pose);
    let tris = f.tris();
    let n = |p: &[V3], t: &[u32; 3]| (p[t[1] as usize] - p[t[0] as usize]).cross(p[t[2] as usize] - p[t[0] as usize]);
    let mut flipped = 0;
    for t in &tris {
        if (f.positions[t[0] as usize] - el).length() > 0.2 {
            continue;
        }
        let dom = f.weights.of(t[0] as usize).next().map(|x| x.0).unwrap_or(0);
        let a = mats[dom].apply_vec(n(&f.positions, t));
        let b = n(&posed, t);
        if a.dot(b) < -0.5 * a.length() * b.length() {
            flipped += 1;
        }
    }
    assert_eq!(flipped, 0, "{flipped} inverted triangles at 140° elbow flexion (contact path)");
}
