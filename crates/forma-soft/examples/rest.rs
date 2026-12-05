//! Rest gate: the three scenes the borrowed solver could not settle. Stated times (from the
//! brief): cloth on a box at rest by 6 s, 0.3 kg box on a held cloth by 3 s, tablecloth by 4 s.
//! "At rest" = every particle and body slower than 1 mm/s. Then 10 s more must stay at rest,
//! and a touch (a 0.5 m/s poke of one particle) must wake the object.
use forma_soft::material::Fabric;
use forma_soft::scenes::{self, Scene};
use forma_soft::V3;

fn speed(s: &Scene<f64>) -> f64 {
    let c = s.world.max_speed();
    let b = s
        .rigid
        .bodies
        .iter()
        .filter(|b| !b.kinematic)
        .map(|b| b.pose.v.norm())
        .fold(0.0, f64::max);
    c.max(b)
}

fn run(name: &str, mut s: Scene<f64>, stated: f64) {
    let dt = s.dt;
    let mut t = 0.0;
    let mut first_rest: Option<f64> = None;
    while t < stated + 6.0 {
        s.step();
        t += dt;
        let v = speed(&s);
        if v < 1e-3 {
            if first_rest.is_none() {
                first_rest = Some(t);
            }
        } else {
            first_rest = None;
        }
        if first_rest.is_some() && t >= stated {
            break;
        }
    }
    let at_stated = speed(&s);
    let rest_t = first_rest;
    // hold 10 s
    let mut worst: f64 = 0.0;
    for _ in 0..(10.0 / dt) as usize {
        s.step();
        worst = worst.max(speed(&s));
    }
    let asleep = (0..s.world.model.objects.len()).all(|o| s.world.is_asleep(o));
    // touch
    let mid = s.world.model.n() / 2;
    s.world.poke(mid, V3::new(0.0, 0.0, 0.5));
    s.step();
    let woke = !s.world.is_asleep(s.world.model.object_of[mid] as usize) && speed(&s) > 1e-3;
    println!("{name}: rest (<1 mm/s, sustained) from t = {} (stated {stated} s), speed after loop {at_stated:.2e} m/s; max speed over the next 10 s {worst:.2e} m/s; asleep {asleep}; woke when touched {woke}",
        rest_t.map(|v| format!("{v:.2} s")).unwrap_or("never".into()));
}

fn main() {
    let cotton = Fabric::cotton();
    run(
        "drape_box (49x49)",
        scenes::drape_box(49, &cotton, true),
        6.0,
    );
    run(
        "box_on_held_cloth (41x41)",
        scenes::box_on_held_cloth(41, &cotton),
        3.0,
    );
    run(
        "tablecloth (73x57)",
        scenes::tablecloth(73, &cotton, true),
        4.0,
    );
}
