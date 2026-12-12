//! Constant-material scenes render bit-identically to the renderer before the materials track
//! (film/2, textures, HDRI, render hints, Principled v2 options). The hashes below were taken
//! from `world/main-dev` at d0e729c, before any change, with this same test body; every
//! change of the materials track keeps them (new behaviour is opt-in through film/2 fields
//! and render hints that these v1 scenes do not set).

use forma_render::{scenes, Backend, Denoise, RenderSettings, Renderer, Tier};

/// FNV-1a over the bit patterns of the linear colour, albedo, normal, depth and id passes.
fn hash(o: &forma_render::RenderOutput) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let mut eat = |x: u32| {
        for b in x.to_le_bytes() {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    for p in o.color.iter().chain(&o.albedo).chain(&o.normal) {
        for c in p {
            eat(c.to_bits());
        }
    }
    for d in &o.depth {
        eat(d.to_bits());
    }
    for &i in &o.object_id {
        eat(i);
    }
    h
}

const GOLDEN: &[(&str, u64)] = &[
    ("cornell", 0xfd71797651e39e67),
    ("character", 0xcf49c24ff7028072),
    ("sun", 0x29de113bf04a0228),
    ("point", 0xa40cc28c0669286a),
    ("spot", 0x02e2c89bbc057938),
    ("area", 0x789f6029b0c8c658),
    ("ellipse", 0xfb02af05f8e91ebd),
    ("world", 0xf5e2e6dc8b85d9a6),
    ("furnace", 0x87c3b00335ee3057),
];

#[test]
fn constant_material_scenes_are_bit_identical_to_main_dev() {
    let r = Renderer::new(Backend::Cpu).expect("cpu backend");
    let mut bad = Vec::new();
    for &(name, want) in GOLDEN {
        let scene = scenes::by_name(name, 48, 32).expect("built-in scene");
        let prep = r.prepare(&scene).expect("prepare");
        let mut s = RenderSettings::tier(Tier::Preview);
        s.spp = 8;
        s.seed = 7;
        s.denoise = Denoise::None;
        let o = r.render(&prep, &s).expect("render");
        let got = hash(&o);
        println!("(\"{name}\", 0x{got:016x}),");
        if got != want {
            bad.push(format!("{name}: 0x{got:016x} != 0x{want:016x}"));
        }
    }
    assert!(bad.is_empty(), "render changed: {bad:?}");
}
