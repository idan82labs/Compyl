//! `s0geom`: the collision-geometry contract (`forma_dyn::geom`) against MuJoCo's compiled
//! `geom_*`, `mesh_*`, `pair_*` and `exclude_*` arrays.

use forma_dyn::math::{add3, mul_quat, rot_vec_quat};
use forma_dyn::model::GeomType;

use super::{load, maxdiff, read_dyno, Gates};

fn quat_dist(a: &[f64], b: &[f64]) -> f64 {
    let d1 = a
        .iter()
        .zip(b)
        .fold(0.0f64, |m, (x, y)| m.max((x - y).abs()));
    let d2 = a
        .iter()
        .zip(b)
        .fold(0.0f64, |m, (x, y)| m.max((x + y).abs()));
    d1.min(d2)
}

pub fn s0geom(xml: &str, oracle: &str) -> usize {
    let m = load(xml);
    let o = read_dyno(oracle);
    let mut g = Gates { fails: 0 };
    let s = &o["sizes"];
    let ours = [
        m.geoms.len(),
        m.meshes.len(),
        m.contact_pairs.len(),
        m.contact_excludes.len(),
    ];
    let ok = ours.iter().zip(s).all(|(a, b)| *a as f64 == *b);
    g.check(
        "sizes ngeom nmesh npair nexclude",
        if ok { 0.0 } else { 1.0 },
        0.0,
        &format!("ours {ours:?}, MuJoCo {:?}", &s[..4]),
    );
    if !ok {
        return g.fails;
    }
    let ng = m.geoms.len();
    // integer fields: count mismatches
    type Field<'a> = (&'a str, Box<dyn Fn(usize) -> f64 + 'a>);
    let ints: [Field; 8] = [
        ("geom_type", Box::new(|i| m.geoms[i].gtype as i32 as f64)),
        ("geom_bodyid", Box::new(|i| m.geoms[i].body as f64)),
        ("geom_contype", Box::new(|i| m.geoms[i].contype as f64)),
        (
            "geom_conaffinity",
            Box::new(|i| m.geoms[i].conaffinity as f64),
        ),
        ("geom_condim", Box::new(|i| m.geoms[i].condim as f64)),
        ("geom_priority", Box::new(|i| m.geoms[i].priority as f64)),
        ("geom_group", Box::new(|i| m.geoms[i].group as f64)),
        (
            "geom_dataid",
            Box::new(|i| m.geoms[i].mesh.map_or(-1.0, |k| k as f64)),
        ),
    ];
    for (name, f) in &ints {
        let bad = (0..ng).filter(|&i| f(i) != o[*name][i]).count();
        g.check(&format!("{name}: mismatching geoms"), bad as f64, 0.0, "");
    }
    let mut size = 0.0f64;
    let mut pos = 0.0f64;
    let mut quat = 0.0f64;
    let mut nmesh_geoms = 0;
    for (i, ge) in m.geoms.iter().enumerate() {
        let (mut p, mut q) = (ge.pos, ge.quat);
        if ge.gtype == GeomType::Mesh {
            // MuJoCo re-centres meshes; compose our pose with its mesh offset
            nmesh_geoms += 1;
            let k = ge.mesh.expect("mesh geom has a mesh");
            let mp = [
                o["mesh_pos"][3 * k],
                o["mesh_pos"][3 * k + 1],
                o["mesh_pos"][3 * k + 2],
            ];
            let mq = [
                o["mesh_quat"][4 * k],
                o["mesh_quat"][4 * k + 1],
                o["mesh_quat"][4 * k + 2],
                o["mesh_quat"][4 * k + 3],
            ];
            p = add3(&p, &rot_vec_quat(&mp, &q));
            q = mul_quat(&q, &mq);
        } else {
            size = size.max(maxdiff(&ge.size, &o["geom_size"][3 * i..3 * i + 3]));
        }
        pos = pos.max(maxdiff(&p, &o["geom_pos"][3 * i..3 * i + 3]));
        let dq = quat_dist(&q, &o["geom_quat"][4 * i..4 * i + 4]);
        if dq > 1e-9 {
            println!(
                "  geom {i} ({}, {:?}, size {:?}): quat ours {q:?}, MuJoCo {:?}",
                ge.name,
                ge.gtype,
                ge.size,
                &o["geom_quat"][4 * i..4 * i + 4]
            );
        }
        quat = quat.max(dq);
    }
    g.check("geom_size, primitives (m)", size, 1e-12, "");
    g.check(
        "geom_pos (m)",
        pos,
        1e-12,
        &format!("{nmesh_geoms} mesh geoms composed with MuJoCo's mesh_pos/mesh_quat"),
    );
    g.check("geom_quat", quat, 1e-12, "up to sign");
    let flat = |f: &dyn Fn(&forma_dyn::model::Geom) -> Vec<f64>| -> Vec<f64> {
        m.geoms.iter().flat_map(f).collect()
    };
    g.check(
        "geom_friction",
        maxdiff(&flat(&|x| x.friction.to_vec()), &o["geom_friction"]),
        0.0,
        "",
    );
    g.check(
        "geom_solref",
        maxdiff(&flat(&|x| x.solref.to_vec()), &o["geom_solref"]),
        0.0,
        "",
    );
    g.check(
        "geom_solimp",
        maxdiff(&flat(&|x| x.solimp.to_vec()), &o["geom_solimp"]),
        0.0,
        "",
    );
    g.check(
        "geom_margin, geom_gap",
        maxdiff(&flat(&|x| vec![x.margin]), &o["geom_margin"])
            .max(maxdiff(&flat(&|x| vec![x.gap]), &o["geom_gap"])),
        0.0,
        "",
    );
    let mut bad = 0;
    for (b, &(adr, num)) in m.body_geoms.iter().enumerate() {
        if num as f64 != o["body_geomnum"][b] || (num > 0 && adr as f64 != o["body_geomadr"][b]) {
            bad += 1;
        }
    }
    g.check("body_geomadr/num: mismatching bodies", bad as f64, 0.0, "");
    // meshes: scale, and the file named by MuJoCo's spec
    let scale: Vec<f64> = m.meshes.iter().flat_map(|x| x.scale).collect();
    g.check("mesh_scale", maxdiff(&scale, &o["mesh_scale"]), 0.0, "");
    let listing = std::fs::read_to_string(format!("{oracle}.meshes")).unwrap_or_default();
    let mut bad = 0;
    for (k, line) in listing.lines().enumerate() {
        let parts: Vec<&str> = line.split('\t').collect();
        let mesh = &m.meshes[k];
        let file = std::path::Path::new(parts[1]);
        if parts[0] != mesh.name || !mesh.file.ends_with(file) || !mesh.file.is_file() {
            bad += 1;
            println!(
                "  mesh {k}: ours {} {}, MuJoCo {line}",
                mesh.name,
                mesh.file.display()
            );
        }
    }
    g.check(
        "mesh name and file: mismatches",
        bad as f64,
        0.0,
        &format!("{} meshes", m.meshes.len()),
    );
    // explicit pairs with MuJoCo's defaults applied
    let mut worst = 0.0f64;
    let mut bad = 0;
    for (k, p) in m.contact_pairs.iter().enumerate() {
        let (dim, fr, sr, srf, si, mar, gap) = p.resolved();
        if p.geom1 as f64 != o["pair_geom1"][k]
            || p.geom2 as f64 != o["pair_geom2"][k]
            || dim as f64 != o["pair_dim"][k]
        {
            bad += 1;
        }
        worst = worst
            .max(maxdiff(&fr, &o["pair_friction"][5 * k..5 * k + 5]))
            .max(maxdiff(&sr, &o["pair_solref"][2 * k..2 * k + 2]))
            .max(maxdiff(&srf, &o["pair_solreffriction"][2 * k..2 * k + 2]))
            .max(maxdiff(&si, &o["pair_solimp"][5 * k..5 * k + 5]))
            .max((mar - o["pair_margin"][k]).abs())
            .max((gap - o["pair_gap"][k]).abs());
    }
    g.check("pair geoms/condim: mismatches", bad as f64, 0.0, "");
    g.check("pair parameters", worst, 0.0, "");
    let mut bad = 0;
    for (k, e) in m.contact_excludes.iter().enumerate() {
        let sig = o["exclude_signature"][k];
        let a = ((e.body1 << 16) + e.body2) as f64;
        if sig != a {
            bad += 1;
        }
    }
    g.check("exclude body pairs: mismatches", bad as f64, 0.0, "");
    g.fails
}
