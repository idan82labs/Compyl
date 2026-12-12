//! `charness cover SCENE.xml...`: whether the reference narrowphase covers a model: steps it
//! 2 s from its first keyframe (or the default pose) under MuJoCo's profile and reports the
//! first unsupported pair, or the contact statistics.

use forma_dyn::contact::reference::ReferenceContacts;
use forma_dyn::{forward, mjcf, Data};

pub fn cover(a: &[String]) {
    for xml in a {
        let mj = forma_dyn::model::ContactProfile::mujoco_defaults();
        let m = match mjcf::load_file_with(xml, &mj) {
            Ok(m) => m,
            Err(e) => {
                println!("{xml}: load error {e}");
                continue;
            }
        };
        let mut types = std::collections::BTreeMap::new();
        for g in &m.geoms {
            if g.contype != 0 || g.conaffinity != 0 {
                *types.entry(format!("{:?}", g.gtype)).or_insert(0) += 1;
            }
        }
        let mut d = Data::new(&m);
        if let Some(k) = m.keyframes.first() {
            d.qpos.copy_from_slice(&k.qpos);
        }
        let mut src = ReferenceContacts::new();
        let n = (2.0 / m.opt.timestep) as usize;
        let mut res = Ok(());
        let mut ncon = 0;
        let mut pairs = std::collections::BTreeMap::new();
        for _ in 0..n {
            if let Err(e) = forward::step_with(&m, &mut d, &mut src) {
                res = Err(e);
                break;
            }
            ncon = ncon.max(d.contacts.len());
            for c in &d.contacts {
                let k = format!("{}–{}", m.geoms[c.geom[0]].gtype.name(), m.geoms[c.geom[1]].gtype.name());
                *pairs.entry(k).or_insert(0usize) += 1;
            }
        }
        println!(
            "{}: collidable geoms {types:?}; {}",
            xml.rsplit("menagerie/").next().unwrap_or(xml),
            match res {
                Ok(()) => format!("2 s OK, up to {ncon} contacts; contact-steps by pair {pairs:?}"),
                Err(e) => format!("stops: {e}"),
            }
        );
    }
}
