//! Engine bodies from asset records: the measured mass properties, the collision proxy and
//! the normalised mesh, in the asset frame (origin at the base centre, Z up).

use std::sync::Arc;

use super::record::{v3, AssetRecord};
use crate::math::{Pose, M3, V3};
use crate::types::{
    Body, BodyKind, ColliderShape, MassProps, PhysMaterial, Provenance, TriMeshData,
};
use crate::world::materials;

/// Physical surface material for a category (friction/restitution only; mass comes from
/// the record).
pub fn surface_material(category: &str) -> PhysMaterial {
    let word = match category {
        "chair" | "stool" | "bench" | "coffee_table" | "side_table" | "desk" | "dining_table"
        | "shelving" | "cabinet" | "utensil" | "box" | "barrel" | "floor_clock" | "screen"
        | "door" | "ladder" | "book" => "wood",
        "sofa" | "ottoman" | "bed" | "pillow" | "rug" | "bag" => "fabric",
        "tableware" | "vase" | "planter" | "figurine" => "ceramic",
        "cookware" | "hand_tool" | "workshop" | "street_light" | "garden_tool" | "rack"
        | "cart" => "steel",
        "bottle" => "glass",
        "shoe" => "leather",
        "produce" | "baked_food" => "wood",
        _ => "plastic",
    };
    materials::find(word).unwrap_or_else(materials::assumed_default)
}

/// Collider of the record's proxy (asset frame).
pub fn proxy_collider(rec: &AssetRecord) -> ColliderShape {
    let parts: Vec<ColliderShape> = rec
        .collision
        .parts
        .iter()
        .map(|p| ColliderShape::Convex {
            points: p.iter().map(|q| v3(*q)).collect(),
        })
        .collect();
    match parts.len() {
        1 => parts.into_iter().next().unwrap_or(ColliderShape::TriMesh),
        _ => ColliderShape::Compound(parts.into_iter().map(|s| (Pose::IDENTITY, s)).collect()),
    }
}

/// Mass properties from the record.
pub fn mass_props(rec: &AssetRecord) -> MassProps {
    let i = rec.inertia_full;
    MassProps {
        mass: rec.mass.value.max(1e-6),
        volume: rec.volume.value,
        com_local: v3(rec.com),
        inertia_local: M3::from_cols(
            V3::new(i[0], i[1], i[2]),
            V3::new(i[3], i[4], i[5]),
            V3::new(i[6], i[7], i[8]),
        ),
        how: Provenance::Estimated {
            reason: "DENSITY_PRIOR".into(),
        },
    }
}

/// A body for an asset instance at `pose` (`world_from_asset`).
pub fn asset_body(
    name: &str,
    rec: &AssetRecord,
    mesh: Arc<TriMeshData>,
    pose: Pose,
    kind: BodyKind,
) -> Body {
    Body {
        name: name.to_string(),
        kind,
        mesh,
        rest: pose,
        collider: if kind == BodyKind::Dynamic {
            proxy_collider(rec)
        } else {
            ColliderShape::TriMesh
        },
        mass: mass_props(rec),
        material: surface_material(&rec.category),
        notes: vec![format!("ASSET {}", rec.id)],
    }
}

/// A static box (floor, wall) spanning `lo..hi`.
pub fn static_box(name: &str, lo: V3, hi: V3, material: &str) -> Body {
    let half = (hi - lo) * 0.5;
    let c = (hi + lo) * 0.5;
    Body {
        name: name.to_string(),
        kind: BodyKind::Static,
        mesh: Arc::new(crate::world::box_mesh(half)),
        rest: Pose::from_translation(c),
        collider: ColliderShape::Box { half },
        mass: MassProps {
            mass: 0.0,
            volume: 8.0 * half.x * half.y * half.z,
            com_local: V3::ZERO,
            inertia_local: M3::ZERO,
            how: Provenance::Exact,
        },
        material: materials::find(material).unwrap_or_else(materials::assumed_default),
        notes: Vec::new(),
    }
}
