//! Automatic navmesh obstacles from scene objects.
//!
//! Every scene object (`EditorAsset::Scene`) gets a collider built from its own render mesh, in
//! its own transform, so rotation and scale are always right. Recast then decides walkability
//! from the geometry: a dock or path deck within step height of the ground extends the terrain
//! navmesh, walls and trunks block it, unreachable tops (roofs) end up as islands that are
//! removed. For the water navmesh every object blocks boats where its triangles come down near
//! the waterline, so a dock blocks boats while a high bridge does not.
//!
//! Objects lower than the terrain's `walkable_climb` (grass, flowers, pebbles) are skipped:
//! people step over them anyway, and it keeps generation fast.
//!
//! Exceptions go in an optional JSON file (`PGNavPlugin::nav_overrides`, e.g.
//! `terrain/nav.overrides.json` in the game's assets). The first rule whose `contains` is part of
//! the object's name wins:
//!
//! ```json
//! { "rules": [
//!     { "contains": "SM_Env_Reeds", "water": false },
//!     { "contains": "SM_Env_Tree",  "shape": "hull" },
//!     { "contains": "SM_Prop_Flag", "shape": "none" }
//! ] }
//! ```
//!
//! `shape`: `"mesh"` (default, exact), `"hull"` (convex hull: faster, fills concave parts),
//! `"box"` (bounding box), `"deck"` (the mesh up to its deck: a dock without its posts),
//! `"trunk"` (the mesh up to TRUNK_HEIGHT over its foot: a tree's trunk, not its crown) or
//! `"none"` (ignored). `terrain` / `water` (default true): whether the
//! object takes part in that navmesh. A rule also overrides the low-object skip.

use avian3d::prelude::{Collider, Rotation};
use bevy::mesh::{Indices, Mesh, VertexAttributeValues};
use bevy::prelude::*;
use serde::{Deserialize, Serialize};

/// Collider shape for a scene object.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum NavShape {
    /// The render mesh's triangles: exact.
    #[default]
    Mesh,
    /// Convex hull of the render mesh: cheaper, but fills concave parts (arches, U shapes).
    Hull,
    /// The mesh's bounding box.
    Box,
    /// Not an obstacle at all.
    None,
    /// For the terrain navmesh, the mesh without what rises above its deck (its largest level
    /// up-facing surface): a dock without its posts, so no one stands on a post (the water
    /// navmesh has the whole mesh, posts and all). See `deck_only`.
    Deck,
    /// For the terrain navmesh, the mesh up to TRUNK_HEIGHT over its lowest point (`trunk_only`):
    /// a tree's trunk, so people go round it, without its crown, where the bake found flat
    /// tops to stand on 4-12 up (the southern trees, navcheck 2026-12-25).
    Trunk,
}

#[derive(Serialize, Deserialize, Clone, Debug)]
pub struct NavOverrideRule {
    /// Applies to objects whose name contains this text.
    pub contains: String,
    #[serde(default)]
    pub shape: NavShape,
    #[serde(default = "default_true")]
    pub terrain: bool,
    #[serde(default = "default_true")]
    pub water: bool,
}

fn default_true() -> bool { true }

#[derive(Serialize, Deserialize, Clone, Debug, Default, Asset, TypePath)]
pub struct NavOverrides {
    pub rules: Vec<NavOverrideRule>,
}

impl NavOverrides {
    pub fn rule_for(&self, name: &str) -> Option<&NavOverrideRule> {
        self.rules.iter().find(|r| !r.contains.is_empty() && name.contains(&r.contains))
    }
}

/// What a scene object becomes for navmesh generation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavObjectPlan {
    pub shape: NavShape,
    pub terrain: bool,
    pub water: bool,
}

/// Decides how an object takes part. `height` is its world-space height; objects not taller
/// than `min_height` (the step height) are skipped unless a rule mentions them.
pub fn plan_object(name: &str, height: f32, min_height: f32, overrides: &NavOverrides) -> Option<NavObjectPlan> {
    let plan = match overrides.rule_for(name) {
        Some(rule) => NavObjectPlan { shape: rule.shape, terrain: rule.terrain, water: rule.water },
        None if height <= min_height => return None,
        None => NavObjectPlan { shape: NavShape::Mesh, terrain: true, water: true },
    };
    (plan.shape != NavShape::None && (plan.terrain || plan.water)).then_some(plan)
}

/// The collider for `shape`, in the mesh's own (local) space.
pub fn collider_for(mesh: &Mesh, shape: NavShape) -> Option<Collider> {
    match shape {
        // (A deck's cut by `deck_only` first, which needs the object's up; uncut, the mesh.)
        NavShape::Mesh | NavShape::Deck | NavShape::Trunk => Collider::trimesh_from_mesh(mesh).or_else(|| Collider::convex_hull_from_mesh(mesh)),
        NavShape::Hull => Collider::convex_hull_from_mesh(mesh),
        NavShape::Box => {
            let (min, max) = local_bounds(mesh)?;
            let size = (max - min).max(Vec3::splat(0.01));
            Some(Collider::compound(vec![(
                (min + max) * 0.5,
                Rotation::IDENTITY,
                Collider::cuboid(size.x, size.y, size.z),
            )]))
        }
        NavShape::None => None,
    }
}

fn local_bounds(mesh: &Mesh) -> Option<(Vec3, Vec3)> {
    let Some(VertexAttributeValues::Float32x3(positions)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION) else { return None };
    let first = Vec3::from(*positions.first()?);
    Some(positions.iter().fold((first, first), |(lo, hi), p| (lo.min(Vec3::from(*p)), hi.max(Vec3::from(*p)))))
}

/// An object narrower than this (world units) both ways across is no obstacle unless a rule
/// names it: a torch post, a stake, a thin pole (tall, but a walker passes it by; as an
/// obstacle the navmesh got a hole round each, the agent radius wide, that the way went round).
pub const SMALL_FOOTPRINT: f32 = 0.6;

/// The object's width across (world units, x and z: its turn and scale applied).
pub fn world_footprint(mesh: &Mesh, transform: &GlobalTransform) -> Vec2 {
    let Some(VertexAttributeValues::Float32x3(positions)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION) else { return Vec2::ZERO };
    let (mut lo, mut hi) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
    for p in positions {
        let w = transform.transform_point(Vec3::from(*p)).xz();
        (lo, hi) = (lo.min(w), hi.max(w));
    }
    if positions.is_empty() { Vec2::ZERO } else { hi - lo }
}

/// The mesh's triangles in world space.
pub fn world_triangles(mesh: &Mesh, transform: &GlobalTransform) -> Vec<[Vec3; 3]> {
    let Some(VertexAttributeValues::Float32x3(positions)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION) else { return Vec::new() };
    let world: Vec<Vec3> = positions.iter().map(|p| transform.transform_point(Vec3::from(*p))).collect();
    let indices: Vec<usize> = match mesh.indices() {
        Some(Indices::U16(i)) => i.iter().map(|&v| v as usize).collect(),
        Some(Indices::U32(i)) => i.iter().map(|&v| v as usize).collect(),
        None => (0..world.len()).collect(),
    };
    indices
        .chunks_exact(3)
        .filter_map(|t| Some([*world.get(t[0])?, *world.get(t[1])?, *world.get(t[2])?]))
        .collect()
}

/// Up-facing surfaces are put at their level to this (mesh units) to find the deck,
const DECK_STEP: f32 = 0.05;
/// and what reaches higher than this over it is cut away.
const DECK_ABOVE: f32 = 0.15;

/// `mesh` without the triangles that rise above its deck: the level (along `up`, the world's up
/// in the mesh's own space) with the most up-facing area. A dock's planks stay, and its beams
/// and piles below them; its posts' tops and sides above the planks go. None: no deck found.
/// How high (world units) a `trunk` is kept over its foot: above a person's head.
pub const TRUNK_HEIGHT: f32 = 2.5;

/// The mesh's triangles wholly within TRUNK_HEIGHT of its lowest point along `up` (the world's
/// up in the mesh's own space, its length the inverse of the object's scale): its trunk. None if
/// nothing's left.
pub fn trunk_only(mesh: &Mesh, up: Vec3) -> Option<Mesh> {
    let Some(VertexAttributeValues::Float32x3(positions)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION) else { return None };
    let along = up.length();
    let up = up.try_normalize()?;
    let points: Vec<Vec3> = positions.iter().map(|p| Vec3::from(*p)).collect();
    let indices: Vec<u32> = match mesh.indices() {
        Some(Indices::U16(i)) => i.iter().map(|&v| v as u32).collect(),
        Some(Indices::U32(i)) => i.clone(),
        None => (0..points.len() as u32).collect(),
    };
    let foot = points.iter().map(|p| p.dot(up)).fold(f32::MAX, f32::min);
    let top = foot + TRUNK_HEIGHT * along;
    let kept: Vec<u32> = indices.chunks_exact(3).filter(|t| t.iter().all(|&v| points.get(v as usize).is_some_and(|p| p.dot(up) <= top))).flatten().copied().collect();
    if kept.is_empty() {
        return None;
    }
    let mut out = Mesh::new(bevy::mesh::PrimitiveTopology::TriangleList, bevy::asset::RenderAssetUsages::default());
    out.insert_attribute(Mesh::ATTRIBUTE_POSITION, points.iter().map(|p| p.to_array()).collect::<Vec<_>>());
    out.insert_indices(Indices::U32(kept));
    Some(out)
}

pub fn deck_only(mesh: &Mesh, up: Vec3) -> Option<Mesh> {
    let Some(VertexAttributeValues::Float32x3(positions)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION) else { return None };
    let up = up.try_normalize()?;
    let points: Vec<Vec3> = positions.iter().map(|p| Vec3::from(*p)).collect();
    let indices: Vec<u32> = match mesh.indices() {
        Some(Indices::U16(i)) => i.iter().map(|&v| v as u32).collect(),
        Some(Indices::U32(i)) => i.clone(),
        None => (0..points.len() as u32).collect(),
    };
    let tris: Vec<[u32; 3]> = indices.chunks_exact(3).filter(|t| t.iter().all(|&v| (v as usize) < points.len())).map(|t| [t[0], t[1], t[2]]).collect();
    let corner = |t: &[u32; 3], k: usize| points[t[k] as usize];
    let mut levels: std::collections::HashMap<i64, f32> = std::collections::HashMap::new();
    for t in &tris {
        let n = (corner(t, 1) - corner(t, 0)).cross(corner(t, 2) - corner(t, 0));
        let area = n.length() * 0.5;
        if area <= 0.0 || n.normalize().dot(up) < 0.9 {
            continue;
        }
        let h = (corner(t, 0) + corner(t, 1) + corner(t, 2)).dot(up) / 3.0;
        *levels.entry((h / DECK_STEP).round() as i64).or_default() += area;
    }
    let deck = levels.into_iter().max_by(|a, b| a.1.total_cmp(&b.1))?.0 as f32 * DECK_STEP;
    let kept: Vec<u32> = tris.iter().filter(|t| (0..3).all(|k| corner(t, k).dot(up) <= deck + DECK_ABOVE)).flatten().copied().collect();
    if kept.is_empty() {
        return None;
    }
    let mut out = Mesh::new(bevy::mesh::PrimitiveTopology::TriangleList, bevy::asset::RenderAssetUsages::default());
    out.insert_attribute(Mesh::ATTRIBUTE_POSITION, points.iter().map(|p| p.to_array()).collect::<Vec<_>>());
    out.insert_indices(Indices::U32(kept));
    Some(out)
}

/// World-space height (max y - min y) of a mesh.
pub fn world_height(mesh: &Mesh, transform: &GlobalTransform) -> f32 {
    let Some(VertexAttributeValues::Float32x3(positions)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION) else { return 0.0 };
    let (lo, hi) = positions.iter().fold((f32::MAX, f32::MIN), |(lo, hi), p| {
        let y = transform.transform_point(Vec3::from(*p)).y;
        (lo.min(y), hi.max(y))
    });
    if hi >= lo { hi - lo } else { 0.0 }
}

/// Marks as blocked (false) every mask cell a triangle's ground footprint touches: cells whose
/// centre is inside it, plus cells its edges pass through, so thin walls and posts (whose
/// footprint is a sliver) still block. The mask covers `origin + (c, r) * cell`, `cols` wide.
pub fn stamp_footprint(mask: &mut [bool], cols: usize, rows: usize, origin: Vec2, cell: f32, tri: [Vec2; 3]) {
    let to_cell = |p: Vec2| ((p - origin) / cell).floor();
    let mut mark = |c: f32, r: f32| {
        if c >= 0.0 && r >= 0.0 && (c as usize) < cols && (r as usize) < rows {
            mask[r as usize * cols + c as usize] = false;
        }
    };

    // Edges, sampled finer than the cells.
    for i in 0..3 {
        let (a, b) = (tri[i], tri[(i + 1) % 3]);
        let steps = ((b - a).length() / (cell * 0.5)).ceil().max(1.0) as usize;
        for s in 0..=steps {
            let p = to_cell(a.lerp(b, s as f32 / steps as f32));
            mark(p.x, p.y);
        }
    }

    // Interior: cell centres inside the triangle.
    let lo = to_cell(tri[0].min(tri[1]).min(tri[2])).max(Vec2::ZERO);
    let hi = to_cell(tri[0].max(tri[1]).max(tri[2])).min(Vec2::new(cols as f32 - 1.0, rows as f32 - 1.0));
    let cross = |o: Vec2, a: Vec2, b: Vec2| (a - o).perp_dot(b - o);
    let mut r = lo.y;
    while r <= hi.y {
        let mut c = lo.x;
        while c <= hi.x {
            let p = origin + (Vec2::new(c, r) + 0.5) * cell;
            let (d0, d1, d2) = (cross(tri[0], tri[1], p), cross(tri[1], tri[2], p), cross(tri[2], tri[0], p));
            let inside = (d0 >= 0.0 && d1 >= 0.0 && d2 >= 0.0) || (d0 <= 0.0 && d1 <= 0.0 && d2 <= 0.0);
            if inside {
                mark(c, r);
            }
            c += 1.0;
        }
        r += 1.0;
    }
}


#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn low_objects_are_skipped_unless_a_rule_names_them() {
        let none = NavOverrides::default();
        assert_eq!(plan_object("SM_Env_Grass_01", 0.3, 0.5, &none), None);
        assert_eq!(
            plan_object("SM_Bld_Base_01", 6.0, 0.5, &none),
            Some(NavObjectPlan { shape: NavShape::Mesh, terrain: true, water: true })
        );

        let rules: NavOverrides = serde_json::from_str(
            r#"{ "rules": [
                { "contains": "Reeds", "water": false },
                { "contains": "Flag", "shape": "none" },
                { "contains": "Grass_Large", "shape": "hull" }
            ] }"#,
        )
        .unwrap();
        assert_eq!(plan_object("SM_Env_Reeds_01", 1.0, 0.5, &rules).unwrap().water, false);
        assert_eq!(plan_object("SM_Prop_Flag_01", 4.0, 0.5, &rules), None);
        assert_eq!(
            plan_object("SM_Env_Grass_Large_01", 0.3, 0.5, &rules).unwrap().shape,
            NavShape::Hull,
            "a rule includes even a low object"
        );
    }

    #[test]
    fn thin_wall_footprint_still_blocks_cells() {
        // A wall seen from above: a sliver along x, almost no depth.
        let (cols, rows) = (10, 10);
        let mut mask = vec![true; cols * rows];
        let tri = [Vec2::new(1.0, 5.0), Vec2::new(8.0, 5.0), Vec2::new(8.0, 5.001)];
        stamp_footprint(&mut mask, cols, rows, Vec2::ZERO, 1.0, tri);
        for c in 1..=8 {
            assert!(!mask[5 * cols + c], "cell {c} along the wall is blocked");
        }
        assert!(mask[2 * cols + 4], "cells away from the wall stay water");
    }

    #[test]
    fn big_triangle_blocks_its_interior() {
        let (cols, rows) = (10, 10);
        let mut mask = vec![true; cols * rows];
        stamp_footprint(&mut mask, cols, rows, Vec2::ZERO, 1.0, [Vec2::new(0.0, 0.0), Vec2::new(9.0, 0.0), Vec2::new(0.0, 9.0)]);
        assert!(!mask[2 * cols + 2], "inside");
        assert!(mask[8 * cols + 8], "outside the hypotenuse");
    }

    #[test]
    fn a_deck_keeps_its_planks_and_loses_its_posts() {
        // Z up (as the docks' models): a 4 x 4 deck at z 0.1, a post's top at 0.8 and a wall up
        // its side, a beam below at -0.5.
        let quad = |z: f32, x0: f32, x1: f32, y0: f32, y1: f32| [[x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y0, z], [x1, y1, z], [x0, y1, z]];
        let mut p: Vec<[f32; 3]> = Vec::new();
        p.extend(quad(0.1, -2.0, 2.0, -2.0, 2.0));
        p.extend(quad(0.8, 1.6, 1.8, 1.6, 1.8));
        p.extend([[1.6, 1.6, 0.1], [1.8, 1.6, 0.1], [1.8, 1.6, 0.8]]);
        p.extend(quad(-0.5, -2.0, 2.0, -0.2, 0.2));
        let mut mesh = Mesh::new(bevy::mesh::PrimitiveTopology::TriangleList, bevy::asset::RenderAssetUsages::default());
        mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, p);
        let deck = deck_only(&mesh, Vec3::Z).unwrap();
        let Some(Indices::U32(kept)) = deck.indices() else { panic!() };
        assert_eq!(kept.len(), 12, "the deck's two triangles and the beam's two: the post's top and side gone");
    }

    #[test]
    fn a_trunk_keeps_its_foot_and_loses_its_crown() {
        // Z up, scale 2 (the world's up in the mesh's space: 0.5 long): a trunk wall from z 0 to
        // 1 (2 in the world) and a flat crown at z 3 (6 in the world).
        let mut p: Vec<[f32; 3]> = vec![[0.0, 0.0, 0.0], [0.3, 0.0, 0.0], [0.3, 0.0, 1.0]];
        p.extend([[-2.0, -2.0, 3.0], [2.0, -2.0, 3.0], [2.0, 2.0, 3.0]]);
        let mut mesh = Mesh::new(bevy::mesh::PrimitiveTopology::TriangleList, bevy::asset::RenderAssetUsages::default());
        mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, p);
        let trunk = trunk_only(&mesh, Vec3::Z * 0.5).unwrap();
        let Some(Indices::U32(kept)) = trunk.indices() else { panic!() };
        assert_eq!(kept, &vec![0, 1, 2], "the trunk only");
        assert_eq!(serde_json::from_str::<NavShape>("\"trunk\"").unwrap(), NavShape::Trunk);
    }

    #[test]
    fn box_collider_is_built_from_mesh_bounds() {
        let mesh = Cuboid::new(2.0, 4.0, 6.0).mesh().build();
        assert!(collider_for(&mesh, NavShape::Box).is_some());
        assert!(collider_for(&mesh, NavShape::Mesh).is_some());
        assert!(collider_for(&mesh, NavShape::None).is_none());
    }
}
