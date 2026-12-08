use bevy::prelude::*;
use bevy_pg_core::prelude::AABB;
use serde::{Deserialize, Serialize};

#[derive(Serialize, Deserialize, Clone, Debug)]
pub struct BVH {
    pub(crate) data: Vec<BVHNode>
}
impl BVH {
    pub(crate) fn empty() -> Self {
        BVH {data: Vec::new()}
    } 
    /// The XZ extent of all the boxes (None: no boxes).
    pub(crate) fn extent(&self) -> Option<(Vec2, Vec2)> {
        let mut nodes = self.data.iter();
        let first = nodes.next()?;
        let (mut lo, mut hi) = (Vec2::new(first.aabb.min_x, first.aabb.min_z), Vec2::new(first.aabb.max_x, first.aabb.max_z));
        for node in nodes {
            lo = lo.min(Vec2::new(node.aabb.min_x, node.aabb.min_z));
            hi = hi.max(Vec2::new(node.aabb.max_x, node.aabb.max_z));
        }
        Some((lo, hi))
    }

    /// Moves every box by `by` (x, z).
    pub(crate) fn translate(&mut self, by: Vec2) {
        for node in &mut self.data {
            node.aabb.min_x += by.x;
            node.aabb.max_x += by.x;
            node.aabb.min_z += by.y;
            node.aabb.max_z += by.y;
        }
    }

    /// Drops a polygon from every leaf. Boxes keep their size, so the tree stays valid.
    pub(crate) fn remove_polygon(&mut self, id: u32) {
        for node in &mut self.data {
            if let BHVType::Leaf(polygons) = &mut node.typ {
                polygons.retain(|p| *p != id);
            }
        }
    }

    pub(crate) fn reinsert_polygon(&mut self, id: u32, outline: &[Vec2]) {
        if outline.len() < 3 {
            return;
        }
        for node in &mut self.data {
            if let BHVType::Leaf(polygons) = &mut node.typ {
                let touches = (1..outline.len() - 1).any(|i| {
                    aabb_intersects_triangle(&node.aabb, outline[0], outline[i], outline[i + 1])
                });
                let present = polygons.contains(&id);
                match (touches, present) {
                    (true, false) => polygons.push(id),
                    (false, true) => polygons.retain(|p| *p != id),
                    _ => {}
                }
            }
        }
    }


}

#[derive(Serialize, Deserialize, Clone, Debug)]
pub(crate) enum BHVType {
    Branch(Vec<u32>), // Nodes
    Leaf(Vec<u32>)    // Navmesh Polygons
}

#[derive(Serialize, Deserialize, Clone, Debug)]
pub struct BVHNode {
    pub id:   u32,
    pub aabb: AABB, 
    pub typ:  BHVType
}

const BVH_PAD: f32 = 1e-3;

pub(crate) fn aabb_intersects_triangle(aabb: &AABB, p0: Vec2, p1: Vec2, p2: Vec2) -> bool {
    let (min_x, max_x) = (aabb.min_x - BVH_PAD, aabb.max_x + BVH_PAD);
    let (min_z, max_z) = (aabb.min_z - BVH_PAD, aabb.max_z + BVH_PAD);

    let inside = |p: Vec2| p.x >= min_x && p.x <= max_x && p.y >= min_z && p.y <= max_z;
    if inside(p0) || inside(p1) || inside(p2) {
        return true;
    }

    let aabb_edges = [
        (Vec2::new(min_x, min_z), Vec2::new(max_x, min_z)),
        (Vec2::new(max_x, min_z), Vec2::new(max_x, max_z)),
        (Vec2::new(max_x, max_z), Vec2::new(min_x, max_z)),
        (Vec2::new(min_x, max_z), Vec2::new(min_x, min_z)),
    ];
    let triangle_edges = [(p0, p1), (p1, p2), (p2, p0)];
    for &(a1, a2) in &aabb_edges {
        for &(t1, t2) in &triangle_edges {
            if segments_intersect(a1, a2, t1, t2) {
                return true;
            }
        }
    }

    let center = Vec2::new((min_x + max_x) / 2.0, (min_z + max_z) / 2.0);
    point_in_triangle(center, p0, p1, p2)
}


fn segments_intersect(a1: Vec2, a2: Vec2, b1: Vec2, b2: Vec2) -> bool {
    let d1 = sign((b2 - b1).perp_dot(a1 - b1));
    let d2 = sign((b2 - b1).perp_dot(a2 - b1));
    let d3 = sign((a2 - a1).perp_dot(b1 - a1));
    let d4 = sign((a2 - a1).perp_dot(b2 - a1));
    
    if d1 != d2 && d3 != d4 {
        return true;
    }
    
    // Check for collinear overlapping segments
    if d1 == 0 && on_segment(b1, a1, b2) { return true; }
    if d2 == 0 && on_segment(b1, a2, b2) { return true; }
    if d3 == 0 && on_segment(a1, b1, a2) { return true; }
    if d4 == 0 && on_segment(a1, b2, a2) { return true; }
    
    false
}

fn sign(val: f32) -> i32 {
    if val > 1e-6 { 1 } else if val < -1e-6 { -1 } else { 0 }
}

fn on_segment(p: Vec2, q: Vec2, r: Vec2) -> bool {
    q.x <= p.x.max(r.x) && q.x >= p.x.min(r.x) &&
    q.y <= p.y.max(r.y) && q.y >= p.y.min(r.y)
}

fn point_in_triangle(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool {
    let d1 = sign((b - a).perp_dot(p - a));
    let d2 = sign((c - b).perp_dot(p - b));
    let d3 = sign((a - c).perp_dot(p - c));
    
    let has_neg = d1 < 0 || d2 < 0 || d3 < 0;
    let has_pos = d1 > 0 || d2 > 0 || d3 > 0;
    
    !(has_neg && has_pos)
}
