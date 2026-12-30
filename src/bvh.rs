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

    /// A quadtree over `triangles` (polygon id, XZ corners) in `aabb`: node 0 is the root, a
    /// box split in four until it holds at most LEAF_MAX triangles (or MAX_DEPTH is reached, or
    /// splitting doesn't thin it: many triangles meeting at a point). A triangle goes in every
    /// leaf its box touches. Was a flat 4x4 grid: ~1350 triangles per leaf on a map tile, each
    /// tried by has_point (move_task's worst cost in Tracy).
    pub(crate) fn build(triangles: &[(u32, [Vec2; 3])], aabb: AABB) -> Self {
        let mut bvh = BVH::empty();
        if !triangles.is_empty() {
            bvh.build_node(triangles, aabb, (0..triangles.len()).collect(), 0);
        }
        bvh
    }

    fn build_node(&mut self, triangles: &[(u32, [Vec2; 3])], aabb: AABB, members: Vec<usize>, depth: u32) -> u32 {
        const LEAF_MAX: usize = 16;
        const MAX_DEPTH: u32 = 12;
        let id = self.data.len() as u32;
        let leaf = |members: &[usize]| BHVType::Leaf(members.iter().map(|&i| triangles[i].0).collect());
        self.data.push(BVHNode { id, aabb, typ: BHVType::Leaf(Vec::new()) });
        if members.len() <= LEAF_MAX || depth >= MAX_DEPTH {
            self.data[id as usize].typ = leaf(&members);
            return id;
        }
        let (mx, mz) = ((aabb.min_x + aabb.max_x) * 0.5, (aabb.min_z + aabb.max_z) * 0.5);
        let quarters = [
            AABB { min_x: aabb.min_x, max_x: mx, min_z: aabb.min_z, max_z: mz },
            AABB { min_x: mx, max_x: aabb.max_x, min_z: aabb.min_z, max_z: mz },
            AABB { min_x: aabb.min_x, max_x: mx, min_z: mz, max_z: aabb.max_z },
            AABB { min_x: mx, max_x: aabb.max_x, min_z: mz, max_z: aabb.max_z },
        ];
        let parts: Vec<Vec<usize>> = quarters
            .iter()
            .map(|q| {
                members
                    .iter()
                    .copied()
                    .filter(|&i| {
                        let [a, b, c] = triangles[i].1;
                        aabb_intersects_triangle(q, a, b, c)
                    })
                    .collect()
            })
            .collect();
        if parts.iter().all(|p| p.len() == members.len()) {
            self.data[id as usize].typ = leaf(&members);
            return id;
        }
        drop(members);
        // (Empty quarters stay, as empty leaves: a moved polygon can be put in them.)
        let children: Vec<u32> = quarters
            .into_iter()
            .zip(parts)
            .map(|(q, part)| self.build_node(triangles, q, part, depth + 1))
            .collect();
        self.data[id as usize].typ = BHVType::Branch(children);
        id
    }

    /// A tree (node 0 a branch), or the old flat list of leaves (navmeshes saved before).
    pub(crate) fn is_tree(&self) -> bool {
        matches!(self.data.first(), Some(BVHNode { typ: BHVType::Branch(_), .. }))
    }

    /// Calls `f` with the polygons of each leaf whose box holds `p`, till it returns Some.
    pub(crate) fn find_at<R>(&self, p: Vec2, mut f: impl FnMut(&[u32]) -> Option<R>) -> Option<R> {
        if !self.is_tree() {
            for node in self.data.iter() {
                if let BHVType::Leaf(ids) = &node.typ {
                    if node.aabb.has_point(p) {
                        if let Some(r) = f(ids) {
                            return Some(r);
                        }
                    }
                }
            }
            return None;
        }
        let mut stack: Vec<u32> = vec![0];
        while let Some(i) = stack.pop() {
            let node = &self.data[i as usize];
            if !node.aabb.has_point(p) {
                continue;
            }
            match &node.typ {
                BHVType::Leaf(ids) => {
                    if let Some(r) = f(ids) {
                        return Some(r);
                    }
                }
                BHVType::Branch(children) => stack.extend(children.iter().copied()),
            }
        }
        None
    }

    /// Calls `f` with the polygons of each leaf a line on the ground goes over, from `from` on along
    /// `way`, and how far along (in `way`s) it comes to that leaf's box; nearest first, while it
    /// returns true.
    pub(crate) fn along(&self, from: Vec2, way: Vec2, mut f: impl FnMut(&[u32], f32) -> bool) {
        let mut leaves: Vec<(f32, &[u32])> = Vec::new();
        let mut visit = |i: u32, stack: &mut Vec<u32>| {
            let node = &self.data[i as usize];
            let Some(at) = aabb_entered(&node.aabb, from, way) else { return };
            match &node.typ {
                BHVType::Leaf(ids) if !ids.is_empty() => leaves.push((at, ids)),
                BHVType::Leaf(_) => {}
                BHVType::Branch(children) => stack.extend(children.iter().copied()),
            }
        };
        let mut stack: Vec<u32> = Vec::new();
        if self.is_tree() {
            visit(0, &mut stack);
            while let Some(i) = stack.pop() {
                visit(i, &mut stack);
            }
        } else {
            for i in 0..self.data.len() as u32 {
                visit(i, &mut stack);
            }
        }
        leaves.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (at, ids) in leaves {
            if !f(ids, at) {
                return;
            }
        }
    }

    /// Calls `f` with each leaf's polygons and its box's squared distance from `p`, nearest leaf
    /// first, while it returns true. False if there's no leaf at all.
    pub(crate) fn nearest_first(&self, p: Vec2, mut f: impl FnMut(&[u32], f32) -> bool) -> bool {
        use ordered_float::OrderedFloat;
        use std::cmp::Reverse;
        use std::collections::BinaryHeap;
        if self.data.is_empty() {
            return false;
        }
        let mut heap: BinaryHeap<(Reverse<OrderedFloat<f32>>, u32)> = BinaryHeap::new();
        let push = |heap: &mut BinaryHeap<_>, i: u32| {
            heap.push((Reverse(OrderedFloat(aabb_distance_sq(&self.data[i as usize].aabb, p))), i));
        };
        if self.is_tree() {
            push(&mut heap, 0);
        } else {
            for i in 0..self.data.len() as u32 {
                push(&mut heap, i);
            }
        }
        while let Some((Reverse(OrderedFloat(d)), i)) = heap.pop() {
            match &self.data[i as usize].typ {
                BHVType::Leaf(ids) => {
                    if !f(ids, d) {
                        break;
                    }
                }
                BHVType::Branch(children) => {
                    for &c in children {
                        push(&mut heap, c);
                    }
                }
            }
        }
        true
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

/// Squared XZ distance from `p` to the box (0 inside it).
pub(crate) fn aabb_distance_sq(aabb: &AABB, p: Vec2) -> f32 {
    let dx = (aabb.min_x - p.x).max(0.0).max(p.x - aabb.max_x);
    let dz = (aabb.min_z - p.y).max(0.0).max(p.y - aabb.max_z);
    dx * dx + dz * dz
}

/// How far along (in `way`s, 0 inside it) a line from `from` on along `way` comes to the box; None: never.
fn aabb_entered(aabb: &AABB, from: Vec2, way: Vec2) -> Option<f32> {
    let (mut enter, mut leave) = (0.0f32, f32::INFINITY);
    for (p, d, lo, hi) in [(from.x, way.x, aabb.min_x, aabb.max_x), (from.y, way.y, aabb.min_z, aabb.max_z)] {
        let (lo, hi) = (lo - BVH_PAD, hi + BVH_PAD);
        if d.abs() < 1e-9 {
            if p < lo || p > hi {
                return None;
            }
            continue;
        }
        let (a, b) = ((lo - p) / d, (hi - p) / d);
        enter = enter.max(a.min(b));
        leave = leave.min(a.max(b));
    }
    (enter <= leave).then_some(enter)
}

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

#[cfg(test)]
mod tests {
    use crate::pgnavmesh::PGNavmesh;
    use bevy::prelude::*;

    /// A slanted ray (the cursor's, from the camera) hits the ground where it comes down, not only
    /// what's straight under where it starts: pointing at a shore found nothing, and nobody could
    /// step ashore (doomhalla bug report 20261230-112600). As trying every polygon says.
    #[test]
    fn a_slanted_ray_hits_the_ground_it_comes_down_on() {
        let Ok(bytes) = std::fs::read(crate::file::nav_path("../doomhalla/assets/game_map", "north_europe_11_9", "terrain")) else { return };
        let nav = PGNavmesh::from_bytes(&bytes).unwrap();
        assert!(nav.bvh.is_tree());
        let (lo, hi) = nav.extent().unwrap();
        let (mut hits, mut took) = (0, std::time::Duration::ZERO);
        for k in 0..300 {
            let t = k as f32 / 300.0;
            let from = Vec3::new(lo.x + (hi.x - lo.x) * t, 50.0, lo.y + (hi.y - lo.y) * (t * 17.0).fract());
            let way = Vec3::new((k as f32).sin(), -0.9, (k as f32).cos()).normalize();
            let every = nav
                .polygons
                .values()
                .filter_map(|p| p.ray_intersection(&from, &way, &nav))
                .min_by(|a, b| a.distance(from).total_cmp(&b.distance(from)));
            let start = std::time::Instant::now();
            let found = nav.ray_intersection(&from, &way).map(|(_, at)| at);
            took += start.elapsed();
            match (every, found) {
                (Some(a), Some(b)) => assert!(a.distance(b) < 1e-2, "{from}: {a} vs {b}"),
                (None, None) => {}
                _ => panic!("{from} {way}: {every:?} vs {found:?}"),
            }
            hits += found.is_some() as usize;
        }
        println!("{hits} of 300 hit, {:?} each", took / 300);
        assert!(hits > 30);
    }

    /// The tree finds what the old flat grid found (has_point, nearest point), on the game's
    /// tiles (skipped without them); prints the times.
    #[test]
    fn the_tree_answers_as_the_flat_grid() {
        let mut checked = 0;
        for name in ["north_europe_11_9", "north_europe_11_8", "north_europe_17_16"] {
            for kind in ["terrain", "water"] {
                let path = crate::file::nav_path("../doomhalla/assets/game_map", name, kind);
                let Ok(text) = std::fs::read(crate::file::nav_json_path("../doomhalla/assets/game_map", name, kind)) else { continue };
                let flat = PGNavmesh::from_bytes(&text).unwrap();
                assert!(!flat.bvh.is_tree(), "{path}: saved before the tree");
                let mut tree = flat.clone();
                let t = std::time::Instant::now();
                assert!(tree.upgrade_bvh());
                let bake = t.elapsed();
                assert!(tree.bvh.is_tree());
                let (lo, hi) = flat.extent().unwrap();
                // A fixed spread of points over the extent, and a margin round it.
                let mut seed: u32 = 12345;
                let mut rnd = || {
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    (seed >> 8) as f32 / (1u32 << 24) as f32
                };
                let points: Vec<Vec2> = (0..4000)
                    .map(|_| Vec2::new(lo.x - 30.0 + rnd() * (hi.x - lo.x + 60.0), lo.y - 30.0 + rnd() * (hi.y - lo.y + 60.0)))
                    .collect();
                let time = |nav: &PGNavmesh| {
                    let t = std::time::Instant::now();
                    let hits: Vec<Option<f32>> = points.iter().map(|p| nav.has_point(p).map(|(_, w)| w.y)).collect();
                    (t.elapsed(), hits)
                };
                let (flat_t, flat_hits) = time(&flat);
                let (tree_t, tree_hits) = time(&tree);
                for ((p, a), b) in points.iter().zip(&flat_hits).zip(&tree_hits) {
                    match (a, b) {
                        (Some(a), Some(b)) => assert!((a - b).abs() < 1e-2, "{path} {p}: height {a} vs {b}"),
                        (None, None) => {}
                        _ => panic!("{path} {p}: {a:?} vs {b:?}"),
                    }
                }
                let near_points = &points[..300];
                let t = std::time::Instant::now();
                let flat_near: Vec<_> = near_points.iter().map(|p| flat.find_nearest_point_within(p, f32::INFINITY)).collect();
                let flat_near_t = t.elapsed();
                let t = std::time::Instant::now();
                let tree_near: Vec<_> = near_points.iter().map(|p| tree.find_nearest_point_within(p, f32::INFINITY)).collect();
                let tree_near_t = t.elapsed();
                for ((p, a), b) in near_points.iter().zip(&flat_near).zip(&tree_near) {
                    let (a, b) = (a.unwrap().2, b.unwrap().2);
                    assert!((a - b).abs() <= 1e-3 * a.max(1.0), "{path} {p}: nearest {a} vs {b}");
                }
                let leaves = tree.bvh.data.iter().filter(|n| matches!(n.typ, super::BHVType::Leaf(_))).count();
                let refs: usize = tree.bvh.data.iter().map(|n| match &n.typ { super::BHVType::Leaf(ids) => ids.len(), _ => 0 }).sum();
                println!(
                    "{name} {kind}: {} polygons, {} nodes, {leaves} leaves, {refs} polygon refs; bake {bake:?}; \
                     has_point x{}: flat {flat_t:?}, tree {tree_t:?}; nearest x{}: flat {flat_near_t:?}, tree {tree_near_t:?}; \
                     json {} -> {} KB",
                    tree.polygons.len(), tree.bvh.data.len(), points.len(), near_points.len(),
                    text.len() / 1024, serde_json::to_string(&tree).unwrap().len() / 1024,
                );
                checked += 1;
            }
        }
        println!("checked {checked} navmeshes");
    }
}
