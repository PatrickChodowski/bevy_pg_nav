//! A way between two polygons of a navmesh when the any-angle search (pathfinding.rs) finds
//! none: A* over the polygons, crossing edges (not corners), then the string pulled tight
//! through the edges crossed (the funnel). Not always the shortest way, a taut one through the
//! polygons A* chose, but always one wherever the polygons join.
//!
//! (The search turns round a shore's corner only where its line of sight ends at that corner:
//! with corners in a line to within a couple of cm, each just off the others' sight, it turns
//! round none, and found no way up some narrow rivers.)

use bevy::prelude::*;
use bevy::platform::collections::HashMap;
use smallvec::SmallVec;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::pathfinding::Path;
use crate::pgnavmesh::PGNavmesh;

struct Open {
    f: f32,
    poly: u32,
}
impl PartialEq for Open {
    fn eq(&self, other: &Self) -> bool {
        self.f == other.f
    }
}
impl Eq for Open {}
impl PartialOrd for Open {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for Open {
    fn cmp(&self, other: &Self) -> Ordering {
        other.f.total_cmp(&self.f)
    }
}

/// The two vertices `a` and `b` share (the edge between them), if they share an edge.
fn shared_edge(nav: &PGNavmesh, a: u32, b: u32) -> Option<(u32, u32)> {
    let (pa, pb) = (nav.polygons.get(&a)?, nav.polygons.get(&b)?);
    let mut shared = pa.vertices.iter().filter(|v| pb.vertices.contains(v));
    Some((*shared.next()?, *shared.next()?))
}

/// The polygons from `from` to `to`, A* over the edges, from the middle of one crossed to the
/// next.
fn corridor(nav: &PGNavmesh, start: Vec2, end: Vec2, from: u32, to: u32) -> Option<Vec<u32>> {
    let mut best: HashMap<u32, (f32, u32, Vec2)> = HashMap::new(); // g, came from, where entered
    let mut open = BinaryHeap::new();
    best.insert(from, (0.0, from, start));
    open.push(Open { f: start.distance(end), poly: from });
    while let Some(Open { f, poly }) = open.pop() {
        let (g, _, at) = best[&poly];
        if f > g + at.distance(end) + 1e-3 {
            continue; // a better way here was found since
        }
        if poly == to {
            let mut chain = vec![to];
            while *chain.last().unwrap() != from {
                chain.push(best[chain.last().unwrap()].1);
            }
            chain.reverse();
            return Some(chain);
        }
        for next in &nav.polygons[&poly].neighbours {
            let Some((u, v)) = shared_edge(nav, poly, *next) else { continue }; // a corner only
            let entry = (nav.vertex(&u).xz() + nav.vertex(&v).xz()) * 0.5;
            let g2 = g + at.distance(entry);
            if best.get(next).is_none_or(|b| g2 < b.0) {
                best.insert(*next, (g2, poly, entry));
                open.push(Open { f: g2 + entry.distance(end), poly: *next });
            }
        }
    }
    None
}

/// Positive: `c` is left of the line from `a` through `b`.
fn side(a: Vec2, b: Vec2, c: Vec2) -> f32 {
    (b - a).perp_dot(c - a)
}

/// The way from `start` (in polygon `from`) to `end` (in `to`), as the any-angle search gives
/// it: its corners and `end`, not `start`.
pub(crate) fn corridor_path(nav: &PGNavmesh, start: Vec2, end: Vec2, from: u32, to: u32) -> Option<Path> {
    let chain = corridor(nav, start, end, from, to)?;
    // The edges crossed, (left, right) going across: left of a line from the corner of the
    // polygon left behind that isn't on the edge, through its middle.
    let mut portals: Vec<(Vec2, Vec2)> = vec![(start, start)];
    for w in chain.windows(2) {
        let (u, v) = shared_edge(nav, w[0], w[1])?;
        let (pu, pv) = (nav.vertex(&u).xz(), nav.vertex(&v).xz());
        let behind = nav.polygons[&w[0]].vertices.iter().find(|x| **x != u && **x != v).map(|x| nav.vertex(x).xz())?;
        let mid = (pu + pv) * 0.5;
        portals.push(if side(behind, mid, pu) > 0.0 { (pu, pv) } else { (pv, pu) });
    }
    portals.push((end, end));

    // The funnel: its apex, and its left and right sides by the edges they're on.
    let mut points: SmallVec<[Vec2; 10]> = SmallVec::new();
    let (mut apex, mut left, mut right) = (start, start, start);
    let (mut apex_i, mut left_i, mut right_i) = (0, 0, 0);
    let mut i = 1;
    while i < portals.len() {
        let (pl, pr) = portals[i];
        // The right side drawn in (or kept), unless past the left one: the left is a corner.
        if side(apex, right, pr) >= 0.0 {
            if apex == right || side(apex, left, pr) < 0.0 {
                right = pr;
                right_i = i;
            } else {
                points.push(left);
                apex = left;
                apex_i = left_i;
                (left, right, left_i, right_i) = (apex, apex, apex_i, apex_i);
                i = apex_i + 1;
                continue;
            }
        }
        if side(apex, left, pl) <= 0.0 {
            if apex == left || side(apex, right, pl) > 0.0 {
                left = pl;
                left_i = i;
            } else {
                points.push(right);
                apex = right;
                apex_i = right_i;
                (left, right, left_i, right_i) = (apex, apex, apex_i, apex_i);
                i = apex_i + 1;
                continue;
            }
        }
        i += 1;
    }
    points.push(end);
    points.dedup();
    let mut length = 0.0;
    let mut at = start;
    for p in &points {
        length += at.distance(*p);
        at = *p;
    }
    Some(Path { length, path: points })
}
