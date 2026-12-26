//! The terrain's height under a navmesh: a regular grid of heights over a map tile (its plane's
//! vertices). Island removal (PGNavmesh::islands_removal) tells a roof from the ground by it, and
//! the terrain navmesh's ground is put back on it (onto_ground).

use bevy::mesh::{Mesh, VertexAttributeValues};
use bevy::prelude::*;

/// Heights on a grid: `nx` x `nz` points from `lo` (world XZ), `step` apart; `y[z * nx + x]`.
#[derive(Clone, Debug)]
pub struct Ground {
    pub lo:   Vec2,
    pub step: Vec2,
    pub nx:   usize,
    pub nz:   usize,
    pub y:    Vec<f32>,
}

impl Ground {
    /// A plane mesh's (a grid, unrotated, moved by `translation`) heights.
    pub fn of_plane(mesh: &Mesh, translation: Vec3) -> Option<Ground> {
        let Some(VertexAttributeValues::Float32x3(positions)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION) else { return None };
        let unique = |axis: usize| {
            let mut v: Vec<f32> = positions.iter().map(|p| p[axis]).collect();
            v.sort_by(f32::total_cmp);
            v.dedup_by(|a, b| (*a - *b).abs() < 1e-4);
            v
        };
        let (xs, zs) = (unique(0), unique(2));
        if xs.len() < 2 || zs.len() < 2 {
            return None;
        }
        let (nx, nz) = (xs.len(), zs.len());
        let mut y = vec![0.0; nx * nz];
        for p in positions {
            let xi = xs.partition_point(|&v| v < p[0] - 1e-4);
            let zi = zs.partition_point(|&v| v < p[2] - 1e-4);
            y[zi.min(nz - 1) * nx + xi.min(nx - 1)] = p[1] + translation.y;
        }
        let lo = Vec2::new(xs[0], zs[0]) + translation.xz();
        let step = Vec2::new((xs[nx - 1] - xs[0]) / (nx - 1) as f32, (zs[nz - 1] - zs[0]) / (nz - 1) as f32);
        Some(Ground { lo, step, nx, nz, y })
    }

    /// The height at world `p` on the plane's own triangles (each quad split from its (x+1, z)
    /// corner to its (x, z+1) one, as bevy_pg_scenes' heightmap mesh and Plane3d are), and how
    /// steep it is there (rise per unit). None off the grid.
    pub fn on_mesh(&self, p: Vec2) -> Option<(f32, f32)> {
        let g = (p - self.lo) / self.step;
        let (lx, lz) = ((self.nx - 1) as f32, (self.nz - 1) as f32);
        if !(g.x >= 0.0 && g.y >= 0.0 && g.x <= lx && g.y <= lz) {
            return None;
        }
        let (i, j) = (g.x.floor().min(lx - 1.0), g.y.floor().min(lz - 1.0));
        let (fx, fz) = (g.x - i, g.y - j);
        let at = |x: f32, z: f32| self.y[z as usize * self.nx + x as usize];
        let (h00, h10, h01, h11) = (at(i, j), at(i + 1.0, j), at(i, j + 1.0), at(i + 1.0, j + 1.0));
        // (Rise along x and z per grid step on the triangle p is on.)
        let (dx, dz, h) = if fx + fz <= 1.0 {
            (h10 - h00, h01 - h00, h00 + fx * (h10 - h00) + fz * (h01 - h00))
        } else {
            (h11 - h01, h11 - h10, h11 + (1.0 - fx) * (h01 - h11) + (1.0 - fz) * (h10 - h11))
        };
        Some((h, Vec2::new(dx / self.step.x, dz / self.step.y).length()))
    }

    /// The height at world `p` (bilinear), None off the grid.
    pub fn at(&self, p: Vec2) -> Option<f32> {
        let g = (p - self.lo) / self.step;
        let (lx, lz) = ((self.nx - 1) as f32, (self.nz - 1) as f32);
        if !(g.x >= 0.0 && g.y >= 0.0 && g.x <= lx && g.y <= lz) {
            return None;
        }
        let (i, j) = (g.x.floor().min(lx - 1.0), g.y.floor().min(lz - 1.0));
        let (fx, fz) = (g.x - i, g.y - j);
        let at = |x: f32, z: f32| self.y[z as usize * self.nx + x as usize];
        Some(at(i, j) * (1.0 - fx) * (1.0 - fz) + at(i + 1.0, j) * fx * (1.0 - fz) + at(i, j + 1.0) * (1.0 - fx) * fz + at(i + 1.0, j + 1.0) * fx * fz)
    }
}

/// Walkable surfaces of scene objects (decks, floors: their up-facing triangles, world space),
/// bucketed on a grid, to tell a navmesh vertex on one from one on the ground.
pub(crate) struct Surfaces {
    cell: f32,
    tris: Vec<[Vec3; 3]>,
    grid: std::collections::HashMap<(i32, i32), Vec<usize>>,
}

impl Surfaces {
    pub(crate) fn new(triangles: &[[Vec3; 3]]) -> Self {
        const CELL: f32 = 2.0;
        let mut out = Surfaces { cell: CELL, tris: Vec::new(), grid: Default::default() };
        for tri in triangles {
            let n = (tri[1] - tri[0]).cross(tri[2] - tri[0]);
            if n.length() < 1e-6 || n.normalize().y.abs() < 0.5 {
                continue; // walls, posts
            }
            let k = out.tris.len();
            out.tris.push(*tri);
            let (lo, hi) = (tri[0].xz().min(tri[1].xz()).min(tri[2].xz()), tri[0].xz().max(tri[1].xz()).max(tri[2].xz()));
            for x in (lo.x / CELL).floor() as i32..=(hi.x / CELL).floor() as i32 {
                for z in (lo.y / CELL).floor() as i32..=(hi.y / CELL).floor() as i32 {
                    out.grid.entry((x, z)).or_default().push(k);
                }
            }
        }
        out
    }

    /// Whether a surface lies at `p` (world XZ) within `near` of height `y`.
    pub(crate) fn at(&self, p: Vec2, y: f32, near: f32) -> bool {
        self.height(p, y, near).is_some()
    }

    /// The nearest point (world) of a surface over height `y` to `p` (world XZ), within `reach`
    /// of it across.
    pub(crate) fn nearest_over(&self, p: Vec2, y: f32, reach: f32) -> Option<Vec3> {
        self.nearest(p, reach, |h| h > y)
    }

    /// The height a vertex at height `y` beside a surface (within `reach` of it across, none
    /// under it: an edge Recast drew a voxel past the planks) stands at: the nearest surface's,
    /// as `height` takes them.
    pub(crate) fn height_beside(&self, p: Vec2, y: f32, near: f32, reach: f32) -> Option<f32> {
        const UP: f32 = 0.15;
        self.nearest(p, reach, |h| h <= y + UP && y - h <= near).map(|q| q.y)
    }

    fn nearest(&self, p: Vec2, reach: f32, accept: impl Fn(f32) -> bool) -> Option<Vec3> {
        let mut best: Option<(f32, Vec3)> = None;
        let (lo, hi) = (((p.x - reach) / self.cell).floor() as i32, ((p.x + reach) / self.cell).floor() as i32);
        let (zlo, zhi) = (((p.y - reach) / self.cell).floor() as i32, ((p.y + reach) / self.cell).floor() as i32);
        for x in lo..=hi {
            for z in zlo..=zhi {
                for k in self.grid.get(&(x, z)).into_iter().flatten() {
                    let [a, b, c] = self.tris[*k];
                    let q = closest_on_triangle(p, a.xz(), b.xz(), c.xz());
                    let d = q.distance(p);
                    if d > reach || best.is_some_and(|(bd, _)| bd <= d) {
                        continue;
                    }
                    // (The surface's height at q, from its corners.)
                    let (a2, b2, c2) = (a.xz(), b.xz(), c.xz());
                    let det = (b2 - a2).perp_dot(c2 - a2);
                    if det.abs() < 1e-9 {
                        continue;
                    }
                    let u = (q - a2).perp_dot(c2 - a2) / det;
                    let v = (b2 - a2).perp_dot(q - a2) / det;
                    let h = a.y + u * (b.y - a.y) + v * (c.y - a.y);
                    if accept(h) {
                        best = Some((d, Vec3::new(q.x, h, q.y)));
                    }
                }
            }
        }
        best.map(|(_, q)| q)
    }

    /// The height of the surface at `p` (world XZ) a vertex at height `y` stands on: the highest
    /// no more than a little (UP) over it, and no more than `near` under it. (Recast lifts its
    /// navmesh, never sinks it: the nearest either way took a dock's posts' tops over its
    /// planks, Lindisfarne, 2026-12-26.)
    pub(crate) fn height(&self, p: Vec2, y: f32, near: f32) -> Option<f32> {
        const UP: f32 = 0.15;
        let key = ((p.x / self.cell).floor() as i32, (p.y / self.cell).floor() as i32);
        self.grid.get(&key)?.iter().filter_map(|k| {
            let [a, b, c] = self.tris[*k];
            let (a2, b2, c2) = (a.xz(), b.xz(), c.xz());
            let d = (b2 - a2).perp_dot(c2 - a2);
            if d.abs() < 1e-9 {
                return None;
            }
            let u = (p - a2).perp_dot(c2 - a2) / d;
            let v = (b2 - a2).perp_dot(p - a2) / d;
            let inside = u >= -1e-4 && v >= -1e-4 && u + v <= 1.0 + 1e-4;
            let h = a.y + u * (b.y - a.y) + v * (c.y - a.y);
            (inside && h <= y + UP && y - h <= near).then_some(h)
        }).max_by(f32::total_cmp)
    }
}

/// The nearest point of triangle abc to p (Ericson, Real-Time Collision Detection 5.1.5).
fn closest_on_triangle(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> Vec2 {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 { return a; }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 { return b; }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 { return a + ab * (d1 / (d1 - d3)); }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 { return c; }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 { return a + ac * (d2 / (d2 - d6)); }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 { return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6))); }
    let denom = 1.0 / (va + vb + vc);
    a + ab * (vb * denom) + ac * (vc * denom)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 2 x 2 grid, 1 apart from (0, 0): heights 0 at x = 0, z = 0 corner, 1 at (1, 0), 2 at
    /// (0, 1), 0 at (1, 1).
    fn ground() -> Ground {
        Ground { lo: Vec2::ZERO, step: Vec2::ONE, nx: 2, nz: 2, y: vec![0.0, 1.0, 2.0, 0.0] }
    }

    #[test]
    fn heights_on_the_meshes_triangles() {
        let g = ground();
        // Corners, and the diagonal from (1, 0) to (0, 1): halfway, 1.5 on both triangles.
        assert_eq!(g.on_mesh(Vec2::new(0.0, 0.0)).unwrap().0, 0.0);
        assert_eq!(g.on_mesh(Vec2::new(1.0, 1.0)).unwrap().0, 0.0);
        assert!((g.on_mesh(Vec2::new(0.5, 0.5)).unwrap().0 - 1.5).abs() < 1e-5);
        // Bilinear says 0.75 there: the triangles are what's drawn.
        assert!((g.at(Vec2::new(0.5, 0.5)).unwrap() - 0.75).abs() < 1e-5);
        // Slope on the first triangle: rise 1 along x, 2 along z.
        assert!((g.on_mesh(Vec2::new(0.2, 0.2)).unwrap().1 - 5f32.sqrt()).abs() < 1e-5);
        assert!(g.on_mesh(Vec2::new(1.5, 0.5)).is_none());
    }

    #[test]
    fn surfaces_found_at_their_height_only() {
        let deck = [[Vec3::new(0.0, 0.5, 0.0), Vec3::new(4.0, 0.5, 0.0), Vec3::new(0.0, 0.5, 4.0)]];
        let wall = [[Vec3::new(5.0, 0.0, 0.0), Vec3::new(5.0, 3.0, 0.0), Vec3::new(5.0, 0.0, 4.0)]];
        let s = Surfaces::new(&[deck[0], wall[0]]);
        assert!(s.at(Vec2::new(1.0, 1.0), 0.6, 0.2));
        assert!(!s.at(Vec2::new(1.0, 1.0), 0.0, 0.2), "the ground under it");
        assert!(!s.at(Vec2::new(3.5, 3.5), 0.5, 0.2), "beside it");
        assert!(!s.at(Vec2::new(5.0, 1.0), 1.0, 0.5), "a wall's no surface");
        assert_eq!(s.height(Vec2::new(1.0, 1.0), 0.66, 0.35), Some(0.5));
        // A post's top over the planks: not what a vertex lifted 0.17 over the planks stands on.
        let cap = [Vec3::new(0.5, 0.9, 0.5), Vec3::new(1.5, 0.9, 0.5), Vec3::new(0.5, 0.9, 1.5)];
        let s2 = Surfaces::new(&[deck[0], cap]);
        assert_eq!(s2.height(Vec2::new(0.8, 0.8), 0.67, 0.35), Some(0.5));
        // Off its long edge (x + z = 4) by ~0.7: back onto the edge, at its height.
        let q = s.nearest_over(Vec2::new(2.5, 2.5), -0.7, 1.0).unwrap();
        assert!((q - Vec3::new(2.0, 0.5, 2.0)).length() < 1e-4, "{q}");
        assert!(s.nearest_over(Vec2::new(2.5, 2.5), 0.6, 1.0).is_none(), "not under it");
        // A vertex lifted 0.2 just past its edge: at its height.
        assert_eq!(s.height_beside(Vec2::new(2.2, 2.2), 0.7, 0.35, 0.35), Some(0.5));
        assert_eq!(s.height_beside(Vec2::new(3.0, 3.0), 0.7, 0.35, 0.35), None, "too far off");
    }
}
