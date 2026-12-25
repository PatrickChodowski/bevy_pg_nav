//! The terrain's height under a navmesh: a regular grid of heights over a map tile (its plane's
//! vertices). Island removal (PGNavmesh::islands_removal) tells a roof from the ground by it.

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
