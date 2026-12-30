use bevy::prelude::*;
use bevy::platform::collections::{HashSet, HashMap};
use serde::{Deserialize, Serialize};
use bevy_pg_core::prelude::AABB;

use crate::bvh::BVH;
use crate::pathfinding::{Path, SearchStep, PathFinder, DEBUG};
use crate::multi_nav::search_navs_path;
use crate::corridor::corridor_path;
use crate::types::{PGPolygon, PGVertex};
use std::cell::RefCell;
thread_local! {
    /// One reusable finder per thread: buffers are cleared, not reallocated, on each query.
    static FINDER: RefCell<PathFinder> = RefCell::new(PathFinder::default());
}


#[derive(PartialEq, Eq, Hash, Clone, Copy, Debug, Reflect, Serialize, Deserialize, Default)]
pub enum PGNavmeshType {
    #[default]
    Terrain,
    Water
}

#[derive(Component, Clone, Debug, bevy::asset::Asset, bevy::reflect::TypePath, Serialize, Deserialize)]
pub struct PGNavmesh {
    pub polygons:     HashMap<u32, PGPolygon>,
    pub vertices:     HashMap<u32, PGVertex>,
    pub search_limit: u32,
    pub typ:          PGNavmeshType,
     #[serde(skip)]
    pub conns:        HashMap<Entity, Vec<(u32, u32)>>,
    /// Each polygon's piece: the polygons it's joined to by neighbours, on this navmesh (a fjord
    /// whose only way out is over the next tile's water is a piece of its own). Worked out in the
    /// background when the navmesh arrives (multi_nav::on_spawn_nav); empty till then.
    #[serde(skip)]
    pub pieces:       HashMap<u32, u32>,
    /// Its triangles for the seam matching, made by the asset loader (off the main thread) so
    /// on_spawn_nav needn't; None for navmeshes made in code (on_spawn_nav makes them then).
    #[serde(skip)]
    pub(crate) triangles: Option<crate::multi_nav::NavTriangles>,
    // pub aabb:         AABB,
    pub bvh:          BVH,
    pub name:         String
}

impl Default for PGNavmesh {
    fn default() -> Self {
        PGNavmesh{
            polygons: HashMap::default(),
            vertices: HashMap::default(),
            search_limit: 1000,
            typ: PGNavmeshType::Terrain,
            name: "test".to_string(),
            // aabb: AABB::default(),
            bvh: BVH::empty(),
            conns: HashMap::new(),
            pieces: HashMap::new(),
            triangles: None,
        }
    }
}


impl PGNavmesh {

    // pub fn aabb(&mut self){
    //     let locs: Vec<Vec3> = self.vertices.iter().map(|(_k, v)| v.loc).collect::<Vec<Vec3>>();
    //     self.aabb = AABB::from_vertices(&locs);
    // }

    /// The first polygon a ray hits, and where. (Straight down, what's under a point: only the box
    /// it's in; slanted, as the cursor's from the camera, every box it goes over.)
    pub fn ray_intersection(&self, origin: &Vec3, direction: &Vec3) -> Option<(&PGPolygon, Vec3)> {
        if direction.xz().length_squared() > 1e-12 {
            let mut first: Option<(&PGPolygon, Vec3, f32)> = None;
            self.bvh.along(origin.xz(), direction.xz(), |polygons, from_here| {
                // (Hit already nearer than this box: nothing in it's before it.)
                if first.as_ref().is_some_and(|(.., t)| *t < from_here) {
                    return false;
                }
                for id in polygons {
                    let polygon = self.polygon(id);
                    let Some(at) = polygon.ray_intersection(origin, direction, self) else { continue };
                    let t = (at - origin).dot(*direction) / direction.length_squared();
                    if first.as_ref().is_none_or(|(.., was)| t < *was) {
                        first = Some((polygon, at, t));
                    }
                }
                true
            });
            return first.map(|(polygon, at, _)| (polygon, at));
        }
        self.bvh.find_at(origin.xz(), |polygons| {
            polygons.iter().find_map(|polygon_id| {
                let polygon = self.polygon(polygon_id);
                polygon.ray_intersection(origin, direction, self).map(|world_pos| (polygon, world_pos))
            })
        })
    }

    pub fn has_point(&self, loc: &Vec2) -> Option<(&PGPolygon, Vec3)> {
        // used 1000.0 as origin height but I dont want to store it
        let origin: Vec3 = Vec3::new(loc.x, 1000.0, loc.y);
        let direction: Vec3 = Vec3::NEG_Y;
        return self.ray_intersection(&origin, &direction);
    }

    pub fn clamp_move(
        &self,
        target_pos: Vec2,
        current_poly_index: u32
    ) -> (Vec3, u32) {

        let mut closest_point = target_pos;
        let mut min_dist_sq = f32::MAX;
        let mut best_poly_index = current_poly_index;

        let mut candidates = vec![current_poly_index];
        let current_poly = self.polygon(&current_poly_index);
        candidates.extend(&current_poly.neighbours);
        
        for &idx in &candidates {
            let poly = self.polygon(&idx);
            let [a, b, c] = poly.locs_2d(&self);
            let clamped_2d = closest_point_on_triangle_2d(target_pos, a,b,c);
            let dist_sq = clamped_2d.distance_squared(target_pos);
            if dist_sq < min_dist_sq {
                min_dist_sq = dist_sq;
                closest_point = clamped_2d;
                best_poly_index = idx;
            }
        }

        let poly = self.polygon(&best_poly_index);
        let height = poly.get_height(closest_point, &self);

        return (Vec3::new(closest_point.x, height, closest_point.y), best_poly_index);
    }

    pub(crate) fn path_between_polygons(
        &self,
        start: &Vec2,
        end: &Vec2,
        start_polygon_id: u32,
        end_polygon_id: u32,
        agent_radius: f32,
    ) -> Option<(Path, u32, u32)> {
        if DEBUG {
            info!(
                " [Debug] find path between {} and {} (polygons {} to {})",
                start, end, start_polygon_id, end_polygon_id
            );
        }

        if start_polygon_id == end_polygon_id {
            let path = Path {
                length: start.distance(*end),
                path: vec![*end].into(),
            };
            if DEBUG {
                info!(" [Debug] same polygon found path");
            }
            return Some((path, start_polygon_id, end_polygon_id));
        }

        FINDER.with(|cell| {
            let mut finder = cell.borrow_mut();
            finder.start(
                self,
                (*start, start_polygon_id),
                (*end, end_polygon_id),
            );

            match finder.run(self, self.search_limit) {
                SearchStep::Found(path) => {
                    if DEBUG {
                        info!(" [Debug] found");
                    }
                    let offset_path = path.offset_inward_on(*start, agent_radius, |p| self.has_point(&p).is_some());
                    Some((offset_path, start_polygon_id, end_polygon_id))
                }
                // None found (or none within its budget): the polygons' way, pulled tight
                // (corridor.rs). The search misses some ways, and a long winding river's takes
                // more than the budget.
                SearchStep::NotFound | SearchStep::Aborted => {
                    if DEBUG {
                        info!(" [Debug] not found by the search: by the corridor");
                    }
                    let path = corridor_path(self, *start, *end, start_polygon_id, end_polygon_id)?;
                    let offset_path = path.offset_inward_on(*start, agent_radius, |p| self.has_point(&p).is_some());
                    Some((offset_path, start_polygon_id, end_polygon_id))
                }
                SearchStep::Continue => None, // run() never returns this
            }
        })
    }

    pub fn path_points(
        &self, 
        start:        &Vec2, 
        end:          &Vec2,
        agent_radius: f32
    ) -> Option<(Path, u32, u32)> {
        // Off the navmesh (e.g. it hasn't loaded around the start yet): no path, like the end.
        let Some(start_polygon) = self.has_point(start).map(|p| p.0) else {return None};
        let Some(end_polygon) = self.has_point(end).map(|p| p.0) else {return None};
        return self.path_between_polygons(start, end, start_polygon.index, end_polygon.index, agent_radius);
    }

    /// The piece `poly` is in (`pieces`): None till they're worked out.
    pub fn piece(&self, poly: u32) -> Option<u32> {
        self.pieces.get(&poly).copied()
    }

    pub fn vertex(&self, id: &u32) -> &PGVertex {
        return self.vertices.get(id).expect(&format!("expected vertex {}", id));
    }

    pub fn polygon(&self, id: &u32) -> &PGPolygon {
        return self.polygons.get(id).expect(&format!("expected polygon {}", id));
    }

    /// Its bounds and lookup (BVH) from its polygons: after they change (islands_removal).
    pub fn bake(&mut self) {
        let mut navmesh_aabb = AABB::new_min_max();
        for vertex in self.vertices.values() {
            navmesh_aabb.min_x = navmesh_aabb.min_x.min(vertex.loc.x);
            navmesh_aabb.min_z = navmesh_aabb.min_z.min(vertex.loc.z);
            navmesh_aabb.max_x = navmesh_aabb.max_x.max(vertex.loc.x);
            navmesh_aabb.max_z = navmesh_aabb.max_z.max(vertex.loc.z);
        }
        let triangles: Vec<(u32, [Vec2; 3])> = self.polygons.iter().map(|(id, polygon)| (*id, polygon.locs_2d(self))).collect();
        self.bvh = BVH::build(&triangles, navmesh_aabb);
    }

    /// Bakes the search tree again if it's the old flat grid (navmeshes saved before the tree):
    /// true if it did.
    pub fn upgrade_bvh(&mut self) -> bool {
        if self.bvh.is_tree() || self.polygons.len() <= 16 {
            return false;
        }
        self.bake();
        true
    }

    /// Ground-plane (XZ) area of a polygon.
    fn polygon_area(&self, id: &u32) -> f32 {
        let Some(polygon) = self.polygons.get(id) else { return 0.0 };
        let pts: Vec<Vec2> = polygon.vertices.iter().filter_map(|v| self.vertices.get(v)).map(|v| v.loc.xz()).collect();
        if pts.len() < 3 {
            return 0.0;
        }
        let twice: f32 = (0..pts.len()).map(|i| pts[i].perp_dot(pts[(i + 1) % pts.len()])).sum();
        twice.abs() * 0.5
    }

    /// A flat four-sided navmesh, made in code (not baked from a scene): two triangles over
    /// `corners` (in order round it), ready to spawn. For a temporary place to walk on (two
    /// ships' decks lashed together, ...).
    pub fn flat_quad(name: &str, corners: [Vec3; 4], typ: PGNavmeshType) -> Self {
        Self::from_triangles(name, &corners, &[[2, 1, 0], [3, 2, 0]], typ)
    }

    /// A strip, its width and height changing along it (a ship's deck): `rows` along it, each from
    /// one edge to the other; wound as flat_quad's corners are (the first edge forward, the other
    /// back).
    pub fn strip(name: &str, rows: &[(Vec3, Vec3)], typ: PGNavmeshType) -> Self {
        let points: Vec<Vec3> = rows.iter().flat_map(|(a, b)| [*a, *b]).collect();
        let triangles: Vec<[u32; 3]> = (0..rows.len().saturating_sub(1) as u32)
            .flat_map(|i| {
                let (a0, b0, a1, b1) = (i * 2, i * 2 + 1, i * 2 + 2, i * 2 + 3);
                [[b1, a1, a0], [b0, b1, a0]]
            })
            .collect();
        Self::from_triangles(name, &points, &triangles, typ)
    }

    /// (Wound as the converted navmeshes are: reversed.)
    pub fn from_triangles(name: &str, points: &[Vec3], triangles: &[[u32; 3]], typ: PGNavmeshType) -> Self {
        let mut pgn = PGNavmesh { typ, name: name.to_string(), ..default() };
        for (i, loc) in points.iter().enumerate() {
            pgn.vertices.insert(i as u32, PGVertex { index: i as u32, loc: *loc, polygons: Vec::new() });
        }
        for (index, tri) in triangles.iter().enumerate() {
            pgn.polygons.insert(index as u32, PGPolygon { index: index as u32, vertices: tri.to_vec(), neighbours: HashSet::new() });
        }
        for (id, polygon) in pgn.polygons.iter() {
            for v in polygon.vertices.iter() {
                pgn.vertices.get_mut(v).unwrap().polygons.push(*id);
            }
        }
        let ids: Vec<u32> = pgn.polygons.keys().copied().collect();
        for id in ids {
            let others: HashSet<u32> = pgn.polygons[&id].vertices.iter().flat_map(|v| pgn.vertices[v].polygons.iter().copied()).filter(|p| *p != id).collect();
            pgn.polygons.get_mut(&id).unwrap().neighbours = others;
        }
        pgn.reorder_vertex_polygons();
        pgn.bake();
        pgn
    }

    /// Puts the terrain navmesh's ground back on the ground (`ground`, the plane's own triangles):
    /// Recast takes each voxel column at its highest, and its detail mesh follows those, so the
    /// navmesh stood over the ground, more the steeper it was (+0.18 on the level, +0.55 at a
    /// slope of 1.4: Bergen, 2026-12-26), and people walking on it floated (doomhalla bug
    /// reports 20261226-090050, -090423). A vertex goes down onto the ground when it stands over
    /// it by no more than that (`cell`, `cell_height`: Recast's voxel; 3 cell heights and 3/4 of a
    /// cell's rise at the slope there), or under it by a cell height. One on a scene object's
    /// surface (`surfaces`, within 4 cell heights: a dock's planks, a floor), or beside one by no
    /// more than a cell (its edge), goes to that height instead (Recast lifted the docks'
    /// navmesh 0.16 over their planks the same way).
    pub(crate) fn onto_ground(&mut self, ground: &crate::ground::Ground, surfaces: &crate::ground::Surfaces, cell: f32, cell_height: f32) -> usize {
        let mut moved = 0;
        for v in self.vertices.values_mut() {
            if let Some(h) = surfaces.height(v.loc.xz(), v.loc.y, cell_height * 4.0).or_else(|| surfaces.height_beside(v.loc.xz(), v.loc.y, cell_height * 4.0, cell)) {
                v.loc.y = h;
                moved += 1;
                continue;
            }
            let Some((g, slope)) = ground.on_mesh(v.loc.xz()) else { continue };
            let over = v.loc.y - g;
            let most = 4.0 * cell_height + cell * slope;
            if over < -cell_height || over > most {
                continue;
            }
            v.loc.y = g;
            moved += 1;
        }
        moved
    }

    /// Drops roofs: a patch (polygons joined over their edges: a roof touches the ground at a
    /// corner at most) no bigger than ROOF_MAX_AREA, standing ROOF_RISE over the terrain
    /// (`ground`; half its vertices at least) and pitched (its faces ROOF_TILT or more off level,
    /// by area). Not a level one: the docks are level, ~2.7 over the shore, joined to the land
    /// at a corner (their steps between levels don't make them pitched). (Kept as land going on in the next map at a seam, or joined to the
    /// ground at a corner, Ghent's roofs: doomhalla bugs 20261224-225045 and -225113.)
    fn roofs_removal(&mut self, ground: &crate::ground::Ground) {
        const ROOF_MAX_AREA: f32 = 250.0;
        const ROOF_RISE: f32 = 2.0;
        const ROOF_TILT_DEG: f32 = 15.0;
        let pieces = crate::multi_nav::pieces_of(&crate::multi_nav::neighbours_of(self));
        let mut by_piece: HashMap<u32, Vec<u32>> = HashMap::new();
        for (id, piece) in pieces.iter() {
            by_piece.entry(*piece).or_default().push(*id);
        }
        let mut gone: Vec<u32> = Vec::new();
        for polygons in by_piece.values() {
            let area: f32 = polygons.iter().map(|id| self.polygon_area(id)).sum();
            if area > ROOF_MAX_AREA {
                continue;
            }
            let locs: Vec<Vec3> = polygons.iter().flat_map(|id| self.polygon(id).vertices.iter())
                .filter_map(|v| self.vertices.get(v)).map(|v| v.loc).collect();
            let mut rises: Vec<f32> = locs.iter().filter_map(|l| ground.at(l.xz()).map(|g| l.y - g)).collect();
            if rises.is_empty() {
                continue;
            }
            rises.sort_by(f32::total_cmp);
            // (Each face's tilt off level, weighted by its area.)
            let (mut tilted, mut all) = (0.0, 0.0);
            for id in polygons {
                let [a, b, c] = self.polygon(id).locs(self);
                let n = (b - a).cross(c - a);
                let area = n.length() * 0.5;
                if area > 0.0 {
                    tilted += area * n.normalize().y.abs().clamp(0.0, 1.0).acos().to_degrees();
                    all += area;
                }
            }
            let tilt = if all > 0.0 { tilted / all } else { 0.0 };
            if rises[rises.len() / 2] > ROOF_RISE && tilt > ROOF_TILT_DEG {
                gone.extend(polygons.iter().copied());
            }
        }
        self.remove_polygons(&gone);
    }

    /// Takes polygons out: their vertices too, unless others still use them (a corner they
    /// share), and they're no one's neighbours any more.
    fn remove_polygons(&mut self, gone: &[u32]) {
        if gone.is_empty() {
            return;
        }
        let gone_set: HashSet<u32> = gone.iter().copied().collect();
        for id in gone {
            self.polygons.remove(id);
        }
        let used: HashSet<u32> = self.polygons.values().flat_map(|p| p.vertices.iter().copied()).collect();
        self.vertices.retain(|id, v| {
            v.polygons.retain(|p| !gone_set.contains(p));
            used.contains(id)
        });
        for polygon in self.polygons.values_mut() {
            polygon.neighbours.retain(|n| !gone_set.contains(n));
        }
    }

    /// Pulls a deck's skirt in: a corner down where the ground is deeper under water than people
    /// wade (`deep`), on no scene object's surface (`surfaces`, within `near`), of a polygon with
    /// another corner on one (or beside one by no more than `reach`), goes onto the nearest point of that surface (within a metre), at
    /// its height. Recast's deck reaches a voxel or so past the planks, and its detail heights
    /// there are the seabed's: off Lindisfarne's pier's end the land navmesh went down into the
    /// sea, and a raid landed there (doomhalla bug report 20261226-085956). (Its polygons taken
    /// out instead, the pier's end went with them: they run from the deck's middle.) The
    /// shore's own navmesh has no corner on a deck: it stays.
    pub(crate) fn pull_in_deck_skirts(&mut self, surfaces: &crate::ground::Surfaces, near: f32, reach: f32, deep: impl Fn(Vec2) -> bool) -> usize {
        // (On it, or beside it by no more than `reach`: between two boards, at its edge.)
        let on_deck = |l: Vec3| surfaces.at(l.xz(), l.y, near) || surfaces.height_beside(l.xz(), l.y, near, reach).is_some();
        let mut skirt: HashSet<u32> = HashSet::new();
        for p in self.polygons.values() {
            let corners: Vec<(u32, Vec3)> = p.vertices.iter().filter_map(|v| self.vertices.get(v).map(|x| (*v, x.loc))).collect();
            if corners.iter().any(|(_, l)| on_deck(*l)) {
                skirt.extend(corners.iter().filter(|(_, l)| !on_deck(*l) && deep(l.xz())).map(|(v, _)| *v));
            }
        }
        let mut moved = 0;
        for id in skirt {
            let Some(v) = self.vertices.get_mut(&id) else { continue };
            if let Some(q) = surfaces.nearest_over(v.loc.xz(), v.loc.y, 1.0) {
                v.loc = q;
                moved += 1;
            }
        }
        moved
    }

    /// Drops small disconnected patches (slivers, rooftops). `tile` is the map's XZ rect: a
    /// patch touching its edge may go on in the next map (an island cut by the seam is a
    /// small patch here, but part of a big one), so it's only held to ISLAND_MIN_AREA, not to
    /// the share of this map's largest patch, unless it's a roof (see `ground`, the terrain's
    /// height there: none for a water navmesh).
    /// (Also run on navmeshes already baked, to drop what it drops now from them.)
    pub fn islands_removal(&mut self, tile: Option<(Vec2, Vec2)>, ground: Option<&crate::ground::Ground>){
        let mut visited: HashSet<u32> = HashSet::new();
        let mut islands: Vec<Vec<u32>> = Vec::new();

        for (polygon_id, _polygon) in self.polygons.iter(){

            if visited.contains(polygon_id){
                continue;
            }

            let mut island: Vec<u32> = Vec::new();
            let mut queue: Vec<u32> = vec![*polygon_id];

            while queue.len() > 0 {

                let current = queue.pop().unwrap(); // checked in while condition
                if visited.contains(&current) {
                    continue;
                }
                visited.insert(current);
                island.push(current);

                for n_poly_id in self.polygon(&current).neighbours.iter(){
                    if n_poly_id == &u32::MAX {
                        continue;
                    }
                    if visited.contains(n_poly_id){
                        continue;
                    }
                    queue.push(*n_poly_id);
                }

            }
            islands.push(island);

        }

        // Remove small islands: by area, not polygon count. Recast covers simple open areas
        // (a plain lake, a field) with a few big polygons, so counting polygons removed exactly
        // the big, simple areas. Kept: islands of at least ISLAND_MIN_AREA and at least
        // ISLAND_MIN_SHARE of the largest one (drops slivers and rooftop-like patches).
        let mut polygons_to_rm: Vec<u32> = Vec::new();
        let mut vertices_to_rm: Vec<u32> = Vec::new();

        const ISLAND_MIN_AREA: f32 = 4.0;
        const ISLAND_MIN_SHARE: f32 = 0.02;
        let areas: Vec<f32> = islands.iter().map(|island| island.iter().map(|id| self.polygon_area(id)).sum()).collect();
        let largest = areas.iter().copied().fold(0.0_f32, f32::max);
        let min_area = ISLAND_MIN_AREA.max(largest * ISLAND_MIN_SHARE);
        const EDGE_EPS: f32 = 0.5;
        let on_edge = |id: &u32| -> bool {
            let Some((lo, hi)) = tile else { return false };
            self.polygon(id).vertices.iter().filter_map(|v| self.vertices.get(v)).any(|v| {
                let p = v.loc.xz();
                (p.x - lo.x).abs() < EDGE_EPS || (p.x - hi.x).abs() < EDGE_EPS || (p.y - lo.y).abs() < EDGE_EPS || (p.y - hi.y).abs() < EDGE_EPS
            })
        };
        let at_edge: Vec<bool> = islands.iter().map(|island| island.iter().any(|id| on_edge(id))).collect();
        for ((island, area), edge) in islands.iter_mut().zip(areas).zip(at_edge) {
            let floor = if edge { ISLAND_MIN_AREA } else { min_area };
            if area < floor {
                for poly_id in island.iter(){
                    vertices_to_rm.extend(self.polygon(poly_id).vertices.iter());
                }
                polygons_to_rm.extend(island.drain(..)); 
            }
        }

        for polygon_id in polygons_to_rm.iter(){
            self.polygons.remove(polygon_id);
        }

        for vertex_id in vertices_to_rm.iter(){
            self.vertices.remove(vertex_id);
        }

        // Roofs last: a patch of ground joined to the rest only over a roof was kept with it,
        // and stays (taken first, the roof took it along as a small island).
        if let Some(ground) = ground {
            self.roofs_removal(ground);
        }
    }

    #[allow(unused)]
    pub(crate) fn cleanup_lower(&mut self, cutoff_height: f32){

        if self.typ != PGNavmeshType::Terrain {
            return;
        }

        if DEBUG {
            info!(" [debug] Start Cleanup navmesh");
        }


        let mut polygons_to_rm: HashSet<u32> = HashSet::with_capacity(self.polygons.len());
        let mut possible_vertices_to_rm: HashSet<u32> = HashSet::with_capacity(self.vertices.len());
        let mut vertices_to_rm: HashSet<u32> = HashSet::with_capacity(self.vertices.len());

        // if all 3 vertices are below water, remove polygon

        if DEBUG {
            info!(" [debug] total vertices {}", self.vertices.len());
            info!(" [debug] total polygons {}", self.polygons.len());
        }

        for (polygon_index, polygon) in self.polygons.iter(){

            if polygon.vertices.len() != 3 {
                if DEBUG {
                    error!(" [debug] Polygon {} has wrong number of vertices: {}", polygon_index, polygon.vertices.len());
                }

            }

            let mut low_count: u32 = 0;

            for v_index in polygon.vertices.iter(){

                let v = self.vertex(v_index);

                // info!("v loc: {}", v.loc);
                if v.loc.y < cutoff_height {
                    low_count += 1;
                    possible_vertices_to_rm.insert(*v_index);
                }
            }

            if low_count == 3 {
                polygons_to_rm.insert(*polygon_index);
            }
        }

        // info!("possible vertices to remove count: {}", possible_vertices_to_rm.len());

        for poss_v in possible_vertices_to_rm.iter(){

            let vertex_data = self.vertex(poss_v);
            let mut low_count: usize = 0;
            for v_polygon in vertex_data.polygons.iter(){
                if polygons_to_rm.contains(v_polygon){
                    low_count += 1;
                }
            }

            if low_count == vertex_data.polygons.len(){
                vertices_to_rm.insert(*poss_v);
            }

        }
        if DEBUG {
            info!(" [debug] polygons to remove count: {}", polygons_to_rm.len());
            info!(" [debug] vertices to remove count: {}", vertices_to_rm.len()); 
        }


        self.polygons.retain(|key, _| !polygons_to_rm.contains(key));
        if DEBUG {
            info!(" [debug] polygons count after: {}", self.polygons.len());
        }

        self.vertices.retain(|key, _| !vertices_to_rm.contains(key));
        if DEBUG {
            info!(" [debug] vertices count after: {}", self.vertices.len()); 
        }

        for (_polygon_index, polygon) in self.polygons.iter_mut(){
            polygon.neighbours.retain(|n| !polygons_to_rm.contains(n));
        }

        for (_vertex_id, vertex) in self.vertices.iter_mut(){
            vertex.polygons.retain(|n| !polygons_to_rm.contains(n));
        }

    }

    pub(crate) fn reorder_vertex_polygons(&mut self) {

        let mut mapping_polygons: HashMap<u32, Vec<u32>> = HashMap::new();

        for (vertex_id, vertex) in self.vertices.iter() {

            // For each polygon using a vertex, sort them in CCW order
            let mut v_polygons = vertex
                .polygons
                .iter()
                .filter(|p| **p != u32::MAX)
                .cloned()
                .collect::<Vec<_>>();

            // Sort by the angle between the Y axis and the direction from the vertex to the center of the polygon
            v_polygons.sort_unstable_by_key(|p| {
                let center: Vec2 = self.polygon(p).center(&self).xz();
                let direction = center - vertex.xz();
                let angle = Vec2::Y.angle_to(direction); // for sure Y?
                (angle * 100000.0) as i32
            });

            v_polygons.dedup_by_key(|p| *p);
            if v_polygons.is_empty() {
                v_polygons.push(u32::MAX);
            } else {
                // Reintroduce empty markers
                // For two following polygons on a vertex, check their previous / next vertices
                // If they are different, there is a hole between them

                let first = v_polygons[0];
                let last = *v_polygons.last().unwrap();
                if first == last {
                    v_polygons.push(u32::MAX);
                } else {
                    v_polygons = v_polygons
                        .windows(2)
                        .map(|pair| [pair[0], pair[1]])
                        .chain(std::iter::once([last, first]))
                        .flat_map(|[pair0, pair1]| {

                            let mut polygon0 = self.polygon(&pair0).vertices.clone();
                            polygon0.reverse();
                            let mut found = false;
                            let Some(previous0) =
                                polygon0.iter().cycle().take(polygon0.len() * 2).find(|v| {
                                    if found {
                                        return true;
                                    }
                                    if self.vertex(v).loc.distance_squared(vertex.loc)< 0.0001 {
                                        found = true;
                                    }
                                    false
                                })
                            else {
                                return vec![pair0, u32::MAX];
                            };
                            let polygon1 = self.polygon(&pair1).vertices.clone();
                            let mut found = false;
                            let Some(next1) =
                                polygon1.iter().cycle().take(polygon1.len() * 2).find(|v| {
                                    if found {
                                        return true;
                                    }
                                    if self.vertex(v).loc.distance_squared(vertex.loc)< 0.0001 {
                                        found = true;
                                    }
                                    false
                                })
                            else {
                                return vec![pair0, u32::MAX];
                            };

                            if self.vertex(previous0).loc != self.vertex(next1).loc {
                                vec![pair0, u32::MAX]
                            } else {
                                vec![pair0]
                            }
                        })
                        .collect();
                }
            }
            mapping_polygons.insert(*vertex_id, v_polygons);
        }

        for (vertex_id, v_polygons) in mapping_polygons.iter(){
            let vertex_data = self.vertices.get_mut(vertex_id).unwrap();
            vertex_data.polygons = v_polygons.clone();
        }
    }

    pub fn ray_side_intersection(
        &self, 
        origin: Vec3, 
        direction: Vec3, 
        len: f32,
        origin_polygon: u32,
    )  -> (bool, f32) {

        let mut polys_to_check: Vec<&u32> = Vec::with_capacity(10);
        let mut polys_buffer: Vec<&u32> = Vec::with_capacity(10);

        let safety: u32 = 5;
        let mut i: u32 = 0;

        let Some(origin_poly) = self.polygons.get(&origin_polygon) else {return (false, 0.0);};
        polys_to_check.extend(origin_poly.neighbours.iter());

        while i < safety {
 
            for poly_id in polys_to_check.iter(){
                let Some(poly) = self.polygons.get(*poly_id) else {continue};
                let (intersections, min_dist) = poly.ray_side_intersection(origin, direction, len, &self);
                let blocker: bool = poly_id == &&u32::MAX;

                match (intersections, blocker) {
                    (0, _) => {continue; /* Wrong side */}
                    (1, false) => {return (false, len); /* Reached end of the ray, no blockers*/}
                    (_, true) => {return (true, min_dist); /* Reached end of the ray, its a blocker*/}
                    (2, false) => {
                        // Clear polys to check
                        // Break loop, clear polys_to_check, add current neighbours of current poly to check
                        polys_buffer.extend(poly.neighbours.iter());
                        break;
                    }
                    // (A ray through more sides of one triangle than it has: bad input, e.g. a
                    // polygon id from another navmesh. Not a blocker; no crash.)
                    (_,_) => {return (false, len);}
                }

            }
            polys_to_check.clear();
            polys_to_check.extend(polys_buffer.iter());
            polys_buffer.clear();
            i += 1;

        }
        return (false, 0.0);
    }

    /// How far (XZ) a point is from the navmesh's extent (0 inside it): from the search tree's
    /// boxes, so it's cheap. None: no extent (an empty navmesh).
    /// The XZ box round all of it, (min, max) (None: empty). Worked out from its boxes each time:
    /// keep it, where it's asked often (it changes only when the navmesh does).
    pub fn extent(&self) -> Option<(Vec2, Vec2)> {
        self.bvh.extent()
    }

    pub fn distance_to_extent(&self, p: &Vec2) -> Option<f32> {
        let (lo, hi) = self.bvh.extent()?;
        Some(p.distance(p.clamp(lo, hi)))
    }

    pub fn find_nearest_point_from_outside(&self, origin: &Vec2) -> Option<(Vec2, u32)> {
        self.find_nearest_point_within(origin, f32::INFINITY).map(|(p, id, _)| (p, id))
    }

    /// The point of the navmesh nearest `origin` (a little inside its polygon), if it's nearer
    /// than `within_sq` (squared): (point, polygon, squared distance). Several navmeshes: pass the
    /// best so far, and those further off cost next to nothing.
    ///
    /// The BVH's leaves nearest first: one further off than the best found can't hold a nearer
    /// point (the nearest point lies in some leaf's box, and that box is no further than it). Was a
    /// look at every polygon, ~150 ms for a few calls over the tiles loaded (Tracy).
    pub fn find_nearest_point_within(&self, origin: &Vec2, within_sq: f32) -> Option<(Vec2, u32, f32)> {
        let mut best: Option<(Vec2, u32)> = None;
        let mut best_sq = within_sq;
        let mut check = |poly_id: u32, polygon: &PGPolygon, best_sq: &mut f32| {
            let (exact, closest) = polygon.closest_point(origin, &self);
            let dist_sq = exact.distance_squared(*origin);
            if dist_sq < *best_sq {
                *best_sq = dist_sq;
                best = Some((closest, poly_id));
            }
        };
        let any_leaf = self.bvh.nearest_first(*origin, |ids, leaf_sq| {
            if leaf_sq >= best_sq {
                return false;
            }
            for id in ids {
                if let Some(polygon) = self.polygons.get(id) {
                    check(*id, polygon, &mut best_sq);
                }
            }
            true
        });
        if !any_leaf {
            // (No BVH: every polygon.)
            for (&poly_id, polygon) in self.polygons.iter() {
                check(poly_id, polygon, &mut best_sq);
            }
        }
        best.map(|(p, id)| (p, id, best_sq))
    }

    pub fn find_nearest_point_from(&self, origin: &Vec2, target: &Vec2) -> Option<(Vec2, u32)> {

        let (start_polygon, _world_pos) = self.has_point(origin).unwrap();
        let mut visited: HashSet<u32> = HashSet::new();
        let mut to_visit: Vec<u32> = vec![start_polygon.index];
        let mut best_point: Option<Vec2> = None;
        let mut best_dist = f32::INFINITY;
        let mut best_polygon_id = start_polygon.index;

        while let Some(poly_id) = to_visit.pop() {

            if visited.contains(&poly_id) {
                continue;
            }

            visited.insert(poly_id);
            let polygon = self.polygon(&poly_id);
            let (exact, closest) = polygon.closest_point(target, &self);
            let dist = exact.distance_squared(*target);
            
            if dist < best_dist {
                best_dist = dist;
                best_point = Some(closest);
                best_polygon_id = poly_id;
            }

            for neighbor_id in polygon.neighbours.iter(){
                if !visited.contains(neighbor_id) {
                    to_visit.push(*neighbor_id);
                }    
            }
        }

        return best_point.map(|p| (p, best_polygon_id));
    }

    /// Moves the whole navmesh by `by` (world units): every vertex and the search tree's boxes.
    /// For a map placed somewhere else than it was made (e.g. a game keeping a far-off part of
    /// its world near the origin).
    pub fn translate(&mut self, by: Vec3) {
        for vertex in self.vertices.values_mut() {
            vertex.loc += by;
        }
        self.bvh.translate(by.xz());
        if let Some(triangles) = &mut self.triangles {
            triangles.translate(by);
        }
    }

    /// What on_spawn_nav works out for a navmesh arriving (its triangles, its pieces), done
    /// here instead, by the asset loader: ~10 ms on the main thread for a map tile, ~30 for the
    /// biggest (Tracy: a hitch each time the ship sailed into new tiles).
    pub(crate) fn prepare_for_spawn(&mut self) {
        self.triangles = Some(crate::multi_nav::NavTriangles::of(self));
        self.pieces = crate::multi_nav::pieces_of(&crate::multi_nav::neighbours_of(self));
    }

    /// Where this navmesh is saved in the default map folder, `./assets/game_map`.
    pub fn filename(&self) -> String {
        self.filename_in("./assets/game_map")
    }

    /// Where this navmesh is saved in the map folder `root`:
    /// `{root}/{name}/navmesh/{name}_{terrain|water}.nav.bin` (file.rs).
    pub fn filename_in(&self, root: &str) -> String {
        crate::file::nav_path(root, &self.name, crate::file::kind_name(self.typ))
    }

    // TODO: implement
    pub(crate) fn path_multi_nav(
        &self, 
        end_nav: &PGNavmesh, 
        start: &Vec2, 
        end: &Vec2,
        start_nav_entity: Entity,
        end_nav_entity: Entity,
        navs: &Query<(Entity, &PGNavmesh)>,
        agent_radius: f32,
        agent_types: &Vec<PGNavmeshType>
    )  -> Option<(Path, u32, u32)> {

        /// Crossings tried per seam (nearest first along the way) before giving up: the nearest
        /// one may be in water/land not connected to where the agent is (a lake, a fjord).
        const CROSSINGS_TRIED: usize = 6;

        let start_poly = self.has_point(start)?.0.index;
        let end_poly = end_nav.has_point(end)?.0.index;
        // Piece by piece (each navmesh's connected water), not navmesh by navmesh: the crossings
        // tried are only those joining the pieces on the way. (By navmeshes, the crossings
        // nearest the end were tried, on water of this tile not joined to where she was: out of
        // the fjord at Nidaros there was no way, into it there was.)
        let chain = search_navs_path(start_nav_entity, start_poly, end_nav_entity, end_poly, navs, agent_types)?;

        // Navmesh by navmesh along the chain: to a crossing into the next one (a pair of
        // polygons touching across the seam, centre to centre), then on from there.
        let mut nav: &PGNavmesh = self;
        let mut from = *start;
        let mut from_poly = start_poly;
        let mut way = Path { length: 0.0, path: Default::default() };

        for (next_entity, pairs) in chain.iter().skip(1) {
            let Ok((_, next_nav)) = navs.get(*next_entity) else { return None };
            // Where the two polygons meet (their centres can be far from the seam: open water's
            // triangles are big, and a way through them turned boats back at the seam): the
            // point of the next one nearest to here, and the point of this one nearest to that,
            // each just inside its triangle.
            let mut crossings: Vec<(u32, u32, Vec2, Vec2, f32)> = pairs.iter().map(|&(a, b)| {
                let pb = seam_point(next_nav.polygon(&b), next_nav, from);
                let pa = seam_point(nav.polygon(&a), nav, pb);
                (a, b, pa, pb, from.distance(pa) + pb.distance(*end))
            }).collect();
            crossings.sort_by(|x, y| x.4.total_cmp(&y.4));

            let found = crossings.into_iter().take(CROSSINGS_TRIED).find_map(|(a, b, pa, pb, _)| {
                nav.path_between_polygons(&from, &pa, from_poly, a, agent_radius).map(|leg| (a, b, pa, pb, leg.0))
            });
            let (a, b, pa, pb, mut leg) = found?;
            let _ = a;
            way.add(&mut leg);
            way.length += pa.distance(pb);
            way.path.push(pb);
            nav = next_nav;
            from = pb;
            from_poly = b;
        }

        let (mut leg, _, _) = nav.path_between_polygons(&from, end, from_poly, end_poly, agent_radius)?;
        way.add(&mut leg);
        return Some((way, start_poly, end_poly));
    }

    


}


/// The point of `poly` nearest `p`, moved just inside it (towards its centre).
fn seam_point(poly: &PGPolygon, nav: &PGNavmesh, p: Vec2) -> Vec2 {
    let [a, b, c] = poly.locs_2d(nav);
    let q = closest_point_on_triangle_2d(p, a, b, c);
    let centre = (a + b + c) / 3.0;
    let inward = ((centre - q).length() * 0.5).min(0.25);
    q + (centre - q).normalize_or_zero() * inward
}

// Search for the point in query of navmeshes
pub fn find_point<'a>(
    point:     &Vec2, 
    navs:      &Query<(Entity, &PGNavmesh)>
) -> Option<(Entity, Vec3, PGNavmeshType)> {

    let mut highest_nav_entity: Option<Entity> = None;
    let mut highest_world_pos: Vec3 = Vec3::MIN;
    let mut highest_navmesh: Option<&PGNavmesh> = None;

    for (navmesh_entity, navmesh) in navs.iter(){
        if let Some((_polygon, world_pos)) = navmesh.has_point(point){
            if world_pos.y > highest_world_pos.y {
                highest_world_pos = world_pos;
                highest_nav_entity = Some(navmesh_entity);
                highest_navmesh = Some(navmesh);
            }
        }
    }

    if let Some(nav_entity) = highest_nav_entity {
        return Some(
            (nav_entity, highest_world_pos, highest_navmesh.unwrap().typ)
        );
    }

    return None;
}


fn closest_point_on_segment_2d(p: Vec2, a: Vec2, b: Vec2) -> Vec2 {
    let ab = b - a;
    let t = (p - a).dot(ab) / ab.length_squared();
    let t_clamped = t.clamp(0.0, 1.0);
    a + ab * t_clamped
}


/// Checks if a 2D point is inside a 2D triangle
fn is_point_in_triangle_2d(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool {
    let v0 = c - a;
    let v1 = b - a;
    let v2 = p - a;

    let dot00 = v0.dot(v0);
    let dot01 = v0.dot(v1);
    let dot02 = v0.dot(v2);
    let dot11 = v1.dot(v1);
    let dot12 = v1.dot(v2);

    let inv_denom = 1.0 / (dot00 * dot11 - dot01 * dot01);
    let u = (dot11 * dot02 - dot01 * dot12) * inv_denom;
    let v = (dot00 * dot12 - dot01 * dot02) * inv_denom;

    (u >= 0.0) && (v >= 0.0) && (u + v <= 1.0)
}


/// Finds the closest point on a 2D triangle to a 2D point
pub (crate) fn closest_point_on_triangle_2d(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> Vec2 {
    // 1. If inside, return the point itself
    if is_point_in_triangle_2d(p, a, b, c) {
        return p;
    }

    // 2. If outside, clamp to the closest edge
    let closest_ab = closest_point_on_segment_2d(p, a, b);
    let closest_bc = closest_point_on_segment_2d(p, b, c);
    let closest_ca = closest_point_on_segment_2d(p, c, a);

    let d_ab = p.distance_squared(closest_ab);
    let d_bc = p.distance_squared(closest_bc);
    let d_ca = p.distance_squared(closest_ca);

    // Return the closest of the three edge points
    if d_ab < d_bc && d_ab < d_ca { closest_ab }
    else if d_bc < d_ca { closest_bc }
    else { closest_ca }
}

#[cfg(test)]
mod roof_tests {
    use super::*;
    use crate::ground::Ground;

    /// Quads (corners, each (x, y, z), in order round it) as one navmesh; quads sharing a
    /// corner point (the same position) share the vertex.
    fn quads(qs: &[[Vec3; 4]]) -> PGNavmesh {
        let mut points: Vec<Vec3> = Vec::new();
        let mut tris = Vec::new();
        let index = |p: Vec3, points: &mut Vec<Vec3>| -> u32 {
            if let Some(i) = points.iter().position(|q| q.distance(p) < 1e-4) { return i as u32 }
            points.push(p);
            (points.len() - 1) as u32
        };
        for q in qs {
            let [a, b, c, d] = q.map(|p| index(p, &mut points));
            tris.extend([[c, b, a], [d, c, a]]);
        }
        PGNavmesh::from_triangles("t", &points, &tris, PGNavmeshType::Terrain)
    }

    /// A flat quad from (x0, z0) to (x1, z1) at height y; or pitched: y at z0, y + pitch at z1.
    fn quad(x0: f32, z0: f32, x1: f32, z1: f32, y: f32, pitch: f32) -> [Vec3; 4] {
        [Vec3::new(x0, y, z0), Vec3::new(x1, y, z0), Vec3::new(x1, y + pitch, z1), Vec3::new(x0, y + pitch, z1)]
    }

    /// Flat ground at 0 (a 0..20 grid): a patch 0.2 over it (Recast's lift) goes onto it; one
    /// 1.0 over it stays (more than the lift), and one lifted to 0.3 over a deck's planks at 0.15
    /// goes onto the planks.
    #[test]
    fn ground_put_back_on_the_ground() {
        let ground = Ground { lo: Vec2::ZERO, step: Vec2::splat(4.0), nx: 6, nz: 6, y: vec![0.0; 36] };
        let mut nav = quads(&[quad(1.0, 1.0, 3.0, 3.0, 0.2, 0.0), quad(5.0, 1.0, 7.0, 3.0, 1.0, 0.0), quad(9.0, 1.0, 11.0, 3.0, 0.3, 0.0)]);
        let deck = [Vec3::new(8.0, 0.15, 0.0), Vec3::new(12.0, 0.15, 0.0), Vec3::new(8.0, 0.15, 4.0)];
        let deck2 = [Vec3::new(12.0, 0.15, 0.0), Vec3::new(12.0, 0.15, 4.0), Vec3::new(8.0, 0.15, 4.0)];
        let surfaces = crate::ground::Surfaces::new(&[deck, deck2]);
        let moved = nav.onto_ground(&ground, &surfaces, 0.35, 0.0875);
        assert_eq!(moved, 8);
        let height = |x: f32| nav.vertices.values().filter(|v| (v.loc.x - x).abs() < 1e-3).map(|v| v.loc.y).next().unwrap();
        assert_eq!(height(1.0), 0.0);
        assert_eq!(height(5.0), 1.0);
        assert_eq!(height(9.0), 0.15);
    }

    /// A deck at 0.2 (x 0..4) with a skirt past its end (x 4..5) down to a seabed at -0.7: the
    /// skirt's corners come back to the deck's edge, at its height; a patch of shore beyond (x
    /// 6..7, its ground not deep) stays.
    #[test]
    fn deck_skirts_pulled_in() {
        let skirt = [Vec3::new(4.0, 0.2, 0.0), Vec3::new(4.6, -0.7, 0.0), Vec3::new(4.6, -0.7, 2.0), Vec3::new(4.0, 0.2, 2.0)];
        let mut nav = quads(&[quad(0.0, 0.0, 4.0, 2.0, 0.2, 0.0), skirt, quad(6.0, 0.0, 7.0, 2.0, -0.4, 0.0)]);
        let deck = [[Vec3::new(0.0, 0.2, 0.0), Vec3::new(4.0, 0.2, 0.0), Vec3::new(4.0, 0.2, 2.0)], [Vec3::new(0.0, 0.2, 0.0), Vec3::new(4.0, 0.2, 2.0), Vec3::new(0.0, 0.2, 2.0)]];
        let surfaces = crate::ground::Surfaces::new(&deck);
        let moved = nav.pull_in_deck_skirts(&surfaces, 0.35, 0.35, |p| p.x > 4.3 && p.x < 5.5);
        assert_eq!(moved, 2, "the skirt's two outer corners");
        assert_eq!(nav.polygons.len(), 6);
        assert!(nav.vertices.values().filter(|v| v.loc.x < 5.0).all(|v| v.loc.x <= 4.0 + 1e-4 && (v.loc.y - 0.2).abs() < 1e-4));
        assert!(nav.vertices.values().any(|v| (v.loc.x - 7.0).abs() < 1e-4 && v.loc.y == -0.4), "the shore");
    }

    /// Over terrain rising 0.2 a unit along z: a pitched patch 5 over it goes, at the tile's
    /// edge (x = 0) and touching the ground at a corner alike; a flat one 3 over it (a dock)
    /// stays, and one lying on the terrain (a ledge) at the edge. Without the terrain, all stay.
    #[test]
    fn roofs_go() {
        let ground = Ground { lo: Vec2::ZERO, step: Vec2::splat(10.0), nx: 41, nz: 41, y: (0..41 * 41).map(|i| (i / 41) as f32 * 2.0).collect() };
        let make = || quads(&[
            quad(0.0, 0.0, 20.0, 20.0, 2.0, 0.0),     // the ground
            quad(0.0, 24.0, 2.5, 26.5, 10.0, 1.5),    // a roof at the edge (terrain ~5)
            quad(20.0, 20.0, 23.0, 23.0, 9.0, 1.5),   // a roof at the ground's corner (20, 20)
            quad(5.0, 40.0, 10.0, 45.0, 11.0, 0.0),   // a dock (terrain ~8)
            quad(0.0, 100.0, 2.5, 102.5, 20.3, 0.3),  // a ledge on the terrain (~20)
        ]);
        let tile = Some((Vec2::ZERO, Vec2::splat(400.0)));
        let left = |nav: &PGNavmesh, x: f32, z: f32| nav.polygons.values().any(|p| p.locs(nav).iter().any(|l| (l.x - x).abs() < 0.01 && (l.z - z).abs() < 0.01));
        let mut nav = make();
        nav.islands_removal(tile, Some(&ground));
        assert!(left(&nav, 20.0, 0.0), "the ground");
        assert!(left(&nav, 20.0, 20.0), "the ground's corner the roof touched");
        assert!(!left(&nav, 2.5, 26.5), "the roof at the edge");
        assert!(!left(&nav, 23.0, 23.0), "the roof at the corner");
        assert!(left(&nav, 10.0, 45.0), "the dock");
        assert!(left(&nav, 2.5, 102.5), "the ledge");
        let mut nav = make();
        nav.islands_removal(tile, None);
        assert!(left(&nav, 2.5, 26.5) && left(&nav, 23.0, 23.0), "the roofs, without the terrain");
    }
}
