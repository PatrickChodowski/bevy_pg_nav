use bevy::prelude::*;
use bevy::platform::collections::{HashSet};
use bevy::tasks::{block_on, futures_lite::future, AsyncComputeTaskPool, Task};
use std::collections::VecDeque;
use std::sync::Arc;

use crate::pgnavmesh::{PGNavmesh, PGNavmeshType, closest_point_on_triangle_2d};
use crate::pathfinding::Path;
use crate::types::PGPolygon;


pub (crate) struct PGMultiNavPlugin;

impl Plugin for PGMultiNavPlugin {
    fn build(&self, app: &mut App) {
        app
        .add_message::<ConnectNavs>()
        .init_resource::<SeamTasks>()
        .init_resource::<PieceTasks>()
        .add_observer(on_spawn_nav)
        .add_observer(on_despawn_nav)
        .add_systems(Update, (finish_seams.run_if(|t: Res<SeamTasks>| !t.0.is_empty()), connect_navs.run_if(on_message::<ConnectNavs>)).chain())
        .add_systems(Update, finish_pieces.run_if(|t: Res<PieceTasks>| !t.0.is_empty()))
        ;
    }
}

/// A navmesh's triangles (polygon id, its corners) and their XZ extent, made once when it
/// arrives, shared with the seam tasks (no copy of the navmesh).
#[derive(Component, Clone, Debug)]
pub struct NavTriangles {
    tris:   Arc<Vec<(u32, [Vec3; 3])>>,
    lo:     Vec2,
    hi:     Vec2,
}

impl NavTriangles {
    pub fn of(nav: &PGNavmesh) -> Self {
        let tris: Vec<(u32, [Vec3; 3])> = nav.polygons.iter().map(|(id, p)| (*id, p.locs(nav))).collect();
        let (lo, hi) = tris.iter().fold((Vec2::MAX, Vec2::MIN), |(lo, hi), (_, t)| {
            (lo.min(t[0].xz()).min(t[1].xz()).min(t[2].xz()), hi.max(t[0].xz()).max(t[1].xz()).max(t[2].xz()))
        });
        Self { tris: Arc::new(tris), lo, hi }
    }

    /// Moved with its navmesh (PGNavmesh::translate).
    pub(crate) fn translate(&mut self, by: Vec3) {
        for (_, corners) in Arc::make_mut(&mut self.tris).iter_mut() {
            for c in corners.iter_mut() {
                *c += by;
            }
        }
        self.lo += by.xz();
        self.hi += by.xz();
    }

    /// Whether two navmeshes' extents come within the seam gap of each other.
    fn near(&self, other: &Self) -> bool {
        let (lo, hi) = (self.lo.max(other.lo) - SEAM_GAP, self.hi.min(other.hi) + SEAM_GAP);
        lo.x <= hi.x && lo.y <= hi.y
    }
}

/// Pieces (PGNavmesh::pieces) being worked out in the background: (navmesh, its pieces).
#[derive(Resource, Default)]
struct PieceTasks(Vec<(Entity, Task<bevy::platform::collections::HashMap<u32, u32>>)>);

/// Each polygon's piece, from each polygon's neighbours: the polygons joined to each other by
/// neighbours, one piece each (numbered from 0).
pub fn pieces_of(neighbours: &[(u32, Vec<u32>)]) -> bevy::platform::collections::HashMap<u32, u32> {
    let next: bevy::platform::collections::HashMap<u32, &Vec<u32>> = neighbours.iter().map(|(p, n)| (*p, n)).collect();
    let mut piece = bevy::platform::collections::HashMap::with_capacity(neighbours.len());
    let mut count = 0;
    for (p, _) in neighbours {
        if piece.contains_key(p) {
            continue;
        }
        piece.insert(*p, count);
        let mut stack = vec![*p];
        while let Some(q) = stack.pop() {
            for n in next.get(&q).into_iter().flat_map(|ns| ns.iter()) {
                if next.contains_key(n) && !piece.contains_key(n) {
                    piece.insert(*n, count);
                    stack.push(*n);
                }
            }
        }
        count += 1;
    }
    piece
}

/// A navmesh's neighbours, for pieces_of.
pub fn neighbours_of(nav: &PGNavmesh) -> Vec<(u32, Vec<u32>)> {
    // Over an edge only: a polygon's `neighbours` include those touching it at a corner, and a
    // way doesn't go through a corner (water pinched to a point by a shore is two pieces).
    nav.polygons.iter().map(|(id, p)| {
        let across = p.neighbours.iter().copied().filter(|n| {
            nav.polygons.get(n).is_some_and(|q| q.vertices.iter().filter(|v| p.vertices.contains(v)).count() >= 2)
        }).collect();
        (*id, across)
    }).collect()
}

/// Pieces worked out: onto their navmeshes (if still there).
fn finish_pieces(mut tasks: ResMut<PieceTasks>, mut navs: Query<&mut PGNavmesh>) {
    tasks.0.retain_mut(|(nav, task)| {
        let Some(pieces) = block_on(future::poll_once(task)) else { return true };
        if let Ok(mut nav) = navs.get_mut(*nav) {
            nav.pieces = pieces;
        }
        false
    });
}

/// Seam matching running in the background: (new navmesh, neighbour, the pairs).
#[derive(Resource, Default)]
struct SeamTasks(Vec<(Entity, Entity, Task<Vec<(u32, u32)>>)>);

/// A navmesh arriving: its triangles, and the seams with every navmesh of its kind it comes near
/// worked out in the background (tens of ms for neighbouring map tiles of ~20,000 polygons each,
/// a hitch on the main thread). They're connected once done (finish_seams), a frame or two later.
fn on_spawn_nav(
    trigger:   On<Add<PGNavmesh>>,
    mut commands: Commands,
    navs:      Query<(Entity, &PGNavmesh, Option<&NavTriangles>)>,
    mut tasks: ResMut<SeamTasks>,
    mut piece_tasks: ResMut<PieceTasks>,
){
    let Ok((a_entity, a_nav, _)) = navs.get(trigger.entity) else {return};
    // (Loaded from a file: both made by the loader. Made in code: here.)
    let a_tris = a_nav.triangles.clone().unwrap_or_else(|| NavTriangles::of(a_nav));
    commands.entity(a_entity).insert(a_tris.clone());
    let pool = AsyncComputeTaskPool::get();
    if a_nav.pieces.is_empty() {
        let neighbours = neighbours_of(a_nav);
        piece_tasks.0.push((a_entity, pool.spawn(async move { pieces_of(&neighbours) })));
    }

    for (entity, nav, tris) in navs.iter(){

        // Only neighbouring navmeshes of the same kind (terrain-terrain across map chunks,
        // water-water). Terrain and water overlap in the shallows but mustn't be joined.
        if entity == a_entity || nav.typ != a_nav.typ {
            continue;
        }
        let b_tris = match tris {
            Some(t) => t.clone(),
            None => {
                // (Arrived this same frame: its own observer adds them; made here as well.)
                let t = nav.triangles.clone().unwrap_or_else(|| NavTriangles::of(nav));
                commands.entity(entity).insert(t.clone());
                t
            }
        };
        if !a_tris.near(&b_tris) {
            continue;
        }
        let (a, b) = (a_tris.tris.clone(), b_tris.tris.clone());
        // polygon pairs are (a polygon, b polygon): entity1 must be a_entity.
        tasks.0.push((a_entity, entity, pool.spawn(async move { triangle_pairs(&a, &b) })));
    }

}

/// Seam tasks that are done: their navmeshes connected (if both are still there).
fn finish_seams(mut tasks: ResMut<SeamTasks>, navs: Query<(), With<PGNavmesh>>, mut writer: MessageWriter<ConnectNavs>) {
    tasks.0.retain_mut(|(a, b, task)| {
        let Some(pairs) = block_on(future::poll_once(task)) else { return true };
        if !pairs.is_empty() && navs.contains(*a) && navs.contains(*b) {
            writer.write(ConnectNavs { nav_entity1: *a, nav_entity2: *b, polygon_pairs: pairs });
        }
        false
    });
}

/// How far apart (world units) neighbouring navmeshes' triangles may be and still connect. The
/// navmeshes of neighbouring map tiles don't always meet: the bake can lose a sample cell along a
/// tile's edge (1.33 for water, 0.6 for terrain), leaving a strip of nothing between them that
/// no boat or walker would cross. Within this, they connect, and a move across jumps the strip
/// (multi_nav_clamp_move). Kept small: anything thinner than it lying along a seam (a spit of
/// land, a wall) can be crossed. A tile baked without its neighbours loaded loses a cell on
/// every edge, and two such tiles leave a strip wider than this: bake with the neighbours
/// (the game's navmesh_seams test catches it).
pub const SEAM_GAP: f32 = 1.5;

/// XZ bounds of a navmesh triangle.
fn triangle_bounds(poly: &PGPolygon, nav: &PGNavmesh) -> (Vec2, Vec2) {
    let [a, b, c] = poly.locs(nav);
    (a.xz().min(b.xz()).min(c.xz()), a.xz().max(b.xz()).max(c.xz()))
}

/// Pairs (polygon of `a`, polygon of `b`) whose triangles overlap or touch: where the two
/// navmeshes connect. Only triangles in the strip where the navmeshes' bounds overlap can
/// touch, and those are bucketed on a grid, so neighbouring map tiles with tens of thousands
/// of polygons each cost only their seam, not every pair (which froze the game).
pub fn polygon_pairs(a: &PGNavmesh, b: &PGNavmesh) -> Vec<(u32, u32)> {
    triangle_pairs(&NavTriangles::of(a).tris, &NavTriangles::of(b).tris)
}

/// polygon_pairs on the navmeshes' triangles (polygon id, corners).
fn triangle_pairs(a: &[(u32, [Vec3; 3])], b: &[(u32, [Vec3; 3])]) -> Vec<(u32, u32)> {
    // Touching, or within the seam gap.
    const EPS: f32 = SEAM_GAP;
    let bounds = |tris: &[(u32, [Vec3; 3])]| -> Vec<(usize, Vec2, Vec2)> {
        tris.iter().enumerate().map(|(i, (_, t))| (i, t[0].xz().min(t[1].xz()).min(t[2].xz()), t[0].xz().max(t[1].xz()).max(t[2].xz()))).collect()
    };
    let (ba, bb) = (bounds(a), bounds(b));
    let extent = |v: &[(usize, Vec2, Vec2)]| v.iter().fold((Vec2::MAX, Vec2::MIN), |(lo, hi), (_, l, h)| (lo.min(*l), hi.max(*h)));
    let ((alo, ahi), (blo, bhi)) = (extent(&ba), extent(&bb));
    let (lo, hi) = (alo.max(blo) - EPS, ahi.min(bhi) + EPS);
    if lo.x > hi.x || lo.y > hi.y {
        return Vec::new(); // the navmeshes don't touch
    }
    let touches = |l: Vec2, h: Vec2, lo: Vec2, hi: Vec2| l.x <= hi.x && h.x >= lo.x && l.y <= hi.y && h.y >= lo.y;
    let ca: Vec<_> = ba.into_iter().filter(|(_, l, h)| touches(*l, *h, lo, hi)).collect();
    let cb: Vec<_> = bb.into_iter().filter(|(_, l, h)| touches(*l, *h, lo, hi)).collect();
    if ca.is_empty() || cb.is_empty() {
        return Vec::new();
    }

    // Grid over the overlap, cells about the size of a candidate triangle.
    let mean = cb.iter().map(|(_, l, h)| (*h - *l).max_element()).sum::<f32>() / cb.len() as f32;
    let cell = mean.max(0.05);
    let size = hi - lo;
    let (cols, rows) = (((size.x / cell).ceil() as usize).clamp(1, 4096), ((size.y / cell).ceil() as usize).clamp(1, 4096));
    let to_cell = |p: Vec2| {
        let g = ((p - lo) / size.max(Vec2::splat(1e-6)) * Vec2::new(cols as f32, rows as f32)).floor();
        (g.x.clamp(0.0, (cols - 1) as f32) as usize, g.y.clamp(0.0, (rows - 1) as f32) as usize)
    };
    let mut grid: Vec<Vec<usize>> = vec![Vec::new(); cols * rows];
    for (k, (_, l, h)) in cb.iter().enumerate() {
        let ((c0, r0), (c1, r1)) = (to_cell(*l - EPS), to_cell(*h + EPS));
        for r in r0..=r1 {
            for c in c0..=c1 {
                grid[r * cols + c].push(k);
            }
        }
    }

    let mut pairs = Vec::new();
    let mut seen = vec![usize::MAX; cb.len()];
    for (i, (ai, l, h)) in ca.iter().enumerate() {
        let (a_id, a_tri) = &a[*ai];
        let ((c0, r0), (c1, r1)) = (to_cell(*l - EPS), to_cell(*h + EPS));
        for r in r0..=r1 {
            for c in c0..=c1 {
                for &k in &grid[r * cols + c] {
                    if seen[k] == i {
                        continue; // already tested from another cell
                    }
                    seen[k] = i;
                    let (bi, bl, bh) = &cb[k];
                    let (b_id, b_tri) = &b[*bi];
                    if touches(*l - EPS, *h + EPS, *bl, *bh) && !crate::types::sat_separated_by(a_tri, b_tri, EPS) {
                        pairs.push((*a_id, *b_id));
                    }
                }
            }
        }
    }
    pairs
}

fn on_despawn_nav(
    trigger:    On<Remove<PGNavmesh>>,
    mut navs:   Query<(Entity, &mut PGNavmesh)>
){
    for (entity, mut nav) in navs.iter_mut(){
        if entity == trigger.entity {
            continue;
        }
        if nav.conns.contains_key(&trigger.entity) {
           nav.conns.remove(&trigger.entity);
        }
    }
}

fn connect_navs(
    mut reader: MessageReader<ConnectNavs>,
    mut navs:   Query<&mut PGNavmesh>,
){
    for msg in reader.read(){
        let Ok([mut nav1, mut nav2]) = navs.get_many_mut([msg.nav_entity1, msg.nav_entity2]) else { continue };
        let reversed: Vec<(u32, u32)> = msg.polygon_pairs.iter().map(|&(a, b)| (b, a)).collect();
        nav1.conns.insert(msg.nav_entity2, msg.polygon_pairs.clone());
        nav2.conns.insert(msg.nav_entity1, reversed);
    }
}


// Helpers for managing search paths when there is multiple navigation meshes, types, etc. (Navigation mesh per tile.)

// Current usages:

// clamp_move()

/* 
    let move_direction = Vec2::new(trigger.value.x, -trigger.value.y).normalize();
    let move_data = move_direction*player_movement.speed*time.delta_secs();
    let potential_new_pos = player_transform.translation.xz() + move_data;

    let mut maybe_nav: Option<&PGNavmesh> = None;
    for nav in navs.iter(){
        if nav.typ == player_movement.navmesh_type {
            maybe_nav = Some(nav);
            break;
        }
    }

    let Some(nav) = maybe_nav else {return};
    if player_movement.last_polygon.is_none(){
        if let Some((poly, _loc)) = nav.has_point(&player_transform.translation.xz()){
            player_movement.last_polygon = Some(poly.index);
        }
    }

    let Some(last_polygon) = player_movement.last_polygon else {panic!("dupa")};
    let (new_pos, new_poly) = nav.clamp_move(potential_new_pos, last_polygon);
    player_movement.last_polygon = Some(new_poly);

    // // Need new move data if the position was adjusted
    let new_move_data = new_pos.xz() - player_transform.translation.xz();

    // Look to based if we are in combat
    let look_to = if let Some(combat_look_to) = maybe_combat_look_to {
        combat_look_to - player_transform.translation.xz()
    } else {
        new_move_data
    };

    player_movement.smooth_rotate_move(new_move_data, look_to, &mut player_transform);
    player_transform.translation.y = new_pos.y - 1.75;
    commands.entity(player_entity).insert(Moved{finished: false, last_dir: new_move_data});
*/

// Path Points:
/*
    if let Some(path) = navmesh.path_points(&find_path.from, &find_path.to, movement.agent_radius){
        let move_task = MoveTask::new(path.0, find_path.to, path.1, find_path.limit_distance, find_path.target_entity, find_path.peripheral); 
        commands.entity(entity).remove::<FindPathTask>();    
        commands.entity(entity).insert(move_task);
    }

*/


pub fn multi_nav_clamp_move(
    current_nav_entity: Entity,
    current_polygon_id: u32,
    target:             Vec2,
    navs:               &Query<(Entity, &PGNavmesh)>,
) -> (Entity, Vec3, u32) {

    let Ok((_nav_entity, current_nav)) = navs.get(current_nav_entity) else {panic!("Missing navmesh")};
    let current_poly = current_nav.polygon(&current_polygon_id);

    // If same polygon
    if let Some(pos) = current_poly.has_point(target, &current_nav){
        return (current_nav_entity, pos, current_polygon_id)
    };

    // Across the seam into a neighbouring tile's navmesh, onto it: there. (Its polygon needn't be
    // one paired with this one at the seam: a step across lands a little in, and the nearest
    // point of a paired polygon put it off where it was going, up to the better part of a unit
    // sideways: a boat read that as running onto rocks.)
    for other_nav_entity in current_nav.conns.keys() {
        let Ok((_entity, other_nav)) = navs.get(*other_nav_entity) else {continue};
        if let Some((poly, pos)) = other_nav.has_point(&target) {
            return (*other_nav_entity, pos, poly.index);
        }
    }

    let mut candidates: Vec<(Entity, &PGNavmesh, u32)> = Vec::new();
    
    // Check neighbouring polygons from the same navmesh
    for n in current_poly.neighbours.iter(){
        candidates.push((current_nav_entity, current_nav, *n));
    }

    // Check if this polygon is in the navmesh connections to other navmesh
    for (other_nav_entity, poly_pairs) in current_nav.conns.iter(){
        let Ok((_entity, other_nav)) = navs.get(*other_nav_entity) else {continue};
        for poly_pair in poly_pairs.iter(){
            if poly_pair.0 == current_polygon_id {
                candidates.push((*other_nav_entity, other_nav, poly_pair.1));
            }
        }
    }

    let mut closest_point: Vec2 = target;
    let mut closest_point_height: f32 = 0.0;
    let mut min_dist_sq: f32 = f32::MAX;
    let mut closest_poly_index: u32 = current_polygon_id;
    let mut closest_point_navmesh_entity = current_nav_entity;

    // Search for the nearest point across all candidates. Another navmesh's polygon counts as
    // the seam gap nearer (SEAM_GAP): a move into the strip between two tiles' navmeshes goes
    // on across it (ties keep the current navmesh: candidates of this one come first).
    for (candidate_nav_entity, candidate_nav, candidate_polygon_id) in &candidates {
        let candidate_polygon = candidate_nav.polygon(&candidate_polygon_id);
        let [a, b, c] = candidate_polygon.locs_2d(candidate_nav);
        let clamped_2d = closest_point_on_triangle_2d(target, a,b,c);
        let mut dist = clamped_2d.distance(target);
        if *candidate_nav_entity != current_nav_entity {
            dist = (dist - SEAM_GAP).max(0.0);
        }
        let dist_sq = dist * dist;
        if dist_sq < min_dist_sq {
            min_dist_sq = dist_sq;
            closest_point = clamped_2d;
            closest_poly_index = *candidate_polygon_id;
            closest_point_height = candidate_polygon.get_height(closest_point, &candidate_nav);
            closest_point_navmesh_entity = *candidate_nav_entity;
        }
    }

    return (
        closest_point_navmesh_entity, 
        Vec3::new(closest_point.x, closest_point_height, closest_point.y), 
        closest_poly_index
    );
}


/// How far off its navmesh (units) a path may start: it starts from the nearest point on it.
const START_SNAP: f32 = 20.0;

pub fn multi_nav_path_points(
    navs:         &Query<(Entity, &PGNavmesh)>,
    start:        &Vec2, 
    end:          &Vec2,
    agent_radius: f32,
    agent_types:  &Vec<PGNavmeshType>
) -> Option<(Path, u32, u32)> {

    // Navmesh Entity, navmesh, polygon, loc
    let mut maybe_start_data: Option<(Entity, &PGNavmesh, &PGPolygon, Vec3)> = None;
    let mut maybe_end_data:  Option<(Entity, &PGNavmesh, &PGPolygon, Vec3)> = None;

    // Get the Navmeshes and polygons for start and end of the path
    for (nav_entity, nav) in navs.iter(){
        if !agent_types.contains(&nav.typ){
            continue;
        }

        if maybe_start_data.is_none(){
            if let Some((poly, loc)) = nav.has_point(start) {
                maybe_start_data = Some((nav_entity, nav, poly, loc));
            }
        }

        if maybe_end_data.is_none(){
            if let Some((poly, loc)) = nav.has_point(end) {
                maybe_end_data = Some((nav_entity, nav, poly, loc));
            }
        }

        if maybe_start_data.is_some() & maybe_end_data.is_some(){
            break;
        }
    }

    // A start just off the navmesh (a boat pushed onto a sandbank, someone at its very edge):
    // the path starts from its nearest point, within START_SNAP, so they get back onto it.
    let mut snapped_start: Option<Vec2> = None;
    if maybe_start_data.is_none() {
        let mut best: Option<(f32, Entity, &PGNavmesh, u32, Vec2)> = None;
        for (nav_entity, nav) in navs.iter() {
            if !agent_types.contains(&nav.typ) {
                continue;
            }
            // (Its nearest point is looked for over all its polygons: only navmeshes that can
            // have one within reach. A start far from every loaded navmesh then costs nothing.)
            if nav.distance_to_extent(start).is_some_and(|d| d > START_SNAP) {
                continue;
            }
            let Some((p, poly)) = nav.find_nearest_point_from_outside(start) else { continue };
            let d = p.distance(*start);
            if d <= START_SNAP && best.as_ref().is_none_or(|b| d < b.0) {
                best = Some((d, nav_entity, nav, poly, p));
            }
        }
        if let Some((d, nav_entity, nav, poly, p)) = best {
            let polygon = nav.polygon(&poly);
            let loc = Vec3::new(p.x, polygon.get_height(p, nav), p.y);
            debug!("Start {start} is {d:.1} off the navmesh: from {p} instead");
            maybe_start_data = Some((nav_entity, nav, polygon, loc));
            snapped_start = Some(p);
        }
    }
    let start = snapped_start.as_ref().unwrap_or(start);

    // No start_data is a problem
    let Some(start_data) = maybe_start_data else {
        warn!("Couldnt find start data for {}", start);
        return None;
    };

    let Some(end_data) = maybe_end_data else {
        warn!("Couldnt find end data for {}", end);
        return None;
    };


    // Scenario 0: same navmesh for start and end:
    // (Of different pieces of it, a way over the others' water: path_multi_nav.)
    let same_piece = match (start_data.1.piece(start_data.2.index), end_data.1.piece(end_data.2.index)) {
        (Some(a), Some(b)) => a == b,
        _ => true,
    };
    if start_data.0 == end_data.0 && same_piece {
        return start_data.1.path_between_polygons(
            start, 
            end, 
            start_data.2.index, 
            end_data.2.index, 
            agent_radius
        );
    } else {

    // Different navmeshes needing connections
        return start_data.1.path_multi_nav(
            end_data.1, 
            start, 
            end,
            start_data.0,
            end_data.0,
            &navs,
            agent_radius,
            agent_types
        );

    }

}

#[derive(Message)]
struct ConnectNavs {
    nav_entity1: Entity,
    nav_entity2: Entity,
    polygon_pairs: Vec<(u32, u32)> // polygon from entity1 and polygon from entity2
}


// Graph search for connections between navmesh A and navmesh B
pub (crate) fn search_navs_path(
    start:       Entity,
    start_poly:  u32,
    end:         Entity,
    end_poly:    u32,
    navs:        &Query<(Entity, &PGNavmesh)>,
    agent_types: &Vec<PGNavmeshType>
) -> Option<Vec<(Entity, Vec<(u32, u32)>)>> {
    // The pieces of water (or land) on the way, each a navmesh and its piece there (None: its
    // pieces aren't worked out yet, it's taken as one), and the crossings into each.
    type Node = (Entity, Option<u32>);
    let piece = |e: Entity, poly: u32| navs.get(e).ok().and_then(|(_, n)| n.piece(poly));
    let (from, to): (Node, Node) = ((start, piece(start, start_poly)), (end, piece(end, end_poly)));
    let at_end = |n: Node| n.0 == to.0 && (n.1.is_none() || to.1.is_none() || n.1 == to.1);
    if at_end(from) {
        return Some(vec![(start, vec![])]);
    }

    let mut visited: HashSet<Node> = HashSet::new();
    let mut queue:   VecDeque<(Node, Vec<(Entity, Vec<(u32, u32)>)>)> = VecDeque::new();
    queue.push_back((from, vec![(start, vec![])]));
    visited.insert(from);

    while let Some((node, path)) = queue.pop_front() {
        let Ok((_nav_entity, nav)) = navs.get(node.0) else { continue };
        if !agent_types.contains(&nav.typ){
            continue;
        }
        // Its crossings, by the piece each leads into.
        let mut onward: Vec<(Node, Vec<(u32, u32)>)> = Vec::new();
        for (neighbour, pairs) in &nav.conns {
            let Ok((_, next)) = navs.get(*neighbour) else { continue };
            for &(a, b) in pairs {
                if node.1.is_some() && nav.piece(a).is_some_and(|p| Some(p) != node.1) {
                    continue;
                }
                let key = (*neighbour, next.piece(b));
                match onward.iter_mut().find(|(k, _)| *k == key) {
                    Some((_, v)) => v.push((a, b)),
                    None => onward.push((key, vec![(a, b)])),
                }
            }
        }
        for (key, pairs) in onward {
            if !visited.insert(key) { continue; }
            let mut new_path = path.clone();
            new_path.push((key.0, pairs));
            if at_end(key) {
                return Some(new_path);
            }
            queue.push_back((key, new_path));
        }
    }

    None
}


#[cfg(test)]
mod pair_tests {
    use super::*;
    use crate::types::PGVertex;
    use bevy::platform::collections::HashSet;

    /// Neighbouring navmeshes get connected both ways (seams worked out in the background),
    /// whether they arrive in the same frame or one after the other.
    #[test]
    fn neighbours_get_connected() {
        for same_frame in [true, false] {
            let mut app = App::new();
            app.add_plugins(MinimalPlugins).add_plugins(PGMultiNavPlugin);
            let a = app.world_mut().spawn(grid_nav(0.0, 4)).id();
            if !same_frame {
                app.update();
            }
            let b = app.world_mut().spawn(grid_nav(4.0, 4)).id();
            for _ in 0..200 {
                app.update();
                let w = app.world();
                if w.get::<PGNavmesh>(a).unwrap().conns.contains_key(&b) && w.get::<PGNavmesh>(b).unwrap().conns.contains_key(&a) {
                    break;
                }
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
            let w = app.world();
            assert!(w.get::<PGNavmesh>(a).unwrap().conns.get(&b).is_some_and(|c| !c.is_empty()), "a -> b (same frame: {same_frame})");
            assert!(w.get::<PGNavmesh>(b).unwrap().conns.get(&a).is_some_and(|c| !c.is_empty()), "b -> a (same frame: {same_frame})");
        }
    }

    /// A navmesh of 2 triangles per cell over `cells` x `cells` unit cells starting at `x0`.
    fn grid_nav(x0: f32, cells: u32) -> PGNavmesh {
        let mut nav = PGNavmesh::default();
        let n = cells + 1;
        for j in 0..n {
            for i in 0..n {
                let id = j * n + i;
                nav.vertices.insert(id, PGVertex { index: id, loc: Vec3::new(x0 + i as f32, 0.0, j as f32), polygons: vec![] });
            }
        }
        let mut id = 0;
        for j in 0..cells {
            for i in 0..cells {
                let v = j * n + i;
                for tri in [[v, v + n, v + 1], [v + 1, v + n, v + n + 1]] {
                    nav.polygons.insert(id, PGPolygon { index: id, vertices: tri.to_vec(), neighbours: HashSet::new() });
                    id += 1;
                }
            }
        }
        nav
    }

    fn brute(a: &PGNavmesh, b: &PGNavmesh) -> Vec<(u32, u32)> {
        let mut out = vec![];
        for (ia, pa) in &a.polygons {
            for (ib, pb) in &b.polygons {
                if pa.touches(pb, a, b, SEAM_GAP) { out.push((*ia, *ib)); }
            }
        }
        out.sort();
        out
    }

    #[test]
    fn seam_pairs_match_the_brute_force_ones() {
        let (a, b) = (grid_nav(0.0, 6), grid_nav(6.0, 6)); // edge to edge at x = 6
        let mut fast = polygon_pairs(&a, &b);
        fast.sort();
        let slow = brute(&a, &b);
        assert!(!slow.is_empty());
        assert_eq!(fast, slow);
    }

    #[test]
    fn a_gap_along_the_seam_still_connects() {
        let a = grid_nav(0.0, 4);
        assert!(!polygon_pairs(&a, &grid_nav(4.00001, 4)).is_empty(), "rounding");
        // The bake's lost cell along a tile edge (water: 1.33).
        assert!(!polygon_pairs(&a, &grid_nav(4.0 + 1.33, 4)).is_empty(), "a lost sample cell");
        assert!(polygon_pairs(&a, &grid_nav(4.0 + SEAM_GAP + 0.5, 4)).is_empty(), "a real gap doesn't");
    }

    /// West of Bergen (north_europe_11_9 into the open sea of 10_9): 11_9's water navmesh stops
    /// 1.33 short of the tile edge at x = 4400, where 10_9's starts. A boat at 11_9's edge
    /// steering west goes on into 10_9, and back. (Skipped without the game's maps.)
    #[test]
    fn a_boat_crosses_the_seam_west_of_bergen() {
        use bevy::ecs::system::RunSystemOnce;
        let load = |name: &str| -> Option<PGNavmesh> {
            let path = format!("../doomhalla/assets/game_map/{name}/navmesh/{name}_water.nav.json");
            serde_json::from_str(&std::fs::read_to_string(path).ok()?).ok()
        };
        let (Some(mut east), Some(mut west)) = (load("north_europe_11_9"), load("north_europe_10_9")) else { return };
        let mut world = World::new();
        let (e, w) = (world.spawn_empty().id(), world.spawn_empty().id());
        let pairs = polygon_pairs(&east, &west);
        assert!(!pairs.is_empty(), "the tiles connect");
        east.conns.insert(w, pairs.clone());
        west.conns.insert(e, pairs.iter().map(|&(a, b)| (b, a)).collect());
        world.entity_mut(e).insert(east);
        world.entity_mut(w).insert(west);
        world.run_system_once(move |navs: Query<(Entity, &PGNavmesh)>| {
            let (_, east) = navs.get(e).unwrap();
            let start = Vec2::new(4401.8, 3875.0);
            let (poly, _) = east.has_point(&start).expect("on 11_9's water");
            // A few steps west (a boat moves ~0.3 a frame).
            let (mut nav, mut at, mut poly) = (e, start, poly.index);
            for _ in 0..12 {
                let (n, p, pid) = multi_nav_clamp_move(nav, poly, at - Vec2::new(0.3, 0.0), &navs);
                (nav, at, poly) = (n, p.xz(), pid);
            }
            assert_eq!(nav, w, "crossed into 10_9, at {at}");
            assert!(at.x < 4399.0, "and on west: {at}");
            // And back east.
            for _ in 0..12 {
                let (n, p, pid) = multi_nav_clamp_move(nav, poly, at + Vec2::new(0.3, 0.0), &navs);
                (nav, at, poly) = (n, p.xz(), pid);
            }
            assert_eq!(nav, e, "back into 11_9, at {at}");
        }).unwrap();
    }

    /// East of Arkona (north_europe_13_12 into 12_12 at x = 5200): a boat stepping across the
    /// seam lands where she steps, not off it (she ran "onto rocks" in open water there: the
    /// step was put on the nearest polygon paired at the seam, up to 0.7 off). Skipped without
    /// the game's maps.
    #[test]
    fn a_step_across_a_seam_lands_where_it_goes() {
        use bevy::ecs::system::RunSystemOnce;
        let load = |name: &str| -> Option<PGNavmesh> {
            let path = format!("../doomhalla/assets/game_map/{name}/navmesh/{name}_water.nav.json");
            serde_json::from_str(&std::fs::read_to_string(path).ok()?).ok()
        };
        let (Some(mut a), Some(mut b)) = (load("north_europe_12_12"), load("north_europe_13_12")) else { return };
        let mut world = World::new();
        let (ea, eb) = (world.spawn_empty().id(), world.spawn_empty().id());
        let pairs = polygon_pairs(&a, &b);
        a.conns.insert(eb, pairs.clone());
        b.conns.insert(ea, pairs.iter().map(|&(x, y)| (y, x)).collect());
        world.entity_mut(ea).insert(a);
        world.entity_mut(eb).insert(b);
        world.run_system_once(move |navs: Query<(Entity, &PGNavmesh)>| {
            let on = |p: Vec2| navs.iter().any(|(_, n)| n.has_point(&p).is_some());
            let mut off = Vec::new();
            for xi in 0..60 {
                for zi in 0..60 {
                    let start = Vec2::new(5140.0 + xi as f32 * 1.37, 5030.0 + zi as f32 * 1.53);
                    let Some((nav, poly)) = navs.iter().find_map(|(e, n)| n.has_point(&start).map(|(p, _)| (e, p.index))) else { continue };
                    for k in 0..8 {
                        let target = start + Vec2::from_angle(k as f32 * std::f32::consts::FRAC_PI_4) * 0.3;
                        if !on(target) {
                            continue;
                        }
                        let (_, p, _) = multi_nav_clamp_move(nav, poly, target, &navs);
                        if p.xz().distance(target) > 0.01 {
                            off.push((start, target, p.xz()));
                        }
                    }
                }
            }
            assert!(off.is_empty(), "{} steps landed off where they went, e.g. {:?}", off.len(), off.first());
        }).unwrap();
    }

    #[test]
    fn far_apart_navmeshes_have_no_pairs() {
        assert!(polygon_pairs(&grid_nav(0.0, 3), &grid_nav(10.0, 3)).is_empty());
    }
}





#[cfg(test)]
mod loader_prepare_tests {
    use super::*;

    /// What the loader prepares (triangles, pieces) is what on_spawn_nav worked out itself, also
    /// after the map's offset moved it (skipped without the game's maps).
    #[test]
    fn prepared_matches_made_at_spawn() {
        let path = "../doomhalla/assets/game_map/north_europe_11_9/navmesh/north_europe_11_9_water.nav.json";
        let Ok(text) = std::fs::read_to_string(path) else { return };
        let mut nav: PGNavmesh = serde_json::from_str(&text).unwrap();
        nav.prepare_for_spawn();
        nav.translate(Vec3::new(120.0, 0.0, -40.0));
        let prepared = nav.triangles.clone().unwrap();
        let made = NavTriangles::of(&nav);
        assert_eq!(prepared.lo, made.lo);
        assert_eq!(prepared.hi, made.hi);
        let mut a: Vec<_> = prepared.tris.iter().cloned().collect();
        let mut b: Vec<_> = made.tris.iter().cloned().collect();
        a.sort_by_key(|t| t.0);
        b.sort_by_key(|t| t.0);
        assert_eq!(a.len(), b.len());
        for (x, y) in a.iter().zip(&b) {
            assert_eq!(x.0, y.0);
            for (p, q) in x.1.iter().zip(&y.1) {
                assert!(p.distance(*q) < 1e-3, "{p} vs {q}");
            }
        }
        assert_eq!(nav.pieces, pieces_of(&neighbours_of(&nav)));
        assert!(!nav.pieces.is_empty());
    }
}
