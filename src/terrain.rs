
use bevy::prelude::*;
use bevy::mesh::{Indices, Mesh, VertexAttributeValues};
use bevy::render::render_resource::PrimitiveTopology;
use bevy::platform::collections::HashSet;
use avian3d::prelude::{Collider, RigidBody};
// use bevy_rerecast::debug::DetailNavmeshGizmo;
use bevy_rerecast::generator::NavmeshGenerator;
use bevy_rerecast::NavmeshSettings;

use bevy_pg_core::prelude::TerrainChunk;
use crate::pgnavmesh::PGNavmeshType;
use crate::plugin::{NavResources, NavStatic, NavmeshGenerationData};
use crate::water::{NavSourcesReady, UnderwaterCeiling};
use crate::statics::{collider_for, deck_only, stem_only, trunk_only, plan_object, world_footprint, world_height, NavOverrides, NavShape, SMALL_FOOTPRINT};
use bevy_pg_core::prelude::EditorAsset;
use crate::tools::{NavRay, IntersectionData, ray_triangle_intersection};


pub struct PGTerrainNavPlugin;

impl Plugin for PGTerrainNavPlugin {
    fn build(&self, app: &mut App) {
        app
        .add_observer(prepare_terrain_colliders)
        .add_observer(generate_terrain_navmesh_on_colliders_ready)
        .add_systems(Update, wait_for_colliders.run_if(resource_exists::<WaitColliders>))
        ;
    }
}


#[derive(Event)]
pub(crate) struct GenerateTerrainNavmesh;

fn prepare_terrain_colliders(
    _trigger:       On<GenerateTerrainNavmesh>,
    terrains:       Query<(&Transform, &TerrainChunk, &Mesh3d)>,
    all_terrains:   Query<(Entity, &Transform, &TerrainChunk, &Mesh3d)>,
    objects:        Query<(Entity, &Name, &EditorAsset, &Mesh3d, &GlobalTransform)>,
    meshes:         Res<Assets<Mesh>>,
    mut commands:   Commands,
    mut navgendata: ResMut<NavmeshGenerationData>,
    navres:         Res<NavResources>,
    overrides:      Res<Assets<NavOverrides>>,
){
    let Ok((terrain_transform, terrain, terrain_mesh)) = terrains.get(navgendata.plane_entity) else {return};
    let Some(mesh) = meshes.get(&terrain_mesh.0) else {return};
    info!("[NAV] [prepare_terrain_colliders] Generate terrain navmesh for entity: {}", navgendata.plane_entity);
    let heightfield_collider = terrain_collider(mesh, terrain);

    // The plane's tile, and the neighbouring planes within the border Recast leaves out: their
    // terrain lets the navmesh reach the tile's edges (plugin::build_box).
    let Some((tile_min, tile_max, mut low, mut high)) = plane_bounds(mesh, terrain_transform) else { return };
    let border = [&navgendata.terrain_settings, &navgendata.water_settings]
        .into_iter()
        .map(|s| crate::plugin::border_width(&s.clone().unwrap_or_default()))
        .fold(0.0, f32::max)
        + 0.5;
    let mut neighbours = Vec::new();
    for (entity, transform, other, other_mesh) in &all_terrains {
        if entity == navgendata.plane_entity {
            continue;
        }
        let Some(other_mesh) = meshes.get(&other_mesh.0) else { continue };
        let Some((lo, hi, l, h)) = plane_bounds(other_mesh, transform) else { continue };
        let touches = lo.x < tile_max.x + border && hi.x > tile_min.x - border && lo.y < tile_max.y + border && hi.y > tile_min.y - border;
        if touches {
            commands.entity(entity).insert((terrain_collider(other_mesh, other), RigidBody::Static));
            neighbours.push(entity);
            (low, high) = (low.min(l), high.max(h));
        }
    }
    if !neighbours.is_empty() {
        info!("[NAV] {} neighbouring plane(s) join this navmesh at the edges", neighbours.len());
    }
    navgendata.tile = Some((tile_min, tile_max));
    navgendata.height_range = (low, high);
    navgendata.neighbours = neighbours;
    navgendata.ground = crate::ground::Ground::of_plane(mesh, terrain_transform.translation);

    // let trimesh = heightfield_collider
    //     .trimesh_builder()
    //     .build()
    //     .unwrap();

    // let collider_trimesh = Collider::trimesh(trimesh.vertices, trimesh.indices);

    // Every scene object becomes an obstacle from its own mesh (statics.rs), except ones lower
    // than the step height and whatever the overrides file says.
    let overrides = navres.overrides.as_ref().and_then(|h| overrides.get(h)).cloned().unwrap_or_default();
    let min_height = navgendata.terrain_settings.as_ref().map(|s| s.walkable_climb).unwrap_or_else(|| NavmeshSettings::default().walkable_climb);
    let (mut used, mut skipped, mut away) = (0, 0, 0);
    // (Recast builds in the tile and its border only: plugin::build_box. The neighbours' objects
    // beyond it made colliders all the same, 70,000 of them with 8 neighbours loaded, GBs: 8
    // tiles baked at once ran out of memory, 2026-12-26.)
    let (box_lo, box_hi) = (tile_min - Vec2::splat(border + 1.0), tile_max + Vec2::splat(border + 1.0));
    for (entity, name, asset, mesh3d, transform) in &objects {
        if !matches!(asset, EditorAsset::Scene(_)) {
            continue; // markers, spawners and water aren't physical obstacles
        }
        let Some(object_mesh) = meshes.get(&mesh3d.0) else { continue };
        if !world_box_meets(object_mesh, transform, box_lo, box_hi) {
            away += 1;
            continue;
        }
        // (A small thing, a torch post: no obstacle, unless a rule says so.)
        if overrides.rule_for(name).is_none() && world_footprint(object_mesh, transform).max_element() < SMALL_FOOTPRINT {
            skipped += 1;
            continue;
        }
        let Some(plan) = plan_object(name, world_height(object_mesh, transform), min_height, &overrides) else {
            skipped += 1;
            continue;
        };
        // (A deck: cut first, with the world's up in the mesh's own space.)
        // (A trunk the same way: the up's length the inverse of its scale.)
        let up = transform.affine().inverse().transform_vector3(Vec3::Y);
        let decked = match plan.shape {
            NavShape::Deck => deck_only(object_mesh, up),
            NavShape::Trunk => trunk_only(object_mesh, up),
            NavShape::Stem => stem_only(object_mesh, up),
            _ => None,
        };
        // (A bush.)
        if plan.shape == NavShape::Stem && decked.is_none() {
            skipped += 1;
            continue;
        }
        let Some(collider) = collider_for(decked.as_ref().unwrap_or(object_mesh), plan.shape) else {
            warn!("[NAV] Could not build a {:?} collider for {name}; it won't be an obstacle", plan.shape);
            continue;
        };
        if plan.shape == NavShape::Solid && plan.terrain {
            if let Some(volume) = crate::statics::solid_volume(object_mesh, transform) {
                navgendata.terrain_settings.get_or_insert_with(Default::default).area_volumes.push(volume);
            }
        }
        commands.entity(entity).insert((
            collider,
            RigidBody::Static,
            NavStatic { shape: plan.shape, terrain: plan.terrain, water: plan.water },
        ));
        used += 1;
    }
    info!("[NAV] {used} scene object(s) used as navmesh geometry, {skipped} skipped (lower than step height), {away} beyond the build box");

    // info!("Inserting collider for terrain: {:?}", collider_trimesh);
    commands.entity(navgendata.plane_entity).insert((heightfield_collider, RigidBody::Static));
    commands.insert_resource(WaitColliders::new());
}

/// A plane's heightfield collider (centred on the plane, like its mesh).
/// Whether a mesh's box, placed by `transform`, meets the XZ box `lo`..`hi` (no positions: true).
fn world_box_meets(mesh: &Mesh, transform: &GlobalTransform, lo: Vec2, hi: Vec2) -> bool {
    let Some(VertexAttributeValues::Float32x3(positions)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION) else { return true };
    let (mut a, mut b) = (Vec3::MAX, Vec3::MIN);
    for p in positions {
        (a, b) = (a.min(Vec3::from(*p)), b.max(Vec3::from(*p)));
    }
    if positions.is_empty() {
        return true;
    }
    let corners = (0..8).map(|i| transform.transform_point(Vec3::new([a.x, b.x][i & 1], [a.y, b.y][i >> 1 & 1], [a.z, b.z][i >> 2 & 1])));
    let (a, b) = corners.fold((Vec2::MAX, Vec2::MIN), |(a, b), p| (a.min(p.xz()), b.max(p.xz())));
    !(b.x < lo.x || b.y < lo.y || a.x > hi.x || a.y > hi.y)
}

fn terrain_collider(mesh: &Mesh, terrain: &TerrainChunk) -> Collider {
    Collider::heightfield(extract_heightfield(mesh), Vec3::new(terrain.dims.x, 1.0, terrain.dims.y))
}

/// World XZ bounds (min, max) and height range of a plane mesh (planes are unrotated roots).
fn plane_bounds(mesh: &Mesh, transform: &Transform) -> Option<(Vec2, Vec2, f32, f32)> {
    let Some(VertexAttributeValues::Float32x3(positions)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION) else { return None };
    let first = transform.translation + Vec3::from(*positions.first()?);
    let (lo, hi) = positions.iter().fold((first, first), |(lo, hi), p| {
        let w = transform.translation + Vec3::from(*p);
        (lo.min(w), hi.max(w))
    });
    Some((lo.xz(), hi.xz(), lo.y, hi.y))
}

#[derive(Resource)]
struct WaitColliders {
    timer: Timer
}
impl WaitColliders {
    fn new() -> Self {
        return WaitColliders{timer: Timer::from_seconds(1.0, TimerMode::Once)};
    }
}

/// The terrain and nav-static colliders are registered: navmesh generation can start.
#[derive(Event)]
pub(crate) struct CollidersReady;

fn wait_for_colliders(
    time: Res<Time>,
    mut commands: Commands,
    mut wait: ResMut<WaitColliders>
){
    wait.timer.tick(time.delta());

    if wait.timer.is_finished(){
        commands.trigger(CollidersReady);
        commands.remove_resource::<WaitColliders>();
    }
}



/// Runs once every navmesh source is registered, including the underwater ceilings that cut
/// deep-water ground out of the terrain navmesh (water::spawn_water_sources).
fn generate_terrain_navmesh_on_colliders_ready(
    _trigger:       On<NavSourcesReady>,
    mut generator:  NavmeshGenerator,
    mut navgendata: ResMut<NavmeshGenerationData>,
    navstatics:     Query<(Entity, &NavStatic), With<Collider>>,
    ceilings:       Query<Entity, With<UnderwaterCeiling>>,
){

    info!("[NAV] [on_colliders_ready] Generate terrain navmesh for entity: {}", navgendata.plane_entity);
    // let mut hs: HashSet<Entity> = HashSet::new();
    // hs.insert(navgendata.plane_entity);
    // for entity in navstatics.iter(){
    //     hs.insert(entity);
    // }
    // settings.filter = Some(hs);

    let mut settings = NavmeshSettings::default();
    if let Some(ref terrain_settings) = navgendata.terrain_settings {
        settings = terrain_settings.clone();
    }
    // Only the terrain and the nav statics. Without a filter Recast would take every collider,
    // including the water surfaces built for the boat navmesh (people would walk on water).
    let mut sources: HashSet<Entity> = navstatics
        .iter()
        .filter(|(_, s)| s.terrain)
        .map(|(e, _)| e)
        .chain(ceilings.iter())
        .chain(navgendata.neighbours.iter().copied())
        .collect();
    sources.insert(navgendata.plane_entity);
    settings.filter = Some(sources);
    if let Some(tile) = navgendata.tile {
        settings.aabb = Some(crate::plugin::build_box(tile, navgendata.height_range, &settings));
    }

    let navmesh = generator.generate(settings);
    navgendata.add_handle(PGNavmeshType::Terrain, navmesh);
}







// Generate Optimized data structure for raycast testing
#[derive(Debug, Clone, Component)]
pub struct TerrainRayMeshData {
    pub mesh_transform:            Mat4,
    triangle_vertex_positions: Vec<[Vec3A; 3]>,
    triangle_normals:          Vec<Vec3A>,
    triangle_count:            usize,
    pub vertices:              Vec<Vec3A>,
    pub edges:                 HashSet<(usize, usize)>,
}
impl TerrainRayMeshData {
    pub fn triangle(&self, triangle_id: usize) -> Option<[Vec3A; 3]> {
        if let Some(vpos) = self.triangle_vertex_positions.get(triangle_id){
            let mt = self.mesh_transform.inverse();
            return Some([
                mt.transform_point3a(vpos[0]),
                mt.transform_point3a(vpos[1]),
                mt.transform_point3a(vpos[2]),
            ]);
        }
        return None;
    }

    pub fn test(&self, ray: &NavRay) -> Option<(f32, usize, Vec3)>{      
        if let Some(intersection_data) = self.ray_intersection(&ray.origin(), &ray.direction()){
            let dist = intersection_data.distance.round() as i32;
            let height: f32 = (ray.origin.y as i32 - dist) as f32;
            return Some((height, intersection_data.triangle_index, intersection_data.normal));
        } else {
            return None;
        }
    }

    pub fn from_mesh(mesh: &Mesh, mesh_transform: &Mat4) -> Self {
        if mesh.primitive_topology() != PrimitiveTopology::TriangleList {
            panic!("Wrong Topology for Terrain {:?}", mesh.primitive_topology());
        };
        let vertex_positions: &Vec<[f32; 3]> = match mesh.attribute(Mesh::ATTRIBUTE_POSITION) {
            None => panic!("Mesh does not contain vertex positions"),
            Some(vertex_values) => match &vertex_values {
                VertexAttributeValues::Float32x3(positions) => positions,
                _ => panic!("Unexpected types in {:?}", Mesh::ATTRIBUTE_POSITION),
            },
        };
        let vertex_normals: Vec<[f32; 3]> = 
            if let Some(normal_values) = mesh.attribute(Mesh::ATTRIBUTE_NORMAL) {
                match &normal_values {
                    VertexAttributeValues::Float32x3(normals) => normals.to_vec(),
                    _ => panic!("wrong normals"),
                }
            } else {
                panic!("No normals");
            };

        let mut tri_pos: Vec<[Vec3A; 3]> = Vec::new();
        let mut tri_norm: Vec<Vec3A> = Vec::new();


        let mut edges: HashSet<(usize, usize)> = HashSet::new();

        if let Some(indices) = &mesh.indices() {
            match indices {
                Indices::U16(vertex_indices) => {
                    for index in vertex_indices.chunks(3) {

                        edges.insert((index[0].into(), index[1].into()));
                        edges.insert((index[1].into(), index[2].into()));
                        edges.insert((index[2].into(), index[0].into()));

                        let tri_vertex_positions = [
                            Vec3A::from(vertex_positions[index[0] as usize]),
                            Vec3A::from(vertex_positions[index[1] as usize]),
                            Vec3A::from(vertex_positions[index[2] as usize]),
                        ];
                        let tvn = [
                            Vec3A::from(vertex_normals[index[0] as usize]),
                            Vec3A::from(vertex_normals[index[1] as usize]),
                            Vec3A::from(vertex_normals[index[2] as usize]),
                        ];
                        tri_pos.push(tri_vertex_positions);
                        tri_norm.push(triangle_normal(&tvn[0], &tvn[1], &tvn[2]));
                    }
                }
                Indices::U32(vertex_indices) => {

                    for index in vertex_indices.chunks(3) {
                        edges.insert((index[0] as usize, index[1] as usize));
                        edges.insert((index[1] as usize, index[2] as usize));
                        edges.insert((index[2] as usize, index[0] as usize));

                        let tri_vertex_positions = [
                            Vec3A::from(vertex_positions[index[0] as usize]),
                            Vec3A::from(vertex_positions[index[1] as usize]),
                            Vec3A::from(vertex_positions[index[2] as usize]),
                        ];
                        let tvn = [
                            Vec3A::from(vertex_normals[index[0] as usize]),
                            Vec3A::from(vertex_normals[index[1] as usize]),
                            Vec3A::from(vertex_normals[index[2] as usize]),
                        ];
                        tri_pos.push(tri_vertex_positions);
                        tri_norm.push(triangle_normal(&tvn[0], &tvn[1], &tvn[2]));
                    }
                }
            }
        } else {
            panic!("No indices in terrain");
        }

        let vertices: Vec<Vec3A> = vertex_positions.iter().map(|v| Vec3A::new(v[0], v[1], v[2])).collect::<Vec<Vec3A>>();

        let triangle_count = tri_pos.len();
        let trmd =  TerrainRayMeshData{
            mesh_transform: mesh_transform.inverse(),
            triangle_vertex_positions: tri_pos,
            triangle_normals: tri_norm,
            triangle_count,
            vertices,
            edges,
        };

        return trmd;

    }

    // pub fn vertices_to_navpolygons(&self, start_index: usize) -> Vec<NavPolygon> {
    //     let mut polys: Vec<NavPolygon> = Vec::with_capacity(self.vertices.len());
    //     let mut index = start_index;
    //     let invert = Vec3A::new(-1.0, 1.0, -1.0);
    //     for t in 0..self.triangle_count{
    //         index += 1;
    //         let tri_vertices = self.triangle_positions(t);
    //         let tri_normal = self.triangle_normal(t);

    //         for vertex in tri_vertices.iter(){
    //             let t_vertex = vec![self.mesh_transform.transform_point3a(*vertex)*invert];
    //             // info!("{:?}", t_vertex);

    //             let np = NavPolygon{
    //                 group_id: t,
    //                 loc: *vertex,
    //                 index,
    //                 vertices: t_vertex,
    //                 normal: tri_normal,
    //                 typ: NavType::Terrain,
    //                 neighbours: Neighbours::default()
    //             };
    //             polys.push(np);
    //         }
    //     }
    //     return polys;
    // }

    fn triangle_normal(&self, triangle_id: usize) -> Vec3A {
        return self.triangle_normals[triangle_id]
    }


    fn triangle_positions(&self, triangle_id: usize) -> [Vec3A;3] {
        return self.triangle_vertex_positions[triangle_id]
    }

    // fn get_longest_side_points(&self, triangle_id: usize) -> [Vec3A; 2] {

    //     let tri_pos = self.triangle(triangle_id).unwrap();
        
    //     let v0 = tri_pos[0];
    //     let v1 = tri_pos[1];
    //     let v2 = tri_pos[2];

    //     let edges: [(Vec3A, Vec3A, f32); 3] = [
    //         (v0, v1, (v1[0] - v0[0]).powi(2) + (v1[2] - v0[2]).powi(2)),
    //         (v1, v2, (v2[0] - v1[0]).powi(2) + (v2[2] - v1[2]).powi(2)),
    //         (v2, v0, (v0[0] - v2[0]).powi(2) + (v0[2] - v2[2]).powi(2)),
    //     ];

    //     let longest_edge: [Vec3A; 2] = edges.into_iter()
    //         .max_by(|a, b| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal))
    //         .map(|(v1, v2, _)| [v1, v2])
    //         .unwrap();

    //     return longest_edge;
    // }

    // fn is_right(&self, triangle_id: usize) -> bool{

    //     let tri_pos = self.triangle(triangle_id).unwrap();
    //     let v0 = tri_pos[0];
    //     let v1 = tri_pos[1];
    //     let v2 = tri_pos[2];

    //     let mut sides: [f32; 3] = [
    //         (v1[0] - v0[0]).powi(2) + (v1[2] - v0[2]).powi(2),
    //         (v2[0] - v1[0]).powi(2) + (v2[2] - v1[2]).powi(2),
    //         (v0[0] - v2[0]).powi(2) + (v0[2] - v2[2]).powi(2),
    //     ];

    //     sides.sort_by(|a, b| a.partial_cmp(b).unwrap());

    //     let s0 = sides[0];
    //     let s1 = sides[1];
    //     let s2 = sides[2];

    //     return (s0 + s1) - s2 <= EPSILON;
    // }

    // Tests against all triangles of the mesh
    pub fn ray_intersection(
        &self, 
        ray_origin: &Vec3,
        ray_direction: &Vec3
    ) -> Option<IntersectionData> {

        let mesh_space_ray = NavRay::new(
            self.mesh_transform.transform_point3(*ray_origin),
            self.mesh_transform.transform_vector3(*ray_direction),
        );

        for triangle_index in 0..self.triangle_count{

            let tri_vertices = self.triangle_positions(triangle_index);
            let tri_normal = self.triangle_normal(triangle_index);

            if let Some(ray_hit) = ray_triangle_intersection(&mesh_space_ray, &tri_vertices) {

                if ray_hit.distance > 0.0 {
                    let intersection = IntersectionData::new(
                        self.mesh_transform.transform_point3(ray_hit.position),
                        self.mesh_transform.transform_vector3(tri_normal.into()),
                        self.mesh_transform
                            .transform_vector3(mesh_space_ray.direction() * ray_hit.distance)
                            .length(),
                        triangle_index
                    );
                    return Some(intersection);
                }
            }
        }

        return None;
    }
}


fn triangle_normal(
    n_a: &Vec3A, n_b: &Vec3A, n_c: &Vec3A
) -> Vec3A {
    (n_a + n_b + n_c).normalize()
}


#[allow(dead_code)]
fn extract_heightfield(mesh: &Mesh) -> Vec<Vec<f32>> {
    // Get vertex positions from the mesh
    let Some(VertexAttributeValues::Float32x3(positions)) = 
        mesh.attribute(Mesh::ATTRIBUTE_POSITION) 
    else {
        return vec![];
    };

    // Collect unique X and Z values to determine grid dimensions
    let mut x_coords: Vec<f32> = positions.iter().map(|p| p[0]).collect();
    let mut z_coords: Vec<f32> = positions.iter().map(|p| p[2]).collect();

    x_coords.sort_by(|a, b| a.partial_cmp(b).unwrap());
    x_coords.dedup_by(|a, b| (*a - *b).abs() < 1e-4);

    z_coords.sort_by(|a, b| a.partial_cmp(b).unwrap());
    z_coords.dedup_by(|a, b| (*a - *b).abs() < 1e-4);

    let rows = x_coords.len();
    let cols = z_coords.len();

    // Build a lookup: (x_index, z_index) -> y
    let mut heights = vec![vec![0.0f32; cols]; rows];

    for pos in positions.iter() {
        let x = pos[0];
        let y = pos[1];
        let z = pos[2];

        let xi = x_coords.partition_point(|&v| v < x - 1e-4);
        let zi = z_coords.partition_point(|&v| v < z - 1e-4);

        if xi < rows && zi < cols {
            heights[xi][zi] = y;
        }
    }

    heights
}
