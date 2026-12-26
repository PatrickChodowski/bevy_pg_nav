mod pathfinding;
mod corridor;
mod pgnavmesh;
mod plugin;
mod recast_convert;
mod water;
mod terrain;
mod tools;
mod types;
mod bvh;
mod multi_nav;
mod mesh;
mod statics;
mod file;
mod ground;

pub mod prelude {
    pub use crate::pathfinding::{Path, PathFinder, SearchStep};
    pub use crate::plugin::{
        GenerateNavMesh, NavmeshGenerationFinished, PGNavPlugin, NavmeshTerrain, NavmeshWater, NavStatic, NavResources
    };
    pub use crate::statics::{NavOverrides, NavOverrideRule, NavShape};
    pub use crate::mesh::{PGNavmeshMesh, spawn_navmesh_mesh};
    pub use crate::terrain::TerrainRayMeshData;
    pub use crate::types::{PGPolygon, PGVertex};
    pub use crate::pgnavmesh::{PGNavmesh, PGNavmeshType, find_point};
    pub use crate::ground::{Ground, TerrainHeights, CORNER_ON_GROUND};
    pub use crate::file::{NAV_EXT, NAV_JSON_EXT, kind_name, nav_path, nav_json_path, nav_exists};
    pub use crate::multi_nav::{multi_nav_path_points, multi_nav_clamp_move, polygon_pairs, pieces_of, neighbours_of, NavTriangles, SEAM_GAP};
}