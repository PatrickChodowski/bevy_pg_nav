//! Navmesh files: `{name}_{terrain|water}.nav.bin`, the navmesh in bincode (serde, standard
//! config) packed with zstd (pure Rust: ruzstd), after a short header ([`MAGIC`]). A map tile's
//! navmesh: ~2.9 MB and ~16 ms to read, where its `.nav.json` was ~10 MB and ~31 ms.
//!
//! The old `.nav.json` files still read ([`PGNavmesh::from_bytes`] tells them apart by the
//! header; [`PGNavmesh::read_file`] falls back to one where no `.nav.bin` is).

use std::io;
use std::path::{Path, PathBuf};

use crate::pgnavmesh::{PGNavmesh, PGNavmeshType};

/// A navmesh file's extension (without the dot).
pub const NAV_EXT: &str = "nav.bin";
/// The old one: JSON, still read.
pub const NAV_JSON_EXT: &str = "nav.json";
/// The first bytes of a `.nav.bin`, then the format's version.
pub const MAGIC: &[u8; 5] = b"PGNAV";
const VERSION: u8 = 1;

fn invalid(e: impl std::fmt::Display) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, e.to_string())
}

/// The file name kind of a navmesh type: "terrain", "water".
pub fn kind_name(typ: PGNavmeshType) -> &'static str {
    match typ {
        PGNavmeshType::Terrain => "terrain",
        PGNavmeshType::Water => "water",
    }
}

/// `{root}/{name}/navmesh/{name}_{kind}.nav.bin`: where map `name`'s navmesh of kind `kind`
/// ("terrain", "water") is saved under the map folder `root`.
pub fn nav_path(root: &str, name: &str, kind: &str) -> String {
    format!("{0}/{1}/navmesh/{1}_{kind}.{NAV_EXT}", root.trim_end_matches('/'), name)
}

/// The same with the old JSON extension.
pub fn nav_json_path(root: &str, name: &str, kind: &str) -> String {
    format!("{0}/{1}/navmesh/{1}_{kind}.{NAV_JSON_EXT}", root.trim_end_matches('/'), name)
}

/// zstd level of the `zstd-best` feature: Lindisfarne's land (2026-12-26), 40.5 MB raw: ruzstd
/// fastest 34.6 MB, level 3 23.4, 9 20.6, 19 17.1. ruzstd reads them all.
#[cfg(feature = "zstd-best")]
const PACK_LEVEL: i32 = 19;

#[cfg(feature = "zstd-best")]
fn pack(raw: &[u8]) -> io::Result<Vec<u8>> {
    zstd::bulk::compress(raw, PACK_LEVEL)
}

#[cfg(not(feature = "zstd-best"))]
fn pack(raw: &[u8]) -> io::Result<Vec<u8>> {
    Ok(ruzstd::encoding::compress_to_vec(raw, ruzstd::encoding::CompressionLevel::Fastest))
}

impl PGNavmesh {
    /// The navmesh as a `.nav.bin` file's bytes.
    pub fn to_bytes(&self) -> io::Result<Vec<u8>> {
        let raw = bincode::serde::encode_to_vec(self, bincode::config::standard()).map_err(invalid)?;
        let mut out = Vec::with_capacity(raw.len() / 3 + 8);
        out.extend_from_slice(MAGIC);
        out.push(VERSION);
        out.extend_from_slice(&pack(&raw)?);
        Ok(out)
    }

    /// A navmesh from a `.nav.bin` file's bytes, or an old `.nav.json`'s.
    pub fn from_bytes(bytes: &[u8]) -> io::Result<PGNavmesh> {
        let Some(rest) = bytes.strip_prefix(MAGIC.as_slice()) else {
            return serde_json::from_slice(bytes).map_err(invalid);
        };
        let Some((&version, packed)) = rest.split_first() else { return Err(invalid("navmesh file cut short")) };
        if version != VERSION {
            return Err(invalid(format!("navmesh file version {version}, this reads {VERSION}")));
        }
        let mut raw = Vec::with_capacity(packed.len() * 4);
        let mut decoder = ruzstd::decoding::StreamingDecoder::new(packed).map_err(invalid)?;
        io::Read::read_to_end(&mut decoder, &mut raw)?;
        let (navmesh, _) = bincode::serde::decode_from_slice(&raw, bincode::config::standard()).map_err(invalid)?;
        Ok(navmesh)
    }

    /// Writes the navmesh to `path` (a `.nav.bin`): to a `.tmp` beside it first, then renamed
    /// over it, so a reader never finds half a file.
    pub fn write_file(&self, path: impl AsRef<Path>) -> io::Result<()> {
        let path = path.as_ref();
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        let mut temp = path.as_os_str().to_owned();
        temp.push(".tmp");
        let temp = PathBuf::from(temp);
        std::fs::write(&temp, self.to_bytes()?)?;
        std::fs::rename(&temp, path).inspect_err(|_| {
            let _ = std::fs::remove_file(&temp);
        })
    }

    /// Reads the navmesh file at `path`. Given a `.nav.bin` that isn't there, the old
    /// `.nav.json` beside it (and the other way round).
    pub fn read_file(path: impl AsRef<Path>) -> io::Result<PGNavmesh> {
        let path = path.as_ref();
        match std::fs::read(path) {
            Ok(bytes) => Self::from_bytes(&bytes),
            Err(e) if e.kind() == io::ErrorKind::NotFound => {
                let s = path.to_string_lossy();
                let other = if let Some(stem) = s.strip_suffix(NAV_EXT) {
                    format!("{stem}{NAV_JSON_EXT}")
                } else if let Some(stem) = s.strip_suffix(NAV_JSON_EXT) {
                    format!("{stem}{NAV_EXT}")
                } else {
                    return Err(e);
                };
                Self::from_bytes(&std::fs::read(other).map_err(|_| e)?)
            }
            Err(e) => Err(e),
        }
    }

    /// Map `name`'s navmesh of kind `kind` ("terrain", "water") under the map folder `root`:
    /// the `.nav.bin`, else the old `.nav.json`.
    pub fn read_map(root: &str, name: &str, kind: &str) -> io::Result<PGNavmesh> {
        Self::read_file(nav_path(root, name, kind))
    }
}

/// Whether map `name` has a navmesh of kind `kind` under `root` (either format).
pub fn nav_exists(root: &str, name: &str, kind: &str) -> bool {
    Path::new(&nav_path(root, name, kind)).exists() || Path::new(&nav_json_path(root, name, kind)).exists()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A saved map tile's navmesh, both ways: JSON, then bincode+zstd and back, the same.
    #[test]
    #[ignore = "reads ../doomhalla's map files"]
    fn binary_round_trip_of_a_map_tile() {
        let root = "../doomhalla/assets/game_map";
        let name = "north_europe_14_9";
        let t = std::time::Instant::now();
        let nav = PGNavmesh::read_map(root, name, "terrain").unwrap();
        let read = t.elapsed();
        let bytes = nav.to_bytes().unwrap();
        let t = std::time::Instant::now();
        let back = PGNavmesh::from_bytes(&bytes).unwrap();
        println!("{name}: read {read:?}, binary {} KB, read back {:?}", bytes.len() / 1024, t.elapsed());
        assert_eq!(back.polygons.len(), nav.polygons.len());
        assert_eq!(back.vertices.len(), nav.vertices.len());
        // (As values: the maps compare whatever their order.)
        // (Field by field: the maps' and the neighbour sets' order is free.)
        for (id, p) in &nav.polygons {
            let q = &back.polygons[id];
            assert_eq!(p.vertices, q.vertices);
            assert_eq!(p.neighbours, q.neighbours);
        }
        for (id, v) in &nav.vertices {
            let w = &back.vertices[id];
            assert_eq!((v.loc, &v.polygons), (w.loc, &w.polygons));
        }
        assert_eq!(serde_json::to_value(&back.bvh).unwrap(), serde_json::to_value(&nav.bvh).unwrap());
        assert_eq!((back.typ, back.search_limit, &back.name), (nav.typ, nav.search_limit, &nav.name));
    }

    /// Every `.nav.json` under `NAV_CONVERT_DIR` (a map folder) written as a `.nav.bin` beside
    /// it, read back and checked, then the JSON deleted. (Once, when the format changed.)
    /// `NAV_CONVERT_DIR=../doomhalla/assets/game_map cargo test --release --lib convert -- --ignored`
    #[test]
    #[ignore = "rewrites a map folder's navmeshes"]
    fn convert_map_folder() {
        use rayon::prelude::*;
        let Ok(root) = std::env::var("NAV_CONVERT_DIR") else { return };
        let mut files = Vec::new();
        for tile in std::fs::read_dir(&root).unwrap().flatten() {
            let Ok(navs) = std::fs::read_dir(tile.path().join("navmesh")) else { continue };
            files.extend(navs.flatten().map(|f| f.path()).filter(|p| p.to_string_lossy().ends_with(NAV_JSON_EXT)));
        }
        let sizes: Vec<(u64, u64)> = files
            .par_iter()
            .map(|json| {
                let s = json.to_string_lossy();
                let bin = PathBuf::from(format!("{}{NAV_EXT}", s.strip_suffix(NAV_JSON_EXT).unwrap()));
                let bytes = std::fs::read(json).unwrap();
                let nav = PGNavmesh::from_bytes(&bytes).unwrap_or_else(|e| panic!("{s}: {e}"));
                nav.write_file(&bin).unwrap();
                let back = PGNavmesh::read_file(&bin).unwrap();
                assert_eq!((back.polygons.len(), back.vertices.len(), back.bvh.data.len(), back.typ, &back.name), (nav.polygons.len(), nav.vertices.len(), nav.bvh.data.len(), nav.typ, &nav.name), "{s}");
                for (id, p) in &nav.polygons {
                    assert!(back.polygons[id].vertices == p.vertices && back.polygons[id].neighbours == p.neighbours, "{s}: polygon {id}");
                }
                for (id, v) in &nav.vertices {
                    assert!(back.vertices[id].loc == v.loc && back.vertices[id].polygons == v.polygons, "{s}: vertex {id}");
                }
                std::fs::remove_file(json).unwrap();
                (bytes.len() as u64, std::fs::metadata(&bin).unwrap().len())
            })
            .collect();
        let (from, to) = sizes.iter().fold((0, 0), |(a, b), (x, y)| (a + x, b + y));
        println!("{} navmeshes converted: {} MB of JSON to {} MB", sizes.len(), from / 1_000_000, to / 1_000_000);
    }

    #[test]
    fn small_navmesh_round_trip() {
        let nav = PGNavmesh::default();
        let back = PGNavmesh::from_bytes(&nav.to_bytes().unwrap()).unwrap();
        assert_eq!(back.name, nav.name);
        let json = serde_json::to_vec(&nav).unwrap();
        assert_eq!(PGNavmesh::from_bytes(&json).unwrap().name, nav.name);
    }
}
