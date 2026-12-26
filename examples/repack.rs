//! Packs baked navmesh files again, as the bake writes them now (`zstd-best`: zstd level 19),
//! without baking them again: every `{root}/*/navmesh/*.nav.bin`, read and written back if
//! smaller. The navmeshes are the same; only the packing changes.
//!
//!   cargo run --release --features zstd-best --example repack -- ../doomhalla/assets/game_map
//!
//! Prints how much smaller, and how long reading them takes before and after.

use std::path::PathBuf;
use std::time::Instant;

use bevy_pg_nav::prelude::PGNavmesh;
use rayon::prelude::*;

fn main() {
    let root = std::env::args().nth(1).expect("the map folder (game_map)");
    let mut files: Vec<PathBuf> = std::fs::read_dir(&root)
        .expect("a map folder")
        .flatten()
        .flat_map(|map| std::fs::read_dir(map.path().join("navmesh")).into_iter().flatten().flatten())
        .map(|f| f.path())
        .filter(|p| p.to_string_lossy().ends_with(".nav.bin"))
        .collect();
    files.sort();
    println!("{} navmesh files", files.len());
    let results: Vec<(u64, u64, f64, f64)> = files
        .par_iter()
        .filter_map(|path| {
            let before = std::fs::read(path).ok()?;
            let t = Instant::now();
            let nav = PGNavmesh::from_bytes(&before).map_err(|e| eprintln!("{}: {e}", path.display())).ok()?;
            let read_before = t.elapsed().as_secs_f64();
            let after = nav.to_bytes().ok()?;
            let t = Instant::now();
            let back = PGNavmesh::from_bytes(&after).map_err(|e| eprintln!("{}: read back: {e}", path.display())).ok()?;
            let read_after = t.elapsed().as_secs_f64();
            if back.polygons.len() != nav.polygons.len() || back.vertices.len() != nav.vertices.len() {
                eprintln!("{}: read back differs, left as it was", path.display());
                return None;
            }
            if after.len() < before.len() {
                nav.write_file(path).map_err(|e| eprintln!("{}: {e}", path.display())).ok()?;
                Some((before.len() as u64, after.len() as u64, read_before, read_after))
            } else {
                Some((before.len() as u64, before.len() as u64, read_before, read_before))
            }
        })
        .collect();
    let (b, a): (u64, u64) = results.iter().fold((0, 0), |(b, a), r| (b + r.0, a + r.1));
    let (rb, ra): (f64, f64) = results.iter().fold((0.0, 0.0), |(b, a), r| (b + r.2, a + r.3));
    println!("{} files: {:.0} MB -> {:.0} MB ({:.2}x smaller)", results.len(), b as f64 / 1e6, a as f64 / 1e6, b as f64 / a.max(1) as f64);
    println!("reading them all: {rb:.1} s before, {ra:.1} s after (summed over threads)");
    if let Some(r) = results.iter().max_by_key(|r| r.0) {
        println!("the biggest: {:.1} MB -> {:.1} MB, read {:.0} ms -> {:.0} ms", r.0 as f64 / 1e6, r.1 as f64 / 1e6, r.2 * 1e3, r.3 * 1e3);
    }
}
