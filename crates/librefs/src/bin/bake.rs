use anyhow::{bail, Result};
use librefs::msfs::{add_ground, load_msfs_gltf};
use std::path::PathBuf;

// bake <model.gltf> <output-dir> [name] [--ground] [--texture-dir <dir>]...
// Bakes an MSFS model into the kajiya cache format. The model and its
// textures stay where they are installed, nothing is copied into the
// repo; only the baked cache lands in the output dir.
fn main() -> Result<()> {
    env_logger::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut positional: Vec<String> = Vec::new();
    let mut texture_dirs: Vec<PathBuf> = Vec::new();
    let mut ground = false;
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--ground" => ground = true,
            "--texture-dir" => match iter.next() {
                Some(dir) => texture_dirs.push(PathBuf::from(dir)),
                None => bail!("--texture-dir needs a directory"),
            },
            _ => positional.push(arg.clone()),
        }
    }
    if positional.len() < 2 {
        bail!("usage: bake <model.gltf> <output-dir> [name] [--ground] [--texture-dir <dir>]");
    }
    let model = PathBuf::from(&positional[0]);
    let output_dir = PathBuf::from(&positional[1]);
    let name = positional.get(2).cloned().unwrap_or_else(|| {
        model
            .file_stem()
            .map(|stem| stem.to_string_lossy().to_lowercase())
            .unwrap_or_else(|| "model".to_owned())
    });

    // Texture paths are absolute install paths; kajiya's file loader
    // only accepts paths under a VFS mount point.
    kajiya::backend::file::set_vfs_mount_point("/", "/");
    let mut loaded = load_msfs_gltf(&model, &texture_dirs)?;
    let stats = &loaded.stats;
    println!(
        "loaded {} vertices, {} triangles, {} materials, {} maps",
        stats.vertices, stats.triangles, stats.materials, stats.maps
    );
    println!(
        "skipped {} primitives, {} missing textures",
        stats.skipped_primitives, stats.missing_textures
    );
    println!(
        "bounds min {:?} max {:?}",
        stats.bounds_min, stats.bounds_max
    );
    if ground {
        let half = (stats.bounds_max[0] - stats.bounds_min[0])
            .max(stats.bounds_max[2] - stats.bounds_min[2])
            * 1.6;
        add_ground(&mut loaded.mesh, stats.bounds_min[1] - 0.02, half);
        println!(
            "ground quad at y {:.2}, half extent {half:.1}",
            stats.bounds_min[1]
        );
    }
    kajiya_asset_pipe::process_triangle_mesh(&loaded.mesh, &output_dir, &name)?;
    println!("baked {name}.mesh into {output_dir:?}");
    Ok(())
}
