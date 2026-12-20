use anyhow::{bail, Context, Result};
use librefs::msfs::{add_ground, load_msfs_gltf, LoadOptions};
use std::path::PathBuf;

// bake <model.gltf> <output-dir> [name] [--ground]
//      [--texture-dir <dir>]... [--pose name=0.8,...] [--gear-down]
//      [--no-comp] [--white] [--no-normal] [--display NAME=path]...
// Bakes an MSFS model into the kajiya cache format. The model and its
// textures stay where they are installed, nothing is copied into the
// repo; only the baked cache lands in the output dir. Pose values are
// normalized animation time, so gear down on the FBW A320 is 0.8:
// frame 160 of its 200 frame gear cycle, per its behavior XML.
fn main() -> Result<()> {
    env_logger::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut positional: Vec<String> = Vec::new();
    let mut texture_dirs: Vec<PathBuf> = Vec::new();
    let mut ground = false;
    let mut stats_only = false;
    let mut ground_y: Option<f32> = None;
    let mut options = LoadOptions::default();
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--ground" => ground = true,
            "--stats-only" => stats_only = true,
            "--no-comp" => options.no_comp = true,
            "--white" => options.white_albedo = true,
            "--no-normal" => options.no_normal = true,
            "--drop-blend" => options.drop_blend = true,
            "--gear-down" => {
                for name in ["c_gear", "l_gear", "r_gear"] {
                    options.pose.push((name.to_owned(), 0.8));
                }
            }
            "--texture-dir" => match iter.next() {
                Some(dir) => texture_dirs.push(PathBuf::from(dir)),
                None => bail!("--texture-dir needs a directory"),
            },
            "--hide" => {
                let spec = iter.next().context("--hide needs prefix,...")?;
                options
                    .hide_node_prefixes
                    .extend(spec.split(',').map(str::to_owned));
            }
            "--ground-y" => {
                ground_y = Some(
                    iter.next()
                        .context("--ground-y needs a value")?
                        .parse()
                        .context("--ground-y value")?,
                );
            }
            "--pose" => {
                let spec = iter.next().context("--pose needs name=value,...")?;
                for pair in spec.split(',') {
                    let (name, value) = pair
                        .split_once('=')
                        .with_context(|| format!("bad pose {pair:?}, want name=value"))?;
                    options
                        .pose
                        .push((name.to_owned(), value.parse().context("pose value")?));
                }
            }
            "--display" => {
                let spec = iter.next().context("--display needs NAME=path")?;
                let (name, path) = spec
                    .split_once('=')
                    .with_context(|| format!("bad display {spec:?}, want NAME=path"))?;
                options
                    .display_textures
                    .push((name.to_owned(), PathBuf::from(path)));
            }
            _ => positional.push(arg.clone()),
        }
    }
    if positional.len() < 2 {
        bail!("usage: bake <model.gltf> <output-dir> [name] [--ground] [--pose name=0.8] [--gear-down]");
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
    let mut loaded = load_msfs_gltf(&model, &texture_dirs, &options)?;
    let stats = &loaded.stats;
    println!(
        "loaded {} vertices, {} triangles, {} materials, {} maps",
        stats.vertices, stats.triangles, stats.materials, stats.maps
    );
    println!(
        "skipped {} primitives, {} missing textures, posed {} animations, bound {} display surfaces",
        stats.skipped_primitives,
        stats.missing_textures,
        stats.posed_animations,
        stats.display_surfaces_bound
    );
    if !stats.missing_animations.is_empty() {
        println!(
            "missing animations: {}",
            stats.missing_animations.join(", ")
        );
    }
    println!(
        "bounds min {:?} max {:?}",
        stats.bounds_min, stats.bounds_max
    );
    if ground {
        let half = (stats.bounds_max[0] - stats.bounds_min[0])
            .max(stats.bounds_max[2] - stats.bounds_min[2])
            * 1.6;
        add_ground(
            &mut loaded.mesh,
            ground_y.unwrap_or(stats.bounds_min[1] - 0.02),
            half,
        );
        println!(
            "ground quad at y {:.2}, half extent {half:.1}",
            ground_y.unwrap_or(stats.bounds_min[1] - 0.02)
        );
    }
    if stats_only {
        return Ok(());
    }
    kajiya_asset_pipe::process_triangle_mesh(&loaded.mesh, &output_dir, &name)?;
    println!("baked {name}.mesh into {output_dir:?}");
    Ok(())
}
