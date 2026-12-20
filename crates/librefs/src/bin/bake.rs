use anyhow::{bail, Context, Result};
use librefs::anim::manifest_json;
use librefs::msfs::{
    add_ground, gear_flap_split, load_msfs_gltf, load_msfs_gltf_split, LoadOptions, SplitAnim,
};
use std::path::PathBuf;

// bake <model.gltf> <output-dir> [name] [--ground]
//      [--texture-dir <dir>]... [--pose name=0.8,...] [--gear-down]
//      [--split-anim] [--split driver=anim:scale:offset:reference,...]
//      [--hide PREFIX,...] [--no-comp] [--white] [--no-normal]
//      [--display NAME=path]...
// --split-anim bakes one mesh per animated gear/flap/slat node plus
// a <name>.anim.json manifest, gear down at reference, ground
// equipment hidden, so fly/view move parts from the live state.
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
    let mut split: Vec<SplitAnim> = Vec::new();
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
            "--split-anim" => split.extend(gear_flap_split()),
            "--split" => {
                let spec = iter
                    .next()
                    .context("--split needs driver=anim:scale:offset:reference,...")?;
                for entry in spec.split(',') {
                    let (driver, rest) = entry
                        .split_once('=')
                        .with_context(|| format!("bad split {entry:?}"))?;
                    let fields: Vec<&str> = rest.split(':').collect();
                    if fields.len() != 4 {
                        bail!("bad split {entry:?}, want driver=anim:scale:offset:reference");
                    }
                    split.push(SplitAnim {
                        driver: driver.to_owned(),
                        animation: fields[0].to_owned(),
                        scale: fields[1].parse().context("split scale")?,
                        offset: fields[2].parse().context("split offset")?,
                        reference: fields[3].parse().context("split reference")?,
                    });
                }
            }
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
    if !split.is_empty() {
        // Ground equipment hangs under gear nodes with cancel
        // transforms; without behavior XML gating it swings off the
        // airframe when gear parts move, so split bakes hide it
        // unless the caller named their own prefixes.
        if options.hide_node_prefixes.is_empty() {
            options.hide_node_prefixes = ["CONE_", "CHOCKS_", "GROUND_", "CH_"]
                .iter()
                .map(|p| p.to_string())
                .collect();
        }
        let mut loaded = load_msfs_gltf_split(&model, &texture_dirs, &options, &split)?;
        let stats = &loaded.stats;
        println!(
            "loaded {} vertices, {} triangles in {} parts, {} materials, {} maps",
            stats.vertices,
            stats.triangles,
            loaded.parts.len(),
            stats.materials,
            stats.maps
        );
        println!(
            "skipped {} primitives, {} missing textures, posed {} animations",
            stats.skipped_primitives, stats.missing_textures, stats.posed_animations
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
        for part in &loaded.parts {
            println!(
                "part {} driver {} node {} vertices {} triangles {} keys {}",
                part.name,
                part.driver.as_deref().unwrap_or("-"),
                part.node,
                part.vertices,
                part.triangles,
                part.keys.len()
            );
        }
        if ground {
            let half = (stats.bounds_max[0] - stats.bounds_min[0])
                .max(stats.bounds_max[2] - stats.bounds_min[2])
                * 1.6;
            let y = ground_y.unwrap_or(stats.bounds_min[1] - 0.02);
            let body = loaded
                .parts
                .iter_mut()
                .find(|part| part.driver.is_none())
                .context("split bake has no body part for the ground quad")?;
            add_ground(&mut body.mesh, y, half);
            println!("ground quad at y {y:.2}, half extent {half:.1}");
        }
        if stats_only {
            return Ok(());
        }
        std::fs::create_dir_all(&output_dir)?;
        for part in &loaded.parts {
            let part_name = format!("{name}-{}", part.name);
            kajiya_asset_pipe::process_triangle_mesh(&part.mesh, &output_dir, &part_name)?;
            println!("baked {part_name}.mesh into {output_dir:?}");
        }
        let manifest = manifest_json(&name, &loaded.parts);
        let manifest_path = output_dir.join(format!("{name}.anim.json"));
        std::fs::write(&manifest_path, serde_json::to_vec_pretty(&manifest)?)?;
        println!("wrote {manifest_path:?}");
        return Ok(());
    }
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
