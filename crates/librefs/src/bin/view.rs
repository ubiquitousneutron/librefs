use anyhow::{bail, Context, Result};
use kajiya::world_renderer::AddMeshOptions;
use kajiya_simple::*;
use librefs::anim::AnimRig;
use librefs::flight::AnimState;
use std::path::PathBuf;

// view <cache-dir> <mesh-name> <kajiya-dir> [--camera x,y,z]
//      [--look x,y,z] [--res WxH] [--fov deg] [--sun x,y,z]
//      [--shading 0..5] [--ev shift] [--mesh name]...
//      [--anim name.anim.json] [--gear 0..1] [--flaps 0..1]
// With --anim the mesh name is ignored and every split part is
// instanced at the gear/flap fractions given, default parked.
// Static stand shot of baked meshes from one cache dir. Shading modes
// are kajiya debug modes: 0 default, 1 no textures, 2 diffuse GI,
// 3 reflections, 4 RTX off (sky IBL, no shadow mask), 5 ircache.
// Runs until closed, so headless runs screenshot the window and kill it.
fn parse_vec3(text: &str) -> Result<Vec3> {
    let parts: Vec<f32> = text
        .split(',')
        .map(|part| part.trim().parse::<f32>())
        .collect::<std::result::Result<_, _>>()?;
    if parts.len() != 3 {
        bail!("expected x,y,z, got {text}");
    }
    Ok(Vec3::new(parts[0], parts[1], parts[2]))
}

fn main() -> Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut positional: Vec<String> = Vec::new();
    let mut meshes: Vec<String> = Vec::new();
    let mut camera_pos = Vec3::new(26.0, 9.0, 30.0);
    let mut look_at = Vec3::new(0.0, 3.0, 0.0);
    let mut sun = Vec3::new(0.55, 0.75, 0.35);
    let mut resolution = [1280u32, 720];
    let mut fov = 45.0f32;
    let mut shading: Option<usize> = None;
    let mut anim_manifest: Option<String> = None;
    let mut anim_state = AnimState {
        gear: 1.0,
        ..Default::default()
    };
    let mut ev_shift = 0.0f32;
    let mut sun_size = 1.0f32;
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        let mut value = || iter.next().map(String::as_str).unwrap_or("");
        match arg.as_str() {
            "--camera" => camera_pos = parse_vec3(value())?,
            "--look" => look_at = parse_vec3(value())?,
            "--sun" => sun = parse_vec3(value())?,
            "--mesh" => meshes.push(value().to_owned()),
            "--anim" => anim_manifest = Some(value().to_owned()),
            "--gear" => anim_state.gear = value().parse().context("--gear")?,
            "--flaps" => anim_state.flaps = value().parse().context("--flaps")?,
            "--fov" => fov = value().parse().context("--fov")?,
            "--shading" => shading = Some(value().parse().context("--shading")?),
            "--ev" => ev_shift = value().parse().context("--ev")?,
            "--sun-size" => sun_size = value().parse().context("--sun-size")?,
            "--res" => {
                let text = value();
                let (w, h) = text.split_once('x').context("--res wants WxH")?;
                resolution = [
                    w.parse().context("--res width")?,
                    h.parse().context("--res height")?,
                ];
            }
            _ => positional.push(arg.clone()),
        }
    }
    if positional.len() < 3 {
        bail!("usage: view <cache-dir> <mesh-name> <kajiya-dir> [--camera x,y,z] [--look x,y,z]");
    }
    let cache_dir = PathBuf::from(&positional[0]);
    meshes.insert(0, positional[1].clone());
    let kajiya_dir = PathBuf::from(&positional[2]);

    set_standard_vfs_mount_points(&kajiya_dir);
    set_vfs_mount_point("/cache", &cache_dir);

    let mut kajiya = SimpleMainLoop::builder().resolution(resolution).build(
        WindowBuilder::new()
            .with_title("librefs")
            .with_resizable(false),
    )?;

    match &anim_manifest {
        Some(manifest) => {
            let path = if manifest.contains('/') {
                PathBuf::from(manifest)
            } else {
                cache_dir.join(manifest)
            };
            let rig = AnimRig::load(&path)?;
            println!(
                "anim rig {} parts gear {:.2} flaps {:.2}",
                rig.parts.len(),
                anim_state.gear,
                anim_state.flaps
            );
            for part in &rig.parts {
                let mesh = kajiya
                    .world_renderer
                    .add_baked_mesh(format!("/cache/{}.mesh", part.mesh), AddMeshOptions::new())?;
                kajiya
                    .world_renderer
                    .add_instance(mesh, part.transform(&anim_state));
            }
        }
        None => {
            for name in &meshes {
                let mesh = kajiya
                    .world_renderer
                    .add_baked_mesh(format!("/cache/{name}.mesh"), AddMeshOptions::new())?;
                kajiya.world_renderer.add_instance(mesh, Affine3A::IDENTITY);
            }
        }
    }
    if let Some(mode) = shading {
        kajiya.world_renderer.debug_shading_mode = mode;
    }
    kajiya.world_renderer.ev_shift = ev_shift;
    kajiya.world_renderer.sun_size_multiplier = sun_size;

    let forward = (look_at - camera_pos).normalize();
    let right = forward.cross(Vec3::Y).normalize();
    let up = right.cross(forward);
    let rotation = Quat::from_mat3(&Mat3::from_cols(right, up, -forward));
    let camera = (camera_pos, rotation);
    let lens = CameraLens {
        aspect_ratio: kajiya.window_aspect_ratio(),
        vertical_fov: fov,
        ..Default::default()
    };
    let sun_direction = sun.normalize();

    kajiya.run(move |ctx| WorldFrameDesc {
        camera_matrices: camera.through(&lens),
        render_extent: ctx.render_extent,
        sun_direction,
    })
}
