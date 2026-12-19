use anyhow::{bail, Result};
use kajiya::world_renderer::AddMeshOptions;
use kajiya_simple::*;
use std::path::PathBuf;

// view <cache-dir> <mesh-name> <kajiya-dir> [--camera x,y,z] [--look x,y,z]
// Static stand shot of one baked mesh. Runs until closed, so headless
// runs screenshot the window and kill it.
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
    let mut camera_pos = Vec3::new(26.0, 9.0, 30.0);
    let mut look_at = Vec3::new(0.0, 3.0, 0.0);
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--camera" => camera_pos = parse_vec3(iter.next().map(String::as_str).unwrap_or(""))?,
            "--look" => look_at = parse_vec3(iter.next().map(String::as_str).unwrap_or(""))?,
            _ => positional.push(arg.clone()),
        }
    }
    if positional.len() < 3 {
        bail!("usage: view <cache-dir> <mesh-name> <kajiya-dir> [--camera x,y,z] [--look x,y,z]");
    }
    let cache_dir = PathBuf::from(&positional[0]);
    let mesh_name = &positional[1];
    let kajiya_dir = PathBuf::from(&positional[2]);

    set_standard_vfs_mount_points(&kajiya_dir);
    set_vfs_mount_point("/cache", &cache_dir);

    let mut kajiya = SimpleMainLoop::builder().resolution([1280, 720]).build(
        WindowBuilder::new()
            .with_title("librefs")
            .with_resizable(false),
    )?;

    let mesh = kajiya
        .world_renderer
        .add_baked_mesh(format!("/cache/{mesh_name}.mesh"), AddMeshOptions::new())?;
    kajiya.world_renderer.add_instance(mesh, Affine3A::IDENTITY);

    let forward = (look_at - camera_pos).normalize();
    let right = forward.cross(Vec3::Y).normalize();
    let up = right.cross(forward);
    let rotation = Quat::from_mat3(&Mat3::from_cols(right, up, -forward));
    let camera = (camera_pos, rotation);
    let lens = CameraLens {
        aspect_ratio: kajiya.window_aspect_ratio(),
        vertical_fov: 45.0,
        ..Default::default()
    };

    kajiya.run(move |ctx| WorldFrameDesc {
        camera_matrices: camera.through(&lens),
        render_extent: ctx.render_extent,
        sun_direction: Vec3::new(0.55, 0.75, 0.35).normalize(),
    })
}
