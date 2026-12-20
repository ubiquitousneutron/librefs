use anyhow::{bail, Result};
use kajiya::world_renderer::AddMeshOptions;
use kajiya::world_renderer::InstanceHandle;
use kajiya_asset::mesh::TriangleMesh;
use kajiya_simple::*;
use librefs::anim::AnimRig;
use librefs::flight::{heading_frame, render_position, FlightSession, ManualControls, Mode};
use librefs::msfs::add_ground;
use librefs_physics::input::JoystickMapping;
use librefs_physics::math::Vec3 as PhysVec3;
use librefs_physics::pilot::TakeoffPilot;
use std::path::PathBuf;

// fly <cache-dir> <mesh-name> <kajiya-dir> --aircraft-dir <SimObjects folder>
//     [--mass-kg 64000] [--flaps 0.375] [--seconds 75] [--time-scale 1]
//     [--fixed-dt 0.0167] [--joystick /dev/input/js0] [--scripted]
//     [--camera-offset forward,right,up] [--model-offset forward,right,down]
//     [--heading-deg 0] [--ground-half 2000] [--no-ground]
//     [--resolution 1280x720] [--warmup-frames 0] [--anim name.anim.json]
// With --anim the mesh name is the split bake base name and every
// part instance follows the flight model gear/flap fractions.
//
// Scripted takeoff by default. A joystick switches to manual flight
// unless --scripted is also given. The aircraft instance transform and
// the gear/flap animation state come from the flight model each frame.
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

struct Args {
    positional: Vec<String>,
    aircraft_dir: Option<PathBuf>,
    mass_kg: f64,
    flaps: f64,
    seconds: Option<f64>,
    time_scale: f64,
    fixed_dt: Option<f64>,
    joystick: Option<String>,
    scripted: bool,
    camera_offset: Vec3,
    model_offset: Option<Vec3>,
    heading_deg: f64,
    ground_half: f32,
    ground: bool,
    resolution: [u32; 2],
    warmup_frames: u64,
    anim_manifest: Option<String>,
}

fn parse_args() -> Result<Args> {
    let raw: Vec<String> = std::env::args().skip(1).collect();
    let mut args = Args {
        positional: Vec::new(),
        aircraft_dir: None,
        mass_kg: 64_000.0,
        flaps: 0.375,
        seconds: None,
        time_scale: 1.0,
        fixed_dt: None,
        joystick: None,
        scripted: false,
        camera_offset: Vec3::new(-18.0, 48.0, 9.0),
        model_offset: None,
        heading_deg: 0.0,
        ground_half: 2000.0,
        ground: true,
        resolution: [1280, 720],
        warmup_frames: 0,
        anim_manifest: None,
    };
    let mut iter = raw.iter();
    while let Some(arg) = iter.next() {
        let mut value = |name: &str| -> Result<String> {
            iter.next()
                .cloned()
                .ok_or_else(|| anyhow::anyhow!("{} needs a value", name))
        };
        match arg.as_str() {
            "--aircraft-dir" => args.aircraft_dir = Some(PathBuf::from(value(arg)?)),
            "--mass-kg" => args.mass_kg = value(arg)?.parse()?,
            "--flaps" => args.flaps = value(arg)?.parse()?,
            "--seconds" => args.seconds = Some(value(arg)?.parse()?),
            "--time-scale" => args.time_scale = value(arg)?.parse()?,
            "--fixed-dt" => args.fixed_dt = Some(value(arg)?.parse()?),
            "--joystick" => args.joystick = Some(value(arg)?),
            "--scripted" => args.scripted = true,
            "--camera-offset" => args.camera_offset = parse_vec3(&value(arg)?)?,
            "--model-offset" => args.model_offset = Some(parse_vec3(&value(arg)?)?),
            "--heading-deg" => args.heading_deg = value(arg)?.parse()?,
            "--ground-half" => args.ground_half = value(arg)?.parse()?,
            "--no-ground" => args.ground = false,
            "--warmup-frames" => args.warmup_frames = value(arg)?.parse()?,
            "--anim" => args.anim_manifest = Some(value(arg)?),
            "--resolution" => {
                let text = value(arg)?;
                let (w, h) = text
                    .split_once('x')
                    .ok_or_else(|| anyhow::anyhow!("expected WxH, got {text}"))?;
                args.resolution = [w.parse()?, h.parse()?];
            }
            _ => args.positional.push(arg.clone()),
        }
    }
    if args.positional.len() < 3 || args.aircraft_dir.is_none() {
        bail!("usage: fly <cache-dir> <mesh-name> <kajiya-dir> --aircraft-dir <SimObjects folder>");
    }
    Ok(args)
}

fn main() -> Result<()> {
    let args = parse_args()?;
    let cache_dir = PathBuf::from(&args.positional[0]);
    let mesh_name = args.positional[1].clone();
    let kajiya_dir = PathBuf::from(&args.positional[2]);
    let aircraft_dir = args.aircraft_dir.clone().unwrap();

    let aircraft = librefs_physics::load_aircraft(&aircraft_dir)
        .map_err(|e| anyhow::anyhow!("load {}: {e}", aircraft_dir.display()))?;
    println!(
        "aircraft: empty {:.0} kg, max {:.0} kg, wing {:.1} m2, engines {} x {:.0} N, \
         gear points {}, flap systems {}",
        aircraft.empty_mass_kg,
        aircraft.max_mass_kg,
        aircraft.wing_area_m2,
        aircraft.engine_count,
        aircraft.static_thrust_n,
        aircraft.gear_points().count(),
        aircraft.flaps.len()
    );

    let manual = args.joystick.is_some() && !args.scripted;
    let mode = if manual {
        Mode::Manual(ManualControls::new(&aircraft))
    } else {
        Mode::Scripted(TakeoffPilot { flaps: args.flaps })
    };
    let seconds = args.seconds.unwrap_or(if manual { 0.0 } else { 75.0 });
    let mut session =
        FlightSession::new(aircraft, args.mass_kg, args.heading_deg.to_radians(), mode);
    if let Some(offset) = args.model_offset {
        session.model_offset = PhysVec3::new(offset.x as f64, offset.y as f64, offset.z as f64);
    }
    println!(
        "mode: {}, mass {:.0} kg, model offset f{:.2} r{:.2} d{:.2} m",
        if manual {
            "manual joystick"
        } else {
            "scripted takeoff"
        },
        args.mass_kg,
        session.model_offset.x,
        session.model_offset.y,
        session.model_offset.z
    );

    #[cfg(target_os = "linux")]
    let mut joystick = match &args.joystick {
        Some(path) => Some(librefs_physics::input::JoystickReader::open(path)?),
        None => None,
    };
    #[cfg(not(target_os = "linux"))]
    if args.joystick.is_some() {
        bail!("joystick reader is Linux only so far");
    }
    let mapping = JoystickMapping::default();

    // Flat ground until the terra track lands. Baked through the same
    // asset pipe as the aircraft, cached beside it.
    let ground_name = format!("ground-{:.0}", args.ground_half);
    if args.ground && !cache_dir.join(format!("{ground_name}.mesh")).exists() {
        let mut mesh = TriangleMesh::default();
        add_ground(&mut mesh, 0.0, args.ground_half);
        kajiya_asset_pipe::process_triangle_mesh(&mesh, &cache_dir, &ground_name)?;
        println!("baked {ground_name}.mesh into {cache_dir:?}");
    }

    set_standard_vfs_mount_points(&kajiya_dir);
    set_vfs_mount_point("/cache", &cache_dir);

    let mut kajiya = SimpleMainLoop::builder()
        .resolution(args.resolution)
        .build(
            WindowBuilder::new()
                .with_title("librefs")
                .with_resizable(false),
        )?;

    // One instance for the whole baked mesh, or one per split part
    // with its keyframed delta applied on top of the aircraft
    // transform each frame.
    let rig = match &args.anim_manifest {
        Some(manifest) => {
            let path = if manifest.contains('/') {
                PathBuf::from(manifest)
            } else {
                cache_dir.join(manifest)
            };
            Some(AnimRig::load(&path)?)
        }
        None => None,
    };
    let mut aircraft_instances: Vec<(InstanceHandle, Option<usize>)> = Vec::new();
    match &rig {
        Some(rig) => {
            println!("anim rig {} parts", rig.parts.len());
            for (index, part) in rig.parts.iter().enumerate() {
                let mesh = kajiya
                    .world_renderer
                    .add_baked_mesh(format!("/cache/{}.mesh", part.mesh), AddMeshOptions::new())?;
                let instance = kajiya.world_renderer.add_instance(
                    mesh,
                    session.render_transform() * part.transform(&session.anim),
                );
                aircraft_instances.push((instance, Some(index)));
            }
        }
        None => {
            let mesh = kajiya
                .world_renderer
                .add_baked_mesh(format!("/cache/{mesh_name}.mesh"), AddMeshOptions::new())?;
            let instance = kajiya
                .world_renderer
                .add_instance(mesh, session.render_transform());
            aircraft_instances.push((instance, None));
        }
    }
    if args.ground {
        let ground = kajiya
            .world_renderer
            .add_baked_mesh(format!("/cache/{ground_name}.mesh"), AddMeshOptions::new())?;
        // Centred ahead of the spawn so the whole departure stays over it.
        let (forward, _) = heading_frame(&session.sim);
        let centre = forward * (args.ground_half * 0.5);
        kajiya
            .world_renderer
            .add_instance(ground, Affine3A::from_translation(centre));
    }

    let camera_offset = args.camera_offset;
    let warmup_frames = args.warmup_frames;
    let time_scale = args.time_scale;
    let fixed_dt = args.fixed_dt;
    let mut last_log = -1.0;
    let mut liftoff = false;
    let mut frame = 0u64;

    kajiya.run(move |ctx| {
        frame += 1;
        // Warmup holds the sim at spawn while exposure and temporal
        // accumulation settle, for screenshot sequences on slow GPUs.
        let frame_dt = if frame <= warmup_frames {
            0.0
        } else {
            fixed_dt.unwrap_or(ctx.dt_filtered as f64) * time_scale
        };
        #[cfg(target_os = "linux")]
        let joystick_state = joystick.as_mut().map(|reader| reader.poll().clone());
        #[cfg(not(target_os = "linux"))]
        let joystick_state: Option<librefs_physics::input::JoystickState> = None;

        session.advance(
            frame_dt,
            joystick_state.as_ref().map(|state| (state, &mapping)),
        );
        let aircraft_transform = session.render_transform();
        for (instance, part_index) in &aircraft_instances {
            let transform = match (part_index, &rig) {
                (Some(index), Some(rig)) => {
                    aircraft_transform * rig.parts[*index].transform(&session.anim)
                }
                _ => aircraft_transform,
            };
            ctx.world_renderer
                .set_instance_transform(*instance, transform);
        }

        let sim = &session.sim;
        let t = sim.state.time_s;
        if !liftoff && !sim.state.on_ground && sim.altitude_m() > 8.0 {
            liftoff = true;
            println!(
                "liftoff t={:.1}s ias={:.0} kt frame={frame}",
                t,
                sim.state.ias_ms / 0.514_444
            );
        }
        if t - last_log >= 1.0 {
            last_log = t;
            println!(
                "t={:5.1} frame={frame} ias={:5.0} kt alt={:6.0} ft vs={:6.0} fpm \
                 pitch={:5.1} spool={:.2} ground={} anim gear={:.2} flaps={:.2} \
                 elevator={:.2} pos_n={:.0} pos_e={:.0}",
                t,
                sim.state.ias_ms / 0.514_444,
                sim.altitude_m() * 3.280_84,
                sim.vertical_speed_ms() * 196.85,
                sim.pitch_deg(),
                sim.state.spool,
                sim.state.on_ground,
                session.anim.gear,
                session.anim.flaps,
                session.anim.elevator,
                sim.state.pos.x,
                sim.state.pos.y
            );
        }
        if seconds > 0.0 && t >= seconds {
            let ok = manual || (liftoff && sim.vertical_speed_ms() > 3.0 && sim.altitude_m() > 150.0);
            println!(
                "result: {} alt={:.0} ft vs={:.0} fpm ias={:.0} kt gear={:.2} flaps={:.2} frames={frame}",
                if ok { "AIRBORNE" } else { "FAILED" },
                sim.altitude_m() * 3.280_84,
                sim.vertical_speed_ms() * 196.85,
                sim.state.ias_ms / 0.514_444,
                session.anim.gear,
                session.anim.flaps
            );
            use std::io::Write;
            let _ = std::io::stdout().flush();
            std::process::exit(if ok { 0 } else { 1 });
        }

        let (forward, right) = heading_frame(sim);
        let target = render_position(sim) + Vec3::Y * 2.0 + forward * 2.0;
        let camera_pos = render_position(sim)
            + forward * camera_offset.x
            + right * camera_offset.y
            + Vec3::Y * camera_offset.z;
        let look = (target - camera_pos).normalize();
        let cam_right = look.cross(Vec3::Y).normalize();
        let cam_up = cam_right.cross(look);
        let rotation = Quat::from_mat3(&Mat3::from_cols(cam_right, cam_up, -look));
        let lens = CameraLens {
            aspect_ratio: ctx.aspect_ratio(),
            vertical_fov: 45.0,
            ..Default::default()
        };
        WorldFrameDesc {
            camera_matrices: (camera_pos, rotation).through(&lens),
            render_extent: ctx.render_extent,
            sun_direction: Vec3::new(0.55, 0.75, 0.35).normalize(),
        }
    })
}
