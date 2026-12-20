use glam::Vec3;
use librefs::flight::{heading_frame, render_position, FlightSession, ManualControls, Mode};
use librefs_physics::aircraft::{Aircraft, ContactPoint, FlapSystem};
use librefs_physics::input::{JoystickMapping, JoystickState};
use librefs_physics::math::Vec3 as PhysVec3;
use librefs_physics::pilot::TakeoffPilot;

// Generic twinjet, round numbers, matching the physics crate fixture
// closely enough to fly the same scripted departure.
fn aircraft() -> Aircraft {
    let gear = |x: f64, y: f64, brake: bool| ContactPoint {
        class: 1,
        pos: PhysVec3::new(x, y, 2.99),
        brake,
        wheel_radius_m: 0.58,
        steer_deg: if brake { 0.0 } else { 80.0 },
        static_compression_m: 0.37,
        damping_ratio: 0.5,
    };
    Aircraft {
        empty_mass_kg: 40_823.0,
        max_mass_kg: 77_111.0,
        inertia: PhysVec3::new(1.29e6, 3.26e6, 4.21e6),
        wing_area_m2: 120.8,
        wing_span_m: 36.0,
        mean_chord_m: 4.2,
        lift_table: vec![
            (-3.15, 0.0),
            (0.0, 0.14),
            (0.14, 1.32),
            (0.2, 1.48),
            (0.26, 1.76),
            (0.32, 1.6),
            (0.5, 1.5),
            (3.15, 0.0),
        ],
        ground_effect_lift: 1.17,
        cd0: 0.019,
        cl_at_cd0: 0.18,
        drag_gear: 0.037,
        drag_flaps: 0.13,
        drag_spoilers: 0.058,
        lift_spoilers: -0.45,
        cm0: -0.1,
        cm_flaps: -0.08,
        elevator_effectiveness: 1.0,
        aileron_effectiveness: 0.95,
        rudder_effectiveness: 0.5,
        pitch_stability: 4.0,
        roll_stability: 0.65,
        yaw_stability: 1.0,
        induced_drag_scalar: 1.7,
        contacts: vec![
            gear(10.97, 0.0, false),
            gear(-1.52, -4.27, true),
            gear(-1.52, 4.27, true),
        ],
        flaps: vec![FlapSystem {
            extending_time_s: 20.0,
            positions: vec![
                (0.0, 0.0, 0.0),
                (0.25, 1.3, 0.63),
                (0.375, 1.3, 0.85),
                (1.0, 1.0, 0.94),
            ],
            lift_scalar: 1.0,
            drag_scalar: 1.0,
        }],
        engine_count: 2,
        static_thrust_n: 120_000.0,
        thrust_scalar: 1.0,
        rotation_speed_kt: 125.0,
        cg_position_m: PhysVec3::new(-2.74, 0.0, 0.0),
    }
}

#[test]
fn render_transform_axes_and_offset() {
    let session = FlightSession::new(
        aircraft(),
        64_000.0,
        0.0,
        Mode::Scripted(TakeoffPilot::default()),
    );
    // Model origin sits forward of the CG by the datum offset.
    assert!((session.model_offset.x - 2.74).abs() < 0.01);
    let xform = session.render_transform();
    // Heading north: model nose +Z points render -Z, left wing +X
    // points render -X (west), up +Y stays up.
    let nose = xform.transform_vector3(Vec3::Z);
    let left = xform.transform_vector3(Vec3::X);
    let up = xform.transform_vector3(Vec3::Y);
    assert!(nose.distance(Vec3::NEG_Z) < 0.01, "nose {nose}");
    assert!(left.distance(Vec3::NEG_X) < 0.01, "left {left}");
    assert!(up.distance(Vec3::Y) < 0.01, "up {up}");
    assert!((xform.matrix3.determinant() - 1.0).abs() < 0.01);
    // Origin is ahead of the CG (render -Z is north) at CG height.
    let origin = xform.transform_point3(Vec3::ZERO);
    let cg = render_position(&session.sim);
    assert!(origin.z < cg.z - 2.0, "origin {origin} cg {cg}");
    assert!((origin.y - cg.y).abs() < 0.01);
    assert!(cg.y > 1.5 && cg.y < 4.0, "cg height {}", cg.y);

    let (forward, right) = heading_frame(&session.sim);
    assert!(forward.distance(Vec3::NEG_Z) < 0.01);
    assert!(right.distance(Vec3::X) < 0.01);
}

#[test]
fn scripted_session_takeoff_anim_and_transform() {
    let mut session = FlightSession::new(
        aircraft(),
        64_000.0,
        0.0,
        Mode::Scripted(TakeoffPilot::default()),
    );
    let start_y = render_position(&session.sim).y;
    let mut liftoff_at = None;
    let mut gear_down_before_liftoff = false;
    while session.sim.state.time_s < 75.0 {
        session.step(1.0 / 60.0, None);
        if liftoff_at.is_none() && !session.sim.state.on_ground && session.sim.altitude_m() > 8.0 {
            liftoff_at = Some(session.sim.state.time_s);
            gear_down_before_liftoff = session.anim.gear > 0.95;
        }
    }
    assert!(liftoff_at.is_some(), "never left ground");
    assert!(gear_down_before_liftoff, "gear retracted on the ground");
    assert!(session.sim.altitude_m() > 150.0);
    assert!(session.sim.vertical_speed_ms() > 3.0);
    // Animation hook state followed the flight model: flaps at the
    // takeoff detent, gear fully up after positive climb.
    assert!(
        (session.anim.flaps - 0.375).abs() < 0.02,
        "flaps {}",
        session.anim.flaps
    );
    assert!(session.anim.gear < 0.05, "gear {}", session.anim.gear);
    // The renderer transform climbed and pitched with the aircraft.
    let end = session.render_transform();
    assert!(end.transform_point3(Vec3::ZERO).y > start_y + 150.0);
    let nose = end.transform_vector3(Vec3::Z);
    assert!(nose.y > 0.15, "nose should pitch up, {nose}");
    assert!(nose.z < -0.9, "still heading north, {nose}");
}

#[test]
fn manual_joystick_edges_and_detents() {
    let ac = aircraft();
    let mut manual = ManualControls::new(&ac);
    let mapping = JoystickMapping::default();
    assert_eq!(manual.flap_detents, vec![0.0, 0.25, 0.375, 1.0]);

    // Stick pulled, throttle up, gear and flap-down buttons held.
    let mut state = JoystickState {
        axes: vec![0.0, 0.8, 0.0, 1.0],
        buttons: vec![false, true, false, true],
    };
    let c = manual.apply(&state, &mapping);
    assert!(c.elevator > 0.5, "elevator {}", c.elevator);
    assert!((c.throttle - 1.0).abs() < 0.01);
    assert!(!c.gear_down, "gear toggled up on press");
    assert!((c.flaps - 0.25).abs() < 0.01, "flaps {}", c.flaps);

    // Holding the same buttons must not cycle gear or flaps again.
    let c = manual.apply(&state, &mapping);
    assert!(!c.gear_down);
    assert!((c.flaps - 0.25).abs() < 0.01);

    // Release, then flap down again and gear back down.
    state.buttons = vec![false, false, false, false];
    manual.apply(&state, &mapping);
    state.buttons = vec![false, true, false, true];
    let c = manual.apply(&state, &mapping);
    assert!(c.gear_down);
    assert!((c.flaps - 0.375).abs() < 0.01);

    // Flap up steps back one detent.
    state.buttons = vec![false, false, false, false];
    manual.apply(&state, &mapping);
    state.buttons = vec![false, false, true, false];
    let c = manual.apply(&state, &mapping);
    assert!((c.flaps - 0.25).abs() < 0.01);
}

#[test]
fn manual_session_without_joystick_stays_parked() {
    let mut session = FlightSession::new(
        aircraft(),
        64_000.0,
        0.0,
        Mode::Manual(ManualControls::new(&aircraft())),
    );
    for _ in 0..600 {
        session.step(1.0 / 60.0, None);
    }
    assert!(session.sim.state.on_ground);
    assert!(session.sim.state.pos.length() < 3.0);
    assert!(session.anim.gear > 0.95);
}

#[test]
fn advance_keeps_control_rate_at_time_scale() {
    // One rendered frame per 1.5 s of sim time, as in the llvmpipe
    // screenshot sequence. The pilot still gets 60 Hz control steps,
    // so pitch stays bounded through rotation and climb.
    let mut session = FlightSession::new(
        aircraft(),
        64_000.0,
        0.0,
        Mode::Scripted(TakeoffPilot::default()),
    );
    let mut max_pitch = 0.0f64;
    while session.sim.state.time_s < 75.0 {
        session.advance(1.5, None);
        max_pitch = max_pitch.max(session.sim.pitch_deg());
    }
    assert!(session.sim.altitude_m() > 150.0);
    assert!(max_pitch < 20.0, "max pitch {max_pitch}");
    assert!(session.anim.gear < 0.05);
}
