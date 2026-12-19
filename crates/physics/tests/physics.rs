use librefs_physics::aircraft::Aircraft;
use librefs_physics::cfg::{interp, Cfg};
use librefs_physics::input::{decode_js_event, AxisMap, JoystickMapping, JoystickState};
use librefs_physics::math::Vec3;
use librefs_physics::sim::{isa_density, Controls, Sim, G};

// Generic twinjet fixture, round numbers, not any real aircraft cfg.
const FLIGHT_MODEL: &str = "
[WEIGHT_AND_BALANCE]
empty_weight = 90000
max_gross_weight = 170000
empty_weight_CG_position = -9, 0, 0
empty_weight_pitch_MOI = 2400000
empty_weight_roll_MOI = 950000
empty_weight_yaw_MOI = 3100000
[CONTACT_POINTS]
point.0 = 1, 27, 0, -9.5, 800, 0, 1.25, 80, 1.0, 1.9, 1.0, 10, 9, 0, 0, 0, 2
point.1 = 1, -14, -14, -9.8, 1200, 1, 1.9, 0, 1.2, 1.4, 0.5, 11, 10, 2, 0, 0, 1
point.2 = 1, -14, 14, -9.8, 1200, 2, 1.9, 0, 1.2, 1.4, 0.5, 11, 10, 3, 0, 0, 1
point.3 = 2, -60, 0, 4, 100, 0, 0, 0, 0, 0, 0, 0, 0, 9, 0, 0, 1
[AIRPLANE_GEOMETRY]
wing_area = 1300
wing_span = 118
wing_root_chord = 20
[AERODYNAMICS]
lift_coef_flaps = 1.8
lift_coef_spoilers = -0.45
drag_coef_zero_lift = 0.019
drag_coef_flaps = 0.13
drag_coef_gear = 0.037
drag_coef_spoilers = 0.058
lift_coef_aoa_table = -3.15:0, 0:0.14, 0.14:1.32, 0.2:1.48, 0.26:1.76, 0.32:1.6, 0.5:1.5, 3.15:0
lift_coef_ground_effect_mach_table = 0:1.17, 0.3:1.16, 1:1
lift_coef_at_drag_zero = 0.18
pitch_moment_aoa_0 = -0.1
pitch_moment_flaps = -0.08
[FLIGHT_TUNING]
elevator_effectiveness = 1
aileron_effectiveness = 0.95
rudder_effectiveness = 0.5
pitch_stability = 4
roll_stability = 0.65
yaw_stability = 1
induced_drag_scalar = 1.7
[REFERENCE SPEEDS]
rotation_speed_min = 125
[FLAPS.1]
type = 1
extending-time = 20
lift_scalar = 1
drag_scalar = 1
flaps-position.0 = 0, -1, 0, 0
flaps-position.1 = 10, 215, 0.63, 1.3
flaps-position.2 = 15, 200, 0.85, 1.3
flaps-position.3 = 40, 177, 0.94, 1.0
";

const ENGINES: &str = "
[GENERALENGINEDATA]
engine_type = 1
Engine.0 = -6, -19, -4
Engine.1 = -6, 19, -4
[TURBINEENGINEDATA]
static_thrust = 27000
[JET_ENGINE]
thrust_scalar = 1
";

fn aircraft() -> Aircraft {
    Aircraft::from_cfg(&Cfg::parse(FLIGHT_MODEL), &Cfg::parse(ENGINES))
}

#[test]
fn cfg_parse_tables_and_merge() {
    let mut cfg = Cfg::parse("[A]\nx = 1 ; comment\nt = 0:0, 1:10, 2:30\n");
    assert_eq!(cfg.f64("a", "x", 0.0), 1.0);
    assert_eq!(interp(&cfg.table("A", "t"), 1.5), 20.0);
    cfg.merge(Cfg::parse("[A]\nx = 2\n[B]\ny = 3\n"));
    assert_eq!(cfg.f64("A", "x", 0.0), 2.0);
    assert_eq!(cfg.f64("B", "y", 0.0), 3.0);
}

#[test]
fn aircraft_units_and_gear_shares() {
    let ac = aircraft();
    assert!((ac.empty_mass_kg - 40823.0).abs() < 5.0);
    assert!((ac.wing_area_m2 - 120.8).abs() < 0.5);
    assert_eq!(ac.engine_count, 2);
    assert_eq!(ac.gear_points().count(), 3);
    let shares = ac.gear_load_shares();
    assert!((shares.iter().sum::<f64>() - 1.0).abs() < 0.02);
    // Nose gear carries a small share, mains the rest.
    assert!(shares[0] > 0.03 && shares[0] < 0.2, "shares {shares:?}");
    assert!((shares[1] - shares[2]).abs() < 0.01);
    // Stall break in the table.
    assert!(ac.cl_clean(0.26) > ac.cl_clean(0.5));
    let (dcl, dcd) = ac.flap_delta(0.375);
    assert!(dcl > 0.15 && dcd > 0.01, "dcl {dcl} dcd {dcd}");
}

#[test]
fn isa_density_drops_with_altitude() {
    assert!((isa_density(0.0) - 1.225).abs() < 1e-9);
    assert!(isa_density(10_000.0) < 0.45);
}

#[test]
fn parked_settles_on_gear() {
    let mut sim = Sim::parked(aircraft(), 64_000.0, 0.0, 0.0);
    let c = Controls {
        parking_brake: true,
        ..Controls::default()
    };
    for _ in 0..600 {
        sim.step(&c, 1.0 / 60.0, Vec3::ZERO, 0.0);
    }
    let weight = 64_000.0 * G;
    assert!(sim.state.on_ground);
    assert!(
        (sim.state.gear_load_n - weight).abs() < 0.08 * weight,
        "load {} weight {}",
        sim.state.gear_load_n,
        weight
    );
    assert!(sim.state.vel.length() < 0.05, "vel {:?}", sim.state.vel);
    assert!(sim.altitude_m() > 1.5 && sim.altitude_m() < 4.0);
}

#[test]
fn brakes_hold_against_idle_and_spool() {
    let mut sim = Sim::parked(aircraft(), 64_000.0, 0.0, 0.0);
    let c = Controls {
        throttle: 0.5,
        brakes: 1.0,
        ..Controls::default()
    };
    for _ in 0..600 {
        sim.step(&c, 1.0 / 60.0, Vec3::ZERO, 0.0);
    }
    assert!(sim.state.pos.length() < 3.0, "pos {:?}", sim.state.pos);
    assert!(sim.state.spool > 0.4);
}

#[test]
fn scripted_takeoff_airborne() {
    let mut sim = Sim::parked(aircraft(), 64_000.0, 0.0, 0.0);
    let dt = 1.0 / 60.0;
    let mut airborne_at = None;
    while sim.state.time_s < 75.0 {
        let t = sim.state.time_s;
        let mut c = Controls {
            flaps: 0.375,
            ..Controls::default()
        };
        c.throttle = if t < 2.0 { 0.0 } else { 1.0 };
        c.brakes = if t < 6.0 { 1.0 } else { 0.0 };
        if sim.state.ias_ms >= 64.0 {
            let target = if sim.state.ias_ms < 77.0 { 10.0 } else { 15.0 };
            c.elevator = (0.45 + 0.09 * (target - sim.pitch_deg())).clamp(-0.4, 0.85);
        }
        if sim.altitude_m() > 18.0 && sim.vertical_speed_ms() > 2.0 {
            c.gear_down = false;
        }
        sim.step(&c, dt, Vec3::ZERO, 0.0);
        if airborne_at.is_none() && !sim.state.on_ground && sim.altitude_m() > 8.0 {
            airborne_at = Some(t);
        }
    }
    assert!(airborne_at.is_some(), "never left ground");
    assert!(sim.altitude_m() > 150.0, "alt {}", sim.altitude_m());
    assert!(
        sim.vertical_speed_ms() > 3.0,
        "vs {}",
        sim.vertical_speed_ms()
    );
}

#[test]
fn axis_shaping_and_js_decode() {
    let map = AxisMap::new(0);
    assert_eq!(map.apply(0.02), 0.0);
    assert!(map.apply(1.0) > 0.99);
    assert!(map.apply(0.5) < 0.5, "expo softens center");

    let mut state = JoystickState::default();
    // Axis 1 at half deflection, button 0 pressed.
    decode_js_event(&[0, 0, 0, 0, 0x00, 0x40, 0x02, 1], &mut state);
    decode_js_event(&[0, 0, 0, 0, 1, 0, 0x81, 0], &mut state);
    assert!((state.axes[1] - 0.5).abs() < 0.01);
    assert!(state.buttons[0]);

    let controls = state.controls(&JoystickMapping::default(), &Controls::default());
    assert!(controls.elevator > 0.3);
    assert_eq!(controls.brakes, 1.0);
}
