//! Scripted takeoff proof against a user installed MSFS aircraft.
//! Usage: takeoff --aircraft-dir <SimObjects folder> [--mass-kg 64000]
//!                [--seconds 75] [--flaps 0.375]
//! Exit code is nonzero if the aircraft is not airborne and climbing.

use librefs_physics::math::Vec3;
use librefs_physics::sim::{Controls, Sim};
use std::path::PathBuf;

fn arg(name: &str) -> Option<String> {
    let args: Vec<String> = std::env::args().collect();
    args.windows(2).find(|w| w[0] == name).map(|w| w[1].clone())
}

fn main() {
    let dir = arg("--aircraft-dir").map(PathBuf::from).unwrap_or_else(|| {
        eprintln!("usage: takeoff --aircraft-dir <folder with flight_model.cfg>");
        std::process::exit(2);
    });
    let mass: f64 = arg("--mass-kg")
        .and_then(|v| v.parse().ok())
        .unwrap_or(64_000.0);
    let seconds: f64 = arg("--seconds")
        .and_then(|v| v.parse().ok())
        .unwrap_or(75.0);
    let flaps: f64 = arg("--flaps").and_then(|v| v.parse().ok()).unwrap_or(0.375);

    let aircraft = librefs_physics::load_aircraft(&dir).unwrap_or_else(|e| {
        eprintln!("load {}: {e}", dir.display());
        std::process::exit(2);
    });
    println!(
        "aircraft: empty {:.0} kg, max {:.0} kg, wing {:.1} m2, span {:.1} m, \
         engines {} x {:.0} N static, gear points {}, flap systems {}",
        aircraft.empty_mass_kg,
        aircraft.max_mass_kg,
        aircraft.wing_area_m2,
        aircraft.wing_span_m,
        aircraft.engine_count,
        aircraft.static_thrust_n,
        aircraft.gear_points().count(),
        aircraft.flaps.len()
    );
    println!("mass {:.0} kg, flaps {:.3}", mass, flaps);

    let rotate_ms = aircraft.rotation_speed_kt.max(110.0) * 0.514_444;
    let mut sim = Sim::parked(aircraft, mass, 0.0, 0.0);
    let dt = 1.0 / 60.0;
    let mut liftoff: Option<(f64, f64)> = None;
    let mut last_log = -1.0;

    while sim.state.time_s < seconds {
        let t = sim.state.time_s;
        let ias = sim.state.ias_ms;
        let mut c = Controls {
            flaps,
            gear_down: true,
            ..Controls::default()
        };
        // Hold brakes, spool, release, rotate at Vr, gear up positive.
        c.throttle = if t < 2.0 { 0.0 } else { 1.0 };
        c.brakes = if t < 6.0 { 1.0 } else { 0.0 };
        if ias >= rotate_ms {
            let target_pitch = if ias < 77.0 { 10.0 } else { 15.0 };
            c.elevator = (0.45 + 0.09 * (target_pitch - sim.pitch_deg())).clamp(-0.4, 0.85);
        }
        if sim.altitude_m() > 18.0 && sim.vertical_speed_ms() > 2.0 {
            c.gear_down = false;
        }
        sim.step(&c, dt, Vec3::ZERO, 0.0);

        if liftoff.is_none() && !sim.state.on_ground && sim.altitude_m() > 8.0 {
            liftoff = Some((t, ias));
            println!("liftoff t={:.1}s ias={:.0} kt", t, ias / 0.514_444);
        }
        if t - last_log >= 5.0 {
            last_log = t;
            println!(
                "t={:5.1} ias={:5.0} kt alt={:6.0} ft vs={:6.0} fpm pitch={:5.1} \
                 alpha={:5.1} spool={:.2} thrust={:.0} kN gear_load={:.0} kN ground={}",
                t,
                ias / 0.514_444,
                sim.altitude_m() * 3.280_84,
                sim.vertical_speed_ms() * 196.85,
                sim.pitch_deg(),
                sim.state.alpha_rad.to_degrees(),
                sim.state.spool,
                sim.state.thrust_n / 1000.0,
                sim.state.gear_load_n / 1000.0,
                sim.state.on_ground
            );
        }
    }

    let ok = liftoff.is_some() && sim.vertical_speed_ms() > 3.0 && sim.altitude_m() > 150.0;
    println!(
        "result: {} alt={:.0} ft vs={:.0} fpm ias={:.0} kt fuel_burned={:.0} kg",
        if ok { "AIRBORNE" } else { "FAILED" },
        sim.altitude_m() * 3.280_84,
        sim.vertical_speed_ms() * 196.85,
        sim.state.ias_ms / 0.514_444,
        mass - sim.state.mass_kg
    );
    std::process::exit(if ok { 0 } else { 1 });
}
