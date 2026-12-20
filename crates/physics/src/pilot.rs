//! Scripted takeoff profile shared by the headless proof and the
//! renderer: hold brakes while the engines spool, release, rotate at
//! Vr, gear up with positive climb. Not an autopilot, just a repeatable
//! departure for testing the flight model end to end.

use crate::sim::{Controls, Sim};

#[derive(Clone, Copy, Debug)]
pub struct TakeoffPilot {
    /// Flap travel fraction held for the whole departure.
    pub flaps: f64,
}

impl Default for TakeoffPilot {
    fn default() -> Self {
        Self { flaps: 0.375 }
    }
}

impl TakeoffPilot {
    pub fn controls(&self, sim: &Sim) -> Controls {
        let t = sim.state.time_s;
        let ias = sim.state.ias_ms;
        let rotate_ms = sim.aircraft.rotation_speed_kt.max(110.0) * 0.514_444;
        let mut c = Controls {
            flaps: self.flaps,
            gear_down: true,
            ..Controls::default()
        };
        c.throttle = if t < 2.0 { 0.0 } else { 1.0 };
        c.brakes = if t < 6.0 { 1.0 } else { 0.0 };
        if ias >= rotate_ms {
            let target_pitch = if ias < 77.0 { 10.0 } else { 15.0 };
            c.elevator = (0.45 + 0.09 * (target_pitch - sim.pitch_deg())).clamp(-0.4, 0.85);
        }
        if sim.altitude_m() > 18.0 && sim.vertical_speed_ms() > 2.0 {
            c.gear_down = false;
        }
        c
    }
}
