//! Physics in the renderer: one flight session drives the aircraft
//! instance transform each frame and publishes the animation state
//! gear, flaps and control surfaces will consume once the loader
//! splits the baked bind pose mesh into animated nodes. Until then
//! the values are logged and tested, not faked on the whole mesh.
//!
//! Frames: physics is NED metres with body forward/right/down. The
//! renderer is Y up with render = (east, up, -north). MSFS glTF
//! models are nose +Z, right wing -X, up +Y, origin at the cfg datum.

use glam::{Affine3A, Mat3, Vec3};
use librefs_physics::aircraft::Aircraft;
use librefs_physics::input::{JoystickMapping, JoystickState};
use librefs_physics::math::Vec3 as PhysVec3;
use librefs_physics::pilot::TakeoffPilot;
use librefs_physics::sim::{Controls, Sim};

/// Animation inputs for one frame, all fractions or -1..1 demands.
/// Gear and flaps are the actuated positions from the flight model,
/// so they move at cfg rates, not at the speed of the lever.
#[derive(Clone, Copy, Debug, Default)]
pub struct AnimState {
    /// 1 down and locked, 0 up.
    pub gear: f64,
    /// Flap travel fraction.
    pub flaps: f64,
    pub elevator: f64,
    pub aileron: f64,
    pub rudder: f64,
    pub spoilers: f64,
    /// Nose wheel steering demand.
    pub steering: f64,
}

impl AnimState {
    pub fn from_sim(sim: &Sim, controls: &Controls) -> Self {
        Self {
            gear: sim.state.gear_fraction,
            flaps: sim.state.flap_fraction,
            elevator: controls.elevator,
            aileron: controls.aileron,
            rudder: controls.rudder,
            spoilers: controls.spoilers,
            steering: controls.steering,
        }
    }
}

/// Manual control state behind a joystick: axes pass through the
/// mapping, gear and flaps move on button edges so holding a button
/// does not cycle them.
#[derive(Clone, Debug)]
pub struct ManualControls {
    pub gear_down: bool,
    /// Index into flap_detents.
    pub flap_index: usize,
    pub flap_detents: Vec<f64>,
    prev_buttons: Vec<bool>,
}

impl ManualControls {
    pub fn new(aircraft: &Aircraft) -> Self {
        let mut detents: Vec<f64> = aircraft
            .flaps
            .first()
            .map(|f| f.positions.iter().map(|p| p.0).collect())
            .unwrap_or_default();
        detents.retain(|d| (0.0..=1.0).contains(d));
        detents.sort_by(f64::total_cmp);
        detents.dedup();
        if detents.len() < 2 {
            detents = vec![0.0, 0.375, 0.625, 1.0];
        }
        Self {
            gear_down: true,
            flap_index: 0,
            flap_detents: detents,
            prev_buttons: Vec::new(),
        }
    }

    fn pressed(&self, state: &JoystickState, button: Option<usize>) -> bool {
        let Some(i) = button else { return false };
        state.buttons.get(i).copied().unwrap_or(false)
            && !self.prev_buttons.get(i).copied().unwrap_or(false)
    }

    pub fn apply(&mut self, state: &JoystickState, mapping: &JoystickMapping) -> Controls {
        if self.pressed(state, mapping.gear_button) {
            self.gear_down = !self.gear_down;
        }
        if self.pressed(state, mapping.flap_down_button) {
            self.flap_index = (self.flap_index + 1).min(self.flap_detents.len() - 1);
        }
        if self.pressed(state, mapping.flap_up_button) {
            self.flap_index = self.flap_index.saturating_sub(1);
        }
        self.prev_buttons = state.buttons.clone();
        let base = Controls {
            flaps: self.flap_detents[self.flap_index],
            gear_down: self.gear_down,
            ..Controls::default()
        };
        state.controls(mapping, &base)
    }
}

pub enum Mode {
    Scripted(TakeoffPilot),
    Manual(ManualControls),
}

pub struct FlightSession {
    pub sim: Sim,
    pub controls: Controls,
    pub anim: AnimState,
    pub mode: Mode,
    /// Model origin relative to the CG, body forward/right/down
    /// metres. Defaults to the datum offset from the cfg CG position.
    pub model_offset: PhysVec3,
}

impl FlightSession {
    pub fn new(aircraft: Aircraft, mass_kg: f64, heading_rad: f64, mode: Mode) -> Self {
        let cg = aircraft.cg_position_m;
        let model_offset = PhysVec3::new(-cg.x, -cg.y, cg.z);
        let sim = Sim::parked(aircraft, mass_kg, 0.0, heading_rad);
        let controls = Controls::default();
        let anim = AnimState::from_sim(&sim, &controls);
        Self {
            sim,
            controls,
            anim,
            mode,
            model_offset,
        }
    }

    /// Advance one rendered frame. Joystick state is only read in
    /// manual mode; scripted mode ignores it so a plugged in stick
    /// cannot disturb a repeatable takeoff.
    pub fn step(&mut self, dt: f64, joystick: Option<(&JoystickState, &JoystickMapping)>) {
        self.controls = match &mut self.mode {
            Mode::Scripted(pilot) => pilot.controls(&self.sim),
            Mode::Manual(manual) => match joystick {
                Some((state, mapping)) => manual.apply(state, mapping),
                // No stick connected: parking brake on, idle thrust
                // alone would creep the aircraft forward.
                None => Controls {
                    flaps: manual.flap_detents[manual.flap_index],
                    gear_down: manual.gear_down,
                    parking_brake: true,
                    ..Controls::default()
                },
            },
        };
        self.sim
            .step(&self.controls, dt.clamp(0.0, 0.25), PhysVec3::ZERO, 0.0);
        self.anim = AnimState::from_sim(&self.sim, &self.controls);
    }

    /// Advance a whole rendered frame in fixed 60 Hz control steps,
    /// so pilot and joystick response do not depend on render rate
    /// or time scale.
    pub fn advance(&mut self, frame_dt: f64, joystick: Option<(&JoystickState, &JoystickMapping)>) {
        let mut remaining = frame_dt;
        while remaining > 0.0 {
            let dt = remaining.min(1.0 / 60.0);
            self.step(dt, joystick);
            remaining -= dt;
        }
    }

    pub fn render_transform(&self) -> Affine3A {
        render_transform(&self.sim, self.model_offset)
    }
}

fn ned_to_render(v: PhysVec3) -> Vec3 {
    Vec3::new(v.y as f32, -v.z as f32, -v.x as f32)
}

/// Aircraft instance transform for the renderer. Model axes in body
/// frame: +X is the left wing, +Y up, +Z nose.
pub fn render_transform(sim: &Sim, model_offset: PhysVec3) -> Affine3A {
    let attitude = sim.state.attitude;
    let body_axes = [
        PhysVec3::new(0.0, -1.0, 0.0),
        PhysVec3::new(0.0, 0.0, -1.0),
        PhysVec3::new(1.0, 0.0, 0.0),
    ];
    let cols = body_axes.map(|axis| ned_to_render(attitude.rotate(axis)));
    let rotation = Mat3::from_cols(cols[0], cols[1], cols[2]);
    let origin_ned = sim.state.pos + attitude.rotate(model_offset);
    Affine3A::from_mat3_translation(rotation, ned_to_render(origin_ned))
}

/// Heading frame vectors in render space, for a chase camera that
/// keeps the horizon level while the aircraft pitches and rolls.
pub fn heading_frame(sim: &Sim) -> (Vec3, Vec3) {
    let heading = sim.state.attitude.heading_pitch_roll().0;
    let forward = Vec3::new(heading.sin() as f32, 0.0, -heading.cos() as f32);
    let right = Vec3::new(heading.cos() as f32, 0.0, heading.sin() as f32);
    (forward, right)
}

pub fn render_position(sim: &Sim) -> Vec3 {
    ned_to_render(sim.state.pos)
}
