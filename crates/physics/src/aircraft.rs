//! Flight model parameters read from MSFS flight_model.cfg + engines.cfg.
//! Everything is converted to SI at parse time. Body frame is forward,
//! right, down, origin at the empty weight CG.

use crate::cfg::{interp, Cfg};
use crate::math::Vec3;

pub const FT: f64 = 0.3048;
pub const LB: f64 = 0.453_592_37;
pub const LBF: f64 = 4.448_221_615;
/// slug ft^2 to kg m^2
pub const SLUG_FT2: f64 = 1.355_817_95;

#[derive(Clone, Debug)]
pub struct ContactPoint {
    /// 1 = gear wheel, 2 = scrape point in MSFS class numbering.
    pub class: i32,
    /// Body frame metres relative to CG, tire contact patch for gear.
    pub pos: Vec3,
    pub brake: bool,
    pub wheel_radius_m: f64,
    /// Max steer angle, degrees. 180 means castoring.
    pub steer_deg: f64,
    pub static_compression_m: f64,
    pub damping_ratio: f64,
}

#[derive(Clone, Debug)]
pub struct FlapSystem {
    pub extending_time_s: f64,
    /// (fraction of full travel, lift scalar, drag scalar)
    pub positions: Vec<(f64, f64, f64)>,
    pub lift_scalar: f64,
    pub drag_scalar: f64,
}

impl FlapSystem {
    pub fn scalars(&self, fraction: f64) -> (f64, f64) {
        let lift: Vec<(f64, f64)> = self.positions.iter().map(|p| (p.0, p.1)).collect();
        let drag: Vec<(f64, f64)> = self.positions.iter().map(|p| (p.0, p.2)).collect();
        (
            interp(&lift, fraction) * self.lift_scalar,
            interp(&drag, fraction) * self.drag_scalar,
        )
    }
}

#[derive(Clone, Debug)]
pub struct Aircraft {
    pub empty_mass_kg: f64,
    pub max_mass_kg: f64,
    /// Roll, pitch, yaw inertia, kg m^2.
    pub inertia: Vec3,
    pub wing_area_m2: f64,
    pub wing_span_m: f64,
    pub mean_chord_m: f64,
    pub lift_table: Vec<(f64, f64)>,
    pub ground_effect_lift: f64,
    pub cd0: f64,
    pub cl_at_cd0: f64,
    pub drag_gear: f64,
    pub drag_flaps: f64,
    pub drag_spoilers: f64,
    pub lift_spoilers: f64,
    pub cm0: f64,
    pub cm_flaps: f64,
    pub elevator_effectiveness: f64,
    pub aileron_effectiveness: f64,
    pub rudder_effectiveness: f64,
    pub pitch_stability: f64,
    pub roll_stability: f64,
    pub yaw_stability: f64,
    pub induced_drag_scalar: f64,
    pub contacts: Vec<ContactPoint>,
    pub flaps: Vec<FlapSystem>,
    pub engine_count: usize,
    pub static_thrust_n: f64,
    pub thrust_scalar: f64,
    pub rotation_speed_kt: f64,
    /// Empty CG relative to the cfg datum, metres: longitudinal
    /// forward, lateral right, vertical up. The visual model origin
    /// sits at the datum, so the renderer offsets by the negation.
    pub cg_position_m: Vec3,
}

impl Aircraft {
    pub fn from_cfg(flight_model: &Cfg, engines: &Cfg) -> Self {
        let fm = flight_model;
        let cg_ft = fm.list("WEIGHT_AND_BALANCE", "empty_weight_CG_position");
        let cg_long = cg_ft.first().copied().unwrap_or(0.0);

        let mut contacts = Vec::new();
        for key in fm.keys("CONTACT_POINTS") {
            if !key.starts_with("point.") {
                continue;
            }
            let v = fm.list("CONTACT_POINTS", &key);
            if v.len() < 11 {
                continue;
            }
            // class, longitudinal, lateral, vertical (ft, vertical up
            // positive), impact speed, brake, wheel radius, steer deg,
            // static compression, max/static ratio, damping ratio, ...
            contacts.push(ContactPoint {
                class: v[0] as i32,
                pos: Vec3::new((v[1] - cg_long) * FT, v[2] * FT, -v[3] * FT),
                brake: v[5] > 0.5,
                wheel_radius_m: v[6] * FT,
                steer_deg: v[7],
                static_compression_m: (v[8] * FT).max(0.02),
                damping_ratio: v[10],
            });
        }

        let mut flaps = Vec::new();
        for section in fm.section_names() {
            if !section.starts_with("FLAPS.") {
                continue;
            }
            let mut raw = Vec::new();
            for key in fm.keys(section) {
                if key.starts_with("flaps-position.") {
                    let v = fm.list(section, &key);
                    if v.len() >= 4 {
                        // degrees, speed limit, drag scalar, lift scalar
                        raw.push((v[0], v[3], v[2]));
                    }
                }
            }
            if raw.len() < 2 {
                continue;
            }
            raw.sort_by(|a, b| a.0.total_cmp(&b.0));
            let max_deg = raw.last().map(|p| p.0).unwrap_or(1.0).max(1.0);
            flaps.push(FlapSystem {
                extending_time_s: fm.f64(section, "extending-time", 10.0).max(0.5),
                positions: raw.iter().map(|p| (p.0 / max_deg, p.1, p.2)).collect(),
                lift_scalar: fm.f64(section, "lift_scalar", 1.0),
                drag_scalar: fm.f64(section, "drag_scalar", 1.0),
            });
        }

        let engine_count = engines
            .keys("GENERALENGINEDATA")
            .iter()
            .filter(|k| k.starts_with("engine."))
            .count()
            .max(1);

        let wing_area = fm.f64("AIRPLANE_GEOMETRY", "wing_area", 1000.0) * FT * FT;
        let wing_span = fm.f64("AIRPLANE_GEOMETRY", "wing_span", 100.0) * FT;
        let ge_table = fm.table("AERODYNAMICS", "lift_coef_ground_effect_mach_table");

        Aircraft {
            empty_mass_kg: fm.f64("WEIGHT_AND_BALANCE", "empty_weight", 100_000.0) * LB,
            max_mass_kg: fm.f64("WEIGHT_AND_BALANCE", "max_gross_weight", 150_000.0) * LB,
            inertia: Vec3::new(
                fm.f64("WEIGHT_AND_BALANCE", "empty_weight_roll_MOI", 1e6) * SLUG_FT2,
                fm.f64("WEIGHT_AND_BALANCE", "empty_weight_pitch_MOI", 2e6) * SLUG_FT2,
                fm.f64("WEIGHT_AND_BALANCE", "empty_weight_yaw_MOI", 3e6) * SLUG_FT2,
            ),
            wing_area_m2: wing_area,
            wing_span_m: wing_span,
            mean_chord_m: {
                // MAC from root chord and taper implied by area/span.
                let root = fm.f64("AIRPLANE_GEOMETRY", "wing_root_chord", 0.0) * FT;
                if root > 0.5 {
                    let tip = (2.0 * wing_area / wing_span.max(1.0) - root).max(0.1);
                    let lambda = tip / root;
                    (2.0 / 3.0) * root * (1.0 + lambda + lambda * lambda) / (1.0 + lambda)
                } else {
                    wing_area / wing_span.max(1.0)
                }
            },
            lift_table: fm.table("AERODYNAMICS", "lift_coef_aoa_table"),
            ground_effect_lift: interp(&ge_table, 0.2).max(1.0),
            cd0: fm.f64("AERODYNAMICS", "drag_coef_zero_lift", 0.02),
            cl_at_cd0: fm.f64("AERODYNAMICS", "lift_coef_at_drag_zero", 0.15),
            drag_gear: fm.f64("AERODYNAMICS", "drag_coef_gear", 0.02),
            drag_flaps: fm.f64("AERODYNAMICS", "drag_coef_flaps", 0.05),
            drag_spoilers: fm.f64("AERODYNAMICS", "drag_coef_spoilers", 0.04),
            lift_spoilers: fm.f64("AERODYNAMICS", "lift_coef_spoilers", -0.3),
            cm0: fm.f64("AERODYNAMICS", "pitch_moment_aoa_0", -0.05),
            cm_flaps: fm.f64("AERODYNAMICS", "pitch_moment_flaps", -0.05),
            elevator_effectiveness: fm.f64("FLIGHT_TUNING", "elevator_effectiveness", 1.0),
            aileron_effectiveness: fm.f64("FLIGHT_TUNING", "aileron_effectiveness", 1.0),
            rudder_effectiveness: fm.f64("FLIGHT_TUNING", "rudder_effectiveness", 1.0),
            pitch_stability: fm.f64("FLIGHT_TUNING", "pitch_stability", 1.0),
            roll_stability: fm.f64("FLIGHT_TUNING", "roll_stability", 1.0),
            yaw_stability: fm.f64("FLIGHT_TUNING", "yaw_stability", 1.0),
            induced_drag_scalar: fm.f64("FLIGHT_TUNING", "induced_drag_scalar", 1.0),
            contacts,
            flaps,
            engine_count,
            static_thrust_n: engines.f64("TURBINEENGINEDATA", "static_thrust", 20_000.0) * LBF,
            thrust_scalar: engines.f64("JET_ENGINE", "thrust_scalar", 1.0),
            rotation_speed_kt: fm.f64("REFERENCE SPEEDS", "rotation_speed_min", 120.0),
            cg_position_m: Vec3::new(
                cg_long * FT,
                cg_ft.get(1).copied().unwrap_or(0.0) * FT,
                cg_ft.get(2).copied().unwrap_or(0.0) * FT,
            ),
        }
    }

    pub fn gear_points(&self) -> impl Iterator<Item = &ContactPoint> {
        self.contacts.iter().filter(|c| c.class == 1)
    }

    /// Static load share per gear point at rest on flat ground, solved
    /// from force and pitch/roll moment balance. Order matches
    /// gear_points(). Falls back to equal shares for odd layouts.
    pub fn gear_load_shares(&self) -> Vec<f64> {
        let pts: Vec<&ContactPoint> = self.gear_points().collect();
        let n = pts.len();
        if n == 0 {
            return Vec::new();
        }
        if n != 3 {
            return vec![1.0 / n as f64; n];
        }
        // Solve sum s = 1, sum s*x = 0, sum s*y = 0 (CG at origin).
        let (a, b, c) = (pts[0].pos, pts[1].pos, pts[2].pos);
        let det = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
        if det.abs() < 1e-6 {
            return vec![1.0 / 3.0; 3];
        }
        let sb = ((-a.x) * (c.y - a.y) - (c.x - a.x) * (-a.y)) / det;
        let sc = ((b.x - a.x) * (-a.y) - (-a.x) * (b.y - a.y)) / det;
        let sa = 1.0 - sb - sc;
        vec![sa.max(0.0), sb.max(0.0), sc.max(0.0)]
    }

    /// Clean CL at angle of attack (radians) from the cfg table. The
    /// table already contains the stall break.
    pub fn cl_clean(&self, alpha: f64) -> f64 {
        if self.lift_table.is_empty() {
            return (5.0 * alpha).clamp(-1.2, 1.6);
        }
        interp(&self.lift_table, alpha)
    }

    /// Flap delta CL / CD at a travel fraction. MSFS ponderates the
    /// global coefficients by per-position scalars in a way tuned for
    /// its multi-surface model; taken literally on a single lifting
    /// surface they overshoot several times over, so the increments
    /// are scaled to single-surface values here. Direction and the
    /// shape across detents come from the cfg.
    pub fn flap_delta(&self, fraction: f64) -> (f64, f64) {
        let mut dcl = 0.0;
        let mut dcd = 0.0;
        for f in &self.flaps {
            let (lift, drag) = f.scalars(fraction);
            dcl += 0.45 * lift * fraction.sqrt();
            dcd += 0.35 * self.drag_flaps * drag;
        }
        (dcl.min(0.9), dcd)
    }
}
