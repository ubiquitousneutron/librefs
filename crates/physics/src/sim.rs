//! Rigid body flight dynamics: aerodynamics from the cfg lift table and
//! drag polar, stability derivatives, engine spool, spring gear with
//! tire friction. World frame NED metres, body frame forward/right/down.

use crate::aircraft::Aircraft;
use crate::math::{Quat, Vec3};

pub const G: f64 = 9.806_65;

#[derive(Clone, Copy, Debug)]
pub struct Controls {
    /// -1 full forward stick, +1 full pull.
    pub elevator: f64,
    /// -1 roll left, +1 roll right.
    pub aileron: f64,
    /// -1 yaw left, +1 yaw right.
    pub rudder: f64,
    /// 0 idle, 1 takeoff thrust.
    pub throttle: f64,
    /// 0 up, 1 full travel. Mapped through cfg detent scalars.
    pub flaps: f64,
    pub gear_down: bool,
    /// 0 released, 1 full brake.
    pub brakes: f64,
    pub parking_brake: bool,
    /// -1..1 nose wheel steering demand.
    pub steering: f64,
    pub spoilers: f64,
}

impl Default for Controls {
    fn default() -> Self {
        Self {
            elevator: 0.0,
            aileron: 0.0,
            rudder: 0.0,
            throttle: 0.0,
            flaps: 0.0,
            gear_down: true,
            brakes: 0.0,
            parking_brake: false,
            steering: 0.0,
            spoilers: 0.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct State {
    /// NED metres. Altitude is -pos.z.
    pub pos: Vec3,
    /// NED m/s.
    pub vel: Vec3,
    pub attitude: Quat,
    /// Body rad/s: roll right, pitch up, yaw right.
    pub omega: Vec3,
    pub mass_kg: f64,
    pub fuel_kg: f64,
    /// Engine spool 0..1, one value for all engines.
    pub spool: f64,
    pub flap_fraction: f64,
    pub gear_fraction: f64,
    pub time_s: f64,
    // Derived each step, for instruments and logs.
    pub ias_ms: f64,
    pub alpha_rad: f64,
    pub beta_rad: f64,
    pub gear_load_n: f64,
    pub thrust_n: f64,
    pub on_ground: bool,
}

pub fn isa_density(altitude_m: f64) -> f64 {
    1.225 * (-altitude_m.max(0.0) / 8500.0).exp()
}

pub struct Sim {
    pub aircraft: Aircraft,
    pub state: State,
    gear_stiffness: Vec<f64>,
    gear_damping: Vec<f64>,
}

impl Sim {
    /// Spawn parked on flat ground at the given elevation, heading rad.
    pub fn parked(aircraft: Aircraft, mass_kg: f64, ground_elev_m: f64, heading: f64) -> Self {
        let shares = aircraft.gear_load_shares();
        let mut stiffness = Vec::new();
        let mut damping = Vec::new();
        for (point, share) in aircraft.gear_points().zip(shares.iter()) {
            let k = share * mass_kg * G / point.static_compression_m;
            stiffness.push(k);
            let zeta = point.damping_ratio.clamp(0.15, 0.7);
            damping.push(2.0 * zeta * (k * share * mass_kg).sqrt());
        }
        // CG height so the lowest gear patch rests compressed by its
        // static compression.
        let mut cg_height: f64 = 2.0;
        for point in aircraft.gear_points() {
            cg_height = cg_height.max(point.pos.z - point.static_compression_m * 0.85);
        }
        let state = State {
            pos: Vec3::new(0.0, 0.0, -(ground_elev_m + cg_height)),
            vel: Vec3::ZERO,
            attitude: Quat::from_heading_pitch_roll(heading, 0.0, 0.0),
            omega: Vec3::ZERO,
            mass_kg,
            fuel_kg: (mass_kg - aircraft.empty_mass_kg).max(0.0),
            spool: 0.0,
            flap_fraction: 0.0,
            gear_fraction: 1.0,
            time_s: 0.0,
            ias_ms: 0.0,
            alpha_rad: 0.0,
            beta_rad: 0.0,
            gear_load_n: 0.0,
            thrust_n: 0.0,
            on_ground: true,
        };
        Sim {
            aircraft,
            state,
            gear_stiffness: stiffness,
            gear_damping: damping,
        }
    }

    pub fn altitude_m(&self) -> f64 {
        -self.state.pos.z
    }

    pub fn vertical_speed_ms(&self) -> f64 {
        -self.state.vel.z
    }

    pub fn pitch_deg(&self) -> f64 {
        self.state.attitude.heading_pitch_roll().1.to_degrees()
    }

    /// Advance with internal substeps so gear springs stay stable.
    /// wind_ned is the wind velocity vector (where the air moves to).
    pub fn step(&mut self, controls: &Controls, dt: f64, wind_ned: Vec3, ground_elev_m: f64) {
        let sub = ((dt / (1.0 / 240.0)).ceil() as usize).clamp(1, 480);
        let h = dt / sub as f64;
        for _ in 0..sub {
            self.substep(controls, h, wind_ned, ground_elev_m);
        }
    }

    fn substep(&mut self, c: &Controls, dt: f64, wind_ned: Vec3, ground_elev_m: f64) {
        let ac = &self.aircraft;
        let st = &mut self.state;
        st.time_s += dt;

        // Actuators move at cfg rates, not instantly.
        let flap_time = ac
            .flaps
            .iter()
            .map(|f| f.extending_time_s)
            .fold(5.0, f64::max);
        st.flap_fraction +=
            (c.flaps.clamp(0.0, 1.0) - st.flap_fraction).clamp(-dt / flap_time, dt / flap_time);
        let gear_target = if c.gear_down { 1.0 } else { 0.0 };
        st.gear_fraction += (gear_target - st.gear_fraction).clamp(-dt / 8.0, dt / 8.0);

        // Engine spool lag, faster down than up.
        let tau = if c.throttle > st.spool { 3.5 } else { 1.8 };
        st.spool += (c.throttle.clamp(0.0, 1.0) - st.spool) * (dt / tau).min(1.0);

        let altitude = -st.pos.z;
        let rho = isa_density(altitude);
        let air_vel_ned = st.vel - wind_ned;
        let vel_body = st.attitude.inverse_rotate(air_vel_ned);
        let speed = vel_body.length();
        st.ias_ms = speed * (rho / 1.225).sqrt();
        let alpha = if speed > 1.0 {
            vel_body.z.atan2(vel_body.x.max(0.1))
        } else {
            0.0
        };
        let beta = if speed > 1.0 {
            vel_body.y.atan2(vel_body.x.max(0.1))
        } else {
            0.0
        };
        st.alpha_rad = alpha;
        st.beta_rad = beta;

        let q = 0.5 * rho * speed * speed;
        let s = ac.wing_area_m2;
        let chord = ac.mean_chord_m;
        let span = ac.wing_span_m;

        // Wing incidence: parked attitude already gives a few degrees.
        let alpha_wing = alpha + 0.035;
        let (flap_dcl, flap_dcd) = ac.flap_delta(st.flap_fraction);
        let height_agl = altitude - ground_elev_m;
        let ground_boost =
            1.0 + (ac.ground_effect_lift - 1.0) * (-height_agl.max(0.0) / (0.18 * span)).exp();
        let mut cl = (ac.cl_clean(alpha_wing) + flap_dcl) * ground_boost;
        cl += ac.lift_spoilers * c.spoilers.clamp(0.0, 1.0) * 0.4;

        let aspect = span * span / s;
        let k_induced = ac.induced_drag_scalar.sqrt() / (std::f64::consts::PI * aspect * 0.82);
        let cd = ac.cd0
            + k_induced * (cl - ac.cl_at_cd0).powi(2)
            + flap_dcd
            + ac.drag_gear * st.gear_fraction
            + ac.drag_spoilers * c.spoilers.clamp(0.0, 1.0);
        let cy = -0.85 * beta;

        // Lift perpendicular to airflow, drag along it, side force lateral.
        let lift = cl * q * s;
        let drag = cd * q * s;
        let side = cy * q * s;
        let mut force_body = Vec3::new(
            -drag * alpha.cos() + lift * alpha.sin(),
            side,
            -drag * alpha.sin() - lift * alpha.cos(),
        );

        // Thrust along body x, idle floor, density and speed lapse.
        let thrust = ac.engine_count as f64
            * ac.static_thrust_n
            * ac.thrust_scalar
            * (0.055 + 0.945 * st.spool.powf(1.6))
            * (rho / 1.225).powf(0.7)
            * (1.0 - speed / 700.0).max(0.55);
        st.thrust_n = thrust;
        force_body.x += thrust;

        // Fuel burn, rough TSFC. Mass follows fuel.
        let burn = thrust * 8.0e-6 * dt;
        st.fuel_kg = (st.fuel_kg - burn).max(0.0);
        st.mass_kg = ac.empty_mass_kg + st.fuel_kg;

        // Moments. Derivatives are standard transport values scaled by
        // cfg effectiveness and stability scalars; the cfg legacy
        // moment coefficients use MSFS internal scaling that does not
        // transfer to a single rigid body.
        let p_hat = st.omega.x * span / (2.0 * speed.max(10.0));
        let q_hat = st.omega.y * chord / (2.0 * speed.max(10.0));
        let r_hat = st.omega.z * span / (2.0 * speed.max(10.0));
        let cm = ac.cm0 + ac.cm_flaps * st.flap_fraction
            - 0.55 * ac.pitch_stability.sqrt() * alpha_wing
            - 11.0 * q_hat
            + 0.55 * ac.elevator_effectiveness * c.elevator.clamp(-1.0, 1.0);
        let cl_moment = -0.075 * ac.roll_stability * beta - 0.45 * p_hat
            + 0.10 * r_hat
            + 0.085 * ac.aileron_effectiveness * c.aileron.clamp(-1.0, 1.0);
        let cn = 0.13 * ac.yaw_stability * beta - 0.28 * r_hat - 0.03 * p_hat
            + 0.055 * ac.rudder_effectiveness.max(0.35) * c.rudder.clamp(-1.0, 1.0);
        let mut moment_body = Vec3::new(
            cl_moment * q * s * span,
            cm * q * s * chord,
            cn * q * s * span,
        );

        // Ground contact: spring damper normal, tire friction in the
        // wheel frame. Nose gear steers, mains do not.
        let ground_z = -ground_elev_m;
        let mut total_load = 0.0;
        let gear_index: Vec<usize> = ac
            .contacts
            .iter()
            .enumerate()
            .filter(|(_, p)| p.class == 1)
            .map(|(i, _)| i)
            .collect();
        for (gi, &ci) in gear_index.iter().enumerate() {
            if st.gear_fraction < 0.92 {
                continue;
            }
            let point = &ac.contacts[ci];
            let world = st.pos + st.attitude.rotate(point.pos);
            let penetration = world.z - ground_z;
            if penetration <= 0.0 {
                continue;
            }
            let point_vel_ned = st.vel + st.attitude.rotate(st.omega.cross(point.pos));
            let k = self.gear_stiffness.get(gi).copied().unwrap_or(5e5);
            let damp = self.gear_damping.get(gi).copied().unwrap_or(2e4);
            let normal = (k * penetration + damp * point_vel_ned.z).max(0.0);
            total_load += normal;

            let steer = if point.steer_deg > 1.0 && point.steer_deg < 179.0 {
                c.steering.clamp(-1.0, 1.0)
                    * point.steer_deg.to_radians().min(1.2)
                    * (1.0 - (speed / 45.0).min(0.85))
            } else {
                0.0
            };
            let vel_b = st.attitude.inverse_rotate(point_vel_ned);
            let (sin_s, cos_s) = steer.sin_cos();
            let v_long = vel_b.x * cos_s + vel_b.y * sin_s;
            let v_lat = -vel_b.x * sin_s + vel_b.y * cos_s;
            let brake_mu = if c.parking_brake {
                0.5
            } else {
                0.02 + 0.43 * c.brakes.clamp(0.0, 1.0)
            };
            let mu_long = if point.brake { brake_mu } else { 0.02 };
            let f_long = -mu_long * normal * (v_long / 0.6).tanh();
            let f_lat = -0.65 * normal * (v_lat / 0.35).tanh();
            let friction_body = Vec3::new(
                f_long * cos_s - f_lat * sin_s,
                f_long * sin_s + f_lat * cos_s,
                0.0,
            );
            let normal_body = st.attitude.inverse_rotate(Vec3::new(0.0, 0.0, -normal));
            let f = friction_body + normal_body;
            force_body = force_body + f;
            moment_body = moment_body + point.pos.cross(f);
        }
        // Scrape points: stiff, high friction, only when the airframe
        // actually touches. Keeps a gear-up landing from tunnelling.
        for point in ac.contacts.iter().filter(|p| p.class == 2) {
            let world = st.pos + st.attitude.rotate(point.pos);
            let penetration = world.z - ground_z;
            if penetration <= 0.0 {
                continue;
            }
            let point_vel_ned = st.vel + st.attitude.rotate(st.omega.cross(point.pos));
            let normal = (2.5e6 * penetration + 6e4 * point_vel_ned.z).max(0.0);
            total_load += normal;
            let vel_b = st.attitude.inverse_rotate(point_vel_ned);
            let f = Vec3::new(
                -0.45 * normal * (vel_b.x / 1.0).tanh(),
                -0.45 * normal * (vel_b.y / 1.0).tanh(),
                0.0,
            ) + st.attitude.inverse_rotate(Vec3::new(0.0, 0.0, -normal));
            force_body = force_body + f;
            moment_body = moment_body + point.pos.cross(f);
        }
        st.gear_load_n = total_load;
        st.on_ground = total_load > 0.02 * st.mass_kg * G;

        // Integrate. Gravity in NED, aero and contact in body.
        let accel_ned =
            st.attitude.rotate(force_body).scale(1.0 / st.mass_kg) + Vec3::new(0.0, 0.0, G);
        st.vel = st.vel + accel_ned.scale(dt);
        st.pos = st.pos + st.vel.scale(dt);

        let inertia = ac.inertia;
        let gyro = st.omega.cross(Vec3::new(
            inertia.x * st.omega.x,
            inertia.y * st.omega.y,
            inertia.z * st.omega.z,
        ));
        let omega_dot = Vec3::new(
            (moment_body.x - gyro.x) / inertia.x,
            (moment_body.y - gyro.y) / inertia.y,
            (moment_body.z - gyro.z) / inertia.z,
        );
        st.omega = st.omega + omega_dot.scale(dt);
        st.attitude = st.attitude.integrate(st.omega, dt);
    }
}
