use std::ops::{Add, Mul, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub const ZERO: Self = Self::new(0.0, 0.0, 0.0);
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }
    pub fn dot(self, o: Self) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    pub fn cross(self, o: Self) -> Self {
        Self::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
    pub fn length(self) -> f64 {
        self.dot(self).sqrt()
    }
    pub fn scale(self, s: f64) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }
}

impl Add for Vec3 {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}
impl Sub for Vec3 {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}
impl Mul<f64> for Vec3 {
    type Output = Self;
    fn mul(self, s: f64) -> Self {
        self.scale(s)
    }
}

/// Rotation from body frame (forward, right, down) to world NED
/// (north, east, down). Both right handed, aerospace convention, so
/// positive pitch rate is nose up, positive roll rate is right wing down.
#[derive(Clone, Copy, Debug)]
pub struct Quat {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Quat {
    pub const IDENTITY: Self = Self {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    /// Heading clockwise from north, pitch nose up, roll right wing down.
    pub fn from_heading_pitch_roll(heading: f64, pitch: f64, roll: f64) -> Self {
        let qz = Self::axis_angle(Vec3::new(0.0, 0.0, 1.0), heading);
        let qy = Self::axis_angle(Vec3::new(0.0, 1.0, 0.0), -pitch);
        let qx = Self::axis_angle(Vec3::new(1.0, 0.0, 0.0), roll);
        qz.compose(qy).compose(qx).normalized()
    }

    pub fn axis_angle(axis: Vec3, angle: f64) -> Self {
        let s = (angle * 0.5).sin();
        Self {
            w: (angle * 0.5).cos(),
            x: axis.x * s,
            y: axis.y * s,
            z: axis.z * s,
        }
    }

    pub fn compose(self, o: Self) -> Self {
        Self {
            w: self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
            x: self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            y: self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            z: self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
        }
    }

    pub fn conjugate(self) -> Self {
        Self {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    pub fn normalized(self) -> Self {
        let n = (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt();
        if n < 1e-12 {
            return Self::IDENTITY;
        }
        Self {
            w: self.w / n,
            x: self.x / n,
            y: self.y / n,
            z: self.z / n,
        }
    }

    pub fn rotate(self, v: Vec3) -> Vec3 {
        let qv = Vec3::new(self.x, self.y, self.z);
        v + qv.cross(qv.cross(v) + v.scale(self.w)).scale(2.0)
    }

    pub fn inverse_rotate(self, v: Vec3) -> Vec3 {
        self.conjugate().rotate(v)
    }

    /// Integrate body angular velocity (rad/s, body frame) for dt seconds.
    pub fn integrate(self, omega_body: Vec3, dt: f64) -> Self {
        let wq = Self {
            w: 0.0,
            x: omega_body.x,
            y: omega_body.y,
            z: omega_body.z,
        };
        let dq = self.compose(wq);
        Self {
            w: self.w + 0.5 * dt * dq.w,
            x: self.x + 0.5 * dt * dq.x,
            y: self.y + 0.5 * dt * dq.y,
            z: self.z + 0.5 * dt * dq.z,
        }
        .normalized()
    }

    pub fn heading_pitch_roll(self) -> (f64, f64, f64) {
        // Forward axis in NED.
        let f = self.rotate(Vec3::new(1.0, 0.0, 0.0));
        let heading = f.y.atan2(f.x);
        let pitch = (-f.z).asin().clamp(-1.0, 1.0);
        // Right axis in NED, roll from its down component once heading removed.
        let r = self.rotate(Vec3::new(0.0, 1.0, 0.0));
        let roll = r.z.atan2(r.x * -heading.sin() + r.y * heading.cos());
        (heading, pitch, roll)
    }
}
