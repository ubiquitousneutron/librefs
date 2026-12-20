//! World rendering for librefs: CDLOD terrain (terra), volumetric clouds
//! (bevy-volumetric-clouds), atmosphere LUTs (horizon), FFT ocean
//! (wgpu-ocean) and meshlets (nanite-at-home). Donor trees are vendored
//! under vendor/ with licences; this crate is the port that runs today,
//! on CPU, with the same math the GPU passes will use in the kajiya graph.

pub mod atmosphere;
pub mod clouds;
pub mod dem;
pub mod meshlet;
pub mod ocean;
pub mod render;
pub mod terrain;

use std::ops::{Add, Mul, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    pub const ZERO: Self = Self::new(0.0, 0.0, 0.0);
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }
    pub fn dot(self, o: Self) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    pub fn cross(self, o: Self) -> Self {
        Self::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
    pub fn len(self) -> f32 {
        self.dot(self).sqrt()
    }
    pub fn norm(self) -> Self {
        let l = self.len().max(1e-9);
        self * (1.0 / l)
    }
    pub fn clamp01(self) -> Self {
        Self::new(
            self.x.clamp(0.0, 1.0),
            self.y.clamp(0.0, 1.0),
            self.z.clamp(0.0, 1.0),
        )
    }
    pub fn exp(self) -> Self {
        Self::new(self.x.exp(), self.y.exp(), self.z.exp())
    }
    pub fn mix(self, o: Self, t: f32) -> Self {
        self + (o - self) * t
    }
    pub fn max_c(self) -> f32 {
        self.x.max(self.y).max(self.z)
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
impl Mul<f32> for Vec3 {
    type Output = Self;
    fn mul(self, s: f32) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }
}
impl Mul<Vec3> for Vec3 {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        Self::new(self.x * o.x, self.y * o.y, self.z * o.z)
    }
}

pub fn clamp(v: f32, a: f32, b: f32) -> f32 {
    v.clamp(a, b)
}
pub fn mix(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}
pub fn smoothstep(a: f32, b: f32, v: f32) -> f32 {
    let t = clamp((v - a) / (b - a), 0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}
pub fn linearstep(a: f32, b: f32, v: f32) -> f32 {
    clamp((v - a) / (b - a), 0.0, 1.0)
}
pub fn remap(v: f32, a: f32, b: f32) -> f32 {
    (v - a) / (b - a)
}

/// Hash without sine (Dave Hoskins), as in the donor common.wgsl.
pub fn hash13(p: Vec3) -> f32 {
    // donor hash13 uses 1031.1031, value_hash uses 0.1031; they differ
    let mut p = Vec3::new(
        (p.x * 1031.1031).fract(),
        (p.y * 1031.1031).fract(),
        (p.z * 1031.1031).fract(),
    );
    let d = p.dot(Vec3::new(p.y, p.z, p.x) + Vec3::new(19.19, 19.19, 19.19));
    p = p + Vec3::new(d, d, d);
    ((p.x + p.y) * p.z).fract()
}

fn value_hash(p: Vec3) -> f32 {
    let mut p = Vec3::new(
        (p.x * 0.1031).fract(),
        (p.y * 0.1031).fract(),
        (p.z * 0.1031).fract(),
    );
    let d = p.dot(Vec3::new(p.y, p.z, p.x) + Vec3::new(19.19, 19.19, 19.19));
    p = p + Vec3::new(d, d, d);
    ((p.x + p.y) * p.z).fract()
}

/// Tileable value noise, ported from bevy-volumetric-clouds common.wgsl.
pub fn hash_based_noise(x: Vec3, tile: f32) -> f32 {
    let p = Vec3::new(x.x.floor(), x.y.floor(), x.z.floor());
    let f0 = Vec3::new(x.x.fract(), x.y.fract(), x.z.fract());
    let f = Vec3::new(
        f0.x * f0.x * (3.0 - 2.0 * f0.x),
        f0.y * f0.y * (3.0 - 2.0 * f0.y),
        f0.z * f0.z * (3.0 - 2.0 * f0.z),
    );
    let at = |dx: f32, dy: f32, dz: f32| {
        value_hash(Vec3::new(
            (p.x + dx).rem_euclid(tile),
            (p.y + dy).rem_euclid(tile),
            (p.z + dz).rem_euclid(tile),
        ))
    };
    mix(
        mix(
            mix(at(0., 0., 0.), at(1., 0., 0.), f.x),
            mix(at(0., 1., 0.), at(1., 1., 0.), f.x),
            f.y,
        ),
        mix(
            mix(at(0., 0., 1.), at(1., 0., 1.), f.x),
            mix(at(0., 1., 1.), at(1., 1., 1.), f.x),
            f.y,
        ),
        f.z,
    )
}

pub fn voronoi(x: Vec3, tile: f32) -> f32 {
    let p = Vec3::new(x.x.floor(), x.y.floor(), x.z.floor());
    let f = Vec3::new(x.x.fract(), x.y.fract(), x.z.fract());
    let mut res = 100.0f32;
    for k in -1..=1 {
        for j in -1..=1 {
            for i in -1..=1 {
                let b = Vec3::new(i as f32, j as f32, k as f32);
                let c = Vec3::new(
                    (p.x + b.x).rem_euclid(tile),
                    (p.y + b.y).rem_euclid(tile),
                    (p.z + b.z).rem_euclid(tile),
                );
                // donor uses a scalar hash offset on all axes
                let h = hash13(c);
                let r = b - f + Vec3::new(h, h, h);
                res = res.min(r.dot(r));
            }
        }
    }
    1.0 - res
}

pub fn tileable_voronoi(p: Vec3, octaves: u32, freq0: f32) -> f32 {
    let (mut freq, mut amp, mut noise, mut w) = (freq0, 1.0f32, 0.0f32, 0.0f32);
    for _ in 0..octaves {
        noise += amp * voronoi(p * freq, freq);
        freq *= 2.0;
        w += amp;
        amp *= 0.5;
    }
    noise / w
}

pub fn tileable_perlin_fbm(p: Vec3, octaves: u32, freq0: f32) -> f32 {
    let (mut freq, mut amp, mut noise, mut w) = (freq0, 1.0f32, 0.0f32, 0.0f32);
    for _ in 0..octaves {
        noise += amp * hash_based_noise(p * freq, freq);
        freq *= 2.0;
        w += amp;
        amp *= 0.5;
    }
    noise / w
}

/// Non-tileable fbm for terrain and weather fields.
fn noise2(x: f32, z: f32) -> f32 {
    let (ix, iz) = (x.floor(), z.floor());
    let (fx, fz) = (x - ix, z - iz);
    let (ux, uz) = (fx * fx * (3.0 - 2.0 * fx), fz * fz * (3.0 - 2.0 * fz));
    let h = |dx: f32, dz: f32| hash13(Vec3::new(ix + dx, 17.0, iz + dz));
    mix(
        mix(h(0.0, 0.0), h(1.0, 0.0), ux),
        mix(h(0.0, 1.0), h(1.0, 1.0), ux),
        uz,
    )
}

pub fn fbm2(x: f32, z: f32, octaves: u32) -> f32 {
    let (mut f, mut a, mut s, mut w) = (1.0f32, 1.0f32, 0.0f32, 0.0f32);
    for _ in 0..octaves {
        s += a * noise2(x * f, z * f);
        w += a;
        a *= 0.5;
        f *= 2.03;
    }
    s / w
}

pub struct Image {
    pub w: usize,
    pub h: usize,
    pub px: Vec<Vec3>,
}

impl Image {
    pub fn new(w: usize, h: usize) -> Self {
        Self {
            w,
            h,
            px: vec![Vec3::ZERO; w * h],
        }
    }
    pub fn write_ppm(&self, path: &str) -> std::io::Result<()> {
        let mut out = format!("P6\n{} {}\n255\n", self.w, self.h).into_bytes();
        for p in &self.px {
            // ACES-ish filmic curve then sRGB gamma
            for c in [p.x, p.y, p.z] {
                let c = c.max(0.0);
                let filmic = (c * (2.51 * c + 0.03)) / (c * (2.43 * c + 0.59) + 0.14);
                out.push((filmic.clamp(0.0, 1.0).powf(1.0 / 2.2) * 255.0) as u8);
            }
        }
        std::fs::write(path, out)
    }
    pub fn stats(&self) -> (f32, f32, f32) {
        let mut mean = Vec3::ZERO;
        let mut black = 0usize;
        let mut peak = 0.0f32;
        for p in &self.px {
            mean = mean + *p;
            if p.max_c() < 0.01 {
                black += 1;
            }
            peak = peak.max(p.max_c());
        }
        let n = self.px.len() as f32;
        (
            (mean.x + mean.y + mean.z) / (3.0 * n),
            black as f32 / n,
            peak,
        )
    }
}
