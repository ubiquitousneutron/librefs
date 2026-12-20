//! FFT ocean after vmanucharyan/wgpu-ocean (WTFPL): JONSWAP spectrum with
//! directional spreading, time-dependent spectrum, inverse FFT cascades,
//! displacement, normals and Jacobian foam. Added per docs/ports.md:
//! shore foam from bathymetry depth, breaking foam, and water colour by
//! place and depth.

use crate::{clamp, mix, smoothstep, Vec3};

#[derive(Clone, Copy)]
pub struct SpectrumParams {
    pub size: usize,
    pub length_scale: f32,
    pub gravity: f32,
    pub depth: f32,
    pub scale: f32,
    pub wind_speed: f32,
    pub wind_direction_deg: f32,
    pub fetch: f32,
    pub spread_blend: f32,
    pub swell: f32,
    pub peak_enhancement: f32,
    pub short_waves_fade: f32,
    pub choppiness: f32,
}

impl Default for SpectrumParams {
    fn default() -> Self {
        // donor defaults, ocean_parameters.rs, with a usable wind
        Self {
            size: 256,
            length_scale: 150.0,
            gravity: 9.81,
            depth: 500.0,
            scale: 1.0,
            wind_speed: 14.0,
            wind_direction_deg: 200.0,
            fetch: 100_000.0,
            spread_blend: 1.0,
            swell: 0.7,
            peak_enhancement: 3.3,
            short_waves_fade: 0.01,
            choppiness: 1.2,
        }
    }
}

#[derive(Clone, Copy, Default)]
struct C {
    re: f32,
    im: f32,
}
impl C {
    fn mul(self, o: C) -> C {
        C {
            re: self.re * o.re - self.im * o.im,
            im: self.re * o.im + self.im * o.re,
        }
    }
    fn add(self, o: C) -> C {
        C {
            re: self.re + o.re,
            im: self.im + o.im,
        }
    }
    fn conj(self) -> C {
        C {
            re: self.re,
            im: -self.im,
        }
    }
}

fn fft1d(a: &mut [C], inverse: bool) {
    let n = a.len();
    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            a.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let ang = 2.0 * std::f32::consts::PI / len as f32 * if inverse { 1.0 } else { -1.0 };
        let wlen = C {
            re: ang.cos(),
            im: ang.sin(),
        };
        for i in (0..n).step_by(len) {
            let mut w = C { re: 1.0, im: 0.0 };
            for k in 0..len / 2 {
                let u = a[i + k];
                let v = a[i + k + len / 2].mul(w);
                a[i + k] = u.add(v);
                a[i + k + len / 2] = C {
                    re: u.re - v.re,
                    im: u.im - v.im,
                };
                w = w.mul(wlen);
            }
        }
        len <<= 1;
    }
    if inverse {
        for v in a.iter_mut() {
            v.re /= n as f32;
            v.im /= n as f32;
        }
    }
}

fn fft2d(a: &mut [C], n: usize) {
    for y in 0..n {
        fft1d(&mut a[y * n..(y + 1) * n], true);
    }
    let mut col = vec![C::default(); n];
    for x in 0..n {
        for y in 0..n {
            col[y] = a[y * n + x];
        }
        fft1d(&mut col, true);
        for y in 0..n {
            a[y * n + x] = col[y];
        }
    }
}

fn gaussian(seed: u32) -> (f32, f32) {
    let mut s = seed.wrapping_mul(747796405).wrapping_add(2891336453);
    let mut next = || {
        s = s.wrapping_mul(747796405).wrapping_add(2891336453);
        let word = ((s >> ((s >> 28) + 4)) ^ s).wrapping_mul(277803737);
        ((word >> 22) ^ word) as f32 / u32::MAX as f32
    };
    let (u1, u2) = (next().max(1e-6), next());
    let r = (-2.0 * u1.ln()).sqrt();
    (
        r * (2.0 * std::f32::consts::PI * u2).cos(),
        r * (2.0 * std::f32::consts::PI * u2).sin(),
    )
}

/// One FFT cascade: displacement (x, y, z), normal and foam per texel.
pub struct Cascade {
    pub params: SpectrumParams,
    h0: Vec<C>,
    pub displacement: Vec<Vec3>,
    pub normal: Vec<Vec3>,
    pub foam: Vec<f32>,
}

impl Cascade {
    pub fn new(params: SpectrumParams) -> Self {
        let n = params.size;
        let mut h0 = vec![C::default(); n * n];
        for y in 0..n {
            for x in 0..n {
                h0[y * n + x] = Self::initial_spectrum(&params, x, y);
            }
        }
        Self {
            params,
            h0,
            displacement: vec![Vec3::ZERO; n * n],
            normal: vec![Vec3::new(0.0, 1.0, 0.0); n * n],
            foam: vec![0.0; n * n],
        }
    }

    fn wave_vector(p: &SpectrumParams, x: usize, y: usize) -> (f32, f32) {
        let n = p.size as f32;
        let kx = (x as f32 - n / 2.0) * 2.0 * std::f32::consts::PI / p.length_scale;
        let kz = (y as f32 - n / 2.0) * 2.0 * std::f32::consts::PI / p.length_scale;
        (kx, kz)
    }

    fn omega(p: &SpectrumParams, k: f32) -> f32 {
        (p.gravity * k * (k * p.depth).tanh()).sqrt()
    }

    /// JONSWAP with directional spreading, donor initial_spectrum.wgsl.
    fn initial_spectrum(p: &SpectrumParams, x: usize, y: usize) -> C {
        let (kx, kz) = Self::wave_vector(p, x, y);
        let k = (kx * kx + kz * kz).sqrt();
        if k < 1e-6 {
            return C::default();
        }
        let omega = Self::omega(p, k);
        // JONSWAP peak frequency from fetch and wind
        let alpha = 0.076 * (p.gravity * p.fetch / (p.wind_speed * p.wind_speed)).powf(-0.22);
        let omega_p = 22.0 * (p.gravity * p.gravity / (p.wind_speed * p.fetch)).powf(1.0 / 3.0);
        let sigma = if omega <= omega_p { 0.07 } else { 0.09 };
        let r = (-(omega - omega_p).powi(2) / (2.0 * sigma * sigma * omega_p * omega_p)).exp();
        let jonswap = alpha * p.gravity * p.gravity / omega.powi(5)
            * (-1.25 * (omega_p / omega).powi(4)).exp()
            * p.peak_enhancement.powf(r);
        // directional spreading with swell
        let wind_rad = p.wind_direction_deg.to_radians();
        let theta = kz.atan2(kx);
        let mut dtheta = (theta - wind_rad).abs();
        if dtheta > std::f32::consts::PI {
            dtheta = 2.0 * std::f32::consts::PI - dtheta;
        }
        let s = 16.0 * (omega / omega_p).powf(-2.5).min(10.0) + p.swell * 8.0;
        let spread = (dtheta / 2.0).cos().powf(2.0 * s) * p.spread_blend
            + (1.0 - p.spread_blend) / std::f32::consts::PI;
        let fade = (-k * k * p.short_waves_fade * p.short_waves_fade).exp();
        let spectrum = jonswap * spread * fade;
        let d_omega_dk = p.gravity / (2.0 * omega) * (k * p.depth).tanh()
            + p.gravity * k * p.depth / (2.0 * omega * (k * p.depth).cosh().powi(2));
        let delta_k = 2.0 * std::f32::consts::PI / p.length_scale;
        let amp = (2.0 * spectrum * d_omega_dk.abs() / k * delta_k * delta_k).sqrt() * p.scale;
        let (g1, g2) = gaussian((x * 1973 + y * 9277 + (p.length_scale as usize) * 26699) as u32);
        C {
            re: g1 * amp / std::f32::consts::SQRT_2,
            im: g2 * amp / std::f32::consts::SQRT_2,
        }
    }

    /// Advance to time t: time-dependent spectrum, inverse FFTs for
    /// height, choppy horizontal displacement and slopes, Jacobian foam.
    pub fn update(&mut self, t: f32) {
        let p = self.params;
        let n = p.size;
        let mut spec_h = vec![C::default(); n * n];
        let mut spec_x = vec![C::default(); n * n];
        let mut spec_z = vec![C::default(); n * n];
        let mut spec_dx = vec![C::default(); n * n];
        let mut spec_dz = vec![C::default(); n * n];
        for y in 0..n {
            for x in 0..n {
                let (kx, kz) = Self::wave_vector(&p, x, y);
                let k = (kx * kx + kz * kz).sqrt().max(1e-6);
                let omega = Self::omega(&p, k);
                let phase = C {
                    re: (omega * t).cos(),
                    im: (omega * t).sin(),
                };
                let h0 = self.h0[y * n + x];
                let mx = (n - x) % n;
                let my = (n - y) % n;
                let h0_conj = self.h0[my * n + mx].conj();
                let h = h0.mul(phase).add(h0_conj.mul(phase.conj()));
                let i = y * n + x;
                spec_h[i] = h;
                let chop = C {
                    re: 0.0,
                    im: -p.choppiness,
                };
                spec_x[i] = h.mul(chop).mul(C {
                    re: kx / k,
                    im: 0.0,
                });
                spec_z[i] = h.mul(chop).mul(C {
                    re: kz / k,
                    im: 0.0,
                });
                spec_dx[i] = h.mul(C { re: 0.0, im: kx });
                spec_dz[i] = h.mul(C { re: 0.0, im: kz });
            }
        }
        for spec in [
            &mut spec_h,
            &mut spec_x,
            &mut spec_z,
            &mut spec_dx,
            &mut spec_dz,
        ] {
            fft2d(spec, n);
        }
        let sign = |x: usize, y: usize| if (x + y) % 2 == 0 { 1.0 } else { -1.0 };
        for y in 0..n {
            for x in 0..n {
                let i = y * n + x;
                let s = sign(x, y) * (n * n) as f32;
                self.displacement[i] =
                    Vec3::new(spec_x[i].re * s, spec_h[i].re * s, spec_z[i].re * s);
                let slope_x = spec_dx[i].re * s;
                let slope_z = spec_dz[i].re * s;
                self.normal[i] = Vec3::new(-slope_x, 1.0, -slope_z).norm();
            }
        }
        // Jacobian of horizontal displacement: foam where the surface folds
        let texel = p.length_scale / n as f32;
        for y in 0..n {
            for x in 0..n {
                let i = y * n + x;
                let dx_dx = (self.displacement[y * n + (x + 1) % n].x
                    - self.displacement[y * n + (x + n - 1) % n].x)
                    / (2.0 * texel);
                let dz_dz = (self.displacement[((y + 1) % n) * n + x].z
                    - self.displacement[((y + n - 1) % n) * n + x].z)
                    / (2.0 * texel);
                let dx_dz = (self.displacement[((y + 1) % n) * n + x].x
                    - self.displacement[((y + n - 1) % n) * n + x].x)
                    / (2.0 * texel);
                let dz_dx = (self.displacement[y * n + (x + 1) % n].z
                    - self.displacement[y * n + (x + n - 1) % n].z)
                    / (2.0 * texel);
                let jacobian = (1.0 + dx_dx) * (1.0 + dz_dz) - dx_dz * dz_dx;
                self.foam[i] = clamp((0.55 - jacobian) * 2.2, 0.0, 1.0);
            }
        }
    }

    pub fn sample(&self, x: f32, z: f32) -> (Vec3, Vec3, f32) {
        let n = self.params.size;
        let fx = (x / self.params.length_scale).rem_euclid(1.0) * n as f32;
        let fz = (z / self.params.length_scale).rem_euclid(1.0) * n as f32;
        let x0 = fx.floor() as usize % n;
        let z0 = fz.floor() as usize % n;
        let x1 = (x0 + 1) % n;
        let z1 = (z0 + 1) % n;
        let (tx, tz) = (fx - fx.floor(), fz - fz.floor());
        let bilin3 = |f: &dyn Fn(usize) -> Vec3| {
            f(z0 * n + x0)
                .mix(f(z0 * n + x1), tx)
                .mix(f(z1 * n + x0).mix(f(z1 * n + x1), tx), tz)
        };
        let disp = bilin3(&|i| self.displacement[i]);
        let normal = bilin3(&|i| self.normal[i]).norm();
        let foam = mix(
            mix(self.foam[z0 * n + x0], self.foam[z0 * n + x1], tx),
            mix(self.foam[z1 * n + x0], self.foam[z1 * n + x1], tx),
            tz,
        );
        (disp, normal, foam)
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum WaterPlace {
    DeepOcean,
    Bahamas,
    Mediterranean,
    NorthSea,
    Lake,
}

impl WaterPlace {
    /// (shallow colour, deep colour, absorption per metre)
    pub fn palette(self) -> (Vec3, Vec3, Vec3) {
        match self {
            WaterPlace::DeepOcean => (
                Vec3::new(0.05, 0.23, 0.35),
                Vec3::new(0.004, 0.035, 0.09),
                Vec3::new(0.45, 0.12, 0.05),
            ),
            WaterPlace::Bahamas => (
                Vec3::new(0.18, 0.72, 0.68),
                Vec3::new(0.01, 0.22, 0.42),
                Vec3::new(0.28, 0.07, 0.04),
            ),
            WaterPlace::Mediterranean => (
                Vec3::new(0.08, 0.45, 0.55),
                Vec3::new(0.01, 0.14, 0.30),
                Vec3::new(0.38, 0.10, 0.045),
            ),
            WaterPlace::NorthSea => (
                Vec3::new(0.22, 0.36, 0.32),
                Vec3::new(0.04, 0.12, 0.13),
                Vec3::new(0.55, 0.30, 0.22),
            ),
            WaterPlace::Lake => (
                Vec3::new(0.30, 0.38, 0.22),
                Vec3::new(0.05, 0.10, 0.06),
                Vec3::new(0.65, 0.45, 0.30),
            ),
        }
    }

    pub fn color(self, depth_m: f32, bottom_albedo: Vec3) -> Vec3 {
        let (shallow, deep, absorption) = self.palette();
        let transmit = (absorption * -depth_m.max(0.0)).exp();
        let body = shallow.mix(deep, smoothstep(1.0, 25.0, depth_m));
        body.mix(bottom_albedo * transmit, transmit.max_c() * 0.55)
    }
}

/// Shore and breaking foam from bathymetry: foam where depth is shallow,
/// stronger where wave height is a large fraction of depth (breaking),
/// animated by a phase so the surf line pulses.
pub fn shore_foam(depth_m: f32, wave_height_m: f32, time: f32, x: f32, z: f32) -> f32 {
    if depth_m < 0.0 {
        return 0.0;
    }
    let shallow = smoothstep(3.5, 0.2, depth_m);
    let breaking = smoothstep(0.35, 0.8, wave_height_m.max(0.0) / depth_m.max(0.3));
    let pulse =
        0.65 + 0.35 * (time * 0.9 + depth_m * 1.7 + crate::fbm2(x * 0.02, z * 0.02, 3) * 6.0).sin();
    clamp(shallow * (0.45 + 0.75 * breaking) * pulse, 0.0, 1.0)
}

pub struct Ocean {
    pub cascades: Vec<Cascade>,
    pub place: WaterPlace,
    pub time: f32,
}

impl Ocean {
    pub fn new(place: WaterPlace) -> Self {
        let base = SpectrumParams::default();
        let cascades = [600.0f32, 150.0, 37.5]
            .iter()
            .enumerate()
            .map(|(i, len)| {
                Cascade::new(SpectrumParams {
                    length_scale: *len,
                    size: if i == 0 { 256 } else { 128 },
                    scale: [1.0, 0.55, 0.3][i],
                    ..base
                })
            })
            .collect();
        Self {
            cascades,
            place,
            time: 0.0,
        }
    }

    pub fn update(&mut self, t: f32) {
        self.time = t;
        for c in &mut self.cascades {
            c.update(t);
        }
    }

    /// Combined displacement, normal and Jacobian foam at a world point.
    pub fn sample(&self, x: f32, z: f32) -> (Vec3, Vec3, f32) {
        let mut disp = Vec3::ZERO;
        let mut slope = Vec3::ZERO;
        let mut foam = 0.0f32;
        for c in &self.cascades {
            let (d, n, f) = c.sample(x, z);
            disp = disp + d;
            slope = slope + Vec3::new(-n.x / n.y.max(0.2), 0.0, -n.z / n.y.max(0.2));
            foam = foam.max(f);
        }
        (
            disp,
            Vec3::new(-slope.x * 0.55, 1.0, -slope.z * 0.55).norm(),
            foam,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fft_ocean_has_waves_and_foam() {
        let mut o = Ocean::new(WaterPlace::Mediterranean);
        o.update(12.0);
        let mut max_h = 0.0f32;
        let mut foam_texels = 0usize;
        for c in &o.cascades {
            for d in &c.displacement {
                max_h = max_h.max(d.y.abs());
            }
            foam_texels += c.foam.iter().filter(|f| **f > 0.05).count();
        }
        assert!(max_h > 0.15 && max_h < 8.0, "max wave height {max_h}");
        assert!(foam_texels > 10, "foam texels {foam_texels}");
    }

    #[test]
    fn place_colours_differ() {
        let bottom = Vec3::new(0.76, 0.70, 0.52);
        let bahamas = WaterPlace::Bahamas.color(2.0, bottom);
        let north = WaterPlace::NorthSea.color(2.0, bottom);
        assert!(bahamas.z > north.z && bahamas.y > north.y);
        let deep = WaterPlace::DeepOcean.color(200.0, bottom);
        assert!(deep.max_c() < 0.15);
    }

    #[test]
    fn shore_foam_only_in_shallows() {
        assert!(shore_foam(0.5, 0.4, 1.0, 10.0, 10.0) > 0.2);
        assert_eq!(shore_foam(60.0, 0.4, 1.0, 10.0, 10.0), 0.0);
        assert_eq!(shore_foam(-2.0, 0.4, 1.0, 10.0, 10.0), 0.0);
    }
}
