//! Atmosphere after horizon (Bruneton precomputed scattering, MIT) and
//! Hillaire 2020 LUT layout: transmittance 256x64, multi-scattering
//! approximation, sky-view integration at sample time, aerial perspective.

use crate::{clamp, mix, Vec3};

pub struct Atmosphere {
    pub bottom_radius: f32, // km
    pub top_radius: f32,
    pub rayleigh_scattering: Vec3, // per km
    pub rayleigh_scale_height: f32,
    pub mie_scattering: f32,
    pub mie_extinction: f32,
    pub mie_scale_height: f32,
    pub mie_g: f32,
    pub ozone_extinction: Vec3,
    pub ground_albedo: Vec3,
    pub sun_irradiance: Vec3,
    transmittance: Vec<Vec3>, // 256 x 64, (mu, altitude)
    multiscatter: Vec<Vec3>,  // 32 x 32, (mu_s, altitude)
}

const TW: usize = 256;
const TH: usize = 64;
const MW: usize = 32;

impl Default for Atmosphere {
    fn default() -> Self {
        Self::earth()
    }
}

impl Atmosphere {
    pub fn earth() -> Self {
        let mut a = Self {
            bottom_radius: 6360.0,
            top_radius: 6460.0,
            rayleigh_scattering: Vec3::new(0.005802, 0.013558, 0.033100),
            rayleigh_scale_height: 8.0,
            mie_scattering: 0.003996,
            mie_extinction: 0.004440,
            mie_scale_height: 1.2,
            mie_g: 0.8,
            ozone_extinction: Vec3::new(0.000650, 0.001881, 0.000085),
            ground_albedo: Vec3::new(0.3, 0.3, 0.3),
            sun_irradiance: Vec3::new(1.0, 1.0, 1.0),
            transmittance: vec![Vec3::ZERO; TW * TH],
            multiscatter: vec![Vec3::ZERO; MW * MW],
        };
        a.build_luts();
        a
    }

    fn densities(&self, altitude_km: f32) -> (f32, f32, f32) {
        let altitude_km = altitude_km.max(0.0);
        let rayleigh = (-altitude_km / self.rayleigh_scale_height).exp();
        let mie = (-altitude_km / self.mie_scale_height).exp();
        // ozone tent profile peaking at 25 km, Bruneton layer form
        let ozone = clamp(1.0 - (altitude_km - 25.0).abs() / 15.0, 0.0, 1.0);
        (rayleigh, mie, ozone)
    }

    fn extinction(&self, altitude_km: f32) -> Vec3 {
        let (r, m, o) = self.densities(altitude_km);
        self.rayleigh_scattering * r
            + Vec3::new(1.0, 1.0, 1.0) * (self.mie_extinction * m)
            + self.ozone_extinction * o
    }

    /// Distance from radius r along direction with cos-zenith mu to the top
    /// of the atmosphere, or to the ground when the ray hits it.
    fn ray_length(&self, r: f32, mu: f32) -> (f32, bool) {
        let disc = r * r * (mu * mu - 1.0) + self.top_radius * self.top_radius;
        let to_top = -r * mu + disc.max(0.0).sqrt();
        let disc_g = r * r * (mu * mu - 1.0) + self.bottom_radius * self.bottom_radius;
        if disc_g >= 0.0 {
            let to_ground = -r * mu - disc_g.sqrt();
            if to_ground >= 0.0 && mu < 0.0 {
                return (to_ground, true);
            }
        }
        (to_top.max(0.0), false)
    }

    fn optical_depth(&self, altitude_km: f32, mu: f32, max_dist: f32) -> Vec3 {
        let r = self.bottom_radius + altitude_km;
        let (len, _) = self.ray_length(r, mu);
        let len = len.min(max_dist);
        let steps = 64;
        let dt = len / steps as f32;
        let mut sum = Vec3::ZERO;
        for i in 0..steps {
            let t = (i as f32 + 0.5) * dt;
            let rr = (r * r + t * t + 2.0 * r * mu * t).sqrt();
            sum = sum + self.extinction(rr - self.bottom_radius) * dt;
        }
        sum
    }

    fn build_luts(&mut self) {
        for y in 0..TH {
            let alt = (y as f32 / (TH - 1) as f32).powi(2) * (self.top_radius - self.bottom_radius);
            for x in 0..TW {
                let mu = mix(-1.0, 1.0, x as f32 / (TW - 1) as f32);
                let (_, hits_ground) = self.ray_length(self.bottom_radius + alt, mu);
                self.transmittance[y * TW + x] = if hits_ground {
                    Vec3::ZERO
                } else {
                    (self.optical_depth(alt, mu, f32::MAX) * -1.0).exp()
                };
            }
        }
        // Multi-scattering approximation (Hillaire): integrate single
        // scattering over the sphere of directions for each sun angle,
        // then apply the geometric series with ground albedo feedback.
        for y in 0..MW {
            let alt = (y as f32 / (MW - 1) as f32).powi(2) * 60.0;
            for x in 0..MW {
                let mu_s = mix(-1.0, 1.0, x as f32 / (MW - 1) as f32);
                self.multiscatter[y * MW + x] = self.multiscatter_at(alt, mu_s);
            }
        }
    }

    fn multiscatter_at(&self, altitude_km: f32, mu_s: f32) -> Vec3 {
        let dirs = 32;
        let mut lum = Vec3::ZERO;
        let mut f_ms = Vec3::ZERO;
        for i in 0..dirs {
            let mu = mix(-1.0, 1.0, (i as f32 + 0.5) / dirs as f32);
            // average over azimuth analytically via phase mean of 1
            let (len, ground) = self.ray_length(self.bottom_radius + altitude_km, mu);
            let steps = 24;
            let dt = len / steps as f32;
            let r0 = self.bottom_radius + altitude_km;
            for s in 0..steps {
                let t = (s as f32 + 0.5) * dt;
                let rr = (r0 * r0 + t * t + 2.0 * r0 * mu * t).sqrt();
                let alt = rr - self.bottom_radius;
                let mu_s_local = clamp((r0 * mu_s + t * mu) / rr, -1.0, 1.0);
                let sun_t = self.transmittance_at(alt, mu_s_local);
                let (rd, md, _) = self.densities(alt);
                let scat = self.rayleigh_scattering * rd
                    + Vec3::new(1.0, 1.0, 1.0) * (self.mie_scattering * md);
                let view_t = (self.extinction(altitude_km) * -t).exp();
                lum = lum + sun_t * scat * view_t * dt;
                f_ms = f_ms + scat * view_t * dt;
            }
            if ground {
                let t_ground = self.transmittance_at(altitude_km, mu);
                let sun_t = self.transmittance_at(0.0, mu_s);
                lum = lum
                    + t_ground
                        * sun_t
                        * self.ground_albedo
                        * (clamp(mu_s, 0.0, 1.0) / std::f32::consts::PI);
            }
        }
        lum = lum * (1.0 / dirs as f32);
        f_ms = f_ms * (1.0 / dirs as f32);
        // geometric series: L = lum / (1 - f_ms)
        Vec3::new(
            lum.x / (1.0 - f_ms.x.min(0.95)),
            lum.y / (1.0 - f_ms.y.min(0.95)),
            lum.z / (1.0 - f_ms.z.min(0.95)),
        )
    }

    pub fn transmittance_at(&self, altitude_km: f32, mu: f32) -> Vec3 {
        let fx = clamp((mu + 1.0) * 0.5, 0.0, 1.0) * (TW - 1) as f32;
        let fy = (clamp(
            altitude_km / (self.top_radius - self.bottom_radius),
            0.0,
            1.0,
        ))
        .sqrt()
            * (TH - 1) as f32;
        bilinear(&self.transmittance, TW, TH, fx, fy)
    }

    pub fn multiscatter_at_lut(&self, altitude_km: f32, mu_s: f32) -> Vec3 {
        let fx = clamp((mu_s + 1.0) * 0.5, 0.0, 1.0) * (MW - 1) as f32;
        let fy = (clamp(altitude_km / 60.0, 0.0, 1.0)).sqrt() * (MW - 1) as f32;
        bilinear(&self.multiscatter, MW, MW, fx, fy)
    }

    fn phase_rayleigh(mu: f32) -> f32 {
        3.0 / (16.0 * std::f32::consts::PI) * (1.0 + mu * mu)
    }
    fn phase_mie(&self, mu: f32) -> f32 {
        let g = self.mie_g;
        let g2 = g * g;
        3.0 / (8.0 * std::f32::consts::PI) * ((1.0 - g2) * (1.0 + mu * mu))
            / ((2.0 + g2) * (1.0 + g2 - 2.0 * g * mu).powf(1.5))
    }

    /// Sky radiance for a view ray at the given altitude. Includes the sun
    /// disk. Units are relative to sun irradiance 1.
    pub fn sky_radiance(&self, altitude_km: f32, view_dir: Vec3, sun_dir: Vec3) -> Vec3 {
        let mu = view_dir.y;
        let mu_s = sun_dir.y;
        let nu = view_dir.dot(sun_dir);
        let r0 = self.bottom_radius + altitude_km;
        let (len, _) = self.ray_length(r0, mu);
        let steps = 40;
        let dt = len / steps as f32;
        let mut lum = Vec3::ZERO;
        let mut transmittance = Vec3::new(1.0, 1.0, 1.0);
        for s in 0..steps {
            let t = (s as f32 + 0.5) * dt;
            let rr = (r0 * r0 + t * t + 2.0 * r0 * mu * t).sqrt();
            let alt = rr - self.bottom_radius;
            let mu_s_local = clamp((r0 * mu_s + t * nu) / rr, -1.0, 1.0);
            let sun_t = self.transmittance_at(alt, mu_s_local);
            let (rd, md, _) = self.densities(alt);
            let single = (self.rayleigh_scattering * (rd * Self::phase_rayleigh(nu))
                + Vec3::new(1.0, 1.0, 1.0) * (self.mie_scattering * md * self.phase_mie(nu)))
                * sun_t
                * self.sun_irradiance;
            let multi = self.multiscatter_at_lut(alt, mu_s_local)
                * (self.rayleigh_scattering * rd
                    + Vec3::new(1.0, 1.0, 1.0) * (self.mie_scattering * md));
            let ext = self.extinction(alt);
            let step_t = (ext * -dt).exp();
            // energy conserving integration over the step
            let src = single + multi;
            let integrated = Vec3::new(
                src.x * (1.0 - step_t.x) / ext.x.max(1e-6),
                src.y * (1.0 - step_t.y) / ext.y.max(1e-6),
                src.z * (1.0 - step_t.z) / ext.z.max(1e-6),
            );
            lum = lum + transmittance * integrated;
            transmittance = transmittance * step_t;
        }
        // sun disk, angular radius 0.00465 rad, limb darkened
        let cos_sun = nu;
        if cos_sun > 0.9999893 {
            let edge = clamp((cos_sun - 0.9999893) / (1.0 - 0.9999893), 0.0, 1.0);
            let sun_t = self.transmittance_at(altitude_km, mu_s);
            lum = lum + sun_t * self.sun_irradiance * (edge * 18.0);
        }
        lum
    }

    /// Sky-view LUT (Hillaire): precompute sky radiance over direction
    /// for one sun position and altitude, sample it per pixel.
    pub fn sky_view_lut(&self, altitude_km: f32, sun_dir: Vec3) -> SkyViewLut {
        let (w, h) = (192usize, 96usize);
        let mut px = vec![Vec3::ZERO; w * h];
        // azimuth measured around sun azimuth
        let sun_az = sun_dir.z.atan2(sun_dir.x);
        for y in 0..h {
            // v maps to elevation with horizon detail: sqrt distribution
            let v = y as f32 / (h - 1) as f32;
            let elev =
                (v * 2.0 - 1.0).signum() * (v * 2.0 - 1.0).powi(2) * std::f32::consts::FRAC_PI_2;
            for x in 0..w {
                let az = sun_az + (x as f32 / w as f32) * 2.0 * std::f32::consts::PI;
                let dir = Vec3::new(elev.cos() * az.cos(), elev.sin(), elev.cos() * az.sin());
                px[y * w + x] = self.sky_radiance(altitude_km, dir, sun_dir);
            }
        }
        SkyViewLut { px, w, h, sun_az }
    }

    /// Aerial perspective over a ground segment: returns (inscatter,
    /// transmittance) to composite as color * t + inscatter.
    pub fn aerial(
        &self,
        altitude_km: f32,
        view_dir: Vec3,
        sun_dir: Vec3,
        dist_km: f32,
    ) -> (Vec3, Vec3) {
        let t = (self.optical_depth(altitude_km, view_dir.y, dist_km) * -1.0).exp();
        let sky = self.sky_radiance(altitude_km, view_dir, sun_dir);
        // inscatter approaches sky radiance as transmittance falls
        let inscatter = sky * (Vec3::new(1.0, 1.0, 1.0) - t);
        (inscatter, t)
    }

    pub fn segment_transmittance(&self, altitude_km: f32, dist_km: f32) -> Vec3 {
        // mean extinction along a short ground segment
        let ext = self.extinction(altitude_km.max(0.0));
        (ext * -dist_km).exp()
    }

    pub fn sun_transmittance(&self, altitude_km: f32, sun_dir: Vec3) -> Vec3 {
        self.transmittance_at(altitude_km, sun_dir.y)
    }
}

fn bilinear(lut: &[Vec3], w: usize, h: usize, fx: f32, fy: f32) -> Vec3 {
    let x0 = (fx.floor() as usize).min(w - 2);
    let y0 = (fy.floor() as usize).min(h - 2);
    let tx = fx - x0 as f32;
    let ty = fy - y0 as f32;
    let a = lut[y0 * w + x0].mix(lut[y0 * w + x0 + 1], tx);
    let b = lut[(y0 + 1) * w + x0].mix(lut[(y0 + 1) * w + x0 + 1], tx);
    a.mix(b, ty)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transmittance_falls_toward_horizon() {
        let a = Atmosphere::earth();
        let up = a.transmittance_at(0.0, 1.0);
        let horizon = a.transmittance_at(0.0, 0.05);
        assert!(up.z < up.x && up.x > 0.8, "zenith {up:?}");
        assert!(horizon.x < up.x && horizon.z < 0.05, "horizon {horizon:?}");
    }

    #[test]
    fn sky_is_blue_and_sunset_is_red() {
        let a = Atmosphere::earth();
        let noon_sun = Vec3::new(0.0, 0.8, 0.6).norm();
        let sky = a.sky_radiance(0.0, Vec3::new(0.0, 0.5, -0.866).norm(), noon_sun);
        assert!(sky.z > sky.x, "noon sky {sky:?}");
        let set_sun = Vec3::new(0.0, 0.02, 1.0).norm();
        let sunset = a.sky_radiance(0.0, Vec3::new(0.0, 0.05, 1.0).norm(), set_sun);
        assert!(sunset.x > sunset.z, "sunset {sunset:?}");
    }
}

pub struct SkyViewLut {
    px: Vec<Vec3>,
    w: usize,
    h: usize,
    sun_az: f32,
}

impl SkyViewLut {
    pub fn sample(&self, dir: Vec3) -> Vec3 {
        let elev = dir.y.clamp(-1.0, 1.0).asin();
        let v = ((elev / std::f32::consts::FRAC_PI_2).abs().sqrt() * elev.signum() + 1.0) / 2.0;
        let az = dir.z.atan2(dir.x) - self.sun_az;
        let u = az.rem_euclid(2.0 * std::f32::consts::PI) / (2.0 * std::f32::consts::PI);
        let fx = u * self.w as f32;
        let fy = v.clamp(0.0, 1.0) * (self.h - 1) as f32;
        let x0 = (fx.floor() as usize) % self.w;
        let x1 = (x0 + 1) % self.w;
        let y0 = (fy.floor() as usize).min(self.h - 2);
        let (tx, ty) = (fx - fx.floor(), fy - y0 as f32);
        let a = self.px[y0 * self.w + x0].mix(self.px[y0 * self.w + x1], tx);
        let b = self.px[(y0 + 1) * self.w + x0].mix(self.px[(y0 + 1) * self.w + x1], tx);
        a.mix(b, ty)
    }
}
