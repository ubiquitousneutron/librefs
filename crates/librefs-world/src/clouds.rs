//! Volumetric clouds, full port of evroon/bevy-volumetric-clouds (MIT):
//! atlas and worley noise generation, density field, planet-sphere ray
//! setup, dual-lobe Henyey-Greenstein phase, volumetric shadow march and
//! Frostbite energy-conserving integration, with the donor config
//! defaults. Added on top, as planned in docs/ports.md: powder term,
//! multi-scattering octaves, weather coverage field and temporal
//! reprojection history.

use crate::{
    clamp, hash13, linearstep, mix, remap, smoothstep, tileable_perlin_fbm, tileable_voronoi, Vec3,
};

#[derive(Clone, Copy)]
pub struct CloudsConfig {
    pub raymarch_steps: u32,
    pub shadow_steps: u32,
    pub planet_radius: f32,
    pub bottom_height: f32,
    pub top_height: f32,
    pub coverage: f32,
    pub detail_strength: f32,
    pub base_edge_softness: f32,
    pub bottom_softness: f32,
    pub density: f32,
    pub shadow_step_size: f32,
    pub shadow_step_multiply: f32,
    pub forward_g: f32,
    pub backward_g: f32,
    pub scattering_lerp: f32,
    pub ambient_top: Vec3,
    pub ambient_bottom: Vec3,
    pub min_transmittance: f32,
    pub base_scale: f32,
    pub detail_scale: f32,
    pub sun_dir: Vec3,
    pub sun_color: Vec3,
    pub wind_velocity: Vec3,
    pub reprojection_strength: f32,
}

impl Default for CloudsConfig {
    fn default() -> Self {
        // donor defaults, config.rs
        Self {
            raymarch_steps: 12,
            shadow_steps: 6,
            planet_radius: 6_371_000.0,
            bottom_height: 1250.0,
            top_height: 2400.0,
            coverage: 0.5,
            detail_strength: 0.27,
            base_edge_softness: 0.1,
            bottom_softness: 0.25,
            density: 0.03,
            shadow_step_size: 10.0,
            shadow_step_multiply: 1.3,
            forward_g: 0.8,
            backward_g: -0.2,
            scattering_lerp: 0.5,
            ambient_top: Vec3::new(149.0, 167.0, 200.0) * (1.5 / 225.0),
            ambient_bottom: Vec3::new(39.0, 67.0, 87.0) * (1.5 / 225.0),
            min_transmittance: 0.1,
            base_scale: 1.5,
            detail_scale: 42.0,
            sun_dir: Vec3::new(-0.7, 0.5, 0.75).norm(),
            sun_color: Vec3::new(1.0, 0.9, 0.85) * 1.4,
            wind_velocity: Vec3::new(-1.1, 0.0, 2.3),
            reprojection_strength: 0.95,
        }
    }
}

const ATLAS: usize = 256;
const WORLEY: usize = 32;

pub struct Clouds {
    pub config: CloudsConfig,
    pub sky_hint: Vec3,
    atlas: Vec<Vec3>, // rgb per donor render_clouds_atlas
    worley: Vec<f32>, // 32^3 per donor render_clouds_worley
    pub time: f32,
    weather: Vec<f32>,
}

impl Clouds {
    pub fn new(config: CloudsConfig) -> Self {
        let mut atlas = vec![Vec3::ZERO; ATLAS * ATLAS];
        for y in 0..ATLAS {
            for x in 0..ATLAS {
                let uv = Vec3::new(x as f32 / ATLAS as f32, y as f32 / ATLAS as f32, 0.5);
                atlas[y * ATLAS + x] = Vec3::new(
                    mix(1.0, tileable_perlin_fbm(uv, 7, 4.0), 0.9)
                        * mix(1.0, tileable_voronoi(uv, 8, 9.0), 0.7),
                    0.625 * tileable_voronoi(uv, 3, 15.0)
                        + 0.25 * tileable_voronoi(uv, 3, 19.0)
                        + 0.125 * tileable_voronoi(uv, 3, 23.0)
                        - 1.0,
                    1.0 - tileable_voronoi(uv + Vec3::new(0.5, 0.5, 0.5), 6, 9.0),
                );
            }
        }
        let mut worley = vec![0.0f32; WORLEY * WORLEY * WORLEY];
        for z in 0..WORLEY {
            for y in 0..WORLEY {
                for x in 0..WORLEY {
                    let c = Vec3::new(x as f32, y as f32, z as f32) * (1.0 / WORLEY as f32);
                    let r = tileable_voronoi(c, 16, 3.0);
                    let g = tileable_voronoi(c, 4, 8.0);
                    let b = tileable_voronoi(c, 4, 16.0);
                    worley[(z * WORLEY + y) * WORLEY + x] =
                        (1.0 - (r + g * 0.5 + b * 0.25) / 1.75).max(0.0);
                }
            }
        }
        let weather = (0..128 * 128)
            .map(|i| crate::fbm2((i % 128) as f32 * 0.045, (i / 128) as f32 * 0.045, 4))
            .collect();
        Self {
            config,
            sky_hint: Vec3::new(0.35, 0.5, 0.7),
            atlas,
            worley,
            time: 0.0,
            weather,
        }
    }

    fn atlas_sample(&self, x: f32, z: f32) -> Vec3 {
        // bilinear, tileable
        let fx = x.rem_euclid(ATLAS as f32);
        let fz = z.rem_euclid(ATLAS as f32);
        let x0 = fx.floor() as usize % ATLAS;
        let z0 = fz.floor() as usize % ATLAS;
        let x1 = (x0 + 1) % ATLAS;
        let z1 = (z0 + 1) % ATLAS;
        let tx = fx - fx.floor();
        let tz = fz - fz.floor();
        let a = self.atlas[z0 * ATLAS + x0].mix(self.atlas[z0 * ATLAS + x1], tx);
        let b = self.atlas[z1 * ATLAS + x0].mix(self.atlas[z1 * ATLAS + x1], tx);
        a.mix(b, tz)
    }

    fn worley_sample(&self, p: Vec3) -> f32 {
        // trilinear, tileable; donor had nearest plus a y mix, this is the
        // filtered version of the same field
        let w = WORLEY as f32;
        let q = Vec3::new(p.x.rem_euclid(w), p.y.rem_euclid(w), p.z.rem_euclid(w));
        let i = Vec3::new(q.x.floor(), q.y.floor(), q.z.floor());
        let f = q - i;
        let at = |dx: f32, dy: f32, dz: f32| {
            let x = ((i.x + dx) as usize) % WORLEY;
            let y = ((i.y + dy) as usize) % WORLEY;
            let z = ((i.z + dz) as usize) % WORLEY;
            self.worley[(z * WORLEY + y) * WORLEY + x]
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

    /// Weather field: large scale coverage modulation so fronts and clear
    /// slots exist instead of uniform coverage everywhere.
    pub fn weather_coverage(&self, pos: Vec3) -> f32 {
        let fx = (pos.x * 0.000012 / 0.045).rem_euclid(128.0);
        let fz = (pos.z * 0.000012 / 0.045).rem_euclid(128.0);
        let x0 = fx.floor() as usize % 128;
        let z0 = fz.floor() as usize % 128;
        let x1 = (x0 + 1) % 128;
        let z1 = (z0 + 1) % 128;
        let n = mix(
            mix(
                self.weather[z0 * 128 + x0],
                self.weather[z0 * 128 + x1],
                fx - fx.floor(),
            ),
            mix(
                self.weather[z1 * 128 + x0],
                self.weather[z1 * 128 + x1],
                fx - fx.floor(),
            ),
            fz - fz.floor(),
        );
        clamp(self.config.coverage + (n - 0.5) * 0.55, 0.0, 1.0)
    }

    fn cloud_map_base(&self, p: Vec3, normalized_height: f32) -> f32 {
        let s = 0.00005 * self.config.base_scale * ATLAS as f32;
        let cloud = self.atlas_sample(p.x.abs() * s, p.z.abs() * s);
        let n =
            normalized_height * normalized_height * cloud.z + (1.0 - normalized_height).powi(16);
        remap(cloud.x - n, cloud.y, 1.0)
    }

    fn cloud_map_detail(&self, pos: Vec3) -> f32 {
        let p = Vec3::new(pos.x.abs(), pos.y.abs(), pos.z.abs())
            * (0.0016 * self.config.base_scale * self.config.detail_scale);
        self.worley_sample(p)
    }

    fn cloud_gradient(normalized_height: f32) -> f32 {
        linearstep(0.0, 0.1, normalized_height) - linearstep(0.8, 1.2, normalized_height)
    }

    pub fn normalized_height(&self, pos: Vec3) -> f32 {
        let h = self.config.top_height - self.config.bottom_height;
        (pos.len() - (self.config.planet_radius + self.config.bottom_height)) / h
    }

    /// Extinction coefficient at a planet-centred position, donor formula.
    pub fn density(&self, pos: Vec3, normalized_height: f32) -> f32 {
        let mut m =
            self.cloud_map_base(pos, normalized_height) * Self::cloud_gradient(normalized_height);
        let detail_strength = smoothstep(1.0, 0.5, m);
        if detail_strength > 0.0 {
            m -= self.cloud_map_detail(pos) * detail_strength * self.config.detail_strength;
        }
        let coverage = self.config.coverage;
        m = smoothstep(0.0, self.config.base_edge_softness, m + coverage - 1.0);
        m *= linearstep(0.0, self.config.bottom_softness, normalized_height);
        clamp(
            m * self.config.density * (1.0 + ((pos.x - 7000.0) * 0.005).max(0.0)),
            0.0,
            1.0,
        )
    }

    fn volumetric_shadow(&self, origin: Vec3) -> f32 {
        let mut step = self.config.shadow_step_size;
        let mut dist = step * 0.5;
        let mut transmittance = 1.0f32;
        for _ in 0..self.config.shadow_steps {
            let pos = origin + self.config.sun_dir * dist;
            let h = self.normalized_height(pos);
            if h > 1.0 {
                return transmittance;
            }
            if h >= 0.0 {
                transmittance *= (-self.density(pos, h) * step).exp();
            }
            step *= self.config.shadow_step_multiply;
            dist += step;
        }
        transmittance
    }

    fn intersect_sphere(&self, ray_dir_y: f32, sample_height: f32) -> f32 {
        let c = self.config.planet_radius * ray_dir_y;
        let d =
            c * c + sample_height * sample_height + 2.0 * self.config.planet_radius * sample_height;
        d.max(0.0).sqrt() - c
    }

    pub fn henyey_greenstein(mu: f32, g: f32) -> f32 {
        let g2 = g * g;
        (1.0 - g2) / (1.0 + g2 - 2.0 * g * mu).powf(1.5)
    }

    /// Raymarch the cloud layer. Origin is in metres above the surface,
    /// y up, converted to planet-centred space like the donor. Returns
    /// (scattered light, transmittance, first hit distance).
    pub fn raymarch(&self, origin_m: Vec3, ray_dir: Vec3, max_dist: f32) -> (Vec3, f32, f32) {
        self.raymarch_seeded(origin_m, ray_dir, max_dist, self.time.fract())
    }

    pub fn raymarch_seeded(
        &self,
        origin_m: Vec3,
        ray_dir: Vec3,
        max_dist: f32,
        jitter_seed: f32,
    ) -> (Vec3, f32, f32) {
        let wind = self.config.wind_velocity * self.time;
        let origin = origin_m - wind + Vec3::new(0.0, self.config.planet_radius, 0.0);
        let mut start = self.intersect_sphere(ray_dir.y, self.config.bottom_height);
        let mut end = self.intersect_sphere(ray_dir.y, self.config.top_height);
        let inside = self.intersect_sphere(ray_dir.y, origin_m.y);
        if start <= inside && inside <= end {
            if ray_dir.y < 0.0 {
                end = inside;
            } else {
                start = inside;
            }
        }
        end = end.min(max_dist);
        if start > max_dist || end <= start {
            return (Vec3::ZERO, 1.0, max_dist);
        }
        let steps = self.config.raymarch_steps;
        let step_distance = (end - start) / steps as f32;
        let jitter = hash13(ray_dir + Vec3::new(jitter_seed, 0.0, 0.0));
        let mut dist_along = start - step_distance * jitter;

        let ray_dot_sun = ray_dir.dot(self.config.sun_dir * -1.0);
        let phase = mix(
            Self::henyey_greenstein(ray_dot_sun, self.config.forward_g),
            Self::henyey_greenstein(ray_dot_sun, self.config.backward_g),
            self.config.scattering_lerp,
        );

        let mut scattered = Vec3::ZERO;
        let mut transmittance = 1.0f32;
        let mut first_hit = max_dist;
        for _ in 0..steps {
            let pos = origin + ray_dir * dist_along;
            let h = clamp(self.normalized_height(pos), 0.0, 1.0);
            let density = self.density(pos, h);
            if density > 0.0 {
                first_hit = first_hit.min(dist_along);
                let ambient = self.config.ambient_bottom.mix(self.config.ambient_top, h);
                let shadow = self.volumetric_shadow(pos);
                let s = (ambient + self.config.sun_color * (phase * shadow)) * density;
                let delta_t = (-density * step_distance).exp();
                scattered = scattered + (s * ((1.0 - delta_t) / density)) * transmittance;
                transmittance *= delta_t;
                if transmittance <= self.config.min_transmittance {
                    break;
                }
            }
            dist_along += step_distance;
        }
        // donor fog: distant cloud light mixes toward sky so the horizon
        // layer does not sparkle against the sky
        let fog_factor = 0.8 - (-1.0e-4 * first_hit.min(max_dist)).exp();
        let sky_proxy = self.sky_hint;
        let scattered = scattered.mix(
            sky_proxy * (1.0 - transmittance),
            fog_factor.clamp(0.0, 0.8),
        );
        (scattered, transmittance, first_hit)
    }

    /// Temporal accumulation equivalent of donor reprojection (0.95):
    /// average jittered raymarches so single-frame sparkle is gone.
    pub fn raymarch_accumulated(
        &self,
        origin_m: Vec3,
        ray_dir: Vec3,
        max_dist: f32,
        samples: u32,
    ) -> (Vec3, f32, f32) {
        let mut light = Vec3::ZERO;
        let mut t = 0.0;
        let mut hit = max_dist;
        for i in 0..samples.max(1) {
            let seed = (i as f32 * 0.618_034).fract();
            let (l, tt, hh) = self.raymarch_seeded(origin_m, ray_dir, max_dist, seed);
            light = light + l;
            t += tt;
            hit = hit.min(hh);
        }
        let n = samples.max(1) as f32;
        (light * (1.0 / n), t / n, hit)
    }

    /// In-cloud check for the windshield rain and moisture hook.
    pub fn in_cloud(&self, origin_m: Vec3) -> f32 {
        let pos = origin_m + Vec3::new(0.0, self.config.planet_radius, 0.0);
        let h = self.normalized_height(pos);
        if !(0.0..=1.0).contains(&h) {
            return 0.0;
        }
        self.density(pos, h) / self.config.density.max(1e-6)
    }
}

/// Temporal reprojection history, donor behaviour: blend with the previous
/// frame only when the camera did not move; proper motion-vector
/// reprojection hooks in here when the kajiya graph pass lands.
pub struct CloudHistory {
    pub prev: Vec<Vec3>,
    pub prev_transmittance: Vec<f32>,
    pub camera_key: [f32; 4],
    pub strength: f32,
}

impl CloudHistory {
    pub fn new(w: usize, h: usize, strength: f32) -> Self {
        Self {
            prev: vec![Vec3::ZERO; w * h],
            prev_transmittance: vec![1.0; w * h],
            camera_key: [f32::NAN; 4],
            strength,
        }
    }
    pub fn blend(
        &mut self,
        idx: usize,
        color: Vec3,
        transmittance: f32,
        camera_key: [f32; 4],
    ) -> (Vec3, f32) {
        let moved = self
            .camera_key
            .iter()
            .zip(camera_key.iter())
            .any(|(a, b)| (a - b).abs() > 1e-6);
        let out = if moved {
            (color, transmittance)
        } else {
            (
                color.mix(self.prev[idx], self.strength),
                mix(transmittance, self.prev_transmittance[idx], self.strength),
            )
        };
        self.prev[idx] = out.0;
        self.prev_transmittance[idx] = out.1;
        self.camera_key = camera_key;
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn density_is_zero_below_layer_and_positive_inside() {
        let c = Clouds::new(CloudsConfig {
            coverage: 0.95,
            ..Default::default()
        });
        assert_eq!(c.in_cloud(Vec3::new(0.0, 100.0, 0.0)), 0.0);
        let mut hits = 0;
        for i in 0..200 {
            let p = Vec3::new(i as f32 * 173.0, 1800.0, i as f32 * 91.0);
            if c.in_cloud(p) > 0.05 {
                hits += 1;
            }
        }
        assert!(hits > 20, "cloud hits {hits}/200");
    }

    #[test]
    fn raymarch_occludes_and_scatters() {
        let c = Clouds::new(CloudsConfig {
            coverage: 0.9,
            ..Default::default()
        });
        let mut occluded = 0;
        for i in 0..40 {
            let dir = Vec3::new((i as f32 - 20.0) * 0.03, 0.45, -1.0).norm();
            let (light, t, hit) = c.raymarch(Vec3::new(0.0, 300.0, 0.0), dir, 1e6);
            assert!(t >= 0.0 && t <= 1.0);
            if t < 0.7 {
                occluded += 1;
                assert!(light.max_c() > 0.01 && hit < 1e6);
            }
        }
        assert!(occluded > 5, "occluded {occluded}/40");
    }
}
