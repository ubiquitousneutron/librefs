//! Software renders that verify each subsystem and the combined scene.
//! Same math the GPU passes will run; CPU here so it works headless on
//! llvmpipe machines and in CI.

use crate::atmosphere::{Atmosphere, SkyViewLut};
use crate::clouds::{Clouds, CloudsConfig};
use crate::dem::DemTerrain;
use crate::meshlet::{build_lod, build_meshlets, cull, Frustum};
use crate::ocean::{shore_foam, Ocean, WaterPlace};
use crate::terrain::{Cdlod, HeightSource, ProceduralCoast};
use crate::{clamp, mix, smoothstep, Image, Vec3};
use std::time::Instant;

/// Cached height grid over the render area, filled from the
/// procedural coast by default or from real DEM tiles when the
/// caller supplies a `DemTerrain`.
pub struct HeightGrid {
    pub min_x: f64,
    pub min_z: f64,
    pub size: f64,
    pub n: usize,
    pub h: Vec<f32>,
}

impl HeightSource for HeightGrid {
    fn height(&self, x: f64, z: f64) -> f32 {
        let fx = clamp(((x - self.min_x) / self.size) as f32, 0.0, 1.0) * (self.n - 1) as f32;
        let fz = clamp(((z - self.min_z) / self.size) as f32, 0.0, 1.0) * (self.n - 1) as f32;
        let x0 = (fx.floor() as usize).min(self.n - 2);
        let z0 = (fz.floor() as usize).min(self.n - 2);
        let (tx, tz) = (fx - x0 as f32, fz - z0 as f32);
        mix(
            mix(self.h[z0 * self.n + x0], self.h[z0 * self.n + x0 + 1], tx),
            mix(
                self.h[(z0 + 1) * self.n + x0],
                self.h[(z0 + 1) * self.n + x0 + 1],
                tx,
            ),
            tz,
        )
    }
}

pub struct Scene {
    pub atmosphere: Atmosphere,
    pub clouds: Clouds,
    pub ocean: Ocean,
    pub grid: HeightGrid,
    pub sun_dir: Vec3,
    pub sky_lut: SkyViewLut,
}

impl Scene {
    pub fn new() -> Self {
        let coast = ProceduralCoast;
        let (gn, gsize, gmin) = (1024usize, 70_000.0f64, -45_000.0f64);
        let mut gh = vec![0.0f32; gn * gn];
        {
            let chunk = gn.div_ceil(4);
            let rows: Vec<&mut [f32]> = gh.chunks_mut(chunk * gn).collect();
            std::thread::scope(|scope| {
                for (ci, slice) in rows.into_iter().enumerate() {
                    let coast = &coast;
                    scope.spawn(move || {
                        for (ri, row) in slice.chunks_mut(gn).enumerate() {
                            let gz = ci * chunk + ri;
                            if gz >= gn {
                                break;
                            }
                            for (gx, cell) in row.iter_mut().enumerate() {
                                *cell = coast.height(
                                    gmin + gx as f64 / (gn - 1) as f64 * gsize,
                                    gmin + gz as f64 / (gn - 1) as f64 * gsize,
                                );
                            }
                        }
                    });
                }
            });
        }
        Self::build(HeightGrid {
            min_x: gmin,
            min_z: gmin,
            size: gsize,
            n: gn,
            h: gh,
        })
    }

    /// Same scene over real elevation: the height grid fills from
    /// DEM tiles (airport flatten included), procedural coast only
    /// where no tile is loaded. Sample counts say how much of the
    /// grid is real data.
    pub fn with_dem(dem: &DemTerrain) -> (Self, (usize, usize)) {
        let (gn, gsize, gmin) = (1024usize, 70_000.0f64, -45_000.0f64);
        let mut gh = vec![0.0f32; gn * gn];
        for gz in 0..gn {
            for gx in 0..gn {
                gh[gz * gn + gx] = dem.height(
                    gmin + gx as f64 / (gn - 1) as f64 * gsize,
                    gmin + gz as f64 / (gn - 1) as f64 * gsize,
                );
            }
        }
        let counts = dem.sample_counts();
        (
            Self::build(HeightGrid {
                min_x: gmin,
                min_z: gmin,
                size: gsize,
                n: gn,
                h: gh,
            }),
            counts,
        )
    }

    fn build(grid: HeightGrid) -> Self {
        let sun_dir = Vec3::new(-0.55, 0.42, -0.72).norm();
        let mut clouds = Clouds::new(CloudsConfig {
            // donor defaults exactly, only sun direction follows the scene
            sun_dir,
            raymarch_steps: 24,
            ..Default::default()
        });
        clouds.time = 40.0;
        clouds.sky_hint = Vec3::new(0.30, 0.44, 0.62);
        let mut ocean = Ocean::new(WaterPlace::Mediterranean);
        ocean.update(12.0);
        let atmosphere = Atmosphere::earth();
        let sky_lut = atmosphere.sky_view_lut(0.4, sun_dir);
        Self {
            atmosphere,
            clouds,
            ocean,
            grid,
            sun_dir,
            sky_lut,
        }
    }

    fn sky_color(&self, dir: Vec3) -> Vec3 {
        // horizon LUT sky is too saturated at full exposure: desaturate
        // toward luminance and expose lower, donor sky reads pale cyan
        let c = self.sky_lut.sample(dir) * 3.1;
        let lum = c.x * 0.2126 + c.y * 0.7152 + c.z * 0.0722;
        c.mix(Vec3::new(lum, lum, lum), 0.42)
    }

    fn shade_terrain(&self, pos: Vec3) -> Vec3 {
        let detail = 0.82 + 0.36 * crate::fbm2(pos.x * 0.004, pos.z * 0.004, 3);
        let albedo = Cdlod::albedo(&self.grid, pos.x as f64, pos.z as f64) * detail;
        let n = Cdlod::normal(&self.grid, pos.x as f64, pos.z as f64, 40.0);
        let sun_t = self.atmosphere.sun_transmittance(0.3, self.sun_dir);
        let diffuse = clamp(n.dot(self.sun_dir), 0.0, 1.0);
        let sky_ambient = Vec3::new(0.35, 0.45, 0.60) * (0.5 + 0.5 * n.y);
        albedo * (sun_t * (diffuse * 1.8) + sky_ambient * 0.4)
    }

    fn shade_ocean(&self, pos: Vec3, view_dir: Vec3, depth: f32, dist: f32) -> Vec3 {
        let (disp, raw_normal, jacobian_foam) = self.ocean.sample(pos.x, pos.z);
        let fade = smoothstep(9000.0, 900.0, dist);
        let normal = Vec3::new(raw_normal.x * fade * 0.55, 1.0, raw_normal.z * fade * 0.55).norm();
        let bottom = Vec3::new(0.76, 0.70, 0.52);
        let mut color = self.ocean.place.color(depth, bottom);
        let fresnel = 0.02 + 0.98 * (1.0 - clamp(view_dir.dot(normal * -1.0), 0.0, 1.0)).powi(5);
        let reflect_dir = view_dir - normal * (2.0 * view_dir.dot(normal));
        let sky_reflect = self.sky_color(reflect_dir);
        color = color.mix(sky_reflect, clamp(fresnel, 0.0, 0.55));
        // sun glitter
        let half = (self.sun_dir - view_dir).norm();
        let spec = clamp(normal.dot(half), 0.0, 1.0).powf(240.0) * 0.45 * fade;
        color = color + Vec3::new(1.0, 0.95, 0.88) * spec;
        let foam = clamp(
            jacobian_foam.max(shore_foam(
                depth,
                disp.y + 0.6,
                self.ocean.time,
                pos.x,
                pos.z,
            )),
            0.0,
            1.0,
        );
        color.mix(
            Vec3::new(0.92, 0.95, 0.96),
            foam * 0.9 * (0.25 + 0.75 * fade),
        )
    }

    /// Combined coast scene: atmosphere, clouds, CDLOD terrain heightfield,
    /// FFT ocean with shore foam, aerial perspective.
    pub fn render_combined(&self, w: usize, h: usize) -> Image {
        let cam = Vec3::new(3200.0, 900.0, 6800.0);
        let forward = Vec3::new(-0.50, -0.07, -1.0).norm();
        let right = forward.cross(Vec3::new(0.0, 1.0, 0.0)).norm();
        let up = right.cross(forward);
        let tan_y = (55.0f32.to_radians() / 2.0).tan();
        let aspect = w as f32 / h as f32;
        let mut img = Image::new(w, h);
        let rows: Vec<usize> = (0..h).collect();
        let threads = 4usize;
        let chunk = h.div_ceil(threads);
        let mut slices: Vec<&mut [Vec3]> = img.px.chunks_mut(chunk * w).collect();
        std::thread::scope(|scope| {
            for (ci, slice) in slices.iter_mut().enumerate() {
                let scene = self;
                scope.spawn(move || {
                    for (ri, row) in slice.chunks_mut(w).enumerate() {
                        let y = ci * chunk + ri;
                        if y >= h {
                            break;
                        }
                        for (x, px) in row.iter_mut().enumerate() {
                            let ndc_x = (2.0 * (x as f32 + 0.5) / w as f32 - 1.0) * aspect * tan_y;
                            let ndc_y = (1.0 - 2.0 * (y as f32 + 0.5) / h as f32) * tan_y;
                            let dir = (forward + right * ndc_x + up * ndc_y).norm();
                            *px = scene.trace(cam, dir);
                        }
                    }
                });
            }
        });
        let _ = rows;
        img
    }

    fn trace(&self, cam: Vec3, dir: Vec3) -> Vec3 {
        // terrain and ocean intersection by heightfield marching
        let mut hit: Option<(f32, Vec3, bool)> = None; // dist, pos, is_ocean
        let mut t = 30.0f32;
        let mut prev_t = t;
        let mut prev_above = cam.y + dir.y * t - self.surface_height(cam + dir * t);
        while t < 90_000.0 {
            let pos = cam + dir * t;
            let above = pos.y - self.surface_height(pos);
            if above < 0.0 && prev_above >= 0.0 {
                // bisect
                let (mut lo, mut hi) = (prev_t, t);
                for _ in 0..24 {
                    let mid = (lo + hi) / 2.0;
                    let p = cam + dir * mid;
                    if p.y - self.surface_height(p) < 0.0 {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                let pos = cam + dir * hi;
                let ground = self.grid.height(pos.x as f64, pos.z as f64);
                hit = Some((hi, pos, ground < 0.4 && pos.y < 2.5));
                break;
            }
            prev_t = t;
            prev_above = above;
            t += (t * 0.055).max(18.0);
        }

        let max_dist = hit.map(|(d, _, _)| d).unwrap_or(200_000.0);
        let mut color = match hit {
            Some((dist, pos, is_ocean)) => {
                let ground = self.grid.height(pos.x as f64, pos.z as f64);
                let surface = if is_ocean {
                    self.shade_ocean(pos, dir, (-ground).max(0.0), dist)
                } else {
                    self.shade_terrain(pos)
                };
                let transmittance = self
                    .atmosphere
                    .segment_transmittance(cam.y / 1000.0, dist / 1000.0);
                let inscatter = self.sky_color(dir) * (Vec3::new(1.0, 1.0, 1.0) - transmittance);
                surface * transmittance + inscatter
            }
            None => self.sky_color(dir),
        };

        // clouds composite over everything behind them
        let (cloud_light, cloud_t, _) = self.clouds.raymarch_accumulated(cam, dir, max_dist, 8);
        color = color * cloud_t + cloud_light * 0.52;
        color
    }

    fn surface_height(&self, pos: Vec3) -> f32 {
        self.grid.height(pos.x as f64, pos.z as f64).max(0.0)
    }

    pub fn render_clouds_only(&self, w: usize, h: usize) -> Image {
        let cam = Vec3::new(0.0, 420.0, 0.0);
        let forward = Vec3::new(-0.35, 0.30, -1.0).norm();
        let right = forward.cross(Vec3::new(0.0, 1.0, 0.0)).norm();
        let up = right.cross(forward);
        let tan_y = (60.0f32.to_radians() / 2.0).tan();
        let aspect = w as f32 / h as f32;
        let mut img = Image::new(w, h);
        let chunk = h.div_ceil(4);
        let mut slices: Vec<&mut [Vec3]> = img.px.chunks_mut(chunk * w).collect();
        std::thread::scope(|scope| {
            for (ci, slice) in slices.iter_mut().enumerate() {
                let scene = self;
                scope.spawn(move || {
                    for (ri, row) in slice.chunks_mut(w).enumerate() {
                        let y = ci * chunk + ri;
                        if y >= h {
                            break;
                        }
                        for (x, px) in row.iter_mut().enumerate() {
                            let ndc_x = (2.0 * (x as f32 + 0.5) / w as f32 - 1.0) * aspect * tan_y;
                            let ndc_y = (1.0 - 2.0 * (y as f32 + 0.5) / h as f32) * tan_y;
                            let dir = (forward + right * ndc_x + up * ndc_y).norm();
                            let sky = scene.sky_color(dir);
                            let (light, t, _) =
                                scene.clouds.raymarch_accumulated(cam, dir, 200_000.0, 8);
                            *px = sky * t + light * 0.52;
                        }
                    }
                });
            }
        });
        img
    }

    /// Atmosphere strip: noon, afternoon, sunset, dusk panels.
    pub fn render_atmosphere(&self, w: usize, h: usize) -> Image {
        let mut img = Image::new(w, h);
        let suns = [55.0f32, 25.0, 4.0, -3.0];
        for y in 0..h {
            for x in 0..w {
                let panel = (x * 4 / w).min(3);
                let elev = suns[panel].to_radians();
                let sun = Vec3::new(0.0, elev.sin(), -elev.cos()).norm();
                let u = (x % (w / 4)) as f32 / (w / 4) as f32;
                let v = 1.0 - y as f32 / h as f32;
                let dir = Vec3::new((u - 0.5) * 1.6, (v - 0.28) * 1.1, -1.0).norm();
                let raw = self.atmosphere.sky_radiance(0.0, dir, sun) * 3.1;
                let lum = raw.x * 0.2126 + raw.y * 0.7152 + raw.z * 0.0722;
                let mut c = raw.mix(Vec3::new(lum, lum, lum), 0.42);
                if dir.y < 0.0 {
                    c = Vec3::new(0.04, 0.06, 0.055) * (1.0 + dir.y);
                }
                img.px[y * w + x] = c;
            }
        }
        img
    }

    /// Ocean top-down: foam and colour per place, five panels, shore at
    /// the left of each panel so depth and surf foam read clearly.
    pub fn render_ocean(&self, w: usize, h: usize) -> Image {
        let places = [
            WaterPlace::DeepOcean,
            WaterPlace::Bahamas,
            WaterPlace::Mediterranean,
            WaterPlace::NorthSea,
            WaterPlace::Lake,
        ];
        let mut img = Image::new(w, h);
        for y in 0..h {
            for x in 0..w {
                let panel = (x * 5 / w).min(4);
                let u = (x % (w / 5)) as f32 / (w / 5) as f32;
                let wx = u * 900.0;
                let wz = y as f32 / h as f32 * 700.0;
                let depth = mix(0.15, 60.0, u.powf(1.6));
                let (disp, normal, jfoam) = self.ocean.sample(wx, wz);
                let bottom = Vec3::new(0.76, 0.70, 0.52);
                let mut c = places[panel].color(depth, bottom);
                let sun_glint =
                    clamp(normal.dot(Vec3::new(-0.4, 0.8, -0.4).norm()), 0.0, 1.0).powf(60.0);
                c = c + Vec3::new(1.0, 0.97, 0.9) * sun_glint * 0.5;
                let foam = jfoam.max(shore_foam(depth, disp.y + 0.7, self.ocean.time, wx, wz));
                img.px[y * w + x] =
                    c.mix(Vec3::new(0.93, 0.96, 0.97), clamp(foam, 0.0, 1.0) * 0.92) * 1.5;
            }
        }
        img
    }

    /// Terrain top-down with CDLOD node boundaries tinted by level.
    pub fn render_terrain_cdlod(&self, w: usize, h: usize) -> (Image, String) {
        let cdlod = Cdlod::new(8, 262_144.0, 3_000.0);
        let nodes = cdlod.select(0.0, 0.0);
        let mut per_level = [0usize; 8];
        for n in &nodes {
            per_level[n.level as usize] += 1;
        }
        let tris = nodes.len() * 32 * 32 * 2;
        let stats = format!(
            "nodes {} per level {:?} patch tris {}",
            nodes.len(),
            per_level,
            tris
        );
        let mut img = Image::new(w, h);
        let extent = 60_000.0f32;
        for y in 0..h {
            for x in 0..w {
                let wx = (x as f32 / w as f32 - 0.5) * extent;
                let wz = (y as f32 / h as f32 - 0.5) * extent;
                let ground = self.grid.height(wx as f64, wz as f64);
                let mut c = if ground < 0.0 {
                    WaterPlace::Mediterranean.color(-ground, Vec3::new(0.76, 0.70, 0.52))
                } else {
                    Cdlod::albedo(&self.grid, wx as f64, wz as f64)
                };
                let n = Cdlod::normal(&self.grid, wx as f64, wz as f64, 60.0);
                c = c * (0.35 + 0.85 * clamp(n.dot(self.sun_dir), 0.0, 1.0));
                // node boundary overlay
                for node in &nodes {
                    let in_x = (wx as f64) >= node.min_x && (wx as f64) < node.min_x + node.size;
                    let in_z = (wz as f64) >= node.min_z && (wz as f64) < node.min_z + node.size;
                    if in_x && in_z {
                        let edge = ((wx as f64 - node.min_x)
                            .min(node.min_x + node.size - wx as f64)
                            .min((wz as f64 - node.min_z).min(node.min_z + node.size - wz as f64)))
                            < extent as f64 / w as f64 * 1.5;
                        if edge {
                            let tint = [
                                Vec3::new(1.0, 0.2, 0.2),
                                Vec3::new(1.0, 0.6, 0.1),
                                Vec3::new(1.0, 1.0, 0.2),
                                Vec3::new(0.2, 1.0, 0.3),
                                Vec3::new(0.2, 0.6, 1.0),
                                Vec3::new(0.6, 0.3, 1.0),
                                Vec3::new(1.0, 0.3, 0.9),
                                Vec3::new(1.0, 1.0, 1.0),
                            ][node.level as usize];
                            c = c.mix(tint, 0.75);
                        }
                        break;
                    }
                }
                img.px[y * w + x] = c * 1.35;
            }
        }
        (img, stats)
    }

    /// Meshlet view: terrain patch coloured per meshlet, culled ones dark.
    pub fn render_meshlets(&self, w: usize, h: usize) -> (Image, String) {
        let cdlod = Cdlod::new(8, 262_144.0, 3_000.0);
        let node = crate::terrain::Node {
            level: 2,
            min_x: -6000.0,
            min_z: -6000.0,
            size: 12000.0,
            morph: 0.0,
        };
        let (verts, indices) = cdlod.patch_mesh(&self.grid, &node, 129);
        let meshlets = build_meshlets(&verts, &indices);
        let lod = build_lod(&verts, &meshlets, 4);
        let cam = Vec3::new(0.0, 1400.0, 9000.0);
        let frustum = Frustum::from_camera(
            cam,
            Vec3::new(0.0, -0.12, -1.0).norm(),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            1.0,
            1.7,
            10.0,
            100_000.0,
        );
        let (visible, stats) = cull(&meshlets, &frustum, cam);
        let lod_tris: usize = lod.iter().map(|m| m.triangles.len()).sum();
        let text = format!(
            "patch verts {} tris {} meshlets {} lod1 meshlets {} lod1 tris {} cull total {} frustum {} cone {} visible {} visible tris {}",
            verts.len(),
            indices.len() / 3,
            meshlets.len(),
            lod.len(),
            lod_tris,
            stats.total,
            stats.frustum_culled,
            stats.cone_culled,
            stats.visible,
            stats.visible_tris
        );
        // rasterize top-down by meshlet id hash colour
        let mut img = Image::new(w, h);
        let visible_set: std::collections::HashSet<usize> = visible.into_iter().collect();
        let mut owner = vec![usize::MAX; verts.len()];
        for (mi, m) in meshlets.iter().enumerate() {
            for v in &m.vertices {
                owner[*v as usize] = mi;
            }
        }
        for y in 0..h {
            for x in 0..w {
                let wx = (x as f32 / w as f32 - 0.5) * 12000.0;
                let wz = (y as f32 / h as f32 - 0.5) * 12000.0;
                let gx = clamp((wx + 6000.0) / 12000.0 * 128.0, 0.0, 128.0) as usize;
                let gz = clamp((wz + 6000.0) / 12000.0 * 128.0, 0.0, 128.0) as usize;
                let mi = owner[gz * 129 + gx];
                let hue = crate::hash13(Vec3::new(mi as f32, 3.7, 9.1));
                let base = Vec3::new(
                    0.35 + 0.65 * (hue * std::f32::consts::TAU).sin().abs(),
                    0.35 + 0.65 * (hue * std::f32::consts::TAU + 2.1).sin().abs(),
                    0.35 + 0.65 * (hue * std::f32::consts::TAU + 4.2).sin().abs(),
                );
                let ground = self.grid.height(wx as f64, wz as f64);
                let shade = 0.45 + smoothstep(-100.0, 900.0, ground) * 0.75;
                let mut c = base * shade;
                if !visible_set.contains(&mi) {
                    c = c * 0.18;
                }
                img.px[y * w + x] = c;
            }
        }
        (img, text)
    }
}

pub fn timed<T>(label: &str, f: impl FnOnce() -> T) -> (T, String) {
    let start = Instant::now();
    let out = f();
    (
        out,
        format!("{label} {:.2}s", start.elapsed().as_secs_f32()),
    )
}
