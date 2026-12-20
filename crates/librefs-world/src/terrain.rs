//! CDLOD terrain after fintelia/terra (Apache-2.0): quadtree node
//! selection by range, geomorphing between levels, patch meshes with
//! skirts and airport flattening. Height sources plug into one trait:
//! `ProceduralCoast` is the fallback, `crate::dem::DemTerrain` serves
//! real terrarium/SRTM elevation with the coast behind it.

use crate::{clamp, fbm2, mix, smoothstep, Vec3};

pub trait HeightSource {
    fn height(&self, x: f64, z: f64) -> f32;
    /// Water depth below sea level, metres, positive in the sea.
    fn depth(&self, x: f64, z: f64) -> f32 {
        (-self.height(x, z)).max(0.0)
    }
}

/// Procedural coast, the fallback where no DEM tile is loaded:
/// ridged mountains inland,
/// shelf falling into the sea, so shore foam and place colour have real
/// bathymetry to work against.
pub struct ProceduralCoast;

impl HeightSource for ProceduralCoast {
    fn height(&self, x: f64, z: f64) -> f32 {
        let (x, z) = (x as f32, z as f32);
        // coastline runs roughly along z, sea to the west (negative x)
        let coast = (fbm2(z * 0.00004, 7.3, 4) - 0.5) * 9000.0;
        let inland = smoothstep(-2500.0, 9000.0, x - coast);
        let ridge = 1.0 - (fbm2(x * 0.00006 + 3.1, z * 0.00006, 5) * 2.0 - 1.0).abs();
        let hills = fbm2(x * 0.00035, z * 0.00035, 5);
        let mountains = ridge.powi(3) * 1600.0 * inland;
        let plain = (hills - 0.42) * 220.0 * inland + inland * 60.0;
        let shelf = -smoothstep(0.0, 6000.0, coast - x) * 140.0 - 2.0;
        mix(shelf, plain + mountains, inland)
    }
}

/// Bilinear DEM tile, the shape SRTM and NASADEM tiles arrive in.
pub struct DemTile {
    pub origin_x: f64,
    pub origin_z: f64,
    pub size_m: f64,
    pub samples: Vec<f32>,
    pub n: usize,
}

impl HeightSource for DemTile {
    fn height(&self, x: f64, z: f64) -> f32 {
        let fx = clamp(((x - self.origin_x) / self.size_m) as f32, 0.0, 1.0) * (self.n - 1) as f32;
        let fz = clamp(((z - self.origin_z) / self.size_m) as f32, 0.0, 1.0) * (self.n - 1) as f32;
        let x0 = (fx.floor() as usize).min(self.n - 2);
        let z0 = (fz.floor() as usize).min(self.n - 2);
        let (tx, tz) = (fx - x0 as f32, fz - z0 as f32);
        let a = mix(
            self.samples[z0 * self.n + x0],
            self.samples[z0 * self.n + x0 + 1],
            tx,
        );
        let b = mix(
            self.samples[(z0 + 1) * self.n + x0],
            self.samples[(z0 + 1) * self.n + x0 + 1],
            tx,
        );
        mix(a, b, tz)
    }
}

/// Airport flatten: blend terrain to field elevation inside a radius,
/// with a smooth shoulder, as terra does for runways.
pub fn flatten<S: HeightSource>(
    src: &S,
    x: f64,
    z: f64,
    cx: f64,
    cz: f64,
    radius: f64,
    elevation: f32,
) -> f32 {
    let d = ((x - cx).powi(2) + (z - cz).powi(2)).sqrt();
    let t = smoothstep(radius as f32, (radius * 1.8) as f32, d as f32);
    mix(elevation, src.height(x, z), t)
}

#[derive(Clone, Copy, Debug)]
pub struct Node {
    pub level: u32,
    pub min_x: f64,
    pub min_z: f64,
    pub size: f64,
    /// 0 at the far edge of the level range, 1 fully morphed to parent.
    pub morph: f32,
}

pub struct Cdlod {
    pub levels: u32,
    pub root_size: f64,
    /// Range at which each level is used, finest last index 0.
    pub ranges: Vec<f64>,
}

impl Cdlod {
    pub fn new(levels: u32, root_size: f64, finest_range: f64) -> Self {
        let ranges = (0..levels)
            .map(|l| finest_range * 2f64.powi(l as i32))
            .collect();
        Self {
            levels,
            root_size,
            ranges,
        }
    }

    /// Select visible nodes around the camera, finest near, coarser far,
    /// CDLOD style: a node splits while the camera is inside the range
    /// of the next finer level.
    pub fn select(&self, cam_x: f64, cam_z: f64) -> Vec<Node> {
        let mut out = Vec::new();
        let half = self.root_size / 2.0;
        let root_level = self.levels - 1;
        self.visit(
            root_level,
            cam_x - half,
            cam_z - half,
            self.root_size,
            cam_x,
            cam_z,
            &mut out,
        );
        out
    }

    fn visit(
        &self,
        level: u32,
        min_x: f64,
        min_z: f64,
        size: f64,
        cam_x: f64,
        cam_z: f64,
        out: &mut Vec<Node>,
    ) {
        let cx = min_x + size / 2.0;
        let cz = min_z + size / 2.0;
        let dist = ((cam_x - cx).powi(2) + (cam_z - cz).powi(2)).sqrt();
        if level > 0 && dist < self.ranges[(level - 1) as usize] + size * 0.75 {
            let half = size / 2.0;
            for dz in 0..2 {
                for dx in 0..2 {
                    self.visit(
                        level - 1,
                        min_x + dx as f64 * half,
                        min_z + dz as f64 * half,
                        half,
                        cam_x,
                        cam_z,
                        out,
                    );
                }
            }
            return;
        }
        // morph factor: 0 inside 70 percent of range, 1 at range edge
        let range = self.ranges[level as usize];
        let morph = clamp(((dist / range) as f32 - 0.7) / 0.3, 0.0, 1.0);
        out.push(Node {
            level,
            min_x,
            min_z,
            size,
            morph,
        });
    }

    /// Patch mesh for one node, grid x grid vertices, heights morphed
    /// toward the parent grid by node.morph so level transitions do not pop.
    pub fn patch_mesh<S: HeightSource>(
        &self,
        src: &S,
        node: &Node,
        grid: usize,
    ) -> (Vec<Vec3>, Vec<u32>) {
        let mut verts = Vec::with_capacity(grid * grid);
        for gz in 0..grid {
            for gx in 0..grid {
                let fx = gx as f64 / (grid - 1) as f64;
                let fz = gz as f64 / (grid - 1) as f64;
                let x = node.min_x + fx * node.size;
                let z = node.min_z + fz * node.size;
                let mut h = src.height(x, z);
                if node.morph > 0.0 {
                    // parent grid keeps every second vertex
                    let px = node.min_x
                        + (fx * ((grid - 1) / 2) as f64).round() / ((grid - 1) / 2) as f64
                            * node.size;
                    let pz = node.min_z
                        + (fz * ((grid - 1) / 2) as f64).round() / ((grid - 1) / 2) as f64
                            * node.size;
                    h = mix(h, src.height(px, pz), node.morph);
                }
                verts.push(Vec3::new(x as f32, h, z as f32));
            }
        }
        let mut indices = Vec::with_capacity((grid - 1) * (grid - 1) * 6);
        for gz in 0..grid - 1 {
            for gx in 0..grid - 1 {
                let a = (gz * grid + gx) as u32;
                let b = a + 1;
                let c = a + grid as u32;
                let d = c + 1;
                indices.extend_from_slice(&[a, c, b, b, c, d]);
            }
        }
        (verts, indices)
    }

    pub fn normal<S: HeightSource>(src: &S, x: f64, z: f64, eps: f64) -> Vec3 {
        let hx = src.height(x + eps, z) - src.height(x - eps, z);
        let hz = src.height(x, z + eps) - src.height(x, z - eps);
        Vec3::new(-hx, 2.0 * eps as f32, -hz).norm()
    }

    /// Land cover colour by height, slope and moisture noise. Placeholder
    /// palette until imagery tiles land; structure matches terra layers.
    pub fn albedo<S: HeightSource>(src: &S, x: f64, z: f64) -> Vec3 {
        let h = src.height(x, z);
        let n = Self::normal(src, x, z, 24.0);
        let moisture = fbm2(x as f32 * 0.00008, z as f32 * 0.00008 + 9.0, 4);
        let sand = Vec3::new(0.76, 0.70, 0.52);
        let grass = Vec3::new(0.16, 0.32, 0.11).mix(Vec3::new(0.38, 0.36, 0.16), 1.0 - moisture);
        let forest = Vec3::new(0.10, 0.22, 0.10);
        let rock = Vec3::new(0.42, 0.40, 0.38);
        let snow = Vec3::new(0.92, 0.94, 0.97);
        let mut c = grass.mix(
            forest,
            smoothstep(0.45, 0.75, moisture) * smoothstep(700.0, 250.0, h),
        );
        c = c.mix(sand, smoothstep(3.5, 1.0, h));
        c = c.mix(rock, smoothstep(0.82, 0.55, n.y));
        c = c.mix(
            snow,
            smoothstep(1150.0, 1450.0, h) * smoothstep(0.45, 0.75, n.y),
        );
        if h < 0.0 {
            c = sand.mix(Vec3::new(0.20, 0.28, 0.24), smoothstep(0.0, -40.0, h));
        }
        c
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cdlod_selects_fine_near_coarse_far() {
        let c = Cdlod::new(8, 262_144.0, 3_000.0);
        let nodes = c.select(0.0, 0.0);
        assert!(nodes.len() > 40, "nodes {}", nodes.len());
        let finest = nodes.iter().map(|n| n.level).min().unwrap();
        let coarsest = nodes.iter().map(|n| n.level).max().unwrap();
        assert_eq!(finest, 0);
        assert!(coarsest >= 5, "coarsest {coarsest}");
        let tris: usize = nodes.len() * 32 * 32 * 2;
        assert!(tris < 400_000, "tris {tris}");
    }

    #[test]
    fn coast_has_sea_and_mountains() {
        let s = ProceduralCoast;
        assert!(s.height(-30_000.0, 0.0) < -50.0);
        let mut peak = 0.0f32;
        for i in 0..200 {
            peak = peak.max(s.height(6_000.0 + i as f64 * 90.0, i as f64 * 137.0));
        }
        assert!(peak > 500.0, "peak {peak}");
    }
}
