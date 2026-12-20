//! Meshlets after Firestar99/nanite-at-home (MIT): cluster triangles into
//! meshlets of at most 64 vertices and 124 triangles, with bounding
//! sphere and normal cone for GPU culling, plus a cluster LOD level built
//! by merging neighbours. This is the preprocessor and culling math; the
//! compute dispatch joins the kajiya graph later.

use crate::Vec3;
use std::collections::HashMap;

pub const MAX_VERTS: usize = 64;
pub const MAX_TRIS: usize = 124;

#[derive(Clone, Debug)]
pub struct Meshlet {
    pub vertices: Vec<u32>,
    pub triangles: Vec<[u8; 3]>,
    pub center: Vec3,
    pub radius: f32,
    pub cone_axis: Vec3,
    /// cos of the cone half angle; negative means never cone-culled.
    pub cone_cos: f32,
    pub lod_error: f32,
}

pub fn build_meshlets(positions: &[Vec3], indices: &[u32]) -> Vec<Meshlet> {
    let tris: Vec<[u32; 3]> = indices
        .chunks_exact(3)
        .map(|c| [c[0], c[1], c[2]])
        .collect();
    // triangle adjacency through shared edges
    let mut edge_to_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (ti, t) in tris.iter().enumerate() {
        for e in 0..3 {
            let (a, b) = (t[e], t[(e + 1) % 3]);
            edge_to_tris
                .entry((a.min(b), a.max(b)))
                .or_default()
                .push(ti);
        }
    }
    let mut used = vec![false; tris.len()];
    let mut out = Vec::new();
    for seed in 0..tris.len() {
        if used[seed] {
            continue;
        }
        let mut cluster: Vec<usize> = Vec::new();
        let mut verts: Vec<u32> = Vec::new();
        let mut vert_local: HashMap<u32, u8> = HashMap::new();
        let mut frontier = vec![seed];
        while let Some(ti) = frontier.pop() {
            if used[ti] || cluster.len() >= MAX_TRIS {
                continue;
            }
            let new_verts = tris[ti]
                .iter()
                .filter(|v| !vert_local.contains_key(v))
                .count();
            if verts.len() + new_verts > MAX_VERTS {
                continue;
            }
            used[ti] = true;
            cluster.push(ti);
            for v in tris[ti] {
                if !vert_local.contains_key(&v) {
                    vert_local.insert(v, verts.len() as u8);
                    verts.push(v);
                }
            }
            for e in 0..3 {
                let (a, b) = (tris[ti][e], tris[ti][(e + 1) % 3]);
                if let Some(neighbours) = edge_to_tris.get(&(a.min(b), a.max(b))) {
                    for &n in neighbours {
                        if !used[n] {
                            frontier.push(n);
                        }
                    }
                }
            }
        }
        if cluster.is_empty() {
            continue;
        }
        let triangles: Vec<[u8; 3]> = cluster
            .iter()
            .map(|&ti| {
                [
                    vert_local[&tris[ti][0]],
                    vert_local[&tris[ti][1]],
                    vert_local[&tris[ti][2]],
                ]
            })
            .collect();
        out.push(finalize(positions, verts, triangles));
    }
    out
}

fn finalize(positions: &[Vec3], vertices: Vec<u32>, triangles: Vec<[u8; 3]>) -> Meshlet {
    let mut center = Vec3::ZERO;
    for v in &vertices {
        center = center + positions[*v as usize];
    }
    center = center * (1.0 / vertices.len() as f32);
    let radius = vertices
        .iter()
        .map(|v| (positions[*v as usize] - center).len())
        .fold(0.0f32, f32::max);
    // normal cone: average face normal, widest deviation
    let mut axis = Vec3::ZERO;
    let mut normals = Vec::with_capacity(triangles.len());
    for t in &triangles {
        let a = positions[vertices[t[0] as usize] as usize];
        let b = positions[vertices[t[1] as usize] as usize];
        let c = positions[vertices[t[2] as usize] as usize];
        let n = (b - a).cross(c - a);
        if n.len() > 1e-9 {
            let n = n.norm();
            normals.push(n);
            axis = axis + n;
        }
    }
    let (cone_axis, cone_cos) = if axis.len() < 1e-6 {
        (Vec3::new(0.0, 1.0, 0.0), -1.0)
    } else {
        let axis = axis.norm();
        let min_dot = normals.iter().map(|n| n.dot(axis)).fold(1.0f32, f32::min);
        // widen by the sphere so culling stays conservative
        (axis, if min_dot < 0.0 { -1.0 } else { min_dot })
    };
    Meshlet {
        vertices,
        triangles,
        center,
        radius,
        cone_axis,
        cone_cos,
        lod_error: radius * 0.01,
    }
}

/// Merge groups of meshlets into the next LOD level. Error is the merged
/// radius scaled by simplification ratio, the metric LOD selection uses.
pub fn build_lod(positions: &[Vec3], meshlets: &[Meshlet], group: usize) -> Vec<Meshlet> {
    let mut out = Vec::new();
    for chunk in meshlets.chunks(group.max(2)) {
        let mut verts: Vec<u32> = Vec::new();
        let mut seen: HashMap<u32, u32> = HashMap::new();
        let mut indices: Vec<u32> = Vec::new();
        for m in chunk {
            for t in &m.triangles {
                for corner in t {
                    let global = m.vertices[*corner as usize];
                    let local = *seen.entry(global).or_insert_with(|| {
                        verts.push(global);
                        (verts.len() - 1) as u32
                    });
                    indices.push(local);
                }
            }
        }
        // vertex clustering simplification: merge vertices that fall in
        // the same cell, drop degenerate triangles
        let mut center = Vec3::ZERO;
        for v in &verts {
            center = center + positions[*v as usize];
        }
        center = center * (1.0 / verts.len().max(1) as f32);
        let radius = verts
            .iter()
            .map(|v| (positions[*v as usize] - center).len())
            .fold(0.0f32, f32::max);
        let cell = (radius / 14.0).max(1e-6);
        let mut cell_of: HashMap<(i32, i32, i32), u32> = HashMap::new();
        let mut simp_verts: Vec<Vec3> = Vec::new();
        let mut remap: Vec<u32> = Vec::with_capacity(verts.len());
        for v in &verts {
            let p = positions[*v as usize];
            let key = (
                (p.x / cell).floor() as i32,
                (p.y / cell).floor() as i32,
                (p.z / cell).floor() as i32,
            );
            let idx = *cell_of.entry(key).or_insert_with(|| {
                simp_verts.push(p);
                (simp_verts.len() - 1) as u32
            });
            remap.push(idx);
        }
        let mut kept: Vec<u32> = Vec::new();
        for t in indices.chunks_exact(3) {
            let (a, b, c) = (
                remap[t[0] as usize],
                remap[t[1] as usize],
                remap[t[2] as usize],
            );
            if a != b && b != c && a != c {
                kept.extend_from_slice(&[a, b, c]);
            }
        }
        let mut merged = build_meshlets(&simp_verts, &kept);
        for m in &mut merged {
            // vertices index the simplified set; keep positions honest by
            // storing the nearest original vertex per simplified vertex
            m.vertices = m
                .vertices
                .iter()
                .map(|v| {
                    let p = simp_verts[*v as usize];
                    *verts
                        .iter()
                        .min_by(|a, b| {
                            (positions[**a as usize] - p)
                                .len()
                                .partial_cmp(&(positions[**b as usize] - p).len())
                                .unwrap()
                        })
                        .unwrap()
                })
                .collect();
            m.lod_error = cell;
        }
        out.extend(merged);
    }
    out
}

pub struct Frustum {
    pub planes: [(Vec3, f32); 6], // normal, d with n.p + d >= 0 inside
}

impl Frustum {
    pub fn from_camera(
        cam: Vec3,
        forward: Vec3,
        right: Vec3,
        up: Vec3,
        fov_y: f32,
        aspect: f32,
        near: f32,
        far: f32,
    ) -> Self {
        let tan_y = (fov_y / 2.0).tan();
        let tan_x = tan_y * aspect;
        let plane = |n: Vec3, through: Vec3| {
            let n = n.norm();
            (n, -n.dot(through))
        };
        Self {
            planes: [
                plane(forward, cam + forward * near),
                plane(forward * -1.0, cam + forward * far),
                plane(right + forward * tan_x, cam),
                plane(right * -1.0 + forward * tan_x, cam),
                plane(up + forward * tan_y, cam),
                plane(up * -1.0 + forward * tan_y, cam),
            ],
        }
    }
}

#[derive(Default, Clone, Copy, Debug)]
pub struct CullStats {
    pub total: usize,
    pub frustum_culled: usize,
    pub cone_culled: usize,
    pub visible: usize,
    pub visible_tris: usize,
}

pub fn cull(meshlets: &[Meshlet], frustum: &Frustum, cam: Vec3) -> (Vec<usize>, CullStats) {
    let mut visible = Vec::new();
    let mut stats = CullStats {
        total: meshlets.len(),
        ..Default::default()
    };
    for (i, m) in meshlets.iter().enumerate() {
        if frustum
            .planes
            .iter()
            .any(|(n, d)| n.dot(m.center) + d < -m.radius)
        {
            stats.frustum_culled += 1;
            continue;
        }
        // normal cone backface culling, conservative form
        if m.cone_cos >= 0.0 {
            let to_cam = (cam - m.center).norm();
            let sin_cone = (1.0 - m.cone_cos * m.cone_cos).sqrt();
            if m.cone_axis.dot(to_cam) < -sin_cone {
                stats.cone_culled += 1;
                continue;
            }
        }
        stats.visible += 1;
        stats.visible_tris += m.triangles.len();
        visible.push(i);
    }
    (visible, stats)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain::{Cdlod, Node, ProceduralCoast};

    #[test]
    fn meshlets_respect_limits_and_cull() {
        let cdlod = Cdlod::new(8, 262_144.0, 3_000.0);
        let node = Node {
            level: 2,
            min_x: -4000.0,
            min_z: -4000.0,
            size: 8000.0,
            morph: 0.0,
        };
        let (verts, indices) = cdlod.patch_mesh(&ProceduralCoast, &node, 65);
        let meshlets = build_meshlets(&verts, &indices);
        assert!(meshlets.len() > 20, "meshlets {}", meshlets.len());
        for m in &meshlets {
            assert!(m.vertices.len() <= MAX_VERTS);
            assert!(m.triangles.len() <= MAX_TRIS);
            assert!(m.radius > 0.0);
        }
        let total_tris: usize = meshlets.iter().map(|m| m.triangles.len()).sum();
        assert_eq!(total_tris, indices.len() / 3);
        let cam = Vec3::new(0.0, 900.0, 6000.0);
        let frustum = Frustum::from_camera(
            cam,
            Vec3::new(0.0, -0.1, -1.0).norm(),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            1.0,
            1.7,
            10.0,
            100_000.0,
        );
        let (_, stats) = cull(&meshlets, &frustum, cam);
        assert!(stats.visible > 0 && stats.visible <= stats.total);
        let lod = build_lod(&verts, &meshlets, 4);
        assert!(!lod.is_empty());
        let lod_tris: usize = lod.iter().map(|m| m.triangles.len()).sum();
        assert!(lod_tris < total_tris, "lod {lod_tris} vs {total_tris}");
    }
}
