//! Runtime side of split animated parts. Bake writes one mesh per
//! part plus a `<name>.anim.json` manifest with keyframed delta
//! transforms per driver; this module reads the manifest and turns
//! an `AnimState` into one instance transform per part, so gear and
//! flaps move as geometry in `fly` and `view` at physics rates.

use crate::flight::AnimState;
use crate::msfs::Part;
use anyhow::{bail, Context, Result};
use glam::{Affine3A, Mat4, Quat, Vec3};
use serde_json::{json, Value};
use std::path::Path;

#[derive(Clone, Debug)]
pub struct AnimPart {
    pub mesh: String,
    pub driver: Option<String>,
    pub node: String,
    pub vertices: usize,
    pub triangles: usize,
    /// (driver value, delta from reference pose, model space)
    pub keys: Vec<(f32, Mat4)>,
}

#[derive(Clone, Debug, Default)]
pub struct AnimRig {
    pub parts: Vec<AnimPart>,
}

pub fn driver_value(driver: &str, anim: &AnimState) -> f32 {
    (match driver {
        "gear" => anim.gear,
        "flaps" => anim.flaps,
        "elevator" => anim.elevator,
        "aileron" => anim.aileron,
        "rudder" => anim.rudder,
        "spoilers" => anim.spoilers,
        "steering" => anim.steering,
        _ => 0.0,
    }) as f32
}

impl AnimPart {
    /// Delta transform at a driver value, interpolated between the
    /// baked keys. Rotation slerps; mirrored parts (negative
    /// determinant, MSFS left/right nodes) lerp the matrix instead,
    /// since TRS decomposition would drop the reflection.
    pub fn delta(&self, value: f32) -> Affine3A {
        if self.keys.len() < 2 {
            return self
                .keys
                .first()
                .map(|(_, m)| Affine3A::from_mat4(*m))
                .unwrap_or(Affine3A::IDENTITY);
        }
        let value = value.clamp(self.keys[0].0, self.keys[self.keys.len() - 1].0);
        let upper = self
            .keys
            .partition_point(|(t, _)| *t <= value)
            .clamp(1, self.keys.len() - 1);
        let (t0, m0) = self.keys[upper - 1];
        let (t1, m1) = self.keys[upper];
        let frac = if t1 - t0 > 1e-6 {
            (value - t0) / (t1 - t0)
        } else {
            0.0
        };
        if m0.determinant() < 0.0 || m1.determinant() < 0.0 {
            let a = m0.to_cols_array();
            let b = m1.to_cols_array();
            let mut cols = [0.0f32; 16];
            for i in 0..16 {
                cols[i] = a[i] + (b[i] - a[i]) * frac;
            }
            return Affine3A::from_mat4(Mat4::from_cols_array(&cols));
        }
        let (s0, r0, p0) = m0.to_scale_rotation_translation();
        let (s1, r1, p1) = m1.to_scale_rotation_translation();
        let rotation: Quat = r0.slerp(r1, frac);
        let scale: Vec3 = s0.lerp(s1, frac);
        let translation: Vec3 = p0.lerp(p1, frac);
        Affine3A::from_scale_rotation_translation(scale, rotation, translation)
    }

    pub fn transform(&self, anim: &AnimState) -> Affine3A {
        match &self.driver {
            Some(driver) => self.delta(driver_value(driver, anim)),
            None => Affine3A::IDENTITY,
        }
    }
}

impl AnimRig {
    pub fn load(path: &Path) -> Result<Self> {
        let bytes = std::fs::read(path).with_context(|| format!("reading {path:?}"))?;
        let root: Value = serde_json::from_slice(&bytes).context("anim manifest JSON")?;
        Self::from_json(&root)
    }

    pub fn from_json(root: &Value) -> Result<Self> {
        if root.get("version").and_then(Value::as_u64) != Some(1) {
            bail!("anim manifest version is not 1");
        }
        let mut parts = Vec::new();
        for part in root
            .get("parts")
            .and_then(Value::as_array)
            .context("anim manifest has no parts")?
        {
            let mut keys = Vec::new();
            for key in part
                .get("keys")
                .and_then(Value::as_array)
                .context("anim part has no keys")?
            {
                let pair = key.as_array().context("anim key is not a pair")?;
                let t = pair[0].as_f64().context("anim key time")? as f32;
                let cols: Vec<f32> = pair[1]
                    .as_array()
                    .context("anim key matrix")?
                    .iter()
                    .map(|v| v.as_f64().unwrap_or(0.0) as f32)
                    .collect();
                if cols.len() != 16 {
                    bail!("anim key matrix has {} entries, want 16", cols.len());
                }
                let mut array = [0.0f32; 16];
                array.copy_from_slice(&cols);
                keys.push((t, Mat4::from_cols_array(&array)));
            }
            keys.sort_by(|a, b| a.0.total_cmp(&b.0));
            parts.push(AnimPart {
                mesh: part
                    .get("mesh")
                    .and_then(Value::as_str)
                    .context("anim part mesh")?
                    .to_owned(),
                driver: part
                    .get("driver")
                    .and_then(Value::as_str)
                    .map(str::to_owned),
                node: part
                    .get("node")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_owned(),
                vertices: part.get("vertices").and_then(Value::as_u64).unwrap_or(0) as usize,
                triangles: part.get("triangles").and_then(Value::as_u64).unwrap_or(0) as usize,
                keys,
            });
        }
        if parts.is_empty() {
            bail!("anim manifest has no parts");
        }
        Ok(Self { parts })
    }
}

/// Manifest for a split bake. Part meshes are `<model>-<part>.mesh`
/// in the same cache dir; the manifest sits beside them.
pub fn manifest_json(model: &str, parts: &[Part]) -> Value {
    json!({
        "version": 1,
        "model": model,
        "parts": parts.iter().map(|part| json!({
            "mesh": format!("{model}-{}", part.name),
            "driver": part.driver,
            "node": part.node,
            "vertices": part.vertices,
            "triangles": part.triangles,
            "keys": part.keys.iter().map(|(t, m)| json!([t, m.to_cols_array()])).collect::<Vec<_>>(),
        })).collect::<Vec<_>>(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rig() -> AnimRig {
        // gear part rotating 90 degrees about z over driver 0..1,
        // baked at reference driver 1 (identity key there)
        let keys: Vec<Value> = (0..=10)
            .map(|i| {
                let v = i as f32 / 10.0;
                let m = Mat4::from_rotation_z((1.0 - v) * std::f32::consts::FRAC_PI_2);
                json!([v, m.to_cols_array()])
            })
            .collect();
        AnimRig::from_json(&json!({
            "version": 1,
            "parts": [
                {"mesh": "m-body", "driver": null, "node": "body",
                 "vertices": 3, "triangles": 1, "keys": [[0.0, Mat4::IDENTITY.to_cols_array()]]},
                {"mesh": "m-gear-leg", "driver": "gear", "node": "leg",
                 "vertices": 3, "triangles": 1, "keys": keys},
            ],
        }))
        .unwrap()
    }

    #[test]
    fn delta_interpolates_driver() {
        let rig = rig();
        let gear = &rig.parts[1];
        let down = gear.delta(1.0).transform_point3(Vec3::X);
        assert!((down - Vec3::X).length() < 1e-5, "down {down}");
        let up = gear.delta(0.0).transform_point3(Vec3::X);
        assert!((up - Vec3::Y).length() < 1e-5, "up {up}");
        let half = gear.delta(0.5).transform_point3(Vec3::X);
        let expect = Vec3::new(0.5f32.sqrt(), 0.5f32.sqrt(), 0.0);
        assert!((half - expect).length() < 1e-4, "half {half}");
        // clamped outside the key range, body never moves
        assert!((gear.delta(2.0).transform_point3(Vec3::X) - Vec3::X).length() < 1e-5);
        let anim = AnimState {
            gear: 0.0,
            flaps: 1.0,
            ..Default::default()
        };
        assert_eq!(rig.parts[0].transform(&anim), Affine3A::IDENTITY);
        assert!((gear.transform(&anim).transform_point3(Vec3::X) - Vec3::Y).length() < 1e-5);
    }
}
