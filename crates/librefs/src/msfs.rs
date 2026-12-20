//! MSFS optimized glTF preprocessing into the kajiya mesh format.
//!
//! Stock kajiya bake goes through the `gltf` crate, which rejects MSFS
//! models: textures carry only `MSFT_texture_dds` sources (missing field
//! `source`), normals and tangents are i8, UVs and colours are float16
//! bit patterns in 16-bit accessors without the normalized flag, and
//! each material group is a slice of one shared index buffer described
//! by `extras.ASOBO_primitive` (StartIndex, PrimitiveCount,
//! BaseVertexIndex), wound opposite the vertex normals. This loader
//! reads the JSON directly and emits a kajiya `TriangleMesh`, so the
//! existing pack and image pipeline bakes it unchanged. Textures are
//! resolved beside the model and in the sibling TEXTURE folder, the
//! layout MSFS packages use. Skinning bakes in bind pose, which for
//! the FBW A320 is gear up. Named glTF animations can be posed at a
//! normalized time through `LoadOptions::pose`, which is how gear
//! down, flaps, doors and cockpit levers get baked until behavior
//! XML drives them live. `load_msfs_gltf_split` goes further: it
//! splits the model into one part per animated node (gear legs,
//! doors, flap and slat segments) baked at a reference pose, each
//! with keyframed delta transforms, so the renderer moves parts as
//! instances from the live animation state instead of rebaking.

use anyhow::{bail, Context, Result};
use glam::{Mat4, Quat, Vec3, Vec4};
use kajiya_asset::image::ImageSource;
use kajiya_asset::mesh::{
    MeshMaterial, MeshMaterialFlags, MeshMaterialMap, TexCompressionMode, TexGamma, TexParams,
    TriangleMesh,
};
use serde_json::Value;
use std::collections::HashMap;
use std::path::{Path, PathBuf};

#[derive(Debug, Default)]
pub struct Stats {
    pub vertices: usize,
    pub triangles: usize,
    pub materials: usize,
    pub maps: usize,
    pub skipped_primitives: usize,
    pub missing_textures: usize,
    pub posed_animations: usize,
    pub display_surfaces_bound: usize,
    pub missing_animations: Vec<String>,
    pub bounds_min: [f32; 3],
    pub bounds_max: [f32; 3],
}

#[derive(Debug, Default, Clone)]
pub struct LoadOptions {
    /// Animation name to normalized time in 0..=1 over its key range.
    pub pose: Vec<(String, f32)>,
    /// Material isolation switches for render debugging.
    pub no_comp: bool,
    pub white_albedo: bool,
    pub no_normal: bool,
    /// Node name prefixes to skip with their subtree. Ground
    /// equipment hangs under gear nodes with cancel transforms and
    /// is visibility gated by behavior XML, so a posed bake without
    /// that gating swings cones and cables off the airframe.
    pub hide_node_prefixes: Vec<String>,
    /// Skip alpha-blend primitives entirely (diagnostic). Blend
    /// shells such as livery and decals sit millimetres over the
    /// airframe and cast patchy shadows through the opaque BLAS.
    pub drop_blend: bool,
    /// Painted VC display surfaces by material name, from the
    /// gauge host. The material name is the panel.cfg texture
    /// name; the image binds as albedo and emissive so the
    /// display reads lit in the cockpit.
    pub display_textures: Vec<(String, PathBuf)>,
}

pub struct Loaded {
    pub mesh: TriangleMesh,
    pub stats: Stats,
}

/// One named animation driven by a live fraction (gear, flaps).
/// Normalized animation time is `offset + driver * scale`; geometry
/// bakes at `reference`, the driver value the part keys are relative
/// to. Gear on the FBW A320: scale 0.8 (down is frame 160 of 200),
/// reference 1.0, so a parked aircraft bakes gear down and the keys
/// swing it up as the driver falls to 0.
#[derive(Clone, Debug)]
pub struct SplitAnim {
    pub driver: String,
    pub animation: String,
    pub scale: f32,
    pub offset: f32,
    pub reference: f32,
}

impl SplitAnim {
    pub fn normalized(&self, driver: f32) -> f32 {
        (self.offset + driver * self.scale).clamp(0.0, 1.0)
    }
}

/// Gear plus flap and slat split for MSFS airliners, animation names
/// and the 0.8 gear down frame verified against the FlyByWire A32NX
/// model and behavior XML. Missing animations are reported in stats
/// and simply produce no parts, so other models degrade to body only
/// for the drivers they do not have.
pub fn gear_flap_split() -> Vec<SplitAnim> {
    let mut out = Vec::new();
    for animation in ["c_gear", "l_gear", "r_gear"] {
        out.push(SplitAnim {
            driver: "gear".into(),
            animation: animation.into(),
            scale: 0.8,
            offset: 0.0,
            reference: 1.0,
        });
    }
    for animation in [
        "l_flap_percent_key",
        "r_flap_percent_key",
        "l_slat_percent_key",
        "r_slat_percent_key",
    ] {
        out.push(SplitAnim {
            driver: "flaps".into(),
            animation: animation.into(),
            scale: 1.0,
            offset: 0.0,
            reference: 0.0,
        });
    }
    out
}

/// One baked part: the static body (driver None) or the geometry of
/// one animated node. Keys are (driver value, delta transform from
/// the reference pose in model space), sampled every 0.1 of driver
/// travel; the renderer interpolates between them.
pub struct Part {
    pub name: String,
    pub driver: Option<String>,
    pub node: String,
    pub mesh: TriangleMesh,
    pub vertices: usize,
    pub triangles: usize,
    pub keys: Vec<(f32, Mat4)>,
}

pub struct SplitLoaded {
    pub parts: Vec<Part>,
    pub stats: Stats,
}

fn sanitize_node_name(name: &str) -> String {
    name.chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect()
}

fn array<'a>(value: &'a Value, key: &str) -> &'a [Value] {
    value
        .get(key)
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[])
}

fn fixed<const N: usize>(value: Option<&Value>, fallback: [f32; N]) -> [f32; N] {
    let mut out = fallback;
    if let Some(items) = value.and_then(Value::as_array) {
        for (slot, item) in out.iter_mut().zip(items) {
            *slot = item.as_f64().unwrap_or(*slot as f64) as f32;
        }
    }
    out
}

fn half_to_f32(bits: u16) -> f32 {
    let sign = if bits >> 15 == 1 { -1.0 } else { 1.0 };
    let exponent = ((bits >> 10) & 0x1f) as i32;
    let fraction = (bits & 0x3ff) as f32;
    let value = match exponent {
        0 => fraction / 16777216.0,
        31 => {
            if fraction == 0.0 {
                f32::INFINITY
            } else {
                f32::NAN
            }
        }
        _ => (1.0 + fraction / 1024.0) * 2.0f32.powi(exponent - 15),
    };
    sign * value
}

struct Accessors<'a> {
    root: &'a Value,
    buffers: Vec<Vec<u8>>,
    optimized: bool,
}

impl Accessors<'_> {
    fn layout(&self, index: usize) -> Result<(&Value, usize, usize, usize, usize)> {
        let accessor = array(self.root, "accessors")
            .get(index)
            .with_context(|| format!("accessor {index} missing"))?;
        let view_index = accessor
            .get("bufferView")
            .and_then(Value::as_u64)
            .context("sparse or viewless accessor unsupported")? as usize;
        let view = array(self.root, "bufferViews")
            .get(view_index)
            .with_context(|| format!("bufferView {view_index} missing"))?;
        let component = accessor
            .get("componentType")
            .and_then(Value::as_u64)
            .unwrap_or(5126) as usize;
        let components = match accessor.get("type").and_then(Value::as_str) {
            Some("SCALAR") => 1,
            Some("VEC2") => 2,
            Some("VEC3") => 3,
            Some("VEC4") => 4,
            Some("MAT4") => 16,
            other => bail!("accessor type {:?} unsupported", other),
        };
        let component_size = match component {
            5120 | 5121 => 1,
            5122 | 5123 => 2,
            5125 | 5126 => 4,
            other => bail!("componentType {} unsupported", other),
        };
        let stride = view
            .get("byteStride")
            .and_then(Value::as_u64)
            .map(|v| v as usize)
            .unwrap_or(components * component_size);
        let start = view.get("byteOffset").and_then(Value::as_u64).unwrap_or(0) as usize
            + accessor
                .get("byteOffset")
                .and_then(Value::as_u64)
                .unwrap_or(0) as usize;
        Ok((accessor, component, components, stride, start))
    }

    fn buffer_of(&self, index: usize) -> Result<&[u8]> {
        let accessor = &array(self.root, "accessors")[index];
        let view_index = accessor["bufferView"].as_u64().unwrap_or(0) as usize;
        let view = &array(self.root, "bufferViews")[view_index];
        let buffer_index = view.get("buffer").and_then(Value::as_u64).unwrap_or(0) as usize;
        self.buffers
            .get(buffer_index)
            .map(Vec::as_slice)
            .with_context(|| format!("buffer {buffer_index} missing"))
    }

    fn count(&self, index: usize) -> usize {
        array(self.root, "accessors")[index]
            .get("count")
            .and_then(Value::as_u64)
            .unwrap_or(0) as usize
    }

    /// Attribute rows as f32, applying the MSFS optimized encodings:
    /// i8 normals and tangents scale by 127, 16-bit UVs and colours are
    /// float16, byte colours in signed accessors are unsigned.
    fn read_attribute(&self, index: usize, attribute: &str) -> Result<Vec<Vec<f32>>> {
        let (accessor, component, components, stride, start) = self.layout(index)?;
        let buffer = self.buffer_of(index)?;
        let count = self.count(index);
        let component_size = match component {
            5120 | 5121 => 1,
            5122 | 5123 => 2,
            _ => 4,
        };
        let half = self.optimized
            && matches!(attribute, "TEXCOORD_0" | "TEXCOORD_1" | "COLOR_0")
            && matches!(component, 5122 | 5123);
        let optimized = self.optimized
            && matches!(
                attribute,
                "NORMAL" | "TANGENT" | "TEXCOORD_0" | "TEXCOORD_1" | "COLOR_0"
            )
            && component != 5126;
        let normalized = (optimized && !half)
            || accessor
                .get("normalized")
                .and_then(Value::as_bool)
                .unwrap_or(false);
        let mut out = Vec::with_capacity(count);
        for item in 0..count {
            let base = start + item * stride;
            let mut row = Vec::with_capacity(components);
            for part in 0..components {
                let at = base + part * component_size;
                let bytes = buffer
                    .get(at..at + component_size)
                    .context("accessor reads past buffer")?;
                let value = match component {
                    5120 if optimized && attribute == "COLOR_0" => bytes[0] as f32 / 255.0,
                    5120 => (bytes[0] as i8) as f32 / if normalized { 127.0 } else { 1.0 },
                    5121 => bytes[0] as f32 / if normalized { 255.0 } else { 1.0 },
                    5122 if half => half_to_f32(u16::from_le_bytes(bytes.try_into().unwrap())),
                    5122 => {
                        i16::from_le_bytes(bytes.try_into().unwrap()) as f32
                            / if normalized { 32767.0 } else { 1.0 }
                    }
                    5123 if half => half_to_f32(u16::from_le_bytes(bytes.try_into().unwrap())),
                    5123 => {
                        u16::from_le_bytes(bytes.try_into().unwrap()) as f32
                            / if normalized { 65535.0 } else { 1.0 }
                    }
                    5125 => u32::from_le_bytes(bytes.try_into().unwrap()) as f32,
                    _ => f32::from_le_bytes(bytes.try_into().unwrap()),
                };
                row.push(if normalized {
                    value.clamp(-1.0, 1.0)
                } else {
                    value
                });
            }
            out.push(row);
        }
        Ok(out)
    }

    fn read_indices(&self, index: usize) -> Result<Vec<u32>> {
        let (_, component, _, stride, start) = self.layout(index)?;
        let buffer = self.buffer_of(index)?;
        let count = self.count(index);
        let size = match component {
            5121 => 1,
            5123 => 2,
            5125 => 4,
            other => bail!("index componentType {} unsupported", other),
        };
        let mut out = Vec::with_capacity(count);
        for item in 0..count {
            let at = start + item * stride;
            let bytes = buffer.get(at..at + size).context("indices past buffer")?;
            out.push(match component {
                5121 => bytes[0] as u32,
                5123 => u16::from_le_bytes(bytes.try_into().unwrap()) as u32,
                _ => u32::from_le_bytes(bytes.try_into().unwrap()),
            });
        }
        Ok(out)
    }
}

fn parse_document(bytes: &[u8]) -> Result<(Value, Option<Vec<u8>>)> {
    if bytes.len() >= 12 && &bytes[..4] == b"glTF" {
        let mut offset = 12usize;
        let mut json = None;
        let mut bin = None;
        while offset + 8 <= bytes.len() {
            let length = u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap()) as usize;
            let kind = &bytes[offset + 4..offset + 8];
            let chunk = bytes
                .get(offset + 8..offset + 8 + length)
                .context("GLB chunk past end")?;
            match kind {
                b"JSON" => {
                    let chunk = match chunk.iter().rposition(|byte| *byte != 0) {
                        Some(last) => &chunk[..=last],
                        None => chunk,
                    };
                    json = Some(serde_json::from_slice(chunk).context("GLB JSON")?);
                }
                b"BIN\0" => bin = Some(chunk.to_vec()),
                _ => {}
            }
            offset += 8 + length;
        }
        Ok((json.context("GLB has no JSON chunk")?, bin))
    } else {
        Ok((serde_json::from_slice(bytes).context("glTF JSON")?, None))
    }
}

struct TextureSearch {
    dirs: Vec<PathBuf>,
    by_lower_name: HashMap<String, PathBuf>,
}

impl TextureSearch {
    fn new(model_dir: &Path, extra: &[PathBuf]) -> Self {
        let mut dirs = vec![model_dir.to_path_buf()];
        if let Some(parent) = model_dir.parent() {
            dirs.push(parent.join("TEXTURE"));
            dirs.push(parent.join("texture"));
        }
        dirs.extend(extra.iter().cloned());
        let mut by_lower_name = HashMap::new();
        for dir in &dirs {
            if let Ok(entries) = std::fs::read_dir(dir) {
                for entry in entries.flatten() {
                    by_lower_name
                        .entry(entry.file_name().to_string_lossy().to_lowercase())
                        .or_insert_with(|| entry.path());
                }
            }
        }
        Self {
            dirs,
            by_lower_name,
        }
    }

    fn find(&self, uri: &str) -> Option<PathBuf> {
        let name = Path::new(uri).file_name()?.to_string_lossy().into_owned();
        for dir in &self.dirs {
            let candidate = dir.join(&name);
            if candidate.is_file() {
                return Some(candidate);
            }
        }
        self.by_lower_name.get(&name.to_lowercase()).cloned()
    }
}

fn texture_uri(root: &Value, holder: Option<&Value>) -> Option<String> {
    let index = holder?.get("index")?.as_u64()? as usize;
    let texture = array(root, "textures").get(index)?;
    let source = texture
        .get("extensions")
        .and_then(|ext| ext.get("MSFT_texture_dds"))
        .and_then(|dds| dds.get("source"))
        .and_then(Value::as_u64)
        .or_else(|| texture.get("source").and_then(Value::as_u64))? as usize;
    array(root, "images")
        .get(source)?
        .get("uri")?
        .as_str()
        .map(str::to_owned)
}

const DEFAULT_MAP_TRANSFORM: [f32; 6] = [1.0, 0.0, 0.0, 1.0, 0.0, 0.0];

fn placeholder(values: [u8; 4]) -> MeshMaterialMap {
    MeshMaterialMap::Placeholder(values)
}

fn image_map(
    path: PathBuf,
    gamma: TexGamma,
    compression: TexCompressionMode,
    swizzle: Option<[usize; 4]>,
) -> MeshMaterialMap {
    MeshMaterialMap::Image {
        source: ImageSource::File(path),
        params: TexParams {
            gamma,
            use_mips: true,
            compression,
            channel_swizzle: swizzle,
        },
    }
}

/// Append one glTF material to the mesh, returning its material index.
/// Maps are appended in kajiya order: normal, spec, albedo, emissive.
/// The MSFS COMP texture is occlusion, roughness, metallic; the spec
/// swizzle puts roughness in x and metallic in y, where the kajiya
/// shader reads them.
fn push_material(
    mesh: &mut TriangleMesh,
    root: &Value,
    material: &Value,
    textures: &TextureSearch,
    options: &LoadOptions,
    stats: &mut Stats,
) -> u32 {
    let pbr = material.get("pbrMetallicRoughness");
    let mut resolve = |holder: Option<&Value>| -> Option<PathBuf> {
        let uri = texture_uri(root, holder)?;
        match textures.find(&uri) {
            Some(path) => Some(path),
            None => {
                stats.missing_textures += 1;
                None
            }
        }
    };
    let albedo = if options.white_albedo {
        None
    } else {
        resolve(pbr.and_then(|p| p.get("baseColorTexture")))
    };
    let comp = if options.no_comp {
        None
    } else {
        resolve(pbr.and_then(|p| p.get("metallicRoughnessTexture")))
    };
    let normal = if options.no_normal {
        None
    } else {
        resolve(material.get("normalTexture"))
    };
    let emissive_tex = resolve(material.get("emissiveTexture"));
    // VC display surfaces carry no texture of their own: panel.cfg
    // names them by material and the gauge host paints them. Until
    // that host exists they are dark glass, not white cards.
    // LOD00 tags them Collision, LOD02 drops the tag; a material
    // with no maps at all is a painted surface either way.
    let is_display = pbr.and_then(|p| p.get("baseColorTexture")).is_none()
        && pbr
            .and_then(|p| p.get("metallicRoughnessTexture"))
            .is_none()
        && material.get("normalTexture").is_none()
        && material.get("emissiveTexture").is_none();

    let normal_map = match normal {
        Some(path) => image_map(path, TexGamma::Linear, TexCompressionMode::Rg, None),
        None => placeholder([127, 127, 255, 255]),
    };
    let spec_map = match comp {
        Some(path) => image_map(
            path,
            TexGamma::Linear,
            TexCompressionMode::Rg,
            Some([1, 2, 0, 3]),
        ),
        None => placeholder([255, 255, 127, 255]),
    };
    let material_name = material.get("name").and_then(Value::as_str).unwrap_or("");
    let display_tex = options
        .display_textures
        .iter()
        .find(|(name, _)| name == material_name)
        .map(|(_, path)| path.clone());
    let bound_display = display_tex.is_some();
    if bound_display {
        stats.display_surfaces_bound += 1;
    }
    let albedo_map = match display_tex.clone().or(albedo) {
        Some(path) => image_map(path, TexGamma::Srgb, TexCompressionMode::Rgba, None),
        None => placeholder([255, 255, 255, 255]),
    };
    let emissive_map = match display_tex.or(emissive_tex) {
        Some(path) => image_map(path, TexGamma::Srgb, TexCompressionMode::Rgba, None),
        None => placeholder([255, 255, 255, 255]),
    };

    let has_comp = !matches!(spec_map, MeshMaterialMap::Placeholder(_));
    let factor = |name: &str, fallback: f32| {
        pbr.and_then(|p| p.get(name))
            .and_then(Value::as_f64)
            .map(|v| v as f32)
            .unwrap_or(fallback)
    };
    // MSFS materials omit the factors and let COMP drive them. Without
    // a COMP texture the glTF defaults (metal 1) would make paint a
    // mirror, so fall back to painted dielectric instead.
    let roughness_mult = if options.no_comp {
        0.35
    } else if bound_display {
        0.35
    } else if is_display {
        0.85
    } else {
        factor("roughnessFactor", if has_comp { 1.0 } else { 0.6 })
    };
    let metalness_factor = if options.no_comp {
        0.0
    } else {
        factor("metallicFactor", if has_comp { 1.0 } else { 0.0 })
    };
    let base_color_mult = if bound_display {
        [1.0; 4]
    } else if is_display {
        [0.015, 0.015, 0.02, 1.0]
    } else if options.white_albedo {
        [1.0; 4]
    } else {
        fixed(pbr.and_then(|p| p.get("baseColorFactor")), [1.0; 4])
    };

    let map_base = mesh.maps.len() as u32;
    mesh.maps
        .extend([normal_map, spec_map, albedo_map, emissive_map]);
    mesh.materials.push(MeshMaterial {
        base_color_mult,
        maps: [map_base, map_base + 1, map_base + 2, map_base + 3],
        roughness_mult,
        metalness_factor,
        emissive: if bound_display {
            [1.0; 3]
        } else {
            fixed(material.get("emissiveFactor"), [0.0; 3])
        },
        flags: if material.get("alphaMode").and_then(Value::as_str) == Some("BLEND") {
            MeshMaterialFlags::MESH_MATERIAL_FLAG_NO_RAY_CAST
        } else {
            0
        },
        map_transforms: [DEFAULT_MAP_TRANSFORM; 4],
    });
    mesh.materials.len() as u32 - 1
}

#[derive(Default, Clone, Copy)]
struct NodePose {
    translation: Option<Vec3>,
    rotation: Option<Quat>,
    scale: Option<Vec3>,
}

fn node_transform(node: &Value, pose: Option<&NodePose>) -> Mat4 {
    if pose.is_none() {
        if let Some(matrix) = node.get("matrix") {
            return Mat4::from_cols_array(&fixed::<16>(Some(matrix), [0.0; 16]));
        }
    }
    let translation = pose
        .and_then(|p| p.translation)
        .unwrap_or_else(|| Vec3::from(fixed(node.get("translation"), [0.0; 3])));
    let rotation = pose.and_then(|p| p.rotation).unwrap_or_else(|| {
        let r = fixed(node.get("rotation"), [0.0, 0.0, 0.0, 1.0]);
        Quat::from_xyzw(r[0], r[1], r[2], r[3]).normalize()
    });
    let scale = pose
        .and_then(|p| p.scale)
        .unwrap_or_else(|| Vec3::from(fixed(node.get("scale"), [1.0; 3])));
    Mat4::from_scale_rotation_translation(scale, rotation, translation)
}

/// Sample the requested animations into per-node TRS overrides.
/// Normalized time maps over each animation's own key range, so
/// gear at 0.8 is frame 160 of the 200-frame FBW gear cycle, the
/// down-locked frame its behavior XML computes.
fn sample_pose(
    root: &Value,
    accessors: &Accessors,
    options: &LoadOptions,
    stats: &mut Stats,
) -> Result<HashMap<usize, NodePose>> {
    let mut poses: HashMap<usize, NodePose> = HashMap::new();
    for (name, normalized) in &options.pose {
        let Some(animation) = array(root, "animations")
            .iter()
            .find(|anim| anim.get("name").and_then(Value::as_str) == Some(name.as_str()))
        else {
            stats.missing_animations.push(name.clone());
            continue;
        };
        stats.posed_animations += 1;
        let samplers = array(animation, "samplers");
        for channel in array(animation, "channels") {
            let sampler =
                &samplers[channel.get("sampler").and_then(Value::as_u64).unwrap_or(0) as usize];
            let target = channel.get("target").cloned().unwrap_or(Value::Null);
            let node = target.get("node").and_then(Value::as_u64).unwrap_or(0) as usize;
            let path = target.get("path").and_then(Value::as_str).unwrap_or("");
            let times: Vec<f32> = accessors
                .read_attribute(
                    sampler.get("input").and_then(Value::as_u64).unwrap_or(0) as usize,
                    "",
                )?
                .iter()
                .map(|row| row[0])
                .collect();
            let values = accessors.read_attribute(
                sampler.get("output").and_then(Value::as_u64).unwrap_or(0) as usize,
                "",
            )?;
            if times.is_empty() || values.is_empty() {
                continue;
            }
            let start = times[0];
            let end = *times.last().unwrap();
            let time = start + normalized.clamp(0.0, 1.0) * (end - start);
            let upper = if times.len() < 2 {
                0
            } else {
                times
                    .partition_point(|t| *t <= time)
                    .clamp(1, times.len() - 1)
            };
            let lower = upper.saturating_sub(1);
            let span = times[upper] - times[lower];
            let step = sampler.get("interpolation").and_then(Value::as_str) == Some("STEP");
            let frac = if step || span <= 1e-6 {
                0.0
            } else {
                ((time - times[lower]) / span).clamp(0.0, 1.0)
            };
            let at = |row: &[f32], i: usize, fallback: f32| row.get(i).copied().unwrap_or(fallback);
            let a = &values[lower.min(values.len() - 1)];
            let b = &values[upper.min(values.len() - 1)];
            let pose = poses.entry(node).or_default();
            match path {
                "translation" => {
                    pose.translation = Some(
                        Vec3::new(at(a, 0, 0.0), at(a, 1, 0.0), at(a, 2, 0.0))
                            .lerp(Vec3::new(at(b, 0, 0.0), at(b, 1, 0.0), at(b, 2, 0.0)), frac),
                    );
                }
                "rotation" => {
                    let qa =
                        Quat::from_xyzw(at(a, 0, 0.0), at(a, 1, 0.0), at(a, 2, 0.0), at(a, 3, 1.0))
                            .normalize();
                    let qb =
                        Quat::from_xyzw(at(b, 0, 0.0), at(b, 1, 0.0), at(b, 2, 0.0), at(b, 3, 1.0))
                            .normalize();
                    pose.rotation = Some(qa.slerp(qb, frac));
                }
                "scale" => {
                    pose.scale = Some(
                        Vec3::new(at(a, 0, 1.0), at(a, 1, 1.0), at(a, 2, 1.0))
                            .lerp(Vec3::new(at(b, 0, 1.0), at(b, 1, 1.0), at(b, 2, 1.0)), frac),
                    );
                }
                _ => {}
            }
        }
    }
    Ok(poses)
}

/// World and bind world transforms for every scene node, traversal
/// order and parents. Bind transforms matter for skinned vertices:
/// they are authored in model space, so the mesh node transform
/// cancelled out of the blended joint matrix is the bind one, even
/// when the mesh node itself is animated. Cancelling the posed
/// transform swings gear parts metres off the airframe.
fn compute_world(
    root: &Value,
    roots: &[usize],
    poses: &HashMap<usize, NodePose>,
) -> Result<(
    Vec<Option<Mat4>>,
    Vec<Option<Mat4>>,
    Vec<usize>,
    Vec<Option<usize>>,
)> {
    let node_count = array(root, "nodes").len();
    let mut world: Vec<Option<Mat4>> = vec![None; node_count];
    let mut world_bind: Vec<Option<Mat4>> = vec![None; node_count];
    let mut parent: Vec<Option<usize>> = vec![None; node_count];
    let mut order: Vec<usize> = Vec::new();
    let mut stack: Vec<(usize, Mat4, Mat4)> = roots
        .iter()
        .map(|&i| (i, Mat4::IDENTITY, Mat4::IDENTITY))
        .collect();
    while let Some((node_index, parent_xform, parent_bind)) = stack.pop() {
        let node = array(root, "nodes")
            .get(node_index)
            .with_context(|| format!("node {node_index} missing"))?;
        let xform = parent_xform * node_transform(node, poses.get(&node_index));
        let xform_bind = parent_bind * node_transform(node, None);
        world[node_index] = Some(xform);
        world_bind[node_index] = Some(xform_bind);
        order.push(node_index);
        for child in array(node, "children") {
            if let Some(child) = child.as_u64() {
                parent[child as usize] = Some(node_index);
                stack.push((child as usize, xform, xform_bind));
            }
        }
    }
    Ok((world, world_bind, order, parent))
}

pub fn load_msfs_gltf(
    path: &Path,
    extra_texture_dirs: &[PathBuf],
    options: &LoadOptions,
) -> Result<Loaded> {
    let mut split = load_msfs_gltf_split(path, extra_texture_dirs, options, &[])?;
    let part = split.parts.pop().context("no parts loaded")?;
    Ok(Loaded {
        mesh: part.mesh,
        stats: split.stats,
    })
}

/// Load with animated nodes split into parts. Vertices follow their
/// dominant joint (or their mesh node when unskinned) to the deepest
/// animated ancestor; a triangle goes to the part most of its corners
/// belong to. Blended skin weights across a part boundary are the
/// approximation: the part moves rigidly with its node, which is
/// exact for the rigidly weighted gear and flap geometry this is for.
pub fn load_msfs_gltf_split(
    path: &Path,
    extra_texture_dirs: &[PathBuf],
    options: &LoadOptions,
    split: &[SplitAnim],
) -> Result<SplitLoaded> {
    let bytes = std::fs::read(path).with_context(|| format!("reading {path:?}"))?;
    let (root, binary) = parse_document(&bytes)?;
    let model_dir = path.parent().unwrap_or_else(|| Path::new("."));
    let mut buffers = Vec::new();
    for buffer in array(&root, "buffers") {
        match buffer.get("uri").and_then(Value::as_str) {
            None => buffers.push(binary.clone().context("buffer without URI outside GLB")?),
            Some(uri) if uri.starts_with("data:") => bail!("data URI buffers unsupported"),
            Some(uri) => {
                let name = Path::new(uri).file_name().context("bad buffer uri")?;
                buffers.push(
                    std::fs::read(model_dir.join(name))
                        .with_context(|| format!("reading buffer {uri}"))?,
                );
            }
        }
    }
    let optimized = array(&root, "extensionsUsed")
        .iter()
        .filter_map(Value::as_str)
        .any(|name| name == "ASOBO_asset_optimized");
    let accessors = Accessors {
        root: &root,
        buffers,
        optimized,
    };
    let textures = TextureSearch::new(model_dir, extra_texture_dirs);

    // Split animations bake at their reference driver value; a user
    // pose for the same animation loses to the split reference.
    let mut effective = options.clone();
    if !split.is_empty() {
        effective
            .pose
            .retain(|(name, _)| !split.iter().any(|a| &a.animation == name));
        for anim in split {
            effective
                .pose
                .push((anim.animation.clone(), anim.normalized(anim.reference)));
        }
    }
    let options = &effective;

    struct PartBuilder {
        name: String,
        driver: Option<String>,
        node_name: String,
        node: Option<usize>,
        mesh: TriangleMesh,
    }
    let mut parts: Vec<PartBuilder> = vec![PartBuilder {
        name: "body".into(),
        driver: None,
        node_name: "body".into(),
        node: None,
        mesh: TriangleMesh::default(),
    }];
    let mut part_by_node: HashMap<usize, usize> = HashMap::new();
    let mut stats = Stats {
        bounds_min: [f32::INFINITY; 3],
        bounds_max: [f32::NEG_INFINITY; 3],
        ..Stats::default()
    };
    let mut material_cache: HashMap<(usize, usize), u32> = HashMap::new();

    let scene_index = root.get("scene").and_then(Value::as_u64).unwrap_or(0) as usize;
    let roots: Vec<usize> = array(&root, "scenes")
        .get(scene_index)
        .map(|scene| {
            array(scene, "nodes")
                .iter()
                .filter_map(Value::as_u64)
                .map(|v| v as usize)
                .collect()
        })
        .unwrap_or_default();
    if roots.is_empty() {
        bail!("glTF scene has no root nodes");
    }

    let poses = sample_pose(&root, &accessors, options, &mut stats)?;
    let (world, world_bind, order, parent) = compute_world(&root, &roots, &poses)?;

    // Nodes targeted by a split animation, first driver wins. A
    // vertex belongs to the deepest animated ancestor of its joint
    // or mesh node, so wheels follow the gear leg node above them
    // and gear doors follow their own door node.
    let mut node_driver: HashMap<usize, String> = HashMap::new();
    for anim in split {
        match array(&root, "animations")
            .iter()
            .find(|a| a.get("name").and_then(Value::as_str) == Some(anim.animation.as_str()))
        {
            Some(animation) => {
                for channel in array(animation, "channels") {
                    if let Some(node) = channel
                        .get("target")
                        .and_then(|t| t.get("node"))
                        .and_then(Value::as_u64)
                    {
                        node_driver
                            .entry(node as usize)
                            .or_insert_with(|| anim.driver.clone());
                    }
                }
            }
            None => {
                if !stats.missing_animations.contains(&anim.animation) {
                    stats.missing_animations.push(anim.animation.clone());
                }
            }
        }
    }
    let part_node_of = |mut node: usize| -> Option<usize> {
        loop {
            if node_driver.contains_key(&node) {
                return Some(node);
            }
            node = parent.get(node).copied().flatten()?;
        }
    };
    let mut skin_cache: HashMap<usize, Vec<Mat4>> = HashMap::new();
    let mut skin_joints: HashMap<usize, Vec<usize>> = HashMap::new();
    let mut hidden: std::collections::HashSet<usize> = Default::default();
    for node_index in order {
        let node_name = array(&root, "nodes")[node_index]
            .get("name")
            .and_then(Value::as_str)
            .unwrap_or("");
        if options
            .hide_node_prefixes
            .iter()
            .any(|prefix| node_name.starts_with(prefix.as_str()))
        {
            hidden.insert(node_index);
        }
        if hidden.contains(&node_index) {
            for child in array(&array(&root, "nodes")[node_index], "children") {
                if let Some(child) = child.as_u64() {
                    hidden.insert(child as usize);
                }
            }
            continue;
        }
        let node = &array(&root, "nodes")[node_index];
        let xform = world[node_index].unwrap();
        let xform_bind = world_bind[node_index].unwrap();
        let Some(mesh_index) = node.get("mesh").and_then(Value::as_u64) else {
            continue;
        };
        let gltf_mesh = array(&root, "meshes")
            .get(mesh_index as usize)
            .with_context(|| format!("mesh {mesh_index} missing"))?;
        for primitive in array(gltf_mesh, "primitives") {
            if primitive.get("mode").and_then(Value::as_u64).unwrap_or(4) != 4 {
                stats.skipped_primitives += 1;
                continue;
            }
            let material_index = primitive
                .get("material")
                .and_then(Value::as_u64)
                .map(|v| v as usize);
            let material = material_index.and_then(|i| array(&root, "materials").get(i));
            if let Some(material) = material {
                let extensions = material.get("extensions");
                let invisible = extensions
                    .and_then(|ext| ext.get("ASOBO_material_invisible"))
                    .is_some()
                    || extensions
                        .and_then(|ext| ext.get("ASOBO_material_environment_occluder"))
                        .is_some();
                let pbr = material.get("pbrMetallicRoughness");
                let alpha = fixed(pbr.and_then(|p| p.get("baseColorFactor")), [1.0; 4])[3];
                let blend = material.get("alphaMode").and_then(Value::as_str) == Some("BLEND");
                // Kajiya has no transparent pass yet. Decals and livery
                // survive through the albedo alpha discard; glass at
                // alpha 0.01 cannot be represented and is skipped
                // instead of rendering opaque.
                if invisible || (blend && (alpha < 0.5 || options.drop_blend)) {
                    stats.skipped_primitives += 1;
                    continue;
                }
            }
            let attributes = primitive.get("attributes").cloned().unwrap_or(Value::Null);
            let read_attr = |name: &str| -> Result<Vec<Vec<f32>>> {
                match attributes.get(name).and_then(Value::as_u64) {
                    Some(index) => accessors.read_attribute(index as usize, name),
                    None => Ok(Vec::new()),
                }
            };
            let positions = read_attr("POSITION")?;
            if positions.is_empty() {
                stats.skipped_primitives += 1;
                continue;
            }
            let count = positions.len();
            let normals = read_attr("NORMAL")?;
            let tangents = read_attr("TANGENT")?;
            let uvs = read_attr("TEXCOORD_0")?;
            let colors = read_attr("COLOR_0")?;
            let joints = read_attr("JOINTS_0")?;
            let weights = read_attr("WEIGHTS_0")?;
            // Bind pose skinning. Control surfaces and gear hang off
            // joints; the mesh node transform alone leaves them
            // displaced metres from the airframe.
            let joint_matrices: Option<Vec<Mat4>> = match node.get("skin").and_then(Value::as_u64) {
                Some(skin_index) if !joints.is_empty() => {
                    let skin_index = skin_index as usize;
                    if !skin_cache.contains_key(&skin_index) {
                        let skin = array(&root, "skins")
                            .get(skin_index)
                            .with_context(|| format!("skin {skin_index} missing"))?;
                        let inverse_bind =
                            match skin.get("inverseBindMatrices").and_then(Value::as_u64) {
                                Some(index) => accessors.read_attribute(index as usize, "")?,
                                None => Vec::new(),
                            };
                        let matrices = array(skin, "joints")
                            .iter()
                            .enumerate()
                            .map(|(i, joint)| {
                                let joint_node = joint.as_u64().unwrap_or(0) as usize;
                                let joint_world = world
                                    .get(joint_node)
                                    .copied()
                                    .flatten()
                                    .unwrap_or(Mat4::IDENTITY);
                                let ibm = inverse_bind
                                    .get(i)
                                    .map(|row| {
                                        let mut values = [0.0f32; 16];
                                        for (slot, value) in values.iter_mut().zip(row.iter()) {
                                            *slot = *value;
                                        }
                                        Mat4::from_cols_array(&values)
                                    })
                                    .unwrap_or(Mat4::IDENTITY);
                                joint_world * ibm
                            })
                            .collect();
                        skin_cache.insert(skin_index, matrices);
                        skin_joints.insert(
                            skin_index,
                            array(skin, "joints")
                                .iter()
                                .map(|j| j.as_u64().unwrap_or(0) as usize)
                                .collect(),
                        );
                    }
                    Some(skin_cache[&skin_index].clone())
                }
                _ => None,
            };
            let joint_nodes: Vec<usize> = node
                .get("skin")
                .and_then(Value::as_u64)
                .and_then(|skin| skin_joints.get(&(skin as usize)).cloned())
                .unwrap_or_default();
            let blend_matrix = |vertex: usize| -> Option<Mat4> {
                let matrices = joint_matrices.as_ref()?;
                let joint_row = joints.get(vertex)?;
                let weight_row = weights.get(vertex);
                let mut blended = Mat4::ZERO;
                let mut total = 0.0f32;
                for part in 0..4 {
                    // Optimized weights are sometimes one scalar: the
                    // vertex belongs to its first joint.
                    let weight = match weight_row {
                        Some(row) if row.len() == 1 => {
                            if part == 0 {
                                row[0]
                            } else {
                                0.0
                            }
                        }
                        Some(row) => row.get(part).copied().unwrap_or(0.0),
                        None => {
                            if part == 0 {
                                1.0
                            } else {
                                0.0
                            }
                        }
                    };
                    if weight == 0.0 {
                        continue;
                    }
                    let joint = joint_row.get(part).copied().unwrap_or(0.0) as usize;
                    if let Some(matrix) = matrices.get(joint) {
                        blended += *matrix * weight;
                        total += weight;
                    }
                }
                if total > 1e-6 {
                    Some(blended * (1.0 / total))
                } else {
                    None
                }
            };

            let extras = primitive
                .get("extras")
                .and_then(|extras| extras.get("ASOBO_primitive"));
            let mut indices = match primitive.get("indices").and_then(Value::as_u64) {
                Some(index) => {
                    let raw = accessors.read_indices(index as usize)?;
                    let start = extras
                        .and_then(|e| e.get("StartIndex"))
                        .and_then(Value::as_u64)
                        .unwrap_or(0) as usize;
                    let take = extras
                        .and_then(|e| e.get("PrimitiveCount"))
                        .and_then(Value::as_u64)
                        .map(|count| count as usize * 3)
                        .unwrap_or(raw.len());
                    let base = extras
                        .and_then(|e| e.get("BaseVertexIndex"))
                        .and_then(Value::as_u64)
                        .unwrap_or(0) as u32;
                    raw.into_iter()
                        .skip(start)
                        .take(take)
                        .map(|index| index + base)
                        .collect::<Vec<u32>>()
                }
                None => (0..count as u32).collect(),
            };
            // Optimized indices are wound for the simulator left
            // handed space, opposite the vertex normals. A mirrored
            // node transform flips winding again.
            let sample_determinant = indices
                .first()
                .and_then(|&index| blend_matrix(index as usize))
                .map(|matrix| {
                    if optimized {
                        (matrix * xform_bind.inverse()).determinant()
                    } else {
                        matrix.determinant()
                    }
                })
                .unwrap_or_else(|| xform.determinant());
            let flip = extras.is_some() ^ (sample_determinant < 0.0);
            if flip {
                for triangle in indices.chunks_exact_mut(3) {
                    triangle.swap(1, 2);
                }
            }
            if indices.iter().any(|&i| i as usize >= count) {
                bail!("primitive index out of range for {count} vertices");
            }

            // Optimized primitives share one vertex buffer per mesh,
            // so most positions are unreferenced by this slice.
            // Compact to the referenced vertices: bounds and vertex
            // count stay honest and the baked mesh stays small.
            let mut remap = vec![u32::MAX; count];
            let mut used: Vec<usize> = Vec::new();
            for &index in &indices {
                if remap[index as usize] == u32::MAX {
                    remap[index as usize] = used.len() as u32;
                    used.push(index as usize);
                }
            }
            // Pose every referenced vertex once, tagged with the
            // part it belongs to, then emit triangles into parts.
            struct Vert {
                pos: [f32; 3],
                normal: [f32; 3],
                tangent: [f32; 4],
                uv: [f32; 2],
                color: [f32; 4],
                part: usize,
            }
            let normal_matrix = xform.inverse().transpose();
            let mut verts: HashMap<usize, Vert> = HashMap::new();
            for &i in &used {
                let position = &positions[i];
                // MSFS optimized skinned vertices are authored in
                // model space: at bind pose the blended joint matrix
                // equals the mesh node transform, so cancelling it
                // leaves the authored position, and joint animation
                // later moves vertices relative to bind pose.
                // Standard glTF positions are mesh space and take
                // the blended matrix as-is.
                let vertex_xform = match blend_matrix(i) {
                    Some(blended) if optimized => blended * xform_bind.inverse(),
                    Some(blended) => blended,
                    None => xform,
                };
                let pos = vertex_xform.transform_point3(Vec3::new(
                    position[0],
                    *position.get(1).unwrap_or(&0.0),
                    *position.get(2).unwrap_or(&0.0),
                ));
                if std::env::var_os("LIBREFS_DEBUG_EXTREMES").is_some()
                    && (pos.y < stats.bounds_min[1] - 0.5 || pos.y > stats.bounds_max[1] + 0.5)
                {
                    eprintln!(
                        "extreme y {:.2} node {:?} vertex {} joints {:?} weights {:?} authored {:?}",
                        pos.y,
                        node.get("name").and_then(Value::as_str).unwrap_or(""),
                        i,
                        joints.get(i),
                        weights.get(i),
                        position
                    );
                }
                for axis in 0..3 {
                    stats.bounds_min[axis] = stats.bounds_min[axis].min(pos[axis]);
                    stats.bounds_max[axis] = stats.bounds_max[axis].max(pos[axis]);
                }
                let normal = normals
                    .get(i)
                    .map(|n| Vec3::new(n[0], *n.get(1).unwrap_or(&0.0), *n.get(2).unwrap_or(&0.0)))
                    .unwrap_or(Vec3::Y);
                let normal = if joint_matrices.is_some() {
                    vertex_xform.transform_vector3(normal)
                } else {
                    normal_matrix.transform_vector3(normal)
                };
                let normal = if normal.length_squared() > 1e-12 {
                    normal.normalize()
                } else {
                    Vec3::Y
                };
                let tangent = tangents.get(i).map(|t| {
                    Vec4::new(
                        t[0],
                        *t.get(1).unwrap_or(&0.0),
                        *t.get(2).unwrap_or(&0.0),
                        *t.get(3).unwrap_or(&1.0),
                    )
                });
                let tangent = match tangent {
                    Some(t) => {
                        let dir = vertex_xform.transform_vector3(t.truncate());
                        let dir = if dir.length_squared() > 1e-12 {
                            dir.normalize()
                        } else {
                            normal.any_orthonormal_vector()
                        };
                        dir.extend(
                            t.w * if vertex_xform.determinant() < 0.0 {
                                -1.0
                            } else {
                                1.0
                            },
                        )
                    }
                    None => normal.any_orthonormal_vector().extend(1.0),
                };
                let uv = uvs.get(i);
                let color = colors.get(i);
                // Dominant joint decides the part; unskinned or
                // weightless vertices follow their mesh node.
                let owner = if joint_matrices.is_some() {
                    let joint_row = joints.get(i);
                    let weight_row = weights.get(i);
                    let mut best: Option<(f32, usize)> = None;
                    for part in 0..4 {
                        let weight = match weight_row {
                            Some(row) if row.len() == 1 => {
                                if part == 0 {
                                    row[0]
                                } else {
                                    0.0
                                }
                            }
                            Some(row) => row.get(part).copied().unwrap_or(0.0),
                            None => {
                                if part == 0 {
                                    1.0
                                } else {
                                    0.0
                                }
                            }
                        };
                        let joint = joint_row
                            .and_then(|row| row.get(part).copied())
                            .unwrap_or(0.0) as usize;
                        if weight > 0.0 && best.map(|(w, _)| weight > w).unwrap_or(true) {
                            if let Some(&joint_node) = joint_nodes.get(joint) {
                                best = Some((weight, joint_node));
                            }
                        }
                    }
                    best.map(|(_, joint_node)| joint_node).unwrap_or(node_index)
                } else {
                    node_index
                };
                let part = match part_node_of(owner) {
                    Some(part_node) => match part_by_node.get(&part_node) {
                        Some(&index) => index,
                        None => {
                            let driver = node_driver[&part_node].clone();
                            let node_name = array(&root, "nodes")[part_node]
                                .get("name")
                                .and_then(Value::as_str)
                                .unwrap_or("node")
                                .to_owned();
                            parts.push(PartBuilder {
                                name: format!("{}-{}", driver, sanitize_node_name(&node_name)),
                                driver: Some(driver),
                                node_name,
                                node: Some(part_node),
                                mesh: TriangleMesh::default(),
                            });
                            let index = parts.len() - 1;
                            part_by_node.insert(part_node, index);
                            index
                        }
                    },
                    None => 0,
                };
                verts.insert(
                    i,
                    Vert {
                        pos: pos.into(),
                        normal: normal.into(),
                        tangent: tangent.into(),
                        uv: [
                            uv.map(|v| v[0]).unwrap_or(0.0),
                            uv.and_then(|v| v.get(1).copied()).unwrap_or(0.0),
                        ],
                        color: [
                            color.map(|v| v[0]).unwrap_or(1.0).clamp(0.0, 1.0),
                            color
                                .and_then(|v| v.get(1).copied())
                                .unwrap_or(1.0)
                                .clamp(0.0, 1.0),
                            color
                                .and_then(|v| v.get(2).copied())
                                .unwrap_or(1.0)
                                .clamp(0.0, 1.0),
                            color
                                .and_then(|v| v.get(3).copied())
                                .unwrap_or(1.0)
                                .clamp(0.0, 1.0),
                        ],
                        part,
                    },
                );
            }

            // Materials resolve per part: each part mesh carries its
            // own material and map lists into the bake cache.
            let mut part_material: HashMap<usize, u32> = HashMap::new();
            for vert in verts.values() {
                if part_material.contains_key(&vert.part) {
                    continue;
                }
                let key = (vert.part, material_index.unwrap_or(usize::MAX));
                let resolved = match material_cache.get(&key) {
                    Some(&cached) => cached,
                    None => {
                        let material = match material_index {
                            Some(index) => array(&root, "materials")
                                .get(index)
                                .with_context(|| format!("material {index} missing"))?
                                .clone(),
                            None => Value::Object(Default::default()),
                        };
                        let pushed = push_material(
                            &mut parts[vert.part].mesh,
                            &root,
                            &material,
                            &textures,
                            options,
                            &mut stats,
                        );
                        material_cache.insert(key, pushed);
                        pushed
                    }
                };
                part_material.insert(vert.part, resolved);
            }

            let mut emitted: HashMap<(usize, usize), u32> = HashMap::new();
            for triangle in indices.chunks_exact(3) {
                let corners = [
                    verts[&(triangle[0] as usize)].part,
                    verts[&(triangle[1] as usize)].part,
                    verts[&(triangle[2] as usize)].part,
                ];
                let part = if corners[1] == corners[2] {
                    corners[1]
                } else {
                    corners[0]
                };
                for &index in triangle {
                    let index = index as usize;
                    let key = (part, index);
                    let slot = match emitted.get(&key) {
                        Some(&slot) => slot,
                        None => {
                            let vert = &verts[&index];
                            let mesh = &mut parts[part].mesh;
                            let slot = mesh.positions.len() as u32;
                            mesh.positions.push(vert.pos);
                            mesh.normals.push(vert.normal);
                            mesh.tangents.push(vert.tangent);
                            mesh.uvs.push(vert.uv);
                            mesh.colors.push(vert.color);
                            mesh.material_ids.push(part_material[&part]);
                            emitted.insert(key, slot);
                            slot
                        }
                    };
                    parts[part].mesh.indices.push(slot);
                }
                stats.triangles += 1;
            }
        }
    }

    // Keyframe each animated part against its driver: sample the
    // whole model at driver values 0.0..=1.0 (other drivers held at
    // reference) and record the part node delta from reference.
    let mut world_by_driver: HashMap<(String, usize), Vec<Option<Mat4>>> = HashMap::new();
    let mut out_parts: Vec<Part> = Vec::new();
    for builder in parts {
        if builder.mesh.indices.is_empty() {
            continue;
        }
        let keys = match (&builder.driver, builder.node) {
            (Some(driver), Some(node)) => {
                let mut keys = Vec::new();
                for sample in 0..=10usize {
                    let value = sample as f32 / 10.0;
                    let cache_key = (driver.clone(), sample);
                    if !world_by_driver.contains_key(&cache_key) {
                        let mut sample_options = options.clone();
                        sample_options
                            .pose
                            .retain(|(name, _)| !split.iter().any(|a| &a.animation == name));
                        for anim in split {
                            let driver_value = if &anim.driver == driver {
                                value
                            } else {
                                anim.reference
                            };
                            sample_options
                                .pose
                                .push((anim.animation.clone(), anim.normalized(driver_value)));
                        }
                        let mut sample_stats = Stats::default();
                        let sample_poses =
                            sample_pose(&root, &accessors, &sample_options, &mut sample_stats)?;
                        let (sample_world, _, _, _) = compute_world(&root, &roots, &sample_poses)?;
                        world_by_driver.insert(cache_key.clone(), sample_world);
                    }
                    let sample_world = &world_by_driver[&cache_key];
                    let delta = sample_world[node].unwrap_or(Mat4::IDENTITY)
                        * world[node].unwrap_or(Mat4::IDENTITY).inverse();
                    keys.push((value, delta));
                }
                keys
            }
            _ => vec![(0.0, Mat4::IDENTITY)],
        };
        out_parts.push(Part {
            vertices: builder.mesh.positions.len(),
            triangles: builder.mesh.indices.len() / 3,
            name: builder.name,
            driver: builder.driver,
            node: builder.node_name,
            mesh: builder.mesh,
            keys,
        });
    }

    stats.vertices = out_parts.iter().map(|part| part.vertices).sum();
    stats.materials = out_parts.iter().map(|part| part.mesh.materials.len()).sum();
    stats.maps = out_parts.iter().map(|part| part.mesh.maps.len()).sum();
    if stats.vertices == 0 || stats.triangles == 0 {
        bail!("no triangles loaded from {path:?}");
    }
    Ok(SplitLoaded {
        parts: out_parts,
        stats,
    })
}

/// Flat concrete quad under the model, for stand shots before terrain
/// exists. Winding faces up in kajiya right handed space.
pub fn add_ground(mesh: &mut TriangleMesh, y: f32, half_extent: f32) {
    let map_base = mesh.maps.len() as u32;
    mesh.maps.extend([
        placeholder([127, 127, 255, 255]),
        placeholder([255, 255, 127, 255]),
        placeholder([255, 255, 255, 255]),
        placeholder([255, 255, 255, 255]),
    ]);
    mesh.materials.push(MeshMaterial {
        base_color_mult: [0.32, 0.33, 0.34, 1.0],
        maps: [map_base, map_base + 1, map_base + 2, map_base + 3],
        roughness_mult: 0.95,
        metalness_factor: 0.0,
        emissive: [0.0; 3],
        flags: 0,
        map_transforms: [DEFAULT_MAP_TRANSFORM; 4],
    });
    let material = mesh.materials.len() as u32 - 1;
    let base = mesh.positions.len() as u32;
    let h = half_extent;
    for (x, z) in [(-h, -h), (h, -h), (h, h), (-h, h)] {
        mesh.positions.push([x, y, z]);
        mesh.normals.push([0.0, 1.0, 0.0]);
        mesh.tangents.push([1.0, 0.0, 0.0, 1.0]);
        mesh.uvs.push([(x + h) / 8.0, (z + h) / 8.0]);
        mesh.colors.push([1.0; 4]);
        mesh.material_ids.push(material);
    }
    mesh.indices
        .extend([base, base + 2, base + 1, base, base + 3, base + 2]);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn write_model(dir: &Path) -> PathBuf {
        // Optimized layout: i8 normals, float16 UVs, shared index
        // buffer sliced by ASOBO_primitive, DDS only texture source,
        // one invisible material that must be skipped.
        let mut bin = Vec::new();
        for value in [0.0f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0] {
            bin.extend(value.to_le_bytes());
        }
        bin.extend([0i8, 0, 127, 127].map(|v| v as u8).repeat(3));
        for value in [0i16, 0, 0x3c00, 0, 0, 0x3800] {
            bin.extend(value.to_le_bytes());
        }
        for value in [2u16, 0, 1, 0, 1, 2] {
            bin.extend(value.to_le_bytes());
        }
        for value in [0.0f32, 1.0] {
            bin.extend(value.to_le_bytes());
        }
        let half = std::f32::consts::FRAC_PI_4.sin();
        for value in [0.0f32, 0.0, 0.0, 1.0, 0.0, 0.0, half, half] {
            bin.extend(value.to_le_bytes());
        }
        std::fs::write(dir.join("model.bin"), &bin).unwrap();
        let json = serde_json::json!({
            "asset": {"version": "2.0"},
            "extensionsUsed": ["ASOBO_asset_optimized", "MSFT_texture_dds"],
            "scene": 0,
            "scenes": [{"nodes": [0, 1]}],
            "nodes": [{"mesh": 0}, {"mesh": 1}],
            "meshes": [
                {"primitives": [{
                    "attributes": {"POSITION": 0, "NORMAL": 1, "TEXCOORD_0": 2},
                    "indices": 3, "material": 0,
                    "extras": {"ASOBO_primitive": {"StartIndex": 3, "PrimitiveCount": 1, "BaseVertexIndex": null}}
                }]},
                {"primitives": [{
                    "attributes": {"POSITION": 0, "NORMAL": 1, "TEXCOORD_0": 2},
                    "indices": 3, "material": 1
                }]}
            ],
            "materials": [
                {"name": "paint", "pbrMetallicRoughness": {"baseColorTexture": {"index": 0}}},
                {"name": "ghost", "extensions": {"ASOBO_material_invisible": {}}}
            ],
            "textures": [{"extensions": {"MSFT_texture_dds": {"source": 0}}}],
            "images": [{"uri": "MISSING_ALBD.PNG.DDS"}],
            "buffers": [{"uri": "model.bin", "byteLength": bin.len()}],
            "animations": [{
                "name": "swing",
                "channels": [{"sampler": 0, "target": {"node": 0, "path": "rotation"}}],
                "samplers": [{"input": 4, "output": 5, "interpolation": "LINEAR"}]
            }],
            "bufferViews": [
                {"buffer": 0, "byteOffset": 0, "byteLength": 36},
                {"buffer": 0, "byteOffset": 36, "byteLength": 12},
                {"buffer": 0, "byteOffset": 48, "byteLength": 12},
                {"buffer": 0, "byteOffset": 60, "byteLength": 12},
                {"buffer": 0, "byteOffset": 72, "byteLength": 8},
                {"buffer": 0, "byteOffset": 80, "byteLength": 32}
            ],
            "accessors": [
                {"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"},
                {"bufferView": 1, "componentType": 5120, "count": 3, "type": "VEC4"},
                {"bufferView": 2, "componentType": 5122, "count": 3, "type": "VEC2"},
                {"bufferView": 3, "componentType": 5123, "count": 6, "type": "SCALAR"},
                {"bufferView": 4, "componentType": 5126, "count": 2, "type": "SCALAR"},
                {"bufferView": 5, "componentType": 5126, "count": 2, "type": "VEC4"}
            ]
        });
        let path = dir.join("model.gltf");
        std::fs::write(&path, serde_json::to_vec(&json).unwrap()).unwrap();
        path
    }

    #[test]
    fn loads_optimized_msfs_gltf() {
        let dir = std::env::temp_dir().join(format!("librefs-msfs-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let loaded = load_msfs_gltf(&write_model(&dir), &[], &LoadOptions::default()).unwrap();
        assert_eq!(loaded.stats.vertices, 3);
        assert_eq!(loaded.stats.triangles, 1);
        assert_eq!(loaded.stats.skipped_primitives, 1);
        assert_eq!(loaded.stats.missing_textures, 1);
        // Slice [0, 1, 2] wound back to agree with the +z normals;
        // compaction keeps that order in the vertex list.
        assert_eq!(loaded.mesh.indices, [0, 1, 2]);
        assert_eq!(loaded.mesh.positions[1], [0.0, 1.0, 0.0]);
        assert_eq!(loaded.mesh.positions[2], [1.0, 0.0, 0.0]);
        assert_eq!(loaded.mesh.normals[0], [0.0, 0.0, 1.0]);
        assert_eq!(loaded.mesh.uvs[2], [1.0, 0.0]);
        assert!((loaded.mesh.uvs[1][1] - 0.5).abs() < 0.001);

        let options = LoadOptions {
            pose: vec![("swing".to_owned(), 1.0), ("nope".to_owned(), 0.5)],
            ..LoadOptions::default()
        };
        let posed = load_msfs_gltf(&dir.join("model.gltf"), &[], &options).unwrap();
        assert_eq!(posed.stats.posed_animations, 1);
        assert_eq!(posed.stats.missing_animations, ["nope"]);
        // 90 degree swing about z takes +x to +y and +y to -x.
        assert!((posed.stats.bounds_min[0] + 1.0).abs() < 0.001);
        assert!((posed.stats.bounds_max[1] - 1.0).abs() < 0.001);
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn split_animated_node_into_part() {
        let dir = std::env::temp_dir().join(format!("librefs-msfs-split-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let model = write_model(&dir);
        // rename node 1 and give it the swing animation instead of
        // node 0: body stays static, node 1 becomes a flap part
        let mut json: Value = serde_json::from_slice(&std::fs::read(&model).unwrap()).unwrap();
        json["nodes"][0] = serde_json::json!({"name": "body", "mesh": 0});
        json["nodes"][1] = serde_json::json!({"name": "FLAP_left", "mesh": 0});
        json["animations"][0]["name"] = serde_json::json!("l_flap_percent_key");
        json["animations"][0]["channels"][0]["target"]["node"] = serde_json::json!(1);
        std::fs::write(&model, serde_json::to_vec(&json).unwrap()).unwrap();

        let split = vec![SplitAnim {
            driver: "flaps".into(),
            animation: "l_flap_percent_key".into(),
            scale: 1.0,
            offset: 0.0,
            reference: 0.0,
        }];
        let loaded = load_msfs_gltf_split(&model, &[], &LoadOptions::default(), &split).unwrap();
        assert_eq!(loaded.parts.len(), 2);
        let body = &loaded.parts[0];
        assert_eq!(body.name, "body");
        assert_eq!(body.triangles, 1);
        let flap = &loaded.parts[1];
        assert_eq!(flap.name, "flaps-FLAP_left");
        assert_eq!(flap.driver.as_deref(), Some("flaps"));
        assert_eq!(flap.triangles, 1);
        assert_eq!(flap.keys.len(), 11);
        // reference key is identity, full flap key is the 90 degree
        // swing, half travel is 45 degrees
        let at = |value: f32| {
            flap.keys
                .iter()
                .find(|(t, _)| (*t - value).abs() < 1e-6)
                .unwrap()
                .1
                .transform_point3(Vec3::X)
        };
        assert!((at(0.0) - Vec3::X).length() < 1e-5);
        assert!((at(1.0) - Vec3::Y).length() < 1e-4, "full {:?}", at(1.0));
        assert!((at(0.5).x - 0.5f32.sqrt()).abs() < 1e-4);

        // preset on a model without those animations: body only,
        // every missing animation reported, nothing invented
        let loaded =
            load_msfs_gltf_split(&model, &[], &LoadOptions::default(), &gear_flap_split()).unwrap();
        assert!(loaded
            .stats
            .missing_animations
            .contains(&"c_gear".to_string()));
        assert!(loaded
            .parts
            .iter()
            .any(|p| p.driver.as_deref() == Some("flaps")));
        std::fs::remove_dir_all(&dir).ok();
    }
}
