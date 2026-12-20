//! Real elevation data: terrarium tiles (AWS Open Data, SRTM and
//! friends merged, PNG encoded) fetched and cached on disk, plus raw
//! SRTM .hgt decoding for local tile sets. `DemTerrain` is a
//! `HeightSource` in local tangent plane metres around an origin
//! lat/lon: x east, z south, matching the renderer frame
//! (east, up, -north). Tiles are loaded ahead of use with
//! `ensure_area`; sampling never touches the network or disk, and
//! anywhere without a loaded tile falls back to the procedural coast
//! so a missing tile or no network degrades instead of failing.

use crate::terrain::{HeightSource, ProceduralCoast};
use crate::{mix, smoothstep};
use std::cell::Cell;
use std::collections::HashMap;
use std::io;
use std::path::{Path, PathBuf};

pub const TERRARIUM_URL: &str = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium";
const TILE_PX: f64 = 256.0;
const METRES_PER_DEG_LAT: f64 = 111_320.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct TileId {
    pub z: u32,
    pub x: u32,
    pub y: u32,
}

/// Slippy map tile containing a lat/lon at a zoom level.
pub fn tile_for_latlon(lat: f64, lon: f64, z: u32) -> TileId {
    let (gx, gy) = latlon_to_global_px(lat, lon, z);
    let max = (1u64 << z) as f64 - 1.0;
    TileId {
        z,
        x: (gx / TILE_PX).floor().clamp(0.0, max) as u32,
        y: (gy / TILE_PX).floor().clamp(0.0, max) as u32,
    }
}

/// Global pixel coordinates in the web mercator tile grid.
pub fn latlon_to_global_px(lat: f64, lon: f64, z: u32) -> (f64, f64) {
    let scale = TILE_PX * (1u64 << z) as f64;
    let gx = (lon + 180.0) / 360.0 * scale;
    let lat_rad = lat.clamp(-85.0511, 85.0511).to_radians();
    let gy =
        (1.0 - (lat_rad.tan() + 1.0 / lat_rad.cos()).ln() / std::f64::consts::PI) / 2.0 * scale;
    (gx, gy)
}

/// Terrarium encoding: elevation = R*256 + G + B/256 - 32768 metres.
/// Returns the tile edge length in pixels and row major samples,
/// north row first.
pub fn decode_terrarium_png(bytes: &[u8]) -> io::Result<(usize, Vec<f32>)> {
    let mut reader = png::Decoder::new(io::Cursor::new(bytes))
        .read_info()
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    let mut buf = vec![0u8; reader.output_buffer_size()];
    let info = reader
        .next_frame(&mut buf)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    if info.width != info.height {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "terrarium tile is not square",
        ));
    }
    let channels = match info.color_type {
        png::ColorType::Rgb => 3,
        png::ColorType::Rgba => 4,
        other => {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("terrarium tile color type {other:?}, want rgb"),
            ))
        }
    };
    if info.bit_depth != png::BitDepth::Eight {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "terrarium tile bit depth is not 8",
        ));
    }
    let n = info.width as usize;
    let mut samples = Vec::with_capacity(n * n);
    for px in buf[..info.buffer_size()].chunks_exact(channels) {
        samples.push(px[0] as f32 * 256.0 + px[1] as f32 + px[2] as f32 / 256.0 - 32768.0);
    }
    Ok((n, samples))
}

/// SRTM .hgt: big endian i16 metres, square, north row first, void
/// is -32768. Voids are filled from their non-void neighbours so a
/// sampled height is always finite. Returns edge length and samples.
pub fn decode_srtm_hgt(bytes: &[u8]) -> io::Result<(usize, Vec<f32>)> {
    if bytes.len() % 2 != 0 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "hgt byte count is odd",
        ));
    }
    let count = bytes.len() / 2;
    let n = (count as f64).sqrt() as usize;
    if n * n != count || n < 2 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "hgt sample count is not a square",
        ));
    }
    let mut samples: Vec<f32> = bytes
        .chunks_exact(2)
        .map(|b| i16::from_be_bytes([b[0], b[1]]) as f32)
        .collect();
    for _ in 0..n {
        let mut filled = true;
        let prev = samples.clone();
        for r in 0..n {
            for c in 0..n {
                if prev[r * n + c] != -32768.0 {
                    continue;
                }
                let mut sum = 0.0;
                let mut k = 0;
                for (dr, dc) in [(-1isize, 0isize), (1, 0), (0, -1), (0, 1)] {
                    let (rr, cc) = (r as isize + dr, c as isize + dc);
                    if rr < 0 || cc < 0 || rr >= n as isize || cc >= n as isize {
                        continue;
                    }
                    let v = prev[rr as usize * n + cc as usize];
                    if v != -32768.0 {
                        sum += v;
                        k += 1;
                    }
                }
                if k > 0 {
                    samples[r * n + c] = sum / k as f32;
                } else {
                    filled = false;
                }
            }
        }
        if filled {
            break;
        }
    }
    Ok((n, samples))
}

/// One decoded SRTM tile. `lat0`/`lon0` are the south west corner
/// (the tile name corner, N36E030 is lat0 36, lon0 30) and
/// `span_deg` is 1.0 for a standard tile, smaller for a crop.
pub struct SrtmTile {
    pub lat0: f64,
    pub lon0: f64,
    pub span_deg: f64,
    pub n: usize,
    pub samples: Vec<f32>,
}

impl SrtmTile {
    pub fn sample_latlon(&self, lat: f64, lon: f64) -> Option<f32> {
        let fx = (lon - self.lon0) / self.span_deg;
        let fy = (self.lat0 + self.span_deg - lat) / self.span_deg;
        if !(0.0..=1.0).contains(&fx) || !(0.0..=1.0).contains(&fy) {
            return None;
        }
        Some(bilinear(&self.samples, self.n, fx, fy))
    }
}

fn bilinear(samples: &[f32], n: usize, fx: f64, fy: f64) -> f32 {
    let gx = (fx * (n - 1) as f64).clamp(0.0, (n - 1) as f64);
    let gy = (fy * (n - 1) as f64).clamp(0.0, (n - 1) as f64);
    let x0 = (gx.floor() as usize).min(n - 2);
    let y0 = (gy.floor() as usize).min(n - 2);
    let (tx, ty) = ((gx - x0 as f64) as f32, (gy - y0 as f64) as f32);
    mix(
        mix(samples[y0 * n + x0], samples[y0 * n + x0 + 1], tx),
        mix(
            samples[(y0 + 1) * n + x0],
            samples[(y0 + 1) * n + x0 + 1],
            tx,
        ),
        ty,
    )
}

#[derive(Clone, Debug)]
pub struct Airport {
    pub name: String,
    pub lat: f64,
    pub lon: f64,
    pub elevation_m: f32,
    /// Flat inside this radius, smooth shoulder out to 1.8x.
    pub radius_m: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct DemStats {
    pub tiles_loaded: usize,
    pub fetched: usize,
    pub from_cache: usize,
    pub missing: usize,
}

struct Tile {
    n: usize,
    samples: Vec<f32>,
}

pub struct DemTerrain {
    pub origin_lat: f64,
    pub origin_lon: f64,
    pub zoom: u32,
    pub airports: Vec<Airport>,
    tiles: HashMap<(u32, u32), Tile>,
    fallback: ProceduralCoast,
    dem_samples: Cell<usize>,
    fallback_samples: Cell<usize>,
}

impl DemTerrain {
    pub fn new(origin_lat: f64, origin_lon: f64, zoom: u32) -> Self {
        Self {
            origin_lat,
            origin_lon,
            zoom,
            airports: Vec::new(),
            tiles: HashMap::new(),
            fallback: ProceduralCoast,
            dem_samples: Cell::new(0),
            fallback_samples: Cell::new(0),
        }
    }

    pub fn tile_count(&self) -> usize {
        self.tiles.len()
    }

    /// (samples served by DEM, samples served by the fallback)
    pub fn sample_counts(&self) -> (usize, usize) {
        (self.dem_samples.get(), self.fallback_samples.get())
    }

    pub fn local_to_latlon(&self, x: f64, z: f64) -> (f64, f64) {
        let lat = self.origin_lat - z / METRES_PER_DEG_LAT;
        let lon = self.origin_lon + x / (METRES_PER_DEG_LAT * self.origin_lat.to_radians().cos());
        (lat, lon)
    }

    pub fn latlon_to_local(&self, lat: f64, lon: f64) -> (f64, f64) {
        let x = (lon - self.origin_lon) * METRES_PER_DEG_LAT * self.origin_lat.to_radians().cos();
        let z = (self.origin_lat - lat) * METRES_PER_DEG_LAT;
        (x, z)
    }

    fn cache_path(cache_dir: &Path, id: TileId) -> PathBuf {
        cache_dir
            .join("terrarium")
            .join(id.z.to_string())
            .join(id.x.to_string())
            .join(format!("{}.png", id.y))
    }

    /// Load every tile covering a disc, from the disk cache first and
    /// the network second (skipped when `fetch` is false). Tiles that
    /// cannot be had count as missing; sampling there falls back.
    pub fn ensure_area(
        &mut self,
        lat: f64,
        lon: f64,
        radius_m: f64,
        cache_dir: &Path,
        fetch: bool,
    ) -> DemStats {
        let dlat = radius_m / METRES_PER_DEG_LAT;
        let dlon = radius_m / (METRES_PER_DEG_LAT * lat.to_radians().cos().max(0.1));
        let nw = tile_for_latlon(lat + dlat, lon - dlon, self.zoom);
        let se = tile_for_latlon(lat - dlat, lon + dlon, self.zoom);
        let mut stats = DemStats::default();
        for ty in nw.y..=se.y {
            for tx in nw.x..=se.x {
                if self.tiles.contains_key(&(tx, ty)) {
                    stats.tiles_loaded += 1;
                    continue;
                }
                let id = TileId {
                    z: self.zoom,
                    x: tx,
                    y: ty,
                };
                let path = Self::cache_path(cache_dir, id);
                let mut bytes = std::fs::read(&path).ok();
                if bytes.is_some() {
                    stats.from_cache += 1;
                } else if fetch {
                    match fetch_tile(id) {
                        Ok(downloaded) => {
                            if let Some(parent) = path.parent() {
                                let _ = std::fs::create_dir_all(parent);
                            }
                            let tmp = path.with_extension("png.part");
                            if std::fs::write(&tmp, &downloaded).is_ok() {
                                let _ = std::fs::rename(&tmp, &path);
                            }
                            bytes = Some(downloaded);
                            stats.fetched += 1;
                        }
                        Err(e) => {
                            eprintln!("dem tile {}/{}/{}: {e}", id.z, id.x, id.y);
                        }
                    }
                }
                match bytes.and_then(|b| decode_terrarium_png(&b).ok()) {
                    Some((n, samples)) => {
                        self.tiles.insert((tx, ty), Tile { n, samples });
                        stats.tiles_loaded += 1;
                    }
                    None => stats.missing += 1,
                }
            }
        }
        stats
    }

    /// Bilinear height from loaded tiles, across tile seams. None
    /// when any corner pixel sits in a tile that is not loaded.
    pub fn height_latlon(&self, lat: f64, lon: f64) -> Option<f32> {
        let (gx, gy) = latlon_to_global_px(lat, lon, self.zoom);
        // pixel centres sit at integer + 0.5 in global coordinates
        let (gx, gy) = (gx - 0.5, gy - 0.5);
        let x0 = gx.floor() as i64;
        let y0 = gy.floor() as i64;
        let (tx, ty) = ((gx - x0 as f64) as f32, (gy - y0 as f64) as f32);
        let px = |x: i64, y: i64| -> Option<f32> {
            let tile = self
                .tiles
                .get(&((x.div_euclid(256)) as u32, (y.div_euclid(256)) as u32))?;
            let lx = x.rem_euclid(256) as usize * tile.n / 256;
            let ly = y.rem_euclid(256) as usize * tile.n / 256;
            Some(tile.samples[ly * tile.n + lx])
        };
        Some(mix(
            mix(px(x0, y0)?, px(x0 + 1, y0)?, tx),
            mix(px(x0, y0 + 1)?, px(x0 + 1, y0 + 1)?, tx),
            ty,
        ))
    }
}

impl HeightSource for DemTerrain {
    fn height(&self, x: f64, z: f64) -> f32 {
        let (lat, lon) = self.local_to_latlon(x, z);
        let mut h = match self.height_latlon(lat, lon) {
            Some(h) => {
                self.dem_samples.set(self.dem_samples.get() + 1);
                h
            }
            None => {
                self.fallback_samples.set(self.fallback_samples.get() + 1);
                self.fallback.height(x, z)
            }
        };
        for airport in &self.airports {
            let (ax, az) = self.latlon_to_local(airport.lat, airport.lon);
            let d = ((x - ax).powi(2) + (z - az).powi(2)).sqrt();
            let t = smoothstep(
                airport.radius_m as f32,
                (airport.radius_m * 1.8) as f32,
                d as f32,
            );
            h = mix(airport.elevation_m, h, t);
        }
        h
    }
}

fn fetch_tile(id: TileId) -> io::Result<Vec<u8>> {
    let url = format!("{TERRARIUM_URL}/{}/{}/{}.png", id.z, id.x, id.y);
    let mut builder = ureq::AgentBuilder::new()
        .timeout(std::time::Duration::from_secs(30))
        .user_agent("librefs dem tile fetch");
    if let Some(proxy) = ["https_proxy", "HTTPS_PROXY", "all_proxy", "ALL_PROXY"]
        .iter()
        .find_map(|name| std::env::var(name).ok())
        .and_then(|url| ureq::Proxy::new(&url).ok())
    {
        builder = builder.proxy(proxy);
    }
    let response = builder
        .build()
        .get(&url)
        .call()
        .map_err(|e| io::Error::other(format!("fetch {url}: {e}")))?;
    let mut bytes = Vec::new();
    use std::io::Read as _;
    response
        .into_reader()
        .take(4 * 1024 * 1024)
        .read_to_end(&mut bytes)?;
    // a captive portal or error page must not poison the cache
    decode_terrarium_png(&bytes)?;
    Ok(bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tile_math_antalya() {
        // Antalya airport LTAJ
        assert_eq!(
            tile_for_latlon(36.898, 30.791, 11),
            TileId {
                z: 11,
                x: 1199,
                y: 797
            }
        );
        assert_eq!(tile_for_latlon(0.0, 0.0, 1), TileId { z: 1, x: 1, y: 1 });
    }

    #[test]
    fn terrarium_fixture_decodes() {
        // Real tile z11/1197/798 west of Antalya, stride 4 to 64x64
        // so the fixture stays small. Values are the tile's own.
        let bytes = include_bytes!("../tests/fixtures/terrarium-z11-1197-798-s4.png");
        let (n, samples) = decode_terrarium_png(bytes).unwrap();
        assert_eq!(n, 64);
        let min = samples.iter().fold(f32::INFINITY, |a, &b| a.min(b));
        let max = samples.iter().fold(f32::NEG_INFINITY, |a, &b| a.max(b));
        assert!((min - -2.34).abs() < 0.1, "min {min}");
        assert!((max - 1983.75).abs() < 0.1, "max {max}");
        assert!((samples[32 * 64 + 32] - 371.32).abs() < 0.1);
        assert!((samples[0] - 1036.70).abs() < 0.1);
    }

    #[test]
    fn srtm_fixture_decodes() {
        // Real SRTM crop around Antalya airport from N36E030, 65x65
        // at 16 arc second spacing. Centre sample is the airport.
        let bytes = include_bytes!("../tests/fixtures/srtm-n36e030-antalya-65.hgt");
        let (n, samples) = decode_srtm_hgt(bytes).unwrap();
        assert_eq!(n, 65);
        assert_eq!(samples[32 * 65 + 32], 51.0);
        let min = samples.iter().fold(f32::INFINITY, |a, &b| a.min(b));
        let max = samples.iter().fold(f32::NEG_INFINITY, |a, &b| a.max(b));
        assert_eq!((min, max), (0.0, 67.0));
        // void fill: punch a hole and a corner void
        let mut holed = samples.clone();
        holed[32 * 65 + 32] = -32768.0;
        holed[0] = -32768.0;
        let bytes: Vec<u8> = holed
            .iter()
            .flat_map(|v| (*v as i16).to_be_bytes())
            .collect();
        let (_, filled) = decode_srtm_hgt(&bytes).unwrap();
        assert!(filled.iter().all(|v| *v > -1000.0));
        assert!((filled[32 * 65 + 32] - 51.0).abs() < 20.0);
    }

    #[test]
    fn dem_terrain_fallback_and_flatten() {
        let mut dem = DemTerrain::new(36.898, 30.791, 11);
        // no tiles loaded: procedural fallback serves everything
        let h = dem.height(0.0, 0.0);
        assert!(h.is_finite());
        assert_eq!(dem.sample_counts(), (0, 1));
        // airport flatten wins inside the radius even over fallback
        dem.airports.push(Airport {
            name: "LTAJ".into(),
            lat: 36.898,
            lon: 30.791,
            elevation_m: 54.0,
            radius_m: 2000.0,
        });
        assert_eq!(dem.height(0.0, 0.0), 54.0);
        assert_eq!(dem.height(1500.0, 0.0), 54.0);
        let far = dem.height(20_000.0, 0.0);
        assert_ne!(far, 54.0);
        // local round trip
        let (lat, lon) = dem.local_to_latlon(1000.0, -2000.0);
        let (x, z) = dem.latlon_to_local(lat, lon);
        assert!((x - 1000.0).abs() < 0.01 && (z + 2000.0).abs() < 0.01);
    }

    #[test]
    fn dem_terrain_samples_cached_tile() {
        // Seed a cache dir with the fixture tile under its real id.
        // The fixture is 64px where a real tile is 256px; sampling
        // scales, so heights still land in the tile's real range.
        let dir = std::env::temp_dir().join(format!("librefs-dem-test-{}", std::process::id()));
        let path = DemTerrain::cache_path(
            &dir,
            TileId {
                z: 11,
                x: 1197,
                y: 798,
            },
        );
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(
            &path,
            include_bytes!("../tests/fixtures/terrarium-z11-1197-798-s4.png"),
        )
        .unwrap();
        // centre of tile 1197/798
        let lon = 1197.5 / 2048.0 * 360.0 - 180.0;
        let lat = (std::f64::consts::PI * (1.0 - 2.0 * 798.5 / 2048.0))
            .sinh()
            .atan()
            .to_degrees();
        let mut dem = DemTerrain::new(lat, lon, 11);
        let stats = dem.ensure_area(lat, lon, 1000.0, &dir, false);
        assert_eq!(stats.tiles_loaded, 1);
        assert_eq!(stats.from_cache, 1);
        assert_eq!(stats.missing, 0);
        let h = dem.height(0.0, 0.0);
        assert!((-10.0..2100.0).contains(&h), "height {h}");
        assert_eq!(dem.sample_counts().0, 1);
        std::fs::remove_dir_all(&dir).ok();
    }
}
