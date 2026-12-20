use librefs_world::dem::{Airport, DemTerrain};
use librefs_world::render::{timed, Scene};
use std::fmt::Write as _;
use std::path::PathBuf;

// world-render [out-dir] [--dem lat,lon,zoom] [--cache dir]
//              [--airport name,lat,lon,elev_m,radius_m]... [--offline]
// Without --dem the height source is the procedural coast. With it,
// terrarium tiles around lat/lon fill the grid, fetched into the
// cache dir (default ~/.cache/librefs/dem) unless --offline, and
// airports flatten to field elevation.
fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut out_dir = "docs/renders".to_string();
    let mut dem_spec: Option<(f64, f64, u32)> = None;
    let mut cache_dir: Option<PathBuf> = None;
    let mut airports: Vec<Airport> = Vec::new();
    let mut offline = false;
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        let mut value = |name: &str| {
            iter.next()
                .cloned()
                .unwrap_or_else(|| panic!("{name} needs a value"))
        };
        match arg.as_str() {
            "--dem" => {
                let parts: Vec<f64> = value(arg)
                    .split(',')
                    .map(|p| p.trim().parse().expect("--dem lat,lon,zoom"))
                    .collect();
                assert_eq!(parts.len(), 3, "--dem lat,lon,zoom");
                dem_spec = Some((parts[0], parts[1], parts[2] as u32));
            }
            "--cache" => cache_dir = Some(PathBuf::from(value(arg))),
            "--offline" => offline = true,
            "--airport" => {
                let spec = value(arg);
                let parts: Vec<&str> = spec.split(',').collect();
                assert_eq!(parts.len(), 5, "--airport name,lat,lon,elev_m,radius_m");
                airports.push(Airport {
                    name: parts[0].to_string(),
                    lat: parts[1].trim().parse().expect("airport lat"),
                    lon: parts[2].trim().parse().expect("airport lon"),
                    elevation_m: parts[3].trim().parse().expect("airport elev"),
                    radius_m: parts[4].trim().parse().expect("airport radius"),
                });
            }
            _ => out_dir = arg.clone(),
        }
    }
    std::fs::create_dir_all(&out_dir).unwrap();
    let mut report = String::new();

    let (scene, init_note) = match dem_spec {
        Some((lat, lon, zoom)) => {
            let cache_dir = cache_dir.unwrap_or_else(|| {
                let home = std::env::var("HOME").unwrap_or_else(|_| ".".into());
                PathBuf::from(home).join(".cache/librefs/dem")
            });
            let mut dem = DemTerrain::new(lat, lon, zoom);
            dem.airports = airports;
            // grid spans -45 km to +25 km on both axes around origin
            let (stats, t) = timed("dem ensure_area", || {
                dem.ensure_area(lat, lon, 52_000.0, &cache_dir, !offline)
            });
            let ((scene, counts), t2) = timed("scene init (dem grid)", || Scene::with_dem(&dem));
            let note = format!(
                "dem origin {lat},{lon} zoom {zoom} tiles loaded {} fetched {} cache {} missing {} grid samples dem {} fallback {} airports {} ({t}, {t2})",
                stats.tiles_loaded,
                stats.fetched,
                stats.from_cache,
                stats.missing,
                counts.0,
                counts.1,
                dem.airports.len()
            );
            (scene, note)
        }
        None => {
            let (scene, t) = timed("scene init (luts, cloud noise, ocean fft)", Scene::new);
            (scene, t)
        }
    };
    writeln!(report, "{init_note}").unwrap();
    eprintln!("{init_note}");

    let mut save = |name: &str, img: &librefs_world::Image, extra: &str, report: &mut String| {
        eprintln!("rendered {name}");
        let path = format!("{out_dir}/{name}.ppm");
        img.write_ppm(&path).unwrap();
        let (mean, black, peak) = img.stats();
        writeln!(
            report,
            "{name} {}x{} mean {mean:.3} black {:.2}% peak {peak:.2} {extra}",
            img.w,
            img.h,
            black * 100.0
        )
        .unwrap();
    };

    let (img, t) = timed("combined", || scene.render_combined(960, 540));
    save("combined", &img, &t, &mut report);
    let (img, t) = timed("clouds", || scene.render_clouds_only(960, 540));
    save("clouds", &img, &t, &mut report);
    let (img, t) = timed("atmosphere", || scene.render_atmosphere(960, 360));
    save("atmosphere", &img, &t, &mut report);
    let (img, t) = timed("ocean", || scene.render_ocean(1000, 400));
    save("ocean", &img, &t, &mut report);
    let ((img, stats), t) = timed("terrain cdlod", || scene.render_terrain_cdlod(720, 720));
    save("terrain-cdlod", &img, &format!("{stats} {t}"), &mut report);
    let ((img, stats), t) = timed("meshlets", || scene.render_meshlets(720, 720));
    save("meshlets", &img, &format!("{stats} {t}"), &mut report);

    // ocean cascade numbers
    for (i, c) in scene.ocean.cascades.iter().enumerate() {
        let max_h = c
            .displacement
            .iter()
            .map(|d| d.y.abs())
            .fold(0.0f32, f32::max);
        let foam = c.foam.iter().filter(|f| **f > 0.05).count();
        writeln!(
            report,
            "ocean cascade {i} size {} length {:.0}m max height {max_h:.2}m foam texels {foam}/{}",
            c.params.size,
            c.params.length_scale,
            c.foam.len()
        )
        .unwrap();
    }
    eprintln!("done");
    print!("{report}");
    std::fs::write(format!("{out_dir}/stats.txt"), &report).unwrap();
}
