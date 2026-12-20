use librefs_world::render::{timed, Scene};
use std::fmt::Write as _;

fn main() {
    let out_dir = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "docs/renders".into());
    std::fs::create_dir_all(&out_dir).unwrap();
    let (scene, t) = timed("scene init (luts, cloud noise, ocean fft)", Scene::new);
    let mut report = String::new();
    writeln!(report, "{t}").unwrap();
    eprintln!("{t}");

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
