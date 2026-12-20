//! Render the PFD proof surface offscreen from a seeded store and
//! write the surface texture plus its material binding record.
//!
//! usage: display-proof <out-dir>

use anyhow::{Context, Result};
use librefs_systems::display;
use librefs_systems::store::SimStore;

fn main() -> Result<()> {
    let out_dir = std::env::args()
        .nth(1)
        .context("usage: display-proof <out-dir>")?;
    let out_dir = std::path::PathBuf::from(out_dir);
    let mut store = SimStore::new();
    for (name, value, unit) in [
        ("AIRSPEED INDICATED", 250.0, "knots"),
        ("PLANE ALTITUDE", 10000.0, "feet"),
        ("PLANE PITCH DEGREES", 2.5, "degrees"),
        ("PLANE BANK DEGREES", -12.0, "degrees"),
        ("PLANE HEADING DEGREES MAGNETIC", 87.0, "degrees"),
        ("VERTICAL SPEED", 1200.0, "feet per minute"),
    ] {
        store.set_simvar(name, 0, value, unit);
    }
    let html = display::pfd_html(&display::simvar_bridge_js(&store));
    std::fs::create_dir_all(&out_dir)?;
    std::fs::write(out_dir.join("pfd.html"), &html)?;
    // PFD_L is 768x768 in the FBW panel.cfg.
    let surface = display::render_surface("PFD_L", 768, 768, &html, &out_dir.join("PFD_L.png"))?;
    std::fs::write(
        out_dir.join("PFD_L.binding.json"),
        display::binding_json(&surface),
    )?;
    println!(
        "rendered {} {}x{} via {} -> {}",
        surface.texture,
        surface.width,
        surface.height,
        surface.renderer,
        surface.png.display()
    );
    Ok(())
}
