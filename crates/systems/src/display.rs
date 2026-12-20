//! HTML display path: one panel surface rendered offscreen.
//!
//! An instrument page runs with a `SimVar` bridge injected from
//! the store snapshot, renders at the panel.cfg pixel size, and
//! the PNG binds to the interior material
//! of the same name through `LoadOptions::display_textures` in the
//! glTF loader. The bridge is a snapshot per render; a live host
//! needs a persistent browser with a value channel, which is the
//! next step once one surface is proven.
//!
//! The bundled PFD page is ours, written against the same
//! `SimVar.GetSimVarValue` calls FBW instruments make. It is a
//! proof of the path, not a lit FBW display.

use crate::store::SimStore;
use anyhow::{bail, Context, Result};
use std::path::{Path, PathBuf};
use std::process::Command;

#[derive(Debug, Clone)]
pub struct SurfaceTexture {
    /// panel.cfg texture name, also the interior material name.
    pub texture: String,
    pub width: u32,
    pub height: u32,
    pub png: PathBuf,
    /// Which renderer produced it: "chromium" or "node-svg".
    pub renderer: String,
}

/// JS bridge injected before the instrument page. Values come from
/// the store snapshot; writes are recorded on `window.__simvarWrites`
/// so a probe can read them back.
pub fn simvar_bridge_js(store: &SimStore) -> String {
    let mut entries = String::new();
    for (name, value, unit) in store.snapshot() {
        entries.push_str(&format!("{:?}: [{}, {:?}],", name, value, unit));
    }
    format!(
        r#"window.__simvars = {{{entries}}};
window.__simvarWrites = [];
window.SimVar = {{
  GetSimVarValue(name, unit) {{
    const norm = name.toUpperCase().replaceAll('_', ' ');
    const key = norm.includes(':') ? norm : 'A:' + norm;
    const entry = window.__simvars[key];
    return entry ? entry[0] : 0;
  }},
  SetSimVarValue(name, unit, value) {{
    const norm = name.toUpperCase().replaceAll('_', ' ');
    const key = norm.includes(':') ? norm : 'A:' + norm;
    window.__simvars[key] = [value, unit];
    window.__simvarWrites.push([key, value, unit]);
    return Promise.resolve();
  }},
  GetSimVarValueFastReg(name, unit) {{ return this.GetSimVarValue(name, unit); }},
  IsReady() {{ return true; }},
}};
window.Coherent = {{
  call() {{ return Promise.resolve(); }},
  on() {{}},
  trigger() {{}},
}};
window.RegisterViewListener = function () {{
  return {{ on() {{}}, trigger() {{}} }};
}};
"#
    )
}

/// Our PFD proof instrument: attitude, speed and altitude tapes,
/// heading, built as SVG from SimVar values only. SVG keeps the
/// page renderable both in a browser and in the minimal JS host.
pub fn pfd_html(bridge_js: &str) -> String {
    format!(
        r##"<!doctype html>
<html><head><meta charset="utf-8"><style>
html,body{{margin:0;background:#000;overflow:hidden}}
</style></head><body>
<div id="pfd"></div>
<script>{bridge_js}</script>
<script>
const pitch = SimVar.GetSimVarValue('PLANE PITCH DEGREES', 'degrees');
const bank = SimVar.GetSimVarValue('PLANE BANK DEGREES', 'degrees');
const ias = SimVar.GetSimVarValue('AIRSPEED INDICATED', 'knots');
const alt = SimVar.GetSimVarValue('PLANE ALTITUDE', 'feet');
const hdg = SimVar.GetSimVarValue('PLANE HEADING DEGREES MAGNETIC', 'degrees');
const vs = SimVar.GetSimVarValue('VERTICAL SPEED', 'feet per minute');
let s = '<svg xmlns="http://www.w3.org/2000/svg" width="768" height="768">';
s += '<rect width="768" height="768" fill="black"/>';
s += `<g transform="translate(384,340) rotate(${{-bank}}) translate(0,${{pitch * 8}})">`;
s += '<rect x="-500" y="-600" width="1000" height="600" fill="#2a7fd4"/>';
s += '<rect x="-500" y="0" width="1000" height="600" fill="#7a4a21"/>';
s += '<rect x="-500" y="-2" width="1000" height="4" fill="white"/>';
for (const p of [-20, -10, 10, 20]) {{
  const y = -p * 8, w = Math.abs(p) === 10 ? 60 : 40;
  s += `<rect x="${{-w}}" y="${{y - 1}}" width="${{w * 2}}" height="3" fill="white"/>`;
  s += `<text x="${{-w - 24}}" y="${{y + 6}}" fill="white" font-size="20" font-family="monospace" text-anchor="middle">${{Math.abs(p)}}</text>`;
  s += `<text x="${{w + 24}}" y="${{y + 6}}" fill="white" font-size="20" font-family="monospace" text-anchor="middle">${{Math.abs(p)}}</text>`;
}}
s += '</g>';
// Cover everything outside the attitude window; clipPath
// support in SVG rasterizers is too uneven to rely on.
s += '<rect x="0" y="0" width="150" height="768" fill="black"/>';
s += '<rect x="618" y="0" width="150" height="768" fill="black"/>';
s += '<rect x="150" y="0" width="468" height="60" fill="black"/>';
s += '<rect x="150" y="620" width="468" height="148" fill="black"/>';
s += '<path d="M264 340 H344 V362 M504 340 H424 V362" stroke="#ffe600" stroke-width="6" fill="none"/>';
s += '<rect x="378" y="334" width="12" height="12" fill="#ffe600"/>';
function tape(x, value, step, label) {{
  let t = `<rect x="${{x}}" y="60" width="110" height="560" fill="#141414"/>`;
  for (let d = -5; d <= 5; d++) {{
    const v = Math.round(value / step) * step + d * step;
    const y = 340 - (v - value) / step * 56;
    if (y > 70 && y < 615)
      t += `<text x="${{x + 100}}" y="${{y + 7}}" fill="white" font-size="22" font-family="monospace" text-anchor="end">${{v}}</text>`;
  }}
  t += `<rect x="${{x - 4}}" y="312" width="118" height="56" fill="black" stroke="white" stroke-width="2"/>`;
  t += `<text x="${{x + 104}}" y="352" fill="#00ff00" font-size="34" font-weight="bold" font-family="monospace" text-anchor="end">${{Math.round(value)}}</text>`;
  t += `<text x="${{x + 6}}" y="92" fill="#00ffff" font-size="20" font-family="monospace">${{label}}</text>`;
  return t;
}}
s += tape(20, ias, 20, 'IAS kt');
s += tape(638, alt, 500, 'ALT ft');
s += '<rect x="254" y="640" width="260" height="70" fill="#141414"/>';
s += `<text x="384" y="688" fill="white" font-size="36" font-weight="bold" font-family="monospace" text-anchor="middle">${{String(Math.round(hdg)).padStart(3, '0')}}°</text>`;
s += `<text x="690" y="688" fill="#00ff00" font-size="24" font-family="monospace" text-anchor="middle">VS ${{Math.round(vs)}}</text>`;
s += '<text x="24" y="688" fill="#00ffff" font-size="24" font-family="monospace">PFD_L proof</text>';
s += '</svg>';
window.__svg = s;
document.getElementById('pfd').innerHTML = s;
document.title = 'pfd-ready';
</script></body></html>"##
    )
}

pub fn find_chrome() -> Option<PathBuf> {
    if let Ok(path) = std::env::var("LIBREFS_CHROME") {
        return Some(PathBuf::from(path));
    }
    for candidate in [
        "/opt/meta-chromium/chrome",
        "/usr/bin/chromium",
        "/usr/bin/chromium-browser",
        "/usr/bin/google-chrome",
    ] {
        if Path::new(candidate).exists() {
            return Some(PathBuf::from(candidate));
        }
    }
    None
}

/// Render one surface offscreen at its panel.cfg pixel size.
/// Headless Chromium when it runs; otherwise a minimal JS host
/// (node with a DOM stub) executes the page scripts, takes the
/// SVG the instrument built, and rasterizes it with ImageMagick.
pub fn render_surface(
    texture: &str,
    width: u32,
    height: u32,
    html: &str,
    out_png: &Path,
) -> Result<SurfaceTexture> {
    let work = std::env::temp_dir().join(format!("librefs-display-{texture}"));
    std::fs::create_dir_all(&work)?;
    let page = work.join("instrument.html");
    std::fs::write(&page, html)?;
    if let Some(parent) = out_png.parent() {
        std::fs::create_dir_all(parent)?;
    }
    let renderer = match render_chrome(&page, width, height, out_png, &work) {
        Ok(()) => "chromium".to_owned(),
        Err(chrome_err) => {
            render_node_svg(html, out_png, &work).map_err(|node_err| {
                anyhow::anyhow!("chromium failed ({chrome_err:#}); node-svg failed ({node_err:#})")
            })?;
            "node-svg".to_owned()
        }
    };
    let (png_w, png_h) = png_size(out_png)?;
    if (png_w, png_h) != (width, height) {
        bail!("surface {texture} rendered {png_w}x{png_h}, want {width}x{height}");
    }
    Ok(SurfaceTexture {
        texture: texture.to_owned(),
        width,
        height,
        png: out_png.to_owned(),
        renderer,
    })
}

fn render_chrome(page: &Path, width: u32, height: u32, out_png: &Path, work: &Path) -> Result<()> {
    let chrome = find_chrome().context("no headless Chromium found, set LIBREFS_CHROME")?;
    // A stale screenshot from an earlier render must not read as
    // success when chrome fails to start.
    let _ = std::fs::remove_file(out_png);
    let output = Command::new(&chrome)
        .args([
            "--headless=new",
            "--no-sandbox",
            "--disable-gpu",
            "--hide-scrollbars",
            "--force-device-scale-factor=1",
            &format!("--window-size={width},{height}"),
            &format!("--user-data-dir={}", work.join("profile").display()),
            &format!("--screenshot={}", out_png.display()),
            &format!("file://{}", page.display()),
        ])
        .output()
        .with_context(|| format!("running {}", chrome.display()))?;
    if !out_png.exists() {
        bail!(
            "chrome wrote no screenshot: {}",
            String::from_utf8_lossy(&output.stderr)
        );
    }
    Ok(())
}

fn render_node_svg(html: &str, out_png: &Path, work: &Path) -> Result<()> {
    // Extract script blocks and run them under node with the
    // smallest DOM stub an instrument page needs to build its SVG.
    let mut scripts = String::new();
    let mut rest = html;
    while let Some(start) = rest.find("<script>") {
        let after = &rest[start + "<script>".len()..];
        let Some(end) = after.find("</script>") else {
            break;
        };
        scripts.push_str(&after[..end]);
        scripts.push('\n');
        rest = &after[end..];
    }
    if scripts.is_empty() {
        bail!("instrument page has no scripts");
    }
    let runner = format!(
        "global.window = global;\n\
         global.document = {{ title: '', getElementById: () => ({{ set innerHTML(v) {{}}, get innerHTML() {{ return ''; }} }}) }};\n\
         {scripts}\n\
         if (!window.__svg) {{ console.error('instrument built no SVG'); process.exit(1); }}\n\
         require('fs').writeFileSync(process.argv[2], window.__svg);\n"
    );
    let runner_path = work.join("runner.js");
    let svg_path = work.join("surface.svg");
    std::fs::write(&runner_path, runner)?;
    let output = Command::new("node")
        .arg(&runner_path)
        .arg(&svg_path)
        .output()
        .context("running node JS host")?;
    if !output.status.success() {
        bail!(
            "node JS host failed: {}",
            String::from_utf8_lossy(&output.stderr)
        );
    }
    let output = Command::new("convert")
        .arg(&svg_path)
        .arg(format!("PNG32:{}", out_png.display()))
        .output()
        .context("running ImageMagick convert")?;
    if !output.status.success() || !out_png.exists() {
        bail!(
            "convert failed: {}",
            String::from_utf8_lossy(&output.stderr)
        );
    }
    Ok(())
}

pub fn png_size(path: &Path) -> Result<(u32, u32)> {
    let bytes = std::fs::read(path)?;
    if bytes.len() < 24 || &bytes[1..4] != b"PNG" {
        bail!("{} is not a PNG", path.display());
    }
    let width = u32::from_be_bytes(bytes[16..20].try_into().unwrap());
    let height = u32::from_be_bytes(bytes[20..24].try_into().unwrap());
    Ok((width, height))
}

/// Binding record the bake consumes: material name to painted image.
pub fn binding_json(surface: &SurfaceTexture) -> String {
    format!(
        "{{\"texture\": {:?}, \"material\": {:?}, \"width\": {}, \"height\": {}, \"image\": {:?}, \"renderer\": {:?}}}\n",
        surface.texture,
        surface.texture,
        surface.width,
        surface.height,
        surface.png.display().to_string(),
        surface.renderer
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bridge_carries_store_values() {
        let mut store = SimStore::new();
        store.set_simvar("AIRSPEED INDICATED", 0, 250.0, "knots");
        store.set_lvar("A32NX_FCU_ALT", 0, 10000.0, "feet");
        let js = simvar_bridge_js(&store);
        assert!(js.contains("\"A:AIRSPEED INDICATED\": [250"));
        assert!(js.contains("\"L:A32NX FCU ALT\": [10000"));
        assert!(js.contains("GetSimVarValue"));
    }
}
