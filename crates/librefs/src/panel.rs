//! panel.cfg parsing: the map from VC display surfaces to gauges.
//!
//! Each `[VCockpitNN]` section names a texture, which is also the
//! material name on the interior model, a pixel size, and one or
//! more `htmlgaugeNN` entries. An entry is either an HTML instrument
//! under `html_ui/Pages/VCockpit/Instruments/` or a WASM gauge routed
//! through `WasmInstrument.html?wasm_module=<file>&wasm_gauge=<name>`.
//! Sections with a 1x1 gauge and no texture are headless systems
//! hosts: FBW runs its flight model, FADEC and systems WASM there,
//! plus JS SystemsHost and ExtrasHost pages. The gauge hosts consume
//! this structure; nothing here renders yet.

#[derive(Debug, Clone, PartialEq)]
pub enum GaugeKind {
    Html { path: String },
    Wasm { module: String, gauge: String },
}

#[derive(Debug, Clone, PartialEq)]
pub struct Gauge {
    pub kind: GaugeKind,
    pub query: String,
    pub rect: [i32; 4],
}

#[derive(Debug, Clone, PartialEq)]
pub struct Surface {
    pub section: String,
    pub texture: String,
    pub pixel_size: [u32; 2],
    pub gauges: Vec<Gauge>,
}

impl Surface {
    /// Headless host sections paint nothing and exist to run code.
    pub fn is_host(&self) -> bool {
        self.texture == "NO_TEXTURE" || self.pixel_size == [0, 0]
    }
}

fn parse_gauge(value: &str) -> Option<Gauge> {
    let mut parts = value.split(',');
    let target = parts.next()?.trim();
    let mut rect = [0i32; 4];
    for slot in &mut rect {
        *slot = parts
            .next()
            .and_then(|p| p.trim().parse().ok())
            .unwrap_or(0);
    }
    let (path, query) = match target.split_once('?') {
        Some((path, query)) => (path, query.to_owned()),
        None => (target, String::new()),
    };
    let kind = if path.ends_with("WasmInstrument.html") {
        let mut module = String::new();
        let mut gauge = String::new();
        for pair in query.split('&') {
            match pair.split_once('=') {
                Some(("wasm_module", value)) => module = value.to_owned(),
                Some(("wasm_gauge", value)) => gauge = value.to_owned(),
                _ => {}
            }
        }
        GaugeKind::Wasm { module, gauge }
    } else {
        GaugeKind::Html {
            path: path.to_owned(),
        }
    };
    Some(Gauge { kind, query, rect })
}

pub fn parse_panel_cfg(text: &str) -> Vec<Surface> {
    let mut surfaces = Vec::new();
    let mut current: Option<Surface> = None;
    for line in text.lines() {
        let line = line.split(';').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        if let Some(section) = line.strip_prefix('[').and_then(|l| l.strip_suffix(']')) {
            if let Some(surface) = current.take() {
                surfaces.push(surface);
            }
            if section.starts_with("VCockpit") || section.starts_with("VPainting") {
                current = Some(Surface {
                    section: section.to_owned(),
                    texture: String::new(),
                    pixel_size: [0, 0],
                    gauges: Vec::new(),
                });
            }
            continue;
        }
        let Some(surface) = current.as_mut() else {
            continue;
        };
        let Some((key, value)) = line.split_once('=') else {
            continue;
        };
        let key = key.trim().to_lowercase();
        let value = value.trim();
        match key.as_str() {
            "texture" => surface.texture = value.to_owned(),
            "pixel_size" => {
                let mut parts = value.split(',').map(|p| p.trim().parse().unwrap_or(0));
                surface.pixel_size = [parts.next().unwrap_or(0), parts.next().unwrap_or(0)];
            }
            _ if key.starts_with("htmlgauge") || key.starts_with("painting") => {
                if let Some(gauge) = parse_gauge(value) {
                    surface.gauges.push(gauge);
                }
            }
            _ => {}
        }
    }
    if let Some(surface) = current.take() {
        surfaces.push(surface);
    }
    surfaces
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_fbw_panel_shape() {
        let text = "\
[VCockpit01]
pixel_size = 768,768
texture = PFD_L
htmlgauge00 = A32NX/PFD/pfd.html?Index=1, 0,0,768,768

[VCockpit02]
pixel_size = 768,768
texture = ND_L
htmlgauge00 = WasmInstrument/WasmInstrument.html?wasm_module=terronnd.wasm&wasm_gauge=terronnd,0,0,768,768,L
htmlgauge01 = A32NX/ND/nd.html?Index=1, 0,0,768,768

[VCockpit17]
pixel_size = 0,0
texture = NO_TEXTURE
htmlgauge00 = WasmInstrument/WasmInstrument.html?wasm_module=systems.wasm&wasm_gauge=systems,0,0,1,1
";
        let surfaces = parse_panel_cfg(text);
        assert_eq!(surfaces.len(), 3);
        assert_eq!(surfaces[0].texture, "PFD_L");
        assert_eq!(surfaces[0].pixel_size, [768, 768]);
        assert_eq!(
            surfaces[0].gauges[0].kind,
            GaugeKind::Html {
                path: "A32NX/PFD/pfd.html".to_owned()
            }
        );
        assert_eq!(surfaces[0].gauges[0].query, "Index=1");
        assert_eq!(surfaces[1].gauges.len(), 2);
        assert_eq!(
            surfaces[1].gauges[0].kind,
            GaugeKind::Wasm {
                module: "terronnd.wasm".to_owned(),
                gauge: "terronnd".to_owned()
            }
        );
        assert!(!surfaces[0].is_host());
        assert!(surfaces[2].is_host());
    }
}
