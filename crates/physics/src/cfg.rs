//! MSFS aircraft cfg parsing. The files are INI-like: `[SECTION]`,
//! `key = value ; comment`, comma lists and `x:y` lookup tables.
//! 2020 and 2024 use the same flight_model.cfg / engines.cfg layout,
//! 2024 modular packages just merge several of them before this point.

use std::collections::HashMap;

#[derive(Clone, Debug, Default)]
pub struct Cfg {
    sections: HashMap<String, HashMap<String, String>>,
    order: Vec<String>,
}

impl Cfg {
    pub fn parse(text: &str) -> Self {
        let mut cfg = Cfg::default();
        let mut section = String::new();
        for raw in text.lines() {
            let line = raw.split(';').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            if line.starts_with('[') && line.ends_with(']') {
                section = line[1..line.len() - 1].trim().to_ascii_uppercase();
                if !cfg.sections.contains_key(&section) {
                    cfg.order.push(section.clone());
                }
                cfg.sections.entry(section.clone()).or_default();
                continue;
            }
            if let Some((k, v)) = line.split_once('=') {
                cfg.sections
                    .entry(section.clone())
                    .or_default()
                    .insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
            }
        }
        cfg
    }

    /// Merge a later modular cfg over this one, key by key.
    pub fn merge(&mut self, other: Cfg) {
        for name in other.order {
            if !self.sections.contains_key(&name) {
                self.order.push(name.clone());
            }
            let entry = self.sections.entry(name.clone()).or_default();
            if let Some(keys) = other.sections.get(&name) {
                for (k, v) in keys {
                    entry.insert(k.clone(), v.clone());
                }
            }
        }
    }

    pub fn get(&self, section: &str, key: &str) -> Option<&str> {
        self.sections
            .get(&section.to_ascii_uppercase())?
            .get(&key.to_ascii_lowercase())
            .map(String::as_str)
    }

    pub fn f64(&self, section: &str, key: &str, default: f64) -> f64 {
        self.get(section, key)
            .and_then(|v| v.trim().parse().ok())
            .unwrap_or(default)
    }

    pub fn list(&self, section: &str, key: &str) -> Vec<f64> {
        self.get(section, key)
            .map(|v| v.split(',').filter_map(|p| p.trim().parse().ok()).collect())
            .unwrap_or_default()
    }

    /// `x0:y0, x1:y1, ...` lookup table, sorted by x.
    pub fn table(&self, section: &str, key: &str) -> Vec<(f64, f64)> {
        let mut pts: Vec<(f64, f64)> = self
            .get(section, key)
            .map(|v| {
                v.split(',')
                    .filter_map(|p| {
                        let (x, y) = p.trim().split_once(':')?;
                        Some((x.trim().parse().ok()?, y.trim().parse().ok()?))
                    })
                    .collect()
            })
            .unwrap_or_default();
        pts.sort_by(|a, b| a.0.total_cmp(&b.0));
        pts
    }

    pub fn section_names(&self) -> &[String] {
        &self.order
    }

    pub fn keys(&self, section: &str) -> Vec<String> {
        let mut keys: Vec<String> = self
            .sections
            .get(&section.to_ascii_uppercase())
            .map(|s| s.keys().cloned().collect())
            .unwrap_or_default();
        keys.sort();
        keys
    }
}

pub fn interp(table: &[(f64, f64)], x: f64) -> f64 {
    if table.is_empty() {
        return 0.0;
    }
    if x <= table[0].0 {
        return table[0].1;
    }
    for w in table.windows(2) {
        if x <= w[1].0 {
            let t = (x - w[0].0) / (w[1].0 - w[0].0).max(1e-9);
            return w[0].1 + t * (w[1].1 - w[0].1);
        }
    }
    table[table.len() - 1].1
}
