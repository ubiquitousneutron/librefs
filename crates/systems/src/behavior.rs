//! Behavior XML bindings: ANIM_CODE drives pose, VISIBILITY_CODE
//! drives node visibility, both through the calculator evaluator.
//!
//! The extractor reads the two shapes model XML uses:
//! `<Animation name="c_gear" length="200"><Code>...</Code></Animation>`
//! (also `ANIM_CODE`/`ANIM_LENGTH` elements inside `PartInfo`) and
//! `<PartInfo><Name>CONE</Name><Visibility><Code>...</Code></Visibility>`.
//! Templates, mouse rectangles and `UseTemplate` expansion are not
//! handled yet; code found inside a template definition still
//! extracts, which is enough to list what a model wants.

use crate::calc;
use crate::store::SimStore;
use anyhow::Result;

#[derive(Debug, Clone, PartialEq)]
pub struct AnimBinding {
    pub name: String,
    pub code: String,
    /// ANIM_LENGTH in frames. Calculator code returns a frame;
    /// pose is frame / length clamped to 0..=1.
    pub length: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct VisibilityBinding {
    pub name: String,
    pub code: String,
}

#[derive(Debug, Default, Clone, PartialEq)]
pub struct Behavior {
    pub animations: Vec<AnimBinding>,
    pub visibility: Vec<VisibilityBinding>,
}

impl Behavior {
    /// Normalized pose per animation, in the shape the glTF loader
    /// takes (`LoadOptions::pose`).
    pub fn pose(&self, store: &mut SimStore) -> Result<Vec<(String, f32)>> {
        let mut out = Vec::new();
        for anim in &self.animations {
            let frame = calc::execute(store, &anim.code)?;
            let normalized = if anim.length > 0.0 {
                (frame / anim.length).clamp(0.0, 1.0)
            } else {
                frame.clamp(0.0, 1.0)
            };
            out.push((anim.name.clone(), normalized as f32));
        }
        Ok(out)
    }

    /// Names whose VISIBILITY_CODE evaluated false. Feed these to
    /// the loader hide list instead of hardcoded prefixes.
    pub fn hidden(&self, store: &mut SimStore) -> Result<Vec<String>> {
        let mut out = Vec::new();
        for vis in &self.visibility {
            if calc::execute(store, &vis.code)? == 0.0 {
                out.push(vis.name.clone());
            }
        }
        Ok(out)
    }
}

fn unescape(text: &str) -> String {
    let text = text
        .strip_prefix("<![CDATA[")
        .and_then(|t| t.strip_suffix("]]>"))
        .unwrap_or(text);
    text.replace("&lt;", "<")
        .replace("&gt;", ">")
        .replace("&quot;", "\"")
        .replace("&apos;", "'")
        .replace("&amp;", "&")
        .trim()
        .to_owned()
}

/// Inner text of the first `<tag>...</tag>` in `xml`.
fn element(xml: &str, tag: &str) -> Option<String> {
    let open = format!("<{tag}>");
    let close = format!("</{tag}>");
    let start = xml.find(&open)? + open.len();
    let end = xml[start..].find(&close)? + start;
    Some(unescape(&xml[start..end]))
}

fn attr(tag_text: &str, name: &str) -> Option<String> {
    for quote in ['"', '\''] {
        let needle = format!("{name}={quote}");
        if let Some(start) = tag_text.find(&needle) {
            let rest = &tag_text[start + needle.len()..];
            if let Some(end) = rest.find(quote) {
                return Some(rest[..end].to_owned());
            }
        }
    }
    None
}

/// Split xml into top level-ish chunks starting at each `<tag`.
fn chunks<'a>(xml: &'a str, tag: &str) -> Vec<&'a str> {
    let needle = format!("<{tag}");
    let mut starts: Vec<usize> = Vec::new();
    let mut from = 0;
    while let Some(found) = xml[from..].find(&needle) {
        starts.push(from + found);
        from += found + needle.len();
    }
    starts
        .iter()
        .enumerate()
        .map(|(i, start)| {
            let end = starts.get(i + 1).copied().unwrap_or(xml.len());
            &xml[*start..end]
        })
        .collect()
}

pub fn parse_behavior_xml(xml: &str) -> Behavior {
    let mut behavior = Behavior::default();

    for chunk in chunks(xml, "Animation") {
        let Some(tag_end) = chunk.find('>') else {
            continue;
        };
        let tag = &chunk[..tag_end];
        let Some(name) = attr(tag, "name") else {
            continue;
        };
        let length = attr(tag, "length")
            .and_then(|v| v.parse().ok())
            .unwrap_or(100.0);
        if let Some(code) = element(chunk, "Code").filter(|c| !c.is_empty()) {
            behavior.animations.push(AnimBinding { name, code, length });
        }
    }

    for chunk in chunks(xml, "PartInfo") {
        let name = element(chunk, "Name").unwrap_or_default();
        if name.is_empty() {
            continue;
        }
        if let Some(code) = element(chunk, "ANIM_CODE").filter(|c| !c.is_empty()) {
            let length = element(chunk, "ANIM_LENGTH")
                .and_then(|v| v.parse().ok())
                .unwrap_or(100.0);
            behavior.animations.push(AnimBinding {
                name: name.clone(),
                code,
                length,
            });
        }
        // Visibility wraps its code: <Visibility><Code>..</Code></Visibility>
        if let Some(vis) = chunk.find("<Visibility>") {
            if let Some(code) = element(&chunk[vis..], "Code").filter(|c| !c.is_empty()) {
                behavior.visibility.push(VisibilityBinding { name, code });
            }
        } else if let Some(code) = element(chunk, "VISIBILITY_CODE").filter(|c| !c.is_empty()) {
            behavior.visibility.push(VisibilityBinding { name, code });
        }
    }

    behavior
}

#[cfg(test)]
mod tests {
    use super::*;

    const XML: &str = r#"
<ModelInfo>
  <Animation name="c_gear" guid="x" length="200">
    <Code>(A:GEAR POSITION:0, percent over 100) 200 *</Code>
  </Animation>
  <PartInfo>
    <Name>CONE_GEAR</Name>
    <Visibility><Code>(L:SHOW_GROUND_EQUIP, bool)</Code></Visibility>
  </PartInfo>
  <PartInfo>
    <Name>flaps</Name>
    <ANIM_CODE>(A:TRAILING EDGE FLAPS LEFT PERCENT, percent over 100) 100 *</ANIM_CODE>
    <ANIM_LENGTH>100</ANIM_LENGTH>
  </PartInfo>
</ModelInfo>"#;

    #[test]
    fn extracts_and_evaluates() {
        let behavior = parse_behavior_xml(XML);
        assert_eq!(behavior.animations.len(), 2);
        assert_eq!(behavior.visibility.len(), 1);
        let mut store = SimStore::new();
        store.set_simvar("GEAR POSITION:0", 0, 80.0, "percent");
        store.set_simvar("TRAILING EDGE FLAPS LEFT PERCENT", 0, 50.0, "percent");
        let pose = behavior.pose(&mut store).unwrap();
        assert_eq!(pose[0], ("c_gear".to_owned(), 0.8));
        assert_eq!(pose[1], ("flaps".to_owned(), 0.5));
        // SHOW_GROUND_EQUIP never written, so cones hide.
        assert_eq!(behavior.hidden(&mut store).unwrap(), ["CONE_GEAR"]);
        store.set_lvar("SHOW_GROUND_EQUIP", 0, 1.0, "bool");
        assert!(behavior.hidden(&mut store).unwrap().is_empty());
    }
}
