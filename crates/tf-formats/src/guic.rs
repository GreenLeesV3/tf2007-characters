//! `.guic` GUI layout scripts (e.g. `gui\game_global.guic`): plain text, one `Key value...` per line,
//! nested `Begin <Kind> [platform tags]` ... `End` blocks (Font, Image, Icon, Style, Window, ...).
//! Values hold one or more space-separated states, each a comma list (`Position 39,17 -100,17`).
//! Platform tags on `Begin` (ps2 wii 360 ps3 win_pc) select the block; untagged blocks apply to all.
//! Research notes: hud.md 1.2, 4.
use anyhow::{Result, bail};
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Debug, Clone, Default, Serialize)]
pub struct Node {
    pub kind: String,
    pub tags: Vec<String>,
    pub props: Vec<(String, String)>,
    pub children: Vec<Node>,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct Gui {
    /// Top-level `Key value` lines (Display, Path, Allocate, ...).
    pub top: Vec<(String, String)>,
    pub roots: Vec<Node>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub enum Coords {
    /// Pixel rectangle x, y, w, h in the image.
    Pixels([f32; 4]),
    /// Normalised rectangle (NCoords) u, v, w, h.
    Normalised([f32; 4]),
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Icon {
    pub image: String,
    pub coords: Coords,
    /// 0..127/128 scale.
    pub colour: [f32; 4],
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Style {
    pub font_colour: Option<[f32; 4]>,
    pub background: Option<[f32; 4]>,
}

impl Node {
    pub fn get(&self, key: &str) -> Option<&str> {
        self.props.iter().find(|(k, _)| k.eq_ignore_ascii_case(key)).map(|(_, v)| v.as_str())
    }
    pub fn name(&self) -> Option<&str> {
        self.get("Name")
    }
    /// Selected for the PC build: untagged, or tagged `win_pc`.
    pub fn for_pc(&self) -> bool {
        self.tags.is_empty() || self.tags.iter().any(|t| t.eq_ignore_ascii_case("win_pc"))
    }
    /// First state of a comma-list value (`Position 39,17 -100,17` -> [39, 17]).
    pub fn first(&self, key: &str) -> Option<Vec<f32>> {
        self.get(key).and_then(|v| states(v).into_iter().next())
    }
    /// Depth-first search for a PC window by name.
    pub fn find(&self, name: &str) -> Option<&Node> {
        if self.kind.eq_ignore_ascii_case("Window") && self.for_pc() && self.name().is_some_and(|n| n.eq_ignore_ascii_case(name)) {
            return Some(self);
        }
        self.children.iter().filter(|c| c.for_pc()).find_map(|c| c.find(name))
    }
}

/// Space-separated states, each a comma list of numbers (non-numbers are skipped).
pub fn states(value: &str) -> Vec<Vec<f32>> {
    value
        .split_whitespace()
        .map(|s| s.split(',').filter_map(|x| x.trim().parse::<f32>().ok()).collect::<Vec<_>>())
        .filter(|v| !v.is_empty())
        .collect()
}

fn unquote(s: &str) -> &str {
    s.trim().trim_matches('"')
}

fn colour(v: &[f32]) -> Option<[f32; 4]> {
    (v.len() >= 4).then(|| [v[0], v[1], v[2], v[3]])
}

pub fn parse(text: &str) -> Result<Gui> {
    let mut gui = Gui::default();
    let mut stack: Vec<Node> = Vec::new();
    for (line_no, raw) in text.lines().enumerate() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with("//") || line.starts_with(';') {
            continue;
        }
        let (key, rest) = line.split_once(char::is_whitespace).map_or((line, ""), |(k, r)| (k, r.trim()));
        if key.eq_ignore_ascii_case("Begin") {
            let mut words = rest.split_whitespace();
            let kind = words.next().unwrap_or("").to_string();
            stack.push(Node { kind, tags: words.map(String::from).collect(), ..Node::default() });
        } else if key.eq_ignore_ascii_case("End") {
            let Some(node) = stack.pop() else { bail!("guic line {}: End without Begin", line_no + 1) };
            match stack.last_mut() {
                Some(parent) => parent.children.push(node),
                None => gui.roots.push(node),
            }
        } else {
            let pair = (key.to_string(), rest.to_string());
            match stack.last_mut() {
                Some(n) => n.props.push(pair),
                None => gui.top.push(pair),
            }
        }
    }
    if !stack.is_empty() {
        bail!("guic: {} unclosed Begin blocks", stack.len());
    }
    Ok(gui)
}

impl Gui {
    fn pc_roots(&self, kind: &str) -> impl Iterator<Item = &Node> {
        self.roots.iter().filter(move |n| n.kind.eq_ignore_ascii_case(kind) && n.for_pc())
    }
    /// Image name -> file stem (later PC definitions win).
    pub fn images(&self) -> BTreeMap<String, String> {
        self.pc_roots("Image").filter_map(|n| Some((n.name()?.to_ascii_lowercase(), unquote(n.get("File")?).to_string()))).collect()
    }
    pub fn icons(&self) -> BTreeMap<String, Icon> {
        self.pc_roots("Icon")
            .filter_map(|n| {
                let image = n.get("Image")?.to_string();
                let coords = if let Some(c) = n.first("NCoords").filter(|c| c.len() >= 4) {
                    Coords::Normalised([c[0], c[1], c[2], c[3]])
                } else {
                    let c = n.first("Coords").filter(|c| c.len() >= 4)?;
                    Coords::Pixels([c[0], c[1], c[2], c[3]])
                };
                let colour = n.first("Colour").and_then(|c| colour(&c)).unwrap_or([127.0; 4]);
                Some((n.name()?.to_ascii_lowercase(), Icon { image, coords, colour }))
            })
            .collect()
    }
    pub fn styles(&self) -> BTreeMap<String, Style> {
        self.pc_roots("Style")
            .filter_map(|n| {
                let font_colour = n.get("Font").and_then(|f| states(f).into_iter().find(|s| s.len() >= 4)).and_then(|c| colour(&c));
                let background = n.first("BackgroundColour").and_then(|c| colour(&c));
                Some((n.name()?.to_ascii_lowercase(), Style { font_colour, background }))
            })
            .collect()
    }
    /// A PC window anywhere in the tree.
    pub fn window(&self, name: &str) -> Option<&Node> {
        self.pc_roots("Window").find_map(|n| n.find(name))
    }
    /// `Display w,h` (virtual canvas), default 640 x 480.
    pub fn display(&self) -> (f32, f32) {
        self.top
            .iter()
            .find(|(k, _)| k.eq_ignore_ascii_case("Display"))
            .and_then(|(_, v)| states(v).into_iter().next())
            .filter(|v| v.len() >= 2)
            .map_or((640.0, 480.0), |v| (v[0], v[1]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = "Display 640,480\r\nBegin Image ps2 wii\r\nName health2\r\nFile \"gui/gfx/health2\"\r\nEnd\r\nBegin Image 360 ps3 win_pc\r\nName health2\r\nFile \"gui/gfx/health2_hr\"\r\nEnd\r\nBegin Icon\r\nName health2\r\nImage health2\r\nNCoords 0,0,1,1\r\nColour 127,127,127,127\r\nEnd\r\nBegin Icon ps2\r\nName bar\r\nImage health2\r\nCoords 1,1,2,2\r\nEnd\r\nBegin Style\r\nName blue\r\nFont default 0,127,0,128 14,12\r\nBackgroundColour 50,90,127,128\r\nEnd\r\nBegin Window\r\nName Player_Health\r\nPosition 39,17 -100,17 -100,17\r\nWidescreen LEFT\r\nBegin Window\r\nName health_bar\r\nPosition 34,22\r\nEnd\r\nEnd\r\n";

    #[test]
    fn parses_tree_platforms_and_tables() {
        let g = parse(SAMPLE).unwrap();
        assert_eq!(g.display(), (640.0, 480.0));
        assert_eq!(g.images()["health2"], "gui/gfx/health2_hr");
        let icons = g.icons();
        assert_eq!(icons["health2"].coords, Coords::Normalised([0.0, 0.0, 1.0, 1.0]));
        assert!(!icons.contains_key("bar"));
        assert_eq!(g.styles()["blue"].background, Some([50.0, 90.0, 127.0, 128.0]));
        assert_eq!(g.styles()["blue"].font_colour, Some([0.0, 127.0, 0.0, 128.0]));
        let w = g.window("player_health").unwrap();
        assert_eq!(w.first("Position"), Some(vec![39.0, 17.0]));
        assert_eq!(states(w.get("Position").unwrap()).len(), 3);
        assert_eq!(g.window("health_bar").unwrap().first("Position"), Some(vec![34.0, 22.0]));
    }

    #[test]
    fn rejects_unbalanced() {
        assert!(parse("Begin Window\nName a\n").is_err());
        assert!(parse("End\n").is_err());
    }
}
