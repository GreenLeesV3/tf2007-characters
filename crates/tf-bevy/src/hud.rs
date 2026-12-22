//! The in-game HUD (research/notes/hud.md) drawn from the shipped layout `gui\game_global.guic` and its
//! `gui\gfx\*_pc.dds` textures, read in place. Pages: Player_Health (frame + DrawPlayerHealth bar),
//! ammo_count (weapons panel, DrawAmmoCount bars, weapon icons), radar (frame and edge lines; the map
//! and items are OPEN), target_idle (idle reticle). Layout: 640 x 480 virtual canvas; widescreen
//! windows use the fixed 0.75 horizontal scale with LEFT / CENTRE / RIGHT offsets 0 / 0.125 / 0.25 of
//! the screen width (hud.md 4); a page's anchor applies to its children [INFERRED].
use super::actor::Control;
use super::character::Source;
use super::shooting::Shooting;
use crate::TextureFormats;
use bevy::{
    asset::RenderAssetUsages,
    image::{ImageSampler, ImageType},
    prelude::*,
};
use std::collections::BTreeMap;
use tf_formats::guic::{self, Coords, Gui, Node as GuiNode};

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Anchor {
    Stretch,
    Left,
    Centre,
    Right,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Kind {
    Static,
    /// DrawPlayerHealth: icon health_bar2 squeezed to shown x 130, height 12.
    Health,
    /// DrawAmmoCount slot: primary_bar / secondary_bar, 54 x 11 x fraction.
    Ammo(usize),
    /// Weapon icon alpha GetWeaponSlotAlpha (0.58 selected with ammo, else 0.4).
    WeaponIcon(usize),
    /// DrawReticle passes 1 / 2 (targeting.md 4): inner (false) / outer (true) ring from the lock.
    Reticle(bool),
    /// Page target_idle, child `inner` (game_global.guic): icon target_main in a 5 x 5 window at (317.5, 125),
    /// Style `? GetReticleStyle` 0x48df90 (window +0x1c = R+0x10: CROSSHAIR_RED when red, else CROSSHAIR_WHITE)
    /// and Alpha `? GetReticleInnerAlpha` 0x48df30 (window +0x6c = R+0x114, the inner fader) [Observed].
    ReticleIdle,
    /// DrawNitroCharge 0x47d220: nitro_bar2, 72 x 4 x the nitro holder H.
    Nitro,
    /// RenderSpeedometer 0x48da80 -> 0x483a40: the vehicle speed as a plain mph integer
    /// (trunc(|v| x 2.2374146), "%d") in style SPEEDOWHITE (Font default 9,7, Outline 1) through the
    /// native text draw 0x602800 (hud-font-popups.md 1): glyph slot, layer 0..3 = the outline copies at
    /// (+-1, +-1), 4 = the main glyph.
    SpeedoGlyph(u8, u8),
    /// One pooled item of a radar item pass (hud-radar-nitro.md 2.6): 0 masked, 1 grey circles,
    /// 2 top, 3 non-masked; the piece rect is the pass window.
    RadarItem(u8, u8),
    /// Hint page text (tf_core::prompts; game_global.guic Button*Hint pages): hint slot, glyph slot, layer
    /// 0 = the drop shadow (CAM-17), 1 = the text.
    HintGlyph(u8, u8, u8),
    /// DrawMissionHealth 0x48d160 `int <panel>`: the bar icon squeezed to window width x the panel fraction
    /// (0x485b40, clamped to 0..1).
    MissionBar(u8),
}

/// Glyph pool per hint page (the longest expanded hint is about 40 characters).
const HINT_POOL: u8 = 48;

/// Pool size per radar pass.
const RADAR_POOL: u8 = 12;

/// Icons the radar items use (names resolved through the layout's Icon blocks; sizes from the exe
/// icon records 0x6b7720..: centre / location_circle 8 x 8, shields 16 x 16).
const RADAR_ICONS: [(&str, f32); 6] = [("radar_centre", 8.0), ("location_circle", 8.0), ("radar_ashield", 16.0), ("radar_dshield", 16.0), ("radar_ashield_clamped", 16.0), ("radar_dshield_clamped", 16.0)];

fn radar_pass(o: &str) -> Option<u8> {
    let o = o.split_whitespace().next().unwrap_or("");
    match o {
        "DrawMaskedRadarItems" => Some(0),
        "DrawGreyCirleRadarItems" => Some(1),
        "DrawTopRadarItems" => Some(2),
        "DrawNonMaskedRadarItems" => Some(3),
        _ => None,
    }
}

/// One radar item this frame: pass, icon, top-left inside the pass window, size, colour.
struct RadarDraw {
    pass: u8,
    icon: &'static str,
    at: Vec2,
    size: f32,
    colour: [f32; 4],
}

#[derive(Component, Clone, Copy)]
pub struct Piece {
    anchor: Anchor,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    kind: Kind,
    /// Icon colour x style colour (0..1 scale), window alpha.
    tint: [f32; 4],
    /// Page shown in vehicle form only (Speedometer, S flag 0x10000000) / always (the ammo panel
    /// shows in both forms, live).
    form: Form,
    textured: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Form {
    Any,
    Vehicle,
    /// A mission energy page: shown while the host feeds its panel (Hud::mission).
    Mission(u8),
}

#[derive(Component)]
pub struct HudRoot;

#[derive(Resource, Default)]
pub struct Hud {
    pub loaded: bool,
    pub error: Option<String>,
    /// DrawPlayerHealth smoothed fraction (initial 1.0) and the hurt stamp.
    pub shown: f32,
    hurt_at: Option<f32>,
    last_applied: u32,
    /// Heal stamp 0x770738 (energon collect) and the last seen count.
    heal_at: Option<f32>,
    last_heals: u32,
    time: f32,
    /// HUD tint (`[0x7131f4]+0x24` [INFERRED: style autobot_blue2]) and the empty-ammo style.
    tint: [f32; 4],
    pub red: [f32; 4],
    /// Style autobot_blue2: the world bar frame colour (hud-radar-nitro.md 3.2).
    pub blue2: [f32; 4],
    /// Reticle styles CROSSHAIR_WHITE / CROSSHAIR_RED (BackgroundColour).
    crosshair: [[f32; 4]; 2],
    pub pieces: usize,
    /// Icons / images the layout names that have no texture in the install (counted, not silent).
    pub missing: Vec<String>,
    pub visible: bool,
    /// Spawned pieces: (window, icon, kind, virtual x, y, w, h, textured).
    pub layout: Vec<String>,
    /// Nitro holder H as last drawn.
    pub nitro: f32,
    /// Radar zoom state, the item icons and this frame's blip counts (player / shields / pinned).
    pub radar: tf_core::radar::Radar,
    radar_icons: BTreeMap<&'static str, (Handle<Image>, Rect, bool)>,
    pub radar_blips: [u32; 3],
    pub radar_range: f32,
    /// Drawn on the gamma HUD layer (CAM-12): raw gamma colours, physical pixels.
    pub gamma: bool,
    /// The HUD font and its atlas.
    font: Option<(tf_formats::fnt::Font, Handle<Image>)>,
    /// Hint page strings (strings_bio.csv ENGLISH) by hint slot, and the text drawn this frame.
    pub hint_text: [String; 5],
    pub hints_drawn: Vec<String>,
    /// Mission energy panels 1 / 2 (0x485b40): fraction per panel, fed by the host (mission scripts natively:
    /// a squad / spawner module's member 0 health, 0x4e5540). `TF_MISSION_PANEL=1` feeds panel 2 from the
    /// nearest live AI actor [LAB].
    pub mission: [Option<f32>; 2],
}

impl Hud {
    pub fn dump(&self) -> serde_json::Value {
        serde_json::json!({"loaded": self.loaded, "error": self.error, "shown": self.shown, "nitro": self.nitro, "radar": {"zoom": self.radar.zoom, "range": self.radar_range, "player": self.radar_blips[0], "shields": self.radar_blips[1], "pinned": self.radar_blips[2]}, "hints": self.hints_drawn, "mission": self.mission, "hint_text": self.hint_text, "pieces": self.pieces, "missing": self.missing, "visible": self.visible, "layout": self.layout})
    }
}

/// `gui\strings_bio.csv` (UTF-16 LE, quoted fields): the ENGLISH column by LABEL (first row wins,
/// labels compared case-insensitively).
fn strings_english(bytes: &[u8]) -> BTreeMap<String, String> {
    let units: Vec<u16> = bytes.chunks_exact(2).map(|c| u16::from_le_bytes([c[0], c[1]])).collect();
    let text = String::from_utf16_lossy(&units);
    let mut out = BTreeMap::new();
    let mut english = None;
    for line in text.trim_start_matches('\u{feff}').lines() {
        let mut fields = Vec::new();
        let mut cur = String::new();
        let mut quoted = false;
        let mut chars = line.chars().peekable();
        while let Some(c) = chars.next() {
            match c {
                '"' if quoted && chars.peek() == Some(&'"') => {
                    cur.push('"');
                    chars.next();
                }
                '"' => quoted = !quoted,
                ',' if !quoted => fields.push(std::mem::take(&mut cur)),
                _ => cur.push(c),
            }
        }
        fields.push(cur);
        match english {
            None => english = fields.iter().position(|f| f.eq_ignore_ascii_case("ENGLISH")),
            Some(col) => {
                if let (Some(label), Some(value)) = (fields.first(), fields.get(col)) {
                    out.entry(label.to_ascii_lowercase()).or_insert_with(|| value.clone());
                }
            }
        }
    }
    out
}

fn byte_colour(c: [f32; 4]) -> [f32; 4] {
    c.map(|v| (v / 128.0).clamp(0.0, 1.0))
}

struct Loader<'a> {
    gui: &'a Gui,
    images: BTreeMap<String, String>,
    icons: BTreeMap<String, guic::Icon>,
    styles: BTreeMap<String, guic::Style>,
    source: &'a tf_source::GameSource,
    device: &'a TextureFormats,
    loaded: BTreeMap<String, Option<(Handle<Image>, (f32, f32))>>,
    /// sRGB-decoded textures (linear UI path) or raw gamma values (the gamma HUD layer, CAM-12).
    srgb: bool,
}

impl Loader<'_> {
    /// `File "gui/gfx/<stem>"` -> `gui\gfx\<stem>_pc.dds`. An undeclared image falls back to the
    /// file named after it: `<name>_hr` when the icon's pixel rectangle fits it, else `<name>`
    /// [INFERRED: hi-res PC coordinates such as target_main 404,3,92,92 only fit gabi1_hr].
    fn image(&mut self, name: &str, extent: Option<(f32, f32)>, assets: &mut Assets<Image>) -> Option<(Handle<Image>, (f32, f32))> {
        let key = name.to_ascii_lowercase();
        let stems: Vec<String> = match self.images.get(&key) {
            Some(stem) => vec![stem.clone()],
            None => vec![format!("gui/gfx/{key}_hr"), format!("gui/gfx/{key}")],
        };
        for stem in stems {
            let Some((handle, size)) = self.file(&stem, assets) else { continue };
            if extent.is_none_or(|(x, y)| x <= size.0 && y <= size.1) {
                return Some((handle, size));
            }
        }
        None
    }

    fn file(&mut self, stem: &str, assets: &mut Assets<Image>) -> Option<(Handle<Image>, (f32, f32))> {
        let key = stem.to_ascii_lowercase();
        if let Some(v) = self.loaded.get(&key) {
            return v.clone();
        }
        let path = format!("{}_pc.dds", stem.replace('/', "\\"));
        let out = self.source.read(&path).ok().and_then(|bytes| {
            let size = (bytes.len() >= 20).then(|| (u32::from_le_bytes(bytes[16..20].try_into().unwrap()) as f32, u32::from_le_bytes(bytes[12..16].try_into().unwrap()) as f32))?;
            let image = Image::from_buffer(
                &bytes,
                ImageType::Extension("dds"),
                self.device.0,
                self.srgb,
                ImageSampler::linear(),
                RenderAssetUsages::all(),
            )
            .ok()?;
            Some((assets.add(image), size))
        });
        self.loaded.insert(key, out.clone());
        out
    }

    /// Icon -> (texture, pixel rect, colour, mirrored); an undeclared icon uses the image of the same name.
    /// NCoords are (u, v, width, height): a negative width mirrors (`1,0,-1,1`, the radar head icons);
    /// u >= 1 wraps as the D3D WRAP address mode samples it (`dials_speedo 1,0.01,1,0.99`, `health1`)
    /// [INFERRED from the data; live: the speedometer dial is drawn whole, unmirrored].
    fn icon(&mut self, name: &str, assets: &mut Assets<Image>, missing: &mut Vec<String>) -> Option<(Handle<Image>, Rect, [f32; 4], bool)> {
        let icon = self.icons.get(&name.to_ascii_lowercase()).cloned().unwrap_or(guic::Icon { image: name.into(), coords: Coords::Normalised([0.0, 0.0, 1.0, 1.0]), colour: [127.0; 4] });
        let extent = match icon.coords {
            Coords::Pixels([x, y, cw, ch]) => Some((x + cw, y + ch)),
            Coords::Normalised(_) => None,
        };
        let Some((handle, (w, h))) = self.image(&icon.image, extent, assets) else {
            missing.push(format!("{name} (image {})", icon.image));
            return None;
        };
        let (r, flip) = match icon.coords {
            Coords::Pixels([x, y, cw, ch]) => (Rect::new(x, y, x + cw, y + ch), false),
            Coords::Normalised([u, v, cw, ch]) => {
                let (u0, u1, flip) = if cw < 0.0 { (u + cw, u, true) } else { (u, u + cw, false) };
                let shift = u0.floor();
                (Rect::new((u0 - shift) * w, v * h, (u1 - shift) * w, (v + ch) * h), flip)
            }
        };
        Some((handle, r, byte_colour(icon.colour), flip))
    }

    fn style(&self, name: Option<&str>) -> [f32; 4] {
        name.filter(|n| !n.starts_with('?'))
            .and_then(|n| self.styles.get(&n.trim().to_ascii_lowercase()))
            .and_then(|s| s.background)
            .map_or([1.0; 4], byte_colour)
    }
}

fn anchor_of(node: &GuiNode) -> Anchor {
    match node.get("Widescreen").map(|s| s.trim().to_ascii_uppercase()) {
        Some(s) if s == "LEFT" => Anchor::Left,
        Some(s) if s == "CENTRE" || s == "CENTER" => Anchor::Centre,
        Some(s) if s == "RIGHT" => Anchor::Right,
        _ => Anchor::Stretch,
    }
}

/// Load the layout once the source is mounted and spawn the HUD pieces.
pub fn spawn(
    mut commands: Commands,
    mut hud: ResMut<Hud>,
    source: Option<Res<Source>>,
    device: Option<Res<TextureFormats>>,
    mut assets: ResMut<Assets<Image>>,
    layer: Res<super::hud_layer::HudLayer>,
) {
    if hud.loaded || hud.error.is_some() {
        return;
    }
    // The gamma HUD layer (CAM-12) needs its camera first.
    let target = match (layer.gamma, layer.camera) {
        (true, None) => return,
        (_, camera) => camera.filter(|_| layer.gamma),
    };
    hud.gamma = layer.gamma;
    let (Some(source), Some(device)) = (source, device) else { return };
    hud.shown = 1.0;
    hud.visible = std::env::var("TF_HUD").map_or(true, |v| v != "0");
    let text = match source.0.read(r"gui\game_global.guic") {
        Ok(b) => b.iter().map(|c| char::from(*c)).collect::<String>(),
        Err(e) => {
            hud.error = Some(format!("game_global.guic: {e:#}"));
            return;
        }
    };
    let gui = match guic::parse(&text) {
        Ok(g) => g,
        Err(e) => {
            hud.error = Some(format!("game_global.guic: {e:#}"));
            return;
        }
    };
    let strings = match source.0.read(r"gui\strings_bio.csv") {
        Ok(b) => strings_english(&b),
        Err(e) => {
            hud.layout.push(format!("strings_bio.csv: {e:#}"));
            BTreeMap::new()
        }
    };
    for hint in tf_core::prompts::Hint::ALL {
        hud.hint_text[hint as usize] = strings.get(&hint.text_key().to_ascii_lowercase()).cloned().unwrap_or_else(|| hint.text_key().to_string());
    }
    let mut l = Loader { images: gui.images(), icons: gui.icons(), styles: gui.styles(), gui: &gui, source: &source.0, device: &device, loaded: BTreeMap::new(), srgb: !layer.gamma };
    // The code-drawn bars (DrawPlayerHealth / DrawAmmoCount / DrawNitroCharge) use the tint global
    // [0x7131f4], which only ever holds [0x7131f8] = style "autobot_blue" (0x48bc10, 0x492cb8; one
    // HUD layout for both campaigns). Live 1600x900: the ammo bar is (80,110,127)/128 x texture alpha.
    hud.tint = l.style(Some("autobot_blue"));
    hud.red = l.style(Some("autobot_red"));
    hud.blue2 = l.style(Some("autobot_blue2"));
    hud.crosshair = [l.style(Some("CROSSHAIR_WHITE")), l.style(Some("CROSSHAIR_RED"))];
    let mut missing = Vec::new();
    let mut pieces: Vec<(Piece, Option<(Handle<Image>, Rect, bool)>, f32)> = Vec::new();
    // The lock reticle (page target_main, OnDrawOverride DrawReticle, CENTRE): passes 1 and 2 draw the
    // reticle_inner / reticle_outer icons from the targeting state (targeting.md 4.2-4.3). The target_idle
    // page's only content is its `inner` window (the small idle ring of the footage), shown with the HUD
    // pages; its alpha is the reticle's inner fader (CAM-16).
    {
        let tex = l.icon("target_main", &mut assets, &mut missing);
        hud.layout.push(format!("target_idle/inner ReticleIdle tex {}", tex.is_some()));
        let textured = tex.is_some();
        pieces.push((Piece { anchor: Anchor::Centre, x: 317.5, y: 125.0, w: 5.0, h: 5.0, kind: Kind::ReticleIdle, tint: [1.0; 4], form: Form::Any, textured }, tex.map(|t| (t.0, t.1, t.3)), 0.4));
    }
    for (outer, icon) in [(false, "reticle_inner"), (true, "reticle_outer")] {
        let tex = l.icon(icon, &mut assets, &mut missing);
        hud.layout.push(format!("target_main/{icon} Reticle({outer}) tex {}", tex.is_some()));
        let textured = tex.is_some();
        pieces.push((Piece { anchor: Anchor::Centre, x: 320.0, y: 128.0, w: 30.0, h: 30.0, kind: Kind::Reticle(outer), tint: [1.0; 4], form: Form::Any, textured }, tex.map(|t| (t.0, t.1, t.3)), 0.27));
    }
    let mut radar_slots: Vec<(Piece, f32)> = Vec::new();
    let mut text_pieces: Vec<(Piece, f32)> = Vec::new();
    for page in ["Player_Health", "ammo_count", "radar", "Speedometer", "EnergonHealth"] {
        let form = match page {
            "Speedometer" => Form::Vehicle,
            // The boss energy page (panel 2); mission scripts open it natively.
            "EnergonHealth" => Form::Mission(2),
            // Live (1600x900, BumbleBee car): the weapons panel stays up in vehicle form, under the
            // speedometer; the former robot-only reading (S flag 0x20) was INFERRED and is wrong.
            _ => Form::Any,
        };
        let Some(root) = l.gui.window(page) else {
            missing.push(format!("window {page}"));
            continue;
        };
        let anchor = anchor_of(root);
        let origin = root.first("Position").map_or(Vec2::ZERO, |p| Vec2::new(p[0], *p.get(1).unwrap_or(&0.0)));
        let mut stack: Vec<(&GuiNode, Vec2, f32)> = root.children.iter().filter(|c| c.kind.eq_ignore_ascii_case("Window") && c.for_pc()).map(|c| (c, origin, 0.3)).collect();
        while let Some((w, base, z)) = stack.pop() {
            let at = base + w.first("Position").map_or(Vec2::ZERO, |p| Vec2::new(p[0], *p.get(1).unwrap_or(&0.0)));
            let z = w.first("ZOrder").map_or(z, |v| v[0]);
            for c in w.children.iter().filter(|c| c.kind.eq_ignore_ascii_case("Window") && c.for_pc()) {
                stack.push((c, at, z));
            }
            let name = w.name().unwrap_or("").to_ascii_lowercase();
            let size = w.first("Size").map(|s| Vec2::new(s[0], *s.get(1).unwrap_or(&s[0])));
            let alpha = w.first("Alpha").map_or(1.0, |a| a[0]);
            let kind = match (name.as_str(), w.get("OnDrawOverride").map(str::trim)) {
                (_, Some(o)) if o.starts_with("DrawPlayerHealth") => Kind::Health,
                // `DrawAmmoCount int <slot>`.
                (_, Some(o)) if o.starts_with("DrawAmmoCount") => Kind::Ammo(usize::from(o.ends_with('1'))),
                ("primary", _) => Kind::WeaponIcon(0),
                ("secondary", _) => Kind::WeaponIcon(1),
                (_, Some(o)) if o.starts_with("DrawNitroCharge") => Kind::Nitro,
                (_, Some(o)) if o.starts_with("DrawMissionHealth") => Kind::MissionBar(if o.ends_with('1') { 1 } else { 2 }),
                (_, Some(o)) if o.starts_with("RenderSpeedometer") => {
                    // The pen is the window's own position (win+0x58 / +0x5c, local to its parent)
                    // under the window's transform, so the local offset counts twice [live 1600x900:
                    // digits at (101, 385.6) virtual for the window at (91, 381) with local (10, 4)].
                    let local = w.first("Position").map_or(Vec2::ZERO, |p| Vec2::new(p[0], *p.get(1).unwrap_or(&0.0)));
                    let pen = at + local;
                    hud.layout.push(format!("{page}/{name} RenderSpeedometer text at {:.1},{:.1}", pen.x, pen.y));
                    text_pieces.push((Piece { anchor, x: pen.x, y: pen.y, w: 0.0, h: 7.0, kind: Kind::SpeedoGlyph(0, 0), tint: [1.0; 4], form, textured: true }, z));
                    continue;
                }
                (_, Some(o)) if radar_pass(o).is_some() => {
                    // Item pass window: a pool of item pieces positioned per frame.
                    let pass = radar_pass(o).unwrap_or(0);
                    let win = size.unwrap_or(Vec2::splat(110.0));
                    hud.layout.push(format!("{page}/{name} radar pass {pass} at {:.1},{:.1} size {:.1}x{:.1}", at.x, at.y, win.x, win.y));
                    for slot in 0..RADAR_POOL {
                        radar_slots.push((Piece { anchor, x: at.x, y: at.y, w: win.x, h: win.y, kind: Kind::RadarItem(pass, slot), tint: [1.0; 4], form, textured: true }, z + 0.001 * f32::from(pass)));
                    }
                    continue;
                }
                (_, Some(o)) => {
                    // Other draw overrides (radar passes, RenderSpeedometer) are not drawn yet.
                    hud.layout.push(format!("{page}/{name} override {o} not drawn"));
                    continue;
                }
                _ => Kind::Static,
            };
            let (icon_name, size) = match kind {
                Kind::Health => ("health_bar2".to_string(), Vec2::new(130.0, 12.0)),
                Kind::Ammo(s) => ([("primary_bar"), ("secondary_bar")][s].to_string(), Vec2::new(54.0, 11.0)),
                Kind::Nitro => ("nitro_bar2".to_string(), Vec2::new(72.0, 4.0)),
                Kind::MissionBar(_) => match (w.get("Icon"), size) {
                    (Some(icon), Some(size)) => (icon.trim().to_string(), size),
                    _ => continue,
                },
                _ => {
                    let (Some(icon), Some(size)) = (w.get("Icon"), size) else { continue };
                    if icon.trim().starts_with('?') {
                        // Script-chosen icon (GetMissionEnergyPanel2Head): no host feed yet.
                        hud.layout.push(format!("{page}/{name} icon {} script-driven, not drawn", icon.trim()));
                        continue;
                    }
                    (icon.trim().to_string(), size)
                }
            };
            let style = l.style(w.get("Style"));
            let tex = l.icon(&icon_name, &mut assets, &mut missing);
            let colour = tex.as_ref().map_or([1.0; 4], |t| t.2);
            let tint = [colour[0] * style[0], colour[1] * style[1], colour[2] * style[2], colour[3] * style[3] * alpha];
            hud.layout.push(format!("{page}/{name} icon {icon_name} {kind:?} at {:.1},{:.1} size {:.1}x{:.1} tex {}", at.x, at.y, size.x, size.y, tex.is_some()));
            let textured = tex.is_some();
            pieces.push((Piece { anchor, x: at.x, y: at.y, w: size.x, h: size.y, kind, tint, form, textured }, tex.map(|t| (t.0, t.1, t.3)), z));
        }
    }
    // Radar item icons; the pool pieces start on the first one and switch per frame.
    for (name, _) in RADAR_ICONS {
        if let Some((h, r, _, flip)) = l.icon(name, &mut assets, &mut missing) {
            hud.radar_icons.insert(name, (h, r, flip));
        }
    }
    let first = hud.radar_icons.get("radar_centre").cloned();
    for (piece, z) in radar_slots {
        pieces.push((piece, first.clone(), z));
    }
    // The HUD font gui\fonts\newtransformerfont_pc.fnt (atlas embedded) for the speedometer digits.
    let font = source.0.read(r"gui\fonts\newtransformerfont_pc.fnt").map_err(|e| format!("{e:#}")).and_then(|b| {
        let f = tf_formats::fnt::parse(&b).map_err(|e| format!("{e:#}"))?;
        let image = Image::from_buffer(&b[f.atlas.clone()], ImageType::Extension("dds"), device.0, !layer.gamma, ImageSampler::linear(), RenderAssetUsages::RENDER_WORLD).map_err(|e| format!("font atlas: {e}"))?;
        Ok((f, assets.add(image)))
    });
    match font {
        Ok((f, atlas)) => {
            hud.layout.push(format!("font newtransformerfont: {} glyphs, {} chars, height {}", f.glyphs.len(), f.map.len(), f.height));
            // Hint pages (ZOrder 0.43): the PROMPTTEXTWHITE text child of each Button*Hint window.
            for hint in tf_core::prompts::Hint::ALL {
                if l.gui.window(hint.page()).is_none() {
                    missing.push(format!("window {}", hint.page()));
                    continue;
                }
                for slot in 0..HINT_POOL {
                    for layer in 0..2u8 {
                        let piece = Piece { anchor: Anchor::Stretch, x: 0.0, y: 0.0, w: 0.0, h: 0.0, kind: Kind::HintGlyph(hint as u8, slot, layer), tint: [1.0; 4], form: Form::Any, textured: true };
                        pieces.push((piece, Some((atlas.clone(), Rect::new(0.0, 0.0, 1.0, 1.0), false)), 0.43 + 0.0001 * f32::from(layer)));
                    }
                }
            }
            for (piece, z) in &text_pieces {
                for slot in 0..4u8 {
                    for layer in 0..5u8 {
                        let mut g = Piece { kind: Kind::SpeedoGlyph(slot, layer), ..*piece };
                        g.textured = true;
                        pieces.push((g, Some((atlas.clone(), Rect::new(0.0, 0.0, 1.0, 1.0), false)), z + 0.0001 * f32::from(layer)));
                    }
                }
            }
            hud.font = Some((f, atlas));
        }
        Err(e) => missing.push(format!("font newtransformerfont: {e}")),
    }
    pieces.sort_by(|a, b| a.2.total_cmp(&b.2));
    hud.pieces = pieces.len();
    let root = commands
        .spawn((
            HudRoot,
            Node { position_type: PositionType::Absolute, left: px(0), top: px(0), width: percent(100), height: percent(100), ..default() },
            if hud.visible { Visibility::Inherited } else { Visibility::Hidden },
            GlobalZIndex(-1),
        ))
        .id();
    if let Some(camera) = target {
        commands.entity(root).insert(UiTargetCamera(camera));
    }
    for (piece, tex, _) in pieces {
        let node = Node { position_type: PositionType::Absolute, ..default() };
        let reticle = matches!(piece.kind, Kind::Reticle(_));
        let mut e = commands.spawn((piece, node));
        if reticle {
            e.insert(UiTransform::default());
        }
        match tex {
            Some((handle, rect, flip_x)) => {
                // The native quad 0x601b30 is the window rectangle with the icon's UV: the texture is
                // stretched, never aspect-fitted (live 1600x900: the ammo bars fill 54 x 11 virtual and
                // the edge lines run to the screen edge; Bevy's Auto mode fitted them).
                e.insert((ImageNode { image: handle, rect: Some(rect), flip_x, image_mode: NodeImageMode::Stretch, ..default() }, Visibility::Inherited));
            }
            None => {
                e.insert(Visibility::Hidden);
            }
        }
        let id = e.id();
        commands.entity(root).add_child(id);
    }
    hud.missing = missing;
    hud.loaded = true;
}

/// Per frame: layout to pixels, health smoothing and flash, ammo fractions, icon alphas.
pub fn update(
    time: Res<Time>,
    mut hud: ResMut<Hud>,
    control: Res<Control>,
    shooting: Res<Shooting>,
    keys: Res<ButtonInput<KeyCode>>,
    windows: Query<&Window>,
    mut roots: Query<&mut Visibility, With<HudRoot>>,
    mut pieces: Query<(&Piece, &mut Node, Option<&mut ImageNode>, Option<&mut UiTransform>, &mut Visibility), Without<HudRoot>>,
    mut lock: ResMut<super::lock::Lock>,
    (cameras, ai, npc): (Query<&Transform, With<super::LabCamera>>, Res<super::actors::AiActors>, Res<super::npc::Npc>),
    (prompt_host, pad): (Res<super::prompts::PromptHost>, Res<super::pad::Pad>),
) {
    let quads = lock.t.reticle.draw();
    if !hud.loaded {
        return;
    }
    if keys.just_pressed(KeyCode::F8) {
        hud.visible = !hud.visible;
        for mut v in &mut roots {
            *v = if hud.visible { Visibility::Inherited } else { Visibility::Hidden };
        }
    }
    let dt = time.delta_secs();
    hud.time += dt;
    // DrawPlayerHealth value 0x4904e0: target = health / ENERGY; shown += (target - shown)(1 - 2^-2dt).
    let target = control.victim.as_ref().map_or(0.0, |v| if v.health > 0.0 && v.energy > 0.0 { v.health / v.energy } else { 0.0 });
    let k = 1.0 - 2f32.powf(-2.0 * dt);
    hud.shown += (target - hud.shown) * k;
    // Hurt stamp: the player's applied damage [INFERRED: the 0x464b65 write on an applied hit].
    if control.damage_stats.applied != hud.last_applied {
        if control.damage_stats.applied > hud.last_applied {
            hud.hurt_at = Some(hud.time);
        }
        hud.last_applied = control.damage_stats.applied;
    }
    let Ok(window) = windows.single() else { return };
    // The gamma layer is an image target (scale factor 1): lay out in physical pixels.
    let (sw, sh) = if hud.gamma { (window.physical_width() as f32, window.physical_height() as f32) } else { (window.width(), window.height()) };
    let gamma = hud.gamma;
    let wide = sw / sh > 4.0 / 3.0 + 1e-3;
    // Text width factor C[0xae8] (0x5fc0e0): 1 / aspect in the widescreen HUD mode, from the option table
    // 4:3 1.3333 / 16:9 1.7778 / 16:10 1.6 / custom [0x2bd9714]; the lab takes the window ratio as the custom
    // value (16:9 -> 0.5625, live-checked; 16:10 -> 0.625). The window anchors keep their fixed 0.75 at every
    // ratio (0x5fb850), as natively.
    let text_aspect = if wide { sh / sw } else { 1.0 };
    let tint = hud.tint;
    if control.heal_stamps != hud.last_heals {
        hud.heal_at = Some(hud.time);
        hud.last_heals = control.heal_stamps;
    }
    // Flash 0x48d017: e = since hurt, h = since heal (stamps reset to -1 s, i.e. long ago); red when
    // e <= 0.5 and e <= h, else white 0x7f7f7f7f when h <= 0.5 and h < e.
    let since = |s: Option<f32>| s.map_or(f32::MAX, |t| hud.time - t);
    let (e, h) = (since(hud.hurt_at), since(hud.heal_at));
    let flash = if e <= 0.5 && e <= h {
        Some((e, [127.0 / 128.0, 0.0, 0.0]))
    } else if h <= 0.5 && h < e {
        Some((h, [127.0 / 128.0; 3]))
    } else {
        None
    };
    let vehicle = control.car.is_some() || control.flight.is_some();
    hud.nitro = control.nitro_meter.held;
    // Radar blips 0x44e610 -> AddBlip, camera-heading-up (hud-radar-nitro.md 2): the player type 0 at
    // the centre (radar_centre + black location_circle), other actors faction shields (forced white),
    // pinned at the rim with the `_clamped` icon beyond R. LAB: the lab's AI actors and NPC count as
    // radar-flagged (`A+0x62c & 3`, set by mission scripts natively).
    let speed = control.car.as_ref().map_or(0.0, |c| c.car.forward_speed.abs());
    let range = hud.radar.tick(vehicle, speed, dt);
    hud.radar_range = range;
    let scale = tf_core::radar::icon_scale(range);
    let (right, forward) = cameras.single().map_or((Vec3::X, Vec3::NEG_Z), |c| {
        let f = (c.rotation * Vec3::NEG_Z).with_y(0.0).normalize_or(Vec3::NEG_Z);
        (Vec3::new(-f.z, 0.0, f.x), f)
    });
    let mut draws: Vec<RadarDraw> = Vec::new();
    let mut counts = [0u32; 3];
    let win = Vec2::splat(110.0);
    let half = Vec2::splat(0.5);
    let mut add = |pass: u8, icon: &'static str, n: Vec2, size: f32, colour: [f32; 4]| {
        let s = size * scale;
        draws.push(RadarDraw { pass, icon, at: tf_core::radar::pixel(n, win, Vec2::splat(s), half), size: s, colour });
    };
    if control.enabled {
        add(2, "radar_centre", Vec2::ZERO, 8.0, [1.0; 4]);
        add(2, "location_circle", Vec2::ZERO, 8.0, [0.0, 0.0, 0.0, 1.0]);
        counts[0] += 1;
    }
    let mut others: Vec<(Vec3, bool)> = ai.actors.iter().filter(|a| a.control.enabled && a.control.victim.as_ref().is_none_or(|v| !v.dead)).map(|a| (a.control.position, a.control.side_decepticon)).collect();
    if npc.victim.as_ref().is_some_and(|v| !v.dead) && npc.mover.is_some() {
        others.push((npc.position, npc.decepticon));
    }
    for (p, dcon) in others {
        let Some(b) = tf_core::radar::place(p - control.position, right, forward, range, true, 1.0) else { continue };
        let (pass, icon) = match (b.clamped, dcon) {
            (false, false) => (2, "radar_ashield"),
            (false, true) => (2, "radar_dshield"),
            (true, false) => (3, "radar_ashield_clamped"),
            (true, true) => (3, "radar_dshield_clamped"),
        };
        add(pass, icon, b.n, 16.0, [1.0, 1.0, 1.0, b.alpha]);
        counts[1] += 1;
        if b.clamped {
            counts[2] += 1;
        }
    }
    hud.radar_blips = counts;
    if std::env::var("TF_MISSION_PANEL").is_ok_and(|v| v != "0") {
        // LAB feed for panel 2: the nearest live AI actor's health / ENERGY.
        hud.mission[1] = ai
            .actors
            .iter()
            .filter(|a| a.control.enabled)
            .filter_map(|a| a.control.victim.as_ref().filter(|v| !v.dead && v.energy > 0.0).map(|v| ((a.control.position - control.position).length(), v.health / v.energy)))
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, f)| f);
    }
    let speed = control.car.as_ref().map(|c| c.car.speed).or(control.flight.as_ref().map(|(_, a)| a.speed));
    // Speedometer text: trunc(|v| x 2.2374146) mph, left-aligned at the pen, centred on its y.
    let speedo_text = speed.map(|v| ((f64::from(v) * f64::from(2.2374146f32)) as i64).to_string());
    // Hint pages: the token pass 0x5f4360 names each [[token]] from the device driving port 0, then the
    // centred PROMPTTEXTWHITE line (font 16 x 14) in the text child (200, 240, 240 x 100).
    let hint_lines: Vec<Option<(Vec<tf_formats::fnt::Quad>, f32)>> = tf_core::prompts::Hint::ALL
        .iter()
        .map(|h| {
            let alpha = prompt_host.prompts.pages[*h as usize].alpha();
            let f = &hud.font.as_ref()?.0;
            if alpha <= 0.0 {
                return None;
            }
            let text = tf_core::prompts::expand(&hud.hint_text[*h as usize], |t| tf_core::prompts::token_bit(t).and_then(|b| pad.button_name(b)));
            let [x, y, w, hgt] = tf_core::prompts::PAGE_TEXT_RECT;
            let [fw, fh] = tf_core::prompts::PAGE_FONT;
            let size = [fw * text_aspect, fh];
            let (_, width) = f.layout(&text, 0.0, 0.0, size, 2.0);
            // Align CENTRE (0x40 -> 0): pen at the window centre less half the width, vertically centred on
            // the window [INFERRED: the window's text pen is its centre].
            let (quads, _) = f.layout(&text, x + w / 2.0 - width / 2.0, y + hgt / 2.0, size, 2.0);
            Some((quads, alpha))
        })
        .collect();
    hud.hints_drawn = tf_core::prompts::Hint::ALL
        .iter()
        .zip(&hint_lines)
        .filter_map(|(h, l)| l.as_ref().map(|(_, a)| format!("{h:?} {:.2}: {}", a, tf_core::prompts::expand(&hud.hint_text[*h as usize], |t| tf_core::prompts::token_bit(t).and_then(|b| pad.button_name(b))))))
        .collect();
    for (p, mut node, image, transform, mut visibility) in &mut pieces {
        if let Kind::SpeedoGlyph(slot, layer) = p.kind {
            let quad = match (&hud.font, &speedo_text) {
                // Text draw 0x602800: sw = W/16 x C[0xae8], the widescreen aspect factor 1/aspect
                // (16:9 -> 0.5625, 0x5fc0e0) on top of the window's anchor scale [live: '9' 8 px wide].
                (Some((f, _)), Some(t)) if vehicle => f.layout(t, p.x, p.y, [9.0 * text_aspect, 7.0], 2.0).0.get(usize::from(slot)).copied(),
                _ => None,
            };
            let want = if quad.is_some() { Visibility::Inherited } else { Visibility::Hidden };
            if *visibility != want {
                *visibility = want;
            }
            let (Some(q), Some(mut img)) = (quad, image) else { continue };
            let (sx, ox) = match (wide, p.anchor) {
                (true, Anchor::Left) => (0.75 / 640.0, 0.0),
                (true, Anchor::Centre) => (0.75 / 640.0, 0.125),
                (true, Anchor::Right) => (0.75 / 640.0, 0.25),
                _ => (1.0 / 640.0, 0.0),
            };
            // Outline 1.0: four black copies at (+-1, +-1) under the text, alpha 128 (a / 128)^4.
            let (dx, dy) = match layer {
                0 => (1.0, 1.0),
                1 => (1.0, -1.0),
                2 => (-1.0, 1.0),
                3 => (-1.0, -1.0),
                _ => (0.0, 0.0),
            };
            node.left = px((ox + (q.x + dx) * sx) * sw);
            node.top = px((q.y + dy) / 480.0 * sh);
            node.width = px(q.w * sx * sw);
            node.height = px(q.h / 480.0 * sh);
            img.rect = Some(Rect::new(q.rect[0], q.rect[1], q.rect[2], q.rect[3]));
            img.color = if layer < 4 { Color::BLACK } else { Color::WHITE };
            continue;
        }
        if let Kind::HintGlyph(hint, slot, layer) = p.kind {
            let quad = hint_lines.get(usize::from(hint)).and_then(|l| l.as_ref()).and_then(|(q, a)| q.get(usize::from(slot)).map(|q| (*q, *a)));
            let want = if quad.is_some() && hud.visible { Visibility::Inherited } else { Visibility::Hidden };
            if *visibility != want {
                *visibility = want;
            }
            let (Some((q, alpha)), Some(mut img)) = (quad, image) else { continue };
            let sx = 1.0 / 640.0;
            // Drop shadow 0x602d0c: one copy DropShadow px left and down, DropShadowColour (0,0,0,128), alpha
            // trunc(128 (a/128)^4) of the text alpha.
            let d = tf_core::prompts::PAGE_DROP_SHADOW;
            let (dx, dy) = if layer == 0 { (-d, d) } else { (0.0, 0.0) };
            node.left = px((q.x + dx) * sx * sw);
            node.top = px((q.y + dy) / 480.0 * sh);
            node.width = px(q.w * sx * sw);
            node.height = px(q.h / 480.0 * sh);
            img.rect = Some(Rect::new(q.rect[0], q.rect[1], q.rect[2], q.rect[3]));
            let c = if layer == 0 { [0.0, 0.0, 0.0, alpha.powi(4)] } else { [1.0, 1.0, 1.0, alpha] };
            img.color = super::hud_layer::colour(gamma, c);
            continue;
        }
        if let Kind::RadarItem(pass, slot) = p.kind {
            let (sx, ox) = if wide { (0.75 / 640.0, 0.25) } else { (1.0 / 640.0, 0.0) };
            let item = draws.iter().filter(|d| d.pass == pass).nth(usize::from(slot));
            let texture = item.and_then(|d| hud.radar_icons.get(d.icon).map(|t| (d, t.clone())));
            let want = if texture.is_some() { Visibility::Inherited } else { Visibility::Hidden };
            if *visibility != want {
                *visibility = want;
            }
            if let (Some((d, (handle, rect, flip_x))), Some(mut img)) = (texture, image) {
                let (x, y) = (p.x + d.at.x, p.y + d.at.y);
                node.left = px((ox + x * sx) * sw);
                node.top = px(y / 480.0 * sh);
                node.width = px(d.size * sx * sw);
                node.height = px(d.size / 480.0 * sh);
                if img.image != handle {
                    img.image = handle;
                }
                img.rect = Some(rect);
                img.flip_x = flip_x;
                img.color = super::hud_layer::colour(gamma, d.colour);
            }
            continue;
        }
        let shown = p.textured
            && match p.form {
                Form::Any => true,
                Form::Vehicle => vehicle,
                Form::Mission(panel) => hud.mission[usize::from(panel.clamp(1, 2) - 1)].is_some(),
            };
        let want = if shown { Visibility::Inherited } else { Visibility::Hidden };
        if *visibility != want {
            *visibility = want;
        }
        let (sx, ox) = match (wide, p.anchor) {
            (false, _) | (true, Anchor::Stretch) => (1.0 / 640.0, 0.0),
            (true, Anchor::Left) => (0.75 / 640.0, 0.0),
            (true, Anchor::Centre) => (0.75 / 640.0, 0.125),
            (true, Anchor::Right) => (0.75 / 640.0, 0.25),
        };
        let mut w = p.w;
        let mut colour = p.tint;
        match p.kind {
            Kind::Health => {
                w = p.w * hud.shown.clamp(0.0, 1.0);
                let mut base = tint;
                if let Some((e, to)) = flash {
                    // Red 0x7f00007f / white 0x7f7f7f7f flash fading over 0.5 s (RGB lerp, alpha kept).
                    let t = 1.0 - e / 0.5;
                    for i in 0..3 {
                        base[i] += (to[i] - base[i]) * t;
                    }
                }
                colour = base;
            }
            Kind::Ammo(slot) => {
                let f = shooting.weapons.get(slot).map_or(0.0, |r| {
                    if r.ammo > 0 {
                        f32::from(r.ammo) / f32::from(r.clip.max(1))
                    } else if r.fast_reload_time > 0.0 {
                        ((r.reload_time - r.slow_timer) / r.fast_reload_time).clamp(0.0, 1.0)
                    } else {
                        0.0
                    }
                });
                w = p.w * f;
                let empty = shooting.weapons.get(slot).is_none_or(|r| r.ammo == 0);
                colour = if empty { hud.red } else { tint };
            }
            Kind::WeaponIcon(slot) => {
                // 0x47f130: 0.58 when this slot's record has ammo and A+0x588 (the strafe's last
                // active slot, 5 = none at spawn) is this slot; else 0.4.
                let ammo = shooting.weapons.get(slot).is_some_and(|r| r.ammo > 0);
                colour[3] = if ammo && usize::from(control.weapon_slot) == slot { 0.58 } else { 0.4 };
            }
            Kind::Reticle(outer) => {
                // Centre / size in the virtual space, rotation in degrees, rgb and alpha on 0..128.
                let q = quads[usize::from(outer)];
                let (cx, cy, size) = (q.centre.x, q.centre.y, q.size);
                node.left = px((ox + (cx - size / 2.0) * sx) * sw);
                node.top = px((cy - size / 2.0) / 480.0 * sh);
                node.width = px(size * sx * sw);
                node.height = px(size / 480.0 * sh);
                if let Some(mut t) = transform {
                    t.rotation = Rot2::degrees(q.rotation);
                }
                if let Some(mut img) = image {
                    img.color = super::hud_layer::colour(gamma, [f32::from(q.rgb[0]) / 128.0, f32::from(q.rgb[1]) / 128.0, f32::from(q.rgb[2]) / 128.0, f32::from(q.alpha) / 128.0]);
                }
                continue;
            }
            Kind::Nitro => {
                w = p.w * control.nitro_meter.held.clamp(0.0, 1.0);
                colour = tint;
            }
            Kind::MissionBar(panel) => {
                // Colour = the panel style colour [INFERRED: the window's own style, autobot_blue].
                w = p.w * hud.mission[usize::from(panel.clamp(1, 2) - 1)].unwrap_or(0.0).clamp(0.0, 1.0);
            }
            Kind::ReticleIdle => {
                let r = &lock.t.reticle;
                colour = hud.crosshair[usize::from(r.red)];
                colour[3] *= r.alpha_inner.clamp(0.0, 1.0);
            }
            Kind::Static | Kind::RadarItem(..) | Kind::SpeedoGlyph(..) | Kind::HintGlyph(..) => {}
        }
        node.left = px((ox + p.x * sx) * sw);
        node.top = px(p.y / 480.0 * sh);
        node.width = px(w.max(0.0) * sx * sw);
        node.height = px(p.h / 480.0 * sh);
        if let Some(mut img) = image {
            img.color = super::hud_layer::colour(gamma, colour);
        }
    }
}
