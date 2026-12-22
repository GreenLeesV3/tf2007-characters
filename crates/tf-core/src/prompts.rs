//! Tutorial prompts: the five hint pages, the world markers that open them, the "learned" flags, the
//! `[[token]]` button-name pass, and the HUD world bars (research notes hud.md §3.8, our own words).
//!
//! The game keeps one prompt system (global 0x76145c): five hint pages (Nitro, Block, Target, Throw,
//! Pickup), a mode mask set by mission scripts, a pool of world markers, and a "one hint per tick" flag
//! (0x7623b8) that its tick (0x51a870) clears. Learned flags live in the global word 0x77074c (bits 18
//! target, 19 nitro, 20 block); once set, that hint never comes back [persistence across loads INFERRED:
//! kept per session here].
use glam::Vec3;
use serde::Serialize;

/// The five hint pages, in the system's slot order (+0x4c..+0x5c).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum Hint {
    Nitro = 0,
    Block = 1,
    Target = 2,
    Throw = 3,
    Pickup = 4,
}

impl Hint {
    pub const ALL: [Hint; 5] = [Hint::Nitro, Hint::Block, Hint::Target, Hint::Throw, Hint::Pickup];

    /// Text key of the page's text child (game_global.guic, strings_bio.csv).
    pub fn text_key(self) -> &'static str {
        match self {
            Hint::Nitro => "Nitro",
            Hint::Block => "Block",
            Hint::Target => "lock",
            Hint::Throw => "Throw",
            Hint::Pickup => "Pickup",
        }
    }

    /// Page window name in game_global.guic.
    pub fn page(self) -> &'static str {
        match self {
            Hint::Nitro => "ButtonNitroHint",
            Hint::Block => "ButtonBlockHint",
            Hint::Target => "ButtonTargetHint",
            Hint::Throw => "ButtonThrowHint",
            Hint::Pickup => "ButtonPickupHint",
        }
    }
}

/// Learned bits of the global word 0x77074c.
pub mod learned {
    pub const TARGET: u32 = 1 << 18;
    pub const NITRO: u32 = 1 << 19;
    pub const BLOCK: u32 = 1 << 20;
}

/// Hint page layout (game_global.guic): a 640x480 window, the text child at (200, 240) size 240x100,
/// style PROMPTTEXTWHITE (font 16x14, colour 128 grey, drop shadow 2 px at alpha 128), centred.
pub const PAGE_TEXT_RECT: [f32; 4] = [200.0, 240.0, 240.0, 100.0];
pub const PAGE_FONT: [f32; 2] = [16.0, 14.0];
pub const PAGE_DROP_SHADOW: f32 = 2.0;
/// Window `Timeout 0.1`, `Animation DECELERATE 0.2`, `Alpha 1 0.0 0.0` (open 1, entering from 0, leaving to 0).
pub const PAGE_TIMEOUT: f32 = 0.1;
pub const PAGE_ANIMATION: f32 = 0.2;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum PageState {
    Closed,
    Entering,
    Open,
    Leaving,
}

/// One hint page window. It stays open only while something re-opens it each tick: after `PAGE_TIMEOUT`
/// without an open it leaves. Enter / leave run `PAGE_ANIMATION` seconds on a decelerating curve
/// [curve shape INFERRED: 1 - (1 - t)^2].
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Page {
    pub state: PageState,
    pub t: f32,
    pub since_open: f32,
}

impl Default for Page {
    fn default() -> Self {
        Self { state: PageState::Closed, t: 0.0, since_open: 0.0 }
    }
}

fn decelerate(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    1.0 - (1.0 - t) * (1.0 - t)
}

impl Page {
    /// vtable +0x28 (1).
    pub fn open(&mut self) {
        self.since_open = 0.0;
        match self.state {
            PageState::Closed => {
                self.state = PageState::Entering;
                self.t = 0.0;
            }
            PageState::Leaving => {
                // Turn around from the current alpha [INFERRED].
                let a = self.alpha();
                self.state = PageState::Entering;
                self.t = (1.0 - (1.0 - a).max(0.0).sqrt()) * PAGE_ANIMATION;
            }
            _ => {}
        }
    }

    /// vtable +0x2c (0).
    pub fn close(&mut self) {
        if matches!(self.state, PageState::Entering | PageState::Open) {
            let a = self.alpha();
            self.state = PageState::Leaving;
            self.t = PAGE_ANIMATION * (1.0 - a.clamp(0.0, 1.0).sqrt());
        }
    }

    pub fn tick(&mut self, dt: f32) {
        self.since_open += dt;
        match self.state {
            PageState::Closed => {}
            PageState::Entering => {
                self.t += dt;
                if self.t >= PAGE_ANIMATION {
                    self.state = PageState::Open;
                    self.t = 0.0;
                }
            }
            PageState::Open => {}
            PageState::Leaving => {
                self.t += dt;
                if self.t >= PAGE_ANIMATION {
                    self.state = PageState::Closed;
                    self.t = 0.0;
                }
            }
        }
        if matches!(self.state, PageState::Entering | PageState::Open) && self.since_open > PAGE_TIMEOUT {
            self.close();
        }
    }

    pub fn alpha(&self) -> f32 {
        match self.state {
            PageState::Closed => 0.0,
            PageState::Entering => decelerate(self.t / PAGE_ANIMATION),
            PageState::Open => 1.0,
            PageState::Leaving => 1.0 - decelerate(self.t / PAGE_ANIMATION),
        }
    }
}

/// World marker kinds (0x50-byte records): 1 pickup icon, 2 target (opens the Target hint), 3 nitro.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum MarkerKind {
    Pickup = 1,
    Target = 2,
    Nitro = 3,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Marker {
    pub kind: MarkerKind,
    pub pos: Vec3,
    pub key: u64,
    pub age: f32,
    pub alpha: f32,
    pub active: bool,
}

/// Marker ease rate (factor 1 - 2^(-k dt), [0x718648] = 8).
pub const MARKER_EASE: f32 = 8.0;
/// A marker not refreshed for this long goes inactive.
pub const MARKER_LIFETIME: f32 = 0.3;
/// Age the pickup marker jumps to when the player carries its object (fades out from there).
pub const PICKUP_CARRY_AGE: f32 = 0.075;
/// The target hint is learned after this long latched on one target.
pub const TARGET_LEARN_HOLD: f32 = 0.5;

impl Marker {
    /// 0x513090.
    pub fn tick(&mut self, dt: f32) {
        let f = 1.0 - (-MARKER_EASE * dt).exp2();
        if self.age == 0.0 {
            self.alpha = (self.alpha + (1.0 - self.alpha) * f).clamp(0.01, 1.0);
        } else {
            self.alpha -= self.alpha * f;
            if self.alpha < 0.01 {
                self.active = false;
            }
        }
        if self.age > MARKER_LIFETIME {
            self.active = false;
        }
        self.age += dt;
    }
}

/// A lock-on sample for the target hint (the player's lock record A+0x548).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LockSample {
    pub key: u64,
    /// Target position (the marker sits 1 m above it).
    pub pos: Vec3,
    /// Record still names a live target (+0x18 == **(+8)).
    pub valid: bool,
}

/// The per-frame pickup target (0x7707d0, valid for the current frame only).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PickupSample {
    pub key: u64,
    /// Icon position: object origin + bounds height x scale + 1 m up.
    pub pos: Vec3,
    /// The object class test (types 4 / 8 / 0x10 / 0x20 with their conditions).
    pub qualifies: bool,
}

/// What the prompt system reads from the game each tick.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PromptInput {
    pub player: bool,
    /// Prompt drawing suppressed (HUD off 0x713658, cutscene / pause globals; draw 0x518b80).
    pub suppressed: bool,
    /// Player in vehicle form (+0x628 bit 18).
    pub vehicle: bool,
    /// Ground vehicle (vehicle and not the air test 0x42ae10).
    pub ground_vehicle: bool,
    /// The nitro button mask held this frame (+0x680 against the pad word).
    pub nitro_pressed: bool,
    /// 0x485900() == 1 [INFERRED: the normal gameplay HUD mode].
    pub hud_normal: bool,
    pub lock: Option<LockSample>,
    /// The lock is latched on its target (0x7134f0).
    pub latched: bool,
    pub pickup: Option<PickupSample>,
    /// Key of the carried object (A+0x520), if any.
    pub carrying: Option<u64>,
    /// Some actor's sonic boom is charging (special tick B sub 4).
    pub sonic_charging: bool,
    /// Player in block (0xc) or counter (0xd).
    pub player_blocking: bool,
}

/// The prompt system.
#[derive(Debug, Clone, PartialEq)]
pub struct Prompts {
    /// +0x60 mode mask, set by mission scripts (bit 2: pickup / throw lessons, bit 4: block lesson).
    pub mode: u32,
    /// Global 0x77074c (only the learned bits are used here).
    pub learned: u32,
    /// 0x7623b8: a hint was opened this tick.
    pub shown: bool,
    pub markers: Vec<Marker>,
    pub pages: [Page; 5],
    /// Target hint state: +0x40 pending lock, +0x44 last learned target, +0x48 latched time.
    pub target_pending: u64,
    pub target_learned: u64,
    pub target_hold: f32,
    /// Pickup state: +0x38 pickups made, +0x3c last candidate.
    pub pickups: u32,
    pub pickup_last: u64,
    /// Hints opened over the session, by slot (for the state dump).
    pub opened: [u32; 5],
}

impl Default for Prompts {
    fn default() -> Self {
        Self {
            mode: 0,
            learned: 0,
            shown: false,
            markers: Vec::new(),
            pages: [Page::default(); 5],
            target_pending: 0,
            target_learned: 0,
            target_hold: 0.0,
            pickups: 0,
            pickup_last: 0,
            opened: [0; 5],
        }
    }
}

impl Prompts {
    fn marker(&mut self, kind: MarkerKind, key: u64) -> Option<&mut Marker> {
        self.markers.iter_mut().find(|m| m.active && m.kind == kind && m.key == key)
    }

    fn count(&self, kind: MarkerKind) -> usize {
        self.markers.iter().filter(|m| m.active && m.kind == kind).count()
    }

    fn create(&mut self, kind: MarkerKind, pos: Vec3, key: u64) {
        self.markers.push(Marker { kind, pos, key, age: 0.0, alpha: 0.0, active: true });
    }

    fn open_page(&mut self, hint: Hint) {
        self.pages[hint as usize].open();
        self.opened[hint as usize] += 1;
        self.shown = true;
    }

    /// 0x513480: open hint `n` unless the mode mask forbids it or a hint already opened this tick.
    /// Mode 0 allows all; bit 2 allows only Throw / Pickup; else bit 4 allows only Block.
    pub fn show(&mut self, hint: Hint) {
        let blocked = match self.mode {
            0 => false,
            m if m & 2 != 0 => !matches!(hint, Hint::Throw | Hint::Pickup),
            m if m & 4 != 0 => hint != Hint::Block,
            _ => true,
        };
        if !blocked && !self.shown {
            self.open_page(hint);
        }
    }

    /// Actor phase: the block lesson from a charging sonic boom (special tick B sub 4).
    fn actor_phase(&mut self, i: &PromptInput) {
        if i.player && i.sonic_charging && self.learned & learned::BLOCK == 0 && !i.vehicle {
            self.show(Hint::Block);
        }
        if i.player && i.player_blocking && i.sonic_charging {
            self.learned |= learned::BLOCK;
        }
    }

    /// Draw phase 0x518b80: target / nitro markers open their hint; when suppressed they close it.
    fn draw_phase(&mut self, i: &PromptInput) {
        let suppressed = !i.player || i.suppressed;
        for k in 0..self.markers.len() {
            let m = self.markers[k];
            if !m.active {
                continue;
            }
            let hint = match m.kind {
                MarkerKind::Target => Hint::Target,
                MarkerKind::Nitro => Hint::Nitro,
                MarkerKind::Pickup => continue,
            };
            if suppressed {
                self.pages[hint as usize].close();
            } else if m.age == 0.0 && !self.shown && self.mode == 0 {
                self.open_page(hint);
            }
        }
    }

    /// Pickup marker 0x518fa0.
    fn pickup(&mut self, i: &PromptInput) {
        if let Some(p) = i.pickup {
            let carry = i.carrying.unwrap_or(0);
            let last = self.pickup_last;
            match self.marker(MarkerKind::Pickup, p.key) {
                Some(m) if carry != 0 && carry == last => m.age = PICKUP_CARRY_AGE,
                Some(m) => {
                    m.pos = p.pos;
                    m.age = 0.0;
                }
                None => {
                    if self.count(MarkerKind::Pickup) < 1 && p.qualifies {
                        self.create(MarkerKind::Pickup, p.pos, p.key);
                    }
                }
            }
        }
        if let Some(carry) = i.carrying.filter(|&c| c != 0 && c == self.pickup_last) {
            let _ = carry;
            self.pickups += 1;
            self.pickup_last = 0;
        }
        if let Some(p) = i.pickup {
            self.pickup_last = p.key;
        }
    }

    /// Target marker 0x5191b0.
    fn target(&mut self, i: &PromptInput, dt: f32) {
        let lock = i.lock.filter(|l| l.key != 0);
        if let Some(l) = lock
            && self.learned & learned::TARGET == 0
            && !i.vehicle
            && self.target_hold < TARGET_LEARN_HOLD
            && l.valid
            && i.hud_normal
            && l.key != self.target_learned
        {
            let pos = l.pos + Vec3::Y;
            match self.marker(MarkerKind::Target, l.key) {
                Some(m) => {
                    m.pos = pos;
                    m.age = 0.0;
                }
                None => {
                    if self.count(MarkerKind::Target) < 1 && !i.latched {
                        self.create(MarkerKind::Target, pos, l.key);
                    }
                }
            }
        }
        let mut keep_hold = false;
        if let Some(l) = lock
            && l.key == self.target_pending
            && i.latched
        {
            if self.target_hold < TARGET_LEARN_HOLD {
                self.target_hold += dt;
                keep_hold = true;
            } else {
                self.learned |= learned::TARGET;
                self.target_learned = self.target_pending;
                self.target_pending = 0;
            }
        }
        if !keep_hold {
            self.target_hold = 0.0;
        }
        match lock {
            None => {
                self.target_learned = 0;
                self.target_hold = 0.0;
            }
            Some(l) if !i.latched => self.target_pending = l.key,
            _ => {}
        }
    }

    /// Nitro marker 0x519350 (the marker has no world position; it only drives the hint).
    fn nitro(&mut self, i: &PromptInput) {
        if !i.player {
            return;
        }
        if self.learned & learned::NITRO == 0 && i.ground_vehicle {
            match self.marker(MarkerKind::Nitro, 3) {
                Some(m) => m.age = 0.0,
                None => {
                    if self.count(MarkerKind::Nitro) < 1 {
                        self.create(MarkerKind::Nitro, Vec3::ZERO, 3);
                    }
                }
            }
        }
        if i.ground_vehicle && i.nitro_pressed {
            self.learned |= learned::NITRO;
        }
    }

    /// One frame: actor phase, draw phase, then the system tick 0x51a870 (markers, pickup, target,
    /// nitro, free inactive, clear the flag) and the page windows [phase order INFERRED].
    pub fn tick(&mut self, i: &PromptInput, dt: f32) {
        self.actor_phase(i);
        self.draw_phase(i);
        for m in &mut self.markers {
            m.tick(dt);
        }
        self.pickup(i);
        self.target(i, dt);
        self.nitro(i);
        self.markers.retain(|m| m.active);
        self.shown = false;
        for p in &mut self.pages {
            p.tick(dt);
        }
    }

    /// The pickup icon to draw (kind 1 marker, alpha > 0, not suppressed).
    pub fn pickup_icon(&self) -> Option<(Vec3, f32)> {
        self.markers.iter().find(|m| m.active && m.kind == MarkerKind::Pickup && m.alpha > 0.0).map(|m| (m.pos, m.alpha))
    }
}

/// World pickup icon (0x518b80 kind 1 -> 0x4777d0): the backdrop at alpha x 0.7, then the button: BUTTON_360_B
/// with a pad (device 0..3), BUTTON_PC_PICKUP otherwise. Both are `stuff\things` scene objects, drawn camera
/// facing with size arguments 0.5 / 0.02.
pub const ICON_BACKDROP: &str = "BUTTON_backDrop";
pub const ICON_PAD: &str = "BUTTON_360_B";
pub const ICON_KEYBOARD: &str = "BUTTON_PC_PICKUP";
pub const ICON_SIZE: f32 = 0.5;
pub const ICON_BACKDROP_ALPHA: f32 = 0.7;

// ---------------------------------------------------------------------------------------------------
// Button names (token pass 0x5f4360 -> 0x5ea260 -> 0x5e8dd0)

/// NU pad bits (tf-testbed pad.rs `bit`), repeated here so the core stays engine-free.
pub mod nu {
    pub const L2: u16 = 0x0001;
    pub const R2: u16 = 0x0002;
    pub const L1: u16 = 0x0004;
    pub const R1: u16 = 0x0008;
    pub const RUP: u16 = 0x0010;
    pub const RRIGHT: u16 = 0x0020;
    pub const RDOWN: u16 = 0x0040;
    pub const RLEFT: u16 = 0x0080;
    pub const SELECT: u16 = 0x0100;
    pub const START: u16 = 0x0800;
    pub const LUP: u16 = 0x1000;
    pub const LRIGHT: u16 = 0x2000;
    pub const LDOWN: u16 = 0x4000;
    pub const LLEFT: u16 = 0x8000;
}

/// `[[token]]` -> pad bit: action tokens resolve to a pad button name first (fire -> cross, target / nitro
/// -> l1, block -> l2, pickup / throw / circle -> circle, accept -> cross, back -> triangle), then the button
/// name to its binding index (the NU bit here).
pub fn token_bit(token: &str) -> Option<u16> {
    let button = match token.to_ascii_lowercase().as_str() {
        "fire" | "accept" => "cross",
        "target" | "nitro" => "l1",
        "block" => "l2",
        "pickup" | "throw" => "circle",
        "back" => "triangle",
        other => return button_bit(other),
    };
    button_bit(button)
}

fn button_bit(name: &str) -> Option<u16> {
    Some(match name {
        "cross" => nu::RDOWN,
        "circle" => nu::RRIGHT,
        "square" => nu::RLEFT,
        "triangle" => nu::RUP,
        "l1" => nu::L1,
        "r1" => nu::R1,
        "l2" => nu::L2,
        "r2" => nu::R2,
        "select" => nu::SELECT,
        "start" => nu::START,
        "padup" => nu::LUP,
        "paddown" => nu::LDOWN,
        "padleft" => nu::LLEFT,
        "padright" => nu::LRIGHT,
        _ => return None,
    })
}

/// Replaces every `[[token]]` with `name(token)`; tokens it cannot name are kept as written.
pub fn expand(text: &str, mut name: impl FnMut(&str) -> Option<String>) -> String {
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(a) = rest.find("[[") {
        out.push_str(&rest[..a]);
        let after = &rest[a + 2..];
        let Some(b) = after.find("]]") else {
            out.push_str(&rest[a..]);
            return out;
        };
        let token = &after[..b];
        match name(token) {
            Some(s) => out.push_str(&s),
            None => out.push_str(&rest[a..a + 2 + b + 2]),
        }
        rest = &after[b + 2..];
    }
    out.push_str(rest);
    out
}

/// Pad button glyphs of the HUD font (newtransformerfont: U+0531.. hold the 360 button pictures), by the
/// pad name callback's index (0x5e8d30, table 0x6ed568): 0 A, 1 B, 2 X, 3 Y, 4 LB, 5 RB, 6 Back, 7 Start,
/// 10 RT, 11 LT; 8 / 9 (stick clicks) have none.
pub fn pad_glyph(index: u8) -> Option<char> {
    let cp = match index {
        0..=5 => 0x531 + u32::from(index),
        6 => 0x53d,
        7 => 0x53e,
        10 => 0x538,
        11 => 0x537,
        _ => return None,
    };
    char::from_u32(cp)
}

/// Pad trigger glyph for an analogue binding on axis `axis`: the axis index doubles (plus the direction),
/// 0xd / 0xe use callback index 11 (LT) and 0xc / 0xf index 10 (RT). With the 360 record's L2 = axis 6 and
/// R2 = axis 7 (positive), L2 -> LT and R2 -> RT.
pub fn trigger_glyph(axis: u8, positive: bool) -> Option<char> {
    let i = u32::from(axis) * 2 + u32::from(positive);
    match i {
        0xd | 0xe => pad_glyph(11),
        0xc | 0xf => pad_glyph(10),
        _ => None,
    }
}

/// English key names (table 0x6ee848, indexed by DirectInput scan code).
pub fn key_name(dik: u8) -> Option<&'static str> {
    const DIGITS: [&str; 10] = ["1", "2", "3", "4", "5", "6", "7", "8", "9", "0"];
    const QROW: [&str; 10] = ["Q", "W", "E", "R", "T", "Y", "U", "I", "O", "P"];
    const AROW: [&str; 9] = ["A", "S", "D", "F", "G", "H", "J", "K", "L"];
    const ZROW: [&str; 7] = ["Z", "X", "C", "V", "B", "N", "M"];
    const FKEYS: [&str; 10] = ["F1", "F2", "F3", "F4", "F5", "F6", "F7", "F8", "F9", "F10"];
    const NUMPAD: [&str; 13] =
        ["NUM 7", "NUM 8", "NUM 9", "NUM MINUS", "NUM 4", "NUM 5", "NUM 6", "NUM ADD", "NUM 1", "NUM 2", "NUM 3", "NUM 0", "NUM POINT"];
    Some(match dik {
        0x01 => "ESC",
        0x02..=0x0b => DIGITS[usize::from(dik - 0x02)],
        0x0c => "MINUS",
        0x0d => "EQUALS",
        0x0e => "BACKSPACE",
        0x0f => "TAB",
        0x10..=0x19 => QROW[usize::from(dik - 0x10)],
        0x1a => "LBRACKET",
        0x1b => "RBRACKET",
        0x1c => "ENTER",
        0x1d => "L CTRL",
        0x1e..=0x26 => AROW[usize::from(dik - 0x1e)],
        0x27 => "SEMICOLON",
        0x28 => "APOSTROPHE",
        0x29 => "GRAVE",
        0x2a => "L SHIFT",
        0x2b => "BACKSLASH",
        0x2c..=0x32 => ZROW[usize::from(dik - 0x2c)],
        0x33 => "COMMA",
        0x34 => "STOP",
        0x35 => "FORE SLASH",
        0x36 => "R SHIFT",
        0x37 => "MULT",
        0x38 => "L ALT",
        0x39 => "SPACE",
        0x3a => "CAPSLOCK",
        0x3b..=0x44 => FKEYS[usize::from(dik - 0x3b)],
        0x45 => "NUMLOCK",
        0x46 => "SCROLL LOCK",
        0x47..=0x53 => NUMPAD[usize::from(dik - 0x47)],
        0x56 => "OEM_102",
        0x57 => "F11",
        0x58 => "F12",
        0x64 => "F13",
        0x65 => "F14",
        0x66 => "F15",
        0x70 => "KANA",
        0x73 => "ABNT_C1",
        0x79 => "CONVERT",
        0x7b => "NOCONVERT",
        0x7d => "YEN",
        0x7e => "ABNT_C2",
        0x8d => "NUM EQUAL",
        0x90 => "PREVTRACK",
        0x91 => "AT",
        0x92 => "COLON",
        0x93 => "UNDERLINE",
        0x94 => "KANJI",
        0x95 => "STOP",
        0x96 => "AX",
        0x97 => "UNLABELED",
        0x99 => "NEXTTRACK",
        0x9c => "NUM ENT",
        0x9d => "RGT CTRL",
        0xa0 => "MUTE",
        0xa1 => "CALC",
        0xa4 => "MEDIASTOP",
        0xae => "VOLDOWN",
        0xb0 => "VOLUP",
        0xb2 => "WEBHOME",
        0xb3 => "NUM COMMA",
        0xb5 => "NUM DIV",
        0xb7 => "SYSRQ",
        0xb8 => "RGT ALT",
        0xc5 => "PAUSE",
        0xc7 => "HOME",
        0xc8 => "UP",
        0xc9 => "PG UP",
        0xcb => "LEFT",
        0xcd => "RIGHT",
        0xcf => "END",
        0xd0 => "DOWN",
        0xd1 => "PG DOWN",
        0xd2 => "INSERT",
        0xd3 => "DELETE",
        0xdb => "LT WIN",
        0xdc => "RT WIN",
        0xdd => "APPS",
        0xde => "POWER",
        0xdf => "SLEEP",
        0xe3 => "WAKE",
        0xe5 => "WEBSEARCH",
        0xe6 => "WEBFAVORITES",
        0xe7 => "WEBREFRESH",
        0xe8 => "WEBSTOP",
        0xe9 => "WEBFORWARD",
        0xea => "WEBBACK",
        0xeb => "MYCOMPUTER",
        0xec => "MAIL",
        0xed => "MEDIASELECT",
        _ => return None,
    })
}

/// Mouse button names (the English strings after "Apply": LEFT / RIGHT / MIDDLE MOUSE; index order INFERRED).
pub fn mouse_name(button: u8) -> Option<&'static str> {
    match button {
        0 => Some("LEFT MOUSE"),
        1 => Some("RIGHT MOUSE"),
        2 => Some("MIDDLE MOUSE"),
        _ => None,
    }
}

/// Mouse axis names: X, Y, Z (the wheel) [INFERRED from the string order].
pub fn mouse_axis_name(axis: u8) -> Option<&'static str> {
    match axis {
        0 => Some("MOUSE X"),
        1 => Some("MOUSE Y"),
        2 => Some("MOUSE Z"),
        _ => None,
    }
}

/// Keyboard / mouse binding display text: names come back wrapped in angle brackets ("<L SHIFT>").
/// Kinds as in Mappings.dat: 4 mouse button, 5 / 6 mouse move, 7 key.
pub fn kbm_name(kind: u8, a: u8) -> Option<String> {
    let name = match kind {
        4 => mouse_name(a)?,
        5 | 6 => mouse_axis_name(a)?,
        7 => key_name(a)?,
        _ => return None,
    };
    Some(format!("<{name}>"))
}

// ---------------------------------------------------------------------------------------------------
// HUD world bars (0x4877f0 add, 0x486ae0 style 3 draw, 0x4868f0 fade)

/// Bar fraction as added: with the square-root flag and f > 0, f = sqrt(f); then (0, 0.1] -> 0.1 and
/// otherwise clamped to [0, 1].
pub fn bar_fraction(f: f32, sqrt: bool) -> f32 {
    let f = if sqrt && f > 0.0 { f.sqrt() } else { f };
    if f > 0.0 && f <= 0.1 { 0.1 } else { f.clamp(0.0, 1.0) }
}

/// Style 3 quads in bar space (x, y): the fill spans x from -10 + (1 - f) x 0.9 (kept <= the right edge)
/// to 20 f - 10, y +-1.5; the frame spans x +-10, y +-1.5.
pub fn bar_fill(f: f32) -> [f32; 4] {
    let right = 20.0 * f - 10.0;
    let left = (-10.0 + (1.0 - f) * 0.9).min(right);
    [left, -1.5, right, 1.5]
}

pub const BAR_FRAME: [f32; 4] = [-10.0, -1.5, 10.0, 1.5];
/// Matrix scale (0.16, 0.16, 1) of every bar.
pub const BAR_SCALE: f32 = 0.16;
/// The entry sits 0.8 x the model height above the position.
pub const BAR_HEIGHT_FACTOR: f32 = 0.8;

/// Depth correction: depth / 10 nearer than 10, depth / 35 beyond 35, else 1.
pub fn bar_depth_scale(depth: f32) -> f32 {
    if depth < 10.0 {
        depth / 10.0
    } else if depth > 35.0 {
        depth / 35.0
    } else {
        1.0
    }
}

/// Fade 0x4868f0 on a 0..128 scale: 0 nearer than 2 or beyond 90, ramping up over 2..3 and down over
/// 70..90 [ramp shape INFERRED linear], 128 between.
pub fn bar_fade(depth: f32) -> f32 {
    if !(2.0..=90.0).contains(&depth) {
        0.0
    } else if depth < 3.0 {
        128.0 * (depth - 2.0)
    } else if depth > 70.0 {
        128.0 * (90.0 - depth) / 20.0
    } else {
        128.0
    }
}

/// Transform-meter bar gate (0x4023b0): flag b bit 0 set, bit 1 clear, and bit 2 set or the meter
/// not full (num != den).
pub fn meter_active(b: u8, num: f32, den: f32) -> bool {
    b & 1 != 0 && b & 2 == 0 && (b & 4 != 0 || num != den)
}

/// The fraction the transform-meter bar shows: sqrt(1 - meter), through the add rules.
pub fn meter_bar(meter: f32) -> f32 {
    bar_fraction(1.0 - meter, true)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input() -> PromptInput {
        PromptInput { player: true, hud_normal: true, ..Default::default() }
    }

    #[test]
    fn mode_mask_gates_hints() {
        let mut p = Prompts::default();
        p.mode = 2;
        p.show(Hint::Block);
        assert!(!p.shown);
        p.show(Hint::Throw);
        assert!(p.shown);
        let mut p = Prompts { mode: 4, ..Default::default() };
        p.show(Hint::Pickup);
        assert!(!p.shown);
        p.show(Hint::Block);
        assert!(p.shown);
        let mut p = Prompts { mode: 8, ..Default::default() };
        p.show(Hint::Block);
        assert!(!p.shown);
    }

    #[test]
    fn one_hint_per_tick() {
        let mut p = Prompts::default();
        p.show(Hint::Block);
        p.show(Hint::Target);
        assert_eq!(p.opened, [0, 1, 0, 0, 0]);
    }

    #[test]
    fn page_times_out_and_fades() {
        let mut page = Page::default();
        page.open();
        let dt = 1.0 / 60.0;
        for _ in 0..13 {
            page.tick(dt);
            page.open();
        }
        assert_eq!(page.state, PageState::Open);
        assert_eq!(page.alpha(), 1.0);
        for _ in 0..7 {
            page.tick(dt);
        }
        assert_eq!(page.state, PageState::Leaving);
        for _ in 0..13 {
            page.tick(dt);
        }
        assert_eq!(page.state, PageState::Closed);
    }

    #[test]
    fn nitro_hint_until_boost() {
        let mut p = Prompts::default();
        let mut i = PromptInput { ground_vehicle: true, vehicle: true, ..input() };
        let dt = 1.0 / 60.0;
        p.tick(&i, dt);
        assert_eq!(p.count(MarkerKind::Nitro), 1);
        p.tick(&i, dt);
        assert_eq!(p.opened[Hint::Nitro as usize], 1);
        i.nitro_pressed = true;
        p.tick(&i, dt);
        assert_ne!(p.learned & learned::NITRO, 0);
        i.nitro_pressed = false;
        for _ in 0..60 {
            p.tick(&i, dt);
        }
        assert_eq!(p.count(MarkerKind::Nitro), 0);
        assert_eq!(p.pages[0].state, PageState::Closed);
    }

    #[test]
    fn target_learned_after_half_second_latched() {
        let mut p = Prompts::default();
        let lock = LockSample { key: 7, pos: Vec3::new(1.0, 0.0, 2.0), valid: true };
        let mut i = PromptInput { lock: Some(lock), ..input() };
        let dt = 1.0 / 60.0;
        p.tick(&i, dt);
        assert_eq!(p.markers[0].pos, Vec3::new(1.0, 1.0, 2.0));
        assert_eq!(p.target_pending, 7);
        i.latched = true;
        for _ in 0..29 {
            p.tick(&i, dt);
        }
        assert_eq!(p.learned & learned::TARGET, 0);
        for _ in 0..3 {
            p.tick(&i, dt);
        }
        assert_ne!(p.learned & learned::TARGET, 0);
        assert_eq!(p.target_learned, 7);
    }

    #[test]
    fn pickup_marker_fades_when_carried() {
        let mut p = Prompts::default();
        let pick = PickupSample { key: 3, pos: Vec3::Y, qualifies: true };
        let mut i = PromptInput { pickup: Some(pick), ..input() };
        let dt = 1.0 / 60.0;
        for _ in 0..30 {
            p.tick(&i, dt);
        }
        let (_, alpha) = p.pickup_icon().unwrap();
        assert!(alpha > 0.9, "{alpha}");
        i.carrying = Some(3);
        p.tick(&i, dt);
        assert_eq!(p.pickups, 1);
        i.pickup = None;
        for _ in 0..30 {
            p.tick(&i, dt);
        }
        assert!(p.pickup_icon().is_none());
    }

    #[test]
    fn block_hint_and_learn() {
        let mut p = Prompts::default();
        let mut i = PromptInput { sonic_charging: true, ..input() };
        p.tick(&i, 1.0 / 60.0);
        assert_eq!(p.opened[Hint::Block as usize], 1);
        i.player_blocking = true;
        p.tick(&i, 1.0 / 60.0);
        assert_ne!(p.learned & learned::BLOCK, 0);
        let before = p.opened[1];
        i.player_blocking = false;
        p.tick(&i, 1.0 / 60.0);
        assert_eq!(p.opened[1], before);
    }

    #[test]
    fn tokens_and_names() {
        assert_eq!(token_bit("target"), Some(nu::L1));
        assert_eq!(token_bit("nitro"), Some(nu::L1));
        assert_eq!(token_bit("block"), Some(nu::L2));
        assert_eq!(token_bit("pickup"), Some(nu::RRIGHT));
        assert_eq!(token_bit("accept"), Some(nu::RDOWN));
        assert_eq!(kbm_name(7, 0x2a).as_deref(), Some("<L SHIFT>"));
        assert_eq!(kbm_name(4, 2).as_deref(), Some("<MIDDLE MOUSE>"));
        assert_eq!(key_name(0x10), Some("Q"));
        assert_eq!(key_name(0x53), Some("NUM POINT"));
        assert_eq!(key_name(0x44), Some("F10"));
        let s = expand("Press [[target]] To Lock", |t| (t == "target").then(|| "<X>".to_string()));
        assert_eq!(s, "Press <X> To Lock");
        assert_eq!(expand("a [[zz]] b [[", |_| None), "a [[zz]] b [[");
        assert_eq!(pad_glyph(1), Some('\u{532}'));
        assert_eq!(trigger_glyph(6, true), Some('\u{537}'));
        assert_eq!(trigger_glyph(7, true), Some('\u{538}'));
    }

    #[test]
    fn bars() {
        assert_eq!(bar_fraction(0.25, true), 0.5);
        assert_eq!(bar_fraction(0.005, false), 0.1);
        assert_eq!(bar_fraction(0.0, false), 0.0);
        assert_eq!(bar_fill(1.0), [-10.0, -1.5, 10.0, 1.5]);
        let f = bar_fill(0.5);
        assert!((f[0] - -9.55).abs() < 1e-5 && f[2] == 0.0);
        assert_eq!(bar_depth_scale(5.0), 0.5);
        assert_eq!(bar_depth_scale(70.0), 2.0);
        assert_eq!(bar_fade(1.0), 0.0);
        assert_eq!(bar_fade(2.5), 64.0);
        assert_eq!(bar_fade(50.0), 128.0);
        assert_eq!(bar_fade(80.0), 64.0);
        assert!(meter_active(1, 0.5, 1.0));
        assert!(!meter_active(1, 1.0, 1.0));
        assert!(meter_active(5, 1.0, 1.0));
        assert!(!meter_active(3, 0.5, 1.0));
    }
}
