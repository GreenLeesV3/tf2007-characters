//! Gamepad input with the game's own PC pad layout (research/notes/controls.md). Port 0 pad record:
//! the native chain per stick (XInput circle -> square 0x5e8130, 16-bit -> byte `(v + 0x8000) >> 8`,
//! byte dead zone d = 16 for the Xbox 360 record 0x65c660, / 128), triggers as digital bits above 8191 /
//! 32767 (25 %), the 16-bit button word in NU order with press / release edges from held vs previous.
//! Bevy's own dead zones are switched off so they do not stack on the native ones.
//!
//! The pad drives the existing actor paths: the left stick replaces the lab WASD stick (analog: walk
//! from 0.5, run from 0.9 by the native 0x450826 rule), the right stick and R3 feed the camera rig, and
//! the face / shoulder buttons press the testbed's action keys for the robot / car / air layouts
//! (controls.md 2.2, 5.1, 5.2).
//!
//! Keyboard + mouse in interactive play (no autotest scenario, TF_LAB_KEYS=1 keeps the lab keys) use
//! the game's own default sets (controls.md 3): robot set 0, car set 1, air set 2 chosen by form, keys
//! on stick halves ramp linearly to full in 0.1 s (KEYANALOGUEPAIR), device dead zone 0, no circle ->
//! square. The keys a set binds are taken away from the lab's key input and the actions arrive as the
//! same lab action keys a gamepad presses. Mouse (input-and-combat-open.md 1): integer counts per
//! frame scaled by (2 s)^2 x 8 (s = mouse sensitivity 1..10, default 5) into the byte path (X = b - 128,
//! Y = 128 - b) on the look axes for robot / car (mode 0); jet / heli use the mode-2 virtual stick
//! (accumulator, dead band, idle return) on mouse X (LX) and Y (RY).
//!
//! The sets are records (controls.md 1.4): eight analogue channels and sixteen digital slots, evaluated
//! like the mapper 0x5e86c0. A `Mappings.dat` (tf_formats::mappings) replaces a form's set with its
//! KeyboardMouse record of that scheme (0x5e7d90 looks there before the built-in records). Interactive
//! play reads `<Documents>\ACTIVISION\Transformers\Mappings.dat` [INFERRED folder resolution: USERPROFILE
//! Documents, then OneDrive Documents]; TF_MAPPINGS=path names a file for any run.
use bevy::input::gamepad::{AxisSettings, ButtonAxisSettings, ButtonSettings, GamepadSettings};
use bevy::input::keyboard::KeyboardInput;
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
use bevy::input::ButtonState;
use std::collections::BTreeSet;
use std::sync::Arc;
use bevy::prelude::*;
use tf_formats::mappings::{self, kind, Binding};

/// NU pad bits (PS2 order): controls.md 2.1.
pub mod bit {
    pub const L2: u16 = 0x0001;
    pub const R2: u16 = 0x0002;
    pub const L1: u16 = 0x0004;
    pub const R1: u16 = 0x0008;
    pub const RUP: u16 = 0x0010;
    pub const RRIGHT: u16 = 0x0020;
    pub const RDOWN: u16 = 0x0040;
    pub const RLEFT: u16 = 0x0080;
    pub const SELECT: u16 = 0x0100;
    pub const L3: u16 = 0x0200;
    pub const R3: u16 = 0x0400;
    pub const START: u16 = 0x0800;
    pub const LUP: u16 = 0x1000;
    pub const LRIGHT: u16 = 0x2000;
    pub const LDOWN: u16 = 0x4000;
    pub const LLEFT: u16 = 0x8000;
}

/// Form layout the buttons are mapped for (pads use one native record for every form; the action each
/// bit means depends on the form's input builder).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Form {
    #[default]
    Robot,
    Car,
    Air,
}

#[derive(Resource, Debug, Clone)]
pub struct Pad {
    pub present: bool,
    pub held: u16,
    pub prev: u16,
    pub press: u16,
    pub release: u16,
    /// Left / right stick after the native chain (right +, up +).
    pub left: Vec2,
    pub right: Vec2,
    /// Device dead-zone byte (Xbox 360 record 16, generic DirectInput 32).
    pub dead_zone: i32,
    /// Action keys this pad is holding down in the testbed's key input.
    pressed_keys: Vec<KeyCode>,
    /// Button presses since the last simulation tick, scoped to the sampled controller.
    pending: Option<(Entity, u16)>,
    pub form: Form,
    /// Autotest stand-in for a physical pad: (button word, left stick, right stick) in native
    /// post-chain units; replaces the gamepad read while set.
    pub synthetic: Option<(u16, Vec2, Vec2)>,
    /// The record comes from keyboard + mouse (camera: keyboard+mouse rule).
    pub kbm: bool,
    /// Native keyboard sets enabled (interactive play, or the `keys` scenario).
    pub native_keys: bool,
    /// Physical keys held (from the keyboard messages, before the lab input is rewritten).
    physical: BTreeSet<KeyCode>,
    /// Ramped key-driven channels LX, LY, RX, RY (native units before the byte chain).
    ramp: [f32; 4],
    /// Keyboard + mouse sets (defaults or the user's Mappings.dat), kept across pad resets.
    pub bindings: Arc<Bindings>,
    /// Autotest stand-in for the physical keyboard + mouse: keys, mouse buttons, mouse delta, wheel up.
    pub kbm_synthetic: Option<(Vec<KeyCode>, Vec<MouseButton>, Vec2, bool)>,
    /// Mouse sensitivity (menu Adjust_MS, record +0x5c): 1..10, default 5.
    pub mouse_sensitivity: u8,
    /// Sub-count remainder carried between frames, the mode-2 accumulators / idle timers (X, Y) and
    /// the scheme they belong to (0x51d2c0 resets them on a scheme change).
    mouse_frac: Vec2,
    mouse_acc: [f32; 2],
    mouse_idle: [f32; 2],
    mouse_scheme: Option<Form>,
    /// Pad channels fed by a button pair (PADANALOGUEPAIR): ramp state in native units.
    pad_ramp: [f32; 8],
    /// Where the connected pad's record came from (file, built-in table or fallback).
    pub record_source: String,
    /// Button glyphs of the connected pad's record by NU bit (HUD font U+0531..; prompts token pass).
    pub glyphs: [Option<char>; 16],
}

impl Default for Pad {
    fn default() -> Self {
        Self {
            present: false,
            held: 0,
            prev: 0,
            press: 0,
            release: 0,
            left: Vec2::ZERO,
            right: Vec2::ZERO,
            dead_zone: 16,
            pressed_keys: Vec::new(),
            pending: None,
            form: Form::Robot,
            synthetic: None,
            kbm: false,
            native_keys: false,
            physical: BTreeSet::new(),
            ramp: [0.0; 4],
            bindings: Arc::new(Bindings::default()),
            kbm_synthetic: None,
            mouse_sensitivity: 5,
            mouse_frac: Vec2::ZERO,
            mouse_acc: [0.0; 2],
            mouse_idle: [0.0; 2],
            mouse_scheme: None,
            pad_ramp: [0.0; 8],
            record_source: String::new(),
            glyphs: [None; 16],
        }
    }
}

impl Pad {
    /// Left stick in use (any deflection after the dead zone).
    pub fn stick(&self) -> Option<Vec2> {
        (self.present && self.left != Vec2::ZERO).then_some(self.left)
    }
    pub fn dump(&self) -> serde_json::Value {
        serde_json::json!({"present": self.present, "kbm": self.kbm, "native_keys": self.native_keys, "held": self.held, "left": self.left.to_array(), "right": self.right.to_array(), "dead_zone": self.dead_zone, "form": format!("{:?}", self.form), "keys": self.pressed_keys.iter().map(|k| format!("{k:?}")).collect::<Vec<_>>(), "bindings": {"source": self.bindings.source, "skipped": self.bindings.skipped, "mouse_sensitivity": self.mouse_sensitivity}})
    }
}

/// XInput circle -> square 0x5e8130: the longer component becomes the radius, the other is scaled
/// by the same factor (x 32767/32768), clamped.
pub fn circle_to_square(v: Vec2) -> Vec2 {
    let m = v.x.abs().max(v.y.abs());
    if m <= 0.0 {
        return Vec2::ZERO;
    }
    let r = v.length();
    (v * (r / m) * (32767.0 / 32768.0)).clamp(Vec2::splat(-1.0), Vec2::splat(1.0))
}

/// One axis: 16-bit value -> byte -> centred int -> dead zone 0x65c660 -> float / 128.
#[cfg(test)]
pub fn axis(v: f32, d: i32) -> f32 {
    let raw = (v.clamp(-1.0, 1.0) * 32767.0) as i32;
    dead_zone(((raw + 0x8000) >> 8).clamp(0, 255) - 128, d)
}

/// The Y axis (up positive). The native record holds -LY (0x5e8270) and the pad code takes 128 - byte
/// (0x65c8b0), so full up reads 128/128 = 1.0 and full down -125/128 with d = 16; computing the byte of
/// +LY instead rounds the other way ([Observed] live CAM-11 capture 2026-12-21).
#[cfg(test)]
pub fn axis_y(v: f32, d: i32) -> f32 {
    let raw = (-v.clamp(-1.0, 1.0) * 32767.0) as i32;
    dead_zone(128 - ((raw + 0x8000) >> 8).clamp(0, 255), d)
}

fn dead_zone(c: i32, d: i32) -> f32 {
    let out = if d == 0 {
        c
    } else if c >= d {
        (c - d + 1) * 127 / (128 - d)
    } else if c <= -d {
        (c + d) * 127 / (128 - d)
    } else {
        0
    };
    out as f32 / 128.0
}

/// Opt-in per-tick log of the port-0 pad (CAM-11 physical comparison): TF_PADLOG=path appends Unix time,
/// present, both sticks and the held word, for research/scripts/padcmp_model.py. Off when unset.
pub fn log(pad: Res<Pad>, mut out: Local<Option<Option<std::io::BufWriter<std::fs::File>>>>) {
    use std::io::Write;
    let w = out.get_or_insert_with(|| {
        let path = std::env::var("TF_PADLOG").ok()?;
        let mut f = std::io::BufWriter::new(std::fs::File::create(path).ok()?);
        writeln!(f, "epoch,present,lx,ly,rx,ry,held").ok()?;
        Some(f)
    });
    if let Some(f) = w {
        let epoch = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64());
        let _ = writeln!(f, "{epoch:.4},{},{},{},{},{},{}", pad.present as u8, pad.left.x, pad.left.y, pad.right.x, pad.right.y, pad.held);
        let _ = f.flush();
    }
}

/// Turn Bevy's filtering off on every connected pad (the native dead zones apply instead).
pub fn configure(mut pads: Query<&mut GamepadSettings, Added<Gamepad>>) {
    for mut s in &mut pads {
        if let Ok(a) = AxisSettings::new(-1.0, 0.0, 0.0, 1.0, 0.0) {
            s.default_axis_settings = a;
        }
        if let Ok(b) = ButtonSettings::new(0.25, 0.25) {
            s.default_button_settings = b;
        }
        s.default_button_axis_settings = ButtonAxisSettings { high: 1.0, low: 0.0, threshold: 0.0 };
    }
}

/// Xbox 360 device ids in the built-in table (VID | PID << 16): 0x5e8050 keeps the fixed 360 shape only
/// for these two.
pub const XBOX_360_IDS: [u32; 2] = [0x028e_045e, 0x0719_045e];

/// Device ids the game stores for a pad that Windows.Gaming.Input reports under another id. [Observed,
/// a Mappings.dat and a live capture] the game keys the Xbox One pad USB 045E:02DD as
/// 045E:02FF ("Controller (Xbox One For Windows)", the DirectInput compatibility device). Other Xbox One
/// models are not measured and keep their own id.
pub const GAME_ID_ALIASES: [(u32, u32); 1] = [(0x02dd_045e, 0x02ff_045e)];

/// The id the game's binding lookup uses for a pad reported as `id` (VID | PID << 16).
pub fn game_device_id(id: u32) -> u32 {
    GAME_ID_ALIASES.iter().find(|(from, _)| *from == id).map_or(id, |(_, to)| *to)
}

/// The pad binding record in use: dead-zone byte, analogue channels (LX, LY, RX, RY, L1, L2, R1, R2) and
/// digital slots in NU bit order (controls.md 1.4).
#[derive(Debug, Clone, PartialEq)]
pub struct PadRecord {
    pub dead_zone: i32,
    pub analogue: [Binding; 8],
    pub digital: [Binding; 16],
    pub source: String,
}

impl PadRecord {
    /// Built-in "XBOX 360 For Windows (Controller)" record (table 0x6ec3f0 slot 1; the wireless receiver
    /// record is identical): sticks on axes 0 / 1 / 3 / 4, L2 / R2 as analogue channels on axes 6 / 7,
    /// buttons in XInput order, D-pad on the hat.
    pub fn xbox360(source: &str) -> Self {
        let a = |axis: u8| Binding { kind: kind::PAD_ANALOGUE_POS, a: axis, b: axis };
        let d = |button: u8| Binding { kind: kind::PAD_DIGITAL, a: button, b: 0 };
        let none = Binding::default();
        Self {
            dead_zone: 16,
            analogue: [a(0), a(1), a(3), a(4), none, a(6), none, a(7)],
            digital: [none, none, d(4), d(5), d(3), d(1), d(0), d(2), d(6), d(8), d(9), d(7), d(0x80), d(0x81), d(0x82), d(0x83)],
            source: source.into(),
        }
    }
}

/// One XInput-shaped device sample (0x5e8270): axes 0 LX, 1 -LY, 3 RX, 4 -RY (after circle -> square),
/// 6 / 7 triggers x 128; buttons A, B, X, Y, LB, RB, Back, Start, LS, RS; hat up, right, down, left.
#[derive(Debug, Clone, Copy, Default)]
pub struct RawPad {
    pub axes: [i32; 8],
    pub buttons: [bool; 10],
    pub hat: [bool; 4],
}

const XINPUT_BUTTONS: [GamepadButton; 10] = [
    GamepadButton::South,
    GamepadButton::East,
    GamepadButton::West,
    GamepadButton::North,
    GamepadButton::LeftTrigger,
    GamepadButton::RightTrigger,
    GamepadButton::Select,
    GamepadButton::Start,
    GamepadButton::LeftThumb,
    GamepadButton::RightThumb,
];
const HAT: [GamepadButton; 4] = [GamepadButton::DPadUp, GamepadButton::DPadRight, GamepadButton::DPadDown, GamepadButton::DPadLeft];

impl RawPad {
    pub fn from_gamepad(g: &Gamepad, down: impl Fn(GamepadButton) -> bool) -> Self {
        let i16v = |v: f32| (v.clamp(-1.0, 1.0) * 32767.0) as i32;
        let l = circle_to_square(g.left_stick());
        let r = circle_to_square(g.right_stick());
        let trig = |b: GamepadButton| (g.get(b).unwrap_or(0.0).clamp(0.0, 1.0) * 255.0).round() as i32 * 128;
        Self {
            axes: [i16v(l.x), -i16v(l.y), 0, i16v(r.x), -i16v(r.y), 0, trig(GamepadButton::LeftTrigger2), trig(GamepadButton::RightTrigger2)],
            buttons: XINPUT_BUTTONS.map(&down),
            hat: HAT.map(&down),
        }
    }

    fn button(&self, index: u8) -> bool {
        match index {
            0x80..=0x83 => self.hat[usize::from(index - 0x80)],
            i => self.buttons.get(usize::from(i)).copied().unwrap_or(false),
        }
    }
}

/// The mapper 0x5e86c0 for a pad record: a digital slot is set by its button, or by its axis past 8191;
/// an analogue channel reads its axis (negated for NEG, clamped to +-32767) or ramps toward +-32768 over
/// 0.1 s while a button of its pair is held; L1 / L2 / R1 / R2 channels past 8191 also set their bit.
/// Returns the button word and the four stick channels in native units (LY / RY hold -Y).
pub fn map_record(rec: &PadRecord, raw: &RawPad, ramp: &mut [f32; 8], dt: f32) -> (u16, [i32; 4]) {
    let axis = |b: &Binding| {
        let v = raw.axes.get(usize::from(b.a)).copied().unwrap_or(0);
        (if b.kind == kind::PAD_ANALOGUE_NEG { -v } else { v }).clamp(-32767, 32767)
    };
    let mut word = 0u16;
    for (i, b) in rec.digital.iter().enumerate() {
        let on = match b.kind {
            kind::PAD_DIGITAL => raw.button(b.a),
            kind::PAD_ANALOGUE_POS | kind::PAD_ANALOGUE_NEG => axis(b) > 8191,
            _ => false,
        };
        if on {
            word |= 1 << i;
        }
    }
    let mut ch = [0i32; 8];
    for (i, b) in rec.analogue.iter().enumerate() {
        ch[i] = match b.kind {
            kind::PAD_ANALOGUE_POS | kind::PAD_ANALOGUE_NEG => axis(b),
            kind::PAD_ANALOGUE_PAIR => {
                let target = (raw.button(b.b) as i32 - raw.button(b.a) as i32) as f32 * 32768.0;
                let step = 32768.0 * dt / 0.1;
                let r = &mut ramp[i];
                *r = if (target - *r).abs() <= step { target } else { *r + step * (target - *r).signum() };
                (*r as i32).clamp(-32767, 32767)
            }
            _ => 0,
        };
    }
    for (i, bitv) in [(4, bit::L1), (5, bit::L2), (6, bit::R1), (7, bit::R2)] {
        if ch[i] > 8191 {
            word |= bitv;
        }
    }
    (word, [ch[0], ch[1], ch[2], ch[3]])
}

/// Stick channels -> floats: byte `(v + 0x8000) >> 8`, X = b - 128, Y = 128 - b, dead zone, / 128.
pub fn channels_to_sticks(ch: [i32; 4], d: i32) -> (Vec2, Vec2) {
    let b = |v: i32| ((v.clamp(-32767, 32767) + 0x8000) >> 8).clamp(0, 255);
    (
        Vec2::new(dead_zone(b(ch[0]) - 128, d), dead_zone(128 - b(ch[1]), d)),
        Vec2::new(dead_zone(b(ch[2]) - 128, d), dead_zone(128 - b(ch[3]), d)),
    )
}

/// Digital bits whose buttons were pressed this frame under the record (quick taps between ticks).
fn record_taps(rec: &PadRecord, pressed: impl Fn(GamepadButton) -> bool) -> u16 {
    let raw = RawPad { buttons: XINPUT_BUTTONS.map(&pressed), hat: HAT.map(&pressed), ..RawPad::default() };
    let trigger = |b: &Binding| b.kind == kind::PAD_ANALOGUE_POS && ((b.a == 6 && pressed(GamepadButton::LeftTrigger2)) || (b.a == 7 && pressed(GamepadButton::RightTrigger2)));
    let digital = rec.digital.iter().enumerate().filter(|(_, b)| (b.kind == kind::PAD_DIGITAL && raw.button(b.a)) || trigger(b)).fold(0, |w, (i, _)| w | 1 << i);
    let channels = [(4, bit::L1), (5, bit::L2), (6, bit::R1), (7, bit::R2)].into_iter().filter(|&(c, _)| trigger(&rec.analogue[c])).fold(0, |w, (_, b)| w | b);
    digital | channels
}

/// Sample every render frame. Bevy clears just_pressed before each new input frame,
/// including frames where the fixed clock never advanced.
pub fn gather(mut pad: ResMut<Pad>, gamepads: Query<(Entity, &Gamepad)>) {
    let previous = pad.pending.take();
    if pad.synthetic.is_some() || pad.kbm_synthetic.is_some() {
        return;
    }
    if let Some((id, gamepad)) = gamepads.iter().next() {
        let taps = previous.filter(|(device, _)| *device == id).map_or(0, |(_, mask)| mask);
        let rec = pad.bindings.pad_record(gamepad.vendor_id(), gamepad.product_id(), pad.form);
        pad.pending = Some((id, taps | record_taps(&rec, |button| gamepad.just_pressed(button))));
    }
}

/// FixedPreUpdate: build the pad record from the first gamepad and press the
/// matching testbed action keys for the current form.
#[allow(clippy::too_many_arguments)]
pub fn update(
    mut pad: ResMut<Pad>,
    mut keys: ResMut<ButtonInput<KeyCode>>,
    gamepads: Query<(Entity, &Gamepad)>,
    control: Res<super::actor::Control>,
    mut key_messages: MessageReader<KeyboardInput>,
    mouse: Res<ButtonInput<MouseButton>>,
    (motion, scroll): (Res<AccumulatedMouseMotion>, Res<AccumulatedMouseScroll>),
    time: Res<Time>,
) {
    let pending = pad.pending.take();
    for m in key_messages.read() {
        match m.state {
            ButtonState::Pressed => {
                pad.physical.insert(m.key_code);
            }
            ButtonState::Released => {
                pad.physical.remove(&m.key_code);
            }
        }
    }
    pad.form = if control.flight.is_some() {
        Form::Air
    } else if control.car.is_some() {
        Form::Car
    } else {
        Form::Robot
    };
    if let Some((held, left, right)) = pad.synthetic {
        pad.present = true;
        pad.left = left;
        pad.right = right;
        pad.prev = pad.held;
        pad.held = held;
        pad.press = pad.held & !pad.prev;
        pad.release = pad.prev & !pad.held;
        let form = pad.form;
        let want = keys_for(form, pad.held);
        apply(&mut pad, &mut keys, want);
        return;
    }
    // Keyboard + mouse input this frame (physical, or the autotest stand-in).
    let kbm_input = |pad: &Pad| -> (Vec<KeyCode>, Vec<MouseButton>, Vec2, bool) {
        match pad.kbm_synthetic.clone() {
            Some(s) => s,
            None => (pad.physical.iter().copied().collect(), [MouseButton::Left, MouseButton::Middle, MouseButton::Right].into_iter().filter(|b| mouse.pressed(*b)).collect(), motion.delta, scroll.delta.y > 0.0),
        }
    };
    let dt = time.delta_secs();
    if pad.native_keys && pad.kbm_synthetic.is_some() {
        let (held_keys, buttons, delta, wheel) = kbm_input(&pad);
        keyboard_mouse(&mut pad, &mut keys, &held_keys, &buttons, delta, wheel, dt);
        return;
    }
    let Some((id, g)) = gamepads.iter().next() else {
        if pad.native_keys {
            let (held_keys, buttons, delta, wheel) = kbm_input(&pad);
            keyboard_mouse(&mut pad, &mut keys, &held_keys, &buttons, delta, wheel, dt);
            return;
        }
        if pad.present {
            for k in std::mem::take(&mut pad.pressed_keys) {
                keys.release(k);
            }
            let (native_keys, bindings) = (pad.native_keys, pad.bindings.clone());
            *pad = Pad { native_keys, bindings, ..Pad::default() };
        }
        return;
    };
    pad.kbm = false;
    pad.present = true;
    let rec = pad.bindings.pad_record(g.vendor_id(), g.product_id(), pad.form);
    pad.dead_zone = rec.dead_zone;
    let raw = RawPad::from_gamepad(g, |button| g.pressed(button));
    let mut ramp = pad.pad_ramp;
    let (held, ch) = map_record(&rec, &raw, &mut ramp, dt);
    pad.pad_ramp = ramp;
    (pad.left, pad.right) = channels_to_sticks(ch, rec.dead_zone);
    pad.glyphs = record_glyphs(&rec);
    pad.record_source = rec.source;
    let taps = pending.filter(|(device, _)| *device == id).map_or(0, |(_, mask)| mask);
    let held = held | (taps & !pad.held);
    // An idle gamepad leaves port 0 to the keyboard + mouse sets (the device in use drives it).
    if pad.native_keys && held == 0 && pad.left == Vec2::ZERO && pad.right == Vec2::ZERO {
        let (held_keys, buttons, delta, wheel) = kbm_input(&pad);
        keyboard_mouse(&mut pad, &mut keys, &held_keys, &buttons, delta, wheel, dt);
        return;
    }
    pad.prev = pad.held;
    pad.held = held;
    pad.press = pad.held & !pad.prev;
    pad.release = pad.prev & !pad.held;
    let want = keys_for(pad.form, pad.held);
    apply(&mut pad, &mut keys, want);
}

/// A button of a keyboard + mouse set.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Src {
    Key(KeyCode),
    Mouse(MouseButton),
    WheelUp,
}

/// A stick channel of a keyboard + mouse set: a key pair (KEYANALOGUEPAIR, up / right positive here) or a
/// mouse axis (MOUSEMOVEPOS / NEG).
#[derive(Debug, Clone, Copy, PartialEq)]
enum Chan {
    None,
    Keys { neg: KeyCode, pos: KeyCode },
    Mouse { axis: usize, neg: bool },
}

/// One keyboard + mouse scheme as the mapper 0x5e86c0 reads it: digital bits by source, the four stick
/// channels, and the record's mouse sensitivity (+0x5c).
#[derive(Debug, Clone, PartialEq)]
pub struct KbmSet {
    buttons: Vec<(u16, Src)>,
    axes: [Chan; 4],
    mouse_sensitivity: u8,
    /// Digital bindings as recorded (kind, index) in NU bit order, for the prompt button names.
    raw: [(u8, u8); 16],
}

/// Default sets 0x6be9d8 (robot), 0x6bea78 (car), 0x6beb18 (air) (controls.md 3): analogue (kind, a, b) for
/// LX, LY, RX, RY and digital (kind, index) in NU bit order. Keys are DirectInput scan codes, mouse buttons
/// 0 left / 1 right / 2 middle, mouse axis 2 the wheel. Their mouse sensitivity is 5.
#[allow(clippy::type_complexity)]
const DEFAULT_SETS: [([(u8, u8, u8); 4], [(u8, u8); 16]); 3] = [
    (
        [(10, 0x1e, 0x20), (10, 0x11, 0x1f), (5, 0, 0), (5, 1, 1)],
        [(7, 0x2a), (4, 0), (4, 2), (4, 1), (5, 2), (7, 0x10), (7, 0x39), (7, 0x12), (7, 0x1c), (0, 0), (0, 0), (7, 0x01), (7, 0x3b), (0, 0), (0, 0), (0, 0)],
    ),
    (
        [(10, 0x1e, 0x20), (0, 0, 0), (5, 0, 0), (5, 1, 1)],
        [(7, 0x39), (4, 0), (7, 0x2a), (4, 1), (5, 2), (7, 0x3a), (7, 0x11), (7, 0x1f), (7, 0x1c), (0, 0), (0, 0), (7, 0x01), (7, 0x3b), (7, 0x12), (7, 0x13), (7, 0x10)],
    ),
    (
        [(5, 0, 0), (10, 0x11, 0x1f), (10, 0x1e, 0x20), (5, 1, 1)],
        [(0, 0), (4, 0), (4, 2), (4, 1), (5, 2), (0, 0), (7, 0x10), (7, 0x12), (7, 0x1c), (0, 0), (0, 0), (7, 0x01), (7, 0x3b), (0, 0), (0, 0), (0, 0)],
    ),
];

impl KbmSet {
    /// Builds a set from record fields; bindings this keyboard + mouse path does not evaluate are listed in
    /// `skipped` (pad kinds on a KeyboardMouse record, forced mouse, the shoulder alternates 4-7).
    fn from_record(analogue: &[Binding; 8], digital: &[Binding; 16], mouse_sensitivity: i16, skipped: &mut Vec<String>) -> Self {
        let mut buttons = Vec::new();
        for (i, b) in digital.iter().enumerate() {
            let bit = 1u16 << i;
            let src = match (b.kind, b.a) {
                (kind::NOTSET, _) => continue,
                (kind::KEY_DIGITAL, k) => dik(k).map(Src::Key),
                (kind::MOUSE_DIGITAL, 0) => Some(Src::Mouse(MouseButton::Left)),
                (kind::MOUSE_DIGITAL, 1) => Some(Src::Mouse(MouseButton::Right)),
                (kind::MOUSE_DIGITAL, 2) => Some(Src::Mouse(MouseButton::Middle)),
                (kind::MOUSE_MOVE_POS, 2) => Some(Src::WheelUp),
                _ => None,
            };
            match src {
                Some(src) => buttons.push((bit, src)),
                None => skipped.push(format!("digital slot {i}: kind {} index {:#04x}", b.kind, b.a)),
            }
        }
        let mut axes = [Chan::None; 4];
        for (i, b) in analogue.iter().enumerate() {
            let chan = match b.kind {
                kind::NOTSET => continue,
                kind::KEY_ANALOGUE_PAIR if i < 4 => match (dik(b.a), dik(b.b)) {
                    // The native Y channels are positive downward: there the record's negative key is up.
                    (Some(a), Some(b)) if i % 2 == 1 => Some(Chan::Keys { neg: b, pos: a }),
                    (Some(a), Some(b)) => Some(Chan::Keys { neg: a, pos: b }),
                    _ => None,
                },
                kind::MOUSE_MOVE_POS | kind::MOUSE_MOVE_NEG if i < 4 && b.a < 2 => Some(Chan::Mouse { axis: usize::from(b.a), neg: b.kind == kind::MOUSE_MOVE_NEG }),
                _ => None,
            };
            match chan {
                Some(c) => axes[i] = c,
                None => skipped.push(format!("analogue channel {i}: kind {} ({:#04x}, {:#04x})", b.kind, b.a, b.b)),
            }
        }
        let raw = std::array::from_fn(|i| (digital[i].kind, digital[i].a));
        Self { buttons, axes, mouse_sensitivity: mouse_sensitivity.clamp(1, 10) as u8, raw }
    }

    fn default_set(form: usize) -> Self {
        let (a, d) = DEFAULT_SETS[form];
        let analogue = std::array::from_fn(|i| a.get(i).map_or(Binding::default(), |&(kind, a, b)| Binding { kind, a, b }));
        let digital = std::array::from_fn(|i| Binding { kind: d[i].0, a: d[i].1, b: 0 });
        let mut skipped = Vec::new();
        let set = Self::from_record(&analogue, &digital, 5, &mut skipped);
        debug_assert!(skipped.is_empty(), "{skipped:?}");
        set
    }

    /// Keys this set binds on the gameplay bits and stick channels (Select / Start / Info stay with the lab).
    fn keys(&self) -> impl Iterator<Item = KeyCode> + '_ {
        let menu = bit::SELECT | bit::START | bit::LUP | bit::L3 | bit::R3;
        let buttons = self.buttons.iter().filter(move |(b, _)| b & menu == 0).filter_map(|(_, s)| if let Src::Key(k) = s { Some(*k) } else { None });
        let axes = self.axes.iter().flat_map(|c| if let Chan::Keys { neg, pos } = c { vec![*neg, *pos] } else { Vec::new() });
        buttons.chain(axes)
    }
}

/// The robot / car / air sets in use, where they came from, and what an imported file held that the port
/// does not evaluate.
#[derive(Debug, Clone)]
pub struct Bindings {
    sets: [KbmSet; 3],
    /// Pad records from the file (any device other than the keyboard + mouse records 1 / 2).
    pub pads: Vec<mappings::Record>,
    pub source: String,
    pub skipped: Vec<String>,
}

impl Default for Bindings {
    fn default() -> Self {
        Self { sets: std::array::from_fn(KbmSet::default_set), pads: Vec::new(), source: "default sets 0x6be9d8 / 0x6bea78 / 0x6beb18".into(), skipped: Vec::new() }
    }
}

impl Bindings {
    /// The sets from a `Mappings.dat`: each form takes the file's KeyboardMouse record of its scheme
    /// (0 robot, 1 car, 2 air), else keeps its default set.
    pub fn from_file(bytes: &[u8], path: &str) -> Self {
        let mut b = Self::default();
        match mappings::parse(bytes) {
            Ok(records) => {
                let mut used = Vec::new();
                for (form, set) in b.sets.iter_mut().enumerate() {
                    if let Some(r) = records.iter().find(|r| r.device == mappings::KEYBOARD_MOUSE && r.scheme == form as i16) {
                        *set = KbmSet::from_record(&r.analogue, &r.digital, r.mouse_sensitivity, &mut b.skipped);
                        used.push(form);
                    }
                }
                b.pads = records.iter().filter(|r| r.device != mappings::KEYBOARD_MOUSE && r.device != 2).cloned().collect();
                b.source = format!("{path}: {} records, keyboard + mouse schemes {used:?} imported, {} pad records", records.len(), b.pads.len());
            }
            Err(e) => b.source = format!("{path}: {e}; default sets"),
        }
        b
    }

    /// TF_MAPPINGS=path for any run; otherwise interactive play looks for the game's own file.
    pub fn load(interactive: bool) -> Self {
        let named = std::env::var("TF_MAPPINGS").ok().filter(|v| !v.is_empty());
        let candidates: Vec<std::path::PathBuf> = match (&named, interactive) {
            (Some(p), _) => vec![p.into()],
            (None, true) => std::env::var("USERPROFILE")
                .map(|home| ["Documents", r"OneDrive\Documents"].iter().map(|d| std::path::Path::new(&home).join(d).join(r"ACTIVISION\Transformers\Mappings.dat")).collect())
                .unwrap_or_default(),
            (None, false) => Vec::new(),
        };
        match candidates.iter().find(|p| p.is_file()) {
            Some(p) => match std::fs::read(p) {
                Ok(bytes) => Self::from_file(&bytes, &p.display().to_string()),
                Err(e) => Self { source: format!("{}: {e}; default sets", p.display()), ..Self::default() },
            },
            None if candidates.is_empty() => Self::default(),
            None => Self { source: format!("no Mappings.dat ({} places tried); default sets", candidates.len()), ..Self::default() },
        }
    }

    /// The record for a pad in the scheme of `form` (0x5e7d90 matches device id and scheme: the file's
    /// records, then the built-in table). The id is the one the game stores for the pad (see
    /// [`game_device_id`]). A pad with no record would get the game's "configure all items" screen; the
    /// port falls back to the Xbox 360 record and says so in the source.
    pub fn pad_record(&self, vendor: Option<u16>, product: Option<u16>, form: Form) -> PadRecord {
        let id = vendor.zip(product).map(|(v, p)| game_device_id(u32::from(v) | u32::from(p) << 16));
        let scheme = form as i16;
        if let Some(r) = self.pads.iter().find(|r| Some(r.device) == id && r.scheme == scheme) {
            return PadRecord { dead_zone: i32::from(r.dead_zone), analogue: r.analogue, digital: r.digital, source: format!("file record {:#010x} scheme {scheme} \"{}\"", r.device, r.name.trim_end()) };
        }
        match id {
            Some(i) if XBOX_360_IDS.contains(&i) => PadRecord::xbox360(&format!("built-in Xbox 360 record {i:#010x}")),
            Some(i) => PadRecord::xbox360(&format!("no record for {i:#010x}: Xbox 360 layout (the game asks to configure)")),
            None => PadRecord::xbox360("device id unknown: Xbox 360 layout"),
        }
    }

    /// Keys any set binds (taken away from the lab key input while the native sets run).
    fn bound(&self) -> Vec<KeyCode> {
        let mut k: Vec<KeyCode> = self.sets.iter().flat_map(|s| s.keys()).collect();
        k.sort_by_key(|k| format!("{k:?}"));
        k.dedup();
        k
    }
}

/// Pad glyph per NU bit (0x5e8dd0 kinds 1 / 2 / 3): a button binding uses the pad callback's glyph, a trigger
/// axis its LT / RT glyph; shoulder bits with no digital binding read their analogue channel (slots 4..7 feed
/// L1, L2, R1, R2).
fn record_glyphs(rec: &PadRecord) -> [Option<char>; 16] {
    use tf_core::prompts::{pad_glyph, trigger_glyph};
    let one = |b: &Binding| match b.kind {
        kind::PAD_DIGITAL => pad_glyph(b.a),
        kind::PAD_ANALOGUE_POS | kind::PAD_ANALOGUE_NEG => trigger_glyph(b.a, b.kind == kind::PAD_ANALOGUE_POS),
        _ => None,
    };
    std::array::from_fn(|i| {
        let slot = match 1u16 << i {
            bit::L1 => Some(4),
            bit::L2 => Some(5),
            bit::R1 => Some(6),
            bit::R2 => Some(7),
            _ => None,
        };
        one(&rec.digital[i]).or_else(|| slot.and_then(|s| one(&rec.analogue[s])))
    })
}

impl Pad {
    /// Display text of a pad bit for the prompt token pass: the pad's glyph while a pad drives port 0, else
    /// the keyboard + mouse set of the current form ("<L SHIFT>").
    pub fn button_name(&self, bit: u16) -> Option<String> {
        let i = bit.trailing_zeros() as usize;
        if i >= 16 {
            return None;
        }
        if self.present && !self.kbm
            && let Some(c) = self.glyphs[i]
        {
            return Some(c.to_string());
        }
        let (kind, a) = self.bindings.sets[self.form as usize].raw[i];
        tf_core::prompts::kbm_name(kind, a)
    }
}

/// DirectInput scan code (DIK_*) -> key.
fn dik(code: u8) -> Option<KeyCode> {
    use KeyCode as K;
    const DIGITS: [K; 10] = [K::Digit1, K::Digit2, K::Digit3, K::Digit4, K::Digit5, K::Digit6, K::Digit7, K::Digit8, K::Digit9, K::Digit0];
    const FN: [K; 10] = [K::F1, K::F2, K::F3, K::F4, K::F5, K::F6, K::F7, K::F8, K::F9, K::F10];
    Some(match code {
        0x01 => K::Escape,
        0x02..=0x0b => DIGITS[usize::from(code - 0x02)],
        0x0c => K::Minus,
        0x0d => K::Equal,
        0x0e => K::Backspace,
        0x0f => K::Tab,
        0x10 => K::KeyQ,
        0x11 => K::KeyW,
        0x12 => K::KeyE,
        0x13 => K::KeyR,
        0x14 => K::KeyT,
        0x15 => K::KeyY,
        0x16 => K::KeyU,
        0x17 => K::KeyI,
        0x18 => K::KeyO,
        0x19 => K::KeyP,
        0x1a => K::BracketLeft,
        0x1b => K::BracketRight,
        0x1c => K::Enter,
        0x1d => K::ControlLeft,
        0x1e => K::KeyA,
        0x1f => K::KeyS,
        0x20 => K::KeyD,
        0x21 => K::KeyF,
        0x22 => K::KeyG,
        0x23 => K::KeyH,
        0x24 => K::KeyJ,
        0x25 => K::KeyK,
        0x26 => K::KeyL,
        0x27 => K::Semicolon,
        0x28 => K::Quote,
        0x29 => K::Backquote,
        0x2a => K::ShiftLeft,
        0x2b => K::Backslash,
        0x2c => K::KeyZ,
        0x2d => K::KeyX,
        0x2e => K::KeyC,
        0x2f => K::KeyV,
        0x30 => K::KeyB,
        0x31 => K::KeyN,
        0x32 => K::KeyM,
        0x33 => K::Comma,
        0x34 => K::Period,
        0x35 => K::Slash,
        0x36 => K::ShiftRight,
        0x37 => K::NumpadMultiply,
        0x38 => K::AltLeft,
        0x39 => K::Space,
        0x3a => K::CapsLock,
        0x3b..=0x44 => FN[usize::from(code - 0x3b)],
        0x45 => K::NumLock,
        0x46 => K::ScrollLock,
        0x47 => K::Numpad7,
        0x48 => K::Numpad8,
        0x49 => K::Numpad9,
        0x4a => K::NumpadSubtract,
        0x4b => K::Numpad4,
        0x4c => K::Numpad5,
        0x4d => K::Numpad6,
        0x4e => K::NumpadAdd,
        0x4f => K::Numpad1,
        0x50 => K::Numpad2,
        0x51 => K::Numpad3,
        0x52 => K::Numpad0,
        0x53 => K::NumpadDecimal,
        0x56 => K::IntlBackslash,
        0x57 => K::F11,
        0x58 => K::F12,
        0x9c => K::NumpadEnter,
        0x9d => K::ControlRight,
        0xb5 => K::NumpadDivide,
        0xb7 => K::PrintScreen,
        0xb8 => K::AltRight,
        0xc5 => K::Pause,
        0xc7 => K::Home,
        0xc8 => K::ArrowUp,
        0xc9 => K::PageUp,
        0xcb => K::ArrowLeft,
        0xcd => K::ArrowRight,
        0xcf => K::End,
        0xd0 => K::ArrowDown,
        0xd1 => K::PageDown,
        0xd2 => K::Insert,
        0xd3 => K::Delete,
        0xdb => K::SuperLeft,
        0xdc => K::SuperRight,
        0xdd => K::ContextMenu,
        _ => return None,
    })
}

/// Byte path 0x65c8b0 for a 16-bit channel value: X = b - 128, Y = 128 - b, / 128 (dead zone 0).
fn byte_axis(w: i32, y: bool) -> f32 {
    let b = (w.clamp(-32767, 32767) + 0x8000) >> 8;
    (if y { 128 - b } else { b - 128 }) as f32 / 128.0
}

/// A key-driven stick axis (ramp value in [-1, 1], up / right positive) through the byte path; the
/// native Y channel is negative for up.
fn key_axis(v: f32, y: bool) -> f32 {
    let w = (v * 32767.0) as i32;
    byte_axis(if y { -w } else { w }, y)
}

/// Mouse mode 0 (ground schemes): w = clamp(8 trunc(n (2s)^2)).
fn mouse_mode0(n: i32, s: f32, y: bool) -> f32 {
    let v = (n as f32 * 4.0 * s * s).trunc() as i32;
    byte_axis(v.saturating_mul(8), y)
}

/// Item evaluations per frame of the mode-2 steps 1-3 [INFERRED: both stick halves are items on the
/// same axis, input-and-combat-open.md 1.4].
const MODE2_PASSES: usize = 2;

/// Mouse mode 2 (flight scheme): accumulator += trunc(n (2s)^2) / 256; per item: clamp +-256, idle
/// timer while |d k| < 5, after 0.5 s idle return toward 0; v = trunc(acc), dead band 32, full at 128.
fn mouse_mode2(acc: &mut f32, idle: &mut f32, n: i32, s: f32, dt: f32, y: bool) -> f32 {
    let dk = (n as f32 * 4.0 * s * s).trunc();
    *acc += dk / 256.0;
    for _ in 0..MODE2_PASSES {
        *acc = acc.clamp(-256.0, 256.0);
        if dk.abs() < 5.0 {
            *idle += dt;
        } else {
            *idle = 0.0;
        }
        if *idle > 0.5 {
            let a = *acc;
            *acc = if a > 0.0 && a < 128.0 {
                a - 1.0
            } else if a >= 128.0 || a <= -128.0 {
                a - a / 128.0
            } else if a < 0.0 {
                a + 1.0
            } else {
                a
            };
        }
    }
    let v = acc.trunc() as i32;
    let w = if v >= 32 {
        ((v - 31) as f32 * 32512.0 / 96.0) as i32
    } else if v <= -32 {
        ((v + 32) as f32 * 32512.0 / 96.0) as i32
    } else {
        0
    };
    byte_axis(w, y)
}

/// Keyboard + mouse pad record (controls.md 3, 4.5): buttons by the form's set, key axes ramped
/// 0.1 s to full and back (both keys held cancel), byte chain with dead zone 0, mouse on the look axes.
fn keyboard_mouse(pad: &mut Pad, keys: &mut ButtonInput<KeyCode>, held_keys: &[KeyCode], buttons: &[MouseButton], delta: Vec2, wheel: bool, dt: f32) {
    pad.present = true;
    pad.kbm = true;
    let form = pad.form;
    let on = |s: &Src| match s {
        Src::Key(k) => held_keys.contains(k),
        Src::Mouse(b) => buttons.contains(b),
        Src::WheelUp => wheel,
    };
    let bindings = pad.bindings.clone();
    let set = &bindings.sets[form as usize];
    let held = set.buttons.iter().filter(|(_, s)| on(s)).fold(0u16, |w, (b, _)| w | b);
    for (i, chan) in set.axes.iter().enumerate() {
        let target = match chan {
            Chan::Keys { neg, pos } => held_keys.contains(pos) as u8 as f32 - held_keys.contains(neg) as u8 as f32,
            _ => 0.0,
        };
        let step = dt / 0.1;
        let v = pad.ramp[i];
        pad.ramp[i] = if target > v { (v + step).min(target) } else { (v - step).max(target) };
    }
    // Mouse counts this frame (integer, the remainder carried; +y = toward the user).
    let total = delta + pad.mouse_frac;
    let n = total.trunc();
    pad.mouse_frac = total - n;
    let (nx, ny) = (n.x as i32, n.y as i32);
    pad.mouse_sensitivity = set.mouse_sensitivity;
    let s = f32::from(pad.mouse_sensitivity.clamp(1, 10));
    if pad.mouse_scheme != Some(form) {
        pad.mouse_scheme = Some(form);
        pad.mouse_acc = [0.0; 2];
        pad.mouse_idle = [0.0; 2];
    }
    // Channels LX, LY, RX, RY: key pairs through the ramp, mouse axes in mode 0 (ground schemes) or the
    // mode-2 virtual stick (air scheme; per mouse axis), Y channels through the inverted byte path.
    let mut v = [0.0f32; 4];
    for (i, chan) in set.axes.iter().enumerate() {
        let y = i % 2 == 1;
        v[i] = match *chan {
            Chan::None => 0.0,
            Chan::Keys { .. } => key_axis(pad.ramp[i], y),
            Chan::Mouse { axis, neg } => {
                let n = [nx, ny][axis] * if neg { -1 } else { 1 };
                if form == Form::Air {
                    let Pad { mouse_acc, mouse_idle, .. } = &mut *pad;
                    mouse_mode2(&mut mouse_acc[axis], &mut mouse_idle[axis], n, s, dt, y)
                } else {
                    mouse_mode0(n, s, y)
                }
            }
        };
    }
    pad.left = Vec2::new(v[0], v[1]);
    pad.right = Vec2::new(v[2], v[3]);
    pad.prev = pad.held;
    pad.held = held;
    pad.press = pad.held & !pad.prev;
    pad.release = pad.prev & !pad.held;
    let want = keys_for(form, pad.held);
    // Rewrite the lab key input: the bound keys mean only what the native set says.
    let had = std::mem::take(&mut pad.pressed_keys);
    let mut touched: Vec<KeyCode> = bindings.bound();
    touched.extend(had.iter().copied());
    touched.extend(want.iter().copied());
    touched.sort_by_key(|k| format!("{k:?}"));
    touched.dedup();
    for k in touched {
        let desired = want.contains(&k);
        let was = had.contains(&k);
        keys.reset(k);
        if desired {
            keys.press(k);
            if was {
                keys.clear_just_pressed(k);
            }
        } else if was {
            keys.press(k);
            keys.clear_just_pressed(k);
            keys.release(k);
        }
    }
    pad.pressed_keys = want;
}

fn apply(pad: &mut Pad, keys: &mut ButtonInput<KeyCode>, want: Vec<KeyCode>) {
    let had = std::mem::take(&mut pad.pressed_keys);
    for k in &had {
        if !want.contains(k) {
            keys.release(*k);
        }
    }
    for k in &want {
        if !had.contains(k) {
            keys.press(*k);
        }
    }
    pad.pressed_keys = want;
}

/// Native actions -> the testbed's action keys (controls.md 2.2 robot, 5.1 car, 5.2 air).
fn keys_for(form: Form, held: u16) -> Vec<KeyCode> {
    match form {
        Form::Robot => [
            (bit::RLEFT, KeyCode::KeyJ),  // X: attack (jump slam in the air)
            (bit::RRIGHT, KeyCode::KeyE), // B: grab / pickup / throw
            (bit::RDOWN, KeyCode::Space), // A: jump
            (bit::RUP, KeyCode::KeyT),    // Y: transform
            (bit::L2, KeyCode::KeyL),     // LT: block
            (bit::R2, KeyCode::KeyU),     // RT: fire weapon 1
            (bit::R1, KeyCode::KeyI),     // RB: fire weapon 2
            (bit::L1, KeyCode::KeyO),     // LB: lock-on [LAB: the lab aim key]
        ]
        .iter()
        .filter(|(b, _)| held & b != 0)
        .map(|(_, k)| *k)
        .collect(),
        Form::Car => [
            (bit::RDOWN, KeyCode::KeyW),     // A: accelerate
            (bit::RLEFT, KeyCode::KeyS),     // X: brake / reverse
            (bit::L2, KeyCode::Space),       // LT: handbrake
            (bit::L1, KeyCode::ShiftLeft),   // LB: boost
            (bit::RRIGHT, KeyCode::KeyH),    // B: horn
            (bit::RUP, KeyCode::KeyT),       // Y: transform
            (bit::R2, KeyCode::KeyU),        // RT: fire
            (bit::R1, KeyCode::KeyI),        // RB: fire
        ]
        .iter()
        .filter(|(b, _)| held & b != 0)
        .map(|(_, k)| *k)
        .collect(),
        Form::Air => [
            (bit::RDOWN, KeyCode::ShiftLeft), // A: boost
            (bit::RUP, KeyCode::KeyT),        // Y: transform
            (bit::R2, KeyCode::KeyU),         // RT: fire
            (bit::R1, KeyCode::KeyI),         // RB: fire
        ]
        .iter()
        .filter(|(b, _)| held & b != 0)
        .map(|(_, k)| *k)
        .collect(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Headless input only. Exercise the Bevy device path before the synthetic pad override.
    fn input_base() -> App {
        let mut app = App::new();
        app.add_plugins((bevy::time::TimePlugin, bevy::input::InputPlugin))
            .init_resource::<crate::actor::Control>()
            .init_resource::<Pad>()
            .add_systems(PreUpdate, (configure, gather).after(bevy::input::InputSystems));
        app
    }

    fn input_app() -> App {
        let mut app = input_base();
        app.add_systems(Update, update);
        app
    }

    #[test]
    fn every_controller_button_maps_to_its_own_bit() {
        use GamepadButton::*;
        let in_bit_order = [
            LeftTrigger2, RightTrigger2, LeftTrigger, RightTrigger, North, East, South, West,
            Select, LeftThumb, RightThumb, Start, DPadUp, DPadRight, DPadDown, DPadLeft,
        ];
        for (i, button) in in_bit_order.into_iter().enumerate() {
            assert_eq!(record_taps(&PadRecord::xbox360(""), |b| b == button), 1 << i, "{button:?}");
        }
    }

    #[test]
    fn buffered_taps_do_not_transfer_to_another_controller() {
        use bevy::input::gamepad::{RawGamepadButtonChangedEvent, RawGamepadEvent};
        let mut app = input_base();
        app.add_systems(FixedPreUpdate, update)
            .insert_resource(bevy::time::TimeUpdateStrategy::ManualDuration(std::time::Duration::ZERO));
        let old = app.world_mut().spawn(Gamepad::default()).id();
        app.update();
        app.world_mut().write_message(RawGamepadEvent::Button(RawGamepadButtonChangedEvent::new(old, GamepadButton::North, 1.0)));
        app.update();
        assert_eq!(app.world().resource::<Pad>().pending, Some((old, bit::RUP)));
        app.world_mut().despawn(old);
        app.world_mut().spawn(Gamepad::default());
        app.world_mut().run_schedule(FixedPreUpdate);
        let pad = app.world().resource::<Pad>();
        assert_eq!((pad.held, pad.press, pad.pending), (0, 0, None));
    }

    #[test]
    fn quick_tap_between_fixed_ticks_reaches_the_next_tick_once() {
        use bevy::input::gamepad::{RawGamepadButtonChangedEvent, RawGamepadEvent};
        use bevy::time::TimeUpdateStrategy;
        let mut app = input_base();
        app.insert_resource(TimeUpdateStrategy::ManualDuration(std::time::Duration::ZERO))
            .add_systems(FixedPreUpdate, update);
        let id = app.world_mut().spawn(Gamepad::default()).id();
        app.update();
        // Two render frames, neither with a simulation tick.
        for value in [1.0, 0.0] {
            for button in [GamepadButton::South, GamepadButton::RightThumb, GamepadButton::RightTrigger2] {
                app.world_mut().write_message(RawGamepadEvent::Button(RawGamepadButtonChangedEvent::new(id, button, value)));
            }
            app.update();
        }
        let mask = bit::RDOWN | bit::R3 | bit::R2;
        for expected in [(mask, mask, 0), (0, 0, mask), (0, 0, 0)] {
            app.world_mut().run_schedule(FixedPreUpdate);
            let pad = app.world().resource::<Pad>();
            assert_eq!((pad.held, pad.press, pad.release), expected);
            let keys = app.world().resource::<ButtonInput<KeyCode>>();
            assert_eq!(keys.pressed(KeyCode::Space), expected.0 != 0);
            assert_eq!(keys.pressed(KeyCode::KeyU), expected.0 != 0);
        }
    }

    #[test]
    fn bevy_pad_shapes_sticks_and_tracks_trigger_edges() {
        let mut app = input_app();
        let mut g = Gamepad::default();
        g.analog_mut().set(GamepadAxis::LeftStickX, 0.125);
        g.analog_mut().set(GamepadAxis::RightStickX, std::f32::consts::FRAC_1_SQRT_2);
        g.analog_mut().set(GamepadAxis::RightStickY, -std::f32::consts::FRAC_1_SQRT_2);
        g.analog_mut().set(GamepadButton::LeftTrigger2, 63.0 / 255.0);
        g.analog_mut().set(GamepadButton::RightTrigger2, 64.0 / 255.0);
        let id = app.world_mut().spawn(g).id();
        app.update();
        let pad = app.world().resource::<Pad>();
        assert_eq!(pad.left, Vec2::ZERO);
        // Full down reads -125/128 through the native -LY byte ([Observed] CAM-11 live capture).
        assert_eq!(pad.right, Vec2::new(127.0, -125.0) / 128.0);
        assert_eq!((pad.held, pad.press, pad.release), (bit::R2, bit::R2, 0));
        assert!(app.world().resource::<ButtonInput<KeyCode>>().pressed(KeyCode::KeyU));
        app.world_mut().get_mut::<Gamepad>(id).unwrap().analog_mut().set(GamepadAxis::LeftStickX, 0.126);
        app.update();
        let pad = app.world().resource::<Pad>();
        assert_eq!(pad.left.x, 1.0 / 128.0);
        assert_eq!((pad.held, pad.press, pad.release), (bit::R2, 0, 0));
        app.world_mut().get_mut::<Gamepad>(id).unwrap().analog_mut().set(GamepadButton::RightTrigger2, 0.0);
        app.update();
        let pad = app.world().resource::<Pad>();
        assert_eq!((pad.held, pad.press, pad.release), (0, 0, bit::R2));
        assert!(!app.world().resource::<ButtonInput<KeyCode>>().pressed(KeyCode::KeyU));
    }

    #[test]
    #[ignore = "requires a connected gamepad"]
    fn connected_gamepad_reaches_pad_resource() {
        // TF_MAPPINGS=path checks the pad against a Mappings.dat (as the testbed loads it).
        let mut app = input_app();
        app.add_plugins(bevy::gilrs::GilrsPlugin);
        let bindings = Bindings::load(false);
        eprintln!("bindings: {}", bindings.source);
        app.world_mut().resource_mut::<Pad>().bindings = std::sync::Arc::new(bindings);
        for _ in 0..60 {
            app.update();
            let pad = app.world().resource::<Pad>();
            if pad.present {
                assert!(!pad.kbm && pad.synthetic.is_none());
                let from_file = pad.record_source.starts_with("file record");
                assert!(from_file || pad.dead_zone == 16, "{} {}", pad.dead_zone, pad.record_source);
                assert!(pad.left.is_finite() && pad.right.is_finite());
                assert!(!pad.record_source.is_empty());
                eprintln!("pad record: {} (dead zone {})", pad.record_source, pad.dead_zone);
                return;
            }
            std::thread::sleep(std::time::Duration::from_millis(16));
        }
        panic!("Bevy did not receive a gamepad");
    }

    /// CAM-11 live comparison: log what the port reads from the physical pad (Unix time, both sticks after
    /// the native chain, held word) to TF_PADLOG for TF_PADLOG_SECONDS, while research/scripts/live_padcmp.py
    /// records the original game's pad record from the same pad; padcmp_report.py aligns the two by time.
    #[test]
    #[ignore = "requires a connected gamepad and TF_PADLOG"]
    fn connected_gamepad_log() {
        use std::io::Write;
        let path = std::env::var("TF_PADLOG").expect("TF_PADLOG output path");
        let seconds: f64 = std::env::var("TF_PADLOG_SECONDS").ok().and_then(|s| s.parse().ok()).unwrap_or(150.0);
        let mut out = std::io::BufWriter::new(std::fs::File::create(&path).expect("create TF_PADLOG"));
        writeln!(out, "epoch,present,lx,ly,rx,ry,held").unwrap();
        let mut app = input_app();
        app.add_plugins(bevy::gilrs::GilrsPlugin);
        let start = std::time::Instant::now();
        let mut rows = 0u64;
        let mut seen = false;
        while start.elapsed().as_secs_f64() < seconds {
            app.update();
            let pad = app.world().resource::<Pad>();
            seen |= pad.present;
            let epoch = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_secs_f64();
            writeln!(out, "{epoch:.4},{},{},{},{},{},{}", pad.present as u8, pad.left.x, pad.left.y, pad.right.x, pad.right.y, pad.held).unwrap();
            rows += 1;
            std::thread::sleep(std::time::Duration::from_millis(4));
        }
        out.flush().unwrap();
        assert!(seen && rows > 0, "no gamepad reached the Pad resource");
    }

    #[test]
    fn default_records_are_the_native_sets() {
        use KeyCode as K;
        let b = Bindings::default();
        let robot = &b.sets[0];
        assert!(robot.buttons.contains(&(bit::L2, Src::Key(K::ShiftLeft))));
        assert!(robot.buttons.contains(&(bit::R1, Src::Mouse(MouseButton::Right))));
        assert!(robot.buttons.contains(&(bit::RUP, Src::WheelUp)));
        assert_eq!(robot.axes[..2], [Chan::Keys { neg: K::KeyA, pos: K::KeyD }, Chan::Keys { neg: K::KeyS, pos: K::KeyW }]);
        assert_eq!(robot.axes[2..], [Chan::Mouse { axis: 0, neg: false }, Chan::Mouse { axis: 1, neg: false }]);
        assert_eq!((b.sets[1].buttons.len(), b.sets[1].axes[1]), (14, Chan::None));
        assert_eq!(b.sets[2].axes[0], Chan::Mouse { axis: 0, neg: false });
        let mut bound = b.bound();
        bound.sort_by_key(|k| format!("{k:?}"));
        let mut old = vec![K::KeyW, K::KeyA, K::KeyS, K::KeyD, K::Space, K::ShiftLeft, K::KeyQ, K::KeyE, K::KeyR, K::CapsLock];
        old.sort_by_key(|k| format!("{k:?}"));
        assert_eq!(bound, old);
    }

    #[test]
    fn mappings_file_replaces_a_scheme() {
        use tf_formats::mappings::{Record, KEYBOARD_MOUSE};
        let mut analogue = [Binding::default(); 8];
        // Robot rebound to the arrows: LX = Left / Right, LY = Up (record negative) / Down.
        analogue[0] = Binding { kind: kind::KEY_ANALOGUE_PAIR, a: 0xcb, b: 0xcd };
        analogue[1] = Binding { kind: kind::KEY_ANALOGUE_PAIR, a: 0xc8, b: 0xd0 };
        analogue[4] = Binding { kind: kind::PAD_ANALOGUE_POS, a: 4, b: 0 };
        let mut digital = [Binding::default(); 16];
        digital[6] = Binding { kind: kind::KEY_DIGITAL, a: 0x9d, b: 0 };
        let r = Record { name: "KeyboardMouse".into(), device: KEYBOARD_MOUSE, dead_zone: 0, mouse_sensitivity: 8, scheme: 0, analogue, digital };
        let b = Bindings::from_file(&mappings::write(&[r]), "test");
        assert_eq!(b.sets[0].axes[..2], [Chan::Keys { neg: KeyCode::ArrowLeft, pos: KeyCode::ArrowRight }, Chan::Keys { neg: KeyCode::ArrowDown, pos: KeyCode::ArrowUp }]);
        assert_eq!((b.sets[0].buttons.clone(), b.sets[0].mouse_sensitivity), (vec![(bit::RDOWN, Src::Key(KeyCode::ControlRight))], 8));
        assert_eq!(b.skipped.len(), 1, "{:?}", b.skipped);
        assert_eq!(b.sets[1], Bindings::default().sets[1]);
        assert!(b.source.contains("schemes [0]"));
        assert!(Bindings::from_file(b"VPAM\x0a\0\0\0", "old").source.contains("version 10"));
    }

    #[test]
    fn dead_zone_and_scale() {
        // Inside the 16 dead zone: 0; full deflection: 127/128.
        assert_eq!(axis(0.1, 16), 0.0);
        assert!((axis(1.0, 16) - 127.0 / 128.0).abs() < 1e-6);
        assert!((axis(-1.0, 16) + 127.0 / 128.0).abs() < 1e-6);
        // Just past the dead zone the output starts near zero (rescaled), not at 16/128.
        let v = axis(17.5 / 128.0, 16);
        assert!(v > 0.0 && v < 0.03, "{v}");
    }

    fn user_like_record() -> tf_formats::mappings::Record {
        // A robot-scheme Controls-menu record shaped like the one the game used live 2026-12-21 (built here,
        // not copied): LB on L2, RT / LT as the R2 / L1 slots, LT also the L1 channel, Back on SELECT, stick
        // clicks and D-pad unbound, dead zone 32, stored under the game's id 045E:02FF.
        let pos = |a: u8| Binding { kind: kind::PAD_ANALOGUE_POS, a, b: a };
        let mut rec = PadRecord::xbox360("");
        rec.digital[0] = Binding { kind: kind::PAD_DIGITAL, a: 4, b: 0 };
        rec.digital[1] = Binding { kind: kind::PAD_ANALOGUE_POS, a: 7, b: 0 };
        rec.digital[2] = Binding { kind: kind::PAD_ANALOGUE_POS, a: 6, b: 0 };
        rec.digital[9] = Binding::default();
        rec.digital[10] = Binding::default();
        for d in &mut rec.digital[12..] {
            *d = Binding::default();
        }
        rec.analogue[4] = pos(6);
        rec.analogue[5] = Binding::default();
        tf_formats::mappings::Record { name: "Controller (Xbox One For Windows)".into(), device: 0x02ff_045e, dead_zone: 32, mouse_sensitivity: 0, scheme: 0, analogue: rec.analogue, digital: rec.digital }
    }

    /// A car-scheme record for the same pad: RT on RDOWN (accelerate), D-pad pair steering.
    fn user_like_car_record() -> tf_formats::mappings::Record {
        let mut r = user_like_record();
        r.scheme = 1;
        r.digital = [Binding::default(); 16];
        r.digital[6] = Binding { kind: kind::PAD_ANALOGUE_POS, a: 7, b: 0 };
        r.analogue = [Binding::default(); 8];
        r.analogue[0] = Binding { kind: kind::PAD_ANALOGUE_PAIR, a: 0x83, b: 0x81 };
        r
    }

    #[test]
    fn file_pad_record_drives_buttons_triggers_and_dead_zone() {
        let b = Bindings::from_file(&tf_formats::mappings::write(&[user_like_record()]), "test");
        assert_eq!(b.pads.len(), 1);
        // Bevy reports the pad as 045E:02DD; the game's lookup uses 045E:02FF.
        let rec = b.pad_record(Some(0x045e), Some(0x02dd), Form::Robot);
        assert!(rec.source.starts_with("file record 0x02ff045e scheme 0"), "{}", rec.source);
        assert_eq!(rec.dead_zone, 32);
        let mut ramp = [0.0; 8];
        let press = |i: usize| {
            let mut r = RawPad::default();
            r.buttons[i] = true;
            r
        };
        // LB -> L2, Back -> SELECT, stick clicks and D-pad -> nothing, A -> RDOWN ([Observed] in robot form).
        assert_eq!(map_record(&rec, &press(4), &mut ramp, 1.0 / 60.0).0, bit::L2);
        assert_eq!(map_record(&rec, &press(6), &mut ramp, 1.0 / 60.0).0, bit::SELECT);
        assert_eq!(map_record(&rec, &press(8), &mut ramp, 1.0 / 60.0).0, 0);
        assert_eq!(map_record(&rec, &press(9), &mut ramp, 1.0 / 60.0).0, 0);
        assert_eq!(map_record(&rec, &press(0), &mut ramp, 1.0 / 60.0).0, bit::RDOWN);
        let hat = RawPad { hat: [true, false, false, false], ..RawPad::default() };
        assert_eq!(map_record(&rec, &hat, &mut ramp, 1.0 / 60.0).0, 0);
        let rt = RawPad { axes: [0, 0, 0, 0, 0, 0, 0, 255 * 128], ..RawPad::default() };
        assert_eq!(map_record(&rec, &rt, &mut ramp, 1.0 / 60.0).0, bit::R2);
        // LT byte 64 sets L1 through its analogue channel; 63 does not ([Observed] live threshold).
        let lt = |v: i32| RawPad { axes: [0, 0, 0, 0, 0, 0, v * 128, 0], ..RawPad::default() };
        assert_eq!(map_record(&rec, &lt(64), &mut ramp, 1.0 / 60.0).0, bit::L1);
        assert_eq!(map_record(&rec, &lt(63), &mut ramp, 1.0 / 60.0).0, 0);
        // Dead zone 32: raw LX 8211 -> 1/128 and 9189 -> 5/128, full up 1.0, full down -125/128 (live values).
        let st = |lx: i32, ly: i32| {
            let r = RawPad { axes: [lx, -ly.max(-32767), 0, 0, 0, 0, 0, 0], ..RawPad::default() };
            channels_to_sticks(map_record(&rec, &r, &mut [0.0; 8], 0.0).1, rec.dead_zone).0
        };
        assert_eq!(st(8211, 0).x, 1.0 / 128.0);
        assert_eq!(st(9189, 0).x, 5.0 / 128.0);
        assert_eq!(st(0, 32767).y, 1.0);
        assert_eq!(st(0, -32768).y, -125.0 / 128.0);
    }

    #[test]
    fn prompt_button_names() {
        // 360 record: LB / B glyphs, LT from the analogue L2 channel (axis 6); keyboard sets "<NAME>".
        let g = record_glyphs(&PadRecord::xbox360("t"));
        assert_eq!(g[bit::L1.trailing_zeros() as usize], Some('\u{535}'));
        assert_eq!(g[bit::L2.trailing_zeros() as usize], Some('\u{537}'));
        assert_eq!(g[bit::R2.trailing_zeros() as usize], Some('\u{538}'));
        assert_eq!(g[bit::RRIGHT.trailing_zeros() as usize], Some('\u{532}'));
        assert_eq!(g[bit::RDOWN.trailing_zeros() as usize], Some('\u{531}'));
        let mut pad = Pad::default();
        assert_eq!(pad.button_name(bit::L1).as_deref(), Some("<MIDDLE MOUSE>"));
        assert_eq!(pad.button_name(bit::L2).as_deref(), Some("<L SHIFT>"));
        assert_eq!(pad.button_name(bit::RRIGHT).as_deref(), Some("<Q>"));
        pad.form = Form::Car;
        assert_eq!(pad.button_name(bit::L1).as_deref(), Some("<L SHIFT>"));
        pad.present = true;
        pad.glyphs = g;
        assert_eq!(pad.button_name(bit::L1).as_deref(), Some("\u{535}"));
    }

    #[test]
    fn pad_record_lookup_order_and_fallback() {
        let b = Bindings::default();
        assert_eq!(b.pad_record(Some(0x045e), Some(0x028e), Form::Robot), PadRecord::xbox360("built-in Xbox 360 record 0x028e045e"));
        let other = b.pad_record(Some(0x045e), Some(0x02dd), Form::Robot);
        assert!(other.source.starts_with("no record for 0x02ff045e"), "{}", other.source);
        assert_eq!((other.dead_zone, other.digital), (16, PadRecord::xbox360("").digital));
        let unknown = b.pad_record(Some(0x046d), Some(0xc21d), Form::Robot);
        assert!(unknown.source.starts_with("no record for 0xc21d046d"), "{}", unknown.source);
        // A file record for a 360 id replaces the built-in one (file table before the built-in table).
        let mut r = user_like_record();
        r.device = 0x028e_045e;
        let b = Bindings::from_file(&tf_formats::mappings::write(&[r]), "test");
        assert_eq!(b.pad_record(Some(0x045e), Some(0x028e), Form::Robot).dead_zone, 32);
    }

    /// Replays a live capture (research/scripts/live_padcmp.py CSV: raw XInput x_* and the game's held word)
    /// through map_record with the records of a Mappings.dat, for scheme 0 (robot) and 3 (menu); a row
    /// matches when a computed word from the last 40 ms equals the game's.
    #[test]
    #[ignore = "requires TF_PADCMP_CSV and TF_MAPPINGS"]
    fn capture_replay_matches_the_game_held_word() {
        let csv = std::fs::read_to_string(std::env::var("TF_PADCMP_CSV").expect("TF_PADCMP_CSV")).unwrap();
        let file = std::fs::read(std::env::var("TF_MAPPINGS").expect("TF_MAPPINGS")).unwrap();
        let records = tf_formats::mappings::parse(&file).unwrap();
        let id = game_device_id(0x02dd_045e);
        let rec = |scheme: i16| {
            let r = records.iter().find(|r| r.device == id && r.scheme == scheme).expect("record");
            PadRecord { dead_zone: i32::from(r.dead_zone), analogue: r.analogue, digital: r.digital, source: String::new() }
        };
        // TF_PADCMP_SCHEMES=0,1,2 (default 0,3: robot and menu, as in the game captures).
        let list = std::env::var("TF_PADCMP_SCHEMES").unwrap_or_else(|_| "0,3".into());
        let schemes: Vec<(i16, PadRecord)> = list.split(',').map(|v| v.trim().parse::<i16>().unwrap()).map(|s| (s, rec(s))).collect();
        let mut lines = csv.lines();
        let head: Vec<&str> = lines.next().unwrap().split(',').collect();
        let col = |n: &str| head.iter().position(|h| *h == n).unwrap();
        let (t, xb, lt, rt, lx, ly, rx, ry, gh) = (col("t"), col("x_buttons"), col("x_lt"), col("x_rt"), col("x_lx"), col("x_ly"), col("x_rx"), col("x_ry"), col("g_held"));
        // XInput wButtons -> RawPad buttons A B X Y LB RB Back Start LS RS, hat up right down left.
        const XB: [u32; 10] = [0x1000, 0x2000, 0x4000, 0x8000, 0x100, 0x200, 0x20, 0x10, 0x40, 0x80];
        const XH: [u32; 4] = [0x1, 0x8, 0x2, 0x4];
        let mut recent: std::collections::VecDeque<(f64, Vec<u16>)> = Default::default();
        let (mut rows, mut none) = (0usize, 0usize);
        let mut by = vec![0usize; schemes.len()];
        let mut misses = Vec::new();
        for line in lines {
            let f: Vec<&str> = line.split(',').collect();
            if f.len() < head.len() || f[gh].is_empty() {
                continue;
            }
            let n = |i: usize| f[i].parse::<i64>().unwrap();
            let b = n(xb) as u32;
            // Sticks through circle -> square like RawPad::from_gamepad (axis-bound slots read the squared values).
            let sq = |x: i64, y: i64| circle_to_square(Vec2::new(x as f32 / 32767.0, y.max(-32767) as f32 / 32767.0));
            let i16v = |v: f32| (v.clamp(-1.0, 1.0) * 32767.0) as i32;
            let (l, r) = (sq(n(lx), n(ly)), sq(n(rx), n(ry)));
            let raw = RawPad {
                axes: [i16v(l.x), -i16v(l.y), 0, i16v(r.x), -i16v(r.y), 0, n(lt) as i32 * 128, n(rt) as i32 * 128],
                buttons: XB.map(|m| b & m != 0),
                hat: XH.map(|m| b & m != 0),
            };
            let now: f64 = f[t].parse().unwrap();
            let words: Vec<u16> = schemes.iter().map(|(_, r)| map_record(r, &raw, &mut [0.0; 8], 0.0).0).collect();
            recent.push_back((now, words.clone()));
            while recent.front().is_some_and(|(s, _)| now - s > 0.040) {
                recent.pop_front();
            }
            let game = n(gh) as u16;
            let hit: Vec<bool> = (0..schemes.len()).map(|k| recent.iter().any(|(_, w)| w[k] == game)).collect();
            rows += 1;
            for (k, h) in hit.iter().enumerate() {
                by[k] += usize::from(*h);
            }
            if !hit.iter().any(|h| *h) {
                none += 1;
                if misses.len() < 8 {
                    misses.push(format!("t {now:.3} buttons {b:#06x} lt {} rt {} recorded {game:#06x} computed {words:#06x?}", n(lt), n(rt)));
                }
            }
        }
        let per: Vec<String> = schemes.iter().zip(&by).map(|((s, _), c)| format!("scheme {s} {c}")).collect();
        eprintln!("{rows} rows: no scheme {none}; {}", per.join(", "));
        for m in &misses {
            eprintln!("  miss {m}");
        }
        assert!(rows > 0);
        assert!(none * 1000 <= rows, "more than 0.1% of rows match no scheme");
    }

    #[test]
    fn pad_record_follows_the_scheme_of_the_form() {
        let b = Bindings::from_file(&tf_formats::mappings::write(&[user_like_car_record(), user_like_record()]), "test");
        let rt = RawPad { axes: [0, 0, 0, 0, 0, 0, 0, 255 * 128], ..RawPad::default() };
        let robot = b.pad_record(Some(0x045e), Some(0x02dd), Form::Robot);
        let car = b.pad_record(Some(0x045e), Some(0x02dd), Form::Car);
        assert!(car.source.starts_with("file record 0x02ff045e scheme 1"), "{}", car.source);
        assert_eq!(map_record(&robot, &rt, &mut [0.0; 8], 1.0 / 60.0).0, bit::R2);
        assert_eq!(map_record(&car, &rt, &mut [0.0; 8], 1.0 / 60.0).0, bit::RDOWN);
        // D-pad right steers through the car record's pair channel; the robot record leaves it unbound.
        let right = RawPad { hat: [false, true, false, false], ..RawPad::default() };
        assert!(map_record(&car, &right, &mut [0.0; 8], 1.0 / 60.0).1[0] > 0);
        assert_eq!(map_record(&robot, &right, &mut [0.0; 8], 1.0 / 60.0).1[0], 0);
        // No air record in the file: the lookup falls through like the game's (no built-in record for 02FF).
        let air = b.pad_record(Some(0x045e), Some(0x02dd), Form::Air);
        assert!(air.source.starts_with("no record for 0x02ff045e"), "{}", air.source);
    }

    #[test]
    fn button_pair_channel_ramps_over_a_tenth_of_a_second() {
        let mut rec = PadRecord::xbox360("");
        rec.analogue[0] = Binding { kind: kind::PAD_ANALOGUE_PAIR, a: 0x83, b: 0x81 };
        let mut raw = RawPad::default();
        raw.hat[1] = true;
        let mut ramp = [0.0; 8];
        let dt = 1.0 / 60.0;
        let first = map_record(&rec, &raw, &mut ramp, dt).1[0];
        assert!(first > 5000 && first < 6000, "{first}");
        for _ in 0..5 {
            map_record(&rec, &raw, &mut ramp, dt);
        }
        assert_eq!(map_record(&rec, &raw, &mut ramp, dt).1[0], 32767);
    }

    #[test]
    fn y_axis_follows_the_native_negated_byte() {
        // [Observed] live capture: full up 1.0, full down -125/128, full left -127/128 (d = 16).
        assert_eq!(axis_y(1.0, 16), 1.0);
        assert_eq!(axis_y(-1.0, 16), -125.0 / 128.0);
        assert_eq!(axis(-1.0, 16), -127.0 / 128.0);
        assert_eq!(axis_y(0.1, 16), 0.0);
    }

    #[test]
    fn keyboard_ramp_and_sets() {
        let mut pad = Pad { native_keys: true, ..Pad::default() };
        let mut keys = ButtonInput::<KeyCode>::default();
        // W held: LY ramps to full in 0.1 s; E = X (attack -> lab J); E is not passed through as E.
        for _ in 0..3 {
            keyboard_mouse(&mut pad, &mut keys, &[KeyCode::KeyW, KeyCode::KeyE], &[], Vec2::ZERO, false, 0.05);
        }
        assert_eq!(pad.left.y, 1.0, "{:?}", pad.left);
        assert!(pad.held & bit::RLEFT != 0);
        assert!(keys.pressed(KeyCode::KeyJ) && !keys.pressed(KeyCode::KeyE) && !keys.pressed(KeyCode::KeyW));
        // Both A and D: the accumulator cancels.
        keyboard_mouse(&mut pad, &mut keys, &[KeyCode::KeyA, KeyCode::KeyD], &[], Vec2::ZERO, false, 0.05);
        assert_eq!(pad.left.x, 0.0);
        // Car set: W = A button (lab W accelerate), Space = handbrake.
        pad.form = Form::Car;
        keyboard_mouse(&mut pad, &mut keys, &[KeyCode::KeyW, KeyCode::Space], &[MouseButton::Left], Vec2::ZERO, false, 0.05);
        assert!(pad.held & bit::RDOWN != 0 && pad.held & bit::L2 != 0 && pad.held & bit::R2 != 0);
        assert!(keys.pressed(KeyCode::KeyW) && keys.pressed(KeyCode::Space) && keys.pressed(KeyCode::KeyU));
    }

    #[test]
    fn mouse_byte_path() {
        // input-and-combat-open.md 1.3 at s = 5.
        let x = |n| mouse_mode0(n, 5.0, false) * 128.0;
        let y = |n| mouse_mode0(n, 5.0, true) * 128.0;
        assert_eq!([x(1), x(-1), x(2), x(-2), x(10), x(-10), x(40), x(-40), x(41), x(-41)], [3.0, -4.0, 6.0, -7.0, 31.0, -32.0, 125.0, -125.0, 127.0, -128.0]);
        // Mouse up (n < 0) = stick up.
        assert_eq!([y(-1), y(1), y(-41), y(41)], [4.0, -3.0, 128.0, -127.0]);
        assert_eq!([mouse_mode0(1, 1.0, false), mouse_mode0(-1, 1.0, false) * 128.0], [0.0, -1.0]);
        // Mode 2: dead band 82 counts at s = 5 (acc 32.03 -> 1/128), 81 counts stay 0.
        let (mut a, mut i) = (0.0, 0.0);
        assert_eq!(mouse_mode2(&mut a, &mut i, 81, 5.0, 0.016, false), 0.0);
        let (mut a, mut i) = (0.0, 0.0);
        assert_eq!(mouse_mode2(&mut a, &mut i, 82, 5.0, 0.016, false) * 128.0, 1.0);
        // Idle return after 0.5 s (two passes per frame: 0.25 s of frames).
        let (mut a, mut i) = (20.0, 0.0);
        for _ in 0..20 {
            mouse_mode2(&mut a, &mut i, 0, 5.0, 0.016, false);
        }
        assert!(a < 20.0 && a > 0.0, "{a}");
    }

    #[test]
    fn square_mapping_full_diagonal() {
        let d = std::f32::consts::FRAC_1_SQRT_2;
        let s = circle_to_square(Vec2::new(d, d));
        assert!(s.x > 0.99 && s.y > 0.99);
        assert_eq!(circle_to_square(Vec2::new(0.5, 0.0)), Vec2::new(0.5 * 32767.0 / 32768.0, 0.0));
    }
}
