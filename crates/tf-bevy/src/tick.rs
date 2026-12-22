//! Fixed simulation tick, independent of the display frame rate.
//!
//! The original game steps its gameplay with the measured frame time, so its physics and handling
//! change with the frame rate (research/notes/car-live.md); above 60 fps they go wrong (speeds, physics,
//! climbing), and 30 fps is the accurate setting. The port runs every gameplay
//! system in `FixedUpdate` at a fixed [`tick_hz`]: [`PLAY_HZ`] = 30 (the original at 30 fps) in play,
//! however fast the screen refreshes; the display rate only changes how smooth the picture is.
//! Autotests keep [`AUTOTEST_HZ`] = 60: their timelines count 60 Hz frames and the native-code oracles
//! ran at h = 1/60. `TF_TICK_HZ=N` overrides either (the code steps with the tick's dt, like the game).
//!
//! * Input: keyboard / mouse-button edges and mouse motion / wheel are collected every frame and
//!   handed to the next tick, so no press is lost (frames without a tick) or doubled (frames with two).
//!   During a tick the world's `ButtonInput` resources hold the tick's view; between ticks the frame's.
//! * Drawing: every entity whose `Transform` the tick writes is drawn between its last two tick states
//!   (blend factor = the fixed clock's overstep), and skeletal poses blend the same way in
//!   `character::publish_model`. Teleports (> [`SNAP_DISTANCE`] in one tick) are not blended.
//!   Autotests advance one tick per frame and draw the latest state (factor 1), as before.
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
use bevy::platform::collections::HashMap;
use bevy::prelude::*;
use std::hash::Hash;
use std::time::Duration;

/// Simulation rate in play (ticks per second): the original at its accurate 30 fps.
pub const PLAY_HZ: f64 = 30.0;
/// Simulation rate of the scripted autotests (their timelines are written in 60 Hz frames).
pub const AUTOTEST_HZ: f64 = 60.0;

static TICK_RATE: std::sync::RwLock<Option<f64>> = std::sync::RwLock::new(None);

/// The testbed's rate: `TF_TICK_HZ`, else [`PLAY_HZ`] in play, [`AUTOTEST_HZ`] in autotests.
pub fn choose_tick_hz(autotest: bool) -> f64 {
    std::env::var("TF_TICK_HZ")
        .ok()
        .and_then(|v| v.parse::<f64>().ok())
        .filter(|v| (10.0..=240.0).contains(v))
        .unwrap_or(if autotest { AUTOTEST_HZ } else { PLAY_HZ })
}

/// Sets the simulation rate (the plugin, once at startup).
pub fn set_tick_hz(hz: f64) {
    *TICK_RATE.write().unwrap() = Some(hz);
}

/// The simulation rate chosen at startup.
pub fn tick_hz() -> f64 {
    TICK_RATE.read().unwrap().expect("tick rate set at startup (set_tick_hz)")
}
/// A tick moving an entity farther than this is a teleport: draw it at the new place at once.
pub const SNAP_DISTANCE: f32 = 25.0;

pub fn tick_duration() -> Duration {
    Duration::from_secs_f64(1.0 / tick_hz())
}

/// The kill slow motion (tf_core::slowmo) and the game clock it scales: every tick advances the
/// slow-motion record by the real tick time and gives the simulation `tick x scale` as its delta (the
/// original at the tick's frame rate with its frame-rate override 0x718828).
#[derive(Resource)]
pub struct GameClock {
    pub slowmo: tf_core::slowmo::SlowMo,
    pub time: Time,
}

impl Default for GameClock {
    fn default() -> Self {
        Self { slowmo: tf_core::slowmo::SlowMo::default(), time: Time::default() }
    }
}

/// A host-given game step for this tick (a session replay: the recorded native dt, which already holds the game's
/// slow motion). None: the tick's own time through the slow motion.
#[derive(Resource, Default)]
pub struct TickOverride(pub Option<f32>);

/// FixedFirst: step the slow motion with the real tick and hand the tick the scaled game clock.
pub fn game_clock(mut clock: ResMut<GameClock>, mut time: ResMut<Time>, forced: Res<TickOverride>) {
    let raw = time.delta();
    let scale = clock.slowmo.update(raw.as_secs_f32());
    let step = match forced.0 {
        Some(dt) => std::time::Duration::from_secs_f32(dt.max(0.0)),
        None if scale == 1.0 => raw,
        None => raw.mul_f32(scale),
    };
    clock.time.advance_by(step);
    *time = clock.time;
}

/// FixedLast: arm the slow motion from this tick's kill feedback (player and AI actors).
pub fn collect_slowmo(
    mut clock: ResMut<GameClock>,
    mut control: ResMut<super::actor::Control>,
    mut ai: ResMut<super::actors::AiActors>,
) {
    let mut requests = std::mem::take(&mut control.slowmo_requests);
    for a in &mut ai.actors {
        requests.append(&mut a.control.slowmo_requests);
    }
    for p in requests {
        clock.slowmo.arm(p);
    }
}

/// Blend factor between the previous and the latest tick for drawing (1 = latest tick only).
#[derive(Resource)]
pub struct RenderAlpha {
    pub value: f32,
    /// Interpolation on (interactive play; `TF_INTERP=0` turns it off; autotests draw the latest tick).
    pub enabled: bool,
}

impl RenderAlpha {
    pub fn new(enabled: bool) -> Self {
        Self { value: 1.0, enabled }
    }
}

/// Frame input waiting for the next tick, and the tick's own button state between ticks.
#[derive(Resource, Default)]
pub struct TickInput {
    keys: ButtonInput<KeyCode>,
    mouse: ButtonInput<MouseButton>,
    pending_keys: Vec<(KeyCode, bool)>,
    pending_mouse: Vec<(MouseButton, bool)>,
    pending_motion: Vec2,
    pending_scroll: Vec2,
    frame_motion: Vec2,
    frame_scroll: Vec2,
    /// Ticks run and frames drawn (readout).
    pub ticks: u64,
    pub frames: u64,
}

/// Edges in the order they happened this frame (a release-then-press shows as pressed + both edges).
fn edges<T: Copy + Eq + Hash + Send + Sync + 'static>(b: &ButtonInput<T>, out: &mut Vec<(T, bool)>) {
    for k in b.get_just_released() {
        if b.pressed(*k) {
            out.push((*k, false));
        }
    }
    for k in b.get_just_pressed() {
        out.push((*k, true));
    }
    for k in b.get_just_released() {
        if !b.pressed(*k) {
            out.push((*k, false));
        }
    }
}

/// PreUpdate, after Bevy's input systems: queue this frame's input for the next tick.
pub fn gather(
    keys: Res<ButtonInput<KeyCode>>,
    mouse: Res<ButtonInput<MouseButton>>,
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    mut tick: ResMut<TickInput>,
) {
    let t = &mut *tick;
    edges(&keys, &mut t.pending_keys);
    edges(&mouse, &mut t.pending_mouse);
    t.pending_motion += motion.delta;
    t.pending_scroll += scroll.delta;
    t.frames += 1;
}

/// FixedFirst: the tick's input view (edges since the last tick; held state carried tick to tick).
pub fn begin(
    mut tick: ResMut<TickInput>,
    mut keys: ResMut<ButtonInput<KeyCode>>,
    mut mouse: ResMut<ButtonInput<MouseButton>>,
    mut motion: ResMut<AccumulatedMouseMotion>,
    mut scroll: ResMut<AccumulatedMouseScroll>,
) {
    let t = &mut *tick;
    t.keys.clear();
    for (k, down) in t.pending_keys.drain(..) {
        if down { t.keys.press(k) } else { t.keys.release(k) }
    }
    t.mouse.clear();
    for (b, down) in t.pending_mouse.drain(..) {
        if down { t.mouse.press(b) } else { t.mouse.release(b) }
    }
    std::mem::swap(&mut *keys, &mut t.keys);
    std::mem::swap(&mut *mouse, &mut t.mouse);
    t.frame_motion = std::mem::replace(&mut motion.delta, std::mem::take(&mut t.pending_motion));
    t.frame_scroll = std::mem::replace(&mut scroll.delta, std::mem::take(&mut t.pending_scroll));
    t.ticks += 1;
}

/// FixedLast: keep the tick's button state for the next tick and give the frame its own back.
pub fn end(
    mut tick: ResMut<TickInput>,
    mut keys: ResMut<ButtonInput<KeyCode>>,
    mut mouse: ResMut<ButtonInput<MouseButton>>,
    mut motion: ResMut<AccumulatedMouseMotion>,
    mut scroll: ResMut<AccumulatedMouseScroll>,
) {
    let t = &mut *tick;
    std::mem::swap(&mut *keys, &mut t.keys);
    std::mem::swap(&mut *mouse, &mut t.mouse);
    motion.delta = t.frame_motion;
    scroll.delta = t.frame_scroll;
}

/// Tick states of every entity the simulation moves: (previous tick, latest tick).
#[derive(Resource, Default)]
pub struct Interp {
    map: HashMap<Entity, (Transform, Transform)>,
}

/// FixedFirst: put the true (latest tick) transforms back before the tick reads or writes them.
pub fn restore(mut interp: ResMut<Interp>, mut q: Query<&mut Transform>) {
    interp.map.retain(|e, (_, cur)| match q.get_mut(*e) {
        Ok(mut t) => {
            if *t != *cur {
                *t = *cur;
            }
            true
        }
        Err(_) => false,
    });
}

/// FixedLast: the latest tick becomes the previous one; record what this tick moved.
pub fn snapshot(mut interp: ResMut<Interp>, q: Query<(Entity, &Transform), (Changed<Transform>, Without<Node>)>) {
    for (prev, cur) in interp.map.values_mut() {
        *prev = *cur;
    }
    for (e, t) in &q {
        match interp.map.get_mut(&e) {
            Some((prev, cur)) => {
                *cur = *t;
                if prev.translation.distance(t.translation) > SNAP_DISTANCE {
                    *prev = *t;
                }
            }
            None => {
                interp.map.insert(e, (*t, *t));
            }
        }
    }
}

/// After the fixed loop: how far the clock is into the next tick.
pub fn alpha(fixed: Res<Time<Fixed>>, mut alpha: ResMut<RenderAlpha>) {
    alpha.value = if alpha.enabled { fixed.overstep_fraction().clamp(0.0, 1.0) } else { 1.0 };
}

pub fn blend(prev: &Transform, cur: &Transform, a: f32) -> Transform {
    Transform {
        translation: prev.translation.lerp(cur.translation, a),
        rotation: prev.rotation.slerp(cur.rotation, a),
        scale: prev.scale.lerp(cur.scale, a),
    }
}

/// PostUpdate, before transform propagation: draw every moved entity between its two tick states.
pub fn apply(alpha: Res<RenderAlpha>, interp: Res<Interp>, mut q: Query<&mut Transform>) {
    if !alpha.enabled {
        return;
    }
    for (e, (prev, cur)) in &interp.map {
        let Ok(mut t) = q.get_mut(*e) else { continue };
        let target = if prev == cur { *cur } else { blend(prev, cur, alpha.value) };
        if *t != target {
            *t = target;
        }
    }
}

/// Pose blend for drawing: componentwise between the two tick matrices (keeps the native shear; the
/// shrink of a componentwise rotation blend is second order in the per-tick angle).
pub fn blend_matrix(prev: &Mat4, cur: &Mat4, a: f32) -> Mat4 {
    if a >= 1.0 {
        return *cur;
    }
    Mat4::from_cols(
        prev.x_axis.lerp(cur.x_axis, a),
        prev.y_axis.lerp(cur.y_axis, a),
        prev.z_axis.lerp(cur.z_axis, a),
        prev.w_axis.lerp(cur.w_axis, a),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn edges_keep_order() {
        let mut b = ButtonInput::<KeyCode>::default();
        // Tap inside one frame: pressed then released.
        b.press(KeyCode::KeyE);
        b.release(KeyCode::KeyE);
        let mut out = Vec::new();
        edges(&b, &mut out);
        assert_eq!(out, vec![(KeyCode::KeyE, true), (KeyCode::KeyE, false)]);
        // Re-press inside one frame: released then pressed.
        let mut b = ButtonInput::<KeyCode>::default();
        b.press(KeyCode::KeyW);
        b.clear();
        b.release(KeyCode::KeyW);
        b.press(KeyCode::KeyW);
        let mut out = Vec::new();
        edges(&b, &mut out);
        assert_eq!(out, vec![(KeyCode::KeyW, false), (KeyCode::KeyW, true)]);
    }

    #[test]
    fn blend_endpoints() {
        let a = Transform::from_xyz(0.0, 0.0, 0.0);
        let b = Transform::from_xyz(2.0, 0.0, 0.0).with_rotation(Quat::from_rotation_y(0.5));
        assert_eq!(blend(&a, &b, 0.0).translation, a.translation);
        assert!((blend(&a, &b, 1.0).translation - b.translation).length() < 1e-6);
        assert!((blend(&a, &b, 0.5).translation.x - 1.0).abs() < 1e-6);
        let m = blend_matrix(&a.to_matrix(), &b.to_matrix(), 1.0);
        assert_eq!(m, b.to_matrix());
    }
}

/// Last (LAB probe `TF_FRAME_LOG=path`): one line per drawn frame with the virtual time, the drawn root
/// of the player model and the drawn camera position, to check that motion is spread evenly over
/// frames at any display rate.
pub fn frame_log(
    time: Res<Time<Virtual>>,
    alpha: Res<RenderAlpha>,
    preview: Res<super::character::Preview>,
    globals: Query<&GlobalTransform>,
    cameras: Query<&GlobalTransform, With<Camera3d>>,
    mut file: Local<Option<std::fs::File>>,
) {
    use std::io::Write;
    let Some(path) = std::env::var_os("TF_FRAME_LOG") else { return };
    let f = file.get_or_insert_with(|| std::fs::File::create(&path).expect("TF_FRAME_LOG"));
    let root = preview.root.and_then(|r| globals.get(r).ok()).map_or(Vec3::NAN, |g| g.translation());
    let cam = cameras.iter().next().map_or(Vec3::NAN, |g| g.translation());
    let _ = writeln!(f, "{:.6} {:.4} {} {} {} {} {} {}", time.elapsed_secs_f64(), alpha.value, root.x, root.y, root.z, cam.x, cam.y, cam.z);
}

