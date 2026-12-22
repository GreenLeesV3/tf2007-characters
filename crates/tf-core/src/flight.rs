//! Air forms (helicopters and jets): the player air frame 0x46a0a0 from the body read-back to the
//! body write-back (private vehicle-physics.md section 8; decoded instruction by instruction from
//! the jet model 0x441010, heli model 0x4400c0, boost 0x42cd80, player probe 0x42d1d0 and attitude
//! 0x41b830/0x42c690 + 0x41b4b0). Arithmetic follows the native operation order in f32 (the game
//! runs x87 at 24-bit precision), checked frame by frame against emulated native frames
//! (`tf-tool flight-suite`). Per-frame terms that the original applies without dt (thrust, strafe,
//! drag, decel) stay frame-rate dependent on purpose.
//!
//! Host boundary: the rigid bodies. Natively P and V are read back from the air sphere body
//! (A+0x344, 1000 kg, radius 5 m jets / 9 m helis) at frame start, and written to it at frame end
//! (velocity (V.x, (P.y - body.y)/dt, V.z), zero vertical velocity at the ceiling). The physics
//! step between frames, the probe ray and the ceiling level table are host inputs; the lock-on target is an input
//! (AirInput::lock_target). Spline mode and AI are out of scope here; the alternate pad scheme (global 0x770720) is
//! never written in the PC build (VEH-10).
use crate::rotation::sine_table_single;
use glam::Vec3;

// Native float constants by bit pattern.
const SPEED_FLOOR: f32 = f32::from_bits(0x400f_05b0); // 2.2347 (5 mph)
const CLIMB_SPEED_FLOOR: f32 = f32::from_bits(0x4132_c71d); // 11.1736 (25 mph)
const CLIMB_SPEED_SCALE: f32 = f32::from_bits(0x3c92_746b); // 0.0178778
const ANGLE_DEGREES: f32 = f32::from_bits(0x3bb4_0000); // 360 / 65536
const DEGREES_ANGLE: f32 = f32::from_bits(0x4336_0b61); // 65536 / 360
const MPH_SCALE: f32 = f32::from_bits(0x3db7_49fc); // 1 / 11.1736

/// Per-type constants from the native air builders (air-builders.txt; byte offsets in A).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AirSpec {
    pub native_type: u32,
    /// A+0xa2d bit 5: jet model 0x441010, else heli model 0x4400c0.
    pub jet: bool,
    /// +0x22c floor clearance above the probed ground.
    pub floor_clearance: f32,
    /// +0x230 climb accumulator limit (jet visuals / spline).
    pub climb_limit: f32,
    /// +0x234 / +0x238 climb and dive rates.
    pub climb_rate: f32,
    pub dive_rate: f32,
    /// +0x23c minimum forward speed (jets; 0 = none).
    pub min_forward: f32,
    /// +0x240 pitch from forward speed, +0x244 bank scale.
    pub pitch_from_speed: f32,
    pub bank_scale: f32,
    /// +0x248 / +0x24c quadratic drag.
    pub drag_forward: f32,
    pub drag_lateral: f32,
    /// +0x254 / +0x258 thrust and brake gains (per frame).
    pub thrust_gain: f32,
    pub brake_gain: f32,
    /// +0x264 normal and +0x260 boost top speed (Tb := Tn when the builder leaves it 0).
    pub top_normal: f32,
    pub top_boost: f32,
    /// +0x268 reverse speed limit.
    pub reverse_limit: f32,
    /// +0x270 maximum yaw rate (deg/s).
    pub max_yaw_rate: f32,
    /// +0x274 / +0x278 pitch clamp, +0x27c bank clamp (deg).
    pub pitch_min: f32,
    pub pitch_max: f32,
    pub bank_max: f32,
    /// +0x110..0x118 render pivot.
    pub pivot: Vec3,
}

const fn spec(
    native_type: u32, jet: bool, rates: [f32; 4], min_forward: f32, attitude: [f32; 2], drag: [f32; 2],
    gains: [f32; 2], top: [f32; 2], reverse_limit: f32, limits: [f32; 3], pivot_y: f32,
) -> AirSpec {
    AirSpec {
        native_type, jet, floor_clearance: rates[0], climb_limit: rates[1], climb_rate: rates[2],
        dive_rate: rates[3], min_forward, pitch_from_speed: attitude[0], bank_scale: attitude[1],
        drag_forward: drag[0], drag_lateral: drag[1], thrust_gain: gains[0], brake_gain: gains[1],
        top_normal: top[0], top_boost: top[1], reverse_limit, max_yaw_rate: 120.0, pitch_min: limits[0],
        pitch_max: limits[1], bank_max: limits[2], pivot: Vec3::new(0.0, pivot_y, 0.0),
    }
}

const BLACKOUT: AirSpec = spec(
    33, false, [20.0, 100.0, 50.0, 20.0], 0.0, [1.0, 1.0], [0.0002, 0.005], [2.0, 2.0], [71.511108, 134.083328],
    40.224998, [-8.0, 20.0, 45.0], 3.5,
);
const TRIPLEC: AirSpec = spec(
    32, false, [20.0, 10.0, 5.0, 2.5], 0.0, [1.0, 1.0], [0.001, 0.0005], [1.0, 0.5], [223.472229, 223.472229],
    8.938889, [-8.0, 20.0, 45.0], 3.3,
);
const STARSCREAM: AirSpec = spec(
    38, true, [20.0, 100.0, 50.0, 20.0], 41.565834, [0.0, 1.0], [0.0002, 0.005], [2.0, 2.0], [71.511108, 223.472229],
    18.771667, [-45.0, 45.0, 80.0], 0.0,
);
const MEGATRON: AirSpec = spec(
    40, true, [15.0, 100.0, 50.0, 20.0], 41.565834, [0.0, 1.0], [0.0002, 0.005], [2.0, 2.0], [71.511108, 223.472229],
    18.771667, [-45.0, 45.0, 80.0], 0.0,
);
const DRONE_MIG: AirSpec = spec(
    42, true, [20.0, 20.0, 20.0, 10.0], 0.0, [0.0, 1.5], [0.0005, 0.0005], [2.0, 0.5], [223.472229, 223.472229],
    8.938889, [0.0, 0.0, 70.0], 0.0,
);

/// Air spec by native DDRIVETYPE.
pub fn for_type(native_type: u32) -> Option<AirSpec> {
    Some(match native_type {
        33 => BLACKOUT,
        32 => TRIPLEC,
        38 => STARSCREAM,
        40 => MEGATRON,
        // G1 Megatron's alternate form uses type 52, measured equal to type 40.
        52 => AirSpec { native_type: 52, ..MEGATRON },
        42 => DRONE_MIG,
        _ => return None,
    })
}

/// Air-form spec for a vehicle-form definition (character -> DDRIVETYPE, vehicle-dress.md 5).
pub fn for_vehicle(definition: &str) -> Option<AirSpec> {
    for_type(match definition.to_ascii_lowercase().as_str() {
        "blackoutheli" => 33,
        "triplecheli" => 32,
        "starscreamcar" | "starscream01car" => 38,
        "megatroncar" => 40,
        "g1megatroncar" => 52,
        "dronemigveh" | "dronemig_aveh" => 42,
        _ => return None,
    })
}

/// One frame of player input. Sticks are raw pad values (-1..1); the native flight-model dead
/// zones (globals 0x70f654.. ) are never written, i.e. 0, and the attitude pass applies its own.
#[derive(Debug, Clone, Copy, Default)]
pub struct AirInput {
    /// Left stick X (+0x20): strafe and yaw.
    pub x: f32,
    /// Right stick X (+0x38): yaw.
    pub yaw2: f32,
    /// Left stick Y (+0x24): throttle.
    pub throttle: f32,
    /// Camera pitch, a float in 16-bit angle units ([0x71848c]+0x7c); see `camera_pitch_units`.
    pub camera_pitch: f32,
    /// Boost button held (+0x70) and pressed this frame (+0x78).
    pub boost_held: bool,
    pub boost_pressed: bool,
    /// The player's air form (A+0xa2c bit 2): the barrel-roll double tap reads its stick.
    pub player: bool,
    /// Lock-on (VEH-10): the locked target's position (native frame) when the air form has its lock flag
    /// (A+0xa2c bit 2), the lock latch [0x7134f0] (sampled at frame start) is set and 0x438310 returns a target.
    pub lock_target: Option<Vec3>,
}

/// Camera pitch in degrees to the native 16-bit angle units.
pub fn camera_pitch_units(degrees: f32) -> f32 {
    (f64::from(degrees) * 65536.0 / 360.0) as f32
}

/// The air hull's row 3 that the camera's base point 0x445460 returns in air form (camera.md "CAM-5 air scenarios")
/// [EMU]: the hull render translation 0x42cbd7..0x42ccab rotates about a pivot, so row 3 = P + pivot - pivot R. The
/// helicopter's pivot is (0, 3.5, 0) and its hull rotation is RotX(A+0x294 + pitchExtra) RotZ(bank A+0x28c + roll
/// A+0x32c) in the heading frame, pitchExtra = -0.5 x (the vehicle camera rig's previous pitch, degrees) - 10; at
/// 72 m/s (21 degrees nose down) row 3 sits 0.232 m above and 1.25 m behind P, which is the live +0.28 m eye (VEH-8).
/// Jets have pivot 0: row 3 = P. Native frame; `rig_pitch_units` is the rig's 16-bit pitch.
pub fn hull_row3(state: &AirState, jet: bool, rig_pitch_units: f32) -> Vec3 {
    if jet {
        return state.position;
    }
    let deg = std::f32::consts::PI / 180.0;
    let extra = -0.5 * (rig_pitch_units * (360.0 / 65536.0)) - 10.0;
    let p = (state.pitch + extra) * deg;
    let fwd = Vec3::new(state.heading.x, 0.0, state.heading.z).normalize_or(Vec3::Z);
    let right = Vec3::Y.cross(fwd);
    let up1 = Vec3::Y * p.cos() + fwd * p.sin();
    let b = (state.bank + state.barrel_roll) * deg;
    let up = up1 * b.cos() - right * (HULL_BANK_SIGN * b.sin());
    state.position + Vec3::Y * 3.5 - up * 3.5
}

/// Bank direction of the hull rebuild in [`hull_row3`] (checked against the oracle's banked frames by
/// `tf-tool camera-replay` on native-camera-oracle-air.json).
pub const HULL_BANK_SIGN: f32 = 1.0;

/// The request one [`ai_avoid`] call hands the host sweep (native frame).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AvoidRequest {
    /// Pprev + (0, -3, 0).
    pub origin: Vec3,
    /// Unit step direction, or (0, -1, 0) for a step of at most 1 mm.
    pub dir: Vec3,
    /// |step|, or 1.0 for a step of at most 1 mm.
    pub len: f32,
    /// 6.0 (request +0x2c).
    pub radius: f32,
}

/// AI air avoidance 0x42bd10 (ai-vehicles.md "AI-10 avoidance oracle") [EMU: the oracle's spec matches all 267 native
/// calls bit for bit], AI flyers only (not the player, `A_air+0xa2c & 4`), after the frame's motion: the step
/// m = P - Pprev (A+0x150 - A+0x210) is swept as a radius-6 sphere from Pprev - 3 m (world sweep 0x61fe60, mode 3,
/// group mask 1). `sweep(request)` returns the centre travel d and the contact normal only when d < len strictly.
/// Hit: P snaps back to the contact when d > 0, then gains the tangential part of the whole step; d < 0 raises the
/// climb by -d; V = n dt; the contact timer A+0x328 += dt (cap 0.2); climb A+0x2b0 += 10 dt. Miss: timer -= dt
/// (floor 0); climb += 10 dt only while the timer is >= 0.2, else -= 50 dt. Climb clamped to [0, 100]; it raises the
/// follower's goal (ScriptedGoal::climb). The look point A+0x130 = P + H is not modelled here.
pub fn ai_avoid(state: &mut AirState, dt: f32, sweep: impl FnOnce(&AvoidRequest) -> Option<(f32, Vec3)>) -> AvoidRequest {
    let (p, pp) = (state.position, state.previous_position);
    let m = Vec3::new(p.x - pp.x, p.y - pp.y, p.z - pp.z);
    let mut len = ((m.z * m.z + m.y * m.y) + m.x * m.x).sqrt();
    let u = if len > 0.001 {
        let inv = 1.0 / len;
        Vec3::new(m.x * inv, m.y * inv, m.z * inv)
    } else {
        len = 1.0;
        Vec3::new(0.0, -1.0, 0.0)
    };
    let request = AvoidRequest { origin: Vec3::new(pp.x, -3.0 + pp.y, pp.z), dir: u, len, radius: 6.0 };
    let mut climb = state.climb_smooth;
    match sweep(&request).filter(|(d, _)| *d < len) {
        None => {
            let t = state.avoid_timer - dt;
            state.avoid_timer = if t > 0.0 { t } else { 0.0 };
            climb = if state.avoid_timer >= 0.2 { dt * 10.0 + climb } else { climb - dt * 50.0 };
        }
        Some((d, n)) => {
            state.avoid_hits += 1;
            let mut q = state.position;
            if d > 0.0 {
                q = Vec3::new(pp.x + u.x * d, pp.y + u.y * d, pp.z + u.z * d);
            }
            let k = (m.z * n.z + m.y * n.y) + m.x * n.x;
            q = Vec3::new((m.x - n.x * k) + q.x, (m.y - n.y * k) + q.y, (m.z - n.z * k) + q.z);
            state.position = q;
            if d < 0.0 {
                climb -= d;
            }
            state.velocity = Vec3::new(n.x * dt, n.y * dt, n.z * dt);
            let t = dt + state.avoid_timer;
            state.avoid_timer = if t < 0.2 { t } else { 0.2 };
            climb = dt * 10.0 + climb;
        }
    }
    state.climb_smooth = if !(climb >= 0.0) { 0.0 } else if climb > 100.0 { 100.0 } else { climb };
    request
}

/// Scripted goal 0x41c250 (ai-vehicles.md 3.1): `A_air+0xa2d & 4`, goal +0x1f0, arrival +0x200, speed
/// +0x2f8 (mph). While set the kinematic follower 0x41aed0 replaces the flight model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScriptedGoal {
    pub goal: Vec3,
    pub arrival: Vec3,
    pub speed_mph: f32,
    /// A_air+0x300 HeightOffset (bombing run module +0xb0; 0 for every character flyer) and +0x2b0 the AI
    /// avoidance climb (0..100, 0x42bd10; 0 in the open lab) [Observed, AI-10].
    pub height_offset: f32,
    pub climb: f32,
    /// A_air+0x324 LookAtBias (bombing run module +0xac; 1.0 in all four shipped runs): when > 0 it replaces the
    /// goal / arrival weight and sets tau = 2.0.
    pub look_bias: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AirState {
    /// AI scripted goal (None for the player).
    pub scripted: Option<ScriptedGoal>,
    /// P A+0x150 and V A+0x170 (V.y is zero at frame start: the body read-back clears it).
    pub position: Vec3,
    pub velocity: Vec3,
    /// Horizontal unit heading H A+0x1c0.
    pub heading: Vec3,
    /// Thrust frame F A+0x60 / R A+0x40: last frame's render forward, flattened.
    pub forward: Vec3,
    pub right: Vec3,
    /// Strafe filter (one native global per model).
    pub strafe_filter: f32,
    pub yaw_rate: f32,
    pub top_speed: f32,
    pub min_speed: f32,
    /// Target altitude A+0x164 and the last probed ground height A+0x1a4.
    pub target_y: f32,
    pub ground_y: f32,
    /// Thrust multiplier A+0x304 written by the boost pass (read by the next flight model).
    pub thrust_mult: f32,
    /// A+0xa2d bit 6.
    pub boosting: bool,
    /// Boost fuel used A+0x318, start timer A+0x31c, cooldown A+0x320.
    pub fuel_used: f32,
    pub start_timer: f32,
    pub cooldown: f32,
    /// Jet climb accumulator A+0x2b4 / smoothed A+0x2b0 (visual, spline follower).
    pub climb_acc: f32,
    pub climb_smooth: f32,
    /// Idle timer A+0x2c0.
    pub idle: f32,
    /// Visual attitude in degrees: pitch A+0x294, bank A+0x28c (targets +0x298, +0x290).
    pub pitch: f32,
    pub bank: f32,
    pub pitch_target: f32,
    pub bank_target: f32,
    /// Smoothed velocity change A+0x190 and last velocity A+0x180 (drive the pitch rate).
    pub velocity_change: Vec3,
    pub last_velocity: Vec3,
    /// Start-of-frame |V| A+0x288 and position A+0x210 (read by the jet lean 0x41bb10).
    pub speed: f32,
    pub previous_position: Vec3,
    /// A+0x2ac: the smoothed climb A+0x2b0 as it was before this frame's update [measured by the
    /// oracle replay; the writer was not located statically].
    pub climb_smooth_previous: f32,
    /// Barrel roll (0x42c410 / 0x42c5d0): roll angle A+0x32c (degrees, added to the bank in the render
    /// matrix), roll speed A+0x330 (degrees / s, signed; 0 = not rolling), double-tap timer A+0x338 and the
    /// first tap's stick value A+0x33c.
    pub barrel_roll: f32,
    pub barrel_speed: f32,
    pub barrel_tap_timer: f32,
    pub barrel_tap_value: f32,
    /// Rolls started (each plays the roll sound 0x5bde90: table 0x6b6498 entry A+0x360, at the body,
    /// volume (|x - first tap| + 1) * 0.25, 2.0) [the sound is counted, not played].
    pub barrel_rolls: u32,
    /// AI avoidance contact timer A+0x328 (0x42bd10: +dt per hit frame, capped at 0.2; -dt per miss, floored at 0).
    pub avoid_timer: f32,
    /// AI avoidance hits (counted).
    pub avoid_hits: u32,
}

impl AirState {
    pub fn from_native(position: Vec3, velocity: Vec3, heading: Vec3, min_speed: f32, target_y: f32) -> Self {
        let forward = heading;
        Self {
            scripted: None,
            position, velocity, heading, forward, right: right_of(forward), strafe_filter: 0.0, yaw_rate: 0.0,
            top_speed: 0.0, min_speed, target_y, ground_y: 0.0, thrust_mult: 1.0, boosting: false,
            fuel_used: 0.0, start_timer: 0.0, cooldown: 0.0, climb_acc: 0.0, climb_smooth: 0.0, idle: 0.0,
            pitch: 0.0, bank: 0.0, pitch_target: 0.0, bank_target: 0.0, velocity_change: Vec3::ZERO,
            last_velocity: Vec3::ZERO,
            speed: 0.0,
            previous_position: position,
            climb_smooth_previous: 0.0,
            barrel_roll: 0.0,
            barrel_speed: 0.0,
            barrel_tap_timer: 0.0,
            barrel_tap_value: 0.0,
            barrel_rolls: 0,
            avoid_timer: 0.0,
            avoid_hits: 0,
        }
    }

    /// Activation after a robot -> air transform: robot velocity plus the transform dash
    /// (vehicle-physics.md 8.8, not oracle-checked).
    pub fn activate(spec: &AirSpec, robot_position: Vec3, robot_velocity: Vec3, forward: Vec3) -> Self {
        let heading = forward.with_y(0.0).normalize_or(Vec3::Z);
        let mut velocity = robot_velocity;
        velocity.y = velocity.y.max(-7.0);
        let position = robot_position + Vec3::new(0.0, spec.pivot.y + 1.0, 0.0);
        let velocity = (velocity + heading * 15.0).with_y(0.0);
        let mut s = Self::from_native(position, velocity, heading, spec.min_forward, position.y);
        s.top_speed = spec.top_normal;
        s
    }
}

fn clamp01(v: f32) -> f32 {
    // Native clamps test `< 0` then `> 1` (NaN passes through unchanged).
    if v < 0.0 {
        0.0
    } else if v > 1.0 {
        1.0
    } else {
        v
    }
}

fn clamp(v: f32, lo: f32, hi: f32) -> f32 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

/// 0x4be040: move `current` toward `target` by fraction `t`, at most `max_step`.
fn approach(current: f32, target: f32, t: f32, max_step: f32) -> f32 {
    let d = (target - current) * clamp01(t);
    if d < -max_step {
        -max_step + current
    } else if d > max_step {
        max_step + current
    } else {
        d + current
    }
}

/// 0x6165c0: -1 when the sign bit is set, else 1.
fn sign_bit(v: f32) -> f32 {
    if v.is_sign_negative() { -1.0 } else { 1.0 }
}

/// 0x612700: v * (1 / sqrt((x*x + y*y) + z*z)), zero for a zero vector.
fn normalize(v: Vec3) -> Vec3 {
    let length = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
    let inverse = if length > 0.0 { 1.0 / length } else { 0.0 };
    Vec3::new(inverse * v.x, inverse * v.y, inverse * v.z)
}

/// R = normalize(U x F) with U = +Y.
fn right_of(forward: Vec3) -> Vec3 {
    normalize(Vec3::new(forward.z, 0.0, -forward.x))
}

/// (v.z*a.z + v.y*a.y) + v.x*a.x, the order the air frame uses for vf and vl.
fn dot(v: Vec3, a: Vec3) -> f32 {
    v.z * a.z + v.y * a.y + v.x * a.x
}

/// 0x41ada0 dead-zone remap: sign * clamp01((|v| - dz) / (1 - dz)).
fn dead_zone(v: f32, dz: f32) -> f32 {
    if v < 0.0 {
        let r = (-v - dz) / (1.0 - dz);
        if r < 0.0 { 0.0 * -1.0 } else if r > 1.0 { -1.0 } else { r * -1.0 }
    } else {
        let r = (v - dz) / (1.0 - dz);
        if r < 0.0 { 0.0 } else if r > 1.0 { 1.0 } else { r }
    }
}

/// sign(v) * |v|^10 (0x61e530 pow, zero for zero).
fn stick_curve(v: f32) -> f32 {
    let a = v.abs();
    let p = if a == 0.0 { 0.0 } else { f64::from(a).powf(10.0) as f32 };
    sign_bit(v) * p
}

/// Rotate H about +Y by a truncated 16-bit angle through the native sine table (0x4eeb90 +
/// 0x611d70), then flatten and normalise.
fn turn_heading(h: Vec3, units: i32) -> Vec3 {
    let table = sine_table_single();
    let s = table[((units >> 1) & 0x7fff) as usize];
    let c = table[((units.wrapping_add(0x4000) >> 1) & 0x7fff) as usize];
    let x = s * h.z + 0.0 * h.y + h.x * c + 0.0;
    let z = c * h.z + -s * h.x + 0.0 * h.y + 0.0;
    normalize(Vec3::new(x, 0.0, z))
}

/// Frame-start statistics (0x46a0a0 step 1): |V| = sqrt((x*x + y*y) + z*z), vf = V.F, vl = V.R.
fn stats(state: &AirState) -> (f32, f32, f32) {
    let v = state.velocity;
    let speed = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
    (speed, dot(v, state.forward), dot(v, state.right))
}

/// Flight model (jet 0x441010 / heli 0x4400c0) on start-of-frame statistics.
fn flight_model(state: &mut AirState, spec: &AirSpec, input: &AirInput, ceiling: f32, dt: f32) {
    let (speed, vf, vl) = stats(state);
    let x = input.x;
    let yaw2 = input.yaw2;
    let thr = if state.boosting { 1.0 } else { input.throttle };
    let f = state.forward;
    let r = state.right;
    // Top speed.
    let top_boost = if spec.top_boost == 0.0 { spec.top_normal } else { spec.top_boost };
    let t = if state.boosting { dt * 50.0 + state.top_speed } else { state.top_speed - dt * 25.0 };
    state.top_speed = clamp(t, spec.top_normal, top_boost);
    let inverse = 1.0 / state.top_speed;
    let s1 = clamp01((speed - SPEED_FLOOR) * inverse);
    let s2 = clamp01((vf - SPEED_FLOOR) * inverse);
    // Idle timer.
    if x.abs() >= 0.001 || thr.abs() >= 0.001 {
        state.idle = 5.0;
    } else {
        state.idle -= dt;
    }
    // Thrust against the start-of-frame vf.
    let mut v = state.velocity;
    let gain = if thr < 0.0 { spec.brake_gain } else { spec.thrust_gain };
    let push = Vec3::new(thr * f.x, thr * f.y, thr * f.z);
    let push = Vec3::new(push.x * state.thrust_mult, push.y * state.thrust_mult, push.z * state.thrust_mult);
    let push = Vec3::new(push.x * gain, push.y * gain, push.z * gain);
    v = Vec3::new(push.x + v.x, push.y + v.y, push.z + v.z);
    let cap = if thr < 0.0 {
        (-spec.reverse_limit > vf).then(|| vf + spec.reverse_limit)
    } else {
        (vf > state.top_speed).then(|| vf - state.top_speed)
    };
    if let Some(d) = cap {
        v = Vec3::new(v.x - d * f.x, v.y - d * f.y, v.z - d * f.z);
    }
    // Strafe filter.
    let filter = clamp(x * 0.1 + state.strafe_filter, -1.0, 1.0);
    let amount = (s2 * 0.0 + if spec.jet { 5.0 } else { 10.0 }) * filter;
    let side = Vec3::new(amount * r.x, amount * r.y, amount * r.z);
    v = Vec3::new(side.x + v.x, side.y + v.y, side.z + v.z);
    state.strafe_filter = if x.abs() < 0.1 { filter * if spec.jet { 0.9 } else { 0.5 } } else { filter };
    // Yaw.
    let y = if spec.jet { yaw2 + x } else { x * 0.5 + yaw2 };
    let blend = clamp01(dt * s1 * 30.0);
    let max = spec.max_yaw_rate;
    let target = ((max * 0.5 - max) * blend + max) * y;
    let rate = dt * if spec.jet { 2.25 } else { 15.0 };
    state.yaw_rate = approach(state.yaw_rate, target, rate, 25.0);
    let units = (state.yaw_rate * dt * DEGREES_ANGLE) as i32;
    state.heading = turn_heading(state.heading, units);
    // Lock-on (jet 0x44182a..0x4418ad) [Observed]: H = lerp(H, normalize(target - P), clamp01(15 dt)) (0x401c10 ->
    // 0x6128d0), not renormalised; the direction's vertical lane is zeroed before the normalise [INFERRED lane].
    if let Some(t) = input.lock_target {
        let d = Vec3::new(t.x - state.position.x, 0.0, t.z - state.position.z);
        let len = d.length();
        if len > 0.0 {
            let d = d / len;
            let k = clamp01(dt * 15.0);
            let h = state.heading;
            state.heading = Vec3::new(k * d.x + (1.0 - k) * h.x, k * d.y + (1.0 - k) * h.y, k * d.z + (1.0 - k) * h.z);
        }
    }
    // Minimum forward speed against the start-of-frame vf.
    if spec.jet {
        let m0 = spec.min_forward;
        let wanted = if thr < 0.0 { clamp(thr * m0 * 0.5 + m0, 0.0, m0) } else { m0 };
        let a = clamp01(dt + dt);
        state.min_speed = (wanted - state.min_speed) * a + state.min_speed;
        if m0 != 0.0 && vf < state.min_speed {
            let d = state.min_speed - vf;
            v = Vec3::new(d * f.x + v.x, d * f.y + v.y, d * f.z + v.z);
        }
    } else if spec.min_forward != 0.0 && vf < spec.min_forward {
        let d = spec.min_forward - vf;
        v = Vec3::new(d * f.x + v.x, d * f.y + v.y, d * f.z + v.z);
    }
    // Climb/dive input: camera pitch with a 5-degree dead zone around -5.
    let sp = clamp01((speed.abs() - CLIMB_SPEED_FLOOR) * CLIMB_SPEED_SCALE);
    let e = input.camera_pitch * ANGLE_DEGREES + 5.0;
    let e = if e > 0.0 {
        let d = e - 5.0;
        if d > 0.0 { d } else { 0.0 }
    } else {
        let d = e + 5.0;
        if d < 0.0 { d } else { 0.0 }
    };
    let p = clamp(e * 0.1, -1.0, 1.0);
    let climb = if p < 0.0 { spec.dive_rate } else { spec.climb_rate };
    if spec.jet {
        let mut velocity = p * climb * sp + p * climb * sp;
        if vf >= 0.0 {
            let acc = dt * velocity + state.climb_acc;
            state.climb_acc = if acc < 0.0 { 0.0 } else if acc > spec.climb_limit { spec.climb_limit } else { acc };
        }
        if state.climb_acc >= spec.climb_limit {
            velocity = 0.0;
        }
        let _ = velocity;
        let a = clamp01(dt * 3.0);
        state.climb_smooth = (state.climb_acc - state.climb_smooth) * a + state.climb_smooth;
    }
    // Quadratic drag from the start-of-frame components.
    let d = vf * vf * sign_bit(vf) * spec.drag_forward;
    let l = vl * vl * sign_bit(vl) * spec.drag_lateral;
    let sum = Vec3::new(l * r.x + d * f.x, l * r.y + d * f.y, l * r.z + d * f.z);
    v = Vec3::new(v.x - sum.x, v.y - sum.y, v.z - sum.z);
    // Coasting decel when the throttle is exactly zero (0x401c80 toward zero, t 0.25, max 1).
    if thr.abs() == 0.0 {
        let step = Vec3::new((0.0 - v.x) * 0.25, (0.0 - v.y) * 0.25, (0.0 - v.z) * 0.25);
        let length = (step.z * step.z + step.y * step.y + step.x * step.x).sqrt();
        let step = if length > 1.0 { normalize(step) } else { step };
        v = Vec3::new(step.x + v.x, step.y + v.y, step.z + v.z);
    }
    state.velocity = v;
    // Integrate, then ease altitude toward the clamped target.
    let p_dt = Vec3::new(dt * v.x, dt * v.y, dt * v.z);
    let mut position = Vec3::new(p_dt.x + state.position.x, p_dt.y + state.position.y, p_dt.z + state.position.z);
    let target = p * climb * sp * 0.5 + position.y;
    let floor = spec.floor_clearance + state.ground_y;
    state.target_y = if target < floor { floor } else if target > ceiling { ceiling } else { target };
    let a = clamp01(dt * 3.0);
    position.y = (state.target_y - position.y) * a + position.y;
    state.position = position;
    // Velocity change for the pitch rate, then the look/aim points (not kept here).
    let change = Vec3::new(v.x - state.last_velocity.x, v.y - state.last_velocity.y, v.z - state.last_velocity.z);
    let c = state.velocity_change;
    state.velocity_change = Vec3::new(
        0.5 * change.x + 0.5 * c.x,
        0.5 * c.y + 0.5 * change.y,
        0.5 * c.z + 0.5 * change.z,
    );
    state.last_velocity = v;
}

/// Boost 0x42cd80 (player): start on the press edge, continue while held; 5 s of fuel, then a
/// 5 s cooldown; refills at 0.5/s.
fn boost(state: &mut AirState, input: &AirInput, dt: f32) {
    let button = if state.boosting { input.boost_held } else { input.boost_pressed };
    state.thrust_mult = 1.0;
    if (button || state.start_timer > 0.0) && state.cooldown <= 0.0 {
        if state.fuel_used >= 5.0 {
            // Latch: cooldown starts; the boosting bit is left as it was this frame.
            state.cooldown = 5.0;
        } else {
            if button && !state.boosting {
                state.start_timer = 1.0;
            }
            state.boosting = true;
            state.thrust_mult = 3.5;
            state.fuel_used = dt + state.fuel_used;
        }
    } else {
        state.boosting = false;
    }
    if state.cooldown > 0.0 {
        state.cooldown -= dt;
    } else {
        let used = state.fuel_used - dt * 0.5;
        state.fuel_used = if used > 0.0 { used } else { 0.0 };
    }
    if state.start_timer > 0.0 {
        state.start_timer -= dt;
    }
}

/// Attitude: player pass (jet 0x41b830 / heli 0x42c690) then the shared pass 0x41b4b0.
/// Uses the start-of-frame vf/vl, as the native passes read A+0x2c8/0x2d0.
fn attitude(state: &mut AirState, spec: &AirSpec, input: &AirInput, vf: f32, vl: f32, dt: f32) {
    const K: f32 = MPH_SCALE;
    let clamp_bank = |b: f32| {
        if -spec.bank_max > b {
            -spec.bank_max
        } else if b > spec.bank_max {
            spec.bank_max
        } else {
            b
        }
    };
    let pitch_rate = |state: &AirState| {
        let c = state.velocity_change;
        let length = (c.x * c.x + c.y * c.y + c.z * c.z).sqrt();
        clamp01(clamp(length + length, 1.5, 5.0) * dt)
    };
    if spec.jet {
        let mut pitch = vf * K * 5.0;
        let mut bank = -(vl * K * 10.0);
        let a = dead_zone(input.yaw2, 0.1);
        let b = dead_zone(input.x, 0.1);
        bank -= stick_curve(a) * 100.0;
        bank = (bank - stick_curve(b) * 100.0) * spec.bank_scale;
        pitch = spec.pitch_from_speed * pitch;
        state.bank_target = clamp_bank(bank);
        state.pitch_target = clamp(pitch, spec.pitch_min, spec.pitch_max);
        let rate = pitch_rate(state);
        state.pitch = (state.pitch_target - state.pitch) * rate + state.pitch;
        state.bank = approach(state.bank, state.bank_target, 0.1, dt * 150.0);
    } else {
        let c = dead_zone(input.throttle, 0.1);
        let mut pitch = stick_curve(c) * 50.0 + vf * K * 5.0 + 0.0;
        let mut bank = 0.0 - vl * K * 10.0;
        let a = dead_zone(input.yaw2, 0.8);
        let b = dead_zone(input.x, 0.8);
        bank -= stick_curve(a) * 15.0;
        bank = (bank - stick_curve(b) * 100.0) * spec.bank_scale;
        pitch = spec.pitch_from_speed * pitch;
        state.bank_target = clamp_bank(bank);
        state.pitch_target = clamp(pitch, spec.pitch_min, spec.pitch_max);
        state.pitch = approach(state.pitch, state.pitch_target, 0.1, dt * 120.0);
        state.bank = approach(state.bank, state.bank_target, 0.1, dt * 120.0);
    }
    // Shared pass.
    state.bank_target = clamp_bank(-(vl * K * 10.0 * spec.bank_scale));
    state.pitch_target = clamp(vf * K * 5.0 * spec.pitch_from_speed, spec.pitch_min, spec.pitch_max);
    let rate = pitch_rate(state);
    state.pitch = (state.pitch_target - state.pitch) * rate + state.pitch;
    state.bank = approach(state.bank, state.bank_target, 0.25, dt * 60.0);
}

/// One native player air frame, from the body read-back to the body write-back.
/// `probe_ground_y` is this frame's probe hit (ray from 50 m above P straight down, 550 m), or
/// None for a miss; `ceiling` is the level's absolute ceiling (0x41a650: 250 m, 125 m or 50 m).
pub fn step_native(
    state: &mut AirState, spec: &AirSpec, input: AirInput, probe_ground_y: Option<f32>, ceiling: f32, dt: f32,
) -> Result<(), String> {
    if !dt.is_finite() || dt <= 0.0 {
        return Err("Invalid flight dt".into());
    }
    state.velocity.y = 0.0;
    let (speed, vf, vl) = stats(state);
    state.speed = speed;
    state.previous_position = state.position;
    state.climb_smooth_previous = state.climb_smooth;
    match state.scripted {
        Some(g) => scripted_follow(state, &g, dt),
        None => flight_model(state, spec, &input, ceiling, dt),
    }
    boost(state, &input, dt);
    if let Some(ground) = probe_ground_y {
        state.ground_y = ground;
        let floor = ground + spec.floor_clearance;
        state.target_y = if state.target_y < floor {
            floor
        } else if state.target_y > ceiling {
            ceiling
        } else {
            state.target_y
        };
    }
    attitude(state, spec, &input, vf, vl, dt);
    barrel_roll(state, spec, &input, vf, dt);
    // Orientation 0x42c950: F = flattened render forward, R = U x F, re-orthonormalised.
    let (_, h) = heading_frame(state);
    let (_, cx) = pitch_sin_cos(state, spec, input.camera_pitch);
    let forward = Vec3::new(cx * h.x, 0.0, cx * h.z);
    state.right = right_of(forward);
    state.forward = Vec3::new(-state.right.z, 0.0, state.right.x);
    // Body write-back: V.y = 0.
    state.velocity.y = 0.0;
    if !state.position.is_finite() || !state.velocity.is_finite() {
        return Err("Flight state overflow".into());
    }
    Ok(())
}

/// Barrel roll (vehicle-physics.md 8.6a): the double-tap trigger 0x42c410 (player jets only) then the
/// roll 0x42c5d0 (after the attitude pass, before the orientation).
/// - Trigger: x = left stick X through the 0.1 dead zone (0x41b6e0 -> 0x41ada0). |x| <= 0.9: the tap timer
///   runs down by dt (clamped at 0; at 0 the stored tap value is cleared). |x| > 0.9: when the timer is in
///   (0, 0.3), |x - first tap| < 0.2 and no roll runs, a roll starts at lerp(360, 720, clamp01((vf -
///   40.225) * 0.0044694445)) degrees / s, negative for a push right (x >= 0); then (every pushed frame)
///   the tap value = x and the timer = 0.3.
/// - Roll: while the speed is not 0, roll = approach(roll, +-360, 0.5, dt |speed|); at |roll| >= 359 both
///   are cleared.
fn barrel_roll(s: &mut AirState, spec: &AirSpec, input: &AirInput, vf: f32, dt: f32) {
    if input.player && spec.jet {
        let x = dead_zone(input.x, 0.1);
        if !(x.abs() > 0.9) {
            let t = s.barrel_tap_timer - dt;
            s.barrel_tap_timer = if t > 0.0 { t } else { 0.0 };
            if s.barrel_tap_timer == 0.0 {
                s.barrel_tap_value = 0.0;
            }
        } else {
            let timer = s.barrel_tap_timer;
            if timer > 0.0 && timer < 0.3 && (x - s.barrel_tap_value).abs() < 0.2 && s.barrel_speed == 0.0 {
                let t = (vf - 40.225) * 0.004_469_444_5;
                let t = if t < 0.0 { 0.0 } else if t > 1.0 { 1.0 } else { t };
                let speed = (720.0 - 360.0) * t + 360.0;
                s.barrel_speed = if x < 0.0 { speed } else { -speed };
                s.barrel_rolls += 1;
            }
            s.barrel_tap_value = x;
            s.barrel_tap_timer = 0.3;
        }
    }
    if s.barrel_speed != 0.0 {
        let step = dt * s.barrel_speed;
        s.barrel_roll = if s.barrel_speed > 0.0 {
            approach(s.barrel_roll, 360.0, 0.5, step)
        } else {
            approach(s.barrel_roll, -360.0, 0.5, -step)
        };
        if s.barrel_roll >= 359.0 || s.barrel_roll <= -359.0 {
            s.barrel_roll = 0.0;
            s.barrel_speed = 0.0;
        }
    }
}

/// Yaw lerp 0x419c20 [Observed, AI-10]: integer 16-bit yaws (0x61dd10 of (x, z)), D = (ya - yb) wrapped to i16,
/// new = ya - ftol(D t), the direction from the native sine table (0x4eeb90). So a turn whose step D t is under one
/// unit does not move at all (at 60 Hz with tau 0.5: |D| < 120 units, 0.66 degrees).
fn yaw_lerp(a: Vec3, b: Vec3, t: f32) -> Vec3 {
    let ya = crate::firing::angle_units(a.x, a.z);
    let yb = crate::firing::angle_units(b.x, b.z);
    let d = i32::from(ya.wrapping_sub(yb) as i16);
    let y = ya.wrapping_sub((d as f32 * t) as i32);
    let table = sine_table_single();
    Vec3::new(table[((y >> 1) & 0x7fff) as usize], 0.0, table[((y.wrapping_add(0x4000) >> 1) & 0x7fff) as usize])
}

/// Scripted follower 0x41aed0 (ai-vehicles.md 3.2): a kinematic point chaser. Speed vt = lerp(0, speed,
/// clamp01((hd - 1) 0.02)); P moves toward the goal by clamp01(3 dt) of the gap, at most vt dt; the old
/// momentum decays at 2 / s; the heading turns (yaw only) toward the goal / arrival blend at
/// tau = 0.5 + 1.5 g1^2. The height offsets +0x300 / +0x2b0 and the +0x324 / +0x228 overrides are 0.
pub fn scripted_follow(s: &mut AirState, g: &ScriptedGoal, dt: f32) {
    // Ptgt.y = (+0x300 + +0x2b0) + goal.y (that add order) [Observed, AI-10].
    let goal = Vec3::new(g.goal.x, (g.height_offset + g.climb) + g.goal.y, g.goal.z);
    let g = &ScriptedGoal { goal, ..*g };
    let d = (g.goal - s.position).with_y(0.0);
    let hd = d.length();
    let f = clamp01((hd - 1.0) * 0.02);
    let vt = f * g.speed_mph * 0.4469444;
    let mut step = (g.goal - s.position) * clamp01(3.0 * dt);
    let cap = vt * dt;
    if step.length() > cap {
        step = step.normalize_or_zero() * cap;
    }
    s.position += step;
    s.position += s.velocity * dt;
    let sp = s.velocity.length();
    if sp > 0.0 {
        s.velocity = s.velocity / sp * (sp - (2.0 * dt * sp).min(10.0));
    }
    let g1 = clamp01((vt - 26.81667) * 0.03442176);
    let g2 = clamp01((hd - 50.0) * 0.02);
    let w = if g.look_bias > 0.0 { g.look_bias.clamp(0.0, 1.0) } else { (1.0 - g1) * (1.0 - g2) };
    let dn = if hd > 1e-4 { d / hd } else { s.forward.with_y(0.0).normalize_or(Vec3::Z) };
    let an = (g.arrival - s.position).with_y(0.0).normalize_or(dn);
    let want = yaw_lerp(dn, an, w);
    let tau = if g.look_bias > 0.0 { 2.0 } else { 0.5 + 1.5 * g1 * g1 };
    s.heading = yaw_lerp(s.heading.with_y(0.0).normalize_or(Vec3::Z), want, (tau * dt).min(1.0));
}

/// Sine and cosine of an angle in degrees through truncated 16-bit units and the game's table.
fn sin_cos_degrees(degrees: f32) -> (f32, f32) {
    let table = sine_table_single();
    let units = (degrees * DEGREES_ANGLE) as i32;
    (table[((units >> 1) & 0x7fff) as usize], table[((units.wrapping_add(0x4000) >> 1) & 0x7fff) as usize])
}

/// Render pitch: smoothed pitch plus, for the player helicopter, -0.5 * camera - 10 degrees.
fn pitch_sin_cos(state: &AirState, spec: &AirSpec, camera_pitch: f32) -> (f32, f32) {
    let extra = if spec.jet { 0.0 } else { camera_pitch * ANGLE_DEGREES * -0.5 - 10.0 };
    sin_cos_degrees(extra + state.pitch)
}

/// Heading frame of 0x42c950: h from the look point (P + 10H) minus P, flattened and
/// normalised; side = normalize(U x h); h re-derived as side x U.
fn heading_frame(state: &AirState) -> (Vec3, Vec3) {
    let (p, h) = (state.position, state.heading);
    let look = Vec3::new(h.x * 10.0 + p.x, h.y * 10.0 + p.y, h.z * 10.0 + p.z);
    let h = normalize(Vec3::new(look.x - p.x, 0.0, look.z - p.z));
    let side = normalize(Vec3::new(h.z, 0.0, -h.x));
    (side, Vec3::new(-side.z, 0.0, side.x))
}

/// Native render transform (0x42c950) for drawing the air form: about the pivot, pitch
/// (smoothed pitch plus, for the player helicopter, a camera tilt of -0.5 * camera - 10 degrees)
/// then bank + barrel roll (A+0x28c + A+0x32c) in the heading frame, at P. The yaw offset A+0x2a0 is
/// overwritten natively and has no effect. Angles go through 16-bit units and the sine table.
/// Jets then lean toward their motion (0x41bb10, see jet_lean); F and R are taken before it.
pub fn render_matrix(state: &AirState, spec: &AirSpec, camera_pitch: f32, dt: f32) -> glam::Mat4 {
    let m = base_render_matrix(state, spec, camera_pitch);
    if !spec.jet {
        return m;
    }
    jet_lean(&m.to_cols_array(), state, dt).map_or(m, |rows| glam::Mat4::from_cols_array(&rows))
}

/// The orientation 0x42c950 writes before the jet lean.
fn base_render_matrix(state: &AirState, spec: &AirSpec, camera_pitch: f32) -> glam::Mat4 {
    let (sx, cx) = pitch_sin_cos(state, spec, camera_pitch);
    let (sz, cz) = sin_cos_degrees(state.barrel_roll + state.bank);
    // Row-vector matrices as stored natively; glam reads them column-major (= transposed).
    let rot_x = glam::Mat4::from_cols_array(&[1., 0., 0., 0., 0., cx, sx, 0., 0., -sx, cx, 0., 0., 0., 0., 1.]);
    let rot_z = glam::Mat4::from_cols_array(&[cz, sz, 0., 0., -sz, cz, 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.]);
    let (r, h) = heading_frame(state);
    let frame = glam::Mat4::from_cols_array(&[
        r.x, r.y, r.z, 0., 0., 1., 0., 0., h.x, h.y, h.z, 0., state.position.x, state.position.y, state.position.z, 1.,
    ]);
    let to_pivot = glam::Mat4::from_translation(-spec.pivot);
    let from_pivot = glam::Mat4::from_translation(spec.pivot);
    // v * T(-pivot) * RotZ * RotX * T(pivot) * Frame (row vectors) = Frame * T(pivot) * RotX * RotZ * T(-pivot) * v.
    frame * from_pivot * rot_x * rot_z * to_pivot
}

type V4 = [f32; 4];

/// 0x612700 on the xyz of a row: v * (1 / sqrt((x*x + y*y) + z*z)), w untouched.
fn unit(v: V4) -> V4 {
    let length = ((v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]).sqrt();
    let inverse = if length > 0.0 { 1.0 / length } else { 0.0 };
    [inverse * v[0], inverse * v[1], inverse * v[2], v[3]]
}

/// 0x6124f0: a x b in the native operand order (w of `out` untouched).
fn cross_into(out: V4, a: V4, b: V4) -> V4 {
    [b[2] * a[1] - b[1] * a[2], b[0] * a[2] - b[2] * a[0], b[1] * a[0] - b[0] * a[1], out[3]]
}

/// 0x419ce0: look frame with forward = unit(dir) and up near +Y (rows R, U, F).
fn look_frame(dir: V4) -> [V4; 3] {
    let up = [0.0, 1.0, 0.0, 1.0];
    let mut f = unit(dir);
    f[3] = 1.0;
    let r = cross_into([0.0; 4], up, f);
    let u = cross_into(up, f, r);
    let mut r = unit(r);
    r[3] = 1.0;
    let mut u = unit(u);
    u[3] = 1.0;
    let f = cross_into(f, r, u);
    let u = cross_into(u, f, r);
    [r, u, f]
}

/// 0x6168c0: rotation quaternion (x, y, z, w) of a row-vector matrix (Shoemake, x87 order).
fn quat_of(m: &[V4; 3]) -> [f32; 4] {
    let e = |r: usize, c: usize| m[r][c];
    let trace = (e(1, 1) + e(0, 0)) + e(2, 2);
    if trace > 0.0 {
        let s = (trace + 1.0).sqrt();
        let w = 0.5 * s;
        let s = 0.5 / s;
        return [(e(1, 2) - e(2, 1)) * s, (e(2, 0) - e(0, 2)) * s, (e(0, 1) - e(1, 0)) * s, w];
    }
    let mut i = if e(1, 1) > e(0, 0) { 1 } else { 0 };
    if e(2, 2) > e(i, i) {
        i = 2;
    }
    let next = [1, 2, 0];
    let (j, k) = (next[i], next[next[i]]);
    let arg = (e(i, i) - (e(k, k) + e(j, j))) + 1.0;
    let mut s = if arg < 0.0 { 0.0 } else { arg.sqrt() };
    let mut q = [0.0f32; 4];
    q[i] = 0.5 * s;
    if s != 0.0 {
        s = 0.5 / s;
    }
    q[3] = (e(j, k) - e(k, j)) * s;
    q[j] = (e(j, i) + e(i, j)) * s;
    q[k] = (e(k, i) + e(i, k)) * s;
    q
}

/// 0x611af0: polynomial arcsine in truncated 16-bit angle units.
pub fn asin_units(x: f32) -> i32 {
    let ax = x.abs();
    let c2 = 1.0 - x * x;
    let c = if c2 < 0.0 { 0.0 } else { c2.sqrt() };
    let m = if c < ax { c } else { ax };
    // Sign selectors: products with FLT_MAX clamped to [-1, 1] (the x87 register keeps the range).
    let sel = |v: f64| v.clamp(-1.0, 1.0) as f32;
    let high = sel(f64::from(ax - f32::from_bits(0x3f35_04f3)) * f64::from(f32::MAX));
    let sx = sel(f64::from(x) * f64::from(f32::MAX));
    let k = high * sx;
    let a = k * m;
    let a2 = a * a;
    let a3 = a2 * a;
    let a4 = a2 * a2;
    let mut r = (k + sx) * f32::from_bits(0x3f49_0fd8);
    r += (a * f32::from_bits(0xbe2a_aac1)) * a2;
    r += a * -1.0;
    r += (a4 * f32::from_bits(0xbcf8_e376)) * (a3 * a2);
    r += (a3 * f32::from_bits(0xbd36_db79)) * a4;
    r += (a2 * f32::from_bits(0xbd99_999a)) * a3;
    (r * f32::from_bits(0x4622_f99a)) as i32
}

/// Table sine of a float angle in units as 0x617040 indexes it (truncate, halve, wrap).
fn table_sin(units: f32) -> f32 {
    sine_table_single()[(((units as i32) >> 1) & 0x7fff) as usize]
}

/// 0x617040: quaternion slerp through the arcsine above and the game's sine table.
fn slerp(q1: [f32; 4], q2: [f32; 4], t: f32) -> [f32; 4] {
    let mut d = ((q1[0] * q2[0] + q1[2] * q2[2]) + q1[1] * q2[1]) + q2[3] * q1[3];
    let q2 = if d < 0.0 {
        d = -d;
        q2.map(|v| -v)
    } else {
        q2
    };
    let (s0, s1) = if 1.0 - d > f32::from_bits(0x3727_c5ac) {
        let omega = f32::from(0x4000i32.wrapping_sub(asin_units(d)) as i16);
        let so = table_sin(omega);
        let ratio = |v: f32| if v != 0.0 && so != 0.0 { v / so } else { 0.0 };
        (ratio(table_sin((1.0 - t) * omega)), ratio(table_sin(omega * t)))
    } else {
        (1.0 - t, t)
    };
    [0, 1, 2, 3].map(|i| s0 * q1[i] + s1 * q2[i])
}

/// 0x616a20: rotation rows of a quaternion.
fn rows_of(q: [f32; 4]) -> [V4; 3] {
    let [x, y, z, w] = q;
    let (ww, xx, yy, zz) = (w * w, x * x, y * y, z * z);
    let xy = y * x + y * x;
    let xz = z * x + z * x;
    let xw = x * w + x * w;
    let yz = z * y + z * y;
    let yw = y * w + y * w;
    let zw = z * w + z * w;
    let wx = ww - xx;
    [
        [((xx + ww) - yy) - zz, zw + xy, xz - yw, 0.0],
        [xy - zw, (yy + wx) - zz, yz + xw, 0.0],
        [yw + xz, yz - xw, (wx - yy) + zz, 0.0],
    ]
}

/// 0x419d60: forward of the slerp from the look frame of `a` toward that of `b` by `t`
/// (0x401de0 clamps t to [0, 1] and re-orthonormalises: F = unit(R) x unit(U)).
fn turn_toward(a: V4, b: V4, t: f32) -> V4 {
    let t = if !(t >= 0.0) { 0.0 } else if t > 1.0 { 1.0 } else { t };
    let m = rows_of(slerp(quat_of(&look_frame(a)), quat_of(&look_frame(b)), t));
    let mut r = unit(m[0]);
    r[3] = 1.0;
    let mut u = unit(m[1]);
    u[3] = 1.0;
    cross_into(m[2], r, u)
}

/// Jet lean 0x41bb10 on the native row-vector render matrix (16 floats, rows R U F T): the
/// forward turns toward the measured motion d = (P - Pprev) / dt, whose y is replaced by the
/// change of the smoothed climb this frame (A+0x2b0 - A+0x2ac) * 0.75 / dt, by
/// t = 20 s / 30 with s = (|d| - 11.1736) / 11.1736 clamped to 1; none below |V| 1 or s 0.001.
/// The returned rows keep w = 0 (native leaves 1 in R.w and U.w, which its draw ignores).
pub fn jet_lean(m: &[f32; 16], state: &AirState, dt: f32) -> Option<[f32; 16]> {
    if !(state.speed >= 1.0) {
        return None;
    }
    let inverse_dt = 1.0 / dt;
    let (p, q) = (state.position, state.previous_position);
    let d = [(p.x - q.x) * inverse_dt, (state.climb_smooth - state.climb_smooth_previous) * 0.75 * inverse_dt, (p.z - q.z) * inverse_dt, 0.0];
    let length = ((d[2] * d[2] + d[0] * d[0]) + d[1] * d[1]).sqrt();
    let s = (length - CLIMB_SPEED_FLOOR) * MPH_SCALE;
    if s < 0.0 || !(s > 0.001) {
        return None;
    }
    let s = if s > 1.0 { 1.0 } else { s };
    let t = 20.0 * s * f32::from_bits(0x3d08_8889);
    let row = |i: usize| [m[i * 4], m[i * 4 + 1], m[i * 4 + 2], m[i * 4 + 3]];
    let f = turn_toward(row(2), d, t);
    let r = cross_into([0.0; 4], row(1), f);
    let u = cross_into([0.0; 4], f, r);
    // 0x4eedf0: unit R and U, F = R x U, U = F x R.
    let r = unit(r);
    let u = unit(u);
    let f = cross_into(f, r, u);
    let u = cross_into(u, f, r);
    let t = row(3);
    Some([r[0], r[1], r[2], 0.0, u[0], u[1], u[2], 0.0, f[0], f[1], f[2], 0.0, t[0], t[1], t[2], t[3]])
}

/// Host-facing frame for a LABORATORY host without the native air bodies: P and V carry over
/// unchanged between frames (the native sphere-body round trip is a host boundary).
/// Air ceiling (absolute Y) by level id 0x41a650 (`[0x7186c0]+0xc`, vehicle-physics.md 8.5): 50 m on level ids 2, 5,
/// 9, 15; 125 m on level 16 (SOCCENT Military Base, live 2026-11-28: the heli levels off at 125.00); 250 m otherwise.
pub fn ceiling_for_level(level_id: Option<u32>) -> f32 {
    match level_id {
        Some(2 | 5 | 9 | 15) => 50.0,
        Some(16) => 125.0,
        _ => 250.0,
    }
}

/// Floor clearance override 0x41a6b0: 12.5 m on level ids 2, 5, 9, 15, else the type's own +0x22c.
pub fn floor_clearance_for_level(spec: &AirSpec, level_id: Option<u32>) -> f32 {
    match level_id {
        Some(2 | 5 | 9 | 15) => 12.5,
        _ => spec.floor_clearance,
    }
}

/// The player air form's sphere round trip (vehicle-physics.md "VEH-18" V18.2), frame head 0x41a700: P and the
/// horizontal V come back from the sphere the last world step solved (V.y stays the flight model's).
pub fn sphere_read_back(state: &mut AirState, position: Vec3, velocity: Vec3) {
    state.position = position;
    state.velocity.x = velocity.x;
    state.velocity.z = velocity.z;
}

/// Tail 0x41a7a0: the sphere's velocity for the coming world step, (V.x, (P.y - sphere.y) / dt, V.z), with no upward
/// speed once the sphere is at the ceiling.
pub fn sphere_velocity(state: &AirState, sphere_y: f32, ceiling: f32, dt: f32) -> Vec3 {
    let mut vy = (state.position.y - sphere_y) / dt.max(1e-6);
    if sphere_y >= ceiling && vy > 0.0 {
        vy = 0.0;
    }
    Vec3::new(state.velocity.x, vy, state.velocity.z)
}

pub fn step(state: &mut AirState, spec: &AirSpec, input: AirInput, ground_y: f32, ceiling: f32, dt: f32) -> Result<(), String> {
    step_native(state, spec, input, Some(ground_y), ceiling, dt)
}

#[cfg(test)]
mod tests {
    #[test]
    fn level_ceiling_and_floor() {
        assert_eq!(super::ceiling_for_level(Some(16)), 125.0);
        assert_eq!(super::ceiling_for_level(Some(9)), 50.0);
        assert_eq!(super::ceiling_for_level(None), 250.0);
        assert_eq!(super::ceiling_for_level(Some(3)), 250.0);
    }

    use super::*;

    #[test]
    fn yaw_lerp_is_integer_with_a_dead_band() {
        // 100 units apart at t = 0.0083: ftol(0.83) = 0, no turn.
        let a = Vec3::Z;
        let units = 100.0 * std::f32::consts::TAU / 65536.0;
        let b = Vec3::new(units.sin(), 0.0, units.cos());
        assert_eq!(yaw_lerp(a, b, 0.0083), yaw_lerp(a, a, 0.0));
        // A quarter turn at t = 0.5 moves 0x2000 units.
        let h = yaw_lerp(Vec3::Z, Vec3::X, 0.5);
        assert!((h.x - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-3 && (h.z - std::f32::consts::FRAC_1_SQRT_2).abs() < 1e-3);
    }

    #[test]
    fn scripted_follower_worked_case() {
        // FlyAway speed 50, P = (0, 10, 0), goal (0, 40, 30), V = 0: vt = 12.961, step capped to 0.216.
        let mut s = AirState::from_native(Vec3::new(0.0, 10.0, 0.0), Vec3::ZERO, Vec3::Z, 0.0, 10.0);
        let g = ScriptedGoal { goal: Vec3::new(0.0, 40.0, 30.0), arrival: Vec3::new(0.0, 40.0, 31.0), speed_mph: 50.0, height_offset: 0.0, climb: 0.0, look_bias: 0.0 };
        scripted_follow(&mut s, &g, 1.0 / 60.0);
        assert!((s.position - Vec3::new(0.0, 10.15275, 0.15275)).length() < 1e-4, "{:?}", s.position);
    }
    #[test]
    fn jet_holds_minimum_speed_floor_and_top_speed() {
        let spec = for_vehicle("StarscreamCar").unwrap();
        let mut s = AirState::activate(&spec, Vec3::ZERO, Vec3::ZERO, Vec3::Z);
        for _ in 0..600 {
            step(&mut s, &spec, AirInput { throttle: 1.0, ..Default::default() }, 0.0, 250.0, 1.0 / 60.0).unwrap();
        }
        let forward = s.velocity.dot(s.heading);
        assert!(forward > 40.0 && forward <= 72.5, "forward {forward}");
        assert!(s.position.y > 19.0, "climbs to the floor clearance {}", s.position.y);
        let heli = for_vehicle("BlackoutHeli").unwrap();
        let mut h = AirState::activate(&heli, Vec3::ZERO, Vec3::ZERO, Vec3::Z);
        for _ in 0..600 {
            step(&mut h, &heli, AirInput::default(), 0.0, 250.0, 1.0 / 60.0).unwrap();
        }
        assert!(h.velocity.with_y(0.0).length() < 1.0, "heli coasts to a hover");
        assert!(for_vehicle("BumbleBeeCar").is_none());
    }

    /// VEH-16: the boost pass has no jet check (0x42cd84 tests only the player bit) and the heli model reads it, so a
    /// player Blackout boosts: top speed climbs from the normal to the boost cap (71.5 -> 134 m/s natively).
    #[test]
    fn heli_boosts() {
        let spec = for_vehicle("BlackoutHeli").unwrap();
        assert!(!spec.jet && spec.top_boost > spec.top_normal, "{} / {}", spec.top_normal, spec.top_boost);
        let mut s = AirState::activate(&spec, Vec3::ZERO, Vec3::ZERO, Vec3::Z);
        for k in 0..240 {
            let input = AirInput { throttle: 1.0, boost_held: k > 60, boost_pressed: k == 61, player: true, ..Default::default() };
            step(&mut s, &spec, input, 0.0, 250.0, 1.0 / 60.0).unwrap();
        }
        assert!(s.top_speed > spec.top_normal + 1.0, "top {} vs normal {}", s.top_speed, spec.top_normal);
        assert!(s.velocity.with_y(0.0).length() > spec.top_normal, "faster than the normal cap: {}", s.velocity.length());
    }

    /// VEH-18: the player jet's sphere stops it at a wall (no bounce, no pass-through), the flight keeps pressing
    /// at its minimum forward speed, and the contact is nose-first (normal within 60 degrees of the velocity).
    #[test]
    fn jet_sphere_stops_at_a_wall() {
        use crate::physics::{NullListener, Tri, TriangleSoup, World, WorldConfig};
        let spec = for_vehicle("StarscreamCar").unwrap();
        let mut s = AirState::activate(&spec, Vec3::new(0.0, 20.0, 0.0), Vec3::ZERO, Vec3::Z);
        let wall_z = 120.0;
        // A tall quad facing -Z.
        let (a, b, c, d) = ([-300.0, 0.0, wall_z], [300.0, 0.0, wall_z], [300.0, 300.0, wall_z], [-300.0, 300.0, wall_z]);
        let soup = TriangleSoup { tris: vec![Tri::new([a, c, b], 0), Tri::new([a, d, c], 0)], ..Default::default() };
        let mut world = World::new(WorldConfig { filter: World::game_filter(), ..Default::default() });
        let sphere = world.add_air_sphere(5.0, s.position.to_array());
        let dt = 1.0 / 60.0;
        let (mut max_z, mut nose, mut contacts) = (f32::MIN, false, 0);
        for tick in 0..600 {
            if tick > 0 {
                let b = world.body(sphere);
                sphere_read_back(&mut s, Vec3::new(b.matrix[12], b.matrix[13], b.matrix[14]), Vec3::from_array(b.v));
            }
            step(&mut s, &spec, AirInput { throttle: 1.0, player: true, ..Default::default() }, 0.0, 250.0, dt).unwrap();
            let v = sphere_velocity(&s, world.body(sphere).matrix[13], 250.0, dt);
            world.set_velocity(sphere, v.to_array(), [0.0; 3]);
            world.wake(sphere);
            world.step(dt, &soup, &mut NullListener);
            for c in std::mem::take(&mut world.contact_log).into_iter().filter(|c| c.b == sphere) {
                contacts += 1;
                for (_, n) in c.points {
                    nose |= Vec3::from_array(n).dot(s.velocity.normalize_or_zero()) > 0.5;
                }
            }
            max_z = max_z.max(world.body(sphere).matrix[14]);
        }
        assert!(contacts > 0, "the sphere touched the wall");
        assert!(nose, "head-on: the normal is within 60 degrees of the velocity");
        // Radius 5: the centre stops about 5 m short (push-out slop and one step of penetration at most).
        assert!(max_z < wall_z - 4.0 && max_z > wall_z - 6.0, "max z {max_z}");
        let b = world.body(sphere);
        assert!(b.v[2].abs() < 1.0, "pinned against the wall, vz {}", b.v[2]);
    }
}
