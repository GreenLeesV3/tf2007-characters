//! Player camera rig 0x4aef10 (research/notes/camera.md). One profile per call, angles in 16-bit units
//! (65536 = 360 deg), view direction of a yaw = (sin yaw, 0, cos yaw), positive pitch looks up. Headings
//! are the native ones: an actor with heading psi faces -(sin psi, 0, cos psi), so "behind" is
//! psi + 0x8000. All constants are the hardcoded profile values (camera.md 2.3).
//!
//! Ported: target point, distance factor r, look input (pad dead zone + cubic / mouse linear,
//! sensitivity, invert), robot and vehicle auto-follow, recenter, pitch rules (dead, recenter, post-look
//! hold, auto return), carried-object lift, target height with the wall rays, look point, eye sweep with
//! the instant pull-in and k(4) ease-out, eye smoothing, crossfade weight, lock turn, the climb
//! sub-modes with the distance override, climbing pitch target and vault target smoother (`Climb`).
//! Yaw lead and roll (3.8) ported 2026-12-01 (lead live-checked). Ground-vehicle look-back (`look_back`, camera.md
//! "Look-back") ported 2026-12-01. Not ported: intro orbit and fly camera (game / debug cameras).
//! CAM-5 more scenarios (camera.md, 2026-12-02) [EMU]: the lock turn from the atan table in the native order and
//! gating, the lock ramp (`LockRamp`), the climb distance as a cap, the per-profile +0xdc reference, the spawn recenter
//! timers and the vehicle preset; replayed by `tf-tool camera-replay` against native-camera-oracle-more.json.
use glam::{Quat, Vec3};

/// Profile parameters (camera.md 2.1 field offsets in the comments).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Profile {
    pub name: &'static str,
    /// +0x48 base distance (height blend only).
    pub base_distance: f32,
    /// +0x4c / +0x50 target height near / at distance 12.
    pub near_height: f32,
    pub far_height: f32,
    /// +0x64 / +0x88 look rates (units per 1/30 s at full deflection).
    pub yaw_rate: f32,
    pub pitch_rate: f32,
    /// +0x6c eye sweep radius; +0x70 / +0x74 eye keep fractions.
    pub eye_radius: f32,
    pub keep_out: f32,
    pub keep_in: f32,
    /// +0xc0 (+0xbc) default pitch, +0x80 / +0x84 limits.
    pub pitch_default: f32,
    pub pitch_min: f32,
    pub pitch_max: f32,
    /// +0x90 auto-follow cap, +0x94 vehicle look speed limit, +0xa4 follow gain.
    pub follow_cap: f32,
    pub look_speed_limit: f32,
    pub follow_gain: f32,
    /// +0x98 / +0xa8 yaw recenter cap / gain; +0x9c / +0xac pitch recenter cap / gain.
    pub yaw_recenter_cap: f32,
    pub yaw_recenter_gain: f32,
    pub pitch_recenter_cap: f32,
    pub pitch_recenter_gain: f32,
    /// +0xc8 / +0xd4 / +0xd8 pitch auto-return shape / ramp time / rate.
    pub return_shape: f32,
    pub return_time: f32,
    pub return_rate: f32,
    /// +0xd0 look-point distance D.
    pub look_distance: f32,
    /// +0xe0 / +0xe4 height step clamp, +0xe8 height rate gain.
    pub height_min_step: f32,
    pub height_max_step: f32,
    pub height_gain: f32,
    /// +0x108 / +0x10c / +0x110 carried lift distance gain / height gain / rate.
    pub lift_distance_gain: f32,
    pub lift_height_gain: f32,
    pub lift_rate: f32,
    /// +0x118 / +0x11c / +0x120 / +0x124 wall-ray heights start / end / step, radius.
    pub wall_start: f32,
    pub wall_end: f32,
    pub wall_step: f32,
    pub wall_radius: f32,
    /// +0x130 -> +0x134 distance behind -> facing, +0x13c r multiplier.
    pub distance_back: f32,
    pub distance_front: f32,
    pub r_multiplier: f32,
    /// +0x14c yaw-lead gain (3.8).
    pub lead_gain: f32,
    /// +0x140 climb distance override, +0x144 climbing pitch target (defaults 20 / 8000, no profile
    /// overrides them).
    pub climb_distance: f32,
    pub climb_pitch: f32,
    /// +0x154: bit 0 collision, bit 1 yaw input, bit 2 pitch input.
    pub flags: u32,
    /// Spawn state the profile builder 0x49ff10 leaves (CAM-5 oracle, profile dump [EMU]): +0x128 / +0x12c the
    /// desired / smoothed distance and +0x54 the smoothed look height. They are not +0x130 / +0x50 (the car starts
    /// at 10 m with +0x130 = 1; the big robots at 6 m with +0x130 = 3); +0x78 = 200 + +0x48 for every profile
    /// (the generic look distance, before the cars' 1.5).
    pub start_distance: f32,
    pub start_height: f32,
}

const BASE: Profile = Profile {
    name: "",
    base_distance: 12.5,
    near_height: 2.5,
    far_height: 1.0,
    yaw_rate: 1200.0,
    pitch_rate: 700.0,
    eye_radius: 0.5,
    keep_out: 0.1,
    keep_in: 0.1,
    pitch_default: -2000.0,
    pitch_min: -8192.0,
    pitch_max: 7168.0,
    follow_cap: 1000.0,
    look_speed_limit: 2.0,
    follow_gain: 1000.0,
    yaw_recenter_cap: 2000.0,
    yaw_recenter_gain: 2000.0,
    pitch_recenter_cap: 2000.0,
    pitch_recenter_gain: 0.175,
    // 0x3eaaaaaa, one ulp below f32 1/3 (profile dump +0xc8) [EMU].
    return_shape: f32::from_bits(0x3eaa_aaaa),
    return_time: 3.0,
    return_rate: 0.005,
    look_distance: 200.0,
    height_min_step: -0.1,
    height_max_step: 0.2,
    height_gain: 1.0,
    lift_distance_gain: 2.0,
    lift_height_gain: 1.0,
    lift_rate: 1.0,
    wall_start: 1.5,
    wall_end: 3.5,
    wall_step: 1.5,
    wall_radius: 0.5,
    distance_back: 6.0,
    distance_front: 35.0,
    r_multiplier: 1.0,
    lead_gain: 2250.0,
    climb_distance: 20.0,
    climb_pitch: 8000.0,
    flags: 7,
    start_distance: 6.0,
    start_height: 1.0,
};

const CAR: Profile = Profile {
    name: "0x721de0 car",
    base_distance: 7.5,
    near_height: -0.3,
    far_height: -0.8,
    pitch_default: -4000.0,
    pitch_min: -9000.0,
    pitch_max: -3000.0,
    follow_cap: 2000.0,
    follow_gain: 400.0,
    look_distance: 1.5,
    return_shape: 0.2,
    return_time: 0.75,
    return_rate: 0.6,
    eye_radius: 0.3,
    wall_start: 0.5,
    wall_end: 0.6,
    wall_radius: 0.3,
    distance_back: 1.0,
    distance_front: 20.0,
    start_distance: 10.0,
    start_height: -0.8,
    ..BASE
};

const BIG: Profile = Profile { name: "0x71ac80 big robot", base_distance: 25.0, near_height: 4.5, far_height: 4.0, distance_back: 3.0, distance_front: 40.0, lead_gain: 3750.0, start_height: 5.0, ..BASE };
const JET: Profile = Profile {
    name: "0x71b650 Starscream jet",
    base_distance: 60.0,
    near_height: 2.0,
    far_height: 2.5,
    pitch_default: 0.0,
    pitch_min: -5000.0,
    pitch_max: 5000.0,
    follow_cap: 2000.0,
    look_speed_limit: 20.0,
    follow_gain: 2000.0,
    distance_back: 12.0,
    distance_front: 84.0,
    flags: 5,
    start_distance: 12.0,
    start_height: 0.0,
    ..BASE
};

pub const BUMBLEBEE_ROBOT: Profile = Profile { name: "0x721b10 robot", ..BASE };
pub const BARRICADE_ROBOT: Profile = Profile { name: "0x721f50 Barricade robot", ..BASE };
pub const BIG_ROBOT: Profile = BIG;
pub const STARSCREAM_ROBOT: Profile = Profile { name: "0x71b370 Starscream robot", r_multiplier: 1.5, ..BIG };
pub const BLACKOUT_ROBOT: Profile = Profile { name: "0x71a9a0 Blackout robot", near_height: 4.0, r_multiplier: 1.5, ..BIG };
pub const SCORPONOK: Profile = Profile {
    name: "0x71b0b0 Scorponok",
    base_distance: 7.0,
    near_height: 0.5,
    far_height: -0.25,
    pitch_default: -2500.0,
    pitch_min: -6000.0,
    pitch_max: 2000.0,
    follow_cap: 0.0,
    follow_gain: 1050.0,
    distance_back: 6.0,
    distance_front: 30.0,
    start_height: -0.25,
    ..BASE
};
pub const CAR_PROFILE: Profile = CAR;
pub const JAZZ_CAR: Profile = Profile { name: "0x71b4f0 Jazz car", distance_back: 8.5, distance_front: 5.0, start_distance: 8.5, ..CAR };
pub const BARRICADE_CAR: Profile = Profile { name: "0x71ade0 Barricade car", base_distance: 6.5, near_height: -0.4, far_height: -0.5, distance_back: 8.0, distance_front: 10.0, start_distance: 8.0, start_height: -0.6, ..CAR };
pub const TRUCK: Profile = Profile {
    name: "0x7219b0 truck",
    near_height: -0.5,
    far_height: -0.8,
    pitch_default: -6000.0,
    follow_cap: 1500.0,
    follow_gain: 700.0,
    distance_back: 12.0,
    distance_front: -2.0,
    start_distance: 12.0,
    ..CAR
};
pub const OPTIMUS_TRUCK: Profile = Profile { name: "0x721c80 Optimus truck", near_height: -0.4, far_height: -0.5, distance_front: 5.0, ..TRUCK };
pub const HELI: Profile = Profile {
    name: "0x71af50 Blackout heli",
    base_distance: 25.0,
    near_height: 6.0,
    far_height: 6.0,
    pitch_default: -4000.0,
    pitch_min: -12288.0,
    pitch_max: 5000.0,
    follow_cap: 2000.0,
    look_speed_limit: 20.0,
    follow_gain: 2000.0,
    return_shape: 0.0,
    distance_back: 12.0,
    distance_front: 40.0,
    r_multiplier: 2.0,
    flags: 5,
    start_distance: 12.0,
    start_height: 6.0,
    ..BASE
};
pub const STARSCREAM_JET: Profile = JET;
pub const MEGATRON_JET: Profile = Profile { name: "0x71b210 Megatron jet", distance_front: 42.0, ..JET };

/// Robot and vehicle profiles by actor category `A+0x5e4` (camera.md 2.2).
pub fn profiles(category: u8, level_qatar: bool) -> (Profile, Profile) {
    match category {
        1 => (BIG_ROBOT, OPTIMUS_TRUCK),
        2 | 7 | 14 => (BIG_ROBOT, TRUCK),
        3 => (BUMBLEBEE_ROBOT, if level_qatar { HELI } else { CAR_PROFILE }),
        5 => (BUMBLEBEE_ROBOT, JAZZ_CAR),
        8 => (BIG_ROBOT, MEGATRON_JET),
        9 => (STARSCREAM_ROBOT, STARSCREAM_JET),
        10 => (BLACKOUT_ROBOT, HELI),
        11 => (BARRICADE_ROBOT, BARRICADE_CAR),
        12 => (SCORPONOK, SCORPONOK),
        _ => (BUMBLEBEE_ROBOT, CAR_PROFILE),
    }
}

/// Per-frame factor table 0x4ab260: k(c) = 1 - 2^(-c dt).
pub fn k(c: f32, dt: f32) -> f32 {
    1.0 - (-c * dt).exp2()
}

fn wrap16(v: f32) -> f32 {
    let w = v.rem_euclid(65536.0);
    if w >= 32768.0 { w - 65536.0 } else { w }
}

/// The lock turn's integer step wrap: low 16 bits, above 0x8000 minus 0x10000 (range -0x7fff..=0x8000).
fn wrap_step(v: i32) -> i32 {
    let v = v & 0xffff;
    if v > 0x8000 { v - 0x10000 } else { v }
}

fn rad(units: f32) -> f32 {
    units * (std::f32::consts::TAU / 65536.0)
}

/// Form crossfade weight (camera.md 1.2): w = (sin((b - 0.5) pi) + 1) / 2.
pub fn blend_weight(b: f32) -> f32 {
    ((std::f32::consts::PI * (b.clamp(0.0, 1.0) - 0.5)).sin() + 1.0) / 2.0
}

/// One frame of input to the rig.
#[derive(Debug, Clone, Copy, Default)]
pub struct Input {
    pub dt: f32,
    /// Right stick x / y in [-1, 1]; `mouse` = keyboard+mouse device rule (no dead zone, linear).
    pub stick: [f32; 2],
    pub mouse: bool,
    /// Sensitivity 0.75 / 1.0 / 1.5; invert camera option.
    pub sensitivity: f32,
    pub invert: bool,
    /// Recenter button press edge (`A+0x67c & 0x400`).
    pub recenter: bool,
    /// Base point (actor position `A+0x920` or vehicle body) and the lift argument (1.8 vehicle).
    pub position: Vec3,
    pub lift: f32,
    /// Native heading `A+0x5fe`, heading target `A+0x600`, vehicle yaw `G+0x274`.
    pub heading: u16,
    pub heading_target: u16,
    pub vehicle_yaw: u16,
    pub vehicle: bool,
    pub air: bool,
    /// Vehicle speed (m/s) and robot body speed with RunSpeed (def+0x1c4).
    pub vehicle_speed: f32,
    pub body_speed: f32,
    pub run_speed: f32,
    /// Holding / lifting an object and its height `A+0x4fc`.
    pub holding: bool,
    pub carried_height: f32,
    /// Status `A+0x634 & 0x8000` (dead / knocked out [INFERRED]).
    pub dead: bool,
    pub transforming: bool,
    /// `A+0x62c` bit 7 (suppresses auto-follow, pitch return and lead).
    pub no_follow: bool,
    /// Heavy-recoil recenter request (`G+0x2ac & 0x80`) toward a yaw.
    pub recenter_to: Option<u16>,
    /// Lock turn (camera.md 8.1, targeting.md 3.1): latched on foot, the locked body's position and
    /// the ramp T [0x722258] (`LockRamp`). Ignored with the vehicle flag (the rig's vehicle argument skips the lock
    /// [Observed, camera.md "CAM-5 more scenarios"]).
    pub lock: Option<(Vec3, f32)>,
    /// Climb distance override [0x718708] (0 = none) and the climbing pitch rule (`G+0x2a8` != 0 and
    /// the vault bit `G+0x2ac & 0x100` clear: pitch target +0xbc = +0x144, no pitch input).
    pub climb_distance: f32,
    pub climb_pitch: bool,
    /// The shared idle timer `G+0x25c` as this rig call sees it (Shared::call fills it; 0 = never idle-drift).
    pub idle_timer: f32,
    /// Air form (camera.md "CAM-5 air scenarios") [EMU]: the rig keeps two points. `position` is then T = (P.x, hull
    /// row 3 y, P.z) and `look_base` the hull row 3: the look point L and the wall rays start from it (+ lift).
    /// None = both from `position` (on foot, ground vehicles).
    pub look_base: Option<Vec3>,
}

/// Manager 0x4b8350 (0x4b83ff..0x4b846a, after the scripted / spline early-outs): the roll target G+0x298 decays
/// on every camera update before the rig's filter reads it: x - (dt x) 4 in f32, 0 when the sign flips, untouched
/// at 0 [EMU, camera.md "CAM-1 roll target read": hooks at 0x4b8417 / 0x4b8457 and the filter read 0x4b1acb].
/// At 60 Hz the filter target is the aircraft's write x 14/15 (steady roll: jet bank x 0.7, heli x 0.4667).
pub fn roll_target_decay(x: f32, dt: f32) -> f32 {
    if x == 0.0 {
        return 0.0;
    }
    let y = x - (dt * x) * 4.0;
    if (x > 0.0 && y < 0.0) || (x < 0.0 && y > 0.0) { 0.0 } else { y }
}

/// GameCamera state every rig call shares [EMU, CAM-5 oracle]: the idle timer `G+0x25c` (1.0 after construction;
/// the manager 0x4b8350 subtracts dt each frame while it is positive, every idle rig call adds its dt) and the
/// distance factor r [0x718324] (one global, written by whichever rig ran last). With one rig per frame the timer
/// sits at 1.0 - dt at the check and the idle drift never runs; during the form blend two rigs add dt, so it latches
/// and r drifts toward 0.1 while the player stays idle (camera.md 3.2, "CAM-5 oracle" 7).
/// The eye displacement +0xdc is not shared: each rig measures it against its own profile matrix row 3 (`Rig::eye`;
/// `Rig::receive_blend` for the vehicle profile in the blend) [Observed 0x4b1623-0x4b167d, EMU: CAM-5 more].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Shared {
    pub idle: f32,
    pub r: f32,
}

impl Default for Shared {
    fn default() -> Self {
        Self { idle: 1.0, r: 0.25 }
    }
}

impl Shared {
    /// Manager frame head: `G+0x25c -= dt` while positive.
    pub fn frame(&mut self, dt: f32) {
        if self.idle > 0.0 {
            self.idle -= dt;
        }
    }

    /// One rig call with the shared fields in and out.
    pub fn call(&mut self, rig: &mut Rig, i: &Input, world: &impl World) {
        // The idle branch stores 1.0 back at the check (0x4af42d) [Observed; EMU: the latched timer holds 1 + dt].
        if self.idle >= 1.0 {
            self.idle = 1.0;
        }
        rig.r = self.r;
        rig.tick(&Input { idle_timer: self.idle, ..*i }, world);
        self.r = rig.r;
        if rig.idle_add {
            self.idle += i.dt;
        }
    }
}

/// Lock turn ramp T [0x722258] and its id [0x72225c], stepped once per frame with the latched lock's id (camera.md
/// "CAM-5 more scenarios", lock turn) [EMU]: a new id resets T = 0 (no turn that frame), the same id adds dt while
/// T < 1 (so T ends at 1 + dt, 1.0167 at 60 Hz); a release zeroes T but keeps the id, so a re-lock on the same id
/// turns with T = dt at once.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LockRamp {
    pub t: f32,
    pub id: u32,
}

impl LockRamp {
    /// `id`: the latched lock record's id, None when there is no latched lock. Returns T while locked.
    pub fn step(&mut self, id: Option<u32>, dt: f32) -> Option<f32> {
        let Some(id) = id else {
            self.t = 0.0;
            return None;
        };
        if id != self.id {
            self.t = 0.0;
            self.id = id;
        } else if self.t < 1.0 {
            self.t += dt;
        }
        Some(self.t)
    }
}

/// GameCamera climb state (camera.md 4): sub-mode `G+0x2a8`, vault bit `G+0x2ac & 0x100`, the distance
/// override [0x718708] and the target smoother [0x718724] with its copy 0x71a990 (camera.md 3.1).
/// Writers: the climb attach sub (0x46689e, every tick of sub 0) sets mode 1, the vault start
/// (0x466506) the vault bit, the state-3 exit 0x426a3a mode 4 when non-zero and clears the bit.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Climb {
    pub mode: u32,
    pub vault: bool,
    pub distance: f32,
    smoother: f32,
    copy: Vec3,
}

impl Climb {
    pub fn attach(&mut self) {
        self.mode = 1;
    }

    pub fn vault_start(&mut self) {
        self.vault = true;
    }

    /// State-3 exit X 0x426a00: mode 4 when non-zero, vault bit off.
    pub fn exit(&mut self) {
        self.offwall_land();
        self.vault = false;
    }

    /// Off-wall landing (climb sub 0xe, 0x466706): mode 4 when non-zero (the vault bit is kept).
    pub fn offwall_land(&mut self) {
        if self.mode != 0 {
            self.mode = 4;
        }
    }

    /// Input flag: the rig's climbing pitch rule.
    pub fn pitch_rule(&self) -> bool {
        self.mode != 0 && !self.vault
    }

    /// Manager 0x4b88f3, before the robot rig (w = 1 only). `heading` / `heading_target` are
    /// `A+0x5fe` / `A+0x600` in the rig's convention, `on_wall` the actor flag `A+0x628 & 0x1000000` (0x405240).
    /// [EMU, CAM-5 more climb_wall / climb_floor / climb_vault: mode timeline, re-arm on every attach frame, the
    /// mode-3 clamp and the vault hold replayed.]
    pub fn manage(&mut self, rig: &mut Rig, heading: u16, heading_target: u16, on_wall: bool) {
        let recenter = |rig: &mut Rig| {
            rig.recenter_yaw = 3.0;
            rig.recenter_pitch = 3.0;
            rig.recenter_strength = 0.25;
        };
        match self.mode {
            1 => {
                // 20 m override, recenter toward the back of the actor facing the wall (integer
                // A+0x600 + 0x8000, not wrapped), 3 s at strength 0.25.
                self.distance = rig.profile.climb_distance;
                rig.recenter_target = (i32::from(heading_target as i16) + 0x8000) as f32;
                recenter(rig);
                self.mode = 2;
            }
            2 => {
                if rig.recenter_yaw <= 0.0 {
                    self.mode = 3;
                }
            }
            3 => {
                // Yaw kept within +-8000 units of the back of the actor (truncated yaw, 0x4abf30 wrap).
                let h = i32::from(heading as i16);
                let d = wrap16((h + 0x8000 - rig.yaw.trunc() as i32) as f32);
                if d < -8000.0 {
                    rig.yaw = (h + 0x9f40) as f32;
                } else if d > 8000.0 {
                    rig.yaw = (h + 0x60c0) as f32;
                }
                if !on_wall {
                    self.mode = 4;
                }
            }
            4 => {
                self.distance = 0.0;
                self.mode = 0;
                recenter(rig);
            }
            _ => {}
        }
        if self.vault {
            recenter(rig);
        }
    }

    /// Target smoother 0x4af0ff (every rig call, before the lift): while [0x718724] > 0.5 dt + 0.001 it
    /// decays by 0.5 dt and the copy moves by 1 - 2^(-dt / min(0.5 s, 1)); otherwise it re-arms to 1.0
    /// when the climb mode is non-zero with the vault bit set (else 0) and the copy snaps to the raw
    /// point. So a vault eases the camera target for about 2 s.
    pub fn target(&mut self, raw: Vec3, dt: f32) -> Vec3 {
        if self.smoother > 0.5 * dt + 0.001 {
            self.smoother -= 0.5 * dt;
            let k = (0.5 * self.smoother).min(1.0);
            let f = 1.0 - 1.0 / (dt / k).exp2();
            self.copy += (raw - self.copy) * f;
            self.copy
        } else {
            self.smoother = if self.mode != 0 && self.vault { 1.0 } else { 0.0 };
            self.copy = raw;
            raw
        }
    }
}

/// Collision host: sphere sweep from `origin` along unit `dir` up to `len` -> (distance, normal).
pub trait World {
    fn sweep(&self, origin: Vec3, dir: Vec3, len: f32, radius: f32) -> Option<(f32, Vec3)>;
}

pub struct NoWorld;
impl World for NoWorld {
    fn sweep(&self, _: Vec3, _: Vec3, _: f32, _: f32) -> Option<(f32, Vec3)> {
        None
    }
}

/// The rig's per-profile state.
#[derive(Debug, Clone, PartialEq)]
pub struct Rig {
    pub profile: Profile,
    pub yaw: f32,
    pub pitch: f32,
    /// +0x54 smoothed target height, +0x78 eye distance from the look point, +0x128 / +0x12c distance.
    pub height: f32,
    pub eye_distance: f32,
    pub desired: f32,
    pub distance: f32,
    look_cooldown: f32,
    follow_timer: f32,
    pub speed_fraction: f32,
    post_look: f32,
    return_ramp: f32,
    recenter_yaw: f32,
    recenter_pitch: f32,
    recenter_strength: f32,
    recenter_target: f32,
    lift: f32,
    ran_last_frame: bool,
    eye_displacement: f32,
    wall: f32,
    parity: bool,
    /// +0x5c, the output yaw: +0x58 (`yaw`) copied at step 10 and by the lock turn. The distance factor reads it, so a
    /// write to +0x58 between rig calls (the climb mode-3 clamp) reaches r one frame later [EMU, CAM-5 more climb_wall
    /// frames 287-320].
    yaw_out: f32,
    pub r: f32,
    /// The profile matrix row 3: the rig's last eye, and the reference its next call measures +0xdc against (the
    /// look-back never writes it; in the blend the manager writes the blended eye into the vehicle profile only:
    /// `receive_blend`) [Observed 0x4b1623-0x4b167d, 0x4b87d5-0x4b88df; EMU: CAM-5 more look-back].
    pub eye: Vec3,
    pub look: Vec3,
    /// T' (+ the look height); the lock turn aims from last frame's value [0x71af40].
    pub focus: Vec3,
    /// 3.8 Yaw lead (units, [0x718714]), its suppression timer [0x722254], the roll filter `G+0x2a0` and its
    /// target `G+0x298` (units / 125), and last frame's render right axis (native) the lead reads.
    pub lead: f32,
    lead_block: f32,
    pub roll: f32,
    pub roll_target: f32,
    last_right: Vec3,
    /// This call was idle (robot not moving, or a vehicle whose yaw input is allowed): the manager adds dt to
    /// `G+0x25c` (Shared::call).
    pub idle_add: bool,
}

impl Rig {
    /// Init: yaw = heading + 0x8000 (behind), pitch default, +0x78 = D + base distance. The builder leaves the pitch
    /// recenter timer +0xf8 = 1 s at strength +0xfc = 0 in every profile (no pitch effect, but the auto return waits
    /// for it), and the snap-behind sets the recenter target +0x100 to the spawn yaw [EMU, CAM-5 oracle profile dump].
    /// Harness placement (session replay): turn the rig to look along lab yaw `yaw` (units), as if it had settled
    /// there; the eye and distances keep their construction values.
    pub fn face(&mut self, yaw: f32) {
        let yaw = wrap16(yaw);
        self.yaw = yaw;
        self.yaw_out = yaw;
        self.recenter_target = yaw;
    }

    pub fn new(profile: Profile, heading: u16) -> Self {
        let yaw = wrap16(f32::from(heading) + 32768.0);
        Self {
            profile,
            yaw,
            pitch: profile.pitch_default,
            height: profile.start_height,
            eye_distance: 200.0 + profile.base_distance,
            desired: profile.start_distance,
            distance: profile.start_distance,
            look_cooldown: 2.0,
            follow_timer: 0.0,
            speed_fraction: 0.0,
            post_look: 0.0,
            return_ramp: 0.0,
            recenter_yaw: 0.0,
            recenter_pitch: 1.0,
            recenter_strength: 0.0,
            recenter_target: yaw,
            lift: 0.0,
            ran_last_frame: false,
            eye_displacement: 0.0,
            wall: f32::MAX,
            parity: false,
            yaw_out: yaw,
            r: 0.25,
            lead: 0.0,
            lead_block: 0.0,
            roll: 0.0,
            roll_target: 0.0,
            // The render camera starts as the identity matrix: the first frame's lead reads right = native +x [EMU, CAM-5
            // oracle: lead -64 on frame 0 of a sideways run].
            last_right: Vec3::X,
            idle_add: false,
            eye: Vec3::ZERO,
            look: Vec3::ZERO,
            focus: Vec3::ZERO,
        }
    }

    /// The profile selection 0x4a0d2a presets the vehicle profile's recenter: +0xf4 = +0xf8 = 0.75 s at strength
    /// +0xfc = 1 (toward the spawn yaw). Scorponok's one profile is also its vehicle profile, so its robot rig gets it
    /// too (a yaw snap on frame 0 and a 45-frame pitch recenter at strength 1) [EMU, CAM-5 more scorponok_*].
    pub fn vehicle_preset(&mut self) {
        self.recenter_yaw = 0.75;
        self.recenter_pitch = 0.75;
        self.recenter_strength = 1.0;
    }

    /// Manager in the form blend: the blended matrix is written into the vehicle profile (0x4b87d5, rows
    /// 0x4b88c5-0x4b88df), so the vehicle rig's next +0xdc is measured against the blended eye [Observed]. The robot
    /// profile keeps its own last eye.
    pub fn receive_blend(&mut self, eye: Vec3) {
        self.eye = eye;
    }

    /// One rig call (camera.md 3). `ran_last_frame` = the profile was evaluated last frame.
    pub fn tick(&mut self, i: &Input, world: &impl World) {
        let p = self.profile;
        let dt = i.dt;
        // 3.8 lead hold [0x722254]: tested, then counted down (only while positive, not clamped: the oracle shows it
        // settle at -dt) before this frame's look input re-arms it, so the lead starts one frame after the hold
        // reaches zero and a look frame ends at 2.0 [EMU, CAM-5 oracle].
        let free = self.lead_block <= 0.0;
        if self.lead_block > 0.0 {
            self.lead_block -= dt;
        }
        // 3.1 Target point.
        let t = i.position + Vec3::Y * i.lift;
        // L and the wall rays start from the air hull's row 3 when given (CAM-5 air scenarios), else from T.
        let base = i.look_base.map_or(t, |b| b + Vec3::Y * i.lift);
        // 3.2 Distance factor.
        let target_yaw = if i.vehicle { i.vehicle_yaw } else { i.heading };
        let d = rad(wrap16(f32::from(target_yaw) - self.yaw_out));
        self.idle_add = false;
        if i.idle_timer >= 1.0 {
            // Idle branch: r drifts toward 0.1 instead (camera.md 3.2) [EMU, CAM-5 oracle blend scenarios].
            self.r += (0.1 - self.r) * 0.15 * dt;
        } else {
            self.r = (((0.4 * d.sin()).powi(2) + (0.25 + 0.5 * d.cos()).powi(2)).sqrt() * p.r_multiplier).min(1.0);
        }
        // Lock (camera.md 8.1): the focus pointer [0x71871c] is set for this frame's latched lock on foot; while it is
        // set the rig skips the whole look-input block (0x4af718 -> 0x4af912: stick, recenter requests, +0xb8, +0xa0,
        // the [0x722254] re-arm) and the follow / yaw-recenter block (0x4afef2 -> 0x4b0425) with the recenter timer
        // countdown; the pitch rules still run [EMU, CAM-5 more lock_target_side_early / _look_input / lock_while_running].
        let lock = if i.vehicle { None } else { i.lock };
        // +0xbc: the climbing pitch target while climbing (not vaulting), else +0xc0.
        let pitch_target = if i.climb_pitch { p.climb_pitch } else { p.pitch_default };
        // 3.3 Look input.
        let mut yaw_ok = p.flags & 2 != 0;
        let mut looked = false;
        if lock.is_none() {
            let mut pitch_ok = p.flags & 4 != 0 && !i.climb_pitch;
            if i.vehicle && p.follow_cap > 0.0 && i.vehicle_speed.abs() + 1.0 > p.look_speed_limit {
                yaw_ok = false;
                if !i.air {
                    pitch_ok = false;
                }
            }
            if let Some(to) = i.recenter_to {
                self.recenter_target = f32::from(to);
                self.recenter_yaw = 0.75;
                self.recenter_pitch = 0.75;
                self.recenter_strength = 1.0;
            }
            if i.recenter {
                if self.recenter_yaw <= 0.1 {
                    self.recenter_target = f32::from(i.heading_target) + 32768.0;
                    self.recenter_yaw = 0.75;
                    self.recenter_strength = 1.0;
                }
                if self.recenter_pitch <= 0.1 {
                    self.recenter_pitch = 0.75;
                    self.recenter_strength = 1.0;
                }
            }
            let dz = if i.mouse { 0.0 } else { 0.2 };
            let shape = |x: f32| if i.mouse { x } else { (x - dz * x.signum()).powi(3) };
            if yaw_ok && i.stick[0].abs() > dz && self.recenter_yaw <= 0.1 {
                self.recenter_yaw = 0.0;
                self.recenter_pitch = 0.0;
                self.post_look = 0.5;
                self.yaw += i.sensitivity * p.yaw_rate * shape(i.stick[0]) * dt * 30.0;
                looked = true;
            }
            if pitch_ok && i.stick[1].abs() > dz {
                // Pitch input is not gated by the pitch recenter timer and cancels it (CAM-5 oracle
                // robot_pitch_input_pad: the spawn +0xf8 = 1 s reads 0 after frame 0 and the post-look hold runs)
                // [EMU]; whether it also cancels a running yaw recenter is not measured (kept).
                let y = if i.invert { -i.stick[1] } else { i.stick[1] };
                self.recenter_pitch = 0.0;
                self.post_look = 0.5;
                self.pitch = (self.pitch + i.sensitivity * p.pitch_rate * shape(y) * dt * 30.0).clamp(p.pitch_min, p.pitch_max);
                looked = true;
            }
            if looked {
                self.look_cooldown = 2.0;
                // Look input suppresses the yaw lead for 2 s (live foot_follow2.csv: the lead collapses, returns ~2 s later).
                self.lead_block = 2.0;
            }
        }
        if lock.is_some() {
            // Follow / yaw-recenter block skipped (see above).
        } else if !i.vehicle && !i.no_follow {
            // Robot auto-follow (the new sample weighs 2^-100dt: frame-rate dependent, as native).
            // The moving test reads last frame's speed fraction +0xb4 ("one more frame of follow"): CAM-5 oracle, frame 0
            // of a run is still idle (G+0x25c += dt), the cooldown starts counting at frame 1 and the first step comes one
            // frame after it expires [EMU].
            let moving = self.speed_fraction > 0.1;
            let s = if i.run_speed > 0.0 { i.body_speed * 10.0 / i.run_speed } else { 0.0 };
            let w = (-100.0 * dt).exp2();
            self.speed_fraction = s * w + self.speed_fraction * (1.0 - w);
            if moving {
                self.follow_timer = 0.001;
            } else {
                self.idle_add = true;
            }
            if looked {
                self.follow_timer = 0.0;
            }
            // Only while the follow timer runs (0x4aef10, live foot_follow2.csv): the timer drops first, then
            // the look cooldown either counts down or, once expired, the step runs unless the yaw recenter
            // timer (+0xf4) is running. So a look made while standing keeps its full 2 s until the robot moves.
            if self.follow_timer > 0.0 {
                self.follow_timer = (self.follow_timer - dt).max(0.0);
                if self.look_cooldown > 0.0 {
                    self.look_cooldown -= dt;
                } else if self.recenter_yaw <= 0.0 {
                    let d = wrap16(f32::from(i.heading_target) + 32768.0 - self.yaw);
                    let mut a = d.abs();
                    if a > 16384.0 {
                        a = 32768.0 - a;
                    }
                    let f = (rad(a).sin() - 0.5).max(0.0) * d.signum();
                    let step = (f * p.follow_gain * self.speed_fraction).clamp(-p.follow_cap, p.follow_cap);
                    self.yaw += step * dt * 30.0;
                }
            }
        } else if i.vehicle {
            self.speed_fraction = 1.0;
            if !yaw_ok {
                let d = wrap16(f32::from(i.vehicle_yaw) + 32768.0 - self.yaw);
                let s = if i.air { 10.0 } else { i.vehicle_speed.abs() + 1.0 };
                if dt > 0.0 {
                    let step = (k(5.0, dt) * s * p.follow_gain * d / (dt * 30.0 * 4000.0)).clamp(-p.follow_cap, p.follow_cap);
                    self.yaw += step;
                }
                self.recenter_yaw = 0.0;
                self.recenter_pitch = 0.0;
            } else {
                // Yaw input allowed (slow car): no follow, G+0x25c += dt.
                self.idle_add = true;
            }
        }
        if lock.is_none() {
            // Yaw recenter.
            if self.recenter_yaw > 0.0 {
                let d = wrap16(self.recenter_target - self.yaw);
                let step = self.recenter_strength * p.yaw_recenter_gain * d * 0.00025;
                if step.abs() <= 32.0 {
                    self.yaw = self.recenter_target;
                    self.recenter_yaw = 0.0;
                } else {
                    self.yaw += step.clamp(-p.yaw_recenter_cap, p.yaw_recenter_cap) * dt * 30.0;
                }
            }
            // Both recenter timers count down here, before the pitch rules, and only while positive (they settle at a
            // small negative value): the pitch recenter's last frame is the one whose countdown leaves it > 0
            // [EMU, CAM-5 more climb_wall frames 223-224: +0xf8 2.2e-6 -> -0.0167 with the auto return that frame].
            if self.recenter_yaw > 0.0 {
                self.recenter_yaw -= dt;
            }
            if self.recenter_pitch > 0.0 {
                self.recenter_pitch -= dt;
            }
        }
        // Pitch (first match).
        if i.dead {
            self.pitch += (-6000.0 - self.pitch) * k(10.0 / 3.0, dt);
        } else if self.recenter_pitch > 0.0 {
            self.pitch += ((pitch_target - self.pitch) * self.recenter_strength * p.pitch_recenter_gain).clamp(-p.pitch_recenter_cap, p.pitch_recenter_cap) * dt * 30.0;
        } else if self.post_look > 0.0 {
            self.post_look -= dt;
            self.return_ramp = 0.0;
        } else if !i.no_follow {
            let m = if i.transforming { 0.4 } else if i.vehicle && i.vehicle_speed.abs() > 1.0 { 4.0 } else { 1.0 };
            self.return_ramp = (self.return_ramp + dt * m).min(p.return_time);
            let t = self.return_ramp;
            // lerp as pitch (1 - f) + target f with f = ((+0xd8 t) t) +0xc8: bit for bit on all 3946 robot and 1263
            // vehicle auto-return frames of the CAM-5 oracles [EMU].
            let f = p.return_rate * t * t * p.return_shape;
            self.pitch = self.pitch * (1.0 - f) + pitch_target * f;
        }
        // Step 10: the yaw is re-stored as an integer truncated toward zero, then wrapped, every frame (full pad stick:
        // +308 u per frame, not 307.2; a fractional lock yaw -32876.67 -> -32876 -> 32660) [EMU, CAM-5 oracle and
        // more]. This rig runs in the testbed's mirrored convention (yaw = 0x8000 - native), so the truncation applies
        // to the native value, and the rig keeps 0x8000 - yaw equal to the native representative (wrapped range
        // [-0x8000, 0x8000) after this step) so the next frame's fractional steps truncate as the native ones.
        self.yaw = 32768.0 - wrap16((32768.0 - self.yaw).trunc());
        // 3.4 Target height with the carried-object lift and the wall rays.
        let goal_lift = if i.holding { i.carried_height } else { 0.0 };
        self.lift += (goal_lift - self.lift) * p.lift_rate * dt;
        let lifted = p.lift_height_gain * self.lift;
        let (near, far) = if i.dead { (0.5, 0.5) } else { (p.near_height + lifted, p.far_height + lifted) };
        let mut dist = p.base_distance + p.lift_distance_gain * self.lift;
        // Distance lerp(+0x130, +0x134, r): the wall-ray and eye-sweep length and c on a miss. The climb override
        // [0x718708] only replaces +0x128 (0x4b082e-0x4b0846), which the pull-in then compares with c, so it caps the
        // distance (climbing BumbleBee stays 13.25 m back; 20 m only shortens views whose lerp exceeds it)
        // [Observed 0x4b0881 + EMU, CAM-5 more climb sweeps_sample].
        let lerp = p.distance_back + (p.distance_front - p.distance_back) * self.r;
        let desired = if i.climb_distance != 0.0 { i.climb_distance } else { lerp };
        if p.flags & 1 != 0 {
            // Wall rays every other frame (the parity flag reuses the previous result).
            self.parity = !self.parity;
            if self.parity {
                let back = Vec3::new(-rad(self.yaw).sin(), 0.0, -rad(self.yaw).cos());
                // The running value starts at +0x40 (0x4b0891), not +infinity (CAM-2), and +0x40 holds the distance
                // seed +0x48 + 2 lift at this point (written in 3.4), not last frame's output [EMU, CAM-5 oracle].
                let mut best = dist;
                let mut h = p.wall_start;
                while h <= p.wall_end + 1e-6 {
                    if let Some((hit, n)) = world.sweep(base + Vec3::Y * h, back, lerp, p.wall_radius) {
                        if n.y.abs() < 0.7 && hit < best {
                            best = hit;
                        }
                    }
                    if p.wall_step <= 0.0 {
                        break;
                    }
                    h += p.wall_step;
                }
                self.wall = best;
            }
            dist = dist.min(self.wall);
        }
        let hb = dist / 12.0;
        let goal = hb * far + (1.0 - hb) * near;
        let rate = if self.ran_last_frame { (p.height_gain * self.eye_displacement).clamp(0.05, 1.0) } else { 0.05 };
        self.height += (rate * (goal - self.height)).clamp(p.height_min_step, p.height_max_step) * dt * 30.0;
        let focus = t + Vec3::Y * self.height;
        // Lock turn 0x4b0b0f -> 0x4b0da8, after the truncation, the pitch rules and the wall rays, before L: from last
        // frame's focus T' [0x71af40] toward the target, n = d / |d| (native order), goals from the atan table 0x61dd10
        // (`firing::angle_units`, not atan2: up to +-20 u apart), integer steps against the truncated angles, no pitch
        // clamp (-10182 u seen below the -8192 minimum), the yaw left fractional until next frame's step 10. In native
        // units: yaw += wrap(angle(n.x, n.z) - trunc yaw) (dt 30) T; pitch += wrap(angle(1, -n.y) - 0x49c4 - trunc
        // pitch) T. Bit for bit on all 1490 traced locked frames of the oracle [EMU, CAM-5 more lock turn].
        if let Some((target, ramp)) = lock {
            let mirror = |v: Vec3| Vec3::new(v.x, v.y, -v.z);
            let (n, _) = crate::firing::normalise(mirror(target) - mirror(self.focus));
            let native_yaw = 32768.0 - self.yaw;
            let yaw_step = wrap_step(crate::firing::angle_units(n.x, n.z) - native_yaw as i32);
            self.yaw = 32768.0 - ((dt * 30.0) * yaw_step as f32 * ramp + native_yaw);
            let pitch_step = wrap_step(crate::firing::angle_units(1.0, -n.y) - 0x49c4 - self.pitch as i32);
            self.pitch += pitch_step as f32 * ramp;
        }
        // 3.5 Look point and view line.
        let (yaw, pitch) = (rad(self.yaw), rad(self.pitch));
        // From T, not T' (camera.md 3.5; confirmed live 2026-11-27, car-live.md: the car's 1.5 m look
        // point gives the nearly level chase view, +2.1 deg up with the eye 0.98 above the car body; an
        // earlier footage-based reading had measured it from T').
        let look = base + Quat::from_rotation_y(yaw) * Vec3::new(0.0, p.look_distance * pitch.sin(), p.look_distance * pitch.cos());
        let dir = (focus - look).normalize_or_zero();
        // 3.6 Eye sweep, instant pull-in, k(4) ease-out.
        let c = if p.flags & 1 != 0 { world.sweep(focus, dir, lerp, p.eye_radius).map_or(lerp, |(h, _)| h) } else { lerp };
        self.desired = desired;
        if self.desired > c {
            self.desired = c;
            self.distance = c;
        }
        self.distance += (self.desired - self.distance) * k(4.0, dt);
        let eye_goal = focus + dir * self.distance;
        // 3.7 Eye smoothing about the look point (both keep fractions 0.1 in every profile).
        let len = (eye_goal - look).length();
        let q = if len >= self.eye_distance { p.keep_in } else { p.keep_out };
        self.eye_distance = len * (1.0 - q) + self.eye_distance * q;
        let eye = look + (eye_goal - look).normalize_or_zero() * self.eye_distance;
        // +0xdc: measured on every call against the profile's matrix row 3 (`self.eye`: its own last eye, the blended
        // eye for the vehicle profile in the blend), the first one included (the origin after construction: CAM-5
        // oracle frame 0 = |eye|, so frame 1's height rate is 1) [EMU]. The height step reads it only when the profile
        // ran last frame.
        self.eye_displacement = (eye - self.eye).length();
        self.eye = eye;
        self.look = look;
        self.focus = focus;
        self.yaw_out = self.yaw;
        self.ran_last_frame = true;
        // 3.8 Yaw lead (0x4b1683..): [0x722254] counts down, is held at 1 in vehicle form or while locked;
        // raw = +0x14c x dot(last frame's render right (x, z), actor forward (-sin psi, -cos psi)) on foot,
        // unlocked, A+0x62c bit 7 clear and unsuppressed; lead += (raw - lead) k(2.5) (live: ~2240 u at a
        // sideways facing, the 2 s gap after look input).
        if i.vehicle || lock.is_some() {
            self.lead_block = 1.0;
        }
        let raw = if !i.vehicle && lock.is_none() && !i.no_follow && free {
            // last_right is native (native_basis); the rig's heading is the mirrored 0x8000 - native, so the native
            // actor forward (-sin h, -cos h) is (-sin psi, +cos psi) here [EMU, CAM-5 oracle: the old -cos psi flipped
            // the lead whenever the facing had a z component].
            let psi = f32::from(i.heading) * (std::f32::consts::TAU / 65536.0);
            p.lead_gain * (self.last_right.x * -psi.sin() + self.last_right.z * psi.cos())
        } else {
            0.0
        };
        self.lead += (raw - self.lead) * k(2.5, dt);
        // Roll filter G+0x2a0 = 0.95 G+0x2a0 + 0.05 G+0x298, per native frame (per tick here).
        self.roll = 0.95 * self.roll + 0.05 * self.roll_target;
        self.last_right = self.native_basis().0;
    }

    /// The render basis in the native frame (right, up, forward) (0x4b1683..0x4b1af8): forward = normalize(look -
    /// eye); up hint (-sin p' sin a, cos p', -sin p' cos a) with a = yaw + 1.2 lead and p' the view pitch; right =
    /// hint x forward, up = forward x right (0x6124f0); then rotated about its own up by the lead (0x613a60, yaw
    /// increasing: live render yaw = rig yaw + lead) and rolled by roll x 125 units (0x613c00): right toward up for a positive
    /// roll; `tf-tool camera-replay` compares the up row with the oracle's render_matrix row 1 [EMU, air: roll exact].
    pub fn native_basis(&self) -> (Vec3, Vec3, Vec3) {
        let mirror = |v: Vec3| Vec3::new(v.x, v.y, -v.z);
        let f = mirror((self.look - self.eye).normalize_or_zero());
        if f == Vec3::ZERO {
            return (Vec3::X, Vec3::Y, Vec3::Z);
        }
        let units = std::f32::consts::TAU / 65536.0;
        let a = f.x.atan2(f.z) + 1.2 * self.lead * units;
        let pv = f.y.clamp(-1.0, 1.0).asin();
        let hint = Vec3::new(-pv.sin() * a.sin(), pv.cos(), -pv.sin() * a.cos());
        let right = hint.cross(f).normalize_or_zero();
        let up = f.cross(right);
        let q = Quat::from_axis_angle(up, self.lead * units);
        let (right, f) = (q * right, q * f);
        let r = Quat::from_axis_angle(f, self.roll * 125.0 * units);
        (r * right, r * up, f)
    }

    /// Camera orientation in the lab frame: the native render basis (lead, bank, roll) mirrored in z.
    pub fn rotation(&self) -> Quat {
        if (self.look - self.eye).length_squared() < 1e-12 {
            return Quat::IDENTITY;
        }
        let mirror = |v: Vec3| Vec3::new(v.x, v.y, -v.z);
        let (right, up, f) = self.native_basis();
        Quat::from_mat3(&glam::Mat3::from_cols(mirror(right), mirror(up), -mirror(f))).normalize()
    }
}

/// FOV 0x4a1ac0: widescreen mode -> vertical fov = (0.75 x aspect x 4/3 + 0.75) / 2 with aspect =
/// height / width; else 0.75 rad.
pub fn fov(width: f32, height: f32, widescreen: bool) -> f32 {
    if widescreen && width > 0.0 {
        (0.75 * (height / width) * 4.0 / 3.0 + 0.75) / 2.0
    } else {
        0.75
    }
}

/// Field-of-view targets 0x484dd0 (rad): on foot, ground vehicle, air vehicle, vehicle boost. With the
/// widescreen option and x = height / width: (x + 0.75) / 2, (4/3 x + 1) / 2, (1.6 x + 1.2) / 2,
/// (1.7333 x + 1.3) / 2; else 0.75, 1.0, 1.2, 1.3 (live 16:9: 0.65625, 0.875, 1.05, 1.1375).
pub fn zoom_targets(width: f32, height: f32, widescreen: bool) -> [f32; 4] {
    if widescreen && width > 0.0 {
        let x = height / width;
        [(x + 0.75) * 0.5, (x * f32::from_bits(0x3faa_aaab) + 1.0) * 0.5, (x * 1.6 + 1.2) * 0.5, (x * f32::from_bits(0x3fdd_dddd) + 1.3) * 0.5]
    } else {
        [0.75, 1.0, 1.2, 1.3]
    }
}

/// Field-of-view zoom `[0x6fb500]` of the player tick 0x463f40 (car-live.md): it moves toward the form's
/// target at 0.2 rad/s (0.4 down), is the render camera's vertical FOV, and pulls the vehicle profile's
/// near distance (+0x130) in: `base + base (on-foot target - zoom)` with base the profile's value saved
/// when the vehicle profile changed. (+0x50 also moves by `[0x761e3c]`, 0 in play.)
#[derive(Debug, Clone, Copy, Default)]
pub struct Zoom {
    pub value: f32,
    pub base: Option<(&'static str, f32)>,
}

impl Zoom {
    pub fn step(&mut self, robot_target: f32, target: f32, dt: f32) {
        if self.value == 0.0 {
            self.value = robot_target;
        }
        let s = dt * 0.2;
        if target <= self.value {
            self.value -= s + s;
            if self.value <= target {
                self.value = target;
            }
        } else {
            self.value += s;
            if self.value >= target {
                self.value = target;
            }
        }
    }

    /// The vehicle profile's near distance for this zoom.
    pub fn near_distance(&mut self, profile: &Profile, robot_target: f32) -> f32 {
        let base = match self.base {
            Some((name, b)) if name == profile.name => b,
            _ => {
                self.base = Some((profile.name, profile.distance_back));
                profile.distance_back
            }
        };
        (robot_target - self.value) * base + base
    }
}

/// Look-back offsets (a up, b forward) by the vehicle slot index, jump table 0x4b8f38 (indices 0..26) [Observed]:
/// 0 and 26 (OptimusPrime, G1 Optimus) (1.5, 9), 1-2 (BumbleBee, BumbleBee07) (1, 5), 3 (Jazz) (0.5, 4), 5
/// (Ironhide) (1, 6.5), 9 (Barricade) (0.4, 5), every other index (0, -2.5). The key is the vehicle wrapper's +8
/// (0x423440(A)+8), the slot index the actor construction passes to the allocator 0x4702b0 -> 0x469dd0 (corrected
/// 2026-12-06, run log 369: not the DDRIVETYPE; see [`vehicle_slot`]).
pub fn look_back_offsets(slot: u32) -> (f32, f32) {
    match slot {
        0 | 26 => (1.5, 9.0),
        1 | 2 => (1.0, 5.0),
        3 => (0.5, 4.0),
        5 => (1.0, 6.5),
        9 => (0.4, 5.0),
        _ => (0.0, -2.5),
    }
}

/// The vehicle slot index (wrapper +8) of a character's own vehicle by its DDRIVETYPE: the inverse of the actor
/// construction's name -> index -> DDRIVETYPE chain (vehicle-dress.md 5; 0x4709c0..0x471780, switch 0x46a02c)
/// [Observed]. DDRIVETYPE 4 (AMBULANCE) is shared by Ratchet 4, Scorponok 10 and Frenzy 11 (all take the default
/// look-back); any other type is a name outside the table (index 0, DDRIVETYPE 29).
pub fn vehicle_slot(drive_type: u32) -> u32 {
    match drive_type {
        29 => 0,
        51 => 26,
        26 => 1,
        27 => 2,
        36 => 3,
        4 => 4,
        39 => 5,
        40 => 6,
        52 => 27,
        38 => 7,
        33 => 8,
        28 => 9,
        37 => 12,
        41 => 13,
        32 => 14,
        30 => 19,
        34 => 20,
        35 => 21,
        42 => 22,
        46 => 23,
        47 => 24,
        48 => 25,
        _ => 0,
    }
}

/// Ground-vehicle look-back 0x4b8ae7..0x4b8e41 [Observed]: run after the rig, in vehicle form on the ground while
/// RearView is held. The eye = body + up a + forward b (rows 1 and 2 of the body matrix 0x4453d0); a world ray
/// 0x621a90 (mask 2) from body + up a along forward for b moves the eye to the hit point. The camera sits at the
/// eye and looks at eye - 10 forward. `ray(origin, dir, len)` returns the hit distance; a negative b is cast as
/// the segment toward -forward [INFERRED: 0x621a90 takes the segment start + dir len]. Returns (eye, look-at).
pub fn look_back(body: Vec3, up: Vec3, forward: Vec3, slot: u32, ray: impl Fn(Vec3, Vec3, f32) -> Option<f32>) -> (Vec3, Vec3) {
    let (a, b) = look_back_offsets(slot);
    let start = body + up * a;
    let (dir, len) = if b < 0.0 { (-forward, -b) } else { (forward, b) };
    let eye = match ray(start, dir, len) {
        Some(t) if t <= len => start + dir * t,
        _ => start + forward * b,
    };
    (eye, eye - forward * 10.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roll_target_decays_by_14_15_per_60hz_frame() {
        // EMU (camera.md "CAM-1 roll target read"): the filter reads f32(w - f32(dt w) 4) of the host's write w.
        let w = -2.531_250_5_f32;
        let dt = 1.0 / 60.0;
        assert_eq!(roll_target_decay(w, dt).to_bits(), (w - (dt * w) * 4.0).to_bits());
        assert!((roll_target_decay(w, dt) / w - 14.0 / 15.0).abs() < 1e-6);
        assert_eq!(roll_target_decay(0.0, dt), 0.0);
        // A step past zero stores 0 (0x4b846a).
        assert_eq!(roll_target_decay(1.0, 0.3), 0.0);
        assert_eq!(roll_target_decay(-1.0, 0.3), 0.0);
    }

    #[test]
    fn look_back_table_and_ray() {
        assert_eq!(look_back_offsets(26), (1.5, 9.0));
        assert_eq!(look_back_offsets(29), (0.0, -2.5));
        assert_eq!(look_back_offsets(9), (0.4, 5.0));
        // BumbleBee's car (DDRIVETYPE 26) is slot 1: (1, 5); Ironhide 39 -> 5, Barricade 28 -> 9, Optimus 29 -> 0.
        assert_eq!(look_back_offsets(vehicle_slot(26)), (1.0, 5.0));
        assert_eq!(look_back_offsets(vehicle_slot(39)), (1.0, 6.5));
        assert_eq!(look_back_offsets(vehicle_slot(28)), (0.4, 5.0));
        assert_eq!(look_back_offsets(vehicle_slot(29)), (1.5, 9.0));
        assert_eq!(look_back_offsets(vehicle_slot(41)), (0.0, -2.5));
        let (f, u) = (Vec3::Z, Vec3::Y);
        let (eye, at) = look_back(Vec3::ZERO, u, f, 26, |_, _, _| None);
        assert!((eye - Vec3::new(0.0, 1.5, 9.0)).length() < 1e-6);
        assert!((at - Vec3::new(0.0, 1.5, -1.0)).length() < 1e-6);
        // A wall 4 ahead pulls the eye in to the hit point.
        let (eye, _) = look_back(Vec3::ZERO, u, f, 26, |_, _, _| Some(4.0));
        assert!((eye - Vec3::new(0.0, 1.5, 4.0)).length() < 1e-6);
        // Default type: 2.5 behind, cast backwards.
        let (eye, _) = look_back(Vec3::ZERO, u, f, 41, |_, d, l| {
            assert!(d == -Vec3::Z && l == 2.5);
            Some(1.0)
        });
        assert!((eye - Vec3::new(0.0, 0.0, -1.0)).length() < 1e-6);
    }

    #[test]
    fn zoom_matches_live() {
        // 16:9 widescreen targets and the car near distance (live 2026-11-27: 0.875 and 0.78125).
        let t = zoom_targets(1920.0, 1080.0, true);
        assert!((t[0] - 0.65625).abs() < 1e-6 && (t[1] - 0.875).abs() < 1e-6 && (t[2] - 1.05).abs() < 1e-6 && (t[3] - 1.1375).abs() < 1e-5);
        let mut z = Zoom::default();
        z.step(t[0], t[0], 1.0 / 60.0);
        assert_eq!(z.value, t[0]);
        // 0.2 rad/s up: 0.65625 -> 0.875 in ~1.09 s.
        for _ in 0..60 {
            z.step(t[0], t[1], 1.0 / 60.0);
        }
        assert!((z.value - 0.85625).abs() < 1e-4, "{}", z.value);
        for _ in 0..10 {
            z.step(t[0], t[1], 1.0 / 60.0);
        }
        assert_eq!(z.value, t[1]);
        assert!((z.near_distance(&CAR_PROFILE, t[0]) - 0.78125).abs() < 1e-6);
    }

    #[test]
    fn climb_modes() {
        let mut rig = Rig::new(BUMBLEBEE_ROBOT, 0x8000);
        let mut c = Climb::default();
        c.attach();
        // Actor faces the wall with heading 0x4000: recenter toward 0xc000, 20 m override.
        c.manage(&mut rig, 0x4000, 0x4000, true);
        assert_eq!((c.mode, c.distance), (2, 20.0));
        assert_eq!(rig.recenter_target, 0xc000 as f32);
        assert!(c.pitch_rule());
        let mut i = input(0x4000);
        i.climb_distance = c.distance;
        i.climb_pitch = c.pitch_rule();
        for _ in 0..120 {
            c.manage(&mut rig, 0x4000, 0x4000, true);
            rig.tick(&i, &NoWorld);
        }
        assert_eq!(c.mode, 3);
        // The 20 m override caps the distance: behind (r 0.25) it stays at the 13.25 m lerp [EMU, CAM-5 more].
        assert!((rig.desired - 13.25).abs() < 1e-4 && (rig.distance - 13.25).abs() < 1e-4, "{} {}", rig.desired, rig.distance);
        assert!(rig.pitch > 0.0, "climbing pitch looks up: {}", rig.pitch);
        // Mode 3 clamps the yaw to +-8000 of the back of the actor.
        rig.yaw = (0xc000 - 10000) as f32;
        c.manage(&mut rig, 0x4000, 0x4000, true);
        assert_eq!(rig.yaw, (0x4000 + 0x60c0) as f32);
        c.manage(&mut rig, 0x4000, 0x4000, false);
        assert_eq!(c.mode, 4);
        c.manage(&mut rig, 0x4000, 0x4000, false);
        assert_eq!((c.mode, c.distance), (0, 0.0));
        assert!(!c.pitch_rule());
    }

    #[test]
    fn lock_ramp_keeps_the_id() {
        let dt = 1.0 / 60.0;
        let mut r = LockRamp::default();
        // New id: T = 0 that frame, then + dt while < 1, ending at 1 + dt.
        assert_eq!(r.step(Some(0x101), dt), Some(0.0));
        assert_eq!(r.step(Some(0x101), dt), Some(dt));
        for _ in 0..100 {
            r.step(Some(0x101), dt);
        }
        assert!(r.t > 1.0 && r.t < 1.0 + 1.5 * dt, "{}", r.t);
        // Release zeroes T and keeps the id: a same-id re-lock turns with T = dt at once; a new id resets.
        assert_eq!(r.step(None, dt), None);
        assert_eq!(r.step(Some(0x101), dt), Some(dt));
        assert_eq!(r.step(Some(0x202), dt), Some(0.0));
    }

    #[test]
    fn lock_freezes_recenter_and_skips_the_pitch_clamp() {
        let dt = 1.0 / 60.0;
        let mut rig = Rig::new(BUMBLEBEE_ROBOT, 0x8000);
        let mut i = input(0x8000);
        i.dt = dt;
        rig.tick(&i, &NoWorld);
        let timer = rig.recenter_pitch;
        // A target far below: the pitch passes the profile minimum; the spawn pitch timer stays frozen while locked.
        i.lock = Some((rig.focus + Vec3::new(0.0, -12.0, 6.0), 1.0));
        i.stick = [1.0, 1.0];
        for _ in 0..120 {
            rig.tick(&i, &NoWorld);
        }
        assert_eq!(rig.recenter_pitch, timer);
        assert!(rig.pitch < BUMBLEBEE_ROBOT.pitch_min - 1000.0, "{}", rig.pitch);
        assert_eq!(rig.look_cooldown, 2.0);
    }

    #[test]
    fn vault_smoother() {
        let mut c = Climb { mode: 2, ..Climb::default() };
        // Not vaulting: raw point, no smoothing.
        assert_eq!(c.target(Vec3::ONE, 0.1), Vec3::ONE);
        c.vault_start();
        assert!(!c.pitch_rule());
        assert_eq!(c.target(Vec3::ZERO, 0.1), Vec3::ZERO);
        // Armed: s = 1 -> 0.95, k = 0.475, f = 1 - 2^(-0.1 / 0.475).
        let p = c.target(Vec3::X, 0.1);
        let f = 1.0 - 1.0 / (0.1f32 / 0.475).exp2();
        assert!((p.x - f).abs() < 1e-5, "{p:?}");
        c.exit();
        assert_eq!(c.mode, 4);
        assert!(!c.vault);
    }

    fn input(heading: u16) -> Input {
        Input { dt: 1.0 / 30.0, sensitivity: 1.0, heading, heading_target: heading, run_speed: 161.172, ..Input::default() }
    }

    #[test]
    fn rest_pose_behind_and_above() {
        // Native heading 0x8000 faces +Z (-(sin, cos) of 180 deg): the camera sits at -Z, above.
        let mut rig = Rig::new(BUMBLEBEE_ROBOT, 0x8000);
        for _ in 0..300 {
            rig.tick(&input(0x8000), &NoWorld);
        }
        assert!((rig.r - 0.25).abs() < 1e-4);
        assert!((rig.distance - 13.25).abs() < 0.05, "{}", rig.distance);
        assert!(rig.eye.z < -10.0 && rig.eye.y > 2.0, "{:?}", rig.eye);
        assert!(rig.eye.x.abs() < 1e-3);
        // Height goal at dist 12.5: (12.5/12)*1 + (1 - 12.5/12)*2.5 = 0.9375.
        assert!((rig.height - 0.9375).abs() < 0.02, "{}", rig.height);
        let f = rig.rotation() * Vec3::NEG_Z;
        assert!(f.z > 0.9 && f.y < 0.0);
    }

    #[test]
    fn yaw_input_rates_and_dead_zone() {
        let mut rig = Rig::new(BUMBLEBEE_ROBOT, 0x8000);
        let mut i = input(0x8000);
        i.mouse = true;
        i.stick = [1.0, 0.0];
        let y0 = rig.yaw;
        rig.tick(&i, &NoWorld);
        // 1200 units per 1/30 s at full deflection, sensitivity 1.
        assert!((wrap16(rig.yaw - y0) - 1200.0).abs() < 1e-2);
        // Pad: 0.15 is inside the dead zone.
        let mut i = input(0x8000);
        i.stick = [0.15, 0.0];
        let y0 = rig.yaw;
        rig.tick(&i, &NoWorld);
        assert!(wrap16(rig.yaw - y0).abs() < 1e-3);
    }

    #[test]
    fn auto_follow_needs_thirty_degrees() {
        // Running at 20 deg off the view axis: no follow; at 60 deg: follow.
        for (off, moves) in [(20.0f32, false), (60.0, true)] {
            let units = (32768.0 + off * 65536.0 / 360.0) as u16;
            let mut rig = Rig::new(BUMBLEBEE_ROBOT, 0x8000);
            let mut i = input(units);
            i.heading_target = units;
            i.body_speed = 16.1;
            // Past the initial 2 s look cooldown, which only runs while the follow does.
            for _ in 0..131 {
                rig.tick(&i, &NoWorld);
            }
            let y0 = rig.yaw;
            rig.tick(&i, &NoWorld);
            assert_eq!(wrap16(rig.yaw - y0).abs() > 1.0, moves, "off {off}");
        }
    }

    #[test]
    fn look_cooldown_waits_for_movement() {
        // Live (camera foot_follow2.csv): a look while standing keeps the 2 s cooldown until the robot moves; the
        // swing starts ~2 s after running begins, however long the robot stood first.
        let units = (32768.0 + 90.0 * 65536.0 / 360.0) as u16;
        let mut rig = Rig::new(BUMBLEBEE_ROBOT, 0x8000);
        let mut still = input(0x8000);
        still.stick = [1.0, 0.0];
        rig.tick(&still, &NoWorld);
        still.stick = [0.0, 0.0];
        for _ in 0..300 {
            rig.tick(&still, &NoWorld);
        }
        assert!((rig.look_cooldown - 2.0).abs() < 1e-6, "{}", rig.look_cooldown);
        let mut run = input(units);
        run.heading_target = units;
        run.body_speed = 16.1;
        let mut first = None;
        for k in 0..240 {
            let y0 = rig.yaw;
            rig.tick(&run, &NoWorld);
            if first.is_none() && wrap16(rig.yaw - y0).abs() > 1.0 {
                first = Some(k);
            }
        }
        let k = first.expect("no follow");
        assert!((60..=64).contains(&k), "follow began at tick {k} (dt 1/30: 2 s = 60)");
    }

    #[test]
    fn yaw_lead_follows_a_sideways_facing() {
        // Live foot_follow1/2.csv: with the robot facing across the view the render yaw leads the rig yaw by
        // ~2240 units (gain 2250 x the facing term), it collapses after look input and returns ~2 s later.
        let units = std::f32::consts::TAU / 65536.0;
        let mut rig = Rig::new(BUMBLEBEE_ROBOT, 0x8000);
        // Camera behind (rig yaw = heading + 0x8000); then the robot turns 90 deg while standing.
        let mut i = input(0x8000);
        for _ in 0..10 {
            rig.tick(&i, &NoWorld);
        }
        assert!(rig.lead.abs() < 1.0, "{}", rig.lead);
        i.heading = 0x8000 + 0x4000;
        i.heading_target = i.heading;
        for _ in 0..300 {
            rig.tick(&i, &NoWorld);
        }
        // The lead reads last frame's (already led) right axis, so it settles at 2250 cos(lead) ~ 2200.
        assert!((rig.lead.abs() - 2200.0).abs() < 40.0, "lead {}", rig.lead);
        // The render forward is the rig forward rotated by the lead (render yaw = rig yaw + lead).
        let (_, _, f) = rig.native_basis();
        let mirror = |v: Vec3| Vec3::new(v.x, v.y, -v.z);
        let g = mirror((rig.look - rig.eye).normalize());
        let d = wrap16((f.x.atan2(f.z) - g.x.atan2(g.z)) / units);
        // Live: render yaw - rig yaw = 2217..2290 at a sideways facing (foot_follow1/2.csv).
        assert!((d.abs() - 2240.0).abs() < 50.0 && d.signum() == rig.lead.signum(), "basis turn {d} vs lead {}", rig.lead);
        // Look input: suppressed 2 s (lead decays), then back.
        i.stick = [1.0, 0.0];
        rig.tick(&i, &NoWorld);
        i.stick = [0.0, 0.0];
        for _ in 0..55 {
            rig.tick(&i, &NoWorld);
        }
        assert!(rig.lead.abs() < 200.0, "suppressed lead {}", rig.lead);
        for _ in 0..240 {
            rig.tick(&i, &NoWorld);
        }
        assert!(rig.lead.abs() > 1500.0, "lead back {}", rig.lead);
    }

    #[test]
    fn wall_pull_in_is_instant() {
        struct Wall;
        impl World for Wall {
            fn sweep(&self, _: Vec3, _: Vec3, _: f32, _: f32) -> Option<(f32, Vec3)> {
                Some((4.0, Vec3::Z))
            }
        }
        let mut rig = Rig::new(BUMBLEBEE_ROBOT, 0x8000);
        rig.tick(&input(0x8000), &NoWorld);
        rig.tick(&input(0x8000), &Wall);
        assert!((rig.distance - 4.0).abs() < 1e-4);
    }

    #[test]
    fn fov_values() {
        assert!((fov(640.0, 480.0, false) - 0.75).abs() < 1e-6);
        assert!((fov(1280.0, 720.0, true) - 0.65625).abs() < 1e-6);
        assert!((blend_weight(0.0)).abs() < 1e-6 && (blend_weight(1.0) - 1.0).abs() < 1e-6);
    }
}
