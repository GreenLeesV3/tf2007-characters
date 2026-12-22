//! Climb state 3 and the per-tick wall driver (private actor-states.md section 10, re-read with
//! REA 2026-11-29: driver 0x463700, probe 0x4478c0, wall query 0x4481b0, tick B 0x466240).
//!
//! Frames: the native code works in the left-handed D3D frame, where the wall frame
//! `L = n x up` is the actor's right. Here every direction is semantic: `forward` is the
//! actor's facing, `right = forward x up` in the host's right-handed frame, so "right" still
//! means the actor's right. Only the player climbs natively (`A+0x62c & 0x4000`).
use crate::melee::Anim;
use glam::Vec3;

/// Terrain class (surface record / material +0x14, the probe's `[hit+0x34]+0x14` word) of
/// climbable surfaces: 5 = "Building" in the engine's terrain-name table 0x681f04
/// [Unused, Tarmac, Grass, Sand, Mud, Building] (the table-to-material link INFERRED, as in
/// scorponok-digging.md).
pub const TERRAIN_BUILDING: u16 = 5;
/// Former name of [`TERRAIN_BUILDING`].
pub const PRIMITIVE_CLIMBABLE: u16 = TERRAIN_BUILDING;
/// Re-attach cooldown `A+0x41c` armed by every push off (zeroed early on landing).
pub const REATTACH_COOLDOWN: f32 = 2.5;
/// Push-off speed 0x405720(7.5) (ClimbSpeedJumpUp/JumpIn are parsed but never read).
pub const PUSH_OFF_SPEED: f32 = 7.5;
/// Each step commits for at least this long (step timer `C+0x64`).
pub const STEP_TIME: f32 = 0.3;
/// Minimum time in the state (`C+0x68`) before sub 0x11 may leave.
pub const MIN_TIME: f32 = 0.7;
/// Slide down-speed multiplier factor (0x6b7070 = 2.0): `A+0x4ac` = 2 * `C+0x70`.
pub const SLIDE_SCALE: f32 = 2.0;

/// `A+0x62c` climb bits (19..31), cleared by init and exit (`&= 0x7ffff`).
pub mod bits {
    pub const UP: u32 = 0x80000;
    pub const DOWN: u32 = 0x100000;
    pub const LEFT: u32 = 0x200000;
    pub const RIGHT: u32 = 0x400000;
    pub const MOVES: u32 = UP | DOWN | LEFT | RIGHT;
    pub const BLOCK_UP: u32 = 0x800000;
    pub const BLOCK_DOWN: u32 = 0x1000000;
    pub const BLOCK_LEFT: u32 = 0x2000000;
    pub const BLOCK_RIGHT: u32 = 0x4000000;
    pub const BLOCKS: u32 = BLOCK_UP | BLOCK_DOWN | BLOCK_LEFT | BLOCK_RIGHT;
    pub const JUMP_OFF: u32 = 0x8000000;
    /// Cleared by the vault subs (meaning OPEN).
    pub const VAULT_CLEAR: u32 = 0x6000_0000;
    pub const LEDGE: u32 = 0x8000_0000;
    pub const ALL: u32 = !0x7ffff;
}

/// One world ray hit (query 0x621a90).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WallHit {
    pub point: Vec3,
    /// Unit surface normal facing the ray origin.
    pub normal: Vec3,
    /// Terrain class of the hit surface (material +0x14); climbable = [`TERRAIN_BUILDING`].
    pub kind: u16,
}

/// Handle of a destructible-building record (the 0x60-byte instances at [0x72422c], the system
/// that also spawns "BuildHitDust").
pub type Building = u32;

pub trait WallHost {
    /// First hit along `dir` (unit) within `length` (the climb rays use mask 0xb, group 0). Level
    /// triangles are one-sided (0x6390b0): a face seen from behind is no hit.
    fn ray(&mut self, origin: Vec3, dir: Vec3, length: f32) -> Option<WallHit>;
    /// 0x4f0ea0(point, 0): the building record whose position is nearest `point`, among all of
    /// the level's records. None = the level has no records (the array pointer is null); the
    /// probe then reports no wall at all.
    fn building(&mut self, point: Vec3) -> Option<Building>;
    /// 0x4f1780 + 0x4049b0: the piece of `building` nearest `point` (in the building's scaled
    /// local frame) has the damage nibble equal to its type's terminal nibble (type record +0x14
    /// bits 12..15, the cap the blast damage 0x5098c0 clamps to): that piece is destroyed.
    fn destroyed(&mut self, building: Building, point: Vec3) -> bool;
}

/// The actor as the probes see it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Body {
    /// Actor position `A+0x920`: the capsule CENTRE, not the feet (live 2026-10-19; every probe, the
    /// down ray and the piece tests start here).
    pub position: Vec3,
    /// Horizontal unit facing.
    pub forward: Vec3,
    /// Capsule radius `A+0xa48`.
    pub radius: f32,
    /// Body height helper 0x416880 = (`A+0xa4c` + 2) * r * 0.75.
    pub height: f32,
    /// `A+0xa40` (up look-ahead uses twice it).
    pub look_ahead: f32,
}

impl Body {
    fn right(&self) -> Vec3 {
        self.forward.cross(Vec3::Y).normalize_or_zero()
    }
    fn local(&self, l: Vec3) -> Vec3 {
        self.position + self.right() * l.x + Vec3::Y * l.y + self.forward * l.z
    }
}

/// Wall probe 0x4478c0: 0 no wall, 1 climbable, 2 climbable but on a destroyed building piece.
/// Probe points are the origin and, with `multi`, origin +- (r, 0, 0) and origin + (0, H/2, 0);
/// each casts from P - 0.5 f along the facing for 2.0 units and must hit a terrain-class-5
/// surface whose normal is within 60 degrees of the first hit's. The hit record is reused, so
/// the returned hit (normal and point, also the building lookup point) is the **last** probe's.
pub fn probe(host: &mut impl WallHost, body: &Body, origin: Vec3, multi: bool) -> (u8, Option<WallHit>) {
    let mut points = vec![origin];
    if multi {
        points.push(origin + Vec3::new(body.radius, 0.0, 0.0));
        points.push(origin - Vec3::new(body.radius, 0.0, 0.0));
        points.push(origin + Vec3::new(0.0, body.height * 0.5, 0.0));
    }
    let mut first: Option<Vec3> = None;
    let mut last = None;
    for l in points {
        let p = body.local(l);
        let Some(hit) = host.ray(p - body.forward * 0.5, body.forward, 2.0) else { return (0, None) };
        if hit.kind != TERRAIN_BUILDING {
            return (0, None);
        }
        match first {
            None => first = Some(hit.normal),
            Some(f) if f.dot(hit.normal) < 0.5 => return (0, None),
            _ => {}
        }
        last = Some(hit);
    }
    let last = last.expect("at least one probe point");
    let Some(b) = host.building(last.point) else { return (0, None) };
    (if host.destroyed(b, last.point) { 2 } else { 1 }, Some(last))
}

/// Actor-side wall data the driver keeps across states.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Wall {
    /// On-wall bit `A+0x628 & 0x1000000`.
    pub on_wall: bool,
    /// Wall normal `A+0x2e0`.
    pub normal: Vec3,
    /// Re-attach cooldown `A+0x41c`.
    pub cooldown: f32,
    /// Ledge hang / vault mode `A+0x5c4`.
    pub hang: bool,
    /// Building record of the wall `A+0x540` (0x4f0ea0 of the last wall hit; cleared by 0x405630).
    pub building: Option<Building>,
}

/// The state that called the driver this tick (byte table 0x463ec4).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Caller {
    /// State 0: needs the dodge/strafe cooldown `C+0x48` <= 0 and horizontal speed >= 0.01.
    Ordinary { cooldown_clear: bool, horizontal_speed: f32 },
    Climb,
    Strafe,
    /// Jump 0x13: the driver is skipped from jump sub 3 (landing, slam, double jump).
    Jump { sub: u8 },
    Fall,
    Other,
}

/// What the driver asks of the host this tick.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct DriverOut {
    /// The wall query switched to state 3 this tick (0x405090(3), immediate: the driver already
    /// ran the new state's first tick); the value is the slide time seed (`C+0x70`).
    pub enter: Option<f32>,
    /// Actor (and body) velocity for this tick.
    pub velocity: Option<Vec3>,
    /// Body gravity off (`+0x2a &= ~4`) while on the wall.
    pub gravity_off: bool,
    /// Face this direction (heading target from the wall normal: forward = -n).
    pub face: Option<Vec3>,
    /// Push off: add this velocity (horizontal), set the launch bit, leave state 3 for state 0.
    pub push: Option<Vec3>,
    /// A blocked lateral / up move requested climb_idle (0x402460(0x61) inside the driver, after
    /// tick B: this request is the tick's last).
    pub request_idle: bool,
}

/// Push off 0x405720: horizontal shove away from the wall, then the clear-wall helper 0x405630
/// (ledge bit, on-wall bit, `A+0x540`), 2.5 s cooldown.
pub fn push_off(wall: &mut Wall, climb: Option<&mut Climb>, speed: f32) -> Vec3 {
    let dir = wall.normal.with_y(0.0).normalize_or_zero();
    clear_wall(wall, climb);
    wall.cooldown = REATTACH_COOLDOWN;
    dir * speed
}

/// Clear-wall helper 0x405630 (the state-3 -> state-0 switch is the host's: `Climb::left`).
fn clear_wall(wall: &mut Wall, climb: Option<&mut Climb>) {
    wall.on_wall = false;
    wall.hang = false;
    wall.building = None;
    if let Some(c) = climb {
        c.bits &= !bits::LEDGE;
        c.left = true;
    }
}

/// Slide seed for an attach from jump/fall: -(vy + 10), if positive x 0.02 clamped 0.25..1.5.
pub fn slide_seed(vertical_speed: f32) -> f32 {
    let v = -(vertical_speed + 10.0);
    if v > 0.0 { (v * 0.02).clamp(0.25, 1.5) } else { v }
}

/// Climb speeds (AnimControl ClimbSpeedUp/Down/Lateral, def+0x204..0x20c), unscaled.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Speeds {
    pub up: f32,
    pub down: f32,
    pub lateral: f32,
}

/// Wall driver 0x463700 (after the controller ticks, before animation and the mover).
/// `climb` is the running state 3 (None in the other callers); the wall query's attach creates it
/// here (state switches are immediate). `group_current` = the requested group is already the
/// group of the current climb sub (0x40f980).
#[allow(clippy::too_many_arguments)]
pub fn driver(
    wall: &mut Wall,
    climb: &mut Option<Climb>,
    host: &mut impl WallHost,
    body: &Body,
    caller: Caller,
    can_climb: bool,
    holding: bool,
    vertical_speed: f32,
    speeds: Speeds,
    group_current: bool,
    dt: f32,
) -> DriverOut {
    let mut out = DriverOut::default();
    let allowed = match caller {
        Caller::Ordinary { cooldown_clear, horizontal_speed } => cooldown_clear && horizontal_speed >= 0.01,
        Caller::Jump { sub } => sub < 3,
        Caller::Climb | Caller::Strafe | Caller::Fall => true,
        Caller::Other => false,
    };
    if !allowed {
        return out;
    }
    // The vault / ledge hang mover runs instead (host: 0x447ca0).
    if wall.hang {
        out.velocity = Some(Vec3::ZERO);
        out.gravity_off = true;
        return out;
    }
    // Wall query 0x4481b0.
    if wall.cooldown > 0.0 {
        wall.cooldown -= dt;
        return out;
    }
    if !can_climb || holding {
        return out;
    }
    let was = wall.on_wall;
    match probe(host, body, Vec3::new(0.0, 0.0, body.radius), true) {
        (1, Some(hit)) => {
            wall.on_wall = true;
            wall.normal = hit.normal;
            if !was {
                let seed = match caller {
                    Caller::Jump { .. } | Caller::Fall => slide_seed(vertical_speed),
                    // Natively C+0x70 is not reset for these entries (stale value) [port: 0].
                    _ => 0.0,
                };
                // 0x405090(3): exit, factory, init 0x4269a0 run now.
                *climb = Some(Climb::init(seed));
                out.enter = Some(seed);
            }
            wall.building = host.building(hit.point);
        }
        _ if was => {
            out.push = Some(push_off(wall, climb.as_mut(), PUSH_OFF_SPEED));
            return out;
        }
        _ => {
            clear_wall(wall, climb.as_mut());
            return out;
        }
    }
    // Standing on a destroyed piece of the wall's building: jump off (sub 0xb), gravity stays on.
    if let Some(b) = wall.building {
        if host.destroyed(b, body.position) {
            if let Some(c) = climb.as_mut() {
                c.step = if c.sub != 0xb { STEP_TIME } else { 0.0 };
                c.sub = 0xb;
            }
            return out;
        }
    }
    let n = wall.normal;
    out.gravity_off = true;
    out.face = Some(-n);
    let mut velocity = -n;
    // Wall frame: native L = n x up (the actor's right), U = L x n (in-plane up).
    let right = n.cross(Vec3::Y).normalize_or_zero() * -1.0;
    let up = n.cross(right).normalize_or_zero();
    let mut dir = 0;
    let Some(c) = climb.as_mut() else {
        // No move bits outside state 3: dir 0, the actor hangs still.
        out.velocity = Some(Vec3::ZERO);
        return out;
    };
    // First driver tick after init: one probe above the head.
    if std::mem::take(&mut c.first_probe) {
        let (r, _) = probe(host, body, Vec3::new(0.0, 1.15 * body.height, body.radius), false);
        if r == 0 {
            c.bits |= bits::LEDGE;
            wall.hang = true;
        }
    }
    // The move probes are single-point (all four driver calls 0x4639bc..0x463b74 pass multi 0).
    // Right is tested first; left only when the right bit is clear.
    if c.bits & bits::RIGHT != 0 {
        if probe(host, body, Vec3::new(0.5 * body.radius, 0.0, body.radius), false).0 == 1 {
            velocity += right * speeds.lateral;
            dir = 4;
        } else {
            c.bits |= bits::BLOCK_RIGHT;
            out.request_idle = true;
        }
    } else if c.bits & bits::LEFT != 0 {
        if probe(host, body, Vec3::new(-0.5 * body.radius, 0.0, body.radius), false).0 == 1 {
            velocity -= right * speeds.lateral;
            dir = 3;
        } else {
            c.bits |= bits::BLOCK_LEFT;
            out.request_idle = true;
        }
    }
    // Up is tested first; down only when the up bit is clear.
    if c.bits & bits::UP != 0 {
        match probe(host, body, Vec3::new(0.0, 1.05 * body.height, body.radius), false).0 {
            1 => {
                velocity += up * speeds.up;
                dir = 1;
            }
            2 => {
                c.bits |= bits::BLOCK_UP;
                out.request_idle = true;
            }
            _ => {
                // Ledge: bit 31, A+0x5c4 = 1 (and A+0x414 = 0, meaning OPEN).
                c.bits |= bits::LEDGE;
                wall.hang = true;
            }
        }
    } else if c.bits & bits::DOWN != 0 {
        // Ray 2r straight down from the position (mask 0xb).
        if host.ray(body.position, Vec3::NEG_Y, 2.0 * body.radius).is_some() {
            out.push = Some(push_off(wall, Some(c), PUSH_OFF_SPEED));
            return out;
        }
        velocity -= up * speeds.down * c.down_scale;
        c.bits &= !bits::LEDGE;
        dir = 2;
    }
    if dir == 0 || !group_current {
        velocity = Vec3::ZERO;
    } else {
        // Look ahead: position + normalise(v + n) * k (k = 2 A+0xa40 going up, r otherwise).
        let k = if dir == 1 { 2.0 * body.look_ahead } else { body.radius };
        let ahead = body.position + (velocity + n).normalize_or_zero() * k;
        match wall.building {
            Some(b) if host.destroyed(b, ahead) => {
                // A destroyed piece ahead: press into the wall, back to idle, this way blocked.
                velocity = -n;
                if c.sub != 0x12 {
                    c.sub = 2;
                }
                c.step = 0.0;
                c.bits &= !bits::MOVES;
                c.bits |= match dir {
                    1 => bits::BLOCK_UP,
                    2 => bits::BLOCK_DOWN,
                    3 => bits::BLOCK_LEFT,
                    _ => bits::BLOCK_RIGHT,
                };
            }
            _ => c.bits &= !bits::BLOCKS,
        }
    }
    out.velocity = Some(velocity);
    if c.bits & bits::JUMP_OFF != 0 {
        out.push = Some(push_off(wall, Some(c), PUSH_OFF_SPEED));
    }
    out
}

/// Stick direction 0x40f8d0 on the raw pad stick: dominant axis (ties to y), threshold 0.75.
/// 3 up, 4 down, 5 left, 6 right, 0 none (native -1).
pub fn stick_dir(x: f32, y: f32) -> u8 {
    if x.abs() <= y.abs() {
        if y > 0.75 {
            return 3;
        }
        if y < -0.75 {
            return 4;
        }
    } else {
        if x < -0.75 {
            return 5;
        }
        if x > 0.75 {
            return 6;
        }
    }
    0
}

/// Group of a climb sub (0x40f980).
pub fn group(sub: u8) -> &'static str {
    match sub {
        3 => "climb_up",
        4 => "climb_down",
        5 => "climb_left",
        6 => "climb_right",
        _ => "climb_idle",
    }
}

fn move_bit(sub: u8) -> u32 {
    match sub {
        3 => bits::UP,
        4 => bits::DOWN,
        5 => bits::LEFT,
        6 => bits::RIGHT,
        _ => 0,
    }
}

fn block_bit(sub: u8) -> u32 {
    match sub {
        3 => bits::BLOCK_UP,
        4 => bits::BLOCK_DOWN,
        5 => bits::BLOCK_LEFT,
        6 => bits::BLOCK_RIGHT,
        _ => 0,
    }
}

/// Climb state 3 (init 0x4269a0, tick B 0x466240, exit 0x426a00).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Climb {
    pub sub: u8,
    /// Step timer `C+0x64`.
    pub step: f32,
    /// Minimum time `C+0x68`.
    pub min_time: f32,
    /// Slide time `C+0x70`.
    pub slide: f32,
    /// Down-speed multiplier `A+0x4ac`.
    pub down_scale: f32,
    /// Off-wall air time `C+0x6c` (subs 0xd..0xf; no reader found).
    pub air_time: f32,
    /// `A+0x62c` bits 19..31.
    pub bits: u32,
    first_probe: bool,
    /// Once-flag `C+0x58 & 2` (attach shake, landing shake).
    shaken: bool,
    /// Set by a push off: the host leaves state 3 for state 0.
    pub left: bool,
    /// Camera shakes requested (0x462300).
    pub shakes: u32,
}

/// Per-tick inputs of tick B.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Inputs {
    /// Raw pad stick (`A+0x668`, `A+0x66c`).
    pub stick: (f32, f32),
    /// Stick magnitude `A+0x660` (sub 0x10's early exit).
    pub stick_magnitude: f32,
    /// Jump input `A+0x684 & 1` this tick.
    pub jump: bool,
    /// ClimbOver ability (def+0x1b4 & 0x100000).
    pub climb_over: bool,
    /// A ray 8 units straight down (mask 2) hits.
    pub ground_within_8: bool,
    /// Airborne bit `A+0xa88 & 1` (subs 0xe / 0xf).
    pub airborne: bool,
}

/// What a tick asks of the host.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ClimbOut {
    /// Leave for state 0.
    pub exit: bool,
    /// Push off now (sub 0xb with ground within 8).
    pub push: bool,
    /// Vault started (jump_on_roof requested): the host runs the vault mover.
    pub vault: bool,
    /// Sub 0 ran this tick (climb attach 0x466884 writes GameCamera climb mode 1 every such tick).
    pub attach: bool,
    /// Off-wall landing shake 0x4623a0(1, 1, 0.7, 0.75), scaled by the vertical speed (subs 0xe / 0xf).
    pub land_shake: bool,
    /// Sub 0xe: GameCamera climb mode := 4 when it is non-zero.
    pub camera_exit: bool,
}

impl Climb {
    pub fn init(slide_seed: f32) -> Self {
        Self { min_time: MIN_TIME, slide: slide_seed, down_scale: 1.0, first_probe: true, ..Self::default() }
    }

    /// 0x40f9d0: a direction changes the sub only once the step timer is 0, re-arming 0.3 s on a change.
    fn set_dir(&mut self, d: u8) {
        if d != 0 && self.step == 0.0 {
            if self.sub != d {
                self.step = STEP_TIME;
            }
            self.sub = d;
        }
    }

    /// 0x40fa00: ClimbOver and the ledge bit -> sub 7.
    fn ledge_check(&mut self, climb_over: bool) {
        if climb_over && self.bits & bits::LEDGE != 0 {
            self.sub = 7;
        }
    }

    /// Tick B 0x466240.
    pub fn tick(&mut self, anim: &mut impl Anim, wall: &Wall, input: Inputs, dt: f32) -> ClimbOut {
        let mut out = ClimbOut::default();
        self.min_time = (self.min_time - dt).max(0.0);
        let d = stick_dir(input.stick.0, input.stick.1);
        match self.sub {
            0 | 0x13..=u8::MAX => {
                out.attach = true;
                self.step = 0.0;
                if !self.shaken {
                    self.shaken = true;
                    self.shakes += 1;
                }
                if self.slide > 0.0 {
                    self.sub = 0x12;
                    anim.force("climb_down");
                } else {
                    anim.request("climb_attach");
                    if !anim.has("climb_attach") || anim.active("climb_attach") {
                        self.sub = 1;
                    }
                }
            }
            1 => {
                self.shaken = false;
                self.sub = 2;
            }
            2 => {
                if input.jump {
                    self.sub = 0xb;
                    return out;
                }
                self.step = (self.step - dt).max(0.0);
                anim.request("climb_idle");
                if d != 0 && self.bits & block_bit(d) == 0 {
                    // The stick's group is requested even while the step timer holds the sub.
                    self.set_dir(d);
                    anim.request(group(d));
                }
                self.ledge_check(input.climb_over);
            }
            3..=6 => {
                self.bits &= !bits::MOVES;
                if input.jump {
                    self.sub = 0xb;
                    return out;
                }
                if !wall.on_wall {
                    self.sub = 0x11;
                    return out;
                }
                self.set_dir(d);
                self.bits |= move_bit(self.sub);
                anim.request(group(self.sub));
                self.step = (self.step - dt).max(0.0);
                // The stick release and the ledge check wait for the step to run out.
                if self.step == 0.0 {
                    if d == 0 {
                        anim.request("climb_idle");
                        self.step = STEP_TIME;
                        self.bits &= !bits::MOVES;
                        self.sub = 2;
                    }
                    self.ledge_check(input.climb_over);
                }
            }
            7 => {
                self.bits &= !(bits::MOVES | bits::VAULT_CLEAR);
                anim.request("jump_on_roof");
                self.sub = 8;
                out.vault = true;
            }
            8 => {
                self.bits &= !bits::VAULT_CLEAR;
                if (anim.active("jump_on_roof") && anim.progress() >= 1.0) || !wall.on_wall {
                    self.sub = 0x11;
                }
            }
            9 | 0xa => {}
            0xb => {
                if input.ground_within_8 {
                    self.sub = 0xf;
                    out.push = true;
                } else {
                    self.sub = 0xc;
                }
            }
            0xc => {
                anim.request("offwalljump");
                if anim.active("offwalljump") {
                    self.bits |= bits::JUMP_OFF;
                    self.air_time = 0.0;
                    self.sub = 0xd;
                }
            }
            // 0xd..0x10 run only when the driver skipped the push off of 0xc / 0xb this tick
            // (a non-zero pull A+0x300 skips the driver): ported as read, normally unreachable.
            0xd => {
                self.air_time += dt;
                if anim.active("offwalljump") && anim.progress() >= 1.0 {
                    anim.request("offwallfall");
                    self.sub = 0xe;
                }
            }
            0xe => {
                if input.airborne {
                    self.air_time += dt;
                    return out;
                }
                if !self.shaken {
                    out.land_shake = true;
                    self.shaken = true;
                }
                anim.request("offwallland");
                out.camera_exit = true;
                if anim.active("offwallland") {
                    self.sub = 0x10;
                }
            }
            0xf => {
                if input.airborne && anim.has("offwallquickdrop") {
                    self.air_time += dt;
                    anim.request("offwallquickdrop");
                    return out;
                }
                if !self.shaken {
                    out.land_shake = true;
                    self.shaken = true;
                }
                self.sub = 0x11;
            }
            0x10 => {
                if anim.active("offwallland") {
                    let p = anim.progress();
                    if p >= 1.0 || (p >= 0.3 && input.stick_magnitude > 0.5) {
                        self.sub = 0x11;
                    }
                }
            }
            0x11 => {
                if self.min_time == 0.0 {
                    out.exit = true;
                }
            }
            _ => {
                // 0x12 slide: down only (up / left / right cleared), speed x 2 C+0x70.
                self.down_scale = SLIDE_SCALE * self.slide;
                self.bits = (self.bits & !(bits::UP | bits::LEFT | bits::RIGHT)) | bits::DOWN;
                self.slide -= dt;
                if self.bits & bits::BLOCK_DOWN != 0 {
                    self.bits &= !bits::MOVES;
                    self.sub = 0xb;
                } else if !wall.on_wall {
                    self.sub = 0x11;
                } else if self.slide < 0.0 {
                    self.sub = 2;
                    self.bits &= !bits::MOVES;
                    self.down_scale = 1.0;
                }
            }
        }
        out
    }
}

/// Vault cast request mode (0x447ca0 passes 0xa to 0x61fe60): bit 8 = the static triangle test's low bound
/// is -1e-6 instead of -r (camera.md CAM-2), so a sphere that starts touching a face reports t ~ 0.
pub const VAULT_CAST_MODE: u32 = 0xa;
/// Vault cast group mask (only group-0 body shapes; the static world is always tested).
pub const VAULT_CAST_GROUPS: u32 = 1;
/// Headroom cast length (0x42480000) and the lift above the box top (5.0 = [0x68e428]).
pub const VAULT_HEADROOM: f32 = 50.0;
pub const VAULT_LIFT: f32 = 5.0;

/// Inputs of the vault split 0x447ca0 (actor-states.md 10.11), all in the native frame (y up; a z-mirrored
/// host converts before and after).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VaultInputs {
    /// Bone-0 translation of the jump_on_roof hierarchy evaluated at the clip endpoint L, model space
    /// (scratch buffer 0x6f59a0) [INFERRED: bone 0; whether it carries the actor SCALE is open].
    pub root: Vec3,
    /// Heading word `A+0x5fe` (sign-extended into the turn).
    pub heading: i16,
    /// Reference position `A+0xb5c..0xb64` (the script record position) [INFERRED: equal to `A+0x920`
    /// at this point].
    pub reference: Vec3,
    /// Body position `A+0x920..0x928` (the base of dy and d_h).
    pub position: Vec3,
    /// Body broadphase box height H = hi.y - lo.y (0x6232d0).
    pub height: f32,
    /// Cast sphere radius `A+0xa48`.
    pub radius: f32,
    /// Clip endpoint L (0x562230: original frames + first frame), layer rate `C+0x9c`, progress `C+0x98`.
    pub endpoint: f32,
    pub rate: f32,
    pub progress: f32,
}

/// Rise / forward phases the root callback 0x424290 steps (`A+0x458..0x468`, `A+0x254`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct VaultMotion {
    /// Rise time left `A+0x460`.
    pub rise: f32,
    /// Forward time left `A+0x464`.
    pub forward: f32,
    /// Body rise speed `A+0x458` = |dy| / rise.
    pub rise_rate: f32,
    /// Body forward speed `A+0x45c` = d_h / (R - rise).
    pub forward_rate: f32,
    /// Root height still to cancel `A+0x468` (starts at -root.y).
    pub root_y: f32,
    /// Pose root offset y `A+0x254` accumulated by the rise phase (ends near -root.y).
    pub root_offset_y: f32,
    /// Pose root offset along the model's own forward axis (`A+0x250` / `A+0x258`: minus the body's forward steps
    /// turned back by the heading). The pose adds both offsets to the clip root, so the drawn body stays on the actor.
    pub root_offset_forward: f32,
}

/// One root-callback step: the body's rise and its travel along the facing this tick.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct VaultStep {
    pub up: f32,
    pub forward: f32,
}

impl VaultMotion {
    /// 0x424290 while `A+0x5c4` != 0 [Observed 0x424343..0x424562]. A phase runs only while its time is
    /// > 0 (a NaN never runs). Rise: the pose root offset moves by `A+0x468` / `A+0x460` * dt (both then
    /// count down, so the offset ramps linearly to -root.y) and the body rises dt * `A+0x458`, a full
    /// tick even when less time is left (the last tick overshoots). Forward (after the rise): the body
    /// moves dt * `A+0x45c` along -row 2 of the yaw matrix `A+0x8f0` (the facing) and `A+0x464` counts
    /// down; the matching pose offset (the step turned into model space) is not kept here.
    pub fn step(&mut self, dt: f32) -> VaultStep {
        if self.rise > 0.0 {
            let step = ((f64::from(self.root_y) / f64::from(self.rise)) * f64::from(dt)) as f32;
            let up = dt * self.rise_rate;
            self.root_y -= step;
            self.root_offset_y += step;
            self.rise -= dt;
            VaultStep { up, forward: 0.0 }
        } else if self.forward > 0.0 {
            let forward = dt * self.forward_rate;
            self.forward -= dt;
            self.root_offset_forward -= forward;
            VaultStep { up: 0.0, forward }
        } else {
            VaultStep::default()
        }
    }
}

/// The split's result: the turned clip root P, both casts, the target T (`A+0xb0..0xb8`) and the phases.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct VaultPlan {
    /// P = the planar clip root turned by the heading + 180 degrees (x, z).
    pub turned: (f32, f32),
    /// Cast 1 origin O.
    pub origin: Vec3,
    /// Cast 1 travel t1 (50 on a miss).
    pub headroom: f32,
    /// Cast 2 travel t2 (None = miss: T.y falls back to the reference height).
    pub roof: Option<f32>,
    pub target: Vec3,
    pub dy: f32,
    pub dh: f32,
    /// Remaining clip time R = (L / rate) * (1 - progress).
    pub remaining: f32,
    pub motion: VaultMotion,
}

/// The vault split 0x447ca0 (actor-states.md 10.11 "Port recipe"). `cast(origin, dir, len, r)` is the sphere
/// cast 0x61fe60 (mode [`VAULT_CAST_MODE`], group mask [`VAULT_CAST_GROUPS`]) in the native frame and returns
/// the centre's travel to the first contact. x87 temporaries are kept in f64 and rounded where the native
/// stores. Degenerate splits (|dy| = 0, dy = d_h = 0, rate 0) give NaN or infinite times natively, which never
/// run a phase; here every non-finite time or rate is 0 (same behaviour, serialisable).
pub fn vault_plan(i: &VaultInputs, mut cast: impl FnMut(Vec3, Vec3, f32, f32) -> Option<f32>) -> VaultPlan {
    // 1-2. n = -root; its planar part turned by 0x5bd240 with angle heading + 0x8000 (not wrapped; the
    // table index masks): x' = x c + z s, z' = z c - x s, one f32 rounding each.
    let table = crate::rotation::sine_table_single();
    let a = i32::from(i.heading) + 0x8000;
    let c = f64::from(table[((a.wrapping_add(0x4000) >> 1) & 0x7fff) as usize]);
    let s = f64::from(table[((a >> 1) & 0x7fff) as usize]);
    let (nx, nz) = (f64::from(-i.root.x), f64::from(-i.root.z));
    let turned = ((nx * c + nz * s) as f32, (nz * c - nx * s) as f32);
    // 3-4. H in extended precision per use; O above the reference by H + 5.
    let h = f64::from(i.height);
    let r = i.radius;
    let origin = Vec3::new(
        (f64::from(turned.0) + f64::from(i.reference.x)) as f32,
        ((h + f64::from(i.reference.y)) + f64::from(VAULT_LIFT)) as f32,
        (f64::from(turned.1) + f64::from(i.reference.z)) as f32,
    );
    // 5. Headroom straight up; the hit flag is ignored, a miss leaves the full length.
    let headroom = cast(origin, Vec3::Y, VAULT_HEADROOM, r).unwrap_or(VAULT_HEADROOM);
    // 6. Down from the top of the headroom; the column ends exactly at the reference height.
    let top = Vec3::new(origin.x, origin.y + headroom, origin.z);
    let length = ((h + f64::from(headroom)) + f64::from(VAULT_LIFT)) as f32;
    let roof = cast(top, Vec3::NEG_Y, length, r);
    // 7. Hit: sphere centre at contact, minus r, plus half the box. Miss: the reference height.
    let ty = match roof {
        Some(t2) => ((f64::from(top.y + -t2) - f64::from(r)) + h * 0.5) as f32,
        None => i.reference.y,
    };
    let target = Vec3::new(origin.x, ty, origin.z);
    // 9. Against the body position, not the reference.
    let (dx, dy, dz) = (target.x - i.position.x, target.y - i.position.y, target.z - i.position.z);
    let ady = dy.abs();
    let root = (f64::from(((f64::from(dx) * f64::from(dx)) + f64::from(dz) * f64::from(dz)) as f32)).sqrt();
    let dh = root as f32;
    let sum = (root + f64::from(ady)) as f32;
    // 10. R unstored; the forward rate divides by R minus the stored rise.
    let remaining = (f64::from(i.endpoint) / f64::from(i.rate)) * (1.0 - f64::from(i.progress));
    let inv = 1.0 / f64::from(sum);
    let rise = ((f64::from(ady) * inv) * remaining) as f32;
    let forward = ((inv * f64::from(dh)) * remaining) as f32;
    let rise_rate = (f64::from(ady) / f64::from(rise)) as f32;
    let forward_rate = (f64::from(dh) / (remaining - f64::from(rise))) as f32;
    let finite = |x: f32| if x.is_finite() { x } else { 0.0 };
    VaultPlan {
        turned,
        origin,
        headroom,
        roof,
        target,
        dy,
        dh,
        remaining: finite(remaining as f32),
        motion: VaultMotion {
            rise: finite(rise),
            forward: finite(forward),
            rise_rate: finite(rise_rate),
            forward_rate: finite(forward_rate),
            root_y: -i.root.y,
            root_offset_y: 0.0,
            root_offset_forward: 0.0,
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A climbable vertical wall z = 5 facing -Z, from y 0 to `top`, plus a floor at y = 0. One
    /// building record; pieces with y inside `destroyed` (if any) are destroyed.
    struct Plane {
        top: f32,
        buildings: bool,
        destroyed: Option<(f32, f32)>,
    }

    impl Plane {
        fn new(top: f32) -> Self {
            Self { top, buildings: true, destroyed: None }
        }
    }

    impl WallHost for Plane {
        fn ray(&mut self, o: Vec3, d: Vec3, len: f32) -> Option<WallHit> {
            if d.z > 1e-6 {
                let t = (5.0 - o.z) / d.z;
                let p = o + d * t;
                if (0.0..=len).contains(&t) && p.y >= 0.0 && p.y <= self.top {
                    return Some(WallHit { point: p, normal: Vec3::NEG_Z, kind: TERRAIN_BUILDING });
                }
            }
            if d.y < -1e-6 {
                let t = -o.y / d.y;
                if (0.0..=len).contains(&t) {
                    return Some(WallHit { point: o + d * t, normal: Vec3::Y, kind: 1 });
                }
            }
            None
        }
        fn building(&mut self, _: Vec3) -> Option<Building> {
            self.buildings.then_some(0)
        }
        fn destroyed(&mut self, _: Building, p: Vec3) -> bool {
            self.destroyed.is_some_and(|(lo, hi)| p.y > lo && p.y < hi)
        }
    }

    struct A {
        active: &'static str,
        progress: f32,
    }
    impl Anim for A {
        fn request(&mut self, g: &str) {
            if g.starts_with("climb") || g == "jump_on_roof" || g == "offwalljump" {
                self.active = match g {
                    "climb_attach" => "climb_attach",
                    "climb_idle" => "climb_idle",
                    "climb_up" => "climb_up",
                    "climb_down" => "climb_down",
                    "climb_left" => "climb_left",
                    "climb_right" => "climb_right",
                    "jump_on_roof" => "jump_on_roof",
                    "offwalljump" => "offwalljump",
                    _ => self.active,
                };
            }
        }
        fn force(&mut self, g: &str) {
            self.request(g)
        }
        fn has(&self, _: &str) -> bool {
            true
        }
        fn active(&self, g: &str) -> bool {
            self.active == g
        }
        fn progress(&self) -> f32 {
            self.progress
        }
        fn lock_before(&self) -> f32 {
            0.0
        }
    }

    fn body(y: f32) -> Body {
        Body { position: Vec3::new(0.0, y, 3.4), forward: Vec3::Z, radius: 1.5, height: 6.0, look_ahead: 1.0 }
    }

    fn stick(x: f32, y: f32) -> Inputs {
        Inputs { stick: (x, y), climb_over: true, ground_within_8: true, ..Inputs::default() }
    }

    const SPEEDS: Speeds = Speeds { up: 2.2, down: 6.5, lateral: 2.3 };

    #[test]
    fn walking_into_the_wall_attaches_and_climbs_up_to_the_ledge() {
        let mut host = Plane::new(20.0);
        let mut wall = Wall::default();
        let mut climb = None;
        let caller = Caller::Ordinary { cooldown_clear: true, horizontal_speed: 3.0 };
        let out = driver(&mut wall, &mut climb, &mut host, &body(0.0), caller, true, false, 0.0, SPEEDS, true, 0.016);
        // The state switch is immediate: the attach tick already ran state 3's first driver pass
        // (no move bits: the actor hangs still; the head probe found the wall).
        assert_eq!(out.enter, Some(0.0));
        assert!(wall.on_wall && out.gravity_off && wall.building == Some(0) && !wall.hang);
        assert_eq!(out.face, Some(Vec3::Z));
        assert_eq!(out.velocity, Some(Vec3::ZERO));
        let mut c = climb.take().unwrap();
        let mut a = A { active: "", progress: 0.0 };
        // Attach -> idle -> up on the stick.
        for _ in 0..3 {
            c.tick(&mut a, &wall, stick(0.0, 1.0), 0.016);
        }
        assert_eq!(c.sub, 3);
        c.tick(&mut a, &wall, stick(0.0, 1.0), 0.016);
        let mut climb = Some(c);
        let out = driver(&mut wall, &mut climb, &mut host, &body(0.0), Caller::Climb, true, false, 0.0, SPEEDS, true, 0.016);
        let v = out.velocity.unwrap();
        assert!((v.y - 2.2).abs() < 1e-5 && (v.z - 1.0).abs() < 1e-5, "{v:?}");
        // Near the top the up probe finds nothing: ledge -> vault (ClimbOver) once the step ran out.
        let mut c2 = climb.clone();
        c2.as_mut().unwrap().bits |= bits::UP;
        let out = driver(&mut wall, &mut c2, &mut host, &body(15.0), Caller::Climb, true, false, 0.0, SPEEDS, true, 0.016);
        assert_eq!(out.velocity, Some(Vec3::ZERO));
        let mut c2 = c2.unwrap();
        assert!(c2.bits & bits::LEDGE != 0 && wall.hang);
        c2.tick(&mut a, &wall, stick(0.0, 1.0), 0.016);
        assert_eq!(c2.sub, 3, "the ledge check waits for the 0.3 s step");
        c2.step = 0.0;
        c2.tick(&mut a, &wall, stick(0.0, 1.0), 0.016);
        assert_eq!(c2.sub, 7);
        assert!(c2.tick(&mut a, &wall, stick(0.0, 1.0), 0.016).vault);
    }

    #[test]
    fn attach_below_a_low_top_hangs_at_once() {
        // Wall top 5 < 1.15 H above the feet: the attach tick's head probe sets the ledge.
        let mut host = Plane::new(5.0);
        let (mut wall, mut climb) = (Wall::default(), None);
        driver(&mut wall, &mut climb, &mut host, &body(0.0), Caller::Fall, true, false, -30.0, SPEEDS, true, 0.016);
        let c = climb.unwrap();
        assert!(wall.hang && c.bits & bits::LEDGE != 0);
        assert!((c.slide - 0.4).abs() < 1e-6);
    }

    #[test]
    fn no_building_records_means_no_wall() {
        let mut host = Plane { buildings: false, ..Plane::new(20.0) };
        let (mut wall, mut climb) = (Wall::default(), None);
        let caller = Caller::Ordinary { cooldown_clear: true, horizontal_speed: 3.0 };
        let out = driver(&mut wall, &mut climb, &mut host, &body(0.0), caller, true, false, 0.0, SPEEDS, true, 0.016);
        assert!(out.enter.is_none() && !wall.on_wall && climb.is_none());
    }

    #[test]
    fn destroyed_pieces_force_a_jump_off_and_block_moves() {
        // Standing on a destroyed piece (the probe's last hit, at mid height, is intact): sub 0xb,
        // step 0.3, gravity left on.
        let mut host = Plane { destroyed: Some((4.0, 6.0)), ..Plane::new(20.0) };
        let mut wall = Wall { on_wall: true, normal: Vec3::NEG_Z, ..Wall::default() };
        let mut climb = Some(Climb { sub: 2, ..Climb::init(0.0) });
        let out = driver(&mut wall, &mut climb, &mut host, &body(5.0), Caller::Climb, true, false, 0.0, SPEEDS, true, 0.016);
        let c = climb.as_ref().unwrap();
        assert_eq!((c.sub, c.step), (0xb, STEP_TIME));
        assert!(!out.gravity_off && out.velocity.is_none());
        // A destroyed piece above: moving up presses into the wall, back to idle, up blocked.
        let mut host = Plane { destroyed: Some((9.5, 11.0)), ..Plane::new(20.0) };
        let mut climb = Some(Climb { sub: 3, step: 0.2, bits: bits::UP, first_probe: false, ..Climb::init(0.0) });
        let out = driver(&mut wall, &mut climb, &mut host, &body(8.0), Caller::Climb, true, false, 0.0, SPEEDS, true, 0.016);
        let c = climb.as_ref().unwrap();
        assert_eq!(out.velocity, Some(Vec3::Z));
        assert_eq!((c.sub, c.step), (2, 0.0));
        assert_eq!(c.bits & (bits::MOVES | bits::BLOCKS), bits::BLOCK_UP);
        // The stick cannot re-request up while it is blocked.
        let mut c = c.clone();
        let mut a = A { active: "climb_idle", progress: 0.0 };
        c.tick(&mut a, &wall, stick(0.0, 1.0), 0.016);
        assert_eq!((c.sub, a.active), (2, "climb_idle"));
    }

    #[test]
    fn right_wins_over_left_and_blocked_moves_request_idle() {
        // A hole exactly where the right lateral probe lands (right = -x here).
        struct Narrow(Plane);
        impl WallHost for Narrow {
            fn ray(&mut self, o: Vec3, d: Vec3, len: f32) -> Option<WallHit> {
                self.0.ray(o, d, len).filter(|h| h.normal.y != 0.0 || !(h.point.x < -0.15 && h.point.x > -0.25))
            }
            fn building(&mut self, p: Vec3) -> Option<Building> {
                self.0.building(p)
            }
            fn destroyed(&mut self, b: Building, p: Vec3) -> bool {
                self.0.destroyed(b, p)
            }
        }
        let mut host = Narrow(Plane::new(20.0));
        let mut wall = Wall { on_wall: true, normal: Vec3::NEG_Z, ..Wall::default() };
        let mut climb = Some(Climb { sub: 6, bits: bits::RIGHT | bits::LEFT, first_probe: false, ..Climb::init(0.0) });
        let narrow = Body { radius: 0.4, ..body(5.0) };
        let out = driver(&mut wall, &mut climb, &mut host, &narrow, Caller::Climb, true, false, 0.0, SPEEDS, true, 0.016);
        // Right is tested (and blocked); left is not tested at all.
        let c = climb.unwrap();
        assert_eq!(c.bits & bits::BLOCKS, bits::BLOCK_RIGHT);
        assert!(out.request_idle);
        assert_eq!(out.velocity, Some(Vec3::ZERO));
    }

    #[test]
    fn slide_keeps_only_down_and_ends_after_zero() {
        let wall = Wall { on_wall: true, normal: Vec3::NEG_Z, ..Wall::default() };
        let mut c = Climb { sub: 0x12, slide: 0.016, bits: bits::UP | bits::RIGHT | bits::BLOCK_LEFT, ..Climb::init(0.016) };
        let mut a = A { active: "climb_down", progress: 0.0 };
        c.tick(&mut a, &wall, stick(0.0, 0.0), 0.016);
        assert_eq!(c.bits, bits::DOWN | bits::BLOCK_LEFT);
        assert!((c.down_scale - 0.032).abs() < 1e-7);
        // slide is now exactly 0: not yet below zero.
        assert_eq!(c.sub, 0x12);
        c.tick(&mut a, &wall, stick(0.0, 0.0), 0.016);
        assert_eq!((c.sub, c.down_scale), (2, 1.0));
        // A blocked slide clears only the move bits.
        let mut c = Climb { sub: 0x12, slide: 1.0, bits: bits::BLOCK_DOWN | bits::BLOCK_UP, ..Climb::init(1.0) };
        c.tick(&mut a, &wall, stick(0.0, 0.0), 0.016);
        assert_eq!((c.sub, c.bits), (0xb, bits::BLOCK_DOWN | bits::BLOCK_UP));
    }

    #[test]
    fn jump_off_pushes_away_and_arms_the_cooldown() {
        let mut host = Plane::new(20.0);
        let mut wall = Wall { on_wall: true, normal: Vec3::NEG_Z, building: Some(0), ..Wall::default() };
        let mut c = Climb::init(0.0);
        c.sub = 2;
        let mut a = A { active: "climb_idle", progress: 0.0 };
        let input = Inputs { jump: true, ..Inputs::default() };
        c.tick(&mut a, &wall, input, 0.016);
        assert_eq!(c.sub, 0xb);
        c.tick(&mut a, &wall, Inputs::default(), 0.016);
        assert_eq!(c.sub, 0xc);
        c.tick(&mut a, &wall, Inputs::default(), 0.016);
        assert!(c.bits & bits::JUMP_OFF != 0);
        let mut climb = Some(c);
        let out = driver(&mut wall, &mut climb, &mut host, &body(5.0), Caller::Climb, true, false, 0.0, Speeds::default(), true, 0.016);
        assert_eq!(out.push, Some(Vec3::NEG_Z * PUSH_OFF_SPEED));
        assert!(!wall.on_wall && climb.unwrap().left && wall.building.is_none());
        assert_eq!(wall.cooldown, REATTACH_COOLDOWN);
    }

    #[test]
    fn offwall_subs_run_when_the_driver_was_skipped() {
        let wall = Wall::default();
        let mut c = Climb { sub: 0xd, ..Climb::init(0.0) };
        let mut a = A { active: "offwalljump", progress: 1.0 };
        c.tick(&mut a, &wall, Inputs::default(), 0.1);
        assert_eq!(c.sub, 0xe);
        let air = Inputs { airborne: true, ..Inputs::default() };
        c.tick(&mut a, &wall, air, 0.1);
        assert!((c.air_time - 0.2).abs() < 1e-6 && c.sub == 0xe);
        let out = c.tick(&mut a, &wall, Inputs::default(), 0.1);
        assert!(out.land_shake && out.camera_exit);
    }

    #[test]
    fn slide_seed_and_stick_and_split() {
        assert_eq!(slide_seed(-5.0), -5.0);
        assert!((slide_seed(-30.0) - 0.4).abs() < 1e-6);
        assert_eq!(slide_seed(-200.0), 1.5);
        assert_eq!(stick_dir(0.0, 0.9), 3);
        assert_eq!(stick_dir(0.8, 0.8), 3);
        assert_eq!(stick_dir(-0.9, 0.1), 5);
        assert_eq!(stick_dir(0.5, 0.5), 0);
    }

    /// A flat roof top at y = `roof` (static) and an optional ceiling at y = `ceiling`, as sphere casts.
    fn roof_cast(roof: f32, ceiling: Option<f32>, calls: &mut Vec<(Vec3, Vec3, f32, f32)>) -> impl FnMut(Vec3, Vec3, f32, f32) -> Option<f32> + '_ {
        move |o, d, len, r| {
            calls.push((o, d, len, r));
            let t = if d.y > 0.0 { ceiling.map(|c| c - r - o.y) } else { Some(o.y - r - roof) };
            t.filter(|t| (-1e-6..=len).contains(t))
        }
    }

    fn vault_inputs() -> VaultInputs {
        VaultInputs {
            root: Vec3::new(0.0, 3.0, -2.0),
            heading: 0,
            reference: Vec3::new(0.0, 1.0, 0.0),
            position: Vec3::new(0.0, 1.0, 0.0),
            height: 2.0,
            radius: 0.5,
            endpoint: 40.0,
            rate: 40.0,
            progress: 0.5,
        }
    }

    #[test]
    fn vault_plan_roof_hit() {
        let mut calls = Vec::new();
        let p = vault_plan(&vault_inputs(), roof_cast(3.0, None, &mut calls));
        // Cast 1: up from ref.y + H + 5 over the turned root, length 50, radius r; a miss keeps 50.
        assert_eq!(calls[0].1, Vec3::Y);
        assert!((calls[0].0 - Vec3::new(0.0, 8.0, -2.0)).length() < 1e-5, "{:?}", calls[0]);
        assert_eq!((calls[0].2, calls[0].3), (50.0, 0.5));
        assert_eq!(p.headroom, 50.0);
        // Cast 2: down from the headroom top, length H + t1 + 5, ending exactly at ref.y.
        assert_eq!(calls[1].1, Vec3::NEG_Y);
        assert_eq!((calls[1].0.y, calls[1].2), (58.0, 57.0));
        assert_eq!(calls[1].0.y - calls[1].2, 1.0);
        // Hit: centre 3.5 at contact, - r + H / 2 = 4.0.
        assert_eq!(p.roof, Some(54.5));
        assert!((p.target - Vec3::new(0.0, 4.0, -2.0)).length() < 1e-5, "{:?}", p.target);
        // dy 3, d_h 2, R = 40 / 40 * 0.5: rise 0.3, forward 0.2, rates 10 and 2 / (0.5 - 0.3).
        let m = p.motion;
        assert!((p.dy - 3.0).abs() < 1e-5 && (p.dh - 2.0).abs() < 1e-5 && (p.remaining - 0.5).abs() < 1e-6);
        assert!((m.rise - 0.3).abs() < 1e-6 && (m.forward - 0.2).abs() < 1e-6, "{m:?}");
        assert!((m.rise_rate - 10.0).abs() < 1e-4 && (m.forward_rate - 10.0).abs() < 1e-4, "{m:?}");
        assert_eq!(m.root_y, -3.0);
    }

    #[test]
    fn vault_plan_headroom_and_miss() {
        // A ceiling 2 above O: t1 = 2 - r, cast 2 starts there and still ends at ref.y.
        let mut calls = Vec::new();
        let p = vault_plan(&vault_inputs(), roof_cast(3.0, Some(10.0), &mut calls));
        assert!((p.headroom - 1.5).abs() < 1e-6);
        assert!((calls[1].0.y - 9.5).abs() < 1e-6 && (calls[1].0.y - calls[1].2 - 1.0).abs() < 1e-6, "{:?}", calls[1]);
        assert!((p.target.y - 4.0).abs() < 1e-5);
        // Roof miss: T.y = ref.y, so dy = 0: no rise (0 / 0 natively never runs), the whole R goes forward.
        let p = vault_plan(&vault_inputs(), |_, _, _, _| None);
        assert_eq!((p.headroom, p.roof, p.target.y), (50.0, None, 1.0));
        let m = p.motion;
        assert_eq!((m.rise, m.rise_rate), (0.0, 0.0));
        assert!((m.forward - 0.5).abs() < 1e-6 && (m.forward_rate - 4.0).abs() < 1e-5, "{m:?}");
    }

    #[test]
    fn vault_plan_degenerate_phases_never_run() {
        // T = the body position (no root travel, roof miss): sum = 0, every native time is NaN.
        let mut i = vault_inputs();
        i.root = Vec3::ZERO;
        let mut p = vault_plan(&i, |_, _, _, _| None);
        assert_eq!(p.motion, VaultMotion::default());
        assert_eq!(p.motion.step(1.0 / 60.0), VaultStep::default());
        // Rate 0: R is infinite natively (the rise would never end); here no phase runs.
        let mut i = vault_inputs();
        i.rate = 0.0;
        let p = vault_plan(&i, |_, _, _, _| None);
        assert_eq!((p.motion.rise, p.motion.forward, p.remaining), (0.0, 0.0, 0.0));
        // Clip already at its end: R = 0, nothing runs.
        let mut i = vault_inputs();
        i.progress = 1.0;
        let mut calls = Vec::new();
        let p = vault_plan(&i, roof_cast(3.0, None, &mut calls));
        assert!(!(p.motion.rise > 0.0) && !(p.motion.forward > 0.0), "{:?}", p.motion);
    }

    #[test]
    fn vault_turn_is_the_root_turned_by_the_heading() {
        // P = (-root) turned by heading + 0x8000 = root turned by the heading with the hierarchy's yaw
        // basis (rotation::from_units, the one the ordinary root motion uses), for any heading word.
        for heading in [0i16, 0x1234, 0x4000, -0x4000, i16::MIN, 0x7fff, -0x2abc] {
            let mut i = vault_inputs();
            i.heading = heading;
            i.root = Vec3::new(0.7, 3.0, -2.0);
            let p = vault_plan(&i, |_, _, _, _| None);
            let basis = glam::Mat3::from_mat4(crate::rotation::from_units_single([0, i32::from(heading), 0]));
            let want = basis * i.root;
            assert!((p.turned.0 - want.x).abs() < 1e-5 && (p.turned.1 - want.z).abs() < 1e-5, "{heading:#x}: {:?} vs {want:?}", p.turned);
        }
    }

    #[test]
    fn vault_motion_steps_like_the_root_callback() {
        let mut m = VaultMotion { rise: 0.04, forward: 0.03, rise_rate: 50.0, forward_rate: 20.0, root_y: -2.0, root_offset_y: 0.0, root_offset_forward: 0.0 };
        let dt = 1.0 / 60.0;
        let (mut up, mut fwd, mut ticks) = (0.0, 0.0, 0);
        while m.rise > 0.0 || m.forward > 0.0 {
            let s = m.step(dt);
            up += s.up;
            fwd += s.forward;
            ticks += 1;
        }
        // Rise: 3 full ticks (0.04 s needs a third, partial one, run whole): 3 dt * 50 = 2.5, not 2.0.
        assert!((up - 3.0 * dt * 50.0).abs() < 1e-5, "{up}");
        // The pose root offset ramps toward -root.y and overshoots on the same last tick.
        // (three equal steps of -2 / 0.04 * dt: -2.5 applied, `A+0x468` left at +0.5).
        assert!((m.root_offset_y + 2.5).abs() < 1e-4 && (m.root_offset_y + m.root_y + 2.0).abs() < 1e-5, "{m:?}");
        // Forward: 2 ticks after the rise.
        assert!((fwd - 2.0 * dt * 20.0).abs() < 1e-5 && ticks == 5, "{fwd} {ticks}");
        // The pose gives back exactly what the body moved.
        assert!((m.root_offset_forward + fwd).abs() < 1e-5, "{m:?}");
    }
}
