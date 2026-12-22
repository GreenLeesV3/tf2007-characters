//! Player target lock / auto-aim (research/notes/targeting.md): the targeting update 0x49ae40 with its
//! candidate search 0x498fb0, range + screen-box filter 0x493ad0, score 0x487e40, keep test 0x498e70,
//! the latch 0x4882f0 / tick 0x487d60, and the reticle object R (process 0x490ec0, glide 0x491270,
//! faders 0x47f8b0, draw passes 0x481ba0 / 0x481d30). Only the player locks (0x446450 returns at once
//! for AI, targeting.md 1.1). Screen positions are the 640 x 480 virtual space of the reticle.
use glam::{Vec2, Vec3};

/// Targeting profile (ctor 0x487960, 0x1c bytes).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Profile {
    pub range: f32,
    pub f1: f32,
    pub cos_norm: f32,
    pub f3: f32,
    pub lock_data: f32,
    pub f5: f32,
    pub flag: i32,
}

const fn p(range: f32, f1: f32, cos_norm: u32, f3: u32, lock_data: f32, f5: f32, flag: i32) -> Profile {
    Profile { range, f1, cos_norm: f32::from_bits(cos_norm), f3: f32::from_bits(f3), lock_data, f5, flag }
}

const HALF: u32 = 0x3f00_0000;
const NEG1: u32 = 0xbf80_0000;
/// The 18 profiles at 0x7140a0 (targeting.md 1.2).
pub const PROFILES: [Profile; 18] = [
    p(200.0, 10.0, HALF, HALF, 100000.0, 90.0, 0),
    p(200.0, 10.0, 0x3f3b22d1, 0x3f3b22d1, 100000.0, 100.0, 0),
    p(200.0, 10.0, 0x3f67ef9e, 0x3f67ef9e, 100000.0, 200.0, 1),
    p(180.0, 10.0, 0x3f7be76d, 0x3f7be76d, 100000.0, 130.0, 0),
    p(200.0, 0.0, 0x3f34fdf4, 0x3f7f7cee, 5.0, 200.0, 0),
    p(200.0, 0.0, NEG1, 0x3f7f7cee, 5.0, 200.0, 0),
    p(200.0, 0.0, NEG1, 0x3f7f7cee, 5.0, 200.0, 0),
    p(200.0, 0.0, NEG1, 0x3f7f7cee, 5.0, 200.0, 0),
    p(250.0, 0.0, NEG1, 0x3f7d70a4, 5.0, 250.0, 0),
    p(250.0, 10.0, NEG1, 0x3f7f7cee, 5.0, 250.0, 0),
    p(200.0, 5.0, NEG1, NEG1, 5.0, 200.0, 1),
    p(200.0, 5.0, NEG1, NEG1, 5.0, 200.0, 1),
    p(200.0, 5.0, NEG1, NEG1, 5.0, 200.0, 1),
    p(250.0, 10.0, NEG1, 0x3f7f7cee, 5.0, 250.0, 0),
    p(200.0, 5.0, NEG1, NEG1, 5.0, 200.0, 1),
    p(260.0, 5.0, NEG1, NEG1, 5.0, 260.0, 1),
    p(200.0, 0.0, NEG1, NEG1, 5.0, 0.0, 1),
    p(0.0, 0.0, 0, 0, 0.0, 0.0, 0),
];

/// A category-9 proxy the host reports (registration order).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Proxy {
    /// Proxy position (p+0..0xc) and type byte p+0x22 (6 actors, 8 ground vehicles, 2, 4, ...).
    pub position: Vec3,
    pub kind: u8,
    /// Team byte p+0x23 (bit 2 = targetable by the player).
    pub team: u8,
    /// Entity handle (host meaning) and its id word (entity+0x78; 0 = none).
    pub entity: u32,
    pub id: u32,
    /// Kind 6 owner in robot form: (feet position 0x445460, model height H).
    pub owner_robot: Option<(Vec3, f32)>,
}

pub trait Host {
    /// Category-9 sphere query 0x4f7bd0 (mask 0x200), registration order.
    fn query(&self, centre: Vec3, radius: f32) -> Vec<Proxy>;
    /// World segment 0x4f81b0 (flags 2, group mask 1 = the static level only, mode 0; targeting.md 6.1 item 4):
    /// true when nothing is hit.
    fn segment_clear(&self, from: Vec3, to: Vec3) -> bool;
    /// Projection 0x485400 into the 640 x 480 virtual space ((320, 240) when behind).
    fn project(&self, world: Vec3) -> Vec2;
    /// Camera position and forward row.
    fn camera(&self) -> (Vec3, Vec3);
    /// The player's position 0x445460 (feet).
    fn player_position(&self) -> Vec3;
    /// The live id word of an entity (None when it is gone) and its body position.
    fn entity_id(&self, entity: u32) -> Option<u32>;
    fn entity_position(&self, entity: u32) -> Option<Vec3>;
}

/// Lock record (0x28 bytes, targeting.md 1.8); the position is read live from the entity body.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Record {
    pub entity: u32,
    pub id: u32,
    pub kind: u8,
    pub lock_data: f32,
    pub height: f32,
    /// +0x10 bit 0 (in use / locked).
    pub locked: bool,
}

/// Arguments of one 0x49ae40 call for the player.
#[derive(Debug, Clone, Copy)]
pub struct Args {
    pub eye: Vec3,
    pub dir: Vec3,
    pub profile: usize,
    pub in_vehicle: bool,
    /// Ground vehicle (0x42ae10 == 0) or air.
    pub ground_vehicle: bool,
    pub holding: bool,
    /// `A+0x630` bit 25 (RT press edge in a vehicle).
    pub force_drop: bool,
    pub team_req: u8,
    pub team_excl: u8,
    /// Player side def+0x28 (Decepticon) and the HUD flag [0x713658].
    pub decepticon: bool,
    pub hud_on: bool,
    /// Camera look-back (`G+0x2ac` 0x200) or speed-gated input in a ground vehicle (0x400).
    pub camera_suppress: bool,
}

/// Sounds the targeting asks for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sound {
    /// 0xd6: hard lock begins.
    LockOn,
    /// 0xd7: the reticle settled on the hard-locked target.
    Settled,
}

/// Fader 0x47f8b0 / 0x47fa10 (targeting.md 4.1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fader {
    pub t: f32,
    pub output: f32,
    pub base: f32,
    pub max: f32,
    pub rise: f32,
    pub fall: f32,
    pub cycles: u32,
    pub phase: u8,
    pub mode: u8,
}

impl Fader {
    fn new(base: f32) -> Self {
        let mut f = Self { t: 0.0, output: 0.0, base, max: 1.0, rise: 0.25, fall: 0.25, cycles: 0, phase: 0, mode: 5 };
        f.set(3);
        f
    }

    /// Set 0x47fa10: no-op if unchanged or 4 while off; from off restart rising (mode 0 whatever was
    /// asked); mode 3 is stored as 0.
    pub fn set(&mut self, mode: u8) {
        if mode == self.mode || (mode == 4 && self.mode == 5) {
            return;
        }
        if self.mode == 5 {
            self.t = -self.base / ((self.max - self.base) / self.rise);
            self.phase = 0;
            self.mode = 0;
            return;
        }
        let len = if self.phase == 0 { self.rise } else { self.fall };
        self.t = self.t.min(len);
        self.mode = if mode == 3 { 0 } else { mode };
    }

    /// Eval 0x47f8b0.
    pub fn eval(&mut self, dt: f32) -> f32 {
        if self.mode == 5 {
            self.output = 0.0;
            return 0.0;
        }
        let b = if self.mode == 4 { 0.0 } else { self.base };
        self.t += dt;
        if self.phase == 0 && self.t >= self.rise && matches!(self.mode, 0 | 2 | 4) {
            self.t -= self.rise;
            self.cycles += 1;
            self.phase = 1;
        }
        if self.phase == 1 && self.t >= self.fall && matches!(self.mode, 0 | 1) {
            self.t -= self.fall;
            self.phase = 0;
        }
        let f = if self.phase == 0 { self.t / self.rise } else { self.max - self.t / self.fall };
        let f = f.clamp(0.0, self.max);
        self.output = (1.0 - f) * b + f * self.max;
        if self.output <= 0.0 {
            self.output = 0.0;
            if self.mode == 4 {
                self.mode = 5;
            }
        }
        self.output
    }
}

/// One reticle quad (virtual 640 x 480, centre + size, rotation in degrees).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quad {
    pub outer: bool,
    pub centre: Vec2,
    pub size: f32,
    pub rotation: f32,
    /// RGB on the 0..128 scale and the alpha byte.
    pub rgb: [u8; 3],
    pub alpha: u8,
}

/// Reticle object R (ctor 0x490bb0, targeting.md 3.4).
#[derive(Debug, Clone, PartialEq)]
pub struct Reticle {
    pub red: bool,
    pub home: Vec2,
    pub b: Vec2,
    pub c: Vec2,
    pub d: Vec2,
    pub scale: f32,
    pub target_scale: f32,
    pub rotation: f32,
    pub spin: f32,
    pub enabled: bool,
    pub alpha_outer: f32,
    pub alpha_inner: f32,
    /// `R+0x6c` time since the last retarget, `R+0x70` hard-locked look, `R+0x134` locked mode.
    pub since: f32,
    pub hard: bool,
    pub locked_mode: bool,
    /// `R+0x120` the target world position.
    pub target_world: Option<Vec3>,
    pub inner: Fader,
    pub outer: Fader,
    pub vehicle: bool,
    pub settled_latch: bool,
    /// Reticle box (X0, Y0, W, H).
    pub area: [f32; 4],
    /// Shown by the last visibility pass: DrawReticle (and with it the glide 0x491270) only runs then
    /// [live: C stays frozen while the faders fade out and after].
    pub visible: bool,
}

const ROBOT_HOME: Vec2 = Vec2::new(320.0, 128.0);
const VEHICLE_HOME: Vec2 = Vec2::new(320.0, 220.0);

impl Default for Reticle {
    fn default() -> Self {
        Self {
            red: false,
            home: ROBOT_HOME,
            b: ROBOT_HOME,
            c: ROBOT_HOME,
            d: ROBOT_HOME,
            scale: 0.6,
            target_scale: 0.6,
            rotation: 0.0,
            spin: 0.0,
            enabled: true,
            alpha_outer: 0.0,
            alpha_inner: 0.0,
            since: 0.0,
            hard: false,
            locked_mode: false,
            target_world: None,
            inner: Fader::new(0.4),
            outer: Fader::new(0.0),
            vehicle: false,
            settled_latch: false,
            area: [235.0, 40.0, 170.0, 170.0],
            visible: true,
        }
    }
}

fn k4(dt: f32) -> f32 {
    1.0 - (-4.0 * dt).exp2()
}

impl Reticle {
    /// Show / hide 0x481890 (R vtable slot 2), called by the HUD visibility pass 0x4840e0 every pass with
    /// the HUD flag 0x400000 (S+0x80): shown and enabled -> inner fader 3 (pulse) with the hard-locked
    /// look, else 1 (rise and hold); outer 1. Hidden or disabled -> both 4 (fade out). Live: the inner
    /// fader reads mode 0 (pulse) while hard-locked and 1 otherwise, one frame after `R+0x70` changes.
    pub fn show(&mut self, visible: bool) {
        self.visible = visible && self.enabled;
        if visible && self.enabled {
            self.inner.set(if self.hard { 3 } else { 1 });
            self.outer.set(1);
        } else {
            self.inner.set(4);
            self.outer.set(4);
        }
    }

    /// 0x481940: back home with the soft / hard scale.
    pub fn go_home(&mut self, latched: bool) {
        self.d = self.home;
        self.target_world = None;
        if latched {
            self.target_scale = 0.82;
            self.hard = true;
        } else {
            self.target_scale = 0.75;
            self.hard = false;
            self.spin = 0.0;
        }
    }

    /// 0x491110: onto the target.
    pub fn on_target(&mut self, world: Vec3, projected: Vec2, latched: bool, sounds: &mut Vec<Sound>) {
        self.target_world = Some(world);
        self.d = projected;
        if latched {
            self.target_scale = 0.82;
            if !self.hard {
                sounds.push(Sound::LockOn);
            }
            self.hard = true;
        } else {
            self.hard = false;
            self.target_scale = 0.75;
            self.spin = 0.0;
        }
    }

    /// 0x4819b0: reset unless already idle.
    pub fn reset(&mut self) {
        if self.target_scale == 0.6 && self.d == self.home {
            return;
        }
        self.d = self.home;
        self.target_world = None;
        self.b = self.c;
        self.target_scale = 0.6;
        self.since = 0.0;
        self.spin = 0.0;
        self.hard = false;
    }

    /// Process 0x490ec0 (`air` picks the air box).
    pub fn process(&mut self, dt: f32, vehicle: bool, air: bool, sounds: &mut Vec<Sound>) {
        if self.scale != self.target_scale {
            self.scale += (self.target_scale - self.scale) * k4(dt);
        }
        if self.hard {
            self.spin += 180.0 * dt;
            if self.spin >= 360.0 && self.rotation >= 360.0 {
                self.spin -= 360.0;
                self.rotation -= 360.0;
            }
        }
        self.rotation += (self.spin - self.rotation) * k4(dt);
        self.alpha_inner = self.inner.eval(dt);
        self.alpha_outer = self.outer.eval(dt);
        // Home select 0x481aa0.
        let home = if vehicle { VEHICLE_HOME } else { ROBOT_HOME };
        if home != self.home {
            self.home = home;
            self.vehicle = vehicle;
            self.reset();
        }
        self.area = if !vehicle {
            [235.0, 40.0, 170.0, 170.0]
        } else if air {
            [270.0, 160.0, 100.0, 100.0]
        } else {
            [205.0, 130.0, 230.0, 170.0]
        };
        if self.since < 0.15 {
            self.since += dt;
        }
        if self.hard && (self.c - self.d).length_squared() < 1.0 {
            if !self.settled_latch {
                sounds.push(Sound::Settled);
            }
            self.settled_latch = true;
        } else {
            self.settled_latch = false;
        }
    }

    /// Glide 0x491270 (once per frame): re-project the target, sine-ease B -> D over 0.15 s.
    pub fn glide(&mut self, project: impl Fn(Vec3) -> Vec2) {
        if self.d != self.home {
            if let Some(w) = self.target_world {
                self.d = project(w);
            }
        }
        let t = (self.since * f32::from_bits(0x40d5_5555)).min(1.0);
        let units = ((2.0 * t - 1.0) * 16384.0) as i32;
        let sine = crate::rotation::sine_table_single();
        let idx = ((units >> 1) & 0x7fff) as usize;
        let s = (1.0 + sine[idx]) / 2.0;
        self.c = self.d * s + self.b * (1.0 - s);
    }

    /// Box gate 0x490e40 on a projected point.
    pub fn in_box(&self, s: Vec2) -> bool {
        let [x0, y0, w, h] = self.area;
        x0 <= s.x && s.x <= x0 + w && y0 <= s.y && s.y <= y0 + h
    }

    /// Reticle point 0x485910 (clamped and written back).
    pub fn point(&mut self) -> Vec2 {
        self.c = Vec2::new(self.c.x.clamp(48.0, 592.0), self.c.y.clamp(33.0, 413.0));
        self.c
    }

    /// Passes 1 and 2: inner ring 50 x scale rotated, outer 1.35 x that, never rotated.
    pub fn draw(&mut self) -> [Quad; 2] {
        let centre = self.point();
        let rgb = if self.red { [100, 0, 0] } else { [128, 128, 128] };
        let a = |v: f32| (v * 128.0).min(128.0) as u8;
        let size = 50.0 * self.scale;
        [
            Quad { outer: false, centre, size, rotation: self.rotation, rgb, alpha: a(self.alpha_inner) },
            Quad { outer: true, centre, size: size * 1.35, rotation: 0.0, rgb, alpha: a(self.alpha_outer) },
        ]
    }
}

/// Kind weight 0x487dc0.
pub fn kind_weight(kind: u8) -> f32 {
    match kind {
        2 => 80.0,
        3 => 15.0,
        6 | 7 => 0.2,
        8 => 40.0,
        11 => 10.0,
        _ => 100.0,
    }
}

/// The targeting system T plus the player's lock slot `A+0x548` and the reticle.
#[derive(Debug, Clone, Default)]
pub struct Targeting {
    pub lock: Option<Record>,
    pub latch: bool,
    pub latch_timer: f32,
    pub hud_lock_shown: bool,
    pub shown_id: u32,
    pub shown: bool,
    pub stored_score: f32,
    pub suppress: f32,
    pub frame: u8,
    pub reticle: Reticle,
    pub sounds: Vec<Sound>,
    /// Diagnostics: searches, candidates seen and passed, acquisitions, drops.
    pub stats: [u32; 5],
}

impl Targeting {
    pub fn new() -> Self {
        Self { stored_score: f32::MAX, ..Self::default() }
    }

    /// Latch 0x4882f0.
    pub fn latch(&mut self, t: f32) {
        self.latch = true;
        self.latch_timer = t;
    }

    /// Tick 0x487d60.
    pub fn tick(&mut self, dt: f32) {
        self.frame = self.frame.wrapping_add(1);
        self.latch_timer -= dt;
        if self.latch_timer <= 0.0 {
            self.latch_timer = 0.0;
            self.latch = false;
        }
        if self.suppress > 0.0 {
            self.suppress -= dt;
        }
    }

    /// Range + screen box 0x493ad0.
    fn range_box(&mut self, host: &impl Host, pos: Vec3, h: f32, profile: &Profile, ground_vehicle: bool) -> bool {
        let player = host.player_position();
        if (pos - player).length_squared() > profile.range * profile.range {
            return false;
        }
        let (cam, fwd) = host.camera();
        let mid = (cam + player) * 0.5;
        if (pos - mid).dot(fwd) <= 0.0 {
            return false;
        }
        let r = self.reticle.point();
        let s = host.project(pos);
        let (sx, sy) = if ground_vehicle { (2.0, 5.0) } else { (1.0, 1.0) };
        (r.x - s.x).abs() <= 25.0 * sx && (r.y - s.y).abs() <= 25.0 * sy * h
    }

    /// Keep 0x498e70.
    fn keep(&mut self, host: &impl Host, args: &Args, profile: &Profile) -> bool {
        let Some(rec) = self.lock else { return false };
        let live = host.entity_id(rec.entity) == Some(rec.id);
        let ok = !args.force_drop
            && live
            && host.entity_position(rec.entity).is_some_and(|pos| {
                if self.latch {
                    (pos - host.player_position()).length_squared() <= profile.range * profile.range
                } else {
                    self.range_box(host, pos, rec.height, profile, args.in_vehicle && args.ground_vehicle)
                }
            });
        if !ok {
            self.lock = None;
        }
        ok
    }

    /// Search 0x498fb0 (player): the best proxy as a record.
    fn search(&mut self, host: &impl Host, args: &Args, profile: &Profile, had_lock: bool) -> Option<Record> {
        self.stats[0] += 1;
        let centre = args.eye + args.dir * (0.5 * profile.range);
        let mut passed: Vec<(Proxy, f32)> = Vec::new();
        for p in host.query(centre, profile.range) {
            self.stats[1] += 1;
            if p.team & args.team_req != args.team_req || p.team & args.team_excl != 0 {
                continue;
            }
            let (q, h) = match (p.kind, p.owner_robot) {
                (6, Some((feet, height))) => (feet + Vec3::Y * (0.8 * height), height),
                _ => (p.position, 1.0),
            };
            let d = q - args.eye;
            if d.length() > 1e-4 && !host.segment_clear(args.eye, q) {
                continue;
            }
            if !self.range_box(host, p.position, h, profile, args.in_vehicle && args.ground_vehicle) {
                continue;
            }
            passed.push((p, h));
        }
        self.stats[2] += passed.len() as u32;
        let mut best: Option<(Proxy, f32)> = None;
        if args.in_vehicle && had_lock {
            // Vehicle with a lock: W against the stored score; the last passing candidate wins.
            for (p, h) in &passed {
                let w = kind_weight(p.kind);
                if w < self.stored_score {
                    self.stored_score = w;
                    best = Some((*p, *h));
                }
            }
        } else {
            let mut best_score = f32::MAX;
            for (p, h) in &passed {
                let d = p.position - args.eye;
                let n = d.normalize_or_zero();
                let c = n.dot(args.dir);
                let score = kind_weight(p.kind) * ((1.0 - c) / (1.0 - profile.cos_norm)).min(1.0) * d.length_squared();
                if score < best_score {
                    best_score = score;
                    best = Some((*p, *h));
                }
            }
            if best.is_some() {
                self.stored_score = best_score;
            }
        }
        let (p, h) = best?;
        if p.id == 0 {
            return None;
        }
        Some(Record { entity: p.entity, id: p.id, kind: p.kind, lock_data: profile.lock_data, height: h, locked: false })
    }

    /// Air-lock suppression 0x42db20 (called from the player aircraft's update 0x46a264, `A+0xa2c & 4`, with LB held
    /// and a record in the air weapon slot S+0x60) [Observed geometry, targeting.md 2.4]: the slot target projected into
    /// the 640 x 480 virtual space (0x418df0) at |x - 320| < 32 and y > 300 (under the aircraft) or at y < 128 (with
    /// |x - 320| < 640) sets T+0x48 = 2.0 through 0x487db0, which stops targeting for 2 s. Returns whether it fired.
    pub fn air_lock_suppress(&mut self, projected: Vec2) -> bool {
        let dx = (projected.x - 320.0).abs();
        let fire = (dx < 32.0 && projected.y > 300.0) || (projected.y < 128.0 && dx < 640.0);
        if fire {
            self.suppress = 2.0;
        }
        fire
    }

    /// Targeting update 0x49ae40 for the player. Returns whether a lock is held.
    pub fn update(&mut self, host: &impl Host, args: &Args) -> bool {
        let profile = PROFILES[args.profile.min(17)];
        if args.camera_suppress {
            self.suppress = 2.0;
        }
        let mut ok = false;
        if self.suppress <= 0.0 {
            if self.lock.is_some() {
                let mut kept = false;
                if self.latch {
                    kept = self.keep(host, args, &profile);
                }
                if kept {
                    ok = true;
                } else {
                    let had = self.lock.is_some();
                    match self.search(host, args, &profile, had) {
                        Some(new) => match self.lock {
                            None => {
                                self.lock = Some(new);
                                ok = true;
                            }
                            Some(old) if old.id == new.id => {
                                ok = self.keep(host, args, &profile);
                            }
                            Some(_) => {
                                self.lock = Some(new);
                                ok = true;
                            }
                        },
                        None => ok = self.keep(host, args, &profile),
                    }
                }
            } else if let Some(new) = self.search(host, args, &profile, false) {
                self.lock = Some(new);
                ok = true;
            }
        }
        if ok {
            ok = self.success(host, args);
        }
        if !ok {
            self.drop_lock();
        }
        ok
    }

    /// 0x49ae40 into another out slot: the vehicle weapon controllers pass their own record slot
    /// (`W+0x2c` ground with profile 3, `W+0x10` air with profile 15) while T's latch, suppress timer
    /// and reticle stay shared with the camera's `A+0x548` call (targeting.md 1.1).
    pub fn update_slot(&mut self, host: &impl Host, args: &Args, slot: &mut Option<Record>) -> bool {
        std::mem::swap(&mut self.lock, slot);
        let ok = self.update(host, args);
        std::mem::swap(&mut self.lock, slot);
        ok
    }

    fn success(&mut self, host: &impl Host, args: &Args) -> bool {
        let Some(mut rec) = self.lock else { return false };
        let Some(pos) = host.entity_position(rec.entity) else { return false };
        self.hud_lock_shown = true;
        let skip_box = self.latch && (!args.in_vehicle || !args.ground_vehicle);
        if !skip_box && !self.reticle.in_box(host.project(pos)) {
            self.lock = None;
            return false;
        }
        rec.locked = true;
        self.lock = Some(rec);
        self.stats[3] += 1;
        if !self.shown || rec.id != self.shown_id {
            self.shown = true;
            self.shown_id = rec.id;
            self.reticle.reset();
        }
        let on_target = if args.decepticon { matches!(rec.kind, 6 | 7 | 8) } else { rec.kind == 6 } || self.latch;
        if on_target {
            let projected = host.project(pos);
            let latch = self.latch;
            self.reticle.on_target(pos, projected, latch, &mut self.sounds);
        } else {
            self.reticle.go_home(self.latch);
        }
        let excluded = if args.decepticon { rec.kind == 2 } else { matches!(rec.kind, 2 | 7 | 8) };
        if args.hud_on && !excluded {
            self.reticle.locked_mode = true;
            self.reticle.red = true;
        }
        true
    }

    fn drop_lock(&mut self) {
        if self.lock.take().is_some() {
            self.stats[4] += 1;
        }
        if self.hud_lock_shown {
            self.reticle.locked_mode = false;
            self.reticle.red = false;
            self.reticle.reset();
            self.hud_lock_shown = false;
        }
        self.shown = false;
        self.shown_id = 0;
        self.stored_score = f32::MAX;
    }

    /// Weapon aim point 0x422780 for the player: the lock target if locked, else the ray hit.
    pub fn aim_point(&self, host: &impl Host, ray_hit: Vec3) -> Vec3 {
        self.lock.filter(|r| r.locked).and_then(|r| host.entity_position(r.entity)).unwrap_or(ray_hit)
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn air_lock_suppression_boxes() {
        // 0x42db20: under the aircraft (|x - 320| < 32, y > 300) or above the screen band (y < 128) -> 2 s off.
        let mut t = Targeting::new();
        assert!(!t.air_lock_suppress(Vec2::new(320.0, 240.0)));
        assert_eq!(t.suppress, 0.0);
        assert!(t.air_lock_suppress(Vec2::new(340.0, 310.0)));
        assert_eq!(t.suppress, 2.0);
        let mut t = Targeting::new();
        assert!(!t.air_lock_suppress(Vec2::new(360.0, 310.0)));
        assert!(t.air_lock_suppress(Vec2::new(600.0, 100.0)));
    }

    use super::*;

    #[test]
    fn slot_update_keeps_the_callers_records_apart() {
        let world = World { proxies: vec![proxy(7, 2.0, 30.0)], wall: false };
        let mut t = Targeting::new();
        let mut weapon = None;
        assert!(t.update_slot(&world, &Args { profile: 3, ..args() }, &mut weapon));
        assert_eq!(weapon.map(|r| r.entity), Some(7));
        assert!(t.lock.is_none(), "the A+0x548 slot is untouched");
    }

    struct World {
        proxies: Vec<Proxy>,
        wall: bool,
    }

    impl Host for World {
        fn query(&self, _: Vec3, _: f32) -> Vec<Proxy> {
            self.proxies.clone()
        }
        fn segment_clear(&self, _: Vec3, _: Vec3) -> bool {
            !self.wall
        }
        fn project(&self, w: Vec3) -> Vec2 {
            // Camera at the origin looking down +Z, 1 unit = 4 virtual px, home row y 128.
            Vec2::new(320.0 + w.x * 4.0, 128.0 - (w.y - 4.0) * 4.0)
        }
        fn camera(&self) -> (Vec3, Vec3) {
            (Vec3::new(0.0, 4.0, -10.0), Vec3::Z)
        }
        fn player_position(&self) -> Vec3 {
            Vec3::ZERO
        }
        fn entity_id(&self, e: u32) -> Option<u32> {
            self.proxies.iter().find(|p| p.entity == e).map(|p| p.id)
        }
        fn entity_position(&self, e: u32) -> Option<Vec3> {
            self.proxies.iter().find(|p| p.entity == e).map(|p| p.position)
        }
    }

    fn proxy(entity: u32, x: f32, z: f32) -> Proxy {
        Proxy { position: Vec3::new(x, 4.0, z), kind: 6, team: 2, entity, id: entity, owner_robot: None }
    }

    fn args() -> Args {
        Args { eye: Vec3::new(0.0, 4.0, 0.0), dir: Vec3::Z, profile: 0, in_vehicle: false, ground_vehicle: false, holding: false, force_drop: false, team_req: 2, team_excl: 0, decepticon: false, hud_on: true, camera_suppress: false }
    }

    #[test]
    fn soft_lock_in_the_box_and_drop_outside() {
        let mut w = World { proxies: vec![proxy(1, 2.0, 30.0)], wall: false };
        let mut t = Targeting::new();
        assert!(t.update(&w, &args()));
        assert!(t.lock.is_some_and(|r| r.locked) && t.reticle.red && t.reticle.locked_mode);
        // Kind 6 (Autobot): the reticle goes on target.
        assert_eq!(t.reticle.target_world, Some(Vec3::new(2.0, 4.0, 30.0)));
        // Move the target 20 units sideways: 80 px off the reticle -> dropped without the latch.
        t.reticle.c = Vec2::new(328.0, 128.0);
        w.proxies[0].position.x = 22.0;
        assert!(!t.update(&w, &args()));
        assert!(t.lock.is_none() && !t.reticle.red);
    }

    #[test]
    fn latch_keeps_through_walls_and_box() {
        let mut w = World { proxies: vec![proxy(1, 2.0, 30.0)], wall: false };
        let mut t = Targeting::new();
        t.latch(0.07);
        assert!(t.update(&w, &args()));
        assert!(t.sounds.contains(&Sound::LockOn) && t.reticle.hard);
        w.wall = true;
        w.proxies[0].position.x = 30.0;
        assert!(t.update(&w, &args()));
        // Latch expires after 0.07 s without a re-arm.
        t.tick(0.05);
        assert!(t.latch);
        t.tick(0.05);
        assert!(!t.latch);
    }

    #[test]
    fn team_los_and_score() {
        let near_off = Proxy { position: Vec3::new(4.0, 4.0, 20.0), ..proxy(1, 0.0, 0.0) };
        let far_on = proxy(2, 0.0, 30.0);
        let w = World { proxies: vec![near_off, far_on, Proxy { team: 1, ..proxy(3, 0.0, 10.0) }], wall: false };
        let mut t = Targeting::new();
        assert!(t.update(&w, &args()));
        // On the view line scores 0: the far, centred one wins over the nearer offset one; team 1 skipped.
        assert_eq!(t.lock.map(|r| r.entity), Some(2));
        let walled = World { proxies: vec![proxy(1, 0.0, 30.0)], wall: true };
        let mut t = Targeting::new();
        assert!(!t.update(&walled, &args()));
    }

    #[test]
    fn show_holds_the_inner_ring_unless_hard_locked() {
        let mut r = Reticle::default();
        assert_eq!(r.inner.mode, 0, "the ctor leaves both faders pulsing");
        r.show(true);
        assert_eq!((r.inner.mode, r.outer.mode), (1, 1));
        r.hard = true;
        r.show(true);
        assert_eq!(r.inner.mode, 0, "mode 3 is stored as 0 (pulse)");
        r.show(false);
        assert_eq!((r.inner.mode, r.outer.mode), (4, 4));
    }

    #[test]
    fn reticle_sizes_glide_and_faders() {
        let mut r = Reticle::default();
        let q = r.draw();
        assert!((q[0].size - 30.0).abs() < 1e-4 && (q[1].size - 40.5).abs() < 1e-4);
        let mut s = Vec::new();
        r.on_target(Vec3::ZERO, Vec2::new(400.0, 150.0), false, &mut s);
        for _ in 0..30 {
            r.process(1.0 / 60.0, false, false, &mut s);
            r.glide(|_| Vec2::new(400.0, 150.0));
        }
        assert!((r.c - Vec2::new(400.0, 150.0)).length() < 1e-3, "{:?}", r.c);
        assert!((r.scale - 0.75).abs() < 0.1);
        // Faders start pulsing: inner between 0.4 and 1.0.
        let mut f = Fader::new(0.4);
        let vals: Vec<f32> = (0..60).map(|_| f.eval(1.0 / 60.0)).collect();
        assert!(vals.iter().all(|v| (0.0..=1.0).contains(v)) && vals.iter().any(|v| *v > 0.95));
    }

    /// Live replay (research/notes/targeting-live.md, lock3.csv, GUI frames 62206-62222, ~115 fps):
    /// the far drone (vehicle form, h 1) sits at x 238, the nearer one (robot form, 40 m) drifts
    /// left from x 230. Each time the reticle glides onto the far drone its +-25 px window also
    /// admits the nearer one, whose better score wins the next search; the box gate (x >= 235)
    /// then rejects it and the lock drops, until the nearer drone leaves the window.
    #[test]
    fn close_second_target_flickers_the_soft_lock_like_the_live_game() {
        struct F {
            player: [f32; 3],
            cam: [f32; 3],
            fwd: [f32; 3],
            near: [f32; 3],
            s_far: [f32; 2],
            s_near: [f32; 2],
            live: u8,
        }
        #[rustfmt::skip]
        let frames = [
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97841, -0.20181, -0.04462], near: [-9.563, -6.986, -401.018], s_far: [238.20, 135.61], s_near: [229.84, 142.15], live: 0 }, // gf 62206
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97841, -0.20181, -0.04462], near: [-9.562, -6.981, -401.134], s_far: [238.19, 135.62], s_near: [227.85, 142.08], live: 0 }, // gf 62207
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97841, -0.20181, -0.04462], near: [-9.561, -6.976, -401.246], s_far: [238.19, 135.62], s_near: [225.94, 141.98], live: 0 }, // gf 62208
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97841, -0.20181, -0.04462], near: [-9.561, -6.970, -401.367], s_far: [238.17, 135.64], s_near: [223.85, 141.89], live: 0 }, // gf 62209
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97841, -0.20181, -0.04462], near: [-9.560, -6.966, -401.474], s_far: [238.15, 135.65], s_near: [222.01, 141.83], live: 1 }, // gf 62210
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97841, -0.20181, -0.04462], near: [-9.559, -6.961, -401.592], s_far: [238.15, 135.65], s_near: [220.00, 141.74], live: 0 }, // gf 62211
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97841, -0.20181, -0.04462], near: [-9.559, -6.956, -401.698], s_far: [238.13, 135.66], s_near: [218.18, 141.66], live: 0 }, // gf 62212
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97841, -0.20181, -0.04462], near: [-9.558, -6.951, -401.818], s_far: [238.13, 135.66], s_near: [216.14, 141.57], live: 0 }, // gf 62213
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97841, -0.20181, -0.04462], near: [-9.557, -6.946, -401.930], s_far: [238.13, 135.66], s_near: [214.23, 141.48], live: 0 }, // gf 62214
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97840, -0.20181, -0.04481], near: [-9.557, -6.941, -402.046], s_far: [238.25, 135.68], s_near: [212.37, 141.41], live: 1 }, // gf 62215
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97840, -0.20181, -0.04481], near: [-9.556, -6.936, -402.153], s_far: [238.25, 135.68], s_near: [210.55, 141.32], live: 0 }, // gf 62216
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97840, -0.20181, -0.04481], near: [-9.555, -6.931, -402.272], s_far: [238.23, 135.70], s_near: [208.50, 141.26], live: 1 }, // gf 62217
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97840, -0.20181, -0.04481], near: [-9.555, -6.927, -402.377], s_far: [238.23, 135.70], s_near: [206.72, 141.18], live: 1 }, // gf 62218
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97840, -0.20181, -0.04481], near: [-9.554, -6.922, -402.494], s_far: [238.23, 135.70], s_near: [204.73, 141.09], live: 1 }, // gf 62219
    F { player: [30.044, -6.969, -393.928], cam: [31.614, -4.307, -393.867], fwd: [-0.97840, -0.20181, -0.04481], near: [-9.553, -6.917, -402.608], s_far: [238.21, 135.71], s_near: [202.76, 141.02], live: 1 }, // gf 62220
        ];
        const FAR: Vec3 = Vec3::new(-43.5, -8.5, -406.0);
        struct Two<'a>(&'a F);
        impl Host for Two<'_> {
            fn query(&self, _: Vec3, _: f32) -> Vec<Proxy> {
                let near = Vec3::from_array(self.0.near);
                vec![
                    Proxy { position: FAR, kind: 6, team: 2, entity: 1, id: 1, owner_robot: None },
                    Proxy { position: near, kind: 6, team: 2, entity: 2, id: 2, owner_robot: Some((near, 2.519)) },
                ]
            }
            fn segment_clear(&self, _: Vec3, _: Vec3) -> bool {
                true
            }
            fn project(&self, w: Vec3) -> Vec2 {
                if (w - FAR).length() < 0.01 {
                    Vec2::from_array(self.0.s_far)
                } else if (w - Vec3::from_array(self.0.near)).length() < 0.01 {
                    Vec2::from_array(self.0.s_near)
                } else {
                    Vec2::new(320.0, 240.0)
                }
            }
            fn camera(&self) -> (Vec3, Vec3) {
                (Vec3::from_array(self.0.cam), Vec3::from_array(self.0.fwd))
            }
            fn player_position(&self) -> Vec3 {
                Vec3::from_array(self.0.player)
            }
            fn entity_id(&self, e: u32) -> Option<u32> {
                Some(e)
            }
            fn entity_position(&self, e: u32) -> Option<Vec3> {
                Some(if e == 1 { FAR } else { Vec3::from_array(self.0.near) })
            }
        }
        // The reticle as the live frame 62205 left it: idle (D home, target scale 0.6), gliding home.
        let mut t = Targeting::new();
        t.reticle.b = Vec2::new(236.28, 142.37);
        t.reticle.c = Vec2::new(236.74, 142.29);
        t.reticle.since = 0.0168;
        t.reticle.scale = 0.743;
        let dt = 1.0 / 121.0;
        let (mut port, mut live) = (String::new(), String::new());
        for f in &frames {
            let host = Two(f);
            let args = Args {
                eye: Vec3::from_array(f.cam),
                dir: Vec3::from_array(f.fwd),
                profile: 0,
                in_vehicle: false,
                ground_vehicle: false,
                holding: false,
                force_drop: false,
                team_req: 2,
                team_excl: 0,
                decepticon: false,
                hud_on: true,
                camera_suppress: false,
            };
            t.reticle.show(true);
            let held = t.update(&host, &args);
            t.tick(dt);
            let mut sounds = Vec::new();
            t.reticle.process(dt, false, false, &mut sounds);
            t.reticle.glide(|w| host.project(w));
            port.push(if held { '1' } else { '0' });
            live.push(if f.live == 1 { '1' } else { '0' });
        }
        // The same run structure as live: off, a one-frame lock, off, a one-frame lock, a one-frame
        // drop, then held; run lengths within one frame (the live frame counter advances at the
        // draw and the live frame times jitter 4.5-10.6 ms, so exact frame alignment is not
        // measurable). Port 000100010111111, live 000010000101111.
        let runs = |s: &str| {
            let mut v: Vec<(char, usize)> = Vec::new();
            for c in s.chars() {
                match v.last_mut() {
                    Some((p, n)) if *p == c => *n += 1,
                    _ => v.push((c, 1)),
                }
            }
            v
        };
        let (a, b) = (runs(&port), runs(&live));
        assert_eq!(a.iter().map(|r| r.0).collect::<String>(), "010101", "port {port} live {live}");
        assert_eq!(a.iter().map(|r| r.0).collect::<String>(), b.iter().map(|r| r.0).collect::<String>());
        assert_eq!((a[1].1, a[3].1, a[4].1), (1, 1, 1), "single-frame locks and final drop: {port}");
        for (x, y) in a.iter().zip(&b).take(5) {
            assert!(x.1.abs_diff(y.1) <= 1, "port {port} live {live}");
        }
    }
}
